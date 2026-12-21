//! Burn 4K→FHD zero-copy perf test — offscreen, two variants.
//!
//! The production shape: the LITE profile chain (head `isp_unpack32_blc` —
//! the packed-INT32 `NormalizeBlcUnpack32Cfa` head) built at sensor dims +
//! the aux stats blocks, through `BurnEngine` (wgpu backend). 3840×2160
//! INT16 in, the post-CCM downscale halves the edge → 1920×1080 (FHD) out.
//!
//! ZERO-COPY display path (the user directive: RGBA8888 output is fine):
//! the activation is `output_ahb.is_some() && output_buffer.is_none() &&
//! output_format == PackedRgb` (exec.rs) — the engine then STAGES the
//! display tensor as a shareable `GpuDisplay` buffer instead of reading
//! 24.9 MB back to the host (the host path's post cost). The AHB allocated
//! here is RGBA8888 (the format the presenter imports); each frame is
//! consumed via `take_gpu_display()`.
//!
//! Variants (user directive 2026-12-21):
//! - `bench_4k_to_fhd_zero_copy_long` — ~30 s wall, `#[ignore]`d so normal
//!   `cargo test` never runs it. Run explicitly:
//!   `cargo test -p cam-burn --features wgpu --test bench_4k_to_fhd -- --ignored --nocapture`
//! - `bench_4k_to_fhd_zero_copy_short` — ~2-5 s, runs under
//!   `cargo test -p cam-burn --features wgpu`. The whole target is
//!   `required-features = ["wgpu"]`, so the default (no-wgpu) gate skips
//!   it entirely.
//!
//! The per-frame phase split comes from the engine's own `burn phases:` INFO
//! lines (throttled: frames 0-2, then every 10th): `run upload` = PRE,
//! `run forward` = INFER, `run decode` = POST (zero-copy: the staging
//! handoff, no readback) + the rectifier predict split and deferred stats.

use cam_burn::engine::{BurnBackend, BurnEngine};
use cam_isp::engine::{IspEngine, OutputFormat, ProcessParams};
use cam_isp::profile::PipelineProfile;
use cam_types::{AhbBinding, AhbFenceTokens};
use std::os::raw::{c_int, c_void};
use std::sync::OnceLock;
use std::time::{Duration, Instant};

/// The AHardwareBuffer entry points, resolved at RUNTIME from the device's
/// real libandroid.so (the cam-mnn AHB-probe pattern: the NDK stub for the
/// default API level may predate the symbols, and a link-time
/// `#[link(name = "android")]` cannot resolve off-Android).
mod ahb {
    use super::*;

    #[repr(C)]
    #[derive(Default)]
    pub struct AhbDesc {
        pub width: u32,
        pub height: u32,
        pub layers: u32,
        pub format: u32,
        pub usage: u64,
        pub stride: u32,
        pub rfu0: u32,
        pub rfu1: u64,
    }

    #[repr(C)]
    #[derive(Default)]
    pub struct AhbProps {
        pub format: u32,
        pub layers: u32,
        pub width: u32,
        pub height: u32,
        pub usage: u64,
        pub stride: u32,
        pub size: u32,
        pub rfu0: u32,
        pub rfu1: u64,
        pub rfu2: u64,
        // Generous trailing padding: newer NDK `AHardwareBuffer_describe`
        // implementations write more fields; the padding keeps their writes
        // inside this struct regardless of the device's NDK version.
        // `stride`/`size` sit at fixed offsets above.
        pub rfu3: u64,
        pub rfu4: u64,
        pub rfu5: u64,
        pub rfu6: u64,
        pub rfu7: u64,
    }

    static LIB: OnceLock<usize> = OnceLock::new();

    fn lib() -> *mut c_void {
        *LIB.get_or_init(|| {
            let name = std::ffi::CString::new("libandroid.so").expect("static name");
            (unsafe { libc::dlopen(name.as_ptr(), libc::RTLD_LAZY) }) as usize
        }) as *mut c_void
    }

    fn sym(name: &str) -> *mut c_void {
        let l = lib();
        assert!(
            !l.is_null(),
            "dlopen(libandroid.so) failed — needs an Android device"
        );
        let cname = std::ffi::CString::new(name).expect("static name");
        let s = unsafe { libc::dlsym(l, cname.as_ptr()) };
        assert!(!s.is_null(), "libandroid.so does not export {name}");
        s
    }

    /// Allocate an RGBA8888 AHB; returns (ptr, len, row_stride).
    pub fn allocate_rgba(width: u32, height: u32) -> (*mut c_void, usize, u32) {
        type AllocFn = unsafe extern "C" fn(*const AhbDesc, *mut *mut c_void) -> c_int;
        type DescribeFn = unsafe extern "C" fn(*mut c_void, *mut AhbProps);
        let desc = AhbDesc {
            width,
            height,
            layers: 1,
            // AHARDWAREBUFFER_FORMAT_R8G8B8A8_UNORM
            format: 0x1,
            // CPU_READ_WRITE | GPU_SAMPLED_IMAGE | GPU_FRAMEBUFFER (the
            // presenter imports it as a texture).
            usage: 0x3 | (1 << 8) | (1 << 9),
            ..Default::default()
        };
        let mut ptr: *mut c_void = std::ptr::null_mut();
        let rc = unsafe {
            std::mem::transmute::<*mut c_void, AllocFn>(sym("AHardwareBuffer_allocate"))(
                &desc, &mut ptr,
            )
        };
        assert_eq!(rc, 0, "AHardwareBuffer_allocate failed (rc {rc})");
        let mut props = AhbProps::default();
        unsafe {
            std::mem::transmute::<*mut c_void, DescribeFn>(sym("AHardwareBuffer_describe"))(
                ptr, &mut props,
            )
        };
        (ptr, props.size as usize, props.stride)
    }

    pub fn release(ptr: *mut c_void) {
        type ReleaseFn = unsafe extern "C" fn(*mut c_void);
        unsafe {
            std::mem::transmute::<*mut c_void, ReleaseFn>(sym("AHardwareBuffer_release"))(ptr)
        };
    }
}

/// The ~30 s variant — ignored by normal `cargo test` (user directive).
#[test]
#[ignore = "long (~30 s) burn 4K->FHD zero-copy perf — run explicitly: cargo test -p cam-burn --features wgpu --test bench_4k_to_fhd -- --ignored --nocapture"]
fn bench_4k_to_fhd_zero_copy_long() {
    run(Duration::from_secs(30), 20, 400);
}

/// The short variant for `cargo test -p cam-burn --features wgpu` (~2-5 s —
/// user directive; the first frame carries the kernel-compile cost, so the
/// budget stays small).
#[test]
fn bench_4k_to_fhd_zero_copy_short() {
    run(Duration::from_millis(1200), 2, 8);
}

/// Build the production LITE chain + the zero-copy display wiring, warm up,
/// then run frames until `budget` elapses (at least `min_frames`, at most
/// `max_frames`). Asserts the zero-copy handoff fires on every frame and
/// prints the wall-time summary; the engine's `burn phases:` INFO lines
/// carry the PRE/INFER/POST split (visible with `--nocapture`).
fn run(budget: Duration, min_frames: usize, max_frames: usize) {
    let _ = env_logger::builder()
        .is_test(false)
        .filter_level(log::LevelFilter::Info)
        .try_init();

    let sensor_w = 3840u32;
    let sensor_h = 2160u32;
    let post_w = 1920u32; // FHD (the profile's post-CCM downscale halves the edge)
    let post_h = 1080u32;

    // Deterministic 4K Bayer test data (same LCG as cam-isp's bench).
    let mut raw_buf = Vec::with_capacity((sensor_w * sensor_h * 2) as usize);
    let mut rng_state = 42u64;
    for _ in 0..sensor_w * sensor_h {
        rng_state = rng_state
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        let val = (rng_state >> 22) as u16 & 0x3FF; // 10-bit
        raw_buf.extend_from_slice(&val.to_le_bytes());
    }
    let raw = raw_buf;

    // The LITE profile chain (head `isp_unpack32_blc` — the required
    // unpack32* head), at sensor dims; the BurnEngine accepts the canonical
    // profile chains only (its build validates the chain structurally).
    let profile = PipelineProfile::LITE;
    let mut blocks = profile.build_blocks(sensor_w, sensor_h, 0);
    assert!(!blocks.is_empty(), "LITE profile produced no blocks");
    let head = blocks.remove(0);
    assert_eq!(
        head.id(),
        "isp_unpack32_blc",
        "the user requires the unpack32* head"
    );
    let aux = profile.build_aux_blocks(sensor_h as i64, sensor_w as i64);
    blocks.extend(aux);

    let mut engine = BurnEngine::new(BurnBackend::Wgpu);
    let result = engine.build(head, blocks, None, 21);
    if let Err(ref e) = result {
        panic!("BurnEngine build FAILED: {e}");
    }
    result.unwrap();

    // The zero-copy display AHB: RGBA8888 FHD.
    let (ahb_ptr, ahb_len, ahb_stride) = ahb::allocate_rgba(post_w, post_h);

    println!("Engine: burn_wgpu (BurnEngine, wgpu backend)");
    println!("Pipeline: LITE chain (head isp_unpack32_blc) + aux stats blocks");
    println!(
        "Input: {}x{} INT16 -> post-CCM downscale -> {}x{} (FHD)",
        sensor_w, sensor_h, post_w, post_h
    );
    println!(
        "Display path: ZERO-COPY (output_ahb + PackedRgb -> staged GpuDisplay; \
         AHB RGBA8888 {}x{} len={} stride={})",
        post_w, post_h, ahb_len, ahb_stride
    );
    println!(
        "Budget: {:?} (min {} / max {} frames)",
        budget, min_frames, max_frames
    );

    let mut params = ProcessParams::new(sensor_w, sensor_h, &raw);
    params.target_width = post_w;
    params.target_height = post_h;
    params.sensor_max = 1023.0;
    params.output_format = OutputFormat::PackedRgb;
    let mut binding = AhbBinding::new(ahb_ptr, ahb_len, AhbFenceTokens::default());
    binding.row_stride = ahb_stride;
    params.output_ahb = Some(binding);

    // Warmup (the first frame carries the kernel-compile costs; one frame
    // keeps them out of the measured window without blowing the short
    // variant's time budget).
    for _ in 0..1 {
        let _ = engine.process(&params);
        drop(engine.take_gpu_display());
    }

    let start = Instant::now();
    let mut sum_ms = 0.0f64;
    let mut failures = 0;
    let mut handoffs = 0;
    let mut frames = 0;
    while frames < max_frames && (frames < min_frames || start.elapsed() < budget) {
        let t0 = Instant::now();
        let result = engine.process(&params);
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        sum_ms += ms;
        frames += 1;
        match result {
            Ok(frame) => {
                // Consume the zero-copy handoff (the slot holds the staged
                // display tensor until taken; dropping it releases the
                // engine's reference).
                if engine.take_gpu_display().is_some() {
                    handoffs += 1;
                }
                println!(
                    "  [{:2}] {}x{:<4}  {:7.1}ms  ({} bytes)",
                    frames - 1,
                    frame.width,
                    frame.height,
                    ms,
                    frame.data.len()
                );
                assert_eq!(frame.width, post_w, "output width");
                assert_eq!(frame.height, post_h, "output height");
            }
            Err(e) => {
                failures += 1;
                println!("  [{:2}] ERROR: {}  ({:.1}ms)", frames - 1, e, ms);
            }
        }
    }

    ahb::release(ahb_ptr);

    let avg_ms = if frames > 0 {
        sum_ms / frames as f64
    } else {
        0.0
    };
    let fps = if sum_ms > 0.0 {
        frames as f64 / sum_ms * 1000.0
    } else {
        0.0
    };
    println!();
    println!("=== burn 4K->FHD Results (wgpu, ZERO-COPY display) ===");
    println!(
        "  Frames: {frames}  Average wall: {:.1}ms/frame  ({:.1} fps)",
        avg_ms, fps
    );
    println!("  GPU display handoffs: {}/{} frames", handoffs, frames);
    println!("  Phase split: the `burn phases:` lines above (upload/forward/decode)");

    assert!(frames >= min_frames, "ran fewer frames than the minimum");
    assert_eq!(failures, 0, "{failures}/{frames} frames failed");
    assert_eq!(
        handoffs, frames,
        "every frame must exercise the zero-copy handoff"
    );
}
