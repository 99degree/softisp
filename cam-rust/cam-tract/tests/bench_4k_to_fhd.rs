//! Tract 4K→FHD perf test — offscreen, two variants.
//!
//! The production shape: the LITE profile chain (head `isp_unpack32_blc` —
//! the packed-INT32 `NormalizeBlcUnpack32Cfa` head) built at sensor dims +
//! the aux stats blocks, through `TractEngine`. 3840×2160 INT16 in, the
//! post-CCM downscale halves the edge → 1920×1080 (FHD) out.
//!
//! Zero-copy (AHB) status — real critical path, best effort for tract:
//! - INPUT: the raw Bayer source lives in an AHardwareBuffer (BLOB), mapped
//!   once and passed as the `ProcessParams` buffer slice. The engine reads the
//!   frame from that AHB-mapped memory (no separate host Vec copy as the source).
//!   Tract's frame_tensor currently copies bytes into its owned input tensor
//!   (see `frame_tensor_from_bytes`), and tract has no GPU-staged input path
//!   (`begin_gpu_input`) / no true AHB GPU import on this path — so input is
//!   AHB-backed (source) but NOT GPU-zero-copy inside tract.
//! - OUTPUT: tract produces host `FrameBytes` and has no GPU display handoff /
//!   output-AHB zero-copy path (`take_gpu_display`). Output is therefore host
//!   (not zero-copy). This is reported per run.
//!
//! The bench still uses AHB as the input source on this Android device (real
//! libandroid, runtime dlopen) so the critical-path buffer is an AHB, not a
//! plain heap Vec.
//!
//! Variants (user directive 2026-12-21):
//! - `bench_4k_to_fhd_long` — ~30 s wall, `#[ignore]`d so normal
//!   `cargo test` never runs it. Run explicitly:
//!   `cargo test -p cam-tract --test bench_4k_to_fhd -- --ignored --nocapture`
//! - `bench_4k_to_fhd_short` — ~5 s budget, runs under normal
//!   `cargo test -p cam-tract --test bench_4k_to_fhd -- --nocapture`.
//!
//! Per-frame PRE/INFER/POST comes from `IspFrame::{prep,inference,post}_duration_ns`
//! recorded by `TractEngine::process_frame()` (see cam-tract/src/engine.rs).
//!
//! Hermetic: no network. Requires Android libandroid (AHB dlopen) — same
//! environment as the burn bench. Tract selects its backend at runtime (wgpu
//! when available with the `wgpu` feature, CPU otherwise); the bench reports
//! whatever backend the engine actually used.

use cam_isp::engine::{IspEngine, OutputFormat, ProcessParams};
use cam_isp::profile::PipelineProfile;
use cam_tract::TractEngine;
use std::os::raw::{c_int, c_void};
use std::sync::OnceLock;
use std::time::{Duration, Instant};

/// The AHardwareBuffer entry points, resolved at RUNTIME from the device's
/// real libandroid.so (same dlopen pattern as the burn bench; the NDK stub for
/// the default API level may predate the symbols).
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

    /// Allocate a BLOB AHB (CPU-readable/writable) big enough for `len` bytes.
    pub fn allocate_blob(len: usize) -> (*mut c_void, usize) {
        type AllocFn = unsafe extern "C" fn(*const AhbDesc, *mut *mut c_void) -> c_int;
        type DescribeFn = unsafe extern "C" fn(*mut c_void, *mut AhbProps);
        let desc = AhbDesc {
            width: len as u32,
            height: 1,
            layers: 1,
            // AHARDWAREBUFFER_FORMAT_BLOB
            format: 0x21,
            // CPU_READ_OFTEN | CPU_WRITE_OFTEN
            usage: 0x3,
            ..Default::default()
        };
        let mut ptr: *mut c_void = std::ptr::null_mut();
        let rc = unsafe {
            std::mem::transmute::<*mut c_void, AllocFn>(sym("AHardwareBuffer_allocate"))(
                &desc, &mut ptr,
            )
        };
        assert_eq!(
            rc, 0,
            "AHardwareBuffer_allocate(BLOB,{len}) failed (rc {rc})"
        );
        let mut props = AhbProps::default();
        unsafe {
            std::mem::transmute::<*mut c_void, DescribeFn>(sym("AHardwareBuffer_describe"))(
                ptr, &mut props,
            )
        };
        (ptr, props.size as usize)
    }

    /// Lock an AHB for CPU read+write and return the mapped pointer.
    pub fn lock_read_write(ptr: *mut c_void) -> *mut u8 {
        type LockFn =
            unsafe extern "C" fn(*mut c_void, u64, i32, *const c_void, *mut *mut c_void) -> c_int;
        let mut out: *mut c_void = std::ptr::null_mut();
        let rc = unsafe {
            std::mem::transmute::<*mut c_void, LockFn>(sym("AHardwareBuffer_lock"))(
                ptr,
                0x3,
                -1,
                std::ptr::null(),
                &mut out,
            )
        };
        assert_eq!(rc, 0, "AHardwareBuffer_lock failed (rc {rc})");
        out as *mut u8
    }

    pub fn unlock(ptr: *mut c_void) {
        type UnlockFn = unsafe extern "C" fn(*mut c_void, *mut i32) -> c_int;
        let mut fence: i32 = -1;
        let rc = unsafe {
            std::mem::transmute::<*mut c_void, UnlockFn>(sym("AHardwareBuffer_unlock"))(
                ptr, &mut fence,
            )
        };
        assert_eq!(rc, 0, "AHardwareBuffer_unlock failed (rc {rc})");
        if fence >= 0 {
            unsafe {
                libc::close(fence);
            }
        }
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
#[ignore = "long (~30 s) tract 4K->FHD perf — run explicitly: cargo test -p cam-tract --test bench_4k_to_fhd -- --ignored --nocapture"]
fn bench_4k_to_fhd_long() {
    run(Duration::from_secs(30), 2, 2000);
}

/// The short variant (~5 s budget). Runs by default; budget-based so it
/// completes even when a single 4K CPU frame is slower than the budget.
#[test]
fn bench_4k_to_fhd_short() {
    run(Duration::from_secs(5), 1, 500);
}

/// Build the production LITE chain, warm up, then run frames until `budget`
/// elapses (at least `min_frames`, at most `max_frames`). Asserts output
/// dimensions and prints PRE/INFER/POST averages + wall/fps.
fn run(budget: Duration, min_frames: usize, max_frames: usize) {
    let _ = env_logger::builder()
        .is_test(false)
        .filter_level(log::LevelFilter::Info)
        .try_init();

    let sensor_w = 3840u32;
    let sensor_h = 2160u32;
    let post_w = 1920u32; // FHD (the profile's post-CCM downscale halves the edge)
    let post_h = 1080u32;

    // Deterministic 4K Bayer test data (same LCG as burn/cam-isp benches).
    let gen_started = Instant::now();
    let raw_byte_len = (sensor_w * sensor_h * 2) as usize;
    let mut raw_buf = Vec::with_capacity(raw_byte_len);
    let mut rng_state = 42u64;
    for _ in 0..sensor_w * sensor_h {
        rng_state = rng_state
            .wrapping_mul(6364136223846793005)
            .wrapping_add(1442695040888963407);
        let val = (rng_state >> 22) as u16 & 0x3FF; // 10-bit
        raw_buf.extend_from_slice(&val.to_le_bytes());
    }
    let gen_ms = gen_started.elapsed().as_secs_f64() * 1000.0;

    // INPUT zero-copy source: an AHardwareBuffer (BLOB) holding the raw Bayer
    // bytes. The bench writes the deterministic frame into it once and passes
    // the AHB-mapped memory as the engine input slice (no separate live heap
    // Vec used as the frame source after this point).
    let (in_ahb_ptr, in_ahb_len) = ahb::allocate_blob(raw_byte_len);
    assert!(
        in_ahb_len >= raw_byte_len,
        "input AHB too small: {in_ahb_len} < {raw_byte_len}"
    );
    let in_map = ahb::lock_read_write(in_ahb_ptr);
    unsafe {
        std::ptr::copy_nonoverlapping(raw_buf.as_ptr(), in_map, raw_byte_len);
    }
    // Keep mapped for the bench lifetime; engine reads from this AHB memory.
    let ahb_slice: &[u8] = unsafe { std::slice::from_raw_parts(in_map as *const u8, raw_byte_len) };

    // The LITE profile chain (head `isp_unpack32_blc` — the required
    // unpack32* head), at sensor dims; mirrors the burn bench shape.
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

    let mut engine = TractEngine::new();
    engine
        .build(head, blocks, None, 21)
        .expect("TractEngine build failed");

    println!("Engine: tract (TractEngine)");
    println!("Pipeline: LITE chain (head isp_unpack32_blc) + aux stats blocks");
    println!(
        "Input: {}x{} INT16 -> post-CCM downscale -> {}x{} (FHD)",
        sensor_w, sensor_h, post_w, post_h
    );
    println!(
        "Input source:  ZERO-COPY AHB BLOB ptr={:?} len={} (mapped; engine reads AHB-backed slice)",
        in_ahb_ptr, in_ahb_len
    );
    println!(
        "Input path:    AHB-backed host slice -> tract frame_tensor copies into tensor (no GPU-staged AHB input path in tract)"
    );
    println!("Output path:   host FrameBytes (tract has no AHB/GPU display zero-copy output)");
    println!(
        "Input generation: {:.1}ms (deterministic 4K RAW16 LCG, one-time)",
        gen_ms
    );
    println!(
        "Budget: {:.1}s, min_frames={}, max_frames={}",
        budget.as_secs_f64(),
        min_frames,
        max_frames
    );

    let mut params = ProcessParams::new(sensor_w, sensor_h, ahb_slice);
    params.output_format = OutputFormat::PackedRgb;
    params.sensor_max = 1023.0;
    params.bayer_pattern = 2;
    // Mark the AHB as the source in params too (tract frame_tensor uses
    // p.buf, but the binding documents the real source is this AHB).
    params.input_ahb = Some(cam_types::AhbBinding::new(
        in_ahb_ptr,
        in_ahb_len,
        cam_types::AhbFenceTokens::default(),
    ));
    params.input_buffer = Some((in_map as *mut u8, raw_byte_len));

    // Warm-up (first frame may include one-time plan/runtime costs).
    let warm = engine.process(&params).expect("warm-up frame failed");
    assert_eq!(warm.width, post_w, "warm-up width");
    assert_eq!(warm.height, post_h, "warm-up height");
    assert!(!warm.data.is_empty(), "warm-up produced no display bytes");

    let mut frames: usize = 0;
    let mut prep_total_ns: u128 = 0;
    let mut infer_total_ns: u128 = 0;
    let mut post_total_ns: u128 = 0;
    let t0 = Instant::now();
    while frames < max_frames {
        let frame = engine.process(&params).expect("frame failed");
        assert_eq!(frame.width, post_w, "frame width");
        assert_eq!(frame.height, post_h, "frame height");
        assert!(!frame.data.is_empty(), "frame produced no display bytes");
        prep_total_ns += frame.prep_duration_ns as u128;
        infer_total_ns += frame.inference_duration_ns as u128;
        post_total_ns += frame.post_duration_ns as u128;
        frames += 1;
        if frames >= min_frames && t0.elapsed() >= budget {
            break;
        }
    }
    let wall = t0.elapsed();
    let wall_secs = wall.as_secs_f64();
    let fps = frames as f64 / wall_secs;
    let avg_ms = wall_secs * 1000.0 / frames as f64;
    let prep_ms = prep_total_ns as f64 / frames as f64 / 1_000_000.0;
    let infer_ms = infer_total_ns as f64 / frames as f64 / 1_000_000.0;
    let post_ms = post_total_ns as f64 / frames as f64 / 1_000_000.0;

    println!("--- tract 4K->FHD perf ---");
    println!("frames:      {frames}");
    println!("wall:        {:.3}s", wall_secs);
    println!("avg/frame:   {:.2} ms ({:.2} fps)", avg_ms, fps);
    println!(
        "prep avg:    {:.2} ms/frame (from frame.prep_duration_ns)",
        prep_ms
    );
    println!(
        "infer avg:   {:.2} ms/frame (from frame.inference_duration_ns)",
        infer_ms
    );
    println!(
        "post avg:    {:.2} ms/frame (from frame.post_duration_ns)",
        post_ms
    );
    println!("phases sum:  {:.2} ms/frame", prep_ms + infer_ms + post_ms);
    println!(
        "zero-copy:   input=AHB-BLOB source (mapped)  output=host FrameBytes (no AHB output path)"
    );
    println!("limitation:  tract copies AHB bytes into owned tensor; no begin_gpu_input/take_gpu_display");
    println!("--- end ---");

    ahb::unlock(in_ahb_ptr);
    ahb::release(in_ahb_ptr);
}
