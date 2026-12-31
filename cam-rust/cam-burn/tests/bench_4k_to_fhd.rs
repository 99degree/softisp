//! Burn 4K→FHD zero-copy perf test — offscreen, two variants.
//!
//! The production shape: the LITE profile chain (head `isp_unpack32_blc` —
//! the packed-INT32 `NormalizeBlcUnpack32Cfa` head) built at sensor dims +
//! the aux stats blocks, through `BurnEngine` (wgpu backend). 3840×2160
//! INT16 in, the post-CCM downscale halves the edge → 1920×1080 (FHD) out.
//!
//! ZERO-COPY display path (the user directive: RGBA8888 output is fine):
//! the activation is `output_ahb.is_some() && output_buffer.is_none() &&
//! output_format == PackedRgb` (exec.rs) — with an EXTENT-carrying binding
//! (mirroring production `PresentSlot::binding()`, which sets
//! `with_extent(width, height)`) the engine writes the display tensor into
//! the AHB through its own render pass (`GpuOutput::write_display`,
//! `decode_image_ms`); without an extent it STAGES the tensor as a shareable
//! `GpuDisplay` buffer (`decode_stage_ms`) instead of reading 24.9 MB back to
//! the host (the host path's post cost). The AHB allocated here is RGBA8888
//! (the format the presenter imports); each staged frame is consumed via
//! `take_gpu_display()`, each imaged frame via `frame.external_data`.
//!
//! ZERO-COPY input path (real critical path, this bench): the source frame
//! lives in an AHardwareBuffer (BLOB, mapped for CPU write once), and each
//! frame is staged through `BurnEngine::begin_gpu_input()` + a wgpu
//! `queue.write_buffer()` into the engine's persistent GPU input tensor, so
//! `process()` consumes the staged tensor (`gpu_input_pending` -> gpu_input
//! telemetry = 1) instead of host-deinterleaving + uploading `params.buf`.
//! The AHB is the source of truth; the GPU-staging write_buffer is the
//! CPU->GPU push from that AHB mapping (the anw production path goes further
//! and does a GPU-side import+copy from the camera AHB via wgpu_ahb; that
//! helper lives in anw, so this hermetic cam-burn bench uses the
//! engine-visible begin_gpu_input path and reports it explicitly).
//!
//! Variants (user directive 2026-12-21):
//! - `bench_4k_to_fhd_zero_copy_long` — ~30 s wall, `#[ignore]`d so normal
//!   `cargo test` never runs it. Run explicitly:
//!   `cargo test -p cam-burn --features wgpu --test bench_4k_to_fhd -- --ignored --nocapture`
//! - `bench_4k_to_fhd_zero_copy_short` — ~2-5 s, runs under
//!   `cargo test -p cam-burn --features wgpu`. The whole target is
//!   `required-features = ["wgpu"]`, so the default (no-wgpu) gate skips
//!   it entirely.
//! - `bench_4k_to_fhd_fused_ab_short` / `..._fused_ab_long` (ignored) — the
//!   statistics-cost A/B: the same chain built with `FUSED` and with
//!   `FUSED.with_stats(false)` (`FUSED_NO_STATS`), each printing its
//!   upload/forward/decode/stats phase averages and wall/fps.
//!
//! The per-frame phase split comes from the engine's own `burn phases:` INFO
//! lines (throttled: frames 0-2, then every 10th): `run upload` = PRE,
//! `run forward` = INFER, `run decode` = POST (zero-copy: the staging
//! handoff, no readback) + the rectifier predict split and deferred stats.

use cam_burn::engine::{BurnBackend, BurnEngine};
use cam_isp::engine::{IspEngine, OutputFormat, ProcessParams};
use cam_isp::profile::PipelineProfile;
use cam_types::{AhbBinding, AhbFenceTokens};
use std::os::raw::c_void;
use std::time::{Duration, Instant};

/// The AHardwareBuffer entry points, resolved at RUNTIME from the device's
/// real libandroid.so (the cam-mnn AHB-probe pattern: the NDK stub for the
/// default API level may predate the symbols, and a link-time
/// `#[link(name = "android")]` cannot resolve off-Android).
mod ahb {
    use super::*;
    use cam_native_android::ahb::{ahb_allocate, ahb_describe, ahb_lock, ahb_release, ahb_unlock};
    use cam_types::isp_io::AhbHandle;

    /// Allocate an RGBA8888 AHB; returns `(ptr, len_bytes, row_stride_bytes)`.
    ///
    /// `AHardwareBuffer_describe`'s `stride` is in PIXELS for image formats —
    /// the reading `cam-engine-common`'s present slot uses (`info.stride *
    /// 4`, slot.rs) — while `AhbBinding::{len,row_stride}` are BYTES
    /// (`exec.rs` compares `row_stride` against `width * 4`, and
    /// `write_display` checks `binding.len >= width*height*4`). A platform
    /// that already reports a byte stride (>= `width * 4`) is kept as-is.
    pub fn allocate_rgba(width: u32, height: u32) -> (*mut c_void, usize, u32) {
        let desc = cam_native_android::ahb::Desc {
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
        let mut ptr: *mut cam_native_android::ahb::AHardwareBuffer = std::ptr::null_mut();
        let rc = unsafe { ahb_allocate(&desc, &mut ptr) };
        assert_eq!(rc, 0, "AHardwareBuffer_allocate failed (rc {rc})");
        // SAFETY: `ptr` was just allocated by `AHardwareBuffer_allocate`.
        let handle = unsafe { AhbHandle::from_raw(ptr as *mut c_void) };
        let described = unsafe { ahb_describe(handle) }
            .expect("AHardwareBuffer_describe should succeed for a fresh allocation");
        let stride_bytes = if described.stride >= width * 4 {
            described.stride as usize
        } else {
            described.stride.saturating_mul(4) as usize
        };
        (
            ptr as *mut c_void,
            stride_bytes.saturating_mul(described.height.max(1) as usize),
            stride_bytes as u32,
        )
    }

    /// Allocate a BLOB AHB (CPU-readable/writable) big enough for `len` bytes.
    /// Returns (ptr, byte_len). BLOB is the AHB shape for raw byte buffers.
    pub fn allocate_blob(len: usize) -> (*mut c_void, usize) {
        let desc = cam_native_android::ahb::Desc {
            width: len as u32,
            height: 1,
            layers: 1,
            // AHARDWAREBUFFER_FORMAT_BLOB
            format: 0x21,
            // CPU_READ_OFTEN | CPU_WRITE_OFTEN
            usage: 0x3,
            ..Default::default()
        };
        let mut ptr: *mut cam_native_android::ahb::AHardwareBuffer = std::ptr::null_mut();
        let rc = unsafe { ahb_allocate(&desc, &mut ptr) };
        assert_eq!(
            rc, 0,
            "AHardwareBuffer_allocate(BLOB,{len}) failed (rc {rc})"
        );
        // SAFETY: `ptr` was just allocated by `AHardwareBuffer_allocate`.
        let handle = unsafe { AhbHandle::from_raw(ptr as *mut c_void) };
        let described = unsafe { ahb_describe(handle) }
            .expect("AHardwareBuffer_describe should succeed for a fresh allocation");
        (
            ptr as *mut c_void,
            described.stride as usize * described.height.max(1) as usize,
        )
    }

    /// Lock an AHB for CPU read+write and return the mapped pointer.
    pub fn lock_read_write(ptr: *mut c_void) -> *mut u8 {
        let mut out: *mut c_void = std::ptr::null_mut();
        // AHARDWAREBUFFER_USAGE_CPU_READ_OFTEN | CPU_WRITE_OFTEN = 0x3
        let rc = unsafe {
            ahb_lock(
                AhbHandle::from_raw(ptr),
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
        let mut fence: i32 = -1;
        let rc = unsafe { ahb_unlock(AhbHandle::from_raw(ptr), &mut fence) };
        assert_eq!(rc, 0, "AHardwareBuffer_unlock failed (rc {rc})");
        if fence >= 0 {
            unsafe {
                libc::close(fence);
            }
        }
    }

    pub fn release(ptr: *mut c_void) {
        // SAFETY: `ptr` came from this module's allocate helper and is released once here.
        unsafe { ahb_release(AhbHandle::from_raw(ptr)) };
    }
}

/// The ~30 s variant — ignored by normal `cargo test` (user directive).
#[test]
#[ignore = "long (~30 s) burn 4K->FHD zero-copy perf — run explicitly: cargo test -p cam-burn --features wgpu --test bench_4k_to_fhd -- --ignored --nocapture"]
fn bench_4k_to_fhd_zero_copy_long() {
    run_variant(
        "LITE",
        PipelineProfile::LITE,
        Duration::from_secs(30),
        20,
        400,
    );
}

/// The short variant for `cargo test -p cam-burn --features wgpu` (~2-5 s —
/// user directive; the first frame carries the kernel-compile cost, so the
/// budget stays small).
#[test]
fn bench_4k_to_fhd_zero_copy_short() {
    run_variant(
        "LITE",
        PipelineProfile::LITE,
        Duration::from_millis(1200),
        2,
        8,
    );
}

/// Offscreen A/B of the statistics cost: the same 4K->FHD zero-copy chain
/// (AHB input and output) built twice, with FUSED and with
/// `FUSED.with_stats(false)`. Each variant prints its upload/forward/decode
/// phase averages and wall time. Short: one measured frame per variant (the
/// warm-up frame absorbs kernel compilation).
#[test]
fn bench_4k_to_fhd_fused_ab_short() {
    run_ab(Duration::from_millis(1), 1, 1);
}

/// The longer A/B (ignored): steady-state averages over several frames.
#[test]
#[ignore = "long burn 4K->FHD FUSED/FUSED_NO_STATS A/B — run explicitly: cargo test -p cam-burn --features wgpu --test bench_4k_to_fhd -- --ignored --nocapture"]
fn bench_4k_to_fhd_fused_ab_long() {
    run_ab(Duration::from_secs(20), 3, 10);
}

/// Run the stats-on and stats-off FUSED variants back to back so their phase
/// splits and wall times are directly comparable.
fn run_ab(budget: Duration, min_frames: usize, max_frames: usize) {
    for (label, profile) in [
        ("FUSED", PipelineProfile::FUSED),
        ("FUSED_NO_STATS", PipelineProfile::FUSED.with_stats(false)),
    ] {
        run_variant(label, profile, budget, min_frames, max_frames);
    }
}

/// Build `profile`'s chain + the zero-copy display wiring, warm up, then run
/// frames until `budget` elapses (at least `min_frames`, at most
/// `max_frames`). Asserts the zero-copy handoff fires on every frame and
/// prints the wall-time and phase summaries; the engine's `burn phases:` INFO
/// lines carry the PRE/INFER/POST split (visible with `--nocapture`).
fn run_variant(
    label: &str,
    profile: PipelineProfile,
    budget: Duration,
    min_frames: usize,
    max_frames: usize,
) {
    let _ = env_logger::builder()
        .is_test(false)
        .filter_level(log::LevelFilter::Info)
        .try_init();

    let sensor_w = 3840u32;
    let sensor_h = 2160u32;
    let post_w = 1920u32; // FHD (the profile's post-CCM downscale halves the edge)
    let post_h = 1080u32;

    // Deterministic 4K Bayer test data (same LCG as cam-isp's bench).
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
    // bytes. The bench writes the deterministic frame into it once; the mapped
    // AHB memory is the input source (no separate "live" host Vec copy used as
    // the frame source after this point).
    let (in_ahb_ptr, in_ahb_len) = ahb::allocate_blob(raw_byte_len);
    assert!(
        in_ahb_len >= raw_byte_len,
        "input AHB too small: {in_ahb_len} < {raw_byte_len}"
    );
    let in_map = ahb::lock_read_write(in_ahb_ptr);
    unsafe {
        std::ptr::copy_nonoverlapping(raw_buf.as_ptr(), in_map, raw_byte_len);
    }
    // Keep the AHB mapped for the bench lifetime so we can pass its pointer as
    // the AHB-backed input_buffer fallback and also read it for GPU staging.
    // (unlock happens before release at the end.)

    // The profile chain at sensor dims; the BurnEngine accepts the canonical
    // profile chains only (its build validates the chain structurally). With
    // stats off this is the FUSED display chain alone (`FUSED_NO_STATS`).
    let mut blocks = profile.build_blocks(sensor_w, sensor_h, 0);
    assert!(
        !blocks.is_empty(),
        "{} profile produced no blocks",
        profile.label
    );
    let head = blocks.remove(0);
    if label == "LITE" {
        assert_eq!(
            head.id(),
            "isp_unpack32_blc",
            "the user requires the unpack32* head"
        );
    }
    let head_id = head.id().to_string();
    let aux = profile.build_aux_blocks(sensor_h as i64, sensor_w as i64);
    let aux_count = aux.len();
    blocks.extend(aux);

    let mut engine = BurnEngine::new(BurnBackend::Wgpu);
    let result = engine.build(head, blocks, None, 21);
    if let Err(ref e) = result {
        panic!("BurnEngine build FAILED: {e}");
    }
    result.unwrap();

    // The zero-copy display AHB: RGBA8888 FHD.
    let (out_ahb_ptr, out_ahb_len, out_ahb_stride) = ahb::allocate_rgba(post_w, post_h);

    // wgpu device/queue for the GPU-input staging write (the engine owns the
    // runtime; we borrow its handles for the CPU->GPU push from the AHB).
    let setup = engine
        .wgpu_setup()
        .expect("wgpu setup available for BurnBackend::Wgpu");
    let queue = &setup.queue;

    println!("Engine: burn_wgpu (BurnEngine, wgpu backend)");
    println!(
        "Pipeline: {label} chain (head {}) + {} aux stats blocks",
        head_id, aux_count
    );
    println!(
        "Input: {}x{} INT16 -> post-CCM downscale -> {}x{} (FHD)",
        sensor_w, sensor_h, post_w, post_h
    );
    println!(
        "Input source:  ZERO-COPY AHB BLOB ptr={:?} len={} (mapped, raw Bayer bytes written once)",
        in_ahb_ptr, in_ahb_len
    );
    println!(
        "Input path:    GPU-STAGED (begin_gpu_input + queue.write_buffer from AHB mapping) => gpu_input=1"
    );
    println!(
        "Output path:   ZERO-COPY (output_ahb + PackedRgb -> AHB image render pass; \
         staged GpuDisplay only when the binding carries no extent; \
         AHB RGBA8888 {}x{} len={}B stride={}B)",
        post_w, post_h, out_ahb_len, out_ahb_stride
    );
    println!(
        "Input generation: {:.1}ms (deterministic 4K RAW16 LCG, one-time)",
        gen_ms
    );
    println!(
        "Budget: {:?} (min {} / max {} frames)",
        budget, min_frames, max_frames
    );

    let mut params = ProcessParams::new(sensor_w, sensor_h, &[]);
    // AHB-backed input: point the legacy input_buffer at the mapped AHB memory
    // (real source = AHB). The gpu_input_pending path takes precedence in
    // frame_tensor(), so this is both honest (AHB source) and a safe fallback.
    params.input_buffer = Some((in_map, raw_byte_len));
    params.input_ahb = Some(AhbBinding::new(
        in_ahb_ptr,
        in_ahb_len,
        AhbFenceTokens::default(),
    ));
    params.target_width = post_w;
    params.target_height = post_h;
    params.sensor_max = 1023.0;
    params.output_format = OutputFormat::PackedRgb;
    // Mirror the production caller (`PresentSlot::binding()`,
    // cam-engine-common/src/present/slot.rs): pointer + capacity + fences,
    // then the mapping's row stride (bytes) and the allocation extent. The
    // extent is what makes `image_slot` true in `exec.rs::decode`, so the
    // frame takes the AHB image render pass instead of the staged GpuDisplay;
    // `write_display` also validates the binding extent against the rotated
    // frame extent (`image_extent`).
    let binding = AhbBinding::new(out_ahb_ptr, out_ahb_len, AhbFenceTokens::default())
        .with_row_stride(out_ahb_stride)
        .with_extent(post_w, post_h);
    params.output_ahb = Some(binding);

    // Warmup (the first frame carries the kernel-compile costs; one frame
    // keeps them out of the measured window without blowing the short
    // variant's time budget). Also warms the GPU-input staging allocation.
    for _ in 0..1 {
        stage_gpu_input(&engine, queue, in_map, raw_byte_len, sensor_w, sensor_h);
        let _ = engine.process(&params);
        drop(engine.take_gpu_display());
    }

    let start = Instant::now();
    let mut sum_ms = 0.0f64;
    let mut failures = 0;
    let mut gpu_input_frames = 0usize;
    let mut handoffs = 0usize;
    // Which `decode()` branch produced each frame: the AHB image render pass
    // (leaves `frame.external_data`; this bench never sets `output_buffer`, so
    // that flag is the image path's alone), the staged GpuDisplay
    // (`take_gpu_display` returns it), or the host readback/copy (neither).
    let mut image_frames = 0usize;
    let mut stage_frames = 0usize;
    let mut host_frames = 0usize;
    let mut frames = 0usize;
    // Engine phase split, summed from each frame's FramePhaseTimings:
    // upload (prep), forward (inference), decode (display), stats (deferred).
    let mut upload_ns = 0u64;
    let mut forward_ns = 0u64;
    let mut decode_ns = 0u64;
    let mut stats_ns = 0u64;
    let mut stats_measured_frames = 0usize;
    while frames < max_frames && (frames < min_frames || start.elapsed() < budget) {
        // Stage this frame's input on the GPU from the AHB-mapped source.
        // This sets gpu_input_pending so frame_tensor() takes the GPU path.
        let staged = stage_gpu_input(&engine, queue, in_map, raw_byte_len, sensor_w, sensor_h);
        if staged {
            gpu_input_frames += 1;
        }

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
                let gpu_out = engine.take_gpu_display().is_some();
                if gpu_out {
                    handoffs += 1;
                }
                let branch = if frame.external_data.is_some() {
                    image_frames += 1;
                    "image"
                } else if gpu_out {
                    stage_frames += 1;
                    "stage"
                } else {
                    host_frames += 1;
                    "host"
                };
                let (mut upload, mut forward, mut decode, mut stats) = (0.0, 0.0, 0.0, 0.0);
                if let Some(aux) = frame.aux.as_ref() {
                    if aux.stats_measured {
                        stats_measured_frames += 1;
                    }
                    if let Some(timing) = aux.timing.as_ref() {
                        upload_ns += timing.tensor_upload_ns;
                        forward_ns += timing.inference_ns;
                        decode_ns += timing.output_copy_ns;
                        stats_ns += timing.readback_ns;
                        let ms = |ns: u64| ns as f64 / 1e6;
                        upload = ms(timing.tensor_upload_ns);
                        forward = ms(timing.inference_ns);
                        decode = ms(timing.output_copy_ns);
                        stats = ms(timing.readback_ns);
                    }
                }
                println!(
                    "  [{:2}] {}x{:<4}  {:7.1}ms  ({} bytes)  branch={branch} gpu_input={} gpu_output={} \
                     phases upload={:.1} forward={:.1} decode={:.1} stats={:.1} ms",
                    frames - 1,
                    frame.width,
                    frame.height,
                    ms,
                    frame.data.len(),
                    staged as u8,
                    gpu_out as u8,
                    upload,
                    forward,
                    decode,
                    stats,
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

    // The display packs were submitted without inline waits (the deferred
    // image path): drain them before the AHBs are unlocked/released, exactly
    // where production waits before the presenter reads the frame.
    if !engine.flush_pending_display() {
        // A timed-out pack is still in flight: unlocking/releasing now would
        // race the deferred write and the bench would report garbage. The
        // bench is exiting — let the OS reclaim the AHBs instead.
        println!(
            "  WARNING: display pack drain timed out — skipping AHB unlock/release (packs still in flight)"
        );
    } else {
        ahb::unlock(in_ahb_ptr);
        ahb::release(in_ahb_ptr);
        ahb::release(out_ahb_ptr);
    }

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
    let per_frame = |ns: u64| ns as f64 / 1e6 / frames.max(1) as f64;
    println!();
    println!("=== burn 4K->FHD {label} Results (wgpu, ZERO-COPY input+output) ===");
    println!(
        "  Frames: {frames}  Average wall: {:.1}ms/frame  ({:.1} fps)",
        avg_ms, fps
    );
    println!(
        "  Phase averages: upload {:.1} + forward {:.1} + decode {:.1} + stats {:.1} ms/frame",
        per_frame(upload_ns),
        per_frame(forward_ns),
        per_frame(decode_ns),
        per_frame(stats_ns),
    );
    println!(
        "  GPU input staged (AHB source -> begin_gpu_input/write_buffer): {}/{} frames",
        gpu_input_frames, frames
    );
    println!(
        "  GPU display handoffs (output_ahb/GpuDisplay): {}/{} frames",
        handoffs, frames
    );
    println!(
        "  Output branch: image (AHB render pass) {image_frames} / \
         stage (GpuDisplay) {stage_frames} / host (readback) {host_frames} \
         of {frames} frames"
    );
    println!(
        "  Stats measured: {stats_measured_frames}/{frames} frames \
         (the `burn phases:` lines above carry the log-side split)"
    );

    assert!(frames >= min_frames, "ran fewer frames than the minimum");
    assert_eq!(failures, 0, "{failures}/{frames} frames failed");
    assert_eq!(
        gpu_input_frames, frames,
        "every frame must use the GPU-staged AHB input path (gpu_input=1)"
    );
    assert_eq!(
        image_frames + stage_frames,
        frames,
        "every frame must take a zero-copy output branch (AHB image render pass or \
         staged GpuDisplay), never the host readback: image={image_frames} \
         stage={stage_frames} host={host_frames}"
    );
    if !profile.has_stats() {
        assert_eq!(
            stats_measured_frames, 0,
            "the stats-free chain must not report measured statistics"
        );
    }
}

/// Stage one frame's raw Bayer bytes from the AHB-mapped source into the
/// engine's persistent GPU input tensor. Returns true when staging succeeded
/// (so `process()` will take the gpu_input_pending path).
fn stage_gpu_input(
    engine: &BurnEngine,
    queue: &burn_wgpu::wgpu::Queue,
    ahb_mapped: *const u8,
    raw_byte_len: usize,
    width: u32,
    height: u32,
) -> bool {
    // Stage the persistent input tensor and get the wgpu buffer to fill.
    let staged = match engine.begin_gpu_input(width, height) {
        Ok(s) => s,
        Err(e) => {
            eprintln!("begin_gpu_input failed: {e}");
            return false;
        }
    };

    // LITE's gpu_split head stages the packed INT32 input verbatim
    // ([1,1,H,W/2] = width*height*2 bytes). MED/HEAVY/FUSED de-interleave
    // into [1,2,H,W/2] = width*height*4 bytes. cam-burn sizes the buffer per
    // head (anw does the same size-based detection).
    let verbatim_bytes = (width as u64) * (height as u64) * 2;
    let split_bytes = (width as u64) * (height as u64) * 4;
    assert!(
        staged.size == verbatim_bytes || staged.size == split_bytes,
        "unexpected staged input size {} (verbatim={} split={})",
        staged.size,
        verbatim_bytes,
        split_bytes
    );

    // Reclaim the boxed wgpu::Buffer clone the engine handed us (same
    // ownership dance as anw's worker: into_raw on engine side, from_raw here;
    // dropping the clone is correct, the tensor keeps the original).
    let dst: burn_wgpu::wgpu::Buffer =
        unsafe { *Box::from_raw(staged.raw as usize as *mut burn_wgpu::wgpu::Buffer) };

    let src_bytes: &[u8] = unsafe { std::slice::from_raw_parts(ahb_mapped, raw_byte_len) };

    if staged.size == verbatim_bytes {
        // Verbatim: raw Bayer bytes map 1:1 to the packed INT32 tensor.
        assert!(
            raw_byte_len >= verbatim_bytes as usize,
            "AHB source too small for verbatim input"
        );
        queue.write_buffer(&dst, staged.offset, &src_bytes[..verbatim_bytes as usize]);
    } else {
        // Split (even/odd) fallback: deinterleave from the AHB source into the
        // two-plane layout the engine expects. This keeps the gpu_input pending
        // path real (gpu_input=1) even if the head is not verbatim.
        let w = width as usize;
        let h = height as usize;
        let half_w = w / 2;
        let plane = h * half_w;
        let mut planes = vec![0i32; plane * 2];
        for y in 0..h {
            let row = &src_bytes[y * w * 2..(y + 1) * w * 2];
            let base = y * half_w;
            for x in 0..half_w {
                let lo = u16::from_le_bytes([row[x * 4], row[x * 4 + 1]]) as i32;
                let hi = u16::from_le_bytes([row[x * 4 + 2], row[x * 4 + 3]]) as i32;
                planes[base + x] = lo;
                planes[plane + base + x] = hi;
            }
        }
        let plane_bytes: &[u8] =
            unsafe { std::slice::from_raw_parts(planes.as_ptr() as *const u8, planes.len() * 4) };
        queue.write_buffer(&dst, staged.offset, plane_bytes);
    }

    // `dst` (our clone) drops here; the engine's tensor still owns its buffer.
    true
}
