//! Tract 4K→FHD perf test — offscreen, two variants.
//!
//! The production shape: the LITE profile chain (head `isp_unpack32_blc` —
//! the packed-INT32 `NormalizeBlcUnpack32Cfa` head) built at sensor dims +
//! the aux stats blocks, through `TractEngine`. 3840×2160 INT16 in, the
//! post-CCM downscale halves the edge → 1920×1080 (FHD) out.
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
//! Hermetic: no network, no device-only APIs. Tract selects its backend at
//! runtime (wgpu when available with the `wgpu` feature, CPU otherwise); the
//! bench reports whatever backend the engine actually used.

use cam_isp::engine::{IspEngine, OutputFormat, ProcessParams};
use cam_isp::profile::PipelineProfile;
use cam_tract::TractEngine;
use std::time::{Duration, Instant};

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
        "Budget: {:.1}s, min_frames={}, max_frames={}",
        budget.as_secs_f64(),
        min_frames,
        max_frames
    );

    let mut params = ProcessParams::new(sensor_w, sensor_h, &raw);
    params.output_format = OutputFormat::PackedRgb;
    params.sensor_max = 1023.0;
    params.bayer_pattern = 2;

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
    println!("--- end ---");
}
