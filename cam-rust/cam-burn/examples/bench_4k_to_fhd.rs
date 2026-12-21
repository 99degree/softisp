//! Bench the 4K Bayer → FHD pipeline on the BURN engine (wgpu backend) —
//! offscreen phase timing.
//!
//! The production shape: the LITE profile chain (what the device sessions
//! run) built at sensor dims + the aux stats blocks, through `BurnEngine`
//! directly — the engine accepts the canonical profile chains only (its build
//! validates the chain structurally), and a cam-isp example cannot reach the
//! burn engine anyway (cam-isp must not depend on cam-burn; the burn factory
//! is not registered by a plain `cam_isp::init()`). 3840×2160 INT16 in, the
//! post-CCM downscale halves the edge → 1920×1080 (FHD) out, FloatRgb display
//! format (comparable with the historical `bench_4k_to_fhd` numbers).
//!
//! The per-frame phase split comes from the engine's own `burn phases:` INFO
//! lines (throttled: frames 0-2, then every 10th):
//!   `run upload`  = PRE   (host→device staging of the raw frame)
//!   `run forward` = INFER (the IR-IR runtime graph)
//!   `run decode`  = POST  (output decode to the target format)
//! plus the rectifier/controller predict split and the deferred stats.
//!
//! Run (repo root, on device):
//!   cargo run --release -p cam-burn --example bench_4k_to_fhd --features wgpu
//!
//! Exits non-zero if the engine fails to build or any frame errors.

use cam_burn::engine::{BurnBackend, BurnEngine};
use cam_isp::engine::{IspEngine, ProcessParams};
use cam_isp::profile::PipelineProfile;
use std::time::Instant;

fn main() {
    let _ = env_logger::builder()
        .is_test(false)
        .filter_level(log::LevelFilter::Info)
        .try_init();

    let sensor_w = 3840u32;
    let sensor_h = 2160u32;
    let post_w = 1920u32; // FHD output (the profile's post-CCM downscale halves the edge)
    let post_h = 1080u32;
    let n_frames = 50;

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

    // The BurnEngine accepts the canonical profile chains only (its build
    // validates the chain structurally against LITE/MED/HEAVY/FUSED) — a
    // custom block chain like cam-isp's bench is `Unsupported` there. The
    // production shape is the LITE profile chain (what the device sessions
    // run): built at sensor dims, the post-CCM downscale halves the edge —
    // 3840x2160 in, 1920x1080 (FHD) out. Aux (stats) blocks included, as the
    // app's stats-on worker builds them.
    let profile = PipelineProfile::LITE;
    let mut blocks = profile.build_blocks(sensor_w, sensor_h, 0);
    assert!(!blocks.is_empty(), "LITE profile produced no blocks");
    let head = blocks.remove(0);
    let aux = profile.build_aux_blocks(sensor_h as i64, sensor_w as i64);
    blocks.extend(aux);

    let mut engine = BurnEngine::new(BurnBackend::Wgpu);
    let result = engine.build(head, blocks, None, 21);
    if let Err(ref e) = result {
        eprintln!("BurnEngine build FAILED: {e}");
    }
    result.unwrap();

    println!("Engine: burn_wgpu (BurnEngine, wgpu backend)");
    println!("Pipeline: LITE profile chain at sensor dims (+ aux stats blocks)");
    println!(
        "Input: {}x{} INT16 -> post-CCM downscale -> {}x{} (FHD)",
        sensor_w, sensor_h, post_w, post_h
    );
    println!("Warmup 3 + {} timed frames.", n_frames);
    println!("Phase split: the engine's `burn phases:` INFO lines above/below");
    println!("  run upload=PRE, run forward=INFER, run decode=POST");
    println!();

    let mut params = ProcessParams::new(sensor_w, sensor_h, &raw);
    params.target_width = post_w;
    params.target_height = post_h;
    params.sensor_max = 1023.0;
    params.output_format = cam_isp::engine::OutputFormat::FloatRgb;

    for _ in 0..3 {
        let _ = engine.process(&params);
    }

    let mut sum_ms = 0.0f64;
    let mut failures = 0;
    for i in 0..n_frames {
        let t0 = Instant::now();
        let result = engine.process(&params);
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        sum_ms += ms;
        match result {
            Ok(frame) => println!(
                "  [{:2}] {}x{:<4}  {:7.1}ms  ({} bytes)",
                i,
                frame.width,
                frame.height,
                ms,
                frame.data.len()
            ),
            Err(e) => {
                failures += 1;
                println!("  [{:2}] ERROR: {}  ({:.1}ms)", i, e, ms);
            }
        }
    }

    let avg_ms = sum_ms / n_frames as f64;
    let fps = n_frames as f64 / sum_ms * 1000.0;
    println!();
    println!("=== burn 4K->FHD Results (wgpu) ===");
    println!("  Average wall: {:.1}ms/frame  ({:.1} fps)", avg_ms, fps);
    println!("  Phase split: see the `burn phases:` lines (upload/forward/decode)");
    if failures > 0 {
        eprintln!("{}/{} frames failed", failures, n_frames);
        std::process::exit(1);
    }
}
