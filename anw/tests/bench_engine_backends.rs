//! On-device A/B benchmark of the ISP engine backends on one synthetic
//! RAW16 stream: `burn_cpu`, `burn_vulkan` (with the `burn-vulkan` feature)
//! and `mnn_vulkan`.
//!
//! Deliberately `#[ignore]`d: it needs a Vulkan device and the bundled MNN
//! runtime libraries, so it is not part of the hermetic default suite.
//!
//! Run on the device from the workspace root:
//!
//! ```text
//! cargo test -p softisp-anw --features "burn burn-vulkan" \
//!   --test bench_engine_backends -- --ignored --nocapture
//! ```

// With `burn-dynamic` there is no cam-burn to link, so the Burn benchmark
// blocks below compile out and leave their helpers unused.
#![cfg_attr(not(feature = "burn-static"), allow(dead_code, unused_mut))]

use std::time::Instant;

use cam_isp::engine::{IspEngine, ProcessParams};
use cam_isp::pipeline::BlockOpsetMode;
use cam_isp::profile::PipelineProfile;

const WIDTH: u32 = 1920;
const HEIGHT: u32 = 1080;
const OPCODE_VERSION: i64 = 21;
const WARMUP: usize = 5;
const ITERS: usize = 20;

/// Deterministic RAW16 frame: vertical gradient plus a checker so demosaic
/// and tone paths see structure instead of a constant field.
fn synth_raw16() -> Vec<u8> {
    let mut raw = Vec::with_capacity((WIDTH * HEIGHT * 2) as usize);
    for y in 0..HEIGHT {
        for x in 0..WIDTH {
            let base = 64 + ((x * 37 + y * 11) % 3000) as u16;
            let checker = if ((x / 32) + (y / 32)) % 2 == 0 {
                0
            } else {
                512
            };
            let value = (base + checker).min(1023);
            raw.extend_from_slice(&value.to_le_bytes());
        }
    }
    raw
}

/// One engine's block chain for the LITE profile, built at the frame size.
///
/// `primitive` retargets every block to plain ONNX primitives, which
/// `BurnPipeline` requires; MNN composes whatever the blocks emit and is
/// handed the default modes, mirroring the app.
fn chain(
    primitive: bool,
) -> (
    Box<dyn cam_isp::pipeline::IspBlock>,
    Vec<Box<dyn cam_isp::pipeline::IspBlock>>,
) {
    let profile = PipelineProfile::LITE;
    let mut blocks = profile.build_blocks(WIDTH, HEIGHT, 0);
    blocks.extend(profile.build_aux_blocks(HEIGHT as i64, WIDTH as i64));
    if primitive {
        for block in &mut blocks {
            block.set_opset_mode(BlockOpsetMode::Primitive);
        }
    }
    let head = blocks.remove(0);
    (head, blocks)
}

struct Row {
    backend: &'static str,
    build_ms: f64,
    first_ms: f64,
    avg_ms: f64,
    infer_avg_ms: f64,
    mean: f32,
    nonblack: bool,
}

/// Warm up, then time `ITERS` `process()` calls on a shared params object.
fn bench(
    backend: &'static str,
    engine: &mut Box<dyn IspEngine>,
    params: &ProcessParams<'_>,
    build: impl FnOnce(&mut Box<dyn IspEngine>),
) -> Row {
    println!("[bench] {backend}: building block chain...");
    let t_build = Instant::now();
    build(engine);
    let build_ms = t_build.elapsed().as_secs_f64() * 1e3;
    println!("[bench] {backend}: build done ({build_ms:.1} ms), first frame...");

    let t_first = Instant::now();
    let first = engine.process(params).expect("first frame");
    let first_ms = t_first.elapsed().as_secs_f64() * 1e3;
    println!("[bench] {backend}: first frame {first_ms:.1} ms, warmup + timed loop...");
    for _ in 1..WARMUP {
        engine.process(params).expect("warmup frame");
    }

    let mut infer_ns = 0u128;
    let mut phase_ns = [0u128; 5];
    let mut last = first;
    let t = Instant::now();
    for _ in 0..ITERS {
        last = engine.process(params).expect("bench frame");
        infer_ns += u128::from(last.inference_duration_ns);
        if let Some(timing) = last.aux.as_ref().and_then(|aux| aux.timing.as_ref()) {
            phase_ns[0] += u128::from(timing.setup_ns);
            phase_ns[1] += u128::from(timing.tensor_upload_ns);
            phase_ns[2] += u128::from(timing.inference_ns);
            phase_ns[3] += u128::from(timing.output_copy_ns);
            phase_ns[4] += u128::from(timing.readback_ns);
        }
    }
    let avg_ms = t.elapsed().as_secs_f64() * 1e3 / ITERS as f64;
    println!("[bench] {backend}: timed loop done (avg {avg_ms:.2} ms)");
    let infer_avg_ms = infer_ns as f64 / ITERS as f64 / 1e6;
    if phase_ns != [0u128; 5] {
        let ms = |v: u128| v as f64 / ITERS as f64 / 1e6;
        println!(
            "[bench] {backend}: phases setup {:.2} + upload {:.2} + forward {:.2} + decode {:.2} (stats {:.2} + frame {:.2}) ms",
            ms(phase_ns[0]),
            ms(phase_ns[1]),
            ms(phase_ns[2]),
            ms(phase_ns[3] + phase_ns[4]),
            ms(phase_ns[4]),
            ms(phase_ns[3])
        );
    }

    let pixels: &[u8] = if !last.data.is_empty() {
        &last.data
    } else if let Some(f) = last.float_data.as_ref() {
        // Fall back to the float path: compare on a byte view of the values.
        return Row {
            backend,
            build_ms,
            first_ms,
            avg_ms,
            infer_avg_ms,
            mean: f.iter().sum::<f32>() / f.len().max(1) as f32,
            nonblack: f.iter().any(|v| *v > 0.0),
        };
    } else {
        panic!("{backend}: engine returned neither host nor float pixels");
    };
    let sum: u64 = pixels.iter().map(|&v| u64::from(v)).sum();
    if pixels.len() >= 32 {
        let hex: Vec<String> = pixels[..16].iter().map(|b| format!("{b:02x}")).collect();
        println!(
            "[bench] {backend}: {} bytes, first bytes {}",
            pixels.len(),
            hex.join(" ")
        );
    }
    println!(
        "[bench] {backend}: frame {}x{}, aux={}, float_data={}",
        last.width,
        last.height,
        last.aux.is_some(),
        last.float_data
            .as_ref()
            .map(|f| f.len())
            .unwrap_or_default()
    );
    if let Some(tone) = last.aux.as_ref().and_then(|a| a.tone_stats) {
        println!(
            "[bench] {backend}: tone stats [mean, min, max] = [{:.4}, {:.4}, {:.4}]",
            tone[0], tone[1], tone[2]
        );
    } else {
        println!("[bench] {backend}: tone stats unavailable");
    }
    if let Some(means) = last.aux.as_ref().and_then(|a| a.channel_means) {
        println!(
            "[bench] {backend}: channel means [{:.4}, {:.4}, {:.4}]",
            means[0], means[1], means[2]
        );
    }
    if std::env::var_os("SOFTISP_BENCH_DUMP").is_some() {
        let path = format!(".tmp/bench_{backend}.packed");
        std::fs::write(&path, pixels).expect("dump packed output");
        println!("[bench] {backend}: dumped {} bytes to {path}", pixels.len());
    }
    Row {
        backend,
        build_ms,
        first_ms,
        avg_ms,
        infer_avg_ms,
        mean: sum as f32 / pixels.len().max(1) as f32,
        nonblack: pixels.iter().any(|&v| v > 0),
    }
}

fn print_rows(rows: &[Row]) {
    println!("\n=== engine backend benchmark ({WIDTH}x{HEIGHT} RAW16, LITE, {ITERS} iters after {WARMUP} warmup) ===");
    println!(
        "{:<14} {:>10} {:>10} {:>10} {:>12} {:>9} {:>8}",
        "backend", "build ms", "1st ms", "avg ms", "infer ms", "mean", "nonblack"
    );
    for r in rows {
        println!(
            "{:<14} {:>10.1} {:>10.1} {:>10.2} {:>12.2} {:>9.1} {:>8}",
            r.backend, r.build_ms, r.first_ms, r.avg_ms, r.infer_avg_ms, r.mean, r.nonblack
        );
    }
    println!("=========================================================\n");
}

#[test]
#[ignore = "on-device benchmark: needs Vulkan + bundled MNN runtime"]
fn bench_backends() {
    println!("[bench] cam_isp::init...");
    // cubecl/wgpu log through the `log` facade; without a logger their feature
    // dumps and adapter info are silently dropped, which hides exactly why a
    // backend selects a compilation path.
    let _ = env_logger::builder()
        .filter_level(log::LevelFilter::Debug)
        .parse_default_env()
        .try_init();
    cam_isp::init();
    #[cfg(feature = "burn-static")]
    {
        println!("[bench] cam_burn::register_factories...");
        cam_burn::register_factories();
    }

    println!("[bench] synthesizing {WIDTH}x{HEIGHT} RAW16 frame...");
    let raw = synth_raw16();
    let mut params = ProcessParams::new(WIDTH, HEIGHT, &raw);
    // `ProcessParams::new` defaults to `Bgra`, but the LITE profile builds its
    // DisplayBlock as `PackedRgb` — burn decodes with `params.output_format`
    // while mnn follows the graph, so leaving the default makes the two rows
    // different byte layouts that cannot be compared by `mean`.
    params.output_format = cam_isp::engine::OutputFormat::PackedRgb;
    println!("[bench] frame ready, starting backends");
    let mut rows: Vec<Row> = Vec::new();

    #[cfg(feature = "burn-static")]
    {
        let mut engine: Box<dyn IspEngine> =
            Box::new(cam_burn::BurnEngine::new(cam_burn::BurnBackend::Cpu));
        rows.push(bench("burn_cpu", &mut engine, &params, |e| {
            let (head, tail) = chain(true);
            e.build(head, tail, None, OPCODE_VERSION)
                .expect("burn_cpu build");
        }));

        #[cfg(feature = "burn-vulkan")]
        {
            let mut engine: Box<dyn IspEngine> =
                Box::new(cam_burn::BurnEngine::new(cam_burn::BurnBackend::Vulkan));
            rows.push(bench("burn_vulkan", &mut engine, &params, |e| {
                let (head, tail) = chain(true);
                e.build(head, tail, None, OPCODE_VERSION)
                    .expect("burn_vulkan build");
            }));
        }
    }

    #[cfg(feature = "mnn")]
    {
        use cam_isp::mnnengine::{MnnBackend, MnnEngine};
        let mut engine: Box<dyn IspEngine> = Box::new(MnnEngine::new(MnnBackend::Vulkan));
        // Mirror the app's engine-A setup so stats cost is comparable to the
        // burn chains, which always run their aux blocks.
        let mnn = engine
            .as_any_mut()
            .downcast_mut::<MnnEngine>()
            .expect("mnn downcast");
        let profile = PipelineProfile::LITE;
        mnn.set_normalizes_at_input(!profile.normalize_at_display);
        mnn.set_stats_enabled(true);
        rows.push(bench("mnn_vulkan", &mut engine, &params, |e| {
            let (head, tail) = chain(false);
            e.build(head, tail, None, OPCODE_VERSION)
                .expect("mnn_vulkan build");
        }));
    }

    assert!(!rows.is_empty(), "no backend was built");
    for r in &rows {
        assert!(r.nonblack, "{} produced a black frame", r.backend);
        assert!(
            r.avg_ms.is_finite() && r.avg_ms > 0.0,
            "{} timing",
            r.backend
        );
    }
    print_rows(&rows);
}
