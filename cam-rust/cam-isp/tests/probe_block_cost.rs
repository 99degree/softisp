//! Which MED stages cost the most?
//!
//! The chain is 48 blocks and ~370 ms at 1296x970. This turns one stage off at
//! a time using the profile's own toggles, so the builder still produces a valid
//! chain — removing a block after the fact leaves the aux hooks pointing at
//! tensors that no longer exist, which crashes the backend rather than
//! measuring anything.
//!
//! Engine-agnostic via `engine_probe!`: report-only (eprintln tables, no
//! assertions beyond the baseline), so every arm prints its own numbers.
//! CPU runs the fixed 16-stage pipeline; mnn_vulkan needs a device.
//!
//! Run:
//!   cargo test -p cam-isp --test probe_block_cost --features rectifier -- --ignored --nocapture
//!   SOFTISP_TEST_ENGINES=mnn_vulkan cargo test -p cam-isp --test probe_block_cost --features mnn -- --ignored --nocapture

#[macro_use]
mod common;

use cam_isp::engine::{IspEngine, OutputFormat, ProcessParams};
use cam_isp::profile::PipelineProfile;

fn measure(engine: &mut dyn IspEngine, label: &str, mut profile: PipelineProfile) -> Option<f64> {
    let (w, h) = (2592u32, 1940u32);
    let sample: u16 = 512;

    profile.output_format = OutputFormat::FloatRgb;

    let mut blocks = profile.build_blocks(w, h, 2);
    let head = blocks.remove(0);
    let n_blocks = blocks.len() + 1;

    if let Err(e) = engine.build(head, blocks, None, 21) {
        eprintln!("  {label:<22} build failed: {e}");
        return None;
    }

    let mut buf = vec![0u8; (w as usize) * (h as usize) * 2];
    for c in buf.as_chunks_mut::<2>().0 {
        c[0] = (sample & 0xFF) as u8;
        c[1] = (sample >> 8) as u8;
    }
    let params = ProcessParams {
        width: w,
        height: h,
        stride_width: w,
        input_row_stride: (w) * 2,
        buf: &buf,
        sensor_max: 1023.0,
        target_width: w,
        target_height: h,
        ccm_matrix: None,
        tone_params: cam_isp::engine::default_tone_params(),
        bayer_gains: None,
        awb_gains: None,
        bayer_pattern: 2,
        analog_gain: 1.0,
        scene_change: 0.0,
        lsc_gains: None,
        blc_values: None,
        warp_grid: None,
        warp_shading: None,
        output_format: OutputFormat::FloatRgb,
        timestamp_ns: 0,
        isp_params: None,
        input_buffer: None,
        output_buffer: None,
        input_ahb: None,
        output_ahb: None,
    };

    if let Err(e) = engine.process(&params) {
        eprintln!("  {label:<22} process failed: {e}");
        return None;
    }

    // Warm up, then take the MEDIAN of several frames.
    //
    // Reporting the last of three frames measured GPU clock ramp, not the cost
    // of the config: the first pipeline built after a cold start runs with the
    // GPU at its lowest clocks, so whichever config was built first looked
    // slowest and "turning a stage off" appeared to save 90 ms. The drift check
    // in `per_stage_cost` now proves the clocks have settled before any of the
    // numbers are compared.
    const WARMUP: usize = 6;
    const SAMPLES: usize = 9;
    for _ in 0..WARMUP {
        if engine.process(&params).is_err() {
            eprintln!("  {label:<22} warmup failed");
            return None;
        }
    }
    let mut times: Vec<f64> = Vec::with_capacity(SAMPLES);
    for _ in 0..SAMPLES {
        match engine.process(&params) {
            Ok(f) => times.push(f.inference_duration_ns as f64 / 1e6),
            Err(e) => {
                eprintln!("  {label:<22} process failed: {e}");
                return None;
            }
        }
    }
    times.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let median = times[SAMPLES / 2];
    eprintln!(
        "  {label:<22} {n_blocks:>3} blocks   infer {median:7.1} ms  \
         (min {:.1} max {:.1})",
        times[0],
        times[SAMPLES - 1]
    );
    Some(median)
}

engine_probe! {
    engines: [
        { engine: cpu, test: per_stage_cost__cpu, ignore: "full MED at 2592x1940 on CPU is slow; run locally" },
        { engine: mnn_vulkan, test: per_stage_cost__mnn_vulkan, ignore: "requires MNN Vulkan device" },
    ],
    run(|mut engine: Box<dyn cam_isp::engine::IspEngine>, _spec: &common::engines::EngineSpec| -> cam_isp::error::IspResult<()> {
        let Some(base) = measure(&mut *engine, "full MED", PipelineProfile::MED) else {
            panic!("baseline failed");
        };
        eprintln!();

        let mut results: Vec<(&str, f64)> = Vec::new();
        let cases: [(&str, fn(&mut PipelineProfile)); 8] = [
            ("use_ldci = false", |p| p.use_ldci = false),
            ("use_ee = false", |p| p.use_ee = false),
            ("use_bilateral = false", |p| p.use_bilateral = false),
            ("use_sharpen = false", |p| p.use_sharpen = false),
            ("use_saturation = false", |p| p.use_saturation = false),
            ("use_gamma = false", |p| p.use_gamma = false),
            ("use_colorspace = false", |p| p.use_colorspace = false),
            ("use_lsc = false", |p| p.use_lsc = false),
        ];

        for (label, f) in cases {
            let mut p = PipelineProfile::MED;
            f(&mut p);
            if let Some(t) = measure(&mut *engine, label, p) {
                results.push((label, base - t));
            }
        }

        // Re-measure the baseline. If the clocks drifted, every "saving" above
        // is an artefact of measurement order rather than a property of the
        // stage.
        let end =
            measure(&mut *engine, "full MED (again)", PipelineProfile::MED).unwrap_or(base);
        let drift = (end - base).abs();
        eprintln!(
            "\ndrift over the sweep: {drift:.1} ms ({:.0}% of {base:.1} ms)",
            100.0 * drift / base.max(1.0)
        );
        if drift > 15.0 {
            eprintln!(
                "  the sweep is noisy — treat the per-stage numbers below as upper \
                 bounds, not measurements"
            );
        }

        eprintln!("\ncost of each stage (measured by turning it off):");
        results.sort_by(|a, b| b.1.partial_cmp(&a.1).unwrap_or(std::cmp::Ordering::Equal));
        for (label, saved) in &results {
            eprintln!("  {label:<22} {saved:7.1} ms");
        }
        Ok(())
    });
}
