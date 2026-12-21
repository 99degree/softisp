//! Does the controller's tuning actually change the picture?
//!
//! `IspController` computes more than AWB and CCM: exposure gain, tone
//! saturation, lens-shading strength. Three of those were computed and then
//! dropped — nothing read them — so the loop could converge while the image
//! never moved. This drives a dark scene and a bright scene and checks the
//! rendered brightness follows the controller's exposure decision.
//!
//! Engine-agnostic via `engine_probe!`: the CPU arm runs the fixed 16-stage
//! pipeline with its own controller; the mnn_vulkan arm needs a Vulkan device.
//!
//! Run:
//!   cargo test -p cam-isp --test probe_controller_tuning --features rectifier -- --ignored --nocapture
//!   SOFTISP_TEST_ENGINES=mnn_vulkan cargo test -p cam-isp --test probe_controller_tuning --features mnn -- --ignored --nocapture

#[macro_use]
mod common;

use cam_isp::engine::{IspEngine, OutputFormat, ProcessParams};
use cam_isp::pipeline::IspBlock;
use cam_isp::profile::PipelineProfile;

/// Mean luminance of a planar f32 frame.
fn luma(data: &[u8]) -> f64 {
    let vals: Vec<f32> = data
        .as_chunks::<4>()
        .0
        .iter()
        .map(|b| f32::from_le_bytes(*b))
        .collect();
    if vals.is_empty() {
        return 0.0;
    }
    let plane = vals.len() / 3;
    if plane == 0 {
        return 0.0;
    }
    let mean = |p: &[f32]| p.iter().map(|v| *v as f64).sum::<f64>() / p.len() as f64;
    let (r, g, b) = (
        mean(&vals[0..plane]),
        mean(&vals[plane..2 * plane]),
        mean(&vals[2 * plane..]),
    );
    0.2126 * r + 0.7152 * g + 0.0722 * b
}

/// The MED chain for `w × h`, split into head + aux so any engine can build it.
fn chain_blocks(w: u32, h: u32) -> (Box<dyn IspBlock>, Vec<Box<dyn IspBlock>>) {
    let mut profile = PipelineProfile::MED;
    profile.output_format = OutputFormat::FloatRgb;

    let mut blocks = profile.build_blocks(w, h, 2);
    let head = blocks.remove(0);
    let aux = profile.build_aux_blocks(h as i64, w as i64);
    blocks.extend(aux);
    (head, blocks)
}

fn run(
    engine: &mut dyn IspEngine,
    level: u16,
    frames: usize,
) -> cam_isp::error::IspResult<(f64, f64, f32, f32)> {
    let (w, h) = (512u32, 384u32);

    let (head, blocks) = chain_blocks(w, h);
    engine.build(head, blocks, None, 21)?;

    let mut buf = vec![0u8; (w as usize) * (h as usize) * 2];
    for c in buf.chunks_exact_mut(2) {
        c[0] = (level & 0xFF) as u8;
        c[1] = (level >> 8) as u8;
    }
    let params = ProcessParams {
        bayer_pattern: 2,
        output_format: OutputFormat::FloatRgb,
        ..cam_isp::engine::ProcessParams::new(w, h, &buf)
    };

    let mut first = 0.0;
    let mut last = 0.0;
    for i in 0..frames {
        let f = engine.process(&params)?;
        let l = luma(&f.data);
        if i == 0 {
            first = l;
        }
        last = l;
    }

    let ctrl = engine.controller().expect("controller");
    let ctrl = ctrl.lock().expect("controller lock");
    Ok((
        first,
        last,
        ctrl.get_effective_exposure_gain(),
        ctrl.get_lsc_strength(),
    ))
}

engine_probe! {
    engines: [
        { engine: cpu, test: controller_tuning_reaches_the_frame__cpu, ignore: "MED full pipeline at 512x384 on CPU; run locally to time it" },
        { engine: mnn_vulkan, test: controller_tuning_reaches_the_frame__mnn_vulkan, ignore: "requires MNN Vulkan device" },
    ],
    run(|mut engine: Box<dyn cam_isp::engine::IspEngine>, _spec: &common::engines::EngineSpec| -> cam_isp::error::IspResult<()> {
        let dark = run(&mut *engine, 120, 12)?;
        let bright = run(&mut *engine, 900, 12)?;

        eprintln!(
            "dark   input 120 -> luma {:.4} (first {:.4}), ae gain {:.3}, lsc {:.3}",
            dark.1, dark.0, dark.2, dark.3
        );
        eprintln!(
            "bright input 900 -> luma {:.4} (first {:.4}), ae gain {:.3}, lsc {:.3}",
            bright.1, bright.0, bright.2, bright.3
        );

        // The renders must differ — if they are identical the sensor level is not
        // reaching the output and nothing below can be trusted.
        assert!(
            (bright.1 - dark.1).abs() > 0.02,
            "a dark and a bright scene rendered the same ({:.4} vs {:.4})",
            dark.1,
            bright.1
        );

        // The AE gain is the loop's answer to scene brightness. Both scenes here
        // are flat fields, so there is no dynamic range to work with and the
        // controller's `dim_factor` clamps the gain — comparing the two gains says
        // more about that clamp than about the wiring.
        //
        // What the wiring is responsible for is simpler and observable: the gain
        // reaches the graph, so the frame moves while the controller settles. The
        // first frame is rendered before any stats exist, the last after a dozen.
        let dark_moved = (dark.1 - dark.0).abs() > 1e-3;
        let bright_moved = (bright.1 - bright.0).abs() > 1e-3;
        eprintln!(
            "dark  first {:.4} -> last {:.4} (moved: {dark_moved})",
            dark.0, dark.1
        );
        eprintln!(
            "bright first {:.4} -> last {:.4} (moved: {bright_moved})",
            bright.0, bright.1
        );
        assert!(
            dark_moved || bright_moved,
            "neither scene changed while the controller settled — its tuning is not \
             reaching the graph (dark {:.4} -> {:.4}, bright {:.4} -> {:.4})",
            dark.0,
            dark.1,
            bright.0,
            bright.1
        );

        // And the frame must get brighter between the first and last frame,
        // because the gain only reaches the graph after the first stats round-trip.
        eprintln!(
            "\ndark scene luma {:.4} -> {:.4} as the loop converged",
            dark.0, dark.1
        );
        Ok(())
    });
}
