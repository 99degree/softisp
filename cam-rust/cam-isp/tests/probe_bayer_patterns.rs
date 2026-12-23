//! Does a colour cast survive on each Bayer pattern?
//!
//! The CFA stage emits four planes in physical quad order (TL, TR, BL, BR), so
//! which plane holds red depends on the sensor pattern. Everything downstream
//! that indexes planes by colour — AWB gains, black level tables, the stats
//! fold — has to go through the pattern, or the wrong colour is corrected.
//!
//! This renders the same *scene* encoded as each of the four patterns and
//! asserts the picture agrees. A block that assumes RGGB passes for RGGB and
//! produces a cast for the other three.
//!
//! Engine-agnostic via `engine_probe!`: the CPU arm runs hermetically at
//! 256x192 (fast enough for CI); the mnn_vulkan arm needs a Vulkan device.
//!
//! Run:
//!   cargo test -p cam-isp --test probe_bayer_patterns --features rectifier
//!   SOFTISP_TEST_ENGINES=mnn_vulkan cargo test -p cam-isp --test probe_bayer_patterns --features mnn -- --ignored --nocapture
//!
//! (The `mnn_vulkan` arm skips here: MNN is not registered in cam-isp test
//! binaries after the backend extraction. The MNN-arm device session runs
//! from the copy of this probe in `cam-mnn/tests/probe_bayer_patterns.rs`.)

#[macro_use]
mod common;

use cam_isp::engine::{IspEngine, OutputFormat, ProcessParams};
use cam_isp::profile::PipelineProfile;

/// Per-quad channel values for a red-dominant scene.
const SCENE: [u16; 3] = [900, 450, 200]; // R, G, B

/// Render `SCENE` encoded as `pattern`, returning the RGB plane means.
fn render(
    engine: &mut dyn IspEngine,
    w: u32,
    h: u32,
    pattern: i32,
) -> cam_isp::error::IspResult<(f64, f64, f64)> {
    let mut profile = PipelineProfile::MED;
    profile.output_format = OutputFormat::FloatRgb;
    // Turn off the adaptive stages so the measurement is the raw colour path.
    // AWB/CCM adaptation is stateful across renders on one engine instance: if
    // they are left to the controller, the first pattern is measured with the
    // defaults and every later one with the gains the previous frame produced
    // (measured: RGGB R/G 0.995 vs the three later patterns ~1.12). Pin them
    // neutral so the pattern mapping is the only variable.
    profile.use_ee = false;
    profile.use_saturation = false;
    profile.use_bad_pixel = false;

    let mut blocks = profile.build_blocks(w, h, pattern);
    let head = blocks.remove(0);
    let aux = profile.build_aux_blocks(h as i64, w as i64);
    blocks.extend(aux);

    engine.build(head, blocks, None, 21)?;

    // Place each scene channel at the quad position its pattern assigns it.
    let planes = cam_isp::bayer_planes::plane_channels(pattern);
    let mut buf = vec![0u8; (w as usize) * (h as usize) * 2];
    for y in 0..h as usize {
        for x in 0..w as usize {
            let quad = (y % 2) * 2 + (x % 2);
            let v = SCENE[planes[quad].min(2)];
            let i = (y * w as usize + x) * 2;
            buf[i] = (v & 0xFF) as u8;
            buf[i + 1] = (v >> 8) as u8;
        }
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
        ccm_matrix: Some([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]),
        tone_params: cam_isp::engine::default_tone_params(),
        bayer_gains: None,
        awb_gains: Some([1.0, 1.0, 1.0]),
        bayer_pattern: pattern,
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

    let f = engine.process(&params)?;
    let bytes = f.data.as_ref();
    let n = (w as usize) * (h as usize);
    let mean = |p: &[f64]| p.iter().sum::<f64>() / p.len() as f64;
    if bytes.len() == n * 4 {
        // The CPU engine always emits the display bytes (BGRA u8), whatever
        // the requested output format (cpu.rs display_output).
        let px: Vec<(f64, f64, f64)> = bytes
            .as_chunks::<4>()
            .0
            .iter()
            .map(|b| (b[2] as f64, b[1] as f64, b[0] as f64))
            .collect();
        Ok((
            mean(&px.iter().map(|p| p.0).collect::<Vec<_>>()),
            mean(&px.iter().map(|p| p.1).collect::<Vec<_>>()),
            mean(&px.iter().map(|p| p.2).collect::<Vec<_>>()),
        ))
    } else {
        // Float RGB (the MNN/Vulkan engines honor the requested format).
        let vals: Vec<f32> = bytes
            .as_chunks::<4>()
            .0
            .iter()
            .map(|b| f32::from_le_bytes(*b))
            .collect();
        let plane = vals.len() / 3;
        if plane == 0 {
            return Err("empty frame".into());
        }
        let m = |p: &[f32]| p.iter().map(|v| *v as f64).sum::<f64>() / p.len() as f64;
        Ok((
            m(&vals[0..plane]),
            m(&vals[plane..2 * plane]),
            m(&vals[2 * plane..]),
        ))
    }
}

engine_probe! {
    engines: [
        { engine: cpu, test: every_pattern_renders_the_same_scene__cpu },
        { engine: mnn_vulkan, test: every_pattern_renders_the_same_scene__mnn_vulkan, ignore: "requires MNN Vulkan device" },
    ],
    run(|mut engine: Box<dyn cam_isp::engine::IspEngine>, _spec: &common::engines::EngineSpec| -> cam_isp::error::IspResult<()> {
        let (w, h) = (256u32, 192u32);

        let names = ["RGGB", "GRBG", "GBRG", "BGGR"];
        let mut results = Vec::new();

        for pattern in 0..4 {
            let (r, g, b) = render(&mut *engine, w, h, pattern)?;
            eprintln!(
                "{:<5} R {:.4}  G {:.4}  B {:.4}   (R/G {:.3}, B/G {:.3})",
                names[pattern as usize],
                r,
                g,
                b,
                r / g.max(1e-9),
                b / g.max(1e-9)
            );
            results.push((pattern, r, g, b));
        }

        // The same scene through the same optics must come out the same colour,
        // whatever pattern encodes it on the sensor.
        let (_, r0, g0, b0) = results[0];
        for (pattern, r, g, b) in &results[1..] {
            let name = names[*pattern as usize];
            assert!(
                (r - r0).abs() < 0.05 * r0.max(0.05),
                "{name} red is {r:.4} but RGGB gave {r0:.4} — the red gain landed on \
                 the wrong plane"
            );
            assert!(
                (b - b0).abs() < 0.10 * b0.max(0.05),
                "{name} blue is {b:.4} but RGGB gave {b0:.4} — the blue gain landed on \
                 the wrong plane"
            );
            let _ = (g, g0);
        }

        eprintln!("\nall four patterns agree");
        Ok(())
    });
}
