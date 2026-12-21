//! Does the statistics reduction get cheaper, and are its answers the same?
//!
//! Channel means and tone stats now box-average their input before reducing. A mean
//! is exact under that filter, and min/max/masks of a smooth frame barely move — so
//! the question is whether the numbers survive and what the traversal saves.
//!
//! The extent-monotonicity invariant runs engine-free (no engine, no feature
//! gate). The render half is engine-agnostic via `engine_probe!`: the CPU arm
//! runs hermetically at a small default size; the mnn_vulkan arm needs a
//! device.
//!
//! Run:
//!   cargo test -p cam-mnn --test probe_stats_reduce
//!   # device session (MNN arm):
//!   SOFTISP_TEST_ENGINES=mnn_vulkan cargo test -p cam-mnn --test probe_stats_reduce \
//!       -- --ignored --nocapture --test-threads=1
//!
//! (C3 copy of `cam-rust/cam-isp/tests/probe_stats_reduce.rs` — plan §9.5
//! fallback: the MNN arm runs here, where cam-mnn registers the engines
//! natively. The cam-isp original's `mnn_vulkan` arm skips as unregistered.
//! Keep the two copies in sync.)
//!
//! Overrides:
//!   STATS_W / STATS_H   frame size (default 256x192 — keep the CPU arm
//!                       CI-fast; the original probe ran 1296x970)

#[macro_use]
mod common;

use cam_isp::engine::{IspEngine, OutputFormat};
use cam_isp::pipeline::{GraphComposer, IspBlock};
use cam_isp::profile::PipelineProfile;

fn env_u32(key: &str, default: u32) -> u32 {
    std::env::var(key)
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(default)
}

fn stats_sizes() -> (u32, u32) {
    (env_u32("STATS_W", 256), env_u32("STATS_H", 192))
}

/// The stats variants under test: full resolution, half edge, quarter edge —
/// the original 1296x970 probe's [0, 648, 324], derived from the current
/// width so they stay meaningful at any override size.
fn stats_variants(width: u32) -> [u32; 3] {
    [0, width / 2, width / 4]
}

/// The shared statistics downscale must never grow the chain: every stats
/// block reads the one pooled tensor at or below the source extents.
/// Engine-free and ungated — the graph geometry alone carries the invariant.
#[test]
fn stats_reduce_extents_monotonic() {
    let (w, h) = stats_sizes();
    for stats_max in stats_variants(w) {
        let mut profile = PipelineProfile::FUSED;
        profile.opset_mode = 2;
        profile.stats_downscale_max = stats_max;

        let mut blocks = profile.build_blocks(w, h, 2);
        let head = blocks.remove(0);
        let aux = profile.build_aux_blocks(h as i64, w as i64);

        let refs: Vec<&dyn IspBlock> = std::iter::once(head.as_ref())
            .chain(blocks.iter().map(|b| b.as_ref()))
            .chain(aux.iter().map(|b| b.as_ref()))
            .collect();
        let issues = GraphComposer::check_extent_monotonicity(&refs);
        assert!(
            issues.is_empty(),
            "stats_max={stats_max}: extent violations: {issues:?}"
        );
    }
}

struct Out {
    ms: f64,
    mean: f64,
    measured: bool,
    calib: Option<[f32; 24]>,
}

fn run_one(
    engine: &mut dyn IspEngine,
    w: u32,
    h: u32,
    stats_max: u32,
    raw: &[u8],
) -> cam_isp::error::IspResult<Out> {
    let mut profile = PipelineProfile::FUSED;
    profile.output_format = OutputFormat::FloatRgb;
    profile.opset_mode = 2;
    profile.stats_downscale_max = stats_max;

    let mut blocks = profile.build_blocks(w, h, 2);
    let head = blocks.remove(0);
    let aux = profile.build_aux_blocks(h as i64, w as i64);
    blocks.extend(aux);
    engine.build(head, blocks, None, 21)?;

    let params = common::params::Builder::new(w, h, raw)
        .with_output_format(OutputFormat::FloatRgb)
        .with_bayer_pattern(2)
        .build();

    for _ in 0..8 {
        engine.process(&params)?;
    }
    let mut timings = Vec::new();
    let mut last = None;
    for _ in 0..11 {
        let frame = engine.process(&params)?;
        timings.push(frame.total_duration_ns as f64 / 1e6);
        last = Some(frame);
    }
    let frame = last.expect("eleven frames were just pushed");
    timings.sort_by(|a, b| a.partial_cmp(b).unwrap_or(std::cmp::Ordering::Equal));
    let aux = frame.aux.as_ref();
    Ok(Out {
        ms: timings[timings.len() / 2],
        mean: common::frames::frame_mean(&frame).unwrap_or(f64::NAN),
        measured: aux.map(|a| a.stats_measured).unwrap_or(false),
        calib: aux.and_then(|a| a.calibration_stats),
    })
}

engine_probe! {
    engines: [
        { engine: cpu, test: stats_reduce__cpu, need: { |spec: &common::engines::EngineSpec| spec.stats_aux } },
        { engine: mnn_vulkan, test: stats_reduce__mnn_vulkan, need: { |spec: &common::engines::EngineSpec| spec.stats_aux }, ignore: "requires MNN Vulkan device" },
    ],
    run(|engine: Box<dyn cam_isp::engine::IspEngine>, spec: &common::engines::EngineSpec| -> cam_isp::error::IspResult<()> {
        let _ = env_logger::builder()
            .filter_level(log::LevelFilter::Warn)
            .is_test(false)
            .try_init();

        let (w, h) = stats_sizes();
        let raw = cam_isp::synth_bayer::bayer_color_diffuse(w, h);

        eprintln!(
            "\n{:<14} {:>9} {:>8}  {:>9}  {}",
            "stats", "ms", "frame", "measured", "calibration[0..3]"
        );
        let mut current = Some(engine);
        for stats_max in stats_variants(w) {
            // One engine per graph: stats_downscale_max changes the stats
            // subgraph, and MNN sessions are not rebuilt in place.
            let mut engine = current.take().unwrap_or_else(|| {
                common::engines::make_engine(spec.name)
                    .expect("engine_probe resolved this engine; the registry is static")
            });
            let out = run_one(&mut *engine, w, h, stats_max, &raw)?;
            assert!(
                out.measured,
                "{}: stats_measured must be true for every frame",
                spec.name
            );
            let tag = if stats_max == 0 {
                "full".to_string()
            } else {
                format!("{stats_max} edge")
            };
            eprintln!(
                "{tag:<14} {:>9.1} {:>8.4}  {:>9}  {}",
                out.ms,
                out.mean,
                out.measured,
                match out.calib {
                    Some(c) => format!("[{:.4},{:.4},{:.4}]", c[0], c[1], c[2]),
                    None => "none".to_string(),
                }
            );
        }
        eprintln!(
            "\n`frame` is the displayed picture and must not move: only the statistics\n\
             source changes. The means are what the controller consumes."
        );
        Ok(())
    });
}
