//! Hermetic tests for the Bayer scene generator (M1).
//!
//! No device, GPU, network, or sensor corpus required: the captured-source
//! tests skip gracefully when the corpus is absent (the corpus lives outside
//! git — imagery rule — so a fresh checkout has none).
//!
//! Run with: `cargo test -p cam-isp --test test_scene_generator`

use std::path::PathBuf;

use cam_isp::scene_generator::{
    corpus_roots, CapturedSpec, SceneConfig, SceneError, SceneGenerator, SceneSource, SynthKind,
};

const W: u32 = 32;
const H: u32 = 24;

fn gen(kind: SynthKind) -> SceneGenerator {
    SceneGenerator::new(SceneSource::Synthetic(kind, W, H), SceneConfig::default())
        .expect("synthetic scene must construct")
}

fn pixels(buf: &[u8]) -> Vec<u16> {
    buf.as_chunks::<2>()
        .0
        .iter()
        .map(|c| u16::from_le_bytes(*c))
        .collect()
}

#[test]
fn determinism_same_seed_same_frame_idx() {
    let a = gen(SynthKind::Rainbow);
    let b = gen(SynthKind::Rainbow);
    assert_eq!(a.next_frame(123), b.next_frame(123));
    // The same generator is a pure function of frame_idx.
    assert_eq!(a.next_frame(7), a.next_frame(7));
}

#[test]
fn determinism_different_seeds_diverge() {
    let cfg_a = SceneConfig {
        seed: 1,
        ..SceneConfig::default()
    };
    let cfg_b = SceneConfig {
        seed: 2,
        ..SceneConfig::default()
    };
    let a = SceneGenerator::new(SceneSource::Synthetic(SynthKind::Maze, W, H), cfg_a).unwrap();
    let b = SceneGenerator::new(SceneSource::Synthetic(SynthKind::Maze, W, H), cfg_b).unwrap();
    // Different seeds derive different phases, so the drifting scene differs.
    assert_ne!(a.next_frame(100), b.next_frame(100));
}

#[test]
fn variation_actually_varies() {
    let g = gen(SynthKind::ColorDiffuse);
    assert_ne!(g.next_frame(0), g.next_frame(300));
}

#[test]
fn variation_is_smooth() {
    let g = gen(SynthKind::Stress);
    let mut prev = g.next_frame(0);
    let mut max_delta: i64 = 0;
    let mut total_delta: i64 = 0;
    for idx in 1..200u64 {
        let cur = g.next_frame(idx);
        assert_eq!(cur.len(), prev.len());
        let (p, c) = (pixels(&prev), pixels(&cur));
        for (a, b) in p.iter().zip(c.iter()) {
            let d = (*a as i64 - *b as i64).abs();
            max_delta = max_delta.max(d);
            total_delta += d;
        }
        prev = cur;
    }
    // Default config: periods >= 600, drifts <= 0.10, so the per-frame
    // change is O(drift * 2π / period * 65535) ≈ a couple hundred counts at
    // worst (gamma curvature adds a little). 1024 leaves generous headroom
    // while still catching a per-frame-random jump (which would be O(65535)
    // or a period collapse).
    assert!(total_delta > 0, "variation must actually move");
    assert!(
        max_delta <= 1024,
        "max per-frame delta {max_delta} exceeds the smoothness bound"
    );
}

#[test]
fn extreme_config_saturates_without_leaving_u16() {
    // Extreme drifts + tiny periods: gains/exposure/cross-term all push hard,
    // the clamp must saturate at 0/65535 instead of wrapping or panicking.
    let cfg = SceneConfig {
        seed: 7,
        wb_period: 2,
        tone_period: 3,
        gamma_period: 5,
        color_period: 7,
        wb_drift: 2.0,
        exposure_drift: 2.0,
        gamma_drift: 1.9,
        color_drift: 2.0,
        ..SceneConfig::default()
    };
    let g = SceneGenerator::new(SceneSource::Synthetic(SynthKind::Stress, W, H), cfg).unwrap();
    let mut saw_saturation = false;
    for idx in 0..64u64 {
        let f = g.next_frame(idx);
        assert_eq!(f.len(), (W * H * 2) as usize);
        for v in pixels(&f) {
            // The saturation check is the rail detection below — a u16 upper
            // bound is vacuous by construction; what matters is that the
            // transform's clamp engages (values pin at the rails) rather than
            // the f32 math overflowing somewhere.
            if v == 65535 {
                saw_saturation = true;
            }
        }
    }
    assert!(
        saw_saturation,
        "extreme config should drive some pixels to the 65535 rail"
    );
}

#[test]
fn all_kinds_produce_valid_size_frames_under_variation() {
    for kind in SynthKind::ALL {
        let g = gen(kind);
        assert_eq!(g.width(), W);
        assert_eq!(g.height(), H);
        for idx in [0u64, 1, 37, 999] {
            let f = g.next_frame(idx);
            assert_eq!(
                f.len(),
                (W * H * 2) as usize,
                "kind {} idx {idx} produced {} bytes",
                kind.name(),
                f.len()
            );
        }
    }
}

#[test]
fn frame_size_matches_dimensions() {
    for (w, h) in [(1u32, 1u32), (7, 5), (64, 48), (129, 3)] {
        let g = SceneGenerator::new(
            SceneSource::Synthetic(SynthKind::Rainbow, w, h),
            SceneConfig::default(),
        )
        .expect("constructs");
        assert_eq!(g.next_frame(3).len(), (w * h * 2) as usize, "{w}x{h}");
    }
}

#[test]
fn zero_size_is_an_error_not_a_panic() {
    match SceneGenerator::new(
        SceneSource::Synthetic(SynthKind::Maze, 0, 16),
        SceneConfig::default(),
    ) {
        Err(err) => assert!(matches!(err, SceneError::InvalidSize(0, 16))),
        Ok(_) => panic!("zero size must error"),
    }
}

#[test]
fn captured_missing_corpus_is_an_error_not_a_panic() {
    // A dir override that cannot exist keeps this hermetic regardless of
    // whether a real corpus is present.
    let spec = CapturedSpec {
        name: "no_such_sensor_xyz".to_string(),
        dir: Some(PathBuf::from(".nonexistent_corpus_dir_xyz")),
        ..Default::default()
    };
    match SceneGenerator::new(SceneSource::Captured(spec), SceneConfig::default()) {
        Err(err) => assert!(matches!(err, SceneError::CorpusNotFound { .. })),
        Ok(_) => panic!("missing corpus must error"),
    }
}

#[test]
fn captured_source_runs_when_corpus_present_or_skips() {
    // The corpus lives outside git (imagery rule), so a fresh checkout has
    // none — skip gracefully instead of failing.
    let roots = corpus_roots(None);
    let mut found = None;
    for root in &roots {
        let Ok(entries) = std::fs::read_dir(root) else {
            continue;
        };
        for entry in entries.flatten() {
            let path = entry.path();
            if path.join("properties.json").exists() && path.join("gradient.raw").exists() {
                found = Some(entry.file_name().to_string_lossy().into_owned());
                break;
            }
        }
        if found.is_some() {
            break;
        }
    }
    let Some(name) = found else {
        eprintln!(
            "test_scene_generator: no sensor corpus present (searched {:?}) — \
             captured-source test skipped",
            roots
        );
        return;
    };

    let g = SceneGenerator::new(
        SceneSource::Captured(CapturedSpec {
            name: name.clone(),
            ..Default::default()
        }),
        SceneConfig::default(),
    )
    .expect("a corpus entry discovered by the search must load");
    for idx in 0..3u64 {
        let f = g.next_frame(idx);
        assert_eq!(
            f.len(),
            (g.width() as usize) * (g.height() as usize) * 2,
            "captured frame {idx} size"
        );
    }
    // Determinism holds for captured sources too (same spec, same idx).
    let g2 = SceneGenerator::new(
        SceneSource::Captured(CapturedSpec {
            name,
            ..Default::default()
        }),
        SceneConfig::default(),
    )
    .expect("second load of the same corpus entry");
    assert_eq!(g.next_frame(5), g2.next_frame(5));
}
