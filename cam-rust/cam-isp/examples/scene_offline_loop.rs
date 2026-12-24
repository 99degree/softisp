//! Offline scene loop — drive an ISP engine with a slow-varying Bayer scene
//! and monitor the per-frame output (M1 of the bayer-scene-generator).
//!
//! Each run processes `SCENE_FRAMES` frames of [`cam_isp::scene_generator`]
//! output through `IspEngine::process`, prints one compact metric row per
//! frame, and optionally appends the same metrics as JSON lines to
//! `SCENE_OUT`. Anomaly detection: an engine error is fatal (loud stderr
//! report + exit 1); stats discontinuities or out-of-range values emit WARN
//! lines (non-fatal, counted in the summary).
//!
//! This is the "automatic test loop" body: wrap it in a shell loop for
//! continuous operation, e.g.
//!
//! ```sh
//! while true; do
//!   SCENE_FRAMES=300 SCENE_OUT=/sdcard/download/scene_metrics.jsonl \
//!     cargo run -p cam-isp --example scene_offline_loop --features rectifier
//!   sleep 1
//! done
//! ```
//!
//! Engine selection is RUNTIME (`select_engine_by_name`, default `"cpu"`) —
//! the same selection path the device app uses, and nothing here references
//! any feature-gated engine at compile time, so the example builds with
//! `--features rectifier` alone. A device run (M3) is the same binary through
//! the shim flow with `SCENE_ENGINE` set to the on-device backend and
//! `SOFTISP_SENSOR_CORPUS` pointing at the captured corpus; monitoring,
//! anomaly detection, and the JSONL contract are identical.
//!
//! Env knobs:
//!   SCENE_ENGINE     engine name (default `cpu`; case-insensitive partial
//!                    match against the registry, e.g. `mnn`, `cpu`, `auto`)
//!   SCENE_FRAMES     frames per run (default 30)
//!   SCENE_W/SCENE_H  synthetic scene size (default 640/480; captured sources
//!                    use the corpus geometry instead)
//!   SCENE_SOURCE     scene selector (default `rainbow`): a synthetic kind
//!                    (`constant`|`rainbow`|`maze`|`diffuse`|`stress`) or a
//!                    captured-corpus sensor name (e.g. `imx586`)
//!   SCENE_OUT        append per-frame JSON-lines metrics here; must be an
//!                    absolute path OUTSIDE the repository (relative paths
//!                    and repo-internal paths are rejected — imagery rule)
//!   SCENE_VARIATION  `off` disables the slow variation (static scene A/B);
//!                    any other value (default) keeps it on
//!   RUST_LOG         standard env_logger filter (default: errors only)
//!
//! Exit codes: 0 = loop completed (warnings may be non-zero in the summary),
//! 1 = fatal (scene source, engine selection, build, or a frame error).

use std::path::{Path, PathBuf};
use std::time::{Duration, Instant};

use cam_isp::engine::{engine_names, select_engine_by_name, ProcessParams};
use cam_isp::profile::PipelineProfile;
use cam_isp::scene_generator::{CapturedSpec, SceneConfig, SceneGenerator, SceneSource, SynthKind};

/// FNV-1a over the output bytes — a cheap frame fingerprint for the monitor.
fn fnv1a(bytes: &[u8]) -> u64 {
    let mut h: u64 = 0xcbf2_9ce4_8422_2325;
    for &b in bytes {
        h ^= b as u64;
        h = h.wrapping_mul(0x0000_0100_0000_01b3);
    }
    h
}

fn bayer_name(p: cam_types::BayerPattern) -> &'static str {
    match p {
        cam_types::BayerPattern::Rggb => "RGGB",
        cam_types::BayerPattern::Grbg => "GRBG",
        cam_types::BayerPattern::Gbrg => "GBRG",
        cam_types::BayerPattern::Bggr => "BGGR",
    }
}

fn env_str(key: &str, default: &str) -> String {
    std::env::var(key)
        .ok()
        .map(|v| v.trim().to_string())
        .filter(|v| !v.is_empty())
        .unwrap_or_else(|| default.to_string())
}

fn env_num<T: std::str::FromStr + std::fmt::Debug>(key: &str, default: T) -> T {
    match std::env::var(key) {
        Ok(v) => match v.trim().parse() {
            Ok(parsed) => parsed,
            Err(_) => {
                eprintln!("WARN: {key}={v:?} is not a valid number; using {default:?}");
                default
            }
        },
        Err(_) => default,
    }
}

/// Refuse `SCENE_OUT` paths that could land inside the repository (the corpus
/// imagery rule extends to anything derived from a scene run: keep metrics
/// user-supplied and external). Checks the absolute path's parent against the
/// compile-time crate manifest's repository root.
fn validate_out_path(p: &Path) -> Result<(), String> {
    if !p.is_absolute() {
        return Err(format!(
            "SCENE_OUT must be an absolute path outside the repo (got {})",
            p.display()
        ));
    }
    let repo_root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let repo_root = repo_root.canonicalize().unwrap_or(repo_root);
    let parent = p.parent().unwrap_or(Path::new("/"));
    let parent = parent
        .canonicalize()
        .map_err(|e| format!("SCENE_OUT parent {}: {e}", parent.display()))?;
    if parent.starts_with(&repo_root) {
        return Err(format!(
            "SCENE_OUT must live outside the repo ({} is under {})",
            parent.display(),
            repo_root.display()
        ));
    }
    Ok(())
}

fn main() {
    env_logger::init();

    let engine_name = env_str("SCENE_ENGINE", "cpu");
    let frames: u64 = env_num("SCENE_FRAMES", 30);
    let w: u32 = env_num("SCENE_W", 640);
    let h: u32 = env_num("SCENE_H", 480);
    let source_spec = env_str("SCENE_SOURCE", "rainbow");
    let out_path = std::env::var("SCENE_OUT")
        .ok()
        .map(|v| v.trim().to_string())
        .filter(|v| !v.is_empty())
        .map(PathBuf::from);
    let variation_off = env_str("SCENE_VARIATION", "on").eq_ignore_ascii_case("off");

    // ── Scene source ──────────────────────────────────────────────────────
    let source = match SynthKind::from_name(&source_spec) {
        Some(kind) => SceneSource::Synthetic(kind, w, h),
        None => SceneSource::Captured(CapturedSpec {
            name: source_spec.clone(),
            ..Default::default()
        }),
    };
    let config = if variation_off {
        SceneConfig::static_scene()
    } else {
        SceneConfig::default()
    };

    let gen = match SceneGenerator::new(source, config) {
        Ok(g) => g,
        Err(e) => {
            eprintln!("FATAL: scene source '{source_spec}': {e}");
            eprintln!(
                "       synthetic kinds: constant rainbow maze diffuse stress — \
                 captured: a corpus sensor name (see SOFTISP_SENSOR_CORPUS)"
            );
            std::process::exit(1);
        }
    };

    // ── Engine (runtime selection; no compile-time engine references) ─────
    cam_isp::init();
    // C3 (core rlib inventory): `init()` no longer registers the CPU engine;
    // this example's default engine is `cpu`, so register it explicitly.
    cam_isp::cpu::register_cpu_engine();
    let mut engine = match select_engine_by_name(&engine_name) {
        Some(e) => e,
        None => {
            eprintln!(
                "FATAL: engine '{engine_name}' not registered (available: {:?})",
                engine_names()
            );
            std::process::exit(1);
        }
    };

    // Engine-agnostic block construction — the same pattern the stats probes
    // use: LITE profile chain + aux statistics blocks. CpuEngine ignores the
    // chain (it runs its fixed internal pipeline); MNN/Vulkan engines compile
    // it, so the same driver works on host and device.
    let profile = PipelineProfile::LITE;
    let mut blocks = profile.build_blocks(gen.width(), gen.height(), gen.bayer() as i32);
    if blocks.is_empty() {
        eprintln!(
            "FATAL: profile '{}' built no blocks for {}x{}",
            profile.label,
            gen.width(),
            gen.height()
        );
        std::process::exit(1);
    }
    let head = blocks.remove(0);
    let aux_blocks = profile.build_aux_blocks(gen.height() as i64, gen.width() as i64);
    blocks.extend(aux_blocks);
    if let Err(e) = engine.build(head, blocks, None, 21) {
        eprintln!(
            "FATAL: engine '{}' build failed: {e}",
            engine.backend_name()
        );
        std::process::exit(1);
    }

    // ── Optional JSONL sink (user-supplied path, outside the repo) ────────
    let mut jsonl: Option<std::fs::File> = None;
    if let Some(p) = &out_path {
        if let Err(msg) = validate_out_path(p) {
            eprintln!("FATAL: {msg}");
            std::process::exit(1);
        }
        match std::fs::OpenOptions::new()
            .create(true)
            .append(true)
            .open(p)
        {
            Ok(f) => jsonl = Some(f),
            Err(e) => {
                eprintln!("FATAL: cannot open SCENE_OUT {}: {e}", p.display());
                std::process::exit(1);
            }
        }
    }

    println!(
        "scene_offline_loop: engine={} scene={} {}x{} bits={} bayer={} frames={} variation={}",
        engine.backend_name(),
        source_spec,
        gen.width(),
        gen.height(),
        gen.bits(),
        bayer_name(gen.bayer()),
        frames,
        if variation_off { "off" } else { "on" }
    );

    let mut prev_means: Option<[f32; 3]> = None;
    let mut total_wall = Duration::ZERO;
    let mut warns: u64 = 0;

    for idx in 0..frames {
        let raw = gen.next_frame(idx);

        // Params inline — the example cannot use the test helpers, and
        // `ProcessParams::new` is the struct's own all-fields constructor;
        // the scene-specific fields are overridden right after.
        let mut params = ProcessParams::new(gen.width(), gen.height(), &raw);
        params.sensor_max = gen.sensor_max();
        params.bayer_pattern = gen.bayer() as i32;
        params.target_width = gen.width();
        params.target_height = gen.height();
        // A monotonic frame counter stands in for a capture timestamp.
        params.timestamp_ns = idx;

        let t0 = Instant::now();
        let frame = match engine.process(&params) {
            Ok(f) => f,
            Err(e) => {
                eprintln!("FATAL: frame {idx}: engine error: {e}");
                std::process::exit(1);
            }
        };
        let wall = t0.elapsed();
        total_wall += wall;

        let bytes = frame.data.as_slice();
        let checksum = fnv1a(bytes);
        let aux = frame.aux.as_ref();
        let stats_measured = aux.map(|a| a.stats_measured).unwrap_or(false);
        let means = aux.and_then(|a| a.channel_means);
        let wb_gains = aux.and_then(|a| a.wb_gains);
        let calib = aux.and_then(|a| a.calibration_stats);
        let timing = aux.and_then(|a| a.timing);

        // ── Anomaly detection ─────────────────────────────────────────────
        if let Some(m) = means {
            for (i, v) in m.iter().enumerate() {
                if !v.is_finite() || *v < 0.0 || *v > 1.0 {
                    eprintln!("WARN: frame {idx}: channel_means[{i}] = {v} out of [0,1]");
                    warns += 1;
                }
            }
            if let Some(prev) = prev_means {
                let jump = m
                    .iter()
                    .zip(prev.iter())
                    .map(|(a, b)| (a - b).abs())
                    .fold(0.0f32, f32::max);
                if jump > 0.25 {
                    eprintln!(
                        "WARN: frame {idx}: stats discontinuity vs previous frame \
                         (max channel-mean jump {jump:.3} > 0.25)"
                    );
                    warns += 1;
                }
            }
            prev_means = Some(m);
        }
        if let Some(c) = calib {
            if !c[20].is_finite() || c[20] < 0.0 {
                eprintln!(
                    "WARN: frame {idx}: calibration frame_lum {} out of range",
                    c[20]
                );
                warns += 1;
            }
        }

        // ── Per-frame metric row ──────────────────────────────────────────
        print!(
            "frame={idx:>5} engine={:<10} wall={:>8.2}ms chk={checksum:>016x} stats={:<3} bytes={:>8}",
            engine.backend_name(),
            wall.as_secs_f64() * 1e3,
            stats_measured,
            bytes.len()
        );
        match means {
            Some(m) => print!(" means=[{:.4},{:.4},{:.4}]", m[0], m[1], m[2]),
            None => print!(" means=n/a"),
        }
        match wb_gains {
            Some(g) => print!(" wb=[{:.3},{:.3},{:.3}]", g[0], g[1], g[2]),
            None => print!(" wb=n/a"),
        }
        if let Some(c) = calib {
            // calibration_stats layout (cam-isp calibration.rs): [0:4] quad
            // means, [4:8] quad vars, [8:12] mins, [12:16] maxs, [16:20]
            // ranges, [20] frame_lum, [21] frame_noise, [22] frame_min,
            // [23] frame_max.
            print!(
                " lum={:.4} noise={:.5} min={:.0} max={:.0}",
                c[20], c[21], c[22], c[23]
            );
        }
        print!(" dur={:.1}ms", frame.total_duration_ns as f64 / 1e6);
        if let Some(t) = timing {
            print!(
                " phase[setup={}us upload={}us infer={}us out={}us rb={}us]",
                t.setup_ns / 1000,
                t.tensor_upload_ns / 1000,
                t.inference_ns / 1000,
                t.output_meta_ns.saturating_add(t.output_copy_ns) / 1000,
                t.readback_ns / 1000
            );
        }
        println!();

        // ── JSONL record ──────────────────────────────────────────────────
        if let Some(f) = jsonl.as_mut() {
            let mut line = format!(
                r#"{{"frame":{idx},"engine":"{}","scene":"{}","w":{},"h":{},"wall_ms":{:.3},"checksum":"{checksum:>016x}","stats_measured":{stats_measured},"data_bytes":{},"frame_dur_ns":{},"total_dur_ns":{}}}"#,
                engine.backend_name(),
                source_spec,
                gen.width(),
                gen.height(),
                wall.as_secs_f64() * 1e3,
                bytes.len(),
                frame.prep_duration_ns,
                frame.total_duration_ns,
            );
            if let Some(m) = means {
                line.push_str(&format!(
                    r#","channel_means":[{:.6},{:.6},{:.6}]"#,
                    m[0], m[1], m[2]
                ));
            }
            if let Some(g) = wb_gains {
                line.push_str(&format!(
                    r#","wb_gains":[{:.6},{:.6},{:.6}]"#,
                    g[0], g[1], g[2]
                ));
            }
            if let Some(c) = calib {
                line.push_str(&format!(
                    r#","calib_lum":{:.6},"calib_noise":{:.6},"calib_min":{:.1},"calib_max":{:.1}"#,
                    c[20], c[21], c[22], c[23]
                ));
            }
            if let Some(t) = timing {
                line.push_str(&format!(
                    r#","timing_ns":{{"setup":{},"upload":{},"infer":{},"out_meta":{},"out_copy":{},"readback":{}}}"#,
                    t.setup_ns,
                    t.tensor_upload_ns,
                    t.inference_ns,
                    t.output_meta_ns,
                    t.output_copy_ns,
                    t.readback_ns
                ));
            }
            line.push_str(&format!(r#","warns":{warns}}}"#));
            line.push('\n');
            if let Err(e) = std::io::Write::write_all(f, line.as_bytes()) {
                eprintln!("WARN: failed to write SCENE_OUT: {e}");
            }
        }
    }

    println!("───");
    println!(
        "scene_offline_loop: {} frame(s) | avg {:?}/frame | warnings {}{}",
        frames,
        total_wall / frames.max(1) as u32,
        warns,
        if jsonl.is_some() {
            " | metrics appended to SCENE_OUT"
        } else {
            ""
        }
    );
}
