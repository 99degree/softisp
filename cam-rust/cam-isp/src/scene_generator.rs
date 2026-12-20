//! Bayer scene generator — a slow-varying, deterministic scene source that
//! stands in for a real camera so the ISP pipeline and engines can be tested
//! offline (M1 of the bayer-scene-generator feature).
//!
//! A [`SceneGenerator`] holds one base frame — either a pure-synthetic
//! pattern from [`crate::synth_bayer`] or a captured Bayer corpus entry — and
//! produces frame `idx` as base + **slow** variation:
//!
//! * **white balance** — per-channel multiplicative gains drifting sinusoidally,
//! * **tone** — a drifting exposure multiplier plus a gamma curve around 1.0,
//! * **color** — a per-channel cross-term scaled by each channel's imbalance
//!   against the frame's global mean, so the drift reacts to scene content.
//!
//! The variation is smooth by construction: every component is a sine of
//! `frame_idx` over its own period (hundreds of frames by default), i.e.
//! harmonic interpolation between keyframes — consecutive frames differ by
//! O(drift · 2π / period), never by a random jump. Determinism comes from two
//! seeded ingredients: the constant per-component phases are derived from
//! `SceneConfig::seed` through a splitmix64 stream, and `frame_idx` is the
//! time base. No wall clock, no thread randomness: the same (seed, frame_idx)
//! always yields identical bytes, so wrapped test loops are reproducible.
//!
//! Output convention matches [`crate::synth_bayer`]: packed little-endian
//! u16 Bayer, `width * height * 2` bytes, saturating at 0 / 65535.

use std::path::{Path, PathBuf};

use cam_types::BayerPattern;

use crate::synth_bayer;

/// Base-frame source for a [`SceneGenerator`].
#[derive(Debug, Clone)]
pub enum SceneSource {
    /// Pure synthetic base rendered by [`synth_bayer`] at the given size.
    /// The synthetic generators are RGGB by construction.
    Synthetic(SynthKind, u32, u32),
    /// Captured Bayer corpus entry (golden-test layout or raw file + params).
    Captured(CapturedSpec),
}

/// The synthetic base generators of [`crate::synth_bayer`].
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub enum SynthKind {
    Constant,
    Rainbow,
    Maze,
    ColorDiffuse,
    Stress,
}

impl SynthKind {
    /// Every kind, in declaration order.
    pub const ALL: [SynthKind; 5] = [
        SynthKind::Constant,
        SynthKind::Rainbow,
        SynthKind::Maze,
        SynthKind::ColorDiffuse,
        SynthKind::Stress,
    ];

    /// Lowercase name used by config/env selectors.
    pub fn name(self) -> &'static str {
        match self {
            SynthKind::Constant => "constant",
            SynthKind::Rainbow => "rainbow",
            SynthKind::Maze => "maze",
            SynthKind::ColorDiffuse => "color_diffuse",
            SynthKind::Stress => "stress",
        }
    }

    /// Parse a kind name (case-insensitive; `diffuse` and `color` are accepted
    /// as aliases of `color_diffuse`).
    pub fn from_name(s: &str) -> Option<SynthKind> {
        match s.trim().to_lowercase().as_str() {
            "constant" => Some(SynthKind::Constant),
            "rainbow" => Some(SynthKind::Rainbow),
            "maze" => Some(SynthKind::Maze),
            "color_diffuse" | "diffuse" | "color" => Some(SynthKind::ColorDiffuse),
            "stress" => Some(SynthKind::Stress),
            _ => None,
        }
    }

    fn render(self, width: u32, height: u32) -> Vec<u8> {
        match self {
            SynthKind::Constant => synth_bayer::bayer_constant(width, height),
            SynthKind::Rainbow => synth_bayer::bayer_rainbow(width, height),
            SynthKind::Maze => synth_bayer::bayer_maze(width, height),
            SynthKind::ColorDiffuse => synth_bayer::bayer_color_diffuse(width, height),
            SynthKind::Stress => synth_bayer::bayer_stress(width, height),
        }
    }
}

/// How a captured base frame is located and described.
///
/// Three locations are supported, checked in this order:
///
/// 0. **Direct file**: `file` is set → that exact path is read, no corpus
///    search. Geometry must come from `width`/`height` (required), `bits` and
///    `bayer` are optional (defaults 10 / RGGB). This is the M2 device-capture
///    shape: a `/sdcard/download/capture_bayer_<sensor>.bin` the user points
///    the loop at directly.
/// 1. **Golden-test layout** (what `tests/test_golden_image.rs` consumes):
///    `<root>/<name>/properties.json` + `<root>/<name>/gradient.raw`.
/// 2. **Simple layout**: `<root>/<name>.raw` with an optional
///    `<root>/<name>.json` sidecar; geometry may instead be given explicitly
///    through this spec's `width`/`height`/`bits`/`bayer` fields.
///
/// Raw files are packed little-endian u16 (`width * height * 2` bytes) — the
/// same convention the synthetic generators and M2's RAW16 device capture
/// produce. `bits` only informs `SceneGenerator::sensor_max`; it does not
/// change the packing.
#[derive(Debug, Clone, Default)]
pub struct CapturedSpec {
    /// Sensor/corpus name (e.g. `imx586`): a subdirectory name in the
    /// golden-test layout, or a file stem in the simple layout.
    pub name: String,
    /// Direct path to a packed-LE-u16 raw file; when set, bypasses the
    /// corpus-root search entirely (see the layout list above).
    pub file: Option<PathBuf>,
    /// Corpus root override. `None` → `SOFTISP_SENSOR_CORPUS` env → the
    /// default relative search (see [`corpus_roots`]).
    pub dir: Option<PathBuf>,
    /// Explicit pixel width (simple layout without a sidecar, or an override
    /// of the sidecar value).
    pub width: Option<u32>,
    /// Explicit pixel height.
    pub height: Option<u32>,
    /// Explicit bits per sample (default 10, the golden-corpus convention).
    pub bits: Option<u32>,
    /// Explicit Bayer pattern string (`RGGB`/`GRBG`/`GBRG`/`BGGR`; an
    /// unknown explicit value is an error, a missing one defaults to RGGB —
    /// matching `load_sensor`'s permissiveness).
    pub bayer: Option<String>,
}

/// Corpus search roots, in priority order: the spec's explicit `dir`, then
/// `SOFTISP_SENSOR_CORPUS`, then the same cwd-relative fallbacks
/// `tests/test_golden_image.rs::load_sensor` uses (tests and examples run
/// from the crate directory, so `../../` is the repository root).
pub fn corpus_roots(override_dir: Option<&Path>) -> Vec<PathBuf> {
    if let Some(dir) = override_dir {
        return vec![dir.to_path_buf()];
    }
    if let Ok(env) = std::env::var("SOFTISP_SENSOR_CORPUS") {
        if !env.trim().is_empty() {
            return vec![PathBuf::from(env.trim())];
        }
    }
    vec![
        Path::new("fuzz/testdata/sensors").to_path_buf(),
        Path::new("../fuzz/testdata/sensors").to_path_buf(),
        Path::new("../../fuzz/testdata/sensors").to_path_buf(),
    ]
}

/// Errors loading a scene source.
#[derive(Debug, thiserror::Error)]
pub enum SceneError {
    #[error("sensor corpus not found: searched [{searched}] for '{name}' (golden layout <name>/properties.json + gradient.raw, or <name>.raw)")]
    CorpusNotFound { name: String, searched: String },
    #[error("corpus io error: {0}")]
    Io(#[from] std::io::Error),
    #[error("scene size {0}x{1}: width and height must be non-zero")]
    InvalidSize(u32, u32),
    #[error("corpus '{name}': no geometry — provide width/height in properties.json, a sidecar, or CapturedSpec")]
    MissingGeometry { name: String },
    #[error("corpus '{name}': raw file is {got} bytes, expected {want} (w*h*2 packed LE u16)")]
    SizeMismatch {
        name: String,
        got: usize,
        want: usize,
    },
    #[error("unknown bayer pattern '{0}' (expected RGGB/GRBG/GBRG/BGGR)")]
    UnknownBayer(String),
}

/// Slow-variation knobs for [`SceneGenerator`].
///
/// Periods default to hundreds of frames so the scene drifts slowly; drift
/// amplitudes are fractional deviations around the neutral value (1.0 gain /
/// 1.0 exposure / 1.0 gamma, 0.0 cross-term).
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SceneConfig {
    /// Seed for the deterministic phase derivation.
    pub seed: u64,
    /// White-balance gain drift cycle length, in frames.
    pub wb_period: u64,
    /// Exposure (tone) drift cycle length, in frames.
    pub tone_period: u64,
    /// Gamma drift cycle length, in frames.
    pub gamma_period: u64,
    /// Color cross-term drift cycle length, in frames.
    pub color_period: u64,
    /// Max fractional deviation of the per-channel WB gains.
    pub wb_drift: f32,
    /// Max fractional exposure deviation.
    pub exposure_drift: f32,
    /// Gamma deviation range around 1.0.
    pub gamma_drift: f32,
    /// Cross-term amplitude relative to the per-channel mean imbalance.
    pub color_drift: f32,
}

impl Default for SceneConfig {
    fn default() -> Self {
        Self {
            seed: 0x2026_1220,
            wb_period: 600,
            tone_period: 900,
            gamma_period: 1_500,
            color_period: 1_200,
            wb_drift: 0.06,
            exposure_drift: 0.05,
            gamma_drift: 0.10,
            color_drift: 0.08,
        }
    }
}

impl SceneConfig {
    /// All drift amplitudes zero: the base scene, unvarying (every frame is
    /// the base bytes). Used for A/B runs against a varying scene.
    pub fn static_scene() -> Self {
        Self {
            wb_drift: 0.0,
            exposure_drift: 0.0,
            gamma_drift: 0.0,
            color_drift: 0.0,
            ..Self::default()
        }
    }
}

/// splitmix64 finalizer — the same mixing step `StdRng` uses internally.
/// Hand-rolled rather than pulled from `rand` so the derivation of every
/// phase is auditable from this file alone and stays byte-stable across
/// `rand` versions.
fn splitmix64(x: u64) -> u64 {
    let mut z = x.wrapping_add(0x9E37_79B9_7F4A_7C15);
    z = (z ^ (z >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
    z = (z ^ (z >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
    z ^ (z >> 31)
}

/// Deterministic uniform in `[0, 1)` from `(seed, lane)`.
fn u01(seed: u64, lane: u64) -> f64 {
    let v = splitmix64(seed ^ lane.wrapping_mul(0x9E37_79B9_7F4A_7C15));
    ((v >> 11) as f64) / ((1u64 << 53) as f64)
}

/// Bayer site (row parity, col parity) → channel index (0=R, 1=G, 2=B).
/// Tables are (TL, TR, BL, BR) per the `BayerPattern` doc diagrams.
fn site_channel(bayer: BayerPattern, row_odd: bool, col_odd: bool) -> usize {
    let table: [usize; 4] = match bayer {
        BayerPattern::Rggb => [0, 1, 1, 2],
        BayerPattern::Grbg => [1, 0, 2, 1],
        BayerPattern::Gbrg => [1, 2, 0, 1],
        BayerPattern::Bggr => [2, 1, 1, 0],
    };
    table[(row_odd as usize) * 2 + col_odd as usize]
}

/// Per-channel mean of a packed-LE-u16 Bayer frame, in u16 counts.
fn channel_mean_counts(base: &[u8], width: u32, height: u32, bayer: BayerPattern) -> [f64; 3] {
    let mut sums = [0.0f64; 3];
    let mut counts = [0.0f64; 3];
    for y in 0..height {
        for x in 0..width {
            let idx = ((y * width + x) as usize) * 2;
            let v = u16::from_le_bytes([base[idx], base[idx + 1]]) as f64;
            let c = site_channel(bayer, y & 1 == 1, x & 1 == 1);
            sums[c] += v;
            counts[c] += 1.0;
        }
    }
    [
        sums[0] / counts[0].max(1.0),
        sums[1] / counts[1].max(1.0),
        sums[2] / counts[2].max(1.0),
    ]
}

/// `sensor_max` (full-scale counts) for a bits-per-sample value.
fn sensor_max_for_bits(bits: u32) -> f32 {
    if bits == 0 || bits > 16 {
        65535.0
    } else {
        ((1u32 << bits) - 1) as f32
    }
}

/// A flat `{"key": value, ...}` object field extractor — the corpus sidecars
/// are single-level JSON (`{"width": 8000, "height": 6000, "bayer": "RGGB",
/// "bits": 10}`) and `cam-isp` has `serde` but not `serde_json` (no new
/// dependency allowed here). Handles quoted strings and bare numbers on one
/// or many lines; nesting is not supported (corpus files never nest).
fn json_field(text: &str, key: &str) -> Option<String> {
    let k = format!("\"{key}\"");
    let start = text.find(&k)? + k.len();
    let rest = &text[start..];
    let colon = rest.find(':')?;
    let mut value = rest[colon + 1..].trim_start();
    if let Some(inner) = value.strip_prefix('"') {
        let end = inner.find('"')?;
        Some(inner[..end].to_string())
    } else {
        let end = value
            .find(|c: char| matches!(c, ',' | '}' | ']' | ' ' | '\n' | '\r' | '\t'))
            .unwrap_or(value.len());
        Some(value[..end].trim().to_string())
    }
}

fn json_u32_field(text: &str, key: &str) -> Option<u32> {
    json_field(text, key)?.parse().ok()
}

fn parse_bayer(s: &str) -> Option<BayerPattern> {
    match s.trim().to_uppercase().as_str() {
        "RGGB" => Some(BayerPattern::Rggb),
        "GRBG" => Some(BayerPattern::Grbg),
        "GBRG" => Some(BayerPattern::Gbrg),
        "BGGR" => Some(BayerPattern::Bggr),
        _ => None,
    }
}

struct CapturedFrame {
    data: Vec<u8>,
    width: u32,
    height: u32,
    bayer: BayerPattern,
    bits: u32,
}

fn load_captured(spec: &CapturedSpec) -> Result<CapturedFrame, SceneError> {
    let roots = corpus_roots(spec.dir.as_deref());
    let mut searched: Vec<String> = Vec::new();

    for root in &roots {
        searched.push(root.display().to_string());

        // 1. Golden-test layout: <root>/<name>/properties.json + gradient.raw.
        let sensor_dir = root.join(&spec.name);
        let props_path = sensor_dir.join("properties.json");
        let raw_path = sensor_dir.join("gradient.raw");
        if props_path.exists() && raw_path.exists() {
            let props_text = std::fs::read_to_string(&props_path)?;
            let data = std::fs::read(&raw_path)?;
            let width = spec
                .width
                .or_else(|| json_u32_field(&props_text, "width"))
                .unwrap_or(0);
            let height = spec
                .height
                .or_else(|| json_u32_field(&props_text, "height"))
                .unwrap_or(0);
            if width == 0 || height == 0 {
                return Err(SceneError::MissingGeometry {
                    name: spec.name.clone(),
                });
            }
            let bayer = match spec.bayer.as_deref() {
                Some(explicit) => parse_bayer(explicit)
                    .ok_or_else(|| SceneError::UnknownBayer(explicit.to_string()))?,
                // No explicit pattern: default RGGB like `load_sensor` does
                // for an unknown sidecar value.
                None => json_field(&props_text, "bayer")
                    .as_deref()
                    .and_then(parse_bayer)
                    .unwrap_or(BayerPattern::Rggb),
            };
            let bits = spec
                .bits
                .or_else(|| json_u32_field(&props_text, "bits"))
                .unwrap_or(10);
            return finish_captured(spec, data, width, height, bayer, bits);
        }

        // 2. Simple layout: <root>/<name>.raw (+ optional <name>.json).
        let raw_file = root.join(format!("{}.raw", spec.name));
        if raw_file.exists() {
            let data = std::fs::read(&raw_file)?;
            let sidecar_path = root.join(format!("{}.json", spec.name));
            let sidecar = if sidecar_path.exists() {
                std::fs::read_to_string(&sidecar_path)?
            } else {
                String::new()
            };
            let width = spec
                .width
                .or_else(|| json_u32_field(&sidecar, "width"))
                .unwrap_or(0);
            let height = spec
                .height
                .or_else(|| json_u32_field(&sidecar, "height"))
                .unwrap_or(0);
            if width == 0 || height == 0 {
                return Err(SceneError::MissingGeometry {
                    name: spec.name.clone(),
                });
            }
            let bayer = match spec.bayer.as_deref() {
                Some(explicit) => parse_bayer(explicit)
                    .ok_or_else(|| SceneError::UnknownBayer(explicit.to_string()))?,
                None => json_field(&sidecar, "bayer")
                    .as_deref()
                    .and_then(parse_bayer)
                    .unwrap_or(BayerPattern::Rggb),
            };
            let bits = spec
                .bits
                .or_else(|| json_u32_field(&sidecar, "bits"))
                .unwrap_or(10);
            return finish_captured(spec, data, width, height, bayer, bits);
        }
    }

    Err(SceneError::CorpusNotFound {
        name: spec.name.clone(),
        searched: searched.join(", "),
    })
}

fn finish_captured(
    spec: &CapturedSpec,
    data: Vec<u8>,
    width: u32,
    height: u32,
    bayer: BayerPattern,
    bits: u32,
) -> Result<CapturedFrame, SceneError> {
    let want = (width as usize)
        .saturating_mul(height as usize)
        .saturating_mul(2);
    if data.len() != want {
        // A mismatch means the wrong file was picked up (e.g. a RAW10-packed
        // capture read as RAW16) — a data error, never a silent rescale.
        return Err(SceneError::SizeMismatch {
            name: spec.name.clone(),
            got: data.len(),
            want,
        });
    }
    Ok(CapturedFrame {
        data,
        width,
        height,
        bayer,
        bits,
    })
}

/// A scene source plus its slow-variation configuration.
pub struct SceneGenerator {
    base: Vec<u8>,
    width: u32,
    height: u32,
    bayer: BayerPattern,
    bits: u32,
    /// Per-channel base-frame means in u16 counts; the color cross-term
    /// scales with each channel's imbalance against the global mean.
    channel_means: [f64; 3],
    /// Seed-derived constant phases (radians), one per drifting component.
    wb_phase: [f64; 3],
    exposure_phase: f64,
    gamma_phase: f64,
    color_phase: [f64; 3],
    config: SceneConfig,
}

impl SceneGenerator {
    pub fn new(source: SceneSource, config: SceneConfig) -> Result<Self, SceneError> {
        let (base, width, height, bayer, bits) = match source {
            SceneSource::Synthetic(kind, w, h) => {
                if w == 0 || h == 0 {
                    return Err(SceneError::InvalidSize(w, h));
                }
                // The synth_bayer generators hard-code an RGGB site layout
                // and clamp peaks to 16383 (14-bit range).
                (kind.render(w, h), w, h, BayerPattern::Rggb, 14)
            }
            SceneSource::Captured(spec) => {
                let loaded = load_captured(&spec)?;
                (
                    loaded.data,
                    loaded.width,
                    loaded.height,
                    loaded.bayer,
                    loaded.bits,
                )
            }
        };

        let seed = config.seed;
        let channel_means = channel_mean_counts(&base, width, height, bayer);
        Ok(Self {
            base,
            width,
            height,
            bayer,
            bits,
            channel_means,
            wb_phase: [
                std::f64::consts::TAU * u01(seed, 0x01),
                std::f64::consts::TAU * u01(seed, 0x02),
                std::f64::consts::TAU * u01(seed, 0x03),
            ],
            exposure_phase: std::f64::consts::TAU * u01(seed, 0x04),
            gamma_phase: std::f64::consts::TAU * u01(seed, 0x05),
            color_phase: [
                std::f64::consts::TAU * u01(seed, 0x06),
                std::f64::consts::TAU * u01(seed, 0x07),
                std::f64::consts::TAU * u01(seed, 0x08),
            ],
            config,
        })
    }

    pub fn width(&self) -> u32 {
        self.width
    }

    pub fn height(&self) -> u32 {
        self.height
    }

    pub fn bayer(&self) -> BayerPattern {
        self.bayer
    }

    pub fn bits(&self) -> u32 {
        self.bits
    }

    /// Full-scale input value for [`crate::engine::ProcessParams::sensor_max`].
    pub fn sensor_max(&self) -> f32 {
        sensor_max_for_bits(self.bits)
    }

    /// Frame `frame_idx` as packed LE u16 bytes (`width * height * 2`):
    /// base frame transformed by the slow variation, saturating at 0/65535.
    ///
    /// Pure function of `(frame_idx, self)` — same inputs, same bytes, on
    /// every run. Per-pixel `powf` keeps the gamma curve exact; at test-loop
    /// resolutions this is dominated by the engine work anyway.
    pub fn next_frame(&self, frame_idx: u64) -> Vec<u8> {
        let t = frame_idx as f64;
        let tau = std::f64::consts::TAU;

        let wb: [f64; 3] = [
            1.0 + self.config.wb_drift as f64
                * (tau * t / self.config.wb_period.max(1) as f64 + self.wb_phase[0]).sin(),
            1.0 + self.config.wb_drift as f64
                * (tau * t / self.config.wb_period.max(1) as f64 + self.wb_phase[1]).sin(),
            1.0 + self.config.wb_drift as f64
                * (tau * t / self.config.wb_period.max(1) as f64 + self.wb_phase[2]).sin(),
        ];
        let exposure = 1.0
            + self.config.exposure_drift as f64
                * (tau * t / self.config.tone_period.max(1) as f64 + self.exposure_phase).sin();
        let gamma = 1.0
            + self.config.gamma_drift as f64
                * (tau * t / self.config.gamma_period.max(1) as f64 + self.gamma_phase).sin();
        let cross: [f64; 3] = [
            self.config.color_drift as f64
                * (tau * t / self.config.color_period.max(1) as f64 + self.color_phase[0]).sin(),
            self.config.color_drift as f64
                * (tau * t / self.config.color_period.max(1) as f64 + self.color_phase[1]).sin(),
            self.config.color_drift as f64
                * (tau * t / self.config.color_period.max(1) as f64 + self.color_phase[2]).sin(),
        ];

        let mean_bar =
            (self.channel_means[0] + self.channel_means[1] + self.channel_means[2]) / 3.0;
        let imbalance: [f64; 3] = [
            mean_bar - self.channel_means[0],
            mean_bar - self.channel_means[1],
            mean_bar - self.channel_means[2],
        ];

        let max = 65535.0_f64;
        // Guard against a negative gamma from an extreme config: n^gamma is
        // only defined for gamma > 0 at n = 0.
        let gamma = gamma.max(0.05);

        let mut out = Vec::with_capacity(self.base.len());
        for y in 0..self.height {
            for x in 0..self.width {
                let idx = ((y * self.width + x) as usize) * 2;
                let v = u16::from_le_bytes([self.base[idx], self.base[idx + 1]]) as f64;
                let c = site_channel(self.bayer, y & 1 == 1, x & 1 == 1);

                // White balance + exposure (multiplicative).
                let mut v2 = v * wb[c] * exposure;
                // Tone curve: gamma around 1.0 on the normalized range.
                // gamma == 1.0 skips powf entirely — powf(x, 1.0) is not
                // guaranteed exact across libms, and the identity path
                // (static scene config) must reproduce the base bytes.
                // Epsilon compare instead of `==` so the float-equality lint
                // stays quiet; a static-scene gamma is exactly 1.0.
                let n = (v2 / max).clamp(0.0, 1.0);
                v2 = if (gamma - 1.0).abs() < f64::EPSILON {
                    max * n
                } else {
                    max * n.powf(gamma)
                };
                // Color cross-term: push each channel toward/away from the
                // global mean, proportional to its imbalance with the others.
                v2 += cross[c] * imbalance[c];

                // round() (not truncation): the v → v/65535 → *65535
                // round-trip carries ~1e-11 relative error, and a truncating
                // cast would turn v - 1e-11 into v - 1, biasing every frame
                // slightly dark and breaking the static-scene identity.
                let v3 = v2.clamp(0.0, max).round() as u16;
                out.extend_from_slice(&v3.to_le_bytes());
            }
        }
        out
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn site_channel_matches_pattern_diagrams() {
        // RGGB: R G / G B
        assert_eq!(site_channel(BayerPattern::Rggb, false, false), 0);
        assert_eq!(site_channel(BayerPattern::Rggb, false, true), 1);
        assert_eq!(site_channel(BayerPattern::Rggb, true, false), 1);
        assert_eq!(site_channel(BayerPattern::Rggb, true, true), 2);
        // GRBG: G R / B G
        assert_eq!(site_channel(BayerPattern::Grbg, false, false), 1);
        assert_eq!(site_channel(BayerPattern::Grbg, false, true), 0);
        assert_eq!(site_channel(BayerPattern::Grbg, true, false), 2);
        assert_eq!(site_channel(BayerPattern::Grbg, true, true), 1);
        // GBRG: G B / R G
        assert_eq!(site_channel(BayerPattern::Gbrg, false, false), 1);
        assert_eq!(site_channel(BayerPattern::Gbrg, false, true), 2);
        assert_eq!(site_channel(BayerPattern::Gbrg, true, false), 0);
        assert_eq!(site_channel(BayerPattern::Gbrg, true, true), 1);
        // BGGR: B G / G R
        assert_eq!(site_channel(BayerPattern::Bggr, false, false), 2);
        assert_eq!(site_channel(BayerPattern::Bggr, false, true), 1);
        assert_eq!(site_channel(BayerPattern::Bggr, true, false), 1);
        assert_eq!(site_channel(BayerPattern::Bggr, true, true), 0);
    }

    #[test]
    fn static_scene_config_reproduces_the_base_frame() {
        let base = synth_bayer::bayer_stress(16, 12);
        let g = SceneGenerator::new(
            SceneSource::Synthetic(SynthKind::Stress, 16, 12),
            SceneConfig::static_scene(),
        )
        .expect("synthetic scene constructs");
        assert_eq!(g.next_frame(0), base);
        assert_eq!(g.next_frame(9_999), base);
    }

    #[test]
    fn json_field_extracts_flat_object_values() {
        let text = r#"{"width": 8000, "height": 6000, "bayer": "RGGB", "bits": 10}"#;
        assert_eq!(json_u32_field(text, "width"), Some(8000));
        assert_eq!(json_u32_field(text, "height"), Some(6000));
        assert_eq!(json_field(text, "bayer").as_deref(), Some("RGGB"));
        assert_eq!(json_u32_field(text, "bits"), Some(10));
        assert_eq!(json_field(text, "missing"), None);
        // Multiline form.
        let multiline = "{\n  \"width\": 4000,\n  \"bayer\": \"BGGR\"\n}";
        assert_eq!(json_u32_field(multiline, "width"), Some(4000));
        assert_eq!(json_field(multiline, "bayer").as_deref(), Some("BGGR"));
    }

    #[test]
    fn sensor_max_for_bits_matches_conventions() {
        assert_eq!(sensor_max_for_bits(10), 1023.0);
        assert_eq!(sensor_max_for_bits(14), 16383.0);
        assert_eq!(sensor_max_for_bits(16), 65535.0);
        assert_eq!(sensor_max_for_bits(0), 65535.0);
        assert_eq!(sensor_max_for_bits(20), 65535.0);
    }
}
