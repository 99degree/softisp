//! The common, engine-neutral frame metadata format.
//!
//! [`FrameMetadata`] is the single extensible description of "what was
//! measured about this frame" that all engines and controllers share:
//! engines fill it (directly, or through `IspFrame::metadata()` in
//! `cam-isp`), controllers read it, and the rectifier's ABI input
//! ([`RectifierMetadata`]) is a projection of it — see
//! `impl From<&FrameMetadata> for RectifierMetadata`.
//!
//! Design rules:
//!
//! - **Extensible**: every measured field is an `Option`. Adding a field
//!   never breaks an engine that does not produce it; consumers take what
//!   they need and fall back to the `DEFAULT_*` constants.
//! - **Canonical histogram**: [`HISTOGRAM_BINS`] luminance bins as fractions
//!   summing to 1.0, all-zero when nothing was measured. Coarse (16-bin)
//!   engine readbacks are expanded and normalized *before* construction by
//!   `cam_engine_common::stats` — this crate sits below `cam-engine-common`
//!   and deliberately does no normalization of its own.
//! - **Tensor shapes stay inside the rectifier**: this type carries physical
//!   quantities only. The `hist[1,256] + meta[52]` model packing is owned by
//!   each rectifier implementation (the plugin and Burn each keep theirs).

use crate::rectifier::RectifierMetadata;

pub use crate::rectifier::HISTOGRAM_BINS;

/// Neutral default for [`FrameMetadata::cct`] when nothing measured it.
pub const DEFAULT_CCT: f32 = 5_500.0;
/// Neutral default white-balance gains (identity).
pub const DEFAULT_WB_GAINS: [f32; 3] = [1.0, 1.0, 1.0];
/// Neutral default exposure time in seconds (30 fps).
pub const DEFAULT_EXPOSURE_TIME: f32 = 0.033;
/// Neutral default ISO gain.
pub const DEFAULT_ISO_GAIN: f32 = 1.0;
/// Neutral default AE target brightness.
pub const DEFAULT_TARGET_BRIGHTNESS: f32 = 0.5;
/// Neutral default AF lens position (mid travel).
pub const DEFAULT_AF_POSITION: f32 = 0.5;
/// Neutral default AWB confidence.
pub const DEFAULT_AWB_CONFIDENCE: f32 = 0.5;
/// Neutral default frame brightness (mid gray).
pub const DEFAULT_BRIGHTNESS: f32 = 0.5;
/// Neutral default frame contrast.
pub const DEFAULT_CONTRAST: f32 = 0.5;
/// Neutral default noise level (training midpoint of `[0, 0.3]`).
pub const DEFAULT_NOISE_LEVEL: f32 = 0.1;

/// Nominal bin total the ABI projection scales fractions to when producing
/// the rectifier's integer histogram counts.
///
/// Any positive total works — the plugin renormalizes the counts it receives
/// (`isp-rectifier/src/types.rs::to_feature_vector`) — but 10 000 matches
/// the training normalization and keeps 0.0001 fraction resolution.
const ABI_HISTOGRAM_TOTAL: f32 = 10_000.0;

/// Common frame metadata: what was measured about one frame.
///
/// Filled by engines from their `IspAuxOutput` statistics (or by
/// `IspFrame::metadata()` in `cam-isp`, which falls back to parsing the
/// pixel buffer), derived fields completed with [`Self::derive_missing`],
/// and projected to the rectifier ABI with
/// `RectifierMetadata::from(&metadata)`.
#[derive(Debug, Clone, PartialEq)]
pub struct FrameMetadata {
    /// Capture timestamp, nanoseconds.
    pub timestamp_ns: u64,
    /// 256-bin luminance histogram as fractions summing to 1.0.
    ///
    /// All-zero means "not measured". Length is always [`HISTOGRAM_BINS`]
    /// ([`Self::from_histogram`] canonicalizes it).
    pub histogram: Vec<f32>,
    /// Correlated color temperature, Kelvin.
    pub cct: Option<f32>,
    /// Measured white-balance gains `[R, G, B]`.
    pub wb_gains: Option<[f32; 3]>,
    /// Auto-white-balance gains `[R, G, B]` (controller estimate; usually
    /// the measured gains).
    pub awb_gains: Option<[f32; 3]>,
    /// Auto-white-balance confidence, `0..=1`.
    pub awb_confidence: Option<f32>,
    /// Auto-exposure exposure time, seconds.
    pub exposure_time: Option<f32>,
    /// Auto-exposure ISO gain.
    pub iso_gain: Option<f32>,
    /// Auto-exposure target brightness.
    pub target_brightness: Option<f32>,
    /// Auto-focus lens position, `0..=1`.
    pub af_position: Option<f32>,
    /// Auto-focus sharpness, `0..=1`.
    pub af_sharpness: Option<f32>,
    /// Frame brightness, `0..=1` (derived from the histogram when absent).
    pub brightness: Option<f32>,
    /// Frame contrast, `0..=1` (derived from the histogram when absent).
    pub contrast: Option<f32>,
    /// Estimated noise level, `0..=0.3` (derived when absent).
    pub noise_level: Option<f32>,
}

impl Default for FrameMetadata {
    fn default() -> Self {
        Self {
            timestamp_ns: 0,
            histogram: vec![0.0; HISTOGRAM_BINS],
            cct: None,
            wb_gains: None,
            awb_gains: None,
            awb_confidence: None,
            exposure_time: None,
            iso_gain: None,
            target_brightness: None,
            af_position: None,
            af_sharpness: None,
            brightness: None,
            contrast: None,
            noise_level: None,
        }
    }
}

impl FrameMetadata {
    /// Wrap an already-canonical histogram (fractions summing to 1.0, or
    /// all-zero when unmeasured).
    ///
    /// The length is canonicalized to [`HISTOGRAM_BINS`] (zero-padded or
    /// truncated); normalization is the caller's job — adapters go through
    /// `cam_engine_common::stats::normalize_histogram_counts`, the single
    /// source of truth for counts→fractions.
    pub fn from_histogram(mut histogram: Vec<f32>) -> Self {
        histogram.resize(HISTOGRAM_BINS, 0.0);
        Self {
            histogram,
            ..Self::default()
        }
    }

    /// Whether a usable (positive-sum) histogram was measured.
    pub fn is_measured(&self) -> bool {
        histogram_total(&self.histogram) > 0.0
    }

    /// Fill every absent derived field from the histogram, or from the
    /// neutral defaults when nothing was measured.
    ///
    /// This is the single home of the derivations that used to be duplicated
    /// in `NeuralController::extract_metadata` (cam-isp) and
    /// `RectifierFeatures::from_frame` (cam-burn): brightness = luma mean,
    /// contrast = luma standard deviation, noise = adjacent-bin variation,
    /// cct = warm/cool histogram balance. Fields already set by the engine
    /// (measured or controller-supplied) are never overwritten.
    pub fn derive_missing(&mut self) {
        let total = histogram_total(&self.histogram);

        if total > 0.0 {
            if self.brightness.is_none() {
                let mean: f32 = self
                    .histogram
                    .iter()
                    .enumerate()
                    .map(|(index, value)| index as f32 * sanitize(*value))
                    .sum::<f32>()
                    / total;
                self.brightness = Some((mean / 255.0).clamp(0.0, 1.0));
            }

            if self.contrast.is_none() {
                let mean: f32 = self
                    .histogram
                    .iter()
                    .enumerate()
                    .map(|(index, value)| index as f32 * sanitize(*value))
                    .sum::<f32>()
                    / total;
                let variance: f32 = self
                    .histogram
                    .iter()
                    .enumerate()
                    .map(|(index, value)| {
                        let diff = index as f32 - mean;
                        diff * diff * sanitize(*value)
                    })
                    .sum::<f32>()
                    / total;
                self.contrast = Some((variance.sqrt() / 255.0).clamp(0.0, 1.0));
            }

            if self.noise_level.is_none() {
                let mut adjacent_diff = 0.0f32;
                for pair in self.histogram.windows(2) {
                    adjacent_diff += (sanitize(pair[1]) - sanitize(pair[0])).abs();
                }
                self.noise_level = Some((adjacent_diff / total / 2.0).clamp(0.0, 0.3));
            }

            if self.cct.is_none() {
                // Warm = low bins (blackbody-ish red), cool = high bins.
                let warm: f32 = self.histogram[..64].iter().map(|&v| sanitize(v)).sum();
                let cool: f32 = self.histogram[192..].iter().map(|&v| sanitize(v)).sum();
                let ratio = if warm + cool > 0.0 {
                    cool / (warm + cool)
                } else {
                    0.5
                };
                self.cct = Some(2_000.0 + ratio * 8_000.0);
            }
        } else {
            if self.brightness.is_none() {
                self.brightness = Some(DEFAULT_BRIGHTNESS);
            }
            if self.contrast.is_none() {
                self.contrast = Some(DEFAULT_CONTRAST);
            }
            if self.noise_level.is_none() {
                self.noise_level = Some(DEFAULT_NOISE_LEVEL);
            }
            if self.cct.is_none() {
                self.cct = Some(DEFAULT_CCT);
            }
        }
    }
}

impl From<&FrameMetadata> for RectifierMetadata {
    /// Project the common format onto the fixed `repr(C)` rectifier ABI.
    ///
    /// Absent fields become the neutral defaults the neural controller
    /// historically hardcoded, so a frame with no statistics produces the
    /// same ABI input as before the unification. The histogram is scaled to
    /// a nominal [`ABI_HISTOGRAM_TOTAL`] integer counts; the plugin
    /// renormalizes whatever it receives.
    fn from(metadata: &FrameMetadata) -> Self {
        let mut histogram = [0u32; HISTOGRAM_BINS];
        let total = histogram_total(&metadata.histogram);
        if total > 0.0 {
            for (bin, value) in histogram.iter_mut().zip(metadata.histogram.iter()) {
                *bin = (sanitize(*value) / total * ABI_HISTOGRAM_TOTAL).round() as u32;
            }
        }

        Self {
            histogram,
            cct: metadata.cct.unwrap_or(DEFAULT_CCT),
            wb_gains: metadata.wb_gains.unwrap_or(DEFAULT_WB_GAINS),
            exposure_time: metadata.exposure_time.unwrap_or(DEFAULT_EXPOSURE_TIME),
            iso_gain: metadata.iso_gain.unwrap_or(DEFAULT_ISO_GAIN),
            target_brightness: metadata
                .target_brightness
                .unwrap_or(DEFAULT_TARGET_BRIGHTNESS),
            af_position: metadata.af_position.unwrap_or(DEFAULT_AF_POSITION),
            af_sharpness: metadata.af_sharpness.unwrap_or(DEFAULT_AF_POSITION),
            awb_gains: metadata
                .awb_gains
                .or(metadata.wb_gains)
                .unwrap_or(DEFAULT_WB_GAINS),
            awb_confidence: metadata.awb_confidence.unwrap_or(DEFAULT_AWB_CONFIDENCE),
            brightness: metadata.brightness.unwrap_or(DEFAULT_BRIGHTNESS),
            contrast: metadata.contrast.unwrap_or(DEFAULT_CONTRAST),
            noise_level: metadata.noise_level.unwrap_or(DEFAULT_NOISE_LEVEL),
            timestamp: metadata.timestamp_ns,
        }
    }
}

/// Sum of the finite, non-negative bins — the weight every derivation and
/// the projection normalize against. Zero means "not measured".
fn histogram_total(histogram: &[f32]) -> f32 {
    histogram.iter().map(|&value| sanitize(value)).sum()
}

/// Non-finite or negative bins contribute nothing (a corrupt readback must
/// not poison a sum or produce NaN metadata).
fn sanitize(value: f32) -> f32 {
    if value.is_finite() && value > 0.0 {
        value
    } else {
        0.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn spike(bin: usize) -> FrameMetadata {
        let mut histogram = vec![0.0; HISTOGRAM_BINS];
        histogram[bin] = 1.0;
        FrameMetadata::from_histogram(histogram)
    }

    #[test]
    fn from_histogram_canonicalizes_length() {
        let short = FrameMetadata::from_histogram(vec![1.0, 2.0]);
        assert_eq!(short.histogram.len(), HISTOGRAM_BINS);
        assert_eq!(short.histogram[0], 1.0);
        assert_eq!(short.histogram[1], 2.0);
        assert_eq!(short.histogram[2], 0.0);

        let long = FrameMetadata::from_histogram(vec![0.5; HISTOGRAM_BINS + 10]);
        assert_eq!(long.histogram.len(), HISTOGRAM_BINS);
    }

    #[test]
    fn unmeasured_histogram_reports_not_measured() {
        let empty = FrameMetadata::default();
        assert!(!empty.is_measured());
        assert_eq!(empty.histogram.len(), HISTOGRAM_BINS);
    }

    #[test]
    fn derive_fills_brightness_contrast_noise_and_cct() {
        // All mass at bin 128: mean = 128, zero spread, no warm/cool mass.
        let mut meta = spike(128);
        meta.derive_missing();

        assert!((meta.brightness.unwrap() - 128.0 / 255.0).abs() < 1e-6);
        assert_eq!(meta.contrast.unwrap(), 0.0);
        // Two adjacent-bin edges of mass 1 over total 1 -> 1.0 -> clamped
        // to the top of the [0, 0.3] training range.
        assert_eq!(meta.noise_level.unwrap(), 0.3);
        // warm = cool = 0 -> ratio falls back to 0.5 -> 6000 K.
        assert_eq!(meta.cct.unwrap(), 6_000.0);
    }

    #[test]
    fn derive_uses_neutral_defaults_without_measurements() {
        let mut meta = FrameMetadata::default();
        meta.derive_missing();

        assert_eq!(meta.brightness, Some(DEFAULT_BRIGHTNESS));
        assert_eq!(meta.contrast, Some(DEFAULT_CONTRAST));
        assert_eq!(meta.noise_level, Some(DEFAULT_NOISE_LEVEL));
        assert_eq!(meta.cct, Some(DEFAULT_CCT));
    }

    #[test]
    fn derive_never_overwrites_engine_values() {
        let mut meta = spike(64);
        meta.brightness = Some(0.42);
        meta.cct = Some(3_200.0);
        meta.derive_missing();

        assert_eq!(meta.brightness, Some(0.42));
        assert_eq!(meta.cct, Some(3_200.0));
        // Untouched fields still derive.
        assert!(meta.contrast.is_some());
        assert!(meta.noise_level.is_some());
    }

    #[test]
    fn derive_noise_pins_the_adjacent_bin_estimator() {
        // Two isolated interior spikes (masses 3 and 1): every transition
        // contributes one spike's worth of mass, so sum|diff| = 2 * total
        // and the raw estimator is exactly 1.0 -> clamped to the top of
        // the [0, 0.3] training range.
        let mut histogram = vec![0.0; HISTOGRAM_BINS];
        histogram[64] = 3.0;
        histogram[192] = 1.0;
        let mut meta = FrameMetadata::from_histogram(histogram);
        meta.derive_missing();
        assert_eq!(meta.noise_level.unwrap(), 0.3);

        // A plateau spread over 10 interior bins keeps the estimator
        // unclamped: sum|diff| = 2 bins' worth of mass (the rise and the
        // fall) over a 10-bin total -> 2/10/2 = 0.1.
        let mut histogram = vec![0.0; HISTOGRAM_BINS];
        for bin in 100..110 {
            histogram[bin] = 1.0;
        }
        let mut meta = FrameMetadata::from_histogram(histogram);
        meta.derive_missing();
        assert!((meta.noise_level.unwrap() - 0.1).abs() < 1e-6);
    }

    #[test]
    fn derive_tolerates_corrupt_bins() {
        let mut histogram = vec![0.0; HISTOGRAM_BINS];
        histogram[0] = f32::NAN;
        histogram[1] = -5.0;
        histogram[2] = 1.0;
        let mut meta = FrameMetadata::from_histogram(histogram);
        meta.derive_missing();

        assert!(meta.brightness.unwrap().is_finite());
        assert!(meta.contrast.unwrap().is_finite());
        assert!(meta.noise_level.unwrap().is_finite());
        assert!(meta.cct.unwrap().is_finite());
    }

    #[test]
    fn projection_keeps_the_historical_hardcoded_defaults() {
        // No stats, no derivations: the ABI input must match what
        // NeuralController::extract_metadata hardcoded before unification.
        let projected = RectifierMetadata::from(&FrameMetadata::default());

        assert_eq!(projected.cct, DEFAULT_CCT);
        assert_eq!(projected.wb_gains, [1.0, 1.0, 1.0]);
        assert_eq!(projected.exposure_time, DEFAULT_EXPOSURE_TIME);
        assert_eq!(projected.iso_gain, DEFAULT_ISO_GAIN);
        assert_eq!(projected.target_brightness, DEFAULT_TARGET_BRIGHTNESS);
        assert_eq!(projected.af_position, DEFAULT_AF_POSITION);
        assert_eq!(projected.af_sharpness, DEFAULT_AF_POSITION);
        assert_eq!(projected.awb_gains, [1.0, 1.0, 1.0]);
        assert_eq!(projected.awb_confidence, DEFAULT_AWB_CONFIDENCE);
        assert_eq!(projected.brightness, DEFAULT_BRIGHTNESS);
        assert_eq!(projected.contrast, DEFAULT_CONTRAST);
        assert_eq!(projected.noise_level, DEFAULT_NOISE_LEVEL);
        assert_eq!(projected.timestamp, 0);
        assert!(projected.histogram.iter().all(|&count| count == 0));
    }

    #[test]
    fn projection_scales_histogram_and_projects_measured_fields() {
        let mut meta = FrameMetadata::from_histogram(vec![0.0; HISTOGRAM_BINS]);
        meta.histogram[0] = 0.25;
        meta.histogram[255] = 0.75;
        meta.timestamp_ns = 1_234;
        meta.cct = Some(6_500.0);
        meta.wb_gains = Some([2.0, 1.0, 0.5]);
        meta.exposure_time = Some(0.008);
        meta.derive_missing();

        let projected = RectifierMetadata::from(&meta);

        assert_eq!(projected.timestamp, 1_234);
        assert_eq!(projected.cct, 6_500.0);
        assert_eq!(projected.wb_gains, [2.0, 1.0, 0.5]);
        // No explicit awb_gains: the measured wb gains stand in.
        assert_eq!(projected.awb_gains, [2.0, 1.0, 0.5]);
        assert_eq!(projected.exposure_time, 0.008);

        let total: u32 = projected.histogram.iter().sum();
        assert_eq!(projected.histogram[0], 2_500);
        assert_eq!(projected.histogram[255], 7_500);
        assert!((total as f32 - ABI_HISTOGRAM_TOTAL).abs() <= 1.0);
    }

    #[test]
    fn projection_skips_derivation_when_histogram_is_absent() {
        // Projection alone must not invent derived values: it applies the
        // defaults (derive_missing is the caller's step).
        let mut meta = FrameMetadata::default();
        meta.brightness = Some(0.7);
        let projected = RectifierMetadata::from(&meta);

        assert_eq!(projected.brightness, 0.7);
        assert_eq!(projected.contrast, DEFAULT_CONTRAST);
        assert_eq!(projected.cct, DEFAULT_CCT);
    }
}
