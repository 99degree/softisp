//! The rectifier's model input/output types.
//!
//! These structs were the plain-data ABI between the core and the rectifier
//! plugin in `cam_types::rectifier`. The rectifier is now an ordinary
//! `IspEngine`, so nothing here crosses a library boundary: the types live
//! beside the model that consumes them.

use cam_types::frame_metadata::{
    FrameMetadata, DEFAULT_AF_POSITION, DEFAULT_AWB_CONFIDENCE, DEFAULT_BRIGHTNESS, DEFAULT_CCT,
    DEFAULT_CONTRAST, DEFAULT_EXPOSURE_TIME, DEFAULT_ISO_GAIN, DEFAULT_NOISE_LEVEL,
    DEFAULT_TARGET_BRIGHTNESS, DEFAULT_WB_GAINS, HISTOGRAM_BINS,
};

/// Number of tone-curve control points in [`RectifierParams`].
pub const TONE_CURVE_POINTS: usize = 7;

/// Nominal bin total the projection scales fractions to when producing the
/// rectifier's integer histogram counts.
///
/// Any positive total works — the model renormalizes the counts it receives
/// (`isp-rectifier/src/types.rs::to_feature_vector`) — but 10 000 matches the
/// training normalization and keeps 0.0001 fraction resolution.
const ABI_HISTOGRAM_TOTAL: f32 = 10_000.0;

/// Frame metadata the model consumes.
///
/// Mirrors the fields of `isp_rectifier::FrameMetadata`, but with the
/// histogram inline and the 3A sub-structs flattened. The plugin owns the
/// feature-vector layout; the core only measures.
#[derive(Clone, Copy, Debug)]
pub struct RectifierMetadata {
    /// 256-bin luminance histogram.
    pub histogram: [u32; HISTOGRAM_BINS],
    /// Correlated color temperature in Kelvin.
    pub cct: f32,
    /// White-balance gains `[R, G, B]`.
    pub wb_gains: [f32; 3],
    /// Auto-exposure exposure time, seconds.
    pub exposure_time: f32,
    /// Auto-exposure ISO gain.
    pub iso_gain: f32,
    /// Auto-exposure target brightness.
    pub target_brightness: f32,
    /// Auto-focus lens position, `0..=1`.
    pub af_position: f32,
    /// Auto-focus sharpness, `0..=1`.
    pub af_sharpness: f32,
    /// Auto-white-balance gains `[R, G, B]`.
    pub awb_gains: [f32; 3],
    /// Auto-white-balance confidence, `0..=1`.
    pub awb_confidence: f32,
    /// Frame brightness, `0..=1`.
    pub brightness: f32,
    /// Frame contrast, `0..=1`.
    pub contrast: f32,
    /// Estimated noise level, `0..=1`.
    pub noise_level: f32,
    /// Frame timestamp, nanoseconds.
    pub timestamp: u64,
}

impl Default for RectifierMetadata {
    fn default() -> Self {
        Self {
            histogram: [0; HISTOGRAM_BINS],
            cct: 0.0,
            wb_gains: [1.0; 3],
            exposure_time: 0.0,
            iso_gain: 1.0,
            target_brightness: 0.0,
            af_position: 0.0,
            af_sharpness: 0.0,
            awb_gains: [1.0; 3],
            awb_confidence: 0.0,
            brightness: 0.0,
            contrast: 0.0,
            noise_level: 0.0,
            timestamp: 0,
        }
    }
}

/// ISP parameters the model predicts.
///
/// Mirrors `isp_rectifier::ISPOptimizedParams` as fixed-size data. The plugin
/// clamps to the register limits before filling this.
#[derive(Clone, Copy, Debug)]
pub struct RectifierParams {
    /// White-balance gains `[R, G, B]`.
    pub wb_gains: [f32; 3],
    /// 3x3 color correction matrix, row-major (`ccm[row * 3 + col]`).
    pub ccm: [f32; 9],
    /// Tone curve control points.
    pub tone_curve_lut: [f32; TONE_CURVE_POINTS],
    /// Digital zoom / crop factor.
    pub zoom_factor: f32,
}

impl Default for RectifierParams {
    fn default() -> Self {
        Self {
            wb_gains: [1.0; 3],
            ccm: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            tone_curve_lut: [0.0, 0.15, 0.35, 0.5, 0.65, 0.85, 1.0],
            zoom_factor: 1.0,
        }
    }
}

impl From<&FrameMetadata> for RectifierMetadata {
    /// Project the common format onto the rectifier's fixed input.
    ///
    /// Absent fields become the neutral defaults the neural controller
    /// historically hardcoded, so a frame with no statistics produces the
    /// same input as before the unification. The histogram is scaled to a
    /// nominal [`ABI_HISTOGRAM_TOTAL`] integer counts; the plugin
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

/// Sum of the finite, non-negative bins — the weight the projection
/// normalizes against. Zero means "not measured".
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
    use cam_isp::contracts::IspFrame;
    use cam_types::frame_bytes::FrameBytes;
    use cam_types::FrameFormat;

    #[test]
    fn projection_keeps_the_historical_hardcoded_defaults() {
        // No stats, no derivations: the input must match what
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

    #[test]
    fn params_default_is_identity() {
        let params = RectifierParams::default();
        assert_eq!(params.wb_gains, [1.0; 3]);
        assert_eq!(params.ccm, [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]);
        assert_eq!(params.zoom_factor, 1.0);
    }

    /// The pre-unification `NeuralController::extract_metadata` +
    /// `compute_histogram` (585f338a, `cam-rust/cam-isp/src/control/
    /// neural.rs`), verbatim: u32 counts from the pixel parser, integer
    /// adjacent-diff noise, hardcoded 3A placeholders. Reference for the
    /// equivalence test below — do not "clean up".
    fn legacy_extract_metadata(
        data: &[u8],
        format: FrameFormat,
        timestamp_ns: u64,
    ) -> RectifierMetadata {
        let mut counts = [0u32; HISTOGRAM_BINS];
        if !data.is_empty() {
            let bytes_per_pixel = match format {
                FrameFormat::RawSensor => 2,
                FrameFormat::Raw10 => 1,
                FrameFormat::Raw12 => 1,
                _ => 4,
            };

            let step = bytes_per_pixel.max(1);
            for i in (0..data.len()).step_by(step) {
                let val = if bytes_per_pixel == 2 && i + 1 < data.len() {
                    let raw = (data[i] as u16) | ((data[i + 1] as u16) << 8);
                    (raw >> 8) as u8
                } else {
                    data[i]
                };
                counts[val as usize] += 1;
            }
        }

        // Compute basic statistics from histogram
        let total: u32 = counts.iter().sum();
        let brightness = if total > 0 {
            let mean: f32 = counts
                .iter()
                .enumerate()
                .map(|(i, &count)| i as f32 * count as f32)
                .sum::<f32>()
                / total as f32
                / 255.0;
            mean.clamp(0.0, 1.0)
        } else {
            0.5
        };

        // Contrast: standard deviation of luminance, normalized
        let contrast = if total > 0 {
            let mean: f32 = counts
                .iter()
                .enumerate()
                .map(|(i, &count)| i as f32 * count as f32)
                .sum::<f32>()
                / total as f32;
            let var: f32 = counts
                .iter()
                .enumerate()
                .map(|(i, &count)| {
                    let diff = i as f32 - mean;
                    diff * diff * count as f32
                })
                .sum::<f32>()
                / total as f32;
            (var.sqrt() / 255.0).clamp(0.0, 1.0)
        } else {
            0.5
        };

        // Estimate color temperature from histogram balance:
        // weight low bins as warmer, high bins as cooler
        let cct = if total > 0 {
            let warm: u32 = counts[..64].iter().sum();
            let cool: u32 = counts[192..].iter().sum();
            let ratio = if warm + cool > 0 {
                cool as f32 / (warm + cool) as f32
            } else {
                0.5
            };
            2000.0 + ratio * 8000.0 // 2000K (warm) → 10000K (cool)
        } else {
            5500.0
        };

        // Noise level: estimate from high-frequency histogram variation
        let noise_level = if total > 0 {
            let mut adjacent_diff: f32 = 0.0;
            for i in 1..256 {
                adjacent_diff += (counts[i] as i32 - counts[i - 1] as i32).abs() as f32;
            }
            (adjacent_diff / total as f32 / 2.0).clamp(0.0, 0.3)
        } else {
            0.1
        };

        RectifierMetadata {
            histogram: counts,
            cct,
            wb_gains: [1.0, 1.0, 1.0],
            exposure_time: 0.033,
            iso_gain: 1.0,
            target_brightness: 0.5,
            af_position: 0.5,
            af_sharpness: 0.5,
            awb_gains: [1.0, 1.0, 1.0],
            awb_confidence: 0.5,
            brightness,
            contrast,
            noise_level,
            timestamp: timestamp_ns,
        }
    }

    #[test]
    fn metadata_projection_matches_the_pre_unification_values() {
        // A realistic 16x16 RAW16 frame: a dark 8-bin luma band over 12
        // columns and a bright 8-bin band over 4 columns, so the mean,
        // the band-edge noise and the warm/cool cct balance are all
        // exercised with deterministic counts (24 per dark bin, 8 per
        // bright bin, 256 pixels total).
        let mut data = Vec::with_capacity(16 * 16 * 2);
        for x in 0..16u32 {
            for y in 0..16u32 {
                let luma = if x < 12 { 32 + (y % 8) } else { 200 + (y % 8) };
                // RAW16 little-endian, high byte carries the luma.
                data.extend_from_slice(&((luma as u16) << 8).to_le_bytes());
            }
        }
        let mut frame = IspFrame::new(16, 16, FrameFormat::RawSensor);
        frame.data = FrameBytes::from(data);
        frame.timestamp_ns = 987_654_321;

        let projected = RectifierMetadata::from(&frame.metadata());
        let legacy = legacy_extract_metadata(&frame.data, frame.format, frame.timestamp_ns);

        // Hardcoded placeholders and the timestamp are exact.
        assert_eq!(projected.wb_gains, legacy.wb_gains);
        assert_eq!(projected.exposure_time, legacy.exposure_time);
        assert_eq!(projected.iso_gain, legacy.iso_gain);
        assert_eq!(projected.target_brightness, legacy.target_brightness);
        assert_eq!(projected.af_position, legacy.af_position);
        assert_eq!(projected.af_sharpness, legacy.af_sharpness);
        assert_eq!(projected.awb_gains, legacy.awb_gains);
        assert_eq!(projected.awb_confidence, legacy.awb_confidence);
        assert_eq!(projected.timestamp, legacy.timestamp);

        // Derivations: the old code computed them from u32 counts, the
        // new one from normalized f32 fractions — scale-equivalent but
        // not bit-identical (f32 rounding differs in the last ulps), so
        // the tolerances are pinned explicitly (review note §1).
        assert!((projected.brightness - legacy.brightness).abs() < 1e-4);
        assert!((projected.contrast - legacy.contrast).abs() < 1e-4);
        assert!((projected.noise_level - legacy.noise_level).abs() < 1e-4);
        // cct is a ratio of warm/cool mass sums: fraction rounding
        // shifts it by well under 1 K for this histogram.
        assert!((projected.cct - legacy.cct).abs() < 1.0);

        // Histogram: the projection scales fractions to 10 000 counts
        // (the plugin renormalizes, so the distribution is preserved);
        // compare as fractions per bin.
        let legacy_total: f32 = legacy.histogram.iter().sum::<u32>() as f32;
        for bin in 0..256 {
            let old_fraction = legacy.histogram[bin] as f32 / legacy_total;
            let new_fraction = projected.histogram[bin] as f32 / 10_000.0;
            assert!(
                (new_fraction - old_fraction).abs() < 2e-4,
                "bin {bin}: legacy={old_fraction} projected={new_fraction}"
            );
        }
    }
}
