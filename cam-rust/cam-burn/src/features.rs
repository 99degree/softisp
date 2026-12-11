//! Input feature construction for the Burn rectifier model.
//!
//! The layout follows the training contract
//! (`isp-rectifier/MODEL_SPECIFICATION.md`, mirrored by
//! `isp-rectifier/src/types.rs::to_feature_vector`): the model predicts
//! valid parameters only for in-distribution inputs.

use cam_isp::{controller::IspController, engine::ProcessParams};

pub const HISTOGRAM_LEN: usize = 256;
pub const METADATA_LEN: usize = 52;
const HISTOGRAM_SUM: f32 = 10_000.0;
/// Training default noise level (spec: noise ∈ [0, 0.3]).
const DEFAULT_NOISE: f32 = 0.1;
/// Training default for features with no runtime metric.
const DEFAULT_FEATURE: f32 = 0.5;

#[derive(Debug, Clone)]
pub struct RectifierFeatures {
    pub histogram: [f32; HISTOGRAM_LEN],
    pub metadata: [f32; METADATA_LEN],
}

impl RectifierFeatures {
    /// Build the model input from the current frame and controller state.
    ///
    /// The histogram is taken from the controller's ready slot when available,
    /// otherwise it is computed from the raw buffer as luminance counts.
    /// Metadata follows the `isp-rectifier` 52-float layout; unused
    /// dimensions stay zero.
    pub fn from_frame(params: &ProcessParams<'_>, controller: &IspController) -> Self {
        let ready = controller.ready_stats();
        let (mut histogram, hist_usable) =
            histogram_from_stats_or_raw(ready.histogram, ready.histogram_valid, params.buf);
        normalize_histogram(&mut histogram);

        let tone = ready.tone_stats;
        // tone[5] = total_px: 0 means the stats slot was never filled.
        let tone_valid = finite_or(tone[5], 0.0) > 0.0;
        let awb = params
            .awb_gains
            .unwrap_or_else(|| controller.get_awb_gains());
        let vcm = params
            .isp_params
            .as_ref()
            .map_or(0.0, |isp| isp.vcm_position);
        let exposure_ns = controller.ae_state.smoothed_exposure_ns.max(0) as f32;
        let iso = controller.ae_state.smoothed_iso.max(1) as f32;

        // [8] brightness = luma mean 0-1, [9] contrast = luma std dev 0-1
        // (training: mean(raw)/white_level, std(raw)/white_level).
        let brightness = if hist_usable {
            histogram_mean(&histogram) / 255.0
        } else if tone_valid {
            finite_or(tone[0], DEFAULT_FEATURE)
        } else {
            DEFAULT_FEATURE
        };
        let contrast = if hist_usable {
            histogram_std(&histogram) / 255.0
        } else {
            DEFAULT_FEATURE
        };
        // [10] noise: histogram adjacent-bin estimator (the estimator
        // NeuralController::extract_metadata uses), scaled like training.
        let noise = if hist_usable {
            histogram_noise(&histogram)
        } else {
            DEFAULT_NOISE
        };

        let mut metadata = [0.0f32; METADATA_LEN];
        metadata[0] = finite_or(
            controller.estimated_cct.unwrap_or(6500) as f32 / 10_000.0,
            0.65,
        )
        .clamp(0.0, 1.2);
        metadata[1] = finite_or(awb[0], 1.0).clamp(0.1, 5.0);
        metadata[2] = finite_or(awb[1], 1.0).clamp(0.1, 5.0);
        metadata[3] = finite_or(awb[2], 1.0).clamp(0.1, 5.0);
        // [4] exposure time in seconds (training: raw exposure seconds).
        metadata[4] = (exposure_ns / 1_000_000_000.0).clamp(0.0, 1.0);
        // [5] log2(ISO)/14 over the absolute ISO (spec: [50, 12800]).
        metadata[5] = (iso.log2() / 14.0).clamp(0.0, 1.0);
        metadata[6] = finite_or(vcm, 0.0).clamp(0.0, 1.0);
        // [7] AF sharpness: no metric exists on IspController; the
        // training default stands in (as in NeuralController).
        metadata[7] = DEFAULT_FEATURE;
        metadata[8] = brightness.clamp(0.0, 1.0);
        metadata[9] = contrast.clamp(0.0, 1.0);
        metadata[10] = (noise / 0.3).clamp(0.0, 1.0);

        Self {
            histogram,
            metadata,
        }
    }
}

/// Expand the coarse stats histogram, else build a luminance histogram
/// from the raw buffer. Returns `(histogram, usable)`; an unusable
/// histogram is the uniform placeholder.
///
/// The raw path assumes little-endian u16 words (RAW16, the format the
/// HAL delivers and the format training DNGs use) normalized by the
/// frame max — mirroring training's `_compute_histogram`.
fn histogram_from_stats_or_raw(
    coarse: [f32; 16],
    valid: bool,
    raw: &[u8],
) -> ([f32; HISTOGRAM_LEN], bool) {
    let mut histogram = [0.0f32; HISTOGRAM_LEN];
    if valid && coarse.iter().any(|value| *value > 0.0) {
        for (index, value) in histogram.iter_mut().enumerate() {
            *value = coarse[index / 16] / 16.0;
        }
        return (histogram, true);
    }

    let words = raw.as_chunks::<2>().0;
    if words.is_empty() {
        histogram.fill(1.0);
        return (histogram, false);
    }

    let mut max = 0u16;
    for word in words {
        max = max.max(u16::from_le_bytes(*word));
    }
    if max == 0 {
        histogram.fill(1.0);
        return (histogram, false);
    }
    for word in words {
        let value = usize::from(u16::from_le_bytes(*word));
        histogram[value * (HISTOGRAM_LEN - 1) / usize::from(max)] += 1.0;
    }
    (histogram, true)
}

fn normalize_histogram(histogram: &mut [f32; HISTOGRAM_LEN]) {
    let sum: f32 = histogram
        .iter()
        .map(|value| finite_or(*value, 0.0).max(0.0))
        .sum();
    if sum <= 0.0 {
        histogram.fill(HISTOGRAM_SUM / HISTOGRAM_LEN as f32);
        return;
    }
    let scale = HISTOGRAM_SUM / sum;
    for value in histogram.iter_mut() {
        *value = finite_or(*value, 0.0).max(0.0) * scale;
    }
}

/// Weighted mean bin index (0..255) of the luminance histogram.
fn histogram_mean(histogram: &[f32; HISTOGRAM_LEN]) -> f32 {
    let total: f32 = histogram.iter().sum();
    if total <= 0.0 {
        return 127.5;
    }
    histogram
        .iter()
        .enumerate()
        .map(|(index, value)| index as f32 * value)
        .sum::<f32>()
        / total
}

/// Luma standard deviation in bin units (0..255) — the training
/// `contrast` quantity (`std(raw)/white_level`).
fn histogram_std(histogram: &[f32; HISTOGRAM_LEN]) -> f32 {
    let total: f32 = histogram.iter().sum();
    if total <= 0.0 {
        return 0.0;
    }
    let mean = histogram_mean(histogram);
    let var: f32 = histogram
        .iter()
        .enumerate()
        .map(|(index, value)| {
            let diff = index as f32 - mean;
            diff * diff * value
        })
        .sum::<f32>()
        / total;
    var.sqrt()
}

/// Noise proxy: adjacent-bin variation of the luminance histogram
/// (the estimator `NeuralController::extract_metadata` uses), in
/// [0, 0.3] — the training `noise_level` range.
fn histogram_noise(histogram: &[f32; HISTOGRAM_LEN]) -> f32 {
    let total: f32 = histogram.iter().sum();
    if total <= 0.0 {
        return DEFAULT_NOISE;
    }
    let mut adjacent_diff = 0.0f32;
    for index in 1..HISTOGRAM_LEN {
        adjacent_diff += (histogram[index] - histogram[index - 1]).abs();
    }
    (adjacent_diff / total / 2.0).clamp(0.0, 0.3)
}

fn finite_or(value: f32, fallback: f32) -> f32 {
    if value.is_finite() {
        value
    } else {
        fallback
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cam_isp::engine::ProcessParams;

    #[test]
    fn histogram_is_normalized_to_fixed_sum() {
        let params = ProcessParams::new(4, 4, &[1; 32]);
        let controller = IspController::new();
        let features = RectifierFeatures::from_frame(&params, &controller);
        let sum: f32 = features.histogram.iter().sum();
        assert!((sum - HISTOGRAM_SUM).abs() < 0.01, "sum={sum}");
        assert_eq!(features.metadata.len(), METADATA_LEN);
    }

    #[test]
    fn coarse_stats_expand_to_256_bins() {
        let mut coarse = [0.0; 16];
        coarse[0] = 16.0;
        let (histogram, usable) = histogram_from_stats_or_raw(coarse, true, &[]);
        assert!(usable);
        assert_eq!(histogram.len(), HISTOGRAM_LEN);
        assert_eq!(histogram[0], 1.0);
        assert_eq!(histogram[15], 1.0);
        assert_eq!(histogram[16], 0.0);
    }

    #[test]
    fn metadata_follows_training_contract() {
        let params = ProcessParams::new(4, 4, &[]);
        let mut controller = IspController::new();
        controller.ae_state.smoothed_exposure_ns = 33_333_333; // 30 fps
        controller.ae_state.smoothed_iso = 100;

        let features = RectifierFeatures::from_frame(&params, &controller);
        let m = &features.metadata;

        // [4] exposure time in seconds, not ns scaled by 1e8.
        assert!((m[4] - 0.033).abs() < 0.001, "meta[4]={}", m[4]);
        // [5] log2(absolute ISO)/14.
        assert!(
            (m[5] - 100.0f32.log2() / 14.0).abs() < 1e-6,
            "meta[5]={}",
            m[5]
        );
        // No stats and no buffer: training defaults for sharpness,
        // brightness, contrast and noise.
        assert_eq!(m[7], 0.5);
        assert_eq!(m[8], 0.5);
        assert_eq!(m[9], 0.5);
        assert!((m[10] - 0.1 / 0.3).abs() < 1e-6, "meta[10]={}", m[10]);
        // [11..] reserved.
        assert!(m[11..].iter().all(|&v| v == 0.0));
    }

    #[test]
    fn raw_buffer_histogram_is_luminance_counts() {
        // Two RAW16 words: 0 and 512 -> max 512 -> bins 0 and 255.
        let raw = [0x00, 0x00, 0x00, 0x02];
        let (histogram, usable) = histogram_from_stats_or_raw([0.0; 16], false, &raw);
        assert!(usable);
        assert_eq!(histogram[0], 1.0);
        assert_eq!(histogram[255], 1.0);
        assert_eq!(histogram[128], 0.0);

        let params = ProcessParams::new(2, 1, &raw);
        let features = RectifierFeatures::from_frame(&params, &IspController::new());
        // Symmetric two-bin histogram: mean 127.5 -> brightness 0.5.
        assert!((features.metadata[8] - 0.5).abs() < 1e-6);
        // Real counts, not a uniform placeholder: contrast > 0.
        assert!(features.metadata[9] > 0.0);
    }
}
