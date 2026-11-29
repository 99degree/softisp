//! Input feature construction for the Burn rectifier model.

use cam_isp::{controller::IspController, engine::ProcessParams};

pub const HISTOGRAM_LEN: usize = 256;
pub const METADATA_LEN: usize = 52;
const HISTOGRAM_SUM: f32 = 10_000.0;

#[derive(Debug, Clone)]
pub struct RectifierFeatures {
    pub histogram: [f32; HISTOGRAM_LEN],
    pub metadata: [f32; METADATA_LEN],
}

impl RectifierFeatures {
    /// Build the model input from the current frame and controller state.
    ///
    /// The histogram is taken from the controller's ready slot when available,
    /// otherwise it is estimated from the raw byte buffer. Metadata follows the
    /// existing `isp-rectifier` 52-float layout; unused dimensions stay zero.
    pub fn from_frame(params: &ProcessParams<'_>, controller: &IspController) -> Self {
        let ready = controller.ready_stats();
        let mut histogram =
            histogram_from_stats_or_raw(ready.histogram, ready.histogram_valid, params.buf);
        normalize_histogram(&mut histogram);

        let tone = ready.tone_stats;
        let awb = params
            .awb_gains
            .unwrap_or_else(|| controller.get_awb_gains());
        let vcm = params
            .isp_params
            .as_ref()
            .map_or(0.0, |isp| isp.vcm_position);
        let exposure_ns = controller.ae_state.smoothed_exposure_ns.max(0) as f32;
        let iso = controller.ae_state.smoothed_iso.max(1) as f32;
        let brightness = finite_or(tone.first().copied().unwrap_or(0.5), 0.5);
        let contrast = finite_or(
            tone.get(2).copied().unwrap_or(1.0) - tone.get(1).copied().unwrap_or(0.0),
            0.5,
        );

        let mut metadata = [0.0f32; METADATA_LEN];
        metadata[0] = finite_or(
            controller.estimated_cct.unwrap_or(6500) as f32 / 10_000.0,
            0.65,
        )
        .clamp(0.0, 1.2);
        metadata[1] = finite_or(awb[0], 1.0).clamp(0.1, 5.0);
        metadata[2] = finite_or(awb[1], 1.0).clamp(0.1, 5.0);
        metadata[3] = finite_or(awb[2], 1.0).clamp(0.1, 5.0);
        metadata[4] = (exposure_ns / 100_000_000.0).clamp(0.0, 1.0);
        metadata[5] = (iso.log2() / 14.0).clamp(0.0, 1.0);
        metadata[6] = finite_or(vcm, 0.0).clamp(0.0, 1.0);
        metadata[7] = contrast.clamp(0.0, 1.0);
        metadata[8] = brightness.clamp(0.0, 1.0);
        metadata[9] = contrast.clamp(0.0, 1.0);
        metadata[10] = finite_or(controller.exposure_gain / 4.0, 0.25).clamp(0.0, 1.0);

        Self {
            histogram,
            metadata,
        }
    }
}

fn histogram_from_stats_or_raw(coarse: [f32; 16], valid: bool, raw: &[u8]) -> [f32; HISTOGRAM_LEN] {
    let mut histogram = [0.0f32; HISTOGRAM_LEN];
    if valid && coarse.iter().any(|value| *value > 0.0) {
        for (index, value) in histogram.iter_mut().enumerate() {
            *value = coarse[index / 16] / 16.0;
        }
        return histogram;
    }

    if raw.is_empty() {
        histogram.fill(1.0);
        return histogram;
    }

    let chunk_len = raw.len().div_ceil(HISTOGRAM_LEN).max(1);
    for (index, chunk) in raw.chunks(chunk_len).take(HISTOGRAM_LEN).enumerate() {
        let sum: f32 = chunk.iter().map(|byte| f32::from(*byte)).sum();
        histogram[index] = sum / chunk.len() as f32;
    }
    histogram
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
        let histogram = histogram_from_stats_or_raw(coarse, true, &[]);
        assert_eq!(histogram.len(), HISTOGRAM_LEN);
        assert_eq!(histogram[0], 1.0);
        assert_eq!(histogram[15], 1.0);
        assert_eq!(histogram[16], 0.0);
    }
}
