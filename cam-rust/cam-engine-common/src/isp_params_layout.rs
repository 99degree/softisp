//! `IspParamsLayout` — fixed layout of the per-frame ISP param tensor.
//!
//! All per-frame ISP parameters are packed into a single 1-D f32 tensor
//! (`isp_params`) and uploaded once per frame instead of ~26 individual
//! `write_buffer` calls. The layout is fixed at compile time: the order of
//! `push_*` calls in [`apply_runtime_inputs`](cam_burn::pipeline::runtime::apply_runtime_inputs)
//! must match the order of `push_*` calls here.
//!
//! Each block reads its parameters from `isp_params` at its assigned offset
//! instead of from its own dedicated graph-input tensor.

/// The total number of f32 values in the `isp_params` tensor.
pub const ISP_PARAMS_LEN: usize = 136;

/// Offsets into the `isp_params` tensor for each parameter group.
#[derive(Debug, Clone, Copy, Default)]
pub struct IspParamsLayout {
    /// Bayer WB gains [4] — `context.bayer` ([R, Gr, Gb, B])
    pub bayer_wb_gains: usize,
    /// CCM matrix fused [16] — `folding::fused_demosaic_ccm` output `fused`
    pub ccm_w: usize,
    /// CCM bias fused [3] — `folding::fused_demosaic_ccm` output `bias`
    pub ccm_b: usize,
    /// Demosaic w [3] — `folding::demosaic_wb_fold` output
    pub demosaic_w: usize,
    /// Demosaic b [3] — zeros
    pub demosaic_b: usize,
    /// Bayer pattern [1] — `context.bayer_pattern as f32` (isp_unpack_blc)
    pub bayer_pattern_unpack_blc: usize,
    /// Sensor max white level [1] — `context.sensor_max.max(1.0)` (isp_unpack_blc)
    pub max_val_unpack_blc: usize,
    /// Bayer pattern [1] — `context.bayer_pattern as f32` (isp_unpack16_blc)
    pub bayer_pattern_unpack16_blc: usize,
    /// Sensor max white level [1] — `context.sensor_max.max(1.0)` (isp_unpack16_blc)
    pub max_val_unpack16_blc: usize,
    /// Bayer pattern [1] — `context.bayer_pattern as f32` (isp_unpack32_blc)
    pub bayer_pattern_unpack32_blc: usize,
    /// Sensor max white level [1] — `context.sensor_max.max(1.0)` (isp_unpack32_blc)
    pub max_val_unpack32_blc: usize,
    /// Bayer pattern [1] — `context.bayer_pattern as f32` (BlcBlock)
    pub bayer_pattern_blc_block: usize,
    /// Sensor max white level [1] — `context.sensor_max.max(1.0)` (BlcBlock)
    pub max_val_blc_block: usize,
    /// Bayer pattern [1] — `context.bayer_pattern as f32` (BlcBlock_dpc)
    pub bayer_pattern_blc_block_dpc: usize,
    /// Sensor max white level [1] — `context.sensor_max.max(1.0)` (BlcBlock_dpc)
    pub max_val_blc_block_dpc: usize,
    /// BLC normalized [4] — `folding::blc_normalized` output
    pub blc_vals: usize,
    /// Tone inv_gamma [1]
    pub tone_inv_gamma: usize,
    /// Tone contrast [1]
    pub tone_contrast: usize,
    /// Tone brightness [1]
    pub tone_brightness: usize,
    /// Tone exposure [1]
    pub tone_exposure: usize,
    /// Tone clip_zero [1]
    pub tone_clip_zero: usize,
    /// Tone clip_one [1]
    pub tone_clip_one: usize,
    /// Zero constant [1] — for BayerWbBlock/zero, etc.
    pub zero: usize,
    /// One constant [1] — for BayerWbBlock/one, etc.
    pub one: usize,
    /// Saturation scale [1]
    pub saturation_scale: usize,
    /// Sharpen strength [1]
    pub sharpen_strength: usize,
    /// Ldci strength [1]
    pub ldci_strength: usize,
    /// FcsBlock gain [3]
    pub fcs_gain: usize,
    /// FcsBlock bias [3]
    pub fcs_bias: usize,
    /// Vignetting LSC strength [1] (LSC gain map path)
    pub vignetting_strength_lsc: usize,
    /// Vignetting LSC strength [1] (display path)
    pub vignetting_strength_display: usize,
    /// Reserved padding so the tensor totals `ISP_PARAMS_LEN` values.
    pub padding: usize,
}

impl IspParamsLayout {
    /// Build the layout by pushing all params in the same order as
    /// `apply_runtime_inputs` pushes them.
    pub fn new() -> Self {
        let mut offset = 0;
        let mut push = |n: usize| {
            let o = offset;
            offset += n;
            o
        };

        let bayer_wb_gains = push(4);
        let ccm_w = push(16);
        let ccm_b = push(3);
        let demosaic_w = push(3);
        let demosaic_b = push(3);
        let bayer_pattern_unpack_blc = push(1);
        let max_val_unpack_blc = push(1);
        let bayer_pattern_unpack16_blc = push(1);
        let max_val_unpack16_blc = push(1);
        let bayer_pattern_unpack32_blc = push(1);
        let max_val_unpack32_blc = push(1);
        let bayer_pattern_blc_block = push(1);
        let max_val_blc_block = push(1);
        let bayer_pattern_blc_block_dpc = push(1);
        let max_val_blc_block_dpc = push(1);
        let blc_vals = push(4);
        let tone_inv_gamma = push(1);
        let tone_contrast = push(1);
        let tone_brightness = push(1);
        let tone_exposure = push(1);
        let tone_clip_zero = push(1);
        let tone_clip_one = push(1);
        let zero = push(1);
        let one = push(1);
        let saturation_scale = push(3);
        let sharpen_strength = push(1);
        let ldci_strength = push(1);
        let fcs_gain = push(3);
        let fcs_bias = push(3);
        let vignetting_strength_lsc = push(1);
        let vignetting_strength_display = push(1);
        // Release the mutable borrow on `offset` so we can read it for padding.
        drop(push);
        let padding = offset;

        IspParamsLayout {
            bayer_wb_gains,
            ccm_w,
            ccm_b,
            demosaic_w,
            demosaic_b,
            bayer_pattern_unpack_blc,
            max_val_unpack_blc,
            bayer_pattern_unpack16_blc,
            max_val_unpack16_blc,
            bayer_pattern_unpack32_blc,
            max_val_unpack32_blc,
            bayer_pattern_blc_block,
            max_val_blc_block,
            bayer_pattern_blc_block_dpc,
            max_val_blc_block_dpc,
            blc_vals,
            tone_inv_gamma,
            tone_contrast,
            tone_brightness,
            tone_exposure,
            tone_clip_zero,
            tone_clip_one,
            zero,
            one,
            saturation_scale,
            sharpen_strength,
            ldci_strength,
            fcs_gain,
            fcs_bias,
            vignetting_strength_lsc,
            vignetting_strength_display,
            padding,
        }
    }

    /// Total number of f32 values (should equal `ISP_PARAMS_LEN`).
    pub fn len(&self) -> usize {
        ISP_PARAMS_LEN
    }

    pub fn is_empty(&self) -> bool {
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn layout_total_matches_constant() {
        let layout = IspParamsLayout::new();
        assert_eq!(layout.len(), ISP_PARAMS_LEN);
    }

    #[test]
    fn layout_offsets_are_monotonic_and_non_overlapping() {
        let layout = IspParamsLayout::new();
        let offsets = [
            layout.bayer_wb_gains,
            layout.ccm_w,
            layout.ccm_b,
            layout.demosaic_w,
            layout.demosaic_b,
            layout.bayer_pattern_unpack_blc,
            layout.max_val_unpack_blc,
            layout.bayer_pattern_unpack16_blc,
            layout.max_val_unpack16_blc,
            layout.bayer_pattern_unpack32_blc,
            layout.max_val_unpack32_blc,
            layout.bayer_pattern_blc_block,
            layout.max_val_blc_block,
            layout.bayer_pattern_blc_block_dpc,
            layout.max_val_blc_block_dpc,
            layout.blc_vals,
            layout.tone_inv_gamma,
            layout.tone_contrast,
            layout.tone_brightness,
            layout.tone_exposure,
            layout.tone_clip_zero,
            layout.tone_clip_one,
            layout.zero,
            layout.one,
            layout.saturation_scale,
            layout.sharpen_strength,
            layout.ldci_strength,
            layout.fcs_gain,
            layout.fcs_bias,
            layout.vignetting_strength_lsc,
            layout.vignetting_strength_display,
            layout.padding,
        ];
        // First offset must be 0.
        assert_eq!(offsets[0], 0);
        // Offsets must be strictly increasing.
        for i in 1..offsets.len() {
            assert!(
                offsets[i] > offsets[i - 1],
                "offset {i} ({}) is not > previous offset {{i-1}} ({})",
                offsets[i],
                offsets[i - 1]
            );
        }
        // Offsets must be sequential with no gaps: each field starts where the
        // previous one ended.
        let sizes = [
            4, 16, 3, 3, 3, // bayer_wb_gains, ccm_w, ccm_b, demosaic_w, demosaic_b
            1, 1, 1, 1, 1, 1, // bayer_pattern_unpack_blc, max_val_unpack_blc,
            // bayer_pattern_unpack16_blc, max_val_unpack16_blc,
            // bayer_pattern_unpack32_blc, max_val_unpack32_blc
            1, 1, 1, 1, // bayer_pattern_blc_block, max_val_blc_block,
            // bayer_pattern_blc_block_dpc, max_val_blc_block_dpc
            4, // blc_vals
            1, 1, 1, 1, 1, 1, // tone_inv_gamma, tone_contrast, tone_brightness,
            // tone_exposure, tone_clip_zero, tone_clip_one
            1, 1, // zero, one
            3, 1, 1, // saturation_scale, sharpen_strength, ldci_strength
            3, 3, // fcs_gain, fcs_bias
            1, 1,  // vignetting_strength_lsc, vignetting_strength_display
            72, // padding (fills the rest to ISP_PARAMS_LEN)
        ];
        let mut expected = 0usize;
        for (i, &offset) in offsets.iter().enumerate() {
            assert_eq!(
                offset, expected,
                "offset {i} is {offset}, expected {expected}"
            );
            expected += sizes[i];
        }
        // The last field (padding) extends to ISP_PARAMS_LEN.
        assert_eq!(expected, ISP_PARAMS_LEN);
        // Last offset + its group size must equal ISP_PARAMS_LEN.
        let last_size = sizes.last().copied().unwrap_or(0);
        assert_eq!(offsets.last().unwrap() + last_size, ISP_PARAMS_LEN);
    }
}
