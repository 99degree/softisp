//! Clip bounds shared across the fused and primitive profiles. Split out of
//! `mnnengine/tensors/mod.rs`.

use super::*;

impl MnnEngine {
    /// Clip bounds shared across the fused and primitive profiles.
    pub(super) fn write_clip_bounds(&self, binder: &mut TensorBinder, input_scale: f32) {
        // Clip bounds shared across BlcBlock/ToneBlock/AutoContrastBlock/
        // DisplayBlock (and BayerWbBlock/CcmBlock_ccm/SaturationBlock/BlcBlock_dpc
        // in non-fused profiles). Canonical-first aliases cover the registered
        // namespaces; the loop below adds the namespaces the aliases don't.
        //
        // Kept divergence: the upper bound follows `input_scale` (the pipeline
        // defers the divide to the display Conv when it is not 1.0). The
        // shared `ToneScalars::clip_one` pins Burn's 1.0; MNN does not adopt
        // it (the fused RAW heads work in raw counts).
        if input_scale != 1.0 {
            let one = input_scale;
            for name in cam_isp::tensor_names::CLIP_ONE_ALIASES {
                binder.write_f32(name, one);
            }
            for ns in [
                "BayerWbBlock",
                "CcmBlock_ccm",
                "SaturationBlock",
                "BlcBlock_dpc",
            ] {
                binder.write_f32(&format!("{ns}/one"), one);
            }
        } else {
            for name in cam_isp::tensor_names::CLIP_ONE_ALIASES {
                binder.write_f32(name, 1.0);
            }
            for ns in [
                "BayerWbBlock",
                "CcmBlock_ccm",
                "SaturationBlock",
                "BlcBlock_dpc",
            ] {
                binder.write_f32(&format!("{ns}/one"), 1.0);
            }
        }
        for name in cam_isp::tensor_names::CLIP_ZERO_ALIASES {
            binder.write_f32(name, 0.0);
        }
        for ns in [
            "BayerWbBlock",
            "CcmBlock_ccm",
            "SaturationBlock",
            "BlcBlock_dpc",
        ] {
            binder.write_f32(&format!("{ns}/zero"), 0.0);
        }
    }
}
