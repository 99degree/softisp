//! Tone aliases, white level and clip bounds for profiles with `IspParams`.
//! Split out of `mnnengine/tensors/mod.rs`.

use super::*;

impl MnnEngine {
    /// Tone aliases, white level and clip bounds, for every profile that has
    /// `IspParams`.
    pub(super) fn write_tone_aliases(
        &self,
        binder: &mut TensorBinder,
        isp_params: Option<&crate::isp_params::IspParams>,
        white_level: f32,
        input_scale: f32,
    ) {
        // Tone inverse gamma exponent `[1]` — canonical + legacy spellings so
        // whichever block (`ToneBlock` or `GammaBlock`) the profile uses gets
        // the value. Names the session lacks are silently dropped by the flush.
        if let Some(isp) = isp_params {
            let inv_gamma = if isp.tone.gamma > 0.0 {
                1.0 / isp.tone.gamma
            } else {
                1.0
            };
            for name in crate::tensor_names::TONE_INV_GAMMA_ALIASES {
                binder.write_f32(name, inv_gamma);
            }
            for name in crate::tensor_names::TONE_CONTRAST_ALIASES {
                binder.write_f32(name, isp.tone.contrast);
            }
            for name in crate::tensor_names::TONE_BRIGHTNESS_ALIASES {
                binder.write_f32(name, isp.tone.brightness);
            }
            for name in crate::tensor_names::TONE_EXPOSURE_ALIASES {
                binder.write_f32(name, 1.0);
            }
            // White level — sensor full-well value for normalization.
            for name in crate::tensor_names::ISP_WHITE_LEVEL_ALIASES {
                binder.write_f32(name, white_level.max(1.0));
            }
            // Clip bounds — shared across BlcBlock/ToneBlock/AutoContrastBlock/
            // DisplayBlock.
            for name in crate::tensor_names::CLIP_ZERO_ALIASES {
                binder.write_f32(name, 0.0);
            }
            for name in crate::tensor_names::CLIP_ONE_ALIASES {
                binder.write_f32(name, if input_scale != 1.0 { input_scale } else { 1.0 });
            }
        }
    }
}
