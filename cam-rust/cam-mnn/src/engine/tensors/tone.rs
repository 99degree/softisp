//! Tone aliases, white level and clip bounds for profiles with `IspParams`.
//! Split out of `mnnengine/tensors/mod.rs`.

use super::*;

impl MnnEngine {
    /// Tone aliases, white level and clip bounds, for every profile that has
    /// `IspParams`.
    pub(super) fn write_tone_aliases(
        &self,
        binder: &mut TensorBinder,
        isp_params: Option<&cam_isp::isp_params::IspParams>,
        white_level: f32,
        input_scale: f32,
        exposure_gain: f32,
    ) {
        // Tone inverse gamma exponent `[1]` — canonical + legacy spellings so
        // whichever block (`ToneBlock` or `GammaBlock`) the profile uses gets
        // the value. Names the session lacks are silently dropped by the flush.
        // The scalar set is shared with Burn (`folding::tone_scalar_set`);
        // this writer keeps its own exposure and clip variants (kept
        // divergences, commented at each write).
        if let Some(isp) = isp_params {
            let scalars = folding::tone_scalar_set(
                isp.tone.gamma,
                isp.tone.contrast,
                isp.tone.brightness,
                exposure_gain,
            );
            for name in cam_isp::tensor_names::TONE_INV_GAMMA_ALIASES {
                binder.write_f32(name, scalars.inv_gamma);
            }
            for name in cam_isp::tensor_names::TONE_CONTRAST_ALIASES {
                binder.write_f32(name, scalars.contrast);
            }
            for name in cam_isp::tensor_names::TONE_BRIGHTNESS_ALIASES {
                binder.write_f32(name, scalars.brightness);
            }
            // Kept divergence: the canonical exposure alias stays 1.0 here;
            // the floored AE gain reaches the graph through the legacy
            // `ToneBlock/exposure` written in `write_stage_defaults`. Burn
            // writes the gain to every alias (the shared
            // `ToneScalars::exposure`, computed above but not consumed here).
            for name in cam_isp::tensor_names::TONE_EXPOSURE_ALIASES {
                binder.write_f32(name, 1.0);
            }
            // White level — sensor full-well value for normalization.
            for name in cam_isp::tensor_names::ISP_WHITE_LEVEL_ALIASES {
                binder.write_f32(name, white_level.max(1.0));
            }
            // Clip bounds — shared across BlcBlock/ToneBlock/AutoContrastBlock/
            // DisplayBlock.
            for name in cam_isp::tensor_names::CLIP_ZERO_ALIASES {
                binder.write_f32(name, scalars.clip_zero);
            }
            // Kept divergence: the upper bound follows `input_scale` (the
            // pipeline defers the divide to the display Conv when it is not
            // 1.0). The shared `ToneScalars::clip_one` pins Burn's 1.0; MNN
            // does not adopt it.
            for name in cam_isp::tensor_names::CLIP_ONE_ALIASES {
                binder.write_f32(name, if input_scale != 1.0 { input_scale } else { 1.0 });
            }
        }
    }
}
