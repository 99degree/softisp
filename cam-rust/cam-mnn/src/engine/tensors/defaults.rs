//! Baseline stage defaults, per-frame `IspParams` overrides and the block
//! `extra_input_defaults` queue. Split out of `mnnengine/tensors/mod.rs`.

use super::*;

impl MnnEngine {
    /// Baseline values for the tone/sharpen/saturation stages before overrides.
    pub(super) fn write_stage_defaults(
        &self,
        binder: &mut TensorBinder,
        tone: &ToneParams,
        exposure_gain: f32,
        input_scale: f32,
        white_level: f32,
    ) {
        // SaturationBlock/scale [3] — per-channel saturation, from the tone
        // controller. Its `tone_saturation` was previously ignored here, so the
        // stage always ran at 1.0 and the controller's tuning never reached the
        // picture. The clamp is shared (`folding::saturation_scale`).
        binder.write_array(
            "saturation/scale",
            &folding::saturation_scale(tone.saturation),
        );
        // ToneBlock/exposure [1] — AE gain, applied before contrast/brightness.
        // Kept split (see `write_tone_aliases`): the legacy alias carries the
        // floored gain; the shared `ToneScalars::exposure` computes the same
        // value for the engines that write it to every alias.
        binder.write_f32("ToneBlock/exposure", exposure_gain.max(0.05));
        // Sharpen/strength [1] — sharpening strength
        binder.write_f32("Sharpen/strength", 1.0);
        // LdciBlock/strength [1] — local contrast strength
        binder.write_f32("LdciBlock/strength", 1.0);
        // FcsBlock/gain [3] — per-channel gain (default: identity)
        binder.write_array("FcsBlock/gain", &[1.0f32; 3]);
        // FcsBlock/bias [3] — per-channel bias (default: zero)
        binder.write_array("FcsBlock/bias", &[0.0f32; 3]);
        // NormalizeBlock/max_val [1] — the divisor that maps sensor counts to
        // [0,1].
        //
        // This used to be a fixed 65535. A 10-bit sensor reports a white level
        // of 1023, so a fully exposed pixel arrived at 1023/65535 = 0.0156 and
        // the display — whose Conv carries the [0,1]→[0,255] scale — handed
        // back 4/255. Every frame rendered essentially black while every stage
        // reported success, which is exactly what the log showed.
        //
        // `input_scale` is 1.0 when the pipeline defers the divide (no
        // NormalizeBlock then), so `white_level` is the sensor's own scale.
        let divisor = if input_scale > 1.0 {
            input_scale
        } else {
            white_level
        };
        binder.write_f32("NormalizeBlock/max_val", divisor.max(1.0));
    }

    /// Per-frame overrides for every block that reads an `IspParams` value.
    pub(super) fn write_isp_overrides(
        &self,
        binder: &mut TensorBinder,
        isp_params: Option<&cam_isp::isp_params::IspParams>,
        ccm: Option<&[f32; 9]>,
        input_scale: f32,
        white_level: f32,
        exposure_gain: f32,
    ) {
        // GammaBlock — inv_gamma, min, max, lift, norm; AutoContrastBlock;
        // DisplayBlock — clip bounds and white level. These all overlap the
        // canonical-first aliases written above for `isp_params`; writing them
        // here too keeps primitive-only profiles (which may skip ToneBlock)
        // covered for whichever block they actually declare. The inv_gamma /
        // contrast scalars come from the shared `folding::tone_scalar_set`
        // (same expression as `write_tone_aliases`).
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
            binder.write_f32("Gamma/min", isp.tone.black_crush);
            binder.write_f32("Gamma/max", isp.tone.white_clip);
            binder.write_f32("Gamma/lift", isp.tone.black_crush);
            binder.write_f32("Gamma/norm", 1.0);
            // AutoContrastBlock — lift, half, contrast_w
            binder.write_f32("AutoContrast/lift", isp.tone.black_crush);
            binder.write_f32("AutoContrast/half", 0.5);
            for name in cam_isp::tensor_names::TONE_CONTRAST_ALIASES {
                binder.write_f32(name, scalars.contrast);
            }
            // SaturationBlock/scale [3] — from saturation.factor. Kept
            // verbatim (not `folding::saturation_scale`): this override path
            // deliberately does not clamp, unlike the default path above.
            binder.write_array("saturation/scale", &[isp.saturation.factor; 3]);
            // Sharpen/strength [1] — from sharpen.amount
            binder.write_f32("Sharpen/strength", isp.sharpen.amount);
            // LdciBlock/strength [1] — local contrast strength
            binder.write_f32("LdciBlock/strength", isp.sharpen.radius.max(0.1));
            // FcsBlock/gain [3] — per-channel gain from CCM diagonal
            let fcs_gain = if let Some(ccm) = ccm {
                [ccm[0], ccm[4], ccm[8]]
            } else {
                [1.0f32; 3]
            };
            binder.write_array("FcsBlock/gain", &fcs_gain);
            // FcsBlock/bias [3] — per-channel bias
            binder.write_array("FcsBlock/bias", &[isp.tone.brightness; 3]);
            // NormalizeBlock/max_val [1] — the sensor's white level, same
            // value as the default path above. Deriving it from `blc.r` was
            // wrong: black level and white level are unrelated quantities.
            let divisor = if input_scale > 1.0 {
                input_scale
            } else {
                white_level
            };
            for name in cam_isp::tensor_names::ISP_WHITE_LEVEL_ALIASES {
                binder.write_f32(name, divisor.max(1.0));
            }
        }
    }

    /// Queue raw tensor bytes from each block's `extra_input_defaults()`.
    ///
    /// These are queued FIRST so the per-frame writes take precedence.
    ///
    /// `input_scale` is 1.0 unless the pipeline deferred the divide: then the
    /// frame is still in raw counts, so the display Conv — whose weights carry
    /// the [0,1] to [0,255] scaling — must be divided by the same factor or
    /// every pixel saturates on the first clamp.
    pub(super) fn write_block_defaults(&self, binder: &mut TensorBinder, input_scale: f32) {
        let defaults = self.default_inputs.lock().unwrap();
        for (name, data) in defaults.iter() {
            if input_scale != 1.0 && name == "DisplayBlock/conv_w" {
                let scaled: Vec<u8> = data
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .flat_map(|b| {
                        (f32::from_le_bytes(*b) / input_scale)
                            .to_le_bytes()
                            .to_vec()
                    })
                    .collect();
                binder.write_raw(name, &scaled);
                continue;
            }
            binder.write_raw(name, data);
        }
    }
}
