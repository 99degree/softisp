//! Per-frame parameter resolution. Split out of `mnnengine/mod.rs`.

use super::*;

/// The controller fields the graph is fed from, captured once per frame.
///
/// Taken as a snapshot so the controller lock is released before the encode —
/// holding it across inference would serialise every frame against the 3A maths.
pub(super) struct ControllerState {
    pub(super) awb: [f32; 3],
    pub(super) ccm: [f32; 9],
    pub(super) tone: cam_types::ToneParams,
    pub(super) frames: u32,
    /// Auto-exposure gain, already including the histogram constraint.
    pub(super) exposure_gain: f32,
    /// Lens-shading strength EMA the gain map is built from. Sampled with the
    /// rest of the 3A state so the per-frame refresh check needs no second
    /// controller lock.
    pub(super) lsc: f32,
}

/// The per-frame ISP parameters after 3A precedence is applied.
pub(super) struct FrameParams {
    pub(super) ccm: Option<[f32; 9]>,
    pub(super) tone: cam_types::ToneParams,
    pub(super) bayer: Option<[f32; 4]>,
    pub(super) awb: Option<[f32; 3]>,
    pub(super) input_scale: f32,
    pub(super) exposure_gain: f32,
}

/// Resolves `ProcessParams` overrides over the controller snapshot and the
/// profile defaults.
pub(super) struct FrameParamsBuilder {
    pub(super) normalizes_at_input: bool,
}

impl FrameParamsBuilder {
    pub(super) fn resolve(&self, ctrl: Option<&ControllerState>, p: &ProcessParams) -> FrameParams {
        // CFA planes are in physical quad order, so [R,G,B] must be mapped by
        // the sensor pattern; writing them straight would colour-cast GRBG.
        let ctrl_bayer: [f32; 4] = match ctrl {
            Some(c) => cam_isp::bayer_planes::gains_by_plane(&c.awb, p.bayer_pattern),
            None => [1.0; 4],
        };
        let bayer_src: [f32; 4] = p.bayer_gains.unwrap_or(ctrl_bayer);
        let ccm_src: Option<[f32; 9]> = p.ccm_matrix.or(ctrl.map(|c| c.ccm));
        let tone_base: &cam_types::ToneParams = match ctrl {
            Some(c) if c.frames > 0 => &c.tone,
            _ => &p.tone_params,
        };
        let awb = p.awb_gains;

        // Without NormalizeBlock the graph stays in raw counts, so additive
        // brightness must be scaled here; contrast is scale-invariant.
        let input_scale = if self.normalizes_at_input || p.sensor_max <= 1.0 {
            1.0
        } else {
            p.sensor_max
        };

        let mut isp_plane_gains = [1.0f32; 4];
        let (override_ccm, override_tone) = if let Some(ref params) = p.isp_params {
            let tone = cam_types::ToneParams {
                contrast: params.tone.contrast,
                brightness: params.tone.brightness,
                gamma: params.tone.gamma,
                ..Default::default()
            };
            (Some(params.ccm.matrix), Some(tone))
        } else {
            (None, None)
        };
        let tone = if self.normalizes_at_input {
            override_tone.as_ref().unwrap_or(tone_base).clone()
        } else {
            let base = override_tone.as_ref().unwrap_or(tone_base);
            cam_types::ToneParams {
                contrast: base.contrast,
                brightness: base.brightness * input_scale,
                gamma: base.gamma,
                ..base.clone()
            }
        };
        if let Some(wb) = p.isp_params.as_ref() {
            isp_plane_gains = cam_isp::bayer_planes::gains_by_plane(
                &[wb.wb.r, wb.wb.g, wb.wb.b],
                p.bayer_pattern,
            );
        }
        let override_bayer = p.isp_params.as_ref().map(|_| isp_plane_gains);
        let ccm = override_ccm.or(ccm_src);
        let tone = override_tone.unwrap_or(tone);
        let bayer = override_bayer.or(Some(bayer_src));

        FrameParams {
            ccm,
            tone,
            bayer,
            awb,
            input_scale,
            exposure_gain: ctrl.map_or(1.0, |c| c.exposure_gain),
        }
    }
}
