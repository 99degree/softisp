//! Per-frame runtime inputs: the resolved parameters uploaded to the
//! graph and the context they are derived from. Split out of
//! `pipeline/mod.rs`.

#![allow(unused_imports)]
#![allow(unused_variables)]

use super::{shape, Inputs};
use crate::telemetry;
use burn::prelude::{Device, Int, Tensor};
use burn::tensor::TensorData;
use cam_engine_common::folding;
use cam_engine_common::isp_params_layout::{IspParamsLayout, ISP_PARAMS_LEN};
use cam_isp::blocks::VignettingBlock;
use cam_isp::error::{IspError, IspResult};
use cam_types::frame::ExternalBuffer;
use cam_types::frame_bytes::FrameBytes;
use cam_types::isp_params::ToneParams as IspToneParams;
use cam_types::tensor_names::{
    ccm_matrix_aliases, BAYER_PATTERN_ALIASES, BAYER_WB_GAINS_ALIASES, BLC_VALS_ALIASES,
    CLIP_ONE_ALIASES, CLIP_ZERO_ALIASES, DEMOSAIC_CCM_B_ALIASES, DEMOSAIC_CCM_W_ALIASES,
    ISP_WHITE_LEVEL_ALIASES, TONE_BRIGHTNESS_ALIASES, TONE_CONTRAST_ALIASES, TONE_EXPOSURE_ALIASES,
    TONE_INV_GAMMA_ALIASES,
};

/// Copy `vals` into `isp` at `offset`. Used to pack per-frame ISP parameters
/// into a single tensor (A3c).
fn push_at(isp: &mut [f32], offset: usize, vals: &[f32]) {
    isp[offset..offset + vals.len()].copy_from_slice(vals);
}

pub(super) struct RuntimeInputs<'a> {
    pub(super) inputs: &'a Inputs,
    pub(super) device: &'a Device,
}

impl RuntimeInputs<'_> {
    pub(super) fn scalar(&self, name: &str) -> IspResult<f32> {
        self.inputs.scalar(name)
    }

    pub(super) fn f32<const D: usize>(&self, name: &str) -> IspResult<Tensor<D>> {
        let spec = self.inputs.spec(name)?;
        if !spec.int_values.is_empty() {
            return Err(IspError::Unsupported(format!(
                "Burn pipeline tensor `{name}` was bound as an integer tensor"
            )));
        }
        let dims = shape::<D>(&spec.dims, spec.f32_values.len())
            .map_err(|error| IspError::Unsupported(format!("Burn tensor `{name}`: {error}")))?;
        // Per-frame param-tensor upload: f32 values, 4 B/element.
        telemetry::note_upload(spec.f32_values.len() as u64 * 4);
        Ok(Tensor::from_data(
            TensorData::new(spec.f32_values.clone(), dims),
            self.device,
        ))
    }

    pub(super) fn i32<const D: usize>(&self, name: &str) -> IspResult<Tensor<D, Int>> {
        let spec = self.inputs.spec(name)?;
        if !spec.f32_values.is_empty() {
            return Err(IspError::Unsupported(format!(
                "Burn pipeline tensor `{name}` was bound as a float tensor"
            )));
        }
        let dims = shape::<D>(&spec.dims, spec.int_values.len())
            .map_err(|error| IspError::Unsupported(format!("Burn tensor `{name}`: {error}")))?;
        // Per-frame param-tensor upload: the `Int` tensor is i32 on the device
        // (4 B/element) even though the host spec carries i64 values.
        telemetry::note_upload(spec.int_values.len() as u64 * 4);
        Ok(Tensor::from_data(
            TensorData::new(spec.int_values.clone(), dims),
            self.device,
        ))
    }
}
pub(super) struct RuntimeContext {
    pub(super) bayer_pattern: i32,
    pub(super) sensor_max: f32,
    pub(super) blc_values: Option<[f32; 4]>,
    pub(super) width: u32,
    pub(super) height: u32,
    pub(super) isp_tone: IspToneParams,
    pub(super) isp_saturation: f32,
    pub(super) isp_sharpen: f32,
    pub(super) bayer: [f32; 4],
    pub(super) ccm: [f32; 9],
    pub(super) exposure: f32,
    pub(super) lsc_strength: f32,
    pub(super) ldci_strength: f32,
}

pub(crate) struct PipelineOutput {
    pub width: u32,
    pub height: u32,
    /// Mapping-backed frame bytes from the decode phase (empty when the
    /// pixels live in the caller's buffer, `external`).
    pub data: FrameBytes,
    pub float_data: Option<Vec<f32>>,
    pub external: Option<ExternalBuffer>,
}

/// Widths of the fixed host-side statistics fields.
///
/// The batched readback is scoped to these before it is queued (`batch_stats`
/// in `exec.rs`): a block output wider than the field it fills (padding,
/// extra histogram bins) then costs no readback bytes for the excess.
/// `parse_stats` (`stats.rs`) decodes exactly these prefixes.
pub(super) const CALIBRATION_VALUES: usize = 24;
pub(super) const TONE_VALUES: usize = 6;
pub(super) const HISTOGRAM_BINS: usize = 16;

/// Statistics parsed from the batched readback produced by one frame.
///
/// They are resolved at the start of the *next* frame so the GPU sync stays
/// off the display critical path. `zone_dims` is the grid behind `zone_stats`.
#[derive(Debug, Clone, Default)]
pub(crate) struct PipelineStats {
    pub calibration: Option<[f32; CALIBRATION_VALUES]>,
    pub channel_means: Option<[f32; 3]>,
    pub tone_stats: Option<[f32; TONE_VALUES]>,
    pub histogram: Option<[f32; HISTOGRAM_BINS]>,
    pub zone_stats: Option<Vec<f32>>,
    pub zone_dims: Option<(usize, usize)>,
    /// Normalized raw input estimate of the frame that produced these stats:
    /// `(raw mean - black) / sensor_max`, captured alongside the stats so a
    /// consumer never pairs one frame's input with another frame's means.
    pub input: Option<f32>,
}
/// Graph outputs of one frame. The stats sections are optional so a chain
/// without stats blocks (the no-stats FUSED perf chain) can return only the
/// display tensor instead of fabricating outputs its pruned graph never
/// produced.
pub(super) struct OutputTensors {
    pub(super) calibration: Option<Tensor<2>>,
    pub(super) zone: Option<Tensor<4>>,
    pub(super) channel: Option<Tensor<2>>,
    pub(super) tone: Option<Tensor<1>>,
    pub(super) histogram: Option<Tensor<1>>,
}
pub(super) fn apply_runtime_inputs(
    inputs: &mut Inputs,
    context: &RuntimeContext,
    runtime_graph: bool,
) {
    let layout = IspParamsLayout::new();
    let mut isp_params = vec![0.0f32; ISP_PARAMS_LEN];

    let pattern = context.bayer_pattern.clamp(0, 3) as usize;
    // Shared with MNN (`folding::demo_table`); the clamped pattern is already
    // in 0..=3, so the two-bit mask is a no-op and the selection is
    // bit-identical to the old local match.
    let demo = folding::demo_table(pattern as i32);
    let wb_folded = !inputs.has("BAYERWBBLOCK/BAYER_GAINS");
    let fused_ccm = inputs.has("DEMOSAICCCMBLOCK/W");
    let primitive_demosaic = inputs.has("DemosaicBlock/w");
    let tone_stage = inputs.has("ToneBlock/contrast");
    let tone = &context.isp_tone;

    // The tail downscale (LITE's declared working size, or the app's post-CCM
    // tail extent) needs no per-frame binding here: `Inputs` is built from the
    // actual chain (`BurnPipeline::new`), so the spec already carries the
    // block's own baked geometry — the value the graph's static shapes expect
    // (`RgbDownscaleBlock` declares its `sizes` input with a block default;
    // `AdaptiveDownscaleBlock` emits its scales as an initializer, and its
    // fused form's `/hw` comes from `extra_input_defaults`). Deriving the
    // extent from the frame instead would force the tail to half the sensor,
    // which is wrong for a tail downscaled further (A3a).

    push_at(&mut isp_params, layout.bayer_wb_gains, &context.bayer);
    for name in BAYER_WB_GAINS_ALIASES {
        inputs.set_f32(name, &context.bayer);
    }
    if fused_ccm {
        // Shared with MNN (`folding::fused_demosaic_ccm`, moved verbatim);
        // `tone_stage` must stay a parameter — folding tone unconditionally
        // would apply it twice on chains where ToneBlock reads its own
        // contrast further down.
        let (fused, bias) = folding::fused_demosaic_ccm(
            &context.ccm,
            &demo,
            &context.bayer,
            tone.contrast,
            tone.brightness,
            wb_folded,
            tone_stage,
        );
        push_at(&mut isp_params, layout.ccm_w, &fused);
        push_at(&mut isp_params, layout.ccm_b, &bias);
        for name in DEMOSAIC_CCM_W_ALIASES {
            inputs.set_f32(name, &fused);
        }
        for name in DEMOSAIC_CCM_B_ALIASES {
            inputs.set_f32(name, &bias);
        }
    }

    // Shared with MNN (`folding::demosaic_wb_fold`, moved verbatim); `apply`
    // is the resolved sink condition.
    let demo_wb = folding::demosaic_wb_fold(&demo, &context.bayer, wb_folded && !fused_ccm);
    push_at(&mut isp_params, layout.demosaic_w, &demo_wb);
    push_at(&mut isp_params, layout.demosaic_b, &[0.0f32; 3]);
    inputs.set_f32("DemosaicBlock/w", &demo_wb);
    inputs.set_f32("DemosaicBlock/b", &[0.0f32; 3]);

    // Shared with MNN (`folding::ccm_wb_fold`, moved verbatim); last-resort
    // fold, only when neither demosaic sink exists.
    let ccm_matrix = folding::ccm_wb_fold(
        &context.ccm,
        &demo,
        &context.bayer,
        wb_folded && !fused_ccm && !primitive_demosaic,
    );
    push_at(&mut isp_params, layout.ccm_w, &ccm_matrix);
    for name in ccm_matrix_aliases("ccm") {
        inputs.set_f32(&name, &ccm_matrix);
    }

    let ee_kernel: [f32; 27] = [
        0.0, -0.5, 0.0, -0.5, 3.0, -0.5, 0.0, -0.5, 0.0, //
        0.0, -0.5, 0.0, -0.5, 3.0, -0.5, 0.0, -0.5, 0.0, //
        0.0, -0.5, 0.0, -0.5, 3.0, -0.5, 0.0, -0.5, 0.0,
    ];
    inputs.set_f32("EeBlock/kernel_ee", &ee_kernel);
    inputs.set_f32("EeBlock/bias_ee", &[0.0f32; 3]);

    // Bayer pattern + max val (per unpack block)
    for namespace in [
        "isp_unpack_blc",
        "isp_unpack16_blc",
        "isp_unpack32_blc",
        "BlcBlock",
        "BlcBlock_dpc",
    ] {
        push_at(
            &mut isp_params,
            layout.bayer_pattern_unpack_blc,
            &[pattern as f32],
        );
        push_at(
            &mut isp_params,
            layout.max_val_unpack_blc,
            &[context.sensor_max.max(1.0)],
        );
        push_at(
            &mut isp_params,
            layout.bayer_pattern_unpack16_blc,
            &[pattern as f32],
        );
        push_at(
            &mut isp_params,
            layout.max_val_unpack16_blc,
            &[context.sensor_max.max(1.0)],
        );
        push_at(
            &mut isp_params,
            layout.bayer_pattern_unpack32_blc,
            &[pattern as f32],
        );
        push_at(
            &mut isp_params,
            layout.max_val_unpack32_blc,
            &[context.sensor_max.max(1.0)],
        );
        push_at(
            &mut isp_params,
            layout.bayer_pattern_blc_block,
            &[pattern as f32],
        );
        push_at(
            &mut isp_params,
            layout.max_val_blc_block,
            &[context.sensor_max.max(1.0)],
        );
        push_at(
            &mut isp_params,
            layout.bayer_pattern_blc_block_dpc,
            &[pattern as f32],
        );
        push_at(
            &mut isp_params,
            layout.max_val_blc_block_dpc,
            &[context.sensor_max.max(1.0)],
        );

        // Bayer pattern alias + white level alias
        push_at(
            &mut isp_params,
            layout.bayer_pattern_unpack_blc,
            &[pattern as f32],
        );
        push_at(
            &mut isp_params,
            layout.max_val_unpack_blc,
            &[context.sensor_max.max(1.0)],
        );

        inputs.set_f32(&format!("{namespace}/bayer_pattern"), &[pattern as f32]);
        inputs.set_f32(
            &format!("{namespace}/max_val"),
            &[context.sensor_max.max(1.0)],
        );
    }
    for name in BAYER_PATTERN_ALIASES {
        inputs.set_f32(name, &[pattern as f32]);
    }
    for name in ISP_WHITE_LEVEL_ALIASES {
        inputs.set_f32(name, &[context.sensor_max.max(1.0)]);
    }
    inputs.set_f32("NormalizeBlock/max_val", &[context.sensor_max.max(1.0)]);
    if let Some(blc) = context.blc_values {
        // The primitive graph divides the frame by `max_val` before subtracting
        // BLC, so the sensor-count offsets must be normalized by the same
        // white level. Subtracting raw counts from a [0,1] tensor clamps the
        // whole frame to zero (or, through a non-neutral CCM, to magenta).
        // Shared (`folding::blc_normalized`, moved verbatim — Burn semantics;
        // MNN keeps raw BLC for its fused heads).
        let normalized = folding::blc_normalized(&blc, context.sensor_max);
        push_at(&mut isp_params, layout.blc_vals, &normalized);
        for name in BLC_VALS_ALIASES {
            inputs.set_f32(name, &normalized);
        }
    }

    // Shared with MNN (`folding::tone_scalar_set`): inv_gamma/contrast/
    // brightness identical; exposure and the clip pair follow Burn's
    // semantics (the floored gain to every alias, clip 1.0) — MNN keeps its
    // own variants at its call site.
    let scalars =
        folding::tone_scalar_set(tone.gamma, tone.contrast, tone.brightness, context.exposure);
    push_at(&mut isp_params, layout.tone_inv_gamma, &[scalars.inv_gamma]);
    push_at(&mut isp_params, layout.tone_contrast, &[scalars.contrast]);
    push_at(
        &mut isp_params,
        layout.tone_brightness,
        &[scalars.brightness],
    );
    push_at(&mut isp_params, layout.tone_exposure, &[scalars.exposure]);
    push_at(&mut isp_params, layout.tone_clip_zero, &[scalars.clip_zero]);
    push_at(&mut isp_params, layout.tone_clip_one, &[scalars.clip_one]);
    for name in TONE_INV_GAMMA_ALIASES {
        inputs.set_f32(name, &[scalars.inv_gamma]);
    }
    for name in TONE_CONTRAST_ALIASES {
        inputs.set_f32(name, &[scalars.contrast]);
    }
    for name in TONE_BRIGHTNESS_ALIASES {
        inputs.set_f32(name, &[scalars.brightness]);
    }
    for name in TONE_EXPOSURE_ALIASES {
        inputs.set_f32(name, &[scalars.exposure]);
    }
    for name in CLIP_ZERO_ALIASES {
        inputs.set_f32(name, &[scalars.clip_zero]);
    }
    for name in CLIP_ONE_ALIASES {
        inputs.set_f32(name, &[scalars.clip_one]);
    }

    // Zero/one constants
    push_at(&mut isp_params, layout.zero, &[0.0]);
    push_at(&mut isp_params, layout.one, &[1.0]);
    for namespace in [
        "BayerWbBlock",
        "CcmBlock_ccm",
        "SaturationBlock",
        "BlcBlock_dpc",
    ] {
        inputs.set_f32(&format!("{namespace}/zero"), &[0.0]);
        inputs.set_f32(&format!("{namespace}/one"), &[1.0]);
    }

    // Saturation + sharpen + Ldci + FCS
    push_at(
        &mut isp_params,
        layout.saturation_scale,
        &folding::saturation_scale(context.isp_saturation),
    );
    push_at(
        &mut isp_params,
        layout.sharpen_strength,
        &[context.isp_sharpen],
    );
    push_at(
        &mut isp_params,
        layout.ldci_strength,
        &[context.ldci_strength],
    );
    push_at(
        &mut isp_params,
        layout.fcs_gain,
        &[context.ccm[0], context.ccm[4], context.ccm[8]],
    );
    push_at(&mut isp_params, layout.fcs_bias, &[tone.brightness; 3]);
    inputs.set_f32(
        "saturation/scale",
        &folding::saturation_scale(context.isp_saturation),
    );
    inputs.set_f32("Sharpen/strength", &[context.isp_sharpen]);
    inputs.set_f32("LdciBlock/strength", &[context.ldci_strength]);
    inputs.set_f32(
        "FcsBlock/gain",
        &[context.ccm[0], context.ccm[4], context.ccm[8]],
    );
    inputs.set_f32("FcsBlock/bias", &[tone.brightness; 3]);

    // The runtime graph computes the LSC gain map in-graph from this 4-byte
    // scalar (vignetting Primitive form); the generated models keep consuming
    // the host-built map below. The <= 0.001 threshold keeps strength 0 a
    // bit-exact identity frame.
    for name in ["vignetting_lsc/strength", "vignetting/strength"] {
        if inputs.has(name) {
            let strength = if context.lsc_strength <= 0.001 {
                0.0
            } else {
                context.lsc_strength
            };
            push_at(&mut isp_params, layout.vignetting_strength_lsc, &[strength]);
            push_at(
                &mut isp_params,
                layout.vignetting_strength_display,
                &[strength],
            );
            inputs.set_f32(name, &[strength]);
        }
    }

    // Pack all per-frame ISP params into one tensor for a single GPU upload.
    inputs.set_f32("isp_params", &isp_params);

    if !runtime_graph {
        for (name, channels, scale) in [
            ("vignetting_lsc/gain_map", 4i64, 2i64),
            ("vignetting/gain_map", 3i64, 2i64),
        ] {
            if !inputs.has(name) {
                continue;
            }
            let gain_height = (context.height() / scale).max(1);
            let gain_width = (context.width() / scale).max(1);
            let gain = if context.lsc_strength <= 0.001 {
                vec![1.0f32; gain_height as usize * gain_width as usize * channels as usize]
            } else {
                VignettingBlock::gain_map_channels(
                    gain_height as u32,
                    gain_width as u32,
                    context.lsc_strength,
                    2.0,
                    channels as u32,
                )
            };
            inputs.set_f32_shaped(name, &gain, &[1, channels, gain_height, gain_width]);
        }
    }
}
impl RuntimeContext {
    fn height(&self) -> i64 {
        self.height as i64
    }

    fn width(&self) -> i64 {
        self.width as i64
    }
}
