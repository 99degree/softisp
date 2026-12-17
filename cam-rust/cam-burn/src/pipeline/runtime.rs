//! Per-frame runtime inputs: the resolved parameters uploaded to the
//! graph and the context they are derived from. Split out of
//! `pipeline/mod.rs`.

use super::*;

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
    pub data: Vec<u8>,
    pub float_data: Option<Vec<f32>>,
    pub external: Option<ExternalBuffer>,
}

/// Statistics parsed from the batched readback produced by one frame.
///
/// They are resolved at the start of the *next* frame so the GPU sync stays
/// off the display critical path. `zone_dims` is the grid behind `zone_stats`.
#[derive(Debug, Clone, Default)]
pub(crate) struct PipelineStats {
    pub calibration: Option<[f32; 24]>,
    pub channel_means: Option<[f32; 3]>,
    pub tone_stats: Option<[f32; 6]>,
    pub histogram: Option<[f32; 16]>,
    pub zone_stats: Option<Vec<f32>>,
    pub zone_dims: Option<(usize, usize)>,
}
pub(super) struct OutputTensors {
    pub(super) calibration: Tensor<2>,
    pub(super) zone: Tensor<4>,
    pub(super) channel: Tensor<2>,
    pub(super) tone: Option<Tensor<1>>,
    pub(super) histogram: Option<Tensor<1>>,
}
pub(super) fn apply_runtime_inputs(
    inputs: &mut Inputs,
    context: &RuntimeContext,
    runtime_graph: bool,
) {
    let pattern = context.bayer_pattern.clamp(0, 3) as usize;
    let demo: &[f32; 12] = match pattern {
        1 => &DEMO_GRBG,
        2 => &DEMO_GBRG,
        3 => &DEMO_BGGR,
        _ => &DEMO_RGGB,
    };
    let wb_folded = !inputs.has("BAYERWBBLOCK/BAYER_GAINS");
    let fused_ccm = inputs.has("DEMOSAICCCMBLOCK/W");
    let primitive_demosaic = inputs.has("DemosaicBlock/w");
    let tone_stage = inputs.has("ToneBlock/contrast");
    let tone = &context.isp_tone;

    if inputs.has("RgbDownscaleBlock/sizes") {
        // LITE declares its RGB working size with an explicit Resize. The
        // output size is a runtime tensor, so bind it to the actual frame
        // (half the sensor, the post-demosaic working size) instead of the
        // 64x64 canonical default baked at build time.
        let out_h = (context.height() / 2).max(1);
        let out_w = (context.width() / 2).max(1);
        inputs.set_i32("RgbDownscaleBlock/sizes", &[1, 3, out_h, out_w]);
    }

    for name in BAYER_WB_GAINS_ALIASES {
        inputs.set_f32(name, &context.bayer);
    }
    if fused_ccm {
        let mut fused = [0.0f32; 12];
        for i in 0..3 {
            for j in 0..4 {
                let mut value = 0.0f32;
                for k in 0..3 {
                    value += context.ccm[i * 3 + k] * demo[k * 4 + j];
                }
                if wb_folded {
                    value *= context.bayer[j];
                }
                fused[i * 4 + j] = if tone_stage {
                    value
                } else {
                    value * tone.contrast
                };
            }
        }
        for name in DEMOSAIC_CCM_W_ALIASES {
            inputs.set_f32(name, &fused);
        }
        let bias = if tone_stage {
            [0.0f32; 3]
        } else {
            [tone.brightness; 3]
        };
        for name in DEMOSAIC_CCM_B_ALIASES {
            inputs.set_f32(name, &bias);
        }
    }

    let mut demo_wb = *demo;
    if wb_folded && !fused_ccm {
        for k in 0..3 {
            for j in 0..4 {
                demo_wb[k * 4 + j] *= context.bayer[j];
            }
        }
    }
    inputs.set_f32("DemosaicBlock/w", &demo_wb);
    inputs.set_f32("DemosaicBlock/b", &[0.0f32; 3]);

    let mut ccm_matrix = context.ccm;
    if wb_folded && !fused_ccm && !primitive_demosaic {
        for i in 0..3 {
            for k in 0..3 {
                let mut weighted = 0.0f32;
                let mut total = 0.0f32;
                for j in 0..4 {
                    let weight = demo[k * 4 + j];
                    weighted += weight * context.bayer[j];
                    total += weight;
                }
                if total > 0.0 {
                    ccm_matrix[i * 3 + k] *= weighted / total;
                }
            }
        }
    }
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

    for namespace in [
        "isp_unpack_blc",
        "isp_unpack16_blc",
        "isp_unpack32_blc",
        "BlcBlock",
        "BlcBlock_dpc",
    ] {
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
        let scale = if context.sensor_max > 0.0 {
            1.0 / context.sensor_max
        } else {
            0.0
        };
        let normalized = blc.map(|value| value * scale);
        for name in BLC_VALS_ALIASES {
            inputs.set_f32(name, &normalized);
        }
    }

    let inv_gamma = if tone.gamma > 0.0 {
        1.0 / tone.gamma
    } else {
        1.0
    };
    for name in TONE_INV_GAMMA_ALIASES {
        inputs.set_f32(name, &[inv_gamma]);
    }
    for name in TONE_CONTRAST_ALIASES {
        inputs.set_f32(name, &[tone.contrast]);
    }
    for name in TONE_BRIGHTNESS_ALIASES {
        inputs.set_f32(name, &[tone.brightness]);
    }
    for name in TONE_EXPOSURE_ALIASES {
        inputs.set_f32(name, &[context.exposure.max(0.05)]);
    }
    for name in CLIP_ZERO_ALIASES {
        inputs.set_f32(name, &[0.0]);
    }
    for name in CLIP_ONE_ALIASES {
        inputs.set_f32(name, &[1.0]);
    }
    for namespace in [
        "BayerWbBlock",
        "CcmBlock_ccm",
        "SaturationBlock",
        "BlcBlock_dpc",
    ] {
        inputs.set_f32(&format!("{namespace}/zero"), &[0.0]);
        inputs.set_f32(&format!("{namespace}/one"), &[1.0]);
    }

    let sat = context.isp_saturation.clamp(0.0, 2.0);
    inputs.set_f32("saturation/scale", &[sat; 3]);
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
            inputs.set_f32(name, &[strength]);
        }
    }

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
