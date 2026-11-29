//! Generated Burn rectifier model and typed input/output wrappers.

use burn::prelude::{Device, Tensor};
use burn::tensor::TensorData;
use cam_isp::isp_params::{CcmParams, IspParams, ToneParams, WbParams};
use cam_types::ToneParams as ProcessToneParams;

use crate::error::BurnEngineError;
use crate::features::RectifierFeatures;

#[path = "generated/fusedispcontroller_light.rs"]
pub mod fusedispcontroller_light;

use fusedispcontroller_light::Model as GeneratedRectifier;

pub const OUTPUT_WB_LEN: usize = 3;
pub const OUTPUT_CCM_LEN: usize = 9;
pub const OUTPUT_TONE_LEN: usize = 7;
pub const OUTPUT_ZOOM_LEN: usize = 1;

#[derive(Debug, Clone)]
pub struct RectifierConfig {
    pub device: Device,
}

impl Default for RectifierConfig {
    fn default() -> Self {
        // The portable NdArray backend is the only CPU backend available on the
        // Android host; Burn marks it deprecated in favour of Flex/CubeCL.
        #[allow(deprecated)]
        let device = Device::ndarray();
        Self { device }
    }
}

#[derive(Debug)]
pub struct IspRectifier {
    model: GeneratedRectifier,
    device: Device,
}

impl IspRectifier {
    pub fn new(config: RectifierConfig) -> Self {
        Self {
            model: GeneratedRectifier::from_embedded(&config.device),
            device: config.device,
        }
    }

    pub fn device(&self) -> &Device {
        &self.device
    }

    pub fn infer(&self, features: &RectifierFeatures) -> Result<RectifierOutput, BurnEngineError> {
        let histogram = Tensor::<2>::from_data(
            TensorData::new(features.histogram.to_vec(), [1, 256]),
            &self.device,
        );
        let metadata = Tensor::<2>::from_data(
            TensorData::new(features.metadata.to_vec(), [1, 52]),
            &self.device,
        );
        let (wb, ccm, tone, zoom) = self.model.forward(histogram, metadata);

        RectifierOutput::from_raw(
            &read_output(wb, OUTPUT_WB_LEN)?,
            &read_output(ccm, OUTPUT_CCM_LEN)?,
            &read_output(tone, OUTPUT_TONE_LEN)?,
            &read_output(zoom, OUTPUT_ZOOM_LEN)?,
        )
    }
}

fn read_output<const D: usize>(
    tensor: Tensor<D>,
    expected: usize,
) -> Result<Vec<f32>, BurnEngineError> {
    let data = tensor.into_data();
    let values = data
        .as_slice::<f32>()
        .map_err(|error| BurnEngineError::Backend(error.to_string()))?;
    if values.len() != expected {
        return Err(BurnEngineError::Backend(format!(
            "expected {expected} model outputs, got {}",
            values.len()
        )));
    }
    Ok(values.to_vec())
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RectifierOutput {
    pub wb: [f32; OUTPUT_WB_LEN],
    pub ccm: [f32; OUTPUT_CCM_LEN],
    pub tone: [f32; OUTPUT_TONE_LEN],
    pub zoom: f32,
}

impl RectifierOutput {
    pub fn from_raw(
        wb: &[f32],
        ccm: &[f32],
        tone: &[f32],
        zoom: &[f32],
    ) -> Result<Self, BurnEngineError> {
        if wb.len() != OUTPUT_WB_LEN
            || ccm.len() != OUTPUT_CCM_LEN
            || tone.len() != OUTPUT_TONE_LEN
            || zoom.len() != OUTPUT_ZOOM_LEN
        {
            return Err(BurnEngineError::Backend("unexpected output shape".into()));
        }

        let mut out = Self {
            wb: [1.0; OUTPUT_WB_LEN],
            ccm: [0.0; OUTPUT_CCM_LEN],
            tone: [0.5; OUTPUT_TONE_LEN],
            zoom: 1.0,
        };
        for (dst, src) in out.wb.iter_mut().zip(wb) {
            *dst = activate_wb(*src);
        }
        for (dst, src) in out.ccm.iter_mut().zip(ccm) {
            *dst = src.clamp(-3.0, 3.0);
        }
        for (dst, src) in out.tone.iter_mut().zip(tone) {
            *dst = sigmoid(*src);
        }
        out.zoom = activate_zoom(zoom[0]);
        Ok(out)
    }

    pub fn to_isp_params(&self, base: &IspParams) -> IspParams {
        let mut params = base.clone();
        params.wb = WbParams::new(self.wb[0], self.wb[1], self.wb[2]);
        params.ccm = CcmParams::new(self.ccm);
        params.tone.curve_lut = self.tone.to_vec();
        params.zoom = self.zoom;
        params
    }

    pub fn to_isp_tone_params(&self, base: &ToneParams) -> ToneParams {
        let mut tone = base.clone();
        tone.contrast = 0.5 + self.tone[0];
        tone.brightness = self.tone[1] - 0.5;
        tone.gamma = 0.5 + self.tone[2];
        tone.curve_lut = self.tone.to_vec();
        tone
    }

    /// Map the seven tone outputs into the CPU engine's public tone controls.
    pub fn to_process_tone_params(&self, base: &ProcessToneParams) -> ProcessToneParams {
        ProcessToneParams {
            contrast: self.tone[0] * 2.0,
            brightness: self.tone[1] * 2.0 - 1.0,
            gamma: self.tone[2] + 1.0,
            shadow_lift: self.tone[3],
            highlight_roll: self.tone[4],
            sharpness: base.sharpness,
            saturation: self.tone[5] * 2.0,
        }
    }
}

fn activate_wb(value: f32) -> f32 {
    if !value.is_finite() {
        return 1.0;
    }
    value.clamp(-3.0, 3.0).exp().clamp(0.2, 5.0)
}

fn activate_zoom(value: f32) -> f32 {
    if !value.is_finite() {
        return 1.0;
    }
    (value.max(0.0) + 1.0).clamp(1.0, 4.0)
}

fn sigmoid(value: f32) -> f32 {
    if !value.is_finite() {
        return 0.5;
    }
    if value >= 0.0 {
        1.0 / (1.0 + (-value).exp())
    } else {
        let exp = value.exp();
        exp / (1.0 + exp)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn output_activations_stay_in_safe_ranges() {
        let out = RectifierOutput::from_raw(
            &[100.0, -100.0, 0.0],
            &[100.0; 9],
            &[100.0, -100.0, 0.0, 0.0, 0.0, 0.0, 0.0],
            &[100.0],
        )
        .unwrap();
        assert!(out.wb.iter().all(|value| (0.2..=5.0).contains(value)));
        assert!(out.ccm.iter().all(|value| (-3.0..=3.0).contains(value)));
        assert!(out.tone.iter().all(|value| (0.0..=1.0).contains(value)));
        assert_eq!(out.zoom, 4.0);
    }

    #[test]
    fn generated_model_loads_embedded_weights() {
        let model = IspRectifier::new(RectifierConfig::default());
        let features = RectifierFeatures {
            histogram: [10.0; 256],
            metadata: [0.0; 52],
        };
        let output = model.infer(&features).unwrap();
        assert!(output.wb.iter().all(|value| value.is_finite()));
        assert!(output.zoom.is_finite());
    }
}
