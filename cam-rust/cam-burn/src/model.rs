//! Generated Burn rectifier model and typed input/output wrappers.

use std::sync::atomic::{AtomicU64, Ordering};
use std::time::Instant;

use burn::prelude::{Device, Tensor};
use burn::tensor::TensorData;
use cam_types::isp_params::{CcmParams, IspParams, ToneParams, WbParams};
use cam_types::ToneParams as ProcessToneParams;

use crate::error::BurnEngineError;
use crate::features::RectifierFeatures;
use crate::telemetry;

#[path = "generated/fusedispcontroller_light.rs"]
pub mod fusedispcontroller_light;

use fusedispcontroller_light::Model as GeneratedRectifier;

pub const OUTPUT_WB_LEN: usize = 3;
pub const OUTPUT_CCM_LEN: usize = 9;
pub const OUTPUT_TONE_LEN: usize = 7;
pub const OUTPUT_ZOOM_LEN: usize = 1;

#[derive(Debug, Clone)]
pub struct RectifierConfig {
    /// Device the MLP runs on. Keep this on the CPU (`Device::ndarray()`):
    /// the controller's synchronous readback must not queue behind frame
    /// work on the shared wgpu device (A2a in
    /// docs/performance/20261224-realtime-redesign-plan.md).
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
    /// Sub-phase timings of the last `infer()`: input tensor upload, lazy
    /// forward graph build/dispatch, the single batched synchronous readback
    /// (which pays the model execution). `rest_read_ns` stays 0 — the
    /// outputs are read in one round trip.
    upload_ns: AtomicU64,
    enqueue_ns: AtomicU64,
    first_read_ns: AtomicU64,
    rest_read_ns: AtomicU64,
}

impl IspRectifier {
    pub fn new(config: RectifierConfig) -> Self {
        Self {
            model: GeneratedRectifier::from_embedded(&config.device),
            device: config.device,
            upload_ns: AtomicU64::new(0),
            enqueue_ns: AtomicU64::new(0),
            first_read_ns: AtomicU64::new(0),
            rest_read_ns: AtomicU64::new(0),
        }
    }

    /// Timing of the last [`Self::infer`]: `[upload, forward, first_read, rest_read]`.
    pub fn phase_ns(&self) -> [u64; 4] {
        [
            self.upload_ns.load(Ordering::Relaxed),
            self.enqueue_ns.load(Ordering::Relaxed),
            self.first_read_ns.load(Ordering::Relaxed),
            self.rest_read_ns.load(Ordering::Relaxed),
        ]
    }

    pub fn device(&self) -> &Device {
        &self.device
    }

    pub fn infer(&self, features: &RectifierFeatures) -> Result<RectifierOutput, BurnEngineError> {
        let upload_started = Instant::now();
        let histogram = Tensor::<2>::from_data(
            TensorData::new(features.histogram.to_vec(), [1, 256]),
            &self.device,
        );
        let metadata = Tensor::<2>::from_data(
            TensorData::new(features.metadata.to_vec(), [1, 52]),
            &self.device,
        );
        // Design §2.3's rectifier upload site (histogram + metadata f32):
        // counted so `upload_bytes` is not under-reported on rectifier frames.
        telemetry::note_upload(
            (features.histogram.len() + features.metadata.len()) as u64
                * std::mem::size_of::<f32>() as u64,
        );
        self.upload_ns.store(
            upload_started.elapsed().as_nanos() as u64,
            Ordering::Relaxed,
        );
        let enqueue_started = Instant::now();
        let (wb, ccm, tone, zoom) = self.model.forward(histogram, metadata);
        self.enqueue_ns.store(
            enqueue_started.elapsed().as_nanos() as u64,
            Ordering::Relaxed,
        );

        // One synchronous readback instead of four: the first `into_data()`
        // is where the lazy graph actually executes, and every extra
        // readback costs another full round trip for a 20-f32 payload
        // (~4.5 ms when it lands on the wgpu queue).
        let read_started = Instant::now();
        let expected = [
            OUTPUT_WB_LEN,
            OUTPUT_CCM_LEN,
            OUTPUT_TONE_LEN,
            OUTPUT_ZOOM_LEN,
        ];
        let lens = [
            wb.dims().iter().product::<usize>(),
            ccm.dims().iter().product::<usize>(),
            tone.dims().iter().product::<usize>(),
            zoom.dims().iter().product::<usize>(),
        ];
        for (&len, &want) in lens.iter().zip(&expected) {
            if len != want {
                return Err(BurnEngineError::Backend(format!(
                    "expected {want} model outputs, got {len}"
                )));
            }
        }
        let batched = Tensor::cat(
            vec![
                flatten_row(wb),
                flatten_row(ccm),
                flatten_row(tone),
                flatten_row(zoom),
            ],
            1,
        );
        let data = batched.into_data();
        let values = data
            .as_slice::<f32>()
            .map_err(|error| BurnEngineError::Backend(error.to_string()))?;
        let total: usize = expected.iter().sum();
        if values.len() != total {
            return Err(BurnEngineError::Backend(format!(
                "expected {total} model outputs, got {}",
                values.len()
            )));
        }
        let ccm_end = OUTPUT_WB_LEN + OUTPUT_CCM_LEN;
        let tone_end = ccm_end + OUTPUT_TONE_LEN;
        let read_ns = read_started.elapsed().as_nanos() as u64;
        self.first_read_ns.store(read_ns, Ordering::Relaxed);
        self.rest_read_ns.store(0, Ordering::Relaxed);
        // The rectifier read wall, bridged from `first_read_ns` (the design's
        // "already timed" readback): 20 f32 = 80 B payload. Runs on the
        // rectifier worker thread (inline on the first frame).
        telemetry::note_rect(read_ns, (total * 4) as u64);

        RectifierOutput::from_raw(
            &values[..OUTPUT_WB_LEN],
            &values[OUTPUT_WB_LEN..ccm_end],
            &values[ccm_end..tone_end],
            &values[tone_end..],
        )
    }
}

/// Reshape a tensor to a `[1, n]` row so the four rectifier outputs can be
/// concatenated and read back in a single synchronous transfer.
fn flatten_row<const D: usize>(tensor: Tensor<D>) -> Tensor<2> {
    let n = tensor.dims().iter().product::<usize>();
    tensor.reshape([1, n])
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
        // The seven values are the ToneLut curve control points, applied
        // exactly by ToneLutBlock. Reinterpreting the first three as
        // contrast/brightness/gamma applies the curve twice, and the
        // brightness one is fatal: the sigmoid maps to [-0.5, 0.5] while the
        // rule-based controller bounds brightness to +-0.03, so a low value
        // clips most of the frame to black. The MNN/CPU neural path keeps the
        // parametric tone neutral for the same reason (`neural.rs`).
        tone.contrast = 1.0;
        tone.brightness = 0.0;
        tone.gamma = 1.0;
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
    fn tone_outputs_stay_on_the_curve_not_in_the_parametric_stage() {
        // tone[1] near 0.1 used to become brightness -0.39 and crush the
        // frame; the curve is the only tone mapping the neural path owns.
        let out = RectifierOutput::from_raw(
            &[0.0; 3],
            &[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            &[0.3, 0.1, 0.9, 0.5, 0.5, 0.5, 0.5],
            &[0.0],
        )
        .unwrap();
        let tone = out.to_isp_tone_params(&ToneParams::default());
        assert_eq!(tone.contrast, 1.0);
        assert_eq!(tone.brightness, 0.0);
        assert_eq!(tone.gamma, 1.0);
        assert_eq!(tone.curve_lut, out.tone.to_vec());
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

    fn test_features() -> RectifierFeatures {
        RectifierFeatures {
            histogram: std::array::from_fn(|bin| bin as f32 / 255.0),
            metadata: std::array::from_fn(|index| (index as f32 - 26.0) * 0.01),
        }
    }

    #[test]
    fn controller_runs_on_the_cpu_device() {
        // A2a: the MLP must not share the frame pipeline's wgpu device,
        // where its synchronous readback would queue behind frame work.
        let config = RectifierConfig::default();
        #[allow(deprecated)]
        let cpu = Device::ndarray();
        assert_eq!(config.device, cpu);
        // The CPU device is a plain marker with no process-wide service to
        // register, so a second model on it cannot hit "Service already
        // initialized" (the wgpu device registers once, in engine.rs).
        let first = IspRectifier::new(RectifierConfig::default());
        let second = IspRectifier::new(RectifierConfig::default());
        assert_eq!(first.device(), second.device());
    }

    #[test]
    fn same_features_give_the_same_params() {
        // The controller contract is unchanged by the device move: identical
        // stats produce identical 20 params, with no state carried between
        // calls or model instances.
        let features = test_features();
        let first = IspRectifier::new(RectifierConfig::default());
        let second = IspRectifier::new(RectifierConfig::default());
        let once = first.infer(&features).expect("first inference");
        let again = first.infer(&features).expect("repeat inference");
        let other = second.infer(&features).expect("second instance");
        assert_eq!(once, again);
        assert_eq!(once, other);

        let base = IspParams::default();
        let a = once.to_isp_params(&base);
        let b = other.to_isp_params(&base);
        assert_eq!([a.wb.r, a.wb.g, a.wb.b], [b.wb.r, b.wb.g, b.wb.b]);
        assert_eq!(a.ccm.matrix, b.ccm.matrix);
        assert_eq!(a.tone.curve_lut, b.tone.curve_lut);
        assert_eq!(a.zoom, b.zoom);
    }
}
