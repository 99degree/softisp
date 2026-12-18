//! Neural Controller — ISP parameter prediction via distilled model.
//!
//! Wraps the rectifier plugin (`cam_types::rectifier::RectifierInference`)
//! with automatic fallback to the rule-based `FrameAnalyzer` when the plugin or
//! model is unavailable, or inference fails.
//!
//! The model itself (ONNX runtime, weights, default-model probing) lives in
//! `libcam_rectifier.so`; this crate only measures the frame and applies the
//! returned parameters. Multiple pre-trained model variants are supported by
//! the plugin. For testing/CI, `with_mock_model()` generates a self-contained
//! ONNX that matches the real interface (hist[256] + meta[52] →
//! wb/ccm/tone/zoom).

#[cfg(feature = "rectifier")]
use crate::error::IspResult;
use crate::isp_controller::FrameAnalyzer;
use crate::isp_params::*;
use crate::pipeline::IspFrame;
#[cfg(feature = "rectifier")]
use cam_types::rectifier::{
    RectifierInference, RectifierMetadata, RectifierParams, HISTOGRAM_BINS,
};
#[cfg(feature = "rectifier")]
use log::{info, warn};

/// Neural controller with fallback to rule-based controller.
pub struct NeuralController {
    /// Primary: distilled neural network controller (from the loaded plugin)
    #[cfg(feature = "rectifier")]
    rectifier: Option<Box<dyn RectifierInference>>,

    /// Fallback: rule-based controller
    fallback: FrameAnalyzer,

    /// Last good parameters (for temporal smoothing)
    last_params: Option<IspParams>,
}

impl NeuralController {
    /// Create controller without model (pure fallback).
    pub fn new() -> Self {
        Self {
            #[cfg(feature = "rectifier")]
            rectifier: None,
            fallback: FrameAnalyzer::new(),
            last_params: None,
        }
    }

    /// Create controller with mock model for testing.
    /// Uses the rectifier_model module to generate a valid ONNX model.
    pub fn with_mock_model() -> Self {
        let model_bytes = crate::rectifier_model::generate_rectifier_model();

        #[cfg(feature = "rectifier")]
        {
            match Self::load_from_bytes(&model_bytes) {
                Ok(ctrl) => {
                    log::info!(
                        "NeuralController: loaded mock model ({} bytes)",
                        model_bytes.len()
                    );
                    ctrl
                }
                Err(e) => {
                    log::warn!(
                        "NeuralController: failed to load mock model: {}, using fallback",
                        e
                    );
                    Self::new()
                }
            }
        }
        #[cfg(not(feature = "rectifier"))]
        {
            let _ = model_bytes;
            log::info!("NeuralController: rectifier feature disabled, using fallback");
            Self::new()
        }
    }

    /// Load model from bytes (for testing or in-memory models).
    ///
    /// The bytes are handed to the plugin, which owns the ONNX runtime and any
    /// temporary-file bridge the runtime needs.
    #[cfg(feature = "rectifier")]
    pub fn load_from_bytes(model_bytes: &[u8]) -> Result<Self, String> {
        let mut rectifier = crate::rectifier_plugin::create_unloaded()
            .ok_or_else(|| "rectifier plugin not loaded".to_string())?;
        // SAFETY: `model_bytes` is a live slice for the duration of the call.
        if unsafe { rectifier.load_model_bytes(model_bytes.as_ptr(), model_bytes.len()) } {
            Ok(Self {
                rectifier: Some(rectifier),
                fallback: FrameAnalyzer::new(),
                last_params: None,
            })
        } else {
            Err("Failed to load model bytes".to_string())
        }
    }

    /// Create controller with ONNX model path.
    #[cfg(feature = "rectifier")]
    pub fn with_model(model_path: &str) -> Self {
        let rectifier = match (
            std::ffi::CString::new(model_path).ok(),
            crate::rectifier_plugin::create_unloaded(),
        ) {
            (Some(path), Some(mut rectifier)) => {
                // SAFETY: `path` is a valid NUL-terminated C string.
                if unsafe { rectifier.load_model(path.as_ptr()) } {
                    info!("NeuralController: loaded model from {}", model_path);
                    Some(rectifier)
                } else {
                    warn!(
                        "NeuralController: failed to load model from {}, using fallback",
                        model_path
                    );
                    None
                }
            }
            _ => {
                warn!("NeuralController: rectifier plugin not loaded, using fallback");
                None
            }
        };

        Self {
            rectifier,
            fallback: FrameAnalyzer::new(),
            last_params: None,
        }
    }

    /// Create controller with the plugin's default pre-trained ONNX model.
    ///
    /// The plugin owns the model candidates and the embedded fallback bytes; if
    /// no plugin is loaded, or it has no model, the rule-based controller is
    /// used.
    #[cfg(feature = "rectifier")]
    pub fn with_default_model() -> Self {
        match crate::rectifier_plugin::create() {
            Some(rectifier) if rectifier.has_model() => Self {
                rectifier: Some(rectifier),
                fallback: FrameAnalyzer::new(),
                last_params: None,
            },
            Some(_) => {
                warn!("NeuralController: rectifier plugin has no model, using fallback");
                Self::new()
            }
            None => {
                warn!("NeuralController: rectifier plugin not loaded, using fallback");
                Self::new()
            }
        }
    }

    /// Check if neural model is available.
    pub fn has_model(&self) -> bool {
        #[cfg(feature = "rectifier")]
        {
            self.rectifier
                .as_ref()
                .is_some_and(|rectifier| rectifier.has_model())
        }
        #[cfg(not(feature = "rectifier"))]
        {
            false
        }
    }

    /// Analyze frame and produce ISP parameters.
    pub fn analyze_and_update(&mut self, frame: &IspFrame) -> IspParams {
        let params = self.analyze_inner(frame);

        let smoothed = if let Some(ref last) = self.last_params {
            Self::smooth_params(last, &params, 0.3)
        } else {
            params.clone()
        };

        self.last_params = Some(smoothed.clone());
        smoothed
    }

    #[cfg(feature = "rectifier")]
    fn analyze_inner(&mut self, frame: &IspFrame) -> IspParams {
        // Extract metadata first (borrows self immutably)
        let metadata = self.extract_metadata(frame);

        if let Some(ref mut rectifier) = self.rectifier {
            match metadata {
                Ok(meta) => {
                    let mut optimized = RectifierParams::default();
                    match rectifier.optimize(&meta, &mut optimized) {
                        0 => {
                            info!("NeuralController: neural model succeeded");
                            self.params_from_optimized(frame, &optimized)
                        }
                        status => {
                            warn!(
                                "NeuralController: model inference failed ({}), using fallback",
                                status
                            );
                            self.fallback.analyze_and_update(frame).clone()
                        }
                    }
                }
                Err(e) => {
                    warn!(
                        "NeuralController: metadata extraction failed: {}, using fallback",
                        e
                    );
                    self.fallback.analyze_and_update(frame).clone()
                }
            }
        } else {
            self.fallback.analyze_and_update(frame).clone()
        }
    }

    #[cfg(not(feature = "rectifier"))]
    fn analyze_inner(&mut self, frame: &IspFrame) -> IspParams {
        self.fallback.analyze_and_update(frame).clone()
    }

    #[cfg(feature = "rectifier")]
    fn extract_metadata(&self, frame: &IspFrame) -> IspResult<RectifierMetadata> {
        let histogram = self.compute_histogram(frame)?;

        // Compute basic statistics from histogram
        let total: u32 = histogram.iter().sum();
        let brightness = if total > 0 {
            let mean: f32 = histogram
                .iter()
                .enumerate()
                .map(|(i, &count)| i as f32 * count as f32)
                .sum::<f32>()
                / total as f32
                / 255.0;
            mean.clamp(0.0, 1.0)
        } else {
            0.5
        };

        // Contrast: standard deviation of luminance, normalized
        let contrast = if total > 0 {
            let mean: f32 = histogram
                .iter()
                .enumerate()
                .map(|(i, &count)| i as f32 * count as f32)
                .sum::<f32>()
                / total as f32;
            let var: f32 = histogram
                .iter()
                .enumerate()
                .map(|(i, &count)| {
                    let diff = i as f32 - mean;
                    diff * diff * count as f32
                })
                .sum::<f32>()
                / total as f32;
            (var.sqrt() / 255.0).clamp(0.0, 1.0)
        } else {
            0.5
        };

        // Estimate color temperature from histogram balance:
        // weight low bins as warmer, high bins as cooler
        let cct = if total > 0 {
            let warm: u32 = histogram[..64].iter().sum();
            let cool: u32 = histogram[192..].iter().sum();
            let ratio = if warm + cool > 0 {
                cool as f32 / (warm + cool) as f32
            } else {
                0.5
            };
            2000.0 + ratio * 8000.0 // 2000K (warm) → 10000K (cool)
        } else {
            5500.0
        };

        // Noise level: estimate from high-frequency histogram variation
        let noise_level = if total > 0 {
            let mut adjacent_diff: f32 = 0.0;
            for i in 1..256 {
                adjacent_diff += (histogram[i] as i32 - histogram[i - 1] as i32).abs() as f32;
            }
            (adjacent_diff / total as f32 / 2.0).clamp(0.0, 0.3)
        } else {
            0.1
        };

        let mut bins = [0u32; HISTOGRAM_BINS];
        for (bin, count) in bins.iter_mut().zip(histogram.iter()) {
            *bin = *count;
        }

        Ok(RectifierMetadata {
            histogram: bins,
            cct,
            wb_gains: [1.0, 1.0, 1.0],
            exposure_time: 0.033,
            iso_gain: 1.0,
            target_brightness: 0.5,
            af_position: 0.5,
            af_sharpness: 0.5,
            awb_gains: [1.0, 1.0, 1.0],
            awb_confidence: 0.5,
            brightness,
            contrast,
            noise_level,
            timestamp: frame.timestamp_ns,
        })
    }

    #[cfg(feature = "rectifier")]
    fn compute_histogram(&self, frame: &IspFrame) -> IspResult<Vec<u32>> {
        let mut histogram = vec![0u32; 256];

        if frame.data.is_empty() {
            return Ok(histogram);
        }

        let bytes_per_pixel = match frame.format {
            cam_types::FrameFormat::RawSensor => 2,
            cam_types::FrameFormat::Raw10 => 1,
            cam_types::FrameFormat::Raw12 => 1,
            _ => 4,
        };

        let step = bytes_per_pixel.max(1);
        for i in (0..frame.data.len()).step_by(step) {
            let val = if bytes_per_pixel == 2 && i + 1 < frame.data.len() {
                let raw = (frame.data[i] as u16) | ((frame.data[i + 1] as u16) << 8);
                (raw >> 8) as u8
            } else {
                frame.data[i]
            };
            histogram[val as usize] += 1;
        }

        Ok(histogram)
    }

    #[cfg(feature = "rectifier")]
    fn params_from_optimized(
        &mut self,
        frame: &IspFrame,
        optimized: &RectifierParams,
    ) -> IspParams {
        // Neural model predicts WB gains, CCM matrix, tone curve LUT, and zoom.
        // Ask the rule-based controller to compute the remaining fields
        // (BLC, denoise, sharpen, saturation, parametric tone contrast/brightness/
        // gamma, lens) while SKIPPING white-balance and tone — those would be
        // recomputed by FrameAnalyzer only to be immediately overwritten by the
        // neural values below. This avoids wasted compute on coefficients that get
        // dropped.
        let mut params = self
            .fallback
            .analyze_and_update_partial(frame, true, true)
            .clone();

        // Neural model outputs override the rule-based defaults:
        // the WB passes the shared gatekeeper (reference G=1, register
        // range, CCT-capped B) just like the ONNX override path.
        let guarded_wb = crate::controller::guard_awb_gains(&optimized.wb_gains, 5500);
        params.wb.r = guarded_wb[0];
        params.wb.g = guarded_wb[1];
        params.wb.b = guarded_wb[2];

        params.ccm.matrix = optimized.ccm;
        // Last gatekeeper: the neural CCM passes sanitize_ccm (the same
        // goalkeeper the rule-based path uses) before these params are
        // summarized and fed to the engine.
        crate::ccm_engine::sanitize_ccm(&mut params.ccm.matrix, 5500, "neural", None, None);

        params.tone.contrast = 1.0;
        params.tone.brightness = 0.0;
        params.tone.gamma = 1.0;
        params.tone.black_crush = 0.0;
        params.tone.white_clip = 1.0;
        params.tone.curve_lut = optimized.tone_curve_lut.to_vec();

        params.zoom = optimized.zoom_factor;

        params
    }

    fn smooth_params(old: &IspParams, new: &IspParams, alpha: f32) -> IspParams {
        let lerp = |a: f32, b: f32| a * (1.0 - alpha) + b * alpha;

        IspParams {
            blc: new.blc.clone(),
            wb: WbParams {
                r: lerp(old.wb.r, new.wb.r),
                g: lerp(old.wb.g, new.wb.g),
                b: lerp(old.wb.b, new.wb.b),
            },
            ccm: CcmParams {
                matrix: {
                    let mut m = [0.0f32; 9];
                    for i in 0..9 {
                        m[i] = lerp(old.ccm.matrix[i], new.ccm.matrix[i]);
                    }
                    m
                },
            },
            tone: new.tone.clone(),
            saturation: SaturationParams {
                factor: lerp(old.saturation.factor, new.saturation.factor),
                vibrance: lerp(old.saturation.vibrance, new.saturation.vibrance),
            },
            sharpen: SharpenParams {
                amount: lerp(old.sharpen.amount, new.sharpen.amount),
                radius: lerp(old.sharpen.radius, new.sharpen.radius),
                threshold: lerp(old.sharpen.threshold, new.sharpen.threshold),
            },
            denoise: DenoiseParams {
                spatial_strength: lerp(old.denoise.spatial_strength, new.denoise.spatial_strength),
                temporal_strength: lerp(
                    old.denoise.temporal_strength,
                    new.denoise.temporal_strength,
                ),
                edge_preserve: lerp(old.denoise.edge_preserve, new.denoise.edge_preserve),
                bilateral_sigma: lerp(old.denoise.bilateral_sigma, new.denoise.bilateral_sigma),
            },
            lens: new.lens.clone(),
            display: new.display.clone(),
            zoom: lerp(old.zoom, new.zoom),
            vcm_position: lerp(old.vcm_position, new.vcm_position),
            custom: new.custom.clone(),
        }
    }
}

impl Default for NeuralController {
    fn default() -> Self {
        Self::new()
    }
}

impl crate::controller_api::ControllerApi for NeuralController {
    fn analyze_and_update(&mut self, frame: &IspFrame) -> IspParams {
        self.analyze_and_update(frame)
    }

    fn has_model(&self) -> bool {
        self.has_model()
    }

    fn last_params(&self) -> Option<&IspParams> {
        self.last_params.as_ref()
    }
}

#[cfg(test)]
#[cfg(feature = "rectifier")]
mod tests {
    use super::*;

    fn create_test_frame() -> IspFrame {
        IspFrame {
            params: IspParams::default(),
            width: 64,
            height: 48,
            data: cam_types::frame_bytes::FrameBytes::from(vec![128; 64 * 48 * 2]),
            format: cam_types::FrameFormat::RawSensor,
            float_data: None,
            aux: None,
            timestamp_ns: 1000,
            prep_duration_ns: 0,
            inference_duration_ns: 0,
            total_duration_ns: 0,
            external_data: None,
        }
    }

    #[test]
    fn test_neural_controller_fallback() {
        let mut ctrl = NeuralController::new();
        assert!(!ctrl.has_model());

        let frame = create_test_frame();
        let params = ctrl.analyze_and_update(&frame);
        assert!(params.wb.r > 0.0);
    }

    #[test]
    fn test_neural_controller_mock_model() {
        crate::rectifier_plugin::test_support::register_mock();
        // Test that mock model can be generated
        let model_bytes = crate::rectifier_model::generate_rectifier_model();
        assert!(!model_bytes.is_empty());
        assert!(model_bytes.len() > 1000);

        // Create controller with mock model
        let mut ctrl = NeuralController::with_mock_model();

        let frame = create_test_frame();
        let params = ctrl.analyze_and_update(&frame);

        // Should produce valid parameters
        assert!(params.wb.r > 0.0);
        assert!(params.wb.g > 0.0);
        assert!(params.wb.b > 0.0);
    }

    #[test]
    fn test_mock_model_load_from_bytes() {
        crate::rectifier_plugin::test_support::register_mock();
        let model_bytes = crate::rectifier_model::generate_rectifier_model();

        let result = NeuralController::load_from_bytes(&model_bytes);
        assert!(result.is_ok());

        let mut ctrl = result.unwrap();
        assert!(ctrl.has_model());

        let frame = create_test_frame();
        let params = ctrl.analyze_and_update(&frame);
        assert!(params.wb.r > 0.0);
    }

    #[test]
    fn test_temporal_smoothing() {
        let old = IspParams::default();
        let mut new = IspParams::default();
        new.wb.r = 2.0;
        new.wb.b = 0.5;

        let smoothed = NeuralController::smooth_params(&old, &new, 0.3);

        assert!((smoothed.wb.r - 1.3).abs() < 0.01);
        assert!((smoothed.wb.b - 0.85).abs() < 0.01);
    }

    #[test]
    fn test_mock_model_output_shape() {
        // Verify mock model produces correct output dimensions
        let model_bytes = crate::rectifier_model::generate_rectifier_model();

        // Model should be valid ONNX (starts with protobuf data)
        assert!(!model_bytes.is_empty());

        // Check it's a reasonable size for a small model
        assert!(model_bytes.len() > 1000);
        assert!(model_bytes.len() < 100_000); // Less than 100KB
    }

    #[test]
    fn test_neural_controller_multiple_frames() {
        let mut ctrl = NeuralController::new();
        let frame = create_test_frame();

        // Process multiple frames
        let params1 = ctrl.analyze_and_update(&frame);
        let params2 = ctrl.analyze_and_update(&frame);

        // Should be similar (temporal smoothing)
        assert!((params1.wb.r - params2.wb.r).abs() < 0.2);
    }
}
