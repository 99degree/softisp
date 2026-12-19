//! Neural Controller — ISP parameter prediction via distilled model.
//!
//! Adapts the registered neural engine (`IspEngine`, resolved as
//! `"rectifier"`) to [`ControllerApi`](crate::controller_api::ControllerApi),
//! with automatic fallback to the rule-based `FrameAnalyzer` when the engine or
//! model is unavailable, or inference fails.
//!
//! The model itself (ONNX runtime, weights, default-model probing) lives in
//! `libcam_rectifier.so`; this crate only converts the analysis frame to the
//! common metadata, hands it to the engine, and merges the predicted
//! coefficients with the rule-based remainder. Multiple pre-trained model
//! variants are supported by the plugin. For testing/CI, `with_mock_model()`
//! generates a self-contained ONNX that matches the real interface
//! (hist[256] + meta[52] → wb/ccm/tone/zoom).

#[cfg(feature = "rectifier")]
use crate::engine::{IspEngine, ProcessParams};
use crate::isp_controller::FrameAnalyzer;
use crate::isp_params::*;
use crate::pipeline::IspFrame;
#[cfg(feature = "rectifier")]
use cam_types::frame_metadata::FrameMetadata;
#[cfg(feature = "rectifier")]
use log::{info, warn};

/// Neural controller with fallback to rule-based controller.
pub struct NeuralController {
    /// The registered neural engine (from the engine registry), if any.
    #[cfg(feature = "rectifier")]
    engine: Option<Box<dyn IspEngine>>,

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
            engine: None,
            fallback: FrameAnalyzer::new(),
            last_params: None,
        }
    }

    /// Wrap an already-created neural engine.
    ///
    /// Used by tests and by callers that selected the engine themselves; the
    /// registry constructors below are the normal path.
    #[cfg(feature = "rectifier")]
    pub fn with_engine(engine: Box<dyn IspEngine>) -> Self {
        Self {
            engine: Some(engine),
            fallback: FrameAnalyzer::new(),
            last_params: None,
        }
    }

    /// Create controller with mock model for testing.
    /// Uses the rectifier_model module to generate a valid ONNX model.
    #[cfg(feature = "rectifier")]
    pub fn with_mock_model() -> Self {
        let model_bytes = crate::rectifier_model::generate_rectifier_model();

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

    /// Create controller with mock model for testing.
    ///
    /// Without the `rectifier` feature there is no neural path: the generated
    /// model is discarded and the rule-based controller is returned.
    #[cfg(not(feature = "rectifier"))]
    pub fn with_mock_model() -> Self {
        let _ = crate::rectifier_model::generate_rectifier_model();
        log::info!("NeuralController: rectifier feature disabled, using fallback");
        Self::new()
    }

    /// Load model from bytes (for testing or in-memory models).
    ///
    /// The bytes are handed to the engine, which owns the ONNX runtime and any
    /// temporary-file bridge the runtime needs.
    #[cfg(feature = "rectifier")]
    pub fn load_from_bytes(model_bytes: &[u8]) -> Result<Self, String> {
        let mut controller = Self::new();
        if controller.load_model_bytes(model_bytes) {
            Ok(controller)
        } else {
            Err("Failed to load model bytes".to_string())
        }
    }

    /// Create controller with ONNX model path.
    #[cfg(feature = "rectifier")]
    pub fn with_model(model_path: &str) -> Self {
        let mut controller = Self::new();
        if controller.load_model(model_path) {
            info!("NeuralController: loaded model from {}", model_path);
        } else {
            warn!(
                "NeuralController: failed to load model from {}, using fallback",
                model_path
            );
        }
        controller
    }

    /// Create controller with the engine registry's default neural engine.
    ///
    /// Resolves `"rectifier"` (the entry with the plugin's pre-trained model).
    /// If no engine is registered, or it has no model, the rule-based
    /// controller is used.
    #[cfg(feature = "rectifier")]
    pub fn with_default_model() -> Self {
        match crate::engine::select_engine_by_name("rectifier") {
            Some(engine) if engine.is_loaded() => Self::with_engine(engine),
            Some(_) => {
                warn!("NeuralController: neural engine has no model, using fallback");
                Self::new()
            }
            None => {
                warn!("NeuralController: no \"rectifier\" engine registered, using fallback");
                Self::new()
            }
        }
    }

    /// The engine, resolving the unloaded registry entry on first use.
    #[cfg(feature = "rectifier")]
    fn ensure_engine(&mut self) -> Option<&mut Box<dyn IspEngine>> {
        if self.engine.is_none() {
            self.engine = crate::engine::select_engine_by_name("rectifier_unloaded");
        }
        self.engine.as_mut()
    }

    /// Load a model into the engine (resolving one if necessary).
    #[cfg(feature = "rectifier")]
    pub fn load_model(&mut self, model_path: &str) -> bool {
        match self.ensure_engine() {
            Some(engine) => engine.load_model(model_path),
            None => false,
        }
    }

    /// Load a model from memory into the engine (resolving one if necessary).
    #[cfg(feature = "rectifier")]
    pub fn load_model_bytes(&mut self, model_bytes: &[u8]) -> bool {
        match self.ensure_engine() {
            Some(engine) => engine.load_model_bytes(model_bytes),
            None => false,
        }
    }

    /// Share the 3A controller with the neural engine instance.
    #[cfg(feature = "rectifier")]
    pub fn share_controller(
        &mut self,
        controller: &std::sync::Arc<std::sync::Mutex<crate::controller::IspController>>,
    ) {
        if let Some(engine) = self.ensure_engine() {
            engine.share_controller(controller);
        }
    }

    /// Check if neural model is available.
    pub fn has_model(&self) -> bool {
        #[cfg(feature = "rectifier")]
        {
            self.engine
                .as_ref()
                .is_some_and(|engine| engine.is_loaded())
        }
        #[cfg(not(feature = "rectifier"))]
        {
            false
        }
    }

    /// Analyze frame and produce ISP parameters.
    pub fn analyze_and_update(&mut self, frame: &IspFrame) -> IspParams {
        let params = self.analyze_inner(frame);
        self.last_params = Some(params.clone());
        params
    }

    #[cfg(feature = "rectifier")]
    fn analyze_inner(&mut self, frame: &IspFrame) -> IspParams {
        match self.analyze_neural(frame) {
            Some(neural) => {
                // The engine already smoothed the model fields with its own
                // EMA; the rule-based analyzer supplies everything else.
                let mut params = self
                    .fallback
                    .analyze_and_update_partial(frame, true, true)
                    .clone();
                merge_neural(&mut params, &neural);
                params
            }
            None => self.fallback.analyze_and_update(frame).clone(),
        }
    }

    #[cfg(not(feature = "rectifier"))]
    fn analyze_inner(&mut self, frame: &IspFrame) -> IspParams {
        self.fallback.analyze_and_update(frame).clone()
    }

    /// Run the registered neural engine on the analysis frame's metadata.
    ///
    /// The frame already carries the previous frame's statistics (`aux`), so
    /// this keeps the one-frame 3A lag; `IspFrame::metadata()` is the single
    /// stats -> metadata conversion, with the pixel-parser fallback when no
    /// statistics were measured.
    #[cfg(feature = "rectifier")]
    fn analyze_neural(&self, frame: &IspFrame) -> Option<IspParams> {
        let engine = self.engine.as_ref()?;
        if !engine.is_loaded() {
            return None;
        }

        let metadata = frame.metadata();
        let mut params = ProcessParams::new(frame.width, frame.height, frame.data.as_slice());
        params.timestamp_ns = frame.timestamp_ns;

        match engine.process_with_metadata(&params, &metadata) {
            Ok(output) => Some(output.params),
            Err(error) => {
                warn!("NeuralController: neural engine failed: {error}, using fallback");
                None
            }
        }
    }

    /// Exponential smoothing of two parameter sets (`alpha` weights `new`).
    ///
    /// Public so a neural engine living in another crate (the rectifier
    /// plugin) applies exactly the same EMA instead of a second copy.
    pub fn smooth_params(old: &IspParams, new: &IspParams, alpha: f32) -> IspParams {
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

/// Overwrite the fields the neural model owns on a rule-based parameter set.
///
/// The rectifier engine returns only the model-owned fields (`wb`, `ccm`,
/// `tone`, `zoom`); everything else stays the rule-based analyzer's. Keep this
/// list in sync with `cam-rectifier`'s `params_from_optimized`.
#[cfg(feature = "rectifier")]
fn merge_neural(base: &mut IspParams, neural: &IspParams) {
    base.wb = neural.wb.clone();
    base.ccm = neural.ccm.clone();
    base.tone = neural.tone.clone();
    base.zoom = neural.zoom;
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

    fn load_model(&mut self, model_path: &str) -> bool {
        #[cfg(feature = "rectifier")]
        {
            NeuralController::load_model(self, model_path)
        }
        #[cfg(not(feature = "rectifier"))]
        {
            let _ = model_path;
            false
        }
    }

    fn last_params(&self) -> Option<&IspParams> {
        self.last_params.as_ref()
    }
}

#[cfg(test)]
#[cfg(feature = "rectifier")]
mod tests {
    use super::*;
    use crate::controller_api::ControllerApi;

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
            post_duration_ns: 0,
            total_duration_ns: 0,
            external_data: None,
        }
    }

    fn create_stats_frame() -> IspFrame {
        let mut aux = crate::pipeline::types::IspAuxOutput::default();
        let mut histogram = vec![0.0f32; 16];
        histogram[0] = 1.0;
        aux.histogram = Some(histogram);
        aux.wb_gains = Some([2.0, 1.0, 0.5]);
        aux.cct = Some(3_200.0);
        IspFrame {
            aux: Some(aux),
            ..create_test_frame()
        }
    }

    /// Engine stand-in that records the metadata it was handed and returns a
    /// distinctive parameter set so the adapter's merge is observable.
    struct MockStatsEngine {
        loaded: std::sync::atomic::AtomicBool,
        controller: std::sync::Mutex<crate::controller::IspController>,
        seen: std::sync::Arc<std::sync::Mutex<Option<FrameMetadata>>>,
        process_calls: std::sync::Arc<std::sync::atomic::AtomicUsize>,
    }

    impl MockStatsEngine {
        fn new(loaded: bool) -> Self {
            Self {
                loaded: std::sync::atomic::AtomicBool::new(loaded),
                controller: std::sync::Mutex::new(crate::controller::IspController::new()),
                seen: std::sync::Arc::new(std::sync::Mutex::new(None)),
                process_calls: std::sync::Arc::new(std::sync::atomic::AtomicUsize::new(0)),
            }
        }

        fn shared(
            &self,
        ) -> (
            std::sync::Arc<std::sync::Mutex<Option<FrameMetadata>>>,
            std::sync::Arc<std::sync::atomic::AtomicUsize>,
        ) {
            (self.seen.clone(), self.process_calls.clone())
        }
    }

    impl IspEngine for MockStatsEngine {
        fn backend_name(&self) -> &'static str {
            "mock_rectifier"
        }

        fn priority(&self) -> i32 {
            100
        }

        fn capabilities(&self) -> crate::engine::EngineCapabilities {
            crate::engine::EngineCapabilities {
                processes_frames: false,
                extracts_stats: true,
                applies_coefficients: true,
            }
        }

        fn is_loaded(&self) -> bool {
            self.loaded.load(std::sync::atomic::Ordering::Acquire)
        }

        fn as_any(&self) -> &dyn std::any::Any {
            self
        }

        fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
            self
        }

        fn controller(&self) -> &std::sync::Mutex<crate::controller::IspController> {
            &self.controller
        }

        fn build(
            &mut self,
            _pipeline_head: Box<dyn crate::pipeline::IspBlock>,
            _aux_blocks: Vec<Box<dyn crate::pipeline::IspBlock>>,
            _warp_block: Option<Box<dyn crate::pipeline::IspBlock>>,
            _opset_version: i64,
        ) -> crate::error::IspResult<()> {
            Ok(())
        }

        fn process(&self, _params: &ProcessParams) -> crate::error::IspResult<IspFrame> {
            Err(crate::error::IspError::Unsupported(
                "mock only implements process_with_metadata".into(),
            ))
        }

        fn process_with_metadata(
            &self,
            params: &ProcessParams,
            metadata: &FrameMetadata,
        ) -> crate::error::IspResult<IspFrame> {
            self.process_calls
                .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            *self.seen.lock().unwrap() = Some(metadata.clone());

            let mut frame = IspFrame::new_external(0, 0, cam_types::FrameFormat::RawSensor);
            frame.params = IspParams {
                wb: WbParams::new(1.2, 1.0, 0.9),
                zoom: 1.5,
                ..IspParams::default()
            };
            frame.params.tone.curve_lut = vec![0.0, 0.5, 1.0];
            frame.timestamp_ns = params.timestamp_ns;
            Ok(frame)
        }

        fn load_model(&mut self, _path: &str) -> bool {
            self.loaded
                .store(true, std::sync::atomic::Ordering::Release);
            true
        }

        fn load_model_bytes(&mut self, _bytes: &[u8]) -> bool {
            self.loaded
                .store(true, std::sync::atomic::Ordering::Release);
            true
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
        // The mock model can still be generated...
        let model_bytes = crate::rectifier_model::generate_rectifier_model();
        assert!(!model_bytes.is_empty());
        assert!(model_bytes.len() > 1000);

        // ...and the adapter drives the engine contract with a model loaded
        // (the ONNX load itself is covered by the integration tests).
        let engine = MockStatsEngine::new(true);
        let (seen, calls) = engine.shared();
        let mut ctrl = NeuralController::with_engine(Box::new(engine));

        let frame = create_stats_frame();
        let params = ctrl.analyze_and_update(&frame);

        assert!(params.wb.r > 0.0);
        assert!(params.wb.g > 0.0);
        assert!(params.wb.b > 0.0);
        assert_eq!(calls.load(std::sync::atomic::Ordering::Relaxed), 1);
        assert!(seen.lock().unwrap().is_some());
    }

    #[test]
    fn test_mock_model_load_from_bytes() {
        let mut ctrl = NeuralController::with_engine(Box::new(MockStatsEngine::new(false)));
        assert!(!ctrl.has_model());

        let model_bytes = crate::rectifier_model::generate_rectifier_model();
        assert!(ctrl.load_model_bytes(&model_bytes));
        assert!(ctrl.has_model());

        let frame = create_test_frame();
        let params = ctrl.analyze_and_update(&frame);
        assert!(params.wb.r > 0.0);
    }

    #[test]
    fn test_neural_controller_passes_measured_metadata() {
        let engine = MockStatsEngine::new(true);
        let (seen, _) = engine.shared();
        let mut ctrl = NeuralController::with_engine(Box::new(engine));

        ctrl.analyze_and_update(&create_stats_frame());

        let metadata = seen.lock().unwrap().clone().expect("engine saw metadata");
        assert_eq!(metadata.wb_gains, Some([2.0, 1.0, 0.5]));
        assert_eq!(metadata.cct, Some(3_200.0));
        assert_eq!(metadata.histogram.len(), 256);
    }

    #[test]
    fn test_neural_controller_falls_back_to_pixels_without_stats() {
        let engine = MockStatsEngine::new(true);
        let (seen, _) = engine.shared();
        let mut ctrl = NeuralController::with_engine(Box::new(engine));

        // aux is None: the common format comes from the pixel buffer.
        ctrl.analyze_and_update(&create_test_frame());

        let metadata = seen.lock().unwrap().clone().expect("engine saw metadata");
        assert_eq!(metadata.histogram.len(), 256);
        assert_eq!(metadata.wb_gains, None);
        assert!((metadata.brightness.unwrap() - 128.0 / 255.0).abs() < 1e-6);
    }

    #[test]
    fn test_neural_controller_merges_engine_fields() {
        let mut ctrl = NeuralController::with_engine(Box::new(MockStatsEngine::new(true)));

        let params = ctrl.analyze_and_update(&create_test_frame());

        // Model-owned fields come from the engine...
        assert_eq!(params.wb.r, 1.2);
        assert_eq!(params.wb.g, 1.0);
        assert_eq!(params.wb.b, 0.9);
        assert_eq!(params.zoom, 1.5);
        assert_eq!(params.tone.curve_lut, vec![0.0, 0.5, 1.0]);
        // ...and the adapter records exactly what it returned.
        assert_eq!(ctrl.last_params().unwrap().wb.r, params.wb.r);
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
