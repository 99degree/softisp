//! The rectifier as an `IspEngine` plugin.
//!
//! The neural controller runs the opposite direction from an image engine:
//! it takes the frame's statistics and predicts the next frame's ISP
//! coefficients, where an image engine takes the coefficients and produces
//! pixels plus statistics (`docs/architecture/FRAME_METADATA_UNIFICATION.md`
//! §1). Registering it in the same engine registry lets the controller
//! facade resolve it by name like any other engine
//! (`docs/architecture/RECTIFIER_ENGINE_UNIFICATION.md`).
//!
//! The engine compiles no image graph: `build()` only marks it ready, and
//! `process()` runs the loaded ONNX model and returns the predicted
//! [`IspParams`] on an otherwise empty frame.

use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};

use cam_isp::contracts::{
    ChainRequest, EngineCapabilities, IspBlock, IspController, IspEngine, IspError, IspFrame,
    IspParams, IspResult, ProcessParams,
};
use cam_isp::neural_controller::NeuralController;
use cam_types::dynamic::{engine_box, EngineBox};
use cam_types::frame_metadata::FrameMetadata;
use isp_rectifier::{ISPOptimizedParams, OptimizedInference};

use crate::types::RectifierMetadata;

use crate::{abi_params, frame_metadata, load_bytes, load_default_model, load_path};

/// Smoothing factor of the model-output EMA.
///
/// This is the single EMA on the neural path: the cam-isp adapter no longer
/// smooths (it used to duplicate this step). `NeuralController::smooth_params`
/// is the shared helper both use.
const SMOOTHING_ALPHA: f32 = 0.3;

/// What the rectifier does with a frame: it reads statistics and predicts
/// coefficients, producing no pixels.
///
/// Declared once so registration and [`IspEngine::capabilities`] cannot drift.
pub const RECTIFIER_CAPABILITIES: EngineCapabilities = EngineCapabilities {
    processes_frames: false,
    extracts_stats: true,
    applies_coefficients: true,
};

/// The neural controller as an ISP engine.
///
/// `IspEngine::process` takes `&self` while the model is stateful, so the
/// inference session and the EMA state live behind [`RectifierState`]'s mutex
/// (the pipeline already serializes frames, so the lock never queues).
pub struct RectifierEngine {
    /// Required by `IspEngine::controller`; shared like any engine's.
    controller: Arc<Mutex<IspController>>,
    state: Mutex<RectifierState>,
    loaded: AtomicBool,
}

/// The stateful half of the engine: the model and the last smoothed output.
struct RectifierState {
    inference: Option<OptimizedInference>,
    /// Previous output, the EMA seed for the next frame.
    last: Option<IspParams>,
}

impl RectifierState {
    fn new(inference: Option<OptimizedInference>) -> Self {
        Self {
            inference,
            last: None,
        }
    }

    /// Convert the model output and blend it into the previous result.
    fn smooth(&mut self, optimized: &ISPOptimizedParams) -> IspParams {
        let params = params_from_optimized(optimized);
        let smoothed = match &self.last {
            Some(last) => NeuralController::smooth_params(last, &params, SMOOTHING_ALPHA),
            None => params.clone(),
        };
        self.last = Some(smoothed.clone());
        smoothed
    }
}

impl RectifierEngine {
    /// An engine with no model; `load_model` / `load_model_bytes` fill it.
    pub fn new() -> Self {
        Self {
            controller: Arc::new(Mutex::new(IspController::new())),
            state: Mutex::new(RectifierState::new(None)),
            loaded: AtomicBool::new(false),
        }
    }

    /// An engine with the plugin's default pre-trained model.
    ///
    /// Reuses [`load_default_model`] so the candidate paths and embedded
    /// fallback stay in one place.
    pub fn with_default_model() -> Self {
        let inference = load_default_model();
        let loaded = inference.is_some();
        Self {
            controller: Arc::new(Mutex::new(IspController::new())),
            state: Mutex::new(RectifierState::new(inference)),
            loaded: AtomicBool::new(loaded),
        }
    }

    fn lock_state(&self) -> std::sync::MutexGuard<'_, RectifierState> {
        self.state
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }

    /// Run the model on already-canonical metadata and return the smoothed
    /// coefficients on a pixels-less frame.
    ///
    /// Both `process` entry points funnel here, so the model, the EMA and the
    /// output mapping have one implementation regardless of where the metadata
    /// came from.
    fn predict(&self, timestamp_ns: u64, metadata: &FrameMetadata) -> IspResult<IspFrame> {
        let model_metadata = frame_metadata(&RectifierMetadata::from(metadata));

        let mut state = self.lock_state();
        let inference = state
            .inference
            .as_mut()
            .ok_or_else(|| IspError::Config("rectifier: no model loaded".into()))?;
        let optimized = inference
            .optimize(&model_metadata)
            .map_err(|error| IspError::Config(format!("rectifier inference: {error}")))?;
        let isp_params = state.smooth(&optimized);
        drop(state);

        // Re-sanitize the CCM with the controller's clamp flags so the AWB
        // clamp feedback (clamp_flags/clamp_cct_ref) flows back into the
        // shared 3A controller — the neural path previously passed
        // flags=None here, silently dropping clamp feedback.
        let mut isp_params = isp_params;
        {
            let ctrl = self.controller.lock().unwrap_or_else(|p| p.into_inner());
            let cct = ctrl.estimated_cct.unwrap_or(5500);
            let mut clamp_flags = ctrl.clamp_flags();
            let mut clamp_cct_ref = ctrl.clamp_cct_ref();
            cam_isp::ccm_engine::sanitize_ccm(
                &mut isp_params.ccm.matrix,
                cct,
                "rectifier",
                Some(&mut clamp_flags),
                Some(&mut clamp_cct_ref),
            );
        }

        // Coefficients only: no pixels and no aux output.
        let mut frame = IspFrame::new_external(0, 0, cam_types::FrameFormat::RawSensor);
        frame.params = isp_params;
        frame.timestamp_ns = timestamp_ns;
        Ok(frame)
    }
}

impl Default for RectifierEngine {
    fn default() -> Self {
        Self::new()
    }
}

impl IspEngine for RectifierEngine {
    fn backend_name(&self) -> &'static str {
        "rectifier"
    }

    fn priority(&self) -> i32 {
        crate::RECTIFIER_PRIORITY
    }

    fn capabilities(&self) -> EngineCapabilities {
        RECTIFIER_CAPABILITIES
    }

    fn is_loaded(&self) -> bool {
        self.loaded.load(Ordering::Acquire)
    }

    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }

    fn controller(&self) -> &Mutex<IspController> {
        self.controller.as_ref()
    }

    fn share_controller(&mut self, controller: &Arc<Mutex<IspController>>) {
        self.controller = controller.clone();
    }

    fn build(
        &mut self,
        _pipeline_head: Box<dyn IspBlock>,
        _aux_blocks: Vec<Box<dyn IspBlock>>,
        _warp_block: Option<Box<dyn IspBlock>>,
        _opset_version: i64,
    ) -> IspResult<()> {
        // There is no image graph to compile: the rectifier's only build
        // artifact is its loaded model. Marking it ready keeps the pipeline's
        // generic build-then-process lifecycle working for a stats engine.
        self.loaded.store(true, Ordering::Release);
        Ok(())
    }

    /// C5 S3: build from a plain-data `ChainRequest`. Rectifier is chain-less:
    /// ignores the descriptor, marks loaded — identical to `build`.
    fn build_from(&mut self, _req: crate::engine::ChainRequest) -> IspResult<()> {
        self.loaded.store(true, Ordering::Release);
        Ok(())
    }

    fn process(&self, params: &ProcessParams) -> IspResult<IspFrame> {
        // Statistics reach the controller on `IspFrame::aux`, but an engine's
        // `process` only sees `ProcessParams`; derive the common metadata from
        // the incoming pixels (the phase-1 input stage's fallback) when the
        // caller has no metadata to hand in.
        let metadata = IspFrame::metadata_from_pixels(
            params.buf,
            cam_types::FrameFormat::RawSensor,
            params.timestamp_ns,
        );
        self.predict(params.timestamp_ns, &metadata)
    }

    fn process_with_metadata(
        &self,
        params: &ProcessParams,
        metadata: &FrameMetadata,
    ) -> IspResult<IspFrame> {
        // The caller already converted the analysis frame with
        // `IspFrame::metadata()`: use those measured statistics instead of
        // re-parsing pixels.
        self.predict(params.timestamp_ns, metadata)
    }

    fn load_model(&mut self, path: &str) -> bool {
        match load_path(path) {
            Some(inference) => {
                let mut state = self.lock_state();
                state.inference = Some(inference);
                // A new model invalidates the previous EMA seed.
                state.last = None;
                drop(state);
                self.loaded.store(true, Ordering::Release);
                true
            }
            None => false,
        }
    }

    fn load_model_bytes(&mut self, bytes: &[u8]) -> bool {
        match load_bytes(bytes) {
            Some(inference) => {
                let mut state = self.lock_state();
                state.inference = Some(inference);
                // A new model invalidates the previous EMA seed.
                state.last = None;
                drop(state);
                self.loaded.store(true, Ordering::Release);
                true
            }
            None => false,
        }
    }
}

/// Map the model output onto the parameter bundle the image engine consumes.
///
/// Goes through the parameter packing so the field mapping stays in one
/// place, then applies the same gatekeepers the neural controller does:
/// guarded WB gains and a sanitized CCM.
fn params_from_optimized(optimized: &ISPOptimizedParams) -> IspParams {
    let abi = abi_params(optimized);
    let mut params = IspParams::default();

    let guarded_wb = cam_isp::controller::guard_awb_gains(&abi.wb_gains, 5500);
    params.wb.r = guarded_wb[0];
    params.wb.g = guarded_wb[1];
    params.wb.b = guarded_wb[2];

    params.ccm.matrix = abi.ccm;
    cam_isp::ccm_engine::sanitize_ccm(&mut params.ccm.matrix, 5500, "neural", None, None);

    params.tone.contrast = 1.0;
    params.tone.brightness = 0.0;
    params.tone.gamma = 1.0;
    params.tone.black_crush = 0.0;
    params.tone.white_clip = 1.0;
    params.tone.curve_lut = abi.tone_curve_lut.to_vec();

    params.zoom = abi.zoom_factor;
    params
}

/// Runs an engine factory, turning a panic into an empty [`EngineBox`].
fn contained_engine(label: &str, create: impl FnOnce() -> RectifierEngine) -> EngineBox {
    match std::panic::catch_unwind(std::panic::AssertUnwindSafe(create)) {
        // SAFETY: the turbofish names the unsized trait object.
        Ok(engine) => unsafe { engine_box::<dyn IspEngine>(Box::new(engine)) },
        Err(_) => {
            log::error!("rectifier plugin: {label} engine factory panicked");
            EngineBox {
                data: std::ptr::null_mut(),
                vtable: std::ptr::null_mut(),
            }
        }
    }
}

/// Creates the default-model rectifier engine for the host registry.
///
/// # Safety
///
/// Called through the engine ABI: the caller must reassemble the returned
/// [`EngineBox`] with the same compiler and sources, and keep this library
/// mapped for the process lifetime.
pub(crate) unsafe extern "C" fn create_default_engine() -> EngineBox {
    contained_engine("rectifier", RectifierEngine::with_default_model)
}

/// Creates a rectifier engine with no model loaded.
///
/// # Safety
///
/// Same contract as [`create_default_engine`].
pub(crate) unsafe extern "C" fn create_unloaded_engine() -> EngineBox {
    contained_engine("rectifier_unloaded", RectifierEngine::new)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn engine_reports_stats_capabilities() {
        let engine = RectifierEngine::new();
        assert_eq!(engine.backend_name(), "rectifier");
        assert_eq!(engine.priority(), crate::RECTIFIER_PRIORITY);
        assert_eq!(
            engine.capabilities(),
            EngineCapabilities {
                processes_frames: false,
                extracts_stats: true,
                applies_coefficients: true,
            }
        );
        assert!(!engine.is_loaded());
    }

    #[test]
    fn process_without_a_model_is_a_configuration_error() {
        let engine = RectifierEngine::new();
        let data = vec![0u8; 16 * 8 * 2];
        let params = ProcessParams::new(16, 8, &data);
        let result = engine.process(&params);
        assert!(matches!(result, Err(IspError::Config(_))));
    }

    #[test]
    fn default_model_engine_predicts_params_from_pixels() {
        let engine = RectifierEngine::with_default_model();
        assert!(engine.is_loaded());

        let data = vec![128u8; 64 * 48 * 2];
        let params = ProcessParams::new(64, 48, &data);
        let frame = engine
            .process(&params)
            .expect("the embedded default model should run");

        assert!(frame.data.is_empty(), "the rectifier emits no pixels");
        assert!(frame.aux.is_none(), "the rectifier emits no stats");
        assert!(frame.params.wb.r > 0.0);
        assert!(frame.params.wb.g > 0.0);
        assert!(frame.params.wb.b > 0.0);
        assert_eq!(frame.timestamp_ns, params.timestamp_ns);
    }

    #[test]
    fn process_with_metadata_uses_supplied_metadata_without_pixels() {
        let engine = RectifierEngine::with_default_model();
        assert!(engine.is_loaded());

        // Empty pixel buffer: `process` could only derive a default
        // metadata, so a successful run proves the argument was used.
        let data: Vec<u8> = Vec::new();
        let params = ProcessParams::new(1, 1, &data);
        let mut metadata = FrameMetadata::from_histogram(vec![0.0; 256]);
        metadata.histogram[200] = 1.0;
        metadata.wb_gains = Some([2.0, 1.0, 0.5]);
        metadata.cct = Some(3_200.0);
        metadata.derive_missing();

        let frame = engine
            .process_with_metadata(&params, &metadata)
            .expect("the embedded default model should run on supplied metadata");

        assert!(frame.data.is_empty(), "the rectifier emits no pixels");
        assert!(frame.aux.is_none(), "the rectifier emits no stats");
        assert!(frame.params.wb.r > 0.0);
        assert!(frame.params.wb.g > 0.0);
        assert!(frame.params.wb.b > 0.0);
        assert_eq!(frame.timestamp_ns, params.timestamp_ns);
    }

    #[test]
    fn process_with_metadata_without_a_model_is_a_configuration_error() {
        let engine = RectifierEngine::new();
        let data = vec![0u8; 16 * 8 * 2];
        let params = ProcessParams::new(16, 8, &data);
        let metadata = FrameMetadata::default();
        let result = engine.process_with_metadata(&params, &metadata);
        assert!(matches!(result, Err(IspError::Config(_))));
    }
}
