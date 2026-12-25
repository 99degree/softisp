//! Engine manager wrapping the selected IspEngine

use crate::types::IspControllerRef;
use crate::{EngineBackend, IpaConfig, IpaError, IpaResult};
use cam_isp::{
    controller::IspController,
    engine::{BackendCapabilities, ChainRequest, IspEngine, ProcessParams},
    profile::PipelineProfile,
};
use std::sync::{Arc, Mutex};

/// Manages the ISP engine lifecycle
pub struct EngineManager {
    engine: Box<dyn IspEngine>,
    config: IpaConfig,
    controller: IspControllerRef,
    is_built: bool,
    profile: PipelineProfile,
}

impl EngineManager {
    /// Create a new engine manager, selecting the engine from the registry.
    pub fn new(config: IpaConfig) -> IpaResult<Self> {
        // C3 (core rlib inventory): `cam_isp::init()` no longer registers the
        // CPU engine, so this crate must not assume one is present — an
        // engine has to be registered before context creation. Device hosts
        // load `libcam_cpu.so` (anw's `engine_loader`) or link an engine
        // crate; hermetic tests call `cam_isp::cpu::register_cpu_engine()`
        // themselves. The registry chain is unchanged: the requested name
        // first, then any registered image engine.
        let requested = match config.backend {
            EngineBackend::MnnVulkan => "mnn",
            EngineBackend::Cpu => "cpu",
            EngineBackend::OnnxRuntime => "tract",
        };
        let mut engine = cam_isp::engine::select_engine_by_name(requested)
            .or_else(cam_isp::engine::select_engine)
            .ok_or_else(|| {
                IpaError::InvalidConfig(format!(
                    "no ISP engine available for {requested} — register an engine first (cam_isp::cpu::register_cpu_engine(), cam_mnn::register(), or libcam_cpu.so)"
                ))
            })?;

        // Share controller with engine
        let controller = Arc::new(Mutex::new(IspController::new()));
        engine.share_controller(&controller);

        let profile = config.profile;

        Ok(Self {
            engine,
            config,
            controller,
            is_built: false,
            profile,
        })
    }

    /// Build the pipeline from blocks using the selected PipelineProfile
    pub fn build(&mut self) -> IpaResult<()> {
        let width = self.config.image_width;
        let height = self.config.image_height;
        let output_format = self.profile.output_format;

        // C5: construct a ChainRequest descriptor instead of building the
        // block chain in cam-ipa. The engine builds its own chain from the
        // descriptor via build_from().
        let build_req = ChainRequest {
            profile: self.profile,
            width,
            height,
            bayer_pattern: 0,
            output_format,
            opset_version: 18,
        };

        self.engine.build_from(build_req)?;

        self.is_built = true;
        Ok(())
    }

    /// Process a frame through the engine
    pub fn process(&self, params: ProcessParams) -> IpaResult<cam_isp::pipeline::IspFrame> {
        if !self.is_built {
            return Err(IpaError::NotInitialized);
        }
        self.engine.process(&params).map_err(|e| e.into())
    }

    /// Get reference to controller for 3A updates
    pub fn controller(&self) -> Arc<Mutex<IspController>> {
        self.controller.clone()
    }

    /// Check if engine is built and ready
    pub fn is_ready(&self) -> bool {
        self.is_built && self.engine.is_loaded()
    }

    /// Get backend name
    pub fn backend_name(&self) -> &'static str {
        self.engine.backend_name()
    }

    /// Get capabilities
    pub fn capabilities(&self) -> BackendCapabilities {
        BackendCapabilities::probe(self.engine.backend_name())
    }

    /// Get the active profile
    pub fn profile(&self) -> PipelineProfile {
        self.profile
    }
}
