//! # ISP contracts — the stable boundary between `cam-isp` and engine backends.
//!
//! This module re-exports exactly the ISP contract types that engine
//! backends (cam-burn, the MNN engine, the CPU engine, ...) may depend on.
//! Everything else in `cam_isp` — concrete blocks, profile chain builders,
//! the 3A maths helpers, ONNX/MNN conversion, the HAL glue — is
//! implementation detail and is intentionally *not* re-exported here.
//!
//! The existing `cam_isp::error`, `cam_isp::engine`, `cam_isp::pipeline`,
//! `cam_isp::isp_params`, ... paths keep working unchanged; they are
//! re-exports of re-exports. This module is a single greppable seam for the
//! eventual move of these contracts into `cam-types` (Phase 2 of the
//! decoupling plan).
//!
//! See [`crate`]'s parent document:
//! `docs/architecture/BURN_CAM_ISP_DECOUPLING.md`, Phase 1.

// --- Errors ----------------------------------------------------------------

pub use crate::error::{IspError, IspResult};

// --- Engine contract ------------------------------------------------------

pub use crate::engine::{
    derive_pipeline_mode, register_engine, select_engine_by_name, EngineCapabilities,
    EngineFactory, GpuBuffer, GpuDisplay, GpuEngine, GpuHandles, IspEngine, OutputFormat,
    PipelineMode, ProcessParams,
};

// --- ISP parameters -------------------------------------------------------

pub use crate::isp_params::{CcmParams, IspParams, ToneParams, WbParams};

// --- Pipeline / block contract --------------------------------------------

pub use crate::pipeline::GraphComposer;
pub use crate::pipeline::{BlockOpsetMode, IspBlock};
pub use cam_types::frame::{ExternalBuffer, FramePhaseTimings, IspAuxOutput, IspFrame};

// --- Runtime configuration ------------------------------------------------

pub use crate::runtime_config::Flag;

// --- Tensor names ---------------------------------------------------------

pub use crate::tensor_names::{
    ccm_matrix_aliases, BAYER_PATTERN_ALIASES, BAYER_WB_GAINS_ALIASES, BLC_VALS_ALIASES,
    CLIP_ONE_ALIASES, CLIP_ZERO_ALIASES, DEMOSAIC_CCM_B_ALIASES, DEMOSAIC_CCM_W_ALIASES,
    ISP_WHITE_LEVEL_ALIASES, TONE_BRIGHTNESS_ALIASES, TONE_CONTRAST_ALIASES, TONE_EXPOSURE_ALIASES,
    TONE_INV_GAMMA_ALIASES,
};

// --- 3A controller --------------------------------------------------------

pub use crate::control::isp::IspController;

// --- ONNX protobuf --------------------------------------------------------

pub use crate::onnx::proto::Proto;
