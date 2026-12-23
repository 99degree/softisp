//! Burn-based inference engine for the SoftISP pipeline.
//!
//! The neural controller model is imported from ONNX with `burn-onnx` and
//! committed as generated Rust plus embedded BurnPack weights, so normal builds
//! do not need the ONNX importer toolchain.

#[cfg(feature = "wgpu")]
mod ahb_image;
#[cfg(feature = "wgpu")]
mod ahb_probe;
pub mod engine;
pub mod error;
pub mod features;
pub mod ffi;
pub mod model;
pub mod model_source;
pub mod onnx_compat;
mod pipeline;
pub(crate) mod pipeline_support;
pub mod telemetry;
#[cfg(feature = "wgpu")]
mod wgpu_ahb;
#[cfg(feature = "wgpu")]
mod wgpu_input;
#[cfg(feature = "wgpu")]
pub mod wgpu_output;
#[cfg(feature = "wgpu")]
mod wgpu_pack;

#[cfg(feature = "wgpu")]
pub use engine::shared_wgpu_setup;
pub use engine::{register_factories, BurnBackend, BurnEngine};
pub use error::BurnEngineError;
pub use features::{RectifierFeatures, HISTOGRAM_LEN, METADATA_LEN};
pub use model::{IspRectifier, RectifierConfig, RectifierOutput};
#[cfg(feature = "wgpu")]
pub use pipeline::GpuDisplay;
