//! The generated model variants the pipeline dispatches to. Split out
//! of `pipeline/mod.rs`.

use super::*;

// Boxed: the generated models differ a lot in size and the enum is built
// once per engine, so the indirection is free and keeps the variants small.
pub(super) enum PipelineModel {
    Lite(Box<pipeline_lite::Model>),
    Med(Box<pipeline_med::Model>),
    Heavy(Box<pipeline_heavy::Model>),
    Fused(Box<pipeline_fused::Model>),
    /// Executes the ONNX graph lowered at launch instead of generated Rust.
    #[cfg(feature = "burn-runtime-graph")]
    Runtime(RuntimeSession),
}
