//! Pipeline model variants.
//!
//! Default: `Runtime` (IR-IR) — ONNX composed at launch, lowered to Burn IR.
//! Fallback (maintenance-only): generated Rust models in `src/generated/`,
//! kept as reference and used only when runtime-graph is unavailable/fails.

use super::*;

// Boxed: the generated models differ a lot in size and the enum is built
// once per engine, so the indirection is free and keeps the variants small.
pub(super) enum PipelineModel {
    /// Maintenance-only reference fallback: generated LITE model.
    Lite(Box<pipeline_lite::Model>),
    /// Maintenance-only reference fallback: generated MED model.
    Med(Box<pipeline_med::Model>),
    /// Maintenance-only reference fallback: generated HEAVY model.
    Heavy(Box<pipeline_heavy::Model>),
    /// Maintenance-only reference fallback: generated FUSED model.
    Fused(Box<pipeline_fused::Model>),
    /// Default path: executes ONNX graph lowered at launch to Burn IR.
    #[cfg(feature = "burn-runtime-graph")]
    Runtime(RuntimeSession),
}
