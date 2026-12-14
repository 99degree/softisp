//! Pipeline statistics: the summary `GraphComposer` reports after a build.
//! Split out of `types/mod.rs`; re-exported from the parent module.

use super::*;

/// Statistics about a pipeline.
#[derive(Debug, Clone)]
pub struct PipelineStats {
    pub block_count: usize,
    pub block_names: Vec<String>,
    pub total_nodes: usize,
    pub total_initializers: usize,
    pub onnx_bytes: usize,
    pub estimated_flops: u64,
    pub estimated_memory_bytes: u64,
}

impl std::fmt::Display for PipelineStats {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "Pipeline: {} blocks ({}), {} ops, {} params, {} bytes ONNX, {:.1} MFLOPs, {:.1} KB",
            self.block_count,
            self.block_names.join(" → "),
            self.total_nodes,
            self.total_initializers,
            self.onnx_bytes,
            self.estimated_flops as f64 / 1e6,
            self.estimated_memory_bytes as f64 / 1024.0,
        )
    }
}
