//! Shared ONNX startup logic: assembling a block chain, deriving its pipeline
//! mode, and composing the ONNX model bytes.
//!
//! Used by the graph engines (cam-mnn, cam-tract). Backend-specific execution
//! (opset-mode retargeting, session/plan creation, input binding) stays in
//! each engine at the call site.
//!
//! `cam-engine-common` sits below `cam-isp` (cam-isp depends on it), so it
//! cannot reference `IspBlock`/`GraphComposer` here without a dependency
//! cycle; the shared helpers therefore live in cam-isp, the established
//! shared home of `GraphComposer` and `derive_pipeline_mode`.

use crate::contracts::{
    derive_pipeline_mode, GraphComposer, IspBlock, IspError, IspResult, PipelineMode,
};

/// The result of assembling a block chain and composing its ONNX graph.
pub struct OnnxStartup {
    /// The assembled blocks (head then aux), returned so the engine can still
    /// inspect them after composition (fused-op detection, default
    /// collection, ...).
    pub blocks: Vec<Box<dyn IspBlock>>,
    /// The [`PipelineMode`] derived from the chain.
    pub mode: PipelineMode,
    /// The serialized ONNX model bytes.
    pub onnx: Vec<u8>,
}

/// Assemble `head` + `aux`, derive the chain's [`PipelineMode`], and compose
/// the ONNX model bytes via [`GraphComposer::compose_from_vec`].
///
/// Compose errors surface as [`IspError::Pipeline`] (via `From<String>`),
/// matching the existing call sites.
pub fn build_onnx_startup(
    head: Box<dyn IspBlock>,
    aux: Vec<Box<dyn IspBlock>>,
    opset: i64,
) -> IspResult<OnnxStartup> {
    let mut blocks: Vec<Box<dyn IspBlock>> = Vec::with_capacity(aux.len() + 1);
    blocks.push(head);
    blocks.extend(aux);

    let chain: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
    let mode = derive_pipeline_mode(&chain);

    let onnx = GraphComposer::compose_from_vec(&chain, &[], opset)?;

    Ok(OnnxStartup { blocks, mode, onnx })
}
