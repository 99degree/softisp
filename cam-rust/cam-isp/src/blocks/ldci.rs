//! # LdciBlock — Local Dynamic Contrast Improvement
//!
//! ## ONNX Subgraph (Atomic)
//! Generates 4 ops: `Pool(AVG 3×3) → Sub → Mul → Add` → `enhanced`
//!
//! ## IspChainFusion Standard Rule: R5
//! R5 detects: `Pool(AVG,kernel=3×3,stride=1) + Sub + Mul + Add` → `isp.ldci`
//! * Pool computes per-pixel local mean in 3×3 window
//! * Sub: `diff = original - local_mean` (extracts local deviation)
//! * Mul: `boost = diff * strength` (scale contrast)
//! * Add: `output = original + boost` (recombine)
//!
//! The isp.ldci SPIR-V shader (`shader5_ldci.comp`) does all 4 ops in one
//! dispatch: 3×3 box blur → local_mean, diff = center - local_mean,
//! output = center + strength * diff. Per-channel on all 3 RGB channels.
//!
//! Trade-off vs original Rust block (global mean + Y-only):
//! - Original: ReduceMean(H,W) → global contrast → Y-only boost → 6 ops
//! - Current: Pool(AVG 3×3) → local contrast → per-channel boost → 4 ops, R5 fuses

use crate::onnx::proto::Proto;
use crate::pipeline::{BlockKind, BlockOpsetMode, IspBlock};

/// LdciBlock — Local Detail and Contrast Enhancement.
///
/// ONNX subgraph: AvgPool → Sub → Mul → Add + Mul+Add for contrast.
/// Enhances local texture independently of global exposure.
/// Fuse target R4 (AvgPool+Sub+Mul+Add).
#[derive(Debug)]
pub struct LdciBlock {
    pub id: String,
    pub prev: Option<Box<dyn IspBlock>>,
    pub next: Option<Box<dyn IspBlock>>,
    pub frame_tensor: String,
    pub input_source: String,
    /// Override the emitted opset mode. When `None`, defaults to `Custom`.
    pub forced_mode: Option<BlockOpsetMode>,
}
impl Default for LdciBlock {
    fn default() -> Self {
        Self::new()
    }
}

impl LdciBlock {
    pub fn new() -> Self {
        Self {
            id: "ldci".into(),
            prev: None,
            next: None,
            frame_tensor: "LdciBlock/frame".into(),
            input_source: String::new(),
            forced_mode: None,
        }
    }

    /// Select the emitted opset mode (Primitive, Custom, or MnnIspMin).
    pub fn with_opset_mode(mut self, mode: BlockOpsetMode) -> Self {
        self.forced_mode = Some(mode);
        self
    }
}
impl IspBlock for LdciBlock {
    fn kinds(&self) -> &'static [BlockKind] {
        &[BlockKind::Ldci]
    }
    fn id(&self) -> &str {
        &self.id
    }
    fn tensor_ns(&self) -> String {
        "LdciBlock".to_string()
    }
    fn frame_tensor(&self) -> Option<&str> {
        Some(&self.frame_tensor)
    }
    fn input_source(&self) -> Option<&str> {
        Some(&self.input_source)
    }
    fn set_input_source(&mut self, name: &str) {
        self.input_source = name.to_string();
    }
    fn prev(&self) -> Option<&Box<dyn IspBlock>> {
        self.prev.as_ref()
    }
    fn set_prev(&mut self, block: Box<dyn IspBlock>) {
        self.prev = Some(block);
    }
    fn next(&self) -> Option<&Box<dyn IspBlock>> {
        self.next.as_ref()
    }
    fn set_next(&mut self, block: Box<dyn IspBlock>) {
        self.next = Some(block);
    }
    fn input_tensors(&self) -> Vec<String> {
        vec![self.input_source.clone()]
    }
    fn output_tensors(&self) -> Vec<String> {
        vec![self.frame_tensor.clone()]
    }
    fn input_value_info(&self) -> Option<Vec<u8>> {
        Some(Proto::value_info(
            &self.input_source,
            &[
                Proto::tensor_dim_value(1),
                Proto::tensor_dim_value(3),
                Proto::tensor_dim_param("H"),
                Proto::tensor_dim_param("W"),
            ],
            1,
        ))
    }
    fn output_value_info(&self) -> Option<Vec<u8>> {
        Some(Proto::value_info(
            &self.frame_tensor,
            &[
                Proto::tensor_dim_value(1),
                Proto::tensor_dim_value(3),
                Proto::tensor_dim_param("H"),
                Proto::tensor_dim_param("W"),
            ],
            1,
        ))
    }

    fn initializers(&self) -> Vec<Vec<u8>> {
        // strength is a runtime input (fed by the engine per-frame).
        vec![]
    }
    fn extra_inputs(&self) -> Vec<(String, i64, Vec<i64>)> {
        vec![(format!("{}/strength", self.tensor_ns()), 1, vec![1])]
    }

    fn custom_op_types(&self) -> Option<&[&str]> {
        Some(&["isp.ldci"])
    }

    fn custom_opsets(&self) -> Vec<(String, i64)> {
        vec![("isp".to_string(), 1)]
    }

    fn opset_mode(&self) -> BlockOpsetMode {
        self.forced_mode.unwrap_or(BlockOpsetMode::Custom)
    }

    fn set_opset_mode(&mut self, mode: BlockOpsetMode) {
        self.forced_mode = Some(mode);
    }

    fn nodes(&self) -> Vec<Vec<u8>> {
        let ns = self.tensor_ns();
        let mode = self.opset_mode();

        match mode {
            BlockOpsetMode::MnnIspMin => {
                // MNN ISP min opset - fused isp.ldci (single node)
                // The Pool+Sub+Mul+Add is handled in the shader
                vec![Proto::node_with_domain(
                    "isp.ldci",
                    "isp",
                    &[&self.input_source, &format!("{}/strength", ns)],
                    &[&self.frame_tensor],
                    &[
                        Proto::attribute_ints("kernel_shape", &[3, 3]),
                        Proto::attribute_ints("strides", &[1, 1]),
                        Proto::attribute_ints("pads", &[1, 1, 1, 1]),
                        // Mark the op elementwise so VulkanFuse derives the
                        // dispatch from the input tensor and hot-swaps W/H into
                        // the params block. Without it the shader's own
                        // `x >= w` test sees zeros and early-returns, leaving
                        // the output tensor untouched — a black frame that no
                        // error mentions.
                        Proto::attribute_int("elementwise", 1),
                    ],
                )]
            }
            BlockOpsetMode::Primitive => {
                // Primitive mode - Pool + Sub + Mul + Add (4 nodes)
                vec![
                    // Pool(AVG, kernel=3×3, stride=1, same-pad) → local mean
                    Proto::node(
                        "AveragePool",
                        &[&self.input_source],
                        &[&format!("{}/local_mean", ns)],
                        &[
                            Proto::attribute_ints("kernel_shape", &[3, 3]),
                            Proto::attribute_ints("strides", &[1, 1]),
                            Proto::attribute_ints("pads", &[1, 1, 1, 1]),
                        ],
                    ),
                    // Sub(original, local_mean) → diff (local deviation)
                    Proto::node(
                        "Sub",
                        &[&self.input_source, &format!("{}/local_mean", ns)],
                        &[&format!("{}/diff", ns)],
                        &[],
                    ),
                    // Mul(diff, strength) → boost (scaled contrast)
                    Proto::node(
                        "Mul",
                        &[&format!("{}/diff", ns), &format!("{}/strength", ns)],
                        &[&format!("{}/boost", ns)],
                        &[],
                    ),
                    // Add(original, boost) → enhanced
                    Proto::node(
                        "Add",
                        &[&self.input_source, &format!("{}/boost", ns)],
                        &[&self.frame_tensor],
                        &[],
                    ),
                ]
            }
            BlockOpsetMode::Custom => {
                // Custom mode - custom op (with strength as input)
                vec![Proto::node_with_domain(
                    "isp.ldci",
                    "isp",
                    &[&self.input_source, &format!("{}/strength", ns)],
                    &[&self.frame_tensor],
                    &[
                        Proto::attribute_ints("kernel_shape", &[3, 3]),
                        Proto::attribute_ints("strides", &[1, 1]),
                        Proto::attribute_ints("pads", &[1, 1, 1, 1]),
                    ],
                )]
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_ldci_id() {
        assert_eq!(LdciBlock::new().id(), "ldci");
    }

    #[test]
    fn test_ldci_emit_onnx() {
        let mut b = LdciBlock::new();
        b.set_input_source("in/frame");
        let nodes = b.nodes();
        // Default Custom mode emits the single fused isp.ldci node.
        assert_eq!(nodes.len(), 1);
    }

    #[test]
    fn test_ldci_primitive_emits_four_nodes() {
        let mut b = LdciBlock::new().with_opset_mode(BlockOpsetMode::Primitive);
        b.set_input_source("in/frame");
        // AvgPool + Sub + Mul + Add = 4 nodes
        let nodes = b.nodes();
        assert_eq!(nodes.len(), 4);
    }

    #[test]
    fn test_ldci_mnn_isp_min_emits_fused_node() {
        let mut b = LdciBlock::new().with_opset_mode(BlockOpsetMode::MnnIspMin);
        b.set_input_source("in/frame");
        let nodes = b.nodes();
        assert_eq!(nodes.len(), 1);
        // The fused node carries the isp domain.
        let s = String::from_utf8_lossy(&nodes[0]);
        assert!(s.contains("isp"), "fused node should carry isp domain");
    }

    #[test]
    fn test_ldci_initializers() {
        let b = LdciBlock::new();
        let inits = b.extra_input_defaults();
        assert_eq!(inits.len(), 0);
    }

    #[test]
    fn test_ldci_tensor_ns() {
        let b = LdciBlock::new();
        assert!(!b.tensor_ns().is_empty());
    }

    #[test]
    fn test_ldci_with_strength() {
        let b = LdciBlock::new();
        let inits = b.extra_input_defaults();
        assert_eq!(inits.len(), 0);
    }
}
