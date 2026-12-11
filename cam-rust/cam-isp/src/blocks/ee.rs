//! # EeBlock — Edge Enhancement (sharpening)
//!
//! ## ONNX Subgraph (Atomic)
//! Generates a SINGLE op: `Conv(3×3, group=3, unsharp_kernel)` → `edge`
//!
//! ## IspChainFusion Standard Rule: R4
//! R4 detects: `Conv(3×3, unsharp_kernel, outputCount=3)` → `isp.ee`
//! * kernel_shape=`[3,3]`, strides=`[1,1]`, pads=`[1,1,1,1]`
//! * unsharp weights: `{0, -0.5, 0, -0.5, 3.0, -0.5, 0, -0.5, 0}` per channel
//! * inputCount=3, outputCount=3 (per-channel edge detection)
//!
//! No chain consumption needed: the `isp.ee` SPIR-V shader does the entire
//! edge detection + add-back computation in one dispatch, replacing the
//! Conv + Mul(gain) + Add(input) + Clip chain from the original Rust block.
//!
//! ### Intended runtime shader: `isp.ee`
//! * SPIR-V `shader4_ee.comp` (embedded as `g_ee_spv`)
//! * Const buffer: `[W, H, strength=0.5, threshold=0.01]`
//! * Input: F32`[1,3,H,W]` RGB (original frame)
//! * Output: F32`[1,3,H,W]` RGB (edge-enhanced)
//! * Algorithm: `laplacian = 4*center - (t+b+l+r)`, `output = center + strength*laplacian`
//!
//! Trade-off vs original Rust block:
//! - Original: 3×5 laplacian + Y-only + per-frame gain → more flexible but 6 ops
//! - Current: 3×3 per-channel laplacian + baked strength → 1 op, fused by R4
//!
//! Run-time parameterized strength requires modifying the shader's const buffer
//! through MNN's session input API (not currently implemented).

use crate::onnx::proto::Proto;
use crate::pipeline::{BlockKind, BlockOpsetMode, IspBlock};

/// EeBlock — Edge Enhancement via separable 3×3 convolution.
///
/// ONNX subgraph: Conv(3×3, groups=3) → Add(input).
/// Enhances local contrast while avoiding overshoot artifacts.
/// Fuse target R3a (Conv 3×3 group=3).
#[derive(Debug)]
pub struct EeBlock {
    pub id: String,
    pub prev: Option<Box<dyn IspBlock>>,
    pub next: Option<Box<dyn IspBlock>>,
    pub frame_tensor: String,
    pub input_source: String,
    /// Override the emitted opset mode. When `None`, defaults to `Custom`.
    pub forced_mode: Option<BlockOpsetMode>,
}
impl Default for EeBlock {
    fn default() -> Self {
        Self::new()
    }
}

impl EeBlock {
    pub fn new() -> Self {
        Self {
            id: "ee".into(),
            prev: None,
            next: None,
            frame_tensor: "EeBlock/frame".into(),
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
impl IspBlock for EeBlock {
    fn kinds(&self) -> &'static [BlockKind] {
        &[BlockKind::Ee]
    }
    fn id(&self) -> &str {
        &self.id
    }
    fn tensor_ns(&self) -> String {
        "EeBlock".to_string()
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
        vec![]
    }

    fn extra_inputs(&self) -> Vec<(String, i64, Vec<i64>)> {
        let ns = self.tensor_ns();
        vec![
            (format!("{}/kernel_ee", ns).to_string(), 1, vec![3, 1, 3, 3]),
            (format!("{}/bias_ee", ns).to_string(), 1, vec![3]),
        ]
    }

    fn extra_input_defaults(&self) -> Vec<(String, Vec<u8>)> {
        let ns = self.tensor_ns();
        vec![
            // Unsharp kernel: center 3.0, neighbours -0.5 (sum = 1, no DC
            // shift), replicated for all 3 depthwise channels.
            (
                format!("{}/kernel_ee", ns).to_string(),
                [0.0f32, -0.5, 0.0, -0.5, 3.0, -0.5, 0.0, -0.5, 0.0]
                    .iter()
                    .cycle()
                    .take(27)
                    .flat_map(|v| v.to_ne_bytes())
                    .collect::<Vec<u8>>(),
            ),
            (
                format!("{}/bias_ee", ns).to_string(),
                [0.0f32; 3]
                    .iter()
                    .flat_map(|v| v.to_ne_bytes())
                    .collect::<Vec<u8>>(),
            ),
        ]
    }

    fn custom_op_types(&self) -> Option<&[&str]> {
        Some(&["isp.ee"])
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
                // MNN ISP min opset - fused isp.ee (single node)
                vec![Proto::node_with_domain(
                    "isp.ee",
                    "isp",
                    &[
                        &self.input_source,
                        &format!("{}/kernel_ee", ns),
                        &format!("{}/bias_ee", ns),
                    ],
                    &[&self.frame_tensor],
                    &[
                        Proto::attribute_ints("kernel_shape", &[3, 3]),
                        Proto::attribute_ints("pads", &[1, 1, 1, 1]),
                        Proto::attribute_ints("strides", &[1, 1]),
                        Proto::attribute_int("group", 3),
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
                // Primitive mode - standard Conv
                vec![Proto::node(
                    "Conv",
                    &[
                        &self.input_source,
                        &format!("{}/kernel_ee", ns),
                        &format!("{}/bias_ee", ns),
                    ],
                    &[&self.frame_tensor],
                    &[
                        Proto::attribute_ints("kernel_shape", &[3, 3]),
                        Proto::attribute_ints("pads", &[1, 1, 1, 1]),
                        Proto::attribute_ints("strides", &[1, 1]),
                        Proto::attribute_int("group", 3),
                    ],
                )]
            }
            BlockOpsetMode::Custom => {
                // Custom mode - custom op
                vec![Proto::node_with_domain(
                    "isp.ee",
                    "isp",
                    &[
                        &self.input_source,
                        &format!("{}/kernel_ee", ns),
                        &format!("{}/bias_ee", ns),
                    ],
                    &[&self.frame_tensor],
                    &[
                        Proto::attribute_ints("kernel_shape", &[3, 3]),
                        Proto::attribute_ints("pads", &[1, 1, 1, 1]),
                        Proto::attribute_ints("strides", &[1, 1]),
                        Proto::attribute_int("group", 3),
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
    fn test_ee_id() {
        let b = EeBlock::new();
        assert_eq!(b.id(), "ee");
    }

    #[test]
    fn test_ee_tensors() {
        let mut b = EeBlock::new();
        b.set_input_source("prev/frame");
        assert_eq!(b.input_tensors(), vec!["prev/frame".to_string()]);
        assert_eq!(b.output_tensors(), vec!["EeBlock/frame".to_string()]);
    }

    #[test]
    fn test_ee_emit_onnx() {
        let mut b = EeBlock::new();
        b.set_input_source("in/frame");
        let nodes = b.nodes();
        // Conv(3x3 unsharp) = 1 node
        assert_eq!(nodes.len(), 1);
    }

    #[test]
    fn test_ee_primitive_emit_onnx() {
        let mut b = EeBlock::new().with_opset_mode(BlockOpsetMode::Primitive);
        b.set_input_source("in/frame");
        let nodes = b.nodes();
        assert_eq!(nodes.len(), 1);
        let s = String::from_utf8_lossy(&nodes[0]);
        assert!(
            !s.contains("isp"),
            "primitive mode should not carry the isp domain"
        );
    }

    #[test]
    fn test_ee_kernel_shape() {
        let b = EeBlock::new();
        let inits = b.extra_input_defaults();
        assert_eq!(inits.len(), 2);
    }

    #[test]
    fn test_ee_has_input_output() {
        let b = EeBlock::new();
        assert!(!b.input_tensors().is_empty());
        assert!(!b.output_tensors().is_empty());
    }

    #[test]
    fn test_ee_tensor_ns() {
        let b = EeBlock::new();
        assert!(!b.tensor_ns().is_empty());
    }
}
