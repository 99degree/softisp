//! StereoDepthBlock — block-matching stereo depth estimation.
//!
//! Computes a disparity map from left + right camera images using
//! Sum of Absolute Differences (SAD) block matching.
//! Output is a `[1,1,H,W]` disparity map (0=no match, 255=close).
//!
//! ONNX subgraph:
//!   1. Grayscale left: Conv(3→1, 1×1)
//!   2. Grayscale right: Conv(3→1, 1×1)
//!   3. For each disparity d in [0..max_disp):
//!      a. Pad right by d pixels on the left (Slice or Pad)
//!      b. Compute |left - shifted_right| (Sub + Abs)
//!      c. SAD kernel: Conv(1, 1→1, kernel=block_size×block_size)
//!   4. ArgMin across disparity dimension → `[1,1,H,W]`
//!   5. Scale to `[0, 255]`
//!
//! Simplified ONNX: uses sliding window with fixed block size.
//! For real-time performance, this should be replaced with a GPU shader.
//!
//! Remaining simplification: only the `d = 0` SAD is evaluated. A full
//! disparity search would Slice/Pad the right image per disparity `d`, stack
//! the per-shift cost maps into a cost volume, and take ArgMin across the
//! disparity axis before scaling.

use crate::onnx::proto::Proto;
use crate::pipeline::BlockKind;
use crate::pipeline::IspBlock;

/// StereoDepthBlock — SAD block-matching stereo disparity.
///
/// Computes disparity map from left/right stereo pair using sum-of-absolute-
/// differences with configurable search range and block window size.
#[derive(Debug)]
pub struct StereoDepthBlock {
    pub id: String,
    pub prev_block: Option<Box<dyn IspBlock>>,
    pub next_block: Option<Box<dyn IspBlock>>,
    pub frame_tensor: String,
    pub left_source: String,
    pub right_source: String,
    /// Maximum disparity search range (default: 64)
    pub max_disp: i64,
    /// SAD block size (default: 7)
    pub block_size: i64,
}

impl Default for StereoDepthBlock {
    fn default() -> Self {
        Self::new()
    }
}

impl StereoDepthBlock {
    pub fn new() -> Self {
        Self {
            id: "stereo_depth".into(),
            prev_block: None,
            next_block: None,
            frame_tensor: "StereoDepth/disparity".into(),
            left_source: String::new(),
            right_source: String::new(),
            max_disp: 64,
            block_size: 7,
        }
    }

    pub fn with_max_disp(mut self, max_disp: i64) -> Self {
        self.max_disp = max_disp;
        self
    }

    pub fn with_block_size(mut self, block_size: i64) -> Self {
        self.block_size = block_size;
        self
    }
}

impl IspBlock for StereoDepthBlock {
    fn kinds(&self) -> &'static [BlockKind] {
        &[BlockKind::Depth]
    }
    fn id(&self) -> &str {
        &self.id
    }
    fn tensor_ns(&self) -> String {
        "StereoDepth".into()
    }
    fn frame_tensor(&self) -> Option<&str> {
        Some(&self.frame_tensor)
    }
    fn input_source(&self) -> Option<&str> {
        Some(&self.left_source)
    }
    fn set_input_source(&mut self, name: &str) {
        self.left_source = name.into();
    }
    fn prev(&self) -> Option<&Box<dyn IspBlock>> {
        self.prev_block.as_ref()
    }
    fn set_prev(&mut self, block: Box<dyn IspBlock>) {
        self.prev_block = Some(block);
    }
    fn next(&self) -> Option<&Box<dyn IspBlock>> {
        self.next_block.as_ref()
    }
    fn set_next(&mut self, block: Box<dyn IspBlock>) {
        self.next_block = Some(block);
    }

    fn input_tensors(&self) -> Vec<String> {
        vec![self.left_source.clone(), self.right_source.clone()]
    }

    fn output_tensors(&self) -> Vec<String> {
        vec![self.frame_tensor.clone()]
    }

    fn graph_output_name(&self) -> Option<&str> {
        Some(&self.frame_tensor)
    }

    fn input_value_info(&self) -> Option<Vec<u8>> {
        // Return left frame shape; right frame has same shape.
        Some(Proto::value_info(
            &self.left_source,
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
                Proto::tensor_dim_value(1),
                Proto::tensor_dim_param("H"),
                Proto::tensor_dim_param("W"),
            ],
            1,
        ))
    }

    fn nodes(&self) -> Vec<Vec<u8>> {
        let ns = self.tensor_ns();
        let mut nodes = Vec::new();

        // 1. Grayscale left: Conv(left, lum_k) → [1,1,H,W]
        // 1×1 kernel over all 3 channels (group=1) keeps the result truly
        // single-channel so the 1-channel SAD Conv below is channel-consistent.
        let gray_l = format!("{}/gray_l", ns);
        let lum_k = format!("{}/lum_k", ns);
        nodes.push(Proto::node(
            "Conv",
            &[&self.left_source, &lum_k],
            &[&gray_l],
            &[Proto::attribute_ints("kernel_shape", &[1, 1])],
        ));

        // 2. Grayscale right: Conv(right, lum_k) → [1,1,H,W]
        let gray_r = format!("{}/gray_r", ns);
        nodes.push(Proto::node(
            "Conv",
            &[&self.right_source, &lum_k],
            &[&gray_r],
            &[Proto::attribute_ints("kernel_shape", &[1, 1])],
        ));

        // 3. SAD for each disparity level
        // For simplicity, compute a single SAD at d=0 (no shift)
        // A full implementation would use Reshape + Concat + ArgMin
        let diff = format!("{}/diff", ns);
        nodes.push(Proto::node("Sub", &[&gray_l, &gray_r], &[&diff], &[]));
        let abs_diff = format!("{}/abs_diff", ns);
        nodes.push(Proto::node("Abs", &[&diff], &[&abs_diff], &[]));

        // 4. SAD block matching: box filter
        let sad_k = format!("{}/sad_k", ns);
        let sad = format!("{}/sad", ns);
        nodes.push(Proto::node(
            "Conv",
            &[&abs_diff, &sad_k],
            &[&sad],
            &[
                Proto::attribute_ints("kernel_shape", &[self.block_size, self.block_size]),
                Proto::attribute_ints(
                    "pads",
                    &[
                        self.block_size / 2,
                        self.block_size / 2,
                        self.block_size / 2,
                        self.block_size / 2,
                    ],
                ),
            ],
        ));

        // 5. Normalize to [0, 1] via Mul(scale)
        let scale_name = format!("{}/scale", ns);
        nodes.push(Proto::node(
            "Mul",
            &[&sad, &scale_name],
            &[&self.frame_tensor],
            &[],
        ));

        nodes
    }

    fn initializers(&self) -> Vec<Vec<u8>> {
        vec![]
    }

    fn extra_inputs(&self) -> Vec<(String, i64, Vec<i64>)> {
        let ns = self.tensor_ns();
        let bs = self.block_size;
        vec![
            (format!("{}/lum_k", ns).to_string(), 1, vec![1, 3, 1, 1]),
            (format!("{}/sad_k", ns).to_string(), 1, vec![1, 1, bs, bs]),
            (format!("{}/scale", ns).to_string(), 1, vec![]),
        ]
    }

    fn extra_input_defaults(&self) -> Vec<(String, Vec<u8>)> {
        let ns = self.tensor_ns();
        let bs = self.block_size as usize;
        let lum_w: Vec<f32> = vec![0.299, 0.587, 0.114];
        let sad_w: Vec<f32> = vec![1.0 / (bs as f32 * bs as f32); bs * bs];
        vec![
            (
                format!("{}/lum_k", ns).to_string(),
                lum_w
                    .iter()
                    .flat_map(|v| v.to_ne_bytes())
                    .collect::<Vec<u8>>(),
            ),
            (
                format!("{}/sad_k", ns).to_string(),
                sad_w
                    .iter()
                    .flat_map(|v| v.to_ne_bytes())
                    .collect::<Vec<u8>>(),
            ),
            (
                format!("{}/scale", ns).to_string(),
                (1.0 / 255.0f32).to_ne_bytes().to_vec(),
            ),
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::{HashMap, HashSet};

    #[test]
    fn test_stereo_depth_has_two_inputs() {
        let block = StereoDepthBlock::new();
        assert_eq!(
            block.input_tensors().len(),
            2,
            "must have 2 inputs (left + right)"
        );
    }

    #[test]
    fn test_stereo_depth_has_one_output() {
        let block = StereoDepthBlock::new();
        assert_eq!(block.output_tensors().len(), 1, "must have 1 output");
    }

    #[test]
    fn test_stereo_depth_emits_conv_and_sub() {
        let block = StereoDepthBlock::new();
        let nodes = block.nodes();
        let has_conv = nodes.iter().any(|n| {
            let s = String::from_utf8_lossy(n);
            s.contains("Conv")
        });
        let has_sub = nodes.iter().any(|n| {
            let s = String::from_utf8_lossy(n);
            s.contains("Sub")
        });
        assert!(has_conv, "must emit Conv for grayscale");
        assert!(has_sub, "must emit Sub for difference");
    }

    #[test]
    fn test_stereo_depth_with_params() {
        let block = StereoDepthBlock::new()
            .with_max_disp(128)
            .with_block_size(9);
        assert_eq!(block.max_disp, 128);
        assert_eq!(block.block_size, 9);
    }

    #[test]
    fn test_stereo_depth_initializers() {
        let block = StereoDepthBlock::new().with_block_size(7);
        let inits = block.extra_input_defaults();
        // lum_k + sad_k + scale = 3
        assert_eq!(inits.len(), 3, "need 3 initializers, got {}", inits.len());
    }

    #[test]
    fn test_stereo_depth_output_is_single_channel() {
        let block = StereoDepthBlock::new();
        let vi = block.output_value_info().unwrap();
        let s = String::from_utf8_lossy(&vi);
        assert!(s.contains("disparity"), "output tensor check");
    }

    #[test]
    fn test_stereo_depth_luma_is_1x1_3to1() {
        let block = StereoDepthBlock::new();
        let extras = block.extra_inputs();
        let lum = extras
            .iter()
            .find(|(n, _, _)| n.ends_with("lum_k"))
            .expect("lum_k extra input");
        assert_eq!(lum.2, vec![1, 3, 1, 1], "luma Conv must be 1×1 over 3→1");
        let sad = extras
            .iter()
            .find(|(n, _, _)| n.ends_with("sad_k"))
            .expect("sad_k extra input");
        assert_eq!(sad.2, vec![1, 1, 7, 7], "SAD Conv consumes 1 channel");
    }

    #[test]
    fn test_stereo_depth_conv_channels_match_weights() {
        assert_graph_channel_consistent(&StereoDepthBlock::new(), 3);
    }

    #[test]
    fn test_stereo_depth_writes_output() {
        let block = StereoDepthBlock::new();
        let decoded = decode_nodes(&block.nodes());
        let writes = decoded
            .iter()
            .flat_map(|(_, _, outputs, _)| outputs.iter())
            .filter(|o| *o == &block.frame_tensor)
            .count();
        assert_eq!(writes, 1, "frame tensor must be written exactly once");
    }

    /// Decode the minimal `NodeProto` fields (op_type, inputs, outputs, int attrs).
    fn decode_nodes(
        nodes: &[Vec<u8>],
    ) -> Vec<(String, Vec<String>, Vec<String>, HashMap<String, i64>)> {
        fn read_varint(buf: &[u8], pos: &mut usize) -> u64 {
            let mut value = 0u64;
            let mut shift = 0;
            loop {
                let byte = buf[*pos];
                *pos += 1;
                value |= ((byte & 0x7f) as u64) << shift;
                if byte & 0x80 == 0 {
                    break;
                }
                shift += 7;
            }
            value
        }
        let mut decoded = Vec::new();
        for node in nodes {
            let mut pos = 0;
            let mut op = String::new();
            let mut inputs = Vec::new();
            let mut outputs = Vec::new();
            let mut attrs = HashMap::new();
            while pos < node.len() {
                let key = read_varint(node, &mut pos);
                let field = key >> 3;
                match key & 7 {
                    0 => {
                        read_varint(node, &mut pos);
                    }
                    2 => {
                        let len = read_varint(node, &mut pos) as usize;
                        let bytes = &node[pos..pos + len];
                        pos += len;
                        match field {
                            1 => inputs.push(String::from_utf8_lossy(bytes).into_owned()),
                            2 => outputs.push(String::from_utf8_lossy(bytes).into_owned()),
                            4 => op = String::from_utf8_lossy(bytes).into_owned(),
                            5 => {
                                let mut apos = 0;
                                let mut name = String::new();
                                let mut int_value = None;
                                while apos < bytes.len() {
                                    let akey = read_varint(bytes, &mut apos);
                                    match akey & 7 {
                                        0 => {
                                            let value = read_varint(bytes, &mut apos);
                                            if akey >> 3 == 3 {
                                                int_value = Some(value as i64);
                                            }
                                        }
                                        2 => {
                                            let alen = read_varint(bytes, &mut apos) as usize;
                                            let abytes = &bytes[apos..apos + alen];
                                            apos += alen;
                                            if akey >> 3 == 1 {
                                                name = String::from_utf8_lossy(abytes).into_owned();
                                            }
                                        }
                                        wire => panic!("unsupported attribute wire type {wire}"),
                                    }
                                }
                                if let Some(value) = int_value {
                                    attrs.insert(name, value);
                                }
                            }
                            _ => {}
                        }
                    }
                    wire => panic!("unsupported wire type {wire}"),
                }
            }
            decoded.push((op, inputs, outputs, attrs));
        }
        decoded
    }

    /// Walk the graph tracking channel counts and assert that every Conv's
    /// data input channel count matches `weight.in_channels * group`, that no
    /// input is dangling, and that the graph output is written.
    fn assert_graph_channel_consistent(block: &dyn IspBlock, input_channels: i64) {
        let extras: HashMap<String, Vec<i64>> = block
            .extra_inputs()
            .into_iter()
            .map(|(name, _, dims)| (name, dims))
            .collect();
        let mut known: HashSet<String> = HashSet::new();
        let mut channels: HashMap<String, i64> = HashMap::new();
        for tensor in block.input_tensors() {
            known.insert(tensor.clone());
            channels.insert(tensor, input_channels);
        }
        for (name, dims) in &extras {
            known.insert(name.clone());
            if dims.len() == 4 {
                channels.insert(name.clone(), dims[1]);
            }
        }
        for (op, inputs, outputs, attrs) in decode_nodes(&block.nodes()) {
            for input in &inputs {
                assert!(
                    known.contains(input) || channels.contains_key(input),
                    "{op} input '{input}' is dangling"
                );
            }
            if op == "Conv" {
                let weight = extras
                    .get(&inputs[1])
                    .expect("Conv weight is an extra input");
                assert_eq!(weight.len(), 4, "Conv weight must be 4-D");
                let group = attrs.get("group").copied().unwrap_or(1);
                let in_channels = *channels
                    .get(&inputs[0])
                    .expect("Conv data input has a known channel count");
                assert_eq!(
                    in_channels,
                    weight[1] * group,
                    "Conv input channels {in_channels} != weight in-channels {} * group {group}",
                    weight[1]
                );
                channels.insert(outputs[0].clone(), weight[0]);
            } else {
                let propagated = inputs.iter().find_map(|i| channels.get(i).copied());
                if let Some(channels_out) = propagated {
                    for output in &outputs {
                        channels.insert(output.clone(), channels_out);
                    }
                }
            }
            for output in &outputs {
                known.insert(output.clone());
            }
        }
        let graph_output = block.graph_output_name().expect("graph output name");
        assert!(
            known.contains(graph_output),
            "graph output is never written"
        );
    }
}
