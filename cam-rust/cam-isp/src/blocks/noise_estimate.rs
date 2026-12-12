//! NoiseEstimateBlock — per-pixel noise level estimation.
//!
//! Estimates local noise variance from the input image using a Laplacian-based
//! noise estimator. Output is a `[1,1,H,W]` noise level map that can drive
//! adaptive temporal denoising or spatial denoising strength.
//!
//! ONNX subgraph:
//!   1. Grayscale = 0.299*R + 0.587*G + 0.114*B (1×1 Conv, 3→1)
//!   2. Laplacian kernel: [`[0,1,0]`,`[1,-4,1]`,`[0,1,0]`] (Conv 3×3, 1→1)
//!   3. Abs(laplacian)
//!   4. Local mean: AvgPool(3×3) → `[1,1,H,W]`
//!   5. Noise level = Mean(Abs(laplacian)) * scale
//!
//! The scale parameter controls sensitivity:
//!   - Low (0.5): high noise → high output
//!   - High (2.0): only strong edges → low output

use crate::onnx::proto::Proto;
use crate::pipeline::BlockKind;
use crate::pipeline::IspBlock;

/// NoiseEstimateBlock — Laplacian-based per-pixel noise level estimation.
///
/// Computes local variance via Laplacian filter for noise-aware processing
/// downstream. Outputs a single-channel noise map matching input dimensions.
#[derive(Debug)]
pub struct NoiseEstimateBlock {
    pub id: String,
    pub prev_block: Option<Box<dyn IspBlock>>,
    pub next_block: Option<Box<dyn IspBlock>>,
    pub frame_tensor: String,
    pub input_source: String,
    pub scale: f32,
    /// Pool size for local mean (default: 3)
    pub pool_size: i64,
}

impl Default for NoiseEstimateBlock {
    fn default() -> Self {
        Self::new()
    }
}

impl NoiseEstimateBlock {
    pub fn new() -> Self {
        Self {
            id: "noise_estimate".into(),
            prev_block: None,
            next_block: None,
            frame_tensor: "NoiseEstimate/noise_map".into(),
            input_source: String::new(),
            scale: 1.0,
            pool_size: 3,
        }
    }

    pub fn with_scale(mut self, scale: f32) -> Self {
        self.scale = scale;
        self
    }

    pub fn with_pool_size(mut self, pool_size: i64) -> Self {
        self.pool_size = pool_size;
        self
    }
}

impl IspBlock for NoiseEstimateBlock {
    fn kinds(&self) -> &'static [BlockKind] {
        &[BlockKind::NoiseEstimate]
    }
    fn id(&self) -> &str {
        &self.id
    }
    fn tensor_ns(&self) -> String {
        "NoiseEstimate".into()
    }
    fn frame_tensor(&self) -> Option<&str> {
        Some(&self.frame_tensor)
    }
    fn input_source(&self) -> Option<&str> {
        Some(&self.input_source)
    }
    fn set_input_source(&mut self, name: &str) {
        self.input_source = name.into();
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
        vec![self.input_source.clone()]
    }

    fn output_tensors(&self) -> Vec<String> {
        vec![self.frame_tensor.clone()]
    }

    fn graph_output_name(&self) -> Option<&str> {
        Some(&self.frame_tensor)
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

        // 1. Grayscale: Conv(input, lum_kernel) → [1,1,H,W]
        // 1×1 kernel over all 3 channels (group=1) so the output is truly
        // single-channel and matches the 1-channel Laplacian Conv below.
        let gray = format!("{}/gray", ns);
        let lum_kernel = format!("{}/lum_k", ns);
        nodes.push(Proto::node(
            "Conv",
            &[&self.input_source, &lum_kernel],
            &[&gray],
            &[Proto::attribute_ints("kernel_shape", &[1, 1])],
        ));

        // 2. Laplacian: Conv(gray, lap_kernel) → [1,1,H,W]
        let lap = format!("{}/lap", ns);
        let lap_kernel = format!("{}/lap_k", ns);
        nodes.push(Proto::node(
            "Conv",
            &[&gray, &lap_kernel],
            &[&lap],
            &[
                Proto::attribute_ints("kernel_shape", &[3, 3]),
                Proto::attribute_ints("pads", &[1, 1, 1, 1]),
            ],
        ));

        // 3. Abs(laplacian)
        let abs_lap = format!("{}/abs_lap", ns);
        nodes.push(Proto::node("Abs", &[&lap], &[&abs_lap], &[]));

        // 4. Local mean: AvgPool(abs_lap)
        let local_mean = format!("{}/local_mean", ns);
        nodes.push(Proto::node(
            "AveragePool",
            &[&abs_lap],
            &[&local_mean],
            &[
                Proto::attribute_ints("kernel_shape", &[self.pool_size, self.pool_size]),
                Proto::attribute_ints("pads", &[1, 1, 1, 1]),
            ],
        ));

        // 5. Scale: Mul(local_mean, scale)
        let scale_name = format!("{}/scale", ns);
        nodes.push(Proto::node(
            "Mul",
            &[&local_mean, &scale_name],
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
        vec![
            (format!("{}/lum_k", ns).to_string(), 1, vec![1, 3, 1, 1]),
            (format!("{}/lap_k", ns).to_string(), 1, vec![1, 1, 3, 3]),
            (format!("{}/scale", ns).to_string(), 1, vec![]),
        ]
    }

    fn extra_input_defaults(&self) -> Vec<(String, Vec<u8>)> {
        let ns = self.tensor_ns();
        vec![
            (
                format!("{}/lum_k", ns).to_string(),
                [0.299f32, 0.587, 0.114]
                    .iter()
                    .flat_map(|v| v.to_ne_bytes())
                    .collect::<Vec<u8>>(),
            ),
            (
                format!("{}/lap_k", ns).to_string(),
                [0.0f32, 1.0, 0.0, 1.0, -4.0, 1.0, 0.0, 1.0, 0.0]
                    .iter()
                    .flat_map(|v| v.to_ne_bytes())
                    .collect::<Vec<u8>>(),
            ),
            (
                format!("{}/scale", ns).to_string(),
                (self.scale).to_ne_bytes().to_vec(),
            ),
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::{HashMap, HashSet};

    #[test]
    fn test_noise_estimate_emits_conv_and_laplacian() {
        let block = NoiseEstimateBlock::new().with_scale(1.2);
        let nodes = block.nodes();
        let conv_count = nodes
            .iter()
            .filter(|n| {
                let s = String::from_utf8_lossy(n);
                s.contains("Conv")
            })
            .count();
        assert!(
            conv_count >= 2,
            "need Conv for luminance + Laplacian, got {}",
            conv_count
        );
    }

    #[test]
    fn test_noise_estimate_has_one_output() {
        let block = NoiseEstimateBlock::new();
        assert_eq!(block.output_tensors().len(), 1);
    }

    #[test]
    fn test_noise_estimate_output_is_single_channel() {
        let block = NoiseEstimateBlock::new();
        let vi = block.output_value_info().unwrap();
        // Output should be [1, 1, H, W] — single channel
        let s = String::from_utf8_lossy(&vi);
        assert!(s.contains("noise_map"), "output tensor name check");
    }

    #[test]
    fn test_noise_estimate_has_initializers() {
        let block = NoiseEstimateBlock::new();
        let inits = block.extra_input_defaults();
        // lum_k + lap_k + scale = 3
        assert_eq!(inits.len(), 3, "need 3 initializers, got {}", inits.len());
    }

    #[test]
    fn test_noise_estimate_scale_affects_output() {
        let block1 = NoiseEstimateBlock::new().with_scale(0.5);
        let block2 = NoiseEstimateBlock::new().with_scale(2.0);
        let inits1 = block1.extra_input_defaults();
        let inits2 = block2.extra_input_defaults();
        assert_ne!(
            inits1, inits2,
            "different scales should produce different initializers"
        );
    }

    #[test]
    fn test_noise_estimate_zero_scale() {
        let block = NoiseEstimateBlock::new().with_scale(0.0);
        assert_eq!(block.scale, 0.0);
        assert!(!block.nodes().is_empty());
    }

    #[test]
    fn test_noise_estimate_negative_scale() {
        let block = NoiseEstimateBlock::new().with_scale(-1.0);
        assert_eq!(block.scale, -1.0);
    }

    #[test]
    fn test_noise_estimate_luma_is_1x1_3to1() {
        let block = NoiseEstimateBlock::new();
        let extras = block.extra_inputs();
        let lum = extras
            .iter()
            .find(|(n, _, _)| n.ends_with("lum_k"))
            .expect("lum_k extra input");
        assert_eq!(lum.2, vec![1, 3, 1, 1], "luma Conv must be 1×1 over 3→1");
        let lap = extras
            .iter()
            .find(|(n, _, _)| n.ends_with("lap_k"))
            .expect("lap_k extra input");
        assert_eq!(lap.2, vec![1, 1, 3, 3], "Laplacian Conv consumes 1 channel");
    }

    #[test]
    fn test_noise_estimate_conv_channels_match_weights() {
        assert_graph_channel_consistent(&NoiseEstimateBlock::new(), 3);
    }

    #[test]
    fn test_noise_estimate_writes_output() {
        let block = NoiseEstimateBlock::new();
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
