//! # PyramidBlock — 2× Box-Average Downscale (GPU deshake pre-processing)
//!
//! Generates a single Conv(2×2, stride=2) whose per-channel weight averages the
//! 2×2 input window (each tap 0.25), halving H and W.
//! IspChainFusion detects this and fuses into `isp.pyramid` Extra op.
//!
//! This reduces the luminance map resolution for the block-matching search
//! in the DeshakeEngine, enabling faster motion estimation.

use crate::onnx::proto::Proto;
use crate::pipeline::BlockKind;
use crate::pipeline::IspBlock;

#[derive(Debug)]
pub struct PyramidBlock {
    pub id: String,
    pub prev: Option<Box<dyn IspBlock>>,
    pub next: Option<Box<dyn IspBlock>>,
    pub frame_tensor: String,
    pub input_source: String,
}

impl Default for PyramidBlock {
    fn default() -> Self {
        Self::new()
    }
}

impl PyramidBlock {
    pub fn new() -> Self {
        Self {
            id: "pyramid".into(),
            prev: None,
            next: None,
            frame_tensor: "PyramidBlock/frame".into(),
            input_source: String::new(),
        }
    }
}

impl IspBlock for PyramidBlock {
    fn kinds(&self) -> &'static [BlockKind] {
        &[BlockKind::Pyramid]
    }
    fn id(&self) -> &str {
        &self.id
    }
    fn tensor_ns(&self) -> String {
        "PyramidBlock".to_string()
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
        // Same channels as input; H and W are halved by the stride-2 Conv.
        Some(Proto::value_info(
            &self.frame_tensor,
            &[
                Proto::tensor_dim_value(1),
                Proto::tensor_dim_value(3),
                Proto::tensor_dim_param("H2"),
                Proto::tensor_dim_param("W2"),
            ],
            1,
        ))
    }
    fn is_tail(&self) -> bool {
        true
    }

    /// Conv(2×2, stride=2, oc=ic=3) with a per-channel 2×2 box-average weight.
    fn nodes(&self) -> Vec<Vec<u8>> {
        let ns = self.tensor_ns();
        vec![Proto::node(
            "Conv",
            &[&self.input_source, &format!("{}/weight", ns)],
            &[&self.frame_tensor],
            &[
                Proto::attribute_ints("kernel_shape", &[2, 2]),
                Proto::attribute_ints("strides", &[2, 2]),
                Proto::attribute_ints("pads", &[0, 0, 0, 0]),
                Proto::attribute_int("group", 1),
            ],
        )]
    }

    fn initializers(&self) -> Vec<Vec<u8>> {
        vec![]
    }

    fn extra_inputs(&self) -> Vec<(String, i64, Vec<i64>)> {
        let ns = self.tensor_ns();
        vec![(format!("{}/weight", ns).to_string(), 1, vec![3, 3, 2, 2])]
    }

    fn extra_input_defaults(&self) -> Vec<(String, Vec<u8>)> {
        let ns = self.tensor_ns();
        let mut w = [0.0f32; 3 * 3 * 2 * 2];
        for oc in 0..3 {
            // Depthwise 2×2 box filter: average the matching input channel.
            for ky in 0..2 {
                for kx in 0..2 {
                    w[oc * 3 * 2 * 2 + oc * 2 * 2 + ky * 2 + kx] = 0.25;
                }
            }
        }
        vec![(
            format!("{}/weight", ns).to_string(),
            w.iter().flat_map(|v| v.to_ne_bytes()).collect::<Vec<u8>>(),
        )]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn weight_values(block: &PyramidBlock) -> Vec<f32> {
        let (_, bytes) = &block.extra_input_defaults()[0];
        bytes
            .chunks_exact(4)
            .map(|c| f32::from_ne_bytes([c[0], c[1], c[2], c[3]]))
            .collect()
    }

    /// Verify the weight is a per-channel 2×2 box filter, not a single tap.
    #[test]
    fn test_pyramid_box_average_weights() {
        let block = PyramidBlock::new();
        let inits = block.extra_input_defaults();
        assert_eq!(inits.len(), 1, "should have 1 initializer (weight)");
        let w = weight_values(&block);
        assert_eq!(w.len(), 3 * 3 * 2 * 2);
        for oc in 0..3 {
            for ic in 0..3 {
                for ky in 0..2 {
                    for kx in 0..2 {
                        let idx = oc * 3 * 2 * 2 + ic * 2 * 2 + ky * 2 + kx;
                        let expected = if ic == oc { 0.25 } else { 0.0 };
                        assert_eq!(w[idx], expected, "weight[{oc}][{ic}][{ky}][{kx}]");
                    }
                }
            }
        }
    }

    fn read_varint(buf: &[u8], pos: &mut usize) -> u64 {
        let mut value = 0u64;
        let mut shift = 0;
        loop {
            let byte = buf[*pos];
            *pos += 1;
            value |= u64::from(byte & 0x7f) << shift;
            if byte & 0x80 == 0 {
                return value;
            }
            shift += 7;
        }
    }

    /// Decode NodeProto attributes into (name, ints) pairs.
    fn parse_attrs(node: &[u8]) -> Vec<(String, Vec<i64>)> {
        let mut attrs = Vec::new();
        let mut pos = 0;
        while pos < node.len() {
            let key = read_varint(node, &mut pos);
            let field = (key >> 3) as u32;
            match key & 7 {
                0 => {
                    read_varint(node, &mut pos);
                }
                2 => {
                    let len = read_varint(node, &mut pos) as usize;
                    let data = &node[pos..pos + len];
                    pos += len;
                    if field != 5 {
                        continue;
                    }
                    let mut name = String::new();
                    let mut ints = Vec::new();
                    let mut p = 0;
                    while p < data.len() {
                        let k = read_varint(data, &mut p);
                        let f = (k >> 3) as u32;
                        match k & 7 {
                            0 => {
                                let v = read_varint(data, &mut p) as i64;
                                if f == 3 || f == 8 {
                                    ints.push(v);
                                }
                            }
                            2 => {
                                let l = read_varint(data, &mut p) as usize;
                                let d = &data[p..p + l];
                                p += l;
                                if f == 1 {
                                    name = String::from_utf8_lossy(d).into_owned();
                                } else if f == 8 {
                                    let mut q = 0;
                                    while q < d.len() {
                                        ints.push(read_varint(d, &mut q) as i64);
                                    }
                                }
                            }
                            5 => p += 4,
                            1 => p += 8,
                            wire => panic!("unsupported wire type {wire}"),
                        }
                    }
                    attrs.push((name, ints));
                }
                5 => pos += 4,
                1 => pos += 8,
                wire => panic!("unsupported wire type {wire}"),
            }
        }
        attrs
    }

    fn attr_ints(attrs: &[(String, Vec<i64>)], name: &str) -> Vec<i64> {
        attrs
            .iter()
            .find(|(n, _)| n == name)
            .map(|(_, v)| v.clone())
            .unwrap_or_else(|| panic!("missing attribute {name}"))
    }

    /// Verify the Conv actually downsamples: strides must be [2, 2].
    #[test]
    fn test_pyramid_conv_has_stride_2() {
        let block = PyramidBlock::new();
        let attrs = parse_attrs(&block.nodes()[0]);
        assert_eq!(attr_ints(&attrs, "strides"), vec![2, 2]);
        assert_eq!(attr_ints(&attrs, "kernel_shape"), vec![2, 2]);
        assert_eq!(attr_ints(&attrs, "group"), vec![1]);
    }

    /// Decode NodeProto input names (field 1).
    fn node_inputs(node: &[u8]) -> Vec<String> {
        let mut inputs = Vec::new();
        let mut pos = 0;
        while pos < node.len() {
            let key = read_varint(node, &mut pos);
            let field = (key >> 3) as u32;
            match key & 7 {
                0 => {
                    read_varint(node, &mut pos);
                }
                2 => {
                    let len = read_varint(node, &mut pos) as usize;
                    let data = &node[pos..pos + len];
                    pos += len;
                    if field == 1 {
                        inputs.push(String::from_utf8_lossy(data).into_owned());
                    }
                }
                5 => pos += 4,
                1 => pos += 8,
                wire => panic!("unsupported wire type {wire}"),
            }
        }
        inputs
    }

    /// Every Conv input must be supplied by the block (input source or weight).
    #[test]
    fn test_pyramid_no_dangling_node_inputs() {
        use std::collections::HashSet;
        let mut block = PyramidBlock::new();
        block.set_input_source("PyramidBlock/in");
        let mut available: HashSet<String> = HashSet::new();
        available.insert(block.input_source.clone());
        for (name, _, _) in block.extra_inputs() {
            available.insert(name);
        }
        for bytes in block.nodes() {
            for inp in node_inputs(&bytes) {
                if inp.is_empty() {
                    continue;
                }
                assert!(available.contains(&inp), "dangling input {inp}");
            }
        }
    }

    /// Verify output shape keeps channels `[1, 3, H2, W2]`.
    #[test]
    fn test_pyramid_output_shape() {
        let block = PyramidBlock::new();
        let ovi = block
            .output_value_info()
            .expect("should have output value info");
        assert!(ovi.len() > 10, "output value info should be non-trivial");
        let dim_param_count = ovi.iter().filter(|&&b| b == 0x0a).count();
        assert!(dim_param_count >= 2, "should have at least 2 dim params");
    }

    /// Verify ONNX node is Conv.
    #[test]
    fn test_pyramid_onnx_structure() {
        let block = PyramidBlock::new();
        let nodes = block.nodes();
        assert_eq!(nodes.len(), 1, "should have 1 Conv node");
        let node_str = String::from_utf8_lossy(&nodes[0]);
        assert!(node_str.contains("Conv"), "node should be Conv");
    }

    /// Verify Grayscale→Pyramid composition produces valid ONNX.
    #[test]
    fn test_pyramid_compose_onnx() {
        use crate::blocks::GrayscaleBlock;
        use crate::pipeline::GraphComposer;
        let mut gs = GrayscaleBlock::new();
        let pyr = PyramidBlock::new();
        gs.set_input_source("input");
        let pipeline: Vec<&dyn IspBlock> = vec![&gs as &dyn IspBlock, &pyr as &dyn IspBlock];
        let onnx = GraphComposer::compose_from_vec(&pipeline, &[], 21);
        assert!(onnx.is_ok(), "ONNX composition should succeed");
        let bytes = onnx.unwrap();
        assert!(bytes.len() > 200, "ONNX protobuf should be non-trivial");
        let s = String::from_utf8_lossy(&bytes);
        assert!(s.contains("Conv"), "ONNX should contain Conv nodes");
        assert!(
            s.contains("GrayscaleBlock"),
            "should contain grayscale tensor"
        );
        assert!(s.contains("PyramidBlock"), "should contain pyramid tensor");
    }

    #[test]
    fn test_pyramid_has_input_output() {
        let p = PyramidBlock::new();
        assert!(!p.input_tensors().is_empty());
        assert!(!p.output_tensors().is_empty());
    }

    #[test]
    fn test_pyramid_tensor_ns() {
        let p = PyramidBlock::new();
        assert!(!p.tensor_ns().is_empty());
    }
}
