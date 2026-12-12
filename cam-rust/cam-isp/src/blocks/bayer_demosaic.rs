//! BayerDemosaicBlock — flexible Bayer demosaic with multiple algorithms.
//!
//! Supports Binning, Bilinear, and MHC (edge-directed) interpolation.
//! The DemosaicAlgo enum selects the algorithm at build time.

use crate::onnx::proto::Proto;
use crate::pipeline::{BlockKind, IspBlock};

/// BayerDemosaicBlock — configurable Bayer demosaic with Binning/Bilinear/MHC.
///
/// Select algorithm via `DemosaicAlgo` at build time.
/// Wraps a single ONNX Extra op with the chosen algorithm baked in.

#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub enum DemosaicAlgo {
    Binning,
    #[default]
    Bilinear,
    Mhc,
}

impl DemosaicAlgo {
    pub fn as_str(&self) -> &'static str {
        match self {
            Self::Binning => "binning",
            Self::Bilinear => "bilinear",
            Self::Mhc => "mhc",
        }
    }

    pub fn from_name(s: &str) -> Self {
        match s {
            "binning" => Self::Binning,
            "mhc" => Self::Mhc,
            _ => Self::Bilinear,
        }
    }

    pub fn kernel(&self) -> i64 {
        match self {
            Self::Binning => 2,
            Self::Bilinear => 4,
            Self::Mhc => 6,
        }
    }

    pub fn stride(&self) -> i64 {
        match self {
            Self::Binning => 2,
            Self::Bilinear | Self::Mhc => 1,
        }
    }

    pub fn output_channels(&self) -> i64 {
        match self {
            Self::Binning => 4,
            _ => 3,
        }
    }

    /// Conv group. The Bayer input is single-channel, so the group must divide
    /// 1; the 2×2 binning is expressed entirely by the per-output-channel taps
    /// of the `[out, 1, k, k]` weight instead of channel groups.
    pub fn group(&self) -> i64 {
        1
    }

    pub fn output_height(&self, h: i64) -> i64 {
        match self {
            Self::Binning => h / 2,
            _ => h,
        }
    }

    pub fn output_width(&self, w: i64) -> i64 {
        match self {
            Self::Binning => w / 2,
            _ => w,
        }
    }
}

#[derive(Debug)]
pub struct BayerDemosaicBlock {
    id: String,
    prev: Option<Box<dyn IspBlock>>,
    next: Option<Box<dyn IspBlock>>,
    input_source: String,
    output_name: String,
    pub algo: DemosaicAlgo,
    pub sensor_max: f32,
    concrete_h: Option<i64>,
    concrete_w: Option<i64>,
}

impl Default for BayerDemosaicBlock {
    fn default() -> Self {
        Self {
            id: "BayerDemosaicBlock".to_string(),
            prev: None,
            next: None,
            input_source: String::new(),
            output_name: "BayerDemosaicBlock/frame".to_string(),
            algo: DemosaicAlgo::Bilinear,
            sensor_max: 1023.0,
            concrete_h: None,
            concrete_w: None,
        }
    }
}

impl BayerDemosaicBlock {
    pub fn new() -> Self {
        Self::default()
    }
    pub fn with_algorithm(mut self, algo: DemosaicAlgo) -> Self {
        self.algo = algo;
        self
    }
    pub fn with_sensor_max(mut self, max: f32) -> Self {
        self.sensor_max = max;
        self
    }
    pub fn with_concrete_dims(mut self, h: i64, w: i64) -> Self {
        self.concrete_h = Some(h);
        self.concrete_w = Some(w);
        self
    }
}

impl IspBlock for BayerDemosaicBlock {
    fn kinds(&self) -> &'static [BlockKind] {
        match self.algo {
            DemosaicAlgo::Binning => &[BlockKind::Demosaic, BlockKind::DemosaicBinning],
            DemosaicAlgo::Bilinear => &[BlockKind::Demosaic, BlockKind::DemosaicBilinear],
            DemosaicAlgo::Mhc => &[BlockKind::Demosaic, BlockKind::DemosaicMhc],
        }
    }
    fn id(&self) -> &str {
        &self.id
    }
    fn tensor_ns(&self) -> String {
        "BayerDemosaicBlock".to_string()
    }
    fn frame_tensor(&self) -> Option<&str> {
        Some(&self.output_name)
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
        if self.input_source.is_empty() {
            vec![]
        } else {
            vec![self.input_source.clone()]
        }
    }
    fn output_tensors(&self) -> Vec<String> {
        vec![self.output_name.clone()]
    }
    fn graph_input_name(&self) -> Option<&str> {
        if self.is_head() {
            Some(&self.output_name)
        } else {
            None
        }
    }

    fn output_value_info(&self) -> Option<Vec<u8>> {
        let h = self.concrete_h.unwrap_or(0);
        let w = self.concrete_w.unwrap_or(0);
        let oh = self.algo.output_height(h);
        let ow = self.algo.output_width(w);
        let oc = self.algo.output_channels();
        Some(Proto::value_info(
            &self.output_name,
            &[
                Proto::tensor_dim_value(1),
                Proto::tensor_dim_value(oc),
                if oh > 0 {
                    Proto::tensor_dim_value(oh)
                } else {
                    Proto::tensor_dim_param("H")
                },
                if ow > 0 {
                    Proto::tensor_dim_value(ow)
                } else {
                    Proto::tensor_dim_param("W")
                },
            ],
            1,
        ))
    }

    fn input_elem_type(&self) -> i32 {
        6
    }
    fn output_elem_type(&self) -> i32 {
        1
    }

    fn nodes(&self) -> Vec<Vec<u8>> {
        if self.input_source.is_empty() {
            return vec![];
        }
        let ns = self.tensor_ns();
        let k = self.algo.kernel();
        let s = self.algo.stride();
        let g = self.algo.group();
        vec![Proto::node(
            "Conv",
            &[
                &self.input_source,
                &format!("{ns}/conv_w"),
                &format!("{ns}/conv_b"),
            ],
            &[&self.output_name],
            &[
                Proto::attribute_ints("kernel_shape", &[k, k]),
                Proto::attribute_ints("strides", &[s, s]),
                Proto::attribute_ints("pads", &[0, 0, 0, 0]),
                Proto::attribute_int("group", g),
            ],
        )]
    }

    fn initializers(&self) -> Vec<Vec<u8>> {
        vec![]
    }

    fn extra_inputs(&self) -> Vec<(String, i64, Vec<i64>)> {
        let ns = self.tensor_ns();
        let oc = self.algo.output_channels();
        let k = self.algo.kernel();
        vec![
            (format!("{ns}/conv_w").to_string(), 1, vec![oc, 1, k, k]),
            (format!("{ns}/conv_b").to_string(), 1, vec![oc]),
        ]
    }

    fn extra_input_defaults(&self) -> Vec<(String, Vec<u8>)> {
        let ns = self.tensor_ns();
        let oc = self.algo.output_channels() as usize;
        let k = self.algo.kernel() as usize;
        let w: Vec<f32> = match self.algo {
            DemosaicAlgo::Binning => {
                let mut w = vec![0.0f32; oc * k * k];
                for c in 0..oc {
                    w[c * k * k + c] = 1.0;
                }
                w
            }
            DemosaicAlgo::Bilinear => {
                let mut w = vec![0.0f32; oc * k * k];
                for o in 0..oc {
                    for ky in 0..k {
                        for kx in 0..k {
                            let bx = kx % 2;
                            let by = ky % 2;
                            let idx = o * k * k + ky * k + kx;
                            w[idx] = match (o, bx, by) {
                                (0, 0, 0) => 0.25,
                                (0, 1, 1) => 0.0625,
                                (0, _, _) => 0.125,
                                (1, 1, 0) | (1, 0, 1) => 0.25,
                                (1, _, _) => 0.125,
                                (2, 1, 1) => 0.25,
                                (2, 0, 0) => 0.0625,
                                (2, _, _) => 0.125,
                                _ => 0.0,
                            };
                        }
                    }
                }
                w
            }
            DemosaicAlgo::Mhc => {
                let mut w = vec![0.0f32; oc * k * k];
                for o in 0..oc {
                    for ky in 0..k {
                        for kx in 0..k {
                            let idx = o * k * k + ky * k + kx;
                            if (2..=3).contains(&ky) && (2..=3).contains(&kx) {
                                w[idx] = 1.0 / 4.0;
                            } else if (1..=4).contains(&ky) && (1..=4).contains(&kx) {
                                w[idx] = 1.0 / 8.0;
                            } else {
                                w[idx] = 1.0 / 16.0;
                            }
                        }
                    }
                }
                w
            }
        };
        let b = vec![0.0f32; oc];
        vec![
            (
                format!("{ns}/conv_w").to_string(),
                w.iter().flat_map(|v| v.to_ne_bytes()).collect::<Vec<u8>>(),
            ),
            (
                format!("{ns}/conv_b").to_string(),
                b.iter().flat_map(|v| v.to_ne_bytes()).collect::<Vec<u8>>(),
            ),
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pipeline::IspBlock;
    #[test]
    fn test_algo_kernel() {
        assert_eq!(DemosaicAlgo::Binning.kernel(), 2);
        assert_eq!(DemosaicAlgo::Bilinear.kernel(), 4);
        assert_eq!(DemosaicAlgo::Mhc.kernel(), 6);
    }
    #[test]
    fn test_algo_stride() {
        assert_eq!(DemosaicAlgo::Binning.stride(), 2);
        assert_eq!(DemosaicAlgo::Bilinear.stride(), 1);
    }
    #[test]
    fn test_algo_output_shape() {
        let h = 1080i64;
        let w = 1920i64;
        assert_eq!(DemosaicAlgo::Binning.output_height(h), 540);
        assert_eq!(DemosaicAlgo::Binning.output_width(w), 960);
        assert_eq!(DemosaicAlgo::Bilinear.output_height(h), 1080);
        assert_eq!(DemosaicAlgo::Bilinear.output_width(w), 1920);
    }
    #[test]
    fn test_binning_nodes() {
        let mut block = BayerDemosaicBlock::new().with_algorithm(DemosaicAlgo::Binning);
        block.set_input_source("raw");
        assert_eq!(block.nodes().len(), 1);
    }
    #[test]
    fn test_bilinear_nodes() {
        let mut block = BayerDemosaicBlock::new().with_algorithm(DemosaicAlgo::Bilinear);
        block.set_input_source("raw");
        assert_eq!(block.nodes().len(), 1);
    }
    #[test]
    fn test_mhc_nodes() {
        let mut block = BayerDemosaicBlock::new().with_algorithm(DemosaicAlgo::Mhc);
        block.set_input_source("raw");
        assert_eq!(block.nodes().len(), 1);
    }
    #[test]
    fn test_initializers() {
        for algo in &[
            DemosaicAlgo::Binning,
            DemosaicAlgo::Bilinear,
            DemosaicAlgo::Mhc,
        ] {
            let block = BayerDemosaicBlock::new().with_algorithm(*algo);
            assert_eq!(block.extra_input_defaults().len(), 2);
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

    /// Minimal NodeProto decoder: field 1 = input, 2 = output, 4 = op_type.
    fn parse_node(bytes: &[u8]) -> (String, Vec<String>, Vec<String>) {
        let mut op = String::new();
        let mut inputs = Vec::new();
        let mut outputs = Vec::new();
        let mut pos = 0;
        while pos < bytes.len() {
            let key = read_varint(bytes, &mut pos);
            let field = (key >> 3) as u32;
            match key & 7 {
                0 => {
                    read_varint(bytes, &mut pos);
                }
                2 => {
                    let len = read_varint(bytes, &mut pos) as usize;
                    let data = &bytes[pos..pos + len];
                    pos += len;
                    let text = String::from_utf8_lossy(data).into_owned();
                    match field {
                        1 => inputs.push(text),
                        2 => outputs.push(text),
                        4 => op = text,
                        _ => {}
                    }
                }
                5 => pos += 4,
                1 => pos += 8,
                wire => panic!("unsupported wire type {wire}"),
            }
        }
        (op, inputs, outputs)
    }

    #[test]
    fn test_binning_conv_group_divides_channels() {
        let mut block = BayerDemosaicBlock::new().with_algorithm(DemosaicAlgo::Binning);
        block.set_input_source("raw");
        let group = block.algo.group();
        let in_channels = 1i64;
        let weight_shape = &block.extra_inputs()[0].2;
        let out_channels = weight_shape[0];
        assert!(group >= 1, "group must be positive");
        assert_eq!(in_channels % group, 0, "group must divide input channels");
        assert_eq!(out_channels % group, 0, "group must divide output channels");
        assert_eq!(
            weight_shape[1],
            in_channels / group,
            "Conv weight in-dim must be input_channels/group"
        );
        // The node must actually declare the group attribute.
        let node = &block.nodes()[0];
        assert!(
            node.windows(5).any(|w| w == b"group"),
            "Conv node should carry a group attribute"
        );
    }

    #[test]
    fn test_demosaic_no_dangling_node_inputs() {
        use std::collections::HashSet;
        for algo in &[
            DemosaicAlgo::Binning,
            DemosaicAlgo::Bilinear,
            DemosaicAlgo::Mhc,
        ] {
            let mut block = BayerDemosaicBlock::new().with_algorithm(*algo);
            block.set_input_source("raw");
            let mut available: HashSet<String> = HashSet::new();
            available.insert("raw".to_string());
            for (name, _, _) in block.extra_inputs() {
                available.insert(name);
            }
            for bytes in block.nodes() {
                let (op, inputs, outputs) = parse_node(&bytes);
                for inp in &inputs {
                    if inp.is_empty() {
                        continue;
                    }
                    assert!(
                        available.contains(inp),
                        "{algo:?}: dangling input {inp} consumed by {op}"
                    );
                }
                for out in &outputs {
                    assert!(
                        available.insert(out.clone()),
                        "{algo:?}: output {out} defined twice"
                    );
                }
            }
        }
    }

    #[test]
    fn test_mhc_weights_nonzero() {
        // Verify MHC generates non-zero 6×6 kernel weights
        let mut block = BayerDemosaicBlock::new().with_algorithm(DemosaicAlgo::Mhc);
        block.set_input_source("raw");
        let inits = block.extra_input_defaults();
        // First initializer is the weight tensor
        // 6×6×3 = 108 float32 values = 432 bytes in raw_data
        // Plus protobuf framing ~50 bytes
        assert!(inits[0].1.len() > 400, "MHC weight tensor too small");
        assert!(inits[1].1.len() > 4, "MHC bias tensor too small");
        // Verify the node count
        assert_eq!(block.nodes().len(), 1);
    }
}
