//! HdrDebayerBlock — HDR-specific debayer from multi-exposure raw.
//!
//! Combines multiple exposures (short + long) into a single HDR Bayer frame
//! before standard demosaicing. Useful for HDR capture where the sensor
//! outputs interleaved short/long exposures.
//!
//! Algorithm:
//!   1. Split interleaved input into individual exposure frames
//!   2. Apply exposure weighting (short: gain up, long: clip highlights)
//!   3. Merge weighted exposures via per-pixel max or weighted average
//!   4. Output: merged Bayer frame in [1, 1, H, W]
//!
//! The `exposure_ratio` parameter controls the gain relationship between
//! short and long exposures (e.g., 4.0 means 2 stops difference).

use crate::onnx::proto::Proto;
use crate::pipeline::BlockKind;
use crate::pipeline::IspBlock;

/// HdrDebayerBlock — multi-exposure HDR Bayer merge.
///
/// Combines short and long exposures into a single HDR raw frame.
#[derive(Debug)]
pub struct HdrDebayerBlock {
    pub id: String,
    pub prev_block: Option<Box<dyn IspBlock>>,
    pub next_block: Option<Box<dyn IspBlock>>,
    pub frame_tensor: String,
    pub input_source: String,
    /// Exposure ratio between short and long (e.g., 4.0 = 2 stops). Default: 4.0.
    pub exposure_ratio: f32,
    /// Merge mode: 0=weighted average, 1=adaptive max. Default: 0.
    pub merge_mode: u8,
}

impl Default for HdrDebayerBlock {
    fn default() -> Self {
        Self::new()
    }
}

impl HdrDebayerBlock {
    pub fn new() -> Self {
        Self {
            id: "hdr_debayer".into(),
            prev_block: None,
            next_block: None,
            frame_tensor: "HdrDebayerBlock/frame".into(),
            input_source: String::new(),
            exposure_ratio: 4.0,
            merge_mode: 0,
        }
    }

    pub fn with_exposure_ratio(mut self, ratio: f32) -> Self {
        self.exposure_ratio = ratio;
        self
    }

    pub fn with_merge_mode(mut self, mode: u8) -> Self {
        self.merge_mode = mode;
        self
    }
}

impl IspBlock for HdrDebayerBlock {
    fn kinds(&self) -> &'static [BlockKind] {
        &[BlockKind::Demosaic]
    }
    fn id(&self) -> &str {
        &self.id
    }
    fn tensor_ns(&self) -> String {
        "HdrDebayer".into()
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
        // Input: interleaved [1, 2, H, W] (short + long stacked in channel dim)
        Some(Proto::value_info(
            &self.input_source,
            &[
                Proto::tensor_dim_value(1),
                Proto::tensor_dim_value(2),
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

        // Split channels: short = input[0], long = input[1]
        let short = format!("{}/short", ns);
        let long = format!("{}/long", ns);

        // Split the 2-channel input into its two exposures along axis=1.
        // Opset 13+ Split needs either the `split` input or `num_outputs`.
        nodes.push(Proto::node(
            "Split",
            &[&self.input_source],
            &[&short, &long],
            &[
                Proto::attribute_int("axis", 1),
                Proto::attribute_int("num_outputs", 2),
            ],
        ));

        // Gain up the short exposure
        let gain = format!("{}/gain", ns);
        let short_gained = format!("{}/short_gained", ns);
        nodes.push(Proto::node("Mul", &[&short, &gain], &[&short_gained], &[]));

        if self.merge_mode == 0 {
            // Weighted average: (short_gained + long) / 2
            let sum = format!("{}/sum", ns);
            let two = format!("{}/two", ns);
            nodes.push(Proto::node("Add", &[&short_gained, &long], &[&sum], &[]));
            nodes.push(Proto::node(
                "Div",
                &[&sum, &two],
                &[&self.frame_tensor],
                &[],
            ));
        } else {
            // Adaptive max: max(short_gained, long)
            nodes.push(Proto::node(
                "Max",
                &[&short_gained, &long],
                &[&self.frame_tensor],
                &[],
            ));
        }

        nodes
    }

    fn initializers(&self) -> Vec<Vec<u8>> {
        vec![]
    }

    fn extra_inputs(&self) -> Vec<(String, i64, Vec<i64>)> {
        let ns = self.tensor_ns();
        vec![
            (format!("{}/gain", ns).to_string(), 1, vec![]),
            (format!("{}/two", ns).to_string(), 1, vec![]),
        ]
    }

    fn extra_input_defaults(&self) -> Vec<(String, Vec<u8>)> {
        let ns = self.tensor_ns();
        vec![
            (
                format!("{}/gain", ns).to_string(),
                (self.exposure_ratio).to_ne_bytes().to_vec(),
            ),
            (
                format!("{}/two", ns).to_string(),
                (2.0f32).to_ne_bytes().to_vec(),
            ),
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_hdr_debayer_id() {
        assert_eq!(HdrDebayerBlock::new().id(), "hdr_debayer");
    }

    #[test]
    fn test_hdr_debayer_with_ratio() {
        let b = HdrDebayerBlock::new().with_exposure_ratio(8.0);
        assert_eq!(b.exposure_ratio, 8.0);
    }

    #[test]
    fn test_hdr_debayer_mode() {
        let b = HdrDebayerBlock::new().with_merge_mode(1);
        assert_eq!(b.merge_mode, 1);
    }

    #[test]
    fn test_hdr_debayer_emit_onnx() {
        let b = HdrDebayerBlock::new();
        let nodes = b.nodes();
        // Split + Mul + Add + Div = 4 nodes
        assert!(nodes.len() >= 4, "need >= 4 nodes, got {}", nodes.len());
    }

    #[test]
    fn test_hdr_debayer_max_mode() {
        let b = HdrDebayerBlock::new().with_merge_mode(1);
        let nodes = b.nodes();
        // Split + Mul + Max = 3 nodes
        assert!(
            nodes.len() >= 3,
            "max mode needs >= 3 nodes, got {}",
            nodes.len()
        );
    }

    #[test]
    fn test_hdr_debayer_has_input_output() {
        let b = HdrDebayerBlock::new();
        assert_eq!(b.input_tensors().len(), 1);
        assert_eq!(b.output_tensors().len(), 1);
    }

    #[test]
    fn test_hdr_debayer_tensor_ns() {
        let b = HdrDebayerBlock::new();
        assert_eq!(b.tensor_ns(), "HdrDebayer");
    }

    #[test]
    fn test_hdr_debayer_extra_inputs() {
        let b = HdrDebayerBlock::new();
        let extras = b.extra_inputs();
        assert_eq!(extras.len(), 2, "should have gain + zero extra inputs");
    }

    // ── Narrow graph-consistency tests ──
    //
    // These decode the emitted ONNX protobuf directly so the declared
    // value_info shapes are checked against what the nodes actually consume,
    // not against a hard-coded copy of the shape.

    enum Field<'a> {
        Varint(u64),
        Bytes(&'a [u8]),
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

    fn parse_fields(bytes: &[u8]) -> Vec<(u32, Field<'_>)> {
        let mut fields = Vec::new();
        let mut pos = 0;
        while pos < bytes.len() {
            let key = read_varint(bytes, &mut pos);
            let number = (key >> 3) as u32;
            match key & 7 {
                0 => fields.push((number, Field::Varint(read_varint(bytes, &mut pos)))),
                2 => {
                    let len = read_varint(bytes, &mut pos) as usize;
                    fields.push((number, Field::Bytes(&bytes[pos..pos + len])));
                    pos += len;
                }
                5 => pos += 4,
                1 => pos += 8,
                wire => panic!("unsupported wire type {wire}"),
            }
        }
        fields
    }

    struct ParsedNode {
        op: String,
        inputs: Vec<String>,
        outputs: Vec<String>,
        attrs: Vec<(String, i64)>,
    }

    fn parse_node(bytes: &[u8]) -> ParsedNode {
        let mut node = ParsedNode {
            op: String::new(),
            inputs: Vec::new(),
            outputs: Vec::new(),
            attrs: Vec::new(),
        };
        for (number, field) in parse_fields(bytes) {
            let Field::Bytes(data) = field else { continue };
            match number {
                1 => node.inputs.push(String::from_utf8_lossy(data).into_owned()),
                2 => node
                    .outputs
                    .push(String::from_utf8_lossy(data).into_owned()),
                4 => node.op = String::from_utf8_lossy(data).into_owned(),
                5 => {
                    let mut name = String::new();
                    let mut i = 0;
                    for (attr_number, attr_field) in parse_fields(data) {
                        match (attr_number, attr_field) {
                            (1, Field::Bytes(s)) => name = String::from_utf8_lossy(s).into_owned(),
                            (3, Field::Varint(v)) => i = v as i64,
                            _ => {}
                        }
                    }
                    node.attrs.push((name, i));
                }
                _ => {}
            }
        }
        node
    }

    /// Returns `(name, dims)` from a ValueInfoProto. Numeric dims are
    /// rendered as decimal strings, symbolic dims keep their param name.
    fn parse_value_info(bytes: &[u8]) -> (String, Vec<String>) {
        let mut name = String::new();
        let mut dims = Vec::new();
        for (number, field) in parse_fields(bytes) {
            let Field::Bytes(data) = field else { continue };
            match number {
                1 => name = String::from_utf8_lossy(data).into_owned(),
                2 => {
                    // TypeProto → TensorTypeProto
                    for (tt_number, tt_field) in parse_fields(data) {
                        let Field::Bytes(tt) = tt_field else { continue };
                        if tt_number != 1 {
                            continue;
                        }
                        for (t_number, t_field) in parse_fields(tt) {
                            let (2, Field::Bytes(shape)) = (t_number, t_field) else {
                                continue;
                            };
                            for (d_number, d_field) in parse_fields(shape) {
                                let Field::Bytes(dim) = d_field else { continue };
                                if d_number != 1 {
                                    continue;
                                }
                                for (v_number, v_field) in parse_fields(dim) {
                                    match (v_number, v_field) {
                                        (1, Field::Varint(v)) => dims.push(v.to_string()),
                                        (2, Field::Bytes(s)) => {
                                            dims.push(String::from_utf8_lossy(s).into_owned())
                                        }
                                        _ => {}
                                    }
                                }
                            }
                        }
                    }
                }
                _ => {}
            }
        }
        (name, dims)
    }

    fn block(mode: u8) -> HdrDebayerBlock {
        let mut b = HdrDebayerBlock::new().with_merge_mode(mode);
        b.set_input_source("in/raw");
        b
    }

    #[test]
    fn test_hdr_debayer_input_declares_two_exposures() {
        let dims = parse_value_info(&block(0).input_value_info().unwrap()).1;
        assert_eq!(dims, vec!["1", "2", "H", "W"]);
    }

    #[test]
    fn test_hdr_debayer_output_is_single_merged_channel() {
        let b = block(0);
        let (name, dims) = parse_value_info(&b.output_value_info().unwrap());
        assert_eq!(name, b.frame_tensor);
        assert_eq!(dims, vec!["1", "1", "H", "W"]);
    }

    #[test]
    fn test_hdr_debayer_split_matches_declared_channels() {
        for mode in [0u8, 1] {
            let b = block(mode);
            let (input_name, dims) = parse_value_info(&b.input_value_info().unwrap());
            let channels: usize = dims[1].parse().expect("channel dim must be static");

            let nodes = b.nodes();
            let split = parse_node(&nodes[0]);
            assert_eq!(split.op, "Split");
            assert_eq!(split.inputs, vec![input_name.clone()]);
            assert_eq!(
                split.outputs.len(),
                channels,
                "Split must produce one output per declared input channel"
            );
            assert_eq!(
                split.attrs,
                vec![("axis".to_string(), 1), ("num_outputs".to_string(), 2)],
                "Split must name its axis and output count"
            );
        }
    }

    #[test]
    fn test_hdr_debayer_no_dangling_inputs() {
        for mode in [0u8, 1] {
            let b = block(mode);
            let mut defined: std::collections::HashSet<String> = std::collections::HashSet::new();
            defined.insert(b.input_source.clone());
            for (name, _, _) in b.extra_inputs() {
                defined.insert(name);
            }

            for (index, raw) in b.nodes().iter().enumerate() {
                let node = parse_node(raw);
                for input in &node.inputs {
                    assert!(
                        defined.contains(input),
                        "node {index} ({}) consumes undefined input {input}",
                        node.op
                    );
                }
                defined.extend(node.outputs);
            }

            let last = parse_node(b.nodes().last().unwrap());
            assert_eq!(last.outputs, vec![b.frame_tensor.clone()]);
        }
    }
}
