// cam-rust/cam-isp/src/blocks/unpack_bayer_fp16.rs
//! UnpackBayerToFp16Block: Unpacks packed INT32 Bayer data to a 4-channel FP16
//! Bayer quad.
//!
//! Input: packed INT32 `[1,1,H,W]` where each int32 = `(A << 16) | B`.
//!        `B` (low 16 bits) is the even column, `A` (high 16 bits) is the odd
//!        column, and each holds a 10-bit Bayer sample in bits 0-9.
//!
//! Output: 4-channel FP16 `[1,4,H/2,W]` where `W` is the packed width. The
//!         four channels are the 2×2 Bayer quad, ordered canonically as
//!         `[R, Gr, Gb, B]` according to [`Self::bayer_pattern`] (0=RGGB,
//!         1=GRBG, 2=GBRG, 3=BGGR). Each sample is normalised to `[0,1]` by
//!         dividing by 1023.0.
//!
//! Only standard arithmetic ops are used (`Mod`, `Div`, `Cast`, `Concat`,
//! `Conv`) so MNN's Vulkan backend can execute the graph: no `RightShift` /
//! `BitShift` / `BitwiseAnd`, and every constant is an initializer.

use crate::onnx::proto::Proto;
use crate::pipeline::BlockKind;
use crate::pipeline::IspBlock;

const SENSOR_MAX: f32 = 1023.0;
const HALF_MASK: i32 = 0xFFFF;
const VALID_MASK: i32 = 0x3FF;

#[derive(Debug)]
pub struct UnpackBayerToFp16Block {
    id: String,
    input_source: String,
    output_name: String,
    /// Bayer pattern: 0=RGGB, 1=GRBG, 2=GBRG, 3=BGGR.
    bayer_pattern: i32,
}

impl Default for UnpackBayerToFp16Block {
    fn default() -> Self {
        Self::new()
    }
}

impl UnpackBayerToFp16Block {
    pub fn new() -> Self {
        Self {
            id: "unpack_bayer_fp16".into(),
            input_source: "RawInputBlock/frame".into(),
            output_name: "UnpackBayerToFp16Block/frame_fp16".into(),
            bayer_pattern: 0,
        }
    }

    /// Select the sensor Bayer pattern (0=RGGB, 1=GRBG, 2=GBRG, 3=BGGR).
    /// Values outside `0..=3` fall back to RGGB, matching the rest of the ISP.
    pub fn with_bayer_pattern(mut self, pattern: i32) -> Self {
        self.bayer_pattern = pattern;
        self
    }

    fn pattern(&self) -> i32 {
        if (0..=3).contains(&self.bayer_pattern) {
            self.bayer_pattern
        } else {
            0
        }
    }

    /// Conv weights `[4,2,2,1]` that fold the two even/odd columns over two
    /// rows into the 2×2 quad, permuting it to canonical `[R, Gr, Gb, B]`.
    ///
    /// Input channel 0 = even column, 1 = odd column; kernel row 0 = top,
    /// 1 = bottom. Quad positions: TL=(0,0), TR=(1,0), BL=(0,1), BR=(1,1).
    fn quad_weights(&self) -> Vec<f32> {
        // (input channel, kernel row) for R, Gr, Gb, B per pattern.
        let (r, gr, gb, b) = match self.pattern() {
            0 => ((0, 0), (1, 0), (0, 1), (1, 1)), // RGGB
            1 => ((1, 0), (0, 0), (1, 1), (0, 1)), // GRBG
            2 => ((0, 1), (1, 1), (0, 0), (1, 0)), // GBRG
            _ => ((1, 1), (0, 1), (1, 0), (0, 0)), // BGGR
        };
        let mut w = vec![0.0f32; 4 * 2 * 2];
        for (oc, (ic, kh)) in [r, gr, gb, b].iter().enumerate() {
            w[(oc * 2 + ic) * 2 + kh] = 1.0;
        }
        w
    }
}

impl IspBlock for UnpackBayerToFp16Block {
    fn kinds(&self) -> &'static [BlockKind] {
        &[BlockKind::Unpack]
    }
    fn id(&self) -> &str {
        &self.id
    }

    fn tensor_ns(&self) -> String {
        "UnpackBayerToFp16Block".into()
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

    fn input_tensors(&self) -> Vec<String> {
        vec![self.input_source.clone()]
    }

    fn output_tensors(&self) -> Vec<String> {
        vec![self.output_name.clone()]
    }

    fn output_value_info(&self) -> Option<Vec<u8>> {
        Some(Proto::value_info(
            &self.output_name,
            &[
                Proto::tensor_dim_value(1),
                Proto::tensor_dim_value(4),
                Proto::tensor_dim_param("H2"),
                Proto::tensor_dim_param("W"),
            ],
            10, // FLOAT16
        ))
    }

    /// Build ONNX nodes for unpacking:
    /// 1. Split INT32 into high/low 16-bit halves with `Div`/`Mod`
    /// 2. Mask to 10 bits with `Mod` by 1024
    /// 3. Cast to FLOAT32
    /// 4. Normalise by dividing by 1023.0
    /// 5. Concat even/odd into a 2-channel plane
    /// 6. Fold rows with a 2×1 Conv into the 4-channel pattern-aware quad
    /// 7. Cast the quad to FP16
    fn nodes(&self) -> Vec<Vec<u8>> {
        let ns = self.tensor_ns();
        let mod_65536 = format!("{ns}/mod_65536");
        let div_65536 = format!("{ns}/div_65536");
        let mask_10 = format!("{ns}/mask_10");
        let scale_1023 = format!("{ns}/scale_1023");
        let quad_w = format!("{ns}/quad_w");
        let quad_b = format!("{ns}/quad_b");

        let even_raw = format!("{ns}/even_raw");
        let odd_raw = format!("{ns}/odd_raw");
        let even_10 = format!("{ns}/even_10");
        let odd_10 = format!("{ns}/odd_10");
        let even_f = format!("{ns}/even_f32");
        let odd_f = format!("{ns}/odd_f32");
        let even_n = format!("{ns}/even_norm");
        let odd_n = format!("{ns}/odd_norm");
        let stacked = format!("{ns}/stacked");
        let quad = format!("{ns}/quad_f32");

        let input = self.input_source.as_str();
        vec![
            // 1. Extract the low (even column) and high (odd column) 16-bit halves.
            Proto::node("Mod", &[input, &mod_65536], &[&even_raw], &[]),
            Proto::node("Div", &[input, &div_65536], &[&odd_raw], &[]),
            // 2. Mask both halves to the 10 valid bits (Mod 1024 == & 0x3FF).
            Proto::node("Mod", &[&even_raw, &mask_10], &[&even_10], &[]),
            Proto::node("Mod", &[&odd_raw, &mask_10], &[&odd_10], &[]),
            // 3. Cast to FLOAT32 before any float arithmetic.
            Proto::node(
                "Cast",
                &[&even_10],
                &[&even_f],
                &[Proto::attribute_int("to", 1)], // FLOAT32
            ),
            Proto::node(
                "Cast",
                &[&odd_10],
                &[&odd_f],
                &[Proto::attribute_int("to", 1)], // FLOAT32
            ),
            // 4. Normalise to [0,1].
            Proto::node("Div", &[&even_f, &scale_1023], &[&even_n], &[]),
            Proto::node("Div", &[&odd_f, &scale_1023], &[&odd_n], &[]),
            // 5. Stack even/odd columns into [1,2,H,W].
            Proto::node(
                "Concat",
                &[&even_n, &odd_n],
                &[&stacked],
                &[Proto::attribute_int("axis", 1)],
            ),
            // 6. Fold two rows into the 2×2 quad: [1,2,H,W] → [1,4,H/2,W].
            Proto::node(
                "Conv",
                &[&stacked, &quad_w, &quad_b],
                &[&quad],
                &[
                    Proto::attribute_ints("kernel_shape", &[2, 1]),
                    Proto::attribute_ints("strides", &[2, 1]),
                    Proto::attribute_ints("pads", &[0, 0, 0, 0]),
                    Proto::attribute_int("group", 1),
                ],
            ),
            // 7. Final FP16 cast (all arithmetic above is FLOAT32).
            Proto::node(
                "Cast",
                &[&quad],
                &[&self.output_name],
                &[Proto::attribute_int("to", 10)], // FLOAT16
            ),
        ]
    }

    fn initializers(&self) -> Vec<Vec<u8>> {
        let ns = self.tensor_ns();
        let weights = self.quad_weights();
        vec![
            Proto::tensor_proto_int32_scalar(&format!("{ns}/mod_65536"), HALF_MASK + 1),
            Proto::tensor_proto_int32_scalar(&format!("{ns}/div_65536"), HALF_MASK + 1),
            Proto::tensor_proto_int32_scalar(&format!("{ns}/mask_10"), VALID_MASK + 1),
            Proto::tensor_proto_float_scalar(&format!("{ns}/scale_1023"), SENSOR_MAX),
            Proto::tensor_proto_float(&format!("{ns}/quad_w"), &[4, 2, 2, 1], &weights),
            Proto::tensor_proto_float(&format!("{ns}/quad_b"), &[4], &[0.0; 4]),
        ]
    }

    fn input_elem_type(&self) -> i32 {
        6
    } // INT32
    fn output_elem_type(&self) -> i32 {
        10
    } // FLOAT16

    fn prev(&self) -> Option<&Box<dyn IspBlock>> {
        None
    }
    fn set_prev(&mut self, _: Box<dyn IspBlock>) {}
    fn next(&self) -> Option<&Box<dyn IspBlock>> {
        None
    }
    fn set_next(&mut self, _: Box<dyn IspBlock>) {}
    fn graph_input_name(&self) -> Option<&str> {
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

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
    }

    fn parse_node(bytes: &[u8]) -> ParsedNode {
        let mut node = ParsedNode {
            op: String::new(),
            inputs: Vec::new(),
            outputs: Vec::new(),
        };
        for (number, field) in parse_fields(bytes) {
            let Field::Bytes(data) = field else { continue };
            let text = String::from_utf8_lossy(data).into_owned();
            match number {
                1 => node.inputs.push(text),
                2 => node.outputs.push(text),
                4 => node.op = text,
                _ => {}
            }
        }
        node
    }

    /// TensorProto name lives in field 8.
    fn initializer_name(bytes: &[u8]) -> String {
        parse_fields(bytes)
            .into_iter()
            .find_map(|(number, field)| match (number, field) {
                (8, Field::Bytes(data)) => Some(String::from_utf8_lossy(data).into_owned()),
                _ => None,
            })
            .unwrap_or_default()
    }

    /// TensorProto dims live in repeated field 1.
    fn initializer_dims(bytes: &[u8]) -> Vec<i64> {
        parse_fields(bytes)
            .into_iter()
            .filter_map(|(number, field)| match (number, field) {
                (1, Field::Varint(v)) => Some(v as i64),
                _ => None,
            })
            .collect()
    }

    /// Returns `(name, elem_type, dims)` from a ValueInfoProto.
    fn parse_value_info(bytes: &[u8]) -> (String, i32, Vec<String>) {
        let mut name = String::new();
        let mut elem_type = 0;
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
                            match (t_number, t_field) {
                                (1, Field::Varint(v)) => elem_type = v as i32,
                                (2, Field::Bytes(shape)) => {
                                    for (d_number, d_field) in parse_fields(shape) {
                                        let Field::Bytes(dim) = d_field else { continue };
                                        if d_number != 1 {
                                            continue;
                                        }
                                        for (v_number, v_field) in parse_fields(dim) {
                                            match (v_number, v_field) {
                                                (1, Field::Varint(v)) => dims.push(v.to_string()),
                                                (2, Field::Bytes(s)) => dims
                                                    .push(String::from_utf8_lossy(s).into_owned()),
                                                _ => {}
                                            }
                                        }
                                    }
                                }
                                _ => {}
                            }
                        }
                    }
                }
                _ => {}
            }
        }
        (name, elem_type, dims)
    }

    fn block() -> UnpackBayerToFp16Block {
        let mut b = UnpackBayerToFp16Block::new();
        b.set_input_source("in/packed");
        b
    }

    #[test]
    fn test_unpack_bayer_fp16_id() {
        assert_eq!(UnpackBayerToFp16Block::new().id(), "unpack_bayer_fp16");
    }

    #[test]
    fn test_unpack_bayer_fp16_types() {
        let b = UnpackBayerToFp16Block::new();
        assert_eq!(b.input_elem_type(), 6); // INT32
        assert_eq!(b.output_elem_type(), 10); // FLOAT16
    }

    #[test]
    fn test_unpack_bayer_fp16_uses_only_supported_ops() {
        let b = block();
        let nodes: Vec<ParsedNode> = b.nodes().iter().map(|n| parse_node(n)).collect();
        assert!(!nodes.is_empty());
        for node in &nodes {
            assert_ne!(node.op, "RightShift", "RightShift is not an ONNX op");
            assert_ne!(node.op, "BitShift", "BitShift is not Vulkan-safe here");
            assert_ne!(node.op, "BitwiseAnd", "prefer arithmetic Mod for masks");
        }
        let ops: Vec<&str> = nodes.iter().map(|n| n.op.as_str()).collect();
        assert!(ops.contains(&"Mod"));
        assert!(ops.contains(&"Div"));
        assert!(ops.contains(&"Cast"));
        assert!(ops.contains(&"Concat"));
        assert!(ops.contains(&"Conv"));
    }

    #[test]
    fn test_unpack_bayer_fp16_node_inputs_resolve() {
        let b = block();
        let mut available: Vec<String> = vec![b.input_source.clone()];
        available.extend(b.initializers().iter().map(|i| initializer_name(i)));

        for node in b.nodes().iter().map(|n| parse_node(n)) {
            for input in &node.inputs {
                assert!(
                    available.contains(input),
                    "{} input {:?} does not resolve to an input/initializer/previous output",
                    node.op,
                    input
                );
            }
            available.extend(node.outputs);
        }
    }

    #[test]
    fn test_unpack_bayer_fp16_constants_are_initializers() {
        let b = block();
        let inits: Vec<String> = b
            .initializers()
            .iter()
            .map(|i| initializer_name(i))
            .collect();
        assert_eq!(inits.len(), 6, "all six constants must be initializers");

        let mut referenced = Vec::new();
        for node in b.nodes().iter().map(|n| parse_node(n)) {
            for input in node.inputs {
                if inits.contains(&input) {
                    referenced.push(input);
                }
            }
        }
        for init in &inits {
            assert!(
                referenced.contains(init),
                "initializer {init} is never referenced"
            );
        }
    }

    #[test]
    fn test_unpack_bayer_fp16_output_is_four_channel_quad() {
        let b = block();
        let (name, elem_type, dims) = parse_value_info(&b.output_value_info().unwrap());
        assert_eq!(name, "UnpackBayerToFp16Block/frame_fp16");
        assert_eq!(elem_type, 10, "output must be FLOAT16");
        assert_eq!(dims, vec!["1", "4", "H2", "W"], "quad layout [1,4,H/2,W]");

        let weights = b
            .initializers()
            .into_iter()
            .find(|i| initializer_name(i) == "UnpackBayerToFp16Block/quad_w")
            .expect("quad_w initializer");
        assert_eq!(initializer_dims(&weights), vec![4, 2, 2, 1]);
    }

    #[test]
    fn test_unpack_bayer_fp16_pattern_permutes_quad() {
        // RGGB: R=TL, Gr=TR, Gb=BL, B=BR.
        let w = UnpackBayerToFp16Block::new()
            .with_bayer_pattern(0)
            .quad_weights();
        assert_eq!(w[0], 1.0); // R  <- even, top
        assert_eq!(w[6], 1.0); // Gr <- odd, top
        assert_eq!(w[9], 1.0); // Gb <- even, bottom
        assert_eq!(w[15], 1.0); // B  <- odd, bottom

        // BGGR flips the quad: R=BR, Gr=BL, Gb=TR, B=TL.
        let w = UnpackBayerToFp16Block::new()
            .with_bayer_pattern(3)
            .quad_weights();
        assert_eq!(w[3], 1.0); // R  <- odd, bottom
        assert_eq!(w[5], 1.0); // Gr <- even, bottom
        assert_eq!(w[10], 1.0); // Gb <- odd, top
        assert_eq!(w[12], 1.0); // B  <- even, top

        // Out-of-range falls back to RGGB.
        assert_eq!(
            UnpackBayerToFp16Block::new()
                .with_bayer_pattern(9)
                .quad_weights(),
            UnpackBayerToFp16Block::new()
                .with_bayer_pattern(0)
                .quad_weights()
        );
    }

    #[test]
    fn test_unpack_bayer_fp16_tensors() {
        let mut b = UnpackBayerToFp16Block::new();
        b.set_input_source("in/packed");
        assert_eq!(
            b.output_tensors(),
            vec!["UnpackBayerToFp16Block/frame_fp16".to_string()]
        );
    }

    #[test]
    fn test_unpack_bayer_fp16_has_input_output() {
        let b = UnpackBayerToFp16Block::new();
        assert!(!b.input_tensors().is_empty());
        assert!(!b.output_tensors().is_empty());
    }

    #[test]
    fn test_unpack_bayer_fp16_pipeline_composes() {
        use crate::pipeline::GraphComposer;

        let raw: Box<dyn IspBlock> =
            Box::new(crate::blocks::RawInputBlock::new().with_concrete_dims(48, 32));
        let mut unpack = UnpackBayerToFp16Block::new();
        unpack.set_input_source(raw.frame_tensor().unwrap());

        let mut blocks: Vec<Box<dyn IspBlock>> = vec![raw, Box::new(unpack)];
        GraphComposer::wire_blocks(&mut blocks);
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        let result = GraphComposer::compose_from_vec(&refs, &[], 15);
        assert!(
            result.is_ok(),
            "UnpackBayerToFp16Block pipeline should compose: {:?}",
            result.err()
        );
        assert!(!result.unwrap().is_empty());
    }

    #[test]
    fn test_unpack_bayer_fp16_extra_inputs() {
        let b = UnpackBayerToFp16Block::new();
        // FP16 unpack doesn't use extra inputs for BLC/WB (those are in the const buffer)
        let _ = b.extra_inputs();
    }
}
