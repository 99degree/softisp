//! HdrToneBlock — local HDR tone mapping.
//!
//! Implements filmic/ACES/Reinhard operators for HDR→SDR conversion.
//! Unlike `ToneBlock` (simple Mul+Add curve), this block applies physically
//! based tone mapping operators with highlight compression.
//!
//! Supported operators:
//! - **Reinhard** (global): `x / (1 + x)` with optional white point
//! - **ACES** (filmic): ACES approximation from Stephen Hill's fit
//! - **Uncharted2** (filmic): John Hable's curve with shoulder/toe
//!
//! The operator is selected at construction time and baked into the ONNX graph.
//! The `intensity` parameter scales the output.
//!
//! ONNX subgraph (ACES):
//!   1. Clamp to `[0, inf)`
//!   2. Apply ACES input transform matrix (3×3 Conv)
//!   3. ACES curve: `(x(2.51x + 0.03)) / (x(2.43x + 0.59) + 0.14)`
//!   4. Apply ACES output transform matrix (3×3 Conv)
//!   5. Mul(intensity) + Clip

use crate::onnx::proto::Proto;
use crate::pipeline::BlockKind;
use crate::pipeline::IspBlock;

/// Tone mapping operator variant.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ToneOperator {
    /// Reinhard global: `L / (1 + L)` with optional white point W.
    /// `output = L * (1 + L/W^2) / (1 + L)`
    Reinhard,
    /// ACES filmic approximation (Stephen Hill).
    /// Perceptually accurate, used in film industry.
    Aces,
    /// Uncharted2 / John Hable's filmic curve.
    /// Good shadow detail, used in many game engines.
    Uncharted2,
}

/// HdrToneBlock — HDR to SDR tone mapping via filmic operators.
///
/// Applies Reinhard, ACES, or Uncharted2 operator to compress HDR luminance
/// into SDR display range.
#[derive(Debug)]
pub struct HdrToneBlock {
    pub id: String,
    pub prev_block: Option<Box<dyn IspBlock>>,
    pub next_block: Option<Box<dyn IspBlock>>,
    pub frame_tensor: String,
    pub input_source: String,
    pub operator: ToneOperator,
    pub intensity: f32,
    pub white_point: f32,
}

impl Default for HdrToneBlock {
    fn default() -> Self {
        Self::new()
    }
}

impl HdrToneBlock {
    pub fn new() -> Self {
        Self {
            id: "hdr_tone".into(),
            prev_block: None,
            next_block: None,
            frame_tensor: "HdrToneBlock/frame".into(),
            input_source: String::new(),
            operator: ToneOperator::Aces,
            intensity: 1.0,
            white_point: 4.0,
        }
    }

    pub fn with_operator(mut self, op: ToneOperator) -> Self {
        self.operator = op;
        self
    }

    pub fn with_intensity(mut self, v: f32) -> Self {
        self.intensity = v;
        self
    }

    pub fn with_white_point(mut self, v: f32) -> Self {
        self.white_point = v;
        self
    }

    /// Constant tensors referenced by the selected operator's graph.
    ///
    /// Names are operator-scoped (`.../aces/a`, `.../uncharted2/a`, …) so the
    /// constants of one operator can never shadow another's. Every entry
    /// carries a non-empty default value and a shape matching how it is used
    /// (Conv weights are 4-D `[3, 3, 1, 1]`).
    fn constants(&self) -> Vec<(String, Vec<i64>, Vec<u8>)> {
        let ns = self.tensor_ns();
        let scalar = |name: String, value: f32| (name, Vec::new(), value.to_ne_bytes().to_vec());
        let mut constants = Vec::new();

        match self.operator {
            ToneOperator::Reinhard => {
                let white2 = self.white_point * self.white_point;
                constants.push(scalar(format!("{}/reinhard/white2", ns), white2));
                constants.push(scalar(format!("{}/reinhard/one", ns), 1.0));
            }
            ToneOperator::Aces => {
                constants.push((
                    format!("{}/aces/input_matrix", ns),
                    vec![3, 3, 1, 1],
                    f32_bytes(&ACES_INPUT_MATRIX),
                ));
                constants.push((
                    format!("{}/aces/output_matrix", ns),
                    vec![3, 3, 1, 1],
                    f32_bytes(&ACES_OUTPUT_MATRIX),
                ));
                constants.push(scalar(format!("{}/aces/a", ns), 2.51));
                constants.push(scalar(format!("{}/aces/b", ns), 0.03));
                constants.push(scalar(format!("{}/aces/c", ns), 2.43));
                constants.push(scalar(format!("{}/aces/d", ns), 0.59));
                constants.push(scalar(format!("{}/aces/e", ns), 0.14));
            }
            ToneOperator::Uncharted2 => {
                constants.push(scalar(format!("{}/uncharted2/a", ns), 0.15));
                constants.push(scalar(format!("{}/uncharted2/b", ns), 0.50));
                constants.push(scalar(format!("{}/uncharted2/c", ns), 0.10));
                constants.push(scalar(format!("{}/uncharted2/d", ns), 0.20));
                constants.push(scalar(format!("{}/uncharted2/e", ns), 0.02));
                constants.push(scalar(format!("{}/uncharted2/f", ns), 0.30));
                constants.push(scalar(format!("{}/uncharted2/exposure", ns), 1.0));
            }
        }

        let prefix = match self.operator {
            ToneOperator::Reinhard => "reinhard",
            ToneOperator::Aces => "aces",
            ToneOperator::Uncharted2 => "uncharted2",
        };
        constants.push(scalar(
            format!("{}/{}/intensity", ns, prefix),
            self.intensity,
        ));
        if self.operator != ToneOperator::Reinhard {
            constants.push(scalar(format!("{}/{}/min", ns, prefix), 0.0));
            constants.push(scalar(format!("{}/{}/max", ns, prefix), 1.0));
        }

        constants
    }
}

impl IspBlock for HdrToneBlock {
    fn kinds(&self) -> &'static [BlockKind] {
        &[BlockKind::Tone]
    }
    fn id(&self) -> &str {
        &self.id
    }
    fn tensor_ns(&self) -> String {
        "HdrTone".into()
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
                Proto::tensor_dim_value(3),
                Proto::tensor_dim_param("H"),
                Proto::tensor_dim_param("W"),
            ],
            1,
        ))
    }

    fn nodes(&self) -> Vec<Vec<u8>> {
        let ns = self.tensor_ns();
        let mut nodes = Vec::new();

        match self.operator {
            ToneOperator::Reinhard => {
                // Reinhard with white point:
                //   out = x * (1 + x/W²) / (1 + x)
                //       = x * (W² + x) / (W² * (1 + x))
                // Every tensor is operator-scoped and written once (SSA).
                let white2 = format!("{}/reinhard/white2", ns);
                let one = format!("{}/reinhard/one", ns);
                let x_plus_w2 = format!("{}/reinhard/x_plus_w2", ns);
                let numerator = format!("{}/reinhard/numerator", ns);
                let one_plus_x = format!("{}/reinhard/one_plus_x", ns);
                let denominator = format!("{}/reinhard/denominator", ns);
                let mut result = format!("{}/reinhard/result", ns);

                // x_plus_w2 = x + W²
                nodes.push(Proto::node(
                    "Add",
                    &[&self.input_source, &white2],
                    &[&x_plus_w2],
                    &[],
                ));
                // numerator = x * (x + W²)
                nodes.push(Proto::node(
                    "Mul",
                    &[&self.input_source, &x_plus_w2],
                    &[&numerator],
                    &[],
                ));
                // one_plus_x = 1 + x
                nodes.push(Proto::node(
                    "Add",
                    &[&self.input_source, &one],
                    &[&one_plus_x],
                    &[],
                ));
                // denominator = W² * (1 + x)
                nodes.push(Proto::node(
                    "Mul",
                    &[&one_plus_x, &white2],
                    &[&denominator],
                    &[],
                ));
                // result = numerator / denominator
                nodes.push(Proto::node(
                    "Div",
                    &[&numerator, &denominator],
                    &[&result],
                    &[],
                ));

                if (self.intensity - 1.0).abs() > 1e-6 {
                    let intensity = format!("{}/reinhard/intensity", ns);
                    let scaled = format!("{}/reinhard/scaled", ns);
                    nodes.push(Proto::node("Mul", &[&result, &intensity], &[&scaled], &[]));
                    result = scaled;
                }

                nodes.push(Proto::node(
                    "Identity",
                    &[&result],
                    &[&self.frame_tensor],
                    &[],
                ));
            }
            ToneOperator::Aces => {
                // ACES filmic approximation (Stephen Hill fit):
                //   Conv(input_matrix) -> (x(2.51x+0.03))/(x(2.43x+0.59)+0.14)
                //   -> Conv(output_matrix) -> intensity -> clip
                // Conv weights are [out_channels, in_channels, kH, kW] =
                // [3, 3, 1, 1] for a per-pixel 3×3 colour matrix.
                let input_matrix = format!("{}/aces/input_matrix", ns);
                let output_matrix = format!("{}/aces/output_matrix", ns);

                let aces_in = format!("{}/aces/in", ns);
                nodes.push(Proto::node(
                    "Conv",
                    &[&self.input_source, &input_matrix],
                    &[&aces_in],
                    &[],
                ));

                let a = format!("{}/aces/a", ns);
                let b = format!("{}/aces/b", ns);
                let c = format!("{}/aces/c", ns);
                let d = format!("{}/aces/d", ns);
                let e = format!("{}/aces/e", ns);

                let ax = format!("{}/aces/ax", ns);
                let bx = format!("{}/aces/bx", ns);
                let numerator = format!("{}/aces/numerator", ns);
                let cx = format!("{}/aces/cx", ns);
                let dx = format!("{}/aces/dx", ns);
                let sum = format!("{}/aces/sum", ns);
                let denominator = format!("{}/aces/denominator", ns);

                // ax = 2.51x
                nodes.push(Proto::node("Mul", &[&a, &aces_in], &[&ax], &[]));
                // bx = 2.51x + 0.03
                nodes.push(Proto::node("Add", &[&ax, &b], &[&bx], &[]));
                // numerator = x(2.51x + 0.03)
                nodes.push(Proto::node("Mul", &[&aces_in, &bx], &[&numerator], &[]));

                // cx = 2.43x
                nodes.push(Proto::node("Mul", &[&c, &aces_in], &[&cx], &[]));
                // dx = 2.43x + 0.59
                nodes.push(Proto::node("Add", &[&cx, &d], &[&dx], &[]));
                // sum = x(2.43x + 0.59)
                nodes.push(Proto::node("Mul", &[&aces_in, &dx], &[&sum], &[]));
                // denominator = x(2.43x + 0.59) + 0.14
                nodes.push(Proto::node("Add", &[&sum, &e], &[&denominator], &[]));

                let curved = format!("{}/aces/curved", ns);
                nodes.push(Proto::node(
                    "Div",
                    &[&numerator, &denominator],
                    &[&curved],
                    &[],
                ));

                let aces_out = format!("{}/aces/out", ns);
                nodes.push(Proto::node(
                    "Conv",
                    &[&curved, &output_matrix],
                    &[&aces_out],
                    &[],
                ));

                let mut result = aces_out;
                if (self.intensity - 1.0).abs() > 1e-6 {
                    let intensity = format!("{}/aces/intensity", ns);
                    let scaled = format!("{}/aces/scaled", ns);
                    nodes.push(Proto::node("Mul", &[&result, &intensity], &[&scaled], &[]));
                    result = scaled;
                }

                // Clip to [0, 1]
                let min = format!("{}/aces/min", ns);
                let max = format!("{}/aces/max", ns);
                let clamped = format!("{}/aces/clamped", ns);
                nodes.push(Proto::node("Max", &[&result, &min], &[&clamped], &[]));
                nodes.push(Proto::node(
                    "Min",
                    &[&clamped, &max],
                    &[&self.frame_tensor],
                    &[],
                ));
            }
            ToneOperator::Uncharted2 => {
                // Uncharted2 / John Hable's filmic curve:
                //   f(x) = ((x*(A*x+C*B)+D*E) / (x*(A*x+B)+D*F)) - E/F
                // with A=0.15, B=0.50, C=0.10, D=0.20, E=0.02, F=0.30.
                let exposure = format!("{}/uncharted2/exposure", ns);

                // exposed = x * exposure
                let exposed = format!("{}/uncharted2/exposed", ns);
                nodes.push(Proto::node(
                    "Mul",
                    &[&self.input_source, &exposure],
                    &[&exposed],
                    &[],
                ));

                let a = format!("{}/uncharted2/a", ns);
                let b = format!("{}/uncharted2/b", ns);
                let c = format!("{}/uncharted2/c", ns);
                let d = format!("{}/uncharted2/d", ns);
                let e = format!("{}/uncharted2/e", ns);
                let f = format!("{}/uncharted2/f", ns);

                // numerator: x*(A*x + C*B) + D*E
                let ax = format!("{}/uncharted2/ax", ns);
                let ccb = format!("{}/uncharted2/ccb", ns);
                let axb = format!("{}/uncharted2/axb", ns);
                let n1 = format!("{}/uncharted2/n1", ns);
                let n2 = format!("{}/uncharted2/n2", ns);

                // ax = A*x
                nodes.push(Proto::node("Mul", &[&a, &exposed], &[&ax], &[]));
                // ccb = C*B
                nodes.push(Proto::node("Mul", &[&c, &b], &[&ccb], &[]));
                // axb = A*x + C*B
                nodes.push(Proto::node("Add", &[&ax, &ccb], &[&axb], &[]));
                // n1 = x*(A*x + C*B)
                nodes.push(Proto::node("Mul", &[&exposed, &axb], &[&n1], &[]));
                // n2 = D*E
                nodes.push(Proto::node("Mul", &[&d, &e], &[&n2], &[]));

                let numerator = format!("{}/uncharted2/numerator", ns);
                nodes.push(Proto::node("Add", &[&n1, &n2], &[&numerator], &[]));

                // denominator: x*(A*x + B) + D*F
                let axb2 = format!("{}/uncharted2/axb2", ns);
                let d1 = format!("{}/uncharted2/d1", ns);
                let d2 = format!("{}/uncharted2/d2", ns);

                // axb2 = A*x + B
                nodes.push(Proto::node("Add", &[&ax, &b], &[&axb2], &[]));
                // d1 = x*(A*x + B)
                nodes.push(Proto::node("Mul", &[&exposed, &axb2], &[&d1], &[]));
                // d2 = D*F
                nodes.push(Proto::node("Mul", &[&d, &f], &[&d2], &[]));

                let denominator = format!("{}/uncharted2/denominator", ns);
                nodes.push(Proto::node("Add", &[&d1, &d2], &[&denominator], &[]));

                // curve = numerator / denominator
                let curve = format!("{}/uncharted2/curve", ns);
                nodes.push(Proto::node(
                    "Div",
                    &[&numerator, &denominator],
                    &[&curve],
                    &[],
                ));

                // white scale: subtract E/F
                let ef = format!("{}/uncharted2/ef", ns);
                nodes.push(Proto::node("Div", &[&e, &f], &[&ef], &[]));

                let mut result = format!("{}/uncharted2/tonemapped", ns);
                nodes.push(Proto::node("Sub", &[&curve, &ef], &[&result], &[]));

                if (self.intensity - 1.0).abs() > 1e-6 {
                    let intensity = format!("{}/uncharted2/intensity", ns);
                    let scaled = format!("{}/uncharted2/scaled", ns);
                    nodes.push(Proto::node("Mul", &[&result, &intensity], &[&scaled], &[]));
                    result = scaled;
                }

                // Clip to [0, 1]
                let min = format!("{}/uncharted2/min", ns);
                let max = format!("{}/uncharted2/max", ns);
                let clamped = format!("{}/uncharted2/clamped", ns);
                nodes.push(Proto::node("Max", &[&result, &min], &[&clamped], &[]));
                nodes.push(Proto::node(
                    "Min",
                    &[&clamped, &max],
                    &[&self.frame_tensor],
                    &[],
                ));
            }
        }

        nodes
    }

    fn initializers(&self) -> Vec<Vec<u8>> {
        vec![]
    }

    fn extra_inputs(&self) -> Vec<(String, i64, Vec<i64>)> {
        self.constants()
            .into_iter()
            .map(|(name, dims, _)| (name, 1, dims))
            .collect()
    }

    fn extra_input_defaults(&self) -> Vec<(String, Vec<u8>)> {
        self.constants()
            .into_iter()
            .map(|(name, _, data)| (name, data))
            .collect()
    }
}

/// ACES input transform (sRGB → ACES), Stephen Hill's fit.
const ACES_INPUT_MATRIX: [f32; 9] = [
    0.59719, 0.35458, 0.04823, 0.07600, 0.90834, 0.01566, 0.02840, 0.13383, 0.83777,
];

/// ACES output transform (ACES → sRGB), Stephen Hill's fit.
const ACES_OUTPUT_MATRIX: [f32; 9] = [
    1.60475, -0.53108, -0.07367, -0.10208, 1.10813, -0.00605, -0.00327, -0.07276, 1.07602,
];

fn f32_bytes(values: &[f32]) -> Vec<u8> {
    values.iter().flat_map(|v| v.to_ne_bytes()).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::{HashMap, HashSet};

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

    struct ParsedNode {
        op: String,
        inputs: Vec<String>,
        outputs: Vec<String>,
    }

    /// Minimal ONNX NodeProto decoder for the fields this block emits:
    /// field 1 = input, field 2 = output, field 4 = op_type.
    fn parse_node(bytes: &[u8]) -> ParsedNode {
        let mut node = ParsedNode {
            op: String::new(),
            inputs: Vec::new(),
            outputs: Vec::new(),
        };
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
                        1 => node.inputs.push(text),
                        2 => node.outputs.push(text),
                        4 => node.op = text,
                        _ => {}
                    }
                }
                5 => pos += 4,
                1 => pos += 8,
                wire => panic!("unsupported wire type {wire}"),
            }
        }
        node
    }

    fn block(op: ToneOperator, intensity: f32) -> HdrToneBlock {
        let mut b = HdrToneBlock::new()
            .with_operator(op)
            .with_intensity(intensity);
        b.set_input_source("test/frame");
        b
    }

    /// Every node input must resolve to the frame input, a declared constant,
    /// or an output produced earlier; every output is defined exactly once.
    fn assert_well_formed(op: ToneOperator, intensity: f32) {
        let b = block(op, intensity);
        let nodes = b.nodes();
        assert!(!nodes.is_empty(), "{op:?} produced an empty graph");

        let constants: HashSet<String> = b
            .extra_inputs()
            .into_iter()
            .map(|(name, _, _)| name)
            .collect();
        assert!(!constants.is_empty(), "{op:?} produced no constants");

        let mut defined: HashSet<String> = HashSet::new();
        for bytes in &nodes {
            let node = parse_node(bytes);
            assert!(!node.op.is_empty(), "{op:?}: node without op_type");
            assert!(
                !node.outputs.is_empty(),
                "{op:?}: {} without output",
                node.op
            );
            for input in &node.inputs {
                assert!(
                    input.as_str() == b.input_source.as_str()
                        || constants.contains(input)
                        || defined.contains(input),
                    "{op:?}: {} reads unresolved tensor {input}",
                    node.op
                );
            }
            for output in &node.outputs {
                assert!(
                    defined.insert(output.clone()),
                    "{op:?}: tensor {output} is defined twice"
                );
            }
        }
        assert!(
            defined.contains(&b.frame_tensor),
            "{op:?}: graph never writes {}",
            b.frame_tensor
        );
    }

    #[test]
    fn test_hdr_tone_graphs_are_well_formed() {
        for op in [
            ToneOperator::Aces,
            ToneOperator::Reinhard,
            ToneOperator::Uncharted2,
        ] {
            assert_well_formed(op, 1.0);
            assert_well_formed(op, 1.5);
        }
    }

    #[test]
    fn test_hdr_tone_conv_weights_are_4d() {
        let b = block(ToneOperator::Aces, 1.0);
        let dims: HashMap<String, Vec<i64>> = b
            .extra_inputs()
            .into_iter()
            .map(|(name, _, dims)| (name, dims))
            .collect();
        let mut conv_weights = Vec::new();
        for bytes in b.nodes() {
            let node = parse_node(&bytes);
            if node.op == "Conv" {
                let weight = node.inputs[1].clone();
                let shape = dims
                    .get(&weight)
                    .unwrap_or_else(|| panic!("Conv weight {weight} is not declared"));
                assert_eq!(shape.as_slice(), &[3, 3, 1, 1], "Conv weight {weight}");
                conv_weights.push(weight);
            }
        }
        assert_eq!(conv_weights.len(), 2, "ACES needs input and output Conv");
    }

    #[test]
    fn test_hdr_tone_constants_unique_and_non_empty() {
        for op in [
            ToneOperator::Aces,
            ToneOperator::Reinhard,
            ToneOperator::Uncharted2,
        ] {
            let b = block(op, 1.0);
            let mut input_names = HashSet::new();
            for (name, _, _) in b.extra_inputs() {
                assert!(input_names.insert(name.clone()), "{op:?}: duplicate {name}");
            }
            let mut default_names = HashSet::new();
            for (name, data) in b.extra_input_defaults() {
                assert!(
                    default_names.insert(name.clone()),
                    "{op:?}: duplicate default {name}"
                );
                assert!(!data.is_empty(), "{op:?}: empty default for {name}");
            }
            assert_eq!(input_names, default_names, "{op:?}: inputs/defaults differ");

            let outputs: HashSet<String> = b
                .nodes()
                .iter()
                .flat_map(|bytes| parse_node(bytes).outputs)
                .collect();
            assert!(
                input_names.is_disjoint(&outputs),
                "{op:?}: a constant name is also a node output"
            );
        }
    }

    #[test]
    fn test_hdr_tone_ops_build_non_empty_graphs() {
        for op in [
            ToneOperator::Aces,
            ToneOperator::Reinhard,
            ToneOperator::Uncharted2,
        ] {
            let b = block(op, 1.0);
            assert!(!b.nodes().is_empty(), "{op:?} has no nodes");
            assert!(!b.constants().is_empty(), "{op:?} has no constants");
            assert!(
                b.constants().iter().all(|(_, _, data)| !data.is_empty()),
                "{op:?} has an empty constant"
            );
        }
    }

    #[test]
    fn test_hdr_tone_aces_default() {
        let b = HdrToneBlock::new();
        assert_eq!(b.id(), "hdr_tone");
        assert_eq!(b.operator, ToneOperator::Aces);
        assert_eq!(b.intensity, 1.0);
    }

    #[test]
    fn test_hdr_tone_reinhard() {
        let b = HdrToneBlock::new().with_operator(ToneOperator::Reinhard);
        assert_eq!(b.operator, ToneOperator::Reinhard);
        let nodes = b.nodes();
        // Reinhard: Mul + Add + Mul + Add + Mul + Div + Identity = 7
        assert!(
            nodes.len() >= 5,
            "Reinhard needs >= 5 nodes, got {}",
            nodes.len()
        );
    }

    #[test]
    fn test_hdr_tone_aces() {
        let b = HdrToneBlock::new().with_operator(ToneOperator::Aces);
        let nodes = b.nodes();
        // ACES: Conv + 7 curve nodes + Conv + Max + Min = 11
        assert!(
            nodes.len() >= 9,
            "ACES needs >= 9 nodes, got {}",
            nodes.len()
        );
        let inits = b.extra_input_defaults();
        // input_matrix + 5 constants + output_matrix + min + max = 9
        assert!(
            inits.len() >= 8,
            "ACES needs >= 8 initializers, got {}",
            inits.len()
        );
    }

    #[test]
    fn test_hdr_tone_uncharted2() {
        let b = HdrToneBlock::new().with_operator(ToneOperator::Uncharted2);
        let nodes = b.nodes();
        // Uncharted2: Mul + many ops + Max + Min
        assert!(
            nodes.len() >= 10,
            "Uncharted2 needs >= 10 nodes, got {}",
            nodes.len()
        );
    }

    #[test]
    fn test_hdr_tone_intensity() {
        let b = HdrToneBlock::new().with_intensity(1.5);
        assert_eq!(b.intensity, 1.5);
        let nodes = b.nodes();
        // ACES with intensity adds a Mul node
        assert!(nodes.len() >= 10, "intensity should add node");
    }

    #[test]
    fn test_hdr_tone_white_point() {
        let b = HdrToneBlock::new()
            .with_operator(ToneOperator::Reinhard)
            .with_white_point(8.0);
        assert_eq!(b.white_point, 8.0);
    }

    #[test]
    fn test_hdr_tone_extra_inputs() {
        let b = HdrToneBlock::new().with_operator(ToneOperator::Reinhard);
        let extras = b.extra_inputs();
        assert!(
            !extras.is_empty(),
            "Reinhard should have white2 extra input"
        );
    }

    #[test]
    fn test_hdr_tone_has_input_output() {
        let b = HdrToneBlock::new();
        assert_eq!(b.input_tensors().len(), 1);
        assert_eq!(b.output_tensors().len(), 1);
    }

    #[test]
    fn test_hdr_tone_tensor_ns() {
        let b = HdrToneBlock::new();
        assert_eq!(b.tensor_ns(), "HdrTone");
    }

    #[test]
    fn test_hdr_tone_graph_output() {
        let b = HdrToneBlock::new();
        assert!(b.graph_output_name().is_some());
    }
}
