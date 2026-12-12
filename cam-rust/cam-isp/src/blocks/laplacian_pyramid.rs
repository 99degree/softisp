//! LaplacianPyramidBlock — multi-scale Laplacian decomposition.
//!
//! Decomposes the input into N levels of detail (Gaussian pyramid + Laplacian pyramid).
//! Unlike PyramidBlock (single-level nearest-neighbor 2×), this produces
//! a full multi-scale representation for HDR merge, frequency editing,
//! and multi-scale blending.
//!
//! ONNX subgraph:
//!   1. Compute Gaussian pyramid: sequential AvgPool(2×2, stride=2)
//!   2. Compute Laplacian pyramid: level[i] = gauss[i] - Upsample(gauss[i+1])
//!   3. Collapse the pyramid: rec = residual; rec = Upsample(rec) + level[i]
//!   4. Output: the reconstructed frame at input resolution
//!
//! Every `Resize` is given an explicit `sizes` input derived from the
//! `Shape` of the target Gaussian level, so odd extents survive the
//! upsample/add pairs exactly.
//!
//! Output format:
//!   - Intermediate `lap[i]`: band-pass detail at 1/2^i resolution
//!   - Intermediate `gN`: low-frequency residual at the coarsest resolution
//!   - Output frame: the collapsed reconstruction at full resolution

use crate::onnx::proto::Proto;
use crate::pipeline::BlockKind;
use crate::pipeline::IspBlock;

/// LaplacianPyramidBlock — multi-scale Laplacian pyramid decomposition.
///
/// Decomposes image into frequency bands for HDR merge and multi-scale processing.
#[derive(Debug)]
pub struct LaplacianPyramidBlock {
    pub id: String,
    pub prev_block: Option<Box<dyn IspBlock>>,
    pub next_block: Option<Box<dyn IspBlock>>,
    pub frame_tensor: String,
    pub input_source: String,
    /// Number of pyramid levels (2-5 typical). Default: 3.
    pub levels: usize,
}

impl Default for LaplacianPyramidBlock {
    fn default() -> Self {
        Self::new()
    }
}

impl LaplacianPyramidBlock {
    pub fn new() -> Self {
        Self {
            id: "laplacian_pyramid".into(),
            prev_block: None,
            next_block: None,
            frame_tensor: "LaplacianPyramidBlock/frame".into(),
            input_source: String::new(),
            levels: 3,
        }
    }

    pub fn with_levels(mut self, levels: usize) -> Self {
        self.levels = levels.clamp(1, 5);
        self
    }

    /// Nearest-neighbour upsample to an explicit int64 `sizes` tensor.
    ///
    /// ONNX Resize (opset 11+) is `(X, roi, scales, sizes)`; `roi` and `scales`
    /// are omitted with empty-string placeholders, and `sizes` occupies slot 3.
    fn resize_node(x: &str, sizes: &str, out: &str) -> Vec<u8> {
        Proto::node(
            "Resize",
            &[x, "", "", sizes],
            &[out],
            &[
                Proto::attribute_string("mode", "nearest"),
                Proto::attribute_string("coordinate_transformation_mode", "asymmetric"),
            ],
        )
    }
}

impl IspBlock for LaplacianPyramidBlock {
    fn kinds(&self) -> &'static [BlockKind] {
        &[BlockKind::Pyramid]
    }
    fn id(&self) -> &str {
        &self.id
    }
    fn tensor_ns(&self) -> String {
        "LaplacianPyramid".into()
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
        // The collapsed reconstruction has the same shape as the input frame.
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

        // Gaussian pyramid: g0 = input, g[i+1] = AvgPool(g[i], 2x2, stride 2).
        let mut gauss_names = vec![self.input_source.clone()];
        for i in 0..self.levels {
            let g_out = format!("{}/g{}", ns, i + 1);
            nodes.push(Proto::node(
                "AveragePool",
                &[gauss_names[i].as_str()],
                &[&g_out],
                &[
                    Proto::attribute_ints("kernel_shape", &[2, 2]),
                    Proto::attribute_ints("strides", &[2, 2]),
                ],
            ));
            gauss_names.push(g_out);
        }

        // Exact spatial size of every Gaussian level, reused by all Resize nodes.
        let shape_names: Vec<String> = (0..=self.levels)
            .map(|i| format!("{}/shape{}", ns, i))
            .collect();
        for i in 0..=self.levels {
            nodes.push(Proto::node(
                "Shape",
                &[gauss_names[i].as_str()],
                &[shape_names[i].as_str()],
                &[],
            ));
        }

        // Laplacian pyramid: lap[i] = gauss[i] - Resize(gauss[i+1], sizes=gauss[i]).
        let mut laplac_names = Vec::new();
        for i in 0..self.levels {
            let upsampled = format!("{}/up{}", ns, i + 1);
            let lap_out = format!("{}/lap{}", ns, i);
            nodes.push(Self::resize_node(
                &gauss_names[i + 1],
                &shape_names[i],
                &upsampled,
            ));
            nodes.push(Proto::node(
                "Sub",
                &[gauss_names[i].as_str(), upsampled.as_str()],
                &[lap_out.as_str()],
                &[],
            ));
            laplac_names.push(lap_out);
        }

        // Collapse the pyramid: start at the coarsest residual and add each
        // upsampled level back in. The final Add writes the output frame.
        let mut rec = gauss_names
            .last()
            .expect("Gaussian pyramid always has a residual")
            .clone();
        for i in (0..self.levels).rev() {
            let upsampled = format!("{}/rec_up{}", ns, i);
            let rec_out = if i == 0 {
                self.frame_tensor.clone()
            } else {
                format!("{}/rec{}", ns, i)
            };
            nodes.push(Self::resize_node(&rec, &shape_names[i], &upsampled));
            nodes.push(Proto::node(
                "Add",
                &[upsampled.as_str(), laplac_names[i].as_str()],
                &[rec_out.as_str()],
                &[],
            ));
            rec = rec_out;
        }

        nodes
    }

    fn initializers(&self) -> Vec<Vec<u8>> {
        // Resize `sizes` are computed from each level's Shape at runtime.
        vec![]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_laplacian_id() {
        assert_eq!(LaplacianPyramidBlock::new().id(), "laplacian_pyramid");
    }

    #[test]
    fn test_laplacian_with_levels() {
        let b = LaplacianPyramidBlock::new().with_levels(4);
        assert_eq!(b.levels, 4);
    }

    #[test]
    fn test_laplacian_clamps_levels() {
        let b = LaplacianPyramidBlock::new().with_levels(10);
        assert_eq!(b.levels, 5, "should clamp to max 5");
        let b = LaplacianPyramidBlock::new().with_levels(0);
        assert_eq!(b.levels, 1, "should clamp to min 1");
    }

    #[test]
    fn test_laplacian_emit_onnx() {
        let b = LaplacianPyramidBlock::new().with_levels(3);
        let nodes = b.nodes();
        // 3 AvgPool + 4 Shape + 3 Resize + 3 Sub + 3 Resize + 3 Add = 19
        assert_eq!(nodes.len(), 19, "unexpected node count");
    }

    fn block(levels: usize) -> LaplacianPyramidBlock {
        let mut b = LaplacianPyramidBlock::new().with_levels(levels);
        b.set_input_source("test/frame");
        b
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

    struct ParsedNode {
        op: String,
        inputs: Vec<String>,
        outputs: Vec<String>,
    }

    /// Minimal ONNX NodeProto decoder: field 1 = input, 2 = output, 4 = op_type.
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

    /// TensorProto `name` lives in field 8.
    fn parse_initializer_name(bytes: &[u8]) -> String {
        let mut name = String::new();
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
                    if field == 8 {
                        name = String::from_utf8_lossy(data).into_owned();
                    }
                }
                5 => pos += 4,
                1 => pos += 8,
                wire => panic!("unsupported wire type {wire}"),
            }
        }
        name
    }

    fn parsed(b: &LaplacianPyramidBlock) -> Vec<ParsedNode> {
        b.nodes().iter().map(|n| parse_node(n)).collect()
    }

    fn has_substr(haystack: &[u8], needle: &[u8]) -> bool {
        haystack.windows(needle.len()).any(|w| w == needle)
    }

    #[test]
    fn test_laplacian_resize_has_sizes_input() {
        for levels in 1..=5 {
            let b = block(levels);
            let resizes: Vec<ParsedNode> = parsed(&b)
                .into_iter()
                .filter(|n| n.op == "Resize")
                .collect();
            assert_eq!(resizes.len(), 2 * levels, "levels={levels}");
            for n in resizes {
                assert_eq!(n.inputs.len(), 4, "Resize must be (X, roi, scales, sizes)");
                assert!(!n.inputs[0].is_empty(), "Resize X input is empty");
                assert!(
                    !n.inputs[2].is_empty() || !n.inputs[3].is_empty(),
                    "Resize needs a non-empty scales or sizes input"
                );
                assert!(!n.inputs[3].is_empty(), "expected sizes in slot 3");
            }
        }
    }

    #[test]
    fn test_laplacian_resize_attributes() {
        let b = block(3);
        let mut seen = 0;
        for bytes in b.nodes() {
            if parse_node(&bytes).op != "Resize" {
                continue;
            }
            seen += 1;
            assert!(has_substr(&bytes, b"mode"), "missing mode attribute");
            assert!(has_substr(&bytes, b"nearest"), "missing nearest mode");
            assert!(
                has_substr(&bytes, b"coordinate_transformation_mode"),
                "missing coordinate_transformation_mode"
            );
            assert!(
                has_substr(&bytes, b"asymmetric"),
                "missing asymmetric coordinate transform"
            );
        }
        assert_eq!(seen, 6);
    }

    #[test]
    fn test_laplacian_no_dangling_node_inputs() {
        use std::collections::HashSet;
        for levels in 1..=5 {
            let b = block(levels);
            let mut available: HashSet<String> = HashSet::new();
            available.insert(b.input_source.clone());
            for init in b.initializers() {
                available.insert(parse_initializer_name(&init));
            }
            for bytes in b.nodes() {
                let n = parse_node(&bytes);
                for inp in &n.inputs {
                    // Empty strings are ONNX's way of omitting optional inputs.
                    if inp.is_empty() {
                        continue;
                    }
                    assert!(
                        available.contains(inp),
                        "dangling input {inp} consumed by {}",
                        n.op
                    );
                }
                for out in &n.outputs {
                    assert!(available.insert(out.clone()), "output {out} defined twice");
                }
            }
        }
    }

    #[test]
    fn test_laplacian_pyramid_build_nonempty() {
        for levels in 1..=5 {
            let b = block(levels);
            let nodes = parsed(&b);

            let pools: Vec<&ParsedNode> = nodes.iter().filter(|n| n.op == "AveragePool").collect();
            assert_eq!(pools.len(), levels, "levels={levels}");
            assert_eq!(pools[0].inputs[0], b.input_source);
            for pair in pools.windows(2) {
                assert_eq!(pair[1].inputs[0], pair[0].outputs[0], "pyramid not chained");
            }

            let subs: Vec<&ParsedNode> = nodes.iter().filter(|n| n.op == "Sub").collect();
            assert_eq!(subs.len(), levels, "one Laplacian level per scale");

            let shapes = nodes.iter().filter(|n| n.op == "Shape").count();
            assert_eq!(shapes, levels + 1, "one shape per Gaussian level");
        }
    }

    #[test]
    fn test_laplacian_graph_ends_with_reconstruction() {
        use std::collections::HashSet;
        for levels in 1..=5 {
            let b = block(levels);
            let nodes = parsed(&b);
            let last = nodes.last().expect("graph is non-empty");
            assert_eq!(last.op, "Add", "graph must end with a reconstruction add");
            assert_eq!(last.outputs, vec![b.frame_tensor.clone()]);

            let resize_outputs: HashSet<&str> = nodes
                .iter()
                .filter(|n| n.op == "Resize")
                .flat_map(|n| n.outputs.iter().map(|s| s.as_str()))
                .collect();
            assert!(
                last.inputs
                    .iter()
                    .any(|i| resize_outputs.contains(i.as_str())),
                "reconstruction must consume an upsampled level"
            );
            let lap_prefix = format!("{}/lap", b.tensor_ns());
            assert!(
                last.inputs.iter().any(|i| i.starts_with(&lap_prefix)),
                "reconstruction must consume a Laplacian level"
            );
            assert_eq!(
                nodes.iter().filter(|n| n.op == "Add").count(),
                levels,
                "one collapse add per level"
            );
        }
    }

    #[test]
    fn test_laplacian_has_input_output() {
        let b = LaplacianPyramidBlock::new();
        assert_eq!(b.input_tensors().len(), 1);
        assert_eq!(b.output_tensors().len(), 1);
    }

    #[test]
    fn test_laplacian_tensor_ns() {
        let b = LaplacianPyramidBlock::new();
        assert_eq!(b.tensor_ns(), "LaplacianPyramid");
    }

    #[test]
    fn test_laplacian_graph_output() {
        let b = LaplacianPyramidBlock::new();
        assert!(b.graph_output_name().is_some());
    }

    #[test]
    fn test_laplacian_default_levels() {
        let b = LaplacianPyramidBlock::new();
        assert_eq!(b.levels, 3);
    }
}
