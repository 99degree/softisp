//! `histogram` statistics block.

use crate::onnx::proto::Proto;
use crate::pipeline::BlockKind;
use crate::pipeline::IspBlock;

// ═══════════════════════════════════════════════════════════════════
// CoarseHistogramBlock
// ═══════════════════════════════════════════════════════════════════

/// Coarse luminance histogram — 16 evenly-spaced bins.
///
/// Output: `[1, 16]` flat tensor of bin counts (normalised to fraction of pixels).
///
/// Uses `Less` + `GreaterOrEqual` + `ReduceSum` per bin — 16 × 3 ≈ 48 ops
/// over the full H×W tensor.  At FHD this is ~6ms on CPU, <1ms on GPU.
///
/// A full 256-bin histogram is impractical in ONNX (OneHot creates
/// 256×H×W intermediate = 2GB at FHD).  Use this coarse version for
/// AE clipping detection and use the Rust software path for full 256-bin
/// when higher resolution is needed.
#[derive(Debug)]
pub struct CoarseHistogramBlock {
    pub id: String,
    pub prev: Option<Box<dyn IspBlock>>,
    pub next: Option<Box<dyn IspBlock>>,
    pub frame_tensor: String,
    pub input_source: String,
    pub num_bins: i64,
    pub concrete_h: Option<i64>,
    pub concrete_w: Option<i64>,
}

impl CoarseHistogramBlock {
    pub fn new(num_bins: i64) -> Self {
        Self {
            id: "histogram".into(),
            prev: None,
            next: None,
            frame_tensor: "CoarseHistogramBlock/frame".into(),
            input_source: String::new(),
            num_bins: num_bins.clamp(2, 64),
            concrete_h: None,
            concrete_w: None,
        }
    }
}

impl IspBlock for CoarseHistogramBlock {
    fn kinds(&self) -> &'static [BlockKind] {
        &[BlockKind::Histogram]
    }
    fn id(&self) -> &str {
        &self.id
    }
    fn tensor_ns(&self) -> String {
        "CoarseHistogramBlock".into()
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
        // The statistics tap carries a CFA quad (4 planes), the same tensor
        // `ToneStatsBlock` and `CalibrationBlock` read.
        let dims = vec![
            Proto::tensor_dim_value(1),
            Proto::tensor_dim_value(4),
            Proto::tensor_dim_param("H"),
            Proto::tensor_dim_param("W"),
        ];
        Some(Proto::value_info(&self.input_source, &dims, 1))
    }

    fn output_value_info(&self) -> Option<Vec<u8>> {
        let dims = vec![
            Proto::tensor_dim_value(1),
            Proto::tensor_dim_value(self.num_bins),
        ];
        Some(Proto::value_info(&self.frame_tensor, &dims, 1))
    }

    fn nodes(&self) -> Vec<Vec<u8>> {
        let ns = self.tensor_ns();
        let mut nodes = Vec::new();

        // ── Compute luma via Conv1×1 (4-plane CFA → 1-channel luma) ──
        nodes.push(Proto::node(
            "Conv",
            &[
                &self.input_source,
                &format!("{}/luma_w", ns),
                &format!("{}/luma_b", ns),
            ],
            &[&format!("{}/luma", ns)],
            &[
                Proto::attribute_ints("kernel_shape", &[1, 1]),
                Proto::attribute_ints("strides", &[1, 1]),
                Proto::attribute_ints("pads", &[0, 0, 0, 0]),
            ],
        ));

        // ── For each bin: bin_value < luma <= bin_value_next ──
        // Bin edges: [0, 1/num_bins, 2/num_bins, ..., 1]
        let bin_w = 1.0 / self.num_bins as f32;
        for i in 0..self.num_bins {
            let _lo = i as f32 * bin_w;
            let _hi = (i + 1) as f32 * bin_w;
            let bin_name = format!("{}/b{}", ns, i);

            if i == 0 {
                // First bin: luma <= hi  →  Less(luma, hi)
                nodes.push(Proto::node(
                    "Less",
                    &[&format!("{}/luma", ns), &format!("{}/e{}", ns, i + 1)],
                    &[&bin_name],
                    &[],
                ));
            } else if i == self.num_bins - 1 {
                // Last bin: luma > lo  →  Greater(luma, lo)
                nodes.push(Proto::node(
                    "Greater",
                    &[&format!("{}/luma", ns), &format!("{}/e{}", ns, i)],
                    &[&bin_name],
                    &[],
                ));
            } else {
                // Inner bins: luma > lo AND luma <= hi
                let low = format!("{}/b{}_lo", ns, i);
                let high = format!("{}/b{}_hi", ns, i);
                nodes.push(Proto::node(
                    "Greater",
                    &[&format!("{}/luma", ns), &format!("{}/e{}", ns, i)],
                    &[&low],
                    &[],
                ));
                nodes.push(Proto::node(
                    "Less",
                    &[&format!("{}/luma", ns), &format!("{}/e{}", ns, i + 1)],
                    &[&high],
                    &[],
                ));
                nodes.push(Proto::node("And", &[&low, &high], &[&bin_name], &[]));
            }
        }

        // ── Reduce each bin mask to a scalar count ──
        // `Less`/`Greater`/`And` yield BOOL, and ONNX `ReduceSum` has no BOOL
        // type, so each mask is cast to FLOAT before the reduction.
        //
        // Since opset 13 `axes` is an input, not an attribute. MNN tolerates
        // the attribute, but a spec-following runtime ignores it and reduces
        // over every axis - the [1, num_bins] Concat below then has nothing to
        // concatenate along axis 1. Emit the axes as an INT64 initializer.
        let reduce_axes = format!("{}/reduce_axes", ns);
        let mut bin_counts: Vec<String> = Vec::with_capacity(self.num_bins as usize);
        for i in 0..self.num_bins {
            let cnt = format!("{}/c{}", ns, i);
            let mask_f = format!("{}/b{}_f", ns, i);
            bin_counts.push(cnt.clone());
            nodes.push(Proto::node(
                "Cast",
                &[&format!("{}/b{}", ns, i)],
                &[&mask_f],
                &[Proto::attribute_int("to", 1)],
            ));
            nodes.push(Proto::node(
                "ReduceSum",
                &[&mask_f, &reduce_axes],
                &[&cnt],
                &[Proto::attribute_int("keepdims", 0)],
            ));
        }

        // ── Concat all bin counts → [1, num_bins] ──
        // `axis` is a Concat attribute, never a data input.
        let inputs: Vec<&str> = bin_counts.iter().map(|s| s.as_str()).collect();
        nodes.push(Proto::node(
            "Concat",
            &inputs,
            &[&self.frame_tensor],
            &[Proto::attribute_int("axis", 1)],
        ));

        nodes
    }

    fn initializers(&self) -> Vec<Vec<u8>> {
        vec![Proto::tensor_proto_int64(
            &format!("{}/reduce_axes", self.tensor_ns()),
            &[2, 3],
        )]
    }

    fn extra_inputs(&self) -> Vec<(String, i64, Vec<i64>)> {
        let ns = self.tensor_ns();
        let mut inputs = vec![
            (format!("{}/luma_w", ns).to_string(), 1, vec![1, 4, 1, 1]),
            (format!("{}/luma_b", ns).to_string(), 1, vec![1]),
        ];
        for i in 0..=self.num_bins {
            inputs.push((format!("{}/e{}", ns, i).to_string(), 1, vec![]));
        }
        inputs
    }

    fn extra_input_defaults(&self) -> Vec<(String, Vec<u8>)> {
        let ns = self.tensor_ns();
        let mut defaults = vec![
            (
                format!("{}/luma_w", ns).to_string(),
                [0.25f32, 0.25, 0.25, 0.25]
                    .iter()
                    .flat_map(|v| v.to_ne_bytes())
                    .collect::<Vec<u8>>(),
            ),
            (
                format!("{}/luma_b", ns).to_string(),
                [0.0f32]
                    .iter()
                    .flat_map(|v| v.to_ne_bytes())
                    .collect::<Vec<u8>>(),
            ),
        ];
        for i in 0..=self.num_bins {
            let edge_val = i as f32 / self.num_bins as f32;
            defaults.push((
                format!("{}/e{}", ns, i).to_string(),
                (edge_val).to_ne_bytes().to_vec(),
            ));
        }
        defaults
    }

    fn graph_output_name(&self) -> Option<&str> {
        Some(&self.frame_tensor)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::HashMap;

    struct TestNode {
        op: String,
        inputs: Vec<String>,
        outputs: Vec<String>,
        attrs: Vec<Vec<u8>>,
    }

    fn read_varint(buf: &[u8], i: &mut usize) -> u64 {
        let mut value = 0u64;
        let mut shift = 0;
        loop {
            let b = buf[*i];
            *i += 1;
            value |= ((b & 0x7f) as u64) << shift;
            if b & 0x80 == 0 {
                return value;
            }
            shift += 7;
        }
    }

    /// Minimal protobuf walker: `(field, wire, payload)` in wire order.
    fn fields(bytes: &[u8]) -> Vec<(u64, u64, Vec<u8>)> {
        let mut out = Vec::new();
        let mut i = 0;
        while i < bytes.len() {
            let key = read_varint(bytes, &mut i);
            let (field, wire) = (key >> 3, key & 7);
            match wire {
                0 => {
                    let start = i;
                    read_varint(bytes, &mut i);
                    out.push((field, wire, bytes[start..i].to_vec()));
                }
                2 => {
                    let len = read_varint(bytes, &mut i) as usize;
                    out.push((field, wire, bytes[i..i + len].to_vec()));
                    i += len;
                }
                5 => {
                    out.push((field, wire, bytes[i..i + 4].to_vec()));
                    i += 4;
                }
                other => panic!("unexpected wire type {other}"),
            }
        }
        out
    }

    fn as_string(bytes: &[u8]) -> String {
        String::from_utf8(bytes.to_vec()).unwrap()
    }

    fn parse_node(bytes: &[u8]) -> TestNode {
        let f = fields(bytes);
        TestNode {
            op: as_string(&f.iter().find(|x| x.0 == 4).expect("op_type").2),
            inputs: f
                .iter()
                .filter(|x| x.0 == 1)
                .map(|x| as_string(&x.2))
                .collect(),
            outputs: f
                .iter()
                .filter(|x| x.0 == 2)
                .map(|x| as_string(&x.2))
                .collect(),
            attrs: f.iter().filter(|x| x.0 == 5).map(|x| x.2.clone()).collect(),
        }
    }

    fn attr_names(attr: &[u8]) -> Vec<String> {
        fields(attr)
            .iter()
            .filter(|x| x.0 == 1 && x.1 == 2)
            .map(|x| as_string(&x.2))
            .collect()
    }

    fn nodes_of(b: &CoarseHistogramBlock) -> Vec<TestNode> {
        b.nodes().iter().map(|n| parse_node(n)).collect()
    }

    #[test]
    fn histogram_luma_conv_matches_input_channels() {
        let b = CoarseHistogramBlock::new(16);
        let conv = nodes_of(&b)
            .into_iter()
            .find(|n| n.op == "Conv")
            .expect("Conv");
        let w_name = &conv.inputs[1];
        let dims = b
            .extra_inputs()
            .into_iter()
            .find(|(n, _, _)| n == w_name)
            .expect("luma weight declared")
            .2;
        assert_eq!(
            dims,
            vec![1, 4, 1, 1],
            "Conv weight must match the 4-plane CFA input"
        );
        let default = b
            .extra_input_defaults()
            .into_iter()
            .find(|(n, _)| n == w_name)
            .expect("luma weight default")
            .1;
        assert_eq!(default.len(), 4 * 4, "four f32 luma weights");
    }

    #[test]
    fn histogram_reduce_sums_consume_float_masks() {
        let nodes = nodes_of(&CoarseHistogramBlock::new(8));
        let mut producer: HashMap<&str, &str> = HashMap::new();
        for n in &nodes {
            for o in &n.outputs {
                producer.insert(o.as_str(), n.op.as_str());
            }
        }
        let reduces: Vec<&TestNode> = nodes.iter().filter(|n| n.op == "ReduceSum").collect();
        assert_eq!(reduces.len(), 8);
        for r in reduces {
            let src = r.inputs[0].as_str();
            assert_eq!(
                producer.get(src).copied(),
                Some("Cast"),
                "ReduceSum({src}) must read a FLOAT mask, not BOOL"
            );
            assert_eq!(
                r.inputs.len(),
                2,
                "ReduceSum must take axes as an input at opset 13"
            );
            assert!(
                !r.attrs
                    .iter()
                    .any(|a| attr_names(a).iter().any(|n| n == "axes")),
                "ReduceSum must not carry an axes attribute"
            );
        }
        assert!(
            !nodes.iter().any(|n| n.op == "Mul"),
            "BOOL masks must be combined with And, not Mul"
        );
    }

    #[test]
    fn histogram_concat_axis_is_an_attribute() {
        let b = CoarseHistogramBlock::new(16);
        let concat = nodes_of(&b)
            .into_iter()
            .find(|n| n.op == "Concat")
            .expect("Concat");
        assert_eq!(
            concat.inputs.len(),
            16,
            "Concat takes only the 16 bin counts"
        );
        assert_eq!(concat.outputs, vec![b.frame_tensor.clone()]);
        assert!(
            concat
                .attrs
                .iter()
                .any(|a| attr_names(a).iter().any(|n| n == "axis")),
            "Concat axis must be an attribute"
        );
        assert!(
            !concat.inputs.iter().any(|i| i.ends_with("/axis")),
            "axis must not be a data input"
        );
    }
}
