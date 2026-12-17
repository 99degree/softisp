//! `tone` statistics block.

use crate::onnx::proto::Proto;
use crate::pipeline::BlockKind;
use crate::pipeline::IspBlock;

// ═══════════════════════════════════════════════════════════════════
// ToneStatsBlock
// ═══════════════════════════════════════════════════════════════════

/// Tone statistics block — luma mean, min, max, clipped, shadows, count.
///
/// Output: `[1, 6]` tensor (six values, flattened by the consumer):
///   `[0]` mean luma
///   `[1]` min luma
///   `[2]` max luma
///   `[3]` clipped fraction (pixels > 0.95)
///   `[4]` shadow fraction (pixels < 0.05)
///   `[5]` total pixel count
///
/// Used by AE for exposure metering and tone mapping.
/// All statistics are derived from luminance: L = 0.299R + 0.587G + 0.114B
#[derive(Debug)]
pub struct ToneStatsBlock {
    pub id: String,
    pub prev: Option<Box<dyn IspBlock>>,
    pub next: Option<Box<dyn IspBlock>>,
    pub frame_tensor: String,
    pub input_source: String,
    pub concrete_h: Option<i64>,
    pub concrete_w: Option<i64>,
    /// Box-average the frame by this factor before the luma reduction.
    ///
    /// Mean, min, max and variance of luma survive a box filter: averaging blocks
    /// first and then reducing is the same mean, and the order statistics of a
    /// smooth image barely move. What it saves is the per-pixel luma conv over the
    /// whole frame.
    ///
    /// `1` disables it.
    pub downscale: i64,
}

impl Default for ToneStatsBlock {
    fn default() -> Self {
        Self::new()
    }
}

impl ToneStatsBlock {
    pub fn new() -> Self {
        Self {
            id: "tone_stats".into(),
            prev: None,
            next: None,
            frame_tensor: "ToneStatsBlock/frame".into(),
            input_source: String::new(),
            concrete_h: None,
            concrete_w: None,
            downscale: 1,
        }
    }

    /// Declare the frame size this block reads, so its value-info is concrete.
    pub fn with_concrete_dims(mut self, h: i64, w: i64) -> Self {
        self.concrete_h = Some(h);
        self.concrete_w = Some(w);
        self
    }

    /// Pool factor the *shared* `StatsDownscaleBlock` applied upstream.
    ///
    /// Kept so the declared input shape matches the tensor that arrives; this block
    /// does not pool, because one shared downscale feeds every statistics block.
    pub fn with_downscale(mut self, factor: u32) -> Self {
        self.downscale = factor.max(1) as i64;
        self
    }
}

impl IspBlock for ToneStatsBlock {
    fn kinds(&self) -> &'static [BlockKind] {
        &[BlockKind::ToneStats]
    }
    fn declared_extents(&self) -> Option<((i64, i64), (i64, i64))> {
        let (h, w) = (self.concrete_h?, self.concrete_w?);
        Some(((h, w), (1, 1)))
    }

    fn id(&self) -> &str {
        &self.id
    }
    fn tensor_ns(&self) -> String {
        "ToneStatsBlock".into()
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
        // The tensor that arrives is the pooled one: `concrete_h/w` describe the
        // source, the declared extent is that over the shared factor.
        let f = self.downscale.max(1);
        let dims = if let (Some(h), Some(w)) = (self.concrete_h, self.concrete_w) {
            vec![
                Proto::tensor_dim_value(1),
                Proto::tensor_dim_value(4),
                Proto::tensor_dim_value((h + f - 1) / f),
                Proto::tensor_dim_value((w + f - 1) / f),
            ]
        } else {
            vec![
                Proto::tensor_dim_value(1),
                Proto::tensor_dim_value(4),
                Proto::tensor_dim_param("H"),
                Proto::tensor_dim_param("W"),
            ]
        };
        Some(Proto::value_info(&self.input_source, &dims, 1))
    }

    fn output_value_info(&self) -> Option<Vec<u8>> {
        let dims = vec![Proto::tensor_dim_value(1), Proto::tensor_dim_value(6)];
        Some(Proto::value_info(&self.frame_tensor, &dims, 1))
    }

    fn nodes(&self) -> Vec<Vec<u8>> {
        let ns = self.tensor_ns();

        // The frame arrives already pooled by `StatsDownscaleBlock`, so the luma
        // conv and every reduction below it walk the reduced grid directly.
        let stat_input = self.input_source.as_str();

        // Since opset 18 (13 for ReduceSum) the reduction axes are an *input*,
        // not an attribute. MNN tolerates the attribute, but a spec-following
        // runtime ignores it and reduces over every axis - a [1,1,H,W] frame
        // then collapses to a rank-0 scalar and the Concat below cannot unify
        // its inputs. Emit the axes as an INT64 initializer (see display.rs).
        let reduce_axes = format!("{}/reduce_axes", ns);

        let mut nodes: Vec<Vec<u8>> = Vec::new();

        // Luma weights as a Conv1×1: [1, 3, 1, 1]
        // L = 0.299R + 0.587G + 0.114B
        nodes.extend(vec![
            Proto::node(
                "Conv",
                &[
                    stat_input,
                    &format!("{}/luma_w", ns),
                    &format!("{}/luma_b", ns),
                ],
                &[&format!("{}/luma", ns)],
                &[
                    Proto::attribute_ints("kernel_shape", &[1, 1]),
                    Proto::attribute_ints("strides", &[1, 1]),
                    Proto::attribute_ints("pads", &[0, 0, 0, 0]),
                ],
            ),
            // ── Mean luma ──
            Proto::node(
                "ReduceMean",
                &[&format!("{}/luma", ns), &reduce_axes],
                &[&format!("{}/mean", ns)],
                &[Proto::attribute_int("keepdims", 0)],
            ),
            // ── Min luma ──
            Proto::node(
                "ReduceMin",
                &[&format!("{}/luma", ns), &reduce_axes],
                &[&format!("{}/min", ns)],
                &[Proto::attribute_int("keepdims", 0)],
            ),
            // ── Max luma ──
            Proto::node(
                "ReduceMax",
                &[&format!("{}/luma", ns), &reduce_axes],
                &[&format!("{}/max", ns)],
                &[Proto::attribute_int("keepdims", 0)],
            ),
            // ── Clipped mask (luma > 0.95) ──
            Proto::node(
                "Greater",
                &[&format!("{}/luma", ns), &format!("{}/clip_thresh", ns)],
                &[&format!("{}/clip_mask", ns)],
                &[],
            ),
            // `Greater` yields BOOL, and ONNX `ReduceSum` has no BOOL type:
            // cast the mask to FLOAT before reducing it.
            Proto::node(
                "Cast",
                &[&format!("{}/clip_mask", ns)],
                &[&format!("{}/clip_mask_f", ns)],
                &[Proto::attribute_int("to", 1)],
            ),
            Proto::node(
                "ReduceSum",
                &[&format!("{}/clip_mask_f", ns), &reduce_axes],
                &[&format!("{}/clip_cnt", ns)],
                &[Proto::attribute_int("keepdims", 0)],
            ),
            // ── Shadow mask (luma < 0.05) ──
            Proto::node(
                "Less",
                &[&format!("{}/luma", ns), &format!("{}/shadow_thresh", ns)],
                &[&format!("{}/shadow_mask", ns)],
                &[],
            ),
            Proto::node(
                "Cast",
                &[&format!("{}/shadow_mask", ns)],
                &[&format!("{}/shadow_mask_f", ns)],
                &[Proto::attribute_int("to", 1)],
            ),
            Proto::node(
                "ReduceSum",
                &[&format!("{}/shadow_mask_f", ns), &reduce_axes],
                &[&format!("{}/shadow_cnt", ns)],
                &[Proto::attribute_int("keepdims", 0)],
            ),
            // ── Total pixel count ──
            //
            // `Size` has no Vulkan creator but needs none: MNN's `GeometrySize`
            // computes it at *geometry* time from the extents and writes the count
            // into a host int, so it never becomes a runtime command and arrives
            // without a dispatch or a copy.
            //
            // `Size` yields an INT64 scalar, but every other Concat input is a
            // FLOAT `[1, 1]` tensor. Cast to FLOAT and reshape to `[1, 1]` so the
            // types and ranks match (the shape is a baked initializer).
            Proto::node(
                "Size",
                &[&format!("{}/luma", ns)],
                &[&format!("{}/total_px_i64", ns)],
                &[],
            ),
            Proto::node(
                "Cast",
                &[&format!("{}/total_px_i64", ns)],
                &[&format!("{}/total_px_f", ns)],
                &[Proto::attribute_int("to", 1)],
            ),
            Proto::node(
                "Reshape",
                &[
                    &format!("{}/total_px_f", ns),
                    &format!("{}/total_px_shape", ns),
                ],
                &[&format!("{}/total_px", ns)],
                &[],
            ),
            // ── Concat into [1, 6] output ──
            Proto::node(
                "Concat",
                &[
                    &format!("{}/mean", ns),
                    &format!("{}/min", ns),
                    &format!("{}/max", ns),
                    &format!("{}/clip_cnt", ns),
                    &format!("{}/shadow_cnt", ns),
                    &format!("{}/total_px", ns),
                ],
                &[&self.frame_tensor],
                &[Proto::attribute_int("axis", 1)],
            ),
        ]);
        nodes
    }

    fn initializers(&self) -> Vec<Vec<u8>> {
        // Reshape target for the `Size` scalar → `[1, 1]`. MNN reads it while
        // propagating shapes, so it must be an initializer, not a runtime input.
        // The reduction axes are an input too (opset 18): spatial axes [2, 3].
        let ns = self.tensor_ns();
        vec![
            Proto::tensor_proto_int64(&format!("{}/total_px_shape", ns), &[1, 1]),
            Proto::tensor_proto_int64(&format!("{}/reduce_axes", ns), &[2, 3]),
        ]
    }

    fn extra_inputs(&self) -> Vec<(String, i64, Vec<i64>)> {
        let ns = self.tensor_ns();
        vec![
            (format!("{}/luma_w", ns).to_string(), 1, vec![1, 4, 1, 1]),
            (format!("{}/luma_b", ns).to_string(), 1, vec![1]),
            (format!("{}/clip_thresh", ns).to_string(), 1, vec![]),
            (format!("{}/shadow_thresh", ns).to_string(), 1, vec![]),
        ]
    }

    fn extra_input_defaults(&self) -> Vec<(String, Vec<u8>)> {
        let ns = self.tensor_ns();
        vec![
            (
                format!("{}/luma_w", ns).to_string(),
                [0.25f32, 0.25f32, 0.25f32, 0.25f32]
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
            (
                format!("{}/clip_thresh", ns).to_string(),
                (0.95f32).to_ne_bytes().to_vec(),
            ),
            (
                format!("{}/shadow_thresh", ns).to_string(),
                (0.05f32).to_ne_bytes().to_vec(),
            ),
        ]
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

    fn value_info_dims(vi: &[u8]) -> Vec<i64> {
        let f = fields(vi);
        let type_proto = f.iter().find(|x| x.0 == 2).expect("type").2.clone();
        let tensor = fields(&type_proto)
            .into_iter()
            .find(|x| x.0 == 1)
            .expect("tensor type")
            .2;
        let shape = fields(&tensor)
            .into_iter()
            .find(|x| x.0 == 2)
            .expect("shape")
            .2;
        fields(&shape)
            .iter()
            .filter(|x| x.0 == 1)
            .map(|d| {
                let v = fields(&d.2)
                    .into_iter()
                    .find(|x| x.0 == 1)
                    .expect("dim_value")
                    .2;
                let mut i = 0;
                read_varint(&v, &mut i) as i64
            })
            .collect()
    }

    fn nodes_of(b: &ToneStatsBlock) -> Vec<TestNode> {
        b.nodes().iter().map(|n| parse_node(n)).collect()
    }

    #[test]
    fn tone_reduce_sums_consume_float_masks() {
        let nodes = nodes_of(&ToneStatsBlock::new());
        let mut producer: HashMap<&str, &str> = HashMap::new();
        for n in &nodes {
            for o in &n.outputs {
                producer.insert(o.as_str(), n.op.as_str());
            }
        }
        let reduces: Vec<&TestNode> = nodes.iter().filter(|n| n.op == "ReduceSum").collect();
        assert_eq!(reduces.len(), 2);
        for r in reduces {
            let src = r.inputs[0].as_str();
            assert_eq!(
                producer.get(src).copied(),
                Some("Cast"),
                "ReduceSum({src}) must read a FLOAT mask, not BOOL"
            );
        }
    }

    #[test]
    fn tone_reduces_take_axes_as_input() {
        let b = ToneStatsBlock::new();
        let nodes = nodes_of(&b);
        let init_names: Vec<String> = b
            .initializers()
            .iter()
            .map(|t| {
                as_string(
                    &fields(t)
                        .into_iter()
                        .find(|x| x.0 == 8 && x.1 == 2)
                        .expect("initializer name")
                        .2,
                )
            })
            .collect();
        let reduces: Vec<&TestNode> = nodes
            .iter()
            .filter(|n| n.op.starts_with("Reduce"))
            .collect();
        assert_eq!(reduces.len(), 5);
        for r in reduces {
            assert_eq!(
                r.inputs.len(),
                2,
                "{} must take axes as an input at opset 18",
                r.op
            );
            assert!(
                init_names.contains(&r.inputs[1]),
                "{} axes must be a baked initializer",
                r.op
            );
            assert!(
                !r.attrs
                    .iter()
                    .any(|a| attr_names(a).iter().any(|n| n == "axes")),
                "{} must not carry an axes attribute",
                r.op
            );
        }
    }

    #[test]
    fn tone_total_pixels_is_float_rank2() {
        let b = ToneStatsBlock::new();
        let nodes = nodes_of(&b);
        let concat = nodes.iter().find(|n| n.op == "Concat").expect("Concat");
        let total = concat.inputs.last().expect("total_px input");

        let reshape = nodes
            .iter()
            .find(|n| n.outputs.contains(total))
            .expect("total_px must be reshaped to rank 2");
        assert_eq!(reshape.op, "Reshape");

        let cast = nodes
            .iter()
            .find(|n| n.outputs.contains(&reshape.inputs[0]))
            .expect("Size output must be cast");
        assert_eq!(cast.op, "Cast");

        let size = nodes
            .iter()
            .find(|n| n.outputs.contains(&cast.inputs[0]))
            .expect("cast input must be Size");
        assert_eq!(size.op, "Size");

        let shape_name = &reshape.inputs[1];
        let init_names: Vec<String> = b
            .initializers()
            .iter()
            .map(|t| {
                as_string(
                    &fields(t)
                        .into_iter()
                        .find(|x| x.0 == 8 && x.1 == 2)
                        .expect("initializer name")
                        .2,
                )
            })
            .collect();
        assert!(
            init_names.contains(shape_name),
            "Reshape shape {shape_name} must be a baked initializer"
        );
    }

    #[test]
    fn tone_concat_is_six_wide_with_axis_attribute() {
        let b = ToneStatsBlock::new();
        let concat = nodes_of(&b)
            .into_iter()
            .find(|n| n.op == "Concat")
            .expect("Concat");
        assert_eq!(concat.inputs.len(), 6);
        assert_eq!(concat.outputs, vec![b.frame_tensor.clone()]);
        assert!(
            concat
                .attrs
                .iter()
                .any(|a| attr_names(a).iter().any(|n| n == "axis")),
            "Concat axis must be an attribute"
        );
        let dims = value_info_dims(&b.output_value_info().unwrap());
        assert_eq!(dims, vec![1, 6], "declared output must match Concat");
    }
}
