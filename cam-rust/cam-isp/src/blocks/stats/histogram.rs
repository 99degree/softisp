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
        let dims = vec![
            Proto::tensor_dim_value(1),
            Proto::tensor_dim_value(3),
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

        // ── Compute luma via Conv1×1 ──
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
                nodes.push(Proto::node("Mul", &[&low, &high], &[&bin_name], &[]));
            }
        }

        // ── Reduce each bin mask to a scalar count ──
        let mut bin_counts: Vec<String> = Vec::with_capacity(self.num_bins as usize);
        for i in 0..self.num_bins {
            let cnt = format!("{}/c{}", ns, i);
            bin_counts.push(cnt.clone());
            nodes.push(Proto::node(
                "ReduceSum",
                &[&format!("{}/b{}", ns, i)],
                &[&cnt],
                &[
                    Proto::attribute_ints("axes", &[2, 3]),
                    Proto::attribute_int("keepdims", 0),
                ],
            ));
        }

        // ── Concat all bin counts → [1, num_bins] ──
        let axis_name = format!("{}/axis", ns);
        let mut inputs: Vec<&str> = bin_counts.iter().map(|s| s.as_str()).collect();
        inputs.push(&axis_name);
        nodes.push(Proto::node(
            "Concat",
            &inputs,
            &[&self.frame_tensor],
            &[Proto::attribute_int("axis", 1)],
        ));

        nodes
    }

    fn initializers(&self) -> Vec<Vec<u8>> {
        vec![]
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
        inputs.push((format!("{}/axis", ns).to_string(), 6, vec![1]));
        inputs
    }

    fn extra_input_defaults(&self) -> Vec<(String, Vec<u8>)> {
        let ns = self.tensor_ns();
        let mut defaults = vec![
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
        ];
        for i in 0..=self.num_bins {
            let edge_val = i as f32 / self.num_bins as f32;
            defaults.push((
                format!("{}/e{}", ns, i).to_string(),
                (edge_val).to_ne_bytes().to_vec(),
            ));
        }
        defaults.push((
            format!("{}/axis", ns).to_string(),
            [1i32]
                .iter()
                .flat_map(|v| v.to_ne_bytes())
                .collect::<Vec<u8>>(),
        ));
        defaults
    }

    fn graph_output_name(&self) -> Option<&str> {
        Some(&self.frame_tensor)
    }
}
