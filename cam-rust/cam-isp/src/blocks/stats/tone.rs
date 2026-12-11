//! `tone` statistics block.

use crate::onnx::proto::Proto;
use crate::pipeline::BlockKind;
use crate::pipeline::IspBlock;

// ═══════════════════════════════════════════════════════════════════
// ToneStatsBlock
// ═══════════════════════════════════════════════════════════════════

/// Tone statistics block — luma mean, min, max, clipped, shadows, count.
///
/// Output: `[6]` flat tensor:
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
        let dims = vec![Proto::tensor_dim_value(6)];
        Some(Proto::value_info(&self.frame_tensor, &dims, 1))
    }

    fn nodes(&self) -> Vec<Vec<u8>> {
        let ns = self.tensor_ns();

        // The frame arrives already pooled by `StatsDownscaleBlock`, so the luma
        // conv and every reduction below it walk the reduced grid directly.
        let stat_input = self.input_source.as_str();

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
                &[&format!("{}/luma", ns)],
                &[&format!("{}/mean", ns)],
                &[
                    Proto::attribute_ints("axes", &[2, 3]),
                    Proto::attribute_int("keepdims", 0),
                ],
            ),
            // ── Min luma ──
            Proto::node(
                "ReduceMin",
                &[&format!("{}/luma", ns)],
                &[&format!("{}/min", ns)],
                &[
                    Proto::attribute_ints("axes", &[2, 3]),
                    Proto::attribute_int("keepdims", 0),
                ],
            ),
            // ── Max luma ──
            Proto::node(
                "ReduceMax",
                &[&format!("{}/luma", ns)],
                &[&format!("{}/max", ns)],
                &[
                    Proto::attribute_ints("axes", &[2, 3]),
                    Proto::attribute_int("keepdims", 0),
                ],
            ),
            // ── Clipped mask (luma > 0.95) ──
            Proto::node(
                "Greater",
                &[&format!("{}/luma", ns), &format!("{}/clip_thresh", ns)],
                &[&format!("{}/clip_mask", ns)],
                &[],
            ),
            Proto::node(
                "ReduceSum",
                &[&format!("{}/clip_mask", ns)],
                &[&format!("{}/clip_cnt", ns)],
                &[
                    Proto::attribute_ints("axes", &[2, 3]),
                    Proto::attribute_int("keepdims", 0),
                ],
            ),
            // ── Shadow mask (luma < 0.05) ──
            Proto::node(
                "Less",
                &[&format!("{}/luma", ns), &format!("{}/shadow_thresh", ns)],
                &[&format!("{}/shadow_mask", ns)],
                &[],
            ),
            Proto::node(
                "ReduceSum",
                &[&format!("{}/shadow_mask", ns)],
                &[&format!("{}/shadow_cnt", ns)],
                &[
                    Proto::attribute_ints("axes", &[2, 3]),
                    Proto::attribute_int("keepdims", 0),
                ],
            ),
            // ── Total pixel count ──
            //
            // `Size` has no Vulkan creator but needs none: MNN's `GeometrySize`
            // computes it at *geometry* time from the extents and writes the count
            // into a host int, so it never becomes a runtime command and arrives
            // without a dispatch or a copy.
            Proto::node(
                "Size",
                &[&format!("{}/luma", ns)],
                &[&format!("{}/total_px", ns)],
                &[],
            ),
            // ── Concat into [6] output ──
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
        vec![]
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
