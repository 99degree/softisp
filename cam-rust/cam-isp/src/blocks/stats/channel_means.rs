//! `channel_means` statistics block.

use crate::onnx::proto::Proto;
use crate::pipeline::BlockKind;
use crate::pipeline::IspBlock;

// ═══════════════════════════════════════════════════════════════════
// ChannelMeansBlock
// ═══════════════════════════════════════════════════════════════════

/// Global channel means — ReduceMean over spatial dims.
/// Output: `[1, 3]` flat tensor of (mean_R, mean_G, mean_B).
#[derive(Debug)]
pub struct ChannelMeansBlock {
    pub id: String,
    pub prev: Option<Box<dyn IspBlock>>,
    pub next: Option<Box<dyn IspBlock>>,
    pub frame_tensor: String,
    pub input_source: String,
    pub concrete_h: Option<i64>,
    pub concrete_w: Option<i64>,
    /// Reduce the frame by this factor *before* the mean, with a box filter.
    ///
    /// A channel mean is the average of every sample, so averaging a 2x2 block
    /// first and then averaging the blocks is the same number — the reduction is
    /// exact, not an approximation. What it saves is the reduction's own read of
    /// the full frame: at 4x the mean reads 1/16 as much.
    ///
    /// `1` disables it, which is what a profile that wants full-resolution
    /// statistics keeps.
    pub downscale: i64,
}

impl Default for ChannelMeansBlock {
    fn default() -> Self {
        Self::new()
    }
}

impl ChannelMeansBlock {
    pub fn new() -> Self {
        Self {
            id: "channel_means".into(),
            prev: None,
            next: None,
            frame_tensor: "ChannelMeansBlock/frame".into(),
            input_source: String::new(),
            concrete_h: None,
            concrete_w: None,
            downscale: 1,
        }
    }
    pub fn with_concrete_dims(mut self, h: i64, w: i64) -> Self {
        self.concrete_h = Some(h);
        self.concrete_w = Some(w);
        self
    }

    /// Pool factor the *shared* `StatsDownscaleBlock` applied upstream.
    ///
    /// This block does not pool: one `StatsDownscaleBlock` feeds every statistics
    /// block, so pooling here would shrink the frame a second time. The value is
    /// kept only so the declared input shape matches the tensor that arrives.
    pub fn with_downscale(mut self, factor: u32) -> Self {
        self.downscale = factor.max(1) as i64;
        self
    }
}

impl IspBlock for ChannelMeansBlock {
    fn kinds(&self) -> &'static [BlockKind] {
        &[BlockKind::ChannelMeans]
    }
    fn declared_extents(&self) -> Option<((i64, i64), (i64, i64))> {
        let (h, w) = (self.concrete_h?, self.concrete_w?);
        // Its output is `[1, 3]` — a reduction, so it shrinks to 1x1 spatially.
        Some(((h, w), (1, 1)))
    }

    fn id(&self) -> &str {
        &self.id
    }
    fn tensor_ns(&self) -> String {
        "ChannelMeansBlock".into()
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
        // The tensor that arrives is the pooled one, so `concrete_h/w` describe the
        // *source* and the declared extent is that over the shared factor.
        let f = self.downscale.max(1);
        let dims = if let (Some(h), Some(w)) = (self.concrete_h, self.concrete_w) {
            vec![
                Proto::tensor_dim_value(1),
                Proto::tensor_dim_value(3),
                Proto::tensor_dim_value((h + f - 1) / f),
                Proto::tensor_dim_value((w + f - 1) / f),
            ]
        } else {
            vec![
                Proto::tensor_dim_value(1),
                Proto::tensor_dim_value(3),
                Proto::tensor_dim_param("H"),
                Proto::tensor_dim_param("W"),
            ]
        };
        Some(Proto::value_info(&self.input_source, &dims, 1))
    }

    fn output_value_info(&self) -> Option<Vec<u8>> {
        let dims = vec![Proto::tensor_dim_value(1), Proto::tensor_dim_value(3)];
        Some(Proto::value_info(&self.frame_tensor, &dims, 1))
    }

    fn nodes(&self) -> Vec<Vec<u8>> {
        // One op. The frame arrives already pooled by `StatsDownscaleBlock`, and a
        // mean of means is the same mean — pooling here as well would shrink it
        // twice and quietly change the answer.
        vec![Proto::node(
            "ReduceMean",
            &[&self.input_source],
            &[&self.frame_tensor],
            &[
                Proto::attribute_ints("axes", &[2, 3]),
                Proto::attribute_int("keepdims", 0),
            ],
        )]
    }
    fn initializers(&self) -> Vec<Vec<u8>> {
        vec![]
    }
    fn extra_inputs(&self) -> Vec<(String, i64, Vec<i64>)> {
        vec![]
    }

    fn graph_output_name(&self) -> Option<&str> {
        Some(&self.frame_tensor)
    }
}
