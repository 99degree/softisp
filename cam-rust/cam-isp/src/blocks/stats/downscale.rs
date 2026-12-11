//! `downscale` statistics block.

use crate::onnx::proto::Proto;
use crate::pipeline::BlockKind;
use crate::pipeline::IspBlock;

// ═══════════════════════════════════════════════════════════════════
// StatsDownscaleBlock
// ═══════════════════════════════════════════════════════════════════

/// The one downscale the statistics share.
///
/// Every statistics block reads the same reduced tensor instead of each shrinking
/// the frame for itself. Four blocks each pooling a 4K frame is four traversals of
/// it; one pool followed by four reductions of a 1/16 tensor is one traversal.
///
/// Channel-agnostic on purpose: `AveragePool` with a spatial kernel keeps whatever
/// plane count it is given, so the same block serves the 3-plane RGB consumers and
/// the 4-plane CFA ones (`CalibrationBlock`) without a reshape.
#[derive(Debug)]
pub struct StatsDownscaleBlock {
    pub id: String,
    pub prev: Option<Box<dyn IspBlock>>,
    pub next: Option<Box<dyn IspBlock>>,
    pub frame_tensor: String,
    pub input_source: String,
    /// Pool factor: output is `1/factor` of the input in each spatial axis.
    pub factor: i64,
    pub in_h: Option<i64>,
    pub in_w: Option<i64>,
    /// Plane count of the tensor being reduced, for the declared shape.
    pub channels: i64,
}

impl StatsDownscaleBlock {
    pub fn new(factor: i64, channels: i64) -> Self {
        Self {
            id: "stats_downscale".into(),
            prev: None,
            next: None,
            frame_tensor: "StatsDownscaleBlock/frame".into(),
            input_source: String::new(),
            factor: factor.max(1),
            in_h: None,
            in_w: None,
            channels: channels.max(1),
        }
    }

    pub fn with_concrete_dims(mut self, h: i64, w: i64) -> Self {
        self.in_h = Some(h);
        self.in_w = Some(w);
        self
    }

    /// Output extent in each spatial axis, rounded up like `ceil_mode` does.
    pub fn out_dims(&self) -> (i64, i64) {
        let f = self.factor.max(1);
        let h = self.in_h.map(|h| (h + f - 1) / f).unwrap_or(0);
        let w = self.in_w.map(|w| (w + f - 1) / f).unwrap_or(0);
        (h.max(1), w.max(1))
    }
}

impl IspBlock for StatsDownscaleBlock {
    fn kinds(&self) -> &'static [BlockKind] {
        &[BlockKind::StatsDownscale]
    }
    fn id(&self) -> &str {
        &self.id
    }
    fn tensor_ns(&self) -> String {
        "StatsDownscaleBlock".into()
    }
    fn is_stats_preprocess(&self) -> bool {
        true
    }
    fn frame_tensor(&self) -> Option<&str> {
        Some(&self.frame_tensor)
    }
    fn input_source(&self) -> Option<&str> {
        if self.input_source.is_empty() {
            None
        } else {
            Some(&self.input_source)
        }
    }
    fn set_input_source(&mut self, name: &str) {
        self.input_source = name.to_string();
    }
    fn prev(&self) -> Option<&Box<dyn IspBlock>> {
        self.prev.as_ref()
    }
    fn set_prev(&mut self, b: Box<dyn IspBlock>) {
        self.prev = Some(b);
    }
    fn next(&self) -> Option<&Box<dyn IspBlock>> {
        self.next.as_ref()
    }
    fn set_next(&mut self, b: Box<dyn IspBlock>) {
        self.next = Some(b);
    }
    fn input_tensors(&self) -> Vec<String> {
        vec![self.input_source.clone()]
    }
    fn output_tensors(&self) -> Vec<String> {
        vec![self.frame_tensor.clone()]
    }

    fn input_value_info(&self) -> Option<Vec<u8>> {
        let dims: Vec<Vec<u8>> = match (self.in_h, self.in_w) {
            (Some(h), Some(w)) => vec![
                Proto::tensor_dim_value(1),
                Proto::tensor_dim_value(self.channels),
                Proto::tensor_dim_value(h),
                Proto::tensor_dim_value(w),
            ],
            _ => vec![
                Proto::tensor_dim_value(1),
                Proto::tensor_dim_value(self.channels),
                Proto::tensor_dim_param("H"),
                Proto::tensor_dim_param("W"),
            ],
        };
        Some(Proto::value_info(&self.input_source, &dims, 1))
    }

    fn output_value_info(&self) -> Option<Vec<u8>> {
        let (oh, ow) = self.out_dims();
        Some(Proto::value_info(
            &self.frame_tensor,
            &[
                Proto::tensor_dim_value(1),
                Proto::tensor_dim_value(self.channels),
                Proto::tensor_dim_value(oh),
                Proto::tensor_dim_value(ow),
            ],
            1,
        ))
    }

    fn declared_extents(&self) -> Option<((i64, i64), (i64, i64))> {
        let (ih, iw) = (self.in_h?, self.in_w?);
        Some(((ih, iw), self.out_dims()))
    }

    fn nodes(&self) -> Vec<Vec<u8>> {
        vec![Proto::node(
            "AveragePool",
            &[&self.input_source],
            &[&self.frame_tensor],
            &[
                // Spatial kernel and stride equal to the factor: each output pixel
                // is the mean of one f×f block. A mean is exact under that filter, so
                // the reductions downstream compute the same numbers from fewer
                // samples — this is a cheaper input, not an approximation.
                Proto::attribute_ints("kernel_shape", &[self.factor, self.factor]),
                Proto::attribute_ints("strides", &[self.factor, self.factor]),
                Proto::attribute_ints("pads", &[0, 0, 0, 0]),
                Proto::attribute_int("ceil_mode", 1),
                // Pools each channel independently, so the plane count is carried
                // through whatever the input had.
                Proto::attribute_int("count_include_pad", 0),
            ],
        )]
    }
}
