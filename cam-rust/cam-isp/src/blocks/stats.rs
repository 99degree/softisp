//! ONNX-based statistics blocks for ISP controller feedback.
//!
//! These blocks compute AWB/AE statistics from tone-mapped RGB data
//! and produce tensors that the IspController reads for parameter
//! estimation (white balance gains, exposure, tone curve).
//!
//! Blocks:
//! - `ZoneStatsBlock` — per-zone RGB means `[1, 3, rows, cols]`
//! - `ChannelMeansBlock` — global channel means `[1, 3]`
//! - `ToneStatsBlock` — luma mean, min, max, clipped/shadows `[6]`
//! - `CoarseHistogramBlock` — 16-bin luminance histogram `[16]`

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

// ═══════════════════════════════════════════════════════════════════
// ZoneStatsBlock
// ═══════════════════════════════════════════════════════════════════

/// Zone statistics block — per-zone RGB averages via AveragePool.
///
/// Graph: AveragePool(kernel=H/rows, stride=H/rows) → `[1, 3, rows, cols]`
///
/// Kernel sizes are computed from concrete dims set via `with_concrete_dims()`.
/// The pipeline builder passes the target resolution at model-build time,
/// so kernels adapt to landscape vs portrait orientation automatically.
///
/// Used for multi-illuminant AWB.  48 zones (6×8) is typical for FHD.
#[derive(Debug)]
pub struct ZoneStatsBlock {
    pub id: String,
    pub prev: Option<Box<dyn IspBlock>>,
    pub next: Option<Box<dyn IspBlock>>,
    pub frame_tensor: String,
    pub input_source: String,
    pub zone_rows: i64,
    pub zone_cols: i64,
    pub concrete_h: Option<i64>,
    pub concrete_w: Option<i64>,
}

impl ZoneStatsBlock {
    pub fn new(rows: i64, cols: i64) -> Self {
        Self {
            id: "zone_stats".into(),
            prev: None,
            next: None,
            frame_tensor: "ZoneStatsBlock/frame".into(),
            input_source: String::new(),
            zone_rows: rows,
            zone_cols: cols,
            concrete_h: None,
            concrete_w: None,
        }
    }
    /// Size of the tensor this block reads — not of the sensor frame.
    ///
    /// `kernel_h()`/`kernel_w()` divide this by the zone counts, so it has to
    /// describe the tensor actually handed to the block. When the statistics share
    /// one `StatsDownscaleBlock`, that is the *reduced* frame: passing the sensor
    /// size here makes the kernel too large and the zones come out the wrong size,
    /// with nothing in the graph saying so.
    pub fn with_concrete_dims(mut self, h: i64, w: i64) -> Self {
        self.concrete_h = Some(h);
        self.concrete_w = Some(w);
        self
    }
    /// Kernel height = input_h / zone_rows  (e.g. 1080/6 = 180 @ FHD landscape)
    fn kernel_h(&self) -> i64 {
        self.concrete_h
            .map_or(1, |h| ((h + self.zone_rows - 1) / self.zone_rows).max(1))
    }
    /// Kernel width  = ceil(input_w / zone_cols).
    /// Uses ceil division so the full frame is covered even when resolution
    /// doesn't divide evenly (e.g. 1900/8 → 238, not 237).
    fn kernel_w(&self) -> i64 {
        self.concrete_w
            .map_or(1, |w| ((w + self.zone_cols - 1) / self.zone_cols).max(1))
    }
}

impl IspBlock for ZoneStatsBlock {
    fn kinds(&self) -> &'static [BlockKind] {
        &[BlockKind::ZoneStats]
    }
    fn declared_extents(&self) -> Option<((i64, i64), (i64, i64))> {
        let (h, w) = (self.concrete_h?, self.concrete_w?);
        Some(((h, w), (self.zone_rows, self.zone_cols)))
    }

    fn id(&self) -> &str {
        &self.id
    }
    fn tensor_ns(&self) -> String {
        "ZoneStatsBlock".into()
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
            Proto::tensor_dim_value(3),
            Proto::tensor_dim_value(self.zone_rows),
            Proto::tensor_dim_value(self.zone_cols),
        ];
        Some(Proto::value_info(&self.frame_tensor, &dims, 1))
    }

    fn nodes(&self) -> Vec<Vec<u8>> {
        vec![Proto::node(
            "AveragePool",
            &[&self.input_source],
            &[&self.frame_tensor],
            &[
                Proto::attribute_ints("kernel_shape", &[self.kernel_h(), self.kernel_w()]),
                Proto::attribute_ints("strides", &[self.kernel_h(), self.kernel_w()]),
                Proto::attribute_int("ceil_mode", 1),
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

// ═══════════════════════════════════════════════════════════════════
// CalibrationBlock — quad-level Bayer stats for AF/learner
// ═══════════════════════════════════════════════════════════════════

/// Calibration statistics block — quad-level Bayer stats for AF + learner.
///
/// Input:  `[1, 4, H, W]`  Bayer quadrants (from aux_hook_src or its downscale)
/// Output: `[1, 24]`       calibration stats matching CalibrationStats layout:
///   `[0:4]`   quad_means     — mean of each quad channel
///   `[4:8]`   quad_vars      — variance per quad (used by AF focus metric)
///   `[8:12]`  quad_mins      — min per quad
///   `[12:16]` quad_maxs      — max per quad
///   `[16:20]` quad_ranges    — (max-min)/(max+ε) per quad
///   `[20]`    frame_lum      — mean of 4 quad means
///   `[21]`    frame_noise    — mean of 4 quad vars
///   `[22]`    frame_min      — min across all quads
///   `[23]`    frame_max      — max across all quads
///
/// Graph: var = E[X²] - E[X]² (linearity of variance)
#[derive(Debug)]
pub struct CalibrationBlock {
    pub id: String,
    pub prev: Option<Box<dyn IspBlock>>,
    pub next: Option<Box<dyn IspBlock>>,
    pub frame_tensor: String,
    pub input_source: String,
    pub concrete_h: Option<i64>,
    pub concrete_w: Option<i64>,
}

impl Default for CalibrationBlock {
    fn default() -> Self {
        Self::new()
    }
}

impl CalibrationBlock {
    pub fn new() -> Self {
        Self {
            id: "calibration".into(),
            prev: None,
            next: None,
            frame_tensor: "CalibrationBlock/frame".into(),
            input_source: String::new(),
            concrete_h: None,
            concrete_w: None,
        }
    }
    pub fn with_concrete_dims(mut self, h: i64, w: i64) -> Self {
        self.concrete_h = Some(h);
        self.concrete_w = Some(w);
        self
    }
}

impl IspBlock for CalibrationBlock {
    fn kinds(&self) -> &'static [BlockKind] {
        &[BlockKind::Calibration]
    }
    fn declared_extents(&self) -> Option<((i64, i64), (i64, i64))> {
        let (h, w) = (self.concrete_h?, self.concrete_w?);
        Some(((h, w), (1, 1)))
    }

    fn id(&self) -> &str {
        &self.id
    }
    fn tensor_ns(&self) -> String {
        "CalibrationBlock".into()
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
        let dims = if let (Some(h), Some(w)) = (self.concrete_h, self.concrete_w) {
            vec![
                Proto::tensor_dim_value(1),
                Proto::tensor_dim_value(4),
                Proto::tensor_dim_value(h),
                Proto::tensor_dim_value(w),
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
        let dims = vec![Proto::tensor_dim_value(1), Proto::tensor_dim_value(24)];
        Some(Proto::value_info(&self.frame_tensor, &dims, 1))
    }

    fn nodes(&self) -> Vec<Vec<u8>> {
        use crate::onnx::proto::Proto as P;
        let x = &self.input_source;
        let ns = |name: &str| format!("CalibrationBlock/{}", name);

        let x2 = ns("x2"); // X²
        let e_x = ns("e_x"); // E[X]
        let e_x2 = ns("e_x2"); // E[X²]
        let e_x_2 = ns("e_x_2"); // E[X]²
        let var = ns("var"); // Var[X]
        let min = ns("min"); // per-quad min
        let max = ns("max"); // per-quad max
        let r_pre = ns("r_pre"); // max - min
        let r_max = ns("r_max"); // max + ε
        let range = ns("range"); // (max-min)/(max+ε)
        let lum = ns("lum"); // frame luminance
        let noise = ns("noise"); // frame noise
        let fmin = ns("fmin"); // frame min
        let fmax = ns("fmax"); // frame max
        let c_all = ns("c_all");
        let out = &self.frame_tensor;

        vec![
            // 1. X² = Mul(x, x)
            P::node("Mul", &[x, x], &[&x2], &[]),
            // 2. E[X] = ReduceMean(x, axes=[2,3])
            P::node(
                "ReduceMean",
                &[x],
                &[&e_x],
                &[
                    P::attribute_ints("axes", &[2, 3]),
                    P::attribute_int("keepdims", 1),
                ],
            ),
            // 3. E[X²] = ReduceMean(x², axes=[2,3])
            P::node(
                "ReduceMean",
                &[&x2],
                &[&e_x2],
                &[
                    P::attribute_ints("axes", &[2, 3]),
                    P::attribute_int("keepdims", 1),
                ],
            ),
            // 4. E[X]² = Mul(E[X], E[X])
            P::node("Mul", &[&e_x, &e_x], &[&e_x_2], &[]),
            // 5. Var = E[X²] - E[X]²
            P::node("Sub", &[&e_x2, &e_x_2], &[&var], &[]),
            // 6. Min = ReduceMin(x, axes=[2,3])
            P::node(
                "ReduceMin",
                &[x],
                &[&min],
                &[
                    P::attribute_ints("axes", &[2, 3]),
                    P::attribute_int("keepdims", 1),
                ],
            ),
            // 7. Max = ReduceMax(x, axes=[2,3])
            P::node(
                "ReduceMax",
                &[x],
                &[&max],
                &[
                    P::attribute_ints("axes", &[2, 3]),
                    P::attribute_int("keepdims", 1),
                ],
            ),
            // 8. Range_pre = Max - Min
            P::node("Sub", &[&max, &min], &[&r_pre], &[]),
            // 9. Max_safe = Max + ε (avoid div-by-zero)
            P::node("Add", &[&max, "CalibrationBlock/eps"], &[&r_max], &[]),
            // 10. Range = Range_pre / Max_safe
            P::node("Div", &[&r_pre, &r_max], &[&range], &[]),
            // 11-14. Scalar frame stats (ReduceMean/Min/Max on axis=1 of [1,4,1,1])
            P::node(
                "ReduceMean",
                &[&e_x],
                &[&lum],
                &[
                    P::attribute_ints("axes", &[1]),
                    P::attribute_int("keepdims", 1),
                ],
            ),
            P::node(
                "ReduceMean",
                &[&var],
                &[&noise],
                &[
                    P::attribute_ints("axes", &[1]),
                    P::attribute_int("keepdims", 1),
                ],
            ),
            P::node(
                "ReduceMin",
                &[&min],
                &[&fmin],
                &[
                    P::attribute_ints("axes", &[1]),
                    P::attribute_int("keepdims", 1),
                ],
            ),
            P::node(
                "ReduceMax",
                &[&max],
                &[&fmax],
                &[
                    P::attribute_ints("axes", &[1]),
                    P::attribute_int("keepdims", 1),
                ],
            ),
            // 15. Concat all 9 tensors along axis=1
            //   [1,4,1,1] ×5 + [1,1,1,1] ×4 → [1,24,1,1]
            P::node(
                "Concat",
                &[&e_x, &var, &min, &max, &range, &lum, &noise, &fmin, &fmax],
                &[&c_all],
                &[P::attribute_int("axis", 1)],
            ),
            // 16. Squeeze [1,24,1,1] → [1,24] (drop trailing singleton axes).
            // Squeeze reads axes from the attribute, so no runtime shape input
            // is needed (avoids MNN's "need input content" error for Reshape).
            P::node(
                "Squeeze",
                &[&c_all],
                &[out],
                &[P::attribute_ints("axes", &[2, 3])],
            ),
        ]
    }

    fn initializers(&self) -> Vec<Vec<u8>> {
        vec![]
    }

    fn extra_inputs(&self) -> Vec<(String, i64, Vec<i64>)> {
        vec![
            ("CalibrationBlock/eps".to_string(), 1, vec![]),
            ("CalibrationBlock/shape".to_string(), 6, vec![1, 24]),
        ]
    }

    fn extra_input_defaults(&self) -> Vec<(String, Vec<u8>)> {
        vec![
            (
                "CalibrationBlock/eps".to_string(),
                (1e-6f32).to_ne_bytes().to_vec(),
            ),
            (
                "CalibrationBlock/shape".to_string(),
                [1i64, 24]
                    .iter()
                    .flat_map(|v| v.to_ne_bytes())
                    .collect::<Vec<u8>>(),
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
    use crate::blocks::DemosaicCcmBlock;
    use crate::pipeline::GraphComposer;

    // ── ZoneStatsBlock ──
    #[test]
    fn test_zone_kernels_exact() {
        // 1920×1080, 6×8 zones → divides evenly
        let b = ZoneStatsBlock::new(6, 8).with_concrete_dims(1080, 1920);
        assert_eq!(b.kernel_h(), 180, "1080/6 = 180");
        assert_eq!(b.kernel_w(), 240, "1920/8 = 240");
    }

    #[test]
    fn test_zone_kernels_remainder() {
        // 1900×1088, 6×8 zones → non-divisible, tests ceil
        let b = ZoneStatsBlock::new(6, 8).with_concrete_dims(1088, 1900);
        assert_eq!(b.kernel_h(), 182, "ceil(1088/6) = ceil(181.3) = 182");
        assert_eq!(b.kernel_w(), 238, "ceil(1900/8) = ceil(237.5) = 238");
    }

    #[test]
    fn test_zone_kernels_portrait() {
        // Portrait 1080×1920, 6×8 zones
        let b = ZoneStatsBlock::new(6, 8).with_concrete_dims(1920, 1080);
        assert_eq!(b.kernel_h(), 320, "ceil(1920/6) = 320");
        assert_eq!(b.kernel_w(), 135, "ceil(1080/8) = 135");
    }

    #[test]
    fn test_zone_kernels_odd() {
        // Unusual 1001×1001, 4×4 zones
        let b = ZoneStatsBlock::new(4, 4).with_concrete_dims(1001, 1001);
        assert_eq!(b.kernel_h(), 251, "ceil(1001/4) = 251");
        assert_eq!(b.kernel_w(), 251, "ceil(1001/4) = 251");
    }

    #[test]
    fn test_zone_stats_pipeline() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(crate::blocks::RawInputBlock::new().with_concrete_dims(48, 64)),
            Box::new(crate::blocks::NormalizeBlock::new()),
            Box::new(crate::blocks::CfaBlock::new().with_concrete_dims(48, 64)),
            Box::new(crate::blocks::BlcBlock::new()),
            Box::new(crate::blocks::BayerWbBlock::new()),
            Box::new(DemosaicCcmBlock::new(2).with_concrete_dims(24, 32)),
            Box::new(ZoneStatsBlock::new(2, 2).with_concrete_dims(24, 32)),
        ];
        GraphComposer::wire_blocks(&mut blocks);
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        assert!(GraphComposer::compose_from_vec(&refs, &[], 16).is_ok());
    }

    // ── ChannelMeansBlock ──
    #[test]
    fn test_channel_means_nodes() {
        assert_eq!(ChannelMeansBlock::new().nodes().len(), 1);
    }

    #[test]
    fn test_channel_means_pipeline() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(crate::blocks::RawInputBlock::new().with_concrete_dims(48, 64)),
            Box::new(crate::blocks::NormalizeBlock::new()),
            Box::new(crate::blocks::CfaBlock::new().with_concrete_dims(48, 64)),
            Box::new(crate::blocks::BlcBlock::new()),
            Box::new(crate::blocks::DemosaicCcmBlock::new(2).with_concrete_dims(24, 32)),
            Box::new(ChannelMeansBlock::new()),
        ];
        GraphComposer::wire_blocks(&mut blocks);
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        assert!(GraphComposer::compose_from_vec(&refs, &[], 16).is_ok());
    }

    // ── ToneStatsBlock ──
    #[test]
    fn test_tone_stats_nodes() {
        let nodes = ToneStatsBlock::new().nodes();
        assert_eq!(
            nodes.len(),
            10,
            "ToneStats: luma+mean+min+max+clip+shadow+px+concat=10"
        );
    }

    #[test]
    fn test_tone_stats_pipeline() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(crate::blocks::RawInputBlock::new().with_concrete_dims(48, 64)),
            Box::new(crate::blocks::NormalizeBlock::new()),
            Box::new(crate::blocks::DemosaicCcmBlock::new(2).with_concrete_dims(24, 32)),
            Box::new(ToneStatsBlock::new()),
        ];
        GraphComposer::wire_blocks(&mut blocks);
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        assert!(GraphComposer::compose_from_vec(&refs, &[], 16).is_ok());
    }

    // ── CoarseHistogramBlock ──
    #[test]
    fn test_histogram_nodes() {
        let b = CoarseHistogramBlock::new(8);
        // 1 (luma) + 2 (first+last bins) + 3*(n-2) (inner) + n (reduce) + 1 (concat) = 4n - 2
        assert_eq!(b.nodes().len(), (4 * b.num_bins - 2) as usize);
    }

    #[test]
    fn test_histogram_initializers() {
        let b = CoarseHistogramBlock::new(16);
        // luma_w + luma_b + (num_bins+1) edges + axis = 4 + 16
        assert_eq!(
            b.extra_input_defaults().len(),
            2 + (b.num_bins + 1) as usize + 1
        );
    }

    #[test]
    fn test_histogram_pipeline() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(crate::blocks::RawInputBlock::new().with_concrete_dims(8, 8)),
            Box::new(crate::blocks::NormalizeBlock::new()),
            Box::new(crate::blocks::DemosaicCcmBlock::new(2).with_concrete_dims(4, 4)),
            Box::new(CoarseHistogramBlock::new(4)),
        ];
        GraphComposer::wire_blocks(&mut blocks);
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        assert!(GraphComposer::compose_from_vec(&refs, &[], 16).is_ok());
    }
}
