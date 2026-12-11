//! `zone` statistics block.

use crate::onnx::proto::Proto;
use crate::pipeline::BlockKind;
use crate::pipeline::IspBlock;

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
    pub(crate) fn kernel_h(&self) -> i64 {
        self.concrete_h
            .map_or(1, |h| ((h + self.zone_rows - 1) / self.zone_rows).max(1))
    }
    /// Kernel width  = ceil(input_w / zone_cols).
    /// Uses ceil division so the full frame is covered even when resolution
    /// doesn't divide evenly (e.g. 1900/8 → 238, not 237).
    pub(crate) fn kernel_w(&self) -> i64 {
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
