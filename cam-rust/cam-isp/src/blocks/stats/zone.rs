//! `zone` statistics block.

use crate::onnx::proto::Proto;
use crate::pipeline::BlockKind;
use crate::pipeline::IspBlock;

// ═══════════════════════════════════════════════════════════════════
// ZoneStatsBlock
// ═══════════════════════════════════════════════════════════════════

/// Zone statistics block — per-zone RGB averages via AveragePool.
///
/// Graph: AveragePool(kernel=H/rows, stride=H/rows) → `[1, 4, rows, cols]`
/// (the statistics tap carries the 4-plane CFA quad; AveragePool
/// preserves channels).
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
        // AveragePool preserves channels: one pooled value per zone per
        // plane, so the output keeps the 4-plane CFA quad.
        let dims = vec![
            Proto::tensor_dim_value(1),
            Proto::tensor_dim_value(4),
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

#[cfg(test)]
mod tests {
    use super::*;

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

    /// Decode the declared shape of a `ValueInfoProto`. Concrete dims come
    /// back as `Some(n)`; symbolic `dim_param` dims as `None`. Mirrors the
    /// field layout `Proto::value_info`/`tensor_type` encode (and the
    /// decoder in `tone.rs` tests): vi.type=2 → tensor_type=1 → shape=2 →
    /// repeated dim=1 → dim_value=1 / dim_param=2.
    fn value_info_dims(vi: &[u8]) -> Vec<Option<i64>> {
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
                let dim = fields(&d.2);
                match dim.into_iter().find(|x| x.0 == 1) {
                    Some(v) => {
                        let mut j = 0;
                        Some(read_varint(&v.2, &mut j) as i64)
                    }
                    None => None,
                }
            })
            .collect()
    }

    #[test]
    fn test_zone_value_info_declares_cfa_quad_channels() {
        let b = ZoneStatsBlock::new(6, 8);

        // Input: [1, 4, H, W] — H/W are symbolic dim_params. The stats tap
        // carries the 4-plane CFA quad (see histogram.rs); a stale 3 here
        // is the metadata lie that desynced the zone-stats decode.
        let in_dims = value_info_dims(&b.input_value_info().unwrap());
        assert_eq!(in_dims, vec![Some(1), Some(4), None, None]);

        // Output: [1, 4, rows, cols] — AveragePool preserves channels.
        let out_dims = value_info_dims(&b.output_value_info().unwrap());
        assert_eq!(out_dims, vec![Some(1), Some(4), Some(6), Some(8)]);
    }
}
