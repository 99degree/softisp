//! `channel_means` statistics block.

use crate::onnx::proto::Proto;
use crate::pipeline::BlockKind;
use crate::pipeline::IspBlock;

// ═══════════════════════════════════════════════════════════════════
// ChannelMeansBlock
// ═══════════════════════════════════════════════════════════════════

/// Global channel means — ReduceMean over spatial dims.
/// Output: `[1, 4]` tensor of per-CFA-plane means (R, Gr, Gb, B) — the
/// statistics tap carries the 4-plane CFA quad and ReduceMean preserves
/// channels; the consumers fold the planes into `[R, G, B]`.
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
        // Its output is `[1, 4]` — a reduction, so it shrinks to 1x1 spatially.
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
        // The statistics tap carries a CFA quad (4 planes), the same tensor
        // `ToneStatsBlock` and `CalibrationBlock` read. The tensor that
        // arrives is the pooled one, so `concrete_h/w` describe the *source*
        // and the declared extent is that over the shared factor.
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
        // ReduceMean preserves channels: one mean per CFA plane, so the
        // output is [1, 4] and the consumers fold it into [R, G, B].
        let dims = vec![Proto::tensor_dim_value(1), Proto::tensor_dim_value(4)];
        Some(Proto::value_info(&self.frame_tensor, &dims, 1))
    }

    fn nodes(&self) -> Vec<Vec<u8>> {
        // One op. The frame arrives already pooled by `StatsDownscaleBlock`, and a
        // mean of means is the same mean — pooling here as well would shrink it
        // twice and quietly change the answer.
        vec![Proto::node(
            "ReduceMean",
            // Since opset 18 the reduction axes are an input, not an attribute.
            &[
                &self.input_source,
                &format!("{}/reduce_axes", self.tensor_ns()),
            ],
            &[&self.frame_tensor],
            &[Proto::attribute_int("keepdims", 0)],
        )]
    }
    fn initializers(&self) -> Vec<Vec<u8>> {
        vec![Proto::tensor_proto_int64(
            &format!("{}/reduce_axes", self.tensor_ns()),
            &[2, 3],
        )]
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
    fn test_channel_means_value_info_declares_cfa_quad_channels() {
        let b = ChannelMeansBlock::new()
            .with_concrete_dims(1080, 1920)
            .with_downscale(2);

        // Input: [1, 4, 540, 960] — the stats tap carries the 4-plane CFA
        // quad (see histogram.rs), pooled 2x by the shared downscale. A
        // stale 3 here is the metadata lie that desynced the decode.
        let in_dims = value_info_dims(&b.input_value_info().unwrap());
        assert_eq!(in_dims, vec![Some(1), Some(4), Some(540), Some(960)]);

        // Output: [1, 4] — ReduceMean preserves channels; the consumers
        // fold the plane means into [R, G, B].
        let out_dims = value_info_dims(&b.output_value_info().unwrap());
        assert_eq!(out_dims, vec![Some(1), Some(4)]);
    }

    #[test]
    fn test_channel_means_value_info_symbolic_spatial_dims() {
        // Without concrete dims the spatial axes are symbolic dim_params;
        // the channel count is still the 4-plane CFA quad.
        let b = ChannelMeansBlock::new();
        let in_dims = value_info_dims(&b.input_value_info().unwrap());
        assert_eq!(in_dims, vec![Some(1), Some(4), None, None]);
    }
}
