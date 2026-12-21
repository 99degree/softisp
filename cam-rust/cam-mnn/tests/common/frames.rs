//! Shared synthetic-frame generators for integration tests.
//!
//! The Bayer generators live in `cam_isp::synth_bayer` (packed LE u16, ready
//! for `ProcessParams`); they are re-exported here so probes share one import
//! path. `ramp` and `xor` are ports of the copies duplicated across
//! probe_4k_perf.rs and test_mnn_engine.rs.

use cam_isp::pipeline::IspFrame;

// Re-exported so probes share one import path; not every test binary that
// includes `common` uses every generator. Re-exports are part of the public
// API, so `unused_imports` does not fire on them.
pub use cam_isp::synth_bayer::{
    bayer_color_diffuse, bayer_constant, bayer_maze, bayer_rainbow, bayer_stress,
};

/// 8-bit-ish horizontal ramp with a per-row offset (the 4K probes' frame):
/// real gradients for the pipeline, sensor-max divide inside [0, 1].
pub fn ramp(width: u32, height: u32) -> Vec<u8> {
    let mut v = vec![0u8; (width as usize) * (height as usize) * 2];
    for (i, row) in v.chunks_exact_mut(width as usize * 2).enumerate() {
        for (x, px) in row.as_chunks_mut::<2>().0.iter_mut().enumerate() {
            let s: u16 = ((x * 1023) / (width as usize).max(1)) as u16;
            let s = s.saturating_add((i % 256) as u16 * 2).min(1023);
            px[0] = (s & 0xFF) as u8;
            px[1] = (s >> 8) as u8;
        }
    }
    v
}

/// XOR checkerboard Bayer frame; `frame_idx` decorrelates successive frames
/// (the streaming test's per-frame pattern).
pub fn xor(width: u32, height: u32, frame_idx: u32) -> Vec<u8> {
    let mut buf = vec![0u8; (width * height * 2) as usize];
    for y in 0..height {
        for x in 0..width {
            let off = (y * width + x) as usize * 2;
            let val = ((x ^ y ^ frame_idx) & 0xFF) as u16;
            buf[off] = val as u8;
            buf[off + 1] = (val >> 8) as u8;
        }
    }
    buf
}

/// Mean of a processed frame's displayed samples.
///
/// Engines disagree on the wire format for the same request — CpuEngine always
/// writes u8 BGRA (4 B/px) while MNN writes the graph's native layout for
/// `Float*` formats (planar f32 RGB, 12 B/px) — so the mean is derived from
/// the actual byte count, not the requested `OutputFormat`. `None` for any
/// other layout.
pub fn frame_mean(frame: &IspFrame) -> Option<f64> {
    let pixels = (frame.width as usize) * (frame.height as usize);
    if pixels == 0 {
        return None;
    }
    let data: &[u8] = &frame.data;
    if data.len() == pixels * 12 {
        let vals: Vec<f32> = data
            .as_chunks::<4>()
            .0
            .iter()
            .map(|b| f32::from_le_bytes(*b))
            .collect();
        Some(vals.iter().map(|v| *v as f64).sum::<f64>() / vals.len() as f64)
    } else if data.len() == pixels * 4 {
        Some(data.iter().map(|b| *b as f64).sum::<f64>() / data.len() as f64)
    } else {
        None
    }
}
