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

mod calibration;
mod channel_means;
mod downscale;
mod histogram;
mod tone;
mod zone;

pub use calibration::CalibrationBlock;
pub use channel_means::ChannelMeansBlock;
pub use downscale::StatsDownscaleBlock;
pub use histogram::CoarseHistogramBlock;
pub use tone::ToneStatsBlock;
pub use zone::ZoneStatsBlock;

#[cfg(test)]
mod tests;
