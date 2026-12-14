//! Statistics layout and the batched readback of the stats tensor. Split
//! out of `pipeline/mod.rs` and `pipeline/exec.rs`.

use super::*;

/// Offsets and shapes of the concatenated stats tensor, captured before
/// `Tensor::cat` discards them. Tensor metadata needs no GPU sync.
pub(super) struct StatsLayout {
    pub(super) cal_n: usize,
    pub(super) channel_dims: Vec<usize>,
    pub(super) channel_n: usize,
    pub(super) zone_dims: Vec<usize>,
    pub(super) zone_n: usize,
    pub(super) tone_n: Option<usize>,
    pub(super) histogram_n: Option<usize>,
    pub(super) channel_off: usize,
    pub(super) zone_off: usize,
    pub(super) tone_off: usize,
    pub(super) histogram_off: usize,
    pub(super) total: usize,
    pub(super) bayer_pattern: i32,
}

impl StatsLayout {
    pub(super) fn new(tensors: &OutputTensors, bayer_pattern: i32) -> Self {
        let cal_n = tensors.calibration.dims().iter().product::<usize>();
        let channel_dims = tensors.channel.dims().to_vec();
        let channel_n = channel_dims.iter().product::<usize>();
        let zone_dims = tensors.zone.dims().to_vec();
        let zone_n = zone_dims.iter().product::<usize>();
        let tone_n = tensors
            .tone
            .as_ref()
            .map(|tensor| tensor.dims().iter().product::<usize>());
        let histogram_n = tensors
            .histogram
            .as_ref()
            .map(|tensor| tensor.dims().iter().product::<usize>());
        let channel_off = cal_n;
        let zone_off = channel_off + channel_n;
        let mut next = zone_off + zone_n;
        let tone_off = next;
        if let Some(n) = tone_n {
            next += n;
        }
        let histogram_off = next;
        if let Some(n) = histogram_n {
            next += n;
        }
        Self {
            cal_n,
            channel_dims,
            channel_n,
            zone_dims,
            zone_n,
            tone_n,
            histogram_n,
            channel_off,
            zone_off,
            tone_off,
            histogram_off,
            total: next,
            bayer_pattern,
        }
    }
}

/// One frame's concatenated statistics tensor waiting for its readback.
pub(super) struct PendingStats {
    pub(super) tensor: Tensor<2>,
    pub(super) layout: StatsLayout,
}

/// Read back one pending stats tensor and decode its concatenated sections.
pub(super) fn parse_stats(pending: PendingStats) -> IspResult<PipelineStats> {
    let PendingStats { tensor, layout } = pending;
    let data = tensor.into_data();
    let values = data
        .as_slice::<f32>()
        .map_err(|error| IspError::Unsupported(format!("Burn stats tensor is not f32: {error}")))?;
    if values.len() < layout.total {
        return Err(IspError::Unsupported(format!(
            "Burn stats readback has {} values, needs {}",
            values.len(),
            layout.total
        )));
    }

    let mut calibration = [0.0f32; 24];
    let n = layout.cal_n.min(24);
    calibration[..n].copy_from_slice(&values[..n]);

    let channel_values = &values[layout.channel_off..layout.channel_off + layout.channel_n];
    let channel_means = match channel_values.len() {
        3 => Some([channel_values[0], channel_values[1], channel_values[2]]),
        4 => Some(planes_to_rgb(
            &[
                channel_values[0],
                channel_values[1],
                channel_values[2],
                channel_values[3],
            ],
            layout.bayer_pattern,
        )),
        other => {
            return Err(IspError::Unsupported(format!(
                "Burn channel-means output has {other} values (expected 3 or 4); dims {:?}",
                layout.channel_dims
            )));
        }
    };

    let zone_values = &values[layout.zone_off..layout.zone_off + layout.zone_n];
    if layout.zone_dims.len() != 4 || layout.zone_dims[1] < 3 {
        return Err(IspError::Unsupported(format!(
            "Burn zone-stats output has unexpected shape {:?}",
            layout.zone_dims
        )));
    }
    let rows = layout.zone_dims[2];
    let cols = layout.zone_dims[3];
    let zones = rows * cols;
    if zone_values.len() < zones * 3 {
        return Err(IspError::Unsupported(format!(
            "Burn zone-stats output has {} values, needs {}",
            zone_values.len(),
            zones * 3
        )));
    }
    let mut zone_stats = Vec::with_capacity(zones * 3);
    for zone in 0..zones {
        zone_stats.push(zone_values[zone * 3]);
        zone_stats.push(zone_values[zone * 3 + 1]);
        zone_stats.push(zone_values[zone * 3 + 2]);
    }

    let tone_stats = layout.tone_n.map(|tone_len| {
        let mut stats = [0.0f32; 6];
        let n = tone_len.min(6);
        stats[..n].copy_from_slice(&values[layout.tone_off..layout.tone_off + n]);
        stats
    });
    let histogram = layout.histogram_n.map(|hist_len| {
        let mut bins = [0.0f32; 16];
        let n = hist_len.min(16);
        bins[..n].copy_from_slice(&values[layout.histogram_off..layout.histogram_off + n]);
        bins
    });

    Ok(PipelineStats {
        calibration: Some(calibration),
        channel_means,
        tone_stats,
        histogram,
        zone_stats: Some(zone_stats),
        zone_dims: Some((rows, cols)),
    })
}
