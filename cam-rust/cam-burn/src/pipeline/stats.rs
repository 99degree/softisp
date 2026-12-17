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
    let histogram = parse_histogram(values, &layout);

    Ok(PipelineStats {
        calibration: Some(calibration),
        channel_means,
        tone_stats,
        histogram,
        zone_stats: Some(zone_stats),
        zone_dims: Some((rows, cols)),
    })
}

/// Copy the histogram section into 16 bins, normalised to fractions that
/// sum to 1.0 — the domain every `PipelineStats.histogram` consumer
/// expects. `values` must span `layout.total`, which `parse_stats` checks
/// before calling.
fn parse_histogram(values: &[f32], layout: &StatsLayout) -> Option<[f32; 16]> {
    let hist_len = layout.histogram_n?;
    let mut bins = [0.0f32; 16];
    let n = hist_len.min(16);
    bins[..n].copy_from_slice(&values[layout.histogram_off..layout.histogram_off + n]);
    normalize_histogram_bins(&mut bins);
    Some(bins)
}

/// Scale the histogram bins to fractions of their sum.
///
/// The graph's `CoarseHistogramBlock` emits absolute per-bin pixel counts
/// (`ReduceSum` over the bin masks), but `IspController::update_histogram`
/// treats the bins as fractions: a single counted pixel in the top luma bin
/// would otherwise latch `highlight_ratio` at 1.0 and pin
/// `hist_constrained_gain` at its 0.3 floor. The CPU engine already
/// normalises in `compute_histogram`; this is the Burn-side equivalent.
///
/// A frame whose bins all read zero (empty stats grid, or non-finite luma)
/// has no total: the zeroed bins stay zero, which `update_histogram` reads
/// as "no highlight/shadow evidence" — both ratios decay toward neutral and
/// the constrained gain holds. Never divide by zero into NaN.
fn normalize_histogram_bins(bins: &mut [f32; 16]) {
    let mut total = 0.0f32;
    for value in bins.iter_mut() {
        // Bin masks are 0/1, so counts cannot be negative; clamp anyway so
        // a corrupt readback cannot poison the total.
        if !value.is_finite() || *value < 0.0 {
            *value = 0.0;
        }
        total += *value;
    }
    if total > 0.0 {
        for value in bins.iter_mut() {
            *value /= total;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn layout_with_histogram(histogram_n: Option<usize>, histogram_off: usize) -> StatsLayout {
        StatsLayout {
            cal_n: 0,
            channel_dims: Vec::new(),
            channel_n: 0,
            zone_dims: Vec::new(),
            zone_n: 0,
            tone_n: None,
            histogram_n,
            channel_off: 0,
            zone_off: 0,
            tone_off: 0,
            histogram_off,
            total: histogram_off + histogram_n.unwrap_or(0),
            bayer_pattern: 0,
        }
    }

    #[test]
    fn histogram_counts_become_fractions() {
        // The counts summing to a stats grid's pixel count must become
        // fractions summing to 1.0, the domain `update_histogram` expects.
        let mut bins = [0.0f32; 16];
        bins[0] = 100.0;
        bins[1] = 200.0;
        bins[2] = 300.0;
        bins[3] = 400.0;
        normalize_histogram_bins(&mut bins);
        let total: f32 = bins.iter().sum();
        assert!((total - 1.0).abs() < 1e-6, "sum must be 1.0, got {total}");
        assert!((bins[0] - 0.1).abs() < 1e-6);
        assert!((bins[1] - 0.2).abs() < 1e-6);
        assert!((bins[2] - 0.3).abs() < 1e-6);
        assert!((bins[3] - 0.4).abs() < 1e-6);
        assert!(bins[4..].iter().all(|value| *value == 0.0));
    }

    #[test]
    fn zero_sum_histogram_stays_zero() {
        // An empty stats grid: no total to divide by. The bins must stay
        // zero — never NaN — so the controller holds its constrained gain
        // instead of latching on a divide-by-zero artifact.
        let mut bins = [0.0f32; 16];
        normalize_histogram_bins(&mut bins);
        assert!(bins.iter().all(|value| *value == 0.0));
        assert!(bins.iter().all(|value| value.is_finite()));
    }

    #[test]
    fn single_bin_histogram_becomes_a_unit_fraction() {
        let mut bins = [0.0f32; 16];
        bins[7] = 314_572.0; // one stats grid's worth of pixels
        normalize_histogram_bins(&mut bins);
        assert!((bins[7] - 1.0).abs() < 1e-6);
        assert!(bins
            .iter()
            .enumerate()
            .all(|(index, value)| index == 7 || *value == 0.0));
    }

    #[test]
    fn negative_and_non_finite_bins_are_dropped() {
        let mut bins = [0.0f32; 16];
        bins[0] = f32::NAN;
        bins[1] = -5.0;
        bins[2] = 10.0;
        normalize_histogram_bins(&mut bins);
        assert_eq!(bins[0], 0.0);
        assert_eq!(bins[1], 0.0);
        assert!((bins[2] - 1.0).abs() < 1e-6);
        assert!(bins.iter().all(|value| value.is_finite() && *value >= 0.0));

        // All bins unusable: same as the zero-sum case.
        let mut bins = [0.0f32; 16];
        bins[0] = f32::INFINITY;
        bins[1] = -1.0;
        normalize_histogram_bins(&mut bins);
        assert!(bins.iter().all(|value| *value == 0.0));
    }

    #[test]
    fn parse_histogram_normalizes_the_readback_section() {
        // The counts land after the calibration section; parse_histogram
        // must read the section at the layout offset and normalise it.
        let layout = layout_with_histogram(Some(3), 2);
        let values = [0.0f32, 0.0, 21.0, 0.0, 3.0];
        let bins = parse_histogram(&values, &layout).expect("histogram section");
        assert!((bins[0] - 0.875).abs() < 1e-6);
        assert!((bins[2] - 0.125).abs() < 1e-6);
        assert!((bins.iter().sum::<f32>() - 1.0).abs() < 1e-6);
    }

    #[test]
    fn parse_histogram_is_none_without_a_histogram_output() {
        let layout = layout_with_histogram(None, 0);
        assert!(parse_histogram(&[], &layout).is_none());
    }

    #[test]
    fn short_histogram_sections_are_zero_padded() {
        // Fewer bins than 16: the missing bins stay zero and the present
        // counts still normalise to 1.0 over what the graph emitted.
        let layout = layout_with_histogram(Some(2), 0);
        let values = [4.0f32, 4.0];
        let bins = parse_histogram(&values, &layout).expect("histogram section");
        assert!((bins[0] - 0.5).abs() < 1e-6);
        assert!((bins[1] - 0.5).abs() < 1e-6);
        assert!(bins[2..].iter().all(|value| *value == 0.0));
    }
}
