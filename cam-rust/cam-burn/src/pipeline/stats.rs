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
    let zone_stats = decode_zone_stats(zone_values, &layout.zone_dims, layout.bayer_pattern)?;
    let (rows, cols) = (layout.zone_dims[2], layout.zone_dims[3]);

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

/// Decode the graph's channel-major zone tensor `[1, C, rows, cols]` into the
/// interleaved per-zone RGB triples (`[R, G, B]` per zone, row-major,
/// `zones * 3` values) that `IspController::update_zone_stats` consumes.
///
/// The stats tap carries the 4-plane CFA quad — the per-zone mean of plane
/// `p` sits at `values[p * rows * cols + zone]` — so each zone's plane means
/// fold to RGB through `planes_to_rgb(.., pattern)`, the same fold the
/// channel-means section applies. `C == 3` means the planes are already
/// R, G, B and pass through. Any other rank, channel count, or short
/// readback is a layout mismatch the controller cannot decode honestly, so
/// it is an error rather than a silent misread: the old interleaved-triple
/// reader consumed plane-mean slices and posed them as per-zone RGB.
fn decode_zone_stats(values: &[f32], zone_dims: &[usize], pattern: i32) -> IspResult<Vec<f32>> {
    if zone_dims.len() != 4 {
        return Err(IspError::Unsupported(format!(
            "Burn zone-stats output has unexpected shape {zone_dims:?}"
        )));
    }
    let channels = zone_dims[1];
    if !(3..=4).contains(&channels) {
        return Err(IspError::Unsupported(format!(
            "Burn zone-stats output has {channels} channels (expected 3 or 4); dims {zone_dims:?}"
        )));
    }
    let rows = zone_dims[2];
    let cols = zone_dims[3];
    let zones = rows * cols;
    if values.len() < channels * zones {
        return Err(IspError::Unsupported(format!(
            "Burn zone-stats output has {} values, needs {}",
            values.len(),
            channels * zones
        )));
    }
    let mut zone_stats = Vec::with_capacity(zones * 3);
    for zone in 0..zones {
        match channels {
            4 => {
                let planes = [
                    values[zone],
                    values[zone + zones],
                    values[zone + 2 * zones],
                    values[zone + 3 * zones],
                ];
                let [r, g, b] = planes_to_rgb(&planes, pattern);
                zone_stats.push(r);
                zone_stats.push(g);
                zone_stats.push(b);
            }
            _ => {
                // C == 3: the planes are already R, G, B.
                zone_stats.push(values[zone]);
                zone_stats.push(values[zone + zones]);
                zone_stats.push(values[zone + 2 * zones]);
            }
        }
    }
    Ok(zone_stats)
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
    fn decode_zone_stats_folds_gbrg_cfa_planes_per_zone() {
        // [1, 4, 6, 8] GBRG tensor: plane p's zone i mean is
        // base[p] + i * 1e-3, so every zone's decode is hand-derivable and
        // position-sensitive — a transposed or wrong-stride read changes it.
        let rows = 6usize;
        let cols = 8usize;
        let zones = rows * cols;
        let base = [0.1f32, 0.3, 0.5, 0.2];
        let mut values = Vec::with_capacity(4 * zones);
        for plane in 0..4 {
            for zone in 0..zones {
                values.push(base[plane] + zone as f32 * 1e-3);
            }
        }
        let dims = [1usize, 4, rows, cols];

        // GBRG planes are G, B, R, G: R = plane 2, G = (plane 0 + plane 3) / 2,
        // B = plane 1 — the fold planes_to_rgb applies to channel means.
        // Zone 0 is the uniform [0.1, 0.3, 0.5, 0.2] quad: R = 0.5,
        // G = (0.1 + 0.2) / 2 = 0.15, B = 0.3.
        let decoded = decode_zone_stats(&values, &dims, 2).expect("GBRG decode");
        assert_eq!(decoded.len(), zones * 3);
        for &zone in &[0usize, 7, 23, zones - 1] {
            let delta = zone as f32 * 1e-3;
            assert!(
                (decoded[zone * 3] - (0.5 + delta)).abs() < 1e-6,
                "R zone {zone}"
            );
            assert!(
                (decoded[zone * 3 + 1] - (0.15 + delta)).abs() < 1e-6,
                "G zone {zone}"
            );
            assert!(
                (decoded[zone * 3 + 2] - (0.3 + delta)).abs() < 1e-6,
                "B zone {zone}"
            );
        }

        // The pattern is honoured: RGGB planes are R, G, G, B, so the same
        // tensor folds to a different triple.
        let rggb = decode_zone_stats(&values, &dims, 0).expect("RGGB decode");
        for &zone in &[0usize, zones - 1] {
            let delta = zone as f32 * 1e-3;
            assert!(
                (rggb[zone * 3] - (0.1 + delta)).abs() < 1e-6,
                "RGGB R zone {zone}"
            );
            assert!(
                (rggb[zone * 3 + 1] - (0.4 + delta)).abs() < 1e-6,
                "RGGB G zone {zone}"
            );
            assert!(
                (rggb[zone * 3 + 2] - (0.2 + delta)).abs() < 1e-6,
                "RGGB B zone {zone}"
            );
        }
    }

    #[test]
    fn decode_zone_stats_passes_c3_planes_through() {
        // [1, 3, 2, 2]: three channel-major planes; each zone takes the i-th
        // value of every plane as-is — no CFA fold.
        let values = [
            1.0f32, 2.0, 3.0, 4.0, // R plane
            10.0, 20.0, 30.0, 40.0, // G plane
            100.0, 200.0, 300.0, 400.0, // B plane
        ];
        let dims = [1usize, 3, 2, 2];
        let decoded = decode_zone_stats(&values, &dims, 2).expect("C3 decode");
        assert_eq!(
            decoded,
            [1.0, 10.0, 100.0, 2.0, 20.0, 200.0, 3.0, 30.0, 300.0, 4.0, 40.0, 400.0]
        );
    }

    #[test]
    fn decode_zone_stats_rejects_bad_shapes_and_short_readbacks() {
        let base = [0.1f32, 0.3, 0.5, 0.2];
        // C = 5: not a layout this decoder can fold.
        let dims5 = [1usize, 5, 2, 2];
        let values: Vec<f32> = (0..20).map(|i| base[i % 4] + i as f32).collect();
        let err = decode_zone_stats(&values, &dims5, 2).expect_err("C=5 must be rejected");
        assert!(matches!(err, IspError::Unsupported(_)), "{err:?}");

        // Short readback: 4 channels * 4 zones need 16 values.
        let dims4 = [1usize, 4, 2, 2];
        let err = decode_zone_stats(&values[..15], &dims4, 2).expect_err("short values");
        assert!(matches!(err, IspError::Unsupported(_)), "{err:?}");

        // Wrong rank: the [1, C, rows, cols] contract is explicit.
        let err = decode_zone_stats(&values, &[1, 4, 4], 2).expect_err("rank 3");
        assert!(matches!(err, IspError::Unsupported(_)), "{err:?}");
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
