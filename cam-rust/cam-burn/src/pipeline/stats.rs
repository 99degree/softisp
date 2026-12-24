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
    pub(super) fn new(
        calibration: &Tensor<2>,
        zone: &Tensor<4>,
        channel: &Tensor<2>,
        tone: Option<&Tensor<1>>,
        histogram: Option<&Tensor<1>>,
        bayer_pattern: i32,
    ) -> Self {
        let cal_n = calibration.dims().iter().product::<usize>();
        let channel_dims = channel.dims().to_vec();
        let channel_n = channel_dims.iter().product::<usize>();
        let zone_dims = zone.dims().to_vec();
        let zone_n = zone_dims.iter().product::<usize>();
        let tone_n = tone.map(|tensor| tensor.dims().iter().product::<usize>());
        let histogram_n = histogram.map(|tensor| tensor.dims().iter().product::<usize>());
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
///
/// `input` is the raw input estimate of the same frame that produced
/// `tensor`, captured when the frame ran, so the two always travel together.
pub(super) struct PendingStats {
    pub(super) tensor: Tensor<2>,
    pub(super) layout: StatsLayout,
    pub(super) input: f32,
}

/// Normalized raw input estimate of the frame about to run.
///
/// The mean of a strided u16 sample, BLC-subtracted and divided by
/// `sensor_max` exactly like the graph (`folding::blc_normalized`: the frame is
/// scaled by the white level before the black offset is subtracted), never by
/// `sensor_max - black`. A non-positive `sensor_max` yields 0.0 instead of a
/// division. Best-effort: an AHB frame exposes only a zero-filled host
/// placeholder, so its estimate is near zero and only the AE-floor trap
/// branch can fire.
pub(super) fn input_estimate(params: &ProcessParams<'_>) -> f32 {
    if params.sensor_max <= 0.0 {
        return 0.0;
    }
    let black = params.blc_values.map(|b| b[0]).unwrap_or(0.0);
    let mut sum = 0u64;
    let mut n = 0u64;
    for pair in params.buf.as_chunks::<2>().0.iter().step_by(64) {
        sum += u16::from_le_bytes(*pair) as u64;
        n += 1;
    }
    if n == 0 {
        0.0
    } else {
        ((sum as f32 / n as f32) - black) / params.sensor_max
    }
}

/// Read back one pending stats tensor and decode its concatenated sections.
pub(super) fn parse_stats(pending: PendingStats) -> IspResult<PipelineStats> {
    let PendingStats {
        tensor,
        layout,
        input,
    } = pending;
    let readback = telemetry::bracket();
    let data = tensor.into_data();
    if let Some(start) = readback {
        // The batched f32 stats tensor: `layout.total` elements × 4 B. Runs on
        // the reader thread — the atomics carry the numbers back to the frame
        // log, and `stats_ms` stays its own column (frame skew visible).
        telemetry::note_stats(start.elapsed().as_nanos() as u64, (layout.total * 4) as u64);
    }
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
        input: Some(input),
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
/// expects. The normalization is
/// `cam_engine_common::stats::normalize_histogram_counts`, the shared
/// counts→fractions contract (P2h step 3). `values` must span
/// `layout.total`, which `parse_stats` checks before calling.
fn parse_histogram(values: &[f32], layout: &StatsLayout) -> Option<[f32; 16]> {
    let hist_len = layout.histogram_n?;
    let mut bins = [0.0f32; 16];
    let n = hist_len.min(16);
    bins[..n].copy_from_slice(&values[layout.histogram_off..layout.histogram_off + n]);
    cam_engine_common::stats::normalize_histogram_counts(&mut bins);
    Some(bins)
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
    fn input_estimate_normalizes_by_the_white_level_like_the_graph() {
        // Uniform RAW16 at 234 counts, black 64, white 1023: the graph scales
        // by the white level before subtracting BLC, so the estimate is
        // (234 - 64) / 1023, not (234 - 64) / (1023 - 64).
        let raw = 234u16.to_le_bytes().repeat(256);
        let mut params = ProcessParams::new(16, 16, &raw);
        params.blc_values = Some([64.0; 4]);
        let estimate = input_estimate(&params);
        let want = (234.0 - 64.0) / 1023.0;
        assert!(
            (estimate - want).abs() < 1e-6,
            "estimate {estimate} != {want}"
        );
        assert!(
            (estimate - (234.0 - 64.0) / (1023.0 - 64.0)).abs() > 1e-3,
            "must not normalize by sensor_max - black"
        );

        // A frame at the black level carries no signal.
        let dark = 64u16.to_le_bytes().repeat(256);
        let mut dark_params = ProcessParams::new(16, 16, &dark);
        dark_params.blc_values = Some([64.0; 4]);
        assert_eq!(input_estimate(&dark_params), 0.0);

        // A non-positive white level zeroes the estimate instead of dividing.
        let mut bad_max = ProcessParams::new(16, 16, &raw);
        bad_max.sensor_max = 0.0;
        assert_eq!(input_estimate(&bad_max), 0.0);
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
        for &gain in base.iter() {
            for zone in 0..zones {
                values.push(gain + zone as f32 * 1e-3);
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
