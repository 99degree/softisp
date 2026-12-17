//! Statistics computation — channel means, tone stats, histogram, zone stats.
//!
//! Extracted from `cpu.rs` for modularity.

/// Compute per-channel means from RGB.
pub(crate) fn compute_channel_means(rgb: &[f32]) -> [f32; 3] {
    let count = rgb.len() / 3;
    if count == 0 {
        return [0.0; 3];
    }
    let mut r_sum = 0.0f64;
    let mut g_sum = 0.0f64;
    let mut b_sum = 0.0f64;
    for i in 0..count {
        let idx = i * 3;
        r_sum += rgb[idx] as f64;
        g_sum += rgb[idx + 1] as f64;
        b_sum += rgb[idx + 2] as f64;
    }
    let n = count as f64;
    [(r_sum / n) as f32, (g_sum / n) as f32, (b_sum / n) as f32]
}

/// Compute tone statistics: mean luminance, min, max.
pub(crate) fn compute_tone_stats(rgb: &[f32]) -> [f32; 3] {
    let count = rgb.len() / 3;
    if count == 0 {
        return [0.0, 0.0, 0.0];
    }
    let mut sum = 0.0f64;
    let mut min_lum = 1.0f64;
    let mut max_lum = 0.0f64;
    for i in 0..count {
        let idx = i * 3;
        let luma = (0.299 * rgb[idx] + 0.587 * rgb[idx + 1] + 0.114 * rgb[idx + 2]) as f64;
        sum += luma;
        if luma < min_lum {
            min_lum = luma;
        }
        if luma > max_lum {
            max_lum = luma;
        }
    }
    [(sum / count as f64) as f32, min_lum as f32, max_lum as f32]
}

/// Compute 256-bin luminance histogram from RGB.
pub(crate) fn compute_histogram(rgb: &[f32]) -> [f32; 256] {
    let mut hist = [0.0f64; 256];
    let count = rgb.len() / 3;
    if count == 0 {
        return [0.0; 256];
    }
    for i in 0..count {
        let idx = i * 3;
        let luma = 0.299 * rgb[idx] + 0.587 * rgb[idx + 1] + 0.114 * rgb[idx + 2];
        let bin = (luma * 255.0).round() as usize;
        if bin < 256 {
            hist[bin] += 1.0;
        }
    }
    // Normalize
    let total = count as f64;
    let mut result = [0.0f32; 256];
    for i in 0..256 {
        result[i] = (hist[i] / total) as f32;
    }
    result
}

/// Scale absolute per-bin histogram counts to fractions of their sum.
///
/// The stats graph's `CoarseHistogramBlock` emits absolute per-bin pixel
/// counts (`ReduceSum` over the float bin masks), but
/// `IspController::update_histogram` documents "normalized, sum = 1.0" —
/// the same fraction domain `compute_histogram` already produces. Any raw
/// count readback (e.g. the MNN engine's 16-bin histogram) must pass through
/// here before it reaches the AE update, or a single pixel above the top luma
/// bin latches `highlight_ratio` at 1.0.
///
/// A frame whose bins all read zero (empty stats grid, or non-finite luma)
/// has no total: the zeroed bins stay zero — never NaN — which
/// `update_histogram` reads as "no highlight/shadow evidence": both ratios
/// decay toward neutral and the constrained gain holds. Skipping the update
/// instead would conflate "measured but empty" with "not measured".
///
/// Tracked follow-up: this duplicates `normalize_histogram_bins` in
/// `cam-burn/src/pipeline/stats.rs` (landed in `5a64a552`). P2h step 3 of
/// `docs/architecture/ENGINE_COMMON_ANALYSIS.md` moves it to the shared
/// `cam-engine-common` stats module; until then the two copies must stay in
/// sync.
///
/// Public rather than `pub(crate)` like its neighbours: its only in-crate
/// caller is the `mnn`-gated MNN engine readback, and a crate-private
/// helper with no caller in a no-default-features build would trip the
/// workspace's `-D warnings` dead_code gate.
pub fn normalize_histogram_counts(bins: &mut [f32]) {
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

/// Compute 6x8 zone stats from RGB for multi-illuminant AWB.
pub(crate) fn compute_zone_stats(
    rgb: &[f32],
    width: usize,
    height: usize,
    rows: usize,
    cols: usize,
) -> Vec<f32> {
    let mut zones = Vec::with_capacity(rows * cols * 3);
    for r in 0..rows {
        for c in 0..cols {
            let y_start = r * height / rows;
            let y_end = ((r + 1) * height / rows).min(height);
            let x_start = c * width / cols;
            let x_end = ((c + 1) * width / cols).min(width);
            let mut r_sum = 0.0f64;
            let mut g_sum = 0.0f64;
            let mut b_sum = 0.0f64;
            let mut cnt = 0u64;
            for y in y_start..y_end {
                for x in x_start..x_end {
                    let idx = (y * width + x) * 3;
                    if idx + 2 < rgb.len() {
                        r_sum += rgb[idx] as f64;
                        g_sum += rgb[idx + 1] as f64;
                        b_sum += rgb[idx + 2] as f64;
                        cnt += 1;
                    }
                }
            }
            if cnt > 0 {
                zones.push((r_sum / cnt as f64) as f32);
                zones.push((g_sum / cnt as f64) as f32);
                zones.push((b_sum / cnt as f64) as f32);
            } else {
                zones.push(0.0);
                zones.push(0.0);
                zones.push(0.0);
            }
        }
    }
    zones
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_compute_channel_means() {
        let rgb = vec![0.8, 0.6, 0.4, 0.2, 0.4, 0.6];
        let means = compute_channel_means(&rgb);
        assert!((means[0] - 0.5).abs() < 0.001);
        assert!((means[1] - 0.5).abs() < 0.001);
        assert!((means[2] - 0.5).abs() < 0.001);
    }

    #[test]
    fn test_compute_channel_means_empty() {
        assert_eq!(compute_channel_means(&[]), [0.0; 3]);
    }

    #[test]
    fn test_compute_tone_stats() {
        let rgb = vec![0.1, 0.2, 0.3, 0.9, 0.8, 0.7];
        let stats = compute_tone_stats(&rgb);
        assert!(stats[1] <= stats[0]);
        assert!(stats[2] >= stats[0]);
    }

    #[test]
    fn test_compute_zone_stats() {
        let mut rgb = vec![0.0f32; 4 * 4 * 3];
        for i in 0..4 {
            rgb[i * 3] = 0.8;
        }
        let zones = compute_zone_stats(&rgb, 4, 4, 2, 2);
        assert_eq!(zones.len(), 12);
        assert!(zones[0] > 0.0); // R channel of top-left zone
    }

    #[test]
    fn test_normalize_histogram_counts() {
        // Absolute per-bin counts become fractions summing to 1.0 — the
        // domain update_histogram documents.
        let mut bins = [0.0f32; 16];
        bins[0] = 100.0;
        bins[1] = 200.0;
        bins[2] = 300.0;
        bins[3] = 400.0;
        normalize_histogram_counts(&mut bins);
        let total: f32 = bins.iter().sum();
        assert!((total - 1.0).abs() < 1e-6, "sum must be 1.0, got {total}");
        assert!((bins[0] - 0.1).abs() < 1e-6);
        assert!((bins[1] - 0.2).abs() < 1e-6);
        assert!((bins[2] - 0.3).abs() < 1e-6);
        assert!((bins[3] - 0.4).abs() < 1e-6);
        assert!(bins[4..].iter().all(|value| *value == 0.0));
    }

    #[test]
    fn test_normalize_histogram_counts_zero_sum_stays_zero() {
        // An empty stats grid: no total to divide by. The bins must stay
        // zero — never NaN — so the controller holds its constrained gain
        // instead of latching on a divide-by-zero artifact.
        let mut bins = [0.0f32; 16];
        normalize_histogram_counts(&mut bins);
        assert!(bins.iter().all(|value| *value == 0.0));
        assert!(bins.iter().all(|value| value.is_finite()));
    }

    #[test]
    fn test_normalize_histogram_counts_single_bin_is_unit_fraction() {
        let mut bins = [0.0f32; 16];
        bins[7] = 314_572.0; // one stats grid's worth of pixels
        normalize_histogram_counts(&mut bins);
        assert!((bins[7] - 1.0).abs() < 1e-6);
        assert!(bins
            .iter()
            .enumerate()
            .all(|(index, value)| index == 7 || *value == 0.0));
    }

    #[test]
    fn test_normalize_histogram_counts_clamps_non_finite_and_negative() {
        let mut bins = [0.0f32; 16];
        bins[0] = f32::NAN;
        bins[1] = -5.0;
        bins[2] = 10.0;
        normalize_histogram_counts(&mut bins);
        assert_eq!(bins[0], 0.0);
        assert_eq!(bins[1], 0.0);
        assert!((bins[2] - 1.0).abs() < 1e-6);
        assert!(bins.iter().all(|value| value.is_finite() && *value >= 0.0));

        // All bins unusable: same as the zero-sum case.
        let mut bins = [0.0f32; 16];
        bins[0] = f32::INFINITY;
        bins[1] = -1.0;
        normalize_histogram_counts(&mut bins);
        assert!(bins.iter().all(|value| *value == 0.0));
    }

    #[test]
    fn test_normalize_histogram_counts_realistic_16_bins() {
        // A plausible 540p stats-grid readback: dark-leaning scene, ~314k
        // pixels, a few saturated pixels in the top bins. After normalization
        // every bin is a fraction, the sum is 1.0, and the hl/sh ratios the
        // AE consumes stay in the sane range instead of latching at count
        // magnitudes.
        let counts = [
            12_000.0, 18_000.0, 25_000.0, 31_000.0, 38_000.0, 42_000.0, 40_000.0, 35_000.0,
            28_000.0, 20_000.0, 13_000.0, 7_000.0, 3_000.0, 1_200.0, 400.0, 172.0,
        ];
        let mut bins = counts;
        normalize_histogram_counts(&mut bins);
        let total: f32 = bins.iter().sum();
        assert!((total - 1.0).abs() < 1e-6, "sum must be 1.0, got {total}");
        assert!(bins.iter().all(|value| value.is_finite() && *value >= 0.0));
        let sum: f32 = counts.iter().sum();
        for (bin, count) in bins.iter().zip(counts.iter()) {
            assert!((bin - count / sum).abs() < 1e-6);
        }
        let hl = bins[14] + bins[15];
        let sh = bins[0] + bins[1];
        assert!(hl < 0.01, "highlight fraction must stay tiny, got {hl}");
        assert!(sh > 0.05, "shadow fraction must stay visible, got {sh}");
    }
}
