//! Statistics math shared by the ISP engine crates.
//!
//! Pure f32-array helpers over the stats tensors the graphs emit; no
//! feature gates, no engine types. The histogram counts→fractions
//! normalization here is the single source of truth (P2h step 3,
//! `docs/architecture/ENGINE_COMMON_ANALYSIS.md` §2 row 8): Burn's
//! `parse_histogram` and the MNN staged readback — which reaches it through
//! `cam-isp`'s `stats::normalize_histogram_counts` wrapper — both delegate
//! to it.

/// Scale absolute per-bin histogram counts to fractions of their sum.
///
/// The stats graphs' `CoarseHistogramBlock` emits absolute per-bin pixel
/// counts (`ReduceSum` over the float bin masks), but
/// `IspController::update_histogram` documents "normalized, sum = 1.0":
/// a single counted pixel in the top luma bin would otherwise latch
/// `highlight_ratio` at 1.0 and pin `hist_constrained_gain` at its 0.3
/// floor. This function is the single source of truth for that conversion
/// (P2h step 3): every graph-readback engine feeds the AE update through
/// it. The bin count is free — the graphs emit 16 coarse bins today, the
/// CPU engine builds 256 luma bins — the math is per-bin and sum-based.
///
/// A frame whose bins all read zero (empty stats grid, or non-finite luma)
/// has no total: the zeroed bins stay zero — never NaN — which
/// `update_histogram` reads as "no highlight/shadow evidence": both ratios
/// decay toward neutral and the constrained gain holds. Skipping the update
/// instead would conflate "measured but empty" with "not measured".
///
/// Not shared: the CPU engine's `compute_histogram` (cam-isp) normalises
/// against the processed-pixel count instead of the bin sum — pixels whose
/// rounded luma falls outside [0, 255] are dropped there, so its fractions
/// sum to ≤ 1.0. That is a different contract, kept separate on purpose.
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn counts_become_fractions_summing_to_one() {
        // The counts summing to a stats grid's pixel count must become
        // fractions summing to 1.0, the domain `update_histogram` expects.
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
    fn zero_sum_stays_zero_never_nan() {
        // An empty stats grid: no total to divide by. The bins must stay
        // zero — never NaN — so the controller holds its constrained gain
        // instead of latching on a divide-by-zero artifact.
        let mut bins = [0.0f32; 16];
        normalize_histogram_counts(&mut bins);
        assert!(bins.iter().all(|value| *value == 0.0));
        assert!(bins.iter().all(|value| value.is_finite()));
    }

    #[test]
    fn single_bin_becomes_a_unit_fraction() {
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
    fn non_finite_and_negative_bins_are_clamped() {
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
    fn realistic_16_bin_readback_normalizes_to_fractions() {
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
