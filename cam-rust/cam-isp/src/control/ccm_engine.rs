//! CCM (Color Correction Matrix) computation and sanitization engine.
//!
//! Ported from `com.camcore.isp.pipeline.controller.CcmEngine` (Java).
//!
//! Provides:
//! - Factory helpers: `identity_ccm`, `default_sensor_ccm`, `zero_ccm`
//! - Quadratic CCT-based CCM interpolation: `quadratic_ccm`, `select_ccm`
//! - CCM goalkeeper: `sanitize_ccm` enforcing ISP invariants

/// Typical mobile sensor raw gray response (R:G:B ratios from HW ISP AWB gains).
/// Derived from Camera2 hardware ISP: hw_awb_rg ≈ 2.2, hw_awb_bg ≈ 1.7
/// → sensor raw gray = `[1/2.2, 1.0, 1/1.7]` ≈ `[0.46, 1.0, 0.60]`.
const SENSOR_GRAY_R: f32 = 0.46;
const SENSOR_GRAY_G: f32 = 1.0;
const SENSOR_GRAY_B: f32 = 0.60;

/// Quadratic coefficients for CCT-based CCM interpolation.
///
/// ccmelement`[i]` = a2`[i]` * cct² + a1`[i]` * cct + a0`[i]`
/// 9 elements × 3 coefficients = 27 floats.
///
/// Fitted from 3-point targets at 2000K, 6500K, 10000K.
/// All off-diagonals are negative across full CCT range — no purple contamination.
const CCM_QUADRATIC: [f32; 27] = [
    // a2                    a1                      a0
    4.960_317_5e-9,
    -1.532_738_1e-4,
    2.586_706_4, // R-R
    -5.357_142_7e-9,
    1.455_357_1e-4,
    -1.269_642_8, // R-G
    3.968_254e-10,
    7.738_095_5e-6,
    -3.170_634_8e-1, // R-B
    2.182_539_7e-9,
    -7.440_476e-6,
    -3.438_492e-1, // G-R
    -6.150_793_7e-9,
    3.005_952_4e-5,
    1.714_484_1, // G-G
    3.968_254e-9,
    -2.261_904_8e-5,
    -3.706_349e-1, // G-B
    -3.968_254e-10,
    -7.738_095_5e-6,
    -3.293_651e-2, // B-R
    2.380_952_3e-9,
    -5.357_142_8e-5,
    -2.023_809_6e-1, // B-G
    -1.984_127e-9,
    6.130_952_5e-5,
    1.235_317_5, // B-B
];

/// Clamp feedback flags.
pub const CCM_R_OUT_NEGATIVE: i32 = 0x01;
pub const CCM_AWB_UNFEASIBLE: i32 = 0x02;
pub const CCM_DIAGONAL_EXTREME: i32 = 0x04;

// ── Factory helpers ──

/// Identity 3×3 CCM (row-major).
pub fn identity_ccm() -> [f32; 9] {
    [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
}

/// Zero offset 3×3 CCM (row-major).
pub fn zero_ccm() -> [f32; 9] {
    [0.0; 9]
}

/// Default sensor→sRGB CCM for typical mobile Bayer sensors.
/// Each row sums ≈ 1.0 to preserve white point for neutral input.
pub fn default_sensor_ccm() -> [f32; 9] {
    [1.40, -0.30, -0.10, -0.25, 1.45, -0.20, -0.05, -0.30, 1.35]
}

// ── CCT-based CCM interpolation ──

/// Compute CCM from CCT using quadratic fit.
///
/// @param cct Correlated color temperature in Kelvin (2000-10000)
/// @return 3×3 CCM matrix (row-major, row-normalized)
pub fn quadratic_ccm(cct: i32) -> [f32; 9] {
    let cct_f = cct as f32;
    let mut raw = [0.0f32; 9];
    for i in 0..9 {
        let a2 = CCM_QUADRATIC[i * 3];
        let a1 = CCM_QUADRATIC[i * 3 + 1];
        let a0 = CCM_QUADRATIC[i * 3 + 2];
        raw[i] = a2 * cct_f * cct_f + a1 * cct_f + a0;
    }

    // Row-normalize: each row sums to 1.0
    let mut result = [0.0f32; 9];
    for row in 0..3 {
        let base = row * 3;
        let row_sum: f32 = raw[base..base + 3].iter().sum();
        if row_sum > 0.001 {
            for col in 0..3 {
                result[base + col] = raw[base + col] / row_sum;
            }
        } else {
            // Fallback to identity for degenerate case
            result[base + row] = 1.0;
        }
    }
    result
}

/// Select (and optionally interpolate) CCM for the given CCT.
///
/// Base estimate: quadratic polynomial fit from 3-point targets.
///
/// @param cct Correlated color temperature in Kelvin
/// @return 3×3 CCM matrix (row-major, sanitized)
pub fn select_ccm(cct: i32) -> [f32; 9] {
    let mut quad = quadratic_ccm(cct);
    sanitize_ccm(&mut quad, cct, "quad", None, None);
    quad
}

// ── CCM goalkeeper ──

/// Upper bound on the magnitude of one row's cross-channel terms.
///
/// A CCM exists to remove cross-channel bleed, so its off-diagonals are small
/// negatives: a typical sensor matrix has rows like `[1.5, -0.4, -0.1]`, where
/// the off-diagonals add up to about 0.5. The quadratic CCT fit here returns
/// rows adding up to 0.89 — nearly twice that — and the excess is what clips a
/// channel on most real colours. A clipped channel changes hue outright, so the
/// picture reads as "the colours are wrong" rather than as a tint.
pub const MAX_OFF_DIAGONAL: f32 = 0.55;

/// Largest per-row sum of absolute off-diagonal terms.
///
/// Rows are normalised to sum to one, so this is also how much of the output is
/// taken from the *other* channels: 0.5 means half the signal comes from
/// cross-talk, which is already aggressive.
pub fn off_diagonal_spread(m: &[f32; 9]) -> f32 {
    (0..3)
        .map(|r| {
            let base = r * 3;
            let diag = m[base + r].abs();
            let total: f32 = m[base..base + 3].iter().map(|v| v.abs()).sum();
            (total - diag).max(0.0)
        })
        .fold(0.0, f32::max)
}

/// Shrink `m`'s cross-channel terms until no row exceeds `limit`.
///
/// The off-diagonals are scaled by `k` and the diagonal is rebuilt from the row
/// sum, so every row still sums to one and neutrals stay neutral by
/// construction rather than by a second normalisation pass. The result stays in
/// the same family the fit produces — a milder amount of the same correction.
fn limit_off_diagonal(m: &mut [f32; 9], limit: f32) -> bool {
    let spread = off_diagonal_spread(m);
    if !spread.is_finite() || spread <= limit {
        return false;
    }
    let k = limit / spread;
    for r in 0..3 {
        let base = r * 3;
        let mut off_sum = 0.0f32;
        for c in 0..3 {
            if c != r {
                m[base + c] *= k;
                off_sum += m[base + c];
            }
        }
        m[base + r] = 1.0 - off_sum;
    }
    true
}

/// Clamp a matrix back into the CCM family: off-diagonals into `[-1, 0]`
/// and the main diagonal into `[0.5, 3.0]`.
///
/// Returns `(changed, diagonal_extreme)`; `diagonal_extreme` is only set for a
/// diagonal clamp so it can drive `CCM_DIAGONAL_EXTREME`.
fn clamp_shape(m: &mut [f32; 9]) -> (bool, bool) {
    let mut changed = false;
    for i in 0..9 {
        if i != 0 && i != 4 && i != 8 {
            if m[i] > 0.0 {
                m[i] = 0.0;
                changed = true;
            }
            if m[i] < -1.0 {
                m[i] = -1.0;
                changed = true;
            }
        }
    }
    let mut diagonal_extreme = false;
    for &idx in &[0, 4, 8] {
        if m[idx] < 0.5 {
            m[idx] = 0.5;
            changed = true;
            diagonal_extreme = true;
        }
        if m[idx] > 3.0 {
            m[idx] = 3.0;
            changed = true;
            diagonal_extreme = true;
        }
    }
    (changed, diagonal_extreme)
}

/// Normalize row `r` to sum to one, falling back to the identity row when the
/// sum is unusable. Returns `true` when the row changed.
///
/// Unlike the first-pass normalization this never skips a row: a diagonal-only
/// `[0, 0.5, 0]` left behind by the clamps is exactly the case that must be
/// repaired to `[0, 1, 0]`.
fn normalize_row(m: &mut [f32; 9], r: usize) -> bool {
    let base = r * 3;
    let row_sum: f32 = m[base..base + 3].iter().sum();
    if row_sum.is_finite() && (row_sum - 1.0).abs() <= 0.0001 {
        return false;
    }
    if row_sum.is_finite() && row_sum >= 0.5 {
        let inv = 1.0 / row_sum;
        for c in 0..3 {
            m[base + c] *= inv;
        }
    } else {
        m[base] = 0.0;
        m[base + 1] = 0.0;
        m[base + 2] = 0.0;
        m[base + r] = 1.0;
    }
    true
}

/// Validate and clamp a 3×3 CCM matrix (row-major) against ISP sanity criteria.
///
/// Enforced invariants:
/// 1. Each row sums to 1.0 (neutral preservation).
/// 2. R-B < 0 and B-R < 0 (no purple cross-contamination).
/// 3. All off-diagonals ∈ `[-1.0, 0]` (no positive cross-talk).
/// 4. Main diagonal ∈ `[0.5, 3.0]` (reasonable gain range).
/// 5. AWB feasibility: for sensor gray `[0.46, 1.0, 0.60]`,
///    required R_gain, B_gain ∈ `[0.5, 3.0]` (no AWB clamp saturation).
///
/// @param matrix 3×3 row-major CCM (modified in place)
/// @param cct    CCT hint for diagnostics (default 5500)
/// @param tag    Short tag for log messages
/// @param flags  Optional mutable reference to clamp flags (set when clamping occurs)
/// @param cct_ref  Optional mutable reference to clamp CCT ref
pub fn sanitize_ccm(
    matrix: &mut [f32; 9],
    cct: i32,
    tag: &str,
    flags: Option<&mut i32>,
    cct_ref: Option<&mut i32>,
) {
    let orig = *matrix;
    let mut clamped = false;

    // Clone the option references into local booleans so we don't need
    // to destructure flags/cct_ref multiple times (they can't be moved).
    let mut flag_value = 0i32;
    let mut cct_ref_value = 0i32;
    let has_flags = flags.is_some();
    let has_cct_ref = cct_ref.is_some();
    if let Some(f) = flags.as_ref() {
        flag_value = **f;
    }
    if let Some(c) = cct_ref.as_ref() {
        cct_ref_value = **c;
    }

    macro_rules! or_flag {
        ($bit:expr) => {
            flag_value |= $bit;
        };
    }
    macro_rules! set_cct {
        () => {
            if has_cct_ref {
                cct_ref_value = cct;
            }
        };
    }

    // ── 0. Reject non-finite entries ──
    // NaN compares false against every range check, so it would slip through
    // all the guards below untouched; Inf can also poison a row sum when it is
    // multiplied by 1/sum. Replace each with the neutral value for its
    // position before clamping.
    for i in 0..9 {
        if !matrix[i].is_finite() {
            matrix[i] = if i == 0 || i == 4 || i == 8 { 1.0 } else { 0.0 };
            clamped = true;
        }
    }

    // ── 1. Row-normalize ──
    // Renormalizing divides by the row sum, so the amplification factor is
    // 1/row_sum: bound it at 2× (row_sum >= 0.5) and fall back to the
    // identity row below that — a collapsed sum is cancellation garbage
    // (raw model rows can hold large entries that cancel), which scaling
    // would only blow up. Diagonal-only rows are left for step 4 to bound
    // their gain, then normalized in step 6.
    for r in 0..3 {
        let base = r * 3;
        let row_sum: f32 = matrix[base..base + 3].iter().sum();
        if !row_sum.is_finite() || (row_sum - 1.0).abs() > 0.0001 {
            let diag_idx = base + r;
            let off_diag_sum = row_sum - matrix[diag_idx];
            if row_sum.is_finite() && off_diag_sum.abs() < 0.001 && row_sum > 0.001 {
                // Diagonal-only row — step 4 clamps the gain into range.
                continue;
            }
            if row_sum.is_finite() && row_sum >= 0.5 {
                let inv = 1.0 / row_sum;
                for c in 0..3 {
                    matrix[base + c] *= inv;
                }
                clamped = true;
            } else {
                // Degenerate row (zero, negative, or collapsed sum): fall
                // back to identity row.
                matrix[base] = 0.0;
                matrix[base + 1] = 0.0;
                matrix[base + 2] = 0.0;
                matrix[base + r] = 1.0;
                clamped = true;
            }
        }
    }

    // ── 2. Enforce negative R-B and B-R (anti-purple) ──
    if matrix[2] > 0.001 {
        matrix[2] = -0.05;
        clamped = true;
    }
    if matrix[6] > 0.001 {
        matrix[6] = -0.05;
        clamped = true;
    }

    // ── 3-4. Clamp off-diagonals to [-1.0, 0] and main diagonal to [0.5, 3.0] ──
    let (shape_changed, diagonal_extreme) = clamp_shape(matrix);
    if shape_changed {
        clamped = true;
    }
    if diagonal_extreme {
        or_flag!(CCM_DIAGONAL_EXTREME);
        set_cct!();
    }

    // ── 5. Bound the cross-channel magnitude ──
    //
    // Steps 1-4 constrain the matrix's *shape* — rows sum to one, off-diagonals
    // negative, diagonal in range. None of them notices a matrix that satisfies
    // all three while still dragging nearly a full unit of signal from the
    // other channels, which is the case that clips and shifts hue.
    if limit_off_diagonal(matrix, MAX_OFF_DIAGONAL) {
        clamped = true;
        or_flag!(CCM_DIAGONAL_EXTREME);
        set_cct!();
    }

    // ── 6. Re-normalize after clamping ──
    // The clamps in steps 3-4 can collapse a row's sum (a healthy row loses
    // its positive off-diagonals to step 3 and its diagonal to the 0.5
    // floor), so re-apply step 1's rule here: normalize when the sum is
    // sane, identity-fall-back when it is not, and never skip a row — the
    // row-sum-1 invariant is what keeps neutral input neutral.
    for r in 0..3 {
        normalize_row(matrix, r);
    }

    // ── 6. AWB feasibility: sensor gray → check required gains ──
    let r_out = matrix[0] * SENSOR_GRAY_R + matrix[1] * SENSOR_GRAY_G + matrix[2] * SENSOR_GRAY_B;
    let g_out = matrix[3] * SENSOR_GRAY_R + matrix[4] * SENSOR_GRAY_G + matrix[5] * SENSOR_GRAY_B;
    let b_out = matrix[6] * SENSOR_GRAY_R + matrix[7] * SENSOR_GRAY_G + matrix[8] * SENSOR_GRAY_B;

    // Flag: R output for sensor gray is negative → CCT estimate is fundamentally wrong
    if r_out < 0.001 {
        or_flag!(CCM_R_OUT_NEGATIVE);
        set_cct!();
    }

    // Scale R row so R_gain = g_out / r_out ≈ 2.0 (midpoint of feasible range)
    let mut awb_unfeasible = false;
    if r_out > 0.001 {
        let r_gain = g_out / r_out;
        if !(0.5..=3.0).contains(&r_gain) {
            let scale = (g_out * 0.5) / r_out; // yields R_gain = 2.0
            if scale.is_finite() {
                for c in 0..3 {
                    matrix[c] *= scale;
                }
                normalize_row(matrix, 0);
            }
            clamped = true;
            awb_unfeasible = true;
        }
    }

    // Scale B row so B_gain = g_out / b_out ≈ 2.0
    if b_out > 0.001 {
        let b_gain = g_out / b_out;
        if !(0.5..=3.0).contains(&b_gain) {
            let scale = (g_out * 0.5) / b_out;
            if scale.is_finite() {
                for c in 0..3 {
                    matrix[6 + c] *= scale;
                }
                normalize_row(matrix, 2);
            }
            clamped = true;
            awb_unfeasible = true;
        }
    }
    if awb_unfeasible {
        or_flag!(CCM_AWB_UNFEASIBLE);
        set_cct!();
        // The feasibility scale multiplies a whole row, so it can push the
        // off-diagonals past MAX_OFF_DIAGONAL (or flip them positive when the
        // gain is negative) and leave the row sum != 1. Re-apply the shape
        // guards so this step can never emit an out-of-family matrix.
        let (shape_changed, diagonal_extreme) = clamp_shape(matrix);
        if shape_changed {
            clamped = true;
        }
        if diagonal_extreme {
            or_flag!(CCM_DIAGONAL_EXTREME);
            set_cct!();
        }
        if limit_off_diagonal(matrix, MAX_OFF_DIAGONAL) {
            clamped = true;
            or_flag!(CCM_DIAGONAL_EXTREME);
            set_cct!();
        }
        for r in 0..3 {
            normalize_row(matrix, r);
        }
    }

    if clamped {
        let fixed_r_out =
            matrix[0] * SENSOR_GRAY_R + matrix[1] * SENSOR_GRAY_G + matrix[2] * SENSOR_GRAY_B;
        let fixed_g_out =
            matrix[3] * SENSOR_GRAY_R + matrix[4] * SENSOR_GRAY_G + matrix[5] * SENSOR_GRAY_B;
        let fixed_b_out =
            matrix[6] * SENSOR_GRAY_R + matrix[7] * SENSOR_GRAY_G + matrix[8] * SENSOR_GRAY_B;
        let fixed_rg = if fixed_r_out > 0.0 {
            fixed_g_out / fixed_r_out
        } else {
            0.0
        };
        let fixed_bg = if fixed_b_out > 0.0 {
            fixed_g_out / fixed_b_out
        } else {
            0.0
        };
        let src_rg = if r_out > 0.0 { g_out / r_out } else { 0.0 };
        let src_bg = if b_out > 0.0 { g_out / b_out } else { 0.0 };
        log::warn!(
            "CcmGuard {} CCT={}\n  IN:  [{:+.4},{:+.4},{:+.4}]  OUT: [{:+.4},{:+.4},{:+.4}]\n  IN:  [{:+.4},{:+.4},{:+.4}]  OUT: [{:+.4},{:+.4},{:+.4}]\n  IN:  [{:+.4},{:+.4},{:+.4}]  OUT: [{:+.4},{:+.4},{:+.4}]\n  R_gain: {:.2}->{:.2}  B_gain: {:.2}->{:.2}",
            tag, cct,
            orig[0], orig[1], orig[2], matrix[0], matrix[1], matrix[2],
            orig[3], orig[4], orig[5], matrix[3], matrix[4], matrix[5],
            orig[6], orig[7], orig[8], matrix[6], matrix[7], matrix[8],
            src_rg, fixed_rg, src_bg, fixed_bg,
        );
    }

    // Write back flag values
    if has_flags {
        if let Some(f) = flags {
            *f = flag_value;
        }
    }
    if has_cct_ref {
        if let Some(c) = cct_ref {
            *c = cct_ref_value;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_identity_ccm() {
        let ccm = identity_ccm();
        assert_eq!(ccm[0], 1.0);
        assert_eq!(ccm[4], 1.0);
        assert_eq!(ccm[8], 1.0);
        for i in 0..9 {
            if i != 0 && i != 4 && i != 8 {
                assert_eq!(ccm[i], 0.0);
            }
        }
    }

    #[test]
    fn test_default_sensor_ccm_row_sums() {
        let ccm = default_sensor_ccm();
        for row in 0..3 {
            let base = row * 3;
            let sum: f32 = ccm[base..base + 3].iter().sum();
            assert!((sum - 1.0).abs() < 0.01, "Row {} sum = {}", row, sum);
        }
    }

    #[test]
    fn test_quadratic_ccm_daylight() {
        let ccm = quadratic_ccm(5500);
        // All rows should sum to ≈1.0
        for row in 0..3 {
            let base = row * 3;
            let sum: f32 = ccm[base..base + 3].iter().sum();
            assert!(
                (sum - 1.0).abs() < 0.01,
                "Row {} sum = {} at 5500K",
                row,
                sum
            );
        }
        // Off-diagonals should be negative
        for i in 0..9 {
            if i != 0 && i != 4 && i != 8 {
                assert!(
                    ccm[i] < 0.0,
                    "Element {} = {} should be negative at 5500K",
                    i,
                    ccm[i]
                );
            }
        }
    }

    #[test]
    fn test_quadratic_ccm_warm_cool() {
        let warm = quadratic_ccm(3000);
        let cool = quadratic_ccm(8000);
        // CCM varies with CCT — warm and cool should differ
        let diff = warm
            .iter()
            .zip(cool.iter())
            .map(|(a, b)| (a - b).abs())
            .sum::<f32>();
        assert!(
            diff > 0.01,
            "Warm and cool CCM should differ: diff={}",
            diff
        );
    }

    #[test]
    fn test_sanitize_identity() {
        let mut ccm = identity_ccm();
        // Identity should pass through unmodified
        sanitize_ccm(&mut ccm, 5500, "test", None, None);
        assert_eq!(ccm, identity_ccm());
    }

    #[test]
    fn test_sanitize_fixes_purple() {
        let mut ccm = [1.0, 0.0, 0.5, 0.0, 1.0, 0.0, 0.5, 0.0, 1.0];
        sanitize_ccm(&mut ccm, 5500, "test", None, None);
        // R-B (index 2) and B-R (index 6) should be negative
        assert!(ccm[2] < 0.0, "R-B should be negative: {}", ccm[2]);
        assert!(ccm[6] < 0.0, "B-R should be negative: {}", ccm[6]);
    }

    #[test]
    fn test_sanitize_sets_clamp_flags() {
        let mut ccm = [0.1, 0.0, 0.0, 0.0, 0.1, 0.0, 0.0, 0.0, 0.1]; // very weak diagonal
        let mut flags: i32 = 0;
        let mut cct_ref: i32 = 5500;
        sanitize_ccm(&mut ccm, 6000, "test", Some(&mut flags), Some(&mut cct_ref));
        assert!(
            flags & CCM_DIAGONAL_EXTREME != 0,
            "DIAGONAL_EXTREME flag should be set"
        );
        assert_eq!(cct_ref, 6000);
    }

    #[test]
    fn test_sanitize_preserves_and_ors_existing_flags() {
        // Flags accumulate across frames until the AWB reaction consumes
        // them: a clean matrix must leave pending bits untouched.
        let mut flags = CCM_AWB_UNFEASIBLE;
        let mut cct_ref = 4000;
        let mut ccm = identity_ccm();
        sanitize_ccm(&mut ccm, 5500, "test", Some(&mut flags), Some(&mut cct_ref));
        assert_eq!(
            flags, CCM_AWB_UNFEASIBLE,
            "clean matrix must keep pending flags"
        );
        assert_eq!(cct_ref, 4000, "clean matrix must not move the CCT ref");

        // A clamping matrix ORs its own bit in and records its CCT.
        let mut ccm = [
            3.5, -1.5, -1.0, //
            0.0, 1.0, 0.0, //
            0.0, 0.0, 1.0,
        ];
        sanitize_ccm(&mut ccm, 6000, "test", Some(&mut flags), Some(&mut cct_ref));
        assert_eq!(flags, CCM_AWB_UNFEASIBLE | CCM_DIAGONAL_EXTREME);
        assert_eq!(cct_ref, 6000);
    }

    #[test]
    fn test_select_ccm() {
        for cct in [3000, 5500, 8000].iter() {
            let ccm = select_ccm(*cct);
            // All rows should sum to ≈1.0
            for row in 0..3 {
                let base = row * 3;
                let sum: f32 = ccm[base..base + 3].iter().sum();
                assert!(
                    (sum - 1.0).abs() < 0.01,
                    "Row {} sum = {} at {}K",
                    row,
                    sum,
                    cct
                );
            }
            // R-B and B-R should be negative
            assert!(ccm[2] < 0.0, "R-B = {} at {}K", ccm[2], cct);
            assert!(ccm[6] < 0.0, "B-R = {} at {}K", ccm[6], cct);
        }
    }

    #[test]
    fn test_sanitize_awb_feasibility() {
        // A CCM with R-R extreme and strong positive R-G that requires AWB fixup
        // After R-R clamped to 3.0, R-G=1.0 is clamped to 0, then R row = [3.0, 0, 0]
        // But after row normalization (diagonal-only detected, skip), r_out = 3.0*0.46 = 1.38
        // r_gain = 1.0/1.38 = 0.72 — still in range.
        // Use a different matrix where G row also affects: make G-R > 0 so G row doesn't
        // produce neutral output, making AWB gains unfeasible.
        // Actually, let's use a matrix where r_out is huge and g_out is small.
        let mut ccm = [
            3.0, -2.0, 0.0, // R row: off-diag = -2.0, one-diag = 3.0
            0.0, 1.0, 0.0, // G row: identity
            0.0, 0.0, 1.0, // B row: identity
        ];
        let mut flags = 0i32;
        // R row sum = 3.0 - 2.0 + 0 = 1.0. Normalize: (3/1, -2/1, 0/1) = (3.0, -2.0, 0.0)
        // r_out = 3.0*0.46 + (-2.0)*1.0 + 0*0.60 = 1.38 - 2.0 = -0.62 < 0.001
        // This should trigger R_OUT_NEGATIVE
        sanitize_ccm(&mut ccm, 4000, "awb_test", Some(&mut flags), None);
        // Should have set AWB_UNFEASIBLE flag (r_gain would be > 3.0)
        assert!(
            flags & CCM_AWB_UNFEASIBLE != 0,
            "AWB_UNFEASIBLE should be set (flags=0x{:x})",
            flags
        );
        // R row should now give non-negative output for sensor gray
        let r_out = ccm[0] * SENSOR_GRAY_R + ccm[1] * SENSOR_GRAY_G + ccm[2] * SENSOR_GRAY_B;
        assert!(r_out >= 0.0, "R output should be non-negative: {}", r_out);
    }

    /// Every row of a sanitized matrix must sum to 1 and stay bounded —
    /// the two invariants the on-device log broke (2026-12-11).
    fn assert_neutral_and_bounded(ccm: &[f32; 9], what: &str) {
        for row in 0..3 {
            let base = row * 3;
            let sum: f32 = ccm[base..base + 3].iter().sum();
            assert!(
                (sum - 1.0).abs() < 1e-3,
                "{what}: row {row} sums to {sum} (matrix {ccm:?})"
            );
            for &v in &ccm[base..base + 3] {
                assert!(
                    v.abs() <= 3.0,
                    "{what}: entry {v} exceeds the 3.0 bound (matrix {ccm:?})"
                );
            }
        }
    }

    #[test]
    fn test_sanitize_bounds_collapsed_row() {
        // First frame observed on device: the B row loses its positive
        // off-diagonal and hits the 0.5 diagonal floor, collapsing its sum
        // to ~0.013. Step 6 used to divide by that sum and emit
        // [-37.8, 0, 38.8]; it must fall back to the identity row instead.
        let mut ccm = [
            1.7807, -0.6055, -1.2246, //
            0.9823, 0.0921, -0.1428, //
            -0.4764, 1.3644, 0.0900,
        ];
        sanitize_ccm(&mut ccm, 5500, "test", None, None);
        assert_neutral_and_bounded(&ccm, "collapsed row");
        assert_eq!(ccm[6], 0.0, "B row must fall back to identity: {ccm:?}");
        assert_eq!(ccm[7], 0.0);
        assert_eq!(ccm[8], 1.0);
    }

    #[test]
    fn test_sanitize_repairs_diagonal_only_row() {
        // A healthy green row whose positive off-diagonals are zeroed by
        // step 3 and whose diagonal hits the 0.5 floor ends up as the
        // diagonal-only [0, 0.5, 0] — halving green. Step 6 must normalize
        // it back to [0, 1, 0] instead of skipping diagonal-only rows.
        let mut ccm = [
            1.0, 0.0, 0.0, //
            0.68, -0.12, 0.23, //
            0.0, 0.0, 1.0,
        ];
        sanitize_ccm(&mut ccm, 5500, "test", None, None);
        assert_neutral_and_bounded(&ccm, "diagonal-only row");
        assert_eq!(ccm[4], 1.0, "green gain must be 1: {ccm:?}");
    }

    #[test]
    fn test_sanitize_rejects_cancellation_row() {
        // Raw model rows can hold large entries that cancel to a small
        // sum; renormalizing those (up to 1000x) explodes the matrix, so a
        // sub-0.5 sum must fall back to identity at step 1.
        let mut ccm = [
            5.0, -4.8, 0.1, //
            0.0, 1.0, 0.0, //
            0.0, 0.0, 1.0,
        ];
        sanitize_ccm(&mut ccm, 5500, "test", None, None);
        assert_neutral_and_bounded(&ccm, "cancellation row");
        assert_eq!(ccm[0], 1.0, "R row must fall back to identity: {ccm:?}");
    }

    #[test]
    fn test_sanitize_rejects_non_finite() {
        // NaN compares false against every range check and Inf * 0 becomes
        // NaN in the row normalization, so without an explicit guard the
        // matrix would come back non-finite.
        let mut ccm = [
            f32::NAN,
            0.0,
            0.0, //
            0.0,
            f32::INFINITY,
            0.0, //
            0.0,
            0.0,
            f32::NEG_INFINITY,
        ];
        sanitize_ccm(&mut ccm, 5500, "test", None, None);
        assert!(
            ccm.iter().all(|v| v.is_finite()),
            "non-finite entry escaped: {ccm:?}"
        );
        assert_neutral_and_bounded(&ccm, "non-finite");
    }

    #[test]
    fn test_sanitize_extreme_rows_stay_neutral() {
        // An overflowing row sum must fall back to identity instead of
        // dividing by Inf, and mixed-sign rows must not leave a row sum
        // other than one.
        let cases: [[f32; 9]; 3] = [
            [0.0; 9],
            [
                f32::MAX,
                f32::MAX,
                f32::MAX, //
                0.0,
                1.0,
                0.0, //
                0.0,
                0.0,
                1.0,
            ],
            [
                1.0, 1.0, 1.0, //
                -1.0, -1.0, -1.0, //
                2.0, 2.0, 2.0,
            ],
        ];
        for (i, case) in cases.iter().enumerate() {
            let mut ccm = *case;
            sanitize_ccm(&mut ccm, 5500, "test", None, None);
            assert_neutral_and_bounded(&ccm, &format!("case {i}"));
        }
    }

    #[test]
    fn test_select_ccm_extreme_cct() {
        // CCT is an i32 hint; the quadratic fit must stay finite and
        // neutral-preserving outside the documented 2000-10000 K range.
        for cct in [i32::MIN, -1, 0, 1, i32::MAX] {
            let ccm = select_ccm(cct);
            assert!(
                ccm.iter().all(|v| v.is_finite()),
                "non-finite CCM at {cct}K: {ccm:?}"
            );
            assert_neutral_and_bounded(&ccm, &format!("cct {cct}"));
        }
    }

    #[test]
    fn test_sanitize_awb_scaling_stays_bounded() {
        // AWB feasibility scaling multiplies a whole row; the result must
        // still satisfy the row-sum and magnitude invariants.
        let mut ccm = [
            1.55, -0.55, 0.0, //
            0.0, 1.0, 0.0, //
            0.0, 0.0, 1.0,
        ];
        sanitize_ccm(&mut ccm, 5500, "test", None, None);
        assert_neutral_and_bounded(&ccm, "awb scaling");
        assert!(
            off_diagonal_spread(&ccm) <= MAX_OFF_DIAGONAL + 1e-3,
            "off-diagonal spread {} exceeds the bound: {ccm:?}",
            off_diagonal_spread(&ccm)
        );
    }
}
