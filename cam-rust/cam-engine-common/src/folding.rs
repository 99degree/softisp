//! Per-frame param folding shared by the ISP engine crates (P2h step 5).
//!
//! Pure f32-array math with no tensor names, dtypes, or sink detection: the
//! engines keep their alias-presence detection and write plumbing and pass
//! resolved booleans/scalars in. The source of truth is the MNN writer set
//! (`cam-isp/src/mnnengine/tensors/*`), which Burn's `apply_runtime_inputs`
//! mirrors; the expressions moved here verbatim (not re-derived) so the Burn
//! 1e-3 parity gate and the MNN fused-CCM probe stay bit-identical.
//!
//! Tone inputs are resolved scalars rather than a `ToneParams` reference:
//! MNN's writers hold `cam_types::ToneParams` (plus
//! `cam_isp::isp_params::IspParams` for the per-frame overrides) while
//! Burn's `RuntimeContext` holds `cam_isp::isp_params::ToneParams`, and this
//! crate may only depend on `cam-types` — so both engines pass their shared
//! fields (gamma, contrast, brightness) by value.
//!
//! Three documented divergences between the engines are deliberately NOT
//! unified here; each function's doc says which engine keeps which variant
//! and why:
//!
//! 1. **Black level domain** — [`blc_normalized`] implements Burn's semantics
//!    (sensor-count offsets normalized by the white level). MNN keeps writing
//!    BLC *raw* (`cam-isp` `tensors/pipeline.rs`): its fused RAW heads work
//!    in raw counts. Tract adopts the normalized form when it opts into
//!    folding (the drift fix).
//! 2. **Clip upper bound** — [`ToneScalars::clip_one`] is Burn's 1.0. MNN
//!    keeps its `input_scale`-dependent rule (the pipeline defers the divide
//!    to the display Conv when the scale is not 1.0).
//! 3. **Exposure alias** — [`ToneScalars::exposure`] is Burn's semantics:
//!    the AE gain (floored at 0.05) reaches every exposure alias. MNN keeps
//!    its split: the canonical alias stays 1.0 and the legacy
//!    `ToneBlock/exposure` carries the gain.

/// The per-pattern 3×4 demosaic weight table, selected by Bayer pattern.
///
/// The demosaic operation extracts 2×2 Bayer quadrants into 3 RGB output
/// channels; the weights depend on the sensor's Bayer pattern:
///
///   Pattern 0 (RGGB):  R=[1,0,0,0]  G=[0,½,½,0]  B=[0,0,0,1]
///   Pattern 1 (GRBG):  R=[0,1,0,0]  G=[½,0,0,½]  B=[0,0,1,0]
///   Pattern 2 (GBRG):  R=[0,0,1,0]  G=[½,0,0,½]  B=[0,1,0,0]
///   Pattern 3 (BGGR):  R=[0,0,0,1]  G=[0,½,½,0]  B=[1,0,0,0]
///
/// The encoding is Android's `SENSOR_INFO_COLOR_FILTER_ARRANGEMENT`
/// (0=RGGB, 1=GRBG, 2=GBRG, 3=BGGR, `softisp_anw::camera::cfa_to_bayer`),
/// masked to two bits. The pair chosen must be the one whose planes hold the
/// colours the table assumes, i.e. the table's own name — an earlier rotation
/// (1->BGGR, 2->GRBG, 3->GBRG) gave a GRBG sensor BGGR weights and swapped
/// red and blue outright.
pub fn demo_table(pattern: i32) -> [f32; 12] {
    const DEMO_RGGB: [f32; 12] = [1.0, 0.0, 0.0, 0.0, 0.0, 0.5, 0.5, 0.0, 0.0, 0.0, 0.0, 1.0];
    const DEMO_BGGR: [f32; 12] = [0.0, 0.0, 0.0, 1.0, 0.0, 0.5, 0.5, 0.0, 1.0, 0.0, 0.0, 0.0];
    const DEMO_GRBG: [f32; 12] = [0.0, 1.0, 0.0, 0.0, 0.5, 0.0, 0.0, 0.5, 0.0, 0.0, 1.0, 0.0];
    const DEMO_GBRG: [f32; 12] = [0.0, 0.0, 1.0, 0.0, 0.5, 0.0, 0.0, 0.5, 0.0, 1.0, 0.0, 0.0];

    match pattern & 3 {
        1 => DEMO_GRBG,
        2 => DEMO_GBRG,
        3 => DEMO_BGGR,
        _ => DEMO_RGGB,
    }
}

/// Fused CCM weights and the fused-CCM bias.
///
/// Returns `(fused, bias)` for `DEMOSAICCCMBLOCK/W [3,4,1,1]` and
/// `DEMOSAICCCMBLOCK/B [3]`:
///
/// - `fused[i,j] = Σₖ ccm[i,k] · demo[k,j]`, times `wb[j]` when `wb_folded`
///   (the WB fold belongs here only when this fused tensor is the real sink;
///   when the primitive demosaic survives, [`demosaic_wb_fold`] keeps the
///   same exact per-plane scale), times `contrast` when no separate tone
///   stage is present.
/// - `bias` is `[brightness; 3]` when no tone stage is present, else zeros.
///
/// **Trap:** `tone_stage_present` MUST be a parameter. On a fused chain the
/// `ToneBlock` is still there and reads `ToneBlock/contrast` /
/// `ToneBlock/brightness` from its own tensors further down — folding tone
/// into the weights unconditionally would apply it twice (on a real scene
/// with the controller at contrast 1.3 that multiplies the channels by 1.69
/// and clips). On a flat grey test frame with contrast 1.0 and brightness
/// 0.0 the double application is invisible, which is what let it hide.
pub fn fused_demosaic_ccm(
    ccm: &[f32; 9],
    demo: &[f32; 12],
    wb: &[f32; 4],
    contrast: f32,
    brightness: f32,
    wb_folded: bool,
    tone_stage_present: bool,
) -> ([f32; 12], [f32; 3]) {
    let mut fused = [0.0f32; 12];
    for i in 0..3 {
        for j in 0..4 {
            let mut s = 0.0;
            for k in 0..3 {
                s += ccm[i * 3 + k] * demo[k * 4 + j];
            }
            if wb_folded {
                s *= wb[j];
            }
            fused[i * 4 + j] = if tone_stage_present { s } else { s * contrast };
        }
    }
    // CCM bias, plus tone brightness when the tone stage is not there to add
    // it itself.
    let bias = if tone_stage_present {
        [0.0f32; 3]
    } else {
        [brightness; 3]
    };
    (fused, bias)
}

/// Fold the per-plane WB gains into the production demosaic weights.
///
/// `DemosaicBlock/w [3,4,1,1]`: when WB has no block of its own and no fused
/// demosaic+CCM exists, its per-plane scale belongs in these columns:
/// `demo_wb[k,j] = demo[k,j] * wb[j]`. This is exact even though a colour's
/// row can cover two same-colour CFA sites.
///
/// `apply` is the caller's resolved condition: `wb_folded && !fused_ccm_sink`
/// (sink detection stays engine-side).
pub fn demosaic_wb_fold(demo: &[f32; 12], wb: &[f32; 4], apply: bool) -> [f32; 12] {
    let mut demo_wb = *demo;
    if apply {
        for k in 0..3 {
            for j in 0..4 {
                demo_wb[k * 4 + j] *= wb[j];
            }
        }
    }
    demo_wb
}

/// Last-resort fold: scale each CCM column by the WB gain weighted by the
/// demosaic mass of that CFA row.
///
/// `CCMBLOCK/CCM_MATRIX [3,3]`: only when neither demosaic sink exists. Each
/// output colour's rows from the demosaic table touch same-colour sites, so
/// their weighted WB gain is the right per-colour scale for the CCM column:
/// `ccm[i,k] *= Σⱼ demo[k,j]·wb[j] / Σⱼ demo[k,j]`, guarded by
/// `total > 0.0` so an empty CFA row (no mass) leaves its column alone
/// instead of dividing by zero.
///
/// `apply` is the caller's resolved condition:
/// `wb_folded && !fused_ccm_sink && !primitive_demosaic_sink`.
pub fn ccm_wb_fold(ccm: &[f32; 9], demo: &[f32; 12], wb: &[f32; 4], apply: bool) -> [f32; 9] {
    let mut ccm_mat = *ccm;
    if apply {
        for i in 0..3 {
            for k in 0..3 {
                let mut weighted = 0.0f32;
                let mut total = 0.0f32;
                for j in 0..4 {
                    let w = demo[k * 4 + j];
                    weighted += w * wb[j];
                    total += w;
                }
                if total > 0.0 {
                    ccm_mat[i * 3 + k] *= weighted / total;
                }
            }
        }
    }
    ccm_mat
}

/// Normalize sensor-count black-level offsets by the white level.
///
/// The primitive graph divides the frame by `max_val` before subtracting BLC,
/// so the sensor-count offsets must be normalized by the same white level:
/// subtracting raw counts from a [0,1] tensor clamps the whole frame to zero
/// (or, through a non-neutral CCM, to magenta). A non-positive `sensor_max`
/// zeroes the scale instead of dividing — the table collapses to zeros, never
/// NaN/inf.
///
/// **Kept divergence — engine-kept, do not silently unify:** this is Burn's
/// semantics (the API pins the fixed side). MNN does NOT adopt it: its fused
/// RAW heads work in raw counts, so MNN keeps writing BLC raw
/// (`cam-isp/src/mnnengine/tensors/pipeline.rs`). Tract adopts this form
/// when it opts into folding — that is the drift fix (today tract writes raw
/// BLC against a normalized head and blacks out whenever a caller supplies
/// `blc_values`).
pub fn blc_normalized(blc: &[f32; 4], sensor_max: f32) -> [f32; 4] {
    let scale = if sensor_max > 0.0 {
        1.0 / sensor_max
    } else {
        0.0
    };
    blc.map(|value| value * scale)
}

/// The per-frame tone scalars a writer uploads, resolved once.
///
/// The three documented divergences are pinned here to Burn's semantics
/// (the fixed side); see [`tone_scalar_set`] for which engine keeps which
/// variant.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ToneScalars {
    /// `1 / gamma` for the `ToneBlock`/`GammaBlock` exponent tensor; 1.0
    /// when gamma is not positive (the reciprocal is meaningless then).
    pub inv_gamma: f32,
    /// Contrast, passed through.
    pub contrast: f32,
    /// Brightness offset, passed through.
    pub brightness: f32,
    /// AE exposure gain, floored at 0.05 — Burn's semantics: the gain
    /// reaches every exposure alias. **Kept divergence:** MNN keeps its
    /// split (canonical alias stays 1.0; the legacy `ToneBlock/exposure`
    /// carries the gain) at its call site.
    pub exposure: f32,
    /// Clip lower bound, shared across BlcBlock/ToneBlock/AutoContrastBlock/
    /// DisplayBlock.
    pub clip_zero: f32,
    /// Clip upper bound — Burn's semantics: always 1.0 (the primitive graph
    /// normalizes at the head). **Kept divergence:** MNN keeps its
    /// `input_scale`-dependent rule (the pipeline defers the divide to the
    /// display Conv when the scale is not 1.0) at its call site.
    pub clip_one: f32,
}

/// Resolve the per-frame tone scalar set.
///
/// `inv_gamma`, `contrast` and `brightness` are identical across the engines.
/// `exposure` and the clip pair follow Burn's semantics (see
/// [`ToneScalars`]); MNN keeps its own exposure split and `input_scale` clip
/// rule at its call site, and tract adopts this set when it opts into
/// folding. The divergence is documented, not silently unified.
pub fn tone_scalar_set(
    gamma: f32,
    contrast: f32,
    brightness: f32,
    exposure_gain: f32,
) -> ToneScalars {
    ToneScalars {
        inv_gamma: if gamma > 0.0 { 1.0 / gamma } else { 1.0 },
        contrast,
        brightness,
        exposure: exposure_gain.max(0.05),
        clip_zero: 0.0,
        clip_one: 1.0,
    }
}

/// Per-channel saturation scale: the `SaturationBlock/scale [3]` value.
///
/// Clamped to `[0, 2]` and triplicated per channel — identical in all three
/// engines today (MNN's `tone.saturation`, Burn's `isp_saturation`, tract's
/// opt-in routing).
pub fn saturation_scale(saturation: f32) -> [f32; 3] {
    [saturation.clamp(0.0, 2.0); 3]
}

#[cfg(test)]
mod tests {
    use super::*;

    // ── demo_table ──

    #[test]
    fn demo_table_is_byte_exact_per_pattern() {
        // Pattern 0 (RGGB): R plane [1,0,0,0], G [0,½,½,0], B [0,0,0,1]
        assert_eq!(
            demo_table(0),
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.5, 0.5, 0.0, 0.0, 0.0, 0.0, 1.0]
        );
        // Pattern 1 (GRBG): R [0,1,0,0], G [½,0,0,½], B [0,0,1,0]
        assert_eq!(
            demo_table(1),
            [0.0, 1.0, 0.0, 0.0, 0.5, 0.0, 0.0, 0.5, 0.0, 0.0, 1.0, 0.0]
        );
        // Pattern 2 (GBRG): R [0,0,1,0], G [½,0,0,½], B [0,1,0,0]
        assert_eq!(
            demo_table(2),
            [0.0, 0.0, 1.0, 0.0, 0.5, 0.0, 0.0, 0.5, 0.0, 1.0, 0.0, 0.0]
        );
        // Pattern 3 (BGGR): R [0,0,0,1], G [0,½,½,0], B [1,0,0,0]
        assert_eq!(
            demo_table(3),
            [0.0, 0.0, 0.0, 1.0, 0.0, 0.5, 0.5, 0.0, 1.0, 0.0, 0.0, 0.0]
        );
    }

    #[test]
    fn demo_table_masks_to_two_bits() {
        // `pattern & 3`: out-of-range values wrap like the MNN writer's match.
        assert_eq!(demo_table(4), demo_table(0));
        assert_eq!(demo_table(5), demo_table(1));
    }

    // ── fused_demosaic_ccm ──

    #[test]
    fn fused_demosaic_ccm_golden_ccm_identity_demo_and_wb() {
        // The repo's golden CCM (cam-tract's `golden_params`): diagonal 1.1
        // ×3, off-diagonal -0.05 ×6, unit row sums (1.1 - 0.05 - 0.05 = 1.0)
        // so the mean stays stable while the cross-terms keep the matrix
        // live (an exact identity would hide a dropped or transposed
        // binding).
        let ccm = [1.1f32, -0.05, -0.05, -0.05, 1.1, -0.05, -0.05, -0.05, 1.1];
        let demo = demo_table(0); // RGGB identity demosaic weights
        let wb = [1.0f32; 4]; // identity WB: the fold multiplies by 1.0 exactly

        // Tone stage present: the weights are the raw CCM×demo products and
        // the bias is zero. Hand-computed, fused[i,j] = Σₖ ccm[i,k]·demo[k,j]
        // with the RGGB table's columns j=0 → [1,0,0], j=1 → [0,½,0],
        // j=2 → [0,½,0], j=3 → [0,0,1]:
        //   row 0 (1.1, -0.05, -0.05): j0 = 1.1·1 = 1.1;  j1 = -0.05·½ = -0.025;
        //       j2 = -0.05·½ = -0.025;  j3 = -0.05·1 = -0.05
        //   row 1 (-0.05, 1.1, -0.05): j0 = -0.05·1 = -0.05;  j1 = 1.1·½ = 0.55;
        //       j2 = 1.1·½ = 0.55;  j3 = -0.05·1 = -0.05
        //   row 2 (-0.05, -0.05, 1.1): j0 = -0.05;  j1 = -0.05·½ = -0.025;
        //       j2 = -0.05·½ = -0.025;  j3 = 1.1·1 = 1.1
        // Every product is exact in f32 (·1.0 and ·0.0 are exact; ·½ is an
        // exponent shift, and 1.1·½ == the f32 nearest 0.55 because
        // round-to-nearest commutes with exact power-of-two scaling), so the
        // assertion is byte-exact.
        let (fused, bias) = fused_demosaic_ccm(&ccm, &demo, &wb, 1.3, 0.1, true, true);
        assert_eq!(
            fused,
            [1.1, -0.025, -0.025, -0.05, -0.05, 0.55, 0.55, -0.05, -0.05, -0.025, -0.025, 1.1]
        );
        assert_eq!(bias, [0.0f32; 3]);

        // Identity WB makes the fold a no-op either way — pin that the flag
        // path itself corrupts nothing.
        let (fused_unfolded, _) = fused_demosaic_ccm(&ccm, &demo, &wb, 1.3, 0.1, false, true);
        assert_eq!(fused_unfolded, fused);

        // Tone stage absent: the same products absorb contrast (·1.3) and
        // the brightness becomes the bias. The double-application trap: on a
        // fused chain the ToneBlock reads its own contrast further down, so
        // the weights above must NOT contain it when the stage is present.
        let (fused_folded, bias_folded) =
            fused_demosaic_ccm(&ccm, &demo, &wb, 1.3, 0.1, true, false);
        for (raw, folded) in fused.iter().zip(&fused_folded) {
            // The fold is the raw product times the same contrast literal —
            // identical operands, identical final multiply, bit-identical.
            assert_eq!(*folded, *raw * 1.3f32);
        }
        assert_eq!(bias_folded, [0.1f32; 3]);
        // Pin the trap directly: index 1 (row 0, j 1 = -0.05 · ½) stays
        // -0.025 with the tone stage present and becomes -0.0325
        // (= -0.025 · 1.3) once contrast is folded in without it.
        assert_eq!(fused[1], -0.025);
        assert_eq!(fused_folded[1], -0.025 * 1.3);
    }

    // ── demosaic_wb_fold ──

    #[test]
    fn demosaic_wb_fold_identity_and_gains() {
        let demo = demo_table(0);
        // apply = false: untouched, even with non-identity gains.
        assert_eq!(demosaic_wb_fold(&demo, &[2.0, 1.5, 0.5, 1.0], false), demo);
        // Identity gains: exact no-op.
        assert_eq!(demosaic_wb_fold(&demo, &[1.0; 4], true), demo);
        // Non-identity: demo_wb[k,j] = demo[k,j] · wb[j]. RGGB rows:
        // k=0 (R sites, mass on j=0) → ·2.0; k=1 (G sites, j=1,2) → ·1.5 and
        // ·0.5; k=2 (B sites, j=3) → ·1.0. All products exact:
        //   k=0: [1·2, 0, 0, 0] = [2, 0, 0, 0]
        //   k=1: [0, ½·1.5, ½·0.5, 0] = [0, 0.75, 0.25, 0]
        //   k=2: [0, 0, 0, 1·1] = [0, 0, 0, 1]
        let folded = demosaic_wb_fold(&demo, &[2.0, 1.5, 0.5, 1.0], true);
        assert_eq!(
            folded,
            [2.0, 0.0, 0.0, 0.0, 0.0, 0.75, 0.25, 0.0, 0.0, 0.0, 0.0, 1.0]
        );
        assert_eq!(folded[0], 2.0);
        assert_eq!(folded[5], 0.75);
        assert_eq!(folded[6], 0.25);
        assert_eq!(folded[11], 1.0);
    }

    // ── ccm_wb_fold ──

    #[test]
    fn ccm_wb_fold_weights_columns_by_demosaic_mass() {
        // Each CCM column k is scaled by the WB gain weighted by the
        // demosaic mass of CFA row k: scale = Σⱼ demo[k,j]·wb[j] / Σⱼ demo[k,j].
        // RGGB rows: k=0 (R): mass 1 on j=0 → scale 2.0/1.0 = 2.0;
        // k=1 (G): mass ½ on j=1 and j=2 → (½·1.5 + ½·0.5)/1.0 = 1.0;
        // k=2 (B): mass 1 on j=3 → scale 1.0/1.0 = 1.0.
        let demo = demo_table(0);
        let wb = [2.0f32, 1.5, 0.5, 1.0];
        let ccm = [1.0f32, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
        // Identity CCM × column scales (2.0, 1.0, 1.0):
        let folded = ccm_wb_fold(&ccm, &demo, &wb, true);
        assert_eq!(folded, [2.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]);
        // apply = false: last-resort fold skipped, matrix untouched.
        assert_eq!(ccm_wb_fold(&ccm, &demo, &wb, false), ccm);
    }

    #[test]
    fn ccm_wb_fold_zero_mass_column_is_left_alone() {
        // A demosaic row with no mass (all-zero) divides by zero: the
        // `total > 0.0` guard leaves that CCM column at its original value.
        let demo = [
            1.0f32, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0,
        ];
        let wb = [2.0f32, 1.5, 0.5, 1.0];
        let ccm = [0.3f32, 0.7, 0.11, 0.13, 0.17, 0.19, 0.23, 0.29, 0.31];
        let folded = ccm_wb_fold(&ccm, &demo, &wb, true);
        // Column 0 (R, mass 1, scale 2.0): 0.3→0.6, 0.13→0.26, 0.23→0.46
        // (doubling is exact in f32).
        assert_eq!(folded[0], 0.6);
        assert_eq!(folded[3], 0.26);
        assert_eq!(folded[6], 0.46);
        // Column 1 (empty row): untouched by the guard.
        assert_eq!(folded[1], 0.7);
        assert_eq!(folded[4], 0.17);
        assert_eq!(folded[7], 0.29);
        // Column 2 (B, mass 1, scale 1.0): ·1.0 is exact.
        assert_eq!(folded[2], 0.11);
        assert_eq!(folded[5], 0.19);
        assert_eq!(folded[8], 0.31);
    }

    // ── blc_normalized ──

    #[test]
    fn blc_normalized_scales_by_the_white_level() {
        // 64/1023 ≈ 0.0625610 — a 10-bit sensor's typical black offset.
        // (The function computes value · (1/sensor_max); the direct quotient
        // can differ by an ulp, hence the epsilon.)
        let normalized = blc_normalized(&[64.0; 4], 1023.0);
        for value in normalized {
            assert!((value - 64.0 / 1023.0).abs() < 1e-7, "got {value}");
        }
        // 256/4095 ≈ 0.0625153 — a 12-bit sensor.
        let normalized = blc_normalized(&[256.0; 4], 4095.0);
        for value in normalized {
            assert!((value - 256.0 / 4095.0).abs() < 1e-7, "got {value}");
        }
        // sensor_max = 0 (or negative): the guard zeroes the scale instead
        // of dividing — the whole table collapses to zeros, never NaN/inf.
        assert_eq!(
            blc_normalized(&[64.0, 128.0, 192.0, 256.0], 0.0),
            [0.0f32; 4]
        );
        assert_eq!(
            blc_normalized(&[64.0, 128.0, 192.0, 256.0], -1.0),
            [0.0f32; 4]
        );
    }

    // ── tone_scalar_set ──

    #[test]
    fn tone_scalar_set_inverts_positive_gamma_and_floors_exposure() {
        // gamma 2.2 → inv_gamma = 1/2.2 ≈ 0.4545455 (the exponent the
        // ToneBlock/GammaBlock tensors carry). Same operands, same division:
        // bit-identical.
        let s = tone_scalar_set(2.2, 1.3, 0.05, 2.0);
        assert_eq!(s.inv_gamma, 1.0 / 2.2);
        assert!(
            (s.inv_gamma - 0.4545455).abs() < 1e-7,
            "got {}",
            s.inv_gamma
        );
        // Contrast and brightness pass through.
        assert_eq!(s.contrast, 1.3);
        assert_eq!(s.brightness, 0.05);
        // Exposure above the floor: unchanged.
        assert_eq!(s.exposure, 2.0);
        // gamma ≤ 0: the reciprocal is meaningless — fall back to 1.0.
        assert_eq!(tone_scalar_set(0.0, 1.0, 0.0, 1.0).inv_gamma, 1.0);
        assert_eq!(tone_scalar_set(-2.2, 1.0, 0.0, 1.0).inv_gamma, 1.0);
        // gamma 1.0: linear.
        assert_eq!(tone_scalar_set(1.0, 1.0, 0.0, 1.0).inv_gamma, 1.0);
        // Exposure floor: a gain below 0.05 is clamped up (AE never goes
        // below 5% — mirrors both engines' `.max(0.05)`).
        assert_eq!(tone_scalar_set(1.0, 1.0, 0.0, 0.01).exposure, 0.05);
        assert_eq!(tone_scalar_set(1.0, 1.0, 0.0, 0.05).exposure, 0.05);
    }

    #[test]
    fn tone_scalar_set_clip_pair_is_burn_semantics() {
        // Burn pins the clip pair at (0.0, 1.0): the primitive graph
        // normalizes at the head. MNN keeps its input_scale-dependent upper
        // bound at its call site (kept divergence — the API does NOT adopt
        // it); tract adopts this pair when it opts into folding.
        let s = tone_scalar_set(1.0, 1.0, 0.0, 1.0);
        assert_eq!(s.clip_zero, 0.0);
        assert_eq!(s.clip_one, 1.0);
    }

    // ── saturation_scale ──

    #[test]
    fn saturation_scale_clamps_to_the_unit_interval_family() {
        // In range: passed through, triplicated per channel.
        assert_eq!(saturation_scale(1.3), [1.3f32; 3]);
        // Clamped: the SaturationBlock scale lives in [0, 2].
        assert_eq!(saturation_scale(2.5), [2.0f32; 3]);
        assert_eq!(saturation_scale(-0.5), [0.0f32; 3]);
        assert_eq!(saturation_scale(0.0), [0.0f32; 3]);
        assert_eq!(saturation_scale(2.0), [2.0f32; 3]);
    }
}
