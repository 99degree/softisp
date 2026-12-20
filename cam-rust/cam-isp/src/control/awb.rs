//! AWB/CCT parameter estimation from frame statistics.
//!
//! Auto-white-balance and color-correction-temperature estimation from
//! per-frame channel means. Computes AWB gains, CCM matrix, and CCT.
//!
//! Extracted from `controller.rs` to separate AWB/CCT logic from the
//! rest of the ISP controller.

use crate::ccm_engine::{self, select_ccm};
use crate::controller::IspController;
use crate::scene::SceneCategory;

/// Largest alpha a single scene-change measurement may set on the AWB/CCM
/// loop. The change is derived from one stats pair, so an uncapped floor lets
/// one noisy pair turn smoothing off entirely.
const SCENE_CHANGE_ALPHA_CAP: f32 = 0.5;

impl IspController {
    // ── Smoothing ──

    /// Smoothing alpha for AWB (fast convergence in first 10 frames).
    pub(crate) fn awb_alpha(&self) -> f32 {
        if self.frame_count < 10 {
            0.4
        } else {
            self.smoothing_alpha
        }
    }

    /// Smoothing alpha raised by a scene change.
    ///
    /// `scene_change` is the 0..1 channel-mean trend, so it acts as a floor on
    /// the alpha: a cut snaps the coefficients to the new scene instead of
    /// easing into it at the steady-state rate.
    pub(crate) fn response_alpha(&self, base: f32) -> f32 {
        base.max(self.scene_change).clamp(0.0, 1.0)
    }

    /// [`response_alpha`] for the AWB/CCM loop, with a capped scene-change
    /// floor.
    ///
    /// `scene_change` comes from a single pair of stats frames; without a cap
    /// one noisy pair pins the alpha at 1 and disables smoothing for the frame
    /// that feeds the CCM. A real cut still converges fast at the cap.
    pub(crate) fn color_response_alpha(&self, base: f32) -> f32 {
        base.max(self.scene_change.min(SCENE_CHANGE_ALPHA_CAP))
            .clamp(0.0, 1.0)
    }

    // ── Prior CCT estimation ──

    /// Compute prior R/G ratio for a given CCT (quadratic).
    pub fn prior_r(&self, cct: i32) -> f32 {
        let a = self.awb_prior_r[0];
        let b = self.awb_prior_r[1];
        let c = self.awb_prior_r[2];
        (a * cct as f32 * cct as f32 + b * cct as f32 + c).clamp(0.5, 2.0)
    }

    /// Compute prior B/G ratio for a given CCT.
    pub fn prior_b(&self, cct: i32) -> f32 {
        let a = self.awb_prior_b[0];
        let b = self.awb_prior_b[1];
        let c = self.awb_prior_b[2];
        (a * cct as f32 * cct as f32 + b * cct as f32 + c).clamp(0.5, 2.0)
    }

    /// Estimate CCT from R/G and B/G ratios.
    pub fn estimate_cct(rg: f32, bg: f32) -> i32 {
        let cct = 4400.0 - 1300.0 * bg + 2100.0 * rg;
        (cct as i32).clamp(2000, 10000)
    }

    // ── AWB update ──

    /// Update AWB + CCM from channel means (R, G, B averages).
    ///
    /// Called each frame with the average R, G, B values from the ISP output.
    pub fn update_channel_stats(&mut self, channel_means: &[f32; 3]) {
        let min_rgb = 0.001;
        let r = channel_means[0].max(min_rgb);
        let g = channel_means[1].max(min_rgb);
        let b = channel_means[2].max(min_rgb);

        // Handle clamp feedback: if CCM was broken at previous CCT, reset.
        // Only the shape/negative-output bits feed the reset: SPREAD_LIMITED
        // is advisory (the quadratic fit exceeds the spread limit at every
        // CCT), so reacting to it would pin CCT. Neural CCMs are masked at the
        // source (`ccm_engine::neural_reaction_flags`), so DIAGONAL_EXTREME
        // here only comes from the rule-based CCM or a hardware override.
        let mut cct_reset = false;
        let clamp_flags = self.clamp_flags();
        if clamp_flags & (ccm_engine::CCM_R_OUT_NEGATIVE | ccm_engine::CCM_DIAGONAL_EXTREME) != 0 {
            log::warn!(
                "CCM clamp flags=0x{:x} at CCT={} -> resetting CCT to 5500",
                clamp_flags,
                self.clamp_cct_ref()
            );
            self.estimated_cct = Some(5500);
            self.clamp_flags = 0;
            cct_reset = true;
        }

        // Scene change tracking
        if let Some(prev) = self.prev_channel_means {
            let max_prev = prev[0].max(prev[1]).max(prev[2]).max(1e-6);
            let md = (channel_means[0] - prev[0])
                .abs()
                .max((channel_means[1] - prev[1]).abs())
                .max((channel_means[2] - prev[2]).abs());
            self.scene_change = (md / max_prev).clamp(0.0, 1.0);
        }
        self.prev_channel_means = Some(*channel_means);

        self.frame_count += 1;

        // Running averages
        let alpha = self.color_response_alpha(1.0 / self.frame_count.min(30) as f32);
        self.avg_r += (r - self.avg_r) * alpha;
        self.avg_g += (g - self.avg_g) * alpha;
        self.avg_b += (b - self.avg_b) * alpha;

        // Raw gains to hit target neutral
        let r_gain = (g * self.target_r / r).clamp(0.5, 3.0);
        let b_gain = (g * self.target_b / b).clamp(0.5, 3.0);

        // Exponential smoothing
        let alpha_awb = self.color_response_alpha(self.awb_alpha());
        self.awb_gains[0] += (r_gain - self.awb_gains[0]) * alpha_awb;
        self.awb_gains[2] += (b_gain - self.awb_gains[2]) * alpha_awb;

        // Store raw ratios for diagnostics
        self.last_rg = r_gain;
        self.last_bg = b_gain;

        // CCT-aware R/B gain ratio clamp
        let cct_for_clamp = self.estimated_cct.unwrap_or(5000);
        let cct_norm = (cct_for_clamp as f32 - 3000.0).max(0.0);
        let max_rb_ratio = (1.20 + cct_norm * 0.00008).clamp(1.15, 1.60);
        let min_rb_ratio = (0.70 - cct_norm * 0.00003).clamp(0.50, 0.75);
        let rb_ratio = self.awb_gains[0] / self.awb_gains[2].max(0.001);
        if rb_ratio > max_rb_ratio {
            self.awb_gains[0] = self.awb_gains[2] * max_rb_ratio;
        }
        if rb_ratio < min_rb_ratio {
            self.awb_gains[2] = self.awb_gains[0] / min_rb_ratio;
        }

        // Update CCT estimate. A reset above must survive this call: the
        // estimate it replaces is the one that produced the broken CCM, so
        // re-deriving it here from the same averages would undo the reset.
        let scene_luminance = 0.299 * r + 0.587 * g + 0.114 * b;
        if !cct_reset && scene_luminance >= self.cct_lum_threshold {
            let avg_rg = self.avg_r / self.avg_g;
            let avg_bg = self.avg_b / self.avg_g;
            self.estimated_cct = Some(Self::estimate_cct(avg_rg, avg_bg));
        } else if self.estimated_cct.is_none() {
            self.estimated_cct = Some(3000);
        }

        // CCT-based AWB prior (first 20 frames)
        if self.frame_count < 20 {
            let cct = self.estimated_cct.unwrap_or(5500);
            let p_r = self.prior_r(cct);
            let p_b = self.prior_b(cct);
            let prior_weight = (1.0 - self.frame_count as f32 / 20.0).clamp(0.0, 0.4);
            if prior_weight > 0.0 {
                self.awb_gains[0] += (p_r - self.awb_gains[0]) * prior_weight;
                self.awb_gains[2] += (p_b - self.awb_gains[2]) * prior_weight;
            }
        }

        // Update CCM
        if let Some(cct) = self.estimated_cct {
            let x = select_ccm(cct);
            let raw: [f32; 9] =
                std::array::from_fn(|i| self.ccm_scale_a[i] * x[i] + self.ccm_offset_c[i]);

            if self.ccm_initialized {
                for i in 0..9 {
                    self.smoothed_ccm[i] += (raw[i] - self.smoothed_ccm[i]) * self.ccm_smoothing;
                }
            } else {
                self.smoothed_ccm = raw;
                self.ccm_initialized = true;
            }

            self.ccm_matrix = self.smoothed_ccm;

            // Sanitize the output copy only: writing the repaired matrix back
            // into `smoothed_ccm` makes the next frame's EMA chase the repair,
            // and the clamp flags reset the CCT that produced it.
            ccm_engine::sanitize_ccm(
                &mut self.ccm_matrix,
                cct,
                "stats",
                Some(&mut self.clamp_flags),
                Some(&mut self.clamp_cct_ref),
            );
        }

        // Scene classification
        let cct_for_scene = self.estimated_cct.unwrap_or(5500) as u32;
        self.last_cct_for_scene = cct_for_scene;
        let new_scene = SceneCategory::classify(self.scene_luminance, cct_for_scene);

        if new_scene != self.scene_category {
            log::debug!(
                "Scene transition: {:?} → {:?} (lum={:.3}, cct={}K)",
                self.scene_category,
                new_scene,
                self.scene_luminance,
                cct_for_scene
            );
        }
        self.scene_category = new_scene;

        // Scene-adaptive parameter adjustments
        match self.scene_category {
            SceneCategory::Dark => {
                self.tone_shadow_lift = self.tone_shadow_lift.max(0.15);
                self.tone_gamma = self.tone_gamma.clamp(2.0, 2.6);
                for i in [0, 4, 8] {
                    self.ccm_scale_a[i] = self.ccm_scale_a[i].clamp(1.05, 1.25);
                }
            }
            SceneCategory::SunriseSunset => {
                self.awb_gains[0] += (1.0 - self.awb_gains[0]) * 0.1;
                self.awb_gains[2] += (1.0 - self.awb_gains[2]) * 0.1;
                self.ccm_scale_a[0] = self.ccm_scale_a[0].clamp(1.0, 1.15);
                self.tone_saturation = self.tone_saturation.clamp(1.1, 1.4);
            }
            SceneCategory::Indoor => {
                self.tone_saturation = self.tone_saturation.clamp(0.9, 1.2);
                self.tone_shadow_lift = self.tone_shadow_lift.clamp(0.05, 0.20);
                self.tone_contrast = self.tone_contrast.clamp(0.9, 1.2);
            }
            SceneCategory::Outdoor => {
                self.tone_contrast = self.tone_contrast.clamp(1.05, 1.3);
                self.tone_shadow_lift = self.tone_shadow_lift.min(0.12);
                self.tone_gamma = self.tone_gamma.clamp(2.0, 2.4);
            }
            SceneCategory::Bright => {
                self.exposure_gain = self.exposure_gain.min(1.2);
                self.tone_contrast = self.tone_contrast.clamp(1.1, 1.4);
                self.tone_shadow_lift = self.tone_shadow_lift.min(0.08);
                self.tone_gamma = self.tone_gamma.clamp(2.0, 2.3);
                self.tone_saturation = self.tone_saturation.min(1.1);
            }
            SceneCategory::Unknown => {}
        }
    }

    // ── Getters ──

    /// Get smoothed AWB gains as `[R, G, B]`.
    pub fn get_awb_gains(&self) -> [f32; 3] {
        self.awb_gains
    }

    /// Get the current (sanitized) CCM matrix (3×3 row-major).
    pub fn get_ccm(&self) -> [f32; 9] {
        self.ccm_matrix
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ccm_engine::{CCM_DIAGONAL_EXTREME, CCM_R_OUT_NEGATIVE};

    /// Dark means keep `cct_lum_threshold` from re-estimating CCT, so the
    /// reaction's reset (or its absence) is observable afterwards.
    const DARK: [f32; 3] = [0.001, 0.001, 0.001];

    #[test]
    fn scene_change_alpha_floor_is_capped_for_color() {
        let mut ctrl = IspController::new();
        ctrl.scene_change = 1.0;
        // A single stats pair can raise the color alpha only to the cap ...
        assert_eq!(ctrl.color_response_alpha(0.15), SCENE_CHANGE_ALPHA_CAP);
        // ... while the uncapped response (still used by tone) saturates.
        assert_eq!(ctrl.response_alpha(0.15), 1.0);
        // A base above the cap is never lowered.
        assert_eq!(ctrl.color_response_alpha(0.9), 0.9);
        // Below the cap the scene floor still applies.
        ctrl.scene_change = 0.2;
        assert_eq!(ctrl.color_response_alpha(0.15), 0.2);
    }

    #[test]
    fn ccm_ema_state_keeps_the_raw_matrix_after_sanitizing() {
        let mut ctrl = IspController::new();
        ctrl.estimated_cct = Some(5500);
        // A raw matrix whose diagonal is far past the 3.0 cap.
        ctrl.ccm_scale_a = [4.0, 1.0, 1.0, 1.0, 4.0, 1.0, 1.0, 1.0, 4.0];

        ctrl.update_channel_stats(&DARK);

        // The output copy is repaired ...
        assert!(ctrl.ccm_matrix[0] <= 3.0, "output={:?}", ctrl.ccm_matrix);
        // ... but the EMA state is not, so the repair cannot feed the next
        // frame's model input.
        assert!(ctrl.smoothed_ccm[0] > 3.0, "state={:?}", ctrl.smoothed_ccm);
    }

    #[test]
    fn rule_based_ccm_diagonal_clamp_feeds_the_reaction() {
        let mut ctrl = IspController::new();
        ctrl.estimated_cct = Some(5500);
        // Build a raw R row that already sums to one but whose diagonal is
        // past the 3.0 cap. Scaling the diagonal alone would be renormalized
        // away by step 1 (row sum back to one, diagonal ~1.1), so cancel the
        // excess in one off-diagonal instead.
        let x = ccm_engine::select_ccm(5500);
        ctrl.ccm_scale_a[0] = 3.0;
        ctrl.ccm_offset_c[1] = 1.0 - 3.0 * x[0] - x[1] - x[2];

        ctrl.update_channel_stats(&DARK);

        assert_ne!(
            ctrl.clamp_flags() & ccm_engine::CCM_DIAGONAL_EXTREME,
            0,
            "the rule-based CCM's diagonal clamp must reach the reaction"
        );

        // The next stats update consumes the flag and resets the CCT.
        ctrl.estimated_cct = Some(3000);
        ctrl.update_channel_stats(&DARK);
        assert_eq!(
            ctrl.estimated_cct,
            Some(5500),
            "the rule-based clamp must reset the CCT"
        );
    }

    #[test]
    fn awb_clamp_reaction_fires_for_reaction_flags() {
        for flag in [CCM_R_OUT_NEGATIVE, CCM_DIAGONAL_EXTREME] {
            let mut ctrl = IspController::new();
            ctrl.estimated_cct = Some(3000);
            ctrl.clamp_flags = flag;
            ctrl.clamp_cct_ref = 3000;

            ctrl.update_channel_stats(&DARK);

            assert_eq!(
                ctrl.estimated_cct,
                Some(5500),
                "flag 0x{flag:x} should reset the CCT"
            );
            assert_eq!(
                ctrl.clamp_flags() & (CCM_R_OUT_NEGATIVE | CCM_DIAGONAL_EXTREME),
                0,
                "flag 0x{flag:x} should be consumed"
            );
        }
    }

    #[test]
    fn awb_clamp_reaction_ignores_clear_flags() {
        let mut ctrl = IspController::new();
        ctrl.estimated_cct = Some(3000);

        ctrl.update_channel_stats(&DARK);

        assert_eq!(ctrl.estimated_cct, Some(3000));
    }

    #[test]
    fn awb_clamp_reset_survives_reestimation() {
        let mut ctrl = IspController::new();
        ctrl.estimated_cct = Some(3000);
        ctrl.clamp_flags = CCM_R_OUT_NEGATIVE;
        ctrl.clamp_cct_ref = 3000;

        // Bright neutral means would re-estimate ~5200 K if the reset were
        // not sticky; the reset must win for this call.
        ctrl.update_channel_stats(&[0.5, 0.5, 0.5]);

        assert_eq!(ctrl.estimated_cct, Some(5500));
    }
}

/// Last gatekeeper for model/ONNX white-balance gains: clamp to the
/// register range [0.1, 5.0], cap B by CCT, and force the reference
/// channel G to 1.0 — the invariants the rule-based path maintains
/// (`IspParams.wb.g = 1.0`). Shared by the ONNX override path and the
/// neural engines so every model-predicted WB is guarded identically.
pub fn guard_awb_gains(gains: &[f32; 3], cct: i32) -> [f32; 3] {
    let raw_r = gains[0].clamp(0.1, 5.0);
    let mut raw_b = gains[2].clamp(0.1, 5.0);
    let diff_to_center = cct as f32 - 5250.0;
    let warm_slope = if diff_to_center < 0.0 { 0.0006 } else { 0.0003 };
    let max_b = (1.4 + diff_to_center.abs() * warm_slope).clamp(1.4, 2.8);
    if raw_b > max_b {
        log::debug!(
            "AWB: B capped from {:.2} to {:.2} (CCT={})",
            raw_b,
            max_b,
            cct
        );
        raw_b = max_b;
    }
    [raw_r, 1.0, raw_b]
}
