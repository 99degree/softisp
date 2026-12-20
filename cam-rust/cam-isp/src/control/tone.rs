//! Tone parameter estimation from frame statistics.
//!
//! Computes tone curve parameters (gamma, contrast, brightness, shadow lift,
//! highlight roll, saturation) from per-frame luminance statistics.
//!
//! Extracted from `controller.rs`.

use crate::controller::IspController;

use super::exposure::{AE_MIN_LUM, AE_TARGET_LUM};

/// Largest per-frame ratio change of `exposure_gain` (either direction).
///
/// A scene change raises the smoothing alpha to 1, so without a limit the AE
/// gain snaps between its 0.5x and 8x clamps on adjacent frames when the
/// stats alternate bright/dark. 1.25 caps one frame at +25% / −20% (≈0.3 EV);
/// a full 0.5x↔8x move then takes ~13 frames (≈0.4 s at 30 fps). Tunable on
/// device.
const EXPOSURE_SLEW_RATIO: f32 = 1.25;

/// Range the user brightness bias may shift the AE target over, around the
/// 0.5 default. Tunable on device.
const AE_TARGET_BIAS_RANGE: f32 = 0.2;

/// Clamp `value` to at most a `max_ratio` move away from `prev`.
fn slew_limit(value: f32, prev: f32, max_ratio: f32) -> f32 {
    value.clamp(prev / max_ratio, prev * max_ratio)
}

impl IspController {
    // ── Smoothing ──

    pub(crate) fn tone_alpha(&self) -> f32 {
        if self.frame_count < 10 {
            0.5
        } else {
            self.smoothing_alpha
        }
    }

    // ── Tone update ──

    /// Update tone parameters from per-frame tone statistics.
    ///
    /// `tone_stats` = [mean_luminance, min_luminance, max_luminance]
    pub fn update_tone_stats(&mut self, tone_stats: &[f32; 3]) {
        // Entry gain (already sanitized to the tone range) bounds this frame's move.
        let prev_exposure_gain = self.exposure_gain.clamp(0.5, 8.0);

        // A scene change raises the alpha so tone coefficients follow the cut
        // on the same frame instead of easing in at the steady-state rate.
        let alpha = self.response_alpha(self.tone_alpha());

        // Update running averages
        self.avg_lum_mean += (tone_stats[0] - self.avg_lum_mean) * alpha;
        self.avg_lum_min += (tone_stats[1] - self.avg_lum_min) * alpha;
        self.avg_lum_max += (tone_stats[2] - self.avg_lum_max) * alpha;

        // ── AE: one target, one update ──
        //
        // The stats tap measures before the gain stages, so the controlled
        // quantity is the gain-aware luminance: the measured mean times the
        // gain the pipeline will apply. The error is evaluated on that
        // quantity (equivalently, the gain EMAs toward target / measured), so
        // a gain change moves the error instead of leaving the loop blind to
        // its own output. The brightness bias shifts the target; 0.5 is plain
        // mid-gray.
        //
        // The denominator is clamped, never skipped: a `> AE_MIN_LUM` guard
        // froze AE exactly at the clamp boundary, where a full scene cut lands
        // in f32, and a black frame must still drive the gain up.
        let target_lum =
            (AE_TARGET_LUM + (self.brightness_bias - 0.5) * AE_TARGET_BIAS_RANGE).clamp(0.02, 0.6);
        let controlled = (self.avg_lum_mean * self.exposure_gain).max(AE_MIN_LUM);
        let error = target_lum / controlled;
        self.exposure_gain = (self.exposure_gain * (1.0 + (error - 1.0) * alpha)).clamp(0.5, 8.0);

        // Adjust contrast based on dynamic range
        let dynamic_range = self.avg_lum_max - self.avg_lum_min;
        if dynamic_range > 0.01 {
            let target_contrast = 1.0 + (1.0 - dynamic_range) * 0.5;
            let contrast = target_contrast.clamp(0.5, 2.0);
            self.tone_contrast += (contrast - self.tone_contrast) * alpha;
        }

        // ── Dim-scene aggressiveness factor ──
        let dim_factor = (((self.avg_lum_mean - 0.05) / 0.15).clamp(0.0, 1.0)).powi(2);

        // ── Brightness ──
        let max_brightness = dim_factor * 0.03;
        let eff_mean = (self.avg_lum_mean * self.exposure_gain).min(1.0);
        let raw_brightness = ((target_lum - eff_mean) * 0.4).clamp(-max_brightness, max_brightness);
        self.tone_brightness += (raw_brightness - self.tone_brightness) * alpha;

        // ── Contrast ──
        let dynamic_range = (self.avg_lum_max - self.avg_lum_min).max(0.01);
        let max_contrast = 1.0 + dim_factor * 0.5;
        let raw_contrast = (0.85 / dynamic_range).clamp(0.7, max_contrast);
        self.tone_contrast += (raw_contrast - self.tone_contrast) * alpha;

        // ── Gamma (centered on normalized mid-tone) ──
        let normalized_mean = if dynamic_range > 0.01 {
            (self.avg_lum_mean - self.avg_lum_min) / dynamic_range
        } else {
            0.5
        };
        let gamma_center = 2.2 + 0.6 * (normalized_mean - 0.5);
        let gamma_floor = if self.avg_lum_mean < 0.2 {
            2.0
        } else {
            gamma_center
        };
        self.tone_gamma += (gamma_floor.clamp(2.0, 2.6) - self.tone_gamma) * alpha * 0.5;

        // ── S-curve: shadow lift + highlight roll ──
        let raw_shadow_lift = (0.04 + 0.08 * (-self.avg_lum_mean * 5.0).exp()).clamp(0.02, 0.12);
        let target_shadow_lift = raw_shadow_lift * dim_factor;
        let target_highlight_roll =
            (0.05 + 0.15 * (1.0 - (-self.avg_lum_mean * 3.0).exp())).clamp(0.04, 0.20);
        self.tone_shadow_lift += (target_shadow_lift - self.tone_shadow_lift) * alpha;
        self.tone_highlight_roll += (target_highlight_roll - self.tone_highlight_roll) * alpha;

        // ── LSC strength from lens focus (VCM) or exposure gain ──
        // Lens shading depends on the focus position: the closer the lens
        // moves (higher VCM), the stronger the off-axis falloff. When the
        // camera supplies a VCM position, drive LSC from it; otherwise keep
        // the exposure-gain estimate.
        let raw_lsc = match self.vcm_position {
            // 0.20 at infinity → 0.50 at macro (placeholder linear model
            // until per-lens shading calibration exists).
            Some(vcm) => 0.20 + 0.30 * vcm.clamp(0.0, 1.0),
            None => ((self.exposure_gain - 1.0).clamp(0.0, 1.0)) * 0.5,
        };
        self.lsc_strength += (raw_lsc - self.lsc_strength) * 0.05;

        // ── Saturation ──
        let raw_sat = (1.0 + 0.3 * (1.0 - (-self.avg_lum_mean * 4.0).exp())).clamp(1.0, 1.3);
        self.tone_saturation += (raw_sat - self.tone_saturation) * 0.03;

        // Clamp everything
        self.sanitize_tone("tone");

        // Slew-limit last: no alpha (scene change = 1 included) may swing the
        // gain by more than EXPOSURE_SLEW_RATIO between adjacent frames. Both
        // operands are in [0.5, 8.0], so the result stays in range too.
        self.exposure_gain =
            slew_limit(self.exposure_gain, prev_exposure_gain, EXPOSURE_SLEW_RATIO);

        // Scene luminance for display
        self.scene_luminance = self.avg_lum_mean;
    }

    /// Get tone parameters for the ISP pipeline.
    pub fn get_tone_params(&self) -> cam_types::ToneParams {
        cam_types::ToneParams {
            contrast: self.tone_contrast,
            brightness: self.tone_brightness,
            gamma: self.tone_gamma,
            shadow_lift: self.tone_shadow_lift,
            highlight_roll: self.tone_highlight_roll,
            sharpness: 1.0,
            saturation: self.tone_saturation,
        }
    }

    /// Goalkeeper: validate & clamp all tone / AWB parameters.
    /// Ported from ToneEngine.sanitizeTone().
    pub fn sanitize_tone(&mut self, tag: &str) {
        let clamped = false;

        // AWB gains
        self.awb_gains[0] = self.awb_gains[0].clamp(0.5, 3.0);
        self.awb_gains[1] = 1.0;
        self.awb_gains[2] = self.awb_gains[2].clamp(0.5, 3.0);

        // Tone params
        self.tone_gamma = self.tone_gamma.clamp(0.5, 4.0);
        self.tone_contrast = self.tone_contrast.clamp(0.5, 2.0);
        self.tone_brightness = self.tone_brightness.clamp(-0.3, 0.3);
        self.tone_shadow_lift = self.tone_shadow_lift.clamp(0.0, 0.25);
        self.tone_highlight_roll = self.tone_highlight_roll.clamp(0.0, 0.30);
        self.exposure_gain = self.exposure_gain.clamp(0.5, 8.0);
        self.tone_saturation = self.tone_saturation.clamp(0.7, 1.6);
        self.lsc_strength = self.lsc_strength.clamp(0.0, 1.0);

        if clamped {
            log::warn!(
                "ToneGuard {}: γ={:.2} c={:.2} b={:.3} sl={:.3} hr={:.3} exp={:.2} sat={:.2} lsc={:.2} awb=[{:.2},{:.2}]",
                tag,
                self.tone_gamma, self.tone_contrast, self.tone_brightness,
                self.tone_shadow_lift, self.tone_highlight_roll,
                self.exposure_gain, self.tone_saturation, self.lsc_strength,
                self.awb_gains[0], self.awb_gains[2],
            );
        }
    }

    pub fn set_manual_gamma(&mut self, gamma: f32) {
        self.tone_gamma = gamma.clamp(0.5, 4.0);
    }

    pub fn set_manual_contrast(&mut self, contrast: f32) {
        self.tone_contrast = contrast.clamp(0.5, 2.0);
    }
}

#[cfg(test)]
mod tests {
    use super::EXPOSURE_SLEW_RATIO;
    use crate::controller::IspController;

    fn assert_within_slew(prev: f32, gain: f32) {
        assert!(
            gain <= prev * EXPOSURE_SLEW_RATIO + 1e-6,
            "gain rose {prev} -> {gain}, above the slew limit"
        );
        assert!(
            gain >= prev / EXPOSURE_SLEW_RATIO - 1e-6,
            "gain fell {prev} -> {gain}, below the slew limit"
        );
    }

    #[test]
    fn scene_cut_cannot_swing_exposure_gain_in_one_frame() {
        let mut ctrl = IspController::new();
        // Settle at the floor on a bright, flat scene.
        for _ in 0..30 {
            ctrl.update_tone_stats(&[0.5, 0.3, 0.8]);
        }
        let before = ctrl.exposure_gain;
        assert!(
            before < 0.7,
            "bright scene should sit near the floor: {before}"
        );

        // A cut: alpha jumps to 1 and the frame is suddenly dark. Unbounded,
        // the single AE update would take the gain straight to the 8x clamp in
        // one call.
        ctrl.scene_change = 1.0;
        ctrl.update_tone_stats(&[0.001, 0.0, 0.01]);
        let after = ctrl.exposure_gain;
        assert_within_slew(before, after);
        assert!(
            (after - before * EXPOSURE_SLEW_RATIO).abs() < 1e-6,
            "the step should be held exactly at the slew limit: {before} -> {after}"
        );

        // A fully black frame is still a measurement: the clamped AE error
        // must keep raising the gain. (An `avg_lum_mean > AE_MIN_LUM` guard
        // used to freeze the loop exactly here, at the boundary a full cut
        // lands on in f32.)
        let before_black = ctrl.exposure_gain;
        ctrl.update_tone_stats(&[0.0, 0.0, 0.0]);
        let after_black = ctrl.exposure_gain;
        assert_within_slew(before_black, after_black);
        assert!(
            after_black > before_black,
            "a black frame must raise the gain: {before_black} -> {after_black}"
        );
    }

    #[test]
    fn alternating_stats_stay_within_the_slew_limit() {
        let mut ctrl = IspController::new();
        ctrl.exposure_gain = 2.0;
        let mut prev = ctrl.exposure_gain;
        for i in 0..20 {
            // The bright/dark alternation a bad stats tap feeds, with the
            // scene-change alpha pinned high on every frame.
            ctrl.scene_change = 1.0;
            if i % 2 == 0 {
                ctrl.update_tone_stats(&[0.001, 0.0, 0.01]);
            } else {
                ctrl.update_tone_stats(&[0.9, 0.5, 1.0]);
            }
            let gain = ctrl.exposure_gain;
            assert_within_slew(prev, gain);
            prev = gain;
        }
    }

    #[test]
    fn slew_limit_still_converges_without_a_cut() {
        let mut ctrl = IspController::new();
        for _ in 0..50 {
            ctrl.update_tone_stats(&[0.1, 0.05, 0.3]);
        }
        let settled = ctrl.exposure_gain;
        assert!(settled > 1.2, "dim frames should raise the gain: {settled}");

        // The limit only caps the step size; the loop still settles.
        for _ in 0..10 {
            ctrl.update_tone_stats(&[0.1, 0.05, 0.3]);
        }
        assert!(
            (ctrl.exposure_gain - settled).abs() < 0.01,
            "gain should settle under the slew limit: {settled} -> {}",
            ctrl.exposure_gain
        );
    }

    #[test]
    fn one_ae_target_converges_to_mid_gray_gain() {
        let mut ctrl = IspController::new();
        for _ in 0..60 {
            ctrl.update_tone_stats(&[0.1, 0.05, 0.3]);
        }
        // 0.18 / 0.1 = 1.8. The old second pull capped a mean of 0.1 at
        // max_gain ≈ 1.11, so this is the observable difference.
        assert!(
            (ctrl.exposure_gain - 1.8).abs() < 0.05,
            "gain should converge to target / mean: {}",
            ctrl.exposure_gain
        );
    }

    #[test]
    fn a_gain_change_moves_the_ae_error() {
        // The same frame seen below and above target: the controlled
        // luminance includes the current gain, so the low-gain controller
        // raises and the high-gain one lowers.
        let mut low = IspController::new();
        low.exposure_gain = 0.5;
        low.update_tone_stats(&[0.1, 0.05, 0.3]);
        assert!(
            low.exposure_gain > 0.5,
            "below target must raise: {}",
            low.exposure_gain
        );

        let mut high = IspController::new();
        high.exposure_gain = 4.0;
        high.update_tone_stats(&[0.1, 0.05, 0.3]);
        assert!(
            high.exposure_gain < 4.0,
            "above target must lower: {}",
            high.exposure_gain
        );
    }

    #[test]
    fn tone_update_does_not_touch_the_histogram_gain() {
        let mut ctrl = IspController::new();
        ctrl.hist_constrained_gain = 2.0;
        ctrl.update_tone_stats(&[0.1, 0.05, 0.3]);
        assert_eq!(
            ctrl.hist_constrained_gain, 2.0,
            "hist_constrained_gain is owned by update_histogram alone"
        );
    }
}
