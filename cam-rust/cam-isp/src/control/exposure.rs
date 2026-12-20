//! Exposure and histogram-based parameter estimation.
//!
//! Computes exposure time, ISO, brightness, and lens shading correction
//! from per-frame histogram and luminance statistics.
//!
//! Extracted from `controller.rs`.

use crate::controller::IspController;

/// EMA factor for every histogram-driven gain move.
const HIST_GAIN_EMA: f32 = 0.2;

/// Per-frame relaxation of `hist_constrained_gain` toward 1.0 while the
/// histogram is neutral (no highlight excess, no shadow excess).
///
/// Without it the gain ratchets to the shadow-boost ceiling and holds there
/// long after the scene brightened (device logs showed `hist 3.60-3.99` with
/// `hl 0.000` on bright frames). 0.05 is a ~20-frame time constant (≈0.7 s at
/// 30 fps): slow enough not to pump on alternating stats, fast enough that a
/// past boost is gone within a couple of seconds. Tunable on device.
const HIST_GAIN_DECAY: f32 = 0.05;

impl IspController {
    // ── Histogram update ──

    /// Update histogram-based exposure control.
    ///
    /// `hist` — 256-bin luminance histogram (normalized, sum = 1.0).
    pub fn update_histogram(&mut self, hist: &[f32]) {
        let n_bins = hist.len();
        if n_bins < 4 {
            return;
        }

        let hl_ratio = (hist[n_bins - 1] + hist[n_bins - 2]).clamp(0.0, 1.0);
        let sh_ratio = (hist[0] + hist[1]).clamp(0.0, 1.0);

        let ha = 0.3;
        self.highlight_ratio += (hl_ratio - self.highlight_ratio) * ha;
        self.shadow_ratio += (sh_ratio - self.shadow_ratio) * ha;

        let hl_excess = (self.highlight_ratio - 0.05).max(0.0);
        let sh_excess = (self.shadow_ratio - 0.30).max(0.0);

        if hl_excess > 0.02 {
            let hl_gain_reduction = 1.0 / (1.0 + hl_excess * 30.0);
            let target = (self.hist_constrained_gain * hl_gain_reduction).clamp(0.3, 1.5);
            self.hist_constrained_gain += (target - self.hist_constrained_gain) * HIST_GAIN_EMA;
        } else if sh_excess > 0.0 {
            let sh_gain_boost = 1.0 + sh_excess * 0.5;
            let target = (self.hist_constrained_gain * sh_gain_boost).clamp(0.5, 4.0);
            self.hist_constrained_gain += (target - self.hist_constrained_gain) * HIST_GAIN_EMA;
        } else {
            self.hist_constrained_gain += (1.0 - self.hist_constrained_gain) * HIST_GAIN_DECAY;
        }
    }

    // ── Getters ──

    /// Get effective exposure gain (histogram-constrained × AE gain).
    pub fn get_effective_exposure_gain(&self) -> f32 {
        self.exposure_gain * self.hist_constrained_gain
    }

    /// Get LSC (lens shading correction) strength.
    pub fn get_lsc_strength(&self) -> f32 {
        self.lsc_strength
    }

    /// Set the lens VCM position `[0,1]`; LSC strength follows it.
    ///
    /// Ignored values outside `[0,1]` and `0.0` (the "unknown" default the
    /// engines pass when the camera has no focus info) keep the previous
    /// state, so an unset VCM falls back to the exposure-based estimate.
    pub fn set_vcm_position(&mut self, vcm: f32) {
        if vcm > 0.0 && vcm.is_finite() {
            self.vcm_position = Some(vcm.clamp(0.0, 1.0));
        }
    }

    /// Current VCM position, when the camera has supplied one.
    pub fn get_vcm_position(&self) -> Option<f32> {
        self.vcm_position
    }

    /// Compute exposure time + ISO from current scene stats.
    pub fn compute_exposure(&mut self, brightness_bias: f32) -> (i64, i32) {
        let lum = if self.avg_lum_mean > 0.001 {
            self.avg_lum_mean
        } else {
            self.scene_luminance
        };
        let (exp_ns, iso) = self.ae_state.compute(
            lum,
            self.highlight_ratio,
            self.shadow_ratio,
            brightness_bias,
        );
        self.exposure_time_ns = exp_ns;
        self.analog_gain = iso as f32 / self.ae_state.base_iso as f32;
        (exp_ns, iso)
    }

    /// Get current effective brightness as normalized 0..1.
    pub fn get_brightness(&self) -> f32 {
        let ev_range = 4.0;
        let ev_offset = (self.exposure_gain.max(0.25) as f64).ln() / (2.0f64).ln();
        (0.5 + ev_offset / ev_range).clamp(0.0, 1.0) as f32
    }

    /// Set brightness (normalized 0..1, 0.5 = default).
    pub fn set_brightness(&mut self, value: f32, auto_tune: bool) {
        let v = value.clamp(0.0, 1.0);
        self.brightness_bias = v;
        self.last_applied_brightness = v;
        if auto_tune {
            return;
        }
        let ev_range = 4.0;
        let ev_offset = (v - 0.5) * ev_range;
        let gain = (ev_offset as f64 * std::f64::consts::LN_2).exp() as f32;
        self.exposure_gain = gain.clamp(0.25, 8.0);
        let tone_brightness_range = 0.3;
        let tone_offset = (v - 0.5) * tone_brightness_range;
        self.tone_brightness =
            tone_offset.clamp(-tone_brightness_range / 2.0, tone_brightness_range / 2.0);
    }

    pub fn set_manual_exposure_gain(&mut self, gain: f32) {
        self.exposure_gain = gain.clamp(0.5, 8.0);
    }
}

#[cfg(test)]
mod tests {
    use crate::controller::IspController;

    /// All mass in the lowest bin: shadow ratio 1.0, highlight ratio 0.0.
    fn shadow_hist() -> [f32; 256] {
        let mut hist = [0.0; 256];
        hist[0] = 1.0;
        hist
    }

    /// Flat histogram: neither highlight nor shadow excess.
    fn neutral_hist() -> [f32; 256] {
        [1.0 / 256.0; 256]
    }

    #[test]
    fn hist_gain_decays_to_unity_after_shadow_boost() {
        let mut ctrl = IspController::new();
        for _ in 0..200 {
            ctrl.update_histogram(&shadow_hist());
        }
        let boosted = ctrl.hist_constrained_gain;
        assert!(
            boosted > 3.5,
            "shadow boost should reach its ceiling: {boosted}"
        );

        // The scene turns neutral: the boost must relax, not ratchet.
        for _ in 0..100 {
            ctrl.update_histogram(&neutral_hist());
        }
        let relaxed = ctrl.hist_constrained_gain;
        assert!(relaxed < boosted, "gain must fall: {boosted} -> {relaxed}");
        assert!(
            (relaxed - 1.0).abs() < 0.2,
            "gain should relax toward 1.0: {boosted} -> {relaxed}"
        );
    }

    #[test]
    fn hist_gain_decay_approaches_unity_from_below() {
        let mut ctrl = IspController::new();
        ctrl.hist_constrained_gain = 0.7;
        for _ in 0..100 {
            ctrl.update_histogram(&neutral_hist());
        }
        let gain = ctrl.hist_constrained_gain;
        assert!(
            (gain - 1.0).abs() < 0.05,
            "decay should approach 1.0 from below: {gain}"
        );
    }
}
