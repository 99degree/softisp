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

/// The one AE target (18% mid-gray), shared by the luminance loop in
/// [`IspController::update_tone_stats`] and the shadow-boost cap here.
///
/// The statistics tap sits before every gain stage, so anything compared
/// against this target must first be made gain-aware (measured mean × applied
/// gain): a pre-gain signal cannot see the gain it commands, which is how the
/// shadow branch used to stay active forever.
pub(crate) const AE_TARGET_LUM: f32 = 0.18;

/// Shortest luminance the AE error may divide by.
pub(crate) const AE_MIN_LUM: f32 = 0.001;

/// Post-gain bin level at or above which a histogram bin counts as a
/// highlight (the `ToneStatsBlock` clipped threshold).
const HIST_HIGHLIGHT_LEVEL: f32 = 0.95;

/// Post-gain bin level at or below which a histogram bin counts as a shadow
/// (the `ToneStatsBlock` shadow threshold).
const HIST_SHADOW_LEVEL: f32 = 0.05;

/// Multiplier bounds for the histogram-constrained gain.
const HIST_GAIN_MIN: f32 = 0.3;
const HIST_GAIN_MAX: f32 = 4.0;
/// Ceiling while highlight excess is present: the constraint must act as a
/// constraint, not linger at a shadow boost.
const HIST_HIGHLIGHT_MAX: f32 = 1.5;
/// Floor for the shadow-boost target.
const HIST_SHADOW_MIN: f32 = 0.5;

impl IspController {
    // ── Histogram update ──

    /// Luminance the pipeline will show at the current gains.
    ///
    /// The statistics tap sits right after black-level subtraction
    /// (`aux_hook_src`), before every gain stage, so the measured mean is
    /// pre-gain. Multiplying it by the gain the pipeline applies gives the
    /// controlled quantity: the estimator of the rendered frame.
    pub(crate) fn controlled_luminance(&self) -> f32 {
        (self.avg_lum_mean.max(0.0) * self.get_effective_exposure_gain()).max(0.0)
    }

    /// Highlight and shadow mass of `hist` once `gain` is applied.
    ///
    /// A bin's post-gain level is its centre times the gain (the pipeline
    /// saturates at 1.0). Classifying the shifted bins is what makes the
    /// histogram control see the gain it commands: raising the gain moves
    /// mass out of the shadows and into the highlights instead of leaving
    /// both ratios frozen for every gain value.
    fn gain_aware_ratios(hist: &[f32], gain: f32) -> (f32, f32) {
        let n = hist.len() as f32;
        let mut highlight = 0.0f32;
        let mut shadow = 0.0f32;
        for (i, bin) in hist.iter().enumerate() {
            let post_gain = (i as f32 + 0.5) / n * gain;
            if post_gain >= HIST_HIGHLIGHT_LEVEL {
                highlight += *bin;
            } else if post_gain <= HIST_SHADOW_LEVEL {
                shadow += *bin;
            }
        }
        (highlight.clamp(0.0, 1.0), shadow.clamp(0.0, 1.0))
    }

    /// Update histogram-based exposure control.
    ///
    /// `hist` — normalized luminance histogram (sum = 1.0, at least 4 bins).
    pub fn update_histogram(&mut self, hist: &[f32]) {
        let n_bins = hist.len();
        if n_bins < 4 {
            return;
        }

        // Fold the gain the pipeline applies into the bin levels before
        // judging shadows/highlights: the tap itself is pre-gain. The full
        // effective gain is used here (not just `exposure_gain`) so this loop
        // sees the multiplier it commands; the luminance loop in
        // `update_tone_stats` models only its own state, so the two do not
        // chase each other.
        let gain = self.get_effective_exposure_gain().clamp(0.05, 64.0);
        let (hl_ratio, sh_ratio) = Self::gain_aware_ratios(hist, gain);

        let ha = 0.3;
        self.highlight_ratio += (hl_ratio - self.highlight_ratio) * ha;
        self.shadow_ratio += (sh_ratio - self.shadow_ratio) * ha;

        let hl_excess = (self.highlight_ratio - 0.05).max(0.0);
        let sh_excess = (self.shadow_ratio - 0.30).max(0.0);

        if hl_excess > 0.02 {
            let hl_gain_reduction = 1.0 / (1.0 + hl_excess * 30.0);
            let target = (self.hist_constrained_gain * hl_gain_reduction)
                .clamp(HIST_GAIN_MIN, HIST_HIGHLIGHT_MAX);
            self.hist_constrained_gain += (target - self.hist_constrained_gain) * HIST_GAIN_EMA;
        } else if sh_excess > 0.0 && self.controlled_luminance() < AE_TARGET_LUM {
            let sh_gain_boost = 1.0 + sh_excess * 0.5;
            let target =
                (self.hist_constrained_gain * sh_gain_boost).clamp(HIST_SHADOW_MIN, HIST_GAIN_MAX);
            self.hist_constrained_gain += (target - self.hist_constrained_gain) * HIST_GAIN_EMA;
        } else {
            // No evidence, or the gain-aware luminance is already at/above
            // target: more shadow gain cannot brighten the picture and would
            // only clip it, so the boost is capped and the multiplier relaxes
            // like the neutral branch.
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
    use super::{AE_TARGET_LUM, HIST_GAIN_MAX};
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

    /// Mass only in the low-mid bins: no highlight mass even at a high gain,
    /// and no shadow excess once the gain has lifted the bottom bins.
    fn low_mid_hist() -> [f32; 256] {
        let mut hist = [0.0; 256];
        for bin in hist.iter_mut().take(64) {
            *bin = 1.0 / 64.0;
        }
        hist
    }

    /// A dark scene spread over the bottom bins, unlike the single-bin
    /// [`shadow_hist`].
    fn dark_hist() -> [f32; 256] {
        let mut hist = [0.0; 256];
        for bin in hist.iter_mut().take(8) {
            *bin = 1.0 / 8.0;
        }
        hist
    }

    #[test]
    fn shadow_boost_relaxes_when_the_scene_brightens() {
        let mut ctrl = IspController::new();
        ctrl.avg_lum_mean = 0.05;
        ctrl.exposure_gain = 1.0;
        for _ in 0..50 {
            ctrl.update_histogram(&shadow_hist());
        }
        let boosted = ctrl.hist_constrained_gain;
        assert!(boosted > 1.5, "shadow scene should boost: {boosted}");

        // Brighter scene, no shadow or highlight evidence: the boost must
        // relax, not ratchet.
        ctrl.avg_lum_mean = 0.3;
        for _ in 0..100 {
            ctrl.update_histogram(&low_mid_hist());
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

    #[test]
    fn raising_the_gain_shrinks_the_measured_shadow_mass() {
        let shadow_mass_at = |exposure: f32| {
            let mut ctrl = IspController::new();
            ctrl.exposure_gain = exposure;
            ctrl.hist_constrained_gain = 1.0;
            ctrl.update_histogram(&dark_hist());
            ctrl.shadow_ratio
        };
        let low = shadow_mass_at(0.5);
        let high = shadow_mass_at(4.0);
        assert!(
            high < low,
            "the gain must move the measured shadow mass: low={low} high={high}"
        );
    }

    #[test]
    fn shadow_boost_is_capped_once_the_gain_aware_luminance_is_above_target() {
        let mut bright = IspController::new();
        bright.avg_lum_mean = 0.3;
        bright.exposure_gain = 1.0;
        bright.hist_constrained_gain = 2.0;
        for _ in 0..100 {
            bright.update_histogram(&shadow_hist());
        }
        assert!(
            (bright.hist_constrained_gain - 1.0).abs() < 0.1,
            "above target the boost must relax to 1.0: {}",
            bright.hist_constrained_gain
        );

        // The same histogram below target still boosts.
        let mut dark = IspController::new();
        dark.avg_lum_mean = 0.05;
        dark.exposure_gain = 1.0;
        dark.hist_constrained_gain = 2.0;
        for _ in 0..100 {
            dark.update_histogram(&shadow_hist());
        }
        assert!(
            dark.hist_constrained_gain > 2.0,
            "below target the shadow boost must still act: {}",
            dark.hist_constrained_gain
        );
    }

    #[test]
    fn dark_scene_converges_instead_of_pinning_at_the_shadow_ceiling() {
        let mut ctrl = IspController::new();
        for _ in 0..300 {
            ctrl.update_tone_stats(&[0.05, 0.02, 0.2]);
            ctrl.update_histogram(&dark_hist());
        }
        let gain = ctrl.hist_constrained_gain;
        assert!(
            gain < HIST_GAIN_MAX - 0.05,
            "the shadow boost must not pin at its ceiling: {gain}"
        );
        let controlled = ctrl.controlled_luminance();
        assert!(
            controlled > AE_TARGET_LUM * 0.5 && controlled < AE_TARGET_LUM * 2.0,
            "controlled luminance should sit near the AE target: {controlled}"
        );
    }
}
