//! Black-screen trap: known input means vs final output metadata.
//!
//! The input raw mean and the final AE/AWB/tone metadata are known every
//! frame, so a preview that fades to black over a lit input is a detectable
//! contradiction, not just a visual fact. This module decides, from numbers
//! the pipeline already computes, whether the current frame is that
//! contradiction:
//!
//!   * the input still carries signal (its mean is above a non-trivial
//!     threshold), AND
//!   * every output channel mean is under a tiny black floor.
//!
//! The decision logic is pure and hermetically tested. The thresholds come
//! from the [`crate::runtime_config::Flag`] mechanism (environment variable,
//! then Android system property, then marker file) with documented compile-time
//! defaults, so they can be retuned per device without a rebuild:
//!
//!   SOFTISP_BLACK_OUTPUT_FLOOR   / debug.softisp.black_output_floor
//!   SOFTISP_INPUT_NONTRIVIAL_MEAN / debug.softisp.input_nontrivial_mean
//!
//! The caller (the preview frame path) is responsible for rate-limiting the
//! warning to once per second, reading the AE/AWB/tone evidence from the
//! shared 3A controller, and arming the existing debug capture.

use crate::runtime_config::{BLACK_OUTPUT_FLOOR, INPUT_NONTRIVIAL_MEAN};

/// Output channel mean (0..255) below which the frame is treated as black.
///
/// A fully black frame reports 0 on every channel; a near-black frame reports
/// a small positive mean. Any genuinely lit scene lands far above this, so a
/// floor of 1.0 (out of 255) separates "black" from "dim but visible".
///
/// Device tuning: `SOFTISP_BLACK_OUTPUT_FLOOR` /
/// `debug.softisp.black_output_floor` / `/sdcard/download/softisp-black-output-floor`.
const OUTPUT_BLACK_FLOOR_DEFAULT: f64 = 1.0;

/// Input raw mean (sensor counts, 0..sensor_max) above which the input counts
/// as carrying signal.
///
/// A genuinely dark scene has a low raw mean and must never trip the trap,
/// even if its output is black (dark in, dark out is consistent). A lit scene
/// has a mean in the hundreds. 32 counts (about 3% of a 10-bit sensor's
/// 0..1023 range) is therefore a conservative boundary: only frames that are
/// dark by construction are excluded, and everything brighter is fair game.
///
/// Device tuning: `SOFTISP_INPUT_NONTRIVIAL_MEAN` /
/// `debug.softisp.input_nontrivial_mean` /
/// `/sdcard/download/softisp-input-nontrivial-mean`.
const INPUT_NONTRIVIAL_MEAN_DEFAULT: f64 = 32.0;

/// Resolved trap thresholds. Both fields carry documented defaults and are
/// overridden by the matching runtime_config flag when one is defined and
/// parses as a finite f64.
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct BlackScreenConfig {
    /// Output channel mean (0..255) below which the frame counts as black.
    pub(crate) output_black_floor: f64,
    /// Input raw mean (sensor counts) above which the input counts as
    /// carrying signal.
    pub(crate) input_nontrivial_mean: f64,
}

impl BlackScreenConfig {
    /// Resolve thresholds from the runtime_config flags, falling back to the
    /// documented defaults when a flag is absent or unparseable.
    ///
    /// Reading the flags here (rather than baking the values in at startup)
    /// lets a device retune the trap live via `setprop` or a marker file.
    pub(crate) fn from_flags() -> Self {
        Self {
            output_black_floor: parse_f64(
                BLACK_OUTPUT_FLOOR.value().as_deref(),
                OUTPUT_BLACK_FLOOR_DEFAULT,
            ),
            input_nontrivial_mean: parse_f64(
                INPUT_NONTRIVIAL_MEAN.value().as_deref(),
                INPUT_NONTRIVIAL_MEAN_DEFAULT,
            ),
        }
    }
}

/// Pure decision: does this frame contradict "dark input -> dark output"?
///
/// Returns `true` when the input carries signal but every output channel mean
/// is under the black floor. Returns `false` for consistent frames, including
/// genuinely dark scenes (input below the non-trivial threshold) and
/// non-black outputs. NaN input means never trip the trap.
pub(crate) fn should_trap(
    input_mean: f64,
    output_means: (f64, f64, f64),
    cfg: &BlackScreenConfig,
) -> bool {
    is_input_nontrivial(input_mean, cfg.input_nontrivial_mean)
        && is_output_black(output_means, cfg.output_black_floor)
}

/// Whether the raw input mean carries enough signal to count as "lit".
///
/// Below the threshold the scene may genuinely be dark; a black output there
/// is consistent, not a trap. NaN is treated as trivial.
pub(crate) fn is_input_nontrivial(input_mean: f64, threshold: f64) -> bool {
    input_mean >= threshold && input_mean.is_finite()
}

/// Whether every output channel mean is under the black floor.
///
/// All three channels must be black; a single bright channel means the frame
/// is not black. NaN output means are treated as not black.
pub(crate) fn is_output_black(means: (f64, f64, f64), floor: f64) -> bool {
    let (r, g, b) = means;
    r.is_finite() && g.is_finite() && b.is_finite() && r < floor && g < floor && b < floor
}

/// Parse an optional flag value as a finite f64, falling back to `default`.
fn parse_f64(value: Option<&str>, default: f64) -> f64 {
    value
        .and_then(|v| v.trim().parse::<f64>().ok())
        .filter(|v| v.is_finite())
        .unwrap_or(default)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg() -> BlackScreenConfig {
        BlackScreenConfig {
            output_black_floor: OUTPUT_BLACK_FLOOR_DEFAULT,
            input_nontrivial_mean: INPUT_NONTRIVIAL_MEAN_DEFAULT,
        }
    }

    #[test]
    fn dark_input_dark_output_does_not_trap() {
        // A genuinely dark scene: black output is consistent, not a trap.
        let cfg = cfg();
        assert!(!should_trap(2.0, (0.0, 0.0, 0.0), &cfg));
        assert!(!should_trap(10.0, (0.5, 0.4, 0.6), &cfg));
        assert!(!should_trap(31.9, (0.0, 0.0, 0.0), &cfg)); // just under threshold
    }

    #[test]
    fn bright_input_black_output_traps() {
        // Lit input with a black output: the contradiction the trap catches.
        let cfg = cfg();
        assert!(should_trap(200.0, (0.0, 0.0, 0.0), &cfg));
        assert!(should_trap(32.0, (0.0, 0.0, 0.0), &cfg)); // exactly at threshold
        assert!(should_trap(512.0, (0.3, 0.2, 0.4), &cfg));
    }

    #[test]
    fn bright_input_nonblack_output_does_not_trap() {
        let cfg = cfg();
        assert!(!should_trap(200.0, (100.0, 90.0, 80.0), &cfg));
        assert!(!should_trap(512.0, (1.1, 0.0, 0.0), &cfg)); // one channel above floor
    }

    #[test]
    fn nan_input_never_traps() {
        let cfg = cfg();
        assert!(!should_trap(f64::NAN, (0.0, 0.0, 0.0), &cfg));
        assert!(!should_trap(f64::NAN, (100.0, 100.0, 100.0), &cfg));
    }

    #[test]
    fn nan_output_never_traps() {
        let cfg = cfg();
        assert!(!should_trap(200.0, (f64::NAN, 0.0, 0.0), &cfg));
        assert!(!should_trap(200.0, (0.0, f64::NAN, 0.0), &cfg));
        assert!(!should_trap(200.0, (0.0, 0.0, f64::NAN), &cfg));
    }

    #[test]
    fn input_nontrivial_boundary() {
        assert!(is_input_nontrivial(32.0, 32.0));
        assert!(!is_input_nontrivial(31.999, 32.0));
        assert!(!is_input_nontrivial(0.0, 32.0));
        assert!(!is_input_nontrivial(f64::NAN, 32.0));
    }

    #[test]
    fn output_black_requires_all_channels_under_floor() {
        assert!(is_output_black((0.0, 0.0, 0.0), 1.0));
        assert!(is_output_black((0.9, 0.8, 0.9), 1.0));
        assert!(!is_output_black((1.0, 0.0, 0.0), 1.0)); // exactly floor is not under
        assert!(!is_output_black((0.0, 0.0, 100.0), 1.0));
        assert!(!is_output_black((f64::NAN, 0.0, 0.0), 1.0));
    }

    #[test]
    fn from_flags_uses_defaults_when_absent() {
        // No flag is defined in the test environment, so defaults apply.
        let cfg = BlackScreenConfig::from_flags();
        assert!((cfg.output_black_floor - OUTPUT_BLACK_FLOOR_DEFAULT).abs() < f64::EPSILON);
        assert!((cfg.input_nontrivial_mean - INPUT_NONTRIVIAL_MEAN_DEFAULT).abs() < f64::EPSILON);
    }

    #[test]
    fn parse_f64_rejects_non_finite_and_garbage() {
        assert_eq!(parse_f64(None, 2.5), 2.5);
        assert_eq!(parse_f64(Some(""), 2.5), 2.5);
        assert_eq!(parse_f64(Some("abc"), 2.5), 2.5);
        assert_eq!(parse_f64(Some("nan"), 2.5), 2.5);
        assert_eq!(parse_f64(Some("inf"), 2.5), 2.5);
        assert!((parse_f64(Some("  7.25  "), 2.5) - 7.25).abs() < f64::EPSILON);
        assert!((parse_f64(Some("-3.0"), 2.5) - (-3.0)).abs() < f64::EPSILON);
    }
}
