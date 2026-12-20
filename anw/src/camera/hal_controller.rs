//! HAL fallback controller: convert the HAL/vendor 3A reference into the
//! controller's hardware-metadata feed, so the internal 3A can run on the
//! camera HAL's own decisions when the engine's own stats path is off
//! (marker-gated: `SOFTISP_HAL_CONTROLLER`).
//!
//! The conversion is pure data in / data out ([`hal_controller_input`]) so
//! it is unit-testable without a camera or a controller; the worker applies
//! the result through `IspController::update_from_hardware` — the existing
//! Camera2-HAL seam (`cam-isp` `control/isp.rs`) that EMA-smooths the
//! vendor AWB gains into `awb_gains` and sanitizes the vendor CCM into
//! `ccm_matrix`. The tract engine reads both back per frame (`prepare_inputs`
//! folds `get_awb_gains`/`get_ccm` into the WB/CCM bindings), so the HAL's
//! decisions reach the picture.
//!
//! Why not `StatsFeed`: `StatsFeed` (`cam-isp` `control/stats_feed.rs`)
//! carries only channel means / tone stats / histogram / zone stats — the
//! signals an engine measures from pixels. The HAL reference publishes no
//! pixel statistics: its AWB decision IS the gain (`cc_gains`), not the
//! channel mean that would produce it, and feeding gains in as means would
//! apply them twice (the mixed-units bug documented at `set_onnx_awb_gains`).
//! `update_from_hardware` takes exactly the HAL's shapes (`[f32; 4]` gains,
//! `[f32; 9]` CCM), so no `cam-isp` change is required.
//!
//! What stays absent, and why:
//! - exposure (`exposure_ns`/`sensitivity`): the HAL's exposure is already
//!   applied to the frame by the sensor; the controller's `exposure_gain` is
//!   a digital multiplier on top, and there is no unit-consistent conversion
//!   from ns+ISO to that multiplier — feeding one would risk double
//!   exposure. The controller's AE keeps its current value.
//! - `awb_state`/`ae_state`/`af_state`/`lens_state`/`tonemap_mode`: no
//!   controller input accepts a convergence state or a tonemap mode. The
//!   feed is unconditional; the controller's own EMA smooths it.
//! - `sensor_ts_ns`: pairing only (the comparison log consumes it); the feed
//!   has no timestamp input.
//!
//! Staleness: the HAL capture result lags the AImage frame by 1-2 frames
//! (noted in `hal3a.rs`). The fallback is stale by design — acceptable for a
//! fallback that tracks the HAL's converged 3A.

use super::hal3a::Hal3aRef;

/// The controller-facing summary of one HAL reference: exactly the fields
/// `IspController::update_from_hardware` accepts. Plain data — the camera
/// module stays free of `cam-isp` types (the worker applies the feed under
/// the controller mutex).
#[derive(Debug, Clone, Copy, PartialEq)]
pub(crate) struct HalControllerInput {
    /// `[R, G_even, G_odd, B]` Bayer AWB gains, sanitized: `None` when the
    /// reference carries none, or when any element is non-finite or
    /// non-positive — a zero/negative gain is malformed vendor data (the
    /// controller's 0.1 floor clamp would drag the channel to near-black)
    /// and a NaN would poison the picture.
    pub awb_gains: Option<[f32; 4]>,
    /// The vendor CCM, row-major 3x3, sanitized: `None` when the reference
    /// carries none, or when any element is non-finite.
    pub ccm: Option<[f32; 9]>,
}

impl HalControllerInput {
    /// Whether the reference carries nothing the controller can consume.
    pub(crate) fn is_empty(&self) -> bool {
        self.awb_gains.is_none() && self.ccm.is_none()
    }
}

/// Convert one HAL reference into the controller feed, sanitizing malformed
/// vendor values into absence rather than fabricating numbers.
pub(crate) fn hal_controller_input(hal: &Hal3aRef) -> HalControllerInput {
    HalControllerInput {
        awb_gains: hal.cc_gains.filter(sane_gains),
        ccm: hal.cc_transform.filter(sane_matrix),
    }
}

/// All four Bayer gains finite and positive: the vendor publishes gains for
/// every channel it corrects, so a partial array is malformed as a whole.
fn sane_gains(gains: &[f32; 4]) -> bool {
    gains.iter().all(|gain| gain.is_finite() && *gain > 0.0)
}

/// All nine CCM entries finite: a NaN/inf entry would propagate through the
/// sanitize step into every pixel of the picture.
fn sane_matrix(matrix: &[f32; 9]) -> bool {
    matrix.iter().all(|value| value.is_finite())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A fully published reference: every field the grab reads is present.
    fn sample_hal() -> Hal3aRef {
        Hal3aRef {
            sensor_ts_ns: Some(1_234_567_890_123),
            awb_state: Some(2),
            awb_mode: Some(1),
            cc_transform: Some([
                0.998, 0.051, -0.049, 0.031, 0.988, -0.019, -0.021, 0.043, 0.978,
            ]),
            cc_gains: Some([1.85, 1.0, 1.0, 1.62]),
            tonemap_mode: Some(0),
            exposure_ns: Some(33_000_000),
            sensitivity: Some(200),
            ae_state: Some(2),
            af_state: Some(3),
            lens_state: Some(0),
        }
    }

    #[test]
    fn present_fields_map_to_the_controller_feed() {
        let input = hal_controller_input(&sample_hal());
        assert_eq!(input.awb_gains, Some([1.85, 1.0, 1.0, 1.62]));
        assert_eq!(
            input.ccm,
            Some([0.998, 0.051, -0.049, 0.031, 0.988, -0.019, -0.021, 0.043, 0.978])
        );
        assert!(!input.is_empty());
    }

    #[test]
    fn absent_reference_feeds_nothing() {
        let input = hal_controller_input(&Hal3aRef::default());
        assert_eq!(input.awb_gains, None);
        assert_eq!(input.ccm, None);
        assert!(input.is_empty());
    }

    #[test]
    fn zero_gains_are_rejected_as_malformed() {
        // A zero gain is not a real correction; passing it through would let
        // the controller's 0.1 floor clamp drag the channel to near-black.
        let hal = Hal3aRef {
            cc_gains: Some([0.0, 1.0, 1.0, 1.62]),
            ..sample_hal()
        };
        let input = hal_controller_input(&hal);
        assert_eq!(input.awb_gains, None);
        // The CCM is independent and still feeds.
        assert!(input.ccm.is_some());
        assert!(!input.is_empty());
    }

    #[test]
    fn negative_gains_are_rejected_as_malformed() {
        let hal = Hal3aRef {
            cc_gains: Some([1.85, 1.0, 1.0, -1.62]),
            ..sample_hal()
        };
        assert_eq!(hal_controller_input(&hal).awb_gains, None);
    }

    #[test]
    fn non_finite_gains_and_ccm_are_rejected() {
        // A malformed vendor rational reaches the grab as inf/NaN; the feed
        // must drop it rather than fabricate a number or poison the picture.
        let hal = Hal3aRef {
            cc_gains: Some([f32::NAN, 1.0, 1.0, 1.62]),
            cc_transform: Some([
                f32::INFINITY,
                0.051,
                -0.049,
                0.031,
                0.988,
                -0.019,
                -0.021,
                0.043,
                0.978,
            ]),
            ..sample_hal()
        };
        let input = hal_controller_input(&hal);
        assert_eq!(input.awb_gains, None);
        assert_eq!(input.ccm, None);
        assert!(input.is_empty());
    }

    #[test]
    fn ccm_without_gains_still_feeds() {
        let hal = Hal3aRef {
            cc_gains: None,
            ..sample_hal()
        };
        let input = hal_controller_input(&hal);
        assert_eq!(input.awb_gains, None);
        assert!(input.ccm.is_some());
        assert!(!input.is_empty());
    }

    #[test]
    fn other_hal_fields_do_not_reach_the_feed() {
        // Exposure, states, tonemap and timestamp have no controller input
        // (see the module doc): a fully published reference still feeds only
        // the gains and the CCM — nothing else rides along.
        let input = hal_controller_input(&sample_hal());
        assert_eq!(input.awb_gains.map(|g| g.len()), Some(4));
        assert_eq!(input.ccm.map(|m| m.len()), Some(9));
    }
}
