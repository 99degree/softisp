//! Per-frame parameter resolution. Split out of `mnnengine/mod.rs`.

use super::*;

/// The controller fields the graph is fed from, captured once per frame.
///
/// Taken as a snapshot so the controller lock is released before the encode —
/// holding it across inference would serialise every frame against the 3A maths.
pub(super) struct ControllerState {
    pub(super) awb: [f32; 3],
    pub(super) ccm: [f32; 9],
    pub(super) tone: cam_types::ToneParams,
    pub(super) frames: u32,
    /// Auto-exposure gain, already including the histogram constraint.
    pub(super) exposure_gain: f32,
}
