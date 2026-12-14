//! Staged-path result types. Split out of `mnnengine/mod.rs`.

use super::*;

/// Result of the deferred statistics phase.
#[derive(Debug, Clone, Copy)]
pub struct StagedFinish {
    /// Calibration tensor read during `finish()`, if this frame measured stats.
    pub calibration_stats: Option<[f32; 24]>,
    /// Time from `prepare()` start through the end of `finish()`.
    pub total_duration_ns: u64,
    /// Time spent inside `finish()` itself — the deferred readback cost, which
    /// staged callers pay after the frame has already been presented.
    pub readback_ns: u64,
}
/// Session held open after inference so `MnnEngine::finish()` can read stats.
///
/// The pixel data is already owned by the returned `IspFrame`; only the 3A
/// readback remains. Dropping this token skips the controller update.
#[cfg(feature = "mnn")]
pub struct PendingStats<'a> {
    pub(crate) slot: SessionGuard<'a>,
    pub(crate) measure_stats: bool,
    pub(crate) bayer_pattern: i32,
    pub(crate) t_prep_start: Instant,
}
