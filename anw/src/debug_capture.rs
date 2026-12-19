//! One-shot runtime capture switches for the debug loop.
//!
//! The shim's control intent (`softisp_cmd=capture`) reaches
//! [`crate::softisp_anw_debug_command`], which arms these counters. Arming is
//! a countdown rather than a flag so the capture lands on a later frame than
//! the intent itself (the intent arrives between frames) and each arm yields
//! exactly one pair of files from the *same* frame: the packed display AHB and
//! the exact pixels that were presented to the surface.
//!
//! The dump paths and the present-claim helpers are gated on `burn-wgpu`:
//! their only consumers are the surface-present path (`crate::wgpu_present`),
//! which is itself compiled only with that feature. The arm/freeze switches
//! stay ungated because the debug command, the pipeline runner and the worker
//! loop use them in every configuration.

use std::sync::atomic::{AtomicBool, AtomicU32, Ordering};

/// Presented frames still to capture. Both dumps share it so they always
/// describe the same frame.
static PENDING: AtomicU32 = AtomicU32::new(0);

/// Freeze mode is armed: the next presented frame is the last one.
static FREEZE: AtomicBool = AtomicBool::new(false);

/// The one frame freeze mode keeps on screen has been presented.
static FROZEN: AtomicBool = AtomicBool::new(false);

/// Path of the display-AHB dump written by an armed capture.
#[cfg(feature = "burn-wgpu")]
pub(crate) const DISPLAY_PATH: &str = "/sdcard/download/capture_display.bin";
/// Path of the presented-surface dump written by an armed capture.
#[cfg(feature = "burn-wgpu")]
pub(crate) const SURFACE_PATH: &str = "/sdcard/download/capture_surface.bin";

/// Arm the next `frames` presented frames for capture.
pub(crate) fn arm(frames: u32) {
    PENDING.store(frames.max(1), Ordering::Relaxed);
}

/// Consume one frame from the armed count. `true` when this frame is captured.
#[cfg(feature = "burn-wgpu")]
pub(crate) fn take() -> bool {
    PENDING
        .try_update(Ordering::Relaxed, Ordering::Relaxed, |n| n.checked_sub(1))
        .is_ok()
}

/// Arm freeze mode: after the capture, the presented frame stays on screen.
pub(crate) fn arm_freeze() {
    FREEZE.store(true, Ordering::Release);
}

/// Whether freeze mode is armed.
pub(crate) fn freeze_armed() -> bool {
    FREEZE.load(Ordering::Acquire)
}

/// Whether the frozen frame has already been presented.
pub(crate) fn frozen() -> bool {
    freeze_armed() && FROZEN.load(Ordering::Acquire)
}

/// Undo [`claim_present`] when the present could not happen, so the next
/// frame retries instead of freezing on a frame that was never shown.
#[cfg(feature = "burn-wgpu")]
pub(crate) fn release_present() {
    FROZEN.store(false, Ordering::Release);
}

/// Clear every capture/freeze switch, so a rebuilt pipeline starts fresh.
pub(crate) fn reset() {
    PENDING.store(0, Ordering::Relaxed);
    FREEZE.store(false, Ordering::Relaxed);
    FROZEN.store(false, Ordering::Relaxed);
}

/// Elect exactly one presenter in freeze mode.
///
/// Returns `true` for the single caller that wins the compare-exchange; every
/// other worker must drop its frame instead of presenting it, or the screen
/// would stop matching the captured tensor.
#[cfg(feature = "burn-wgpu")]
pub(crate) fn claim_present() -> bool {
    FROZEN
        .compare_exchange(false, true, Ordering::AcqRel, Ordering::Acquire)
        .is_ok()
}
