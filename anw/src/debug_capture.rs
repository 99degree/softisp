//! One-shot runtime capture switches for the debug loop.
//!
//! The shim's control intent (`softisp_cmd=capture`) reaches
//! [`crate::softisp_anw_debug_command`], which arms these counters. Arming is
//! a countdown rather than a flag so the capture lands on a later frame than
//! the intent itself (the intent arrives between frames) and each arm yields
//! exactly one pair of files from the *same* frame: the display tensor and the
//! exact pixels that were presented to the surface.

use std::sync::atomic::{AtomicU32, Ordering};

/// Presented frames still to capture. Both dumps share it so they always
/// describe the same frame.
static PENDING: AtomicU32 = AtomicU32::new(0);

/// Path of the display-tensor dump written by an armed capture.
pub(crate) const DISPLAY_PATH: &str = "/sdcard/download/capture_display.bin";
/// Path of the presented-surface dump written by an armed capture.
pub(crate) const SURFACE_PATH: &str = "/sdcard/download/capture_surface.bin";

/// Arm the next `frames` presented frames for capture.
pub(crate) fn arm(frames: u32) {
    PENDING.store(frames.max(1), Ordering::Relaxed);
}

/// Consume one frame from the armed count. `true` when this frame is captured.
pub(crate) fn take() -> bool {
    PENDING
        .fetch_update(Ordering::Relaxed, Ordering::Relaxed, |n| {
            n.checked_sub(1)
        })
        .is_ok()
}
