//! AHB-centric presentation: hand an `AHardwareBuffer` to SurfaceFlinger
//! via `ASurfaceTransaction`. Vulkan-free by construction — the present
//! layer never owns a Vulkan device, never imports an `AHardwareBuffer` as
//! a `VkImage`, and never touches a swapchain. cam-vulkan / cam-burn /
//! cam-mnn / cam-cpu each write a frame into an `AHardwareBuffer` on their
//! own side and hand the handle here; SurfaceFlinger consumes it on the next
//! VSYNC.
//!
//! Ported from `anw/src/ahb_display.rs` (Path B): the `SurfaceControlLoader`
//! dlsym resolver, `create_layer`/`present`/`hide`/`show`, the release
//! callback, and the `probe`/`available` availability state machine. Each
//! public item notes where its logic came from.

use std::os::raw::{c_int, c_void};
use std::sync::atomic::{AtomicBool, Ordering};

#[cfg(target_os = "android")]
mod android;
#[cfg(not(target_os = "android"))]
mod stub;

// ── Platform-independent helpers (lifted out of the cfg blocks so hermetic
//    tests run on Linux hosts too) ────────────────────────────────────────

/// Every `ASurfaceControl_*` / `ASurfaceTransaction_*` entry point Path B
/// needs. Listed once so a device missing several reports all of them,
/// instead of dying on whichever `dlsym` happened to run first.
///
/// Ported from `anw/src/ahb_display.rs:70`.
pub const REQUIRED_SYMBOLS: [&str; 6] = [
    "ASurfaceControl_createFromWindow",
    "ASurfaceControl_release",
    "ASurfaceTransaction_create",
    "ASurfaceTransaction_delete",
    "ASurfaceTransaction_setBuffer",
    "ASurfaceTransaction_apply",
];

/// Names from [`REQUIRED_SYMBOLS`] that `resolve` cannot find.
///
/// `resolve` is injected so the pure part is testable without
/// `libnativewindow.so`.
fn missing_symbols(resolve: impl Fn(&str) -> *const c_void) -> Vec<&'static str> {
    REQUIRED_SYMBOLS
        .into_iter()
        .filter(|name| resolve(name).is_null())
        .collect()
}

/// Message for a device that does not export the Path B API.
///
/// Names every absent symbol: one line has to be enough to tell a device
/// that predates `ASurfaceControl` apart from one that lost a single entry
/// point.
fn missing_api_message(missing: &[&str]) -> String {
    format!(
        "AHB display API missing from libnativewindow.so/libandroid.so: {}",
        missing.join(", ")
    )
}

// ── Public API, real on Android, stubbed elsewhere ───────────────────────

#[cfg(target_os = "android")]
pub use android::{available, create_layer, probe, AhbLayer, ReleaseCb};
#[cfg(not(target_os = "android"))]
pub use stub::{available, create_layer, probe, AhbLayer, ReleaseCb};

// ── Hermetic unit tests (pure helpers only; no libnativewindow.so needed) ─

#[cfg(test)]
mod tests {
    use super::*;

    fn dangling_ptr() -> *const c_void {
        std::ptr::NonNull::<c_void>::dangling().as_ptr()
    }

    #[test]
    fn every_missing_ahb_symbol_is_named() {
        // Stopping at the first miss hid the rest: a device that predates
        // `ASurfaceControl` looked like it was missing a single entry point.
        let absent = [
            "ASurfaceControl_createFromWindow",
            "ASurfaceTransaction_apply",
        ];
        let missing = missing_symbols(|name| {
            if absent.contains(&name) {
                std::ptr::null()
            } else {
                dangling_ptr()
            }
        });
        assert_eq!(missing, absent.to_vec());
        let message = missing_api_message(&missing);
        for name in absent {
            assert!(message.contains(name), "message omits {name}: {message}");
        }
    }

    #[test]
    fn a_complete_device_reports_no_missing_symbols() {
        assert!(missing_symbols(|_| dangling_ptr()).is_empty());
    }

    #[test]
    fn available_starts_false() {
        // The availability state machine begins unavailable: `probe()` has
        // not run, so no frame may be presented through Path B yet.
        assert!(!available());
    }

    #[cfg(not(target_os = "android"))]
    #[test]
    fn stub_reports_unavailable_on_non_android() {
        assert!(probe().is_err());
        assert!(!available());
        assert!(unsafe { create_layer(std::ptr::null_mut()) }.is_err());
    }
}
