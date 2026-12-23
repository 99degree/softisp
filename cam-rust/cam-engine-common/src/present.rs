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
use std::sync::Mutex;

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
pub use android::{available, create_layer, present, probe, AhbLayer, ReleaseCb};
#[cfg(not(target_os = "android"))]
pub use stub::{available, create_layer, present, probe, AhbLayer, ReleaseCb};

// ── Pending release-callback state machine ───────────────────────────────

/// Tracks `ASurfaceTransaction_setBufferWithRelease` callbacks handed to
/// SurfaceFlinger whose buffers the compositor has not released yet.
///
/// Each entry pairs the opaque `context` pointer passed to
/// `setBufferWithRelease` with its release callback. The compositor invokes
/// the callback when the buffer becomes reusable; until then the entry stays
/// registered and the caller's slot lease remains busy.
///
/// [`complete_all`] drains the list and invokes every pending callback with
/// a supplied fence. It is used by [`AhbLayer::hide`] and [`AhbLayer::drop`]:
/// once the layer is detached by a null-buffer transaction the compositor
/// will never consume the buffered buffer, so its release callback would
/// never fire and the caller's slot lease would be stranded forever.
/// Completing with fence `-1` reports the buffer as already released and
/// frees the slot.
///
/// Exactly-once: every registered callback is invoked at most once, because
/// `complete_all` takes ownership of the list. A callback the compositor
/// already fired unregisters itself (see `buffer_released` in `anw`) so
/// `complete_all` never invokes an already-freed context.
pub struct PendingRelease {
    inner: Mutex<Vec<(*mut c_void, ReleaseCb)>>,
}

impl PendingRelease {
    pub fn new() -> Self {
        Self {
            inner: Mutex::new(Vec::new()),
        }
    }

    /// Register a callback handed to SurfaceFlinger for `context`.
    pub(crate) fn register(&self, context: *mut c_void, callback: ReleaseCb) {
        self.inner.lock().unwrap().push((context, callback));
    }

    /// Unregister `context`: called by the release-completion trampoline on
    /// its first fire so [`complete_all`] never invokes an already-freed
    /// context.
    pub fn unregister(&self, context: *mut c_void) {
        let mut guard = self.inner.lock().unwrap();
        if let Some(pos) = guard.iter().position(|(c, _)| *c == context) {
            guard.remove(pos);
        }
    }

    /// Invoke every pending callback with `fence` and drain the list. Each
    /// callback runs at most once; after this the list is empty so a second
    /// call is a no-op. The lock is released before invoking callbacks so the
    /// trampoline can re-acquire it to unregister itself.
    pub(crate) fn complete_all(&self, fence: c_int) {
        let entries = {
            let mut guard = self.inner.lock().unwrap();
            std::mem::take(&mut *guard)
        };
        for (context, callback) in entries {
            callback(context, fence);
        }
    }
}

impl Default for PendingRelease {
    fn default() -> Self {
        Self::new()
    }
}

// ── Hide/show gate ──────────────────────────────────────────────────────

/// Present gate for one AHB layer: the app's hide intent and the applied
/// transaction state, kept separate.
///
/// Audit defect #6: `hide()` used to flip the layer's `hidden` flag only after
/// the null-buffer transaction applied. When the transaction failed the layer
/// kept presenting while another presenter owned the window, leaving two
/// producers. The intent is now recorded first: presents stop immediately,
/// and a retry keeps trying to detach the layer until one succeeds (or the
/// layer is dropped).
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub(crate) struct LayerGate {
    /// The null-buffer transaction applied: the layer holds no buffer.
    hidden: bool,
    /// The app asked to hide: no buffer may be attached, applied or not.
    hide_requested: bool,
}

impl LayerGate {
    /// Record a hide request before running the transaction.
    pub(crate) fn request_hide(&mut self) {
        self.hide_requested = true;
    }

    /// The null-buffer transaction applied.
    pub(crate) fn hide_applied(&mut self) {
        debug_assert!(self.hide_requested, "hide applied without a request");
        self.hidden = true;
    }

    /// The transaction failed: the intent stays, so presents stay gated and
    /// [`Self::hide_pending`] keeps asking for a retry.
    pub(crate) fn hide_failed(&mut self) {
        debug_assert!(self.hide_requested, "hide failed without a request");
        self.hidden = false;
    }

    /// The other presenter retired: re-enable presents.
    pub(crate) fn show(&mut self) {
        self.hidden = false;
        self.hide_requested = false;
    }

    /// Whether a present may attach a buffer.
    pub(crate) fn may_present(&self) -> bool {
        !self.hide_requested
    }

    /// Whether a requested hide has not applied yet (a retry is needed).
    pub(crate) fn hide_pending(&self) -> bool {
        self.hide_requested && !self.hidden
    }

    /// Whether the hide transaction applied.
    pub(crate) fn is_hidden(&self) -> bool {
        self.hidden
    }
}

// ── Hermetic unit tests (pure helpers only; no libnativewindow.so needed) ─

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::atomic::{AtomicI32, AtomicUsize, Ordering};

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
    fn a_failed_hide_still_gates_presents() {
        let mut gate = LayerGate::default();
        assert!(gate.may_present());
        // The app asked to hide: presents stop before the transaction runs.
        gate.request_hide();
        assert!(!gate.may_present());
        assert!(gate.hide_pending());
        // The transaction failed: the intent stays and a retry is pending, so
        // no buffer can re-attach while the layer is supposed to be detached
        // (audit defect #6).
        gate.hide_failed();
        assert!(!gate.may_present());
        assert!(gate.hide_pending());
        // A retry applied: nothing more to do, presents stay gated.
        gate.hide_applied();
        assert!(!gate.may_present());
        assert!(!gate.hide_pending());
        assert!(gate.is_hidden());
    }

    #[test]
    fn show_reopens_the_gate_after_a_failed_hide() {
        let mut gate = LayerGate::default();
        gate.request_hide();
        gate.hide_failed();
        assert!(!gate.may_present());
        gate.show();
        assert!(gate.may_present());
        assert!(!gate.hide_pending());
        assert!(!gate.is_hidden());
        // Showing an already-visible gate is a no-op.
        gate.show();
        assert!(gate.may_present());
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

    /// Mock release callback: counts invocations and records the fence it
    /// was completed with.
    struct MockRelease {
        calls: AtomicUsize,
        last_fence: AtomicI32,
    }

    extern "C" fn mock_release_cb(context: *mut c_void, fence: c_int) {
        let mock = unsafe { &*(context.cast::<MockRelease>()) };
        mock.calls.fetch_add(1, Ordering::SeqCst);
        mock.last_fence.store(fence, Ordering::SeqCst);
    }

    #[test]
    fn pending_release_invokes_each_callback_once_with_fence_minus_one() {
        use std::sync::atomic::{AtomicI32, AtomicUsize, Ordering};
        let pending = PendingRelease::new();
        let mut a = MockRelease {
            calls: AtomicUsize::new(0),
            last_fence: AtomicI32::new(-1),
        };
        let mut b = MockRelease {
            calls: AtomicUsize::new(0),
            last_fence: AtomicI32::new(-1),
        };
        pending.register(&mut a as *mut MockRelease as *mut c_void, mock_release_cb);
        pending.register(&mut b as *mut MockRelease as *mut c_void, mock_release_cb);
        pending.complete_all(-1);
        assert_eq!(a.calls.load(Ordering::SeqCst), 1);
        assert_eq!(a.last_fence.load(Ordering::SeqCst), -1);
        assert_eq!(b.calls.load(Ordering::SeqCst), 1);
        assert_eq!(b.last_fence.load(Ordering::SeqCst), -1);
        // Draining is idempotent: a second complete_all is a no-op.
        pending.complete_all(-1);
        assert_eq!(a.calls.load(Ordering::SeqCst), 1);
        assert_eq!(b.calls.load(Ordering::SeqCst), 1);
    }

    #[test]
    fn pending_release_unregistered_callback_is_not_invoked() {
        use std::sync::atomic::{AtomicI32, AtomicUsize, Ordering};
        let pending = PendingRelease::new();
        let mut a = MockRelease {
            calls: AtomicUsize::new(0),
            last_fence: AtomicI32::new(-1),
        };
        pending.register(&mut a as *mut MockRelease as *mut c_void, mock_release_cb);
        // Simulate the compositor having already fired (and freed) this one.
        pending.unregister(&mut a as *mut MockRelease as *mut c_void);
        pending.complete_all(-1);
        assert_eq!(a.calls.load(Ordering::SeqCst), 0);
    }

    #[test]
    fn pending_release_invokes_callbacks_registered_after_drain() {
        use std::sync::atomic::{AtomicI32, AtomicUsize, Ordering};
        let pending = PendingRelease::new();
        pending.complete_all(-1); // drain while empty: no-op
        let mut a = MockRelease {
            calls: AtomicUsize::new(0),
            last_fence: AtomicI32::new(-1),
        };
        pending.register(&mut a as *mut MockRelease as *mut c_void, mock_release_cb);
        pending.complete_all(-1);
        assert_eq!(a.calls.load(Ordering::SeqCst), 1);
        assert_eq!(a.last_fence.load(Ordering::SeqCst), -1);
    }
}
