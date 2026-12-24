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
//!
//! The AHB output slot and its lease live in [`slot`] (moved from `anw`): the
//! layer here owns the release bookkeeping they register with, and
//! [`PresentFrame`] is the one handoff that ties a buffer's binding to the
//! lease that keeps it busy.

use std::os::raw::{c_int, c_void};
use std::sync::Mutex;

use cam_types::AhbBinding;
use slot::AhbLease;

/// AHB output slot, lease and release context (moved from `anw`).
pub mod slot;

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

// ── Present request / result ────────────────────────────────────────────

/// One frame handed to the compositor.
///
/// `binding` is the cross-engine AHB currency already defined in
/// [`cam_types`]: pointer, content length, fences, row stride and allocation
/// extent. It is non-owning; the AHB must stay valid until SurfaceFlinger
/// releases it.
pub struct PresentFrame<'a> {
    /// The AHB to attach: `ptr`, content `len`, geometry in `width`/`height`
    /// and the fence tokens.
    ///
    /// The acquire fence ([`cam_types::AhbFenceTokens::acquire`]) is handed to
    /// `ASurfaceTransaction_setBuffer`, which takes ownership of the fd: after
    /// the transaction is submitted the caller must not close it. When the
    /// present is dropped before submission the caller still owns the fd.
    pub binding: &'a AhbBinding,
    /// The slot lease that keeps the buffer busy until the compositor
    /// releases it.
    ///
    /// Consumed exactly once by [`present`]: it becomes the release context
    /// registered with the layer's pending list, so a hide/drop can complete
    /// it when the compositor never fires. Dropping the lease without
    /// presenting releases the slot immediately.
    pub lease: Option<AhbLease>,
}

/// What a successful present reported.
#[derive(Debug, Default, Clone, Copy, PartialEq, Eq)]
pub struct Presented {
    /// Bytes the presented buffer covers (`width * height * 4` for an image),
    /// or `0` when the layer refused the buffer (hidden, or no transaction).
    /// Only a positive value proves a frame reached the screen.
    pub bytes: usize,
}

/// Reason a present failed.
///
/// The present layer reports human-readable reasons (missing symbols, null
/// buffer, failed transaction); the app logs them verbatim.
pub type PresentError = String;

// ── Pending release-callback state machine ───────────────────────────────

/// One pending compositor release: the completion closure registered under
/// its opaque context key.
pub type PendingCompletion = Box<dyn FnOnce(c_int) + Send>;

/// A registered completion with the context key it can be unregistered by.
type PendingEntry = (usize, PendingCompletion);

/// Tracks `ASurfaceTransaction_setBufferWithRelease` callbacks handed to
/// SurfaceFlinger whose buffers the compositor has not released yet.
///
/// Each entry is a completion closure registered under the opaque `context`
/// pointer passed to `setBufferWithRelease`. The closure owns a strong
/// reference to the caller's release state, so draining the list
/// ([`PendingRelease::complete_all`]) can race the compositor firing the
/// callback without either side freeing the state the other is using: every
/// participant holds its own reference and the release itself is CAS'd
/// exactly once inside.
///
/// [`PendingRelease::complete_all`] drains the list and runs every pending
/// completion with a supplied fence. It is used by `AhbLayer::hide` and
/// `AhbLayer::drop`: once the layer is detached by a null-buffer transaction
/// the compositor will never consume the buffered buffer, so its release
/// callback would never fire and the caller's slot lease would be stranded
/// forever. Completing with fence `-1` reports the buffer as already
/// released and frees the slot.
///
/// Exactly-once: `complete_all` drains the list, so each closure runs at most
/// once; a callback the compositor already fired unregisters itself.
pub struct PendingRelease {
    inner: Mutex<Vec<PendingEntry>>,
}

impl PendingRelease {
    pub fn new() -> Self {
        Self {
            inner: Mutex::new(Vec::new()),
        }
    }

    /// Register the completion closure for `context`.
    ///
    /// The closure owns whatever keeps the release state alive (for the app,
    /// an `Arc` to the release context); the list drops it when the entry is
    /// drained or unregistered.
    pub fn register(&self, context: *mut c_void, complete: PendingCompletion) {
        self.inner
            .lock()
            .unwrap()
            .push((context as usize, complete));
    }

    /// Unregister `context`: called by the release trampoline on its first
    /// fire so [`Self::complete_all`] never runs an already-completed
    /// release.
    pub fn unregister(&self, context: *mut c_void) {
        let mut guard = self.inner.lock().unwrap();
        if let Some(pos) = guard.iter().position(|(key, _)| *key == context as usize) {
            // Dropping the removed closure is the point: this callback is
            // completing itself and already holds its own reference, so the
            // registered completion must never run again.
            let _ = guard.remove(pos);
        }
    }

    /// Run every pending completion with `fence` and drain the list. Each
    /// completion runs at most once; after this the list is empty so a second
    /// call is a no-op. The lock is released before running them so a
    /// completion can re-enter [`Self::unregister`].
    ///
    /// Used by the present layer when it hides or drops: the compositor will
    /// not release buffers on a detached layer, so their completions are run
    /// here with fence `-1`.
    pub fn complete_all(&self, fence: c_int) {
        let entries = {
            let mut guard = self.inner.lock().unwrap();
            std::mem::take(&mut *guard)
        };
        for (_, complete) in entries {
            complete(fence);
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
    use std::sync::atomic::{AtomicBool, AtomicI32, AtomicUsize, Ordering};
    use std::sync::Arc;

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

    /// Records how many times a completion ran and the fence it saw.
    #[derive(Default)]
    struct CompletionLog {
        calls: AtomicUsize,
        last_fence: AtomicI32,
    }

    impl CompletionLog {
        fn count(&self) -> usize {
            self.calls.load(Ordering::SeqCst)
        }

        fn fence(&self) -> i32 {
            self.last_fence.load(Ordering::SeqCst)
        }
    }

    /// A registered completion that logs its invocation into `log`.
    fn logged_completion(log: &Arc<CompletionLog>) -> PendingCompletion {
        let log = Arc::clone(log);
        Box::new(move |fence| {
            log.calls.fetch_add(1, Ordering::SeqCst);
            log.last_fence.store(fence, Ordering::SeqCst);
        })
    }

    #[test]
    fn pending_release_runs_each_completion_once_with_the_fence() {
        let pending = PendingRelease::new();
        let a = Arc::new(CompletionLog::default());
        let b = Arc::new(CompletionLog::default());
        pending.register(dangling_ptr() as *mut c_void, logged_completion(&a));
        pending.register(dangling_ptr() as *mut c_void, logged_completion(&b));
        pending.complete_all(-1);
        assert_eq!(a.count(), 1);
        assert_eq!(a.fence(), -1);
        assert_eq!(b.count(), 1);
        assert_eq!(b.fence(), -1);
        // Draining is idempotent: a second complete_all is a no-op.
        pending.complete_all(-1);
        assert_eq!(a.count(), 1);
        assert_eq!(b.count(), 1);
    }

    #[test]
    fn pending_release_unregistered_completion_is_not_run() {
        let pending = PendingRelease::new();
        let a = Arc::new(CompletionLog::default());
        let context = dangling_ptr() as *mut c_void;
        pending.register(context, logged_completion(&a));
        // The compositor already fired (and the trampoline dropped its
        // reference): the drained list must not run it again.
        pending.unregister(context);
        pending.complete_all(-1);
        assert_eq!(a.count(), 0);
    }

    #[test]
    fn pending_release_runs_completions_registered_after_drain() {
        let pending = PendingRelease::new();
        pending.complete_all(-1); // drain while empty: no-op
        let a = Arc::new(CompletionLog::default());
        pending.register(dangling_ptr() as *mut c_void, logged_completion(&a));
        pending.complete_all(-1);
        assert_eq!(a.count(), 1);
        assert_eq!(a.fence(), -1);
    }

    #[test]
    fn a_completion_taken_by_the_drain_still_keeps_its_state_alive() {
        // The race the shared completion flag closes: complete_all takes the
        // entry, then the compositor fires before the closure runs. Both hold
        // their own reference to the state, so the late participant never
        // touches freed memory; each drops its reference when done.
        let state = Arc::new(AtomicBool::new(false));
        let pending = PendingRelease::new();
        let list_ref = Arc::clone(&state);
        pending.register(
            dangling_ptr() as *mut c_void,
            Box::new(move |_| {
                // The drain's participant: only the first CAS wins.
                assert!(!list_ref.swap(true, Ordering::AcqRel));
            }),
        );
        // The compositor's own reference, held outside the list (this is the
        // refcounted pointer the trampoline consumes).
        let callback_ref = Arc::clone(&state);
        pending.complete_all(-1);
        // The callback may run after the drain: the state is still alive here.
        assert!(callback_ref.load(Ordering::Acquire));
        assert_eq!(Arc::strong_count(&state), 2);
    }
}
