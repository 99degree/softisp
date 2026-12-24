//! Non-Android stub: `libnativewindow.so` / `libandroid.so` and
//! `ASurfaceControl` do not exist here, so the crate still builds and its
//! lib tests run on Linux hosts. `probe()` reports unavailable and every
//! layer-creating call returns an error.

use std::os::raw::{c_int, c_void};
use std::sync::Arc;

use super::{LayerGate, PendingRelease, PresentError, PresentFrame, Presented};

/// Opaque handle to one present layer — a stub on non-Android hosts; no
/// layer can be created without `ASurfaceControl`.
pub struct AhbLayer {
    /// Hide/show intent, mirroring the Android layer so the interface and
    /// semantics stay identical.
    gate: LayerGate,
    /// Pending release completions handed to SurfaceFlinger. The stub never
    /// presents successfully, so this stays empty; it exists to keep the
    /// `AhbLayer` interface identical to the Android build.
    pending: Arc<PendingRelease>,
}

/// Release callback type — defined for API parity with the Android build.
pub type ReleaseCb = extern "C" fn(*mut c_void, release_fence_fd: c_int);

impl AhbLayer {
    /// No-op: there is no SurfaceFlinger layer to detach on non-Android
    /// hosts.
    pub fn hide(&mut self) -> Result<(), String> {
        self.gate.request_hide();
        self.gate.hide_applied();
        Ok(())
    }

    /// No-op: there is no SurfaceFlinger layer to re-attach on non-Android
    /// hosts.
    pub fn show(&mut self) {
        self.gate.show();
    }

    /// Shared handle to the (always empty) pending-release list, for
    /// interface symmetry with the Android build.
    pub fn pending(&self) -> Arc<PendingRelease> {
        Arc::clone(&self.pending)
    }
}

/// Always returns an error on non-Android hosts.
pub fn probe() -> Result<(), String> {
    Err("AHB present layer is unavailable on non-Android hosts: \
            libnativewindow.so / libandroid.so and ASurfaceControl do not exist here"
        .to_string())
}

/// Always `false` on non-Android hosts.
pub fn available() -> bool {
    false
}

/// Errors: no `ASurfaceControl` can be created without `libnativewindow.so`.
pub unsafe fn create_layer(_window: *mut c_void) -> Result<AhbLayer, String> {
    Err("AHB present layer is unavailable on non-Android hosts: \
            libnativewindow.so / libandroid.so and ASurfaceControl do not exist here"
        .to_string())
}

/// Errors: no SurfaceFlinger layer exists on non-Android hosts. The lease is
/// dropped, which releases its slot (no compositor can ever release it here).
pub unsafe fn present(
    _layer: &mut AhbLayer,
    frame: PresentFrame<'_>,
) -> Result<Presented, PresentError> {
    drop(frame.lease);
    Err("AHB present layer is unavailable on non-Android hosts: \
            libnativewindow.so / libandroid.so and ASurfaceControl do not exist here"
        .to_string())
}
