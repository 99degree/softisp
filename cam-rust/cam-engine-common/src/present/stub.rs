//! Non-Android stub: `libnativewindow.so` / `libandroid.so` and
//! `ASurfaceControl` do not exist here, so the crate still builds and its
//! lib tests run on Linux hosts. `probe()` reports unavailable and every
//! layer-creating call returns an error.

use std::os::raw::{c_int, c_void};

use super::PendingRelease;

/// Opaque handle to one present layer — a stub on non-Android hosts; no
/// layer can be created without `ASurfaceControl`.
pub struct AhbLayer {
    /// Pending release callbacks handed to SurfaceFlinger. The stub never
    /// presents successfully, so this stays empty; it exists to keep the
    /// `AhbLayer` interface identical to the Android build.
    pending: PendingRelease,
}

/// Release callback type — defined for API parity with the Android build.
pub type ReleaseCb = extern "C" fn(*mut c_void, release_fence_fd: c_int);

impl AhbLayer {
    /// No-op: there is no SurfaceFlinger layer to detach on non-Android
    /// hosts.
    pub fn hide(&mut self) -> Result<(), String> {
        // `self` is not used: no layer exists on this host to detach, and
        // there is no buffer-release callback to run.
        let _ = self;
        Ok(())
    }

    /// No-op: there is no SurfaceFlinger layer to re-attach on non-Android
    /// hosts.
    pub fn show(&mut self) {
        // `self` is not used: no layer exists on this host to re-attach.
        let _ = self;
    }

    /// Pointer to the (always empty) pending-release list, for interface
    /// symmetry with the Android build.
    pub fn pending_mut(&mut self) -> *mut PendingRelease {
        &mut self.pending as *mut PendingRelease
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

/// Errors: no SurfaceFlinger layer exists on non-Android hosts.
pub unsafe fn present(
    _layer: &mut AhbLayer,
    _ahb: *mut c_void,
    _width: u32,
    _height: u32,
    _release: Option<(*mut c_void, ReleaseCb)>,
) -> Result<usize, String> {
    Err("AHB present layer is unavailable on non-Android hosts: \
            libnativewindow.so / libandroid.so and ASurfaceControl do not exist here"
        .to_string())
}
