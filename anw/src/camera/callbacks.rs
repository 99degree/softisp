//! Camera framework callbacks and status helpers. Split out of `camera.rs`.

use super::*;

pub(super) fn camera_error_name(error: i32) -> &'static str {
    match error {
        1 => "ERROR_CAMERA_IN_USE",
        2 => "ERROR_MAX_CAMERAS_IN_USE",
        3 => "ERROR_CAMERA_DISABLED",
        4 => "ERROR_CAMERA_DEVICE",
        5 => "ERROR_CAMERA_SERVICE",
        _ => "ERROR_UNKNOWN",
    }
}
/// `media_status_t` variant of [`check`].
pub(super) fn media_check(status: sys::media_status_t, what: &str) -> CamResult<()> {
    if status == sys::media_status_t::AMEDIA_OK {
        Ok(())
    } else {
        Err(format!("{what} -> {}", status.0))
    }
}
/// Map a `camera_status_t` to a diagnostic string, or `Ok(())` on success.
pub(super) fn check(status: sys::camera_status_t, what: &str) -> CamResult<()> {
    if status == sys::camera_status_t::ACAMERA_OK {
        return Ok(());
    }
    let detail = match status {
        sys::camera_status_t::ACAMERA_ERROR_CAMERA_DISCONNECTED => "CAMERA_DISCONNECTED",
        sys::camera_status_t::ACAMERA_ERROR_NOT_ENOUGH_MEMORY => "NOT_ENOUGH_MEMORY",
        sys::camera_status_t::ACAMERA_ERROR_METADATA_NOT_FOUND => "METADATA_NOT_FOUND",
        sys::camera_status_t::ACAMERA_ERROR_CAMERA_DEVICE => "CAMERA_DEVICE",
        sys::camera_status_t::ACAMERA_ERROR_CAMERA_SERVICE => "CAMERA_SERVICE",
        sys::camera_status_t::ACAMERA_ERROR_SESSION_CLOSED => "SESSION_CLOSED",
        sys::camera_status_t::ACAMERA_ERROR_INVALID_OPERATION => "INVALID_OPERATION",
        sys::camera_status_t::ACAMERA_ERROR_STREAM_CONFIGURE_FAIL => "STREAM_CONFIGURE_FAIL",
        sys::camera_status_t::ACAMERA_ERROR_CAMERA_IN_USE => "CAMERA_IN_USE",
        sys::camera_status_t::ACAMERA_ERROR_MAX_CAMERA_IN_USE => "MAX_CAMERA_IN_USE",
        sys::camera_status_t::ACAMERA_ERROR_CAMERA_DISABLED => "CAMERA_DISABLED",
        sys::camera_status_t::ACAMERA_ERROR_PERMISSION_DENIED => "PERMISSION_DENIED",
        sys::camera_status_t::ACAMERA_ERROR_UNSUPPORTED_OPERATION => "UNSUPPORTED_OPERATION",
        _ => "UNKNOWN",
    };
    Err(format!("{what} -> {detail} ({})", status.0))
}
/// Zeroed session-state callbacks with all handlers installed.
pub(super) fn session_callbacks() -> sys::ACameraCaptureSession_stateCallbacks {
    let mut cb: sys::ACameraCaptureSession_stateCallbacks = unsafe { std::mem::zeroed() };
    cb.context = null_mut();
    cb.onClosed = Some(on_session_closed);
    cb.onReady = Some(on_session_ready);
    cb.onActive = Some(on_session_active);
    cb
}
/// Zeroed device-state callbacks with all handlers installed.
pub(super) fn device_callbacks() -> sys::ACameraDevice_StateCallbacks {
    let mut cb: sys::ACameraDevice_StateCallbacks = unsafe { std::mem::zeroed() };
    cb.context = null_mut();
    cb.onDisconnected = Some(on_device_disconnected);
    cb.onError = Some(on_device_error);
    cb
}
/// Consume a pending fatal camera callback.
pub fn take_fatal_camera_error() -> bool {
    FATAL_CAMERA_ERROR.swap(false, Ordering::AcqRel)
}
pub(crate) fn mark_frame_presented() {
    LAST_FRAME_MS.store(crate::crashlog::now_millis(), Ordering::Relaxed);
}
/// Wall-clock time of the last presented frame. The fatal camera callback runs
/// on a binder thread; recording the presentation age distinguishes a producer
/// failure from a presenter that stopped draining the reader.
pub(super) static LAST_FRAME_MS: AtomicU64 = AtomicU64::new(0);
/// Set by the framework camera callbacks and consumed by the app loop.
///
/// The callbacks run on binder threads, so they cannot close the device or
/// touch `CameraSession`; they only raise this flag. `ERROR_CAMERA_DEVICE`
/// (4) is fatal — the device must be closed and reopened or capture stays dead.
pub(super) static FATAL_CAMERA_ERROR: AtomicBool = AtomicBool::new(false);

// ── HAL 3A reference grab ────────────────────────────────────────────────
// Marker-gated (see `crate::runtime_config::HAL_3A_REF` and
// `crate::runtime_config::HAL_CONTROLLER`): the session installs
// [`hal3a_capture_callbacks`] when either flag is on, so the default path
// (both off) registers no capture callback at all.

/// The latest HAL/vendor 3A reference seen in a capture result, for the
/// worker's comparison log and the HAL fallback controller. Written by the
/// framework's capture callback and read (never consumed) by the workers, so
/// both keep seeing the newest value. Plain data only: the callback runs on
/// a binder thread and must not touch session state.
pub(super) static HAL_3A_LATEST: std::sync::Mutex<Option<super::hal3a::Hal3aRef>> =
    std::sync::Mutex::new(None);

/// The most recent HAL 3A reference, or `None` when the grab is disabled or
/// no capture result has arrived yet.
pub(crate) fn latest_hal3a_ref() -> Option<super::hal3a::Hal3aRef> {
    // `Hal3aRef` is Copy (plain data) and the Mutex already holds an
    // `Option`, so dereferencing the guard copies the value out directly.
    match HAL_3A_LATEST.lock() {
        Ok(guard) => *guard,
        Err(_) => None,
    }
}

/// Capture-result callbacks with only `onCaptureCompleted` installed: the
/// HAL 3A reference grab. Zeroed like [`session_callbacks`] — the framework
/// tolerates NULL handlers.
pub(super) fn hal3a_capture_callbacks() -> sys::ACameraCaptureSession_captureCallbacks {
    let mut cb: sys::ACameraCaptureSession_captureCallbacks = unsafe { std::mem::zeroed() };
    cb.context = null_mut();
    cb.onCaptureCompleted = Some(on_capture_completed);
    cb
}

/// Extract the HAL/vendor 3A reference from a capture result and keep it as
/// the latest. Runs on a framework (binder) thread: it touches only
/// [`HAL_3A_LATEST`] — no session state, no per-frame logging. The result
/// metadata is framework-owned and only valid for the duration of the
/// callback, so [`super::hal3a::extract_hal3a_ref`] copies everything out.
unsafe extern "C" fn on_capture_completed(
    _ctx: *mut c_void,
    _session: *mut sys::ACameraCaptureSession,
    _request: *mut sys::ACaptureRequest,
    result: *const sys::ACameraMetadata,
) {
    if result.is_null() {
        return;
    }
    let reference = super::hal3a::extract_hal3a_ref(result);
    if let Ok(mut guard) = HAL_3A_LATEST.lock() {
        *guard = Some(reference);
    }
}
