//! softisp: ANativeWindow application library for softisp on Android
//!
//! The cdylib is `libsoftisp.so`. C ABI symbols with the `softisp_anw_*` prefix
//! are retained for external callers (shim control intents). The presentation
//! logic (Viewport, WindowTarget, present(), paint_bars()) lives in
//! presentation.rs and is reused here for displaying frames.
//!
//! Build: cargo build --release -p softisp-anw (for Android target)
//! APK:   cargo apk2 build -p softisp-anw

use std::sync::Mutex;

pub mod ahb_input;
pub mod ahb_output;
pub mod ahb_output_probe;
pub mod camera;
pub mod pipeline;
pub mod pipeline_runner;
pub mod presentation;
pub mod proximity;

pub(crate) mod app;
mod engine_loader;
pub(crate) use cam_engine_common::frame_stats;
pub(crate) use cam_engine_common::geometry;
mod present;
// App-support modules live in `softisp-app-support`; re-exported here so the
// existing `crate::<module>::…` call sites stay unchanged.
pub(crate) use softisp_app_support::{
    black_screen_trap, capabilities, debug_capture, runtime_config, startup,
};
pub use softisp_app_support::{crashlog, storage};

use pipeline_runner::PipelineHandle;

// Cancellation handle for the NativeActivity preview pipeline.
static PIPELINE_HANDLE: Mutex<Option<PipelineHandle>> = Mutex::new(None);

pub(crate) fn set_pipeline_handle(handle: PipelineHandle) {
    *PIPELINE_HANDLE.lock().unwrap_or_else(|e| e.into_inner()) = Some(handle);
}

pub(crate) fn clear_pipeline_handle() {
    *PIPELINE_HANDLE.lock().unwrap_or_else(|e| e.into_inner()) = None;
}

pub(crate) fn pipeline_cancel_requested() -> bool {
    PIPELINE_HANDLE
        .lock()
        .unwrap_or_else(|e| e.into_inner())
        .as_ref()
        .is_some_and(PipelineHandle::is_cancelled)
}

/// Request clean shutdown of the NativeActivity camera/ISP pipeline.
///
/// The activity loop observes the request, joins its workers, releases the
/// camera session and exits. Repeated calls are harmless.
#[no_mangle]
pub extern "C" fn softisp_anw_cancel_pipeline() {
    let guard = PIPELINE_HANDLE.lock().unwrap_or_else(|e| e.into_inner());
    if let Some(handle) = guard.as_ref() {
        handle.cancel();
    }
}

/// Whether a pipeline cancellation is currently pending.
#[no_mangle]
pub extern "C" fn softisp_anw_pipeline_cancelled() -> i32 {
    i32::from(pipeline_cancel_requested())
}

/// Runtime debug switches for the external debug loop.
///
/// `capture` arms a one-shot pair of dumps taken from the same frame: the
/// display tensor and the exact pixels presented to the surface. The shim's
/// `softisp_cmd=capture` control intent calls this, so no shell permission is
/// involved.
///
/// # Safety
///
/// `cmd` must be null or a valid NUL-terminated C string.
#[no_mangle]
pub unsafe extern "C" fn softisp_anw_debug_command(cmd: *const std::os::raw::c_char) {
    if cmd.is_null() {
        return;
    }
    let cmd = unsafe { std::ffi::CStr::from_ptr(cmd) }.to_string_lossy();
    match cmd.trim() {
        "capture" => debug_capture::arm(1),
        other => log::warn!("unknown debug command '{other}'"),
    }
}
