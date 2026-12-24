//! ISP (Image Signal Processing) pipeline for the camera HAL.
//! Ported from com.camcore.isp

#![allow(clippy::not_unsafe_ptr_arg_deref)] // FFI functions take raw pointers
#![allow(clippy::needless_range_loop)] // ISP loops are clearer with explicit indices
#![allow(clippy::too_many_arguments)] // ISP pipeline functions require all parameters
#![allow(clippy::arc_with_non_send_sync)] // Internal Arc usage for single-threaded buffers
#![allow(rustdoc::broken_intra_doc_links)] // Tensor shape [1,3,H,W] are not links
#![allow(unused_imports)] // Some imports used only with certain features
#![allow(clippy::needless_return)] // Some returns are explicit for clarity

pub mod contracts;
pub mod control;
pub use cam_engine_common::bayer as bayer_planes;
pub use control::ae;
pub use control::af;
pub use control::analyzer as isp_controller;
pub use control::awb as controller_awb;
pub use control::ccm_engine;
pub use control::exposure as controller_exposure;
pub use control::isp as controller;
pub use control::neural as neural_controller;
pub use control::scene;
pub use control::tone as controller_tone;
pub use control::zone as controller_zone;
pub mod blocks;
pub mod config;
pub mod controller_api;
pub mod cpu;
pub mod engine;
pub mod error;
pub mod fused;
pub use cam_types::isp_params;
pub mod hdr;
pub mod manager;
/// Phase-A io plumbing for the MNN engine's unified zero-copy consumer
/// (`cam_mnn::engine::io`): pure routing decisions, host-copy fallback
/// machinery, and fd helpers. Deliberately free of any MNN dependency so the
/// decision logic stays unit-testable on the rectifier gate — that is also
/// why it did NOT move to `cam-mnn` with the engine stack in backend
/// extraction C2 (the plan's move table listed it, but the C2 directive
/// keeps the rectifier test set untouched; the executor imports it through
/// the legal `cam-mnn → cam-isp` edge). linux/android: the fd helpers use
/// `mmap`/`pwrite`.
#[cfg(any(target_os = "linux", target_os = "android"))]
pub mod mnn_io_plan;
pub mod onnx;
pub mod onnx_startup;
pub mod pipeline;
pub mod postprocess;
pub mod profile;
pub mod rectifier_model;
pub mod unified_pipeline;
/// Last-value cache + host scratch for MNN runtime tensor uploads. The plan's
/// C2 move table listed it for `cam-mnn`, but it stayed here: its 7 unit tests
/// run on the rectifier gate (the old `any(mnn, test)` module gate compiled it
/// under `cfg(test)`), and C2 must not touch the rectifier test set. It is
/// MNN-free like `mnn_io_plan`, and `cam-mnn` consumes it through the legal
/// `cam-mnn → cam-isp` edge. The items were `pub(crate)` and are now `pub`
/// for that consumer; narrowing + moving is a follow-up once the rectifier
/// baseline is re-anchored in CI (a `cargo test -p cam-mnn --lib` step).
pub mod upload_cache;
pub mod warp;
pub mod warp_engine;
pub use warp_engine::GpuWarpParams;

pub mod auto_profile;

pub mod frame_rate;
#[cfg(test)]
pub mod gpu_probe;
pub mod pipeline_builder;
pub mod pipeline_builder_smart;
pub mod pipeline_config;

pub mod calibration;
pub mod demosaic;
pub mod deshake;
pub mod eis;
pub mod genetic;
pub mod gpu_watchdog;
pub mod isp_ops;
pub mod npu;
pub mod optimizer;
pub mod predictor;
pub mod regression;
pub mod rolling_stats;
pub mod runtime_config;
pub mod scene_generator;
pub mod serializer;
pub mod simd;
pub mod stats;
pub mod store;
pub mod synth_bayer;
pub mod temporal;
pub mod tensor_names;

// C ABI — enables building cam-isp as a cdylib (.so) with a minimal pipeline API.
#[cfg(feature = "cabi")]
pub mod cabi;

use std::os::raw::c_void;
use std::sync::atomic::{AtomicUsize, Ordering};
use std::sync::Once;

/// Active native window (ANativeWindow*) cast from Surface.
/// Stored as an atomic pointer-sized integer for thread-safe access.
static WINDOW: AtomicUsize = AtomicUsize::new(0);

#[cfg(target_os = "android")]
extern "C" {
    fn ANativeWindow_acquire(window: *mut c_void);
    fn ANativeWindow_release(window: *mut c_void);
}

// Off Android there is no ANativeWindow to manage (linux CI compiles this
// crate too); the no-op helpers keep `set_native_window` /
// `release_native_window` portable without cfg-gating every call site.
#[cfg(target_os = "android")]
#[inline]
unsafe fn window_acquire(window: *mut c_void) {
    ANativeWindow_acquire(window);
}

#[cfg(target_os = "android")]
#[inline]
unsafe fn window_release(window: *mut c_void) {
    ANativeWindow_release(window);
}

#[cfg(not(target_os = "android"))]
#[inline]
unsafe fn window_acquire(_window: *mut c_void) {}

#[cfg(not(target_os = "android"))]
#[inline]
unsafe fn window_release(_window: *mut c_void) {}

/// Initialize the ISP library. Safe to call multiple times.
///
/// Registers no engine (C3, core rlib inventory: the core must not carry the
/// `cpu`/`simd`/`demosaic`/… cluster statically, so the SIMD-backend log that
/// used to run here — the last core reference into `simd` — is gone with it).
/// Engines register themselves: `libcam_cpu.so` (dynamic hosts, via anw's
/// `engine_loader`) or an explicit [`cpu::register_cpu_engine`] (tests, static
/// hosts) makes `CPU` selectable. The MNN engine left `cam-isp` in backend
/// extraction C2: link `cam-mnn` and call `cam_mnn::register()` (static path),
/// or load `libcam_mnn.so` (dynamic path), to make
/// `mnn_vulkan_a`/`mnn_vulkan_b` selectable. The direct-Vulkan engine lives in
/// `cam-vulkan`: link it and call `cam_vulkan::register()` (static path), or
/// load `libcam_vulkan.so` (dynamic path), to make
/// `direct_vulkan_a`/`direct_vulkan_b` selectable. After calling `init()`, use
/// `engine::select_engine()` or `engine::select_engine_by_name()` to get an
/// engine instance.
pub fn init() {
    static INIT: Once = Once::new();
    INIT.call_once(|| {
        #[cfg(feature = "ort")]
        {
            // OnnxEngine is available via engine selection
            // No explicit factory registration needed for ORT
        }
        blocks::register_builtin_blocks();
    });
}

/// Set the active native window.
///
/// # Safety
///
/// The window pointer must be a valid ANativeWindow* or null.
///
/// This function acquires the new window (if non-null) and releases the old one.
pub unsafe fn set_native_window(window: *mut c_void) {
    let old = WINDOW.swap(window as usize, Ordering::AcqRel);
    if old != 0 {
        // Release the old window if it was set.
        window_release(old as *mut c_void);
    }
    if window as usize != 0 {
        // Acquire the new window if it is not null.
        window_acquire(window);
    }
}

/// Retrieve the active native window pointer.
///
/// Returns null if no window has been set.
pub fn native_window() -> *mut c_void {
    WINDOW.load(Ordering::Acquire) as *mut c_void
}

/// Release the active native window and set it to null.
pub fn release_native_window() {
    let old = WINDOW.swap(0, Ordering::AcqRel);
    if old != 0 {
        // Release the window if it was set.
        unsafe {
            window_release(old as *mut c_void);
        }
    }
}

/// Initialize the ISP library for JNI.
/// This function is called from JNI_OnLoad to ensure the library is initialized.
#[no_mangle]
pub extern "C" fn cam_isp_init() {
    init();
}

#[cfg(test)]
mod tests {
    use super::*;

    /// C3 (core rlib inventory): `init()` no longer registers the CPU engine —
    /// the core must not carry the CPU cluster statically. The registration
    /// seam itself must keep working: tests (and static hosts) register CPU
    /// explicitly, and selection then resolves it.
    #[test]
    fn test_cpu_registration_seam_works() {
        init();
        cpu::register_cpu_engine();
        let engine = engine::select_engine();
        assert!(engine.is_some());
    }

    #[test]
    fn test_init_is_idempotent() {
        init();
        init(); // second call is a no-op via Once
                // C3: init() registers nothing; the selectable engine comes from the
                // explicit registration (idempotent by name).
        cpu::register_cpu_engine();
        let e1 = engine::select_engine();
        let e2 = engine::select_engine();
        assert!(e1.is_some());
        assert!(e2.is_some());
    }
}
