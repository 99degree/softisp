//! ISP (Image Signal Processing) pipeline for the camera HAL.
//! Ported from com.camcore.isp

#![allow(unsafe_op_in_unsafe_fn)] // FFI wrappers require raw pointer access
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
pub mod manager;
pub mod pipeline;
pub mod profile;
pub mod profile_builder;
pub mod rectifier_model;
pub mod unified_pipeline;
#[cfg(any(feature = "mnn", test))]
pub(crate) mod upload_cache;
pub mod warp;
#[cfg(feature = "mnn")]
pub mod mnn {
    pub use super::engine::IspEngine;
    pub use super::mnn_converter;
    pub use super::mnn_sys;
    pub use super::mnnengine::*;
}
pub mod onnx;
pub mod postprocess;
// MNN-dependent modules (only compiled when `mnn` feature is enabled)
pub mod hdr;
/// Pool-only residual after the C1 split: the CMA/memfd stack moved to
/// `cam-mnn` (`cam_mnn::buffer`). `OutputBufferPool` stays because
/// `mnnengine` imports it via `crate::mnn_buffer::OutputBufferPool`; C2 moves
/// it with the engine stack (a `cam-isp → cam-mnn` import mid-cut would be
/// the forbidden cycle edge).
#[cfg(feature = "mnn")]
pub mod mnn_buffer;
#[cfg(feature = "mnn")]
pub mod mnn_converter;
/// Phase-A io plumbing for the MNN engine's unified zero-copy consumer
/// (`mnnengine::io`): pure routing decisions, host-copy fallback machinery,
/// and fd helpers. Deliberately free of any MNN dependency (and of the `mnn`
/// feature) so the decision logic is unit-testable on the rectifier gate; the
/// `mnn`-gated executor consumes it. linux/android: the fd helpers use
/// `mmap`/`pwrite`.
#[cfg(any(target_os = "linux", target_os = "android"))]
pub mod mnn_io_plan;
#[cfg(feature = "mnn")]
pub mod mnn_session_pool;
#[cfg(feature = "mnn")]
pub mod mnnengine;
pub mod warp_engine;
pub use warp_engine::GpuWarpParams;

pub mod auto_profile;

#[cfg(feature = "mnn")]
pub mod dual_engine;
pub mod frame_rate;
#[cfg(test)]
pub mod gpu_probe;
pub mod pipeline_builder;
pub mod pipeline_builder_smart;
pub mod pipeline_config;

pub mod calibration;
pub mod demosaic;
pub mod deshake;
#[cfg(feature = "direct_vulkan")]
pub mod direct_vulkan;
#[cfg(feature = "direct_vulkan")]
pub mod direct_vulkan_plan;
#[cfg(feature = "direct_vulkan")]
pub mod direct_vulkan_sys;
pub mod eis;
pub mod format_convert;
pub mod genetic;
pub mod gpu_watchdog;
pub mod isp_ops;
pub mod r#match;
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

use log::info;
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

/// Initialize the ISP library — registers all built-in engines.
/// Safe to call multiple times.
///
/// Registers CPU, MNN (if `mnn` feature), and ONNX (if `ort` feature)
/// engines. After calling `init()`, use `engine::select_engine()` or
/// `engine::select_engine_by_name()` to get an engine instance.
pub fn init() {
    static INIT: Once = Once::new();
    INIT.call_once(|| {
        info!(
            "cam_isp::init — SIMD backend: {}",
            simd::selector::active_backend_name()
        );
        cpu::register_cpu_engine();
        #[cfg(feature = "direct_vulkan")]
        {
            direct_vulkan::DirectVulkanEngine::register_factories();
        }
        #[cfg(feature = "mnn")]
        {
            mnnengine::MnnEngine::register_factories();
        }
        #[cfg(feature = "ort")]
        {
            // OnnxEngine is available via engine selection
            // No explicit factory registration needed for ORT
        }
        blocks::register_builtin_blocks();
    });
}

// MNN FFI bindings (only compiled when `mnn` feature is enabled)
#[cfg(feature = "mnn")]
pub mod mnn_sys;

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

    #[test]
    fn test_init_registers_engines() {
        init();
        let engine = engine::select_engine();
        assert!(engine.is_some());
    }

    #[test]
    fn test_init_is_idempotent() {
        init();
        init(); // second call is a no-op via Once
        let e1 = engine::select_engine();
        let e2 = engine::select_engine();
        assert!(e1.is_some());
        assert!(e2.is_some());
    }
}
