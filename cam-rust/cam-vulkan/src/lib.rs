//! Direct Vulkan inference engine for the SoftISP pipeline.
//!
//! `DirectVulkanEngine` and its FFI live here. The crate is built both as an
//! rlib (for static linking, e.g. the anw test build) and as a cdylib
//! (`libcam_vulkan.so`) that a host dlopens and registers through the dynamic
//! engine ABI in [`ffi`]. The engine implements `cam_isp::engine::IspEngine`
//! and consumes cam-isp's contract surface exclusively through
//! `cam_isp::contracts`.

// FFI glue mirrors cam-isp's own allowances: the C ABI wrappers take raw
// pointers from the host, and the ISP entry points need every parameter.
#![allow(clippy::not_unsafe_ptr_arg_deref)]
#![allow(clippy::too_many_arguments)]

pub mod engine;
pub mod ffi;
pub mod plan;
pub mod sys;

/// Register this crate's engines with a static registry.
///
/// Mirrors `cam_mnn::register()`: calls `DirectVulkanEngine::register_factories()`
/// so a static-link build can register `direct_vulkan_a`/`direct_vulkan_b`
/// without dlopen. The dynamic (`dlopen`) path uses [`ffi::softisp_vulkan_register`]
/// instead; both register the same names and priorities.
pub fn register() {
    engine::DirectVulkanEngine::register_factories();
}
