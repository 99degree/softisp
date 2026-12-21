//! The C ABI a host uses to load this engine from a shared object.
//!
//! The host `dlopen`s the library, resolves [`softisp_mnn_register`] and hands
//! it a table of callbacks. The engine pushes its factories into that table
//! instead of the host linking them: each shared object has its own copy of
//! cam-isp's registry statics, so reading the library's registry would see an
//! empty one.
//!
//! Only the trait object crosses back, as raw data/vtable parts
//! ([`EngineBox`]); the host rebuilds it with the same compiler and sources,
//! which is what makes the vtable line up.

use crate::engine::{MnnBackend, MnnEngine};
use cam_isp::engine::IspEngine;
use cam_types::dynamic::{
    abi_revision_matches, engine_box, EngineBox, EngineCapabilities, EngineHost,
    ENGINE_ABI_REVISION,
};

unsafe extern "C" fn create_mnn() -> EngineBox {
    unsafe { engine_box::<dyn IspEngine>(Box::new(MnnEngine::new(MnnBackend::Vulkan))) }
}

/// Register this library's engines with the host registry.
///
/// # Safety
///
/// `host` must point at a valid [`EngineHost`] whose callbacks stay live for
/// the process lifetime (the host keeps the loaded library resident).
#[no_mangle]
pub unsafe extern "C" fn softisp_mnn_register(host: *const EngineHost) -> i32 {
    let Some(host) = host.as_ref() else {
        return -1;
    };
    if !abi_revision_matches(host.abi_revision, ENGINE_ABI_REVISION) {
        return -1;
    }
    // This shared object has its own `log` facade: route its records to the
    // host logger, or every log call in this library is dropped.
    cam_types::dynamic::install_host_logger(host.log);
    // The Vulkan backend has to be registered with the MNN runtime before any
    // session is created. The runtime lives in libMNN_Vulkan.so (preloaded by
    // the shim), so this registration is shared; it is a no-op if it already
    // happened.
    unsafe { crate::sys::ensure_mnn_vulkan_registered() };
    let register = host.register;
    let priority = MnnBackend::Vulkan.priority();
    // Two factories, like the linked path: the app's dual-GPU ping-pong wants
    // independent engines selectable as `mnn_vulkan_a` / `mnn_vulkan_b`.
    register(
        c"mnn_vulkan_a".as_ptr(),
        priority,
        EngineCapabilities::image(),
        create_mnn,
    );
    register(
        c"mnn_vulkan_b".as_ptr(),
        priority,
        EngineCapabilities::image(),
        create_mnn,
    );
    0
}
