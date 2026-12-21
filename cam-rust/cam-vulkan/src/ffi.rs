//! The C ABI a host uses to load this engine from a shared object.
//!
//! The host `dlopen`s the library, resolves [`softisp_vulkan_register`] and
//! hands it a table of callbacks. The engine pushes its factories into that
//! table instead of the host linking them: each shared object has its own
//! copy of cam-isp's registry statics, so reading the library's registry
//! would see an empty one.
//!
//! Only the trait objects cross back, as raw data/vtable parts
//! ([`EngineBox`]); the host rebuilds them with the same compiler and
//! sources, which is what makes the vtable line up.

use crate::engine::DirectVulkanEngine;
use cam_isp::engine::IspEngine;
use cam_types::dynamic::{
    abi_revision_matches, engine_box, EngineBox, EngineCapabilities, EngineHost,
    ENGINE_ABI_REVISION,
};

unsafe extern "C" fn create_vulkan_a() -> EngineBox {
    unsafe { engine_box::<dyn IspEngine>(Box::new(DirectVulkanEngine::new())) }
}

unsafe extern "C" fn create_vulkan_b() -> EngineBox {
    unsafe { engine_box::<dyn IspEngine>(Box::new(DirectVulkanEngine::new())) }
}

/// Register this library's engines with the host registry.
///
/// # Safety
///
/// `host` must point at a valid [`EngineHost`] whose callbacks stay live for
/// the process lifetime (the host keeps the loaded library resident).
#[no_mangle]
pub unsafe extern "C" fn softisp_vulkan_register(host: *const EngineHost) -> i32 {
    let Some(host) = host.as_ref() else {
        return -1;
    };
    if !abi_revision_matches(host.abi_revision, ENGINE_ABI_REVISION) {
        return -1;
    }
    // This shared object has its own `log` facade: route its records to the
    // host logger, or every log call in this library is dropped.
    cam_types::dynamic::install_host_logger(host.log);
    let register = host.register;
    // Same names and priorities as `DirectVulkanEngine::register_factories`.
    // The engine reports priority 0, so only an explicit selection uses it.
    register(
        c"direct_vulkan_a".as_ptr(),
        98,
        EngineCapabilities::image(),
        create_vulkan_a,
    );
    register(
        c"direct_vulkan_b".as_ptr(),
        97,
        EngineCapabilities::image(),
        create_vulkan_b,
    );
    0
}
