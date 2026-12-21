//! The C ABI a host uses to load this engine from a shared object.
//!
//! The host `dlopen`s the library, resolves [`softisp_burn_register`] and
//! hands it a table of callbacks. The engine pushes its factories into that
//! table instead of the host linking them: each shared object has its own
//! copy of cam-isp's registry statics, so reading the library's registry
//! would see an empty one.
//!
//! Only the trait object crosses back, as raw data/vtable parts
//! ([`EngineBox`]); the host rebuilds it with the same compiler and sources,
//! which is what makes the vtable line up.

use cam_isp::contracts::IspEngine;
use cam_types::dynamic::{
    abi_revision_matches, engine_box, EngineBox, EngineCapabilities, EngineHost,
    ENGINE_ABI_REVISION,
};

use crate::engine::{BurnBackend, BurnEngine};

#[cfg(feature = "wgpu")]
unsafe extern "C" fn create_wgpu() -> EngineBox {
    unsafe { engine_box::<dyn IspEngine>(Box::new(BurnEngine::new(BurnBackend::Wgpu))) }
}

#[cfg(all(feature = "vulkan", not(feature = "wgpu")))]
unsafe extern "C" fn create_vulkan() -> EngineBox {
    unsafe { engine_box::<dyn IspEngine>(Box::new(BurnEngine::new(BurnBackend::Vulkan))) }
}

unsafe extern "C" fn create_cpu() -> EngineBox {
    unsafe { engine_box::<dyn IspEngine>(Box::new(BurnEngine::new(BurnBackend::Cpu))) }
}

/// Register this library's engines with the host registry.
///
/// # Safety
///
/// `host` must point at a valid [`EngineHost`] whose callbacks stay live for
/// the process lifetime (the host keeps the loaded library resident).
#[no_mangle]
pub unsafe extern "C" fn softisp_burn_register(host: *const EngineHost) -> i32 {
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
    // GPU variants first: equal priorities are ordered by registration, and
    // the CPU variant must only win when no GPU backend is registered.
    #[cfg(feature = "wgpu")]
    register(
        c"burn_wgpu".as_ptr(),
        crate::engine::BURN_PRIORITY,
        EngineCapabilities::image(),
        create_wgpu,
    );
    #[cfg(all(feature = "vulkan", not(feature = "wgpu")))]
    register(
        c"burn_vulkan".as_ptr(),
        crate::engine::BURN_PRIORITY,
        EngineCapabilities::image(),
        create_vulkan,
    );
    register(
        c"burn_cpu".as_ptr(),
        crate::engine::BURN_PRIORITY,
        EngineCapabilities::image(),
        create_cpu,
    );
    0
}
