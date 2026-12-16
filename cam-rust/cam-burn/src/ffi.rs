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

use cam_isp::engine::IspEngine;
use cam_types::dynamic::{EngineBox, EngineHost};

use crate::engine::{BurnBackend, BurnEngine};

/// Turn a trait object into the raw parts the host rebuilds it from.
fn engine_box(engine: Box<dyn IspEngine>) -> EngineBox {
    let raw = Box::into_raw(engine);
    // A trait object is a (data, vtable) pair. The host reassembles the same
    // pair with `Box::from_raw`, so both halves must travel verbatim.
    let [data, vtable] =
        unsafe { std::mem::transmute::<*mut dyn IspEngine, [*mut core::ffi::c_void; 2]>(raw) };
    EngineBox { data, vtable }
}

#[cfg(feature = "wgpu")]
unsafe extern "C" fn create_wgpu() -> EngineBox {
    engine_box(Box::new(BurnEngine::new(BurnBackend::Wgpu)))
}

#[cfg(all(feature = "vulkan", not(feature = "wgpu")))]
unsafe extern "C" fn create_vulkan() -> EngineBox {
    engine_box(Box::new(BurnEngine::new(BurnBackend::Vulkan)))
}

unsafe extern "C" fn create_cpu() -> EngineBox {
    engine_box(Box::new(BurnEngine::new(BurnBackend::Cpu)))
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
        create_wgpu,
    );
    #[cfg(all(feature = "vulkan", not(feature = "wgpu")))]
    register(
        c"burn_vulkan".as_ptr(),
        crate::engine::BURN_PRIORITY,
        create_vulkan,
    );
    register(
        c"burn_cpu".as_ptr(),
        crate::engine::BURN_PRIORITY,
        create_cpu,
    );
    0
}
