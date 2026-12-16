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

use cam_isp::engine::IspEngine;
use cam_isp::mnnengine::{MnnBackend, MnnEngine};
use cam_types::dynamic::{EngineBox, EngineHost};

/// Turn a trait object into the raw parts the host rebuilds it from.
fn engine_box(engine: Box<dyn IspEngine>) -> EngineBox {
    let raw = Box::into_raw(engine);
    // A trait object is a (data, vtable) pair. The host reassembles the same
    // pair with `Box::from_raw`, so both halves must travel verbatim.
    let [data, vtable] =
        unsafe { std::mem::transmute::<*mut dyn IspEngine, [*mut core::ffi::c_void; 2]>(raw) };
    EngineBox { data, vtable }
}

unsafe extern "C" fn create_mnn() -> EngineBox {
    engine_box(Box::new(MnnEngine::new(MnnBackend::Vulkan)))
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
    // This shared object has its own `log` facade: route its records to the
    // host logger, or every log call in this library is dropped.
    cam_types::dynamic::install_host_logger(host.log);
    // The Vulkan backend has to be registered with the MNN runtime before any
    // session is created. The runtime lives in libMNN_Vulkan.so (preloaded by
    // the shim), so this registration is shared; it is a no-op if it already
    // happened.
    unsafe { cam_isp::mnn_sys::ensure_mnn_vulkan_registered() };
    let register = host.register;
    let priority = MnnBackend::Vulkan.priority();
    // Two factories, like the linked path: the app's dual-GPU ping-pong wants
    // independent engines selectable as `mnn_vulkan_a` / `mnn_vulkan_b`.
    register(c"mnn_vulkan_a".as_ptr(), priority, create_mnn);
    register(c"mnn_vulkan_b".as_ptr(), priority, create_mnn);
    0
}
