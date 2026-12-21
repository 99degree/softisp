//! The C ABI a host uses to load this engine from a shared object.
//!
//! The host `dlopen`s the library, resolves [`softisp_tract_register`] and
//! hands it a table of callbacks. The engine pushes its factory into that
//! table instead of the host linking it: each shared object has its own copy
//! of cam-isp's registry statics, so reading the library's registry would see
//! an empty one.
//!
//! Only the trait object crosses back, as raw data/vtable parts
//! ([`EngineBox`]); the host rebuilds it with the same compiler and sources,
//! which is what makes the vtable line up.

use cam_isp::contracts::IspEngine;
use cam_types::dynamic::{
    abi_revision_matches, engine_box, EngineBox, EngineCapabilities, EngineHost,
    ENGINE_ABI_REVISION,
};

use crate::engine::{TractEngine, TRACT_PRIORITY};

unsafe extern "C" fn create_tract() -> EngineBox {
    unsafe { engine_box::<dyn IspEngine>(Box::new(TractEngine::new())) }
}

/// Register this library's engine with the host registry.
///
/// # Safety
///
/// `host` must point at a valid [`EngineHost`] whose callbacks stay live for
/// the process lifetime (the host keeps the loaded library resident).
#[no_mangle]
pub unsafe extern "C" fn softisp_tract_register(host: *const EngineHost) -> i32 {
    let Some(host) = host.as_ref() else {
        return -1;
    };
    if !abi_revision_matches(host.abi_revision, ENGINE_ABI_REVISION) {
        return -1;
    }
    // This shared object has its own `log` facade: route its records to the
    // host logger, or every log call in this library is dropped.
    cam_types::dynamic::install_host_logger(host.log);
    (host.register)(
        c"tract".as_ptr(),
        TRACT_PRIORITY,
        EngineCapabilities::image(),
        create_tract,
    );
    0
}
