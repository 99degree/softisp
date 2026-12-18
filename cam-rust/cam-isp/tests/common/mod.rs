//! Shared setup for integration tests that need the rectifier plugin.
#![allow(dead_code)]

use std::ffi::{c_char, CStr};
use std::sync::Once;

use cam_isp::engine::{register_engine, EngineFactory as HostFactory, IspEngine};
use cam_types::dynamic::{
    trait_object_from_box, EngineBox, EngineFactory, EngineHost, LogRecord, ENGINE_ABI_REVISION,
};

/// Discards the plugin's log records; the test output is already noisy.
unsafe extern "C" fn discard_log(_level: i32, _target: *const c_char, _message: *const c_char) {}

/// Host callback for the engine registry.
///
/// Rebuilds the trait object from the plugin's raw parts and registers it,
/// mirroring `anw/src/engine_loader.rs`'s `host_register`.
unsafe extern "C" fn register_engine_factory(
    name: *const c_char,
    priority: i32,
    factory: EngineFactory,
) {
    if name.is_null() {
        return;
    }
    let name = unsafe { CStr::from_ptr(name) }
        .to_string_lossy()
        .into_owned();
    // The registry keeps a `&'static str`: leak the one name per engine, as
    // the runtime loader does for a library that never unloads.
    let name: &'static str = Box::leak(name.into_boxed_str());
    register_engine(HostFactory {
        name,
        priority,
        create_fn: Box::new(move || {
            // SAFETY: the factory lives in the linked plugin, which stays
            // mapped for the process lifetime.
            let EngineBox { data, vtable } = unsafe { factory() };
            // SAFETY: both halves came from the same compiler and sources.
            unsafe { trait_object_from_box::<dyn IspEngine>(data, vtable) }
        }),
    });
}

/// Registers the real rectifier plugin's legacy controller factories.
///
/// The registry is process-global; registration is idempotent by name, and
/// `Once` keeps concurrent tests from racing on it.
pub fn register_rectifier() {
    static ONCE: Once = Once::new();
    ONCE.call_once(|| {
        let host = cam_isp::rectifier_plugin::host_table(discard_log as LogRecord);
        // SAFETY: the host table outlives the call and the rlib stays linked
        // into the test binary for the process lifetime.
        let rc = unsafe { cam_rectifier::softisp_rectifier_register_legacy(&host) };
        assert_eq!(rc, 0, "rectifier plugin registration failed");
    });
}

/// Registers the rectifier as an `IspEngine` in the engine registry.
pub fn register_rectifier_engine() {
    static ONCE: Once = Once::new();
    ONCE.call_once(|| {
        let host = EngineHost {
            abi_revision: ENGINE_ABI_REVISION,
            register: register_engine_factory,
            log: discard_log as LogRecord,
        };
        // SAFETY: the host table outlives the call and the rlib stays linked
        // into the test binary for the process lifetime.
        let rc = unsafe { cam_rectifier::softisp_rectifier_register(&host) };
        assert_eq!(rc, 0, "rectifier engine registration failed");
    });
}
