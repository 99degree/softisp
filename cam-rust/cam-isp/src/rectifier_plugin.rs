//! Runtime registry for the neural rectifier plugin.
//!
//! `libcam_rectifier.so` registers a factory through the C ABI in
//! [`cam_types::rectifier`]; this module holds the host registry and rebuilds
//! the trait object from its raw parts. The library is never unloaded, so the
//! stored factory pointer stays valid for the process lifetime.

use cam_types::rectifier::{RectifierBox, RectifierFactory, RectifierInference};
use std::ffi::{c_char, CStr};
use std::sync::{Mutex, OnceLock};

/// One plugin factory.
struct Registration {
    name: &'static str,
    priority: i32,
    factory: RectifierFactory,
}

fn registry() -> &'static Mutex<Vec<Registration>> {
    static REGISTRY: OnceLock<Mutex<Vec<Registration>>> = OnceLock::new();
    REGISTRY.get_or_init(|| Mutex::new(Vec::new()))
}

fn lock() -> std::sync::MutexGuard<'static, Vec<Registration>> {
    registry()
        .lock()
        .unwrap_or_else(|poisoned| poisoned.into_inner())
}

/// Registers a factory, replacing any earlier one with the same name.
pub fn register_factory(name: &'static str, priority: i32, factory: RectifierFactory) {
    let mut entries = lock();
    entries.retain(|entry| entry.name != name);
    entries.push(Registration {
        name,
        priority,
        factory,
    });
    // Highest priority first; stable for equal priorities (registration order).
    entries.sort_by_key(|entry| std::cmp::Reverse(entry.priority));
}

/// Whether a plugin registered a factory.
pub fn is_available() -> bool {
    !lock().is_empty()
}

/// Creates the highest-priority rectifier, if a plugin registered one.
pub fn create() -> Option<Box<dyn RectifierInference>> {
    let (name, factory) = {
        let entries = lock();
        let entry = entries.first()?;
        (entry.name, entry.factory)
    };
    instantiate(name, factory)
}

/// Creates the rectifier registered under the unloaded factory name.
///
/// Callers that load their own model immediately use this: the default
/// factory would load the pre-trained model only to have it replaced.
pub fn create_unloaded() -> Option<Box<dyn RectifierInference>> {
    let (name, factory) = {
        let entries = lock();
        let entry = entries
            .iter()
            .find(|entry| entry.name == cam_types::rectifier::RECTIFIER_UNLOADED_FACTORY)?;
        (entry.name, entry.factory)
    };
    instantiate(name, factory)
}

fn instantiate(
    name: &'static str,
    factory: RectifierFactory,
) -> Option<Box<dyn RectifierInference>> {
    // SAFETY: the factory lives in the loaded library, which stays mapped for
    // the process lifetime.
    let RectifierBox { data, vtable } = unsafe { factory() };
    if data.is_null() || vtable.is_null() {
        return None;
    }
    // SAFETY: the two halves came from `Box::into_raw` on the other side of
    // the same compiler and sources, so they reassemble into the same trait
    // object.
    let raw: *mut dyn RectifierInference = unsafe {
        std::mem::transmute::<[*mut std::ffi::c_void; 2], *mut dyn RectifierInference>([
            data, vtable,
        ])
    };
    log::debug!("rectifier plugin: created {name}");
    Some(unsafe { Box::from_raw(raw) })
}

/// Host callback: the plugin publishes its factory here.
unsafe extern "C" fn host_register(name: *const c_char, priority: i32, factory: RectifierFactory) {
    if name.is_null() {
        return;
    }
    let name = unsafe { CStr::from_ptr(name) }
        .to_string_lossy()
        .into_owned();
    log::info!("dynamic rectifier: {name} (priority {priority})");
    // The registry keeps a `&'static str`: leak the one name per plugin rather
    // than inventing a lifetime for a library that never unloads.
    let name: &'static str = Box::leak(name.into_boxed_str());
    register_factory(name, priority, factory);
}

/// The host table a rectifier library receives at registration.
///
/// `log` is supplied by the caller (the app forwards to its logger; tests use
/// a no-op) so this crate does not need a second logging implementation.
pub fn host_table(log: cam_types::dynamic::LogRecord) -> cam_types::rectifier::RectifierHost {
    cam_types::rectifier::RectifierHost {
        abi_revision: cam_types::rectifier::RECTIFIER_ABI_REVISION,
        register: host_register,
        log,
    }
}

#[cfg(test)]
pub(crate) mod test_support {
    use super::*;
    use cam_types::rectifier::{
        rectifier_box, RectifierMetadata, RectifierParams, RECTIFIER_FACTORY,
        RECTIFIER_UNLOADED_FACTORY,
    };
    use std::sync::Once;

    /// Registers a deterministic in-crate rectifier once per test binary.
    ///
    /// Unit tests must not need tract or the real model; the integration tests
    /// register the real plugin instead.
    pub(crate) fn register_mock() {
        static ONCE: Once = Once::new();
        ONCE.call_once(|| {
            unsafe extern "C" fn create_mock() -> RectifierBox {
                // SAFETY: the turbofish names the unsized trait object.
                unsafe { rectifier_box::<dyn RectifierInference>(Box::new(MockRectifier)) }
            }
            // The mock stands in for the real plugin, so it publishes the same
            // factory names: the default one and the unloaded one the neural
            // controller asks for before loading its own model.
            for name in ["mock", RECTIFIER_FACTORY, RECTIFIER_UNLOADED_FACTORY] {
                register_factory(name, 0, create_mock);
            }
        });
    }

    struct MockRectifier;

    impl RectifierInference for MockRectifier {
        fn has_model(&self) -> bool {
            true
        }

        unsafe fn load_model(&mut self, path: *const c_char) -> bool {
            if path.is_null() {
                return false;
            }
            let Ok(path) = (unsafe { CStr::from_ptr(path) }).to_str() else {
                return false;
            };
            // A real plugin fails on a missing model; the mock must too, or
            // `test_controller_load_model` (nonexistent path) becomes
            // order-dependent on this mock being registered.
            std::path::Path::new(path).exists()
        }

        unsafe fn load_model_bytes(&mut self, _bytes: *const u8, _len: usize) -> bool {
            true
        }

        fn optimize(&mut self, _metadata: &RectifierMetadata, out: &mut RectifierParams) -> i32 {
            *out = RectifierParams {
                wb_gains: [1.2, 1.0, 0.9],
                zoom_factor: 1.1,
                ..RectifierParams::default()
            };
            0
        }
    }
}
