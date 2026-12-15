//! The ABI between the core and a dynamically loaded ISP engine.
//!
//! Both sides are Rust built from this workspace, but a shared library has no
//! stable Rust ABI: only plain data crosses the boundary - pointers, integers
//! and `#[repr(C)]` structs - and the loader must refuse mismatched builds
//! rather than assume they agree.

use std::ffi::{c_char, c_void};

/// Raw parts of a `Box<dyn IspEngine>`.
///
/// The engine lives in the shared object, so the host rebuilds the trait
/// object from its data and vtable pointers instead of naming the type. Both
/// sides must be built by the same compiler from the same sources for the
/// vtable to line up; a version handshake is the loader's job.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct EngineBox {
    pub data: *mut c_void,
    pub vtable: *mut c_void,
}

/// Creates one engine instance. Called once per registered name.
pub type EngineFactory = unsafe extern "C" fn() -> EngineBox;

/// Registers a factory under `name` with `priority`.
///
/// `priority` follows `cam_isp::engine::EngineFactory`: higher is preferred
/// when an engine is selected by name or automatically.
pub type RegisterEngine =
    unsafe extern "C" fn(name: *const c_char, priority: i32, factory: EngineFactory);

/// The host services a loaded engine library may call.
#[repr(C)]
pub struct EngineHost {
    pub register: RegisterEngine,
}

/// Exported by an engine shared object to fill the host's registry.
///
/// Returns 0 on success, negative on a bad host table.
pub type RegisterEngines = unsafe extern "C" fn(host: *const EngineHost) -> i32;
