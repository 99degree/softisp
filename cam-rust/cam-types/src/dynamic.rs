//! The ABI between the core and a dynamically loaded ISP engine.
//!
//! Both sides are Rust built from this workspace, but a shared library has no
//! stable Rust ABI: only plain data crosses the boundary - pointers, integers
//! and `#[repr(C)]` structs - and the loader must refuse mismatched builds
//! rather than assume they agree.

use std::ffi::{c_char, c_void};
use std::sync::atomic::{AtomicPtr, Ordering};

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

/// Splits a boxed trait object into its `(data, vtable)` raw parts.
///
/// Every plugin crosses the boundary as a trait object it cannot name on the
/// other side, so a plugin family's box delegates here and only differs in
/// its repr-C wrapper. A trait object is a (data, vtable) pair; both halves
/// must travel verbatim, and the host reassembles them with `Box::from_raw`.
///
/// The split is spelled with [`std::mem::transmute_copy`] rather than
/// [`std::mem::transmute`] because `transmute` cannot prove that `*mut T` is
/// two words wide for a generic `T: ?Sized` (E0512, "dependently-sized
/// types"); for the unsized trait objects this is used with, the two forms
/// move the same bits. `transmute_copy` also leaves `raw` intact, which is
/// what lets the `debug_assert_eq!` guard below run before the cast.
///
/// # Safety
///
/// `T` must be an unsized trait object (e.g. `dyn IspEngine`) - the turbofish
/// at every call site is mandatory: passing a `Box` of a sized type leaves the
/// vtable half uninitialized (garbage the host would call through). The halves
/// are only valid when reassembled by a host built by the same compiler from
/// the same sources.
pub unsafe fn trait_object_box<T: ?Sized>(object: Box<T>) -> (*mut c_void, *mut c_void) {
    debug_assert_eq!(
        std::mem::size_of::<*mut T>(),
        std::mem::size_of::<[*mut c_void; 2]>(),
        "trait_object_box needs an unsized trait object (turbofish, e.g. `dyn IspEngine`)"
    );
    let raw = Box::into_raw(object);
    let [data, vtable] = unsafe { std::mem::transmute_copy::<*mut T, [*mut c_void; 2]>(&raw) };
    (data, vtable)
}

/// Rebuilds a boxed trait object from the raw parts [`trait_object_box`] split.
///
/// The inverse of the split, used by every host that receives a plugin's
/// `(data, vtable)` pair: the trait object cannot be named in the plugin's
/// shared object, so the host reassembles the `Box<T>` from its two words
/// instead. The cast is [`std::mem::transmute_copy`] for the same reason as in
/// [`trait_object_box`]: `transmute` cannot prove that `*mut T` is two words
/// wide for a generic `T: ?Sized` (E0512, "dependently-sized types").
///
/// # Safety
///
/// `T` must be the unsized trait object the halves were split from (e.g.
/// `dyn IspEngine`) - the turbofish at every call site is mandatory. `data`
/// and `vtable` must come from `Box::into_raw` of a `Box<T>` (normally via
/// [`trait_object_box`]) in a library built by the same compiler from the same
/// sources: the returned `Box` will drop the value and call through the
/// vtable, so arbitrary or mismatched pointers are undefined behaviour.
pub unsafe fn trait_object_from_box<T: ?Sized>(data: *mut c_void, vtable: *mut c_void) -> Box<T> {
    debug_assert_eq!(
        std::mem::size_of::<*mut T>(),
        std::mem::size_of::<[*mut c_void; 2]>(),
        "trait_object_from_box needs an unsized trait object (turbofish, e.g. `dyn IspEngine`)"
    );
    let raw: *mut T =
        unsafe { std::mem::transmute_copy::<[*mut c_void; 2], *mut T>(&[data, vtable]) };
    unsafe { Box::from_raw(raw) }
}

/// Splits a boxed engine into the raw parts the host rebuilds it from.
///
/// The engine lives in the shared object, so the host rebuilds the trait
/// object from its data and vtable pointers instead of naming the type (see
/// [`EngineBox`]). Thin wrapper over [`trait_object_box`], which carries the
/// unsafe reasoning.
///
/// # Safety
///
/// `T` must be an unsized trait object (e.g. `dyn IspEngine`) - the
/// `::<dyn IspEngine>` turbofish at every call site is mandatory. The halves
/// are only valid when reassembled by a host built by the same compiler from
/// the same sources (see [`EngineBox`]).
pub unsafe fn engine_box<T: ?Sized>(engine: Box<T>) -> EngineBox {
    let (data, vtable) = unsafe { trait_object_box(engine) };
    EngineBox { data, vtable }
}

/// What an engine does with a frame, declared when it registers.
///
/// The ISP has two directions: image engines turn the controller's
/// coefficients into pixels and statistics (metadata -> stats), while the
/// neural rectifier turns statistics into the next frame's coefficients
/// (stats -> metadata). Selection has to tell them apart: the rectifier
/// registers with a high priority, so an unfiltered automatic selection would
/// pick it as the image engine.
///
/// This is registry data, not a query: it crosses the shared-library ABI with
/// the factory, so selection can filter engines without constructing them
/// (constructing a GPU engine may initialize its device).
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EngineCapabilities {
    /// Whether the engine fills the frame with processed pixels.
    pub processes_frames: bool,
    /// Whether the engine reads frame statistics as its input.
    pub extracts_stats: bool,
    /// Whether the engine consumes the controller's ISP coefficients.
    pub applies_coefficients: bool,
}

impl EngineCapabilities {
    /// A normal ISP engine: processes frames and applies the controller's
    /// coefficients.
    pub const fn image() -> Self {
        Self {
            processes_frames: true,
            extracts_stats: false,
            applies_coefficients: true,
        }
    }

    /// Whether `self` provides everything `required` asks for.
    pub const fn satisfies(self, required: Self) -> bool {
        (!required.processes_frames || self.processes_frames)
            && (!required.extracts_stats || self.extracts_stats)
            && (!required.applies_coefficients || self.applies_coefficients)
    }
}

impl Default for EngineCapabilities {
    fn default() -> Self {
        Self::image()
    }
}

/// Creates one plugin instance. Called once per registered name.
pub type PluginFactory<Boxed> = unsafe extern "C" fn() -> Boxed;

/// Exported by a plugin shared object to fill the host's registry.
///
/// Returns 0 on success, negative on a bad host table.
pub type RegisterPlugins<Host> = unsafe extern "C" fn(host: *const Host) -> i32;

/// Creates one engine instance. Called once per registered name.
pub type EngineFactory = PluginFactory<EngineBox>;

/// Registers a factory under `name` with `priority` and its static
/// capabilities.
///
/// `priority` follows `cam_isp::engine::EngineFactory`: higher is preferred
/// when an engine is selected by name or automatically. `capabilities` lets
/// the host filter engines without calling `factory` (which would construct
/// the engine, and may initialize a GPU device).
pub type RegisterEngine = unsafe extern "C" fn(
    name: *const c_char,
    priority: i32,
    capabilities: EngineCapabilities,
    factory: EngineFactory,
);

/// The host services a loaded plugin library may call.
///
/// `Register` is the plugin family's registration callback. The revision is
/// first: a plugin checks it before touching any callback.
#[repr(C)]
pub struct PluginHost<Register> {
    /// Must equal the plugin family's ABI revision; checked first.
    pub abi_revision: u32,
    pub register: Register,
    pub log: LogRecord,
}

/// The host services a loaded engine library may call.
pub type EngineHost = PluginHost<RegisterEngine>;

/// Revision of the engine host/plugin ABI.
///
/// Bumped whenever [`EngineHost`], the crossing types or the `IspEngine`
/// trait layout change incompatibly; an engine library refuses a host table
/// from another revision. Every engine `.so` and the core must be rebuilt
/// together when this changes.
///
/// Revision 2 added the capability query and the model-loading hooks to
/// `IspEngine` (the neural rectifier registers as an engine), so the vtable
/// layout changed and every engine shared object must be rebuilt with it.
/// Revision 3 added `process_with_metadata`, the statistics carrier of the
/// neural-controller adapter - one more vtable slot, so the same rebuild
/// applies.
/// Revision 4 added [`EngineCapabilities`] to the registration callback, so
/// the host can filter engines by what they declare instead of constructing
/// each one just to query it.
/// Revision 5 added `IspEngine::as_ahb` (the AHB I/O capability trait), one
/// more vtable slot, so every engine shared object must be rebuilt with it.
/// Revision 6 added the defaulted `AhbEngine::output_extent` slot, which
/// changes that trait's vtable layout across the shared-object boundary.
/// Revision 7 replaced `GpuEngine`'s raw-pointer handoff (wgpu handles,
/// buffer views and display tensors) with data-only AHB staging calls, so
/// every engine shared object must be rebuilt with it.
/// Revision 8 added `IspEngine::build_from(ChainRequest)` — a plain-data
/// replacement for `build` that does not cross `Box<dyn IspBlock>` trait
/// objects over the shared-object boundary. Every engine shared object must
/// be rebuilt with it.
/// Revision 9 changed the deferred-pack flush contract: both
/// `IspEngine::flush_pending_display` and `GpuEngine::flush_pending_display`
/// now return whether every pack wait completed in bound (a `false` frame is
/// not presentable), and the never-wired `GpuEngine::display_completion` slot
/// was retired. Every engine shared object must be rebuilt with it.
pub const ENGINE_ABI_REVISION: u32 = 9;

/// Forwards one log record from a loaded engine library to the host logger.
///
/// `level` is 1 error, 2 warn, 3 info, 4 debug, 5 trace; `target` and
/// `message` are NUL-terminated C strings valid only for the call.
pub type LogRecord =
    unsafe extern "C" fn(level: i32, target: *const c_char, message: *const c_char);

/// Routes this shared object's log records to the host logger.
///
/// Every shared object links its own copy of the `log` facade, so a logger
/// installed by the core is invisible here. An engine library calls this once
/// from its registration entry point - otherwise all of its log calls are
/// dropped.
pub fn install_host_logger(host: LogRecord) {
    HOST_LOG.store(host as *mut (), Ordering::Relaxed);
    let _ = log::set_logger(&HOST_LOGGER);
    log::set_max_level(log::LevelFilter::Info);
}

static HOST_LOG: AtomicPtr<()> = AtomicPtr::new(std::ptr::null_mut());

static HOST_LOGGER: HostLogger = HostLogger;

struct HostLogger;

impl log::Log for HostLogger {
    fn enabled(&self, _metadata: &log::Metadata) -> bool {
        true
    }

    fn log(&self, record: &log::Record) {
        let pointer = HOST_LOG.load(Ordering::Relaxed);
        if pointer.is_null() {
            return;
        }
        // SAFETY: `install_host_logger` stored a `LogRecord` there, and the
        // host keeps it callable for the process lifetime.
        let host: LogRecord = unsafe { std::mem::transmute(pointer) };
        let (Ok(target), Ok(message)) = (
            std::ffi::CString::new(record.target()),
            std::ffi::CString::new(format!("{}", record.args())),
        ) else {
            return;
        };
        let level = match record.level() {
            log::Level::Error => 1,
            log::Level::Warn => 2,
            log::Level::Info => 3,
            log::Level::Debug => 4,
            log::Level::Trace => 5,
        };
        unsafe { host(level, target.as_ptr(), message.as_ptr()) };
    }

    fn flush(&self) {}
}

/// Exported by an engine shared object to fill the host's registry.
///
/// Returns 0 on success, negative on a bad host table.
pub type RegisterEngines = RegisterPlugins<EngineHost>;

/// Whether the host table's ABI revision matches the plugin's.
///
/// Every plugin carries a revision it was built with (`ENGINE_ABI_REVISION`
/// for engine plugins) and must fail closed when the host's table comes from
/// another revision. The comparison is trivial, but keeping it here gives all
/// plugins one convention and one place to extend if the handshake ever grows
/// beyond equality.
pub fn abi_revision_matches(found: u32, expected: u32) -> bool {
    found == expected
}

#[cfg(test)]
mod tests {
    use super::*;

    trait DynThing {
        fn name(&self) -> &str;
    }

    struct Thing;

    impl DynThing for Thing {
        fn name(&self) -> &str {
            "thing"
        }
    }

    /// The split must be the exact inverse of the host's reassembly
    /// (`anw/src/engine_loader.rs`): the two words travel as (data, vtable)
    /// and rebuild the same trait object.
    #[test]
    fn engine_box_round_trips_through_the_halves() {
        let half = unsafe { engine_box::<dyn DynThing>(Box::new(Thing)) };
        assert!(!half.data.is_null());
        assert!(!half.vtable.is_null());
        // SAFETY: the halves came from `Box::into_raw` on a `dyn DynThing`
        // box above, so they reassemble into the same trait object.
        unsafe {
            let raw: *mut dyn DynThing = std::mem::transmute([half.data, half.vtable]);
            assert_eq!(Box::from_raw(raw).name(), "thing");
        }
    }

    #[test]
    fn abi_revision_must_match_exactly() {
        assert!(abi_revision_matches(1, 1));
        assert!(!abi_revision_matches(1, 2));
    }

    /// The rebuild helper is the exact inverse of the split.
    #[test]
    fn trait_object_round_trips_through_from_box() {
        let (data, vtable) = unsafe { trait_object_box::<dyn DynThing>(Box::new(Thing)) };
        // SAFETY: the halves came from the split above.
        let object = unsafe { trait_object_from_box::<dyn DynThing>(data, vtable) };
        assert_eq!(object.name(), "thing");
    }
}
