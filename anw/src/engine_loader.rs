//! Load the ISP engines from their own shared objects.
//!
//! Each engine crate (`cam-burn`, `cam-tract`, ...) is built as a cdylib so its
//! inference stack (Burn/wgpu/cubecl, tract, ...) compiles once and can be
//! replaced without relinking the core. A library pushes its factories into the
//! host registry through the C ABI in [`cam_types::dynamic`]: each shared
//! object has its own copy of cam-isp's registry statics, so the host cannot
//! read them from the library.
//!
//! Only plain data crosses: an engine comes back as the raw parts of
//! `Box<dyn IspEngine>` and is rebuilt here. That is sound only while both
//! artifacts are built by the same compiler from the same sources, which the
//! one-workspace build guarantees and a version handshake would have to
//! enforce across independent builds.

#[cfg(feature = "burn-dynamic")]
use std::ffi::{c_char, c_void, CStr, CString};
#[cfg(feature = "burn-dynamic")]
use std::path::Path;
#[cfg(feature = "burn-dynamic")]
use std::sync::OnceLock;

#[cfg(feature = "burn-dynamic")]
use cam_isp::engine::{register_engine, EngineFactory as HostFactory, IspEngine};
#[cfg(feature = "burn-dynamic")]
use cam_types::dynamic::{
    trait_object_from_box, EngineBox, EngineFactory, EngineHost, RegisterEngines,
    ENGINE_ABI_REVISION,
};
#[cfg(feature = "burn-dynamic")]
use cam_types::rectifier::RegisterRectifiers;

/// Engine libraries loaded at startup, each with the registration entry point
/// it exports.
///
/// The names are what the shim stages (memfd) and preloads from the public
/// directory, the same treatment the core itself gets: `libsoftisp.so` is
/// staged by the shim, and so are these libraries. Loading by name finds the
/// preloaded copies.
#[cfg(feature = "burn-dynamic")]
const ENGINE_LIBRARIES: &[(&str, &str)] = &[
    ("libcam_burn.so", "softisp_burn_register"),
    ("libcam_tract.so", "softisp_tract_register"),
    ("libcam_mnn.so", "softisp_mnn_register"),
    ("libcam_cpu.so", "softisp_cpu_register"),
    ("libcam_vulkan.so", "softisp_vulkan_register"),
    // The neural controller is an engine too: it registers in the same
    // registry so the controller facade can resolve it by name.
    ("libcam_rectifier.so", "softisp_rectifier_register"),
];

/// The neural controller's legacy registration entry point.
///
/// Loaded after the engines so a controller created once the pipeline starts
/// finds it. Missing is a warning: the controller falls back to the rule-based
/// analyzer. Kept until the neural controller moves onto the engine registry
/// (`docs/architecture/RECTIFIER_ENGINE_UNIFICATION.md` phase 3).
#[cfg(feature = "burn-dynamic")]
const RECTIFIER_LIBRARY: (&str, &str) =
    ("libcam_rectifier.so", "softisp_rectifier_register_legacy");

/// A loaded engine library.
///
/// Kept mapped for the process lifetime: the trait objects it created point
/// into its code, so it is never `dlclose`d.
#[cfg(feature = "burn-dynamic")]
struct Library {
    /// The `dlopen` handle. Never read: holding it is the point, it keeps the
    /// library mapped for the process lifetime.
    #[allow(dead_code)]
    handle: *mut c_void,
}

// SAFETY: `dlopen` handles are process-wide and safe to use from any thread;
// these are only ever stored, never closed.
#[cfg(feature = "burn-dynamic")]
unsafe impl Send for Library {}
#[cfg(feature = "burn-dynamic")]
unsafe impl Sync for Library {}

#[cfg(feature = "burn-dynamic")]
static LOADED: OnceLock<Vec<Library>> = OnceLock::new();

/// `dlopen` a library by name.
#[cfg(feature = "burn-dynamic")]
fn dlopen_path(path: &Path) -> Result<*mut c_void, String> {
    let cpath = CString::new(path.as_os_str().as_encoded_bytes())
        .map_err(|_| "engine library path contains a NUL".to_string())?;
    let handle = unsafe { libc::dlopen(cpath.as_ptr(), libc::RTLD_NOW | libc::RTLD_LOCAL) };
    if handle.is_null() {
        let error = unsafe {
            let message = libc::dlerror();
            if message.is_null() {
                "unknown dlopen error".to_string()
            } else {
                CStr::from_ptr(message).to_string_lossy().into_owned()
            }
        };
        return Err(format!("dlopen {}: {error}", path.display()));
    }
    Ok(handle)
}

/// Log the git changeset a loaded library was built from.
///
/// Every library links cam-types, which exports the NUL-padded
/// `SOFTISP_GIT_REV` stamp. A missing symbol only means the library predates
/// the stamp, so it is a debug note, never fatal.
#[cfg(feature = "burn-dynamic")]
fn log_library_rev(handle: *mut c_void, name: &str) {
    let Ok(symbol) = CString::new("SOFTISP_GIT_REV") else {
        return;
    };
    let stamp = unsafe { libc::dlsym(handle, symbol.as_ptr()) } as *const c_char;
    if stamp.is_null() {
        log::debug!("engine library {name}: no git rev stamp");
        return;
    }
    // SAFETY: the stamp is a NUL-terminated static array inside the mapped
    // library, which stays loaded for the process lifetime.
    let rev = unsafe { CStr::from_ptr(stamp) }.to_string_lossy();
    log::info!("engine library {name}: rev {rev}");
}

/// Host callback the engine libraries use to publish their factories.
#[cfg(feature = "burn-dynamic")]
unsafe extern "C" fn host_register(name: *const c_char, priority: i32, factory: EngineFactory) {
    if name.is_null() {
        return;
    }
    let name = unsafe { CStr::from_ptr(name) }
        .to_string_lossy()
        .into_owned();
    log::info!("dynamic engine: {name} (priority {priority})");
    // The registry keeps a `&'static str`: leak the one name per engine rather
    // than inventing a lifetime for a library that never unloads.
    let name: &'static str = Box::leak(name.into_boxed_str());
    register_engine(HostFactory {
        name,
        priority,
        create_fn: Box::new(move || {
            // SAFETY: the factory lives in the loaded library, which stays
            // mapped for the process lifetime.
            let EngineBox { data, vtable } = unsafe { factory() };
            // SAFETY: the two halves came from `Box::into_raw` on the other
            // side of the same compiler and sources, so they reassemble into
            // the same trait object.
            unsafe { trait_object_from_box::<dyn IspEngine>(data, vtable) }
        }),
    });
}

/// Forwards a loaded library's log records into the core logger.
///
/// Each shared object links its own copy of the `log` facade, so the library
/// cannot see the logger installed here; it sends records back through this
/// callback instead.
#[cfg(feature = "burn-dynamic")]
unsafe extern "C" fn host_log(level: i32, target: *const c_char, message: *const c_char) {
    let target = if target.is_null() {
        "engine".to_string()
    } else {
        unsafe { CStr::from_ptr(target) }
            .to_string_lossy()
            .into_owned()
    };
    let message = if message.is_null() {
        String::new()
    } else {
        unsafe { CStr::from_ptr(message) }
            .to_string_lossy()
            .into_owned()
    };
    let level = match level {
        1 => log::Level::Error,
        2 => log::Level::Warn,
        3 => log::Level::Info,
        4 => log::Level::Debug,
        _ => log::Level::Trace,
    };
    log::log!(target: &target, level, "{message}");
}

/// Open one library and let it register its engines.
#[cfg(feature = "burn-dynamic")]
fn load(name: &str, entry: &str) -> Result<*mut c_void, String> {
    let handle = dlopen_path(Path::new(name))?;
    log_library_rev(handle, name);
    let entry =
        CString::new(entry).map_err(|_| "registration entry point contains a NUL".to_string())?;
    let symbol = unsafe { libc::dlsym(handle, entry.as_ptr()) };
    if symbol.is_null() {
        return Err(format!("{name}: no {} symbol", entry.to_string_lossy()));
    }
    // SAFETY: the symbol is the engine library's `extern "C"` registration
    // entry point, signed as `RegisterEngines`.
    let register_fn: RegisterEngines = unsafe { std::mem::transmute(symbol) };
    let host = EngineHost {
        abi_revision: ENGINE_ABI_REVISION,
        register: host_register,
        log: host_log,
    };
    // SAFETY: the host table outlives the call (it is a local the library only
    // reads during registration).
    let rc = unsafe { register_fn(&host) };
    log::info!("engine library {name}: registration rc {rc}");
    if rc != 0 {
        return Err(format!("{name}: registration returned {rc}"));
    }
    Ok(handle)
}

/// Open the rectifier library and let it register its legacy controller
/// factories.
#[cfg(feature = "burn-dynamic")]
fn load_rectifier() -> Result<*mut c_void, String> {
    let (name, entry) = RECTIFIER_LIBRARY;
    let handle = dlopen_path(Path::new(name))?;
    log_library_rev(handle, name);
    let entry =
        CString::new(entry).map_err(|_| "registration entry point contains a NUL".to_string())?;
    let symbol = unsafe { libc::dlsym(handle, entry.as_ptr()) };
    if symbol.is_null() {
        return Err(format!("{name}: no {} symbol", entry.to_string_lossy()));
    }
    // SAFETY: the symbol is the rectifier library's `extern "C"` registration
    // entry point, signed as `RegisterRectifiers`.
    let register_fn: RegisterRectifiers = unsafe { std::mem::transmute(symbol) };
    let host = cam_isp::rectifier_plugin::host_table(host_log);
    // SAFETY: the host table outlives the call (it is a local the library only
    // reads during registration).
    let rc = unsafe { register_fn(&host) };
    log::info!("rectifier library {name}: registration rc {rc}");
    if rc != 0 {
        return Err(format!("{name}: registration returned {rc}"));
    }
    Ok(handle)
}

/// Load the engine libraries (once) and register the engines they export.
///
/// Missing or unusable libraries leave the registry as it was: the call is a
/// no-op after the first run, and a warning per library otherwise.
///
/// A no-op without `burn-dynamic`: the static-link build registers its
/// engines at compile time, so there is nothing staged to load.
pub(crate) fn register() {
    #[cfg(feature = "burn-dynamic")]
    {
        LOADED.get_or_init(|| {
            let mut loaded = Vec::new();
            for (name, entry) in ENGINE_LIBRARIES {
                match load(name, entry) {
                    Ok(handle) => loaded.push(Library { handle }),
                    Err(error) => log::warn!("no engine library {name} ({error})"),
                }
            }
            match load_rectifier() {
                Ok(handle) => loaded.push(Library { handle }),
                Err(error) => {
                    log::warn!("no rectifier library {} ({error})", RECTIFIER_LIBRARY.0)
                }
            }
            loaded
        });
    }
}

/// Engines that exist for backend tests only: the direct Vulkan engine and the
/// CPU reference engine. A normal run never selects them; only an explicit
/// request may.
pub(crate) fn is_test_only_engine(name: &str) -> bool {
    let lower = name.to_lowercase();
    lower.starts_with("direct_vulkan") || lower.starts_with("cpu")
}

/// Whether `requested` names `engine` explicitly (not via `"auto"`).
fn requested_engine(requested: &str, name: &str) -> bool {
    requested != "auto" && name.to_lowercase().contains(&requested.to_lowercase())
}

/// Engine names to try, best first.
///
/// The requested engine comes first when it matches a registered one, then
/// every other registered engine in priority order, so a high-priority engine
/// that fails to build falls through to the next. Test-only engines are not
/// candidates unless they are the explicit request.
pub(crate) fn candidate_names(requested: &str) -> Vec<String> {
    // Only image engines can drive the pipeline: the rectifier registers with
    // a high priority but predicts coefficients and produces no pixels.
    let mut names: Vec<String> =
        cam_isp::engine::engine_names_with(cam_isp::engine::EngineCapabilities::image())
            .into_iter()
            .map(str::to_string)
            .filter(|name| !is_test_only_engine(name) || requested_engine(requested, name))
            .collect();
    if requested != "auto" {
        let lower = requested.to_lowercase();
        if let Some(pos) = names
            .iter()
            .position(|name| name.to_lowercase().contains(&lower))
        {
            let name = names.remove(pos);
            names.insert(0, name);
        }
    }
    names
}
