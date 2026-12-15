//! Load the Burn engine from its own shared object.
//!
//! `cam-burn` is built as a cdylib (`libcam_burn.so`) so the Burn/wgpu/cubecl
//! stack compiles once and can be replaced without relinking the core. The
//! library pushes its factories into the host registry through the C ABI in
//! [`cam_types::dynamic`]: each shared object has its own copy of cam-isp's
//! registry statics, so the host cannot read them from the library.
//!
//! Only plain data crosses: the engine comes back as the raw parts of
//! `Box<dyn IspEngine>` and is rebuilt here. That is sound only while both
//! artifacts are built by the same compiler from the same sources, which the
//! one-workspace build guarantees and a version handshake would have to
//! enforce across independent builds.

use std::ffi::{c_char, c_void, CStr, CString};
use std::path::{Path, PathBuf};
use std::sync::OnceLock;

use cam_isp::engine::{register_engine, EngineFactory as HostFactory, IspEngine};
use cam_types::dynamic::{EngineBox, EngineFactory, EngineHost};

/// The loaded engine library.
///
/// Kept mapped for the process lifetime: the trait objects and the wgpu
/// runtime it created point into its code, so it is never `dlclose`d.
struct Library {
    /// The `dlopen` handle. Never read: holding it is the point, it keeps the
    /// library mapped for the process lifetime.
    #[allow(dead_code)]
    handle: *mut c_void,
}

// SAFETY: `dlopen` handles are process-wide and safe to use from any thread;
// this one is only ever stored, never closed.
unsafe impl Send for Library {}
unsafe impl Sync for Library {}

static LIBRARY: OnceLock<Library> = OnceLock::new();

/// Where the engine library may live, in priority order.
fn candidate_paths(private_dir: Option<&Path>) -> Vec<PathBuf> {
    let mut paths = Vec::new();
    if let Some(explicit) = std::env::var_os("SOFTISP_BURN_LIB") {
        paths.push(PathBuf::from(explicit));
    }
    if let Some(dir) = private_dir {
        paths.push(dir.join("libcam_burn.so"));
    }
    paths.push(PathBuf::from("/sdcard/download/libcam_burn.so"));
    paths
}

/// `dlopen` a library, staging it into the private directory first when it
/// lives on the public mount (mounted noexec, so it cannot be loaded in
/// place).
fn open(path: &Path, private_dir: Option<&Path>) -> Result<*mut c_void, String> {
    let load_path = if path.starts_with("/sdcard") {
        let dir = private_dir.ok_or("no private directory to stage the engine library")?;
        let staged = dir.join("libcam_burn.so");
        std::fs::copy(path, &staged)
            .map_err(|error| format!("stage {}: {error}", path.display()))?;
        staged
    } else {
        path.to_path_buf()
    };
    let cpath = CString::new(load_path.as_os_str().as_encoded_bytes())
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
        return Err(format!("dlopen {}: {error}", load_path.display()));
    }
    Ok(handle)
}

/// Host callback the engine library uses to publish its factories.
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
            let raw: *mut dyn IspEngine = unsafe {
                std::mem::transmute::<[*mut c_void; 2], *mut dyn IspEngine>([data, vtable])
            };
            unsafe { Box::from_raw(raw) }
        }),
    });
}

/// Load the engine library (once) and register the engines it exports.
///
/// Missing or unusable libraries leave the registry as it was: the call is a
/// no-op after the first success, and a warning otherwise.
pub(crate) fn register(private_dir: Option<&Path>) {
    if LIBRARY.get().is_some() {
        return;
    }
    let mut reason = "no candidate path".to_string();
    for path in candidate_paths(private_dir) {
        if !path.exists() {
            reason = format!("{}: not found", path.display());
            continue;
        }
        match open(&path, private_dir) {
            Ok(handle) => {
                let symbol = unsafe { libc::dlsym(handle, c"softisp_burn_register".as_ptr()) };
                if symbol.is_null() {
                    reason = format!("{}: no softisp_burn_register symbol", path.display());
                    continue;
                }
                // SAFETY: the symbol is the engine library's `extern "C"`
                // registration entry point, signed as `RegisterEngines`.
                let register_fn: cam_types::dynamic::RegisterEngines =
                    unsafe { std::mem::transmute(symbol) };
                let host = EngineHost {
                    register: host_register,
                };
                // SAFETY: the host table outlives the call (it is a local the
                // library only reads during registration).
                let rc = unsafe { register_fn(&host) };
                log::info!("burn engine library: {} (rc {rc})", path.display());
                if LIBRARY.set(Library { handle }).is_ok() {
                    return;
                }
            }
            Err(error) => reason = error,
        }
    }
    log::warn!("no Burn engine library loaded ({reason})");
}
