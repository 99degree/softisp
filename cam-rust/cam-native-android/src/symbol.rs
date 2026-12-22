//! Generic runtime symbol resolution.
//!
//! Resolve a symbol by name from an ordered list of candidate shared
//! libraries (`dlopen` + `dlsym`), cache the resolved pointers, and report
//! which requested symbols a device does not export. Every entry point is
//! resolved at first use against the device's libraries; an absent symbol is
//! reported as null instead of failing to link. Gated on
//! `target_os = "android"` so the crate compiles and links on non-Android
//! CI hosts.

#[cfg(target_os = "android")]
use std::ffi::CString;
#[cfg(target_os = "android")]
use std::os::raw::c_void;

/// Resolve `symbol` from the first library in `libraries` that exports it.
///
/// Returns a non-null pointer on success, or a null pointer when no library
/// could be opened or none of them exports `symbol`. The caller is
/// responsible for casting the pointer to the right function type; an absent
/// symbol is reported as null rather than as an error — see [`SymbolSet`]
/// for the cached batch form with missing-symbol reporting.
///
/// # Safety
///
/// The returned pointer must only be used as a function matching `symbol`'s
/// real signature; the caller bears that contract. Libraries are opened with
/// `RTLD_NOW | RTLD_LOCAL` and are intentionally never closed, so resolved
/// pointers stay valid for the process lifetime.
#[cfg(target_os = "android")]
pub fn runtime_symbol(libraries: &[&str], symbol: &str) -> *const c_void {
    let mut handles: Vec<*mut c_void> = Vec::new();
    for &name in libraries {
        let Ok(name) = CString::new(name) else {
            continue;
        };
        // SAFETY: `name` is a valid NUL-terminated string and the flags are
        // plain constants.
        let handle = unsafe { libc::dlopen(name.as_ptr(), libc::RTLD_NOW | libc::RTLD_LOCAL) };
        if handle.is_null() {
            continue;
        }
        handles.push(handle);
    }
    if handles.is_empty() {
        return std::ptr::null();
    }
    let Ok(symbol) = CString::new(symbol) else {
        return std::ptr::null();
    };
    handles
        .iter()
        .map(|&handle| {
            // SAFETY: `symbol` is a valid NUL-terminated string and `handle`
            // is an open library handle.
            unsafe { libc::dlsym(handle, symbol.as_ptr()).cast_const() }
        })
        .find(|&pointer| !pointer.is_null())
        .unwrap_or(std::ptr::null())
}

/// A cached set of symbols resolved from an ordered list of candidate
/// libraries.
///
/// Each requested symbol is resolved once at construction: the first
/// non-null `dlsym` result wins, and symbols that no library exports are
/// stored as null pointers rather than failing. Use [`SymbolSet::missing`]
/// to report which requested symbols the device does not export.
///
/// The opened libraries are intentionally never closed (no `dlclose`), so
/// resolved pointers stay valid for the process lifetime, mirroring
/// [`crate::ahb::api::AhbApi`].
#[cfg(target_os = "android")]
pub struct SymbolSet {
    /// The resolved `symbol` -> pointer entries (null when absent).
    entries: Vec<(String, *const c_void)>,
}

#[cfg(target_os = "android")]
impl SymbolSet {
    /// Open `libraries` and resolve every `symbol` across them.
    ///
    /// Returns an error only when none of the libraries could be opened.
    /// Symbols that no library exports are stored as null pointers rather
    /// than failing — call [`missing`](Self::missing) to report them.
    pub fn resolve(libraries: &[&str], symbols: &[&str]) -> Result<Self, String> {
        let mut handles: Vec<*mut c_void> = Vec::new();
        for &name in libraries {
            let Ok(name) = CString::new(name) else {
                continue;
            };
            // SAFETY: `name` is a valid NUL-terminated string and the flags
            // are plain constants. The opened libraries are intentionally
            // never closed: the resolved pointers are cached for the process
            // lifetime.
            let handle = unsafe { libc::dlopen(name.as_ptr(), libc::RTLD_NOW | libc::RTLD_LOCAL) };
            if !handle.is_null() {
                handles.push(handle);
            }
        }
        if handles.is_empty() {
            return Err(format!("dlopen {} failed", libraries.join("/")));
        }
        let entries = symbols
            .iter()
            .copied()
            .map(|name| {
                let Ok(symbol) = CString::new(name) else {
                    return (name.to_string(), std::ptr::null());
                };
                let pointer = handles
                    .iter()
                    .map(|&handle| {
                        // SAFETY: `symbol` is a valid NUL-terminated string
                        // and `handle` is an open library handle.
                        unsafe { libc::dlsym(handle, symbol.as_ptr()).cast_const() }
                    })
                    .find(|&pointer| !pointer.is_null())
                    .unwrap_or(std::ptr::null());
                (name.to_string(), pointer)
            })
            .collect();
        Ok(Self { entries })
    }

    /// Resolve a previously-requested `symbol`, or a null pointer when it is
    /// absent from every library.
    pub fn get(&self, symbol: &str) -> *const c_void {
        self.entries
            .iter()
            .find(|(name, _)| name == symbol)
            .map(|(_, pointer)| *pointer)
            .unwrap_or(std::ptr::null())
    }

    /// The names from `symbols` that no library exported (null pointers),
    /// in the order requested.
    pub fn missing<'a>(&'a self, symbols: &[&'a str]) -> Vec<&'a str> {
        symbols
            .iter()
            .filter(|name| self.get(name).is_null())
            .copied()
            .collect()
    }
}
