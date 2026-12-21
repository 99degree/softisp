//! Runtime capability configurator with an auto-probe ladder.
//!
//! Selection model: `explicit override/config > auto-probed best > safe
//! fallback`.
//!
//! Every capability domain is a row in `CAPABILITIES`:
//! (domain, name, probe fn, rungs ordered best → fallback, cached selection).
//! Extend this table when a new runtime capability is probed; do not scatter
//! new `dlopen`/`dlsym` or env checks across the crate.
//!
//! Resolution, once per capability and cached in `OnceLock`:
//!   1. Explicit override — the `SOFTISP_CAP_<DOMAIN>_<NAME>` environment
//!      variable. DEBUG/FORCE only: never the primary mechanism. The value is
//!      a rung index (when in range) or an exact rung name; anything else is
//!      ignored and selection falls through to probing.
//!   2. Auto-probed best — the probe runs once and the first rung in ladder
//!      order that the probe reports as available wins.
//!   3. Safe fallback — the last rung, always available by construction.
//!
//! The selection is logged exactly once:
//!   `capability <domain>/<name>: rung <rung> (probed|override|fallback)`
//!
//! Probe fns are thin (dlopen/dlsym, ...) and free of logging and policy;
//! all policy lives in the pure selection logic below, which is unit-tested
//! without a device.

use std::env;
use std::ffi::CStr;
use std::os::raw::c_char;
use std::sync::OnceLock;

use ndk_sys as sys;

/// Which rungs of a capability the running system supports: bit `i` set means
/// rung `i` (position in the domain's rung list) is available.
type ProbeResult = u32;

/// Probe one capability at runtime. Must not panic, perform policy, or log:
/// logging and selection policy belong to the configurator and run exactly
/// once per capability.
type ProbeFn = fn() -> ProbeResult;

/// One rung of a capability ladder, ordered best → fallback.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Rung {
    /// Stable name, also accepted verbatim by env overrides.
    pub(crate) name: &'static str,
}

/// Where the selected rung came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum Source {
    Probed,
    Override,
    Fallback,
}

impl Source {
    fn as_str(self) -> &'static str {
        match self {
            Source::Probed => "probed",
            Source::Override => "override",
            Source::Fallback => "fallback",
        }
    }
}

/// The resolved selection for one capability.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) struct Selection {
    pub(crate) rung: usize,
    pub(crate) source: Source,
}

/// One row of the capability table.
struct Capability {
    domain: &'static str,
    name: &'static str,
    probe: ProbeFn,
    rungs: &'static [Rung],
    selected: OnceLock<Selection>,
}

/// `libmediandk.so`: `AImageReader_acquireLatestImageAsync` (API 33).
type AcquireAsyncFn = unsafe extern "C" fn(
    *mut sys::AImageReader,
    *mut *mut sys::AImage,
    *mut c_int,
) -> sys::media_status_t;

/// `libmediandk.so`: `AImage_getHardwareBuffer` (API 26).
type GetHwbFn =
    unsafe extern "C" fn(*const sys::AImage, *mut *mut sys::AHardwareBuffer) -> sys::media_status_t;

/// Resolve one symbol from a dlopen'd library. `T` must be a function-pointer
/// type with the matching signature.
///
/// The library handle is intentionally leaked: resolved function pointers may
/// be used for the process lifetime, so `dlclose` would be unsafe.
unsafe fn resolve_symbol<T>(lib_name: *const c_char, sym_name: *const c_char) -> Option<T> {
    let lib = unsafe { libc::dlopen(lib_name, libc::RTLD_NOW) };
    if lib.is_null() {
        return None;
    }
    let sym = unsafe { libc::dlsym(lib, sym_name) };
    let _ = lib; // leaked by design (see above)
    if sym.is_null() {
        None
    } else {
        // `&sym` is `&*mut c_void` (one pointer); transmute its bits into `T`.
        Some(unsafe { std::mem::transmute_copy(&sym) })
    }
}

/// NUL-terminated C name for a dlopen/dlsym target. The literal must end in
/// exactly one NUL byte.
fn c_name(bytes: &[u8]) -> *const c_char {
    CStr::from_bytes_with_nul(bytes)
        .expect("capability name must be a single NUL-terminated literal")
        .as_ptr()
}

/// Resolved `AImageReader_acquireLatestImageAsync` (None when the symbol is
/// absent on this OS image). Cached once; shared by the probe and callers.
pub(crate) fn media_ndk_acquire_async() -> Option<AcquireAsyncFn> {
    static ACQUIRE_ASYNC: OnceLock<Option<AcquireAsyncFn>> = OnceLock::new();
    *ACQUIRE_ASYNC.get_or_init(|| unsafe {
        resolve_symbol(
            c_name(b"libmediandk.so\0"),
            c_name(b"AImageReader_acquireLatestImageAsync\0"),
        )
    })
}

/// Resolved `AImage_getHardwareBuffer` (None when absent on this OS image).
/// Cached once; shared by the probe and callers.
pub(crate) fn media_ndk_get_hardware_buffer() -> Option<GetHwbFn> {
    static GET_HARDWARE_BUFFER: OnceLock<Option<GetHwbFn>> = OnceLock::new();
    *GET_HARDWARE_BUFFER.get_or_init(|| unsafe {
        resolve_symbol(
            c_name(b"libmediandk.so\0"),
            c_name(b"AImage_getHardwareBuffer\0"),
        )
    })
}

/// bit 0: `AImageReader_acquireLatestImageAsync` resolves on this OS image.
fn probe_media_ndk_acquire() -> ProbeResult {
    media_ndk_acquire_async().is_some() as u32
}

/// bit 0: `AImage_getHardwareBuffer` resolves on this OS image.
fn probe_media_ndk_ahb_query() -> ProbeResult {
    media_ndk_get_hardware_buffer().is_some() as u32
}

/// The capability table: one row per probed domain, rungs best → fallback.
///
/// Extend here when a new runtime capability is probed; do not scatter new
/// dlopen/dlsym or env checks across the crate.
static CAPABILITIES: &[Capability] = &[
    Capability {
        domain: "media_ndk",
        name: "acquire",
        probe: probe_media_ndk_acquire,
        rungs: &[
            // `AImageReader_acquireLatestImageAsync` (API 33, non-blocking).
            Rung { name: "async" },
            // `AImageReader_acquireLatestImage` (link-time baseline).
            Rung { name: "sync" },
        ],
        selected: OnceLock::new(),
    },
    Capability {
        domain: "media_ndk",
        name: "ahb_query",
        probe: probe_media_ndk_ahb_query,
        rungs: &[
            // `AImage_getHardwareBuffer` (zero-copy AHB).
            Rung { name: "ahb" },
            // CPU plane-copy fallback (no AHB handle).
            Rung { name: "copy" },
        ],
        selected: OnceLock::new(),
    },
];

/// Find the row for a capability, or `None` when it is not registered.
fn find(domain: &str, name: &str) -> Option<&'static Capability> {
    CAPABILITIES
        .iter()
        .find(|cap| cap.domain == domain && cap.name == name)
}

/// Resolve the selection for a capability: override > probed > fallback.
/// Cached once; logged exactly once, on first resolution.
fn selection(domain: &str, name: &str) -> Selection {
    let cap = find(domain, name).expect("capability is registered before it is queried");
    *cap.selected.get_or_init(|| {
        let available = (cap.probe)();
        let override_rung = cap.parse_override();
        let selected = select_rung(cap.rungs.len(), available, override_rung);
        log::info!(
            "capability {domain}/{name}: rung {} ({})",
            cap.rungs[selected.rung].name,
            selected.source.as_str()
        );
        selected
    })
}

/// Name of the selected rung for a capability (`&'static str`, so callers can
/// pointer-compare). Panics when the capability is not registered — a
/// programming error, not a runtime condition.
fn rung_name(domain: &str, name: &str) -> &'static str {
    let cap = find(domain, name).expect("capability is registered before it is queried");
    cap.rungs[selection(domain, name).rung].name
}

/// The `media_ndk/acquire` selected rung: `"async"` or `"sync"`.
pub(crate) fn media_ndk_acquire_rung() -> &'static str {
    rung_name("media_ndk", "acquire")
}

/// The `media_ndk/ahb_query` selected rung: `"ahb"` or `"copy"`.
pub(crate) fn media_ndk_ahb_query_rung() -> &'static str {
    rung_name("media_ndk", "ahb_query")
}

/// Pure selection logic: `override > probed best > fallback`.
///
/// Independent of env, `dlopen`, and logging so it is fully unit-testable.
/// `available` is the probe's bitmask; `override_rung` is a pre-validated rung
/// index. Returns the rung index and its source. When nothing is probed and no
/// override applies, the last rung (the safe fallback) is selected.
fn select_rung(
    rung_count: usize,
    available: ProbeResult,
    override_rung: Option<usize>,
) -> Selection {
    let fallback = rung_count.saturating_sub(1);
    let selected = if let Some(rung) = override_rung.filter(|&r| r < rung_count) {
        Selection {
            rung,
            source: Source::Override,
        }
    } else if let Some(best) = (0..rung_count).find(|&i| (available & (1u32 << i)) != 0) {
        Selection {
            rung: best,
            source: Source::Probed,
        }
    } else {
        Selection {
            rung: fallback,
            source: Source::Fallback,
        }
    };
    selected
}

fn env_var(domain: &str, name: &str) -> String {
    format!(
        "SOFTISP_CAP_{}_{}",
        domain.to_ascii_uppercase(),
        name.to_ascii_uppercase()
    )
}

/// Parse an env override value into a validated rung index: the raw index
/// (when in range) or an exact rung-name match. `None` when the value is
/// empty, unparseable, out of range, or names no rung — an invalid override
/// is ignored so a typo degrades to probed/fallback instead of hard-failing.
fn parse_rung_value(rungs: &[Rung], value: &str) -> Option<usize> {
    let value = value.trim();
    if value.is_empty() {
        return None;
    }
    value
        .parse::<usize>()
        .ok()
        .filter(|&i| i < rungs.len())
        .or_else(|| rungs.iter().position(|r| r.name == value))
}

impl Capability {
    fn env_var(&self) -> String {
        env_var(self.domain, self.name)
    }

    /// Parse the `SOFTISP_CAP_<DOMAIN>_<NAME>` override, or `None` when unset
    /// or invalid. Runs once per capability (selection is cached).
    fn parse_override(&self) -> Option<usize> {
        let value = match env::var(self.env_var()) {
            Ok(v) => v,
            Err(_) => return None,
        };
        parse_rung_value(self.rungs, &value)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn rung(name: &'static str) -> Rung {
        Rung { name }
    }

    #[test]
    fn override_wins_over_probed_best() {
        // Probe says rung 0 available; override forces rung 1.
        let sel = select_rung(2, 0b01, Some(1));
        assert_eq!(sel.rung, 1);
        assert_eq!(sel.source, Source::Override);
    }

    #[test]
    fn probed_best_picks_first_available_rung() {
        // Only rung 2 available: it wins despite being last in ladder order.
        let sel = select_rung(3, 0b100, None);
        assert_eq!(sel.rung, 2);
        assert_eq!(sel.source, Source::Probed);
        // The lowest available bit wins when several are available.
        let sel = select_rung(3, 0b101, None);
        assert_eq!(sel.rung, 0);
        assert_eq!(sel.source, Source::Probed);
    }

    #[test]
    fn fallback_when_nothing_is_available() {
        let sel = select_rung(3, 0, None);
        assert_eq!(sel.rung, 2);
        assert_eq!(sel.source, Source::Fallback);
    }

    #[test]
    fn fallback_is_last_rung_even_for_a_single_rung() {
        let sel = select_rung(1, 0, None);
        assert_eq!(sel.rung, 0);
        assert_eq!(sel.source, Source::Fallback);
    }

    #[test]
    fn out_of_range_override_is_ignored() {
        let sel = select_rung(2, 0b01, Some(5));
        assert_eq!(sel.rung, 0);
        assert_eq!(sel.source, Source::Probed);
    }

    #[test]
    fn override_applies_even_when_nothing_is_available() {
        // FORCE semantics: the override applies even if the probe says no.
        let sel = select_rung(2, 0, Some(1));
        assert_eq!(sel.rung, 1);
        assert_eq!(sel.source, Source::Override);
    }

    #[test]
    fn parse_rung_value_index() {
        let rungs = &[rung("async"), rung("sync")];
        assert_eq!(parse_rung_value(rungs, "0"), Some(0));
        assert_eq!(parse_rung_value(rungs, "1"), Some(1));
        assert_eq!(parse_rung_value(rungs, "2"), None); // out of range
    }

    #[test]
    fn parse_rung_value_name() {
        let rungs = &[rung("async"), rung("sync")];
        assert_eq!(parse_rung_value(rungs, "async"), Some(0));
        assert_eq!(parse_rung_value(rungs, "sync"), Some(1));
        assert_eq!(parse_rung_value(rungs, "bogus"), None);
    }

    #[test]
    fn parse_rung_value_rejects_empty_and_whitespace() {
        let rungs = &[rung("async"), rung("sync")];
        assert_eq!(parse_rung_value(rungs, ""), None);
        assert_eq!(parse_rung_value(rungs, "   "), None);
        assert_eq!(parse_rung_value(rungs, " 0 "), Some(0)); // trimmed
    }

    #[test]
    fn rung_name_returns_a_declared_rung() {
        // The probe result is device-dependent; only assert it is one of the
        // declared rungs for each registered capability.
        let got = rung_name("media_ndk", "acquire");
        assert!(
            got == "async" || got == "sync",
            "unexpected acquire rung {got:?}"
        );
        let got = rung_name("media_ndk", "ahb_query");
        assert!(
            got == "ahb" || got == "copy",
            "unexpected ahb_query rung {got:?}"
        );
    }
}
