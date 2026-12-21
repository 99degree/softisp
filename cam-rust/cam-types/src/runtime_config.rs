//! Runtime feature flags.
//!
//! A flag resolves from the first source that defines it:
//!
//! 1. its environment variable (host tests, shell launches);
//! 2. its Android system property (`setprop debug.softisp.<name> 1`) on
//!    Android;
//! 3. its legacy marker file under `/sdcard/download/`.
//!
//! Values `0`, `off`, `false` and `no` (case-insensitive, trimmed) disable a
//! flag; any other value enables it. An absent flag is disabled.
//!
//! # Value-semantics divergence: `SOFTISP_VK_TIMING`
//!
//! The telemetry switch is parsed two ways in this workspace: this `Flag`
//! (cam-burn's consumer) treats `off`/`false`/`no` as disabling, while the
//! tract engine's hand-rolled check (`cam-tract/src/engine.rs`,
//! `value != "0"`) treats any value other than `0` as enabling — so
//! `SOFTISP_VK_TIMING=off` ENABLES tract timing while DISABLING burn timing
//! in the same session. Both behaviors are intentional and unchanged (a
//! parsing change would invalidate past device captures); a device session
//! comparing the engines must use `0` (both off) or `1` (both on). Design
//! note: `docs/performance/20261220-burn-telemetry-design.md` §3.

/// A named runtime switch.
#[derive(Debug)]
pub struct Flag {
    env: &'static str,
    prop: &'static str,
    marker: Option<&'static str>,
}

impl Flag {
    /// A flag read from `env`, then the Android property `prop`, then the
    /// `marker` file (if any).
    pub const fn new(env: &'static str, prop: &'static str, marker: Option<&'static str>) -> Self {
        Self { env, prop, marker }
    }

    /// The environment variable that can set this flag.
    pub fn env(&self) -> &'static str {
        self.env
    }

    /// The Android system property that can set this flag.
    pub fn prop(&self) -> &'static str {
        self.prop
    }

    /// The legacy marker file, if any.
    pub fn marker(&self) -> Option<&'static str> {
        self.marker
    }

    /// The first defined raw value.
    pub fn value(&self) -> Option<String> {
        if let Some(value) = std::env::var_os(self.env) {
            return Some(value.to_string_lossy().into_owned());
        }
        if let Some(value) = system_property(self.prop) {
            return Some(value);
        }
        self.marker
            .filter(|marker| std::path::Path::new(marker).exists())
            .map(|_| "1".to_owned())
    }

    /// Whether the flag is set to an enabling value.
    pub fn enabled(&self) -> bool {
        Self::is_enabled(self.value().as_deref())
    }

    /// Interprets a raw value: absent, `0`, `off`, `false` and `no` are off.
    ///
    /// Not every consumer parses flags this way: the tract engine's
    /// hand-rolled `SOFTISP_VK_TIMING` check enables on any value other than
    /// `0` (module doc, "Value-semantics divergence").
    pub fn is_enabled(value: Option<&str>) -> bool {
        value.is_some_and(|value| {
            !matches!(
                value.trim().to_ascii_lowercase().as_str(),
                "0" | "off" | "false" | "no"
            )
        })
    }
}

/// Read an Android system property, or `None` off Android.
pub fn system_property(name: &str) -> Option<String> {
    #[cfg(target_os = "android")]
    {
        use std::ffi::{CStr, CString};
        let name = CString::new(name).ok()?;
        // `PROP_VALUE_MAX` is 92 bytes including the NUL terminator.
        let mut value = [0 as libc::c_char; 92];
        // SAFETY: `name` is NUL-terminated and `value` holds `PROP_VALUE_MAX`
        // bytes, the contract of the NDK call.
        let len = unsafe { libc::__system_property_get(name.as_ptr(), value.as_mut_ptr()) };
        if len <= 0 {
            return None;
        }
        // SAFETY: the call wrote at most `len` bytes plus the NUL terminator.
        let value = unsafe { CStr::from_ptr(value.as_ptr()) };
        Some(value.to_string_lossy().into_owned())
    }
    #[cfg(not(target_os = "android"))]
    {
        let _ = name;
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn absent_and_falsey_values_are_disabled() {
        assert!(!Flag::is_enabled(None));
        for value in ["0", "off", "false", "no", " OFF ", "False"] {
            assert!(!Flag::is_enabled(Some(value)), "{value}");
        }
    }

    #[test]
    fn any_other_value_is_enabled() {
        for value in ["1", "on", "true", "yes", "verbose", ""] {
            assert!(Flag::is_enabled(Some(value)), "{value}");
        }
    }

    #[test]
    fn a_marker_file_enables_the_flag() {
        let dir = std::env::temp_dir();
        let marker: &'static str = Box::leak(
            dir.join(format!("softisp-runtime-config-{}", std::process::id()))
                .to_string_lossy()
                .into_owned()
                .into_boxed_str(),
        );
        std::fs::write(marker, b"").unwrap();
        let flag = Flag::new(
            "SOFTISP_TEST_FLAG_UNSET",
            "debug.softisp.test_flag",
            Some(marker),
        );
        assert!(flag.enabled());
        std::fs::remove_file(marker).unwrap();
        assert!(!flag.enabled());
    }
}
