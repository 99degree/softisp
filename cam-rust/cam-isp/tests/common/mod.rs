//! Shared setup for integration tests that need the rectifier plugin.
#![allow(dead_code)]

use cam_types::dynamic::LogRecord;
use std::ffi::c_char;
use std::sync::Once;

/// Discards the plugin's log records; the test output is already noisy.
unsafe extern "C" fn discard_log(_level: i32, _target: *const c_char, _message: *const c_char) {}

/// Registers the real rectifier plugin linked as a dev-dependency.
///
/// The registry is process-global; registration is idempotent by name, and
/// `Once` keeps concurrent tests from racing on it.
pub fn register_rectifier() {
    static ONCE: Once = Once::new();
    ONCE.call_once(|| {
        let host = cam_isp::rectifier_plugin::host_table(discard_log as LogRecord);
        // SAFETY: the host table outlives the call and the rlib stays linked
        // into the test binary for the process lifetime.
        let rc = unsafe { cam_rectifier::softisp_rectifier_register(&host) };
        assert_eq!(rc, 0, "rectifier plugin registration failed");
    });
}
