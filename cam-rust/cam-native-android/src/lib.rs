//! Low-level Android native bindings shared by the softisp crates.
//!
//! The AHardwareBuffer FFI lives here rather than inside `cam-isp` or the app
//! layer: it is the lowest-level platform code and both sides need it. Every
//! binding is gated on `target_os = "android"` so the crate compiles and links
//! clean on non-Android CI hosts — the off-target stubs report
//! [`ahb::Error::Unsupported`] instead of referencing NDK symbols.

pub mod ahb;
pub mod symbol;
