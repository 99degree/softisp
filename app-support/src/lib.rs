//! App-level support for the softisp NativeActivity core and its shim APK.
//!
//! These modules are application plumbing, not ISP engine code: the crash log,
//! the startup timeline, the runtime flag table, the NDK capability probe, the
//! black-screen trap, storage probing and the debug capture switches. They
//! depend on `cam-types` (the shared `Flag` primitive) but never on an engine
//! crate, so the shim can reuse the logger without pulling in the ISP stack.

pub mod black_screen_trap;
pub mod capabilities;
pub mod crashlog;
pub mod debug_capture;
pub mod runtime_config;
pub mod startup;
pub mod storage;
