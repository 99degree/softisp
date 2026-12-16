//! Pure-Rust CPU inference engine for the SoftISP pipeline.
//!
//! `CpuEngine` lives in `cam-isp`; this crate packages it as a standalone
//! shared object (`libcam_cpu.so`) that registers it through the dynamic
//! engine ABI in [`ffi`]. It is the always-available fallback: no GPU, no
//! native runtime.

pub mod ffi;
