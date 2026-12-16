//! MNN-backed inference engine for the SoftISP pipeline.
//!
//! `MnnEngine` lives in `cam-isp` behind the `mnn` feature; this crate
//! packages it as a standalone shared object (`libcam_mnn.so`) that registers
//! it through the dynamic engine ABI in [`ffi`].

pub mod ffi;
