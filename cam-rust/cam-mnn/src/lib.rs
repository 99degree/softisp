//! MNN-backed inference engine for the SoftISP pipeline.
//!
//! `MnnEngine` lives in `cam-isp` behind the `mnn` feature; this crate
//! packages it as a standalone shared object (`libcam_mnn.so`) that registers
//! it through the dynamic engine ABI in [`ffi`].
//!
//! [`buffer`] and [`integration`] host the CMA/memfd buffer stack and the
//! HAL-ISP bridge moved out of `cam-isp` (backend extraction C1, see
//! `docs/architecture/BACKEND_EXTRACTION_PLAN.md` §9.2); the engine stack
//! itself moves in C2.

// Lint posture inherited from cam-isp so the moved buffer/integration code
// compiles warning-free exactly as it did there: raw-pointer FFI wrappers,
// unsafe-fn bodies with bare pointer ops, and target-conditional imports.
#![allow(unsafe_op_in_unsafe_fn)]
#![allow(clippy::not_unsafe_ptr_arg_deref)]
#![allow(clippy::needless_range_loop)]
#![allow(clippy::too_many_arguments)]
#![allow(clippy::arc_with_non_send_sync)]
#![allow(unused_imports)]
#![allow(clippy::needless_return)]
#![allow(rustdoc::broken_intra_doc_links)]

pub mod buffer;
pub mod ffi;
pub mod integration;
