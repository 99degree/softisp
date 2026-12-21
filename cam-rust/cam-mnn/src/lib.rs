//! MNN-backed inference engine for the SoftISP pipeline.
//!
//! This crate owns the MNN runtime stack (backend extraction C2, see
//! `docs/architecture/BACKEND_EXTRACTION_PLAN.md` §9.2): the FFI + C++
//! wrapper ([`sys`], compiled and linked by `build.rs`), the ONNX→MNN
//! converter ([`converter`]), the session pool ([`session_pool`]), the engine
//! itself ([`engine`] — `MnnEngine` implements cam-isp's `IspEngine`), the
//! dual-GPU wrapper ([`dual`]), the GPU warp / format-conversion engines
//! ([`warp`], [`format_convert`]), and the CMA/memfd buffer stack + HAL bridge
//! ([`buffer`], [`integration`]) that moved ahead of it in C1.
//!
//! Two registration entry points, one factory set:
//! - **Static path**: [`register`] — for crates that link cam-mnn (anw's
//!   `mnn` feature, tests); registers `mnn_vulkan_a`/`mnn_vulkan_b` in
//!   cam-isp's registry, mirroring what `cam_isp::init()` did before the cut.
//! - **Dynamic path**: [`ffi::softisp_mnn_register`] — the `libcam_mnn.so`
//!   plugin ABI the shim dlopens; pushes the same factories into the host
//!   registry (the `.so` carries its own copy of the registry statics).
//!
//! The dependency direction is the legal one: cam-mnn → cam-isp (the engine
//! implements cam-isp's contracts through the `cam_isp::` surface). A
//! cam-isp → cam-mnn edge would be a cycle — cam-isp selects MNN engines by
//! name through the registry, never by type.

// Lint posture inherited from cam-isp so the moved engine/buffer/integration
// code compiles warning-free exactly as it did there. Post-cut narrowing
// (C1 follow-up 4): `unsafe_op_in_unsafe_fn` was dropped — edition 2021
// keeps it allow-by-default and nothing in the workspace enables it (no
// [lints] table, no RUSTFLAGS -W, no CI flag). The seven below stay because
// their trigger sets are not enumerable by inspection: raw-pointer FFI
// wrappers (not_unsafe_ptr_arg_deref), Arc of !Send+!Sync buffer types
// (arc_with_non_send_sync — CMABuffer/MemfdBuffer wrap raw pointers), index
// loops and explicit returns spread across engine/ and buffer/, cfg-gated
// imports, and doc links only rustdoc can verify. Each needs a
// compile-verified pass before it can be narrowed further: remove the
// crate-level allow, then add per-item allows at the sites the compiler
// reports, each with a one-line why.
#![allow(clippy::not_unsafe_ptr_arg_deref)]
#![allow(clippy::needless_range_loop)]
#![allow(clippy::too_many_arguments)]
#![allow(clippy::arc_with_non_send_sync)]
#![allow(unused_imports)]
#![allow(clippy::needless_return)]
#![allow(rustdoc::broken_intra_doc_links)]

pub mod buffer;
pub mod converter;
pub mod dual;
pub mod engine;
pub mod ffi;
pub mod format_convert;
pub mod integration;
pub mod session_pool;
pub mod sys;
pub mod warp;

/// Vulkan capability probe for the GPU-backed tests (a copy of cam-isp's
/// test-only probe — cam-isp's is `#[cfg(test)]` + crate-private, so it
/// cannot cross the crate boundary; deduplicating via a shared test-support
/// crate is a post-cut follow-up).
#[cfg(test)]
mod gpu_probe;

/// Register the MNN engine factories (`mnn_vulkan_a`/`mnn_vulkan_b`) with
/// cam-isp's engine registry, including the MNN Vulkan runtime registration.
///
/// The static-link path: call once in any binary that links this crate and
/// wants MNN selectable by name (the registry is name-based, so selection
/// order against `cam_isp::init()` does not matter). The dynamic path
/// ([`ffi::softisp_mnn_register`]) is the plugin equivalent — the shim
/// dlopens `libcam_mnn.so` and hands it the host registry instead.
pub fn register() {
    engine::MnnEngine::register_factories();
}
