//! Build-time support for softisp's C++/NDK build spans.
//!
//! Pure std + `cc`; **no** workspace crate may depend on this except via
//! `[build-dependencies]`, and this crate must never depend on a workspace
//! crate (build-graph cycle rule — the leaf rule R2 in
//! `docs/architecture/20261221-build-support-crate.md`; a
//! `cargo tree -p cam-build-support` check belongs in review).
//!
//! Consumers are `build.rs` scripts, which compile this crate for the
//! *host*; the helpers read the *consumer's* target env (`CARGO_CFG_TARGET_*`)
//! at call time — the same semantics as the in-`build.rs` copies they
//! replace. The crate itself is host-portable (no android-only APIs); its
//! tests run on CI x86_64 and Termux aarch64.
//!
//! Functions that emit `cargo:` directives document it at the fn. There are
//! no features — feature gating stays entirely at consumer call sites.

pub use cc; // re-export: consumers build cc::Build through here (design Q5)

pub mod abi;
pub mod cc_android;
pub mod fsx;
pub mod ndk;
pub mod stdlib;
