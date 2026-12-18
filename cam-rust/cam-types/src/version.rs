//! Build provenance: the git changeset this crate was built from.
//!
//! [`GIT_REV`] comes from `build.rs` (`SOFTISP_GIT_REV`): a 12-hex short rev
//! plus `-dirty` when tracked files were modified at build time. The
//! C-visible [`SOFTISP_GIT_REV`] symbol lets a host read the stamp back out of
//! any loaded `.so` with `dlsym`, so no ABI entry point is needed per engine.

/// Size of the C-visible stamp: 31 characters plus the NUL terminator.
pub const STAMP_LEN: usize = 32;

/// The git revision stamped at build time.
pub const GIT_REV: &str = env!("SOFTISP_GIT_REV");

/// NUL-padded C string carrying [`GIT_REV`] (a 12-hex short rev plus an
/// optional `-dirty` suffix).
///
/// Every engine and the core link this crate, so each `.so` exports the
/// symbol; `anw::engine_loader` reads it after `dlopen` to log which changeset
/// a deployed library came from.
#[no_mangle]
pub static SOFTISP_GIT_REV: [u8; STAMP_LEN] = stamp(GIT_REV);

const fn stamp(rev: &str) -> [u8; STAMP_LEN] {
    assert!(rev.len() < STAMP_LEN, "git rev does not fit the stamp");
    let bytes = rev.as_bytes();
    let mut out = [0u8; STAMP_LEN];
    let mut i = 0;
    while i < bytes.len() {
        out[i] = bytes[i];
        i += 1;
    }
    out
}
