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
/// a deployed library came from. The NUL terminator is an ABI promise: a C
/// consumer reads it as a bounded string and must stop at the first zero byte.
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn stamp_is_nul_padded() {
        let out = stamp("abc");
        assert_eq!(&out[..4], b"abc\0");
        assert!(out[4..].iter().all(|&b| b == 0));
    }

    #[test]
    fn stamp_accepts_the_maximum_length() {
        let rev = "x".repeat(STAMP_LEN - 1);
        let out = stamp(&rev);
        assert_eq!(&out[..STAMP_LEN - 1], rev.as_bytes());
        assert_eq!(out[STAMP_LEN - 1], 0);
    }

    #[test]
    #[should_panic(expected = "does not fit")]
    fn stamp_rejects_overflow() {
        stamp(&"x".repeat(STAMP_LEN));
    }

    #[test]
    fn stamp_matches_the_build_rev() {
        let nul = SOFTISP_GIT_REV
            .iter()
            .position(|&b| b == 0)
            .expect("the stamp is NUL-terminated");
        assert_eq!(&SOFTISP_GIT_REV[..nul], GIT_REV.as_bytes());
    }
}
