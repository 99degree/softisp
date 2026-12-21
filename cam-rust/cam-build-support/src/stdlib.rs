//! Class-7 C++ stdlib auto-detection, generalized from `cam-mnn/build.rs`:
//! works for *any* prebuilt C++ shared object, not just MNN's. One C++
//! runtime per link — the wrapper/FFI units must compile with the same
//! stdlib the prebuilt `.so` was built against, or the mangled names never
//! agree across the FFI boundary.

use std::path::{Path, PathBuf};

/// Detect which C++ standard library a prebuilt shared object was built
/// against, so compilation units that link it use the same one (one C++
/// runtime per link).
///
/// Primary signal: the runtime soname in the library's dynamic string table
/// (`libc++_shared.so`/`libc++.so` vs `libstdc++.so.6`). Fallback: mangled
/// inline-namespace markers — `NSt3__1` (desktop libc++), `NSt6__ndk1` (NDK
/// libc++), `NSt7__cxx11`/`St6vector` (libstdc++). Returns `None` when the
/// library is absent or inconclusive; callers then keep the historical
/// default.
///
/// Emits: `cargo:rerun-if-changed` for `so` (when it could be read).
pub fn detect_stdlib(so: &Path) -> Option<&'static str> {
    let bytes = std::fs::read(so).ok()?;
    // Rerun when the detected library changes underneath us.
    println!("cargo:rerun-if-changed={}", so.display());
    classify_stdlib(&bytes)
}

/// Pure core of [`detect_stdlib`]: the soname + mangled-marker classifier
/// over a prebuilt `.so`'s bytes.
pub fn classify_stdlib(bytes: &[u8]) -> Option<&'static str> {
    let has = |needle: &[u8]| bytes.windows(needle.len()).any(|w| w == needle);
    if has(b"libc++_shared.so") || has(b"libc++.so") {
        Some("libc++")
    } else if has(b"libstdc++.so") {
        Some("libstdc++")
    } else if has(b"NSt3__1") || has(b"NSt6__ndk1") {
        Some("libc++")
    } else if has(b"NSt7__cxx11") || has(b"St6vector") || has(b"St7basic_string") {
        Some("libstdc++")
    } else {
        None
    }
}

/// Steer a wrapper compilation unit at the detected stdlib: on Android the
/// NDK/Termux clang++ (libc++) is already selected by
/// [`crate::cc_android::setup_cc_for_android`]; on Linux hosts a libc++-built
/// prebuilt library needs `-stdlib=libc++` and a compiler that supports it,
/// while libstdc++ (or an unknown stdlib) keeps the host default.
pub fn apply_stdlib_flags(build: &mut cc::Build, stdlib: Option<&'static str>) {
    let target_os = std::env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    if target_os == "android" {
        return; // setup_cc_for_android owns the compiler choice there
    }
    if stdlib == Some("libc++") {
        // clang++ (the toolchain the prebuilt libs' CI build used) when
        // available; g++ also accepts -stdlib=libc++ when libc++-dev is
        // installed, so an explicit CXX or the host default are acceptable
        // fallbacks — cc::Build picks its own default when nothing is set here.
        let compiler = std::env::var_os("CXX")
            .map(PathBuf::from)
            .or_else(|| crate::fsx::which("clang++"))
            .or_else(|| crate::fsx::which("g++"));
        if let Some(compiler) = compiler {
            build.compiler(&compiler);
        }
        build.flag("-stdlib=libc++");
        eprintln!(
            "[cam-build-support] prebuilt library is libc++-built: compiling with -stdlib=libc++"
        );
    }
    // libstdc++ / unknown: host default compiler, no extra flags (the
    // historical behavior).
}

/// Link the C++ standard library: `libc++_shared` on Android, and on Linux
/// hosts the runtime library was built against (class-7 auto-detect; the
/// historical `-lstdc++` stays the default for libstdc++/unknown builds).
///
/// Emits: `cargo:rustc-link-lib` (c++_shared | c++ + c++abi | stdc++).
pub fn emit_stdlib_link_libs(stdlib: Option<&'static str>) {
    let target_os = std::env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    if target_os == "android" {
        println!("cargo:rustc-link-lib=c++_shared");
    } else if stdlib == Some("libc++") {
        println!("cargo:rustc-link-lib=c++");
        println!("cargo:rustc-link-lib=c++abi");
    } else {
        println!("cargo:rustc-link-lib=stdc++");
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn classify_soname_signals() {
        assert_eq!(
            classify_stdlib(b"prefix libc++_shared.so suffix"),
            Some("libc++")
        );
        assert_eq!(classify_stdlib(b"libc++.so"), Some("libc++"));
        assert_eq!(classify_stdlib(b"libstdc++.so.6"), Some("libstdc++"));
    }

    #[test]
    fn classify_mangled_marker_fallback() {
        assert_eq!(classify_stdlib(b"_ZNSt3__16vectorIiEaasE"), Some("libc++"));
        assert_eq!(classify_stdlib(b"NSt6__ndk1"), Some("libc++"));
        assert_eq!(
            classify_stdlib(b"_ZNSt7__cxx117basic_string"),
            Some("libstdc++")
        );
        assert_eq!(classify_stdlib(b"St6vector"), Some("libstdc++"));
        assert_eq!(classify_stdlib(b"St7basic_string"), Some("libstdc++"));
    }

    #[test]
    fn classify_soname_wins_over_markers() {
        // Both signals present: the soname scan is checked first.
        let bytes = b"libstdc++.so.6 and NSt6__ndk1 and libc++_shared.so";
        assert_eq!(classify_stdlib(bytes), Some("libc++"));
    }

    #[test]
    fn classify_inconclusive_is_none() {
        assert_eq!(classify_stdlib(b""), None);
        assert_eq!(
            classify_stdlib(b"\x7fELF\x00\x01\x02\x03 random bytes"),
            None
        );
    }
}
