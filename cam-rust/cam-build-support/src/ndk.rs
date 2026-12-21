//! Android NDK discovery, arch/triple/API/host mapping and linker setup.
//!
//! The helpers here are the verbatim newest-lineage copies from
//! `cam-mnn/build.rs` (post-`c47b8d97` linker-fix, post-C2 comments), with
//! pure `_for`/`_in` twins so the mapping tables are unit-testable.
//!
//! Known divergence (design doc §2.4, R5): [`find_ndk`] deliberately does
//! **not** read `ANDROID_NDK_ROOT` — `build-apk.sh` pins r29 through that
//! variable while the shared helpers resolve `ANDROID_NDK_HOME` (r25 on this
//! host), so an APK build can straddle two NDKs. v1 keeps the behavior
//! verbatim; unifying the precedence (and the API-level policy, Q3/Q4) is
//! follow-up F1.

use std::path::{Path, PathBuf};

use crate::abi::abi_suffix;

/// Emit `cargo:rustc-link-lib` and `cargo:rustc-link-search` for the NDK
/// sysroot libraries when cross-compiling for Android. This ensures the
/// linker can find libc++, liblog, libandroid, etc.
///
/// Emits: `cargo:rustc-link-lib=log`, `android`, `c++_shared`, `mediandk`
/// (always, on Android targets) plus `cargo:rustc-link-search=native=`
/// sysroot paths when an NDK checkout is found.
pub fn setup_ndk_linker() {
    let target_os = std::env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    if target_os != "android" {
        return;
    }

    // These are needed by every Android linkage that pulls in the MNN stack.
    println!("cargo:rustc-link-lib=log");
    println!("cargo:rustc-link-lib=android");
    println!("cargo:rustc-link-lib=c++_shared");
    println!("cargo:rustc-link-lib=mediandk");

    let ndk = match find_ndk() {
        Some(p) => p,
        None => {
            eprintln!("warning: Android NDK not found; linking may fail");
            return;
        }
    };

    let abi = abi_suffix();
    let arch = target_ndk_arch();
    let api_level = ndk_api_level();

    // NDK r26+ uses unified toolchain under <ndk>/toolchains/llvm/prebuilt/<host>/
    let host = ndk_host();
    let toolchain = ndk
        .join("toolchains")
        .join("llvm")
        .join("prebuilt")
        .join(host);
    let sysroot = toolchain.join("sysroot");

    if sysroot.exists() {
        // Tell cc crate about the sysroot
        let triple = format!("{}-linux-android", arch);
        let arch_lib = sysroot.join("usr").join("lib").join(&triple);
        // The platform `.so` stubs (`libc.so`, `liblog.so`, `libandroid.so`, …)
        // live in a per-API-level subdirectory, while the arch dir directly
        // above it holds only the *static* `libc.a` / `libm.a` / `libdl.a`.
        //
        // The API-level dir MUST come first. `-L` is searched in order and the
        // linker prefers `libfoo.a` over `libfoo.so`, so listing the arch dir
        // first makes `-lc` resolve to `libc.a` and statically embed bionic
        // (malloc, memset, getauxval, …) into the result. In an APK that is
        // fatal: the inlined `getauxval` calls the bionic ifunc resolver, whose
        // pointers are only published by the real runtime libc, so the process
        // dies with a null-pointer SIGSEGV inside `__bionic_call_ifunc_resolver`
        // before `main` runs. Pointing at the stub dir first yields a
        // `DT_NEEDED libc.so` instead, which the dynamic linker resolves.
        let api_lib = arch_lib.join(api_level.to_string());
        if api_lib.exists() {
            println!("cargo:rustc-link-search=native={}", api_lib.display());
        }
        println!("cargo:rustc-link-search=native={}", arch_lib.display());
        println!(
            "cargo:rustc-link-search=native={}",
            sysroot.join("usr").join("lib").display()
        );
    }

    eprintln!(
        "NDK: abi={}, arch={}, api={}, sysroot={}",
        abi,
        arch,
        api_level,
        sysroot.display()
    );
}

/// Find the Android NDK root directory.
pub fn find_ndk() -> Option<PathBuf> {
    // 1. Explicit env var
    if let Ok(p) = std::env::var("ANDROID_NDK_HOME") {
        let pb = PathBuf::from(p);
        if pb.exists() {
            return Some(pb);
        }
    }
    if let Ok(p) = std::env::var("NDK_HOME") {
        let pb = PathBuf::from(p);
        if pb.exists() {
            return Some(pb);
        }
    }

    // 2. Standard Android SDK/NDK locations
    let home = std::env::var("HOME").ok()?;
    let home = PathBuf::from(home);

    // Android Studio default: ~/Android/Sdk/ndk/<version>/
    let sdk = home.join("Android").join("Sdk").join("ndk");
    if sdk.exists() {
        // Pick the latest version directory
        let mut versions: Vec<PathBuf> = std::fs::read_dir(&sdk)
            .ok()?
            .filter_map(|e| e.ok())
            .filter(|e| e.file_type().map(|t| t.is_dir()).unwrap_or(false))
            .map(|e| e.path())
            .collect();
        versions.sort();
        if let Some(latest) = versions.last() {
            return Some(latest.clone());
        }
    }

    // 3. Check if ndk-build is on PATH and infer NDK location
    if let Ok(output) = std::process::Command::new("which")
        .arg("ndk-build")
        .output()
    {
        let path = String::from_utf8_lossy(&output.stdout).trim().to_string();
        // ndk-build lives in <ndk>/ndk-build
        let pb = PathBuf::from(&path).parent()?.to_path_buf();
        if pb.exists() {
            return Some(pb);
        }
    }

    // 4. ~/android-ndk (common manual install)
    let manual = home.join("android-ndk");
    if manual.exists() {
        return Some(manual);
    }

    None
}

/// The env- and filesystem-driven steps of [`find_ndk`], as a test seam:
/// explicit env overrides → Android Studio SDK dir (latest version) →
/// `~/android-ndk`. The `which ndk-build` PATH step of [`find_ndk`] is a
/// subprocess and is not modeled here (unifying it with [`crate::fsx::which`]
/// is follow-up F5 in the design doc).
///
/// [`find_ndk`] itself stays the verbatim copy; this core must be kept in
/// sync with its non-subprocess steps.
pub fn find_ndk_in(
    home: &Path,
    android_ndk_home: Option<&Path>,
    ndk_home: Option<&Path>,
) -> Option<PathBuf> {
    // 1. Explicit env vars
    if let Some(pb) = android_ndk_home {
        if pb.exists() {
            return Some(pb.to_path_buf());
        }
    }
    if let Some(pb) = ndk_home {
        if pb.exists() {
            return Some(pb.to_path_buf());
        }
    }

    // 2. Standard Android SDK/NDK locations
    // Android Studio default: ~/Android/Sdk/ndk/<version>/
    let sdk = home.join("Android").join("Sdk").join("ndk");
    if sdk.exists() {
        // Pick the latest version directory
        let mut versions: Vec<PathBuf> = std::fs::read_dir(&sdk)
            .ok()?
            .filter_map(|e| e.ok())
            .filter(|e| e.file_type().map(|t| t.is_dir()).unwrap_or(false))
            .map(|e| e.path())
            .collect();
        versions.sort();
        if let Some(latest) = versions.last() {
            return Some(latest.clone());
        }
    }

    // 4. ~/android-ndk (common manual install)
    let manual = home.join("android-ndk");
    if manual.exists() {
        return Some(manual);
    }

    None
}

/// Map CARGO_CFG_TARGET_ARCH to NDK arch name.
pub fn target_ndk_arch() -> &'static str {
    target_ndk_arch_for(&std::env::var("CARGO_CFG_TARGET_ARCH").unwrap_or_default())
}

/// Pure core of [`target_ndk_arch`]: the arch → NDK-arch table.
pub fn target_ndk_arch_for(arch: &str) -> &'static str {
    match arch {
        "aarch64" | "arm64" => "aarch64",
        "arm" | "armv7" => "arm",
        "x86_64" => "x86_64",
        "x86" | "i686" => "i686",
        "riscv64" => "riscv64",
        _ => "aarch64",
    }
}

/// Target triple prefix used by NDK clang (e.g., "aarch64-linux-android").
pub fn target_ndk_triple() -> String {
    target_ndk_triple_for(&std::env::var("CARGO_CFG_TARGET_ARCH").unwrap_or_default())
}

/// Pure core of [`target_ndk_triple`]: the arch → NDK target-triple table.
pub fn target_ndk_triple_for(arch: &str) -> String {
    match arch {
        "aarch64" | "arm64" => "aarch64-linux-android".to_string(),
        "arm" | "armv7" => "armv7a-linux-androideabi".to_string(),
        "x86_64" => "x86_64-linux-android".to_string(),
        "x86" | "i686" => "i686-linux-android".to_string(),
        "riscv64" => "riscv64-linux-android".to_string(),
        _ => "aarch64-linux-android".to_string(),
    }
}

/// NDK API level (minimum Android version). Default 24 (Android 7.0).
pub fn ndk_api_level() -> u32 {
    ndk_api_level_for(std::env::var("ANDROID_API_LEVEL").ok().as_deref())
}

/// Pure core of [`ndk_api_level`]: parse an `ANDROID_API_LEVEL` value,
/// defaulting to 24 (Android 7.0) on absent/unparseable input.
pub fn ndk_api_level_for(value: Option<&str>) -> u32 {
    value.and_then(|s| s.parse().ok()).unwrap_or(24)
}

/// Host platform directory name inside NDK prebuilt/.
pub fn ndk_host() -> &'static str {
    ndk_host_for(&std::env::var("CARGO_CFG_HOST_TRIPLE").unwrap_or_default())
}

/// Pure core of [`ndk_host`]: the host-triple → prebuilt-dir table.
pub fn ndk_host_for(host_triple: &str) -> &'static str {
    match host_triple {
        t if t.contains("linux") => "linux-x86_64",
        t if t.contains("darwin") || t.contains("macos") => "darwin-x86_64",
        t if t.contains("windows") => "windows-x86_64",
        _ => "linux-x86_64",
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Unique scratch dir under `TMPDIR` (hermetic: no env mutation, no
    /// repo writes). Callers remove it when done.
    fn scratch(tag: &str) -> PathBuf {
        let nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap()
            .as_nanos();
        let dir = std::env::temp_dir().join(format!(
            "cam-build-support-{tag}-{}-{nanos}",
            std::process::id()
        ));
        std::fs::create_dir_all(&dir).unwrap();
        dir
    }

    #[test]
    fn target_ndk_arch_table() {
        assert_eq!(target_ndk_arch_for("aarch64"), "aarch64");
        assert_eq!(target_ndk_arch_for("arm64"), "aarch64");
        assert_eq!(target_ndk_arch_for("arm"), "arm");
        assert_eq!(target_ndk_arch_for("armv7"), "arm");
        assert_eq!(target_ndk_arch_for("x86_64"), "x86_64");
        assert_eq!(target_ndk_arch_for("x86"), "i686");
        assert_eq!(target_ndk_arch_for("i686"), "i686");
        assert_eq!(target_ndk_arch_for("riscv64"), "riscv64");
        // Unknown arch falls back to aarch64.
        assert_eq!(target_ndk_arch_for("mips"), "aarch64");
        assert_eq!(target_ndk_arch_for(""), "aarch64");
    }

    #[test]
    fn target_ndk_triple_table() {
        assert_eq!(target_ndk_triple_for("aarch64"), "aarch64-linux-android");
        assert_eq!(target_ndk_triple_for("arm64"), "aarch64-linux-android");
        assert_eq!(target_ndk_triple_for("arm"), "armv7a-linux-androideabi");
        assert_eq!(target_ndk_triple_for("armv7"), "armv7a-linux-androideabi");
        assert_eq!(target_ndk_triple_for("x86_64"), "x86_64-linux-android");
        assert_eq!(target_ndk_triple_for("x86"), "i686-linux-android");
        assert_eq!(target_ndk_triple_for("i686"), "i686-linux-android");
        assert_eq!(target_ndk_triple_for("riscv64"), "riscv64-linux-android");
        // Unknown arch falls back to the aarch64 triple.
        assert_eq!(target_ndk_triple_for("mips"), "aarch64-linux-android");
    }

    #[test]
    fn ndk_host_table() {
        assert_eq!(ndk_host_for("x86_64-unknown-linux-gnu"), "linux-x86_64");
        assert_eq!(ndk_host_for("aarch64-linux-android"), "linux-x86_64");
        assert_eq!(ndk_host_for("aarch64-apple-darwin"), "darwin-x86_64");
        assert_eq!(ndk_host_for("x86_64-apple-macos"), "darwin-x86_64");
        assert_eq!(ndk_host_for("x86_64-pc-windows-msvc"), "windows-x86_64");
        // Unrecognized/empty host triple falls back to linux-x86_64.
        assert_eq!(ndk_host_for(""), "linux-x86_64");
    }

    #[test]
    fn ndk_api_level_parsing() {
        assert_eq!(ndk_api_level_for(None), 24);
        assert_eq!(ndk_api_level_for(Some("24")), 24);
        assert_eq!(ndk_api_level_for(Some("35")), 35);
        // Unparseable and empty values fall back to the default.
        assert_eq!(ndk_api_level_for(Some("abc")), 24);
        assert_eq!(ndk_api_level_for(Some("")), 24);
    }

    #[test]
    fn find_ndk_in_prefers_env_overrides() {
        let home = scratch("ndk-env");
        let explicit = scratch("ndk-explicit");
        let fallback = scratch("ndk-fallback");

        // ANDROID_NDK_HOME wins when it exists.
        assert_eq!(
            find_ndk_in(&home, Some(&explicit), Some(&fallback)),
            Some(explicit.clone())
        );
        // A stale ANDROID_NDK_HOME falls through to NDK_HOME.
        assert_eq!(
            find_ndk_in(&home, Some(&home.join("gone")), Some(&fallback)),
            Some(fallback.clone())
        );
        std::fs::remove_dir_all(&home).ok();
        std::fs::remove_dir_all(&explicit).ok();
        std::fs::remove_dir_all(&fallback).ok();
    }

    #[test]
    fn find_ndk_in_picks_latest_sdk_version() {
        let home = scratch("ndk-sdk");
        let sdk = home.join("Android").join("Sdk").join("ndk");
        std::fs::create_dir_all(sdk.join("25.1.1")).unwrap();
        std::fs::create_dir_all(sdk.join("29.0.0")).unwrap();
        // Non-directory entries must be ignored.
        std::fs::write(sdk.join("README.txt"), b"x").unwrap();

        assert_eq!(find_ndk_in(&home, None, None), Some(sdk.join("29.0.0")));
        std::fs::remove_dir_all(&home).ok();
    }

    #[test]
    fn find_ndk_in_manual_install_and_none() {
        let home = scratch("ndk-manual");
        // No SDK dir: ~/android-ndk is the manual-install fallback.
        assert_eq!(find_ndk_in(&home, None, None), None);
        std::fs::create_dir_all(home.join("android-ndk")).unwrap();
        assert_eq!(
            find_ndk_in(&home, None, None),
            Some(home.join("android-ndk"))
        );
        std::fs::remove_dir_all(&home).ok();
    }
}
