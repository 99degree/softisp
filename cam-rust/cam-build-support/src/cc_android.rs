//! `cc::Build` Android cross-compile setup (the Termux-vs-NDK branch).

use std::path::PathBuf;

use crate::ndk::{find_ndk, ndk_api_level, ndk_host, target_ndk_triple};

/// Configure cc::Build for Android NDK cross-compilation.
/// Sets the target, sysroot, and compiler flags.
pub fn setup_cc_for_android(build: &mut cc::Build) {
    let target_os = std::env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    if target_os != "android" {
        return;
    }

    let host = std::env::var("CARGO_CFG_HOST_TRIPLE")
        .unwrap_or_else(|_| std::env::var("HOST").unwrap_or_default());
    eprintln!(
        "setup_cc_for_android: target_os = {}, host = {}",
        target_os, host
    );
    if host.contains("android") {
        // Building for Android on an Android host (e.g., Termux): use clang++
        // (the system g++ wrapper rejects versioned target triples like
        // `aarch64-linux-android-24`). The Termux clang requires a *versioned*
        // target triple (`aarch64-linux-android24`, not bare
        // `aarch64-linux-android`) — otherwise its system headers reject
        // "Unversioned target triples are not supported!".
        //
        // `build.target()` must stay a valid rustc target triple (unversioned),
        // while `--target` (passed to clang) gets the versioned triple.
        let target_triple = std::env::var("TARGET").unwrap_or_default();
        let api = ndk_api_level();
        // clang wants `--target=aarch64-linux-android24` (API level concatenated,
        // not hyphen-separated). `build.target()` stays unversioned for rustc.
        let versioned = format!("{}{}", target_triple, api);
        let clangpp = std::env::var_os("CXX")
            .map(PathBuf::from)
            .unwrap_or_else(|| PathBuf::from("/data/data/com.termux/files/usr/bin/clang++"));
        if clangpp.exists() {
            build.compiler(&clangpp);
        }
        build.target(&target_triple);
        build.flag(format!("--target={}", versioned));
        // Point at the Termux sysroot so android/hardware_buffer.h etc. resolve.
        let sysroot = match std::env::var_os("ANDROID_SYSROOT") {
            Some(v) => PathBuf::from(v),
            None => PathBuf::from("/data/data/com.termux/files/usr/sysroot"),
        };
        if sysroot.exists() {
            build.flag(format!("--sysroot={}", sysroot.display()));
        }
        return;
    }

    // Otherwise, we are cross-compiling for Android from a non-Android host: use the NDK toolchain.
    eprintln!(
        "setup_cc_for_android: target_os={}, host={}",
        target_os, host
    );
    let ndk = match find_ndk() {
        Some(p) => p,
        None => {
            eprintln!("warning: NDK not found for cc::Build setup");
            return;
        }
    };

    let host_triple = ndk_host();
    let toolchain = ndk
        .join("toolchains")
        .join("llvm")
        .join("prebuilt")
        .join(host_triple);
    let triple = target_ndk_triple();
    let api = ndk_api_level();

    // Use NDK's clang as the C++ compiler
    let clangpp = toolchain
        .join("bin")
        .join(format!("{}{}-clang++", triple, api));
    if clangpp.exists() {
        build.compiler(&clangpp);
        eprintln!("cc::Build compiler: {}", clangpp.display());
    } else {
        // Fallback: try without API level suffix (NDK r23+)
        let clangpp_fallback = toolchain.join("bin").join(format!("{}-clang++", triple));
        if clangpp_fallback.exists() {
            build.compiler(&clangpp_fallback);
            eprintln!(
                "cc::Build compiler (fallback): {}",
                clangpp_fallback.display()
            );
        }
    }

    // Set target for cc crate
    let target_triple = std::env::var("TARGET").unwrap_or_default();
    build.target(&target_triple);

    // Sysroot
    let sysroot = toolchain.join("sysroot");
    if sysroot.exists() {
        build.flag(format!("--sysroot={}", sysroot.display()));
    }
}
