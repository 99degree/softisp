//! Build script for cam-mnn.
//!
//! The whole MNN build span moved here from `cam-isp`'s `build.rs` in backend
//! extraction C2 (see `docs/architecture/BACKEND_EXTRACTION_PLAN.md` §9.2):
//! the C++ wrapper compilation (`mnn_sys/*.cpp`), the `libMNN*.so` ABI copies,
//! the converter wrapper, the NDK linker setup and every `MNN_*` env var.
//! `cargo:rustc-link-lib`/`-search` propagate from this script to every final
//! artifact that links cam-mnn (the `libcam_mnn.so` cdylib itself, plus rlib
//! consumers like `cam-binder`/`softisp-anw` behind their `mnn` features);
//! `cargo:rustc-link-arg` only applies to cam-mnn's own link step, which is
//! exactly where the wrapper whole-archive flags belong.
//!
//! This move subsumes the deferred `cam-isp-cpp` build-support crate proposal:
//! the C++ span leaves `cam-isp`, and the stdlib auto-detect / compiler
//! selection half of that proposal lands here (class-7, see below).
//!
//! Native libraries are stored in a single canonical location:
//!   cam-rust/lib/<abi>/
//!
//! Supported ABIs:
//!   - aarch64-v8a   (Android arm64)
//!   - armeabi-v7a   (Android arm32)
//!   - x86_64        (Android x86_64)
//!   - x86           (Android x86)
//!   - aarch64       (Linux aarch64)
//!   - x86_64-linux  (Linux x86_64)
//!
//! Include priority:
//!   1. <repo>/third_party/MNN (symlink to the local MNN checkout) when present.
//!   2. $HOME/MNN (or MNN_DIR) when present — legacy local checkout.
//!   3. cam-mnn/vendor/mnn — checked-in fallback headers.
//!
//! Override with:
//!   MNN_DIR           — MNN source/build root (default: <repo>/third_party/MNN)
//!   MNN_INCLUDE_DIR   — MNN include directory (default: $MNN_DIR/include)
//!   MNN_LIB_DIR       — libMNN.so build directory (default: $MNN_DIR/build_isp)
//!   MNN_CONVERT_DIR   — libMNNConvertDeps.so build directory (default: $MNN_DIR/build_isp/tools/converter)
//!   MNN_CONVERT_INCLUDE_DIR — converter headers (default: $MNN_DIR/tools/converter/include)
//!   MNN_SCHEMA_DIR    — generated flatbuffer headers (default: $MNN_DIR/schema/current)
//!   MNN_PREBUILT_WRAPPER — prebuilt libmnn_wrapper.a to reuse instead of
//!                       compiling mnn_wrapper.cpp (for hosts without the MNN
//!                       source headers; check/clippy only, never for shipping)
//!   ANDROID_NDK_HOME  — Android NDK root (auto-detected from standard paths)

use std::path::{Path, PathBuf};

fn main() {
    // Give the cdylib a SONAME so the core can `dlopen` it by name. The shim
    // preloads `libcam_mnn.so` (memfd) before the core starts; the Android
    // linker registers a loaded library under its `DT_SONAME`, so without one
    // the name lookup fails even though the library is already mapped.
    println!("cargo:rustc-cdylib-link-arg=-Wl,-soname,libcam_mnn.so");

    // Emit rerun-if-changed for all env vars that affect the build
    println!("cargo:rerun-if-env-changed=MNN_DIR");
    // These were prefixed with `cargo:warning=`, which makes cargo print them
    // and ignore the directive entirely, so the build never re-ran when the
    // MNN paths changed.
    println!("cargo:rerun-if-env-changed=MNN_INCLUDE_DIR");
    println!("cargo:rerun-if-env-changed=MNN_LIB_DIR");
    println!("cargo:rerun-if-env-changed=MNN_CONVERT_DIR");
    println!("cargo:rerun-if-env-changed=ANDROID_NDK_HOME");
    let target_os = std::env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    eprintln!("[cam-mnn] build: MNN engine stack (target={target_os})");

    // Class-7 (docs/testing/20261210-ci-gate-repair.md): one C++ runtime per
    // link, chosen from what `libMNN.so` was actually built with. The CI MNN
    // libs are clang+libc++ while a default `cc` build on the runner uses
    // g++/libstdc++ — the two ABIs can never agree on mangled names across the
    // FFI boundary. Detect the stdlib and steer both the wrapper compilation
    // and the runtime `-l` emission; `None` keeps the historical default.
    let mnn_stdlib = detect_mnn_stdlib();

    link_mnn(mnn_stdlib);
    link_mnnconvert(mnn_stdlib);

    // No JNI library is linked: this crate ships the engine stack as
    // `libcam_mnn.so` plus the rlib surface its Rust consumers link.

    // Emit NDK linker flags for Android targets (liblog/libandroid/c++_shared
    // + sysroot search paths). The MNN wrapper references AHardwareBuffer and
    // the versioned liblog symbols, so the NDK runtime libs are always needed
    // on Android.
    #[cfg(target_os = "android")]
    setup_ndk_linker();
}

// ═══════════════════════════════════════════════════════════════════
//  Class-7: C++ stdlib auto-detection
// ═══════════════════════════════════════════════════════════════════

/// Detect which C++ standard library `libMNN.so` was built against, so the
/// wrapper TUs compile with the same one (one C++ runtime per link).
///
/// Primary signal: the runtime soname in the library's dynamic string table
/// (`libc++_shared.so`/`libc++.so` vs `libstdc++.so.6`). Fallback: mangled
/// inline-namespace markers — `NSt3__1` (desktop libc++), `NSt6__ndk1` (NDK
/// libc++), `NSt7__cxx11`/`St6vector` (libstdc++). Returns `None` when the
/// library is absent (e.g. `MNN_PREBUILT_WRAPPER` hosts) or inconclusive;
/// callers then keep the historical default.
fn detect_mnn_stdlib() -> Option<&'static str> {
    let lib = mnn_lib_src().join("libMNN.so");
    let bytes = std::fs::read(&lib).ok()?;
    // Rerun when the detected library changes underneath us.
    println!("cargo:rerun-if-changed={}", lib.display());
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
/// NDK/Termux clang++ (libc++) is already selected by [`setup_cc_for_android`];
/// on Linux hosts a libc++-built MNN needs `-stdlib=libc++` and a compiler
/// that supports it, while libstdc++ (or an unknown stdlib) keeps the host
/// default.
fn apply_stdlib_flags(build: &mut cc::Build, mnn_stdlib: Option<&'static str>) {
    let target_os = std::env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    if target_os == "android" {
        return; // setup_cc_for_android owns the compiler choice there
    }
    if mnn_stdlib == Some("libc++") {
        // clang++ (the toolchain MNN's CI build used) when available; g++ also
        // accepts -stdlib=libc++ when libc++-dev is installed, so an explicit
        // CXX or the host default are acceptable fallbacks — cc::Build picks
        // its own default when nothing is set here.
        let compiler = std::env::var_os("CXX")
            .map(PathBuf::from)
            .or_else(|| which("clang++"))
            .or_else(|| which("g++"));
        if let Some(compiler) = compiler {
            build.compiler(&compiler);
        }
        build.flag("-stdlib=libc++");
        eprintln!(
            "[cam-mnn] libMNN.so is libc++-built: compiling wrapper units with -stdlib=libc++"
        );
    }
    // libstdc++ / unknown: host default compiler, no extra flags (the
    // historical behavior).
}

/// Minimal `which` for the compiler probe (the build script has no `which`
/// dependency).
fn which(prog: &str) -> Option<PathBuf> {
    let path = std::env::var_os("PATH")?;
    std::env::split_paths(&path)
        .map(|dir| dir.join(prog))
        .find(|p| p.is_file())
}

// ═══════════════════════════════════════════════════════════════════
//  Android NDK linker setup
// ═══════════════════════════════════════════════════════════════════

/// Emit `cargo:rustc-link-lib` and `cargo:rustc-link-search` for the NDK
/// sysroot libraries when cross-compiling for Android. This ensures the
/// linker can find libc++, liblog, libandroid, etc.
#[allow(dead_code)]
fn setup_ndk_linker() {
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
fn find_ndk() -> Option<PathBuf> {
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

/// Map CARGO_CFG_TARGET_ARCH to NDK arch name.
#[allow(dead_code)]
fn target_ndk_arch() -> &'static str {
    match std::env::var("CARGO_CFG_TARGET_ARCH")
        .unwrap_or_default()
        .as_str()
    {
        "aarch64" | "arm64" => "aarch64",
        "arm" | "armv7" => "arm",
        "x86_64" => "x86_64",
        "x86" | "i686" => "i686",
        "riscv64" => "riscv64",
        _ => "aarch64",
    }
}

/// Target triple prefix used by NDK clang (e.g., "aarch64-linux-android").
#[allow(dead_code)]
fn target_ndk_triple() -> String {
    match std::env::var("CARGO_CFG_TARGET_ARCH")
        .unwrap_or_default()
        .as_str()
    {
        "aarch64" | "arm64" => "aarch64-linux-android".to_string(),
        "arm" | "armv7" => "armv7a-linux-androideabi".to_string(),
        "x86_64" => "x86_64-linux-android".to_string(),
        "x86" | "i686" => "i686-linux-android".to_string(),
        "riscv64" => "riscv64-linux-android".to_string(),
        _ => "aarch64-linux-android".to_string(),
    }
}

/// NDK API level (minimum Android version). Default 24 (Android 7.0).
fn ndk_api_level() -> u32 {
    std::env::var("ANDROID_API_LEVEL")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(24)
}

/// Host platform directory name inside NDK prebuilt/.
fn ndk_host() -> &'static str {
    match std::env::var("CARGO_CFG_HOST_TRIPLE")
        .unwrap_or_default()
        .as_str()
    {
        t if t.contains("linux") => "linux-x86_64",
        t if t.contains("darwin") || t.contains("macos") => "darwin-x86_64",
        t if t.contains("windows") => "windows-x86_64",
        _ => "linux-x86_64",
    }
}

// ═══════════════════════════════════════════════════════════════════
//  ABI directory mapping
// ═══════════════════════════════════════════════════════════════════

#[allow(dead_code)]
fn abi_dir() -> PathBuf {
    repo_root().join("lib").join(abi_suffix())
}

/// Map Rust target arch to Android/Linux ABI directory name.
///
/// Android NDK convention:
///   aarch64     → aarch64-v8a
///   arm         → armeabi-v7a
///   x86_64      → x86_64
///   x86 / i686  → x86
///   riscv64     → riscv64
///
/// Linux (non-Android):
///   aarch64     → aarch64
///   x86_64      → x86_64
#[allow(dead_code)]
fn abi_suffix() -> String {
    let arch = std::env::var("CARGO_CFG_TARGET_ARCH").unwrap_or_default();
    let os = std::env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();

    if os == "android" {
        match arch.as_str() {
            "aarch64" | "arm64" => "aarch64-v8a".to_string(),
            "arm" | "armv7" => "armeabi-v7a".to_string(),
            "x86_64" => "x86_64".to_string(),
            "x86" | "i686" => "x86".to_string(),
            "riscv64" => "riscv64".to_string(),
            other => {
                eprintln!(
                    "warning: unknown Android ABI arch '{}', defaulting to armeabi-v7a",
                    other
                );
                "armeabi-v7a".to_string()
            }
        }
    } else {
        // Linux / macOS / other
        match arch.as_str() {
            "aarch64" | "arm64" => "aarch64".to_string(),
            "x86_64" => "x86_64".to_string(),
            "x86" | "i686" => "x86".to_string(),
            other => other.to_string(),
        }
    }
}

// ═══════════════════════════════════════════════════════════════════
//  MNN / converter linking
// ═══════════════════════════════════════════════════════════════════

fn link_mnn(mnn_stdlib: Option<&'static str>) {
    let abi_dir = abi_dir();
    let mnn_include = mnn_include_dir();

    copy_if_newer(&mnn_lib_src().join("libMNN.so"), &abi_dir.join("libMNN.so"));
    // Also copy companion shared libraries from their build locations
    let mnn_root = mnn_dir();
    copy_if_newer(
        &mnn_root.join("build_isp/libMNN_Vulkan.so"),
        &abi_dir.join("libMNN_Vulkan.so"),
    );
    copy_if_newer(
        &mnn_root.join("build_isp/libMNN_Express.so"),
        &abi_dir.join("libMNN_Express.so"),
    );
    copy_if_newer(
        &mnn_root.join("build_isp/tools/converter/libMNNConvertDeps.so"),
        &abi_dir.join("libMNNConvertDeps.so"),
    );
    copy_if_newer(
        &mnn_lib_src().join("source/backend/vulkan/libMNN_Vulkan.so"),
        &abi_dir.join("libMNN_Vulkan.so"),
    );

    let wrapper_src = Path::new("mnn_sys/mnn_wrapper.cpp");
    let wrapper_hdr = Path::new("mnn_sys/mnn_wrapper.h");

    // Reuse a prebuilt wrapper when the MNN source headers are unavailable.
    // The wrapper is just FFI glue, so a stale copy still type-checks the Rust
    // side; it must never be used to produce a shipped library.
    let prebuilt_wrapper = std::env::var_os("MNN_PREBUILT_WRAPPER")
        .map(PathBuf::from)
        .or_else(|| {
            // No MNN checkout: fall back to the wrapper archived by the last
            // MNN build, if there is one. The vendored fallback headers are
            // not enough - the wrapper needs the checkout's generated schema.
            let archived = abi_dir.join("libmnn_wrapper.a");
            (!mnn_root.exists() && archived.exists()).then_some(archived)
        });
    if let Some(prebuilt) = prebuilt_wrapper {
        println!("cargo:rerun-if-env-changed=MNN_PREBUILT_WRAPPER");
        println!(
            "cargo:warning=reusing prebuilt MNN wrapper {} (check-only; do not ship)",
            prebuilt.display()
        );
        let out_dir = PathBuf::from(std::env::var("OUT_DIR").unwrap());
        std::fs::copy(&prebuilt, out_dir.join("libmnn_wrapper.a")).unwrap_or_else(|e| {
            panic!(
                "failed to copy MNN_PREBUILT_WRAPPER {}: {e}",
                prebuilt.display()
            )
        });
        println!("cargo:rustc-link-search=native={}", out_dir.display());
    } else if wrapper_src.exists() && wrapper_hdr.exists() {
        println!("cargo:rerun-if-changed=mnn_sys/mnn_wrapper.cpp");
        println!("cargo:rerun-if-changed=mnn_sys/mnn_wrapper.h");

        let out_dir = PathBuf::from(std::env::var("OUT_DIR").unwrap());
        let mut build = cc::Build::new();
        build
            .cpp(true)
            .std("c++17")
            .file(wrapper_src)
            .include(&mnn_include)
            // Backend.hpp / TensorUtils.hpp are private MNN headers; the tensor
            // re-acquire path needs them to drop and rebuild the cached Vulkan
            // import without a full session resize. Their includes need the
            // core, generated schema, and flatbuffers paths.
            .include(mnn_root.join("source"))
            .include(mnn_root.join("source/core"))
            .include(mnn_root.join("schema/current"))
            .include(mnn_root.join("3rd_party/flatbuffers/include"));

        // Class-7: match libMNN.so's C++ stdlib on Linux hosts (no-op on
        // Android — setup_cc_for_android owns the compiler there).
        apply_stdlib_flags(&mut build, mnn_stdlib);

        // Android NDK cross-compilation: set compiler flags
        setup_cc_for_android(&mut build);

        build.compile("mnn_wrapper");

        std::fs::create_dir_all(&abi_dir).ok();
        let src = out_dir.join("libmnn_wrapper.a");
        let dst = abi_dir.join("libmnn_wrapper.a");
        if src.exists() {
            std::fs::copy(&src, &dst).ok();
            println!("cargo:rerun-if-changed={}", dst.display());
        }
    }

    // Compile weak Vulkan stubs for official MNN compatibility
    let stubs_src = Path::new("mnn_sys/mnn_vulkan_stubs.cpp");
    if stubs_src.exists() {
        println!("cargo:rerun-if-changed=mnn_sys/mnn_vulkan_stubs.cpp");
        let out_dir = PathBuf::from(std::env::var("OUT_DIR").unwrap());
        let mut build = cc::Build::new();
        build.cpp(true).std("c++17").file(stubs_src);
        apply_stdlib_flags(&mut build, mnn_stdlib);
        setup_cc_for_android(&mut build);
        build.compile("mnn_vulkan_stubs");
        let src = out_dir.join("libmnn_vulkan_stubs.a");
        let dst = abi_dir.join("libmnn_vulkan_stubs.a");
        if src.exists() {
            std::fs::copy(&src, &dst).ok();
        }
    }

    // Compile Vulkan initialization helper to force MNN Vulkan backend registration
    let vulkan_init_src = Path::new("mnn_sys/mnn_vulkan_init.cpp");
    if vulkan_init_src.exists() {
        println!("cargo:rerun-if-changed=mnn_sys/mnn_vulkan_init.cpp");
        let out_dir = PathBuf::from(std::env::var("OUT_DIR").unwrap());
        let mut build = cc::Build::new();
        build.cpp(true).std("c++17").file(vulkan_init_src);
        // Add MNN include directory
        let mnn_include = mnn_include_dir();
        build.include(&mnn_include);
        apply_stdlib_flags(&mut build, mnn_stdlib);
        setup_cc_for_android(&mut build);
        build.compile("mnn_vulkan_init");
        let src = out_dir.join("libmnn_vulkan_init.a");
        let dst = abi_dir.join("libmnn_vulkan_init.a");
        if src.exists() {
            std::fs::copy(&src, &dst).ok();
        }
    }

    println!("cargo:rustc-link-search=native={}", abi_dir.display());
    // Also search MNN_LIB_DIR directly
    let mnn_lib = mnn_lib_src();
    println!("cargo:rustc-link-search=native={}", mnn_lib.display());
    // Link static libraries with --whole-archive to preserve constructors
    // Must wrap the static libs with --whole-archive/--no-whole-archive in the link command
    // Use -Wl,-whole-archive -lmnn_wrapper -Wl,-no-whole-archive pattern
    println!("cargo:rustc-link-arg=-Wl,--whole-archive");
    println!("cargo:rustc-link-lib=static=mnn_wrapper");
    println!("cargo:rustc-link-lib=static=mnn_vulkan_stubs");
    println!("cargo:rustc-link-lib=static=mnn_vulkan_init");
    println!("cargo:rustc-link-arg=-Wl,--no-whole-archive");
    // Export dynamic symbols from static libraries so MNNConvertDeps can find them
    println!("cargo:rustc-link-arg=-Wl,--export-dynamic");
    // MNN's prebuilt libraries were built against the platform liblog, so their
    // undefined symbols are versioned (`__android_log_print@LIBLOG`). The NDK
    // sysroot ships an *unversioned* stub liblog.so, and lld refuses to leave a
    // versioned reference unresolved in a shared library by default — the link
    // fails with "undefined reference: __android_log_print@LIBLOG (disallowed
    // by --no-allow-shlib-undefined)".
    //
    // The runtime is not the problem: the device's /system/lib64/liblog.so does
    // define LIBLOG, so the reference resolves fine at load time. This only
    // relaxes the *link-time* check for symbols coming from the prebuilt .so
    // files; symbols this crate itself needs are still resolved normally.
    println!("cargo:rustc-link-arg=-Wl,--allow-shlib-undefined");
    println!("cargo:rustc-link-lib=MNN");
    println!("cargo:rustc-link-lib=MNN_Vulkan");
    println!("cargo:rustc-link-lib=MNN_Express");
    // Link C++ standard library: libc++_shared on Android, and on Linux hosts
    // the runtime libMNN.so was built against (class-7 auto-detect; the
    // historical `-lstdc++` stays the default for libstdc++/unknown builds).
    let target_os = std::env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    if target_os == "android" {
        println!("cargo:rustc-link-lib=c++_shared");
    } else if mnn_stdlib == Some("libc++") {
        println!("cargo:rustc-link-lib=c++");
        println!("cargo:rustc-link-lib=c++abi");
    } else {
        println!("cargo:rustc-link-lib=stdc++");
    }
    // rpath is emitted by the final-link owner (anw/build.rs for the APK);
    // this crate's cdylib is dlopened by the shim, which preloads the MNN
    // runtime, so no rpath is emitted here.
}

/// Link MNNConvertDeps (model conversion support).
/// Compiles mnn_convert_api.cpp for buffer-based ONNX→MNN conversion.
/// This is a small C++ wrapper around libMNNConvertDeps.so that provides
/// memory-to-memory conversion via memfd-backed temp files.
fn link_mnnconvert(mnn_stdlib: Option<&'static str>) {
    let abi_dir = abi_dir();
    let mnn_include = mnn_include_dir();
    let convert_include = mnn_convert_include_dir();

    let conv_src = Path::new("mnn_sys/mnn_convert_api.cpp");
    if conv_src.exists() {
        println!("cargo:rerun-if-changed=mnn_sys/mnn_convert_api.cpp");

        let out_dir = PathBuf::from(std::env::var("OUT_DIR").unwrap());
        let mut build = cc::Build::new();
        build
            .cpp(true)
            .std("c++17")
            .file(conv_src)
            .include(&mnn_include)
            .include(&convert_include)
            .include(mnn_schema_dir())
            .include(vendor_mnn_dir().join("3rd_party/flatbuffers/include"));

        // `MNN_HAS_PRESERVE_INPUT_TYPE` is a *C preprocessor* guard around
        // `config.preserveInputType` in mnn_convert_api.cpp. Emitting it as
        // `cargo:rustc-cfg` (what this detection used to do) only sets a Rust
        // cfg and left the field unwritten, so the converter widened the
        // INT16 RAW head input to FLOAT32 while `isp.unpack16_blc_normal_cfa`
        // declares `int16_t in_data[]` — the shader then read float bytes as
        // int16 and the quad came back as `mantissa halves / sensor_max`.
        let config_hpp = convert_include.join("config.hpp");
        println!("cargo:rerun-if-changed={}", config_hpp.display());
        if let Ok(content) = std::fs::read_to_string(&config_hpp) {
            if content.contains("preserveInputType") {
                build.define("MNN_HAS_PRESERVE_INPUT_TYPE", "1");
            }
        }

        // Class-7: match libMNN.so's C++ stdlib on Linux hosts.
        apply_stdlib_flags(&mut build, mnn_stdlib);

        setup_cc_for_android(&mut build);
        build.compile("mnn_convert_api");

        let src = out_dir.join("libmnn_convert_api.a");
        let dst = abi_dir.join("libmnn_convert_api.a");
        if src.exists() {
            std::fs::copy(&src, &dst).ok();
        }
    }

    println!("cargo:rustc-link-search=native={}", abi_dir.display());
    println!("cargo:rustc-link-lib=static=mnn_convert_api");
    // MNNConvertDeps depends on MNN_Express for Eltwise registration symbols
    println!("cargo:rustc-link-lib=MNN_Express");
    println!("cargo:rustc-link-lib=MNNConvertDeps");
}

// ═══════════════════════════════════════════════════════════════════
//  cc::Build Android cross-compilation setup
// ═══════════════════════════════════════════════════════════════════

/// Configure cc::Build for Android NDK cross-compilation.
/// Sets the target, sysroot, and compiler flags.
#[allow(dead_code)]
fn setup_cc_for_android(build: &mut cc::Build) {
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

// ═══════════════════════════════════════════════════════════════════
//  Path helpers
// ═══════════════════════════════════════════════════════════════════

#[allow(dead_code)]
fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("cam-mnn must live under repo root")
        .to_path_buf()
}

#[allow(dead_code)]
fn mnn_dir() -> PathBuf {
    if let Ok(path) = std::env::var("MNN_DIR") {
        PathBuf::from(path)
    } else {
        let subproject = repo_root().join("third_party/MNN");
        if subproject.exists() {
            subproject
        } else {
            let home = std::env::var("HOME").expect("HOME must be set");
            PathBuf::from(home).join("MNN")
        }
    }
}

#[allow(dead_code)]
fn vendor_mnn_dir() -> PathBuf {
    Path::new("vendor/mnn").to_path_buf()
}

#[allow(dead_code)]
fn mnn_include_dir() -> PathBuf {
    std::env::var_os("MNN_INCLUDE_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            let primary = mnn_dir().join("include");
            if primary.exists() {
                primary
            } else {
                vendor_mnn_dir().join("include")
            }
        })
}

#[allow(dead_code)]
fn mnn_convert_include_dir() -> PathBuf {
    // Prefer the checked-in vendored converter headers: they are pinned to the
    // ABI of the checked-in libMNNConvertDeps.so (lib/aarch64-v8a). The live
    // $MNN_DIR/tools/converter/include can drift from that .so (e.g. MNN
    // upstream removing modelConfig fields), which corrupts the wrapper's
    // modelConfig layout and crashes in the .so's destructor.
    std::env::var_os("MNN_CONVERT_INCLUDE_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            let vendored = vendor_mnn_dir().join("mnnconvert/include/converter");
            if vendored.exists() {
                vendored
            } else {
                let primary = mnn_dir().join("tools/converter/include");
                if primary.exists() {
                    primary
                } else {
                    vendor_mnn_dir().join("tools/converter/include")
                }
            }
        })
}

#[allow(dead_code)]
fn mnn_schema_dir() -> PathBuf {
    std::env::var_os("MNN_SCHEMA_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| {
            let primary = mnn_dir().join("schema/current");
            if primary.exists() {
                primary
            } else {
                vendor_mnn_dir().join("schema/current")
            }
        })
}

#[allow(dead_code)]
fn mnn_lib_src() -> PathBuf {
    std::env::var_os("MNN_LIB_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| mnn_dir().join("build_isp"))
}

#[allow(dead_code)]
fn mnn_convert_lib_src() -> PathBuf {
    std::env::var_os("MNN_CONVERT_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| mnn_dir().join("build_isp/tools/converter"))
}

#[allow(dead_code)]
fn copy_if_newer(src: &Path, dst: &Path) {
    if !src.exists() {
        eprintln!(
            "warning: MNN artifact not found, leaving existing copy: {}",
            src.display()
        );
        return;
    }
    if dst.exists() {
        let src_time = src.metadata().and_then(|m| m.modified()).ok();
        let dst_time = dst.metadata().and_then(|m| m.modified()).ok();
        if let (Some(src_time), Some(dst_time)) = (src_time, dst_time) {
            if src_time <= dst_time {
                return;
            }
        }
    }
    if let Some(parent) = dst.parent() {
        std::fs::create_dir_all(parent).ok();
    }
    std::fs::copy(src, dst).ok();
    println!("cargo:rerun-if-changed={}", src.display());
}
