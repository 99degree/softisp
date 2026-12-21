//! Build script for cam-isp.
//!
//! Native libraries are stored in a single canonical location:
//!   cam-rust/lib/<abi>/
//!
//! Supported ABIs:
//!   - aarch64-v8a   (Android arm64)
//!   - armeabi-v7a   (Android arm32)
//!   - x86_64        (Android x86_64)
//!   - x86            (Android x86)
//!   - aarch64       (Linux aarch64)
//!   - x86_64-linux  (Linux x86_64)
//!
//! The whole MNN build span (C++ wrapper compilation, `libMNN*.so` ABI copies,
//! `MNN_*` env vars, the `MNN_PREBUILT_WRAPPER` fallback) moved to
//! `cam-mnn/build.rs` in backend extraction C2 — this script keeps only the
//! ORT link.
//!
//! Override with:
//!   ORT_LIB_DIR       — path to prebuilt libonnxruntime.so directory
//!   ANDROID_NDK_HOME  — Android NDK root (auto-detected from standard paths)

use std::path::{Path, PathBuf};

fn main() {
    // Emit rerun-if-changed for all env vars that affect the build
    println!("cargo:rerun-if-env-changed=ANDROID_NDK_HOME");
    let target_os = std::env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    eprintln!("[cam-isp] build: main entry for ISP engine (target={target_os})");

    #[cfg(feature = "ort")]
    link_onnxruntime();

    // No JNI library is linked: the app has no Java layer, and the crate
    // exposes only the C ABI in `cabi.rs` plus the Rust entry points.

    // Runtime search paths cover every environment this crate is built for:
    //   $ORIGIN      APK nativeLibraryDir (install-specific private app storage)
    //   <repo>/lib   Termux / source-tree build
    //   /system,/vendor,APEX  Android platform libs
    //   /usr/lib*    generic Linux libs
    // Order matters: the APK's own bundled libs must win over system copies.
    let abi_dir = abi_dir();
    println!("cargo:rustc-link-arg=-Wl,-rpath,$ORIGIN");
    // Relative to the private nativeLibraryDir: cover both ABI directory names
    // in case a future APK keeps libs in an ABI subdir instead of flat.
    println!("cargo:rustc-link-arg=-Wl,-rpath,$ORIGIN/lib/arm64-v8a");
    println!("cargo:rustc-link-arg=-Wl,-rpath,$ORIGIN/lib/aarch64-v8a");
    println!("cargo:rustc-link-arg=-Wl,-rpath,{}", abi_dir.display());
    println!("cargo:rustc-link-arg=-Wl,-rpath,/system/lib64");
    println!("cargo:rustc-link-arg=-Wl,-rpath,/vendor/lib64");
    println!("cargo:rustc-link-arg=-Wl,-rpath,/apex/com.android.runtime/lib64/bionic");
    println!("cargo:rustc-link-arg=-Wl,-rpath,/usr/lib");
    println!("cargo:rustc-link-arg=-Wl,-rpath,/usr/lib64");
    println!("cargo:rustc-link-arg=-Wl,-rpath,/usr/local/lib");

    // Emit NDK linker flags for Android targets
    #[cfg(target_os = "android")]
    {
        // Direct Vulkan imports AHardwareBuffer handles through libandroid just
        // like the ORT bridge needs the NDK runtime libraries. (The MNN stack
        // that also needed these moved to `cam-mnn/build.rs` in C2.)
        #[cfg(feature = "ort")]
        {
            setup_ndk_linker();
        }
    }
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

    // These are needed by every Android linkage that pulls in cam-isp, not only
    // by builds where an NDK sysroot was found. In particular the host-targeted
    // ignored MNN probes call the ANativeWindow C ABI and need `-landroid`
    // even when no local NDK checkout is configured.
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
        // first makes `-lc` resolve to `libc.a` and statically embeds bionic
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
///   x86_64     → x86_64
///   x86 / i686 → x86
///   riscv64    → riscv64
///
/// Linux (non-Android):
///   aarch64     → aarch64
///   x86_64     → x86_64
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

#[cfg(feature = "ort")]
fn link_onnxruntime() {
    let abi_dir = abi_dir();
    println!(
        "cargo:rerun-if-changed={}/libonnxruntime.so",
        abi_dir.display()
    );
    let ort_lib_dir = std::env::var_os("ORT_LIB_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| abi_dir.clone());
    println!("cargo:rustc-link-search=native={}", ort_lib_dir.display());
    println!("cargo:rustc-link-lib=onnxruntime");
}

// ═══════════════════════════════════════════════════════════════════
//  Path helpers
// ═══════════════════════════════════════════════════════════════════

#[allow(dead_code)]
fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("cam-isp must live under repo root")
        .to_path_buf()
}
