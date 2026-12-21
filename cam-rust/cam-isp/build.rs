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

use cam_build_support::abi::abi_dir;
#[cfg(feature = "ort")]
use cam_build_support::ndk::setup_ndk_linker;
#[cfg(feature = "ort")]
use std::path::PathBuf;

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
