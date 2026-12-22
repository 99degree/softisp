//! Build script for cam-vulkan.
//!
//! Compiles the `direct_vulkan/` C++ wrapper (`direct_vulkan.cpp`) into the
//! engine link unit and links the loader + Vulkan. The C++ source and the
//! SPIR-V/`.inc` shader artifacts live in `direct_vulkan/` next to this crate
//! root; the 19 `rerun-if-changed` lines below track them.
//!
//! The NDK/cc/Android helpers come from `cam-build-support` (a leaf build-support
//! crate) instead of being copied here — see the cam-mnn follow-up for a
//! possible shared `cam-isp-cpp` crate, but duplication was avoided by
//! re-using the landed crate.

use cam_build_support::{abi::abi_dir, cc_android::setup_cc_for_android, ndk::setup_ndk_linker};

fn main() {
    println!("cargo:rerun-if-env-changed=ANDROID_NDK_HOME");
    let target_os = std::env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    eprintln!("[cam-vulkan] build: main entry for direct Vulkan engine (target={target_os})");

    link_direct_vulkan();

    // Runtime search paths cover every environment this crate is built for:
    //   $ORIGIN      APK nativeLibraryDir (install-specific private app storage)
    //   <repo>/lib   Termux / source-tree build
    //   /system,/vendor,APEX  Android platform libs
    //   /usr/lib*    generic Linux libs
    // Order matters: the APK's own bundled libs must win over system copies.
    let abi_dir = abi_dir();
    // The shim preloads this cdylib from a memfd and the core then resolves it
    // with `dlopen("libcam_vulkan.so")`: without a SONAME the preloaded copy is
    // registered under its staging path only and the by-name dlopen fails.
    println!("cargo:rustc-cdylib-link-arg=-Wl,-soname,libcam_vulkan.so");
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
        setup_ndk_linker();
    }
}

// ═════════════════════════════════════════════════════════════════════
//  direct_vulkan linking (moved verbatim from cam-isp/build.rs)
// ═════════════════════════════════════════════════════════════════════

fn link_direct_vulkan() {
    println!("cargo:rerun-if-changed=direct_vulkan/direct_vulkan.cpp");
    println!("cargo:rerun-if-changed=direct_vulkan/raw16_bgra.comp");
    println!("cargo:rerun-if-changed=direct_vulkan/raw16_bgra.spv");
    println!("cargo:rerun-if-changed=direct_vulkan/raw16_bgra_spv.inc");
    println!("cargo:rerun-if-changed=direct_vulkan/raw16_bgra_image.comp");
    println!("cargo:rerun-if-changed=direct_vulkan/raw16_bgra_image.spv");
    println!("cargo:rerun-if-changed=direct_vulkan/raw16_bgra_image_spv.inc");
    println!("cargo:rerun-if-changed=direct_vulkan/raw16_bgra_strided.comp");
    println!("cargo:rerun-if-changed=direct_vulkan/raw16_bgra_strided.spv");
    println!("cargo:rerun-if-changed=direct_vulkan/raw16_bgra_strided_spv.inc");
    println!("cargo:rerun-if-changed=direct_vulkan/stats.comp");
    println!("cargo:rerun-if-changed=direct_vulkan/stats.spv");
    println!("cargo:rerun-if-changed=direct_vulkan/stats_spv.inc");
    println!("cargo:rerun-if-changed=direct_vulkan/stats_image_in.comp");
    println!("cargo:rerun-if-changed=direct_vulkan/stats_image_in.spv");
    println!("cargo:rerun-if-changed=direct_vulkan/stats_image_in_spv.inc");
    println!("cargo:rerun-if-changed=direct_vulkan/isp_image_in.comp");
    println!("cargo:rerun-if-changed=direct_vulkan/isp_image_in.spv");
    println!("cargo:rerun-if-changed=direct_vulkan/isp_image_in_spv.inc");
    println!("cargo:rerun-if-changed=direct_vulkan/raw16_repack.comp");
    println!("cargo:rerun-if-changed=direct_vulkan/raw16_repack.spv");
    println!("cargo:rerun-if-changed=direct_vulkan/raw16_repack_spv.inc");

    let mut build = cc::Build::new();
    build
        .cpp(true)
        .std("c++17")
        .file("direct_vulkan/direct_vulkan.cpp");
    setup_cc_for_android(&mut build);
    build.compile("direct_vulkan");

    let target_os = std::env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    if target_os == "android" {
        // Bind the final cdylib to the project loader. The link-time name is
        // libsoftisp_vulkan.so (built by anw/build.rs into cam-rust/lib/<abi>)
        // but its SONAME is vulkan.system.so, so DT_NEEDED records
        // vulkan.system.so and resolves to the wrapper the shim preselected.
        // The APK must never DT_NEED the platform loader's name: a bundled
        // libvulkan.so would shadow /system/lib64/libvulkan.so for the whole
        // process, and the project loader is what hands off to the Adreno HAL.
        println!("cargo:rustc-link-search=native={}", abi_dir().display());
        println!("cargo:rustc-link-lib=softisp_vulkan");
        println!("cargo:rustc-link-lib=c++_shared");
        // No -landroid: direct_vulkan.cpp resolves AHardwareBuffer entry
        // points against the device's libandroid.so at runtime (dlsym), so the
        // cdylib must not carry an undefined AHardwareBuffer_* symbol. The
        // NDK stub is the API-24 libandroid.so, which predates AHB (API 26);
        // linking it added nothing under --as-needed and only hid the missing
        // DT_NEEDED behind a patchelf bandaid. The cam-vulkan integration
        // tests that call AHB allocate/release themselves declare
        // #[link(name = "android")] in the test file.
    } else {
        // Desktop Linux: link the system loader from libvulkan-dev.
        println!("cargo:rustc-link-lib=vulkan");
        println!("cargo:rustc-link-lib=stdc++");
    }
}
