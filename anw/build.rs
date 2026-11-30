use std::os::unix::fs::PermissionsExt;
use std::path::{Path, PathBuf};
use std::process::Command;

fn main() {
    println!("cargo:rerun-if-changed=build.rs");

    // This is the final cdylib link step, so it needs its own rpath entries:
    // dependency build scripts do not propagate cargo:rustc-link-arg here.
    // $ORIGIN is the APK's install-specific nativeLibraryDir, where MNN's
    // bundled .so files live; it must come before any system path.
    println!("cargo:rustc-link-arg=-Wl,-rpath,$ORIGIN");
    // Relative to the private nativeLibraryDir: cover both ABI directory names
    // in case a future APK keeps libs in an ABI subdir instead of flat.
    println!("cargo:rustc-link-arg=-Wl,-rpath,$ORIGIN/lib/arm64-v8a");
    println!("cargo:rustc-link-arg=-Wl,-rpath,$ORIGIN/lib/aarch64-v8a");
    // Termux / source-tree development build.
    println!("cargo:rustc-link-arg=-Wl,-rpath,/data/data/com.termux/files/home/softisp/cam-rust/lib/aarch64-v8a");
    // Android platform fallbacks: system/vendor for liblog/libandroid and
    // the bionic APEX for libc/libdl/libm on newer releases. (The Vulkan
    // loader is not resolved from here — the project loader
    // libsoftisp_vulkan.so is bundled.)
    println!("cargo:rustc-link-arg=-Wl,-rpath,/system/lib64");
    println!("cargo:rustc-link-arg=-Wl,-rpath,/vendor/lib64");
    println!("cargo:rustc-link-arg=-Wl,-rpath,/apex/com.android.runtime/lib64/bionic");
    // Generic Linux runtime fallback.
    println!("cargo:rustc-link-arg=-Wl,-rpath,/usr/lib");
    println!("cargo:rustc-link-arg=-Wl,-rpath,/usr/lib64");
    println!("cargo:rustc-link-arg=-Wl,-rpath,/usr/local/lib");

    let target_os = std::env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    if target_os != "android" {
        eprintln!(
            "[softisp-anw] build: non-Android target ({target_os}), skipping native lib rpath"
        );
        return;
    }
    eprintln!("[softisp-anw] build: main entry for Android native lib (libsoftisp.so)");
    println!("cargo:rustc-link-lib=dylib=camera2ndk");
    // Add rpath for MNN libraries when building tests
    println!("cargo:rustc-link-arg=-Wl,-rpath,/data/data/com.termux/files/home/softisp/cam-rust/lib/aarch64-v8a");
    // Also the alternate arm64-v8a name that build-apk.sh copies to.
    println!("cargo:rustc-link-arg=-Wl,-rpath,/data/data/com.termux/files/home/softisp/cam-rust/lib/arm64-v8a");
    // Device system libraries (/system/lib64/libvulkan.so lives here, but the
    // project loader libsoftisp_vulkan.so is bundled and must win).
    println!("cargo:rustc-link-arg=-Wl,-rpath,/system/lib64");
    println!("cargo:rustc-link-arg=-Wl,-rpath,/apex/com.android.runtime/lib64/bionic");
    // The prebuilt MNN shared objects reference versioned platform symbols
    // (`__android_log_print@LIBLOG`), while the NDK sysroot ships an
    // unversioned liblog stub — so lld refuses to leave them unresolved when
    // this crate links. The device's /system/lib64/liblog.so does define
    // LIBLOG, so the reference resolves at load time.
    //
    // cam-isp/build.rs sets this for cam-isp's own link step, but
    // `cargo:rustc-link-arg` does not propagate from a dependency's build
    // script to the final binary, so the flag has to be repeated here.
    println!("cargo:rustc-link-arg=-Wl,--allow-shlib-undefined");

    build_vulkan_loader();
}

fn build_vulkan_loader() {
    let arch = std::env::var("CARGO_CFG_TARGET_ARCH").unwrap_or_default();
    if arch != "aarch64" && arch != "arm64" {
        eprintln!(
            "[softisp-anw] build: Vulkan loader packaging supports aarch64 only (arch={arch})"
        );
        return;
    }

    let crate_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let repo = crate_dir
        .parent()
        .expect("softisp-anw must live in the workspace root");
    let source = repo.join("vulkan_loader/softisp_vulkan_loader.cpp");
    println!("cargo:rerun-if-changed={}", source.display());

    let lib_dirs = [
        repo.join("cam-rust/lib/aarch64-v8a"),
        repo.join("cam-rust/lib/arm64-v8a"),
    ];
    for dir in &lib_dirs {
        if let Err(e) = std::fs::create_dir_all(dir) {
            panic!("cannot create {}: {e}", dir.display());
        }
    }

    // The loader must NOT be named or stamped `libvulkan.so`: a bundled file
    // with the platform loader's name would shadow /system/lib64/libvulkan.so
    // for the whole process namespace. Ship it as `libsoftisp_vulkan.so` and
    // retune every local DT_NEEDED entry to match (see cam-isp/build.rs and
    // scripts/build_mnn_libs.sh).
    for dir in &lib_dirs {
        let stale = dir.join("libvulkan.so");
        if stale.exists() {
            std::fs::remove_file(&stale)
                .unwrap_or_else(|e| panic!("cannot remove stale {}: {e}", stale.display()));
        }
    }

    let output = lib_dirs[0].join("libsoftisp_vulkan.so");
    let compiler = find_clangpp().expect("NDK clang++ is required to build libsoftisp_vulkan.so");
    let status = Command::new(&compiler)
        .arg("-shared")
        .arg("-fPIC")
        .arg("-std=c++17")
        .arg("-O2")
        .arg("-Wl,-soname,libsoftisp_vulkan.so")
        .arg("-o")
        .arg(&output)
        .arg(&source)
        .status()
        .unwrap_or_else(|e| panic!("failed to run {}: {e}", compiler.display()));
    assert!(
        status.success(),
        "building {} from {} failed",
        output.display(),
        source.display()
    );

    for dir in lib_dirs.iter().skip(1) {
        let target = dir.join("libsoftisp_vulkan.so");
        std::fs::copy(&output, &target).unwrap_or_else(|e| {
            panic!(
                "cannot copy {} to {}: {e}",
                output.display(),
                target.display()
            )
        });
    }

    if stage_system_vulkan(&lib_dirs) {
        for dir in &lib_dirs {
            let loader = dir.join("libsoftisp_vulkan.so");
            let status = Command::new("patchelf")
                .arg("--add-needed")
                .arg("vulkan.system.so")
                .arg(&loader)
                .status()
                .unwrap_or_else(|e| panic!("patchelf {} failed: {e}", loader.display()));
            assert!(
                status.success(),
                "cannot add vulkan.system.so dependency to {}",
                loader.display()
            );
        }
    }
    eprintln!("[softisp-anw] build: packaged {}", output.display());
}

fn find_clangpp() -> Option<PathBuf> {
    // Prefer a natively-executable cross clang++ found on PATH (e.g. the
    // Termux `aarch64-linux-android-clang++` package). NDK wrapper scripts
    // such as `aarch64-linux-android35-clang++` are `#!/usr/bin/env bash`
    // wrappers, which fail to execute on systems without /usr/bin/env
    // (Termux), so PATH-native binaries are tried first.
    if let Ok(path) = std::env::var("PATH") {
        for dir in path.split(':') {
            let candidate = PathBuf::from(dir).join("aarch64-linux-android-clang++");
            if candidate.is_file() {
                if let Ok(meta) = candidate.metadata() {
                    if meta.permissions().mode() & 0o111 != 0 {
                        return Some(candidate);
                    }
                }
            }
        }
    }

    let ndk = std::env::var_os("ANDROID_NDK_ROOT")
        .map(PathBuf::from)
        .or_else(|| {
            std::env::var_os("HOME")
                .map(PathBuf::from)
                .map(|home| home.join("android-sdk/ndk/29.0.14206865"))
                .filter(|path| path.exists())
        })
        .or_else(|| std::env::var_os("ANDROID_NDK_HOME").map(PathBuf::from))?;
    let host = match std::env::consts::OS {
        "macos" => "darwin-x86_64",
        "windows" => "windows-x86_64",
        _ => "linux-x86_64",
    };
    let bin = ndk.join("toolchains/llvm/prebuilt").join(host).join("bin");
    let candidates = [
        bin.join("aarch64-linux-android35-clang++"),
        bin.join("aarch64-linux-android-clang++"),
    ];
    candidates.into_iter().find(|path| path.exists())
}

/// Stage the device hwvulkan HAL under the SONAME the project loader links.
///
/// `vulkan.system.so` is deliberately not the platform loader name: it is a
/// private dependency of `libsoftisp_vulkan.so`, so bionic resolves it from the
/// app's own namespace before the loader's constructor runs. The shim memfds
/// the same file under this name to reproduce the chain in hot-load mode.
fn stage_system_vulkan(lib_dirs: &[PathBuf]) -> bool {
    let installed = Path::new("/vendor/lib64/hw/vulkan.adreno.so");
    if !installed.exists() {
        for dir in lib_dirs {
            let _ = std::fs::remove_file(dir.join("libsoftisp_vulkan_adreno.so"));
            let _ = std::fs::remove_file(dir.join("vulkan.system.so"));
        }
        eprintln!("[softisp-anw] build: no installed Adreno HAL to stage");
        return false;
    }
    let system = lib_dirs[0].join("vulkan.system.so");
    std::fs::copy(installed, &system).unwrap_or_else(|e| {
        panic!(
            "cannot stage {} to {}: {e}",
            installed.display(),
            system.display()
        )
    });
    let status = Command::new("patchelf")
        .arg("--set-soname")
        .arg("vulkan.system.so")
        .arg(&system)
        .status()
        .unwrap_or_else(|e| panic!("patchelf SONAME {} failed: {e}", system.display()));
    assert!(status.success(), "cannot retune {}", system.display());

    for dir in lib_dirs.iter().skip(1) {
        let target = dir.join("vulkan.system.so");
        std::fs::copy(&system, &target).unwrap_or_else(|e| {
            panic!(
                "cannot stage {} to {}: {e}",
                system.display(),
                target.display()
            )
        });
    }
    for dir in lib_dirs {
        let target = dir.join("libsoftisp_vulkan_adreno.so");
        std::fs::copy(&system, &target).unwrap_or_else(|e| {
            panic!(
                "cannot stage {} to {}: {e}",
                system.display(),
                target.display()
            )
        });
    }
    eprintln!("[softisp-anw] build: staged vulkan.system.so hwvulkan HAL into APK runtime libs");
    true
}
