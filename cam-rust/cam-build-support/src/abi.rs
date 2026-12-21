//! ABI directory mapping: the canonical `cam-rust/lib/<abi>/` native-lib
//! location and the arch/os → ABI-dir table.

use std::path::{Path, PathBuf};

/// The `cam-rust/` directory: the parent of this crate's manifest dir
/// (`env!("CARGO_MANIFEST_DIR")/..`). Native libraries are stored under
/// `cam-rust/lib/<abi>/` — despite the name, this is *not* the git root.
pub fn repo_root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR"))
        .parent()
        .expect("cam-build-support must live under repo root")
        .to_path_buf()
}

/// The canonical native-lib directory: `repo_root()/lib/<abi_suffix()>`.
pub fn abi_dir() -> PathBuf {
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
pub fn abi_suffix() -> String {
    let arch = std::env::var("CARGO_CFG_TARGET_ARCH").unwrap_or_default();
    let os = std::env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    abi_suffix_for(&arch, &os)
}

/// Pure core of [`abi_suffix`]: the arch×os → ABI-dir table.
pub fn abi_suffix_for(arch: &str, os: &str) -> String {
    if os == "android" {
        match arch {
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
        match arch {
            "aarch64" | "arm64" => "aarch64".to_string(),
            "x86_64" => "x86_64".to_string(),
            "x86" | "i686" => "x86".to_string(),
            other => other.to_string(),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn abi_suffix_android_table() {
        assert_eq!(abi_suffix_for("aarch64", "android"), "aarch64-v8a");
        assert_eq!(abi_suffix_for("arm64", "android"), "aarch64-v8a");
        assert_eq!(abi_suffix_for("arm", "android"), "armeabi-v7a");
        assert_eq!(abi_suffix_for("armv7", "android"), "armeabi-v7a");
        assert_eq!(abi_suffix_for("x86_64", "android"), "x86_64");
        assert_eq!(abi_suffix_for("x86", "android"), "x86");
        assert_eq!(abi_suffix_for("i686", "android"), "x86");
        assert_eq!(abi_suffix_for("riscv64", "android"), "riscv64");
    }

    #[test]
    fn abi_suffix_android_unknown_arch_defaults_v7a() {
        // The unknown-arch path warns on stderr and defaults to armeabi-v7a.
        assert_eq!(abi_suffix_for("mips", "android"), "armeabi-v7a");
        assert_eq!(abi_suffix_for("", "android"), "armeabi-v7a");
    }

    #[test]
    fn abi_suffix_linux_table() {
        assert_eq!(abi_suffix_for("aarch64", "linux"), "aarch64");
        assert_eq!(abi_suffix_for("arm64", "linux"), "aarch64");
        assert_eq!(abi_suffix_for("x86_64", "linux"), "x86_64");
        assert_eq!(abi_suffix_for("x86", "linux"), "x86");
        assert_eq!(abi_suffix_for("i686", "linux"), "x86");
        // Non-Android arches outside the table pass through verbatim.
        assert_eq!(abi_suffix_for("riscv64", "linux"), "riscv64");
        assert_eq!(abi_suffix_for("powerpc64", "linux"), "powerpc64");
        // macOS is "other" for this table.
        assert_eq!(abi_suffix_for("aarch64", "macos"), "aarch64");
    }
}
