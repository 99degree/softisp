//! ABI directory mapping: the canonical `cam-rust/lib/<abi>/` native-lib
//! location and the arch/os → ABI-dir table.

use std::path::{Path, PathBuf};

/// The `cam-rust/` directory. Native libraries are stored under
/// `cam-rust/lib/<abi>/` — despite the name, this is *not* the git root.
///
/// Resolved from the *invoking* crate's `CARGO_MANIFEST_DIR` at call time
/// (cargo sets it for every build script), never from the `env!` value baked
/// into this rlib: all worktrees share one cargo target dir, so a reused rlib
/// can carry another worktree's manifest dir and emit wrong `-L` paths.
/// Falls back to the baked manifest dir, then to its parent, so the old
/// `CARGO_MANIFEST_DIR/..` behavior is preserved when the walk finds nothing.
pub fn repo_root() -> PathBuf {
    let baked = Path::new(env!("CARGO_MANIFEST_DIR"));
    if let Some(invoking) = std::env::var_os("CARGO_MANIFEST_DIR") {
        let invoking = PathBuf::from(invoking);
        if let Some(root) = find_cam_rust_root(&invoking, |dir| dir.is_dir()) {
            return root;
        }
    }
    find_cam_rust_root(baked, |dir| dir.is_dir())
        .or_else(|| baked.parent().map(Path::to_path_buf))
        .expect("cam-build-support must live under repo root")
}

/// Walk up from `start` to the `cam-rust/` directory.
///
/// A directory qualifies when it *is* named `cam-rust` (the engine crates'
/// manifest dirs are `cam-rust/<crate>`) or when it contains a `cam-rust`
/// child (the workspace `anw` dir, or the repo root itself) — a naive
/// `.parent()` is wrong for the latter. `is_dir` is injected so the walk is
/// testable with synthetic paths.
fn find_cam_rust_root<F>(start: &Path, is_dir: F) -> Option<PathBuf>
where
    F: Fn(&Path) -> bool,
{
    for dir in start.ancestors() {
        if dir.file_name().is_some_and(|name| name == "cam-rust") {
            return Some(dir.to_path_buf());
        }
        let candidate = dir.join("cam-rust");
        if is_dir(&candidate) {
            return Some(candidate);
        }
    }
    None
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

    /// Synthetic filesystem: only the listed paths count as directories.
    fn is_dir_in<'a>(dirs: &'a [&'a str]) -> impl Fn(&Path) -> bool + 'a {
        move |path: &Path| dirs.iter().any(|dir| Path::new(dir) == path)
    }

    #[test]
    fn cam_rust_root_from_engine_crate_manifest() {
        // cam-rust/<crate>: the ancestor named cam-rust wins without any fs hit.
        let start = Path::new("/home/u/softisp/cam-rust/cam-vulkan");
        let root = find_cam_rust_root(start, is_dir_in(&[]));
        assert_eq!(root.as_deref(), Some(Path::new("/home/u/softisp/cam-rust")));
    }

    #[test]
    fn cam_rust_root_from_anw_workspace_dir() {
        // anw sits at the workspace root: no ancestor is named cam-rust, so the
        // root is found via the cam-rust child of its parent.
        let start = Path::new("/home/u/softisp/anw");
        let root = find_cam_rust_root(start, is_dir_in(&["/home/u/softisp/cam-rust"]));
        assert_eq!(root.as_deref(), Some(Path::new("/home/u/softisp/cam-rust")));
    }

    #[test]
    fn cam_rust_root_from_repo_root() {
        let start = Path::new("/home/u/softisp");
        let root = find_cam_rust_root(start, is_dir_in(&["/home/u/softisp/cam-rust"]));
        assert_eq!(root.as_deref(), Some(Path::new("/home/u/softisp/cam-rust")));
    }

    #[test]
    fn cam_rust_root_walks_deeply_nested_dir() {
        let start = Path::new("/home/u/softisp/cam-rust/cam-mnn/third_party/MNN/source");
        let root = find_cam_rust_root(start, is_dir_in(&[]));
        assert_eq!(root.as_deref(), Some(Path::new("/home/u/softisp/cam-rust")));
    }

    #[test]
    fn cam_rust_root_from_cam_rust_itself() {
        let start = Path::new("/home/u/softisp/cam-rust");
        let root = find_cam_rust_root(start, is_dir_in(&[]));
        assert_eq!(root.as_deref(), Some(Path::new("/home/u/softisp/cam-rust")));
    }

    #[test]
    fn cam_rust_root_none_without_cam_rust_ancestor() {
        let start = Path::new("/home/u/other/project/crate");
        assert_eq!(find_cam_rust_root(start, is_dir_in(&[])), None);
    }

    #[test]
    fn repo_root_resolves_from_runtime_manifest_dir() {
        // Under `cargo test` the runtime CARGO_MANIFEST_DIR is this crate's own
        // dir, so the walk must land on the same cam-rust root as the old
        // `env!(...)/..` did regardless of which worktree baked the rlib.
        let expected = Path::new(env!("CARGO_MANIFEST_DIR"))
            .parent()
            .expect("cam-build-support lives under cam-rust");
        assert_eq!(repo_root(), expected);
    }
}
