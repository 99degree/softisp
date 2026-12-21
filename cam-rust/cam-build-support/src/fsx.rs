//! File utilities shared by the build spans: an mtime-guarded copy and a
//! minimal PATH probe (build scripts have no `which` dependency).

use std::ffi::OsStr;
use std::path::{Path, PathBuf};

/// Minimal `which` for the compiler probe (the build script has no `which`
/// dependency).
pub fn which(prog: &str) -> Option<PathBuf> {
    let path = std::env::var_os("PATH")?;
    which_in(prog, &path)
}

/// Pure core of [`which`]: probe a PATH `OsStr` for `prog`.
pub fn which_in(prog: &str, path: &OsStr) -> Option<PathBuf> {
    std::env::split_paths(path)
        .map(|dir| dir.join(prog))
        .find(|p| p.is_file())
}

/// Copy `src` to `dst` when `src` is newer than `dst` (or `dst` is absent);
/// a missing `src` warns on stderr and leaves any existing copy in place.
///
/// Emits: `cargo:rerun-if-changed` for `src` after a copy.
pub fn copy_if_newer(src: &Path, dst: &Path) {
    if !src.exists() {
        eprintln!(
            "warning: build artifact not found, leaving existing copy: {}",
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
    fn which_in_finds_file_in_path() {
        let dir_a = scratch("which-a");
        let dir_b = scratch("which-b");
        std::fs::write(dir_b.join("probe-tool"), b"x").unwrap();

        let sep = if cfg!(windows) { ";" } else { ":" };
        let path = format!("{}{sep}{}", dir_a.display(), dir_b.display());
        assert_eq!(
            which_in("probe-tool", OsStr::new(&path)),
            Some(dir_b.join("probe-tool"))
        );

        // A missing entry in the first dir does not mask the second dir.
        assert_eq!(which_in("missing-tool", OsStr::new(&path)), None);
        // A non-existent PATH entry is skipped without failing the probe.
        let dir_c = scratch("which-c");
        let joined = format!("{}{sep}{}", dir_c.join("gone").display(), dir_b.display());
        assert_eq!(
            which_in("probe-tool", OsStr::new(&joined)),
            Some(dir_b.join("probe-tool"))
        );

        std::fs::remove_dir_all(&dir_a).ok();
        std::fs::remove_dir_all(&dir_b).ok();
        std::fs::remove_dir_all(&dir_c).ok();
    }
}
