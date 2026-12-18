//! Stamp the crate with the git changeset it was built from.
//!
//! `version.rs` turns the emitted `SOFTISP_GIT_REV` into a Rust const and a
//! C-visible symbol, so every `.so` that links cam-types (the core and each
//! engine) reports the rev it was built from. The deploy scripts export the
//! variable to stamp a whole deploy with one value; otherwise it is derived
//! here from the checkout.

use std::env;
use std::path::{Path, PathBuf};
use std::process::Command;

fn main() {
    // A changed rev must force a relink even when the source tree is
    // unchanged: the shared target dir would otherwise serve a stale stamp.
    println!("cargo:rerun-if-env-changed=SOFTISP_GIT_REV");

    let rev = match env::var("SOFTISP_GIT_REV") {
        Ok(rev) if !rev.trim().is_empty() => rev.trim().to_string(),
        _ => {
            watch_git_state();
            git_rev().unwrap_or_else(|| "unknown".to_string())
        }
    };
    println!("cargo:rustc-env=SOFTISP_GIT_REV={rev}");
}

fn manifest_dir() -> PathBuf {
    PathBuf::from(env::var_os("CARGO_MANIFEST_DIR").expect("cargo sets CARGO_MANIFEST_DIR"))
}

/// Run git from the crate directory and return its trimmed stdout.
fn git(args: &[&str]) -> Option<String> {
    let output = Command::new("git")
        .arg("-C")
        .arg(manifest_dir())
        .args(args)
        .output()
        .ok()?;
    if !output.status.success() {
        return None;
    }
    Some(String::from_utf8_lossy(&output.stdout).trim().to_string())
}

/// The 12-hex short rev, plus `-dirty` when tracked files are modified.
fn git_rev() -> Option<String> {
    let mut rev = git(&["rev-parse", "--short=12", "HEAD"])?;
    let status = git(&["status", "--porcelain", "--untracked-files=no"])?;
    if !status.is_empty() {
        rev.push_str("-dirty");
    }
    Some(rev)
}

/// Re-run when HEAD moves: the checked-out commit or branch file, the ref
/// file HEAD resolves through (absent on a detached HEAD), and packed-refs
/// (a branch update can land there instead of in the loose ref).
fn watch_git_state() {
    for name in ["HEAD", "packed-refs"] {
        if let Some(path) = git(&["rev-parse", "--git-path", name]) {
            println!("cargo:rerun-if-changed={}", absolute(&path).display());
        }
    }
    if let Some(branch) = git(&["symbolic-ref", "-q", "HEAD"]) {
        if let Some(reference) = git(&["rev-parse", "--git-path", branch.as_str()]) {
            println!("cargo:rerun-if-changed={}", absolute(&reference).display());
        }
    }
}

/// `--git-path` prints paths relative to git's cwd, the crate directory.
fn absolute(path: &str) -> PathBuf {
    let path = Path::new(path);
    if path.is_absolute() {
        path.to_path_buf()
    } else {
        manifest_dir().join(path)
    }
}
