//! Build script for cam-rectifier.
//!
//! The engine cdylib is preloaded by the shim from a memfd and the core then
//! resolves it with `dlopen("libcam_rectifier.so")`. Without a SONAME the
//! preloaded copy answers only its staging path, so the by-name dlopen fails;
//! the same reason cam-burn/cam-tract/cam-mnn/cam-cpu stamp theirs.

fn main() {
    println!("cargo:rerun-if-changed=build.rs");
    println!("cargo:rustc-cdylib-link-arg=-Wl,-soname,libcam_rectifier.so");
}
