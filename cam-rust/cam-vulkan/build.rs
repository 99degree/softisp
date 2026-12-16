//! Gives the cdylib a SONAME so the core can `dlopen` it by name.
//!
//! The shim preloads `libcam_vulkan.so` (memfd) before the core starts; the Android
//! linker registers a loaded library under its `DT_SONAME`, so without one
//! the name lookup fails even though the library is already mapped.

fn main() {
    println!("cargo:rustc-cdylib-link-arg=-Wl,-soname,libcam_vulkan.so");
}
