fn main() {
    let target_os = std::env::var("CARGO_CFG_TARGET_OS").unwrap_or_default();
    if target_os == "android" {
        // direct_vulkan.cpp (compiled into cam-isp) calls
        // AHardwareBuffer_getNativeHandle, exported by libandroid.so. A plain
        // -landroid is dropped by --as-needed because it comes before the
        // objects that reference it, so keep it forced and record DT_NEEDED;
        // without it the engine cdylib carries the symbol as undefined and the
        // loader rejects it at dlopen.
        println!("cargo:rustc-link-arg=-Wl,--push-state,--no-as-needed");
        println!("cargo:rustc-link-arg=-landroid");
        println!("cargo:rustc-link-arg=-Wl,--pop-state");
    }
}
