#![cfg(target_os = "android")]
//! Registry proof that the direct Vulkan engine is explicit opt-in only:
//! it must not win auto selection, but must resolve by name.

use cam_isp::engine::{select_engine, select_engine_by_name};
use cam_vulkan::register;

#[test]
fn test_direct_vulkan_is_explicit_opt_in_only() {
    cam_isp::init();
    // C3 (core rlib inventory): `init()` no longer registers the CPU engine;
    // the auto-selection assertion below needs a registered image engine, so
    // this test registers CPU explicitly.
    cam_isp::cpu::register_cpu_engine();
    register();
    let auto = select_engine().expect("auto selection should find an engine");
    assert_ne!(
        auto.backend_name(),
        "direct_vulkan",
        "direct Vulkan must not win auto selection"
    );
    let named =
        select_engine_by_name("direct_vulkan").expect("named selection should find direct Vulkan");
    assert_eq!(named.backend_name(), "direct_vulkan");
}
