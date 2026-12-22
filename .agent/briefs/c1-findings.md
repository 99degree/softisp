# C1 findings: Vulkan-free AHB present layer in cam-engine-common

## Source of truth
- Design: `docs/architecture/20261222-ahb-present-layer.md` (landed, read-only) §3 target shape.
- Code to port: `anw/src/ahb_display.rs` (whole file, Path B), cleaned of anw specifics.
- Crate: `cam-rust/cam-engine-common/` (leaf: always-on, no feature-gated imports). lib.rs:11-13.
- Convention crate: `cam-rust/cam-native-android/` has its own `AHardwareBuffer`, but ahb_display.rs + design use raw `*mut c_void` for AHB/window; keep that to stay leaf-clean.

## Decision (assumptions for parent gate)
- Deps added: `libc = { workspace = true }` to cam-engine-common/Cargo.toml (dlopen/dlsym/dlclose/RTLD_NOW; libc is already a workspace dep, builds on Linux hosts). `cam-types` already present but unused by present.rs — left as-is.
- AHB/window handles: raw `*mut c_void` (matches ahb_display.rs + design API sketch), NOT cam-native-android::AHardwareBuffer.
- Gating: `#[cfg(target_os = "android")]` real impl + `#[cfg(not(target_os = "android"))]` stub (probe→unavailable, create_layer/present→Err, hide/show no-op). Builds on Linux hosts.
- Public API (matches design §3 exactly): `probe()`, `available()`, `create_layer(window)`, `present(layer, ahb, width, height, release)`, `hide(&mut self)`, `show(&mut self)`; `ReleaseCb` type; `REQUIRED_SYMBOLS` const.
- Module layout: `src/present.rs` with `mod android` / `mod stub`, pure helpers (`REQUIRED_SYMBOLS`, `missing_symbols`, `missing_api_message`) lifted to crate level so hermetic tests run on Linux.
- Tests: ported resolver tests + `available_starts_false` + stub-unavailable test (cfg not-android). `probe()`→`available()` transition needs libnativewindow.so, device-only.
- anw untouched (C2). C2 will swap activity.rs/preview.rs to cam_engine_common::present::{probe, create_layer, present, hide, show} and remove the burn-wgpu arm of window_owned_by_surface(); ahb_output.rs's `PfnBufferRelease` maps to `ReleaseCb`.
