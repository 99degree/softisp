# Vendored `cubecl-wgpu` (softisp patch)

This is `cubecl-wgpu` 0.11.4 copied from crates.io, patched in one place and
selected through `[patch.crates-io]` in the workspace `Cargo.toml`.

## Patch

`src/backend/vulkan/features.rs::fill_extensions` pushes
`VK_ANDROID_external_memory_android_hardware_buffer` onto the device's enabled
extension list when the Vulkan driver supports it.

Why: on the Adreno vendor ICD the only way to share an `AHardwareBuffer` with
Vulkan is that extension (`VK_EXT_external_memory_dma_buf` is absent; Mesa
Turnip is the reverse). `wgpu-hal` never requests it, so a device created by
cubecl cannot import the camera/display AHB. With the extension enabled,
softisp can create an AHB-backed `wgpu::Buffer` with
`wgpu::hal::vulkan::Buffer::from_raw_managed` +
`wgpu::Device::create_buffer_from_hal` (the same calls cubecl already makes in
`create_storage_buffer`).

## Keeping it

The patch is deliberately tiny so it can be rebased onto a newer
`cubecl-wgpu` by re-copying the crate and re-applying this diff:

```diff
--- a/src/backend/vulkan/features.rs
+++ b/src/backend/vulkan/features.rs
@@
         let phys_caps = adapter.physical_device_capabilities();
         let version = phys_caps.properties().api_version;
+
+        const ANDROID_HARDWARE_BUFFER: &CStr =
+            c"VK_ANDROID_external_memory_android_hardware_buffer";
+        if phys_caps.supports_extension(ANDROID_HARDWARE_BUFFER) {
+            self.extensions.push(ANDROID_HARDWARE_BUFFER);
+        }
```

Delete this directory and the `[patch.crates-io]` entry once upstream exposes
external-memory import (cubecl #1749).
