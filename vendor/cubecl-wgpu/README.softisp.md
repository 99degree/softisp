# Vendored `cubecl-wgpu` (softisp patch)

This is `cubecl-wgpu` 0.11.4 copied from crates.io, patched in three places and
selected through `[patch.crates-io]` in the workspace `Cargo.toml`.

## Patch 1: enable the AHB device extension (native Vulkan path)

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

## Patch 2: AHB-enabled wgpu device (wgsl path)

`src/backend/wgsl.rs::try_request_device` first calls
`request_vulkan_device_with_ahb`. When the adapter is Vulkan and the driver
advertises `VK_ANDROID_external_memory_android_hardware_buffer`, it creates the
`VkDevice` itself (with wgpu-hal's required extensions plus the AHB one) and
wraps it through `wgpu_hal::vulkan::Adapter::device_from_raw` +
`wgpu::Adapter::create_device_from_hal`. Any failure falls back to wgpu's normal
`request_device`, so non-Vulkan backends and drivers without AHB are unchanged.

Why: without the extension on the device, `vkGetDeviceProcAddr(
"vkGetAndroidHardwareBufferPropertiesANDROID")` is null, so
`anw/src/wgpu_ahb.rs` can only try the dma-buf fd route, which the Adreno
driver refuses with zero compatible memory types. With this patch the AHB
import branch runs, the same `VkBuffer` + dedicated-allocation recipe MNN uses.

`ash` is therefore a non-optional dependency (it was optional behind `spirv`),
and the `spirv` feature no longer lists it.

## Patch 3: keep the WGSL compiler on Vulkan 1.1 drivers

`src/backend/vulkan.rs::register_features` enables the SPIR-V compiler only when
`VkPhysicalDeviceProperties::api_version >= VK_API_VERSION_1_2`; on older
drivers it leaves `supports_vulkan_compiler` false, so `AutoCompiler::init`
selects the WGSL compiler.

Why: the SPIR-V compiler needs Vulkan 1.2 (buffer device address and the
SPIR-V version it emits). On the Adreno 618 ICD (Vulkan 1.1) the extended
feature check still passed, but the driver lost the device while compiling
the first shader module - `the wgpu device was lost (Unknown): Unexpected
error variant (driver implementation is at fault)` - and the process then
segfaulted writing through a mapping the driver had torn down. With the WGSL
compiler the same Burn workload runs to completion.

## Keeping it

The patches are deliberately small so they can be rebased onto a newer
`cubecl-wgpu` by re-copying the crate and re-applying them:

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

Patch 2 lives in `src/backend/wgsl.rs` (`request_vulkan_device_with_ahb`)
and has no upstream equivalent yet; keep it as a self-contained function so a
rebase only needs that block re-added and the call in `try_request_device`.

Delete this directory and the `[patch.crates-io]` entry once upstream exposes
external-memory import (cubecl #1749).
