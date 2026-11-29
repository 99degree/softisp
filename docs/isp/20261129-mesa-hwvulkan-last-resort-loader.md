# Property-directed HWVulkan probing, loader variants, and shim preselection (2026-11-29)

## Scope

The loader previously used Android properties only to decide whether to try an
Adreno HAL; every other platform went straight to the system `libvulkan.so`.
That is too narrow: a device can report a Mali-ish platform while an app-private
Turnip/Adreno HAL is available, and an Adreno device can benefit from trying
Mesa Turnip/Freedreno before the built-in vendor HAL.

The generated loader now reads Android properties (`ro.hardware.vulkan`,
`ro.hardware`, `ro.board.platform`, plus board/chipname fallbacks) through the
in-process property API, classifies the platform, and probes matching HAL
families in priority order. The system loader remains the final fallback because
its driver usually lacks `VK_EXT_external_memory_dma_buf`, so the direct-Vulkan
path still needs the CPU SIMD de-stride copy into a stable BLOB AHB.

The shim-only APK needs the same selection logic. It cannot rely on the
production APK's native library directory because the core and runtime libs are
hot-loaded from `/sdcard/download`. The shim therefore scans the runtime
directory for all `vulkan.*.so` loader variants, ranks them with the same
property-derived family as the loader, and memfd-loads the winner under the
internal linkage name `vulkan.system.so`. The core and MNN libraries link to
that SONAME, so the preselected wrapper satisfies their `DT_NEEDED` entries.

No device test or build gate was run for this change. Only the generated loader
was regenerated and `cargo fmt --all` was run, per the current request.

## Property classification

`SOFTISP_VULKAN_PLATFORM` overrides classification:

- `adreno` / `qcom` → Adreno family
- `mali` / `panvk` / `panfork` / `bifrost` / `midgard` / `valhall` → Mali family
- `generic` / `system` → force the system loader

Without an override, properties are scanned in this order and the first matching
family wins. Values are lower-cased before matching.

## HAL probe order inside one loader

### Adreno family

1. `SOFTISP_VULKAN_DRIVER=<path>` (when set)
2. App-private Mesa Turnip: `libsoftisp_vulkan_turnip.so`
3. App-private Mesa Freedreno: `libsoftisp_vulkan_freedreno.so`
4. App-private built-in Adreno: `libsoftisp_vulkan_adreno.so`
5. Vendor Turnip/Freedreno: `/vendor/lib64/hw/vulkan.turnip.so`,
   `/vendor/lib64/hw/vulkan.freedreno.so`
6. Vendor built-in Adreno: `/vendor/lib64/hw/vulkan.adreno.so`
7. Android system loader

### Mali family

1. `SOFTISP_VULKAN_DRIVER=<path>` (when set)
2. App-private Mesa Panvk/Panfork/Mali: `libsoftisp_vulkan_panvk.so`,
   `libsoftisp_vulkan_panfork.so`, `libsoftisp_vulkan_mali.so`
3. Vendor Panvk/Panfork/Mali: `/vendor/lib64/hw/vulkan.panvk.so`,
   `/vendor/lib64/hw/vulkan.panfork.so`, `/vendor/lib64/hw/vulkan.mali.so`
4. Android system loader

### Unknown family

All app-private Mesa/vendor candidates are tried in a fixed order
(Turnip, Freedreno, Panvk, Panfork, Mali, Adreno), then their vendor-path
equivalents, then the system loader.

Each HAL probe requires `HMI`, a non-null `open` method, a successfully opened
device, and a non-null `vkGetInstanceProcAddr` slot. When
`SOFTISP_HWVULKAN_DEVICE_ID` is unset, the probe tries `vulkan` and then `vk0`;
some Turnip builds only expose `vk0`. A failed probe closes that HAL and moves to
the next candidate instead of aborting.

## Loader wrapper variants and shim preselection

`anw/build.rs` builds the same generated source several times with a compile-time
variant so every `vulkan.*.so` output has SONAME `vulkan.system.so`. A separate
`libvulkan.so` keeps SONAME `libvulkan.so` only so host `-lvulkan` linking keeps
working; it is not selected by the shim or verified as an APK runtime dependency:

- `vulkan.system.so` — full property-directed probing, generic fallback
- `vulkan.turnip.so` / `vulkan.freedreno.so` — prefer Mesa Adreno drivers
- `vulkan.panvk.so` / `vulkan.panfork.so` / `vulkan.mali.so` — prefer Mali drivers
- `vulkan.adreno.so` — prefer built-in Adreno after Mesa alternatives

`softisp-shim` scans `/sdcard/download` (then its native library dir) for
`vulkan.*.so`, ranks the files by the detected family, and calls
`android_dlopen_ext` with identity `vulkan.system.so` for the winner. The
selected file is still copied into an anonymous memfd first, so no executable
copy is written to app-private storage. The internal SONAME
`vulkan.system.so` keeps the wrapper distinct from Android's own
`libvulkan.so`, which the wrapper still opens as the last-resort backend.

## Why the slow path stays

The system loader may select a driver without dma_buf external memory. In that
case `DirectVulkanEngine` already skips `run_ahb_fd_image()` and uses
`run_ahb_image()` with the worker-owned BLOB input AHB; the RAW16 de-stride copy
is done by SIMD before the GPU dispatch. That is slower but correct and must
remain available. The MNN engine has the equivalent host-upload fallback for
rejected AHB imports.

## Packaging

`anw/build.rs` stages installed `/vendor/lib64/hw/vulkan.*.so` HALs
(turnip, freedreno, panvk, panfork, mali, adreno) into app-private
`libsoftisp_vulkan_<driver>.so` names. An optional Mesa HAL can also be supplied
with `SOFTISP_MESA_HWVULKAN=<path>`; it is staged as
`libsoftisp_vulkan_turnip.so`. Untracked HALs in the repo root are not staged
implicitly. `build-apk.sh` verifies every staged wrapper and HAL hash.
`push-test-libs.sh` pushes every `vulkan.*.so` wrapper alongside the HAL blobs.
Staged files are build artifacts and are not committed.

## Verification deferred

- Device run: confirm Adreno devices prefer Turnip/Freedreno, Mali devices
  prefer Panvk/Panfork/Mali, and the final system path still produces non-black
  frames through the SIMD de-stride fallback.
- Confirm the shim log shows the selected `vulkan.*.so` loaded as
  `vulkan.system.so` before MNN/core.
- No `cargo test`, `cargo clippy`, APK build, install, or app lifecycle command
  was run in this change.
