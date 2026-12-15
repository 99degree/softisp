# SoftISP Vulkan loader

SoftISP packages generated Vulkan loader wrappers named `vulkan.*.so`. Every
wrapper is a full entry-point passthrough with internal SONAME
`vulkan.system.so`; the core and MNN libraries link to that name. A wrapper
probes hwvulkan HALs that export `HMI` (`hw_module_t`) and falls back to the
Android system loader:

- **Mesa / vendor HAL**: open a hwvulkan device and call its
  `vkGetInstanceProcAddr` directly. This bypasses the Android loader's ICD
  filtering and lets MNN/direct-Vulkan use the driver for AHB/storage-image
  compute.
- **System loader (last resort)**: `dlopen` `/system/lib64/libvulkan.so` and
  forward all entry points to it. This path may lack dma_buf external memory,
  so direct Vulkan keeps the SIMD de-stride copy into a worker-owned BLOB AHB
  and Vulkan buffer/image.

## Source and generation

- Generated C++: `vulkan_loader/softisp_vulkan_loader.cpp`
- Generator: `scripts/gen_vulkan_loader.py`
- NDK source: `$ANDROID_NDK_ROOT/toolchains/llvm/prebuilt/linux-x86_64/sysroot/usr/include/vulkan/{vulkan_core.h,vulkan_android.h}`

Regenerate with:

```bash
ANDROID_NDK_ROOT="$HOME/android-sdk/ndk/29.0.14206865" python3 scripts/gen_vulkan_loader.py
```

Do not hand-edit the generated file; change the generator and regenerate.

## Packaging

`anw/build.rs` compiles the generated source with NDK `clang++` once per
variant and copies every result into both `cam-rust/lib/{aarch64-v8a,arm64-v8a}/`:

- `vulkan.system.so` — property-directed generic probing (default linkage)
- `vulkan.turnip.so`, `vulkan.freedreno.so` — prefer Mesa Adreno drivers
- `vulkan.panvk.so`, `vulkan.panfork.so`, `vulkan.mali.so` — prefer Mali drivers
- `vulkan.adreno.so` — prefer built-in Adreno after Mesa alternatives

Every `vulkan.*.so` wrapper has SONAME `vulkan.system.so`, so the core's
`DT_NEEDED` resolves to whichever variant is loaded first. A separate
`libvulkan.so` is built with SONAME `libvulkan.so`: wgpu (Burn) resolves the
loader through `ash::Entry::load()` → `dlopen("libvulkan.so")`, so the shim
preloads that file under the same identity before the core, and
`push-test-libs.sh` stages it. By default it is the project loader; when
`SOFTISP_VULKAN_DRIVER` asks for the system driver it is the platform
`/system/lib64/libvulkan.so` instead. MNN and the core keep using
`vulkan.system.so`. The `libc++` rustc wrapper and
`scripts/build_mnn_libs.sh` retune `libvulkan.so` / `libvulkan.so.1` NEEDED
entries to `vulkan.system.so`.

The build script stages installed `/vendor/lib64/hw/vulkan.{turnip,freedreno,panvk,panfork,mali,adreno}.so`
HALs into app-private `libsoftisp_vulkan_<driver>.so` names in both runtime-lib
directories. An optional Mesa HAL can be supplied with
`SOFTISP_MESA_HWVULKAN=<path>`; it is staged as
`libsoftisp_vulkan_turnip.so`. An app-private copy is required because the
app's namespace cannot reliably `dlopen` the vendor path directly. Staged HALs
are build artifacts and are not committed to git.

`build-apk.sh` verifies every `vulkan.*.so` wrapper and every staged hwvulkan
HAL hash. `push-test-libs.sh` pushes all wrappers; `shim-debug.sh verify`
hashes them along with the core, `libc++_shared.so`, and all MNN runtime
libraries. `softisp-shim` scans `/sdcard/download` (then its native library
directory) for `vulkan.*.so`, ranks them with the same property-derived family
as the loader, and memfd-loads the winner under identity `vulkan.system.so`
before MNN and the core. Changing the shim dependency list requires a one-time
rebuild and user-side install of `target/debug/apk/softisp-test.apk`.

## Selection and overrides

The loader reads Android properties with the in-process property API (the same
values as `getprop`): `ro.hardware.vulkan`, `ro.hardware`,
`ro.board.platform`, `ro.product.board`, `ro.chipname`, and
`ro.hardware.gpu`. `SOFTISP_VULKAN_PLATFORM` overrides this detection:
`adreno`/`qcom` selects the Adreno family, `mali`/`panvk`/`panfork`/`bifrost`/
`midgard`/`valhall` selects the Mali family, and `generic`/`system` forces the
system loader.

With no override, the first matching property value selects the family:

- **Adreno family**: app-private Turnip → Freedreno → built-in Adreno, then
  vendor Turnip → Freedreno → built-in Adreno, then the system loader.
- **Mali family**: app-private Panvk → Panfork → Mali, then vendor Panvk →
  Panfork → Mali, then the system loader.
- **Unknown family**: all app-private candidates (Turnip, Freedreno, Panvk,
  Panfork, Mali, Adreno), then their vendor-path equivalents, then the system
  loader.

A family-specific wrapper (`vulkan.turnip.so`, `vulkan.panvk.so`, …) probes its
named HAL first, then resumes the normal family order above. `vulkan.system.so`
skips that extra probe and starts directly with the family order. The shim uses
the wrapper file name to pick the best available variant before linking; the
loader's own property probe still handles devices where the shim is not used.

`SOFTISP_VULKAN_DRIVER=<path>` always probes that exact HAL first. Each probe
requires `HMI`, a working `open`, and a non-null `vkGetInstanceProcAddr`.
`SOFTISP_HWVULKAN_DEVICE_ID` overrides the HAL device id; otherwise the probe
tries `vulkan` then `vk0` (some Turnip builds expose only `vk0`). Any failed
probe closes that HAL and moves to the next candidate; the loader never aborts
because one driver is unusable.

`SOFTISP_VULKAN_PROBE=1` makes the selected HAL print its Vulkan capabilities
before the loader commits to it:

```
[softisp-vulkan] built-in Adreno (app-private) device 0: Adreno (TM) 618
  api=1.1.128 vendor=0x5143 device=0x6010800 driver=2149539840
  bda=yes ahb=yes dma_buf=no external_fd=yes
```

`api` is the physical device's `apiVersion` (a driver may be Vulkan 1.1 yet
still advertise `VK_KHR_buffer_device_address`, as the Adreno 618 does). The
extension flags report `VK_KHR_buffer_device_address` (`bda`),
`VK_ANDROID_external_memory_android_hardware_buffer` (`ahb`),
`VK_EXT_external_memory_dma_buf` (`dma_buf`) and `VK_KHR_external_memory_fd`
(`external_fd`). The probe creates and destroys a temporary instance, so it is
opt-in and off the default path. It is the first thing to run when a Vulkan
backend fails during device or buffer setup.

## Scope

This loader implements the full Vulkan 1.0/1.1 core and Android entry-point set
generated from the NDK headers, but it does **not** implement Android WSI or
swapchain translation. It is valid for compute/AHB probes, MNN Vulkan
inference, and the direct-Vulkan RAW16→BGRA path. General graphics/present use
must keep using the Android system loader.

The direct-Vulkan engine imports the camera AHB fd through
`VK_EXT_external_memory_dma_buf` when the selected driver exposes it, and keeps
the BLOB de-stride fallback otherwise. Built-in Adreno does not expose that
extension; Turnip does. See `docs/isp/20261128-raw16-fd-zero-copy.md`.

## Verification

```bash
cargo fmt --all -- --check
cargo clippy -p softisp-anw --all-features --no-deps -- -D warnings
cargo test -p cam-isp --lib --features "rectifier,direct_vulkan" --no-fail-fast
cargo test -p softisp-anw --lib --no-default-features --features direct_vulkan --no-fail-fast
DIRECT_VULKAN=1 ./build-test-libs.sh --core-only
./push-test-libs.sh
./shim-debug.sh reload
./shim-debug.sh verify
```

Device-only probes (ignored by default):

```bash
BIN=$(ls target/debug/build/cam-isp/*/out/test_direct_vulkan_image-* | head -1)
for t in raw16_ahb_explicit_vulkan_format_import \
         raw16_ahb_dmabuf_import \
         raw16_ahb_opaque_fd_import \
         raw16_ahb_fd_image_run \
         probe_and_run_ahb_storage_image; do
  LD_LIBRARY_PATH="$PWD/cam-rust/lib/arm64-v8a:/system/lib64:/vendor/lib64" \
    timeout 60 "$BIN" --ignored --nocapture --test-threads=1 "$t"
done
```
