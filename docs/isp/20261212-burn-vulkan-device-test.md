# Burn Vulkan backend on device (2026-12-12)

## Goal

Verify that `cam-burn` can run inference on the Burn Vulkan backend
(`--features vulkan`, `BurnBackend::Vulkan`) on the Redmi Note 9 Pro, so the
Burn path can move from the NdArray CPU backend to the GPU.

## Build

`cargo test -p cam-burn --features vulkan --lib --no-run -j 1` on the
`aarch64-linux-android` target:

- completed in **35m 37s** (test profile) after the Burn SPIR-V stack
  (`tracel-rspirv`, `pliron`, `cubecl-*`, `cubek-*`) was built;
- one earlier attempt failed with `No space left on device` while writing
  `libcubek_matmul-*.rlib`. The shared target dir was 50 GB; after removing
  incremental artifacts and stale host build dirs (~9 GB) the build finished.

## Driver capabilities

`SOFTISP_VULKAN_PROBE=1` (added to the loader generator) reports the selected
vendor HAL:

```
[softisp-vulkan] built-in Adreno (app-private) device 0: Adreno (TM) 618
  api=1.1.128 vendor=0x5143 device=0x6010800 driver=2149539840 buffer_device_address=yes
```

The Adreno 618 is **Vulkan 1.1**, but it advertises the
`VK_KHR_buffer_device_address` extension. `vkGetBufferDeviceAddress` is a 1.2
*core* command, so a loader that only answers the core name returns null at
1.1; the softisp loader deliberately falls back to the `KHR` alias
(`scripts/gen_vulkan_loader.py`, `resolve_device`). That distinction explains
the two different failures below.

## Runtime result

The test (`burn_vulkan_processes_raw_frame`, `#[ignore]`) gets through
device creation, model load and pipeline construction, then dies during the
first inference.

With the softisp Vulkan loader (`cam-rust/lib/aarch64-v8a/libvulkan.so`):

```
[softisp-vulkan] HAL ready: libsoftisp_vulkan_adreno.so (built-in Adreno (app-private)) id=vulkan
running 1 test
process didn't exit successfully: ... (signal: 11, SIGSEGV)
```

The tombstone's top frames, symbolized against the test binary:

```
#00 libc.so __memcpy_aarch64_simd
#01 core::ptr::copy_nonoverlapping::<u8>
#02 <cubecl_wgpu::compute::stream::WgpuStream>::write_mapped   cubecl-wgpu-0.11.4/src/compute/stream.rs:769
#03 <cubecl_wgpu::compute::stream::WgpuStream>::enqueue_task   stream.rs:335
...
```

The fault is a `SEGV_MAPERR` on the destination of the memcpy: wgpu writes
into a mapped Vulkan buffer whose pointer is not actually mapped.

With the system loader instead (`LD_LIBRARY_PATH=/system/lib64:/vendor/lib64`):

```
thread 'DSD-4-8192' panicked at ash-0.38.0/src/tables.rs:3517:
Unable to load get_buffer_device_address
...
#15 cubecl_wgpu::backend::vulkan::create_storage_buffer  backend/vulkan.rs:287
```

## Root cause

CubeCL's native Vulkan storage path is not optional about buffer device
address: it allocates memory with `MemoryAllocateFlags::DEVICE_ADDRESS`
(`cubecl-wgpu/src/backend/vulkan.rs`) and calls
`device.get_buffer_device_address(...)` for every storage buffer. On a
Vulkan 1.1 device that only works through the `KHR` alias:

- through the system loader, `ash` asks for the 1.2 core name, gets null, and
  panics;
- through the softisp loader, the alias resolves, but the first upload still
  segfaults in `write_mapped` (a mapped host pointer that is not mapped).

The second failure is a mapping/ownership problem in the native storage path,
not a missing capability, and it is not fixed here.

## Working alternative: the wgpu/WGSL path

`cam-burn` gained a `wgpu` feature (`burn/webgpu` runtime, device created with
`Device::wgpu` so wgpu picks the platform API instead of the browser-only
WebGPU pin). `burn_wgpu_processes_raw_frame` passes on the device:

```
test engine::tests::burn_wgpu_processes_raw_frame ... ok
test result: ok. 1 passed; ... finished in 3.42s
```

Two things learned on the way:

- `Device::webgpu` is browser-only here:
  `UnsupportedGraphicsApi { api: WebGpu }`.
- WGSL has no `u8` storage type, so the u8 GPU-quantize handoff stays on the
  host for this backend (`quantize_on_gpu` is false for `Wgpu`).

## Consequence

- Burn on GPU is available through the `wgpu` feature.
- `burn/vulkan` stays unsupported on this device until the native mapping bug
  is understood; its test stays `#[ignore]` and documents the requirement.

## Verification

```bash
# driver capability report (loader)
SOFTISP_VULKAN_PROBE=1 cargo test -p cam-burn --features wgpu --lib burn_wgpu -- --ignored --nocapture

# native Vulkan (fails on this device)
cargo test -p cam-burn --features vulkan --lib burn_vulkan -- --ignored --nocapture

# portable wgpu/WGSL path (passes)
cargo test -p cam-burn --features wgpu --lib burn_wgpu -- --ignored --nocapture
```
