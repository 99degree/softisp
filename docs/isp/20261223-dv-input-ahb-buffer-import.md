# DirectVulkan input AHB: buffer import allocation size

Date: 2026-12-23
Branch: `agent-input-ahb-import` (worktree `~/worktree/input-ahb-import`)
Status: implemented, waiting for the device gate

## Symptom

The DirectVulkan input regulation ladder could not import the camera AHB as a
buffer, so it fell through to rung 4 (CPU copy + `R16_UNORM` upload):

```
regulation rung 2 failed after 0.0 ms: AHB import failed: req=10056960 ahb=10059776 types=0x18
regulation rung 3 failed after 0.0 ms: AHB import failed: req=10056960 ahb=10059776 types=0x18
```

The direct image import also fails, for a different reason:

```
direct_vulkan: input AHB format=0 externalFormat=0 formatFeatures=0x20000 memoryTypeBits=0x18
```

## Root cause

`create_ahb_buffer` (`cam-rust/cam-vulkan/direct_vulkan/direct_vulkan.cpp`)
allocated

```
allocationSize = max(buffer memory requirement, AHB allocationSize) = 10059776
```

for the dedicated AHB import. The AHB is 2592x1940 RAW16: the buffer
requirement (stride * height * 2) is 10056960 bytes, the AHB allocation is
2816 bytes larger (gralloc padding). `vkAllocateMemory` with the dedicated
`VkImportAndroidHardwareBufferInfoANDROID` chain returned an error for every
candidate memory type (`types=0x18` = types 3 and 4), so both rungs that need
the imported buffer failed with the same error: rung 2 and rung 3 share the
cached `Buffer`.

The Burn engine imports **the same camera AHB** through the same
`VK_ANDROID_external_memory_android_hardware_buffer` path
(`anw/src/wgpu_ahb.rs::import_ahb_buffer`, used by
`anw/src/wgpu_input.rs` / `cam-burn begin_gpu_input`) and succeeds. Its
allocation differs in exactly two ways:

1. `allocationSize = requirements.size` (the buffer's own requirement), not
   `max(requirement, AHB allocationSize)`;
2. it prefers a `DEVICE_LOCAL` memory type among the compatible ones instead
   of taking the first in index order.

So the AHB usage mask and the handle are not the blocker: the same AHB is
importable as a `VkBuffer` with the same
`STORAGE_BUFFER | TRANSFER_SRC | TRANSFER_DST` usage. The size of the
dedicated allocation was.

## What was ruled out

* **Reader usage flags.** The RAW16 `AImageReader` is created with
  `DIRECT_INPUT_USAGE = CPU_READ_OFTEN | GPU_SAMPLED_IMAGE`
  (`anw/src/camera/mod.rs`). The `GPU_SAMPLED_IMAGE` bit is what
  `direct_ahb_usable` checks and what makes the zero-copy frame path possible.
  Adding `GPU_DATA_BUFFER` does not help: gralloc 4.0 rejects a non-BLOB
  pixel format combined with `GPU_DATA_BUFFER` at dequeue
  (`non-BLOB pixel format with GPU_DATA_BUFFER usage is not supported prior to
  gralloc 4.1`, `BufferQueueProducer: dequeueBuffer: createGraphicBuffer
  failed`), which kills the camera stream - see
  [`20261128-raw16-ahb-image-copy-probe.md`](20261128-raw16-ahb-image-copy-probe.md).
  Burn imports without that bit, so the usage is left unchanged.
* **Direct image import.** `vkGetAndroidHardwareBufferPropertiesANDROID`
  reports no `VkFormat` and no external format, and `formatFeatures=0x20000`
  (`VK_FORMAT_FEATURE_MIDPOINT_CHROMA_SAMPLES_BIT`) contains no
  `SAMPLED_IMAGE` bit. There is no image format to sample the RAW16 plane
  with, whatever the usage flags are. Rung 1 stays failing and the ladder
  remains the fallback.
* **dma-buf fd import.** `VK_EXT_external_memory_dma_buf` is not exposed by
  this driver (`dv_profile_summary`: `dma_buf=0 ext=0`), and
  `fd_supported` requires it. The AHB does expose a native fd
  (`fd_props=1` only reports that `vkGetMemoryFdPropertiesKHR` resolved), but
  a dma-buf fd can only be imported with the `DMA_BUF` handle type, which
  needs that missing extension. The fd rung is therefore unavailable on this
  device, not merely untried.

## Change

`create_ahb_buffer` now mirrors Burn's proven recipe while keeping the old
one as a fallback:

* try `allocationSize = req.size` first, then
  `max(req.size, props.allocationSize)`;
* for each size, try compatible memory types with `DEVICE_LOCAL` ones first;
* on success log `direct_vulkan: AHB imported as buffer size=... type=...
  (req=... ahb=...)`;
* on failure the error keeps its prefix and appends the last `VkResult`
  (`last=%d`) so a device run shows why the driver refused.

The ladder itself is unchanged: direct image import, buffer import + R32F
repack, buffer import + R16_UNORM transfer pack, CPU copy as the last resort.
The output AHB import uses the same function; its first attempt is now the
requirement size, with the previous size as the second attempt, so a driver
that needs the AHB-sized allocation keeps working through the fallback.

A Rust mirror of the size order is added in
`cam-rust/cam-vulkan/src/sys.rs::ahb_import_allocation_sizes` with hermetic
tests (the same style as `raw16_plane_bytes`).

## Expected device log

After the device gate, with the input AHB enabled:

```
direct_vulkan: AHB imported as buffer size=10056960 type=<n> (req=10056960 ahb=10059776)
direct_vulkan: input AHB regulated on the GPU (rung 2: buffer import + R32F compute repack, <ms> ms)
```

and no `regulation rung 2 failed` line. If the allocation is still refused,
the `last=<VkResult>` in the rung failure line names the driver's answer
(e.g. `-2` = `VK_ERROR_OUT_OF_DEVICE_MEMORY`, `-1000001004` =
`VK_ERROR_INVALID_EXTERNAL_HANDLE`).

## Assumptions

* The `req.size`-sized dedicated allocation is legal for this AHB on Adreno.
  This rests on the Burn import succeeding with the same AHB and size; the
  device gate is the confirmation.
* The camera AHB keeps `GPU_SAMPLED_IMAGE` and no `GPU_DATA_BUFFER` (gralloc
  4.0 refuses the latter for RAW16).
* `memoryTypeBits=0x18` is the same for the AHB and the buffer, so memory type
  availability is not the issue; the allocation parameters are.

## Verification commands

* `cargo fmt --all -- --check` (done in the worktree).
* `cargo test -p cam-vulkan --lib` for the new `ahb_import_allocation_sizes`
  tests (main agent owns the build).
* `cargo clippy -p cam-vulkan --lib -- -D warnings`.
* Device gate: build + push the libs, launch the shim with the input AHB
  enabled, then
  `grep -E "AHB imported as buffer|regulation rung|regulated on the GPU" /sdcard/download/softisp-app.log`.
