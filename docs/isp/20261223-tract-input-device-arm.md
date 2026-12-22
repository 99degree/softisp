# Tract input Device arm: AHB/dma-buf import feasibility

Date: 2026-12-23
Branch: `agent-tract-input-ahb` (worktree `~/worktree/tract-input-ahb`)
Status: blocker documented with evidence; pure rung/extent logic implemented and
unit-tested. No build/test run (subagent constraint: the main agent owns builds).

## Question

The tract engine's input is still a host copy. `frame_tensor_io`'s
`IoBacking::Device` arm (`cam-rust/cam-tract/src/engine.rs`) rejected every
dma-buf/AHB handle as a "B2b stub". The vendored `tract-wgpu` already ships
`wrap_external_buffer`/`wrap_external_tensor`. Can the camera AHB be imported as
a tract tensor with no host copy using only the vendored API?

## Verdict

**No, not with the vendored API alone.** `wrap_external_tensor` is necessary but
not sufficient: it wraps an *already existing* `wgpu::Buffer`. Creating that
buffer from an AHB/dma-buf requires raw Vulkan calls (ash) made on tract's own
device, and cam-tract has neither the `wgpu` nor the `ash` dependency to do it.
The path is technically feasible with two added cam-tract dependencies plus a
device gate, but it is not implementable inside the vendored surface.

## What a zero-copy import needs (buffer, not image)

The camera RAW16 plane is consumed by the graph head as a **storage-buffer
tensor**, never sampled as an image, so the import target is a `VkBuffer`, not a
`VkImage`:

* **Object:** `VkBuffer` with usage `STORAGE_BUFFER | TRANSFER_SRC | TRANSFER_DST`.
* **Memory type:** the intersection of the buffer's `memoryTypeBits` and the
  handle's offered types (`VkMemoryFdPropertiesKHR.memory_type_bits` for a
  dma-buf fd, `VkAndroidHardwareBufferPropertiesANDROID.memory_type_bits` for an
  AHB), preferring a `DEVICE_LOCAL` type. Guessing `DEVICE_LOCAL` without that
  intersection fails (`vkAllocateMemory` → `ERROR_INVALID_EXTERNAL_HANDLE`; the
  comment records this in `anw/src/wgpu_ahb.rs`).
* **Handle:** the dma-buf fd (`io.fd`, `VK_EXT_external_memory_dma_buf` +
  `VK_KHR_external_memory_fd` via `vkGetMemoryFdKHR`) is enough for the
  canonical path. The AHB pointer (`IspIoBuffer.ahb: Option<AhbHandle>`,
  `cam-rust/cam-types/src/isp_io.rs`) is only needed for the
  `VK_ANDROID_external_memory_android_hardware_buffer` route.
* **Wrapping:** `wgpu::Device::create_buffer_from_hal::<wgpu::hal::api::Vulkan>(
  hal::vulkan::Buffer::from_raw_managed(raw_buffer, memory, 0, size), ...)` turns
  the raw buffer into a `wgpu::Buffer` (the exact pattern in
  `anw/src/wgpu_ahb.rs`, `import_ahb_buffer`).

## Evidence for the blocker

1. `vendor/tract-wgpu/src/context.rs` exposes `wrap_external_buffer` and
   `wrap_external_tensor(buffer: wgpu::Buffer, datum_type, shape, strides)`
   (the softisp patch described in `vendor/tract-wgpu/README.softisp.md` item 4).
   It borrows a caller-owned buffer; it never creates one.
2. `vendor/tract-wgpu/src/context.rs` `WgpuContext::device()` is public, but
   `tract-wgpu` does not re-export the `wgpu` crate
   (`vendor/tract-wgpu/src/lib.rs` exports only context/kernels/coverage/jspi
   items). A caller cannot even name `wgpu::Buffer` without its own `wgpu` dep.
3. `cam-rust/cam-tract/Cargo.toml` depends on `cam-engine-common`, `cam-isp`,
   `cam-types`, `log`, `libc`, `tract-onnx`, `tract-core`, `tract-wgpu`. It has
   no `wgpu`, `wgpu-hal`, `ash` or `ndk-sys` dependency, so it cannot issue the
   raw Vulkan calls an external-memory import needs.
4. `anw/src/wgpu_ahb.rs::import_ahb_buffer` is `pub(crate)` and lives in a
   different `.so` (`anw` → `libsoftisp.so`, tract → `libcam_tract.so`). The
   `as_hal` `TypeId` check never matches across statically-linked wgpu copies
   (`docs/isp/20261219-presenter-device-isolation.md`), so it cannot be reused
   even if it were made public.

## What is already favourable (why it is feasible later)

* `wgpu` re-exports its hal layer: `pub extern crate wgpu_hal as hal;`
  (`wgpu-30.0.2/src/lib.rs:247`), so a cam-tract `wgpu` dependency alone gives
  `wgpu::hal::api::Vulkan` and `create_buffer_from_hal` without a direct
  `wgpu-hal` dependency.
* The wgpu Vulkan backend already **enables** `VK_KHR_external_memory_fd` and
  `VK_EXT_external_memory_dma_buf` at device creation whenever the adapter
  supports them (`wgpu-hal-30.0.2/src/vulkan/adapter.rs:1344-1351`), so the
  dma-buf fd route needs no vendor device-extension request. (The AHB
  extension itself is a separate, Adreno-gated question.)
* `wgpu-hal` exposes image imports (`texture_from_dmabuf_fd`,
  `device.rs:518`) but **no buffer import** helper, which is why `ash` is still
  required for a storage-buffer tensor.

## What remains (device-gated, out of this change)

1. Add `wgpu = "30"` and `ash = "0.38"` to `cam-tract` (workspace dependency
   discussion required), then implement the raw Vulkan buffer import mirroring
   `anw/src/wgpu_ahb.rs`'s `DMA_BUF_EXT` branch.
2. Bind it through `wrap_external_tensor(buffer, spec.datum, &spec.shape, ...)`
   and wait `io.acquire` before the GPU reads it (the acquire fence is not waited
   anywhere today).
3. Device-validate on the Adreno target (gralloc dual-purpose AHB, cross-`.so`
   rule) and byte-compare against the CPU fixture for tight and padded strides.

## What landed here

Pure, hermetic pieces in `cam-rust/cam-tract/src/engine.rs`, wired into the
Device arm:

* `device_input_spec` — the only heads a device buffer can bind with no host
  transform: `Verbatim/I32` → `[1,1,H,W/2]` (even width) and `Planar/I16` →
  `[1,1,H,W]`. `Planar/F32` and `Packed/I32` are host transformations by
  definition.
* `device_input_extent` — the strided plane extent `(H-1)*stride + W*2` (last
  row never clipped), rejecting a stride below one row and overflow.
* `DeviceInputCaps` / `DeviceInputRung` / `select_device_input_rung` — the rung
  policy (import-direct → import-repack → host-copy → reject), the tract twin
  of the DirectVulkan ladder for a buffer consumer.
* The Device arm now validates the tensor form and extent first (a handle that
  cannot hold its rows is `InvalidInput`, not `Unsupported`), then rejects with a
  diagnostic naming the exact import blocker. The host-copy fallback stays in
  place for the rung where the memory is host-readable (a memfd `Host` handle;
  a dma-buf fd is not host-readable, only an AHB CPU lock is).

Unit tests cover the spec table (including odd width), tight/padded/one-row
extents and the sub-row rejection, every rung-policy combination, and the
Device-arm error classification.

## Assumptions

* A dma-buf fd cannot be read with `pread` (dma-buf has mmap, not read), so
  without an AHB CPU lock there is no host-copy rung for `Device` today.
* `io.layout.stride` is the allocation row pitch. The AHB's true stride can be
  read via `IspIoBuffer::row_stride_or` only when a caller resolves
  `AHardwareBuffer_describe`; cam-tract has no production AHB FFI yet.
* The Adreno ICD advertises the external-memory extensions; unproven at
  runtime (`docs/isp/20261220-tract-ahb-zero-copy-feasibility.md` Step 0).
