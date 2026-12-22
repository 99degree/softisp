# DirectVulkan input-AHB regulation ladder

Date: 2026-12-22
Branch: `agent-dv-input-regulate` (worktree `~/worktree/dv-input-regulate`)
Status: implemented, waiting for the device gate

## Symptom

With the input AHB enabled, every frame reached the DirectVulkan engine but
failed at the input import:

```
process failed: pipeline error: AHB input image unavailable:
format=0 externalFormat=0 memoryTypeBits=0x18 formatFeatures=0x20000
```

The Adreno driver reports no `VkFormat` and no implementation-defined external
format for the camera AHB, and none of the explicit 16-bit candidates could be
imported either. The display AHB import (the output path) is unaffected: the
failure is specific to sampling the camera plane as a `VkImage`.

## Design

The direct AHB image import stays the primary path. Only when it fails does the
engine run a regulation ladder, entirely inside its own Vulkan session (engines
are exclusive; nothing is shared across `.so` boundaries). Each rung does its
work on the DV GPU; a CPU copy is the last resort.

| Rung | Method | Engine image | ISP scale |
|------|--------|--------------|-----------|
| 1 | direct AHB image import (`create_sampled_ahb_image`) | driver-chosen | format-derived |
| 2 | AHB/fd **buffer** import + compute repack (`raw16_repack.comp`) | `R32_SFLOAT`, sampled + storage | `1.0` |
| 3 | buffer import + `vkCmdCopyBufferToImage` (present-layer style pack) | `R16_UNORM`, sampled + transfer-dst | `65535` |
| 4 | `AHardwareBuffer_lock` CPU copy into staging, then upload | `R16_UNORM` | `65535` |

Rung 2 is the method the Burn engine already uses for its GPU input staging
(`BurnEngine::begin_gpu_input` + `anw/src/wgpu_input.rs`): the camera AHB is
imported as a buffer on the engine's device and a compute pass writes the
engine's expected input. Burn de-interleaves RAW16 into its `[1,2,H,W/2]` i32
tensor planes; DV's ISP expects a float sampled image of raw counts, so the DV
mirror re-addresses each `u16` sample by the AHB row stride and stores it in
`R32_SFLOAT`.

Rung 3 is the input-side analogue of the output present treatment: a GPU copy
into an image the driver can sample, with `VkBufferImageCopy::bufferRowLength`
carrying the AHB row stride.

### Exactness

This is a format/layout conversion, never a filter:

* Rung 2: `float32` represents every integer up to `2^24`, so every `u16`
  sample is stored exactly; the ISP multiplies by `1.0`.
* Rung 3/4: `R16_UNORM` stores the same `u16`; the ISP reads `v / 65535` and
  multiplies by `65535`. The product's absolute error is below `0.008`, so it
  rounds back to exactly `v` for every `0 <= v <= 65535`.
* Rows are always addressed with the gralloc stride (`AhbLayout::stride`
  samples = `stride * 2` bytes); the last row is never clipped.

The Rust twin `cam_vulkan::sys::raw16_plane_bytes` documents the extent math
and is unit-tested (tight, padded and bogus strides).

### Logging

The direct import logs the driver's AHB description (unchanged). When a rung
succeeds it logs once per rung:

```
direct_vulkan: input AHB regulated on the GPU (rung 2: buffer import + R32F compute repack)
```

The expected device log for this camera is one such line followed by normal
frames.

## Assumptions

* The camera AHB is a single-plane RAW16 buffer (one `u16` per sample), with
  the row stride in the native handle's layout ints - the same assumption the
  existing fd-strided path (`dv_run_ahb_fd_image_isp`) makes.
* The AHB (or its dma_buf fd) can be imported as a `VkBuffer` with storage /
  transfer usage. If the AHB handle fails, the fd path is tried; if both fail,
  rung 3/4's CPU path still only needs lock access.
* `R32_SFLOAT` storage-image support is mandatory in Vulkan; the code still
  probes `optimalTilingFeatures` before creating anything.

## Verification

* Shaders: `glslangValidator -V raw16_repack.comp -o raw16_repack.spv` +
  `spirv-val raw16_repack.spv` (done; the `.spv.inc` is generated from it).
* `cargo fmt --all -- --check`.
* Rust unit tests for `raw16_plane_bytes` (main agent runs the build).
* Device gate: launch the shim APK, confirm the rung line, then check the
  frame is not black / matches the CPU parity fixtures.
