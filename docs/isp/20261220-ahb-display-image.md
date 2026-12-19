# 2026-12-20 — Allocate the display AHB as an RGBA image and import it as a texture

## Symptom and evidence

Handing the output AHB to SurfaceFlinger via `ASurfaceTransaction` (the
`ahb_display` / Path B fallback) ANRs and gets the activity killed:

```
ANR in com.softisp.camera: Reason: App requested: Attempted to create an
ExternalTexture with size (122880000, 1) ... exceeds render target size limit
```

The staging AHB was a BLOB (`desc.width = capacity, desc.height = 1`), so
SurfaceFlinger treated the bytes as an RGBA image of `capacity * 4` pixels
wide — 122,880,000 at 1600x1200 — over the 16384 render-target limit. A BLOB
AHB is simply not displayable. The stats path also reported black frames on
this route. Root cause recorded in `docs/build/PRESENT_TRIALS.md`
("What the device showed so far").

## Design

The display slot is now allocated as an **image** AHB and imported on the
presenter device as a **texture**:

```
worker (inference device)                    presenter device (own VkDevice)
┌────────────────────────────────┐           ┌───────────────────────────────────┐
│ Burn CPU decode writes the     │           │ import_ahb_texture:               │
│ frame into the AHB CPU window  │  AHB      │   VkImage (R8G8B8A8_UNORM, real   │
│ (R8G8B8A8 image, real w/h)     │──────────▶│   w/h, OPTIMAL, SAMPLED|COLOR_    │
│ AHardwareBuffer_unlock (flush) │  shared   │   ATTACHMENT|TRANSFER_SRC,        │
│ hand AhbView to presenter      │  memory   │   UNDEFINED) over the AHB memory  │
│ slot stays busy until released │           │   (VK_ANDROID_external_memory_    │
└────────────────────────────────┘           │   android_hardware_buffer)        │
                                             │ texture_from_raw +                │
                                             │ TextureMemory::Dedicated          │
                                             │ WGSL samples it: letterbox +      │
                                             │ rotation, R/B swizzle (TODO)      │
                                             │ bounded poll -> release slot      │
                                             │ -> vkQueuePresentKHR              │
                                             └───────────────────────────────────┘
```

### `anw/src/ahb_output.rs`

- `AhbOutputSlot::allocate` always allocates
  `AHARDWAREBUFFER_FORMAT_R8G8B8A8_UNORM` at the frame's real width/height;
  capacity is exactly `width * height * 4` (`image_capacity_bytes`). The BLOB
  branch, the `graphics` field, `slot_capacity_bytes` (the `H*W*16` tensor
  slack) and the `direct_vulkan`-gated `new_graphics` are gone — the display
  slot has one shape now.
- Usage flags: `CPU_READ_OFTEN | CPU_WRITE_OFTEN` (the engine's CPU-window
  decode still fills the slot through the CPU mapping — the surface data path
  is unchanged) plus `GPU_FRAMEBUFFER | GPU_SAMPLED_IMAGE` so the presenter can
  import the same memory as a sampled image and the direct/MNN path can still
  import it for GPU writes. `GPU_DATA_BUFFER` is deliberately **not** set: the
  GPU storage-buffer pack path needs it and is gated off for image slots.
- `ahb_cpu_heap` (trial 15) keeps its flag but its meaning moved: on an image
  slot it drops the two GPU usage flags, so the allocation lands on the CPU
  heap and the presenter's texture import fails cleanly — the surface path
  retires to the CPU blit / AHB present. (Its original Turnip dma-buf
  motivation predates the image shape; an image import over a dma-buf fd is
  not wired up.)
- `AhbView` carries the AHB's allocated `width`/`height`
  (`image_width()`/`image_height()`): the image import must use the allocation
  extent, not the frame geometry the engine happened to decode.
- `is_image()` marks the slot shape for the worker's pack-path gate. It is
  `true` for every display slot now; the method keeps the pack path compiled
  and documented for a future data-buffer slot.

### `anw/src/wgpu_ahb.rs` — `import_ahb_texture`

Modeled on `import_ahb_buffer` but creating a `VkImage`:

1. `VkExternalMemoryImageCreateInfo` with
   `ANDROID_HARDWARE_BUFFER_ANDROID`, format `VK_FORMAT_R8G8B8A8_UNORM`
   (only `Rgba8Unorm` is accepted — there is no BGRA AHB format to map onto),
   extent `(width, height, 1)`, tiling `OPTIMAL`, usage
   `SAMPLED | COLOR_ATTACHMENT | TRANSFER_SRC`, sharing `EXCLUSIVE`, initial
   layout `UNDEFINED`.
2. `vkGetAndroidHardwareBufferPropertiesANDROID` -> `memory_type_bits`;
   intersected with `get_image_memory_requirements`, `DEVICE_LOCAL` preferred
   (same selection loop as the buffer import).
3. `vkAllocateMemory` with `VkImportAndroidHardwareBufferInfoANDROID` +
   `VkMemoryDedicatedAllocateInfo::image`, then `vkBindImageMemory`.
4. Wrap with `wgpu-hal`'s **public** `Device::texture_from_raw` and
   `TextureMemory::Dedicated` + no drop callback: wgpu-hal destroys the image
   and frees the imported `VkDeviceMemory` when the texture is dropped
   (`destroy_texture` frees `Dedicated` memory and destroys the image when the
   drop guard is `None`), while the `AHardwareBuffer` itself stays owned by the
   worker's slot. `TextureMemory::External` would have leaked the imported
   memory (nothing frees it), and a drop callback would need `Send + Sync`
   captures ash's handles do not provide.
5. `wgpu::Device::create_texture_from_hal::<Vulkan>` with
   `usage: TEXTURE_BINDING | COPY_SRC` and `initial_state:
   TextureUses::UNINITIALIZED` — the image contents belong to the engine's
   writes, and the first wgpu barrier establishes the sampling layout.

Only the AHB Vulkan extension is wired up (no dma-buf image fallback): a
driver without it (Mesa Turnip) gets an error, the presenter retires
(`FAILED`), and the CPU blit presents. `import_ahb_buffer` remains for the
camera input AHBs (RAW16).

### `anw/src/wgpu_present.rs`

- The import cache is keyed by `(AHB address, width, height)` and holds
  `wgpu::Texture`s; the presenter adds a `Linear`/`ClampToEdge` sampler.
- The WGSL replaces the packed-u32 storage buffer with
  `texture_2d<f32>` + `sampler` (binding 0/1, dims uniform moves to binding 2).
  The letterbox/rotation math is kept: the same destination-space clamping
  (`(p + 0.5) / scale - 0.5`) and the same axis permutations as the removed
  `source_index`, now mapped to continuous source UVs and sampled with the
  linear filter (the old manual 4-tap bilinear is equivalent for 90-degree
  rotations, as the old comment noted).
- The packed-u32 shader path is removed: no other caller used it. The packed
  BGRA words themselves still exist — the engine writes them, the CPU blit,
  stats and dump scripts consume them — only the presenter's consumption
  changed.
- `dump_source` copies the imported texture to a staging buffer
  (`copy_texture_to_buffer`, 256-aligned row pitch, de-padded on write): the
  dump file holds the raw texel bytes, i.e. exactly the packed words the
  engine wrote — byte-identical layout to the old buffer dump, so
  `scripts/screen_vs_dump.py` keeps working.
- `verify`/`verify_layouts` bind the imported texture + sampler (the proof
  pattern never samples it, but the bind group must be valid).

### Channel order — known mismatch, shader swizzle + TODO

The display pack (`OUTPUT_FORMAT = PackedRgb`,
`cam-isp::isp.display_uint32_bgra` / Burn's GPU pack / the CPU decode) emits
little-endian **BGRA** words: memory bytes `B, G, R, A`. The AHB image format
is `R8G8B8A8_UNORM`: bytes `R, G, B, A`. The presenter shader therefore samples
and swaps R/B (`vec3(c.b, c.g, c.r)`) with a `TODO(ahb-image-followup)` comment.

The follow-up is to make the display pack emit RGBA natively instead of
swizzling — `OutputFormat::Rgba` already exists end to end (cam-isp's
`isp_display_op_type` maps it to the fused `isp.display_uint8_rgba` shader;
Burn's `decode_rgb` packs `[R,G,B,255]`; tract's F32 decode interleaves planes
in order), so the switch is a format selection plus the CPU-blit/stat
consumer updates, not new reorder logic. It is deliberately **not** in this
changeset: it touches every engine's output path, while this task is the AHB
image/texture plumbing.

Consequence on the fallback path: `ahb_display` hands the AHB straight to
SurfaceFlinger, which reads it as `R8G8B8A8` — no shader to swizzle — so until
the pack emits RGBA natively, Path B shows R/B-swapped colours. The ANR is
fixed either way (the buffer is displayable now).

### `anw/src/pipeline_runner/worker.rs`

- The GPU storage-buffer pack path (inference-device `import_ahb_buffer` +
  `wgpu_pack::PackPipeline`) is gated on `slot.is_image()`: the display AHB no
  longer carries `GPU_DATA_BUFFER`, so the gate logs once per worker
  ("display AHB is an RGBA image; GPU storage-buffer pack unavailable, using
  the CPU output window") and sets `gpu_ahb_disabled`; the CPU output window
  path below is unchanged and is what fills the AHB for the surface handoff.
  (On device this path could not work anyway — the cross-`.so` `as_hal`
  mismatch — see `docs/isp/20261219-presenter-device-isolation.md`.)
- `refresh_output_slot` lost its `direct_vulkan`/`ahb_display` branch: every
  display slot is the image allocation now, whatever the present path.

### Containment (kept)

`IN_FLIGHT`, the `SlotLease` release before `present`, the bounded polls
(`wait_for_copy`, `bounded_poll`), the trace stages (29/30 now bracket the
texture import), the `FAILED` retirement and `WINDOW_OWNED` are all unchanged.
A failed texture import retires the surface path exactly like a failed buffer
import did; the worker never blocks on the presenter.

## API details verified (wgpu-hal / wgpu / ash 30.0.2 / 0.38)

- `wgpu_hal::vulkan::Device::texture_from_raw(vk_image, &TextureDescriptor,
  Option<DropCallback>, TextureMemory) -> Texture` is **public**
  (`wgpu-hal-30.0.2/src/vulkan/device.rs:296`); `Texture` itself has no public
  constructor (private fields, `mod.rs:817`).
- `TextureMemory::Dedicated(memory)` is freed by `destroy_texture`
  (`device.rs:1232-1250`); `External` is not (hence `Dedicated`). With no drop
  callback, `destroy_texture` also destroys the image.
- `wgpu-core` destroys a `TextureInner::Native` hal texture when the wgpu
  `Texture` is dropped (`wgpu-core-30.0.2/src/resource.rs:1556-1559`).
- `wgpu::Device::create_texture_from_hal::<A>(hal_texture, desc,
  initial_state)` takes the hal texture by value and
  `wgt::TextureUses::UNINITIALIZED` is the documented state for wrapped
  resources whose contents may be discarded (`wgpu-30.0.2/src/api/device.rs:341`).
- `wgpu::TextureUses` / `wgpu::TextureFormat` / `wgpu::Extent3d` are re-exported
  at the wgpu root; `wgpu::hal` is the wgpu-hal crate root
  (`pub extern crate wgpu_hal as hal`), so `hal::TextureDescriptor` and
  `hal::vulkan::TextureMemory` are nameable. `MemoryFlags` is not re-exported —
  the field is filled with `Default::default()`.
- `ash::Device::get_image_memory_requirements(vk::Image)` is core Vulkan 1.0
  (`ash-0.38/src/device.rs:2624`).
- ash handles (`ash::Device`, `vk::Image`, …) are **not** `Send + Sync`, so a
  `DropCallback` (which must be) cannot capture them — another reason for
  `TextureMemory::Dedicated` + no callback.

## Assumptions

- **NEEDS-DEVICE-TEST:** the Adreno driver accepts an `R8G8B8A8_UNORM` AHB
  (with `GPU_SAMPLED_IMAGE | GPU_FRAMEBUFFER`) as an external `VkImage` via
  `VK_ANDROID_external_memory_android_hardware_buffer`. The buffer import of
  the same memory worked on device (the surface path ran at ~4.9 fps), but the
  image path is new. If `vkCreateImage`/`vkAllocateMemory` refuses it, the
  import errors, the surface path retires, and the CPU blit presents — the
  pipeline stays alive.
- The first wgpu barrier on the imported image (UNINITIALIZED -> sampled) is
  accepted by the driver for external memory; wgpu emits the transition
  automatically.
- `job.width/height` (the engine's final geometry) equals the AHB's allocated
  extent in practice: the engine's CPU decode applies rotation before writing
  and `submit()` passes `rotate = 0` (the isolation doc's contract). The
  capacity check rejects a frame larger than the AHB; the shader normalises UVs
  by `dims.display` (the job geometry), so a transposed frame would sample the
  wrong extent — a pre-existing contract, unchanged.
- The import cache staleness risk is unchanged from the buffer path: a slot
  recreated at the same address with the same geometry would keep the old
  import (documented in the isolation doc); slots are only recreated on
  pipeline rebuild, which also rebuilds the presenter.
- The MNN/direct Vulkan path that imports the AHB as a `VkBuffer` for GPU
  writes: the image AHB keeps `GPU_FRAMEBUFFER` (the flag the old
  `new_graphics` allocation had, which that path relied on), so its import
  behaviour class is unchanged — unverified on device either way.

## Files

- `anw/src/ahb_output.rs` — image allocation, usage flags, `AhbView` extent,
  `is_image()`, BLOB/`graphics`/`new_graphics`/`slot_capacity_bytes` removal.
- `anw/src/wgpu_ahb.rs` — `import_ahb_texture`.
- `anw/src/wgpu_present.rs` — texture import cache + sampler, WGSL sampling
  with the R/B swizzle TODO, texture dump, verify bind groups.
- `anw/src/pipeline_runner/worker.rs` — pack-path gate, `refresh_output_slot`
  simplification.

## Verification pending the main agent (shared target dir)

```
cargo fmt --all -- --check
cargo clippy -p softisp-anw --all-features --no-deps -- -D warnings
cargo test -p softisp-anw --lib --no-fail-fast
```

On device (with `/sdcard/download/softisp-surface-trace` armed):
`AHB import begin/end` (stages 29/30), `copy wait begin/end`, `present
begin`; the `display AHB is an RGBA image; GPU storage-buffer pack
unavailable` gate line; and on the Path B fallback (`softisp-burn-surface-off`
+ `ahb_display`), no ExternalTexture ANR — the preview shows R/B-swapped
colours until the RGBA-native pack follow-up lands.