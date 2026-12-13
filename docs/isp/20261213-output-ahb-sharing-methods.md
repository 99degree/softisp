# Output AHB sharing methods for the Burn/ISP path

Status: analysis, 2026-12-13. Complements the output zero-copy TODO in
[`docs/overview/ROADMAP.md`](../overview/ROADMAP.md).

## 1. What has to be shared

The display frame is produced on the GPU by the ISP graph and consumed by
Android's compositor through an `ANativeWindow` buffer (an
`AHardwareBuffer`). "Output AHB sharing" therefore has two independent
problems:

1. **Producer side** - getting the GPU-written pixels into memory the
   compositor can see (the AHB).
2. **Consumer side** - handing that AHB to SurfaceFlinger with the right
   fence and without a CPU blit.

The consumer side already has two implementations in `anw`:
`WindowTarget::present()` (CPU blit into the locked window buffer) and the
Path B presenter (`ahb_output` + `ASurfaceControl`, `present_ahb_raw`), which
queues the AHB by handle. The open problem is the producer side.

## 2. The constraint that eliminates most designs

**The GPU work must happen on the same `VkDevice` that owns the output
tensor.** Vulkan memory is not shareable across devices unless it was
allocated with an export handle type. Burn's tensors live on cubecl's device;
softisp's `direct_vulkan` and the MNN fork each own *different* devices. So
any scheme that reads Burn's output on another device (direct Vulkan tail,
MNN display tail, a separate wgpu device) is impossible without exporting
Burn's memory - which cubecl does not do.

That leaves the Burn-side device, and the practical difficulty is reaching
its buffer and its `wgpu::Device` from application code.

### Driver capability matrix (this device)

| ICD | AHB extension | dma_buf extension |
|-----|---------------|-------------------|
| Adreno vendor (production) | yes | no |
| Mesa Turnip | no | yes |

(`docs/isp/20261128-hotpath-optimization.md` §"Mesa Turnip comparison".)
The vendored `cubecl-wgpu` patch now enables the AHB extension where
supported, so both routes have a memory-import mechanism on one ICD or the
other.

## 3. Method catalogue

Legend for **copy**: `none` = the GPU writes directly into shared memory,
`gpu` = one GPU-to-GPU copy, `host` = a GPU→CPU readback plus a CPU copy.

### 3.1 Host-mediated (no sharing)

| # | Method | Copy | Status |
|---|--------|------|--------|
| H1 | Read tensor back, `memcpy` into the locked AHB (`ProcessParams::output_buffer`) | host | landed (`7480ffcd`) |
| H2 | GPU-pack the display tensor to BGRA words before the readback | host, 3x smaller | landed (`6c095c22`) |
| H3 | Defer/overlap the readback with presentation (double-buffer the AHB) | host, hidden | TODO |
| H4 | `into_data_async` + a second worker so the readback runs while the next frame computes | host, hidden | partly inherent in the dual-worker design |

These are not zero-copy, but H1+H2 are the only fully working path today and
H2 already cut the readback from 12 to 4 bytes/pixel.

### 3.2 Same-device GPU copy into an AHB-backed buffer

The output tensor stays where it is; the AHB is imported as an extra
`wgpu::Buffer` on the same device and the display tensor is copied into it.

| # | Method | Copy | Blockers |
|---|--------|------|----------|
| G1 | `wgpu::hal::vulkan::Buffer::from_raw_managed` + `Device::create_buffer_from_hal` (helper landed in `anw/src/wgpu_ahb.rs`) | gpu | need the output `wgpu::Buffer` and the `wgpu::Device` |
| G2 | Patch cubecl's `create_storage_buffer` to import a registered AHB instead of allocating | gpu (or none if targeted) | needs cubecl-core/server registration API + which tensor gets it |
| G3 | Upstream wgpu external-memory API | gpu | [wgpu#7819](https://github.com/gfx-rs/wgpu/issues/7819) - unassigned, no PR, no milestone |
| G4 | Patch burn-fusion to expose the materialized tensor, then G1 | gpu | fork of burn-fusion |

G1 is the closest to working: the AHB import primitive compiles, and the
`cubecl-wgpu` patch provides the extension. What is missing is reaching
Burn's buffer and device (see §4).

### 3.3 Make the output tensor AHB-backed (true zero-copy)

| # | Method | Copy | Blockers |
|---|--------|------|----------|
| Z1 | cubecl foreign-handle API ([cubecl#1749](https://github.com/tracel-ai/cubecl/issues/1749), Option A) | none | unassigned, no PR; design discussion only |
| Z2 | cubecl allocator hook: `WgpuStorage` allocates from a caller AHB | none | cubecl-core/server API, pool targeting |
| Z3 | Patch `WgpuStorage::create_buffer` to return an AHB-backed `WgpuMemory` for a registered size | none | same as Z2, plus fragile size matching |

Z1 is the upstream-shaped answer and would also let the AHB be the input.

### 3.4 Present without an AHB at all

| # | Method | Copy | Notes |
|---|--------|------|-------|
| S1 | Create a `wgpu::Surface` from the `ANativeWindow` (raw-window-handle; `anw` already owns the window) and render the display tensor into the swapchain image with a fullscreen pass | none | needs the wgpu device/instance and the output buffer; avoids the AHB slot, the Path B probe and the CPU blit entirely |
| S2 | Drive the Vulkan swapchain ourselves on `direct_vulkan` | none | impossible: the tensor is on Burn's device |
| S3 | Keep Path B (`ASurfaceControl` + AHB) as today | none (consumer side) | already implemented; needs a GPU-written AHB |

S1 is architecturally the cleanest zero-copy output: the compositor's own
buffer becomes the render target, so there is nothing to import or copy.
It still needs the same Burn-side access as G1.

### 3.5 Memory-primitive choices

Once an import exists, these are the variants:

| Primitive | Use on this device | Notes |
|-----------|--------------------|-------|
| AHB as `VkBuffer` | Adreno | the output slot is a `GPU_DATA_BUFFER` BLOB; suitable for storage |
| AHB as `VkImage` | Adreno | needed if the consumer wants an image; ANativeWindow buffers are already gralloc images |
| dma-buf fd (`VK_KHR_external_memory_fd` + `VK_EXT_external_memory_dma_buf`) | Turnip only | `anw::wgpu_ahb::ahb_fd` extracts the fd |
| OPAQUE_FD | where supported | not useful cross-process on Android |
| Implicit AHB fence vs explicit `sync_file`/`VkSemaphore` | both | `cam-ipa::fence` already has `SyncFence`/`AhbFenceState` types |

### 3.6 Bridging the fusion/dispatch barrier

Burn 0.22 erases the backend (`BridgeTensor` → `DispatchTensor`). With the
`extension` feature the bridge is public, but the `Cube` variant is
`Fusion<CubeBackend>` whenever `burn-cubecl/fusion` is on (it is), and
`FusionTensor` exposes no materialized inner tensor.

| # | Method | Feasible | Notes |
|---|--------|----------|-------|
| B1 | `DispatchKindConversion::<Cube>::try_into_backend` + `.float()` | no | returns `FusionTensor`; attempted and reverted |
| B2 | Custom non-fusible backend op (`backend_extension`); fusion must materialize inputs before calling it | maybe | the most promising way to get a real `CubeTensor` inside the op |
| B3 | Patch burn-fusion to expose the inner tensor | yes, but a fork | |
| B4 | Disable the `fusion` feature globally | yes, but changes the whole app | feature unification makes it a workspace-wide decision |
| B5 | Capture backend (`burn/capture`) to observe tensors | maybe | not a production path |

## 4. Ranking

1. **S1 / G1 with B2** - zero-copy or one GPU copy, stays on the existing
   device, no new memory model. The open risk is B2 (does fusion hand a
   materialized `CubeTensor` to a custom op?) and device ownership.
2. **H2 + H3** - already partly landed; hides the remaining readback without
   touching the GPU boundary.
3. **Z1 / G3** - correct long-term, but upstream: no assignee, no PR, no
   milestone as of 2026-12-13.

## 5. What is already landed

- `7480ffcd` - display frame written straight into the locked output buffer.
- `6c095c22` - GPU pack to BGRA words, 4 B/px readback.
- `09636038`, `dbd288fc` - primitive `DisplayBlock` ARGB8888 alignment.
- `301dc4f9` - vendored `cubecl-wgpu` AHB device-extension patch.
- `anw::wgpu_ahb::import_ahb_buffer` - AHB → `wgpu::Buffer` import primitive.

## 6. Open questions to settle before more code

- Does a non-fusible custom op receive materialized `CubeTensor`s (B2)?
  Answerable by a small experiment on the wgpu backend.
- Can `anw` own the `WgpuSetup` (it already owns the window) and pass the
  device to the engine without breaking the engine factory contract?
- Is the ~3% frame-time payoff worth the added unsafe surface, or should
  this wait for cubecl#1749?
