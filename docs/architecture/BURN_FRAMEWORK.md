# The Burn framework in softisp

Status: reference, 2026-12-13. Covers the `cam-burn` crate, how a frame moves
through it, and how its output reaches the display AHB. The companion doc
[`docs/isp/20261213-burn-mnn-ahb-alignment.md`](../isp/20261213-burn-mnn-ahb-alignment.md)
compares this with the MNN AHB path.

## 1. What Burn is here

[Burn](https://burn.dev) is a Rust tensor framework: a backend-generic tensor
API over `cubecl`, which in turn targets CUDA, ROCm, Metal, Vulkan, wgpu and
the CPU. softisp uses it for the neural/ISP graph in `cam-rust/cam-burn`
(`softisp_burn`), selected through the same `IspEngine` factory as MNN and the
CPU engine.

It is not a separate pipeline: `BurnEngine` implements
`cam_isp::engine::IspEngine`, receives the same `ProcessParams` as
`MnnEngine`, and returns the same `IspFrame` shape.

## 2. Module map

| Path | Role |
|------|------|
| `cam-rust/cam-burn/src/engine.rs` | `BurnEngine`, `BurnBackend`, engine factory registration, 3A controller feedback, phase timings. |
| `cam-rust/cam-burn/src/pipeline.rs` | `BurnPipeline`: model dispatch, input tensor assembly, decode, display pack, stats batching. |
| `cam-rust/cam-burn/src/model.rs` | `IspRectifier`: the neural controller (features + inference) and its output params. |
| `cam-rust/cam-burn/src/features.rs` | `RectifierFeatures`: builds the controller input vector from a frame. |
| `cam-rust/cam-burn/src/generated/` | Rust models imported from the same ONNX protobuf MNN consumes (`pipeline_lite/med/heavy/fused`). |
| `cam-rust/cam-burn/src/wgpu_output.rs` | Reaches the `wgpu::Buffer` behind a display tensor (wgpu backend only). |
| `cam-rust/cam-burn/src/onnx_compat.rs` | Op compatibility shims for the imported graphs. |

## 3. Backends

`BurnBackend` selects the runtime:

| Variant | Burn feature | Runtime | Notes |
|---------|--------------|---------|-------|
| `Cpu` | `ndarray` | `NdArray` | Portable host fallback, used when no GPU path is enabled. |
| `Vulkan` | `vulkan` | native Vulkan via cubecl | Needs a Vulkan 1.2 device with buffer device address; the Adreno ICD on the target is 1.1. |
| `Wgpu` | `wgpu` | wgpu | Portable WGSL path; wgpu picks Vulkan on Android. This is the default in the APK. |

All Burn factories register at priority `BURN_PRIORITY = 100`, above MNN's
Vulkan backend (99) and the CPU engine (70). Registration is feature-gated, so
a build without the Burn features is unaffected. When both GPU paths are
compiled, `wgpu` wins (`engine.rs`).

The wgpu device is created once per `BurnEngine` with
`Device::wgpu_options().init_with_setup()`. That returns the `Device` *and* the
`WgpuSetup` (instance, adapter, device, queue), which the engine keeps so the
app can import the output AHB on the exact same device.

## 4. How a frame flows

`BurnEngine::process_frame` (`engine.rs`):

1. **Resolve pending stats** from the previous frame (`take_pending_stats`).
   The blocking GPU sync happens here, after the previous frame was
   presented, and the shared 3A controller is updated before prediction.
2. **Predict** (`IspRectifier`): build `RectifierFeatures` and apply the
   `sanitize_ccm` / `guard_awb_gains` gatekeepers. The neural inference itself
   runs on a background `burn-rectifier` thread (its `into_data()` is a
   synchronous GPU readback); the worker only submits features and reuses the
   last completed prediction, so it never waits. The controller can share
   state with the other worker (`share_controller`). NdArray inference was
   measured at ~281 ms versus ~213 ms for the GPU phase, so the GPU stays.
3. **Tune params**: merge the predicted CCM/WB/tone into the incoming
   `IspParams` and build the `ProcessParams` the pipeline runs with.
4. **Run the pipeline** (`BurnPipeline::run`):
   - `context()`: expose controller/per-frame values (CCM, AWB, exposure,
     LSC, tone) as runtime tensor inputs.
   - `frame_tensor()`: deinterleave/upload the RAW frame (honours
     `input_row_stride` for a locked camera AHB).
   - `model.forward(...)`: the generated graph (CFA, BLC, demosaic, CCM,
     tone, edge enhancement, saturation, stats branches).
   - `decode()`: display conversion plus statistics batching.
5. **Build `IspFrame`** with data (or an external buffer), params, aux stats
   and phase timings.

ISP parameters always travel as MNN/Burn tensor inputs, never as Rust
function arguments (see `AGENTS.md` §8.2).

## 5. Statistics

The stats branch outputs (calibration, channel means, zone grid, tone,
histogram) are concatenated into one tensor and stored in `pending_stats`
instead of being read back immediately. `parse_stats` runs at the start of the
next frame. This keeps the readback's GPU synchronisation off the display
critical path, at the cost of one frame of lag in the controller's
measurements (the controller itself is updated before prediction, so it is
not lagged). The readback is not payload-bound: the fixed wgpu round trip
dominates, which is why the cadence and scene-change tracking matter more
than shrinking the stats tensor (see `docs/isp/20261213-burn-stats-readback.md`).

Scene change also drives coefficient response: `IspController::scene_change`
(the channel-mean trend, 0..1) acts as a floor on the AWB and tone smoothing
alphas (`response_alpha` in `controller_awb.rs`), so a cut snaps the frame's
CCM/WB/tone metadata to the new scene instead of easing in at the
steady-state rate. `BurnEngine` forwards the same value into
`ProcessParams::scene_change`, where a high value also forces a statistics
measurement (`SCENE_CHANGE_THRESHOLD`).

## 6. Display output and AHB

`OutputFormat` decides the display bytes. The canonical display format is
`PackedRgb`: one BGRA word per pixel
(`B | G<<8 | R<<16 | 0xFF<<24`), the same layout the fused
`isp.display_uint32_bgra` shader emits for MNN.

There are two output paths:

### 6.1 Host path (default fallback)

`decode_rgb` packs the `[1,3,H,W]` f32 tensor into words on the GPU
(`pack_display_words`), reads them back with `into_data()`, optionally rotates
on the host, and writes the bytes into the caller's `output_buffer` (the
locked AHB CPU mapping) or returns them in `IspFrame::data`.

### 6.2 GPU AHB path (wgpu)

When `ProcessParams::output_ahb` is set and `output_buffer` is not, the engine
assumes the caller imported the AHB on its device and stages the display
tensor instead of reading it back:

- `BurnPipeline::stage_gpu_display` keeps the tensor alive (so cubecl keeps
  its allocation bound) and hands out `WgpuTensorBuffer`
  (`wgpu_output::wgpu_tensor_buffer`) with the raw buffer, offset and size.
- `anw` reclaims the buffer, imports the AHB as a `wgpu::Buffer` on the same
  device (`anw::wgpu_ahb::import_ahb_buffer`), and runs one compute pass
  (`anw/src/wgpu_pack.rs`) that packs RGB planes into BGRA words **directly
  into the AHB**.
- The pass then `device.poll(Wait)`s, so the AHB is complete before it is
  handed to the presenter. No release fence is needed.
- The presenter consumes the AHB through Path B
  (`AhbDisplay::present_ahb_raw`, `ASurfaceControl`), exactly like MNN.

If the AHB import is unavailable, `anw` falls back to the host path by
locking the AHB CPU window and passing `output_buffer`.
`SOFTISP_BURN_GPU_AHB_OFF` (or `/sdcard/download/softisp-burn-gpu-ahb-off`)
forces that fallback for field debugging even when the import works.

Why the same device matters: Vulkan memory is not shareable across devices
unless it was allocated with an export handle type. Burn's tensors live on
cubecl's `VkDevice`, so any scheme that reads them on another device
(direct-Vulkan tail, MNN display tail, a second wgpu device) is impossible
without exporting Burn's memory. The pack must run on the device that owns
the tensor.

### 6.3 AHB slot and presentation

`anw::ahb_output::AhbOutputSlot` owns one `AHardwareBuffer` per worker,
reused for the session: a `BLOB` buffer with `GPU_DATA_BUFFER` (or a graphics
buffer with `GPU_FRAMEBUFFER` for the direct-Vulkan display path), a CPU
mapping, a generation counter and a busy/handoff pair. `begin_gpu_window`
unlocks the CPU mapping before a GPU write; `begin_worker_window` re-locks it
for a CPU write. `AhbView` is what travels to the presenter, which presents it
through `ASurfaceControl` and then marks the slot free.

## 7. Feature and build matrix

| Feature | Effect |
|---------|--------|
| `cam-burn/wgpu` | `burn/wgpu` + `burn/extension` + direct `burn-wgpu` (with `fusion`), `burn-dispatch`, `cubecl` deps |
| `cam-burn/vulkan` | `burn/vulkan` |
| `anw/burn-wgpu` (default) | `burn` + `cam-burn/wgpu` |
| `anw/burn-vulkan` | `burn` + `cam-burn/vulkan` |

`vendor/cubecl-wgpu` is patched in via `[patch.crates-io]` so the Vulkan device
can enable `VK_ANDROID_external_memory_android_hardware_buffer` when the ICD
supports it (Adreno does; Mesa Turnip does not, it has dma_buf instead).

## 8. Failure modes

- AHB import unsupported → CPU window, host readback, CPU blit.
- Display tensor not on the wgpu backend → `IspError::Unsupported` from
  `stage_gpu_display`; the frame is dropped and the slot is released.
- Pack failure → the frame is dropped with a warning and the slot is marked
  free (never left busy, which would stall the next frame).
- Fusion: the `cam-burn/wgpu` feature enables `burn/fusion` and
  `burn-wgpu/fusion`, so the `Cube` dispatch variant is
  `Fusion<CubeBackend>` and tensors are deferred `FusionTensor`s. The AHB
  buffer bridge (`wgpu_output.rs`) drains a tensor's stream through the
  fusion client's resolver (`resolve_tensor_float`/`_int`), which executes
  the fused operations and materializes the inner `CubeTensor` before its
  `wgpu::Buffer` is read. Holding the `FusionTensor` keeps the allocation
  bound.

## 9. Key files

```
cam-rust/cam-burn/src/engine.rs        BurnEngine, BurnBackend, WgpuSetup ownership
cam-rust/cam-burn/src/pipeline.rs      model dispatch, decode, display pack, stats
cam-rust/cam-burn/src/wgpu_output.rs   Tensor -> wgpu::Buffer bridge
anw/src/wgpu_pack.rs                  RGB -> BGRA compute pass into the AHB
anw/src/wgpu_ahb.rs                   AHardwareBuffer -> wgpu::Buffer import
anw/src/ahb_output.rs                 output AHB slot, CPU/GPU windows
anw/src/pipeline_runner.rs            worker loop, AHB binding, presentation handoff
```
