# Aligning the Burn AHB path with the MNN AHB path

Status: analysis + plan, 2026-12-13. Companion to
[`docs/architecture/BURN_FRAMEWORK.md`](../architecture/BURN_FRAMEWORK.md) and
[`docs/isp/20261213-output-ahb-sharing-methods.md`](20261213-output-ahb-sharing-methods.md).

The goal is one display contract for both engines: the GPU writes the frame
into the output AHB, the presenter hands that AHB to SurfaceFlinger (Path B),
and a CPU window remains only as a fallback. This doc records where each path
stands and what is left to align. The concrete steps for bringing MNN onto the
Burn contract are in
[`20261213-mnn-ahb-convergence-plan.md`](20261213-mnn-ahb-convergence-plan.md).

## 1. MNN path today (verified in `cam-rust/cam-isp/src/mnnengine.rs`)

- **Capability is decided inside the engine.** `zero_copy =
  output_buffer.is_some()`; `output_ahb` additionally requires a binding whose
  `len` covers the fused worst case (`target_w * h * 16 * 4`). If the AHB is too
  small the engine warns and uses the host copy.
- **Import happens before the first resize.** The AHB must be bound while the
  session tensors have no backing memory: MNN's Vulkan backend imports it in
  `onAcquire`. Binding later leaves a normal device buffer and the CPU mapping
  stays black. The binding is then reused for every frame on that worker.
- **Execution writes the AHB.** With `meta.output_ahb`, `mnn_run_ahb_output`
  runs the graph and does **no** `copyToHostTensor`; `OutputHome::Ahb` returns
  empty host data.
- **Fallback stays in the engine.** If the import did not survive the resize
  (`n == -10`), the engine copies into the CPU mapping rather than dropping
  the frame, and logs MNN's error plus the pool/AHB state.
- **Signalling is `external_data`.** Whenever `zero_copy` is true and an
  `output_buffer` exists, `IspFrame::external_data` is set - for the AHB write
  and for the host fallback alike. The presenter keys Path B off
  `done.ahb.is_some()`, which the worker derives from that field.
- **The CPU window stays open.** `anw` calls `begin_worker_window()` for MNN;
  the mapping is the fallback target and the black-AHB diagnostic samples it.
- **A black AHB is diagnosed** by sampling the mapping when the GPU wrote it,
  because a lost binding otherwise presents as an all-black screen.

## 2. Burn path today (verified in `cam-burn` and `anw`)

- **Capability is decided in the app.** `pipeline_runner` downcasts to
  `BurnEngine`, checks `wgpu_setup()`, and tries `import_ahb_buffer` once per
  output slot. On success the AHB buffer is cached; on failure the app disables
  the GPU path for the worker and keeps the CPU window.
- **Import happens after inference.** The engine stages the `[1,3,H,W]`
  display tensor (`stage_gpu_display`) and `anw` packs it into the AHB with a
  compute pass (`wgpu_pack`) after `process()` returns.
- **Execution is split.** Burn produces the RGB tensor; `anw` owns the display
  conversion into the AHB. The words are identical to MNN's
  (`B|G<<8|R<<16|0xFF<<24`, shared `DisplayBlock` constants).
- **Fallback is chosen before inference.** If the import fails, `anw` locks the
  CPU window and passes `output_buffer`; Burn then packs and writes on the CPU.
  There is no post-import fallback inside the engine.
- **Signalling is now aligned.** `Done.ahb` is set when `external_data` is
  present (CPU write) or the GPU pack succeeded (`71b500a8`).
- **Synchronization is an explicit wait.** The pack submits on the same queue
  and `device.poll(Wait)`s before the frame is handed to the presenter, so no
  release fence is needed. MNN's `mnn_run_ahb_output` likewise returns after
  the GPU work.
- **The CPU window is closed before the GPU write** (`begin_gpu_window`) and
  re-opened only for the fallback. This follows the AHB contract that a
  mapping must not stay open across a GPU write; MNN keeps its mapping open
  because it also needs it for the fallback and diagnostics.
- **A bound slot is always released.** If the frame is not presented through
  the AHB (engine error or failed pack), the worker marks the slot free
  instead of leaving it busy, which would stall the next frame.

## 3. Differences that matter

| Concern | MNN | Burn |
|---------|-----|------|
| Capability decision | engine | app |
| AHB import | engine, before resize, once per worker | app, after inference, once per slot |
| Display conversion | fused graph op | separate compute pass |
| GPU wait | inside `mnn_run_ahb_output` | `device.poll(Wait)` after submit |
| Fallback | inside engine after failed import | app picks CPU window up front |
| CPU mapping during GPU write | kept open | closed |
| Size check | graph worst case before binding | tensor/buffer sizes in the pack |
| AHB signalling | `external_data` | `external_data` or pack flag (now unified) |
| Stats | host readback | host readback (deferred one frame) |

## 4. Alignment plan

Ordered by value per unit of risk.

1. **Unify the AHB signal (done, `71b500a8`).** Both engines now mark the
   frame as AHB-backed through the same worker-side flag, so the presenter
   treats them identically.
2. **Move the AHB import into `cam-burn`.** The engine now owns the
   `WgpuSetup`, so it can import the AHB (via a thin helper) and decide
   capability itself, like MNN. `anw` would keep only the AHB slot and the
   presenter. This removes the app-side downcast and the split ownership of
   the display conversion.
3. **Adopt MNN's pre-check.** Validate `pixels * 4 <= binding.len` (and the
   input tensor size) before deciding the GPU path, and log the numbers when
   it does not fit, instead of discovering it in the pack.
4. **Keep a real fallback.** If import or pack fails after the GPU window was
   opened, re-lock the CPU window and write the frame there. Today that frame
   is released and dropped with a warning. MNN never drops it. (Burn's import
   happens before inference, so a post-import failure is a bug rather than a
   lost binding; a full CPU fallback would need a second pipeline run
   because the display tensor was not packed.)
5. **Decide the CPU-mapping policy once.** Either follow the contract and keep
   closing the mapping for GPU writes (Burn), or document why MNN keeps it for
   fallback/diagnostics and apply the same rule to both.
6. **Input side (separate TODO).** MNN imports the camera AHB on the GPU;
   Burn consumes it through a CPU mapping. Aligning that is the larger win
   (see the input AHB entries in the roadmap) and is independent of output.
7. **Fences (later).** Both paths currently rely on a synchronous wait. If
   latency matters, export a `sync_file` from the GPU work and let the
   presenter wait on the fence instead.

## 5. What is already shared

- One `AhbOutputSlot` per worker, reused for both engines.
- One Path B presenter (`AhbDisplay` + `ASurfaceControl`).
- The BGRA word layout and its constants (`DisplayBlock::PACKED_RGB_*`).
- The zero-copy decision input: `ProcessParams::output_ahb` +
  `output_buffer`.
- Deferred, batched statistics readback (both engines).

## 6. Risks / open questions
- Importing the AHB inside `cam-burn` means the Android-specific import code
  has to move or be exposed from a shared crate (`cam-native-android` is the
  natural home); `cam-burn` must not grow `ndk-sys`/`ash` dependencies.
- The shim's Vulkan wrapper ranks Mesa Turnip first. Turnip exports dma_buf
  but not `VK_ANDROID_external_memory_android_hardware_buffer`, so the AHB
  import is unavailable there and the Burn path correctly falls back to the
  CPU window; the Adreno vendor ICD does export AHB but is ranked below.
  **Measured (2026-12-13)**: importing the AHB through its dma-buf fd on
  Turnip reports `fd types 0x0` from `vkGetMemoryFdPropertiesKHR` (buffer
  needs `0x5`), i.e. Turnip cannot map this gralloc buffer through the fd.
  **But the active driver advertises `fd=true dma_buf=false ahb=true`** -
  `VK_ANDROID_external_memory_android_hardware_buffer` *is* supported; the
  AHB import failed only because the wgpu device was created without that
  extension enabled (stock wgpu-hal does not request it; the vendored
  cubecl-wgpu patch that adds it applies to cubecl's native Vulkan backend,
  i.e. `burn-vulkan`, not `burn-wgpu`). The AHB route is therefore open if
  the wgpu device is created with the extension enabled - either through a
  raw `VkDevice` + `Adapter::create_device_from_hal` (public in wgpu 30), or
  by validating under `burn-vulkan` first. The CPU window + Path B remains
  the working fallback until then.
- The pack pass reads a tensor whose layout is assumed contiguous NCHW. A
  non-contiguous model output would pack wrong pixels; the current graph ends
  in a contiguous tensor, but the assumption should be checked or enforced.
- `device.poll(Wait)` every frame serializes the pack. It is the same cost
  class as the readback it replaces (and far smaller), but it is not free.
- The payoff is bounded: the output readback was ~23.6 ms of an ~800 ms wgpu
  frame; the statistics readback remains the larger host synchronisation.

## 7. On-device test checklist

1. With the shim APK installed, run `./shim-debug.sh deploy` (builds the core,
   pushes it, reloads the app).
2. Watch `/sdcard/download/softisp-app.log`:
   - `Burn output AHB GPU pack on` - the GPU pack is bound.
   - `AHB GPU import unavailable: ...` - CPU window fallback; record the
     reason.
   - `AHB GPU pack failed: ...` - a bug; capture the full warning.
   - `burn phases: stats ...` - compare across frames; the worker should no
     longer stall on it.
3. Visual: preview is not black, colours match the CPU path, no tearing or
   flicker on a fast pan.
4. Kill-switch comparison: create `/sdcard/download/softisp-burn-gpu-ahb-off`
   (or launch with `SOFTISP_BURN_GPU_AHB_OFF=1`), redeploy, and confirm the
   preview is still correct through the CPU window.
5. Cadence: `SOFTISP_BURN_STATS_STRIDE` is read from the app process's
   environment. Until a marker-file equivalent exists, test it by launching
   the activity from a shell that exports it (`shim-debug.sh` does not forward
   it), then wave quickly at the camera: the scene-change signal should force
   measurements and the preview should not lag behind the motion.
