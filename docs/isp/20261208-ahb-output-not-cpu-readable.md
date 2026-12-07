# Output AHB is not readable after the GPU run

## Symptom

On device (Redmi joyeuse, Adreno 618, LineageOS 22.2) the preview is black
even though the pipeline runs:

- `Path B AHB display unavailable, falling back to CPU blit: missing symbol
  ASurfaceControl_createFromWindow` (libnativewindow has no Path B symbols).
- `[stats] ... rgb mean [0.0,0.0,0.0], max 0, non-black 0.0%` every 5 frames.
- `infer_done path=raw_zero_copy (1600x1200 -> 480000 elts)` and no
  `AHB output binding lost` warnings — the run reports success.

Both the stats scan and the presenter read the output AHB's CPU mapping, so a
black preview here means the CPU mapping is all zeros, not that inference
failed.

## Evidence (host harness, real FUSED graph)

`fused_app.mnn` built from `dump_fused_app_onnx`, run through
`libMNN_Vulkan.so` with the Adreno 618:

| scenario | `DisplayBlock/frame` (device readback) | output AHB CPU mapping |
|---|---|---|
| no AHB, host upload | `0xffffffff` (480000/480000 nonzero) | — |
| AHB imported before resize | (readback crashes: AHB-backed tensor has no `VulkanBuffer*` deviceId) | all zero |
| AHB `setDevicePtr` after resize | same | all zero |
| AHB rebound (release + acquire) after resize | same | all zero |
| AHB filled with sentinel, then run | same | sentinel unchanged |

`setDevicePtr` alone leaves `TensorUtils::getSharedMem()` null, so
`VulkanBackend::getBuffer()` never returns the imported AHB. Even after a
release/acquire rebound (sharedMem set, `flags=14`, `device` = AHB), the AHB
mapping still holds the sentinel written before the run. Whatever the display
op writes, it is not observable through the AHB's CPU mapping.

The same graph with a plain host upload produces a fully nonzero display
output, so the graph and the Vulkan backend are healthy.

## Root cause

A CPU read of the AHB mapping does not observe the GPU's writes. The AHB
output path was designed for Path B, where SurfaceFlinger consumes the
`AHardwareBuffer` on the GPU and never needs the pixels on the CPU. When the
presenter falls back to a CPU blit, it reads exactly that mapping, so it can
only ever present black (and the stats scan reports zero).

## Fix

The AHB output is now gated on the presenter actually being able to consume
it. `PipelineRunner` shares an `AtomicBool` with `Preview`; it stays false by
default and is set only when `AhbDisplay` opens successfully. While it is
false, the MNN workers skip the output AHB slot and take the existing
host-copy path (`mnn_run_with_output` → `Done::data`), which the CPU blit and
the stats scan can read. Changing the flag drops the AHB slot and invalidates
the prepared frame, because a prepared AHB binding must not be paired with a
host-bound run.

Direct Vulkan keeps its own AHB output: it writes the AHB itself and is
unaffected by the MNN session tensor binding.

## Related observation

The camera AHB still fails to import (`input AHB rebind failed: rc=-6;
rebind: AHB import failed for 'raw_frame'; restored backend memory; using host
upload`) on every frame. Capacity is not the problem (32 MB AHB for a 3.84 MB
tensor); the Vulkan import itself is rejected for that buffer. The host upload
fallback is correct and is what this fix relies on.
