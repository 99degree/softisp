# Burn input AHB on the GPU

Status: analysis + implementation, 2026-12-13. Companion to
[`../performance/CRITICAL_PATH.md`](../performance/CRITICAL_PATH.md) and
[`20261213-burn-mnn-ahb-alignment.md`](20261213-burn-mnn-ahb-alignment.md)
(branch `feat/burn-ahb-alignment`).

## Symptom

On the wgpu backend the per-frame upload phase is ~144 ms of an ~800 ms
frame. Burn is the primary engine and the camera frame is already an
`AHardwareBuffer`, yet the input is still assembled on the CPU.

## What the code does today

1. `anw/src/pipeline_runner.rs` locks the camera AHB for Burn
   (`CameraAhbLock::acquire`) and passes the CPU mapping as
   `ProcessParams::input_buffer` + `input_row_stride`.
2. `cam-rust/cam-burn/src/pipeline.rs::frame_tensor` walks every pixel on the
   CPU: it de-interleaves the RAW16 Bayer row into even/odd columns and
   builds a `[1, 2, H, W/2]` i32 tensor with `Tensor::from_data`, which uploads
   ~20 MB to the GPU every frame.
3. The graph then consumes that tensor as its input.

So the AHB is only "zero-copy" up to the CPU mapping: the GPU never sees the
camera buffer, and the CPU does both the de-interleave and the upload.

## Options

| Option | Mechanism | Result |
|---|---|---|
| CPU mapping (today) | `AHardwareBuffer_lock` + host de-interleave + upload | works, CPU-bound |
| AHB import into wgpu | `create_buffer_from_hal` over `VkImportAndroidHardwareBufferInfoANDROID` (already used for the output AHB in `anw/src/wgpu_ahb.rs`) | GPU reads the camera AHB directly |
| MNN input AHB | `setDevicePtr(ahb, MNN_MEMORY_AHARDWAREBUFFER)` | MNN-only |

The import primitive is already proven in this tree on the output side, so
the input can use the same route instead of waiting for a wgpu-core API.

## Driver support (Adreno 618, 2026-12-14)

`SOFTISP_VULKAN_PROBE=1` reports:

```
[softisp-vulkan] built-in Adreno (app-private) device 0: Adreno (TM) 618
  api=1.1.128 vendor=0x5143 device=0x6010800 driver=2149539840
  bda=yes ahb=yes dma_buf=no external_fd=yes
```

`ahb=yes` means `VK_ANDROID_external_memory_android_hardware_buffer` is
advertised, so the import route above is the right one for this device.
`dma_buf=no` rules out the `VK_EXT_external_memory_dma_buf` alternative.

## Plan

The app owns the Android import (it has `ndk-sys`/`ash`); `cam-burn` owns the
input tensor.

1. `anw/src/wgpu_ahb.rs`: reuse `import_ahb_buffer` for the camera AHB, with
   the plane size (`row_stride * height`) from `AHardwareBuffer_describe`.
2. `cam-burn`: keep one `[1, 2, H, W/2]` i32 input tensor per geometry
   (`GpuInput`) and expose its wgpu buffer (the same boxed-handle contract as
   `GpuDisplay`). `frame_tensor` returns that tensor when the app staged it.
3. `anw/src/wgpu_input.rs`: one compute pass that reads the imported AHB as
   `array<u32>` (two RAW16 pixels per word: low half = even column, high half
   = odd column) and writes the even plane then the odd plane. The row stride
   is honoured, so the pass matches `frame_tensor`'s layout exactly.
4. Fallback: any import/pass failure cancels the staged input and takes the
   existing `CameraAhbLock` path for that frame. A `SOFTISP_BURN_GPU_INPUT_OFF`
   switch keeps the CPU path available for field debugging.

The pass is submitted and waited on before the `AImage` is released, so the
AHB stays valid for the whole GPU read. The Burn graph is ordered after it on
the same queue, so it sees the written tensor without an extra sync.

## Limits

- The camera reader AHB is requested with `CPU_READ_OFTEN | GPU_SAMPLED_IMAGE`
  (`camera.rs`, `DIRECT_INPUT_USAGE`). A Vulkan *buffer* import may also want
  `GPU_DATA_BUFFER` in the AHB usage mask; if the import fails at runtime with
  a usage/memory-type error, the next step is to add that flag to the reader
  request and retest. The CPU mapping fallback keeps the app correct either
  way.
- The acquire fence of the camera AHB is still not waited (same contract as
  the MNN input AHB path, P2b pending).
- The tensor is i32 because that is the graph's input type; the pass writes
  4 bytes per pixel while the AHB holds 2, a 20 MB write per frame on the GPU.
- This removes the CPU de-interleave and the input upload; the AHB import
  itself is per frame for now (no cached import until a device measurement
  says it is worth the AHB lifetime bookkeeping).

## Verification

- `cargo test -p cam-burn --features wgpu --lib` (host-side layout tests).
- `cargo test -p softisp-anw --features burn-wgpu` (pack bounds tests).
- On device: `burn phases: stats ... | run upload X + forward Y` should show
  the upload drop; preview must match the CPU path.
