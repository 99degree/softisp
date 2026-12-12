# ISP critical path on device (2026-12-12)

Source: `/sdcard/download/softisp-app.log` + `softisp-app.log.1` from the shim
build running on the device (SDK 36, Adreno). Two runs were captured, both at
2592x1940 RAW16 input and 970x1296 presented output (rotate mode 3):

| run | backend | LSC | frames | avg frame | forward | upload | decode | present | capture |
|---|---|---|---|---|---|---|---|---|---|
| 07:25 | burn_cpu | IDENTITY | 58 | 1155 ms | 1254 ms* | 62 ms | 68 ms | 12 ms | 10 ms |
| 12:24 | burn_cpu | VignettingBlock (4-plane) | 32 | 2079 ms | 1823 ms | 93 ms | 61 ms | 12 ms | 10 ms |

\* includes one 3332 ms thermal/contention spike; the steady value is ~880–1100 ms.

## Critical path

`forward` (the ISP graph) is 75–90% of the frame. Everything else is small:

1. **forward** 880–1100 ms (LSC off) / 1660–1920 ms (LSC on)
2. **upload** (host staging of the RAW frame + params) 60–110 ms
3. **decode** (output readback + u8/f32 conversion + stats readback) 60–70 ms
4. **present** (WindowTarget CPU blit) ~12 ms
5. **capture** (AImageReader acquire + pixel copy) ~10 ms
6. **predict** (features + rectifier + guard) ~19 ms

Two workers run the same pipeline in parallel, so the wall-clock throughput is
about one frame per forward time (~0.5–0.9 fps here), not two.

## Why it is not fast yet

- **It is the CPU backend.** The log registers only `CPU`, `mnn_vulkan_a`,
  `mnn_vulkan_b` and `burn_cpu`; `burn_vulkan`/`burn_wgpu` is not registered at
  all, so auto-selection picks `burn_cpu` (priority 100). `anw/Cargo.toml`
  defaults to `burn` only; the GPU backend needs `burn-wgpu` (or `burn-vulkan`).
  `BURN_WGPU=1 ./shim-debug.sh core` builds it. On this Adreno the wgpu backend
  is the one that works without the native Vulkan storage-buffer extensions.
- **Full-resolution LSC is expensive on CPU.** The only graph difference between
  the two runs is `lsc: IDENTITY` vs `lsc: VignettingBlock (4-plane, post-CFA)`,
  and forward nearly doubles (≈1.0 s → ≈1.8 s). On a GPU this is a bandwidth-cheap
  elementwise pass; on CPU Burn it is the dominant block.
- **No zero-copy input for Burn.** Both workers log
  `input_ahb=false dma_buf=false direct=false mnn=false`, so every frame is
  copied to host and uploaded (60–110 ms), and the output is read back and
  converted (60–70 ms). The AHB import path is blocked on wgpu-core.
- **Presentation falls back to a CPU blit.** `ASurfaceControl_*` is missing from
  this device's `libnativewindow.so`, so AHB output is disabled and the frame is
  presented through `WindowTarget` (~12 ms). Minor, but it also forces the
  readback above.
- **The camera dies with the window and the workers keep spinning.** When the
  window is lost (`window=false`) the HAL reports
  `ACameraDevice: error 4 (ERROR_CAMERA_DEVICE)` and stops delivering frames.
  Both workers then poll `next_frame()` every 2 ms forever (hundreds of
  thousands of polls in the log) instead of backing off, reopening the camera
  when the window returns, or exiting. This is not a throughput problem but it
  burns battery and hides the real failure in the log.

## Recommended order of work

1. Build the shim with `BURN_WGPU=1` and re-measure; confirm the engine registers
   as `burn_wgpu` and compare `forward` against the CPU numbers above.
2. With the GPU path active, re-check LSC: it should stop dominating. Keep LSC
   in the Bayer domain (it replaces tail vignetting, never both).
3. Attack the upload/readback path: zero-copy AHB input for Burn (needs a
   wgpu-core import path) and, if the AHB presenter is enabled on a device that
   exports `ASurfaceControl_*`, zero-copy output.
4. Fix the no-window lifecycle: stop the workers (or back off to an event wait)
   on `ERROR_CAMERA_DEVICE`, and reopen the camera on window regain instead of
   polling forever.
5. Only then tune graph-level work (e.g. one worker vs two on CPU, histogram bin
   count, stats downscale factor).
