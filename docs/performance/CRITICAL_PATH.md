# ISP critical path on device (2026-12-12)

Source: `/sdcard/download/softisp-app.log` + `softisp-app.log.1` from the shim
build running on the device (SDK 36, Adreno). All runs are 2592x1940 RAW16
input and 970x1296 presented output (rotate mode 3):

| run | backend | LSC | frames | frame p50 | forward | upload | decode (stats + frame) | present | capture |
|---|---|---|---|---|---|---|---|---|---|
| 07:25 | burn_cpu | IDENTITY | 58 | ~1100 ms | 1254 ms* | 62 ms | 68 ms | 12 ms | 10 ms |
| 12:24 | burn_cpu | VignettingBlock (4-plane) | 32 | ~2080 ms | 1823 ms | 93 ms | 61 ms | 12 ms | 10 ms |
| 15:49 | burn_wgpu | VignettingBlock (4-plane) | 112 | 798 ms | 203 ms | 144 ms | 474 ms (287 + 187) | 9 ms | 10 ms |

\* includes one 3332 ms thermal/contention spike; the steady value is ~880–1100 ms.

The 15:49 run is after `burn-wgpu` became the default: the log registers
`burn_wgpu` and selects it over `burn_cpu` (same priority, later registration).

## Critical path

On the **CPU** backend `forward` (the ISP graph) is 75–90% of the frame:

1. **forward** 880–1100 ms (LSC off) / 1660–1920 ms (LSC on)
2. **upload** (host staging of the RAW frame + params) 60–110 ms
3. **decode** (output readback + u8/f32 conversion + stats readback) 60–70 ms
4. **present** (WindowTarget CPU blit) ~12 ms
5. **capture** (AImageReader acquire + pixel copy) ~10 ms
6. **predict** (features + rectifier + guard) ~19 ms

On the **wgpu** backend the order flips:

1. **decode / readback** 474 ms (stats 287 ms + frame 187 ms)
2. **forward** 203 ms
3. **upload** 144 ms
4. **predict** 26 ms
5. **capture/present** ~10 ms each

These numbers predate `9a633233` (`perf(burn): defer stats readback until
after the frame is presented`). The batched stats tensor is now kept pending
and resolved at the start of the next frame, so the 287 ms stats sync is no
longer on the display critical path (the controller still sees every frame,
one frame late). The frame readback (~187 ms) remains, because the output is
still presented through a CPU blit.

Frame time p50 dropped from ~2080 ms to ~798 ms (2.6x) and throughput is
~2.5 fps with two workers. `forward` fell 9x, but the GPU→CPU readback of the
frame still costs more than the graph itself: the wgpu `forward` timer only
covers command submission, so the GPU execution wait shows up in `decode`
(the first `.into_data()` blocks until the graph finishes).

## Why it is not fast yet

- **The frame readback is still on the path.** The five statistics tensors
  (calibration, zone, channel, tone, histogram) are already batched into one
  transfer, and `9a633233` moved that transfer off the display path. What
  remains is the display tensor readback (~187 ms): the presenter needs host
  pixels because the device has no `ASurfaceControl_*`. Zero-copy output (or a
  GPU-side quantize that writes the display buffer directly) removes it.
- **Upload is still host staging.** Both workers log
  `input_ahb=false dma_buf=false direct=false mnn=false`, so every RAW frame is
  copied to host and uploaded (~144 ms on wgpu). The AHB import path is blocked
  on wgpu-core.
- **Presentation falls back to a CPU blit.** `ASurfaceControl_*` is missing from
  this device's `libnativewindow.so`, so AHB output is disabled and the frame is
  presented through `WindowTarget` (~9 ms), which also forces the output
  readback above.
- **LSC is no longer the bottleneck** on GPU: it runs in the same 203 ms
  forward that would otherwise be ~150 ms. Keep it in the Bayer domain (it
  replaces tail vignetting, never both).
- **The camera dies with the window and the workers keep spinning.** When the
  window is lost (`window=false`) the HAL reports
  `ACameraDevice: error 4 (ERROR_CAMERA_DEVICE)` and stops delivering frames.
  Both workers then poll `next_frame()` every 2 ms forever instead of backing
  off, reopening the camera when the window returns, or exiting. This is not a
  throughput problem but it burns battery and hides the real failure in the log.

## Recommended order of work

1. Zero-copy input: AHB import for the Burn/wgpu path (needs a wgpu-core
   import path) to remove the 144 ms host upload.
2. Zero-copy output when the device exports `ASurfaceControl_*`; otherwise
   keep the GPU-side u8 quantize before the display readback.
3. Fix the no-window lifecycle: stop the workers (or back off to an event wait)
   on `ERROR_CAMERA_DEVICE`, and reopen the camera on window regain instead of
   polling forever.
4. Only then tune graph-level work (one worker vs two, histogram bin count,
   stats downscale factor).
