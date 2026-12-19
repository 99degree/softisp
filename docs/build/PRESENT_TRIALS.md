# Present-path trials: what is kept and how to test each

All presentation experiments are kept in the tree as additive, opt-in paths.
The CPU blit path is always the fallback, so every trial can be enabled and
disabled with marker files without breaking the preview.

Deploy once (fast shim APK + core libs):

```
./build-test-apk.sh                 # -> target/debug/apk/softisp-test.apk
./install-apk.sh target/debug/apk/softisp-test.apk   # user action
CARGO_BUILD_JOBS=3 ./shim-debug.sh core              # builds + pushes libs
./shim-debug.sh reload
```

Markers live in `/sdcard/download` and are read at startup (a few per frame).
The diagnostic log is `/sdcard/download/softisp-app.log`.

## Trials

| # | Trial | Enable | Disable | Notes |
|---|-------|--------|---------|-------|
| 1 | CPU blit present (`present_frame`) | always the fallback | - | The working baseline. |
| 2 | AHB output present (`ahb_display`) | default when the output AHB is on | `touch /sdcard/download/softisp-output-ahb-off` | Compositor may latch only the first buffer (frozen preview). |
| 3 | wgpu surface path | default (flag `burn_surface`) | `touch /sdcard/download/softisp-burn-surface-off` | Also `SOFTISP_BURN_SURFACE` env / `debug.softisp.burn_surface` property / marker `softisp-burn-surface` to force on. |
| 4 | Presenter thread + `IN_FLIGHT` retirement | part of trial 3 | - | A wedged present retires the surface path; capture keeps flowing. |
| 5 | Surface prewarm while idle | part of trial 3 | - | Logs `surface prewarmed in N ms`. |
| 6 | Presenter device isolation (own Vulkan instance/device, AHB import) | part of trial 3 | - | Logs `presenter Vulkan device created with VK_ANDROID_external_memory_android_hardware_buffer`. Data path is being reworked through the engine AHB (cross-`.so` import is impossible). |
| 7 | Swapchain stage trace | `touch /sdcard/download/softisp-surface-trace` | `rm` | One-shot `surface trace:` lines name the last reached stage. |
| 8 | Coordinate proof pattern | `touch /sdcard/download/softisp-burn-surface-test` | `rm` | Draws a known pattern for layout checks. |
| 9 | Display tensor dump | `touch /sdcard/download/softisp-burn-surface-dump` | `rm` | One-shot dump to `/sdcard/download/burn_display_tensor.bin`. |
| 10 | Intent capture (display + surface) | `./shim-debug.sh capture` | one-shot | Dumps `/sdcard/download/capture_display.bin` + `capture_surface.bin` (`scripts/screen_vs_dump.py`). |
| 11 | Input AHB on/off | marker `softisp-input-ahb-on` / `softisp-input-ahb-off` | `rm` | `INPUT_AHB` flag pair. |
| 12 | RAW AHB skip CPU | `touch /sdcard/download/softisp-raw-ahb-skip-cpu` | `rm` | Skip the host copy of RAW frames. |
| 13 | Burn GPU input off | `touch /sdcard/download/softisp-burn-gpu-input-off` | `rm` | Forces the CPU input window. |
| 14 | Burn GPU AHB off | `touch /sdcard/download/softisp-burn-gpu-ahb-off` | `rm` | Forces the CPU output window. |
| 15 | AHB CPU heap | `touch /sdcard/download/softisp-ahb-cpu-heap` | `rm` | Allocate AHBs from the CPU heap. |
| 16 | Burn warm-up | `touch /sdcard/download/softisp-burn-warm-up` | `rm` | Warm-up kernels before the first frame. |
| 17 | Verbose logging | `touch /sdcard/download/softisp-verbose` | `rm` | Verbose flags in the log. |

Every flag also has an environment variable (`SOFTISP_*`) and an Android
property (`debug.softisp.*`), see `anw/src/runtime_config.rs`.

## Offline trial code kept for another machine

- `cam-rust/cam-isp/tests/probe_ahb_input_ds.rs` - offscreen Vulkan AHB-input
  probe (MNN path, `--ignored`, needs the MNN libs; no window/camera/shim).
  Run instructions are in the file header.

## What the device showed so far

- Surface path (trials 3-6): with the isolated presenter device the swapchain
  present completes (4-7 ms) and the preview runs at ~4.9 fps. On the shared
  device the present could block forever; containment keeps capture and
  preview alive (CPU fallback), see
  `docs/isp/20261219-postprocess-stall-diagnosis.md`.
- CPU blit (trial 1) runs the full pipeline at ~4-5 fps at 1600x1200.
- AHB present (trial 2) ANRs and gets the activity killed: the staging AHB is
  a BLOB (`width = capacity, height = 1`), so SurfaceFlinger builds an
  ExternalTexture of (capacity*4, 1) = (122880000, 1), over the 16384 limit
  (`ANR in com.softisp.camera: Reason: App requested: Attempted to create an
  ExternalTexture with size (122880000, 1) ... exceeds render target size
  limit`). A BLOB AHB is not displayable; the fix in progress allocates the
  display AHB as an RGBA image (VkImage) instead.
