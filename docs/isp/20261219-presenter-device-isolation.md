# 2026-12-19 — Isolate surface presentation on its own wgpu device

> **Superseded in part (2026-12-20):** the presenter no longer imports the AHB
> as a wgpu *buffer* — the display AHB is allocated as an `R8G8B8A8` *image*
> and imported as a `VkImage` texture (`import_ahb_texture`). The device
> isolation, synchronization, containment and `.so`-boundary findings below are
> unchanged; see
> [`20261220-ahb-display-image.md`](20261220-ahb-display-image.md).

## Symptom and evidence

With the presenter thread sharing the inference wgpu device, a blocked
`vkQueuePresentKHR` holds wgpu's device-wide `command_indices` write lock, so
the workers' next submits block behind it. On device the preview froze at
`frames=1` and the camera session errored about 20 s later
([`20261219-postprocess-stall-diagnosis.md`](20261219-postprocess-stall-diagnosis.md),
"Option 1" section). Prewarming the swapchain fixed configure/acquire, but not
the present itself.

## Design

The presenter thread owns a completely separate wgpu runtime. The AHB is the
only data crossing the boundary:

```
inference device (cubecl/Burn, inside libcam_burn.so)
┌───────────────────────────────────────────────┐
│ worker: Burn inference                        │
│   → display RGB tensor [1,3,H,W]               │
│   → cam-burn decode: pack BGRA words on GPU,   │
│     read back, rotate, write into the AHB      │  AHB (shared memory)
│     CPU window (`output_buffer` mapping)       │ ───────────────────┐
│   → AHardwareBuffer_unlock (flush)             │                    │
│   → hand AhbView to the presenter              │                    │
└───────────────────────────────────────────────┘                    │
                                                                     ▼
presenter device (libsoftisp.so, own Instance/Device/Queue)
┌───────────────────────────────────────────────┐
│ isp-present thread                           │
│   → import the AHB as a wgpu Buffer           │
│   → render/copy into the swapchain image      │
│     (letterbox, bilinear; rotate = 0)         │
│   → bounded poll (copy) → release the slot    │
│   → vkQueuePresentKHR (may block forever)     │
└───────────────────────────────────────────────┘
```

- `SurfacePresenter::new` creates its own `wgpu::Instance` (Vulkan), its own
  surface for the `ANativeWindow`, requests an adapter compatible with that
  surface (`block_on`, the one future the thread runs), and creates its own
  `Device`/`Queue`.
- Because wgpu-hal never requests
  `VK_ANDROID_external_memory_android_hardware_buffer`, the presenter device is
  created the same way `vendor/cubecl-wgpu` creates the inference device:
  `wgpu_ahb::create_device_with_ahb` builds the `VkDevice` from wgpu-hal's
  required extensions plus the AHB one and wraps it with `device_from_raw` +
  `create_device_from_hal`.

### Why the AHB is not imported on the inference device (`.so` boundary)

`import_ahb_buffer` needs `device.as_hal::<Vulkan>()` for the raw `VkDevice`.
The inference device comes from `libcam_burn.so`, which statically links its
own copy of wgpu/wgpu-hal; `as_hal` compares `TypeId`s, and two statically
linked copies of a crate never share a `TypeId`. On device it logged:

```
AHB GPU import unavailable: AHB import needs a Vulkan device; using the CPU output window
```

so the cross-`.so` import can never work (the same reason downcasts do not
cross the boundary - see `worker.rs`). It is not retried for the surface path.

### What the engine can actually fill

The Burn engine does **not** write into `output_ahb` by itself: cam-burn only
*stages* the display tensor when `output_ahb` is set and `output_buffer` is
none (`cam-burn/src/pipeline/exec.rs`, `decode`). Its only AHB-writing path is
the CPU window: `decode_rgb` packs the BGRA words, reads them back, applies the
rotation, and copies them into `output_buffer` (the locked AHB mapping). The
surface path therefore uses the real AHB binding *with* the CPU window, and the
presenter's own device imports the AHB afterwards. A true GPU-only pack would
have to move into `libcam_burn` (where its wgpu copy is self-consistent); that
is the future zero-copy step, not this POC.

## Synchronization

A cross-device GPU fence is out of scope. Instead:

1. The engine writes into the AHB CPU window, and the worker closes it with
   `AHardwareBuffer_unlock` before the handoff, so the writes are flushed.
2. Only then is the `AhbView` handed to the presenter; the slot stays **busy**
   until the presenter releases it.
3. The presenter copies the AHB into the swapchain image, bounded-polls its own
   device, and releases the AHB slot back to the worker.
4. `vkQueuePresentKHR` runs after the release and may block forever; that is
   contained to the presenter thread and its own device.

Residual risks, all logged:

- There is no Vulkan semaphore between the two devices: correctness rests on
  the AHB memory being coherent after the CPU unlock and on the external
  synchronization above (Vulkan requires the app to synchronize external-memory
  access itself).
- A presenter copy timeout releases the AHB anyway (one warning) and retires the
  surface path (`FAILED`), trading a possibly torn frame for a live pipeline.
- The presenter's AHB import cache is keyed by (address, size); a recreated slot
  at the same address/size would keep the old import.

## Failure containment

- A wedged present leaves `IN_FLIGHT` set, so `ready()` stays false and the
  surface path retires; the AHB present/CPU blit path keeps the preview alive.
- A failed import/validation/device loss sets `FAILED`, retiring the path
  permanently.
- The worker never blocks on the presenter: it takes the staging AHB with a
  zero-timeout `wait_free_timeout` and falls through to the CPU present path
  when the presenter still owns it.
- `/sdcard/download/softisp-burn-surface-off` still disables the surface path,
  and the `softisp-surface-trace` stages are kept (23-26 for adapter/device
  creation, 27-28 for the copy wait, 29-30 for the AHB import).

## Assumptions

- **Verified on device (previous POC run):** a second `wgpu::Instance` and
  device on the same GPU can be created next to the inference one; the surface
  configures and prewarms in ~290 ms; frames keep flowing.
- The same `AHardwareBuffer` can be imported as a `VkBuffer` on the presenter
  device (the inference-device import is the one that cannot work). Unverified
  until the surface presenter receives a job.
- The engine's CPU window covers the full packed frame (capacity is
  `H*W*16`), and the AHB mapping is large enough for the rotated frame.
- The engine's CPU decode already applies the rotation, so the presenter is
  given the final geometry with `rotate = 0`.
- The first queue family with `GRAPHICS` supports presenting to the window
  surface (single-family Adreno on the test device).
- The AHB is unlocked (CPU window closed) while the presenter reads it.

## Files

- `anw/src/pipeline_runner/worker.rs` — surface frames skip the inference-device
  AHB import; the engine fills the AHB through its CPU window; after
  `end_cpu_write` the AHB is handed to the presenter. `Done.ahb` is only set
  when the presenter did not take it.
- `anw/src/wgpu_present.rs` — presenter owns instance/adapter/device/queue;
  shader reads packed BGRA; AHB import cache; `SlotLease` releases the slot
  before present; `FAILED` retirement; `block_on`.
- `anw/src/wgpu_ahb.rs` — `create_device_with_ahb` (raw Vulkan device with the
  AHB device extension, mirroring the cubecl patch).
- `anw/src/wgpu_pack.rs` — `pack_bounded`/`PACK_WAIT` removed; `pack` unchanged
  for the non-surface AHB path.
- `anw/src/ahb_output.rs` — `AhbView::capacity`, `wait_free_timeout`.
- `anw/src/app/preview.rs` — `prewarm()` needs no inference handles.
- `anw/src/debug_capture.rs`, `docs/build/SHIM_DEBUG_WORKFLOW.md`,
  `scripts/screen_vs_dump.py` — the capture dump is the packed BGRA AHB; the
  comparison script decodes it (it still accepts the legacy f32 tensor dump).

## Verification

The central agent owns the shared target directory; this branch was verified
with `cargo fmt --all -- --check` only. The commands that settle it:

```
cargo clippy -p softisp-anw --all-features --no-deps -- -D warnings
cargo test -p softisp-anw --lib --no-fail-fast
```

On the device, with `/sdcard/download/softisp-surface-trace` armed, look for
`surface pack: swapchain image acquired`, `AHB import begin/end`, `copy wait
begin/end`, `present begin`. A wedge after `present begin` with the workers
still handing off frames is the containment this POC targets.

## SwappyVk present-path comparison (subagent study, 2026-12-19)

Deep dive over `.tmp/gamesdk/games-frame-pacing` against this implementation.
Verdict per mechanism for wedge containment:

- **Better in ours:** present isolation (Swappy presents on the caller's
  thread, `SwappyVkGoogleDisplayTiming.cpp:126`; only its fence wait is
  off-thread, `SwappyVkBase.cpp:363-409`), timeout reaction (Swappy degrades and
  keeps presenting on an unsignaled semaphore, `:316-321`, `:399-406`; we
  retire the path), pending-frame cap (Swappy keeps 2, `SwappyVkBase.h:205`;
  we keep 1 in flight with a capacity-1 channel), backpressure (Swappy blocks
  in the driver; our `try_send` failure frees the slot and uses the AHB path,
  `wgpu_present.rs:1011-1021`), swapchain recovery (Swappy assumes one
  never-recreated swapchain, `SwappyVkGoogleDisplayTiming.h:32-39`; we
  configure/retry on Outdated/Lost), and teardown (Swappy joins its fence
  thread after `UINT64_MAX` waits, `SwappyVkBase.cpp:247-257`; we never join a
  wedged presenter).
- **Equivalent:** GPU-completion acknowledgement (both bound the GPU wait,
  neither bounds present) and fence-reuse validation (wgpu owns the swapchain
  semaphores).
- **Worse in ours (diagnostics only):** Swappy tracks past-present timing and
  an EWMA of swap duration (`SwappyVkGoogleDisplayTiming.cpp:167-206`,
  `SwappyCommon.cpp:485-499`); we only have trace stages. A wedge-age
  timestamp recorded when `IN_FLIGHT` is set would improve attribution
  without changing behavior - optional, not required.

No change adopted: none of Swappy's mechanisms improves containment over the
current design.
