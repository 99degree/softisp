# 2026-12-19 — Isolate surface presentation on its own wgpu device

## Symptom and evidence

With the presenter thread sharing the inference wgpu device, a blocked
`vkQueuePresentKHR` holds wgpu's device-wide `command_indices` write lock, so
the workers' next submits block behind it. On device the preview froze at
`frames=1` and the camera session errored about 20 s later
([`20261219-postprocess-stall-diagnosis.md`](20261219-postprocess-stall-diagnosis.md),
"Option 1" section). Prewarming the swapchain fixed configure/acquire, but not
the present itself.

## Design

The presenter thread now owns a completely separate wgpu runtime:

```
inference device (cubecl/Burn)                  presenter device (this commit)
┌──────────────────────────────┐               ┌──────────────────────────────┐
│ worker: Burn inference       │               │ isp-present thread          │
│   → display tensor [1,3,H,W]  │               │   import AHB as wgpu Buffer │
│   → wgpu_pack compute pass    │  AHB (shared  │   → render into swapchain   │
│   → write BGRA words into AHB │  memory) ────▶│     image (rotate/letterbox)│
│   → bounded poll (pack)      │               │   → bounded poll (copy)     │
│   → hand AHB to presenter    │               │   → release AHB slot        │
└──────────────────────────────┘               │   → vkQueuePresentKHR       │
                                               └──────────────────────────────┘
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
- The display tensor is packed on the inference device into the worker's output
  AHB with the existing `wgpu_pack` pass. The presenter imports the *same* AHB
  on its own device (`wgpu_ahb::import_ahb_buffer`, cached per (address, size))
  and its shader copies the u32 BGRA words into the swapchain image (the
  rotation/letterbox/bilinear mapping is unchanged).

## Synchronization

A cross-device GPU fence is out of scope. Instead:

1. The worker submits the pack and waits with a **bounded** poll
   (`wgpu_pack::pack_bounded`, 500 ms, `submission_index` limited to the pack's
   own submission so the other worker's inference cannot extend it).
2. Only on success is the AHB handed to the presenter. On timeout the frame is
   **dropped** (never presented) and the slot is released.
3. The presenter copies the AHB into the swapchain image, bounded-polls its own
   device, and only then releases the AHB slot back to the worker.
4. `vkQueuePresentKHR` runs after the release and may block forever; that is
   contained to the presenter thread and its own device.

Residual risks, all logged:

- A pack timeout means the AHB may still be written. The frame is dropped, the
  slot is freed, and the next pack submission is ordered after the stale one on
  the same queue, so reuse cannot tear a *presented* frame.
- A presenter copy timeout releases the AHB anyway (one warning) and retires the
  surface path (`FAILED`), trading a possibly torn frame for a live pipeline.
- The AHB is written on device A and read on device B after a completed
  submission, with no Vulkan semaphore: correctness rests on the AHB memory
  being coherent and on the external synchronization above (Vulkan requires the
  app to synchronize external-memory access itself).

## Failure containment

- A wedged present leaves `IN_FLIGHT` set, so `ready()` stays false and the
  surface path retires; the AHB present/CPU blit path keeps the preview alive.
- A failed import/validation/device loss sets `FAILED`, retiring the path
  permanently.
- The worker never blocks on the presenter: it acquires the staging AHB with a
  zero-timeout `wait_free_timeout` and falls through to the CPU present path
  when the presenter still owns it.
- `/sdcard/download/softisp-burn-surface-off` still disables the surface path,
  and the `softisp-surface-trace` stages are kept (new stages 23-26 for
  adapter/device creation, 27-28 for the copy wait).

## Assumptions (unverified on device)

- The same `AHardwareBuffer` can be imported as a `VkBuffer` on two different
  `VkDevice`s from the same physical device, with the same byte size
  (`AhbView::capacity`) so both imports have identical memory requirements.
  The driver accepts the first import today; a second import is the new part.
- A second `wgpu::Instance` (second Vulkan instance) can coexist with the
  inference one in-process. It is created once and kept alive; it is never
  created/destroyed concurrently with the other instance.
- The first queue family with `GRAPHICS` supports presenting to the window
  surface (single-family Adreno on the test device).
- `compatible_surface` selects the same physical GPU that imported the AHB.
- The AHB is unlocked (CPU window closed) while the presenter reads it; the
  worker's GPU window does that before the pack.

## Files

- `anw/src/wgpu_present.rs` — presenter owns instance/adapter/device/queue;
  shader reads packed BGRA; AHB import cache; `SlotLease` releases the slot
  before present; `FAILED` retirement; `block_on` for the adapter request.
- `anw/src/wgpu_ahb.rs` — `create_device_with_ahb` (raw Vulkan device with the
  AHB device extension, mirroring the cubecl patch).
- `anw/src/wgpu_pack.rs` — `pack_bounded` (500 ms, own submission index);
  `pack` unchanged for the AHB path.
- `anw/src/ahb_output.rs` — `AhbView::capacity`, `wait_free_timeout` (the
  surface path's non-blocking slot acquisition).
- `anw/src/pipeline_runner/worker.rs` — the output AHB stays allocated for the
  surface path, the pack runs on the inference device, then the AHB is handed
  to the presenter; the slot is only released when the presenter did not take
  it.
- `anw/src/app/preview.rs` — `prewarm()` no longer needs inference handles.
- `anw/src/debug_capture.rs`, `docs/build/SHIM_DEBUG_WORKFLOW.md`,
  `scripts/screen_vs_dump.py` — the capture dump is the packed BGRA AHB; the
  comparison script decodes it (it still accepts the legacy f32 tensor dump).

## Verification

The central agent owns the shared target directory; this branch was verified
with `cargo fmt --all -- --check` only. The on-device checks that settle the
assumptions above:

```
cargo clippy -p softisp-anw --all-features --no-deps -- -D warnings
cargo test -p softisp-anw --lib --no-fail-fast
```

and on the device, with `/sdcard/download/softisp-surface-trace` armed, look
for `request_adapter`/`request_device`, `presenter Vulkan device created with
VK_ANDROID_external_memory_android_hardware_buffer`, `surface pack: swapchain
image acquired`, `copy wait begin/end`, `present begin`. A wedge after
`present begin` with the workers still handing off frames is the containment
this POC targets; the first import error (if the second-device import is
refused) is the recorded blocker.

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
