# 2026-12-19 — Camera pipeline stalls after first inference (post-process handoff)

## Symptom

Every device run of the shim APK shows the same signature:

1. Both ISP workers log `captured frame 1 (1600x1200)`.
2. Both burn engines finish (`burn: frame 0 done in 565..1803 ms`).
3. `render_once #N pending=0 frames=0` for the rest of the run; no `Done` is
   ever delivered, `frames` never increments, `mark_frame_presented()` is never
   called, and the capture session eventually ends with `ERROR_CAMERA_DEVICE`.
4. No `process failed`, no `next_frame error`, no `polls with no frame`, and no
   `no camera frame for Ns` — the workers are not looping and are not in the
   acquire path.

Observed in three separate sessions (04:13, 05:21, 07:05 on 2026-12-19).

## Root-cause analysis

`ReorderQueue::pop()` needs sequence 0; `seq` starts at 0 and both frames are
assigned 0/1. `pending=0` proves neither `Done` reached the receiver, so the
workers block **between `engine.process()` returning and `tx.send(done)`**.

That window contains only:

- `gpu.take_gpu_display()` (short mutex),
- `crate::wgpu_present::present(...)`,
- `drop(input_lock)` (a no-op here: `input_ahb=false`),
- a no-op AHB unlock (`output_ahb_off=1`),
- `Done` construction, then `tx.send` on an unbounded channel.

Runtime config is `burn_surface=1`, `output_ahb_off=1`, and the surface-off
marker file is absent, so `gpu_ahb_used` is true and the worker takes the wgpu
surface path. `wgpu_present::present()` logs `surface pack: format ...` on its
first call to `presenter.present()`, and `presenter.present()` logs
`surface pack: submitted, waiting for the GPU` immediately before
`device.poll(wait_indefinitely())`. **Neither line ever appears.** Therefore the
worker blocks before `presenter.present()`, i.e. inside
`SurfacePresenter::new()` / `presenter.resize()` → `configure_surface()`.

`configure_surface()` (anw/src/wgpu_present.rs) calls
`device.poll(wgpu::PollType::wait_indefinitely())` before every
`surface.configure()`. With cubecl's worker and rectifier threads submitting
work concurrently to the same device, "wait until the device is idle" may never
satisfy; the nearby comment already admits `poll(Wait)` cannot guarantee
idleness there. An unbounded wait explains the deterministic, silent wedge.

## Why the AHB/backpressure change did not address this

`ef9a45f2` added an in-flight cap, queued-frame gate, and early input-AHB
release. In the affected configuration AHB input and output are both disabled,
so no AHB buffer is held and the gate never engages. Those mitigations remain
useful when AHB paths are enabled, but the observed stall is in the surface
present path, not AHB lifetime.

A runtime experiment (marker `/sdcard/download/softisp-burn-surface-off`) was
started to confirm by disabling the surface path, but the installed shim APK
could not be relaunched from the shell (`am start` returned without a process);
per AGENTS.md §1.7 app lifecycle is user-owned, so the experiment was abandoned
rather than forcing the app.

## Fix (landed)

Commit `6673c189 fix(wgpu): bound present-path GPU waits to keep camera frames
flowing`:

- `anw/src/wgpu_present.rs`: a single `bounded_poll()` helper replaces every
  `device.poll(wait_indefinitely())` on the present path (present wait,
  surface configure, readback/dump/capture maps) with a 500 ms timeout. A
  timeout is logged once and the pipeline continues; a map callback that never
  arrives is bounded by `recv_timeout(5s)` instead of an infinite `recv()`.
- `anw/src/pipeline_runner/worker.rs`: a throttled `frame {seq} handed off
  (queued=…, in_flight=…)` log right after the common `tx.send(done)`, so the
  next stall is attributable to a boundary in one line.

Verified: `cargo fmt --all -- --check`, `cargo clippy -p softisp-anw --lib
--no-deps -- -D warnings`, `cargo check -p softisp-anw --all-targets`,
`cargo test -p softisp-anw --lib` (97 passed, 0 failed, 1 ignored).

## On-device result of the bounded poll (2026-12-19 09:20 run)

The first wedge is gone: `surface pack: format Rgba8Unorm, window 1080x2298,
display 800x600, rotate 1, test 0, copy_src true` now appears (it never did
before), so `configure_surface()` no longer blocks. The workers still wedge
immediately after it and before `surface pack: submitted, waiting for the
GPU`, and `frame {seq} handed off` never appears. Between those two lines the
only blocking driver calls are `surface.get_current_texture()` (Vulkan
acquire) and `queue.present()`; `queue.write_buffer`/the render encode are
CPU-side. So the remaining wedge is inside the swapchain, not in
`device.poll`.

`am start` cannot relaunch the shim APK after a run (`Activity not started`;
no new process), so runtime experiments need a user-side relaunch
(AGENTS.md §1.7). The `/sdcard/download/softisp-burn-surface-off` marker is
in place to test the CPU/AHB present path on the next launch.

## Fix 2 (landed)

Commit `b2f289ed fix(wgpu): retire the surface path when a presenter wedges,
bracket the acquire`:

- The presenter mutex is now acquired with a 1500 ms deadline (`try_lock`
  loop). On timeout a process-wide `WEDGED` flag retires the surface path
  permanently; the frame is reported as not-surface-presented, so `Done`
  still flows to the preview through the CPU/AHB path. One wounded worker can
  no longer take the whole pipeline down.
- One-shot `surface pack: acquiring swapchain image` / `swapchain image
  acquired` lines bracket the acquire, so the next log pinpoints exactly
  which call blocks.

Verified with the same central gate as above (97 passed, 0 failed, 1 ignored).

## Background: how Android swapchains block (user-provided notes, 2026-12-19)

- Android bridges graphics APIs with the display system through
  `ANativeWindow` / gralloc / `AHardwareBuffer`, cycling frames through a
  **BufferQueue**. Vulkan on Android (API 24+) uses the explicit
  `VK_KHR_swapchain` + `VK_KHR_android_surface` extensions, i.e. wgpu-hal owns a
  real `VkSwapchainKHR` under the hood (including pre-rotation handling).
- Consequently `vkAcquireNextImageKHR` blocks when the BufferQueue has **no
  free buffer**, and `vkQueuePresentKHR` blocks when the **queue is full**.
  Both are consistent with our wedge: the acquire/present sits in the driver
  with no timeout, and Rust-side `device.poll` timeouts cannot interrupt them.
  A consumer that stalls (e.g. a wedged worker holding one buffer, or the
  compositor not releasing) starves the producer.
- **Swappy** (SwappyVk/SwappyGL, AGDK) is Google's frame-pacing layer on top of
  the swapchain: it syncs with the Choreographer and uses display-timing
  extensions (`VK_GOOGLE_display_timing`, `VK_EXT_present_timing` on newer
  Android) to schedule presentation. It targets pacing/stutter, not a
  debugging wedge, and wgpu manages the swapchain internally, so Swappy is not
  directly pluggable here. ADPF (Dynamic Performance Framework) is similarly a
  pacing/clocks tool.
- Takeaway for this investigation: the wedge is best treated as a
  BufferQueue/driver wait that must be *contained* (never allowed to hold a
  sequence number or the presenter mutex indefinitely), not as something the
  app can time out from the Rust side.

## Background: Rust options for frame pacing (user-provided notes, 2026-12-19)

- No mature official Rust wrapper for Swappy exists. The usual options:
  **ash** (raw Vulkan incl. `VK_GOOGLE_display_timing`), **ndk**
  (`AChoreographer` VSYNC sync; e.g. `mln-rs-frame-pacer` wraps it), or manual
  FFI/bindgen against the AGDK's prebuilt `libswappy.so` (`swappyVk.h`).
- Higher-level stacks (wgpu/winit/Bevy) do not integrate Swappy; they rely on
  standard Vulkan present modes (FIFO/VSYNC).
- Cross-check against the cloned AGDK source
  (`.tmp/gamesdk/games-frame-pacing`): `SwappyVk_queuePresent` only wraps
  `vkQueuePresentKHR` (`vulkan/swappyVk_c.cpp:71`); the caller still owns
  `vkAcquireNextImageKHR`. Swappy therefore cannot fix an acquire-side wedge,
  and injecting it under wgpu would require forking wgpu-hal's Vulkan backend.
  Swappy itself contains an unbounded fence wait (`SwappyVkBase.cpp:254`)
  with only a configurable timeout. Conclusion: no Swappy port; contain the
  wait in our own presenter instead.

## wgpu-source audit (subagent, 2026-12-19)

Registry paths under `~/.cargo/registry/src/index.crates.io-*/`. All wgpu-core
locks are plain `parking_lot` (no timeout, no deadlock detection,
`wgpu-core-30.0.2/src/lock/vanilla.rs:22-97`).

- **Best match: `vkQueuePresentKHR`** (`wgpu-hal-30.0.2/src/vulkan/swapchain/native.rs:615`,
  called from `wgpu-core-30.0.2/src/present.rs:355-356`). Vulkan has no present
  timeout by design; on Android it blocks in `queueBuffer` when the compositor
  stops consuming. Present holds `command_indices.write()` across the driver
  call, so a wedge there blocks every submitter on the shared device - both
  camera workers and cubecl's worker/rectifier threads
  (`wgpu-core-30.0.2/src/device/queue.rs:1600`). It also holds the swapchain
  write lock (`vulkan/mod.rs:1504`), wedging concurrent acquire/configure.
- **Second candidate: `vkAcquireNextImageKHR`** (`swapchain/native.rs:472-480`):
  gets a 1 s timeout on Android 15 (`native.rs:423-426`, `present.rs:176-181`),
  but Vulkan permits exceeding it and the surrounding presentation/swapchain
  locks are unbounded.
- **`bounded_poll` limits only the final `vkWaitSemaphores`/`vkWaitForFences`**
  (`device/resource.rs:870-880`). It does NOT bound: the `snatchable_lock`
  read held across the wait (`resource.rs:797`), `FencePool` reads
  (`resource.rs:892`), `command_indices` reads (`resource.rs:902`), the
  configure path's internal `maintain(wait_indefinitely)` (`resource.rs:5345`),
  or `vkDeviceWaitIdle` on swapchain resize (`swapchain/native.rs:386-391`).
- **Recommended minimal design:** a dedicated presenter thread owning the
  surface/swapchain, fed by a capacity-1 `SyncSender<PresentJob>`; workers do
  `try_send` only and never touch the surface mutex or the Vulkan queue for
  presentation. A health flag retires the path when a job is outstanding too
  long; the wedged thread is leaked, never joined. Constraints: the job must
  own the display-tensor keeper (today it lives in the engine slot
  `cam-burn/src/engine.rs:242` and is overwritten by the next frame), which
  needs an owning lease on `GpuDisplay` (`cam-isp/src/engine.rs:604-611`);
  handles are `Clone + Send + Sync`, but `window: *mut c_void` is not Send, so
  the presenter thread re-reads `cam_isp::native_window()`. Full isolation
  from inference would additionally need a separate device.
- **Implementation note (adopted):** the keeper does not need an owning lease
  across the `.so` boundary. Gate *staging* on `ready() = enabled &&
  !IN_FLIGHT`: while a job is in flight no worker stages another display
  tensor, so the engine slot is only overwritten after the presenter finished
  reading. A wedged job leaves `IN_FLIGHT` set forever, which retires the
  surface path automatically and leaks exactly one keeper in its slot.

## SwappyVk study for our swapchain case (subagent, 2026-12-19)

Source: `.tmp/gamesdk/games-frame-pacing`. Verdict: Swappy validates the
architecture but offers no present-level solution.

- It only wraps `vkQueuePresentKHR`, never acquires, never recreates a
  swapchain, never waits for the presentation engine; the present itself is a
  bare untimed call (`SwappyVkGoogleDisplayTiming.cpp:126`).
- BORROW-worthy: the timed fence wait runs on a helper thread with no lock
  held across it (`SwappyVkBase.cpp:382-407`, default 50 ms,
  `SwappyCommon.h:320`); a timeout logs once and degrades; slot reuse is
  guarded by a real `vkGetFenceStatus` (`SwappyVkBase.cpp:316-321`).
- Anti-pattern to avoid: its teardown waits `UINT64_MAX` on every fence
  (`SwappyVkBase.cpp:247-257`) - we never join the presenter thread.
- Optional detectors it suggests: EWMA of present duration
  (`SwappyCommon.cpp:485-499`), pending-ack accumulation
  (`SwappyVkGoogleDisplayTiming.cpp:195-206`), and distinguishing a drained
  GPU (fence signaled) from a stalled BufferQueue during a hung present.
- Its swapchain assumption is explicit - one swapchain per device, never
  recreated (`include/swappy/swappyVk.h:93-94`) - so there is no recovery
  logic we could copy for OUT_OF_DATE/LOST.

## On-device result of the presenter thread (2026-12-19 12:20 run)

Landed `491878a3 perf(wgpu): present on a dedicated thread so the swapchain
cannot stall capture` and ran it on the device with the surface path enabled
and the stage trace armed.

- The presenter thread ran `create_surface` (3 ms), `get_capabilities`
  (16 ms), then `configure: poll begin` → `poll begin` and **never returned** -
  `device.poll(Wait { timeout: 500 ms })` does not honor its timeout while
  inference runs concurrently, exactly as the source audit predicted (it
  blocks before the timed wait, on locks held by the inference submission
  path).
- Containment worked: `IN_FLIGHT` stayed set, the surface path retired, and
  the capture workers kept producing - `render_once #1000 pending=0
  frames=50`, no errors, worker `present` time 0.0 ms (the present cost left
  the capture path entirely).
- Conclusion: on this device the wgpu surface path cannot even initialize
  while inference is running. Getting GPU present would require either
  configuring the surface while the device is idle (e.g. at startup, before
  the workers start) or a separate wgpu device for presentation (the audit's
  full-isolation note). The CPU present path remains the working default.

## Option 1: prewarm the swapchain while idle (landed 2c0f5d5b)

`prewarm()` creates and configures the `SurfacePresenter` on the main thread
before the capture workers start; the presenter thread adopts it.

On-device result (12:58 run): `surface prewarmed in 72 ms`, and the presenter
then reached `acquiring swapchain image` → `swapchain image acquired` →
`submit begin/end` → `present begin`, with no `present end`. So prewarming
fixed the configure poll and the acquire/submit succeed; **`vkQueuePresentKHR`
is the remaining block**, and because wgpu holds `command_indices.write()`
across it, the workers' inference submits block on the shared device: the
preview froze at `frames=1` and the camera session errored ~20 s later.

Option 2 (a separate wgpu device for presentation) would isolate that lock,
but the display tensor lives on the inference device, so it needs a
cross-device copy (CPU readback + upload) - which erodes the zero-copy benefit
and reintroduces a readback poll on the inference device. Recommendation:
keep the CPU present path; the surface path is not worth further investment
on this device.
