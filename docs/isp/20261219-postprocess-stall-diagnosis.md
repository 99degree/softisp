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
`cargo test -p softisp-anw --lib` (97 passed, 0 failed, 1 ignored). On-device
confirmation pending rebuild, reload and a fresh log.

Verification is central (worktree subagents never build): `cargo fmt`,
`cargo clippy -p softisp-anw --lib --no-deps -- -D warnings`,
`cargo check -p softisp-anw --all-targets`, and `cargo test -p softisp-anw --lib`.
