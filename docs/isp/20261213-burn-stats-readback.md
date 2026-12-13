# Burn statistics readback cost

Status: analysis, 2026-12-13. Related: [`../architecture/BURN_FRAMEWORK.md`](../architecture/BURN_FRAMEWORK.md) §5,
[`../overview/ROADMAP.md`](../overview/ROADMAP.md) (Burn performance entries).

## 1. What is measured

`BurnPipeline::last_stats_ns` times `take_pending_stats()`
(`cam-rust/cam-burn/src/pipeline.rs`), which calls `parse_stats` →
`Tensor::into_data()` on the concatenated stats tensor. It is logged in the
`burn phases: stats X (deferred)` line and attributed to the previous frame,
because it runs at the start of the next one.

`IspFrame`'s `FramePhaseTimings::readback_ns` carries the same number.

## 2. Why the number can be large

The stats payload is tiny (calibration + channel means + zone grid + tone +
histogram, on the order of hundreds of f32). The roadmap's own measurement
(`docs/overview/ROADMAP.md`, 2026-12-11 phase attribution) found that the
readback is **not payload-bound on this UMA device**: the fixed wgpu round
trip (~4.5 ms) dominates, and cutting bytes (f32 → u8) did not help.

So the readback waits on *GPU work already submitted*, not on the transfer.
A ~287 ms figure therefore represents the remaining execution of the frame
that produced the stats, not 287 ms of copying. Two consequences:

- Reading the stats earlier or later only moves the wait.
- Reducing the readback count or the work it waits on is what helps.

## 3. What changed with the AHB output path

Previously the display readback in `decode_rgb` synchronised the queue part
way through the frame, so the next frame's stats readback was cheap.

With the GPU AHB output path, `anw` submits the pack pass on the same queue
and `device.poll(Wait)`s before presenting (`anw/src/wgpu_pack.rs`). That wait
covers every earlier submission, including the stats kernels, so by the time
the next frame takes the stats the data should already be complete and the
readback should be short. This is a mechanism argument, not a device
measurement; the next on-device run should confirm it from the
`burn phases:` line before more work is justified.

## 4. Levers, in order

1. **Cadence (landed, `SOFTISP_BURN_STATS_STRIDE`).** `BurnPipeline` counts
   frames and drops the stats tensors on non-measured frames instead of
   queueing them for readback (`stats_stride`/`stats_frame`, default 1 =
   every frame). The graph still computes the stats branch; only the host
   transfer is skipped. Mirrors MNN's `stats_interval`. Quality cost: the 3A
   controller sees fewer measurements.
   **Adaptive tracking (landed).** Skipping is only safe while the scene is
   steady. After each readback the channel means are compared with the
   previous ones; a relative change above `stats_track_delta` re-arms
   per-frame measurement for `stats_track_hold` frames
   (`stats_track_until`). While the trend keeps moving the window keeps
   refreshing, so a rapid change is followed at full rate and the cadence
   resumes once it settles. `ProcessParams::scene_change > 0` also forces a
   measurement.
2. **Asynchronous readback on a reader thread.** Submit the copy at the end
   of the frame and parse it on a worker thread, applying the result with
   `try_recv` at the start of a later frame. Removes the worker stall
   entirely; costs one more frame of controller lag and a `Tensor` that must
   be `Send`. Not implemented.
3. **Cut the stats GPU work.** If the wait is the stats branch itself (not
   the transfer), compute it on a downscaled image or fewer bins. That
   attacks the source; it changes the measurements' meaning and needs the
   controller tuned against it.
4. **Fence instead of wait.** Export a `sync_file` from the submission and
   let the presenter wait (`cam-ipa::fence` already has `SyncFence` and
   `AhbFenceState`). Removes every synchronous poll but is a larger change.
5. **Keep the deferred design.** It already keeps the readback off the
   display path; there is no gain in moving it back.

Recommendation: confirm the current cost on device first. If it is still
large, do (2), then evaluate (3).

## 5. How to check

```
# every frame (default)
SOFTISP_BURN_STATS_STRIDE=1

# read stats every 3rd frame while the scene is steady
SOFTISP_BURN_STATS_STRIDE=3

# follow a rapid change for 6 frames once channel means move by 15%
SOFTISP_BURN_STATS_TRACK_DELTA=0.15
SOFTISP_BURN_STATS_TRACK_HOLD=6
```

Watch `burn phases: stats X (deferred)` in the log, and compare with the
`mnn` stats timing for the same scene.
