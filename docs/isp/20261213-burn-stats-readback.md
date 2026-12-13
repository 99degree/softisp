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
   **Driven by the existing scene-change signal.** Skipping is only safe
   while the scene is steady, so `BurnPipeline` measures every frame when
   `ProcessParams::scene_change` exceeds `SCENE_CHANGE_THRESHOLD` (0.1).
   That value is the 3A controller's own channel-mean trend
   (`IspController::scene_change`, computed in `controller_awb.rs`), which
   `BurnEngine` now copies into the tuned params instead of duplicating the
   comparison in the Burn decode. No new detector was added.
2. **Asynchronous readback on a reader thread (landed).** The batched stats
   tensor is parsed on a short-lived thread; the worker drains the result
   channel non-blockingly at the start of a later frame (`stats_rx`,
   `stats_inflight`). At most one readback is in flight, so a frame that
   arrives while the previous one runs is skipped rather than queued. The
   worker never blocks on the GPU sync; the controller applies the stats one
   or more frames later.
3. **Cut the stats GPU work.** If the wait is the stats branch itself (not
   the transfer), compute it on a downscaled image or fewer bins. That
   attacks the source; it changes the measurements' meaning and needs the
   controller tuned against it.
4. **Fence instead of wait.** Export a `sync_file` from the submission and
   let the presenter wait (`cam-ipa::fence` already has `SyncFence` and
   `AhbFenceState`). Removes every synchronous poll but is a larger change.
5. **Keep the deferred design.** It already keeps the readback off the
   display path; there is no gain in moving it back.

Recommendation: confirm the cost on device. The worker stall is already
removed by the reader thread; if the GPU time still matters, evaluate (3).

## 5. Can the rectifier help?

The rectifier (`IspRectifier` in `cam-rust/cam-burn/src/model.rs`) is the GPU
neural controller: it runs every `rectifier_stride` frames on features built
from `ProcessParams` and the 3A controller, and its output is cached between
runs. Three places it could contribute:

1. **As a change signal (implemented).** The delta between consecutive
   rectifier outputs (WB and CCM, `rectifier_change` in `engine.rs`) is a
   semantic scene-change measure available *before* the stats readback. It is
   folded into `ProcessParams::scene_change` (max with the controller's
   channel-mean value), so a large neural-controller move forces a stats
   measurement on the same frame. It costs a pass over 12 floats.
2. **Consuming the stats on device (the real fit).** The stats tensors are
   already GPU tensors in the same graph. If the rectifier graph took them as
   inputs, the 3A update could stay on the GPU and only the small parameter
   vector would come back - the readback would disappear instead of being
   skipped. This needs a graph/model change (and training or a ported
   controller), with the rule-based controller kept as fallback. That is the
   "heavy calculation" the neural controller is suited for: reduction over
   the frame on the GPU.
3. **Computing scene change inside the model.** An output head or a latent
   distance would need training and buys little over channel means unless
   (2) removes the readback.

What not to do: route the stats through the rectifier just to avoid the
readback. The readback's cost is the synchronisation, not the arithmetic, so
the fix is either fewer readbacks (cadence) or no readback (option 2).

## 6. How to check

```
# every frame (default)
SOFTISP_BURN_STATS_STRIDE=1

# read stats every 3rd frame while the scene is steady
# (a scene change always measures)
SOFTISP_BURN_STATS_STRIDE=3
```

Watch `burn phases: stats X (deferred)` in the log, and compare with the
`mnn` stats timing for the same scene.
