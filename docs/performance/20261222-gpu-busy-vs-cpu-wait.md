# GPU busy vs CPU waiting on the Burn wgpu frame path

Read-only study of `master` (`/data/data/com.termux/files/home/softisp`).
No builds, tests or code changes. One report written.

Builds on (does not repeat):
`docs/performance/20261222-burn-forward-cost-study.md`,
`docs/performance/20261222-hot-path-split-study.md`.

---

## 0. TL;DR verdict

**Mixed, with the worker CPU blocked on the GPU the great majority of the wall.**
For the 536 ms frame the split is approximately:

| bucket | ms | share | what it is |
|---|---|---|---|
| CPU compute on the worker | ~45 | ~8% | upload/staging + 290-op replay floor + pack CPU + rectifier features |
| CPU blocked in GPU-completion waits | ~460 | ~86% | forward's implicit submission waits, decode's full-queue poll, drain poll, rectifier/stats readbacks |
| camera capture / present / misc | ~31 | ~6% | `media_ndk_capture` (31 ms) + present (~5 ms) |

Within the ~460 ms blocked, **at most ~180-240 ms per worker is that worker's
own GPU chain**; the rest is the peer worker's chain plus serialization
bubbles. GPU queue utilization is roughly 70-75% (2 workers, one queue), and
the CPU never has enough work to fill the gaps.

**But "GPU busy" here does not mean "GPU compute-limited".** The evidence says
the GPU is saturated *by a long serial chain of small dispatches and sync
round-trips*, at ~8x the per-pixel cost of a real-time camera stack. The
ArcSoft counterexample is consistent with this: the hardware has room for far
more useful work, and the limit is our dispatch granularity, not the silicon.
So: **GPU-queue-bound, CPU-blocked, GPU-compute-inefficient.** The first two
are measured; the third is bounded, not measured, and is exactly what §6's
instrumentation would settle.

---

## 1. Evidence base and a log-state caveat

* **`.tmp/softisp-app.log` no longer contains a Burn `engine=0/1` segment.**
  The file was rotated/overwritten after the task was written: its 2280 lines
  hold three concatenated runs (06:33, 06:56, 07:18) and the only engine tag
  in the latest run is `engine=direct_vulkan` (7 black-screen traps), with no
  `burn_wgpu timing` / `burn phases` lines at all
  (`grep -c "burn_wgpu timing" .tmp/softisp-app.log` = 0). The 05:07 Burn
  segment the question cites (536 ms frame, engines 0/1, `dispatches≈290`)
  is gone. I therefore use:
  1. the **device Burn timing logs that still exist** and carry the same
     columns: `.tmp/bench-tasks-default.log` and `.tmp/bench-tasks512.log`
     (`bench_4k_to_fhd`, `Engine: burn_wgpu`, LITE, `engine=0`, 4 frames each,
     zero-copy input+output);
  2. the **recorded figures of the two prior studies** (cited, not
     re-derived) for the 536 ms / `engine=0/1` session;
  3. the **latest run in the log** (direct_vulkan) only as a clearly-labelled
     secondary data point, because it is not the Burn path.
* Everything below marked "measured" is from one of those; everything marked
  "bounded" is an inference and says so.

---

## 2. Every CPU-blocking call on the frame path

"Blocks" = the thread cannot make progress until some other agent (GPU queue,
presenter, camera, peer worker) acts. Ordered along one worker frame.

| # | call site | blocks on | telemetry column |
|---|---|---|---|
| 1 | `capture_one`: `camera.lock()` + `cam.next_frame()` — `anw/src/pipeline_runner/worker.rs:639` | camera mutex (held across the pixel copy); V4L2/MediaNDK dequeue | `media_ndk_capture` |
| 2 | `CameraAhbLock::acquire` → `AHardwareBuffer_lock(..., -1)` — `anw/src/pipeline_runner/ahb.rs` (used `worker.rs:1449`) | producer acquire fence on the camera AHB | folded into `input_stage` |
| 3 | `AhbOutputSlot::wait_free` → `SlotLease::wait_timeout` condvar + release-fence drain — `anw/src/ahb_output.rs:462-479`, called `worker.rs:1533-1541` | presenter/compositor's lease on the output AHB | `input_stage` |
| 4 | controller mutex in `predict`/`tuned_params`/`context` — `engine.rs:482`, `:604`, `exec.rs:228` | the other user of the shared controller | `upload` / `predict` |
| 5 | stats-RGB `cat` + `std::thread::spawn` (no wait) — `exec.rs:1048-1086`; the reader thread's `tensor.into_data()` — `stats.rs:112-114` | GPU completion of the stats tensors (previous frame) | `stats_ms` |
| 6 | rectifier job channel `send`/`recv` + `model.infer` readback `batched.into_data()` — `engine.rs:1234-1240`, `model.rs:140` | GPU completion of the tiny MLP | `rect_ms` |
| 7 | `Stream::submit_tasks` → `queue.submit` — `vendor/cubecl-wgpu/src/compute/stream.rs:900` | (non-blocking; driver encode cost is CPU) | part of `fwd` |
| 8 | `SubmissionLoad::regulate` → `device.poll(Wait{submission_index})` after 512 submitted tasks — `stream.rs:1183-1215` (call `:909-911`) | GPU completion of the queued submissions | **inside `fwd`** |
| 9 | write-buffer flush poll after 64 pending `queue.write_buffer` — `stream.rs:826-846` | GPU completion of the staging copies | **inside `fwd`** |
| 10 | `Stream::sync` → flush + `queue.on_submitted_work_done(..)` future wait — `stream.rs:661-695` (device arm), `:534` | **all** submitted GPU work | `into_data` waits |
| 11 | AHB image pack: `queue.submit` + `device.poll(wait_indefinitely)` — `cam-rust/cam-burn/src/ahb_image.rs:390`, `:394-397` | **all** submitted GPU work (unscoped poll) | `decode` (`display_ms` stays 0 on this path) |
| 12 | AHB CPU-window pack map: `map_async` + `device.poll(wait_indefinitely)` — `ahb_image.rs:829-835` | GPU completion of that pack | `decode` |
| 13 | GPU-input fill poll — `anw/src/wgpu_input.rs:192`, `:382` | GPU completion of the de-interleave | `input_stage` |
| 14 | `wgpu_pack` poll — `anw/src/wgpu_pack.rs:127` | GPU completion of the AHB pack | `decode` |
| 15 | end-of-frame drain probe `device.poll(wait_indefinitely)` — `cam-rust/cam-burn/src/engine.rs:944` | **all** submitted GPU work | `drain_ms` |
| 16 | presenter poll / submit — `anw/src/wgpu_present.rs:58`, `:1731`, `:697`, `:945` | GPU completion of the present blit | `present` |

Take-away: **every blocking call after #5 is a GPU-completion wait** (plus the
camera/lease waits #1-#3, which are bounded by the capture and present
cadence, ~31 ms + ~5 ms). There is no CPU-side computation that can consume
hundreds of milliseconds.

`wait_indefinitely` (#11, #12, #15, #13) is the sharpest form: it waits for the
**entire device queue**, not just the caller's submission, so it explicitly
serializes against the peer worker's forward.

---

## 3. Attribution from the columns

### 3.1 The 536 ms frame (prior session, `engine=0/1`, `dispatches≈290`)

`frame took 535.7 ms (media_ndk_capture 31.0 / input_stage 1.0 / prepare 0.2 /
inference 503.4 / post 0.0 / present 5.3 ms)` (hot-path study, §1).

Inside `inference 503.4`:

| sub-bucket | ms | source |
|---|---|---|
| upload (context + params + 20 MB staging) | 16-27 | `burn phases` `upload` |
| forward wall | ~187 (median) | `fwd_ms` |
| decode (pack poll, full queue) | ~180 | `burn phases` `decode` |
| drain poll | remainder ≈ 110-120 | `drain_ms` |
| rectifier readback (other thread, overlaps) | ~115 median | `rect_ms` |
| stats readback (other thread, previous frame, overlaps) | ~1 median | `stats_ms` |

The first three are the worker thread; they already sum to ~390-395 ms, and
`drain` closes the gap to 503. `rect`/`stats` overlap the worker and are not
added.

CPU compute floor of the same frame: upload ~20 + replay floor 290 × 0.08 ≈ 23
+ pack CPU ~2 + features ~1 ≈ **~45 ms**. (The 0.08 ms/op floor is the forward
study's measured interpreter cost; §5 discusses how the build affects it.)

### 3.2 The Burn bench runs still in the tree (measured, `engine=0`, single worker)

`.tmp/bench-tasks-default.log`, 4 frames, **average wall 335.6 ms/frame**:

| frame | fwd | decode | drain | rect | stats | wait |
|---|---|---|---|---|---|---|
| 0 (cold) | 2527.2 | 1034.6 | 4.3 | 635.4 | 1.6 | 695.5 |
| 1 | 322.9 | 269.2 | 23.0 | 0 | 5.9 | 23.0 |
| 2 | 47.5 | 12.7 | 278.8 | 293.2 | 260.0 | 571.9 |
| 3 | 94.4 | n/a | 128.8 | 288.1 | 98.3 | 417.0 |
| 4 | 48.5 | n/a | 274.3 | 279.4 | 1.3 | 553.7 |

The `tasks_max` A/B (`bench-tasks512.log`, 512 instead of 32) shows the same
picture (fwd 45-285, rect 0-573, drain 17-372), so the batching knob does not
change the wait pattern.

Single worker, nothing else on the queue, and yet:

* the **80-byte** rectifier readback takes **279-635 ms**;
* the **stats readback** takes 98-260 ms;
* `fwd` swings 47→322 ms for the identical 61-op graph.

The comment at `cam-rust/cam-burn/src/model.rs:107-110` gives the calibration:
an extra wgpu readback round trip is **~4.5 ms on device** when the queue is
empty. So **~98% of the rect readback wall and ~95-99% of the stats readback
wall is waiting behind other queued GPU work**, not transferring 80 B / 472 B.
That is a direct probe of queue depth: at those moments the queue holds
hundreds of ms of outstanding work.

### 3.3 Cross-worker ping-pong (prior session, recorded)

From the hot-path study (§2-§3): `wait` sums to 14 753 ms over the segment =
rect 9 607 (65%) + drain 4 875 (33%) + display 270 (2%); `corr(wait,rect)=0.69`,
`corr(fwd,wait)=0.16`, `corr(fwd,drain)=-0.42`. A line with `fwd=22-40` carries
`drain=100-180` and a line with `fwd=180-360` carries `drain≈0` - the wait
migrates between workers. Per-engine medians are symmetric (engine 0 fwd 187.0
/ wait 174.6; engine 1 fwd 185.5 / wait 173.9), i.e. the same work, different
scheduling.

### 3.4 The latest run in the log (secondary, direct_vulkan)

34 `frame took` lines, mean 2047 ms = capture 42.4 / stage 953.6 / prepare 0 /
inference 1049.8 / present 1.5 (median 2073). Not the Burn path, but the same
shape: ~46% in the worker stage (slot lease / camera / params) and ~51% inside
`engine.process`. It shows the same "CPU blocked, not CPU computing" pattern
with an even larger stage component; it needs its own instrumentation to split
`input_stage`, so I do not use it for the Burn verdict.

---

## 4. Quantified bounds: how much is provably GPU work?

Let `P` ≈ 480-536 ms be one worker's frame period (2 workers, one queue),
`C_cpu` ≈ 45 ms the CPU compute per frame, and `G` the GPU (queue) time per
frame.

1. **Elimination bound (GPU-queue-bound).** Every blocking call after #5 is a
   GPU-completion wait (§2). CPU compute is 45 ms. The camera and presenter
   waits are bounded by the capture (31 ms) and present (5 ms) lines. So
   `P - C_cpu - capture - present ≈ 400-455 ms` can only be GPU-completion
   waiting or an unidentified sleep/timeout. **≥ ~85% of the frame is
   GPU-queue time.** This part is solid.
2. **Two-worker overlap bound.** If the queue is always busy, the GPU per
   frame is `P/2 ≈ 240-268 ms`. If it is 70-75% busy (hot-path estimate from
   the ~180 ms drain), `G ≈ 170-200 ms`.
3. **Utilization from readback depth.** The pack poll and the 80 B readback
   return only after the queue drains: the observed 180-293 ms means the
   queue is ~180-293 ms deep at those points. That is a *lower* bound on
   outstanding work, and it is compatible with high queue occupancy.
4. **Consistency check from per-dispatch cost.** `fwd` median 187 ms / 290
   ops = **0.64 ms/op** (bench LITE: 47-94 ms / 61 = 0.77-1.5 ms/op). The
   interpreter floor is 0.08 ms/op. If the excess were pure GPU execution,
   each tiny kernel would cost 0.55-0.7 ms of GPU time - for elementwise ops
   over 5 MP that is plausible-but-pessimistic (≈30-70 GB/s effective is
   generous; ≈5-10 GB/s is what this implies). If it is per-dispatch driver
   overhead, the GPU does far less real work.
5. **Identical-work spread.** Same graph, same shapes, `fwd` 22→383 ms (prior
   sessions; 47→322 in the bench). A 6-14x spread on identical work cannot be
   compute; it is queueing and scheduling.

**What is provable:** GPU-queue time ≥ ~85% of the wall; CPU compute ≤ ~10%.
**What is not:** `G` split into "GPU executing arithmetic" vs "driver/dispatch
overhead". Range consistent with the data: **12% (0.1 ms/op) to 75% (0.6
ms/op) GPU busy** - a factor-6 uncertainty that only GPU timestamps close.

---

## 5. Weighing the ArcSoft counterexample

ArcSoft runs bokeh and a stack of effects in real time on phones of this class,
so the GPU is plainly capable of far more useful work than we extract. That
does not overturn §4 (the CPU is still blocked on the GPU queue for ~86% of
the frame), but it reframes what "GPU busy" means:

* **Per-pixel cost.** Our ~170-200 ms of GPU/queue per 2592×1940 (5.0 MP)
  frame is **~35-40 ms/MP**. A 30 fps 8 MP camera-effects stack is ~4 ms/MP.
  Even granting that half our time is bubbles, we are **~8x** the per-pixel
  cost of a real-time stack. The GPU is not being asked for more than it can
  do; it is being asked to do it in 290 tiny steps.
* **Dispatch granularity.** 290 dispatches/frame/worker at 0.08 ms of CPU
  each already costs 23 ms of replay; the GPU side of the same 290 ops is
  what the 0.64 ms/op figure covers. ArcSoft-class pipelines run in the tens
  of fused passes, not hundreds.
* **Sync pattern.** Four to six sync points per frame (`sync_points` 2-4 in
  the bench, more on the device run), each a full-queue round trip at
  ~4.5 ms floor and 100-300 ms when the queue is deep. One worker's frame can
  finish GPU work and still burn 100+ ms waiting at a poll.
* **Debug/opt build.** The app is a dev build: workspace crates are
  `opt-level = 2` (Cargo.toml `[profile.dev]`), but *dependencies* (wgpu,
  cubecl, burn) are `opt-level = 1` (`[profile.dev.package."*"]`), and
  `debug = 1`. Release is also `opt-level = 2` for everything
  (`[profile.release]`), so release mainly lifts the GPU stack from 1 to 2 and
  removes debug assertions - **a modest win, not a 10x one**. The 0.08 ms/op
  floor was measured on device already.
* **Two workers contending.** Both replay onto one queue (`WGPU_SETUP`
  `OnceLock`, `engine.rs:286-296`), so each worker's waits include the
  other's work, and the full-queue polls serialize them.

**Adjusted verdict:** the frame is not "GPU saturated" in the sense that the
hardware has no headroom - it demonstrably does. It is **saturated in the
queue with an inefficient serial chain**: too many small dispatches, too many
synchronous round trips, per-frame host readbacks, and two workers sharing one
queue. Of the 536 ms, the defensible attribution is:

* ~45 ms CPU compute,
* ~30-40 ms genuine GPU arithmetic (a few ms/MP, if our kernels were ordinary),
  up to ~180 ms if every dispatch really costs 0.6 ms of GPU time,
* the remaining ~300-450 ms: queueing/serialization/driver overhead around
  the dispatch chain and sync points.

The uncertainty sits between "GPU arithmetic" and "dispatch/sync overhead" -
which is the exact question §6 answers.

---

## 6. Instrumentation: what would settle it, and the minimal patch

### 6.1 Decisive: GPU timestamps around the forward replay (already plumbed)

`cubecl-wgpu` already implements device-side timing from `TIMESTAMP_QUERY`
(`vendor/cubecl-wgpu/src/runtime.rs:698` picks `TimingMethod::Device` when the
adapter has the feature), and `ComputeClient` exposes
`profile_start()` / `profile_end(window)` / `profile(closure, name)`
(`cubecl-runtime-0.11.4/src/client.rs:1579-1606`). The Burn path never calls
them. Minimal patch (one file, ~12 lines, behind `telemetry::enabled()`):

In `cam-rust/cam-burn/src/pipeline/runtime_graph.rs::run` (the replay loop at
`:1090-1094`), or better in `exec.rs` around `self.model.forward`:

```rust
// use burn_wgpu::WgpuRuntime; use cubecl::__private::Runtime;
let client = <WgpuRuntime as Runtime>::client(&self.device);
let window = client.profile_start().ok();
// ... the op replay / forward ...
if let Some(window) = window {
    if let Ok(duration) = client.profile_end(window) {
        if let Some(ticks) = cubecl_environment::future::block_on(duration.resolve()) {
            telemetry::note_gpu(ticks.duration().as_nanos() as u64);
        }
    }
}
```

with a `gpu_ns` accumulator and one extra column `gpu_ms=` on the timing line.
`gpu_ms` is the span between the first and last GPU timestamp of the window:

* `gpu_ms ≈ fwd_ms` → the forward wall is GPU execution (saturated, and the
  per-op arithmetic is real);
* `gpu_ms ≪ fwd_ms` → the forward wall is CPU/driver submission and queue
  latency (the inefficiency is dispatch granularity).

Per-kernel ranking (which ops dominate) is a second step: `timings.rs` already
stores one timestamp pair per pass in `query_sets`/`timestamps`; dumping them
with the pass label gives the op-level flame view.

### 6.2 Cheap cross-checks (no profiling API)

* **Submit counter**: `static SUBMITS: AtomicU64` inc in
  `stream.rs::submit_tasks` after `queue.submit` (`:900`), exposed and logged
  per frame. Expect ~2 submits/frame for 61 ops (tasks_max 32), ~10 for 290.
* **Poll timers**: wrap `SubmissionLoad::regulate`'s poll (`stream.rs:1207`)
  and the write-flush poll (`:839`) in `Instant`, accumulate into two atomics,
  print as `regulate_ms` / `writeflush_ms`. Today both disappear inside
  `fwd_ms`.
* **Pack poll scope**: log `submission_index` at `ahb_image.rs:390` vs the
  current index at the poll - proves the peer's work is what `decode` waits on.

### 6.3 If TIMESTAMP_QUERY is unsupported

The `System` fallback measures CPU+sync only, which still separates "poll time"
from "replay time" if the poll timers of §6.2 are in place.

---

## 7. Top 3 changes from the verdict

1. **Fuse the dispatch chain (fewer, bigger kernels).** 290 ops/worker is the
   root cause of both the queue depth and the per-pixel cost. Fuse elementwise
   chains across block boundaries (the `pack_display_words` chain in
   `decode.rs:108-128` is a micro-example: ~12 dispatches for one op). This is
   the only lever that lowers the floor instead of moving the wait.
2. **One sync per frame, scoped, off the worker.** Replace the full-queue
   `wait_indefinitely` polls (`ahb_image.rs:395`, `engine.rs:944`, the pack
   map) with submission-scoped waits, and move the pack wait to a waiter
   thread or an exported completion fence. Keep the 80 B rectifier and stats
   readbacks off the shared wgpu queue (stride, or a CPU backend for the tiny
   MLP). This removes the peer-worker coupling that turns the 6-14x `fwd`
   spread into a serialized ping-pong.
3. **Measure before optimizing further, then stack the small wins.** Land the
   `gpu_ms` patch (§6.1) so the GPU-arithmetic vs dispatch-overhead split is
   known, then apply the cheap wins it validates: warm-up by default,
   reuse the 20 MB staging mapping, skip stats on engine B, and ring the
   output AHB slots. A release build is worth including in the A/B but should
   be expected to give a modest gain, not a step change.

---

## Appendix: one-line answers

* *Is the GPU busy?* Yes, the queue is 70-75% occupied (and ~100% at the poll
  instants); the CPU is blocked on it ~86% of the frame.
* *Is the CPU waiting somewhere?* Yes: forward's implicit submission polls,
  decode's unscoped pack poll, the drain probe, and the rect/stats readbacks.
* *Is the GPU compute-limited?* Not proven, and the ArcSoft comparison says
  unlikely: we spend ~8x the per-pixel time of a real-time camera stack. The
  limit is dispatch granularity + sync pattern, not silicon.
* *What settles it?* `gpu_ms` from the existing cubecl device profiler
  (`profile_start`/`profile_end`) compared against `fwd_ms`.
