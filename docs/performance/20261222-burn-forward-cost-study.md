# Burn forward cost study

Read-only performance study of the Burn wgpu engine's per-frame **forward** phase on
the device log `.tmp/softisp-app.log` (session 16:18:54–16:19:15 on 2026-12-21,
`profile FUSED`, two ISP workers, engines tagged `engine=2`/`engine=3`).
No builds, tests or code changes were made.

## 0. TL;DR

* `forward` is only the wall around `RuntimeSession::run` (the interpreter that
  replays the lowered graph): `cam-rust/cam-burn/src/pipeline/exec.rs:245-458`.
  It excludes the frame upload (that is the `upload` phase) and the display
  decode (that is the `decode` phase).
* The graph is replayed **336 dispatches per frame, every frame**
  (`dispatches≈336`, a per-graph constant, `runtime_graph.rs:1019-1023`). The
  op list and shapes are identical frame to frame, yet the forward wall ranges
  from **26 ms to 376 ms in steady state** (median 301 ms). Identical work with
  a 14x wall spread means the wall is **not CPU interpreter work**; it is
  dominated by GPU/queue back-pressure that lands inside the dispatch calls.
* The best evidence for that is the rectifier readback: a **20-float** readback
  measures 90-320 ms of wait (`rect_ms`), i.e. the shared GPU queue has
  hundreds of ms of prior work in front of it. `wait_ms` is 86% `rect_ms`
  by sum and correlates with it at 0.96.
* The second half of the frame's GPU time is hidden in `decode`: the AHB pack
  does `queue.submit` + `device.poll(wait_indefinitely)`
  (`ahb_image.rs:390-397`), so `decode` is really "wait for the frame's queued
  work to finish". `forward` and `decode` together are the per-frame
  submit+drain cycle.
* Only 1.3 kB of the 20.1 MB per-frame upload is ISP parameters; 20.11 MB is
  the staged RAW frame tensor. Parameter upload churn is **not** a byte
  problem in this run.

## 1. What "forward" includes

`BurnEngine::process_frame` (`engine.rs:866-1086`) times `pipeline.run` and splits it
into three phases (`engine.rs:916-927`, `exec.rs:231-465`):

| phase | code | contents |
|---|---|---|
| upload | `exec.rs:231-244` | `context()` (controller read, tone/CCM/WB clone), `inputs.clone()`, `apply_runtime_inputs`, `frame_tensor` |
| **forward** | `exec.rs:245-458` | `RuntimeInputs` + `RuntimeSession::run`: bind graph inputs, replay every lowered op, return output handles |
| decode | `exec.rs:459-464` | display AHB write (or readback), stats tensor `cat`, stats reader thread spawn |

Inside the forward window (`exec.rs:246-457`, `runtime_graph.rs:1040-1132`):

1. **Graph-input binding** (`runtime_graph.rs:1050-1089`): for each lowered input,
   `spec_data` builds a fresh `TensorData` (cloning the spec's `f32`/`i64`
   vector, `runtime_graph.rs:369-409`) and compares it byte-wise with the
   memoized `CachedInput` (`runtime_graph.rs:1064-1066`). Unchanged inputs skip
   the upload; changed ones do `from_data` (a queue write,
   `runtime_graph.rs:1072-1085`). The frame input is a handle clone
   (`runtime_graph.rs:1051-1052`).
2. **Op replay** (`runtime_graph.rs:1090-1094`): 336 calls into
   `Interpreter::run`, which for each op takes/clones tensor handles
   (`runtime_graph.rs:437-451`) and calls the corresponding burn-tensor op. On
   the wgpu backend each op records a kernel launch into CubeCL's stream; the
   stream submits every `tasks_max` tasks (default **32**,
   `vendor/cubecl-wgpu/src/runtime.rs:355-377`) and, after **512** tasks have
   been submitted since the last wait, calls `device.poll(wait)` inside
   `submit_tasks` (`vendor/cubecl-wgpu/src/compute/stream.rs:879`, `:1184-1218`).
   That wait is inside the forward wall and is not attributed to `wait_ms`.
3. Output extraction (`runtime_graph.rs:1096-1131`).
4. `telemetry::note_forward(forward_ns)` (`exec.rs:454-458`); `fwd_ms` later also
   folds any `cube.client.flush()` wall (`wgpu_output.rs:24-46`,
   `telemetry.rs:146-150`).

**Not** in forward: the 20 MB frame staging (`frame_tensor`,
`exec.rs:783-893`), the AHB pack wait (`ahb_image.rs:390-397`), the deferred
stats readback (resolved next frame, `exec.rs:492-507`), and the rectifier
(`predict`, `engine.rs:482-611`).

## 2. Why the forward wall varies so much

Ranked by strength of evidence in this log:

1. **One shared GPU queue for both workers (and both rectifier threads).**
   `WGPU_SETUP` is a process-wide `OnceLock` (`engine.rs:286-296`,
   `engine.rs:371-399`), so every engine, its rectifier worker
   (`engine.rs:1193-1216`) and the stats readers share one `wgpu::Device`/`Queue`.
   Two workers each replay 336 ops on the same queue, so each worker's dispatch
   calls block whenever the other worker's work owns the GPU.
2. **Implicit submission waits.** The 512-task submission-load wait
   (`stream.rs:1203-1218`) fires every ~1.5 frames per stream; the per-stream
   32-task submit also waits on pending writes every 64 writes
   (`stream.rs:824-846`). These waits are charged to the forward wall by
   construction.
3. **Full-queue wait in decode.** `DisplayPack::pack` polls the device to
   completion before returning (`ahb_image.rs:390-397`). Measured in the log:
   pack→wrote took **133 ms** for frame #0 and **82 ms** for frame #1
   (log lines 603-606). Because this drain happens after forward, it also
   explains the *negative* correlation between `fwd_ms` and `drain_ms`
   (r = −0.64): when forward already absorbed the wait, the telemetry drain
   probe at the end of the frame has nothing left to wait for, and vice versa.
4. **First-frame kernel compilation.** The log has no `burn warm-up done` line,
   so `warm_up` (`engine.rs:435-445`, `exec.rs:186-203`) never ran in this session.
   Frame 0 shows `fwd_ms=763`, `rect first=228 ms`, and `frame 0 done in 1705 ms`
   (lines 579-581, 590-592). This is a cold-start artifact, not steady state.
5. **Rectifier readback on the same queue.** In steady state the rectifier is
   handed to its thread (`engine.rs:519-538`), but its `into_data()`
   (`model.rs:111-159`) still waits for the whole queue, and `note_rect`
   folds that wait into the engine's `wait_ms` (`telemetry.rs:173-181`).
   So `wait_ms` measures queue latency, not the worker's stall; it can exceed
   the forward wall (e.g. line 628: `fwd=27.8`, `wait=175`).
6. **Telemetry observer effect.** With `SOFTISP_VK_TIMING` on, the end-of-frame
   drain probe forces a full device wait (`engine.rs:937-949`,
   `telemetry.rs:186-190`). It is documented as "cost if fully drained", but it
   perturbs the very numbers it records (drain 82-166 ms on some frames).
7. **GPU clock/thermal drift.** Mobile Adreno 642L under sustained two-worker
   load; visible as slow drift in per-op cost, not separable from the log alone.

Parameter churn is a minor factor here: `apply_runtime_inputs` rewrites dozens
of specs per frame (`runtime.rs:104-299`) and `spec_data` re-allocates them
(`runtime_graph.rs:1063`), but the memoized upload only re-sends changed values
(~1 kB/frame). It is CPU/alloc churn, not GPU bandwidth.

## 3. Quantification from the log

46 `burn_wgpu timing` lines (23 frames per engine); "steady" below excludes the
first 4 lines (cold start). All values in ms.

| metric | min | median | mean | max |
|---|---|---|---|---|
| fwd | 26.5 | 295.4 | 274.0 | 763.0 |
| wait | 4.9 | 115.2 | 128.7 | 543.5 |
| rect | 4.3 | 90.4 | 110.4 | 322.8 |
| drain | 0.0 | 0.4 | 14.9 | 166.6 |
| display | 0.0 | 0.0 | 3.4 | 148.6 |
| stats | 0.0 | 1.1 | 2.5 | 21.8 |

* Steady-state fwd: min 26.5, median 301.1, max 376.0.
* Per-op forward wall: median **0.88 ms/op**, minimum **0.08 ms/op**
  (336 ops). The 11x gap between floor and median is the queue wait inside
  dispatch; the floor is the plausible pure interpreter/record cost.
* `wait_ms` composition (sums): wait 5918.8 = rect 5077.8 (86%) + drain 686.0
  (12%) + display 154.9 (3%). Correlation `wait`↔`rect` = **0.96**,
  `fwd`↔`wait` = 0.08, `fwd`↔`drain` = **−0.64**.
* Per engine: engine 2 median fwd 330 / wait 175 / rect 166; engine 3 median
  fwd 258 / wait 26 / rect 16. The asymmetry is scheduling, not different work
  (same 336 ops, same shapes).
* Uploads: `upload_bytes` 20,115,212–20,115,592 B. The staged frame is
  `[1,2,1940,1296]` i32 = **20,113,920 B**, i.e. 99.99% of the total; the
  remainder (~1.3 kB) is parameter tensors plus the rectifier's 308 f32.
  Note the staged tensor is **2x the RAW16 frame** (10,056,960 B) because it
  widens u16 → i32.
* `readback_bytes`: 5,028,952 in the first frames (host display decode before
  the AHB image path existed), then 472 (stats) or 80/864 B. Display is
  zero-copy afterwards.
* `sync_points` 2-4 per frame; `dispatches` constant 336.
* Frame budget from the `frame took` lines: 500-545 ms total, capture
  103-136, prepare 0.2-11, inference 380-425. Forward is ~55-60% of the frame
  and ~70-75% of inference.

Derived frame-level picture (per worker): `forward` (submit + partial waits)
+ `decode` (pack + full drain) ≈ 400-470 ms ≈ the logged inference time. The
two halves are one GPU pipeline; optimizing only the interpreter loop cannot
move the total, because the drain in decode waits for the same queued work.

## 4. Ranked optimization candidates

| # | candidate | expected impact | risk | evidence |
|---|---|---|---|---|
| 1 | Cut dispatch count / fuse the lowered graph (fewer, larger kernels; fuse elementwise chains, avoid materializing intermediates) | High: GPU-bound at 336 ops x 5 MP; a 20-30% op reduction tracks wall | High (graph/lowering change, parity risk) | `runtime_graph.rs:1090-1094`, 336 constant |
| 2 | Enable the GPU input handoff for the production camera path (`begin_gpu_input`, `exec.rs:589-646`) so the 20 MB host staging + CPU de-interleave leaves the queue | Medium-high: removes ~20 MB/frame upload and 13-82 ms upload phase; also frees queue slots | Low-medium (already implemented; `gpu_input=0` here because the fake camera has no AHB) | upload 20.11 MB, `gpu_input=0`, `worker.rs:1338-1452` |
| 3 | Stage the frame as u16/i16 instead of i32 (or feed the AHB mapping directly) | Medium: halves the 20 MB upload to ~10 MB | Medium (graph input dtype changes many blocks) | `exec.rs:858-892` |
| 4 | Move the AHB pack's full `device.poll(wait)` off the critical path (use a release fence / present the image in the same submission) | Medium: removes an 80-130 ms serialized drain per frame | Medium (AHB ownership/fence correctness) | `ahb_image.rs:390-397`, log 603-606 |
| 5 | Warm up kernels at pipeline build (`warm_up` is wired but was not called) | Medium on first frames only: removes the 763 ms fwd / 1705 ms frame-0 spike | Low | no "warm-up done" line; `engine.rs:435-445` |
| 6 | Rectifier cadence/decoupling: use the existing `SOFTISP_BURN_RECTIFIER_STRIDE` (default 1) or a separate queue; its readback currently adds 90-320 ms of queue latency per frame | Medium: less queue interference and fewer sync points | Low (knob already exists) | `engine.rs:106-112`, `model.rs:140-159` |
| 7 | Reduce per-frame host churn: reuse the `Inputs` clone and `TensorData` allocations (memoize by value identity), avoid re-cloning `IspParams` | Low-medium: CPU only, hidden under queue waits now | Low | `exec.rs:233`, `runtime_graph.rs:1063-1079`, `engine.rs:902-906` |
| 8 | Tune `CUBECL_WGPU_MAX_TASKS` (default 32) / submission depth | Low-medium, needs device A/B | Low (env) | `runtime.rs:355-377`, `stream.rs:1203` |
| 9 | Drop the telemetry drain probe from production measurement or report it separately | Measurement quality, not fps | Low | `engine.rs:937-949` |

Highest value per risk: **#2, #5, #6** first (cheap, already implemented), then
**#4**, and treat **#1** as the real architectural win.

## 5. What to measure next

| question | how | existing telemetry |
|---|---|---|
| Is forward CPU- or wait-bound? | A/B `CUBECL_WGPU_MAX_TASKS` (32 vs 128) and one-worker vs two-worker runs; if fwd tracks queue depth, it is wait-bound | fwd/wait/drain split already logged |
| How much of fwd is implicit `device.poll`? | Add a bracket around `SubmissionLoad::regulate`'s wait and the `MAX_PENDING_WRITES` wait, feed `note_wait` | `telemetry.rs` wait/sync hooks exist; the cubecl side needs one counter |
| Which kernels cost the GPU time? | CubeCL per-op GPU timestamps (`TimingMethod`/profiling path in `vendor/cubecl-wgpu/src/compute/stream.rs:534-639`), aggregated per op name | dispatches is only an op-count upper bound (`telemetry.rs:47-49`) |
| Is the frame upload the input bottleneck? | Run with the GPU input handoff forced on a real camera; compare `upload_ms` and `upload_bytes` | `upload_bytes`, `gpu_input` flag |
| Does the rectifier interfere? | `SOFTISP_BURN_RECTIFIER_STRIDE=2/4` or rectifier off; compare fwd distribution and rect_ms | rect_ms, wait_ms |
| How much does the telemetry itself cost? | Same run with `SOFTISP_VK_TIMING` off: compare `frame took` fps | frame-took lines |
| Is decode's wait the frame drain? | Add a timestamp split in `write_display` around submit vs poll | display_ms currently 0 on the AHB path (the wait is inside decode, not `note_display`) |

## 6. Caveats

* `dispatches` is a static upper bound (lowered op count), not a measured kernel
  count; `fwd_ms` is a submit proxy (forward wall + flush), not GPU time.
* `wait_ms` double-counts wall time across threads: `rect_ms` is measured on
  the rectifier thread and can overlap the worker's forward wall, so it must
  never be added to `fwd_ms`.
* The log's `capture` line prints the *output* extent (970x1296) next to raw
  stats, which looks like a capture size; the pipeline and staged frame are
  2592x1940 (`preview.rs:559`, `preview.rs:590-605`, upload math above).
* Only one device and one driver build are represented; the Adreno 642L splits
  are not necessarily portable to another GPU.
