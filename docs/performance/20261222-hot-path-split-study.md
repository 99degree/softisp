# Hot-path split study — what is still per-frame on the Burn wgpu path

Read-only analysis of `master` (repo `/data/data/com.termux/files/home/softisp`).
No builds, tests or code changes. Evidence is file:line in the current tree plus the
latest Burn run segment of `.tmp/softisp-app.log` (05:07:14–05:07:31, 2026-12-22,
`FUSED`, `dispatches≈290`, two ISP workers, engines tagged `engine=0/1`).

Builds on, and does not repeat:
`docs/performance/20261222-burn-forward-cost-study.md` (forward = replay wall),
`.tmp/critical-path-buffer-prep-audit.md` (alloc/clone inventory),
`.tmp/tensor-zero-copy-audit.md` (per-engine ZC matrix),
`.tmp/rotation-zero-copy-design.md` (rotation in the AHB pack),
`docs/performance/BURN_PERF_OPT_PLAN.md` §3 (ranked backlog).

---

## 0. TL;DR

* The CPU-side work of one frame is now small: upload ~16–27 ms + replay floor
  ~22 ms (`min fwd_ms = 22.3`, exactly 290 ops × the ~0.08 ms/op interpreter
  floor of the forward study) + pack CPU ~2 ms + rectifier features ~1 ms.
  **Everything above that is GPU execution or queue wait.**
* `decode` is a **near-constant ~180 ms full-device drain** (175–202 ms in every
  sampled `burn phases` line, independent of `forward` 18–189 ms). It is the
  `device.poll(wait_indefinitely)` at the end of the AHB pack
  (`cam-rust/cam-burn/src/ahb_image.rs:390-397`), i.e. it mostly waits for the
  **peer worker's** forward, not for its own 1-triangle pack. It is invisible to
  the timing columns (`display_ms` is 0 on this path).
* The two workers run on **one wgpu device/queue** (shared `WGPU_SETUP`,
  `cam-rust/cam-burn/src/engine.rs:384-400`) with **per-thread cubecl streams**
  (default stream policy `per-thread`, `cubecl-runtime-0.11.4/src/config/streaming.rs:22-45`).
  The wait is therefore a conserved quantity that migrates between `fwd`
  (implicit cubecl submission waits), `decode` (pack poll), `drain` (telemetry
  probe) and `rect` (rectifier readback). This run: `wait` sum 14 753 ms =
  rect 9 607 (65%) + drain 4 875 (33%) + display 270 (2%); `corr(fwd,wait)=0.16`,
  `corr(fwd,drain)=−0.42`, `corr(wait,rect)=0.69`.
* GPU utilisation is roughly 70–75% (2 workers × ~180 ms GPU work per ~480 ms
  worker period). The remaining ~25% are bubbles at the serialized drain points.
* Ranked by saving×risk, the best moves are: (1) use the already-implemented GPU
  input handoff on the real camera, (2) scope the pack wait to this frame's
  submission *and/or* defer it to a waiter thread, (3) rectifier stride/CPU
  backend, (4) ring the output AHB slots so presenter-lease frames stop falling
  back to the 5 MB host decode (9 of 87 timing lines here), (5) cut GPU work
  (dispatch/fusion), which is the only lever that shrinks the conserved wait
  rather than moving it.

---

## 1. Evidence base

`.tmp/softisp-app.log`, latest burn segment, 87 `burn_wgpu timing` lines from
05:07:14.252 to 05:07:31.440 (both engines). All values ms; "steady" excludes
the first 4 lines.

| column | min | median | mean | max |
|---|---|---|---|---|
| fwd | 22.3 | 186.7 | 187.0 | 383.3 |
| wait | 3.6 | 174.1 | 169.6 | 467.7 |
| drain | 0.1 | 1.1 | 56.0 | 188.3 |
| rect | 3.1 | 114.7 | 110.4 | 358.3 |
| stats | 0.0 | 1.2 | 3.6 | 95.7 |
| display | 0.0 | 0.0 | 3.1 | 162.3 |

`readback_bytes` distribution: 48 × 472 B, 17 × 864 B, 13 × 80 B (stats-only,
zero-copy output working) and **9 × ~5.03 MB** (host-decode fallback:
5 028 480 B display + stats). `upload_bytes` = 20 115 232 B on every line;
`dispatches≈290`, `sync_points` 2–4, `gpu_input=0`, `gpu_display=0`.

Cadence: consecutive lines of the same engine are ~480–500 ms apart
(e.g. engine 0 at 14 844 → 15 806 ms = 481 ms/frame); `render_once` reports
~41 presented frames per ~11 s ⇒ **~4 fps aggregate, ~2 fps per worker** at
2592×1940. `frame took` is only logged above the 500 ms budget
(`anw/src/app/mod.rs:64`, `anw/src/app/preview.rs:791`), and only 4 lines crossed
it: 558.7 ms (capture 31.4 / stage 1.6 / prepare 2.6 / inference 518.1) and
535.7 ms (capture 31.0 / stage 1.0 / prepare 0.2 / inference 503.4).

---

## 2. Stage split of one frame

`BurnEngine::process_frame` (`cam-rust/cam-burn/src/engine.rs:867-1087`) →
`pipeline.run` (`cam-rust/cam-burn/src/pipeline/exec.rs:205-466`).

| ms bucket (this run) | what it contains | code |
|---|---|---|
| **upload 16–27** (13.5–97.9 early) | `context()` (controller lock + param copies + log formatting), `self.inputs.clone()`, `apply_runtime_inputs` (per-param `Vec` rebuilds incl. gain map), `frame_tensor`: 20 MB anonymous mmap, per-pixel RAW16 de-interleave into `[1,2,H,W/2]` i32, `Tensor::from_data` (one 20 MB queue write) | `exec.rs:231-244`, `:783-893` (de-interleave `:858-878`, upload `:879-892`), `pipeline/runtime.rs:104-299`, `cam-types/src/mmap_buffer.rs:105-145` |
| **forward 18–189** (median 187) | bind 27-ish graph inputs (memoized: only changed params re-upload), then replay 290 lowered ops. Contains cubecl's implicit waits: submit every 32 tasks and `device.poll(Wait)` after 512 submitted tasks; a `Wait` after 64 pending `write_buffer`s | `exec.rs:245-458`, `pipeline/runtime_graph.rs:1068-1122`, `vendor/cubecl-wgpu/src/compute/stream.rs:850-857`, `:879-911`, `:1171-1226`, `:815-847` |
| **decode ~180 (175–202)** | `rgb` reshape to NCHW, AHB texture lookup, bind-group + dims write, one fullscreen-triangle render pass, `queue.submit`, then `device.poll(wait_indefinitely)`. On fallback frames: `pack_display_words` (~12 extra dispatches) + 5 MB readback + rotate mmap + pack | `exec.rs:459-465`, `:895-1023` (image path `:924-981`), `ahb_image.rs:312-398` (submit `:390`, poll `:394-397`), `pipeline/decode.rs:108-180` |
| **wait / drain 0–188** | `wait_ms` = rect + display + drain (+ unattributed). `drain_ms` is the telemetry-only end-of-frame `device.poll(wait_indefinitely)`; it is 0 exactly when the pack poll already drained the queue | `engine.rs:938-950`, `telemetry.rs:118-190` |
| **rect 3–358 (median 115)** | rectifier worker thread: 2 tiny uploads, its own stream's dispatches, then a 4-output `Tensor::cat` + `into_data()` of 20 f32. The wall is the queue wait, not the 80 B payload | `engine.rs:483-612`, `:1191-1226`, `cam-burn/src/model.rs:80-167` (`into_data` `:140`, `note_rect` `:159`) |
| **stats 0–96 (median 1.2)** | deferred readback on a detached thread: `Tensor::cat` of the 5 stats tensors, `into_data`, parse. Consumed one frame later at the next frame start | `exec.rs:1034-1086`, `:492-507`, `engine.rs:886-892` |

Note the `burn phases` samples: `upload 16.2 + forward 18.2 + decode 188.4`,
`upload 18.6 + forward 26.3 + decode 187.4`,
`upload 26.5 + forward 189.2 + decode 179.6`. Decode does not shrink when forward
shrinks; it is the peer's queue.

---

## 3. What is on the critical path, and is it CPU, GPU or queue-wait?

Three resources, not two:

1. **CPU (worker threads).** ~45 ms/frame: de-interleave + param churn + replay
   (`upload` + `min fwd`). The stats `cat`/thread-spawn and controller update add
   a few ms. This is the only part that is genuinely "work" on the worker.
2. **GPU execution.** Unknown per kernel (no GPU timestamps in telemetry), but
   bounded by the constant ~180 ms pack-poll and by drain. Two workers
   × ~180 ms per ~480 ms period ⇒ ~70–75% busy.
3. **Queue wait.** The rest. All of `wait_ms`, most of `fwd`, and effectively all
   of `decode` (the poll) is one worker waiting for GPU work that is either its
   own or the peer's.

Cross-worker correlation: the columns alternate. A line with `fwd=22–40` usually
carries `drain=100–180` (e.g. `fwd 24.98 / drain 171.4`, `fwd 22.26 / drain 103.3`,
`fwd 27.6 / drain 98.7`), and a line with `fwd=180–360` carries `drain≈0`
(e.g. `fwd 296.8 / drain 0.07`, `fwd 356.6 / drain 0.09`). That is the ping-pong:
whichever worker reaches a drain first absorbs the wait; the other absorbs it
inside its dispatch calls. Per-engine medians are now symmetric
(engine 0 fwd 187.0 / wait 174.6; engine 1 fwd 185.5 / wait 173.9), so this is
scheduling, not different work (same 290 ops, same shapes).

**Which is limit?** With ~73% GPU busy and a conserved wait, the throughput limit
is GPU work, and the bubbles are the serialization. Both matter:

* shrinking GPU work (dispatches, bytes, stats blocks) lowers the wait floor;
* removing the full-queue polls lets the two workers overlap and the CPU run
  ahead, recovering bubbles.

Splitting a wait off the worker only helps if a bubble exists; that must be
A/B-measured, not assumed.

---

## 4. Ranked candidates

Score = saving(1–5) / risk(1–5), judgment-based. Absolute saving is noted where it
differs from the score.

### 4.1 Use the GPU input handoff on the production camera (score 3.0)

* **Already implemented.** `BurnPipeline::begin_gpu_input` (`exec.rs:589-646`)
  + the wgpu compute fill from the camera AHB (`anw/src/pipeline_runner/worker.rs:1338-1452`).
  This run has `gpu_input=0` only because the fake camera has no AHB.
* **Mechanism:** removes the 20 MB i32 staging, the per-pixel de-interleave and
  the queue write (upload 16–27 ms), and frees queue bandwidth/slots.
* **Measure:** `upload_bytes` (drops from 20.1 MB to ~1.3 kB), `gpu_input` flag,
  `upload` column, `fwd_ms`.
* **Risk:** low (landed code); needs a real-camera device A/B.
* **Status:** covered (landed; ROADMAP `docs/overview/ROADMAP.md:3180` and
  `BURN_PERF_OPT_PLAN.md` #11). Not new.

### 4.2 Scope the pack wait, then defer it (score 2.0 for the scoped wait, 1.5 for the waiter thread)

* **Scoped wait (low risk):** `queue.submit` returns a `SubmissionIndex`
  (`ahb_image.rs:390`); poll `Wait{submission_index: Some(index)}` instead of
  `wait_indefinitely` (`:394-397`). Stops waiting for the peer's *later*
  submissions. Does not remove the wait for own work.
* **Deferred waiter (medium risk):** split `pack` into submit and wait; a
  waiter thread holds the AHB lease, `keep_alive` tensor and the pack source,
  polls, then calls `wgpu_present::submit` (`anw/src/wgpu_present.rs:1271-1319`).
  The worker returns immediately and starts the next frame's upload/forward; the
  GPU queue order is unchanged. No fence ABI change.
* **Fence handoff (higher risk, bigger win):** export a completion fence and
  pass it as the AHB acquire fence. The FFI slot already exists:
  `ASurfaceTransaction_setBuffer(txn, control, ahb, acquire_fence_fd, …)`
  (`anw/src/ahb_display.rs:34-39`, `:53-60`) and the code passes `-1` today
  (`:352-367`). `queue.on_submitted_work_done` (already used by cubecl,
  `stream.rs:905-907`) can signal a sw_sync fence. Then neither worker nor
  presenter has to wait.
* **Mechanism:** removes the ~180 ms serialized drain per frame and the
  cross-worker coupling; upper bound ≈ the ~25% idle → ~1.35× throughput if the
  bubbles close; definite latency win.
* **Measure:** `decode` in `burn phases` (should drop toward ~2–5 ms), `drain_ms`,
  `wait_ms`, frame period; add a sync point around the pack (see §6).
* **Risk:** medium (lease/keep-alive lifetime, presenter ordering, AHB release
  callback). The fence variant is medium-high.
* **Status:** partly covered as a principle (`BURN_PERF_OPT_PLAN.md` #1/#9
  fence lifecycle; ROADMAP pre-prepare buffers `:3172`), but the pack poll as a
  *peer-forward wait* and the three-step split path are new.

### 4.3 Rectifier: stride knob, then off the shared queue (score 2.0 for stride, 1.5 for CPU backend)

* **Stride (zero code):** `SOFTISP_BURN_RECTIFIER_STRIDE` (`engine.rs:105-112`,
  `:414-416`, default 1). It removes 100% of rectifier readback waits on 3 of 4
  frames at stride 4. Cost: 3A reacts to a staler neural hint; gatekeepers still
  run every frame (`:571-611`).
* **CPU backend (medium):** the rectifier is a tiny MLP (52+256 inputs → 20
  outputs). Running it on the CPU backend (`NdArray`) would remove its stream,
  dispatches and full-queue readback from the shared wgpu queue entirely; the
  worker just reads a cached result. Files: `engine.rs:1191-1226` (thread spawn),
  `model.rs:80-167`. Measure: `rect_ms` (should vanish from the wgpu lines),
  `wait_ms`, `sync_points`. Risk: parity (must match the wgpu output within the
  existing gatekeeper) and a few ms of CPU.
* **Status:** stride covered (`BURN_PERF_OPT_PLAN.md` #2); CPU backend is new.

### 4.4 Ring the output AHB slots and deepen the presenter (score 1.5)

* **Evidence:** 9 of 87 frames fell back to the host decode because
  `output AHB still leased by the presenter` (log lines 1818, 1841, 1943, 1956,
  2014, 2020 …), each with `readback_bytes≈5.03 MB` and the extra pack dispatches.
  Root cause: one slot per worker (`WorkerState.ahb_slot`, single
  `Option<AhbOutputSlot>`; `worker.rs:223-257`, `:1532-1559`, `:1560-1564`) and a
  presenter channel of depth 1 (`anw/src/wgpu_present.rs:1288-1318`).
* **Mechanism:** 2 slots per worker, alternating; the presenter accepts a job per
  slot (channel depth ≥2 or per-slot channel) and releases each via its lease
  callback (`anw/src/ahb_output.rs`, `PfnBufferRelease`). Filled slot A can be
  presented while slot B is filled.
* **Measure:** count of `still leased` lines (should go to 0 in steady state),
  `readback_bytes` (no 5 MB entries), `display_ms`, frame period.
* **Risk:** medium (memory +5 MB/slot/worker, lease/generation bookkeeping; the
  `AhbOutputSlot` generation is currently hard-coded 0, a latent issue noted in
  the landed review).
* **Status:** the same idea appears for tract (`ROADMAP.md:1362` item 7,
  "double-buffer the output AHB") and as the generic pre-prepare entry
  (`ROADMAP.md:3172`), but not as a burn output ring; the fallback rate is new
  evidence.

### 4.5 Cut GPU work: dispatch fusion / prune when stats are skipped (score 1.25, highest absolute saving)

* **Evidence:** 290 lowered ops/frame (`runtime_graph.rs:1020-1038`; Burn-IR pass
  landed `0ddf3aa2`, `ROADMAP.md:3180`). At 5 MP and ~73% GPU busy this is the
  only lever that lowers the floor rather than moving wait.
* **Mechanisms:** fuse elementwise chains (mul/clamp/floor/cast/slice/shift in
  `pack_display_words`, `decode.rs:108-128`, is a micro-example of ~12 dispatches
  that could be one fused op); avoid materializing intermediates at the block
  ONNX emission level; don't compute stats blocks on frames whose stats readback
  is skipped (`exec.rs:1030-1033` says the graph still computes them) — the
  `FUSED_NO_STATS` profile exists but Burn refuses non-canonical shapes
  (`ROADMAP.md:3189`).
* **Measure:** `dispatches`, `fwd_ms`, frame period; GPU timestamps are needed to
  rank kernels (§6).
* **Risk:** high (graph/parity, golden checksums).
* **Status:** partly covered (Burn-IR optimization landed); deeper fusion and
  stats pruning are in flight / new.

### 4.6 Parameter-upload batching (score 1.0)

* **Evidence:** the FUSED arm binds ~26 param tensors plus the frame
  (`exec.rs:397-451`); each *changed* param is a separate `queue.write_buffer`
  (`runtime_graph.rs:1100-1113`). cubecl forces a full `device.poll(Wait)` after
  64 pending writes (`stream.rs:815-847`), i.e. roughly every 2–3 frames per
  stream, inside `forward`. Controller-driven tone/CCM/WB/exposure change nearly
  every frame, so most of the ~26 are re-written.
* **Mechanism:** pack all per-frame scalars into one (or two) uniform buffers
  and bind offsets/views, or raise `MAX_PENDING_WRITES` (vendored constant).
  Fewer writes ⇒ fewer forced drains; also fewer `spec_data` allocations.
* **Measure:** `sync_points`, `fwd_ms` distribution, `upload_bytes` must stay
  exact (`note_upload` counts only real uploads, `runtime_graph.rs:1101-1106`).
* **Risk:** medium (graph input plumbing / bind offsets; the constant bump is
  low risk but affects all cubecl users in the workspace).
* **Status:** new (buffer-prep audit covers the alloc churn, not the write-count
  drain).

### 4.7 Reuse the 20 MB staging mapping (score 1.0)

* **Evidence:** `MmapVec::<i32>::zeroed(...)` per frame (`exec.rs:859`, `:844`),
  then `into_bytes` hands ownership to burn (`:879-882`). The upload copies the
  data before `from_data` returns (`stream.rs:783-813`), so the mapping can be
  reused once the call returns.
* **Mechanism:** keep a persistent staging `MmapVec<i32>` in the pipeline (interior
  mutability) sized to the frame; refill in place. Saves an mmap + 20 MB page-fault
  pass per frame.
* **Measure:** `upload` column; `min fwd`.
* **Risk:** low (shape-change invalidation; ownership is already copy-then-drop).
* **Status:** recommended in `.tmp/critical-path-buffer-prep-audit.md` §4; not
  landed.

### 4.8 Skip the stats readback on engine B and move `cat` off the worker (score 1.0)

* **Evidence:** engine B is built with `set_stats_enabled(false)`
  (`anw/src/app/preview.rs:300`) and `update_controller` no-ops (`engine.rs:740-743`),
  yet `decode` still builds the stats `cat` and spawns the readback thread
  (`exec.rs:1034-1086`); the 472/864 B readback appears on both engines.
* **Mechanism:** pass `stats_enabled` into the pipeline (or set stats stride to
  `usize::MAX` on B) so B skips `cat`+spawn; move the `cat` to the reader thread
  by sending the parts. Saves one sync point and a few ms per B frame.
* **Measure:** `sync_points` on B lines, `stats_ms`.
* **Risk:** low.
* **Status:** new.

### 4.9 u16/i16 staging (score 0.67)

* **Evidence:** the staged tensor is i32 (`Tensor<4, Int>`), 2× the RAW16 frame
  (`exec.rs:858-892`; upload math in the forward study §3).
* **Mechanism:** feed i16/u16 (or the packed verbatim form LITE already uses,
  `exec.rs:843-857`) so the upload halves to ~10 MB. Needs the unpack block and
  every consuming op to accept the narrower dtype.
* **Measure:** `upload_bytes` (halves), `upload` column.
* **Risk:** medium-high (graph dtype change across blocks; golden parity).
* **Status:** covered as an idea (`BURN_PERF_OPT_PLAN.md` #7 / forward study #3).

### 4.10 Warm-up by default (score 1.0, startup only)

* **Evidence:** `burn_warm_up=-` in this run; `warm_up` is wired
  (`anw/src/runtime_config.rs:74-76`, `preview.rs:290-292`,
  `engine.rs:436-446`) but not called, so frame 0 costs 1.6–1.8 s.
* **Mechanism/measure:** enable the flag (or default it) and compare the first
  `frame took` / `burn: frame 0 done in` lines.
* **Risk:** low. **Status:** covered (forward study #5).

### 4.11 cubecl submission tuning (score 1.0, needs A/B)

* **Evidence:** `tasks_max` default 32 via `CUBECL_WGPU_MAX_TASKS`
  (`vendor/cubecl-wgpu/src/runtime.rs:355-377`); the throttle `MAX_TOTAL_TASKS = 512`
  is a hard-coded const (`stream.rs:1203`), not tunable. With 290 ops/stream the
  512-task wait fires roughly once per frame per stream.
* **Mechanism:** A/B `CUBECL_WGPU_MAX_TASKS` 32/64/128; make `MAX_TOTAL_TASKS`
  configurable to trade latency for CPU run-ahead.
* **Measure:** `fwd_ms`, `wait_ms`, frame period, fps.
* **Risk:** low (env) / medium (vendored const).

---

## 5. Coverage map

| item | status |
|---|---|
| zero-copy output AHB (image render, rotation in shader) | LANDED `9ad00523` |
| Burn-IR optimization 336→290 | LANDED `0ddf3aa2` |
| memoized param uploads, interpreter host cuts | LANDED `25a00796`+`ac7ed002` |
| GPU input handoff (fill from AHB) | LANDED, needs real-camera A/B |
| rectifier background thread + stride knob | LANDED thread, stride default 1 |
| stats readback on a reader thread, deferred consume | LANDED |
| telemetry phase-1 (this log's columns) | LANDED |
| metadata via persistent mapped readback buffer | PENDING (`ROADMAP.md:3179`) |
| pre-prepare next-frame buffers | PENDING (`ROADMAP.md:3172`) |
| burn perf follow-up (rect + forward targets) | PENDING (`ROADMAP.md:3180`) |
| **pack poll split (scoped wait / waiter thread / fence)** | **new** |
| **output AHB ring + presenter depth for burn** | **new evidence; generic idea pending** |
| **param-upload batching vs the 64-write drain** | **new** |
| **rectifier on the CPU backend** | **new** |
| **stats skip on engine B, `cat` off worker** | **new** |
| **staging mapping reuse** | **recommended in buffer-prep audit, not landed** |
| **`MAX_TOTAL_TASKS` tunable** | **new** |

---

## 6. Measurement gaps to close first

The log cannot separate GPU execution from queue wait, which caps how well any of
the above can be predicted:

1. **The pack poll is not a sync point.** `ahb_image.rs:390-397` has no
   `note_*` call, so the ~180 ms lands in `decode` only. Add `note_wait`/`note_sync`
   (or a `note_pack`) so `wait_ms` stops under-reporting the biggest drain.
2. **No GPU timestamps.** `dispatches` is an op-count upper bound
   (`telemetry.rs:395-406`). The cubecl profiling path
   (`vendor/cubecl-wgpu/src/compute/stream.rs:534-639`) can give per-kernel GPU
   time; aggregating per op name would rank fusion targets instead of guessing.
3. **`fwd` hides the cubecl waits.** Bracket `SubmissionLoad::regulate`'s poll
   and the `MAX_PENDING_WRITES` poll into `note_wait` to prove how much of forward
   is submission back-pressure.
4. **Per-worker A/B.** Run with one worker vs two to measure the ping-pong
   penalty directly; the conserved-wait argument predicts ~2× the single-worker
   frame period only if the GPU is saturated.

---

## 7. Caveats

* `wait_ms` double-counts across threads: `rect_ms` runs on the rectifier thread
  and overlaps the worker's forward wall; it must never be added to `fwd_ms`.
* `drain_ms` is a telemetry observer effect (an extra full poll), not production
  latency; `decode` is real but includes the pack's own (small) GPU work.
* `dispatches≈290` is a static bound, not a measured kernel count; some lowered
  ops are metadata-only.
* The `burn phases` decode samples are 11 lines from alternating engines; the
  "constant ~180 ms" is a strong but small-sample signature.
* GPU utilisation (~73%) is derived from the constant decode wait, not measured
  GPU busy time; treat it as an estimate until §6.2 lands.
* One device (Adreno 642L), one driver build.
