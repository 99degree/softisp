# Real-time pipeline redesign - implementation plan

**Status:** implementation plan (design + staging only). Read-only w.r.t. code: no `cargo`, no code
changes in this study.
**Date:** 2026-12-24
**Branch / worktree:** `agent-rt-redesign` in
`/data/data/com.termux/files/home/worktree/todo-rt-redesign`, based on `origin/master 527472db`.
**Inputs:**
`docs/architecture/20261223-realtime-pipeline-redesign.md` (the RFC),
`docs/overview/ROADMAP.md` (the real-time entry `:3307`, the present-chain analysis `:3304`, the Burn-IR
landing `:3191`, the hot-path landing `:3195`),
`docs/performance/20261222-hot-path-split-study.md`,
`docs/performance/20261222-gpu-busy-vs-cpu-wait.md`,
`docs/performance/20261223-burn-tiled-execution-design.md`,
`docs/performance/20261223-burn-fusion-enable.md`, and arXiv 2611.05008
("Learned Smartphone ISP on Mobile GPUs: Mobile AI 2026 Challenge Report").

---

## 0. TL;DR

* **Measured now.** Offscreen Burn LITE 4K->FHD is **~38 ms/frame (~26 fps)**: forward ~30.7 ms +
  decode ~5.6 ms. The in-app preview (FUSED, 2592x1940 capture -> 600x800 output, two workers) is
  **~500 ms/frame** (~2 fps per worker, ~4 fps aggregate).
* The in-app frame is **not CPU-compute-bound** (~45 ms, ~9%) and **not pixel-bound**: ~86% of the wall
  is the CPU blocked on GPU completion in a deep, in-order wgpu queue shared by two workers, drained
  2-4 times per frame by waits that queue behind the peer's work.
* **The per-megapixel budget applies to the processed frame, not the output.** The capture is
  2592x1940 = **5.03 MP** - the same class as the paper's 5 MP - whatever the 0.48 MP preview size.
  At 20 ms/MP that is **~101 ms**, not ~10 ms. The RFC's "~10 ms/frame" (20 ms/MP x 0.48 MP) and the
  ROADMAP's "~10x smaller" both conflate output with processed pixels and should not be used to size
  a learned ISP; ~10 ms is only the budget of a stage that runs at the preview itself.
* **Order of work.** First **A2** (remove every full-queue sync from the worker path; take the
  rectifier off the shared queue), then **A1** (ring the Burn output AHB, move the pack wait off the
  worker), then **A3** (cut GPU work: tail downscale, stats prune, param batching, per-op ranking),
  then **A4** (settle the profile/quality point with LITE vs FUSED). Track B starts with the budget
  (**B1**) and the hybrid learned tail (**B4**), not a full RAW->RGB replacement.
* **Expected** (estimates, not measurements; not additive): 500 ms -> ~250-400 ms after A2,
  -> ~150-250 ms after A1/A3, then quality-limited. 30 fps (33 ms) needs the A3/A4 class of work;
  the paper-aligned ~100 ms budget is reachable in stages.

---

## 1. Measured state

### 1.1 Numbers and where they come from

| quantity | value | source | caveat |
|---|---|---|---|
| Offscreen Burn LITE 4K->FHD, steady | **~38 ms/frame** (~26 fps), forward ~30.7 + decode ~5.6 ms | parent session measurement on HEAD, 2026-12-24 | needs one confirming run with the exact long-bench command; an earlier 2026-12-23 study recorded ~330 ms/frame for the same bench in a different optimization state - the two must be compared in one run (A0) |
| Offscreen per processed MP | **~4.6 ms/MP** (8.29 MP input) | derived (38 / 8.29) | linear scaling assumed |
| Offscreen per output MP | ~18 ms/MP (2.07 MP FHD) | derived | output framing is not used for the budget |
| In-app preview, FUSED, 2 workers | **~500 ms/frame**, ~4 fps aggregate | ROADMAP `:3191` + hot-path study | predates fusion, the scoped waits, the C3 presenter deletion, warm-up default and staging reuse |
| CPU compute on the worker | **~45 ms/frame (8-9%)** | gpu-busy study §0/§3.1 | one device, one driver |
| CPU blocked on GPU completion | **~460 ms/frame (86%)** | gpu-busy study §0 | |
| capture + present + misc | ~31-36 ms (6%) | gpu-busy study §0 | capture 31 ms is the camera mutex + dequeue + copy |
| Presenter `copy_wait` | **~180-200 ms** | ROADMAP `:3304` present trace | historical: the swapchain presenter it measured was deleted in C3 (`24947d98`, in HEAD) |
| 80-byte rectifier readback | **279-635 ms** vs ~4.5 ms on an empty queue | gpu-busy study §3.2 | direct proof of queue depth |
| Lowered dispatches | **290** (FUSED) vs **61** (LITE bench) | ROADMAP `:3191`, tiled design §2 | static upper bound, not kernel count |
| Paper budget | **20 ms/MP** (5 MP < 100 ms, flagship GPUs) | arXiv 2611.05008 | Adreno 840 / Mali G1-Ultra |

These numbers come from several commits. Nothing below assumes they are directly comparable: **Stage A0
re-baselines them in one session before any A/B is trusted.**

### 1.2 The ~500 ms frame, by call site

One worker frame, Burn wgpu, 2592x1940 capture, 600x800 output (medians from the 2026-12-22 run):

| bucket | ms | what it is | code |
|---|---|---|---|
| capture | ~31 | camera mutex + dequeue + de-stride copy into staging | `anw/src/pipeline_runner/worker.rs:716-761` (camera lock `:750`) |
| upload / params | ~16-27 | controller lock, ~26 param tensors, frame staging (20 MB i32) + one queue write | `cam-rust/cam-burn/src/pipeline/exec.rs:375-388`, `:946-1025` |
| forward replay | ~187 | ~290 lowered ops; cubecl submit every 32, `device.poll(Wait)` after 512 submitted tasks, `Wait` after 64 pending writes | `exec.rs:389-458`, `vendor/cubecl-wgpu/src/compute/stream.rs` |
| pack wait | ~180 | `queue.submit` + poll. Now scoped to the pack submission (`ahb_image.rs:392-411`), but the pack is queued after the whole forward, so the wait still covers this frame's forward tail plus the peer's earlier submissions | `cam-rust/cam-burn/src/ahb_image.rs:392-411` |
| stats readback (thread) | 1.2 median, up to 96 | `Tensor::cat` + `into_data` -> `Stream::sync` on a detached thread | `cam-rust/cam-burn/src/pipeline/exec.rs:1240+`, `cam-rust/cam-burn/src/engine.rs:893` |
| rectifier (thread) | 115 median, 3-358 | tiny MLP on the *same wgpu device*, then an 80 B `into_data` | `cam-rust/cam-burn/src/engine.rs:1204-1230`, `cam-rust/cam-burn/src/model.rs:140` |
| drain probe (telemetry only) | 1 median, up to 188 | end-of-frame `poll(wait_indefinitely)` | `cam-rust/cam-burn/src/engine.rs:937-957` |
| present (Path B) | ~5 | `ASurfaceTransaction_setBuffer` + apply; no GPU blit in HEAD | `cam-rust/cam-engine-common/src/present/android.rs:354-419` |
| output-slot lease wait | part of stage | `wait_ready` on the single output AHB while the compositor still holds it | `anw/src/pipeline_runner/worker.rs:1642-1652`, `anw/src/ahb_output.rs:1008-1070` |

The worker-visible sum is capture 31 + upload ~20 + forward ~187 + pack ~180 + present ~5 = ~423 ms, plus
drain and lease waits to reach ~500 ms. The rectifier and stats threads overlap the worker; their wall
is queue depth, not payload, and must never be added to the worker's.

This bucket table is the 2026-12-22 attribution, taken before the fusion enable, the scoped waits and
the C3 presenter deletion. It is the best evidence of *where* the time goes, not a current baseline:
A0 re-measures it on HEAD before any stage's expected delta is trusted.

### 1.3 Why offscreen is ~38 ms and in-app is ~500 ms

The offscreen bench (`cam-rust/cam-burn/tests/bench_4k_to_fhd.rs`) and the app run the same engine stack,
so the difference is configuration, not arithmetic:

1. **One producer vs two + readbacks.** The bench has one worker stream and nothing else submitting.
   The app runs two Burn engines on one wgpu device/queue
   (`WGPU_SETUP` shared, `cam-rust/cam-burn/src/engine.rs:290-296`) plus the rectifier thread and the
   stats reader, all in-order on one wgpu queue. Any wait on any thread sits behind every earlier
   submission from both workers.
2. **A heavier chain.** The app default is FUSED (`anw/src/app/profile_select.rs:79-104`), 290 lowered
   ops; the bench figure is LITE, 61. Fusion is enabled on Android (`cam-rust/cam-burn/Cargo.toml`),
   and together with the scoped waits it is the plausible reason the offscreen number is tens of ms
   rather than the earlier ~330 - A0 confirms it. FUSED still has substantially more stages (bad
   pixel, LSC, EE, unsharp, histogram, tone stats).
3. **The Burn tail runs at demosaic resolution, not display resolution.** Burn is explicitly excluded
   from the post-CCM downscale (`anw/src/app/preview.rs:217-244`: "Burn scales at presentation"), so the
   RGB tail (tone/EE/bilateral/sharpen/display) runs at 1296x970 instead of the ~600x800 actually shown.
   The chain match in `cam-rust/cam-burn/src/pipeline/kind.rs:210-244` is why: an extra downscale block
   changes the chain ids and `detect_kind` rejects it.
4. **Presenter backpressure and lease depth.** Burn keeps a single output AHB slot
   (`anw/src/pipeline_runner/worker.rs:1058-1062`), so the worker waits for the compositor to release
   the previous buffer every frame; and the capture throttle stops both workers whenever one finished
   frame is waiting (`worker.rs:1007-1023`, `queued > 0`).
5. **The present path changed under the old measurements.** The trace's `import -> submit -> copy_wait
   -> lease_released` belongs to the swapchain presenter that HEAD deleted (C3, `24947d98`). In HEAD the
   AHB goes straight to SurfaceFlinger by `ASurfaceTransaction`, so the ~200 ms GPU blit wait is gone
   from this tree and the remaining present-side wait is the compositor's hold of the buffer. The
   parent's 500 ms figure must be re-measured on HEAD before it is used as the baseline.

### 1.4 Which waits are unavoidable

| wait | unavoidable? | why |
|---|---|---|
| this frame's own GPU execution before present | **yes** | you cannot present pixels before they exist; the lever is less GPU work and overlapping it with the next frame |
| cubecl submission backpressure when the queue is genuinely full | **partly** | a healthy pipeline still needs a bounded queue; the lever is fewer/fatter kernels and a higher pending-write budget |
| compositor hold of a presented buffer | **amortizable** | it is bounded by VSync latency; ring depth N means the worker can be N buffers ahead |
| camera capture cadence (~31 ms) | **yes** | the sensor cadence; it is already overlapped across two workers |
| rectifier / stats readback / drain probe | **no** | background or telemetry; none needs to sync the worker's queue |

---

## 2. Latency budget

Processed pixels are 5.03 MP (2592x1940) regardless of the 600x800 preview. All budgets below are per
*processed* megapixel unless stated.

| target | formula | per frame | per processed MP |
|---|---|---|---|
| 60 fps | 16.7 ms | 16.7 ms | 3.3 ms/MP |
| 30 fps | 33.3 ms | 33.3 ms | 6.6 ms/MP |
| paper (flagship) | 20 ms/MP x 5 MP | 100 ms | 20 ms/MP |
| paper at our capture | 20 ms/MP x 5.03 MP | ~101 ms | 20 ms/MP |
| paper at the preview only | 20 ms/MP x 0.48 MP | ~10 ms | 20 ms/MP |
| our in-app today | measured | ~500 ms | ~99 ms/MP |
| our offscreen LITE | measured | ~38 ms @ 8.29 MP | ~4.6 ms/MP |
| our offscreen LITE, scaled to 5.03 MP | linear estimate | ~23 ms | ~4.6 ms/MP |

Reading: the same silicon already runs the LITE chain **under** the paper's per-MP budget when the
queue is shallow. The in-app 99 ms/MP is ~5x the paper budget and ~21x our own offscreen per-MP. The
gap is the in-app configuration (chain + concurrency + syncs), not the hardware class.

Output-MP framing (500 ms / 0.48 MP = ~1040 ms/MP) is deliberately not used: the work is done at
capture resolution, so output MP flatters every number. The 1.26 MP tail framing (~397 ms/MP) is not
used either: head and demosaic still process 5.03 MP.

The table serves two different tracks. For the **current hand-tuned chain** the per-MP number is a
diagnostic, not a target: ~460 of ~500 ms is CPU blocked on GPU completion, so its budget is
*removing syncs* (A2/A1/A3), not shrinking pixels. For a **learned ISP** the per-MP number is the
sizing rule: a capture-scale model is budgeted against 5.03 MP (~101 ms at the paper's rate), while a
preview-only learned tail (B4) is the cheaper 0.48 MP variant (~10 ms).

**Stage budget for 30 fps** (one frame, end to end): capture/sensor cadence is pipelined across the two
workers (31 ms each, ~32 fps ceiling); the ISP has ~25 ms; present ~2 ms; ~6 ms margin. That is the
target the A3/A4 stages are sized against.

---

## 3. Track A - pipeline / present concurrency and GPU work

Each stage: goal, exact change, files, expected latency, how to measure, acceptance, risk, dependency.
"Device (user-owned)" marks runs only the user can do (no adb; APK install, `am start`, log capture -
AGENTS.md §1.7).

### A0 - Re-baseline the current tree (measurement; no production change)

**Goal:** one comparable table before any A/B.
**Change:** none to code. Run the LITE long bench and the FUSED A/B bench
(`cargo test -p cam-burn --features wgpu --test bench_4k_to_fhd -- --ignored --nocapture`), then an
in-app session with the profile marker (`/sdcard/download/softisp-profile` = `FUSED`, then `LITE`,
then `FUSED_NO_STATS`) and `gpu_ms` telemetry on. A 1-worker vs 2-worker A/B needs a small knob (below)
or a temporary patch.
**Files:** none; results recorded in this doc / ROADMAP by the parent.
**Expected:** re-anchors every number; no latency win by itself.
**Measure:** fps, `fwd_ms`, `gpu_ms`, `wait_ms`, `drain_ms`, `dispatches`, `sync_points`, `upload_bytes`.
**Acceptance:** a table of {LITE, FUSED, FUSED_NO_STATS} x {in-app} plus the offscreen benches, with medians
over >=30 frames, and an explicit note of which numbers moved vs §1.1.
**Risk:** none. **Device (user-owned).** **Depends on:** nothing.

### A1 - Present / lease concurrency (worker ring, pack waiter, presenter depth)

**Goal:** stop the worker from serializing on the present chain.

**A1a - second output AHB slot for the Burn image path.**
*Change:* allow `ring_len = 2` when Burn writes an image slot. The image import cache is keyed by
`(ahb ptr, generation, width, height)` (`cam-rust/cam-burn/src/ahb_image.rs:512-517`), so two slots are
compatible; the single-slot assumptions are the `prepared_output` cache, the `Done.ahb` view built from
`ahb_ring.first()` rather than the leased slot (`anw/src/pipeline_runner/worker.rs:2182-2195`, same
pattern in the MNN arm `:1974-1982`), the hard-coded slot generation noted in the landed review, and the
MNN-oriented comment (`worker.rs:66-74`, `:1058-1062`). Derive the binding per slot when `ring > 1`
(the code already does, `worker.rs:1804-1808`).
*Files:* `anw/src/pipeline_runner/worker.rs`, `anw/src/ahb_output.rs` (generation bookkeeping),
`anw/src/app/preview.rs` (lease ownership of the last frame).
*Expected:* removes the per-frame lease wait (~1 compositor interval, 16-33 ms) and lets frame N's pack
overlap frame N+1's forward.
*Measure:* `still leased` log lines, `wait_ready` in the input-stage line, frame period.
*Acceptance:* `still leased` = 0 in steady state; `wait_ready` <= 5 ms; no leak (slot count x workers x
5 MB accounted).
*Risk:* medium - buffer lifetime; on API < 36 `setBufferWithRelease` is absent and the release callback
fires immediately (`cam-rust/cam-engine-common/src/present/android.rs:393-407`), so ring 2 could overwrite
a displayed buffer. Gate the ring on the release callback being real, or keep depth 1 there.

**A1b - move the pack wait off the worker.**
*Change:* split the AHB pack into submit (engine) and wait (a waiter or the presenter thread holding the
lease and keep-alive tensor), as the hot-path study §4.2 proposes. The worker hands `Done` immediately
after submit and starts the next frame.
*Files:* `cam-rust/cam-burn/src/ahb_image.rs:392-411`, `cam-rust/cam-burn/src/pipeline/exec.rs`
(display decode), `anw/src/pipeline_runner/worker.rs` (handoff), `anw/src/app/preview.rs` (wait before
present).
*Expected:* removes the remaining pack wait (~forward tail + pack, up to ~180 ms in the old trace;
less now that it is scoped) from the worker's critical path.
*Measure:* worker frame period vs `present` wait; `gpu_ms`; fps.
*Acceptance:* worker period drops by the pack wait delta; present still sees a complete image (checksum
or visual).
*Risk:* medium-high - lease/keep-alive lifetime. **Depends on:** A1a.

**A1c - presenter depth and the capture throttle.**
*Change:* allow `queued` up to 2 (one finished frame per worker) instead of stopping at `queued > 0`,
and pass the compositor's release fence through the lease instead of blocking the worker
(`anw/src/ahb_output.rs:425-511`).
*Files:* `anw/src/pipeline_runner/mod.rs:306-327`, `anw/src/pipeline_runner/worker.rs:1007-1023`.
*Expected:* removes the "both workers stop while one frame waits" coupling; +1 frame of latency, higher
throughput. For a live preview, cap at 2 - do not trade latency away blindly.
*Measure:* `capture throttled` lines, `pending_len`, frame period.
*Acceptance:* no camera-reader starvation, period improves, added latency <= 1 frame.
*Risk:* medium (camera `MAX_IMAGES` starvation if too deep).

### A2 - One submission-scoped sync per frame (quality-neutral) - **first code stage**

**Goal:** remove every wait that is not this frame's own GPU work.

* **A2a rectifier off the shared queue.** `RectifierConfig::default()` is already `Device::ndarray()`
  (`cam-rust/cam-burn/src/model.rs:30-38`); `engine.rs` overrides it with the Burn wgpu device
  (`:1200`). Use the CPU device for the 267->20 MLP (or a stride > 1 as the cheap fallback). Expected:
  `rect_ms` 115 -> 3-5 ms, and one full-queue sync per frame disappears. Parity gate: the model output
  must match the wgpu output within the existing gatekeeper tolerance.
* **A2b stats readback cannot queue ahead of the next forward.** Engine B already skips it
  (`set_stats_enabled(false)`); engine A's reader thread still `Stream::sync`s. Consume stats one
  frame late by design (already the case), use stride >= 2, and scope/serialize the readback so it
  cannot sit between the display pack and the next frame's forward. The persistent mapped readback
  buffer (ROADMAP `:3179`) is the structural fix.
* **A2c drain probe.** `engine.rs:937-957` is telemetry only; it must not run in any fps comparison.
  Keep it off by default and note in the log when it is on.
* **A2d cubecl submission tuning.** A/B `CUBECL_WGPU_MAX_TASKS` 32 -> 64/128 and the
  `MAX_TOTAL_TASKS` (512) / `MAX_PENDING_WRITES` (64) constants - fewer forced polls inside forward.
  Files: `vendor/cubecl-wgpu/src/compute/stream.rs`, `vendor/cubecl-wgpu/src/runtime.rs`.

**Files:** `cam-rust/cam-burn/src/engine.rs:1200-1230`, `cam-rust/cam-burn/src/model.rs`,
`cam-rust/cam-burn/src/pipeline/exec.rs` (stats), `vendor/cubecl-wgpu/*`.
**Expected:** -100-250 ms/frame (500 -> ~250-400 est.). The lower bound is what removing the
rectifier sync alone buys; the upper end requires the stats/readback syncs to be a real share of the
worker's blocked time, which A0/A2 must A/B rather than assume. Justification: 460 of 500 ms is blocked
GPU completion; the 80 B readback taking 279-635 ms when the queue is deep vs 4.5 ms empty shows the
waits are queue depth, not transfer; every removed full-queue poll removes a serialization point that
both workers pay.
**Measure:** `sync_points` per frame, `wait_ms`, `rect_ms`, `stats_ms`, frame period, fps; the same
numbers with the drain probe off.
**Acceptance:** `sync_points` <= 2 per frame; `wait_ms` excluding the background threads < 20 ms;
frame period -20-30%; golden/parity tests unchanged; no image change (same checksums on fixed input).
**Risk:** low-medium (rectifier parity, vendor knob). **Depends on:** A0.

### A3 - Cut GPU work per frame (the floor)

**Goal:** lower the GPU work itself - the only lever that shrinks the conserved wait instead of moving it.

* **A3a tail downscale for Burn.** Stop excluding Burn from the post-CCM downscale
  (`anw/src/app/preview.rs:217-244`) by making the chain legal for `detect_kind`
  (`cam-rust/cam-burn/src/pipeline/kind.rs:210-244`) - either accept the downscale block in its
  canonical position or add a canonical kind for it. The tail then runs at display-fit ~600x800
  (0.48 MP) instead of demosaic RGB 1296x970 (1.26 MP). If the tail is ~half of the GPU work, that is
  ~25-35% off `gpu_ms`.
  *Risk:* high - chain matching and generated-model fallback; golden checksums.
* **A3b prune stats on engine B.** The graph still computes the stats subgraph on B even though its
  readback is skipped. A no-stats chain for B (or a stats stride in the graph) removes the work.
  *Risk:* medium.
* **A3c batch parameter uploads.** Pack the ~26 per-frame scalars into one or two uniform buffers
  instead of ~26 `write_buffer`s per stream, which trip cubecl's 64-write drain
  (`cam-rust/cam-burn/src/pipeline/runtime_graph.rs:1504-1509`,
  `cam-rust/cam-burn/src/pipeline/runtime.rs:108` `apply_runtime_inputs`).
  *Risk:* medium (bind offsets).
* **A3d rank and fuse by per-op `gpu_ms`.** `gpu_ms` is landed (`8aa87aa2`); dump per-pass timestamps
  and fuse the hottest runs. Fusion is already enabled on Android, so what remains are the `isp.*`
  custom kernels and the un-fused boundaries.
  *Risk:* high (graph/parity), highest absolute saving.

**Files:** `anw/src/app/preview.rs`, `cam-rust/cam-burn/src/pipeline/kind.rs`,
`cam-rust/cam-isp/src/profile/chain/core.rs:155-221`, `cam-rust/cam-burn/src/pipeline/runtime_graph.rs`,
`cam-rust/cam-burn/src/pipeline/exec.rs`, `cam-rust/cam-isp/src/blocks/*`.
**Expected:** -50-100 ms after A2 (bounded by the remaining GPU share).
**Measure:** `dispatches`, `gpu_ms`, frame period; parity vs `CpuEngine` and the golden checksums.
**Acceptance:** dispatches <= 150, `gpu_ms` -30%, no parity regression.
**Risk:** high. **Depends on:** A2 (clean waits make `gpu_ms` trustworthy).

### A4 - Profile dispatch budget (quality decision)

**Goal:** settle how much of FUSED's stage set is worth its pixels.
**Change:** in-app LITE A/B (zero code), then add stages back one at a time against ms/op, deciding a
"preview profile" (possibly a new profile constant) rather than the all-or-nothing FUSED/LITE choice.
**Files:** marker only; `cam-rust/cam-isp/src/profile/mod.rs` only if a new profile is warranted.
**Expected:** LITE is 61 vs 290 lowered ops; with fusion already collapsing elementwise runs the
realized win may be smaller than 4.75x - measure it, do not assume.
**Measure:** fps + visual quality (the user owns the quality call).
**Acceptance:** the user's quality sign-off at the chosen fps.
**Risk:** image quality. **Device (user-owned)** for the A/B and the quality call. **Depends on:** A0
(and benefits from A2/A3).

---

## 4. Track B - learned ISP and model efficiency (the paper)

### B1 - Budget and KPI (do now, doc-only)

* Correct the frame size: **5.03 MP processed** (2592x1940 capture), not 0.48 MP. The paper's 5 MP
  models (17-242 KB, depthwise/attention, INT8/FP16 on LiteRT) are directly comparable in pixel count:
  at ~20 ms/MP the paper's < 100 ms for 5 MP is **~101 ms for our 5.03 MP** - the same scale.
* The **0.48 MP preview (600x800)** only sets the budget for a learned stage that itself runs at the
  preview: ~10 ms. The post-CCM RGB tail is **1.26 MP (1296x970)** today, ~25 ms at the paper's rate.
* **Two tracks, two budgets.** (a) The current hand-tuned chain is not MP-bound: ~460 of ~500 ms is
  CPU blocked on GPU completion (deep in-order wgpu queue), so its budget is *removing syncs*
  (A2/A1/A3), not shrinking pixels; ~99 ms/MP in-app is a diagnostic, not a target. (b) A learned ISP
  is sized at 5.03 MP for a capture-scale model (paper ceiling ~101 ms) or at 0.48 MP for a
  preview-only tail (~10 ms, B4).
* KPI: ms per processed MP of the whole chain, plus end-to-end frame ms. Targets: 30 fps = 6.6 ms/MP;
  60 fps = 3.3 ms/MP; paper = 20 ms/MP; we are at ~99 in-app and ~4.6 offscreen LITE.
* A learned model's budget is what remains after the fixed head and display: ~10-15 ms of model time in
  a 30 fps frame (the 30 fps target, not the paper ceiling).

### B2 - What of the paper applies to the current hand-tuned chain

| paper lesson | applies now? | where |
|---|---|---|
| tiny depthwise/separable + channel attention | later (learned stage) | B3/B4 |
| INT8/FP16 quantization | **FP16 is unusable on this device** - the Adreno 618 Vulkan 1.1 driver rejects the f16 WGSL and the code auto-falls back to f32 | do not plan around FP16; INT8 only as packed words inside custom shaders |
| op fusion | yes, already landed on Android; continue via A3d | A3 |
| memory-traffic cuts | yes | A3a (tail), GPU input handoff (landed), u16 staging (graph change) |
| per-MP budget as the acceptance metric | yes | B1 |

### B3 - Learned RAW->RGB ISP (option a)

* **Data path exists:** the debug capture can dump RAW and presented frames from the device
  (`SOFTISP_CAPTURE_ON_START`, presented-frame dumps, `anw/src/debug_capture.rs`). Use the current FUSED
  chain as the teacher: paired RAW -> FUSED-RGB from real frames, 1-5k pairs.
* **Model:** a depthwise encoder (3x3 -> 7x7 depthwise -> 3x3 + channel attention) mapping 2592x1940 Bayer
  to 600x800 RGB, exported ONNX from `isp-rectifier/`, run by the Burn runtime graph.
* **Acceptance:** PSNR/SSIM vs FUSED on held-out frames (target set by the user), <= 50 ms per frame on
  device (5.03 MP capture in -> 600x800 out, ~10 ms/MP - better than the paper's 20), Burn-vs-CPU parity
  on the same frames. Device validation is user-owned.
* **Risk:** high - no learned-ISP training today, ONNX pattern fusion, one device. **Depends on:** A3 (a
  fast enough host engine) and B4 (the tail data/model loop).

### B4 - Hybrid learned tail (option c)

* Keep head -> demosaic -> CCM fixed; learn the post-CCM tail (tone/EE/sharpen/denoise) at the display
  resolution (0.48 MP presented; the Burn tail is 1.26 MP today until A3a lands). It is the smallest
  model, has an exact teacher (the current tail), and slots exactly where A3a puts the downscale. This
  is the ~10 ms preview-scale budget variant, not the ~101 ms capture-scale one.
* **Acceptance:** tail quality vs FUSED on held-out frames, <= 10 ms extra, no double WB/CCM (the
  rectifier already owns color). Device validation is user-owned.
* **Risk:** medium. **Depends on:** A3a.

---

## 5. Dependency order and the first move

```
A0 (re-baseline) ──► A2 (sync decoupling) ──► A1 (ring/waiter/depth) ──► A3 (GPU work) ──► A4 (profile)
B1 (budget, now)   ──► B2 (efficiency, with A3) ──► A3a ──► B4 (learned tail) ──► B3 (learned RAW->RGB)
```

**First move: A2.** Justification with the numbers:

1. It attacks the dominant measured bucket: **460 of ~500 ms is CPU blocked on GPU completion**, and
   each frame carries 2-4 sync points that sit behind the peer's queued submissions on one in-order
   wgpu queue.
2. It is provably queue-depth, not payload: an **80-byte readback takes 279-635 ms** when the queue is
   deep and ~4.5 ms when it is empty.
3. It is **quality-neutral** (same graph, same pixels; only where the tiny MLP and the readback run
   changes), so its acceptance is parity plus timing - no user quality decision.
4. It is the **prerequisite for measuring the rest**: A3/A4 A/Bs are confounded while waits migrate
   between workers and threads (the conserved-wait finding).

The LITE in-app A/B (A4's measurement) runs in the same device session because it is free, but it is a
quality decision for the user, not the first code change.

---

## 6. Measurement protocol

**Offscreen (parent runs; proves engine cost):**
`cargo test -p cam-burn --features wgpu --test bench_4k_to_fhd -- --ignored --nocapture` (LITE and the
FUSED/FUSED_NO_STATS A/B). Read `burn_wgpu timing` lines: `fwd_ms`, `gpu_ms`, `wait_ms`, `drain_ms`,
`dispatches`, `sync_points`, `upload_bytes`.

**Device (user-owned; proves the app):** install the APK, `am start`, then read
`/sdcard/download/softisp-app.log` + logcat. Markers change the configuration without a rebuild:
`softisp-profile`, `softisp-engine`, `softisp-burn-rectifier-stride`, `softisp-vk-timing`.

**Rules:** compare only runs from the same commit and the same marker set; report medians over >= 30
frames; exclude the warm-up frame; state whether the drain probe was on; never add `rect_ms`/`stats_ms`
to the worker's `fwd_ms` (they overlap).

---

## 7. Risks and open questions

1. **Quality acceptance is the user's call** (A4/B3/B4) - the plan can produce the numbers, not the sign-off.
2. **No learned-ISP training data** exists; B3/B4 must generate it from the device + the current chain.
3. **FP16 is not usable on this device**; the paper's FP16/INT8 efficiency does not transfer as-is.
4. **One device, one driver** (Adreno 618): every latency number is one sample of hardware.
5. **Golden checksums** pin cam-isp outputs; A3a/A3d will move them and the tests must be updated deliberately.
6. **API < 36** has no compositor release callback; the A1a ring must stay depth 1 there or the worker can
   overwrite a displayed buffer.
7. The ~38 ms offscreen number needs one confirming run at the same command as the ~330 ms historical figure.

---

## 8. Follow-ups for the parent (ROADMAP entries to record)

1. A0 re-baseline matrix (LITE/FUSED/FUSED_NO_STATS in-app + offscreen benches) and a 1-worker knob.
2. A1a Burn output ring (2 slots) gated on a real release callback.
3. A1b pack-wait split (submit in engine, wait in presenter/waiter).
4. A1c presenter depth 2 and release-fence handoff.
5. A2 rectifier on the CPU backend (parity gate), stats readback scoping, cubecl pending-write tuning.
6. A3a Burn tail downscale (detect_kind canonical form) - also the B4 slot.
7. A3b stats prune on engine B; A3c param-upload batching; A3d per-op `gpu_ms` ranking.
8. B1 budget correction (5.03 MP processed, not 0.48 MP) in the RFC/ROADMAP entry.
9. B3/B4 paired RAW<->RGB dataset from the debug capture and a learned-tail prototype.

---

## 9. What this doc does not do

No code changes, no `cargo`, no device runs, no ROADMAP/AGENTS edits (per the task boundary). The
device steps above are user-owned. Deliverable: this document, committed on `agent-rt-redesign`.
