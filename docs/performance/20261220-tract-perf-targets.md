# Tract-engine perf targets — ranked from device telemetry (2026-12-20)

Status: **UNVERIFIED + assumptions** (read-only analysis; no code, no cargo, no
device run). Source data: the stable snapshot
`~/softisp/.agent/briefs/20261220-tract-telemetry-snapshot.txt` (400 lines,
session 2026-12-20 05:39:22.7–05:39:31.3, ~14 frame cycles) and the fuller raw
log `/sdcard/download/softisp-app.log` (current session from ~line 378; the
03:45 FATAL session is ignored). This doc ranks optimization targets; it does
not re-derive the already-recorded zero-copy PENDING work
(`docs/overview/ROADMAP.md` "PENDING … zero-copy I/O, 2026-12-20") and does not
replace the implementation site map
(`docs/performance/20261219-tract-internal-perf-prep.md`, items #3–#8).

Every claim is tagged **VERIFIED** (file:line or snapshot line), **INFERRED**
(reasoned from code + data, not directly observed), or **NEEDS-DEVICE-TEST**.

---

## 1. Method — what the telemetry measures

### 1.1 Session under test (VERIFIED — log lines)

- Engine: `tract` (priority 110), Wgpu plan on **Adreno (TM) 642L** (Vulkan)
  (log:350, :394–396, :534). `libcam_rectifier.so` is **absent** (log:364) —
  there is no neural-controller model in this session; every submit batch
  belongs to the ISP graph or its readbacks.
- Profile **LITE**, camera RAW16 **2592×1940** (log:387–390, :639), graph:
  50 nodes / 11 initializers / 25 graph inputs / 12 outputs (log:489); head
  `NormalizeBlcUnpack32Cfa` (gpu_split, packed INT32 `[1,1,H,W/2]` verbatim,
  log:398); internal chain 1296×970, `rotate` mode 3 → display 970×1296
  (log:401, :413). Frame input `raw_frame` I32 Verbatim (log:538).
- **Two ISP workers** ping-pong on one shared 3A controller (log:639;
  `anw/src/app/preview.rs:182–193` engine A `set_stats_enabled(true)`,
  :208–213 engine B `set_stats_enabled(false)`). Each worker owns one
  `TractEngine` + one Wgpu plan (two "plan ready" lines, log:562, :633) and one
  thread-local `WgpuQueue` (`vendor/tract-wgpu/src/context.rs:120–124`), but
  both submit to the **same global wgpu device** (context.rs:161–164) — the GPU
  is a single serialized resource; `poll_wait` waits on the whole device
  (context.rs:998–1017).
- Telemetry gate: `SOFTISP_VK_TIMING=1` or `/sdcard/download/softisp-vk-timing`
  (`cam-rust/cam-tract/src/engine.rs:1312–1321`, wired at :1340–1342 →
  `tract_wgpu::set_queue_timing(true)`).

### 1.2 Field semantics (VERIFIED — `vendor/tract-wgpu/src/context.rs`)

One timing line = one `flush()` (context.rs:1756–1773) = everything recorded
since the previous flush; accumulators are thread-local (context.rs:57–77) and
reset per line (context.rs:97–104). Emission at context.rs:81–105.

| field | measures | site |
|---|---|---|
| `submit_ms` | ns in command recording + `queue.submit` inside `submit_frame` (uniform write + one compute pass encode + finish + submit) | context.rs:1724–1748 |
| `wait_ms` | ns in the blocking `device.poll(wait_indefinitely())` **inside `flush` only** | context.rs:1759–1767, :998–1017 |
| `dispatches` | compute dispatches recorded (`dispatch_grid`) since last flush | context.rs:1572–1600 |
| `upload_bytes/count` | host→device `count_upload` calls (one per tensor moved to device) | context.rs:1479–1490, :1038–1079 |
| `readback_bytes/count` | device→host `download` lengths — counted **after** the flush logs, so they appear on the *next* line | context.rs:1834–1844 |
| `sync_points` | every `poll_wait` call since last flush, including ones whose time is **not** in `wait_ms` | context.rs:1001–1003 |

Three measurement gaps that matter for attribution (all VERIFIED in code):

1. The `poll_wait` inside `download` after `copy_to_staging` (map-async
   completion) is **not** attributed to `wait_ms` — the code says so explicitly
   (context.rs:1834–1841 comment, :1855).
2. `copy_to_staging` (a separate encoder + submit, context.rs:1775–1802) and
   the `to_vec` host memcpy (context.rs:1804–1813) are timed **nowhere**.
3. `wait_ms` is **not exclusive GPU time**: both workers poll the same device,
   so a flush's wait includes the other worker's queued work (INFERRED from
   wgpu semantics + the data: per-cycle sum of all `wait_ms` ≈ 650 ms exceeds
   the ≈577 ms cycle wall — snapshot §3 arithmetic).

Also verified: the frame budget knob `TRACT_WGPU_FRAME_BUDGET_MB` defaults to
**256 MB** (context.rs:244–250); a 10 MB upload + graph intermediates stay far
below it, so budget-triggered mid-frame submits (context.rs:1604–1618) do not
fire in this session (NEEDS-DEVICE-TEST only to confirm intermediate footprint).
Flush boundaries therefore come from the `DeviceSync` host↔device boundaries
(`tract-gpu-0.23.11/src/sync.rs:36–90`; `rewire_syncs` in
`vendor/tract-wgpu/src/transform.rs`) and the readback `flush`es — not from the
budget. Note: `cam-tract` builds via `into_optimized().into_runnable()`
(engine.rs:874–878) and never calls `WgpuRuntime::prepare_with_options`, so the
"full GPU coverage" marker never fires and ops `WgpuTransform` does not cover
stay CPU ops inside the same plan (engine.rs:1323–1329 comment;
`docs/performance/TELEMETRY_SOUNDNESS_BURN_VS_TRACT.md`).

### 1.3 Snapshot scope

400 lines ≈ 14 frame cycles, 24 `frame took` lines (12 per worker, pairs ~30 ms
apart), 28 instances of each steady-state submit-group signature (= 14 cycles ×
2 workers, ± window-edge/cold-start effects). First two frames are cold start
(945/947 ms wall, 882/852 ms inference — snapshot:28,30) and are **excluded**
from steady-state statistics below.

---

## 2. Per-frame wall budget (VERIFIED — snapshot `frame took` lines)

Steady state (22 frames, cold pair dropped):

| phase | min | med | max |
|---|---:|---:|---:|
| **frame** | 506.5 | **577.5** | 650.3 |
| media_ndk_capture | 15.1 | 32.6 | 58.2 |
| input_stage | 0.0 | 0.0 | 0.0 |
| prepare | 11.8 | 15.1 | 21.7 |
| **inference** | 446.2 | **489.2** | 546.4 |
| post | 8.8 | 12.4 | 17.2 |
| present | 9.8 | 22.1 | 36.1 |

Inference is **~85% of the frame wall** (489/577). Capture/prepare/post/present
are minor (together ~88 ms med). The engine-internal split (prep/run/post,
engine.rs:1087–1112) sits inside the worker's `inference` number; `post` here is
worker-level. The 5 MB display readback + host decode happen in engine-internal
post (`frame_from_output`, engine.rs:1111) yet the whole engine post fits the
8.8–17.2 ms band — the readback's GPU-side wait is already paid by the last
graph flush, and its host cost (copy + map + `to_vec` + BGRA interleave,
engine.rs:1561–1570; context.rs:1845–1857) is a few ms (INFERRED).

---

## 3. GPU submit-group budget (VERIFIED — snapshot; mapping partly INFERRED)

All 14 group signatures, sorted by median `total_ms`. `n` = instances in the
snapshot; steady state is **1 group of each signature per worker per frame**
(≈14 per worker here). "Param bundle" = the graph-input tensors whose sizes
match the upload bytes/chunks exactly (sizes from the plan-ready log, log:538–561).

| dispatches | upload (B/chunks) | readback | n | total_ms min/med/max | mapped segment (confidence) |
|---:|---|---|---:|---|---|
| 28 | 4 / 1 | — | 28 | 60.1 / **109.1** / 133.5 | graph body + stats reduces (INFERRED; composition unknown — §5) |
| 10 | 10,057,068 / 7 | 192 B (n=13) | 13 | 50.9 / 75.7 / 108.7 | **head**: frame ingest + unpack32/blc/normalize/bin at 2592×1940 (VERIFIED bytes) |
| 10 | 10,057,068 / 7 | 5,028,480 B (n=13) | 13 | 51.4 / 53.4 / 115.8 | head, with prev frame's display readback counted in |
| 10 | 10,057,068 / 7 | — (n=2, cold) | 2 | 57.6 / 87.7 / 117.8 | head (cold frames) |
| 2 | 16 / 2 | — | 28 | 68.0 / **74.9** / 138.4 | **display** segment: `scale_255` 4 B + `pack_w` 12 B = 16 B, 2 chunks (VERIFIED arithmetic; stage INFERRED — 68 ms floor is implausible as own work, likely queue contention, §5) |
| 1 | 60 / 2 | — | 28 | 11.0 / 21.4 / 76.3 | **demosaic**: `DemosaicBlock/w` 48 B + `b` 12 B = 60 B, 2 chunks (VERIFIED arithmetic) |
| 1 | 56 / 4 | — | 28 | 11.8 / 16.6 / 70.8 | **CCM**: `CCM_MATRIX` 36 + `CCM_BIAS` 12 + `zero` 4 + `one` 4 = 56 B, 4 chunks (VERIFIED arithmetic) |
| 3 | 24 / 6 | — | 28 | 9.4 / 14.2 / 72.9 | **tone**: contrast/brightness/exposure/zero/one/inv_gamma = 6×4 B, 6 chunks (VERIFIED arithmetic) |
| 3 | 0 / 0 | — | 28 | 11.6 / 14.1 / 77.4 | tail segment, no upload (stats/calibration or sync — INFERRED) |
| 1 | 0 / 0 | — | 28 | 3.7 / 6.2 / 69.2 | tail segment (INFERRED) |
| 2 | 0 / 0 | — | 28 | 0.9 / 3.6 / 70.2 | tail segment; bimodal = idle-queue vs behind-partner's-body (INFERRED) |
| 0 | 0 | 5,028,480 B | 14 | 0.1 / 0.1 / 0.1 | display readback flush (GPU already done — wait ≈ 0) |
| 0 | 0 | 16 B | 14 | 0.0 / 0.0 / 0.0 | `ChannelMeansBlock` stats readback (4×f32; engine A only — §4.3) |
| 0 | 0 | — (n=84) | 84 | 0.0 / 0.1 / 9.4 | misc sync flushes |

Byte arithmetic (VERIFIED): `upload_bytes=10057068` = 10,056,960 + 108, where
10,056,960 = the `raw_frame` tensor I32 `[1,1,1940,1296]` (2592×1940 RAW16,
2 samples packed per INT32 word) — exactly the camera geometry (log:387–390,
:643) — plus ~108 B of head params (exact tensor mix not reconstructable from
the log; the 7 upload calls = 1 frame tensor + 6 small ones). The head batch's
108 B does not decompose cleanly into the logged head params (80 B across 7
tensors) — INFERRED that some head params ride in other batches.
`readback_bytes=5028480` = 970×1296×4 (RGBA display). 16 B = 4×f32
(`ChannelMeans`); 192 B = 48×f32 (zone stats, e.g. 4 planes × 12 zones — shape
INFERRED).

Dispatch total per worker frame: 10+28+2+1+1+3+3+1+2 = **51 dispatches** ≈ the
50-node graph (some nodes fuse, some split — INFERRED).

Per-worker GPU-visible sum (median of each group, one instance per worker):
≈ 109 + 65 + 75 + 21 + 17 + 14 + 14 + 6 + 4 + ~1 ≈ **325 ms**, versus inference
wall ≈ 489 ms. Caveat (§1.2 gap 3): this sum is inflated by cross-worker queue
wait — the true exclusive GPU busy time per worker is lower and **not
separable from this telemetry** (NEEDS-DEVICE-TEST, §5). The two workers'
waits overlap on the shared device, which is why the cycle wall (~577 ms) is
less than the summed waits (~650 ms) but more than either worker's inference
alone.

---

## 4. Ranked optimization targets

Rank = estimated saving × feasibility; cheap/high-value first. Targets R1/R2
are the already-recorded zero-copy PENDING work — tied, not re-derived.

### R1 — Zero-copy INPUT: stop the 10 MB/frame host copy + upload  [tied: ROADMAP PENDING "zero-copy I/O" → INPUT (tract)]

- **Consumer:** `frame_tensor` memcpy's the RAW16 frame into an owned 10 MB
  I32 tensor (engine.rs:1384–1395 `TODO(zero-copy): INPUT`, :1453–1470
  verbatim path: `vec![0i32; …]` alloc+zero + `copy_from_slice`), then
  `plan.run` → `tensor_to_device` → `count_upload` 10,057,068 B in 7 chunks
  (context.rs:1038–1079; snapshot head batch, VERIFIED). Paid **per worker per
  frame** = 20 MB/frame of host+PCIe-class bandwidth and a 10 MB wgpu staging
  copy per frame.
- **Saving opportunity:** prepare-phase share of the 11.8–21.7 ms (the verbatim
  copy is the dominant prepare cost, INFERRED ~2–5 ms/worker) + the upload's
  host staging time inside the head batch + bandwidth contention between the two
  workers. The head batch's GPU wait (51–116 ms) is mostly the head kernels at
  2592×1940, not the upload — so expect single-digit ms/frame, not tens
  (NEEDS-DEVICE-TEST to split upload vs kernel time within the head batch).
- **Optimization:** feed the camera AHB directly — wgpu/Vulkan AHB import
  preferred, mmap'd-addr `wrap_external_tensor` last resort (design recorded:
  `docs/isp/20261219-zero-copy-architecture.md` §4 item 4).
- **Feasibility/dependencies:** design done; **B2b PAUSED by the user**; gate =
  Adreno external-memory AHB import device validation (`wgpu_ahb::import_ahb_buffer`
  on a camera RAW16 AHB; `docs/isp/20261220-tract-ahb-zero-copy-feasibility.md`
  §6 Step 0). User decision + device test.
- **Rank:** high saving × medium feasibility → **#1**, but gated; the un-gated
  cheap wins are R3/R6.

### R2 — Zero-copy OUTPUT: GPU display handoff, kill the 5 MB readback + host decode  [tied: ROADMAP PENDING "zero-copy I/O" → OUTPUT (tract)]

- **Consumer:** `frame_from_output` (engine.rs:1525–1589) reads the display
  tensor → lazy `to_host` → `download` (context.rs:1819–1859): 5,028,480 B
  copy-to-staging + map-async + `to_vec` (none of it in `wait_ms`, §1.2), then
  the planar→BGRA interleave loop (engine.rs:1561–1570). Per worker per frame;
  shows as the `readback_bytes=5028480` lines (snapshot) and part of the 8.8–17.2 ms
  post band. Markers: engine.rs:1141–1164 `TODO(readback)`, :1166–1175
  `TODO(zero-copy):` output blocker.
- **Saving opportunity:** ~5–12 ms host/worker (post band) + 10 MB/frame host
  bandwidth + one sync point per worker frame. Modest on wall time; the bigger
  prize is enabling the GPU-writes-AHB architecture (presenter reads without a
  host copy) and removing the readback's memory traffic.
- **Optimization:** engine-internal AHB import + GPU write as a `GPU_FRAMEBUFFER`
  image (the Burn-style image-write path). The dual-purpose
  `GPU_DATA_BUFFER|GPU_SAMPLED_IMAGE|GPU_FRAMEBUFFER` AHB is **gralloc-BLOCKED**
  on this device (device-validated rc=1 BAD_PARAMETER — engine.rs:1166–1175;
  `docs/isp/20261220-ahb-output-zero-copy-probe.md`).
- **Feasibility/dependencies:** image-write path needs a device test (engine-side
  image import + GPU write visible to the presenter) + presenter cooperation
  (user syncing, engine.rs:1148–1164 user-directive TODO). Also subsumes the
  `TODO(ahb-image-followup)` channel-order item (ROADMAP:2921) if the pack moves.
- **Rank:** medium-high saving × medium feasibility → **#2**.

### R3 — Drop the stats blocks from engine B (its stats are computed and never read)  [NEW finding this analysis]

- **Consumer:** engine B runs with `stats_enabled=false` (preview.rs:213) but is
  built with the aux blocks appended anyway (preview.rs:179–180) — its plan has
  the same 12 outputs / "2 stats" (log:633, VERIFIED). `process()` skips
  `decode_stats_snapshot` for B (engine.rs:1196), so B's stats tensors are never
  read — `DeviceSync ToHost` returns them lazily (sync.rs:42–50: no copy), but
  **the GPU kernels that compute zone_stats/channel_means/calibration still run
  every frame on worker B** and their results are dropped (INFERRED: tract does
  not prune plan outputs; the reduces are in B's 51 dispatches).
- **Saving opportunity:** the stats-reduce dispatches on worker B (full-sensor
  2592×1940 reduces are not cheap — they are part of the 28-dispatch body /
  tail groups; exact split NEEDS-DEVICE-TEST via §5 telemetry) + 2 fewer graph
  outputs. B does not feed the controller (A does, one frame late,
  engine.rs:1196–1218), so 3A behavior is unchanged.
- **Optimization:** build engine B without the aux blocks (or a profile/flag
  that omits them when `stats_enabled` is false at build time).
- **Feasibility/dependencies:** cheap code change, but it makes B's graph
  differ from A's — needs a user decision (graph-identity/golden concerns;
  B has no golden path of its own today) and a device run to confirm no
  presenter/stats side effects.
- **Rank:** medium saving × high feasibility → **#3** (cheapest real win once
  the user signs off on the graph difference).

### R4 — Cut the flush/sync serialization (CPU↔GPU bubbles between segments)  [needs §5 telemetry first]

- **Consumer:** each worker frame issues ~10 flush groups; every `flush` ends in
  a blocking `poll_wait` that drains the queue (context.rs:1756–1773), so the
  GPU idles while the CPU sets up the next segment (bind groups, uniform
  staging, dispatch recording, tract interpreter). Evidence: GPU-visible sum
  ≈325 ms vs inference wall ≈489 ms per worker (§3); the bimodal tail groups
  (0.9–4.5 ms vs 64–77 ms for identical dispatch counts) show segments landing
  either on an idle or a loaded queue (INFERRED).
- **Saving opportunity:** up to ~100+ ms/worker **if** the gap is mostly
  bubbles — but the 2026-12-19 A/B (CPU plan ≈ Wgpu plan,
  `20261219-tract-internal-perf-prep.md` device-probe verdict) says much of the
  cost is the graph's intrinsic arithmetic paid by both executors, i.e. some of
  the gap is CPU op execution + interpreter overhead, not removable bubbles
  (INFERRED; that A/B was a different session — not re-verified here).
- **Optimization:** fewer `DeviceSync` boundaries (`rewire_syncs`,
  transform.rs), extend chain fusion across Cast/Reduce boundaries (site-map
  #4), pipeline the two workers so one's CPU setup fills the other's GPU wait
  (they already partially do — the shared queue is what makes the cycle wall
  < 2× inference).
- **Feasibility/dependencies:** **blocked on attribution** — without per-kernel
  labels you cannot tell which segments to fuse (§5). Medium effort after that.
- **Rank:** potentially large × low-medium feasibility (unknown split) → **#4**.

### R5 — Head runs at full sensor resolution: early binning / F16 tail  [extends site-map #5]

- **Consumer:** the head batch (10 dispatches, 51–116 ms, §3) processes
  2592×1940 = 5.03M samples (unpack32 bit-ops, blc, normalize, 2×2 bin) before
  the chain drops to 1296×970 (log:398, :401, VERIFIED geometry).
- **Saving opportunity:** binning inside the unpack shader would roughly halve
  the head's sample count for the downstream ops; an F16 tail (site-map #5
  sketch) would halve head bandwidth on Adreno (shader_f16 capability is
  queried at context.rs:226). Estimate: tens of ms/worker **if** the head batch
  is kernel-dominated (NEEDS-DEVICE-TEST to split kernel vs upload time).
- **Optimization:** graph change in `normalize_blc_unpack32_cfa.rs` (head
  emits) + possibly kernel work; moves the golden checksum.
- **Feasibility/dependencies:** behavior/graph change → user decision + device
  validation + golden re-pin. Not tract-internal-only.
- **Rank:** medium-high saving × low-medium feasibility → **#5**.

### R6 — Cheap carry-overs already ranked in the 2026-12-19 site map

- Const-fold the head's `Div` constants (`max_val`/`blc_vals` → initializers;
  site-map #3, ~1–5 ms host) and decode/staging out of the timed window
  (site-map #6, ~5–15 ms). This analysis confirms their gating metrics still
  hold on the current code: prepare 11.8–21.7 ms, post 8.8–17.2 ms (§2). Low
  effort, no user decision beyond the site map's own notes — **land first
  regardless of the rankings above**.

### R7 — Prefill the param bundles into the prepare phase (off the critical inference path)  [user directive 2026-12-20]

- **Consumer:** the small param-bundle uploads (demosaic 60 B/2 chunks, CCM
  56 B/4, tone 24 B/6 — VERIFIED byte+chunk arithmetic, §2) ride inside the
  inference flush groups as `upload_count` chunks, each with a sync point.
- **Why off-critical (user directive):** these params are **prev-n-frame
  metadata** (last-available controller outputs), NOT strictly synced to the
  current frame — so prefilling them EARLY is fine and "should not be a critical
  thing." Move the param-bundle prefill/upload into the **prepare phase**
  (11.8–21.7 ms, off the critical inference path) so the param uploads stop
  being a critical-path element. If zero-copy applies to the params too, they
  become zero-duration AND their prefill goes to the pre-stage (the same
  treatment as R1's frame input).
- **Saving opportunity:** param-upload staging + sync-point latency off the
  critical inference path (the demosaic/CCM/tone GPU kernels are separate and
  unchanged); modest wall-time, but it declutters the critical path and pairs
  naturally with R1.
- **Feasibility/dependencies:** a reorder (prefill during prepare), no new graph
  paths; the params are genuinely last-available (the controller runs ahead).
  Cheap × high feasibility.
- **Rank:** cheap × high feasibility but modest saving → below the gated R1/R2
  and the free R3/R6; do it as a prepare-phase reorder alongside R6.

---

## 5. CPU-side overhead — the gap, and the verdict

Gap: inference wall ≈ 489 ms vs per-worker GPU-visible ≈ 325 ms (§3) →
**~165 ms/worker** not accounted for by flush `total_ms`. What it likely is
(mix, INFERRED):

1. **Tract interpreter + tensor management** — 50-node graph walk, TVec
   churn, `DeviceSync` evals, bind-group hash lookups per dispatch (context.rs
   caches bind groups, :236), uniform ring staging (context.rs:1521–1541),
   dispatch recording ×51, `create_storage_buffer` for the 10 MB input
   (context.rs:777, :1071–1073).
2. **CPU ops inside the plan** — `WgpuTransform` covers only supported ops;
   the rest run on CPU in the same plan (engine.rs:1323–1329; the
   CPU≈Wgpu A/B of 2026-12-19 says the arithmetic is heavy either way).
3. **Unattributed readback host work** — `copy_to_staging` submit + map-async
   `poll_wait` + `to_vec` + BGRA interleave (context.rs:1845–1857,
   engine.rs:1561–1570) — timed nowhere (§1.2).
4. **GPU idle bubbles** between flush groups (R4).

**Verdict:** worth attacking, but not first. Items 1–3 are partly fixed by R1/R2
(less data crossed, fewer sync points) and R6 (less host work per frame);
item 4 needs the §5 telemetry to size. The single biggest lever remains
reducing graph arithmetic (engine switch to burn_wgpu/mnn per the site-map
verdict — out of tract-internal scope; noted here only so the ranking is not
read as "tract-internal fixes reach 300 ms").

---

## 6. Where deeper telemetry would help

What this snapshot **cannot** attribute:

1. **Kernel identity inside the groups.** The 28-dispatch body, the 3/2/1-dispatch
   tail groups, and the head's 10 dispatches have no labels. The 68 ms floor on
   the 16 B display bundle (§3) cannot be split into own-work vs queue
   contention — the single most decision-relevant unknown for R4/R5.
2. **Per-worker separation.** The accumulators are thread-local but the log
   line carries no worker/thread id, so the two workers' lines interleave
   identically and per-worker order within a frame is not reconstructable
   (§1.3, §3).
3. **Exclusive GPU busy time.** With two pollers on one device, `wait_ms`
   double-counts (§1.2 gap 3); GPU idle-vs-busy per cycle is not derivable.
4. **Upload-vs-kernel split inside the head batch** (R1/R5 sizing).

Markers to add (description only — no code written here):

- **Worker/thread id** on the timing line (one field; the accumulators are
  already thread-local, context.rs:57–77 — the emission at :90–96 just lacks
  the id). Unblocks (2) and half of (3).
- **Dispatch labels per flush group.** The capture machinery already exists:
  `set_dispatch_capture` / `take_dispatch_labels` (context.rs:52–55, :107–110,
  recorded at :1583–1585). Emitting the label list (or a histogram of
  label→count) alongside each timing line would name every group and unblock
  (1). Zero-risk when off (one bool check per dispatch, same pattern as
  `QUEUE_TIMING`).
- **Per-kernel timestamps.** The profiled-drain path already writes timestamp
  queries per compute pass with labels (`profile()` context.rs:1242–1256,
  `drain_profiled` :1694–1717, `read_profile` :1287+); wiring it behind a
  device marker (like `SOFTISP_VK_TIMING`) would give per-kernel ms and split
  (4) — with the documented caveat that a profiled run's total is not what an
  unprofiled run costs (context.rs:1234–1236).
- **Queue-state stamp at `submit_frame`** (e.g. submissions-since-last-wait,
  context.rs:1724–1748) to separate own-work waits from behind-the-partner
  waits — unblocks (3).

---

## 7. Caveats

- **Two interleaved workers — do not double-count.** Each group signature's
  n≈28 = 14 cycles × 2 workers; per-worker per-frame accounting divides by 2.
  `wait_ms` additionally double-counts across workers (§1.2 gap 3): the
  per-cycle summed waits (~650 ms) exceed the cycle wall (~577 ms).
- **Single session, ~14 cycles, 8.5 s window** (05:39:22.7–05:39:31.3), one
  scene, no per-stage labels; the first two frames are cold start and excluded.
  Variance across sessions is unmeasured.
- **Adreno 642L-specific** (log:534): wait/submit ratios, the 68 ms display
  floor, and all bandwidth estimates are this GPU's behavior; subgroup caps are
  off (log:537 — `subgroups: false`), which bounds some kernel optimizations.
- **Attribution confidence:** param-bundle→segment matches (demosaic/CCM/tone/
  display) are exact byte+chunk arithmetic (VERIFIED); their *placement in the
  chain* and the body/tail composition are INFERRED and need the §6 labels.
- **The CPU≈Wgpu A/B** cited for R4/R5 is from the 2026-12-19 session
  (`20261219-tract-internal-perf-prep.md`), not re-run here.
- No numbers in this doc were reproduced by a build or device run — analysis
  only (UNVERIFIED per task constraints).

---

## 8. Assumption list (for central verification)

1. Snapshot line numbers cited (§2–§3) refer to
   `~/softisp/.agent/briefs/20261220-tract-telemetry-snapshot.txt` as read on
   2026-12-20; log line numbers refer to `/sdcard/download/softisp-app.log` at
   the same date. If either file moves, re-grep before landing anything that
   depends on them.
2. `upload_bytes=10057068` decomposes as 10,056,960 (frame tensor) + 108 (head
   params); the 108 B mix is unresolved (§3).
3. Engine B's stats kernels run but are never consumed (R3) — inferred from
   preview.rs:179–180/:213 + sync.rs lazy path; confirm with a device run
   (dispatch labels) before changing the build.
4. The 256 MB frame budget never fires (context.rs:244–250 default); confirm
   peak `frame_bytes` if R4 touches the budget path.
5. `tract-gpu` 0.23.11 `DeviceSync` semantics (sync.rs:36–90) match the
   vendored `tract-wgpu` 0.23.11 the workspace patches in (Cargo.toml
   `[patch.crates-io]`); no version skew assumed.