# Tract device-session perf validation — 2026-12-20 12:25 session

Status: **device-session analysis** (read-only; no code, no cargo). Source:
`/sdcard/download/softisp-app.log` + `.log.1`, snapshotted at 2026-12-20 20:29
into `.tmp/app.log{,.1}.snap` (the app was still writing; the logs rotate under
a live session, so the snapshots are the stable source for every number here).
This validates the rankings in
[`20261220-tract-perf-targets.md`](20261220-tract-perf-targets.md) (05:39
session) against a second, independent device session with the same telemetry.

Every claim is tagged **VERIFIED** (snapshot line/awk aggregation), **INFERRED**
(reasoned, not directly observed), or **NEEDS-DEVICE-TEST**.

---

## 1. Session facts (VERIFIED — snapshot lines)

- **Deployed build:** rev `52cb4c7a49bd` (`softisp git rev` + per-library
  `engine library …: rev` lines). At analysis time that is **64 commits behind
  master** — none of the 2026-12-20 evening anw fixes (slot extent `4f60a56a`,
  AHB-layer hide `9064d61a`) are in this build; their device validation is
  still pending on a rebuild.
- **Engine:** `tract (priority=110)` — **forced by the `/sdcard/download/softisp-engine`
  marker** (content `tract`), not auto-selection (burn_cpu registers at 120).
  Same forced-tract configuration as the 05:39 session, so the two sessions are
  directly comparable.
- **Telemetry:** `/sdcard/download/softisp-vk-timing` marker present since
  Dec 19 23:11 → `tract-wgpu timing` lines emitted (2,314 in the snapshots).
- **Configuration:** LITE profile, `NormalizeBlcUnpack32Cfa` gpu_split head
  (packed INT32 `[1,1,H,W/2]` verbatim), camera RAW16 2592×1940, internal
  1296×970, `rotate` mode 3 → display 970×1296, 22 blocks. `softisp-burn-surface-off`
  marker present (surface path off). Two ISP workers.
- Session window in the snapshots: 12:25:54 → 12:26:43+ (process start
  12:25:23.44 is in the pre-rotation segment; see §5 cold start).

## 2. Frame-loop budget (VERIFIED — n=153 `frame took` lines)

| phase | avg (ms) |
|---|---:|
| **frame (total)** | **545.9** (min 501.3, p50 545.3, p90 579.8, max 621.4) |
| media_ndk_capture | 26.0 |
| input_stage | 0.0 |
| prepare | 14.3 |
| **inference** | **476.0** |
| post | 11.1 |
| present | 18.4 |

**Inference is 87% of the frame wall** — the 05:39 split (489.2/577.5 med =
85%, perf-targets doc §2) is confirmed. Every sampled frame ≥ 501 ms (the
`[loop]` WARN threshold), so the distribution is tight: no outlier stalls
within the session (max 621 ms).

Throughput (INFERRED — worker stats lines): workers 0/1 processed 165–175
frames each in ~78–80 s → **~2.1–2.3 fps per worker, ~4 fps combined**; the
loop-line count (153 in ~51 s of snapshot) is the same order — the worker
"frames processed" counters may include warm-up/prefill frames, so treat the
combined figure as approximate.

## 3. GPU flush budget (VERIFIED — n=2,314 `tract-wgpu timing` lines)

| field | avg | notes |
|---|---:|---|
| `submit_ms` | 0.50 | CPU record+submit — **negligible**; the CPU is not the bottleneck |
| `wait_ms` | 30.18 | blocking `poll_wait` inside `flush` — **dominant**; max single flush total 98.8 ms |
| `dispatches` | 3.9 | bimodal: 0–3 (param/rectifier flushes) vs 10/28 (frame-tensor / graph batches) |
| `upload_bytes` | 773,633 | **10,057,068 B per frame-tensor flush** (RAW16 2592×1940) vs 4–60 B param flushes; 1,707 MB total across the session |
| `readback_bytes` | 384,641 | **5,028,480 B display readback** (970×1296×4 BGRA) + 16 B stats, appearing on the line *after* the triggering flush (context.rs counting order, perf-targets doc §1.2) |
| `sync_points` | 1–2 | per flush; 2 on readback flushes |

743 flushes exceed 40 ms total — the frame is **GPU-completion-bound, not
upload-bound**: `wait_ms` dwarfs `submit_ms` by ~60×, and the 10 MB upload
does not show up as a separate CPU cost (it rides the same flushes). This is
the quantitative confirmation the engine-switch study wanted: tract's frame is
wait-dominated (cf. burn's `fwd_ms`-dominated profile once its telemetry
lands, `docs/performance/20261220-burn-telemetry-design.md`).

Per-frame submit attribution (VERIFIED — awk over the snapshot, 177
worker-frames in the window, framed by the 5,028,480 B display-readback
flushes): **13.1 flushes per worker-frame × 0.499 ms = 6.53 ms of vk-submit
work per worker-frame — 1.2% of the 545.9 ms frame** (session totals: 1,156 ms
submit vs 69,835 ms wait). `submit_ms` brackets the CPU-side record +
`queue.submit` (context.rs:1730-1739); the GPU executes asynchronously after
it. So the CPU enqueue is not the bottleneck at any point in the frame — the
cost structure is the ~13 full submit+wait round-trips per frame (R4), which
is what R7 (param prefill) and flush batching attack, not the submit call
itself.

## 4. What this validates in the perf-targets ranking

- **R1 (zero-copy INPUT — the 10 MB/frame host copy + upload):** confirmed as
  the largest traffic item (10,057,068 B × every frame-tensor flush, every
  frame, every worker). The doc's sizing caveat holds: the *CPU* cost of the
  upload is single-digit ms (it hides inside the flush's `wait_ms`), so R1's
  win is the copy+upload path removal and the sync-point structure, not a
  standalone 10 ms saving (INFERRED).
- **R2 (zero-copy OUTPUT — GPU display handoff, kill the 5 MB readback + host
  decode):** confirmed present every frame (5,028,480 B display readback +
  16 B stats readback); the host decode still fits the 11.1 ms `post` band
  (the GPU-side wait is paid by the last graph flush — the doc's reading
  holds).
- **Inference dominance / wait-domination:** confirmed (§2, §3) — R4's
  "CPU↔GPU bubbles between flush groups" remains the only lever that attacks
  the wait itself, and it still needs the CPU≈Wgpu A/B (NEEDS-DEVICE-TEST,
  unchanged from the perf-targets doc).
- **R3 (engine-B stats computed, never read):** consistent with the 16 B
  stats readback per frame — the stats *payload* is tiny; the cost, if any,
  is the stats kernels inside the graph (dispatches), not the readback
  (INFERRED; unchanged ranking).

## 5. Observations (not perf targets)

- **Capture throttling:** `capture throttled (in_flight=0, queued=1, cap=2,
  skips=900/1200)` on both workers — the designed in-flight cap (ef9a45f2)
  is doing its job at ~2 fps/worker: the presenter/reorder queue is
  non-empty at capture time most of the time, so capture is skipped rather
  than queuing unbounded. Not a defect; worth remembering when reading
  `skips` counts (VERIFIED lines; interpretation INFERRED).
- **Cold start ~31 s to first frame:** process start 12:25:23.44 → engine
  selected 12:25:54.10 → first `frame took` 12:25:54.78. **Attribution is
  INCOMPLETE**: the startup lines (camera open, first-acquire, plan build)
  were in the pre-rotation log segment and were lost to the 512 KB rotation
  before the snapshot. This interacts with the PENDING verbose-flood item —
  the `naga::front` DEBUG spam rotates the log within ~86 s, eating exactly
  the cold-start diagnostics. Recorded as a ROADMAP todo (below).
- **Display quality:** `tract: display output is smooth` on every sampled
  frame (speckle guard: ch0–2 mean ~113–147, std 20–31, rough 8–13; ch3 alpha
  255) — the 2026-12-18/19 tract display-corruption fix **holds on device** at
  this rev. Stats: `non-black 100.0%`, rgb means ~[118–131, 122–131, 118–131]
  — no black-frame trap in this session (VERIFIED lines).
- **Session end:** `ACameraCaptureSession: closed` — clean stop path (the
  2026-12-18 clean-stop work behaving).
- **Stray marker:** `/sdcard/download/1softisp-burn-surface` (Dec 14, zero
  bytes) — a `1`-prefixed typo of the surface marker; no code reads it,
  harmless, noted so it is not mistaken for an active switch (VERIFIED `ls`).

## 6. What this session does NOT answer

- burn/mnn comparison (tract was forced by the marker; no A/B in this session).
- The 31 s cold-start attribution (§5).
- The R4/R5 CPU≈Wgpu A/B and the upload-vs-kernel split inside the head
  batch (still NEEDS-DEVICE-TEST per the perf-targets doc §7).
- Anything about the evening anw fixes (not in the deployed rev).

## 7. Reproduction / method

```bash
cp /sdcard/download/softisp-app.log    .tmp/app.log.snap
cp /sdcard/download/softisp-app.log.1  .tmp/app.log.1.snap
cat .tmp/app.log.1.snap .tmp/app.log.snap > .tmp/all.log
# frame budget — per-phase grep loop (avoids awk field-index traps: the "("
# glues to "media_ndk_capture", shifting every later field by one):
for ph in media_ndk_capture input_stage prepare inference post present; do
  grep -o "$ph [0-9.]*" .tmp/all.log | awk -v p=$ph '{s+=$2;n++} END{printf "%s avg=%.1f (n=%d)\n", p, s/n, n}'
done
# flush budget: awk over 'tract-wgpu timing' lines summing the key=value fields
# (submit_ms / wait_ms / total_ms / dispatches / upload_bytes / readback_bytes).
```

Caveat: the live app rotates the log at 512 KB; always snapshot before
analyzing a running session (done here at 20:29; the snapshots stay in
`.tmp/`, gitignored, for follow-up questions).