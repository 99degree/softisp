# Telemetry soundness: SOFTISP_VK_TIMING (tract) vs the Burn engine path

**Status:** read-only findings doc, UNVERIFIED (no code run; no cargo). Docs-only commit, no code touched.
**Source of truth:** `vendor/tract-wgpu/src/{context.rs,lib.rs,coverage.rs,jspi.rs}`, `cam-rust/cam-tract/src/engine.rs`, `cam-rust/cam-burn/src/{engine.rs,model.rs,pipeline/exec.rs}`, `anw/src/runtime_config.rs`. All citations verified by reading; no build executed.

---

## 1. Headline verdict — the user's assumption is FALSE as-is

The `SOFTISP_VK_TIMING` telemetry is **tract-only**; it does **NOT** reach the Burn engine path.

- The marker is read **only** in `cam-rust/cam-tract/src/engine.rs:1305-1310` (`tract_vk_timing()`: `SOFTISP_VK_TIMING` env var or `/sdcard/download/softisp-vk-timing` marker file). Note: despite the task hint, `anw/src/runtime_config.rs` does **NOT** reference `SOFTISP_VK_TIMING` — the marker is engine.rs-only (VERIFIED, repo-wide grep found zero matches in `anw/` and zero in `cam-burn/`).
- `tract_vk_timing()` calls `tract_wgpu::set_queue_timing(true)` at `cam-rust/cam-tract/src/engine.rs:1330`, which flips the `QUEUE_TIMING` static in `vendor/tract-wgpu/src/context.rs:43,48-49`.
- Every timing/coverage hook lives in `vendor/tract-wgpu/` (`context.rs`, `lib.rs:125-161`, `coverage.rs`). Burn never calls tract-wgpu.

Burn's path (`cam-rust/cam-burn/src/engine.rs:7,234`) uses `burn::prelude::Device` + `burn_wgpu::WgpuSetup` + `crate::pipeline::BurnPipeline` — its own wgpu/cubecl stack. Repo-wide grep for `SOFTISP_VK_TIMING`/`set_queue_timing`/`tract_wgpu`/`poll_wait`/`queue.submit`/`upload_bytes`/`readback_bytes` returns **zero** hits in `cam-burn/`. So a Burn run produces **no** `tract-wgpu timing:` line and no `full GPU coverage` line.

**What Burn *does* instrument (CPU phase timing only, VERIFIED):** `predict_features_ns`/`predict_infer_ns` (`engine.rs:214-217`), `upload_ns`/`enqueue_ns`/`first_read_ns`/`rest_read_ns` (`model.rs:47-50`), `last_phase_ns` [prep, forward, decode, stats] (`pipeline/exec.rs:453-460`), and `FramePhaseTimings` {setup_ns, tensor_upload_ns, inference_ns, output_copy_ns, readback_ns} (`engine.rs:909-916`). These are CPU-side `Instant` phase durations — **not** GPU submit/wait/dispatch counts, not upload/readback bytes, not sync points, not GPU coverage. There is no Burn equivalent of `tract-wgpu timing:`.

## 2. Why `full GPU coverage` never fired — expected + instrumentation gap

The confirmation lives in `WgpuRuntime::prepare_with_options` at `vendor/tract-wgpu/src/lib.rs:125-161`:
- `lib.rs:132` `if hybrid_fallback_available()` → `lib.rs:133-147` logs `tract-wgpu: full GPU coverage — 0 ops on CPU (N ops checked)` at `lib.rs:146` when `uncovered_ops` is empty, plus the mid-graph readbacks warn at `lib.rs:148-158`.
- `lib.rs:159-161` `else` → `ensure_wgpu_coverage(&model)?` which **errors** instead of logging (no confirmation line).
- `hybrid_fallback_available()` (`vendor/tract-wgpu/src/jspi.rs:26-30`) returns `true` on native (blocking poll), so the gate is **not** the blocker.

**cam-tract never calls `prepare_with_options`.** Its plan build is at `cam-rust/cam-tract/src/engine.rs:874-878`:

```rust
let (model, backend) = apply_backend(typed);
let plan: Plan = model
    .into_optimized()
    .and_then(|model| model.into_runnable())
    .map_err(...)?;
```

`into_optimized().into_runnable()` builds `TypedSimplePlan` directly via tract-core, bypassing `WgpuRuntime::prepare_with_options` entirely. So the coverage check at `lib.rs:146` is **unreachable** from cam-tract's plan-build path.

**Verdict:** both (a) and (b). It is expected that cam-tract's path skips `prepare_with_options`, so the check isn't reached; but it is also an instrumentation gap because the coverage confirmation was presumably meant to validate the GPU path and is unreachable for cam-tract. It would only fire if some caller did `model.prepare_with_options(&WgpuRuntime, options)` — nothing does. Implication: the `full GPU coverage` confirmation is reachable by **no engine today** (tract skips `prepare_with_options`; burn doesn't use tract-wgpu at all).

## 3. Telemetry soundness — what the fired lines measure, reliability

The 728 `tract-wgpu timing:` lines that DID fire (`vendor/tract-wgpu/src/context.rs`) are per-frame, gated on `QUEUE_TIMING` (one bool check per frame, zero overhead when off — `context.rs:41-43`):

| Field | What it measures | Site |
|---|---|---|
| `submit_ms` | CPU time in command recording + `queue.submit` since last flush | `context.rs:60, 1724-1748` (TIMING_SUBMIT_NS at 1738-1739) |
| `wait_ms` | CPU time in blocking `poll_wait` (GPU completion) since last flush | `context.rs:63, 998-1017, 1759-1766` |
| `dispatches` | count of `dispatch_grid` calls since last flush | `context.rs:65, 1595-1596` |
| `total_ms` | `submit_ms + wait_ms` | `context.rs:95` |
| `upload_bytes` / `upload_count` | host→device upload bytes + count | `context.rs:1482-1484` |
| `readback_bytes` / `readback_count` | device→host readback bytes + count | `context.rs:1834-1844, 1879-1889` |
| `sync_points` | blocking `poll_wait` calls | `context.rs:1001-1003` |

Logged by `timing_log_frame()` (`context.rs:81-105`), invoked from `flush()` (`context.rs:1769-1770`).

**Reliability for the wait-dominated perf verdict:**
- The wait-vs-submit split is a **reliable relative signal**: wait_ms (blocking GPU completion) dominated submit_ms in the device run, so the frame is GPU-bound on completion, not on command recording.
- **Known under-count (VERIFIED by source comment):** the blocking `poll_wait()` inside a readback (`download`/`download_async`, `context.rs:1830-1855, 1875-1889`) is a sync point that is **NOT attributed to wait_ms** — `context.rs:1835-1841` explicitly flags it. So wait_ms excludes readback round-trip wait; total GPU-sync time is under-reported when readbacks occur (stats tensors + display output per frame, per the `TODO(readback):` marker cross-reference in `cam-rust/cam-tract/src/engine.rs`).
- Timing is CPU `Instant` around wgpu calls, **not** GPU timestamps. A separate GPU-timestamp path exists (`drain_profiled`, `context.rs:1694-1716`) but it is gated on `self.profile`, not `QUEUE_TIMING`, and is not part of the `tract-wgpu timing:` line.

## 4. Recommendation for the burn-testing plan

**Keep the existing tract telemetry** — the user explicitly wants it kept, it is opt-in (zero overhead off), and it is useful for tract testing and for tract-vs-burn A/B comparisons once both engines run the same frames.

**For Burn testing, burn-side telemetry is missing.** Burn runs would produce no GPU timing/coverage output at all. To make the telemetry useful for burn (per the user's intent), add a Burn-side equivalent — description only, no implementation:

- Instrument the Burn wgpu/cubecl path (`cam-rust/cam-burn/src/engine.rs`, `pipeline/exec.rs`, `pipeline/runtime_graph.rs`, plus `anw/src/wgpu_pack.rs`/`wgpu_input.rs` for the display/input pack) with a `QUEUE_TIMING`-style static: per-frame submit_ms (command recording + `queue.submit`), wait_ms (blocking `device.poll(Wait)`), dispatches (cubecl kernel launches), upload_bytes/count (host→device tensor uploads), readback_bytes/count (device→host stats/display readbacks), sync_points. Log a `burn-wgpu timing:` line at each frame boundary, gated behind a Burn flag (e.g. `SOFTISP_BURN_VK_TIMING`, mirroring `SOFTISP_VK_TIMING`).
- Add a Burn GPU-coverage check: confirm every op in the Burn graph has a cubecl kernel (Burn reports unimplemented ops at runtime), logging a `burn-wgpu: full GPU coverage` line at model load. Burn's path has no `prepare_with_options` analogue; the check would hook the graph build/lowering in `cam-burn` rather than tract-wgpu.

**In short:** tract telemetry stays (tract-only, sound for what it measures, with the readback-wait under-count noted). Burn needs its own instrumentation before burn testing can use submit/wait/dispatch/coverage telemetry; the existing `cam-burn` CPU phase timings are not a substitute.

---

**Doc location:** `docs/performance/TELEMETRY_SOUNDNESS_BURN_VS_TRACT.md` — docs-only, UNVERIFIED, assumptions tagged. Commit message scope: `docs(performance): record SOFTISP_VK_TIMING is tract-only, burn-side telemetry missing`.
