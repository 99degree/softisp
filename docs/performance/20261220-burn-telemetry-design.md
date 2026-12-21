# Burn telemetry/timing instrumentation — design (prereq for the burn perf-profile PENDING item)

**Status:** IMPLEMENTED (branch `agent-burn-telemetry-phase1`, phase-1; reliability batch on branch `agent-burn-telemetry-dual` — per-engine accumulator slots + warm-up frame-0 suppression + flag-semantics note, §7.6) — 14-field accumulator + gated emit in `cam-burn`, central gate green (lib 83/0/1, clippy `-D warnings`, `--no-default-features` + `wgpu` feature combos; the `--all-features` clippy step hits the known pre-existing onnx-import build.rs panic, tracked toolchain debt), logic review LAND-WITH-FIXES (all 11 deviations confirmed; findings 1–3 fixed in-branch, 5–7 recorded as ROADMAP nits). Device A/B validation (`SOFTISP_VK_TIMING` marker) is user-owned. See §7 for the as-built deviations.
**Purpose:** design the per-frame GPU↔CPU sync telemetry the `cam-burn` engine lacks, so the ROADMAP PENDING item *"Burn engine perf profile on the latest code"* (`docs/overview/ROADMAP.md`, 2026-12-20) can be executed on device: (1) `queue.submit`→completion latency, (2) display + deferred-stats readback time, (3) every GPU→CPU→GPU round-trip per frame.
**Companion doc:** `docs/performance/TELEMETRY_SOUNDNESS_BURN_VS_TRACT.md` (establishes `SOFTISP_VK_TIMING` is tract-only and that burn has CPU-phase timing but no GPU sync telemetry). This doc is the concrete implementable design that closes that gap.

---

## 1. What tract measures, and why (the model to mirror)

The tract telemetry lives entirely in the vendored queue layer, `vendor/tract-wgpu/src/context.rs`, gated by one `AtomicBool` (`QUEUE_TIMING`, :43) that costs one relaxed load per hook when off. Eight thread-local accumulators (:57-77) are bumped at the wgpu call sites and flushed per frame:

| Field | Semantics | Hook site (VERIFIED) |
|---|---|---|
| `submit_ms` | CPU ns in command recording + `queue.submit` since last flush (does **not** include GPU execution) | `submit_frame()` :1724-1748, `Instant` bracket around `upload_uniforms` + `drain_pending` + `queue.submit` (:1730-1739) |
| `wait_ms` | CPU ns in blocking `poll_wait()` = `device.poll(PollType::wait_indefinitely())` — GPU completion wait | `flush()` :1759-1766 around `poll_wait()` (:998-1017) |
| `dispatches` | count of recorded compute dispatches | `dispatch_grid()` :1595-1597 |
| `total_ms` | `submit_ms + wait_ms` | derived at emit, :95 |
| `upload_bytes` / `upload_count` | host→device upload bytes / calls | `count_upload()` :1482-1485 |
| `readback_bytes` / `readback_count` | device→host readback bytes / calls | `download()` :1834-1844, `download_async()` :1879-1889 |
| `sync_points` | blocking `poll_wait` calls | `poll_wait()` :1001-1003 |

Emit: `timing_log_frame()` :81-105 — one `log::info!` line `"tract-wgpu timing: submit_ms=… wait_ms=… dispatches=… total_ms=… upload_bytes=… upload_count=… readback_bytes=… readback_count=… sync_points=…"`, called from `flush()` :1769-1771 (the frame boundary), accumulators reset :97-104.

**Why these fields:** the split answers "is the frame GPU-bound or CPU-bound?" — `wait_ms` dominating means the CPU stalls on GPU completion (the device runs were wait-dominated, ~363 ms wait/frame vs ~1 ms submit, per `docs/performance/TRACT_THROUGHPUT_ANALYSIS.md` context quoted in `docs/isp/20261220-engine-switch-readiness.md:99`); `dispatches`/`upload_bytes`/`readback_bytes` size the traffic; `sync_points` counts pipeline stalls.

**Known tract flaw to avoid copying:** the blocking `poll_wait` inside `download`/`download_async` is a sync point **not attributed to `wait_ms`** — the source itself flags this (`context.rs:1835-1841`, :1880-1886 comments; also `TELEMETRY_SOUNDNESS_BURN_VS_TRACT.md` §3). Burn's design attributes readback waits explicitly instead of hiding them.

**Gating (VERIFIED):** `tract_vk_timing()` (`cam-rust/cam-tract/src/engine.rs:1326-1331`) reads `SOFTISP_VK_TIMING` env, else the `/sdcard/download/softisp-vk-timing` marker file; `apply_backend()` calls `tract_wgpu::set_queue_timing(true)` (:1350-1352) once at plan build; `set_queue_timing` flips the static (`context.rs:48-50`). Hermetic test exercises the env branch (`engine.rs:2549-2561`).

---

## 2. Where burn's hooks go

### 2.1 The structural difference: who owns the queue

Tract owns its wgpu queue, so its hooks sit in tract-wgpu. **Burn does not own its queue at the cam-burn level.** The stack is:

```
cam-burn → burn 0.22 → burn-wgpu 0.22.1 → cubecl 0.11.4 → cubecl-wgpu (VENDORED, patched)
                                                              └─ all queue.submit / device.poll live here
```

The actual wgpu calls in burn's frame path (VERIFIED):

- `vendor/cubecl-wgpu/src/compute/stream.rs`
  - `submit_tasks()` :879-928 — the main submit: `queue.submit([tasks_encoder.finish()])` :900; `tasks_count` (:93) counts recorded tasks (dispatches at :1091/:1124, staging copies at :409/:603, reset :926); `flush_if_needed()` :850-857 submits when `tasks_count >= tasks_max`.
  - `write_to_buffer()` :783-848 — host→device uploads: `queue.write_buffer` :799-800 / `write_buffer_with` :804-813; `pending_write_count` :815; every 64 pending writes a staging-flush `queue.submit` :835 + **blocking** `device.poll(Wait)` :839-844 (a hidden sync point).
  - `write_mapped()` :737-772 — non-blocking `device.poll(PollType::Poll)` probe :757 before a mapped write.
  - `read_resources()` :385-498 — the device→host readback behind every `into_data()`: `copy_buffer_to_buffer` to staging :410-416, `flush` :425, `map_async` :440, poll-thread wait :452.
  - `sync()` :661-697 — full drain: flush + `on_submitted_work_done` wait.
- `vendor/cubecl-wgpu/src/compute/copies.rs` — relocation copies: `wait()` `device.poll(Wait)` :40-54; `wait_copies()` submit+wait :88-101.
- `cam-rust/cam-burn` itself never calls `queue.submit`/`device.poll` (VERIFIED: zero hits); it reaches the GPU through Burn tensor ops and `cube.client.flush()` (`src/wgpu_output.rs:26`).
- **But cam-burn already holds the wgpu handles:** `BurnEngine.wgpu: Option<(Device, burn_wgpu::WgpuSetup)>` (`src/engine.rs:246`), `wgpu_setup()` :300-302, process-wide `shared_wgpu_setup()` :260-265, and `gpu_handles()` exposes `device`/`queue` as raw pointers to anw (:1111-1119; `WgpuSetup` fields `instance/adapter/device/queue` at `vendor/cubecl-wgpu/src/runtime.rs:395-406`). **This is the key enabler: a cam-burn-side hook can time `device.poll` on the real device without any vendor patch.**

### 2.2 Burn's frame path and its sync points (VERIFIED, file:line)

`BurnEngine::process_frame` (`src/engine.rs:801-950`): `take_pending_stats` → `predict` (rectifier, on its own worker thread :1023-1044) → `pipeline.run` → phase log :870-889. Inside `BurnPipeline::run` (`src/pipeline/exec.rs:186-446`):

1. **prep** (:212-225): context + `frame_tensor` — host de-interleave + `Tensor::from_data` upload (:828-839, ~H·W·2 B LITE-verbatim / H·W·4 B MED+HEAVY) **unless** the GPU-input path is active (:741-747), in which case anw filled the persistent tensor on the GPU.
2. **forward** (:226-438): the runtime-graph interpreter (`runtime_graph.rs:995-1062`) runs every lowered op as a Burn tensor op → cubecl dispatches enqueued; internal submits happen at `tasks_max`; per-frame param tensors uploaded via `runtime.rs:28-46`.
3. **decode** (:842-969 → `decode.rs:64-313`): display readback — `into_data()` at `decode.rs:85` (PackedRgb, H·W·4 B), `:143` (u8-quantized, H·W·3 B), `:191` (f32, H·W·12 B); **or** the GPU-display handoff `stage_gpu_display` (`exec.rs:503-538`) which reads back **zero** bytes (buffer stays on the GPU; the only GPU touch is `cube.client.flush()`, `wgpu_output.rs:26`).
4. **deferred stats** (:895-939): stats tensors batched via `Tensor::cat` (:914) and `into_data()` on a **spawned worker thread** (`parse_stats`, `stats.rs:106-112`) — `stats_inflight` skip logic :919-921; resolved at the *next* frame's `take_pending_stats` (`exec.rs:472-487`).
5. **rectifier readback** (worker thread): `model.rs:133` `batched.into_data()` (20-f32 payload; `first_read_ns` :146-147 already times it).
6. **anw-side sync points** (outside cam-burn, same device/queue): GPU-input fill — `wgpu_input.rs` deinterleave `queue.submit` :190 + **blocking** `device.poll(wait_indefinitely)` :191-193, verbatim fill :380-383; display pack — `wgpu_pack.rs` `submit` + `device.poll(wait_indefinitely)` :125-127 (GPU-AHB path; the submit-only variant :132-196 does not poll).

**Round-trip inventory per frame (what the profile must count):** anw input-fill poll (1) → display readback (1, unless GPU-display handoff) → deferred stats readback (1, worker, previous frame's tensors) → rectifier readback (1, worker) → anw display-pack poll (1, GPU-AHB path only) → [telemetry-only] end-of-frame drain (1). Plus hidden cubecl-internal sync points: staging-flush poll every 64 writes (`stream.rs:826-847`), relocation waits (`copies.rs:40-54`).

### 2.3 Field mapping: tract field → burn call site

| Tract field | Burn measurement site | Fidelity |
|---|---|---|
| `submit_ms` | No single submit call in cam-burn. Phase-1 proxy: wall of `cube.client.flush()` (`wgpu_output.rs:26`) + the existing `last_forward_ns` (`exec.rs:435-438`) reported as `fwd_ms`. Exact: vendored counter around `stream.rs:900`. | PROXY (phase-1) / EXACT (vendor patch) |
| `wait_ms` | Sum of blocking waits: display `into_data` wall (`decode.rs:85/143/191`), stats `into_data` wall (`stats.rs:112`), rectifier read wall (`model.rs:133-147`), end-of-frame drain `device.poll(wait_indefinitely)` on the `WgpuSetup` handles (`engine.rs:1111-1119`). Reported per-source, not folded (fixes tract's under-count). | EXACT for the named sites; cubecl-internal polls invisible (INFERRED risk §6) |
| `dispatches` | Not exported: `tasks_count` is private (`stream.rs:93`). Phase-1 approximation: lowered-graph op count (`runtime_graph.rs:967-971` logs `lowered.graph.operations.len()`; the runtime graph replays the same op list every frame) — includes non-dispatch metadata ops, so an upper bound. Exact: vendored counter export. | APPROX (phase-1) / EXACT (vendor patch) |
| `total_ms` | `fwd_ms + wait_ms` (burn's equivalent of submit+wait). | DERIVED |
| `upload_bytes/count` | `frame_tensor` host upload `exec.rs:828-839` (0 on the GPU-input path — count separately as `gpu_input=1`); runtime param tensors `runtime.rs:28-46` (sum spec lengths × elem size); rectifier upload `model.rs:81-88` (256+52 f32). | EXACT (computable from shapes at the call sites) |
| `readback_bytes/count` | Display: format-dependent size at `decode.rs:85/143/191` (0 on GPU-display handoff `exec.rs:864-872`); stats batch: `StatsLayout` element sum × 4 B (`stats.rs:106-112`); rectifier: 20×4 B (`model.rs:133`). | EXACT |
| `sync_points` | Count of the named blocking waits above (per frame, per thread). | EXACT for cam-burn sites; anw's 1-2 polls counted only if phase-2 plumbing lands (§6) |

### 2.4 Two implementation options

- **Option A — vendored cubecl-wgpu patch (tract-faithful).** Mirror `context.rs`'s accumulator + `set_queue_timing` into `vendor/cubecl-wgpu` (hooks at `stream.rs:900/839/757/425/440`, `copies.rs:43/92`), exposed via a `cubecl_wgpu::timing` API. Full parity incl. exact `dispatches` and the submit/wait split. Cost: another vendor patch to maintain alongside the existing AHB-external-memory + I32-kernel patches (`vendor/cubecl-wgpu/README.softisp.md`); a dependency edge cam-burn→cubecl-wgpu (cam-burn already depends on `cubecl` and reaches `cubecl::__private` via `wgpu_output.rs:11`).
- **Option B — cam-burn-only (recommended first).** Everything in §2.3 phase-1, using the already-exposed `WgpuSetup` handles; zero vendor risk; directly answers all three ROADMAP questions. Gaps: `dispatches` approximate, submit/wait split coarser, anw-side polls out of scope until phase-2.

**Recommendation:** land B (it unblocks the perf-profile item), record A as the follow-up that makes the line tract-comparable field-for-field.

---

## 3. Gating (reuse the existing switch; default OFF; zero production impact)

- **Same env + marker as tract:** `SOFTISP_VK_TIMING` / `/sdcard/download/softisp-vk-timing`. One switch then profiles **both** engines on the same device session and the two `timing:` lines are directly comparable. Implement via the existing `cam_types::runtime_config::Flag` (`cam-rust/cam-types/src/runtime_config.rs:15-69`, env → Android prop `debug.softisp.vk_timing` → marker) — a superset of tract's hand-rolled env+marker check (`cam-tract/src/engine.rs:1326-1331`), and the pattern cam-burn already uses for its own flags (`cam-burn/src/engine.rs:30-39, 138-142`).
- **Read once, at engine build** (`BurnEngine::build`, `engine.rs:974+`, next to `set_stats_stride` :1021), store in a `OnceLock<bool>`/`AtomicBool`; every hook is one relaxed load — byte-identical execution when off, exactly tract's contract (`context.rs:41-43`). The gate is deliberately process-global: one marker profiles both ping-pong engines in one session (the per-engine separation is in the accumulator slots, §7.6 — not in the gate).
- **Never changes behavior:** the only added *execution* when on is the end-of-frame drain poll (a measurement probe, §6 risk 1) and the per-frame `log::info!` (tract emits per frame too, `context.rs:90`).
- **Value-semantics divergence (documented 2026-12-21, behavior unchanged):** the two consumers parse `SOFTISP_VK_TIMING` differently — cam-burn goes through `cam_types::runtime_config::Flag` (`off`/`false`/`no` disable), while tract's hand-rolled check (`cam-tract/src/engine.rs`, `value != "0"`) enables on any value other than `0`. `SOFTISP_VK_TIMING=off` therefore ENABLES tract and DISABLES burn in the same session. Deliberately not "fixed" (a parsing change would invalidate past device captures); a session comparing the engines must use `0`/`1`. Mirrored in the `Flag` module doc (`cam-rust/cam-types/src/runtime_config.rs`).
- Hermetic test mirrors `vk_timing_follows_env_var` (`cam-tract/src/engine.rs:2549-2561`): env branch only (marker is device-only).

---

## 4. What the device profiling would yield, and the engine-switch feed

With the line emitted per frame (format mirroring tract's, plus burn extras):

```
burn_wgpu timing: fwd_ms=… wait_ms=… drain_ms=… display_ms=… stats_ms=… rect_ms=… \
  dispatches≈… upload_bytes=… readback_bytes=… sync_points=… gpu_input=… gpu_display=…
```

- **(1) submit-to-done latency:** `drain_ms` — the timed `device.poll(wait_indefinitely)` at the end of `process_frame` on the shared `WgpuSetup` device: everything the frame submitted, from submit to completion. Compare per-frame against tract's `wait_ms`.
- **(2) readback time:** `display_ms` (the `into_data` wall in decode — split from the host pack that follows), `stats_ms` (the worker's `into_data` wall — currently invisible: `last_stats_ns` times the *drain of the finished result*, `exec.rs:472-487`, not the readback), `rect_ms` (already timed, `model.rs:146-147`).
- **(3) round-trips per frame:** `sync_points` + the named sources; expected ≈4-6 (fill poll, display, stats, rectifier, pack poll, drain). The ranked table the ROADMAP item asks for ("round-trips named … ranked list of which back-and-forth is worth removing") falls out of per-source attribution — e.g. if `stats_ms` + `rect_ms` dominate, the deferred/batched readbacks and the rectifier's queue contention are the targets (feeds zero-copy R1/R2, `docs/overview/ROADMAP.md` telemetry-ranked targets).
- **Engine-switch decision** (`docs/isp/20261220-engine-switch-readiness.md`): burn_wgpu 167-178 ms vs tract 430-445 ms @LITE-res is already known; what's missing is *why* burn is faster and whether its sync cost scales. If burn's `wait_ms`+`drain_ms` stay a small fraction of `fwd_ms` while tract's frame is wait-dominated (~363 ms wait), the switch lever is confirmed quantitatively; if burn's sync cost grows with resolution (readback bytes scale with H·W), the zero-copy output item (GPU-display handoff, `exec.rs:503-538`) becomes the priority. Baseline commands: ROADMAP item's `probe_4k_perf` + the device `burn phases` lines; the new line slots into the same log capture (`/sdcard/download/softisp-app.log` + logcat).

---

## 5. Implementation sketch (mechanical; NO code in this commit)

1. **New module** `cam-rust/cam-burn/src/telemetry.rs`: `struct VkTiming` of `AtomicU64` fields (`fwd_ns, wait_ns, drain_ns, display_ns, stats_ns, rect_ns, dispatches, upload_bytes, upload_count, readback_bytes, readback_count, sync_points, gpu_input, gpu_display`) + `static TIMING: VkTiming` + `static ENABLED: AtomicBool` + `fn set_enabled(bool)` / `fn enabled() -> bool` + hook fns (`note_upload(bytes)`, `note_readback(bytes)`, `note_wait(ns)`, `note_sync()`, `note_dispatch(n)`) + `fn take_frame() -> FrameSnapshot` (read-and-reset, mirroring `timing_log_frame`, `context.rs:81-105`). **Atomics, not thread-locals** — the stats (`exec.rs:929-937`) and rectifier (`engine.rs:1031-1044`) readbacks run on worker threads (tract's thread-local design, `context.rs:57-77`, does not transfer).
2. **Gate:** in `BurnEngine::build` read `Flag::new("SOFTISP_VK_TIMING", "debug.softisp.vk_timing", Some("/sdcard/download/softisp-vk-timing")).enabled()` → `telemetry::set_enabled`.
3. **Hooks (phase-1, all cam-burn):** `exec.rs:828-839` upload bytes (+`gpu_input` flag from :741); `runtime.rs:28-46` param-tensor bytes; `decode.rs:85/143/191` display readback bytes + wall (`display_ms`, 0 when `stage_gpu_display` took the frame, `exec.rs:864-872`); `stats.rs:106-112` stats readback wall + bytes (worker thread); `model.rs:133-147` rect wall + 80 B; `wgpu_output.rs:26` flush wall; `engine.rs:858` (after `last_phase_ns`) — when enabled, `setup.device.poll(wgpu::PollType::wait_indefinitely())` timed → `drain_ms`, `sync_points += 1`; `dispatches ≈` the lowered op count captured at `RuntimeSession::from_blocks` (`runtime_graph.rs:958-971`).
4. **Emit:** in `process_frame` next to the `burn phases` log (`engine.rs:858-890`): one `log::info!` per frame from `take_frame()`, format per §4, gated.
5. **Phase-2 (optional, separate changeset):** anw-side accounting — expose the accumulator through `cam_isp::engine::GpuEngine` (or a cam-burn pub fn anw calls) so `wgpu_input.rs:192/382` and `wgpu_pack.rs:127` polls count as `fill_ms`/`pack_ms` + sync points; and/or Option A's vendored exact `dispatches`/submit-wait split.

---

## 6. Open questions / risks

1. **Drain-poll observer effect (NEEDS-DEVICE-TEST).** The end-of-frame `device.poll(wait_indefinitely)` forces the CPU to wait for work the production path may overlap with the next frame's upload (the stats worker is deliberately off the critical path, `exec.rs:915-918`). Measuring it perturbs the measurement. Mitigation: gated OFF by default; device A/B (fps + `burn phases` with/without the marker) before any default-on discussion; report `drain_ms` as "cost if fully drained", not as production latency.
2. **`dispatches` is not exposed (VERIFIED).** `tasks_count` is private to `stream.rs:93`; no cam-burn counter exists. Phase-1 reports the lowered-op-count upper bound (`runtime_graph.rs:967-971`); exact counting needs the Option-A vendor patch (recorded as a ROADMAP follow-up).
3. **Is `device.poll` the right completion primitive?** cubecl itself completes work via poll threads (`stream.rs:452`, `poll.rs:23`) and `on_submitted_work_done` (`stream.rs:676`), and its internal waits use `PollType::Wait{submission_index}` (`stream.rs:839-842`, `copies.rs:43-46`). A `wait_indefinitely` drain at the frame boundary measures total queue completion (what the ROADMAP asks) but is coarser than per-submission-index waits. INFERRED: adequate for the profile; refine only if the drain number looks wrong on device.
4. **Hidden cubecl-internal sync points (INFERRED, NEEDS-DEVICE-TEST).** The staging-flush blocking poll every 64 pending writes (`stream.rs:826-847`) and `tasks_max` internal submits (`stream.rs:850-857`) are invisible to cam-burn-only hooks. Whether they fire per frame depends on upload burst size (the ~30 runtime param tensors + rectifier uploads could accumulate); if they do, `wait_ms` under-counts — the Option-A patch is the fix.
5. **Frame attribution of the deferred stats readback.** The stats `into_data` belongs to frame N-1's tensors but executes during frame N's window (`exec.rs:915-938`, `engine.rs:811-815`). Design choice: report `stats_ms` as its own column (frame-skew visible) rather than folding it into the current frame's `wait_ms`.
6. **Cross-engine comparability caveats.** (a) GPU-display handoff (`exec.rs:864-872`) makes `readback_bytes` 0 for display — the line must carry the `gpu_display`/`gpu_input` flags or runs won't be comparable. (b) tract's `wait_ms` excludes readback waits (`context.rs:1835-1841`); burn's per-source columns do not — and burn's `wait_ms` ALREADY FOLDS `display_ms` + `rect_ms` + `drain_ms` (+ unattributed), so the original "sum the columns" formula double-counts them (CORRECTED 2026-12-20, logic review finding 1). Sound comparisons: **`drain_ms` vs tract's `wait_ms`** (both are queue-completion polls; drain is coarser per risk 3), or **`(wait_ms + stats_ms)`** as burn's total same-frame GPU-sync cost vs tract's `wait_ms` PLUS tract's unreported readback waits (tract's known under-count). (c) `log::info!` per frame when on adds negligible but nonzero cost (tract does the same).
7. **Vendor-patch hygiene (for Option A).** Any `vendor/cubecl-wgpu` change must keep the existing softisp patches intact (AHB external memory, I32 kernels — `vendor/cubecl-wgpu/README.softisp.md`) and follow the §1.10 worktree rules (this worktree is docs-only; the patch would be a separate task).
8. **anw-side plumbing (phase-2).** The fill/pack polls live in `anw/` (different crate, reaches the device via raw-pointer `GpuHandles`, `worker.rs:1253-1261`); counting them needs a cross-crate accumulator seam — open design question: extend `cam_isp::engine::GpuEngine` vs a cam-burn pub fn. Phase-1 lines simply omit them (the anw worker's total frame wall time still brackets them).

---

## 7. As-built deviations from the §5 sketch (logic review, 2026-12-20)

The implementation follows §5's mechanical hook list with these deliberate additions/corrections (all confirmed sound by the read-only logic review):

1. **Gate latches BEFORE `BurnPipeline::new`** (`engine.rs`), not "next to `set_stats_stride`" as §5 placed it — `note_dispatch` fires inside the build (`runtime_graph.rs` `from_lowered` ← `exec.rs` ← `BurnPipeline::new`), so the §5 position would have been too late. Only-on latch (never reset in production), mirroring tract's `set_queue_timing(true)`.
2. **12th hook (beyond §5's list): gpu_input materialize readback** (`exec.rs` `begin_gpu_input` — `tensor.clone().into_data()` on first frame / resolution change): a real blocking device→host readback + sync point; bracketed with `note_wait` + `note_readback(shape·4)`. Not in §5's inventory; semantically sound and correctly gated (review finding 2).
3. **Rectifier feature upload hooked** (`model.rs` `infer` — histogram [1,256] + metadata [1,52] f32, ~1232 B): §2.3 listed it as an `upload_bytes` site but §5's mechanical list omitted it; the implementation adds `telemetry::note_upload(...)` so `upload_bytes` is not under-reported on rectifier-infer frames (review finding 3).
4. **`wait_ms` folding semantics** (deviation 5): `wait_ns = display + rect + drain + unattributed`; `stats_ms` stays a separate column. The §6 risk 6b comparison formula was corrected accordingly (finding 1) — `drain_ms` vs tract `wait_ms`, or `(wait_ms + stats_ms)` vs tract `wait_ms` + tract's unreported readback waits.
5. **Known nits — CLOSED 2026-12-21** (`ce13eb93`, branch `agent-burn-telemetry-nits`): `dispatches` staleness on the runtime-graph-build-failure fallback → `telemetry::reset_dispatches()` on the fallback arm (build-time, pre-frame — sound; the dual-engine overwrite stays the accepted artifact); the CPU-backend emit mislabel → the line is now backend-tagged via `BurnBackend::id()` (`burn_cpu`/`burn_vulkan`/`burn_wgpu timing:` — §4's format line below is superseded on the prefix token only; the 12 columns are unchanged); the free wrappers' `enabled()` guards → pinned by `free_note_wrappers_are_gated` under a shared cross-module `telemetry::test_lock()` that serializes it against the env-var test (the serialization seam this item asked for). The dual-engine overwrite nit is closed by item 6 below.
6. **Dual-engine separation + warm-up frame-0 suppression + flag-semantics note — 2026-12-21** (branch `agent-burn-telemetry-dual`, closes ROADMAP follow-ups 1–3 of the phase-1 landing):
   - **Per-engine accumulator slots** (follow-up 1): the single process-global `TIMING` became a bank of `MAX_ENGINE_TAGS = 8` slots (`telemetry::SLOTS`), keyed by a construction-order tag assigned in `BurnEngine::new` (`telemetry::next_engine_tag`; cam-burn does not know anw's worker index — separating the two ping-pong engines is all the tag has to do; tags 0/1 in production, construction order). A thread-local engine tag (`telemetry::scoped`, set/restore guard) routes the UNCHANGED `note_*` hook signatures to the owning engine's slot: the engine entry points (`process_frame`/`build`/`warm_up`/`begin_gpu_input`) scope themselves, and the engine-spawned threads carry the tag in their closure (the rectifier worker, scoped at thread start; the per-frame stats reader, captured from the spawning worker's scope at spawn). Every phase-1 hook site is reachable only through those entry points or those threads (verified site-by-site), so no call site needed a receiver — option (a)'s many-site change was not required. Hooks on an unscoped thread DROP as unattributed (never folded into another engine's line); `take_frame(tag)` is per-slot; the emit line gains a trailing `engine=<tag>` field — appended LAST so the column set/order stays stable for device-log parsing. The gate stays process-global (one marker profiles both engines — intended).
   - **Warm-up frame-0 attribution** (follow-up 2): `BurnEngine::warm_up` suppresses the engine's slot for the warm-up frame's duration (`telemetry::suppress`, per-tag flag consulted by the slot resolver) — the frame's contributions (forward/display/upload, and its deferred stats readback, which `BurnPipeline::warm_up` drains before returning) no longer pollute frame 0's line. Documented residual: a stats readback still running past the warm-up drain's 2 s deadline lands its `note_stats` after the suppression guard drops (frame 0).
   - **Flag value-semantics divergence** (follow-up 3): documented, NOT changed — §3 note + the `Flag` module doc (`cam-types/src/runtime_config.rs`): `SOFTISP_VK_TIMING=off` enables tract (`value != "0"`) but disables burn (`Flag` treats off/false/no as disabled); use `0`/`1` for cross-engine sessions.
   - **Tests:** the wrapper-guard pin now scopes a reserved test tag (without a scope the hooks drop as unattributed and the pin would pass vacuously); a new resolver test (`slot_resolution_separates_engines_and_drops_suppressed`) pins tag routing + suppression without flipping the gate (no `test_lock` needed: per-thread TLS, and only this test writes its tag's suppression flag). The local-instance accumulation test is unchanged.

---

**Assumptions (UNVERIFIED until a device run):** (i) the runtime graph replays the same lowered op list every frame, so op-count ≈ dispatch-count upper bound; (ii) `WgpuSetup.device/queue` (engine.rs:246, runtime.rs:395-406) is the same device/queue cubecl submits to (it is the setup the Burn `Device` was created from — `backend_device()`, engine.rs:336+; needs a device-run confirmation that a drain poll there observes the frame's work); (iii) tract's field semantics above are as cited (read from source, not run); (iv) no device numbers in §4 are measured — all ms figures are from prior docs, cited as such.
