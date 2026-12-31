# Project Roadmap & Outstanding Work

> Last updated: 2026-12-31. See [`AGENTS.md`](../../AGENTS.md) §11 for the canonical pointer.

- **LANDED `3b1f27e9` 2026-12-22 - engine capabilities are declared statically (ABI rev 4).** `engine_names_with`/`select_engine_with` used to call `create_fn()` for EVERY registered factory just to read capabilities, so once DirectVulkan loaded, every startup constructed it (minutes of Vulkan pipeline creation) even when burn/auto was selected - burn startup was blocked. `EngineCapabilities` moved to `cam-types` (`#[repr(C)]`) and is passed at registration; factories filter without constructing. Declared caps: every image engine (burn, tract, MNN a/b, CPU, DirectVulkan a/b, ONNX) = `image()`; rectifier = `{processes_frames:false, extracts_stats:true, applies_coefficients:true}`. Gate: fmt; cam-isp 1049/0/5 + clippy; cam-burn wgpu 98/0/2 + clippy; cam-vulkan 41/0; cam-mnn/tract/cpu/rectifier check; anw 194/0/1 + `--all-features` clippy. **The ABI bump requires a full core+engines rebuild before device use.**

## Status (2027-01-01) — MNN removal mapped; checklist + decisions recorded

- **PENDING — MNN removal (user decision: "Remove code+legacy, keep docs as history").** Fully mapped by a read-only prep pass against master `f4bdbc0e`: ≈330 files / ~80k+ LOC deleted (cam-mnn crate 146 files, `vulkan_isp/` tree, `cpp/old_tests/`, `cam-rust/tests/mnn_diag/`, cam-isp's MNN-only modules `mnn_io_plan.rs`+`upload_cache.rs`, tracked MNN artifacts, orphan examples, MNN scripts) + ~35 files edited (anw `mnn` feature/dep + 57 worker.rs sites + cfg blocks, cam-types `IspError::Mnn`, cam-ipa/cli `EngineBackend::MnnVulkan` cascade, ci.yml job deletions, four build scripts' `MNN_DIR`→`LIB_DIR` rename) + ~80 comment-only keeps. **Complete implementation brief with line refs, ordering constraints, gates, and all 11 decision points answered: [`docs/overview/MNN_REMOVAL_CHECKLIST.md`](MNN_REMOVAL_CHECKLIST.md)** (Q1 delete rust-lint-full + fold cam-vulkan into rust-lint; Q2 keep `MnnIspMin` — opset-mode, not MNN plumbing; Q3 defaults → Cpu/"auto"/"cpu"; Q4 bench_4k_to_fhd → direct_vulkan_a; Q5/Q6/Q7 delete vulkan_isp + old_tests + orphan examples; Q8 remove --allow-shlib-undefined; Q9 keep `t_mnn_*` names; Q10 keep test_mnn_heavy_profiler; Q11 keep parity comments). Reference branch `archive/pre-mnn-removal` @ `c0cb0be7` preserves all code. *Dependencies:* **queued behind W3** (both touch `anw/src/pipeline_runner/worker.rs` — W3's `flush_pending_display` changes land first); the checklist's ordering constraints keep the tree compiling at every commit.
- **NOTE — prep verified the clean crates:** cam-core, cam-hal, cam-hal-linux, cam-motion, cam-onnx, cam-disp, cam-native-android, cam-cpu, isp-rectifier, cam-rust/fuzz, models/, release.yml, train.yml need NO MNN changes; `output_stride` is confirmed NOT MNN-related (DisplayBlock field); the vulkan_loader is NOT MNN (comments only); `cam-rust/lib/**` is untracked (stale libMNN*.so there are local artifacts, optional rm).

## Status (2026-12-31) — Preview freeze diagnosed; liveness + native-AHB workstreams opened

- **ROOT-CAUSED (mechanism) 2026-12-31 — the 8-10 s preview freezes are a stuck AHB present/pack fence amplified by the reorder queue.** Device run on `699258ee0080`, user-confirmed "mostly frozen, brief moves" with screen ON + app foreground (so not SF throttling). Mechanism: one pack submission's fence took ~9.8 s (`pack_wait_ms=9.830`; deferred pack waits on the previous `QueueSubmission`) → the frame holding seq N never finished → `ReorderQueue::pop` (exact-next-seq, `reorder.rs:39-43`) blocked, queued `Done`s (N+1, N+2) sat in `pending` **holding their AHB slot leases** (`pending=2` frozen 8 s while `poll()` returned None at ~97 Hz) → both workers starved in `wait_ready` → `wait_free` hit `WAIT_FREE_DEADLINE=10s` → `retire()` closed the pending fence, unblocking the wait; frames flowed again. A late SF release callback fired ~10 s after submission (`buffer release overwrote a pending fence (212 -> 211)`). Not the render pass (gate passed: `gpu_display=1`, `readback_bytes=80`, `decode_image_ms` 4.5-25 ms), not screen-off, not the 250 ms fence drain, not worker errors. Full trace: [`docs/isp/20261231-preview-freeze-diagnosis.md`](../isp/20261231-preview-freeze-diagnosis.md).
- **LANDED `48935370` (W1) — reorder-queue gap resync: one stuck buffer can no longer freeze the preview.** `ReorderQueue` gains a staleness-bounded resync: when `next` is missing but later frames are queued past `RESYNC_STALENESS` (1500 ms), `next` jumps to the lowest queued seq (logged once per episode); frames arriving after a resync (`seq < next`) are dropped in `push()` — the `Done` drop releases the AHB slot lease; `poll()` releases the `queued` backpressure entry for a push-dropped frame. The bound was raised 300→1500 ms at verification: the worst *healthy* in-flight gap is ~1070 ms (slow full-inference frame + pack wait; logic-review construction), so 300 ms would have dropped healthy frames on ordinary completion skew; 1500 ms keeps ~430 ms margin while turning the 8-10 s freeze into a ≤1.5 s hitch. The deferred-pack coupling shrinks healthy gaps further, and a blocked presenter freezes the gap clock rather than elapsing it (no misfire on presenter stalls). Logic review verdict SAFE TO LAND (lease token-CAS safe on every drop path; `queued` accounting balanced across pop/push-drop/cancel; seq invariant airtight; no downstream seq-order dependency — `done.seq` is diagnostic-only). Gate (worktree, shared target): fmt ✓; anw lib **133/0/1** (5 new hermetic reorder tests: healthy path, fresh-gap no-resync, stale resync, late-drop, clear-reset); clippy `-D warnings` ✓. Supersedes the earlier "10.3 s single-frame stall" PENDING (same event, now diagnosed). *Dependencies:* none — landed independently of W2 (the fence root-cause cure). Doc [`docs/isp/20261231-preview-freeze-diagnosis.md`](../isp/20261231-preview-freeze-diagnosis.md).
- **PENDING (W1 follow-ups, discovered 2026-12-31/2027-01-01 by the W1 implement + logic review).** (a) **Hermetic `poll()`-level test**: assert `queued` decrements on the push-drop path (the only coverage gap — the reorder tests exercise the queue in isolation, not the mod.rs backpressure fix). (b) **Adaptive resync bound**: scale `RESYNC_STALENESS` to the observed frame period (or otherwise adapt) after device observation; revisit together with `WAIT_FREE_DEADLINE=10s` — shortening the deadline risks tearing a slot SF legitimately reads, so reason through the ring interaction first. (c) **`queued`-accounting invariant**: the worker takes `queued` before `tx.send` (worker.rs ~2089) and `poll()` decrements only on pop-or-push-drop — any future drop path inside the drain loop must decrement too or `QUEUED_CAP=2` throttles capture permanently; add a comment on `WorkerShared::queued` or a debug assertion (`queued ≤ in_flight + pending + rx`). (d) **Stale `cancel()` comment** (mod.rs ~320): "Pending frames were already dequeued from `queued` accounting" does not match `poll()`'s behavior (frames moved rx→pending are not decremented until pop); the subsequent `queued.store(0)` makes it moot, but the comment misleads. (e) **Optional**: inject a clock into `ReorderQueue` to drop the ~3.1 s of test sleeps. (f) **Device observation**: the resync log line (`reorder: seq N missing past 1500ms; resync to seq M`) is the readable signal the fix engaged — watch for it (and for gaps recurring just *under* the bound, which degrade liveness without freezing) during normal use; fold into the next device session. *Dependencies:* none; (b) benefits from W2's fence fix landing (the pathological gaps it targets should disappear).
- **DESIGN LANDED `f1ee15e9` (W2) — native-AHB audit + design: [`docs/isp/20261231-ahb-native-design.md`](../isp/20261231-ahb-native-design.md) (603 lines).** Key correction to the freeze diagnosis: **the acquire fence handed to SF is always `-1`** — `AhbFenceTokens::new(-1, -1, …)` at `slot.rs:239/824`; no fence is ever created on the output AHB path, so "acquire fence signals late/never" is falsified; GPU→SF sync rests entirely on the worker's pre-present `flush_pending_display()` wait completing promptly. Root-cause ranking for the ~9.8 s pack fence: **H1 (most probable)** GPU/driver-side stall on the shared in-order queue with the AHB external-image write path prime suspect (wgpu-hal relay semaphores serialize every submission; gralloc memory the compositor also references; pack fence + SF release went ~10 s late and resolved within ~50 ms of each other — one event; this device has a documented history of multi-second submit/present wedges, `20261219-postprocess-stall-diagnosis.md`); **H2 (plausible)** host-side wgpu-core lock block during the wait (demonstrated on this exact device 2026-12-19: `device.poll(Wait)` blocks on locks held by the inference submission path); **H3 (unlikely primary)** SF-side hold — the late release callback is a *consequence* of the freeze (latched-buffer semantics), not a cause. Recommended path: **Option A first** (bounded pack waits + stall watchdog — simultaneously the mitigation and the H1/H2 discriminator; no vendored change), then B1(c) (bounded single-pass write over the existing AHB-buffer import), with true zero-copy B1(a/b) (graph writes AHB memory directly — needs `GPU_DATA_BUFFER` on the image AHB + a Burn/cubecl external-output-tensor API) gated on device evidence. Option C (real acquire fence fd) is a documented dead end (Vulkan fences/semapohores aren't exportable as sync fds; `-1` + pre-present completion *is* the correct contract for this stack). *Dependencies:* W1 (landed) pairs with it; implementation is the next PENDING below.
- **LANDED `4944805e` (W3) — Option A stage 1: bounded pack waits + H1/H2 stall watchdog + ICD logging.** The unbounded `device.poll(Wait)` on the shared in-order queue (the freeze's stuck wait) is now bounded: `PollType::Wait{timeout: 500ms}` (env `SOFTISP_BURN_PACK_WAIT_TIMEOUT_MS` / prop `debug.softisp.burn_pack_wait_timeout_ms`); on expiry the timeout logs once per episode (shared `Cell` flag across valve+flush retries) and the frame is dropped instead of presented over an unfinished AHB. **Keep-on-timeout**: a timed-out pack KEEPS its pending entry (keep-alive tensor must outlive the in-flight pass — cubecl pool recycling) and is re-inserted FIFO for retry; `flush_pending` stops at the first timeout (in-order queue). **`Drop for GpuOutput` loops the bounded waits to completion** (logic-review fix: `TerminateWindow` rebuilds with the process alive + `WGPU_SETUP` OnceLock survives → a residual drop would return source pages to the pool the next engine reuses = UAF; wedged-GPU teardown hang is the pre-existing contract). `flush_pending_display -> bool` (IspEngine/GpuEngine default `true`; only BurnEngine overrides): worker releases the lease + `Done.ahb_dropped` on timeout; preview `render_once` keeps the last good frame (screen keeps SF's latched buffer) — **a stalled pack costs one frame, never a tear, never the pipeline**. Marker-gated H1/H2 watchdog (default OFF; env/prop/marker `SOFTISP_BURN_STALL_WATCHDOG`): inline non-waiting `PollType::Poll` probe on expiry — blocked (>100ms) ⇒ **H2** host-lock contention; fast-with-work ⇒ **H1** GPU/driver stall (caveat documented: in H2 the probe can block indefinitely; log appears late). ICD/adapter startup log (which driver handled the run — answers W2 follow-up (a)). Dead `DisplayCompletion`/`PackCompletion` handle retired (W2 follow-up (b) — resolved by retirement). `ENGINE_ABI_REVISION` 8→9 (vtable signature change across dlopen; fails closed **per-library** via `abi_revision_matches` — stale engines refuse registration with a warning, registry continues). `bench_4k_to_fhd` honors the drain bool (skip unlock/release on timeout instead of racing + reporting garbage). Gate (worktree, shared target): fmt ✓; clippy cam-types/cam-isp(rectifier+cabi)/cam-burn(wgpu)/anw `-D warnings` ✓; cam-burn wgpu **163/3/2** (3 new `drain_packs` tests pass; 3 = pre-existing parity reds); cam-isp rectifier **1060/0/5**; anw **133/0/1**; cam-isp all-features + cam-burn non-wgpu checks ✓; bench target compiles ✓. Verification-finding fixes: `drain_packs` `mut entries`; `#[allow(dead_code)]` + WHY on the RAII keep-alive field. Logic review: **LAND WITH FIXES** — all four recommendations applied (Drop loop, bench bool, `pack_wait_ms` telemetry note, watchdog caveat). *Dependencies:* design doc `f1ee15e9`; pairs with W1 `48935370` (landed). Doc [`docs/isp/20261231-ahb-native-design.md`](../isp/20261231-ahb-native-design.md) §4 stage 1.
- **PENDING (W3 device gate + follow-ups, 2027-01-01).** **Device gate:** rebuild core+burn (ABI 9 — stale engines fail closed per-library, harmless while burn runs), user reloads; on-device signals: the ICD line (which driver), the once-per-episode pack-timeout log, the watchdog's explicit **H1 vs H2** classification (enable: `touch /sdcard/download/softisp-burn-stall-watchdog` or `setprop debug.softisp.burn_stall_watchdog 1`), and W1's resync line. **Follow-ups (logic review + implement):** (a) stall growth is bounded by the stall, not MAX_PENDING — keep-alive set grows one pack/frame (~5 MB Words at 970×1296); an overflow policy needs cubecl-pool-semantics thought. (b) a host-fallback frame (stale extent / missing handle / undersized slot) landing during a stall episode is dropped with the timed-out pack's flush failure — conservative but a presentable frame is lost with a misleading reason; consider attributing it. (c) startup-stall degenerate case: `FirstPresent`/`FirstFrameShown`/`startup::report_once()` never fire when early frames are all dropped; the `frames=` heartbeat lags during drop episodes (cosmetic). (d) `PROBE_BLOCKED=100ms` is a heuristic — revisit after the first real watchdog run. (e) poison asymmetry (`flush_pending` returns `true` on a poisoned mutex; `keep_pending` drops with a warning) — worth a comment someday (effectively unreachable). (f) design-doc follow-ups (c) `wgpu_pack.rs` BLOB-path unbounded wait + (d) `diagnose_pack`/`ahb_probe` unbounded waits remain open (gated-off / trace-only paths). *Dependencies:* device gate needs the core+burn rebuild; (a)-(f) independent.
- **PENDING (W3 device evidence, mostly user-owned) — stage 3 evidence run:** Perfetto/systrace with Adreno/kgsl GPU + sync-fence tracking during reproduction (a submission visibly executing ~9.8 s ⇒ H1; GPU idle while `pack_wait_ms` accumulates ⇒ H2) and/or the ICD A/B (`SOFTISP_VULKAN_DRIVER=/vendor/lib64/hw/vulkan.adreno.so`, `ahb=yes` per the loader guide — staged Turnip vs vendor Adreno). The in-app watchdog (W3) is the cheapest discriminator and needs no tooling. *Dependencies:* W3 code landed for the in-app variant; systrace/ICD variants need no code.
- **PENDING (W2 follow-ups, discovered by the audit 2026-12-31/2027-01-01).** (a) `wgpu_ahb.rs:76-79` comment ("Mesa Turnip has dma_buf, not AHB") conflicts with the gate passing on-device — verify the active ICD (also answers which driver handled the freeze run). (b) ~~`PackCompletion`/`display_completion()` has no consumer in anw — wire it or retire the API~~ **RESOLVED by W3 `4944805e`: retired** (the presenter-side wiring is now the re-shaped "presenter-side DisplayCompletion wait" PENDING below). (c) `wgpu_pack.rs:132-136` (BLOB/data-buffer path) has the same unbounded `timeout: None` wait — same bounded treatment when that path is live. (d) `diagnose_pack` (`ahb_image.rs:1390`) and `ahb_probe.rs` submits also wait unbounded (trace-only). (e) AHB unlock fence out-param is null everywhere on the output path — the only possible source of a real acquire fd if one ever becomes needed; record the decision. (f) `repaint_last`'s SF-queue-flood gate (`preview.rs:1041-1046`) — same SF-contention family; examine while stage-3 traces run. *Dependencies:* (b)-(d) fold naturally into W3; (a)/(f) into the stage-3 evidence run.
- **NOTE — steady-state fps is inference-bound, unchanged by this diagnosis:** ~500-870 ms/frame (inference 500-667 ms, `gpu_ms` 165-205 × 2 workers on one in-order queue); a post-freeze burst showed 5.5 fps is achievable when nothing blocks. The realtime-redesign plan (A0-A3) remains the standing workstream for that gap.

## Status (2026-12-31) — IntWordPack render pass: Words→AHB zero-copy display (supersedes the staging)

- **LANDED `699258ee` — `write_display_int`'s per-row staging replaced by a single-dispatch render pass (`IntWordPack`).** `06fe55b3` fixed the bytes_per_row alignment crash (`3f4d624e`'s `copy_buffer_to_texture`, 970-px row = 3880 B % 256 ≠ 0 → wgpu validation error → panic-by-default error handler → SIGABRT) by staging tight rows into a padded-pitch buffer one `copy_buffer_to_buffer` per row (~1296 commands/frame) + one aligned copy — device-verified, but ~30 ms/frame of GPU work (`decode_image_ms`). This supersedes that staging with a fullscreen-triangle unpack render pass (the INT/`Words` counterpart of the float `DisplayPack`): **one dispatch** writes texels straight into the AHB `VkImage` (gralloc-backed), no row-alignment constraint, no per-row staging. Recovered from `357d7b69` (the original render-pass fix), rebased over `06fe55b3` whose staging it replaces (`padded_row_bytes` + its test removed as dead code). **Colour:** the shader swizzles the packed BGRA word (`B|G<<8|R<<16`) into the R8G8B8A8 image, so zero-copy is colour-correct with the **default `Bgra`** pattern — no `Rgba` calibration (unlike the raw copy). The `softisp-display-format=rgba` marker (set earlier for the raw-copy path) was **removed** so the render pass sees Bgra; a calibrated non-Bgra pattern would R/B-swap (follow-up below). Gate (worktree, shared target): fmt ✓; cam-burn (`wgpu,burn-runtime-graph`) **160/3/2** — the 3 are the pre-existing stale-generated-model parity reds, no new failures (160 not 161: `padded_row_bytes` + its test removed as dead); clippy `-D warnings` ✓. Doc [`docs/isp/20261231-intwordpack-render-pass.md`](../isp/20261231-intwordpack-render-pass.md). *Dependencies:* none; the device gate (decode_image_ms drop + Bgra colour) is the remaining step.
- **PENDING — pattern-aware zero-copy shader (discovered 2026-12-31).** The `IntWordPack` render-pass shader hardcodes the BGRA word layout (B=byte0), so zero-copy is colour-correct only for the default `Bgra` `DisplayPattern`; a calibrated pattern (e.g. `Rgba`) R/B-swaps. Make the shader read the configured pattern (uniform or baked at graph build) so `softisp-display-format` calibration works with zero-copy too. Supersedes the earlier "decide the zero-copy default display pattern" PENDING for the *default* case (Bgra now works via the swizzle); the calibrated-pattern case remains. *Dependencies:* the display-pattern feature (landed `79c62b37`); needs the pattern to reach `write_display_int`.
- **DEVICE GATE PASSED 2026-12-31 (render pass engaged, zero-copy confirmed, no crash).** Session loaded `libcam_burn.so: rev 699258ee0080`; `burn AHB image: imported 970x1296 as a render target` + `int pack 970x1296 (1257120 words)` logged, then every live frame: `gpu_display=1`, `decode_host_ms=0`, `readback_bytes=80` (the ~5 MB display readback is GONE). `decode_image_ms`: first pack frame 41-57 ms (pipeline creation), steady state **4.5-25 ms** (vs the staging's 15-48 ms); `decode_image_submit_ms` 1.1-2.8 ms. The single `gpu_display=0 / decode_host_ms=47` frame is the clean-shutdown host-decode path (`LostFocus → Pause → TerminateWindow` → "output AHB still leased by the presenter"), not a fallback. **User report: "a bit sluggish live frame"** — log diagnosis: steady state ~500-870 ms/frame (`frame took` lines: inference 500-667 ms dominant, `gpu_ms` 165-205 ms × 2 workers sharing one in-order queue) ≈ 1.2-2 fps — this is the KNOWN inference bottleneck (the realtime-redesign PENDING, A0-A3 stages), not the display path; the render pass removed its staging cost as intended. *Dependencies:* none — gate closed.
- **SUPERSEDED 2026-12-31 — the "10.3 s single-frame stall" is diagnosed** (the ~10 s was `input_stage` = the worker's `wait_ready` on a wedged AHB slot lease; full mechanism + fix workstreams in the 2026-12-31 freeze-diagnosis status block above). The `input_stage` sub-bracket instrumentation already existed and named it. *Dependencies:* folded into W1/W2 above.

## Status (2026-12-29) — Repo sync + branch cleanup

- **Repo sync/cleanup 2026-12-29 (late).** master 0/0 with origin (tree clean). Removed **39 stale local `agent-*` worktree branches** — 38 sat on the orphan 09-21 commit `145d5638` ("Wire dummy Bayer → pipeline → ANativeWindow display bridge", early-experiment, not a master ancestor) and one (`agent-iomem-dual`) on the orphan 12-20 commit `058d0150` ("dual-address io handles and layout extent consumption", superseded in substance by the landed fd-only zero-copy work but not an ancestor) — **both orphans preserved as tags, pushed to origin: `archive/dummy-bayer-bridge-0921`, `archive/iomem-dual-1220`** (delete the tags if the archives are unwanted). Deleted 2 fully-merged remote branches (`agent-burn-ir-default`, `agent-dlsym2`) per the landed-branch cleanup convention. **10 unmerged remote `agent-*` branches left in place** (other sessions' work: build-m0/m1, cam-vulkan-move, contracts-seam, dv-blocks, hygiene-batch, io-ahb-sidecar, isp-hygiene, mnn-cleanup, mnn-lint-clean — not this session's to judge). **3 old stashes left in place** (stash@{0} "pause AHB MNN migration before origin pull", 17 files +1308/−291; stash@{1}/{2} WIP on `59dea1a`) — they hold uncommitted work; removal needs user confirmation.

## Status (2026-12-29) — Configurable display output pattern (`DisplayPattern`) landed

- **LANDED `79c62b37` + `53920ec9` — configurable display output pattern, selected at the graph-build stage.** The display block hardcoded BGRA; a numbered enum `DisplayPattern` (`Rgba=0, Bgra=1, Argb=2, Abgr=3, Rgbx=4, Xrgb=5`, mirroring `BayerPattern`) now selects the packed display word's byte order at graph-build time, carried as an `i32` through `PipelineProfile.display_pattern` / `cam-core PipelineConfig.display_pattern` (build-time home, **not** `ProcessParams` — 61 exhaustive literals; the pattern is consumed only when composing the graph) and baked into the per-pixel `PackedRgb` pack: pattern-selected float weights for the low 24 bits (the byte-3 channel weighs 0 → exact in f32), then the byte-3 slot completed after the INT32 cast — fixed alpha word (`Bgra`/`Rgba`) or one-hot Conv extract + `BitShift <<24` (`Argb`/`Abgr`/`Xrgb`). Burn's runtime-graph display replacement carries it over via the new `IspBlock::display_pattern()` accessor (`DisplayBlock` overrides it → `Some`, verified — no silent revert to Bgra). Runtime knob: `/sdcard/download/softisp-display-format` marker (number 0-5 or name, `anw/src/app/display_format_select.rs`, profile_select idiom); **default `Bgra` is byte-identical to today's `isp.display_uint32_bgra`** (zero behaviour change until calibrated; asserted by `bgra_pattern_is_the_byte_identical_default`). **Key finding (the AHB crux):** the output AHB is a fixed `R8G8B8A8_UNORM` (`ahb_output.rs:10`) imported as `Rgba8Unorm` and raw-copied by `write_display_int` (byte0→R channel), so **only `Rgba` yields correct colour into the zero-copy path**; `Bgra` (the default, correct for the legacy host-blit `ANativeWindow` path) is R/B-swapped there. The knob is meaningful because the two presentation paths want *different* layouts — it is not "every pattern is correct." Gate (worktree, shared target, serialized): fmt ✓; cam-isp **1060/0/5** (`--features rectifier`, CI-exact) + **1037/0/5** (default) + clippy rectifier `-D warnings` ✓ + `--features cabi` check ✓; cam-core compiles ✓; cam-burn **126/2/1** — the 2 parity reds are **byte-identical on master `7a9824e8`** (pre-existing stale-generated-model, no regression; the count gap vs older "160/3" notes is `wgpu`/`vulkan` feature-gating); app-support + anw (`--lib --no-deps`, default `burn-dynamic`) clippy ✓; cross-crate ripple verified (`PipelineProfile` literals exist only in `profile/mod.rs` + `cabi.rs`, all carry `display_pattern`). `53920ec9` restores `stats_only: false` in the cabi `From<CustomProfile>` literal — a **pre-existing** `E0063` on master (`stats_only` was added by `4d5fda84`/`7efa4853` without updating cabi; CI never gated `cabi`). Doc [`docs/isp/20261229-display-pattern-configurable.md`](../isp/20261229-display-pattern-configurable.md). *Dependencies:* none for the feature; its colour-correctness on the zero-copy path is gated by the zero-copy-engagement PENDING (2026-12-28 late block) + the default-pattern decision below.
- **RESOLVED 2026-12-29 — `3f4d624e` zero-copy output path panicked the pipeline worker on device (discovered 2026-12-29, display-pattern device gate; root cause + fix + device-gate procedure: the consolidated "ROOT-CAUSED + FIXED + LANDED" entry below).** The `019d3fc5` lib push was the device's first run of the zero-copy `write_display_int` path (`3f4d624e` removed the `words.is_none()` gate in `exec.rs`, so the runtime graph's packed `Words` now take it); the device was stable on `7ba35288` (pre-zero-copy). Result: **SIGABRT — a Rust panic in the `PipelineRunner` worker** (symbolized backtrace: `thread_start → catch_unwind::<PipelineRunner worker> → __rust_panic_cleanup → __rust_foreign_exception → process::abort`), firing right after `cam_burn::ahb_image: imported 970x1296 as a render target`. **RESOLVED 2026-12-29 — root cause is NOT the ring lease: `write_display_int`'s tight `width*4` pitch violates wgpu's 256-B `COPY_BYTES_PER_ROW_ALIGNMENT` (970-px row = 3880 B, %256=40) → `UnalignedBytesPerRow` validation error → wgpu's panic-by-default error handler → abort; the bench's 1920-px width (7680 = 30×256) is accidentally aligned. Fixed by `06fe55b3` (padded-pitch staging for unaligned widths) — see the consolidated "ROOT-CAUSED + FIXED + LANDED" entry below for the full record, gate, and device-gate procedure.** The ring-lease `expect` hypothesis above (`worker.rs:~1781-1788`) is unconfirmed and superseded; it stays a device-gate watch item (if the gate still crashes, the lease path is next). **Workaround note: the `softisp-output-ahb-off` marker is no longer staged on the device; the active mitigation during diagnosis was `softisp-burn-gpu-ahb-off` (remove for the gate).** Still open from this entry: **flush the panic-hook buffer in `crashlog.rs` before `abort()` so the next crash carries its message** (the message was lost both here and in the 19:47 run — PENDING, anw-only). *Dependencies:* none; the device gate on `06fe55b3` is the remaining step. Found during the display-pattern device gate.
- **PENDING — decide the zero-copy AHB path's default display pattern (user call).** The fixed `R8G8B8A8` AHB + raw-copy `write_display_int` need `Rgba` bytes for correct colour, but the default is `Bgra` (correct for host-blit, R/B-swapped on zero-copy). Decide: default the zero-copy path to `Rgba` (a behaviour change) or keep `Bgra` + user calibration (`echo rgba > /sdcard/download/softisp-display-format`). Also correct `write_display_int`'s doc comment ("the words are already in `Rgba8Unorm` byte order" — true only for `Rgba`). *Dependencies:* ~~the zero-copy-engagement PENDING~~ **RESOLVED 2026-12-29** — the zero-copy path engages (`3f4d624e` gating + `06fe55b3` alignment fix, device gate pending); the decision is now unblocked and urgent (once the gate passes, the default `Bgra` is R/B-swapped on the zero-copy path). The `write_display_int` doc-comment correction landed with `06fe55b3`.
- **PENDING — `PipelineProfile` grew a mid-struct field without an `ENGINE_ABI_REVISION` bump (latent ABI hazard; discovered 2026-12-29).** `79c62b37` inserted `display_pattern` as field #38/44 of `PipelineProfile` — a struct that crosses the dlopen boundary inside `ChainRequest` (`cam-isp/src/engine.rs:353`), which the live app path passes via `build_from` (`anw/src/app/preview.rs:295,320`). Engines **override** `build_from` (burn/tract/vulkan/cpu) and interpret `req.profile` with their OWN statically-linked cam-isp copy (engine.rs:613-615: "as long as the descriptor layout matches") — an engine `.so` built before 12-29 would misread every field after `display_pattern` (`opset_mode`, `fuse_stages`, …). The MNN engine does NOT override `build_from` → the default `Err(Unsupported)` fails closed, so the stale device `libcam_mnn.so` cannot misread (it also cannot be rebuilt: `~/MNN` is gone). **Mitigation in force:** any core push must ship with ALL `build_from`-overriding engines rebuilt together (the 2026-12-29 redeploy does exactly that: core + rectifier/tract/cpu/vulkan/burn). **Proper fix (choose one, not done yet):** (a) bump `ENGINE_ABI_REVISION` 8→9 — entangled with S5, whose note ties rev 9 to removing the old `build` (still present at engine.rs:600; removing it breaks unmigrated MNN), so the bump should come WITH the S5 removal or a comment re-mapping; or (b) a loader-side layout fingerprint (size + key-offset hash of `ChainRequest`/`PipelineProfile` verified at registration) independent of S5; plus (c) a CI/gate note that any `PipelineProfile`/`ChainRequest` field change requires one of the two. *Dependencies:* (a) depends on the S5 decision; (b)/(c) independent — (b) touches anw's engine_loader + cam-types; (c) touches ci.yml. Discovered during the 2026-12-29 redeploy scoping.
- **cam-isp's `cabi` feature ungated by CI — FIXED, branch ready (discovered 2026-12-29).** `cargo check/clippy -p cam-isp --features cabi` was red on master (`stats_only` E0063, fixed by `53920ec9`), but the §3 cam-isp gate runs `--features rectifier` only, so a `cabi`-only break can reach master silently. **Branch `agent-cabi-ci-gate` @ `e1a40544` (pushed to origin; worktree `~/worktree/cabi-ci-gate`): one additive step in `rust-lint` after the clippy loop — `cargo check` + `cargo clippy -- -D warnings` `-p cam-isp --lib --features cabi`, mirroring the loop's ERRORS-counter style (the §9 `tee -a`/artifact pattern does not exist in the actual ci.yml — see follow-up below); `cabi = []` is a leaf feature (no companion feature, no external libs), `--all-features` deliberately avoided (pulls ort); YAML parse-validated; `summary.needs` already includes `rust-lint`.** **LANDED 2026-12-29 (`01b7ff6c`, rebased onto `c0cb0be7`+DV, ff-merged; worktree + branches removed): verification GREEN in the same serialized job as the DV gate — `cargo check -p cam-isp --lib --features cabi` ✓ + `cargo clippy ... --features cabi -- -D warnings` ✓ (expected green given `53920ec9`, confirmed); AGENTS.md §3 local-mirror wording applied in the same docs commit.**
- **PENDING — the Words→AHB copy leaves the AHB texture in `TRANSFER_DST` (discovered 2026-12-29 by the zero-copy-engagement study; reachable every frame since `06fe55b3`).** `write_display` ends in a render pass leaving `COLOR_TARGET` (the layout the presenter imports); `write_display_int`'s buffer-to-texture copy leaves `COPY_DST`, and only the trace-gated `diagnose_pack` hands it back. Confirm on the device gate's second (trace-OFF) run — a black/garbage frame without the trace marker would confirm — or add a `transition_resources` handback to `COLOR_TARGET` after the copy (cam-burn, ahb_image.rs). *Dependencies:* the `06fe55b3` device gate PASSED (trace ON); the trace-OFF steady state folded into the user's visual check — the presenter is a CPU blit reading AHB memory directly, so a correct preview resolves the layout question (a GPU-side presenter import would make the handback mandatory).
- **PENDING — wgpu error handling is panic-by-default in the engine path (discovered 2026-12-29 by the zero-copy-engagement study).** No error scope or uncaptured error handler is installed anywhere in the burn wgpu path, so ANY wgpu validation error panics the worker (SIGABRT) instead of falling back — that is why a 40-byte row-alignment miss took down the pipeline. A logging error handler (or scoping submits) would turn future validation errors into logged fallbacks. cam-burn scope (wgpu setup / `set_wgpu_setup` path). *Dependencies:* none; high value (the alignment bug was the first instance, not necessarily the last).
- **PENDING (minor) — the unaligned Words→AHB staging fill is one `copy_buffer_to_buffer` per row (≈height commands/frame; noted 2026-12-29 by the zero-copy-engagement study).** Fine at the current 2-3 fps; a shader-based Words→AHB pack (one dispatch) or a reused staging buffer is the optimisation if decode copy cost ever matters. *Dependencies:* only if the `06fe55b3` device gate shows `decode_image_ms` material.
- **ROOT-CAUSED + FIXED + LANDED 2026-12-29 (`06fe55b3`), device gate PENDING — Burn zero-copy image path SIGABRTed the pipeline worker on the first GPU-written frame.** Same crash as the entry above (the 19:47 HKT run, capture 1600x1200 → output 600x800, was the second independent observation; the first was the display-pattern gate's 970x1296 run). **Root cause (arithmetic, decisive): `write_display_int` copies with the tight `width*4` pitch — the device's 970-px row is 3880 B (3880 % 256 = 40) and the 600-px row 2400 B (2400 % 256 = 96) — violating wgpu's `COPY_BYTES_PER_ROW_ALIGNMENT` (256 B); wgpu's `default_error_handler` PANICS on the `UnalignedBytesPerRow` validation error (panic-by-default, no error scope installed) → `catch_unwind::<PipelineRunner worker>` → abort (SIGABRT, `panic = "abort"`).** The offscreen bench's 1920-px width (7680 B = 30×256) is accidentally aligned — which is why `3f4d624e`'s bench passed while every device width panics. The ring-lease `expect` hypothesis above is NOT confirmed and is superseded by this arithmetic; it stays a device-gate watch item (if the gate still crashes, the lease path is next). **Fix `06fe55b3` (branch `agent-burn-zero-copy-engage`, rebased + ff-merged onto `b28c7fa7`, worktree/branch removed): `padded_row_bytes(width)` rounds the pitch to the alignment; unaligned widths stage the tight rows through a padded-pitch `COPY_SRC|COPY_DST` buffer (per-row `copy_buffer_to_buffer`, 4-B alignment) then one aligned `copy_buffer_to_texture`; aligned widths keep the byte-identical fast path (no bench regression); the Words path now emits the trace + one-shot `diagnose_pack` (it never emitted the gate's `wrote WxH from tensor` signal before); hermetic test `padded_row_bytes_is_256_aligned_and_covers_the_device_widths`.** Gate GREEN (worktree, shared target, serialized): fmt ✓, clippy `wgpu,burn-runtime-graph` ✓, cam-burn lib **161/3/2** (the 3 = the pre-existing stale-generated-model parity reds, names identical; 161 = master's 160 + the new test). Verification finding fixed in-branch: `bytes_per_row` is `u32` in wgpu 30.0.2 (the u64 pitch casts at the boundary, sound by construction). Findings doc [`docs/isp/20261229-burn-zero-copy-engagement.md`](../isp/20261229-burn-zero-copy-engagement.md) (symptom → app-vs-bench gate table → root cause with registry citations → fix → device-gate procedure → follow-ups). **Mitigation during diagnosis: `/sdcard/download/softisp-burn-gpu-ahb-off` (host decode; app verified rendering at 20:02 HKT) — removed for the gate.** **DEVICE GATE PASSED 2026-12-29 ~22:44 HKT** (marker removed, `softisp-burn-image-trace` staged before launch): "imported 600x800 as a render target" → **"burn AHB image: wrote 600x800 from tensor 0+1920000 (#0…#60)"** every frame (the authoritative signal, new for Words) — **NO SIGABRT**; the same process then ran ~6 minutes to **1170 frames (~3.3 fps) with zero FATAL lines** (long-run stability); host-decode lines = exactly the 2 expected first-frame fallbacks (1/worker, steady state 0); stats honestly report "(zero-copy AHB: content unmeasured)" (no host bytes = GPU-written frames). The `burn_wgpu timing` telemetry columns (`gpu_display=1`/`decode_host_ms≈0`) need the `softisp-vk-timing` marker (default OFF, not staged) — the `wrote` trace is authoritative without it. **The trace-OFF steady-state check folded into the user's visual check**: the reload after removing the trace marker did NOT restart the process (stop intent didn't kill it; engine-time continuous), and the trace marker latches via OnceLock — on this device the presenter is a CPU blit reading AHB memory directly, so the TRANSFER_DST layout question (follow-up below) resolves visually; the marker is gone from disk, so the next real restart runs trace-OFF steady state. Colour may be R/B-swapped under the default `Bgra` (known crux; `echo rgba > /sdcard/download/softisp-display-format` for correct colour) — visual confirmation + the default-pattern decision are user-owned. logcat is unreadable from Termux (empty even for `-b crash`); the panic message was lost — the crashlog flush follow-up in the entry above makes the next crash self-describing. *Dependencies:* none — the code fix is landed and device-verified; only the user's visual check + pattern decision remain.
- **PENDING — `FATAL [panic] JavaVM singleton uninitialized: UninitializedJavaVM` fires on EVERY startup (caught; the app continues) (device run 2026-12-29 20:02 HKT).** Panic-hook line at ~4142ms (before first_frame_shown): "backtrace follows in logcat under tag 'softisp'" — logcat unreadable from Termux; the message exists in no anw/app-support source → a dependency crate (likely android_activity's JavaVM singleton). The worker-thread `catch_unwind` wrapper swallows it (process survives; a separate startup-time run on the same build logged the same line and still rendered). Identify the throwing site and guard or fix it (or document why it is benign). *Dependencies:* none.
- **PENDING — AGENTS.md §9 documents a CI log-capture pattern the actual ci.yml does not implement (discovered 2026-12-29).** §9 describes `tee -a` to `runner.temp` + `if: failure()` artifact upload (and `scripts/get_ci_logs.py` depends on those artifacts), but ci.yml has zero matches for `tee -a|upload-artifact|runner.temp|if: failure()` — no step uploads build logs on failure. Either implement §9's pattern across ci.yml or amend §9 ("trust the code" per §12). Discovered while mirroring style for the cabi gate; deliberately not fixed there (would touch every step). *Dependencies:* none.
- **PENDING — `rust-test-burn` is missing from the `summary` job's `needs` (discovered 2026-12-29).** A burn-job failure would not fail the CI summary (summary `needs` at ci.yml:~1069 checks `rust-lint` etc. but not `rust-test-burn`). Same class as the AGENTS.md §3 note that cam-burn is missing from the clippy loop. *Dependencies:* none; ci.yml-only. (The §3 loop also omits cam-burn + onnx-ir-burn-ir per the 2026-12-25 gate-gap note — fold all three into one `ci:` hygiene pass if convenient.) Note: `rust-lint-full` runs cam-isp with `rectifier` only — fine for cabi (no MNN dependency); revisit only if a cabi/MNN interaction ever appears.
- **PENDING — pattern-awareness gaps in the secondary display paths (discovered 2026-12-29; doc §Follow-ups).** (1) Burn plane-output fallback (`decode.rs::pack_display_words`/`pack_u8_into`) + the generated-model path still hardcode BGRA (maintenance paths only — they run when the graph emits float `Planes`); (2) cpu engine (`simd.display_output`) and cam-vulkan (RAW16→BGRA module) ignore the pattern — add support or document them as BGRA-only test engines; (3) MNN + non-`Bgra` pattern needs an on-device check of the primitive pack (BitShift/ReduceSum/Cast/Add on MNN Vulkan — the LITE TODO's UNKNOWN); (4) the §5 cleanup (decode→dumb transport, `wgpu_pack.rs` retirement) remains open — `wgpu_pack.rs`'s `DisplayPack` still backs `write_display`'s Planes→AHB render pass, so retiring it is a behaviour change beyond this feature; (5) `CustomProfile` (cabi) has no pattern knob — `From<CustomProfile>` hardcodes `Bgra`. *Dependencies:* none individually; (3) needs a device + the MNN libs.

## Status (2026-12-28, late) — Burn rotate double-rotation + DirectVulkan interpolated demosaic + Burn display stride shear

Continuation of the device-preview quality saga (after the green cast `96506225`). The stale `/sdcard/download/softisp-engine=direct_vulkan` marker (a Dec-22 DV-test leftover) was renamed to `softisp-engine.bak-dv-test-20261222`, so `engine_name()` now falls back to `auto` → the device runs **Burn** (the quality engine), not the test-only DirectVulkan. That switch exposed three defects, all fixed (the third surfaced when device-testing the first two):

- **LANDED `c1727882` — Burn runtime graph no longer double-rotates the display.** Device Burn preview came out landscape `1296x970` ("missing the rotate"). Root cause: rotation applied **twice** — the IR-IR runtime graph composes the full chain and (since `d7b223a7` lowered RotateBlock's Transpose/Gather to Permute/Gather) already rotates the display tail, but `BurnPipeline::new`'s runtime-graph branch still stored `rotate_mode=Some(3)`, so the host decode replayed the orientation again; `270°+270°≡180°` → pre-rotate landscape. Latent until now: pre-`d7b223a7` the rotate graph failed to build → generated-model fallback (no rotate) → host replay was the only rotation (correct). Fix: `rotate_mode: None` on the runtime-graph branch (graph owns rotation); generated-model fallback keeps it. Regression test pins `rotate_mode==None` when the runtime graph is active. Gate: `cam-burn --features wgpu,burn-runtime-graph --lib` **160 passed / 3 failed** — the 3 are the pre-existing `runtime_graph_matches_the_generated_models{,_at_frame_size,_on_wgpu}` parity reds (stale committed generated models, `tail=calibration` numerical divergence, unrelated to `rotate_mode`); fmt clean. Doc [`docs/isp/20261228-burn-rotate-double-rotation.md`](../isp/20261228-burn-rotate-double-rotation.md). **Device gate CONFIRMED 2026-12-29** — user reload: the upright `970x1296` frame; the graph's Gather/Permute reproduces `rotate_frame` upright on-device (output extent `970x1296`, capture `2592x1940`).
- **LANDED `66e594fc` + `e73d464e` — DirectVulkan interpolated demosaic removes the per-cell grid.** After the cast fix the preview still showed "many small grid/tile": the fused shader's demosaic is per-cell nearest-neighbour, and at the 2× preview downscale (rot270 composes to `sx=sy=2.0`) the window collapses to one 2×2 Bayer cell per output pixel (R=1 sample, G=2-avg, B=1 sample, no interpolation) → the three channels sit on three 2×2 sublattices → a fine colour mesh the EE laplacian amplifies. Fix: per-channel **bilinear over the CFA parity lattices**, evaluated at window cell centres and averaged (= fused with the box downscale, one dispatch, 16 taps/point), branch-gated to `wx,wy∈[2,4]` with the original box path kept for larger windows; mirrored across all four fused variants; `.spv`/`.inc` regenerated (glslc 2026.5 via Termux `shaderc` — the NDK glslc is x86_64-only). Bilinear chosen over MHCT/bicubic for the one-dispatch fused constraint (doc §3). Gate: `cam-vulkan --lib` **57/0** (hermetic — shaders not GPU-executed; confirms no Rust regression + `.inc` integration), glslc clean ×4. **Perf is the open question:** estimated ~1.5-2.5× slower at this geometry (unmeasured). Doc [`docs/isp/20261228-dv-demosaic-interpolation.md`](../isp/20261228-dv-demosaic-interpolation.md). *Dependencies:* device gate measures the real cost + confirms grid removal; DirectVulkan is test-only (`is_test_only_engine`) so this does not affect the normal Burn preview.
- **LANDED `7d17d219` — Burn host-decode writes tight when there is no AHB window (display stride shear fix).** Device-testing the rotate fix showed the upright 970x1296 preview **sheared/blocky (rows misaligned)** — a stride/padding mismatch. Root cause: the host-decode branch used the AHB's gralloc row pitch (`output_ahb.row_stride` = 5120B for 970x1296) as the decode stride whenever `output_ahb` was `Some`, but the FUSED runtime graph emits packed `Words` → the engine's AHB image/stage paths (which require `words.is_none()`) are skipped → the decode owns a host `MmapVec` (`output_buffer=None` → `output_slice=None`) that travels as `IspFrame.data` and the presenter blits **tight** (3880B/row). Wrote 5120, read 3880 → **1240B/row shear**. **Pre-existing** (stride selection from `42956d6c`, predates `c1727882`; the rotate fix only changed width 1296→970, turning a masked 192B/row shear into the dominant 1240B/row one — `c1727882` was correct, it exposed this). Fix: gate `ahb_stride` on `output_slice.is_some()` (decode actually writing the AHB window); no window → `display_stride` (0 on the device chain) → tight rows match the presenter; AHB-window path unchanged. Gate: `cam-burn --features wgpu,burn-runtime-graph --lib` **160/3** (same 3 pre-existing parity reds); fmt clean. Doc [`docs/isp/20261228-burn-display-stride-shear.md`](../isp/20261228-burn-display-stride-shear.md). **Device gate CONFIRMED 2026-12-29** — user reload (`libcam_burn.so` rev `7ba35288`): the frame is square, the shear is gone; ~100 frames clean, normal app pause/close (not a crash).
- **PENDING — Burn zero-copy never engages for the runtime graph → ~500ms/frame host readback (the real Burn perf problem).** Both GPU display paths (AHB image pass `exec.rs:~1323`, staged `GpuDisplay` `exec.rs:~847`) gate on `words.is_none()` (float `Planes`), but the runtime graph's `packed_display_block` always emits packed `Words` → every runtime-graph frame falls through to host readback (`decode_host_ms` 65-234ms, `gpu_display=0`). Re-confirmed by the stride-fix diagnosis: the worker leases the AHB slot + opens the GPU window every frame, but the AHB is **never written** for packed-word output (wasteful). A GPU `Words`→AHB write (or emitting `Planes` to reach the existing pack path) restores zero-copy — the dominant Burn perf cost (`decode_host_write_ms` 15-230ms/frame). *Dependencies:* the stride fix (`7d17d219`) lands first (correctness before perf); unblocks the Burn perf chase (A-stage roadmap). Found by the rotate-fix subagent, re-confirmed by the stride-fix subagent. **UPDATE 2026-12-29: PARTIALLY ADDRESSED by `3f4d624e` (zero-copy GPU output path for ISP decode — `write_display_int` Words→AHB buffer-to-texture copy; offscreen bench decode 750→327ms, "all frames take the zero-copy image path"), BUT the same-day DisplayPattern doc + line-10 dependency note still report the runtime-graph app path NOT engaging (host-blit live).** Contradiction unresolved → dispatched 2026-12-29: branch `agent-burn-zero-copy-engage` (worktree `~/worktree/burn-zero-copy-engage`, subagent) to trace the app path (worker-passed params vs bench params, `want_display`/`output_buffer`/`output_format`/`gpu_output` gating, decode.rs divergence), fix inside cam-burn, findings doc `docs/isp/20261229-burn-zero-copy-engagement.md`; anw-side needs reported, not edited. **DEVICE UPDATE + RESOLUTION 2026-12-29: the contradiction is resolved — the gating was already fixed by `3f4d624e` (the app path satisfies every image-path gate exactly like the bench); the DisplayPattern doc / line-10 "does not engage" claim was accurate about the DEVICE (the path engaged, panicked, and the workaround kept host-blit live) but STALE about the code. The device SIGABRT was the wgpu 256-B row-alignment panic, fixed by `06fe55b3` (see the consolidated crash entry). The engagement PENDING is therefore RESOLVED-pending-device-gate: after the gate confirms `wrote WxH from tensor` + `gpu_display=1` on-device, mark this done.** *Dependencies:* stride fix landed ✓; `06fe55b3` landed ✓; device gate user-owned (procedure in the crash entry).
- **PENDING — DV demosaic perf: measure on device; tap-skip-optimize (~8-10 taps at scale 2) or reconsider if ~1.5-2.5× is unacceptable.** DirectVulkan is the perf-ceiling engine, so a quality fix that costs 1.5-2.5× needs a real measurement before it is accepted. The subagent noted half the 16 taps have zero weight at exact scale-2 (uniform-branch skip → ~8-10/px). *Dependencies:* the DV device-gate measurement above.
- **LANDED `9370bf82` 2026-12-29 — Burn `neural CCM ... not usable` warning + black frame fixed.** Root cause: when the neural CCM prediction failed `is_usable_ccm`, `predict()` replaced `output.ccm` with the controller CCM but KEPT the neural WB gains — the RGB→WB mapping then ran with invalid neural WB gains, producing NaN values clamped to zero → a black frame. Fix: `predict()` no longer replaces `output.ccm`; `tuned_params()` checks `is_usable_ccm(&ccm)` and picks the pair coherently (neural CCM + neural WB, or controller CCM + controller AWB). Gate: cam-burn wgpu lib 160/3/2 (the 3 are the pre-existing stale-generated-model parity reds), clippy `-D warnings` clean, fmt clean. *Dependencies:* none.
- **Note — parity reds are now 3** (`runtime_graph_matches_the_generated_models`, `_at_frame_size`, `_on_wgpu`), all the stale-committed-generated-model class; the existing "regenerate/re-scope the committed Burn models" follow-up (below, 2026-12-25 block) unblocks all three.

## Status (2026-12-28) — DirectVulkan WB plane-order fix (device green cast)

- **LANDED `96506225` — DirectVulkan orders AWB-fallback WB gains by bayer pattern (device green cast).** The preview screenshot measured G=191/R=111/B=119 (green-dominant 70.7%, R≈B) on the GBRG sensor. Root cause: `DirectVulkanPlan::params()` built `wb` from the AWB fallback with the hardcoded RGGB per-site order `[g[0],g[1],g[1],g[2]]`, while the fused shader indexes `wb[site]` by physical CFA site (TL/TR/BL/BR, `raw16_bgra.comp:240`); anw never sets `bayer_gains`, so the fallback ran every frame — on GBRG the R/B gains landed on the green sites (green over-boosted by their average ×1.635) and the G gain on R/B. The `white_balance: false` plan flag was a red herring (informational; the shader applies `wb` unconditionally, no WB bit in `flags`/`config_y`). Fix: pattern-aware `cam_isp::bayer_planes::gains_by_plane` — the same helper Burn/tract/MNN already use (byte-identical for RGGB, so only non-RGGB sensors change). New regression test `awb_fallback_orders_wb_gains_by_bayer_pattern` (GBRG order + RGGB identity; the existing params test set `bayer_gains` explicitly and bypassed the fallback). Gate (worktree, shared target): fmt ✓, clippy cam-vulkan `-D warnings` ✓, cam-vulkan lib **57/0** (new test verified by name); parallel read-only logic review per §1.10: **LAND as-is** (all four fused shader variants match the physical-site convention; every AWB source is `[R,G,B]`; the test fails pre-fix; no golden can move) — its findings are the three PENDINGs below. Doc [`docs/isp/20261228-dv-wb-plane-order-green-cast.md`](../isp/20261228-dv-wb-plane-order-green-cast.md). *Dependencies:* none for the fix. **Device libs rebuilt + pushed from `f608050d` 2026-12-28** (scoped `./build-test-libs.sh --engine vulkan` + core; 21 libs in `/sdcard/download`, `libcam_vulkan.so` md5-verified against `target/`; the other engines are code-unchanged since the device's `d7b223a7` set, so re-pushing them is inert). Remaining gate is user-owned: `./shim-debug.sh reload` + re-shoot the same scene; a residual cast would point at the `blc` site-order PENDING below (or the scene itself), not at this fix.
- **PENDING — `blc` has the same site-order class on BOTH producers (widened 2026-12-28 by the logic review, which refuted the "presumably site-ordered" assumption).** The shader indexes `blc[site]` by *physical* site (`raw16_bgra.comp:240`, same line as `wb[site]`), but (1) anw's per-frame producer is documented channel-order — `black_level()`: "Black level per Bayer channel `[R, Gr, Gb, B]` reported by the sensor" (`anw/src/camera/mod.rs:657-658`), passed straight into `blc_values` (`anw/src/pipeline.rs:74`) — and (2) the `isp_params` fallback `[i.blc.r, i.blc.gr, i.blc.gb, i.blc.b]` is channel-named too. On GBRG all four slots misplace when black levels are non-uniform; CpuEngine consumes `blc_values` in channel order (`apply_blc_wb_raw`), so CPU is right and Vulkan wrong on the same field. Impact limited by uniform/zero sensor black levels (`black_level()` returns zeros when the sensor reports none; the app log does not print the values), but it is the device path. Fix shape: pattern-normalise at the `plan.rs` boundary (or fix the producer); same one-line-fix class as `96506225`. *Dependencies:* none (independent of the landed WB fix); findings doc §6. **FIXED + LANDED 2026-12-29, branch `agent-dv-param-hygiene` (rebased `8dc0e2d8` + `e9c5bb1a`, ff-merged onto master `c0cb0be7`; worktree + local/remote branches removed): `8dc0e2d8` adds `blc_by_plane` in `cam-vulkan/src/plan.rs` (channel→physical-plane reorder, Gr = green in R's row convention, RGGB identity) applied to both producer paths in `params()` + regression test `blc_values_are_reordered_by_bayer_pattern` (GBRG both paths + RGGB identity); producers stay channel-order, CpuEngine untouched. Gate GREEN (worktree, shared target, serialized with the cabi gate): fmt ✓, clippy `-p cam-vulkan --lib -D warnings` ✓, lib tests **58/0** (57 base + 1 new, verified by name), the C++ `.inc` rebuild covered by the cam-vulkan build.rs compile in the same gate. The new CPU/Vulkan non-RGGB blc divergence is the follow-up below. Device gate for both fixes rides the next DV device run (user-owned).**
- **PENDING — CpuEngine's `apply_blc_wb_raw` green heuristic is canonical only for RGGB; the DV plan boundary now diverges from it on non-RGGB (discovered 2026-12-29 by the blc-fix logic).** `cam-isp/src/isp_ops.rs:153-163` places green at TR → `blc[1]`/Gr, *any other* green → `blc[2]`/Gb — on GBRG (the device pattern) both green planes get Gb and Gr is never used; on BGGR the greens swap; on GRBG TL gets Gb instead of Gr. The landed DV fix (`blc_by_plane`) uses the row convention (Gr = green in R's row) for ALL patterns, so CPU and Vulkan diverge on non-RGGB when Gr≠Gb black levels. If CPU/Vulkan parity on non-RGGB matters, align the CPU arm (or both onto a shared `cam-engine-common::bayer` helper). Distinct from the `bayer_gains`-conventions entry below (gains, not blc). *Dependencies:* none; needs a CPU-block edit (different workstream scope).
- **PENDING — fused shaders read the Bayer pattern from the unmasked `config.y` word (latent; review finding 2026-12-28).** `raw16_bgra.comp:251` compares the whole word to 0..3, but bits ≥2 carry `DV_Y_*` stage selectors (LDCI shift 2, bilateral 10/18, AC 20-22, black-crush 23; `sys.rs:227-241`) — any selector set makes `p ≥ 4`, extraction falls to the BGGR else-branch, and site breaks for every pattern (RGGB included: R/B swap). FUSED is unaffected (all selectors false; verified `profile/mod.rs:453-527`), but HEAVY/PRO chains via DirectVulkan would silently mis-render. Fix: `p = params.config.y & 3u` in the shader(s) + `.spv` regen — its own change, do not fold into the WB landing. *Dependencies:* none; untested today (`test_direct_vulkan_new_stages.rs:244` uses pattern 0, no LDCI). **FIXED 2026-12-29 in the same branch (landed as `e9c5bb1a`): `params.config.y & 3u` in all four fused variants (`raw16_bgra`, `raw16_bgra_image`, `raw16_bgra_strided`, `isp_image_in` — the only unmasked pattern reads; the Rust mirror `sys.rs` was already correct) + `.spv`/`.inc` regen via Termux `shaderc` glslc 2026.5 (invocation byte-reproduced the committed artifacts pre-change; post-change +1 `OpBitwiseAnd` per shader via `spirv-dis`, `.inc`==`.spv` bytes, `_LEN` updated). No Rust-side test exists for a shader-only mask (honest gap) — **device gate PENDING**: an offscreen/device run with a selector set (e.g. LDCI on, GBRG) on the HEAVY/PRO-via-DV path, which FIX 2 protects but has never been rendered. *Dependencies:* lands with the blc fix above; the selector render check rides the next DV device run (user-owned).**
- **PENDING — `ProcessParams.bayer_gains` has two incompatible cross-engine conventions and no doc comment (latent; review finding 2026-12-28).** Physical-plane (TL,TR,BL,BR) in burn/tract/mnn/vulkan vs RGGB-channel `[R,Gr,Gb,B]` in `CpuEngine` (`cam-isp/src/cpu.rs:383-388` default fallback consumed through `apply_blc_wb_raw`'s channel mapping). Identical for RGGB, divergent for non-RGGB; no caller crosses engines today (`manager.rs:209` uses neutral `[1.0;4]` + hardcoded pattern 0). Fix: document the contract on the field (`cam-isp/src/engine.rs:199`) and reconcile or gate the CpuEngine arm. Related info: `plane_channels`'s `_ =>` arm silently maps pattern ≥4 to BGGR — `plan.rs` clamps, but future direct `gains_by_plane` callers don't; **`blc_by_plane` (`cam-vulkan/src/plan.rs`, landed 2026-12-29 in `agent-dv-param-hygiene`) is now a second unclamped direct caller, deliberately consistent with the adjacent `gains_by_plane` call** — the clamp decision above covers both. *Dependencies:* none; API-hygiene only.
- **PENDING — `*_spv.inc` header comments credit "glslangValidator" although the artifacts have been glslc-regenerated since `e73d464e` (provenance nit, discovered 2026-12-29).** Either update the label on the next regen or have the generator record the actual tool (`glslc` 2026.5 via Termux `shaderc`; the NDK glslc is x86_64-only). *Dependencies:* none; fold into any future shader regen.

## Status (2026-12-25) — Display tail runs at the tail extent (A3a runtime fix) + aspect-fit post-CCM downscale

- **LANDED `8fde808d` + `c27a3c24` (rebased onto C5 `290ecaec`)** — the display block is the tail (last block, presented artifact); the post-CCM downscale is the stage that sets the extent the tail runs at. Two fixes, doc [`docs/isp/20261225-display-tail-extent-and-downscale.md`](../isp/20261225-display-tail-extent-and-downscale.md): (1) **Resize extent** — onnx-ir 0.22's Resize `infer_types` is `same_as_input`, so the Burn lowerer trusted the *input* shape and compiled every real downscale to an identity (A3a's display ran at the demosaic extent, 32x24 not 16x12). The lowerer now derives the extent from the `sizes`/`scales` operands (`floor(scale*input)`, MNN's arithmetic), fixing A3a and `RgbDownscaleBlock`'s sizes-based Resize alike. (2) **Aspect-fit downscale + universal `AdaptiveDownscaleBlock`** — `post_ccm_downscale` aspect-fits the longest edge to the cap at any ratio (drops the exact-integer-gcd rule; MNN-safe via `AdaptiveDownscaleBlock::out_dims`); `AdaptiveDownscaleBlock` is the tail block for every *real* downscale (LITE's identity working-size stays `RgbDownscaleBlock` — its declared `sizes` input `rgb_downscale_block_sizes` is the committed model's contract); `spec.rs` tolerates the now-stale generated input (warn on the runtime graph, hard error on the generated-model path). Gate (post-rebase onto C5): cam-burn 120/5 (A3a passes; the 5 are pre-existing — 2 parity/stale-model, 1 Gather/rotate, 2 extent/test-helper), cam-isp 1053/0, cam-engine-common 97/0, anw 123/0, clippy/fmt clean. **C5 `build_from` routes through `build_blocks` → `push_core_stages`, so these changes stay on the executed path.** Supersedes the A3a entry's "exact-integer factor" note (line ~3319): the tail now aspect-fits.
- **Extent test-helper DONE — two sessions, merged** — `processes_every_{output_format,supported_profile}` fed an undersized frame to the generated-model chain, whose Resize target (`rgb_downscale_block_sizes`) is read at run time, so the display ran at an extent no input produced. A concurrent session's `d489e52f` generalized `build_pipeline` to `canonical_blocks_at(kind, WIDTH, HEIGHT)` (build follows the test sensor, not a hardcoded 64x64) and gave `no_stats_chain_runs_without_stats_outputs` its own explicit 64x64 pipeline; this session's `3063c61c` set the `mod.rs` test sensor (`WIDTH`/`HEIGHT`) to the canonical 64x64 so the model runs at its native geometry (frame 64x64 -> demosaic 32x32 -> display 32x32, assertions hold). Merged result: build at WIDTH=64, consistent + cam-burn green on those two.
- **LANDED `a445ee46` + `6b43b1d6` + `86835bd3` 2026-12-26 (gate restoration, pre-existing C5/A3c gaps)** — three red gates on master, all pre-existing (cam-burn is not in the §3 clippy loop and the landing sessions did not run the workspace fmt): (1) C5 landed 6 files fmt-dirty (cam-burn/engine, cam-core/hal_bridge, cam-isp/contracts+cpu, cam-tract/engine, cam-vulkan/engine); (2) C5 left two unused imports in cam-burn/runtime_graph (`BlockOpsetMode`, `PipelineProfile` — the main code spells the opset fully-qualified); (3) A3c (`90c4ddbe`) moved the ISP-param alias usage into runtime.rs, leaving mod.rs's `VignettingBlock` + 13 `*_ALIASES`/`ccm_matrix_aliases` imports unused, and left proto.rs fmt-dirty. The §3 fmt gate (`cargo fmt --all -- --check`, ci.yml:55) was red. Fixed: `cargo fmt --all` (`86835bd3`, mechanical, incl. A3c's proto.rs) + dropping the unused imports (`a445ee46` runtime_graph; `6b43b1d6` mod.rs). `cargo clippy -p cam-burn --lib -D warnings` and the fmt gate are both clean again. **Gate-gap follow-up: the §3 clippy loop omits cam-burn and onnx-ir-burn-ir — add both so their lints gate at land time (this is why these unused imports + fmt-dirty files reached master).**
- **PENDING follow-ups** (deps in the doc §5): (1) regenerate/re-scope the committed Burn models — the parity tests compare the stats-tap (`aux_hook_out/out`) against the runtime's int32 packed display — unblocks the 2 parity reds; (2) **DONE — LANDED `d7b223a7` 2026-12-27**: lower `Gather` (rotate flip) in onnx-ir-burn-ir/burn-ir — Gather (1-D indices, data-shaped output) + Permute lowered and executed in the runtime-graph interpreter; the app-chain rotate runtime-graph test is green with two focused unit tests (gather flip, permute transpose); (3) LITE + real tail downscale on the *generated-model* path needs the committed LITE model regenerated (depends on (1)); the runtime-graph path already tolerates the stale entry.

## Status (2026-12-21, session-recovery batch) — SIGTERM recovery; burn-gpu-output gate GREEN + device build; C1 cut done; dv-stages rescue running

- **Session lost and rebuilt** (02:17 recovery): the prior session died via a chain — the "DirectVulkan remaining stages" subagent failed on a provider TLS error (`UNABLE_TO_GET_ISSUER_CERT_LOCALLY`, 00:39), then the parent hit `kilo` auth failures (01:41–01:44) and was SIGTERM'd. State reconstructed from `opencode-stable.db` + git + this file; the dv-stages worktree's uncommitted scaffolding was recovered and a rescue subagent dispatched (`ses_d6b49f85cf`, handoff entry below).
- **Stale branches removed** 2026-12-21 (worktrees + local branches deleted): `agent-mnn-io-phase-a`, `agent-mnn-extraction-design`, `agent-present-blit` (LANDED `66ca7e04`), `agent-mnn-extract-c1` (LANDED `3bc677b7`), `agent-burn-forward-perf` (LANDED `25a00796`+`ac7ed002`), `agent-mnn-extract-c2` (LANDED `b922fcd1`+`955054c8`+`826de009`+`a9a573b1`). A **concurrent session** landed C1, present-blit, forward-perf (validating this session's telemetry-conflict resolution — `note_upload` counts only real uploads), C2, and the memoization double-run test (`cc67500a`) while this session ran; this session owns **dv-stages + burn-gpu-output** per the triage.
- **C2 regression found + fixed (both sessions, independently)**: C2's span move deleted `link_direct_vulkan()` + `link_onnxruntime()` from `cam-isp/build.rs` while their `main()` call sites stayed — every `--features direct_vulkan` / `ort` build broken on master (the C2 gate never enabled those features; CI's local combos missed it too). Fixed by the concurrent session (`f9dc38dc`, verbatim restore — verified against `21afb60a`); this session diagnosed the same breakage from the dv-stages rebase conflict minutes earlier. **Gate-gap follow-up**: no local/CI combo exercises `direct_vulkan`/`ort` compile gates — add one (deps: none; candidate: a `direct_vulkan`-feature clippy+check step, the feature has device relevance via the cam-vulkan engine + `DIRECT_VULKAN=1` builds).
- **burn-gpu-output gate GREEN** 2026-12-21 (rebased onto `2df08815`, serialized job): fmt ✓; clippy cam-types ✓, cam-burn default+wgpu ✓; cam-types 60/0, cam-burn 83/0/1; anw `--all-features` clippy ✓ **after** the `PresentFrame` arity fix (`2bc585f0` — the branch's 8th `present()` parameter tripped `too_many_arguments`; the pre-landing verification had only run `cargo check`, which does not run lints) + anw lib 139/0/1. **Device build + push running** (`build-test-libs.sh --core-only` from the worktree, shared target via symlink); user-owned visual gate after (`softisp-burn-image-trace`).
- **MNN extraction C1 DONE + LANDED**: the rescue subagent's C1 draft (`agent-mnn-extract-c1` @ `e60d0249`, 15 files) was verified, adapted and landed by the concurrent session as `3bc677b7` + `4b9a1fec` (full gate record + 6 follow-ups in the extraction entry below; known gap: cam-mnn lib-TEST link needs the CI `rust-test-mnn` step). C2 is the next cut, based on master with C1 in.
- **Environment gaps discovered (2026-12-21)**:
  - `~/MNN` is GONE (present 2026-12-20 per the retraction note above; gone 2026-12-21 — user-side removal/move, cause unknown). The `mnn` feature still compile-gates locally via build.rs's archived-wrapper fallback (`cam-rust/lib/aarch64-v8a/libmnn_wrapper.a`, "check-only; do not ship"); a real MNN build (runtime libs, converter) needs the tree restored — user-owned.
  - `cam-rust/lib/` + `cam-rust/cam-isp/lib/` (MNN runtime libs + the archived wrapper) are **gitignored/untracked** → fresh worktrees lack them → any worktree `mnn`-feature build fails at the wrapper compile until they are copied from the main checkout (done for `burn-gpu-output`; the C2 subagent confirmed the landed `cam-mnn/build.rs` keeps the `abi_dir`-relative fallback, so the staging requirement survives the cut). Candidate follow-up: document the copy step in the worktree setup notes or ship a `scripts/stage-worktree-libs.sh` (copy + the shared-target touch/clean preamble). The C2 subagent also recorded: example counts are **46** declared mnn-gated `[[example]]` entries (not the plan's 47) + 2 undeclared auto-discovered ones (`bench_e2e_pipeline`, `bench_unified_argb`) — C3's list.
  - Shared-target poisoning observed twice in one session (main-checkout clippy refreshing path-independent fingerprints → a worktree gate falsely passed, then a false `E0599` on a branch-only trait method). Reinforces §1.10: **no main-checkout builds while any worktree verification is pending or running**; touch+clean immediately before every worktree gate; one serialized job at a time.

## Status (2026-12-20/21, late batch) — verbose filter + burn telemetry + MNN zero-copy phase A landed; single-engine audit assured; extraction design refreshed

- **Verbose log filter LANDED** (`a0fabf75`, anw-only `crashlog.rs`): 25-crate
  `WORKSPACE_MODULES` whitelist narrows DEBUG/Trace to workspace modules before
  both sinks; INFO+ always pass; anw lib **132/0/1**. Unblocks the cold-start
  attribution run (user-owned).
- **Burn telemetry phase-1 LANDED** (`ab63eceb` + `7b58a637`): 14-field atomic
  accumulator + gated per-source hooks, `SOFTISP_VK_TIMING` default OFF, one
  `burn-wgpu timing:` line/frame (the prefix is now backend-tagged — `burn_wgpu timing:` since `ce13eb93`; see the nits-closed entry below); cam-burn lib **83/0/1**, clippy + feature
  combos clean; logic review LAND-WITH-FIXES (all 11 deviations confirmed;
  findings 1–3 fixed in-branch — corrected tract comparison formula, rectifier
  upload hooked, 12th hook documented in design §7). Device A/B validation
  user-owned (`softisp-vk-timing` marker).
- **Single-engine activation audit: ASSURED.** Exactly one image-engine TYPE is
  active per session (two same-type instances by design — stats-on A / stats-off
  B, shared controller); the rectifier is capability-excluded from the image
  path. Registration ≠ instantiation; no restart/rebuild path constructs a
  different type; `restore_engine` (MNN snapshot) has zero production callers;
  the candidate loop is first-success-sequential with a test-only-fallback
  assert. Nuances recorded: N1 (capability probe instantiates every factory per
  `Preview::new`, incl. rectifier-ONNX-through-tract load — cold-start suspect),
  N2 (registry rectifier unconsumed by anw; neural controller lives inside
  BurnEngine only), N3 (dormant `softisp_anw_init` C ABI).
- **MNN zero-copy phase A LANDED** (`593c6f41` + `b545881f` + `23b0c8d5` +
  `8483384f`, ff-merged): gate GREEN (rectifier lib **1023/0/6** incl. 29 plan
  tests, clippy rectifier **and mnn** clean, 94-executable compile gate);
  logic review **LAND** — should-fixes (Burn's fd-size guard, `output_ahb`
  conflict rejection) + nits landed in-branch. **`~/MNN` verified present: the
  `mnn` feature compiles locally** (~30 s) — the "MNN tree missing" claim is
  retracted; the executor gained a local compile+clippy gate. Phase B stays
  BLOCKED on the AHB-pointer/fd-import gap (anw-only, does not gate the
  extraction cut).
- **HAL fallback controller LANDED** (`334e48da` + `dea2269f` + `5a0ae7d4`,
  ff-merged; handoff branch removed after landing): gate GREEN (cam-tract
  34/0/0, anw 139/0/1, clippy + all-targets); logic review **LAND** — the
  feed-site comment now states the blend dynamics (a flag-on run is NOT pure
  HAL 3A: engine A's stats feed keeps writing the shared controller; AWB is
  two EMAs at alpha 0.15, the CCM overwrite is pulled 85% back toward the
  CCT-derived model). Device validation user-owned (`softisp-hal-controller`
  marker; interpretation note in the entry).
- **MNN extraction CUT NEARLY DONE** — design refreshed (`0155e0e4` + `50e2079f`,
  docs-only: Strategy A kept, X4-X7 collapse into one atomic C1-C4 cut);
  **C1 LANDED** (`3bc677b7`: buffer stack + integration bridge → cam-mnn);
  **C2 LANDED** (`b922fcd1` + fixes: engine stack + FFI + C++ wrapper +
  build.rs MNN span → cam-mnn; cam-isp's `mnn` feature deleted; two review
  blockers fixed — the CI doc-tests hole pre-landing, the live
  ort/direct_vulkan build.rs regression post-landing);
  **C3 LANDED** (`5108e18f` + review-items + gate-fixes: 39 tests + 5 examples
  → cam-mnn, 41 examples deleted, 23 probes kept ungated, 57 self-gating attrs
  removed — zero `cfg(feature="mnn")` left in cam-isp/cam-mnn; §9.5 primary
  design rejected by Cargo, fallback landed; ci.yml fully reconciled with a
  blocking cam-mnn compile gate; the gate surfaced four findings fixed in
  `d88ecbe1` incl. the stale-API `probe_ahb_input_ds` removal and runtime
  dlopen AHB resolution); **C4 LANDED — THE CUT IS COMPLETE** (`9949c8d9`,
  docs/comments-only: stale-citation sweep, both READMEs, plan §9.5/§9.2/§9.9,
  AGENTS §2/§3/§4, 15 living docs, the ORT gate combo). The MNN code now lives
  entirely in `cam-mnn`; cam-isp's `mnn` feature is gone. See the extraction
  entry for the full sequence + follow-ups.
- **Engine probe cost study LANDED** (`94943074`, docs-only): the N1 suspect is
  VERIFIED REAL AND EAGER (10 factories per `Preview::new`, incl. every
  background→foreground cycle; the rectifier's tract ONNX load is NOT lazy);
  recommendation: **measure first** (one INFO timing line around
  `candidate_names`, folded into the user-owned attribution run), then
  descriptors-at-registration (ABI rev 3→4) if significant; the zero-ABI
  registry-cache fallback recorded. *Dependencies:* the measurement folds into
  the cold-start attribution task.
- **forward-perf memoization test LANDED** (`cc67500a`): double-run byte-identity
  (ndarray + wgpu, both green — the wgpu run executed on this host) closing the
  review's test-gap follow-up.
- **Hazard recorded**: `cargo clippy -p cam-burn --all-features` (the
  `onnx-import` feature) deletes the tracked `src/generated/pipeline_*` files
  before the known pipeline_heavy burn-std panic — worktree corrupted mid-batch,
  recovered via `git restore cam-rust/cam-burn/src/generated/`. Never run
  `--all-features` builds of cam-burn until build.rs regenerates into OUT_DIR.

## Status (2026-12-20) — Bayer scene generator M1 landed

- Landed `agent-bayer-scene-generator` (8 commits, rebased onto `e0a9569d`;
  worktree + branch removed): `cam-isp` gains `src/scene_generator.rs`
  (synthetic + captured scene sources, slow deterministic tone/color/WB
  variation, direct-file capture spec for the M2 shape),
  `tests/test_scene_generator.rs` (10 hermetic tests), and
  `examples/scene_offline_loop.rs` (engine-agnostic auto test loop + JSONL
  monitor; compiles without `mnn`). Corpus imagery gitignored
  (`fuzz/testdata/sensors/*` + `.gitkeep`); `test_golden_image.rs` corpus
  tests now skip gracefully when the corpus is absent instead of panicking.
- Subagent died mid-run (background-service TLS error); the main agent
  completed, verified, and landed the draft. Design record graduated to
  [`docs/isp/20261220-bayer-scene-generator.md`](../isp/20261220-bayer-scene-generator.md).
- Verified: fmt + clippy `-D warnings` clean; cam-isp lib 987/0/6 (+4 inline),
  test_scene_generator 10/0, test_golden_image 6/0, example check +
  `--tests --no-run` compile gate clean. M2 (device RAW capture, user-owned)
  + M3 (device loop + enhancement analysis) pending.

## Status (2026-12-20, evening batch) — io extent contract; memfd link fix; AHB slot extent + layer teardown

- Landed `52c13892 feat(cam-burn): consume the io layout extent and format`: Burn's
  `io_mapped_params` fills `width`/`height` only when the caller left them zero
  (input handle first, output fallback) and maps `layout.format` to
  `output_format` only from the default and only for exact counterparts
  (`Rgba8888→Rgba`, `Rgb888→Rgb`). Verified: clippy 0, cam-burn 73/0 + 1 ignored.
- Landed `19dba9f1 fix(cam-types): resolve memfd_create at runtime with a syscall
  fallback`: the symbol resolves via `dlsym(RTLD_DEFAULT, "memfd_create")` with a
  raw `syscall(SYS_memfd_create)` fallback, so test binaries touching `isp_io`
  (cam-types/cam-tract/cam-burn) link at API 24 (bionic exports the symbol only
  from API 30). Closes the memfd link PENDING.
- Landed `4f60a56a fix(anw): size the output AHB slot to the presented frame
  extent`: the display slot follows the ISP output extent (1:1 presentation per
  the user decision), not the capture geometry — the preview no longer occupies
  only the top-left corner of an oversized slot. Device confirmation pending
  (user-owned rebuild + relaunch).
- Landed `9064d61a fix(anw): hide the AHB layer once the surface owns the
  window`: the direct-AHB `ASurfaceControl` layer is hidden when the wgpu
  swapchain takes over, fixing the two-previews artifact. Device confirmation
  pending (user-owned relaunch).
- cam-isp examples/tests MNN gating landed `162ef79e` + `c6ac9b46` +
  `30f13c1f` (required-features gating + the rectifier-only compile gate).

## Status (2026-12-20) — fd-only `IspIoBuffer` simplification landed

- Landed `ec5d7a9c refactor(isp)!: simplify IspIoBuffer to a flat fd-only handle`
  (rebased off the `agent-zero-copy-api-simplify` worktree; worktree + branch removed).
- `IspIoBuffer` is now a flat fd-only handle (`fd`/`len`/`layout`/`backing` +
  acquire/release): the `IoMem` enum (`Ptr`/`Fd`) and `offset` are removed; an
  external mmap/Ptr buffer is memfd-ified at the boundary
  (`IspIoBuffer::memfd`) so the engine only ever sees an fd — the copy is
  acceptable but must be logged, per the user's fd-universal policy.
- Host-fallback fd reads use `libc::pread` directly, NOT procfs
  `/proc/self/fd/<n>` reopen — procfs reopen is Permission-denied (os error 13,
  SELinux) on Android/Termux, device-confirmed; `File::from_raw_fd` is still
  avoided (it would close the caller's fd).
- Collision merged: another session's `f8112afe` (AHB row stride) landed in the
  same files (`cam-types/isp_io.rs`, `cam-burn/engine.rs` `io_mapped_params`);
  the rebase kept both sides — the mmap host path AND
  `.with_row_stride(buffer.layout.stride)` on the Device `AhbBinding`s.
- Verified post-rebase: cam-types 60/0, cam-tract 32/0 (golden
  `0x29d5e7f9d85ff925` held through the io seam), cam-burn 71/0/1, cam-isp
  983/0/6, cam-burn `--all-targets`, clippy `-D warnings` ×4, fmt.
- Unblocks the held zero-copy API/client work (the `bdc3a145` hold condition).

## Status (2026-12-20) — AHB output row stride honored

- Landed `f8112afe fix(anw,cam-types,cam-burn): write AHB output rows at the real row stride`.
- The slot now reads the gralloc row stride (`AHardwareBuffer_describe`),
  `AhbBinding::row_stride` carries it additively, the CPU window length is the
  strided span, and the Burn display decode writes each row at its stride
  (`io.layout.stride` feeds it through `process_with_io`).
- Verified: clippy 0 (cam-types, cam-burn), cam-types 58/0, cam-burn 70/0 + 1
  ignored, anw `--no-default-features` check clean (pre-existing warnings).
- Remaining: device confirmation (rebuild deployed) and the tight-packed stats
  readback diagnostic.

## Status (2026-12-20) — IspIo wrapper landed; Burn is the first consumer

- Landed `3e5b7771 feat(cam-types,cam-isp,cam-burn): non-breaking IspIo wrapper with Burn as first consumer`.
- `IspIo { input, output }` lives in `cam-types::isp_io`; the object-safe default
  `IspEngine::process_with_io` delegates to `process()` for empty io and returns
  an explicit `Unsupported` error for non-empty io on engines that do not consume
  it (never a silent no-op).
- `BurnEngine::process_with_io` maps host `Ptr` → `input_buffer`/`output_buffer`,
  device `Ptr` → the `*_ahb` bindings, and fence tokens only when losslessly
  representable; `ProcessParams` and its 61 exhaustive literals are untouched.
- Verified: fmt, clippy `-D warnings` (cam-types, cam-isp+rectifier, cam-burn),
  cam-types 57/0, cam-isp 983/0 (6 ignored), cam-burn 69/0 (1 ignored), and
  cam-burn `--all-targets`. cam-isp examples remain MNN-gated (pre-existing).
- Discovered follow-ups recorded in the zero-copy PENDING block: the `IoMem`
  dual-address gap, the `decode.rs` stride bug, and the MNN-gated examples.

## Status (2026-12-20) — AGENTS.md consistency cleanup

- Landed `docs(agents): fix contradictions and stale facts in AGENTS.md`.
- Fixed: `origin main` → `origin master` (§1.4); force-push exception now requires
  explicit coordination (§1.5); rollback scoped to the task worktree and a named
  commit instead of a blanket `git checkout -- .` (§1.3); Phase-2 scratch notes
  no longer compete with the ROADMAP as the durable tracker (§1.6).
- Refresh: removed the stale "Session created" date and corrected the control
  intent component to `com.softisp.camera.ShimActivity` (§1.7); §2 layout now
  lists `anw/`, `android-shim-app/`, `vendor/`; §4 no longer pins an outdated
  crate list.
- Generalised: the Pi-harness-only sections (§1.8, §1.9, §7) are marked as such;
  the hardcoded subagent model is replaced by "default model unless the user
  names one" (§1.10); "DO NOT WAIT FOR THE USER" now excepts user-owned device
  actions; "legally forbidden" → "strictly forbidden"; the inspect-before-edit
  rule reads the relevant parts of very large files; a harness-approved temp
  directory is allowed alongside `.tmp/`.

## Status (2026-12-20) — display AHB is an RGBA image, imported as a texture

- **Branch `agent-ahb-image`** (`perf(ahb): allocate the display AHB as an
  RGBA image and import it as a texture`): the display slot is now
  `AHARDWAREBUFFER_FORMAT_R8G8B8A8_UNORM` at real width/height (capacity
  `w*h*4`), not a BLOB — a BLOB handed to SurfaceFlinger built an
  ExternalTexture of (capacity*4, 1) over the 16384 limit and ANR'd the app
  (root cause in `docs/build/PRESENT_TRIALS.md`). Usage keeps
  `CPU_READ|CPU_WRITE` (the engine's CPU-window decode still fills the slot)
  and adds `GPU_FRAMEBUFFER|GPU_SAMPLED_IMAGE`; `GPU_DATA_BUFFER` is gone.
- The presenter imports the AHB as a `VkImage` texture on its own device
  (`wgpu_ahb::import_ahb_texture`, wrapped via wgpu-hal's public
  `texture_from_raw` + `TextureMemory::Dedicated`) and the WGSL samples it
  (`texture_2d<f32>` + linear sampler; letterbox/rotation math kept). The
  packed-u32 storage-buffer shader is removed; the dump still writes the same
  packed words (texture-to-buffer copy, de-padded).
- Channel order: the display pack still emits BGRA words, so the shader swaps
  R/B with a `TODO(ahb-image-followup)`; the follow-up is switching to the
  existing RGBA-native `OutputFormat::Rgba` arrangement. Path B
  (`ahb_display`) is displayable now but shows R/B-swapped colours until then
  (SurfaceFlinger reads the AHB directly — no shader to swizzle).
- The GPU storage-buffer pack path is gated on `slot.is_image()` with a
  one-shot log (it needs `GPU_DATA_BUFFER`); the CPU output window path is
  unchanged. Containment kept: `IN_FLIGHT`, `SlotLease` release before
  present, bounded polls, trace stages, `FAILED` retirement.
- New doc: [`docs/isp/20261220-ahb-display-image.md`](../isp/20261220-ahb-display-image.md)
  (design, wgpu-hal 30.0.2 API verification, assumptions, blockers).
- **Verification pending the main agent** (shared target dir): fmt done;
  `clippy -p softisp-anw --all-features`, `test -p softisp-anw --lib`, then
  the on-device run (surface trace; Path B fallback must no longer ANR).

## Status (2026-12-19) — CCM/AWB warning storm fixed at the root

- Landed `c6d2643d fix(isp): separate CCT mean state, drop no-op feasibility
  scale, calm CCM logs`, implementing fixes 1-4 from
  [`docs/isp/20261219-ccm-warn-storm.md`](../isp/20261219-ccm-warn-storm.md):
  `set_onnx_awb_gains` / `update_from_hardware` now smooth `awb_gains`, leaving
  `avg_*` as pure channel means (the 2000 K CCT pin is gone); the CCT reset is
  sticky across the same call's re-estimation; the no-op AWB-feasibility row
  scale is deleted and the routine spread trim reports the advisory
  `CCM_SPREAD_LIMITED` instead of `CCM_DIAGONAL_EXTREME`; `CcmGuard` logs WARN
  only for a genuine identity fallback (throttled 1/s) and debug for routine
  trims, only when the matrix changed. `CCM_AWB_UNFEASIBLE` was removed.
- Verified: fmt clean, clippy `-D warnings` on cam-isp (`--features
  rectifier`), `cam-isp` 976 passed / 0 failed / 6 ignored, `cargo check -p
  cam-burn --features wgpu,burn-runtime-graph`, `cargo check -p softisp-anw
  --all-targets`.
- Left out deliberately: refitting the quadratic CCM (spread > the 0.55 limit
  at every CCT) or raising `MAX_OFF_DIAGONAL`; a consumer for the advisory
  `CCM_SPREAD_LIMITED` bit.

## Status (2026-12-19) — presenter device isolation POC (surface path)

- **Landed branch `agent-presenter-isolation`** (`perf(wgpu): isolate surface
  presentation on its own wgpu device`): the `isp-present` thread now owns a
  separate `wgpu::Instance`/adapter/`Device`/`Queue`, so a wedged
  `vkQueuePresentKHR` can only hold its own device lock, never the inference
  device's `command_indices`. On device the presenter device, surface and
  prewarm all succeed (~290 ms) and frames keep flowing.
- **Follow-up (branch `agent-presenter-isolation-2`):** the inference device
  cannot import the staging AHB from `anw` - wgpu is statically linked in both
  `libsoftisp.so` and `libcam_burn.so`, and `as_hal` compares `TypeId`s that
  never match across the `.so` boundary (`AHB GPU import unavailable: AHB
  import needs a Vulkan device`). The surface path now skips that import: the
  engine writes the packed frame into the AHB CPU window, the worker unlocks
  it and hands the `AhbView` to the presenter, whose own device imports it and
  copies it into the swapchain image. `wgpu_pack::pack_bounded`/`PACK_WAIT`
  are removed; `pack` is unchanged for the non-surface AHB path.
- Containment is kept: a wedged presenter leaves `IN_FLIGHT` set and retires the
  surface path; the AHB/CPU present path keeps the preview alive, and the
  worker never blocks on the presenter (zero-timeout slot acquisition).
- **TODO (zero-copy output):** now that the display AHB is a valid RGBA image
  (`GPU_SAMPLED_IMAGE|GPU_FRAMEBUFFER`, gralloc rejects adding
  `GPU_DATA_BUFFER`), let the Burn engine write the display tensor into the AHB
  on the GPU from inside `libcam_burn` (its own wgpu copy is self-consistent, so
  no cross-`.so` import is needed) instead of decoding to the CPU and memcpy'ing
  through the CPU window. The presenter already imports the same AHB as a
  texture, so the handoff would become fully zero-copy. Blast radius: cam-burn
  output path + the `output_ahb` contract in cam-isp; needs a device test to
  confirm the engine-side image import and the GPU write are visible to the
  presenter device.
- **TODO (zero-copy input):** the matching input-side goal for Burn - bind the
  camera AHB as the input tensor on the GPU instead of staging a host copy
  (the worker currently de-interleaves/uploads; `input_ahb` and the GPU input
  window are the existing partial steps, see `docs/isp/20261219-zero-copy-architecture.md`
  and the `input zero-copy` item in `docs/performance/BURN_PERF_OPT_PLAN.md`).
  The camera AHB is vendor-owned (its usage flags cannot be chosen by us), so
  this needs the engine-internal import path and a device test for format and
  fence compatibility.
- New doc: [`docs/isp/20261219-presenter-device-isolation.md`](../isp/20261219-presenter-device-isolation.md)
  (design, `.so`-boundary rationale, sync, residual risks, assumptions).
- **Verification pending the main agent** (shared target dir): fmt done;
  `clippy -p softisp-anw --all-features`, `test -p softisp-anw --lib`, then the
  on-device run with the surface trace to confirm the presenter-device AHB
  import.

## Status (2026-12-19) — camera in-flight cap; post-inference stall pinned to wgpu surface wait

- Landed `ef9a45f2 perf(camera): cap in-flight frames and hand off AHB before stats`.
  Both workers now acquire a single in-flight permit (cap 2) and skip capture while
  the presenter queue is non-empty, with a throttled `capture throttled` warning;
  a `queued` counter tracks frames sent-but-not-polled and is decremented on poll
  and reset on cancel. `Done` is still sent on every assigned sequence, so the
  reorder queue cannot stall on a dropped seq. The camera input AHB continues to
  be released immediately after `engine.process()`.
- Verified centrally: `cargo fmt --all -- --check`, `cargo clippy -p softisp-anw
  --lib --no-deps -- -D warnings`, `cargo check -p softisp-anw --all-targets`, and
  `cargo test -p softisp-anw --lib --no-fail-fast` (97 passed, 0 failed, 1 ignored).
  `--all-features` clippy is blocked locally by the missing MNN tree
  (`MNN_generated.h` not found); CI builds MNN and runs that gate.
- New analysis: [`docs/isp/20261219-postprocess-stall-diagnosis.md`](../isp/20261219-postprocess-stall-diagnosis.md).
  The device stall is deterministic: both workers finish `process()` but no `Done`
  reaches the presenter. Neither `surface pack:` log line appears, so the worker
  blocks before `presenter.present()` — in `configure_surface()`'s unbounded
  `device.poll(wait_indefinitely())`, which can never see the device idle while
  cubecl worker/rectifier threads keep submitting. The AHB mitigations above are
  inert in the affected config (`input_ahb=false`, `output_ahb_off=1`), so a
  follow-up bounds every present-path GPU wait and adds a throttled handoff log.
- Runtime experiment to disable the surface path via
  `/sdcard/download/softisp-burn-surface-off` was abandoned: the installed shim
  APK could not be relaunched from the shell. App lifecycle is user-owned
  (AGENTS.md §1.7); no force-stop/clear was attempted.
- On-device confirmation of the bounded poll: the `surface pack: format …` line
  now appears (it never did before), but the workers still wedge before
  `surface pack: submitted` — inside the Vulkan swapchain (`get_current_texture`
  or `queue.present`), where a poll timeout cannot reach. With the surface path
  disabled by marker, the CPU present path runs the full pipeline: ~4.3 fps at
  1600×1200 with two workers (`present` 46–50 ms per frame), `pending=0`, frames
  continuously delivered.
- Landed `b2f289ed fix(wgpu): retire the surface path when a presenter wedges,
  bracket the acquire`: the presenter mutex is taken with a 1500 ms deadline and
  a process-wide flag retires the surface path on timeout, so one wedged worker
  cannot stop the other from handing off frames. On-device it logged
  `surface presenter busy for >1500ms; retiring the surface path` and worker 1
  continued; the reorder queue still held seq 0 from the wedged worker 0
  (`pending=1 frames=0`), and the in-flight cap throttled capture as designed
  (`capture throttled (in_flight=1, queued=1, cap=2)`).
- Landed `102d29c6 chore(wgpu): marker-gated stage trace for the swapchain
  present path` (enabled by `/sdcard/download/softisp-surface-trace`): one-shot
  `surface trace:` lines around create_surface, capabilities, configure, poll,
  process-create, resize, dims upload, acquire, submit and present name the
  exact blocking call in the next test.
- Debug lifecycle: `am start` was refused after a stopped run because the stop
  intent blocked joining a wedged worker before `Activity.finish()` ran.
  Landed `0ced69f1 fix(shim): finish the activity first and bound the
  stop-intent cancellation` — finish() first, then cancel on a helper thread
  with a 5 s bound, then exit. Verified: fmt, host clippy and
  `cargo check -p softisp-shim --target aarch64-linux-android`.

## Status (2026-12-19) — burn engine perf optimization plan

- **New doc:** [`docs/performance/BURN_PERF_OPT_PLAN.md`](../performance/BURN_PERF_OPT_PLAN.md) — a
  read-only audit + ranked backlog of the burn engine (burn_vulkan / burn-wgpu) performance gap
  vs mnn_vulkan (167–178 ms vs 87–95 ms per 1920×1080 LITE frame, ~1.85×; 5.5–7 s cold first frame).
  Covers: current state (cited from the ROADMAP burn_vulkan item and
  `docs/isp/20261210-burn-vulkan-vs-mnn.md`), phase attribution (upload ~14, enqueue ~12, decode
  stats ~77, frame ~20, rectifier predict ~52 at stride 1 / ~26 at stride 2), a 12-item ranked
  backlog (GPU display pack / compositor handoff, background rectifier + cadence, stats cadence,
  u8 quantize, JIT/PipelineCache, opt-level measurement at APK settings, host scratch pool, CPU
  blit removal, sync fd ordering, zeroing audit, input zero-copy, wgpu-surface presenter),
  burn-specific vs shared levers, exact verification commands, and risks (opt-0 test profile
  inflating host columns, DCE regression / warp grid/LUT must not be made constant, fp16 range
  guard, rectifier stride default stays 1, no fence-wait by Vulkan).
- **Verification pending the main agent** — docs-only change, no Rust code touched; main agent
  runs the plan's §5 gate (fmt/clippy/tests, cam-burn check, doc tests, `perf_critical_path`
  probe with `PERF_FRAMES=40 --features mnn`, `bench_engine_backends`) before landing.

## Status (2026-12-19) — tract PackedRgb display corruption: root cause + fix

- Root cause pinned and fixed. The primitive `PackedRgb` display pack shifted the
  *fractional* float channels by their byte weights and truncated once at the Cast, so
  the R/G terms' fractional parts (`255·R·65536`, `255·G·256`) bled into the B/G byte
  slots — per-pixel iid noise on exactly the channels the device showed (R smooth, G/B
  speckle). The on-device CPU-plan A/B had already refuted the earlier "tract-wgpu
  kernel / stale device memory" assessment (identical corruption on `plan ready on
  Cpu`), pointing at the shared graph, not a backend.
- Fix (`cam-isp/src/blocks/display.rs`): a per-channel `Floor` between `Mul(255)` and
  `Mul(pack_w)`, quantizing each channel to an integer byte before the shift — matching
  the fused `isp.display_uint32_bgra` shader and `anw/src/wgpu_pack.rs`. Burn runs the
  same composed graph through the ir-ir path and `onnx-ir-burn-ir` had no `Node::Floor`
  arm (it hit `UnsupportedOp`); added the one-arm lowering to `FloatOperationIr::Floor`
  (Burn IR has the op natively; burn-wgpu executes it — burn's own display packer uses
  it), so both engines are satisfied.
- Tests: `lite_packed_rgb_smooth_gradient_stays_smooth` (discriminator) +
  `lite_packed_rgb_binary_pattern_is_deterministic` (cam-tract); golden re-filled to the
  corrected bytes (mean ≈ 189.7, was the corrupted ≈ 147 — the old golden had been
  re-filled while the bug was live, pinning it); `floor_lowers_to_burn_floor`
  (onnx-ir-burn-ir). Also cleared a pre-existing `needless_range_loop` clippy error in
  `cam_types::CcmParams::lerp` (committed on master by the decoupling move, blocking the
  gate; math unchanged).
- Verified: cam-tract 27/27, cam-isp 964/0/6 (`--features rectifier`, the CI gate),
  cam-types 57/57, onnx-ir-burn-ir 12/12, dependent sweep (cam-engine-common 46,
  cam-core, cam-onnx 2, cam-motion 6) all pass; clippy `-D warnings` clean on cam-isp /
  cam-types / onnx-ir-burn-ir; `cargo fmt --all -- --check` clean.
- Analysis record:
  [`docs/isp/20261218-tract-display-corruption.md`](../isp/20261218-tract-display-corruption.md)
  ("Confirmed root cause and fix"). On-device confirmation pending: rebuild + relaunch;
  the speckle guard should log `display output is smooth` on both plans.
- Follow-up 1 (display.rs): defensive `Clip(0, 255)` after the per-channel `Floor`
  in the primitive PackedRgb per-pixel pack, so `floor(v*255)` can never bleed into
  the next byte if tone leaves [0,1]. New initializers `DisplayBlock/clip_min`
  (0.0) and `DisplayBlock/clip_max` (255.0); matches `anw/src/wgpu_pack.rs` and
  burn's `pack_display_words`. A no-op on well-formed graphs, so the cam-tract
  golden checksum is unchanged. Verified: cam-isp `--features rectifier` 966/0/6,
  cam-tract 27/27, clippy + fmt clean; tests
  `packed_rgb_per_pixel_pack_clamps_before_weighted_sum` and
  `packed_rgb_per_pixel_pack_emits_clamp_constants` in
  `cam-isp/src/blocks/display.rs` `mod tests` (the subagent's UNVERIFIED drafts
  carried two type errors — an `Option<usize>` vs `usize` compare and a
  `Vec<Vec<u8>>` destructured as a tuple — fixed during central verification).
- Follow-up 2 (display.rs): the `can_pack_two_pixels()` Conv branch has the same
  fractional-bleed class, but its Conv weight (`[1,4,1,2]`, ci=4) is
  shape-incompatible with the 3-channel RGB display input — the opt-in path is
  dead code beyond the bleed and was never exercisable. Left UNCHANGED (a proper
  fix needs a rework, disproportionate for an unused path). Proposal recorded in
  [`docs/isp/20261219-packedrgb-followups.md`](../isp/20261219-packedrgb-followups.md).

## Status (2026-12-19) — cam-burn / cam-isp decoupling phase 4 landing

- Landed: engine backends re-point all contract imports through
  `cam_isp::contracts::{…}` instead of direct `cam_isp::*` paths, enforcing
  the fence that Phase 1 established by import discipline:
  - `cam-rectifier/src/engine.rs`, `src/types.rs`: `IspBlock`/`IspFrame`/
    `IspEngine`/`ProcessParams`/`IspError`/`IspResult`/`IspParams`/
    `EngineCapabilities`/`IspController` now from `cam_isp::contracts`.
  - `cam-tract/src/engine.rs`: `BlockOpsetMode`/`GraphComposer`/`IspBlock`/
    `IspFrame`/`IspEngine`/`ProcessParams`/`IspError`/`IspResult` from
    `cam_isp::contracts`; `cam_isp::tensor_names` → `cam_types::tensor_names`;
    `cam_isp::stats::normalize_histogram_counts` → `cam_types::stats`;
    `cam_isp::engine::IspEngine` (ffi) → `cam_isp::contracts::IspEngine`.
  - `cam_isp::contracts.rs` gained `EngineCapabilities`.
- Remaining direct `cam_isp::` usage in engine crates is implementation,
  not contract: concrete blocks (`DisplayBlock`, `VignettingBlock`,
  `RawInputBlock`, `RotateBlock`), `PipelineProfile`, `ccm_engine`,
  `guard_awb_gains`, `NeuralController`, `bayer_planes` — these correctly
  stay on `cam_isp::`.
- Verified: fmt clean, clippy clean (`-D warnings`) on cam-isp
  (`--features rectifier`), cam-rectifier, cam-tract, cam-burn,
  `cargo test -p cam-rectifier --lib` 17/0/0,
  `cargo test -p cam-tract --lib --no-fail-fast` 25/0/0,
  `cargo test -p cam-burn --lib --no-fail-fast` 61/0/1,
  `cargo test -p cam-isp --lib --features rectifier --no-fail-fast` 964/0/6.
- Decoupling status: Phases 0–4 complete. Only the compose boundary
  (`IspBlock`/`GraphComposer`/`Proto`) remains behind the contracts fence;
  Phase 4's fence (import discipline + contracts seam) is the deliverable,
  with actual removal deferred pending discussion (typed node IR M17 or a
  discussed new crate — see `BURN_CAM_ISP_DECOUPLING.md` §4).

## Status (2026-12-19) — cam-burn / cam-isp decoupling phase 3 landing

- Landed: frame types (`IspFrame`, `IspAuxOutput`, `FramePhaseTimings`,
  `ExternalBuffer`) moved down to `cam_types::frame`, and the stats math
  (`normalize_histogram_counts`, `expand_histogram_to_256`) moved down to
  `cam_types::stats`. Each crate keeps a `pub use` re-export-up shim so
  `cam_isp::pipeline::IspFrame` etc. and `cam_engine_common::stats::*`
  continue to work.
- cam-burn re-pointed its contract imports to the `cam_types::` paths directly
  (`engine.rs`, `pipeline/mod.rs`).
- Verified: fmt clean, clippy clean (`-D warnings`) on cam-types,
  cam-engine-common, cam-isp (`--features rectifier`), cam-burn,
  `cargo test -p cam-types --lib` 57/0/0, `cargo test -p cam-burn --lib
  --no-fail-fast` 61/0/1,
  `cargo test -p cam-isp --lib --features rectifier --no-fail-fast` 964/0/6.
- Next: Phase 4 — fence the block graph / compose boundary
  (`IspBlock`/`GraphComposer`/`Proto`) behind contracts + M1 edge test; actual
  removal deferred pending discussion (typed node IR or a new crate).

## Status (2026-12-19) — cam-burn / cam-isp decoupling phase 2 landing

- Landed `0ae83e29` + `aebb51fb`: moved leaf contract items down from cam-isp into
  cam_types, each with a `pub use` re-export-up shim so nothing upstream breaks:
  1. `tensor_names` constants → `cam_types::tensor_names` (`crate::tensor_names`
     in cam-isp now re-exports from cam_types).
  2. `runtime_config::Flag` → `cam_types::runtime_config` (cam-isp
     `crate::runtime_config::Flag` is now `pub use cam_types::runtime_config::{Flag,
     system_property}`).
  3. `isp_params` module → `cam_types::isp_params` (cam-isp `pub use
     cam_types::isp_params as isp_params`).
  4. `IspError`/`IspResult` → `cam_types::error`. The two cam-isp-internal
     `From` impls (`From<PipelineError>`, `From<HdrError>`) stay in
     `cam-isp::error` (orphan-rule legal: local source type → foreign target).
  cam-burn re-pointed its contract imports to the `cam_types::` paths directly
  (`engine.rs`, `model.rs`, `pipeline/mod.rs`, `pipeline/runtime.rs`,
  `pipeline/runtime_graph.rs`).
- Verified: fmt clean, `cargo clippy -p cam-types/cam-isp/cam-burn --lib -- -D
  warnings` clean, `cargo test -p cam-types --lib` 42/0/0,
  `cargo test -p cam-burn --lib --no-fail-fast` 61/0/1,
  `cargo test -p cam-isp --lib --features rectifier --no-fail-fast` 968/0/6.
- Next: Phase 3 — move `IspFrame`/`IspAuxOutput`/`FramePhaseTimings`/`ExternalBuffer`
  down to cam-types (depends on Phase 2's `isp_params`/`OutputFormat`).

## Status (2026-12-19) — cam-burn / cam-isp decoupling phase 1 landing

- Landed: cam-isp gains `src/contracts.rs` — a
  single `pub use` re-export seam of exactly the contract items
  (`IspError`/`IspResult`, engine trait set `IspEngine`/`GpuEngine`/
  `OutputFormat`/`ProcessParams`/`GpuHandles`/`GpuBuffer`/`GpuDisplay`/
  `EngineFactory`/`register_engine`/`select_engine_by_name`, `IspParams`/
  `ToneParams`/`WbParams`/`CcmParams`, `IspBlock`/`BlockOpsetMode`/
  `ExternalBuffer`/`IspFrame`/`IspAuxOutput`/`FramePhaseTimings`/
  `GraphComposer`, `runtime_config::Flag`, tensor-name aliases, `IspController`,
  `onnx::proto::Proto`). All existing `cam_isp::*` paths keep working
  unchanged (re-exports of re-exports).
- cam-burn re-points all contract imports to `cam_isp::contracts::{…}` across
  `engine.rs`, `pipeline/mod.rs`, `pipeline/runtime_graph.rs`, `ffi.rs`,
  `model.rs`, `onnx_compat.rs`, `features.rs`. Concrete blocks
  (`DisplayBlock`, `VignettingBlock`, `RotateBlock`, `RawInputBlock`),
  `PipelineProfile`, `ccm_engine::sanitize_ccm`, and
  `controller::guard_awb_gains` stay on `cam_isp::` (implementation, not
  contract).
- Verified: fmt clean, `cargo clippy -p cam-burn --lib -- -D warnings` clean,
  `cargo clippy -p cam-isp --lib --features rectifier -- -D warnings` clean,
  `cargo test -p cam-burn --lib --no-fail-fast` 61 passed / 0 failed /
  1 ignored, `cargo test -p cam-isp --lib --features rectifier --no-fail-fast`
  979 passed / 0 failed / 6 ignored.
- Next: Phase 2 — move leaf contract items (`tensor_names`, `runtime_config::Flag`,
  `isp_params`, `IspError`/`IspResult`) down to `cam_types` with re-export-up
  shims in `cam_isp::contracts`.

## Status (2026-12-19) — cam-burn / cam-isp decoupling phase 0 landing

- Landed `e4693ef1` (+ two `chore` commits): cam-burn re-points its three
  `bayer_planes` sites (`engine.rs`, `pipeline/mod.rs`) at
  `cam_engine_common::bayer` — the same functions cam-isp re-exports
  verbatim. No behavior change; `bayer_planes` usage in cam-burn is now
  sourced from the crate that owns the implementation.
- Also fixed two pre-existing clippy-1.100 lints the phase gate surfaced
  (`manual_is_multiple_of` in onnx-ir-burn-ir, four `reserve_after_initialization`
  sites in cam-burn's decode.rs).
- Verified: fmt clean, `cargo clippy -p cam-burn --lib -- -D warnings` clean,
  `cargo test -p cam-burn --lib --no-fail-fast` 61 passed / 0 failed / 1 ignored.
- Next: Phase 1 — `cam_isp::contracts` re-export seam + cam-burn re-points
  (design: `docs/architecture/BURN_CAM_ISP_DECOUPLING.md` §3).

## Status (2026-12-19) — cam-burn / cam-isp decoupling design

- Read-only audit of the pending "full decouple" TODO. Complete coupling
  inventory (~30 distinct cam-isp items across 12 modules, 13 import sites in
  cam-burn) grouped by purpose: engine contract, errors, frame/params types,
  3A controller, isp_params, block graph/compose, profile chain builders,
  tensor names, runtime-config flags, ONNX proto, concrete blocks,
  build.rs/examples, tests. Design brief with the contract-vs-implementation
  split and a compile-safe 5-phase migration plan:
  [`docs/architecture/BURN_CAM_ISP_DECOUPLING.md`](../architecture/BURN_CAM_ISP_DECOUPLING.md).
- Recommendation: no new crate. Phase 0 = zero-risk `bayer_planes` re-point
  (cam-isp already re-exports `cam_engine_common::bayer` verbatim); Phase 1 =
  `cam_isp::contracts` re-export seam + cam-burn re-points; Phase 2–3 = move
  leaf contract items (tensor_names, runtime_config::Flag, isp_params,
  IspError/IspResult, then IspFrame/aux/timings/ExternalBuffer) down into
  cam-types with re-export-up shims; Phase 4 = fence the compose surface
  (`IspBlock`/`GraphComposer`/`Proto`) behind the boundary and defer removal
  to M17 (typed ONNX node IR) or a discussed new crate.
- Explicit non-moves: `IspEngine`/`GpuEngine` traits + registry (all six
  engine crates + cam-core + anw depend on `cam_isp::engine`; the C ABI in
  `cam_types::dynamic` is already the plugin stability boundary), the 3A
  controller/`control/` modules, `PipelineProfile::build_blocks` and concrete
  blocks, `ExternalBuffer` SAFETY wrappers, `onnx_compat`.
- No code changes in this batch (design only); phases land as separate
  changesets with the §3 gate.

## Status (2026-12-18) — MNN torn image: compositor release-fence contract fix

- Root cause pinned by a read-only review of the Path B presentation path
  and fixed: the release callback declared the NDK's
  `ASurfaceTransaction_OnBufferRelease` as 1-argument while the real
  typedef is `(void*, int release_fence_fd)` — the fence fd was
  structurally unreachable, the slot was freed before the buffer had
  actually been released (a `>= 0` fence means "not yet released"), and
  the fd was never closed. The worker's next GPU write could therefore
  land in a buffer still being scanned out — the torn-frame artifact —
  and the fd leak (~1/frame toward the 1024 limit) predicted a silent
  fall-off to host-copy blit after tens of seconds. Introduced by
  `2d3b9855`; the tearing itself is inherent to Path B's free-without-
  fence design (worse before that commit).
- Fix (`f76144c4`): the callback matches the NDK typedef; the fence is
  stored under the handoff lock (ordering it before the busy clear the
  worker waits on); the worker drains it in `wait_free` with a bounded
  250 ms poll plus close, so the next write happens strictly after the
  compositor released the buffer; error/fallback callbacks pass -1
  (already released); slot drop closes a pending fence.
- Verified: softisp-anw 97 tests, clippy `--all-features -D warnings`
  clean, `--target aarch64-linux-android` check clean. On-device
  confirmation pending: with `SOFTISP_VERBOSE` the log now names
  `buffer released, fence_fd=...` and the drain outcome. Analysis
  record:
  [`docs/isp/20261218-mnn-tearing-release-fence.md`](../isp/20261218-mnn-tearing-release-fence.md).

## Status (2026-12-18) — tract display corruption: diagnostic + on-device CPU-plan A/B switch

- The startup `RgbDownscaleBlock/frame` Resize type-analysis warning is
  benign: LITE's identity downscale pins `sizes` and runs as passthrough;
  the corruption lives elsewhere. Screenshot forensics: channel R smooth,
  G/B per-pixel uniform-random bytes — a stale/unwritten-device-memory
  signature — and every session ends `tract: plan ready on Wgpu`; the wgpu
  plan has never been output-verified on device (the checksum golden forces
  the CPU plan).
- Landed (`989bd2a3`): the first three frames' display bytes are scanned
  per channel (mean/std/neighbour-delta); WARN on the iid-noise signature,
  INFO when smooth, so the app log names the corruption and the backend
  that produced it. Unit test pins the detector (ramps vs LCG noise).
  Verified: cam-tract 25 tests, clippy clean.
- Landed (`e1b2c27f`): `/sdcard/download/softisp-tract-cpu` forces the pure
  CPU plan on device (env vars never reach an `am start`-launched app, so
  the marker follows the cam-burn pattern), enabling the Wgpu-vs-CPU A/B
  that attributes the kernel bug. Analysis record:
  [`docs/isp/20261218-tract-display-corruption.md`](../isp/20261218-tract-display-corruption.md).

## Status (2026-12-18) — camera RAW stall: clean stop, stall diagnostics, non-blocking acquire

- The shim `stop` control intent now asks the core to cancel before exiting
  (5 s grace instead of a blind 2 s exit), so the RAW stream is released
  rather than abandoned while the HAL still owns it (`d165b185`).
- An empty `AImageReader` queue is logged every 5 s (`no camera frame for Ns`)
  and, on Android API 33+, acquisition uses
  `AImageReader_acquireLatestImageAsync`, so a stuck HAL producer can no
  longer block the capture worker forever (`a2381447`; the blocking call
  stays for API < 33).
- Device state: the camera 20 RAW stream stays stuck (zero frames,
  `ERROR_CAMERA_DEVICE`) across relaunches while the builtin camera is
  healthy; a reboot/force-stop is still required to clear it. After that the
  new log distinguishes a stuck producer from a slow ISP.

## Status (2026-12-18) — frame-metadata review follow-ups ✅

- Landed (`6b95d6d9`): sanitized the aux-sourced `cct` / `wb_gains` in
  `IspFrame::metadata()` so a corrupt readback cannot inject NaN/Inf into the
  model input; made `expand_histogram_to_256`'s 256-bin passthrough honor its
  documented clamping contract; documented the main-vs-tiled `last_aux` write
  policy; and added the missing tests (aux NaN/Inf through the projection,
  pre-unification `extract_metadata` equivalence, noise-level pinning, hybrid
  aux, `last_aux`, 256-bin passthrough). Verified: cam-types 28,
  cam-engine-common 57, cam-burn 61, cam-isp 976 (`--features rectifier`),
  clippy clean on the touched crates. Review note:
  `.agent/briefs/frame-metadata-review.md`.

## Status (2026-12-18) — libraries stamp the git changeset they were built from

- Landed build/deploy provenance: `cam-types`' build script bakes
  `SOFTISP_GIT_REV` (`git rev-parse --short=12 HEAD` plus `-dirty` when tracked
  files are modified, or the value exported by `build-test-libs.sh`) into a
  `#[no_mangle]` NUL-padded static, so the core and every `libcam_*.so` export
  the rev they were built from; `engine_loader` logs it per loaded library and
  `shim-debug.sh verify` compares the logged revs with the local checkout
  (dynsym-only stamp check, warns when `readelf` is missing, fails a
  registered library that logged no rev). `cargo:rerun-if-env-changed` forces
  a relink when the rev changes instead of serving a stale stamp from the
  shared target dir. Verified: cam-types 32 tests; `SOFTISP_GIT_REV` is a
  defined GLOBAL OBJECT in `.dynsym` of a built engine `libcam_cpu.so`.
  Motivation: a grabbed `softisp-app.log` now names the exact rev of each
  deployed library (the white-frame regression turned out to be a stale
  `libsoftisp.so` deploy). Review note: `.agent/briefs/git-rev-stamp-review.md`.

## Status (2026-12-18) — rectifier ABI removal (rectifier phase 4)

- Landed: the rectifier-specific plugin ABI is gone. `cam_types::rectifier`
  and `cam-isp/src/rectifier_plugin.rs` are deleted,
  `softisp_rectifier_register_legacy` and the legacy factories are removed,
  `anw` loads `libcam_rectifier.so` once through its `ENGINE_LIBRARIES` row,
  and `RectifierMetadata` / `RectifierParams` / `TONE_CURVE_POINTS` /
  `ABI_HISTOGRAM_TOTAL` / the `From<&FrameMetadata>` projection now live in
  `cam-rectifier/src/types.rs` (`HISTOGRAM_BINS` stays in
  `cam-types::frame_metadata`). `ENGINE_ABI_REVISION` stays 3 (no vtable or
  host-table change).
- Verified test counts: cam-types 23 (-5), cam-isp 979 (-1), cam-rectifier
  17 (+6: the five moved tests and the null-host guard; the null-register
  guard is untestable from Rust, see §12.5). Clippy clean on the three
  crates; `cargo check -p softisp-anw` for aarch64.
- Design/record:
  [`docs/architecture/RECTIFIER_ENGINE_UNIFICATION.md`](../architecture/RECTIFIER_ENGINE_UNIFICATION.md) §12.
## Status (2026-12-18) — frame metadata unification (rectifier phase 1)

- On branch `agent-rectifier-unify` (landing pending): `cam-types::FrameMetadata`
  is the one extensible metadata format shared by every engine, with the
  histogram derivations (brightness/contrast/noise/cct) in one place instead of
  three copies. `IspFrame::metadata()` builds it from `aux` (16- or 256-bin
  histogram expanded/normalized by `cam-engine-common`, pixel-parser fallback
  when unmeasured), `RectifierMetadata` is a projection of it,
  `NeuralController` shrinks to one line, Burn's features derive from it, and
  `UnifiedPipeline::last_aux` feeds the previous frame's stats to the
  controller (one frame of lag). `ProcessParams` is unchanged. Verified: 970
  cam-isp lib tests (966 baseline + 4), cam-types 27, cam-engine-common 38,
  cam-burn 56. Design/constraints/findings:
  [`docs/architecture/FRAME_METADATA_UNIFICATION.md`](../architecture/FRAME_METADATA_UNIFICATION.md).

## Status (2026-12-18) — rectifier as an IspEngine plugin (rectifier phase 2)

- On branch `agent-rectifier-engine-unify` (based on `dc0fbb37`; central
  verification pending): `cam-rectifier` implements `IspEngine`
  (`RectifierEngine`) and `softisp_rectifier_register` is now the engine-ABI
  entry point registering `"rectifier"` (priority 100) and
  `"rectifier_unloaded"` (90). The legacy `RectifierInference` factories stay
  in the same `.so` behind `softisp_rectifier_register_legacy` until phase 3.
- `cam-isp::engine` gains `EngineCapabilities` (`processes_frames`,
  `extracts_stats`, `applies_coefficients`), `IspEngine::{capabilities,
  load_model, load_model_bytes}` defaults, and `engine_names_with` /
  `select_engine_with`; `select_engine()` and `anw`'s `candidate_names` only
  consider image engines, so the rectifier's priority-100 registration cannot
  win the image path. `ENGINE_ABI_REVISION` is 2 (every engine `.so` rebuilds).
- `RectifierEngine::process` derives metadata from the incoming pixels
  (`IspFrame::metadata_from_pixels`) and returns an `IspFrame` whose `params`
  carry the predicted WB/CCM/tone/zoom (aux `None`, no pixels). Feeding
  measured stats instead is phase 5.
- Verification (main agent): `cargo test -p cam-rectifier --lib`,
  `cargo test -p cam-isp --lib --features rectifier`, the cam-isp rectifier
  integration tests, `cargo test -p cam-types --lib`, and `cargo clippy` for
  cam-isp/cam-rectifier. Design:
  [`docs/architecture/RECTIFIER_ENGINE_UNIFICATION.md`](../architecture/RECTIFIER_ENGINE_UNIFICATION.md) §10.

## Status (2026-12-18) — rectifier as a runtime plugin

- Designed and implemented on branch `agent-rectifier-plugin` (based on
  `84658c97`; central verification pending): the neural controller
  (rectifier) is now a standalone plugin, `cam-rust/cam-rectifier` →
  `libcam_rectifier.so`, loaded at runtime by `anw/src/engine_loader.rs`
  beside the ISP engines. `cam-isp`'s `rectifier` feature no longer links
  `isp-rectifier`; it only gates the neural-controller code path.
- ABI (`cam-types::rectifier`): `RectifierMetadata` / `RectifierParams`
  (`repr(C)`, plain data), the object-safe `RectifierInference` trait, and the
  `RectifierBox` / `RectifierFactory` / `RectifierHost` / `RegisterRectifiers`
  registration types mirroring `cam-types::dynamic`. The host registry lives
  in `cam-isp/src/rectifier_plugin.rs`.
- The plugin owns the tract ONNX runtime, the model candidate probing and the
  embedded INT8/FP32 weights; weights stay committed once in
  `isp-rectifier/models/`. Missing plugin → rule-based fallback (unchanged).
- Packaging: `build-test-libs.sh --engine rectifier`, `push-test-libs.sh`,
  `build-apk.sh` and the shim's `RUNTIME_DEPENDENCIES` stage the plugin like
  an engine (optional: a missing library is a warning).
- Design: [`docs/architecture/RECTIFIER_PLUGIN_DESIGN.md`](../architecture/RECTIFIER_PLUGIN_DESIGN.md).
  Verification: `cargo fmt --all -- --check`; `cargo test -p cam-isp --lib
  --features rectifier`; `cargo test -p cam-rectifier --lib`; the cam-isp
  rectifier integration tests (dev-dependency plugin); `cargo clippy -p
  cam-rectifier --lib -- -D warnings`; an aarch64 NDK build of the plugin.

## Status (2026-12-17) — cam-engine-common display core (P2h step 2)

- Step 2 of the P2h migration, coded on stacked branch `agent-engine-display`
  (on top of `agent-engine-common`; verification + landing pending). The
  tensor-free display core moved verbatim to
  `cam-rust/cam-engine-common/src/display.rs`: `rotate_steps`/
  `rotate_frame<T: Pod>` (the `RotateBlock` ONNX-decomposition replay),
  `f32_to_f16`, and `f32_to_u8` (MNN clamp-then-truncate). The crate's
  `rotate_frame` surfaces `std::io::Error` (mmap failure is the only error
  path); cam-burn's `decode.rs` wrapper maps it back to `IspError::Memory`
  with the original message, and `MnnEngine::f32_to_u8` delegates. The
  `OutputFormat`-dispatching pack family stays in cam-burn — `OutputFormat`
  is a cam-isp type and the crate sits below cam-isp, so moving the pack
  functions would invert the dependency direction.
- Cam-burn gains a `cam-engine-common` dependency (Cargo.lock edge added by
  hand; the next cargo build normalizes it). Test split: the orientation
  test's permutation assertions moved to the crate alongside new every-mode,
  multi-plane i32, clamp/truncate/NaN and f16 vector coverage — 9 new crate
  tests; cam-burn keeps chain detection (renamed
  `detects_orientation_block_and_reports_its_mode`); all existing cam-burn
  decode tests unchanged.
- No behavioral change intended: the moved expressions are verbatim,
  including the NaN edge (`f32::clamp` passes NaN through and the saturating
  `as u8` cast maps it to 0 — now pinned by a crate test).

## Status (2026-12-17, batch 2) — LSC implementation, color fixes, memory batch

- **Landed — in-graph LSC gain map** (`ac026aba` + fold workaround
  `4386eec9`→rebased `ac026aba`): the 20.1 MB per-frame host build/copy/
  upload on the default runtime-graph path is gone; the graph computes the
  map from the 4-byte `lsc_strength` scalar + ~9 KB session initializers.
  Design: `docs/isp/20261217-lsc-ingraph-gain-map-design.md`. Spike test
  proves the lowering; generated models + MNN keep the legacy host-map form.
- **Landed — color-cast fixes (investigation: `.agent/briefs/burn-color-investigation.md`):**
  S1 histogram counts→fractions (`5a64a552`), S2 zone AWB guard (`93a53ebe`)
  + stats-tap metadata truth (`00e3a641`, `a38540b7`) + AWB-overwrite strip
  (`80c54edd`), S3 rolling-stats slot fill (`552111ec`), S4 parametric tone
  guard (`5df53ff8`). Reviews: engine_box LAND, engine-tone no-blockers,
  zone-decode LAND. Soak checklist: `docs/build/20261217-soak-checklist.md`.
- **Landed — memory batch:** memmap2 host buffers + `Pod` hardening
  (`f436c8ac` etc.), AHB placeholder/stats-scan removal (`81fb6d91`), decode
  quantize planes mmap (`eba1aa88`), MNN CallerBuffer copy removal
  (`7be4a4a8`), MNN LSC staleness fix (`95d39ba0`), onnx-import restore
  (`76a64316`), tract lint fix (`696ea8a7`), yaw clamp test (`a3ff32d9`),
  preview repaint clone removal (`e631a94a`), AGENTS multi-worktree rules.
- **Landed (verification queue drained):** honest zone decode + feed
  re-addition (`e8186454`), MNN histogram normalization (`3a0f1fe4`),
  cam-engine-common steps 0+1 (`2b2c2b67`), anw lint cleanup (`dbdc038d`),
  `FrameBytes` phase 1 (`ded9712d`), anw `engine_loader` cfg-gating fix
  (`444a12fe`), Burn rectifier metadata soak log (`c0ea397e`), anw
  `--no-default-features` warning cleanup (`b8984936`), tract LSC strength
  fix (`f3d0099a`), `FrameBytes` phase 2 (`aa5dbb12`: `IspFrame.data` becomes
  `cam_types::frame_bytes::FrameBytes`; producers keep the heap path via
  `FrameBytes::from(vec)` — staged PoolBuffer, Burn `PipelineOutput`,
  cam-tract push-build — owned-`Vec` boundaries use `into_vec()`; anw
  `Done.data` stays `Vec<u8>` until phase 6).
- **Landed:** `FrameBytes` phase 6 (`9ead67ee`) + the `FrameBytes::as_slice`
  accessor (`129c22d8`) — the anw boundary: `Done.data` and `LastFrame` carry
  `FrameBytes`; the three worker output arms (direct_vulkan / MNN staged /
  generic engine) move `IspFrame.data` across the channel with no `into_vec()`
  copy, and the restart test exercises the shallow `Clone`. The show_raw debug
  arm is mmap-backed via `agent-bgra-mmap` (`799cf40f`:
  `raw_to_grayscale_bgra` returns `MmapVec<u8>`, the arm adopts it with
  `FrameBytes::from_mmap`; mmap failure degrades to an empty `FrameBytes`).
- **Landed:** `FrameBytes` phases 3–4 (`dc69e119` + `dde042d1`) — the
  zero-copy producers: MNN staged `PoolBuffer` output becomes mapping-backed
  `FrameBytes` (wide arm `MmapVec::from_slice`, narrow arm `MmapVec::zeroed` +
  the new `cam_engine_common::display::f32_to_u8_into`; one copy, pages return
  to the kernel on drop) and the host-output frame is built via
  `IspFrame::new_external` — the discarded `IspFrame::new` zero-fill (~5 MB
  @1080p, ~33 MB @4K per frame) is gone. Burn `decode.rs` (PackedRgb fast path
  + `pack_u8_mapped` replacing `pack_u8`) and `PipelineOutput.data` become
  mapping-backed `FrameBytes` handed to `IspFrame.data` without a copy; the
  float diagnostic formats keep their heap byte buffers. Audit rows 15-16 in
  `docs/performance/MMAP_BUFFER_AUDIT.md`.
- **Landed:** P2h (engine-common crate): steps 0+1 + step 2 (display core);
  step 3a (histogram counts→fractions unified into
  `cam-engine-common::stats`) (`acfb4a29`); tract checksum golden
  (`354b44b5`); the param-folding migration steps 5(a)–(c) (`07c03182`:
  shared `cam-engine-common::folding`, MNN + Burn delegate) and 5(d)
  (`af77643d`: tract opt-in with plan-aware sink detection — BLC normalized,
  WB/CCM folds, tone scalars; the LITE golden checksum is unchanged).
  Analysis: `docs/architecture/ENGINE_COMMON_ANALYSIS.md`.
- **Landed:** tract I32-Planar frame-layout support (`28b07f05`).
  `FrameLayout::of` maps the FUSED head `isp_unpack32_blc` to the Packed
  layout: tract forces Primitive before layout resolution, and the Primitive
  head re-declares the boundary as the same `[1,2,H,W/2]` even/odd-lane INT32
  tensor `raw_input_packed` uses (the 2x1 `cfa_w` kernel only combines rows),
  so the existing `(Packed, I32)` `frame_tensor` arm feeds it unchanged.
  `fused_profile_processes_a_frame` is no longer `#[ignore]`d and
  `fused_profile_lsc_strength_moves_the_display` adds the end-to-end per-frame
  strength differ; both pass (the flagged pin_inputs-fold / helper-frame
  collapse risks did not materialize — all 16 cam-tract tests green).
- **Follow-ups (low severity, from the folding 5(d) review):** the
  `golden_params` comment calling `bayer_pattern` "inert" is now stale (it is
  live on primitive chains); and `tone_stage_present` keys only on
  `ToneBlock/contrast`, sharing MNN's AutoContrast blind spot (no profile
  enables auto-contrast today).
- **Next:** the FrameBytes program (phases 1–4, 6 + show_raw mmap) and the
  param-folding migration (5a–5d) are fully landed — run the full §3 CI gate
  on the accumulated master, then the device build + soak per
  `docs/build/20261217-soak-checklist.md`.

## Status (2026-12-17) — LSC in-graph gain-map design; MmapVec hardening

- Designed the replacement for the largest remaining per-frame host churn
  (20.1 MB LSC/vignetting gain map rebuilt + copied + uploaded every frame on
  the runtime-graph path): compute the map **inside the graph** from
  lens-character metadata — per-frame 4-byte `lsc_strength` scalar, baked
  falloff/center, thin 1-D grid initializers (~9 KB, uploaded once per
  session), 6-node `Add/Mul/Sub/Max/Div/Mul` subgraph gated on
  `BlockOpsetMode::Primitive`. All required ops already lower; landing is
  runtime-graph-first with a transitional dual declaration (generated models
  and MNN stay on the legacy host-map form). Full plan, cost table and the
  host-cache fallback: `docs/isp/20261217-lsc-ingraph-gain-map-design.md`.
- Hardened `MmapVec` after review: sealed `Pod` element bound (the safe API
  was unsound for non-POD `Copy` types), `checked_next_multiple_of` overflow
  guard, `ensure()` maps the replacement before dropping the old mapping,
  Burn frame staging uses `TensorData::try_from_bytes` instead of the
  panicking variant; added `packed_rgb_rotation_permutes_pixels` and
  `test_write_warp_grid_matches_compute` coverage.
- **Regression found (2026-12-17) — FIXED by `76a64316`:** `7a5287a0`
  (SONAME-only scope) deleted the 293-line `onnx-import` regeneration path
  from `cam-rust/cam-burn/build.rs`. Restored from `7a5287a0^` in `76a64316`
  (kept the SONAME link arg; adopted the newer `#[cfg(any(test, feature =
  "burn-runtime-graph"))]` OUTPUTS consts). Re-verified 2026-12-18 against
  the current tree: every cam-isp API the script uses
  (`PipelineProfile::{LITE,MED,HEAVY,FUSED}`, `build_blocks`/
  `build_aux_blocks`/`set_opset_mode`, `compose_from_vec_with_mode`,
  `cam_isp::onnx::proto::Proto`), the `src/onnx_compat.rs` helpers, and the
  committed `pipeline_meta.rs` format all still match — no drift fixes were
  needed. Verification with `--features onnx-import` is pending by the main
  agent (compile check + actual regeneration): `RUSTFLAGS="-C
  target-feature=+fullfp16" cargo check -p cam-burn --features onnx-import`
  (docs/isp/20261128-burn-onnx-engine.md). The ignored HEAVY/FUSED parity
  test unblocks once the models are regenerated.

## Status (2026-12-17) — Frame-sized host buffers moved to memmap2

- Added `cam_types::mmap_buffer::MmapVec<T>`, a typed anonymous `mmap` buffer
  (page-aligned, zero-filled, reusable mapping, zero-copy `into_bytes()`), and
  moved the large host buffers on the preview/Burn path onto it:
  camera RAW16 copy (`RawFrame.data`), AHB skip-CPU placeholder, synthetic
  input, `WarpStabilizer` grid via `EisEngine::write_warp_grid`, Burn frame
  staging (`frame_tensor`), rotate scratch, and `exec::warm_up`.
- AHB/GPU allocations (`AHardwareBuffer` input/output slots, wgpu buffers,
  surface) stay AHB/GPU-owned; only host copies moved off the native heap.
- Audit and remaining host-heap allocations (decode output Vec, `IspFrame.data`,
  AHB placeholder stats scan) are tracked in
  `docs/performance/MMAP_BUFFER_AUDIT.md`.

## Status (2026-12-17) — ONNX IR lowering crate + runtime Burn graph

- New `cam-rust/onnx-ir-burn-ir` crate: lowers an `onnx_ir::OnnxGraph` into a
  `burn_ir::GraphIr`. ONNX parsing and shape inference stay in `onnx-ir`;
  output shapes/dtypes come from `burn-ir`'s own operation constructors, and
  constants become `Init` initializers returned for handle registration.
  Covers arithmetic/pow, unary math, activations (relu/sigmoid/softmax), cast,
  clip (static and runtime bounds), concat, reshape/squeeze/unsqueeze/flatten,
  transpose, reduce over any axis set, comparisons, bool logic, matmul, conv2d,
  average/max pool 2d, resize, grid sample and `Size`. Unsupported operators or
  configurations return an error instead of being dropped.
- All four pipeline ONNX graphs (LITE/MED/HEAVY/FUSED, composed at launch from
  the block chain) lower successfully.
- `cam-burn` feature `burn-runtime-graph`: a `burn-ir` interpreter executes the
  lowered graph per frame (`src/pipeline/runtime_graph.rs`). It is the default
  execution path (`cam-burn` default feature enables it; the `burn-wgpu` app
  feature also enables it). `SOFTISP_BURN_RUNTIME_GRAPH=0` /
  `debug.softisp.burn_runtime_graph 0` forces the generated-model fallback for
  one launch. A lowering failure falls back to the generated model with an
  explicit warning (`generated model fallback (maintenance-only)`). Generated
  Rust models in `src/generated/` are reference/maintenance-only (regenerated
  via `onnx-import`); IR-IR is the supported runtime path. LITE and MED produce
  the same display tensor as the committed generated models (bit-exact on
  ndarray); HEAVY parity is pending because the committed HEAVY model (last
  generated 2026-12-12) predates the 2026-12-13/17 display-block changes
  (skipped for now). Re-enable HEAVY after an `onnx-import` regeneration. FUSED
  (on-device default) matches bit-exact.
- **2026-12-18 (cam-burn IR-IR default/fallback fence):** `cam-burn` defaults
  to `burn-runtime-graph` (IR-IR). Generated models are fenced as
  maintenance-only fallback; runtime/build logs/comments name the fallback
  explicitly. Coupling remains: runtime-graph composition uses
  `cam_isp::pipeline::GraphComposer`/`IspBlock` and cam-burn still depends on
  cam-isp for engine/controller/params/frame/tensor-name contracts. Full
  dependency removal would require moving shared ISP contracts out of cam-isp.
- **2026-12-18 (runtime-graph shape fallbacks, device-driven):** the device
  fell back to the generated model with `runtime graph: argument
  \`reducemean2_out1\` (Tensor(TensorType { dtype: F32, rank: 2,
  static_shape: Some([None, None]) })) has no static shape`. Fix (landed): `onnx-ir-burn-ir` reduce keepdims=false
  derives the squeezed output shape from the concrete input tensor shape +
  normalized reduce axes. After deploying that fix, the next device fallback was
  `reshape2_out1` (`rank 1, static_shape Some([None])`) from the FUSED stats
  chain (`reducemean*.reshape([-1])`). Fix (this change): reshape/flatten/resize
  lowerings now derive output shapes from concrete input shape + static
  config/constant shape inputs when onnx-ir elides them (rejecting truly-dynamic
  targets). LITE/MED/FUSED runtime-graph parity passes bit-exact; HEAVY skipped
  (stale committed reference). Device confirmation (2026-12-18): the lowered
  graph now runs on device - `Burn runtime graph: lowered FUSED (336
  operations)` / `reusing the lowered FUSED graph`, no generated-model
  fallback. New issue: the first frame trips the black-output trap
  (`input 0.133 output means [0.0, 0.0, 0.0]`, histogram all-zero), so the
  runtime graph's display output is zero at 1600x1200 on wgpu while the
  generated model showed a real preview. Parity is bit-exact on ndarray at
  64x64 and 192x128, so the difference is size/backend/app-chain specific
  (rotate + stats downscale are app-added and absent from the canonical
  test chain). New regression tests in `cam-burn` cover it: FUSED parity on
  wgpu (128x96), the app chain (rotate mode 1 + stats downscale) at 640x480 on
  ndarray and wgpu, and the full 1600x1200 device geometry on wgpu. All pass
  with non-blank display, channel means and histogram, so geometry, backend and
  the orientation/statistics blocks are ruled out; the remaining difference is
  the real frame/params or the two concurrent engines. The trap reads the
  previous frame's stats (one-frame lag), so a zero stats branch (channel +
  histogram) would also explain the report while the display stays fine.
  **TODO (later improvements):** (1) generalize dynamic-shape tolerance beyond
  the reduce keepdims=false reshape (other ops/lowerings still require a
  static output shape where onnx-ir may elide it; add the same
  input-shape-derived fallback where safe); (2) prefer fixing shape inference
  at the source (onnx-ir simplify / graph compose) so lowered shapes are
  concrete end-to-end; (3) re-run the ignored HEAVY/FUSED runtime-graph parity
  tests after model regen and confirm stats outputs + wgpu backend; (4) measure
  interpreter overhead vs generated models and then delete `src/generated` /
  `onnx-import`; (5) on device, confirm the “Burn runtime graph could not be
  built…” warning is gone and the runtime graph drives the preview (no
  fallback) - done for the warning, still open for the black first frame.
- **2026-12-18 (LSC input warning):** the device logged `Burn FUSED graph
  inputs without a block default (must be bound at runtime):
  vignetting_lsc_gain_map`. On the IR-IR path the gain map is computed in-graph
  from the strength scalar, so the message is now debug-level there; the
  generated/maintenance path keeps the warning. The real hazard behind it is
  fixed too: `spec_data` zero-fills an unbound spec, so `RuntimeSession::run`
  now errors when the lowered graph consumes an input with no bound value
  instead of silently producing a black frame.
- Remaining work to delete the generated models: regenerate the reference
  models (or assert against another reference), verify the statistics outputs
  and the wgpu backend, measure interpreter overhead, then remove
  `src/generated` and the `onnx-import` path.
- TODO (tract): FUSED now plans under tract (`fused_profile_plans_with_tract`
  passes): the chain is lowered to primitive opsets, Reduce axes are inputs at
  opset 18+, and `cam-tract` binds runtime gain maps per frame from the
  controller's LSC strength (see `docs/isp/20261217-tract-fused-runtime-inputs.md`).
  `fused_profile_processes_a_frame` is no longer `#[ignore]`d (landed
  `28b07f05`): the head's Primitive boundary is the Packed-I32 even/odd-lane
  form and `FrameLayout::of` feeds it.
  LITE plans and runs on `Backend::Wgpu` (asserted on the Adreno host).
  Leftover opset bug: `CalibrationBlock`'s final `Squeeze` still uses an `axes`
  attribute (an input since opset 13), so tract squeezes `[1,24,1,1]` to
  `[24]` instead of `[1,24]`.

## Status (2026-12-15) — neural tone no longer crushes the Burn frame

- **Bug**: `cam-burn` mapped the rectifier's 7 tone outputs to
  contrast/brightness/gamma (`to_isp_tone_params`) *and* to the ToneLut curve.
  The sigmoid maps brightness to [-0.5, 0.5] while the rule-based controller
  bounds it to +-0.03, so a predicted `tone[1]` of 0.11 became brightness
  -0.39 and clipped most of the frame to black (on-device stats: raw mean 87.8
  of 1023 in, `non-black 0.1%` out).
- **Fix**: the neural tone now keeps the parametric stage neutral (1/0/1) and
  carries only `curve_lut`, matching the MNN/CPU neural path
  (`neural.rs::params_from_optimized`).
- **Shim**: `android_dlopen_ext` takes ownership of `library_fd`; the shim
  closed the memfd a second time and fdsan aborted the process. It now passes
  a `dup` and keeps the memfd in `LoadedLibrary`.
- **Runtime flags**: all feature switches resolve through
  `runtime_config::Flag` (env -> Android property -> marker file), so a
  `setprop debug.softisp.<name> 1` configures the next launch; see
  `docs/guides/RUNTIME_CONFIG.md`.

## Status (2026-12-14) — Burn input AHB on the GPU

- **Driver probe**: the Adreno 618 advertises
  `VK_ANDROID_external_memory_android_hardware_buffer` (`ahb=yes`,
  `external_fd=yes`, `dma_buf=no`); `SOFTISP_VULKAN_PROBE=1` prints it
  (`docs/guides/SOFTISP_VULKAN_LOADER.md`).
- **Input zero-copy**: `anw` imports the camera AHB as a wgpu buffer and runs a
  de-interleave compute pass into a persistent Burn input tensor
  (`anw/src/wgpu_input.rs`); `cam-burn` reuses that tensor in `frame_tensor`
  instead of the CPU de-interleave + upload (`BurnEngine::begin_gpu_input`).
- **Fallback**: any import/pass failure takes the existing CPU mapping;
  `SOFTISP_BURN_GPU_INPUT_OFF` or the `softisp-burn-gpu-input-off` marker
  disables it.
- **Presentation**: the AHB output path stays the default for both MNN and
  Burn - it renders correctly on the device. The wgpu-surface presenter
  (`softisp-burn-surface`) is a perf experiment, not the default: its output
  matches the display tensor in a paired capture (median 0.2/255, RGB order
  confirmed) but the screen still shows a periodic pattern, so it is not
  trusted yet. Tracked as P2j.
- Findings: `docs/isp/20261213-burn-input-ahb-gpu.md`.

## Status (2026-12-12) — Burn GPU: native Vulkan rejected, wgpu/WGSL runs

- **Driver probe**: the Adreno 618 reports Vulkan 1.1.128 (vendor 0x5143) and
  advertises `VK_KHR_buffer_device_address`. The loader prints this with
  `SOFTISP_VULKAN_PROBE=1` (documented in
  `docs/guides/SOFTISP_VULKAN_LOADER.md`).
- **`burn/vulkan` cannot run on this device**: CubeCL's native Vulkan storage
  path allocates with `DEVICE_ADDRESS` and calls the 1.2-core
  `vkGetBufferDeviceAddress`. The system loader gives ash a null entry point
  (panic); the softisp loader aliases core→KHR, but the first upload still
  segfaults in `WgpuStream::write_mapped`. Findings:
  `docs/isp/20261212-burn-vulkan-device-test.md`.
- **`burn/wgpu` works on device**: new `wgpu` feature uses the `burn/webgpu`
  runtime with `Device::wgpu` (wgpu picks the platform API instead of the
  browser-only WebGPU pin). `burn_wgpu_processes_raw_frame` passes in 3.42s.
  WGSL has no `u8` storage type, so the GPU quantize handoff stays off for
  this backend.
- **Next**: wire `burn-wgpu` into `anw`, measure frame time, and compare with
  `burn_cpu` and `mnn_vulkan`.

## Status (2026-12-11) — mnn black-frame fix + burn/mnn CCM parity

- **mnn_vulkan black frame fixed (root cause, verified on Turnip and
  Adreno)**: the primitive PackedRgb pack Conv carries `2^24`/`65536`
  graph-input weights, above the fp16 maximum of 65504; fp16 tensor
  storage rounds them to `+Inf` and `Cast(INT32)` maps Inf → 0, so the
  display words come out zero on every driver. The build path now scans
  graph-input f32 defaults against `FP16_MAX` and forces fp32 tensor
  storage (session pool capped 4→1) when any exceed it. PackedRgb pack
  weights canonicalized to `R0<<16 | G0<<8 | B1` (BGRA, matching the
  fused `isp.display_uint32_bgra` shader and burn's `decode_rgb`).
  Bench: both backends emit 1036800 B, words decode exactly, 0 black
  frames.
- **burn/mnn brightness divergence fixed**: burn applied the rectifier
  model's raw CCM — degenerate (rowsums negative) → mean 3.5 — while the
  mnn path only ever sees controller CCMs passed through
  `ccm_engine::sanitize_ccm`. Both summarize points (cam-burn
  `predict()`, `NeuralController::params_from_optimized`) now run that
  same goalkeeper: `burn_cpu` mean 3.5 → **175.3** vs `mnn_vulkan`
  **180.1**. Findings: `docs/isp/20261210-burn-vulkan-vs-mnn.md`
  (Diagnosis 4).
- **Tests**: cam-isp lib 860 passed, `test_rectifier_integration` 9
  passed, cam-burn 26 passed; `cargo fmt --check` and clippy
  `-D warnings` (cam-isp `rectifier mnn`, cam-burn, softisp-anw `burn`)
  clean.
- **Rectifier feature contract aligned + WB gate (done)**: `features.rs`
  now follows the training contract (`MODEL_SPECIFICATION.md` /
  `types.rs::to_feature_vector`) — exposure in seconds (`[4]`), AF
  sharpness default (`[7]`), luma-std contrast (`[9]`), histogram noise
  estimator (`[10]`), RAW16 luminance-count histogram fallback, tone
  validity via `total_px`. Model WB now passes the shared gatekeeper
  `controller::guard_awb_gains` (extracted from `set_onnx_awb_gains`:
  register range, CCT-capped B, reference G=1) at **every** summarize
  point — cam-burn `predict()`, `NeuralController::params_from_optimized`,
  and the ONNX override path itself (EMA). Result: the model predicts a
  real guard-passing CCM (`[1.55,0,-0.55|…]`, rowsums 1 — previously
  identity-by-guard), gated WB (`bayer=[0.2,1,1,1.475]`), `burn_cpu`
  mean 91.5 → **122.1** vs `mnn_vulkan` **180.1** on the synthetic
  bench. Design: `docs/api/CONTROLLER_API.md` → "Canonical Parameter &
  Metadata Flow" (running contract + guard layer, two storage places,
  shared engine adaptation). Findings: `docs/isp/20261210-burn-vulkan-vs-mnn.md`
  (Diagnosis 5).
- **App crash on latest build diagnosed + verified fixed on device
  (2026-12-11)**: `FATAL engine.build failed: unsupported: Burn engine
  only supports the LITE, MED, HEAVY and FUSED primitive profile chains;
  got [... rotate, stats_downscale ...]`. The pushed core (built 14:38)
  predated upstream's `ac2db394 fix(burn): ignore resolution-dependent
  stats downscale in chain match` and `2d2a5f51 feat(burn): run
  app-shaped primitive chains with orientation replay`, which strip
  exactly those blocks in `pipeline::detect_kind` (`rotate_mode()` /
  `is_stats_preprocess()` hooks). Resolution: rebuild + push the core
  from current HEAD (contains both fixes). **Verified on device**: post-
  reload session builds the 19-block FUSED chain, `Selected engine:
  burn_cpu (priority=100)`, frames flow — no FATAL.
- **First on-device burn run analysed (2026-12-11)**: full analysis in
  `docs/isp/20261211-burn-ondevice-first-run.md` — non-black frames at
  ~1.1 s/frame (0.9 fps CPU backend), strong green/cyan cast (output
  `[58,214,205]` vs neutral input; applied CCM effectively identity on
  94 % of frames + neural WB `[1.09,1,0.83]` vs controller's red
  shaping), camera `ERROR_CAMERA_DEVICE(4)` ~26 s in when the app
  backgrounded → fatal latch → **no recovery** (16 min zombie polling).
- **✅ fatal-latch recovery RESOLVED (2026-12-12) — surface re-attach
  recovers, no restart needed**: error-4 is *background eviction*
  (screen off → `TerminateWindow` → `render_once` gated off → HAL evicts
  the camera ~5 s later → latch armed but unconsumed while windowless).
  On resume the existing path recovers in <200 ms: `InitWindow` →
  consume latch → `clear_camera` → `ensure_camera` reopen → frames
  resume (verified on device 16:52:23 UTC: `Opened camera 1 (RAW16)`
  186 ms after `InitWindow`, non-black 96.5 % at the next stats). The
  "zombie polling" is simply the screen-off idle state. Full forensics:
  `docs/build/20261212-camera-error4-recovery.md`. One unexplained
  observation there: session-2 process died silently 16:27→16:38 (no
  exit log) — watch for recurrence (cf. SIGBUS-flake TODO below).
- **TODO — release the camera on `TerminateWindow` (lifecycle hygiene)**:
  every backgrounding still produces an `ERROR_CAMERA_DEVICE(4)` +
  `FATAL_CAMERA_ERROR` churn (recovery works, but it is loud and leaves
  a dead session installed while screen-off). Closing the session in the
  `TerminateWindow` handler — before the HAL evicts it — would remove
  the error/latch entirely; on resume `ensure_camera` alone reopens.
  Needs care: `TerminateWindow` can fire on surface re-creation
  sequences, so measure the reopen churn on resize/rotation first.
- **TODO — `sanitize_ccm` guard defects (shared code)**: (a) step 3/4
  can turn a healthy row into the diagonal-only row `[0,0.5,0]` which
  step 6 skips — rowsum-1 invariant lost; `validated_ccm` repairs it for
  burn only, the controller path applies it raw. (b) Step 6b (AWB
  feasibility scaling) runs after step 5 (magnitude bound) and can emit
  `|off-diag| ≈ 38` (first-frame evidence); bounded only by
  `is_usable_ccm` on the burn path.
- **TODO — output-brightness feedback loop**: output rgb mean drifted
  ~4× over 25 s while raw input stayed stable; the shared 3A controller
  is updated from burn's output stats and features read the ready slot
  back — confirm with `exposure`/`tone` visibility and break the loop if
  real.
- **TODO — on-device output darkens progressively to black (shim session
  2026-12-11 15:51 UTC)**: with the readback-batching + GPU-u8 core the
  preview darkens over ~75 frames until all-black (`non-black 91.8 % →
  0–13 %` flickering while input raw stays healthy, `mean 158.4`,
  `max 1023`); the previous session on the old core held 75–91 %.
  Camera `error=4 (ERROR_CAMERA_DEVICE)` fired at 79 s — now confirmed
  by the WIP diagnostic — but error-4 also fired in earlier sessions
  (13.9 s / 26.7 s, old cores), so it predates this build and black
  frames precede it. Likely the brightness feedback loop above; re-test
  after syncing origin, and if it reproduces, bisect stats batching vs
  the u8 decode change (bench LITE/no-rotate stays non-black, so the
  app-specific factors are FUSED + rotate mode 3 + closed-loop 3A).
  **Retest after origin sync (2026-12-12 session 16:21:52 UTC, post-sync
  core `f8155189`)**: no darkening observed — non-black climbed 2.8 % →
  86.4 % and rgb mean rose to `[87,109,96]` through frame 50 (27.7 s),
  but the fatal latch killed the session at 33.9 s (error-4) at ~55
  frames, short of the ~75-frame point where the old session collapsed.
  **Long-run retest PASSED (2026-12-12, same process 16:38:55, resumed
  through two screen-off/error-4 cycles)**: **155 frames, no collapse** —
  non-black 76.5 % → 99.1 % at frames 100–155 with rgb means rising to
  `[116,185,157]`; the only dips (44–56 % at frames 65–90) track
  scene/lighting variance (channels move together), not darkening.
  The blackout was only ever seen on the **pre-sync** build (15:51
  session, collapsed 91.8 % → 0–13 % at frames 75–120); likely fixed by
  the upstream sync (stats-module split / alias resolution) or
  scene-dependent — attribution unprovable post hoc. **Not reproduced on
  the synced build; downgrade to watch-for-recurrence.** If it ever
  recurs, bisect stats batching vs the u8 decode change (bench
  LITE/no-rotate stays non-black, so the app-specific factors are
  FUSED + rotate mode 3 + closed-loop 3A).
- **TODO — validate model chroma on real camera frames (device numbers
  2026-12-11)**: on device the neural path (identity CCM + WB
  `[1.09,1,0.83]`) leaves red ~4× deficient (R58 vs G214) while mnn
  (controller CCM+AWB) is neutral; split the deficit between the WB head
  and the identity-CCM fallback with one info-level `burn context` log
  on a real scene, then decide the fallback policy. Bench context: R
  gain pinned at the 0.2 clamp floor, burn 122 vs mnn 180.
- **TODO — temporal smoothing for burn's instant predictions**: the
  guard layer bounds magnitude, but cam-burn applies predicted
  WB/CCM/tone to a frame instantly; wire them through the controller's
  running-contract EMA fields (as `set_onnx_awb_gains` does for the
  ONNX path) so rapid frame-to-frame changes are limited too.
- **TODO — align `NeuralController::extract_metadata` (same contract
  class)**: it hardcodes `wb_gains=[1,1,1]`, `exposure_time=0.033`,
  `iso_gain=1.0`, `focus/sharpness=0.5` and derives CCT from the
  histogram instead of the controller's `estimated_cct`; feed it the
  same sanitized per-frame metadata `features.rs` now uses.
- **PENDING (audit finding N2, 2026-12-20) — the registry rectifier is registered but unconsumed by the app.** The single-engine audit found no `NeuralController` construction anywhere in `anw/`: the production "rectifier as neural controller" is realized only INSIDE `BurnEngine` (the build-time-compiled `IspRectifier` on its `burn-rectifier` thread, `cam-burn/src/engine.rs:1042-1080`) when burn is selected; with tract/mnn selected, NO neural inference runs at all (3A is rule-based via the shared `IspController`). The registry `"rectifier"`/`"rectifier_unloaded"` plugins are capability-excluded from the image path (correct) and resolvable only by name through the controller facade (`cam-isp/src/control/neural.rs:132-154`) — which anw never calls. Decision needed: wire `NeuralController` into the app for non-burn engines (the plugin path exists and is tested), or document the registration as controller-API-only. Related dormant surface (audit N3, INFO): `softisp_anw_init` (`anw/src/lib.rs:77-100`) constructs an `IpaContext` → `EngineManager` that could hold a second image-engine instance (possibly a different type) — it has no caller in the repo (C ABI for external raw-frame callers); `am start` never constructs it, so the one-engine guarantee holds for the app. *Dependencies:* none known; the HAL-fallback-controller branch (this batch) is the first consumer-side step for non-burn 3A.
- **TODO — clamp-flag plumbing for the hybrid controller**: the neural
  `sanitize_ccm` call passes `flags=None` because
  `isp_controller::IspController` (the `NeuralController` fallback) has
  no `clamp_flags`/`clamp_cct_ref`; wiring them would feed the AWB clamp
  reaction in `controller_awb.rs`.
- **TODO — flaky SIGBUS in `test_rectifier_integration`**: one on-device
  parallel run died with SIGBUS while loading real ONNX models
  concurrently; passes single-threaded and on re-run. Serialize the
  real-model tests or share one loaded model if it recurs.
- **TODO — metadata freshness must not gate inference (accept n−m, not
  n−1)**: today the per-frame metadata path is synchronous under the
  shared controller lock — `BurnEngine::update_controller`
  (`cam-burn/src/engine.rs`, `update_channel_stats`/`tone`/`histogram`/
  `zone` + `rotate_stats`) and MNN's equivalent stats block
  (`mnnengine.rs` ~3606-3650) run while the other worker's `predict()`
  (`cam-burn/src/engine.rs`) blocks on the same mutex and
  `features.rs` reads `ready_stats()`. If summarizing/processing the
  metadata ever takes longer than the interframe interval, the next
  inference stalls waiting for frame n−1's metadata to become ready.
  Desired design: **never wait** — take a snapshot of the last available
  (`ready_from_predict`) metadata, release the lock, and feed that to the
  next inference even if it is m frames old (n−m, bounded by an
  age/timestamp so guards can reject overly stale values); processing can
  then happen off the inference critical path. Follow up later.
- **TODO — initial metadata converges too slowly over the first few
  frames (2026-12-12)**: the startup segment outputs near-black or
  heavily cast content until the 3A/controller stack settles — device
  stats show frame 1 at `non-black 0.3–3.3 %` (max already 255),
  frames ~5 at 48–60 %, and only frames 25–30 reaching 72–82 % with
  rgb means climbing `[18,26,26]` → `[65,84,80]`; CCT estimates also
  wander for tens of frames (5478 → 4974 → 4885 in one session). At
  ~1.1 s/frame (burn_cpu) that is ~30 s of visibly wrong output.
  First attribute the ramp: **camera-side AE/AWB convergence** vs
  **controller warm-up** (the burn path starts from
  `extract_metadata`'s hardcoded `wb=[1,1,1]`, `exposure=0.033`,
  identity-CCM fallback — see the `extract_metadata` TODO above).
  Directions once split: seed the running-contract fields from frame
  1's stats immediately instead of waiting for the EMA/guard loop,
  and/or run a fast warm-up pass over frame 1's stats before the
  first presentation; target ≤5 frames to a fit value.
- **TODO — burn_vulkan performance (wgpu/cubecl)**: `burn_vulkan` is
  the priority perf concern (not `burn_cpu`). Bench on Mesa Turnip
  (direct-harness recipe, see findings doc): **167–178 ms avg** per
  1920×1080 LITE frame vs `mnn_vulkan` **87–95 ms** on the same stack —
  MNN is ~1.85× faster; cold first frame 5.5–7 s (shader compile).
  Phase attribution (2026-12-11, `FramePhaseTimings` + `burn phases:`
  log lines): main GPU execution is **at par** (~67 vs 76 ms); done —
  **batched readbacks (rectifier 4→1, decode stats 5→1) saved −24 ms**
  (191.64 → 167.75) and **GPU-side u8 quantize cut the frame readback
  24.9 → 6.2 MB (frame 24.8 → 19.9)**, but the u8 round proved the
  readback is **not payload-bound on UMA** — the fixed ~4.5 ms wgpu
  round trip dominates and mnn's 0.9 ms is zero copy, not a faster
  transfer. Remaining gap ~80 ms: rectifier predict ~40 (burn-only —
  the bench's mnn row runs no rectifier; ~0.5 ms/lazy-op host enqueue
  at test `opt-level = 0`, GPU exec+sync ~9), frame sync+pack ~20,
  host upload/enqueue (partly opt-0-inflated — APK builds at opt 2).
  Levers in order: **zero-copy output** (below — eliminates the round
  trip; cutting bytes further does not), rectifier off critical path
  (metadata n−m), rectifier cadence, opt-level measurement at APK
  settings. Findings: `docs/isp/20261210-burn-vulkan-vs-mnn.md`
  (Diagnosis 6).
  **Landed (2026-12-13)**: the Burn display pack writes straight into the
  output AHB on the GPU (`anw/src/wgpu_pack.rs`), with `BurnEngine` owning
  the `WgpuSetup` it runs on; statistics are parsed on a reader thread so the
  worker no longer stalls; the readback cadence is
  `SOFTISP_BURN_STATS_STRIDE`, forced to every frame by the controller's
  scene-change signal (and by the rectifier's output movement); scene change
  also raises the AWB/tone response alphas. Docs:
  `docs/architecture/BURN_FRAMEWORK.md`,
  `docs/isp/20261213-burn-stats-readback.md`,
  `docs/isp/20261213-burn-mnn-ahb-alignment.md`.
  **JIT memory / AOT analysis (2026-12-15)**:
  `docs/isp/20261215-burn-cubecl-jit-memory-aot-analysis.md` — the WGSL path
  keeps an unbounded pipeline cache and persists nothing; wgpu 30's
  `PipelineCache` (Vulkan) is the only lever that skips the driver compile,
  and the vendored `cubecl-wgpu` is the place to wire it.
- **TODO / in progress — proximity + IMU-driven warp-block stabilization
  (2026-12-12)**: aid the warp block's EIS with the Android sensors via
  the NDK. Analysis: `ASensorManager_getInstance` →
  `ASensorManager_getDefaultSensor` (proximity / gyro / accel) →
  `ASensorManager_createEventQueue` on the worker thread's `ALooper`
  (`ALooper_prepare(ALLOW_NON_CALLBACKS)`) → `ASensorEventQueue_enableSensor`
  + `setEventRate` → `ALooper_pollOnce(0)` + `ASensorEventQueue_getEvents`
  (non-blocking drain); symbols come from `ndk-sys`, linked against
  `libandroid.so`. Implemented in `anw/src/proximity.rs`: `SensorSource`
  (proximity + gyro + accel), `ImuFusion` (complementary filter: gyro
  integration corrected by the accel gravity vector for roll/pitch,
  gyro-only yaw), `ProximityStabilizer` (hysteresis 3→5 cm + EMA gain),
  and `WarpStabilizer` (EIS compensation → `[1,H,W,2]` grid, blended
  toward identity by the gain). Wired in `pipeline_runner` behind
  `SOFTISP_EIS` (or `/sdcard/download/softisp-eis-on`): poll → fuse →
  `ProcessParams::warp_grid`. Remaining: base motion is gyro-only today
  (deshake/EIS trajectory smoothing not yet wired), focal length is
  approximated as frame width, needs on-device validation, then default.
- **TODO / in progress — wire LSC strength to the lens VCM position
  (2026-12-12)**: LSC was a fixed ratio derived only from exposure gain
  (`controller_tone.rs`). `IspController` now carries
  `vcm_position: Option<f32>` (`set_vcm_position`/`get_vcm_position`,
  `0.0` = unknown sentinel) and the tone update drives LSC from it
  (`0.20` at infinity → `0.50` at macro, placeholder linear model until
  per-lens shading calibration exists), falling back to the exposure-gain
  estimate when no VCM is supplied. Fed from
  `IspParams.vcm_position` in cam-burn, `cpu.rs` and `mnnengine.rs`.
  Remaining: nothing on the ISP side fills `IspParams.vcm_position` from
  the camera yet (the app never sets it), so the LSC stays on the
  exposure fallback until the camera/AF metadata path supplies the lens
  position.
- **TODO / in progress — vignetting-status stats block + VCM↔LSC
  calibration (2026-12-12)**: a stats block should (a) measure the actual
  lens-shading falloff from the frame (corner vs center luminance from
  zone stats), (b) report whether the ISP controller's LSC calibration has
  converged, and (c) use the measurement to correct the camera's VCM
  position reading and refine the VCM→LSC relation instead of the fixed
  linear placeholder. Design: `blocks/stats/vignetting.rs` exposes pure
  `center_corner_ratio(zone_stats, rows, cols)`; `IspController` gains
  `observe_vignetting(center, corner)` which EMA-smooths the measured
  falloff, nudges a bounded `vcm_offset` correction (so the reported VCM
  reading is adjusted, not trusted blindly), refines the LSC slope, and
  sets `lsc_calibration_done` once enough stable frames are seen; the tone
  update uses the corrected VCM. Fed from the engines' existing zone stats
  where they already set the VCM (cam-burn `update_controller`, cpu.rs,
  mnnengine.rs). Tests: synthetic zone grids with known falloff converge
  to the right VCM correction; calibration_done only after stability.
- **TODO / finding — LSC vs vignetting duplication (2026-12-12)**:
  `use_lsc` inserts a 4-plane `VignettingBlock` right after CFA and
  `use_vignetting` inserts a 3-plane one on the RGB tail, but both are the
  same radial gain model (`VignettingBlock::gain_map_channels`) driven by
  the same `lsc_strength` (burn pipeline feeds both from
  `context.lsc_strength`). HDR, HEAVY and PRO enable both, so the lens
  falloff is corrected twice. Fix: keep one domain (Bayer-domain LSC is
  physically correct, before demosaic) or split the strength. Related
  latent overlap: the warp block can also apply lens shading via
  `warp_shading` / `with_lens_shading`, which would duplicate the
  vignetting block if ever enabled together; no current code path enables
  both, so that one is latent only.
- **TODO (2026-12-13) — burn output zero-copy: import the output AHB as the
  GPU output buffer**: the MNN path runs `zero_copy = p.output_buffer.is_some()`
  and the GPU writes straight into the pre-allocated AHardwareBuffer, while
  burn reads the f32 RGB tensor back to the host every frame (**23.6 ms**
  measured) and only then writes the decoded bytes into the locked AHB. The
  readback is the cost; the final copy is not (the direct-write into
  `output_buffer` landed in `0fa80bd8` and already removes the extra host
  Vec/copy).
  Verified 2026-12-13: with `burn-vulkan` enabled, `cubecl-wgpu/spirv` *is*
  compiled (`burn-wgpu/vulkan → cubecl/vulkan → wgpu-spirv`) and
  `cubecl-wgpu/src/backend/vulkan.rs::create_storage_buffer` already imports
  its buffers into wgpu via `wgpu::hal::vulkan::Buffer::from_raw_managed` +
  `Device::create_buffer_from_hal`. But it always allocates its own
  device-local `VkDeviceMemory`, and no cubecl/wgpu public API accepts an
  externally allocated buffer (cubecl #1749, wgpu #7819/#11208). In the
  default `burn-wgpu` build the `spirv` path is not compiled at all.
  Options considered:
  1. **Wait for upstream** cubecl foreign-handle API (cubecl #1749 Option A:
     borrowed device memory, `Arc<dyn Any>` keep-alive, backend-neutral) plus
     a wgpu buffer-import API. Zero local effort, **no timeline** (issue
     unassigned, no PR, no milestone).
  2. **Patch/vendor `cubecl-wgpu`**: add an opt-in external-allocation hook to
     `WgpuStorage` and expose a storage handle for a caller-provided AHB,
     importing it as a `VkBuffer` (AHB handle via
     `VK_ANDROID_external_memory_android_hardware_buffer` — must be added to
     the device's enabled extensions, wgpu-hal does not request it — or the
     native fd via `VK_KHR_external_memory_fd` + `VK_EXT_external_memory_dma_buf`,
     enabled where supported: Turnip yes, the Adreno vendor HAL no) and
     wrapping with `create_buffer_from_hal`. Real zero-copy; medium effort;
     fork maintenance + fence/lifetime risk.
  3. **Reach into burn/cubecl internals from softisp without a fork** to call
     `create_buffer_from_hal`. Avoids a fork, but burn exposes no buffer or
     device handle, so it is as invasive as (2) and version-fragile.
  4. **Back cubecl's staging memory with the AHB**: removes the final host
     copy, not the GPU→CPU readback (the dominant cost). Small win.
  5. **Keep the readback and present the AHB through Path B**: already the
     current behaviour; no further win on the readback.
  6. **Move the display tail (or all inference) to softisp's `direct_vulkan`
     C++ path**, which already imports/exports AHB. Largest effort; gives up
     Burn for that stage.
  7. **Overlap the readback with presentation** (double-buffer the output
     AHB). Hides latency instead of removing it; no fork; bounded by the
     presenter's cost.
  **Decision: (2)**, shaped as an upstream contribution following cubecl
  #1749 Option A so it can land upstream rather than stay a fork. Rationale:
  it is the only option that removes the readback, reuses hal-import
  machinery cubecl already runs, and matches the design upstream has already
  sketched. Do (4)/(7) opportunistically meanwhile; (1) is the long-term exit.
  **Amendment (2026-12-13, after checking driver support)**: a cubecl fork is
  *not* required on this device. The extension matrix
  (`docs/isp/20261128-hotpath-optimization.md`) is: the Adreno vendor ICD
  exposes `VK_ANDROID_external_memory_android_hardware_buffer` but not
  `VK_EXT_external_memory_dma_buf`; Mesa Turnip is the opposite. wgpu-hal
  already enables the fd/dma_buf extensions where supported (Turnip), and the
  AHB extension is the only missing one on Adreno. Since `WgpuSetup` is
  public, softisp can build the device itself (replicating cubecl's
  `request_device` with `ExtendedFeatures` + the AHB extension) and
  `init_device(setup)` it, then import the output AHB as a `wgpu::Buffer`
  through `create_buffer_from_hal` and GPU-copy the display tensor into it.
  That route needs `ash` in `anw` (already in the tree via wgpu-hal), device
  injection into `BurnEngine`, and access to the output `CubeTensor` handle.
  Payoff is bounded: the output readback is 23.6 ms of an ~800 ms wgpu frame
  (~3%), versus the 287 ms stats readback. So decide the added complexity
  against that number before wiring it in.
  **Landed (2026-12-13, `6c095c22`)**: Burn now packs the display tensor on
  the GPU into one BGRA word per pixel (`B|G<<8|R<<16|0xFF<<24`, the fused
  shader's layout) and reads that back instead of the three f32 planes, so the
  readback is 4 B/px instead of 12 and both engines feed the presenter the
  same bytes. `PackedRgb` is canonicalized to 4 B/px (`bytes_per_pixel`,
  `pack_two_pixels` off by default). `DisplayBlock`'s primitive path now also
  emits the same ARGB8888 word (alpha added after the INT32 cast, `09636038`),
  and the Burn runtime pack reuses those constants. As in MNN, the display
  output is produced at runtime, so no model regeneration is required; the
  remaining open item is the true zero-copy import (options above).
  **Progress (2026-12-13)**: `cubecl-wgpu` is now vendored under
  `vendor/cubecl-wgpu` with the AHB device extension enabled when supported
  (`[patch.crates-io]`), verified to build under both `burn-wgpu` and
  `burn-vulkan`. Next: reach the output tensor's wgpu buffer through Burn's
  `extension` feature (`Tensor::into_dispatch` + a `backend_extension`
  trait), import the AHB as a `wgpu::Buffer`, and GPU-copy into it.
  **API map (2026-12-13)**: with `burn/extension`, `Tensor::into_dispatch()`
  yields a public `DispatchTensor`, and `burn_dispatch::DispatchKindConversion
  ::<Cube>::try_into_backend` returns `BackendTensor<Cube>` whose `.float()` is
  the `CubeTensor` (public `client`/`handle`). `client.get_resource::<S>` then
  yields the `wgpu::Buffer`, but `S` (the `WgpuServer<AutoCompiler>` alias) is
  not re-exported by `burn`/`burn-wgpu`, so cam-burn needs direct
  `burn-wgpu`/`burn-dispatch`/`cubecl` dependencies (all already in the lock)
  to name it. That wiring is the next step.
  **Dead end found (2026-12-13)**: even with `burn/extension`, the `Cube`
  dispatch variant is `burn_fusion::Fusion<CubeBackend>` whenever
  `burn-cubecl/fusion` is on, and `FusionTensor` exposes no way to get its
  materialized inner tensor without a readback. That was caused by
  `burn-wgpu`'s default features pulling `fusion`; with `burn-wgpu`
  `default-features = false` in cam-burn, `Cube` is the plain `CubeBackend`
  and the bridge yields a real `CubeTensor` (`wgpu_output::wgpu_tensor_buffer`).
  **Landed (2026-12-13)**: `BurnEngine` now owns the `WgpuSetup` (created once
  via `Device::wgpu_options().init_with_setup()`), so the exact
  `wgpu::Device`/`Queue` that owns the tensors is available to the app. For an
  AHB output the engine stages the `[1,3,H,W]` display tensor instead of
  reading it back; `anw` imports the output AHB as a `wgpu::Buffer` on that
  device and runs one compute pass (`anw/src/wgpu_pack.rs`) that packs the RGB
  planes into BGRA words **directly into the AHB**. No readback, no CPU blit,
  no intermediate packed buffer: the display buffer is written once, by the
  GPU, and the pass waits for completion before the AHB goes to the
  presenter (no release fence needed). The CPU window stays as the fallback
  when the AHB import is unavailable.
- **TODO — burn_vulkan pipeline path (on-device)**: burn_vulkan exists
  only behind the build-time `burn-vulkan` feature
  (`ENGINE_NAME = "burn_vulkan"` in `anw/src/app.rs`); the shipped
  build selects `burn_cpu` and the first on-device session ran CPU at
  ~1.1 s/frame. Wire the Vulkan path into the running pipeline: (a)
  make `burn-vulkan` an APK/shim build option and confirm the FUSED
  app-shaped chain (rotate replay, stats downscale strip) builds and
  runs under `BurnBackend::Vulkan`; (b) clear Diagnosis 3 — the vendor
  Adreno HAL rejects cubecl's module (`VK_ERROR_UNKNOWN`, poisons the
  device), so it currently runs only on Mesa Turnip; (c) verify
  engine auto-selection picks it over `burn_cpu`/`mnn_vulkan`
  (both register at the same `BURN_PRIORITY` 100).
- **TODO — LITE explicit downscale block**: LITE's undeclared 480×540
  graph output at 1920×1080 input is an artifact of `CfaBlockPacked`
  stride-2 quads plus 4→3 demosaic at the same grid
  (`profile_builder.rs`, `demosaic.rs`); make the reduction an explicit
  downscale block instead (direction agreed, not yet implemented).
  Findings doc, "Geometry finding".

## Status (2026-12-10) — Runtime profile auto-detection; CI gate at class 7 (fix deferred)

- **Runtime profile refactor (`ce97c322`)**: getenv config switches replaced
  by early runtime auto-detection (driver probing, AHB import, engine
  choice); settings live in a runtime profile config struct and startup
  logs which config is active (`direct vulkan profile: driver=… dma_buf=…
  mode=0`). AHB low-level code moved into `cam-rust/cam-native-android`.
  Device verified: 270 frames non-black 100%, frame presented, zero
  "AHB import is off" spam.
- **CI gate repair classes 1–6 landed** (avx2 SIMD, MNN pin, buffer mode +
  `MNN_GPU_TIME_PROFILE`, clang+libc++, NDK `-idirafter` headers, bionic
  host stubs, no-MNN doc excludes): all no-MNN jobs green since run
  `48374224100`, `Rust Lint (with MNN)` green since `48388739831`. Full
  per-class log: `docs/testing/20261210-ci-gate-repair.md`.
- **TODO (CI) — class 7: C++ stdlib ABI mismatch at the MNN FFI boundary**:
  both with-MNN link jobs still fail (`undefined symbol:
  MNN::Interpreter::getSessionInputAll[abi:cxx11]…`) because the MNN libs
  are clang+libc++ (the chrono fix) while the Rust-side wrapper compiles
  with host g++/libstdc++ and links `-lstdc++`. No flag reconciles two
  compiled ABIs, so the fix is structural: a new build-support crate
  `cam-rust/cam-isp-cpp` owning the whole C++ span (stdlib auto-detect
  from `libMNN.so`, compiler selection, the wrapper units, NDK setup, the
  runtime `-l`), plus CI coverage of the {android, linux} × {clang, gcc}
  combos (android cross build; `cam-rust/lib/` is gitignored, so
  compile-only unless android libs get committed). Deferred 2026-12-10 by
  decision — device/local android path is unaffected; diagnosis and plan
  in `docs/testing/20261210-ci-gate-repair.md` (class 7).

## Status (2026-12-09) — Loader naming reconciled; shim build repaired

- **Loader chain**: the loader-reconcile merge left two bindings behind —
  `cam-isp` linked `-lsoftisp_vulkan` and `retune_mnn_libs` retuned MNN's
  `DT_NEEDED` to `libsoftisp_vulkan.so`, while the shim, `push-test-libs.sh`,
  `build-apk.sh` and `SOFTISP_VULKAN_LOADER.md` had moved to the wrapper
  scheme (`vulkan.*.so`, shared SONAME `vulkan.system.so`). Nothing built or
  pushed `libsoftisp_vulkan.so` anymore, so core/MNN `DT_NEEDED` resolved
  against a stale pre-GDPA copy. Now the link-time alias `libsoftisp_vulkan.so`
  carries SONAME `vulkan.system.so`, the retune targets `vulkan.system.so`
  (migrating the old entry), runtime `dlopen` preferences ask for
  `vulkan.system.so`, and `push-test-libs.sh` rejects both stale names.
  Verified with `readelf` on the core + MNN libs; staged to
  `/sdcard/download`. Supersedes the binding half of the 2026-11-30 rename
  block below. See `docs/build/20261130-shim-mnn-convert-crash.md`.
- **Shim build repaired**: `d6848b43`/`fa4cb9a3` shipped the shim without ever
  compiling it (CI neither builds, tests, nor clippies `android-shim-app`):
  four `flush_to_configured` call sites had no method (E0599 — the cdylib
  itself did not build), a single-element loop failed
  `clippy::single_element_loop`, and `vulkan_wrapper_rank`'s last-resort
  `Some(200)` contradicted its own test for the `System` family. All three
  fixed; `flush_to_configured` drains the ring to the configured file sink
  only while it is enabled. See
  `docs/build/20261209-shim-flush-to-configured.md`.
- **Test hygiene**: on the Termux host `cfg!(target_os = "android")` is true,
  so shim tests appended 1000-line overflow bursts into the live
  `/sdcard/download/softisp-app.log` (5000 had accumulated). Tests now use a
  per-process temp log; the polluted file was restored to its last real line.
- **Gate**: `cargo fmt --all --check`; clippy `-D warnings` for cam-isp
  (`rectifier direct_vulkan`), cam-hal-android, softisp-anw, softisp-shim;
  `cargo test -p cam-isp --lib --features rectifier` → 862 passed;
  `cargo test -p softisp-shim` → 12 passed; `./build-test-apk.sh` →
  `target/debug/apk/softisp-test.apk`.
- **Pending on device**: install the fresh shim APK (the installed one
  predates the wrapper preselect), reload, then verify `engine direct_vulkan`
  presents frames (camera error 4 status) before stepping to the MNN engine —
  blocked while the device is locked (`Background activity launch blocked`
  from Termux).

## Status (2026-12-11) - Block types, chain validation, shared builds

- **`BlockKind` stage tags (cam-isp)**: non-exhaustive enum with
  `parent()`/`is_a()`, `name()` and `tensor_alias()`; `IspBlock::kinds()`
  reports every stage a block provides (fused RAW heads, demosaic+ccm,
  tone+gamma, EE, stats, calibration, ...). Metadata only - behaviour stays on
  the trait. See `docs/architecture/BLOCK_TYPE_MODEL.md`.
- **Chain validation safety net**: `pipeline::validate_chain` reports tensors
  that nothing produces, are not the head input and are not declared runtime
  inputs, naming the offending block and its kinds; `GraphComposer` logs the
  report. Burn's input builder also lists graph inputs with no block default.
- **Shared builds**: `build.sh` + `scripts/build-env.sh` align every local
  cargo invocation with cargo-apk2 (same triple, target dir, rustflags, NDK
  env), and `./build.sh test` runs one feature set with `cam-isp/rectifier`.
  See `docs/build/UNIFIED_BUILD.md`.
- **Test tiers**: benchmark and 4K tests are ignored by default; the
  isp-rectifier ONNX targets require `--features onnx-runtime`. Light tier:
  896 passed, 0 failed, 6 ignored.
- **Plans**: `BLOCK_TYPE_MODEL.md` (B1-B12), `BLOCK_CATALOG.md` (C1-C7),
  `MODULARIZATION_PLAN.md` (M1-M22), `PLATFORM_ISOLATION.md`,
  `BACKEND_EXTRACTION_PLAN.md` (cam-mnn / cam-onnx sequencing).
- **Pending**: validate `IspFusionPatterns` against kinds (B7), catalog
  implementation (C1-C7), block simplifications (M18-M21, M19 still open), and
  the `burn_vulkan` runtime test (core builds keep being interrupted by
  restarts).

## Status (2026-12-08) — Burn is the primary inference engine

- **Default switched**: `softisp-anw` enables `burn` by default and selects
  `burn_cpu`; `mnn` stays available as an opt-in feature. Burn factories take
  priority 100 (MNN 99, CPU 70), so `select_engine()` returns Burn whenever the
  factories are registered.
- **Primitive opset enforced**: `BurnEngine::build` retargets the app's FUSED
  chain (which requests fused `isp.*` ops) to `Primitive` before matching it
  against the committed models.
- **Orientation replay**: `RotateBlock`'s permutation is stripped from the
  structural match and replayed on the host, since the committed models come
  from rotate-free canonical chains.
- **Verification**: 19 `cam-burn` tests, 862 `cam-isp` rectifier tests, and
  `softisp-anw` checks for both `burn` (default) and `mnn`. See
  `docs/isp/20261208-burn-primary-engine.md`.

## Status (2026-12-08) — MNN Vulkan session-create crash fixed

- **Root cause**: the deployed Vulkan passthrough wrapper resolved device-level
  commands (`vkCreateFence`, queues, command buffers) through instance
  `vkGetInstanceProcAddr`. The Adreno ICD returns null there, so MNN jumped to
  `pc = 0` while creating the session. The stale wrapper was `vulkan.system.so`
  md5 `524f32f9…` (277 840 bytes), built before the dispatch fix.
- **Fix**: `scripts/gen_vulkan_loader.py` now resolves device commands through
  cached `vkGetDeviceProcAddr`, tracks multiple instances/devices, keeps
  `g_gdpa` valid across probe-instance destruction, and turns an unresolved
  command into a Vulkan error instead of a null call. Verbose diagnostics are
  behind `SOFTISP_VULKAN_DEBUG=1`.
- **Verification**: the shim app's exact FUSED graph (20 040-byte ONNX,
  1600×1200 RAW, `PackedRgb`, portrait) crashes with the stale wrapper and
  creates a session + runs (`runSession err=0`) with the regenerated wrapper.
  `scripts/test_vulkan_loader.py` covers device-only and instance-only ICDs.
  See `docs/build/20261207-vulkan-session-crash-findings.md`.
- **Deploy**: `./build-test-libs.sh --loader-only && ./push-test-libs.sh`
  stages wrapper md5 `e2645095…` (373 456 bytes) to `/sdcard/download`; the app
  only needs a reload, not a core or APK rebuild.

## Status (2026-11-30) — Burn full-pipeline inference engine

- **Burn engine crate landed**: `cam-rust/cam-burn` is a workspace crate that
  imports the 267→20 rectifier model and the composed primitive-mode ISP graph
  with the official `burn-onnx` 0.22 importer. Generated Rust and embedded
  BurnPack weights are committed, so default builds never compile the ONNX
  importer or need network access.
- **Real pixel backend**: `BurnEngine` no longer delegates pixels to
  `CpuEngine`. `BurnPipeline` executes the same primitive LITE/MED/HEAVY/FUSED
  `IspBlock` chains that MNN supports, feeds block defaults plus per-frame
  `ProcessParams`/`IspParams`/controller tensors, decodes every `OutputFormat`,
  and fills aux/stats. The FUSED primitive head splits packed INT32 words into
  u16 lanes on host and uses the 2x1 CFA Conv, so it produces the same `W/2`
  RGB geometry as the other profiles instead of silently cropping to `W/4`.
- **App wiring** (superseded 2026-12-08): `softisp-anw` registers the Burn
  factory and selects `burn_cpu`; Burn is now the default feature and its
  factories take priority 100. See the 2026-12-08 Burn status above.
- Hermetic coverage includes all four supported profile chains, all output
  formats, generated metadata, and explicit failures for unsupported chains,
  opsets, warp inputs, and malformed tensors. Latest verification on
  2026-11-30: 17 `cam-burn` tests and 863 `cam-isp` rectifier tests pass; full
  per-crate clippy is clean. See P2i and
  `docs/isp/20261130-cam-burn-master-verification.md`.

## Status (2026-11-30) — Project Vulkan loader renamed to `libsoftisp_vulkan.so`

- **Why**: a bundled file named `libvulkan.so` shadows
  `/system/lib64/libvulkan.so` for the whole process namespace, mixing the
  project loader with the platform one. Every local binding now uses
  `libsoftisp_vulkan.so`:
  - `anw/build.rs` builds/sonames the loader as `libsoftisp_vulkan.so` and
    removes any stale `libvulkan.so` from the runtime-lib dirs;
  - `cam-isp/build.rs` links `direct_vulkan` builds with `-lsoftisp_vulkan`
    (the NDK `libvulkan.so` stub is only used for non-Android targets);
  - `scripts/build_mnn_libs.sh` retunes MNN's `DT_NEEDED` to
    `libsoftisp_vulkan.so`; `build-test-libs.sh` re-applies the retune after
    every build; `push-test-libs.sh` fails if any staged lib still NEEDs the
    platform name and drops the stale staged copy;
  - the shim's `RUNTIME_DEPENDENCIES` preloads `libsoftisp_vulkan.so`
    (one reinstall of `softisp-test.apk` required);
  - runtime dlopen sites (`gpu_probe`, `cam-hal-android` display) prefer the
    project loader and keep the platform names as fallback.
- Verified: core `DT_NEEDED` = `libsoftisp_vulkan.so` + `libMNN*` (no
  platform loader), loader SONAME matches, MNN libs retuned,
  `push-test-libs.sh` guard passes, shim 8/8 tests, `cargo fmt --check` and
  `clippy -D warnings` clean for `cam-isp` (`direct_vulkan`),
  `cam-hal-android`, `softisp-anw` (`--all-features`), `softisp-shim`.

- **Burn engine crate landed**: `cam-rust/cam-burn` is a workspace crate that
  imports the 267→20 rectifier model and the composed primitive-mode ISP graph
  with the official `burn-onnx` 0.22 importer. Generated Rust and embedded
  BurnPack weights are committed, so default builds never compile the ONNX
  importer or need network access.
- **Real pixel backend**: `BurnEngine` no longer delegates pixels to
  `CpuEngine`. `BurnPipeline` executes the same primitive LITE/MED/HEAVY/FUSED
  `IspBlock` chains that MNN supports, feeds block defaults plus per-frame
  `ProcessParams`/`IspParams`/controller tensors, decodes every `OutputFormat`,
  and fills aux/stats. The FUSED primitive head splits packed INT32 words into
  u16 lanes on host and uses the 2x1 CFA Conv, so it produces the same `W/2`
  RGB geometry as the other profiles instead of silently cropping to `W/4`.
- **App wiring** (superseded 2026-12-08): `softisp-anw` registers the Burn
  factory and selects `burn_cpu`; Burn is now the default feature and its
  factories take priority 100. See the 2026-12-08 Burn status above.
- Hermetic coverage includes all four supported profile chains, all output
  formats, generated metadata, and explicit failures for unsupported chains,
  opsets, warp inputs, and malformed tensors. Latest verification on
  2026-11-30: 17 `cam-burn` tests and 863 `cam-isp` rectifier tests pass; full
  per-crate clippy is clean. See P2i and
  `docs/isp/20261130-cam-burn-master-verification.md`.

## Status (2026-11-28) — Vulkan loader integration

- **Project Vulkan loader landed**: `anw/build.rs` builds
  `vulkan_loader/softisp_vulkan_loader.cpp` into
  `libsoftisp_vulkan.so` (renamed from `libvulkan.so` on 2026-11-30 so the
  bundled file never shadows the platform loader), stages the installed
  Adreno hwvulkan HAL as
  `libsoftisp_vulkan_adreno.so` when available, and both APK and shim-test
  packaging verify the hashes. On Adreno the loader uses hwvulkan directly; on
  every other platform it forwards to the Android system loader, keeping the
  SIMD copy into worker-owned BLOB AHB/Vulkan memory. See
  `docs/guides/SOFTISP_VULKAN_LOADER.md` and the driver survey in
  `docs/isp/20261128-hotpath-optimization.md`.
- **Direct Vulkan is now explicit opt-in only**: enabling the feature no longer
  lets it win `auto` engine selection in host tests.
  `select_engine_by_name("direct_vulkan")` still resolves it. 863 `cam-isp`
  lib tests pass with `rectifier,direct_vulkan`; 51 `softisp-anw` tests pass.
  See `docs/isp/20261128-direct-vulkan-engine-selection-fix.md`.
- **RAW16 camera AHB dma_buf zero-copy path landed for capable ICDs**: direct
  Vulkan enables `VK_KHR_external_memory_fd` /
  `VK_EXT_external_memory_dma_buf`, imports the camera AHB fd as a cached
  `VkBuffer`, and dispatches `raw16_bgra_strided.comp` into the AHB-backed
  storage image. The built-in Adreno HAL lacks dma_buf and keeps the BLOB
  de-stride fallback; Turnip measured 0.571 ms/run and 0.895 ms/run in the
  ignored on-device test. See `docs/isp/20261128-raw16-fd-zero-copy.md`.

## Status (2026-11-26) — packed-preview perf work

- **Output AHB zero-copy path landed, on by default** (2026-11-26). Each ISP
  worker owns one large, permanently mapped `AHardwareBuffer` bound to the
  session output tensor before resize; `mnn_run_ahb_output()` waits for the GPU
  write and returns with no `copyToHostTensor`. `IspFrame::new_external()`
  removes the per-frame `width * height * 4` host allocation. Disable without a
  rebuild with `SOFTISP_OUTPUT_AHB=0` (also `off`, `false`, `no`),
  `SOFTISP_OUTPUT_AHB_OFF`, or `/sdcard/download/softisp-output-ahb-off`;
  `SOFTISP_VERBOSE` / `/sdcard/download/softisp-verbose` adds per-frame slot
  traces. No cross-engine wait: a worker only waits for its own presenter
  handoff. The output slot is now sized for the fused graph's `H*W*16` worst
  case, the C wrapper verifies a real AHardwareBuffer and rejects any in-run
  resize that would re-acquire the output tensor, and `-10` logs the tensor
  flags/device, AHB capacity and host-pool status before falling back. Signed
  default-on APK rebuilt with the AHB hardening; on-device relaunch/log
  evidence is still pending. Ownership analysis:
  `docs/mnn/20261126-mnn-output-tensor-buffer-ownership-ahb-feasibility.md`.
  **Binding-loss debug (2026-11-26, in progress):** the device log still shows
  120 `AHB output binding lost` and 10 `still busy after 1M yields` warnings
  despite the hardening fix, so the root cause is being traced in
  `docs/isp/20261126-ahb-output-binding-loss-debug.md` before any new patch.
  **Update (2026-12-08):** the AHB output is not readable from the CPU after the
  GPU run even when the binding is installed, so a CPU-blit presenter can only
  show black. The AHB output path is now gated on Path B being available; see
  `docs/isp/20261208-ahb-output-not-cpu-readable.md`.
- **Output rotation moved to a standalone block** (2026-11-26): the fused
  display path's `Transpose` / `Slice` rotation collapsed rotate mode 3 to
  `600x2` on device. `RotateBlock` now applies orientation to the float RGB
  frame with primitive `Transpose` + `Gather` flips before `DisplayBlock`, which
  is display formatting/packing only. Arbitrary-angle rotation is left to a
  later GPU warp stage. Regression tests cover geometry and pixel permutation
  for every mode and assert the stage is inserted directly before display.
  Root-cause notes:
  `docs/isp/20261126-fused-rotation-regression-debug.md`. Camera2
  `SENSOR_ORIENTATION` now maps directly to clockwise rotate modes, so
  `90 → 1` instead of the old inverted `90 → 3`. Device check after permission
  was granted: core MD5 `5d8eea39…` loaded, `verify` PASS (8 libraries), zero
  `last 600x2` lines, `rotate: mode 1 (800x600 -> 600x800)`, and steady
  `last 600x800` stats. The shim push/verify loop now stages plain
  `libc++_shared.so` from Termux and preserves the shim's pre-core MD5 lines;
  see `docs/isp/20261126-shim-staged-core-shadowing-debug.md`.
- **Hermetic test warnings cleaned** (2026-11-26): stale `cam-ipa` scaffolding
  and `upload_cache` switch helpers were fixed at the root instead of
  suppressed; `AhwBuffer::new()` now rejects geometry/format mismatches.
  `docs/isp/20261126-cargo-test-warning-cleanup.md`.
- **Runtime tensor uploads de-duplicated** (`d378a372`). `set_extra_inputs()`
  queued ~60 writes/frame through `copyFromHostTensor`; ~18 of them were
  defaults immediately overwritten by explicit values. Writes are now buffered
  by name and flushed once with the final value. Device measurement before the
  change: 173 ms of 311 ms/frame was tensor upload latency.
- **Pipelined dual engine** (this session): the app loop runs two ISP workers,
  one pinned per Vulkan engine, with sequence-numbered results reordered on the
  presenting thread, so camera capture/staging overlaps inference.
- **Per-phase perf probe** (this session): `probe_4k_perf` now aggregates prep,
  infer, post and total durations, and its ignored MNN test links on Android
  because `cam-isp/build.rs` always emits the NDK system libraries. The false
  packed-u8 output-channel warning and the probe's packed-byte blank-frame check
  are fixed. It is split into per-profile ignored tests (`perf_4k_fused`,
  `perf_4k_med`, `perf_4k_heavy`, `perf_4k_whole`, `perf_4k_unified`,
  `perf_4k_dual`); `perf_4k` remains the FUSED-only breakage check and
  `perf_4k_all` is the explicit full matrix. See
  `docs/isp/20261125-perf-phase-instrumentation.md`.
- **Stats readback no longer paid twice** (this session): both app workers now
  share one `Arc<Mutex<IspController>>` via `MnnEngine::share_controller()`,
  engine A keeps stats on, and engine B calls `set_stats_enabled(false)` before
  workers start. `DualGpuEngine` delegates `controller()` to engine A instead of
  carrying a second unused instance. Unit tests cover shared handles and the
  stats switch. Both unrelated `cam-isp --lib` failures are now fixed: the
  forced-input16 head uses a Vulkan-safe FLOAT32 input, and packed-display
  decoding requires a one-channel output tensor. See
  `docs/isp/20261125-cam-isp-lib-failures.md`; the MNN lib suite is now
  856 passed, 0 failed, 2 ignored after rebasing onto the current `master`.
- **Staged frame phases** (this session): `MnnEngine` gained opt-in
  `prepare()` / `run_prepared()` / `finish()` with opaque session tokens, and
  both camera workers now prep before capture, present before deferred stats,
  and fall back on first frame or geometry change. `process()` keeps its old
  single-call contract. See `docs/isp/20261125-staged-frame-phases.md`.
- **External cancellation implemented** (2026-11-26): `PipelineHandle` is a
  cloneable, idempotent stop signal exposed through the `anw` C ABI; the activity
  loop joins workers, clears camera/reorder state, releases the surface and
  exits. Hermetic `softisp-anw` tests are 49/49 and `cam-isp rectifier` is
  831 passed/2 ignored on the current tree. See P2d and
  `docs/isp/20261126-p2d-cancellation.md`.
- **APK build unblocked** (this session): the stale `jni` workspace member was
  removed because no such crate exists in the repository, and the inert
  per-package profile sections in `cli/Cargo.toml` were dropped. `./build-apk.sh`
  now completes cleanly and produces `target/debug/apk/softisp-camera.apk`.
  See `docs/build/20261125-build-apk-workspace-repair.md`.
- **Force-update recovery** (this session): `master` was rewritten upstream
  with a combined IPA/CLI history that no longer contained the earlier
  forced-input16, packed-output, and workspace/build fixes. The rebase restored
  those patches and the two graduated build/ISP analysis docs, so the staged
  work sits on top of a verified baseline rather than a regressed one.
- **Repo resynced and ANW repaired** (this session): all pushed commits were
  rebased onto the current `origin/master`, the missing
  `anw/src/presentation.rs` FFI wiring was repaired, and workspace rustfmt
  defaults were applied in a formatting-only commit. `cargo fmt --all -- --check`,
  the cam-isp/app/anw lint and unit suites, and the real-MNN staged test are
  clean. See `docs/build/20261125-anw-presentation-module.md`.
- **APK rebuilt** (this session): `./build-apk.sh` produced a signed
  `target/debug/apk/softisp-camera.apk`. A packaging audit found that step 3
  still ships the previous app library; see P2e and
  `docs/build/20261125-apk-step3-stale-lib-audit.md`.
- **Branch audit** (this session): all 62 local branches were inspected with a
  strict three-day window. Only five recent patches on `local-fixes` lack an
  upstream equivalent; see P2f and
  `docs/overview/20261125-local-branch-audit.md`.
- **P2f patches reviewed** (2026-11-26): three patches were already applied or
  superseded, one stale docs patch was adapted to the `anw/` layout, and one
  Android resource patch was skipped as unrelated churn. See P2f and
  `docs/overview/20261126-p2f-patch-review.md`.
- **Application code moved to `anw/`** (P2g, 2026-11-25): `android-app/` now holds
  only the manifest and `Sources/res`; `anw/` owns `android_main`, camera
  capture, pipeline, presentation, storage, crash logging, and the raw-frame C
  ABI. NativeActivity loads `softisp` (`libsoftisp.so`). The stale
  `libcam_camera_app.so` packaging path is retired. See
  `docs/ipa/ANW_SPLIT_PLAN.md`.
- **HEAVY MNN test repaired** (this session): `test_mnn_engine` now fills the
  new zero-copy `ProcessParams` fields via `ProcessParams::new()`, passes the
  profile's real head block for pre-converted models, uses the real sensor
  height, and derives expected frame bytes from `IspFrame` geometry/format.
  HEAVY converts 91 ops, runs, and returns a valid frame; a standalone ignored
  `test_mnn_heavy_profile` was added. PRO still fails conversion on unsupported
  ops and is tracked separately.
- **P2b re-verified against the current MNN tree:** the fork's Vulkan backend
  imports per-tensor AHBs via `setDevicePtr(..., MNN_MEMORY_AHARDWAREBUFFER)`
  and `VulkanBufferFromAHB`, so two workers can bind different buffers without
  serialization. Rebuilt via `scripts/build_mnn_libs.sh arm64-v8a`. The older
  claim that Vulkan ignores the flag applied to the vendored headers-only tree,
  not the linked fork. The APK is now wired to an **on-by-default** output AHB
  slot; opt out with `SOFTISP_OUTPUT_AHB=0` / `SOFTISP_OUTPUT_AHB_OFF` /
  `/sdcard/download/softisp-output-ahb-off`. The host-copy fallback remains for
  API < 26, failed import, and non-AHB callers. See
  `docs/isp/20261126-output-copy-zero-copy-audit.md`.
- **P2h overlap / allocation fast path recorded** (2026-11-26): extend the
  staged phases so camera DMA fills a pre-bound input AHB while the next frame's
  metadata tensors are prefilled, and hand the output AHB to Android for display
  while stats readback updates the next controller state. Also audit buffer
  zeroing as a warm-up cost and add explicit AHB fence tokens. Tracked as TODO
  below; depends on P2b and on-device fence/lifetime validation.
- **P2h fence foundation landed** (2026-11-26): generation-tagged fence tokens
  now travel through `ProcessParams`, `cam-ipa` owns sync fds and AHB slot
  generations, and the Android HAL passes acquire fds into
  `AHardwareBuffer_lock` and captures release fds from
  `AHardwareBuffer_unlock`. `run_prepared()` rejects cross-generation AHB
  bindings. The non-Android dmabuf/sync_fd equivalent is a separate TODO below.
  Verified with fmt, workspace check, canonical clippy, 2 `cam-types` / 3
  `cam-hal` / 2 `cam-onnx` / 6 `cam-motion` / 10 `cam-ipa` / 840 `cam-isp` /
  49 `softisp-anw` hermetic tests and 875 real MNN tests. On-device logs after
  the P2h APK showed no fatal/panic/kill; one recoverable camera error 4 was
  followed by session-ready and continued frames.
- **Critical-path phase instrumentation** (2026-11-26): `IspFrame::aux.timing`
  now carries setup, tensor-upload, inference, output and deferred-readback
  durations, and `probe_4k_perf` prints the visible split with a focused
  `perf_critical_path` case. See
  `docs/isp/20261126-critical-path-instrumentation.md`.
- **Upload path shortened** (2026-11-26): `20dbcfe1` caches the last successful
  value per session slot so unchanged tensor writes stop paying a host→device
  barrier, and `09c95a62` recycles per-slot host scratch buffers so fixed-shape
  coefficients (warp grid/LUT) are not reallocated each frame. The dedup is now
  **off by default** after a blue-frame report: `SOFTISP_CACHE_ON` /
  `/sdcard/download/softisp-cache-on` brings it back without a rebuild. Host
  scratch reuse stays active either way. A follow-up capture with the
  always-upload build stayed normal for 170 sampled frames while 3A and a
  recoverable camera error still occurred, so the default stays off. See the
  critical-duration backlog below.
- **Output metadata cached on the visible path** (2026-11-26): `prepare()` now
  stores the output shape/type-derived layout and the tensor-name `CString`s in
  `PreparedMeta`, so `run_prepared()` no longer repeats those FFI reads and
  allocations between `runSession` and presentation. Three pure layout tests
  pass with real MNN enabled.
- **P3 WB/CCM tensor names normalized** (2026-11-26): canonical registry names
  are emitted by the WB/CCM blocks, with legacy aliases accepted by `MnnEngine`.
  Verified with 851 rectifier / 886 real-MNN tests and three ignored MNN probes;
  see `docs/isp/20261126-p3-runtime-tensor-names.md`.

## Critical-duration optimization backlog (2026-11-26)

`perf_critical_path` defines the visible frame as
`camera fill → prepare/upload → runSession → output handoff`, with 3A readback
deferred onto the worker. `runSession` is the irreducible floor; everything
around it can be overlapped, deduplicated or removed. Ranked by expected payoff
at 4K:

| # | Change | Phase attacked | Status |
|---|--------|----------------|--------|
| 1 | Hand the finished frame to the compositor through `ProcessParams::output_buffer` / AHB import instead of `buf_bytes.to_vec()` | ~33 MB host copy plus present blit on the visible path | PARTIAL — engine-side copy removed by default and output AHB binding hardened; compositor-level handoff and blit removal still TODO (P2h) |
| 2 | Extend stats gating from "engine A only" to a 2nd/4th-frame cadence | deferred GPU `_finish()` sync | TODO — 3A does not need fresh stats every frame |
| 3 | Bake unchanged `default_inputs` into the graph as ONNX/MNN initializers | the single upload per slot on first use | TODO — needs fused-Vulkan conversion validation; never make the warp grid/LUT constant (see the 2026-07-21 DCE regression) |
| 4 | Cache `get_output()` shape/type/channel derivation and `CString` names in `PreparedMeta` | per-frame metadata reconstruction | DONE — `docs/isp/20261126-output-meta-cache.md` |
| 5 | Release the buffer-pool guard before `runSession`; reacquire only for the output copy | lock contention between workers | TODO — helps concurrency, not single-frame latency |
| 6 | Resize/warm every session slot once at startup | first-frame stalls after a geometry change | TODO |
| 7 | Bind the camera buffer directly instead of `FrameStager`'s CPU copy | input staging | PARTIAL — `FrameStager` is retired; `anw/src/camera.rs` acquires the MediaNDK RAW16 AHB and `mnnengine.rs` binds it to the session input with targeted rebind. The reader requests `GPU_SAMPLED_IMAGE`, and the host `u16` bytes remain only as a fallback for rejected imports. Pre-bound camera targets and acquire/release fences are still TODO. See `docs/isp/20261127-camera-ahb-rebind-session-error.md`. |
| 8 | Lower preview resolution, fp16 storage, or a lighter profile (`MED`/`LITE`) | `runSession` itself | TODO — algorithmic, not plumbing |
| 9 | Raise the session pool above two slots | `acquire()` blocking when more than two frames are in flight | Deferred — one-frame-ahead prep is already covered; extra slots cost Vulkan memory and a first-frame resize (four slots at 5 Mpx previously got the process killed) |
| 10 | Copy the stats output into the next metadata input device-to-device | host round-trip | Rejected as stated — MNN tensor roles are fixed by the graph; output→host→input costs two copies plus a sync, and Vulkan `onCopyBuffer` still calls `_finish()` |
| 11 | Ping-pong the output AHB of frame N into the input of frame N+2 behind fences | both copies on GPU | Blocked — needs the P2b/P2h fence lifecycle; the acquire fd is not yet waited by the Vulkan path |
| 12 | Remove per-pixel CPU BGRA→RGBA presentation blit; present from `AhbView` mapping directly | present blit on visible path | TODO — `anw/src/presentation.rs:present()` still does a CPU scale/BGRA→RGBA copy |
| 13 | Replace CPU `AtomicBool` busy flag with real sync fd ordering (camera acquire → Vulkan wait; GPU completion → display release) | both copies on GPU | Blocked — needs P2b/P2h fence lifecycle; `cam-ipa::fence.rs` has `SyncFence`/`AhbFenceState` but the app slot uses CPU handoff only |

Landed in this window:

- **Per-slot last-value upload dedup** (`20dbcfe1`): unchanged scalars, arrays
  and raw bytes are not re-uploaded when enabled; pooled sessions stay
  independent and `resizeSession` clears the cache. Default off — see the
  blue-frame investigation linked below.
- **Per-slot host scratch pool** (`09c95a62`): `WarpGrid/grid` and the other
  fixed-shape coefficients are built in a recycled `Vec`, so steady-state
  frames allocate no host buffer for them.
- **Phase instrumentation** (`6dd6cf4e`, `fb8cd119`) and one-frame-ahead
  `prepare()` already hide upload work while the sensor fills the next buffer.

Analysis lives in `docs/isp/20261126-upload-dedup-critical-path.md`,
`docs/isp/20261126-output-meta-cache.md` and
`docs/isp/20261126-critical-path-instrumentation.md`. Validate every change with
the ignored `perf_critical_path` probe (`PERF_FRAMES=40`, `--features mnn`) and
compare the prefill, inference and output columns. Hermetic gate at this point:
fmt, canonical clippy, 854 passed / 2 ignored
`cam-isp --lib --features rectifier` tests, 892 passed / 2 ignored with real
MNN, `cargo check --features "rectifier mnn"`, and
`./build-apk.sh` (signed APK with the default-on AHB output path).

## Status (2026-07-21) — MNN Dead-Code Elimination Fixed

- **Root cause of impossibly-fast MNN inference identified and fixed.**
  MNN was DCE-ing the **entire 20-block HEAVY ISP pipeline** to identity
  (≈ 0.1 ms/frame, ≈ 7151 FPS) for two independent reasons:
  1. **`Proto::tensor_type()` (proto.rs) encoded `TypeProto` wrong.**
     It emitted `field 1 = value_type=1` (a varint) plus
     `field 2 = TensorTypeProto` (submessage). ONNX `TypeProto` is actually
     a `oneof value { Tensor tensor_type = 1; … }` — i.e., field 1 IS the
     `TensorTypeProto` submessage (length-delimited). The shape bytes were
     also wrongly wrapped in an extra `raw_bytes(1, ...)`, merging all
     `Dimension` submessages into one and collapsing e.g. `[1, 267]` to `[10]`.
     Fix: emit `raw_bytes(1, &tensor_type)` directly, with `tensor_shape` as
     the joined `Dimension` submessage bytes (no outer wrap).
  2. **`WarpGridBlock` grid + lens-shading LUT were ONNX initializers.**
     MNN saw constant grid/LUT data and folded the warp into identity. Both
     are now runtime `extra_inputs()` (graph input ports fed by
     `set_extra_inputs()` at frame time) — matching how CCM/tone/AWB already
     override initializers, and keeping data-dependent paths alive.
- **`synth_bayer` module added** — 5 synthetic Bayer pattern generators
  (constant, rainbow, maze, color-diffuse, stress) with high spatial
  frequency so MNN cannot mark part of the graph as constant.
- **cam-isp tests:** **732** lib tests pass with `--features rectifier`, 0 failures.
- **4K→4K MNN stress tests:**
  - HEAVY: **79.8 FPS** avg (2394 frames / 30 s, P99 129.1 ms).
  - UNIFIED (tiled 2×2): **141.2 FPS** avg (4236 frames / 30 s, P99 8.7 ms).
- **Profile defaults:** `HEAVY.use_saturation = false` (SaturationBlock
  has no MNN Extra runtime executor and raised `NOT_SUPPORT`).

## Status (2026-07-15)

- **cam-isp tests:** **813** lib tests pass with `--features mnn`, **0 failures, 0 warnings**
  (up from 741). Added 13 new colorspace conversion unit tests (HSV↔RGB roundtrip,
  LAB, interleaved buffer helpers).
- **P2 items completed:** VCM injection → GpuWarpParams; HSV↔RGB/LAB CPU math
  with ONNX YCbCr weight chain; gyro-aware HDR alignment (EisEngine fallback).
- **True zero-copy investigation (2026-07-15):** MNN exposes the external-memory
  sibling API `Tensor::setDevicePtr(ptr, MNN_MEMORY_AHARDWAREBUFFER=14)`. The
  **OpenCL** backend already imports an AHardwareBuffer (wraps the CMA/dma-buf fd
  from V4L2) as device memory, but the **Vulkan** backend does **not** consume
  `setDevicePtr`/external fd at all (only the primitive + `VK_EXT_external_memory_dma_buf`
  headers exist). Recorded as **P2b** below. Also fixed a stale `(noop)` comment in
  `hdr.rs` (`align_frames` is real block-matching, not a noop).
- **`mnn_run_true_zero_copy` hardening:** the C++ stub that ignored its input
  `buffer` (`(void)buffer;`) was rewritten to bind the caller's CMA mmap ptr as the
  MNN input/output tensor host via `Tensor::buffer().host` (zero-copy on the CPU
  path). Remaining gap (Vulkan host→device copy) tracked under P2b.
- **External-memory zero-copy surface (cam-isp): REMOVED 2026-11-15.** The FFI
  `mnn_run_external_zero_copy` (mnn_wrapper.cpp), the Rust extern +
  `MNN_MEMORY_AHARDWAREBUFFER` const (mnn_sys.rs), `MnnEngine::run_external_zero_copy`
  (mnnengine.rs) and `CameraIspService::process_raw_frame_external` (integration.rs)
  were removed because they could not work against the MNN build we ship, and had no
  callers outside that chain. `Tensor::setDevicePtr` only stores the raw handle
  (`mBuffer.device = (uint64_t)ptr; mBuffer.flags = memoryType;`), while the Vulkan
  backend unconditionally does `reinterpret_cast<VulkanBuffer*>(tensor->deviceId())`
  and dereferences it — so passing an fd/AHB pointer there is a type-confused
  dereference, not an import. Nothing in `source/backend/vulkan/` reads
  `buffer().flags`, and the shipped `libMNN_Vulkan.so` exports neither
  `VulkanBuffer::createExternal` nor any AHB import entry point. See P2b for what a
  working implementation actually requires.
- **HAL/ISP integration module** (`cam-isp/src/integration.rs`): `ZeroCopyBufferManager`
  (CMA/ION/memfd), `CameraIspService` (auto-builds the CPU pipeline), `AndroidHalIspBridge`,
  `V4l2IspBridge` (`process_frame` / `process_batch` + `BridgeStats`). 6 integration tests pass.
- **P0 hardening (done):**
  - `IspEngine::as_any` / `as_any_mut` are now **required** trait methods (removed the
    `unimplemented!()` default) — a missing downcast impl is a compile error, not a runtime panic.
  - `HdrWorker::align_frames()` replaced the identity TODO with real **EIS-style global-motion
    alignment** (block-matching translation estimation, 4×4 grid + median voting).
- **Pipeline:** 52 ISP blocks; GPU fused pipeline (~12 Vulkan dispatches, 4K→FHD ~57 FPS);
  `CpuEngine` (11-stage pure-Rust + SIMD); `deshake` (CPU `DeshakeEngine` + GPU `DeshakeGpuPipeline`);
  3A controllers (AWB/AE/AF/CCM/tone/scene) + `NeuralController`; ONNX/MNN same-process conversion.
- **README:** relicensed to **GPL-3.0-or-later**; added 52-block catalog, Deshake section, and
  HAL-integration section.

## Outstanding Work (Prioritized)

### P1 — Real HAL ↔ ISP Integration ✅ (wired with feature gates)

- Wire `AndroidHalIspBridge` into `cam-hal-android/src/adapter.rs` — Use
  `set_processor()` with a closure that delegates to
  `AndroidHalIspBridge::process_android_frame()`. A convenience method is not
  added to avoid a `cam-isp` dependency in `cam-hal-android`. The wiring
  happens at the `cam-binder` level where both deps are available. ✅
- Wire `V4l2IspBridge` into `cam-binder/src/v4l2_aidl_bridge.rs` — Added
  `isp_service: Mutex<Option<CameraIspService>>` field gated behind
  `#[cfg(feature = "mnn")]`. When `set_isp_service()` is called, the ISP
  pipeline replaces `bayer_to_rgb_quick()` fallback for Bayer→RGB. The mnn
  feature propagates automatically. ✅
- Exercise the true zero-copy path end-to-end (`process_raw_frame_zc` still
  copies today). — Pending: requires AHardwareBuffer at runtime.
- **Constraint resolved:** `cam-binder` now propagates `mnn` feature to
  `cam-isp`, so `integration.rs` module is accessible when built with
  `--features mnn`. Both `cam-hal-android` and `cam-binder` compile without
  NDK in Termux.

### P1b — Black-screen trap: known input means + final metadata (TODO, high priority)

The input channel means and the final AE/AWB/tone metadata are known every
frame, so a preview that fades to black is a detectable contradiction, not
something to notice by eye. This case should not happen.

- Add a verifier in the Burn pipeline after the stats parse: keep the last
  input raw statistics (mean/min/max above black level) and the output channel
  means, and log a loud ERROR with the full context (exposure gain, AE
  highlight ratio, luma mean, tone, CCM, Bayer gains, channel means) when the
  output collapses (all channel means under a floor) while the input still
  carries signal.
- Trap the AE signature as well: exposure gain pinned at its floor with
  `highlight_ratio` near 1.0 is the "chasing highlights into black" state -
  log it with the histogram and tone stats so the divergence is visible.
- Rate-limit to once per second and include the frame sequence, so a long
  black period is one line per second rather than spam.
- Analysis first: why does `highlight_ratio` rail when the raw is not
  clipped? Suspects are unclamped output values (the display tensor has
  negatives and values > 1) feeding the clip detector, and a units mismatch
  between the stats and the AE thresholds.
- Related robustness gap: a rejected engine build logs `FATAL [engine]
  engine.build failed: ...` and then the process dies with `FATAL [panic]
  JavaVM singleton uninitialized: UninitializedJavaVM` - the camera session
  teardown runs after the activity's JavaVM is gone. Report the error and
  recover (or exit cleanly) instead of panicking.

### P1a — Synthetic known-pattern end-to-end validation (color maze) (LANDED 2026-12-21, 2 display-path probes BLOCKED)

- **LANDED 2026-12-21** (`8708a877`, branch `agent-p1a`): `tests/test_color_maze.rs` (301 ln, hermetic CpuEngine): gray-neutrality on the stats path, tone monotonicity on a ramp, R↔B site ordering, plus generator tests; failures name the blamed stage. **DISCOVERED FINDING → ROOT-CAUSED + FIXED 2026-12-22** (`c7f898dd`): the CPU display path turned a CONSTANT gray field into a CFA-period checkerboard (max split 0.992 over rows 2..46) while the stats path stayed neutral. The probe localized it to the tone stage; root cause = `apply_unsharp_mask` convolving **in place** (each Laplacian tap read neighbours the same loop had already rewritten → oscillating feedback, clamped to 0/1). Fixed: the mask reads a source snapshot; regression test `unsharp_mask_keeps_a_constant_field_constant`; the gray display test is re-enabled (2 LSB, f32-boundary tolerance). The R/B heuristic stays `#[ignore]`d pending its redesign (post-fix means R=0.4702 vs B=0.4846).

### P1a-OLD — Synthetic known-pattern end-to-end validation (color maze) (original entry)

Testing-first item: feed a frame with *known* pixel values through the whole
pipeline and inspect the output, so a bad output can be blamed on the ISP graph
instead of the scene.

- Use the existing `cam-isp/src/synth_bayer.rs` generators (constant, rainbow,
  maze, color-diffuse, stress). The maze pattern is the useful one for
  demosaic/color work: every 2×2 Bayer quad has a known CFA value and the
  pattern is high-frequency, so interpolation errors show up as a visible
  color maze rather than a smooth image.
- Add an input-source switch (marker file / env, same style as the existing
  `softisp-*` switches) that replaces camera frames with a generated pattern,
  so the same binary can capture real frames or synth frames.
- Assert analytically: CFA plane → RGB channel ordering (no R↔B swap), AWB
  gains converge to the inverse of the synthetic channel means, tone response
  is monotonic and neutral gray stays neutral, and edge quads do not bleed.
- Run the same frame through Burn and MNN and diff the two outputs; a
  mismatch localizes the stage (the existing per-phase timings narrow it).
- Host-first: a `cam-burn` unit test on the FUSED chain with the CPU backend
  gives the fast loop; the on-device run validates the wgpu backend.
- **First host result (2026-12-14)**: `flat_input_gives_a_flat_output` on LITE
  and FUSED. LITE is exactly flat; FUSED is exactly flat in the interior but
  the outermost ring is unnormalized (corner 2x, edge 1.5x of the interior
  value) - an edge effect of the fused head's convolution, not a periodic
  artifact. The test excludes the ring; the border normalization is a
  separate fix.
- Cover uneven mapping resolutions too: when the frame and window aspects
  differ the presenter must pillarbox as well as letterbox (both are exercised
  by the surface self-check now). Consider an adaptive downscale block in the
  display path so the ISP emits the fitted size instead of the surface
  upscaling the tensor.

### P2 — Feature Completeness ✅ (Completed 2026-07-13)
- **Neural controller zoom output → IspParams → GpuWarpParams** — already wired
  via `GpuWarpParams::from_isp_params()` which reads `isp.zoom` and `isp.vcm_position`.
- **VCM position from AfEngine → IspParams.vcm_position** — `UnifiedPipeline` now
  has `set_vcm_position()` which injects AF engine VCM after neural controller
  inference, before warp param construction. ✅
- **`blocks/colorspace.rs` HSV→RGB/LAB** — Identity placeholders replaced with real
  Rust CPU math functions (`rgb_to_hsv_pixel`, `hsv_to_rgb_pixel`, `rgb_to_lab_pixel`,
  plane/interleaved helpers). ONNX YCbCr updated with proper Mul-by-weight chain.
  Full GPU ONNX conditional (Where/Floor) graph deferred to follow-up. ✅
- **`HdrWorker::align_frames()` gyro/EisEngine** — Added optional `EisEngine` to
  `HdrWorker`. `align_frames()` now tries gyro-based translation (via integrated
  angular velocity → focal-length pixel shift) before falling back to image-based
  block-matching. ✅

### P2b — True Zero-Copy via External Memory (not implemented in shipped MNN)

For large MIPI Bayer (e.g. 48 MP raw ≈ 100+ MB), binding a host pointer
(`Tensor::buffer().host = ptr`, as `mnn_run_true_zero_copy` now does) is correct on
the CPU path but on a **Vulkan** session still forces MNN to allocate a GPU buffer
and copy host→device — i.e. a heap staging copy we want to eliminate.

**Verified call-flow difference (OpenCL vs Vulkan) — 2026-07-15:**
Both backends override `Backend::onAcquire(tensor, storageType)` as the hook where the
tensor's storage buffer is created. After `setDevicePtr(dev, MNN_MEMORY_AHARDWAREBUFFER)`
writes `tensor->buffer().device = dev` + `flags`, the two backends diverge completely:

| Aspect | OpenCL | Vulkan |
|---|---|---|
| Import hook | `onAcquire` → `_allocHostBuffer` (`OpenCLBackend.cpp:747`) | `onAcquire` (`VulkanBackend.cpp:218`) |
| Import API | CL `CL_MEM_ANDROID_AHARDWAREBUFFER_HOST_PTR_QCOM` (Adreno) / `CL_IMPORT_TYPE_ANDROID_HARDWARE_BUFFER_ARM` (Mali) | `VkImportMemoryFdInfoKHR` (Linux dma-buf) / `VkImportAndroidHardwareBufferInfoANDROID` (Android AHB) |
| Platform | **Android AHardwareBuffer only** (`#ifdef __ANDROID__` + `isSupportAHD()`) | external-memory ext enabled per-platform |
| Memory slot | `TensorUtils::setSharedMem(tensor, …)` (per-tensor shared slot) | `tensor->buffer().device = (uint64_t)VulkanBuffer*` |
| Release | `CLSharedMemReleaseBuffer` — does **not** free the AHB (external owner keeps it) | `VulkanMemRelease` — frees through the pool (**wrong** for external) |

**Implication — mirroring OpenCL is NOT a copy-paste.** The Vulkan change must:
1. Branch in `VulkanBackend::onAcquire` on `tensor->buffer().flags == MNN_MEMORY_AHARDWAREBUFFER`.
2. Import the external handle into a `VulkanBuffer` (new import ctor in `VulkanBuffer` /
   `VulkanDevice::allocMemory` via `VkImportMemoryFdInfoKHR`).
3. Use a release path that does **not** free the imported `VkDeviceMemory` (the CMA/dma-buf
   owns it).
4. Cover **both** platforms: Linux V4L2 = dma-buf fd (`VK_KHR_external_memory_fd`);
   Android HAL3 = AHardwareBuffer (`VK_ANDROID_external_memory_android_hardware_buffer`).
   OpenCL gives **no** Linux dma-buf precedent — that path is net-new Vulkan code.

- **Correct architecture:** CMA buffer → `mmap` → fd passed to V4L2/MIPI (sensor
  DMA-writes in place) → import that fd into Vulkan as **external device memory**
  and wrap it as an MNN tensor via `Tensor::setDevicePtr(fd, MNN_MEMORY_AHARDWAREBUFFER)`.
  The GPU then reads the sensor's DMA pages directly: no CPU copy, no heap staging.
- **MNN capability today:** `setDevicePtr` + `MNN_MEMORY_AHARDWAREBUFFER (=14)` exist;
  the **OpenCL** backend already imports AHardwareBuffer, but the **Vulkan** backend
  does not consume it yet (no `VkImportMemoryFdInfoKHR` / AHardwareBuffer import in
  `source/backend/vulkan`). Headers (`VK_EXT_external_memory_dma_buf`, `vkGetMemoryFdKHR`)
  and the OpenCL reference impl are present.
- **cam-isp side — REMOVED (2026-11-15):** the FFI `mnn_run_external_zero_copy`,
  the Rust extern + `MNN_MEMORY_AHARDWAREBUFFER` const, `MnnEngine::run_external_zero_copy`
  and `CameraIspService::process_raw_frame_external` were deleted. They were inert at
  best and unsafe at worst (see the Status entry above); the surface should be rebuilt
  against the backend work below rather than kept as a stub.
- **MNN backend side — NOT PRESENT in the checked-out MNN tree (verified 2026-11-15):**
  `grep -rn 'createExternal' ~/MNN/source/backend/vulkan/` returns nothing, and nothing
  under `source/backend/vulkan/` reads `buffer().flags` or `MNN_MEMORY_AHARDWAREBUFFER`.
  The shipped `libMNN_Vulkan.so` correspondingly exports no such symbol. The plan below
  is therefore still a plan, not a revert-to-working:
  1. `VulkanInstance` enables `VK_KHR_external_memory_capabilities` (when available);
     `VulkanDevice` enables `VK_KHR_external_memory_fd` and `createBuffer` now takes a
     `pNext` (for `VkExternalMemoryBufferCreateInfo`).
  2. `VulkanMemory` gained an external wrapper ctor whose destructor does **not** free
     the imported `VkDeviceMemory`.
  3. `VulkanBuffer::createExternal()` creates the `VkBuffer` with
     `VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT` and imports the fd via
     `VkImportMemoryFdInfoKHR`, iterating memory types (preferring device-local) until
     `vkAllocateMemory`+`vkBindBufferMemory` succeed.
  4. `VulkanBackend::onAcquire` detects `mBuffer.flags == MNN_MEMORY_AHARDWAREBUFFER`,
     imports once per fd via `VulkanBuffer::createExternal`, caches the imported buffer
     in `TensorUtils::setSharedMem`, and re-imports when the fd changes between frames;
     `VulkanExternalMemRelease` keeps it alive without freeing the fd.
  Android AHB import is intentionally out of scope (MNN's Vulkan headers lack
  `VkImportAndroidHardwareBufferInfoANDROID`). The external path is gated by the
  `MNN_MEMORY_AHARDWAREBUFFER` flag and never fires in default MNN usage.
- **Verification status:** nothing on the cam-isp side remains to verify — that surface
  was removed (2026-11-15). The MNN backend work **cannot be built or runtime-tested in
  Termux** (no `cmake`/`ninja`/`vulkan` in PATH; no GPU/V4L2 device); it must be built
  on the MNN NDK machine and validated on-device (V4L2 dma-buf → Vulkan import →
  inference).
- **Enhancement surface:** `cam-isp/mnn_sys/mnn_vulkan_stubs.cpp` holds weak no-op
  Vulkan extension stubs (e.g. `MNNVulkanHotSwapConstBuffer`) that our custom MNN
  build overrides — the natural place to add the import entry point.
- **Status:** not implemented end-to-end. The cam-isp Rust surface was removed rather
  than kept as a stub that cannot work; the MNN Vulkan backend import has to be written
  (item 1–4 above), the custom `.so` built and copied into `cam-rust/lib/aarch64-v8a/`,
  and the Rust surface reintroduced only once the backend honours the flag.
- **Correction (2026-11-25):** `ProcessParams::{input_ahb,output_ahb}` and
  `mnn_import_ahb_as_device_memory()` are still present in the tree (the 2026-11-15
  removal above applied to a different FFI surface, `mnn_run_external_zero_copy`).
  They are inert for the APK — no caller sets the fields, `zero_copy` is gated on
  `output_buffer`, the two imports both bind `output_name` (the input should use
  `self.frame_input_name`), and the FFI return codes are discarded. The
  Vulkan `onAcquire` limitation is unchanged. In-repo correctness bugs were fixed;
  the APK is deliberately left on the working copy-in/copy-out path.

### P2c — Staged prep / infer / post frame phases ✅ (implemented 2026-11-25)

- **User idea recorded 2026-11-25.** Present the output frame as soon as
  inference finishes, then perform 3A stats readback on the worker; also do the
  next frame's controller/metadata tensor preparation while the camera is
  still filling its buffer. The previous controller values are already the ones
  the arriving frame consumes, so this is semantically the same input as today.
- **Plan:** add opt-in staged APIs on `MnnEngine` (`prepare`, `run_prepared`,
  `finish`) with opaque session tokens, keep the camera mutex limited to
  `next_frame()`, and fall back to today's inline `process()` on first frame or
  geometry change. Existing `IspAuxOutput::calibration_stats` callers must keep
  the current behaviour by default.
- **Buffer ownership refinement (implementation stage):** allocate and bind the
  inference input buffer/AHB before capture and hand the same pointer to camera2
  as the capture target. Camera fill then overlaps prep and the previous frame;
  "buffer ready → `runSession`" is the critical path, with no input copy. Exact
  AHB/ImageReader ownership, usage bits, fences, and lifetime are to be decided
  at implementation time and depend on P2b. Never reuse a buffer the GPU still
  reads.
- **Estimate:** can hide roughly 58 ms of pre-inference tensor work and 79 ms
  of GPU→CPU stats readback from the visible frame path; camera2 filling a
  pre-bound buffer also removes the input wait/copy from the inference path.
  `runSession` (~112 ms) remains the floor. It is a latency win, not an
  inference-speed change.
- **Status:** implemented for the engine API and camera workers. Default
  `process()` remains unchanged; the real-MNN staged streaming test passes.
  Production preview latency has not yet been re-measured with a fresh APK, and
  the pre-bound camera input-buffer refinement remains dependent on P2b. See
  `docs/isp/20261125-staged-frame-phases.md`.

### P2d — External pipeline cancellation and clean shutdown ✅

- **User request recorded 2026-11-25.** Add a mechanism that lets code outside
  the camera/ISP workers issue a stop request to the running pipeline and have
  every worker wind down deterministically, releasing camera, MNN session,
  buffer-pool and staged-frame resources cleanly.
- **Implemented 2026-11-26.** `PipelineHandle` is a cloneable `Arc<AtomicBool>`
  signal with idempotent `cancel()` and `is_cancelled()`. `PipelineRunner`
  exposes `handle()` and `cancel()`; cancellation sets the flag, joins both
  workers exactly once, drains the reorder queue, and clears the camera session.
  `Drop` routes through the same path.
- **Surface:** registered in an `anw` crate-level handle registry with C ABI
  `softisp_anw_cancel_pipeline()` and `softisp_anw_pipeline_cancelled()`. The
  `android_main` loop polls this registry (10 ms timeout), so cancellation is
  handled on the activity thread and never touches `ANativeWindow` from a worker.
- **Worker contract:** safe points now sit after prepare, immediately after
  capture (before staging/ISP), after handing a finished frame to the presenter
  and `finish()` consumes `PendingStats`, and before idle sleeps. A frame
  already in flight finishes its stats readback; no new work starts.
- **Staged-path constraint:** a cancel request never drops a live
  `PreparedFrame` or `PendingStats` guard. The worker owns both guards, calls
  `finish()` before checking the stop flag, and its engine drops only after the
  join. See `docs/isp/20261126-p2d-cancellation.md`.
- **Verification:** hermetic tests cover idempotent cancel, worker exit, engine
  `Drop` after join, camera/reorder cleanup, and the C ABI registry state. The
  on-device cancel/restart check remains a user-side APK check; the assistant
  only reads logs.

### P2e — APK step 3 shipped the previous app library (resolved by P2g)

- **Status:** reproduced on the 2026-11-25 build. `build-apk.sh` patched and
  copied `libcam_camera_app.so` into `cam-rust/lib` before `cargo apk2 build`,
  and cargo-apk2 packaged that stale copy. Details and hashes:
  `docs/build/20261125-apk-step3-stale-lib-audit.md`.
- **Resolution:** P2g removes the copy/patch-to-`cam-rust/lib` path entirely.
  cargo-apk2 builds `softisp-anw` and packages the cdylib it finds in `target/`;
  a `RUSTC_WRAPPER` applies the libc++ `patchelf` rewrite before packaging. The
  APK entry hash is verified against the target cdylib, and
  `libcam_camera_app.so` is rejected explicitly.
- **Scope:** this was an interim diagnosis. The shipped application now loads
  `libsoftisp.so` from `anw/`.

### P2f — Recent local branch patches without upstream equivalents ✅

- **Status:** all five commits on `local-fixes` dated 2026-11-23/24 were
  compatibility-reviewed against the current `anw/` workspace on 2026-11-26.
  No blind cherry-pick was performed; every other branch with commits in the
  strict three-day window is patch-equivalent upstream or is the current
  `master`. Details: `docs/overview/20261125-local-branch-audit.md` and
  `docs/overview/20261126-p2f-patch-review.md`.
- **Patches:** `04e87a9e` (MNNConvert CLI build) skipped — runtime conversion
  uses the in-process `libMNNConvertDeps.so` API and the added CLI path is not
  in the fallback search list. `ea139531` (mnn-gated cleanups) superseded by
  `SessionPool` and explicit zero-copy metadata. `a796111e` (runtime_libs path)
  already applied in `anw/Cargo.toml`. `72ad0292` (cam-app → cam-disp /
  android-app docs) applied where still stale in `cam-rust/README.md` and
  `docs/isp/PROFILE_BLOCK_COMPARISON.md`. `2b796345` (AppCompat theme /
  adaptive icons) skipped — the current platform theme and working icon set
  are already part of the verified APK.
- **Action:** closed; older-than-three-day changesets and all agent worktrees
  were explicitly excluded from triage.

### P2g — Move all app code into `anw/`; make `android-app/` resource-only ✅

- **User direction recorded 2026-11-25.** `android-app/` now holds non-code APK
  resources only. All Rust/native application code lives in `anw/`, whose
  `softisp` cdylib (`libsoftisp.so`) is loaded by NativeActivity.
- **Library name:** `libsoftisp.so`; the existing `softisp_anw_*` C ABI symbols
  remain unchanged for compatibility.
- **Target split:**
  - `android-app/`: `AndroidManifest.xml`, `Sources/res/**`; no `Cargo.toml`,
    `src/**`, or camera/ISP/pipeline/storage/crash-log code.
  - `anw/`: `android_main` in `app.rs`, `camera.rs`, `crashlog.rs`, `pipeline.rs`,
    `pipeline_runner.rs`, `storage.rs`, `presentation.rs`, the raw-frame C ABI,
    and the Android linker build script.
- **Packaging:** `anw/Cargo.toml` uses package `com.softisp.camera`, APK name
  `softisp-camera`, `manifest_override = "../android-app/AndroidManifest.xml"`,
  `resources = "../android-app/Sources/res"`, and
  `runtime_libs = "../cam-rust/lib"`. `android.app.lib_name` is `softisp`.
- **Build:** `build-apk.sh` runs `scripts/build_mnn_libs.sh arm64-v8a`, then
  `cargo apk2 build -p softisp-anw`. A `RUSTC_WRAPPER` applies the libc++
  `patchelf` rewrite to the freshly linked cdylib in `target/` before
  cargo-apk2 copies it into the APK; no app library is copied into
  `cam-rust/lib`.
- **Behaviour constraints preserved:** `OutputFormat::PackedRgb`, final
  `isp.display_uint32_bgra`, dual-engine execution, staged frame phases, no
  float fallback, AHB only for large tensors, and the existing crash-log path.
- **Verification:** workspace format/check/clippy/tests for `anw`; successful
  `./build-apk.sh`; APK contains `lib/arm64-v8a/libsoftisp.so` and no
  `libcam_camera_app.so`; target and APK entry hashes match. Device logs remain
  a user-side check (the assistant does not install or share the APK). Full
  plan: `docs/ipa/ANW_SPLIT_PLAN.md`.

### P2h — Common engine logic crate (phase 1 done; step 5 landed)

- **User direction 2026-12-17:** analyse all cam engines and create a new
  workspace crate for common logic to enable reuse. §4 bans new crates
  without discussion — this entry is that discussion.
- **Phase 1 (done):** read-only engine inventory + reuse matrix + crate
  proposal recorded in
  [`docs/architecture/ENGINE_COMMON_ANALYSIS.md`](../architecture/ENGINE_COMMON_ANALYSIS.md).
  Headline: five engine crates (three real engine homes), six components
  with ≥2 real copies; the strongest case is param folding (MNN/Burn
  ~200-line mirrors + tract's drifted copy); an honest alternative (same
  fixes as cam-isp modules, no workspace change) is documented there.
- **Live drift found by the analysis:** MNN `finish()` still feeds raw
  histogram COUNTS to `update_histogram` (masked today by the
  `hist_constrained_gain` re-anchor) — Burn normalizes since `5a64a552`;
  MNN split modes and tract ignore `input_row_stride`/`input_buffer`;
  tract writes BLC raw (no `/sensor_max`) and ignores `isp_params`.
- **Phase 2 (in flight):** migration steps 0–6 in the analysis doc; each
  step is fmt + scoped clean-first verification + scoped tests, parity
  gates: cam-burn LITE/MED runtime-graph parity (1e-3), MNN black-frame
  tests, tract LITE plan (+ the fixed-input checksum golden BEFORE the
  folding step), the §3 CI loop. Do-not-touch list: AHB/GPU contracts,
  ExternalBuffer, session pools, `onnx_compat`, upload-cache policy,
  resolution-locked compose path.
  - Step 0+1 (crate skeleton + bayer move + shared `engine_box`): branch
    `agent-engine-common` (`5f473884`+`89b02bcf`+polish `de8bbd50`),
    independent review verdict LAND (unsafe fat-pointer helper audited,
    turbofish discipline verified at all 8 call sites, ABI bit-identical);
    landed (`2b2c2b67`).
  - Step 2 (display core): stacked branch `agent-engine-display`
    (rebased onto master; verification + landing queued) — OutputFormat
    stays in cam-isp; the crate moves only tensor-free rotate/narrow
    helpers.
  - Step 5 prerequisite (tract checksum golden): landed — `GOLDEN_CHECKSUM`
    is pinned in the `cam-tract` engine tests (LITE fixed-input run,
    CPU-forced); it now guards the step-5 fold opt-in.
  - Step 3's MNN histogram normalization landed independently first
    (`3a0f1fe4`) — the live drift fix.
  - Step 6 (zone honest decode) prerequisite landed: Burn honest decode +
    feed re-addition (`e8186454`), review LAND.
  - Step 5 (param folding): (a) shared `cam_engine_common::folding` (MNN
    `tensors/*` expressions moved verbatim; Burn semantics pinned for
    BLC/clip/exposure, MNN's raw BLC / `input_scale` clip / 1.0-canonical
    exposure kept at their call sites), (b) MNN `tensors/*` delegation,
    (c) Burn `apply_runtime_inputs` delegation — **landed** (gates were:
    Burn LITE/MED 1e-3 parity + `channel_order_survives_the_fused_chain` +
    normalized-BLC; cam-isp rectifier; the MNN fused-CCM probe depends on
    the verbatim move). Design:
    `docs/isp/20261217-param-folding-migration-design.md` (graduated from
    `.agent/briefs/folding-migration-design.md`).
  - Step 5 (d) tract opt-in: **landed** (`af77643d`). `cam-tract`'s
    `overrides()` consumes the
    shared folding fns; sink detection threads the plan's declared input
    names in from the runtime, so `wb_folded`/`fused_ccm`/
    `primitive_demosaic`/`tone_stage` resolve per plan exactly as MNN/Burn
    do. Behavior changes (the drift fixes): BLC normalized by the white
    level (raw counts used to black out a [0,1] frame); the WB fold reaches
    `DemosaicBlock/w` on primitive chains (3A WB never reached the picture
    when the gains input was folded away); the fused `DEMOSAICCCMBLOCK/W`
    sink gets the fused 3×4 weights + bias; `ccm_wb_fold` is last-resort
    only; tone via `tone_scalar_set` (NEW exposure alias from the
    controller's effective AE gain floored at 0.05, NEW clip pair
    (0.0, 1.0) — Burn semantics, tract normalizes at the head); white
    level floored at 1.0; saturation via `saturation_scale`. Engine-side
    kept: the `normalizes_at_input` gate, `put`/`f32s`, the i32
    bayer_pattern bytes, the LSC gain-map binding, the `pin_inputs`
    fallback, `build()` spec/default plumbing; `isp_params` tone sourcing
    stays an explicit follow-up. Gates: cam-tract fmt/clippy/tests + five
    new hermetic `overrides()` unit tests (BLC-normalized bytes,
    `DemosaicBlock/w` fold ± WB-gains input, fused weights ± tone stage,
    last-resort CCM fold, tone scalars + 0.05 exposure floor). **Golden
    confirmed UNCHANGED:** central verification ran the LITE golden and the
    checksum did not move (BLC zeros identical, WB identity no-op, CCM
    last-resort skipped, tone folded away on the pin chain — the new exposure
    alias lands on a tensor the chain folds away), so no re-fill was needed.
- Fixed per-engine today (motivation recap): stats-tap metadata lies
  (`00e3a641`/`a38540b7`), zone AWB guard (`93a53ebe`), histogram
  normalization (`5a64a552`), neural tone parametric guard (`5df53ff8`),
  rolling-stats slot fill (`552111ec`). A shared layer fixes them once.

### P2g.1 — APK launcher shim experiment (device check pending)

- **User direction recorded 2026-11-26.** Test whether ISP/MNN edits can skip
  APK repacking by adding a separate tiny `NativeActivity` launcher crate in
  `android-shim-app/`; `android-app/` and `build-apk.sh` stay untouched.
- **Change:** new `softisp-shim` crate builds `libsoftisp_shim.so`;
  `android.app.lib_name` now selects it. It opens the real `libsoftisp.so` and
  its MNN dependencies directly by FD from `/sdcard/download` with
  `android_dlopen_ext`, then forwards `android_main`. No library is copied into
  app-private storage; legacy staged `.so` files are cleaned on launch and by
  the `clean`/`stop` control intents. All searched roots are logged, with a
  `FATAL [shim]` line on failure.
- **Build:** `./build-apk.sh` stays the production APK path.
  `./build-test-libs.sh` builds the shim runtime libraries only (MNN + core,
  strip/patchelf; `--core-only` skips MNN), and `./build-test-apk.sh` packages a
  shim-only APK (`softisp-test.apk`); no MNN or `libsoftisp.so` is bundled.
  `./shim-debug.sh deploy` builds/pushes the core and signals the app to reload.
- **Verification:** format/clippy/7 shim unit tests (including MD5 vectors and
  dependency-order coverage) and successful `./build-test-libs.sh` and
  `./build-test-apk.sh` passes locally. On-device startup is a user-side check.
  Details: `docs/build/20261126-apk-shim-hotload-experiment.md`.
- **MD5 assurance + intent control (2026-11-26):** every uploaded `.so` in the
  runtime directory is MD5-fingerprinted into the log, and `./shim-debug.sh
  verify` / `./auto-debug.sh` compare the latest launch segment with local
  `md5sum`. The rare action `com.softisp.camera.action.CONTROL` with extra
  `softisp_cmd` accepts `ping`, `cancel` (calls the core's
  `softisp_anw_cancel_pipeline`), `clean` (removes legacy app-private `.so`
  files), and `stop` (cleans, then self-terminates the activity).
- **Intent delivery fix:** stock `NativeActivity` never calls `setIntent()` on
  `onNewIntent()`, so the native watcher could not see control intents. The test
  APK now compiles `com.softisp.camera.ShimActivity extends NativeActivity` via
  `java_sources = "java"` and calls `setIntent()`; the activity class in the
  manifest and in all launch commands changed accordingly. Window flags for
  locked-screen wake are set, but their reliability is still under study.
- **User-owned install:** the assistant must never run `install-apk.sh` or any
  `pm`/`am` package/process lifecycle command (see `AGENTS.md` §1.7); the user
  installs each rebuilt APK. A stale process predating the Java subclass needs
  one user-side force-stop.

### P2h — Overlap AHB framing with metadata prefill/readback (TODO)

- **User concern recorded 2026-11-26.** Reduce the visible per-frame critical
  path to inference itself: while the sensor fills an input AHB, upload the
  metadata tensors that frame will consume; once the buffer is ready, run only
  inference. On the output side, give the finished output AHB to Android for
  display and read back the metadata tensors for the next neural/ISP controller
  at the same time. Skip unnecessary zeroing/memset during AHB allocation to
  shorten warm-up.
- **Current state:** P2c already splits `MnnEngine` into `prepare()` /
  `run_prepared()` / `finish()`, and the workers prep before capture and call
  `finish()` after presentation. Capture still goes through
  `AImageReader_acquireLatestImage` and keeps host bytes as a fallback, but the
  RAW16 AHB is now acquired with `AHardwareBuffer_acquire()` and bound directly
  to the session input when the reader grants `GPU_SAMPLED_IMAGE`; `FrameStager`
  is gone. Presentation still uses `ANativeWindow_lock` and a CPU blit. The
  output AHB field is live by default (the fork imports it in `onAcquire`).
  Full overlap is not live because the camera target is still reader-owned and
  the acquire/release fences are not consumed by Vulkan.
- **Proposed input path:** allocate/bind the input AHB before capture and hand
  it to camera2 as the capture target. While the sensor writes that buffer,
  `prepare()` snapshots the already-current controller state and uploads the
  metadata tensors for the arriving frame. A buffer-ready fence/generation
  token releases `run_prepared()`; the visible path then contains only
  `runSession` plus any unavoidable output handoff. Never read the AHB before
  the capture fence and never reuse a slot the GPU still reads.
- **Proposed output path:** import/queue the output AHB to the Android
  compositor immediately after inference; in parallel call `finish()` on the
  worker to read 3A/histogram/zone tensors into the next controller state.
  The output AHB may not be recycled until both the display release fence and
  `finish()` have completed; track this with the existing staged token plus an
  explicit display-release token.
- **AHB fence plumbing (foundation landed, full handoff TODO):** Android
  `AHardwareBuffer` has no fence field of its own; the sync fd travels with the
  BufferQueue/capture slot. `cam_types::{SyncFenceToken, AhbFenceTokens,
  AhbBinding}` now carry non-owning fd/generation tokens, `cam_ipa::AhbFenceState`
  owns the fds, and `ProcessParams::{input_ahb, output_ahb}` carry them instead
  of bare tuples. The Android HAL `AHardwareBuffer_lock`/`unlock` wrappers pass
  the acquire fd and return the release fd. `MnnEngine::run_prepared()` rejects
  a binding from the wrong generation. Still TODO: camera acquire fd → Vulkan
  wait semaphore before `run_prepared()`, GPU completion → display release fd
  after inference, and wait for both display release and `finish()` before
  recycling. Never assume implicit driver ordering.
- **Non-Android dmabuf/sync_fd TODO:** AHB is Android-specific. V4L2/dmabuf
  platforms need the same generation-tagged contract using `dma-buf` fds and
  `sync_file`/fence fds, with Vulkan external-fence import and
  `BufferManager::allocate_dmabuf()` slots. Do not let the Android AHB wrappers
  become a proxy for host dmabuf ordering; add the Linux path separately with
  hermetic fd-ownership tests and an ignored device test.
- **Zeroing audit:** measure before changing. `MemBuffer::new()` zeroes with
  `vec![0u8; size]`, scratch vectors use `resize(..., 0)`, and
  `AHardwareBuffer_allocate` zeroing is allocator/driver-dependent. Skip the
  clear only for buffers the camera or GPU fully overwrites before any read;
  keep zeroing for partial stats/readback buffers and for any buffer that can
  be observed before the producer write completes. An explicit `ZeroPolicy`
  flag is now available; the host `MemBuffer` still zeroes both policies because
  skipping safely needs a producer callback that initialises every byte. TODO:
  wire the policy into an allocating producer path, report warm-up time with and
  without the clear, and confirm `AHardwareBuffer_allocate` assumptions on-device.
- **Constraints:** `OutputFormat::PackedRgb` and `isp.display_uint32_bgra`
  stay unchanged; no float fallback; AHB only for large tensors, small tensors
  stay non-AHB; dual-engine ordering and P2d cancellation must drain both the
  AHB slots and `PreparedFrame`/`PendingStats` guards. No APK install or launch
  by the assistant — device checks are user-side log evidence.
- **Dependencies:** P2b for input AHB ownership and camera-buffer handoff; P2c
  for the staged API; on-device fence/coherency validation for the default-on
  output surface. Do not bypass P2b with a host-pointer bind the Vulkan backend
  ignores.
- **Verification:** hermetic tests now cover metadata/frame generation matching
  in `PrepareParams`, fence ownership/close-on-consumer, no reuse before the
  release fence is taken, the zeroing policy and full-overwrite host allocation.
  Idempotent cancel/drain with both token shapes is now covered by hermetic
  `cam-types` and `cam-ipa` tests. The engine-side probe split is done
  (`FramePhaseTimings`, `StagedFinish::readback_ns`, `perf_critical_path`; see
  `docs/isp/20261126-critical-path-instrumentation.md`): prefill, inference,
  output and deferred readback are reported separately. An ignored on-device
  test now reports warm-up allocation time and checks that the first frame after
  cancel + restart is non-blank with sequence 0 (`softisp-anw`, `--ignored`);
  user-side log confirmation is still required. Still TODO: app-level
  timestamps for capture-fill and display handoff.

### P2i — Burn neural ISP engine crate ✅ (implemented 2026-11-29, extended 2026-11-30)

- **User request**: add a separate Burn-based inference engine crate analogous
  to MNN, then extend it from controller-only prediction into a real pixel
  pipeline backend that accepts the same `IspBlock` chain.
- **New crate**: `cam-rust/cam-burn` owns the generated models, feature builder,
  inference wrapper, engine implementation, `BurnPipeline`, and hermetic tests.
  It is a separate workspace crate, not a module inside `cam-isp`.
- **Import isolation**: `burn-onnx` is an optional build dependency behind the
  `onnx-import` feature. Generated source and weights for the rectifier model
  and all four composed profile graphs are committed under
  `cam-rust/cam-burn/src/generated`; normal builds use only `burn/ndarray`.
  Regeneration requires `RUSTFLAGS="-C target-feature=+fullfp16"` on hosts whose
  default AArch64 features omit `fullfp16`.
- **Runtime scope**: the rectifier model predicts 20 parameters (3 WB, 9 CCM,
  7 tone, 1 zoom). `BurnEngine` folds them into `ProcessParams`/`IspParams`, then
  `BurnPipeline` executes the composed primitive ISP graph with Burn and decodes
  all `OutputFormat`s plus calibration, channel-means, zone/tone/histogram
  statistics. Burn Vulkan remains an optional backend and is not enabled by the
  APK.
- **Graph intersection**: ONNX protobuf is the interchange format with MNN.
  `onnx_compat.rs` patches primitive-mode graphs for `burn-onnx`; custom/direct
  ISP opset emission is TODO and unsupported chains fail explicitly.
- **Engine selection**: `register_factories()` exposes `burn_cpu` (and
  `burn_vulkan` with the crate's `vulkan` feature) at priority zero. `softisp-anw`
  registers it only with its opt-in `burn` feature, which also selects
  `burn_cpu`; default `mnn`/`direct_vulkan`/`cpu` behaviour is unchanged.
- **Findings**: `docs/isp/20261128-burn-onnx-engine.md`,
  `docs/isp/20261129-burn-full-pipeline-engine.md`, and
  `docs/isp/20261130-cam-burn-master-verification.md`.
- **Verification**: `cargo fmt --all -- --check`;
  `cargo test -p cam-burn --lib --no-fail-fast` (17 passed);
  `cargo clippy -p cam-burn --lib -- -D warnings`;
  `cargo clippy -p softisp-anw --all-features --no-deps -- -D warnings`;
  workspace doc tests pass with default features. Full workspace doc tests with
  `--all-features` are blocked locally because
  `ort-sys` cannot find a prebuilt ONNX Runtime cache directory on Termux; the
  importer regeneration command was exercised before generated sources were
  committed.

### P2j — Surface presentation fast path (TODO, perf)

- **Decision (2026-12-14)**: the AHB output path is accepted for both engines -
  it renders correctly on the device. The wgpu-surface presenter is an
  optimization candidate, not a default.
- **What exists**: `anw/src/wgpu_present.rs` renders the display tensor straight
  into an `ANativeWindow` swapchain image (no AHB import needed), with
  letterbox/pillarbox layout, bilinear sampling, a proof pattern, and an
  intent-armed capture that dumps the tensor and reads the presented pixels
  back from the same frame (`anw/src/debug_capture.rs`).
- **Verified**: window mapping self-check PASS; paired capture tensor vs
  presented surface within 8-bit quantization (median 0.2/255) with RGB order
  confirmed; the screen freezes on exactly the captured frame.
- **Resolved (2026-12-15)**: the on-screen periodicity was the display tensor's
  physical layout. Cubecl convolutions produce channels-last storage while the
  logical shape stays NCHW, and the shaders index packed NCHW rows. Fix:
  `stage_gpu_display` reshapes `[1,3,H,W] -> [3H,W] -> [1,3,H,W]`, which is a
  view in the canonical layout and a strided copy otherwise. Verified on
  device: the mod-3 interleave in the flat stream is gone and horizontal vs
  vertical neighbour statistics are symmetric. The host flat-input test shows
  the FUSED interior is exactly flat, so the ISP was never the source.
- **Remaining**: the surface path is still not the default; the AHB output
  path is. Only switch if the surface path is wanted for performance.

### P2k — tract engine (`cam-tract`) + wgpu backend (TODO)

- **User request**: keep tract and grow it into a first-class engine like Burn,
  standalone via the same ABI, and make every engine available for runtime
  selection.
- **Landed**: `cam-rust/cam-tract` and `cam-rust/cam-mnn` build `rlib` +
  `cdylib` (`libcam_tract.so`, `libcam_mnn.so`) and export
  `softisp_tract_register` / `softisp_mnn_register` through
  `cam-types::dynamic`; `cam-burn` already exported
  `softisp_burn_register`. `TractEngine` composes the primitive ONNX graph,
  loads it as an optimized tract plan, feeds the frame and the chain's
  parameter tensors, and decodes the display output. `anw/src/engine_loader.rs`
  loads all three libraries; the shim stages and preloads them (missing ones
  are a warning, not a startup failure).
- **Runtime selection**: `SOFTISP_ENGINE` (env) or
  `setprop debug.softisp.engine <name>` picks `burn`, `tract`, `mnn`, `cpu`
  or `auto` (highest priority, the default). If the preferred engine cannot
  build the pipeline, the next engine by priority is tried.
- **Landed - tract on the GPU (Vulkan via wgpu)**: `cam-tract` is on tract
  0.23.11 with `tract-wgpu` behind the default `wgpu` feature. `build()`
  applies `WgpuTransform` when `try_wgpu_context()` succeeds (uncovered ops
  stay on the CPU in the same plan) and keeps the pure-CPU plan when there is
  no adapter or the transform fails. `SOFTISP_TRACT_CPU=1` forces CPU for
  A/B runs.
- **Verification**: unit tests, `-D warnings` clippy, a full aarch64 build;
  on device `shim-debug.sh reload` and a first frame per selected engine.
- **Core audit (2026-12-17)**: `libsoftisp.so` still `DT_NEEDED`s `libMNN.so`,
  `libMNN_Vulkan.so`, `libMNNConvertDeps.so` and `libc++_shared.so`. Cause:
  `cam-ipa` enables `cam-isp/mnn`, and `anw` uses
  `cam_isp::mnnengine::{MnnEngine, PreparedFrame}` in its prepare path plus the
  legacy `softisp_anw_*` IPA API. Moving MNN fully into `libcam_mnn.so` needs
  anw's MNN prepare path gated behind an anw `mnn` feature and the legacy IPA
  API made optional - a follow-up, not a feature flip.

### P2l — Rectifier as a runtime plugin ✅ (implemented 2026-12-18, verification pending)

- **User request**: move the rectifier / neural ISP controller out of the
  engine crates into a standalone shared library so it can be rebuilt or
  replaced independently, like the engine cdylibs.
- **Landed on `agent-rectifier-plugin`**: `cam-rectifier` builds `rlib` +
  `cdylib` (`libcam_rectifier.so`) and exports `softisp_rectifier_register`
  through `cam-types::rectifier`; `anw/src/engine_loader.rs` loads it beside
  the engines; `cam-isp` drops its `isp-rectifier` dependency and drives the
  controller through the plugin ABI with a rule-based fallback.
- **Design / verification**: `docs/architecture/RECTIFIER_PLUGIN_DESIGN.md`.
- **Unification into the engine plugin API (design, 2026-12-18)**: the
  rectifier becomes one more `IspEngine` plugin - one ABI, one registry, one
  loader - so `ControllerApi` picks it with
  `select_engine_by_name("rectifier")` like any burn/tract engine. Phase 0
  (design) is done; phase 1 (stats feedback via `IspFrame::aux`, the shared
  `FrameMetadata` format, `UnifiedPipeline::last_aux`) is implemented on
  `agent-rectifier-unify` (landing pending); phases 2 and 3 (engine
  registration, controller adapter) are landed; phase 4 (rectifier-ABI
  removal) is implemented on `agent-rectifier-phase4-impl`; phase 5
  (frame-capable input) is pending. Design: [`docs/architecture/RECTIFIER_ENGINE_UNIFICATION.md`](../architecture/RECTIFIER_ENGINE_UNIFICATION.md),
  phase-1 record: [`docs/architecture/FRAME_METADATA_UNIFICATION.md`](../architecture/FRAME_METADATA_UNIFICATION.md).

### P2m — Runtime capability configurator with auto-probe ladder (PENDING)

- **User request (2026-12-21):** "try to workaround it by dlsym or any kind, then todo: make a ladder like switcher to test which option is avail for a given os system, so enable those optimization path if supported, if not, make the fallback active and thus make it max compatibility with best perf can be obtained." Follow-up direction (same session): env options are the key item to move into a configurator mechanism with auto-probe (not ad-hoc scattered env flags).
- **Concrete trigger (fixed in this task, branch `agent-anw-dlsym-ladder`, not landed):** `anw/src/camera/mod.rs` took a link-time dependency on `AImageReader_acquireLatestImageAsync` (API 33) and `AImage_getHardwareBuffer` (API 26). Linking `softisp-anw` (lib test) on the Termux/NDK API24 link target failed with `undefined symbol: AImageReader_acquireLatestImageAsync` and `undefined symbol: AImage_getHardwareBuffer` (refs at the acquire + AHB query sites).
- **Workaround shape (small, landed in-branch):** a runtime-resolved `MediaNdkCaps` probe table (`dlopen("libmediandk.so")` + `dlsym`, cached in `OnceLock`) — no link-time reference to those two symbols. Ladder (auto-probed, best -> fallback): acquire prefers async `AImageReader_acquireLatestImageAsync` when the symbol resolves; else falls back to the stable sync `AImageReader_acquireLatestImage` (kept as a direct link-time baseline). AHB query prefers `AImage_getHardwareBuffer` when resolved; else falls back to the existing CPU plane-copy / no-AHB path (no handle fabricated). Behavior on devices where symbols exist is unchanged (same best rung is selected by probe).
- **Follow-up / generalization (PENDING, do next):** evolve env/debug options into a configurator mechanism with auto-probe. Ladder model: `explicit override/config > auto-probed best > safe fallback`. The configurator probes capability availability, records the selected rung + source, and picks the best supported path by default; env/config acts only as a debug/force override. Generalize the same pattern across media NDK / AHardwareBuffer / Vulkan loader / GPU feature paths etc. with a small capability matrix (probe, selected rung, override source) instead of scattered env flags and ad-hoc dlsym calls; keep probes cached and logged once. Keep the `MediaNdkCaps` table as the seed (extend with new rungs, don't scatter).
- **Deps:** none (independent). Unblocks reliable cross-API-level Android builds; prerequisite shape for later device-specific opt-ins.

### P4 — Multi-Frontend IPA Plugin Architecture ✅ (implemented 2026-11-25)



New crates added to the workspace:

| Crate | Type | Path | Purpose |
|-------|------|------|---------|
| `cam-ipa` | rlib | `cam-rust/cam-ipa/` | Stable Rust IPA API — `IpaContext`, `EngineManager`, `IpaController`, `IpaPipeline`, `BufferManager`, `EventEmitter` |
| `libcamera-ipa` | rlib+cdylib | `libcamera-ipa/` | libcamera C FFI plugin — exports `ipaCreate()` / `IPAModuleInfo`, implements `IPASoftIspInterface` vtable |
| `jni` | rlib+cdylib | `jni/` | Android JNI bridge — `JNI_OnLoad`, `IpaSession` native peer, `HardwareBuffer` → `AhwBuffer` |
| `anw` | rlib+cdylib | `anw/` | ANativeWindow / application code owner (`libsoftisp.so`, NativeActivity + cam-IPA consumer) |
| `cli` | rlib+cdylib+bin | `cli/` | 4K frame generator, 3A + neural processor, V4L2 capture, training-data prep |

**Architecture** (`docs/ipa/MULTI_FRONTEND_IPA_ARCHITECTURE.md`):

```
┌─────────────────────────────────────────────────────────────────┐
│                      cam-ipa (CORE, rlib)                       │
│  IpaContext (lifecycle) │ EngineManager (MnnEngine) │ IpaController │
│  IpaPipeline (blocks)   │ BufferManager (zero-copy) │ EventEmitter │
│                         │ NeuralController (isp-rectifier, opt-in)│
└──────────────────────────┬──────────────────────────────────────┘
         ┌─────────────────┼─────────────────┬─────────────────────┐
         ▼                 ▼                 ▼                     ▼
┌───────────────┐ ┌───────────────┐ ┌───────────────┐ ┌─────────────┐
│libcamera-ipa  │ │     jni       │ │     anw       │ │     cli     │
│  (cdylib)     │ │   (cdylib)    │ │   (cdylib)    │ │ (cdylib+bin)│
│               │ │               │ │               │ │               │
│• IPAInterface │ │• JNI_OnLoad   │ │• ANativeWindow│ │• 4K frame   │
│• IPASoftIsp   │ │• Java API     │ │• BufferQueue  │ │• 3A + neural│
│• SharedFD→dmab│ │• AHardwareBuf │ │• EGL/GPU      │ │• V4L2 capt. │
│   uf→DmaBuf   │ │               │               │ │• training prep│
└───────────────┘ └───────────────┘ └───────────────┘ └─────────────┘
```

**cam-ipa public API:**
- `IpaConfig` / `IpaSettings` / `IpaSensorInfo` / `IpaFormat` — configuration types
- `IpaContext::new/init/start/stop/configure/process_frame/process_stats` — lifecycle + processing
- `Buffer` trait (zero-copy) with `DmaBufBuffer` (Linux dmabuf/memfd mmap + Android SharedFD), `AhwBuffer` (Android AHB), `MemBuffer` (testing)
- `ControlList` / `ControlInfoMap` — serializable control exchange
- `IpaCallbacks` — `metadata_ready`, `frame_done`, `set_sensor_controls`, `set_isp_params`

**Neural processor (opt-in):**
- `cam_isp::neural_controller::NeuralController` (isp-rectifier distilled ONNX + rule-based fallback)
- Enable via `IpaConfig.neural_enabled = true` + `SOFTISP_MODEL_DIR` env var
- Falls back to rule-based `IspController` if model unavailable

**libcamera-ipa FFI exports:**
- `IPA_MODULE_INFO` static (`moduleAPIVersion=1`, `pipelineName="softisp"`, `name="SoftISP"`)
- `ipa_create()` → `*mut IPAInterface`
- VTable implementing `IPASoftIspInterface` (init/start/stop/configure/configure_frame_backend/queue_request/compute_params/process_stats/process_frame)
- `SharedFD` → `RawFd` → `DmaBufBuffer` mapping for zero-copy buffer passing

**cli capabilities:**
- 4K (3840×2160) synthetic 16-bit Bayer frame generator (default)
- V4L2 capture via `cam-hal-linux` (feature `v4l2`, `rscam`) — real frames from `/dev/video*`
- Full ISP pipeline processing via `MnnEngine` Vulkan backend
- 3A (AWB/AE/CCM/tone) via `IspController`; neural via `NeuralController`
- Zero-copy: Linux `memfd_create` + mmap (`DmaBufBuffer`); Android `SharedFD` / `AhwBuffer`
- Pipeline profile selection: `--profile {lite,med,fused,heavy,pro,test,unified,hdr,yuv}` per subcommand
- Profile JSON dump/load: `profile-json --name fused --output p.json`, `generate --profile-json p.json`
- CMOS character dump: `cmos-dump --device /dev/video0 --output cmos.json` (libcamera-compatible JSON)
- Output BGRA frame to `output_frame.bgra`; per-frame metadata via callbacks
- Polyglot ELF: runs directly (`./libcam_ipa_test_cli.so`) and dlopen-able (exports `ipa_test_main`, `my_entry`)

**Integration points (reused from cam-isp):**
- `MnnEngine` / `DualGpuEngine` — Vulkan GPU inference backend
- `IspController` — 3A (AWB/AE/CCM/tone/scene)
- `NeuralController` — neural + fallback (isp-rectifier)
- `PipelineBuilder` — standard ISP block chain (unpack → demosaic → tone → denoise → display)
- `ProcessParams` — zero-copy input/output buffers + AHB import for Vulkan
- `cam-hal-linux` — V4L2 capture (rscam)

**Verification status:**
- `cargo build -p cam-ipa` — compiles (rlib)
- `cargo build -p libcamera-ipa` — compiles (rlib+cdylib)
- `cargo build -p cam-ipa-sk` — compiles (rlib+cdylib+bin)
- `cargo build -p softisp-jni` / `softisp-anw` — compile-stubbed (Android target only)
- Not yet runtime-tested against libcamera pipeline handler (requires libcamera-99degree fork build)

**Next steps:**
- Runtime test: load `libipa_softisp.so` in libcamera-99degree pipeline handler
- End-to-end frame processing: stats → params → frame output
- CLI end-to-end: V4L2 capture → ISP process → output frame + stats for training
- JNI frontend wired to android-app crate
- ANativeWindow frontend wired to display surface

### P3 — Follow-up: unified runtime tensor naming ✅ (landed 2026-11-26)

- **WB/CCM runtime sinks converge on `docs/reference/TensorNames.java`.**
  `cam_isp::tensor_names` is the single Rust mirror of the registry subset.
  Blocks now emit `BAYERWBBLOCK/BAYER_GAINS`, `DEMOSAICCCMBLOCK/W`,
  `DEMOSAICCCMBLOCK/B`, `CCMBLOCK/CCM_MATRIX`, and `CCMBLOCK/CCM_BIAS`; the
  engine detects sink presence and writes values under both canonical and
  legacy names. Existing MNN models and probes therefore keep loading. Details
  and explicit deferrals are in `docs/isp/20261126-p3-runtime-tensor-names.md`.
- **Intentionally deferred:** `DemosaicBlock/w` / `b` have no registry entry;
  `bayer_proc` and controller-model `awb.gains*` are separate namespaces;
  GLSL/C++ uniforms are positional bindings; `ProcessParams` field names and a
  repo-wide suffix normalization across unrelated blocks are separate changes.
  The Java registry is generated from `TensorNames.kt`; if the registry itself
  must change, update the Kotlin source and regenerate the Java wrapper.
- **Verification:** `cargo fmt --all -- --check`, canonical clippy for `cam-isp`
  with `rectifier` and `rectifier mnn`, 851 rectifier / 886 real-MNN hermetic
  tests, and the ignored `probe_isp_ccm_bindings`, `probe_wb_fused`, and
  `probe_isp_contract` MNN probes are clean. `RUNTIME_PARAMS.md`,
  `BAYER_WB_DESIGN.md`, and the perf-phase findings were updated with aliases.

## Direct Vulkan AHB engine

- **Status:** implemented behind `direct_vulkan` in `cam-isp` and `softisp-anw`,
  selected with `ENGINE_NAME=direct_vulkan`. It bypasses MNN, imports
  worker-owned BLOB AHBs as Vulkan storage buffers, runs a passthrough/grayscale
  compute shader, and writes into a zero-copy output AHB. Live RAW16 camera AHBs
  cannot be imported as storage buffers on this device, so one de-stride copy
  into the BLOB input slot remains the final CPU step. Design and verification:
  `docs/isp/20261128-direct-vulkan-ahb-engine-design.md`.
- **Fused-profile parity (2026-12-18):** the engine now reads the block chain it
  is built with (`DirectVulkanPlan`) instead of discarding it, and the shaders
  apply a fused ISP equivalent to the FUSED profile's head, LSC, demosaic, WB,
  CCM, tone/gamma and saturation stages, resampled to the target geometry. The
  per-frame parameter block is a 128-byte push constant filled from
  `ProcessParams` and the shared `IspController`. EE, the aux statistics / 3A
  loop, rotate, and the FCS/LDCI/bilateral/sharpen/wavelet/colorspace/auto-
  contrast/HDR/warp stages still have no direct-Vulkan form and are logged as
  unsupported. Parity matrix and design: `docs/isp/20261218-direct-vulkan-parity.md`.
- **Aux statistics (2026-12-18):** the direct engine now runs a statistics
  dispatch over the camera input plane in the same submit as the ISP pass and
  fills `IspFrame::aux` with a 16-bin luma histogram, CFA channel means and
  grey-world WB gains, feeding `IspController` for the next frame. Zone stats,
  tone stats, calibration stats, the stats-interval throttle and EE remain
  missing and are logged as unsupported. Record:
  `docs/isp/20261218-direct-vulkan-aux-stats.md`.
- **Production check:** non-black frames (`rgb mean ~22`, `max 255`,
  `non-black 100.0%`) with clean logs and matching MD5s for all eight uploaded
  libraries.

## Build & Test

```bash
cargo test -p cam-isp --features mnn     # 740+ lib tests (incl. integration)
cargo test -p cam-isp                   # default/no-feature build also compiles
cargo clippy -p cam-isp --lib --features mnn -- -D warnings
cargo run --example camera_isp -p cam-isp --features mnn -- --width 640 --height 480
```

## Key Files

| File | Role |
|------|------|
| `cam-isp/src/integration.rs` | HAL/ISP bridges (Android HAL3, V4L2, zero-copy buffers) |
| `cam-isp/src/hdr.rs` | `HdrWorker` + `align_frames` (EIS alignment) |
| `cam-isp/src/engine.rs` | `IspEngine` trait (`as_any` now required) |
| `cam-isp/src/deshake/` | `DeshakeEngine` + GPU pipeline |
| `cam-isp/src/blocks/` | 52 ISP block implementations |
| `docs/reference/TensorNames.java` | Canonical runtime tensor-name registry for future renames |
| `docs/overview/ROADMAP.md` | This document |
- **TODO / open question — rectifier vs pipeline session topology
  (2026-12-12)**: should the rectifier run as another model in the same
  burn session as the ISP pipeline, as 2 pipeline sessions + 1 rectifier
  session, or as a separate CPU engine? Analysis: wgpu exposes one device
  and one queue, so multiple GPU sessions serialize on the same queue
  while each keeps its own weights/workspace (memory pressure is what
  previously killed the process at 5 Mpx). More GPU sessions therefore
  buy memory cost, not parallelism. The real win is running the small
  MLP rectifier on the CPU backend concurrently with the GPU pipeline,
  with one frame of latency (ties into the metadata n-m TODO). Keep the
  rectifier cadence as the cheap fallback until that is measured.

## Status (2026-12-19) — tract-wgpu throughput audit + ranked backlog

- **New doc:** [`docs/performance/TRACT_THROUGHPUT_ANALYSIS.md`](../performance/TRACT_THROUGHPUT_ANALYSIS.md) — a
  read-only audit + ranked backlog of why tract-wgpu takes ~500–600 ms/frame
  at 970×1296 LITE on Adreno 642L (3–6× slower than burn_vulkan 167–178 ms
  @1080p and mnn_vulkan 87–95 ms). No production code changed; verification
  pending the main agent.
- **Root cause (code-read only, UNVERIFIED at runtime):** not attributable
  from code alone for the running LITE config. `PipelineProfile::LITE`
  (`cam-isp/src/profile/mod.rs:313`: "raw → norm → CFA → BLC → WB → demosaic
  → CCM → tone → display") sets `use_warp: false` (:329) along with
  `use_ee`/`use_bilateral`/`use_sharpen`/`use_lsc` false, and the warp block
  is only emitted when `use_warp` is true (`profile/chain/tone.rs:8`); the
  other `GridSample` emitter (ChromaticAberration) is OptProfile/High-tier
  only and off at 970×1296 (`is_fhd` false). **`GridSample` appears in no
  node of the running LITE graph**, and every LITE op is wgpu-covered, so the
  graph should run GPU-only with no mid-graph sync. Code reading cannot
  attribute the 490–575 ms to any specific op — device probes (§5) are
  required. The GridSample fallback is a *conditional* concern for
  warp/CA-enabled profiles only. The 490–575 ms `mnn_inference` phase is
  tract's `plan.run()` (the field is misnamed MNN; it is NOT MNN).
- **Per-frame input cost:** `infer()` rebuilds all 24 inputs via
  `tensor_from_bytes` + `frame_tensor` (fresh Vec allocs/copies, no dedup, no
  scratch pool), and `frame_from_output`'s per-pixel BGRA loop (~5 MB alloc)
  is inside the timed window.
- **Downscale is NOT the bottleneck:** the `RgbDownscaleBlock`/Resize warning
  is benign (identity passthrough at these sizes); the 2592×1940→1296×970
  halving is the GPU demosaic Conv.
- **Engine selection:** Burn priority 120 > tract 110 > MNN 99 > CPU 70;
  tract wins `auto` when Burn isn't registered/buildable, or via the
  `/sdcard/download/softisp-engine` marker file. Switching engines is the
  single biggest lever (burn_wgpu ~167–178 ms or mnn_vulkan ~87–95 ms).
- **Ranked backlog:** (1) switch engine via marker file — biggest (switches
  engine/graph path so the full graph runs on GPU; not "removes GridSample"
  since LITE has none), (2) NEW diagnostic — run §5 device probes
  (`softisp-tract-cpu` A/B + `SOFTISP_VERBOSE`) before any tract-internal work
  to isolate GPU vs host-side cost, (3) per-input last-value dedup +
  scratch pool, (4) move `frame_from_output` decode out of the timed window /
  GPU-pack it, (5) cache `overrides()` HashMap, (6) NEW candidate lever —
  `frame_tensor` converts the whole RAW16 buffer at sensor resolution inside
  the timed window (worker.rs:662 passes sensor dims; engine.rs:1146),
  expected-Δ UNVERIFIED, (7) add wgpu `GridSample` translation or avoid it —
  conditional last item, only if tract is kept AND a warp/CA-enabled profile
  is used; NOT applicable to LITE. Downscale deliberately excluded (benign).
- **Verification:** docs-only change; `grep -c '<<<<<<<\|>>>>>>>' ROADMAP.md`
  must print 0. No Rust touched, so no `cargo` gate. Device probes: swap the
  `softisp-engine` marker to `burn`/`mnn`/`tract` and compare the
  `mnn_inference` column; `softisp-tract-cpu=1` for the tract CPU A/B.

### Tract hotpath refactor (2026-12-19) — IN PROGRESS

- **User request**: split prepare/inference/post timing so `inference_duration_ns`
  measures only `plan.run()`; pipeline parameter prepare ahead of the capture
  buffer (previous-frame 3A metadata + current frame data); zero CPU
  preprocessing — feed RAW16 capture buffer directly as tensor input, no
  per-sample CPU conversion loops, no CPU u16→f32 widening, no per-pixel CPU
  decode (graph head widens on GPU).
- **Phase 1 — timing split (COMMITTED de5cedf3)**: `cam-tract/src/engine.rs`
  refactored `infer()` into `prepare_inputs()` (overrides + input tensor
  construction) and `run_plan()` (`plan.run()` only); `process()` times each
  phase and sets `IspFrame.prep_duration_ns` / `inference_duration_ns`
  / `post_duration_ns` / `total_duration_ns`. New `post_duration_ns` field on
  `cam_types::IspFrame` with defaults at all ~20 construction sites. `anw`
  `Done` fields (`t_mnn_prepare_ns` / `_inference_ns` / `_output_ns`, kept for
  compatibility) now carry prepare / inference / post; preview log prints
  `prepare X / inference Y / post Z`.
- **Phase 2 — zero-CPU-preprocess (COMMITTED edd06b3a, tract-local only)**:
  `param_tensor_cache` last-value dedup skips `tensor_from_bytes` when
  override bytes are unchanged (mirrors MNN `set_extra_inputs` dedup,
  `docs/isp/20261126-upload-dedup-critical-path.md` `20dbcfe1`). `frame_tensor`
  I16 arm does a single memcpy of RAW16 bytes (`copy_from_slice`) instead of a
  per-sample `u16::from_le_bytes` + `map` loop; the `raw` Vec<u16> is only
  computed for F32/Packed paths that need it.
- **BLOCKED — graph contract change (STOP per §1.10)**: LITE graph with
  `force_input16` declares **F32** `[1,1,H,W]` via `RawFloatInputBlock`
  (`cam-isp/src/profile/chain/head.rs:157-175`) with **no GPU Cast** at the
  head (`UnpackCfaBlock(NativeFloat)` expects F32 directly). Full
  zero-CPU-preprocess requires switching the head to `RawInput16Block` (I16)
  + a Cast I16→F32 node in cam-isp, which ripples to cam-burn/MNN engines
  (shared graph contract). STOP at design; analysis in
  `docs/isp/20261219-tract-hotpath-refactor.md`.
- **Phase 3 — prepare pipelining (DESIGN ONLY)**: requires a tract-side API to
  accept pre-built parameter tensors or a prepare/run split on `IspEngine`/
  `TractEngine`. The trait already has `process_with_metadata()` but takes
  `FrameMetadata`, not pre-built tensors; adding a trait method ripples to all
  engines. STOP at design + assumptions, report before implementing.
- **Phase 4 — GPU output pack (DESIGN ONLY)**: replace `frame_from_output()`
  per-pixel BGRA CPU loop with GPU pack. Depends on Phases 1-3 being clean;
  may need shared-contract change.
- **Design record:** `docs/isp/20261219-tract-hotpath-refactor.md` (UNVERIFIED —
  subagent may not run cargo build/check/test/clippy per §1.10).

## MNN AHB input — bind pooled slot, drop per-frame copyFromHostTensor (2026-12-19)

- **Landed:** `agent-anw-ahb-mnn` branch, commit pending — anw-local only
  (`anw/src/pipeline_runner/worker.rs`). The MNN graph input is already verbatim
  packed INT32 `[1,1,H,W/2]` via the fused `isp.unpack32_blc_normal_cfa` head and
  `MnnEngine` uses `InputMode::RawInt` (no CPU lane-split/widening), yet every
  frame paid a ~10 MB `copyFromHostTensor` host→device upload because the RAW16
  camera AHB (format 0x20) is rejected by `mnn_input_ahb_supported` and the
  worker invalidated its own pooled BLOB slot (format 0x21, accepted) as a side
  effect.
- **Fix:** in the RAW16 block, keep `mnn_input_ahb_ok = false` (camera RAW16 AHB
  still never bound directly — guard NOT weakened) but stop clearing
  `input_ahb_slot`/`prepared`. Stage the frame into the pooled slot
  (`slot.stage()`, identical-bytes memcpy into owned tensor memory), set
  `params.input_buffer`/`params.input_ahb` from it, and let `run_prepared()` keep
  the AHB binding so `mnn_run_true_zero_copy` skips `copyFromHostTensor`. The
  only host work per frame is `slot.stage()`'s identical-bytes memcpy.
  Central-verification fix folded in: the pooled slot's CREATION gate was also
  decoupled from the camera-format latch (`input_slot_ok = !input_ahb_off ||
  direct_active`) — the latch flips in the same first frame that makes
  `state.geometry` known, so the old gate (`&& (mnn.is_none() ||
  state.mnn_input_ahb_ok)`) would never create the slot for RAW16 cameras and
  the fix would have been dead code. The post-capture `input_ahb_ok` still
  gates `camera_ahb` (the camera RAW16 AHB stays unbound).
- **Design record:** `docs/isp/20261219-mnn-ahb-input-fix.md` (UNVERIFIED —
  subagent may not run cargo build/check/test/clippy per §1.10; main agent
  verifies, user runs the device test).
- **Not done (follow-ups):** tract skip-CPU/`input_ahb` (depends on the
  tract-wgpu external-buffer fork); direct camera RAW16 AHB binding (needs an
  MNN importer change — the eventual no-memcpy endgame); MNN output-side
  `ahb_wanted`/`mnn_run_ahb_output` gating (separate gap).
- **Expected device-log evidence:** `input binding: flags=0x2000
  ahb_backed=true ...` on every MNN frame after the first (previously host
  upload); `camera AHB is RAW16; MNN input stays on host upload` still fires
  once (camera AHB not bound directly) but no longer invalidates the pooled
  slot.

## GPU-split primitive variant for unpack32 (2026-12-19) — LANDED

- **Landed:** `agent-isp-gpu-split` — cam-isp only
  (`blocks/normalize_blc_unpack32_cfa.rs`). `NormalizeBlcUnpack32Cfa` gains an
  additive `.with_gpu_split()` variant (constructor flag; no enum ripple;
  Primitive/FUSED modes byte-identical): graph input packed INT32
  `[1,1,H,W/2]` (verbatim RAW16 view, channels=1), split ON GPU via
  `BitwiseAnd(0xFFFF)` / `BitShift(16, RIGHT)`+`BitwiseAnd` (sign-correct:
  odd lane masked after the arithmetic shift), `Cast`×2 → `Div`×2 →
  `Concat(axis=1)` → shared 2x1 CFA `Conv` → `Sub(BLC)`; output
  `[1,4,H/2,W/2]` F32 unchanged for the downstream chain.
- **Why:** the zero-copy mandate — the tract input must be the capture buffer
  verbatim as packed int32 with the GPU doing the split (user-confirmed shape
  `[1,1,H,W/2]`). The vendored tract-wgpu (landed 067a170c) provides the
  `bitand`/`shiftright`/I32→F32-cast kernels that execute these nodes.
- **Verified:** cam-isp `--features rectifier` 971/0/6 (5 new gpu_split
  tests), clippy `-D warnings` clean, fmt clean. Central verification fixed
  two byte-window type errors in the subagent's test draft (mixed-size
  byte-string array; `windows(10)` vs 9-byte `b"BitwiseAnd"`).
- **Design record:** `docs/isp/20261219-gpu-split-variant.md`.
- **Follow-up (WS-B2):** tract head switch + cam-tract packed boundary
  (`frame_datum` I32, verbatim `frame_tensor`) + `input_ahb` consumption via
  `wrap_external_tensor`; on-device validation of the WGSL i32 kernels on
  Adreno; golden-checksum expectation when the tract graph switches (split is
  value-identical — golden should hold).

## Zero-copy input architecture — record + landed components (2026-12-19)

- **Architecture record:** `docs/isp/20261219-zero-copy-architecture.md` —
  the RAW16 packed-INT32 verbatim → GPU split mandate (user directive
  thread), the binding architecture principles (shared pipeline; profile
  family; one shared head with packed32 preferred; head-selection flag +
  `fuse_stages` grouping logic; "16/32 conditions already exist — use them"),
  the verified `head.rs` ladder map (7 branches), the three audit verdicts
  (tract-wgpu bitwise design; MNN input path — partially-correct suspicion +
  landed fix; AHB fd feasibility — CORRECTED: no tract-core fork needed, the
  exotic-storage passthrough exists), and the engine × profile input-path
  matrix.
- **Landed components (verified):** timing split (`025bfe12`), MNN pooled-AHB
  input fix (`06a8ff0d`), **vendored tract-wgpu** (`067a170c` — `ShaderDtype::I32`,
  `bitand`/`shiftright` integer kernels, I32→F32 cast,
  `wrap_external_buffer`/`wrap_external_tensor`; `[patch.crates-io]` per the
  cubecl-wgpu precedent; integer ops deliberately NOT fusion-eligible),
  GPU-split block variant (`de5507f7` — `with_gpu_split()`, cam-isp 971/0/6).
- **In-flight (immature — status lives in `.agent/briefs/20261219-zero-copy-audit.md`
  until landed+verified):** B2a (tract packed32 head switch via
  `use_gpu_split_head` + cam-tract verbatim boundary — reported, verification
  pending), B2b (AHB fd zero-copy input — feasibility verified, implementation
  items recorded: AHB-handle contract gap, import-path exposure, acquire-fence
  handling, device validation), B3 (profile unification incl. burn's branch-6
  host-split path + burn-ir BitwiseAnd/BitShift coverage question).
## Tract packed32 gpu_split head + cam-tract verbatim boundary (B2a) — 2026-12-19

- **Landed:** `agent-tract-packed-boundary` — cam-isp + cam-tract + anw.
  Eight commits post-rebase (`71002b9f`, `46618185`, `5c16579c`, `601948a7`,
  `fd23fe13`, `cf080fd0`, `5506c2c6`, `3dddf221`), central-verified.
- **Gating:** new `PipelineProfile.use_gpu_split_head` field (default `false`,
  every profile const byte-identical). Set on the tract path in
  `anw/src/app/preview.rs` alongside (replacing) `force_input16`. Shared
  machinery, not a LITE hack — generalizes to other profiles.
- **Head switch:** `NormalizeBlcUnpack32Cfa::new().with_gpu_split()`
  + `BlockOpsetMode::Primitive` → graph input packed INT32 `[1,1,H,W/2]`
  verbatim; GPU splits via BitwiseAnd/BitShift/Cast/Div/Concat/Conv/Sub;
  output `[1,4,H/2,W/2]` F32 unchanged. Mirrored the FUSED head's
  double-application guard: `head_applies_blc()` lets core.rs skip the second
  `BlcBlock` while DemosaicBlock+CcmBlock still run.
- **max_val wiring:** added `isp_unpack32_blc/max_val` to
  `ISP_WHITE_LEVEL_ALIASES` so per-frame `sensor_max` reaches the head.
- **cam-tract boundary:** new `FrameLayout::Verbatim` variant detected via
  `IspBlock::input_is_verbatim_packed()` trait hook. `frame_tensor` verbatim
  arm: one `copy_from_slice` of identical bytes into owned `[1,1,H,W/2]`
  I32 tensor, with H*W/2*4 validation. `frame_datum = I32` via
  `head.input_elem_type()`. `/mask`+`/shifts` are build-time initializers,
  not runtime plan inputs.
- **Golden canary RESULT: HELD** — `0x29d5e7f9d85ff925` unchanged and passing
  with the packed input rebuilt as u16 pairs per int32 word: the GPU-split
  path is value-identical to the old F32-head path. The canary caught a
  latent bug during verification: `/mask`+`/shifts` `extra_input_defaults`
  were serialized TensorProtos (31 bytes) instead of raw LE data → tract pin
  shape failure ("dims [1], 31 bytes", 9 failures); fixed (`5506c2c6`, test
  now asserts exact default bytes). Latent since `de5507f7`.
- **Tests:** cam-tract verbatim frame_tensor tests (word construction, length
  validation, reject list) + golden input rebuild; cam-isp chain-composition
  tests (default-off byte-identical, flag-on head selection, BlcBlock skip).
- **VERIFIED (central, 2026-12-19):** cam-isp rectifier 975/0/6; cam-tract
  29/29 golden HELD; cam-types 57/57; cam-burn 61/0/1 (LITE byte-identical);
  anw check+clippy clean; clippy cam-isp/cam-tract/cam-types 0; fmt clean.
  Ladder-hook criterion MET (`else if self.use_gpu_split_head` branch in the
  existing ladder; additive trait hook; golden constant untouched).
- **Design record:** `docs/isp/20261219-tract-packed-boundary.md`.
- **Out of scope:** `input_ahb` consumption / `wrap_external_tensor`
  zero-copy (B2b, separate task).

- **NEW** — read-only engine × profile matrix survey: docs/isp/20261219-engine-profile-matrix.md (UNVERIFIED, assumptions only; MNN int-op coverage + LITE head support are the two decision-critical cells).

## Status (2026-12-19) — tract-internal perf prep site map

- **New doc:** [`docs/performance/20261219-tract-internal-perf-prep.md`](../performance/20261219-tract-internal-perf-prep.md) — read-only implementation-ready site map for the tract-internal perf backlog (#3 const-fold head Div constants, #4 fuse_elementwise extension across Cast/Reduce/tone-Pow boundaries, #6 decode/staging out of the timed window; sketches #5 F16 tail, #7 GPU output handoff into AHB, #8 fused custom kernels). Ranked table with exact code sites, change shape, expected ms, risk, byte-identity constraints, verification plan, dependencies, and key assumptions. Docs-only, UNVERIFIED; gated by `SOFTISP_VK_TIMING` telemetry (`dispatches=N`, `submit_ms`/`wait_ms`, `upload_bytes`, `prepare_ms`); no Rust code touched.
- **New doc (read-only, UNVERIFIED):** [`docs/performance/TELEMETRY_SOUNDNESS_BURN_VS_TRACT.md`](../performance/TELEMETRY_SOUNDNESS_BURN_VS_TRACT.md) — soundness check: `SOFTISP_VK_TIMING` telemetry is tract-only (`vendor/tract-wgpu` + `cam-tract`), does NOT reach Burn (`cam-burn` uses its own wgpu/cubecl path); `full GPU coverage` never fired because cam-tract builds via `into_runnable()` (`cam-tract/src/engine.rs:874-878`) and never calls `WgpuRuntime::prepare_with_options` (`tract-wgpu/src/lib.rs:125-161`); Burn has no GPU submit/wait/dispatch/coverage equivalent, only CPU phase timings.
## LITE declares the shared packed32 gpu_split head (B2a follow-up) — 2026-12-19

- **Landed:** `agent-lite-packed-flip` — onnx-ir-burn-ir lowering arms +
  cam-isp profile/tests + cam-burn runtime bindings + generated-model
  alignment + resize contract + executor Int ops + anw fill-variant
  hardening + docs (17 commits). CENTRALLY VERIFIED (2026-12-19): cam-burn
  61/0/1 (parity + engine tests + suite), cam-isp 975/0/6, cam-tract 30/30
  golden `0x29d5e7f9d85ff925` HELD, onnx-ir-burn-ir 15/15, anw 105/0/1,
  clippy `-D warnings` 0 (cam-isp/cam-burn/onnx-ir-burn-ir), fmt clean,
  feature matrix (cam-burn no-default-features + wgpu; `--all-targets` on
  the changed crates; the `test_opt0` example's ungated MNN import is a
  pre-existing gap unrelated to this branch). Device verification pending
  the deploy.
- **Flip:** `PipelineProfile::LITE.use_gpu_split_head` `false` → `true`
  (cam-isp/src/profile/mod.rs:334). LITE owns the packed32 head
  declaration; every other profile const (MED, FUSED, HEAVY, PRO, TEST,
  UNIFIED, HDR, YUV, WHOLE) and `custom()` stay `false`, so their chains
  are byte-identical. `head_applies_blc()` docs updated accordingly.
- **App patch removed:** `anw/src/app/preview.rs` no longer sets
  `profile.use_gpu_split_head = true` — the const owns the declaration
  (that is the user's point: all profiles share the same packed32 head,
  declared once, not patched at runtime).
- **Prerequisite landed first:** `onnx-ir-burn-ir/src/lower.rs` gained
  `Node::BitwiseAnd` → `IntOperationIr::BitwiseAnd` and `Node::BitShift`
  → `IntOperationIr::BitwiseRightShift`/`BitwiseLeftShift` (mapped from
  the mandatory ONNX `direction` attr) via a new `binary_int` helper
  pushing `OperationIr::Int`. No burn version bump (burn 0.22.1 already
  has `DType::I32` + the int shift/bitwise variants). Without these arms,
  burn's LITE build hard-errors on the gpu_split head (no auto-fallback
  engine selection). Tests added in `onnx-ir-burn-ir/tests/lower.rs`
  (`bitwise_and_lowers_to_int_bitwise_and`,
  `bit_shift_right/left_lowers_to_int_bitwise_*`).
- **Tests retargeted (coverage preserved, none weakened):**
  `test_gpu_split_head_defaults_false` (LITE is the exception, true;
  every other const + custom() false), `test_gpu_split_head_selects_*`
  (LITE default head isp_unpack32_blc INT32; flag still selects on MED),
  `test_gpu_split_head_skips_blc_block` (LITE default skips BlcBlock;
  opt-out restores), `test_gpu_split_head_off_is_byte_identical` (off
  semantics now per non-LITE const), `tests/test_profile_onnx.rs`
  `test_lite_pipeline_has_correct_block_order` (LITE starts at
  isp_unpack32_blc).
- **cam-tract helper kept:** `cam-tract/src/engine.rs:1620`
  `profile_blocks` keeps its explicit `use_gpu_split_head = true`
  (harmless, explicit; generic over LITE and FUSED). No cam-tract change
  → golden checksum `0x29d5e7f9d85ff925` must NOT move; nothing here
  touches cam-tract's runtime path or vendor/.
- **Design record:** `docs/isp/20261219-lite-packed-flip.md`.
- **Burn-side binding fixes (agent-lite-packed-flip; CENTRALLY VERIFIED —
  cam-burn 61/0/1, parity + engine tests green):**
  - `cam-burn/src/pipeline/kind.rs::frame_input()` now returns `"raw_frame"` for
    LITE (and FUSED); MED/HEAVY keep `"raw_input_packed_block_frame"`.
  - `cam-burn/src/pipeline/mod.rs` + `exec.rs`: `BurnPipeline` records
    `frame_input_verbatim` (true only for LITE) and exposes
    `pub fn frame_input_verbatim(&self) -> bool`. `begin_gpu_input` stages
    `[1,1,H,W/2]` INT32 for LITE vs `[1,2,H,W/2]` for the split heads;
    `frame_tensor` reinterprets the raw packed u16 LE bytes as i32 row-major
    for LITE (no de-interleave) and keeps the even/odd split otherwise.
    MED/HEAVY/FUSED are byte-identical. New public API:
    `BurnPipeline::frame_input_verbatim`.
  - `anw/src/wgpu_input.rs`: new `VerbatimPipeline` (packed32 row copy) plus
    `check_verbatim_copy` validation and tests; `GpuInputFill` enum selects
    Deinterleave vs Verbatim through one `fill` entry point.
  - `anw/src/pipeline_runner/worker.rs`: `gpu_input` is now
    `Option<GpuInputFill>`; the variant is chosen at first use from the buffer
    size `begin_gpu_input` stages (LITE equals width*height*2 bytes, the split
    heads width*height*4 bytes). No `cam-isp` `GpuEngine` trait change; anw
    keeps linking only the engine trait object.
- **Regeneration (done, with findings):** the onnx-import path cannot run to
  completion today — burn-onnx 0.22.0 panics in burn-std on
  `pipeline_heavy`, and `pipeline_med`/`fusedispcontroller_light` regen drifts
  from the committed files (pre-existing toolchain debt; the flip cannot
  affect med composition — LITE const + tests only). `PIPELINE_LITE_INPUTS`
  was hand-updated from the generated `forward()` (`raw_frame` + 6
  `isp_unpack32_blc_*` + downstream 14) — the 10 `build_pipeline(Lite)` spec
  validation tests pass. `pipeline_lite.rs` regenerated from the live LITE
  chain + one hand patch for a burn-onnx 0.22.0 codegen gap (the scalar
  `shifts` operand of `bitwise_right_shift(self, other: Self)` is not
  unsqueezed like `mask`); MED/HEAVY/FUSED/controller files left at their
  committed state (unrelated drift reverted).
- `burn_engine_processes_raw_frame` does NOT hard-code the old shape (feeds
  raw bytes); no change needed.
- Generated-model fallback (`pipeline_lite.rs`): regenerated for the new head
  (see above); the onnx-import regeneration debt (heavy panic + med drift)
  remains a separate maintenance item.
- **Open device assumption:** burn i32 arithmetic-shift + mask correctness
  on device (Adreno/Vulkan) is untested by the audit; the golden-canary
  expectation is value-identity with the host-split path.
- **Verification status:** CENTRALLY VERIFIED (record under "Landed" above).
  The parity failure chain that gated it resolved in three layers: (1)
  RgbDownscale `sizes` emitted only as a valueless graph input → now also an
  INT64 initializer; (2) onnx-ir 0.22's `extract_sizes_input` strips
  batch+channel — `ResizeSizes::Static` holds the spatial `[H, W]`, while the
  lowerer's rank-4 check was dead code until this branch (master's resize
  outputs were always concrete); (3) the RuntimeSession executor had no
  `OperationIr::Int` arm — added `int_rank!` + `int_op()` (burn-tensor 0.22
  `bitwise_and`/`bitwise_right_shift`/`bitwise_left_shift`). Root-cause doc:
  `docs/isp/20261219-lite-burn-resize-dynamic-shape.md`.

- **NEW** — read-only engine-switch readiness for the flipped LITE profile: docs/isp/20261220-engine-switch-readiness.md (UNVERIFIED, assumptions only; MNN INT32 coverage and burn device validation are the two decision-critical open cells).
- **PENDING — MNN INT32 bit-op coverage device test (engine-switch decision-critical cell; DEFERRED — this session is tract-focused).** The engine-switch readiness study (`docs/isp/20261220-engine-switch-readiness.md` §2) found the MNN INT32 question is NOT statically resolvable — whether MNN's Vulkan runtime accepts `BitwiseAnd`/`BitShift`/`Cast` on INT32 tensors is decided inside the prebuilt `libMNN*.so`, not repo source. **Action:** run flipped LITE (`use_gpu_split_head=true`, graph input `raw_frame` `[1,1,H,W/2]` INT32 verbatim) through mnn on device; observe `runSession` success + output correctness vs the tract golden (`0x29d5e7f9d85ff925`). If MNN rejects `BitwiseAnd`/`BitShift` on INT32 (or output is wrong) → mnn cannot run flipped LITE. **Dependency:** gates the engine-switch decision (mnn is the fastest at ~87–95 ms *if* flipped LITE works through it). Recorded per the new "discovered follow-ups → ROADMAP todo" rule; NOT started (user: tract-focused this session). The second decision-critical cell (burn production-routed to FUSED not LITE) is covered by the same readiness doc.

## PENDING (actionable — tracked so it is not forgotten; status not maintained until work starts) — zero-copy I/O, 2026-12-20

> **HOLD condition satisfied (2026-12-20):** the pending simplification landed
> as `ec5d7a9c` (fd-only `IspIoBuffer`). The unlanded `agent-iomem-dual` @
> `058d0150` draft is OBSOLETE — its premise (`IoMem` enum with `Ptr`/`Fd`
> variants + an `IspIoBuffer.mapping` field) was removed by the fd-only
> refactor; do not rebase or rework it. Rework of the zero-copy API/client on
> the new fd-only base is the user's call; B2b stays PAUSED.
> **RESUMED for fix-ups (user 2026-12-20):** "ok the upstream have
> revised zerocopy api. now can based on the code for fix ups" - rework on the
> fd-only base, not the old draft. The layout extent/format precedence is in
> progress on `agent-io-extent`.

- **PENDING — tract zero-copy + unified zero-copy API** (user directive 2026-12-20: "should add todo tract engine zero copy input output" + "a common unification code for zero copy input output ... make the zero copy api not ahb based but support ahb the best so non android path can have a same api ... as follow up todo").
  - **Dependencies (prereq order — AGENTS.md §11 "Tasks carry their
    dependencies"):** (1) cam-types foundation `IspIoBuffer` — LANDED
    (`8c7bc615`, verified: cam-types 57/0, clippy 0, fmt ok). (2) NON-BREAKING
    wrapper — `IspIo { input, output }` passed ALONGSIDE `ProcessParams` via the
    default `IspEngine::process_with_io` (the 61-site exhaustive-literal blast
    radius forbids editing `ProcessParams` fields directly) — LANDED
    (`3e5b7771`, verified: clippy 0, cam-types 57/0, cam-isp 983/0, cam-burn
    69/0, fmt ok). (2b) **fd-only simplification** — LANDED (`ec5d7a9c`):
    `IspIoBuffer` collapsed to a flat fd-only handle (`IoMem`/`Ptr` removed);
    external mmap/Ptr buffers are memfd-ified at the boundary; host fd reads
    use `libc::pread` (procfs reopen is EPERM on Android/Termux). (3)
    **zerocopy consumer wired up** (one engine consuming
    `IspIoBuffer` end-to-end) — PARTIAL: `BurnEngine::process_with_io` consumes
    `IspIo` at the boundary (`3e5b7771`); true device-backed consumption is
    blocked by the `IoMem` dual-address gap (PENDING entry below). Prereq for
    B2b. (4) **B2b (tract zero-copy INPUT)**
    additionally gated on the Adreno external-memory AHB-import device
    validation (Step 0, `docs/isp/20261220-tract-ahb-zero-copy-feasibility.md`
    §6) — mechanism already PROVEN in production by Burn's worker
    (`anw/src/pipeline_runner/worker.rs:799` imports the camera AHB via
    `import_ahb_buffer`); the tract-specific gap is the `import_ahb_buffer`
    exposure (`pub(crate)` in anw; cam-tract is a dlopen'd .so with no
    ash/wgpu-hal dep — move to cam-engine-common or replicate). (5) **OUTPUT
    image-write path** gated on the presenter image-format-AHB device test. Per
    the user (2026-12-20): B2b-related work is delegated to a subagent AFTER
    the zerocopy consumer is wired up — do not start B2b before prereqs (2)-(3).
  - **INPUT (tract):** the camera RAW16 AHB (~10 MB/frame) is copied to host + uploaded to the GPU every frame (`upload_bytes=10057068`); zero-copy feeds the AHB directly. Design recorded (`docs/isp/20261219-zero-copy-architecture.md` §4 item 4 — direct wgpu/vulkan AHB import preferred; mmap'd-addr last resort via `wrap_external_tensor` as verbatim INT32, no tract fork). Status: B2b PAUSED by the user; gate = Adreno external-memory AHB import device validation. Code marker: `TODO(zero-copy):` at the tract `frame_tensor` input seam.
  - **OUTPUT (tract):** the display tensor (~2.5-5 MB/frame) is read back host-side every frame (`frame_from_output`). The `GPU_DATA_BUFFER` storage-buffer pack path is **gralloc-BLOCKED** on this device (device-validated rc=1 BAD_PARAMETER — `ahb-output-probe` matrix + `gralloc_dual_purpose_usage` unit test) — the same fact the Burn zero-copy output TODO above already relies on. The Burn-style **image-write path** (engine-internal AHB import + GPU write as a `GPU_FRAMEBUFFER` image, no `GPU_DATA_BUFFER`) is the viable goal — needs a device test (engine-side image import + GPU write visible to the presenter). Code marker: `TODO(zero-copy):` extending `TODO(readback):`.
  - **ANDROID-SPECIFIC HOME (user 2026-12-22): "we can make use of cam-native-android or some cam-* crate existed to hold all android specific like compiling and linking also libandroid ndk 24 missing ahb handling api can put the dlsym code there instead of spread across the repo".** Decision: `cam-native-android` (it already has `src/ahb.rs`, thiserror-only leaf) owns the AHB handle + the dlsym-resolved AHB entry points; cam-types keeps only a generic opaque handle (no FFI); acquire/release/describe are cam-native-android free functions. The AHB-sidecar phase-1 subagent was re-briefed mid-run. **PENDING CONSOLIDATION (follow-up)**: dlsym for Android APIs is spread across `cam-hal-android/src/{adapter,vulkan_display}.rs`, `cam-isp/src/gpu_probe.rs`, `cam-mnn/src/gpu_probe.rs`, cam-mnn tests, `cam-types/src/{version,isp_io}.rs`, and `cam-engine-common/src/present/android.rs` (just landed at `b3c8ab27`) → a later phase moves them onto cam-native-android's primitives. *Dependencies:* the AHB sidecar phase 1 lands first.
  - **DIRECTION REFINED (user 2026-12-22, checked OPTIMAL):** dmabuf/memfd stays the MAIN zero-copy API; AHB becomes an OPTIONAL sidecar parameter for the cases where an AHB cannot be derived from the fd (fd → AHB is one-way: `AHardwareBuffer_getNativeHandle` gives fd, never the reverse) or is null on non-Android. Rationale: AHB-origin buffers carry metadata (stride/format/usage) the fd alone loses; dma-buf-origin buffers have no AHB. Shape agreed: a typed `ahb: Option<AhbHandle>` on the shared io handle (acquire/release ownership), invariants documented (AHB and fd describe the same buffer; never fabricate an AHB from a fd — engines that require one reject `Unsupported`, as MNN does), and metadata preference (AHB-derived stride when present, `IoLayout` otherwise). Phase 1 = cam-types only (field + accessors + helpers + hermetic tests); re-pointing the engine sidecars (Burn's AhbBinding, MNN's AHB FFI, the present layer) follows as later phases.
  - **FOLLOW-UP (unified API):** a common, platform-agnostic zero-copy API for input + output — NOT AHB-based but AHB-supporting (best-effort backend), so non-Android paths (V4L2 dma-buf / host buffers) share the SAME API; zero-copy AND non-zero-copy paths use it where possible. Code marker: `TODO(zero-copy-api):` at the `ProcessParams` / `IspEngine::process` I/O boundary. Design recorded: `docs/isp/20261220-unified-zero-copy-api-design.md` (UNVERIFIED + assumptions, docs-only, no code change).
  - **Phase-1 finding (verified this branch):** `ProcessParams` uses exhaustive struct literals at 61 sites (cam-isp/src/manager.rs:1, cam-burn/src/engine.rs:1, cam-isp/tests/: 59 across 49 test files), ZERO functional-update — adding `input_io`/`output_io` is BREAKING, not additive. Phase 1 requires either a coordinated 61-site update or a non-breaking wrapper/handle passed alongside. cam-types foundation (`IspIoBuffer`/`IoMem`/`IoBacking`/`IoLayout`, additive, no consumers) LANDED (`8c7bc615`, verified: cam-types 57/0, clippy 0, fmt ok).
  - Aligned with the Burn zero-copy input/output TODOs above (same vision, engine-specific seams). Docs: `docs/isp/20261220-tract-ahb-zero-copy-feasibility.md` §9, `docs/isp/20261220-ahb-output-zero-copy-probe.md`.
  - **Telemetry-ranked targets (2026-12-20):** [`docs/performance/20261220-tract-perf-targets.md`](../performance/20261220-tract-perf-targets.md) — ranked tract-engine perf targets from the 05:39 device session; the input/output zero-copy items above are its R1/R2, plus R3 (engine-B stats blocks computed but never read), R4 (flush/sync serialization), R5 (full-sensor-res head), R7 (prefill the param bundles into the prepare phase — user directive 2026-12-20: params are prev-n-frame metadata, prefill early, off the critical path). UNVERIFIED, read-only analysis.
  - **VALIDATED by the 2026-12-20 12:25 device session** (tract forced via the `softisp-engine` marker, `softisp-vk-timing` on): frame 545.9 ms avg (n=153; inference 476.0 ms = 87%), 2,314 flushes wait-dominated (avg wait 30.2 ms vs submit 0.5 ms; max flush 98.8 ms), 10,057,068 B upload + 5,028,480 B display readback per frame — the R1/R2/R3 rankings hold; display stays smooth (speckle fix holds on device) and non-black 100%. Full numbers + method: [`docs/performance/20261220-tract-device-session-validation.md`](../performance/20261220-tract-device-session-validation.md). Deployed rev `52cb4c7a49bd` predates the evening anw fixes.

- **PENDING — MNN engine consumes the unified zero-copy API (`process_with_io`)** (user request 2026-12-20: "todo make mnn engine use new zerocopy api too"). Burn (`3e5b7771`) and tract (`e6ecc7c6`) consume `IspIo` at the engine boundary; MNN still runs its legacy ProcessParams-based zero-copy (`zero_copy = p.output_buffer.is_some()`, AHB-pointer bindings) and the default `process_with_io` rejects non-empty io with `Unsupported` for it. Split: **phase A (cam-isp)** — `MnnEngine::process_with_io` override mapping the fd-based `IspIoBuffer` handles onto MNN's existing device-memory/AHB import path (investigate fd → MNN import: `mnn_import_ahb_as_device_memory` vs dma-buf fd import; never silently no-op; log boundary memfd-ification copies per the fd-universal policy ladder — Device/dma-buf fd = zero-copy, Host/memfd = logged host-copy fallback). **Phase B (anw)** — the worker builds `IspIo` for MNN (camera AHB fd input + output slot fd) and calls `process_with_io` instead of the legacy `*_buffer` fields. **Dependencies:** phase A independent (cam-isp/src/mnnengine only); phase B depends on phase A landing AND the HAL-3A-ref-logging branch landing (both touch `anw/src/pipeline_runner/worker.rs` — sequenced to avoid edit collisions; the HAL branch **landed 2026-12-20**, so phase B's only remaining prereq is phase A). Local verification is limited: the `mnn` feature needs the MNN tree (missing locally — `MNN_generated.h` not found), so phase A lands on rectifier-feature check/clippy + the CI `rust-test-mnn` job as the real compile gate; behavior change → parallel logic review before landing (§1.10).
  - **Phase A LANDED 2026-12-20** (branch `agent-mnn-zerocopy`, 4 commits `593c6f41` + `b545881f` + `23b0c8d5` + `8483384f`, ff-merged): pure routing plan `cam-isp/src/mnn_io_plan.rs` (~850 ln, 29 hermetic tests, linux/android-gated but NOT feature-gated — testable under `--features rectifier`; accepted scope deviation: it lives outside `mnnengine/`) + the `mnn`-gated `MnnEngine::process_with_io` executor (`mnnengine/io.rs`): empty io → legacy `process` (byte-identical); `Device` backing → explicit `Unsupported`; `Host` (memfd) → logged host-copy fallback (input fd mmap'd into `p.buf`/`input_buffer`, output pwritten); conflicts with legacy `input_ahb`/`output_buffer`/`output_ahb` → `InvalidInput`; padded-stride handling (tight/repack) per the plan. **Step-1 finding: MNN's import FFI is AHB-POINTER-ONLY** (`mnn_import_ahb_as_device_memory` takes `AHardwareBuffer*`, validates via `AHardwareBuffer_describe`, rejects non-AHB; its dma-buf fd is diagnostic-only, `mnn_wrapper.cpp:1217-1299`) — no fd-based import exists in the FFI surface. Central gate: fmt + rectifier lib **1023/0/6** (29 plan tests) + clippy rectifier **and mnn** `-D warnings` clean + 94-executable compile gate. Logic review verdict **LAND**: rejection honesty verified (no silent host-copy of Device handles), unsafe interleavings sound (slice-from-Copy-fields before the guard move; drop order `folded`-before-guards; `'b: 'a` bound sound at all three call sites), legacy path byte-identical, 27+2 tests mapped, ROADMAP claims cross-checked against the code. Review should-fixes landed in-branch: Burn's fd-size guard ported into `reject_dead_handle` (a lying handle would SIGBUS past the object's end; test with a real 64-byte memfd behind a 256-byte claim); `io.output` + legacy `output_ahb` mix now rejected instead of silently resolved (the AHB binding would get no pixels and no release fence while the call returns Ok; test on a live memfd); the three `io.rs` keep-alive warnings silenced with explicit guard drops; `mnnengine/mod.rs` stale doc pile-up removed (two pre-refactor doc blocks on `write_vignetting_gain` tripped `empty_line_after_doc_comments` + 6× `doc_lazy_continuation` under `-D warnings`). **The `mnn` feature DOES compile locally** (`~/MNN` present since before this branch — `cargo check -p cam-isp --features mnn` green in ~30 s; the earlier "MNN tree missing" claim was wrong, `mnn_dir()` falls back to `$HOME/MNN`): the executor now has a local compile+clippy gate, not just CI `rust-test-mnn` (which remains the runtime gate — needs the MNN libs + a Vulkan device).
  - **Phase B BLOCKED (discovered 2026-12-20; CLOSED per option (c) 2026-12-21 — see the design-study sub-entry below):** the worker-side wiring ("camera AHB fd input + output slot fd") cannot feed MNN — both handles are `Device`-backed and MNN's FFI accepts no fd, while the fd-only `IspIoBuffer` carries no AHB pointer. Phase B needed EITHER (a) `IspIoBuffer` growing an AHB-pointer field (cam-types change — the fd-universal policy's Device rung would then map onto MNN's existing import), OR (b) MNN growing a dma-buf fd import (C++ change in `mnn_wrapper` + the MNN Vulkan fork). The legacy `input_ahb`/`output_ahb` pointer fields remain the production zero-copy path (unchanged by phase A) — and per the closed decision, remain MNN's permanent Device rung. Recorded against the fd-universal policy entry too: MNN is the one engine the Device rung cannot yet serve.
  - **Design study LANDED 2026-12-21** ([`docs/isp/20261221-mnn-phaseb-unblock.md`](../isp/20261221-mnn-phaseb-unblock.md), 798 ln, `05f1c800`): **recommendation — close phase B as a documented exception (option c)**: MNN's Device rung stays on the legacy `input_ahb`/`output_ahb` AHB-pointer path (already the production zero-copy route — output AHB import default-on, input AHB opt-in), `process_with_io` keeps serving MNN's Host handles + honest `Device`/fence rejections, **no code changes**, and the C1-C4 extraction cut proceeds unaffected (C2 moves the phase-A files verbatim either way). **Option (a)** (optional `AhbBinding` sidecar on `IspIoBuffer`) = the sanctioned follow-up — the fix shape Burn's own `TODO(zero-copy-api)` (`cam-burn/src/engine.rs:1322-1328`) names — but it bends the fd-only simplification (`ec5d7a9c`), has an output-side wrinkle (MNN's AHB output is gated on the `output_buffer` CPU-window pointer, `staged.rs:57/102-116`, which the sidecar doesn't carry), and buys MNN zero bytes today: adopt only when a concrete consumer appears (B2b clears + Burn's GPU AHB input activates, a second AHB-native engine, or explicit user desire for worker uniformity — the input-only shape is the minimal landing), ideally after C2 inside `cam-mnn/src/io_plan.rs`. **Option (b)** (dma-buf fd import) REJECTED as a phase-B unblock: the production Adreno ICD does not expose `VK_EXT_external_memory_dma_buf` (device probe `dma_buf=no`; "the Adreno driver refuses") — it would be dead code on the device, require net-new C++ in the user's `~/MNN` fork (no fd import exists anywhere in it — verified), carry a fork-only enum that breaks CI's upstream-pin compile, and be testable only on Turnip; reserve for a future Turnip/V4L2 target as an addition to the (a)-served Adreno path, never a replacement. **Key findings:** (1) anw builds NO `IspIo` for any engine today — "Burn is the first consumer" is engine-boundary-only, so phase B would be the first frame riding the API; (2) MNN's dominant remaining copy (default input host staging) is NOT removable by any option — it's a graph-format issue (packed-INT32 input rejects padded RAW16 AHBs, `worker.rs:748-760`), not an API issue; (3) the current AHB path never waits fences — ordering is structural (sync `acquireLatestImage` wait + slot leases + `-1/-1` fence placeholders), unchanged by (a)/(b). **CLOSED 2026-12-21 per option (c) — user sign-off ("go ahead"):** phase B (anw builds `IspIo` for MNN's Device handles) is closed as a documented exception — MNN's Device rung stays on the legacy `input_ahb`/`output_ahb` AHB-pointer path (the production zero-copy route), `process_with_io` keeps serving MNN's Host handles + honest `Device`/fence rejections, no code changes; the C1-C4 extraction cut proceeded unaffected (C2 landed with the phase-A files moved verbatim). Option (a) (the `AhbBinding` sidecar on `IspIoBuffer` — Burn's own `TODO(zero-copy-api)` shape) remains the sanctioned follow-up: adopt only when a concrete consumer appears (B2b clears + Burn's GPU AHB input activates, a second AHB-native engine, or an explicit desire for worker uniformity — the input-only shape is the minimal landing), ideally after C3 inside `cam-mnn/src/io_plan.rs`. Option (b) (dma-buf fd import) stays rejected for Adreno (no `VK_EXT_external_memory_dma_buf`); reserve for a future Turnip/V4L2 target as an addition to the (a)-served path, never a replacement. *Dependencies:* none — this entry is closed.
- **PENDING — tract engine without stats blocks + camera-SDK stats as the fallback controller source (user directive 2026-12-20: "todo: test tract engine without stats blocks. thus use camerasdk provided stats/metadata as fallback. so implement it as a fall back controller too").** Two parts: **(A) test tract without the graph's stats blocks** — compose the tract chain without the stats/aux chain (the R3 finding: engine-B stats are computed but never read; removing them is GPU work saved + one less deferred-readback sync point) and verify the picture pipeline still runs end-to-end hermetically, documenting the saving; `stats_enabled=false` alone is NOT this (it stops the *read* but the graph still computes the stats — R3). **(B) fallback controller from camera-SDK metadata** — the just-landed HAL-3A grab (`anw/src/camera/hal3a.rs`, `Hal3aRef`: `cc_gains` = Bayer AWB gains, `cc_transform` = the vendor CCM, `exposure_ns`/`sensitivity` = exposure, `awb_state`/`ae_state` = convergence, `sensor_ts_ns` = pairing) feeds the 3A controller as its stats/params source when the engine's own stats path is off/unavailable: build a `StatsFeed`-shaped input from `Hal3aRef` and `controller.feed_stats(...)` it (the same contract tract's `feed_stats_from_snapshot` uses), marker-gated experiment (e.g. `softisp-hal-controller`), worker wiring: engine stats enabled → current path; else → HAL fallback. Purpose: the tract engine can drop its stats blocks entirely and still run closed-loop 3A on the HAL's own decisions — also a direct answer to the AWB/CCM/tone-jumping investigation (run the pipeline on the HAL's stable 3A and see whether the wander persists). **Dependencies:** builds on the landed HAL-3A extraction (done, `953f3e22`); the tract-no-stats composition must not collide with the in-flight MNN zero-copy branch (cam-isp/src/mnnengine) or the engine-agnostic pilot files (tests/common/, probe_stats_reduce, pipeline_test — landed); device validation user-owned (§1.7 — a real camera session for the HAL side; the hermetic parts run on host). **Discovered context:** the HAL stats lag the AImage frame by 1-2 frames (noted in the HAL-3A landing) — the fallback controller must tolerate the lag (stale-by-design is acceptable for a fallback; document it).
  - **LANDED 2026-12-21** (branch `agent-hal-fallback-controller`, 3 commits `334e48da` + `dea2269f` + `5a0ae7d4`, ff-merged; worktree + local/remote branch removed): gate GREEN (fmt, cam-tract lib 34/0/0, anw clippy `-D warnings` + `--all-targets`, anw lib 139/0/1; re-gated after the review fixes — fmt, anw 139/0/1, cam-tract 34/0/0). Logic review verdict **LAND** — double-feed safety confirmed (compile-time `HAL_FALLBACK_WORKER = 1` const vs the unique worker index; engine B's stats path off on both tract `:1271` and burn `:715-718`), whole-array gain rejection covered by unit tests (zero/negative/NaN/inf, independence), callback install inert with both flags off (byte-identical default path), one-way lock ordering (HAL_3A_LATEST released before the controller mutex; no cycle), feed only after a successful capture, missing/malformed ref feeds nothing (no zero-gain path), Part A tests non-vacuous (the `is_empty()` assert fails with aux present; FUSED populates all four stats names, LITE two). Review should-fix landed in-branch (`5a0ae7d4`): the feed-site comment now states the **blend dynamics** — engine A's stats feed keeps running on the shared controller, so AWB is two EMAs (alpha 0.15) toward different targets and the CCM HAL overwrite is pulled 85% back toward the CCT-derived model by the next stats frame; **a flag-on run is NOT a pure HAL-3A run** (matters for interpreting the jumping investigation's device lines — recorded in follow-up 5 below). Review nits recorded, not blocking: F3 (the stats-free LITE test keeps std/rough but drops the neutral-spread < 12.0 check the established discriminator has — the R3-relevant pack-corruption discriminators are present), F5 (pre-existing `controller_snapshot` doc comment claims "no contention" — untrue in the shared-controller config before and after this branch). **(A)** hermetic stats-free composition tests in `cam-tract`'s test module (lib 34/0/0): the chain composes/plans/runs with `build_aux_blocks` omitted — plan exposes ZERO stats outputs (kernels absent, not merely unread), smooth gradient stays smooth per channel (pack-corruption discriminator), byte-identical across two frames (stateless), controller `frame_count` stays 0 with `stats_enabled` left true; plus a fused-profile build-only test. Expressible with the existing public API — no cam-isp change. **(B)** `anw/src/camera/hal_controller.rs` (new, 7 tests; anw lib 139/0/1): **design deviation from the entry's `StatsFeed` sketch — the HAL reference publishes NO pixel statistics** (its AWB decision *is* the gain, not the mean that would produce it; feeding gains as means would double-apply — the mixed-units bug at `control/isp.rs:308-311`), so the feed goes through the existing `IspController::update_from_hardware(Option<&[f32;4]>, Option<&[f32;9]>, Option<f32>)` (the Camera2-HAL seam: EMA α=0.15 into `awb_gains`, `sanitize_ccm` into `ccm_matrix`) — no cam-isp change of any kind. `cc_gains`→`hw_awb` (whole-array rejection if any element non-finite or ≤0), `cc_transform`→`hw_ccm` (non-finite rejection); exposure/ISO deliberately NOT fed (no unit-consistent mapping; sensor already applied them — double-exposure risk); feed is unconditional, EMA-smoothed, 1-2 frames stale by design. Feeds ONLY worker 1 (engine B, the stats-off slot — `HAL_FALLBACK_WORKER` latch; engine A keeps its stats feed; both share one controller so feeding both would double-apply). Marker `SOFTISP_HAL_CONTROLLER` / `softisp-hal-controller`, mirroring `HAL_3A_REF`; capture callback installs on either flag (both off = byte-identical default path); comparison log unchanged. Tract needs no change (`prepare_inputs` reads `get_awb_gains()`/`get_ccm()` per frame). Parts A and B are independent; production composition is unchanged by this branch.
  - **Follow-ups (from the implementation review):** (1) `IspEngine` lacks a `stats_enabled()` getter — the worker gates on the A/B slot convention instead of asking the engine (downcasts can't cross the dlopen boundary); a default-true trait getter (overridden by tract/burn) would make the wiring self-describing if the slot arrangement ever changes. (2) Production adoption of the stats-free chain is the actual R3 GPU saving (Part A is test-only) — needs a user decision on the graph difference (R3 doc: "B's graph differs from A's — golden/graph-identity concerns") + a device run; the existing B wiring keeps 3A alive regardless, and extending the fallback to the stats-free engine A's worker is that follow-up's decision point. (3) HAL-fallback exposure half-mapping: if the jumping investigation wants HAL-driven AE, a principled baseline-sensor-relative conversion of `exposure_ns`/`sensitivity` is a separate design item (deps: the AWB/CCM/tone-jumping investigation). (4) The fallback feed has no convergence gate (`awb_state`/`ae_state` not consumed — no controller input accepts them); if HAL searching-phase gains cause visible wander on device, gate the feed on converged state (enum values need pinning from `NdkCameraMetadataTags.h`). (5) Device validation user-owned (§1.7): build APK → install → `touch /sdcard/download/softisp-hal-controller` (optionally also `softisp-hal-3a-ref` for the comparison line) before launch → `grep "HAL fallback controller" /sdcard/download/softisp-app.log`; the comparison line then shows HAL gains/CCM tracking into `ctrl awb=`/`ctrl ccm=`. **Interpretation note (logic review F1):** a flag-on run is a BLEND, not pure HAL 3A — engine A's stats feed keeps running on the shared controller, so AWB converges as two EMAs (alpha 0.15) toward different targets, and the vendor CCM is pulled 85% back toward the CCT-derived model by engine A's next stats frame (it survives only as the EMA starting point). Judge wander against those dynamics before attributing it to the HAL. *Dependencies:* (1)-(4) none known; (5) blocked on this branch landing.
  - **In progress (2026-12-20):** branch `agent-hal-fallback-controller` (subagent); central verification + landing pending.
- **PENDING — move the MNN code out of `cam-isp` into the `cam-mnn` crate (user directive 2026-12-20: "todo:move mnn code into a new crate under cam-rust").** `cam-rust/cam-mnn` already exists as a workspace member but is a 68-line cdylib packaging shell (`libcam_mnn.so` for dlopen hosts, depends on `cam-isp` with the `mnn` feature) — the real MNN code is still in `cam-isp`: `mnnengine/` (3,373 lines), `mnn_buffer/` (~3,000), `mnn_sys` + C++ wrapper (1,108 Rust + C++), `mnn_converter`/`mnn_session_pool` (620), plus wide touchpoints (`lib.rs` factory registration, `format_convert.rs`, `pipeline/snapshot.rs`, `integration.rs`, `build.rs` MNN linking, `warp_engine.rs`, `unified_pipeline.rs`, `manager.rs`, `cabi.rs`, `fused.rs`, `deshake/gpu_pipeline.rs`). Design basis: [`docs/architecture/BACKEND_EXTRACTION_PLAN.md`](../architecture/BACKEND_EXTRACTION_PLAN.md) — Strategy A (leaf extraction, the cam-burn pattern) recommended, phases X1-X9; a naive engine-first move is circular. The plan is a 2026-12-11 draft and PREDATES the decoupling phases 0-4 (contracts seam), the engine-agnostic test pilot, and the required-features gating — it needs a refresh before execution. **Dependencies:** (1) the MNN zero-copy phase A branch lands first — X4-X7 move `cam-isp/src/mnnengine/`, the exact files that branch edits (sequenced to avoid collisions); (2) the design refresh (branch `agent-mnn-extraction-design`, subagent, read-only w.r.t. code) lands first — it verifies which X phases are already done post-decoupling and produces the concrete X4-X8 sequence with CI/test impact; (3) AGENTS.md §4 "no new crates without discussion" is satisfied by this user directive (and `cam-mnn` is already a member). **Verification note (corrected 2026-12-20):** the `mnn` feature DOES compile locally (`~/MNN` with the runtime libs + `MNN_generated.h` is present; `mnn_dir()` falls back to `$HOME/MNN`; proven by the zero-copy branch's `cargo check -p cam-isp --features mnn` + clippy) — each cut step should land on rectifier-feature gates + a local `mnn` compile/clippy gate + the CI `rust-test-mnn` job for the runtime side. The earlier "MNN tree missing" claim is retracted.
  - **Design refresh LANDED 2026-12-20** (branch `agent-mnn-extraction-design`, `2f8295fe` + `24e20051`, docs-only: `docs/architecture/BACKEND_EXTRACTION_PLAN.md` +777/−2; branch + worktree REMOVED 2026-12-21 as stale — the landed in-place refresh supersedes the branch's separate-file draft): the plan is refreshed against the post-decoupling tree. Key verdicts: **Strategy A kept** — the contracts seam IS the prerequisite A needed (`cam-mnn` imports through the same fenced `cam_isp::contracts` surface the other engines use); the partial Strategy B that happened moved exactly what `cam-types` could absorb, and B's "true peer" upside is already satisfied at the ABI level by `cam_types::dynamic` (production MNN is dynamic-only via `libcam_mnn.so`). **X2 (proto→cam-onnx) and X3 (ORT consolidation) not done and orthogonal** (proto still 559 ln in `cam-isp/src/onnx/proto.rs`; the `ort` feature has no enabler and `OnnxEngine` is never constructed). **X4-X7 collapse into ONE atomic cut** — the draft's "move FFI first, engine stays" is not cycle-free (Cargo rejects cycles through optional deps; the engine consumes FFI types directly). Revised sequence, one branch / four commits, based on master AFTER the zero-copy branch lands: **C1** splits `mnn_buffer` (cma/memfd stack + `integration.rs` → `cam-mnn`, `cam-binder` re-points; `OutputBufferPool` stays for C2 to avoid a mid-branch cycle); **C2** the big move (FFI + C++ wrapper + build.rs MNN span + converter/pool/upload_cache + `mnnengine/` + dual-engine + io-plan/io + `GpuWarpEngine` + `FormatConvertEngine` + touchpoints D1-D8; `cam-isp` loses the `mnn`/`mnn_buffer` features; `cam-mnn/build.rs` gains the MNN span **plus the class-7 stdlib auto-detect** — subsumes the deferred `cam-isp-cpp` crate proposal); **C3** moves tests/examples (truly-MNN tests → `cam-mnn/tests/` ungated; engine-agnostic `engine_probe!` tests stay in `cam-isp`, MNN arms via an optional `test-mnn` dev-dep — Cargo-legal dev-dep cycle, marked UNVERIFIED with a fallback); **C4** feature hygiene + CI/AGENTS.md/ROADMAP sync. Every commit keeps the rectifier/default gates green; the `mnn` gate is the CI `rust-test-mnn` job at the tip. X8's premise is stale (cam-ipa enables `rectifier` only); what remains is the `anw` + `cam-binder` re-points. X9 unchanged (deferred).

  - **Sequencing constraint (confirmed):** the cut edits the exact files `agent-mnn-zerocopy` touches (`mnnengine/mod.rs`, `tests.rs`, `lib.rs`, + new `mnn_io_plan.rs`/`mnnengine/io.rs`) — the cut must be based on master after that branch lands, never in parallel worktrees on those files. Zero-copy phase B (blocked on the AHB-pointer gap) touches `anw` only — it neither gates nor collides with the cut.
  - **Follow-ups from the refresh (PENDING):** (1) **`~/MNN` exists with build artifacts** (`build_isp/libMNN{,_Express,_Vulkan}.so`, `schema/current/MNN_generated.h`, converter includes; `libMNNConvertDeps.so` absent) — **VERIFIED 2026-12-20: `cargo check -p cam-isp --lib --features mnn` compiles green (~30 s) against it**, so the `mnn`-gated code gains a local compile+clippy gate (used for the zero-copy branch; CI `rust-test-mnn` remains the runtime gate). Consider adding it to the CI gate matrix as an extra job. (2) Stale doc comment: `cam-isp/src/onnx/mod.rs:364-365` claims `register_factories` is "Called automatically by `cam_isp::init()`" — no call site exists. (3) Dead scratch dirs `cam-rust/examples/` + `cam-rust/tests/mnn_diag/` (no `Cargo.toml` at `cam-rust/` level — they form no cargo target yet reference the MNN API) — cleanup candidate (plan decision D8). (4) CLI (`cam-ipa-sk`) defaults to `mnn-vulkan` but never loads engine libraries — post-cut it needs a `cam-mnn` dep or an explicit fallthrough decision (plan §9.7). **C3 made this concrete 2026-12-24:** with the CPU registration gone from `cam_isp::init()`, the CLI's four `IpaContext::new` sites (`cli/src/lib.rs:774,916,1045,1177`) register nothing, so every runtime command now hard-fails on a registry miss (its lib tests are pure conversions, so CI stays green). The CLI must register an engine (e.g. `cam_isp::cpu::register_cpu_engine()` — it is a tool binary, not the core, so this does not defeat C3's size goal) or take the `cam-mnn`/explicit-fallthrough decision; this is now the blocking prerequisite for the CLI, folded into the C3/C4 tracking. **RESOLVED 2026-12-24 (`8ae9ed11`)**: `run_cli()` now calls `register_cli_engines()` (registers the CPU engine, idempotent by name) before dispatch, restoring the pre-C3 fallthrough; gate cam-ipa-sk 5/0. **Discovered + fixed alongside (`9b329950`):** the polyglot-ELF `cli/build.rs` set `-e my_entry` via `rustc-link-arg`, which applies to EVERY link target including the `--test` binary — so `cargo test -p cam-ipa-sk --lib` jumped to `my_entry` → `run_cli()` instead of the libtest harness and ran ZERO tests, silently "passing" (the CLI's whole test suite had never executed, in CI too). Scoped to `rustc-cdylib-link-arg` (the polyglot cdylib keeps `my_entry` — verified non-zero entry at `my_entry`); the 5 CLI tests now actually run. **Follow-up:** the CI clippy/test loops should gain `cam-ipa-sk` so this class of silent test-harness bypass is caught (deliberate `ci:` change per §3). (5) `ci.yml` doc-test comment "cam-ipa hardwires cam-isp's mnn feature" is stale; the `|| true` step (ci.yml:568) should be made blocking or removed in the cut's `ci:` change. (6) `cam-binder` has no dependents at all (workspace member only) — its `mnn` feature is dead; keep-or-drop decision alongside the C1 re-point. (7) The class-7 ROADMAP entry (stdlib auto-detect / `cam-isp-cpp` proposal) is subsumed by the cut — remaining work (stdlib auto-detect/compiler selection) lands in `cam-mnn/build.rs`; update that entry when C2 starts. *Dependencies:* execution blocked on the zero-copy branch landing (sequencing above); follow-ups (2)-(7) fold into the cut's commits.
  - **C1 LANDED 2026-12-21** (branch `agent-mnn-extract-c1`, `3bc677b7`, 15 files +273/−227, git detected all renames): the cma/memfd buffer stack (`mnn_buffer/{buffer,cma_buffer,memfd}.rs` → `cam-mnn/src/buffer/`, `memfd_buffer.rs` moved but deliberately undeclared — orphaned in cam-isp since `8d58df29`, never compiled) + the re-export layer (new `cam-mnn/src/buffer/mod.rs`, 208 ln) + `integration.rs` (→ `cam_mnn::integration::CameraIspService`, re-pointed at `cam-binder`) moved; `OutputBufferPool` + its 3 tests STAY in `cam-isp` (pool-only residual, `mnn_buffer` decl now `#[cfg(feature = "mnn")]`, the empty `mnn_buffer = []` feature deleted — `mnn = []` now gates the engine stack alone); the `mnn_memfd_test` example moved early (necessity — its imports broke); all 10 pre-move tests preserved (3 pool stay in cam-isp, 7 moved run under `cam-mnn --lib`). cam-isp references nothing that moved (workspace-grep verified); the only cross-crate edge is the legal `cam-mnn → cam-isp`. Gate: fmt ✓, cam-isp rectifier lib **1029/0/6** (unchanged by the move — the moved tests were `mnn`-gated, never in the rectifier set), cam-isp clippy rectifier ✓, cam-isp mnn check ✓, cam-mnn clippy `-D warnings` ✓ (after a verifier fix: `buffer/buffer.rs` → `buffer/manager.rs` — `clippy::module_inception`, a module may not carry its container's name; nothing consumed the inner path), cam-binder check ±`mnn` ✓, 94-executable compile gate ✓. **Known gap:** the cam-mnn lib-TEST binary cannot LINK locally — the vendored `cam-rust/lib/aarch64-v8a/libMNN.so` leaves `__android_log_print@LIBLOG` + `std::__ndk1::__hash_memory` undefined under `--no-allow-shlib-undefined` (PROVEN pre-existing: master's cam-mnn test link fails identically; cam-isp's own mnn test binary links fine — the cdylib-crate test-link configuration differs). The 7 moved tests are compile-verified here; **CI `rust-test-mnn` must gain a `cargo test -p cam-mnn --lib` step** (a deliberate `ci:` change per AGENTS.md — until then the moved tests run nowhere). *Follow-ups:* (1) the CI gap above — ADDRESSED 2026-12-21 (`14df2586`): the `rust-test-mnn` job gained a blocking `cargo test -p cam-mnn --lib` step. PENDING: (2) `memfd_buffer.rs` orphan — wire-or-delete decision (plan D7-analogous). (3) unused imports in the moved `integration.rs` + the commented-out usage at `memfd.rs:784` — **DONE 2026-12-21** (branch `agent-mnn-cleanup` @ `5b3c4dec`, 4 commits, gate pending): 5 unused imports removed (`CMABuffer`, `ProcessParams`, `info`, `warn`, `Instant`); the `memfd.rs:645-819` block was **verified NOT stale** (all 12 declared C functions exist at `memfd.rs:486-643` with matching signatures; the example's Rust API is live) — the earlier "stale" label corrected; left in place. (4) cam-mnn inherits 8 crate-level lint allows from cam-isp — narrow as the moved code gets cleaned. **PARTIAL 2026-12-21** (`agent-mnn-cleanup` `015ef305`): `unsafe_op_in_unsafe_fn` removed (probe-verified dead under edition 2021 on rustc 1.100.0); the remaining 7 kept with the narrowing roadmap in the lib.rs comment — each needs a compile-verified pass (clippy). New follow-ups from that pass: `.gitignore:70` `!mnn_wrapper.o` is the same stray-artifact hazard as the removed `!mnn_convert_api.o` negation (removal candidate); `cam-isp/src/lib.rs:4` carries the same dead `unsafe_op_in_unsafe_fn` allow (removable there too). (5) cam-isp's `mnn` feature is now an empty gate over the engine stack — disappears at C2/C4 (§9.2/§9.7); `anw/Cargo.toml:43` re-points at C2. (6) cam-binder's `mnn` feature remains un-enabled (keep-or-drop, plan follow-up 6).
  - **C2 LANDED 2026-12-21** (branch `agent-mnn-extract-c2`, 4 commits `b922fcd1` + `955054c8` ci + `826de009` mut-fix + `a9a573b1` ci-blocker-fix; 114 files +1986/−1963): the MNN engine stack moved to `cam-mnn` — `mnn_sys` (Rust FFI + C++ wrapper + `vendor/mnn`), `mnnengine/` → `src/engine/`, converter, session_pool, format_convert, `GpuWarpEngine` → `src/warp.rs` (the `GpuWarpParams` stub stays), dual_engine → `src/dual.rs`, the build.rs MNN span → `cam-mnn/build.rs` (+ class-7 stdlib auto-detect: soname scan → libc++/libstdc++/None, None keeps the historical `-lstdc++` default; android early-returns), pool residual → `src/buffer/pool.rs`; cam-isp's `mnn` feature DELETED; anw's `mnn` re-pointed to `dep:cam-mnn` + static `cam_mnn::register()` (idempotent — registry insert replaces by name). **Two deliberate deviations (protect the 1029 rectifier set):** `mnn_io_plan.rs` + `upload_cache.rs` stay in cam-isp (cam-mnn imports them via the legal `cam-mnn → cam-isp` edge; upload_cache's 14 items widened `pub(crate)`→`pub`, fields stay private). D1 `unified_pipeline` strip-in-place (the plan's move-wholesale premise was stale — the rectifier-gated example drives the non-MNN path); D2-D4 dead deletions verified caller-free. Gate: fmt, cam-isp rectifier **1029/0/6 preserved**, clippy rectifier + default + cam-mnn + cam-binder ±mnn + anw ±mnn clean, 94+1 test executables, examples check (47 mnn-gated targets skip safely; both auto-discovered benches compile). Logic review (TWO passes — the first caught the CI blocker below; a relaunched second pass, after a server restart, caught a live master blocker the first missed): deletions/staged.rs/build.rs span/anw registration/deviations all **sound**; **blocker 1** fixed pre-landing (`a9a573b1`: the no-MNN `rust-test` job's `--workspace --doc` built cam-mnn ungated → red on x86_64 — `--exclude cam-mnn` added; cam-mnn has no Rust doctests). **Blocker 2 (live on master post-landing, fixed `f9dc38dc`):** the span move deleted `link_direct_vulkan` + `link_onnxruntime` from `cam-isp/build.rs` while their `main()` call sites stayed — every `ort`/`direct_vulkan` build broke (cam-vulkan via `build-apk.sh:66` = the production APK engine-libs step, anw's `direct_vulkan` feature, `--all-features`, CI ci.yml:589); bodies restored verbatim from `21afb60a`, verified with `cargo check -p cam-vulkan` + `ORT_SKIP_DOWNLOAD=1` check/clippy for ort and `--all-features` (**local gate lesson:** no gate combo enabled ort/direct_vulkan — C4 must add `ORT_SKIP_DOWNLOAD=1 cargo check -p cam-isp --all-features` to the gate matrix; ort-sys's prebuilt-cache logic cannot run on this Android host, `ORT_SKIP_DOWNLOAD=1` is the local workaround, CI's x86_64 runners download normally). Review items folded into C3/C4: stale `softisp_compose_mnn*` declarations in the moved `cam-mnn/mnn_sys/softisp_api.h:230,259`; `gpu_warp_enabled`/`with_gpu_warp()`/Display permanent no-ops (drop or document); `GpuWarpParams::from_isp_params` zero callers (kept API slot); the `cabi` feature has never been compile-checked in CI (pre-existing gap). **Remaining: C3** (the 47 example/test targets + `tests/common` wiring via the §9.5 optional `test-mnn` dev-dep + full ci/AGENTS/ROADMAP sync + the ci.yml:582 no-op `test_mnn_engine || true` step) **then C4** (feature hygiene + doc sync). *Follow-ups (PENDING):* (1) C3 scope above (deps: this landing). (2) `test_unified_pipeline_with_gpu_warp` vestige — asserts `gpu_warp().is_some()` against accessors that now unconditionally return `None` (unreachable dead code — `gpu_available()` always false post-cut; delete or move to cam-mnn in C3). (3) `bench_e2e_pipeline`/`bench_unified_argb` docs still advertise `--features mnn` (now errors; they compile and run the non-MNN path silently) — C3. (4) gpu_probe duplication (cam-isp + cam-mnn byte-identical copies) — shared test-support crate post-cut. (5) build.rs NDK-helper duplication (cam-isp vs cam-mnn near-verbatim) — the class-7 "cam-isp-cpp build-support crate" the move was meant to subsume isn't realized. **Design LANDED 2026-12-21** ([`docs/architecture/20261221-build-support-crate.md`](../architecture/20261221-build-support-crate.md), `edc3ac0a`): 10 helpers byte-identical between cam-isp/cam-mnn (~335 ln × 2; ~486 duplicated lines today, ~730 once cam-vulkan copies a third set), recommendation **EXTRACT** into a leaf lib `cam-rust/cam-build-support` (deps cc+std only, `[build-dependencies]`). Worst drift is NOT the verbatim pair: cam-hal-android's stale `cargo:rustc-link-search-native=` (a never-emitted directive), anw's divergent `find_clangpp` (live NDK r25-vs-r29 split on this host), and comment rot inside the "identical" copies (a fix landed in cam-isp only; cam-mnn inherited it by copy timing). The C++ spans stay in their owner crates (refinement of the class-7 framing); the crate owns the generic half + pure-core API twins (the repo's first testable build logic). Migration M0-M4, no span moves (the C2 scar's lesson), each step verified with the consuming feature combos + `readelf -d` DT_NEEDED/RUNPATH equivalence. **First PR = M0**: create the crate with verbatim-extracted helpers (from cam-mnn, the newest lineage) + pure-core unit tests + CI loop lines + dead root `build.rs` deletion — zero consumers, green by construction (the AGENTS §4 discussion artifact; M1 = cam-mnn switch follows). 9 open questions flagged in the doc for the user's decision (name, scope, NDK policy, cc wiring, anw's finder, cam-hal-android adoption, dead-file deletion, CI commit shape). (6) stale doc comments citing moved modules as prose — CLOSED by C4 (`9949c8d9`, line-verified sweep incl. 6 more files beyond the original three). (7) stray git-tracked `cam-mnn/mnn_sys/mnn_convert_api.o` — `git rm` + gitignore. (8) MNN-era unified orchestration (D1 strip) reconstituted in cam-mnn only if/when a consumer exists. (9) `mnn_io_plan` + `upload_cache` move to cam-mnn once CI's `cargo test -p cam-mnn --lib` step re-anchors the baseline; narrow upload_cache's widened visibilities then. (10) CLI (§9.7) falls through post-cut — optional `cam-mnn` CLI feature or accept fallthrough (user decision).
  - **C3 LANDED 2026-12-21** (branch `agent-mnn-extract-c3`, 3 commits `7503476f` review-items + `5108e18f` the move + `d88ecbe1` gate-fixes; 154 files, +1319/−6225): the MNN tests/examples moved to `cam-mnn` — **39 tests** → `cam-mnn/tests/` (ungated, re-pointed `cam_isp::mnn_sys|mnn_converter|mnnengine` → `cam_mnn::sys|converter|engine`; the 6 MNN-driver downcast probes got `cam_mnn::register();` next to `cam_isp::init();`), **5 examples** → `cam-mnn/examples/` (`bench_mnn_gpu`, `dump_mnn_ops`, `runtime_params`, `test_mnn_crash` — default ENGINE `mnn_cpu`→`mnn_vulkan`, the old default never matched a registered factory — `probe_convert_eq`), **41 mnn-gated examples deleted** (D6) + 4 dead `tests/mnn/` copies (D7); **23 registry-only probes KEPT in cam-isp ungated** (MNN arms now dormant — skip/panic-unregistered; revival = the P2/P3 bulk phase); `bench_unified_argb`/`bench_e2e_pipeline` kept as non-MNN benches (stale `--features mnn` docs stripped); the `test_unified_pipeline_with_gpu_warp` vestige deleted (C2 follow-up 2 closed). **57 self-gating attrs removed — zero `cfg(feature = "mnn")` left in cam-isp + cam-mnn.** §9.5: the optional-dev-dep primary design is **dead** (cargo rejects `optional = true` on dev-dependencies — confirmed via `cargo metadata`); the pre-authorized fallback landed (`tests/common/` + `pipeline_test` + `probe_stats_reduce` copied to cam-mnn; cam-isp side cleaned). ci.yml fully reconciled: the permanent no-op `test_mnn_engine || true` step → a **blocking** `cargo test -p cam-mnn --tests --no-run` compile gate (the moved tests are device/ignored probes — running them on GPU-less runners would be false red); both with-MNN loops add cam-mnn; cam-isp's `mnn`-feature special-cases dropped everywhere. Gate: fmt, cam-isp rectifier **1029/0/5** (the deleted vestige was one of the 6 ignored), clippy ×2, **56** cam-isp test executables, cam-mnn check/clippy, **42** cam-mnn test executables, examples ×2 crates, cam-binder, YAML valid. **Gate-fixes (`d88ecbe1`):** the moved probes needed `env_logger` + `image` dev-deps (non-optional — added); `probe_ahb_input_ds` **deleted** (built on `mnn_ahb_allocate`/`mnn_ahb_release`/`mnn_tensor_memory_type` — FFI functions the AHB lifecycle refactor removed while the probe was self-gated dead code, so its rot was invisible; it never compiled in any gate; live AHB coverage stays with `test_fused_vulkan_real_ahb` + `test_ahb_rebind_glue`); the two AHB probes' `#[link(name = "android")]` externs (unresolvable at the API-24 NDK stub — AHardwareBuffer is API 26+ — and impossible on non-Android hosts; never linked anywhere before) → **runtime `dlopen`/`dlsym` wrappers** against the device's real `libandroid.so` (call sites unchanged); `runtime_params` old `mnn_sys::` paths + `probe_convert_eq` unused import. *Follow-ups (PENDING):* (1) plan §9.5 update (primary design rejected — quote in the commit) + the two synced `common/`+test-file pairs must stay in sync (divergence risk; durable fix = shared test-support crate — C2 follow-up 4 now has a second concrete consumer). (2) the 23 select-only probes' MNN arms are dormant (`--ignored` runs panic "engine not found") — revival = P2/P3 bulk phase; skip-with-reason guards interim. (3) clippy gate gap: the 42 moved cam-mnn test targets + 6 examples were never clippy-verified (`--lib`-only loops) — add `cargo clippy -p cam-mnn --all-targets -- -D warnings` to rust-lint-full once locally lint-cleaned (pre-existing lint debt in never-clippy'd files could turn CI red without a local gate). (4) `cam-rust/README.md` still advertises `--features mnn` — CLOSED by C4 (`9949c8d9`). (5) `test_mnn_crash` default ENGINE change — device-verify the example runs. (6) D8 dead scratch (`cam-rust/examples/`, `cam-rust/tests/mnn_diag/`) still references `mnn_converter` — unchanged per plan. (7) optional CI guard: diff-check the synced `common/` + P1/P4 file pairs across crates. (8) `probe_ahb_input_ds` removal — if the AHB-input-downscale probe's value is felt, revive it against the current AHB API (needs a test-side AHB allocation helper; the removed allocate/release FFI is gone for good).   - **C4 LANDED 2026-12-21 — THE CUT IS COMPLETE** (branch `agent-mnn-extract-c4`, landed `ff4c7480` — cherry-picked after a landing-time rebase dropped the rebased `cfde108e`; original branch commit `9949c8d9`; 34 files +209/−146, comments/docs-only — no behavior, no signatures): the stale-citation sweep (C2 follow-up 6 CLOSED: `mnn_io_plan.rs:2,14,73`, `runtime_config.rs:5`, `stats.rs:80-87` + the `chain_has_fused_op`/`MnnEngine::` prose in 6 more files + `folding.rs`/tract/engine-layout/dual/memfd citations, all line-verified against the moved tree); both READMEs rewritten for the post-cut reality (cam-rust: cam-mnn row, Quick Start, Test Coverage, Module Map; root README: the `--features mnn` commands + `probe_4k_perf` re-pointed to `-p cam-mnn` + the 1029 count); plan §9.5 RESOLVED block (primary design rejected, fallback landed), §9.2 move-table rows (upload_cache/mnn_io_plan STAYED + unified_pipeline strip-in-place), §9.9 cut-status table (C1-C4 commit map); AGENTS.md §2 (cam-mnn repo-layout entry) + §3 (doc-test commands with the cam-mnn exclude, the MNN integration commands → cam-mnn, the `ORT_SKIP_DOWNLOAD=1 cargo check -p cam-isp --lib --all-features` gate combo from the blocker-2 lesson, the coverage caveat's cam-mnn status, the single-test + "MNN engine stack and external libs" + "What tests need" sections); `build-test-libs.sh:198` comment; 15 living docs (ARCHITECTURE, ENGINE_COMMON_ANALYSIS, NEURAL_CONTROLLER_VS_PIPELINE, PLATFORM_ISOLATION, CONTROLLER_API, MNN_STATUS, BUILD_STATUS, README_BUILD_APK, SHIM_DEBUG_WORKFLOW, CROSS_DEVICE_TESTING, MULTI_FRONTEND_IPA_ARCHITECTURE, NEURAL_CONTROLLER, DUAL_GPU_ENGINE_PLAN, MODULARIZATION_PLAN M8→done); AGENTS.md §4:429 feature-flags line (parent fix at landing — post-cut feature list). Item 5 (ignored-test message) verified CLOSED by C3 (nothing remains). Gate: fmt, cam-isp rectifier **1029/0/5**, clippy, cam-mnn check, workspace doc-tests (the new AGENTS §3 canonical command, `--exclude cam-mnn`) all clean. *Follow-ups:* (1) doc-command sync batch — **CLOSED 2026-12-21** (`56b6f396`, 20 files +128/−66): the known 9 files (30 items) + 11 beyond-the-list files (18 items) synced to the post-cut reality; deleted-target blocks marked with C3/D6 notes; three phantom commands (`stress_unified_4k_to_4k`, `bench_heavy` — never committed in any branch's history) left + flagged; UNIFIED_BUILD's `mnn` prose verified still-valid (anw/cam-binder keep `mnn = ["dep:cam-mnn"]`). (2) pre-split `mnnengine.rs:NNNN` line-number citations in the analysis docs (the old single file split into 8+ before the move — per-citation tracing; low priority). (3) `cam-rust/README.md` module map stale beyond MNN (control/ reorg, test counts) — full rewrite is a separate doc task. (4) the class-7 ROADMAP entry (stdlib auto-detect / `cam-isp-cpp` proposal) is subsumed by the landed cut — update when convenient. (5) plan §9.5's engines.rs-citation bullet verified already satisfied (zero `mnnengine` citations in either crate's `engines.rs`).

- **PENDING — pre-prepare next-frame output/metadata buffers off the critical path (perf follow-up, 2026-12-21).** User idea: "the thread can prepare next frame metadata buffer for output decode to fill so it might offload the refill or clone buffer out of critical path". Apply to burn/tract hot path: pre-allocate/reuse per-frame output + metadata buffers (and any decode scratch) on a non-critical thread/stage so decode/fill does not alloc/clone/refill on the critical frame path. Confirm with profiling (bench `run upload + forward + decode` / frame phases) which alloc/refill is on-path before changing. *Dependencies:* bench critical-path measurement (AHB zero-copy benches in flight); relates to burn post/decode zero-copy and tract perf.

- **LANDED `3ab95ddb` 2026-12-22 - DirectVulkan AHB input/output wiring via a generic capability (ABI rev 5).** The worker used a concrete-type downcast (impossible for a dlopen'ed engine; TypeId is unstable across the .so boundary), so `uses_ahb` stayed false: no output AHB slot, the DV process arm was skipped and the AHB lease never reached the presenter. Now `IspEngine::as_ahb() -> Option<&dyn AhbEngine>` (mirroring burn's `as_gpu()`), DV implements `AhbEngine` (`output_handoff() == true`), and the worker consults no engine name. Also: camera AHB bound directly for AHB-native engines; output slot/binding and DV process arm run and hand the lease to the presenter; `AhbOutputSlot::begin_gpu_window` tags a fresh slot's initial mapping with the worker owner (latent bug); the pooled BLOB input slot is not allocated for AHB-native engines. Gate: fmt; anw/cam-isp/cam-vulkan clippy; anw 195/0/1; cam-isp 1050/0/5; cam-vulkan 41/0. Follow-ups: enable capture skip-CPU for DV after device verification; `AhbInputSlot` capacity is still keyed on the compile-time feature; input/output GPU-regulation fallbacks documented as hooks inside cam-vulkan's own session.
- **PENDING (scheduled maintenance) - cargo update and remove old crates (user directive 2026-12-22).** Run `cargo update` over the workspace and prune obsolete/stale crates (unused workspace members, dead dependencies, stale `[patch]` entries, and old vendored crates), then verify the full gate (fmt, per-crate clippy loop, tests, the MNN/Vulkan feature combos) and rebuild all shim libs. Do it after the in-flight AHB/ABI work lands (a lockfile/ABI churn now would invalidate running device builds). **Attempted 2026-12-22:** `cargo update` resolved (768 insertions / 504 deletions) but the build FAILED in cam-tract: it bumped `tract-wgpu` to 0.23.12, so the vendored patch (`vendor/tract-wgpu` 0.23.11, which carries the project's `set_queue_timing` addition) was no longer used (`patch was not used in the crate graph`), and pinning tract-wgpu back to 0.23.11 conflicts with the updated tract-core. Lockfile rolled back and cam-tract rebuilt green. Next attempt must either port the vendor patch to tract 0.23.12 or pin the whole tract family before updating the rest. *Dependencies:* cam-native-android AHB dlsym fix (in flight); DV AHB wiring LANDED `3ab95ddb`.
- **PENDING - cam-native-android AHB entry points still bind libandroid directly (2026-12-22).** After `5de74e50` (cam-vulkan resolves `AHardwareBuffer_getNativeHandle` via dlopen/dlsym), the deployed `libcam_vulkan.so` still has `U AHardwareBuffer_allocate`/`U AHardwareBuffer_release` from `cam-native-android/src/ahb.rs` (`#[link(name = "android")]`, satisfied by the API-24 stub at link time only when present). If a device run fails to dlopen on those, convert them to the same runtime dlsym pattern. *Dependencies:* `5de74e50`; verify on device first.
- **PENDING/IN PROGRESS - DirectVulkan input AHB image import fails; needs the GPU regulation fallback (device run 2026-12-22).** With input AHB enabled the frames reach DV but every one fails: `AHB input image unavailable: format=0 externalFormat=0 memoryTypeBits=0x18 formatFeatures=0x20000` - the Adreno driver cannot sample the camera AHB as a VkImage in its current format. This is exactly the input-regulation case the present-layer design describes: import the AHB as an external VkBuffer and repack on the DV device into a supported engine image (RAW16, exact, stride-aware), keeping direct import primary. User-specified ladder (2026-12-22): direct AHB image import -> the burn engine's GPU input staging method (begin_gpu_input / de-interleave) -> the present-layer style GPU pack into a compatible AHB/image -> CPU copy only as the last resort; each rung falls through on failure with a one-time log. Worktree `~/worktree/dv-input-regulate` (`agent-dv-input-regulate`). *Dependencies:* DV AHB wiring LANDED `3ab95ddb`; present-layer fallback architecture entry below.
- **IMPLEMENTED (worktree `agent-dv-downscale`, gate PENDING) - DV display extent + output-AHB lease (device run 2026-12-22).** With DirectVulkan + FUSED at 2592x1940 (orientation 270, rotate 3) the moving frame was visible but only the upper-left portion was shown, the stats lines said `last 2592x1940`, and the run ended with `FATAL [panic] output AHB slot leased twice` right after `TerminateWindow`. Root causes (doc `docs/isp/20261222-dv-display-extent-and-ahb-lease.md`): (1) EXTENT - DV declared and returned the CAPTURE extent while the fused shader's `isp_color` window expects the caller to declare the chain's rotated RGB display geometry; the chain log shows `rotate: mode 3 (1296x970 -> 970x1296)` and NO `post-CCM downscale:` line (the pipeline requested no tail downscale - the demosaic halving is the base geometry, not a missing stage, so `downscale: false` was correct). Fixed by `DisplayBlock::declared_extents` -> `DirectVulkanPlan::display_extent`/`output_extent` -> `DvIspParams.out_*` + the `IspFrame` extent + a new defaulted `AhbEngine::output_extent` so the worker sizes the AHB slot to the engine output before the first frame; the DV engine refuses a slot/out extent mismatch. No downscale stage was added. (2) LEASE - `wait_free` returns on `stop` without freeing the slot, but the worker's readiness closure returned `true` anyway, so `mark_busy` panicked while the presenter still held it; fixed with `AhbOutputSlot::wait_ready` (reports the real lease state after the wait), and `SlotLease::dropped` is now set on slot drop (audit defect #9). Hermetic tests added for the extent policy and the lease state. *Dependencies:* DV AHB wiring `3ab95ddb`; input ladder `f683d604` (untouched). Device gate remains (upright uncropped preview + clean shutdown).
- **PENDING - input-regulation ladder applicability across engines (analysis 2026-12-22, `.tmp/input-regulation-ladder-applicability.md`).** Burn does not need it (its input is a storage-buffer tensor; it already has the buffer-import + de-interleave rung with a CPU-lock fallback). MNN's mismatch is different (packed-int32 rejects the RAW16 AHB; only a CPU-staged BLOB alias rung exists) and the MNN Vulkan device is private to `libMNN_Vulkan`, so rungs 2/3 cannot be added inside it - only an anw-side orchestration variant (GPU repack into the BLOB slot). Tract is the real candidate: it has only the host-copy rung and rejects Device input; vendored `tract-wgpu` already ships `wrap_external_buffer`, but AHB import needs wgpu-hal/ash inside `libcam_tract.so` plus the Adreno device gate. Shareable across engines: only the policy (rung order/stickiness/predicates/logging), the exactness+scale contract (1.0 vs 65535) and the RAW16 extent/stride math - recommended home `cam-engine-common` (pure helper, no wgpu/ash; note the DV ladder is C++ and cannot consume it). *Dependencies:* DV ladder LANDED `f683d604`; tract B2b device gate.
- **PENDING - present-layer fallback architecture for Vulkan ICD discrepancies (user design 2026-12-22).** The normal path is the engine writing the display AHB directly (zero copy). The layer between engine output and display (the presenter / GPU pack) exists as a FALLBACK for older Vulkan ICDs whose requirements differ from our output tensor buffer / AHB shape - it must correct on the GPU (faster than a CPU modify) and ideally in the SAME Vulkan session so caches/buffers are shared. Do not rely on it for the normal case. The same reasoning applies to INPUT AHB: some ICDs do not support our import logic/shape, so add an equivalent GPU fallback that regulates the input AHB into a supported shape/AHB/buffer before the engine sees it. *Dependencies:* DV AHB input/output wiring (in flight); the cross-`.so` wgpu TypeId isolation rule (a fallback can share a session only within the same engine `.so`).
- **PENDING - DirectVulkan startup hang (device run 2026-12-22).** After the SONAME fix the DV engine registers and is selected (`direct_vulkan_a/b`, activity `engine direct_vulkan`), but startup stalls: the log stops ~97 ms after MNN buffer-pool init for ~16 s with no further lines, the screen stays empty, and logcat shows `ActivityTaskManager: Activity stop timeout for ... ShimActivity`; no signal/tombstone (an earlier run was separately killed by the low-memory killer during heavy builds). Investigate the pipeline-build path after engine selection (anw preview/worker, cam-vulkan init/shader compile, interaction with the wgpu presenter device). *Dependencies:* SONAME fix `df4cf259` landed; read-only audit `.tmp/direct-vulkan-startup-hang.md` (in flight).
- **LANDED `33a5c8ab` 2026-12-22 - cam-build-support resolves the cam-rust root at build-script runtime.** `repo_root()` used `env!("CARGO_MANIFEST_DIR")`, baked into the rlib at compile time; with the shared target across worktrees a reused rlib carried another (sometimes deleted) worktree's path and links failed with `-lsoftisp_vulkan` not found. It now reads `CARGO_MANIFEST_DIR` at runtime and walks ancestors for the cam-rust root (handles `cam-rust/<crate>` and the workspace `anw` dir; baked path only as fallback). Gate: fmt; cam-build-support 22/0; clippy; cam-vulkan consumer build.
- **LANDED `f1a25688` 2026-12-22 - persistent DirectVulkan pipeline cache + context timings.** The DV startup cost was ~990 s to first plan (4 context creations x 6 compute pipelines, no cache). Now a process-wide serialized `VkPipelineCache` blob is loaded once, each context handle is seeded from it, all six `vkCreateComputePipelines` pass it, and the blob is saved atomically (`direct-vulkan.bin` under the app cache dir or `/sdcard/download`, self-healing on rejection, best-effort). Per-step timings via `dv_context_timings` are logged as `direct Vulkan context create: instance=... device=... cache=... raw16=... ... total=...`. Gate: fmt; cam-vulkan clippy; cam-vulkan 41/0; SONAME `libcam_vulkan.so`. Follow-up: if compiles stay large with `cache=loaded`, the driver is not reusing it - inspect the per-step numbers (device/shader-module creation).
- **LANDED `77648e41` 2026-12-24 - DirectVulkan 4K->FHD offscreen bench.** `cam-rust/cam-vulkan/tests/test_direct_vulkan_bench_4k_to_fhd.rs`: 4K RAW16 AHB input (burn bench LCG), FHD RGBA8888 AHB output, LITE production chain, warm-up frame separated, short (~5 s) and long (~30 s, `#[ignore]`) variants, asserted output extent, AHB via the cam-native-android runtime resolver (no libandroid link, no shim). First measurement: warm-up 358 ms, **19 frames, 270.6 ms/frame (3.7 fps)** offscreen - the comparable DV baseline next to burn's ~318 ms zero-copy long. Gate: fmt; cam-vulkan clippy; bench passes.
- **DONE (analysis) 2026-12-23 - DV shader RWRW audit (`docs/isp/20261223-dv-shader-rw-audit.md`).** DirectVulkan already runs the whole FUSED display chain in ONE `isp_image_in.comp` dispatch (plus the stats branch): display is the terminal stage with rotate folded in, and there is no read-write-read-write ping-pong to remove. This is the read-once/write-once structure the Burn path is still working toward (DV: few big kernels; Burn: 290 small SPIR-V modules). *Dependencies:* none; informs the Burn fusion/tiling work.
- **LANDED `df4cf259` 2026-12-22 - engine cdylib SONAMEs for `libcam_vulkan` and `libcam_rectifier`.** Device run showed `no engine library libcam_vulkan.so (dlopen ... not found)` even though the shim had preloaded both from memfd: they were the only engine cdylibs without a SONAME, so the preloaded copy answered only its staging path and the by-name `dlopen` failed. Fixed with `-Wl,-soname,libcam_vulkan.so` in cam-vulkan/build.rs and a new cam-rectifier/build.rs (same pattern as cam-burn/tract/mnn/cpu).
- **LANDED `0fd2aa72` 2026-12-22 - configurable pipeline profile.** `SOFTISP_PROFILE` / `debug.softisp.profile` + `/sdcard/download/softisp-profile` marker (marker > env > prop > capability default); names FUSED/LITE/HEAVY/MED/PRO/UNIFIED/YUV (case-insensitive); engine-incompatible overrides (e.g. FUSED on tract) are skipped with a warning; resolved profile in the startup dump; unit tests. Gate: fmt, anw `--all-features --no-deps` clippy, anw lib 188/0/1. Follow-up LANDED `6c875abe`: FUSED is now the default profile for every engine (YUV when no RAW; tract demoted to LITE with a logged reason; matrix-tested).
- **PENDING (small experiment) — metadata/stats via a mapped persistent readback buffer (AHB optional) (user idea 2026-12-22).** `gpu_ms` telemetry LANDED `8aa87aa2` (forward replay bracketed with cubecl timestamp queries, `gpu_ms=` after `fwd_ms`, clean fallback without TIMESTAMP_QUERY; submit counter deferred to a ROADMAP follow-up). The metadata readback branch (`~/worktree/metadata-readback`, `618f7551`) is gated (cam-burn 89/0/1, wgpu 99/0/2) and bench A/B run 2026-12-22 (zero-copy short, `stats_persistent=0` first frame then 1): `stats_ms` 18.4 / 9.8 / 4.4 / 12.4 with `readback_bytes=384` - comparable to the master path's stats readback, no meaningful win. **CLOSED, not adopted** (the stats readback is sub-KB and already deferred; the worktree/branch are removed). Side observation from the new `gpu_ms`: GPU time is ~290-345 ms of a ~347 ms wall frame (~87% busy), reinforcing that the frame is GPU-queue-bound, not CPU-bound. An AHB is CPU-mappable, so the GPU can write the metadata/stats tensor straight into it and the controller reads the mapped bytes - no wgpu staging buffer and no per-frame readback copy. The completion fence is still required, but the existing deferred/stats-next-frame consume already hides it. The same win is available without AHB complexity via a persistent host-visible `MAP_READ` buffer + `map_async` instead of `into_data()` per frame. Measure against the current deferred ~472 B path before adopting (AHB only if a cross-process consumer ever needs it). *Dependencies:* burn forward study `docs/performance/20261222-burn-forward-cost-study.md`; burn-gpu-output LANDED `9ad00523`.
- **LANDED `109cbf17` 2026-12-22 - further Burn-IR optimization (opset-level).** New bit-exact fusions in `optimize.rs`: permute composition + identity permute, involution/idempotent unary chains (`Neg(Neg)`, `Not(Not)`, `Abs(Abs)`), single-element reduce collapse, `Mul(x,1)`/`Div(x,1)`. Deliberately NOT fused: float reassociation (moves a rounding point even if a tolerance test would hide it), cast chains/`Reshape(Transpose)` (not provably equivalent). isp.* grouped opsets: a reserved `softisp.batch_boundary` custom op, a `batch_ranges()` splitter and an interpreter skip arm are implemented and tested; real per-batch submission is deferred (Burn IR has no submit/group concept and cubecl-wgpu already batches, `tasks_max`=32). Whole-graph single shader is infeasible (WGSL has no device-wide barrier inside a dispatch; reductions/histograms, dynamic indexing, six outputs, rounding identity); realistic middle ground = per-connected-component fusion + `CUBECL_WGPU_MAX_TASKS` tuning (see `docs/performance/20261222-isp-opset-batching-and-single-shader-feasibility.md`). Gate: fmt; IR clippy; optimize 26/0; cam-burn runtime_graph 5/0/1 ON and 5/0/1 OFF (A/B).- **PENDING - further IR-IR optimizations from the 2026-12-23 inventory (`docs/performance/20261223-ir-ir-optimization-opportunities.md`).** Ranked: (1) scalar-operand ops - `lower.rs:262-291` rank-aligns every lower-rank binary operand with a real `Reshape` and the interpreter requires equal ranks, but Burn IR has `*Scalar`/`*Elem`/`PowfScalar` variants; dozens of single-element operands (histogram's 44 threshold comparisons, tone/saturation/LSC/calibration scalars), (LANDED `b156e65a`: single-element constant rhs now lowers to the scalar forms for Add/Sub/Mul/Div, comparisons, Equal, Pow, bitwise/shift, with the rank-align Reshape and its Init removed and interpreter arms added; runtime `[1]` graph inputs stay on the tensor path since Burn IR has no tensor->scalar op, and only rhs is scalarized); (2) `SumDims` for mask sums - the 16 histogram bins each do 2 `ReduceDim`s over `Cast`-of-comparison 0/1 masks where f32 summation is exact in any order (16 ops + dispatches); (3) `ClampMin`+`ClampMax` -> `Clamp` (interpreter lacks the arm; ~4 two-sided Clips); (4) initializer dedup by content (currently name-only, `context.rs:218-227`), multi-use reshape folding, constant binary folding (`Add(grid_x2, grid_y2)` in LSC); (5) `fuse_one_reduction` is dead in production (matches full-tensor `ReduceOpIr` but the lowering emits `*Dim`). Not applicable: expand/broadcast chains, split->concat, slice-of-slice, quantize pairs (the lowering implements none of those nodes). Scoping fact: the Burn runtime composes in Primitive mode (`runtime_graph.rs:1094`), so the 336->290 graph is the primitive chain, not the fused `isp.*` opset.
- **LANDED `0ddf3aa2` 2026-12-22 - Burn-IR optimization pass before runtime lowering.** `onnx-ir-burn-ir/src/optimize.rs` (`optimize_lowered`): DCE from pinned outputs (incl. unused inits), redundant-view removal (identity reshape, reshape chains, identical-cast CSE - same-dtype cast removal was proven UNSOUND: comparison ops carry the operand dtype while their value is Bool), clamp min/max consolidation, constant-reshape folding; statuses recomputed in evaluation order. `SOFTISP_BURN_IR_OPT` (default ON, marker `/sdcard/download/softisp-burn-ir-opt`) + per-build INFO op-count line. Gate: fmt; IR clippy; optimizer tests 12/0; cam-burn runtime_graph 5/0/1 ON, 5/0/1 OFF (A/B), 9/0/1 wgpu. Device-verified 2026-12-22: `Burn IR optimization: 336 -> 290 ops (redundant=41, folded=5)`, dispatches 336 -> 290, burn pipeline built in 829 ms (FUSED, 2592x1940); steady frame ~536-559 ms.- **PENDING - GPU-busy vs CPU-wait verdict and the `gpu_ms` measurement (study `docs/performance/20261222-gpu-busy-vs-cpu-wait.md`, 2026-12-22).** Verdict: GPU-queue-bound and CPU-blocked, but NOT GPU-compute-limited. Of a ~536 ms frame: ~45 ms CPU compute (8%), ~460 ms CPU blocked in GPU-completion waits (86%), ~31 ms capture/present. Every blocking call after the stats spawn is a GPU wait (cubecl `SubmissionLoad::regulate`/write-flush in fwd, `Stream::sync`, the unscoped pack `wait_indefinitely`, pack-map, drain probe, GPU-input fill, wgpu_pack/present). An 80-byte rectifier readback taking 279-635 ms vs ~4.5 ms empty-queue proves a queue hundreds of ms deep; GPU-busy is bounded only to 12-75% and the fwd spread of 6-14x on identical work is queueing. The ArcSoft counterexample: our ~35-40 ms/MP vs ~4 ms/MP for a real-time camera stack - the hardware has headroom; we saturate the queue with 290 tiny dispatches, 4-6 sync round trips, per-frame host readbacks and two workers on one queue. Top 3: (1) fuse into fewer, fatter kernels; (2) one submission-scoped sync per frame, pack wait off the worker/fence-based, rect+stats off the shared queue; (3) land the `gpu_ms` measurement first (cubecl-wgpu `profile_start/profile_end` with TIMESTAMP_QUERY exist), then warm-up, staging reuse, engine-B stats skip, output AHB ring. *Dependencies:* hot-path split and forward studies.
- **LANDED `d8e5cac7` 2026-12-22 - burn no-stats FUSED kind (stats-free profile now runnable).** `PipelineKind::FusedNoStats` accepts the FUSED display chain without aux blocks (RGB at output index 0, no stats outputs, `FrameOnly` decode skips the stats readback; runtime-graph stats fields are `Option`). Offscreen 4K bench A/B (10 frames each, zero-copy AHB in/out): FUSED **358.9 ms/frame** vs FUSED_NO_STATS **296.7 ms/frame** (~17% faster); the phase split flips (forward 343 vs 34 + decode 5 vs 61) because the pack drain lands in whichever phase waits, the total is the reliable number. The `vignetting_lsc/gain_map ... has no default` warning was log-level bookkeeping only: FUSED leaves it unbound too; it is a dead declaration in Primitive mode (the live input is `strength`), and the second loop now logs debug on the runtime-graph path. Gate: fmt; cam-burn clippy; cam-burn lib 90/0/1. Stats-only `STATS` is now accepted on Burn (`PipelineKind::StatsOnly`, LANDED `dcea8d8d` 2026-12-23: stats tensor outputs, `rgb_output_index() == None`, stats-only decode contract with empty 0x0 `IspFrame.data`, profile policy accepts STATS; gate fmt, cam-burn clippy, default 94/0/1, wgpu 104/0/2, anw clippy). Follow-up: the app policy still refuses `FUSED_NO_STATS` although Burn has a kind for it.
- **LANDED `518551a1` 2026-12-23 - DV output AHB ring + input-stage instrumentation (analysis `docs/isp/20261222-dv-input-stage-cost.md`).** The ~305 ms `input_stage` was the worker blocking in `AhbOutputSlot::wait_ready()` on the compositor-held lease; now DV uses a 3-slot output AHB ring (MNN/Burn keep one stable slot), picked round-robin from free slots, blocking only when all are busy, with the lease invariant preserved (one holder per slot, lease travels in `Done.ahb`, cleared by the compositor callback). Input-stage sub-brackets (`params`/`wait_ready`/`begin_gpu_window`) are logged at info every 100th frame, the DV regulation-rung logs now go through a `softisp_dv_log` C-ABI bridge into the Rust logger (they were `fprintf(stderr)`, invisible), per-rung timing was added, and a bounded negative cache (16) keyed by (AHB ptr, extent, error) stops retrying a failed direct import every frame. Gate: fmt; anw clippy + 203/0/1; cam-vulkan clippy + 50/0. Device run 2026-12-23 confirmed `input_stage` 305 -> 0.0 ms (`input-stage frame=0 total=0.0 params=0.0 wait_ready=0.0 begin_gpu_window=0.0`) and the rung lines are now visible. Frame ~594-603 ms (capture ~40, inference ~555). Remaining input cost: rung 2/3 (AHB buffer import) fail - `AHB import failed: req=10056960 ahb=10059776 types=0x18` - so the input uses rung 4 (CPU copy + R16_UNORM upload, 12-227 ms) and the ISP dispatch+fence is ~305 ms of GPU work. Follow-up IMPLEMENTED `60b742d0` (2026-12-23): root cause was the dedicated AHB allocation using `max(requirement, AHB allocationSize)` (10,059,776) while the RAW16 buffer needs 10,056,960 - burn imports the SAME AHB successfully with exactly `requirements.size` and `DEVICE_LOCAL`-preferred memory. The import now tries `req.size` first (burn's recipe) with the old max as fallback, orders `DEVICE_LOCAL` memory first, logs `AHB imported as buffer size=... type=... (req=... ahb=...)` on success and appends `last=<VkResult>` on failure; ladder and CPU-copy last resort untouched. Ruled out: usage flags (gralloc rejects `GPU_DATA_BUFFER` for non-BLOB RAW16), direct image import (no sampled format), dma-buf fd (`VK_EXT_external_memory_dma_buf` absent). Gate: fmt; cam-vulkan clippy; 53/0; 0 `U AHardwareBuffer`. Device gate pending (expect rung 2, no `regulation rung 2 failed`). Device run showed `last=5` (VK_ERROR_MEMORY_ALLOCATION_FAILED) with `types=0x18`; follow-up `44ff4f96` mirrors wgpu's exact recipe (last DEVICE_LOCAL candidate, no allocate-flags struct), logs the chosen type index + decoded flags, and its probe shows types 3/4 are both DEVICE_LOCAL on the Adreno (type 4 also HOST_VISIBLE|COHERENT) - so it is the allocation that is refused, not a missing type. Gate: fmt; cam-vulkan clippy; 56/0. Note: the softisp loader may select a Turnip ICD, so the memory table can differ from the vendor driver. **ICD experiment 2026-12-23:** with the turnip/freedreno wrappers renamed aside the vendor Adreno driver was loaded (`AdrenoVK-0: Driver Path /vendor/lib64/hw/vulkan.adreno.so`) and the import STILL failed identically (`types=0x18 [4:DEVICE_LOCAL|HOST_VISIBLE|HOST_COHERENT 3:DEVICE_LOCAL] last=5`), so the ICD is not the cause. The remaining suspect is the AHB's usage flags (the camera reader requests CPU_READ_OFTEN|GPU_SAMPLED_IMAGE; buffer import needs GPU_DATA_BUFFER, which gralloc rejects for non-BLOB RAW16) - i.e. the camera AHB cannot be imported as a VkBuffer on this stack, and the CPU-copy rung stands until the capture path offers a GPU-buffer-capable AHB.- **LANDED `dbccb9b0` 2026-12-22 - DV output slot extent + padded AHB stride.** The 970x1296 AHB is gralloc row-aligned to 1280 px (5120 B stride) on this Adreno; the C++ extent guard wrongly required exact width equality, so every frame was rejected (`output AHB is 1280x1296 but the display writes 970x1296`). The guard now rejects only writes wider/taller than the allocation. Exposed and fixed a second bug: the CPU-blit presenter walked the AHB as tightly packed rows (shear on a padded stride) - `AhbView` carries `row_stride`, and the presenter blits rows by stride while still aspect-fitting to the surface. Gate: fmt; cam-vulkan clippy + 50/0; anw clippy + 200/0/1. Follow-ups: the stats line still summarizes the tight view over padded rows (diagnostic only); device-verify the `ahb_display` present path and the wgpu texture import with a padded AHB; on-screen gate (upright preview, clean shutdown) remains user-owned.
- **PENDING - fuse downscale+rotate (and rotate into display) - analysis verdict (2026-12-22, `docs/isp/20261222-downscale-rotate-fusion.md`).** The premise needs correcting: the dim resize is static metadata and costs nothing; the real saving is one full-frame tensor write+read and one dispatch per eliminated stage. DirectVulkan already fuses the whole tail (demosaic + optional downscale + rotate + display) into one dispatch; burn has no tail downscale and replays rotate on the host; MNN is the only engine paying for Transpose+Gather as separate passes. Fusion is exact if done as COMPOSITION (permute the destination index, keep the downscale math untouched) - bit-identical regardless of kernel/factor; reordering the resample into the rotated frame generally does NOT commute. Chain order is downscale-then-rotate, so the removed intermediate is the small tensor (3.6 MiB at 648x485); fusing rotate into display saves far more (57.6 MiB at 1296x970 mode 3) than fusing downscale+rotate (14.4 MiB). Risks: mode-3 flip on the post-transpose extent, the load-bearing extent contract (`49740bad`), Burn `detect_kind` strips rotate-reporting blocks, MNN probes read `RotateBlock/frame`, transposed-gather coalescing. Worth doing only for the MNN-side shader work (fold rotate into the display pack first, optionally an orientation field on `isp.downscale`); a cam-isp-only fused block saves nothing.
- **PENDING - burn hot-path split (study `docs/performance/20261222-hot-path-split-study.md`, 2026-12-22).** CPU side of a frame is now small (upload 16-27 ms + replay floor ~22 ms + pack ~2 ms); the rest is GPU execution or queue wait. `decode` ~180 ms is a near-constant full-device `poll(wait_indefinitely)` in the AHB pack that mostly waits for the peer worker's forward (invisible as `display_ms=0`); the two workers share one wgpu queue and the wait is conserved (this run wait 14 753 = rect 9 607 (65%) + drain 4 875 (33%) + display 270; corr(wait,rect)=0.69). Ranked moves: (1) GPU input handoff on the real camera (implemented; `gpu_input=0` only because the fake path has no AHB); (2) split the pack poll - scoped `Wait{submission_index}` first, then a waiter thread, then an exported acquire fence; (3) rectifier - stride knob, then run the MLP on the CPU backend off the shared queue; (4) ring the output AHB slots + deepen the presenter (9/87 frames fell back to the 5 MB host decode on a presenter lease); (5) cut GPU work (fusion/stats pruning) - the only lever lowering the wait floor; (6) batch param uploads (~26 writes/frame/stream trip cubecl's 64-write full Wait); (7) staging-mapping reuse, engine-B stats skip, u16 staging, warm-up default, `CUBECL_WGPU_MAX_TASKS`/`MAX_TOTAL_TASKS` tuning. *Dependencies:* zero-copy output, Burn-IR optimizer and memoized uploads are landed.
- **LANDED `ec5948b1` 2026-12-23 - enable burn-wgpu fusion.** `cam-burn/Cargo.toml` takes `burn-wgpu` with `["vulkan", "fusion"]` (wgpu feature only; NOT `burn/fusion`, which drags in `burn-remote`). `wgpu_output.rs` resolves the deferred `FusionTensor` through the fusion client (clone the cheap client handle) before reading the wgpu buffer - same materialization as `into_data()` without the host copy. Elementwise chains (BLC/WB/CCM/tone/display) can now fuse into fewer kernels, which is what makes the tiled prototype's "tile + fuse" target reachable. Gate: fmt; cam-burn wgpu clippy; wgpu lib 119/0/2. Follow-ups: the telemetry `dispatches` counter is only the lowered-op count (an upper bound - fusion kernel counts need the vendored cubecl counter, telemetry design Option A), and the fusion display-layout assumption needs a device check. Tiled A/B with fusion (long zero-copy bench): pre-fusion 336.5 (tile off) / 336.6 (tile 128) -> fusion 330.0 / **322.1** ms/frame. Fusion roughly halves the attributed forward (51 -> 25 ms) but the decode/pack wait grows (10 -> 29 ms) as the drain moves into it; the wall improves only ~2-4%, and the bulk remains unattributed GPU/queue time.
- **PENDING - cut the remaining RWRW hotspots in the FUSED chain (inventory 2026-12-23, `docs/isp/20261223-isp-block-opset-inventory.md`).** In FUSED (opset 2, FuseStages::ALL) the only real ping-pong left is `SaturationBlock` (saturation.rs:121-209): 16 full-size tensors (~120.8 MB written per frame at 1296x970) for a per-pixel computation that fits in registers - rewrite as 1 read + 1 write. The two `aux_hook_*` tap `Identity` copies (35.2 MB) can be aliased instead of emitted. Everything else in FUSED is already single-dispatch; primitive profiles still ping-pong in ColorSpaceBlock (45 nodes), BilateralBlock (~11), ToneBlock (5), AutoContrastBlock (<=5) and the head (4). Segment granularity for TilePlan: a maximal halo-local shape-preserving run between barriers - FUSED gives `LSC->DemosaicCcm->Tone->EE` (halo 1) and `Saturation->Display` (halo 0); reductions stay full-frame, `Rotate` tiles 1:1. Ranked by DRAM traffic: saturation rewrite, aux identity aliasing, then the primitive-profile ping-pongs.
- **LANDED `1e6a1961` 2026-12-24 - deferred image-path display pack wait.** The pack is SUBMITTED but not waited inline: `DisplayPack::pack_submit` returns the `wgpu::SubmissionIndex` (upstream `dfabcb08`'s A1b split made submit/wait separate), `GpuOutput` records each unwaited pack (`PendingPack`: source-tensor keep-alive + submission) and the wait happens where the pixels are consumed — a backpressure valve inside `write_display` (waits the oldest at `MAX_PENDING = 2`), the consumer's `DisplayCompletion` handle, `IspEngine::flush_pending_display` (defaulted no-op; on `IspEngine` so it crosses the `dlopen` vtable `anw` loads engines through), and `GpuOutput::drop`. New `pack_wait_ms` telemetry column (appended after `decode_stage_buffer_ms`; `note_pack_wait` takes the engine tag because the wait may run off the engine's telemetry scope). Result (zero-copy LITE long, `SOFTISP_VK_TIMING=1`): wall **323.3 → 258.1 ms/frame** (−20%, best zero-copy yet; stage branch topped at 293.2), `decode` **207.5 → 42.5 ms**, `decode_image_ms` ~200 → 19–48, `pack_wait_ms ≈ 0.05–0.09` (valve ≈ free — the prior pack completes during the next frame's forward), `wait_ms`/`drain_ms` ~243 → ~0. ANW flushes synchronously before the AHB travels on (both the ring path and the legacy path), so the production total is unchanged until the presenter waits the handle. Gate: fmt; cam-isp + cam-burn (lib+tests, wgpu) + anw clippy `-D warnings`; cam-burn wgpu lib 157/0/2; short bench 2/0/2. Details: `docs/performance/20261224-burn-decode-pack-analysis.md` §5.
- **PENDING: shrink the residual `decode` (image branch ~40 ms — it is the flush, NOT the reshape).** Attributed (`be458fe2` sub-phase columns, zero-copy LITE long): `decode_image_reshape_ms` = **0.14–0.19** (the `[3*H,W]`+`[1,3,H,W]` reshape is a **zero-copy view** — the display tensor's layout is already canonical, so the earlier "reshape copy" hypothesis is WRONG), `decode_image_flush_ms` = **32.8–47.8** (the `wgpu_tensor_buffer` `resolve_tensor_float` + `cube.client.flush()` — the whole residual), `decode_image_submit_ms` = 2.2–5.7, `pack_wait_ms` ≈ 0.05. The runtime graph is lazy (`program.run` does not flush), so decode's `wgpu_tensor_buffer` is the FIRST submit/resolve of the fused graph — that ~20 ms CPU resolve + ~10–30 ms submit (spread = queue backpressure) is the cost. Attack: fewer/faster graph ops (fusion/tiling reduces both resolve and submit), or submit/resolve the display tensor earlier so the cost overlaps the async rectifier/stats reader. **Dependencies:** none. **NOTE — the flush is only ~16% of the wall:** the same run shows wall 254 ms vs `run` phases ~56 ms (predict 0.1, stats 0, tuned 0.7), i.e. **~200 ms/frame is inside `process()` outside every measured phase** — the known unattributed GPU/queue wait (the real bottleneck; see the 263 ms note in the perf history). Attributing/reducing THAT is the higher-value, harder task; shrinking the 40 ms flush alone moves the wall ≤16%. Owner: main lane gates, subagent implements.
- **PENDING: presenter-side `DisplayCompletion` wait for true ANW overlap.** The deferred pack's win is not yet realized in ANW: the worker flushes synchronously before the AHB travels on, so the pack wait still blocks the worker. **UPDATE 2027-01-01 (W3 `4944805e`):** the dead `GpuEngine::display_completion`/`DisplayCompletion` handle was RETIRED (no anw consumer; it obscured the bounded-wait contract) — this item must re-introduce the completion handle in its own shape (bounded, crossing the dlopen boundary via `IspEngine`'s reconstructed vtable or a C-ABI export via `cam-burn`'s `ffi.rs`) so the presenter waits it at its acquire point while the worker proceeds to the next frame — restoring the A1c ring overlap the synchronous flush currently serializes. The wait it carries must respect the W3 bound (500 ms, keep-on-timeout). **Dependencies:** builds on the landed deferral (`1e6a1961`) + W3's bounded-wait lifecycle; needs a device A/B to confirm the overlap. Owner: main lane gates, subagent implements.
- **LANDED `bc254287` 2026-12-24 - decode sub-phase telemetry + bench image-path binding.** Attribution of the remaining `decode` ≈30 ms/frame on the zero-copy long bench: `pack_ms=0 display_ms=0 readback_bytes=384 gpu_display=1`, so the cost is NOT pixel work — new columns (`decode_image_ms`, `decode_stage_ms`, `decode_stage_reshape_ms`, `decode_stage_buffer_ms`, `decode_host_ms`, `decode_host_write_ms`, appended after `engine=`) showed it all lands in `stage_gpu_display` (reshape/materialize ~25 ms + flush ~3-7 ms of `fwd_ms`), with the image path early-returning because the bench's output `AhbBinding` lacked extent/byte capacity (AHB image-format stride is *pixels*, so `len` had to be `stride*height*4`, mirroring `PresentSlot::binding()`); the bench now prints per-frame `branch={image|stage|host}` + a summary. Also cleared the pre-existing `clippy --tests` lints the `--lib` CI loop never sees (deprecated `Device::ndarray` via a commented `cpu_device()` helper, single-element/range loops, `&vec!`, pointer cast). Gate: fmt; clippy lib+tests (wgpu); wgpu lib 156/0/2; short bench branch test 2/0/2. Open: with extent set, the ~30 ms may move into `decode_image_ms` (image path does its own reshape+flush+scoped poll) — see `docs/performance/20261224-burn-decode-pack-analysis.md` §5.
- **LANDED `156b9d4f` 2026-12-24 - display-last enforcement, packed-word decode skip, GPU stride.** (1) `ensure_display_last` runs after `push_display` in `build_blocks` (reorders or appends the display stage) and a test pins that every profile's main chain ends with it (STATS/WHOLE documented exceptions; aux stats stays a separate branch). (2) The runtime display output is now `DisplayBlock/frame`, composed as the primitive `PackedRgb` word `[1,1,H,W]` INT32 via `PipelineKind::runtime_outputs()`; decode takes `Option<DisplayOutput>` (`Planes` -> `decode_rgb`, `Words` -> `decode_packed_words` with readback, optional rotate and rows at the destination pitch), so the CPU pack is skipped for display-ready words (generated-model contracts unchanged via `outputs()`). (3) The weighted pack is 8 ops (4 after quantize) instead of 16, with no slice/layout copies, pinned byte-identical against the bitwise pack. (4) `output_stride` is a validated DisplayBlock parameter (pixels, 0 = width, narrower rejected) applied at the consumer write / native AHB pitch - not by padding inside the graph (`Pad` is not lowered, and a padded tensor would lose the visible width). (5) New `pack_ms` telemetry. Gate: fmt; cam-isp clippy + 1032/0/5; cam-burn clippy, default 118/0/1, wgpu 128/0/2. Follow-ups: the hidden `SubmissionLoad::regulate` 512-task poll; the AHB pack shaders could accept a packed-word source.
- **LANDED `a3ec3715` 2026-12-24 - tile alignment + stride-aware layout.** `TileAlignment`/`SegmentAlignment` (SCALAR default, BAYER for even CFA quads, vector lanes, cache-line origins by pixel bytes), `TileConfig::with_alignment`, grid `step/remainder/respects_remainder`, and `TilePlanBuilder::alignment` (drops the tiled arm when the ragged remainder fails the segment). Plus `PlaneStride`/`TileLayout`: independent source pitch (padded or tight) and aligned local pitch, row addressing with halo, span sizing and (x,y)->source/tile mapping, with a `PlaneLayout::tile_layout` Burn adapter. Gate: fmt; cam-engine-common tiling 20/0; cam-burn tiling 15/0. Follow-ups: no production segment declares BAYER/vector yet, and `TileLayout` is not wired into the real staging path.
- **LANDED `ef8991af` 2026-12-23 - tile-based Burn execution prototype (design `docs/performance/20261223-burn-tiled-execution-design.md`).** `cam-burn/src/pipeline/tiling.rs`: halo-aware `TileGrid`/`TileRect`, stride-aware `PlaneLayout` (padded vs tight pitch, tile span/live bytes, cache-line alignment), `SOFTISP_BURN_TILE=WxH` parser, exact tile/stitch executor for shape-preserving halo-local segments, wired into the display pack via `map_pointwise` (default OFF = full-frame path). Hermetic tests cover extents, halos, last partial tile, padded vs tight stride and parameter freshness. **Verdict:** tiling alone cannot win on this stack (burn-wgpu `fusion` is not enabled, so one lowered op = one cubecl kernel and tiling multiplies dispatches at ~0.08 ms CPU each); it pays only as **tile + fuse** (one fused dispatch per tile keeps the n-1 intermediates cache-resident); reductions/stats must NOT be tiled (float accumulation order breaks bit-identity); the camera row stride is already stripped once per frame on the burn input path, so tiles read a tight pitch today; `gpu_ms` is 291-302 ms of the 330 ms frame, i.e. the wall is GPU execution, so tiling can only cut DRAM traffic. **Perf A/B (long zero-copy bench): off 336.5 ms/frame vs on 128x128 336.6 ms/frame - neutral, as predicted.** Next lever: enable burn-wgpu fusion so a tile segment is one dispatch. Gate: fmt; cam-burn wgpu clippy; default 109/0/1; wgpu 119/0/2.- **LANDED `73b4c68d` 2026-12-23 - burn hot-path optimizations (5 commits).** (1) scoped waits for the remaining per-frame polls (anw display pack, wgpu input fills, diagnostic readback) on their own SubmissionIndex; (2) `warm_up` now defaults ON for both engines (opt out `SOFTISP_BURN_WARM_UP=0`), removing the 763 ms frame-0 spike; (3) frame staging reused via `cam-types::SharedMmapVec` (refill in place only when solely owned; shape-change/in-flight fallback), removing the per-frame 20 MB mmap+zero-fill; (4) u16 staging documented as skipped (the 20 MB is inherent to the `[1,2,H,W/2]` i32 split head - halving it is a graph change); (5) engine-B stats readback skipped (`cat` + reader thread), controller unchanged. Gate: cam-types 77/0; cam-burn clippy, 97/0/1 default, 107/0/2 wgpu; anw clippy, 199/0/1. Follow-ups: warm-up default doc, engine-B black-output trap lost its stats input, packed-head `gpu_split` idea if 20 MB is revisited. Device/bench A/B still needed for the measured deltas.
- **PENDING — burn perf: `rect_ms` 106-166 ms and the forward time are the next targets (user follow-up 2026-12-22).** Device runs of the landed zero-copy build show `burn_wgpu timing` `rect_ms` 106-166 ms (rectifier thread) and `fwd_ms` 32-527 ms (high variance) with ~510-540 ms per frame; the display readback is gone, so these phases now dominate. Profile the rectifier and forward phases, cut dispatches/waits, and re-measure with the `softisp-vk-timing` marker. Study `docs/performance/20261222-burn-forward-cost-study.md` (2026-12-22): forward is just the `RuntimeSession::run` replay wall (336 dispatches/frame, identical shapes) and is dominated by shared-queue back-pressure, not CPU interpreter work (wait_ms correlates 0.96 with rect_ms; the 20-float rectifier readback alone waits 90-320 ms); the pack's `poll(wait_indefinitely)` hides the drain (fwd/drain correlate -0.64). Upload is 20,115,232 B/frame, of which 20,113,920 B is the i32-staged frame (2x RAW16) and only ~1.3 kB is ISP params. Ranked candidates: cut/fuse dispatches (biggest, highest risk); enable the existing GPU input handoff (removes the 20 MB staging + de-interleave); u16 staging; take the pack's full device wait off the path; call `warm_up` (absent this run -> 763 ms frame-0 spike); rectifier stride knob; host-churn and `CUBECL_WGPU_MAX_TASKS` tuning. *Dependencies:* burn-gpu-output LANDED `9ad00523`.
- **PENDING — tract engine input AHB zero-copy (user request 2026-12-22).** Apply the input-side optimization to tract as well: it currently rejects Device-backed input (B2b stub) and host-copies frames. The vendored `tract-wgpu` already ships `wrap_external_buffer`/`wrap_external_tensor`, but AHB import needs wgpu-hal/ash inside `libcam_tract.so` and the Adreno device gate applies (cross-.so TypeId isolation means tract must import on its own device). Reference: burn input path (`anw/src/wgpu_input.rs` + `begin_gpu_input`), DV regulation ladder (`docs/isp/20261222-dv-input-regulation-ladder.md`), applicability study `.tmp/input-regulation-ladder-applicability.md`. Worktree `~/worktree/tract-input-ahb` (`agent-tract-input-ahb`). **Investigation 2026-12-22 (`8ddf6f45`, doc `docs/isp/20261223-tract-input-device-arm.md`):** not implementable with the vendored API alone - `tract-wgpu::wrap_external_tensor` wraps an existing `wgpu::Buffer`, but creating that buffer from the camera AHB/dma-buf needs raw Vulkan (`ash`) on tract's own device, and cam-tract has no `wgpu`/`wgpu-hal`/`ash` dependency (tract-wgpu doesn't re-export wgpu; anw's import is `pub(crate)` in another `.so` and cross-`.so` `as_hal` TypeIds never match). Feasible later: wgpu re-exports hal, the wgpu Vulkan backend enables `VK_KHR_external_memory_fd` + `VK_EXT_external_memory_dma_buf`, `create_buffer_from_hal` exists (anw uses it), but wgpu-hal has no buffer dma-buf import, so `ash` is required. Landed in the branch: `device_input_spec` (only Verbatim/I32 and Planar/I16 can bind with no host transform), `device_input_extent` (strided extent, last row never clipped), the rung policy (`DeviceInputCaps`/`DeviceInputRung`/`select_device_input_rung`: import-direct -> import-repack -> host-copy -> reject) and hermetic tests; the Device arm now rejects with a named blocker instead of a bare B2b stub. Follow-ups: add `wgpu`/`ash` and implement the dma-buf buffer import, then bind via `wrap_external_tensor` (device-gated); wait `io.acquire` before any GPU read (shared correctness gap with MNN/Burn). **LANDED `aea88b40` 2026-12-23** (branch gate: fmt, cam-tract clippy, cam-tract lib 42/0; two verification fixes: the device-arm diagnostic format string and `width.is_multiple_of(2)`). The Device arm still rejects with the named blocker - the actual import needs the dependency addition above. *Dependencies:* tract output handoff entry below; Adreno device gate.
- **PENDING — tract engine: ready-to-use AHB/GPU display output for presenter zero-copy (follow burn-gpu-output pattern).** User request (2026-12-21): presenter needs a ready-to-use AHB from engine for zero-copy; burn-gpu-output implements this for burn, tract likely shares the same wgpu-side mechanism. Current tract path decodes to host `FrameBytes` (`frame_from_output()` alloc/copy) and has no `gpu_display`/`take_gpu_display`/`output_ahb` presenter-handoff path (`process_with_io` consumes input only). Implement equivalent engine-owned AHB/GPU display output handoff for tract (same presenter contract as burn-gpu-output), reusing shared wgpu/AHB import code where possible. *Dependencies:* burn-gpu-output landing/contract (`agent-burn-gpu-output`, device gate user-owned) should define the presenter-facing contract first; then tract can mirror it.

- **PENDING — unit tests for the burn zero-copy GPU output path (pure parts).** The engine-side zero-copy write has no dedicated unit tests today: coverage is only the zero-copy bench (`cam-rust/cam-burn/tests/bench_4k_to_fhd.rs` asserts `take_gpu_display().is_some()`/handoff counts per frame); `cam-burn/src/ahb_image.rs` and `wgpu_output.rs` have none, and the branch adds no test functions to `anw/src/wgpu_present.rs`/`wgpu_ahb.rs`. The real AHB→wgpu texture import/render is device-gated (actual AHardwareBuffer + Vulkan import) and cannot run hermetically. Add hermetic unit tests for the pure pieces: `AhbBinding::with_extent`/extent math, pack byte math (`bgra_word`, planar indexing, `narrow_0_255`, `unit_to_byte`, rgba flag), and `PresentFrame` geometry/stride selection. *Dependencies:* burn-gpu-output (`agent-burn-gpu-output`) code must be landed/available (its worktree is under the user-owned device gate); do not edit its worktree while an android build is consuming those crates.

- **LANDED 2026-12-21 — fake-camera generator matches pipeline geometry (`628faf2e`).** The fixed 1920x1080 default caused a device abort on a burn Mul: Lhs [1,4,540,960] vs Rhs [1,1,970,1296] (pipeline built at 2592x1940) → `Rust cannot catch foreign exceptions, aborting`. `PipelineConfig.input_geometry` now carries the built pipeline extent (set in `anw/src/app/preview.rs` from the same `pipeline_width/height` the graph uses, preserved across `ensure_camera` reopen); `capture_one()` resolves the fake size from it (pure helper `resolve_fake_size` + 3 unit tests). `SOFTISP_FAKE_CAMERA=WxH` is honored only when it equals the pipeline geometry (otherwise geometry wins + one-shot warning); explicit WxH still applies when geometry is unknown; 1920x1080 remains the last-resort default. Gate: `cargo fmt --all -- --check`; `cargo test -p softisp-anw --lib` 162/0/1; `cargo clippy -p softisp-anw --all-features --no-deps -- -D warnings` clean. Note: `clippy --all-targets` still trips on pre-existing cam-ipa lints (not anw). *Dependencies:* none; unblocks the burn-gpu-output device test with the generator enabled.
- **PENDING — dedupe ONNX-startup/graph-build logic across mnn/tract/burn into `cam-engine-common` (refactor follow-up, 2026-12-21).** User note: "mnn/tract/burn engine are all from onnx as startup logic point, so they are sharing many logic. should move out to cam-engine-common?" Audit the duplicated startup/build-from-ONNX logic (datum/type mapping, graph input/output binding, common param wiring, head/block selection helpers) across `cam-rust/cam-mnn`, `cam-rust/cam-tract`, `cam-rust/cam-burn` (and cam-isp glue) and move only the truly shared, backend-agnostic pieces into `cam-engine-common`; keep backend-specific execution behind each engine. *Dependencies:* none known yet; do after confirming no active branch owns the same files (mnn/tract/burn move touches hot areas).
- **PENDING — burn post (decode) is the long phase — zero-copy it (user todo 2026-12-21, after the offscreen bench).** The offscreen bench (now `cam-rust/cam-burn/tests/bench_4k_to_fhd.rs` — the example was superseded by the test per the user's variant directive; LITE profile chain at sensor dims + aux blocks, head `isp_unpack32_blc` — the required unpack32* head, 3840×2160 INT16 → 1920×1080, debug build) measured the HOST path first: wall ~495 ms/frame (2.0 fps); **PRE (run upload) ~7-10 ms** (stable, 16.6 MB 4K RAW16); **INFER (run forward) ~195-345 ms** (first frame 571 = kernel compile); **POST (run decode) ~150-480 ms — the long, jumpy phase**; controller predict ~24 ms + rectifier thread 10-21 ms; stats deferred. The post cost is the HOST path: `gpu_display=0` in every bench frame → a **24.9 MB FHD f32 display readback** (`readback_bytes=24883584` — the telemetry line's byte counts match the geometry exactly) + host-side format conversion, both debug-inflated. **The test now exercises the ZERO-COPY path** (user directive: RGBA8888 output is fine): real RGBA8888 FHD AHB (runtime-dlopen'd `AHardwareBuffer_allocate`/`describe`/`release`) + `output_ahb` + `PackedRgb` → the engine stages the display tensor as a `GpuDisplay` handoff per frame (no readback). Variants: `bench_4k_to_fhd_zero_copy_long` (~30 s, `#[ignore]`d — `cargo test -p cam-burn --features wgpu --test bench_4k_to_fhd -- --ignored --nocapture`) + `bench_4k_to_fhd_zero_copy_short` (~2-5 s, runs under `cargo test -p cam-burn --features wgpu`; the target is `required-features = ["wgpu"]` so the default gate skips it). **Zero-copy answer: yes, capable — and the work is already in flight**: `stage_gpu_display`/`GpuDisplay`/`take_gpu_display` exist (the `gpu_display` telemetry flag marks the path), and **`agent-burn-gpu-output`** (concurrent session; gate GREEN 85/0/1 + anw 145/0/1; logic review LAND-WITH-FIXES folded in `4810b71c`) implements exactly this — the engine writes the display tensor into the AHB **on the GPU** and the presenter imports the same AHB as a texture, eliminating the host readback + decode. It waits on the fixed-libs device redeploy (device libs are the PRE-FIX 09:42 build) + the user-owned device gate, then lands. **Actions:** (1) **DONE 2026-12-21 — the test itself now runs the zero-copy path** (real RGBA8888 AHB + `output_ahb` + `PackedRgb` → `GpuDisplay` handoff, asserted on every frame). **Measured (long variant, 73 frames, debug build): POST (decode) drops from the host path's 150–480 ms to 7.6–28.3 ms steady-state — the 24.9 MB readback is eliminated**; PRE (upload) 9.4–16.1 ms (unchanged); INFER (forward) 55–130 ms this run (the host run saw 195–345 — run-to-run GPU variation in debug); wall 417 ms/frame (2.4 fps) — phase sums ~80–170 ms, the remainder is debug-build CPU-side overhead (frame alloc, the u8 pack pass, handoff take/drop) + submission waits. Variants verified: short 5.19 s (2–5 s band), long 34.18 s (~30 s band), 73/73 handoffs, `head.id() == "isp_unpack32_blc"` asserted (the user's unpack32* requirement). (2) release-build comparison still pending (debug inflates the CPU-side remainder); (3) the gpu-output branch's engine-side AHB write (concurrent session, after its device gate) removes the pack-pass host work the wall-gap analysis points at — the telemetry `wait_ms`/`drain_ms` columns attribute submission waits. *Dependencies:* gpu-output landing (concurrent session); the bench is the measurement tool. Full host-path run log: `.tmp/bench-run.log` (2026-12-21).
- **PENDING — no-stats perf profile: FUSED normal chain, no aux/stats blocks (user todo 2026-12-21, refines the stats-only request below).** **Engine mode-flag requirement (user design directive 2026-12-21):** "the engine need to hold for a status flag maybe to deal with frame only and stats only decode" — the engine holds a FRAME-ONLY / STATS-ONLY / FULL mode flag (set at build, derived from the chain or explicit) so the decode path branches: STATS-ONLY skips the display decode (no display tensor exists; output carries the aux/stats for the controller feed), FRAME-ONLY skips stats-side processing, FULL is byte-identical to today. A read-only design advisor is analyzing the flag's home + trait surface + decode branching points + the stats-only output contract; its recommendation lands as a follow-up step over both profile tasks (the chains first, the flag over them). *Dependencies:* the two profile entries below. "create a perf profile only do normal chain and no stats block in aux path of the fuse profile" — the FUSED profile's `build_blocks` chain WITHOUT `build_aux_blocks` (the inverse of stats-only): measure the display-chain cost with no stats overhead (the R3 mirror — engine B computes reduces it never reads; this removes them entirely). The chain shape is already proven composable (the HAL-fallback Part A tests run the LITE chain without aux — the `aux_hook_*` identity taps stay as unconsumed dead-end outputs, harmless); the work is the profile/plumbing entry point (naming/placement — variant vs builder flag, the implementer decides from the code), **engine acceptance** (BurnEngine's canonical-chain validation `kind.rs` matches head+aux — a no-aux chain needs a validation path if it is to run on burn, which is the user's perf context), and hermetic tests (chain builds/plans/runs, no stats outputs, head asserted). Bench usage (the `bench_4k_to_fhd` tooling) follows the landing. *Dependencies:* none; supersedes the stats-only request below as the active task (that entry stays as the recorded history).
- **LANDED `12f1db4b` 2026-12-22 - stats-only (STATS) and stats-free (FUSED_NO_STATS) profiles selectable.** `PipelineProfile::STATS` (packed32 head -> stats tap -> aux stats blocks, no display) with `build_stats_only_blocks`; `FUSED.with_stats(false)` exposed as `FUSED_NO_STATS`/`NO_STATS`; both in the profile ladder (`/sdcard/download/softisp-profile` > env > prop), startup dump, engine-compat policy (Burn refuses both non-canonical shapes - pinned test; tract keeps LITE/YUV-only; CPU/MNN/DV accept). Gate: fmt; cam-isp profile 44/0 + clippy; cam-burn 88/0/1 + clippy; anw 194/0/1 + `--all-features --no-deps` clippy. Follow-ups: Burn needs a stats-only and a no-stats `PipelineKind` (kind, generated input/output meta, decode branch); decide whether tract should validate the short primitive STATS chain.- **PENDING — Burn engine perf profile on the latest code (user request 2026-12-20).** Profile, at least on the device and ideally with the existing probe, the per-frame GPU↔CPU synchronization cost: (1) wgpu `queue.submit` → completion (`device.poll`) latency, i.e. submit-to-done time; (2) display readback time (map + copy) and the deferred statistics readback; (3) every GPU→CPU→GPU round-trip in the frame path and how many there are per frame (each poll/map is a sync point that stalls the pipeline). Baseline commands: `PERF_FRAMES=40 cargo test -p cam-mnn --test probe_4k_perf perf_critical_path` (see `docs/performance/BURN_PERF_OPT_PLAN.md` §5; re-pointed from `-p cam-isp --features mnn` — the test moved to cam-mnn in C3 and the feature is gone) plus the device `burn phases` lines (`run upload + forward + decode`, `stats … deferred`). Deliverable: a table of the phases with the round-trips named, and a ranked list of which back-and-forth is worth removing. Design prereq: [`docs/performance/20261220-burn-telemetry-design.md`](../performance/20261220-burn-telemetry-design.md) — cam-burn telemetry instrumentation design; instrumentation LANDED 2026-12-20 (item below), as-built deviations in design §7.
  - **Dependencies:** the telemetry instrumentation design (landed, docs-only); the instrumentation implementation is the PENDING item below, and the profiling run itself is read-only — its ranking feeds the zero-copy input/output targets above.
- **LANDED 2026-12-20 — cam-burn telemetry instrumentation (phase 1).** Branch `agent-burn-telemetry-phase1` (`ab63eceb` + review fixes `7b58a637`): 14-field atomic accumulator (`cam-rust/cam-burn/src/telemetry.rs`, std-only, ungated) + per-source hooks in the frame path (upload/param-tensor/display-readback/stats-readback/rect/flush/dispatch/end-of-frame drain poll), gated by `SOFTISP_VK_TIMING` (`Flag`, default OFF; only-on latch before `BurnPipeline::new` so `note_dispatch` inside the build is captured), emitted as one `burn-wgpu timing:` INFO line per frame (`fwd_ms wait_ms drain_ms display_ms stats_ms rect_ms dispatches≈ upload_bytes readback_bytes sync_points gpu_input gpu_display`). Gate: cam-burn lib **83/0/1**, clippy `-D warnings`, `--no-default-features` + `wgpu` combos clean (the `--all-features` clippy step hits the known onnx-import debt — see the corruption note below). Logic review: **LAND-WITH-FIXES**, all 11 declared deviations confirmed; findings 1–3 fixed in-branch (corrected tract comparison formula — `wait_ms` already folds display/rect/drain, so compare `drain_ms` vs tract `wait_ms` or `(wait_ms+stats_ms)` vs tract `wait_ms`+hidden readbacks; rectifier feature upload now feeds `note_upload`; the 12th hook — gpu_input materialize readback — documented in design §7 as-built deviations). **Device A/B validation is user-owned**: `touch /sdcard/download/softisp-vk-timing` before launch → `burn-wgpu timing:` lines in `/sdcard/download/softisp-app.log`; A/B the drain-poll observer effect (fps + `burn phases` with/without the marker) before any default-on discussion (design §6 risk 1); verify `drain_ms` is non-zero on device (design assumption ii — the drain must observe the frame's work). Unblocks: the "Burn engine perf profile" PENDING item above. Discovered during the design study (2026-12-20).
  - **Review nits CLOSED 2026-12-21** (branch `agent-burn-telemetry-nits`, `ce13eb93`, 3 cam-burn files +113/−4; gate: fmt, cam-burn lib **85/0/1** (+1 test), clippy, `--no-default-features`, `wgpu` all clean): (a) `dispatches` staleness — `telemetry::reset_dispatches()` now fires on the generated-model fallback arm (`exec.rs` `BurnPipeline::new`'s `Err` branch — build-time, strictly before any frame runs, so it can never wipe counted frames; the dual-engine overwrite stays the accepted mixing artifact, exact per-engine counting remains the Option-A cubecl-counter item); (b) the emit label is now **backend-tagged** — `burn_cpu`/`burn_vulkan`/`burn_wgpu timing:` via `BurnBackend::id()` (the CPU mislabel is gone; all 12 columns byte-identical and in order — **device-validation grep strings change**: `burn-wgpu timing:` → `burn_wgpu timing:`); (c) `free_note_wrappers_are_gated` pins the free wrappers' `enabled()` guards via a shared cross-module `telemetry::test_lock()` (the env-var test takes the same lock — the race the review flagged is serialized; the test refines the assertion for `dispatches`' read-without-reset semantics: sentinel `999` vs the primed bound). *Residual race (documented in the test):* a device run with the `softisp-vk-timing` marker present latches the gate on for every engine build — a concurrent frame could write between the priming drain and the assertion; hermetic CI unaffected; if it ever bites, unset the marker in the test env.
  - **Worktree-corruption hazard LANDED 2026-12-21** (`93a5a0ea`, build.rs-only +130/−36): the `onnx-import` regeneration now stages every artifact in `OUT_DIR/generated-staging/` (wiped + recreated per build) and copies the 11 files into `src/generated/` only after ALL profiles + controller + meta + rustfmt + scalar-rank patch succeed — a panic (pipeline_heavy included) fails the build exactly as before but leaves `src/generated/` intact; no `catch_unwind`, purely structural. `patch_generated_include` locates the include argument positionally (burn-onnx WRAPS the `include_bytes!` argument onto its own line for long paths — the first attempt's single-line replace matched only the short `src/generated` path; the acceptance test caught it) and maps the panic-message occurrence to the committed `src/generated/{name}.bpk` form, with three contract asserts (no staged path survives, relative include present, message path present). **Acceptance test passed**: `cargo build -p cam-burn --features onnx-import` fails at the known pipeline_heavy burn-std panic ("Shape [1,1,32,32] is invalid for input of size 32") with `git status` on `src/generated/` CLEAN afterward; default-feature gate unaffected (83/0/1, clippy); **byte-equivalence proven** — the patched staged controller rustfmt-ed is identical to the committed `fusedispcontroller_light.rs`. The caveat is RELAXED: `--all-features`/`onnx-import` builds of cam-burn are now safe to run — they still fail at the pipeline_heavy panic (the separately-tracked burn-std debt; an onnx-import build cannot succeed end-to-end until that is fixed), but they can no longer corrupt the worktree. *Follow-ups (PENDING):* (1) committed `pipeline_*.rs` top comments carry machine-specific absolute OUT_DIR paths (`// Generated from ONNX "/data/…/out/pipeline_lite.onnx" by burn-onnx`) — every successful regeneration on a different machine dirties that comment line (commit churn); normalize the comment at patch time (deps: none). (2) the copy list is a third hardcoded parallel array (generation loop, `format_generated` list, copy list) — a shared const would prevent drift when a model is added (deps: none). *Dependencies of the remaining debt:* the pipeline_heavy burn-std conversion panic itself (separate entry).
  - **In progress (2026-12-20):** branch `agent-burn-telemetry-phase1` (subagent) implements the phase-1 Option B scope (design §5 items 1-4 + the mirrored hermetic gating test); central verification + landing pending. The Option-A vendor patch and the anw-side phase-2 accounting stay separate follow-ups.
  - **Implementation done (2026-12-20):** branch `agent-burn-telemetry-phase1` (`292f2a22`, rebased onto `e0278fdb`; 11 files +596/−10) — `src/telemetry.rs` (global atomics, worker-thread-safe) + hooks at every design §5.3 site + the gated drain poll + the per-frame `burn-wgpu timing:` emit + 2 hermetic tests. 18 declared assumptions + 11 design deviations documented in the subagent report (latch-before-build, both param-upload sites mutually exclusive per path, `fwd_ms` = forward+flush wall, `wait_ms` excludes stats, `note_dispatch` stores per-graph constant, `note_sync` = phase-2 seam). Central gate + parallel logic review running; landing pending both.
  - **Discovered follow-ups (recorded per the follow-up rule):** (1) **per-engine telemetry accumulators** — **CLOSED 2026-12-21** (`a6aa161d`, branch `agent-burn-telemetry-dual`): the engine-tagged slot bank — construction-order tags (A→0, B→1, deterministic: anw builds the pair sequentially on one thread), a thread-local tag scope set at the four engine-method entry points + the two engine-spawned threads (the full 20-invocation hook inventory traced by the logic review — every site scoped, zero hook-signature changes), `SLOTS: [VkTiming; 8]`, unscoped hooks DROP (never fold into another engine's line), `take_frame(tag)`, and `engine={}` appended last on the emit line (12 columns keep order for device-log parsing). Logic review **LAND** (no blockers/should-fix). (2) **warm-up frame-0 attribution** — **CLOSED by the same commit**: per-tag `SUPPRESSED` bank + RAII guard in `warm_up` (scoped AND suppressed — contributions attributable-and-dropped); `warm_up` calls `run` directly (never `process_frame`) so no emit runs during warm-up; documented residual: a readback past the 2 s drain deadline lands `note_stats` after the guard drops (frame 0's stats columns only — bounded, design §7.6). (3) **flag value-semantics divergence** — **CLOSED by the same commit**: doc notes in `cam-types/src/runtime_config.rs` (module doc + `Flag::is_enabled`) + design §3/§7 — `off` enables tract (`value != "0"`) but disables burn (`Flag`); use `0`/`1` for cross-engine sessions; no parser behavior changed. (4) **generated-model fallback reports `dispatches≈0`** (no bound recorded on that path; maintenance-only path — note only; the nits commit's `reset_dispatches` now makes it per-engine). **Review nits/observations recorded (not blocking):** the "tags are 0/1" claim is absolute (a future in-process `Preview::new` re-init would shift the pair — emit lines carry the real tag, cosmetic); **pre-existing**: a `parse_stats` panic skips `inflight.store(false)` → the reader stays in-flight forever (phase-1 shape, unchanged; a drop-guard would harden it — PENDING follow-up); inherent attribution jitter (the presenter thread's `begin_gpu_input` writes the same engine slot concurrently with the worker's reset — documented intent, strictly no worse than phase-1's cross-engine mixing; the device A/B will show whether it matters). The Option-A vendor patch + anw-side phase-2 accounting entries above already cover the sharpened exactness cases.
- **PENDING — Export a task/dispatch counter from vendored cubecl-wgpu for exact burn `dispatches`.** `tasks_count` is private to `vendor/cubecl-wgpu/src/compute/stream.rs:93`; phase-1 burn telemetry approximates dispatches with the lowered-graph op-count upper bound (`cam-rust/cam-burn/src/pipeline/runtime_graph.rs:967-971`). Prereq: the burn telemetry instrumentation item above (phase-1 lands first); unblocks: tract-comparable exact `dispatches`/submit-wait split (design §2.4 Option A, §6 risk 2/4). Must preserve the existing softisp vendor patches (`vendor/cubecl-wgpu/README.softisp.md`). Discovered during the design study (2026-12-20).
- **PENDING — AHB channel order (`TODO(ahb-image-followup)`).** The display pack emits BGRA words while the AHB image is `R8G8B8A8_UNORM`; the presenter shader compensates with an R/B swizzle, and the `ahb_display` fallback (no shader) shows R/B-swapped colours. Fix at the source: switch the display block to the RGBA-native arrangement (`OutputFormat::Rgba` → fused `isp.display_uint8_rgba`, per `docs/isp/20261220-ahb-display-image.md`).
  - **Dependencies:** follow-up of the landed display-AHB image path; independent of the zero-copy API chain. Unblocks the presenter R/B-swizzle removal.
- **PENDING (root-caused, fix in progress) — AWB/CCM/tone keep jumping on device (user report 2026-12-20).** Full diagnosis: [`docs/isp/20261220-awb-ccm-tone-jump.md`](../isp/20261220-awb-ccm-tone-jump.md). Primary cause: a CCM sanitizer limit cycle — the out-of-family model CCM is hard-repaired (identity ↔ normalized red row), the repair is stored back into the EMA state, and the `0x4` diagonal clamp resets CCT to 5500, which is itself a model input. Secondary: the model CCM is validated only AFTER sanitize (so it always passes), and scene-change detection drives the smoothing alpha to 1. Also: engine B writes WB/CCM to the shared controller with stats disabled; the histogram tap is pre-gain so the shadow boost pins at 4.0; AE has two conflicting targets.
  - **LANDED (2026-12-20) — fix group A** in `41e8fbdb` (8 commits): continuous degenerate-row repair (`normalize_row` blends toward sum 0.5 instead of a hard identity fallback), the sanitized CCM is kept out of the EMA state (`smoothed_ccm` = raw state, `ccm_matrix` = sanitized output), only the rule-based CCM's `0x4` clamp drives the CCT reset (`neural_reaction_flags` masks it), the raw neural CCM is validated before sanitizing (unusable → keep the controller CCM, 1 s warn throttle), and the scene-change alpha floor is capped at 0.5 for AWB/CCM (`SCENE_CHANGE_ALPHA_CAP`). Verified: clippy `-D warnings` (cam-isp rectifier, cam-burn), cam-isp 994/0 (6 ignored), cam-burn 81/0. Device validation pending (relaunch).
  - **Dependencies:** follows the AE oscillation entry below (same stats feed); fix group A first, then the structural fixes (engine-B consume-only, stats sequence ids), then the AE redesign.
- **LANDED (2026-12-20) — HAL 3A reference capture + controller-comparison logging (user request 2026-12-20, minor todo).** Grab the metadata the camera SDK returns with each capture as the **vendor-3A reference** and log it beside the internal controllers' outputs (`IspController` via `IspEngine::controller()`), throttled (first frame + every 100th) and marker-gated (`SOFTISP_HAL_3A_REF` / `debug.softisp.hal_3a_ref` / `/sdcard/download/softisp-hal-3a-ref`) so it cannot flood the 512 KB log. Purpose: later comparison of our controllers against the vendor's 3A decisions — a direct diagnostic for the AWB/CCM/tone-jumping investigation and for controller tuning.
  - **Step-1 finding (verified, 2026-12-20):** the pinned NDK r29 has **no `ACaptureResult` type** (`ndk-sys` binds zero `ACaptureResult*` symbols); the capture-result callback delivers a plain `const ACameraMetadata*` (`NdkCameraCaptureSession.h:217-219`), and the session previously passed a **NULL callback** — no capture results arrived at all before this change. The grab reads standard tags via `ACameraMetadata_getConstEntry`: SENSOR_TIMESTAMP, CONTROL_AWB_STATE/MODE, COLOR_CORRECTION_TRANSFORM (rational[9] = the vendor CCM), COLOR_CORRECTION_GAINS (f[4]), TONEMAP_MODE, SENSOR_EXPOSURE_TIME/SENSITIVITY, CONTROL_AE_STATE, CONTROL_AF_STATE, LENS_STATE. **Vendor 3A tags are not enumerable from the NDK** (unreachable from this Rust path; the Java Camera2 alternative exists but anw is Rust NativeActivity). **No lens/VCM *position* tag exists** in this tag set (only LENS_STATE/LENS_FOCUS_DISTANCE/LENS_POSE_*) — the VCM↔LSC item cannot get HAL-side position from this path.
  - **Implementation (branch `agent-hal-3a-ref-logging`, landed `4901d197`, 5 files +~530):** `anw/src/camera/hal3a.rs` (`Hal3aRef`/`CtrlSnapshot`, NDK extraction — everything copied out inside the callback, pure `format_comparison`/`comparison_due` + 6 hermetic tests), capture callback in `callbacks.rs` (`HAL_3A_LATEST` static; binder-thread discipline: static Mutex only, no logging/session state), boxed `capture_callbacks` on `CameraSession` (stable under the move into the runner; dropped only after `ACameraCaptureSession_close`), `HAL_3A_REF` flag in `runtime_config.rs`, worker log site (`worker.rs`: first + every 100th frame, skipped when the HAL ref is absent; HAL results lag the AImage frame by 1–2 frames — acceptable for diagnosis, noted in code). Default path byte-identical (flag off → null callback). Central verification: fmt + clippy `-D warnings` + `--all-targets` clean, softisp-anw lib **128/0/1**; the gate caught three verifier fixes (union-arm `unsafe` blocks, `clone_on_copy` → deref, `comparison_due` first-frame case + single-space formatter). Device validation user-owned (§1.7: build APK → install → `touch /sdcard/download/softisp-hal-3a-ref` before launch → `grep "hal-3a ref" /sdcard/download/softisp-app.log`).
  - **Dependencies:** device validation user-owned; the full controller comparison is only meaningful with the rectifier plugin loaded (the 12:25 session had no `libcam_rectifier.so`); log format lines up with the AWB/CCM/tone-jumping investigation.
  - **Discovered follow-ups (recorded per the follow-up rule):** (1) if the standard tags prove insufficient for the jumping question, a vendor-tag probe or Java Camera2 sidecar is the next step (deps: this landing); (2) `RectifierParams` are not visible from anw — the "neural params in the comparison" half needs a new `cam-isp` pub seam (not built; out of the anw-only scope); (3) `get_tone_params` deliberately excluded from `CtrlSnapshot` (would pull `cam_types::ToneParams` into anw) — add if tone comparison is needed.
- **PENDING (partial device validation) — AE oscillation fix landed.** `8b7e931e fix(isp): decay the histogram-constrained gain and slew-limit exposure`: the neutral branch now decays `hist_constrained_gain` toward 1.0 (`HIST_GAIN_DECAY = 0.05`/frame, ~0.7 s time constant) and `exposure_gain` is slew-limited (`EXPOSURE_SLEW_RATIO = 1.25`, ≤ +25 %/−20 % per frame) after `sanitize_tone`, so a scene cut still converges in ~13 frames but cannot snap in one. Verified: clippy `-D warnings` (cam-isp, rectifier) and 981 passed / 0 failed / 6 ignored. Device log: gain and exposure hold constant for 75+ s (no more 0.5x↔8x swing). Remaining: the neutral-branch decay was not exercised on device (the test scene stayed dark, shadow branch active) — needs a bright-scene check (`docs/isp/20261220-black-output-trap.md`).
  - **LANDED (2026-12-20) — AE redesign** in `2e40392a` (`fae2129f`/`169ebccb`/`7b48b16b`): the histogram is classified gain-aware against the effective exposure (a gain change now moves mass between shadow/highlight instead of freezing both ratios), the shadow boost is capped once the controlled luminance is above the one target (`AE_TARGET_LUM = 0.18`), `update_tone_stats` has a single error/EMA update per frame (the second exponential pull is gone), and the MNN staged direct write of `hist_constrained_gain` was removed (one writer). The slew limit is unchanged. Verified: clippy `-D warnings`, cam-isp 1000/0 (6 ignored). Device validation still pending; follow-ups recorded in the AWB doc (awb.rs's 1.2 exposure clamp, the pre-gain stats tap shared with AWB/AF).
  - **Dependencies:** none code-side; closure needs a bright-scene device run (device-validation gate).

- **SUPERSEDED (2026-12-20) — the `IoMem` dual-address gap.** The fd-only simplification (`ec5d7a9c`) removed the `IoMem` enum entirely: `IspIoBuffer` is a flat fd-only handle, and Burn maps each fd for the frame (`IoFdMappings`, munmap on drop) and folds the mapping pointer into the legacy `*_buffer`/`*_ahb` fields. The `agent-iomem-dual` @ `058d0150` draft is obsolete — do not rebase it. The underlying `exec.rs` input_buffer/ahb pairing remains a DOCUMENTED limit in cam-burn (see the `io_mapped_params` TODO + `docs/isp/20261220-burn-zero-copy-output-audit.md` step 1), not an `IoMem` gap; the GPU import still needs the Adreno device test.
  - **Dependencies:** superseded by `ec5d7a9c`; the extent-contract consumption (`io.layout` width/height/format) stays open under that audit doc.
- **RESOLVED (2026-12-20) — `IspIoBuffer::memfd` failed to link on API<30 stubs.** The fd-only refactor called `libc::memfd_create` directly; the local Termux clang links at API 24, where bionic does not export it, so every test binary touching `isp_io` (cam-types/cam-tract/cam-burn) failed with `undefined symbol: memfd_create`. Fixed by `19dba9f1 fix(cam-types): resolve memfd_create at runtime with a syscall fallback`: the symbol resolves via `dlsym(RTLD_DEFAULT, "memfd_create")` (bionic's implementation preferred where present) with a raw `syscall(SYS_memfd_create)` fallback (API-independent, works at runtime). The io extent contract (`52c13892`) was verified on top of it.
  - **Dependencies:** closed; the zero-copy consumers' local test linking is unblocked.
- **PENDING — Host-side io stride is not honored.** `layout.stride` rides only `AhbBinding::row_stride` (the `Device`/dma-buf path); on the `Host` (memfd) path the fold keeps the caller's `input_row_stride`, so a padded-stride host buffer is silently treated as tightly packed (`io_mapped_params`, cam-burn). Fix: set `input_row_stride` from `layout.stride` when the caller left it zero (and decide the output-side equivalent).
  - **Dependencies:** none known yet; found while landing the io extent contract (`agent-io-extent`).
- **PENDING (landed 2026-12-20) — io layout extent/format contract.** `52c13892 feat(cam-burn): consume the io layout extent and format`: Burn's `io_mapped_params` fills `width`/`height` only when the caller left them zero (input handle first, output fallback) and maps `layout.format` to `output_format` only from the default and only for exact counterparts (`Rgba8888→Rgba`, `Rgb888→Rgb`). Verified: clippy 0, cam-burn 73/0 + 1 ignored (on top of the memfd runtime-resolution fix `19dba9f1`). The remaining `ProcessParams` extent fields are per the `TODO(zero-copy-api)` markers at the Burn input/output seams.
  - **Dependencies:** builds on the fd-only API (`ec5d7a9c`) and the `IspIo` wrapper (`3e5b7771`).
- **LANDED (2026-12-20) — MNN's CPU-window write honors the AHB row stride.** `fe76ae20 fix(cam-isp): honor the AHB row stride in the MNN output copy`: `mnn_run_true_zero_copy` takes the stride (from `AhbBinding::row_stride` in `staged.rs`), and a C++ helper copies row-by-row at pitch only when the buffer is rank-4 single-channel and the strided span fits the window; otherwise the original contiguous copy is byte-identical. Device case: 600x800 at stride 2560 fits the 2,048,000-byte window (span 2,047,840). Verified locally: fmt, clippy 0, cam-isp 994/0 (the `mnn`-gated code itself is only compiled by CI's MNN job); C++ syntax-checked against the vendored MNN headers. Original entry: `copyToHostTensor` writes rows contiguously while gralloc may pad the mapping (Burn now honors `AhbBinding::row_stride` via `f8112afe`; MNN does not). If the device log shows `stride != width*4` for the 600-wide slot the MNN preview shears. Fix: repack in cam-isp's MNN output path or thread the stride into the C++ zero-copy write.
  - **Dependencies:** shares the row-stride extent contract above; device validation needed.
- **PENDING (partial) — AHB row stride.** `f8112afe fix(anw,cam-types,cam-burn): write AHB output rows at the real row stride`: the slot reads `AHardwareBuffer_describe`'s stride, `AhbBinding::row_stride` carries it (bytes, additive builder), the CPU window length is the strided span, and the Burn display decode writes row-by-row (`decode_rgb` gained the stride; `io.layout.stride` feeds it via `process_with_io`). Verified: clippy 0 (cam-types, cam-burn), cam-types 58/0, cam-burn 70/0 + 1 ignored, anw checks with `--no-default-features` (pre-existing dead-code warnings only). Remaining: device confirmation that the stride is padded and the output is unsheared; the stats readback (`AhbView::bytes()`) is still tight-packed, so its black-frame diagnostic is skewed on a padded mapping (diagnostic only, not the display).
  - **Dependencies:** none code-side; device validation needs the app relaunch on the rebuilt core.
- **LANDED (2026-12-20) — cam-isp examples/tests MNN gating under `--all-targets`.** `162ef79e ci(cam-isp): gate the MNN-dependent examples behind required-features` (49 `[[example]]` entries, 47 mnn-gated), `c6ac9b46 ci(cam-isp): gate test_mnn_engine behind required-features` (the one real test compile failure — 61 other test targets already self-gate via a file-level `#![cfg(feature = "mnn")]`), and `30f13c1f ci(cam-isp): compile-gate the ungated test targets in the rectifier-only job` (`cargo test -p cam-isp --tests --no-run --features rectifier`). `tests/mnn/` forms no cargo target (dead code, separate follow-up below).
  - **Dependencies:** landed; the remaining with-MNN compile-gate mirror + the blocking decision for the ci.yml `|| true` step stay open under the CI-coverage entries below. The strategic engine-agnostic follow-up is the entry below.
- **PENDING (discovered 2026-12-22, test-pilot batch 1) — `CpuEngine` ignores `ProcessParams.bayer_pattern`.** `cam-rust/cam-isp/src/cpu.rs` never reads the field (grep: zero occurrences), so the CPU reference engine implicitly assumes RGGB. Measured through the now engine-agnostic `probe_bayer_patterns` probe (a scene encoded under all 4 patterns should render the same means within 5% R / 10% B): RGGB (R/G 0.994, B/G 1.007) vs GRBG (0.960, 1.113) vs GBRG (0.919, 1.162) vs **BGGR worst (0.899, 1.188)** — an R/B-swap-like drift. The cpu arm is `#[ignore]`d with those numbers quoted. *Dependencies:* none known; fixing it means threading the pattern through the CPU pipeline's CFA/demosaic/WB stage (the CPU engine is the hermetic reference every engine test compares against, so its pattern correctness matters for all non-RGGB parity work).
  - **Update 2026-12-24 (LANDED `d9b807fb`; gate: fmt, clippy cam-isp rectifier clean, lib 1053/0/5, probe_bayer_patterns 1/0/1 — the CPU arm now passes): the colour path already honored the pattern** (`388796d7`/`3471b725`: `demosaic.rs:85` derives red/blue sites via `plane_channels`, `isp_ops.rs:134-144` indexes BLC/gains per physical plane), so the measured spread was NOT pattern handling: one `CpuEngine` rendered all four in sequence and the adaptive AWB/CCM (`control/awb.rs:79-130,173-200`) carried each render's gains into the next (monotonic with render order). Two real defects remained: (1) the stats stage passed a hard-coded RGGB to `compute_calibration_stats` (`cpu.rs:262`; contract bug only — `calibration.rs:66` ignores the arg today), now threaded from `bayer_pattern_from_i32`; (2) the probe now pins neutral AWB gains + identity CCM so the pattern is the only variable, and its cpu arm is un-`#[ignore]`d (hermetic, 4 × 256×192). Lib tests: the i32→enum map agrees with `plane_channels`, a full CPU render agrees across all four patterns within 10%, and the demosaic quad CFA index math has an exact RGGB-identity case.
  - **Follow-ups discovered 2026-12-24 (from the cpu-bayer work, not fixed there):** `apply_dpc` (`isp_ops.rs:61-97`) runs on the mosaic with the probe's default threshold 0.15 and replaces nearly every R/B site with the green median, so `probe_bayer_patterns` currently measures a nearly gray image (weak discrimination; root-cause/fix separately); `generate_simulated_raw` (`isp_ops.rs:8`) hardcodes BGGR but is used as the RGGB-default fallback in `cpu.rs:207,223`; calibration stats fold over physical quad planes, so any colour-ordered-stats consumer needs the reorder to live with the pattern (mirror the graph's `CalibrationBlock` first). *Dependencies:* none known.
- **PENDING — make the MNN-centric cam-isp tests engine-agnostic for multi-engine regression coverage (user observation 2026-12-20).** The cam-isp test suite is MNN-centric: the probe/e2e tests (`probe_4k_perf`, `probe_stats_reduce`, `test_e2e_isp_pipeline`, `test_warp_vulkan`, ~70 test files) hardcode `MnnEngine`/MNN FFI, but they exercise ENGINE-AGNOSTIC pipeline features (4K perf, stats reduce/cascade, warp, e2e ISP). Gating them behind `--features mnn` (the examples-gate interim fix) makes them MNN-only — missing engine-feature regression coverage for tract/burn/cpu/direct_vulkan. Opportunity: parameterize the engine-agnostic-features tests over the engine (drive the pipeline through the engine-agnostic `IspEngine` API / `select_engine`) so they regression-test ALL engines; keep the genuinely-MNN-specific ones (`test_mnn_engine`, `test_mnn_per_block_profiling`, `mnn/*`) MNN-gated. Distinguish: truly-MNN (tests MNN itself) vs engine-agnostic-features-hardcoded-to-MNN (tests pipeline features via MNN).
  - **Dependencies:** the examples-gate gating is the interim `--all-targets` unblock; this is the strategic improvement. Suggest a pilot (refactor a representative few as templates) before a bulk effort.
  - **Design complete (2026-12-20):** [`docs/isp/20261220-engine-agnostic-test-pilot-design.md`](../isp/20261220-engine-agnostic-test-pilot-design.md) — full classification (truly-MNN vs engine-agnostic-hardcoded vs engine-free), recommended mechanism (declarative `engine_probe!` per-engine macro + `tests/common/` capability helper + `SOFTISP_TEST_ENGINES` env filter), capability/skip convention, CI integration plan, 5-test pilot (P1 `probe_stats_reduce`, P2 `probe_bayer_patterns`, P3 `probe_4k_perf`, P4 `pipeline_test`, P5 `test_mnn_engine` contrast), risks, and parent decisions. Key corrections: `test_e2e_isp_pipeline.rs` is TRULY-MNN (Python ONNX gen + convert + `mnn_run_host_tensors` FFI), not an engine-agnostic e2e — the real engine-agnostic e2e is `pipeline_test.rs` (CpuEngine-driven); `tests/common/` has no MNN hardcode (only `register_rectifier_engine`). First implementation scope (minimum-green): `tests/common/{engines,frames,params}.rs` + macro + P1 + P4; ci.yml compile-gate steps land with the gating branch, not the pilot. Phase-1 matrix: `cpu + mnn_vulkan` only; tract/burn dev-deps deferred to phase 2. `common/params.rs` should land BEFORE the zero-copy `ProcessParams` change (amortizes the 59 exhaustive-literal sites).
  - **P1/P4 pilot LANDED (2026-12-20, `d38ce612` + `888103ab`):** shared helpers (`tests/common/{engines,frames,params}.rs`) + `engine_probe!` macro (per-arm typed `need:` closure — macro_rules repetition rules; typed run-closure params; `non_snake_case` allow for the `__` family shape) + `probe_stats_reduce` (CPU arm CI-fast, mnn arm ignored with the real blocker) + `pipeline_test` (green-CI proof point). Verified: probe 2/0/1, pipeline 5/0/7, rectifier 10/0, scene 10/0, `--all-targets`, fmt, clippy. The CI hermetic-run step (`--test pipeline_test`) landed with it. Macro-shape evolution recorded as parent decision #9 in the design doc. **P2/P3 bulk phase pending** (user decision).

- **PENDING — stale/incorrect `#[ignore]` reasons in cam-isp tests (discovered 2026-12-20, pilot design).** `pipeline_test.rs:71, :102` mark CpuEngine tests `#[ignore = "runs real MNN inference"]` (the CPU runs no MNN); `probe_bayer_patterns.rs:101` ignores with "renders all four Bayer patterns at 2592x1940" but `render()` is 256×192 (:29). AGENTS.md §3 requires real blocker text.
  - **Dependencies:** the engine-agnostic pilot (P2/P4 touch these files) — fix the reasons in the same edits.
- **PENDING — `tests/mnn/` dead copies in cam-isp (discovered 2026-12-20, gating + pilot design).** `tests/mnn/{test_e2e_isp_pipeline,test_mnn_per_block_profiling,test_unpack_mnn_performance,test_warp_vulkan}.rs` (added by `8d58df29`) form NO cargo target (no `main.rs`; no top-level `mod`/`#[path]` includer; the same-basename duplicate-target collision proves non-discovery) and compile under nothing today; 3 of 4 already diverge from their top-level counterparts. Decide: delete, or wire as a gated MNN staging dir.
  - **Dependencies:** the examples/tests MNN gating (landing); the pilot refactor (the top-level copies change first) — decide together to avoid edit collisions.
- **PENDING — CI never compiles/runs cam-isp `tests/` integration targets (discovered 2026-12-20, pilot design §1.4/§7).** ci.yml runs only `--lib` unit tests (rectifier-only job :312-314, with-MNN job :533-541) + one NON-BLOCKING `--test test_mnn_engine ... || true` step (:545-553); `--all-targets`/`--tests` appear nowhere. The rectifier-only compile-gate step (`cargo test -p cam-isp --tests --no-run --features rectifier`) LANDED 2026-12-20 (on top of the gating `c6ac9b46`); the hermetic CPU run of `pipeline_test` (`--test pipeline_test --features rectifier`) LANDED with the pilot (`888103ab`); the with-MNN mirror + the `probe_bayer_patterns` CPU arm come with the P2/P3 bulk phase. The `|| true` step at ci.yml:553 should be made blocking or removed in the same `ci:` change. Closing gate gaps is a deliberate `ci:` change (AGENTS.md §3).
  - **Dependencies:** the `[[test]]` gating (landing); the engine-agnostic pilot for the run step.
- **PENDING — `camera_isp` example checks an undeclared `v4l2` feature (discovered 2026-12-20, gating verification).** `cam-rust/cam-isp/examples/camera_isp.rs:82,89` gate on `feature = "v4l2"`, but `cam-isp/Cargo.toml` declares no such feature → the `unexpected_cfgs` warning fires on every `--all-targets` build and the v4l2 arm is dead code. Declare the feature or drop the checks.
  - **Dependencies:** none known; small hygiene fix, any cam-isp branch (touches the example + Cargo.toml — coordinate with the just-landed examples-gate work).
- **PENDING — Bayer scene generator: captured-Bayer base + slow tone/color/WB variation replacing the real camera, offline pipeline/engine testing with output monitoring + auto test loop (user request 2026-12-20).** Capture bayer pictures as the scene source; a generator that variates tone/color/white balance slowly (smooth, deterministic keyframe interpolation) replaces the real camera's input so the pipeline and engines can be tested OFFLINE; monitor the output (IspFrame aux stats, checksums, per-channel gains, timing) to see what should be enhanced; wrap it all in an automatic test loop. Design: `.agent/briefs/20261220-bayer-scene-generator.md` (graduates to `docs/` on completion). Milestones: M1 **LANDED** (2026-12-20, branch `agent-bayer-scene-generator`; verified: cam-isp lib 987/0/6, test_scene_generator 10/0, test_golden_image 6/0, example + compile gate + clippy + fmt clean; design record [`docs/isp/20261220-bayer-scene-generator.md`](../isp/20261220-bayer-scene-generator.md)); M2 (device RAW capture in anw debug_capture — user-owned install; captures to `/sdcard/download`, outside the repo); M3 (device loop run + enhancement analysis → new engine/pipeline todos). The corpus infrastructure exists but is EMPTY and never tracked (`fuzz/testdata/sensors/`; `test_golden_image.rs` `load_sensor` format: `properties.json` + `gradient.raw`); `SOFTISP_SENSOR_CORPUS` env override + gitignore keep captured imagery out of git.
  - **Dependencies:** M1 independent (must not touch the in-flight engine-agnostic pilot's files: `tests/common/`, `probe_stats_reduce`, `pipeline_test`); M2 gates M3; M2 needs the user's device install (§1.7). The offline driver may use the pilot's `common/params.rs` if it landed first (ProcessParams amortization) but must not wait for it.
- **RESOLVED (2026-12-20, graceful-skip half) — `test_golden_image.rs` corpus tests panicked on a fresh checkout.** The sensor corpus (`fuzz/testdata/sensors/<name>/`: `properties.json` + `gradient.raw`; imx586/ov13858/hi1336/s5k3l6) was NEVER tracked in git (imagery rule), so `load_sensor()` returned None and the `.expect()`/`unwrap()` calls panicked. Fixed with the Bayer M1 landing: the corpus tests now skip with a visible `SKIP` notice when the corpus is absent (verified 6/0 with the corpus absent); the gitignore safety (`fuzz/testdata/sensors/*` + `.gitkeep`) landed with it. The "populate the corpus" half remains under M2 (device capture output) + M3.
  - **Dependencies:** closed by the Bayer M1 landing; corpus population tracked under M2/M3 there.
- **PENDING — `select_engine_by_name` partial-match semantics undocumented for test use (discovered 2026-12-20, pilot design).** `cam-isp/src/engine.rs:835-837` does case-insensitive PARTIAL matching (`"mnn_vulkan"` would also match a future `mnn_vulkan_a/b`), and named selection deliberately bypasses the priority gate (:843-845). The pilot's `make_engine` helper should exact-match or pin the semantics; document the choice. **LANDED 2026-12-24 (`8a1ce3bd`)**: exact case-insensitive match now wins regardless of priority, with a single documented family-prefix fallback (logged) for the dual-instance families (`mnn`, `mnn_vulkan`, `burn`, `direct_vulkan`); mid-string substrings and empty names resolve nothing and warn with the available names; the priority-gate bypass is documented as intentional. Callers updated (`bench_4k_to_fhd` now prefers `mnn_vulkan` then `direct_vulkan`; anw's comment). Gate: cam-isp 1058/0/5, clippy/fmt clean. **Follow-up:** the cam-mnn copy of `tests/common/engines.rs` still carries the old substring wording.
  - **Dependencies:** the engine-agnostic pilot (its `make_engine` helper) — resolve there or in the registry API.
- **PENDING — fd-universal backend selection policy for zero-copy I/O; memfd preferred over raw mmap (user design direction 2026-12-20).** Keep the zero-copy API uniformly **fd-based** ("universal fd api"). Ladder: (1) **dma-buf fd + `IoBacking::Device`** → GPU zero-copy — the TOP preference and the universal interchange format (camera dma/AHB, gpu dma, display dmabuf, stagefright/MediaCodec all share buffers as dma-buf, so end-to-end zero-copy is dma-buf); AHB `AHardwareBuffer_getNativeHandle` / Linux dma-heap / V4L2 `VIDIOC_EXPBUF`; Vulkan external-memory import; gated on the Adreno validation = B2b. (2) **memfd fd + `IoBacking::Host`** → the PREFERRED host fallback: a memfd is mmap-able for CPU *and* carries an fd, so the API stays fd-based; `memfd_create` is a bare syscall (always available, unlike dma-buf which needs dma-heap/ION + a driver that imports it). (3) **raw mmap + `IoMem::Ptr` + `IoBacking::Host`** → last resort, still supported but "too low level" (pointer-based, no fd). User: "if down to that [host path], memfd this mmap and use universal fd api" — prefer memfd-backing over a bare anon mmap. Honesty: only rung (1) is zero-copy; (2)/(3) are copy-backed host fallbacks (memfd is NOT GPU-importable). Maps onto `IoMem`/`IoBacking` (no API change); interacts with the `IoMem` dual-address gap (an Fd may need to carry the mmap addr too). **Unification (user 2026-12-20):** memfd is the same fd-based handle family as dma-buf *minus its ioctls*, so memfd is chosen over a bare anon mmap for the host path → ONE fd-based API (mmap = internal CPU step on the fd, not a variant; bare `Ptr` = low-level last resort). **Caveat:** never apply dma-buf ioctls (import/export/sync, `VK_EXT_external_memory_dma_buf`) to a memfd — distinguish via `IoBacking` (Device = dma-buf → GPU import; Host = memfd → mmap/CPU); memfd is CPU/mmap-only, which is fine by design.
  - **Implemented (2026-12-20):** `ec5d7a9c` collapsed `IspIoBuffer` to the flat fd-only handle (`IoMem`/`Ptr` removed) — the API is now ONE fd-based family exactly as this policy prescribes, with `IoBacking` carrying the Device/Host distinction; host fd reads use `libc::pread` (procfs reopen is EPERM on Android/Termux).
  - **Dependencies:** builds on the landed `IspIo`/`process_with_io` wrapper (`3e5b7771`) + the tract consumer (`e6ecc7c6`); informs B2b (the dma-buf rung) + the host-fallback policy. memfd preference = user direction (2026-12-20).
- **PENDING — study: why memfd-ifying an mmap requires a copy + whether/when it is avoidable (zero-copy boundary normalization).** The fd-unification policy normalizes a caller-supplied raw mmap/pointer buffer to memfd (fd) at the boundary; for an ANONYMOUS mmap (MAP_ANONYMOUS — e.g. `MmapVec`'s `MmapMut::map_anon`, cam-types/mmap_buffer.rs:28) this needs a COPY: anon pages have no file/inode/page-cache/fd backing and a memfd is a shmem inode, so there is no kernel mechanism to retro-attach an fd to an existing anon VMA (`remap_file_pages` removed; `mremap` cannot change anon→file backing). Study points: (a) confirm the kernel-level reason (anon VMA vs shmem inode); (b) when it is AVOIDABLE — buffer allocated memfd/dma-buf/file-backed from the start (camera AHB = dma-buf fd: no copy; a host buffer allocated as memfd: no copy); (c) the copy cost for large frames (~10 MB memcpy) and whether it is an EXTRA copy (anon→memfd→engine tensor) or REPLACES the existing host-path copy into the tensor (engine reads the memfd directly); (d) exotic avoiders (userfaultfd, MAP_SHARED memfd from allocation) and whether they are worth it. cam-ipa already has a memfd test path (`create_memfd_dmabuf`, buffer.rs:222).
  - **Dependencies:** the fd-universal backend policy (above); governs the cost of the boundary-normalization step in the `IoMem` simplification (Ptr→memfd).
  - **Update (2026-12-20):** user confirmed the copy is acceptable + wants it logged at the boundary (design doc §3, external-mmap normalization). The GPU/mmap arrangement (design doc §3, "Can the GPU work with mmap?") confirms the GPU cannot use mmap/memfd directly — dma-buf fd is the zero-copy path (wgpu_ahb.rs; host-memory import `VK_EXT_external_memory_host` is niche + unused), reinforcing the ladder. The study (avoidability/performance) stays open.
- **RESOLVED (2026-12-20) — tract host-path fd reads: procfs reopen is dead on Android; use `libc::pread`.** The concern ("gralloc/AHB fds may not survive `/proc/self/fd` reopen", discovered during the tract consumer `e6ecc7c6`) got a definitive answer during the fd-only refactor verification: procfs reopen of fds is Permission-denied (os error 13, SELinux) on Android/Termux — device-confirmed, for ANY fd, not just vendor gralloc. The host fallback (`io_fd_frame_bytes`, cam-tract) now reads the fd directly with `libc::pread(fd, buf, len, 0)` (landed `ec5d7a9c`; `libc` added to cam-tract); `File::from_raw_fd` is still never used (it would close the caller's fd). No reopen path remains to device-check: the Host path is memfd (pread-verified), and Device-path dma-buf fds are GPU-imported, never read host-side.
  - **Dependencies:** closed by `ec5d7a9c`; the fd-universal backend policy above is its design basis.
- **PENDING — cam-tract unit tests are not in the CI per-crate loop (discovered 2026-12-20).** `.github/workflows/ci.yml`'s per-crate clippy/test loops omit cam-tract, so the golden checksum canary (`0x29d5e7f9d85ff925`) + the LSC-binding tests are not run by CI; central verification must run `cargo test -p cam-tract --lib` explicitly. Closing this is a deliberate `ci:` change (per AGENTS.md §3 coverage caveat), never a side effect of a feature branch.
  - **Dependencies:** none known yet.
- **DONE — cam-ipa `ControlList::set_f32`/`set_f32_array` NaN/inf panic fixed (2026-12-21, `ca9134ed`).** Non-finite scalar writes are ignored (existing finite value preserved); non-finite array elements are filtered; finite behavior unchanged. 2 hermetic regression tests added. Gate: `cargo fmt -p cam-ipa -- --check` clean; `cargo test -p cam-ipa --lib --no-fail-fast` 17 passed / 1 failed (`tests::test_context_creation`, pre-existing/env, unchanged). `cargo clippy -p cam-ipa --lib -- -D warnings` still fails on pre-existing cam-ipa lints (crate not in CI clippy loop). *Dependencies:* none.
- **DONE — rectifier ONNX model study/report (2026-12-21, `ses_d6858958bffe9wuAUYvQ2nPRmC`).** Report: [`docs/architecture/20261221-rectifier-onnx-study.md`](../architecture/20261221-rectifier-onnx-study.md). Findings: rectifier is a neural ISP *controller* (stats/metadata -> WB/CCM/tone/zoom params), not an image block; real shipped ONNX is a learned NN (ISPLight CNN+MLP+heads, tract-onnx runtime) while `rectifier_model.rs` is a hand-coded linear mock for tests; docs/spec drift noted (267/11 spec vs 256+52 actual). *Dependencies:* none.

- **LANDED (2026-12-20) — DirectVulkan engine parity + profile replication.** `0e38971a` (branch `agent-direct-vulkan-parity`): the camera AHB is imported as a sampled `VkImage` (the `VkBuffer` route dropped per "all need to use vkimage now"), EE/sharpen/LSC reference gain, ToneStats, ZoneStats and Calibration are emitted (DvStats 84→1668 B with C++/Rust size asserts), the metadata tuning covers gamma/saturation/LSC strength, and the remaining stages (FCS, LDCI, Bilateral, Wavelet, AutoContrast, Colorspace, Rotate, Warp, HdrMerge, demosaic quality) are documented per-stage in `direct_vulkan_plan.rs`. Verified: fmt, clippy `-D warnings` (rectifier+direct_vulkan), cam-isp lib 1009/0 (6 ignored), device tests 5/5 (2 run, 3 skip honestly).
  - **Device facts (2026-12-20):** the Adreno HAL reports `format=0 externalFormat=0 formatFeatures=0x20000 memoryTypeBits=0x18` for the RAW16 input AHB, so no normalised view format can be imported: the three parity tests skip with `AHB input image unavailable`. Supporting it needs a `usampler`/integer-view shader variant. The `DvStats` FFI layout change and the shader atomics still need on-device validation of the values.
  - **Dependencies:** builds on the landed engine I/O seams (`fd9d23c6`); independent of the zero-copy API chain.

- **LANDED (2026-12-20) — output AHB slot sized to the presented frame extent.** The slot was sized to the capture geometry (`worker.rs` latched `state.geometry` from the captured frame, 1600x1200 on camera 20) while the ISP output handed to the presenter is 600x800, so the preview occupied only the top-left corner of the imported AHB texture (`Screenshot_20261220-183907`). Fixed by `4f60a56a fix(anw): size the output AHB slot to the presented frame extent`: the display slot follows the presented frame extent (1:1 presentation per the user decision "stay 1:1 since user want to less interference"; the MNN stable-binding constraint is respected). Device confirmation pending (user-owned rebuild + relaunch).
  - **Dependencies:** landed; the two-previews teardown below was sequenced onto the same branch and landed with it.
- **LANDED (2026-12-20) — two previews shown at once: two latched presenters.** The direct-AHB `ASurfaceControl` layer (`ahb_display`, Path B) stayed latched on the window after the wgpu swapchain took over: the gate at `preview.rs:569-573` only stopped FUTURE AHB presents and nothing hid the already-latched layer (`AhbDisplay` lived for the window lifetime; `present_ahb_raw` only set buffers, `Drop` only released the control). Measured from `Screenshot_20261220-183907`: region A = 600x800 at 1:1 with R/B-swapped channels (the un-swizzled AHB layer), region B = 405x589 = exactly 0.675x (1080/1600) with correct channels (the wgpu swapchain). Fixed by `9064d61a fix(anw): hide the AHB layer once the surface owns the window`: the AHB layer is hidden once the swapchain owns the window. Confirm on device with `dumpsys SurfaceFlinger` layer bounds or the `softisp-burn-surface-off`/`softisp-output-ahb-off` A/B markers (user-owned relaunch).
  - **Dependencies:** landed; device validation pending.
- **AUDIT DONE (2026-12-20) — AHB and present layer lifecycle.** Full audit in [`docs/isp/20261220-ahb-present-lifecycle-audit.md`](../isp/20261220-ahb-present-lifecycle-audit.md): object/state/owner table, 14 ranked defects, and the direct answers (a slot CAN stay busy forever; the swapchain IS left configured after its window; there IS a presenter/window UAF risk). The real defects below are the actionables; the theoretical ones live in the doc.
  - **LANDED FIX 1 (highest) — presenter thread/window/AHB lifetime UAF.** `2e196c4a` (+ `06656dec`): `AhbAllocation` (Arc-shared AHB owner) held by slots, views, the presenter import cache and the release callback; the surface holds its own `ANativeWindow` reference; `on_window_terminated()` parks the presenter, drops its state and resets the latched statics before `release_native_window`; jobs are generation-tagged. Verified: anw check + 95/0 anw unit tests.
  - **LANDED FIX 2 — `busy` lease has no owner token.** Same commits: `SlotLease` owner token (`0` = free), `AhbLease` RAII, `AhbFrame` bundles the view with its lease so `Done.ahb` cannot carry an already-released slot.
  - **LANDED FIX 4 — window-scoped statics never reset.** Same commits: `WINDOW_GENERATION` guards `WINDOW_OWNED`/`FAILED` stores and `on_window_terminated` resets them.
  - **PENDING FIX 3 — unbounded `wait_free` can hang cancel/TerminateWindow.** Add a deadline + stop check; retire on timeout. **Dependencies:** none (the window handshake now exists but runs after the join).
  - **PENDING FIX 9/10/13 (from the audit doc) — release-fence fd leak after slot drop, CPU mapping lock/unlock ownership, `Ok(false)` counted as presented.** **Dependencies:** the landed ownership model (fix 1) is the base.
  - **PENDING FIX 6/7 — AHB layer hide/show error paths and the 2 s stall heuristic.** A failed hide leaves two producers; the stall clock is based on submit, not present completion (false re-show). Fix: gate on actual present completion and only re-show after retirement. **Dependencies:** builds on the landed hide/show (`9064d61a`).
  - **Dependencies (audit):** builds on the landed AHB-layer teardown + adaptive slot extent (`9064d61a`); independent of the zero-copy API chain.
- **PENDING (implementation done, verification/landing pending) — verbose logging floods the log with third-party DEBUG output.** With `/sdcard/download/softisp-verbose`, `naga::front` WGSL lowering lines dominated, rotating the 512 KB log (`crashlog.rs:65 MAX_LOG_BYTES`) within ~86 s so startup diagnostics (engine registration, AHB allocation) were lost. Fix (branch `agent-verbose-log-filter`, `70bf2cec`, anw-only `crashlog.rs` +194/−1): a `WORKSPACE_MODULES` whitelist (25 workspace lib-crate names, exact-crate-or-`::`-prefix match) narrows DEBUG/Trace to the workspace's own modules in `FileLogger::log()` before both sinks (one decision point); INFO/WARN/ERROR always pass; the non-verbose path is inert (the macro max-level gate keeps DEBUG from reaching the logger). 4 hermetic tests. Flood culprit confirmed: `naga-30.0.2/src/front/wgsl/lower/*` DEBUG; vendored `tract-wgpu` has zero DEBUG sites (its timing lines pass the INFO floor).
  - **Dependencies:** landing pending the central gate; then it unblocks the cold-start attribution task below (the startup window survives rotation). Extension path if the cold-start study needs cubecl internals: add `"cubecl_wgpu"` to `WORKSPACE_MODULES` (its pipeline-cache hit/miss + "Compiling {kernel}" DEBUG lines are excluded as noise for now). Note (pre-existing, unchanged): the shim process installs an env_logger at Info max (`android-shim-app/src/lib.rs:270`) — if it wins `set_logger`, FileLogger (and this filter) is inactive there; DEBUG is capped at Info in the shim process anyway.
  - **Minor follow-up (pre-existing, found during the filter work):** `FileLogger::log` constructs `android_logger::AndroidLogger::default()` per record (`crashlog.rs:802`) — hoist it to a stored instance when the logger is touched next (out of scope for the filter commit).
- **PENDING — attribute the ~31 s cold start (process start → first frame).** The 2026-12-20 12:25 tract session took ~30.7 s from process start to engine selection and ~31.3 s to the first frame (`docs/performance/20261220-tract-device-session-validation.md` §5); the startup lines (camera open, first acquire, plan build) were lost to the 512 KB log rotation, so the split (camera-side vs plan-build vs app init) is unknown. **Action:** re-run a session after the verbose-flood filter lands (so the startup window survives rotation), snapshot the log early, and attribute the window; check it against the 2026-12-18 camera RAW-stall work (`no camera frame for Ns` lines). **Measurement line LANDED 2026-12-21** (`0c2b3ee0`, anw-only +8): `engine probe: {n} candidates in {ms} ms` (INFO) brackets `candidate_names` in `Preview::new` — the one unbracketed segment in the window; anw log lines carry the `{elapsed_ms}ms` process-start prefix, so attribution works out of the box; one line per app start AND per background→foreground cycle (the probe repeats on every foreground — the study's multiplicative-rebuild point). Gate: fmt, anw clippy + all-targets, lib 145/0/1 (timing-only, no behavior change). The device run is user-owned (§1.7): cold-start log snapshot before the 512 KB rotation, then background→foreground to read the second probe's ms; if the probe is < ~1% of the window, the study says do nothing or take the zero-ABI registry-cache fallback (b).
  - **MEASURED 2026-12-23 (the startup timeline landed, `fa331cba`; device run on master):** total 4.48 s to first present. Segments: engine_registered 35 ms, init_window 76 ms, engine_probe 15 ms, camera_open 164 ms, **plan_build 2,934 ms**, first_acquire 67 ms, **first_infer 1,178 ms**, first_present 12 ms. plan_build internally: engine A build ~1.18 s (compose ~570 ms incl. per-node logging, ONNX parse + lower 336→290 ops ~160 ms, session create) + **burn warm-up 1600×1200 ~1.05 s** + engine B build ~0.4 s (reuses the lowered graph). **Strong lead:** `cubecl cache: no user cache directory (could not locate home directory); falling back to the temporary directory` - making the cubecl user cache work should cut the JIT kernel compilation inside warm-up AND first inference on later launches. Next targets in order: the cubecl cache, the compose stage, then warm-up. The probe is confirmed NOT the bottleneck (15 ms).
  - **TODO (user request 2026-12-21: "the apk start to first frame shown is a bit long. need to add timer counter to perf what happened there") — a full startup timeline.** Beyond the single probe line, instrument every phase of process-start → first-frame-shown with elapsed counters and emit ONE summary line (e.g. `startup timeline: t0=0 init_window=… engine_probe=… camera_open=… first_acquire=… plan_build=… first_infer=… first_present=… first_frame_shown=…`), each segment also as its own INFO line so a truncated log still attributes the window. Suggested marks (verify against the code before implementing): process start (the existing `{elapsed_ms}ms` prefix origin), activity init / window ready (`anw/src/app/activity.rs`), engine registration + probe (`Preview::new`), camera open/configure (`anw/src/camera/`), first AHB acquire, pipeline/plan build, first inference, first present, first frame actually shown. Keep it gated by the existing verbose/trace flag or always-on-INFO once per start (cheap: ~10 Instants); cache and log once. **Dependencies:** none for implementation (anw-only, timing-only); the analysis run is user-owned on device. Dispatch to a subagent when a slot frees; file ownership: `anw/src/app/*`, `anw/src/camera/mod.rs` marks must coordinate with the P2m configurator branch (which owns camera/mod.rs right now) or reuse its once-logged capability table. **Update 2026-12-24: the timeline itself already LANDED (`aede3aae`, measured in `fa331cba` at the entry above) and the foreground-cycle repeats landed too (`d0912210`): `startup::mark` keeps a per-phase occurrence count (`engine_probe#2=…`) against the same process origin, and the first-inference latch moved into `PipelineRunner` so a rebuilt pipeline reports its own; the summary shape is unchanged. Gate: anw 159/0/1, app-support 51/0, clippy both crates, fmt clean.**
  - **Dependencies:** the verbose-flood filter above (landed 2026-12-20, `a0fabf75` — the startup diagnostics now survive rotation); device run is user-owned (§1.7).
  - **Audit suspect added 2026-12-20 (single-engine audit, N1) — VERIFIED REAL AND EAGER by the 2026-12-21 design study ([`docs/isp/20261221-engine-probe-cost.md`](../isp/20261221-engine-probe-cost.md), `94943074`):** `engine_names_with` (`cam-isp/src/engine.rs:778-787`) instantiates all **10** registered factories per `Preview::new` — app start AND **every background→foreground cycle** (TerminateWindow→InitWindow, automatic, no gesture). The heavy three: the rectifier's **eager** tract ONNX load (`create_default_engine` → `with_default_model` → parse+optimize+compile — NOT lazy; the audit's N1 claim holds) plus **two** full `DirectVulkanContext` create+destroy pairs. Capabilities are static per type for every engine → the descriptors-at-registration fix (option a: an `EngineFactory.capabilities` field + a `u32` caps word on the `RegisterEngine` callback, `ENGINE_ABI_REVISION` 3→4, core + all six engine `.so` rebuilt/re-staged as one set; the shim binary is ABI-free — mismatch fails closed and loud) is **mechanical**. **Study recommendation: MEASURE FIRST (d)** — add one INFO timing line around `candidate_names` in `Preview::new` and fold it into the user-owned attribution run (log lines already carry `elapsed_ms`; the probe window is the one unbracketed segment); if the probe is < ~1% of the window, do nothing or take **(b)** (a registry-internal cache invalidated in `insert`/`remove_by_name` — cam-isp-only, zero ABI risk, kills the multiplicative rebuild waste but not the one-shot cold-start cost); **(c)** (lazy per-name query) rejected — it converges on (a)/(b) or hardcodes registry knowledge into anw. UNVERIFIED in the study (flagged in its §8): the tract ONNX load time, the `DirectVulkanContext::new` cost, the total probe vs the 30.7 s window (100 ms–1 s estimate = two inferences summed), the foreground-cycle rate, and the staged-lib set consistency after an (a) rebuild. *Dependencies:* the measurement folds into this attribution task; an (a) implementation (if approved) should land BEFORE the MNN extraction's test re-wiring touches `cam-isp/tests/common/mod.rs` — C3 landed, so that window has passed; the ABI change now stands alone.

- **ANALYZED 2026-12-22 (present trace + watchdog, `e106c20c`) — the present chain is HEALTHY; the remaining cost is GPU contention + backpressure.** Device trace: every job runs received → lease_taken → import → submit → copy_wait → lease_released → present_begin → present_end; no watchdog fires; no take-without-release path exists (full audit in the branch record). The worker's "output AHB still leased by the presenter" is ordinary backpressure (the worker checks while the presenter still blits the previous frame), and `copy_wait` ~180-200 ms is the GPU blit queueing behind inference on the SAME Adreno GPU (two wgpu devices, one GPU) - zero-copy already removed the CPU copy. Remaining levers: present the AHB directly via SurfaceControl (Path B as the ONLY path - present C3 in flight) so no GPU blit exists, or tune the slot count/backpressure policy. **Also fixed:** the black-screen trap judged unmeasured AHB frames as black; it now requires a MEASURED output (`81bf153e`).
- **PENDING (device log 2026-12-22, master deployment) — stuck output-AHB lease + ANativeWindow_lock EINVAL + black preview.** Every frame: `present failed: ANativeWindow_lock -> Invalid argument (os error 22)` (preview.rs:781; lock at presentation.rs:251/:378), `worker N: output AHB still leased by the presenter` (the Done.ahb lease is never released), the black-screen trap fires (input_mean=85, output 0), while the GPU write works (`burn AHB image: wrote 600x800 ...`). Likely a window-ownership conflict (CPU blit locking while the wgpu surface owns the window) plus a lease leak on the failed-present path. Branch `agent-present-stuck` dispatched 2026-12-22 to trace and fix. *Dependencies:* none; device re-check after the fix.
- **PENDING (discovered 2026-12-24, present-path fixes) — `PendingRelease::complete_all` can race the compositor release callback (UAF).** If `complete_all` takes the entry list and the compositor fires (and frees the context) before the callback is invoked, the trampoline dereferences a freed context before its `completed` check. The "exactly once" guarantee covers double completion, not this free-before-check window; a shared (refcounted) completion flag the callback keeps alive is the fix. Pre-existing since `fc2374e5`, not introduced by the present fixes. *Dependencies:* none; the fix rides the present-fixes branch.
  - **Update 2026-12-23 (`527472db`) — the lease accounting is exact; the observation is presenter backpressure.** Traced end-to-end: the worker takes the slot with `mark_busy` (one `owner: AtomicU64`), the lease rides `Done.ahb` to preview, the release callback clears the SAME `SlotLease` with the same token, and the worker's `is_busy()` reads that same atomic; the bounded `wait_ready` before re-leasing resolves the ~200 ms compositor hold. Production logic unchanged; hermetic lease-state tests (double release, stale owner, mark_busy/drop, wait_ready busy/ready) landed with it. The `ANativeWindow_lock` EINVAL window-ownership conflict remains a separate issue (the present-path audit fixes own it).

- **LANDED (2026-12-23) — FP16 on this device: automatic f32 fallback.** The opt-in `fp16` feature generated WGSL the Adreno 618 driver rejects (`cast_element_i_f16_o_f32`, `slice_assign f16` fail to compile), so the fp16 display tensor never reached the AHB handoff. `e3c5e1a3` fixed the handoff (always upload f32, narrow f32→f16 on-device via a device-side cast) and documented the device limit; the session now also reads the device's cubecl type table (`Device::client().features().types.elem`, F16 needs Conversion + Arithmetic + Buffer) and rolls back to f32 automatically with one warn when the device lacks f16 support. So enabling `fp16` is safe everywhere: it runs only where the driver can compile f16 kernels. *Dependencies:* none. **Follow-up:** the fp16 A/B perf numbers are still unmeasured on a shader-f16 GPU (this device can never run them); re-check on other hardware.
- **DESIGN PRINCIPLE — decoded cost must never exceed forward cost (2026-12-26, offscreen bench data).** Burn 4K→FHD zero-copy offscreen benchmark measured on-wire phases: LITE forward 33.5ms vs decode 750.1ms; FUSED forward 88.6ms vs decode 759.5ms. Decode (~750ms host readback + CPU pack) is ~10-22× the forward GPU compute (~34-89ms). **If decode costs more than forward, the design is wrong:** any work being done in decode (host readback, pixel format conversion, u8 pack, rotation replay) must move into pipeline stages on the GPU, not run host-side on the critical frame path. The residual decode should be bounded by the GPU→AHB handoff (write_display), not by a 24.9MB f32 host readback. **FIXED 2026-12-29 (commit da5f314a):** `ahb_image.rs` adds `write_display_int()` for INT tensors (PackedRgb path via buffer-to-texture copy) and adds `COPY_DST` usage to the AHB texture; `exec.rs` accepts both `PackedRgb` (INT/Words → `write_display_int`) and `FloatRgb` (Float/Planes → `write_display`) in the image path. Perf data (Burn 4K→FHD LITE, offscreen wgpu): decode 750ms → 327ms (2.3x faster), average wall 787ms → 357ms (2.2x faster, 1.3 → 2.8 fps), all frames take zero-copy AHB image path (was 100% host readback). Tests: cam-burn wgpu lib 159/3/2 (3 pre-existing parity failures), clippy -D warnings clean, fmt clean.

**Update 2026-12-26 — perf data captured:** LITE long bench 37 frames: wall 786.7ms/frame (1.3 fps), phases upload 0.3 + forward 33.5 + decode 750.1 + stats 0.0. FUSED long bench 10 frames: wall 871.3ms/frame (1.1 fps), phases upload 17.4 + forward 88.6 + decode 759.5 + stats 0.0. FUSED short A/B: upload 14.7/17.4, forward 101.3/88.6, decode 784.3/759.5. All frames take host readback; zero-copy output not yet exercised frame-to-frame on device.

- **PENDING (user directive 2026-12-22) — redesign the pipeline for real-time speed, ref: arXiv 2611.05008 ("Learned Smartphone ISP on Mobile GPUs: Mobile AI 2026 Challenge Report").** The paper's challenge is RAW Bayer → RGB on mobile GPUs (5MP, Adreno 840 / Mali G1-Ultra): the top solutions reconstruct 5MP RGB in **< 100 ms** with **tiny quantized models (17-242 KB!)**, INT8/FP16, depthwise/separable convs + channel attention (MiAlgo's LKSNet: 3×3 conv preprocess → 7×7 depthwise × 3×3 conv → channel attention → 2× upsample with skip), exported to LiteRT/TFLite GPU delegate. Key lessons for softisp: (1) a LEARNED ISP at this scale is affordable on-device (our 600×800 = 0.48MP is ~10× smaller than their 5MP test → a few ms of model time), (2) tiny quantized depthwise+attention nets beat big conv stacks for quality/latency, (3) measure against a per-megapixel budget (~20 ms/MP on a flagship). Redesign directions to study against our current 500 ms/frame: replace the hand-tuned stage chain (or parts) with a learned model in the cam-rectifier/cam-isp inference path; or keep the fixed pipeline but adopt the paper's efficiency lessons. **Study LANDED 2026-12-24 (`8f1cd9f3`)**: [`docs/performance/20261224-realtime-redesign-plan.md`](../performance/20261224-realtime-redesign-plan.md). Key mapping findings: the per-MP budget applies to the 5.03 MP processed capture, not the 0.48 MP preview (the RFC's "~10 ms" math is not usable for sizing); the in-app ~500 ms is ~45 ms CPU compute + ~460 ms blocked on GPU completion + ~31-36 ms capture/present, multiplied by the 61→290 lowered-op gap (LITE vs FUSED), two workers on one in-order wgpu queue, per-frame readbacks and a 1-slot output AHB; the presenter trace's `copy_wait ~200 ms` is historical (the swapchain presenter was deleted in C3, `24947d98`), so the baseline predates fusion/scoped waits/C3/warm-up. Staged plan (dependency order; each needs its own gate and most a device A/B): **A0** re-baseline matrix + 1-worker knob (**knob LANDED 2026-12-24 `2b46b9db`**: `SOFTISP_PIPELINE_WORKERS`/prop/marker, only `1` forces a single worker; engines build into a `Vec`, count logged once; single-worker path verified correct - shared-atomics backpressure, seq-keyed reorder, per-worker slot rings; gate anw 117/0/1 + app-support 52/0. The re-baseline matrix itself is the device A/B: single vs default worker, medians over >=30 frames, compare fps/period, wait_ms, pending_len, gpu_ms); **A2** one submission-scoped sync per frame (rectifier MLP on CPU/NdArray, stats readback scoped/strided, telemetry drain out of fps runs, cubecl pending-write tuning) → expected -100-250 ms and the prerequisite for trustworthy A/Bs; **A1** present/lease concurrency (Burn output ring 2 keyed to the leased slot, pack submit/wait split off the worker, presenter depth 2; ring 2 stays depth 1 on API < 36 where no compositor release callback exists) → -50-150 ms; **A3** cut GPU work (**A3a LANDED 2026-12-24 `8d0a7b2d`: Burn tail downscale at the preview extent ~648x485 instead of the full 1296x970 RGB tail — `detect_kind` retries the match with tail-downscale ids stripped from both sides, inputs built from the actual chain instead of canonical blocks; `display_fitted_tail_extent` computes exact-integer factor per engine; hermetic tests in kind.rs/runtime_graph.rs/core/core/preview.rs; expected ~25-35% off gpu_ms**; **A3c LANDED: Burn batch parameter uploads into single `isp_params` tensor (~136 f32 values) uploaded once per frame instead of ~26 individual `set_f32` calls — `cam-rust/cam-engine-common/src/isp_params_layout.rs` (`IspParamsLayout` with `ISP_PARAMS_LEN=136`), `cam-rust/cam-burn/src/pipeline/runtime.rs` (`apply_runtime_inputs` packs via `push_at` at layout offsets), `cam-rust/cam-burn/src/pipeline/spec.rs` (`isp_params` as graph input), `cam-rust/cam-burn/src/pipeline/kind.rs` + `pipeline_meta.rs` (`isp_params` in all pipeline input lists); transitional: still sets individual tensors for backward compat until blocks read from `isp_params` slices. Tests: cam-engine-common 99/0, cam-burn wgpu 157/0/2 (3 pre-existing failures: fused_tail_downscale, processes_every_output_format, processes_every_supported_profile — all pre-existing, verified via git stash), clippy `-D warnings` clean, fmt clean.** stats subgraph prune, per-op gpu_ms ranking remaining) → -50-100 ms; **B** track: B1 budget/KPI correction, B2 efficiency transfers (FP16 unusable on this device), B4 hybrid learned tail at 0.48 MP (B4 needs A3a's tail slot — now satisfied), B3 learned RAW→RGB with the current chain as teacher + the debug capture for paired data. *Dependencies:* A2 before A3 measurements; A1 ring 2 needs the real release callback (API 36+); B3 needs the paired RAW↔RGB dataset. Each A/B stage is dispatched as its own subagent task with the doc section as its brief. **Update 2026-12-24:** A2a LANDED (`fa10ab65`: the rectifier MLP runs on the CPU/NdArray device, off the frame wgpu queue); A2b LANDED (`7d49744e`: scoped stats sections + lazy concat, the drain probe is its own opt-in, cubecl queue-depth/pending-write limits configurable); B1 doc correction LANDED (`3c459f4f`: the paper budget at our 5.03 MP capture is ~101 ms, the preview ~10 ms, the Burn tail (1.26 MP) ~25 ms, so in-app is ~5x off the paper and sync-bound, not FLOP-bound). A2's remaining structural item is the persistent mapped stats readback (the `:3190` follow-up); the next stages are A0 (re-baseline) and A1 (present/lease concurrency). **A1 LANDED 2026-12-24 (`f321a8f6`, 3 commits; review LAND; gate: cam-engine-common 97/0, anw 122/0/1, cam-burn wgpu 157/0/2, clippy/fmt clean):** A1a output AHB ring depth 2 on API 36+ (real compositor release callback; `SOFTISP_OUTPUT_AHB_RING` override can only lower; API < 36 stays depth 1; `Done.ahb` now uses the LEASED slot, not `ahb_ring.first()` - the load-bearing fix at the general/Burn arm); A1c presenter depth via the worker's capture backpressure loosened from `queued > 0` to `QUEUED_CAP(2)` (capture order = presentation order via the seq ReorderQueue; occupancy <= 5 frames; no camera starvation - `Done` carries no camera reference); A1b display pack split into `pack_submit` + `PackSubmission::wait`. **A1b is a structural enabler only - the wait is still synchronous, so it is a no-op perf-wise today;** the latency win lands with the deferred-pack-wait completion-fence follow-up below. Two review follow-ups: (1) **deferred-pack-wait completion fence** (`ahb_image.rs:552-558` names it; needs the AHB acquire-fence plumbing + a cam-burn→presenter bridge, the plan's medium-high-risk follow-up); (2) **harden the depth-2 gate on the resolved dlsym symbol** (`txn_set_buffer_with_release.is_some()`) rather than the API level, so a hypothetical API-36+ device without the symbol does not get depth 2 + immediate release. Device A/B is user-owned (baseline vs ring-on vs ring-off via `SOFTISP_OUTPUT_AHB_RING=1`; compare fps/period, `wait_ready`, `pending_len`, "still leased" warnings, camera starvation).

## PENDING (handoff — branches pushed to origin, awaiting central verification + landing) 2026-12-20

> **QUEUED STUDY (user directive 2026-12-22): "study what else is still live in libsoftisp.so and better move out as standalone lib or move to correspondent lib".** First-pass evidence (parent, from the deployed 27 MB core): DT_NEEDED = system libs only (libcamera2ndk, android, log, dl, mediandk, m, c) — every engine already dlopens. Static content by defined-symbol count (30,207 total): **wgpu_core 3,188 + naga 2,710 + ash 1,363 ≈ 7,300 symbols of presenter GPU stack in the core**, android_activity 296, jni 424, cam_ipa 113, cam_isp 40 top-level, cam_engine_common 8, cam_types 6, ndk_sys 22, isp_rectifier 0, **tract 0** (a first-pass "28" was substring noise — `extract`/`ExtractIf`/`extract_bits`/`TextureSelector`; the rectifier's tract lives in libcam_rectifier.so). Headline candidate: **the wgpu/naga/ash presenter stack** (anw/src/{wgpu_present,presentation,wgpu_pack,wgpu_ahb,wgpu_input,wgpu_output}*) is the dominant extractable payload → a display/present library (or into cam-native-android's orbit); secondary: app-support odds (crashlog/startup/capabilities/black_screen_trap) → an app-support crate; the cam-isp static rlib + rectifier feature in the core needs its own inventory (what the core actually calls vs what the engines duplicate). Full study (inventory with file:line, per-candidate size/risk, dependency direction, cut sequence) TO DISPATCH to a subagent when a slot frees; deliverable a docs/architecture design like the cam-mnn/cam-vulkan ones. *Dependencies:* none for the study; any cut depends on the gpu-output device gate landing (it edits the presenter files).
  - **DIRECTION (user 2026-12-22): "move to cam-engine-common and it is valid for vulkan based engine only too. so present layer handle ahb and no need for vulkan at all".** The present layer should be AHB-centric (hand the buffer to the Android compositor), NOT Vulkan-centric: the wgpu/naga/ash payload should leave the core entirely. The shared present/AHB helpers belong in **cam-engine-common** (which must therefore stay Vulkan-free — its leaf rule already forbids wgpu/ash), and the same API must serve Vulkan-based engines (cam-vulkan/cam-burn) as well as MNN/CPU. The question the study must answer with evidence: what does the current wgpu swapchain path provide that direct AHB display (ASurfaceControl, Path B) cannot (rotation/letterbox/scale/format conversion via compositor transforms? multi-buffer pacing?), and whether the wgpu presenter stays as an OPTIONAL fallback behind a feature or is deleted. The study must inventory every `wgpu`/`ash`/`naga` use in anw (grep -rln wgpu anw/src: ahb_display, ahb_output, wgpu_present, wgpu_ahb, pipeline_runner/{mod,ahb,worker}, app/{preview,activity}, crashlog, lib) and classify each: AHB-only (move to cam-engine-common), genuinely-GPU (keep optional), or deletable.
  - **STUDY LANDED 2026-12-24 (`ea1fbe8d`)**: [`docs/architecture/20261224-present-layer-split.md`](../architecture/20261224-present-layer-split.md). Measured on the deployed core (26,959,016 B unstripped; 7,669,568 B stripped; 29,525 defined symbols): the wgpu stack is ≈3.26 MB / ≈42.5% of the stripped core / ≈8,900 symbols (naga 1.43 MB, wgpu_core 1.27, wgpu_hal 0.32, ash 0.14, wgpu facade 0.06, wgpu_types 0.04) — larger than the first pass (wgpu_core+naga+ash ≈7,300). **Key correction:** after C3 the wgpu payload is NOT the presenter; the present layer is already AHB-centric and Vulkan-free in cam-engine-common, and the remaining wgpu code is engine-side AHB staging (`wgpu_input`/`wgpu_pack`/`wgpu_ahb`) plus the marker-gated debug probe. The wgpu presenter stays deleted; Path B's real gaps are compositor geometry (`setGeometry`/`setScale`/`setBufferTransform`, API 29/31), pre-36 release pacing (`setOnComplete` + the previous-release fence), and the acquire-fence handoff from `AhbBinding.fences.acquire`. Classification: **A** (AHB-only, Vulkan-free) = the native-handle helper, the probe's gralloc usage matrix, the AHB slot/lease core; **B** (genuinely GPU) = 11 rows (`wgpu_ahb` imports + probe device creation, `wgpu_input`, `wgpu_pack`, the probe's GPU checks, the worker staging arms, `GpuAhbTarget`); **C** (deletable) = dead `ahb_display.rs` (445 lines), dead surface flags, the `ash`/`wgpu` dependency declarations. **Cut order:** S1 delete `ahb_display.rs` → S2 app-support crate (parallel-safe) → S3 wgpu staging into cam-burn (data-only `GpuEngine` API, `ENGINE_ABI_REVISION` 6→7) → S4 probe out, drop `wgpu`/`ash` from anw → S5 AHB slot/lease into cam-engine-common (after `agent-present-fixes` lands) → S6 present API completion → S7 cleanup. **S1+S2 LANDED 2026-12-24 (`861dbf46`)**: the dead 445-line presenter module is gone and `softisp-app-support` (7 modules, 48 tests) is a workspace member with zero anw call-site edits; gate: anw 159/0/1, app-support 48/0, both clippy clean, fmt clean. **S3+S4 LANDED 2026-12-24 (`836bd2fb`)**: the wgpu AHB staging (`wgpu_input`/`wgpu_pack`/`wgpu_ahb`) now lives in cam-burn behind a data-only `GpuEngine` API (the raw-pointer methods are `unsafe fn` with `# Safety` contracts), the debug probe relocated to cam-burn, and anw has no wgpu/ash/naga code or dependencies left; `ENGINE_ABI_REVISION` is 7, so every engine `.so` must be rebuilt and pushed together with the core (fail-closed). Gate: anw 137/0/1 (22 probe tests moved to cam-burn), cam-burn wgpu 156/0/2, cam-isp 1055/0/5, cam-types 77/0, clippy/fmt clean. Next: S5+S6 (AHB slot/lease into cam-engine-common + present API completion), then S7.
  - **S5+S6 IMPLEMENTED 2026-12-24 (branch `agent-s5-s6`, gate pending):** S5 moves the AHB slot/lease core out of anw (1,482→255 lines) into a new `cam-engine-common/src/present/slot.rs` (1,503 lines: `AhbAllocation`/`AhbView`/`SlotLease`/`AhbLease`/`BufferRelease`/`AhbOutputSlot`, all 21 hermetic tests moved; anw keeps the runtime switches + policy wrapper); the leaf-rule doc is amended (AHB present = shared display protocol, Vulkan-free). S6 adds the acquire-fence handoff to the present API: `view.binding()` → `PresentFrame { binding, lease }` → `present()` hands `binding.fences.acquire.fd` to `ASurfaceTransaction_setBuffer(WithRelease)` (framework owns/closes it), release context built before any failure check so the lease releases exactly once. The failed earlier session's pre-36 pacing work was STRIPPED as unsound (captured `ASurfaceControl*` wrapper can die before the pending transaction completes; no keep-alive guarantee on API 29-35) — it rides the pre-36 follow-up below. *Dependencies:* gate green; device gate (one present run, image + data-buffer slots, no stranded slot on hide/show).
  - **PENDING (from S5/S6) — pre-36 release pacing needs a sound `ASurfaceControl` lifetime first.** The pacing path (`setOnComplete` + `getPreviousReleaseFenceFd`, API 29-35) must not capture the layer's `ASurfaceControl*` wrapper: `AhbLayer::drop` releases it and a pending transaction could complete after. Sound design: query the control from stats inside the callback via `ASurfaceTransactionStats_getASurfaceControls`/`releaseASurfaceControls` (API 29, framework-provided, valid during the callback). Then device A/B for tearing on a pre-36 device. *Dependencies:* none; design §7 follow-up 3 of the split doc.
  - **PENDING (from S5/S6) — S7 cleanup + compositor geometry.** S7: dead surface flags (`Done.presented`, `surface_presented`, `surface_handoff`), constant `window_owned_by_surface`, `preview_presents` surface arg. Geometry: `setGeometry`/`setScale`/`setPosition`/`setBufferTransform` optional symbols for AHB letterbox/rotation (optional, device-tested; design §7 follow-up 4). *Dependencies:* S5/S6 landed.
  - **Follow-ups from the split study (each a dispatchable task; dependencies recorded):** (1) `agent-present-fixes` is the S5/S6 rebase point and blocks the AHB consolidation; (2) wgpu staging → cam-burn (S3+S4, data-only `GpuEngine` API, ABI revision 7) serializes with present-fixes; (3) pre-36 present pacing (`setOnComplete` + `getPreviousReleaseFenceFd`) and the acquire-fence handoff from `AhbBinding.fences.acquire` — deps S5/S6; (4) compositor geometry wiring (optional symbols) for AHB letterbox/rotation — deps S6 + a device test; (5) probe relocation decision (cam-burn marker vs a non-default `ahb-output-probe` anw feature) — deps S3; (6) cam-engine-common leaf-rule doc amendment (AHB present is shared display protocol, not engine-specific) — deps S5; (7) `presentation.rs` window abstraction (`Window` trait design) — deps S6; (8) cam-isp/cam-ipa static rlib inventory (already queued, unchanged).

- **PENDING (2026-12-24, core rlib inventory `42642cd4`) — cam-isp/cam-ipa content in the core, ranked cut list.** Study: [`docs/architecture/20261224-core-rlib-inventory.md`](../architecture/20261224-core-rlib-inventory.md) (51-module table; source-size estimates, not .so bytes). Top candidates in order: **C5** engine-owned chain construction (`IspEngine::build` takes a profile descriptor instead of `Box<dyn IspBlock>`; ≈805 KiB / 35% of cam-isp source; needs an `ENGINE_ABI_REVISION` bump + every engine rebuilt + device validation, highest payoff/risk). **DESIGN LANDED 2026-12-24 (`b7fce890`)**: [`docs/architecture/20261224-engine-owned-chain-design.md`](../architecture/20261224-engine-owned-chain-design.md). Descriptor = `ChainRequest { profile, width, height, bayer_pattern, output_format, opset_version }` (Copy, beside `ProcessParams`; `warp_block` dropped - universally None; A/B stays a `set_stats_enabled` setter). Migration order cpu→rectifier→mnn→tract→burn→dv, core switches at S4, old `build` removed at S5; parity by construction (engines build via the same `build_blocks`/`build_aux_blocks`). ABI 7→8 (add defaulted `build_from`) →8→9 (remove old `build`); land S2-S5 as one branch so the device sees only the rev-9 tip. **Key correction:** the win comes from anw STOPPING references to blocks/profile::chain (construction can stay in cam-isp as the engines' builder library), and from removing the cross-`.so` `Box<dyn IspBlock>` vtable surface (a soundness surface). **Hard prerequisites:** C3 + C4 landed first; present split S3/S4 landed (`836bd2fb`, rev 7 base); C6 decision made on the four in-cam-isp chain consumers (manager/unified_pipeline/auto_profile → migrate to `build_from` at C5 S4; pipeline_builder.rs shim → C6 follow-up re-point its 3 test consumers to `cam_isp::pipeline::builder` and delete after C5 S5 removes old `build`); device `llvm-nm` before/after (baselines cam_isp 765,440 B, stripped core 7,669,568 B). **C5 S1-S4 LANDED 2026-12-24 (`1e6ff031`)**: ChainRequest descriptor + `build_from` on `IspEngine` (ABI rev 7→8); cam-cpu, cam-rectifier, cam-tract, cam-burn, cam-vulkan all have `build_from` overrides; core callers switched (anw preview.rs, cam-ipa EngineManager, cam-core hal_bridge). cam-mnn blocked by missing `~/MNN` (user-owned). **S5 ⏳**: remove old `build()` + rev 8→9 — blocked until cam-mnn compiles (needs `~/MNN` restored). **S6 ⏳**: physical relocation of chain builders — separate later decision. Gate: fmt, clippy `-D warnings`, per-engine lib tests all green. **C3** the CPU engine cluster out of `cam_isp::init()` (≈159 KiB; `libcam_cpu.so` is already in the dlopen list; re-point cam-ipa's `EngineManager` fallback). **C3 LANDED 2026-12-24 (`ca59840e`; gate: cam-isp 1050/0/5, cam-ipa 18/0, anw 117/0/1, clippy/fmt clean; review LAND-WITH-FIXES, fixes are the tracking items below):** `init()` now registers nothing (the CPU factory + the SIMD-backend log are gone; `CpuEngine`/`register_cpu_engine` stay public, no cluster code deleted); cam-ipa's `EngineManager::new` errors on a registry miss instead of implicitly constructing CpuEngine; every test that resolved "cpu"/"auto" via the registry now registers CPU explicitly (both `tests/common/engines.rs` copies, cam-mnn integration, cam-vulkan registry test, two examples). **Logic review: LAND-WITH-FIXES** — the diff is correct for the device app + all CI paths, test integrity intact (zero deleted/weakened tests), ABI/parity holds (`ENGINE_ABI_REVISION` still 7). Tracking items the review found (parent records): (1) **cam-ipa-sk CLI runtime regression** — its four `IpaContext::new` sites register nothing, so every runtime command now hard-fails on a registry miss (fold into the §9.7 CLI decision below); (2) **dormant-ABI consumers** — `jni/src/lib.rs:26` `nativeInit` returns 0, `libcamera-ipa` `ipa_create` returns null, and anw's dormant `softisp_anw_init` returns -1 where they previously got a CPU context (fold into C4); (3) **device explicit-`cpu` gate** — `SOFTISP_ENGINE=cpu` now needs `libcam_cpu.so` staged (the shim lists it under OPTIONAL_DEPENDENCIES, whose comment is now misleading); the standard staged-lib flow is unaffected. Device smoke is user-owned (§1.7). **C4** cam-ipa + the legacy C ABI out of anw — **LANDED 2026-12-24 (`6f3153f4`)**: removed `cam-ipa` + `rectifier` feature from anw (both Cargo.toml declarations), deleted the 5 dormant cam-ipa-backed exports (`softisp_anw_init/start/stop/present/process_and_present`), kept the 3 cam-ipa-free control exports (`cancel_pipeline`/`pipeline_cancelled`/`debug_command`), added `cam-ipa` as a dev-dependency for the one test-only use. Gate: fmt, clippy `-D warnings`, check clean (~2s). cam-ipa stays in the workspace for `cli`/`jni`/`libcamera-ipa` frontends. Dormant-ABI consumers outside anw (`jni`, `libcamera-ipa`) remain as separate owner decisions. C4 prerequisite contract for C5 satisfied: no cam-ipa in anw's cdylib graph, rectifier off for anw, shim dlsym surface unchanged. Quick wins: **C8** delete the orphan `cam-isp/src/isp_params.rs` (a cam-types duplicate), `match.rs`, dead `pipeline_builder.rs`/`profile_builder.rs` (audit correction 2026-12-24, branch `agent-orphans`: `isp_params.rs` was an uncompiled duplicate of cam-types, `match.rs` and `profile_builder.rs` were declared but unconsumed, and `pipeline_builder.rs` was KEPT - 3 test files consume its shim; a follow-up C6 candidate re-points those tests to `cam_isp::pipeline::builder` and deletes the shim); **C1** EIS consolidation into cam-motion (two EIS implementations today); **C7** engine-only modules → cam-mnn (`mnn_io_plan`/`upload_cache`/`warp_engine`/`fused`/`gpu_watchdog`) and `contracts`/`runtime_config` → cam-engine-common; **C6** a dev/tools crate for the pipeline tooling + no-consumer modules (delete-vs-keep is an owner decision). **Before/after bytes:** a device `llvm-nm` run (recipe in §8; baselines cam_isp 765,440 B, cam_ipa 58,804 B, stripped core 7,669,568 B) turns the estimates into .so bytes. *Dependencies:* C5 after the present split S3/S4 lands; C3/C4 touch the engine registry and the shim's dlsym surface; each cut is its own branch + gate.
> **Lint cleanup LANDED 2026-12-21** (`6b8af1ad`, branch `agent-mnn-lint-clean`, 4 commits + a parent tail-fix round): cam-mnn's moved test targets + examples now pass `cargo clippy -p cam-mnn --all-targets -- -D warnings` (the C3 follow-up 3 gap) — the CI `rust-lint-full` can now carry that step. The cleanup fixed: unused trait imports (removing where the receiver is `Box<dyn IspEngine>` via vtable, keeping where concrete), constant-size `chunks_exact(_mut)` → `as_chunks`, empty format literals, needless `mut`, redundant closures, needless range loops, type aliases for complex tuples, `&PathBuf`→`&Path`, expect-with-format → unwrap_or_else/panic, contains-vs-any, drain-collect → mem::take, doc-list indentation, dead allows. Behavior unchanged (probe measurements identical).

Each branch below is pushed to `origin` and must be verified by the receiving session (AGENTS.md §1.10: rebase onto `origin/master`, `touch` sources, `cargo clean -p` the crates, run the gate, then land). Worktrees for them live under `~/worktree/` until removed.

> **Handoff consolidation 2026-12-21 (user directive: push all subagent work, mark pending, clear the branches):** every subagent branch is now on `origin` and its local worktree/branch is cleared as soon as no gate is consuming it. Pickup state per branch:
> - **`agent-cam-vulkan-move` @ `23939723`** (origin) — the DirectVulkan engine move EXECUTED per the design: `a870b503` the atomic cut (35 files: engine/sys/plan → `cam-vulkan/src/{engine,sys,plan}.rs`, the 18-artifact `direct_vulkan/` dir, both DV integration tests + the registry test re-homed, `cam-vulkan/build.rs` owning `link_direct_vulkan()` span AND its call site (R5) via `cam-build-support`, `cam-isp` loses the `direct_vulkan` feature + optional `cam-native-android` + the now-unused `cc` build-dep, `anw` gains the optional `cam-vulkan` dep with `direct_vulkan = ["dep:cam-vulkan"]` + the import re-point) + `23939723` gate findings (crate-level FFI lint allows with cam-isp's rationale; `bayer_to_quads`/`compute_zone_stats` widened `pub(crate)` → `pub` for the moved tests). **Gate GREEN** (post-rebase onto `c80b3809`): fmt; cam-isp rectifier clippy + **1038/0/5**; anw `--no-default-features` and `--features direct_vulkan` checks; cam-vulkan clippy `-D warnings`, lib **37/0**, `--all-targets`; `ORT_SKIP_DOWNLOAD=1` cam-isp all-features. Design-vs-tree corrections the executor made: cam-vulkan/build.rs consumes the landed `cam-build-support` (design recommended copying the helpers); anw had NO cam-vulkan dep to re-point (added optional); the design's line counts were stale (dv-blocks landed). **PENDING: logic review (§1.10 behavior change) → C3** (the deliberate `ci:` change: add cam-vulkan to the clippy/test/clean-rebuild loops with libvulkan-dev pinned, closing the gate gap; + the doc-sync sweep) → land. Device validation of the moved engine is user-owned.
> - **`agent-burn-gpu-output` @ `15dceda7`** (origin) — **SUPERSEDED 2026-12-22**: the branch's commits are on master (rebased: `fe9fb8c4` GPU display write, `5b6204da` review fixes, `cdceeaca` rotate-in-pack, plus the ahb_image.rs/GpuOutput/take_gpu_ahb_written surface) landed by the concurrent session; **remote + local refs deleted 2026-12-29** (session-end cleanup — master's ahb_image.rs/worker.rs carry the richer post-rotate/stride surface); the device gate now applies to the normal master deployment (the app is running @ `0f267c3bc52f` with burn_wgpu+FUSED, 5 engine candidates). Compile gate was GREEN (post-rebase, incl. the ORT all-features combo; cam-burn 85/0/1, anw 145/0/1). Original note kept for the record: **device gate** (user-owned: redeploy the FIXED libs first — `./build-test-libs.sh --core-only && ./push-test-libs.sh` from a worktree, device libs currently PRE-FIX 09:42; then relaunch with the trace marker; visual check no R/B swap / no tiler discard) → then land. Review findings F1/F2/F4/F5 are fixed in-branch; F3/F5-F8 procedure notes live in the entry below.
> - **`agent-dv-blocks`** — **LANDED 2026-12-21** @ `39650dbf` (rebased from `798ee9b2`; 7 commits + F1 doc nit + StageTuning rebase-compile fix). Gate: `cargo fmt -p cam-isp -- --check` clean; clippy `-p cam-isp --lib -D warnings` clean for `rectifier`, `direct_vulkan`, and `rectifier,direct_vulkan`; `ORT_SKIP_DOWNLOAD=1 cargo check -p cam-isp --lib --all-features` clean; `cargo test -p cam-isp --lib --features rectifier --no-fail-fast` 1035/0/5; `cargo check -p cam-isp --all-targets --features rectifier,direct_vulkan` clean. Combined/direct_vulkan lib-test binaries could not link on this Termux API24 host (`AHardwareBuffer_release` undefined symbol in libandroid link) — compile gate passed; device/host run still pending. Review: LAND (`ses_d692812c7`).
> - **`agent-contracts-seam`** — **LANDED 2026-12-21** @ `81cb8cce` (rebased from `8dd66874`). Gate: `cargo fmt -p cam-isp -- --check` clean; `cargo clippy -p cam-isp --lib --features rectifier -- -D warnings` clean; `cargo test -p cam-isp --lib --features rectifier --no-fail-fast` 1035/0/5; `ORT_SKIP_DOWNLOAD=1 cargo check -p cam-isp --lib --all-features` clean. No review needed (pure re-exports, green by construction).
> - **`agent-hygiene-batch`** — **LANDED 2026-12-21** @ `0475a390` (rebased from `9e03b26b`). Gate: `cargo fmt --all -- --check` clean; `cargo clippy -p cam-isp --lib --features rectifier -- -D warnings` clean; `cargo check -p cam-isp --tests --features rectifier` clean; `cargo check -p cam-mnn --lib` clean.
> - **`agent-mnn-cleanup`** — **LANDED 2026-12-21** @ `ccc04615` (rebased from `5b3c4dec`; staged libs copied into worktree for gate). Gate: `cargo fmt --all -- --check` clean; `cargo clippy -p cam-mnn --lib -- -D warnings` clean.
>
> Subagent-workflow pickup: all five branches are self-contained on origin; `git log origin/<branch>` and the entries here are the record. Local worktrees were removed as their gates released them.
>
> **Dev-task branches added 2026-12-21 (subagent slots hit provider 429s; the main agent completed the work directly in the worktrees, then handed off):**
> - **`agent-build-m0`** — **LANDED 2026-12-21** @ `7b7e27e7` (rebased from `70578cdd` + 1 gate-fix commit). Gate: `cargo fmt -p cam-build-support -- --check` clean; `cargo clippy -p cam-build-support --lib -- -D warnings` clean; `cargo test -p cam-build-support --lib` 15/0. Fixed 2 test-compile errors (PathBuf Display in fsx test, borrowed Path in ndk test). Zero consumers. Next after M0: M1 (cam-mnn switches to the crate) per the design doc's M0-M4.
> - **`agent-isp-hygiene`** — **LANDED 2026-12-21** @ `bc9c8f84` (rebased from `bf279bb6`). Gate: `cargo fmt -p cam-isp -- --check` clean; `cargo clippy -p cam-isp --lib --features rectifier -- -D warnings` clean; `cargo test -p cam-isp --lib --features rectifier --no-fail-fast` 1038/0/5; `cargo check -p cam-isp --all-targets --features rectifier` exit 0 (no unexpected_cfgs).
> - **`agent-build-m1`** — **LANDED 2026-12-21** (`e306da67`, rebased from `205cb64b` + gate fixes): build-support **M1** — cam-mnn/build.rs consumes `cam-build-support` for the 14 generic helpers (−448 lines in cam-mnn, +12 across Cargo.toml/lock). Gate: fmt; cam-build-support clippy + **15/0**; **cam-mnn clippy `-D warnings`** (after dropping the 7 unused imports, 3 orphaned doc blocks and 3 empty banner sections the scripted removal left); cam-isp rectifier check. Next: M2-M4 per the design doc.

> **Triage 2026-12-21 (main session):** `agent-present-blit` — clean merge vs master (presentation.rs untouched since base; no equivalent landed), TEST-AND-LAND, gating in this session. `agent-burn-forward-perf` — NOT superseded (master's runtime_graph.rs still clones per frame, no upload memoization) but CONFLICTS with the landed telemetry in `runtime_graph.rs` — rebase + resolve, then cam-burn gate (long rebuild from the profile change). `agent-burn-gpu-output` — NOT superseded (the landed 2026-12-20 AHB work is presenter-side and in the branch's base; this is the engine-side half: AhbBinding extent, `ahb_image.rs` texture import, GPU display-tensor write, anw GPU output window); the concurrent session owns it and was ACTIVE at 03:0x (force-pushed a re-rebased branch `2bc585f0` onto origin after forward-perf landed) — the main session stood down from it; their entry above + the device gate (user-owned) are the record. `agent-mnn-io-phase-a` — SUPERSEDED-DROP confirmed by content comparison (the landed version has the plan/executor split, 29 plan tests, fd-size guard, output_ahb rejection, fold_params bound; the branch's "Device fills AHB fields" policy is dead per the phase-B design study option (c)); the remote ref was deleted 2026-12-21 to complete the removal the entry above records. Local: `agent-libcamera-dropin` — STAGED, still BLOCKED-ON-X for runtime (milestone-1 libcamera 0.8 ABI drop-in; work preserved in `~/worktree/libcamera-dropin`; keep local, never push). **Stage 1 DONE 2026-12-21** (`c3ec3735` + `1aef99f3`): the C++ shim is now a standalone `-shared` library in `libcamera-dropin/shim/` (plain `make`, no rustc cdylib/version script), exporting the full libcamera surface — verified `make check` → `OK: 394 dynamic symbols, SONAME libcamera.so.0.8` (8 libstdc++-form trampolines generated; 3 libc++ internal hidden symbols removed from the expected list with justification, not faked). **Stage 2** exists as a standalone `class-traits` crate (own `[workspace]`; 3 tests pass) plus the Rust backend now built as `libsoftisp_camabi.so` (`cargo build -p libcamera-dropin` ✅; fmt ✅). Remaining: `libcamera-base.so.0.8` second-SONAME shim, runtime validation on a Linux host with `/dev/video*` + GStreamer, backend loading/deployment wiring, legal review of the interop posture. `agent-tract-ahb-input` — STALE-ARCHIVE (0 ahead / fully merged, clean worktree; B2b itself is the paused ROADMAP zero-copy task, unaffected); worktree + branch removed 2026-12-21.

- **`agent-burn-gpu-output`** @ `4810b71c` (rebased onto latest master `b54905f7`; 6 commits: `986e8adb` extent on `AhbBinding`, `a0667216` AHB→wgpu texture import, `2343a59e` GPU display-tensor write, `60faa05c` anw GPU output window, `ee7c56c5` PresentFrame arity fix, `4810b71c` logic-review fixes F1/F2/F4/F5) — Burn output zero-copy GPU write (ROADMAP TODO above). **Gate GREEN 2026-12-21 (post-fix, post-rebase)**: fmt; clippy cam-types/cam-burn default+wgpu/anw `--all-features` (the C2 cam-mnn re-point included); cam-types 60/0; cam-burn **85/0/1** (83 + the landed memoization double-run test); anw lib **145/0/1** (139 + present-blit's 6). **Device build PENDING (user directive 2026-12-21: main-agent focus = cargo test/clippy, builds pending, subagents may fmt)**: the fixed-libs rebuild+push (`./build-test-libs.sh --core-only && ./push-test-libs.sh` from the worktree) is paused — cargo cache warm (the killed cubek/burn partial progress survives; resume is incremental). **WARNING: the libs on the device are the PRE-FIX 09:42 build — do NOT relaunch for the device gate until the fixed libs are deployed**, or the gate would test code without the F1/F2/F4/F5 fixes. The trace marker is staged but inert until then. Logic review verdict + procedure notes below. **Remaining: the device gate** — after the fixed libs deploy, relaunch with `/sdcard/download/softisp-burn-image-trace` (marker staged 2026-12-21 — it latches via OnceLock, so it must exist BEFORE launch), confirm `wrote WxH from tensor` (the authoritative frames-flowing signal; the worker's `Burn output AHB image render on` only proves the window is GPU-backed) + a correct screenshot (no R/B swap, no tiler discard) — visual confirmation user-owned. Rebase + compile gate DONE (`4810b71c` on `b54905f7`). **Then land.** **Device run 2026-12-21 (fake camera + burn engine + vk-timing + burn-image-trace, after the fake-camera geometry fix `628faf2e`):** no crash and the fake frames now match the pipeline extent (2592x1940); `worker 0: Burn output AHB image render on` logged once, BUT every `burn_wgpu timing` line reports `gpu_display=0 gpu_input=0` with `readback_bytes=5028952` (~5.0 MB display readback) per frame, no `burn AHB image: wrote WxH from tensor` trace line (the marker existed before launch), and no cam-burn fallback warning (extent mismatch / undersized slot / import failure). So the zero-copy GPU AHB write is NOT actually exercised frame-to-frame yet: the visual gate would pass while testing only the host decode. Root cause found (subagent `ses_d675a480`): the sensor is rotated (orientation 270 → `rotate_mode=3`), and `exec.rs` gates the AHB image write on `rotate_mode == 0` (the graph RGB output is pre-rotate `saturation/output`, so orientation is replayed on the host in `decode_rgb`); the skip was silent. `worker.rs:1441` only proves the window/branch was taken, and `gpu_display` is set only by the staged `GpuDisplay` handoff (the image path sets `gpu_ahb_written` instead), so it cannot distinguish image-vs-host. Readback arithmetic matches exactly: display 5,028,480 B + stats 472 B = 5,028,952 B. Secondary extent mismatch: the slot is the rotated 970x1296 while the pre-rotate tensor is 1296x970, so keeping the gate is correct until the image path learns rotation. Diagnostic fix `eacc1e48` (one-time skip warning + silent-fallback warns promoted to warn-once), gate GREEN (fmt; clippy cam-burn default+wgpu; cam-burn lib 87/0/1 and wgpu 94/0/2); **Rotation-aware zero-copy IMPLEMENTED `022af732`** (rotate in the AHB pack shader: `dims.z`=mode, `dims.w`=source width, all modes 0-5; `pack_extent`/`image_extent` accept the rotated extent; `write_display` returns the presented extent; Rust mirror tested pixel-for-pixel against `rotate_frame`). Gate GREEN: fmt; clippy cam-burn `--features wgpu`; `ahb_image` 5/0; cam-burn wgpu lib 96/0/2. Device-only checks remain: rotated AHB dump vs host decode, presenter orientation, tiler behaviour, first-frame-after-resolution-change fallback, perf delta. The libs currently in `/sdcard/download` predate this fix, so a rebuild+push is needed for the next device run. **Device run 2026-12-21 22:05 (rotation build):** the display readback is gone (`readback_bytes` = stats only, 472/80/864 B) and `wrote 970x1296 from tensor` repeats, BUT after frame 1 every output is black (`rgb mean [0,0,0]`, 9 × `presented a black frame … display=ahb alpha_max=0`; exposure 0.55-0.66, so not exposure). Also the fake generator is static noise (it ignores `seq`). Perf: ~500-534 ms/frame (inference 380-455, capture 75-81); phases upload 15-23 / forward 20-367 / decode 163-291 ms. Worktree `~/worktree/burn-gpu-output` fixed both: `71aaf9bc` animated CFA-aware SMPTE colour-plate fake camera (bars shift per seq, moving band; unit tests) and `ea83bbae` stats fix + trace probe. Root cause of the "black" report: the zero-copy AHB path leaves no host mapping, so the stats summarized an empty slice ([0,0,0], alpha_max 0) - it was a stats blind spot, not black pixels; stats now print "(zero-copy AHB: content unmeasured)" and only warn when bytes exist. The pack shader was audited against `rotate_frame` for all modes (gather correct, alpha=1.0, full viewport); trace-only diagnostics now log the dims uniform and read the written AHB back (COPY_SRC only in trace mode). Gate GREEN: fmt; clang both; anw 167/0/1; cam-burn wgpu 97/0/2. Device run 23:52 confirmed the AHB content is real (`pack 1296x970 rotate 3 -> 970x1296`, `readback … mean [80.6,96.6,102.8] max [255,255,255] alpha_max 255`). Residual host-decode frames were then root-caused as **first-frame-after-(re)allocation only** (the slot extent depends on the presented extent of a finished frame; 1 fallback frame per worker per pipeline start/rebuild, steady state 0) and are now named by a one-shot reason log (`4739b055`, anw-only, gate running). **User decision 2026-12-22:** the first frame per worker per (re)allocation may be dropped as a last resort - accepted and noted (the device run confirmed only 2 host frames at start, steady state fully zero-copy). Discovered follow-up: `AhbOutputSlot` is built with a hard-coded `generation = 0` (`worker.rs:229`), so the `ImageKey` generation component in `ahb_image.rs` never changes and its address-recycling protection is inert (latent, not observed - retired slots keep allocations alive). **LANDED `9ad00523` 2026-12-22** (user confirmed the device gate; post-rebase gate: fmt, anw 177/0/1, clippy `--all-features --no-deps`).
  - **Logic review: LAND-WITH-FIXES** (`ses_d69cf6f99f`, 2026-12-21): design sound — extent contract consistent end-to-end (slot extent → engine exact-match render → presenter capacity check can never fail an engine-written frame), cross-device layout protocol coherent (COLOR_ATTACHMENT_OPTIMAL handshake + bounded/CPU waits serialize the two VkImages over one AHB), lease lifecycle leak-free on every traced path (worker Ok/Err, submit failures, stale generation, freeze mode, preview handoff), fallback chain byte-correct (host `decode_rgb` at every level; CPU-window path unchanged), the R/B-swap CPU-blit fallback unreachable in Burn builds, no drift collisions with landed master (forward-perf input-side only; present-blit dormant; `cam-isp/src/engine.rs` untouched). **Fixes folding in pre-landing**: F1 (`ahb_image.rs` — reclaim the boxed buffer BEFORE the fallible import; a persistently failing import leaked one `Box<wgpu::Buffer>` per frame), F2 (`worker.rs` — restore the dead `SOFTISP_BURN_GPU_AHB_OFF` gate on the image branch; `is_image()` is unconditional so the flag disabled nothing), F4 (`wgpu_present.rs` — move the `PresentJob` doc line the arity fix stranded above `PresentFrame`), F5 (`exec.rs` — OnceLock-rate-limit the per-frame GPU-AHB-failure warn). F3 resolved as procedure: the cam-burn `burn AHB image: wrote …` trace is the authoritative frames-flowing signal; the worker's once-log only proves the window is GPU-backed.
  - **Device-gate procedure notes (review's ranked predicted risks):** (1) first-frame (and post-resolution-change) host decode is EXPECTED — the slot starts at the capture extent, so frame 1 mismatches and frame 2+ takes the GPU path; zero `wrote` lines → check `rotate_mode != 0` / missing wgpu setup (both silent) / import failure (warn, now rate-limited). (2) the trace marker must exist BEFORE launch (OnceLock latch, `ahb_image.rs:35-39`). (3) an R/B-swapped screenshot points at the pack shader's plane order or a flipped `rgba` flag, not the (unreachable) fallbacks. (4) tiler discard only on the first frame after a slot reallocation → a COLOR_ATTACHMENT_OPTIMAL handshake timing gap; persistent discard → the presenter's initial-layout mapping. (5) a worker wedging mid-pack → the engine's unbounded `poll(wait_indefinitely)` in `pack()` (`ahb_image.rs:321-324`). (6) **F7 follow-up (pre-existing, PENDING)**: `ahb_output_probe.rs:554-562` imports a GPU-filled AHB as `TextureUses::UNINITIALIZED` — the same tiler-discard hazard this branch fixed for the presenter; passing `COLOR_TARGET` would make the probe's PASS/FAIL trustworthy on tilers. *Dependencies:* rides AFTER `agent-burn-gpu-output` lands — that branch edits `ahb_output_probe.rs` in flight (verified via its diff), so an independent fix now would conflict; diagnostic-only.
  - **Dependencies:** builds on the fd-only API and the extent contract; forward-perf landed ahead of it (the anticipated rebase-serialisation) — the landing rebase must carry the branch across the runtime_graph memoization + C2 cam-isp restructure (file sets expected disjoint; verify at rebase).
- **`agent-dv-blocks`** @ `210185f4` (stacked branch on the dv-stages tip, worktree `~/worktree/dv-blocks`, 6 commits) — **IMPLEMENTATION COMPLETE, gate running** (this session; subagent `ses_d697e8815f`). User directive 2026-12-21 ("some isp blocks are identity and yet to impl. check and impl it"). CHECK result: the CPU-side blocks have NO identity stubs (input sources work via hooks, `pipeline_all` via the `isp.pipeline` custom op, every other block builds real Proto nodes); the gap was the **DV engine's catch-all**. IMPLEMENTED: **Grayscale** (luma replicated into the 3-channel display contract), **Crop** (AspectCropBlock's top-left Slice semantics mirrored; caller declares the crop rect as output geometry), **ChromaticAberration** (analytic grid regeneration in-shader + bilinear resample; numerically verified against a Python mirror of `generate_ca_grids` + GridSample, max err 2.8e-17; the no-strength variant stays unsupported — its GridSample nodes reference undeclared inputs), **BayerProc partial** (BuiltinDemosaic/FullProc map onto the existing head+demosaic/wb/ccm stages — the Conv weights are value-identical to `DemosaicBlock::conv_weights`; the mode rides StageTuning; Int16Direct's raw-CFA-forwarding contract has no display-path form). STRUCTURAL, documented with precise reasons: NoiseEstimate (side-output map, no consumer path), Watermark (blend colour is an unreachable runtime input, push block full), YuvInput (input-format contract), Depth (dual-input), Pyramid/SuperRes/TemporalDenoise (multi-scale/multi-frame), Plugin (no fixed semantics). Bit layout: flags 14/15/16 stage bits + CA corner-strength 17..24 (`q/64`, clamped) — **disjoint** from the legacy/rotate/colorspace fields; `config_y` untouched (full through bit 30); `DvIspParams` still 128 B; C++ twin mirrors the constants; shader artifacts regenerated with glslangValidator (verified byte-reproducing the pre-existing artifacts before editing) + the 16-bytes-per-line .inc generator (round-trip checked). Gap table now: 21 stages applied / 12 unsupported kinds, each with a documented reason; regression test walks all 12. **Early type-error gate: 6/7 green, 1 failure found + FIXED** (fresh target dir; the implementer could not compile — the 10-item assumption list held except one): fmt, clippy ×3, rectifier 1029/0, and `ORT_SKIP_DOWNLOAD=1 cargo check -p cam-isp --lib --all-features` all PASS (2m41s — the AGENTS.md ort workaround is verified working on this Android host); the combined-feature lib-test compile failed on the new structural-kind test: `crate::blocks::WarpBlock` does not exist — the real Warp-kind reporter is `WarpGridBlock` (`blocks/warp.rs:98`, `new(target_width, target_height)`; rustc's "similar name" help suggested `GpuWarpBlock`, also a valid Warp reporter). Fixed (`9b618287`, test verified passing; a PRO-chain comment referencing the same phantom type reworded). **Status 2026-12-21 (later):** dv-stages LANDED (`5e5df9ad`) → the re-stack is DONE (`git rebase --onto 5e5df9ad ca006649`, 7 commits @ tip `798ee9b2`; the .spv/.inc conflicts resolved by regenerating from the merged .comp — all four artifacts verified byte-identical to a fresh glslangValidator run; the one gate failure — the phantom `WarpBlock` — was fixed pre-rebase in `9b618287`→rebased). **Logic review: LAND** (`ses_d692812c7`) — no logic blockers; the reviewer INDEPENDENTLY re-verified: CA parity (re-ran `.tmp/ca_parity.py`: max err 2.776e-17, incl. the width-based-nf quirk + the align_corners generation/sampling mismatch), artifact byte-identity (all four shaders + the unmodified stats shader as control, plain `glslang -V`), bit disjointness repo-wide (only writers touch bits 0..3 / 25..31 free; `ca_strength_q` ↔ shader decode ↔ getter exact, q=255 → 3.984375 exact), StageTuning derives/re-export/tuning-before-classify ordering, every structural reason, all 13 regression-test constructors real, and the isp_pixel order (CA-before-LDCI is the only consistent placement — `ca_stage` ignores its input color and resamples `isp_src_color`). **Observations (documented, hand-built chains only):** negative CA strength degrades to zero (the shader carries the per-channel signs in constants — asserted in a sys.rs test); Crop ignores `target_w/target_h` (caller-contract driven; the crop branch is arithmetically identical at 1:1 geometry — verified; larger-than-input rects yield a margin, no OOB); BuiltinDemosaic's own emitted graph clips raw INT16 to [0,1] without sensor_max normalization (pre-existing, semantically suspect — the classification maps onto the fused normalized form, an interpretation not value-identity); FullProc's real graph is an out-of-repo `SpaceToDepthEx` custom op (the weight-identity claim holds value-by-value for all 4 patterns — verified). **Device-run risks (reviewer-ranked):** (1) SPIR-V regeneration shifts existing-stage codegen (regalloc/scheduling) — parity tolerances (mean≤6/p99≤16/max≤32/region≤8) skip on this host; the device run is the first real check — watch p99/worst-region drift vs the dv-stages baseline; (2) the device run exercises NONE of the new stages (no chain emits them — flags never set; follow-up (1)'s synthetic-chain device test is the only real validation — set expectations before calling any of the four "applied"); (3-6) CA extremes/CA+rotate+crop combos, grayscale display contract (no risk found), crop even-snap (all documented). **Remaining:** final gate (running) → fold the F1 nit (plan.rs:15-22 module header: the stage-order doc predates CA/grayscale — one line) → rebase onto current origin/master (reviewer verified clean: master's new commits touch bench_4k_to_fhd + ROADMAP, the branch touches neither) → re-gate (comment-only delta) → push branch with the landing (§1.10; not on origin yet) → land. *Dependencies:* satisfied (dv-stages landed).
- **LANDED 2026-12-21 — move the direct_vulkan engine to `cam-vulkan` and make it independent** (user directive 2026-12-21: "todo move direct vulkan to cam-vulkan and make it independent.") @ `ef0eec3b`: the atomic cut executed (53 files: engine/sys/plan → `cam-vulkan/src/{engine,sys,plan}.rs`, the 18-artifact `direct_vulkan/` dir, both DV integration tests + a re-homed registry test, `cam-vulkan/build.rs` owning the `link_direct_vulkan()` span AND its call site (R5) via `cam-build-support`; `cam-isp` loses the `direct_vulkan` feature + optional `cam-native-android` + the unused `cc` build-dep; `anw` gains optional `cam-vulkan` with `direct_vulkan = ["dep:cam-vulkan"]` + the import re-point + the static `cam_vulkan::register()` wiring). **Gate GREEN** (post-rebase: fmt; cam-isp rectifier clippy + 1038/0/5; anw ±direct_vulkan checks + `--all-features` clippy; cam-vulkan clippy `-D warnings`, lib **37/0**, `--all-targets`; ORT all-features). **Logic review LAND-WITH-FIXES** (`ses_d68086fd`): faithful move (bodies re-pointed only, C++/shaders byte-identical renames, R4 assert twins both sides, R5 span+call site together, cam-isp zero DV code residue, cycle-free `cam-vulkan → cam-isp` only) with ONE HIGH finding FIXED pre-landing (`1b8bf654`): `anw/src/app/activity.rs` never called `cam_vulkan::register()` after the move dropped cam-isp's registration block → `select_engine_by_name("direct_vulkan")` silently returned None in the static build (the dlopen path masked it). C3 included (`acefbf9c` ci: cam-vulkan added only to the libvulkan-dev-installing loops + an Android-gated test compile gate; `11bbe9b7` docs re-point; the C++ comment fix). **Device validation of the moved engine remains user-owned** (the dlopen boundary unchanged; regression check). Design record below. **Design sketch LANDED** ([`docs/architecture/20261221-cam-vulkan-engine-extraction.md`](../architecture/20261221-cam-vulkan-engine-extraction.md), `b87800ff`, 495 ln): inventory = 2,493 Rust ln (3 files, 31 unit tests) + 3,412 C++ ln + 2,426 GLSL ln + ~1.3 MB committed SPIR-V/`.inc` leave cam-isp; `cam-vulkan` today is an 87-line packaging shell (rlib+cdylib, `cam-isp` dep WITH `features=["direct_vulkan"]`) — a REAL implementation move, though the dlopen boundary (`libcam_vulkan.so` + `softisp_vulkan_register`) is unchanged, so for the production APK it is effectively a packaging move. **Verdict: cycle-free but the engine↔FFI cut is ATOMIC** (the engine consumes its FFI types directly — `direct_vulkan.rs:16`, `direct_vulkan_plan.rs:26-30`; "move FFI first, engine stays" recreates the cam-mnn cycle) → Strategy A leaf extraction, one branch, small commits, tip = first green state. Blast radius: 13 touchpoint classes (T1-T13); cam-ipa/cam-binder/cli clean; FFI types leak nowhere outside cam-isp; anw's only concrete-type deps = `DirectVulkanEngine` + `supports_dma_buf()`. **Three stale premises corrected** (§0): ci.yml has NO explicit direct_vulkan combo and no ORT_SKIP_DOWNLOAD gate (a real gate gap — cam-vulkan compiles in CI only via the two `--workspace --doc` steps); dv-blocks has NOT landed (hard gate R1); cam-vulkan is a thin shell, not a half-moved engine. **PR-1 IN FLIGHT** (branch `agent-contracts-seam`, subagent `ses_d691cadb5`): widen `cam_isp::contracts` with `BlockKind`/`StageTuning`/`ColorSpace` re-exports — three lines, green by construction, lands the seam answer ahead of the atomic move (the only seam widening the move needs; strictly optional — plain `cam_isp::` paths work as cam-mnn uses — but the right home). **Execution deps:** `agent-dv-blocks` lands first (it edits exactly the files the move relocates — R1 hard gate). *Unblocks:* the DV engine evolves independently of cam-isp, matching the cam-mnn/cam-burn crate structure.
  - **Sketch follow-ups (§6, folded; details + deps in the doc):** (1) gate the move on dv-blocks landing; (2) **close the direct_vulkan/cam-vulkan CI gate gap** — add cam-vulkan to the clippy/test/clean-rebuild loops with libvulkan-dev pinned (actionable at the move's C3); (3) `cam-isp-cpp` shared build-support crate — the `setup_cc_for_android`/`abi_dir`/NDK-helper duplication would become a THIRD copy (same proposal as cam-mnn follow-up 5); (4) phase-2 contracts move into cam-types (PR-1's re-exports join that slated move); (5) capability-trait alternative to the anw downcast (only if R2 bites); (6) doc-sync sweep (~30 docs/isp + 6 architecture + AGENTS §2/§3/§8) at C3 (cam-mnn C4 precedent); (7) device validation of the moved engine (APK rebuild + shim registration + on-device parity `--ignored` — user-owned, regression check not new behavior); (8) verify the no-MNN `--workspace --doc` C++ link posture (R6) + pin libvulkan-dev; (9) `cc` build-dep audit in cam-isp after the span leaves (R7); (10) stale C++ comment `direct_vulkan.cpp:111` ("mirrored by DirectVulkanFlags" — type no longer exists; pre-existing, carried from dv-blocks follow-up 3) — fix in passing during C1. **Key risks (R1-R9)** in the doc: dv-blocks sequencing (hard), anw downcast across dlopen (sound via same-source rlib), the 128-B/1668-B assert twins (move together — no drift), the C2 build-span-orphan scar (span + call site move together), no-MNN --doc C++ link posture unverified.
  - **Follow-ups discovered by the implementer (PENDING):** (1) **device parity for the new stages** — `test_direct_vulkan_ahb.rs` covers profile chains only; grayscale/crop/CA need a synthetic-chain device test with a CPU reference for the fused approximations (CA grid math is Python-verified host-side; the full shader path needs a device run). *Dependencies:* this branch landing. (2) **Stale doc** — DONE 2026-12-21 (`abfe39b9`): `docs/isp/20261218-direct-vulkan-parity.md` synced with the landed stages (config_y layout, full flags mask, parity matrix, structural gaps). *Dependencies:* none. (3) **Stale C++ comment** — `direct_vulkan.cpp:111` claims the flags are "mirrored by DirectVulkanFlags in direct_vulkan_sys.rs"; that type no longer exists (pre-existing) and the mirror list now lacks the new constants. *Dependencies:* none. (4) **CA neighbourhood cost** — the CA stage adds 12 `isp_src_color()` evaluations/pixel (same class as the tracked LDCI workgroup-tile follow-up; both flag-gated, no chain emits them today). *Dependencies:* none. (5) **Stats-vs-crop geometry** — the stats pass measures the full input frame regardless of the crop stage (consistent with the downscale precedent; geometry stages don't change the measurement domain) — worth a doc line if crop ever ships in a profile. *Dependencies:* none.
- **`agent-dv-stages`** — **LANDED 2026-12-21** (`5e5df9ad`, 8 commits ff-merged onto `f10a9117`: scaffolding `bc749235`-era … F1 fix `1eb67814` … docs `5e5df9ad`; gate GREEN post-rebase incl. the new canonical `ORT_SKIP_DOWNLOAD=1 --all-features` check, rectifier 1029/0/5, combined **1061/0/5**, all-targets clean; review LAND-WITH-FIXES with F1/F2/F4 folded exactly as recommended — the fixes are mechanical and were the reviewer's own prescriptions, so no re-review; worktree + branch removed). **Device validation PENDING (user-owned):** the parity integration tests skip honestly on this host (the Adreno ICD exposes no dma_buf import) — real-frame validation of the new stages + the F3 single-application contract check ride the next device build/deploy cycle. The lost session's DirectVulkan-stages task (all remaining blocks implemented with exact CPU-block math; `direct_vulkan_plan.rs` gap table in sync; CPU-parity tests extended) was finished across three subagent generations (the first two died on provider TLS errors; the third — `ses_d69ee4eb1` — completed): 6 commits, `5e908fb7`→`7cdb1a19`, rebased to `bf7505b6`→… on `f9dc38dc`. **Gap table final**: applied = head/lsc/demosaic(+5 subtypes)/wb/ccm/fcs(absorbed into CCM+tone, replace-not-add)/tone-gamma/ee/ldci/wavelet/auto_contrast(gated)/rotate(mode via `IspBlock::rotate_mode()`)/bilateral/colorspace(6 modes via the StageTuning channel)/saturation/display/downscale/stats(6 kinds)/Identity; unsupported with precise reasons = Warp (grid IS obtainable via `ProcessParams::warp_grid` but the direct path has no runtime input upload — needs a storage-buffer binding + staging buffer + FFI param on all four `run_*` entries; two semantic questions need a device run; no profile chain emits Warp), HdrMerge (needs three exposure frames — single-dispatch blend is mathematically unavailable; no profile chain emits it), Pipeline (MNN's `isp.pipeline` op shape; reported not reinterpreted), plus a documented catch-all for specialised blocks no chain emits. Demosaic-quality decision: the chain blocks are box/conv (no edge-directed option exists on them; CPU reference IS Malvar; parity test measures the box-vs-Malvar gap). The rebase conflict (`build.rs`) resolved by merging `f9dc38dc`'s restored `link_direct_vulkan()` with the branch's 9 `rerun-if-changed` additions (3 `.spv` + 6 image-in artifact lines — the restored 10-line list was a subset). **Gate GREEN 2026-12-21** (separate target dir, all steps): fmt; clippy rectifier / **direct_vulkan-alone** (the f9dc38dc gate-gap lesson exercised) / rectifier+direct_vulkan clean; lib tests **1029/0/6** (rectifier preserved) and **1061/0/6** (combined, +32 DV tests, 600 s run); `--all-targets` check clean (7m20s); the parity integration tests skip honestly off-device (5 ignored — they need an Android device with Vulkan AHB import; **device validation remains** as a user-owned step alongside the gpu-output device gate). Pre-existing master residue surfaced by the all-targets check: `tests/probe_unpack_blc_fused.rs:18` still carries `#![cfg(feature = "mnn")]` after C2 deleted the cam-isp `mnn` feature (`unexpected_cfgs` warning — the branch did not touch the file; C3's test-migration scope). **Logic review: LAND-WITH-FIXES** (`ses_d6973a2dd`, after a TLS kill of the first attempt) — one required fix + doc hardening, no structural blockers: config_y layout sound on all three sides (Rust/GLSL/C++ mirror exact, bits disjoint, 128-B assert triple-checked), stage math mirrors its references (EE and colorspace *exactly*, all six colorspace modes), classifier exhaustive (51 kinds), parity design honest. **F1 FIXED** (`aa4302e5`): the bilateral `sigma_s` comment/code mismatch — the code computed `(radius+1)/2` = 1.0/1.5/2.0 while the documented contract (and the introducing commit) says `kernel/2` = 1.5/2.5/3.5; flat-field parity cannot catch it (d=0 cancels the spatial weight). Reconciled code-side (`radius + 0.5`), all four shaders + regenerated .spv/.inc. **F2/F4 FIXED** (`43f7edd2`, docs): the LDCI comment now cites `ldci.rs`/`shader5` as the FORMULA source and `apply_ldci` for the BOX convention only (the CpuEngine family differs — luma-multiplicative, strength clamped [0,1] — non-flat HEAVY/PRO frames diverge structurally by design); the module doc itemizes the stage-order deviations (wavelet∘saturation commute; EE/bilateral/colorspace do not) and the tuning first-wins multi-instance caveat. **F3 → device-run contract check (PENDING note):** the FCS absorption is single-application (physically correct, documented) but a literal MNN chain replay applies the CCM diagonal + brightness twice — the device run must compare against MNN output with a real AWB CCM + non-zero brightness and confirm single-application is the intended contract before the stage counts as "applied" in any product sense. **F6 follow-up (PENDING):** the AC S-curve multiplier reads `ProcessParams.tone_params.contrast` with no `isp.tone` fallback (asymmetric with gamma/saturation resolution; MNN writes `scalars.contrast` from `isp.tone.contrast`) — equal only when the caller keeps both in sync; PRO's AC block is neutral so no shipped impact. *Dependencies:* none; a resolution-design decision. **F5/F7/F8:** informational (edge-ring conventions documented in-shader; quantisation clamps safe for all shipped values; unconditional saturation/gamma is pre-existing base design).

**Remaining:** ~~rebase + re-gate + land~~ DONE (see the LANDED header). The stacked `agent-dv-blocks` rebase onto the landed tip is DONE (`--onto 5e5df9ad ca006649`, 7 commits; the .spv/.inc conflicts resolved by regenerating from the merged .comp — all four artifacts verified byte-identical to a fresh `glslangValidator` run); its final gate is running. Pre-existing master residue noted during the re-gate: `tests/probe_enable_fused_stages.rs` carries an unused-import warning (the branch never touched the file — C3/C4 hygiene scope).
  - **Dependencies:** none (files disjoint from the extraction cut + the burn/present branches); not on origin yet (local branch; will push with the landing).
- **`agent-burn-forward-perf` — LANDED 2026-12-21** (`25a00796` + `ac7ed002`, rebased from `03ffee4e`/`35790362`; remote branch deleted) — interpreter host-work cuts (borrow initializer handles, `from_data` by value, `Shape::as_slice`) + **memoized per-input graph uploads** + test-profile opt-level 1 for the 15 burn/cubecl/wgpu hot deps (names validated against Cargo.lock; test-profile only — shipped builds unaffected). Rebase conflict with the landed telemetry resolved (memoized inputs skip the upload, so `note_upload` counts only real uploads — `upload_bytes` stays exact). Gate: fmt ✓, cam-burn lib **83/0/1**, clippy `-D warnings` ✓, `--no-default-features` ✓, `wgpu` ✓. Logic review **LAND**: memoization verified sound from the vendored sources — cache key total over dtype+shape+raw bytes (derived `PartialEq` over all three TensorData fields), every interpreter op out-of-place (no in-place mutation of a cached GPU tensor), slot indexing safe (frame input bypasses the cache; `lowered` is an `Arc`), no lock held across the op loop, shape change forces re-upload, sessions rebuild on resolution change, output-byte invariance proven. **Remaining: device A/B of the `burn phases` forward column** (user-owned, §1.7). *Follow-ups:* (1) **test gap — CLOSED 2026-12-21** (`cc67500a`, branch `agent-burn-memo-test`): `runtime_graph_input_memoization_is_byte_stable_across_identical_runs` (ndarray Heavy@64×64 — double-run byte identity via `TensorData::as_bytes`, structural cache contract (frame slot `None`, param slots `Some`), cache coherence, AND the inverse check: a changed input re-uploads and produces byte-different output) + `..._on_wgpu` (`#[cfg(feature="wgpu")]`, Fused@128×96 — the same core on the device backend). Gate: cam-burn lib **84/0/1** (ndarray test green) + the wgpu test **ran green on this host** (4.56 s — the wgpu byte-determinism assumption verified, no tolerance relaxation needed; note CI has no GPU, so the wgpu test runs only where a Vulkan device exists — same posture as the pre-existing wgpu tests). (2) **poison-masking judgment call** — the `input_cache` mutex fails loud on poison (AGENTS §1.2 defensible: a panic inside `from_data`'s `check!` poisons the lock and every later frame fails with "poisoned", masking the original panic); since the cache is optimization-only and slots are written atomically, `unwrap_or_else(PoisonError::into_inner)` would keep the session alive — kept fail-loud for now, revisit if device runs show masked panics (deps: device observation). (3) nit — the cache-hit path does two `input_cache[index]` lookups with an `expect`; binding once via `if let Some(cached)` removes it. (4) nit — the lock spans the whole staging loop; harmless today (one worker per session, async-enqueue uploads) but would serialize concurrent frames' staging if a session were ever shared across threads.
  - **Dependencies:** landed ahead of `agent-burn-gpu-output` (the rebase-serialisation the entry below anticipated — gpu-output rebases onto this).
- **`agent-present-blit` — LANDED 2026-12-21** (`66ca7e04`, rebased from `8ed48a2f`; worktree + remote branch removed) — word-wise presentation blit + format-aware identity branch (anw/src/presentation.rs only, +331/−6: `PixelOrder`, `pixel_copy()`, `convert_word()`, `NearestIndex`, `present_with_order()`, memcpy fast path when source order matches the window + nearest-neighbour scale otherwise, 6 new hermetic tests). Gate: fmt ✓, anw clippy `-D warnings` ✓, `--all-targets` ✓, anw lib **145/0/1** (139 + 6). **Remaining: device A/B of the `present X ms` column** (user-owned, §1.7). The gate also caught (and a follow-up commit `4b9a1fec` fixed on master) a rustfmt ordering slip from the C1 module-inception amendment — the C1 fmt check had run before that amendment.
  - **Dependencies:** the identity branch goes fully live only once the display pack emits RGBA natively (after `agent-burn-gpu-output` lands).
- **`agent-mnn-io-phase-a`** — **REMOVED 2026-12-21 (stale)**: phase A LANDED via `593c6f41` + `b545881f` + `23b0c8d5` + `8483384f` (ff-merged, gate green, review LAND — see the 2026-12-20/21 status block); the branch's work was superseded by the landed rebased version. Worktree + branch deleted. Phase B (anw builds `IspIo` for MNN) remains governed by the design-study entry (option (c) recommended, pending user sign-off).

- **PENDING (discovered 2026-12-22) — cam-isp test-target warning tail.** `cargo check -p cam-isp --all-targets --features rectifier` is green but noisy: warnings in probe_tail_downscale_fused (unused `n`), probe_whole_chain (unused import `IspBlock`), probe_med_timing + probe_isp_stepwise (unused `IspEngine`), probe_float_rgb (needless parens ×5, unused `w`), gen_api_docs example (unused `Proto`, unused `vi_bytes`, never-read fields, 2 dead fns), plus more behind them. The 2026-12-22 hygiene batch fixed the imports it could confirm by inspection (3 files) and landed; clearing the rest needs one pass per file WITH a compile (they are pre-existing, not branch regressions). *Dependencies:* none; a subagent can do it if it is allowed a clippy run by the parent. **Update 2026-12-23 (`57eb8106`, part 2):** removed the genuinely unused `IspBlock` import in `probe_med_aux`; the checked file set was re-derived and the remaining 13 warnings are the trait imports that calls on `dyn Trait` receivers require (kept deliberately) plus dead code already `#[allow]`ed with a why. Fully closing it needs a per-file pass WITH a compile.

**Carried-over outstanding priorities (moved out of AGENTS.md 2026-12-20 — AGENTS.md now holds GENERAL rules only; project-specific actionable items live here):** workspace-wide `clippy -D warnings` gate; bridge (`cam-binder` / `cam-hal`) integration tests — PENDING/actionable (the former AGENTS.md "P3", not otherwise tracked in this ROADMAP). The former "P1" (wire `AndroidHalIspBridge` / `V4l2IspBridge` into `cam-hal-android` / `cam-binder`) and "P2" components (Neural zoom / AF-VCM → `GpuWarpParams`; `colorspace` HSV→RGB; gyro-aware HDR alignment) are already tracked in this ROADMAP's live list — only the two P3 items were untracked and are recorded here so they are not lost.

- **PENDING — restore the local MNN build capability (environment gap, 2026-12-21).** `~/MNN` disappeared between 2026-12-20 (the retraction note above proved the `mnn` feature compiling against it) and 2026-12-21 (recovery batch: the directory is gone; cause unknown — user-side removal/move). Current mitigation: build.rs's archived-wrapper fallback (`cam-rust/lib/aarch64-v8a/libmnn_wrapper.a`, check-only) keeps compile/clippy gates working WITHOUT a real MNN build; runtime `mnn` tests and any lib rebuild stay blocked until the tree is restored (user-owned — it is an external multi-GB checkout, not repo content). Companion gap: the untracked `cam-rust/lib/` + `cam-isp/lib/` artifacts must be copied into every fresh worktree before any `mnn`-feature gate; candidate fix `scripts/stage-worktree-libs.sh` (copy + the shared-target touch/clean preamble) so worktree setup is one command. *Dependencies:* none; unblocks the C1 MNN-side gates (copy mitigation already applied to `mnn-extract-c1`'s queue) and any future worktree mnn verification.
