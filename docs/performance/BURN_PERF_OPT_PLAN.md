# Burn Engine Performance Optimization Plan

Status: **plan** — read-only audit + ranked backlog, 2026-12-19.
No production code changed in this change. Verification is pending the
main agent (see §5).

Scope: the Burn Vulkan path (`cam-burn`, the `burn_vulkan` /
`burn-wgpu` backends) as the priority perf concern over `burn_cpu` and
over the MNN path. Read first:

- `docs/overview/ROADMAP.md` — burn_vulkan performance item (~line 841),
  burn output zero-copy TODO (~line 936), burn pipeline-path TODO
  (~line 1042), critical-duration optimization backlog (~line 1464).
- `docs/isp/20261210-burn-vulkan-vs-mnn.md` — the full findings study
  (Diagnosis 6 is the phase breakdown).
- `docs/isp/20261215-burn-cubecl-jit-memory-aot-analysis.md` — the JIT
  memory / AOT lever.
- `cam-rust/cam-burn/src/engine.rs`, `pipeline/exec.rs`, `pipeline/decode.rs`,
  `pipeline/runtime_graph.rs`, `pipeline/mod.rs`, `features.rs`.
- `anw/src/wgpu_pack.rs` (GPU display pack into AHB),
  `anw/src/wgpu_input.rs` (GPU input), `anw/src/presentation.rs` (CPU
  blit), `cam-rust/cam-types/src/frame.rs` (`FramePhaseTimings`).

---

## 1. Current state (cited)

Bench (Mesa Turnip, 1920×1080 LITE, `bench_engine_backends`):

- `burn_vulkan` **167–178 ms avg** per frame vs **`mnn_vulkan` 87–95 ms** —
  MNN ~1.85× faster (`ROADMAP.md` ~line 841, findings doc Verdict).
- Cold first frame **5.5–7 s** (shader/kernel compile); warm-up for the
  graph landed in `0b963764` (`warm_up()` in `engine.rs`).
- GPU execution is **at par** with MNN: burn `stats` ~67–77 ms (≈67 exec +
  1 batched readback) vs MNN `forward` ~76 ms
  (`docs/isp/20261210-burn-vulkan-vs-mnn.md`, Diagnosis 6).
- Batched readbacks (rectifier 4→1, stats 5→1) saved **−24 ms**
  (191.64 → 167.75 ms). GPU-side u8 quantize cut the frame readback
  24.9 MB → 6.2 MB (frame 24.8 → 19.9 ms) — but the readback is **not
  payload-bound on UMA**: the fixed ~4.5 ms wgpu round trip dominates vs
  MNN's 0.9 ms zero-copy (AHB handoff).
- Remaining gap ~80 ms (2026-12-19 ROADMAP): rectifier predict ~40 ms
  (burn-only — the bench's mnn row runs no rectifier; ~0.5 ms/lazy op at
  test `opt-level = 0`, GPU exec+sync ~9), frame sync+pack ~20 ms, host
  upload/enqueue partly opt-0-inflated.
- **Landed since the findings doc** (2026-12-13): Burn packs the display
  tensor on the GPU directly into the AHB (`anw/src/wgpu_pack.rs`,
  6c095c22) and the input is bound on the GPU (`anw/src/wgpu_input.rs`,
  `begin_gpu_input`); stats parse on a reader thread (`stats_rx`); the
  rectifier runs on a background thread (`burn-rectifier`); the shipped
  engine is `burn-wgpu` (`burn/wgpu`), not `burn-vulkan`, on this device
  (native `burn/vulkan` is rejected by the Adreno driver — Diagnosis 3).
- Rectifier cadence (`SOFTISP_BURN_RECTIFIER_STRIDE`, default **1**):
  at stride 2 the rectifier cost is amortised — measured
  `167.75–178.20` → `~177.07` (within noise of stride 1's own spread);
  stride 2 is the recommended opt-in, the shipped default stays 1.
- **JIT/AOT** (`docs/isp/20261215-burn-cubecl-jit-memory-aot-analysis.md`):
  ~85 kernels per 1600×1200 FUSED graph, 286 kB WGSL text, ~37 MB RSS
  warm-up delta (94.7 → 115.4 MB at 3840×2160); the only unblock for the
  driver compile is wgpu 30's `PipelineCache` (Vulkan), wired in the
  vendored `cubecl-wgpu`.

## 2. Phase attribution — where the 167–178 ms goes (LITE, 1920×1080)

Best-case instrumented run (`.tmp/bench_vulkan_gpuquant.log`, exit 0,
non-black). Engine-side phases only; the presentation blit (§2.4) lives
in the app and is not inside the bench.

| Phase | ms | Notes |
|---|---|---|
| **setup / predict** — features + rectifier infer + guards | 54.4 (stride 1) | features ~6–13 ms (CPU, opt-0) + rectifier up 0.4 + fwd 27.4 (enqueue) + first 12.5 (GPU exec + round trip) + rest 0.1 + guard 0.1; on skip frames 0.1 ms (stride 2 → ~26 ms avg) |
| **upload** (context + input clone + frame deinterleave) | 14.1 | mostly CPU deinterleave + `Tensor` upload; partly opt-0-inflated (APK builds at opt 2) |
| **forward** (lazy graph build + dispatch) | 11.9 | ~0.4–0.6 ms per lazy op at test `opt-level = 0`; not GPU time |
| **decode — stats** (GPU exec + 1 batched readback) | 77.2 | ~67 ms main-graph GPU execution finally surfacing at the first sync + ~4.5 ms round trip + small host parse |
| **decode — frame** (GPU pack → readback) | 19.9 | ~4.5 ms fixed round trip + u8 pack/rotate/memcpy host loop (opt-0) + GPU tail; f32 path was 24.8 ms before the u8 quantize |
| **tuned params / misc** | ~2–3 | |
| **total** | **178.2** | batched readbacks + u8 quantize hold the run-to-run spread at ±8 ms (167.75–191.64 across rounds) |

Two facts frame everything else:

1. **GPU execution is at par with MNN** (~67–77 ms main work vs
   MNN's `forward` ~76–84 ms). Burning more GPU kernels or FFI ops does
   not close the gap.
2. **The residual is structure, not throughput** — 4 rectifier readbacks
   (now 1), a ~20–25 ms frame readback, per-frame lazy graph build, and
   opt-0 host code. The largest single item is the rectifier
   (burn-only — the benched MNN row runs no rectifier).

### 2.4 Presentation blit (outside the engine, outside the bench)

`anw/src/presentation.rs::present()` does a per-pixel BGRA→RGBA CPU
copy (`anw/src/presentation.rs:197`) — the ROADMAP's #12. It is
independent of the engine phase split above and is what the app pays
before `ANativeWindow_post()`. With the GPU display pack (wgpu_pack.rs)
landed, the engine hands the AHB to the compositor and the CPU blit is
the fallback path — see §3.

### 2.5 The ~80 ms remaining gap (2026-12-19 ROADMAP)

```
167–178 ms burn  −  87–95 ms mnn  ≈  80 ms
  ├─ rectifier predict ~40 ms (burn-only; ~0.5 ms/lazy op at opt 0)
  ├─ frame sync+pack ~20 ms (fixed wgpu round trip)
  └─ host upload/enqueue — partly opt-0-inflated (APK builds opt 2)
```

Because the bench's MNN row runs no rectifier, the burn-only rectifier
item is the single biggest lever, followed by the frame readback.

## 3. Ranked optimization backlog

Expected savings at 1920×1080 LITE, stride-1 build. "Latency" =
single-frame visible path; "Concurrency" = hides work in another window
(does not shrink single-frame latency).

| # | Lever | Expected Δ | Single-frame? | Status / dependency |
|---|---|---|---|---|
| 1 | GPU-side output handoff: pack the display tensor into the output AHB on the GPU (done, 6c095c22); **compositor-level AHB handoff + blit removal** (P2h, ROADMAP #1/#12) | removes ~20 ms frame readback + the CPU blit | Yes | **PARTIAL** — engine-side copy removed by default and binding hardened; compositor handoff + blit removal still TODO. Depends on P2b/P2h fence lifecycle (display release fence, acquire fd ordering) |
| 2 | Rectifier off the critical path: background thread (landed `burn-rectifier` thread, `predict()` hands features to the worker when a cached prediction exists) + **rectifier cadence** (`SOFTISP_BURN_RECTIFIER_STRIDE=2`) | ~26 ms avg (stride 2); ~52 ms on run frames | Yes | **PARTIAL** — thread landed; stride default is still **1**. Shipping stride 2 is a separate, separately-tested decision. Bench asymmetry (MNN row runs no rectifier) means the measured gain overstate the app win |
| 3 | Stats readback on a reader thread (landed 2026-12-13) with **cadence + scene-change force** (`SOFTISP_BURN_STATS_STRIDE`, forced on by the controller's scene-change signal) | ~0 ms steady-state (readback off the visible path; stats are parsed off-worker) | Concurrency | **DONE** (with 2026-12-13 stats readback); remaining: 3A does not need fresh stats every frame (ROADMAP #2 — extend gating to 2nd/4th-frame cadence) |
| 4 | GPU-side u8 quantize + batched readbacks (landed) — done | frame 24.8 → 19.9 ms | Yes | **DONE** — not payload-bound; further byte cuts do not close the gap |
| 5 | JIT/warm-up + **`wgpu::PipelineCache` (Vulkan)** for the vendored `cubecl-wgpu` | first-frame 5.5–7 s → ~1.03 s warm-up class | Latency (cold) | **TODO** — `docs/isp/20261215-burn-cubecl-jit-memory-aot-analysis.md`; the only unblock is the driver-compile skip; unassigned upstream (cubecl #1749 Option A) |
| 6 | Opt-level measurement at APK settings: restore per-package test-profile opt-level for hot deps instead of reverting the build-time trade-off | host enqueue/upload columns understate the shipped binary (0.4–0.6 ms per lazy op at opt 0 → substantially less at opt 2); likely the only real frame-time delta from this class | Yes | **TODO** — `[profile.test.package.*] opt-level = 0` artifact (findings doc); re-measure after landing, do not trust test-profile numbers as shipped |
| 7 | Host upload/enqueue: per-slot host scratch pool (landed `09c95a62`) + per-slot upload dedup (landed `20dbcfe1`) — extend to the burn pipeline | small (~1–3 ms) | Yes | **PARTIAL** — pool landed; burn's `frame_tensor` deinterleave (CPU, ~13 ms incl. tensor construction) is the remaining item |
| 8 | Frame sync+pack / CPU blit removal (P2h, `anw/src/presentation.rs:present()`) | ~10–20 ms at 1080p (more at 4K) | Yes | **TODO** — ROADMAP #12; same dependency as #1 |
| 9 | Sync fd ordering: camera acquire → Vulkan waitSemaphore; GPU completion → display release (P2b/P2h fence lifecycle) | removes both copies on GPU (ROADMAP #11/#13) | Both | **BLOCKED** on P2b/P2h fence lifecycle; `cam-ipa::fence.rs` has `SyncFence`/`AhbFenceState`, the app slot uses CPU handoff only |
| 10 | Zeroing audit: skip `MemBuffer`/`AHardwareBuffer_allocate` zeroing where the GPU/camera fully overwrites (P2h, `ZeroPolicy`) | warm-up + first-frame time | Latency (cold) | **TODO** — audit first; skip clear only for fully-overwritten buffers |
| 11 | Input AHB zero-copy bind (`FrameStager` retired; camera AHB bound to session input — landed, `anw/src/ahb_input.rs`); pre-bound camera targets + acquire/release fences still TODO (P2h) | removes host staging copy | Both | **PARTIAL** — reader grants GPU_SAMPLED_IMAGE; host u16 bytes remain as fallback |
| 12 | Presentation: AHB-output path stays default; wgpu-surface presenter is a perf experiment, not trusted (P2j) | unknown; do not ship | n/a | **TODO** — not the default; do not gate the plan on it |

## 4. Burn-specific vs shared with the MNN path

**Burn-specific** (no MNN equivalent):
- Rectifier predict on the visible path (the bench's MNN row runs no
  rectifier): features + infer + `sanitize_ccm`/`guard_awb_gains`,
  currently ~50 ms per run-frame with stride 1. Mitigations: background
  thread (landed), stride cadence (opt-in, default 1), feature-contract
  alignment (landed 2026-12-11).
- Lazy per-op graph build: ~0.4–0.6 ms per lazy op at test opt 0
  (main graph ~11.9 ms + rectifier ~15–27 ms). Not a GPU cost; it vanishes
  at APK opt 2 but is invisible in the bench.
- Wgpu fixed round trip ~4.5 ms per synchronous `into_data()` — the batch
  fix removed most of it; the frame readback (~20 ms) and the rectifier's
  first readback (~9–12.5 ms) remain.
- JIT/AOT: 85 kernels per FUSED graph, ~37 MB RSS warm-up delta,
  5.5–7 s cold first frame. Only `wgpu::PipelineCache` unblocks the driver
  compile; cubecl vendoring is required.
- GPU display pack into the AHB (landed): engine-side copy removal +
  `anw/src/wgpu_pack.rs` compute pass. No MNN equivalent needed; MNN
  already writes straight into the AHB.
- IR-IR runtime graph vs generated models: the default is the runtime
  graph (`burn-runtime-graph`, models under `src/generated/` kept as
  maintenance/reference). Regenerating or re-lowering must not change
  behavior.
- `SOFTISP_BURN_RECTIFIER_STRIDE` / `SOFTISP_BURN_STATS_STRIDE` /
  `SOFTISP_BURN_RECTIFIER_OFF` env gates.

**Shared with the MNN path** (must stay consistent):
- The zero-copy / AHB output handoff (P2b/P2h), the CPU presentation blit
  (ROADMAP #12), the compositor-level AHB handoff, sync fd ordering
  (P2b/P2h), upload dedup and scratch pool (landed 2026-12-17 era),
  stats cadence (P2h #2), first-frame warm-up, fp16-range guards,
  the opt-level measurement discipline.
- The three-stage ONNX→MNN isolation is MNN-side, but the *principle*
  (models are memory-only, never regenerated at runtime) is shared with
  burn's IR-IR runtime graph.

## 5. Exact verification commands for the main agent

**Docs-only change (this PR):** `grep -c '<<<<<<<\|>>>>>>>' ROADMAP.md` → 0,
`cargo fmt --check` if any Rust moved (none).

**Gate (from repo root, Termux — no device needed):**
```bash
cargo fmt --all -- --check
# clippy per-crate loop (warnings = errors)
for crate in cam-types cam-engine-common cam-hal cam-hal-android cam-hal-linux cam-isp cam-core cam-onnx cam-motion cam-binder cam-native-android; do
  feat=""; [ "$crate" = "cam-isp" ] && feat="--features rectifier"
  cargo clippy -p "$crate" --lib $feat -- -D warnings 2>&1
done
cargo clippy -p cam-burn --lib -- -D warnings
cargo clippy -p softisp-anw --all-features --no-deps -- -D warnings
# hermetic tests
for crate in cam-types cam-engine-common cam-hal cam-core cam-onnx cam-motion cam-native-android; do
  cargo test -p "$crate" --lib --no-fail-fast
done
cargo test -p cam-isp --lib --features "rectifier" --no-fail-fast
cargo test -p cam-burn --lib --no-fail-fast
cargo test --workspace --doc --no-default-features --no-fail-fast
cargo test --workspace --doc --all-features --no-fail-fast
# compile-only gates for the feature-gated paths
cargo check -p cam-burn --features vulkan --all-targets
cargo check -p cam-burn --all-features --all-targets
```

**Device probes (user-side, needs Vulkan + the bundled MNN runtime):**
```bash
# critical-path instrumentation, 4K, stats on/off
# (the probe moved to cam-mnn in the backend extraction — needs the MNN libs)
PERF_FRAMES=40 cargo test -p cam-mnn --test probe_4k_perf perf_critical_path \
  -- --ignored --nocapture

# burn vs mnn backend bench — build first, then run the binary directly
# (cargo test's runner poisons the Mesa probe; see the findings doc)
cargo test -p softisp-anw --features "burn burn-vulkan" \
  --test bench_engine_backends --no-run
LD_LIBRARY_PATH="$PWD/cam-rust/lib/aarch64-v8a" \
  target/debug/deps/bench_engine_backends-<hash> --ignored --nocapture
# optional: compare the stride cadence (opt-in, not shipped)
SOFTISP_BURN_RECTIFIER_STRIDE=2 \
  LD_LIBRARY_PATH="$PWD/cam-rust/lib/aarch64-v8a" \
  target/debug/deps/bench_engine_backends-<hash> --ignored --nocapture
```

Wait for the `perf_critical_path` column comparison (prefill/infer/output)
to be evaluated before and after any engine change; compare rows from the
same run, not against absolute numbers.

## 6. Risks and guardrails

- **opt-level = 0 in the test profile inflates host enqueue/upload**. Burn's
  bench shows 0.4–0.6 ms per lazy op and ~15–27 ms of rectifier enqueue at
  test opt 0; the APK builds at opt 2. Do not read these columns as the
  shipped binary's cost — restore per-package test-profile opt-level for
  hot deps (burn, wgpu, cubecl, ndarray) rather than reverting the
  build-time trade-off wholesale, then re-measure.
- **DCE regression risk (2026-07-21 fused-Vulkan).** MNN's fused path was
  once reduced to identity (~0.1 ms/frame, ≈ 7151 FPS) because warp grid /
  LUT were ONNX initializers. Do **not** make the warp grid or the LUT
  constant in the burn/wgpu path either — initializers bake them into the
  graph and let the optimizer eliminate the whole warp/LUT chain. Bake
  only true constants (0/1 scalars, weights that never change).
- **`burn-vulkan` on the Adreno HAL cannot run at all** (Diagnosis 3:
  `vkCreateComputePipelines -> -13`, poisons the device). Any
  Vulkan-native change must be verified on Mesa Turnip, and on-device
  verification is not possible via the vendor HAL build.
- **Warm-up / PipelineCache**: don't replace the warm-up with a stub.
  The 2026-12-15 analysis records the JIT cost and the `PipelineCache`
  lever; landing it needs the vendored `cubecl-wgpu` fork and a device
  re-check of the APK.
- **fp16 range guard**: the primitive PackedRgb pack Conv carries 2^24/65536
  weights (above fp16 max 65504) — MNN forces fp32 storage when any
  graph-input f32 default exceeds fp16 range; keep burn's decode on the
  same side of that guard. Values must stay within fp16 or be forced fp32.
- **u8 quantize is intentional and pinned**: `floor()` before the cast
  makes the truncation match Rust's `as u8`; `decodes_every_output_format`
  asserts byte-identical output between the f32 and u8 paths. Do not bump
  precision or change the floor without re-checking that test.
- **Rectifier stride / background thread**: default stays **1** (shipped
  behavior is bit-identical); opt-in via `SOFTISP_BURN_RECTIFIER_STRIDE`.
  Stride 2 trades quality for latency — the guardkeepers still run every
  frame. A background-thread prediction is never applied before it
  arrives: the frame uses the last completed prediction, and the n−m
  staleness is unbounded unless an age/timestamp bound is added.
- **`SOFTISP_BURN_RECTIFIER_OFF`** exists to isolate colour problems; do
  not use it as a perf flag.
- **Do not make warp grid/LUT constant.** This is the one hard rule from
  the 2026-07-21 DCE incident and it applies to the burn/wgpu path too.
- **Presenter discipline**: the GPU display pack writes the AHB once and
  the app must not wait on the acquire fence for a buffer the GPU still
  reads; P2h's acquire/release fence ordering is not yet waited by Vulkan
  (blocked). Do not recycle the output AHB before display release and
  `finish()` complete.
- **Stats stride**: scene-change force (0..1 threshold) keeps measurement
  every frame while the controller is moving; cadence only applies to
  steady frames. Do not make the cadence unconditional — it silences the
  3A controller's ability to follow rapid change.
