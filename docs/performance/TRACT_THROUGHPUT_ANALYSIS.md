# Tract-wgpu Throughput Analysis

Status: **plan** — read-only audit + ranked backlog, 2026-12-19; corrected
2026-12-19 (central verification): the running LITE graph has NO GridSample
node (no warp/EE/bilateral/sharpen), so the prior GridSample root-cause
diagnosis is invalid for this configuration and has been replaced with a
"bottleneck not attributable from code alone → device probes required"
position. See §2.2, §2.3, §3, §6 and the Assumptions list.
No production code changed in this change. Verification is pending the
main agent (see §5). All work was performed inside worktree
`~/worktree/tract-perf` (branch `agent-tract-perf`, based on origin/master
`0a45ff83`); the main checkout at `/data/data/com.termux/files/home/softisp`
was not touched, and nothing was compiled or run (see §1.10 — subagents may
not run `cargo build/check/test/clippy`). Every claim below was derived by
reading code only; anything not confirmed by reading is marked UNVERIFIED.

Scope: the tract engine (`cam-rust/cam-tract`) on the wgpu backend
(tract-wgpu 0.23.11, tract-onnx 0.20.7, tract-core 0.23.11) as selected on
device, why inference takes ~500–600 ms/frame at 970×1296 on an Adreno 642L,
and a ranked backlog of levers. Mirroring style and methodology of
`docs/performance/BURN_PERF_OPT_PLAN.md` (landed). Read first:

- `cam-rust/cam-tract/src/engine.rs` — plan load, `Backend` selection,
  `apply_backend`/`WgpuTransform`, per-frame `infer()` input path,
  `frame_from_output` decode, `inference_duration_ns`.
- `cam-rust/cam-isp/src/blocks/rgb_downscale.rs` + `warp.rs` + `gpu_warp.rs`
  + `display.rs` — LITE graph op sequence, downstage location, warp sampler.
- `cam-rust/cam-isp/src/profile/chain/core.rs` — where LITE inserts the
  downscale block, and that LITE's `post_ccm_downscale == (0, 0)`.
- `cam-rust/anw/src/app/engine_select.rs`, `cam-rust/anw/src/engine_loader.rs`
  — engine registry, priorities, `softisp-engine` marker file.
- `~/.cargo/registry/.../tract-wgpu-0.23.11/src/{transform.rs,ops/mod.rs,kernels/*.rs,coverage.rs,jspi.rs,utils.rs}`
  — which ops translate to wgpu and which fall back to CPU with blocking
  host↔device syncs.
- `docs/performance/BURN_PERF_OPT_PLAN.md` — mirror template and the
  reference bench numbers (burn_vulkan 167–178 ms @1080p, mnn_vulkan
  87–95 ms).

The observed device log is `/sdcard/download/softisp-app.log` (NOT in the
repo): `frame took 522–601 ms` with phase breakdown `media_ndk_capture
16–23 ms, input_stage ~0, mnn_prepare 0, mnn_inference 490–575 ms,
mnn_output 0, present 9–28 ms`.

CRITICAL mislabel note: `mnn_inference` is a historical MNN name for a
generic phase field (`t_mnn_inference_ns` in `anw/src/pipeline_runner/worker.rs`).
The selected engine here is **tract**, and the field carries tract's
`frame.inference_duration_ns` = the tract plan's `run()` time. It is NOT MNN.
Do not investigate MNN performance.

Device facts accepted as given (not re-derived): display 970×1296; camera
raw input 2592×1940; GPU Adreno 642L; plan type Wgpu; graph is LITE; plan
has 24 inputs and 14 outputs; display output node is `DisplayBlock/frame` at
position ~11. LITE is smaller than 1080p (roughly half the sensor), yet tract
is 3–6× slower than burn_vulkan/mnn_vulkan at larger resolutions — a clear
outlier.

## 1. Current state (cited)

| Item | Value / fact |
|---|---|
| Engine | `cam-tract` 0.23-style tract plan, `Backend::Wgpu` (plan logs `tract: plan ready on Wgpu`) |
| Backend | tract-wgpu 0.23.11 (Vulkan via wgpu on Adreno 642L); pure-Rust library `libcam_tract.so` |
| Priorities | Burn 120 > tract 110 > MNN 99 > CPU 70 (`cam-rust/cam-tract/src/engine.rs:29`, `cam-rust/cam-isp/src/engine.rs`) |
| Selected | tract, via `softisp-engine` marker file or because Burn did not register/build on this launch |
| LITE graph | 24 inputs, 14 outputs; display `DisplayBlock/frame` at position ~11 |
| Resolution | sensor 2592×1940; demosaic halves both axes → 1296×970 RGB; RGB tail at 970×1296 (LITE explicit downscale) |
| Inference time | `inference_duration_ns` = tract plan `run()` = 490–575 ms/frame |
| Reference | burn_vulkan 167–178 ms @1080p; mnn_vulkan 87–95 ms (`BURN_PERF_OPT_PLAN.md`) |

The `Backend` enum (`cam-tract/src/engine.rs:39`) is `Cpu` or `Wgpu`. `build()`
calls `apply_backend()` which runs `WgpuTransform` when `try_wgpu_context()`
succeeds; uncovered ops stay as CPU ops in the same plan (`transform.rs:94`).
On native, `hybrid_fallback_available() == true` (`jspi.rs:26`–`30`),
so a mid-graph CPU fallback is permitted with a blocking `PollType::Wait`
GPU→CPU sync — not rejected at load time (`coverage.rs:44`–`46` only warns,
`ensure_wgpu_coverage` is skipped when hybrid fallback is on, `lib.rs:130`).

### 2.1 Q1 — Engine + plan construction path (UNVERIFIED for runtime behaviour)

`build()` (`cam-tract/src/engine.rs:694`) composes the primitive ONNX graph
(`GraphComposer::compose_from_vec`), parses with
`tract_onnx::onnx().with_ignore_value_info(true)`, types it (or `pin_until_typed`
on failure), then `apply_backend()` (`transform.rs:1094`) either translates to
wgpu or keeps CPU, then `.into_optimized().into_runnable()` yields an
`Arc<SimplePlan<...>>` kept in `Runtime.plan`.

`infer()` (`engine.rs:496`) runs once per frame:

1. Reads `lsc_strength` + `exposure_gain` from the controller mutex (a short
   lock held only for the scalars — no lock-order problem with `process()`).
2. Locks `self.runtime`, builds `available` input names, calls `overrides()`
   (`engine.rs:293`) to compute per-frame parameter bytes (WB/CCM fold via
   `cam_engine_common::folding`, tone scalars, saturation, clip bounds,
   exposure). **Per-frame allocations**: every override value is a fresh
   `Vec<u8>` via `f32s()`; `HashMap<String, Vec<u8>>` is rebuilt each frame.
3. For each of the 24 inputs, calls `tensor_from_bytes()` (`engine.rs:1204`),
   which builds a fresh `Vec<f32>`/`Vec<i32>`/… from raw LE bytes, then
   `Tensor::from_shape(dims, &values)` — another allocation + copy. The frame
   itself goes through `frame_tensor()` (`engine.rs:1146`), which converts the
   RAW16 buffer to a `Vec<u16>` then a `Vec<f32>`/`Vec<i32>` and a fresh
   tensor. **Every input is copied host→host into a new Vec every frame; there
   is no last-value dedup, no pooled scratch, and no zero-copy view.**
4. Calls `runtime.plan.run(values)` (`engine.rs:554`) — this is the timed
   `inference_duration_ns`. tract copies each `TValue` input onto the device
   (or keeps CPU tensors on host) before dispatch.
5. `frame_from_output()` (`engine.rs:1233`) decodes the display tensor into a
   fresh `Vec<u8>` (`data.extend_from_slice` per pixel for I32/I16; a nested
   loop `data.push(...)` per pixel per channel for F32 RGB→BGRA interleaving).
   For a 970×1296×4-byte RGBA frame that is ~5 MB of per-frame host allocation
   and a per-pixel Rust loop — `frame.data = FrameBytes::from(data)` lands on
   the heap (engine.rs:1294 comment). UNVERIFIED whether this decode is inside
   or outside `inference_duration_ns` (it is: `start.elapsed()` wraps
   `infer()` which includes `frame_from_output` — see `process()` at
   `engine.rs:956`–`1001`, where `elapsed_ns = start.elapsed()` after
   `self.infer(p)?` then `frame_from_output` inside `infer`, so **the decode IS
   inside the timed window**).

Per-frame allocation/copy overhead: 24 `tensor_from_bytes` allocs + frame
tensor Vec + output decode Vec + per-override Vecs + `TVec<TValue>` build.
UNVERIFIED: how many of these are on the timed critical path vs. outside it,
and how much of the 490–575 ms is host-side vs. GPU execution vs. sync. The
code gives no per-op breakdown — only the single `run()` number.

### 2.2 Q2 — tract-wgpu translation coverage vs. the LITE op sequence

Coverage in tract-wgpu 0.23.11 (verified by reading source):

- **Covered element-wise unary** (`kernels/element_wise.rs`): `abs exp ln
  sigmoid square sqrt rsqrt recip ceil floor round ... neg sign hardswish
  silu geluexact` — **`floor` IS covered** (F32/F16 only). `is_supported_dt`
  restricts to F32/F16 (`utils.rs:13`).
- **Covered binary** (`kernels/bin_ops.rs`, `BINARY_OPS`): `mul add div sub
  pow min max` — **`mul`/`add`/`div`/`sub`/`min`/`max` IS covered**.
- **Clip**: ONNX `Clip` at opset ≥11 is decomposed at import
  (`tract-onnx-0.20.7/src/ops/math/clip.rs:71`–`93`) into `max(min(x, max),
  min)` style — actually `max` then `min` via `tract_hir::ops::math::max`/`min`
  — both covered binary ops. So Clip is covered indirectly. The primitive
  PackedRgb pack emits `Mul → Floor → Clip → Mul → ReduceSum` (`display.rs:555`–`636`);
  Clip decomposes to covered ops.
- **Covered copy-based** (`tract-gpu/src/ops/copy_based.rs`): `MultiBroadcastTo,
  AxisOp, Slice, TypedConcat, Pad, Tile, Downsample` — **`Concat` IS covered**
  (as `GpuConcat`), so the warp grid's `Concat(X,Y)` is GPU.
- **Covered translators** (`transform.rs:226`–`250`): `PrefixMatMul` (gemm),
  `Conv` (translate_conv), `Deconv`, `GroupNorm`, `Resize`
  (translate_resize), `Gather`, `Topk`, `Iff` (iff/nan_replace/compare_select),
  `Const`.
- **Covered via register_wgpu_op**: `Softmax`, `Reduce` (reduce_sum/prod/max/
  min/mean/mean_of_squares — **`ReduceSum` covered**), `Cast`, `GatherNd`,
  `DiagGather`, pool ops, `RmsNorm`, `ScaledMaskedSoftmax`, `Sdpa`, etc.
- **NOT covered (no registration anywhere)**: **`GridSample`** exists as an
  op in tract-core (`tract-core-0.23.11/src/ops/nn/grid_sample.rs`) but there
  is no `register_wgpu_op!(...GridSample...)` and no `translate_grid_sample`
  in `translator_for`. **The warp sampler is a CPU op.**

The LITE graph's op sequence (from the blocks), per `PipelineProfile::LITE`
(`cam-rust/cam-isp/src/profile/mod.rs:313`, doc comment "raw → norm → CFA →
BLC → WB → demosaic → CCM → tone → display"): raw head → demosaic (Conv/Resize)
→ WB/CCM (Mul/Add) → tone → display pack (Mul/Floor/Clip/ReduceSum/Cast).

The warp, EE, bilateral and sharpen blocks are **absent** from LITE:
`push_tone_stage` only emits the warp `CcmBlock` when `use_warp` is true
(`cam-rust/cam-isp/src/profile/chain/tone.rs:8`), and LITE sets `use_warp:
false` (`profile/mod.rs:329`), together with `use_ee`, `use_bilateral`,
`use_sharpen`, `use_lsc` all false. ChromaticAberration (the other `GridSample`
emitter, `blocks/chromatic_aberration.rs:205`) is not part of the
`PipelineProfile` chain system at all — it is emitted only via the `OptProfile`
path (`pipeline/builder.rs:994`, gated on `p.needs_ca()`; `optimizer.rs:51`,
`use_ca: is_fhd` High tier only). The tract/anw path uses
`PipelineProfile::LITE` (`anw/src/app/preview.rs:76`) at 970×1296 (1.26 Mpx),
so even on the OptProfile path `is_fhd = pixels >= 1920*1080` would be false
and CA is off. **`GridSample` appears in no node of the running LITE graph.**

Coverage table (unchanged, correct): floor/binary/clip-decomposition/concat/
resize/reducesum/cast covered; `GridSample` genuinely has no wgpu registration
in tract-wgpu 0.23.11; the hybrid-fallback CPU↔device sync mechanism is real.
`Resize` at LITE's downscale is effectively identity (benign passthrough,
ROADMAP 2026-12-18 entry).

Re-framed conclusion: because *every* LITE op in this graph appears covered,
the LITE graph should run entirely on GPU with **no mid-graph sync**. The
GridSample-fallback diagnosis in the prior version is therefore **moot for
LITE** — code reading alone cannot attribute the 490–575 ms to any specific op.
The honest position: the bottleneck is not determinable from code; device
probes (§5) are required. The GridSample-fallback concern becomes a
**conditional** finding, applying only to warp/CA-enabled profiles
(FUSED/HEAVY-class, High tier), not to the running LITE configuration.

### 2.3 Q3 — Where the downscale happens

The 2592×1940→970×1296 reduction happens at the **demosaic head**, not at a
separate downscale block:

- `cam-rust/cam-isp/src/profile/chain/core.rs:164`: `rgb_w = target_width / 2`,
  `rgb_h = target_height / 2` — "Demosaic halves both edges: a 2592x1940 Bayer
  frame becomes 1296x970 RGB (the CFA conv is a 2x2 stride-2 extract)."
- LITE declares `post_ccm_downscale == (0, 0)` (`profile/mod.rs:338`), so no
  separate post-CCM downscale block is inserted (`chain/core.rs:214`).
- `RgbDownscaleBlock` (`rgb_downscale.rs`) is used only when `post_ccm_downscale
  != (0, 0)` OR `declare_working_size`. For LITE at these sizes the log's
  `RgbDownscaleBlock/frame Resize ... pinning parameter inputs` warning is
  **benign/identity** (ROADMAP 2026-12-18 entry): LITE's identity downscale
  pins `sizes` and runs as passthrough. So the 2592×1940→1296×970 halving is
  the demosaic's stride-2 CFA conv, which is a GPU `Conv` (covered by
  `translate_conv`). The remaining 1296×970→970×1296 is aspect/fit padding at
  presentation (WindowTarget blit), not in the ISP graph.

**The downscale is on GPU (Conv) and is not the bottleneck.** Its cost share
is not visible in code (no per-op timing); the 490–575 ms is **not attributable
to any specific op from code reading alone** — `GridSample` does not exist in
the LITE graph (§2.2), so it cannot be blamed. The host-vs-GPU-vs-sync cost
share and which op dominates is unknown; device probes (§5) are required
before any op-specific fix is justified.

### 2.4 Q4 — Engine selection: why tract over burn_wgpu/mnn_vulkan?

Engine registry (`engine_loader.rs`, `app/engine_select.rs`, `engine.rs`):

- `cam-tract` registers `TRACT_PRIORITY = 110` (`engine.rs:29`), documented as
  "above MNN (99) and direct Vulkan (98/97), just below Burn (120)".
- Burn priority 120 (`cam-isp/src/engine.rs`, referenced `BURN_PRIORITY`); CPU
  70; MNN 99.
- Resolution at runtime: marker file `/sdcard/download/softisp-engine`
  (`engine_select.rs:29`), else env `SOFTISP_ENGINE` / prop
  `debug.softisp.engine` (`runtime_config.rs:73`), else `"auto"` which picks
  highest-priority registered image engine.
- `candidate_names()` (`engine_loader.rs:240`) puts the requested engine first
  when explicitly named, then all image engines by priority. Test-only engines
  (`direct_vulkan`, `cpu`) are excluded unless explicitly requested.
- `preview.rs:51`: `select_engine_by_name(name).or_else(select_engine())`; if
  the chosen engine fails to build, the next by priority is tried.

So tract (110) wins `auto` whenever Burn (120) is not registered or fails to
build, and ahead of MNN (99). On this device the observed selection is tract
— either `echo tract > /sdcard/download/softisp-engine` was used, or Burn's
factory failed to register/build and tract fell through.

**Is switching engines the single biggest lever?** Yes, by the reference
numbers: burn_vulkan 167–178 ms @1080p and mnn_vulkan 87–95 ms vs tract's
490–575 ms @970×1296 (smaller resolution). A switch to mnn_vulkan or
burn_wgpu would remove the mid-graph CPU-fallback risk entirely (those run the
whole graph on GPU / zero-copy AHB). Note: for the running LITE config there is
no GridSample node to remove (§2.2); the engine switch's value here is moving
the entire covered graph onto GPU execution. The user-facing switch is the marker file
`echo burn > /sdcard/download/softisp-engine` (or `setprop
debug.softisp.engine burn`, or `SOFTISP_ENGINE=burn`), or removing the
`softisp-engine` marker so `auto` re-selects Burn if it registers. UNVERIFIED:
whether Burn actually registers on this device build, and whether mnn_vulkan is
available (MNN needs external shared libs). Ranking treats "switch engine" as
the #1 lever with high expected impact.

### 2.5 Q5 — Cheap wins visible in code

- **Per-frame input rebuild (24 inputs)**: `infer()` allocates a fresh Vec per
  input via `tensor_from_bytes` + `frame_tensor` every frame, with no last-
  value dedup and no pooled scratch. A per-input last-value cache (like MNN's
  `set_extra_inputs` dedup, ROADMAP 2026-11-26 `20dbcfe1`) would skip re-upload
  of unchanged scalars (WB gains, tone, clip bounds, LSC strength). Small win
  (~host upload ms), low risk.
- **`frame_from_output` decode inside the timed window**: the per-pixel
  Rust-loop BGRA interleave (~5 MB alloc + push per pixel) is inside
  `inference_duration_ns`. Moving the decode out of the timed window (or into a
  GPU pack, as Burn did with `wgpu_pack.rs`) would reduce the reported number
  and possibly real time. Medium win, low risk.
- **No input dedup / scratch pool**: MNN and Burn both landed per-slot scratch
  pools and upload dedup; tract has neither. Low–medium win, low risk.
- **Plan reuse**: the plan is built once and reused (`Runtime.plan` is an `Arc`
  kept across frames) — already good; no per-frame rebuild. Not a win to claim.
- **`overrides()` builds a `HashMap<String, Vec<u8>>` per frame** and looks up
  each of 24 inputs by name — small host overhead, trivial to cache.
- UNVERIFIED: whether any intermediate tensor is read back unsynchronized that
  could stay on GPU (applies only to warp/CA-enabled profiles; LITE has no
  GridSample node, §2.2).

## 3. Ranked optimization backlog

Expected savings at 970×1296 LITE on Adreno 642L. "Latency" = single-frame
visible path; "Concurrency" = hides work off the critical path.

| # | Lever | Expected Δ | Single-frame? | Status / dependency |
|---|---|---|---|---|
| 1 | **Switch engine away from tract**: user-facing marker `echo burn > /sdcard/download/softisp-engine` (or `debug.softisp.engine burn` / `SOFTISP_ENGINE=burn`), or ensure Burn registers so `auto` (Burn 120) wins over tract (110). Switches the engine/graph path so the full graph runs on GPU (burn_wgpu/mnn_vulkan) and removes the mid-graph CPU-fallback risk entirely. | ~300–450 ms (tract 490–575 → burn_wgpu ~167–178 @1080p class, or mnn_vulkan ~87–95) | Yes | **BIGGEST LEVER**. Depends on Burn/MNN being registered & buildable on this device; mnn_vulkan needs external `libMNN_Vulkan.so`. Confirm which factories register before advising the user. UNVERIFIED whether burn_wgpu is in the APK build. |
| 2 | **NEW (diagnostic): run §5 device probes before any tract-internal work.** `softisp-tract-cpu` A/B (CPU plan ~same time ⇒ cost is host-side/shared; much slower ⇒ GPU plan genuinely working, 575 ms GPU-bound on Adreno) + `SOFTISP_VERBOSE` registration logs to confirm which factories register and which engine wins `auto`. Isolates GPU vs host-side cost and gates every other lever. | — (diagnostic; gates the rest) | Yes | Do first: determines whether 575 ms is GPU execution or host-side/sync before spending effort on tract internals. UNVERIFIED until run on device. |
| 3 | **Per-input last-value dedup + scratch pool** for the 24 inputs (copy MNN's `set_extra_inputs` dedup and Burn's per-slot scratch pool). Skips re-alloc/copy of unchanged scalars each frame. | ~5–20 ms host-side | Yes | Low risk; mirrors landed MNN/Burn patterns. UNVERIFIED share of time. |
| 4 | **Move `frame_from_output` BGRA decode out of the timed window** (or GPU-pack it like Burn's `wgpu_pack.rs`). The per-pixel Rust loop + ~5 MB alloc is inside `inference_duration_ns`. | ~5–15 ms + cleaner telemetry | Yes | Low–medium risk. UNVERIFIED real cost vs. sync-dominated time. |
| 5 | **Cache `overrides()` HashMap + per-input Vecs** across frames (small host churn). | ~1–5 ms | Yes | Trivial, low risk. UNVERIFIED. |
| 6 | **NEW candidate lever — `frame_tensor` converts the whole RAW16 buffer at sensor resolution** (`cam-tract/src/engine.rs:1146-1161`, inside the timed `process()` window at `engine.rs:956-959`). `anw/src/pipeline_runner/worker.rs:662` passes `frame.width × frame.height`, where `frame` is `cam.next_frame()` at sensor dims (`worker.rs:302-303`, `pipeline_width = sensor_width.max(1)` — e.g. 2592×1940 ≈ 5 Mpx). So each frame pays a large host-side RAW16→f32 loop + tensor upload inside the timed window, before any GPU work. | UNVERIFIED | Yes | TRACE what width/height anw passes into `ProcessParams::new` (worker.rs:662) and how much of `inference_duration_ns` is this host loop + upload. Candidate fixes: downscale before the graph, or GPU-side RAW16→f32 widening. Expected-Δ UNVERIFIED. |
| 7 | **Fix/avoid the GridSample CPU fallback** (only if tract is kept AND a warp/CA-enabled profile is used — e.g. FUSED/HEAVY High tier). Add a wgpu translation for `GridSample`, or fold the warp grid into a covered op sequence so no op mid-graph lacks a GPU kernel. Not applicable to the current LITE graph, which has **no GridSample node** (§2.2). | ~100–300 ms (removes ≥1 sync pair + CPU resample) | Conditional | Requires tract-wgpu kernel work (new op) or graph rewrite. High effort, medium risk. UNVERIFIED how many sync points/frame. |

Note: the `RgbDownscaleBlock`/Resize warning is **benign** (identity passthrough at
these sizes) and is deliberately **not** in the backlog — the actual downscale
is the GPU demosaic Conv, which is not the bottleneck.

## 4. Burn-specific vs shared with the MNN path (context)

Nothing tract-specific is shared with MNN/Burn except the structural items:
zero-copy AHB output handoff, CPU presentation blit (ROADMAP #12), sync fd
ordering, upload dedup/scratch pool, first-frame warm-up, opt-level discipline,
and the "do not make the warp grid/LUT constant" DCE guard (ROADMAP
2026-07-21). Tract's grid is a runtime input (good — not an initializer), so no
DCE risk there.

## 5. Exact verification commands for the main agent

**Docs-only change (this PR):** `grep -c '<<<<<<<\|>>>>>>>' ROADMAP.md` → 0,
`cargo fmt --check` if any Rust moved (none).

**Gate (from repo root, Termux — no device needed):** this change touches no
Rust, so the gate is `cargo fmt --all -- --check` plus confirming the doc's
code citations still match line numbers after any rebase. No `cargo build` is
permitted for this subagent (§1.10); the main agent verifies.

**Device probes (user-side, needs Vulkan + tract runtime):**
```bash
# confirm which factories register & which engine wins auto
SOFTISP_VERBOSE=1 <run app>   # look for "dynamic engine: ... (priority N)" and "ISP engine: tract"
# force each engine via marker file
echo burn   > /sdcard/download/softisp-engine   # then relaunch, compare mnn_inference ms
echo tract  > /sdcard/download/softisp-engine
echo mnn    > /sdcard/download/softisp-engine
# CPU A/B for tract (isolates GPU vs host-side cost: CPU plan ~same time =>
# host-side/shared; much slower => GPU plan genuinely working, GPU-bound)
echo 1 > /sdcard/download/softisp-tract-cpu
```

Wait for the `mnn_inference` column to move before/after each engine switch;
compare rows from the same run, not absolute numbers.

## Assumptions list (could not be confirmed by reading alone)

- `inference_duration_ns` = tract `plan.run()` wall time, includes
  `frame_from_output` host decode (line numbers read; real split unverified).
- **LITE has no `GridSample` node** (§2.2): confirmed by reading
  `profile/mod.rs:329` (`use_warp: false`), `profile/chain/tone.rs:8` (warp
  gated on `use_warp`), `anw/src/app/preview.rs:76` (LITE selected), and
  `optimizer.rs:51` (`use_ca: is_fhd` High tier only, false at 970×1296). The
  GridSample fallback mechanism therefore does not apply to the running config.
- Burn registers at priority 120 on this device build and mnn_vulkan libs may
  or may not be present — engine-switch feasibility unverified.
- `frame_tensor`/per-input Vec allocs are on the timed critical path
  (`engine.rs:956-959` wraps `infer()` which calls `frame_tensor` at
  `engine.rs:529`) — share of time unverified.
- `frame_tensor` converts `p.width × p.height` RAW16 → f32 every frame inside
  the timed window (`engine.rs:1146-1161`), and `anw/src/pipeline_runner/worker.rs:662`
  passes `frame.width × frame.height` where `frame` is `cam.next_frame()` at
  sensor dims (`worker.rs:302-303` — e.g. 2592×1940 ≈ 5 Mpx). Whether anw
  actually passes full sensor resolution at runtime, and the expected-Δ of
  downscaling before the graph or GPU-side RAW16→f32 widening, are UNVERIFIED.
- Downscale is the GPU demosaic Conv (read from profile/chain code); its ms
  share unverified.
- `softisp-engine` marker file or Burn-registration failure explains tract
  selection — which actually happened on this device unverified.

## 6. Risks and guardrails

- **GridSample fallback is silent (conditional)**: `hybrid_fallback_available()==true`
  on native means an uncovered op does NOT fail the build; it degrades to CPU
  with a blocking sync and only a `warn!` log. This risk applies **only to
  warp/CA-enabled profiles** (FUSED/HEAVY High tier) that actually contain a
  `GridSample` node — not to the running LITE graph, which has none (§2.2). For
  LITE the fallback mechanism is moot; the 490–575 ms cannot be attributed to it
  from code reading alone.
- **`inference_duration_ns` includes the host decode** (`frame_from_output`),
  so the reported 490–575 ms overstates pure GPU inference; telemetry must be
  split before trusting it.
- **Do not make the warp grid/LUT a constant initializer** (2026-07-21 DCE
  regression): the grid must stay a runtime input or the optimizer folds the
  warp to identity.
- **Burn/MNN switch requires the libs to be present**: mnn_vulkan needs
  `libMNN.so`, `libMNN_Vulkan.so`, `libMNNConvertDeps.so` on `LD_LIBRARY_PATH`;
  burn_wgpu needs the wgpu feature. Confirm registration before recommending.
- **`/sdcard/download/softisp-tract-cpu` marker** forces the pure-CPU tract
  plan (`engine.rs:1080`) for A/B — device-only, env never reaches an
  `am start`-launched app.



## Device probe results (2026-12-19, rev dac016d3, Adreno 642L)

The §5 probes were run on device after the timing split + B2a packed boundary
landed. Steady-state phase breakdown (Wgpu plan, tract engine, LITE graph
2592×1940 sensor → 970×1296 display):

| phase | ms |
|---|---|
| media_ndk_capture | 13–29 |
| prepare (verbatim copy + overrides + dedup) | 11–24 |
| **inference (plan.run only)** | **422–519** (warmup frames ~1030; early ~510; steady ~430–445) |
| post (output decode) | 6–16 |
| present | 12–41 |

**A/B verdict (backlog item #2, now CLOSED): CPU plan ≈ Wgpu plan.** With the
`softisp-tract-cpu` marker forcing the pure-CPU plan, steady-state inference
was 422–450 ms — statistically identical to the Wgpu plan's ~430–445 ms. Per
this doc's own probe logic ("CPU plan ~same time ⇒ cost is host-side/shared"),
the cost is the GRAPH's intrinsic work (≈50 ops at the 5 Mpx head + 1.25 Mpx
tail), paid similarly by both executors on this device. Consequences:

1. tract-wgpu's dispatch path is NOT pathological (and the CPU fallback path
   is not a perf cliff for this graph).
2. In-tract levers must REDUCE GRAPH WORK (fusion, head resolution, precision)
   — not tune wgpu dispatch.
3. The engine-switch lever (backlog #1) stands and is stronger than before:
   the device registration log confirms `burn_wgpu` (120), `burn_cpu` (120),
   `tract` (110), `mnn_vulkan_a/b` (99), `CPU` (70) all register on this build;
   the mnn_vulkan 87–95 ms / burn_wgpu 167–178 ms benches imply 3–5× headroom
   via fused execution (MNN's FUSED path = one dispatch per fused stage).
4. The packed-INT32 GPU-split path is device-validated: `display output is
   smooth` every frame — the vendored WGSL i32 kernels (bitand/shiftright/
   cast) executed correctly on Adreno (first hardware run).

Probe mechanics for reproducibility: `echo 1 > /sdcard/download/softisp-tract-cpu`
forces the CPU plan at the next engine build (app restart); remove the marker
to restore Wgpu. The control intent for stop/restart is
`am start -a com.softisp.camera.action.CONTROL -n
com.softisp.camera/com.softisp.camera.ShimActivity --es softisp_cmd stop`
(the AGENTS.md §1.7 `NativeActivity` component is stale for the current shim
APK — it is `ShimActivity`).
