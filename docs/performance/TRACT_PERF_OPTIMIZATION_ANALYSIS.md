# Tract Engine Performance Optimization Analysis

Status: **plan** — read-only analysis + ranked backlog, 2026-12-19. No production code changed.
Scope: the tract engine (`cam-rust/cam-tract`, tract-wgpu 0.23.11 on wgpu→Vulkan on Adreno 642L)
running the LITE graph at 2592×1940 sensor → 970×1296 display. Mirroring style of
`BURN_PERF_OPT_PLAN.md` / `TRACT_THROUGHPUT_ANALYSIS.md`. Verification is pending the main agent
(see AGENTS.md §1.10 — this subagent may not run `cargo build/check/test/clippy`; all claims are
code-derived, anything not confirmed by reading is marked UNVERIFIED).

## 1. Current state (cited)

- Engine: `cam-tract` 0.23-style tract plan, `Backend::Wgpu` (plan logs `tract: plan ready on Wgpu`).
  Priority 110 (Burn 120, MNN 99, CPU 70; `cam-tract/src/engine.rs:30`).
- LITE graph: `PipelineProfile::LITE` = raw → norm → CFA → BLC → WB → demosaic → CCM → tone → display
  (`profile/mod.rs:324`). LITE: `opset_mode: 0` (Primitive), `fuse_stages: NONE`, `use_gpu_split_head:
  false`, `use_warp: false`, `post_ccm_downscale: (0,0)` (`profile/mod.rs:324-368`). ~50 ops total;
  gpu_split head at 5 Mpx (BitwiseAnd/BitShift/Cast/Div×2/Concat/Conv 2x1 stride-2 CFA/Sub —
  `normalize_blc_unpack32_cfa.rs:215-252`); demosaic/CCM/tone/display-pack tail at 1296×970→970×1296;
  25 inputs / 12 outputs; display `DisplayBlock/frame` at position ~11 (`engine.rs:999`).
- Device probe results (`TRACT_THROUGHPUT_ANALYSIS.md §6`, rev dac016d3): steady inference
  (plan.run only) 422–519 ms; capture 13–29 / prepare 11–24 / post 6–16 / present 12–41 ms; warmup
  ~1030 ms. **A/B: CPU plan ≈ Wgpu plan** (~422–450 ms both). The cost is the GRAPH's intrinsic work,
  paid similarly by both executors — dispatch overhead is not pathological and GPU is not the bottleneck.
- Reference: burn_wgpu 167–178 ms @1080p; mnn_vulkan 87–95 ms (`BURN_PERF_OPT_PLAN.md`). Tract is
  ~3–5× slower than those at smaller resolution.
- Engines registered on device (device registration log): burn_wgpu 120, burn_cpu 120, tract 110,
  mnn_vulkan_a/b 99, CPU 70 (`TRACT_THROUGHPUT_ANALYSIS.md`).

## 2. Findings per angle

### 2.1 Op fusion — fuse_elementwise (vendor/tract-wgpu/src/rewrite_rules/fuse_elementwise.rs)

The rule graph:

- `start_elementwise_chain` fires on a `GpuElementWise` node whose name is in `ELEMENT_WISE_OPS`
  (unary: abs exp ln sigmoid square sqrt rsqrt recip ceil floor round ... neg sign hardswish silu
  geluexact — F32/F16 only, `element_wise.rs:16-32, 100-131`), fuses one `ChainStep::Unary` into the
  successor via `fuse_into_successor`.
- `start_binary_chain` fires on a `GpuBinOp` (mul/add/div/sub/pow/min/max — F32/F16; bitand/shiftright
  I32 only, `bin_ops.rs:16, 68-74`) only when one operand's shape equals the output shape (the
  non-broadcast operand is the "head" carrying shape), `fuse_elementwise.rs:61-87`.
- `fuse_into_successor` requires: exactly one successor (`model.single_succ`), successor not already a
  chain, successor is a unary/binary op, the successor reads `node` exactly once, output shapes match,
  and `extras < MAX_EXTRA_INPUTS` where `MAX_EXTRA_INPUTS = 3` (`chain.rs:16`) — i.e. head + at most
  3 extra operands per chain kernel (`chain.rs:24`). Growth stops at any node read by others, at a
  shape-changing step, or past the operand budget.

**Does it fire for the LITE graph? Partially, but the graph misses fusion.**

LITE's elementwise chains that *could* fuse into one dispatch:
- gpu_split head elementwise chain at 5 Mpx: `Div(even_f, max_val)` and `Div(odd_f, max_val)` share
  the `Concat` successor (both feed Concat → Conv → Sub). `start_binary_chain` on each Div would
  try to grow into `Concat` — but Concat is NOT a unary/binary op (`rule_ensure!(unary_name(succ)
  || binary_name(succ))`, `fuse_elementwise.rs:103`), so **no fusion across the head**. Each Div is a
  standalone binary dispatch.
- tone chain (1296×970): `Mul(exposure) → Mul(contrast) → Add(brightness) → Clip → Pow`. Chain rules
  fire on Mul→Mul→Add→Clip (all covered, same shape) — a 4-step fused chain = 1 dispatch instead of
  4 — **but** `Pow` (inv_gamma) **IS covered** as an f32 binary op: `FLOAT_BINARY_OPS` includes
  `"pow"` (`vendor/tract-wgpu/src/kernels/bin_ops.rs:16`; the vendored integer patch keeps pow
  float-only), so Pow runs as a wgpu binary dispatch, not a CPU op — the device log's zero
  hybrid-fallback warns (rev dac016d3) confirm nothing in the tone chain fell back. The chain can
  extend through Pow subject to `start_binary_chain`'s shape rule (the inv_gamma scalar rides as an
  extra operand within `MAX_EXTRA_INPUTS = 3`); growth stops where a node is read multiple times, a
  shape changes, or the operand budget is hit — not because of a Pow coverage gap. Clip decomposes at
  import to `max(min(x,max),min)` (covered binary ops, `TRACT_THROUGHPUT_ANALYSIS.md §2.2`).
- display-pack per-pixel chain (`display.rs:609-653`): `Mul(scale_255) → Floor → Clip → Mul(pack_w)
  → ReduceSum → Cast → Add(alpha)`. Floor/Clip/Mul/Cast/ReduceSum are covered ops; ReduceSum covered
  (`TRACT_THROUGHPUT_ANALYSIS.md §2.2`). Chain can fuse Mul→Floor→Clip→Mul (binary head with the
  clipped value as head), then ReduceSum breaks the chain (it's a reduction, not elementwise). So
  display packs to a fused elementwise chain + standalone ReduceSum/Cast/Add dispatches — roughly
  halving the per-pixel dispatch count.

**Conclusion on fusion**: fuse_elementwise IS present and fires on the pure elementwise sub-chains
(tone Mul/Mul/Add/Clip-decomposed, display Mul/Floor/Clip/Mul), but it does NOT fuse across
structural boundaries (Concat/Cast/ReduceSum), and it cannot fuse the head's Divs into the Concat.
Pow is covered (f32 binary) and is only a *conditional* chain boundary (shape/operand-budget rules,
not coverage). Each fusion boundary = one extra dispatch + intermediate tensor traffic. The head
elementwise ops remain separate dispatches because they converge on Concat (not elementwise).

### 2.2 Head restructuring — split+normalize+CFA at 5 Mpx

**Device state (verified 2026-12-19):** the tract app path sets `use_gpu_split_head = true`
(`anw/src/app/preview.rs:87`, replacing `force_input16`), and the device log confirms the gpu_split
head RAN (plan structure 25 inputs / 12 outputs vs the old F32-head graph's 24/14; rev dac016d3;
`display output is smooth`). The LITE profile CONST keeps `use_gpu_split_head: false` — the
migration-safe default protecting the other shared LITE consumer (burn, `cam-burn/src/engine.rs:1254`
`primitive_chain(PipelineProfile::LITE)`, which today uses the branch-6 host-split packed path:
`RawInputPackedBlock` + host `split_lanes` + `UnpackBlock` Cast + `CfaBlockPacked`). Flipping the LITE
const to `true` (making the packed head LITE's declared default — the "one shared head, packed32
preferred" principle) requires burn-ir lowering coverage FIRST: the burn-ir audit (2026-12-19) found
`BitwiseAnd`/`BitShift` MISSING from `onnx-ir-burn-ir/src/lower.rs` (hard `UnsupportedOp` error, no
auto-fallback), while integer tensors ARE representable in burn-tensor/burn-ir 0.22 (`IntOperationIr::
BitwiseAnd/BitwiseRightShift`) — the change set is small (~2 lowering arms + tests). Until those land,
the const stays false and the app patch owns the head for tract.

With gpu_split on (the device state), `NormalizeBlcUnpack32Cfa` emits the 10-node
`emit_gpu_split_nodes` sequence (`normalize_blc_unpack32_cfa.rs:198-253`) all on GPU at INT32
verbatim input — but that's still 10 separate ONNX nodes/dispatches (BitwiseAnd×2, BitShift, Cast×2,
Div×2, Concat, Conv, Sub) at 5 Mpx, converging on Concat so not fusionable.

The MNN fused head (`isp.unpack32_blc_normal_cfa`) does split+normalize+BLC+CFA in ONE shader dispatch
(`head.rs:93-110`). Tract-wgpu is ONNX-graph-only; there is no `isp.*` custom op registration in
tract-wgpu (tract is standard ONNX only; `engine.rs:771-776` forces `BlockOpsetMode::Primitive` on
every block, dropping `custom_op_types`/`isp.*`). So the closest achievable form inside tract is:
(1) keep the gpu_split head (all 10 nodes on GPU, no CPU fallback), (2) Const-fold / reduce node
count where possible (e.g. precompute the `max_val`/`blc_vals` divisors so Div reads constants),
(3) fewer nodes via a fused primitive block in cam-isp emitting fewer ONNX ops — but that block would
still need a tract-wgpu kernel registration to avoid falling to CPU; none exists for a fused head.
So head restructuring inside tract = fewer dispatches via Const-folding the constants the head's Divs
read (one fewer host upload + one fewer parameter tensor) — NOT a single-dispatch fused head.
Expected Δ small (~host ms, not inference ms).

### 2.3 Precision (F16)

F16 coverage in tract-wgpu kernels:
- `element_wise.rs:16-19`: `is_supported` restricts to F32/F16 — elementwise **yes** for F16.
- `bin_ops.rs:68-74`: float binary ops **yes** F32/F16; I32 bitand/shiftright only I32.
- `cast.rs:33-34`: Cast **yes** F32↔F16.
- `conv.rs:266, 2078`: Conv supports F32/F16, but F16 accumulation is gated behind
  `TRACT_WGPU_ALLOW_F16_ACCUMULATION` knob (`conv.rs:147, 2471, 2544`) — off by default; F16 with
  f32 accumulation (accuracy-safe, no bandwidth halving on the math).
- Reduce: F16 only supported when `dt == F16 && ...` conditional paths (`reduce.rs:92, 129`) — partial.
- Copy `uninitialized_dt(F16)` exists (`copy.rs:308, 350`).
- The **graph is F32 throughout** (`frame_tensor` F32 Planar `engine.rs:1270-1279`; all Param/F32).
- Adreno 642L: F16 halves texture/storage bandwidth vs F32; 10/12-bit RAW ISP math needs ~10 bits +
  headroom — F16 (11-bit mantissa, range to 65504) is adequate for normalized [0,1] sensor data but
  the CCM/gain multiplies and tone `pow` amplify rounding; accuracy risk is real and unmeasured on
  device. Converting the whole graph to F16 requires: every kernel op in the path to support F16
  (Reduce/Cast/Conv gaps), datum-type consistency across Cast nodes, and verifying output byte-identity
  against the F32 golden (decodes_every_output_format-style test). Not a free win.

### 2.4 Dispatch count & overhead

Estimate from structure: ~50 ops; fusion halves elementwise chains; head gpu_split = 10 dispatches at
5 Mpx (Concat boundary prevents fusion); demosaic Conv + CCM Conv + tone chain (~4 fused → 1) +
display chain (~4 fused → 1) + ReduceSum/Cast/Add. Rough total: **~15–25 dispatches/frame** (the
timing patch's `dispatches=N` via `SOFTISP_VK_TIMING` will confirm). Per-dispatch cost on Adreno:
submit_ms + wait_ms + kernel exec; the timing patch's split will tell whether the cost is dispatch
submission vs execution vs sync. Since CPU≈Wgpu (~440 ms both), per-dispatch overhead is small vs
graph work; cutting dispatches via fusion helps only linearly with dispatch count, not with the
dominant arithmetic.

### 2.5 Memory traffic

5 Mpx f32 tensor ≈ 20 MB. Per-frame: frame input 20 MB (F32 [1,1,H,W] = 5 Mpx × 4 B) + head
intermediates (even_f/odd_f/stacked/cfa each ~5–20 MB at 5 Mpx or 2.5 Mpx) + tail RGB tensors
(1296×970×3×4 B ≈ 15 MB each × several) + display output ~5 MB. Total **tensor traffic ≈ 80–120 MB/
frame** UNVERIFIED (exact per-op shapes not measured). Adreno 642L memory bandwidth ~10–15 GB/s
shared with CPU/display → 100 MB/frame ≈ 7–10 ms pure transfer at peak, but real ISP traffic with
round-trips and intermediates is a real fraction of the 440 ms. Fusion reduces intermediate traffic
(the chain keeps the running value in registers, `chain.rs:199-202`). Bandwidth-bound is plausible but
not proven; CPU≈Wgpu suggests the cost is arithmetic-bound or sync-bound, not pure bandwidth.

### 2.6 Cross-engine strategy comparison

MNN (`isp.*` fused shaders, one dispatch per fused stage; display pack one dispatch; head fused
unpack+normalize+BLC+CFA in one dispatch) vs Burn (IR-IR runtime graph, eager interpreter per op, no
burn-fusion/burn-cubecl-fusion — `burn-ir-ir-optimization-report.md` §4: executes ops one-by-one,
fusion only if backend fuses individually) vs tract (ONNX graph + tract-wgpu per-op kernels, plus
fuse_elementwise chain rewrites).

| Strategy | MNN | Burn IR-IR | tract-wgpu (current) |
|---|---|---|---|
| One dispatch per fused stage | Yes (`isp.*` ops) | No (eager op-by-op) | Partial (fuse_elementwise chains only) |
| Fused head (unpack+norm+BLC+CFA) | Yes | No | No |
| GPU zero-copy AHB output | Yes | Partial (wgpu_pack landed) | No (host decode `frame_from_output`, `engine.rs:1384-1448`) |
| Per-input dedup / scratch pool | Yes | Yes | Partial (param_tensor_cache landed, `engine.rs:261-268, 567-574`) |
| Custom ISP op registration | Yes (MNN Vulkan) | No | No (standard ONNX only) |

Reachable inside tract's ONNX-graph + tract-wgpu architecture: fuse_elementwise chains (present,
partial), Const-folding head constants, F16 (partial coverage, accuracy risk), per-input dedup
(landed), moving decode out of timed window. Requiring architecture changes: fused `isp.*` head/display
kernels (no custom op registration in tract-wgpu), GPU-side output handoff into AHB (tract decodes to
host Vec<u8>), one-dispatch fused head. Those are engine-switch-level changes, not tract-internal.

### 2.7 Honest ceiling

Given CPU≈Wgpu (~440 ms steady), the graph's intrinsic work costs ~440 ms on Adreno 642L regardless of
executor. Tract-internal levers that **reduce graph work**: fusion (fewer dispatches, less intermediate
traffic — but bounded by structural Concat/Cast/ReduceSum boundaries), head Const-folding (marginal), F16
(bandwidth halving, accuracy risk, partial kernel coverage). Levers that only **shift where it's paid**:
per-input dedup (landed), moving decode out of `inference_duration_ns` (telemetry + ~host ms), engine
switch (moves work to mnn/burn fused execution — ~3–5× headroom).

**Best case tract after all tract-internal levers**: hard to bound below ~300–350 ms without reducing
the graph's arithmetic (fewer ops / lower resolution / F16). The engine-switch baseline (mnn 87–95,
burn_wgpu 167–178) shows what fused execution achieves. So: **tract optimization is worth it only as
a stopgap while tract is the registered/selected engine; for perf-sensitive use, switching to
mnn_vulkan or burn_wgpu is the decisive lever** (~300–450 ms saved). Tract's value is priority 110
(above MNN 99) when Burn fails to register — keeping it correct and moderately fast matters, but
closing the 3–5× gap to MNN inside tract is not achievable without architecture changes (custom fused
kernels, GPU output handoff).

## 3. Ranked backlog

| # | Lever | Expected Δ | Single-frame? | Effort | Risk | Verification |
|---|---|---|---|---|---|---|
| 1 | Switch engine away from tract: `echo burn/mnn > /sdcard/download/softisp-engine` or ensure Burn registers so `auto` (120) wins tract (110) | ~300–450 ms (tract ~440 → burn_wgpu ~167–178 / mnn_vulkan ~87–95) | Yes | Low (marker/env) | Low | Device: `mnn_inference` phase column before/after each engine switch; confirm registration via `SOFTISP_VERBOSE=1` |
| 2 | Run `SOFTISP_VK_TIMING` timing patch (`submit_ms`/`wait_ms`/`dispatches=N`) to settle dispatch-vs-exec-vs-sync split | Diagnostic; gates #3–#5 | Yes | Low | None | Confirm `dispatches` count matches §2.4 estimate (~15–25); split submit/wait/exec |
| 3 | Fuse head Div constants: Const-fold `max_val`/`blc_vals` so head Divs read constants (fewer param tensors/uploads) | ~1–5 ms host | Yes | Low | Low | Device: prepare phase 11–24 ms shrinks; golden checksum unchanged |
| 4 | Extend fuse_elementwise chains across Cast/Reduce boundaries where shape-compatible (tone Pow, display ReduceSum/Cast/Add) | ~2–10 ms inference | Yes | Medium | Medium (numerics) | Device: inference 422–519 ms shrinks; output byte-identical vs F32 golden |
| 5 | F16 precision for normalized [0,1] tail (tone/display) where kernel coverage allows | ~10–30 ms (bandwidth) | Yes | High | High (accuracy) | Device: byte-identity vs F32 golden; measure tone/display quality |
| 6 | Move `frame_from_output` host decode out of timed window (or GPU-pack like Burn's `wgpu_pack.rs`) | ~5–15 ms + cleaner telemetry | Yes | Low–Medium | Low | Device: post 6–16 ms removed from `inference_duration_ns`; check telemetry split |
| 7 | GPU-side output handoff into AHB (tract currently decodes to host Vec<u8>, `engine.rs:1384-1448`) | ~10–20 ms | Yes | High | Medium | Requires architecture change; compare to Burn `wgpu_pack.rs` |
| 8 | Fused `isp.*` head/display kernels (tract-wgpu custom op registration) | ~50–150 ms | Yes | High | High | Architecture change; outside current tract-wgpu scope |

Order: #2 first (diagnostic gates the rest), then #1 (engine switch — biggest lever, decide whether to keep investing in tract), then #3/#4/#6 (tract-internal, low risk), #5 conditional on accuracy validation, #7/#8 only if tract must stay and the gap to MNN must close inside tract.

## 4. Where the pending timing patch refines numbers

The `SOFTISP_VK_TIMING` patch (submit_ms vs wait_ms vs `dispatches=N` per frame) is landing in parallel. Its output settles:
- whether the 440 ms is dispatch submission, kernel execution, or host↔device sync (currently unknown — CPU≈Wgpu rules out dispatch being pathological, but the split is still open);
- the actual dispatch count (validate §2.4's ~15–25 estimate);
- whether any per-op dominates (justifies #4/#5) or whether it's uniform graph work (reinforces the honest ceiling).

Until those numbers land, all inference-ms deltas above are estimates.

## Assumptions / open questions

- `inference_duration_ns` = `plan.run()` only (`engine.rs:1057-1059`); decode is in a separate post phase. Confirmed by reading; real host/GPU split unverified.
- LITE has no `GridSample` node (`use_warp: false`, `profile/mod.rs:340`; `push_tone_stage` gated on `use_warp`, `tone.rs:8`) — the GridSample CPU fallback is moot for LITE.
- RESOLVED (was: "UNVERIFIED whether cabi overrides use_gpu_split_head"): the tract app path sets it
  true (`preview.rs:87`, verified by reading + the device log's 25/12 plan structure = gpu_split head).
  The LITE const stays false for migration safety (burn shares LITE); the const flip is gated on the
  burn-ir BitwiseAnd/BitShift lowering arms (audit: small change set, see §2.2).
- Which engine the marker/`auto` selected on this device build (tract observed; Burn/mnn registration confirmed present in the device log, but whether Burn's factory actually built is UNVERIFIED).
- F16 accuracy impact on 10/12-bit RAW ISP math unmeasured; no device quality gate exists yet.
