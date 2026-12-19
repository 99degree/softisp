# Tract-internal perf backlog — implementation-ready site map

Status: **read-only, docs-only, UNVERIFIED**. No production code changed; no `cargo build/check/test/clippy` run (AGENTS.md §1.10 — subagent may not verify; main agent verifies at landing). Every line below is derived from code reading only; anything not confirmed by reading is marked UNVERIFIED. Gating numbers (`dispatches=N`, `submit_ms`, `wait_ms`, `upload_bytes`) are pending the `SOFTISP_VK_TIMING` telemetry (commits 83c0ff92/be2793c0) landing on device soon; these numbers re-rank the items.

Source docs read first: `docs/performance/TRACT_THROUGHPUT_ANALYSIS.md` + `docs/performance/TRACT_PERF_OPTIMIZATION_ANALYSIS.md` (both 2026-12-19, this worktree).

## Device probe verdict (context, not part of the backlog)

Steady state on Adreno 642L, LITE graph 2592×1940 sensor → 970×1296 display, Wgpu plan:

| phase | ms |
|---|---|
| prepare (verbatim copy + overrides + dedup) | 11–24 |
| inference (`plan.run()` only, post timing split) | 422–519 (steady ~430–445) |
| post (output decode) | 6–16 |
| present | 12–41 |

- CPU plan ≈ Wgpu plan (~422–450 ms both, `softisp-tract-cpu` A/B) → the cost is the **graph's intrinsic arithmetic**, paid similarly by both executors. Dispatch tuning is not the cliff; tract-internal levers must **reduce graph work** (fusion, constant operands) or **move work off the timed window** (staging/decode). Best case without reducing arithmetic: ~300–350 ms.
- The engine switch (burn_wgpu ~167–178 ms or mnn_vulkan ~87–95 ms) is the #1 lever (~300–450 ms) but is **not tract-internal**; out of scope here. Tract stays relevant as priority-110 fallback when Burn fails to register.

## Ranked table (top implementable items)

| # | Item | Effort | Expected saving | Gating metric (`SOFTISP_VK_TIMING`) |
|---|---|---|---|---|
| 3 | Const-fold the head's Div constants (`max_val`/`blc_vals`) | Low | ~1–5 ms host | `prepare_ms` (11–24 ms) ↓; `upload_bytes` ↓ |
| 4 | Extend `fuse_elementwise` across Cast/Reduce/tone-Pow boundaries | Low–Medium | ~2–10 ms inference | `dispatches=N` ↓; inference 422–519 ms ↓ |
| 6 | Decode/staging out of the timed window (double-buffer prepare / GPU output pack) | Medium (design-blocked) | ~5–15 ms | `prepare_ms` ↓; `post_ms` (6–16 ms) removed or overlapped |

Sketch-only: #5 F16 tail, #7 GPU output handoff into AHB, #8 fused custom kernels (§Sketches).

---

## Item #3 — Const-fold the head's Div constants (~1–5 ms host)

### Current behavior (file:line)

`NormalizeBlcUnpack32Cfa` gpu_split head emits two `Div` nodes against scalar params:

- `cam-rust/cam-isp/src/blocks/normalize_blc_unpack32_cfa.rs:233-234`: `Div(even_f, max_val)` / `Div(odd_f, max_val)`; both converge on `Concat` (:235-240), which is not elementwise, so no fusion (see #4).
- The scalars are declared as **runtime graph inputs** with per-session defaults: `:364-386` `extra_inputs()` (`max_val` [1] F32 at :373, `blc_vals` [1,4,1,1] at :372, plus `bayer_pattern`, `cfa_w`, `cfa_b`; `mask`/`shifts` I32 at :383-384) and `:389-418` `extra_input_defaults()` (`max_data = sensor_max` LE bytes at :396, `blc_data` at :391-395).
- Alias names: `cam-rust/cam-types/src/tensor_names.rs:135` `ISP_WHITE_LEVEL_ALIASES` (max_val), `:59` `BLC_VALS_ALIASES` (blc_vals).
- Per frame, `cam-rust/cam-tract/src/engine.rs:315-360` `overrides()` binds `max_val = p.sensor_max.max(1.0)` (:358) and `blc_vals = folding::blc_normalized(&blc, p.sensor_max)` (:372-373); `:524-583` `prepare_inputs()` builds each via `tensor_from_bytes` (:1369-1395), with `param_tensor_cache` last-value dedup (:567-574) skipping the rebuild when bytes are unchanged (dedup already landed; headroom is now the dedup/hashmap churn itself, not the alloc).
- Plan build path: `engine.rs:759` `build()` → `GraphComposer::compose_from_vec` (:800) → `tract_onnx::onnx().with_ignore_value_info(true)` parse → typing (`pin_until_typed` at :1124 on failure) → `apply_backend()` (:1216) → `into_optimized().into_runnable()` (:844-845). Tract-core's constant-folding passes run inside `into_optimized`, but `max_val`/`blc_vals` are **graph inputs**, not initializers, so nothing folds today — they remain per-frame runtime params and per-frame dispatch operands.

### Proposed change shape

- **cam-isp graph side**: bake `max_val` (sensor white level, fixed per sensor mode/session) and `blc_vals` (factory calibration, constant) as ONNX **initializers** at graph build time in `normalize_blc_unpack32_cfa.rs` (move them out of `extra_inputs`/runtime inputs into the graph's constant tensors; keep `emit_gpu_split_nodes` reading them from the initializer instead of a runtime input). `cfa_w`/`cfa_b` are already defaulted constants (:403-418) — same treatment already applies.
- **tract side (optional, same change)**: if tract-core's import/plan path is where folding should be hooked, the hook point is `WgpuTransform::transform` (`vendor/tract-wgpu/src/transform.rs:74`, `translate_model` at :111, chain rules registered :116-119) plus tract-core's own folding passes in `into_optimized` — but folding can only eliminate a runtime input if the input is promoted to a constant initializer upstream (cam-isp graph build); there is no tract-side value source for `p.sensor_max`. So the real change is cam-isp: declare `max_val`/`blc_vals` as initializers, remove them from the engine's per-frame override set (engine stops binding them; `overrides()` :315-360 skips them when the plan no longer declares the inputs).
- Guard: fold **only if the operand is constant at plan time** — sensor_max is fixed for the session (verified via `p.sensor_max` stability across frames; add an assert/fail-safe that keeps the runtime-input path if a frame's value diverges from the baked constant). Fold keeps the `Div` op (do **not** replace with `Mul(x, 1/max_val)` — reciprocal multiply is not float-exact; accuracy constraint: identical arithmetic, operand source changes only).

### Expected effect

- ~1–5 ms host: removes per-frame `tensor_from_bytes` + dedup-check + HashMap bind for 2 scalars (20 bytes/frame — bytes negligible; the win is bind churn, not bandwidth).
- Timing signature if it pays: `prepare_ms` (11–24 ms) shrinks; `upload_bytes` drops by the two scalar tensors per frame; `dispatches=N` unchanged (Div still runs, now reading an initializer); inference unchanged.
- Honest bound: small, because `param_tensor_cache` dedup already skips unchanged scalars. Land first (trivial, risk-free) regardless of telemetry.

### Risk + byte-identity constraints

- Accuracy: folding is exact for constants — verified only if `sensor_max`/BLC are genuinely constant at plan time. AE/exposure does not change the sensor white level; BLC offsets are factory calibration. Add a per-frame sanity check (first N frames: compare override bytes vs baked constant; mismatch → fall back to runtime input, log once).
- Graph-input removal ripples to any consumer binding `ISP_WHITE_LEVEL_ALIASES`/`BLC_VALS_ALIASES` by name (MNN/burn paths declare their own; tract binds only declared names, harmless extras dropped — see `overrides()` comment at :407-408).
- Golden checksum: unchanged if arithmetic is identical (Div with initializer operand == Div with runtime input of same value).

### Verification plan

- Host unit test (cam-tract): build the gpu_split LITE plan; assert `max_val`/`blc_vals` no longer appear in `runtime.inputs` and `overrides()` does not emit them; golden checksum `0x29d5e7f9d85ff925` unchanged (cam-tract 29 tests).
- Device: `SOFTISP_VK_TIMING` run — `prepare_ms` step-down on the same frames; output byte-identical vs F32 golden (`display output is smooth`, checksum held).
- Dependency: none beyond cam-isp + cam-tract.

### Key assumption

`sensor_max` and BLC offsets are constant for the whole session (constant at plan time), so baking them as initializers changes no per-frame value.

---

## Item #4 — Extend fuse_elementwise across Cast/Reduce/tone-Pow boundaries (~2–10 ms inference)

### Current behavior (file:line)

Fusion lives entirely in the vendored `tract-wgpu` (patched via root `Cargo.toml:38-40` `[patch.crates-io]`):

- `vendor/tract-wgpu/src/rewrite_rules/fuse_elementwise.rs:61-87` `start_binary_chain`: fires on a `GpuBinOp` only when one operand's shape == output shape (the non-broadcast operand is the head carrying shape).
- `:94-126` `fuse_into_successor`: requires exactly one successor (`single_succ`), successor not already a chain, successor is unary or binary (`rule_ensure!` at :103), successor reads `node` exactly once (:104), output shapes match (:105-107), and `extras < MAX_EXTRA_INPUTS` (`vendor/tract-wgpu/src/kernels/chain.rs:16`, `MAX_EXTRA_INPUTS = 3` — head + at most 3 extra operands per chain kernel).
- `:50-59` `start_elementwise_chain`; unary ops from `ELEMENT_WISE_OPS` (`kernels/element_wise.rs`); binary ops `FLOAT_BINARY_OPS = [mul, add, div, sub, pow, min, max]` (`kernels/bin_ops.rs:16`). Integer ops `bitand`/`shiftright` (`:18`, I32 only) are **deliberately NOT fusion-eligible** (vendored patch model: keep upstream float behavior byte-identical).
- Rules registered at `transform.rs:116-119`, run after `translate_model` (:111) in `WgpuTransform::transform` (:74).

What fuses today (per `TRACT_PERF_OPTIMIZATION_ANALYSIS.md §2.1`): tone `Mul→Mul→Add→Clip(max/min)` → 1 dispatch; display `Mul→Floor→Clip→Mul` → 1 dispatch; `Pow` and `ReduceSum`/`Cast`/`Add` stop the chain.

What does NOT fuse: the head's two `Div`s converge on `Concat` (not unary/binary → chain stops at :103); `ReduceSum` is a reduction (shape change → stop); `Cast` changes datum type (single-dtype chain kernel → stop); `Pow` may exceed the 3-extra-operand budget (tone scalars exposure/contrast/brightness/inv_gamma).

### Proposed change shape

All changes in `vendor/tract-wgpu/src/rewrite_rules/fuse_elementwise.rs` (+ `kernels/chain.rs` if the budget moves):

1. **Tone Pow as 5th chain step**: `start_binary_chain`/`fuse_into_successor` already permit any `FLOAT_BINARY_OPS` successor incl. `pow`; the limiter is `MAX_EXTRA_INPUTS = 3` (head + contrast + brightness + clip max/min already = 4 operands). Options: (a) raise `MAX_EXTRA_INPUTS` (uniform slot is 256 bytes — check `chain.rs` uniform budget before raising), or (b) reorder so the scalar-heavy tail stops at budget and `Pow` stays a standalone dispatch. Change shape: audit operand budget vs uniform size; if headroom exists, extend `extras < MAX_EXTRA_INPUTS` check and confirm `Pow` folds into the tone chain.
2. **Concat boundary in the head**: `Concat` is not elementwise — no `fuse_elementwise` extension reaches across it without a new chain step kind (a "gather/split" step that reads the Concat output into per-lane chains — new kernel, out of scope for this backlog; note it as the reason the head Divs remain standalone dispatches).
3. **Cast/Reduce boundaries**: `Cast` (F32→I32 etc.) changes datum type — not extendable without a mid-chain cast step (new kernel). `ReduceSum` changes shape — not extendable. Document both as "not fusable today; requires kernel work, see #8".

No cam-isp changes. Pure vendor/tract-wgpu rewrite-rule change.

### Expected effect

- ~2–10 ms inference: each fusion boundary removed = one fewer dispatch + one fewer intermediate tensor round trip. Tone chain 4→1 (already), display 4→1 (already); the delta is whatever `Pow`/tail steps remain standalone — confirmed by `dispatches=N`.
- Timing signature if it pays: `dispatches=N` drops (validate against §2.4 estimate ~15–25/frame); inference 422–519 ms shrinks linearly with dispatches removed; `upload_bytes` roughly unchanged (fewer intermediates, same inputs/outputs).

### Risk + byte-identity constraints

- Numerics: fusion applies the same per-element arithmetic in the same order — byte-identical IF the chain kernel does not reorder float ops. Verify against the F32 golden (`cam-tract` golden `0x29d5e7f9d85ff925` must hold; cam-tract 29 tests).
- Integer head nodes (`BitwiseAnd`/`BitShift`/`Cast` in the gpu_split head, I32) must stay out of chains — vendored patch constraint (`bin_ops.rs:7-9` comment). Any extension must key eligibility on `FLOAT_BINARY_OPS`/`ELEMENT_WISE_OPS` only.
- `single_succ` and single-reader guards prevent changing sharing semantics; respect them.

### Verification plan

- Host: add a cam-tract test (or vendor/tract-wgpu unit test) that builds the gpu_split head + tone + display subgraph and asserts the expected chain count (Divs standalone; tone including Pow fused if budget allows). Golden checksum unchanged.
- Device: `SOFTISP_VK_TIMING` — `dispatches=N` before/after; inference ms step-down; output byte-identical vs golden.
- Dependency: none (vendor crate only). Because `vendor/tract-wgpu` is `[patch]`, changing it changes the cam-tract build — main agent runs cam-tract tests at landing (subagent may not).

### Key assumption

The tone/display elementwise chains are shape-compatible (same-shape operands) so `start_binary_chain`'s shape rule passes; the only blocker is the 3-extra-operand uniform budget.

---

## Item #6 — Decode/staging out of the timed window (~5–15 ms)

### Current behavior (file:line)

Per frame, the tract frame loop is `anw/src/pipeline_runner/worker.rs` + `cam-rust/cam-tract/src/engine.rs`:

- Staging (`worker.rs:670-693`): `host_bytes = frame.data_bytes()` (:673) — RAW16 bytes exposed without widening; if AHB, `slot.stage(&frame)` (:682) does an identical-bytes memcpy into owned tensor memory; otherwise host bytes are the upload source. `config.params(frame.width, frame.height, staged, ...)` at :728 builds `ProcessParams` carrying the staged buffer.
- Input tensor construction (`engine.rs:524-583` `prepare_inputs`, timed prepare phase 11–24 ms): `frame_tensor(runtime.layout, runtime.frame_datum, p)` (:548) — for the gpu_split head (`FrameLayout::Verbatim`, I32, :1326-1344) one `copy_from_slice` of IDENTICAL bytes into a `[1,1,H,W/2]` I32 tensor (~10 MB memcpy of the 5 Mpx RAW16 view); for F32 Planar paths a per-sample `u16→f32` loop over the full sensor buffer (:1284-1293 — the expensive arm). Each of the 24 inputs rebuilt via `tensor_from_bytes` (:1369), deduped by `param_tensor_cache` (:567-574).
- Inference (`engine.rs:1057-1059`): `run_plan` = `plan.run()` only, timed separately since the timing split (commit de5cedf3, ROADMAP `Tract hotpath refactor` Phase 1).
- Post (`engine.rs:1068-1070`, 6–16 ms): `frame_from_output` (:1398-1448) — per-pixel Rust loop interleaving planar F32 RGB→BGRA (`data.push` per pixel per channel, ~5 MB alloc for 970×1296×4) — this phase is already outside `inference_duration_ns` after the split, but still inside `process()`'s wall time.
- Worker (`worker.rs:1000-1016` generic tract path): `engine.process(&params)` returns `out` with `prep_duration_ns`/`inference_duration_ns`/`post_duration_ns` (:1014-1016).

### Proposed change shape

Three options, in dependency order:

1. **Double-buffered prepare** (primary): `prepare_inputs()` for frame n+1 runs while frame n's `plan.run()` is in flight — needs an `IspEngine` trait prepare/run split accepting pre-built tensors (cam-tract already has `prepare_inputs`/`run_plan` internally at :524/:588; trait-level exposure ripples to all engines — ROADMAP marks Phase 3 "DESIGN ONLY, STOP at design": adding a trait method ripples to cam-burn/MNN/CPU). Change shape: trait method `prepare_inputs(p) -> TVec<TValue>` + `run_plan(values)` on `IspEngine`; worker stages frame n+1 into a second buffer set while n infers; buffers ping-ponged.
2. **GPU output pack** (Phase 4 design only): replace `frame_from_output`'s per-pixel CPU loop with a GPU pack writing straight into the output AHB (mirror Burn's `anw/src/wgpu_pack.rs`); tract currently decodes to host `Vec<u8>` (`engine.rs:1398-1448`, ROADMAP backlog #7). Needs shared-contract/AHB output changes — beyond tract-internal; listed as dependency, not a first step.
3. **Interim (B2a already landed)**: verbatim `copy_from_slice` of identical bytes (:1338-1342) replaced the per-sample loop for the gpu_split head; B2b (zero-copy AHB input via `wrap_external_tensor`) removes even the memcpy — separate task, noted here as dependency.

### Expected effect

- ~5–15 ms: `prepare_ms` (11–24 ms) shrinks by moving the frame_tensor host loop/memcpy off the critical path; `post_ms` (6–16 ms) removed if GPU-packed; inference window becomes `plan.run()` only (cleaner telemetry, no host decode contamination).
- Timing signature if it pays: `prepare_ms` step-down; `post_ms` → 0 or overlapped; per-frame host alloc bytes drop (the ~5 MB output Vec + 10 MB input memcpy).

### Risk + byte-identity constraints

- Buffer lifetimes / zero-copy contract: the staging buffer must stay alive and unmodified until the GPU reads it; double-buffering must not let frame n+1's staging overwrite frame n's input while `plan.run(n)` is in flight (AHB slot reuse rules — `slot.stage()` into owned memory, pooled-slot invalidation on mismatch, see worker.rs :670-693 comments).
- Trait ripple: any `IspEngine` signature change touches cam-burn, cam-tract, MNN, CPU engines — not tract-internal; requires coordination.
- Output bytes must be bit-identical (BGRA interleave order, clamp(0,255)) — GPU pack must match `frame_from_output` exactly (Burn's `wgpu_pack.rs` is the reference).

### Verification plan

- Host: cam-tract unit tests for `prepare_inputs`/`run_plan` separation; tensor values unchanged by any staging refactor; golden checksum `0x29d5e7f9d85ff925` held.
- Device: `SOFTISP_VK_TIMING` — `prepare_ms` and `post_ms` columns before/after; frame output byte-identical to baseline.
- Dependency: double-buffering needs the `IspEngine` prepare/run split (design only today — ROADMAP Phase 3 STOP); GPU pack needs output-AHB contract (#7/B2b). Item #6 can start on step 1's design without blocking #3/#4.

### Key assumption

`IspEngine` can expose a prepare/run split without breaking the other engines' contracts, and the AHB/pooled-slot lifetime rules can cover one frame of overlap.

---

## Sketches (≤6 lines each)

**#5 F16 tail (~10–30 ms bandwidth, high accuracy risk):** `vendor/tract-wgpu/src/kernels/element_wise.rs:16-19` and `bin_ops.rs:68-74` cover F16 for elementwise/binary; `cast.rs:33-34` Cast F32↔F16; `conv.rs:266` Conv F32/F16 with F16 accumulation gated behind `TRACT_WGPU_ALLOW_F16_ACCUMULATION` (off by default — F16 with f32 accumulation halves bandwidth not math); `reduce.rs:92,129` F16 support partial. Graph is F32 throughout (`frame_tensor` F32 Planar `engine.rs:1284`; all params F32). Converting tail (tone/display) to F16 needs datum consistency across Cast nodes + byte-identity vs F32 golden; Adreno 642L F16 halves texture/storage bandwidth. 10/12-bit RAW math has ~10 bits + headroom — F16 (11-bit mantissa, to 65504) adequate for normalized [0,1] but CCM/gain/tone-pow amplify rounding; accuracy risk real and unmeasured, no device quality gate exists. Not free; telemetry must show bandwidth-bound before attempting (CPU≈Wgpu suggests arithmetic-bound, not bandwidth-bound).

**#7 GPU output handoff into AHB (~10–20 ms):** tract decodes to host `Vec<u8>` in `frame_from_output` (`cam-tract/src/engine.rs:1398-1448`); Burn writes straight into the output AHB on the GPU (`anw/src/wgpu_pack.rs`, landed 2026-12-13). Overlaps the **paused B2b AHB-fd zero-copy work** (ROADMAP `Zero-copy input architecture` — B2b implementation items recorded: AHB-handle contract gap, import-path exposure, acquire-fence handling; feasibility verified, implementation separate). tract side: cam-tract output path + anw's AHB import. Not tract-internal-only (shared output contract); tract-internal slice = replace `frame_from_output` CPU loop with GPU pack. Dependency on #7's contract work; blocker note: same zero-copy buffer lifetime risks as #6.

**#8 Fused custom kernels (~50–150 ms, architecture change):** tract-wgpu is **ONNX-graph-only**: `cam-tract/src/engine.rs:771-776` forces `BlockOpsetMode::Primitive` on every block, dropping `custom_op_types`/`isp.*`; no `isp.*` custom-op registration exists in tract-wgpu (standard ONNX only). A custom-kernel seam would require: a new `register_wgpu_op!` arm (`vendor/tract-wgpu/src/transform.rs:49-64` macro), a WGSL kernel (`kernels/`), op schema + lowering in cam-isp ONNX emission, and plan-build wiring — engine-switch-level change, not tract-internal tuning. The MNN fused head (`isp.unpack32_blc_normal_cfa`, one shader dispatch) and fused display pack are the reference forms tract cannot replicate without this seam. Listed for completeness; not implementable from this backlog alone.

---

## Dependencies & ordering

1. `#3` first: trivial, risk-free, no telemetry needed to justify; lands immediately.
2. `#2 diagnostic first (from the source docs)`: `SOFTISP_VK_TIMING` `dispatches=N` must land before `#4` is prioritized — the dispatch count validates whether fusion boundaries actually cost anything on this graph (CPU≈Wgpu says arithmetic dominates; fusion helps only linearly with dispatch count).
3. `#4` after dispatch numbers: pure vendor/tract-wgpu, no trait ripple, bounded numerics risk — best implementable inference-ms lever.
5. `#6` last: blocked at trait level (prepare/run split design only, ROADMAP Phase 3 STOP); interim value is the design record so work starts the moment the API question is unblocked; #7/#8 are architecture changes, not backlog items.

---

ROADMAP pointer: `docs/overview/ROADMAP.md` tail gains one line (see commit).
