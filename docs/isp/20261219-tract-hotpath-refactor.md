# Tract Hotpath Refactor — Findings & Design (2026-12-19)

**Branch:** `agent-tract-hotpath` (based on origin/master 8f94e7dd)
**Worktree:** `/data/data/com.termux/files/home/worktree/tract-hotpath`
**Status:** Phase 1 committed (81254576). Phases 2–4 in progress / blocked as noted below.
**Verification:** UNVERIFIED — subagent may not run `cargo build/check/test/clippy` (§1.10). All changes arrive with an assumptions list; central verification turns them into facts.

---

## User directive (verbatim)

Break prepare/inference/post timing so `inference_duration_ns` measures ONLY `plan.run()`.
Prepare (parameter overrides from previous-frame 3A metadata) completes before the current frame's capture buffer arrives.
Zero CPU preprocessing: feed the RAW16 capture buffer to the GPU as a tensor input directly — no per-sample CPU conversion loops, no CPU u16→f32 widening, no per-pixel CPU decode. The graph's head nodes do the widening on GPU.

---

## Phase 1 — Timing split (COMMITTED: 81254576)

### What changed

`cam-rust/cam-tract/src/engine.rs`:
- Refactored `infer()` into `prepare_inputs()` (overrides + input tensor construction) and `run_plan()` (`plan.run()` only).
- `process()` now times each phase separately:
  - `prep_ns` = prepare (controller read + override folding + input tensor construction)
  - `inference_ns` = `plan.run()` only
  - `post_ns` = `frame_from_output()` (display tensor decode)
  - `total_ns` = prep + inference + post
- Sets `frame.prep_duration_ns`, `frame.inference_duration_ns`, `frame.post_duration_ns`, `frame.total_duration_ns`.
- Lock order preserved: controller read happens before the runtime lock (consistent with the original `infer()`).

`cam-rust/cam-types/src/frame.rs`:
- Added `post_duration_ns: u64` to `IspFrame`, initialized to 0 in `new()` and `new_external()`.
- Updated doc comment for all three timing fields.

All ~20 literal `IspFrame { ... }` construction sites across cam-isp, cam-ipa, tests, and examples updated with `post_duration_ns: 0` (sites using `..IspFrame::new(...)` pick up the default automatically).

`anw/src/pipeline_runner/worker.rs`:
- `t_mnn_prepare_ns` ← `out.prep_duration_ns`, `t_mnn_inference_ns` ← `out.inference_duration_ns`, `t_mnn_output_ns` ← `out.post_duration_ns`.
- `engine_prepare_ns` / `engine_post_ns` tracked alongside `engine_inference_ns` in the non-MNN path.

`anw/src/pipeline_runner/mod.rs`:
- `Done` field doc comments updated (historical `t_mnn_*` names, generic across engines).

`anw/src/app/preview.rs`:
- Log line now prints `prepare X / inference Y / post Z` instead of `mnn_prepare / mnn_inference / mnn_output`.

### Assumptions (Phase 1)

- `IspFrame` is constructed via `IspFrame::new()` / `new_external()` or full literal struct construction in all sites found by `grep "IspFrame {"`. No other construction sites exist outside cam-rust.
- Adding `post_duration_ns` to `IspFrame` does not break any crate that pattern-matches on `IspFrame` fields (no destructuring by position found).
- `prepare_inputs()` taking `lsc_strength`/`exposure_gain` as parameters (read before the runtime lock) preserves the controller→runtime lock order.
- `TValue`/`Tensor` clone (used implicitly by the dedup in Phase 2) is cheap — tract tensors are ref-counted.
- The `t_mnn_*` field names on `Done` are kept for compatibility; their semantics are now generic (prepare/inference/post) rather than MNN-specific.

---

## Phase 2 — Zero-CPU-preprocess input (tract-local parts implemented; graph part BLOCKED)

### Datum trace result

The LITE profile with `force_input16 = true` (set in `anw/src/app/preview.rs:81-85` for tract) selects the head in `cam-rust/cam-isp/src/profile/chain/head.rs:157-175`:

```
RawFloatInputBlock  →  declares F32 [1,1,H,W] graph input
UnpackCfaBlock(NativeFloat, fast_unpack, downscale=2)  →  expects F32 input, no Cast
```

**Finding:** The LITE graph declares **F32** `[1,1,H,W]` for its frame input (via `RawFloatInputBlock`, which is a graph-input placeholder emitting no node). There is **no GPU Cast node** at or immediately after the head — `UnpackCfaBlock(NativeFloat)` expects F32 directly. The CPU-side `frame_tensor` currently widens u16→f32 per-sample (`raw.iter().map(|&s| s as f32)`) inside the timed window.

### Tract-local changes implemented in Phase 2

**1. Parameter last-value dedup** (`cam-rust/cam-tract/src/engine.rs`):
- Added `param_tensor_cache: Mutex<HashMap<String, (Vec<u8>, TValue)>>` to `TractEngine`.
- In `prepare_inputs()`, for each parameter input: if the computed bytes match the cached bytes for that input name, the cached `TValue` is cloned instead of calling `tensor_from_bytes()`. Otherwise a new tensor is built and cached.
- Mirrors the MNN `set_extra_inputs` dedup pattern (`docs/isp/20261126-upload-dedup-critical-path.md`, commit `20dbcfe1`) but is simpler: byte-level comparison per tensor name, no opt-in flag (always on, since tract's overrides are pure functions of controller state + params).

**2. I16 frame tensor via single memcpy** (`cam-rust/cam-tract/src/engine.rs`, `frame_tensor()`):
- The `(Planar, I16)` arm now copies RAW16 bytes into a `Vec<i16>` with a single `copy_from_slice` (memcpy) — no `u16::from_le_bytes` loop, no per-sample `map`. u16 and i16 share the same little-endian layout, so the bit pattern is identical.
- This arm is exercised when the graph declares INT16 frame input (e.g. `RawInput16Block` head). LITE currently uses F32, so this arm is preparatory for the graph contract change below.

### BLOCKED: graph contract change (shared contract — STOP per §1.10)

Full zero-CPU-preprocess for LITE requires changing the frame input datum from F32 to I16 (or I32 packed) with a GPU Cast node:

```
Option (a): RawInput16Block (I16 [1,1,H,W]) + Cast I16→F32 node → frame_tensor feeds I16 via memcpy
Option (b): Graph contract changes to RAW16 input + GPU widening at head
```

Both ripple into `cam-rust/cam-isp/src/profile/chain/head.rs` (head selection) and `cam-rust/cam-isp/src/blocks/raw_input.rs` (block declarations), and potentially cam-burn/MNN engines (they share the graph composition contract). Per the directive: **STOP at design, write it up, report before proceeding.**

**Design for the unblocked graph change (not implemented):**
1. In `head.rs`, the `force_input16` branch switches from `RawFloatInputBlock` to `RawInput16Block` followed by a new `CastBlock` (INT16→F32) or the existing `UnpackCfaBlock` is modified to accept INT16 and emit a Cast op.
2. `frame_tensor()` `frame_datum` becomes `DatumType::I16`; the I16 memcpy arm above handles the upload.
3. cam-burn and MNN engines that consume the same composed graph need to handle INT16 frame input — blast-radius analysis required.
4. The `force_input16` flag's meaning flips from "host widens to F32" to "graph declares I16, GPU casts" — preview.rs comment needs updating.

### Staleness window (relevant to Phase 3)

Parameter preparation uses the controller state available at prepare time (previous-frame 3A). Parameters safe to pre-compute: WB gains, CCM, tone scalars, saturation, BLC (all derived from the controller snapshot that changes slowly). Parameters that must be fresh: LSC strength (read from controller in `prepare_inputs()` — changes per frame), EIS warp grid (gyro-derived, per-frame). The one-frame pipelining (controller state from frame N applied to frame N+1) matches the existing Burn/MNN behavior (`docs/architecture/PIPELINE_BLOCKS.md` §8.3).

---

## Phase 3 — Prepare pipelining (NOT STARTED — design only)

Requires a tract-side API to accept pre-built parameter tensors or a prepare/run split on `IspEngine`/`TractEngine`. The trait already has `process_with_metadata()` (cam-isp/src/engine.rs:505) but it takes `FrameMetadata`, not pre-built tensors. Adding a trait method ripples to all engines (cam-burn, MNN, CPU, direct_vulkan) → **STOP at design + assumptions, report before implementing**, per §1.10.

Design sketch (not implemented):
- `TractEngine::prepare_overrides(p) -> HashMap<String, Vec<u8>>` — public method to pre-compute overrides from controller state.
- Worker calls it after dispatching frame N, caches the byte map.
- When frame N+1 arrives, worker passes pre-built parameter bytes; `TractEngine` skips `overrides()` and binds cached tensors.
- Requires either a new `IspEngine` trait method or downcast to `TractEngine` in the worker (can't cross shared-library boundary for MNN, but tract is `libcam_tract.so` so downcast works).

---

## Phase 4 — GPU output pack (NOT STARTED — depends on Phases 1-3)

Replace `frame_from_output()` per-pixel BGRA CPU loop with GPU pack. The graph already emits PackedRgb I32; the CPU loop is the remaining interleave/decode. May need shared-contract change (output tensor type) → **STOP at design if cross-engine**.

---

## Commit summary

| Phase | Commit | Files | Status |
|-------|--------|-------|--------|
| 1 | 81254576 | engine.rs, frame.rs, worker.rs, mod.rs, preview.rs, ~15 construction sites | COMMITTED |
| 2 | pending | engine.rs (dedup + I16 memcpy) | IN PROGRESS |
| 2 (graph) | — | head.rs, raw_input.rs, blocks/ | BLOCKED (shared contract) |
| 3 | — | IspEngine trait, TractEngine, worker.rs | DESIGN ONLY |
| 4 | — | frame_from_output, wgpu_pack | DESIGN ONLY |
