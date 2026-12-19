# LITE declares the shared packed32 gpu_split head (2026-12-19)

## What flipped

**`PipelineProfile::LITE` now declares `use_gpu_split_head: true`** (was
`false`), so the LITE profile owns the packed32 head declaration instead of
having the app patch it at runtime. Every other profile const
(MED, FUSED, HEAVY, PRO, TEST, UNIFIED, HDR, YUV, WHOLE) and `custom()`
keep `use_gpu_split_head: false`, so their chains are byte-identical to
before.

The architectural principle: all pipeline profiles share the same block
head — packed32 preferred — declared on the profile, not patched at the
app boundary. Consequently the now-redundant app-level patch was removed
from `anw/src/app/preview.rs` (`profile.use_gpu_split_head = true;`).

## Why burn-ir arms had to land first

LITE is shared with burn (`cam-burn/src/engine.rs:1254`,
`primitive_chain(PipelineProfile::LITE)`). With LITE declaring the gpu_split
head, burn's LITE chain composes `NormalizeBlcUnpack32Cfa` with
`.with_gpu_split()`, whose primitive ONNX emission
(`cam-rust/cam-isp/src/blocks/normalize_blc_unpack32_cfa.rs`,
`emit_gpu_split_nodes`) is:

```
even = BitwiseAnd(input, /mask)          # input & 0xFFFF
shifted = BitShift(input, /shifts, dir=RIGHT)   # input >> 16 (arithmetic)
odd  = BitwiseAnd(shifted, /mask)        # strip sign extension
even_f/odd_f = Cast(even/odd, FLOAT)
even_n/odd_n = Div(even_f/odd_f, max_val)
stacked = Concat([even_n, odd_n], axis=1)   # [1,2,H,W/2] F32
cfa = Conv(stacked, cfa_w, cfa_b)   # 2x1, stride 2x1
out   = Sub(cfa, blc_vals)          # [1,4,H/2,W/2] F32
```

`/mask` (0xFFFF) and `/shifts` (16) are INT32 scalar initializers. The
head applies BLC itself (`head_applies_blc()`), so core.rs skips the
second `BlcBlock`; DemosaicBlock+CcmBlock still run.

`onnx-ir-burn-ir/src/lower.rs` had **no** lowering arm for
`Node::BitwiseAnd` or `Node::BitShift` → they hit
`LowerError::UnsupportedOp`, so burn's LITE build hard-errored (no
auto-fallback: `select_engine` picks one engine; build errors propagate).
The ir-ir lowering arms landed first (`62b2a73e`), then the LITE flip.

No burn version bump was needed: burn-tensor 0.22.1 / burn-ir 0.22.1
already represent INT tensors (`DType::I32`,
`IntOperationIr::{BitwiseAnd, BitwiseRightShift, BitwiseLeftShift, …}`,
`context.rs:407` dtype_of propagates elem_type, runtime_graph executes
int tensors); onnx-ir 0.22.0 has `Node::BitwiseAnd`/`Node::BitShift`. The
gap was only the lower.rs arms (~8 lines + an int-binary helper).

## The lower.rs arms added

`cam-rust/onnx-ir-burn-ir/src/lower.rs`:

- Imported `IntOperationIr` (burn_ir) and `Direction`
  (onnx_ir::node::bitshift).
- `Node::BitwiseAnd(n)` → `binary_int(...,
  IntOperationIr::BitwiseAnd)`.
- `Node::BitShift(n)` → maps the resolved `config.direction`
  (`Direction::Right` → `IntOperationIr::BitwiseRightShift`,
  `Direction::Left` → `IntOperationIr::BitwiseLeftShift`) →
  `binary_int(...)`. ONNX's `direction` attribute is mandatory and is
  parsed into the closed `Direction` enum at graph build, so there is no
  unknown direction at lowering time — the match is exhaustive over the
  two variants.
- New `binary_int` helper mirrors `binary_numeric` but pushes
  `OperationIr::Int(variant(op))` (no separate `DType` tag, unlike
  `NumericInt`; the dtype rides on `BinaryOpIr.out`, inferred from the
  operands). Operands are rank-aligned by `binary_operands`, so the
  INT32 scalar mask/shift broadcast against the packed `[1,1,H,W/2]`
  plane.

Tests in `cam-rust/onnx-ir-burn-ir/tests/lower.rs` (mirroring the
`add_lowers_to_numeric_add` style):
- `bitwise_and_lowers_to_int_bitwise_and` — I32 in, asserts
  `OperationIr::Int(IntOperationIr::BitwiseAnd(op))`, `op.out.dtype ==
  I32`, shape `[1,1,2,2]`.
- `bit_shift_right_lowers_to_int_bitwise_right_shift` — direction RIGHT,
  asserts `IntOperationIr::BitwiseRightShift`, I32, shape.
- `bit_shift_left_lowers_to_int_bitwise_left_shift` — direction LEFT,
  asserts `IntOperationIr::BitwiseLeftShift`, I32, shape.

## Test updates

`cam-rust/cam-isp/src/profile/mod.rs`:
- `test_gpu_split_head_defaults_false` — LITE is now the exception:
  asserts `LITE.use_gpu_split_head == true`; MED, HEAVY, PRO, TEST,
  UNIFIED, HDR, WHOLE, YUV and `custom()` stay false (kept the 39-arg
  `custom()` call shape from the earlier verification fix).
- `test_gpu_split_head_selects_gpu_split_head_block` — LITE's default
  head is `isp_unpack32_blc` with INT32 input (no explicit set needed);
  the flag still selects the block on MED.
- `test_gpu_split_head_skips_blc_block` — LITE default skips BlcBlock
  (`head_applies_blc()` true); opting out restores it.
- `test_gpu_split_head_off_is_byte_identical` — "off" semantics now apply
  to every non-LITE const: legacy `raw_input_packed` head + BlcBlock +
  `head_applies_blc()` false.

`cam-rust/cam-isp/tests/test_profile_onnx.rs`:
- `test_lite_pipeline_has_correct_block_order` — LITE starts at
  `isp_unpack32_blc`, not `raw_input_packed`.

Coverage is preserved or strengthened; no assertion is relaxed.

## What burn gains

With the gpu_split head, burn's LITE path receives the packed INT32
`[1,1,H,W/2]` tensor verbatim from the host (one identical-bytes memcpy)
and the GPU splits each word into two int32 lanes in-graph
(BitwiseAnd/BitShift). The host-side `split_lanes` / lane widening leaves
burn's hot path — burn no longer does the INT16→F32 widening pass that
`force_input16` required. Output `[1,4,H/2,W/2]` F32 is unchanged from
the host-split primitive form (value-identical; the cam-tract golden
canary `0x29d5e7f9d85ff925` held because tract's `profile_blocks` helper
already set the flag).

## cam-tract helper decision

`cam-tract/src/engine.rs:1620` `profile_blocks` keeps its explicit
`profile.use_gpu_split_head = true` (harmless, explicit; the helper is
generic over LITE and FUSED). No cam-tract change → the cam-tract golden
checksum `0x29d5e7f9d85ff925` must not move, and nothing in this changeset
touches cam-tract's runtime path or vendor/.

## Burn-side review (gaps found, not changed here — cannot verify in this session)

cam-burn is deliberately out of this subagent's change scope
(`onnx-ir-burn-ir` + `cam-isp` profile/tests + `anw` preview.rs + docs
only), and this session cannot run `cargo build/test`, so the following
were reviewed but NOT fixed; they need the main agent's verification:

- `cam-burn/src/pipeline/kind.rs::frame_input()` returns
  `"raw_input_packed_block_frame"` for non-Fused kinds (incl. LITE), but
  the gpu_split head's graph input is `"raw_frame"` → the runtime-graph
  path's frame binding (`runtime_graph.rs:958`,
  `binding.name == self.kind.frame_input()`) mismatches for LITE.
- `cam-burn/src/generated/pipeline_meta.rs::PIPELINE_LITE_INPUTS[0]` =
  `"raw_input_packed_block_frame"` (stale for gpu_split LITE);
  `Inputs::from_blocks` requires every listed name be declared by the
  chain (spec.rs:52).
- `cam-burn/src/pipeline/exec.rs::frame_tensor()` stages
  `[1,2,H,W/2]` split even/odd planes; gpu_split wants `[1,1,H,W/2]`
  verbatim (same byte count, reinterpreted).
- `burn_engine_processes_raw_frame` does NOT hard-code the old shape
  (feeds raw bytes), so no test-shape update is triggered there.
- The generated-model fallback (`src/generated/pipeline_lite.rs`) is
  maintenance-only and stale for the new head; it needs onnx-import
  regeneration — out of scope.

Open device assumption: burn i32 arithmetic-shift + mask correctness on
device (Adreno/Vulkan) is untested by the audit; the golden-canary
expectation is value-identity with the host-split path.

## Commits

- `62b2a73e` feat(onnx-ir-burn-ir): lower BitwiseAnd and BitShift to burn int ops
- `ce267396` feat(isp): LITE declares the shared packed32 gpu_split head
- `dfc54a63` test(isp): retarget gpu_split head tests to LITE-default-on
- `ab57e91e` refactor(anw): remove redundant use_gpu_split_head runtime patch

## Runtime binding fixes (burn bindings, agent-lite-packed-flip)

The profile flip only moved the declaration; the burn runtime bindings still
assumed the old host-split head. Five fixes, all in `cam-burn/` and `anw/`
(none in `cam-isp/`, `onnx-ir-burn-ir/`, or `generated/`):

1. `cam-burn/src/pipeline/kind.rs::frame_input()` — LITE now returns `"raw_frame"`
   (the gpu_split head's `input_source` default), same as FUSED; MED/HEAVY keep
   `"raw_input_packed_block_frame"`. `runtime_graph.rs:958` and `spec.rs:48,98`
   consume `kind.frame_input()` and need no change.

2. `cam-burn/src/pipeline/mod.rs` + `exec.rs` — `BurnPipeline` records whether
   its head is the gpu_split packed32 boundary (`frame_input_verbatim`, true
   only for LITE) and exposes it as `pub fn frame_input_verbatim(&self) -> bool`.
   `begin_gpu_input` stages the persistent GPU-input tensor as `[1,1,H,W/2]`
   INT32 for LITE (one i32 word holds two adjacent u16 pixels, same byte count
   as the RAW16 source) vs `[1,2,H,W/2]` for MED/HEAVY/FUSED; `frame_tensor`
   reinterprets the raw packed u16 LE bytes as i32 row-major for LITE (no
   de-interleave) and keeps the even/odd split otherwise. The GPU-input fast
   path returns the same tensor, so host and GPU paths agree per head.
   MED/HEAVY/FUSED are byte-identical.

3. `anw/src/wgpu_input.rs` — new `VerbatimPipeline` (WGSL pass copying each RAW16
   row straight into the input tensor as i32 row words) plus `check_verbatim_copy`
   validation, mirroring `DeinterleavePipeline`/`check_deinterleave`. A
   `GpuInputFill` enum selects Deinterleave vs Verbatim through one `fill`
   entry point; tests cover the verbatim accept/reject matrix in the same style.

4. `anw/src/pipeline_runner/worker.rs` — `gpu_input` is now `Option<GpuInputFill>`;
   the variant is chosen at first use from the buffer size `begin_gpu_input`
   stages (LITE equals width*height*2 bytes, the split heads width*height*4
   bytes). No `cam-isp` `GpuEngine` trait change is needed, and anw keeps
   linking only the engine trait object.

5. Regeneration (done — with findings): the onnx-import path cannot run to
   completion today (burn-onnx 0.22.0 panics in burn-std on `pipeline_heavy`;
   `pipeline_med`/`fusedispcontroller_light` regen drifts from the committed
   files — pre-existing toolchain debt, unrelated to the flip).
   `PIPELINE_LITE_INPUTS` was hand-updated from the generated `forward()`
   (`raw_frame` + 6 `isp_unpack32_blc_*` + downstream 14); `pipeline_lite.rs`
   regenerated from the live LITE chain + one hand patch for a burn-onnx
   0.22.0 codegen gap (the scalar `shifts` operand of `bitwise_right_shift`
   is not unsqueezed like `mask`); MED/HEAVY/FUSED/controller files left at
   their committed state. The 10 `build_pipeline(Lite)` spec validation
   tests pass.

Assumptions (untested on device): verbatim staging byte layout = raw u16 LE
pairs reinterpreted as i32 row-major; `begin_gpu_input`'s `resource.size` is
the exact tensor byte count so LITE is distinguishable by size; burn i32
arithmetic-shift + mask correctness on device matches the host-split path.

## Central verification (2026-12-19)

All gates green: cam-burn 61/0/1 (runtime-graph parity + engine tests + full
suite), cam-isp 975/0/6, cam-tract 30/30 golden `0x29d5e7f9d85ff925` HELD,
onnx-ir-burn-ir 15/15, anw 105/0/1 (incl. 6 verbatim-fill tests), clippy
`-D warnings` 0, fmt clean, feature matrix (cam-burn no-default-features +
wgpu; `--all-targets` on the changed crates). The parity failure that gated
the flip resolved in three layers: (1) RgbDownscale's `sizes` was emitted only
as a valueless graph input — now also an INT64 initializer; (2) onnx-ir 0.22's
`extract_sizes_input` strips batch+channel — `ResizeSizes::Static` holds the
spatial `[H, W]`, while the lowerer's rank-4 check was dead code until this
branch (master's resize outputs were always concrete); (3) the RuntimeSession
executor had no `OperationIr::Int` arm — added `int_rank!` + `int_op()`.
Root-cause record: `docs/isp/20261219-lite-burn-resize-dynamic-shape.md`.
Device verification (burn i32 shift/mask on Adreno, verbatim staging layout)
is pending the deploy.
