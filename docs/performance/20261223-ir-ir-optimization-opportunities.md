# IR-IR (ONNX -> Burn IR) optimization opportunities after `optimize_lowered`

Read-only analysis, 2026-12-23, master `53b450c6`. Scope: the Burn runtime-graph
path (`cam-burn` `RuntimeSession::from_blocks` -> `onnx_ir_burn_ir::lower` ->
`optimize_lowered` -> `Interpreter`). No builds or tests were run; op counts are
analytical and every claim is backed by a file:line citation.

## 0. What the measured graph actually is

* The Burn runtime composes the chain in **Primitive** opset mode:
  `cam-rust/cam-burn/src/pipeline/runtime_graph.rs:1094`
  (`Some(BlockOpsetMode::Primitive)` -> `wiring.rs:129-130` forces fused blocks
  back to primitive). So the `336 -> 290` graph from
  `.tmp/bench-after-opt.log:428` / `.tmp/burn-no-stats-ab-long.log:407` is the
  **primitive** chain, *not* the `isp.*` fused opset described in the FUSED
  column of `docs/isp/20261223-isp-block-opset-inventory.md`. Read that
  inventory's *primitive* column for the Burn path.
* No `isp.*` custom op survives in a Burn graph: the interpreter only accepts
  `Custom` for the batch-boundary marker (`runtime_graph.rs:531`) and errors on
  any other (`runtime_graph.rs:532`). The marker is never inserted by cam-isp
  (grep: only the interpreter and the IR crate mention `BATCH_BOUNDARY`), so
  `batch_ranges` is currently exercised by tests only.
* Available logs carry **no lowered-op listing**, only the summary line
  (`runtime_graph.rs:1140`), so this report reconstructs the op mix from the
  lowering (`lower.rs`) and the emitting blocks. Any estimate below is marked
  *est.*.
* The pass removes 46 ops: `redundant=41, folded=5` (290 from 336). Every other
  counter is 0 in the device logs, i.e. the permute/involution/reduction/identity
  fusions currently find nothing in this chain.

## 1. Ranked opportunities

Legend: **NEW** = not covered by any landed or in-flight work; **covered** =
already handled; **in flight** = branch `agent-ir-identity` (`96e2c74e`).

| # | Opportunity | Where | Status | Est. saving on the 290-op FUSED graph |
|---|---|---|---|---|
| O1 | Lower scalar-constant binary/compare/pow operands to Burn's `*Scalar`/`*Elem` ops | `lower.rs` + interpreter | NEW | ~40 ops (est.) |
| O2 | Fuse multi-axis `ReduceSum` into `SumDims` when the reduced values are provably exact (0/1 masks) | `optimize.rs` + interpreter | NEW | 16 ops |
| O3 | Merge adjacent `ClampMin`+`ClampMax` into one `Clamp` | `optimize.rs` + interpreter | NEW | 3-4 ops |
| O4 | Deduplicate byte-identical initializers | `optimize.rs` | NEW | 5-10 ops (est.) + enables O1/O5 CSE |
| O5 | Fold `Reshape(init)` for multi-use initializers (clone the init at the aligned shape) | `optimize.rs` | NEW | 10-20 dispatches (est.), op count neutral |
| O6 | Constant-fold element-wise binary ops with two initializer operands | `optimize.rs` | NEW | 1 op + a 5 MB dispatch per LSC block (non-FUSED) |
| O7 | Fold `Cast` of an initializer (same-dtype identity, exact int<->int, exactly-representable int->float) | `optimize.rs` | NEW | 1-2 ops |
| O8 | Prune graph inputs whose tensor has no readers | `optimize.rs` DCE | NEW | 0 ops, removes per-frame uploads |
| O9 | Extend `fuse_one_reduction` to the `*Dim` variants it can actually see | `optimize.rs` | NEW | small |
| O10 | Reduce over an axis of length 1 is the identity | `optimize.rs` | NEW | small |
| O11 | General pure-op CSE (identical comparisons/clamps) | `optimize.rs` | NEW | small |
| O12 | `Max`/`Min` with a scalar constant -> `ClampMin`/`ClampMax` | `lower.rs` | NEW (NaN caveat) | 2 ops |
| O13 | Full-axis `MaxDim`/`MinDim` chain -> one full `Max`/`Min` | `optimize.rs` + interpreter | NEW | small |
| O14 | One-input `Cat`, identity `Reshape`/`Permute` | `optimize.rs` | **in flight** `96e2c74e` | already counted in the pass |

## 2. Details

### O1 (top) - scalar operands should not be rank-aligned with a `Reshape`

**Pattern.** `binary_operands` pads every lower-rank operand with unit dims via
a real `Reshape` op (`lower.rs:262-291`). The interpreter's rank macros require
both operands to have the *same* rank (`runtime_graph.rs:95-108`, `157-171`), so
the reshape is a genuine per-frame dispatch, not just shape inference.

**Evidence that scalar operands are common.** Every primitive block bakes its
scalar parameters as `[1]` tensors/inputs and then does a tensor binary op:
`tone.rs:198-227` (exposure, contrast, brightness, inv_gamma = 4),
`saturation.rs:121-209` (one/vibrance/scale/eps = 5), `vignetting.rs:232-250`
(strength/one/clip_min = 4), `head` primitive `Div(max_val)`/`Sub(blc_vals)`
(`normalize_blc_unpack32_cfa.rs:144-171`), display `Mul(scale)`/`Pow(gamma_exp)`
(`display.rs:479-495`, `591-640`), tone stats (`stats/tone.rs:200-240`, 2
comparisons), calibration (`stats/calibration.rs:171`, `Add(max, eps)`), and the
histogram: **44 comparisons** against scalar edges
(`stats/histogram.rs:121-166`; edges are `[1]` runtime inputs,
`histogram.rs:217-233`).

**Rewrite.** When one operand of a binary op is a single-element tensor, emit
the scalar form instead of `Reshape` + tensor form:
`NumericOperationIr::{AddScalar, SubScalar, MulScalar, DivScalar, GreaterElem,
LowerElem, GreaterEqualElem, LowerEqualElem}` and
`FloatOperationIr::PowfScalar` (all exist: `burn-ir/src/operation.rs:526,536,
546,566,618,628,636,646`, `FloatOperationIr::PowfScalar:156`). Requires
interpreter arms for those variants (`runtime_graph.rs:609-750` currently
implements none of the `*Scalar`/`*Elem` numeric forms and not `PowfScalar`).

**Safety.** Broadcasting a one-element tensor is elementwise application of the
scalar; `t.mul(one_elem)` and `t.mul_scalar(c)` are the same IEEE operation on
the same values, no rounding change. Restrict to `num_elements() == 1` (not
"shape [1]"), so `[3,1,1]` weights are untouched.

**Saving.** Each such op loses its align `Reshape` (CSE already collapses equal
(init,shape) pairs, so the win is one reshape per distinct scalar/shape, ~15 for
the histogram edges alone). *Est.* 35-45 of the 290.

**Test sketch.** IR test: `Reshape(init[1]->[1,1,1,1]); Mul(x4, padded)` vs the
scalar form; assert the scalar op is emitted and the reshape is gone. cam-burn
parity: the existing runtime-graph replay tests already compare against the
generated reference models on ndarray; run them with the rewrite on.

### O2 - `SumDims` for exact (mask) multi-axis sums

**Pattern.** `reduce` lowers one `ReduceDim` per axis (`lower.rs:799-807`), so
each histogram bin's `ReduceSum(axes=[2,3])` is 2 dispatches. `SumDims`
(`NumericOperationIr::SumDims`, `burn-ir/src/operation.rs:598`) is one op and
the wgpu/cubecl backend overrides it with a single multi-dim reduce kernel
(`burn-cubecl/src/ops/tensor.rs:517-523`), unlike the default fold
(`burn-backend/src/backend/ops/tensor.rs:857-860`).

**Why it is safe only here.** Float summation order changes when the two dims
are folded into one kernel, which is why the pass deliberately refuses it today
(`optimize.rs:31-37`). But the histogram/Cast consumers sum a value that is
exactly 0 or 1: the reduce input is `Cast` of a comparison mask
(`histogram.rs:180-194`). An exact 0/1 sum over <= 2^24 elements is exact in
f32 regardless of order, so the result is bit-identical. The optimizer must
*prove* mask-ness by dataflow (producer is `Cast` whose input is produced by
`Greater/Lower/Equal/GreaterEqual/LowerEqual/And/Or/Xor/Not`), not assume it.

**Saving.** 16 ops on the FUSED graph (one per bin); also one intermediate
tensor and one dispatch per bin.

**Test sketch.** Build `Greater; Cast; SumDim(axis=2); SumDim(axis=3)` and assert
one `SumDims`; build the same chain over a non-mask input and assert it is kept;
parity test with random 0/1 masks and a non-mask control.

### O3 - merge `ClampMin` + `ClampMax` into `Clamp`

`Clip` with both bounds lowers to two clamps (`lower.rs:337-363`,
`399-418`). `NumericOperationIr::Clamp(ClampOpIr{tensor,min,max})` exists
(`burn-ir/src/operation.rs:1210-1215`) and `Tensor::clamp` is available, but the
interpreter only has `ClampMin`/`ClampMax` (`runtime_graph.rs:697-719`), which
is why the pass only consolidates same-kind pairs (`optimize.rs:548-592`).
Merging min-then-max (or max-then-min when `min <= max`) into `Clamp` is exact:
`clamp` applies the same two monotone bounds. Saving: 1 op per two-sided `Clip`
(head, demosaic_ccm, tone, display fast path -> ~4 on the FUSED graph, more on
primitive profiles). Test: clamp pair -> one `Clamp`; `min > max` kept as-is;
interpreter parity vs the two-step path.

### O4 - deduplicate identical initializers

`push_constant` dedups only by ONNX *name* (`context.rs:218-227`); embedded
constants have an empty name (`context.rs:244-246`) and equal payloads under
different names (`saturation/one`, `VignettingBlock/one`, `display/one`, ...)
stay separate `Init`s. Group by `(dtype, shape, raw bytes)` and remap ids
(preserve pinned/output initializers). This removes `Init` ops directly and,
because CSE keys on input id, lets their rank-align reshapes collapse too
(compounds with O1). Test: two named inits with identical bytes -> one `Init`
and one initializer entry; a graph output initializer stays distinct.

### O5 - fold `Reshape(init)` for multi-use initializers

`fold_one_constant_reshape` requires `use_count == 1` (`optimize.rs:616-618`),
so a scalar reused by several ops keeps one `Reshape` per distinct target shape
after CSE. Option: create one extra initializer with the target shape (same
bytes/dtype) and alias the reshape to it; `Init` is metadata (the interpreter
skips it, `runtime_graph.rs:519`) while `Reshape` dispatches. Op count is
neutral, per-frame work drops. Pairs naturally with O4 (fewer duplicate inits).
Test: one init read by two reshapes to the same shape -> no reshape op, one
extra init; statuses normalized.

### O6 - fold `Init (op) Init`

`Add(grid_x2, grid_y2)` in the LSC in-graph path is two initializers
(`vignetting.rs:235`, `373-390`) and is exactly the case the onnx-ir constant
folder cannot handle (`runtime_graph.rs:1098-1102` documents the panic and why
simplification is off). Folding it in the Burn optimizer removes one dispatch
and a full HxW intermediate per frame. Safety: fold only exact IEEE ops
(`Add/Sub/Mul` on F32, integer bitwise/shift) **and** skip when any operand or
the host result is subnormal (GPU may flush denormals while the host does not);
`Div`/`Pow`/`Exp` are excluded. Test: two inits + `Add` -> one init with the
broadcast result; a subnormal case is kept.

### O7 - fold `Cast` of an initializer

`Size` lowers to a constant (`lower.rs:1069-1078`), and tone stats then emits
`Cast(Size) -> Reshape -> Concat` (`stats/tone.rs:255-280`). With the input now a
known initializer, `Cast` to the same dtype is a provable identity (the module's
bool-tagging caveat at `optimize.rs:41-46` applies only when the runtime value
may be bool - an initializer's value dtype *is* known). Int->int and exactly
representable int->float can be folded on the host too (check round-trip
equality before folding). Test: `Init(i64; [N]); Cast(f32)` folds when
`N as f32 as i64 == N`, kept otherwise; same-dtype cast folds.

### O8 - prune reader-less graph inputs

DCE prunes `graph.inputs` only for removed `Init`s (`optimize.rs:1005-1013`);
`LoweredGraph.inputs` entries whose tensor has no readers survive, and
`RuntimeSession::run` uploads every binding each frame (with memoization,
`runtime_graph.rs:1189-1210`). Add a liveness check over `op.inputs()` and drop
the binding (and the matching `graph.inputs` id). Relevant to STATS /
FUSED_NO_STATS, where the decoder is pruned but its parameters may remain
declared. Test: unused input binding removed, used one kept.

### O9 - `fuse_one_reduction` cannot fire on lowered graphs

`as_reduce_value` matches only the full-tensor `ReduceOpIr` variants
`Mean/Sum/Prod/Max/Min` (`optimize.rs:822-837`), but the lowering emits only
`MeanDim/SumDim/MaxDim/MinDim/ProdDim` (`lower.rs:88-117`, `799-807`). So the
pass is dead in production (its tests construct full reduces directly). Extend
it to the `*Dim` variants (collapse `ReduceDim(ReduceDim(x))` when the inner
output is one element) - the same single-element argument holds. Test: two
chained `SumDim`s whose intermediate is `[1,1]` -> one.

### O10 - reduce over a length-1 axis is the identity

`ReduceDim{axis}` with `input.shape[axis] == 1` returns the input for
Sum/Mean/Prod/Max/Min. Alias it away (the residual `Reshape` for keepdims=0
then becomes an identity reshape and disappears too). Cheap, always safe
(except MaxAbs). Test: `[1,3,1,4]` reduce axis 2 -> aliased; axis 1 kept.

### O11 - general pure-op CSE

`identical_view_before` only shares `Reshape`/`Cast` (`optimize.rs:234-251`).
Pure deterministic ops with identical inputs and attributes (comparisons,
`ClampMin/Max`, same-axis reduces) can be shared too. In this chain the
histogram comparisons are all distinct, so *est.* low; but it is a general
robustness win and makes statuses the only bookkeeping concern (already done by
`normalize_statuses`). Test: two identical `Greater` ops -> one.

### O12 - `Max`/`Min` with a scalar constant -> clamp

`fold_pair` lowers `Max(a,b)` to `Greater` + `MaskWhere` (`lower.rs:420-465`).
With a scalar constant operand, `ClampMin`/`ClampMax` is one op (LSC
`Max(t, clip_min)`, saturation `Max(max_c, eps)`). **Caveat:** current
`MaskWhere(Greater)` does not propagate NaN while Rust `clamp_min` does not
either, but a WGSL `max` may; only claim byte-identity after a backend check,
or restrict to integer tensors. Test: `Max(x, init[1])` -> `ClampMin`; NaN
parity pinned on the target backend.

### O13 - full-axis max/min chain

If a `MaxDim`/`MinDim` chain covers every axis, it equals a full `Max`/`Min`
(`ReduceOpIr`) - associative and commutative, no rounding. Requires interpreter
arms for the full-reduce variants (none exist, `runtime_graph.rs:609-750`).
Low: the chain's multi-axis reduces are partial (the intermediate is consumed
by `Concat`, e.g. `calibration.rs:186-195`), so the single-use condition rarely
holds.

### O14 - in flight

Branch `agent-ir-identity` (`96e2c74e`) adds a dedicated identity pass:
identity `Reshape`, identity `Permute`, and a one-input `Cat`. Do not duplicate.
Not covered there: a `Cat` whose inputs are otherwise empty tensors (no empty
tensors are produced by this chain anyway).

## 3. Pattern families requested but NOT APPLICABLE

The lowering implements no `Slice`, `Split`, `Expand`, `Gather` or
`QuantizeLinear` (`lower.rs:22-134` is the complete node list), so:

* consecutive expands / broadcasts: no `Expand` is ever emitted (rank
  alignment uses `Reshape`);
* split -> concat round trips: no `Split`;
* slice of a slice: no `Slice`;
* quantize/dequantize pairs: no quantize ops;
* transpose pairs: **covered** (`compose_one_permute`, `optimize.rs:696-749`);
* `Reshape(Transpose)` and mixed view rewrites: deliberately excluded
  (`optimize.rs:38-39`) - not provably equivalent for an arbitrary target;
* `Mul(Mul)`/`Add(Add)` reassociation and multi-axis sum before O2: deliberately
  excluded (rounding point), `optimize.rs:29-37`;
* `Mul+Add` fused scale-bias: Burn IR has no such op (no FMA variant in
  `NumericOperationIr`); only the backend's elementwise fusion could, which is
  already enabled (`ec5948b1`, `burn-wgpu` `fusion` feature).

## 4. What belongs at cam-isp composition instead

* **LSC in-graph grid:** `Add(grid_x2, grid_y2)` is computed from host-built
  vectors (`vignetting.rs:373-390`) - emit the combined `r2` initializer
  directly (O6 becomes unnecessary and a 5 MB/frame dispatch disappears in
  primitive profiles).
* **Histogram:** 16-bin `Less/Greater/And` + per-bin `Cast/ReduceSum` + `Concat`
  (`histogram.rs:106-205`) is ~half of the 290-op graph. A bucketize formulation
  (`floor(luma * bins)`, one comparison per bin or a gather) is a graph-shape
  decision for cam-isp, not an IR rewrite. Tracked already by the ROADMAP
  "cut the remaining RWRW hotspots" entry.
* **Saturation:** the 16-node RWRW sequence (`saturation.rs:121-209`) is already
  the top ROADMAP hotspot; O1 only trims its rank-align reshapes.
* **Tap identities:** `aux_hook_*` copies (`identity.rs`, `core.rs:56-61`) are
  already aliased by the ONNX lowering (`collect_aliases`, `lib.rs:77-112`), so
  they cost no Burn IR op; the ROADMAP entry about them concerns other engines.

## 5. Only MNN/tract can express

* The fused `isp.*` custom ops (`isp.tone`, `isp.display_bgra`,
  `isp.demosaic_ccm`, `isp.unpack32_blc_normal_cfa`, ...) are MNN-Vulkan-side
  shaders; the Burn interpreter rejects every non-marker `Custom` op
  (`runtime_graph.rs:531-532`) and the Burn runtime forces Primitive mode
  anyway. Do not try to land them on the Burn path.
* MNN/tract reductions may accept multiple axes in one op natively; the Burn IR
  equivalent is `SumDims` (sum only) - O2.

## 6. Measurement recommendation

The logs only expose the aggregate counters. Add an opt-in lowered-op listing
(e.g. behind the existing `SOFTISP_BURN_IR_OPT` debug flag or a
`SOFTISP_BURN_IR_DUMP` path writing the `OperationIr` Debug list to
`/sdcard/download/`) so the next pass can be ranked against the real op mix
instead of the source-derived estimate, and re-run the A/B
(`SOFTISP_BURN_IR_OPT=0` vs `1`) with the INFO line
(`runtime_graph.rs:1140`) to attribute each landed rewrite.
