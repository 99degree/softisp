# Burn IR optimization pass (runtime graph path)

Date: 2026-12-22
Status: implemented on branch `agent-burn-ir-opt`; central verification pending.

## Goal

The Burn runtime graph replays the same lowered operation list every frame
(~336 dispatches/frame, identical shapes; see
[`20261222-burn-forward-cost-study.md`](20261222-burn-forward-cost-study.md)).
This pass removes provably redundant operations from that list once, at graph
build, so every frame dispatches less work. Outputs must stay byte-identical:
the generated-model parity tests and the pipeline goldens are the contract.

## Placement

The pass lives in **`cam-rust/onnx-ir-burn-ir/src/optimize.rs`**
(`optimize_lowered(&mut LoweredGraph) -> OptimizationStats`), not in cam-burn:

- `LoweredGraph` is this crate's type, and it already carries everything the
  pass needs: the `burn_ir::GraphIr` operation list, the explicit graph
  outputs, the value bindings, and the initializer payloads.
- `burn_ir` types are a direct dependency here; `OperationIr::inputs/outputs/
  visit_mut/mark_read_only` are public, so no hack or re-lowering is needed.
- The invocation, the runtime switch and the logging are in cam-burn
  (`RuntimeSession::from_blocks`), where the graph is built, cached and
  replayed, and where the device A/B flag belongs.

## Passes

All rewrites are value-preserving on the Burn IR surface the interpreter uses;
none changes a dtype, a rounding point, or broadcast semantics.

1. **Dead-code elimination.** Backward liveness from the pinned outputs
   (`GraphIr.outputs` + `LoweredGraph.outputs`). Removes operations whose
   outputs feed nothing, unused `Init` operations, their initializers, and the
   matching boundary entries in `GraphIr.inputs`. `Drop`, `Custom` and
   `Distributed` operations are never removed (observable release / potential
   side effects).
2. **Redundant view removal and view CSE.**
   - identity `Reshape` (`out.shape == input.shape`, same dtype);
   - `reshape(reshape(x, s1), s2)` chains whose intermediate is consumed only by
     other reshapes (shape metadata is unobservable to a reshape consumer);
   - a later `Reshape`/`Cast` identical to an earlier one (same input tensor,
     output shape and dtype) is aliased onto the earlier result.
   A same-dtype `Cast` is deliberately **not** removed on its own: Burn IR tags a
   comparison output with its operand dtype while the runtime value is boolean,
   and `cast_bool_comparisons` relies on that Cast to turn the mask into a
   float.
3. **Clamp consolidation.**
   `ClampMin(ClampMin(x, a), b) = ClampMin(x, max(a, b))` and the `ClampMax`
   dual, when the intermediate has exactly one consumer and is not a graph
   output. Bounds are combined only in the same scalar representation; float
   NaN bounds and `u64` bounds that do not fit `i64` are skipped.
   `ClampMin` followed by `ClampMax` is deliberately **not** folded into
   `Clamp`: the runtime interpreter only implements `ClampMin`/`ClampMax`.
4. **Constant folding (narrow).** A `Reshape` of a single-use initializer moves
   the declared shape onto the initializer (payload bytes unchanged) instead of
   dispatching a reshape. No arithmetic is folded, so no rounding can change.

After the rewrites, every read's status is recomputed from the actual read
counts: the final read of each non-output tensor is `ReadWrite`, every other
read (and every graph-output read) is `ReadOnly`. Aliasing changes how often a
tensor is read, so the pre-pass statuses are no longer an ownership proof;
recomputing restores exactly Burn IR's contract instead of leaving every
aliased tensor shared.

Ordering is preserved: operations are only removed or rewritten in place, and
the pass is deterministic and idempotent.

## Escape hatch and attribution

`SOFTISP_BURN_IR_OPT` (Android property `debug.softisp.burn_ir_opt`, marker
`/sdcard/download/softisp-burn-ir-opt`) switches the pass. Default ON; a
disabling value (`0`/`off`/`false`/`no`) keeps the unoptimized lowering for an
A/B run. The flag is part of the lowered-graph cache key, so an optimized and
an unoptimized lowering never collide.

One INFO line per graph build:

```
Burn IR optimization: <before> -> <after> ops (dead=…, inits=…, redundant=…, folded=…, clamps=…)
```

The existing `Burn runtime graph: lowered … (N operations)` line and the
`dispatches` telemetry field both read the optimized count, so a device run
attributes the change directly.

## Tests

`cam-rust/onnx-ir-burn-ir/tests/optimize.rs` builds Burn IR graphs directly and
asserts the resulting operation list:

- dead operation removal, unused initializer/`Init` removal;
- identity reshape aliasing (and status normalization);
- reshape-chain collapse, identical-view CSE, same-dtype cast kept;
- reduction (`SumDim`) consumer of an aliased tensor keeps the final `ReadWrite`;
- clamp min/max consolidation;
- constant reshape folding (initializer shape moves, bytes unchanged);
- pinned (graph-output) reshape is kept;
- idempotence.

The crate has no tensor backend, so value parity is covered by the existing
cam-burn runtime-graph tests, which replay the optimized graph against the
generated reference models on the ndarray backend (and on wgpu when enabled).

## Assumptions

- The interpreter is the only consumer of the lowered graph; `GraphIr.inputs`
  is metadata and is only pruned together with removed initializers.
- Reshape is a row-major view: it is associative and only element count and the
  final shape matter, which is why reshape-only consumers can be collapsed.
- `ClampMin`/`ClampMax` are monotone max/min operations. Bounds are combined in
  the same `ScalarIr` representation and converted monotonically by the
  backend; NaN and out-of-range `u64` bounds are skipped.
- Every `Reshape` payload keeps its element count (the lowerer already asserts
  this), so moving an initializer shape never changes its byte length.

## Verification (main agent)

```bash
cargo fmt -p onnx-ir-burn-ir -p cam-burn -- --check
cargo clippy -p onnx-ir-burn-ir --lib -- -D warnings
cargo test   -p onnx-ir-burn-ir --test optimize
cargo test   -p onnx-ir-burn-ir --lib
cargo clippy -p cam-burn --lib -- -D warnings
cargo test   -p cam-burn --lib runtime_graph
# A/B: unoptimized path must still match the generated models.
SOFTISP_BURN_IR_OPT=0 cargo test -p cam-burn --lib runtime_graph
# wgpu parity when the device is available:
cargo test -p cam-burn --lib --features wgpu runtime_graph
```

The per-frame eliminated-op counts are printed by the new INFO line on the
first device run; they cannot be derived statically from the source.
