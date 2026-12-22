# isp.* batch opsets and whole-graph single-shader feasibility

- **Date:** 2026-12-22
- **Scope:** Burn IR-IR path (`cam-burn` -> `onnx-ir-burn-ir` -> `burn-ir` interpreter).
- **Roadmap item:** "further optimize the IR-IR path with opset fusion" (user todo 2026-12-22).
- **Verdict:** the batch-opset design can be represented but cannot reduce GPU
  submissions as long as submissions are already batched by cubecl-wgpu; a
  whole-graph single shader is not feasible for the 290-op graph. The only
  provable, value-preserving work left at the IR layer is redundant-op
  removal (landed) plus boundary bookkeeping (implemented here).

## 1. Grouped isp.* opsets delimited by no-op markers

### 1.1 isp.* ops do not exist on the Burn IR-IR path

`isp.*` is the FUSED profile's custom ONNX opset. On the IR-IR path every block
is retargeted to the primitive opset before the graph is composed:

- `cam-rust/cam-burn/src/engine.rs:1139-1144` - `pipeline_head.set_opset_mode(BlockOpsetMode::Primitive)` and the same for every aux block, with the comment that profiles request fused `isp.*` ops for the MNN path.
- `cam-rust/cam-burn/src/pipeline/kind.rs:108`, `pipeline/mod.rs:462,516,529` - same retargeting in the other chain builders.
- `cam-rust/cam-burn/src/pipeline/runtime_graph.rs:988` - the runtime path passes `Some(BlockOpsetMode::Primitive)`.

So there is no `isp.*` boundary in the lowered Burn IR to mirror: the boundary
structure was already erased upstream. Re-introducing markers would mean
changing the primitive retargeting, not just the optimizer.

### 1.2 Burn IR has no submit/batch/group concept

`burn-ir` is a flat list of `OperationIr` replayed in order. `burn-ir-0.22.1`
has no submit, batch or group operation; the `Interpreter` in
`cam-burn/src/pipeline/runtime_graph.rs:1068-1122` executes one operation at a
time via `Interpreter::run` (`:467-481`).

### 1.3 No faithful no-op marker exists in the IR

`Interpreter::run` treats only `OperationIr::Init` as a no-op
(`runtime_graph.rs:469`); every other top-level variant is either dispatched or
rejected (`other => Err(unsupported_operation(...))`, `:480`). There is no
`NoOp` variant, and identity ops (`Reshape` to the same shape, identity
`Permute`) are exactly what the optimizer removes.

The chosen representation is therefore a reserved opaque op:
`OperationIr::Custom(CustomOpIr { id: "softisp.batch_boundary", .. })`
(`onnx-ir-burn-ir::BATCH_BOUNDARY`). It is faithful because:

- dead-code elimination already keeps `Custom` ops unconditionally
  (`optimize.rs`, `dead_code_elimination`), so a marker can never be dropped;
- the optimizer never reorders operations, and every rewrite only removes an
  op or redirects a read to an earlier producer, so marker positions stay
  valid;
- `cam-burn`'s interpreter now skips exactly this id
  (`runtime_graph.rs:478-480`), so it is elided at execution.

`batch_ranges()` (`onnx-ir-burn-ir`) splits the operation list at the markers;
this is the structural contract a future batched runtime would consume.

### 1.4 Why batching cannot reduce submissions here

Submissions are already batched by cubecl-wgpu, not by the IR:

- `vendor/cubecl-wgpu/src/compute/stream.rs:854` - `flush_if_needed` submits when `tasks_count >= tasks_max`.
- `vendor/cubecl-wgpu/src/runtime.rs:359-363` - `tasks_max` defaults to **32** and is overridable with `CUBECL_WGPU_MAX_TASKS`.

With 290 ops the stream already issues roughly `290 / tasks_max` submits per
frame. Inserting IR markers cannot change that number: the markers carry no
computation, so the task count is unchanged, and cubecl does not read them.
Making markers force a submit would *increase* submissions, and making them
merge them is already what `tasks_max` does. The real submit lever is tuning
`CUBECL_WGPU_MAX_TASKS`, not the IR.

The hot-path study (`20261222-hot-path-split-study.md`) is consistent: the
replay floor is ~22 ms = 290 ops x ~0.08 ms/op of interpreter/dispatch cost
(`:20`), and the conserved GPU wait is execution-bound (`:44,126`). Cutting
the *op count* helps; regrouping the same ops does not.

### 1.5 What was implemented / deferred

Implemented (optimizer side, byte-preserving):

- `BATCH_BOUNDARY` marker constant and `batch_ranges()` splitter in
  `onnx-ir-burn-ir/src/optimize.rs`, exported from the crate.
- `cam-burn` interpreter skip for the marker id.
- IR tests: markers split batches, empty batches are skipped, the marker
  survives optimization in order, and a marker does not change the optimized
  computation (A/B on the same graph).

Deferred, with reasons:

- **Real per-batch submission:** no API exists. The interpreter dispatches
  eagerly and cubecl owns submission; adding batching would be a runtime
  rewrite with no dispatch-count benefit (§1.4).
- **Producing markers from isp.\* block boundaries:** the boundaries are erased
  by primitive retargeting (§1.1); this needs a cam-isp/cam-burn change, not an
  optimizer change.
- **One submit per batch:** strictly worse than the status quo (it can only
  raise the submit count above the cubecl batch).

## 2. Whole-graph single shader (one dispatch for all 290 ops)

This means generating one WGSL compute shader that executes the entire ISP
graph and submitting it once. It is **not feasible** for this graph; the
blockers are structural, not effort-related.

### 2.1 Blockers

1. **No device-wide barrier inside a dispatch.** WGSL guarantees ordering
   within a workgroup only; separate workgroups in one dispatch cannot
   synchronize. The ISP graph has frame-wide dependencies: statistics
   (AE/AWB/LSC) reduce the whole frame before later per-pixel stages can use
   them, and controller parameters close a loop across blocks. A single
   dispatch cannot order "reduce the frame" before "apply the result" unless it
   runs in a single workgroup (destroying parallelism) or uses a non-portable
   grid-sync extension.
2. **Reductions and histograms need multiple passes.** `SumDim`/`MeanDim`
   lower to `ReduceDimOpIr` (see `lower.rs::reduce`), histogram bins need
   atomics plus a normalization pass, and the rectifier does a 4-output `Cat`
   followed by `into_data()` (`hot-path study :90`). These are multi-dispatch
   by nature.
3. **Data-dependent indexing and control flow.** `GridSample2d` (the warp),
   the LSC gain-map gather, histogram binning and comparison masks all index or
   branch on values. Divergence is manageable per op but compounds badly inside
   a megakernel.
4. **Specialized kernels.** `Conv2d`, `AvgPool2d`/`MaxPool2d`, `Interpolate`
   and `Matmul` (`lower.rs` supported nodes) need tiling, shared memory and
   register blocking; they are already tuned cubecl kernels.
5. **Register/storage pressure.** At 4K there are dozens of live H x W
   intermediates; a single kernel would need them all in storage buffers, and
   workgroup memory is small (WebGPU default 16 KiB) so cross-stage reuse
   inside one workgroup is impossible.
6. **Precision identity.** The byte-identical contract requires reproducing
   each cubecl kernel's exact rounding (fma vs separate mul/add, accumulation
   order in reductions). A hand-written megakernel would round differently at
   many points - §2.2 of the optimizer already documents that float
   reassociation alone is enough to break it.
7. **Multiple outputs.** Six outputs are extracted per frame (calibration, rgb,
   zone, channel, tone, histogram - `RuntimeSession::run`). One shader could
   write them all, but only after the global-sync problem is solved.
8. **Maintenance.** It would bypass Burn/cubecl codegen entirely, for every
   future block.

### 2.2 Middle ground that actually helps

The useful, feasible direction is **fusing barrier-free connected components**,
not the whole graph:

- Elementwise chains (the optimizer's target) can become one kernel: no
  barrier, same rounding only if no reassociation is done.
- A block's internal stages that only have local (workgroup) dependencies can
  be one kernel each; this is exactly what `burn_fusion` does automatically on
  the wgpu backend, and what hand-written fused shaders already do where it
  matters (`isp.display_uint32_bgra`).
- Reductions/histograms stay separate dispatches.

### 2.3 Comparison

| Design | Kernels/dispatches | Feasible today | Byte-identical | Notes |
|---|---|---|---|---|
| Marker batch opsets | unchanged | representation yes, batching no | yes | §1: no submit reduction; cubecl already batches |
| Per-component fusion | reduced | partly (backend fusion) | yes if no reassociation | real win on the 22 ms replay floor |
| Whole-graph megakernel | 1 | no | no (rounding) | blocked by global sync, reductions, pressure |

**Recommendation:** keep the IR optimizer for redundant-op removal (it directly
lowers the replay floor), pursue per-component fusion through the backend for
kernel reduction, and tune `CUBECL_WGPU_MAX_TASKS` for submission overhead. Do
not invest in marker-based batching as a dispatch-count lever.

## 3. Evidence index

- `cam-rust/cam-burn/src/engine.rs:1139-1144`; `pipeline/kind.rs:108`; `pipeline/mod.rs:462,516,529`; `pipeline/runtime_graph.rs:988` - primitive retargeting.
- `cam-rust/cam-burn/src/pipeline/runtime_graph.rs:467-481,1068-1122` - sequential interpreter, only `Init` is a no-op.
- `vendor/cubecl-wgpu/src/compute/stream.rs:854`; `vendor/cubecl-wgpu/src/runtime.rs:359-363` - cubecl batches submits (`tasks_max`, default 32, env-tunable).
- `docs/performance/20261222-hot-path-split-study.md:20,44,87,90,126,221,306` - 290 ops, ~22 ms replay floor, conserved wait, submit batching.
- `cam-rust/onnx-ir-burn-ir/src/lower.rs` (supported nodes: Conv2d, pools, Interpolate, GridSample, reductions, Cat, MaskWhere, Gather/Scatter, ...).
