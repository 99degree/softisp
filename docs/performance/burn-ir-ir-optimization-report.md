# Burn Engine IR-IR Path Optimization Report

Date: 2026-12-19

## Scope

This report studies the SoftISP Burn engine's **IR-IR runtime graph path** and lists optimization opportunities grounded in the current implementation. It also maps the path to Burn's usual fusion pipeline (`burn-fusion` / `burn-cubecl-fusion` / CubeCL SPIR-V) to clarify what applies here and what does not.

## Current IR-IR Path (as implemented)

### Build / lower (once per graph)

- `cam-burn` composes the ISP block chain to ONNX, lowers it via `onnx-ir` + `onnx-ir-burn-ir` to `burn_ir::GraphIr`, then executes Burn IR. The generated Rust models in `cam-burn/src/generated/` are the maintenance/reference fallback.
  - `cam-burn/src/pipeline/mod.rs`
  - `cam-burn/Cargo.toml` (`default = ["burn-runtime-graph"]`, deps `onnx-ir`, `onnx-ir-burn-ir`, `burn-ir`)
- `RuntimeSession::from_blocks()`:
  - composes ONNX with `cam_isp::contracts::GraphComposer::compose_from_vec_with_mode(..., BlockOpsetMode::Primitive)`;
  - normalizes/prunes ONNX (`crate::onnx_compat::{lift_squeeze_axes, lift_concat_shapes, cast_bool_comparisons, select_graph_outputs}`);
  - parses with `onnx_ir::OnnxGraphBuilder::new().simplify(false).parse_bytes(...)` (simplification disabled because of an onnx-ir 0.22 const-fold broadcast bug noted in code);
  - lowers with `onnx_ir_burn_ir::lower(&graph)`;
  - caches lowered graphs process-wide by normalized-ONNX hash (`LOWERED_CACHE_CAPACITY = 4`);
  - uploads initializers once into device tensors (`from_data` per initializer).
  - `cam-burn/src/pipeline/runtime_graph.rs`

### Execute (per frame)

- `BurnPipeline::run()` prepares runtime inputs (`apply_runtime_inputs`), builds the frame tensor, then dispatches:
  - runtime-graph branch: `PipelineModel::Runtime(program) => program.run(frame, &inputs)?`
  - generated-model branch: explicit per-model `forward(...)` calls.
  - `cam-burn/src/pipeline/exec.rs`
- `RuntimeSession::run()`:
  - creates a fresh `Interpreter` and clones initializer handles (`HashMap<TensorId, Value>`);
  - binds graph inputs: frame is passed as `Value::Int4(frame.clone())`; other inputs are looked up from `Inputs`, converted with `spec_data()` to `TensorData`, then uploaded with `from_data()`;
  - executes every `OperationIr` sequentially with `interpreter.run(op)`;
  - extracts selected outputs into `OutputTensors` + display tensor.
  - `cam-burn/src/pipeline/runtime_graph.rs`
- `Interpreter` dispatches Burn tensor ops directly (`add/sub/mul/div`, reshape/cat/cast/mask_where, clamp/cmp, unary/math, matmul, conv2d/pool/interpolate, relu/sigmoid/softmax, etc.) and stores results by `TensorId`. Last-use handles are moved out on `TensorStatus::ReadWrite`.

### Backend / device

- `BurnBackend::{Cpu,Vulkan,Wgpu}` maps to `Device::ndarray()`, `Device::vulkan(...)`, and Vulkan-pinned wgpu (`engine.rs`).
- `cam-burn` depends on `burn = 0.22.1` (ndarray default; optional wgpu/vulkan features). There is no `burn-fusion` dependency and no explicit `Fusion<B>` backend wrapper in `cam-burn`.

## Relation to Burn's Fusion Pipeline (quoted model)

The quoted Burn path is:

1. `burn-fusion` records ops into a lazy stream/IR (`burn-ir`) and groups fusible ops.
2. `burn-cubecl-fusion` traces a group into one CubeCL IR and autotunes.
3. CubeCL/wgpu compiles the unified IR to one SPIR-V/WGSL kernel.

SoftISP's ir-ir path is different:

- It **does use** `burn-ir` as the runtime graph format and `onnx-ir-burn-ir` as the ONNX->Burn-IR lowerer.
- It **does not use** `burn-fusion` stream recording/`OperationFuser`, and it **does not use** `burn-cubecl-fusion` to compile grouped subgraphs into one fused kernel.
- Instead it executes `burn-ir` ops eagerly, one by one, through a custom interpreter.

Implication: the big "many ops -> one kernel" win described in the quote is not automatic in this path. Kernel fusion only happens insofar as the underlying Burn backend fuses the individual tensor ops issued by the interpreter, and interpreter/readback/upload boundaries can prevent that.

## Optimization Opportunities

### 1. Make backend fusion effective (highest leverage)

Goal: let the backend see a long fusible op stream, closer to the quoted Burn pipeline.

- Confirm the actual runtime backend type is fusion-capable for the wgpu/Vulkan path (Burn 0.22 wgpu stack is commonly fusion-enabled; verify the concrete type/config used by this build).
- Avoid synchronization barriers inside a frame:
  - per-frame `from_data()` uploads for many scalar/tensor inputs;
  - stats/output readbacks (`to_data`/decode), except where intentionally deferred;
  - host-side conversions that force materialization.
- Keep the existing deferred stats path (`stats_rx` / `stats_inflight`, next-frame drain) and prefer the GPU-display / staged GPU-input path (`begin_gpu_input`, `gpu_display`) to reduce host round-trips.

Expected effect: fewer kernel launches, less intermediate memory traffic, better Vulkan/SPIR-V occupancy for elementwise chains.

### 2. Cache per-frame input tensors (avoid rebuild/upload churn)

Current cost:

- `BurnPipeline::run()` clones `Inputs` and calls `apply_runtime_inputs()` every frame.
- `RuntimeSession::run()` rebuilds non-frame inputs every frame via `spec_data()` + `from_data()` (allocates vectors, validates shapes, uploads tensors).
- Many values are constants or change only when controls change (ee kernel, zero/one, clip, sizes, pattern/white-level in stable modes, folded CCM/BLC/tone scalars).

Changes:

- Introduce a per-session/per-pipeline input cache keyed by graph input id/name.
- Upload only dirty runtime controls (exposure, WB/CCM, tone, strength, etc.); keep static/derived-constant tensors resident.
- Reuse the frame input tensor/buffer across frames; prefer staged GPU input (`begin_gpu_input`) over host deinterleave+upload when available.
- Precompute constant tables (`ee_kernel`, clip/zero/one aliases) once, not per frame.

Expected effect: lower CPU overhead, fewer H2D uploads, fewer fusion breaks.

### 3. Compile an execution plan (interpreter overhead)

Current cost:

- `Interpreter` stores handles in `HashMap<TensorId, Value>`.
- Every op does hash lookups, enum dispatch, and occasional clones (`ReadOnly` path).
- Errors format debug op info on demand (fine), but the hot path still does dynamic dispatch per node.

Changes:

- Build a dense execution plan once after lowering:
  - map `TensorId` -> compact slot index (`Vec<Option<Value>>`);
  - precompute last-use/liveness (can reuse `TensorStatus::ReadWrite` plus explicit drop plan);
  - pre-bind initializer slots.
- Reuse interpreter slot storage across frames (clear/live-set reset, not reallocate maps).
- Special-case common hot op/rank combos (float4 elementwise, reshape/cast no-ops) where safe.

Expected effect: lower per-frame CPU dispatch overhead; matters most on small frames or CPU-bound NdArray runs.

### 4. Add a Burn-IR optimization pass (ir-ir specific)

Because this path owns the lowered `burn_ir::GraphIr`, it can optimize before execution:

- constant folding/propagation for scalar/tensor constants;
- dead-code elimination for ops not feeding selected outputs;
- common subexpression elimination;
- identity/cast/reshape cleanup;
- alias/canonicalization and shape simplification.

Constraints:

- Keep correctness-first: validate against existing pipeline tests and golden/checksum-sensitive paths.
- `from_blocks()` disables onnx-ir simplification due to a known const-fold broadcast bug (`Add(grid_x2, grid_y2)` broadcast case). Any custom const-fold pass must include that regression case.
- Prefer provably safe scalar/shape folds first; avoid aggressive numeric rewrites that change rounding.

Expected effect: fewer runtime ops, fewer temporaries, smaller fusion surface needed.

### 5. Reduce readbacks / keep post-processing on device

Current state:

- Stats readback is deferred (good).
- Output decode still materializes frame data for the host path; wgpu has special handling.
- `quantize_on_gpu` is disabled for the WGSL/wgpu path because u8 tensor storage is not valid there (per code comment); Vulkan/SPIR-V path can quantize.

Changes:

- Keep display tensor on GPU end-to-end when the consumer can read it (AHB/wgpu output path).
- Quantize/pack on GPU for backends that support u8 storage to shrink readback bandwidth.
- Avoid per-frame host-side stat reductions when controller can consume GPU-resident summaries.
- Make warm-up/stats draining deterministic without busy sleep where possible.

Expected effect: lower frame latency and less PCIe/shared-memory bandwidth pressure.

### 6. Manual fused kernels for fixed hot subgraphs

When backend auto-fusion is insufficient, use the fact that the ISP graph is fixed-shape and domain-specific:

- Fuse hot elementwise chains (unpack/BLC/WB/CCM/tone/gamma/clamp) into custom CubeCL kernels.
- Fuse stats reductions with preceding tone/output transform where numerically safe.
- For ir-ir execution, optionally compile selected subgraphs into one traced CubeCL kernel (closest analogue to the quoted burn-cubecl-fusion stage) instead of node-by-node interpreter dispatch.

Constraint: custom kernels raise maintenance cost; keep the ir-ir interpreter as the correctness/reference path and gate fused kernels behind tests/features.

## Suggested Implementation Order

1. **Input caching + dirty uploads** (low risk, immediate CPU/upload win).
2. **Dense execution plan / slot reuse** (low semantic risk, CPU overhead win).
3. **Fusion barrier audit** (measure sync points, confirm fusion-capable backend).
4. **IR cleanup passes** (constant fold/DCE/CSE) with regression tests.
5. **GPU-side quantize/pack and fewer readbacks** for supported backends.
6. **Custom fused CubeCL kernels** for remaining hotspots.

## Validation Notes

- Preserve pixel correctness: compare against the generated-model fallback / existing CPU reference path.
- Add/keep tests for the onnx-ir const-fold broadcast case mentioned in `RuntimeSession::from_blocks()`.
- Measure per-frame phases already exposed by `BurnPipeline` (`prep/forward/decode/stats`) before/after each change.
- When touching runtime-graph behavior, verify with focused cam-burn tests first (`cargo test -p cam-burn --lib` as applicable for the selected features/environment), then follow the repo's normal scoped verification rules.