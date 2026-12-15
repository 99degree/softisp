# cam-burn: runtime graph instead of build-time codegen

Status: plan, 2026-12-14. Companion to
[`BURN_FRAMEWORK.md`](BURN_FRAMEWORK.md) and
[`REPO_MODULARIZATION_PLAN.md`](REPO_MODULARIZATION_PLAN.md).

## 1. Goal

Today the Burn pipeline graph is turned into Rust **at build time**:
`cam-burn/build.rs` composes an ONNX graph from the ISP block chain
(`GraphComposer`), runs `burn-onnx::ModelGen`, patches the generated source, and
commits `src/generated/pipeline_*.rs` plus `pipeline_*.bpk` weights. At startup
`Model::from_embedded(device)` loads the weights from `include_bytes!` data.

The target is to move that graph construction to **runtime**:

1. at launch, compose the ONNX graph for the requested profile (pure Rust,
   already possible through `cam_isp::pipeline::GraphComposer`);
2. lower it to a small serialized IR the Burn/CubeCL executor understands;
3. write `[manifest][weights]` into a **memfd** created at launch;
4. pass that memfd to `build()`, which maps it read-only and executes the IR
   with Burn tensor ops on CubeCL.

The graph code stops being compiled into `libsoftisp.so`; only the IR parser,
the op executor and the weight loader stay.

## 2. What "a form CubeCL accepts" means

CubeCL is a **JIT kernel compiler**: Burn ops dispatch to CubeCL, which compiles
each kernel on first use. There is no upstream format for a precompiled
CubeCL kernel binary, so a fully AOT GPU binary is out of scope until CubeCL
grows a persistent compilation cache. What can be AOT is everything above the
kernel:

- the graph topology (op sequence, tensor shapes, dtypes, bindings);
- the constant/weight tensors;
- the input/output contract (names, ranks, order) that `BurnPipeline` feeds.

The artifact therefore holds a **serialized program**, and CubeCL still
compiles each distinct kernel shape on first dispatch exactly as it does now.
This plan removes the build-time Rust codegen and the static `include_bytes!`
weights, not CubeCL's kernel JIT.

## 3. Artifact format

One memfd, little-endian, read-only after sealing:

```
offset 0   magic "SBGM" (u32) | version (u16) | flags (u16)
offset 8   manifest_len (u32) | weights_len (u32)
offset 16  manifest (flatbuffer or hand-rolled TLV), padded to 64 B
           - pipeline kind / profile
           - inputs:  [(name, dtype, rank, dims)]
           - outputs: [(name, dtype, rank, dims)]
           - ops:     [(opcode, inputs, outputs, attrs)]
           - weights: [(name, offset, len, dtype, dims)]
offset N   weights, each blob 256 B aligned (BurnPack/WGSL alignment)
```

Rules:

- All offsets are relative to the mapping start and bounds-checked against
  `manifest_len + weights_len` before use; a truncated or hostile fd must fail
  with `IspError::Config`, never panic or read out of bounds.
- Version mismatch falls back to the generated model (when compiled in) or
  fails loudly at startup.
- Weights are immutable: the memfd is sealed with `F_SEAL_SHRINK | F_SEAL_GROW |
  F_SEAL_WRITE` (and `F_SEAL_SEAL` once the producer is done) before it is
  handed to `build()`.
- A CRC32 per section is cheap and catches a partially written artifact.

## 4. memfd lifecycle

```
anw startup
  └─ runtime flag `burn_runtime_graph` on?
       ├─ compose ONNX from the block chain (GraphComposer)
       ├─ lower ONNX → IR (phase 3) and pack initializers
       ├─ memfd_create("softisp-burn-model", MFD_CLOEXEC | MFD_ALLOW_SEALING)
       ├─ write manifest + weights, ftruncate to final size
       ├─ seal (SHRINK | GROW | WRITE)
       └─ cam_burn::model_source::install(fd, len)        // process-wide OnceLock
BurnEngine::build()
  └─ ModelSource::Memfd → mmap(PROT_READ, MAP_PRIVATE) and keep both the fd and
     the mapping alive for the engine's lifetime
```

- The mapping must outlive every `TensorData` that borrows from it. Keep
  `Mmap` in `BurnPipeline` next to the weights.
- fd passing is optional: the shim and `libsoftisp.so` share one process, so a
  process-wide `OnceLock` is enough. The fd-based API still allows a future
  separate model server or a test harness to hand the artifact over.
- On non-Android/Linux hosts, fall back to a plain `Vec<u8>`/`&'static [u8]`
  `ModelSource` so unit tests run everywhere.
- Failure at any step logs and falls back to the embedded generated model when
  the `burn-generated-fallback` feature is on.

## 5. Runtime Rust codegen vs. IR dispatch

The alternative to a serialized IR is to generate Rust source at launch,
compile it in memory, and run it exactly like the committed generated code.
It is not practical in this APK for three reasons:

1. **No Rust compiler on the device.** `rustc` is not shipped in the APK, and
   embedding one (or a Rust-aware JIT) is far larger than the ISP itself.
   `cranelift`/LLVM can emit machine code, but neither knows Rust's type system,
   so the generated source would still have to be Rust-typed before lowering.
2. **Burn's internal IR is not a stable API.** The fusion IR is private and
   changes with the Burn version. The committed generated code does not wire
   into it either: it calls the public tensor API and lets the backend fuse.
3. **The artifact stops being data.** A code string compiled at launch cannot
   be validated with the bounds checks in §3, and a JIT bug becomes a crash in
   the camera process instead of a rejected artifact.

The recommended middle ground keeps the user's goal (no build-time codegen)
without a compiler on the device: an **op table**. The launch-time "compiler"
lowers ONNX to IR nodes and resolves each node to a precompiled, monomorphized
Rust function (`conv::<4>`, `add::<4>`, …) selected by opcode, dtype and rank.
The executor then walks a `Vec<OpFn>` with a small tensor arena. The hot path is
an indirect call per op, the same code the generated model would have called,
and no source is compiled at runtime.

If a Rust JIT ever becomes available (or the graph is shipped to a build
server), the op table is the seam where generated code can replace the
indirect call. That stays a research option, not a phase in this plan.

**Decision (2026-12-14): do not touch Burn's internal IR.** The runtime
program is our own small IR with an op table. If that turns out to be too
much, R1–R3 stand on their own: the launch-time memfd artifact and the weight
loader still remove the static `include_bytes!` weights and give `build()` a
runtime model source, while the graph keeps running through the committed
generated code.

## 6. What burn-onnx can and cannot contribute

`burn-onnx::ModelGen` is a **code generator**: its output is Rust source plus a
BurnPack weight file, not a runtime object. Feeding it to `build()` directly
would mean compiling Rust on the device (§5), so the plan reuses only its front
half:

- ONNX parsing, type/shape inference and the graph normalization that the
  `onnx_compat.rs` patches currently apply to the generated source
  (`squeeze` axes, `concat` shape hints, bool `and`, clamp parens, dynamic
  pools);
- the BurnPack weight encoding, which is already a memfd-friendly blob and can
  stay the weight section of the artifact.

The runtime path therefore takes the **normalized ONNX graph plus its
initializers** as input. `build()` receives that data (through the
`ModelSource` in §8), lowers it to our own IR and runs it. burn-onnx stays a
build-time tool for the reference models; it is not a runtime dependency.

## 7. Runtime IR and executor

The ISP graphs only need a small op set (inventory from the four committed
models: elementwise, matmul/conv, pooling, reshape/transpose/slice, concat,
cast, comparisons). The executor:

```rust
enum Value {
    F32(Tensor<4>), F32x1(Tensor<1>), // ranks needed by the graphs
    I32(Tensor<4>), Bool(Tensor<4>),
}
struct Program { ops: Vec<Op>, constants: HashMap<TensorId, Value> }
```

- One `match` arm per opcode; an unknown opcode is rejected when the artifact
  is loaded, with the op name and node index in the error.
- Shape inference happens while lowering, so the executor can assert ranks and
  sizes once and then run untyped-ish dispatch.
- The ONNX quirks the build-time path patches (`squeeze` axes, `concat` shape
  hints, bool `and`, clamp parens, dynamic pools) become normal IR lowering
  rules instead of source rewrites.
- Ops that Burn cannot express generically stay as small custom closures, not
  as codegen.

## 8. Integration with `build()`

`IspEngine::build` keeps its signature (AGENTS §8: the engine boundary is a
trait object). The model source is process-level input, like the existing
`ahb_input` switches:

```rust
// cam-burn/src/model_source.rs
pub enum ModelSource { Embedded, Bytes(&'static [u8]), Memfd { fd: RawFd, len: usize } }
pub fn install(source: ModelSource);          // OnceLock, called by anw before build()
```

`BurnPipeline::new` resolves `model_source()`:

- `Embedded` → today's `Model::from_embedded` (generated path);
- `Bytes` / `Memfd` → parse the artifact and construct the runtime program.

This avoids touching the `IspEngine` trait and keeps the CPU/MNN/direct engines
unaffected.

## 9. Phases and tasks

Each phase is independently shippable and byte-comparable against the
generated path.

| id | phase | task | gate |
|---|---|---|---|
| R1 ✅ | plumbing | `model_source.rs`: `ModelSource`, once-installed global, memfd helper (`memfd_create`, seal, mmap). No graph change yet. | unit tests on host (bytes path), Android smoke |
| R2 ✅ | plumbing | `BurnPipeline::new` loads its BurnPack from the installed source (`BurnpackStore::from_bytes` over an mmap) instead of `from_static`; the embedded source stays the default. The launch-time producer (writing the `.bpk` into the memfd) is R3. | identical output for all 4 profiles |
| R3 | container | Manifest writer/parser with bounds checks, version, CRC. Weights section holds the BurnPack payload for now. | fuzz a truncated/oversized manifest |
| R4 (optional) | IR | ONNX → IR lowering for the op set of `pipeline_lite`; op-table executor for that subset. Feature-gated `burn-runtime-graph`. Skipped if R1–R3 already satisfy the runtime-artifact goal. | `pipeline_lite` output matches the generated model |
| R5 | IR | Extend to `med`, `heavy`, `fused`, including the stats outputs and orientation replay. | all 4 profiles match |
| R6 | perf | Interpreter overhead measurement (host ns/op, frame time wgpu vs generated). Optimize the dispatch (pre-resolved op table, arena of tensors). | within noise of the generated path |
| R7 | switch | Default `burn_runtime_graph=1` when the artifact validates; keep the generated models behind a fallback feature for one release. | on-device shim cycle |
| R8 | cleanup | Delete the patched generated sources and the build-time `ModelGen` dependency when the fallback is removed. | CI |

Suggested first step: R1+R2, because they prove the memfd → `build()` →
Burnpack path with zero graph risk and give the artifact container its first
real consumer.

## 10. Risks and open questions

- **Rank erasure.** Burn tensors carry their rank in the type. The IR keeps a
  `Value` enum over the ranks the graphs actually use; a new op with a new rank
  means a new arm, which is the price of a dynamic graph.
- **Performance.** Interpreter overhead is host-side per op; the ISP graphs
  are small and GPU-bound, but measure before switching the default (R6).
- **Weight lifetime.** `TensorData` may borrow the mmap; the mapping must live
  as long as the model. Keep it in `BurnPipeline`, never in a local.
- **Sealing vs. late writes.** Seal only after the producer is done; a test
  that writes after sealing must fail cleanly.
- **SELinux / fd passing.** Same-process use avoids `SCM_RIGHTS` entirely; a
  cross-process model server would need the receiving process to be allowed to
  map the fd.
- **Fallback debt.** Keeping both paths doubles the test matrix; set a removal
  date for the generated path when R7 lands.
- **CubeCL cache.** If CubeCL later exposes a persistent kernel cache, the
  artifact can grow a third section; the manifest version field leaves room.
- **TODO: persistent GPU pipeline cache.** CubeCL is a JIT compiler, so kernels
  are always compiled at runtime. wgpu 30 does expose `PipelineCache`
  (`Device::create_pipeline_cache`, `get_data`, and the `cache` field on compute
  pipelines), which persists the driver's compiled binaries across launches -
  the only real AOT lever for GPU code. cubecl-wgpu 0.11.4 does not use it, but
  `cubecl-wgpu` is already vendored for the AHB patch, so wiring it is a local
  change. Until then the achievable win is a startup warm-up
  (`SOFTISP_BURN_WARM_UP`), which moves the first-frame JIT into engine build.
  Full analysis: [`docs/isp/20261215-burn-cubecl-jit-memory-aot-analysis.md`](../isp/20261215-burn-cubecl-jit-memory-aot-analysis.md).
