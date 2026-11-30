# Burn full-pipeline inference engine

## Goal

Make `cam-burn` a real pipeline inference backend, not only a neural controller
wrapped around `CpuEngine`. `BurnEngine` accepts the same `IspBlock` chain as
`MnnEngine`, executes the composed ISP graph with Burn, and returns an
`IspFrame` with pixels and 3A statistics.

## Constraints

- Normal builds stay hermetic: no GPU/network requirement and no `burn-onnx`
  importer in the default feature set.
- Existing MNN/CPU engine behaviour and auto-selection are unchanged.
- Burn is opt-in (`burn_cpu`, plus `burn_vulkan` behind the crate's `vulkan`
  feature). Factories have priority zero.
- Unsupported chains, opsets, warp inputs, and tensor shapes fail explicitly;
  they never fall back to CPU or get mocked out.
- GPL-compatible dependencies only.

## Architecture

The ONNX protobuf remains the intersection format with MNN. `build.rs` composes
the production primitive-mode graph with
`GraphComposer::compose_from_vec_with_mode(..., 21, Some(BlockOpsetMode::Primitive))`,
patches it with `onnx_compat.rs`, imports it with `burn-onnx`, and commits the
generated Rust plus embedded BurnPack weights under `cam-rust/cam-burn/src/generated`.
Default builds only load those committed artifacts with the NdArray backend.

`onnx_compat.rs` performs these root-level ONNX fixes before import:

- `Squeeze.axes` is lifted to a constant tensor input (opset-13 form).
- Stats `Concat` inputs are flattened and cast to F32.
- Comparison outputs are cast from BOOL to F32 before numeric ops consume them.
- Fixed avg-pool modules are patched at generation time to
  `pipeline_support::dynamic_avg_pool`, so one model handles any frame size.
- Graph outputs are reduced to the four-to-six tensors the runtime decodes;
  unused graph inputs (display constants, calibration shape, unused histogram
  edge scalars) are removed so generated `forward()` signatures stay exact.

`BurnPipeline` mirrors MNN's runtime contract:

- It accepts only the canonical primitive LITE, MED, HEAVY, and FUSED chains at
  opset 21. Every block in the chain must emit primitive ONNX ops.
- Block `extra_input_defaults()` seed the tensor map first. Per-frame
  `ProcessParams`, `IspParams`, controller WB/CCM/AE/LSC values, and the Burn
  controller prediction then overwrite them with last-write-wins precedence.
- WB is folded into the fused demosaic+CCM tensor, the primitive demosaic
  columns, or the CCM matrix depending on which sink the graph actually has,
  matching `MnnEngine::set_extra_inputs()`.
- The FUSED head keeps its packed `[1,1,H,W/2]` INT32 graph input for the custom
  `isp.unpack32_blc_normal_cfa` op. The primitive ONNX fallback has no shader to
  split each word into its two u16 lanes, so `BurnPipeline::frame_tensor()`
  feeds `[1,2,H,W/2]` low/high lanes and the generated graph uses the same 2x1
  CFA Conv with `[4,2,2,1]` weights as the other profiles. Both forms produce
  `[1,4,H/2,W/2]` CFA planes; the earlier `[4,1,2,2]`/stride-2 fallback emitted
  `W/4` and silently cropped every fused frame.
- The pre-display RGB tensor is decoded on the host, so `OutputFormat` stays a
  per-frame choice: FloatRgb, FloatBgra, Float16Rgb, Float16Bgra, PackedRgb,
  Bgra, Rgba, Argb, Abgr, Rgb, and Bgr.
- Calibration, channel means, zone stats, tone stats, and coarse histogram are
  decoded into `IspAuxOutput`; the controller is updated after the frame.
- A mapped `output_buffer` is honoured by copying the decoded bytes into it.
  Burn/NdArray cannot write directly into an AHardwareBuffer or caller pointer
  the way MNN's host-pool path can, so this path is explicit rather than
  pretending to be zero-copy.

## Implementation notes

- `cam-rust/cam-burn/src/pipeline.rs` owns chain detection, primitive-opset
  enforcement, input seeding, runtime overrides, Burn execution, stats
  extraction, and output decoding.
- `BurnEngine::build()` stores a `BurnPipeline` and rejects a GDC warp block.
  `process_frame()` predicts rectifier parameters, folds them into
  `ProcessParams` and `IspParams`, runs the Burn pixel graph, and no longer
  delegates pixels to `CpuEngine`.
- Generated input/output order is recorded in
  `cam-rust/cam-burn/src/generated/pipeline_meta.rs` and checked by hermetic
  tests. LITE/MED/HEAVY/FUSED return 4/5/6/6 tensors respectively.
- `build.rs` forces regeneration of each generated `.rs`/`.bpk` pair when
  `onnx-import` is enabled; on AArch64 hosts regeneration needs
  `RUSTFLAGS="-C target-feature=+fullfp16"`.

## Verification

Hermetic coverage lives in `pipeline.rs` and `engine.rs`:

- all four supported primitive profile chains build and process an 8×8 frame;
- every `OutputFormat` decodes directly and through an end-to-end run;
- unsupported chains, custom/MNN opsets, wrong opset versions, warp runtime
  inputs, unsupported element types, and malformed tensor shapes fail
  explicitly;
- generated metadata matches each generated forward contract;
- engine/factory tests still verify opt-in `burn_cpu` selection.

Commands used locally on Termux/AArch64:

```bash
RUSTFLAGS="-C target-feature=+fullfp16" cargo check -p cam-burn
RUSTFLAGS="-C target-feature=+fullfp16" cargo test -p cam-burn --lib --no-fail-fast
RUST_LOG=off RUSTFLAGS="-C target-feature=+fullfp16" cargo check -p cam-burn --features onnx-import
cargo fmt --all -- --check
cargo clippy -p cam-burn --lib -- -D warnings
```

Custom/direct ISP opset emission remains TODO: Burn executes the primitive
ONNX opset first, and the graph must fail explicitly if a chain cannot be
expressed with it.
