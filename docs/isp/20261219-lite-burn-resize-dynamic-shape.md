# LITE burn runtime graph: `resize1_out1` DynamicShape (root-cause analysis)

## Symptom
`cargo test -p cam-burn --lib runtime_graph_matches_the_generated_models` (Lite+Med parity) fails on branch
`agent-lite-packed-flip` (HEAD 8ac731b0), passes on master be2793c0. FUSED parity passes. Failure is at
runtime session construction, before any value comparison:

```
runtime session: Config("runtime graph: argument `resize1_out1` (Tensor(TensorType { dtype: F32,
rank: 4, static_shape: Some([None, Some(3), None, None]) })) has no static shape")
```

## Root cause
`onnx-ir-burn-ir/src/lower.rs:955-993` (Resize lowering): the Resize output shape is dynamic
`static_shape_known()` = None AND `config.sizes` is not `ResizeSizes::Static`, so it raises
`LowerError::DynamicShape` (error.rs:32).

`config.sizes` is `Runtime` because onnx-ir's `extract_sizes_input` (registry
`onnx-ir-0.22.0/src/node/resize.rs:261-287`) returns `Static` only when the sizes input argument
has `value()` (an initializer / lifted constant). A pure graph input → `Runtime`.

The `sizes` tensor is RgbDownscaleBlock's Resize 4th input. `cam-rust/cam-isp/src/blocks/rgb_downscale.rs`
emits the Resize in Primitive mode with inputs `[input_source, roi, scales, sizes]` (lines 161-170).
`roi` and `scales` are emitted as *initializers* (`initializers()`, lines 173-185) precisely because
MNN reads their contents during shape inference. But `sizes` is emitted ONLY as a graph *input*
(`extra_inputs()`, line 193) and its default (`extra_input_defaults()`, lines 204-208, `[1,3,target_h,target_w]`)
is never baked into the ONNX as an initializer. So onnx-ir sees `sizes` as a runtime graph input
without data → `value() == None` → `ResizeSizes::Runtime` → DynamicShape.

The resize output is `[None,3,None,None]` (C=3 resolved from the CCM conv's 3 output channels via
iterative type inference; N/H/W stay symbolic because GraphComposer declares all intermediate
tensors as `[N,C,H,W]` dim params, compose.rs:204-213). `same_as_input` (processor.rs:685) propagates
that to the Resize output. This matches the reported error exactly.

## Why it only fails on the branch (the unresolved paradox)
`GraphComposer`, `RgbDownscaleBlock`, `runtime_graph.rs` (`compose_from_vec_with_mode(..., Primitive)`),
`simplify(false)`, and onnx-ir 0.22.0 are byte-identical master→branch (verified via git diff; only
`cam-rust/cam-isp/src/profile/mod.rs` changed: LITE `use_gpu_split_head` false→true, plus docs/tests).
The Resize emission itself is unchanged, so on static analysis both master and branch should present
the same Runtime `sizes` + dynamic output. The branch fails; master passes. The head flip
(RawInputPacked+Unpack+Normalize+CfaPacked → NormalizeBlcUnpack32Cfa gpu_split) must change onnx-ir's
shape-inference outcome for this Resize in a way static reading cannot reproduce (e.g. whether the
Resize output resolves fully static on master). The onnx-ir Resize mechanism
(sizes Runtime + dynamic output → DynamicShape) is unambiguous and is exactly the reported error.

## Ranked hypotheses (if root cause not fully pinned)
1. H1 (composer/emission): `sizes` must be an initializer (static) when a default exists, like
   `roi`/`scales`. `extract_sizes_input` needs `value()`. — BEST EVIDENCE, directly addresses
   lower.rs:980.
2. H4 (shape inference through head): head flip changes whether Resize output resolves static.
3. H2 (select_graph_outputs pruning): pruning to the 4 LITE outputs alters operand resolution.
4. H3 (wrong node): `resize1_out1` is not RgbDownscale's. — REFUTED: RgbDownscale's frame output is
   `RgbDownscaleBlock/frame`; `resize1_out1` is onnx-ir's auto-renamed `{nodetype}{N}_out{M}`
   (node_conversion.rs:376, argument.rs:25-27), and RgbDownscale's Resize is the only Resize in the
   LITE chain → it is `resize1_out1`.
5. H5 (onnx-ir sizes parsing): `extract_sizes_input` requires `value()`; graph input → Runtime.
   Confirmed mechanism, but not the *branch-specific* trigger.

## Fix
`cam-rust/cam-isp/src/blocks/rgb_downscale.rs::initializers()`: emit `sizes` as an INT64
initializer `[1, 3, target_h, target_w]` (same value as `extra_input_defaults`), alongside `roi`
and `scales`. onnx-ir then registers `sizes` in `node_output_map` (graph_state.rs:168), skips the
duplicate graph input (graph_state.rs:211), and the Resize's sizes input resolves to a `Constant`
whose `value()` returns data (argument.rs:369-415) → `ResizeSizes::Static` → lower.rs:977-993 uses
`[target_h, target_w]` → output static → no DynamicShape.

## Byte-identity rationale
- MED/HEAVY/FUSED: `RgbDownscaleBlock` Primitive Resize only exists in LITE's chain
  (`declare_working_size() == label == "LITE"`, profile/mod.rs:1006-1008; `post_ccm_downscale == (0,0)`).
  Other profiles use `post_ccm_downscale`/AdaptiveDownscale. So no change to MED/HEAVY/FUSED.
- MNN/tract: the `sizes` value `[1,3,target_h,target_w]` is identical whether supplied as a
  graph-input default or baked as an initializer; keeping `extra_inputs()` unchanged leaves the
  MNN graph-input/default path untouched. Output unchanged → byte-identical.
- `lower.rs` is NOT touched (no invented shapes; it already handles Static sizes correctly).

## Assumptions (central verification must confirm)
- `runtime_graph_matches_the_generated_models` (Lite+Med) passes.
- Full cam-burn suite, cam-isp suite, and the golden canary (cam-tract checksum
  `0x29d5e7f9d85ff925`) are unchanged.
- `cargo fmt --all -- --check` and clippy `-D warnings` clean on `cam-isp` and `onnx-ir-burn-ir`.
- MNN/tract LITE output unchanged (values identical; ONNX bytes gain one initializer).
- The branch-specific master-passing paradox is not explained by this change; if the fix does not
  resolve the test, the trigger is in onnx-ir shape inference (H4) and needs a live run.
