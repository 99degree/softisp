# Display tail extent + post-CCM downscale relax (2026-12-25)

Follow-up to A3a (`8d0a7b2d`, "run the display tail at the preview extent").
A3a landed the tail-downscale *plumbing* (the block, `detect_kind` tolerance,
inputs-from-the-actual-chain), but two things kept the display from actually
running at the tail extent, and this batch fixes both.

## 0. Terminology (load-bearing)

The **display block is the tail** — the last block of the main chain, whose
output is the presented artifact. `AdaptiveDownscaleBlock` is *not* the tail;
it is the RGB downscale **stage** that sets the extent the tail (the cosmetic
run ending at `DisplayBlock`) runs at. `DisplayBlock` does stride/padding only,
never downscale — it passes its input extent through, so the displayed extent is
whatever the downscale stage produces.

## 1. Symptom

`cam-burn` `fused_tail_downscale_runs_the_display_at_the_tail_extent` (A3a)
failed: the decoded display was `32x24` (the demosaic RGB extent) instead of
`16x12` (the tail extent). The chain *constructs* the display at the tail
extent (`chain.rs`: `push_core_stages` returns the tail geometry and feeds it to
`push_display`/`ensure_display_last`), so the bug was at runtime, not in the
chain.

A second, related symptom: `post_ccm_downscale`'s exact-integer-gcd rule left
the RGB tail at demosaic size for most real frames. Rotation makes the input and
output resolutions differ, and a 2592x1940 sensor's 1296x970 RGB shares only the
factor 2 with a 1920 cap, so frames that did not divide exactly stayed full-size.

## 2. Root cause — the Resize extent

onnx-ir 0.22's Resize `infer_types` is `same_as_input`
(`onnx-ir-0.22.0/src/node/resize.rs`: `node.outputs[0].ty =
node.inputs[0].ty.clone()`). The inferred output static shape is therefore the
**input's** shape, never the resized extent. The Burn lowerer
(`onnx-ir-burn-ir/src/lower.rs::resize`) trusted `output.ty.static_shape_known()`
and built its `Interpolate` to that shape — so every real downscale compiled to
an **identity**: a 32x24 input "resized" by 0.5 produced 32x24, and the display
tail ran at the demosaic extent.

This hit both tail blocks equally: `AdaptiveDownscaleBlock` (scales-only
Resize) and `RgbDownscaleBlock` (sizes-based Resize) — both went through the
same `same_as_input`-shaped output.

## 3. Fix

### 3.1 Resize extent from the operands (`onnx-ir-burn-ir/src/lower.rs`)

Derive the output extent from the ONNX operands instead of the inferred shape:

1. `sizes` present (`ResizeSizes::Static`, the spatial `[H, W]` pair) → use it
   (ONNX precedence).
2. else `scales` present (`ResizeScales::Static`, spatial) → `floor(scale *
   input)` per axis, with the input extent read from the inferred shape (which
   `same_as_input` guarantees equals the input's). This is exactly MNN's Interp
   shape arithmetic and what `AdaptiveDownscaleBlock::out_dims` declares, so the
   Burn output matches the tail geometry the chain was built at.
3. else (runtime scales/sizes, or neither) → fall back to the inferred shape.

`8fde808d`. A3a now passes; `RgbDownscaleBlock`'s identity bug is fixed too.

### 3.2 Aspect-fit downscale (`cam-engine-common/src/geometry.rs`)

`post_ccm_downscale` drops the exact-integer-gcd divisor rule and aspect-fits
the longest edge to the cap at any ratio (the mildest downscale that fits),
still `(0, 0)` when it already fits. This is MNN-safe because the tail now runs
`AdaptiveDownscaleBlock`, whose `out_dims` reproduces MNN's
`floor(scale * input)` Resize arithmetic and declares *that* extent — the exact
path the old rule was a crutch for.

### 3.3 Universal `AdaptiveDownscaleBlock` (`cam-isp/src/profile/chain/core.rs`)

`AdaptiveDownscaleBlock` is the tail block for every **real** post-CCM
downscale: fused opset → one `isp.downscale` dispatch (the shader is fit +
letterbox and understands neither `crop` nor an EIS margin, so those keep the
primitive form via `fused()`); primitive → `crop` / EIS margin / codec align +
MNN-safe `out_dims`. It subsumes the old `RgbDownscaleBlock` split.

**Exception — LITE's identity working-size declaration stays `RgbDownscaleBlock`.**
LITE declares its RGB working size with a scale-1.0 stage whose *declared*
`Resize` + `sizes` graph input (`rgb_downscale_block_sizes`) is the committed
LITE model's input contract. `AdaptiveDownscaleBlock`'s scales-initializer form
declares no such input, so the identity stage keeps the `RgbDownscaleBlock`
primitive form. (A scale-1.0 `AdaptiveDownscaleBlock` would also emit no Resize
node at all — it would declare an output tensor nothing produces.)

`AdaptiveDownscaleBlock` also gains `BlockKind::Downscale` (it had none; the
DirectVulkan plan classifier now classifies it instead of dropping it into the
"no direct form" bucket).

### 3.4 Stale generated-input tolerance (`cam-burn/src/pipeline/spec.rs`)

`Inputs::from_blocks` validates the kind's declared inputs (from the committed
model metadata) against what the primitive block chain declares. The universal
block no longer declares `rgb_downscale_block_sizes` for a LITE chain carrying a
real tail downscale, so that metadata entry goes stale. The IR-IR graph is
composed from the chain and validated at run time against its *real* input list,
so a stale entry is simply not consumed there — now a warning on the runtime
graph, while the generated-model path (whose forward really asks for it) keeps
the hard error pointing at `onnx-import` regeneration.

`c27a3c24` (with 3.2/3.3 and the anw test updates).

## 4. Findings

- **C5 `build_from` keeps these changes on the executed path.** C5 S1-S4
  (`1e6ff031` et al.) refactored engine chain construction onto a
  `ChainRequest` descriptor, but `cam-burn`'s `build_from`
  (`engine.rs:1351`) still calls `req.profile.build_blocks(...)` — the same
  `build_blocks` → `push_core_stages` path the universal block lives in. The
  refactor changed how the *request* flows, not chain construction. Verified by
  re-running the gates after rebasing onto C5: cam-burn 120/5 with A3a passing,
  cam-isp 1053/0, cam-engine-common 97/0, anw 123/0.
- **The generated models are stale and are the remaining parity blocker.**
  `runtime_graph_matches_the_generated_models{,_at_frame_size}` fail because the
  committed `pipeline_*` models export the stats-branch tap (`aux_hook_out/out`)
  as the display slot, while the runtime graph substitutes the `PackedRgb`
  int32 word producer. Regeneration under `onnx-import` (ROADMAP 2026-12-17
  entry) or a re-scope of the parity contract is the fix; not addressed here.
- **Rotate needs a `Gather` lowering that does not exist.**
  `runtime_graph_with_the_app_chain_is_not_blank` fails with "unsupported ONNX
  operator `Gather`": onnx-ir-burn-ir lowers no indexing op and burn-ir
  `OperationIr` has no `Gather` variant, so the app chain's rotate (which flips
  via Gather) cannot lower. Separate pending work.
- **`processes_every_{output_format,supported_profile}` are a test-helper
  mismatch, not a pipeline bug.** They build the canonical chain at 64x64
  (`canonical_blocks`) but run an 8x8 frame and assert the 8x8-derived extent
  (4x4 / 192 bytes); the 64x64-baked graph outputs 32x32 / 12288 bytes. Predate
  this batch and are untouched by it.

## 5. Follow-ups (recorded in `docs/overview/ROADMAP.md`)

1. Regenerate (or re-scope) the committed Burn models so the parity tests
   compare like-for-like display slots. Dependency: none; unblocks the 2 parity
   reds.
2. Lower `Gather` (rotate flip) in onnx-ir-burn-ir / burn-ir. Dependency: none;
   unblocks the app-chain rotate runtime graph.
3. Reconcile the `processes_every_*` test helper (build at the test's sensor
   size, or assert the canonical extent). Dependency: none.
4. LITE + real tail downscale on the *generated-model* path still needs the
   committed LITE model regenerated (its `rgb_downscale_block_sizes` input); the
   runtime-graph path tolerates the stale entry (3.4). Dependency: (1).