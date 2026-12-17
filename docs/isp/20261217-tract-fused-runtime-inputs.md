# FUSED planning under tract: runtime-only graph inputs (2026-12-17)

## Symptom

`cargo test -p cam-tract fused_profile_plans_with_tract` failed in
`TractEngine::build` with:

```
tract: no value for graph input 'vignetting_lsc/gain_map'
```

The LITE profile planned and ran; the FUSED tests were `#[ignore]`d.

## Root cause

`VignettingBlock` declares its gain map in `IspBlock::extra_inputs()` as a
runtime graph input (`[1, channels, h, w]` f32) and deliberately returns no
`extra_input_defaults()`. A default at pipeline resolution is megabytes and
the value is tuned per frame, so the engines bind it at run time instead:

- MNN resizes and fills the tensor from the controller's LSC strength before
  `resizeSession` (`mnnengine/staged.rs::write_vignetting_gain`);
- Burn binds it from `RuntimeContext::lsc_strength` in
  `cam-burn/src/pipeline/runtime.rs`.

`TractEngine::build` only kept plan inputs that had a block default and
rejected every other one. That rule was correct when it was written
(`saturation/scale` was the first such input), but it treats "no default" as
"unbindable". The ONNX graph already carries the input's concrete shape in its
value info, so tract needs no default to plan; it only needs a value per frame.

## Fix

`cam-rust/cam-tract/src/engine.rs`:

- A plan input with no block default that is recognized as a gain map
  (`.../gain_map`, f32, `[1, C, H, W]`) becomes a runtime-bound `Param` instead
  of a build error. Any other defaultless input still fails the build with a
  clearer message.
- `infer()` reads the controller's LSC strength (same lock order note: the
  controller lock is taken before the runtime lock) and builds the map with
  `VignettingBlock::gain_map_channels`, exactly the model MNN and Burn use.
  At `<= 0.001` it is the identity map (all ones), matching their threshold.
- The map is cached in the `Param` keyed by strength, so a repeated strength
  (including the neutral 0.0) does not rebuild tens of megabytes per frame.
- No constant is baked into the graph or the plan: the ONNX emitted for the
  other engines is untouched.

## Tests

- `fused_profile_plans_with_tract` is enabled.
- `fused_profile_processes_a_frame` stays `#[ignore]`d: FUSED had never been
  run before, and this session could not run the build (the main checkout owns
  the shared target directory). Its reason now states that.
- New unit tests: gain map identity at strength 0, radial boost at a corner
  with identical planes, gain-map input recognition, saturation binding
  including the `[0, 2]` clamp, and a planar RGB gradient decoding to more
  than one packed word with a varying red byte (the constant-green class).

## Not verified here

`cargo build/test -p cam-tract` was not run in this worktree. The change is
format-checked (`rustfmt --check`) and reasoned through against the tract
0.23 fact checks (a plan input's ONNX value info fixes its rank and dims, so
the runtime tensor must keep the declared `[1, C, H, W]` shape).
