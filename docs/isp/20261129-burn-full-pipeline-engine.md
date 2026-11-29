# Burn full-pipeline inference engine

## Goal

Make `cam-burn` a real pipeline inference backend, not only a neural controller
wrapped around `CpuEngine`. The engine must accept the same `IspBlock` chain as
`MnnEngine`, execute the composed ISP graph with Burn, and return an `IspFrame`.

## Current state

- `BurnEngine` implements `IspEngine` and is selectable as `burn_cpu`, but
  `build()` consumes the block chain via `CpuEngine::build()` and `process()`
  delegates pixel work to `CpuEngine::process()` after Burn predicts controller
  parameters.
- `MnnEngine` is the only engine that compiles and executes the full ONNX ISP
  graph. It uses `GraphComposer::compose_from_vec()`, converts ONNX to MNN, and
  feeds per-frame runtime tensors through `set_extra_inputs()`.
- Only the 267→20 rectifier controller model is currently imported with
  `burn-onnx`; the full ISP graph is not imported or executed by Burn.

## Constraints

- Normal builds must stay hermetic: no GPU/network requirement and no
  `burn-onnx`/Flex in the default feature set.
- Existing MNN/CPU engine behaviour and auto-selection must not change.
- User work elsewhere in the tree is concurrent and must remain untouched.
- GPL-compatible dependencies only.

## Plan

1. Inspect `GraphComposer` output and the ONNX protobuf helper types.
2. Choose between build-time `burn-onnx` codegen and a small runtime Burn ONNX
   executor for primitive-mode graphs.
3. Implement the executor with explicit support boundaries; do not silently
   mock unsupported operators.
4. Feed block defaults plus per-frame overrides from `ProcessParams`,
   `IspParams`, and the controller.
5. Decode graph outputs into every supported `OutputFormat`.
6. Add hermetic end-to-end tests using a small primitive-mode block chain.
7. Wire the engine as an opt-in `burn_cpu` pipeline backend and document the
   supported operator/profile scope.

## Findings

Investigation is in progress; this file will be updated as the graph format and
operator coverage are confirmed.
