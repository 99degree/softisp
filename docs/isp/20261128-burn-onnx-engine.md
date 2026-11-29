# Burn ONNX engine integration

## Symptom

Adding `burn-onnx` 0.22 as a normal build dependency failed on the Termux/Android host while compiling `gemm-f16`: the inline assembly used by the Flex backend requires the AArch64 `fullfp16` target feature, which the host toolchain does not enable by default.

## Reproduction

```bash
cargo check -p cam-burn
```

Failed with repeated `error: instruction requires: fullfp16` from
`gemm-common-0.19.0/src/simd.rs`.

## Root cause

`burn-onnx` enables `burn/flex` for its ONNX importer. Burn Flex pulls in
`gemm` with its `f16` feature, whose AArch64 SIMD kernels are gated on
`fullfp16`. The runtime engine itself only needs a portable CPU backend, so
forcing Flex into every `cam-burn` build is unnecessary.

## Fix

- Keep `burn-onnx` as an optional build dependency behind the `onnx-import`
  feature. That feature regenerates the committed Burn model source and its
  embedded BurnPack weights from
  `isp-rectifier/models/fusedispcontroller_light.onnx`.
- Use the `burn/ndarray` backend at runtime. It has no `gemm-f16` dependency and
  builds hermetically on the device CPU.
- The generated model is committed under `cam-rust/cam-burn/src/generated`, so
  default builds and tests do not compile the ONNX importer.

Regeneration is explicit:

```bash
RUSTFLAGS="-C target-feature=+fullfp16" \
  cargo check -p cam-burn --features onnx-import
```

The `RUSTFLAGS` entry is only needed for the importer toolchain on hosts whose
default target features omit `fullfp16`; it is not required for normal builds.

## Findings

- `burn-onnx` is the official Burn crate for importing ONNX models and is
  licensed `MIT OR Apache-2.0`, compatible with GPL-3.0-or-later.
- The existing rectifier ONNX model has a single 267-element input. The Burn
  importer generates a typed `Module` with a `forward` method and embedded
  weights when `LoadStrategy::Embedded` is selected.
- The Burn engine uses the generated rectifier network for neural parameter
  prediction and the existing CPU ISP blocks for frame processing. This is an
  additive engine behind `IspEngine`; MNN remains the default image-pipeline
  backend.
