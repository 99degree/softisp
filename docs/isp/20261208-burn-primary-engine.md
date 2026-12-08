# Burn as the primary inference engine (2026-12-08)

## Goal

Make the Burn path the engine the camera app actually runs, doing the job MNN
does today, and keep the whole ISP graph on the standard ONNX primitive opset
rather than MNN's fused `isp.*` ops.

## Starting state

`cam-burn` on master could execute primitive LITE/MED/HEAVY/FUSED graphs, but:

- `softisp-anw` defaulted to the `mnn` feature; `burn` was opt-in.
- Burn factories registered with `priority() == 0`, so `select_engine()` could
  never return Burn even when the factories were registered.
- `BurnPipeline::new` rejected the chain the app actually builds. The app's
  FUSED profile is constructed with `opset_mode = 2` (MnnIspMin) and
  `FuseStages::ALL`, so fused `isp.*` blocks failed the primitive guard.
- A nonzero sensor orientation inserts `RotateBlock` into the app chain. The
  committed Burn models are generated from rotate-free canonical chains, so
  chain detection failed with "only supports the LITE, MED, HEAVY and FUSED
  primitive profile chains".

A probe that built the app-shaped FUSED chain reproduced both failures:
`rotate_mode 0` failed the primitive guard, `rotate_mode 1` failed chain
detection.

## Changes

- `cam-burn::engine`:
  - `BurnEngine::build` retargets the head and every aux block with
    `set_opset_mode(Primitive)` before constructing `BurnPipeline`, exactly as
    `cam-burn/build.rs` does when generating the committed models.
  - `BurnPriority = 100` for the instance and both factories (above MNN's 99
    and CPU's 70), so a Burn-enabled build auto-selects Burn. Registration is
    still feature-gated, so MNN-only builds are unchanged.
- `cam-isp::pipeline::IspBlock` gained `rotate_mode()` (default `None`);
  `RotateBlock` returns its mode. `cam-burn::pipeline` strips the orientation
  block from the structural match, keeps the mode, and replays the same
  `Transpose` / `HFlip` / `VFlip` decomposition on the host after the generated
  model. This matches the ONNX block pixel for pixel.
- `softisp-anw` now defaults to the `burn` feature. `mnn`, `direct_vulkan` and
  the CPU-only build remain available.

After the changes the app-shaped FUSED chain builds and runs in both
orientations: an 8x4 RAW frame produces a 4x2 frame with `rotate_mode 0` and a
2x4 frame with `rotate_mode 1`, with identical byte counts.

## Verification

- `cargo fmt --all -- --check`
- `cargo clippy -p cam-burn --lib -- -D warnings`
- `cargo clippy -p cam-isp --lib --features rectifier -- -D warnings`
- `cargo test -p cam-burn --lib --no-fail-fast`: **19 passed**
- `cargo test -p cam-isp --lib --features rectifier --no-fail-fast`:
  **862 passed, 3 ignored**
- `cargo check -p softisp-anw` (Burn default) and
  `cargo check -p softisp-anw --no-default-features --features mnn`: both clean.

## Follow-ups

- The app shares one 3A controller between the two ping-pong MNN workers via
  `share_controller`; `BurnEngine` still owns a per-instance
  `Mutex<IspController>`. Sharing it would make the two Burn workers agree on
  AWB/CCM state. Not required for the pipeline to run.
- AHB input/output stays disabled for Burn: `pipeline_runner` only takes the
  AHB path for MNN / direct Vulkan, and Burn needs a mapped host pointer.
- The Burn backend is `burn_cpu` (NdArray). `cam-burn` already exposes a
  `vulkan` feature; enabling it on device is a separate step.
