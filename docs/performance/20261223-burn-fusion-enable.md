# Burn wgpu fusion: enablement and buffer-bridge adaptation (2026-12-23)

**Status:** implemented on branch `agent-burn-fusion`, pending central
verification (build + parity tests). No numeric result has been observed yet;
the parity gate below is a hard stop, not an assumption.

## Why

The tiling study (`20261223-burn-tiled-execution-design.md` §0) concluded that
tiling only pays when the per-tile segment is **one fused dispatch**
("tile + fuse"). Today `cam-rust/cam-burn/Cargo.toml` takes `burn-wgpu` with
`default-features = false`, and no crate enables `burn/fusion`, so one lowered
Burn IR op is one cubecl kernel and tiling multiplies dispatches by the tile
count.

Enabling fusion lets burn's fusion optimizer combine elementwise chains (and
fold elementwise producers into reductions/matmul) into fewer kernels before
tiling is attempted.

## What changed

- `cam-rust/cam-burn/Cargo.toml`
  - `burn-wgpu` dependency features: `["vulkan", "fusion"]` (`burn-wgpu/fusion`
    -> `burn-cubecl/fusion` -> `burn-fusion` + `burn-cubecl-fusion`).
  - Nothing outside `wgpu`: the `burn-wgpu` dependency is optional and only
    enabled by the `wgpu` feature, so the default NdArray path and the
    `vulkan` feature are untouched.
  - burn's own `fusion` feature is deliberately **not** enabled: it also turns
    on `burn-dispatch/fusion`, whose weak `burn-remote?/fusion` reference drags
    the remote backend into the resolve graph. The backend-level fusion the
    runtime graph needs comes from `burn-cubecl/fusion`.
- `cam-rust/cam-burn/src/wgpu_output.rs`
  - The dispatch bridge to `burn_dispatch::backends::Cube` now yields a
    deferred `FusionTensor` instead of a materialized `CubeTensor`. The bridge
    drains it through the fusion client
    (`resolve_tensor_float`/`resolve_tensor_int::<burn_wgpu::CubeBackend>`)
    before reading the `wgpu::Buffer`. This is the same materialization
    `into_data()` performs, without the host copy.
  - `engine.wgpu`, `WgpuSetup`, the AHB import/pack passes and the
    `begin_gpu_input` handoff are unchanged: they still hold a live tensor
    (now a `FusionTensor`) so the allocation stays bound, and still receive a
    boxed `wgpu::Buffer` clone through `WgpuTensorBuffer`.

## API implications checked

- Backend/device type: `Device` is `burn_dispatch::DispatchDevice`; fusion is
  hidden inside the cube backend (`burn_cubecl::Cube = Fusion<CubeBackend>`),
  so `Device::wgpu_options()...init_with_setup()`, `device.as_dispatch()` and
  the `WgpuSetup` handles do not change.
- `BurnBackend` enum, FFI factories, `RuntimeSession` (it interprets lowered
  ops as high-level tensor ops, so fusion applies transparently) need no
  changes.
- Only `wgpu_output.rs` names a primitive tensor type; that was the one
  compile-level dependency on the un-fused backend.

## Expected effect

- The fusion optimizer replaces runs of elementwise ops (BLC/WB/CCM/tone/
  display chains) with one kernel each; the exact fused-kernel count depends on
  the optimizer's plan and is not known statically.
- `dispatches≈N` in the timing line is the lowered-op upper bound
  (`telemetry.rs`: it is the op count, not the kernel count), so it does **not**
  move with fusion. The kernel-count reduction shows up as lower `gpu_ms`
  (device timestamps) and lower `fwd_ms` at the same `dispatches≈N`.
- Measuring: run the device or offscreen wgpu path with `SOFTISP_VK_TIMING`
  (env, `debug.softisp.vk_timing`, or `/sdcard/download/softisp-vk-timing`) and
  compare `gpu_ms`/`fwd_ms` before and after; the exact kernel count needs the
  vendored cubecl counter (Option A in
  `20261220-burn-telemetry-design.md`), which fusion makes more valuable.

## Parity gate (hard stop)

The runtime-graph reference-model tests replay the same graph on NdArray and
on wgpu. Fusion must be numerically transparent; if any result moves, the
change is rejected rather than the test weakened:

```bash
cargo test -p cam-burn --lib
cargo test -p cam-burn --lib --features wgpu --no-fail-fast
cargo test -p cam-burn --test bench_4k_to_fhd --features wgpu
```

## Assumptions for the central verification

1. `burn_wgpu::CubeBackend` is the inner backend of
   `burn_dispatch::backends::Cube`, so the resolver's type parameter matches.
2. `resolve_tensor_*` is an inherent, public method on `burn_fusion::Client`
   reachable through the public `FusionTensor.client` field (no direct
   `burn-fusion` dependency needed).
3. Keeping the `FusionTensor` alive in `GpuDisplay`/`GpuInput` keeps the
   materialized handle registered in the fusion server, so the cubecl pool
   cannot reuse the buffer while the AHB pack/import pass reads it.
4. The cubecl device-timestamp window still captures the fusion execution
   thread's work (both submit to the same device stream); if it does not,
   `gpu_ms` becomes an under-count and the `fwd_ms` wall remains the measure.
5. The `reshape` pair that forces the display tensor into logical NCHW order
   still materializes that order under the fusion optimizer; if it folds into a
   virtual layout, the AHB pack would index the wrong pixels (a device-only
   check: the `bench_4k_to_fhd` zero-copy output and the on-device preview).

## Feature-graph check

`cargo metadata --offline --features cam-burn/wgpu` resolves cleanly and adds
exactly one lock entry (`burn-fusion` under `burn-wgpu`); it compiles nothing.
