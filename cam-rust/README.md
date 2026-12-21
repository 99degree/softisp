# Rust Camera ISP Pipeline

A complete Rust ISP pipeline: ONNX generation → MNN conversion → Vulkan GPU inference.
Compiles with **0 warnings**; the hermetic lib tests run without the MNN libs, and
the MNN engine stack lives in the `cam-mnn` crate (no features — CI `rust-test-mnn`).

> **Note on ONNX usage:** The generated ONNX graph is an *optimization/dispatch
> pattern*, not a verified algorithm spec. It exists so MNN's fusion rules rewrite
> standard ops into custom ISP *opset* shaders (`isp.unpack_packed`,
> `isp.argb_convert`, `isp.gamma`, …). In other words, the ONNX op sequence is a
> *trigger* for MNN's custom-opset GPU path — it does **not** guarantee that every
> block's math has been proven correct. The ONNX/MNN output is a GPU fast path;
> the authoritative, numerically-checked pipeline is `CpuEngine` (pure Rust).
>
> **If you implement a new algorithm as an `IspBlock`**, ensure the ONNX pattern
> you emit is actually recognized by `libMNNConvertDeps` and fused into the
> intended `isp.*` opset. An unrecognized pattern silently runs as the **standard
> ONNX→MNN opset**, and a *partially* matching (but semantically different) pattern
> can be mis-classified as an existing `isp.*` opset and run on the **wrong** custom
> shader — yielding **wrong results with no error**. Always validate the new block's
> MNN/GPU output numerically against the `CpuEngine` reference.

## Performance (Vulkan GPU, Snapdragon 8 Gen 2)

| Resolution | GPU Latency | GPU FPS | CPU Latency | CPU FPS | Speedup |
|---|---|---|---|---|---|
| HD (1280×720) | 1.47 ms | **680** | 442 ms | 2 | **340×** |
| FHD (1920×1080) | 2.28 ms | **438** | 983 ms | 1 | **438×** |
| 4K (3840×2160) | 12.87 ms | **78** | 3904 ms | 0.25 | **312×** |

## Pipeline (Fused, 12 GPU dispatches)

```
RawInput(INT16 [1,1,H,W])
  → [Extra(isp.unpack_demosaic)] BLC+WB+CCM+demosaic+FCS
  → [Extra(isp.ee_ldci)] Edge enhancement + local contrast
  → [Extra(isp.display)] sRGB gamma + format (RGBA/ARGB/AGBR)
```

## Architecture (selected crates)

| Crate | Purpose |
|-------|---------|
| `cam-types` | Core types: `IspFrame`, `FrameFormat`, `ToneParams`/`IspParams`, pixel formats, block/plugin definitions |
| `cam-isp` | ISP engine: `CpuEngine`, `OnnxEngine` (behind the `ort` feature), 65 `IspBlock` implementations, ONNX protobuf encoder (`onnx/proto.rs`), profiles, pipeline builder, 3A controller (`control/`), contracts seam (`contracts.rs`); the MNN engine moved to `cam-mnn` and DirectVulkan moved to `cam-vulkan` |
| `cam-mnn` | MNN engine stack (backend extraction C1-C3): FFI + C++ wrapper (`sys/`), ONNX→MNN converter, session pool, `MnnEngine` (implements cam-isp's `IspEngine`), warp/format-convert engines, CMA/memfd buffer stack, HAL + integration bridge; no feature gates — every target is MNN-side; `build.rs` compiles and links the MNN libs |
| `cam-hal` | `ICameraAdapter` trait + buffer management |
| `cam-hal-linux` | V4L2 adapter via `rscam` (`v4l2` feature) |
| `cam-hal-android` | Android Camera2/HAL3 `camera3.h` FFI |
| `cam-core` | `PipelineManager`, `ApplicationHolder`, HAL bridge |
| `cam-onnx` | ONNX Runtime bindings (ort v2.0.0-rc.12, optional `ort` feature) |
| `cam-motion` | Motion processing: EIS stabilizer + IMU data types |
| `cam-binder` | Android AIDL-style binder HAL (provider/device/session) + ISP integration; bins `cam-demo`, `cam-hal-service`; optional `v4l2`/`android`/`mnn` features |
| `cam-disp` | DRM display module for ARGB8888 frames (raw `/dev/dri/card0` ioctls) |
| `cam-build-support` | Build-time NDK/ABI/stdlib support (leaf crate; `cc` only) |
| `cam-engine-common` | Engine logic shared across ISP engine crates (bayer, display, folding, frame_stats, geometry, stats) |
| `cam-burn` | Burn-based neural ISP engine (default `burn-runtime-graph` IR-IR path; `onnx-import`; `vulkan`/`wgpu` features) |
| `cam-cpu` | Pure-Rust CPU ISP engine packaged as `libcam_cpu.so` (`CpuEngine` lives in `cam-isp`) |
| `cam-tract` | tract-based ISP engine (default `wgpu`; tract CPU engine) |
| `cam-vulkan` | Direct Vulkan ISP engine (`DirectVulkanEngine`; `direct_vulkan_a`/`direct_vulkan_b`) — DirectVulkan moved here |
| `cam-native-android` | Low-level Android native bindings (`AHardwareBuffer`) |
| `onnx-ir-burn-ir` | Lower onnx-ir ONNX graphs onto Burn's IR |

## Key Features

- **65 ISP blocks** (`IspBlock` implementations in `cam-isp/blocks/`); **36 examples** in `cam-isp` (+6 MNN-stack examples in `cam-mnn`; +6 in `cam-rust/examples/`). Hermetic lib tests run on the `rectifier` gate (no MNN libs) — see `docs/testing/TESTING.md` and AGENTS §3 for the canonical test matrix and counts.
- **Runtime-feedable parameters**: blocks expose per-frame inputs via `extra_inputs()` — saturation, sharpen, contrast, gamma, WB gains, CCM weights, tone curve, display gamma, and more. Conditional tensors only present when active. See [`docs/api/RUNTIME_PARAMS.md`](../docs/api/RUNTIME_PARAMS.md).
- **MnnEngine** (`cam-mnn`) — Vulkan GPU acceleration (4K→FHD 57.7 FPS)
- **IspFusionPatterns** (`pipeline/fusion_patterns.rs`) — fusion rules retarget standard ONNX ops to ISP `Extra` ops (replaces the removed `IspChainFusion.cpp`)
- **PipelineBuilder** — Fluent API: `.unpack().demosaic().gamma().sharpen().display().compose()`
- **PipelineProfile presets** — preset profiles composed via `PipelineBuilder` / `GraphComposer`
- **Runtime 3A**: hot-swap const buffers, workgroup presets, FP16 const packing
- **Dynamic Tile Workgroup**: Mali (32×8), Adreno (64×4), Apple (16×16)
- **WarpGridBlock**: unified GDC + EIS + LensShading + Rotation
- **ISP correction blocks**: WarpGrid(GDC+EIS+LensShading+Rotation), ChromaticAberration, AutoContrast, TemporalDenoise, HdrMerge, Sharpen, ColorSpace, StereoDepth, Gamma, NoiseEstimate, AspectCrop, DynResize, CoarseHistogram
- **GraphComposer**: compose_auto, compose_full, compose_full_at, compose_and_convert, compose_report, pipeline_flops_estimate, pipeline_memory_estimate, validate_pipeline, validate_with_fixes
- **PipelineSerializer**: text-based save/load, version migration, block validation
- **PipelineDiff**: compare two pipeline configs
- **PipelineBuilder**: block_ids, remove_block, replace_block, all_stats, from_config, summary, validate
- **E2E test harness**: ONNX→MNN→Vulkan→verify
- **CpuEngine** — full software ISP in pure Rust
- **IspController** — AWB (gray world + CCT clamp + zone-weighted), AE (luminance + histogram), CCM (quadratic CCT interpolation + scale/offset + EMA), tone (S-curve + shadow lift + highlight roll), scene-adaptive ISP
- **Scene-adaptive ISP** — Automatically classifies scene (Dark/Indoor/Sunset/Outdoor/Bright)
- **AVX2/SSE2 SIMD** — x86_64 backends
- **NEON/NEON-FP16/NEON-DOTPROD** — ARM64 SIMD backends
- **GeneticOptimizer** — GA for ISP parameter calibration
- **Binder HAL** — Android AIDL-style provider/device/session/callbacks
- **Android Camera2 HAL3** — camera3.h FFI, AHardwareBuffer, V4L2 detection

## Quick Start

```bash
cd cam-rust

# Run cam-isp lib tests (hermetic — no MNN libs needed)
cargo test --lib -p cam-isp --features rectifier

# MNN engine tests (needs the MNN libs; CI runs these in `rust-test-mnn`)
cargo test -p cam-mnn

# Generate ONNX model
cargo run --example gen_fused_isp_onnx -p cam-isp

# Camera → ISP integration
cargo run --example camera_isp -p cam-isp -- --width 640 --height 480

# Generate runtime parameter API docs (no MNN required)
cargo run --release --example gen_api_docs -p cam-isp

# Streaming benchmark
cargo run --example bench_4k_to_fhd -p cam-isp

# GPU benchmark (Vulkan)
ENGINE=vulkan cargo run --release --example bench_e2e_pipeline -p cam-isp
```

## Test Coverage

> Test counts are not duplicated here: they change with every gate run and can
> only be verified by executing the suite. The canonical source is
> `docs/testing/TESTING.md` (test tiers — light/heavy/benchmark/device — and
> the `rectifier` gate) and AGENTS §3 / `.github/workflows/ci.yml` (the exact
> fmt/clippy/test loops). The commands below are the entry points; run them to
> get the live counts.

| Suite | Command |
|-------|--------|
| cam-isp lib tests (hermetic — no MNN/ONNX libs) | `cargo test --lib -p cam-isp --features rectifier` |
| cam-isp lib tests (all features; ort download skipped locally) | `ORT_SKIP_DOWNLOAD=1 cargo check -p cam-isp --lib --all-features` |
| cam-mnn tests (need the MNN libs) | `cargo test -p cam-mnn` — CI `rust-test-mnn` |
| cam-mnn tests (compile gate only) | `cargo test -p cam-mnn --tests --no-run` |

GPU/MNN test arms are `#[ignore]`d or live in `cam-rust/cam-mnn/tests/` and need
`MNN_DIR`/`LD_LIBRARY_PATH` plus a device with Vulkan.

## Vulkan GPU Performance

The ISP pipeline runs entirely on GPU via MNN Vulkan backend:

- **IspFusionPatterns** pass fuses standard ONNX ops into ISP-specific VulkanFuse Extra ops
- **12 GPU dispatches** for the full 4-stage pipeline (unpack, demosaic, warp, display)
- **Dynamic workgroup tuning** per GPU (Mali 32×8, Adreno 64×4, Apple 16×16)
- **Zero-copy** input via memfd/CMA buffers on Android

## Module Map (cam-isp, excerpt)

The MNN engine stack (engine, FFI, buffers, converter, session pool) moved to
`cam-rust/cam-mnn` in backend extraction (C1-C3, 2026-12-21), and the
DirectVulkan engine moved to `cam-rust/cam-vulkan`. cam-isp keeps only the
MNN-independent zero-copy routing plan (`mnn_io_plan.rs`) and upload cache
(`upload_cache.rs`), consumed by `cam-mnn`/`cam-vulkan` through the legal
`cam-mnn → cam-isp` / `cam-vulkan → cam-isp` edges. The 3A controller lives
under `control/` (the control/ reorg); `contracts.rs` is the stable seam to
engine backends; and `onnx_startup.rs` hosts shared ONNX graph assembly used
by `cam-mnn` and `cam-tract`.

```
src/
├── lib.rs          # Module root + init() — registers CpuEngine, OnnxEngine
│                   # (ort) and all built-in blocks. MNN / DirectVulkan engines
│                   # are registered by cam-mnn::register() /
│                   # cam_vulkan::register(), not here.
├── engine.rs       # IspEngine trait + engine registry
├── contracts.rs    # Stable seam: IspEngine, IspBlock, IspFrame, IspParams,
│                   # GraphComposer, BlockKind, StageTuning, ColorSpace, …
├── control/        # 3A controller reorg: ae, af, analyzer (IspController),
│   ├── mod.rs      #   awb, ccm_engine, exposure, isp, neural, scene,
│   ├── ae.rs       #   smoothing, stats_feed, tone, zone
│   ├── af.rs
│   ├── analyzer.rs
│   ├── awb.rs
│   ├── ccm_engine.rs
│   ├── exposure.rs
│   ├── isp.rs
│   ├── neural.rs   # neural controller (rectifier plugin path)
│   ├── scene.rs
│   ├── smoothing.rs
│   ├── stats_feed.rs
│   ├── tone.rs
│   └── zone.rs
├── onnx/           # OnnxEngine (ORT-backed inference, behind `ort`) + proto.rs
│   ├── mod.rs      # OnnxEngine
│   └── proto.rs    # Pure-Rust ONNX protobuf encoder
├── onnx_startup.rs # OnnxStartup + build_onnx_startup() — shared ONNX graph
│                   # assembly used by cam-mnn and cam-tract
├── pipeline/       # IspBlock trait, IspFrame, GraphComposer, builder,
│   ├── mod.rs
│   ├── builder.rs  # PipelineBuilder fluent API
│   ├── builder_smart.rs
│   ├── build.rs
│   ├── traits.rs
│   ├── diff.rs
│   ├── fusion_patterns.rs  # IspFusionPatterns (replaces IspChainFusion.cpp)
│   ├── validation.rs
│   ├── snapshot.rs
│   ├── base.rs
│   └── types/      # BlockKind, StageTuning, …
├── blocks/         # 65 IspBlock implementations (directory; was flat blocks.rs)
│   ├── mod.rs
│   ├── raw_input.rs, unpack.rs, cfa.rs, demosaic.rs, ccm.rs, tone.rs,
│   │   display.rs, ee.rs, ldci.rs, fcs.rs, warp.rs, hdr_merge.rs, …
│   └── stats/      # calibration, channel_means, downscale, histogram,
│   │               # tone, zone stats blocks
├── cpu.rs          # CpuEngine — full software ISP (pure Rust)
├── pipeline_config.rs   # PipelineConfig — editable config
├── pipeline_builder.rs   # PipelineBuilder
├── pipeline_builder_smart.rs
├── config.rs
├── fused.rs        # FusedPipeline — engine wrapper
├── manager.rs      # PipelineManager — build/process
├── isp_ops.rs      # ISP math operations
├── calibration.rs, genetic.rs, regression.rs, predictor.rs, store.rs,
├── scene_generator.rs, eis.rs, deshake/, temporal/, hdr.rs, postprocess.rs,
├── warp.rs, warp_engine.rs, simd/, mnn_io_plan.rs, upload_cache.rs,
├── controller_api.rs  # ControllerApi trait
├── cabi.rs         # C ABI (cabi feature)
└── error.rs
tests/
├── pipeline_test.rs  # engine-agnostic integration tests (MNN arms skip as
│                     #   unregistered — the MNN engine is not linked here)
├── test_profile_onnx.rs  # Profile ONNX generation
└── …               # registry probes + rectifier-ONNX probes; MNN tests live
                    #   in cam-rust/cam-mnn/tests/
```

## Ported Java → Rust

| Java Source | Rust Module |
|:------------|:------------|
| `IspController.kt` + `AwbEngine.kt` + `ToneEngine.kt` | `control/` (`isp.rs`, `awb.rs`, `tone.rs`, `analyzer.rs`) — the control/ reorg |
| `AfEngine.kt` (367 lines) | `control/af.rs` |
| `GyroEngine.kt` (308 lines) | `eis.rs` |
| `CcmEngine.kt` / `CcmComposer.kt` | `control/ccm_engine.rs` + `control/analyzer.rs` |
| `GeneticOptimizer.kt` (230 lines) | `genetic.rs` |
| `RegressionModel.kt` (237 lines) | `regression.rs` |
| `FastPredictor.kt` (241 lines) | `predictor.rs` |
| `LearnerDb.kt` + `StatsLearner.kt` | `store.rs` + `scene_generator.rs` |
| `CalibrationBlock.kt` (6KB) | `calibration.rs` |
| `AutoExposureEngine.kt` | `control/ae.rs` |
| `PipelineProfile.kt` | `profile/` |
| `PipelineConfig.kt` | `config.rs` |
| `PipelineManager.kt` | `manager.rs` |
| `FusedPipeline.kt` | `fused.rs` |
| `OnnxProto.kt` | `onnx/proto.rs` |
| `MnnEngine.kt` | `cam-mnn/src/engine/` |

## Status

### ✅ Completed (All Items)
- 65 ISP blocks; hermetic lib tests + the MNN tests in `cam-mnn`
- Deshake (CPU `DeshakeEngine` + GPU `DeshakeGpuPipeline`) and EIS stabilization
- HAL/ISP integration module: `ZeroCopyBufferManager`, `CameraIspService`,
  `AndroidHalIspBridge` (`cam-mnn/src/integration.rs`)
- Full GPU ISP pipeline (MNN Vulkan): 4K→FHD 57.7 FPS
- Fusion rules: `pipeline/fusion_patterns.rs` (`IspFusionPatterns`; replaces `IspChainFusion.cpp`)
- PipelineBuilder fluent API + PipelineProfile presets + config roundtrip
- Correction blocks: WarpGrid(GDC+EIS+LensShading+Rotation), ChromaticAberration, AutoContrast, TemporalDenoise, HdrMerge, Sharpen, ColorSpace, StereoDepth, Gamma, NoiseEstimate, AspectCrop, DynResize
- Runtime 3A: hot-swap const buffers, workgroup presets, FP16 const packing
- GraphComposer: compose, compose_full, compose_full_at, compose_and_convert, compose_report, compose_benchmark, pipeline_flops_estimate, pipeline_memory_estimate, validate_pipeline, validate_with_fixes
- PipelineSerializer: save/load, version migration, block validation
- PipelineDiff: compare two pipeline configs
- PipelineSnapshot: capture/restore pipeline state
- PipelineStats: block_count, block_names, total_nodes, estimated_flops/memory
- Scene-adaptive ISP (Dark/Indoor/Sunset/Outdoor/Bright)
- CpuEngine (software ISP) + IspController (AWB/AE/CCM/Tone)
- SIMD backends: AVX2, SSE2, NEON, NEON-FP16, NEON-DOTPROD
- MNN Vulkan with dynamic tile workgroup, early-Z rejection
- V4L2 adapter, Android Camera2 HAL3, Binder HAL
- ONNX model generator (pure Rust proto encoder)
- GeneticOptimizer, FastPredictor, RegressionModel, LearnerStore
- 36 examples in cam-isp (+6 MNN-stack examples in cam-mnn; +6 workspace-root examples)

## Documentation

| Doc | Path |
|-----|------|
| Runtime Parameters API | [`docs/api/RUNTIME_PARAMS.md`](../docs/api/RUNTIME_PARAMS.md) |
| Controller API | [`docs/api/CONTROLLER_API.md`](../docs/api/CONTROLLER_API.md) |
| Pipeline Blocks I/O | [`docs/architecture/PIPELINE_BLOCKS.md`](../docs/architecture/PIPELINE_BLOCKS.md) |
| Architecture Overview | [`docs/architecture/ARCHITECTURE.md`](../docs/architecture/ARCHITECTURE.md) |

## Build Requirements

- Rust 2021 edition
- `cargo` with `aarch64-linux-android` target (for Android HAL)
- Optional: `libonnxruntime.so` for ORT backend (enable with `--features ort`)
- Optional: the MNN libs (`libMNN.so`, `libMNN_Vulkan.so`, `libMNN_Express.so`)
  for the `cam-mnn` crate — its `build.rs` always compiles the C++ wrapper and
  links them (CI `rust-test-mnn`; locally point `MNN_DIR` at an MNN tree)
- Optional: V4L2 device for Linux camera capture (enable with `--features v4l2`)
- Optional: Android NDK for cross-compilation (set `ANDROID_NDK_HOME`)

## Cross-Compilation

```bash
# Android arm64
ANDROID_NDK_HOME=~/Android/Sdk/ndk/26.1.10909125 \
  cargo build --target aarch64-linux-android --release

# Android armv7
ANDROID_NDK_HOME=~/Android/Sdk/ndk/26.1.10909125 \
  cargo build --target armv7-linux-androideabi --release
```
