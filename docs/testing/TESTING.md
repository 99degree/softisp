# Testing Guide

## Local debug vs release CI

**Local debug iterations do not need to go through the full CI gate.** Run only
the focused checks relevant to the change (for example `cargo fmt --all --
--check`, the affected crate's `cargo test`, and targeted `cargo clippy`). The
full gate in `AGENTS.md` §3 / `.github/workflows/ci.yml` is for a release
changeset before pushing to upstream.

For the shim-only on-device loop, the local sequence is
`./build-test-libs.sh --core-only` → `./push-test-libs.sh` →
`./shim-debug.sh reload`; see `docs/build/SHIM_DEBUG_WORKFLOW.md`.

## Test tiers

The default run is the light functional tier:

- **Light (default)** - unit tests in every crate. No ONNX model loading, no
  4K pixel execution, no benchmarks, no GPU/device access:
  `./build.sh test` (one Cargo invocation with a unified feature set; see
  `docs/build/UNIFIED_BUILD.md`).
- **Heavy** - tests that load ONNX models or execute full pipelines at 4K.
  Marked `#[ignore = "heavy: ..."]`; run with
  `cargo test -p cam-isp --lib -- --ignored`.
- **Benchmarks / perf** - marked `#[ignore = "benchmark"]` and never run by
  default. Run them explicitly (`-- --ignored`) when measuring.
- **Device / GPU** - marked `#[ignore]`, require real hardware (Vulkan, MNN).

`cam-isp`'s `rectifier` feature enables only the neural-controller path: the
ONNX runtime and the model live in the `libcam_rectifier.so` plugin
(`cam-rectifier`, which wraps `isp-rectifier`). `isp-rectifier`'s own Rust ONNX
tests are compiled with its `onnx-runtime` feature; their benchmark cases stay
ignored even then.

## Quick Test (default)
Runs only fast unit tests (no CPU pipeline execution):

```bash
cargo test --lib -p cam-isp
```

**Result:** 864 tests pass in ~2s (2026-12-11, `--features rectifier`)

## Extended Test (includes CPU pipeline)
Runs all unit tests plus CPU pipeline integration tests (slow!):

```bash
cargo test --lib -p cam-isp -- --include-ignored
```

**Result:** 705 tests pass + 2 additional pipeline tests (4×4 frame, 10 frames)
**Warning:** CPU pipeline tests are extremely slow (seconds per frame) and may appear to hang.

## Why CPU pipeline is slow

The `CpuEngine` runs the full 16-stage ISP pipeline in pure Rust:
- DPC (defective pixel correction)
- Gaussian denoise
- Calibration stats
- AWB/AE/CCM controllers
- Demosaic (Malvar)
- Tone mapping, FCS, LDCI, Warp, etc.

Even for a 4×4 frame, this involves thousands of floating-point operations and multiple mutex locks for controller state.

For this reason, **CPU pipeline tests are excluded from default test runs**.

## Backend Strategy

The project supports multiple backends:

| Backend | Feature | Status | Performance |
|---------|---------|--------|-------------|
| CPU | default | ✅ Works | Very slow |
| ONNX | `ort` | ❌ Needs `libonnxruntime.so` | Fast (if available) |
| MNN | `mnn` | ❌ Needs `libMNN.so` + headers | Fast (if available) |

When ONNX/MNN libraries are available, `FusedPipeline::build()` auto-selects the fastest backend (MNN Vulkan > ONNX NNAPI > CPU).

## Integration Tests

Integration tests (in `cam-isp/tests/`) are separate from unit tests:

```bash
# Run integration tests
cargo test --test pipeline_test -p cam-isp -- --include-ignored
# The MNN-driver tests moved to cam-mnn in the backend extraction —
# they need the MNN libs (MNN_DIR / LD_LIBRARY_PATH)
cargo test -p cam-mnn --test test_e2e_isp_pipeline
cargo test -p cam-mnn --test test_mnn_engine
cargo test --test test_neural_controller_onnx
```

These also use the CPU backend and are marked as slow.

## Current Test Results (2026-07-13)

### Phone Hardware

| Field | Value |
|-------|-------|
| Device | Redmi Note 9 Pro (Xiaomi) |
| SoC | Snapdragon 720G (atoll / ATOLL-AB) |
| GPU | Adreno 618 @ 750 MHz (Vulkan) |
| RAM | 5.5 GiB |
| Android | 15 (API 35) |
| Kernel | 4.14.336 |
| Rust | 1.95.0 |
| MNN backend | Vulkan (priority 99) |

### Unit Tests (cam-isp library)
```
test blocks::ccm::tests::test_ccm_extra_inputs ... ok
test blocks::ccm::tests::test_ccm_id ... ok
test blocks::ccm::tests::test_ccm_instance_id ... ok
test blocks::ccm::tests::test_ccm_with_channels ... ok      (FIXED)
test blocks::ccm::tests::test_ccm_different_channels ... ok  (FIXED)
test blocks::ccm::tests::test_ccm_nodes ... ok
...
test result: ok. 813 passed; 0 failed; 2 ignored
```

**Recent fix:** CCM block 4-channel support - matrix/bias changed from fixed `[f32;9]`/`[f32;3]` to `Vec<f32>` with dynamic sizing in `with_channels(ch)`.

### Neural Controller Tests
```
test test_isp_params_structure ... ok
test test_params_flow_to_frame ... ok
test test_mock_model_controller ... ok
test test_rule_based_vs_neural ... ok
test test_per_frame_variation ... ok
test test_temporal_smoothing_effect ... ok
test result: ok. 6 passed
```

### Integration Tests
| Test | Status | Duration |
|------|--------|----------|
| test_e2e_isp_pipeline | ✅ 2 passed | 0.04s |
| test_mnn_engine | ✅ 1 passed (7 ignored) | 0.01s |
| test_neural_controller_onnx | ✅ 6 passed | 2.6s |

## Stress Tests

### 4K→FHD (3840×2160 → 1920×1080)
```
cargo run --release -p cam-isp --example stress_unified_4k --features mnn
```

> post-cut: the stress_unified_4k example was deleted in the backend extraction
> (C3, D6); the post-cut equivalents are the cam-mnn examples (bench_mnn_gpu,
> dump_mnn_ops, runtime_params, test_mnn_crash, probe_convert_eq) or the
> cam-isp rectifier probes. The 4K throughput probe is now
> `PERF_FRAMES=N cargo test -p cam-mnn --test probe_4k_perf -- --ignored --nocapture`.

**Results (30s):**
- Frames: 4566
- Average FPS: 152.2
- P50 Latency: 6.6ms
- P99 Latency: 8.1ms
- ✅ PASS

### 4K→4K ARGB8888 (3840×2160 → 3840×2160)
```
cargo run --release -p cam-isp --example stress_unified_4k_to_4k --features mnn
```
**Results (30s):**
- Frames: 1262
- Average FPS: 42.1
- P50 Latency: 23.6ms
- P99 Latency: 28.2ms
- ✅ PASS

## CI/CD Recommendations

In continuous integration:
- Use `cargo test --lib -p cam-isp` for fast feedback (~36s)
- Optionally run `--include-ignored` on nightly builds to validate CPU pipeline
- For full performance validation, use a machine with MNN/ONNX libraries installed

## Future Work

- [ ] Fix CPUEngine performance (vectorization, SIMD, parallelization)
- [ ] Add MNN library to CI environment
- [ ] Create synthetic benchmark comparing backends
- [ ] Add memory allocation benchmarking with pre-allocated buffers