# SoftISP — CLAUDE.md

## Project summary
SoftISP is a complete camera ISP pipeline in Rust with Vulkan GPU acceleration via MNN. Converts raw Bayer sensor data into display-ready images in real time:

```
Raw → Unpack → BLC → WB → Demosaic → CCM → Tone → Denoise → Display
```

Pipeline stages are `IspBlock`s composable into ONNX, fused into GPU `isp.*` ops, executed on CPU (`CpuEngine`) or GPU (`MnnEngine`/Vulkan).

The Android app (`anw/`, crate `softisp-anw`) defaults to `PipelineProfile::FUSED` and `OutputFormat::PackedRgb`: one BGRA `uint32` per pixel from the fused `isp.display_uint32_bgra` op. The fused chain is pinned to fp32 tensor storage because its shaders declare float buffers.

## Repo layout
Cargo workspace root is the repo root — run `cargo` there, never from `cam-rust/`.

- `cam-rust/cam-isp` — 52 ISP blocks, `MnnEngine`, `DualGpuEngine`, 3A controller, ONNX graph builders
- `cam-rust/cam-types`, `cam-core`, `cam-hal`, `cam-hal-android`, `cam-hal-linux`, `cam-onnx`, `cam-motion`, `cam-binder` — support crates
- `anw/` — NativeActivity app owner; produces `libsoftisp.so` (camera reader, AHB slots, pipeline runner, presenter)
- `cpp/`, `vulkan_isp/` — MNN FFI helpers and Vulkan compute shaders
- `scripts/` — `gen_vulkan_loader.py` (regenerates `vulkan_loader/softisp_vulkan_loader.cpp`), CI log downloader

## MNN repo relationship
- MNN source is a separate local checkout, optionally linked at `third_party/MNN`; build scripts fall back to `MNN_DIR` or `$HOME/MNN`.
- SoftISP consumes prebuilt MNN libs: `libMNN.so`, `libMNN_Vulkan.so`, `libMNN_Express.so`, `libMNNConvertDeps.so`, `libsoftisp_cpp_shared.so`, plus the project Vulkan loader `libsoftisp_vulkan.so` (built by `anw/build.rs`; the platform loader's name `libvulkan.so` is never shipped).
- MNN C++ FFI wrapper lives in `cam-rust/cam-isp/mnn_sys/` (`mnn_wrapper.cpp/h`), compiled against `libMNN.so`/`libMNN_Vulkan.so`.
- Three-stage isolation: build ONNX in memory → convert ONNX→MNN in process (temp files unlinked) → infer from a memory buffer. Do not link `MNNConvertDeps` into the inference path.

## Where to find more info (docs/)

| Dev stage | Doc | What it covers |
|-----------|-----|----------------|
| Overview / getting started | `README.md` | project summary, key features, quick start, APK build |
| Project status / roadmap | `docs/overview/` (PROJECT_STATUS.md, ROADMAP.md, SUMMARY.md, PROGRESS.md, TECH_SUMMARY.md), `docs/ROADMAP.md` | where the project is, what's next |
| Pipeline / block design | `docs/architecture/` — PIPELINE_BLOCKS.md, CUSTOM_OPSET_DESIGN.md, ISP_OPS_PLAN.md, ARCHITECTURE.md | ISP block I/O, custom opset, tensor specs |
| ISP / shader work | `docs/isp/` — per-bug analyses (black frame, AHB binding, tone LUT, rotation, zero-copy audits) | ISP math, shader fixes, root causes |
| MNN rebuild / convert | `docs/mnn/` — MNN_STATUS.md, MNN_CONVERT.md, MNN_VULKAN_BACKEND.md, MNN_ZERO_COPY_OPTIMIZATION.md | MNN state, convert flow, Vulkan backend, zero-copy |
| MNN Vulkan deep dive | `docs/guides/MNN_VULKAN_GUIDE.md`, `docs/guides/mnn-inference-guide.md` | MNN + Vulkan on Android |
| Memfd / zero-copy buffers | `docs/guides/MEMFD_MNN_GUIDE.md` | memfd/CMA buffer handling |
| NDK camera capture | `docs/guides/NDK_CAMERA_CAPTURE_STUDY.md` | Camera2 HAL3 capture study |
| Vulkan loader | `docs/guides/SOFTISP_VULKAN_LOADER.md` | generated loader, instance adoption, GIPA retry |
| **Build the APK** | `docs/build/README_BUILD_APK.md` | toolchain, MNN first, env vars, cargo-apk2, CI gate, troubleshooting |
| **Debug APK crash/fail** | `docs/build/DEBUG_APK.md` | user installs the APK, launch, read `/sdcard/download/softisp-app.log`, `logcat` — no `adb` |
| **Shim fast-debug** | `docs/build/SHIM_DEBUG_WORKFLOW.md` | build `softisp-test.apk` once, stage core+MNN libs in `/sdcard/download/`, relaunch to iterate |
| **On-device root causes** | `docs/build/20261130-shim-freedreno-session-oom.md` | running record: loader SIGSEGV, session OOM, AHB failover, black-preview diagnostics |
| CI gate / lint / test | `AGENTS.md` §3 | exact per-crate commands |
| Test plan / results | `docs/testing/` — TESTING.md, TEST_PLAN_MNN_VULKAN.md, TEST_RESULTS.md | test organisation and results |
| Performance | `docs/performance/` — PERFORMANCE_BENCHMARK.md, SIMD_PERF.md | HD/FHD/4K numbers |

## Build / test / lint (CI gate)
Run from the workspace root. Warnings are errors.

```
cargo fmt --all -- --check

# per-crate loop (cam-isp gets --features rectifier)
for crate in cam-types cam-hal cam-hal-android cam-hal-linux cam-isp cam-core cam-onnx cam-motion cam-binder; do
  feat=""; [ "$crate" = "cam-isp" ] && feat="--features rectifier"
  cargo clippy -p "$crate" --lib $feat -- -D warnings
done
cargo clippy -p softisp-anw --all-features --no-deps -- -D warnings

cargo test -p cam-isp --lib --features rectifier --no-fail-fast   # 862 passed, 3 ignored
cargo test -p softisp-anw --lib                                   # 64 passed, 1 ignored
```

- On Termux, `softisp-anw` needs `RUSTFLAGS="-L native=/system/lib64"` for the MediaNDK/AHB symbols.
- GPU/MNN tests are `#[ignore]` and must stay out of the default path. Fused Vulkan check:
  `LD_LIBRARY_PATH="$PWD/.tmp/freedreno-test-libs:$PWD/cam-rust/lib/arm64-v8a:$PWD/cam-rust/lib/aarch64-v8a" cargo test -p cam-isp --test test_fused_vulkan_session --features mnn -- --ignored --nocapture --test-threads=1`

## Zero-copy ISP → Android display
- `ProcessParams.input_buffer`/`output_buffer` → `mnn_run_true_zero_copy()` (no heap `Vec`, no f32→u8 pass).
- `mnn_import_ahb_as_device_memory()` / rebind — `AHardwareBuffer` → Vulkan device memory for the session input/output tensors.
- Output ownership is explicit (`OutputHome::{Ahb, CallerBuffer, PoolBuffer}`): the runner claims the AHB only for true zero-copy, otherwise the host buffer wins. The presenter never reads an AHB it cannot prove was written.
- Input AHB import can be rejected by the driver. On the current test device the rebind returns `rc=-6`, the engine logs it once and falls back to a host upload for that engine — degraded, not fatal.
- Path B display (`ASurfaceControl_createFromWindow`) is probed **before** the pipeline is built. A miss logs ERROR naming every absent symbol and calls `force_host_output()`; the presenter then uses the CPU blit from the host buffer. This device takes that path.
- `ahb_display::probe()`/`missing_symbols()` collect all six entry points, so a platform without the API reports the whole set instead of the first `dlsym` miss.

## On-device testing (Termux, no adb)
- Termux/Android **is** the test machine. The user owns installation, force-stop and launching the icon; the agent never runs `pm install/uninstall/clear`, `am force-stop`, or `am kill`.
- The app exposes a control intent the agent may use:
  `am start -a com.softisp.camera.action.CONTROL -n com.softisp.camera/android.app.NativeActivity --es softisp_cmd stop|clean|ping`
- Log: `/sdcard/download/softisp-app.log` (ring keeps a few hundred lines; `.log.1` holds the previous run).
- Shim loop: `./build-test-libs.sh --core-only` → `./push-test-libs.sh` → user relaunches → `./shim-debug.sh verify` proves the device runs the exact staged `libsoftisp.so` by MD5. `./shim-debug.sh deploy|logs|reload` for the rest.
- `./build-apk.sh` produces `target/debug/apk/softisp-camera.apk`; hand the path to the user.

## Dual-GPU engine
- `DualGpuEngine` alternates between two `MnnEngine` instances for ping-pong inference (frame N on A, N+1 on B).
- Both engines share `IspController` for consistent 3A state.
- Registered as `mnn_vulkan_a` and `mnn_vulkan_b` factories.

## Current on-device status (2026-12-02, commit c0c2b1f4)
- Pipeline runs end-to-end on device: fused Vulkan session created, ~69 ms/frame, no frame-budget warning, `pending=0`.
- Preview is still black. Diagnostics now separate the three cases:
  - `output layout: name='DisplayBlock/frame' type=6 shape=[1,1,1296,970] … packed_u32=true packed_display=true raw=true`
  - `presented frame is black: source=host host=5028480B ahb=0B display=cpu-blit alpha_max=… first=[…]`
  - Observed: `alpha_max=255`, `first=[ff000000 …]` — the display op ran and wrote opaque words with zero RGB, so the zero is upstream (tone/demosaic input), not a lost buffer.
- Raw capture is healthy (`min 67 max 814 mean 239.5`, `sensor_max=1023`, `black_level=[64,64,64,64]`), so the next comparison is app params vs the host fused test: `NormalizeBlock/max_val`, `input_scale`, tone/CCM overrides, and the post-CCM downscale (2592×1940 → 1296×970).

## Performance (MNN Vulkan, Snapdragon-class)
- HEAVY 4K→4K: **79.8 FPS** avg; UNIFIED 4K→4K tiled 2×2: **141.2 FPS** avg
- Primitive chain: 1.9 / 4.0 FPS at 4K/FHD

## Conventions
`AGENTS.md` is authoritative for coding rules, commit format, and the anti-avoidance rules. Highlights: read a file before editing it, no mocks/workarounds, `thiserror` in library code, synchronous compute core, GPL-3.0-compatible deps only, no new crates without discussion.
