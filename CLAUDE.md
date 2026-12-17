# SoftISP — CLAUDE.md

> **`AGENTS.md` is canonical** for coding rules, the CI gate, commit format,
> worktree/verification workflow and the anti-avoidance rules. This file is a
> short orientation summary; when anything disagrees, follow `AGENTS.md`.

## Project summary
SoftISP is a complete camera ISP pipeline in Rust with Vulkan GPU acceleration.
It converts raw Bayer sensor data into display-ready images in real time:

```
Raw → Unpack → BLC → WB → Demosaic → CCM → Tone → Denoise → Display
```

Pipeline stages are `IspBlock`s composable into ONNX graphs, executed by
interchangeable engines: Burn/wgpu (default), tract, MNN/Vulkan, CPU, and the
direct-Vulkan path. Engines are built as separate cdylibs and loaded at runtime
(`anw/src/engine_loader.rs`), so one engine can be replaced without relinking
the core.

## Repo layout
Cargo workspace root is the repo root — run `cargo` there, never from `cam-rust/`.

- `cam-rust/cam-isp` — ISP blocks, engine registry, 3A controller, ONNX/MNN build+convert
- `cam-rust/cam-engine-common` — shared, engine-agnostic logic (bayer helpers, display core, stats, param folding)
- engine homes: `cam-rust/cam-burn`, `cam-tract`, `cam-mnn`, `cam-cpu`, `cam-vulkan`
- `cam-rust/cam-types`, `cam-core`, `cam-hal`, `cam-hal-android`, `cam-hal-linux`, `cam-onnx`, `cam-motion`, `cam-binder`, `cam-ipa`, `cam-disp`, `cam-native-android`, `onnx-ir-burn-ir`
- `anw/` (crate `softisp-anw`) — NativeActivity app owner; produces `libsoftisp.so`
- `cpp/`, `vulkan_isp/` — MNN FFI helpers and Vulkan compute shaders
- `scripts/` — build/CI helpers (`gen_vulkan_loader.py`, `get_ci_logs.py`, MNN lib build)

## MNN repo relationship
- MNN source is a separate local checkout, optionally linked at `third_party/MNN`; build scripts fall back to `MNN_DIR` or `$HOME/MNN`.
- SoftISP consumes prebuilt MNN libs from `cam-rust/lib/<abi>/`, plus the project Vulkan loader wrappers (`vulkan.*.so`, SONAME `vulkan.system.so`).
- MNN C++ FFI wrapper lives in `cam-rust/cam-isp/mnn_sys/`.
- Three-stage isolation: build ONNX in memory → convert ONNX→MNN in process (temp files unlinked) → infer from a memory buffer. Never link `MNNConvertDeps` into the inference path.

## Build / test / lint (CI gate)
Run from the workspace root; warnings are errors. Exact commands live in
`AGENTS.md` §3 and `.github/workflows/ci.yml` (canonical). Current numbers:
`cam-isp --lib --features rectifier` 963 passed / 6 ignored;
`softisp-anw --lib --features burn-wgpu` 97 passed / 1 ignored;
`cam-burn`, `cam-tract` (21, incl. the LITE checksum golden) and
`cam-engine-common` are green too.

- GPU/MNN tests are `#[ignore]`d and must stay out of the default path.
- On Termux, `softisp-anw` needs `RUSTFLAGS="-L native=/system/lib64"` for the MediaNDK/AHB symbols.

## Shim fast-debug loop (what we actually run day to day)
The shim APK is installed once; we only hot-swap shared libraries.

```
./build-test-libs.sh [--core-only|--engines-only|--loader-only]
./push-test-libs.sh
./shim-debug.sh reload        # stop intent + relaunch
./shim-debug.sh logs|verify   # verify compares staged MD5s
```

`--engines-only` rebuilds only the engine cdylibs; `--core-only` rebuilds
libsoftisp.so + engines and keeps the MNN libs. The full `./build-apk.sh`
(repackages the APK via cargo-apk2) is only needed when the manifest,
activity or resources change.

## On-device testing (Termux, no adb)
- Termux/Android **is** the test machine. The user owns installation, force-stop and launching; the agent never runs `pm install/uninstall/clear`, `am force-stop`, or `am kill`.
- Control intent: `am start -a com.softisp.camera.action.CONTROL -n com.softisp.camera/android.app.NativeActivity --es softisp_cmd stop|cancel|ping`.
- Log: `/sdcard/download/softisp-app.log` (`.log.1` holds the previous run).

## Zero-copy ISP → Android display
- `ProcessParams.input_buffer`/`output_buffer` → true zero-copy path (no heap `Vec`, no f32→u8 pass when the engine writes the AHB/caller buffer).
- `AHardwareBuffer` → Vulkan device memory import (`mnn_import_ahb_as_device_memory`) for the MNN session input/output tensors.
- Output ownership is explicit (`OutputHome::{Ahb, CallerBuffer, PoolBuffer}`); the presenter never reads an AHB it cannot prove was written.
- Host-owned frame data is `cam_types::frame_bytes::FrameBytes` (mmap-backed where the producer writes it): no per-frame heap churn through the pipeline boundary.
- Path B display (`ASurfaceControl_createFromWindow`) is probed before the pipeline is built; a miss logs every absent symbol and falls back to the CPU blit.

## Dual-GPU engine
- `DualGpuEngine` alternates between two `MnnEngine` instances for ping-pong inference (frame N on A, N+1 on B), sharing one `IspController` for 3A state. Registered as `mnn_vulkan_a`/`mnn_vulkan_b`.

## Where to find more info (docs/)
| Topic | Doc |
|---|---|
| Overview / quick start | `README.md` |
| Roadmap / current status | `docs/overview/ROADMAP.md` |
| Architecture, pipeline blocks | `docs/architecture/` (PIPELINE_BLOCKS.md, ENGINE_COMMON_ANALYSIS.md, …) |
| ISP / shader analyses | `docs/isp/` (per-bug root causes, design records) |
| MNN rebuild / convert / Vulkan | `docs/mnn/`, `docs/guides/MNN_VULKAN_GUIDE.md` |
| Build the APK | `docs/build/README_BUILD_APK.md` |
| Debug APK crash | `docs/build/DEBUG_APK.md` |
| Shim fast-debug | `docs/build/SHIM_DEBUG_WORKFLOW.md` |
| Device soak checklist | `docs/build/20261217-soak-checklist.md` |
| Memory / mmap audit | `docs/performance/MMAP_BUFFER_AUDIT.md` |
| Tests | `docs/testing/TESTING.md` |
| CI gate / rules | `AGENTS.md` |

## Conventions
`AGENTS.md` is authoritative. Highlights: read a file before editing it, no
mocks/workarounds/avoidance, `thiserror` in library code, synchronous compute
core, GPL-3.0-compatible dependencies only, no new crates without discussion,
conventional lowercase commit types, no AI attribution trailers.
