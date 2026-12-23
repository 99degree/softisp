# 2026-12-24 — Core rlib inventory: what cam-isp and cam-ipa put into `libsoftisp.so`

**Status:** analysis (read-only audit of the worktree; no `cargo build/check/test/clippy` run, no code changed).
**Authoring session:** subagent, worktree `todo-rlib-inventory` / branch `agent-rlib-inventory`, based on `origin/master` `df941316`.
**Committed as:** `docs(architecture): core cam-isp/cam-ipa inventory`.
**Predecessor:** [`20261224-present-layer-split.md`](20261224-present-layer-split.md) §6.7 and the ROADMAP QUEUED STUDY entry "the cam-isp static rlib + rectifier feature in the core needs its own inventory (what the core actually calls vs what the engines duplicate)".

## 0. Mandate and method

The deployed core links `cam-isp` statically (it is an rlib inside `libsoftisp.so`) and every ISP engine is a separate dlopened `.so` that also links `cam-isp`. This study answers, for `anw` (`libsoftisp.so`):

1. what `anw` uses from `cam-isp`, grouped by module, and what each use pulls in;
2. what `anw` uses from `cam-ipa`, and where that content belongs;
3. how big each reachable module is and whether it drags heavy dependencies;
4. what to cut, where to move it, and in what order.

**Method (reproducible, no build needed):**

- **Source size:** `wc -c`/`wc -l` over `cam-rust/cam-isp/src` (175 files) and `cam-rust/cam-ipa/src`. Production size strips `#[cfg(test)] mod tests { … }` blocks (brace matching); the rest is test code.
- **Direct surface:** `grep -rn 'cam_isp::\|cam_ipa::' anw/src`.
- **Transitive reach:** module-graph walk from `anw`'s entry points (`cam_isp::init`, `profile`, `control::isp`, `engine`, `pipeline`, `eis`, `synth_bayer`, plus `cam-ipa`'s imports) over `crate::`/`super::` references. The block set is not guessed: it is the union of block types named in `profile/chain/{head,core,post,tone,display}.rs`.
- **Cross-crate consumers:** `grep cam_isp::<module>` over every workspace crate, to separate "core needs it" from "an engine needs it".
- **Not measured:** the `.so` itself. The only `.so` measurements in this series are the present-layer study's symbol attribution: `cam_isp` 765,440 B, `cam_ipa` 58,804 B of a 7,669,568 B stripped core (26,959,016 B unstripped). This document estimates by code size + reachability and states in §8 exactly what a device-side `llvm-nm` run must confirm.

**Limits:** source reachability is an upper bound on what the linker keeps (`--gc-sections` drops unreferenced functions, but vtable-driven trait objects keep whole impls and codegen-unit granularity can retain neighbours). A module marked "core" below is reachable from a core entry point; a module marked "no" has no core reference at all.

## 1. Headline

- `anw`'s **direct** `cam_isp::` surface is small: 9 module families (`init`, native-window helpers, `controller`, `engine`, `profile`, `pipeline`, `eis`, `synth_bayer`, `error` in tests). But the transitive closure is large: building a profile chain keeps **45 block files (643,658 B)**, the pipeline core types, and the ONNX proto writer in the core.
- **`cam-ipa` is linked into the core only for four legacy C ABI exports** (`softisp_anw_init/start/stop/process_and_present`). No in-repo caller exists: the shim dlsyms only `softisp_anw_cancel_pipeline`/`softisp_anw_debug_command`, and `jni`/`libcamera-ipa` link `cam-ipa` themselves. `cam-ipa` also forces `cam-isp/rectifier` (the `NeuralController` mock-model path) into the core.
- **The CPU engine is registered by `cam_isp::init()`** while `libcam_cpu.so` is also in `engine_loader`'s dlopen list. The core carries a second copy of the CPU engine plus the whole SIMD stack.
- `cam-isp` has **no heavy third-party dependency** (no wgpu/tract/MNN/burn): its deps are `cam-types`, `cam-engine-common`, `serde`, `log`, `thiserror`, `rand`, `cam-native-android`, `libc`, `tempfile`. The payload is its own 2.28 MB of source (48,530 production lines, 73 %).
- **Top 3 cut candidates (source size, not .so bytes):**
  1. **Chain construction** (`profile/chain` + 45 blocks + pipeline core + ONNX proto) ≈ **805 KiB** → move to the engine side;
  2. **CPU engine cluster** (`cpu`, `simd`, `demosaic`, `isp_ops`, `warp`, `stats`, `calibration`, `af`) ≈ **159 KiB** → drop from `init()`, `libcam_cpu.so` already ships;
  3. **`cam-ipa` + neural/rectifier** (`cam-ipa` 56 KiB + `control/neural` 21 KiB + `rectifier_model` 7 KiB) ≈ **84 KiB** → move the legacy C ABI and the neural controller to the IPA/HAL side.

## 2. `anw`'s direct `cam-isp` surface

`grep cam_isp:: anw/src` (non-test unless marked):

| anw site | cam-isp path | cam-isp source it maps to | notes |
|---|---|---|---|
| `app/activity.rs:150` | `cam_isp::init()` | `lib.rs` (`init`) → `cpu.rs` (`register_cpu_engine`), `simd/selector.rs` (`active_backend_name`), `blocks/mod.rs` (`register_builtin_blocks`, a no-op at `blocks/mod.rs:174`) | the only registration seed; engines register right after via `engine_loader` |
| `app/mod.rs:38` → `app/activity.rs:241,259,333` | `cam_isp::{set_native_window, release_native_window}` | `lib.rs` (ANativeWindow acquire/release) | Android window bookkeeping |
| `app/mod.rs:35`, `app/preview.rs:57,284,309` | `cam_isp::controller::IspController` | `control/isp.rs` → `ae`, `awb`, `ccm_engine`, `scene`, `smoothing`, `stats_feed`, `rolling_stats` | the shared 3A state; also read by the worker |
| `app/mod.rs:36`, `app/preview.rs:134,310`, `engine_loader.rs:24,250`, `pipeline.rs:8`, `pipeline_runner/mod.rs:28` | `cam_isp::engine::{IspEngine, select_engine, select_engine_by_name, register_engine, EngineFactory, EngineCapabilities, OutputFormat, ProcessParams, PrepareParams}` | `engine.rs` | the dynamic-engine boundary (trait + registry + params) |
| `app/mod.rs:37`, `app/profile_select.rs:9`, `lib.rs:14` | `cam_isp::profile::PipelineProfile` | `profile/mod.rs`, `profile/types.rs`, `profile/chain*.rs` | chain building is the heavy part (§4) |
| `app/preview.rs:6`, `pipeline_runner/mod.rs:416` (test) | `cam_isp::pipeline::{IspBlock, IspFrame}` | `pipeline/mod.rs`, `types/block.rs`, `types/frame.rs`, `types/mod.rs` | `IspBlock` boxes cross the engine ABI |
| `pipeline_runner/worker.rs:448` | `cam_isp::synth_bayer::bayer_maze` | `synth_bayer.rs` | fake/synthetic camera debug path only |
| `proximity.rs:17` | `cam_isp::eis::{EisEngine, GyroSample}` | `eis.rs` | gyro → warp grid for EIS |
| `pipeline_runner/mod.rs:415-418` (test) | `controller`, `engine`, `error`, `pipeline` | the same modules | test-only |

`cam_ipa` in `anw/src` (all in `lib.rs` unless marked): `lib.rs:13` (`IpaConfig`, `IpaContext`, `IpaFormat`, `MemBuffer`), `lib.rs:261` (`ControlList`), `pipeline_runner/mod.rs:414` (`BufferManager`, `ZeroPolicy`, test).

### 2.1 What the direct uses drag in

- `init()` → `cpu.rs` → `demosaic`, `isp_ops`, `warp`, `stats`, `calibration`, `simd`, `control/af` (through `AfState`). `blocks::register_builtin_blocks()` is empty, so `init()` adds nothing from `blocks`.
- `PipelineProfile::build_blocks/build_aux_blocks/build_stats_only_blocks` → `profile/chain/*` → 45 block files → `pipeline` (compose/validation/block kinds), `onnx::proto`, `tensor_names`.
- `IspController` → `control/isp.rs` + `ae`, `awb`, `ccm_engine`, `scene`, `smoothing`, `stats_feed` + `rolling_stats`.
- `cam-ipa` → `IspController`, `PipelineProfile`, `IspParams`, `engine` and (because `IpaContext` has a `neural_enabled` branch) `NeuralController` → `control/neural.rs` → `rectifier_model.rs`.

## 3. `cam-ipa`

`cam-ipa` is 1,881 lines / 57,214 B (nine modules: `buffer`, `context`, `controller`, `engine_manager`, `error`, `events`, `fence`, `types`, `lib`). It is a thin IPA-layer wrapper: `IpaContext` owns an `EngineManager` (engine + `PipelineProfile` + shared `IspController`), an `IpaController` (3A), optional `NeuralController`, AHB/memfd buffers and a fence/zero-copy policy.

`anw`'s only non-test use is the legacy C ABI in `anw/src/lib.rs`: `softisp_anw_init` constructs `IpaContext`, `softisp_anw_start/stop` drive it, `softisp_anw_process_and_present` runs a frame through it. None of those four symbols has an in-repo caller (the shim uses only `cancel_pipeline` and `debug_command`; `jni` and `libcamera-ipa` depend on `cam-ipa` directly, not through `libsoftisp.so`). The 2026-12-20 single-engine audit already recorded exactly this: finding **N3** "dormant `softisp_anw_init` C ABI" and finding **N2** "registry rectifier unconsumed by anw; neural controller lives inside BurnEngine only" (`docs/overview/ROADMAP.md:41,1186`).

**Verdict:** `cam-ipa` does **not** belong in the display app core. It belongs to the IPA/HAL frontends (`libcamera-ipa`, `jni`, `cli`) that already link it. It is not an engine either: it orchestrates an `IspEngine` + controller + callbacks; an engine crate only implements `IspEngine`. The four C ABI exports should move to a compat library (or be deleted), after which `anw` drops both `cam-ipa` and its `cam-isp/rectifier` feature.

## 4. Quantification

`cam-isp/src` is **2,278,004 B / 66,130 lines** (48,530 production lines, 73 %). Sizes below are KiB (`size // 1024`). "Core" = reachable from an `anw`/`cam-ipa` entry point; "engines" = referenced by `cam-burn`, `cam-tract`, `cam-mnn`, `cam-vulkan`, `cam-cpu` or `cam-rectifier`; "other" = other workspace consumers.

| module | KiB | used by core? | engines/other | recommendation |
|---|---:|---|---|---|
| blocks | 956 | transitively (45 of 68 files constructed) | burn,mnn,tract,vulkan; cam-core | move chain construction (and the blocks it needs) to the engine side |
| control | 179 | yes (3A cluster ≈ 95) | burn,mnn,rectifier,tract,vulkan; app-support | keep the controller cluster; move `analyzer`/`neural`/`exposure`/`tone`/`zone`/`af` only with their owners |
| pipeline | 173 | yes (types/compose/validation/block_kind ≈ 105) | burn,mnn,vulkan; binder,core,types,examples,tests | keep the ABI types; move `builder`/`diff`/`snapshot`/`fusion_patterns` to tooling |
| profile | 138 | yes (data + chain 52) | burn,mnn,tract,vulkan; cli,examples,tests | keep profile data/selection; move `chain/` to engines |
| engine | 62 | yes | burn,cpu,mnn,tract,vulkan; binder,core,types,cli,tests | keep (the dynamic boundary); S3 removes the raw-pointer GPU hooks |
| simd | 58 | only via `init()`→`cpu` | — | move with the CPU engine |
| hdr | 40 | only `HdrError` (via `error`) | — | move to engine/dev crate; keep the error type |
| unified_pipeline | 36 | no | — | move to a dev/tools crate or delete |
| onnx | 32 | only `proto` (blocks) | mnn; examples,fuzz | keep `proto` with the graph builders; move `onnx/mod.rs` graph code to engines |
| postprocess | 32 | no | — | move/delete |
| deshake | 31 | no | — | move to `cam-motion` or delete |
| mnn_io_plan | 31 | no | cam-mnn | move to `cam-mnn` |
| store | 27 | no | — | move/delete |
| cabi | 27 | no (feature off) | — | stays for the `cabi` build only |
| temporal | 27 | no | — | move/delete |
| cpu | 26 | only via `init()` | cam-cpu,mnn,vulkan | move to `cam-cpu`; drop from `init()` |
| scene_generator | 26 | no | — | move/delete |
| isp_ops | 23 | only via `cpu` | — | move with the CPU engine |
| genetic | 17 | no | — | move/delete |
| auto_profile | 15 | no | — | move/delete |
| pipeline_config | 15 | no | — | move/delete |
| pipeline_builder_smart | 15 | no | — | move/delete |
| demosaic | 15 | only via `cpu` | cam-vulkan | move with the CPU engine (or cam-engine-common) |
| regression | 14 | no | — | move/delete |
| npu | 13 | no | — | move/delete |
| manager | 13 | no | — | move to `cam-core` or delete |
| eis | 13 | yes (`proximity`) | — | move to `cam-motion` and consolidate with its `EisStabilizer` |
| isp_params | 13 | **orphan** | — | delete: duplicate of `cam-types/src/isp_params.rs`, not declared in `lib.rs` |
| frame_rate | 11 | no | — | move/delete |
| config | 10 | no | — | move/delete |
| synth_bayer | 10 | yes (fake camera only) | cam-mnn | move to app-support/test-utils |
| predictor | 9 | no | — | move/delete |
| upload_cache | 8 | no | cam-mnn | move to `cam-mnn` |
| calibration | 8 | only via `cpu` | cam-vulkan | move with the CPU engine |
| serializer | 7 | only via `pipeline::builder` | fuzz | move to tooling |
| rectifier_model | 7 | via `cam-ipa` only | — | move to `cam-ipa`/`cam-rectifier` with `neural` |
| lib | 7 | yes | — | keep `init` (shrunk), move window helpers to `cam-engine-common`/`cam-native-android` |
| gpu_watchdog | 7 | no | cam-mnn | move to `cam-mnn` |
| gpu_probe | 6 | no (`cfg(test)`) | — | move to tests |
| fused | 6 | no | cam-mnn | move to `cam-mnn` |
| warp | 6 | only via `cpu` | cam-vulkan | move with the CPU engine |
| controller_api | 6 | via `cam-ipa`/`neural` | — | move with `neural` |
| optimizer | 5 | only via `pipeline::builder` | fuzz | move to tooling |
| stats | 5 | only via `cpu` | mnn,vulkan | move with the CPU engine |
| warp_engine | 4 | no | cam-mnn | move to `cam-mnn` |
| contracts | 3 | no | burn,mnn,rectifier,tract,vulkan | keep as the engine seam, or move to `cam-engine-common` |
| match | 3 | **orphan** | — | delete (not declared in `lib.rs`) |
| error | 2 | yes | mnn,vulkan; binder,core,types | keep (the ABI error type) |
| onnx_startup | 1 | no | mnn,tract | move to the engine crates |
| rolling_stats | 1 | yes (controller) | — | keep |
| runtime_config | 0 | no | mnn,vulkan | move to `cam-engine-common` |
| tensor_names | 0 | yes (blocks) | cam-mnn | keep with the graph builders |
| pipeline_builder / profile_builder | 0 | no | — | delete (dead shims) |

### 4.1 Grouped cut view (source KiB, approximate)

| group | KiB | core link reason |
|---|---:|---|
| chain construction (`profile/chain` 52 + 45 blocks 629 + pipeline core 105 + onnx proto 19) | ≈805 | `anw` builds the block chain it hands to engines |
| builder-only blocks | ≈331 | only `pipeline::builder`, which the core never uses |
| engine-only modules (hdr, unified, postprocess, deshake, mnn_io_plan, cabi, temporal, upload_cache, gpu_watchdog, fused, warp_engine, contracts, onnx_startup, runtime_config) | ≈253 | not referenced by the core (hdr only for `HdrError`) |
| no-consumer modules (manager, auto_profile, pipeline_config, pipeline_builder_smart, frame_rate, scene_generator, genetic, regression, store, npu, predictor, match, config, gpu_probe, profile_builder, pipeline_builder) | ≈195 | no reference anywhere outside cam-isp |
| CPU cluster (cpu, simd, demosaic, isp_ops, warp, stats, calibration, af) | ≈159 | `cam_isp::init()` registers `CpuEngine` |
| controller + 3A (control/isp, ae, awb, ccm_engine, scene, smoothing, stats_feed, rolling_stats) | ≈95 | 3A state used by the worker |
| profile data (`profile/mod.rs` + types) | ≈88 | profile constants and selection |
| pipeline tooling (builder, optimizer, serializer, diff, snapshot, fusion_patterns) | ≈81 | only `pipeline::builder` |
| engine boundary (`engine.rs`) | 62 | the dynamic-engine trait/registry |
| cam-ipa (`cam-rust/cam-ipa/src`) | 56 | legacy C ABI exports |
| neural + rectifier model | ≈28 | `cam-ipa`'s `neural_enabled` branch |
| EIS + synth_bayer | ≈23 | proximity / fake camera |
| ABI types (`error`, plus `isp_params` from cam-types) | 2 | engine trait signatures |

The groups overlap only where noted; the top-level table in §4 is authoritative.

## 5. Genuinely needed at runtime vs engine/test/dev

**Needed by the core at runtime** (the deployed NativeActivity path): `engine` boundary, `pipeline` ABI types, `control::isp` + its 3A math, `profile` data/selection and the chain it builds, `eis`, `synth_bayer` (debug path only), `error`, `isp_params` (from cam-types), `rolling_stats`, `tensor_names`, `onnx::proto`, `rectifier_model`/`neural` (only because `cam-ipa`'s C ABI is exported), `cpu`/`simd`/`demosaic`/`isp_ops`/`warp`/`stats`/`calibration`/`af` (only because `init()` registers the CPU engine).

**Only engines use them:** `contracts`, `onnx_startup`, `runtime_config`, `tensor_names`, `mnn_io_plan`, `upload_cache`, `warp_engine`, `fused`, `gpu_watchdog`, `blocks::gpu_warp`, `blocks::runtime_warp`.

**Only tests/examples/fuzz use them:** `gpu_probe`, `cabi` (feature-gated), `pipeline::builder` consumers, `optimizer`/`serializer` (builder + fuzz).

**No consumer anywhere outside cam-isp:** `manager`, `auto_profile`, `pipeline_config`, `pipeline_builder_smart`, `frame_rate`, `scene_generator`, `genetic`, `regression`, `store`, `npu`, `predictor`, `temporal`, `deshake`, `unified_pipeline`, `postprocess`, `match` (orphan), `isp_params` (orphan), `config`, `profile_builder`, `pipeline_builder`.

## 6. The rectifier feature and the profile/chain code

**Rectifier.** `anw` enables `cam-isp/rectifier`, but uses no rectifier-gated item itself. The only core path into it is `cam-ipa`'s `IpaContext::new` → `NeuralController::with_default_model()` when `neural_enabled` is set (default false, settable by C API callers). The neural inference itself runs in `libcam_rectifier.so`; the core only holds the wrapper and the mock-model generator (`rectifier_model.rs`). Once the C ABI/cam-ipa leaves the core, `anw` can drop the feature; `cam-ipa` and the rectifier plugin keep whatever they need. `cam-rectifier` does not enable the feature today (it uses its own `RectifierEngine`, not `NeuralController`), so no engine depends on it.

**Profile/chain.** All nine profiles are runtime-selectable (`parse_profile_name` in `anw/src/app/profile_select.rs`), so the core must be able to build every chain it may be asked for: the union is 45 block files. Two less invasive options before the full move:

1. **Trim the selectable profiles** to the ones the device actually runs (FUSED and its stats variant, YUV), deleting the demotion targets (`LITE`, `MED`, `HEAVY`, `PRO`, `UNIFIED`, `STATS`) from the core. Needs a policy decision; saves the blocks only those profiles construct.
2. **Move chain construction into the engines** (recommended): change `IspEngine::build` from `(Box<dyn IspBlock>, Vec<Box<dyn IspBlock>>, …)` to a profile descriptor `(PipelineProfile, width, height, bayer_pattern, output_format, …)`. The engine already links cam-isp and already owns the ONNX/MNN graph composition; `anw` then keeps only profile selection and the controller. This is an `ENGINE_ABI_REVISION` bump (currently 6, `cam-types/src/dynamic.rs:210`) and every engine `.so` is rebuilt.

## 7. Cut list

Ordered by dependency; each step is independently landable and leaves the tree buildable. "Core KiB" is source removed from the core's link graph, not measured `.so` bytes.

| # | Cut | Core KiB | Risk | Depends on | Gate |
|---|---|---:|---|---|---|
| C1 | **EIS → `cam-motion`** (consolidate with its `EisStabilizer`/`ImuData`); `anw` depends on cam-motion | 13 (moves) | low | none | fmt; cam-motion + anw lib tests |
| C2 | **`synth_bayer` → `softisp-app-support` or a test-utils crate** (fake-camera path only) | 10 (moves) | low | none | fmt; anw lib tests |
| C3 | **Drop `cpu::register_cpu_engine()` from `cam_isp::init()`**; `libcam_cpu.so` is already in `engine_loader`'s list. `cam-ipa`'s `EngineManager` must get its fallback from `cam-cpu` (tests) or require a registered engine | ≈159 | low–medium: no static fallback if no engine `.so` loads; `cam-ipa` tests | none (do before C4) | fmt; cam-isp rectifier tests; anw lib tests; device smoke |
| C4 | **`cam-ipa` + legacy C ABI out of the core**: move `softisp_anw_init/start/stop/process_and_present` to a compat crate (or delete), drop `cam-ipa` from `anw`, drop `anw`'s `rectifier` feature; `neural`/`rectifier_model` follow `cam-ipa` | ≈84 (cam-ipa 56 + neural 21 + rectifier_model 7) | medium: public C ABI removal; confirm no external users | C3 (cam-ipa's CPU fallback) | fmt; anw ±default checks; clippy `-D warnings`; `cam-ipa` tests |
| C5 | **Chain construction → engines** (`profile/chain`, the 45 blocks, pipeline compose/validation/block kinds, onnx proto): the `IspEngine::build` profile-descriptor ABI above | ≈805 | high: cross-`.so` ABI, all engines rebuilt, device validation | C3/C4 (same files/features) | per-engine clippy+tests; `ENGINE_ABI_REVISION` bump; device frame path |
| C6 | **Pipeline tooling + no-consumer modules out of the core rlib** (`pipeline::{builder,diff,snapshot,fusion_patterns}`, `optimizer`, `serializer`, `unified_pipeline`, `postprocess`, `deshake`, `manager`, `auto_profile`, `pipeline_config`, `pipeline_builder_smart`, `frame_rate`, `scene_generator`, `genetic`, `regression`, `store`, `npu`, `predictor`, `temporal`, `config`, `profile_builder`, `pipeline_builder`): move to a `cam-pipeline-tools`/`cam-core` dev crate or delete | ≈550 | low–medium: ownership decisions; no runtime change | none | fmt; moved-crate tests; anw lib tests |
| C7 | **Engine-only modules to their owners**: `mnn_io_plan`, `upload_cache`, `warp_engine`, `fused`, `gpu_watchdog` → `cam-mnn`; `contracts`, `runtime_config` → `cam-engine-common`; `onnx_startup` → `cam-tract`/`cam-mnn`; `hdr` bulk, `postprocess` leftovers → engine/dev crate | ≈137 | medium: engine crate churn; each engine already links cam-isp | none | per-crate clippy+tests |
| C8 | **Delete the two orphan files** (`isp_params.rs`, `match.rs`) and the dead `pipeline_builder`/`profile_builder` shims | 16 | none (not compiled) | none | fmt; cam-isp tests |

Recommended order: **C8 → C1/C2 → C3 → C4 → C6 → C7 → C5**. C5 is last because it is the ABI-breaking move and should rebase on the settled tree; C3/C4 must precede it so its gate is not entangled with the CPU/rectifier features. C6 and C7 are compile-time/"right owner" wins that need no device run.

**End state if all cuts land:** `anw` no longer depends on `cam-isp` or `cam-ipa`; the engine-facing ABI types and the 3A controller live in `cam-engine-common`/`cam-types`; engines own graph construction; `cam-ipa` serves only HAL frontends; `cam-cpu` owns the CPU engine.

## 8. What a device-side `llvm-nm` run must confirm

The measurement is per-module symbol attribution on the deployed `libsoftisp.so` (the method of the present-layer study):

```bash
llvm-nm --defined-only --print-size --format=posix -C /sdcard/download/libsoftisp.so \
  | rustfilt > symbols.txt   # or llvm-cxxfilt for v0/legacy Rust names
# per cam-isp module (mangled names contain the module path):
grep -E 'cam_isp::(blocks|profile|control|engine|pipeline|cpu|simd|hdr|unified_pipeline)' symbols.txt
grep 'cam_ipa' symbols.txt
```

Specifically confirm:

1. **Chain construction** (`cam_isp::blocks::*`, `profile::chain`, `pipeline::types::compose`/`validation`, `onnx::proto`): if these dominate the 765 KB `cam_isp` total, C5 is the win; if the linker already drops most blocks, C5's payoff is smaller than the source share suggests.
2. **CPU cluster** (`cam_isp::cpu`, `simd`, `demosaic`, `isp_ops`, `warp`, `stats`, `calibration`, `af`): expect ≈1/7 of cam-isp source; measure before C3.
3. **`cam_ipa`** (58,804 B today) and `cam_isp::control::neural`/`rectifier_model`: expect these to vanish after C4.
4. **Dead modules** (`hdr` beyond `HdrError`, `unified_pipeline`, `postprocess`, `deshake`, `manager`, …): if symbols appear, the linker is not GC'ing them and C6/C7 shrink the `.so`; if absent, they are compile-time-only wins.
5. **`cam_isp` total** before/after each cut (the present study's 765,440 B baseline) and the stripped core size (7,669,568 B baseline).

## 9. Follow-ups for the parent (ROADMAP)

1. **C8 quick delete** (orphan `cam-isp/src/isp_params.rs` duplicate, `match.rs`, dead `pipeline_builder.rs`/`profile_builder.rs` shims).
2. **C1 EIS consolidation** into `cam-motion` (two EIS implementations today: `cam-isp::eis::EisEngine` and `cam-motion::EisStabilizer`).
3. **C3 CPU engine out of `cam_isp::init()`** (and `cam-ipa`'s `EngineManager` fallback re-pointed to `cam-cpu`).
4. **C4 legacy C ABI + `cam-ipa` out of `anw`** (drop `anw`'s `rectifier` feature); decide compat-library vs deletion.
5. **C5 engine-owned chain construction** (ABI revision bump; all engines rebuilt).
6. **C6 dev/tools crate for pipeline tooling + no-consumer modules** (needs an owner decision on delete vs keep).
7. **C7 engine-only module re-homing** (`mnn_io_plan`/`upload_cache`/`warp_engine`/`fused`/`gpu_watchdog` → cam-mnn; `contracts`/`runtime_config` → cam-engine-common).
8. **Device `llvm-nm` measurement** per §8 before/after C3–C5 (the only way to turn source estimates into `.so` bytes).
