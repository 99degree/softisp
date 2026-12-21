# Repo modularization plan (intra-unit)

Status: in progress · owner: architecture · created 2026-12-12

This plan covers **modularization inside units** — splitting god files into
small modules with explicit responsibilities. It complements, and does not
replace, the crate-level plans:

- [`MODULARIZATION_PLAN.md`](MODULARIZATION_PLAN.md) — crate boundaries and
  the M1–M22 backlog.
- [`BACKEND_EXTRACTION_PLAN.md`](BACKEND_EXTRACTION_PLAN.md) — M5/M8/M9
  backend sequencing.
- [`ARCHITECTURE.md`](ARCHITECTURE.md) — current overview.
- [`REPO_MODULARIZATION_TASKS.md`](REPO_MODULARIZATION_TASKS.md) — the remaining
  work cut into small, independently committable tasks.
- [`PLATFORM_ISOLATION.md`](PLATFORM_ISOLATION.md) — platform/feature split.

All line counts and ranges below were measured with `wc -l` / `grep -n` on the
tree at the date above (`.tmp/` and `cam-burn/src/generated/` excluded).

---

## 0. Principles

1. **Move code, don't rewrite it.** The first commit for every unit is a pure
   file move (`foo.rs` → `foo/mod.rs`), then one leaf extraction per commit.
   Behaviour changes come only after the structure is stable.
2. **Re-export at the old path.** Every split keeps `pub use` of the moved
   names so no downstream crate changes in the same commit.
3. **Trait objects stay.** `IspBlock` / `IspEngine` remain the extension
   pattern (AGENTS §6). No central block enum, no async runtime.
4. **One reason to change per module.** A module owns one concern: graph
   composition, 3A state, tensor I/O, capture, presentation.
5. **Privacy shrinks, not grows.** Cross-module items get `pub(super)` or
   `pub(crate)`; only genuinely public API stays `pub` and is re-exported.
6. **Keep the tree green.** One unit per branch, the per-crate gate after every
   commit (AGENTS §3).

---

## 1. Verified survey

| file | lines | mixed responsibilities |
|---|---:|---|
| `cam-rust/cam-isp/src/mnnengine.rs` | 3883 | session build + tensor plumbing + controller snapshot + AHB input + output decode + stats readback + staged pipeline |
| `cam-rust/cam-isp/src/pipeline/types.rs` | 2197 | `IspBlock` trait (45 methods) + frame types + `GraphComposer` (~1000 lines) + a dead duplicate `PipelineBuilder` |
| `cam-rust/cam-burn/src/pipeline.rs` | 1963 | tensor spec/inputs + runtime inputs + model selection + execution + decode/rotate/pack |
| `cam-rust/cam-isp/src/pipeline/builder.rs` | 1774 | `PipelineError` + a 74-method fluent builder |
| `cli/src/lib.rs` | 1712 | CLI command surface (not in this plan's first wave) |
| `anw/src/app.rs` | 1606 | activity loop + `Preview` engine/camera lifecycle + presentation + frame stats + geometry helpers |
| `cam-rust/cam-isp/src/profile.rs` | 1568 | profile data (41 fields) + 13 profile consts + fuse flags + opset helpers |
| `anw/src/camera.rs` | 1338 | NDK camera lifecycle + sensor metadata + capture + AHB copy + callbacks |
| `anw/src/pipeline_runner.rs` | 1194 | worker threads + reorder queue + AHB format checks |
| `cam-rust/cam-isp/src/unified_pipeline.rs` | 1223 | unified config + pipeline + engine selection |
| `cam-rust/cam-isp/src/mnn_sys.rs` | 1108 | raw MNN FFI (leave alone) |
| `cam-rust/cam-isp/src/profile_builder.rs` | 885 | `build_blocks` (668 lines) + `build_aux_blocks` (120) + opset helpers |
| `cam-rust/cam-isp/src/controller.rs` | 760 | one `IspController` (63 public fields) + smoothing + AWB/AE/tone/zone/CCM state |
| `cam-rust/cam-isp/src/isp_controller.rs` | 618 | **a second, different `IspController`** (9 fields) |
| `anw/src/presentation.rs` | 384 | viewport math + window target |

Two name collisions stand out and are cheap to fix:

- `crate::controller::IspController` (760 lines, used by engines) vs
  `crate::isp_controller::IspController` (618 lines, used by
  `controller_api.rs`, `neural_controller.rs`, `unified_pipeline.rs`). Two
  types, one name, one crate.
- `pipeline::types::PipelineBuilder` (a 3-method `Vec` wrapper) vs
  `pipeline::builder::PipelineBuilder` (the real 74-method builder). The glob
  `pub use types::*` is shadowed by the explicit `pub use builder::PipelineBuilder`,
  so the `types.rs` one is dead.

---

## 2. Unit plans

### 2.1 `cam-isp/src/mnnengine.rs` (3883)

#### Current structure

| region | lines | what it does |
|---|---:|---|
| type declarations (`ControllerState`, `OutputLayout`, `StagedFinish`, `OutputHome`, `PreparedFrame`, `PendingStats`, `PreparedMeta`, `MnnBackend`, `InputMode`, `MnnEngine`) | 27–410 | engine state + per-frame borrow types |
| `Drop for MnnEngine` | 411–418 | drops pool before interpreter |
| `impl MnnEngine` config/accessors/build helpers | 420–1976 | setters, watchdog, factory registration, benchmark model, **`set_extra_inputs` 1115–1905 (~790 lines)**, vignetting gain map |
| `chain_has_fused_op*` | 1977–1996 | chain introspection |
| `impl IspEngine` | 1997–2359 | `build` 2017–2355 (~339 lines), `process` wrapper |
| `impl MnnEngine` staged path | 2360–3724 | `prepare` 2362–2719 (~358), `run_prepared` 2721–3489 (~769), `finish` 3492–3678 (~187), `process_staged`, `process` |
| tests (MNN + GPU only) | 3726–3883 | gated `#[cfg(all(test, feature = "mnn"))]` |

The mixing is explicit: `prepare` resolves 3A precedence, computes tone/gamma
scaling and input scale; `run_prepared` binds AHB input, uploads every parameter
family, runs the session, decodes output; `finish` reads stats tensors; and the
tensor plumbing (`set_extra_inputs`) lives a thousand lines away from the
inference that uses it.

#### Target structure

```
cam-rust/cam-isp/src/mnnengine/
  mod.rs          // MnnEngine struct, ctors, accessors, Drop, IspEngine impl (delegates)
  config.rs       // EngineConfig + StatsCadence
  probes.rs       // ProbeOnce
  layout.rs       // InputMode, OutputLayout, OutputHome, PreparedMeta, derive_output_layout()
  params.rs       // ControllerState, FrameParams, FrameParamsBuilder
  input.rs        // FrameInput: AHB rebind, lane split, widening
  tensors.rs      // TensorBinder + per-family param writers
  output.rs       // OutputDecoder, StagedFinish, PendingStats
  stats.rs        // StatsTap
  session_build.rs// IspEngine::build body (factory defaults, session resize, input mode)
  staged.rs       // prepare(), run_prepared(), finish(), process_staged(), process()
```

| type / trait | responsibility (one line) | owns |
|---|---|---|
| `EngineConfig` | tunables that do not change per frame (`fp16_storage`, `preserve_input_type`, `normalizes_at_input`, `ahb_input_rebind`) | scalar fields only |
| `StatsCadence` | `interval` + `countdown: AtomicU32` + `enabled: AtomicBool`; `should_measure()` / `mark_measured()` | the cadence policy |
| `ProbeOnce` | one `AtomicBool` + a name; `fn report(&self, msg: impl FnOnce())` logs once | replaces the 7 `*_REPORTED` statics |
| `FrameParams<'a>` | resolved per-frame values: `ccm`, `tone: Cow<'a, ToneParams>`, `bayer`, `awb`, `input_scale`, `exposure_gain` | borrowed or owned params |
| `FrameParamsBuilder` | precedence `ProcessParams override > controller snapshot > profile defaults`; `fn resolve(&IspController, &ProcessParams) -> FrameParams` | snapshot logic only |
| `FrameInput<'a>` | binds the frame tensor, re-acquires AHB after a device-pointer change, splits/widens lanes, verifies the AHB flag before inference | input tensor + scratch buffers |
| `TensorBinder<'a>` | looks up pooled tensors by prefix, queues writes by name, uploads each tensor once; delegates families to `ParamWriter` | upload cache |
| `ParamWriter` (internal trait) | one parameter family: `fn targets(&self) -> &'static [&'static str]`, `fn write(&self, binder: &mut TensorBinder<'_>, p: &FrameParams<'_>)` | implemented by `CcmWriter`, `ToneWriter`, `BayerWriter`, `WarpWriter`, `VignettingWriter`, `MiscWriter` |
| `OutputDecoder` | turns the output tensor into bytes for `packed_u32` / `packed_display` / raw modes; owns `OutputLayout` | output format decision |
| `StatsTap` | reads the stats tensors after inference and returns `Option<[f32; 24]>` calibration stats | stats tensor names + readback |
| `StagedRun<'a>` | `prepare` result + session slot guard; consumed by `run_prepared`/`finish` | per-frame lifetime |

Ownership: `MnnEngine` owns `EngineConfig`, `SessionPool`, `Arc<Mutex<IspController>>`,
`GpuWatchdog`, `OutputBufferPool` and the scratch buffers. `staged.rs` borrows
`&MnnEngine` and constructs one `FrameParamsBuilder`, `FrameInput`,
`TensorBinder`, `OutputDecoder` and `StatsTap` per frame; none of them owns the
engine. The only public trait stays `IspEngine`; `ParamWriter` is
`pub(super)`.

#### Migration steps

1. `mkdir mnnengine && git mv src/mnnengine.rs src/mnnengine/mod.rs`. Gate.
2. Move leaf types with no logic into `layout.rs` (`InputMode`, `OutputLayout`,
   `OutputHome`, `PreparedMeta`, `derive_output_layout`) and `output.rs`
   (`StagedFinish`, `PendingStats`). `mod layout; pub use layout::*;` in
   `mod.rs`. Gate.
3. Move the 7 `*_REPORTED` statics into `probes.rs` as `ProbeOnce` values,
   replacing each `if !X.swap(true, ...)` with `X.report(|| ...)`. Gate.
4. Move `ControllerState` into `params.rs`, then extract `FrameParamsBuilder`
   from the top of `prepare` by cutting the precedence block into
   `resolve()`. `prepare` keeps calling it with the same inputs; existing
   engine tests are the safety net. Gate.
5. Move `set_extra_inputs` into `tensors.rs` as `impl MnnEngine`, then peel one
   `ParamWriter` family per commit (CCM → tone → bayer/AWB → warp → vignetting).
   Each peel keeps the same write order. Gate after each.
6. Move `prepare` / `run_prepared` / `finish` / `process_staged` / `process`
   into `staged.rs`. `PendingStats` fields are destructured in `finish`, so
   both stay in `output.rs`/`staged.rs` or the fields become `pub(super)`.
7. Move the `IspEngine::build` body into `session_build.rs`, leaving the trait
   method as a delegate.
8. Move tests to `mod tests` in `mod.rs` (or a `tests.rs` submodule) with
   `use super::*;` plus `use crate::mnnengine::tensors::*;`.

#### Risks

- **41 `cfg(feature = "mnn")` sites.** Every new file needs its own cfg
  attributes; a missing one compiles under default features and breaks under
  `--all-features`. Always run the `mnn` build where the MNN libs are present.
- **Privacy.** Rust privacy is per module: a sibling module cannot see another
  sibling's private fields. `PreparedFrame<'a>`, `PendingStats<'a>` and
  `PreparedMeta` fields must become `pub(super)` if they are used outside the
  file that defines them. Prefer keeping a type and its accessor together.
- **Lifetimes.** `PreparedFrame<'a>` and `PendingStats<'a>` borrow the session;
  moving them must not introduce a second borrow of `&self` across the FFI
  call.
- **Tests need GPU + MNN.** The in-file tests are `#[ignore]`-style hardware
  tests; they will not run in Termux CI, so clippy plus `--features rectifier`
  build is the real gate for most commits.

---

### 2.2 `profile.rs` (1568) + `profile_builder.rs` (885)

#### Current structure

- `profile.rs`: rotate constants 9–14, `DemosaicQuality` 18–29, `PipelineLevel`
  30–41, `PipelineProfile` 42–203 (**41 public fields**), `BRIDGE_IDENTITIES`
  204, `FuseStages` 207–258 (11 flags), `impl FuseStages` 259–336,
  `impl PipelineProfile` 337–1027 (13 associated consts `LITE`…`YUV`, `ALL`,
  getters, `with_*` builders), tests 1028–1568.
- `profile_builder.rs`: `impl PipelineProfile` 13–850 — `tone_opset_mode`,
  `tone_lut_opset_mode`, `display_opset_mode`, **`build_blocks` 51–718
  (~668 lines)**, `build_aux_blocks` 719–839 (~120), `block_count`,
  `node_estimate`, tests 851–885.

Profile data and chain construction are already in two files, but both are
`impl PipelineProfile`, so the type has ~30 methods spanning data, opset and
graph building, and `build_blocks` is a single 668-line function.

#### Target structure

```
cam-rust/cam-isp/src/profile/
  mod.rs        // re-exports: every current `crate::profile::*` name
  types.rs      // PipelineLevel, DemosaicQuality, RotateMode, InputKind
  profile.rs    // PipelineProfile data + FuseStages + getters + with_* builders
  catalog.rs    // ProfileCatalog / ProfileId + the associated consts
  opset.rs      // OpsetPlan
  chain.rs      // ChainContext, ChainBuilder + stage functions (was build_blocks)
  aux.rs        // aux chain (was build_aux_blocks)
```

| type | responsibility | relation |
|---|---|---|
| `RotateMode(i32)` | orientation newtype; `NONE`, `ROT90`… + `from_sensor_orientation(i32)` | replaces the 6 `ROTATE_*` i32 consts; keep them as deprecated aliases |
| `InputKind { Raw, Yuv }` | typed replacement for `input_type: &'static str` | `PipelineProfile::input_kind()` |
| `ProfileId` | stable enum for the named profiles | `ProfileCatalog::get(id)` |
| `ProfileCatalog` | the only place that knows all named profiles | owns the associated consts (`impl PipelineProfile { pub const LITE … }` can stay in `catalog.rs`) |
| `OpsetPlan` | per-stage `BlockOpsetMode` derived from `opset_mode` + `FuseStages` | `fn plan(&PipelineProfile) -> OpsetPlan` |
| `ChainContext` | geometry + profile for one build: `target_width`, `sensor_height`, `bayer_pattern` | passed to every stage |
| `ChainBuilder` | ordered `Vec<Box<dyn IspBlock>>` with `push`; `fn build(&mut self, ctx)` | owns the block list |
| stage fns (`raw_head`, `bayer_stages`, `stats_stages`, `rgb_stages`, `tone_stage`, `display_stage`, `tail`) | one function per pipeline region, each pushing its blocks in the same order as today | called by `ChainBuilder::build` |

A `trait ChainStage { fn enabled(&self, p: &PipelineProfile) -> bool; fn push(&self, out: &mut Vec<Box<dyn IspBlock>>, ctx: &ChainContext); }`
is possible, but ordering between stages is load-bearing and interleaved. Start
with ordered free functions; introduce the trait only if the stage list becomes
data-driven (M22 in the crate plan).

#### Migration steps

1. Split into `profile/{mod,types,profile}.rs`, re-export everything from
   `mod.rs`. No call site changes. Gate.
2. Move `profile_builder.rs` to `profile/chain.rs`; keep `pub mod profile_builder`
   as `pub use crate::profile::chain::*;` (no in-tree user imports it directly,
   but it is public API). Gate.
3. Cut `build_blocks` into stage functions one region per commit, in the exact
   current order. Rely on `test_profile_block_counts_are_stable`,
   `test_build_blocks_lite/heavy`, `test_fused_chain_validates_and_composes`.
4. Extract `OpsetPlan` from the three `*_opset_mode` methods; keep the methods
   as thin wrappers.
5. Add `RotateMode` and `InputKind` with deprecated/old accessors; migrate call
   sites gradually.
6. Move the 13 associated consts to `catalog.rs` (associated consts can live in
   any `impl` block for the type).

#### Risks

- **41 public fields, ~48 direct field reads** across the workspace. Do **not**
  regroup fields into sub-structs in the first wave; that touches every profile
  literal and every reader. Group physically with section comments and add
  accessors first.
- `PipelineProfile` is `Copy` with `&'static str` fields; keep it `Copy`.
- Tests in `profile.rs` call `build_blocks`; they move with the code or become
  integration tests.

---

### 2.3 `cam-isp/src/pipeline/` (`types.rs` 2197, `builder.rs` 1774, `traits.rs` 98, `base.rs` 100)

#### Current structure

- `types.rs`: `FramePhaseTimings` 33–89, `IspAuxOutput` 90–153, `IspFrame`
  154–196, `ExternalBuffer` 197–207, `impl IspFrame` 234–280, **`IspBlock`
  trait 281–549 (~269 lines, ~45 methods)**, `BlockOpsetMode` 550–577, dead
  `PipelineBuilder` 578–608, `GraphComposer` 609–1644 (~1035 lines: compose,
  wiring, validation, reports, FLOP/memory estimates), tests 1645–2197.
- `builder.rs`: `PipelineError` 33–70, `PipelineBuilder` 71–1211 (74 methods),
  tests 1212–1774.
- `traits.rs`: `ProcessPipeline`, `BuildablePipeline`, `SerializedPipeline`,
  `PipelineConfigCommon`.

#### Target structure

```
cam-rust/cam-isp/src/pipeline/
  mod.rs          // re-exports only (no logic)
  frame.rs        // FramePhaseTimings, IspAuxOutput, IspFrame, ExternalBuffer
  block.rs        // IspBlock trait, BlockOpsetMode
  stats.rs        // PipelineStats
  traits.rs       // ProcessPipeline, BuildablePipeline, SerializedPipeline, PipelineConfigCommon
  builder.rs      // PipelineBuilder + PipelineError
  base.rs         // EnginePipeline
  composer/
    mod.rs        // GraphComposer facade (same public methods)
    compose.rs    // compose_from_vec*, compose, compose_auto/full(_at)
    wiring.rs     // walk_chain, wire_blocks(_with_identities), resolve_aliases, elide_noops, auto_fuse
    validate.rs   // validate_pipeline, check_extent_monotonicity, validate_with_fixes
    report.rs     // pipeline_report, pipeline_summary, *_estimate, compose_report
  block_kind.rs
  fusion_patterns.rs
  snapshot.rs
  diff.rs
  validation.rs
```

| item | responsibility |
|---|---|
| `GraphComposer` (facade in `composer/mod.rs`) | same public associated fns, delegating to the submodules |
| `composer::wiring` | graph-link/alias/noop normalisation |
| `composer::validate` | structural validation and extent monotonicity |
| `composer::report` | human-readable reports + FLOP/memory estimates |
| `IspBlock` (in `block.rs`) | unchanged trait, just moved |

#### Migration steps

1. Delete the dead `PipelineBuilder` in `types.rs` 578–608 after confirming no
   `types::PipelineBuilder` path is used (currently only
   `pipeline::PipelineBuilder` is imported). Gate.
2. Split `types.rs` with `#[path]`-free modules: move frame types to
   `frame.rs`, `IspBlock`/`BlockOpsetMode` to `block.rs`, `PipelineStats` to
   `stats.rs`; `mod.rs` re-exports `pub use frame::*; pub use block::*;`.
3. Split `GraphComposer` by moving whole method groups to `composer/*.rs` as
   `impl GraphComposer` blocks; the facade re-exports nothing new, all methods
   stay associated fns on the same type.
4. Leave `builder.rs` alone in this wave (it is large but cohesive: one fluent
   builder). Optional later: group its methods by stage family with section
   comments.

#### Risks

- `IspBlock` is the extension boundary for every block and for `cam-burn`; move
  it verbatim, no method renames.
- `GraphComposer` is used from `cam-burn/build.rs` and examples; keep every
  public method signature.
- `pipeline/mod.rs` currently has `pub use types::*` and `pub use builder::PipelineBuilder`;
  after the split the glob must not reintroduce a second `PipelineBuilder`.

---

### 2.4 The controller family (`controller*.rs`, `ae`, `af`, `ccm_engine`, `scene`, `neural_controller`)

#### Current structure

- `controller.rs` 760: `SmoothingMode` 15–32, `IspController` 33–171
  (**63 public fields**), `Default` 172–177, orchestration 178–432,
  `guard_awb_gains` 433–451, tests 452–760. It owns AWB, AE, tone, zone, CCM,
  LSC and smoothing state in one flat struct.
- `isp_controller.rs` 618: a **second** `IspController` (9 fields) that
  analyses an `IspFrame` and produces `IspParams`; implementing
  `ControllerApi` in `controller_api.rs`.
- `controller_awb.rs` 278, `controller_exposure.rs` 118, `controller_tone.rs`
  176, `controller_zone.rs` 180, `ae.rs`, `af.rs` 586, `ccm_engine.rs` 820,
  `scene.rs`, `neural_controller.rs` 624.
- 93 direct field accesses to the big `IspController` across the workspace.

#### Target structure

```
cam-rust/cam-isp/src/control/
  mod.rs        // ControllerApi, Controller enum, re-exports
  isp.rs        // IspController composition (keeps public fields in phase 1)
  smoothing.rs  // SmoothingMode, Smoothed<f32>, frame_count
  awb.rs        // AwbState: targets, gains, running means, CCT prior; update()
  exposure.rs   // ExposureState: histogram AE, gain
  tone.rs       // ToneState
  zone.rs       // ZoneState
  ccm.rs        // CcmState (wraps ccm_engine::select_ccm)
  scene.rs      // SceneCategory classification
  neural.rs     // NeuralController
  analyzer.rs   // renamed from isp_controller.rs (see step 1)
```

| type | responsibility | relation |
|---|---|---|
| `IspController` | orchestrator: `update_from_hardware` / `update_from_onnx` call the sub-states in order | owns `AwbState`, `ExposureState`, `ToneState`, `ZoneState`, `CcmState`, smoothing |
| `AwbState` | neutral targets, gains, channel means, CCT estimate | `awb.rs`; `guard_awb_gains` lives here |
| `ExposureState` | histogram-driven AE gain | `exposure.rs` |
| `ToneState` | contrast/brightness/gamma from tone stats | `tone.rs` |
| `ZoneState` | multi-zone illuminant stats | `zone.rs` |
| `CcmState` | CCM selection/clamping | `ccm.rs` |
| `FrameAnalyzer` | the current `isp_controller.rs` type, renamed | implements `ControllerApi` |

#### Migration steps

1. **Rename the collision first**: `isp_controller::IspController` →
   `FrameAnalyzer`. Update `controller_api.rs`, `neural_controller.rs`,
   `unified_pipeline.rs`. This is a compile-driven rename with no behaviour
   change. Gate.
2. Create `control/` with `mod.rs` re-exporting the existing names; `git mv`
   files in one at a time (`controller.rs` → `control/isp.rs`, etc.), keeping
   `pub use` aliases at the old paths for one release.
3. Move methods out of `impl IspController` into `impl AwbState`,
   `impl ExposureState`, … while the fields stay in `IspController` and are
   passed as `&mut` arguments. Gate after each group.
4. Introduce sub-struct fields and accessor methods; keep the old public
   fields as accessors. Migrate the 93 call sites crate by crate
   (`cam-isp` → `cam-burn` → `cam-ipa` → `anw` → examples).
5. Make the fields private only after the call sites are migrated.

#### Risks

- 63 public fields and 93 external reads make this the highest-churn unit.
  Do it last, or behind accessors.
- `IspController` is shared by MNN and Burn engines through
  `Arc<Mutex<…>>`; changing its layout does not change that contract.
- `controller_api.rs`'s `Controller` enum is public API for
  `UnifiedPipeline`.

---

### 2.5 `anw/` (`app.rs` 1606, `camera.rs` 1338, `pipeline_runner.rs` 1194, `presentation.rs` 384)

`anw` is the app shell (`softisp-anw`, lib name `softisp`).

#### Current structure

- `app.rs`: constants 43–105, helpers 105–369 (`post_ccm_downscale`,
  `rotate_mode_from_sensor_orientation`, `gcd`, `cpu_bytes_for_presentation`,
  `PresentSource`, `repaint_allowed`, `log_build_resources`, `alpha_max`,
  `bgra_word_hex`, `frame_stats`, `planar_rgb_stats`, `present_frame`,
  `LastFrame`), `Preview` 371–1037 (`new` 400–633, `ensure_camera` 650–716,
  `render_once` 717–952, `repaint_last` 953–982, `Drop` 983–1037), engine
  constants/selection 1038–1125, `android_main` 1127–1398, `storage_note`
  1399–1424, tests 1425–1606.
- `camera.rs`: statics/consts 22–101, `SensorInfo` 103–142, `CameraSession`
  146–891 (open, sensor metadata, capture, `next_frame`, `copy_pixels`,
  `direct_ahb_usable`, `Drop`), `RawFrame` 926–958, `ImageGuard` 959–974,
  metadata/callbacks 975–1225, tests 1226–1338.
- `pipeline_runner.rs`: `PipelineHandle` 33–96, `WorkerShared` 97–124,
  `PipelineRunner` 125–268, **`worker_loop` 273–868 (~597 lines)**,
  AHB format helpers 869–890, tests 891–1194.

#### Target structure

```
anw/src/
  lib.rs              // module list only
  activity.rs         // android_main, lifecycle, storage_note (re-export as `app`)
  preview.rs          // Preview, render_once, repaint_last, ensure_camera
  present.rs          // PresentSource, Presenter trait, present_frame, repaint_allowed
  frame_stats.rs      // re-export of cam-engine-common::frame_stats
  geometry.rs         // re-export of cam-engine-common::geometry
  engine_select.rs    // ENGINE_NAME consts, engine_needs_ahb_output, ...
  camera/
    mod.rs            // CameraSession lifecycle + accessors
    sensor.rs         // SensorInfo, CaptureSize, capabilities
    metadata.rs       // entry_i32/u8, has_raw_capability, raw_capture_sizes, cfa_to_bayer
    callbacks.rs      // device/session callbacks, FATAL_CAMERA_ERROR, LAST_FRAME_MS
    capture.rs        // start_capture, next_frame, copy_pixels, direct_ahb_usable
    frame.rs          // RawFrame, ImageGuard, AhbRef
  pipeline_runner/
    mod.rs            // PipelineHandle, PipelineRunner, WorkerShared
    worker.rs         // worker_loop split into capture/process/enqueue/present/drain
    reorder.rs        // BTreeMap reorder queue
    ahb_format.rs     // AHARDWAREBUFFER_FORMAT_RAW16, mnn_input_ahb_supported, ahb_format
```

| trait / type | responsibility | implementations |
|---|---|---|
| `SensorSource` | `fn info(&self) -> &SensorInfo`, `fn next_frame(&mut self) -> CamResult<Option<RawFrame>>` | `CameraSession`, `SyntheticSource` (tests) |
| `Presenter` | `fn present(&mut self, frame: PresentFrame<'_>, target: &WindowTarget<'_>) -> Result<(), String>` | `WindowPresenter` (CPU blit), `AhbPresenter` (zero-copy) |
| `Preview` | owns `Box<dyn SensorSource>`, `Box<dyn Presenter>`, `PipelineRunner`; event loop only | — |
| `ReorderQueue` | sequence-numbered `BTreeMap` with a bounded window | used by `worker.rs` |
| `WorkerShared` | cancellation + camera mutex + engine handles | unchanged |

#### Migration steps

1. Create `frame_stats.rs`, `geometry.rs`, `present.rs`; move the pure helper
   functions verbatim. `app.rs` keeps `pub use` so `pipeline_runner.rs`'s
   `crate::app::{raw_stats, ...}` imports still work. Gate with
   `cargo clippy -p softisp-anw --all-features --no-deps -- -D warnings`.
   (`frame_stats` and `geometry` have since moved to `cam-engine-common`;
   `anw` re-exports them under the same names.)
2. Move `Preview` into `preview.rs`, then extract `present_frame` behind the
   `Presenter` trait (one impl per current branch).
3. Split `camera.rs` into `camera/` by moving `metadata`/`callbacks`/`frame`
   first (no ownership changes), then `capture`, then the session lifecycle.
   Preserve field declaration order in `CameraSession` so `Drop` order is
   unchanged.
4. Split `worker_loop` into named functions (`capture_one`, `process_one`,
   `enqueue_result`, `drain_ready`, `present_ready`) without changing the
   channel topology; move the reorder map into `ReorderQueue`.
5. Introduce `SensorSource`/`Presenter` and remove the engine
   `downcast_mut` calls from `app.rs`/`pipeline_runner.rs` (crate plan M10/M13)
   only after the structure is stable.

#### Risks

- **`app.rs` and `camera.rs` are WIP files.** Coordinate before touching them;
  do move-only commits and never rename public items without a re-export.
- Raw pointers, `Drop` impls and AHB lifetimes (`ImageGuard`, `AhbRef`) make
  reordering fields a real bug risk. Move whole structs with their fields.
- Android-only target: no host test run; clippy is the gate, plus an on-device
  smoke test through the shim when the runtime path changes.
- `android_main` is the cdylib entry point; keep the symbol and the `app`
  module name via re-export.

---

### 2.6 `cam-burn/src/pipeline.rs` (1963)

#### Current structure

Header/generated includes 1–45, constants 46–73, `PipelineKind` 74–123,
`TensorSpec`/`Inputs` 124–256, `RuntimeInputs` 257–297, `tensor_key` /
`decode_spec` / `shape` 298–403, chain helpers 404–444, `detect_kind` 445–480,
`PipelineModel` 481–508, `RuntimeContext` 509–539, `OutputTensors` 540–547,
`impl BurnPipeline` 548–1177 (~630: `context` 869, `frame_tensor` 969,
`decode` 1018), `DecodedRgb`/`RotateStep`/`rotate_frame` 1178–1255,
`decode_rgb` 1256–1407, `pack_u8` 1408–1455, `f32_to_f16` 1456–1483,
`apply_runtime_inputs` 1484–1674 (~190), `impl RuntimeContext` 1675–1685,
tests 1686–1963.

#### Target structure

`pipeline` is a private module (`mod pipeline;` in `lib.rs`), so this split
carries no public-API risk:

```
cam-rust/cam-burn/src/pipeline/
  mod.rs      // re-exports
  kind.rs     // PipelineKind, detect_kind, canonical_blocks, canonical_chain_ids
  spec.rs     // TensorSpec, Inputs, tensor_key, decode_spec, shape
  runtime.rs  // RuntimeInputs, RuntimeContext, OutputTensors, apply_runtime_inputs
  model.rs    // PipelineModel
  exec.rs     // impl BurnPipeline: context, frame_tensor, decode
  decode.rs   // DecodedRgb, RotateStep, rotate_frame, decode_rgb, pack_u8, f32_to_f16
  chain.rs    // chain_blocks, chain_ids
```

#### Migration steps

1. `git mv pipeline.rs pipeline/mod.rs`; gate with `cargo build -p cam-burn`.
2. Move `decode.rs` helpers first (pure functions, exercised by
   `decodes_every_output_format`), then `spec.rs`, `runtime.rs`, `kind.rs`,
   `exec.rs`.
3. Leave `generated/` untouched.

#### Risks

- Generated modules are included with `#[path]`; keep the include lines in
  `mod.rs` or move them with the code that uses them.
- Burn backend features (`vulkan`, `wgpu`, `cpu`) gate tensor construction;
  split along existing `cfg` boundaries rather than across them.

---

## 3. How to modify the code (the green loop)

For every unit:

```bash
# 1. Structure-only commit: move the file into a directory, no edits.
mkdir -p path/to/unit && git mv path/to/unit.rs path/to/unit/mod.rs
cargo fmt --all -- --check

# 2. One extraction per commit: cut a leaf module, add `mod x; pub use x::*;`.
#    - new file starts with `use super::*;` to inherit the parent's imports
#    - cross-module items get `pub(super)` (never `pub` unless re-exported)
cargo clippy -p <crate> --lib <features> -- -D warnings

# 3. Behaviour check for the crate under change.
cargo test -p cam-isp --lib --features "rectifier" --no-fail-fast
cargo test -p cam-types --lib --no-fail-fast

# 4. MNN / Android paths where available.
cargo test -p cam-mnn --lib --no-fail-fast   # needs the MNN libs (MNN_DIR / LD_LIBRARY_PATH)
cargo clippy -p softisp-anw --all-features --no-deps -- -D warnings

# 5. Commit. Repeat from (2).
```

The full gate in AGENTS §3 is required before an upstream/release changeset;
focused checks are enough for a local moving-code branch, as AGENTS allows.

Rules for the loop:

- **Extract module → move code → re-export → gate.** Never combine a move and
  a logic change in one commit.
- Keep a `//!` module doc on every new file stating its one responsibility.
- Keep the old path working: `pub use new::Thing;` at the old location.
- If a file's tests reference private items, move the tests with the code
  (`#[cfg(test)] mod tests` in the same file) rather than widening visibility.
- If a move cannot keep the tree green in one commit, the unit is too big:
  split it into smaller moves.

---

## 4. What not to change

These are load-bearing contracts (AGENTS §4, §6, §8):

1. **`IspBlock` / `IspEngine` trait objects.** Do not replace them with a
   central block enum or a closed sum type. Adding supertraits is a separate,
   optional refactor (see §7).
2. **Zero-copy buffer contract.** AHB import/export, CMA/memfd buffers and the
   "no host copy on the fast path" rule stay exactly as they are. A module move
   must not introduce an intermediate `Vec` copy.
3. **Three-stage ONNX → MNN isolation.** Build (pure Rust) / convert
   (`MNNConvertDeps`) / inference (no converter lib) stay separate; no
   persistent model files in release builds.
4. **Feature flag names and meanings** (`rectifier`, `mnn`, `direct_vulkan`,
   `burn`, `burn-vulkan`, `burn-wgpu`) and their precedence.
5. **Public module paths** used by other crates, until a re-export is in place.
6. **Generated code** (`cam-burn/src/generated/`) and raw FFI (`mnn_sys.rs`,
   `direct_vulkan_sys.rs`).
7. **No async runtime** in the compute path; no new crates without discussion.

---

## 5. Risks (summary)

| risk | where | mitigation |
|---|---|---|
| feature-gated code splits across files | `mnnengine.rs` (41 cfg sites), `anw` | carry cfg attributes into each new file; gate under `--all-features` where the toolchain allows |
| privacy changes | every split | `pub(super)` first, `pub` only with re-export; prefer accessors |
| Drop order / raw pointers | `anw/camera.rs`, `mnnengine` pool | move whole structs with fields; no field reordering |
| WIP files | `anw/src/app.rs`, `anw/src/camera.rs` | coordinate, move-only commits, no symbol renames |
| name collisions | two `IspController`, two `PipelineBuilder` | rename first (`FrameAnalyzer`), delete the dead builder |
| public API drift | `cam-isp` consumed by `cam-burn`, `cam-ipa`, `anw`, `cli` | keep `pub use` shims for one release |
| tests need GPU/MNN | `mnnengine.rs`, `cam-burn` | clippy + `--features rectifier` are the real gate; hardware tests stay ignored |
| large churn in control | 63 fields / 93 reads | do last; accessor-first migration |

---

## 6. Quick wins (low risk, high readability)

1. **Delete the dead `PipelineBuilder`** in `pipeline/types.rs` 578–608
   (shadowed by `builder.rs`).
2. **Rename `isp_controller::IspController` → `FrameAnalyzer`** to remove the
   two-types-one-name collision.
3. **Collapse the 7 `*_REPORTED` statics** in `mnnengine.rs` into a
   `ProbeOnce` type.
4. **Move the pure helpers out of `anw/app.rs`** into `frame_stats.rs`,
   `geometry.rs`, `present.rs` (no ownership, no cfg). `frame_stats` and
   `geometry` now live in `cam-engine-common` and are re-exported.
5. **Split `mnnengine.rs` leaf types** into `layout.rs` / `output.rs` (no
   logic changes).
6. **Replace `ROTATE_*` i32 constants** with a `RotateMode` newtype while
   keeping the old consts as aliases.
7. **Group `IspController`'s 63 fields** with section headers and add getters
   before any structural change.
8. **Add `//!` docs and a responsibility line** to every module touched; the
   repo already uses rich module docs, keep that style.
9. **`cargo fmt` after every move** and never mix formatting with a move.
10. **Delete the duplicate `MnnEngine::process`** if the staged one can be the
    only implementation after the split (verify both are reachable first).

---

## 7. Bigger refactors (after the moves)

| # | refactor | unit | risk |
|---|---|---|---|
| B1 | `FrameParamsBuilder` + `TensorBinder` + `StatsTap` decomposition | `mnnengine` | medium (FFI, cfg) |
| B2 | Stage-based `ChainBuilder` for profile construction | `profile` | medium (block order is load-bearing) |
| B3 | `GraphComposer` split into compose/wiring/validate/report | `pipeline` | low (pure Rust) |
| B4 | Control state composition (`AwbState`, `ExposureState`, …) + 93-site migration | `control` | high (public fields) |
| B5 | `Preview` decomposition + `SensorSource` / `Presenter` traits + remove engine downcasts | `anw` | high (WIP, raw FFI) |
| B6 | Split `worker_loop` into capture/process/reorder/present | `anw` | medium (threading) |
| B7 | `IspBlock` supertrait split (`BlockIdentity` + `BlockLinks` + `BlockGraph` + `BlockParams`) | `pipeline` | high (every block impl) |
| B8 | Typed ONNX node IR instead of `nodes(): Vec<Vec<u8>>` | `pipeline` | high (crate plan M17) |

Recommended order: quick wins → `pipeline` (B3) → `profile` (B2) →
`mnnengine` (B1) → `cam-burn` → `anw` (B6, then B5) → `control` (B4).
`IspBlock` supertraits (B7) only with a dedicated design doc.

---

## 8. Verification matrix

| unit | fmt | clippy | tests |
|---|---|---|---|
| `cam-isp/pipeline`, `profile` | yes | `cargo clippy -p cam-isp --lib --features rectifier -- -D warnings` | `cargo test -p cam-isp --lib --features rectifier` |
| `cam-mnn/*` (ex-`cam-isp/mnnengine`) | yes | `cargo clippy -p cam-mnn --lib -- -D warnings` | `cargo test -p cam-mnn --lib` (needs the MNN libs) |
| `cam-isp/control` | yes | same | same + `cam-burn`, `cam-ipa` builds |
| `cam-burn/pipeline` | yes | `cargo clippy -p cam-burn -- -D warnings` | `cargo test -p cam-burn` |
| `anw/*` | yes | `cargo clippy -p softisp-anw --all-features --no-deps -- -D warnings` | on-device shim smoke test |

Every commit: `cargo fmt --all -- --check`. Per-crate clippy loops follow
AGENTS §3.

---

## 9. Change log

| date | change |
|---|---|
| 2026-12-12 | Plan created from a measured survey of the largest units; intra-unit scope defined against the existing crate-level plans. |
| 2026-12-14 | §2.5 started: `anw` helpers split into `frame_stats`/`geometry`/`present`, `camera/` gained `frame`, `metadata`, `callbacks`, and `app/` gained `preview`. `softisp-anw` now builds locally by reusing a prebuilt MNN wrapper (`MNN_PREBUILT_WRAPPER=...`, check-only). |
| 2026-12-14 | §2.1 (`mnnengine/`), §2.2 (`profile/` + `chain/`), §2.3 (`pipeline/types/`), §2.4 step 2 (`control/` with old paths aliased) and §2.6 (`cam-burn/pipeline/`) landed as move-only commits. Remaining: the §2.1 `ParamWriter` family peel (step 5), §2.4 sub-state composition (steps 3–5), and §2.5. §2.5 is blocked locally: `cam-isp`'s build script compiles `mnn_wrapper.cpp`, and the Termux `$HOME/MNN` source checkout is gone, so `softisp-anw`/`cam-ipa` cannot be built here. |
| 2026-12-18 | The zero-dependency `frame_stats` and `geometry` helpers moved from `anw` to `cam-engine-common` (public modules); `anw` re-exports them so its call sites are unchanged. |

When MNN is absent, `mnn`-gated Rust can still be type-checked without the C++ tree (no linking):

```bash
cargo rustc -p cam-isp --lib --features rectifier -- \
  --cfg 'feature="mnn"' --cfg 'feature="mnn_buffer"'
```
