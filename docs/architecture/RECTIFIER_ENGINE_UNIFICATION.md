# Rectifier engine unification

Date: 2026-12-18. Status: phase 0 (design) and phase 1 (stats feedback +
common `FrameMetadata`) landed on master; phase 2 is implemented on
`agent-rectifier-engine-unify` and awaits central verification; phase 3 is
designed (§11) and not implemented; phases 4-5 pending. Phase 1 record:
[`FRAME_METADATA_UNIFICATION.md`](FRAME_METADATA_UNIFICATION.md); phase 2
record: §10 below. Builds on `docs/architecture/RECTIFIER_PLUGIN_DESIGN.md` /
`RECTIFIER_PLUGIN_LOADING.md`.

Goal, in the user's words: "only one api like burn/tract engine", "neural
engine as a kind of burn/tract engine", "ControllerApi can pick the neural
engine". The rectifier stops being a second plugin family and becomes one
more `IspEngine` plugin in the engine registry.

## 1. Goal and non-goals

**Goal**

- One plugin trait (`IspEngine`), one ABI (`cam_types::dynamic`), one
  registry (`cam_isp::engine::REGISTRY`), one loader
  (`anw/src/engine_loader.rs`).
- burn / tract / mnn / cpu / vulkan / rectifier are structurally identical:
  a cdylib exporting `softisp_<name>_register(host: *const EngineHost) -> i32`
  that pushes `EngineFactory`s into the host registry.
- `ControllerApi` picks the neural engine through the same lookup as any
  other engine (`select_engine_by_name("rectifier")` today).

**Non-goals**

- Merging the rectifier model into the ISP pipeline graph (it stays a
  separate inference; AGENTS §8.1 three-stage isolation is unchanged).
- Making the rectifier the image engine, or making an image engine predict
  coefficients in v1.
- Changing the ONNX model, its feature vector, or `isp-rectifier`.
- A new crate or a new ABI family.

## 2. Target architecture

### 2.1 What survives

| Type / item | Where | Role after unification |
|---|---|---|
| `IspEngine` | `cam-isp/src/engine.rs:398` | the single plugin trait |
| `EngineBox`, `engine_box`, `trait_object_box/from_box` | `cam-types/src/dynamic.rs` | the only crossing representation |
| `EngineFactory`, `RegisterEngine`, `EngineHost`, `RegisterEngines` | `cam-types/src/dynamic.rs` | the only factory/registration types (`PluginHost<RegisterEngine>` after the shared-abi branch) |
| `ENGINE_ABI_REVISION`, `abi_revision_matches` | `cam-types/src/dynamic.rs` | the only revision handshake |
| `EngineFactory` (host-side), `register_engine`, `engine_names`, `select_engine`, `select_engine_by_name`, `EngineRegistry` | `cam-isp/src/engine.rs:366,604,623,649,669,558` | the only registry |
| `IspEngine::process` / `ProcessParams` / `IspFrame` / `IspParams` / `IspAuxOutput` | `engine.rs:156,444`; `pipeline/types/frame.rs:72,136`; `isp_params.rs:10` | the only per-frame contract |

### 2.2 What disappears

| Type / item | Where today | Disposition |
|---|---|---|
| `RectifierInference` | `cam-types/src/rectifier.rs:131` | delete; `IspEngine` replaces it |
| `RectifierBox`, `rectifier_box` | `rectifier.rs:163` | delete; `EngineBox` replaces it |
| `RectifierFactory`, `RegisterRectifier`, `RectifierHost`, `RegisterRectifiers` | `rectifier.rs:188-208` | delete; the `Engine*` aliases replace them |
| `RECTIFIER_ABI_REVISION` | `rectifier.rs:27` | delete; `ENGINE_ABI_REVISION` is bumped instead |
| `RectifierMetadata`, `RectifierParams` | `rectifier.rs:47,105` | move into `cam-rectifier` as plugin-private types (not ABI) |
| `RECTIFIER_FACTORY` / `RECTIFIER_UNLOADED_FACTORY` | `rectifier.rs:31,37` | become registry names `"rectifier"` / `"rectifier_unloaded"` |
| `cam_isp::rectifier_plugin` registry (`create`, `create_unloaded`, `host_table`) | `cam-isp/src/rectifier_plugin.rs:19,49,62` | delete; the engine registry is the registry |
| `load_rectifier`, `RECTIFIER_LIBRARY` | `anw/src/engine_loader.rs:52,187` | fold into `ENGINE_LIBRARIES` (`:38`) |

After the shared-abi branch's generic `PluginFactory`/`RegisterPlugin`/
`RegisterPlugins`, the rectifier-specific module (`rectifier.rs`) shrinks to
nothing; its crossing data moves into the plugin crate.

### 2.3 One loader, one registration

`anw/src/engine_loader.rs:38` gains one row,
`("libcam_rectifier.so", "softisp_rectifier_register")`, and `load_rectifier`
(`:187-208`) is deleted: `load()` (`:160`) already builds
the `EngineHost`, resolves the symbol as `RegisterEngines`, and checks the
revision. `host_register` (`:98`) keeps one code path for every library. The
packaging scripts (`build-test-libs.sh:29`, `push-test-libs.sh:86`,
`build-apk.sh:67`, `android-shim-app/src/lib.rs:64,75`) already treat
`cam_rectifier` as an engine and need no change.

## 3. The input/output contract

### 3.1 How metadata reaches `process`

Landed in phase 1 (2026-12-18): the stats carrier is `IspFrame::aux`
(`Option<IspAuxOutput>`), and `ProcessParams` is unchanged.

`IspAuxOutput` (`frame.rs:72`) already carries `histogram`, `channel_means`,
`zone_stats`, `tone_stats`, `wb_gains`, `cct`, `ae_gain`, `focus_metric`,
`vcm_position`, `eis_compensation`, `calibration_stats` and `stats_measured`
(`:109`). `UnifiedPipeline` retains the last frame's aux (`last_aux`) and puts
it on the next frame's analysis `IspFrame`, so the controller sees measured
stats with one frame of lag (the standard 3A loop). The controller's input is
the common `FrameMetadata` format (`cam_types::frame_metadata`), built by
`IspFrame::metadata()`: aux histogram when `stats_measured`, expanded to 256
bins and normalized, else a pixel-parser fallback; `RectifierMetadata` is a
projection of it.

| Option | Sketch | Verdict |
|---|---|---|
| (a) `stats: Option<&'a IspAuxOutput>` on `ProcessParams` | `pub stats: Option<&'a IspAuxOutput>` | **rejected**: the field broke 44 exhaustive `ProcessParams` literals and was fully reverted |
| (b) metadata in the frame (`IspFrame::aux` + `FrameMetadata`) | `UnifiedPipeline::last_aux` feeds `IspFrame::metadata()`; the pixel parser (formerly inline in `neural.rs`) is now the fallback in `frame.rs` when stats are absent | **landed** |
| (c) `isp_params` carries it | `IspParams` is coefficients; `custom: HashMap<String, f32>` (`isp_params.rs:35`) holds scalars only | reject: cannot carry a 256-bin histogram or 3A sub-structs |

### 3.2 Field mapping (`RectifierMetadata` ← sources)

| Rectifier field | Source today | Note |
|---|---|---|
| `histogram[256]` | `IspAuxOutput::histogram` | 16-bin readbacks expanded to 256 (sum-preserving), normalized to fractions, then scaled to the ABI's nominal 10 000 counts; the plugin renormalizes |
| `cct`, `wb_gains`, `af_position`, `af_sharpness` | `cct`, `wb_gains`, `vcm_position`, `focus_metric` | direct; `vcm_position` is raw i32 units so `af_position` stays defaulted until a normalized field exists |
| `awb_gains` | `channel_means` or `wb_gains` | direct / derived |
| `brightness`, `contrast`, `noise_level` | derived from the histogram | one implementation: `FrameMetadata::derive_missing` (was `neural.rs` + `cam-burn/src/features.rs`) |
| `exposure_time`, `iso_gain`, `target_brightness`, `awb_confidence` | **no source** | default in v1; extend `IspAuxOutput` in phase 5 |
| `timestamp` | `IspFrame::timestamp_ns` | direct |

`IspAuxOutput` is a cam-isp Rust type, not a `repr(C)` crossing type, so
adding the four missing fields is the same kind of ABI change as any
`ProcessParams` change: every engine `.so` rebuilds (already required).

### 3.3 The output

The plugin returns `IspFrame` with `params: IspParams` (`frame.rs:155`) filled
with the predicted coefficients (WB, CCM, tone LUT, zoom) and `aux: None`.
The caller reads `frame.params`, exactly as it already reads
`IspFrame::aux` from an image engine. No new output type.

## 4. Mutability

`IspEngine::process` takes `&self` (`engine.rs:444`) while the model is
stateful. The state goes behind a `Mutex` inside the plugin, like
`NeuralController`'s owned state behind the pipeline's serialization today.

```rust
// cam-rectifier/src/engine.rs
pub struct RectifierEngine {
    // Required by IspEngine::controller(); same shape as direct_vulkan.rs:50.
    controller: Arc<Mutex<IspController>>,
    state: Mutex<RectifierState>,
    loaded: AtomicBool,
}

struct RectifierState {
    inference: Option<OptimizedInference>, // Send (RECTIFIER_PLUGIN_DESIGN §10)
    last: Option<IspParams>,               // EMA state, replaces neural.rs:391
}

impl IspEngine for RectifierEngine {
    fn process(&self, p: &ProcessParams) -> IspResult<IspFrame> {
        let mut state = self.state.lock().unwrap_or_else(|e| e.into_inner());
        let metadata = metadata_from(p); // stats or own histogram
        let inference = state.inference.as_mut()
            .ok_or_else(|| IspError::Config("rectifier: no model".into()))?;
        let optimized = inference.optimize(&metadata)?;
        let params = state.smooth(optimized); // EMA
        Ok(IspFrame { params, .. })
    }
    fn controller(&self) -> &Mutex<IspController> { &self.controller }
}
```

`build` (`engine.rs:429`) is a no-op that sets `loaded`; the pipeline manager
must never call `build` on a stats engine (capability model, §5). Model
loading needs an object-safe hook because `as_any` does not cross the `.so`
boundary: add default methods `fn load_model(&mut self, _path: &str) -> bool`
and `fn load_model_bytes(&mut self, _bytes: &[u8]) -> bool` to `IspEngine`,
mirroring `ControllerApi::load_model` (`controller_api.rs:25`).

## 5. Capability model

Not every plugin does everything. Add one default method (an `IspEngine`
addition → ABI bump):

```rust
// cam-isp/src/engine.rs
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct EngineCapabilities {
    pub processes_frames: bool,     // fills IspFrame::data
    pub extracts_stats: bool,      // reads ProcessParams::stats / frame
    pub applies_coefficients: bool, // consumes ProcessParams::isp_params
}
impl Default for EngineCapabilities { fn default() -> Self { Self::image() } }
// IspEngine:
fn capabilities(&self) -> EngineCapabilities { EngineCapabilities::default() }
```

Image engines keep the default; the rectifier returns
`{ processes_frames: false, extracts_stats: true, applies_coefficients: true }`.
This is load-bearing, not cosmetic:

- `select_engine()` (`:649`) returns the highest-priority engine whose
  `priority() > 0`. The rectifier registers at priority 100
  (`cam-rectifier/src/lib.rs:23`), so without a `processes_frames` filter the
  auto path would pick the rectifier as the image engine.
- `engine_names()` (`:623`) feeds `candidate_names` (`engine_loader.rs:258`),
  so `Preview` would try to `build` the rectifier as the ISP engine.
  `candidate_names` must filter on `processes_frames`.

New lookup API (added in the same phase): `engine_names_with(caps)`,
`select_engine_with(caps)`, and `select_engine_by_name` unchanged. Whether the
rectifier is owned by the controller or by the pipeline manager stays hidden
behind `ControllerApi`; callers only ever ask the facade.

## 6. Two kinds of stats engine

- **Rule-based**: `FrameAnalyzer` stays in-process, a plain Rust struct, not a
  plugin. It needs no ABI and no registry.
- **Neural**: a plugin `IspEngine` (`RectifierEngine`), discovered through the
  engine registry.

`ControllerApi` (`controller_api.rs:10`) is the facade that picks one. The
`Controller` enum (`:36`) keeps its shape, but `Neural` becomes a wrapper over
`Option<Box<dyn IspEngine>>` instead of `NeuralController`. Selection is loud:
constructing `Controller::neural()` with no `"rectifier"` engine registered is
an `log::error!` naming `libcam_rectifier.so`, `has_model()` is false and
`--neural` in the CLI exits non-zero (the recommendation of
`RECTIFIER_PLUGIN_LOADING.md` §3). No silent rule-based substitution: the rule
engine runs only when it was asked for.

## 7. Migration phases

Each phase builds, passes the existing tests, and is committed separately.

- **Phase 0 (this doc)**: design + ROADMAP entry. No code.
- **Phase 1 - stats feedback to the controller (DONE on `agent-rectifier-unify`,
  2026-12-18)**: the stats carrier is `IspFrame::aux` (`Option<IspAuxOutput>`),
  **not** a new `ProcessParams` field (the `ProcessParams.stats` experiment broke
  44 exhaustive struct literals and was fully reverted). `UnifiedPipeline` keeps
  the last frame's aux in `last_aux` and hands it to the controller on the next
  frame's analysis `IspFrame` (one frame of lag, the standard 3A loop the
  engines already document). The controller's input is the common
  `FrameMetadata` format (`cam_types::frame_metadata`), built by
  `IspFrame::metadata()` from the aux histogram (16- or 256-bin, expanded and
  normalized by `cam_engine_common::stats`) with the pixel-parser fallback when
  no stats were measured; `RectifierMetadata` is a projection of it. Burn's
  rectifier features use the same format and derivations. Verify
  `cargo test -p cam-isp --lib --features rectifier` (970 passed), plus the
  cam-types / cam-engine-common / cam-burn suites. Design intent, constraints,
  findings and deferred follow-ups: [`FRAME_METADATA_UNIFICATION.md`](FRAME_METADATA_UNIFICATION.md).
- **Phase 2 - `RectifierEngine` registered under the engine ABI (IMPLEMENTED on
  `agent-rectifier-engine-unify`, 2026-12-18; verification is the main agent's
  step)**: `cam-rectifier` implements `IspEngine` (`cam-rectifier/src/engine.rs`),
  registers `"rectifier"` (priority 100) and `"rectifier_unloaded"` (90)
  through `softisp_rectifier_register` now typed `RegisterEngines`. The old
  `RectifierInference` path stays alive in the same `.so` through a second
  entry point, `softisp_rectifier_register_legacy`, until phase 3 lands. The
  cam-isp integration test `test_rectifier_engine_fills_params` covers
  `select_engine_by_name("rectifier")` → `process` filling `IspFrame::params`,
  plus the capability filter excluding it from image-engine selection. Details
  and assumptions: §10.
- **Phase 3 - `NeuralController` becomes an adapter over the registry**:
  `Controller::neural()` resolves `select_engine_by_name("rectifier")`;
  `NeuralController` keeps only the metadata conversion and smoothing calls
  into `process` (or moves into the plugin, §4). Verify the existing
  controller tests (`controller_api.rs:140-224`, `neural.rs:458-563`) still
  pass with identical parameter assertions.
- **Phase 4 - delete the rectifier ABI**: remove `cam_types::rectifier`,
  `cam-isp/src/rectifier_plugin.rs`, `load_rectifier`, and update packaging /
  docs / tests. Bump `ENGINE_ABI_REVISION`. Verify the full gate in AGENTS §3
  and the aarch64 NDK build of `libcam_rectifier.so` and the engines.
- **Phase 5 - frame-capable input (later revision)**: when `stats` is `None`
  the plugin measures `ProcessParams::buf` itself (the pixel-parser fallback
  that lived in `neural.rs` before phase 1),
  consumes previous stats and applies EMA in its `Mutex` state, and
  `IspAuxOutput` gains the four missing 3A fields. Verify with the real frame
  path and a device run.

## 8. Risks

- **ABI breakage**: `IspEngine` gains methods and `EngineHost` changed on the
  shared-abi branch. Every engine `.so` and `libcam_rectifier.so` must be
  rebuilt with the core; `ENGINE_ABI_REVISION` makes stale libraries fail
  closed with -1.
- **`&mut self` → `Mutex`**: a poisoned lock is recovered (`into_inner`), as
  `NeuralController`'s callers do today; the model call holds the lock across
  inference, serializing frames (already true on the pipeline path).
- **Metadata layout**: `RectifierMetadata` is not ABI anymore, but the
  `IspAuxOutput` → feature-vector mapping is now the contract; pin it with a
  unit test per field (the phase-3 test).
- **Test coverage**: the mock `RectifierInference`
  (`rectifier_plugin.rs` test support) must become a mock `IspEngine`
  registered through `register_engine`, or the controller tests silently
  exercise the fallback.
- **Device verification**: `shim-debug.sh cycle` must show the rectifier
  registration line from the *engine* loader and a first frame with
  `capabilities = { stats, coefficients }`.
- **Performance**: one registry hop per frame is negligible (a `Mutex` lock
  plus a function pointer); the stats conversion allocates one 256-bin array
  per frame and copies at most the aux `Vec`s - worth measuring at 4K, not
  worth optimizing before phase 5.
- **Feature matrix**: `rectifier` keeps gating the controller adapter in
  `cam-isp`; the plugin itself is built unconditionally like every engine.
  Check `--all-features`, `--no-default-features`, `rectifier mnn`.

## 9. Open questions

1. **Where does the trait live?** Keep `IspEngine` in `cam-isp`; the rectifier
   plugin links `cam-isp` like every engine, so `libcam_rectifier.so` now
   contains a second copy of cam-isp's statics. It must push into the host
   registry and never read its own copy (DYNAMIC_ENGINE_ABI rule 2).
2. **Stats carrier?** Decided in phase 1: `IspAuxOutput` on `IspFrame::aux`
   (the engine's measured output), converted to the common `FrameMetadata`
   format; `ProcessParams` stays unchanged. Introduce a dedicated
   `FrameStats` only if the 3A fields outgrow it in phase 5.
3. **Model loading?** Default methods `load_model(&mut self, &str)` /
   `load_model_bytes(&mut self, &[u8])` on `IspEngine`; keeps `--neural
   --model <path>` and the test injection working.
4. **Capability location?** A default method on `IspEngine`; `as_any`
   downcasting cannot cross a `.so` boundary (`engine.rs:408-417`).
5. **Can one engine both process frames and predict coefficients?** Not in
   v1: capability flags make it representable later, but `build`/`process`
   semantics would need a second output slot.
6. **Engine name?** Keep `"rectifier"` (scripts, shim and log greps already use
   it); `"neural"` is a documented alias handled by the substring match.
   Note `"rectifier_unloaded"` also contains `"rectifier"`, so priority order
   must keep the default-model entry first.
7. **One-frame latency?** Accept it: stats of frame N drive coefficients of
   frame N+1, which is the standard 3A loop; the plugin's EMA smooths the step.

## 10. Phase 2 record (2026-12-18)

Branch `agent-rectifier-engine-unify`, based on `dc0fbb37` (the worktree
base; `origin/master` has since moved to `e7768912`, which only touches
`ROADMAP.md` among this branch's files). Everything below is implemented;
compilation and test runs are the main agent's step (a subagent does not run
cargo build/check/test/clippy).

### 10.1 What landed

| Piece | Where |
|---|---|
| `EngineCapabilities { processes_frames, extracts_stats, applies_coefficients }`, `image()`, `satisfies()`; `IspEngine::{capabilities, load_model, load_model_bytes}` defaults | `cam-isp/src/engine.rs` |
| `engine_names_with(caps)` / `select_engine_with(caps)`; `select_engine()` = image-capability selection | `cam-isp/src/engine.rs` |
| `ENGINE_ABI_REVISION` 1 → 2 (the `IspEngine` vtable changed) | `cam-types/src/dynamic.rs` |
| `IspFrame::metadata_from_pixels` (the phase-1 input stage without a frame) | `cam-isp/src/pipeline/types/frame.rs` |
| `NeuralController::smooth_params` made `pub` (one EMA for both engines) | `cam-isp/src/control/neural.rs` |
| `RectifierEngine` (`IspEngine`), `RectifierState { inference, last }`, capability set, `process` → `IspFrame::params` | `cam-rectifier/src/engine.rs` |
| Engine entry point `softisp_rectifier_register(EngineHost)` registering `"rectifier"` (100) / `"rectifier_unloaded"` (90) | `cam-rectifier/src/lib.rs` |
| Legacy entry point `softisp_rectifier_register_legacy(RectifierHost)` (unchanged factories) | `cam-rectifier/src/lib.rs` |
| Rectifier row in `ENGINE_LIBRARIES`; legacy row kept; `candidate_names` filters on `processes_frames` | `anw/src/engine_loader.rs` |
| Integration test `test_rectifier_engine_fills_params`; test host table in `tests/common/mod.rs` | `cam-isp/tests/` |

### 10.2 Two entry points, one library

`softisp_rectifier_register` is now the engine-ABI entry point (the loader
calls it through `ENGINE_LIBRARIES`); `softisp_rectifier_register_legacy`
serves the still-live `RectifierInference` registry until phase 3 replaces the
neural controller with the registry adapter. Both are exported from the same
`.so`, and `anw` loads the library twice (dlopen is refcounted) so both
registries are filled.

### 10.3 `process` input

`ProcessParams` carries pixels, not the analysis frame, so
`RectifierEngine::process` derives the common metadata from the pixel buffer
with `IspFrame::metadata_from_pixels` (the phase-1 fallback) rather than from
`IspFrame::aux`. The output is coefficients-only: an `IspFrame` with
`params` filled, `aux: None` and no pixels. Feeding measured stats into
`process` is the phase-5 item.

### 10.4 Assumptions handed to the central verification

- `OptimizedInference` is `Send`, so `Mutex<RectifierState>` is `Sync` and
  `RectifierEngine` satisfies `IspEngine: Send + Sync`.
- Cargo permits the dev-dependency cycle `cam-isp (dev) → cam-rectifier →
  cam-isp` (validated by `cargo metadata --offline`; `Cargo.lock` gains only
  the `cam-isp` edge under `cam-rectifier`).
- The embedded default model runs on the flat 128-luma metadata
  (`cam-rectifier`'s `default_model_engine_predicts_params_from_pixels` and
  `cam-isp`'s integration test assert `process` returns `Ok`).
- `engine_names_with` instantiates each factory to ask for its capabilities
  (the ABI carries no capability metadata); this happens at pipeline setup,
  not per frame.

## 11. Phase 3 design (2026-12-18)

Design only: no phase-3 code in this commit. Phase 3 makes
`NeuralController` / `Controller::neural()` an adapter over the engine
registry (`select_engine_by_name("rectifier")`) so the controller and the
rectifier are one implementation, not two plugin families.

### 11.1 The blocker

`IspEngine::process(&self, params: &ProcessParams)` (`engine.rs:496`) has no
channel for the statistics phase 1 put on `IspFrame::aux`. `ProcessParams`
(`engine.rs:156`) carries pixels, geometry, the prior `isp_params` and a
timestamp, but no `IspAuxOutput` / `FrameMetadata`. An adapter that calls
`process` can only re-derive metadata from pixels, silently discarding the
measured histogram / wb / cct the analysis frame carries (exactly what the
standalone `RectifierEngine` does today, §10.3). The adapter also has to own
model-loading state and decide which 3A controller the engine instance sees
(§4, §6).

### 11.2 Options

| Option | Sketch | Verdict |
|---|---|---|
| (a) `IspEngine` default method carrying the metadata | `fn process_with_metadata(&self, params: &ProcessParams, metadata: &FrameMetadata) -> IspResult<IspFrame>` with a default that calls `process` | **recommended** |
| (b) metadata in the shared `Arc<Mutex<IspController>>` | adapter writes `controller.frame_metadata = Some(...)`; engine reads it inside `process` | rejected |
| (c) new `ProcessParams` field | `pub metadata: Option<&'a FrameMetadata>` | rejected (C1) |
| (d) separate `ControllerEngine` trait | `trait ControllerEngine { fn predict(&self, metadata: &FrameMetadata) -> IspResult<IspParams>; }` | rejected for v1 |

All four options carry the same one-frame-lagged metadata (§11.5); they differ
only in how it reaches the engine and what else they disturb. On the no-stats
path, (a) and (d) receive the always-present `FrameMetadata` (derived from
pixels or defaults, §11.6), (b) receives whatever was last stored in the
controller (possibly stale), and (c) receives `None`.

**(a) Defaulted method on `IspEngine`.**

```rust
// cam-isp/src/engine.rs, beside process()
fn process_with_metadata(
    &self,
    params: &ProcessParams,
    _metadata: &cam_types::frame_metadata::FrameMetadata,
) -> crate::error::IspResult<IspFrame> {
    self.process(params)
}
```

The rectifier overrides it; every image engine keeps `process` unchanged.
The parameter is a Rust reference, like `&ProcessParams` already is; no new
`repr(C)` type and no ownership crosses.

**(b) Metadata in `IspController`.**

```rust
// cam-isp/src/control/isp.rs
pub struct IspController {
    // ...
    /// Latest analysis metadata, written by the controller adapter.
    pub frame_metadata: Option<cam_types::frame_metadata::FrameMetadata>,
}

// adapter, before process()
self.engine.controller().lock().unwrap().frame_metadata = Some(frame.metadata());

// rectifier engine, inside process()
let metadata = self.controller.lock().unwrap().frame_metadata.clone();
```

Rejected: it is a hidden side channel, not a per-call input. It adds the
possibility of stale metadata from an earlier frame, lock-ordering between the
adapter, the image engine and the rectifier (which already locks its own
state), and tests that pass only when the write happens first. Changing
`IspController`'s layout is itself an ABI break for the engines that cross
`&Mutex<IspController>` (so it does not even save the `ENGINE_ABI_REVISION`
bump), and `UnifiedPipeline` does not share one controller between the image
engine and the controller today (`unified_pipeline.rs:276-300` passes none;
`cam-ipa/src/engine_manager.rs:36-37` shares only inside IPA). A per-frame
input belongs in the call, not in ambient state.

**(c) `ProcessParams` field.**

```rust
pub struct ProcessParams<'a> {
    // ...
    pub metadata: Option<&'a FrameMetadata>,
}
```

Rejected: constraint C1 of
[`FRAME_METADATA_UNIFICATION.md`](FRAME_METADATA_UNIFICATION.md) §2 (a
`stats` field was tried and fully reverted; 44 exhaustive struct literals
break, and this field costs exactly the same). It also ties the caller's
`FrameMetadata` lifetime to `ProcessParams`, which the engine call does not
need.

**(d) Separate `ControllerEngine` trait.**

```rust
pub trait ControllerEngine: Send + Sync {
    fn predict(&self, metadata: &FrameMetadata) -> IspResult<IspParams>;
    fn load_model(&mut self, path: &str) -> bool;
}
```

Rejected for v1: phase 2 already registers the rectifier as an `IspEngine`, so
the host registry holds `Box<dyn IspEngine>`. Turning that into
`&dyn ControllerEngine` across a `.so` boundary needs either unstable trait
upcasting, a downcast (impossible across the boundary, `engine.rs:466-469`), or
a second registry - which reintroduces the second plugin family the
unification exists to delete. The metadata-carrier question would simply move
to the new trait. Revisit only if coefficient-only plugins ever outnumber
image engines or need a different lifecycle.

### 11.3 Recommendation

Adopt **(a)** and keep `ProcessParams` as the call's second argument:

```rust
// cam-isp/src/engine.rs
fn process_with_metadata(
    &self,
    params: &ProcessParams,
    _metadata: &cam_types::frame_metadata::FrameMetadata,
) -> crate::error::IspResult<IspFrame> {
    self.process(params)
}
```

Rationale:

- One trait, one ABI, one registry: the rectifier stays the `IspEngine`
  phase 2 registered.
- The carrier is explicit and per call, so there is no stale state and no
  lock ordering to reason about.
- A default method keeps every image engine source-compatible: it is an
  addition to the vtable, not a change to `process`.
- `FrameMetadata` (`cam-types/src/frame_metadata.rs:65`) is the phase-1
  common format, already shared by both sides of the boundary; the adapter
  converts once with `IspFrame::metadata()` and the plugin never sees
  `IspAuxOutput`.
- Pixels remain available in `params.buf` for the phase-5 "measure it
  yourself" fallback, and the timestamp in `params.timestamp_ns` is the one
  the returned frame must echo.

Why not `Option<&FrameMetadata>`: `IspFrame::metadata()` always yields a value
(aux, else pixels, else defaults), and `FrameMetadata::is_measured()`
distinguishes the empty case. An `Option` in the ABI signature would be harder
to change later than an additive field in `FrameMetadata`.

Why not `&IspFrame` as the carrier: it would re-expose the engine-specific
`IspAuxOutput` to the plugin and duplicate the input stage, while adding
`FrameBytes` / `ExternalBuffer` to the argument surface. The narrow
`&FrameMetadata` + `&ProcessParams` pair is the same data with one canonical
conversion point.

### 11.4 What crosses the ABI, and stale `.so` files

- The vtable gains one slot, so bump `ENGINE_ABI_REVISION` 2 -> 3
  (`cam-types/src/dynamic.rs:153`) and record why in its doc comment.
- Crossing: `&ProcessParams` (unchanged), `&FrameMetadata` (new Rust
  reference; the type lives in `cam-types`, which both sides link) and
  `IspResult<IspFrame>` (unchanged). No `repr(C)` struct, no ownership, no
  function pointer. `FrameMetadata` is not `repr(C)` - exactly like
  `ProcessParams` / `IspParams`, which already cross - so the contract stays
  "same compiler, same workspace, same toolchain" (`DYNAMIC_ENGINE_ABI.md`
  rules 1 and 4).
- Stale `.so`: a library built at revision 2 carries `ENGINE_ABI_REVISION = 2`
  and refuses the host table at 3 in `softisp_rectifier_register`
  (`cam-rectifier/src/lib.rs:390-393`) before reading any callback, returning
  -1. Nothing registers, `select_engine_by_name("rectifier")` returns `None`,
  and the adapter falls back to the rule-based controller with a warning.
  Fail-closed, never a call through a mismatched vtable.
- The legacy `RectifierHost` entry point (`RECTIFIER_ABI_REVISION = 1`,
  `rectifier.rs:27`) is unchanged in phase 3; once the controller stops using
  `rectifier_plugin`, it is dead code that phase 4 deletes with the whole
  rectifier ABI.

### 11.5 How `UnifiedPipeline` feeds it (one-frame lag)

No pipeline change is needed for the carrier. The analysis frames already
carry the previous frame's stats - `aux: self.last_aux.clone()` at
`unified_pipeline.rs:330-344` (`process`), `:393-407` (`process_with_warp`) and
`:675-688` (`process_tiled`) - and `last_aux` is stored after each engine call
at `:480`, `:580` and `:700-702`. The adapter receives that frame, calls
`frame.metadata()` (what `NeuralController::extract_metadata` does today,
`neural.rs:214-216`) and hands the result to the engine:

```rust
// cam-isp/src/control/neural.rs
fn analyze_neural(&self, frame: &IspFrame) -> Option<IspParams> {
    let engine = self.engine.as_ref()?;
    if !engine.is_loaded() {
        return None;
    }
    let metadata = frame.metadata();
    let mut params = ProcessParams::new(frame.width, frame.height, frame.data.as_slice());
    params.timestamp_ns = frame.timestamp_ns;
    engine
        .process_with_metadata(&params, &metadata)
        .ok()
        .map(|output| output.params)
}
```

So frame N's measured statistics drive frame N+1's coefficients (the
standard 3A loop, open question 7), the plugin's EMA smooths the step, and the
very first frame (`last_aux == None`) derives metadata from pixels exactly as
today.

### 11.6 The no-stats path

`IspFrame::metadata()` never fails (`frame.rs:283-330`): it prefers `aux` when
`stats_measured`, otherwise parses a luma histogram from the pixels, otherwise
returns the neutral defaults. Therefore:

- First frame / `aux: None`: pixel-derived metadata; the model sees the same
  input as today's `extract_metadata` (behavior preservation, C4).
- `aux` present but `stats_measured == false`: aux is ignored and pixels are
  used (`frame.rs:286`).
- Empty pixels and no aux: unmeasured defaults; v1 still runs the model on
  them (today's behavior). A phase-5 engine may instead check
  `metadata.is_measured()` and skip.
- No engine / no model / inference error: the adapter falls back to
  `FrameAnalyzer`, as `analyze_inner` does today (`neural.rs:188-205`).

### 11.7 Adapter mapping

| API today | Phase 3 behavior |
|---|---|
| `NeuralController::new()` | no engine; rule-based fallback only (unchanged) |
| `with_default_model()` | `select_engine_by_name("rectifier")`; warn + fallback when absent |
| `with_model(path)` | reuse the engine if present, else `"rectifier_unloaded"`; `IspEngine::load_model(path)` |
| `load_from_bytes(bytes)` | same, with `load_model_bytes` |
| `with_mock_model()` | `load_from_bytes(generate_rectifier_model())` |
| `has_model()` | `engine.is_loaded()` |
| `analyze_and_update()` | merge engine params onto the rule-based remainder; no second EMA |
| `Controller::neural()` | `NeuralController::with_default_model()` |
| `ControllerApi::load_model()` | forward to the engine (resolving `"rectifier_unloaded"` if none) |

Details:

- **Name matching.** `"rectifier"` is a substring of `"rectifier_unloaded"`;
  priority order keeps the default-model entry first. Asking for
  `"rectifier_unloaded"` skips the default entry because its name does not
  contain the longer string (open question 6).
- **Model state** stays in the engine instance (`RectifierState { inference,
  last }`, `cam-rectifier/src/engine.rs:47-51`); the adapter only holds the
  box and forwards loading. No second copy of the model.
- **3A controller.** The adapter's engine instance owns its own
  `Arc<Mutex<IspController>>`. `NeuralController::share_controller(&Arc<...>)`
  forwards to `IspEngine::share_controller` for a caller that already owns a
  shared controller (`cam-ipa/src/engine_manager.rs:36-37` does for its image
  engine). `UnifiedPipeline` does not share one today, and phase 3 does not
  change that because the rectifier does not read controller state yet; wiring
  it is a phase-5 item.
- **Merge.** The engine owns the model fields; everything else stays the
  rule-based analyzer's:

  ```rust
  fn merge_neural(base: &mut IspParams, neural: &IspParams) {
      base.wb = neural.wb.clone();
      base.ccm = neural.ccm.clone();
      base.tone = neural.tone.clone();
      base.zoom = neural.zoom;
  }
  ```

  This is exactly the field set `params_from_optimized` applies today
  (`neural.rs:239-257`) - `ToneParams` has only the six fields the engine
  sets, and `CcmParams` / `WbParams` only `matrix` / `r,g,b`. Keep the list in
  one helper and pin it with a test rather than duplicating it at both ends.
- **Smoothing.** `RectifierEngine` already applies the 0.3 EMA
  (`cam-rectifier/src/engine.rs:32,62-70`). The adapter drops its own EMA
  (`neural.rs:170-181`), so the model fields are smoothed once, in the plugin,
  and `last_params` only records the returned set for
  `ControllerApi::last_params`. The rule-based remainder keeps
  `FrameAnalyzer`'s internal smoothing (`analyzer.rs:18,31`). This is a
  deliberate behavior change (one pole instead of two on the neural fields);
  the existing tests assert positivity / approximate equality and still hold,
  but any exact-value assertion must be re-baselined.

### 11.8 Code changes

| File | Change |
|---|---|
| `cam-rust/cam-isp/src/engine.rs` | add the default `process_with_metadata` after `process` (`:496`); unit test that the default delegates to `process` (extend `CapabilityProbe`) |
| `cam-rust/cam-types/src/dynamic.rs` | `ENGINE_ABI_REVISION` 2 -> 3 (`:153`) + doc line |
| `cam-rust/cam-rectifier/src/engine.rs` | import `cam_types::frame_metadata::FrameMetadata` (alias it against `isp_rectifier::FrameMetadata`); override `process_with_metadata`; extract `fn predict(&self, timestamp_ns: u64, metadata: &FrameMetadata) -> IspResult<IspFrame>`; `process` derives pixel metadata and calls `predict` |
| `cam-rust/cam-isp/src/control/neural.rs` | `rectifier: Option<Box<dyn RectifierInference>>` -> `engine: Option<Box<dyn IspEngine>>`; constructors per §11.7; `with_engine` for tests; `share_controller`; `analyze_neural`; `merge_neural`; `has_model`; `ControllerApi::load_model`; drop the adapter EMA (keep `smooth_params` public for the plugin) |
| `cam-rust/cam-isp/src/controller_api.rs` | `Controller::neural()` -> `NeuralController::with_default_model()` (`:50-52`); `load_model` forwards (`:84-100`) |
| `cam-rust/cam-isp/src/unified_pipeline.rs` | no carrier change; controller construction keeps calling `NeuralController::with_default_model()` (`:268`) |
| `cam-rust/cam-rectifier/src/lib.rs` | no change; the legacy entry point stays until phase 4 |

### 11.9 Deferred

- **Phase 4**: delete `cam_types::rectifier`, `rectifier_plugin.rs`,
  `load_rectifier`, the legacy entry point and `RECTIFIER_ABI_REVISION`;
  prune the legacy tests.
- **Phase 5**: engine-side measurement when metadata is unmeasured;
  `IspAuxOutput` gains `exposure_time` / `iso_gain` / normalized AF/VCM so
  `FrameMetadata` can carry them; share one `IspController` between the image
  engine and the rectifier and let the rectifier read 3A state; reconsider
  `Option<&FrameMetadata>` if provenance is needed; 4K cost measurement;
  possibly move the merge into the plugin if the adapter stays too thick.
- **Not now**: a `repr(C)` metadata struct, or the `ControllerEngine` trait
  unless a second coefficient-only plugin appears.

### 11.10 Test plan

The main agent runs (subagents do not build):

```bash
cargo fmt --all -- --check
cargo clippy -p cam-types --lib -- -D warnings
cargo clippy -p cam-isp --lib --features rectifier -- -D warnings
cargo clippy -p cam-rectifier --lib -- -D warnings
cargo test -p cam-types --lib
cargo test -p cam-isp --lib --features rectifier          # 970 baseline + new
cargo test -p cam-rectifier --lib
cargo test -p cam-isp --features rectifier --test test_rectifier_integration
cargo test -p cam-isp --features rectifier --test test_neural_controller_onnx
cargo test --workspace --doc --no-default-features
cargo check -p cam-isp --all-targets --features rectifier
# feature matrix: --all-features, --no-default-features
# aarch64 NDK build of libcam_rectifier.so and one engine
```

New tests:

1. `engine.rs`: the default `process_with_metadata` delegates to `process`
   (a probe records which method ran).
2. `cam-rectifier`: `process_with_metadata` with an **empty** `params.buf`
   and a measured metadata histogram returns `Ok` - proving the engine used
   the metadata, not the pixels.
3. `cam-rectifier`: a host table at `ENGINE_ABI_REVISION - 1` registers
   nothing and returns -1 (extends `engine_registration_publishes_both_factories`).
4. `neural.rs`: with an injected mock engine, an analysis frame whose `aux`
   carries `wb_gains` / `cct` produces metadata with those measured values
   (not pixel-derived defaults) - the phase-1 feedback survives the adapter.
5. `neural.rs`: `aux: None` and `stats_measured == false` both fall back to
   the pixel histogram; empty data yields the neutral defaults.
6. `neural.rs`: merge ownership - neural fields come from the engine, the
   remainder from `FrameAnalyzer`.
7. Integration tests switch `common::register_rectifier()` to
   `common::register_rectifier_engine()`; `with_mock_model` now loads the mock
   ONNX bytes into the real `"rectifier_unloaded"` engine, so the tract plan
   is still exercised.
8. Device: `shim-debug.sh cycle` shows one rectifier registration line from
   the engine loader and a first frame where stats reach the model.

Acceptance: exit 0, zero warnings, no deleted or weakened test, the phase-1
stats test passes, and the stale-revision test proves fail-closed behavior.

### 11.11 Assumptions for the central verification

- Adding a default method to `IspEngine` changes the trait-object vtable, so
  `ENGINE_ABI_REVISION` must be bumped (checked against
  `DYNAMIC_ENGINE_ABI.md` §Risks: "never add methods ... without rebuilding
  every engine library").
- `FrameMetadata` is `Send + Sync` (Vec/Option of scalars), so a `&FrameMetadata`
  argument adds no bound to `IspEngine: Send + Sync`.
- `frame.data.as_slice()` exists (`cam-types/src/frame_bytes.rs:77`) and the
  `ProcessParams` built from the analysis frame outlives the engine call.
- `select_engine_by_name` substring matching and priority order are as read
  at `engine.rs:769-790`.
- In the cam-isp lib test binary no library registers `"rectifier"`, so
  `Controller::neural()` stays model-less there; integration test binaries
  register it explicitly through `tests/common`.
- `RectifierEngine::process` stays alive for the phase-2 integration test and
  the plain-`process` caller.
- Line numbers were read at `d3f45f7f` and may shift after rebase.
