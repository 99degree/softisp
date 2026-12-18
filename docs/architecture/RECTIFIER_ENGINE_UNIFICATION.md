# Rectifier engine unification

Date: 2026-12-18. Status: phase 0 (design) and phase 1 (stats feedback +
common `FrameMetadata`) landed on master; phase 2 is implemented on
`agent-rectifier-engine-unify` and awaits central verification; phases 3-5
pending. Phase 1 record:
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
