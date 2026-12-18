# Rectifier plugin loading: who loads it, who uses it

Date: 2026-12-18. Status: decision memo (read-only analysis) on branch
`agent-rectifier-plugin`. Related: `RECTIFIER_PLUGIN_DESIGN.md`,
`DYNAMIC_ENGINE_ABI.md`.

> **Phase-4 update (2026-12-18).** `cam_isp::rectifier_plugin` is deleted.
> The availability check named below is now an engine-registry lookup:
> `cam_isp::engine::select_engine_by_name("rectifier")` (or
> `engine_names_with` with the stats capabilities) instead of
> `rectifier_plugin::is_available()`, and the plugin registers through
> `softisp_rectifier_register` only. The consumer map is the
> pre-unification snapshot and is kept for history; see
> `RECTIFIER_ENGINE_UNIFICATION.md` §12 for the current state.

The plugin split moved the rectifier into `libcam_rectifier.so`, but loading
it is still an `anw`-only responsibility while the neural controller is
constructed in `cam-ipa` and `cam-isp`. This memo maps the consumers and
decides what to do.

## 1. Consumer map

`NeuralController::with_default_model()` (`cam-isp/src/control/neural.rs:141`)
only gets a model if a rectifier engine was registered in the process. Today
that is the `anw` loader (through the engine registry), the `cam-isp` engine
mock, or the `cam-isp` integration tests.

| Consumer | Constructs a neural controller | Plugin registered in-process? | Result today |
|---|---|---|---|
| `anw` app (`libsoftisp.so`) | `IpaContext::new` at `anw/src/lib.rs:91`, but `IpaConfig` leaves `neural_enabled` at its `false` default (`cam-ipa/src/types.rs:46`); no `anw` code sets it true | **Yes**: `engine_loader::register()` dlopens `libcam_rectifier.so` (`anw/src/engine_loader.rs:52,187-208,228-233`) after `cam_isp::init()` (`anw/src/app/activity.rs:35-40`) | Plugin loaded but controller never built; `UnifiedPipeline` is not used by `anw` |
| `libcamera-ipa` | `IpaContext::new` at `libcamera-ipa/src/lib.rs:139` | No | `neural_enabled` false (default), controller not built |
| `cli` (`cam-ipa-sk`) | `IpaContext::new` at `cli/src/lib.rs:799,939,1068,1196`; `--neural` sets `neural_enabled: true` (`cli/src/lib.rs:155-158,588,629,669,709,762,786`) | No | **Always falls back**; CLI still prints `Neural: true` (`cli/src/lib.rs:596`) |
| `jni` (`libsoftisp_jni.so`) | `IpaContext::new` at `jni/src/lib.rs:26` | No | `neural_enabled` false (default) |
| `cam-ipa` unit tests | `IpaContext::new` at `cam-ipa/src/lib.rs:63` (`test_context_creation`) | No | `neural_enabled` false (default) |
| `cam-isp` `UnifiedPipeline` | `with_default_model` at `cam-isp/src/unified_pipeline.rs:261` | Only if the embedding example/test registered it | Falls back in `bench_unified_argb.rs:45`, `bind_all_v4l2_pipeline_drm.rs:39` |
| `cam-isp` examples | `with_default_model` at `examples/bench_neural_e2e.rs:73` | No | Falls back |
| `cam-isp` integration tests | `with_default_model`/`with_model` in `tests/test_rectifier_integration.rs:248,215` | **Yes**: dev-dependency `cam-rectifier` (`cam-isp/Cargo.toml:23-27`) registered via `tests/common/mod.rs:15-23` | Real plugin exercised |
| `cam-isp` unit tests / benches | `rectifier_plugin::test_support::register_mock` (`rectifier_plugin.rs:135-149`); `tests/bench_neural_controller.rs:30,92` use `with_mock_model` | Yes (mock) | Exercised without tract |

Two conclusions: the only process that loads the plugin (`anw`) never turns
the controller on, and the only explicit opt-in (`cli --neural`) can never
load the plugin. The plugin is effectively dead in production today.

## 2. Options

### (a) Move the dlopen helper into `cam-isp`, call it from `anw` and `cam-ipa`

Add `cam_isp::rectifier_plugin::load_library(name)` (dlopen + dlsym +
`host_table`, the body of `anw/src/engine_loader.rs:187-208`), and call it from
`anw` and from `IpaContext::new` when `neural_enabled`.

- Pro: one loading implementation; `--neural` works wherever the `.so` is
  reachable; no static link.
- Con: `cam-ipa` becomes a `dlopen`-ing library. In `libcamera-ipa`, `jni`,
  and `cli` the `.so` is not staged, so every opt-in still fails, now with an
  error from inside a library. The plugin is in the app APK only
  (`android-shim-app/src/lib.rs:64,75`), not beside those artifacts.
- Packaging: the `.so` must be shipped with each consumer that wants neural;
  `libcam_rectifier.so` must stay optional or startup breaks.
- Testing: `cam-ipa` has no `cam-rectifier` dependency, so its tests can only
  assert the failure path unless a dev-dependency is added.

### (b) Give `cam-ipa` a direct `cam-rectifier` rlib dependency under `rectifier`

`cam-ipa/Cargo.toml` adds `cam-rectifier`, registers the static plugin at
startup, and the dlopen path stays for `anw`.

- Pro: neural works in every `cam-ipa` consumer (CLI, libcamera-ipa, jni),
  and tests can register the real plugin.
- Con: reintroduces tract + embedded model bytes into `libsoftisp.so`,
  `libcamera_ipa.so`, `libcam_ipa_sk.so` and `libsoftisp_jni.so`, which is
  exactly what the split removed (`RECTIFIER_PLUGIN_DESIGN.md:59-68`). In the
  `anw` process both the static copy and `libcam_rectifier.so` register the
  same factory name, so which implementation wins depends on registration
  order (`DYNAMIC_ENGINE_ABI.md:37-40`), and two copies of the statics coexist.
- Packaging: APK grows by the model + tract; two rectifier copies in one
  process is a real hazard, not just size.

### (c) Declare non-`anw` consumers neural-disabled and remove the silent fallback

Keep `anw` as the only loader. In `cam-ipa`, replace the blind construction
with an explicit availability check and a loud failure; stop advertising
neural where it cannot work.

- Pro: matches the design ("the app loads its `.so`",
  `RECTIFIER_PLUGIN_DESIGN.md:56,199-205`); no new linkage, no packaging
  change; makes the current behaviour honest.
- Con: `cli --neural` still cannot run the neural path unless the CLI itself
  loads the plugin (it is an app, so it may).
- Testing: straightforward state assertions; no `.so` needed.

## 3. Recommendation: (c)

A library cannot know whether its embedding process staged an app-owned
plugin. The loader belongs to the app; the library should only consume the
registry and report clearly. Concretely:

1. `cam-ipa/src/context.rs:45-49`: when `neural_enabled`, check the engine
   registry for a `"rectifier"` engine first. If absent, emit one
   `log::error!` naming `libcam_rectifier.so` and the fact that the rule-based
   controller is used, and keep `None`; do not call `with_default_model()`
   just to get another `warn!`. If present, construct it and check
   `has_model()`.
2. `cam-ipa/src/context.rs`: add `pub fn neural_active(&self) -> bool`
   (`neural_controller.as_ref().is_some_and(|c| c.has_model())`).
3. `cli/src/lib.rs`: after `IpaContext::new`, if `--neural` and
   `!ctx.neural_active()`, print an error and exit non-zero instead of
   printing `Neural: true` and silently using the rule-based path.
4. `anw/src/lib.rs:82-89`: if the app is meant to use the rectifier, set
   `neural_enabled: true` now that the loader is guaranteed to run first
   (`activity.rs:40`); otherwise remove the load until it is, so the app does
   not stage a library nothing uses.
5. Docs: update `RECTIFIER_PLUGIN_DESIGN.md` §5 and the ROADMAP status to say
   that plugin availability is the embedding app's contract.

Risk to Android `.so` packaging: none for (c) itself: no new linkage,
`libcam_rectifier.so` stays optional in `RUNTIME_DEPENDENCIES`
(`android-shim-app/src/lib.rs:64,75`). The only behavioural change is that a
missing plugin on an explicit neural request becomes an error log (and a CLI
exit), not a silent downgrade. If step 4 enables neural in `anw`, a missing
plugin must still not abort startup, per `RECTIFIER_PLUGIN_DESIGN.md:172-173`.

Tests:

- `cam-ipa`: a unit test with `neural_enabled: true` asserts
  `neural_active() == false` (no plugin registered in the test binary) and,
  with a capturing logger, that the error was emitted; a second test registers
  the mock factory (would need a dev-dependency or an exported test hook) and
  asserts `neural_active() == true`.
- `cli`: a test that `--neural` without the plugin exits non-zero.
- `anw` (device): log shows the rectifier registration line and, if step 4
  lands, `neural_active()` on the first context.

## 4. What `with_default_model()` logs today (quantified)

With `rectifier` enabled (`cam-isp/src/control/neural.rs:141-157`):

- Plugin registered and `has_model()`: **no log at construction**. Per frame,
  `info!("NeuralController: neural model succeeded")` (`:198`).
- Plugin registered, no model: exactly one
  `warn!("NeuralController: rectifier plugin has no model, using fallback")`
  (`:149`), then `Self::new()`.
- No plugin registered: exactly one
  `warn!("NeuralController: rectifier plugin not loaded, using fallback")`
  (`:153`), then `Self::new()`.

After construction, the `rectifier == None` branch of `analyze_inner`
(`:218-220`) logs **nothing per frame**: the fallback is completely silent.
A registered plugin that fails inference logs one `warn!` per frame
(`:202-205`), and a metadata extraction failure logs one `warn!` per frame
(`:210-214`). `NeuralController::new()` is silent, and `with_model` logs
`warn!("NeuralController: rectifier plugin not loaded, using fallback")`
(`:123`) when `create_unloaded()` returns `None`.

So the "silent" part is precisely: one warn at `IpaContext::new`, zero
per-frame records, no error, and the CLI's `Neural: true` line. In the `anw`
process the warning does not even appear, because `anw` never sets
`neural_enabled`.
