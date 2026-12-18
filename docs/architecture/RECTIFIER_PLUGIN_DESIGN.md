# Rectifier plugin design

Date: 2026-12-18. Status: design + first implementation on branch
`agent-rectifier-plugin` (base `84658c97`).

> **Phase-4 update (2026-12-18).** The engine unification is implemented
> (phase 4; landing pending): the rectifier is one more `IspEngine` plugin. `cam_types::rectifier`,
> `cam_isp::rectifier_plugin` and `softisp_rectifier_register_legacy` are
> deleted; the model I/O types are plugin-private in
> `cam-rectifier/src/types.rs`; `softisp_rectifier_register` is the only entry
> point. The ABI sections below (§2, §3) are kept as the historical design and
> marked superseded where they no longer describe the code. The current design
> is [`RECTIFIER_ENGINE_UNIFICATION.md`](RECTIFIER_ENGINE_UNIFICATION.md) §12.

The neural ISP controller (the "rectifier") moves out of the engine crates into
a standalone shared library loaded at runtime, following the same dynamic
loading pattern as the ISP engines (`docs/architecture/DYNAMIC_ENGINE_ABI.md`).

## 1. Current wiring

```
isp-rectifier (workspace rlib)          cam-isp [feature "rectifier"]
  types: FrameMetadata, ISPOptimizedParams   control/neural.rs (NeuralController)
  inference: OptimizedInference (tract)       rectifier_model.rs (mock ONNX, tests)
  register_injector.rs                       controller_api.rs (Controller enum)
        │                                    unified_pipeline.rs (with_default_model)
        └──────────────┬─────────────────────┤
                       ▼                     ▼
              cam-ipa  (enables cam-isp/rectifier)
              anw      (enables cam-isp/rectifier)
```

- `cam-isp/Cargo.toml`: `isp-rectifier = { path = "../../isp-rectifier", optional = true }`,
  `rectifier = ["isp-rectifier"]`.
- `cam-rust/cam-isp/src/control/neural.rs` holds an
  `Option<isp_rectifier::OptimizedInference>`, builds an
  `isp_rectifier::FrameMetadata` from frame statistics, and converts the
  returned `isp_rectifier::ISPOptimizedParams` into `IspParams`.
- The model files are committed in `isp-rectifier/models/` and are both probed
  on disk and `include_bytes!`-embedded into every artifact that links
  `cam-isp` with the feature (today the whole app core).
- `anw` and `cam-ipa` enable the feature, so `libsoftisp.so` carries tract and
  the model bytes, and the rectifier cannot be rebuilt or replaced on its own.

`cam-burn` has a separate Burn-based rectifier (`cam-burn/src/model.rs`,
`engine.rs`); it is not `isp-rectifier` and is out of scope here.

## 2. Target split

> **Superseded by phase 4.** The split below was the first step. The rectifier
> now registers through the engine ABI (`EngineHost`, `EngineBox`,
> `IspEngine`), and the model I/O types (`RectifierMetadata`,
> `RectifierParams`, the `From<&FrameMetadata>` projection) are private to
> `cam-rectifier` (`cam-rectifier/src/types.rs`), not a `cam-types` ABI.

```
cam-types                         cam-rectifier (cdylib+rlib)
  dynamic.rs ── engine ABI ──►       libcam_rectifier.so
    EngineBox / EngineFactory          implements IspEngine (RectifierEngine)
    EngineHost / RegisterEngines       types.rs: RectifierMetadata / Params
    ENGINE_ABI_REVISION                wraps isp-rectifier::OptimizedInference
                                       embeds the default ONNX model
                                       exports softisp_rectifier_register
        ▲
        │
cam-isp  ── engine.rs (the one registry)
   control/neural.rs selects "rectifier" by name
   no isp-rectifier dependency, no model bytes

isp-rectifier (workspace rlib) ── only cam-rectifier depends on it now
anw ── engine_loader dlopen()s libcam_rectifier.so beside the engines
```

Dependency direction after the split:

- `cam-types` ← `cam-isp` (already),
- `cam-types` + `cam-isp` + `isp-rectifier` ← `cam-rectifier`,
- `cam-rectifier` is **not** linked by `cam-isp`; the app loads its `.so`.

The rectifier implements `IspEngine` from `cam-isp`, exactly like the image
engines: there is one plugin trait and one host table, so the plugin needs no
bespoke ABI module.

## 3. ABI

> **Superseded by phase 4.** Everything in this section that describes a
> rectifier-specific ABI (`RectifierInference`, `RectifierBox`,
> `RectifierHost`, `RegisterRectifiers`, `RECTIFIER_ABI_REVISION`) is gone.
> `RectifierMetadata` / `RectifierParams` / `TONE_CURVE_POINTS` survive as
> plugin-private types in `cam-rectifier/src/types.rs` (no `repr(C)`, no host
> layout contract); `HISTOGRAM_BINS` stays in `cam-types::frame_metadata`.
> The engine ABI in `cam-types::dynamic` is the only plugin ABI, and
> `ENGINE_ABI_REVISION` (3) is the one handshake.

The historical design had all crossing types as `repr(C)` plain data in
`cam-types/src/rectifier.rs`:

```rust
pub const HISTOGRAM_BINS: usize = 256;
pub const TONE_CURVE_POINTS: usize = 7;

#[repr(C)] pub struct RectifierMetadata {
    pub histogram: [u32; HISTOGRAM_BINS],
    pub cct: f32, pub wb_gains: [f32; 3],
    pub exposure_time: f32, pub iso_gain: f32, pub target_brightness: f32,
    pub af_position: f32, pub af_sharpness: f32,
    pub awb_gains: [f32; 3], pub awb_confidence: f32,
    pub brightness: f32, pub contrast: f32, pub noise_level: f32,
    pub timestamp: u64,
}

#[repr(C)] pub struct RectifierParams {
    pub wb_gains: [f32; 3],
    pub ccm: [f32; 9],             // row-major, ccm[row * 3 + col]
    pub tone_curve_lut: [f32; TONE_CURVE_POINTS],
    pub zoom_factor: f32,
}

pub trait RectifierInference: Send {
    fn has_model(&self) -> bool;
    unsafe fn load_model(&mut self, path: *const c_char) -> bool;
    unsafe fn load_model_bytes(&mut self, bytes: *const u8, len: usize) -> bool;
    /// 0 and `out` filled on success, negative on failure.
    fn optimize(&mut self, metadata: &RectifierMetadata, out: &mut RectifierParams) -> i32;
}
```

- The histogram is inline (`[u32; 256]`, 1 KiB) instead of a `Vec` pointer: no
  ownership crosses the boundary and the plugin never frees core memory.
- Loading takes pointer + length (no Rust slices/`String`), per the boundary
  rule in `DYNAMIC_ENGINE_ABI.md` §Rules.
- `optimize` uses an out-parameter and an integer status instead of
  `Result<Option<_>>`.
- `RectifierBox { data, vtable }` and `rectifier_box()` mirrored
  `EngineBox`/`engine_box()`: the plugin created a `Box<dyn RectifierInference>`,
  the host reassembled it. This was sound only for same-compiler/same-source
  builds, exactly like the engine ABI.
- Registration mirrored the engines:

```rust
pub type RectifierFactory = cam_types::dynamic::PluginFactory<RectifierBox>;
pub type RegisterRectifier = cam_types::dynamic::RegisterPlugin<RectifierBox>;
pub type RectifierHost = cam_types::dynamic::PluginHost<RegisterRectifier>;
pub type RegisterRectifiers = cam_types::dynamic::RegisterPlugins<RectifierHost>;
```

The plugin exported two entry points during the engine unification
([`RECTIFIER_ENGINE_UNIFICATION.md`](RECTIFIER_ENGINE_UNIFICATION.md)):
`softisp_rectifier_register(EngineHost)` registered the `IspEngine` factories
`rectifier` (priority 100) and `rectifier_unloaded` (90), and
`softisp_rectifier_register_legacy(RectifierHost)` kept the old
`isp_rectifier` / `isp_rectifier_unloaded` controller factories until the
neural controller moved onto the engine registry. Both installed `host.log`
over their own `log` facade (`install_host_logger`), like every engine
library. **Phase 4 leaves only `softisp_rectifier_register`.**

The host registry lived in `cam-isp/src/rectifier_plugin.rs`
(`register_factory`, `create`, `is_available`, `host_table`); `create()`
picked the highest-priority factory and rebuilt the trait object from the
returned `RectifierBox`. **Deleted in phase 4**; `cam_isp::engine` is the
registry.

### Version handshake

`RectifierHost.abi_revision` carried
`cam_types::rectifier::RECTIFIER_ABI_REVISION` and `EngineHost.abi_revision`
carries `cam_types::dynamic::ENGINE_ABI_REVISION`. Each entry point checked its
own revision before the callbacks and returned -1 without registering on a
mismatch, logging through `host.log` when it was non-null. It also refused a
null `register`. As with the engines, the deploy must still ship artifacts
built from the same workspace and toolchain: the revision catches a stale
table, not a mismatched trait-object vtable.

Only the engine table survives (`ENGINE_ABI_REVISION`, currently 3). A stale
engine library fails closed with -1 at registration.

### Shared ABI reuse

The rectifier plugin reused the engine ABI's plumbing from
`cam_types::dynamic` instead of carrying a parallel copy:

- **Shared** (`cam-types/src/dynamic.rs`): `LogRecord`, `install_host_logger`
  (the plugin's `log` facade is routed to the host logger at registration),
  the `trait_object_box` / `trait_object_from_box` pair (the one split/rebuild
  implementation), the generic plugin aliases (`PluginFactory`,
  `RegisterPlugin`, `RegisterPlugins`), the host table (`PluginHost<Register>`
  - `EngineHost` is the one instantiation) and the ABI-revision convention
  (`abi_revision_matches`, `ENGINE_ABI_REVISION`).
- **Rectifier-specific** (`cam-types/src/rectifier.rs`, deleted in phase 4):
  the crossing data (`RectifierMetadata`, `RectifierParams`), the
  `RectifierInference` trait, the repr-C trait-object wrapper
  (`RectifierBox`), the rectifier names for the generic aliases
  (`RectifierFactory`, `RegisterRectifier`, `RegisterRectifiers`), its
  host-table name (`RectifierHost`) and the revision constant
  (`RECTIFIER_ABI_REVISION`).

Unifying the host tables added `abi_revision` to the engine table, so that was
an engine ABI change (all engine `.so` files rebuild with the core); the
rectifier table layout was unchanged at the time.

**Rule: new plugin plumbing goes into `cam-types::dynamic` first.** Anything a
plugin family could use - logging, trait-object transport, revision checks -
is added once in `dynamic` and reused; there is no second rectifier ABI to add
it to.

## 4. Model weights and loading

- Weights stay committed once, in `isp-rectifier/models/` (512 KiB FP32 /
  282 KiB FP16 / INT8 light variants).
- `cam-rectifier` embeds the default candidate bytes with `include_bytes!` and
  owns the filesystem probe list (`DEFAULT_MODEL_CANDIDATES`, dev/CI) plus the
  embedded fallback (device). `cam-isp` no longer knows any model path.
- `with_default_model()` in the core asks the registry for an instance; the
  factory returns an instance with the plugin's default model already loaded.
  If no plugin registered, the controller falls back to the rule-based
  analyzer (unchanged behaviour).
- `with_model(path)` / `load_from_bytes(bytes)` create an instance through the
  plugin's `isp_rectifier_unloaded` factory (no default-model load) and then
  call `load_model` / `load_model_bytes`, so tests and the CLI can still inject
  a model.

## 5. Feature gate and fallback

- `cam-isp`'s `rectifier` feature stays as the "neural controller path
  enabled" switch but becomes empty (`rectifier = []`): it gates the neural
  controller code, not a linked crate. `anw` and `cam-ipa` keep enabling it.
- Without the feature, `NeuralController` is the pure rule-based wrapper
  (unchanged).
- With the feature but no plugin loaded, `has_model()` is false and every
  frame uses the rule-based fallback (unchanged).
- The `rectifier` plugin path must never be required for the core to start: a
  missing `libcam_rectifier.so` is a warning, like a missing engine.

## 6. Tests without the real model

- Unit tests in `cam-isp` register an in-crate mock `RectifierInference`
  (`#[cfg(test)]`, deterministic params) through the same registry; they do
  not need tract.
- Integration tests (`cam-isp/tests/test_rectifier_integration.rs`,
  `test_neural_controller_onnx.rs`) link `cam-rectifier` as a dev-dependency
  (`rlib`) and call `softisp_rectifier_register` with an `EngineHost` whose
  register callback forwards to `cam_isp::engine::register_engine`
  (`tests/common/mod.rs::register_rectifier_engine`). This runs the real tract
  plan on the real and mock ONNX models, hermetically (tract is pure Rust).
- `cam-rectifier` has its own unit tests (params conversion, embedded model
  present); feature-vector packing is tested in `isp-rectifier`.

## 7. Packaging and deploy (NDK/Android)

The plugin joins the staged set exactly like an engine:

- `build-test-libs.sh`: `cam-rectifier` added to the `--engine` list and the
  default build set.
- `push-test-libs.sh`: `cam_rectifier` added to the engine copy loop and to
  `.tmp/shim-debug/pushed-libs.txt`.
- `build-apk.sh`: copy `libcam_rectifier.so` into the APK lib dir.
- `android-shim-app`: `libcam_rectifier.so` in `RUNTIME_DEPENDENCIES` and
  `OPTIONAL_DEPENDENCIES` (the shim stages and preloads it from Download).
- `anw/src/engine_loader.rs`: `("libcam_rectifier.so", "softisp_rectifier_register")`
  in the `ENGINE_LIBRARIES` list - the one registration path since phase 4
  ([`RECTIFIER_ENGINE_UNIFICATION.md`](RECTIFIER_ENGINE_UNIFICATION.md)).

Init order: `activity.rs` runs `cam_isp::init()` then
`engine_loader::register()` before the preview pipeline (and thus any
`NeuralController`) is built. A controller created earlier would silently fall
back; this is the same constraint the engine registry has.

## 8. Three-stage isolation and boundary rules

- Build/convert/inference isolation (AGENTS §8) is unchanged: the rectifier is
  a tract ONNX inference of a pre-trained model, not part of the ONNX→MNN ISP
  graph path. It stays a separate plugin from the ISP engine libraries.
- Only plain data crosses: repr-C structs, raw pointers, integers. No
  `String`, `Vec`, `Result`, `Option` or slices in the ABI.
- No unwinding across the boundary: the plugin entry point and the host
  callbacks must not panic across the FFI (`catch_unwind` is a follow-up, as
  for the engines).
- Never `dlclose` the plugin: it created trait objects that live for the
  process lifetime.
- Model bytes are never written to disk in release builds; the plugin loads
  from memory (`OptimizedInference` still needs a path for the tract API, so
  the plugin keeps the existing mkstemp-style temp-file bridge and removes it
  immediately, as today).

## 9. CI gate

- Add `cam-rectifier` to the clippy and lib-test crate loops.
- `cargo test -p cam-isp --lib --features rectifier` stays the rectifier gate
  (now with the plugin ABI).
- `cargo test -p cam-rectifier --lib`.
- `cargo test -p cam-isp --features rectifier --test test_rectifier_integration`
  (dev-dependency plugin).
- Feature matrix: `--all-features`, `cargo check -p cam-isp --no-default-features`.
- Full aarch64 NDK build for `libcam_rectifier.so`.

## 10. Assumptions and risks

- **ABI layout**: `[u32; 256]` histogram and the field order above are shared
  by both sides through `cam-types`; any change needs both artifacts rebuilt.
- **Trait object vtable**: `RectifierInference` crosses as data/vtable; adding
  a method requires rebuilding the plugin and the core.
- **`Send`**: the plugin's tract plan must be `Send` for the trait bound;
  assumed true (tract plans are thread-safe). If not, drop the supertrait.
- **Feature unification**: `cam-rectifier` pulls `isp-rectifier` with its
  default `onnx-runtime` feature; `cam-isp` no longer pulls it, so
  `libsoftisp.so` loses the tract dependency while the plugin keeps it.
- **Init order** (above): a controller built before the loader falls back.
- **Cargo.lock**: the new workspace member is resolved by the next cargo
  invocation; central must regenerate/commit it.
- **Two copies of cam-types statics** (registry is in cam-isp, ABI types in
  cam-types): the plugin must push into the host, never read its own registry.
- A stale `libcam_rectifier.so` from another build is undefined behaviour;
  `shim-debug.sh verify` covers the deployed md5s.

## 11. Work breakdown

1. `cam-types`: the rectifier ABI module.
2. `cam-isp`: plugin registry, neural controller on the ABI, drop the
   `isp-rectifier` dependency, tests.
3. `cam-rectifier`: the cdylib plugin crate with the embedded default model.
4. `anw` + shim + scripts: load/stage/push the plugin.
5. Docs: this file, `DYNAMIC_ENGINE_ABI.md`, `docs/overview/ROADMAP.md`.
