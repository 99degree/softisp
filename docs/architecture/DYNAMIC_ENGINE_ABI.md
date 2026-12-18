# Dynamic engine ABI

Goal: every ISP engine (Burn, Tract/ONNX, MNN, direct Vulkan, CPU) is built as
a standalone shared object and loaded at runtime, so an engine rebuild never
relinks the core and an engine can be swapped on the device without rebuilding
the app.

## Current state

- ABI types: `cam-types::dynamic` (`EngineBox`, `PluginHost` and its
  `EngineHost` instantiation, the generic `PluginFactory` / `RegisterPlugin` /
  `RegisterPlugins` aliases with their `EngineFactory` / `RegisterEngine` /
  `RegisterEngines` engine names, `ENGINE_ABI_REVISION`). Plain repr-C data
  only. `trait_object_box` / `trait_object_from_box` are the one split/rebuild
  pair both the engine and rectifier plugins use.
- The engine host table starts with `abi_revision` (currently 1,
  `ENGINE_ABI_REVISION`): every engine registration entry point checks it and
  returns -1 on a mismatch before reading any callback. This changed the
  `EngineHost` layout, so **all engine `.so` files must be rebuilt together
  with the core**; a stale engine library fails closed at registration instead
  of misreading the table.
- Logging crosses the boundary too: `EngineHost` carries a `log` callback,
  and each library installs it over its own copy of the `log` facade at
  registration (`cam_types::dynamic::install_host_logger`). Without it,
  every log call inside an engine library is silently dropped - each shared
  object links its own `log` statics and never sees the core's logger.
- Each engine library does its own native pre-initialisation before it
  publishes factories: MNN registers its Vulkan runtime
  (`ensure_mnn_vulkan_registered`) in `softisp_mnn_register`, because the
  runtime lives in the preloaded `libMNN_Vulkan.so` and is shared. Burn and
  tract create their device/plan lazily when an engine is built.
- Burn: `cam-burn` builds `rlib` + `cdylib`, exports
  `softisp_burn_register(host)` (`cam-burn/src/ffi.rs`).
- Tract: `cam-tract` builds `rlib` + `cdylib`, exports
  `softisp_tract_register(host)` (`cam-tract/src/ffi.rs`). It runs on the
  wgpu device (Vulkan on Android) through `tract-wgpu` when an adapter
  exists, and on the CPU otherwise.
- MNN: `cam-mnn` builds `rlib` + `cdylib`, exports `softisp_mnn_register(host)`
  (`cam-mnn/src/ffi.rs`), registering `mnn_vulkan_a` and `mnn_vulkan_b`.
- CPU: `cam-cpu` exports `softisp_cpu_register(host)` (`cam-cpu/src/ffi.rs`),
  registering `CPU`.
- Direct Vulkan: `cam-vulkan` exports `softisp_vulkan_register(host)`
  (`cam-vulkan/src/ffi.rs`), registering `direct_vulkan_a` / `direct_vulkan_b`.
- `anw/src/engine_loader.rs` `dlopen`s the list
  (`libcam_burn.so`, `libcam_tract.so`, `libcam_mnn.so`, `libcam_cpu.so`,
  `libcam_vulkan.so`) by name - the shim stages them (memfd) and preloads them
  like the core itself - and rebuilds each registered factory's trait object
  from its raw parts with `cam_types::dynamic::trait_object_from_box`. A
  same-named registration replaces the linked factory, so a loaded library is
  authoritative.
- Selection is at runtime: `SOFTISP_ENGINE` (env) or
  `setprop debug.softisp.engine <name>` picks `burn`, `tract`, `mnn`, `cpu` or
  `auto` (default: highest priority). If the preferred engine cannot build the
  pipeline, `Preview` falls through the remaining engines in priority order.
- The neural controller (rectifier) follows the same pattern:
  `cam-types::rectifier` is the ABI (plain-data `RectifierMetadata` /
  `RectifierParams`, the `RectifierInference` trait and a `RectifierHost`
  registration table), `cam-rectifier` builds `rlib` + `cdylib`
  (`libcam_rectifier.so`) and exports `softisp_rectifier_register` (the engine
  ABI, phase 2 of the engine unification) plus
  `softisp_rectifier_register_legacy` (the old `RectifierHost` table), and
  `anw/src/engine_loader.rs` loads it beside the engines. `cam-isp` no longer
  links `isp-rectifier`; its `rectifier` feature only gates the
  neural-controller path, which falls back to the rule-based analyzer when the
  plugin is absent. Design: `docs/architecture/RECTIFIER_PLUGIN_DESIGN.md`.
- Per-frame/engine geometry no longer downcasts: `IspEngine` has object-safe
  configuration hooks and `as_gpu()` -> `GpuEngine` with repr-C
  `GpuHandles`/`GpuBuffer`/`GpuDisplay` (`cam-isp/src/engine.rs`).

## Rules of the boundary

1. Only plain data crosses: pointers, integers, repr-C structs. No Rust
   enums/`Result`/`String`/slices in the ABI - error codes and out-params
   instead.
2. Statics are per shared object. The registry, `WGPU_SETUP` and any cache
   live once per `.so`; the library must push into the host, never read its
   own copy.
3. No unwinding across the boundary (`catch_unwind` at every entry point).
4. Both artifacts come from one workspace and one toolchain; a version
   handshake (git hash / rustc version / ABI revision) must make a mismatch
   fail closed.
5. Never `dlclose` a library that created trait objects or a wgpu runtime.

## Work

### 1. Harden the ABI (`cam-types::dynamic`)
- Landed: `ENGINE_ABI_REVISION` is the first field of the host table; every
  engine library checks it and returns -1 on mismatch. The engine and
  rectifier tables share the `PluginHost` layout, so there is one version
  convention (`abi_revision_matches`) instead of two handshakes.
- Open: an engine descriptor (name, priority, backend kind) so the host does
  not hardcode names.
- Open: panic guards in the host callback and in the engine library entry
  points (the rectifier entry point is already guarded).

### 2. Tract engine
- `cam-tract` composes the primitive ONNX graph, loads it as an optimized
  tract plan, feeds the frame and the chain's parameter tensors per frame,
  and decodes the display output.
- tract is on 0.23.11 and `tract-wgpu` is behind the default `wgpu`
  feature. `build()` applies `WgpuTransform` when `try_wgpu_context()`
  succeeds - uncovered ops stay on the CPU inside the same plan - and keeps
  the pure-CPU plan when there is no adapter or the transform fails.
  `SOFTISP_TRACT_CPU=1` forces CPU for A/B runs.
- 0.23 API notes: `SimplePlan` is two-parameter and lives in
  `tract_core::internal`, `model_for_read` yields an `InferenceModel` that
  needs `into_typed()`, the runnable plan is `Arc<SimplePlan>`, and tensor
  reads go through `tensor.view().as_slice()`.

### 3. MNN engine
- Landed: `libcam_mnn.so` exports `softisp_mnn_register`, which registers the
  Vulkan backend with the runtime and publishes `mnn_vulkan_a` /
  `mnn_vulkan_b`. The MNN runtime libs stay the shim's business (vulkan
  loader, libc++, retuned RUNPATH).
- Landed: MNN is linked only into `libcam_mnn.so`. `libsoftisp.so` has no
  `libMNN*.so` NEEDED entries (verified with `readelf`); `cam-ipa` no longer
  enables `cam-isp/mnn`, its `EngineManager` selects any registered engine
  (`mnn`/`tract`/`cpu`) by name with a priority fallback and shares the 3A
  controller through `IspEngine::share_controller`, and anw's MNN-only worker
  branches (`PreparedFrame`, `prepare`/`run_prepared`) are behind anw's `mnn`
  feature. Without an MNN checkout the `cam-isp` build script reuses the
  archived `libmnn_wrapper.a` instead of compiling the wrapper.

### 4. Direct Vulkan / CPU
- Landed: `libcam_cpu.so` and `libcam_vulkan.so` export the same registration
  entry points. The CPU engine is still registered by `cam_isp::init()` for
  consumers that do not load libraries (CLI, tests); in the app the loaded
  library replaces that factory by name.

### 5. Host loader (`anw`)
- Landed: `engine_loader` iterates the engine library list, registers each,
  and logs the outcome per library. A missing library is a warning, not a
  failure. `candidate_names()` returns the requested engine first, then the
  rest by priority, so a failed build falls through.

### 6. Packaging / deploy
- Shim `RUNTIME_DEPENDENCIES` lists the engine libraries; they are optional,
  so a missing one does not abort startup. `libcam_rectifier.so` is listed the
  same way.
- `build-test-libs.sh`, `build-apk.sh`: build each engine cdylib (and
  `cam-rectifier`).
- `push-test-libs.sh`: push them; `shim-debug.sh verify` covers their md5s.

### 7. Verification
- Per engine: unit tests, `-D warnings` clippy, a full aarch64 build.
- On device: `shim-debug.sh cycle`; check the log for the registration line
  of each engine and a clean first frame on each selected engine
  (`SOFTISP_ENGINE`).

## Risks

- Rust has no stable ABI: a library built by another compiler or against
  another lockfile is undefined behaviour. The handshake in (1) is the
  mitigation, and the deploy must ship matching artifacts.
- wgpu registers once per process: swapping a GPU engine needs a process
  restart.
- Two copies of a crate's statics (registry, upload cache, controller
  defaults) can silently diverge; any global state must be pushed to the
  host or explicitly shared.
- The trait object's vtable must match exactly: never add methods to
  `IspEngine`/`GpuEngine` without rebuilding every engine library.
- Engine fallback rebuilds the block chain per attempt: a failed engine may
  have already created global runtime state (wgpu device, MNN session), so
  fallback covers build failures, not a corrupted runtime.
