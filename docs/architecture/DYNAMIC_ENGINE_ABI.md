# Dynamic engine ABI - plan

Goal: every ISP engine (Burn, Tract/ONNX, MNN, direct Vulkan, CPU) can be
built as a standalone shared object and loaded at runtime, so an engine
rebuild never relinks the core and an engine can be swapped on the device
without rebuilding the app.

## Current state

- ABI types: `cam-types::dynamic` (`EngineBox`, `EngineHost`,
  `EngineFactory`, `RegisterEngine`, `RegisterEngines`). Plain repr-C data
  only.
- Burn: `cam-burn` builds `rlib` + `cdylib`, exports
  `softisp_burn_register(host)` (`cam-burn/src/ffi.rs`); `anw` loads
  `libcam_burn.so` by name (`anw/src/engine_loader.rs`), staged and preloaded
  by the shim like the core itself. Default feature: `burn-dynamic`.
- Tract: `cam-tract` builds `rlib` + `cdylib`, exports
  `softisp_tract_register(host)` (`cam-tract/src/ffi.rs`); the same loader
  resolves `libcam_tract.so`. CPU only for now (see the wgpu TODO below).
- Engine-specific calls no longer downcast: `IspEngine` has object-safe
  configuration hooks and `as_gpu()` -> `GpuEngine` with repr-C
  `GpuHandles`/`GpuBuffer`/`GpuDisplay` (`cam-isp/src/engine.rs`).
- ONNX: `OnnxEngine` is ORT-backed; `tract-onnx` is now used by `cam-tract`.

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
- Add `ABI_REVISION: u32` and a version struct passed to the library; the
  library returns an error on mismatch.
- Add an engine descriptor (name, priority, backend kind) so the host does
  not hardcode names.
- Add panic guards in the host callback and in the library entry point.

### 2. Tract engine
- New `TractEngine` crate `cam-tract` over `tract_onnx`: it composes the
  primitive ONNX graph, loads it as an optimized tract plan, feeds the frame
  and the chain's parameter tensors per frame, and decodes the display output.
- `crate-type = ["rlib", "cdylib"]`, export `softisp_tract_register(host)`;
  the loader resolves it as `libcam_tract.so`.
- Unit tests with the mock rectifier model, hermetic on CPU.
- **TODO - tract on the GPU (wgpu):** tract has no wgpu backend (its GPU
  support is CUDA and Apple Metal), so the engine runs on the CPU today. The
  options, in order of cost:
  1. Split the graph: run the tract plan for the ops it handles well and
     hand the heavy convolutions to a Burn/wgpu subgraph.
  2. Add a wgpu execution backend to tract (large, upstream-scale).
  3. Keep tract as the CPU reference engine and use Burn for the GPU path.
  Until one lands, `tract` is selected explicitly and Burn stays the
  default GPU engine.

### 3. MNN engine
- `MnnEngine` already talks to `libMNN*.so`; wrap it in a `libmnn_isp.so`
  exporting `softisp_mnn_register`. The MNN runtime libs stay the shim's
  business (vulkan loader, libc++, retuned RUNPATH).

### 4. Direct Vulkan / CPU
- `DirectVulkanEngine` and `CpuEngine` get the same registration entry
  points; the CPU one is the always-available fallback and can stay linked
  into the core.

### 5. Host loader (`anw`)
- Generalize `burn_loader` to `engine_loader`: iterate a configured list
  (`SOFTISP_ENGINE_LIBS`, default `libcam_burn.so libtract.so libmnn_isp.so`),
  `dlopen` by name, register, log the outcome per library. A missing library
  is a warning, not a failure.

### 6. Packaging / deploy
- Shim `RUNTIME_DEPENDENCIES`: add the engine libraries.
- `build-test-libs.sh`, `build-apk.sh`: build each engine cdylib.
- `push-test-libs.sh`: push them; `shim-debug.sh verify` covers their md5s.

### 7. Verification
- Per engine: unit tests, `-D warnings` clippy, a full aarch64 build.
- On device: `shim-debug.sh cycle`; check the log for the registration line
  of each engine and a clean first frame on each selected engine
  (`SOFTISP_ENGINE` / build-time default).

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
