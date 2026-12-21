# Modularisation plan (continuous)

A rolling plan for turning SoftISP into small, abstract, systemic units with
clean APIs. It is meant to be **kept current**: every change that touches a
crate boundary updates the status table at the bottom.

Related: [`ARCHITECTURE.md`](ARCHITECTURE.md) (current overview),
[`PLATFORM_ISOLATION.md`](PLATFORM_ISOLATION.md) (platform/feature split),
[`BACKEND_EXTRACTION_PLAN.md`](BACKEND_EXTRACTION_PLAN.md) (M5/M8/M9
sequencing), [`../build/UNIFIED_BUILD.md`](../build/UNIFIED_BUILD.md) (why
boundaries affect build reuse).

## 1. Design principles

1. **Dependencies point inward.** Types and contracts have no dependencies;
   backends and platforms are leaves; the app shell is the only top.
2. **Core crates know nothing about platforms, targets or features.**
   `cfg(target_os)` and engine feature flags live in leaf crates.
3. **One reason to change per unit.** A unit owns one concern (graph, control,
   execution, capture, presentation, bindings).
4. **APIs are traits plus a small set of plain data types.** Engines implement
   `IspEngine`, blocks implement `IspBlock`, controllers implement
   `ControllerApi`, sources/sinks implement capture/presentation traits.
5. **No cycles, no god crate.** `cam-isp` must not reach up into engines or
   platforms.
6. **Every boundary is testable.** Each unit has its own tests; integration
   tests live with the app.

## 2. Current structure (snapshot)

```
cam-types
cam-isp        ~50 top-level modules: blocks, pipeline, profile, controller*,
               engine, cpu, onnx, warp, manager, optimizer,
               genetic, ... (the MNN engine stack moved to cam-mnn)
cam-mnn        MNN engine stack (backend extraction C1-C3): engine, sys,
               buffer, converter, session pool, dual, warp, integration
cam-core       debug, hal_bridge, logger, pipeline
cam-ipa        buffer, context, controller, engine_manager, error
cam-hal        traits
cam-hal-android / cam-hal-linux
cam-native-android
cam-onnx
cam-burn       Burn engine (owns the neural rectifier wiring)
cam-disp, cam-motion, cam-binder
anw            app shell: app, camera, pipeline, pipeline_runner,
               presentation, ahb_input, ahb_output, ahb_display, crashlog
```

Coupling hotspots found while reading the path:

- `cam-isp` mixes graph composition, 3A control, engine traits, CPU engine,
  direct Vulkan, ONNX/ORT, neural controller, profiles and app integration
  in one crate.
- `cam-ipa` hard-enables `cam-isp/mnn` and `cam-isp/rectifier`, so the core is
  compiled differently for every consumer.
- `anw` owns capture, presentation, AHB slots and the app lifecycle; the AHB
  slots are platform code living in the app.
- `softisp-anw` selects engines through `as_any` downcasts sprinkled through
  `app.rs` and `pipeline_runner.rs`.

## 3. Target units

```
                         ┌───────────────┐
                         │    anw        │  app shell / lifecycle
                         └──────┬────────┘
        ┌───────────────────────┼────────────────────────┐
        │                       │                        │
┌───────▼───────┐      ┌────────▼────────┐      ┌────────▼────────┐
│ capture       │      │  runner         │      │ presentation    │
│ (camera)      │      │ (engines+queue) │      │ (surface/AHB)   │
└───────┬───────┘      └────────┬────────┘      └────────┬────────┘
        │                       │                        │
      ┌────────▼────────┐
│ hal-android   │      │ engine backends │      │ native-android  │
│ hal-linux     │      │ mnn/vulkan/burn │      │ (AHB FFI)       │
└───────┬───────┘      └────────┬────────┘      └────────┬────────┘
        │                       │                        │
        └───────────────────────┼────────────────────────┘
                                ▼
                    ┌────────────────────────┐
                    │  cam-isp core          │
                    │  graph · control ·     │
                    │  stats · engine API    │
                    └───────────┬────────────┘
                                ▼
                    ┌────────────────────────┐
                    │  cam-types             │
                    └────────────────────────┘
```

| unit | crate / module | responsibility | API |
|---|---|---|---|
| Foundation | `cam-types` | pixel/frame formats, AHB bindings, shared param structs | plain types |
| Graph | `cam-isp::graph` | `IspBlock`, `GraphComposer`, profiles | `IspBlock`, `GraphComposer`, `PipelineProfile` |
| Control | `cam-isp::control` | 3A state machine, AWB/AE/tone/zone, CCM | `ControllerApi`, `IspController`, `IspParams` |
| Stats | `cam-isp::stats` | rolling stats, stat blocks | `RollingStats`, stats tensor names |
| Execution | `cam-isp::engine` | engine trait + registry | `IspEngine`, `EngineFactory`, `ProcessParams`, `OutputFormat`, `IspFrame` |
| CPU backend | `cam-isp::cpu` (or `cam-cpu`) | reference implementation | `IspEngine` |
| Backends | `cam-mnn`, `cam-vulkan`, `cam-burn`, ORT in `cam-onnx` | platform/GPU execution | `IspEngine` |
| Capture | `cam-hal`, `cam-hal-android`, `cam-hal-linux` | sensor/session frames | `FrameSource`, `CameraInfo` |
| Bindings | `cam-native-android` | safe AHB/fence FFI | `Ahb`, `AhbMapping`, `Fence` |
| Buffers | `cam-ipa` | pools, zero-copy policy | `BufferPool`, `MappedBuffer` |
| Presentation | `cam-present` (new) | surface/AHB output | `Presenter`, `SurfaceTarget` |
| Runner | `anw::pipeline_runner` | orchestration, reorder queue | `FrameRunner` |
| App | `anw::app` | activity, UI, lifecycle | `Preview` |

## 4. API contracts to stabilise

```rust
// Execution
trait IspEngine: Send + Sync {
    fn backend_name(&self) -> &'static str;
    fn build(&mut self, chain: IspChain, opset: i64) -> IspResult<()>;
    fn process(&self, params: &ProcessParams<'_>) -> IspResult<IspFrame>;
    fn controller(&self) -> &Mutex<IspController>;
}

// Graph
trait IspBlock: Send + Debug {
    fn id(&self) -> &str;
    fn nodes(&self) -> Vec<Vec<u8>>;
    fn opset_mode(&self) -> BlockOpsetMode;
}

// Control
trait ControllerApi {
    fn update(&mut self, stats: &StatsFrame);
    fn params(&self) -> IspParams;
}

// Capture / presentation
trait FrameSource: Send { fn next_frame(&mut self) -> Result<Option<RawFrame>, String>; }
trait Presenter: Send { fn present(&mut self, frame: &PresentFrame<'_>) -> Result<(), String>; }
```

The `as_any` downcast in `app.rs`/`pipeline_runner.rs` is the smell to remove:
engine-specific configuration should be part of `IspEngine`'s build input or a
small `EngineConfig` trait, so the app never matches on concrete types.

## 5. Dependency rules

Allowed edges:

```
cam-types        ← everything
cam-isp          ← cam-core, cam-ipa, cam-hal-*, backends, anw
cam-hal          ← cam-hal-android, cam-hal-linux
cam-native-android, backends, cam-hal-*  ← anw
```

Forbidden:

- `cam-isp` → any backend, HAL, platform crate or `anw`.
- `cam-isp` → `cfg(target_os)` (after the platform sweep).
- `cam-core`/`cam-ipa` → engine feature flags.
- `cam-burn` → `cam-isp` optional features (only the core API).

These can be enforced with a workspace test that parses `cargo metadata` and
asserts the dependency edges.

## 5b. Finer grain: tagged block types

The C pattern is a tag plus a payload:

```c
enum block_type { BLOCK_RAW_INPUT, BLOCK_BLC, BLOCK_TONE, ... };
struct block { enum block_type type; union { ... } payload; };
```

Each primitive block is one type and dispatch is a `switch` on the tag. The
Rust equivalents are:

| option | shape | trade-off |
|---|---|---|
| God enum | `enum Block { RawInput(RawInputBlock), Blc(BlcBlock), ... }` | exhaustive match and no vtable, but every new block edits one central type and every match; closed to downstream crates. AGENTS section 6 forbids replacing the trait object with this. |
| Status quo | `Box<dyn IspBlock>` | open and object-safe; one vtable hop per stage; no tag for introspection, profiling or serialisation. |
| **Hybrid (recommended)** | keep `dyn IspBlock`, add a non-exhaustive `BlockKind` tag | each block file declares its own kind once; `match` on the tag works without a central behavioural enum; stable names for logs and tests. |

The second, orthogonal refinement is the graph fragment itself. `IspBlock`
currently returns serialised protobuf (`nodes() -> Vec<Vec<u8>>`), so block
authors hand-assemble ONNX. A typed node IR (`Node { op: Op, inputs, outputs,
attrs }` with `enum Op`) would let each primitive block define its op as a type
and let `GraphComposer` own serialisation.

The detailed model is in [`BLOCK_TYPE_MODEL.md`](BLOCK_TYPE_MODEL.md): a
non-exhaustive `BlockKind` stage tag, `IspBlock::kinds()` returning every stage
a fused block replaces (`ToneBlock` = `[Tone, Gamma]`, `DemosaicCcmBlock` =
`[Demosaic, Ccm]`, the RAW head = `[Unpack, Normalize, Cfa, Blc]`), canonical
tensor aliases, and validation of `IspFusionPatterns` against the tags. A
separate refinement is the typed ONNX node IR (`Op` enum) replacing serialised
protobuf in `nodes()`.

## 6. Continuous plan

Status: `todo` · `doing` · `done` · `dropped`. Update on every boundary change.

| ID | Item | Status | Acceptance |
|---|---|---|---|
| M1 | Add an architecture check (dependency edges from `cargo metadata`) | todo | `cargo test -p cam-ci` (or cam-core) fails on a forbidden edge |
| M2 | Split `cam-isp::graph` (pipeline, profile, profile_builder, tensor names) | todo | core API documented; no backend imports |
| M3 | Consolidate `controller*`, `ae`, `af`, `ccm_engine`, `scene` under `control` with `ControllerApi` | todo | one public entry point; submodules private |
| M4 | Extract `cam-vulkan` (direct Vulkan engine + sys + shaders) | done | `cam-isp` has no `direct_vulkan` feature — the engine + sys + shaders now live in `cam-vulkan` |
| M5 | Move the ORT path into `cam-onnx` | todo | `cam-isp` has no `ort` feature/dependency |
| M6 | Move the rectifier controller into `cam-burn` | todo | `cam-isp` has no `rectifier` feature |
| M7 | Platform sweep: remaining `cfg(target_os)` into `cam-hal-*`/`cam-native-android` | todo | `grep cfg(target_os cam-isp` is empty |
| M8 | Extract `cam-mnn` (engine, sys, pool, converter, cc build) | done | `cam-isp` has no `mnn` feature — backend extraction C1-C3 landed 2026-12-21 |
| M9 | Stop `cam-ipa` forcing `cam-isp` features | todo | `cargo tree -p cam-isp -e features` shows no optional features |
| M10 | Add `FrameSource`/`Presenter` traits and remove engine downcasts from `anw` | todo | `app.rs`/`pipeline_runner.rs` have no `downcast_mut` |
| M11 | Extract `cam-present` from `anw` (presentation + AHB display) | todo | `anw` keeps only lifecycle/UI |
| M12 | Move AHB slots onto `cam-native-android` safe wrappers | todo | no raw `AHardwareBuffer_*` in `anw` |
| M13 | Publish a stable engine-selection API (no `as_any` in apps) | todo | one config trait |
| M14 | Document each unit's public API in `docs/api/` | todo | one page per unit |
| M15 | Add `BlockKind` + `IspBlock::kinds()` and tag the core blocks (B1-B4) | done | fused head covers its primitive stages; no behavioural god enum |
| M16 | Add tensor aliases and validate `IspFusionPatterns` against the tags (B6-B7) | doing | aliases done; pattern validation pending |
| M17 | Typed ONNX node IR (`Op` enum) instead of `nodes(): Vec<Vec<u8>>` | todo | blocks never touch protobuf bytes |
| M18 | Consolidate identity-like blocks (`Identity`, `BridgeIdentity`, `Passthrough`, `Stage`) into one block with a role | doing | dead `Passthrough`/`Stage` removed; `BridgeIdentity` still separate |
| M19 | Collapse the unpack/normalize/CFA head family (7 files) into one parameterised head with a strategy | todo | one head type; bit depth/packing are parameters |
| M20 | Split `blocks/stats.rs` (6 block types, 1000+ lines) into a `stats/` module | done | one file per stats block |
| M21 | Group `blocks/mod.rs` re-exports by family | done | readable module map; no API break |
| M22 | Declarative stage catalog keyed by `BlockKind` (C1-C7 in `BLOCK_CATALOG.md`) | todo | catalog chain equals the imperative builder before each cutover |

## 7. Verification per step

- `cargo fmt --all -- --check`
- per-crate `clippy -D warnings` (AGENTS section 3)
- light test tier (`./build.sh test`)
- architecture check (M1)
- on-device smoke test through the shim when the change touches the runtime path

## 8. Change log

| date | change |
|---|---|
| 2026-12-11 | Plan created from the path review; units and backlog defined. |
| 2026-12-11 | Added the tagged-block-type analysis (M15-M17). |
| 2026-12-11 | Catalog investigation `BLOCK_CATALOG.md` added (M22). |
| 2026-12-11 | `BlockKind` shipped for the demosaic family, tone/gamma, EE, the RAW head and the unpack/normalize/cfa/blc primitives; added simplification items M18-M21. |
