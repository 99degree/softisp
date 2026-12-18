# cam-burn / cam-isp decoupling: coupling map and staged migration plan

Status: design brief · 2026-12-19 · read-only audit of `agent-burn-camisp-decouple`
(based on `origin/master` `368e1ed5`). No code changes; this document is the
input for the phase work the main agent lands.

Roadmap note being addressed (2026-12-18, "cam-burn IR-IR default/fallback
fence"): *"Coupling remains: runtime-graph composition uses
`cam_isp::pipeline::GraphComposer`/`IspBlock` and cam-burn still depends on
cam-isp for engine/controller/params/frame/tensor-name contracts. Full
dependency removal would require moving shared ISP contracts out of cam-isp."*

Related docs:
[`ENGINE_COMMON_ANALYSIS.md`](ENGINE_COMMON_ANALYSIS.md) (reuse matrix, §2),
[`BACKEND_EXTRACTION_PLAN.md`](BACKEND_EXTRACTION_PLAN.md) (engine extraction
is circular without a contract layer),
[`MODULARIZATION_PLAN.md`](MODULARIZATION_PLAN.md) (M2 split `cam-isp::graph`,
M17 typed ONNX node IR; §5 dependency rule "cam-burn → cam-isp optional
features (only the core API)"),
[`DYNAMIC_ENGINE_ABI.md`](DYNAMIC_ENGINE_ABI.md) (the C ABI plugin boundary in
`cam_types::dynamic`).

---

## 1. Coupling inventory

Every `cam_isp::` reference in cam-burn, grouped by purpose. Counts are
`cam_isp::`-qualified use sites in non-test code unless noted; cam-burn reaches
most contract types through `pipeline/mod.rs`'s imports plus `use super::*`
re-use in `pipeline/{chain,kind,spec,exec,runtime,stats,decode}.rs`, so the
file list below is the *import surface*, not the usage surface.

Import surface (13 files): `src/engine.rs`, `src/features.rs`, `src/ffi.rs`,
`src/model.rs`, `src/onnx_compat.rs`, `src/pipeline/mod.rs`,
`src/pipeline/runtime_graph.rs`, `build.rs` (feature `onnx-import`),
`examples/dump_onnx.rs`, `examples/lower_runtime.rs`, plus test-only uses in
`engine.rs`, `pipeline/mod.rs`, `pipeline/runtime_graph.rs`. (~30 distinct
public cam-isp items across 12 cam-isp modules.)

### A. Engine contract — `cam-isp/src/engine.rs`

| item | defined | cam-burn use sites |
|---|---|---|
| `IspEngine` trait | engine.rs:441 | impl for `BurnEngine` engine.rs:926–1130; `engine_box::<dyn IspEngine>` ffi.rs:13,22–31 |
| `GpuEngine` trait | engine.rs:615 | impl engine.rs:1083–1120 (`as_gpu` engine.rs:1073) |
| `GpuHandles` / `GpuBuffer` / `GpuDisplay` | engine.rs:575/590/606 | engine.rs:1084–1110 (wgpu handoff) |
| `ProcessParams<'a>` | engine.rs:156 | engine.rs (process/process_frame/tuned_params :539–655, :791, :1039), pipeline/mod.rs:20,196, features.rs:9,169, runtime_graph tests:1028 |
| `OutputFormat` | engine.rs:43 | pipeline/mod.rs:20,72–84 (all 11 variants), engine.rs decode path, runtime_graph tests:1028 |
| `register_engine` / `EngineFactory` | engine.rs:691/366 | engine.rs:10,1197–1227 (three backend registrations) |
| `select_engine_by_name` | engine.rs:784 | engine.rs tests:1234 |

`IspEngine` is the anchor: its signatures reference `IspBlock`,
`IspController`, `IspFrame`, `ProcessParams`, `IspResult`, and
`cam_types::frame_metadata::FrameMetadata`. The trait is implemented by every
engine crate in the workspace (cam-burn, cam-tract, cam-mnn, cam-cpu,
cam-vulkan, cam-rectifier — all six depend on `cam-isp`), plus the in-cam-isp
engines (MnnEngine, CpuEngine, DirectVulkanEngine, OnnxEngine, DualGpuEngine)
and cam-core's `ApplicationHolder` (cam-core/src/lib.rs:9–16).

### B. Error type — `cam-isp/src/error.rs`

`IspError` (14 variants, error.rs:11) + `IspResult<T>` (error.rs:88). Used in
9 cam-burn files: engine.rs (23 refs), pipeline/exec.rs (32), decode.rs (13),
stats.rs (11), kind.rs, spec.rs, runtime.rs, runtime_graph.rs, pipeline/mod.rs.
cam-burn defines its own `BurnEngineError` (src/error.rs, thiserror) and maps
it via `to_isp_error` (engine.rs:1132) because the trait boundary returns
`IspResult`. Note the two cam-isp-internal `From` impls on `IspError`:
`From<PipelineError>` (error.rs:90, `crate::pipeline::builder`) and
`From<HdrError>` (error.rs:107) — relevant for any move (§3, Phase 2).

### C. Frame / params types — `cam-isp/src/pipeline/types/frame.rs`

| item | defined | cam-burn use sites |
|---|---|---|
| `IspFrame` | frame.rs:136 | engine.rs:12,791,878,1039 (`process` return type) |
| `IspAuxOutput` | frame.rs:72 | engine.rs:12,889 |
| `FramePhaseTimings` | frame.rs:15 | engine.rs:12,904 |
| `ExternalBuffer` | frame.rs:184 | pipeline/mod.rs:23, runtime.rs:71, exec.rs:897,910 (zero-copy output) |

Already built on cam-types primitives: `IspFrame.data: cam_types::FrameBytes`,
`format: cam_types::FrameFormat`.

### D. Controller / 3A — `cam-isp/src/control/`

- `IspController` (control/isp.rs:26) — the deepest coupling: 40 references.
  engine.rs owns `Arc<Mutex<IspController>>` (:198), feeds stats
  (:666–715: `update_channel_stats`, `update_tone_stats`, `update_histogram`,
  `update_zone_stats`, `init_zone_stats`, `write_stats`, `rotate_stats`),
  reads state (:764–772, :818–819 `set_vcm_position`), implements
  `controller()`/`share_controller()` (:1035, :1060); pipeline/mod.rs:19,199,233;
  features.rs:9 (`ready_stats`, `ae_state.smoothed_exposure_ns/iso`,
  `estimated_cct`); runtime_graph tests:1027.
- `guard_awb_gains` (control/awb.rs:294) — engine.rs:533.
- `sanitize_ccm` (control/ccm_engine.rs:253) — engine.rs:524.

The `IspEngine` trait itself exposes the controller in two method signatures
(`controller() -> &Mutex<IspController>`, `share_controller(&Arc<Mutex<…>>)`,
engine.rs:494,510), so the controller *type* is part of the contract surface
even though the 3A state machine is cam-isp implementation.

### E. ISP params — `cam-isp/src/isp_params.rs`

`IspParams` (:10), `WbParams` (:152), `CcmParams` (:187), isp `ToneParams`
(:220). model.rs:8 (`RectifierOutput::to_isp_params`), engine.rs:544,582,606,
617–618,825,917 (`IspParams::identity`), pipeline/mod.rs:22, runtime_graph
tests:1029. Module imports only `std::collections::HashMap` — no cam-isp
internal deps. Distinct from `cam_types::ToneParams` (cam-types/src/lib.rs:132),
which is the process/display tone already in `ProcessParams`.

### F. Block graph / compose — `cam-isp/src/pipeline/`

- `IspBlock` trait (types/block.rs:11–280): runtime_graph.rs:874
  (`RuntimeSession::from_blocks` takes `&[&dyn cam_isp::pipeline::IspBlock]`),
  pipeline/mod.rs:23, chain.rs (linked-list walk via `next()`), kind.rs
  (`rotate_mode()`, `is_stats_preprocess()`, `id()`), spec.rs
  (`extra_inputs()`, `extra_input_defaults()`), exec.rs (chain refs),
  build.rs:21, both examples. Test uses: pipeline/mod.rs:162, engine.rs:1238.
- `GraphComposer::compose_from_vec_with_mode` (types/mod.rs:42):
  runtime_graph.rs:878–883 (the IR-IR compose boundary, with the explicit
  "Coupling note" comment at :864–867), build.rs:74–80, examples.
- `BlockOpsetMode` (block.rs:280): runtime_graph.rs:882, pipeline/mod.rs:23,
  kind.rs:93 (`set_opset_mode(Primitive)`), build.rs, examples, engine.rs
  tests:1235.

### G. Profile — `cam-isp/src/profile/mod.rs`

`PipelineProfile` (:17) with `build_blocks` / `build_aux_blocks`: kind.rs:19–25
(`PipelineKind::profile()` → LITE/MED/HEAVY/FUSED) and :84–97
(`canonical_blocks_with` — the chain cam-burn's generated models and
`detect_kind` structural matching are built from), pipeline/mod.rs:24,437,
engine.rs tests:1236–1243, build.rs:57–63, examples. **This is cam-isp
implementation** (concrete block-chain definitions), not a contract: the
profile builders instantiate cam-isp's 52 blocks.

### H. Tensor names — `cam-isp/src/tensor_names.rs`

12 alias constants + `ccm_matrix_aliases()` imported at pipeline/mod.rs:25–30,
consumed at pipeline/runtime.rs:120–225 (per-frame param folding: WB gains,
demosaic CCM W/B, BLC, white level, bayer pattern, tone inv-gamma/contrast/
brightness/exposure, clip 0/1). Pure `&str` constants — no deps. cam-tract
uses the same module (cam-tract/src/engine.rs:300).

### I. Runtime config — `cam-isp/src/runtime_config.rs`

`Flag` (:15) — engine.rs:28,33,124,137 (three debug flags:
`SOFTISP_BURN_RECTIFIER_STRIDE`, `SOFTISP_BURN_STATS_STRIDE`,
`SOFTISP_BURN_RUNTIME_GRAPH`). Env/property/marker reader; std-only deps.

### J. ONNX proto — `cam-isp/src/onnx/proto.rs`

`Proto` (:39) — onnx_compat.rs:5,194–199,326–329 (builds TensorProto/Constant
nodes for squeeze-axis / concat-shape / bool-comparison normalization). Also
`include!`d into build.rs. ENGINE_COMMON_ANALYSIS item 13 marks `onnx_compat`
as no-go for a new crate (single consumer engine, two call sites); the proto
helper itself is shared with ~20 cam-isp block modules.

### K. Concrete blocks — `cam-isp/src/blocks/`

`DisplayBlock`, `VignettingBlock` (pipeline/mod.rs:18), `RawInputBlock`
(pipeline/mod.rs tests:162), `RotateBlock` (tests:459). Implementation
detail; cam-tract also uses `VignettingBlock::gain_map_channels`
(cam-tract/src/engine.rs:179).

### L. bayer planes — already shared (zero-risk switch available)

`gains_by_plane`, `planes_to_rgb` (engine.rs:8; pipeline/mod.rs:17),
`plane_channels` (tests:252). **cam-isp re-exports `cam_engine_common::bayer`
verbatim** (cam-isp/src/lib.rs:14: `pub use cam_engine_common::bayer as
bayer_planes;`). cam-burn already depends on `cam-engine-common`; switching
these three sites to `cam_engine_common::bayer` removes the import with zero
behavior change.

### M. build.rs + examples (feature `onnx-import`, maintenance-only)

build.rs:21–23 (`GraphComposer`, `BlockOpsetMode`, `IspBlock`,
`PipelineProfile`; optional build-dependency `cam-isp`), examples/dump_onnx.rs
and examples/lower_runtime.rs (same surface). The generated models themselves
(`src/generated/*.rs`) contain **no** cam-isp references — the fallback's
coupling is indirect: `detect_kind`/`canonical_chain_ids` (kind.rs) build
cam-isp profile chains for structural matching, and runtime.rs binds params by
tensor_names aliases.

### N. Tests (cam-isp items in cam-burn test code)

engine.rs:1234–1236 (`select_engine_by_name`, `BlockOpsetMode`,
`PipelineProfile`), :1344 (`IspController::new` + zone-stats fields), :1547,
:1591 (`IspParams::identity`); pipeline/mod.rs:162 (`RawInputBlock`), :252
(`plane_channels`), :459 (`RotateBlock`); runtime_graph.rs:1027–1029
(`IspController`, `OutputFormat`/`ProcessParams`, `IspParams`). 61 cam-burn
tests today (ROADMAP 2026-12-18 batch note); all must stay green through
every phase.

---

## 2. Contract vs implementation; where a contract layer could live

### Dependency direction (verified from the workspace Cargo.tomls)

```
cam-types  ◄── cam-engine-common ◄── cam-isp ◄── cam-core
   ▲              ▲      ▲   ▲        ▲
   │              │      │   │        ├── anw (host; also cam-types::dynamic ABI)
   └──────────────┴──────┴───┴── cam-burn, cam-tract (also cam-isp)
                                 cam-mnn, cam-cpu, cam-vulkan, cam-rectifier (cam-isp)
                                 cam-hal → cam-types only
```

- `cam-types` is the bottom crate and **already hosts the plugin C ABI**
  (`cam_types::dynamic`: `EngineBox`, `EngineHost`, `ENGINE_ABI_REVISION`,
  `engine_box`/`trait_object_from_box`) plus several contract-adjacent types:
  `FrameFormat`, `ToneParams` (process tone), `AhbBinding`/fence tokens,
  `FrameBytes`, `MmapVec`/`Pod`, `FrameMetadata`.
- `cam-engine-common` sits below cam-isp, depends only on cam-types, and its
  charter (src/lib.rs doc) is *pure functions over arrays*, "always-on,
  imports nothing feature-gated". It already owns `bayer`, `display`,
  `folding`, `frame_stats`, `geometry`, `stats`.
- `cam-isp` → cam-types + cam-engine-common; every engine crate → cam-isp.
- A new crate would have to sit below cam-isp (cam-isp re-exports would keep
  existing paths working). AGENTS.md §4 forbids new workspace crates without
  discussion; ENGINE_COMMON_ANALYSIS §3 already ran that discussion for pure
  math and concluded cam-engine-common is enough for it.

### Classification

**Contract layer** (needed by every engine; candidates to move down):
`IspError`/`IspResult` (B), `IspFrame`/`IspAuxOutput`/`FramePhaseTimings`/
`ExternalBuffer` (C), `isp_params` (E), `tensor_names` (H),
`runtime_config::Flag` (I), `IspBlock`/`BlockOpsetMode`/`GraphComposer`/
ONNX `Proto` (F, J), and the engine trait set (A). The C-ABI boundary in
`cam_types::dynamic` is *already* the stability contract for plugin loading;
the Rust trait layer above it is what this plan targets.

**cam-isp implementation** (must NOT move for decoupling purposes):
- `IspController` + the whole `control/` module (AE/AWB/CCM/scene/zone/tone/
  exposure/analyzer) — the 3A state machine. Exception: the *type* must remain
  reachable from the `IspEngine` signatures until the trait changes (§4).
- `PipelineProfile::build_blocks`/`build_aux_blocks` and every concrete block
  (G, K) — chain definitions are cam-isp's product; cam-burn's canonical-chain
  matching consumes them by design.
- The engine registry statics (`register_engine`/`select_engine_by_name`) —
  each shared object has its own registry copy and the host (anw) links
  cam-isp to reach it (ffi.rs doc comment; anw/src/engine_loader.rs).
- `ExternalBuffer`'s SAFETY contract wrappers (ENGINE_COMMON_ANALYSIS item
  12: no-go), `onnx_compat` (item 13: no-go), controller-feed adapters
  (item 10: intentional per-engine divergence).

**Home recommendation:** no new crate in this plan. Phase 1 creates a
re-export boundary *inside* cam-isp (`cam_isp::contracts`), Phases 2–3 move
leaf items down into **cam-types** (the crate that already owns the ABI and
the frame primitives) with `pub use` re-exports kept in cam-isp so no
downstream path breaks. Phase 4 (block graph/compose) stays in cam-isp behind
the boundary until M17 (typed ONNX node IR) or a discussed new crate resolves
it. This matches MODULARIZATION_PLAN §5's stated target — cam-burn depends on
"only the core API" of cam-isp — without a workspace-structure change.

Why not cam-engine-common for the contract layer: its charter is pure
functions over arrays and it must not import feature-gated code; `IspEngine`
/`IspBlock` are trait objects with linked-list `Box<dyn>` ownership and the
composer pulls in ONNX serialization — stretching the charter would recreate
the "everything in one crate" problem at a smaller scale. Why not a new
`cam-isp-contracts` crate now: it is the right *end state* only if the
contract surface keeps growing; until then the re-export seam delivers the
same decoupling (single import surface, mechanical later move) at zero
structural risk.

---

## 3. Staged migration plan

Every phase is compile-safe on its own, keeps all 61 cam-burn tests and the
§3 CI gate green, and is one atomic commit (or a small series). cam-isp keeps
`pub use` re-exports of everything that moves, so cam-core/anw/cam-ipa and the
other five engine crates are untouched until they opt in later.

### Phase 0 — zero-risk re-point (smallest useful step)

Scope: cam-burn only. Switch the three `cam_isp::bayer_planes` sites
(engine.rs:8, pipeline/mod.rs:17, :252) to `cam_engine_common::bayer`
(identical code — cam-isp re-exports it verbatim). No cam-isp change.
Risk: ~zero (same functions, different path).
Verification: `cargo fmt --all -- --check`;
`cargo clippy -p cam-burn --lib -- -D warnings`;
`cargo test -p cam-burn --lib --no-fail-fast` (default features).

### Phase 1 — explicit contract boundary (`cam_isp::contracts`)

Scope: cam-isp adds `src/contracts.rs` (or `contracts/mod.rs`): pure
`pub use` re-exports of exactly the contract items from §2 (error, frame
types, isp_params, tensor_names, runtime_config::Flag, engine trait set,
IspBlock/BlockOpsetMode/GraphComposer/Proto), with a module doc naming each
item's classification and pointing here. cam-burn re-points its contract
imports to `cam_isp::contracts::*` (mechanical; keeps behavior identical).
The existing `cam_isp::error`/`::engine`/… paths keep working (re-exports of
re-exports), so nothing else changes. Purpose: one greppable seam, a documented
answer to "what may a backend depend on", and the exact list a future contract
crate would contain.
Risk: low (re-exports only; possible name-collision care in `contracts.rs`
itself, e.g. two `ToneParams` — alias as `isp_params::ToneParams` vs
`cam_types::ToneParams` in the doc).
Verification: fmt + per-crate clippy loop (§3) for cam-isp (`--features
rectifier`) and cam-burn; `cargo test -p cam-burn --lib`;
`cargo test -p cam-isp --lib --features rectifier --no-fail-fast`.

### Phase 2 — move leaf contract items down to cam-types (move-down, re-export-up)

Scope, in dependency order, each its own commit:
1. `tensor_names` constants → `cam_types::tensor_names` (pure `&str` consts;
   cam-isp `pub use`).
2. `runtime_config::Flag` → `cam_types::runtime_config` (std-only reader;
   cam-isp `pub use`).
3. `isp_params` module → `cam_types::isp_params` (imports only std;
   cam-isp `pub use`).
4. `IspError`/`IspResult` → `cam_types::error`. The two cam-isp-internal
   `From` impls (`From<PipelineError>`, `From<HdrError>`, error.rs:90,107)
   **stay in cam-isp** — `impl From<LocalType> for ForeignType` is legal under
   the orphan rule (local type as type argument), and the `?` conversions in
   unified_pipeline.rs:908,913 keep working. cam-isp `pub use
   cam_types::error::{IspError, IspResult}`.
cam-burn switches each moved item to its `cam_types::` path (or keeps the
`cam_isp::contracts` path — both resolve to the same type; prefer cam_types
paths in cam-burn to make the boundary real).
Risk: medium-low. Watch: (a) any cam-isp module that does
`crate::error::IspError` keeps compiling via the re-export, but check
`pub use` glob collisions in cam-isp's prelude-style re-export lines;
(b) `IspError` variants mention MNN/ONNX backends — harmless strings, do not
rename in this phase; (c) serde derives: none of these types derive serde
today, so no new cam-types deps.
Verification: full §3 gate (fmt, per-crate clippy loop, per-crate lib tests,
doc tests) + `cargo test -p cam-burn --lib` + `cargo check -p cam-isp
--all-features` minus the MNN-gated pieces per the §3 caveat (no MNN libs on
this machine: use `--features rectifier` / `--no-default-features` doc tests).
Do **not** enable `onnx-import` for verification — it rewrites
`src/generated/` (see Phase 5 note).

### Phase 3 — frame types down to cam-types

Scope: `IspFrame`, `IspAuxOutput`, `FramePhaseTimings`, `ExternalBuffer` →
`cam_types::frame` (after Phase 2, their only non-cam-types deps —
`FrameBytes`, `FrameFormat`, `IspParams`, `ExternalBuffer` itself — are all in
cam-types). cam-isp `pub use cam_types::frame::*` and deletes the local
definitions from `pipeline/types/frame.rs` (keeping the module as a re-export
shim so `cam_isp::pipeline::IspFrame` keeps working). cam-burn re-points.
Risk: medium. `IspFrame` is constructed in many cam-isp modules (cpu,
mnnengine, blocks) — all keep compiling through the re-export, but the
re-export must be exhaustive (check for `pub use super::frame::*` chains in
`pipeline/types/mod.rs`). `ExternalBuffer`'s `unsafe impl Send/Sync` and doc
contract move verbatim (ENGINE_COMMON_ANALYSIS item 12: do not restructure).
Verification: §3 gate + cam-burn lib tests + `cargo check --all-targets` for
cam-isp/cam-core/anw to catch any path that broke (the FrameBytes
`Vec::as_slice` lesson from ROADMAP 2026-12-17: type moves ripple into
examples/integration tests the `--lib` gate misses).

### Phase 4 — block graph / compose boundary: fence, then decide

Scope: `IspBlock`, `BlockOpsetMode`, `GraphComposer`, ONNX `Proto` **stay in
cam-isp** but are only reachable (for backends) through `cam_isp::contracts`
(Phase 1 already enforces this by import discipline; optionally add the
MODULARIZATION_PLAN M1 architecture test that parses `cargo metadata` and
flags new direct `cam-isp::` imports in engine crates outside the contracts
list). The runtime-graph compose call (runtime_graph.rs:878) keeps using
`GraphComposer` — removing it requires either:
- (a) a discussed new crate below cam-isp hosting the trait + composer +
  proto (the composer's wiring/validate/report modules drag in `BlockKind`/
  `IspFusionPatterns`, so this is a multi-crate job, not a file move); or
- (b) M17's typed ONNX node IR replacing the `nodes() -> Vec<Vec<u8>>` +
  protobuf-byte surface, after which cam-burn's `onnx_compat` normalizers
  consume the typed IR instead of `Proto`; or
- (c) cam-burn owning its chain definition (its own profile/chain builder
  instead of `PipelineProfile::build_blocks`) — the only path that removes the
  *runtime* compose coupling entirely, and the largest scope of all (it
  duplicates the canonical-chain contract the generated models and
  `detect_kind` depend on).
Recommendation: land the fence (a-test + contracts discipline) now; schedule
(b) via M17; treat (c) as a separate roadmap item requiring user discussion.
Risk of the fence itself: ~zero. Risk of (a)/(c): high — do not start without
a ROADMAP entry and sign-off (AGENTS.md §6: no large refactors without one).
Verification for the fence: `cargo test -p cam-ci`-style edge test if M1
lands; otherwise grep audit + §3 gate.

### Phase 5 — maintenance-path notes (no action required now)

- `build.rs` + `examples/` keep their `onnx-import`-gated cam-isp usage:
  already fenced behind an optional build-dependency and a maintenance-only
  feature; regenerating is a user/main-agent action that rewrites
  `src/generated/`, so verification runs must not enable the feature
  incidentally.
- Generated-model fallback (`src/generated/*.rs`): no cam-isp references;
  its coupling is only through `detect_kind`/`canonical_chain_ids` (profile
  chains) and tensor_names (Phase 2 moves the latter under cam-types, which
  does not change the chain contract).
- `IspEngine`/`GpuEngine`/registry: **must not move** (§4) — see below.

### Verification cheat-sheet (main agent)

```bash
# every phase
cargo fmt --all -- --check
cargo clippy -p cam-isp --lib --features rectifier -- -D warnings
cargo clippy -p cam-burn --lib -- -D warnings
cargo test -p cam-burn --lib --no-fail-fast
cargo test -p cam-isp --lib --features rectifier --no-fail-fast

# phases 2–3 (moves ripple): full §3 gate incl.
cargo check -p cam-core --all-targets   # and anw where buildable
cargo test --workspace --doc --no-default-features --no-fail-fast

# worktree hygiene (AGENTS.md §1.10): touch + clean before each build
find . -name '*.rs' -not -path './target/*' -exec touch {} +
cargo clean -p cam-burn -p cam-isp -p cam-types -p cam-engine-common
```

---

## 4. What must NOT move (for now)

1. **`IspEngine` / `GpuEngine` traits and the engine registry** stay in
   cam-isp until *all* engines agree on a contract home. Six engine crates +
   cam-core + anw + cam-ipa reference `cam_isp::engine`; the trait's signatures
   embed `IspController`, `IspBlock`, `IspFrame`, `ProcessParams`. Moving the
   trait before the controller/block/frame contracts are settled (Phases 2–3)
   would force a simultaneous move of the 3A controller — i.e. most of
   cam-isp's `control/` module — in one changeset. The C ABI
   (`cam_types::dynamic`, `ENGINE_ABI_REVISION`) is already the cross-SO
   stability boundary; the Rust trait does not need to move for plugins to
   work.
2. **`IspController` and the `control/` 3A modules** (ae/awb/ccm_engine/scene/
   zone/tone/exposure/analyzer/neural) — implementation, with intentional
   per-engine guard divergence (ENGINE_COMMON_ANALYSIS item 10). The
   `guard_awb_gains`/`sanitize_ccm` helpers cam-burn calls are cam-isp policy;
   they may later be re-exported through `contracts`, not moved.
3. **`PipelineProfile::build_blocks`/`build_aux_blocks` and all concrete
   blocks** — the canonical chain *is* cam-isp's product; cam-burn's
   structural matching and committed generated models are defined against it.
4. **`ExternalBuffer` SAFETY wrappers, `onnx_compat`, wgpu/AHB handoff code**
   — contract-critical or single-consumer (ENGINE_COMMON_ANALYSIS items 4,
   12, 13: no-go).
5. **cam-isp's in-crate engines** (MnnEngine, CpuEngine, DirectVulkanEngine,
   OnnxEngine, DualGpuEngine) — extracting them is BACKEND_EXTRACTION_PLAN's
   job (M5/M8), circular until the contract layer exists; this plan is the
   unblocker, not the extractor.

## 5. Summary table

| phase | change | crates touched | risk | gate |
|---|---|---|---|---|
| 0 | bayer_planes re-point | cam-burn | ~zero | fmt+clippy+tests (cam-burn) |
| 1 | `cam_isp::contracts` re-export seam; cam-burn re-points | cam-isp, cam-burn | low | fmt+clippy+tests (cam-isp, cam-burn) |
| 2 | tensor_names, Flag, isp_params, IspError/IspResult → cam-types (re-export up) | cam-types, cam-isp, cam-burn | med-low | full §3 gate |
| 3 | IspFrame/IspAuxOutput/FramePhaseTimings/ExternalBuffer → cam-types | cam-types, cam-isp, cam-burn (+check cam-core/anw) | medium | full §3 gate + `--all-targets` |
| 4 | compose surface fenced behind contracts; M1 edge test; M17/(c) deferred | cam-isp (+ci) | ~zero (fence) | grep audit + §3 gate |
| 5 | none (onnx-import/generated fallback already fenced) | — | — | — |

End state after Phases 0–3: cam-burn's only cam-isp dependencies are the
engine trait set, the block/compose model, the profile chain builders, and the
concrete blocks — i.e. exactly the items §4 says cannot move yet. "Full
dependency removal" (the ROADMAP's phrasing) then reduces to Phase 4(b)/(c),
both of which need roadmap entries and discussion before code.
