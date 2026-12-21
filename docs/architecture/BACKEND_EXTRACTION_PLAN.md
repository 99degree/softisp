# Backend extraction plan: `cam-mnn` and `cam-onnx`

Status: **executed 2026-12-21 — the C1-C4 cut landed (§9.9)** · draft
2026-12-11 · refreshed 2026-12-20 (§8-§9 supersede parts of §1, §2 and §4 —
see the banner below)

Should the MNN and ONNX engines leave `cam-isp` for dedicated crates? **Yes, but
the engines cannot move first.** The current dependency graph makes the naive
move circular. This document records the graph as it is, the two viable
extraction strategies, and a phased order that keeps every step buildable.

Related: [`MODULARIZATION_PLAN.md`](MODULARIZATION_PLAN.md) (M5, M8, M9, M17),
[`PLATFORM_ISOLATION.md`](PLATFORM_ISOLATION.md),
[`../api/CAM_BURN.md`](../api/CAM_BURN.md) (the existing backend-leaf precedent),
[`BURN_CAM_ISP_DECOUPLING.md`](BURN_CAM_ISP_DECOUPLING.md) (the contracts seam —
phases 0-4 landed 2026-12-19 and are the prerequisite this plan waited for),
[`DYNAMIC_ENGINE_ABI.md`](DYNAMIC_ENGINE_ABI.md) (the `libcam_mnn.so` plugin
boundary the `cam-mnn` shell already ships).

> **2026-12-20 refresh.** Sections 1-7 are the original draft, kept as history.
> They stay byte-faithful except for inline *superseded* markers. **§8** records
> the current state (what landed since the draft, the refreshed inventory, the
> re-derived dependency edges, the per-phase X status, and the Strategy A-vs-B
> re-assessment); **§9** is the concrete, buildable migration sequence and
> supersedes §4's X4-X8 staging where they disagree — most importantly, the
> draft's X4 ("move the FFI first, the engine stays one more step, `cam-isp`
> depends on it behind a feature") is **not cycle-free** and cannot be executed
> as written (§9.1). The user directive this refresh serves: "move mnn code
> into a new crate under cam-rust" (ROADMAP, 2026-12-20).

## 1. What the code looks like today

> **Superseded 2026-12-20:** this table is the 2026-12-11 snapshot. The current
> inventory (line counts, consumers, the zero-copy branch's new files) is §8.2.
> The shape is unchanged — the MNN code is still all in `cam-isp` — but the
> sizes moved (`mnnengine` is now a directory, the converter/pool shrank) and
> the decoupling landing changed *what depends on what* (§8.3).

| piece | location | size | depends on |
|---|---|---|---|
| ONNX protobuf | `cam-isp/src/onnx/proto.rs` | 559 lines | nothing (pure `Vec<u8>` serialization) |
| ORT engine | `cam-isp/src/onnx/mod.rs` | 363 lines | cam-isp `engine`, `pipeline`, `controller`, `error` |
| ORT wrapper | `cam-onnx/src/lib.rs` | 282 lines | `ort`, `cam-types`, `log` |
| MNN FFI | `cam-isp/src/mnn_sys.rs` + `mnn_sys/` C++ wrapper | 1108 lines Rust + C++ | MNN headers/libs, NDK |
| MNN buffers | `cam-isp/src/mnn_buffer/` | ~3 000 lines | `libc`, memfd/CMA, cam-isp integration |
| MNN converter / pool | `cam-isp/src/mnn_converter.rs`, `mnn_session_pool.rs` | 620 lines | ONNX proto, MNN FFI, `upload_cache` |
| MNN engine | `cam-isp/src/mnnengine.rs`, `mnn/` | ~3 900 lines | controller, pipeline, blocks, tensor names, bayer planes, gpu watchdog, format convert |

Dependency edges that decide the design:

```
cam-core  ──► cam-isp        (cam-core/src/lib.rs imports cam_isp::engine + pipeline)
cam-ipa   ──► cam-isp        (features = ["mnn", "rectifier"])
anw       ──► cam-isp        (mnnengine, and registers Burn factories)
cam-burn  ──► cam-isp        (leaf backend; anw composes it)
cam-onnx  ──► (nothing yet)  (workspace member nobody depends on)
```

Inside `cam-isp`, MNN is not contained in its module: `lib.rs` registers
`MnnEngine` factories, `format_convert.rs` uses `MnnBackendType` /
`MnnInterpreterSafe`, `pipeline/snapshot.rs` restores a `MnnEngine`,
`integration.rs` uses `mnn_buffer`, and `build.rs` compiles the C++ wrapper and
links `libMNN*.so` under the `mnn` feature. The ONNX proto is imported by ~20
block modules, `mnn_converter`, and `cam-burn/src/onnx_compat.rs`.

Two facts narrow the decision:

- `OnnxEngine` is never constructed outside `onnx/mod.rs`; it is referenced
  only from comments and the registration block. `cam-onnx` already contains a
  second, generic ORT wrapper for the same dependency.
- `cam-burn` is the pattern that already works: a backend crate depends on
  `cam-isp`, and the app registers its factories. `cam-isp` does not depend on
  `cam-burn`.

## 2. Why "move the engines" is circular

The two obvious moves conflict:

1. If `cam-isp` depends on `cam-onnx` for the proto (blocks need it), then
   `cam-onnx` cannot also host `OnnxEngine`, because that engine needs
   `cam-isp`'s `IspEngine`/`IspFrame`/pipeline types. `cam-onnx → cam-isp` plus
   `cam-isp → cam-onnx` is a cycle.
2. `MnnEngine` composes ONNX from `IspBlock` chains and uses cam-isp controller
   and block types. If `cam-isp` depends on `cam-mnn` to keep selecting MNN,
   `cam-mnn → cam-isp` is again a cycle.

There are two ways out.

### Strategy A - leaf extraction (the `cam-burn` pattern)

Backends depend on `cam-isp`; the app (`cam-ipa` / `anw`) depends on the
backends and registers them. `cam-isp` stops owning MNN/ORT. No contract
inversion is required.

- Pros: incremental, mirrors an existing working backend, no `cam-core`
  restructuring.
- Cons: `cam-isp` remains the shared contract crate; backends are leaves above
  it rather than peers below it.

### Strategy B - full inversion

Move the contracts (`IspEngine`, `ProcessParams`, `IspFrame`, `IspBlock`,
`BlockOpsetMode`, errors) into `cam-core` (or a new `cam-pipeline`), then make
`cam-isp` depend on that. Backends depend on the contract crate, not on
`cam-isp`.

- Pros: matches the design principles (dependencies point inward); unlocks
  `cam-mnn`/`cam-onnx` as true peers.
- Cons: touches nearly every module in `cam-isp`; `cam-core` currently sits
  *above* `cam-isp`, so this is an inversion, not a move.

**Recommendation:** do Strategy A for MNN now, and keep Strategy B as the
follow-up that removes the last `cam-isp` dependency from the backends. A split
that removes the C++/NDK build burden from `cam-isp` is valuable even if the
backend stays a leaf above it.

> **Refreshed 2026-12-20:** the circularity check still holds — the edges were
> re-derived against the current tree in §8.3 (the contracts seam changed what
> a backend may import, not the cycle itself), and Strategy A is re-affirmed in
> §8.5. One correction: the staging hinted at by conflict 2 above — "`cam-isp`
> depends on `cam-mnn` behind a feature" as written in §4's X4 — is **not** a
> way out. Cargo rejects dependency cycles even through optional features, so
> `cam-isp` can never depend on `cam-mnn` while `cam-mnn` implements
> `IspEngine` from `cam-isp`. The only cycle-free exits remain Strategy A and
> Strategy B above (§9.1 derives the consequence for the phase order: under A,
> the FFI move and the engine move are one atomic cut).

## 3. Target layout

```
cam-types
cam-onnx        ONNX protobuf + generic ORT session helpers (leaf)
cam-isp         blocks, profiles, controller, CPU engine, graph composer
cam-mnn         MNN FFI/build, buffers, converter, session pool, engine
cam-burn        Burn engine
cam-ipa         IPA glue; composes/registers engines
anw             app shell
```

`cam-onnx` is deliberately below `cam-isp` (serialization), while the MNN
engine is deliberately above it (runtime backend). That is the split that
avoids the cycle.

## 4. Phases

> **Superseded 2026-12-20:** the X4-X8 staging below is replaced by the
> concrete sequence in §9 (X4's "engine stays one more step" is not
> cycle-free — §9.1; X8's premise about `cam-ipa` is stale — §8.4). The X1-X3
> rows and the X9 row stand; §8.4 records each phase's current status.

Plan IDs extend M5/M8/M9 in [`MODULARIZATION_PLAN.md`](MODULARIZATION_PLAN.md).

| ID | Item | Acceptance |
|---|---|---|
| X1 | Agree on Strategy A for the first cut; record it here | this document reviewed |
| X2 | Move `onnx/proto.rs` into `cam-onnx` | `cam-isp` and `cam-burn` import `cam_onnx::proto`; no copy remains |
| X3 | Consolidate the two ORT wrappers | one session API in `cam-onnx`; `cam-isp` has no `ort` feature |
| X4 | Move `mnn_sys` FFI + C++ wrapper + MNN linking out of `cam-isp` | `cam-isp`'s `build.rs` never compiles MNN C++ or links `libMNN` |
| X5 | Move `mnn_buffer` (memfd/CMA) | `cam-isp` has no `mnn_buffer` module; zero-copy contract tests move with it |
| X6 | Move converter + session pool + MNN-specific format helpers | `cam-isp` has no MNN tensor conversion |
| X7 | Move `MnnEngine`, registration and snapshot restore | `cam-ipa`/`anw` depend on `cam-mnn`; `cam-isp` has no `mnn` feature |
| X8 | Stop `cam-ipa` forcing `cam-isp` features | `cargo tree -p cam-isp -e features` shows no `mnn`/`rectifier` |
| X9 | Optional: contract inversion (Strategy B) | `cam-mnn`/`cam-onnx` depend on `cam-core`, not `cam-isp` |

### X2 - ONNX proto first

The proto has no dependencies and is the most widely shared ONNX piece. Moving
it gives `cam-onnx` a real purpose and removes ONNX serialization from the ISP
core's public surface. `cam-isp` and `cam-burn` add a `cam-onnx` dependency;
`cam-onnx` stays a leaf (`cam-types`, `log`, optional `ort`).

### X3 - ORT cleanup

Keep exactly one generic session wrapper in `cam-onnx` (`OnnxSession`). The
`OnnxEngine` adapter should not move into `cam-onnx` while `cam-isp` depends on
it for the proto; either keep it in `cam-isp` as a thin adapter over
`OnnxSession`, or delete it (nothing constructs it today). If it is deleted,
drop the `ort` dependency and feature from `cam-isp` entirely.

### X4 - MNN sys/build first

> **Superseded 2026-12-20:** the staging below ("`cam-isp` depends on it behind
> a feature", "the engine can stay put for one more step") is not cycle-free —
> see §9.1. The FFI move and the engine move are one atomic cut (§9.2). The
> content rules (FFI private to `cam-mnn`, safe runtime types as the only
> surface) still apply inside that cut.

This is the highest-value, lowest-coupling cut: FFI declarations, the C++
wrapper, and the `build.rs` MNN linking move to `cam-mnn`, and `cam-isp`
depends on it behind a feature. The engine can stay put for one more step.
The FFI must stay private to `cam-mnn`; `cam-isp` sees only the safe runtime
types it still needs (`MnnInterpreterSafe`, `MnnBackendType` until X6).

### X5-X7 - runtime and engine

Move the Android memory plumbing, then the converter/pool/format helpers, then
`MnnEngine`, its factory registration, and `PipelineSnapshot::restore_engine`.
Update `cam-ipa/src/engine_manager.rs`, `anw/src/app.rs`,
`anw/src/pipeline_runner.rs` and the examples to import from `cam-mnn`.
`cam-isp`'s `mnn` feature disappears, and with it the MNN branch of
`build.rs` and the `libMNN*.so` ABI copies.

### X8 - feature hygiene

> **Partly stale 2026-12-20:** `cam-ipa` no longer hard-enables `mnn` —
> `cam-rust/cam-ipa/Cargo.toml:9` enables only `rectifier` (the MNN-linked-app
> path moved to the `libcam_mnn.so` plugin; `DYNAMIC_ENGINE_ABI.md` §3). What
> remains of X8 is the `anw` feature re-point and the feature-tree check —
> §9.7.

`cam-ipa` currently hard-enables `mnn` and `rectifier`
(`cam-rust/cam-ipa/Cargo.toml`), which defeats the isolation for every app
build. After X7, enable `cam-mnn` from `cam-ipa`/`anw` instead, and leave
`cam-isp` feature-free.

## 5. Risks

- **Feature unification.** Cargo unifies features across the graph. If any
  crate keeps `cam-isp/mnn`, the split buys nothing. X8 is not optional.
- **`build.rs` relocation.** MNN env vars (`MNN_DIR`, `MNN_INCLUDE_DIR`,
  `MNN_LIB_DIR`, `MNN_CONVERT_DIR`, ...), NDK linking, and the ABI-directory
  copies must move verbatim, including `cargo:rerun-if-env-changed`.
- **Examples and tests.** Many `cam-isp` examples declare
  `required-features = ["mnn"]`; they either move to `cam-mnn` or stay with a
  feature that re-exports it. MNN-gated `cam-isp` tests need the same decision.
- **Snapshot and format conversion.** `pipeline/snapshot.rs` and
  `format_convert.rs` reach into MNN types; move those helpers with the
  runtime rather than duplicating them.
- **Zero-copy contract.** `mnn_buffer` (CMA/memfd) is the buffer interface
  between HAL and inference. Moving it must not change ownership or lifetime
  behaviour; move its tests with it.
- **Two ONNX worlds.** Do not end up with `cam-onnx` (ORT) and `cam-isp`
  (proto) both claiming the ONNX namespace.

> **Updated 2026-12-20:** the *Examples and tests* risk is now partly retired —
> the `required-features` gating landed (`cam-isp/Cargo.toml:35-246` — 49
> `[[example]]` entries, 47 `mnn`-gated; `:248-250` — the one `[[test]]` entry;
> 57 test files self-gate with `#![cfg(feature = "mnn")]`), and the rectifier-only
> CI job compile-gates the ungated test targets
> (`.github/workflows/ci.yml:316-323`). The *Feature unification* risk sharpens:
> after the cut there is no `cam-isp/mnn` feature left to unify, but `anw`'s
> `mnn = ["cam-isp/mnn"]` (`anw/Cargo.toml:43`) and `cam-binder`'s
> `mnn = ["cam-isp/mnn"]` (`cam-rust/cam-binder/Cargo.toml:31`) must be
> re-pointed at `cam-mnn` in the same changeset (§9.7). New risks specific to
> the current tree are in §9.3 (touchpoint decision points) and §9.8
> (verification).

## 6. Verification

- `cargo tree -p cam-isp -e features` shows no `mnn`, `ort`, or `rectifier`.
- A default `cargo build -p cam-isp` compiles no C++ and links no `libMNN`.
- `cargo test -p cam-mnn --lib`, `cargo test -p cam-onnx --lib`,
  `cargo test -p cam-isp --lib --features rectifier`.
- `cargo test -p cam-burn --lib` (it consumes the ONNX proto).
- App builds with each backend feature, then the shim APK on device.
- `./build.sh test` and the per-crate clippy gate from `AGENTS.md`.

## 7. Open questions

- Does `cam-mnn` own the Android buffer plumbing, or does that belong in
  `cam-native-android`?
- Is the ORT engine still wanted at all, or should `cam-onnx` be proto +
  generic session only?
- Should `cam-mnn` expose a narrow runtime API (`convert(bytes)`, session)
  instead of implementing `IspEngine`, with `cam-isp` keeping a thin adapter?
  That would shrink the backend's dependency on the graph layer and make
  Strategy B much cheaper.
- When does the typed ONNX IR (M17) land? Once blocks stop touching protobuf,
  the proto can move to `cam-onnx` without `cam-isp` depending on it at all.

> **Answers from the 2026-12-20 refresh:**
> - *Android buffer plumbing:* `mnn_buffer` goes to `cam-mnn` (with
>   `integration.rs`); it is CMA/memfd allocation glue, not AHB bindings —
>   `cam-native-android` stays the AHB/NDK crate (§8.4 X5, §9.2 C1).
> - *ORT engine:* still not constructed anywhere (`cam-isp/src/engine.rs:450`
>   and `src/lib.rs:176` are comments only; `onnx/mod.rs:367`
>   `register_factories` claims "Called automatically by `cam_isp::init()`" but
>   no call site exists). X3 stays an independent follow-up (M5), orthogonal to
>   the MNN cut (§8.4).
> - *Narrow runtime API vs `IspEngine` impl:* the cut keeps `MnnEngine` as an
>   `IspEngine` impl — the engine-agnostic test pilot and the registry
>   (`select_engine_by_name`) are built on that trait, and the dynamic-ABI
>   plugin boundary already crosses it as a trait object
>   (`cam-mnn/src/ffi.rs:19-21`). A narrow runtime API would break the pilot's
>   `mnn_vulkan` arms (§9.5).
> - *M17:* still `todo` (`MODULARIZATION_PLAN.md:215`); the proto move (X2)
>   stays orthogonal to and unscheduled by this plan (§8.4).

## 8. Current state (2026-12-20)

Every claim below cites file:line read in this checkout (branch
`agent-mnn-extraction-design`, based on `origin/master` `e0278fdb`).

### 8.1 What landed since the draft

**Decoupling phases 0-4 (landed 2026-12-19).** The contracts seam exists and
the contract items moved down to `cam-types`:

- `cam_isp::contracts` (`cam-rust/cam-isp/src/contracts.rs`, 58 lines;
  `src/lib.rs:13`) is a pure `pub use` re-export seam of exactly the contract
  items: errors (`:20`), the engine trait set (`:24-27`), `isp_params`
  (`:31`), pipeline/block contracts + frame types (`:35-37`),
  `runtime_config::Flag` (`:41`), tensor-name aliases (`:45-50`),
  `IspController` (`:54`), and the ONNX `Proto` (`:58`).
- The leaf items now live in `cam-types`: `frame.rs` (469 lines —
  `IspFrame`/`IspAuxOutput`/`FramePhaseTimings`/`ExternalBuffer`; re-exported
  at `contracts.rs:37`), `isp_params.rs` (521), `error.rs` (138),
  `runtime_config.rs` (135), `tensor_names.rs` (295), plus `stats.rs`,
  `isp_io.rs`, `frame_bytes.rs`, `mmap_buffer.rs`, `dynamic.rs` (272).
- All engine backends import contracts through the seam (phase 4's fence):
  e.g. `cam-burn/src/onnx_compat.rs:5`, `cam-burn/src/ffi.rs:13`,
  `cam-burn/src/pipeline/runtime_graph.rs:16` (`cam_isp::contracts::…`);
  same for `cam-tract` and `cam-rectifier` (ROADMAP status block
  `docs/overview/ROADMAP.md:333-360`). Design:
  `docs/architecture/BURN_CAM_ISP_DECOUPLING.md` §3 (phases 0-4, lines
  275-378). What did **not** move: `IspEngine`/`GpuEngine` + registry,
  `IspBlock`/`GraphComposer`/`BlockOpsetMode`, `IspController`, `Proto`,
  concrete blocks, profiles (`BURN_CAM_ISP_DECOUPLING.md` §4, lines 414-440 —
  "must NOT move (for now)").

**Engine-agnostic test pilot (P1/P4 landed 2026-12-20, `d38ce612` +
`888103ab`).** `cam-isp/tests/common/{mod,engines,frames,params}.rs` (506
lines total): the `engine_probe!` macro (`tests/common/mod.rs:56-120`)
generates one `#[test]` per declared engine, resolving each engine at runtime
from the registry (`tests/common/engines.rs:159-173` `make_engine`, exact-first
name resolution `:133-148`) and skipping with a printed reason when an engine
is not registered or lacks a declared capability (`EngineSpec` table
`engines.rs:37-85`; phase-1 matrix is `cpu` + `mnn_vulkan`, `:56`). The two
pilot tests: `tests/probe_stats_reduce.rs:125-129` and `tests/pipeline_test.rs`
(both use only the engine-agnostic `IspEngine` API — no MNN import anywhere in
`tests/common/`). CI runs the hermetic CPU arms
(`.github/workflows/ci.yml:325-329`) and compile-gates every ungated test
target (`ci.yml:316-323`). Full classification of the 97-entry test suite
(truly-MNN vs engine-agnostic-hardcoded vs engine-free):
`docs/isp/20261220-engine-agnostic-test-pilot-design.md` §2. Note:
`cam-isp/tests/mnn/` (4 files) forms **no cargo target** — no `main.rs`, no
`[[test]]` entry pointing at it (verified: the only `[[test]]` in
`cam-isp/Cargo.toml:248-250` is `test_mnn_engine`) — dead copies pending a
delete-or-wire decision (ROADMAP PENDING entry).

**Required-features gating (landed 2026-12-20).** `162ef79e` (49
`[[example]]` entries in `cam-isp/Cargo.toml:35-246` — 47 `mnn`-gated, 1
`rectifier`-gated at `:63-65`, `gen_api_docs` ungated at `:245-246`),
`c6ac9b46` (`[[test]] test_mnn_engine` `required-features = ["mnn"]`,
`:248-250`), `30f13c1f` (the rectifier-only compile-gate CI step,
`ci.yml:316-323`). 57 test files additionally self-gate with
`#![cfg(feature = "mnn")]` (verified by grep). The `mnn` feature itself:
`cam-isp/Cargo.toml:229` (`mnn = ["mnn_buffer"]`), `mnn_buffer = []` (`:227`).

**The `cam-mnn` shell (exists; predates this refresh, evolved with the dynamic
ABI).** 84 lines total: `Cargo.toml` (16 — `crate-type = ["rlib", "cdylib"]`
`:10-11`, depends on `cam-isp` with `features = ["mnn"]` `:14`),
`src/lib.rs` (7), `src/ffi.rs` (52), `build.rs` (9). It exposes
`softisp_mnn_register(host)` (`src/ffi.rs:29-52`) through the
`cam_types::dynamic` engine ABI: ABI-revision check (`:34`), host-logger
install (`:39`), Vulkan runtime registration (`:44`
`ensure_mnn_vulkan_registered`), and two factories `mnn_vulkan_a`/`mnn_vulkan_b`
(`:49-50`). `build.rs:7-9` gives the cdylib a `DT_SONAME` so the shim's
memfd preload resolves by name. Runtime consumers: `anw/src/engine_loader.rs:42`
(`("libcam_mnn.so", "softisp_mnn_register")` in `ENGINE_LIBRARIES`), the shim
stages/preloads it (`android-shim-app/src/lib.rs:60,72`), and `build-apk.sh:64`
already builds `cargo build -p cam-mnn` and ships the `.so` (`:71`). Production
MNN is **already dynamic-only**: `libsoftisp.so` has no `libMNN*.so` NEEDED
entries (verified with `readelf` per `docs/architecture/DYNAMIC_ENGINE_ABI.md`
§3, lines 109-118), and `cam-ipa` no longer enables `cam-isp/mnn`
(`cam-rust/cam-ipa/Cargo.toml:9` — `rectifier` only).

**Class-7 CI issue (diagnosed; structural fix deferred 2026-12-10).** The
with-MNN link jobs fail on a C++ stdlib ABI mismatch at the MNN FFI boundary:
the MNN libs are clang+libc++ while the Rust-side wrapper compiles with host
g++/libstdc++ (`docs/testing/20261210-ci-gate-repair.md:3-9`; ROADMAP
`docs/overview/ROADMAP.md:1371-1383`). The deferred fix was a build-support
crate `cam-rust/cam-isp-cpp` owning the whole C++ span (stdlib auto-detect from
`libMNN.so`, compiler selection, wrapper units, NDK setup, runtime `-l`).
**Interaction with this plan:** the cut's X4 half (C++ wrapper + `build.rs`
MNN linking out of `cam-isp`) *subsumes* the crate-split half of that proposal
— the C++ span leaves `cam-isp` for `cam-mnn`, so `cam-isp-cpp` becomes
unnecessary for MNN; the stdlib auto-detect/compiler-selection half must still
be implemented, and its natural home is now `cam-mnn/build.rs` (§9.2 C2). No
collision: `cam-isp`'s `build.rs` keeps its remaining C++ (the `direct_vulkan`
wrapper, `build.rs:343` — Android/NDK clang only, no ABI mismatch) and the
ORT link (`:387`).

**In flight: MNN zero-copy phase A (branch `agent-mnn-zerocopy`, commits
`1522583b` + `347c6462` + review fixup `6c93412f`, unlanded as of this
refresh; central gate green — rectifier-feature lib tests incl. 27 hermetic
`mnn_io_plan` tests, clippy, compile gate; the `mnn`-gated executor compiles
only in CI; ROADMAP status `docs/overview/ROADMAP.md` "MNN phase-A status +
phase-B block", commit `15e48842`).** Adds `cam-isp/src/mnn_io_plan.rs` (798
lines — pure routing decisions, *deliberately free of any MNN dependency* and
gated `cfg(any(target_os = "linux", target_os = "android"))` rather than the
`mnn` feature, so it unit-tests on the rectifier gate),
`cam-isp/src/mnnengine/io.rs` (142 lines — the `mnn`-gated executor), the
`IspEngine::process_with_io` override + `mod io;` in `mnnengine/mod.rs` (+44),
32 lines of engine tests, and the `pub mod mnn_io_plan` declaration in
`lib.rs` (+8). Behavior: `Host` (memfd) fds take the logged host-copy
fallback (map input fd → fold into the legacy `ProcessParams` fields → pwrite
the finished frame into the output fd); `Device` (dma-buf) fds are rejected
with `Unsupported` (MNN's device-memory import takes an `AHardwareBuffer*`,
`mnn_sys/mnn_wrapper.cpp:1217`, and the fd-only handle carries no AHB
pointer). ROADMAP entry: `docs/overview/ROADMAP.md:3053`. **Phase B is
blocked** (same ROADMAP commit): the worker-side `Device`-backed fds cannot
feed MNN's AHB-pointer-only import — phase B needs either an AHB-pointer
field on `IspIoBuffer` or a dma-buf fd import in `mnn_wrapper`; this does not
affect the cut (phase B touches `anw`, not the moved stack). **This branch
edits exactly the files the cut moves** — it must land first (§9.0), and its
two new files join the moved inventory (§8.2).

### 8.2 Refreshed inventory

Current locations and sizes (this checkout; `wc -l` verified). "Consumers"
lists every non-self reference found by grep.

| piece | location (cam-rust/cam-isp/ unless noted) | lines | consumers / notes |
|---|---|---|---|
| MNN FFI (Rust) | `src/mnn_sys.rs` | 1108 | no `crate::` imports (pure FFI); consumed by `mnnengine` (`src/mnnengine/mod.rs:80` `pub use crate::mnn_sys::*`), `mnn_converter`, `mnn_session_pool` (`src/mnn_session_pool.rs:15`), `format_convert`, `warp_engine` (`src/warp_engine.rs:10`), `cam-mnn/src/ffi.rs:44` |
| MNN C++ wrapper | `mnn_sys/{mnn_wrapper.cpp,mnn_wrapper.h,mnn_convert_api.cpp,mnn_vulkan_init.cpp,mnn_vulkan_stubs.cpp,softisp_api.h}` | 1806+533+590+36+60+280 = 3305 | compiled by `build.rs:425-481` (`cc`), archived to `lib/<abi>/libmnn_wrapper.a` |
| MNN buffers | `src/mnn_buffer/{mod,buffer,cma_buffer,memfd,memfd_buffer}.rs` | 379+404+949+819+456 = 3007 | standalone (only a doc-comment self-reference `memfd.rs:784`); consumers: `src/integration.rs:10` (cma_buffer), `src/mnnengine/mod.rs:216,309` (`OutputBufferPool`, defined `mnn_buffer/mod.rs:103`); gated `mnn`+`mnn_buffer` (`src/lib.rs:55-57`) |
| MNN converter | `src/mnn_converter.rs` | 371 | `mnn_sys` + `onnx::proto` (test only, `:345`); consumed by `mnnengine` (`session_build.rs:17`, `mod.rs:563`), `format_convert.rs:46`, `pipeline/snapshot.rs:37`, `cabi.rs:578`, dead `cam-rust/examples/generate_and_test_lite.rs:40` |
| Session pool | `src/mnn_session_pool.rs` | 249 | `mnn_sys` + `upload_cache` (`:15-16`); consumed by `mnnengine` (`mod.rs:116-117`) |
| Upload cache | `src/upload_cache.rs` | 246 | gated `any(mnn, test)` (`src/lib.rs:41-42`); consumed by `mnn_session_pool` + `mnnengine` only (the `runtime_config.rs:5` hit is a doc comment) |
| MNN engine | `src/mnnengine/{mod,staged,session_build,layout,params,probes,output,tests}.rs` | 1078+1365+346+161+103+70+26+224 = 3373 | dep surface: `controller::IspController` (`mod.rs:72`), `engine::{IspEngine,OutputFormat,ProcessParams}` (`:73`), `pipeline::{ExternalBuffer,FramePhaseTimings,IspAuxOutput,IspBlock,IspFrame}` (`:74`), `tensor_names` (`:75`), `upload_cache` (`:76`), `blocks::RawInputBlock` (`:792`), `onnx::proto::Proto` (`:564`), `mnn_sys`/`mnn_converter`/`mnn_session_pool`, `cam_types::{FrameFormat,ToneParams,FrameBytes,MmapVec}` (`staged.rs:5-10`), `cam_engine_common::display::f32_to_u8_into` (`staged.rs:8`); `mnn`-gated; `tests` mod `#[cfg(all(test, feature = "mnn"))]` (`mod.rs:1077-1078`) |
| Dual-GPU engine | `src/dual_engine.rs` | 147 | `mnn`-gated (`src/lib.rs:69-70`); wraps two `MnnEngine`s; only real consumer is the `mnn`-gated example `examples/bench_neural_e2e.rs` (the `anw` hits are doc comments) |
| Zero-copy io plan *(branch only)* | `src/mnn_io_plan.rs` | 798 | `agent-mnn-zerocopy`; no MNN dependency; consumed by `mnnengine/io.rs` |
| Zero-copy io executor *(branch only)* | `src/mnnengine/io.rs` | 142 | `agent-mnn-zerocopy`; `mnn`-gated; the `process_with_io` body |
| GPU warp engine | `src/warp_engine.rs` | 713 | `GpuWarpEngine` `mnn`-gated (`:7-11`); `GpuWarpParams` is a **non-MNN stub** that stays (`:16`, re-exported `src/lib.rs:65`); consumers: `unified_pipeline.rs:15,168,246,966` |
| Format convert | `src/format_convert.rs` | 346 | `FormatConvertEngine` `mnn`-gated (`:16-47`, uses `MnnInterpreterSafe`/`MnnSessionSafe` + `convert_onnx_buffer`); sole consumer `unified_pipeline.rs:17` |
| Unified pipeline | `src/unified_pipeline.rs` | 1317 (31 `mnn` cfg sites) | orchestrates controller + postprocess + HDR + `GpuWarpEngine` + `FormatConvertEngine`; external users: two `mnn`-gated examples only (`bench_unified_argb`, `bind_all_v4l2_pipeline_drm`) |
| HAL-ISP integration | `src/integration.rs` | 551 | gated `mnn_buffer` (`src/lib.rs:91-92`); `CameraIspService` uses `select_engine` (engine-agnostic) + cma/memfd buffers; consumers: `cam-binder/src/v4l2_aidl_bridge.rs:126,152` + `cam-binder/tests/bridge_integration.rs`, both behind `cam-binder`'s `mnn` feature (`cam-binder/Cargo.toml:31`) which **no crate enables** (verified) |
| Snapshot (MNN methods) | `src/pipeline/snapshot.rs` | 152 | `mnn`-gated capture/restore (`:12-51`, uses `mnn_converter`); re-exported `pipeline/mod.rs:26`; **no external users** (verified: grep over `src/`, `examples/`, `anw/src/`) |
| Pipeline MNN helpers | `src/pipeline/types/mod.rs:74` (`compose_and_convert`), `src/pipeline/traits.rs:56` (`mnn_path`), `src/pipeline/builder.rs:953` (`to_mnn`) | — | `mnn`-gated methods on the ONNX-side pipeline traits |
| C ABI (MNN compose) | `src/cabi.rs:546-587` | — | `softisp_compose_mnn_with_profile`, `mnn`-gated, uses `mnn_converter`; the `cabi` feature has **no enabler** (verified: no `Cargo.toml` enables it) |
| Deshake GPU model | `src/deshake/gpu_pipeline.rs:47-48,88-91` | 95 | `build_mnn_model` `mnn`-gated; `DeshakeGpuPipeline` struct itself is **not** MNN (two bools + CPU fallback, `:5-8`); no external callers (verified) |
| Test-only MNN checks | `src/manager.rs:304-308`, `src/fused.rs:76-79` | — | `gpu_available()` = `cfg!(feature = "mnn") && vulkan_available()`, inside `#[cfg(test)]` mods |
| build.rs MNN span | `build.rs:401-565` (`link_mnn`), `:567+` (`link_mnnconvert`), env vars `:38-48`, wrapper compile `:425-481`, ABI copies | (file 845) | `MNN_PREBUILT_WRAPPER` fallback `:431-449` (check/clippy only); `mnn_dir()` falls back to `$HOME/MNN` (`:737-751`) |
| ONNX proto | `src/onnx/proto.rs` | 559 | ~30 block modules + `mnn_converter` (test) + `mnnengine` (`mod.rs:564`); `cam-burn` reaches it via `cam_isp::contracts::Proto` (`cam-burn/src/onnx_compat.rs:5`, seam `contracts.rs:58`); **not** in `cam-onnx` (X2 not done) |
| ORT engine | `src/onnx/mod.rs` | 382 | `ort` feature (`Cargo.toml:228,236-238`) — no enabler; `OnnxEngine` never constructed (comments only `engine.rs:450`, `lib.rs:176`); `register_factories` (`:367`) never called despite its doc comment (`:364-365`) |

Zero-copy-branch additions join the table at move time (`mnn_io_plan.rs`,
`mnnengine/io.rs` rows above are marked *branch only*).

**Line-count drift after rebase:** the counts above are the `e0278fdb` base.
`origin/master` has since moved (13 commits at refresh time); the landed MNN
output row-stride fix `fe76ae20` changed three cited files
(`mnn_sys.rs` +7, `mnnengine/staged.rs` +9/-5, `mnn_sys/mnn_wrapper.cpp`
+63/-6), so re-measure after rebasing onto a newer master — the inventory's
*structure* (locations, consumers) is unaffected, only the sizes.

### 8.3 Dependency edges, re-derived (the circularity check)

The draft's §2 edges, re-checked against this tree:

1. **`cam-mnn` → `cam-isp`: still required, now fenced.** `MnnEngine` needs
   the engine trait (`cam-isp/src/engine.rs:459` `pub trait IspEngine`),
   `ProcessParams`/`OutputFormat`, the block contract
   (`IspBlock`/`GraphComposer`/`BlockOpsetMode`), `IspController`
   (`mnnengine/mod.rs:72`), `RawInputBlock` (`:792`) and `Proto` (`:564`) —
   all still defined in `cam-isp` (decoupling §4 keeps them there:
   `BURN_CAM_ISP_DECOUPLING.md:414-440`). The contracts seam does not move any
   of these, but it **fences the import surface**: post-cut, `cam-mnn` imports
   contract items through `cam_isp::contracts::*` exactly as `cam-burn`/
   `cam-tract`/`cam-rectifier` do (ROADMAP:333-360), and implementation items
   (`RawInputBlock`, profiles) stay direct `cam_isp::` imports — the same
   contract-vs-implementation split phase 4 established.
2. **`cam-isp` → `cam-mnn`: forbidden (the cycle).** Cam-isp's MNN *selection*
   is name-based through the registry, never type-based:
   `register_engine`/`select_engine_by_name` (`engine.rs`; priority map
   `:677`), manager/fused pick engines by name string
   (`manager.rs:341` `"mnn_vulkan"`, `fused.rs:15`). The only type-level
   coupling is `lib.rs:170-173` (`init()` calls
   `mnnengine::MnnEngine::register_factories()`), which exists **only because
   `MnnEngine` lives in `cam-isp`** — it disappears with the move. After the
   cut, registration comes from `cam-mnn` itself (static path) or
   `libcam_mnn.so` (dynamic path, `cam-mnn/src/ffi.rs:30`).
3. **The draft's X4 escape is not an edge that can exist.** "`cam-isp` depends
   on `cam-mnn` behind a feature" (§2, §4 X4) would close
   `cam-isp → cam-mnn → cam-isp`; Cargo rejects cycles through optional
   dependencies just the same. The engine-stack code consumes the FFI types
   directly (`mnnengine/mod.rs:80`, `warp_engine.rs:10`,
   `format_convert.rs:30-31`), so the FFI cannot leave `cam-isp`'s `mnn`
   compilation unit while the engine stays (§9.1).
4. **Nothing since 2026-12-11 created or removed a cycle.** The decoupling
   moved contract types *down* to `cam-types` (both sides already depend on
   `cam-types`: `cam-isp/Cargo.toml:10`, `cam-mnn/Cargo.toml:15`); the
   zero-copy branch adds `cam_types::isp_io` usage inside `mnnengine`
   (branch `mnnengine/mod.rs` `use cam_types::isp_io::IspIo;`) — still a
   downward edge. `cam-core` has no MNN references (verified grep); `cam-ipa`
   references MNN only as the registry name string
   (`cam-ipa/src/engine_manager.rs:25`).

### 8.4 X-phase status

| phase | draft intent | status 2026-12-20 | evidence |
|---|---|---|---|
| X1 | agree Strategy A | **done** | this doc §2; ROADMAP:3057 records A as the basis; re-affirmed §8.5 |
| X2 | `onnx/proto.rs` → `cam-onnx` | **not done, orthogonal** | proto still at `cam-isp/src/onnx/proto.rs` (559 lines); `cam-onnx/src/` holds only the ORT wrapper `lib.rs` (282 lines); `cam-burn` imports `Proto` via `cam_isp::contracts` (`onnx_compat.rs:5`); blocked-in-spirit by M17 (typed IR, `MODULARIZATION_PLAN.md:215` todo). Not required by the MNN cut — `cam-mnn` imports `Proto` through `contracts.rs:58`. Schedule independently (M5) |
| X3 | consolidate ORT wrappers | **not done, orthogonal** | two wrappers still exist (`cam-isp/src/onnx/mod.rs` 382 lines + `cam-onnx/src/lib.rs` 282 lines); `ort` feature has no enabler; `OnnxEngine` never constructed; `onnx/mod.rs:367` `register_factories` never called (stale doc comment `:364-365`). Independent follow-up (M5) |
| X4 | FFI + C++ + linking out | **changed — folds into the cut** | the "engine stays one more step / cam-isp depends on it behind a feature" staging is cycle-free-impossible (§8.3 edge 3); the FFI move and the engine move are one atomic cut (§9.1-§9.2). Class-7 `cam-isp-cpp` proposal: subsumed by the move, stdlib auto-detect lands in `cam-mnn/build.rs` (§8.1) |
| X5 | `mnn_buffer` out | **changed — splits with the cut** | `OutputBufferPool` (`mnn_buffer/mod.rs:103`) is consumed by the engine (`mnnengine/mod.rs:216,309`) → moves with the engine; the cma/memfd stack + `integration.rs` are consumed only by `cam-binder` (unenabled feature) → move in the same cut, `cam-binder` re-points (§9.2 C1). Open question §7-1 answered: `cam-mnn` owns it (CMA/memfd allocation glue ≠ `cam-native-android`'s AHB bindings) |
| X6 | converter + pool + format helpers | **changed — folds into the cut** | `mnn_converter`/`mnn_session_pool`/`upload_cache` are consumed only by the engine stack (§8.2); `format_convert.rs` + `warp_engine.rs` (`GpuWarpEngine`) move with `unified_pipeline`'s MNN branches (decision D1) |
| X7 | engine + registration + snapshot | **changed — folds into the cut** | `mnnengine/` (3373 lines) + `dual_engine.rs` move atomically; `lib.rs:170-173` registration leaves `cam-isp`'s `init()`; `cam-mnn` grows a static `register()` entry point beside `softisp_mnn_register` (§9.4); snapshot MNN methods have zero external users (decision D4) |
| X8 | stop `cam-ipa` forcing features | **partly done / premise stale** | `cam-ipa/Cargo.toml:9` enables `rectifier` only — the `mnn` forcing is already gone (dynamic-ABI landing, `DYNAMIC_ENGINE_ABI.md` §3). Remaining: `anw/Cargo.toml:43` (`mnn = ["cam-isp/mnn"]`) and `cam-binder/Cargo.toml:31` re-points + the feature-tree check (§9.7) |
| X9 | Strategy B inversion | **unchanged — deferred** | still blocked by decoupling §4 (engine traits must not move until all engines agree a contract home, `BURN_CAM_ISP_DECOUPLING.md:414-425`); §8.5 re-affirms A |

### 8.5 Strategy A vs B: re-assessment

**Verdict: keep Strategy A (leaf extraction).** The contracts seam changed the
calculus in A's favor; the evidence does not flip it. Reasoning:

1. **The decoupling work was the prerequisite, and it is done.** The draft
   chose A partly because B ("full inversion") would touch nearly every
   `cam-isp` module. Phases 0-4 have now moved the leaf contract items down to
   `cam-types` and fenced the rest behind `cam_isp::contracts` with workspace-
   wide import discipline (ROADMAP:333-457; `BURN_CAM_ISP_DECOUPLING.md` §3).
   `cam-mnn` would import through that same seam — the leaf pattern is no
   longer a hypothesis, it is the established shape of three backend crates
   (`cam-burn`, `cam-tract`, `cam-rectifier`).
2. **A partial Strategy B already happened — and it did not make B cheaper
   enough to finish.** What moved (frame, error, isp_params, runtime_config,
   tensor_names, stats) is exactly the set `cam-types` could absorb without
   dragging the engine trait, the block composer, the 3A controller or the
   ONNX proto. What remains in `cam-isp` (`IspEngine`/`GpuEngine` + registry,
   `IspBlock`/`GraphComposer`/`BlockOpsetMode`, `IspController`, `Proto`,
   concrete blocks, profiles) is precisely the set the decoupling plan
   declares **must not move** until every engine agrees on a contract home
   (`BURN_CAM_ISP_DECOUPLING.md:414-440`) — moving it for MNN's sake would
   force a simultaneous move of the 3A controller (the trait signatures embed
   `IspController`, §4-1 there) and contradict a just-landed decision.
3. **The "true peer" argument for B is already satisfied at the ABI level.**
   B's upside was backends as peers below `cam-isp`. The dynamic engine ABI
   (`cam_types::dynamic`, `ENGINE_ABI_REVISION`, `docs/architecture/
   DYNAMIC_ENGINE_ABI.md`) delivers the actual goal — engine rebuilds never
   relink the core, engines swap at runtime — and `cam-mnn` already ships it
   (`src/ffi.rs:29-52`; production MNN is dynamic-only, §8.1). The Rust trait
   does not need to move for plugins to work (`BURN_CAM_ISP_DECOUPLING.md`
   §4-1).
4. **Cost asymmetry.** Finishing B would touch all six engine crates +
   `cam-core` + `anw` + `cam-ipa` at once (the trait signatures embed
   controller/block/frame types); A touches `cam-isp` (removals only),
   `cam-mnn` (additions), and three re-point sites (`anw`, `cam-binder`,
   examples/tests). A also delivers the stated value — the C++/NDK build
   burden leaves `cam-isp` — with the smaller blast radius.
5. **The ROADMAP records A as the basis** (ROADMAP:3057), and the user
   directive is a crate move, not a contract inversion. X9 stays the deferred
   follow-up it was.

## 9. Revised migration sequence (executable)

This section supersedes §4's X4-X8 staging. It is written for the executor
(a subagent worktree per AGENTS.md §1.10; the main agent lands).

### 9.0 Sequencing constraint: the zero-copy branch lands first

`agent-mnn-zerocopy` (commits `1522583b` + `347c6462` + fixup `6c93412f`,
based on `9c625cce` — since merged into `origin/master` history; unlanded at
the time of writing, central gate green per §8.1) edits
`cam-isp/src/mnnengine/mod.rs`, `mnnengine/tests.rs`, `cam-isp/src/lib.rs`
and adds `mnn_io_plan.rs` + `mnnengine/io.rs` — the exact files the cut
moves. **The cut branch must be based on `origin/master` after the zero-copy
branch lands**, and must rebase onto `origin/master` again before landing
(§1.10). If the zero-copy branch slips, the cut can still start, but its
`mnnengine/` move will conflict with the branch's `mod.rs`/`tests.rs` edits —
do not run both in parallel worktrees on the same files (§1.10
one-workstream-per-file-set). The cut's inventory therefore includes
`mnn_io_plan.rs` (798 lines) and `mnnengine/io.rs` (142 lines), and its
`mnnengine/` line count grows past the §8.2 figure. (Phase B is blocked per
§8.1 and touches `anw` only — it neither gates nor collides with the cut.)

Note the zero-copy branch's gate asymmetry: `mnn_io_plan.rs` is deliberately
MNN-free and rectifier-testable *inside cam-isp*; after the move it lives in
`cam-mnn`, where every module is MNN-side anyway — its unit tests simply run
under `cargo test -p cam-mnn` in the with-MNN CI job (§9.6). The rectifier-gate
argument does not survive the move; that is acceptable (the routing logic is
pure and its tests move verbatim), but record it so the loss is deliberate.

### 9.1 Why X4-X7 collapse into one cut

The draft staged "FFI first, engine stays" on the assumption `cam-isp` could
depend on `cam-mnn` behind a feature. That edge cannot exist (§8.3 edge 3):
`cam-mnn` must depend on `cam-isp` (the engine implements `cam_isp`'s
`IspEngine`, `cam-mnn/src/ffi.rs:13-14`), so any `cam-isp → cam-mnn` edge is a
cycle, feature-optional or not. And the `mnn`-gated cam-isp code consumes the
FFI's safe types directly (`mnnengine/mod.rs:80` `pub use crate::mnn_sys::*`;
`warp_engine.rs:10`; `format_convert.rs:30-31`), so the FFI cannot leave
cam-isp's `mnn` compilation unit while that code stays.

Therefore: **the whole MNN runtime stack leaves `cam-isp` in one branch** —
one logical change ("move the MNN stack to `cam-mnn`"), landed as a small
series of commits whose *tip* is the first fully-green state. Intermediate
commits in the series keep the default/rectifier gate green (all moved cam-isp
code is `mnn`-gated, so deleting it never breaks the no-MNN build); the
`mnn` feature is only meaningful at the tip, where it no longer exists. This
matches the draft's own acceptance bar for X7 ("`cam-isp` has no `mnn`
feature") and the §1.10 landing rules.

The rejected alternative: a new leaf crate below `cam-isp` (e.g. `cam-mnn-sys`
hosting the FFI + C++ wrapper) would restore the draft's staging
(`cam-isp → cam-mnn-sys ← cam-mnn` is acyclic) — but it adds a second new
crate against the user directive ("a new crate", singular; `cam-mnn` already
exists as a workspace member), keeps a `mnn` feature alive in `cam-isp` longer,
and splits the MNN build span across two crates. Not worth it; recorded here
so the next reader does not re-derive it.

### 9.2 The cut: commit plan

One branch, four commits. C1 is a genuinely separable slice (its file set has
no overlap with the engine stack except the `mnn_buffer` module split); C2 is
the big move; C3 moves tests/examples; C4 is feature hygiene. Every commit
keeps `cargo fmt` + the rectifier/default gates green; C2's tip state is what
`rust-test-mnn` validates (§9.6, §9.8).

**C1 — split `mnn_buffer`: HAL buffer plumbing + `integration.rs` → `cam-mnn`;
`cam-binder` re-points.** (~3.5k lines moved)

- Move to `cam-mnn/src/buffer/`: `mnn_buffer/{buffer,cma_buffer,memfd,
  memfd_buffer}.rs` + the `mnn_buffer/mod.rs` re-export layer **minus
  `OutputBufferPool`** (`mod.rs:103` — that stays in `cam-isp` for C2; split
  the module so the pool and the CMA/memfd stack move in separate commits).
- Move `cam-isp/src/integration.rs` → `cam-mnn/src/integration.rs` (its only
  cam-isp imports are `engine::{select_engine, select_engine_by_name,
  IspEngine, ProcessParams}` — `integration.rs:9` — all contract/registry
  surface reachable from `cam-mnn`; plus the moved buffer types).
- `cam-mnn/Cargo.toml`: add `libc` (memfd/CMA syscalls), keep `cam-isp`
  (now without `features = ["mnn"]` once C2 lands — in C1 the feature still
  exists; the dep stays as-is until C2).
- `cam-isp`: delete the `mnn_buffer` feature (`Cargo.toml:227`), redefine
  `mnn = []` (drop the `mnn_buffer` implication, `:229`), delete the
  `integration` module decl (`src/lib.rs:91-92`) and `src/integration.rs`.
  The `mnn_buffer` module decl (`src/lib.rs:55-57`) becomes pool-only:
  `#[cfg(feature = "mnn")] pub mod mnn_buffer;` holding just
  `OutputBufferPool` (`mod.rs:103`) until C2 moves it with the engine — the
  pool must NOT move to `cam-mnn` in C1, because `mnnengine` imports it via
  `crate::mnn_buffer::OutputBufferPool` (`mnnengine/mod.rs:216,309`) and a
  `cam-isp → cam-mnn` import mid-branch is the forbidden edge (§8.3 edge 3).
- `cam-binder`: `Cargo.toml:31` `mnn = ["cam-isp/mnn"]` → `mnn = ["cam-mnn"]`
  (feature name may stay `mnn`); `src/v4l2_aidl_bridge.rs:126,152` +
  `tests/bridge_integration.rs`: `cam_isp::integration::CameraIspService` →
  `cam_mnn::integration::CameraIspService`. No crate enables `cam-binder/mnn`
  today (verified), so this is low-risk.
- Acceptance: `cam-isp` compiles with default + `rectifier` + `mnn` (the
  engine still here, pool still here); `cam-mnn` compiles; `cam-binder`
  compiles; `cam-isp`'s `mnn_buffer` feature is gone.

**C2 — the engine-stack move.** (~9k lines moved; the big commit)

Move (git mv + path rewrites; bodies unchanged except import paths):

| from (cam-isp) | to (cam-mnn) |
|---|---|
| `src/mnn_sys.rs` | `src/sys.rs` |
| `mnn_sys/` (C++ wrapper, 6 files) | `mnn_sys/` (crate-root dir, same names) |
| `src/mnn_buffer/mod.rs` (residual: `OutputBufferPool`) | `src/buffer/pool.rs` |
| `src/mnn_converter.rs` | `src/converter.rs` |
| `src/mnn_session_pool.rs` | `src/session_pool.rs` |
| `src/upload_cache.rs` | **STAYED in `cam-isp`** — C2 deviation protecting the 1029-test rectifier set (14 items widened `pub(crate)`→`pub`, fields stay private; `cam-mnn` imports it via the legal `cam-mnn → cam-isp` edge) |
| `src/mnnengine/` (8 files incl. branch's `io.rs`) | `src/engine/` (same file names) |
| `src/dual_engine.rs` | `src/dual.rs` |
| `src/mnn_io_plan.rs` (branch) | **STAYED in `cam-isp`** — C2 deviation, same rationale (the plan + its 29 tests stay on the rectifier gate; `cam-mnn/src/engine/io.rs` imports it) |
| `src/warp_engine.rs` (`GpuWarpEngine` part) | `src/warp.rs` |
| `src/format_convert.rs` | `src/format_convert.rs` |
| `src/deshake/gpu_pipeline.rs` (`build_mnn_model`) | decision D2 |
| `src/pipeline/snapshot.rs` (MNN methods) | decision D4 |
| `src/cabi.rs:546-587` (`softisp_compose_mnn_with_profile`) | decision D3 |
| `src/unified_pipeline.rs` (whole module) | decision D1 — **resolved (b): strip-in-place** (C2: the move-wholesale premise was stale — a rectifier-gated example drives the non-MNN path; the `mnn` cfg sites left with the feature) |
| build.rs MNN span (`link_mnn` `:401-565`, `link_mnnconvert` `:567+`, wrapper compile `:425-481`, env vars `:38-48`, ABI copies) | `cam-mnn/build.rs` |

Dependency edits:

- `cam-mnn/Cargo.toml`: `cam-isp = { path = "../cam-isp" }` (drop
  `features = ["mnn"]` — the feature is gone); add `cam-engine-common`
  (`staged.rs:8`), `libc`, `thiserror`, `serde` as the moved code needs; keep
  `cam-types`, `log`; add dev-dependencies for the moved tests (`image`,
  `env_logger`, `half`, `clap` — mirror `cam-isp/Cargo.toml:23-33` minus the
  tract/rectifier entries).
- `cam-isp/Cargo.toml`: delete features `mnn` (`:229`) and `mnn_buffer`
  (`:227`); delete the `ort` feature only if X3 lands (it does not — keep).
  `cc` build-dependency stays (`direct_vulkan` C++).
- `cam-isp/src/lib.rs`: delete `:41-42` (`upload_cache`), `:44-50`
  (`pub mod mnn` re-export), `:58-63` (converter/pool/engine modules), `:69-70`
  (`dual_engine`), `:170-173` (init's MNN registration block), `:184-185`
  (`mnn_sys` module). Keep `:65` (`pub use warp_engine::GpuWarpParams` — the
  non-MNN stub, `warp_engine.rs:16`).
- `cam-isp/src/warp_engine.rs`: keep `GpuWarpParams` + its stub impl; delete
  the `mnn`-gated `GpuWarpEngine` (`:7-11` imports, `:146+`).
- `cam-isp/src/unified_pipeline.rs`: per decision D1 (recommendation: move the
  module wholesale to `cam-mnn`; the alternative — strip the 31 `mnn` cfg
  sites in place — leaves a half-featured orchestrator in `cam-isp` and moves
  the decision debt elsewhere).
- `cam-mnn/src/lib.rs`: module declarations + a `register()` entry point
  (§9.4); `src/ffi.rs` import paths update (`cam_isp::mnnengine::…` →
  `crate::engine::…`, `cam_isp::mnn_sys::…` → `crate::sys::…`).
- `anw`: `Cargo.toml:43` `mnn = ["cam-isp/mnn"]` → `mnn = ["cam-mnn"]`;
  `src/pipeline_runner/mod.rs:32` `use cam_isp::mnnengine::{MnnEngine,
  PreparedFrame}` → `use cam_mnn::engine::{MnnEngine, PreparedFrame}` (the
  `#[cfg(feature = "mnn")]` gating at `:31` and the `PhantomData` fallback
  `:35-38` stay as-is); `worker.rs:489-494` comment stays accurate (the
  downcast still cannot cross the dynamic boundary).
- `cam-mnn/build.rs`: gains the moved MNN span verbatim (env vars,
  `rerun-if-env-changed`, NDK linking, ABI copies, `MNN_PREBUILT_WRAPPER`
  fallback) **plus the class-7 stdlib auto-detect** (§8.1: detect the stdlib
  `libMNN.so` was built against and select the matching C++ compiler/runtime
  flags instead of hard-linking `-lstdc++`; this is the deferred half of the
  `cam-isp-cpp` proposal, now landing here). Keep the SONAME line (`:7-9`).

Acceptance at C2's tip: `cam-isp` compiles with default + `rectifier` +
`direct_vulkan` + `ort` + `cabi` (no `mnn`/`mnn_buffer` features remain);
`cam-mnn` compiles with the MNN libs present (CI `rust-test-mnn` — the local
gate caveat is §9.8); `anw` compiles with and without its `mnn` feature;
`cargo tree -p cam-isp -e features` shows no `mnn`.

**C3 — examples + tests move.** See §9.5 for the test split; the 47
`mnn`-gated `[[example]]` entries (`cam-isp/Cargo.toml:35-246`) move to
`cam-mnn/examples/` (they become ungated there — every cam-mnn target is
MNN-side by definition) or are deleted as bench scratch (decision D6;
recommend moving the handful that document the MNN stack — `bench_mnn_gpu`,
`dump_mnn_ops`, `runtime_params`, `test_mnn_crash` — and deleting the rest,
which are profile benchmarks whose MNN binding is incidental).

**C4 — feature hygiene + doc/ROADMAP sync.** §9.7; update `AGENTS.md` §3's
per-crate loops (add `cam-mnn` — a deliberate `ci:`/`docs:` change per
AGENTS.md §3's coverage caveat), `MODULARIZATION_PLAN.md` M8 status, and the
ROADMAP entry.

### 9.3 Touchpoint resolution — decision points

| # | touchpoint | options | recommendation |
|---|---|---|---|
| D1 | `unified_pipeline.rs` (31 `mnn` cfg sites; `GpuWarpEngine` + `FormatConvertEngine` fields `:166-181`) | (a) move wholesale to `cam-mnn`; (b) strip the `mnn` branches in place | **(a)** — it is the MNN-era orchestrator (warp + format conversion exist only for the MNN path), its only users are two `mnn`-gated examples, and `cam-mnn` can reach everything it needs through `cam-isp`'s public API (`ControllerApi`, `hdr`, `postprocess`, `PipelineProfile`). (b) leaves a half-featured pipeline in `cam-isp` |
| D2 | `deshake/gpu_pipeline.rs` `build_mnn_model` (`:47-48`, called only at `:91` inside the same `mnn` gate) | (a) move to `cam-mnn`; (b) delete | **(b) delete** — self-contained, zero external callers (verified), and `DeshakeGpuPipeline` itself is a CPU-fallback stub (`:5-8`, `run()` "Fallback to CPU for now"). If the GPU deshake is ever revived it lands in `cam-mnn` with real code. Deleting dead MNN-gated scratch is not "mocking away an error" (§1.2) — record it in the commit message |
| D3 | `cabi.rs:546-587` `softisp_compose_mnn_with_profile` | (a) move to a `cam-mnn` C ABI; (b) delete | **(b) delete for now** — the `cabi` feature has no enabler (verified); `cam-mnn` can grow its own C ABI surface when a C consumer exists. The opset constant `SOFTISP_OPSET_MNN_ISP_MIN` (`cabi.rs:53`) stays (it maps to `BlockOpsetMode`, `:222`) |
| D4 | `pipeline/snapshot.rs` MNN methods (`:12-51`) | (a) move to `cam-mnn`; (b) delete | **(b) delete for now** — zero external users (verified §8.2); the ONNX-only capture half (if any survives) stays. Re-add in `cam-mnn` when a snapshot consumer exists |
| D5 | `manager.rs:304-308` / `fused.rs:76-79` `gpu_available()` (test-only) | (a) registry-based check (`engine_names()` contains an `mnn_vulkan*` name — the pilot's `resolve_registered` pattern, `tests/common/engines.rs:133-148`); (b) leave them skipping (`cfg!(feature = "mnn")` is false forever after the cut) | **(a)** — two-line change each; keeps the manager/fused MNN-path tests meaningful when `cam-mnn` is linked into the test binary (the optional dev-dep, §9.5) |
| D6 | 47 `mnn`-gated examples | (a) move all; (b) move the MNN-stack-documenting few, delete the rest | **(b)** — most are profile benchmarks with an incidental MNN binding; moving 40+ dead-weight examples into `cam-mnn` recreates the clutter problem. Move: `bench_mnn_gpu`, `dump_mnn_ops`, `runtime_params`, `test_mnn_crash`, `probe_convert_eq`; delete the rest (list in the commit message) |
| D7 | `tests/mnn/` dead copies (4 files, no cargo target) | (a) delete; (b) wire as a gated staging dir | **(a) delete** — they compile under nothing today and 3 of 4 already diverge from their top-level counterparts (ROADMAP PENDING entry); the top-level originals move to `cam-mnn` in C3, so the copies have no future |
| D8 | `cam-rust/examples/` + `cam-rust/tests/mnn_diag/` (dead scratch dirs: no `Cargo.toml` at `cam-rust/` level, verified — they form no cargo target; `generate_and_test_lite.rs:40` uses `mnn_converter`, `tests/mnn_diag/test_mnn_full.rs:6-7` uses `cam_isp::mnn`) | leave; clean up | **leave for this cut** (out of scope — they are not compiled), record as ROADMAP follow-up cleanup |

### 9.4 `cam-mnn` shell evolution (rlib+cdylib end state)

Today the shell is a packaging layer over `cam-isp`'s MNN code
(`src/lib.rs:3-5`: "`MnnEngine` lives in `cam-isp` behind the `mnn` feature").
After the cut it owns the code:

```
cam-rust/cam-mnn/
  Cargo.toml          rlib + cdylib (unchanged, :10-11); deps: cam-isp (no features),
                      cam-types, cam-engine-common, libc, thiserror, log, serde; dev-deps per C2
  build.rs            SONAME (kept, :7-9) + the moved MNN span + class-7 stdlib auto-detect
  mnn_sys/            the C++ wrapper (6 files, moved verbatim)
  src/
    lib.rs            module decls + register() (static path) + pub re-exports
    ffi.rs            softisp_mnn_register (dynamic path — unchanged contract)
    sys.rs            the FFI (was mnn_sys.rs) — stays crate-private except the
                      safe runtime types the engine + cam-isp-facing API need
    buffer/           CMA/memfd stack (C1) + OutputBufferPool (C2)
    converter.rs      ONNX→MNN (was mnn_converter.rs)
    session_pool.rs   (was mnn_session_pool.rs)
    upload_cache.rs   (was upload_cache.rs)
    engine/           MnnEngine (was mnnengine/, incl. io.rs after the zero-copy land)
    dual.rs           DualGpuEngine
    io_plan.rs        zero-copy routing (was mnn_io_plan.rs)
    warp.rs           GpuWarpEngine
    format_convert.rs FormatConvertEngine
    integration.rs    CameraIspService (C1)
    [unified.rs]      per decision D1
  examples/           per decision D6
  tests/              per §9.5
```

(C2 outcome: `upload_cache.rs` + `mnn_io_plan.rs` stayed in `cam-isp` — see
the §9.2 move-table notes; `unified_pipeline` was stripped in place, not
moved.)

Registration — two entry points, one factory set:

- **Static path** (new `register()` in `src/lib.rs`): calls the moved
  `MnnEngine::register_factories()` (`mnnengine/mod.rs:510-543` — registers
  `mnn_vulkan_a`/`mnn_vulkan_b` at priority 99, `:104-106`) and the Vulkan
  runtime registration. Consumers that link `cam-mnn` (anw's `mnn` feature,
  the CLI if it opts in — §9.7, cam-isp's `test-mnn` dev-dep, §9.5) call it
  once, mirroring what `cam_isp::init()` did at `lib.rs:170-173`. The
  `register_mnn_engine!` macro (`mnnengine/mod.rs:1067-1075`) moves with the
  engine and re-exports from `cam_mnn`.
- **Dynamic path** (unchanged): `softisp_mnn_register(host)` (`src/ffi.rs:30`)
  — ABI check, host logger, Vulkan registration, two factories. The shim's
  memfd preload + `anw/src/engine_loader.rs:42` keep working verbatim;
  `build-apk.sh:64,71` already builds and ships the `.so`. The doc comment at
  `src/lib.rs:1-7` updates (the engine no longer "lives in `cam-isp`").

The `cam_isp::mnn` re-export module (`cam-isp/src/lib.rs:44-50`) disappears;
its only live consumer was the dead `cam-rust/tests/mnn_diag/` scratch (D8).
Anything that used `cam_isp::mnn::*` switches to `cam_mnn::*`.

### 9.5 Test migration

The pilot's classification (`docs/isp/
20261220-engine-agnostic-test-pilot-design.md` §2) is the migration map:

- **Truly-MNN tests → `cam-mnn/tests/`** (ungated there — no feature needed):
  `test_mnn_engine.rs` (1060 lines — the contrast case, P5),
  `test_mnn_per_block_profiling.rs`, `test_e2e_isp_pipeline.rs`,
  `test_warp_vulkan.rs`, `test_ahb_rebind_glue.rs`, `test_fused_vulkan_session.rs`,
  `test_fused_vulkan_real_ahb.rs`, `probe_ahb_input_ds.rs`,
  `test_unpack_mnn_performance.rs`, `test_mnn_heavy_profiler.rs`,
  `test_parallel_submission.rs`, `probe_fp16_storage.rs`, `probe_fp32_budget.rs`,
  `probe_fused_fp32.rs`, `probe_normalize_at_display.rs`,
  `probe_precision_choice.rs`, `probe_isp_contract.rs`, `probe_op_inventory.rs`,
  `probe_primitive_workgroup.rs`, plus the remaining `#![cfg(feature = "mnn")]`
  probes from the truly-MNN list (57 self-gated files total; the executor
  re-classifies each at move time against the pilot doc §2 table). Their
  `#![cfg(feature = "mnn")]` inner attrs drop (there is no feature in
  `cam-mnn`); their `use cam_isp::mnn*::` imports become `use cam_mnn::`.
  `mnnengine/tests.rs` (224 lines, `#[cfg(all(test, feature = "mnn"))]`,
  `mod.rs:1077-1078`) moves as `cam-mnn`'s `engine/tests.rs` (unit level).
  The zero-copy branch's `mnn_io_plan` unit tests move with `io_plan.rs`
  (§9.0 note).
- **Engine-agnostic tests → stay in `cam-isp`**: the `engine_probe!` family
  (`probe_stats_reduce.rs`, `pipeline_test.rs`, and the P2/P3 bulk phase when
  it lands) + all engine-free tests. They import no MNN types — the `mnn_vulkan`
  arms resolve from the registry at runtime (`tests/common/engines.rs:159-173`)
  and skip with a reason when MNN is not registered
  (`tests/common/mod.rs:80-83`). Post-cut, `cam_isp::init()` no longer
  registers MNN, so the arms skip in the rectifier-only job — correct
  behavior, no change needed.
- **Running the MNN arms from `cam-isp`'s test binaries**: add an *optional*
  dev-dependency — `cam-isp/Cargo.toml`: `[dev-dependencies] cam-mnn = { path
  = "../cam-mnn", optional = true }` + feature `test-mnn = ["dep:cam-mnn"]`.
  Dev-dependency cycles are Cargo-legal (`cam-mnn → cam-isp` normal dep;
  `cam-isp → cam-mnn` dev-only). `tests/common/` registers the MNN engines
  under `#[cfg(test)]` + the feature, mirroring `register_rectifier_engine`
  (`tests/common/mod.rs:157-170`). The rectifier-only job never enables
  `test-mnn`, so the hermetic gate stays hermetic; the with-MNN job runs
  `cargo test -p cam-isp --features "rectifier test-mnn"` to exercise the
  `mnn_vulkan` arms' CPU-side compile + registry resolution (device arms stay
  `#[ignore]`d — `tests/probe_stats_reduce.rs:128`). **UNVERIFIED:** whether
  Cargo accepts `optional = true` on a dev-dependency here (no precedent in
  this workspace — grep found none, and cargo was not run for this refresh);
  the executor probes it with a two-line change before building on it.
  **Fallback if rejected:** run the MNN arms from `cam-mnn`'s own test suite
  instead — copy `tests/common/` (506 lines) into `cam-mnn/tests/common/` (or
  `#[path]`-include it) and declare the same `engine_probe!` arms there, where
  the engine is linked natively and no dev-dep cycle exists. Cam-isp's
  `mnn_vulkan` arms then simply always skip (unregistered), which is honest
  but loses the cross-crate registry-resolution coverage — prefer the
  dev-dep if Cargo allows it.
  **RESOLVED (C3, 2026-12-21) — the primary design is REJECTED:** Cargo does
  not allow optional dev-dependencies (``dev-dependencies are not allowed to be
  optional: `cam-mnn` ``, proven via `cargo metadata`; the UNVERIFIED flag
  above is resolved). The pre-authorized fallback LANDED: `tests/common/` +
  the `pipeline_test` + `probe_stats_reduce` arms were copied to
  `cam-mnn/tests/` (ungated; the 6 MNN-driver downcast probes call
  `cam_mnn::register();` next to `cam_isp::init();`), and cam-isp's own
  `mnn_vulkan` arms skip as unregistered. **Cost:** the two synced
  `common/`+test-file pairs (cam-isp / cam-mnn) must now be kept in sync by
  hand — a divergence risk with no compile signal; the durable fix is a
  shared test-support crate (C2 follow-up 4 now has a second concrete
  consumer).
- **`tests/common/engines.rs` citation updates**: the `mnn_vulkan` `EngineSpec`
  entries cite `mnnengine/mod.rs:1021-1029`, `staged.rs:1111-1122` etc.
  (`engines.rs:73-83`) — comment-only path updates to `cam-mnn` after the move.
- **Pilot's role in the cut**: it is the mechanism that makes the split safe —
  because the engine-agnostic tests never import MNN, moving the MNN code out
  of `cam-isp` cannot break them; and because `engine_probe!` skips unregistered
  engines, the cut's intermediate states (MNN gone from `cam-isp`, `cam-mnn`
  not yet a dev-dep) keep the suite green with printed skips instead of
  compile failures.
- **Ignore-reason hygiene** (ROADMAP PENDING entry): fix the stale
  `#[ignore]` reasons (`pipeline_test.rs:71,102` "runs real MNN inference" on
  CPU tests; `probe_bayer_patterns.rs:101`) in the same edits that move or
  keep each test (AGENTS.md §3 requires real blocker text).

### 9.6 CI changes (`.github/workflows/ci.yml` — a deliberate `ci:` change)

- **`rust-test-mnn` job** (`ci.yml:391+`): the "Run cam-isp tests with MNN
  feature" step (`:548-556`, `--features "rectifier mnn"`) becomes
  `--features "rectifier test-mnn"` (or splits: cam-isp rectifier-only is
  already covered by `rust-test`); add `cargo test -p cam-mnn --lib
  --no-fail-fast` + the moved integration tests; the non-blocking
  `--test test_mnn_engine … || true` step (`:558-568`) moves to `cam-mnn` and
  should be made blocking or removed in the same change (ROADMAP PENDING
  entry — the decision lands with the cut, per §1.10).
- **`rust-lint-full` job** (`ci.yml:82+`, clippy with MNN): add `cam-mnn` to
  the clippy loop; the MNN env setup (`:207+`) now feeds `cam-mnn/build.rs`.
- **`rust-test` job** (`ci.yml:256+`): unchanged in shape — the rectifier-only
  lib tests (`:312-314`), the compile gate (`:316-323`, now genuinely
  MNN-free since `cam-isp` has no `mnn`-gated targets left except the
  `test-mnn` dev-dep path), the pilot run (`:325-329`), and the doc tests
  (`:331-341` — the `cam-ipa`/`softisp-anw` exclusions and their comment about
  "cam-ipa hardwires cam-isp's mnn feature" need a check: the comment is
  already stale per §8.4 X8; update it in this change).
- **`rust-clean-rebuild-mnn` job**: ensure it builds `cam-mnn` (the clean
  rebuild's purpose — no stale `libmnn_wrapper.a` — now applies to `cam-mnn`'s
  build.rs).
- **`required-features` entries**: `cam-isp/Cargo.toml`'s 47 `[[example]]` +
  1 `[[test]]` mnn entries leave with the cut (C3); `cam-mnn`'s examples/tests
  need no gating (everything there is MNN-side). The `bind_all_v4l2_pipeline_drm`
  rectifier example (`cam-isp/Cargo.toml:63-65`) stays.
- **AGENTS.md §3 per-crate loops**: add `cam-mnn` to the clippy/test loops
  (with-MNN loop only for the test side; the lint loop can stay MNN-free —
  `cam-mnn`'s no-MNN compile is the rectifier-gated concern, §9.8). This is
  the "closing a gate gap is a deliberate `ci:` change" case (AGENTS.md §3).

### 9.7 X8 feature hygiene (post-cut)

- `anw/Cargo.toml:43`: `mnn = ["cam-isp/mnn"]` → `mnn = ["cam-mnn"]`. The
  feature's consumers: `anw/tests/bench_engine_backends.rs` (header `:11`
  documents `--features "mnn"`; `:239` imports `cam_isp::mnnengine` →
  `cam_mnn`) and the worker's linked-path downcast (§9.2 C2). The APK build
  does **not** pass anw's `mnn` feature (`build-apk.sh:81` builds with
  defaults; MNN ships as `libcam_mnn.so`, `:64,71`) — production behavior is
  unchanged by the re-point.
- `cam-binder/Cargo.toml:31`: re-pointed in C1 (§9.2).
- **CLI** (`cli/` = `cam-ipa-sk`): depends on `cam-ipa` + `cam-isp`
  (`cli/Cargo.toml:9-10`); its CLI defaults to `mnn-vulkan`
  (`cli/src/lib.rs:153,189,222,255`) but it does **not** load engine libraries
  (no `dlopen` — verified) and, post-cut, `cam-isp` registers no MNN engine.
  Options: add a `cam-mnn` dependency to the CLI (links the stack into the
  binary), or let named-MNN selection fail over to the next engine (the
  registry fallthrough already exists — `DYNAMIC_ENGINE_ABI.md` §5).
  Recommendation: add the dep behind an optional CLI feature
  (`--features mnn`), default CLI behavior falls through to CPU/registered
  engines; record as a follow-up if the user prefers the fallthrough-only
  route. UNVERIFIED whether any script/test invokes the CLI with an
  `mnn-vulkan` expectation.
- Verification: `cargo tree -p cam-isp -e features` shows no `mnn` (the X8
  acceptance criterion, `MODULARIZATION_PLAN.md:207`); grep for
  `cam-isp/mnn` and `features = ["mnn"]` across all `Cargo.toml` returns
  nothing except `cam-mnn`'s own internal use.

### 9.8 Verification (per step)

**The local `mnn`-feature caveat, stated precisely.** The task directive and
the ROADMAP (`docs/overview/ROADMAP.md:3053,3057`) state the `mnn` feature
does not compile locally because the MNN tree is missing (`MNN_generated.h`
not found). **Contradicting evidence found 2026-12-20 (UNVERIFIED — cargo was
not run for this refresh):** a full MNN tree exists at `~/MNN` with every
artifact `cam-isp/build.rs` looks for — `build_isp/libMNN.so`,
`libMNN_Express.so`, `libMNN_Vulkan.so`, `build_isp/tools/converter/
libMNNConvertDeps.so`, `schema/current/MNN_generated.h`,
`tools/converter/include/` — and `mnn_dir()` falls back to `$HOME/MNN` when
`third_party/MNN` is absent (`cam-isp/build.rs:737-751`; include priority
header `:14-19`). The main checkout also carries an archived
`cam-rust/lib/aarch64-v8a/libmnn_wrapper.a` (the `MNN_PREBUILT_WRAPPER`
check-only fallback, `build.rs:431-449`), absent from fresh worktrees (the
native-lib dirs are gitignored: `.gitignore:37,51-58`). Whether `cargo build/check
-p cam-isp --features mnn` actually succeeds on this Termux/aarch64 host with
that tree (C++ toolchain, class-7-style ABI wrinkles) is **UNVERIFIED**.
Follow-up for the main agent: ask the user whether a local `MNN_DIR=~/MNN`
check is acceptable as an extra gate; until confirmed, the plan uses the
conservative gates below.

Per-commit gates (all steps):

```bash
# worktree hygiene (AGENTS.md §1.10) — shared target dir
export CARGO_TARGET_DIR=<main-checkout>/target
find . -name '*.rs' -not -path './target/*' -exec touch {} +
cargo clean -p cam-isp -p cam-mnn -p cam-types -p cam-engine-common -p cam-binder -p softisp-anw

cargo fmt --all -- --check
cargo clippy -p cam-isp  --lib --features rectifier -- -D warnings
cargo clippy -p cam-binder --lib -- -D warnings
cargo test -p cam-isp --lib --features rectifier --no-fail-fast
cargo test -p cam-isp --tests --no-run --features rectifier   # compile gate (ci.yml:316-323 mirror)
cargo check -p softisp-anw --no-default-features       # anw compiles without its mnn feature
# cam-mnn gates — require the MNN tree or an archived wrapper (see below):
cargo check -p cam-mnn                                 # with MNN_DIR/MNN_* env if the tree is usable
cargo test  -p cam-mnn --lib --no-fail-fast            # hermetic parts; MNN-runtime tests per §9.8 caveat
```

**`cam-mnn` has no opt-out from its build script.** Unlike `cam-isp` (where
the `mnn` feature gates every MNN module and the default build compiles no
C++), `cam-mnn`'s `build.rs` always compiles the C++ wrapper (or reuses
`MNN_PREBUILT_WRAPPER`, `build.rs:431-449`) and always emits
`-lMNN -lMNN_Vulkan -lMNN_Express` (`build.rs:546-548`) — so `cargo
check/test -p cam-mnn` needs the MNN tree (or the archived wrapper) on the
host. On this machine `~/MNN` supplies every artifact (§9.8 caveat above,
UNVERIFIED end-to-end); on a host without it, the with-MNN CI job is the only
compile gate for `cam-mnn` — same posture as the zero-copy work (ROADMAP:3053:
"phase A lands on rectifier-feature check/clippy + the CI `rust-test-mnn` job
as the real compile gate"). The hermetic local gate for the whole cut
therefore stays `cam-isp` default/rectifier + `cam-binder` + `anw`; every
step's `cam-mnn` validation is either local-with-`~/MNN` (if the user
confirms) or CI.

Tip-state gates (after C4, before landing):

```bash
cargo tree -p cam-isp -e features        # no mnn / mnn_buffer
cargo check -p cam-isp --all-targets --features rectifier
cargo check -p cam-mnn --all-targets     # with MNN libs present
# CI: rust-test-mnn job green (the real mnn gate), rust-test + rust-lint green
```

Device validation (user-owned, §1.7): build the APK (`build-apk.sh` —
unchanged: it already builds `cam-mnn`), install, launch via the shim, confirm
`libcam_mnn.so` loads and `mnn_vulkan_a` registers (the dynamic path is
untouched by the cut — this is a regression check, not a new behavior).

### 9.9 Cut status (landed 2026-12-21)

| Step | Status | Record |
|---|---|---|
| C1 — buffer stack + `integration.rs` → `cam-mnn`; `cam-binder` re-points | **LANDED** `3bc677b7` | ROADMAP MNN-extraction entry (the authoritative record + follow-ups) |
| C2 — engine stack + FFI + C++ wrapper + build.rs MNN span → `cam-mnn`; `cam-isp`'s `mnn` feature deleted | **LANDED** `b922fcd1` + `955054c8` + `826de009` + `a9a573b1` (+ the ort/direct_vulkan blocker fix `f9dc38dc`) | ROADMAP; the two deliberate deviations are recorded in the §9.2 move-table notes |
| C3 — tests/examples → `cam-mnn`; ci.yml reconciled (blocking `cargo test -p cam-mnn --tests --no-run` compile gate) | **LANDED** `7503476f` + `5108e18f` + `d88ecbe1` | ROADMAP; §9.5 resolved (the optional-dev-dep design rejected by Cargo, the fallback landed) |
| C4 — feature hygiene + doc/AGENTS/plan sync | **this commit** (branch `agent-mnn-extract-c4`) | stale-citation sweep (code doc comments), `cam-rust/README.md` + root `README.md`, this plan (§9.2/§9.4/§9.5 + this section), AGENTS.md §2/§3, `build-test-libs.sh` comment |

The authoritative record lives in `docs/overview/ROADMAP.md`'s MNN-extraction
entry (branch names, gate records, follow-ups); this section is the plan-side
summary.
