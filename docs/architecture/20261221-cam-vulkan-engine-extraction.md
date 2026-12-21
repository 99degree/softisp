# Design sketch: move the `direct_vulkan` engine out of `cam-isp` into `cam-vulkan`

**Date:** 2026-12-21 · **Branch:** `agent-cam-vulkan-design` · **Base:** `origin/master` `71a0c55b`
**Directive:** "todo move direct vulkan to cam-vulkan and make it independent." (ROADMAP PENDING, `docs/overview/ROADMAP.md:3259`)
**Status:** DESIGN ONLY — no code touched by this document. Read-only inventory + plan, mirroring the
cam-mnn backend extraction (`docs/architecture/BACKEND_EXTRACTION_PLAN.md`, landed 2026-12-21).

This sketch follows the cam-mnn precedent's hard-won rules: **(1)** inventory with `file:line` *before*
planning (the draft's premises went stale twice there — §0 below corrects three stale premises in the
task framing); **(2)** the circularity check decides atomic-vs-splittable (§2); **(3)** the contracts
seam is the import boundary (§2.2); **(4)** every cut commit keeps the hermetic gates green — the
feature-gated gate is CI's job (§3.2); **(5)** a small, independently-verifiable first PR (§5).

---

## 0. Stale premises corrected up front (the cam-mnn lesson #1)

Three premises in the task framing did **not** survive contact with the tree. They are corrected here
so the execution plan is built on facts, not on the draft's assumptions.

1. **`ci.yml` has NO explicit `direct_vulkan` combo and NO `ORT_SKIP_DOWNLOAD` gate.** Verified by
   grep: `cam-vulkan`/`cam_vulkan` appears **0 times** in `.github/workflows/ci.yml`; every per-crate
   loop (ci.yml:61, 241, 306, 546, 649, 667, 684, 866, 894, 914) builds `cam-isp` with
   `--features "rectifier"` only. `ORT_SKIP_DOWNLOAD` appears **0 times** in `ci.yml` — it lives only in
   `AGENTS.md` §3 as a *local* workaround. The DV engine is compiled in CI **only** as a side effect of
   the two `--workspace --doc` doctest steps (ci.yml:346 no-MNN, ci.yml:596 with-MNN), which build every
   workspace member — `cam-vulkan` is a member (root `Cargo.toml:22`) and hard-depends on
   `cam-isp` with `features = ["direct_vulkan"]`. **Consequence:** there is a real *gate gap* (no
   clippy/test/build gate exercises `direct_vulkan` or `cam-vulkan`), already recorded as a ROADMAP
   follow-up (`ROADMAP.md:9`). Closing it is a deliberate `ci:` change and part of this move (§3.4), not
   a pre-existing safety net we can lean on.

2. **`agent-dv-blocks` has NOT landed in this tree.** `git merge-base --is-ancestor 210185f4 HEAD` →
   NO (nor is the fix `9b618287`). Only `dv-stages` (`5e5df9ad`) is an ancestor. The current
   `direct_vulkan_plan.rs` gap table still lists `Grayscale / Crop / ChromaticAberration / BayerProc`
   as *unsupported* (`direct_vulkan_plan.rs:353-360`) — the pre-`dv-blocks` state. **Consequence:** the
   ROADMAP already records the dependency ("`agent-dv-blocks` lands first — it edits exactly the files
   the move would relocate", `ROADMAP.md:3259`). This move is **blocked on `dv-blocks` landing** (§4,
   R1); executing before it forces a painful rebase of `dv-blocks` onto relocated files.

3. **`cam-vulkan` is a thin *packaging shell*, not a half-moved engine.** `src/ffi.rs` (50 lines) is a
   dlopen registration stub; `src/lib.rs` is 7 lines (`pub mod ffi;`); `build.rs` is 14 lines (an
   Android `-landroid` link-arg only). **Zero engine implementation lives in `cam-vulkan` today.** So
   this is a *real implementation move* (~2.5k Rust + 3.4k C++ + shaders relocating out of `cam-isp`),
   even though the *dlopen boundary* (`libcam_vulkan.so` + `softisp_vulkan_register`) already exists and
   is unchanged — for the production APK it is effectively a packaging move (same exported symbols),
   for the codebase it is a genuine extraction (§2.4).

---

## 1. Current inventory (verified against `71a0c55b`)

### 1.1 The DV Rust surface in `cam-isp` (moves out)

| File | Lines | Embedded `#[test]` | Role |
|---|---:|---:|---|
| `cam-rust/cam-isp/src/direct_vulkan.rs` | 448 | 2 | The engine: `DirectVulkanEngine` (`IspEngine` impl), `DirectVulkanProfile`, `register_factories`, `aux_from_stats`, `tone_stats_from_histogram`. Imports the cam-isp contract surface (§2.2). |
| `cam-rust/cam-isp/src/direct_vulkan_sys.rs` | 1213 | 14 | Pure FFI: the `extern "C"` block (`dv_*`, :10-114), `DvIspParams` (128-B, assert :244), `DvStats` (1668-B, assert :443), `DV_FLAG_*`/`DV_CS_*`/`DV_Y_*` constants, quantise helpers, `DirectVulkanContext`, AHB/dma-buf probes. **Only std + `cam_native_android` imports.** |
| `cam-rust/cam-isp/src/direct_vulkan_plan.rs` | 832 | 15 | Chain classifier: `DirectVulkanPlan`, `DirectVulkanStages` (the gap table), `from_blocks`/`classify`/`classify_kind` (:192-370), `params` (:382+). |
| **Rust subtotal** | **2493** | **31** | |

`direct_vulkan_sys.rs` is the *only* cam-isp consumer of `cam-native-android`
(`cam_native_android::ahb::Ahb::probe_input_slot()`, :642) — verified: no other cam-isp module uses it.

### 1.2 The C++ / shader artifacts in `cam-isp/direct_vulkan/` (moves out)

| Artifact | Size | Role |
|---|---:|---|
| `direct_vulkan.cpp` | 3412 lines | C++ Vulkan entry: `extern "C"` `dv_*` (:2147+), the `DvIspParams` twin + `static_assert(==128)` (:44, :69), `DvStats` twin + `static_assert(==1668)` (:79, :92), context create/destroy, shader load, the four `run_*_isp` dispatches, stats readback. |
| 6 × `*.comp` | 2426 lines | GLSL compute shaders: `raw16_bgra` (569), `raw16_bgra_image` (570), `raw16_bgra_strided` (550), `isp_image_in` (529), `stats` (107), `stats_image_in` (101). |
| 6 × `*.spv` | ~184 KB | Committed SPIR-V binaries (checked in, regenerated by `glslangValidator`). |
| 6 × `*_spv.inc` | ~1.1 MB | 16-bytes-per-line C arrays embedding the `.spv` (the C++ `#include`s these). |
| **dir total** | **1.6 MB** | |

The `DvIspParams`/`DvStats` **128-B / 1668-B asserts are a Rust↔C++↔GLSL triple** (Rust
`direct_vulkan_sys.rs:244,443`; C++ `direct_vulkan.cpp:69,92`; the GLSL `Params` block in the `.comp`
sources). All three sides live in the same `direct_vulkan/` + `direct_vulkan_sys.rs` cluster, so they
move together and stay in sync — see §4, R4.

### 1.3 The `cam-vulkan` wrapper as it stands today (the destination shell)

| File | Lines | Today's content |
|---|---:|---|
| `cam-rust/cam-vulkan/src/ffi.rs` | 50 | `softisp_vulkan_register` (C ABI) + `create_vulkan_a/b` factories. **Imports `cam_isp::direct_vulkan::DirectVulkanEngine` (:13) and `cam_isp::engine::IspEngine` (:14).** Registers names `direct_vulkan_a`/`direct_vulkan_b` at priorities 98/97. |
| `cam-rust/cam-vulkan/src/lib.rs` | 7 | `pub mod ffi;` + a doc comment stating the engine "lives in `cam-isp` behind the `direct_vulkan` feature". |
| `cam-rust/cam-vulkan/build.rs` | 14 | Android-only: forces `-landroid` (`--push-state,--no-as-needed`) so `AHardwareBuffer_getNativeHandle` resolves at dlopen. **No C++ compile, no SPIR-V, no loader link.** |
| `cam-rust/cam-vulkan/Cargo.toml` | 16 | `crate-type = ["rlib","cdylib"]`; deps `cam-isp = { features = ["direct_vulkan"] }`, `cam-types`, `log`. |

### 1.4 The `direct_vulkan` feature + build span in `cam-isp` (deleted / relocated)

| Site | Lines | Content |
|---|---|---|
| `cam-isp/Cargo.toml:12` | 1 | `cam-native-android = { …, optional = true }` — orphaned once the feature goes (only DV used it). |
| `cam-isp/Cargo.toml:39-42` | 4 | `direct_vulkan = ["dep:cam-native-android"]` feature. |
| `cam-isp/src/lib.rs:80-85` | 6 | `#[cfg(feature="direct_vulkan")] pub mod direct_vulkan{,_plan,_sys};` |
| `cam-isp/src/lib.rs:151,165-168` | 4 | `init()`'s DV registration block + the doc sentence. |
| `cam-isp/build.rs:34-35` | 2 | `#[cfg(feature="direct_vulkan")] link_direct_vulkan();` call site in `main()`. |
| `cam-isp/build.rs:432-483` | 52 | `link_direct_vulkan()`: 19 `rerun-if-changed` lines, `cc::Build` of `direct_vulkan.cpp` (`c++17`), `setup_cc_for_android`, then Android `-lsoftisp_vulkan -lc++_shared -landroid` (via `abi_dir()`) / desktop `-lvulkan -lstdc++`. |
| `cam-isp/src/engine.rs:977-990` | 14 | `#[cfg(feature="direct_vulkan")]` test `test_direct_vulkan_is_explicit_opt_in_only` (registry selection by name). |

**Build-script hazard (the C2 lesson, verbatim):** `build.rs:426-430` carries the scar tissue — the
cam-mnn C2 span move deleted `link_direct_vulkan()` + `link_onnxruntime()` while their `main()` call
sites stayed, breaking *every* `direct_vulkan`/`ort` build (`f9dc38dc` restore). The DV span **and its
call site** must move as one unit, and a gate that actually enables `direct_vulkan` must exist (§3.4).

### 1.5 Every external touchpoint (the blast radius)

| # | Site | Lines | What it does | Move impact |
|---|---|---|---|---|
| T1 | `anw/Cargo.toml:53` | 1 | `direct_vulkan = ["cam-isp/direct_vulkan"]` | Re-point to `dep:cam-vulkan` (feature *name* stays `direct_vulkan`). |
| T2 | `anw/src/pipeline_runner/mod.rs:28-29` | 2 | `#[cfg(feature="direct_vulkan")] use cam_isp::direct_vulkan::DirectVulkanEngine;` | → `cam_vulkan::…::DirectVulkanEngine`. |
| T3 | `anw/src/pipeline_runner/worker.rs:524-537, 838, 1328-1331` | ~20 | Downcast `engine.as_any().downcast_ref::<DirectVulkanEngine>()` (:525), `supports_dma_buf()` (:531), the DV `process` arm (:1328-1331). | Type re-point; the downcast needs `cam-vulkan` as an **rlib** dep (same-source vtable guarantee). |
| T4 | `anw/src/ahb_input.rs:68,75` | 2 | `#[cfg(feature="direct_vulkan")]` buffer-sizing switch (no type use). | Unchanged (anw's own feature flag). |
| T5 | `anw/src/app/engine_select.rs:38` | 1 | `cfg!(all(feature="direct_vulkan", not(feature="burn")))` (no type use). | Unchanged. |
| T6 | `anw/src/engine_loader.rs:44, 226` | 2 | `("libcam_vulkan.so","softisp_vulkan_register")` dlopen entry; `is_test_only_engine` name match. | Unchanged (the `.so` name + symbol are stable). |
| T7 | `anw/src/crashlog.rs:731` | 1 | `"cam_vulkan"` in a library-name list. | Unchanged. |
| T8 | `android-shim-app/src/lib.rs:62,74` | 2 | `libcam_vulkan.so` in the staged + optional dependency lists. | Unchanged. |
| T9 | `build-apk.sh:66,73` | 2 | `cargo build -p cam-vulkan` + copy `libcam_vulkan.so` to `cam-rust/lib/<abi>`. | Unchanged command; the crate now carries the C++ span. |
| T10 | `build-test-libs.sh:195-203, 229, 234` | ~10 | `DIRECT_VULKAN=1` → `--features direct_vulkan` on the anw build; engine loop builds `cam-vulkan`. | anw feature re-point (T1); engine loop unchanged. |
| T11 | `push-test-libs.sh:86,168` | 2 | `cam_vulkan` in the engine push lists. | Unchanged. |
| T12 | `.github/workflows/ci.yml` | — | **No** explicit DV combo (premise #1). Only the `--workspace --doc` steps touch `cam-vulkan`. | Add a deliberate DV/`cam-vulkan` gate (§3.4). |
| T13 | Docs (`BACKEND_EXTRACTION_PLAN`, `DYNAMIC_ENGINE_ABI`, `MODULARIZATION_PLAN`, `PLATFORM_ISOLATION`, `RECTIFIER_ENGINE_UNIFICATION`, ~30 `docs/isp/*`, `AGENTS.md` §2/§3/§8) | — | Prose references to the DV engine's home. | Doc-sync pass at the tip (§3.3, C4-equivalent). |

**Verified NON-touchpoints:** `cam-ipa`, `cam-binder`, `cli` (= `cam-ipa-sk`) have **zero**
`direct_vulkan`/`cam-vulkan` references (grep). `DvIspParams`/`DvStats`/`DirectVulkanContext` are used
**nowhere outside** the three DV files + the two integration tests + `lib.rs`'s module decls — the FFI
types do not leak across the crate boundary today. anw's only concrete-type dependency is
`DirectVulkanEngine` + `supports_dma_buf()` (T3).

### 1.6 The DV tests

| Test | Lines | Gate | Notes |
|---|---:|---|---|
| `cam-isp/tests/test_direct_vulkan_ahb.rs` | 715 | `#![cfg(all(feature="direct_vulkan", target_os="android"))]`; device `#[ignore]` | AHB/VkBuffer path + **parity vs `CpuEngine`** (imports `cam_isp::cpu`, `cam_isp::profile`, `cam_isp::warp`, `cam_types`). |
| `cam-isp/tests/test_direct_vulkan_image.rs` | 275 | same gate; device `#[ignore]` | Storage-`VkImage` output path probes (`direct_vulkan_sys` only). |
| `cam-isp/src/engine.rs:977-990` | 14 | `#[cfg(feature="direct_vulkan")]` | Registry: DV must not win auto-selection; `select_engine_by_name("direct_vulkan")` resolves. |
| embedded unit tests | — | feature-gated with their modules | 2 (engine) + 14 (sys quantise/size) + 15 (classifier) = 31. |

Both integration tests are hermetic on CI (never compiled: `target_os != android`) and device-run only.
The parity test builds a `PipelineProfile::FUSED` chain (cam-isp blocks) and hands it to
`DirectVulkanEngine::build` — so post-move it lives in `cam-vulkan/tests/` importing **both**
`cam_vulkan` (engine) and `cam_isp` (`CpuEngine`, `profile`, `warp`); the legal `cam-vulkan → cam-isp`
edge makes this work unchanged.

---

## 2. Dependency-direction analysis (the circularity check)

### 2.1 Does the engine consume its FFI types directly? — YES (the cam-mnn atomicity trap)

This is the decisive question, and the answer collapses the staging:

- `direct_vulkan.rs:16` imports `crate::direct_vulkan_sys::{DirectVulkanContext, DvStats}`.
- `direct_vulkan_plan.rs:26-30` imports `crate::direct_vulkan_sys::{DvIspParams, DV_FLAG_*, DV_CS_*}`.
- The C++ `direct_vulkan.cpp` is compiled by the `link_direct_vulkan()` span and exposes the `dv_*`
  entry points the Rust `extern "C"` block calls; the C++ `DvIspParams`/`DvStats` twins must match the
  Rust structs the engine passes.

Therefore **"move the FFI first, engine stays" is NOT cycle-free.** If `direct_vulkan_sys.rs` left
`cam-isp` while `direct_vulkan.rs`/`direct_vulkan_plan.rs` stayed, cam-isp's engine would import FFI
types from `cam-vulkan` → a `cam-isp → cam-vulkan` edge; and `cam-vulkan → cam-isp` (the engine
implements `IspEngine`) already exists → **cycle**. Cargo rejects dependency cycles even through
optional features (the cam-mnn §8.3 finding). **The engine + FFI + plan + C++ + shaders + build span
must leave `cam-isp` in one atomic sequence** — one branch, a small series of commits whose *tip* is the
first fully-green state (§3.1), exactly the cam-mnn X4-X7 collapse (§9.1).

### 2.2 The seam: what `cam-vulkan` would import from `cam-isp` post-move

The engine's cam-isp imports, classified against the fenced `cam_isp::contracts` surface
(`cam-isp/src/contracts.rs`):

| DV import (current `crate::` path) | In `contracts.rs`? | Verdict |
|---|---|---|
| `engine::{IspEngine, ProcessParams, EngineFactory, register_engine}` | ✅ :24-27 | stays-behind-contract |
| `error::{IspError, IspResult}` | ✅ :20 | stays-behind-contract |
| `controller::IspController` | ✅ :54 | stays-behind-contract |
| `pipeline::IspBlock` | ✅ :36 | stays-behind-contract |
| `pipeline::types::{IspFrame, IspAuxOutput}` | ✅ :37 (re-export of `cam_types::frame`) | stays-behind-contract |
| `runtime_config::Flag` | ✅ :41 | stays-behind-contract |
| `isp_params::{IspParams, WbParams, CcmParams, ToneParams}` (via `params()`) | ✅ :31 | stays-behind-contract |
| `cam_types::FrameFormat` | n/a (cam-types) | stays |
| **`pipeline::{BlockKind, StageTuning}`** | ❌ **not re-exported** | **seam widening needed** (or plain path) |
| **`blocks::ColorSpace`** | ❌ **not re-exported** | **seam widening needed** (or plain path) |

So **the engine's core dependency is already contract-covered** — the DV engine is, structurally, the
same shape as `cam-mnn`'s engine (which imports `cam_isp::engine`, `cam_isp::error`,
`cam_isp::controller`, `cam_isp::pipeline`, `cam_isp::init` — all legal `cam-mnn → cam-isp` edges).

**The one genuine seam question** (raised in the task): *does the plan classifier's `StageTuning` /
`BlockKind` dependency force a contracts-seam widening?*

- **Strictly, no.** `BlockKind` (`pipeline/block_kind.rs:15`), `StageTuning`
  (`pipeline/types/block.rs:305`) and `ColorSpace` (`blocks/colorspace.rs:19`) are all `pub`, so
  `cam-vulkan` could import them via the plain `cam_isp::pipeline::BlockKind` etc. paths — exactly as
  `cam-mnn` imports plain `cam_isp::` paths today. The move would compile without touching
  `contracts.rs`.
- **But it is the right place.** These three types are the *fused-engine introspection contract*: the
  `IspBlock::kinds()` / `IspBlock::stage_tuning()` channels exist precisely so a single-pass engine can
  read a chain without downcasting (`StageTuning` was added by `dv-stages` for this). `contracts.rs` is
  "a single greppable seam for the eventual move of these contracts into `cam-types` (Phase 2)". Adding
  them completes the seam and documents the contract. Note `StageTuning` carries
  `Option<crate::blocks::ColorSpace>` (`block.rs:313`), so `ColorSpace` must widen alongside it; all
  three are pure data types (no cam-isp impl dependencies in the enum/struct themselves), so the widening
  is trivial re-exports.
- **Recommendation:** widen `contracts.rs` with `BlockKind`, `StageTuning`, `ColorSpace` as the
  **first, independent PR** (§5) — it is pure re-exports, zero behavior change, all gates green by
  construction, and it de-risks the move. The move branch then imports these three through `contracts`
  (or plain paths if PR-1 has not landed — the move is not hard-blocked on it).

### 2.3 Cycle verdict

**Cycle-free, but the engine↔FFI cut is atomic.** Post-move the only DV-related edge is
`cam-vulkan → cam-isp` (legal: the engine implements cam-isp's `IspEngine`, consumes its contracts).
`cam-isp` keeps **zero** references to `cam-vulkan` (the feature, the three module decls, the
registration block, the build span and the `cam-native-android` dep all leave). There is no
`cam-isp → cam-vulkan` edge at the tip, and none can be introduced mid-branch without recreating the
cycle of §2.1. This is **Strategy A (leaf extraction)** from `BACKEND_EXTRACTION_PLAN.md` §2 — the same
posture as `cam-mnn`/`cam-burn`: `cam-vulkan` is a leaf *above* `cam-isp`, registered by the app.

### 2.4 Target Cargo wiring

**`cam-vulkan/Cargo.toml` after the move:**

```toml
[lib]
crate-type = ["rlib", "cdylib"]        # unchanged: rlib for the static link, cdylib for dlopen

[build-dependencies]
cc = "1"                                # NEW: the moved link_direct_vulkan C++ span

[dependencies]
cam-isp = { path = "../cam-isp" }       # NO features — the direct_vulkan feature is gone
cam-types = { path = "../cam-types" }   # unchanged
cam-native-android = { path = "../cam-native-android" }  # NEW: AHB probe (sys.rs:642)
log = { workspace = true }              # unchanged
```

**`cam-isp` after the move:** deletes the `direct_vulkan` feature (`Cargo.toml:42`), the optional
`cam-native-android` dep (`:12` — orphaned, §1.1), the three module decls (`lib.rs:80-85`), the
`init()` registration block (`:165-168`), the build span + call site (`build.rs:34-35, 432-483`), and
the engine.rs test (`:977-990`). The `cc` build-dependency **stays** only if another span still uses it
— verify at execution (the `ort` span does not use `cc`; if `direct_vulkan` was the sole `cc` consumer,
`cc` leaves too — **check before deleting**, the C2 scar says do not delete build deps blindly).

**Does `cam-isp` keep ANY `direct_vulkan` residue?** Only *name-level* residue, by design:
- the engine *names* `direct_vulkan_a`/`direct_vulkan_b` and the registry fallthrough
  (`engine_loader.rs:226`, `candidate_names`) are string-based and stay in anw/cam-isp's registry —
  they do not reference the type;
- `engine.rs`'s registry machinery (`register_engine`, `select_engine_by_name`) is generic and stays;
- the `runtime_config.rs:5` doc comment mentions `direct_vulkan` in prose (reword at doc-sync).

No *code* residue: after the tip, `grep -rn 'direct_vulkan' cam-isp/src/` returns only doc prose.

**Static-link registration path:** mirror `cam-mnn`'s `pub fn register()` (`cam-mnn/src/lib.rs:64-65`)
— add `cam_vulkan::register()` calling `DirectVulkanEngine::register_factories()`, so the static-link
build (`build-test-libs.sh DIRECT_VULKAN=1`) can register without dlopen. `ffi.rs` keeps the dlopen
path (import re-pointed `cam_isp::direct_vulkan::…` → `crate::…`).

---

## 3. The cut sequence

### 3.1 Commit-by-commit plan (one branch; tip = first fully-green state)

Mirrors cam-mnn §9.2. Every commit keeps `cargo fmt` + the **hermetic** gates green (cam-isp
default/rectifier, anw, the moved-test compile gates); the `direct_vulkan`-gated compile is validated by
the CI gate added in §3.4 (the hermetic local gates never enable it — §3.2).

- **C0 — contracts-seam widening (optional standalone PR, §5).** Add `BlockKind`, `StageTuning`,
  `ColorSpace` re-exports to `cam-isp/src/contracts.rs`. Pure re-exports; no DV code touched. If it
  lands as PR-1, the branch below starts at C1; otherwise C0 folds in as the first commit.

- **C1 — the atomic move.** `git mv` + path rewrites (bodies unchanged except import paths):

  | from (cam-isp) | to (cam-vulkan) |
  |---|---|
  | `src/direct_vulkan.rs` | `src/engine.rs` |
  | `src/direct_vulkan_sys.rs` | `src/sys.rs` |
  | `src/direct_vulkan_plan.rs` | `src/plan.rs` |
  | `direct_vulkan/` (cpp + 6 `.comp` + 6 `.spv` + 6 `.inc`) | `direct_vulkan/` (crate-root dir, same names) |
  | `build.rs` `link_direct_vulkan()` span + call site | `cam-vulkan/build.rs` (plus the `abi_dir()` + `setup_cc_for_android()` helpers it calls — §3.3) |
  | `tests/test_direct_vulkan_ahb.rs`, `tests/test_direct_vulkan_image.rs` | `cam-vulkan/tests/` |

  Dependency edits per §2.4. `cam-vulkan/src/lib.rs` gains the module decls + `pub fn register()`;
  `src/ffi.rs` import paths re-point (`cam_isp::direct_vulkan::DirectVulkanEngine` →
  `crate::engine::DirectVulkanEngine`, `cam_isp::engine::IspEngine` → `cam_isp::engine::IspEngine`
  [stays a cam-isp import]). `cam-isp`: delete the feature, dep, module decls, init block, build span,
  engine.rs test. anw: re-point T1/T2/T3. **Acceptance at C1's tip:** `cam-isp` compiles with default +
  `rectifier` + `ort` + `cabi` (no `direct_vulkan`); `cam-vulkan` compiles (C++ span green); `anw`
  compiles with and without its `direct_vulkan` feature; `cargo tree -p cam-isp -e features` shows no
  `direct_vulkan`; the 31 embedded unit tests + the registry test pass in `cam-vulkan`.

- **C2 — test + example migration polish.** The two integration tests move in C1; C2 verifies their
  `cam_isp` imports (`CpuEngine`, `profile`, `warp`, `cam_types`) resolve from `cam-vulkan/tests/` and
  updates their header run-commands (`cargo test -p cam-vulkan --test test_direct_vulkan_ahb …`). The
  engine.rs registry test re-homes as a `cam-vulkan` integration test (register → `select_engine_by_name`
  → assert priority-0 opt-in).

- **C3 — CI gate (§3.4) + doc/ROADMAP sync (§3.3).** The deliberate `ci:` change adding the
  `direct_vulkan`/`cam-vulkan` gate; AGENTS.md §2/§3/§8 + the ~30 doc references; ROADMAP entry update.

### 3.2 Gates per step

The hermetic gates (never enable `direct_vulkan`) run on **every** commit:

```bash
export CARGO_TARGET_DIR=<main-checkout>/target        # §1.10 shared target dir
find . -name '*.rs' -not -path './target/*' -exec touch {} +
cargo clean -p cam-isp -p cam-vulkan -p cam-types -p softisp-anw

cargo fmt --all -- --check
cargo clippy -p cam-isp  --lib --features rectifier -- -D warnings
cargo test   -p cam-isp  --lib --features rectifier --no-fail-fast
cargo check  -p softisp-anw --no-default-features               # anw without its direct_vulkan feature
cargo check  -p softisp-anw --features direct_vulkan            # anw WITH the feature (T1-T3 re-point)
```

The **feature-gated** gates (the DV compile itself — CI's job per §3.4, local equivalents here):

```bash
# cam-vulkan now owns the C++ span; these are the real DV compile gates.
cargo clippy -p cam-vulkan --lib -- -D warnings          # desktop: links -lvulkan -lstdc++
cargo test   -p cam-vulkan --lib --no-fail-fast          # the 31 embedded unit tests (hermetic)
cargo check  -p cam-vulkan --all-targets                 # tests compile (device tests skip off-android)
# cam-isp must stay green WITHOUT the feature:
cargo check  -p cam-isp --lib --all-features             # ort/cabi/rectifier; no direct_vulkan left
# the production engine-lib build (build-apk.sh:66 equivalent):
cargo build  -p cam-vulkan                               # cdylib libcam_vulkan.so links
```

> **Local-host caveat (the cam-mnn §9.8 posture):** `cargo clippy/check -p cam-vulkan` on this
> Termux/aarch64 host compiles `direct_vulkan.cpp` and links `-lsoftisp_vulkan` from
> `cam-rust/lib/<abi>` (anw/build.rs builds the loader). Whether that link resolves end-to-end on this
> host is **UNVERIFIED** (cargo was not run for this sketch). On a host without the loader/ICD, the CI
> gate (§3.4) is the real compile gate — same posture as the zero-copy and cam-mnn work. The
> device-run integration tests stay `#[ignore]`d (Adreno ICD exposes no dma_buf import on this host —
> `ROADMAP.md:3261`).

### 3.3 Build-script implications

- **The `link_direct_vulkan()` span + its `main()` call site move together** (§1.4 hazard). The C2 scar
  (`build.rs:426-430`) is the explicit warning: a span move that orphans a call site broke every
  `direct_vulkan`/`ort` build. C1 must move both and re-verify with a gate that enables the feature.
- **Helper duplication:** the span calls `setup_cc_for_android()` and `abi_dir()`, both defined in
  `cam-isp/build.rs`. `cam-vulkan/build.rs` needs them too. Options: (a) copy the two helpers into
  `cam-vulkan/build.rs` (the cam-mnn C2 precedent — it copied the NDK helpers into `cam-mnn/build.rs`,
  generating follow-up #5 "build.rs NDK-helper duplication"); (b) extract a shared `cam-isp-cpp`
  build-support crate (the unrealized cam-mnn proposal). **Recommend (a) for this move** (small,
  self-contained), record (b) as a follow-up.
- **SPIR-V artifacts:** the 6 `.spv` + 6 `.inc` move with the `direct_vulkan/` dir; the 19
  `rerun-if-changed` lines move verbatim. The `.inc` files are `#include`d by the C++ — no Rust change.
- **`DIRECT_VULKAN=1` path (`build-test-libs.sh:195-203`):** adds `--features direct_vulkan` to the
  **anw** build. Post-move that feature maps to `dep:cam-vulkan` (T1), so the static-link anw build
  pulls the engine rlib + calls `cam_vulkan::register()` (§2.4). The engine loop (`:229,234`
  `cargo build -p cam-vulkan`) is unchanged.
- **anw's engine build list:** `build-apk.sh:62-67` already builds `cam-vulkan` as an engine `.so`; the
  command is unchanged, but the crate now compiles 3.4k lines of C++ — the APK engine-libs step gets
  slower (a one-time cost, cached after).

### 3.4 CI implications (a deliberate `ci:` change — closes the gate gap)

Current state (premise #1): **no** ci.yml step builds `cam-vulkan` or enables `cam-isp/direct_vulkan`
in a per-crate gate. The move should **add** the gate the gap analysis (`ROADMAP.md:9`) calls for:

- **`rust-lint` / `rust-lint-full`:** add `cam-vulkan` to a clippy step. It needs `libvulkan-dev` on the
  runner (the C++ span links `-lvulkan` on Linux) — the with-MNN job already installs it (ci.yml:430);
  the plain lint job (ci.yml:113) does too. A `cargo clippy -p cam-vulkan --lib -- -D warnings` step
  belongs in the job that has `libvulkan-dev`.
- **`rust-test` / `rust-test-mnn`:** add `cargo test -p cam-vulkan --lib --no-fail-fast` (the 31
  hermetic unit tests) + a `cargo test -p cam-vulkan --tests --no-run` compile gate (the moved
  integration tests compile; they skip off-device). Mirror cam-mnn C3's blocking
  `--tests --no-run` pattern (ci.yml:576-592).
- **`rust-clean-rebuild`:** ensure it builds `cam-vulkan` (the clean-rebuild purpose — no stale
  `libdirect_vulkan.a` / SPIR-V — now applies to `cam-vulkan/build.rs`).
- **The `--workspace --doc` steps (ci.yml:346, 596):** these already build `cam-vulkan` (hard dep).
  **Verify** the no-MNN job (ci.yml:285-288 installs only `libv4l-dev`, not `libvulkan-dev`) currently
  links the DV C++ successfully there — if it does not, either `libvulkan-dev` must be added to that
  job or `cam-vulkan` excluded from the no-MNN `--doc` run (as `cam-mnn` is, ci.yml:346). This is a
  **verification item**, not an assumption (§4, R6).
- **AGENTS.md §3 per-crate loops:** add `cam-vulkan` to the clippy/test loops — the "closing a gate gap
  is a deliberate `ci:` change" case (AGENTS.md §3).

---

## 4. Risks + open questions

| # | Risk / question | Assessment |
|---|---|---|
| **R1** | **`dv-blocks` has not landed** (premise #2). It edits `direct_vulkan_plan.rs`, `direct_vulkan_sys.rs`, the `.comp`/`.spv`/`.inc` artifacts — exactly the files this move relocates. | **Hard sequencing dependency.** Land `dv-blocks` first (ROADMAP `:3259`), then branch from the new `origin/master`. Executing out of order forces `dv-blocks` to rebase onto relocated files (its 7 commits + regenerated shader artifacts would conflict against `cam-vulkan/` paths). **Gate this move on `dv-blocks` landing.** |
| **R2** | **anw's concrete-type downcast (T3)** crosses the dlopen boundary. Post-move it needs `cam-vulkan` as an anw rlib dep for the vtable to line up. | Sound: the same-source/same-compiler guarantee the dynamic ABI already relies on (`engine_loader.rs:10-14`) covers the rlib link. The production dlopen build does **not** enable anw's `direct_vulkan` feature, so `direct_active` is `false` and the downcast never runs there (worker.rs:528-529) — the re-point only affects the static/test build. Alternative (add `supports_dma_buf()` to a capability trait) is a larger contract change; not recommended for this move. |
| **R3** | **`direct_vulkan` feature name in anw** — the cfg sites (T4/T5) are anw's own flag; only T1 (the feature's *target*) and T2/T3 (the type) change. | Low risk. Keep the feature **name** `direct_vulkan` (all cfg sites stay); re-point only `= ["dep:cam-vulkan"]`. No cfg-site churn. |
| **R4** | **The 128-B / 1668-B assert twins move crates.** Rust `DvIspParams`/`DvStats` (`sys.rs:244,443`) and C++ twins (`cpp:69,92`) + the GLSL `Params` block are a triple contract. | They move **together** (all in the `direct_vulkan/` + `sys.rs` cluster), so the `static_assert`s and `const _: assert!` stay in one crate and cannot drift. No cross-crate layout risk post-move. (Pre-move they are already in sync — `dv-stages` triple-checked the `config_y` layout, ROADMAP `:3261`.) |
| **R5** | **Snapshot/restore + `PipelineSnapshot`/`PipelineDiff`** — does the DV path touch cam-isp's pipeline snapshot machinery? | The DV engine reads the chain only via `IspBlock::kinds()`/`stage_tuning()` at `build()` (plan.rs:191); it does **not** use `PipelineSnapshot`/`PipelineDiff`/`GraphComposer`. No snapshot coupling found. **Verify** at execution that no `direct_vulkan` reference hides in `pipeline/snapshot.rs` (grep was clean). |
| **R6** | **Does the no-MNN `--workspace --doc` job currently link the DV C++ without `libvulkan-dev`?** (ci.yml:285-288 installs only `libv4l-dev`.) | **UNVERIFIED** (cargo not run). If it links today, the ubuntu runner image must supply `libvulkan`; if it does not, that job is already silently not building `cam-vulkan` (contradicting the member inclusion) — either way, the §3.4 gate must pin `libvulkan-dev` explicitly. Resolve during C3. |
| **R7** | **`cc` build-dep deletion in cam-isp.** If `direct_vulkan` was cam-isp's sole `cc` consumer, removing the span orphans `cc`. | **Check before deleting** — the C2 scar (`build.rs:426-430`) is precisely a blind build-dep/span deletion. Grep `build.rs` for other `cc::Build` users at execution; keep `cc` if any remain. |
| **R8** | **Engine `priority()` = 0** (direct_vulkan.rs:159-163) — explicit opt-in only. | Unchanged by the move; the registry test (C2) preserves the "must not win auto-selection" invariant across the crate boundary. |
| **R9** | **Doc drift** — ~30 `docs/isp/*` + 6 architecture docs + AGENTS.md cite the DV engine's cam-isp home. | Doc-sync at C3 (cam-mnn C4 precedent: a line-verified stale-citation sweep). Not a code risk. |

**Open questions for the parent/main agent:**
1. Confirm `dv-blocks` has landed before branching (R1) — this move is gated on it.
2. Decide helper-duplication route: copy `setup_cc_for_android`/`abi_dir` into `cam-vulkan/build.rs`
   (recommended) vs. a shared `cam-isp-cpp` build-support crate (§3.3).
3. Decide whether C0 (contracts widening) lands as a standalone PR first (§5) or folds into the branch.
4. Confirm the local-host `cam-vulkan` link posture (§3.2 caveat) — is a `~/MNN`-style local gate
   acceptable, or is CI the only `direct_vulkan` compile gate?

---

## 5. Recommended first PR (small, independently verifiable)

**PR-1: widen the `cam_isp::contracts` seam with the fused-engine introspection types.**

Add three re-exports to `cam-rust/cam-isp/src/contracts.rs` (next to the existing pipeline-contract
block, :33-37):

```rust
pub use crate::pipeline::{BlockKind, StageTuning};
pub use crate::blocks::ColorSpace;
```

with a one-line doc comment noting these are the fused-engine (direct-Vulkan) introspection channels
(`IspBlock::kinds()` / `IspBlock::stage_tuning()`), completing the contract surface a single-pass backend
reads. Optionally also re-export the DV engine's param types if not already present (they are:
`isp_params`, :31).

**Why this is the right first PR:**
- **Small:** three re-export lines, one file.
- **Independently verifiable:** pure re-exports — zero behavior change, zero DV code touched. Green by
  construction: `cargo fmt`, `clippy -p cam-isp --lib --features rectifier -D warnings`,
  `clippy -p cam-isp --lib --all-features`, `test -p cam-isp --lib --features rectifier`, and
  `ORT_SKIP_DOWNLOAD=1 cargo check -p cam-isp --lib --all-features` (the AGENTS.md §3 local gate).
- **A real prerequisite, not churn:** it answers the task's seam question (§2.2) by landing the answer —
  the move branch then imports `BlockKind`/`StageTuning`/`ColorSpace` through the fenced seam instead of
  reaching into `cam_isp::pipeline`/`cam_isp::blocks` internals, and it pre-positions these types for
  the Phase-2 move into `cam-types` that `contracts.rs` exists to enable.
- **Mirrors the precedent:** cam-mnn landed its contracts-seam work ahead of the engine move; this is
  the DV analogue.

**Not** the first PR (and why): moving `direct_vulkan_sys.rs` alone is **not** cycle-free (§2.1) — the
engine would import FFI types across the crate boundary mid-branch. Any "FFI-first" staging recreates
the cam-mnn X4 trap. The atomic move (§3.1 C1) is the smallest *complete* slice; PR-1 is the smallest
*useful* slice that precedes it.

---

## 6. Follow-ups (expected: the cam-mnn C1 landing generated ~10; DV will too)

Recorded here for the parent to fold into `docs/overview/ROADMAP.md` (parent-owned, §11 — this subagent
does not edit it). Each carries its dependency info per the "tasks carry their dependencies" rule.

1. **Gate this move on `dv-blocks` landing.** *Deps:* `agent-dv-blocks` (`210185f4` + fix `9b618287`)
   must be an ancestor of `origin/master` before branching (§4 R1). *Unblocks:* the whole move.
2. **Close the `direct_vulkan`/`cam-vulkan` CI gate gap** (§3.4) — add `cam-vulkan` to the clippy/test/
   clean-rebuild loops with `libvulkan-dev` pinned; this is the `ROADMAP.md:9` gate-gap follow-up, now
   actionable. *Deps:* this move's C3. *Unblocks:* regression safety for future DV changes.
3. **`cam-isp-cpp` shared build-support crate** — the `setup_cc_for_android`/`abi_dir`/NDK-helper
   duplication between `cam-isp/build.rs` and `cam-vulkan/build.rs` (and `cam-mnn/build.rs`) is the
   third copy; extract once. *Deps:* this move landing (it creates the second/third copy). Same proposal
   as cam-mnn follow-up #5.
4. **Phase-2 contracts move into `cam-types`** — `BlockKind`/`StageTuning`/`ColorSpace` (PR-1) join the
   `contracts.rs` seam slated to move into `cam-types` (`contracts.rs:11-13`). *Deps:* PR-1 + the
   `BURN_CAM_ISP_DECOUPLING.md` Phase-2 plan.
5. **Capability-trait alternative to the anw downcast (R2)** — if the concrete-type link ever becomes
   burdensome, promote `supports_dma_buf()`/`supports_ahb_import()` to a capability trait on `IspEngine`
   so anw need not link `cam-vulkan`'s rlib. *Deps:* this move; only if R2 bites.
6. **Doc-sync sweep** (~30 `docs/isp/*` + 6 architecture docs + AGENTS.md §2/§3/§8) re-pointing the DV
   engine's home to `cam-vulkan`. *Deps:* this move's C3. Cam-mnn C4 precedent (`9949c8d9`).
7. **Device validation of the moved engine** — rebuild the APK (`build-apk.sh`), confirm
   `libcam_vulkan.so` loads and `direct_vulkan_a/b` register via the shim, run the parity integration
   tests on-device (`--ignored`). *Deps:* this move landing; user-owned (§1.7). Regression check, not new
   behavior (the dlopen boundary is unchanged).
8. **Verify the no-MNN `--workspace --doc` C++ link posture (R6)** and pin `libvulkan-dev` accordingly.
   *Deps:* C3.
9. **`cc` build-dep audit in cam-isp (R7)** — keep or remove after the span leaves. *Deps:* C1.
10. **Stale C++ comment** `direct_vulkan.cpp:111` ("mirrored by DirectVulkanFlags in
    direct_vulkan_sys.rs" — that type no longer exists; pre-existing, carried from `dv-blocks`
    follow-up #3). *Deps:* none; fix in passing during C1.

---

## 7. Headline summary

- **Inventory:** 2493 lines of Rust (3 files, 31 unit tests) + 3412 lines of C++ + 2426 lines of GLSL +
  ~1.3 MB of committed SPIR-V/`.inc` artifacts leave `cam-isp`; `cam-vulkan` grows from an 87-line
  packaging shell to the engine's true home. 13 external touchpoint classes (T1-T13); `cam-ipa` /
  `cam-binder` / `cli` are clean.
- **Dependency-direction verdict:** **cycle-free** (Strategy A leaf extraction; `cam-vulkan → cam-isp`
  only), **but the engine↔FFI cut is atomic** — the engine consumes its FFI types directly
  (`direct_vulkan.rs:16`, `direct_vulkan_plan.rs:26-30`), so "FFI-first, engine stays" recreates the
  cam-mnn cycle. One branch, small commits, tip = first green state.
- **Seam:** the engine's core imports are already contract-covered; the only widening is
  `BlockKind`/`StageTuning`/`ColorSpace` (needed by the plan classifier) — recommended as the small
  first PR.
- **Recommended first PR:** the `contracts.rs` seam widening (three re-exports, green by construction).
- **Hard gate:** `dv-blocks` must land first (R1) — it edits exactly the files this move relocates.