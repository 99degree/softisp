# 2026-12-24 — cam-ipa + legacy C ABI extraction design (C4)

**Status:** design study (read-only audit; no code changed, no `cargo build/check/test/clippy` run).
**Authoring session:** subagent, worktree `todo-c4-design` / branch `agent-c4-design`, based on `30198c6d`.
**Committed as:** `docs(architecture): cam-ipa + legacy C ABI extraction design (C4)`.
**Predecessors:**
- [`20261224-core-rlib-inventory.md`](20261224-core-rlib-inventory.md) §3, §7 row C4 (the cut this design executes) and §9 follow-up 4 ("decide compat-library vs deletion" — the question this document answers with evidence).
- [`20261224-engine-owned-chain-design.md`](20261224-engine-owned-chain-design.md) §4 S0 (C5's hard prerequisite: "C3 + C4 land first"; §6 R3: C4 takes `EngineManager` (P3) out of anw).
- ROADMAP C3 entry (`ca59840e`, review LAND-WITH-FIXES): C4 owns the dormant-ABI consumers the review surfaced (`jni` `nativeInit`, `libcamera-ipa` `ipa_create`, anw `softisp_anw_init`).

## 0. Stale premises corrected up front

1. **"The shim dlsyms only `cancel_pipeline`/`debug_command`" is verified, but the full list is three symbols.** The shim dlsyms `android_main` (Rust ABI, the hot-load entry, `android-shim-app/src/lib.rs:916`), `softisp_anw_cancel_pipeline` (twice — the `cancel` intent :1148 and the `stop` intent :1239) and `softisp_anw_debug_command` (the `capture`/`dump` intent :1175). Nothing else. Every dlsym is fail-soft: a missing symbol logs "not found" and the intent is skipped, never a crash.
2. **"`softisp_anw_init/start/stop/process_and_present` are the only cam-ipa exports" is incomplete.** anw exports **eight** `#[no_mangle] extern "C"` symbols (§1). Two of the other four (`softisp_anw_present`) touch cam-ipa only through a gate check; two (`softisp_anw_cancel_pipeline`, `softisp_anw_debug_command`) plus the `cancelled` probe are cam-ipa-free and are the live shim control surface.
3. **"cam-ipa forces the rectifier feature into the core" is true, but anw also declares it itself.** `anw/Cargo.toml:11` sets `cam-isp = { features = ["rectifier"] }` **and** `cam-ipa/Cargo.toml:9` forces the same feature. Removing cam-ipa alone is not sufficient — C4 must drop both declarations (feature unification would keep rectifier in via anw's own line otherwise).
4. **The rectifier feature does not pull tract into the core.** The present-layer measurement found tract at **0 symbols** in the core: the feature gates the *controller wrapper* (`cam-isp/src/control/neural.rs`, 32 `cfg` sites incl. `controller_api.rs`'s rectifier arm) and the mock-ONNX-model generator (`rectifier_model.rs`), both pure Rust. The neural *inference* runs in `libcam_rectifier.so`. So C4's payload is cam-ipa + the neural wrapper + the model generator — no engine stack.
5. **The dormant C ABI is not merely unused — post-C3 it is nonfunctional.** C3 (`ca59840e`) removed the implicit CPU-engine registration from `cam_isp::init()`; cam-ipa's `EngineManager::new` now errors on a registry miss (`engine_manager.rs:37-43`). Pre-C3 the dormant exports would have "worked" (an implicit CPU context); post-C3 `softisp_anw_init` returns -1, `jni`'s `nativeInit` returns 0, `libcamera-ipa`'s `ipa_create` returns null — unless an engine happens to be registered first. C3's review surfaced exactly this ("dormant-ABI consumers … where they previously got a CPU context") and assigned the consumers to C4. Keeping the exports today preserves a trap, not a capability.
6. **The production path never went through the C ABI.** `anw/src/app/activity.rs:108` (`android_main`, Rust ABI) drives capture → ISP → present through `pipeline_runner`; no anw module calls any `softisp_anw_*` function (grep: zero non-test call sites). The C ABI is reachable only from outside the `.so` — and the only in-repo outside consumer (the shim) does not call any cam-ipa-backed symbol.

## 1. The legacy C ABI inventory

### 1.1 anw's eight exports (`anw/src/lib.rs` unless noted)

| # | Symbol | cam-ipa reach | In-repo callers | Classification |
|---|---|---|---|---|
| 1 | `softisp_anw_init(window)` :71 | **full** — builds `IpaConfig{1920×1080, BGRA, FUSED}` (neural_enabled=false, the default) → `IpaContext::new` → `ANW_CTX` | none | **dormant** |
| 2 | `softisp_anw_start()` :96 | **full** — `IpaContext::start()` | none | **dormant** |
| 3 | `softisp_anw_stop()` :111 | **full** — drops the `IpaContext` box | none (`docs/isp/20261126-p2d-cancellation.md:21` states it is unrelated to the live pipeline) | **dormant** |
| 4 | `softisp_anw_cancel_pipeline()` :126 | **none** — `PIPELINE_HANDLE` only | shim dlsym ×2; anw unit tests (`pipeline_runner/mod.rs:761-767`) | **actively used** |
| 5 | `softisp_anw_pipeline_cancelled()` :135 | **none** — `PIPELINE_HANDLE` only | anw unit tests only | dormant-internal (kept with #4 — the introspection half of the cancel contract) |
| 6 | `softisp_anw_debug_command(cmd)` :150 | **none** — `debug_capture::arm` (app-support) | shim dlsym ×1 (`capture`/`dump` intent) | **actively used** |
| 7 | `softisp_anw_present(window, src, w, h)` :172 | **gate only** — requires `ANW_CTX` to hold `Some(_)`, then presents `src` bytes via `WindowTarget`; runs no IPA | none | **dormant** (and nonfunctional without #1) |
| 8 | `softisp_anw_process_and_present(window, input, w, h)` :221 | **full** — `queue_request`/`compute_params`/`process_stats`/`process_frame` + present | none | **dormant** |

Not part of the cut: `android_main` (`app/activity.rs:108`, `#[unsafe(no_mangle)]`, **Rust** ABI) — the production NativeActivity entry, dlsymed by the shim. It is cam-ipa-free and stays.

### 1.2 Consumers of cam-ipa outside anw (each links cam-ipa *directly*, never through `libsoftisp.so`)

| Crate | Symbols | State | C4 impact |
|---|---|---|---|
| `cli` (`cam-ipa-sk`) | `ipa_sk_main`, `my_entry` (polyglot ELF) + 4 runtime `IpaContext::new` sites (`cli/src/lib.rs:788,930,1059,1191`) | **alive** (CI-gated tool; post-C3 `register_cli_engines()` at :564 registers the CPU engine) | none — unaffected by removing cam-ipa from anw |
| `jni` (`softisp-jni`) | `Java_com_softisp_ipa_IpaSession_nativeInit/nativeStart/nativeStop` | **dormant twice over**: no Java `IpaSession` class exists in-repo (it appears only as a proposal in `docs/ipa/MULTI_FRONTEND_IPA_ARCHITECTURE.md:211`), and the crate is Android-target-only (host build is a stub), absent from CI | none — links cam-ipa itself |
| `libcamera-ipa` | `ipa_create` + the `IPASoftIspVTable` (9 fn-pointers) | **dormant** — the libcamera plugin is not built/deployed by any in-repo path (CI touches it only in the with-MNN doc-test run) | none — links cam-ipa itself |

**Conclusion of the inventory:** the shim — the only code that consumes `libsoftisp.so`'s C ABI — needs exactly `android_main`, `softisp_anw_cancel_pipeline`, `softisp_anw_debug_command`. All three are cam-ipa-free. Every cam-ipa-touching export has **zero** in-repo callers, and the two crates that still use cam-ipa (`cli` today; `jni`/`libcamera-ipa` dormant) never route through the core.

## 2. What anw statically links from cam-ipa today

- `anw/Cargo.toml:10`: `cam-ipa = { path = "../cam-rust/cam-ipa" }`.
- Non-test uses (all inside the legacy exports): `lib.rs:13` `use cam_ipa::{IpaConfig, IpaContext, IpaFormat, MemBuffer}` (consumed by #1, #2, #3, #8) and `lib.rs:256` `cam_ipa::ControlList::new()` (consumed by #8 only). #7 uses cam-ipa solely as the `Some(AnwIpACtx(_))` gate.
- Test-only use: `pipeline_runner/mod.rs:440` `use cam_ipa::{BufferManager, ZeroPolicy}` (one scratch-buffer test at :596-598).
- Transitive feature pull: cam-ipa depends on `cam-isp` with `features = ["rectifier"]` (`cam-ipa/Cargo.toml:9`), anw declares the same feature itself (`anw/Cargo.toml:11`). With cam-ipa in the graph, feature unification puts the rectifier code in the core **even if anw dropped its own declaration** — both lines must go.
- What rectifier compiles into the core: the `NeuralController` tract-ONNX arm (`control/neural.rs`), `controller_api.rs`'s rectifier branch, `rectifier_model.rs` (mock-model generator). anw uses **no** rectifier-gated item itself (inventory §6), and anw's own `softisp_anw_init` hardcodes the default `neural_enabled: false`, so the neural branch is compile-time pull only, never a runtime path through anw.
- Size: cam-ipa is 1,881 lines / 57,214 B of source; the present-layer study measured **58,804 B of `cam_ipa` symbols** in the stripped core. With `control/neural` (≈21 KiB) and `rectifier_model` (≈7 KiB) the inventory's C4 payload is ≈84 KiB of source — the third-largest cut after chain construction (C5) and the CPU cluster (C3, landed).

## 3. Options

### (a) KEEP — the C ABI as a compat surface

- **(a1) Status quo.** Cost: the ≈84 KiB payload + the rectifier feature stay in every future core build; the exports remain nonfunctional post-C3 (§0.5); the inventory's C4 win is abandoned. Preserves: nothing measurable — no in-repo caller exists.
- **(a2) Move the legacy ABI + cam-ipa behind it into a separate compat `.so`** (e.g. a `softisp-anw-compat` cdylib holding `softisp_anw_init/start/stop/process_and_present` + `IpaContext`). Cost: a new crate (needs the AGENTS §4 no-new-crates discussion); the symbols leave `libsoftisp.so`, so an external caller's `-lsoftisp` link or dlsym-on-the-core breaks anyway — the compat promise shrinks to "re-link against a different library". The dead path keeps consuming maintenance, and its C3-style registry assumptions (an engine must be registered before `init`) keep drifting.
- **(a3) Keep the exports but re-implement them over `pipeline_runner`.** Rejected: writing a new implementation for an API with zero callers is the §1.2 anti-pattern (work masquerading as compat). The live frame path already exists; the C ABI's shape (synchronous one-call process+present, own `IpaContext`) does not match the worker/AHB architecture that replaced it.

**What keeping preserves:** only the `ANW_SPLIT_PLAN.md:33-34` intent ("Keep the existing C ABI … for callers that hand in raw frames") — written before the `pipeline_runner` rewrite, never exercised in-repo (§0.6).

### (b) DELETE — remove the dormant exports and stop anw linking cam-ipa

Delete from `anw/src/lib.rs`: the `ANW_CTX` static + `AnwIpACtx` wrapper (:42-49) and exports #1, #2, #3, #7, #8 (everything that touches cam-ipa; #7 must go with #1 — its gate can never pass again). Keep #4, #5, #6 verbatim (cam-ipa-free, shim-tested).

Cargo changes: drop `cam-ipa` from `anw/Cargo.toml`; drop `features = ["rectifier"]` from the `cam-isp` dependency. Test-only `BufferManager`/`ZeroPolicy` use (`pipeline_runner/mod.rs:440`) continues to compile via a `[dev-dependencies] cam-ipa` entry — tests do not ship in `libsoftisp.so`, so the core payload is unaffected (alternative: re-point the one allocation test to a cam-engine-common/cam-types helper if one exists; the dev-dep is the low-churn path and keeps the crate honest about why it still builds cam-ipa at all).

**What breaks:** nothing in-repo (verified: shim dlsym list §1.1; zero internal callers §0.6; `cli`/`jni`/`libcamera-ipa` link cam-ipa directly). Hypothetically, an out-of-repo C caller of the five deleted symbols fails at dlsym/link time — loudly (null symbol / undefined symbol), not silently; and post-C3 those callers were already getting failure returns (§0.5), so no working integration exists to break. cam-ipa the crate stays in the workspace serving its real frontends; nothing is deleted from it.

### (c) MIDDLE PATH

- **(c1) Feature-gate the legacy ABI in anw** (`legacy-c-abi = ["dep:cam-ipa", "cam-isp/rectifier"]`, default off). The default APK build gets the full C4 win; the code survives for a hypothetical external caller. Cost: an off-by-default feature rots — the repo's own precedent is cam-isp's `cabi` feature, recorded in the ROADMAP as "never been compile-checked in CI (pre-existing gap)". Every anw gate would need a `--features legacy-c-abi` leg to keep the code compiling (a deliberate CI change per AGENTS §3), for zero in-repo value.
- **(c2) Move the five exports to a compat crate** — same as (a2) with the crate split reversed; identical new-crate + changed-link-target objections.

## 4. Recommendation: (b) delete

Reasoning, tied to the evidence:

1. **The entry points are truly dead, not "unused but functional".** Zero callers in-repo (§1.1), and post-C3 a call would fail at the registry anyway (§0.5). There is no working integration anywhere — in or out of the repo, as far as the tree can show — to preserve.
2. **The shim, the only real ABI consumer, needs none of what C4 deletes** (§0.1): `cancel_pipeline`, `debug_command`, `android_main` are all cam-ipa-free and all stay. The shim's fail-soft dlsym posture means even a mistake here degrades to a logged warning, not a crash.
3. **The compat intent is pre-rewrite history.** `ANW_SPLIT_PLAN.md` predates `pipeline_runner`; the production frame path has never routed through the C ABI (§0.6). Compat code for an API the product abandoned is a liability, and the two middle paths either rot behind an unchecked feature (c1, the `cabi` precedent) or change the link target anyway (a2/c2).
4. **Deletion is the honest version of the C3 finding.** C3's review already converted the dormant exports' silent success into loud failure; C4 finishing the job (removing the dead code + its feature pull) is the same direction, not a reversal.
5. **It is the cheapest option that delivers the inventory's full C4 win:** ≈84 KiB of source out of the core's link graph, the rectifier feature off for the anw build, and `cam_ipa` symbols (58,804 B measured baseline) gone from the next `llvm-nm` run.
6. **It is reversible** — the exports are one `git revert` away — while a compat crate or feature is a permanent second surface to maintain.

## 5. What C5 needs from C4 (the hard-prerequisite contract)

C5's S0 lists "C3 + C4 land first". Concretely, C4 must deliver:

1. **cam-ipa absent from anw's build graph.** `cargo tree -p softisp-anw` shows no `cam-ipa` node (the dev-dependency for the one test is acceptable — it is not in the cdylib link). The core `.so` must no longer define `cam_ipa::*`, `NeuralController`, or `rectifier_model` symbols.
2. **`cam-isp/rectifier` off for the anw build** — both `anw/Cargo.toml:11` and the cam-ipa-forced copy gone. C5's chain work then touches `engine.rs`/`init()` without the rectifier feature riding along ("so its gate is not entangled with the CPU/rectifier features", inventory §7).
3. **The shim dlsym surface unchanged**: `android_main`, `softisp_anw_cancel_pipeline`, `softisp_anw_debug_command` still exported with their current signatures. This is C5's deployment invariant too (the shim is ABI-free and fail-soft, but the stop/capture control intents must keep working through the C5 rebuild cycle).
4. **C5 caller P3 leaves the core.** C5's caller table has `cam-ipa EngineManager::build` as P3; with C4, cam-ipa is out of `libsoftisp.so`, so C5's S4 core-switch measurement no longer depends on cam-ipa at all, and cam-ipa's own `ChainRequest` migration (C5 §3.2) becomes a standalone crate change schedulable at any time — not a module inside a departing dependency.
5. **The anw build-caller surface shrinks to P1.** After C4, anw's only `IspEngine::build` callers are `app/preview.rs` (A/B) + the bench test + the `TrackedEngine` mock — exactly the set C5's S4 migrates. No cam-ipa entanglement remains on the anw side.
6. **A clean `llvm-nm` before/after for the C5 measurement**: the inventory's §8 recipe with `cam_ipa` 58,804 B → 0 confirms C4 landed before C5's S4 baseline is taken, so the 765,440 B `cam_isp` delta C5 claims is not polluted by the C4 cut.

## 6. Risks

| # | Risk | Assessment / mitigation |
|---|---|---|
| R1 | An out-of-repo C caller of the five deleted symbols. | Unverifiable from the tree, but: no such caller can be working today (post-C3 failure returns, §0.5); removal fails loud (dlsym null / link error), never corrupts; the shim is fail-soft. Cost of being wrong: one revert. |
| R2 | Doc staleness. | `docs/ipa/ANW_SPLIT_PLAN.md:11,33-34` (keep-the-C-ABI intent), `docs/isp/20261126-p2d-cancellation.md:21` (`softisp_anw_stop` description), `docs/build/20261125-anw-presentation-module.md:48` (`softisp_anw_present`), `cam-rust/cam-ipa/src/lib.rs:7` (lists anw as a frontend), and the `context.rs:245` "frozen cross-frontend IPA API" comment. C4's doc-sync step updates them (the MNN-extraction C4 precedent). |
| R3 | The one test-only cam-ipa use in anw. | Dev-dependency keeps it compiling with zero core payload (§3b); or re-point the allocation test if a shared helper exists. The compile gate catches either. |
| R4 | Silent rectifier regression later. | A future dependency re-enabling `cam-isp/rectifier` would quietly restore the payload. Gate: assert `cargo tree -e features -p softisp-anw` contains no `cam-ipa`/`rectifier`; the device `llvm-nm` after/before check is the acceptance. |
| R5 | CI coverage of the change. | CI already loops `cam-ipa` and `cam-ipa-sk` (clippy/tests) and excludes anw from the no-MNN doc-test run; after C4, anw's clippy (`-p softisp-anw --all-features --no-deps`) and lib tests must still pass **without** the rectifier feature — that combo is exercised by the existing loops, no new CI leg needed beyond what C5 already plans. |

## 7. ROADMAP follow-ups (for the parent to record — this subagent does not edit ROADMAP)

1. **C4 execution** per this design (§3b delete-list, §5 keep-list, dev-dep, doc-sync, gate: fmt, anw clippy `-D warnings`, anw lib tests, cam-ipa tests, `cargo tree` assertion, device rebuild + smoke user-owned). *Dependencies:* C3 landed (done, `ca59840e`). *Unblocks:* C5 (hard prerequisite) and the inventory's ≈84 KiB core cut.
2. **cam-ipa's own `ChainRequest` migration** (C5 §3.2 P3) — standalone after C4; schedule with C5 or after, no core impact. *Dependencies:* C4 landed; C5's descriptor type existing.
3. **`jni` crate disposition** — its Java peer (`IpaSession`) does not exist in-repo; `nativeInit/nativeStart/nativeStop` are dead code that C3 made fail-loud. Keep/delete/complete is a separate owner decision; C4 does not need to touch it. *Dependencies:* none. (Same question for `libcamera-ipa`, the libcamera plugin.)
4. **Doc-sync list** (R2): `ANW_SPLIT_PLAN.md`, `20261126-p2d-cancellation.md`, `20261125-anw-presentation-module.md`, `cam-ipa/src/lib.rs` header + `context.rs:245` comment. *Dependencies:* C4 execution.
5. **Device `llvm-nm` after C4** (`cam_ipa` 58,804 B → 0) — the before/after acceptance for this cut, and the clean baseline C5's S4 measurement needs. *Dependencies:* C4 landed + a device deployment (user-owned).
6. **`cargo tree` feature assertion** as a standing gate (R4) — a deliberate `ci:`/gate change if the parent wants it enforced beyond the C4 branch. *Dependencies:* C4 execution.

## 8. Headline summary (report-back)

- **Entry-point classification:** of anw's eight C ABI exports, three are actively used by the shim (`android_main` — Rust ABI, out of scope — plus `softisp_anw_cancel_pipeline` and `softisp_anw_debug_command`), and five are dormant with zero in-repo callers (`init`, `start`, `stop`, `present`, `process_and_present`); `pipeline_cancelled` is dormant-internal (tests only, cam-ipa-free, kept). The dormant-outside-anw cam-ipa consumers (`jni`, `libcamera-ipa`) and the alive one (`cli`) all link cam-ipa directly and are untouched by removing it from anw.
- **Recommendation: delete (option b).** Remove the five cam-ipa-backed exports + `ANW_CTX` from anw; keep the cam-ipa-free control surface verbatim; drop cam-ipa and the rectifier feature from anw's Cargo (both declarations); keep cam-ipa in the workspace for `cli`/`jni`/`libcamera-ipa`; one anw test moves to a dev-dependency. Rejected: status quo (payload + nonfunctional trap), compat crate (new crate + changed link target), feature gate (the `cabi` rot precedent).
- **C5's contract from C4:** no `cam-ipa` in anw's cdylib graph, rectifier off for anw, the three shim dlsym symbols unchanged, caller P3 out of the core, anw's build-caller surface reduced to P1, and a clean `cam_ipa → 0` symbol baseline for the C5 `llvm-nm` measurement.
