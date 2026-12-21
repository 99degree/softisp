# Engine Probe Cost — Design Study (2026-12-21)

> **Status:** design study, docs-only. No code changed. Recommendation in §6;
> the main agent lands (AGENTS.md §1.10). Companion to the single-engine
> activation audit finding **N1** (`docs/overview/ROADMAP.md:3224`) and the
> ~31 s cold-start attribution task (`ROADMAP.md:3222`).

## 0. Question

The 2026-12-20 single-engine audit found **N1**: `engine_names_with`
(`cam-rust/cam-isp/src/engine.rs:778-787`) instantiates **every** registered
factory to read `capabilities()` and drops the temp instances. Its sole
production caller is `candidate_names` (`anw/src/engine_loader.rs:240-260`),
invoked once per `Preview::new` (`anw/src/app/preview.rs:261`) — app start and
every window rebuild. The audit flagged the repeated probe as a cold-start /
rebuild-window cost suspect against the ~31 s attribution task.

This study: (1) verifies what the probe actually constructs and costs, (2)
analyzes four ways to make the probe instantiation-free, (3) recommends one
with migration steps, ROADMAP touchpoints and a verification plan.

## 1. Verified current behavior

### 1.1 The probe mechanism

`engine_names_with` (`cam-isp/src/engine.rs:778-787`) locks the global
registry mutex (`:679-680`, `LazyLock<Mutex<EngineRegistry>>`), then filters
`registry.all()` with `(factory.create_fn)().capabilities().satisfies(caps)`
(`:784`) — **constructing one instance per factory, reading a trait method
off it, and dropping it**. There is no short-circuit: the filter must consult
every factory's capabilities. The mutex is held across the whole probe,
including every constructor's work (a latent serialization point; §2 options
shrink it to O(1) or a cache hit).

The doc comment at `engine.rs:772-777` states the design rationale:
capability is "a trait method, not registry data, because a factory registered
across the shared-library ABI carries only a name, a priority and a
constructor". Option (a) in §2 changes exactly that premise.

Contrast with the **selection** paths, which are *not* wasteful:

- `select_engine_with` (`engine.rs:803-818`) instantiates in priority order
  but **short-circuits** at the first engine satisfying `caps` with
  `engine.priority() > 0`, and the instance it returns is the engine the
  caller uses — productive instantiation, at most a few temps before the
  match. In production "auto" it stops at the first image engine.
- `select_engine_by_name` (`engine.rs:828-849`) instantiates exactly one.
- The probe is the **only** path that instantiates all factories and discards
  every instance.

Note for any future refactor: `select_engine_with`'s `engine.priority() > 0`
gate reads the **instance** priority, which deliberately differs from the
factory priority for direct Vulkan (instance returns `0` —
`cam-vulkan/src/engine.rs:159-163` — while the factories register at
98/97, `cam-vulkan/src/ffi.rs:47-48`). The gate is an opt-in filter, not
registry metadata; it must not be folded into a registration-time descriptor
without an explicit opt-in flag. It is out of scope here: the probe never
reads priority.

### 1.2 Callers and the rebuild path

`engine_names_with` has exactly one production caller (repo grep):
`candidate_names` (`anw/src/engine_loader.rs:243-248`), which filters by
`EngineCapabilities::image()` — so the rectifier (stats-only) is excluded by
capability, and test-only engines (`cpu`, `direct_vulkan*`,
`engine_loader.rs:224-227`) are excluded by name unless explicitly requested.
`candidate_names` has exactly one caller: `Preview::new`
(`anw/src/app/preview.rs:261`).

`Preview::new` runs when `preview.is_none()` and the window reports non-zero
geometry (`anw/src/app/activity.rs:245-270`). `preview` is dropped only on:

- **`TerminateWindow`** (`activity.rs:122-145`) — the app is switched away
  from or minimized. **Automatic, no user gesture required.** The preview is
  cancelled and dropped; the next `InitWindow` rebuilds it.
- External pipeline cancellation (`activity.rs:200-218`).

`WindowResized` / `ConfigChanged` (`activity.rs:109-121`) re-take the window
and recreate the `WindowTarget` (`:271-335`) but **keep the Preview** — no
re-probe on a resize that does not terminate the window first.

**Frequency:** one probe per app launch plus one per background→foreground
cycle (and per activity recreation). Each such cycle also rebuilds both
ping-pong engines (`build_engines` ×2, `preview.rs:69-243` — graph compile,
the dominant cost); the probe is pure additive waste on top. The probe cost
is therefore **multiplicative over the app's lifetime**: every foreground
after the first pays it again, and nothing about it is reused.

### 1.3 What the probe actually constructs

Production registration (shim build) yields **10 factories**. `cam_isp::init()`
statically registers `CPU` only (`cam-isp/src/lib.rs:142-168`, `lib.rs:160`);
`direct_vulkan` registers via `cam-vulkan` (`cam-vulkan/src/lib.rs:26-28` static,
`cam-vulkan/src/ffi.rs:34-50` dlopen via `engine_loader::register()`);
`cam_mnn::register()` registers MNN statically
when the `mnn` feature is on (`activity.rs:40-41`); then the six staged engine
libs register, **replacing same-name entries** (`engine.rs:706-712`). The
device registration log confirms all of them present on device: burn_wgpu /
burn_cpu 120 > tract 110 > mnn_vulkan_a/b 99 > direct_vulkan 98/97 > CPU 70
(`docs/isp/20261219-engine-profile-matrix.md:23`,
`docs/isp/20261220-engine-switch-readiness.md:57`).

| name | pri | lib / entry | factory fn | ctor cost |
|---|---|---|---|---|
| `burn_wgpu` | 120 | `libcam_burn.so` / `softisp_burn_register` (`cam-burn/src/ffi.rs:41-72`) | `create_wgpu` (`ffi.rs:21-23`) | **cheap** — `BurnEngine::new` is field init (`cam-burn/src/engine.rs:290-313`); wgpu setup is lazy behind `WGPU_SETUP: OnceLock` (`engine.rs:280-287`) |
| `burn_cpu` | 120 | same | `create_cpu` (`ffi.rs:30-32`) | **cheap** (same ctor) |
| `tract` | 110 | `libcam_tract.so` / `softisp_tract_register` (`cam-tract/src/ffi.rs:31-43`) | `create_tract` (`ffi.rs:20-22`) | **cheap** — `TractEngine::new` field init, `runtime: None` (`cam-tract/src/engine.rs:294-305`) |
| `rectifier` | 100 | `libcam_rectifier.so` / `softisp_rectifier_register` (`cam-rectifier/src/lib.rs:256-290`) | `create_default_engine` (`cam-rectifier/src/engine.rs:316-318`) | **HEAVY — eager ONNX load through tract** (§1.4) |
| `mnn_vulkan_a` | 99 | `libcam_mnn.so` / `softisp_mnn_register` (`cam-mnn/src/ffi.rs:30-52`) | `create_mnn` (`ffi.rs:19-21`) | **cheap** — `MnnEngine::new` → `with_pool_size` (`cam-mnn/src/engine/mod.rs:269-271`), `pool: None`, sessions lazy. (`ensure_mnn_vulkan_registered` runs at *registration*, `ffi.rs:44`, not at create.) |
| `mnn_vulkan_b` | 99 | same | `create_mnn` | **cheap** (same ctor) |
| `rectifier_unloaded` | 90 | `libcam_rectifier.so` | `create_unloaded_engine` (`engine.rs:325-327`) | **cheap** — `RectifierEngine::new`, no model (`engine.rs:79-85`) |
| `direct_vulkan_a` | 98 | `libcam_vulkan.so` / `softisp_vulkan_register` (`cam-vulkan/src/ffi.rs:34-50`) | `create_vulkan_a` (`ffi.rs:19-21`) | **HEAVY — full Vulkan context + driver probe** (§1.5) |
| `direct_vulkan_b` | 97 | same | `create_vulkan_b` (`ffi.rs:23-25`) | **HEAVY** (same ctor) |
| `CPU` | 70 | `libcam_cpu.so` / `softisp_cpu_register` (`cam-cpu/src/ffi.rs:34-46`) | `create_cpu` (`ffi.rs:23-25`) | **cheap** |

Every ctor also builds an `IspController::new()` — pure field init
(`cam-isp/src/control/isp.rs:173-224`), negligible.

So the probe's real work is **three heavy constructions per call**: one ONNX
model load (rectifier) and two Vulkan context create+destroy pairs
(direct_vulkan a/b). The other seven are field inits.

### 1.4 The rectifier's ONNX-through-tract load is EAGER (audit claim verified)

The audit recorded "constructing `RectifierEngine` with its embedded ONNX
model loaded through tract (`cam-rectifier/src/lib.rs:100-124`)". Verified —
it is **not lazy**:

1. `create_default_engine` → `RectifierEngine::with_default_model`
   (`cam-rectifier/src/engine.rs:316-318`, `:91-99`).
2. `with_default_model` calls `load_default_model()` **at construction**
   (`engine.rs:92`) and stores the result in `state.inference` (`:96`),
   setting `loaded` accordingly (`:93`, `:97`).
3. `load_default_model` (`cam-rectifier/src/lib.rs:100-124`) tries the
   candidate filesystem paths (`:53-78`, baked from `CARGO_MANIFEST_DIR` at
   build time), then the embedded bytes (`include_bytes!`, `:83-92`).
4. Either path ends in `OptimizedInference::new`
   (`isp-rectifier/src/inference.rs:93-98`) → `TractInference::new`
   (`inference.rs:14-20`): `model_for_path` + `into_optimized` +
   `into_runnable` — full ONNX parse, optimization and plan compilation,
   synchronously, inside the constructor.

On this device the engine libs are built on-device (Termux), so the candidate
path `/…/softisp/isp-rectifier/models/fusedispcontroller_light_int8.onnx`
exists at probe time (513 KB int8/fp32 files, verified on disk; the model is
a 267→20 MLP, `isp-rectifier/MODEL_SPECIFICATION.md:53`). If the candidate
paths are missing, the embedded-bytes fallback round-trips through a unique
temp file (`load_bytes`, `lib.rs:142-163`: write → load → unlink). Either
way the probe pays a complete tract model load, then drops the plan.

`rectifier_unloaded` (priority 90) is cheap but is **also** instantiated by
the probe (`create_unloaded_engine` → `RectifierEngine::new`,
`engine.rs:325-327`, `:79-85`).

Side note (pre-existing, not a probe-cost issue): `contained_engine`
(`engine.rs:295-307`) converts a factory panic into a null `EngineBox`, which
the host would reassemble into a null-backed trait object
(`engine_loader.rs:126-134`). Today `load_default_model` never panics (load
failures log and return `None`, `lib.rs:122-123`, `:130-134`), so the path is
dormant; noted so a future change to the factory keeps it in view.

### 1.5 The direct Vulkan contexts are also heavy

`DirectVulkanEngine::new` (`cam-vulkan/src/engine.rs:61-75`) eagerly calls
`DirectVulkanContext::new().ok()` (`:66`), which (`cam-vulkan/src/sys.rs:420-456`):

- `dv_context_create()` — a C++ FFI call creating a Vulkan instance + device
  (`direct_vulkan_sys.rs:11`, `:421`);
- allocates a stand-in AHB and runs a **guarded driver probe** of
  `vkGetAndroidHardwareBufferPropertiesANDROID` (`cam-vulkan/src/sys.rs:438-446`);
- builds the `dv_profile_summary` string (`cam-vulkan/src/sys.rs:447-454`).

The dropped temp engines destroy both contexts on drop
(`cam-vulkan/src/sys.rs:747-754`, `dv_context_destroy`). So each probe creates
**and destroys two Vulkan contexts**. No measurement of this exists in the
repo (UNVERIFIED, §8); on Adreno, instance+device creation is commonly
tens of ms.

### 1.6 Capabilities are static per type for EVERY engine

The descriptor move's key premise, verified by grep across `cam-rust/`
(only five `fn capabilities` impls exist, plus one unrelated
`BackendCapabilities` in cam-ipa):

- **Trait default**: `IspEngine::capabilities` returns
  `EngineCapabilities::default()` = `image()` (`engine.rs:471-473`,
  `:420-426`, `:436-440`).
- **cam-burn, cam-tract, cam-mnn, cam-cpu, cam-vulkan (direct Vulkan)**:
  **no override** — grep for `capabilities` in each crate's `src/` returns
  nothing. All report the default `image()` caps.
- **cam-rectifier**: the only override (`cam-rectifier/src/engine.rs:169-175`)
  — a **constant** `{ processes_frames: false, extracts_stats: true,
  applies_coefficients: true }`. It reads no instance state. (The test mock
  `MockStatsEngine` at `cam-isp/src/control/neural.rs:425-431` mirrors it;
  the `CapabilityProbe` test engine at `engine.rs:1027-1029` is instance-
  dependent but is test-only.)

`EngineCapabilities` is a 3-bool struct, `Copy`, no interior state
(`engine.rs:407-415`). **The descriptor move is therefore mechanical**: every
engine's capability value is knowable without an instance.

(The one-engine guarantee is independent of this: probe instances are never
`build()`-ed or `process()`-ed — audit-assured, `ROADMAP.md:30-39`. §2 checks
each option against it.)

## 2. Options

### (a) Capability descriptors at registration time

**Shape.** The host-side `EngineFactory` (`engine.rs:384-388`:
`name`/`priority`/`create_fn`) gains a `capabilities: EngineCapabilities`
field, stored by `register_engine` (`:730-743`). `engine_names_with`
(`:778-787`) filters on the stored field — zero instantiation. The
`EngineFactory` `Debug` impl (`:390-397`) may include it (optional).

**FFI implications.** The registration callback is
`RegisterEngine = RegisterPlugin<EngineBox> =
unsafe extern "C" fn(name, priority, factory)` (`cam-types/src/dynamic.rs:103-121`).
Adding capabilities means a fourth parameter — a `u32` capability bitmask is
the natural crossing word (bit0 `processes_frames`, bit1 `extracts_stats`,
bit2 `applies_coefficients`; `image()` = `0b101` = 5, rectifier stats =
`0b110` = 6). The bitmask constants + a conversion helper belong in
`cam_types::dynamic` (dependency direction: cam-isp → cam-types; `EngineCapabilities`
itself lives in cam-isp and is not `repr(C)` — moving it is a larger refactor
than needed).

The `EngineHost` struct layout (`dynamic.rs:127-136`) is unchanged, but the
callback **type** changes incompatibly → per the documented convention
("Bumped whenever `EngineHost`, the crossing types or the `IspEngine` trait
layout change incompatibly", `dynamic.rs:138-151`), **`ENGINE_ABI_REVISION`
3 → 4**. Precedent: rev 2 added the capability query + model hooks, rev 3
added `process_with_metadata` — both bumped and forced a full rebuild
(`dynamic.rs:144-150`,
`docs/architecture/RECTIFIER_ENGINE_UNIFICATION.md:334`, `:532`).

**Code surface.** Every engine's ffi entry point passes the caps word:
`cam-burn/src/ffi.rs:41-72`, `cam-tract/src/ffi.rs:31-43`,
`cam-mnn/src/ffi.rs:30-52`, `cam-cpu/src/ffi.rs:34-46`,
`cam-vulkan/src/ffi.rs:34-50` (all `image()`), and
`cam-rectifier/src/lib.rs:275-286` (both factories: `rectifier` and
`rectifier_unloaded` share the type-level stats caps — `engine.rs:169-175`
is type-level, so the unloaded factory declares stats too). The host side:
`host_register` (`engine_loader.rs:112-136`) forwards caps into the host
`EngineFactory`; the in-tree `EngineFactory` constructors update —
`direct_vulkan::register_factories` (`cam-vulkan/src/engine.rs:98-109`),
`cpu::register_cpu_engine`, the cam-mnn static register, and the test mocks
(`cam-isp/tests/common/mod.rs:129-154`, `engine.rs:1060-1083`,
`cam-rectifier/src/lib.rs:354-362` mock). All in-workspace; no external
consumers.

**Migration / coordination.** Revision bump + **every engine `.so` and the
core rebuilt together** (`dynamic.rs:141-143`). `build-test-libs.sh` already
builds core+engines in one invocation with a shared `SOFTISP_GIT_REV` stamp;
`push-test-libs.sh` / `shim-debug.sh deploy` stage them. The **shim binary
itself needs no change** — it contains no ABI reference (grep of
`android-shim-app/`: only `CORE_NAMES` and the engine-lib staging list,
`android-shim-app/src/lib.rs:47`, `:57-75`) — but the **staged libs must be
updated as one set**. Mismatch fails **closed and loud**: each entry point
checks `abi_revision_matches` before touching any callback
(e.g. `cam-tract/src/ffi.rs:35-37`; rectifier `lib.rs:262-265`, pinned by
`stale_engine_host_is_refused`, `lib.rs:382-411`) → returns −1 →
`engine_loader` warns "no engine library {name}" (`engine_loader.rs:191-194`,
`:213`) → registry shrinks. If *all* engine libs mismatch, `candidate_names`
is empty → `Preview::new` returns `Err("no ISP engine registered")`
(`preview.rs:262-264`) → `activity.rs:265-268` logs FATAL and returns.
Mixed-rev deployments are detectable from the per-library rev lines
(`engine_loader.rs:98-108`).

**Variant (a′) — no revision bump:** an optional per-library dlsym sideband
(e.g. `softisp_<name>_capabilities`) probed after registration, falling back
to the current instantiation probe when absent. Compatible in both directions
(old host ignores it; new host falls back), but it adds a **second handshake
surface** against the repo's "one handshake" convention
(`RECTIFIER_ENGINE_UNIFICATION.md:93`,
`RECTIFIER_PLUGIN_DESIGN.md:167-188`), requires a per-library symbol naming
convention, and keeps the old probe path alive as fallback (dead-code risk).
Rejected as the primary shape; the revision bump is the convention-sanctioned
mechanism with a fail-closed failure mode.

**One-engine guarantee:** strengthened — registration becomes pure metadata;
instantiation happens only for the selected pair.

**Risks:** low. All caps are static (§1.6), so the move is mechanical. The
residual semantic risk is a *future* engine whose `capabilities()` becomes
instance-dependent — it would be silently mis-described. Mitigation: a doc
comment on the trait method + on `register_engine` stating the descriptor
contract ("capabilities declared at registration must be constant per
factory"); today no engine violates it.

### (b) Cache `engine_names_with` results

**Shape.** Cache inside `EngineRegistry` (`engine.rs:684-690`): a
`caps: Option<Vec<(&'static str, EngineCapabilities)>>` field.
`engine_names_with` computes it on miss, reads it on hit — **all under the
existing mutex** (no new locking, no thread-safety surface; every registry
operation already serializes through it, `:679-680`).

**Invalidation correctness.** Every registry mutation funnels through
`insert` (`:706-712`) and `remove_by_name` (`:714-716`) — clearing the cache
in those two methods is total. Production registration is effectively static
post-startup: `LOADED: OnceLock` (`engine_loader.rs:70`, `:205-219`) runs
once in `android_main` (`activity.rs:44`); `cam_isp::init()` is `Once`
(`lib.rs:158-159`). `unregister_engine` (`:759-770`) has **zero production
callers** (grep-verified — only the test at `engine.rs:1096-1097`), so the
dynamic register/unregister path exists only in tests — and the cache stays
correct there because invalidation covers it.

**Hot-path coverage.** `Preview::new`'s repeated call is the *only*
production hot path for `engine_names_with` (§1.2) — the cache hits it
exactly.

**Limits.** The **first** probe still pays the full cost (ONNX load + two
Vulkan contexts) — (b) removes the *multiplicative rebuild* waste (one probe
per foreground) but **not** the one-shot cold-start cost. It freezes the
first-seen caps per factory — sound only while caps are static per type (the
same assumption as (a), but registry-internal rather than an ABI contract;
document it on `engine_names_with`).

**Cost:** no ABI change, no engine `.so` rebuild, no shim coordination, no
revision bump. Diff confined to `cam-isp/src/engine.rs` (+ tests).

**One-engine guarantee:** preserved — the first probe instantiates exactly as
today; nothing new is built or processed.

### (c) Lazy per-name capability query

A registry-level `capabilities_of(name)` would instantiate only the factory
asked about. But `candidate_names` (`engine_loader.rs:243-248`) filters the
**whole** registered list by capabilities — it needs every engine's caps, so
per-name queries still touch every factory: the same instantiation count as
today unless memoized (→ converges on **(b)**) or the filter is restructured.

Restructuring alternatives:

- **Pre-filter at registration by a declared capability bitmask** — that is
  option **(a)** with extra steps.
- **Name-based exclusion in anw** (skip `rectifier*` by name): rejected — it
  moves registry knowledge into the app and breaks the capability-based
  exclusion design, which is deliberate and pinned
  (`cam-isp/tests/test_rectifier_integration.rs:282-286`;
  `RECTIFIER_ENGINE_UNIFICATION.md:193-197` records that `candidate_names`
  "must filter on `processes_frames`" precisely so the rectifier can never win
  auto-selection).

**(c) adds no value over (a)/(b); rejected standalone.**

### (d) Do nothing / measure first

N1 is a **suspect, not a measured cost** — the audit itself says "measure it
in the attribution run" (`ROADMAP.md:3224`). Facts for the measurement:

- The ~31 s cold start: process start 12:25:23.44 → engine selected
  12:25:54.10 (~30.7 s) → first frame 12:25:54.78 (~31.3 s)
  (`docs/performance/20261220-tract-device-session-validation.md:118-124`).
  Attribution is INCOMPLETE — the startup lines (camera open, first acquire,
  plan build) were lost to the 512 KB log rotation.
- The rotation problem is **fixed**: the verbose-flood filter landed
  (`a0fabf75`, `ROADMAP.md:19-22`, `:3219-3220`) — a 25-crate
  `WORKSPACE_MODULES` whitelist keeps startup diagnostics alive.
- **Timestamps exist**: every log line renders
  `"{timestamp} {level} [{tag}] {elapsed_ms:>7}ms {msg}"` (`anw/src/crashlog.rs:617-624`)
  — `elapsed_ms` is milliseconds since process start. The audit's
  `Selected engine: tract (priority=110)` trace line (`engine.rs:839-842`)
  carries one. Registration lines are timestamped too:
  "dynamic engine: {name} (priority {p})" (`engine_loader.rs:119`),
  "engine library {name}: registration rc {rc}" (`:191`),
  "Registered engine: …" (`engine.rs:737-742`).
- **But the probe window is not bracketed**: `candidate_names` /
  `engine_names_with` emit nothing. The probe sits between the last
  registration line and the first camera line (`Preview::new` calls
  `candidate_names` at `preview.rs:261`, *before* `CameraSession::open_default`
  at `:279`), so existing lines cannot isolate it.

**Measurement plan (minimal):**

1. **One instrumentation line** (temporary or kept): in `Preview::new`
   (`preview.rs:261`), wrap `candidate_names` in an `Instant` and log
   `"engine probe: {n} candidates in {ms} ms"` at INFO. An anw-only change —
   `build-test-libs.sh --core-only` rebuilds just the core (`libsoftisp.so`);
   engine libs are untouched. (Optionally the same inside
   `engine_names_with` at debug level for per-call granularity.)
2. **Device run (user-owned, §1.7):** cold start — snapshot the log early
   (before rotation, per the tract-session doc §7 method); read the probe ms
   against the 30.7 s window. Then background→foreground to trigger a
   `TerminateWindow`→`InitWindow` rebuild; read the second probe's ms (today
   identical to the first; under (b) ~0; under (a) ~0 always).
3. **Optional deep-dive** if the probe matters: temporary timing around
   `load_default_model` (`cam-rectifier/src/lib.rs:100-124`) and around
   `DirectVulkanContext::new` (`direct_vulkan_sys.rs:420`) in a scratch build
   to split the rectifier vs Vulkan contributions.

**Plausibility (UNVERIFIED, §8):** tract ONNX load of the 267→20 MLP
(~513 KB int8/fp32 files) — parse+optimize+compile — has **no measurement
anywhere in the repo**; tens-to-hundreds of ms on device is plausible (the
cost is tract's ONNX parser + plan compilation, not FLOPs — the graph is
tiny). Two Vulkan context create+destroy pairs: tens of ms each is plausible
on Adreno. Total probe: order 100 ms – 1 s (estimate, UNVERIFIED) — small
against 31 s, but per-foreground waste. If the attribution run shows the
probe is < ~1% of the window, deprioritize (a) entirely.

## 3. Rebuild path — how often, and why it matters

Established in §1.2: `Preview::new` (and with it the probe) runs on app start
and on **every** `TerminateWindow`→`InitWindow` cycle — backgrounding,
minimizing, app switching (automatic, no gesture). Resizes/config changes that
do not terminate the window keep the Preview (no re-probe). Each cycle also
rebuilds both engines (graph compile — the dominant rebuild cost); the probe
is pure additive waste whose cost is **multiplicative over the app's
lifetime**. This is the strongest argument for any fix: even a probe too
small to matter in cold start becomes visible if the user foregrounds the app
repeatedly.

## 4. Interaction with the extraction cut (C3/C4) and the shim

- **C1/C2 landed** (buffer stack + MNN engine stack → `cam-mnn`;
  `ROADMAP.md:3135`); **C3** (tests/examples + CI sync, incl. the
  `tests/common` rewiring) and **C4** (feature hygiene + doc sync) remain.
  The engine libs stay dlopen'd by the shim under every cut variant
  (`android-shim-app/src/lib.rs:57-75`).
- **Option (a) touches exactly the files C3 rewires**:
  `cam-isp/tests/common/mod.rs` (the mock `register_engine_factory` signature,
  `:129-154`) and the test files. **Sequence (a) before C3 starts** so C3
  does not carry an ABI migration; if C3 lands first, the signature updates
  fold into its rewiring (C3 has not started — `ROADMAP.md:3135` "Remaining:
  C3").
- **Option (b)** touches only `cam-isp/src/engine.rs` — disjoint from C3's
  test-file set; no coordination needed.
- **Shim coordination (option (a) only):** the shim binary is unchanged (no
  ABI reference — grep-verified), but core + all six engine `.so` must be
  rebuilt and re-staged **as one set** (`build-test-libs.sh` builds them
  together with a shared rev stamp; `push-test-libs.sh` / `shim-debug.sh
  deploy` stage them). A mixed set fails closed and loud (§2a); per-library
  rev lines (`engine_loader.rs:98-108`) make a mixed deployment detectable
  from the log.

## 5. One-engine guarantee check (constraint)

The audit-assured guarantee: registration ≠ instantiation; no restart/rebuild
path constructs a different engine type than selected; probe instances are
never `build()`-ed or `process()`-ed (`ROADMAP.md:30-39`).

- **(a):** registration carries metadata only; instantiation happens solely
  for the selected pair (A+B). **Strengthens** the guarantee.
- **(b):** first probe instantiates exactly as today; later probes read the
  cache. Guarantee preserved unchanged.
- **(c):** per-name query instantiates the queried factory — same class as
  today's select path, but discarded when used for filtering → no better than
  today unless memoized.
- **(d):** no change.

No option regresses the guarantee; none introduces a `build()`/`process()` on
a probe instance.

## 6. Recommendation

**Sequence: (d) measure first → (a) if significant; (b) only as a no-ABI
stopgap; (c) rejected.**

1. **Run the attribution task with the probe instrumented** (§2d plan). The
   attribution run is user-owned device work already on the ROADMAP
   (`ROADMAP.md:3222`); adding one INFO line to `Preview::new` makes the N1
   suspect measurable at zero risk. The verbose filter (landed `a0fabf75`)
   guarantees the startup window survives rotation now.
2. **If the probe proves significant** (≥ ~1% of the cold-start window, or
   clearly visible rebuild latency): implement **(a)** — capability
   descriptors at registration, `ENGINE_ABI_REVISION` 3→4. It is the complete
   fix (removes both the cold-start and the per-foreground probe cost), it
   is mechanical because every engine's caps are static per type (§1.6), it
   matches the audit's own follow-up shape ("cache capability descriptors at
   registration (register-without-instantiation)", `ROADMAP.md:3224`), and it
   strengthens the one-engine guarantee. The ABI cost — one revision bump,
   core + six engine libs rebuilt and re-staged as one set — is routine in
   this repo (rev 2→3 precedent) and fails closed on mismatch.
3. **(b) is the fallback** if (a) is blocked (e.g. C3 sequencing forces the
   test-mock churn to wait) **and** the rebuild multiplier is confirmed: it
   removes the per-foreground waste with a cam-isp-only diff and no ABI
   cost, leaving the one-shot cold-start cost in place. If measurement shows
   the probe is negligible (< ~0.5% of the window), do nothing beyond
   recording the measurement — or take (b) as cheap hygiene at the next
   cam-isp touch.

**Migration steps for (a)** (when/unless approved):

1. `cam-types/src/dynamic.rs`: add the caps bitmask constants + conversion
   doc; extend `RegisterPlugin`/`RegisterEngine` with the `caps: u32`
   parameter; bump `ENGINE_ABI_REVISION` to 4 + doc line (`:138-151`).
2. `cam-isp/src/engine.rs`: `EngineFactory.capabilities` field; store in
   `register_engine`; filter on it in `engine_names_with`; update the
   `:772-777` doc comment (the "name, priority and a constructor" rationale
   is superseded); update the in-crate test factories.
3. `anw/src/engine_loader.rs`: `host_register` forwards caps
   (`:112-136`).
4. Six engine ffi entry points pass the caps word (burn/tract/mnn/cpu/vulkan:
   `image()`; rectifier: stats caps for both factories).
5. Test mocks: `cam-isp/tests/common/mod.rs:129-154`,
   `cam-rectifier/src/lib.rs:348-411`.
6. Rebuild + re-stage core and all engine libs as one set; device session to
   confirm identical candidate order and no "no engine library" warnings
   (§7).

**ROADMAP entries the landing updates** (main agent — subagents do not edit
the ROADMAP, §1.10):

- `ROADMAP.md:3224` (N1 sub-item): append the design-study pointer, the
  recommendation and the measurement plan.
- `ROADMAP.md:3222` (attribution task): note the probe-instrumentation line
  as part of the attribution run.
- If (a) is deferred: a new PENDING entry (descriptor migration + revision
  4) with dependencies per §11 ("deps: attribution measurement; unblocks:
  nothing else"), and a status-block line.

## 7. Verification plan (what proves no behavior change)

The behavior gate: **`candidate_names` output must be identical before/after
for any registry state.** The pinned tests:

- **`cam-isp/tests/test_rectifier_integration.rs::test_rectifier_engine_fills_params`**
  (`:271-309`) — the production-shape pin: registers the real rectifier via
  the host table (`tests/common/mod.rs:157-170`), asserts
  `engine_names_with(EngineCapabilities::image())` **excludes** `"rectifier"`
  (`:284-286`), and that the rectifier's caps are stats-only (`:277-280`).
  This is the test that breaks if the capability filter changes meaning.
- **`cam-isp/src/engine.rs::test_engine_names_with_filters_by_capability`**
  (`:1058-1098`) — the mechanism pin: mixed image/stats registry, filter
  direction both ways, **dynamic register/unregister** (the invalidation
  path option (b) must keep correct).
- `cam-rectifier/src/engine.rs::engine_reports_stats_capabilities`
  (`:333-347`) — the rectifier caps constant.
- `cam-rectifier/src/lib.rs::engine_registration_publishes_both_factories`
  (`:348-380`) + `stale_engine_host_is_refused` (`:382-411`) — the
  registration ABI and fail-closed mismatch (signature updates in (a) must
  keep both green).
- `cam-types/src/dynamic.rs` tests (`:245-271`) — box round-trip + ABI
  revision equality.

Gates (AGENTS.md §3): `cargo fmt --all -- --check`; the per-crate clippy
loop over every touched crate (`--lib -D warnings`; (a) touches cam-types,
cam-isp, anw + all six engine crates; (b) touches cam-isp + anw only);
`cargo test -p cam-isp --lib --features rectifier`;
`cargo test -p cam-isp --test test_rectifier_integration`;
`cargo test -p cam-rectifier --lib`; `cargo test -p cam-types --lib`; anw
`--all-features` clippy + lib tests. Optional addition (cheap, directly pins
candidate order): an `engine.rs` unit test asserting the full ordered name
list for a mixed image+stats registry.

**Device gate (user-owned, §1.7):** one session log — `ISP engine:` /
`Selected engine:` lines unchanged vs a pre-change log; no "no engine
library" warnings (ABI alignment, (a)); the probe timing line (if the
instrumentation is kept) shows ~0 ms on the warm/rebuild path under (a)/(b).

## 8. Assumptions and UNVERIFIED items

**Verified from source (this session):**

1. The probe instantiates every factory and drops the temps
   (`engine.rs:778-787`); sole production caller `candidate_names` →
   `Preview::new` (grep-verified).
2. The rectifier ONNX-through-tract load is **eager at construction** (§1.4)
   — the audit's claim holds; N1's cost is real, not lazy.
3. Capabilities are static per type for all six engine types (§1.6) — the
   descriptor move is mechanical.
4. `unregister_engine` has zero production callers; production registration
   is `OnceLock`/`Once`-guarded and static post-startup.
5. The shim contains no `ENGINE_ABI_REVISION` reference (grep of
   `android-shim-app/`); ABI mismatch fails closed at every entry point.
6. `Preview::new` re-runs on every `TerminateWindow`→`InitWindow` cycle;
   resize/config-change without termination does not re-probe
   (`activity.rs:109-145`, `:245-270`).
7. Every log line carries `elapsed_ms` (`crashlog.rs:617-624`); the probe
   window itself is uninstrumented today.

**UNVERIFIED (flagged, not confirmable from source):**

8. **tract ONNX load time** for `fusedispcontroller_light` (267→20, ~513 KB
   int8/fp32): no measurement anywhere in the repo; the tens-to-hundreds-of-ms
   estimate is an inference from graph size + tract's parse/compile pipeline,
   not a measurement.
9. **`DirectVulkanContext::new` cost** (Vulkan instance+device + AHB probe +
   destroy, ×2 per probe): no measurement in the repo; "tens of ms each on
   Adreno" is an inference.
10. **Total probe cost vs the 30.7 s window**: unmeasured — this is exactly
    what the (d) plan measures. The 100 ms–1 s estimate is the sum of 8+9
    (two inferences) and may be off by an order of magnitude.
11. **Foreground-cycle frequency**: `TerminateWindow` firing on every
    background/minimize is framework behavior documented in the
    `activity.rs:122-145` comment, but the actual per-user cycle rate is not
    measured here.
12. **Production feature flags**: the device registration log
    (`20261219-engine-profile-matrix.md:23`) confirms direct_vulkan 98/97 +
    all ten factories registered on device, so the deployed build enables
    them; the exact `DIRECT_VULKAN=1` / anw-feature path that produced the
    staged libs is inferred from `build-test-libs.sh` usage text, not
    re-verified this session.
13. **Staged-lib set consistency after an (a) rebuild**: assumed that one
    `build-test-libs.sh` invocation + one `push-test-libs.sh` yields a
    matching-rev set (shared `SOFTISP_GIT_REV` stamp); not device-verified
    this session. The per-library rev log lines make a mixed set detectable
    either way.
