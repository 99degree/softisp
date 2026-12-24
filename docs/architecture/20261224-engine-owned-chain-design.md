# 2026-12-24 — Engine-owned chain construction design (C5)

**Status:** design study (read-only audit of the worktree; no code changed, no `cargo build/check/test/clippy` run).
**Authoring session:** subagent, worktree `todo-c5-design` / branch `agent-c5-design`, based on `origin/master` `33cd9a36`.
**Committed as:** `docs(architecture): engine-owned chain construction design (C5)`.
**Predecessors:**
- [`20261224-core-rlib-inventory.md`](20261224-core-rlib-inventory.md) §6 option 2 + §7 row C5 (the cut this design executes) and §8 (the measurement that accepts it).
- [`20261224-present-layer-split.md`](20261224-present-layer-split.md) §3.4/S3 (the `ENGINE_ABI_REVISION` 6→7 bump precedent and the device-rebuild rule).
- [`20261221-cam-vulkan-engine-extraction.md`](20261221-cam-vulkan-engine-extraction.md) (the design format: stale premises first, circularity check, seam widening, atomic-branch posture).

## 0. Stale premises corrected up front (the cam-mnn/cam-vulkan lesson)

1. **`ENGINE_ABI_REVISION` is 7, not 6.** The inventory (§6, written at `df941316`) says "currently 6"; the present-layer split's S3+S4 landing (`836bd2fb`) bumped it 6→7 (`cam-rust/cam-types/src/dynamic.rs:213`, revision-7 note at :210-212). C5's bump is therefore **7→8** (and possibly 8→9 — §3.1).
2. **"≈805 KiB leaves the core" is a source estimate, not a measured `.so` win.** The inventory's own §8 caveat stands: the linker keeps vtable-reachable impls and codegen-unit neighbours, and whether `--gc-sections` actually drops the 45 block impls depends on what *else* in the core's reachable graph still references them. After S4 nothing anw-reachable constructs a block, so the subtree becomes GC-eligible — but the inventory orders C3 (CPU cluster out of `init()`) and C4 (cam-ipa out of anw) before C5 anyway, so C5's gate is not entangled with in-flight CPU/rectifier feature changes (§4 S0). The four in-cam-isp chain consumers (`manager.rs`, `unified_pipeline.rs`, `pipeline_builder.rs`, `auto_profile.rs`) are marked core="no" in the inventory — they do **not** mask the measurement, but they consume `build_blocks`/`build_engine` and set S5's scope (§4 S0). This design adds the measurement gate at §4 S4.
3. **"Move chain construction to the engines" does not require moving 45 files in C5.** The engines already link `cam-isp` statically (each `.so` carries its own copy — `anw/src/engine_loader.rs:6-8`, `cam-vulkan/src/ffi.rs:5-7`). The core's win comes from **anw stopping references** `build_blocks`/`build_aux_blocks`/`build_stats_only_blocks` and the block constructors, not from relocating the code. The construction code can stay in `cam-isp` as the engines' shared builder library through C5; a physical relocation (a `cam-chain` crate or per-engine copies) is a separate, later ownership decision (§7 follow-up 2). Splitting them keeps the ABI cut reviewable and the size cut measurable before any file moves.
4. **The descriptor does not need a new profile table.** `PipelineProfile` is already a plain `Copy` data struct — every field is a scalar, bool, `&'static str`, `(u32, u32)` or a plain enum (`cam-rust/cam-isp/src/profile/mod.rs:17-177`). The inventory's option 2 carries it in the descriptor verbatim. Re-encoding the profile as an id + overrides would duplicate the profile table into six engines (or force a shared chain crate) for no runtime gain.
5. **`Box<dyn IspBlock>` crossing the `.so` boundary is a live soundness surface today, and C5 removes it.** The core builds block vtables from *its* `cam-isp` copy and the engine `.so` consumes them as `dyn IspBlock` (`anw/src/app/preview.rs:264-294` → engine `.build`). That only works under the same-compiler/same-sources guarantee `engine_loader.rs:10-14` already states for `EngineBox`. After C5 no trait object crosses in the core→engine direction at build time — only plain data — so the guarantee narrows to what `ProcessParams`/`IspFrame`/`EngineBox` already rely on. This is a robustness win on top of the size win, and it is the reason the descriptor must stay trait-object-free (§2.1).
6. **`warp_block` is universally `None` today.** Every production and test caller passes `None` (anw `preview.rs:294,315`; cam-ipa `engine_manager.rs:76`; cam-core `hal_bridge.rs:51`; cam-isp `pipeline/build.rs:27,46`, `manager.rs:168`; ~140 test sites). Only Burn actively rejects `Some` (`cam-burn/src/engine.rs:1170-1174`). The GDC warp path of AGENTS.md §8 is an MNN-tensor design, not a block; no profile chain emits a Warp kind (`cam-vulkan/src/plan.rs:470-472`). The descriptor drops the parameter (§2.2).
7. **The CPU engine lives in two places.** `CpuEngine` is `cam-isp/src/cpu.rs:90` and `cam-cpu` is a 60-line packaging shell around it (`cam-cpu/src/lib.rs:3`). C5 touches both copies' `build`; C3 (not this design) is what gets the CPU cluster out of the core's `init()`.

## 1. Inventory: what crosses the engine boundary today

### 1.1 The `IspEngine::build` signature and what `Box<dyn IspBlock>` carries

`cam-rust/cam-isp/src/engine.rs:552-558`:

```rust
fn build(
    &mut self,
    pipeline_head: Box<dyn IspBlock>,
    aux_blocks: Vec<Box<dyn IspBlock>>,
    warp_block: Option<Box<dyn IspBlock>>,   // always None today (§0.6)
    opset_version: i64,                      // 21 (anw/tests), 18 (cam-ipa), 16 (mnn diag)
) -> crate::error::IspResult<()>;
```

The three box arguments carry a full block chain: the head plus its `next()` links, then the aux (stats) blocks appended. Per engine, what is actually read off the boxes:

| Engine | `build` site | What it reads off the chain | What it ignores |
|---|---|---|---|
| `CpuEngine` | `cam-isp/src/cpu.rs:114-143` | walks head + `next()` + aux only to run `derive_pipeline_mode`; sets `self.mode`, `self.loaded = true` | every block's content (process() runs its own fixed pipeline) |
| `MnnEngine` | `cam-mnn/src/engine/mod.rs:990-998` → `session_build.rs:6-120+` | head's `graph_input_name()`/`input_elem_type()`; `chain_has_fused_op` (custom_op_types) → fp32 forcing; `chain_has_fused_op_for_display`; every block's `extra_inputs()`/`extra_input_defaults()`; composes ONNX via `onnx_startup::build_onnx_startup` | warp |
| `TractEngine` | `cam-tract/src/engine.rs:807-901+` | retargets every block to `BlockOpsetMode::Primitive` (`:822-824`); head's `graph_input_name`/`input_elem_type`; `FrameLayout::of(head)`; `extra_inputs`/`extra_input_defaults`; composes ONNX (`:834-838`) | warp |
| `BurnEngine` | `cam-burn/src/engine.rs:1159-1287+` | rejects `warp_block.is_some()`; derives mode from the chain walk; retargets to Primitive; `BurnPipeline::new` runs `detect_kind` (structural id match against the six canonical chains, `cam-burn/src/pipeline/kind.rs:230-264`) + `RotateBlock`/`StatsDownscaleBlock` stripping | — |
| `DirectVulkanEngine` | `cam-vulkan/src/engine.rs:183-210` | `DirectVulkanPlan::from_blocks` (`cam-vulkan/src/plan.rs:248-255`): per block `kinds()`, `stage_tuning()`, `rotate_mode()`, `declared_extents()`, id heuristics for kind-less blocks; unsupported catch-all pushes labelled gaps (`plan.rs:428-513+`) | opset_version |
| `RectifierEngine` | `cam-rectifier/src/engine.rs:203-215` | nothing — marks `loaded` (no image graph) | everything |

The `IspBlock` trait surface the engines actually consume (`cam-rust/cam-isp/src/pipeline/types/block.rs:11-308`): `id`, `kinds`, `stage_tuning`, `rotate_mode`, `declared_extents`, `custom_op_types`, `graph_input_name`, `input_elem_type`, `extra_inputs`, `extra_input_defaults`, `is_stats_preprocess`, `input_is_verbatim_packed`, `display_output_stride`, `opset_mode`/`set_opset_mode`, `is_noop`, `next`/`prev` (mode walk), plus the graph-fragment API (`nodes`/`initializers`/`output_tensors`) used by `GraphComposer` inside the engines' composition step.

### 1.2 Every caller of `IspEngine::build`

**Production callers (six sites, four crates):**

| # | Site | Chain source | opset | Notes |
|---|---|---|---|---|
| P1 | `anw/src/app/preview.rs:294` (engine A) and `:315` (engine B) | `build_chain(profile, w, h, bayer)` at `:102-120` — `profile.build_blocks` + `profile.build_aux_blocks`, or `profile.build_stats_only_blocks` for `STATS`; head split off | 21 | The A/B ping-pong builds the chain **twice** (`:264-277`); the profile is runtime-mutated before build (`rotate_mode` `:196`, `post_ccm_downscale` `:221-242`, `output_format` `:260`) |
| P2 | `anw/tests/bench_engine_backends.rs:252` | profile chain | `OPCODE_VERSION` | bench |
| P3 | `cam-rust/cam-ipa/src/engine_manager.rs:56-80` | `profile.build_blocks` + `build_aux_blocks` chained | 18 | `EngineManager::build`; `IpaConfig.profile` is a `PipelineProfile` field (`cam-ipa/src/types.rs:43`) |
| P4 | `cam-rust/cam-core/src/hal_bridge.rs:28-51` | **hand-built 9-block chain** (`RawInput→Normalize→Cfa→Blc→BayerWb→Demosaic→Ccm→Tone→Display`), not a profile | 21 | cam-core is NOT an anw dependency (verified: absent from `anw/Cargo.toml`), so it does not affect the core `.so`; it still calls `build` and must migrate when the old path is removed |
| P5 | `cam-rust/cam-isp/src/pipeline/build.rs:13-48` (`build_engine`/`build_engine_with`) | caller-supplied `Vec<Box<dyn IspBlock>>` | 21 | consumed by `auto_profile.rs:213`; both are C6 no-consumer candidates |
| P6 | `cam-rust/cam-isp/src/manager.rs:127-178` (`PipelineManager::build`) | `profile.build_blocks` + `build_aux_blocks` | 21 | C6 candidate (no external consumer) |

**Test/example callers (~135 sites):** `cam-mnn/tests` (32 files), `cam-isp/tests` (26), `cam-isp/examples` (8), `cam-vulkan/tests` (3), `cam-tract/tests` + `cam-tract/src` unit tests, `cam-burn/tests` + `cam-burn/src` unit tests, `cam-mnn/src/integration.rs:198` + `engine/mod.rs` tests, `cam-mnn/examples`, `cam-rust/tests/mnn_diag`, and the anw test mock `TrackedEngine` (`anw/src/pipeline_runner/mod.rs:471-479`) plus the four probe engines in `cam-isp/src/engine.rs` tests (`:1222, :1271, :1411, :1636`). All construct chains either via `PipelineProfile::build_blocks` or hand-built block lists.

**Verified non-callers:** `cam-binder`, `cam-hal`, `cam-hal-android`, `cam-hal-linux`, `cam-disp`, `libcamera-ipa`, `cli` — zero `.build(` / `build_blocks` references (grep). The C ABI (`softisp_anw_*`) reaches `build` only through P3.

### 1.3 Engine-specific vs shared across the boundary

| Piece | Today | After C5 |
|---|---|---|
| Profile data (`PipelineProfile` + consts) | shared: core selects, engine consumes via the chain it was handed | **shared, unchanged**: core still selects (`profile_select.rs`), engine still consumes (descriptor carries it) |
| Block list construction (`profile/chain/*` + 45 blocks) | core builds, engine receives boxes | **engine builds** (from its own `cam-isp` copy); core stops referencing |
| ONNX composition (`GraphComposer`, `onnx::proto`, `onnx_startup`) | engine-internal already (`onnx_startup.rs` is called by mnn/tract at build) | unchanged — already engine-side |
| Opset retargeting (tract/burn → Primitive; mnn keeps fused) | engine-internal, on the received boxes | unchanged — runs on the engine-built chain |
| Kind detection (burn `detect_kind`; dv `from_blocks`) | engine-internal, on the received chain | unchanged — on the engine-built chain |
| `PipelineMode` derivation (`derive_pipeline_mode`, `engine.rs:477-499`) | shared helper; each engine walks its received chain | engines derive from the chain **they built** (identical code path); chain-less engines (cpu, rectifier) need a tested mapping (§2.6) |
| Tuning (`StageTuning`) | carried by the blocks the core built | intrinsic to the engine-built blocks |
| 3A controller / stats feed | `share_controller` + `set_stats_enabled` setters + `IspFrame::aux` | **unchanged** (not build-time) |
| `warp_block` | always `None` | dropped (§0.6) |

### 1.4 The cross-`.so` trait-object surface today

Registration crosses as `EngineBox` (data + vtable halves, `cam-types/src/dynamic.rs`) and the factory `create_fn` is a closure the host wraps (`engine_loader.rs:132-140`). Build-time crossing is worse: `Box<dyn IspBlock>` vtables are created by the **core's** `cam-isp` copy and dispatched inside the **engine's** `cam-isp` copy (e.g. DV's classifier calls `block.kinds()` on a core-constructed block). Both sides must agree on the trait's vtable layout — guaranteed only by the same-workspace build. C5 deletes this direction entirely: after the switch, the only core→engine build-time data is the descriptor (plain data), and the only engine→core data is `IspFrame` (already plain).

### 1.5 The payload (inventory §4/§4.1, unchanged)

| Group | Source KiB | Disposition under C5 |
|---|---:|---|
| `profile/chain` (5 files: head/core/post/tone/display + chain.rs) | 52 | stops being referenced by the core; code stays in cam-isp for the engines (§0.3) |
| 45 block files constructed by the nine profiles | 629 | same |
| pipeline core (`types/compose`, `validation`, `block_kind`, `base`, `wiring`, `validate`, `report`, `stats`) | ≈105 | same |
| `onnx::proto` (+ `tensor_names`) | ≈19+0 | same |
| **Total** | **≈805** | **leaves the core's link graph at §4 S4** (pending the §8 `llvm-nm` confirmation) |

## 2. The descriptor design

### 2.1 Type shape and home

A plain, `Copy`, `Debug` struct in `cam-isp/src/engine.rs` beside `ProcessParams`/`PrepareParams`/`EngineFactory` — the established home of everything that crosses to `IspEngine` at build/process time. (The long-term home is `cam-types`/`cam-engine-common` when the contracts Phase-2 move lands — `contracts.rs:11-13` — but C5 does not need to pre-empt it; `OutputFormat` alone forces the cam-isp home for now, §2.2.)

```rust
/// What the core asks an engine to build: the resolved profile, the input
/// geometry, and the two build-time knobs the core decides. Plain data —
/// no trait objects, no closures — so nothing but data crosses the
/// shared-object boundary at build time.
///
/// The engine constructs its own chain from `profile` (its own `cam-isp`
/// copy of the builders, or its own canonical builder); the core never
/// sees the blocks.
#[derive(Debug, Clone, Copy)]
pub struct ChainRequest {
    /// The resolved profile: stage flags, stats flags, fuse stages,
    /// downscales, rotate_mode, output_format default. `Copy` plain data.
    pub profile: PipelineProfile,
    /// Pipeline input extent (the sensor's active array, post-orientation
    /// as the core sees it). `build_blocks`/`build_stats_only_blocks`
    /// defensive-normalise `< 2` themselves (chain.rs:68-69, :309-310).
    pub width: u32,
    pub height: u32,
    /// Android Bayer pattern 0..=3; out-of-range falls back to RGGB with a
    /// log inside the builders (chain.rs:73-82).
    pub bayer_pattern: i32,
    /// The format the graph must emit AND the engine must decode — the two
    /// must agree or every pixel lands wrong silently (preview.rs:253-260).
    /// anw sets this from `crate::pipeline::OUTPUT_FORMAT` before build.
    pub output_format: OutputFormat,
    /// ONNX opset for graph composition (21 from anw, 18 from cam-ipa).
    /// Chain-less engines ignore it.
    pub opset_version: i64,
}
```

Traits: `Debug + Clone + Copy` (mirrors `PipelineProfile` and `PrepareParams`). No `Serialize` requirement — nothing serialises it today; if a later cut wants marker-file-driven descriptor construction, `PipelineProfile` already carries the data and serde can be added to the descriptor without an ABI change (it is passed by value, not stored).

**Why not `cam-types`:** the descriptor embeds `PipelineProfile` (cam-isp) and `OutputFormat` (cam-isp `engine.rs:44`; the cam-types `isp_params.rs:410` `OutputFormat` is a *different* enum). Moving either to cam-types is a larger sweep that belongs to the contracts Phase-2 move, not C5. `EngineCapabilities` precedent (`engine.rs:419-424`: "lives in `cam-types` because it travels … re-exported here") applies to types that cross the *registration* ABI; `ChainRequest` crosses only the in-process `IspEngine` call, where `ProcessParams` already sets the cam-isp home precedent.

### 2.2 What the descriptor carries — and what stays a setter

Carried (build-time, chain-shaping): `profile`, `width`, `height`, `bayer_pattern`, `output_format`, `opset_version`.

**Dropped:** `warp_block` (§0.6 — universally `None`; Burn's rejection becomes "a future `warp: bool` field", not a current parameter).

**Stays a pre-build setter (unchanged ABI, unchanged semantics):**
- `share_controller(&Arc<Mutex<IspController>>)` — the A/B shared 3A state (`preview.rs:289,311`); not chain-shaping.
- `set_stats_enabled(bool)` — engine A measures (`true`), engine B skips readback (`false`) (`preview.rs:290,312`); a per-instance knob, not a chain shape. The descriptor could carry it, but keeping the setter avoids touching the A/B contract mid-cut. (If the parent prefers one call, a `stats_enabled: bool` field with the setter as override is a compatible addition — noted, not recommended for the first landing.)
- `set_normalizes_at_input(bool)` — redundant with `profile.normalize_at_display` once the engine builds its own chain (it can read the flag off the profile), but the setter stays so no engine's decode calibration changes (§6).

`normalize_at_display` needs no descriptor field: it is a `PipelineProfile` field (`profile/mod.rs:153`) that both the chain builder (whether to insert `NormalizeBlock`) and the engine (display-weight scaling, `engine.rs:631-636`) read.

### 2.3 Profile resolution stays in the core

The core keeps everything that *chooses* a profile; only *construction* moves:
- `parse_profile_name` (`anw/src/app/profile_select.rs:144-157`), `default_profile` (`:88-105`), `apply_override` (`:112-122`), `profile_runs_on_engine` (`:65-75`), `has_stats()` — all stay in anw/cam-isp data-land.
- The runtime profile mutations anw makes before build (`rotate_mode`, `post_ccm_downscale`, `output_format` — `preview.rs:196,221-242,260`) stay exactly where they are: they mutate the `PipelineProfile` value that goes into the descriptor. This is the key parity property — **the descriptor carries the same mutated profile the core would have handed the chain builder**, so every engine sees the identical inputs it sees today.
- `PipelineProfile` stays in `cam-isp/src/profile/` (data + consts, ≈88 KiB per inventory §4); only `profile/chain.rs` + `profile/chain/*` stop being referenced by the core.

### 2.4 Per-engine mapping (engine-specific block choices)

Each engine's `build_from(req: ChainRequest)` constructs the chain it needs, then runs its existing internal build path unchanged:

- **MNN** (`cam-mnn`): `let (head, aux) = chain_from_profile(req.profile, req.width, req.height, req.bayer_pattern, req.stats_shape);` → existing `build_session(head, aux, None, req.opset_version)`. Fused-op detection (`chain_has_fused_op`), fp32 forcing, extra-input defaults all run on the engine-built chain exactly as today. `STATS` routes to `build_stats_only_blocks` (the builder already encodes that rule: label == "STATS", `preview.rs:108`).
- **Tract** (`cam-tract`): same construction, then the existing Primitive retarget loop (`engine.rs:822-824`) + `build_onnx_startup`. The retarget now happens on engine-built blocks — identical bytes out, because the retarget is a per-block `set_opset_mode` call, not a construction difference.
- **Burn** (`cam-burn`): Burn is the one engine that should **not** call the shared builder at runtime — it already owns `canonical_blocks_with` (`cam-burn/src/pipeline/kind.rs:188-213`) and `detect_kind`. Its `build_from` maps the descriptor to a `PipelineKind` (by `profile.label` + `has_stats()`: LITE/MED/HEAVY/FUSED/FUSED_NO_STATS/STATS; anything else → the existing `Unsupported` error listing the accepted chains), builds the canonical chain at the request geometry, and runs the existing `BurnPipeline::new` + kind-detection path. The committed generated models (build.rs `onnx-import`, `cam-burn/build.rs:69-80`) are untouched — they are build-time artifacts from the same canonical chains. Burn's LITE-vs-FUSED choice is exactly its existing kind detection, so "engine-specific block choices" for Burn are already engine-owned; C5 just removes the core from the loop.
- **DirectVulkan** (`cam-vulkan`): `build_from` constructs the chain via the shared builder (the classifier needs real blocks — `kinds()`/`stage_tuning()`/`declared_extents()`/`rotate_mode()`), then runs the existing `DirectVulkanPlan::from_blocks`. The unsupported catch-all (`plan.rs:428-513`: `Pipeline`/WHOLE, `HdrMerge`, `YuvInput`, `NoiseEstimate`, CA-without-strength, BayerProc `Int16Direct`) keeps working verbatim because it reads the engine-built chain. The descriptor's `post_ccm_downscale`/`rotate_mode`/stats flags (all on `PipelineProfile`) are what make the engine-built chain equal the one the core used to build — the classifier's `display_extent` and stage set are therefore unchanged.
- **CPU** (`cam-isp/src/cpu.rs` + `cam-cpu` shell): chain-less. Two options: (a) build the chain anyway (cheap — construction is pure Rust, no GPU) and run the identical `derive_pipeline_mode` walk → parity by construction; (b) skip construction and use a per-profile mode table (§2.6). **Recommend (a)** for the first landing: it keeps one code path and zero mapping-drift risk; the construction cost is microseconds at build time. (b) becomes attractive only if C3 moves the CPU engine out and construction cost matters.
- **Rectifier** (`cam-rectifier`): ignores the descriptor entirely (existing `build` already does — `engine.rs:203-215`); `build_from` marks loaded.

### 2.5 The tuning / multi-instance caveat

- **Tuning is intrinsic after C5.** `StageTuning` values (bilateral sigma, auto-contrast triple, colorspace mode, bayer mode, CA strength — `pipeline/types/block.rs:316-337`) live on the blocks. Today the core builds those blocks and the engine reads tuning off them; after C5 the engine builds the blocks, so tuning never crosses. DV's "first non-`None` per field wins" rule (`plan.rs:264-279`) is unchanged — it reads its own chain.
- **Multi-instance (A/B ping-pong):** today `build_chain` runs twice (`preview.rs:264-277`) because `Box<dyn IspBlock>` chains are consumed, not clonable. After C5 the descriptor is `Copy`: the core builds **one** descriptor, each engine constructs its own chain from it. The double-construction cost moves from the core into the engines (two chains instead of two), and the A/B identity guarantee becomes "both engines received the same `ChainRequest`" — stricter than today's "two separately-built identical chains". `set_stats_enabled` still differentiates A (`true`) from B (`false`).
- **Rebuild-on-geometry-change:** unchanged. A capture-size change rebuilds the engines today (new geometry → new chain); after C5 it rebuilds with a new descriptor. No new caveat.

### 2.6 The stats/controller contract (must stay identical)

The decode contract is `PipelineMode` (`engine.rs:457-468`), derived today by walking the assembled chain's `kinds()` (`derive_pipeline_mode`, `engine.rs:477-499`). Engines branch their decode on it (cpu `cpu.rs:164-165`; mnn `staged.rs:1071-1072`; tract `engine.rs:1037,1189,1327`; burn `exec.rs:1222,1396`). The controller feed itself (`IspFrame::aux` stats → `StatsFeed`/`IspController`, `set_stats_enabled`/`stats_enabled()`) is untouched by C5.

Parity rule: **every engine that builds a chain derives the mode from that chain with the same `derive_pipeline_mode` walk** — identical output by construction. Only the chain-less engines need a mapping, and it must be tested against the walk. The full table (from the profile consts, `profile/mod.rs:328-999`):

| Profile | stats flags | display in chain | `PipelineMode` (today, chain walk) |
|---|---|---|---|
| LITE | zone+channel | yes | `Full` |
| MED | zone+channel+tone | yes | `Full` |
| FUSED | all four | yes | `Full` |
| FUSED `.with_stats(false)` | none | yes | `FrameOnly` |
| WHOLE | none | display inside the fused `PipelineAllBlock` (kind `Pipeline`, `blocks/pipeline_all.rs:152-153`) | `Full` (the `(false,false)` fallback, `engine.rs:494-498`) |
| HEAVY / PRO / HDR / UNIFIED / YUV | zone+channel(+tone) | yes | `Full` |
| TEST | zone | yes | `Full` |
| STATS | all four | **no** (`build_stats_only_blocks`) | `StatsOnly` (asserted at `profile/mod.rs:1695-1699`) |

A chain-less engine's table is therefore: `STATS → StatsOnly`; `FUSED.with_stats(false)` and `WHOLE → FrameOnly`/`Full` per the table above (note WHOLE is `Full`, not `FrameOnly` — its fused block reports no Display kind, so the walk falls through to the default); everything else `Full`. **This is exactly the kind of table that drifts** — hence the recommendation (§2.4) that even the CPU engine build the chain and walk it, and that any table be pinned by a test comparing table vs `derive_pipeline_mode` over all eleven consts plus the `FUSED.with_stats(false)` variant (the twelve chain shapes in the table).

## 3. ABI handling

### 3.1 `ENGINE_ABI_REVISION` bump

The `IspEngine` vtable changes twice in the full sequence:

1. **7 → 8** when `build_from(&mut self, req: ChainRequest) -> IspResult<()>` is **added** (defaulted to `Err(Unsupported)`, so unmigrated engines keep compiling and the old `build` stays). Adding a vtable slot changes the trait-object layout across the `.so` boundary — every engine `.so` must be rebuilt with the new cam-isp, exactly as revisions 2-7 did (`dynamic.rs:196-212`).
2. **8 → 9** when the old `build` is **removed** from the trait (the final code step, §4 S5). Removing a slot changes the layout again.

**Single-device-gate option:** if S2 (add) and S5 (remove) land in the same branch before any device deployment, the device sees only the tip (rev 9, `build_from` only) and one rebuild cycle covers both. If a device runs an intermediate state (rev 8 with both methods), the removal is a second, separate rebuild. **Recommendation: land the whole sequence as one branch, one device gate, tip at rev 9** — the intermediate states are for the compile/test gates, never for deployment. The parent decides; both are fail-closed either way.

### 3.2 What every engine's build changes

| Engine | Change |
|---|---|
| cam-isp `CpuEngine` | `build_from`: construct chain from `req.profile` (or mode table), walk for mode, `loaded = true`. Old `build` kept until S6. |
| cam-mnn `MnnEngine` | `build_from` → `build_session` with an engine-built chain. `integration.rs:198`'s internal CPU fallback call migrates too. |
| cam-tract `TractEngine` | `build_from` → existing retarget + `build_onnx_startup` path on an engine-built chain. |
| cam-burn `BurnEngine` | `build_from` → `PipelineKind` from label+stats, `canonical_blocks_with`, existing `BurnPipeline::new`. |
| cam-vulkan `DirectVulkanEngine` | `build_from` → shared-builder chain → existing `DirectVulkanPlan::from_blocks`. |
| cam-rectifier `RectifierEngine` | `build_from` → `loaded = true` (ignores `req`). |
| anw `preview.rs` | `build_chain`/`BuiltChain` deleted; one `ChainRequest` per engine pair; `build_from` calls. |
| cam-ipa `EngineManager` | `build()` constructs a `ChainRequest` from `self.config` + `self.profile`; `build_from`. |
| cam-core `hal_bridge.rs` | hand-built chain → descriptor. **Decision needed:** map to `PipelineProfile::LITE` (closest canonical) or keep a custom-chain escape hatch. cam-core is not in the core `.so`, so either is size-neutral; LITE mapping is recommended (one profile, no escape hatch). |
| cam-isp `pipeline/build.rs`, `manager.rs`, `auto_profile.rs` | migrate to `build_from` or delete (C6 candidates); they must compile at every step. |

### 3.3 The fail-closed handshake

Unchanged machinery, new revision: every engine registration entry point checks `abi_revision_matches(host.abi_revision, ENGINE_ABI_REVISION)` and returns `-1` on mismatch **before reading any callback** (`cam-vulkan/src/ffi.rs:70-72`, `cam-tract/src/ffi.rs:36`, `cam-cpu/src/ffi.rs:39`, `cam-mnn/src/ffi.rs:35`, `cam-burn/src/ffi.rs:46`, `cam-rectifier/src/lib.rs:270-271`); the host passes `ENGINE_ABI_REVISION` in the `EngineHost` table (`anw/src/engine_loader.rs:189-193`). A stale engine `.so` against a new core (or vice versa) is refused at registration, logged, and the engine is absent from the registry — the preview falls through to the next candidate (`engine_loader.rs:246-259`). No new handshake code is needed; C5 only moves the constant and adds a revision note to the doc comment (`dynamic.rs:190-213`).

One addition worth making: a `cam-rectifier`-style negative test per engine (the rectifier crate already has one at `cam-rectifier/src/lib.rs:424`: `abi_revision: ENGINE_ABI_REVISION - 1` → refused) so the rev-8/rev-9 mismatch is proven fail-closed, not assumed.

### 3.4 Device rebuild requirement

`ENGINE_ABI_REVISION` 7→(8→)9 means **every engine `.so` and the core must be rebuilt and pushed together** — the standing rule from revisions 2-7 and the present split (`build-test-libs.sh` already rebuilds all engines; `push-test-libs.sh` pushes them). Deployment order on device: stage the new core + all six engine libs, then relaunch (user-owned per AGENTS.md §1.7). A partial update fails closed at registration (stale libs refuse the new host table), so the failure mode is "engine missing, fallthrough", never a vtable misread.

### 3.5 What does NOT change (no ABI impact)

`ProcessParams`/`PrepareParams` (per-frame, already crossing), `IspFrame`/`IspAuxOutput` (output), `EngineBox`/`RegisterEngines`/`EngineHost` (registration), the six `softisp_*_register` entry names, engine names/priorities/capabilities, `OutputFormat` (stays in cam-isp), `IspController` + `share_controller` + stats feed, `EngineCapabilities`, the registry + `select_engine*`, and every engine's `process`/decode path.

## 4. Cut sequence

One branch (`agent-c5-chain`), small commits, hermetic gates green at every commit, tip = first fully-green + device-gated state (the cam-vulkan atomic-branch posture, §3.1 there). `S0` is a prerequisite, not a commit.

### S0 — prerequisites (parent-owned, not this branch)

- **C3 + C4 land first** (the inventory's ordering, §7: "C3/C4 must precede it so its gate is not entangled with the CPU/rectifier features"). C5's ABI bump + all-engines-rebuild would otherwise ride on top of in-flight CPU-engine and rectifier-feature changes in the same files (`engine.rs`, `init()`, the engine registry). C4 also takes `EngineManager` (P3) out of anw, so the S4 migration of that caller is a standalone crate change rather than one inside a module that is leaving.
- **Present split S3/S4 landed** — done (`836bd2fb`; rev 7 is the base, §0.1).
- **The four in-cam-isp chain consumers get a C6 decision** (`manager.rs`, `unified_pipeline.rs`, `pipeline_builder.rs` shim, `auto_profile.rs`). These are marked core="no" in the inventory (§4/§5) — **not reachable from anw's entry points, so they do not mask the S4 measurement** — but they call `build_blocks`/`build_engine` and must compile at every step, so they migrate to `build_from` or get deleted at S5. The parent's delete-vs-keep call sets S5's scope; the rest of C6 can follow C5.
- Rebase onto latest `origin/master`; `touch` sources + scoped `cargo clean -p` per §1.10 before any gate run.

### S1 — the descriptor type lands (additive, no ABI change)

- Add `ChainRequest` to `cam-isp/src/engine.rs` (§2.1) + re-export through `contracts.rs`. No trait change; nothing calls it yet.
- Gate: `cargo fmt --all -- --check`; `cargo clippy -p cam-isp --lib --features rectifier -- -D warnings`; `cargo test -p cam-isp --lib --features rectifier --no-fail-fast`; anw check unchanged.
- Risk: none (a `pub` struct with no consumers is not dead-code-flagged in a lib).

### S2 — `build_from` on the trait + revision 7→8 (vtable slot added)

- Add `fn build_from(&mut self, req: ChainRequest) -> IspResult<()>` to `IspEngine` with default `Err(IspError::Unsupported("engine does not accept a ChainRequest yet"))`. Bump `ENGINE_ABI_REVISION` to 8 + the revision-note doc (`dynamic.rs:210-213` pattern). Add the negative handshake test per engine crate (rectifier pattern).
- Every engine `.so` rebuilds against the new cam-isp and inherits the default; anw still calls the old `build` — **zero behavior change**.
- Gate: full §3 loop — per-crate clippy `-D warnings` (all nine crates + anw), per-crate lib tests, `ORT_SKIP_DOWNLOAD=1 cargo check -p cam-isp --lib --all-features`, `cargo test --workspace --doc` both combos; the six registration entry points compile.
- Risk: low (defaulted method; no caller switches yet). The vtable change is the whole point and is fail-closed.

### S3 — engines adopt `build_from`, one commit each (order: cpu → rectifier → mnn → tract → burn → dv)

Order rationale: the two chain-less engines first (trivial, prove the shape), then the graph engines in dependency-light order, Burn and DV last (they have the most engine-specific construction and the richest test surfaces).

- Each engine overrides `build_from` per §2.4 and adds/updates its own tests to exercise the new path (mnn: a `build_from` session-build test; tract: a plan test; burn: a kind-detection test via `build_from`; dv: the classifier tests keep passing on the engine-built chain; cpu: the mode-walk test; rectifier: loaded test).
- The old `build` stays and keeps working (its tests stay green) — the old path is alive until S5.
- Gate per engine commit: that crate's clippy `-D warnings` + lib tests; the shared-target serialization rule (§1.10) — one crate family at a time, `touch` + scoped `clean -p` before each.
- Risk: medium per engine (parity is the review surface — §5 R1). A behavior-change commit gets the parallel logic review (§1.10) because each engine's construction path is semantics-adjacent even when the bytes are intended identical.

### S4 — the core switches to `build_from` (the size cut lands here)

- anw `preview.rs`: delete `build_chain`/`BuiltChain`; construct one `ChainRequest` per engine pair (profile mutations stay); call `build_from` on A and B. `profile_select.rs` test that calls `build_aux_blocks(...).len()` re-points to `has_stats()` (data-only) or an engine-side helper.
- cam-ipa `EngineManager::build`, cam-core `hal_bridge.rs` (LITE mapping, §3.2), cam-isp `pipeline/build.rs` + `manager.rs` + `auto_profile.rs` (migrate or delete per the S0 C6 decision), `anw/tests/bench_engine_backends.rs`, the anw `TrackedEngine` mock, and the four `cam-isp/src/engine.rs` probe engines.
- **Now no production code calls the old `build`.** The core's link graph stops referencing `build_blocks`/`build_aux_blocks`/`build_stats_only_blocks` + the block constructors → the ≈805 KiB group becomes linker-GC-eligible.
- **Measurement gate (the acceptance test):** device `llvm-nm` per inventory §8 before/after — `cam_isp::blocks::*`, `profile::chain`, `pipeline::types::compose`/`validation`, `onnx::proto` symbol counts; `cam_isp` total vs the 765,440 B baseline; stripped core vs 7,669,568 B. If the linker already dropped most blocks, C5's payoff is the structural win (no cross-`.so` trait objects), not bytes — record which it was.
- Gate: anw clippy `-D warnings` + lib tests; cam-ipa tests; `cargo check -p cam-core`; the full §3 loop; **device frame path per engine** (user-owned): one frame through burn/mnn/tract/cpu/dv with the new build, plus the STATS profile (StatsOnly decode) and a no-stats FUSED (FrameOnly).
- Risk: high (this is the ABI-breaking cutover; device validation is the gate).

### S5 — remove the old `build` + revision 8→9 (vtable slot removed)

- Delete `IspEngine::build` from the trait; delete every engine's old impl; migrate the remaining ~135 test/example call sites to `build_from` (mechanical: build the request, call `build_from`; hand-built-chain tests that genuinely need custom chains get a shared test-helper builder inside the owning crate, not the trait).
- Bump `ENGINE_ABI_REVISION` to 9 + doc.
- Gate: full §3 loop + `cargo check --all-targets` per crate (the test sites are the bulk); the feature matrix (`--features burn-wgpu`, `--no-default-features --features burn`, `--all-features`) per §1.10's "verify the scope CI does not".
- Risk: medium (mechanical but broad; the risk is a missed call site, which the compile gate catches — no silent-failure mode).

### S6 — (optional, separate branch) physical relocation of the chain builders

Only if the parent decides the engines should *own* the construction code, not just the build call (§0.3, §7 follow-up 2): move `profile/chain/*` + the 45 block files + pipeline compose + onnx proto out of `cam-isp` into an engine-side home (a `cam-chain` crate — needs the no-new-crates discussion — or per-engine copies for burn/dv/mnn/tract). This is a pure relocation with no ABI change (the engines' `cam-isp` edge becomes a `cam-chain` edge); it can ship independently of S1-S5 and is only worth doing after the S4 measurement proves the core win.

**Recommended execution order: S0 → S1 → S2 → S3 (cpu, rectifier, mnn, tract, burn, dv) → S4 → S5**, one branch, one device gate at S4/S5 tip; S6 a separate later decision.

## 5. Risks

| # | Risk | Assessment / mitigation |
|---|---|---|
| **R1** | **Parity: each engine's chain must produce the same output as today's shared chain.** | Mitigated by construction: engines build via the *same* `build_blocks`/`build_aux_blocks`/`build_stats_only_blocks` code (their own cam-isp copy), and the descriptor carries the *same mutated profile* the core would have passed (§2.3). The residual parity surface is engine-specific retargeting (tract/burn Primitive, mnn fused detection, dv classification) — all of which run on the engine-built chain identically to today. The existing per-engine parity tests (dv-vs-cpu `test_direct_vulkan_ahb.rs`, burn kind detection, mnn `probe_*`) exercise the new path once S3 lands. Burn is the one engine that builds its *own* canonical chain instead of the shared builder — but that is exactly what it does today via `detect_kind`, so parity is unchanged. |
| **R2** | **~135 test/example call sites construct chains directly.** | Mechanical migration at S5; the compile gate catches every missed site (no silent mode). Hand-built-chain tests that need a custom chain get a test-helper builder in the owning crate. The anw `TrackedEngine` mock and the four cam-isp probe engines migrate at S4 (they are the in-crate ones). |
| **R3** | **cam-ipa's `EngineManager`.** | `IpaConfig.profile` stays a `PipelineProfile`; only `build()` changes (construct request → `build_from`). The C ABI (`softisp_anw_*`) is unaffected. If C4 lands first (S0), cam-ipa is already out of anw and this is a standalone crate migration. |
| **R4** | **anw inspects the chain?** | It does not, beyond building it: `IspBlock` appears in anw only in `preview.rs`'s `BuiltChain` (deleted at S4) and the `TrackedEngine` test mock (`pipeline_runner/mod.rs:422,473-475`). `profile_select.rs` reads `has_stats()` (data) and one `build_aux_blocks().len()` test assertion (re-pointed). The worker never touches blocks. No chain-inspection logic is lost. |
| **R5** | **The DV unsupported-block catch-all.** | Unchanged: the classifier reads the engine-built chain (§2.4). The catch-all's inputs (`Pipeline`/WHOLE, `HdrMerge`, `YuvInput`, `NoiseEstimate`, CA-no-strength, `Int16Direct`) are all reachable from profile-built chains, and the descriptor carries the flags that produce them. The one thing to verify at S3: a WHOLE descriptor still classifies as unsupported-Pipeline (it must, or the engine silently reinterprets a chain it cannot run). |
| **R6** | **Burn's LITE-vs-FUSED kind choice + committed models.** | Burn maps descriptor → `PipelineKind` by label+stats (§2.4); the six-kind `Unsupported` error text stays. Committed generated models (build.rs) are build-time artifacts from the same canonical chains — untouched. The `FUSED_NO_STATS` app-policy refusal (`profile_select.rs:66-70`) stays in the core (it is selection, not construction). |
| **R7** | **The stats/controller contract drifts.** | The `PipelineMode` table (§2.6) is pinned by a test comparing any chain-less mapping against `derive_pipeline_mode` over all eleven consts + the `FUSED.with_stats(false)` variant; WHOLE's `Full`-not-`FrameOnly` fallback is called out explicitly because it is the non-obvious case. The controller feed (`IspFrame::aux`, `StatsFeed`, `set_stats_enabled`) is untouched. |
| **R8** | **Cross-`.so` layout during the migration window.** | Rev 8 (both methods) and rev 9 (one method) are different vtable layouts; a device running an S4-state build must not receive an S5-state core. Fail-closed registration catches it, but the deployment rule (§3.4) is: core + all engines together, always. Landing S2-S5 as one branch (one device gate) removes the intermediate-deployment question entirely. |
| **R9** | **The size win does not materialise.** | The inventory's own caveat (§0.2/§8): source reachability is an upper bound — codegen-unit granularity and vtable retention can keep neighbours the source model says are gone, and the linker may already have dropped most blocks. After S4 nothing in the core's reachable graph constructs a block (anw stops calling `build_blocks`; the four in-cam-isp consumers are core-"no"), so the subtree *should* be GC-eligible — but only the `llvm-nm` run proves it. The S4 measurement gate is the acceptance test; the structural win (R10) stands regardless. |
| **R10** | **Soundness surface (the upside risk-if-skipped).** | Today `Box<dyn IspBlock>` vtables cross the `.so` boundary (core-constructed, engine-dispatched). C5 removes that direction. If C5 is *not* done, the existing same-source guarantee must be maintained forever — every block-trait change is a latent cross-`.so` vtable change. Worth stating in the ROADMAP entry so the cut is not deprioritised as "just size". |

## 6. Compatibility invariants (the steps that must stay compatible)

1. **Registration ABI:** `EngineBox`, `RegisterEngines`, `EngineHost`, the six `softisp_*_register` symbols, names, priorities, capabilities — byte-identical.
2. **Per-frame ABI:** `ProcessParams`, `PrepareParams`, `IspFrame`, `IspAuxOutput`, `AhbBinding`, `IspIo` — untouched.
3. **Profile selection:** `parse_profile_name`, `default_profile`, `apply_override`, `profile_runs_on_engine`, `has_stats`, the eleven profile consts (LITE/MED/FUSED/WHOLE/HEAVY/PRO/TEST/UNIFIED/HDR/YUV/STATS) and their field values — untouched (the core still decides *which* chain; only *how it is built* moves).
4. **3A contract:** `IspController`, `share_controller`, `set_stats_enabled`/`stats_enabled`, the stats decode (`PipelineMode` branching), `StatsFeed` — identical outputs for identical profiles (the §2.6 table).
5. **Engine process paths:** every engine's `process`/`process_with_io`/decode is unchanged — C5 only moves the build-time input from boxes to a descriptor.
6. **Build scripts:** cam-burn's `onnx-import` model regeneration, cam-vulkan's `link_direct_vulkan` span, cam-mnn's C++ span — untouched (they consume the builders at build time, which stays in cam-isp through S5).

## 7. ROADMAP follow-ups (for the parent to record — subagent does not edit ROADMAP)

1. **C5 execution** (this design, §4 S1-S5): descriptor → `build_from` → per-engine adoption → core switch → old-path removal. *Dependencies:* C3 + C4 landed (S0); present-split S3/S4 (done, `836bd2fb`); the C6 decision on `manager.rs`/`unified_pipeline.rs`/`pipeline_builder.rs`/`auto_profile.rs`. *Unblocks:* the ≈805 KiB core cut + removal of the cross-`.so` `IspBlock` surface. *Gate:* per-engine clippy/tests + `ENGINE_ABI_REVISION` bump + device frame path per engine + the §8 `llvm-nm` measurement.
2. **Physical relocation of the chain builders** (S6, optional): decide `cam-chain` crate vs per-engine copies vs "stays in cam-isp as the engines' builder library". *Dependencies:* C5 S4 measurement (proves the core win first); the no-new-crates discussion if `cam-chain`. *Unblocks:* cam-isp shrinking below the engine-facing contract; makes "engine-owned" literal.
3. **`OutputFormat` + `ChainRequest` → `cam-types`/`cam-engine-common`** with the contracts Phase-2 move (`contracts.rs:11-13`, `BURN_CAM_ISP_DECOUPLING.md`). *Dependencies:* C5 (the descriptor's home is provisional until then); the Phase-2 plan.
4. **Device `llvm-nm` before/after C5** (inventory §8 recipe; baselines cam_isp 765,440 B, stripped core 7,669,568 B). *Dependencies:* C5 S4. This is the acceptance measurement for the size claim.
5. **cam-core `hal_bridge` custom-chain decision:** map the hand-built 9-block chain to `PipelineProfile::LITE` (recommended) or keep a custom-chain escape hatch. *Dependencies:* C5 S4. cam-core is not in the core `.so`, so this is correctness, not size.
6. **External `IspEngine::build` users:** confirm `jni`/`libcamera-ipa`/any out-of-repo consumer does not call `build` with a hand-built chain before S5 removes the slot (in-repo: verified zero — §1.2). *Dependencies:* C5 S5.
7. **CI gate for `build_from`:** add a per-engine step that exercises the descriptor path (the engine clippy/test loops already run; add the `build_from` tests to the canonical gate so a future trait change cannot silently skip an engine). *Dependencies:* C5 S3. Deliberate `ci:` change (AGENTS.md §3).
8. **DV/Burn/MNN device parity run** after S3/S4: one frame per engine + STATS (StatsOnly) + no-stats FUSED (FrameOnly), user-owned (§1.7). *Dependencies:* C5 S4.

## 8. Headline summary (report-back)

- **Descriptor shape:** `ChainRequest { profile: PipelineProfile, width, height, bayer_pattern, output_format: OutputFormat, opset_version }` — `Copy`/`Debug`/`Clone` plain data in `cam-isp/src/engine.rs` beside `ProcessParams`; `warp_block` dropped (universally `None`); `share_controller`/`set_stats_enabled`/`set_normalizes_at_input` stay setters. Profile *selection* stays in the core; the descriptor carries the already-mutated profile, so engines see identical inputs.
- **Per-engine migration order:** cpu → rectifier (chain-less, trivial) → mnn → tract (graph engines, shared builder + existing retarget/compose) → burn (own canonical chain + kind detection) → dv (shared builder + unchanged classifier). Core switches at S4; old `build` removed at S5.
- **Must stay compatible:** registration ABI (`EngineBox`/`EngineHost`/register symbols), per-frame ABI (`ProcessParams`/`IspFrame`), profile selection + consts, the 3A/stats contract (`PipelineMode` table pinned by test; WHOLE is `Full`, not `FrameOnly`), every engine's process/decode path, all build scripts.
- **ABI:** `ENGINE_ABI_REVISION` 7→8 (add `build_from` slot) and 8→9 (remove `build` slot); fail-closed handshake unchanged; recommend landing S2-S5 as one branch so the device sees only the rev-9 tip (one rebuild cycle). Every engine `.so` + core rebuilt and pushed together.
- **The win is two-fold:** ≈805 KiB (35% of cam-isp source) leaves the core's link graph at S4 (pending the `llvm-nm` confirmation), **and** the cross-`.so` `Box<dyn IspBlock>` vtable surface disappears — build-time crossing becomes plain data only.
- **Hard prerequisites:** C3 + C4 landed first (S0), present-split S3/S4 (done), and the parent's C6 decision on the four in-cam-isp chain consumers (`manager`, `unified_pipeline`, `pipeline_builder`, `auto_profile`).