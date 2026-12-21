# No-stats FUSED perf profile — the normal chain without the aux stats blocks (2026-12-21)

Status: **implemented + hermetic tests written, verification pending main-agent gate** (subagent
worktree `~/worktree/stats-only-profile`, branch `agent-fused-no-stats-perf`;
no `cargo build/check/test/clippy` run in this worktree, no device run — the
GPU-time saving is a bench measurement, not a test assert). User directive
(verbatim): *"create a perf profile only do normal chain and no stats block in
aux path of the fuse profile"*.

This is the R3 mirror
(`docs/performance/20261220-tract-perf-targets.md`): engine B computes the
zone/channel/tone/histogram reduces it never reads every frame. The profile
below removes them from the graph entirely, so a bench measures the display
chain cost clean.

---

## 1. The entry point — `PipelineProfile::with_stats(bool)`

`cam-rust/cam-isp/src/profile/mod.rs`:

```rust
let profile = PipelineProfile::FUSED.with_stats(false);
let mut blocks = profile.build_blocks(target_w, sensor_h, bayer);
let head = blocks.remove(0);              // "isp_unpack32_blc"
blocks.extend(profile.build_aux_blocks(...)); // EMPTY by construction
```

`with_stats(false)` clears the four stats flags (`use_zone_stats`,
`use_channel_means`, `use_tone_stats`, `use_histogram`) and zeroes
`stats_downscale_max`. `build_aux_blocks` is flag-driven (it already skipped
`CalibrationBlock` when every flag was off — the `WHOLE` precedent at
`profile/mod.rs`), so with every flag off **and** no downscale target the aux
builder returns an empty vector at any input size. Engine/bench call sites
that unconditionally `extend` with `build_aux_blocks` compose the same
display-only chain unchanged.

`with_stats(true)` is a no-op: the method exists to turn stats OFF, and which
stats a profile carries is the profile's own declaration. The lever is
profile-generic — `PipelineProfile::LITE.with_stats(false)` is the bench's
current chain (`cam-burn/tests/bench_4k_to_fhd.rs` runs LITE) with the stats
removed, if the measurement target is the bench's exact shape.

### Design choices (and why)

- **Builder method, not a new profile const/variant.** A `FUSED_PERF` const
  would duplicate ~40 fields and drift from `FUSED`; a `PipelineKind`-style
  enum variant ripples through every profile enumeration. `with_stats`
  follows the existing `with_force_input16` / `with_use_unpack` builder
  pattern and reuses the established all-flags-off mechanism (`WHOLE`).
- **The main chain is untouched.** `build_blocks` reads no stats flag
  (verified across `profile/chain/*.rs`): the `aux_hook_src`/`aux_hook_out`
  identity taps stay in the chain as unconsumed dead-end outputs — harmless,
  because `validate_chain` checks read-tensor resolvability only, and the
  composer computes-and-drops dead ends (the R3 landing proved this on
  tract: `lite_profile_runs_without_the_stats_blocks`).
- **The 3A loop is open by design.** No stats readback means nothing to feed
  the controller — the same stance `WHOLE` documents ("a chain that pretends
  to close the 3A loop while measuring nothing is worse than one that says it
  is open"). Correct for a perf profile; never a production profile.

## 2. Engine acceptance — the Burn gate decision

Engines that compose **arbitrary chains** run the no-aux chain unchanged:

| engine | acceptance | evidence |
|---|---|---|
| CPU (`cam-isp/src/cpu.rs`) | any chain (blocks consumed for trait compat; its own SIMD pipeline runs) | `CpuEngine::build` does no validation |
| direct_vulkan (`cam-isp/src/direct_vulkan.rs`) | any chain (`DirectVulkanPlan::from_blocks`, warns on stages without a Vulkan form) | `build` reads the chain as-is |
| tract (`cam-tract`) | any chain | the R3 tests already run no-aux chains end to end |
| MNN (`cam-mnn`) | any chain (composes ONNX from the blocks; no canonical validation) | not run here — needs the MNN libs |
| **Burn** (`cam-burn`) | **rejects** | `detect_kind` matches the canonical LITE/MED/HEAVY/FUSED ids — aux blocks **included** (`pipeline/kind.rs`); a no-aux chain has fewer ids and matches nothing |

**Decision: gate Burn; flag the extension as a follow-up.** The Burn
extension is not a small honest path — it is a second engine contract:

1. a no-stats `PipelineKind` variant (`kind.rs`: `ALL` 4→5, every match arm,
   `canonical_blocks_with` semantics for the `stats_downscale_max` override);
2. no-stats input/output metadata — `PIPELINE_FUSED_INPUTS` carries the
   stats param tensors (`tone_stats_block_*`, `coarse_histogram_block_e1..e15`,
   `calibration_block_eps`) and `PIPELINE_FUSED_OUTPUTS` is
   `[CalibrationBlock/frame, saturation/output, ZoneStats..., ChannelMeans...,
   ToneStats..., CoarseHistogram...]`; `Inputs::from_blocks` requires every
   listed input to be declared by a chain block, so the no-aux chain fails
   there too. `pipeline_meta.rs` is **generated** from the committed models —
   there is no committed model for a no-stats chain, so the meta would be
   hand-written against a generated file's contract;
3. `RuntimeSession::from_blocks` prunes the composed graph to `kind.outputs()`
   (`select_graph_outputs` errors on a missing name) and `run()` decodes by
   **position** — calibration at 0, display at 1, stats at 2..5. A no-stats
   graph needs a decode branch and a no-stats `OutputTensors` form, plus the
   deferred stats readback (`pipeline/stats.rs`) handling empty stats;
4. the generated-model fallback has no model for the new kind — it must error
   explicitly rather than silently run the canonical with-stats graph (the
   silent-wrong-measurement trap: pruning fails → fallback → the bench
   measures the full chain while believing it measures the stats-free one).

That is four files of Burn contract surgery, unverifiable without a build
cycle, touching the output-position contract — the exact failure class a
parallel logic review exists for. The gate is instead **pinned by a test**
(`rejects_the_stats_free_fused_chain_until_burn_grows_a_no_stats_kind`,
`cam-burn/src/pipeline/mod.rs`), so the follow-up cannot land silently: it
must update that test together with the kind/validation change.

## 3. Tests (hermetic — CPU, no GPU/network)

- `cam-isp` (`profile/mod.rs` tests):
  - `test_with_stats_false_clears_the_stats_stages` — flags + downscale
    cleared; `build_aux_blocks` empty at 72×128, 480×640 and 2160×3840 (the
    last is where stats-enabled FUSED inserts the shared downscale); contrast
    assert that stats-enabled FUSED still builds its aux chain.
  - `test_with_stats_true_is_a_noop` — the method leaves the profile's own
    declaration intact.
  - `test_with_stats_false_keeps_the_display_chain` — main chain ids identical
    with stats on/off; head is `isp_unpack32_blc` (the production packed-INT32
    head); chain ends at `display`; no stats block id in the main chain.
  - `test_fused_no_stats_chain_validates_and_composes` — `validate_chain`
    clean with an empty aux list; `GraphComposer::compose_from_vec` emits a
    non-empty graph (the plan-level proof an engine builds).
- `cam-tract` (`engine.rs` tests):
  - `fused_profile_runs_without_the_stats_blocks` — the named entry point +
    the app's engine-facing setup; aux empty; head id asserted; plan exposes
    **zero stats outputs** (the Part A assert pattern); one synthetic smooth
    gradient frame produces a display picture — geometry (w/2, h/2), one BGRA
    word per pixel, non-black, per-channel smoothness (std > 20, rough/std <
    0.5), two frames byte-identical (no state leaked), controller at
    cold-start (frame_count 0).
- `cam-burn` (`pipeline/mod.rs` tests):
  - `rejects_the_stats_free_fused_chain_until_burn_grows_a_no_stats_kind` —
    the gate, pinned (see §2).

## 4. How to invoke from a bench

The profile is engine-agnostic; the bench wiring is the existing
`build_blocks` + `build_aux_blocks` shape with the profile swapped:

```rust
let profile = PipelineProfile::FUSED.with_stats(false);
let mut blocks = profile.build_blocks(sensor_w, sensor_h, 0);
let head = blocks.remove(0);
assert_eq!(head.id(), "isp_unpack32_blc");
blocks.extend(profile.build_aux_blocks(sensor_h as i64, sensor_w as i64)); // empty
engine.build(head, blocks, None, 21)
```

**Burn caveat (today):** `bench_4k_to_fhd` runs `BurnEngine`, which rejects
the no-aux chain (§2) — a Burn-based no-stats bench needs the flagged Burn
extension first. Until then the no-stats chain runs on tract (hermetic CPU,
the test above is the template), CPU and direct_vulkan. On-device perf
comparison options: tract wgpu (the R3 engine's own backend) or
direct_vulkan; a Burn bench variant lands with the follow-up.

## 5. Discovered follow-ups

- **Burn no-stats kind** (the §2 four-item shape) — unblocks a Burn bench
  variant of the no-stats profile.
- The bench (`cam-burn/tests/bench_4k_to_fhd.rs`) hardcodes `BurnEngine`;
  an engine-parameterised bench would let the same 4K→FHD harness measure
  tract/direct_vulkan no-stats chains today.
