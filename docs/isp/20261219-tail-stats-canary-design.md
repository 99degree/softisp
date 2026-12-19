# Tail-stats canary — runtime pipeline-integrity check

**Status:** design only. Refined 2026-12-19 (§4.1 geometric domain handling for
rotate/flip/transpose; §6 debug-only / perf-off gating). UNVERIFIED — no code
was changed, nothing built or run; every runtime claim below is an assumption
to confirm in implementation (§1.10 doc-only worktree, no cargo commands). No
ROADMAP entry yet: the design is immature; docs graduation and a ROADMAP entry
happen when this lands with implementation.

**Date:** 2026-12-19  **Branch:** `agent-stats-canary-design` (origin/master
33154621)  **Author:** subagent (user idea, verbatim in §2)

## 1. The idea

Add a stats block at the tail of the pipeline (just before the display block,
on the final RGB) so two stat sets exist per frame: the existing early stats
(measured before/after demosaic) and the final tail stats. If they diverge
beyond what the known intermediate transforms (WB gains, CCM, tone) can
explain, the intermediate blocks / metadata / CCM are broken. Runtime
canary in production, same spirit as the cam-tract speckle guard
("tract: display output is smooth" / per-pixel-noise WARN) and the golden
checksum — but live on every frame, non-fatal.

## 2. Where the early stats live today (the decisive trace)

**Profile config.** `PipelineProfile::LITE` at
`cam-rust/cam-isp/src/profile/mod.rs:324-368` sets
`use_zone_stats: true` (:343, "zone RGB means for basic AWB"),
`use_channel_means: true` (:344, "channel means for grey-world AWB"),
`stats_downscale_max: 0` (:347, full resolution). Struct fields at :74-88;
doc comments at :921-925. MED/PRO/TEST/etc. all set the same triple (e.g.
MED :390-394, HEAVY :654-658, TEST :702-705).

**Tap point (domain = pre-demosaic raw CFA quad).** In
`profile/chain/core.rs`, `push_core_stages` pushes in this order:

1. `BlcBlock` (:29-36) — black level.
2. `IdentityBlock::new("aux_hook_src").with_tap("aux_hook_src/out")` (:40-42)
   ← THE stats tap. It sits **after BLC, before LSC** (:71-95), before
   `BayerWbBlock` (:110, when not fused into demosaic_ccm), and before
   demosaic+CCM (`DemosaicCcmBlock` :116-153 or `DemosaicBlock`+`CcmBlock`
   :127-153). So early stats are measured on the **post-BLC, pre-LSC,
   pre-WB, pre-demosaic, pre-CCM, RAW 4-plane CFA quad**, not post-demosaic
   RGB. UNVERIFIED: whether any profile applies LSC before the tap in another
   chain variant; LITE/MED do not.

**Stats blocks** (`cam-rust/cam-isp/src/blocks/stats/`):

| Block | File | Op | Output tensor | Shape |
|---|---|---|---|---|
| ZoneStatsBlock | `blocks/stats/zone.rs:41` | AveragePool(kernel=H/rows) | `ZoneStatsBlock/frame` (:161) | `[1, 4, rows, cols]` (4-plane CFA quad preserved) |
| ChannelMeansBlock | `blocks/stats/channel_means.rs:48` | ReduceMean axes [2,3] | `ChannelMeansBlock/frame` (:172) | `[1, 4]` (CFA planes; consumers fold to `[R,G,B]`) |
| ToneStatsBlock | `blocks/stats/tone.rs` | luma mean/min/max + clipped/shadows | `ToneStatsBlock/frame` | `[6]` |
| CoarseHistogramBlock | `blocks/stats/histogram.rs` | 16-bin luminance | `CoarseHistogramBlock/frame` | `[16]` |
| CalibrationBlock | `blocks/stats/calibration.rs` | AF quad stats | `CalibrationBlock/frame` | `[24]` |

When `stats_downscale_max > 0` one shared `StatsDownscaleBlock` precedes all of
them (chain.rs:202-218), reading `aux_hook_ds/out` else `aux_hook_src/out`
(:167-171). LITE uses full resolution (downscale factor 1).

**Tags/aliases.** `BlockKind::ZoneStats`/`ChannelMeans`/`ToneStats`/`Histogram`/
`Calibration` at `pipeline/block_kind.rs:45-49`; tensor aliases
`zone_stats/frame`, `channel_means/frame`, ... at :185-189.

**Composition.** `PipelineProfile::build_aux_blocks` (`profile/chain.rs:154-272`)
builds the aux blocks; callers append them to the main chain:
`anw/src/app/preview.rs:163-164`, `cam-burn/src/engine.rs:1244`,
`cam-isp/src/pipeline/block_kind.rs:344`, `cam-isp/src/manager.rs:143`,
`cam-isp/src/direct_vulkan_plan.rs:236`, plus ~30 probe tests. Graph outputs
are collected from main + aux blocks in
`pipeline/types/compose.rs:136-140` and :255-268 — aux outputs are appended
*after* the frame output so the frame keeps output index 0. UNVERIFIED exact
plan-output count anywhere ("14-output plan" in the user idea is not
independently confirmed by me).

**Consumers (plan outputs → 3A):**

- **cam-tract** (`cam-tract/src/engine.rs`): `StatsKind` enum :222-227
  (ChannelMeans, Zone, Tone, Histogram); plan wiring by ONNX label via
  `labelled_output` at :977-997 (name-keyed, **not** positional);
  `process()` at :1029-1112: `run_plan` → speckle probe at :1081-1097 (the
  exact template to mirror: non-fatal INFO/WARN after inference, first N
  frames only) → `feed_stats(&outputs, ...)` at :1103-1105 →
  `StatsFeed` → `controller.feed_stats` (:630-719).
- **cam-burn**: `pipeline/stats.rs::parse_stats` → `PipelineStats`;
  `engine.rs::update_controller` (:662-722) feeds
  `controller.update_channel_stats/tone_stats/histogram/zone_stats` plus the
  rolling `write_stats` slot; `IspAuxOutput` filled at :894-908
  (`channel_means`, `tone_stats`, `zone_stats`, `histogram`,
  `calibration_stats`, `stats_measured`).
- **cam-mnn** (`cam-isp/src/mnnengine/staged.rs`): deferred readback at
  :1065-1073 (`stats_interval` countdown), outputs read by name at
  :1184-1256 (`"ChannelMeansBlock/frame"`, `"ToneStatsBlock/frame"`,
  `"CoarseHistogramBlock/frame"`, `"ZoneStatsBlock/frame"`,
  `"CalibrationBlock/frame"`) into the controller `write_stats` slot.
- **anw** (`anw/src/app/preview.rs:157-217`): engine A builds blocks + aux
  (:163-164), `set_stats_enabled(true)` (:190) and shares one
  `IspController` with engine B (:182) which disables stats (:210).
  Bench test reads `aux.channel_means`/`tone_stats`
  (`anw/tests/bench_engine_backends.rs:168-176`).

**Per-frame transform params exist** (needed for §4): `IspParams.ccm` +
`IspParams.tone` at `cam-types/src/isp_params.rs:10-18` (identity defaults
:43-44, `identity()` at :72-73); frame metadata `wb_gains`/`awb_gains` at
`cam-types/src/frame_metadata.rs:63-66`; aux `wb_gains` at
`cam-types/src/frame.rs:86`.

**Shared helper crate:** `cam-engine-common` sits below `cam-isp`
(`cam-engine-common/src/lib.rs:1-19`: cam-types ◄── cam-engine-common ◄──
cam-isp) and already holds shared stats math at
`cam-engine-common/src/stats.rs` (re-exports `cam_types::stats`).
`cam_types::stats` module at `cam-types/src/lib.rs:24`.

## 3. Tail-stats block design

**Placement.** New block inserted in
`profile/chain.rs::build_blocks` between `push_post_ops` (:113) and
`push_display` (:114) — i.e. just before the display block, on the final RGB
tail — gated on a new profile field `use_tail_stats` (default false,
§6). It reads the tail tensor DisplayBlock consumes (input source set via
`set_input_source`, same tap mechanism as `aux_hook_src`). OPEN QUESTION:
exact tail alias name — resolve via `GraphComposer` alias table during
implementation (UNVERIFIED which alias `display/frame` maps to under fusion).

**Reuse vs new.** Reuse the existing primitives (ReduceMean for channel
means, AveragePool for zone stats — `blocks/stats/channel_means.rs` and
`zone.rs` are the templates) but a **new block file**
`blocks/stats/tail.rs` (`TailStatsBlock`) because the input domain differs
(3-plane post-tone RGB `[1,3,H,W]`, not the 4-plane CFA quad) and the output
tensor names must be distinct (`TailStatsBlock/channel_means` `[1,3]` and
`TailStatsBlock/zone_stats` `[1,3,rows,cols]`). `StatsDownscaleBlock` sharing
could extend to it, but tail is cheap (already downscaled RGB in most
profiles); keep it full tail resolution initially.

**StatsKind/label plumbing.** All three engines look up stats outputs **by
tensor name/label** — tract `labelled_output` (engine.rs:977-997), burn
`OutputTensors` by name, mnn `read_output_floats(..., name)` — so adding
tail-stats graph outputs is **additive**: no existing output index shifts
(tract finds display by label at :985-988; frame stays output 0 per
compose.rs:262-263). Plan output count grows by +1 (channel means) or +2
(plus zones) when gated on; the user's "14→15" count is UNVERIFIED.
New `StatsKind` variants (`TailChannelMeans`, `TailZone`) in tract, or a
name-keyed dispatch; burn `PipelineStats` gains `tail_channel_means` /
`tail_zone_stats`; mnn reads the two new names. `BlockKind::TailStats` tag
+ tensor alias `tail_stats/frame` in `block_kind.rs` (optional; the block can
report the two existing kind tags keyed by output name instead — open
question).

## 4. Comparison design (the hard part)

Early and final stats live in different domains:
- **Early:** raw CFA quad, pre-WB/pre-CCM/pre-tone, full or downscaled
  resolution, means are exact under box downscale; zone pattern is blurred by
  the shared downscale.
- **Tail:** post-WB/CCM/tone/post-cosmetic RGB at tail resolution.

So raw equality is wrong; WB/CCM *deliberately* change channel ratios and tone
changes luma. Recommended design:

### Primary: (b) expected-transform application

Per frame the engine knows the transform applied between the two taps:
WB gains `g = [r,g,b]`, CCM matrix `M` (3×3), tone params (gamma/contrast;
`ToneParams` isp_params.rs:10-18). Compute:

```
E      = early channel means, CFA planes folded to [R,G,B] by bayer pattern   (UNVERIFIED fold validity on pre-demosaic tap)
E'     = M · diag(g) · E        (linear-light prediction of tail means, pre-tone)
F      = tail channel means [R,G,B] (post-tone)
F̂     = linearize F with inverse tone approx (e.g. F̂ = F^(1/gamma)) if tone params available, else compare in ratio space
```

Compare **channel ratios** (tone-approx-invariant for a channel-independent
luma tone curve — UNVERIFIED) plus luma scale:

```
d_rg = |(E'.r/E'.g) − (F̂.r/F̂.g)| / (F̂.r/F̂.g)
d_bg = |(E'.b/E'.g) / (F̂.b/F̂.g) − 1|
d_luma = |sum(E') − sum(F̂)| / sum(F̂)
```

### Cross-check: (a) transform-invariant features

Zone-pattern Pearson correlation ρ between early zone means (WB/CCM-transformed)
and tail zone means per channel. CCM mixes channels but a per-channel linear
map preserves the zone-to-zone pattern shape; ρ collapse indicates a spatial
break (dead demosaic tile, warp misalign, stale tap). ρ assumes
rotation-aligned early/tail grids — see §4.1 for the rotate/flip invariant and
the normalization requirement. Also channel-order/hue relationships (e.g. grey
scenes keep r≈g≈b after WB) as a sanity check.

**Recommendation:** (b) primary, (b) alone can't catch a CCM that is wrong
but self-consistent... actually (b) catches exactly that: expected uses the
*current* WB/CCM params, so a stale/wrong CCM makes E' disagree with F. Use (a)
ρ as the spatial cross-check and grey-scene guard.

### Metric + threshold (calibration placeholders — UNVERIFIED, tune offline)

| Metric | WARN band | INFO band |
|---|---|---|
| max(d_rg, d_bg) | > 15% | 8–15% |
| d_luma | > 20% | 10–20% |
| zone ρ (per channel) | < 0.85 | 0.85–0.95 |

Skip the check on near-gray/low-contrast scenes (channel means near equal
→ ratio metric is noise-dominated; UNVERIFIED gate threshold). Both stats are
measured in the **same graph run on the same frame**, so there is **no
inter-frame exposure drift** (UNVERIFIED: confirm both stats run synchronously
per engine).

### Divergence → breakage map

| Pattern | Indicates |
|---|---|
| Channel-ratio inversion/cross (r/g ↔ b/g swap) | Wrong CCM weights, or CcmBlock applied twice / identity CCM with scene WB needed |
| Folded means off (e.g. G mean where R expected) | Bad metadata — wrong bayer pattern, plane order lie at the stats tap |
| d_luma off, ratios fine | Tone block bypassed/stuck, or exposure/gain metadata wrong |
| ρ collapse, means fine | Spatial block breakage — dead demosaic tile, warp/alignment fault, tap reading stale geometry |
| Stats frozen across frames | Dead stats block or readback failure (distinguish via `stats_measured`) |
| Per-pixel noise with healthy means | Already caught by speckle guard; canary is complementary (mean-level, not pixel-level) |

Non-fatal: log `isp_canary: WARN/INFO` with metric values, never drop the
frame (mirror speckle guard engine.rs:1081-1097).

## 4.1 Geometric domain handling (rotate/flip/transpose)

### Trace: where RotateBlock sits vs the two taps

- **Early tap** (`aux_hook_src/out`): `cam-rust/cam-isp/src/profile/chain/core.rs:40-42`,
  pushed right after `BlcBlock` (:35-36), before LSC (:71-95) and demosaic+CCM
  (:116-153). Domain: post-BLC, pre-demosaic raw CFA quad. No rotate/flip
  block exists upstream of it — `RotateBlock` is only referenced in the chain
  via `push_display` (`display.rs:16`).
- **Tail tap** (proposed `TailStatsBlock`, §3): `cam-rust/cam-isp/src/profile/chain.rs:111-114`
  — `push_post_ops` (:113) then `push_display` (:114); the tap sits between
  them, on the final RGB before the display block.
- **RotateBlock**: `cam-rust/cam-isp/src/profile/chain/display.rs:13-24` —
  `push_display` pushes `RotateBlock` first (when `rotate_mode != 0`, :13),
  then `DisplayBlock` (:26-35). RotateBlock is therefore strictly **after** the
  tail tap and **inside the DISPLAY stage**. Semantics:
  `cam-rust/cam-isp/src/profile/mod.rs:71-72` (field doc) and :920
  (`custom()` param comment): 0=none, 1=rot90, 2=rot180, 3=rot270, 4=hflip,
  5=vflip; decomposition at `blocks/rotate.rs:64-73` (1 = Transpose+HFlip,
  2 = HFlip+VFlip, 3 = Transpose+VFlip, 4 = HFlip, 5 = VFlip); modes 1/3 swap
  H/W (`rotate.rs:57-59`). RotateBlock runs on float RGB `[1,3,H,W]`
  (`rotate.rs:1-8`), before `DisplayBlock` packs the display format.
- **Head fusion fallback**: `cam-rust/cam-isp/src/profile/chain/head.rs:47-51`
  — whole-pipeline fusion (`isp.pipeline`) requires `rotate_mode == 0`;
  non-zero falls through to the per-stage chain where `push_display` inserts
  the standalone RotateBlock. Covered by
  `test_rotate_mode_falls_back_from_whole_pipeline_fusion` at
  `mod.rs:1367-1373`. All `PipelineProfile` consts set `rotate_mode: 0`
  (:342, :389, …); non-zero values only come from `custom()` callers (e.g.
  :1352 in tests).

### Invariant today (explicit — the design previously did not state it)

**Current invariant: both taps are pre-RotateBlock.** The early tap is
pre-demosaic (`core.rs:40-42`); the tail tap is between post-ops and
`push_display` (`chain.rs:113`); RotateBlock is the first block pushed inside
`push_display` (`display.rs:16-22`). So the early zone grid and the tail zone
grid live in the **same orientation domain today**: zone (r,c) names the same
sensor pixel in both stat sets, and zone-ρ between them is not confounded by
geometry. This holds for every profile const (all `rotate_mode: 0`); it can
only break if a future profile or compose path moves rotation earlier (rotate
at the head or inside `push_core_stages`) or moves the tail tap below
RotateBlock.

### Handling requirement when the invariant breaks or is uncertain

The canary must not read a geometry-induced zone-pattern collapse as a
pipeline break. Three options; **(a) primary + (b) guard, (c) fallback**:

- **(a) Normalize zone grids by `rotate_mode`/flip before ρ** — recommended.
  The profile knows `rotate_mode` at compose time (`mod.rs:72`), and rotating
  or flipping a `[rows,cols]` zone grid is a pure index permutation (no
  resampling, no interpolation error). Bring the tail grid into the early
  domain (`E = Rot⁻¹(T)`), then compare means/ρ. Cost is O(zones), negligible
  vs the graph. Applies to zone stats; global channel means are rotation
  invariant and need no normalization.
- **(b) Composition-time guard** — log/assert at chain build if the tail tap
  ever lands on a different side of RotateBlock than the early tap (e.g. a
  future `push_display` variant placing the tap after rotation), so the canary
  self-documents the assumption instead of silently comparing misaligned
  zones. Complements (a).
- **(c) Rotation-invariant comparison features** — fallback when geometry is
  unknown at canary time (e.g. an external engine): compare sorted zone-value
  distributions or per-channel histograms instead of spatial ρ; loses
  localization but is geometry-agnostic.

**Permutation sketch** (zone grid `[rows][cols]`, row-major `z = r*cols + c`;
`T` = tail grid, `E` = early grid, `T = Rot(E)`; normalize by applying the
inverse permutation to `T` — rot90⁻¹=rot270, rot180⁻¹=rot180, rot270⁻¹=rot90,
flips are self-inverse; e.g. for mode 1, `E[r][c] = T[c][rows-1-r]`):

| rotate_mode | Op (`rotate.rs:64-73`) | Forward: `T[r][c] =` | Out dims |
|-------------|------------------------|----------------------|----------|
| 1 rot90 | Transpose + HFlip | `E[rows-1-c][r]` | `[cols][rows]` |
| 2 rot180 | HFlip + VFlip | `E[rows-1-r][cols-1-c]` | `[rows][cols]` |
| 3 rot270 | Transpose + VFlip | `E[c][cols-1-r]` | `[cols][rows]` |
| 4 hflip | HFlip | `E[r][cols-1-c]` | `[rows][cols]` |
| 5 vflip | VFlip | `E[rows-1-r][c]` | `[rows][cols]` |

Modes 1/3 swap zone-grid dims — reshape before pooling or comparing.

### Demosaic-domain crossing × geometry

Early stats are the 4-plane CFA quad (`ZoneStatsBlock/frame` `[1,4,rows,cols]`,
pre-demosaic); the tail is 3-plane post-tone RGB (`[1,3,rows,cols]`). Rotation
acts on both, but differently: on the CFA side each plane's spatial layout
rotates while plane order stays locked to the bayer pattern; on the RGB side all
three channels rotate together. Plane order and spatial layout therefore change
jointly, so the comparison stays valid only in this order: **(1) channel-fold**
the early CFA planes to `[R,G,B]` per the bayer pattern (already required by the
§4 WB/CCM math; `channel_means.rs` consumers fold to `[R,G,B]`), **(2)
geometry-normalize** both grids by `rotate_mode`, then **(3)** compare ratios/ρ.
Fold and permutation are orthogonal (channel axis vs spatial axes), so folding
first keeps ρ commensurate across domains.

## 5. Where the check runs

Engine-side, after inference, like the speckle guard. The comparison math is
pure and engine-agnostic → shared helper in
`cam-engine-common/src/stats/canary.rs` (new file; crate stays always-on,
feature-free per lib.rs:1-19):

```
canary_report(early: &EarlyStats, tail: &TailStats, wb: [f32;3], ccm: [[f32;3];3], tone: ToneParams) -> CanaryReport { metric, verdict: Ok/Warn/Info, reason }
```

Call sites (each gated on its engine's stats-enabled flag and profile
`use_tail_stats`):
- **tract:** `process()` after `feed_stats` (engine.rs:1103-1105), needs WB
  gains + CCM available at prepare time (currently only `lsc_strength` +
  `exposure_gain` read at :1033-1037 — extend, UNVERIFIED).
- **burn:** `update_controller` (engine.rs:662-722) after parse_stats.
- **mnn:** `finish` (staged.rs:1141) after the deferred readback (:1151+).
- **cpu:** `cam-isp/src/cpu.rs` stats path (:316 context) if it feeds stats.

Each engine logs its own verdict; no engine change is required for the canary
to work in another engine — graph-level output names are the contract.

## 6. Gating (shared-pipeline constraint)

Opt-in, default off, mirroring `use_gpu_split_head` (profile/mod.rs:44; all
consts default false, asserted at :1575-1587 `test_gpu_split_head_defaults_false`;
head.rs ladder at :157, :235):

1. `PipelineProfile.use_tail_stats: bool` field next to the stats fields
   (mod.rs:~79, after `use_histogram`), doc comment; default `false` in every
   profile const (LITE :343-347 etc.); new test mirroring
   :1578-1587 asserting all consts + `custom()` default false.
2. Chain gate: in `build_blocks` (chain.rs:111-114) push `TailStatsBlock`
   between tone/post-ops and display only when `self.use_tail_stats`.
3. Engine readback gate: read `TailStatsBlock/...` outputs and run the canary
   only when the flag is on (name-keyed lookup → off engines unaffected).
4. Plan outputs: +1 (channel means) or +2 (with zones) when on — additive,
   existing indices stable (compose.rs:262-263). "14→15" UNVERIFIED count.

### 6.1 Debug-only / perf-off (canary is a debug tool, not a perf cost)

The canary + `TailStatsBlock` are a **debug tool**: `use_tail_stats` defaults
to `false` and every profile const sets it false (§6 item 1), so perf and
measurement runs **must keep it OFF**. With the flag off there is zero graph
change, zero extra plan outputs, and no canary math — the default pipeline is
byte-identical, as §6 states. The tail block, its extra outputs, and the
canary math only exist in the graph when the flag is on.

**Graph gate vs runtime verdict logging — intentional split:**

- **Graph gate (build/compose time):** `PipelineProfile.use_tail_stats`. The
  tail block is a graph node whose presence changes the plan output count
  (§6 item 4), so it **cannot** be a pure runtime flag; the decision is made
  when the graph is composed, not per frame.
- **Runtime verdict logging:** an env marker such as
  `SOFTISP_STATS_CANARY` (like `SOFTISP_VERBOSE`), read per frame at the
  engine call sites (§5), decides whether canary WARN/INFO verdicts are
  logged. Marker unset → no verdict logging (readback can be skipped too);
  marker set on a debug build → live per-frame canary output.

**Device convention:** enable the canary only on debug builds / with the
marker, never in perf runs; device A/B compares tail-stats on vs off across
the same frame set. The hermetic unit test
(`cam-engine-common/src/stats/canary.rs`, §7.10) exercises the canary with the
flag on — test profiles are debug-only and never ship in perf builds.

No change to default pipeline behaviour; byte-identical off.

## 7. Implementation sketch

**Touchpoints (file:level):**

1. `cam-rust/cam-isp/src/profile/mod.rs` — `use_tail_stats` field + doc
   comment + default false in all profile consts + `custom()`.
2. `cam-rust/cam-isp/src/profile/chain.rs` — push `TailStatsBlock` before
   `push_display` when gated; input source = tail alias (TBD).
3. `cam-rust/cam-isp/src/blocks/stats/tail.rs` (new) — `TailStatsBlock`:
   ReduceMean `[1,3]` + AveragePool `[1,3,rows,cols]`, graph output names
   `TailStatsBlock/channel_means`, `TailStatsBlock/zone_stats`.
4. `cam-rust/cam-isp/src/pipeline/block_kind.rs` — `BlockKind::TailStats`
   (optional) + alias `tail_stats/frame`.
5. `cam-rust/cam-engine-common/src/stats/canary.rs` (new) — pure comparison:
   metric, thresholds, verdict, reason string.
6. `cam-rust/cam-tract/src/engine.rs` — labelled_output entries for the two
   tail outputs (`StatsKind::TailChannelMeans`/`TailZone`), canary call in
   `process()` after `feed_stats`, WB/CCM params plumbing.
7. `cam-rust/cam-burn/src/pipeline/stats.rs` + `engine.rs` — `PipelineStats`
   tail fields, `update_controller` canary call.
8. `cam-rust/cam-isp/src/mnnengine/staged.rs` — read two new outputs by name,
   canary call in `finish`.
9. `cam-rust/cam-isp/src/cpu.rs` — canary call if the CPU engine feeds stats.
10. Tests: `cam-engine-common` unit tests for the pure canary function
    (identity pass / wrong-CCM trip / grey-scene skip); `cam-isp` hermetic
    CPU-engine test: build LITE+tail chain, inject wrong CCM weights (swap R/B
    rows) via `IspParams.ccm`, assert canary WARN trips; negative control:
    identity CCM → PASS. Also a profile test: gated-on chain yields exactly one
    (or two) new graph outputs, off chain unchanged.

All tests hermetic, CPU path, no MNN/GPU (per §3 "What tests need").

## 8. Risks / open questions

- Early stats tap is **pre-demosaic raw CFA quad** (core.rs:40-42), so the
  comparison crosses demosaic (spatially-varying interpolation). Channel means
  approximately survive demosaic; zone stats blur. UNVERIFIED how large the
  domain gap is in practice — calibrate thresholds on-device.
- WB/CCM availability per frame at canary time: tract only reads
  `lsc_strength`/`exposure_gain` at process() (:1033-1037); gains/CCM plumbing
  TBD.
- Tone nonlinearity: mean-space comparison is invalid under a channel-coupled
  tone curve; ratio-space primary, but strong CCM still skews ratios —
  cross-check with ρ and with linearized luma when tone params are known.
- `stats_downscale_max` downscales early stats only; tail at full resolution —
  means exact under box filter, zone ρ degraded for fine patterns.
- Exact tail tensor alias DisplayBlock consumes is UNVERIFIED; the tap may
  need a new identity pass-through like `aux_hook_src` (core.rs:38-42
  comment explains why such taps must survive elision).
- MNN: extra graph output must survive converter/session DCE handling
  (compose.rs:247-252 comment) — additive by name, but confirm output_names
  enumeration.
- Ping-pong (anw): only engine A measures; canary fires on A's frames.
- Thresholds are placeholders; false-positive analysis needs on-device scene
  data (gray walls, saturated colors, strong CCT).
- No ROADMAP entry yet; add one when implementation lands (per §1.11 task
  completion sequence).

## 9. Assumptions (all UNVERIFIED)

1. `ZoneStatsBlock`/`ChannelMeansBlock` domain at the tap is the raw 4-plane
   CFA quad (core.rs:40-42 ordering).
2. Both stat sets are computed in one graph inference per frame (no temporal
   lag).
3. Engine stats outputs are name-keyed (tract :977-997; burn by name; mnn by
   name) → additive outputs.
4. `IspParams.ccm`/`tone` and metadata `wb_gains` reflect the transforms
   actually baked into the graph this frame.
5. Tone curve is channel-independent luma (ratio-space tone-invariance).
6. `custom()` profile constructor must keep `use_tail_stats: false` (like
   `use_gpu_split_head` :1590-1592).
