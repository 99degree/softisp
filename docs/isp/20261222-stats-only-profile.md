# Stats-only profile and no-stats selection (2026-12-22)

Status: **implemented + hermetic tests written, verification pending main-agent gate**
(subagent worktree `~/worktree/stats-only-impl`, branch `agent-stats-only`;
no `cargo build/check/test/clippy` in this worktree, no device run).

Burn acceptance landed 2026-12-23 (`PipelineKind::StatsOnly`, branch
`agent-burn-stats-only`): the chain now runs on Burn's IR-IR runtime graph, and
the app's engine-compat policy accepts STATS on Burn.

## 1. Stats-only profile

`PipelineProfile::STATS` (`cam-rust/cam-isp/src/profile/mod.rs`) is a diagnostic
profile: raw frame in, statistics out, no display chain. Deliberately not in
`PipelineProfile::ALL` (that list is the display-profile enumeration).

Its chain builder is `build_stats_only_blocks(width, height, bayer)` in
`cam-rust/cam-isp/src/profile/chain.rs`. Shape:

1. the head `push_input_head` selects for the profile's flags — for `STATS` the
   gpu_split packed32 head `isp_unpack32_blc` (`use_gpu_split_head`, primitive
   opset, BLC applied in the head);
2. the `aux_hook_src` identity tap (reads the head's post-BLC CFA quad);
3. the aux blocks `build_aux_blocks` enables: the shared `StatsDownscaleBlock`
   (when the tap exceeds `stats_downscale_max`), zone stats, channel means, tone
   stats, the coarse histogram, and calibration.

No demosaic / CCM / tone / display. `pipeline_downscale_target` is forced to 0
for the aux build: there is no main-chain downscale stage, so the aux tap is
always `aux_hook_src/out`. The aux blocks are appended to the same vector; the
caller splits the head and hands the rest to `IspEngine::build` as its
`aux_blocks`, which is the shape every engine call site already uses.

Output contract: the composed graph's outputs are the stats tensors, and
`derive_pipeline_mode` returns `PipelineMode::StatsOnly` (no display block).
Engines in that mode skip the display decode and return an empty frame carrying
the stats (`IspFrame.data` is **not** pixels). `CalibrationBlock/frame` happens
to be the graph's positional output 0; StatsOnly consumers never decode it as
pixels.

## 2. Engine acceptance

| engine | STATS | FUSED_NO_STATS |
|---|---|---|
| CPU | yes (StatsOnly decode branch exists) | yes (FrameOnly) |
| MNN | yes (StatsOnly decode branch exists) | yes |
| direct_vulkan | yes (arbitrary chains) | yes |
| tract | no (conservative policy: only LITE/YUV validated) | no (fused ops) |
| Burn | yes (`PipelineKind::StatsOnly`) | kind yes, app policy still refuses |

Burn validates against the canonical profile chains
(`cam-burn/src/pipeline/kind.rs`, head + aux). The stats-only chain is now a
canonical kind, `PipelineKind::StatsOnly`: detection accepts the packed32 head
→ stats tap → aux stats blocks shape, its output contract is the five stats
tensors (`CalibrationBlock/frame`, `ZoneStatsBlock/frame`,
`ChannelMeansBlock/frame`, `ToneStatsBlock/frame`,
`CoarseHistogramBlock/frame`) with no display tensor, and
`rgb_output_index()` is `None` (a consumer must never decode the frame as
pixels). The runtime graph returns `Option<Tensor<4>>` for the display and
locates each stats tensor by name, so the stats-only contract needs no
positional special case. The no-stats FUSED chain is also a Burn kind
(`FusedNoStats`); the app policy deliberately still refuses it.

## 3. Selection

`anw/src/app/profile_select.rs` accepts, case-insensitively, via the marker file
`/sdcard/download/softisp-profile` then `SOFTISP_PROFILE` / `debug.softisp.profile`:

- `STATS` → `PipelineProfile::STATS`
- `FUSED_NO_STATS` → `PipelineProfile::FUSED.with_stats(false)`;
  `NO_STATS` is an alias for the same chain.

`profile_runs_on_engine` accepts STATS on Burn (its kind exists) and still
refuses the no-stats chain there; STATS stays refused on tract (the existing
conservative policy). A refused override logs a warning and keeps the default.
The startup dump logs the requested *name* (the profile label cannot
distinguish `FUSED` from `FUSED_NO_STATS`).

`anw/src/app/preview.rs::build_chain` routes the STATS profile through
`build_stats_only_blocks` (both ping-pong engines) and every other profile
through `build_blocks` + `build_aux_blocks`.

## 4. Tests (hermetic)

- `cam-isp` (`profile/mod.rs`):
  - `test_stats_only_chain_is_head_tap_and_stats_without_display` — head id
    `isp_unpack32_blc`, the tap, no display/demosaic/CCM/tone, every stats block
    present, no noop, `pipeline_downscale_target == 0`.
  - `test_stats_only_chain_validates_composes_and_derives_stats_mode` —
    `validate_chain` clean, `derive_pipeline_mode == StatsOnly`,
    `compose_from_vec` non-empty.
  - `test_has_stats_reflects_the_flags`.
- `cam-burn` (`pipeline/mod.rs`): `detects_the_stats_only_chain` (kind,
  output contract, `rgb_output_index() == None`, verbatim frame input) and
  `stats_only_chain_runs_without_a_display_output` (empty frame, stats queued).
- `anw` (`profile_select.rs`): name parsing (case-insensitive, `NO_STATS`
  alias), the STATS/no-stats engine matrix, and Burn accepting STATS while
  still refusing the no-stats chain.

## 5. 4K bench

`cam-rust/cam-burn/tests/bench_4k_to_fhd.rs` has no STATS-only variant. Its
`run_variant` is built around a display frame: it allocates an RGBA output AHB,
asserts the zero-copy display handoff fires every frame, and asserts the output
is FHD. A stats-only run produces no display tensor (`width == 0`, no
`GpuDisplay` handoff), so it would need a separate assertion branch for an
empty frame plus a stats-only read path; the target is also `wgpu`-only and
device-only, so it cannot be exercised here. The hermetic stats decode test
above covers the chain; a bench variant is a follow-up once it can be run on a
device.
