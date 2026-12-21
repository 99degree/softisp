# Stats-only profile and no-stats selection (2026-12-22)

Status: **implemented + hermetic tests written, verification pending main-agent gate**
(subagent worktree `~/worktree/stats-only-impl`, branch `agent-stats-only`;
no `cargo build/check/test/clippy` in this worktree, no device run).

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
| Burn | no | no |

Burn validates against the canonical LITE/MED/HEAVY/FUSED chains
(`cam-burn/src/pipeline/kind.rs`, head + aux). STATS has no display output and
the no-stats chain has no aux blocks, so neither matches a canonical kind; both
are rejected with `Unsupported`. The rejection is pinned by tests
(`rejects_the_stats_only_chain_until_burn_grows_a_stats_only_kind`, and the
existing no-stats gate) so extending Burn must update them. Extending Burn is a
follow-up: a new `PipelineKind`, generated input/output metadata, and a decode
branch are needed (see `docs/performance/20261221-fused-no-stats-perf-profile.md`
§2 for the no-stats shape).

## 3. Selection

`anw/src/app/profile_select.rs` accepts, case-insensitively, via the marker file
`/sdcard/download/softisp-profile` then `SOFTISP_PROFILE` / `debug.softisp.profile`:

- `STATS` → `PipelineProfile::STATS`
- `FUSED_NO_STATS` → `PipelineProfile::FUSED.with_stats(false)`;
  `NO_STATS` is an alias for the same chain.

`profile_runs_on_engine` refuses STATS and the no-stats chain on Burn (and STATS
on tract, per the existing conservative policy). A refused override logs a
warning and keeps the default. The startup dump logs the requested *name* (the
profile label cannot distinguish `FUSED` from `FUSED_NO_STATS`).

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
- `cam-burn` (`pipeline/mod.rs`):
  `rejects_the_stats_only_chain_until_burn_grows_a_stats_only_kind`.
- `anw` (`profile_select.rs`): name parsing (case-insensitive, `NO_STATS`
  alias), the STATS/no-stats engine matrix, and Burn's non-canonical refusals.
