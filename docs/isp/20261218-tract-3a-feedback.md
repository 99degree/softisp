# tract 3A feedback: stats outputs -> controller -> WB/CCM/tone

Date: 2026-12-18
Status: implemented, host tests green, device check pending

## Problem

The tract leg rendered with uncorrected sensor colour: cam-tract never read
its stats outputs back, so the shared `IspController` was never updated and
AWB gains stayed `[1, 1, 1]` with an identity CCM
(`cam-rust/cam-isp/src/control/isp.rs:179,189`). Burn and MNN both feed the
controller; tract ran blind.

## Design

- `cam-rust/cam-isp/src/control/stats_feed.rs` (new):
  `StatsFeed { zone_dims, channel_means, tone_stats, histogram, zone_stats }`
  and `IspController::feed_stats(&StatsFeed)`. This is the common mapping the
  engines used to duplicate; it is the single place that calls
  `init_zone_stats` / `update_channel_stats` / `update_tone_stats` /
  `update_histogram` / `update_zone_stats`.
- cam-tract:
  - `build()` records the output indices of `ChannelMeansBlock/frame`,
    `ZoneStatsBlock/frame`, `ToneStatsBlock/frame` and
    `CoarseHistogramBlock/frame` from the plan's outlet labels.
  - `process()` decodes them after the run (CFA planes folded to RGB through
    `bayer_planes::planes_to_rgb`, zone tensor channel-major, histogram
    normalized to fractions) and calls `feed_stats` on the shared controller.
    Results apply to the next frame, the same one-frame pipelining Burn uses.
  - `overrides()` now fills missing AWB/CCM from the controller
    (`gains_by_plane` for the four CFA gains) and takes the controller's tone
    only once tone stats were actually fed (`avg_lum_mean > 0`); caller-supplied
    params still win until then.
  - `set_stats_enabled` lets the second engine of a ping-pong pair stay out of
    the controller: anw enables stats on engine A and disables them on B, so a
    frame is never applied twice.

## Tests

- New `cam-tract` test `stats_outputs_update_the_controller`: one RAW16 frame
  through the LITE plan moves `frame_count` and initializes the zone grid.
- The LITE golden and the LSC differ test disable stats so their anchors stay
  attributable to the plan / LSC alone.
- `cam-isp` `stats_feed` unit tests: gain direction, empty feed is inert, zone
  dims initialize once.

## Verification

- `cargo test -p cam-isp --lib --features rectifier` (966 passed)
- `cargo test -p cam-tract --lib` (23 passed)
- clippy `-D warnings` clean for both crates.
- Device: rebuild core + tract, push, reload; observe AWB/CCM log values and
  the picture returning to a neutral cast.
