# Direct Vulkan auxiliary statistics

Date: 2026-12-18

Follow-up to [`20261218-direct-vulkan-parity.md`](20261218-direct-vulkan-parity.md).
The direct Vulkan engine produced no `IspAuxOutput`; this record covers the first
statistics pass wired into it.

## What the fused path reports

The fused profile's aux chain (`cam-rust/cam-isp/src/profile/chain.rs`,
`build_aux_blocks`) is `StatsDownscaleBlock` → `ZoneStatsBlock` +
`ChannelMeansBlock` + `ToneStatsBlock` + `CoarseHistogramBlock` +
`CalibrationBlock`, all reading the `aux_hook_src` tap (the head's normalised
CFA quad, before lens shading and white balance). `MnnEngine` reads those
tensors back in `mnnengine/staged.rs::finish`, writes them into the controller's
rolling stats slot and rotates the 3A loop; the frame's `IspAuxOutput` carries
`stats_measured` plus timing (and calibration stats).

## What the direct engine now reports

The direct path has no intermediate RGB tensor and no ONNX graph, so the
statistics are one extra compute dispatch over the camera input plane:

- `cam-rust/cam-vulkan/direct_vulkan/stats.comp` reads one RAW sample per
  invocation, applies the head's black level and `1/sensor_max`
  normalisation, and writes:
  - a 16-bin luma histogram (global `atomicAdd`),
  - per-workgroup, per-CFA-plane fixed-point sums (12-bit,
    `DV_STATS_SLOTS = 4096` slots so a slot never overflows),
  - the measured sample count.
- `direct_vulkan.cpp` owns a host-visible/coherent stats buffer, records the
  stats dispatch in the same command buffer as the ISP dispatch (one submit,
  one fence wait), folds the plane sums on the host and copies a `DvStats`
  (`histogram[16]`, `plane_sum[4]`, `pixels`) to the caller.
- `cam-vulkan/src/sys.rs` derives the aux values from `DvStats`: plane means
  (`plane_sum / (plane_samples * 4095)`), folded `[R, G, B]` channel means
  through `bayer_planes::planes_to_rgb`, grey-world WB gains
  (`[G/R, 1, G/B]`) and the histogram fractions.
- `cam-vulkan/src/engine.rs` fills `IspFrame::aux` with `stats_measured = pixels > 0`,
  and feeds the channel means and histogram into `IspController`
  (`update_channel_stats`, `update_histogram`) under `try_lock`, closing the
  loop for the next frame's parameters.

`cam-vulkan/src/plan.rs` classifies `StatsDownscale`, `Histogram` and
`ChannelMeans` as the supported statistics stage. `ZoneStats`, `ToneStats` and
`Calibration` still have no direct form and stay in the plan's `unsupported`
list (logged, never silently dropped).

## Not covered yet

- Zone stats (multi-illuminant AWB), tone stats (AE metering) and calibration
  stats (AF).
- Focus metric, CCT and AE gain are left `None`; `IspFrame::metadata()` derives
  the remaining fields from the histogram.
- Statistics run every frame (the MNN path throttles them with
  `stats_interval`); adding the same countdown to the direct engine is a
  follow-up.
- EE is unchanged: it needs a neighbourhood pass over an RGB intermediate, and
  the 128-byte push-constant block is full, so it stays reported as
  unsupported.

## Tests

Hermetic only (no device): `cam-vulkan/src/sys.rs` checks the `DvStats` layout,
plane sample counts, histogram normalisation, the fixed-point plane means, the
Bayer RGB fold and the WB gains; `cam-vulkan/src/plan.rs` checks the stats stage
classification; `cam-vulkan/src/engine.rs` checks the aux assembly from a readback. The
shader is compiled with `glslangValidator`; the device paths stay
`#[ignore]`/`target_os = "android"`.
