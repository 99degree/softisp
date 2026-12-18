# Direct Vulkan parity with the fused profile

Date: 2026-12-18

The direct Vulkan engine (`DirectVulkanEngine`, `cam-rust/cam-isp/src/direct_vulkan.rs`)
bypasses MNN and runs the pipeline on Vulkan directly. The app enables it with the
`direct_vulkan` feature (`anw/Cargo.toml`) and it is packaged as `libcam_vulkan.so` by
`cam-rust/cam-vulkan` (`src/ffi.rs`). This document records how it compares to the fused
MNN path (`PipelineProfile::FUSED`) and what this branch changed.

## The two paths

**Fused profile** (`PipelineProfile::FUSED`, `cam-rust/cam-isp/src/profile/mod.rs`). The
chain is built from the profile flags by `profile/chain/*.rs`; fusion-capable stages emit
custom `isp.*` ops under `BlockOpsetMode::MnnIspMin`, and MNN's Vulkan backend executes the
SPIR-V embedded in `libMNN_Vulkan.so`:

| # | stage | block / op |
|---|-------|------------|
| 1 | head | `NormalizeBlcUnpack32Cfa` → `isp.unpack32_blc_normal_cfa` (16-bit / packed variants selected by the engine's input mode) |
| 2 | stats tap | `aux_hook_src` identity |
| 3 | LSC | `VignettingBlock`, 4-plane gain map on the CFA quad |
| 4 | demosaic + WB + CCM | `DemosaicCcmBlock` → `isp.demosaic_ccm` |
| 5 | tone + gamma | `ToneBlock` (gamma 2.2) → `isp.tone` |
| 6 | stats tap | `aux_hook_out` identity |
| 7 | EE | `EeBlock` → `isp.ee` |
| 8 | saturation | `SaturationBlock` |
| 9 | display | `DisplayBlock` (BGRA) → `isp.display` |
| aux | statistics | `StatsDownscaleBlock` (→540) + `ZoneStatsBlock` + `ChannelMeansBlock` + `ToneStatsBlock` + `CoarseHistogramBlock` + `CalibrationBlock` |

Pass-through stages (`fcs`, `ldci`, bilateral, tail vignetting, colorspace, gamma,
sharpen, wavelet, auto contrast) are identities in the FUSED profile and are elided by
`GraphComposer::elide_noops`.

**Direct Vulkan engine.** It owns its own `VkDevice`, imports the camera AHB and the
display AHB (or dma_buf fds) as external memory, and runs one compute dispatch
(`cam-rust/cam-isp/direct_vulkan/direct_vulkan.cpp`, shaders `raw16_bgra*.comp`).

## Parity matrix

`yes` = implemented and produces the same stage; `partial` = approximated or limited;
`no` = not implemented.

| stage | fused | direct before | direct after |
|-------|-------|---------------|--------------|
| RAW unpack / BLC / normalise / CFA | yes | no | yes (box CFA, per-site BLC) |
| LSC | yes (gain map) | no | partial (analytic radial gain from `lsc_strength`) |
| demosaic | yes (edge-directed `isp.demosaic_ccm`) | no | partial (box footprint demosaic) |
| white balance | folded into demosaic | no | yes (per-site gains) |
| CCM | yes | no | yes (3×3) |
| tone + gamma | yes (`isp.tone`) | no | yes (exposure × contrast + brightness, 1/gamma) |
| EE | yes (`isp.ee`) | no | **no** (reported as unsupported) |
| saturation | yes | no | yes |
| display / BGRA | yes (`isp.display`) | partial (grey) | partial (BGRA / RGBA image; no other permutations) |
| output geometry | target W×H | no (output = input) | yes (box resample to `target_width`/`target_height`) |
| rotate | `RotateBlock` | no | no |
| statistics / 3A loop | yes (aux chain) | no | partial (luma histogram + channel means; see [`20261218-direct-vulkan-aux-stats.md`](20261218-direct-vulkan-aux-stats.md)) |
| FCS, LDCI, bilateral, sharpen, wavelet, colorspace, auto contrast | profile-gated | no | no |
| HDR merge, EIS warp | profile-gated | no | no |

## What changed

- `cam-rust/cam-isp/src/direct_vulkan_plan.rs` (new): `DirectVulkanPlan` reads the block
  chain the engine was built with (head plus the remaining blocks), classifies each block
  through `IspBlock::kinds()`, and
  records the stages the fused shader can apply plus the stages that have no direct-Vulkan
  form. `DirectVulkanPlan::params` turns one frame's `ProcessParams` (plus the shared
  `IspController` as fallback) into the shader parameter block. Unit-tested; no device.
- `cam-rust/cam-isp/src/direct_vulkan.rs`: `build()` now reads the chain instead of
  discarding it, warns about unsupported stages, and `process()` dispatches the ISP entry
  points with the parameter block and the target geometry.
- `cam-rust/cam-isp/src/direct_vulkan_sys.rs`: `DvIspParams` (128-byte push-constant
  payload, `#[repr(C)]`, size checked at compile time), the `DV_FLAG_*` bits, and
  `run_*_isp` wrappers around four new C entry points.
- `cam-rust/cam-isp/direct_vulkan/*.comp`: the three shaders now share one fused ISP body
  (black level, LSC, Bayer demosaic, WB, CCM, tone/gamma, saturation) next to the unchanged
  legacy grey preview. SPIR-V and the embedded `.spv.inc` headers were regenerated with
  `glslangValidator`.
- `cam-rust/cam-isp/direct_vulkan/direct_vulkan.cpp`: `DvIspParams`, `DV_FLAG_*`, the ISP
  entry points (`dv_run_ahb_isp`, `dv_run_ahb_fd_isp`, `dv_run_ahb_image_isp`,
  `dv_run_ahb_fd_image_isp`), a 128-byte push-constant range on every pipeline, and
  dispatch geometry that follows the output size. The legacy entry points keep their
  behaviour.

## Parameter block

128 bytes, the minimum `maxPushConstantsSize` every Vulkan implementation supports:

| offset | field | meaning |
|--------|-------|---------|
| 0 | `in_width`, `in_height` | camera plane geometry |
| 8 | `out_width`, `out_height` | display geometry |
| 16 | `flags` | bit 0: fused ISP; bit 1: legacy average; bit 2: legacy invert |
| 20 | `bayer_pattern` | 0 RGGB, 1 GRBG, 2 GBRG, 3 BGGR |
| 24 | `input_stride_bytes` | camera row stride (0 = tight) |
| 32 | `sensor_max` | full well |
| 36 | `blc[4]` | per CFA site |
| 52 | `wb[4]` | per CFA site |
| 68 | `ccm[9]` | row-major |
| 104 | `gamma`, `contrast`, `brightness`, `saturation` | tone |
| 120 | `lsc_strength` | radial gain at a corner |
| 124 | `exposure` | AE gain |

Per-site BLC/WB follow the existing engine convention (`ProcessParams::blc_values` /
`bayer_gains` are indexed TL, TR, BL, BR, and the default `bayer_gains` is
`[awb_r, awb_g, awb_g, awb_b]`, i.e. RGGB order).

## Known gaps

- **EE**: needs a neighbourhood pass over an RGB intermediate; the direct path is a single
  dispatch with no intermediate buffers. The plan reports it and the engine logs it.
- **Statistics / 3A**: the direct engine now computes a 16-bin luma histogram and
  CFA channel means on the GPU and feeds them to the controller. Zone stats, tone
  stats and calibration stats (and the stats-interval throttle) are still missing
  — see [`20261218-direct-vulkan-aux-stats.md`](20261218-direct-vulkan-aux-stats.md).
- **Rotate**: the display geometry does not apply `rotate_mode`.
- **Display permutations**: only the BGRA word layout (buffer) and RGBA bytes (image).
  The output image must be an RGBA8 slot; other AHB formats are not handled.
- **LSC**: analytic radial gain, not the per-frame gain map the fused block uses.
- **Demosaic**: box footprint, not edge-directed.
- **FCS/LDCI/bilateral/sharpen/wavelet/colorspace/auto-contrast/HDR/warp**: no direct
  Vulkan form.
- **Input convention**: the shaders read little-endian `u16` RAW samples (packed
  pairs or one sample per word). The FLOAT32 sensor convention (`RawFloat`,
  `force_input16`) is not handled.
- **Per-site BLC/WB**: `blc_values` and `bayer_gains` are read in the existing
  TL/TR/BL/BR site order, matching the MNN and CPU engines; the default gains are
  RGGB-ordered, so a non-RGGB sensor relies on the caller passing pattern-ordered
  values (the same pre-existing convention).
- **Display slot format**: the image output assumes an `R8G8B8A8_UNORM` AHB
  (`new_graphics` allocates exactly that); the shader writes RGBA bytes.

## Tests

- `direct_vulkan_plan.rs`: plan classification for FUSED/LITE, geometry and parameter
  folding, controller fallback.
- `direct_vulkan_sys.rs`: push-constant size (128), identity defaults, preview mapping.
- Shader SPIR-V is regenerated and checked by `glslangValidator`; device tests stay
  `#[ignore]`/`target_os = "android"` under `cam-rust/cam-isp/tests/test_direct_vulkan_*.rs`.
