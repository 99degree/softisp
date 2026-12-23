# ISP block opset / access-pattern inventory

Read-only analysis of the chain in `cam-rust/cam-isp`, 2026-12-23 (master `4704b25a`).
Goal: what each block emits, whether it can read once / compute in cache / write once,
and how a tile/non-tile opset helper (`cam-engine-common::tiling` + `TilePlan`) should
draw its segments.

**Scope assumption.** "FUSED chain" = `PipelineProfile::FUSED`
(`profile/mod.rs:442`) with `opset_mode = 2` and `FuseStages::ALL`
(`profile/mod.rs:253`), i.e. every block that has a fused `isp.*` form emits it.
For every block I also list the primitive form (`opset_mode = 0`), because the
tile helper must handle profiles that do not fuse (`HEAVY`, `LITE`, `PRO`).

**Geometry at 2592x1940** (the reference frame):

| tensor | shape | bytes |
|---|---|---|
| full-res f32 plane (sensor space) | 1 x 2592 x 1940 | **20.11 MB** (19.18 MiB) |
| CFA quad, half-res | 4 x 1296 x 970 | 20.11 MB |
| RGB tail, half-res | 3 x 1296 x 970 | **15.09 MB** |
| one half-res plane | 1 x 1296 x 970 | **5.03 MB** |
| stats tensor at 648x485 (x2 pool) | 1 / 4 planes | 1.26 / 5.03 MB |

"Writes" below counts full-size tensors materialized by the block's node sequence,
including its own output. A block with 1 write is single-pass (read once, write once);
n > 1 writes means the sequence ping-pongs a buffer (RWRW).

---

## A. FUSED chain, in execution order

Order: `profile/chain/head.rs`, `core.rs`, `tone.rs`, `post.rs`, `display.rs` (composed at `profile/chain.rs:112-127`).

| # | block (id) | ONNX ops emitted | access | single-pass? | full-size writes / MB |
|---|---|---|---|---|---|
| 1 | head `NormalizeBlcUnpack32Cfa` (`normalize_blc_unpack32_cfa.rs:460-463`) | FUSED `isp.unpack32_blc_normal_cfa`; primitive `Cast, Div, Conv(2x2,s2), Sub` | **NEIGHBORHOOD** (2x2 conv, halo 1) + 2x shape change | fused yes; primitive no | 1 (20.1) / primitive 4 (80.5) |
| 2 | `aux_hook_src` identity (`identity.rs:130-140`) | `Identity` | POINTWISE (pure copy) | yes but useless | 1 (20.1) |
| 3 | LSC `VignettingBlock` 4ch (`vignetting.rs:338-358`; in-graph form `:222-261`) | FUSED `Mul(frame, gain_map)`; primitive `Add, Mul, Sub, Max, Div, Mul` | POINTWISE | fused yes; primitive no | 1 (20.1) / primitive 5 maps (25.2) + out (20.1) = 45.3 |
| 4 | `DemosaicCcmBlock` (`demosaic_ccm.rs:280-340`) | FUSED `isp.demosaic_ccm`; primitive `Conv(1x1,4->3), Clip` | POINTWISE (channel mix) | fused yes; primitive no | 1 (15.1) / primitive 2 (30.2) |
| 5 | `ToneBlock` (`tone.rs:171-229`) | FUSED `isp.tone`; primitive `Mul, Mul, Add, Clip, Pow` | POINTWISE | fused yes; primitive no | 1 (15.1) / primitive 5 (75.4) |
| 6 | `aux_hook_out` identity | `Identity` | POINTWISE (pure copy) | yes but useless | 1 (15.1) |
| 7 | `EeBlock` (`ee.rs:186-250`) | FUSED `isp.ee`; primitive `Conv(3x3, group=3, pad 1)` | **NEIGHBORHOOD** halo 1 | yes | 1 (15.1) |
| 8 | `SaturationBlock` (`saturation.rs:121-209`) | `Mul, ReduceSum, ReduceMax, ReduceMin, Max, Sub, Div, Sub, Mul, Add, Mul, Mul, ReduceMean, Sub, Mul, Add` (16 nodes) | POINTWISE (per-pixel channel reduce) | **NO (16)** | 16 = 4x15.1 + 12x5.03 = **120.8** |
| 9 | `DisplayBlock` (`display.rs:286-344` fused; `:472-700` primitive) | FUSED `isp.display_bgra`; primitive `Pow, Clip` (fast) or `Mul, Conv, Cast, Floor, ReduceSum, ...` | POINTWISE (per-pixel, output repack) | fused yes; primitive no | 1 packed (20.1) / primitive 2-8 (30-140) |

Note: in FUSED, `BayerWbBlock` and `CcmBlock` are **not** emitted -
`demosaic_ccm` absorbs them (`core.rs:108-130`).

### Aux stats branch (tapped at `aux_hook_src/out`, `chain.rs:154-271`)

| block | ONNX ops | access | single-pass? | materialized |
|---|---|---|---|---|
| `StatsDownscaleBlock` (`stats/downscale.rs:148`) | `AveragePool` (x2 -> 648x485, 4 planes) | **REDUCTION** | yes | 5.03 MB |
| `ZoneStatsBlock` (`stats/zone.rs:143`) | `AveragePool` (6x8 zones) | REDUCTION | yes | tiny |
| `ChannelMeansBlock` (`stats/channel_means.rs:151`) | `ReduceMean` | REDUCTION | yes | tiny |
| `ToneStatsBlock` (`stats/tone.rs:169-277`) | `Conv, ReduceMean, ReduceMin, ReduceMax, Greater, Cast, ReduceSum, Less, Cast, ReduceSum, Size, Cast, Reshape, Concat` (14) | REDUCTION | no | ~11 MB at pooled res |
| `CoarseHistogramBlock` (`stats/histogram.rs:106-205`) | `Conv` + 16x (`Less`/`Greater`/`And`) + 16x `Cast, ReduceSum` + `Concat` (~81) | REDUCTION | no | ~27 MB at pooled res |
| `CalibrationBlock` (`stats/calibration.rs:186-195`) | `Concat, Squeeze` | REDUCTION | yes | tiny |

---

## B. Blocks that only exist in non-FUSED profiles

| block | ONNX ops (primitive) | access | single-pass? | writes / MB (half-res RGB unless noted) |
|---|---|---|---|---|
| `RawInputPackedBlock` | none (graph input) | boundary | - | 0 |
| `UnpackBlock` (`unpack.rs:160-172`) | `Cast` | POINTWISE | yes | 1 (20.1, full res) |
| `NormalizeBlock` (`normalize.rs:100-115`) | `Cast, Div` | POINTWISE | no | 2 (40.2, full res) |
| `CfaBlockPacked` (`cfa.rs:140-158`) | `Conv(2x2,s2)` | NEIGHBORHOOD halo 1, 2x down | yes | 1 (20.1) |
| `BlcBlock` (`blc.rs:113-135`) | `Sub, Clip` | POINTWISE | no | 2 (40.2, full res) |
| `BayerWbBlock` (`bayer_wb.rs:126-150`) | `Mul, Clip` | POINTWISE | no | 2 (40.2 CFA quad) |
| `DemosaicBlock` (`demosaic.rs:170-188`) | `Conv(1x1,4->3)` | POINTWISE | yes | 1 (15.1) |
| `CcmBlock` (`ccm.rs:161-205`) | `Conv(1x1), Clip` | POINTWISE | no | 2 (30.2) |
| `AdaptiveDownscaleBlock` (`adaptive_downscale.rs:140-240`) | `Slice`/`Pad`, `Resize` (or `isp.downscale`) | **INDEX-REMAP** | yes-ish | 1-3 |
| `RgbDownscaleBlock` (`rgb_downscale.rs:140-170`) | `Resize` (or `isp.downscale`) | INDEX-REMAP | yes | 1 |
| `FcsBlock` (`fcs.rs:121-136`) | `Mul, Add` | POINTWISE | no | 2 (30.2) |
| `LdciBlock` (`ldci.rs:150-230`) | FUSED `isp.ldci`; primitive `AveragePool(3x3), Sub, Mul, Add` | NEIGHBORHOOD halo 1 + pointwise | fused yes; primitive no | 1 / 4 (60.4) |
| `BilateralBlock` (`bilateral.rs:122-215`) | 3x `AveragePool(5x5)`, `Sub, Mul, Mul, Exp, Mul, AveragePool, AveragePool, Add, Div` (~11) | NEIGHBORHOOD halo 2 + pointwise | no | ~11 (166) |
| tail `VignettingBlock` 3ch | `Mul` (or 6-node in-graph) | POINTWISE | yes | 1 (15.1) |
| `ColorSpaceBlock` (`colorspace.rs:142-150`, `:572-800`) | 45 nodes for RGB->HSV (`ReduceMax, Sub, Div, Less, Mul, Gather, Concat, ...`) | POINTWISE | **NO (45)** | ~45 x 5-15 MB = **~450** |
| `SharpenBlock` (`sharpen.rs:109-150`) | `AveragePool(3x3), Sub, Mul, Add` | NEIGHBORHOOD halo 1 | no | 4 (60.4) |
| `WaveletDenoiseBlock` (`wavelet_denoise.rs:136-158`) | `AveragePool(3x3)` | NEIGHBORHOOD halo 1 | yes | 1 (15.1) |
| `AutoContrastBlock` (`auto_contrast.rs:140-198`) | `Add, Sub, Mul, Add, Clip` (conditional, <=5) | POINTWISE | no | <=5 (<=75.4) |
| `RotateBlock` (`rotate.rs:180-220`) | `Transpose`, `Gather`, `Slice` per step (or `isp` GridSample) | **INDEX-REMAP** (1:1 permutation) | yes per step | 1-3 |
| display rotate (`display.rs`) | as above | INDEX-REMAP | | |

---

## 1. Maximal fuseable segments

A segment is a maximal run of consecutive blocks whose combined mapping is
shape-preserving and halo-local. A **reduction or a shape change breaks it**
(the exactness contract, `docs/performance/20261223-burn-tiled-execution-design.md:57-63`).

FUSED main chain:

```
S0  head (fused unpack32_blc_normal_cfa)         NEIGHBORHOOD, 2x shape change   -> barrier
S1  aux_hook_src Identity                       (remove; see hotspot H2)
S2  LSC Mul -> DemosaicCcm -> Tone -> EE          halo 1 (EE); rest pointwise    -> one tileable segment
S3  aux_hook_out Identity                       (remove)
S4  Saturation -> Display                        pointwise, halo 0              -> one tileable segment
```

If EE is left out, `S2a = LSC -> DemosaicCcm -> Tone` is a pure pointwise run
(halo 0) and `S2b = EE` is a one-op neighborhood segment (halo 1). Both groupings
are valid; the longer `S2` wins because all intermediates stay in cache either way,
but a longer segment amortizes the tile/stitch copies.

Aux branch (out of `aux_hook_src/out`):

```
A0 StatsDownscale (reduction) -> A1 Zone -> A2 ChannelMeans -> A3 ToneStats -> A4 Histogram -> A5 Calibration
```
Every reduction stays full-frame; they are *branches* off S1, not part of S2.

Primitive chain (HEAVY/LITE/PRO), shape-preserving part:
`Blc -> (LSC) -> BayerWb -> Demosaic -> Ccm -> Tone` is one pointwise run;
`EE`, `Bilateral`, `Sharpen`, `Wavelet`, `LDCI` each break it with their halo;
`ColorSpace`, `FCS`, `AutoContrast`, `Vignetting` are pointwise; `Rotate` and the
resizes are index-remaps.

## 2. RWRW hotspots and their single-pass rewrite

| id | current | rewrite |
|---|---|---|
| **H1 Saturation** (`saturation.rs:121-209`) | 16 nodes, 4 full RGB + 12 one-plane intermediates. Y, max, min, S, V, gain are each a separate tensor, then the final blend. | One elementwise kernel per pixel: load R,G,B once; `Y = dot(luma)`, `mx = max`, `mn = min`, `S = (mx-mn)/max(mx,eps)`, `V = 1 + vibrance*(1-S)`, `gain = scale*V`, `meanGain = scale*V` (the mean over 3 channels of a constant-per-pixel gain is the gain itself), `out = (1-meanGain)*Y + meanGain*C`. All scalars in registers; 1 read + 1 write. |
| **H2 tap Identities** (`identity.rs:130-140`, `core.rs:56-61`) | `aux_hook_src/out` and `aux_hook_out/out` are full-frame copies that survive elision only to give the stats branch a name. | Alias the tap name to the producer tensor (`GraphComposer::resolve_aliases` already does this for interface aliases) instead of inserting an `Identity` op. Zero traffic. |
| **H3 Bilateral** (`bilateral.rs:122-215`) | up to 3 box passes, then `Sub, Mul, Mul, Exp, Mul`, two more pools, `Add, Div`: ~11 full tensors. | One kernel: load the (2r+1)^2 window once, compute the box mean and the range weight from the same window, accumulate `sum(w*x)` and `sum(w)` in registers. 1 read (window) + 1 write. |
| **H4 ColorSpace** (`colorspace.rs:572-800`) | 45 nodes for RGB->HSV, each a full tensor. | One kernel per pixel (branch on which channel is max). HSV->RGB likewise. |
| **H5 Tone primitive** (`tone.rs:198-227`) | `Mul, Mul, Add, Clip, Pow` = 5 tensors. | Already `isp.tone` in FUSED; the primitive form folds into one elementwise expression. |
| **H6 AutoContrast** (`auto_contrast.rs:140-198`) | up to 5 chained pointwise nodes. | One elementwise expression. |
| **H7 head primitive** (`normalize_blc_unpack32_cfa.rs:144-171`; fused selection `head.rs:120-150`) | `Cast, Div, Conv, Sub` = 4 tensors. | FUSED already 1 op; the primitive form is one gather+normalize+blc kernel. |
| **H8 LDCI** (`ldci.rs:179-210`) | pool + 3 pointwise = 4 tensors. | One halo-1 kernel (pool in registers, then `x + (x-mean)*s`). |
| **H9 Sharpen** (`sharpen.rs:109-150`) | pool + 3 pointwise = 4 tensors. | One halo-1 kernel: `x + (x - box3(x))*s`. |
| **H10 CCM/DemosaicCcm/Blc/BayerWb/FCS** | 2 nodes each (`Conv+Clip`, `Sub+Clip`, `Mul+Clip`, `Mul+Add`). | Each is one elementwise kernel; `isp.ccm` / `isp.demosaic_ccm` already exist. |
| **H11 Display primitive** (`display.rs:461-700`) | 2-8 nodes. | FUSED `isp.display_*` is already one; the primitive path is one repack kernel. |

## 3. Recommended segment granularity for TilePlan

- **Segment = maximal halo-local, shape-preserving run between barriers.** Its
  `halo` is the sum of the radii of the neighborhood ops inside it (1 for
  EE/sharpen/LDCI/wavelet, `kernel/2` for bilateral, per-level for wavelet) -
  one halo per segment, as the design doc already states
  (`docs/performance/20261223-burn-tiled-execution-design.md:221-227`).
- **Pointwise run** (halo 0): tile at any size, bit-identical. This is the
  `S2`/`S4` case and the long tail.
- **Neighborhood run** (halo r): tile with halo r, input region clamped to the
  image so border padding sees the real edge.
- **Reduction**: never tiled (partial sums change order); full-frame. That is
  every aux block, plus any `AveragePool`/`Reduce*`-only block.
- **Index-remap**: `Rotate` is a 1:1 permutation - tile exactly by mapping output
  tiles to input tiles (`TileGrid::tile_at`, no halo). `Resize`/`AdaptiveDownscale`
  have scale-dependent support - tile only with `halo = ceil(source radius)` and
  the resize's edge rule reproduced, otherwise full-frame.
- **Shape-changing head** (`2x2` stride-2 conv): its own segment; can be tiled
  with halo 1 and a 2:1 output mapping, but since it is one fused dispatch it
  only pays under memory pressure.
- **A segment must be one fused dispatch** for tiling to pay; a multi-op
  segment that is not fused multiplies dispatches by the tile count
  (design doc `:27-34`).

## 4. Ranked by expected DRAM traffic saved (writes eliminated per frame)

At the 1296x970 RGB tail unless noted; FUSED = runs in the production profile.

| rank | block | saved writes | saved traffic (read+write) | profile |
|---|---|---|---|---|
| 1 | ColorSpace 45->1 | ~430 MB | ~860 MB | optional (off in FUSED) |
| 2 | Bilateral 11->1 | ~136 MB | ~270 MB | optional (off in FUSED) |
| 3 | Saturation 16->1 | ~106 MB | ~180-270 MB | **FUSED, always** |
| 4 | Display primitive 8->1 | up to ~120 MB | up to ~240 MB | non-FUSED only |
| 5 | Tone primitive 5->1 | 60.3 MB | ~120 MB | non-FUSED only |
| 6 | Head primitive 4->1 | 60.3 MB | ~120 MB | non-FUSED only |
| 7 | AutoContrast 5->1 | up to 60 MB | ~120 MB | optional |
| 8 | LDCI 4->1 | 45 MB | ~90 MB | non-FUSED |
| 9 | Sharpen 4->1 | 45 MB | ~90 MB | non-FUSED |
| 10 | aux_hook_src + aux_hook_out Identities | 35.2 MB | ~70 MB | **FUSED, always** |
| 11 | Blc 2->1 | 20.1 MB | ~40 MB | non-FUSED |
| 12 | BayerWb 2->1 | 20.1 MB | ~40 MB | non-FUSED |
| 13 | DemosaicCcm/CCM 2->1 | 15.1 MB | ~30 MB | non-FUSED |
| 14 | FCS 2->1 | 15.1 MB | ~30 MB | non-FUSED |

In the FUSED chain as it ships, only ranks 3 and 10 are left: Saturation (one
16-node ping-pong) and the two tap Identities. Everything else that can be
single-pass there already is. The aux reductions are small because they read the
shared x2 pooled tensor (5.03 MB) rather than the frame.
