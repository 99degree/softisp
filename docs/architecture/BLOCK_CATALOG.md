# Block catalog: declarative profile wiring

Investigation of `PipelineProfile::build_blocks` and how `BlockKind` can
replace the imperative stage chain with a catalog that auto-wires the best
fused block for each stage.

## Current setup

`cam-rust/cam-isp/src/profile_builder.rs` is an 852-line imperative builder:

- 21 `if self.use_*` stage decisions,
- 64 `blocks.push(...)` sites,
- 9 explicit `with_opset_mode(...)` choices,
- an `else { IdentityBlock }` placeholder at most stages so positions stay
  stable when a flag flips.

Fusion knowledge is spread across three mechanisms:

1. **`FuseStages`** (`profile.rs`): 12 boolean flags, each documented with the
   primitive blocks its fused form replaces (e.g. `unpack_blc_normal_cfa`
   replaces `RawInputPacked + Unpack + Normalize + Blc + CfaPacked`).
2. **`opset_mode`** (`Primitive` / `Custom` / `MnnIspMin`) on each block, plus
   `FuseStages::allows()`.
3. **`IspFusionPatterns`** (`pipeline/fusion_patterns.rs`): id-sequence tables
   mapping primitive sequences to fused op names.

The same decision is therefore encoded in three places, and the builder has to
keep them consistent by hand.

## Fused-capable blocks (from `custom_op_types`)

| block | fused op | replaces |
|---|---|---|
| `NormalizeBlcUnpackCfa` | `isp.unpack_blc_normal_cfa` | raw+unpack+normalize+blc+cfa |
| `NormalizeBlcUnpack16Cfa` | `isp.unpack16_blc_normal_cfa` | raw16+unpack_cfa+normalize+blc |
| `NormalizeBlcUnpack32Cfa` | `isp.unpack32_blc_normal_cfa` | raw32+... |
| `DemosaicCcmBlock` | `isp.demosaic_ccm` | demosaic + ccm (+ WB folded) |
| `CcmBlock` | `isp.ccm` | ccm |
| `ToneBlock` | `isp.tone` | tone (+ gamma) |
| `ToneLutBlock` | `isp.tonelut` | tone LUT |
| `EeBlock` | `isp.ee` | sharpen/bilateral/fcs/ldci/ee |
| `LdciBlock` | `isp.ldci` | fcs + ldci |
| `DisplayBlock` | `isp.display` | display |
| `RgbDownscaleBlock` | `isp.downscale` | tail downscale |
| `PipelineAllBlock` | `isp.pipeline` | the whole RAW chain |

## Proposed model

A declarative stage table keyed by `BlockKind`:

```rust
pub struct BuildCtx<'a> {
    pub profile: &'a PipelineProfile,
    pub width: u32,
    pub height: u32,
    pub bayer_pattern: i32,
    pub input: InputConvention, // Packed32 / Int16 / Float32 / Yuv
}

pub struct Candidate {
    /// General stage(s) this implementation provides.
    pub kinds: &'static [BlockKind],
    /// Higher wins: fused > primitive > identity placeholder.
    pub rank: u8,
    /// Whether the profile/input/opset allows it.
    pub fits: fn(&BuildCtx<'_>) -> bool,
    /// Construct the block.
    pub build: fn(&BuildCtx<'_>) -> Box<dyn IspBlock>,
}

pub struct StageTable;

impl StageTable {
    pub const STAGES: &'static [Stage] = &[ /* one per BlockKind family */ ];
    /// Best candidate for a stage, or an identity placeholder.
    pub fn select(ctx: &BuildCtx<'_>, kind: BlockKind) -> Box<dyn IspBlock>;
    /// Full chain in pipeline order.
    pub fn build(ctx: &BuildCtx<'_>) -> Vec<Box<dyn IspBlock>>;
}
```

Example entries:

```
RawInput/Unpack/Normalize/Cfa/Blc:
    rank 3  NormalizeBlcUnpack32Cfa   if input == Packed32 && profile.allows(unpack32)
    rank 3  NormalizeBlcUnpack16Cfa   if input == Int16
    rank 3  NormalizeBlcUnpackCfa     if input == Float32
    rank 1  UnpackBlock + NormalizeBlock + CfaBlockPacked + BlcBlock
Demosaic/Ccm:
    rank 3  DemosaicCcmBlock         if fuse_stages.demosaic_ccm
    rank 1  DemosaicBlock
    rank 1  CcmBlock
Ee:
    rank 3  EeBlock                  if fuse_stages.ee
    rank 2  SharpenBlock / BilateralBlock / FcsBlock / LdciBlock
```

Auto-wiring: after selection, the chain is linked by `set_input_source(prev.frame_tensor())`; stage lookup uses `kinds()` and the canonical `tensor_alias()` so a fused block satisfies a consumer written against any of its interfaces.

## Gap check (fused available but not selected)

For the FUSED profile the builder already selects the fused head,
`DemosaicCcmBlock`, fused tone and fused EE. Remaining fused candidates that
are *not* selected are intentional:

- `CcmBlock` (`isp.ccm`): CCM is folded into `isp.demosaic_ccm`.
- `ToneLutBlock`: the 7-point neural curve is not used by the FUSED chain.
- `RgbDownscaleBlock`: only when `post_ccm_downscale` is set.
- `PipelineAllBlock`: only when `whole_pipeline` is allowed.
- `DisplayBlock`: already fused in the FUSED profile.

The catalog makes these choices explicit data instead of comments, and a test
can assert the gap set so an accidental regression is visible.

## Fused statistics

The MNN opset already names fused statistics ops (`source/core/IspOpsetValidate.hpp`):

| op | shader status | contract |
|---|---|---|
| `isp.histogram` | real | planar RGB in, `uint[]` out, `nBins` uniform, atomic accumulation |
| `isp.calib_stats` | real | 1-plane in, scalar out, op = SUM/MEAN/MAX/MIN |
| `isp.zone_stats` | placeholder (copies planes) | not usable yet |
| `isp.tone_stats` | placeholder (copies planes) | not usable yet |
| `isp.stats` | placeholder (copies planes) | not usable yet |

Our individual blocks have different contracts: `CoarseHistogramBlock` emits
16 float bins (the controller consumes 16), the MNN shader accumulates into
`nBins` integer bins; `CalibrationBlock` returns several quad statistics, the
shader returns one scalar. So a fused stats block cannot simply swap the
primitive nodes for fused ops.

Plan:

- **S1** Keep the individual blocks as the reference path and the CPU
  behaviour (done: `blocks/stats/` module).
- **S2** Add a `FusedStatsBlock` that owns the stats sub-blocks and, in
  `Primitive` mode, emits exactly their nodes (graph-identical wrapper).
- **S3** In `MnnIspMin` mode, emit the MNN fused ops only where the shader
  contract matches after alignment: `isp.histogram` once the controller
  accepts its bin count/type, `isp.calib_stats` for the reduction outputs.
- **S4** Leave `zone_stats`, `tone_stats` and `stats` primitive until the MNN
  shaders implement them.
- **S5** Verify each fused op against the primitive output on device before
  enabling it in a profile.

## Plan

| ID | Item | Status | Acceptance |
|---|---|---|---|
| C1 | Add `StageTable` metadata for the 12 fused blocks (kinds, rank, fit) with no builder change | todo | table lists every `custom_op_types` block |
| C2 | Add `fused_gaps(profile)` diagnostic + test over FUSED/LITE/MED/HEAVY | todo | gap set matches the documented intentional list |
| C3 | Port the RAW head stage to the catalog and compare ids with the current builder | todo | identical chain for every profile |
| C4 | Port demosaic/ccm | todo | identical chain |
| C5 | Port tone/display/tail downscale | todo | identical chain |
| C6 | Replace `FuseStages` boolean reads with catalog selection, keeping profile fields as hints | todo | `FuseStages` becomes derived |
| C7 | Delete the imperative branches superseded by the catalog | todo | `profile_builder.rs` shrinks substantially |

Cutover rule: each port runs the old and new builders side by side and asserts
chain equality before the old branch is deleted.
