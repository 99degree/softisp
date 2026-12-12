# Identity / placeholder block audit

Inventory of blocks whose ONNX graph is an `Identity` (or otherwise discards
its real work), done 2026-12-12. Classification: **stub** = only `Identity`
unconditionally; **incomplete** = computes real ops but discards them or has a
malformed graph; **conditional** = `Identity` only under a neutral-parameter
guard (fine); **by design** = intentional placeholder.

Already fixed after this audit: `colorspace.rs` (all six conversions now emit
real graphs) and `bilateral.rs` (real edge-aware blend).

## Needs real work

| File | Class | Note |
|---|---|---|
| `blocks/identity.rs` `FastDemosaicBlock` | incomplete | `nodes` emits bare `Identity` although it is `BlockKind::Demosaic` with a 3-channel RGB output. |
| `blocks/laplacian_pyramid.rs` | incomplete | `Resize` nodes are emitted with a single input and no `roi`/`scales`/`sizes` (invalid ONNX); no Laplacian reconstruction stage. |
| `blocks/demosaic_interp.rs` | incomplete | Real `Conv(4×4, 1→3)` but `extra_input_defaults()` returns empty weight/bias, so the Conv has zero-length weights unless fused. |
| `blocks/unpack_bayer_fp16.rs` | incomplete | Pushes `TensorProto` constants into the **nodes** list instead of `initializers()`; only 2 of 4 channels unpacked. |
| `blocks/blc50.rs` | incomplete | `with_offsets()` stores `self.offsets` but `nodes()` never reads it; subtracts an empty `dark_frame`. |
| `blocks/watermark.rs` | incomplete | `wm_rgb` default is empty and nothing fills it, so the blend reduces to the input; `one` initializer unused. |
| `blocks/wavelet_denoise.rs` | incomplete | Emits only `AveragePool` (box blur); `sigma` unused, no wavelet decomposition/thresholding. |
| `blocks/stereo_depth.rs` | incomplete | Only `d=0` SAD computed; no disparity search or `ArgMin`, so the output is a blurred `|L−R|`, not a depth map. |
| `blocks/saturation.rs` | incomplete | Emits only `Mul(input, scale)`; not luma-preserving and `vibrance` is ignored. |

## Conditional identity (acceptable guards)

`rotate.rs` (0°/no flip), `resize.rs` (below-pixel threshold),
`super_res.rs` (single frame), `bayer_wb.rs` (unit gains),
`auto_contrast.rs` / `adaptive_downscale.rs` (neutral params → empty graph),
`bayer_demosaic.rs` / `demosaic_interp.rs` (empty input source).

## By design

`identity.rs` `IdentityBlock`, `BridgeIdentityBlock`, `plugin.rs`
(runtime model), `raw_input.rs` / `yuv_input.rs` (graph-input heads),
`pipeline_all.rs` (only speaks `isp.pipeline`).

## Fused-op shader gaps (no implementation in this repo)

`isp.ccm`, `isp.tonelut`, standalone `isp.downscale`,
`isp.unpack16_blc_normal_cfa`, `isp.unpack32_blc_normal_cfa`, `isp.normalize`,
`isp.interp`, `isp.histogram`, `isp.calibration`; `isp.tone_stats` has only a
`.spv`, no `.comp` source. Note the SPIR-V lookup table ships inside
`libMNN_Vulkan.so`, so "missing here" does not necessarily mean missing at
runtime.

`isp.colorspace`, `isp.bilateral` and `isp.wavelet_denoise` shaders exist
even though the matching Rust blocks were stubs/incomplete.

## Suggested order

1. `FastDemosaicBlock` (real demosaic).
2. `saturation.rs` (luma-preserving + vibrance) and `demosaic_interp.rs`
   (weights).
3. `laplacian_pyramid.rs` (valid `Resize` inputs + reconstruction).
4. `wavelet_denoise.rs`, `stereo_depth.rs` (algorithm completions).
5. `unpack_bayer_fp16.rs`, `blc50.rs`, `watermark.rs` (graph/initializer fixes).
