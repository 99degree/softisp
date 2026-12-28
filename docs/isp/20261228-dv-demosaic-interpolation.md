# DirectVulkan interpolated demosaic — the per-cell grid fix (2026-12-28)

Fixes `66e594fc` ("feat(vulkan): interpolated demosaic in the fused ISP shader")
+ `e73d464e` ("build(vulkan): regenerate .spv/.inc"). After the green cast was
corrected (`96506225`), the device preview still showed "many small grid/tile"
colour artifacts. This removes them.

## 1. Symptom

DirectVulkan preview (GBRG sensor 2592x1940, orientation 270 → rotate_mode 3,
display extent 970x1296): a fine colour mesh over the whole frame. Quantitatively
it was *not* a colour cast (the WB fix cleared that) and not stride shear — a
regular 2-px-scale structure, which the `ee: true` laplacian stage amplifies.

## 2. Root cause — per-cell nearest-neighbour demosaic

The fused shader's demosaic is **per-cell**. At this geometry the rotate
composes through `isp_src_color` (`raw16_bgra.comp:282-304`): for rot==3 it
calls `isp_color(oh-1-oy, ox, oh, ow)` with **swapped** w/h, so
`sx = max(2592/1296, 2) = 2.0` and `sy = max(1940/970, 2) = 2.0` — a clean
uniform 2× downscale. The sampling window therefore collapses to **exactly one
2×2 Bayer cell per output pixel**, and the old extraction took one R sample, the
average of two G samples, and one B sample from that single cell:

```glsl
vec3 rgb = vec3(acc[r_site], (acc[g0] + acc[g1]) * 0.5, acc[b_site]);
```

No interpolation across cells → the three colour channels land on three
different 2×2 sensor sublattices, each exposed by ONE sample per output pixel.
That sublattice structure is the fine colour grid; the EE laplacian
(`raw16_bgra.comp:312-325`) amplifies the 2-px scale.

## 3. Fix — per-channel bilinear over the parity lattices, fused with the box

`isp_color` now has two reconstruction paths over the same snapped Bayer window:

- **Small window (`wx,wy ∈ [2,4]` — the artifact regime):** each channel is
  reconstructed by **bilinear interpolation over its CFA parity lattice(s)**.
  R and B each interpolate their single lattice (4 taps); G interpolates its two
  lattices and averages them (8 taps) — **16 taps per evaluation point**. The
  points are the window's **cell centres** (`kx = wx>>1`, `ky = wy>>1` per axis)
  and their average **is** the downscale's box/area average — interpolation and
  downscale combine in one expression, still **one dispatch**, input sampled
  directly. New helpers: `demosaic_tap` (the per-site BLC→WB→LSC correction,
  refactored out of the box path, behaviour-identical) and `site_bilinear`
  (bracketing 2×2 lattice positions, same-parity edge-replication clamping).
- **Larger window (big downscale):** the **original per-site box average** is
  kept verbatim — with ≥4 samples/site the sublattice structure is already
  area-averaged away and the exact box is the cheapest correct form. Empty /
  single-pixel windows (crop overshoot, odd-clamped edges) also stay on the box
  path (black / single-sampled exactly as before).

Mirrored byte-identically across the four fused-ISP variants (`raw16_bgra`,
`raw16_bgra_image`, `raw16_bgra_strided`, `isp_image_in`); the shared tile,
warp, CA, EE and LDCI consume the reconstructed colour unchanged, so the EE
laplacian no longer has a 2-px grid to amplify. `.spv`/`.inc` regenerated with
glslc 2026.5 (installed via Termux `shaderc`; the NDK's own glslc is x86_64-only
and unrunnable on this aarch64 device).

### Algorithm choice (quality vs perf — DirectVulkan is the perf-ceiling engine)

- **Not MHCT:** it demosaics at sensor rate with fixed 5×5 kernels; fusing with
  a 2× downscale needs demosaic-then-box (a second pass or 4× area with
  shared-memory staging), violating the one-dispatch constraint. Its kernels are
  also pattern-specific (4 patterns × 3 channels) vs runtime parities from
  `config.y`. At 2× downscale every channel already gets ≥2-tap support from the
  interpolation; MHCT's directional-G advantage shows at 1:1, not in an averaged
  preview. Comparable tap cost, no quality win here.
- **Not bicubic:** 64 taps/px for a gain that only matters at 1:1.
- **Bilinear** is the quality/compute knee. At exact scale-2 geometry half the
  16 taps have zero weight (the eval point sits on two lattices' grid lines) — a
  uniform-branch tap skip could cut loads to ~8-10/px (noted, not done).

## 4. Verification

`cargo test -p cam-vulkan --lib`: **57/0** (hermetic — the shaders are not
executed without a GPU, so this confirms no Rust regression + the `.inc`
integration compiles). `glslc` clean (exit 0, no warnings) on all four variants.
The C++ rebuilds with the regenerated `.inc`.

**Perf is the open question:** the subagent's estimate is ~1.5-2.5× slower at
this geometry (demosaic taps 4→16, ~8-10 after the zero-weight-tap optimisation),
which cuts against DirectVulkan's "perf ceiling" role. That is an *estimate*, not
a measurement — the device gate must answer it with real numbers.

## 5. Follow-ups (recorded in the ROADMAP)

- **Measure real perf on device**; if 1.5-2.5× is unacceptable for the
  perf-ceiling engine, apply the tap-skip optimisation (~8-10 taps at scale 2) or
  reconsider. DirectVulkan is test-only (`is_test_only_engine`), so this does not
  affect the normal Burn preview path.
- **Edge behaviour change (intended):** the interpolation path replicates edges
  (same-parity clamp) where the box path truncated-averaged; within ~2 sensor px
  of the border the output differs from before. Device test: no edge banding.
- **Golden/parity divergence:** any test comparing DV output pixel-exact against
  the CpuEngine fused reference (written against box demosaic) diverges at the
  CFA-sublattice level — re-baseline if it exists. Smooth-frame parity bounds
  should still hold (interpolation is also a local average).
- **Residual zippering** at high-contrast edges (if seen) → upgrade path is an
  edge-aware G (HHC/AHD) or a 3×3 separable kernel.