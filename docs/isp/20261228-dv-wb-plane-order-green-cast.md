# DirectVulkan WB plane-order green cast (2026-12-28)

Fix `96506225` ("fix(vulkan): order AWB fallback WB gains by bayer pattern
instead of RGGB"). The device camera preview showed a strong green cast; the
root cause was a per-site gain-ordering bug in DirectVulkan's AWB fallback —
**not** the demosaic pattern, and **not** the `white_balance: false` plan flag.

All imagery analysis below is quantitative only (channel means/fractions from
ImageMagick on a local screenshot); per AGENTS.md §6 no screenshot, frame, or
imagery dump is committed or shared.

## 1. Symptom

Device run (log `/sdcard/download/softisp-app.log`, UTC timestamps): engine
`direct_vulkan_a` (priority 98 — Burn at 120 was not selected), sensor
2592x1940, CFA **GBRG** (`bayer=2`), display extent 970x1296.

A 20:16-local screenshot of the preview, cropped to the preview band
(1080x1200+0+240, excluding the app UI), measured:

| metric | value |
|---|---|
| channel means | R=111.2, **G=191.1**, B=119.2 |
| green-dominant pixels (G > R and G > B) | 70.7% |
| R>B pixels | 43.6% (R≈B, B marginally higher) |

Green ~1.7× red/blue with R≈B and no edge fringing or R/B anomaly: a uniform
channel-gain cast, not a demosaic pattern error and not scene noise.

The first hypothesis — "demosaic algo with wrong pattern" — was ruled out
before the real cause was found: the NDK header
(`NdkCameraMetadataTags.h`, `ACAMERA_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT`)
defines RGGB=0/GRBG=1/GBRG=2/BGGR=3, matching `cfa_to_bayer` in
`anw/src/camera/metadata.rs` exactly, and the GBRG demosaic weights in
`cam-rust/cam-isp/src/blocks/demosaic.rs` are correct.

## 2. Red herring: the `white_balance: false` plan flag

The engine log line shows
`DirectVulkanStages { ..., white_balance: false, ... }`. That flag is
**informational only**: it is set solely by a `BayerWb` block or a
`BayerProc`-FullProc (`cam-rust/cam-vulkan/src/plan.rs:325,401`), and the
FUSED chain emits no `BayerWbBlock` (WB is folded into the fused
`isp.demosaic_ccm` weights — `cam-rust/cam-isp/src/profile/chain/core.rs:97-111`).
It gates nothing downstream: there is no WB bit in `flags` or `config_y`
(`sys.rs:131-241`), and the fused shader applies the WB gains
**unconditionally** — `direct_vulkan/raw16_bgra.comp:240`:

```glsl
v = (v - params.blc[site]) * params.wb[site];
```

with `site = (y&1)*2 + (x&1)` (physical CFA site TL/TR/BL/BR) and the
pattern-aware colour extraction at lines 250-257. So a green cast with
`white_balance: false` means the `wb` vector itself is wrong, not that WB is
skipped.

## 3. Root cause — RGGB-hardcoded site order in the AWB fallback

Pre-fix `cam-rust/cam-vulkan/src/plan.rs:597-599`:

```rust
let wb = p
    .bayer_gains
    .or_else(|| awb.map(|g| [g[0], g[1], g[1], g[2]]));
```

`[g[0], g[1], g[1], g[2]]` is `[R, G, G, B]` — the **RGGB** per-site order —
hardcoded for every pattern. But the shader indexes `wb[site]` by the actual
CFA site, and the colour at each site depends on the sensor pattern
(`plane_channels`: RGGB=[0,1,1,2], GRBG=[1,0,2,1], GBRG=[1,2,0,1],
BGGR=[2,1,1,0]; `cam-rust/cam-engine-common/src/bayer.rs:22-33`). The
pattern-aware contract is `gains_by_plane(gains_rgb, pattern)`
(`bayer.rs:44`), which Burn (`cam-burn/src/pipeline/exec.rs:1025`), tract
(`cam-tract/src/engine.rs:736`) and MNN (`cam-mnn/src/engine/params.rs:43`)
all use.

`anw` never sets `ProcessParams.bayer_gains` (grep-verified), so the
`bayer_gains: None` → AWB-fallback path runs **every frame**, and the AWB
gains (controller `get_awb_gains()` / HAL `IspParams.wb` / per-frame
`awb_gains`, all in [R,G,B] channel order) are reordered by the hardcoded
RGGB map.

### The arithmetic on this device (GBRG, AWB ≈ [1.72, 1.0, 1.55])

| | wb per site (TL,TR,BL,BR) | effective per channel |
|---|---|---|
| correct (`gains_by_plane`, GBRG) | [G, B, R, G] = [1.0, 1.55, 1.72, 1.0] | R×1.72, G×1.0, B×1.55 → neutral |
| buggy (RGGB order) | [R, G, G, B] = [1.72, 1.0, 1.0, 1.55] | R×1.0, **G×1.635**, B×1.0 |

GBRG sites are TL=G, TR=B, BL=R, BR=G, so the buggy map puts the R gain on a
green site and the B gain on the other green site (green ends up scaled by
their average, (1.72+1.55)/2 = 1.635) while the G gain lands on the R and B
sites (leaving them unboosted). Predicted cast: **green ~1.6× hot, R≈B** —
the measured G=191/R=111/B=119 (ratios 1.72/1.08) within AWB-value uncertainty.

## 4. Cross-engine audit (is Burn/tract affected?)

No. The WB *folding* mechanism is shared and correct: Burn, tract and MNN all
call `folding::fused_demosaic_ccm` with a pattern-aware `wb_folded` detection
(`!has(BAYERWBBLOCK/BAYER_GAINS)`), and all three build the per-plane gains
with `gains_by_plane(awb, pattern)`. DirectVulkan was the only engine with the
hardcoded order — it does not use the ONNX-graph folding path at all (it has
its own stage classifier + push-constant `DvIspParams`).

## 5. Fix + regression test (`96506225`)

- `plan.rs` `params()`: the AWB fallback now reorders with
  `cam_isp::bayer_planes::gains_by_plane(&g, p.bayer_pattern)` (re-export of
  `cam_engine_common::bayer` at `cam-isp/src/lib.rs:14`; no new dependency).
  For RGGB the result is byte-identical to the old code, so only non-RGGB
  sensors change behaviour.
- New test `plan::tests::awb_fallback_orders_wb_gains_by_bayer_pattern`:
  exercises the fallback (no `bayer_gains`) with GBRG — asserts
  `wb == [1.0, 2.0, 1.5, 1.0]` for AWB `[1.5, 1.0, 2.0]` — plus the RGGB
  byte-identity case. The existing params test set `bayer_gains` explicitly
  and so bypassed the fallback, which is why the bug was never caught.
- Gate (worktree, shared target): `cargo fmt --all -- --check` ✓;
  `cargo clippy -p cam-vulkan --lib -- -D warnings` ✓;
  `cargo test -p cam-vulkan --lib` **57 passed / 0 failed** (incl. the new
  test, verified by name). Read-only logic review ran in parallel per §1.10.

### Worktree staging note

The cam-vulkan **test binary** link needs the gitignored native libs in
`cam-rust/lib/aarch64-v8a/` (`libsoftisp_vulkan.so`, `libc++_shared.so`;
`build.rs` links them on the Android target — the desktop path links
`vulkan`/`stdc++` instead). Fresh worktrees lack them; they were copied from
the main checkout (built by `anw/build.rs`). This is the known worktree
staging gap already recorded under the 2026-12-21 environment notes — the
candidate `scripts/stage-worktree-libs.sh` follow-up should cover the
cam-vulkan test-link case, not just the mnn wrapper.

## 6. Follow-ups

- **PENDING — `blc` has the same site-order class on BOTH producers** (the
  logic review refuted this doc's first assumption that caller-supplied
  `p.blc_values` was already site-ordered): `plan.rs` `params()` passes
  `p.blc_values` through unreordered into the shader's physical-site-indexed
  `blc[site]` (`raw16_bgra.comp:240`, same line as `wb[site]`), and anw's
  producer is documented channel-order — `black_level()`: "Black level per
  Bayer channel `[R, Gr, Gb, B]` reported by the sensor"
  (`anw/src/camera/mod.rs:657-658`), passed every frame
  (`anw/src/pipeline.rs:74`). On GBRG all four slots misplace when the sensor
  reports non-uniform per-channel black levels (the `isp_params` fallback
  `[i.blc.r, i.blc.gr, i.blc.gb, i.blc.b]` is channel-named too). CpuEngine
  consumes `blc_values` in channel order (`apply_blc_wb_raw`'s mapping), so
  the CPU path is right and the Vulkan path wrong on the same field. Impact
  is limited by sensors typically reporting uniform/zero black levels
  (`black_level()` returns zeros when the sensor reports none), but it is the
  same bug class on the path the device actually runs. Fix shape:
  pattern-normalise at the `plan.rs` boundary (or fix the producer) — see the
  widened ROADMAP entry.
- **PENDING — fused shaders read the pattern from the unmasked `config.y`
  word** (latent, off the FUSED path): `raw16_bgra.comp:251` compares the
  whole word to 0..3, but bits ≥2 carry `DV_Y_*` stage selectors (LDCI shift
  2, bilateral 10/18, AC 20-22, black-crush 23; `sys.rs:227-241`) — any
  selector set makes `p ≥ 4`, extraction falls to the BGGR else-branch, and
  site breaks for every pattern (RGGB included: R/B swap). FUSED is unaffected
  (all selectors false; `profile/mod.rs:453-527`), but a HEAVY/PRO chain via
  DirectVulkan would silently mis-render. Fix: `p = params.config.y & 3u` in
  the shader(s) + `.spv` regen — its own change.
- **PENDING — `ProcessParams.bayer_gains` has two incompatible cross-engine
  conventions and no doc comment** (latent API contract): physical-plane
  (TL,TR,BL,BR) in burn/tract/mnn/vulkan vs RGGB-channel `[R,Gr,Gb,B]` in
  `CpuEngine` (`cam-isp/src/cpu.rs:383-388`). Identical for RGGB, divergent
  for non-RGGB; no caller crosses engines today.
- **Device re-shoot gate (user-owned)**: rebuild + push the libs from the
  fixed master, `./shim-debug.sh reload`, re-shoot the same scene. Expected:
  the cast clears to a neutral balance under the same AWB gains. The fix is
  objectively correct regardless (the RGGB hardcode is wrong for GBRG), but
  the re-shoot is the ground truth for *this* screenshot — if the scene was
  itself green, part of the measured cast was real scene content, and a
  residual cast could also come from the `blc` site-order issue above when
  the sensor reports non-uniform per-channel black levels (the app log does
  not print the blc values, so that cannot be ruled out from the log alone).
- Observation carried from the log analysis (not addressed here): the run
  selected `direct_vulkan_a` (priority 98) over Burn (120), and AHB input
  import failed every frame (rung-4 CPU-copy fallback). Neither is required
  for the WB fix; both remain open device-path questions.

## 7. Parallel logic review (2026-12-28, §1.10) — LAND as-is

A read-only review subagent audited `96506225` against this doc's brief
before landing. Verdict **LAND as-is**: the reorder matches the physical-site
convention of all four fused shader variants (`raw16_bgra.comp:240`,
`raw16_bgra_image.comp:230`, `raw16_bgra_strided.comp:228`,
`isp_image_in.comp:221`); `plane_channels` ordering is pinned by `bayer.rs`'s
structural tests and the shader's own SpaceToDepth comment; all three AWB
sources (`p.awb_gains`, `IspParams.wb` r/g/b, `IspController::get_awb_gains`)
are `[R,G,B]` channel order; the new test genuinely fails on pre-fix code; the
sole production caller is `cam-vulkan/src/engine.rs:303`; no golden/checksum
can move. The review's findings are the first three PENDINGs of §6 (the blc
entry widened — this doc's original "presumably site-ordered" assumption is
refuted by `anw/src/camera/mod.rs:657` + `anw/src/pipeline.rs:74`, both
spot-checked by the parent).