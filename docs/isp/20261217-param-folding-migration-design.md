# P2h step 5 — param-folding migration design (2026-12-17)

Status: **LANDED** (commits `a02bfa8c` (a) + `c27bdc2c` (b) + `07c03182` (c)
+ `af77643d` (d)). Design graduated from `.agent/briefs/folding-migration-design.md`
to `docs/isp/` per AGENTS.md §1.1; the working record lives in this file.

Graduation note: this brief was written as a read-only design (base `19c81bb8`)
and graduated on landing. What is preserved below is the design intent; the
status lines are updated to the landed state, not the design-time state.

## Shared API — `cam-engine-common/src/folding.rs` (deps: cam-types only)

Pure f32-array functions; NO tensor names/dtypes/sink detection (engines keep
detection + write plumbing, pass resolved booleans/scalars in).

| Fn | Source (MNN / Burn) | Identical today? |
|---|---|---|
| `demo_table(pattern) -> [f32;12]` | `tensors/mod.rs:49-68` / `runtime.rs:96-102` | Yes (`pattern & 3` semantics; 1=>GRBG, 2=>GBRG, 3=>BGGR, _=>RGGB) |
| `fused_demosaic_ccm(ccm, demo, wb, tone, wb_folded, tone_stage_present) -> ([f32;12],[f32;3])` | `tensors/ccm.rs:26-55` / `runtime.rs:122-151` | Yes — **trap**: `tone_stage_present` MUST be a parameter (unconditional contrast folding double-applies on fused chains where ToneBlock reads its own contrast) |
| `demosaic_wb_fold(demo, wb, apply) -> [f32;12]` | `tensors/bayer.rs:31-38` / `runtime.rs:153-160` | Yes |
| `ccm_wb_fold(ccm, demo, wb, apply) -> [f32;9]` | `tensors/bayer.rs:45-61` / `runtime.rs:164-180` | Yes (last-resort; `total > 0.0` guard) |
| `blc_normalized(blc, sensor_max) -> [f32;4]` | Burn only: `runtime.rs:213-227` | **No — MNN diverges**: MNN writes BLC RAW (`tensors/pipeline.rs:143-147`; its fused heads work in raw counts). API = Burn semantics; MNN does NOT adopt; tract adopts (drift fix) |
| `tone_scalar_set(tone, exposure_gain, input_scale) -> ToneScalars` | `tensors/tone.rs` + `defaults.rs` / `runtime.rs:229-251` | inv_gamma/contrast/brightness identical; **exposure diverges** (MNN canonical alias stays 1.0, legacy gets gain; Burn writes gain to both); **clip diverges** (MNN `input_scale`-dependent, Burn always 1.0) — engines keep their own kept values at delegation (verbatim rule); divergences documented, NOT silently unified |
| `saturation_scale(s) -> [f32;3]` | all three | Yes — `[s.clamp(0,2); 3]` |

Stays engine-side: `isp_pipeline/*` coefficients, EeBlock kernel, bayer_pattern
dtype-bound writes, `NormalizeBlock/max_val` divisor, FcsBlock gain (optional
follow-on), LSC maps, warp grid.

## Migration mapping

- **MNN** (`tensors/mod.rs:17-199`): writers delegate the MATH; keep
  alias-presence detection, binder/flush/upload cache, raw BLC, input_scale
  clip, exposure 1.0-canonical split, isp_pipeline, ToneLut slopes, warp.
  `FrameParamsBuilder` precedence unchanged.
- **Burn** (`runtime.rs:91-311`): `apply_runtime_inputs` delegates; keeps
  Inputs plumbing, RgbDownscale sizes, EeBlock, BLC via `blc_normalized`,
  clip 1.0, exposure gain, LSC. `RuntimeContext` unchanged.
- **Tract** (`overrides()` :196-262): rewritten to consume the fns; keeps
  normalizes_at_input gate, put/f32s, i32 bayer_pattern, gain-map binding,
  pin_inputs fallback. NEW: sink detection — pass plan input names into
  `overrides(p, &available)` so wb_folded/fused_ccm/primitive_demosaic/
  tone_stage compute per plan (today it's a flat HashMap with no plan knowledge).

## Tract opt-in (commit d — behavior changes)

1. **BLC** raw → `blc_normalized` — REAL fix: today `blc=[64,64,64,64]` with
   sensor_max=1023 subtracts 64 from a [0,1] frame → black/magenta; post:
   64/1023 = 0.0626 correct. Device-visible only when callers supply
   `blc_values` (tests use None/zeros → byte-identical).
2. **WB/CCM folding**: keep both alias sets + write `demo_table`/
   `demosaic_wb_fold` to `DemosaicBlock/w` when the plan lacks the WB-gains
   input; `ccm_wb_fold` last-resort only (normally inert on Primitive chains).
   WB fold is the live fix (3A WB currently never reaches the picture when
   the gains input was folded away).
3. **Tone** via `tone_scalar_set`: inv_gamma always written (1.0 fallback);
   NEW exposure alias from controller `get_effective_exposure_gain().max(0.05)`;
   NEW clip (0,1) (tract normalizes at head → Burn semantics).
4. **White level**: `sensor_max.max(1.0)`.
5. Saturation routed through `saturation_scale` (uniformity).
6. Unchanged: i32 pattern bytes; `isp_params` still not consumed for tone
   sourcing (follow-up).

**Golden interaction**: LITE chain pins+fold → expected checksum UNCHANGED
(BLC zeros identical, WB identity no-op, CCM last-resort skipped, tone folded
away) — confirmed by central verification: the LITE golden ran unchanged
(no re-fill needed; the new exposure alias lands on a tensor the pin chain
folds away). Re-fill procedure if it ever moves: pre-migration baseline run →
post run → bands must hold (mean 80–180, min 0–100, max 180–255) → every byte
delta attributable to an enumerated binding change → replace constant + update
docs. Never re-fill to make a failing test pass without attribution.

## Commits

- **(a)** `folding.rs` + hermetic tests (ported VERBATIM from MNN tensors/*;
  tests pin agreed outputs + document the 3 divergences). Gate: cam-engine-common
  clippy+tests. — landed as `a02bfa8c`.
- **(b)** MNN delegation (`tensors/{ccm,bayer,mod,tone,defaults,clip}.rs`).
  Not touched by frame-bytes-2 (owns staged.rs); rebase onto it; serialize.
  Gate: cam-isp clippy+tests (rectifier). — landed as `c27bdc2c`.
- **(c)** Burn delegation (`runtime.rs:91-311`; `blc_normalized` replaces the
  inline normalize). Gates: `runtime_graph_matches_the_generated_models`
  LITE/MED @1e-3, `channel_order_survives_the_fused_chain`, normalized-BLC test.
  HEAVY/FUSED parity #[ignore]d (stale models) — not a gate. — landed as `07c03182`.
- **(d)** tract opt-in + golden re-fill — landed as `af77643d`; adds
  cam-engine-common to cam-tract/Cargo.toml. Gate: cam-tract tests + five new
  hermetic `overrides()` unit tests (BLC normalized bytes, DemosaicBlock/w fold
  bytes, tone scalars incl. the 0.05 exposure floor, fused weights ± tone
  stage, last-resort CCM fold). The LITE golden came out unchanged, so no
  re-fill was needed (see Golden interaction).

Order: (a) → (b) ∥ (c) (serialize builds) → (d) after tract-lsc landed.
All four steps landed on master; nothing in this sequence remains pending.

## Test plan (folding.rs hermetic)

demo_table ×4 patterns (byte-exact); fused_demosaic_ccm with golden CCM
[1.1,-0.05×8] + identity demo/wb, both tone_stage values (pin the double-
application trap); demosaic_wb_fold identity + non-identity; ccm_wb_fold
weighted/total + zero-column guard; blc_normalized 64/1023, 256/4095,
sensor_max=0 → zeros; tone_scalar_set gamma 2.2 → 1/2.2, gamma 0 → 1.0, clip
pair; saturation_scale clamps. Divergences documented in the test module; API
semantics pinned to Burn's (fixed side) for BLC/clip/exposure.

## Risks

1. Bit-parity: move expressions verbatim (not re-derivations).
2. tract BLC change: device-visible for tract+blc_values runs — own commit,
   device soak.
3. Golden re-fill discipline (attribution before re-fill).
4. Feature gates: cam-engine-common always-on, no feature-gated imports.
5. Coordination: (d) waits tract-lsc; (b)/(c) rebase onto frame-bytes-2.
   (All resolved on landing: (d) landed after `agent-tract-packed` and
   `agent-tract-lsc`.)
6. Kept divergences (MNN raw BLC / input_scale clip / 1.0 canonical exposure)
   are deliberate — revisit against fused-head domain rules later, don't let
   step 5 silently unify them.
