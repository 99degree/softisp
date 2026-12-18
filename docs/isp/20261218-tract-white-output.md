# tract RAW leg renders all-white (UnpackCfaBlock native head never normalizes)

Date: 2026-12-18
Status: root cause identified, fix in progress

## Symptom

On device, the tract engine's RAW Bayer preview is fully saturated:

```
[stats] worker 1 ... last 970x1296, rgb mean [255.0,255.0,255.0], max 255, non-black 100.0%
```

The Burn leg on the same app/params produces a normal image
(`rgb mean [20.3,52.4,48.4]`).

## Reproduction (host, no device)

Scratch test `app_like_params_are_not_white` in the disposable
`~/worktree/tract-bisect` checkout (pre-opt-in commit `799cf40f`):

- `PipelineProfile::LITE` with `force_input16 = true` (what anw does for tract,
  `anw/src/app/preview.rs`), `engine.set_normalizes_at_input(true)`,
- `sensor_max = 1023`, RAW16 u16 LE counts `100..399`, `PackedRgb`,
- `UnpackCfaBlock/max_val` bound to 1023.

Result: every output byte is 255. Dumping every intermediate tensor:

```
OUT 0: f32 [24]              min 1.0000 max 1.0000     (BLC/internals)
OUT 1: f32 [1,4,120,160]     min 100.0000 max 399.0000 (unpack output = raw counts)
OUT 3+: f32 ...             min 1.0000 max 1.0000     (everything downstream clips)
OUT 10 (display) i32        min -1 max -1              (0xFFFFFFFF white)
```

Same result at `799cf40f` and at master: the folding opt-in is exonerated,
the defect is pre-existing.

## Root cause

`PipelineProfile::LITE` normally composes the packed head
(`RawInputPackedBlock → UnpackBlock → NormalizeBlock → CfaBlockPacked`), but
for tract anw sets `profile.force_input16 = true`
(`anw/src/app/preview.rs`), which selects:

```
RawFloatInputBlock → UnpackCfaBlock(NativeFloat, fast_unpack, downscale 2) → ...
```

`UnpackCfaBlock::native_nodes()` emits a Cast (INT16 only) + Conv and **never
uses `{ns}/max_val`**, although `extra_inputs()` declares it (default = the
block's construction-time `sensor_max`, 65535.0). The packed path
(`packed_nodes`) does divide the even/odd lanes by `max_val` before the CFA
Conv. So the native head widens RAW16 counts to f32 and leaves them as raw
counts.

The tract engine assumes the opposite: `anw` calls
`engine.set_normalizes_at_input(!profile.normalize_at_display)` (true for
LITE), and `cam-tract`'s `overrides()` binds the white-level aliases, normalizes
BLC offsets by `sensor_max`, and writes a (0, 1) clip pair because "tract
normalizes at the head". With the frame still in counts, BLC/CCM/tone all
clip to 1.0 → white.

`ISP_WHITE_LEVEL_ALIASES` (`cam-rust/cam-isp/src/tensor_names.rs`) does not
include `UnpackCfaBlock/max_val`, so even the declared `max_val` input keeps
the block default 65535 instead of the runtime `sensor_max`.

## Fix

1. `UnpackCfaBlock::native_nodes()`: divide the widened frame by `max_val`
   before the CFA Conv, mirroring the packed path's normalization.
2. Add the native unpack's `max_val` name to the white-level aliases so the
   engines bind the runtime `sensor_max` (1023/4095) rather than 65535.
3. Update the block's node-count tests.

## Second root cause: the pin fallback froze every parameter

The first run with the graph fix still rendered wrong: the LITE golden moved
(mean 43.5) even though the golden input divides back to the same [0,1]
pattern. Reason: LITE's geometry `Resize` still breaks tract's type analysis,
and `pin_inputs` pinned *every* parameter to its block default; the optimizer
then constant-folded them, so the runtime bindings (including `max_val`)
never reached the plan. The golden's own doc had recorded this as "tone stage
NOT applied".

Fix: `pin_until_typed` tries one input at a time (integer-typed geometry
parameters first) and keeps the first pin that lets the graph type; pinning
everything remains the fallback. Result: only the geometry sizes are pinned,
and the image parameters (white level, CCM, tone, BLC) stay live.

Golden re-fill (attribution): with the parameters live, the tone stage now
applies, so the golden moved from mean 127.5 / min 0 to mean 147.33 / min 66
/ max 255; checksum `0xb8cb...` -> `0xf5b0_10a0_986b_b425`. The 0/1023 frame
keeps the head's divide exercised.

## Related observation (out of scope)

`UnpackCfaBlock::native_nodes()` also ignores the `blc_vals` / `wb_gains`
inputs it declares when `use_blc` / `use_wb` are set on a native-mode block.
No profile chain sets those combinations today (BLC/WB are separate
downstream blocks), so this brief only fixes the white-level input; the
BLC/WB native inputs are a separate gap.

## Verification

- `cargo test -p cam-isp --lib --features rectifier`
- `cargo test -p cam-tract --lib`
- device: rebuild cam-tract, push, reload, stats must show a non-white frame.
