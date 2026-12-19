# 2026-12-19 — CCM/AWB WARN storm: root cause

## Symptom

Every ~200 ms the device log repeats:

```
WARN [awb]       CCM clamp flags=0x6 at CCT=2000 -> resetting CCT to 5500
WARN [ccm_engine] CcmGuard quad  CCT=2000 IN: [...] OUT: [...]
WARN [ccm_engine] CcmGuard stats CCT=2000 IN: [...] OUT: [...]
WARN [ccm_engine] CcmGuard burn  CCT=2000 IN: [...] OUT: [identity]
WARN [ccm_engine] CcmGuard burn  CCT=2000 IN: [...] OUT: [same]
```

with CCT pinned at 2000 and WB gains unchanged.

## Root cause

1. **Mixed units in `avg_r`/`avg_b`.** `update_channel_stats`
   (`cam-isp/src/control/awb.rs:99-101`) treats them as channel-mean EMAs,
   but `set_onnx_awb_gains` - called every frame by Burn
   (`cam-burn/src/engine.rs:559`) - overwrites them with WB *gains*
   (`cam-isp/src/control/isp.rs:307-311`, also `390-392`). `avg_g` stays a
   channel mean. `estimate_cct(avg_r/avg_g, avg_b/avg_g)` (`awb.rs:52-56`)
   then sees ratios ≈ 9.4 and 76, lands far below the curve and clamps to the
   2000 K floor (`awb.rs:55`). With true scene means the estimate would be
   ~4718 K.
2. **The reset cannot stick.** `awb.rs:80` sets `estimated_cct = 5500`, then
   `awb.rs:129-139` immediately re-estimates from the mixed averages (scene
   luminance > threshold), so `select_ccm` still runs at 2000.
3. **Flags are deterministic every frame.** `0x6` = `AWB_UNFEASIBLE` |
   `DIAGONAL_EXTREME`, accumulated by the previous sanitize passes. `0x4` is
   set by the routine spread limiter (`ccm_engine.rs:362-366`), not only by a
   real diagonal clamp.
4. **The quadratic fit is out of family at every CCT.** Its R-row spread is
   1.30 at 2000 K, 0.89 at 5500, 0.65 at 10000 vs `MAX_OFF_DIAGONAL = 0.55`
   (`ccm_engine.rs:125-133`), so the limiter fires regardless of scene.

## Log semantics

- `quad`/`stats` lines show the spread trim; `stats` sets the flags.
- `burn` line 1 is a genuine rejection (row sums 2.57/-0.51/0.67 → identity).
- `burn` line 2 is a no-op: the feasibility "fix" (`ccm_engine.rs:390-404`)
  scales a row and then normalizes it back; it still logs WARN.
- WARN is only justified for the identity fallback (rate-limited), not for
  the per-frame trim/no-op.

## Recommended fixes (priority)

1. Separate mean state from gain state for CCT estimation (or estimate from
   `1/last_rg, 1/last_bg`), removing the 2000 K pin.
2. Stop resetting CCT on the routine spread trim (`awb.rs:73-82`).
3. Fix or delete the no-op feasibility scale (`ccm_engine.rs:390-420`).
4. Downgrade/throttle logging: debug for unchanged matrices, once per CCT
   for `quad`, WARN-once-per-second for the identity fallback.
5. Optional: refit the quadratic CCM so its spread fits `MAX_OFF_DIAGONAL`,
   or raise the limit to the fit's actual ~0.9 range.

Note: fix 1 alone will not silence the log; the fit exceeds the limit at
every CCT, so 4 is required too.
