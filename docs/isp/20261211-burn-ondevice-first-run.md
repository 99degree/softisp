# Burn engine on-device first run — log analysis (2026-12-11)

Session: reload with the rebuilt core (pushed 16:26, contains `ac2db394`
chain-match fix + `2d2a5f51` orientation replay), burn primary engine
(`55fe4bcb`), feature-vector alignment + WB guard (commits `99ca9205`,
`89b634fc`). Log: `/sdcard/download/softisp-app.log`, session starts
08:53:48 UTC (16:53:48 HKT), analysis covers through 09:10 UTC.

## 1. Previous crash — FIXED on device ✅

No `FATAL engine.build` in the new session. The app-shaped FUSED chain
(`[isp_unpack32_blc, aux_hook_src, demosaic_ccm, tone, aux_hook_out, ee,
saturation, rotate, display, stats_downscale, zone_stats, …]`) is accepted:

```
Registered engine: burn_cpu (priority=100, total=4)
Selected engine: burn_cpu (priority=100)
profile=FUSED … rotate: mode 3 (1296x970 -> 970x1296) … blocks: 19 total
```

The stale-core diagnosis in `docs/overview/ROADMAP.md` is confirmed: the
rebuilt core (with `rotate_mode()` / `is_stats_preprocess()` stripping)
builds the chain and the engine starts.

## 2. Burn pipeline runs, non-black output ✅ (with caveats)

* Frames flow at **~1.1 s/frame** (phase still labelled `mnn_inference`:
  994–1128 ms), `media_ndk_capture` ~10 ms, `present` 8–11 ms → **≈0.9 fps**
  on the CPU backend at half-res FUSED (1296×970 → rotate → 970×1296).
* Output frames are non-black: `non-black 75–100 %`, `rgb mean` nonzero.
* The guard stack is live: `CcmGuard burn` fires on every model prediction
  (51×), `AWB: B capped from 2.68 to 1.48 (CCT=5500)` proves
  `guard_awb_gains` runs in the shared-3A path.

## 3. Color divergence — strong green/cyan cast ⚠️

Output means drift from `[63,80,61]` to `[58,214,205]` (R stuck ≈50–60,
G/B climb to near-clip) while the **input is neutral and stable**
(`[capture] … mean 102–179`, sensor_max 1023). The earlier mnn session
logged neutral `[28.5,28.5,28.5]`.

### What actually gets applied (decoded from `CcmGuard burn` lines)

`sanitize_ccm` output per row, counted over the 51 predictions:

| green row OUT | count | after `validated_ccm` (÷ rowsum) |
|---|---|---|
| `[0, 0.5, 0]` | 34 | → `[0, 1, 0]` |
| `[0, 1, 0]` | 14 | unchanged |
| `[0, 1.55, -0.55]` | 3 | unchanged |

| blue row OUT | count |
|---|---|
| `[0, 0, 1]` | 36 |
| `[-0.55, 0, 1.55]` | 13 |
| `[-37.8, 0, 38.8]` (frame 1) | 1 |
| `[-0.0976, 0, 1.0976]` | 1 |

Red row is `[1,0,0]` throughout. So on **94 % of frames the applied CCM is
effectively identity** (or identity + a blue-row cross term), and the first
frame's wild matrix `[-37.8,0,38.8]` was correctly rejected by
`is_usable_ccm` (`|value| ≤ 2`) → the one-time fallback warning fired:

```
neural CCM [1,0,0 | 0,1.44,-0.44 | -37.8,0,38.8] is not neutral-preserving;
using the controller CCM, AWB and tone
```

The color path therefore reduces to: **identity CCM + neural WB
(`normalize_wb(guard_awb_gains(predicted.wb))` → `[1.09, 1, 0.83]`)**,
whereas mnn uses controller CCM (e.g. `[1.51,-0.37,-0.14 | …]`, implied
R_gain 4.87) + controller AWB. Red ends up ~4× deficient (R58 vs G214),
which matches neural R gain 1.09 vs the controller-calibrated ~4.

### Suspects eliminated

* `gains_by_plane` plane mapping — shared by burn **and** mnn
  (`cam_isp::bayer_planes`), mnn is neutral with the same helper.
* Input — raw capture means are neutral and stable; the imbalance is
  introduced in-pipeline.

### Open

* Is the deficit mostly **WB** (neural head R=1.09) or **CCM** (identity
  vs controller's red shaping)? Needs one info-level log of the applied
  `burn context` (wb + ccm) on a real scene, compared against
  `controller.get_awb_gains()` the same frame.
* G/B **climb ~4× over 25 s while input is stable** — suspected feedback:
  the shared 3A controller is updated from burn's output stats
  (`stats_enabled=true`) and features read the controller/ready slot back.
  Confirmed input-side for the histogram (raw buffer), but tone stats are
  output-side. AE/tone loop needs `exposure`/`tone` visibility to confirm.

## 4. Camera death at +31 s → 16-minute zombie state ⚠️

```
08:54:13.610 last frame presented
08:54:14–16  surface destroyed (window=false, target=false)
08:54:19.583 ERROR ACameraDevice: error 4 (ERROR_CAMERA_DEVICE),
             last frame presented 5974 ms ago
08:54:19.584 FATAL_CAMERA_ERROR set
08:54:19.637 ACameraCaptureSession: ready   (session re-opened)
08:54:25+    workers: "N polls with no frame" … 12000+ → 09:10 zombie
```

Likely trigger: the app lost visibility ~26 s in (switching to Termux to
run `shim-debug.sh reload` / talk to the agent backgrounds a NativeActivity)
→ present stops → Android's background-camera policy or the HAL kills the
device (error 4, not a graceful disconnect). **The app never recovers**:
the fatal flag latches, capture is never restarted, and even the reopened
"ready" session delivers nothing. Untested whether resume (surface
re-attach) clears it — `window` stayed `false` through 09:10, i.e. the
app was never brought back.

Open: does returning to the app recover, or is a fatal-latch restart
required? The WIP diagnostics in `anw/src/app.rs` / `anw/src/camera.rs`
(fatal-camera checking) target exactly this.

## 5. Guard defects found (latent, downstream-repaired for burn) ⚠️

1. **Diagonal floor breaks the rowsum invariant**: a healthy row
   (`[0.68,-0.12,0.23]`, sum 0.79) is row-normalized, then step 3 zeroes
   its *positive* off-diagonals, then step 4's diag floor turns it into the
   diagonal-only row `[0, 0.5, 0]` — step 6 skips diagonal-only rows
   ("preserve per-channel gain"), so the rowsum-1 invariant is lost.
   `validated_ccm` repairs it for the burn path (÷0.5 → `[0,1,0]`), but
   **`sanitize_ccm` is shared** — the controller path applies its output
   directly with no re-normalization.
2. **Step 6b (AWB feasibility scaling) runs after step 5 (magnitude
   bound)** — it can reintroduce arbitrary magnitude: the first frame's
   `[-37.8, 0, 38.8]` escaped `limit_off_diagonal` because the scale
   happened afterwards. Caught by `is_usable_ccm` for burn; not bounded for
   other callers.

## 6. Performance

burn_cpu ≈ **1.1 s/frame (0.9 fps)** at 1296×970 half-res FUSED vs the
old mnn session's 3 ms inference (but 350 ms `input_stage`). CPU backend —
burn Vulkan backend (`burn_vulkan` feature) is the intended fast path.

## Next steps

1. Confirm surface-loss trigger with the user; test resume-recovery of the
   camera fatal latch (WIP diagnostics).
2. One info-level `burn context` (applied wb/ccm/tone/exposure) on a real
   scene → split the green cast between neural WB and identity-CCM.
3. Fix the two `sanitize_ccm` guard defects (re-normalize after step 4 /
   bound step 6b) — shared code, controller path unprotected today.
4. Investigate the output-brightness feedback loop (controller updated
   from output stats).
5. Perf: burn Vulkan backend, or accept CPU for now.
