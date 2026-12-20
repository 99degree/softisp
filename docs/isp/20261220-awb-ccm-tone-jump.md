# 2026-12-20 — AWB/CCM/tone jumping: root-cause record

Read-only investigation of the on-device report ("awb and tone ccm are
jumping"). Device log evidence: `exposure 2.9–9.1`, `gain 1.16–2.26`,
`bayer R 0.276–0.72`, `ccm` toggling identity ↔ `[~1.08, 0, −0.08]`,
`tone c 0.96–1.11`, `hist` pinned at 4.00 with `hl 0.000`, repeated
`CCM clamp flags=0x4 ... resetting CCT to 5500`.

## Data flow facts

- Two ISP engines run ping-pong per worker and **share one
  `IspController`** (`preview.rs:204-235`; `share_controller` at `:214`,
  `:234`). Engine A has stats enabled, engine B disabled (`:215`, `:235`),
  but **B still runs its own rectifier instance and still writes
  `set_onnx_awb_gains`/`set_onnx_ccm` to the shared controller**
  (`cam-burn/src/engine.rs:824`, `:571-573`, `isp.rs:311-316,354-373`).
- Stats are applied **one frame late by design** (`engine.rs:812-816`,
  `exec.rs:472-487`), read by a deferred thread (one in flight,
  `exec.rs:896-939`), and `PipelineStats` carries **no frame id,
  timestamp or sequence** (`runtime.rs:75-91`) - the pairing cannot be
  attributed or age-checked. The drain keeps only the newest readback
  (`exec.rs:480-482`), so the applied sequence is an irregular
  subsequence, not a fixed delay.
- A real 2-frame alternation exists one level up: two engines, one
  controller, each with its own rectifier cache, both pushing parameters
  every frame.

## Ranked causes

1. **CCM sanitizer discontinuity + `0x4` CCT-reset limit cycle (most
   likely single cause).** The model CCM is out of family every frame
   (rows summing ~0 or negative diagonals); `sanitize_ccm`
   (`ccm_engine.rs:185-213,333-403`) repairs it by hard fallback (identity
   for a row with sum < 0.5) or by normalization + R−B forcing
   (`[1.086,0,-0.086]`). `clamp_shape` raises `CCM_DIAGONAL_EXTREME = 0x4`
   on any diagonal clamp (`:199-211,377-380`); `awb.rs:73-84` consumes it by
   resetting CCT to 5500; CCT 5500 is a rectifier input
   (`features.rs:69-72,80`), which changes the model CCM, which clamps
   again - a closed loop. The logged IN/OUT arithmetic reproduces both
   repairs exactly.
2. **The model CCM is never rejected.** `validated_ccm`/`is_usable_ccm`
   (`engine.rs:1407-1434`, `:585-589`) run on the **already sanitized**
   matrix, so they always pass and the neural branch always wins over the
   rule-based CCM.
3. **`scene_change` disables smoothing (noise amplifier).**
   `scene_change = max|Δmean|/max_prev` (`awb.rs:86-95`) is used as an
   alpha floor for AWB (`:25-32,110`) and tone/AE (`tone.rs:46`) and forces
   a stats readback every frame (`exec.rs:898-901`). Tens-of-percent mean
   changes between samples raise alpha to 1.
4. **Two engines, one controller.** B writes WB/CCM/clamp flags despite
   stats being disabled, so consecutive frames alternate between two model
   trajectories while stats updates land only on A's frames.
5. **Histogram gain pinned at 4.0 by the pre-gain tap.**
   `update_histogram` (`exposure.rs:35-55`) reads a histogram measured
   **pre-gain** right after black subtraction (`chain.rs:167-171`,
   `core.rs:38-42`). In a dark scene the shadow branch (`shadow_ratio >
   0.30`) is permanently active, so the decay never runs and gain sits at
   its 4.0 clamp - an open loop that exposure cannot brighten.
6. **AE has two conflicting pulls and an open-loop target.**
   `tone.rs:54-58` (target 0.18) and `:71-77` (target `0.35(1-e^-8m)`,
   capped by `max_gain ≈ 1.07`), then the slew limit at `:139-143`;
   `update_lum` is also pre-gain.
7. **Unlabeled, stale, irregular stats pairing** (see facts above).
8. **Real input variation is part of the wander.** The raw capture mean
   varies (134.8-166.5 in the current log), and no code applies softisp AE
   to the sensor (`compute_exposure` is only called in `cpu.rs:335`).

## Fix shapes

1. Don't feed the sanitized matrix back into the EMA state; make the repair
   continuous (blend toward a valid sum); only let `0x4` from the
   rule-based `select_ccm` reset CCT.
2. Validate the raw model CCM before sanitizing; keep the controller CCM on
   failure and log once.
3. Cap the scene-change alpha floor for AWB/CCM, or require persistence
   over 2-3 frames; compute the trend from an EMA of means.
4. Give engine B a consume-only flag (no `predict`/`set_onnx_*`), or share
   one rectifier.
5. Drive the histogram control from a post-gain signal (tone/output tap) or
   fold `exposure_gain` into the comparison; cap the shadow boost when
   already above target.
6. One AE target and one update per frame; measure the controlled
   (post-gain) quantity.
7. Carry the capture sequence in `PendingStats`/`PipelineStats`, reject
   stats older than N frames, aggregate instead of keep-newest.
8. None in the ISP; confirm the sensor AE mode before attributing the means
   wander to the controller.

Fix group A (1-3) is in progress on `agent-ccm-loop`; 4 and 7 are the
remaining structural fixes, 5-6 the AE redesign, 8 a device check.
