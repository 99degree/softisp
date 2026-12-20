# 2026-12-20 — `black output despite input signal`: measurement artifact

## Verdict

The trap compares two different frames. Its "output means" come from the
stats tap at the head of the chain (raw CFA, post-BLC, pre-gain) of the
**previous** run, while its "input" comes from the **current** frame's raw
buffer. The near-zero means are honest measurements of genuinely dark
captures; there is no tone/CCM crush.

## Chain

1. The stats tap is right after BLC (`cam-isp/src/profile/chain/core.rs:38-42`);
   every stats block reads it (`profile/chain.rs:167-171,229-247`).
2. `channel_means` is a ReduceMean of that tap
   (`blocks/stats/channel_means.rs:11-14`, parsed in
   `cam-burn/src/pipeline/stats.rs:93-111`); tone stats and histogram share it.
3. The trap reads `stats.channel_means` as "output means"
   (`cam-burn/src/engine.rs:739-743`, log `:788-793`) but computes "input"
   from `params.buf` (`engine.rs:755-767`).
4. Stats are drained one (or more) frames late
   (`take_pending_stats()` at `engine.rs:810-816`; readback spawned in
   `pipeline/exec.rs:919-937`, drained `:472-487`).

## Arithmetic check from the device log

- `sensor_max=1023`, black level 64: raw means alternate between ~66-69
  (dark, at black) and ~212-241 (bright).
- `input 0.177` → raw ≈ 234 (a bright capture); `means ≈ 0.0017` → raw ≈ 66
  (a dark capture). The apparent ~100x crush is just the bright/dark ratio of
  two different frames.
- `hist=[1.0, 0, …]` is the same pre-gain tap (bin 0 = luma < 6.25%), so it
  says nothing about downstream loss and is the only possible report for a
  frame at ~2-5 counts above black.

## Recommended fixes

Evidence-based, minimal (cam-burn):
1. Carry the input estimate in `PendingStats`/`PipelineStats` when the frame
   runs, and have the trap read it from `stats` instead of `params.buf`
   (`engine.rs:755-767`).
2. Normalize as the graph does: `(raw - black) / sensor_max`
   (`cam-engine-common/src/folding.rs:185-192`), not `/(sensor_max - black)`.
3. Rename the log field `output means` → `stats-tap means`, and document that
   channel/tone/hist stats are pre-gain at `aux_hook_src`.

Optional, larger:
- A true black-output detector: a per-channel mean reduction on the display
  tensor shipped in the stats batch (`pipeline/runtime_graph.rs:1039`).
- AE fix (independent, behavior change): decay `hist_constrained_gain`
  toward 1.0 in the neutral branch (`control/exposure.rs:34-41`) and
  slew-limit `exposure_gain` to stop the exposure oscillation the alternating
  stats feed.

Note: `[stats] presented a black frame … host=0B ahb=0B` warnings are also
artifacts of the AHB-present path leaving the buffer unmapped
(`anw/src/ahb_output.rs:240-247`, `anw/src/app/preview.rs:551-555,679-706`;
already documented in `docs/isp/20261216-ahb-present-freeze-incident.md:93`).

## Post-fix device log (2026-12-20, after 8b7e931e)

- AE is stable: `ae=[gain 1.33 hist 4.00 hl 0.000]` and `exposure=5.30`
  hold constant for 75+ s (previously the gain swung 0.5x↔8x on alternate
  frames). `hist` pins at 4.00 here because the scene is persistently dark
  and the shadow branch stays active, so the neutral-branch decay never
  runs; the boost is targeted, not ratcheting, and the slew limit bounds
  every per-frame move regardless.
- The `presented a black frame … host=0B ahb=0B` warnings still log with an
  exact 1-in-5 period (one black read per 5 presented frames per worker),
  while the interleaved reads report `non-black 100.0%` with
  `rgb mean ≈ [180,234,232]`. This matches the unmapped-readback artifact
  described above (deterministic handoff schedule, not a jittery race) and
  is measurement-only, not black output.
