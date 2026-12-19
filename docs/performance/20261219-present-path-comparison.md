# 2026-12-19 — Present-path comparison (CPU blit vs AHB vs wgpu surface)

All three present methods are implemented and selectable with marker files
(see `docs/build/PRESENT_TRIALS.md`). This records the first on-device
comparison at 1600x1200 (display 600x800 after rotation).

## Measurements

Short manual runs, steady-state windows derived from the `render_once #N ...
frames=F` log lines (fps = Δframes / Δwall time between two consecutive
logged lines):

| Path | Markers | Window | fps |
|------|---------|--------|-----|
| CPU blit | `softisp-burn-surface-off` + `softisp-output-ahb-off` | 118 → 159 frames, ~8.5 s | ~4.8 |
| AHB present | `softisp-burn-surface-off`, output AHB on | 7 → 50 frames, 8.87 s | ~4.85 |
| wgpu surface (isolated presenter) | default, output AHB on | 4 → 25 frames, 4.29 s | ~4.9 |

## Findings

- All three paths are equivalent within noise: the pipeline runs at
  ~4.8-4.9 fps and is bound by inference (~500 ms per frame with two workers),
  not by presentation.
- Present cost does move: with the surface path the worker's `present` phase
  is ~0 ms (the copy and swapchain present run on the presenter thread,
  observed ~11 ms AHB import + ~76-90 ms copy wait + 4-7 ms present); with the
  CPU/AHB paths the blit/AHB transaction runs on the main loop.
- Functionally the surface path is the most robust handoff (a blocked
  `vkQueuePresentKHR` only holds the presenter's own device), but it buys no
  throughput on this device today.

## Caveats

- Very short runs, no controlled scene or thermal normalization; treat the
  numbers as order-of-magnitude.
- fps comes from 200-tick `render_once` log lines, not an in-app counter.
- All runs used the same installed shim APK and pushed core libs
  (`master` around `2303d06b`).
