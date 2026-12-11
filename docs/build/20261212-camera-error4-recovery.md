# Camera error-4 fatal latch — no recovery (findings, 2026-12-12)

**Status: ROOT-CAUSED + EXPERIMENTALLY RESOLVED — surface re-attach DOES
recover (verified on device, 16:52:23 UTC). No code fix required; the
"zombie" is the screen-off idle state.**

## Symptom

`ERROR_CAMERA_DEVICE (4)` fires from the NDK camera callback
(`on_device_error` in `anw/src/camera.rs`), sets `FATAL_CAMERA_ERROR`,
and every subsequent session runs as a zombie: the loop keeps ticking
(`window=false preview=true`), pipeline workers poll forever
(`worker N: NNNNN polls with no frame`), and no frame is ever
presented again until the process is stopped.

## Reproduction (confirmed 4×)

| session start (UTC) | error-4 at | evidence |
|---|---|---|
| 2026-12-11 (old core) | 13.9 s | `on_device_error received error=4` (WIP diagnostic) |
| 2026-12-11 15:51 | 79.2 s | same |
| 2026-12-11 16:14 | 24.1 s | same |
| 2026-12-12 16:21 | 33.9 s | `last frame presented 5114 ms ago` then latch |

## Root cause (log forensics + code, 2026-12-12)

error-4 is **background eviction**, not a pipeline fault. The trigger
chain in every session:

1. Screen times out / app backgrounds → `TerminateWindow` →
   `window = None, target = None` (`anw/src/app.rs` event loop) →
   the loop `continue`s at the `window.is_none()` gate, so
   `render_once` — the **only** consumer of `take_fatal_camera_error()`
   (`app.rs:749`) — never runs.
2. ~4–5 s later the camera HAL evicts the backgrounded app's camera →
   `on_device_error(4)` sets `FATAL_CAMERA_ERROR` (binder thread —
   correct: it must not touch the session there).
3. While windowless the latch stays armed and the dead session stays
   installed (`has_camera()` = true), so workers poll a dead device
   forever (2 ms sleep loop, same cost as no-camera idle). This is the
   "zombie": it is the **screen-off state**, and it persists exactly
   as long as the screen stays off.

`window`/`target` lifecycle itself is correct: `TerminateWindow`
clears both, `InitWindow` re-takes them, no stale `WindowTarget`.

## Experiment: resume recovery — VERIFIED (2026-12-12 16:52:23 UTC)

The session zombied at 16:40 (error-4 #3, screen off), idled 12 min,
then `am start` brought the task to front. Log trace:

```
16:52:23.455 InitWindow callback reached: NativeWindow ptr=0x...
16:52:23.458 fatal camera callback: closing session and reopening   ← latch consumed, dead session dropped
16:52:23.644 Opened camera 1 (RAW16)                                ← 186 ms reopen
16:52:23.645 camera open (raw=true, sensor_max=1023)
16:52:23.683 stats: 80 frames, non-black 96.5%                      ← capture resumed
16:52:26.518 render_once #2000 frames=85
```

**Answer to the ROADMAP question: surface re-attach recovers; no
restart required.** The recovery path (`take_fatal_camera_error` →
`clear_camera` → `ensure_camera` → `open_default`) executes within
one render tick of `InitWindow`.

error-4 then fired again at 16:52:38 — the screen had timed out ~15 s
after the launch, starting the next cycle. The loop is benign:
**screen off → evict → error-4 → idle → return → <200 ms reopen**.

## Remaining observations (not defects in the latch path)

- **Session-2 process died silently** between 16:27 and 16:38 UTC
  (no `exiting after N frames` line; log goes silent then a fresh
  process boots at 16:38:55). External kill or crash — undiagnosable
  from Termux (no READ_LOGS for logcat). Related to the known
  SIGBUS-flake TODO; re-check if it recurs.
- **error-4 churn**: every backgrounding produces an ERROR + FATAL log
  even though recovery works. The clean lifecycle would release the
  camera in the `TerminateWindow` handler (before the HAL evicts it),
  which would eliminate the error/latch entirely — improvement, not a
  fix (see ROADMAP).
- **Darken-to-black retest: PASSED after this doc's resume
  verification** — the same process ran to 155 frames (through two
  screen-off/error-4 cycles) with non-black 76–99 %, no collapse; see
  ROADMAP for the full record. The blackout remains seen only on the
  pre-sync build.

## Impact

Was blocking all long-run on-device observation (darken-to-black
retest, `docs/overview/ROADMAP.md`). Resume now proven safe, so the
retest only needs the screen to stay on.
