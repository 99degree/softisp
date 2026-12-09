# 2026-12-09 — Camera presents zero frames, then `ERROR_CAMERA_DEVICE` (error 4)

Status: **root cause not yet identified; instrumented and awaiting an on-device
run.** This doc collects the evidence so far, what was instrumented to
disambiguate the remaining hypotheses, and the device-side constraints that
shape the investigation.

## Symptom

The shim test APK opens camera `1` (RAW16 2592x1940), starts a repeating
capture, and the session goes `active` — but **no frame is ever presented**:

* `LAST_FRAME_MS == 0` on every error line (`last frame presented
  1796…000 ms ago` is epoch time, i.e. the "last frame" field was never set).
* No `[capture]` worker stats line exists in any run: `runner.poll()` never
  returned a completed frame, so the stats print at `frames == 0` never fires.
* After 16–30 s the HAL reports `ACameraDevice: error 4
  (ERROR_CAMERA_DEVICE)`, `FATAL_CAMERA_ERROR` is set, the session goes
  `ready`, and the app closes/reopens the session. The second session dies the
  same way.
* The process keeps burning CPU afterwards (workers spinning) until Android
  kills it for excessive CPU (observed 15:15:06, 20 min after the activity
  stopped).

Reproduced on two runs with the same staged core (`b7e59474…`):

| Run (local) | pid | capture started | error 4 at | frames |
|---|---|---|---|---|
| 14:51:03 | 21242 | 14:51:03 | 30.5 s, then 275.1 s (2nd session) | 0 |
| 18:20:32 | 24608 | 18:20:33 | 16.1 s | 0 |

## What has been ruled out (so far)

* **Reader creation / session setup.** `AImageReader_newWithUsage` produced no
  warning (WARN lines do get written — 15 exist per run), `setRepeatingRequest`
  returned OK (`capture started` logged), session 1 reported `active` and the
  device `Opened camera 1 (RAW16)` all within ~200 ms of launch.
* **Screen-off starving the render loop.** Disproved for the 14:51 run: the
  screen was ON 14:50:31→14:56:37, covering both zero-frame periods.
* **A stalled main loop as the sole cause.** The main loop was delayed 17.68 s
  once (`fatal camera callback: closing session and reopening` logged at
  48160 ms although `POLL_TIMEOUT = 10 ms`), but the session was already dead
  by then — the delay is a consequence, not the first failure.

## Remaining hypotheses (what the instrumentation must separate)

1. **HAL never queues a buffer** — `AImageReader_acquireLatestImage` always
   returns `AMEDIA_IMAGE_READER_NO_BUFFER_AVAILABLE`. Then the workers are
   healthy and the capture side never delivers.
2. **Acquire fails or blocks** — a non-`NO_BUFFER_AVAILABLE` status, or the
   acquire call waiting on an acquire fence for seconds.
3. **Frame is acquired but the pipeline/presenter stalls** — worker or main
   loop backpressure (`tx` send, camera-mutex contention, presenter flood).

## Instrumentation added (working tree, this change)

All lines go to `/sdcard/download/softisp-app.log`, which is readable from
Termux (logcat `main`/`system` and `dumpsys` are **not** readable — Permission
Denial for uid 10037 — so the in-app file log is the only channel).

* `loop tick N window=… preview=… target=…` every 200 main-loop iterations —
  separates a dead event loop from a live one that skips the render path.
* `render_once #N pending=… frames=…` every 200 calls — shows how far the
  result queue drains.
* `window geometry WxH; render_once is being skipped` / `window target not
  ready: …` (throttled to 1/200) — the two silent `continue` arms.
* `camera lock held for Nms by a capture` (`ensure_camera`) and
  `worker N: capture held the camera lock for Nms` — the session mutex is held
  for the whole capture, so this measures main-loop starvation directly.
* `AImageReader_acquireLatestImage took Nms (status S)` for slow acquires;
  worker counters `captured frame N`, `N polls with no frame` (first + every
  1000th), `next_frame error xN: e` (first 3 + every 1000th) — the capture
  arms of the match used to swallow `Ok(None)`/`Err` without a trace.

## Device-side constraints on this investigation

* No `logcat -b main`, no `dumpsys`, no `input` (INJECT_EVENTS denied), no
  root, no `wm` (`Can't find service: window`) from Termux.
* While the device is locked/asleep, every `am start` — including the shim's
  control intent — is blocked by the background-activity-start policy
  (`callingUidHasVisibleActivity: false`), so the app cannot be relaunched or
  commanded until the user wakes/unlocks the device with Termux in the
  foreground.
* The new core (with the instrumentation above) is staged at
  `/sdcard/download/libsoftisp.so` (md5 `44e92b7b04658432d163e029a23021d8`);
  the still-running process (pid 24608) loaded the previous core
  (`b7e59474…`) before the push, so it must exit before a relaunch picks the
  new one up.

## Next steps

1. User wakes/unlocks the device with Termux visible; deliver the shim
   `quit` control intent (or have the user force-stop) so the stale process
   exits, then `am start` onto the staged core.
2. Read the heartbeat lines: they decide between hypotheses 1–3 above.
3. Fix the root cause, then re-verify the direct Vulkan path end to end
   (frames presented, no error 4) before moving on to the MNN path.
