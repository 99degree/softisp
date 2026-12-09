# 2026-12-09 — Camera presents zero frames, then `ERROR_CAMERA_DEVICE` (error 4)

Status: **zero-frames root cause identified and fixed** (see "Root cause"
below); the instrumented run that proved it is in "Evidence". The residual
`ERROR_CAMERA_DEVICE` (error 4) after 16–30 s is a separate, older behaviour
(also observed on 2026-11-25 when frames *did* flow) and is not yet fixed.
The second gate ("AHB import is off") was removed on 2026-12-10 by replacing
the env switches with guarded runtime detection — see "Third gate removed".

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

## Root cause (established by the instrumented run below)

`anw/src/pipeline_runner.rs` had two interacting states:

1. Commit `9e9f67ba` (Dec 2, "upload the frame instead of importing the
   camera AHB") made the camera AHB input **opt-in** —
   `input_ahb_disabled(opt_in, opt_out) = opt_out || !opt_in` returns `true`
   by default, so `input_ahb_off` is `true` on a device with neither the
   `SOFTISP_INPUT_AHB` env var nor the `softisp-input-ahb-on` flag file.
   The rationale was MNN-specific (MNN skips the host upload when the input
   tensor is AHB-backed and inferred on a buffer whose fence had not been
   waited).
2. The earlier direct-Vulkan warmup guard (`de8d42b0`) drops a captured frame
   while `input_ahb_slot.is_none() || ahb_slot.is_none()`, logging only at
   `debug` level — invisible, because the file logger runs at `Info` unless
   `SOFTISP_VERBOSE` is set.

With the input import off, the input-slot creation block is skipped entirely
(it is gated on `input_ahb_ok`), so `input_ahb_slot` stays `None` forever —
silently, because the only warning fires on *creation failure*, not on
*skipping*. The warmup guard therefore evaluated true on **every iteration
and dropped every frame** at `pipeline_runner.rs:510`.

This also explains the timeline: frames worked on 2026-11-25 (before
`9e9f67ba`), and every run since Dec 2 shows capture healthy at ~8 fps per
worker with zero `Done`s ever reaching `poll()`.

The fix: the direct Vulkan engine has **no host input path at all** —
`DirectVulkanEngine::process` requires `(p.input_ahb, p.output_ahb)` and
returns an error otherwise ("no host upload and no device→host copy"). The
MNN-oriented opt-out must therefore not apply to the direct worker; both
`input_ahb_ok` computations (slot creation and the camera-fd binding) now
stay enabled when `direct_active`, while MNN keeps the opt-in default.

## Second gate (surfaced by the first fix, same run)

With frames finally reaching `DirectVulkanEngine::process`, every call failed
with `AHB import is off: vkGetAndroidHardwareBufferPropertiesANDROID crashes
on this driver; use the dma_buf path (SOFTISP_DV_ALLOW_AHB_IMPORT=1 forces
it)`:

1. `16814b2e` made AHB import opt-in in C++
   (`ahb_supported = get_ahb_properties && getenv("SOFTISP_DV_ALLOW_AHB_IMPORT")`)
   — correct, that entry point segfaults on this Mesa/freedreno build.
2. The working path is `ctx.run_fd` (both AHBs imported as dma_buf), but
   `process()` only reached it under `camera_fd && !self.image_output`, and
   `image_output` **defaults to true** (`SOFTISP_DIRECT_VULKAN_IMAGE_OUTPUT`
   unset) → `run_fd` was unreachable by default and every frame died in the
   gated AHB path. The commit message of `16814b2e` claims "*process prefers
   run_fd whenever dma_buf is supported*" — the code contradicted its own
   commit message; the device test it cites calls `dv_run_fd` directly and
   never goes through `process()`.

Fix: `process()` now takes `run_fd` whenever `dma_buf` is supported, unless
`SOFTISP_DV_ALLOW_AHB_IMPORT` is set (the same switch the C++ gate reads, so
forcing AHB import restores the AHB-image dispatch). The `DirectVulkanEngine
ready` line now also prints `dma_buf=<bool>`.

### Host test-link gap (pre-existing, documented here)

`cargo test -p cam-isp --lib --features direct_vulkan` cannot link on this
host: `ndk_api_level()` defaults to 24, but `AHardwareBuffer_getNativeHandle`
(added by `16814b2e`) only exists in the API-26 `libandroid.so` stub. Running
with `ANDROID_API_LEVEL=26` (after `touch build.rs` — cargo caches the build
script's env reads) links and runs the integration target
(`test_direct_vulkan_ahb`, device tests `#[ignore]`d), but the `--lib` binary
then fails at *runtime* with `cannot locate symbol __emutls_get_address`
(Termux `cc` driver vs NDK compiler-rt — the same family of issue documented
in `.cargo/config.toml`). Neither affects the CI gate (§3), which never enables
`direct_vulkan` for tests.

## Third gate removed: getenv → guarded runtime detection (2026-12-10)

The second gate above was fixed *with more env switches*
(`SOFTISP_DV_ALLOW_AHB_IMPORT` etc.), which left three problems: `run_fd`
unreachable unless an env was understood, the AHB path permanently off by
default, and no way to see from the log which configuration was actually
active. Replaced with early runtime judgement:

* **Env switches removed**: `SOFTISP_DIRECT_VULKAN_FD_INPUT`,
  `SOFTISP_DIRECT_VULKAN_IMAGE_OUTPUT`, `SOFTISP_DV_ALLOW_AHB_IMPORT`.
  `SOFTISP_DIRECT_VULKAN_MODE` stays (tuning knob, logged);
  `SOFTISP_INPUT_AHB`/`SOFTISP_INPUT_AHB_OFF` stay (MNN opt-in knobs).
* **Guarded AHB probe** (`dv_ahb_import_probe`): `DirectVulkanContext::new`
  allocates a stand-in AHB shaped like the camera input slot
  (`cam_native_android::ahb::Ahb::probe_input_slot`, BLOB 4096x1) and runs
  the exact `vkGetAndroidHardwareBufferPropertiesANDROID` query under a
  crash guard (sigaltstack + `sigsetjmp(savemask=1)`; non-owner threads
  chain to the pre-probe disposition). Drivers that segfault inside the
  query — the Mesa/freedreno `vk_common_GetAndroidHardwareBufferProperties
  ANDROID (+0x98)` crash this device's earlier shim hit — get
  `ahb_import=0 reason="property query crashed in driver"` instead of a
  dead process.
* **Runtime profile struct**: `DirectVulkanProfile { mode, dma_buf,
  ahb_import, summary }` decides the dispatch (`ahb_import && output is
  image → dma_buf ? run_ahb_fd_image : run_ahb_image; else dma_buf →
  run_fd; else ahb_import → run_ahb; else loud error`) and is logged once
  as `DirectVulkanEngine ready — direct vulkan profile: driver=…
  dma_buf=…(ext=… fd_props=… req2=…) ahb_import=…(reason) mode=…`;
  each worker logs `worker N: config input_ahb=… dma_buf=… direct=… mnn=…`
  before its loop.

**Host-test evidence (2026-12-10, this host, driver
`libsoftisp_vulkan_adreno.so` built-in Adreno app-private):**

* `raw16_words_to_bgra_ahb_via_vulkan_buffer` **passes** — the probe
  *approves* the Adreno driver and the full AHB→BGRA run produces non-black
  pixels. The driver is Adreno, not Mesa/freedreno (the freedreno crash
  comment documents the earlier shim configuration).
* `dma_buf=0` on this driver (no `VK_EXT_external_memory_dma_buf` chain) —
  the dma_buf test now skips with a log line instead of asserting. This
  matches the device's `dma_buf=false`, i.e. the previously-spammed
  `AHB import is off` path was reachable *only* because the env gate kept
  `ahb_supported=false` while the probe would have approved it.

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

## Evidence: instrumented run (2026-12-09 20:41, pid 29699, core `44e92b7b`)

```
12:41:45.524 capture started: RAW16 2592x1940
12:41:45.540 ACameraCaptureSession: active
12:41:45.792 worker 1: captured frame 1 (2592x1940)
12:41:45.869 worker 0: captured frame 1 (2592x1940)
12:41:48.407 render_once #200 pending=0 frames=0
12:41:57.625 worker 0: captured frame 100 (2592x1940)
12:41:58.164 worker 1: captured frame 100 (2592x1940)
12:42:01.532 loop tick 1200 window=false preview=true target=false
12:42:04.716 ACameraDevice: error 4 (ERROR_CAMERA_DEVICE), last frame presented …000 ms ago
```

* Both workers acquired frames at ~8 fps for the whole run — capture and the
  reader are healthy (hypotheses 1 and 2 ruled out).
* `pending=0 frames=0` at every heartbeat — no `Done` ever reached `poll()`,
  so frames died between acquisition and `tx.send` (hypothesis 3, narrowed to
  the warmup drop).
* No `acquireLatestImage took …`, no `capture held the camera lock`, no
  `next_frame error`, no slot-unavailable warnings — the only drop path with
  no warning is the `debug`-level warmup guard.
* The main loop ran the whole time (`loop tick` steady at ~74/s); the window
  went away at ~16 s (device screen state), which is why the fatal-camera
  reopen never fired in this run — a foreground/background artifact, not the
  capture bug.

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

1. Rebuild + push the core with the runtime-profile refactor, relaunch, and
   verify frames end to end: the `direct vulkan profile:` line shows
   `ahb_import=1` (probe-approved), `render_once … frames>0`, `pending`
   draining, pixels on screen, no `AHB import is off` spam.
2. Assess the residual error 4 (known since 2026-11-25, happens even with
   flowing frames) — in particular whether the session reopen recovers it
   when the app stays in the foreground.
3. Only then move on to verifying the MNN path.
