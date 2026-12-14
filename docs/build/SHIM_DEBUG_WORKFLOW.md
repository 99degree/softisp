# Fast on-device debug with `android-shim-app` (2026-11-26)

This is the practical runbook for iterating on ISP/MNN code without rebuilding
and reinstalling the full APK on every change. The production path
`./build-apk.sh` and `android-app/` are unchanged; everything here is the
test-only `softisp-test.apk` built from `android-shim-app/`.

The core idea is a tiny launcher (`libsoftisp_shim.so`) that reads a separately
pushed `libsoftisp.so` plus its MNN dependencies into anonymous memfds and
`dlopen`s them with Android's `android_dlopen_ext()`. No library is copied into
app-private storage. Every uploaded library is MD5-fingerprinted into the log,
so a local script can prove the device is running the exact binaries just built.

For background and design rationale, see
[`20261126-apk-shim-hotload-experiment.md`](20261126-apk-shim-hotload-experiment.md).

---

## 0. Rules that are not negotiable

- **The user owns installation.** Build the APK, hand over the path, and let the
  user install it through the normal Android flow. Never run
  `install-apk.sh`, `pm install`, `pm uninstall`, `pm clear`, `am force-stop`,
  `am kill`, `pm disable`, or any other package/process lifecycle command from
  the harness (see `AGENTS.md` §1.7 and §3).
- **After install, the user must grant permissions in Settings** before the app
  can run:
  - **Camera** (`android.permission.CAMERA`) — needed to open the sensor and
    capture RAW16 frames; without it the app logs `Could not open camera`.
  - **All files access** (`MANAGE_EXTERNAL_STORAGE`, API 30+) — needed to read
    `/sdcard/download/softisp-app.log` and to load the pushed core + MNN libs;
    without it the shim fails with `Permission denied (os error 13)` before
    `dlopen`. A NativeActivity cannot request this itself — the user toggles it
    in Settings → Apps → SoftISP Camera → All files access → Allow.
  - Reinstalling changes the app UID; re-enable **All files access** after every
    reinstall, or the app cannot read files in `/sdcard/download`.
- `am start` is allowed for launching the activity and for sending this app's
  own control intent. That is how the app stops or cancels itself without
  shell-level force-stop permissions.
- A process started from an older APK (before `ShimActivity`) cannot receive
  control intents. It needs a one-time Force stop done by the user.
- The full CI gate is for a release/upstream changeset. Local debug iterations
  use only focused checks (`cargo fmt --check`, targeted `cargo test`, targeted
  `cargo clippy`) plus the build/push/reload loop below.

---

## 1. What is where

| Item | Path |
| --- | --- |
| Test APK | `target/debug/apk/softisp-test.apk` |
| Production APK (untouched) | `target/debug/apk/softisp-camera.apk` |
| Hot-swappable core | `target/aarch64-linux-android/debug/libsoftisp.so` |
| Shim native lib | `target/aarch64-linux-android/debug/libsoftisp_shim.so` |
| MNN + renamed libc++ libs | `cam-rust/lib/arm64-v8a/lib*.so` |
| Device runtime directory | `/sdcard/download/` |
| App-private legacy cache (cleaned) | `/data/user/0/com.softisp.camera/files/` |
| App log | `/sdcard/download/softisp-app.log` |
| Activity component | `com.softisp.camera/com.softisp.camera.ShimActivity` |
| Control action | `com.softisp.camera.action.CONTROL` |
| Control extra | `softisp_cmd` |
| Script scratch output | `.tmp/shim-debug/` (gitignored) |

The test APK contains exactly one native library,
`lib/arm64-v8a/libsoftisp_shim.so`. It deliberately bundles no MNN library and
no `libsoftisp.so`. `build-test-apk.sh` verifies this and fails if the invariant
is broken.

---

## 2. Scripts available

All scripts live at the repository root and are executable.

| Script | Purpose |
| --- | --- |
| `./shim-debug.sh <cmd>` | One-entry wrapper for build/libs/push/reload/control/logs/verify/cycle (see §6) |
| `./build-test-apk.sh` | Build and verify the shim-only APK; no MNN/core rebuild |
| `./build-test-libs.sh` | Build MNN + core runtime libs only, with strip/patchelf (`--core-only` skips MNN) |
| `./push-test-libs.sh` | Copy core + MNN libs + Termux Vulkan/libc++ runtime libs into `/sdcard/download` |
| `./auto-debug.sh [attempts] [wait_secs]` | Full automatic MD5/self-restart loop |
| `./scripts/build_mnn_libs.sh arm64-v8a` | The only supported MNN build path (always `build_isp`, never `build_vk`) |

A quick core-only rebuild uses the runtime-library script, then pushes and
reloads the app:

```bash
./build-test-libs.sh --core-only && ./push-test-libs.sh && ./shim-debug.sh reload
```

A plain `cargo build` writes `target/debug/libsoftisp.so` and links
`libc++_shared.so`; it is the wrong binary and `push-test-libs.sh` rejects it.
The shim still needs a plain `libc++_shared.so`, which it preloads before the
MNN libs. `scripts/build_mnn_libs.sh` only stages the renamed
`libsoftisp_cpp_shared.so`, so `push-test-libs.sh` obtains plain `libc++_shared.so`
from Termux (falling back to an existing MNN-dir copy) and patches its SONAME
if needed.

---

## 3. One-time setup

1. Build the shim-only APK and its runtime libraries:

   ```bash
   ./build-test-libs.sh
   ./build-test-apk.sh
   ```

   `build-test-libs.sh` runs `scripts/build_mnn_libs.sh arm64-v8a`, strips and
   `$ORIGIN`-retunes the MNN libs, then builds `libsoftisp.so` with the NDK
   target. `build-test-apk.sh` builds only `softisp-test.apk` and checks its
   hash and native-lib contents.

2. Give `target/debug/apk/softisp-test.apk` to the user to install. Tell them to
   enable **All files access** for `com.softisp.camera` immediately after
   install.

3. Push the core and runtime libs:

   ```bash
   ./push-test-libs.sh
   ```

4. Launch and collect the first log:

   ```bash
   ./shim-debug.sh launch
   sleep 12
   ./shim-debug.sh logs
   ```

   Expected in `/sdcard/download/softisp-app.log`:

   ```text
   INFO [shim] core search roots: ...
   INFO [shim] removed N legacy staged .so files from ...
   INFO [shim] found core /sdcard/download/libsoftisp.so
   INFO [shim] loading runtime libraries from /sdcard/download
   INFO [shim] loading /sdcard/download/libMNN.so as <apk native dir>/libMNN.so
   INFO [shim] md5 libsoftisp.so <hex> <bytes>
   INFO [shim] loaded dependency libMNN.so
   INFO [shim] forwarding android_main to /sdcard/download/libsoftisp.so
   ```

Shim lines are mirrored to logcat, appended continuously to
`/sdcard/download/softisp-app.log`, and retained in an in-memory ring
(10 MiB cap, oldest dropped on overflow). The continuous file sink means a crash
before the control watcher is armed still leaves a diagnostic file. The
control intent `softisp_cmd=log` replays the ring on demand;
`softisp_cmd=log_off` disables the file sink and `softisp_cmd=log_on` enables it
again. Logcat mirroring is always on.

Expected in logcat (tag `softisp-shim`) and on `log` flush:

```text
INFO [shim] core search roots: ...
INFO [shim] removed N legacy staged .so files from ...
INFO [shim] found core /sdcard/download/libsoftisp.so
INFO [shim] loading runtime libraries from /sdcard/download
INFO [shim] loading /sdcard/download/libMNN.so as <apk native dir>/libMNN.so
INFO [shim] md5 libsoftisp.so <hex> <bytes>
INFO [shim] loaded dependency libMNN.so
INFO [shim] forwarding android_main to /sdcard/download/libsoftisp.so
```

followed by the normal `anw` startup lines. A `FATAL [shim]` line includes
the full search-root list and `dlerror()` text.

5. Flush and verify:
   ```bash
   ./shim-debug.sh log   # send softisp_cmd=log, writes the in-memory ring to file
   ./shim-debug.sh logs  # tail /sdcard/download/softisp-app.log
   ./shim-debug.sh verify  # MD5 fingerprint comparison
   ```

   ```bash
   ./shim-debug.sh verify
   ```

   It computes local `md5sum` values for `libsoftisp.so`, the Termux
   `libc++_shared.so` selected by `push-test-libs.sh`, and every
   `cam-rust/lib/arm64-v8a/lib*.so` except that same plain libc++ name. It then
   compares them with the `md5` lines in the app log. PASS means the device is
   running exactly the local build. The core rotates an oversized log instead
   of truncating it, so the shim's pre-core MD5 lines survive for this check.

---

## 4. Daily loop: ISP/MNN code changes

No APK rebuild and no reinstall is needed for a core-only change.

```bash
# 1. rebuild only the app core, push it, then stop/relaunch the app
./shim-debug.sh deploy

# 2. wait, collect logs, compare MD5s
WAIT_SECS=12 ./shim-debug.sh logs
./shim-debug.sh verify
```

Or do all steps in one command:

```bash
WAIT_SECS=12 ./shim-debug.sh cycle
```

`deploy` rebuilds the core, pushes it, sends the app's own `clean` and `stop`
intents, then launches again. The clean intent removes any `.so` files left in
app-private storage by older shim builds; the new shim opens every library
directly from `/sdcard/download`, so a fresh push is what gets loaded. `cycle`
does `deploy`, waits `WAIT_SECS`, sends `log` to flush the ring, dumps logs, and
runs the MD5 verification.

If you changed MNN libraries themselves, rebuild and retune them first with
`./build-test-libs.sh` (or `./shim-debug.sh libs`), then push with
`./shim-debug.sh push` and reload with `./shim-debug.sh reload`.

---

## 5. When the shim itself changes

If you edit `android-shim-app/src/lib.rs`, `AndroidManifest.xml`, `Cargo.toml`,
or `java/com/softisp/camera/ShimActivity.java`, you must rebuild and reinstall
the APK:

```bash
./build-test-apk.sh
```

Then the user installs `target/debug/apk/softisp-test.apk` and re-enables All
files access if the UID changed. A stale process that predates
`ShimActivity` cannot receive the control intent; the user must force-stop it
once from Settings before the new control path is live.

---

## 6. `shim-debug.sh` command reference

```bash
./shim-debug.sh help
```

| Command | What it does |
| --- | --- |
| `build` | Runs `./build-test-apk.sh` (shim APK only) |
| `libs` | Runs `./build-test-libs.sh`; accepts `--core-only` |
| `push` | Runs `./push-test-libs.sh` |
| `core` | `build-test-libs.sh --core-only` then `push` |
| `reload` | `clean` + `stop` intents, then `launch`, so uploaded libs are reloaded |
| `deploy` | `core` then `reload` |
| `launch` | `am start -n com.softisp.camera/com.softisp.camera.ShimActivity` |
| `ping` | Logs a control-intent confirmation; use to check delivery |
| `cancel` | Calls the core's `softisp_anw_cancel_pipeline` after in-flight work |
| `log` | Replays the in-memory ring into the log file |
| `log_on` | Enables continuous shim logging to the file (default) |
| `log_off` | Disables continuous shim logging; logcat and `log` still work |
| `clean` | Deletes legacy `.so` files from the app-private cache |
| `stop` | Cleans legacy staged libs, then asks the app to `finish()` and exit |
| `logs` | Dumps logcat and app log to `.tmp/shim-debug/`, prints a tail |
| `verify` | MD5 comparison between local build outputs and the app log |
| `cycle` | `core` → `reload` → wait → `log` → `logs` → `verify` |

`WAIT_SECS` controls how long `launch`/`cycle` wait before reading logs
(default 12).

The raw control commands, if you prefer to type them yourself:

```bash
am start -a com.softisp.camera.action.CONTROL \
  -n com.softisp.camera/com.softisp.camera.ShimActivity \
  --es softisp_cmd ping

am start -a com.softisp.camera.action.CONTROL \
  -n com.softisp.camera/com.softisp.camera.ShimActivity \
  --es softisp_cmd cancel

am start -a com.softisp.camera.action.CONTROL \
  -n com.softisp.camera/com.softisp.camera.ShimActivity \
  --es softisp_cmd log_on

am start -a com.softisp.camera.action.CONTROL \
  -n com.softisp.camera/com.softisp.camera.ShimActivity \
  --es softisp_cmd log_off

am start -a com.softisp.camera.action.CONTROL \
  -n com.softisp.camera/com.softisp.camera.ShimActivity \
  --es softisp_cmd clean

am start -a com.softisp.camera.action.CONTROL \
  -n com.softisp.camera/com.softisp.camera.ShimActivity \
  --es softisp_cmd stop
```

`cancel` is for stopping the ISP loop without killing the activity. `stop` is
for replacing the core with a fresh build.

---

## 7. Fully automatic loop

```bash
./auto-debug.sh 3 12
```

It clears the log, launches, waits, verifies MD5s, and on mismatch sends the
`stop` intent, rebuilds and re-pushes the core, then relaunches. Results land in
`.tmp/auto-debug/`. Use `./shim-debug.sh cycle` for one clean pass; use
`auto-debug.sh` when you want repeated retries.

---

## 8. Troubleshooting

| Symptom | Likely cause | Action |
| --- | --- | --- |
| `FATAL [shim] cannot open ... for loading` | All files access not granted after reinstall, or the upload is missing | User enables All files access; then `./push-test-libs.sh` |
| `memfd-backed dlopen ... failed` | MNN libs still have Termux RUNPATHs, or a dependency is missing next to the core | `./build-test-libs.sh` (runs `patchelf --set-rpath '$ORIGIN'`), then push + reload |
| `verify` reports stale MD5s after a push | Old shim build still uses an app-private staged core | Rebuild with `./build-test-apk.sh`, user reinstalls, then push + reload; see `docs/isp/20261126-shim-staged-core-shadowing-debug.md` |
| `verify` reports stale MD5s but shim is current | `stop` did not reach the app | `./shim-debug.sh ping`; if no confirmation, user force-stops once, then relaunch |
| No `[shim]` lines in the log | Process started from an older APK / core log rotated | Check `logcat -d -s softisp-shim:I`; `./shim-debug.sh logs`; relaunch fresh |
| Control intent does nothing | Stale `NativeActivity` process without `ShimActivity` | User installs the rebuilt APK and force-stops the old process once |
| APK contains more than one native lib | Production packaging path was used | Use `./build-test-apk.sh`, not `./build-apk.sh` |
| Core push fails with `libc++_shared.so` error | Host `cargo build` binary was used | `./build-test-libs.sh --core-only` |

The public log rotates at 512 KiB, so after a long run the startup `[shim] md5`
lines may no longer be present. Relaunch to regenerate them before verifying.

Locked-screen wake flags are compiled into `ShimActivity`, but their reliability
for unattended runs is still under study; do not depend on it yet.

---

## 9. Debugging the Vulkan backend ("probe session create fail")

The MNN engine's `build()` creates a probe Vulkan session. If it returns `null`,
the engine fails with:

```
FATAL [engine] engine.build failed: MNN error: probe session create fail (Vulkan backend unavailable)
```

This can be caused by any of: `libMNN_Vulkan.so` not being found,
`libsoftisp_vulkan.so` not resolving, or the Vulkan driver failing to
initialize. The shim workflow makes this easy to iterate on because you can
swap the Vulkan `.so` files without repacking the APK.

### 9.1 What to check in the log

Look for these `INFO`/`WARN` lines from `cam_isp::mnnengine`:

```
libs visible in $ORIGIN: libMNN.so, libMNNConvertDeps.so, libMNN_Express.so, libMNN_Vulkan.so, libsoftisp.so, libsoftisp_cpp_shared.so, libsoftisp_vulkan.so
MNN build backend=mnn_vulkan
MNN engine loaded (22768 bytes, backend=Vulkan, 4 sessions, 36 extra inputs)
```

If `libs visible in $ORIGIN` does **not** list `libsoftisp_vulkan.so`, the
project Vulkan loader is missing from `/sdcard/download/`. It is built from
`vulkan_loader/softisp_vulkan_loader.cpp` by `anw/build.rs` and pushed by
`push-test-libs.sh` (developer-built, not system-provided):

```bash
./build-test-libs.sh --core-only   # builds/refreshes the loader
./push-test-libs.sh                # pushes libsoftisp_vulkan.so (+ retunes MNN NEEDED)
```

Do **not** stage `/system/lib64/libvulkan.so` (or a copy of it) under any
name: the platform loader is not under developer control, and a bundled file
with the platform name would shadow it for the whole process. MNN's
`DT_NEEDED` is retuned to `libsoftisp_vulkan.so` by
`scripts/build_mnn_libs.sh`, so nothing resolves the platform name any more.

If `MNN engine loaded` never appears but `MNN build backend=mnn_vulkan` does,
the probe session creation failed. Check logcat for `softisp-shim` or
`cam_isp::mnnengine` lines showing `dlopen` results.

### 9.2 Pushing a fresh core + libs after a Vulkan fix

```bash
# 1. Rebuild only the app core (no APK repack)
./shim-debug.sh core

# 2. Stop the running app via its own control intent
./shim-debug.sh stop

# 3. Launch again (shim reloads the new core + libs)
./shim-debug.sh launch

# 4. Wait, dump logs, verify MD5 fingerprints
WAIT_SECS=12 ./shim-debug.sh logs
./shim-debug.sh verify
```

Or one command: `WAIT_SECS=12 ./shim-debug.sh cycle`.

### 9.3 If `libMNN_Vulkan.so` cannot be dlopen'ed

The shim preloads every `.so` in the runtime directory into memfds in
dependency order before loading the core, so the core's `DT_NEEDED` entries
resolve by SONAME. `push-test-libs.sh` still verifies `libMNN_Vulkan.so` has the
retuned `$ORIGIN` RUNPATH (set by `build-test-libs.sh` via
`patchelf --set-rpath '$ORIGIN'`). If a manually copied lib lacks its expected
dependency, the loader reports:

```
dlopen failed: library "libMNN_Express.so" not found ... in namespace clns-7
```

Fix by rebuilding the runtime libraries with `./build-test-libs.sh` (which runs
the `patchelf` step), then `./shim-debug.sh push`.

### 9.4 If the Vulkan driver itself fails

If all libraries load but `probe session create fail` persists, the device's
Vulkan driver may not support the features MNN needs. Try:

1. Confirm `libsoftisp_vulkan.so` in `/sdcard/download/` has SONAME
   `libsoftisp_vulkan.so` (built by `anw/build.rs`, pushed by
   `push-test-libs.sh`) and that no staged lib still NEEDs `libvulkan.so` —
   `push-test-libs.sh` fails the push if one does.
2. Check `logcat -d` for Vulkan driver errors (may require `READ_LOGS` grant).
3. Test with a minimal MNN Vulkan model via the `test_warp_vulkan` example
   on host to isolate driver vs. graph issues.

---

## 10. Fast loop (2026-12-14): swap only the core, relaunch with `am`

After the shim APK is installed once, every iteration changes only
`libsoftisp.so`:

```bash
./shim-debug.sh deploy          # build core, push to /sdcard/download, reload
am start -n com.softisp.camera/com.softisp.camera.ShimActivity
```

`am start` on a backgrounded app resumes the task; the app logs the full
lifecycle (`[event] InitWindow -> GainedFocus`), rebuilds the camera, workers
and wgpu surface, and starts a fresh pipeline. `am start` does nothing if the
activity is already in front - bring the app to the background first
(Home) if the log shows no `InitWindow`.

The app also tears down and rebuilds itself on focus loss/regain, so
minimizing and returning is equivalent to a relaunch (handy when `am` is
blocked by the keyguard):

```
LostFocus -> TerminateWindow -> Stop -> SaveState     (teardown)
Resume -> InitWindow -> GainedFocus                   (rebuild)
```

The hot-loaded core is fixed for the life of the process: a newly deployed
`libsoftisp.so` only takes effect after the process restarts.

### 10.1 Marker files in `/sdcard/download` (runtime switches)

| Marker | Effect |
| --- | --- |
| `softisp-output-ahb-off` | Disable the AHB output window (host/Burn surface paths). |
| `softisp-burn-surface` | Present Burn frames through a wgpu surface on the window (no AHB). |
| `softisp-burn-surface-test` | Replace the frame with a coordinate gradient and run the on-device mapping self-check. |
| `softisp-burn-surface-dump` | One-shot dump of the display tensor to `/sdcard/download/burn_display_tensor.bin` (delete the file to re-arm). |
| `softisp-raw-dump` | One-shot dump of the raw Bayer frame to `/sdcard/download/raw_frame_WxH.bin` (delete to re-arm). |
| `softisp-frame-dump` | One-shot dump of the presented frame to `/sdcard/download/presented_frame_WxH_KIND.bin` (delete to re-arm). |
| `softisp-synth-input` | Replace camera pixels with the known `synth_bayer::bayer_maze` pattern, scaled to the sensor range. |
| `softisp-burn-rectifier-off` | Bypass the neural controller prediction; the classical 3A controller drives CCM/AWB/tone. |
| `softisp-capture-on-start` | Arm the paired capture (display tensor + presented surface) 10 s after the pipeline starts, no intent needed. |
| `softisp-freeze-on-capture` | With the capture above, keep the captured frame on screen (freeze). Off by default: a capture leaves the preview live. |
| `softisp-tail-downscale` | File contents `WxH` override the RGB tail downscale target (MNN engine only; the Burn models are fixed-shape). |
| `softisp-ahb-cpu-heap` | Allocate the output AHB from the system heap (import experiment). |
| `softisp-burn-gpu-ahb-off` | Force the Burn CPU output window even when the AHB import works. |

These are read at runtime, so they can be toggled between launches without
rebuilding. The equivalent env vars (`SOFTISP_*`) only work when the app
process inherits them, which `am start` does not do.

### 10.2 Comparing the screen with the dumped tensor

`scripts/screen_vs_dump.py` checks the whole presentation path end to end: the
screenshot (what the compositor shows) against the display tensor (what the
surface shader reads). With a correct downscale, letterbox and rotation they
agree pixel by pixel up to 8-bit rounding.

1. Use a static scene so consecutive frames are identical - the synthetic
   input is ideal: `touch /sdcard/download/softisp-synth-input`.
2. Arm the capture. Either automatically, 10 s after the pipeline starts:

   ```bash
   touch /sdcard/download/softisp-capture-on-start
   ./shim-debug.sh reload        # or am start -W -n ... after backgrounding
   ```

   or on demand, from the shim control intent (the activity must be in front):

   ```bash
   ./shim-debug.sh capture
   ```

   Both write `/sdcard/download/capture_display.bin` (the NCHW f32 display
   tensor) and `/sdcard/download/capture_surface.bin` (the exact pixels
   presented to the swapchain, `SSPC` + width + height + RGBA rows) from the
   *same* frame. `softisp-burn-surface-dump` still dumps only the tensor to
   `burn_display_tensor.bin` (delete the file to re-arm).
3. For the compositor path (optional), take a screenshot (power +
   volume-down) while the preview is live; it lands in
   `/sdcard/Pictures/Screenshots/`. To hold exactly the captured frame on
   screen instead, also `touch /sdcard/download/softisp-freeze-on-capture`
   before the launch and screenshot at leisure.
4. Read the geometry from the log:
   `grep "surface pack:" /sdcard/download/softisp-app.log | tail -1`
   - it prints `display WxH` and `rotate N`.
5. Compare:

   ```bash
   python3 scripts/screen_vs_dump.py \
       /sdcard/download/capture_display.bin 1296 970 \
       /sdcard/download/capture_surface.bin 3
   ```

   Pass a screenshot path instead of the surface capture to check the
   compositor step too (`latest` picks the newest screenshot).

The report prints the expected/actual channel means, the absolute-error
percentiles and a permutation table - a channel swap shows up as a small mean
delta under `bgr`/`grb` and a large one under `rgb`. The window origin inside
the screenshot is recovered from the image rect, so the status bar does not
matter.

A large error with matching means usually means the screenshot is of a
different (or stale) frame: the surface keeps the last presented image, so
take the screenshot while the preview is live. Both files are captured
imagery - analyze them locally and delete them afterwards (AGENTS.md §6).
