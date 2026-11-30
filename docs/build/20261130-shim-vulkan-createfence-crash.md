# Shim APK `vkCreateFence` crash and Vulkan HAL chain fix (2026-11-30)

## Symptom

After rebuilding/pushing the core and MNN runtime libs and relaunching the
installed `softisp-test.apk`, the app dies about 300 ms into startup, before any
frame is processed. The app log ends at:

```text
INFO [cam_isp::mnnengine] 271ms ONNX ... 25608 bytes for MNN conversion
WARN [cam_isp::mnnengine] 271ms chain contains fused isp.* ops — forcing fp32 tensor storage
INFO [cam_isp::mnnengine] 271ms preserve_input_type: false, optimize_level: 1
```

The tombstone reports a null-pointer call in thread `android_main`:

```text
signal 11 (SIGSEGV), code 1 (SEGV_MAPERR), fault addr 0x0
#00 pc 0000000000000000  <unknown>
#01 pc 0000000000248e10  /memfd:softisp_libMNN_Vulkan.so (deleted)
#04 pc 00000000000818ec  /memfd:softisp_libMNN.so (deleted)
#09 pc 00000000004c3fec  /memfd:softisp_libsoftisp.so (deleted)
```

`addr2line` resolves frame #09 to `mnn_session_create` at
`cam-rust/cam-isp/mnn_sys/mnn_wrapper.cpp:262`, called from
`MnnInterpreterSafe::create_session` and `softisp::app::Preview::new`.

Immediately before the SIGSEGV, logcat contains:

```text
E vulkan  : invalid vkGetInstanceProcAddr(VK_NULL_HANDLE, "vkCreateFence") call
I RustStdoutStderr: [softisp-vulkan] unresolved vkCreateFence
```

## Reproduction

```bash
./shim-debug.sh core
./shim-debug.sh launch
sleep 18
./shim-debug.sh logs
./shim-debug.sh verify
```

The shim MD5 verification passes for the staged files, but the crash is not a
stale-binary problem: the same core/MNN hashes previously processed 150 frames
in `/sdcard/download/softisp-app.log.1`.

## Diagnosis

Two independent defects combine in the hot-load path.

### 1. The vendor hwvulkan HAL cannot be copied into the app namespace

`anw/build.rs` staged `/vendor/lib64/hw/vulkan.adreno.so` as
`vulkan.system.so` and gave `libsoftisp_vulkan.so` a `DT_NEEDED` entry for it.
That HAL has vendor-only dependencies that are not visible to the app namespace:

```text
dlopen failed: library "libadreno_utils.so" not found: needed by
/memfd:softisp_vulkan.system.so (deleted) in namespace clns-9
```

The installed HAL at its absolute vendor path can be loaded, but a copied file
cannot. The fix stages the user-provided Turnip Freedreno HAL
`/sdcard/download/libvulkan_freedreno.so` instead: it has only
`libm/libz/libdl/libc` dependencies and exports the same `HMI` entry the project
loader expects. An earlier experiment that only guarded
`vkGetInstanceProcAddr()` in the loader was reverted: the patched loader still
crashed, confirming that the GIPA contract alone was not the whole root cause.

### 2. Generated wrappers resolved with the wrong Vulkan handle

Each generated wrapper caches a function pointer from `resolve()`:

```cpp
static Fn fn = reinterpret_cast<Fn>(resolve(reinterpret_cast<VkInstance>(device), "vkCreateFence"));
```

`resolve()` ignored that handle and queried the backend with the loader's global
`g_instance`. MNN probes `vkGetInstanceProcAddr(VK_NULL_HANDLE, "vkCreateFence")`,
receives the non-null wrapper, then invokes it. When `g_instance` is still null,
the backend rejects the non-global command, returns null, and the wrapper calls
that cached null pointer.

## Fix

### Turnip Freedreno hwvulkan HAL

- `anw/build.rs` stages `/sdcard/download/libvulkan_freedreno.so` (falling back
  to the Termux Mesa package) into both runtime lib directories, verifies its
  SONAME, and adds `DT_NEEDED libvulkan_freedreno.so` to
  `libsoftisp_vulkan.so`. The platform loader name `libvulkan.so` is never
  bundled.
- `scripts/gen_vulkan_loader.py` tries `libvulkan_freedreno.so` first and opens
  it via the existing `HMI` path; `/vendor/lib64/hw/vulkan.adreno.so` remains a
  last-resort fallback.
- `android-shim-app/src/lib.rs` loads `libvulkan_freedreno.so` from the upload
  directory into an anonymous memfd before `libsoftisp_vulkan.so`, so bionic
  satisfies the loader's dependency from the staged file.
- `push-test-libs.sh` pushes and verifies the SONAME; `shim-debug.sh verify`
  includes the file in its MD5 set; `build-apk.sh` verifies the bundled copy,
  SONAME, and loader dependency for the normal APK.

### GIPA contract and wrapper resolution

`scripts/gen_vulkan_loader.py` now rejects non-global query names when the
instance is null:

```cpp
if (instance == VK_NULL_HANDLE && !is_global_vulkan_name(name)) return nullptr;
```

That stops MNN from caching a `vkCreateFence` wrapper during its initial invalid
probe. Generated wrappers resolve through the stored instance:

```cpp
auto fn = backend(g_instance, name);
```

Regenerate `vulkan_loader/softisp_vulkan_loader.cpp`; do not hand-edit generated output.

## Verification plan

1. Regenerate the loader and rebuild:
   `python3 scripts/gen_vulkan_loader.py && ./shim-debug.sh core`.
2. Confirm the chain:
   - `readelf -d cam-rust/lib/arm64-v8a/libsoftisp_vulkan.so` shows
     `NEEDED libvulkan_freedreno.so`;
   - `readelf -d cam-rust/lib/arm64-v8a/libvulkan_freedreno.so` shows
     `SONAME libvulkan_freedreno.so`.
3. Push and relaunch: `./push-test-libs.sh && ./shim-debug.sh launch`.
4. Capture `./shim-debug.sh logs` and confirm:
   - `./shim-debug.sh verify` reports MD5 PASS with 10 libraries;
   - no `unresolved vkCreateFence` / `invalid vkGetInstanceProcAddr` lines;
   - `stats` frames start incrementing.
5. Host gates:
   `python3 -m py_compile scripts/gen_vulkan_loader.py`,
   `cargo fmt --all -- --check`, and
   `cargo clippy -p softisp-anw --all-features --no-deps -- -D warnings`.

## Current status

The build and push steps pass. `libsoftisp_vulkan.so` now has
`NEEDED libvulkan_freedreno.so`, and the staged Freedreno HAL has the matching
SONAME and only system-library dependencies. The stale `vulkan.system.so` and
`libsoftisp_vulkan_adreno.so` copies are removed from `/sdcard/download`.

The user installed shim APK `559e4545f7adac402a77d3e6b93dfadb` and launched it
at 18:53. That session logged successful memfd loads of
`libvulkan_freedreno.so` and `libsoftisp_vulkan.so`, forwarded `android_main` to
`libsoftisp.so`, selected `mnn_vulkan_a`, and reached ONNX→MNN conversion at
392 ms. There were no `dlopen failed`, `libadreno_utils.so`, invalid
`vkGetInstanceProcAddr`, unresolved `vkCreateFence`, tombstone, or `SIGSEGV`
lines. It did not reach `[stats] frames processed`; the process was gone by
18:56 and no crash buffer entry was available. That log still contained the
old session's stale `vulkan.system.so` / `libsoftisp_vulkan_adreno.so` MD5
lines, so `shim-debug.sh verify` cannot be considered clean for that run.

After rebuilding MNN runtime libs and pushing the cleaned 9-library set,
`push-test-libs.sh` succeeded and `shim-debug.sh verify` reported MD5 PASS for
those 9 files. Termux `am start` still cannot create `com.softisp.camera`, so a
fresh user-side launcher start is required before frame-increment verification
is complete.

## Follow-up: shim APK not logging to file

### Symptom

After the loader-chain rebuild, `/sdcard/download/softisp-app.log` and
`softisp-app.log.1` are absent entirely. Launch/control intents do not create
them, and `logcat` shows no fresh `softisp-shim` or `RustStdoutStderr` lines.

### Evidence

- The installed package is the expected shim-only APK
  (`f618de72ab4b4d7d9e5f37d3c191803f`, `lib/arm64-v8a/libsoftisp_shim.so` only),
  but its install path changed at 18:00:46 after a user-side reinstall. The staged
  runtime libraries in `/sdcard/download` were refreshed at 18:01, including
  `vulkan.system.so`, so the upload directory itself is writable and populated.
- `ps -A` shows no `com.softisp.camera` process after repeated `am start`
  attempts, including `--user 0`, `FLAG_ACTIVITY_NEW_TASK`,
  `FLAG_ACTIVITY_BROUGHT_TO_FRONT`, `--include-stopped-packages`, and the
  explicit `android.intent.action.MAIN` + `LAUNCHER` category.
- `logcat -c` followed by `am start` produces no `softisp-shim`,
  `RustStdoutStderr`, `NativeActivity`, tombstone, or `ActivityTaskManager: START`
  line for `com.softisp.camera`. The same Termux `am start` also fails to launch
  `com.android.settings/.Settings`, so this is not specific to the shim app.
- `cmd package list packages -U` shows `com.softisp.camera uid:10285`, and the
  package is not disabled. The component name is valid: a deliberately bogus
  activity returns `Error type 3`, while `ShimActivity` does not.
- `anw/src/app.rs::android_main` calls `crashlog::install()` before any ISP work,
  and `crashlog::resolve_log_path()` creates the file on first append. Therefore a
  missing file means the core entry point never ran, not that the logger failed
  to flush.

### Root cause

The Termux `am` wrapper (`com.termux.termuxam.Am`, UID 10037) prints
`Starting: Intent { ... }` but does not actually get the activity started on this
device — there is no matching `ActivityTaskManager: START` record and no process.
Since the app never starts, neither the shim nor the core executes, so no log file
is created. Separately, `auto-debug.sh launch()` starts with `rm -f "$LOG"`, so
that loop deliberately removes the previous log; when the following launch fails
to create a process the upload directory is left with no `softisp-app.log` at all.

The control-intent channel itself is fine, but the shim no longer depends on a
later intent to make a file exist. Its log sink is continuous: the first
`[shim] launcher started` line is appended to `/sdcard/download/softisp-app.log`
as soon as `android_main` runs, before any library is loaded or any crash can
happen. The same intent channel also controls that sink: `softisp_cmd=log_on`
and `softisp_cmd=log_off` enable and disable file output, while
`softisp_cmd=log` replays the in-memory ring. The core's
`output AHB=on/off verbose=on/off` switch line and all other `log::` records are
written continuously by `crashlog::install_logger()` once the core starts. Both
`shim-debug.sh cycle` and `auto-debug.sh launch` still send the `log` intent
before MD5 comparison so the ring is fully replayed.

### Verification after a user-side launch

Launch the app from the Android launcher (or another method that really creates
the process), then:

```bash
ps -A | grep com.softisp.camera
stat -c '%y %s' /sdcard/download/softisp-app.log
./shim-debug.sh log
./shim-debug.sh logs
./shim-debug.sh verify
```

`./shim-debug.sh log` is optional now but still useful: it replays any ring lines
that were dropped from the file by an explicit `log_off`. `verify` should report
all libraries including `libvulkan_freedreno.so`, and `logs` should show
`HAL ready via HMI: libvulkan_freedreno.so id=vulkan`, no
`unresolved vkCreateFence`, and increasing `[stats] frames processed`.
