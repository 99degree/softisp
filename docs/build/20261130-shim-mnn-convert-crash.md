# Shim test APK: native crash at ONNX→MNN conversion

Status: **root-caused upstream** — the crash was never in the ONNX→MNN
conversion itself. It was the project Vulkan loader resolving device-level
commands through `vkGetInstanceProcAddr`; the Adreno ICD returns `nullptr`
for those, and MNN jumped to `pc = 0` while creating its Vulkan session
immediately after the convert logs. Fixed upstream 2026-12-07 in
`scripts/gen_vulkan_loader.py` (see `docs/build/20261207-vulkan-session-crash-findings.md`,
commits `672879be` / `fa4cb9a3` / `af0ab6ac`); carried through the
2026-12-08 reconcile merge (`11058e91`).

## Symptom

Every launch of `softisp-test.apk` (shim-only) dies with a native SIGSEGV
(`am_crash: … Native crash, Segmentation fault`) roughly 250 ms after the last
log line:

```
11-29 18:06:11.767 INFO [cam_isp::mnnengine] 290ms preserve_input_type: false, optimize_level: 1
11-30 02:06:12.021 am_crash: [com.softisp.camera, Native crash, Segmentation fault]
```

`preserve_input_type: false, optimize_level: 1` is logged immediately before
`convert_onnx_buffer(&onnx)` (`cam-rust/cam-mnn/src/engine/session_build.rs:167-182` — the
`preserve_input_type`/`optimize_level` log at `:173`, the call at `:182`),
so the fault is inside `mnn_convert_onnx_to_mnn_buffer` in
`libMNNConvertDeps.so` (or in the `mnn_convert_api.cpp` wrapper around it).

No `MNN engine loaded`, no probe-session line, no FATAL/panic appears anywhere
in `/sdcard/download/softisp-app.log`. Confirmed crash, not a hang:
`am_crash` + `am_proc_died` for pids 19204 / 19415 / 19639.

## Environment facts

- Installed APK sha256 == local `target/debug/apk/softisp-test.apk` (no reinstall needed).
- Pushed `libsoftisp.so` md5 == local `target/aarch64-linux-android/debug/libsoftisp.so`
  (`7e8edc77…`) — rebuilt from HEAD `bce2fb7d` in this session.
- MNN runtime libs pushed from `cam-rust/lib/arm64-v8a/` (built Nov 29 17:15).
- Termux cannot read other-app logcat / tombstones → no symbolized backtrace
  available on-device.

## Leading hypothesis — DISPROVEN (2026-12-09)

`cam-rust/cam-isp/build.rs::mnn_convert_include_dir()` prefers vendored headers
`vendor/mnn/mnnconvert/include/converter` "pinned to the ABI of the checked-in
libMNNConvertDeps.so", but **`vendor/` does not exist in this checkout**, so the
fallback is the live `~/MNN/tools/converter/include` (HEAD `3ee10d52c`, .git
mtime Nov 28). If that checkout drifted from the checked-in
`libMNNConvertDeps.so` (built Nov 29 17:15), `mnn_convert_api.cpp` compiles
against a `modelConfig`/`cli` layout the .so does not have → segfault on the
first conversion call. build.rs itself documents this exact failure mode.

**Disproven by dates:** the `~/MNN` tree is clean with HEAD `3ee10d52c`
authored 2026-11-27 17:16, and `libMNNConvertDeps.so` was built 2026-11-29
12:23 *from that same tree* — headers and .so cannot have drifted. The
crash site was also misattributed: the convert call succeeds (its log line
is the last one seen), and the fault is in the session creation that follows.

## Findings log

- 2026-11-30: crash confirmed via `logcat -d -b events` (`am_crash`,
  `am_proc_died`); BAL blocks from Termux also visible (`Background activity
  launch blocked`) — separate issue, intermittent.
- 2026-11-30: project Vulkan loader renamed to `libsoftisp_vulkan.so`
  (see `docs/guides/SOFTISP_VULKAN_LOADER.md`); the core is now built with
  `DIRECT_VULKAN=1` so the shim runs the `direct_vulkan` engine and does not
  enter `convert_onnx_buffer` at startup.
- 2026-12-09: after rebasing onto `origin/master` (`11058e91`), the loader
  naming split was found: the reconcile merge kept the 2026-11-30
  `libsoftisp_vulkan.so` *binding* (`cam-isp/build.rs` `-lsoftisp_vulkan`,
  `retune_mnn_libs`) while the shim, `push-test-libs.sh`, `build-apk.sh` and
  `SOFTISP_VULKAN_LOADER.md` had moved to the wrapper scheme
  (`vulkan.*.so` files, shared SONAME `vulkan.system.so`, shim preselects
  the family variant). Nothing built or pushed `libsoftisp_vulkan.so`
  anymore, so core/MNN `DT_NEEDED` silently resolved against a stale
  pre-GDPA copy in `/sdcard/download`. Aligned the whole chain to
  `vulkan.system.so`: link-time alias `libsoftisp_vulkan.so` now carries
  SONAME `vulkan.system.so`, retune targets `vulkan.system.so` (with
  migration from `libsoftisp_vulkan.so`), and the runtime `dlopen`
  preferences (`gpu_probe`, `vulkan_display`) ask for `vulkan.system.so`.
