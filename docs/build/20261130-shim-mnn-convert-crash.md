# Shim test APK: native crash at ONNX→MNN conversion

Status: open — crash not yet re-exercised after the 2026-11-30 loader rename
(core now runs the `direct_vulkan` engine; see Findings log).

## Symptom

Every launch of `softisp-test.apk` (shim-only) dies with a native SIGSEGV
(`am_crash: … Native crash, Segmentation fault`) roughly 250 ms after the last
log line:

```
11-29 18:06:11.767 INFO [cam_isp::mnnengine] 290ms preserve_input_type: false, optimize_level: 1
11-30 02:06:12.021 am_crash: [com.softisp.camera, Native crash, Segmentation fault]
```

`preserve_input_type: false, optimize_level: 1` is logged immediately before
`convert_onnx_buffer(&onnx)` (`cam-rust/cam-isp/src/mnnengine.rs:1988-1996`),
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

## Leading hypothesis

`cam-rust/cam-isp/build.rs::mnn_convert_include_dir()` prefers vendored headers
`vendor/mnn/mnnconvert/include/converter` "pinned to the ABI of the checked-in
libMNNConvertDeps.so", but **`vendor/` does not exist in this checkout**, so the
fallback is the live `~/MNN/tools/converter/include` (HEAD `3ee10d52c`, .git
mtime Nov 28). If that checkout drifted from the checked-in
`libMNNConvertDeps.so` (built Nov 29 17:15), `mnn_convert_api.cpp` compiles
against a `modelConfig`/`cli` layout the .so does not have → segfault on the
first conversion call. build.rs itself documents this exact failure mode.

## Findings log

- 2026-11-30: crash confirmed via `logcat -d -b events` (`am_crash`,
  `am_proc_died`); BAL blocks from Termux also visible (`Background activity
  launch blocked`) — separate issue, intermittent.
- 2026-11-30: project Vulkan loader renamed to `libsoftisp_vulkan.so`
  (see `docs/guides/SOFTISP_VULKAN_LOADER.md`); the core is now built with
  `DIRECT_VULKAN=1` so the shim runs the `direct_vulkan` engine and does not
  enter `convert_onnx_buffer` at startup. The MNN conversion crash remains
  to be reproduced and root-caused with this build — next: launch, flush the
  ring (`./shim-debug.sh log`), confirm `engine direct_vulkan` and no
  `am_crash`, then revert to the `mnn` engine to reproduce.
