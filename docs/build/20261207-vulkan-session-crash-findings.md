# 2026-12-07 Vulkan/MNN session-create crash findings

## Symptom

On device, the shim app (`com.softisp.camera`) stopped during MNN Vulkan init
with the FUSED pipeline. Instrumented Rust logging showed:

- ONNX graph build: OK
- `MNN convert: starting ONNX->MNN (20040 bytes ONNX)`: OK
- `MNN convert: produced 26236 bytes`: OK
- `MNN load: creating interpreter from 26236 bytes`: OK
- `MNN load: interpreter ready`: OK
- `MNN probe: creating session backend=Vulkan threads=4 fp16_storage=false`: OK
- `MNN probe: session created`: never logged

The process died inside native MNN Vulkan session creation.

## Root cause

The project Vulkan passthrough loader resolved *device-level* commands
(`vkCreateFence`, `vkDestroyFence`, device/queue/command-buffer entry points)
through the instance `vkGetInstanceProcAddr`. The vendor Adreno ICD returns
`nullptr` for those through instance dispatch, so the loader handed MNN a null
function pointer and MNN jumped to `pc = 0` during session creation.

The deployed wrapper (`cam-rust/lib/arm64-v8a/vulkan.*.so`,
`vulkan.system.so` md5 `524f32f9…`, 277 840 bytes) predated the dispatch fix.
`scripts/gen_vulkan_loader.py` now:

- caches `vkGetDeviceProcAddr` per instance and resolves
  device/queue/command-buffer commands through it, falling back to instance
  GIPA only when a real instance exists;
- tracks multiple instances/devices instead of one global, and does not clear
  `g_gdpa` on `vkDestroyInstance` / `vkDestroyDevice` (MNN creates and destroys
  probe instances before running on a live one);
- never calls a null resolved entry point: an unresolved command returns a
  Vulkan error (`VK_ERROR_INITIALIZATION_FAILED` / `{}`) instead of jumping to
  `pc = 0`;
- gates verbose diagnostics behind `SOFTISP_VULKAN_DEBUG=1`; the default stays
  a one-line `unresolved <name>`.

## Reproduction (host, no app install)

The app's exact FUSED graph is reproducible at 1600×1200 with
`rotate_mode = 1`, `OutputFormat::PackedRgb`, bayer 0. The ONNX is 20 040
bytes, matching the app log byte-for-byte.

```bash
# 1. Dump the same ONNX the shim app composes.
cargo run -q -p cam-isp --example dump_fused_app_onnx -- /data/data/com.termux/files/usr/tmp/fused_app.onnx

# 2. Convert with the staged MNN tools + project loader (see .tmp/vkinit/conv).
L=.tmp/vkinit/gpu
MNN/build_isp/MNNConvert -f ONNX \
    --modelFile /data/data/com.termux/files/usr/tmp/fused_app.onnx \
    --MNNModel "$L/fused_app.mnn" --optimizeLevel 1

# 3. Run the session harness with the deployed wrapper set.
cd .tmp/vkinit
MNN_VULKAN_PLUGIN="$PWD/gpu/libMNN_Vulkan.so" \
SOFTISP_VULKAN_DEBUG=1 \
LD_LIBRARY_PATH="$PWD/old:$PWD/gpu:/system/lib64" \
    ./mnnsession gpu/fused_app.mnn
```

A/B result on this device (Redmi joyeuse, Adreno 618, LineageOS 22.2):

| wrapper | result |
| --- | --- |
| stale `vulkan.system.so` (`524f32f9…`) | `unresolved vkCreateFence`, then `SIGSEGV` at `pc 0` |
| regenerated `vulkan.system.so` (`e2645095…`, 373 456 bytes) | `session=0x…`, `runSession err=0` |

`scripts/test_vulkan_loader.py` covers both directions: a fake ICD that exposes
device commands only through `vkGetDeviceProcAddr` (expects `device=1`,
`instance=0`) and one that only exposes them through instance GIPA (expects
`device=0`, `instance=1`). It prints `vulkan loader dispatch tests: OK`.

## Deployed fix

`./build-test-libs.sh --loader-only` regenerates and rebuilds the wrappers;
`./push-test-libs.sh` stages them (and the core/MNN libs) to
`/sdcard/download`. The staged `vulkan.system.so` is now `e2645095…`
(373 456 bytes) and the app no longer needs a core rebuild for this fix.

The stale 277 KB wrappers were built before the registry/dispatch fix; do not
mix them with a core that expects the hardened loader.

## Constraints observed

- Copying `/vendor/lib64/hw/vulkan.adreno.so` over the project's
  `vulkan.*.so` wrapper slots is not a valid test: the vendor HAL needs
  `/vendor/lib64/libadreno_utils.so`, which is unavailable in the Termux /
  shim namespace where the copy is dlopen'd.
- Termux cannot launch the app by component (`am start` returns 0, no process),
  so the final on-device confirmation is a user-side reload after the staged
  libs are pushed.
- `logcat -d` and tombstones are not readable from the Termux shell in this
  environment; the app log is the reliable evidence. The shim now flushes
  startup and fatal lines to `/sdcard/download/softisp-app.log`.
