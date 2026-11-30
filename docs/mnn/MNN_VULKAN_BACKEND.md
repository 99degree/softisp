# MNN Vulkan GPU Backend — Working

MNN runs on **Vulkan (Adreno GPU)** with real inference timing:

```
$ bench_mnn_gpu .mnn_bench_16958.mnn 5 50 2
  actual backend: Vulkan (7)
  avg:   17.949 ms  (55.7 FPS)
  model: 10.9 GFLOP, 5.8 MB
```

## Two issues fixed

1. **MNN_SEP_BUILD plugin loading**: MNN compiles backends as separate `.so` files. Each backend self-registers via a static initializer (`gResistor → MNNInsertExtraRuntimeCreator()`), but this only fires when the `.so` is `dlopen`'d. `libMNN.so` does NOT auto-load plugins. Fix: `ensure_vulkan_loaded()` calls `dlopen("libMNN_Vulkan.so")` in `mnn_session_create()`.

2. **Vulkan loader binding**: `libMNN_Vulkan.so` links the Vulkan loader
   directly via `DT_NEEDED` — MNN's `vulkan_wrapper.cpp` `dlopen("libvulkan.so")`
   path is not compiled into these builds. Fix: `scripts/build_mnn_libs.sh`
   retunes the NEEDED entry to the project loader `libsoftisp_vulkan.so`
   (built by `anw/build.rs`), so the platform loader's name `libvulkan.so` is
   never shipped.

Both are required — loading `libMNN_Vulkan.so` without
`libsoftisp_vulkan.so` still fails silently.

## Runtime libs in `cam-rust/lib/aarch64-v8a/`

| Library | Source | Purpose |
|---------|--------|---------|
| `libMNN.so` | `~/MNN/build` | MNN core |
| `libMNN_Vulkan.so` | `~/MNN/build` | Vulkan backend plugin |
| `libsoftisp_vulkan.so` | built by `anw/build.rs` | project Vulkan loader (`DT_NEEDED` target; forwards to the Adreno HAL or the system loader) |
| `libMNNConvertDeps.so` | `~/MNN/build` | ONNX→MNN converter deps |
