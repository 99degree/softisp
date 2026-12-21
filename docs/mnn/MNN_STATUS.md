# MNN Backend Status

## Current State

| Component | Status | Notes |
|-----------|--------|-------|
| C++ FFI wrapper (`cam-mnn/mnn_sys/`) | ✅ Compiles | `mnn_wrapper.cpp` builds via `cam-mnn/build.rs` |
| Rust MNN engine (`cam-mnn/src/engine/`) | ✅ Compiles | No feature flag — every `cam-mnn` target is MNN-side (backend extraction C1-C3) |
| MNN runtime libs (`libMNN.so`) | ✅ Present | `cam-rust/lib/aarch64-v8a/libMNN.so` |
| MNN Vulkan backend (`libMNN_Vulkan.so`) | ✅ Present | `cam-rust/lib/aarch64-v8a/libMNN_Vulkan.so` |
| Vulkan loader (`libsoftisp_vulkan.so`) | ✅ Present | `cam-rust/lib/aarch64-v8a/libsoftisp_vulkan.so` |
| MNN convert (`libMNNConvertDeps.so`) | ✅ Present | `cam-rust/lib/aarch64-v8a/libMNNConvertDeps.so` |
| cam-mnn tests | ⚠️ Link-dependent | Need `LD_LIBRARY_PATH` pointing to libs; CI `rust-test-mnn` runs them |
| `libmnn_convert_api.a` | ✅ Present | Static convert API built via `build.rs` |
| `libmnn_vulkan_init.a` / `libmnn_vulkan_stubs.a` | ✅ Present | Vulkan init + stubs for VulkanFuse |
| `libmnn_wrapper.a` | ✅ Present | C++ MNN wrapper static lib |

## What Works

```bash
cd cam-rust
export LD_LIBRARY_PATH=$PWD/lib/aarch64-v8a

# Check compilation
cargo check -p cam-mnn    # ✅ Passes (with the MNN libs available)

# Build with MNN
cargo build -p cam-mnn      # ✅ Builds
```

## Required to Run MNN Tests

```bash
export LD_LIBRARY_PATH=$PWD/cam-rust/lib/aarch64-v8a
cargo test -p cam-mnn --lib --no-fail-fast
```

Libraries must be on `LD_LIBRARY_PATH` at link time and runtime. Without them, `cam-mnn` does not build — cam-isp's hermetic tests (no MNN) still pass.

## MNN Buffer Tests (no runtime needed)

The `cam-mnn/src/buffer/` module provides zero-copy buffer abstractions:
- `MemfdBuffer` — memfd-backed buffer for DMA
- `CmaBuffer` — contiguous memory allocator buffer
- `MnnBuffer` — generic trait over MNN tensor memory

These can be tested without libMNN.so:
```bash
cargo run --example mnn_memfd_test -p cam-mnn
```
