# 2026-12-22 — DirectVulkan AHB input/output wiring

Device symptom: the DirectVulkan engine runs but rejects every frame with
`invalid input: DirectVulkanEngine requires input and output AHardwareBuffers`
(`cam-rust/cam-vulkan/src/engine.rs:227`). The worker log showed
`config input_ahb=true dma_buf=false direct=false mnn=false` and no AHB-window
lines, even though the output AHB switch was on.

## Root cause

The DirectVulkan-specific AHB wiring in the worker was gated on a concrete-type
downcast plus a compile-time feature:

- `anw/src/pipeline_runner/worker.rs:806-818` (origin/master):
  `let direct = engine.as_any().downcast_ref::<DirectVulkanEngine>();`
  `let direct_active = direct.is_some();`
  and `let uses_ahb = mnn.is_some() || burn_active;` in the non-`direct_vulkan`
  build.
- The production APK builds `softisp-anw` with the default features
  (`build-apk.sh`), and the DirectVulkan engine is `dlopen`ed from
  `libcam_vulkan.so` by the shim. So `direct_active` is `false` at runtime even
  though the engine really is DirectVulkan.
- Even in a `direct_vulkan`-feature build the downcast would fail across the
  shared-library boundary: `TypeId` is not stable there. This is the same
  reason the GPU hooks are reached through `IspEngine::as_gpu()` instead of a
  downcast (`cam-rust/cam-isp/src/engine.rs:655-661`).

Consequences of `uses_ahb == false` with a DirectVulkan engine:

1. No output AHB slot is created (`ahb_wanted` is false), so
   `params.output_ahb` is never set.
2. The DirectVulkan process arm at `worker.rs:1699` is skipped, so the frame
   takes the generic path.
3. The generic path only hands an AHB lease to the presenter when
   `out.external_data.is_some()`. `IspFrame::new_external` leaves
   `external_data` `None`, so even a written AHB would have been released and
   never displayed.

The engine therefore received no output AHB (and its input AHB was not wired
through the DirectVulkan-specific logic).

## Fix

### 1. Reach the AHB capability through the engine trait

`anw/src/pipeline_runner/worker.rs` now asks the engine, exactly the way Burn's
GPU hooks are reached (`IspEngine::as_gpu` → `GpuEngine`), instead of matching
a name or downcasting:

```rust
let ahb_native = engine.as_ahb().is_some_and(|ahb| ahb.output_handoff());
let uses_ahb = worker_uses_ahb(mnn.is_some(), burn_active, ahb_native);
```

`IspEngine::as_ahb` returns `Option<&dyn AhbEngine>` (default `None`);
`AhbEngine::output_handoff` says the engine writes the display into the
caller's output AHB and returns no owned bytes. `DirectVulkanEngine` implements
both (`cam-rust/cam-vulkan/src/engine.rs`). Because this is trait-object
dispatch inside the engine's own `.so`, it survives the `dlopen` boundary where
`TypeId`-based downcasts do not.

Why this seam over the alternatives:

- **Extending `EngineCapabilities`** (option 1) was evaluated: it is
  `#[repr(C)]` registry data and would work, but it is a crossing type, so one
  new bit costs an ABI bump *and* edits to every explicit capability literal
  (cam-isp tests, `neural.rs`, cam-rectifier) plus the registration callbacks,
  for a bit only the worker's per-frame path reads. The static registry caps
  answer "what does this engine do" for **selection**; the AHB handoff is a
  per-frame worker decision.
- **Implementing `GpuEngine`** (option 2) is rejected: `GpuEngine` is the
  wgpu-runtime contract (`gpu_handles()` returns wgpu device/queue pointers)
  and DirectVulkan has its own `ash` context, no wgpu. Worse,
  `burn_active = engine.as_gpu().is_some()` (worker.rs) gates Burn-only
  behaviour, so returning `Some` for DirectVulkan would route it through the
  Burn branches.

Either seam needs `ENGINE_ABI_REVISION` bumped because the `IspEngine` vtable
changed; this one is 4 → 5 in `cam-rust/cam-types/src/dynamic.rs`.

The `#[cfg(feature = "direct_vulkan")]` gates on the DirectVulkan process arm,
the warmup guard and the camera-AHB policy are removed; the feature only gates
the static registration of the engine, not the runtime behaviour.

### 2. Bind the camera AHB directly

`worker.rs` (camera-AHB selection) now binds `frame.ahb` whenever
`input_ahb_ok`, regardless of the dma-buf capability. `DirectVulkanEngine`
imports the AHB itself (as a sampled `VkImage` via
`dv_run_ahb_image_isp`, or its dma-buf fd via `dv_run_ahb_fd_image_isp`) and
owns stride handling. MNN/Burn keep the previous policy byte-for-byte: for them
`ahb_native` is false, so the old and new expressions are identical.

The warmup guard now only requires the output slot; the input is the camera
AHB, which the engine imports itself.

### 3. Output AHB window

With `ahb_native` true the existing branch
`!gpu_ahb_used && !gpu_image_used && !burn_active && mnn.is_none()` runs:
it takes the output slot lease, calls `begin_gpu_window(MAP_OWNER_WORKER)` and
sets `params.output_ahb`. The DirectVulkan process arm then hands the lease to
the presenter in `Done.ahb` (the display path), instead of the generic path
that would release it.

### 4. Initial mapping owner

`AhbOutputSlot::begin_gpu_window` (`anw/src/ahb_output.rs`) refused to unlock a
freshly allocated slot: the allocation is CPU-mapped at creation but its
`map_owner` is `MAP_OWNER_FREE`, while the ownership check expects
`MAP_OWNER_WORKER`. The initial mapping is the worker's own, so it is tagged
with the caller's owner before the checked unlock. A window held by another
context (e.g. the preview read) is still refused, preserving audit defect #10.

## Normal path vs. GPU regulation fallback

Per the design directive the presenter/GPU pack is a **fallback** for older
Vulkan ICDs whose buffer/AHB shape requirements differ from ours, and the
normal path is the engine writing the display AHB (and reading the input AHB)
directly with zero copy. This change wires exactly that normal path for
DirectVulkan:

- **Output (normal):** DirectVulkan writes the display image straight into the
  caller's output AHB (`dv_run_ahb_image_isp`); the presenter only hands that
  AHB to the compositor (Path B).
- **Input (normal):** the camera AHB is imported by the engine; no CPU copy or
  intermediate AHB is on the path.

**Deferred fallbacks (documented, not implemented here).** Engines are
exclusive — only one engine is active in the process at a time — so a fallback
lives inside the active engine's own `.so` and Vulkan session/device; there is
no cross-engine sharing requirement.

- *Input regulation:* the normal path is the camera AHB imported by
  `create_sampled_ahb_image` (`cam-rust/cam-vulkan/direct_vulkan/direct_vulkan.cpp`), which
  already probes the driver-reported format and then explicit normalised
  fallbacks. If an ICD still cannot import our AHB shape, the equivalent GPU
  fallback would import the camera AHB as a raw external-memory buffer, run a
  compute pass on the DV `VkDevice` that regulates it into a DV-supported
  image/buffer, and bind that to the ISP dispatch. The hook is
  `create_sampled_ahb_image`/`get_input_image` inside cam-vulkan (same device,
  same queue, so caches and buffers are shared). Deferred until an ICD that
  needs it is available to test; the worker-side `AhbInputSlot` CPU staging is
  not the intended fallback.
- *Output regulation:* if an ICD cannot import the display AHB as a storage
  image, the fallback would pack the engine output into a display-compatible
  AHB on the GPU inside cam-vulkan (same session), and the presenter would only
  display the result. DirectVulkan currently requires `output_is_image` and
  reports the engine error otherwise. Deferred for the same reason.

## Tests

Hermetic tests added:

- `cam-isp` `ahb_capability_is_reached_without_a_backend_name` — a probe
  engine whose backend name is `"unrelated_engine_name"` still exposes the AHB
  contract through `as_ahb`, proving no name string is consulted.
- `worker.rs` `ahb_native_alone_needs_the_ahb_slots` — `worker_uses_ahb(false,
  false, true)` must be true (the regression), with the other engines
  unchanged.

The AHB allocation/window fixes need an Android device (no AHB on the host), so
they are covered by the device run below.

## Expected log lines on the next device run

- `worker N: config input_ahb=true ahb_native=true mnn=false` (was
  `direct=false`).
- `worker N: output AHB on (presenter consumes AHB)` once (was never printed).
- No `process failed: invalid input: DirectVulkanEngine requires input and
  output AHardwareBuffers`.
- No `AHB output GPU window failed: ...` (if it appears, the mapping owner is
  still wrong).
- If the input AHB cannot be imported: an engine `Pipeline(...)` error naming
  the import path, which is where the deferred input-regulation fallback would
  hook in.

## Assumptions

- `DirectVulkanEngine::as_ahb()` is `Some` and reports `output_handoff() ==
  true`; other engines leave the default `None`.
- The camera AHB is RAW16 and importable by DirectVulkan (`ahb_import=1` on the
  device: `driver=Adreno (TM) 642L dma_buf=0 ... ahb_import=1`).
- The output slot is an `R8G8B8A8` image with `GPU_FRAMEBUFFER |
  GPU_SAMPLED_IMAGE`, which `dv_run_ahb_image_isp` accepts.

## Verification commands

Not run here (the main agent owns builds). On the parent checkout:

```bash
cargo fmt --all -- --check
cargo clippy -p softisp-anw --all-features --no-deps -- -D warnings
cargo test -p softisp-anw --lib --no-fail-fast
# device (user-owned install/launch):
./build-test-libs.sh --core
./shim-debug.sh deploy
```

## Follow-ups (for the parent to record)

- Enable the capture skip-CPU copy for DirectVulkan
  (`set_raw_ahb_input((burn_active || ahb_native) && !input_ahb_off)`) once
  the AHB-only path is device-verified; today the camera still makes a host
  copy the engine never uses.
- Revisit the compile-time capacity split in `anw/src/ahb_input.rs` with the
  GPU input-regulation fallback: AHB-native engines no longer create the
  pooled input slot, so that branch now only serves MNN.
