# MNN AHB input zero-copy hardening and output feasibility (2026-11-29)

## Scope

This change adds one missing piece to the existing MNN engine AHB input path:
the frame-input tensor's AHB binding is verified and restored immediately before
every inference, instead of only at `prepare()`/pointer-change time. Device
verification is intentionally pending; only `cargo fmt` was run. The second half
of this document refreshes the output-AHB feasibility verdict against the
current tree.

## Input symptom and root cause

The engine already accepts `ProcessParams::input_ahb`, binds it before
`resizeSession()`, and skips `copyFromHostTensor()` when the session input tensor
carries `MNN_MEMORY_AHARDWAREBUFFER`. That works for the first frame after a
resize/pointer change. It does not guarantee the binding survives the next
`runSession()`: MNN's Vulkan backend re-acquires tensors during execution, and
the output tensor is known to lose its AHB flag after every run. The input
tensor is fed from `DYNAMIC_SEPERATE` storage, but nothing in the current code
verifies that its flag is still set before the next run. If the flag was
cleared, the wrapper uploads from the AHB's CPU mapping — a hidden host→device
copy — while the caller still believes the frame is zero-copy.

The earlier black-frame regression was caused by skipping the host fallback
whenever `frame.ahb.is_some()`. That fallback must stay: a rejected AHB import
must never feed an empty tensor. The fix here therefore only restores the AHB
binding when it is safe, and leaves the existing host-upload path intact when
the rebind fails.

## Fix

- `mnn_tensor_ahb_binding()` (new C++ glue) reports whether a named session
  tensor is currently AHB-backed and which `AHardwareBuffer*` it holds.
- `MnnEngine::run_prepared()` checks that pointer before inference. When it no
  longer matches `PreparedMeta::input_ahb_ptr`, the single frame input tensor is
  rebound through `mnn_rebind_ahb_device_memory()`; no session-wide resize is
  performed.
- On rebind failure the glue restores backend-owned device memory, Rust clears
  the recorded pointer so the next frame retries, and inference proceeds from
  the caller's host bytes.
- `SOFTISP_MNN_AHB_INPUT=0|false|off|no` disables the per-frame verification and
  restores the old resize/pointer-change-only behaviour.

Camera RAW16 AHBs remain a special case: a sampled-image-only buffer cannot back
MNN's `VkBuffer` import, and the capacity gate already rejects it. The worker
keeps the stable BLOB input slot for that case, so the verified path is
zero-copy at the MNN boundary; camera-to-host de-stride is still required until
a camera buffer with `GPU_DATA_BUFFER` usage is available. The direct Vulkan
fd path covers that camera case on dma_buf-capable drivers.

## Pending verification (not run in this change)

- `cargo fmt --all` only; no clippy/test/device run, per request.
- On-device: confirm no new `AHB input import ... failed` or
  `input AHB rebind failed` lines, non-black frames, and a measurable drop in
  host upload time when the stable BLOB input slot is active.
- Keep the host fallback; do not skip `frame.data` based on `frame.ahb`.

## Output feasibility refresh

### Verdict

Binding a caller-owned AHB to MNN's Vulkan output tensor is still feasible, and
the current fork already does it. Turning MNN's *own* output buffer into an AHB
is not feasible: there is no public ownership-transfer or export API. The
practical choices remain:

1. `copyToHostTensor()` into an AHB CPU mapping — works everywhere, still a copy.
2. `setDevicePtr(ahb, MNN_MEMORY_AHARDWAREBUFFER)` before `onAcquire()` — real
   device memory, no device→host copy, but fragile and driver-dependent.

### Why option 2 needs a per-run guard

`mnn_run_ahb_output()` now re-binds the output AHB before every `runSession()`
when MNN has cleared the flag or replaced the device pointer. That is required:
a bind performed only in `prepare()` does not survive MNN's per-run
re-acquisition, which is exactly the historical `AHB output binding lost`
warning and host-copy fallback. The rebind checks the real AHB descriptor and
tensor capacity before calling `setDevicePtr`, and returns `-10` if the binding
cannot be restored; Rust then falls back to a host copy into the same mapping so
the frame is never dropped.

### Remaining blockers / risks

- No AHB acquire/release fence is imported or exported. `Tensor::wait()` is an
  internal Vulkan fence wait, not a cross-API visibility guarantee. The CPU
  `busy` flag is a software protocol; tearing/stale reads are still possible.
- Capacity must cover the Vulkan tensor's aligned size. The 16× power-of-two
  output slot and the descriptor-based check are load-bearing; do not shrink
  them.
- AHB extensions are probed by the fork but not explicitly added to device
  creation. Drivers that do not enable them fail the import; the fallback keeps
  the pipeline correct.
- API 26+ is required. The app fails closed below that.
- Geometry changes force a fresh slot and a new prepare; a same-geometry AHB
  pointer swap without re-acquire keeps the old `VkBuffer`.

### Recommendation

Keep the AHB output path enabled with the host-copy fallback. Treat the new
input-side verification as the symmetric hardening step; do not remove either
fallback until a device run confirms the flags, fences, and pixel stats together.
