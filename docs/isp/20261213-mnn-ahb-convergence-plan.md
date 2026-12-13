# MNN AHB path: convergence plan toward the Burn contract

Status: plan, 2026-12-13. Companion to
[`20261213-burn-mnn-ahb-alignment.md`](20261213-burn-mnn-ahb-alignment.md)
and [`../architecture/BURN_FRAMEWORK.md`](../architecture/BURN_FRAMEWORK.md).

## 1. Verdict: which way is more elegant?

Neither is strictly better; they optimize different things.

| | MNN | Burn |
|---|-----|------|
| Zero-copy purity | **Better**: the output tensor *is* the AHB; the graph's last op writes it, no extra pass. | One extra compute pass packs RGB into the AHB. |
| Integration robustness | Fragile: the import must happen before the first resize, can be lost (`n == -10`), and leaves a CPU mapping open across the GPU write. | **Better**: the AHB is imported once per slot on the device the app owns; no session state to lose; the mapping is closed for the GPU write. |
| Capability decision | Inside the engine. | In the app. |
| Fallback | **Better**: automatic, inside the engine, never drops the frame. | Up-front choice; a pack failure drops the frame. |
| Signalling | `external_data`. | `external_data` (now unified). |

So: MNN's *execution* is the more elegant zero-copy design, Burn's *plumbing*
is the more robust one. The plan below moves MNN toward Burn's plumbing while
keeping MNN's execution advantage. It does not copy the Burn pack pass into
MNN.

## 2. Principles to converge on

1. One place decides whether a frame goes to the GPU AHB, using geometry and
   the engine's declared worst-case size.
2. The AHB is imported once per output slot and stays valid for the slot's
   lifetime.
3. No CPU mapping stays open across a GPU write; it is reopened only for a
   fallback or a read.
4. A frame that starts on the GPU path always reaches the presenter: import
   or pack failure falls back to a CPU write instead of dropping it.
5. `external_data` is the only AHB-written signal; the presenter never needs
   to know the engine.
6. The presenter waits for GPU completion before SurfaceFlinger sees the AHB
   (a synchronous wait today, a fence later).

## 3. Steps

### Phase 1 - shared decision and window policy (no MNN API change)

- Add `IspEngine::ahb_output_requirement(width, height) -> usize` (default
  `width * height * 4`). `MnnEngine` returns its fused worst case
  (`target_w * h * 16 * 4`, as in `mnnengine.rs`); `BurnEngine` returns
  `width * height * 4`.
- In `anw/src/pipeline_runner.rs`, replace the per-engine AHB branches with
  one helper: `(window_mode, output_buffer, output_ahb)`. It checks the slot
  capacity against the engine requirement before choosing the GPU window.
- Close the CPU mapping (`begin_gpu_window`) for every engine that will write
  the AHB on the GPU, MNN included. Today MNN gets `begin_worker_window`
  because it also needs the mapping for its fallback; make the fallback
  re-lock explicitly instead of keeping the mapping open.
- Keep `external_data` as the only signal (Burn already sets it from the
  worker; see `71b500a8`).

### Phase 2 - fallback parity

- **MNN**: move the re-lock into the `n == -10` fallback so it can copy into
  the mapping after the window was closed. The existing black-AHB diagnostic
  needs the mapping too, so it re-locks for the sample only.
- **Burn**: add the same post-import fallback. If the pack fails, re-lock the
  window and write the packed words on the CPU; today the frame is dropped
  (`pipeline_runner.rs`, AHB GPU pack failure arm).

### Phase 3 - engine-owned import (needs an MNN API)

Burn can own the import because its `WgpuSetup` is public and the app can hand
the engine a `wgpu::Buffer`. MNN's device lives inside the interpreter, so the
app cannot import into it. To match Burn fully, MNN would need one of:

- an API to import a caller-owned `AHardwareBuffer` as a tensor's device
  memory *after* session creation (removes the pre-resize constraint), or
- an API to expose the output tensor's `VkBuffer`/`VkDeviceMemory` so the app
  can present or pack it, or
- a caller-supplied `VkDevice`/allocator.

Until then, MNN keeps its internal import; this phase is a fork/upstream
track, not local work.

### Phase 4 - fences and diagnostics

- Both engines currently wait synchronously. If the wait shows up in
  profiles, export a `sync_file` from the GPU submission and let the
  presenter wait on it (`cam-ipa::fence` already has `SyncFence` and
  `AhbFenceState`).
- Share the failure diagnostics: log AHB size, geometry, generation, import
  result and fallback reason in one format for both engines.

## 4. What must not change

- MNN's in-graph display conversion (`isp.display_uint32_bgra`) and the shared
  BGRA word layout.
- Import-before-first-resize for MNN while the current API is in use; it is
  what makes the output tensor AHB-backed.
- The AHB slot ownership: one per worker, presented through Path B and
  released by the presenter.

## 5. Expected payoff

Mostly correctness and debuggability: no black preview from a lost binding,
no dropped frame on a pack failure, one consistent window policy, and one
signalling contract. The measurable GPU win is unchanged - the AHB path
already avoids the host readback; the remaining readback cost is the
statistics set, tracked separately.

## 6. Open questions

- Does closing the MNN output mapping across the GPU write break the
  `onAcquire` import or the black-AHB sample? Needs an on-device check.
- Can `mnn_import_ahb_as_device_memory` be called again after a resize, or is
  the pre-resize binding still the only supported time?
- Is the fused worst-case size (`tw * h * 16 * 4`) still accurate for every
  profile, or should the engine report the actual output tensor size?
