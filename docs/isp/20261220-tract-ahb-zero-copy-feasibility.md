# Tract AHB/mmap zero-copy feasibility study (input + output)

**Status:** docs-only feasibility study. UNVERIFIED + assumptions. No code changed, no build/run performed. Read-only: every non-trivial claim is tagged `VERIFIED` (read the code, file:line cited), `INFERRED`, or `NEEDS-DEVICE-TEST`. Based on worktree branch `agent-ahb-zero-copy-feasibility` @ `8bb5e66a` (origin/master).

**Scope:** the tract engine's INPUT (camera RAW16 AHB, ~10 MB/frame) and OUTPUT (display tensor, ~2.5–5 MB/frame) zero-copy gaps, quantified by device telemetry rev `528e4f7b` (`upload_bytes=10057068 upload_count=7` on the main inference flush; `readback_bytes=2514336` + separate display-queue readbacks). Tract has NO native AHB support. Both user-directed input branches are assessed.

**Builds on (verified + extended here):** `docs/isp/20261219-zero-copy-architecture.md` (B2b input precedence, §4 item 4), `docs/isp/20261219-presenter-device-isolation.md` (Burn surface path as the handoff pattern), `docs/build/PRESENT_TRIALS.md`, the `.agent/briefs/20261219-zero-copy-audit.md` landing log, `docs/performance/20261219-tract-internal-perf-prep.md` (telemetry infra + item #7 GPU output handoff). Line numbers re-verified against the current worktree sources; several differ from the brief and are corrected below.

---

## 1 Executive summary + verdict table

| Path | Verdict | One-line mechanism | Biggest risk |
|------|---------|--------------------|--------------|
| INPUT | FEASIBLE-WITH-PATCHES | Import the camera AHB (fd/mmap) as a wgpu buffer on tract's device and feed it via `wrap_external_tensor` as a verbatim INT32 `[1,1,H,W/2]` tensor through the existing exotic-storage passthrough (no tract fork). | `import_ahb_buffer` is `pub(crate)` in anw and cam-tract is a dlopen'd `.so` — the AHB import must be exposed/shared or replicated, and the Adreno ICD external-memory path is unproven at runtime. |
| OUTPUT | FEASIBLE-WITH-PATCHES | Replace `frame_from_output`'s host `Vec<u8>` decode with a GPU pack into the output AHB (mirror burn's `wgpu_pack.rs`), then the presenter imports that AHB on its own device and copies into the swapchain — handoff, not deferral. | Cross-`.so` device/TypeId boundary (tract `libcam_tract.so` vs presenter `libsoftisp.so`) prevents sharing a wgpu device/buffer; the output must round-trip through the AHB on the presenter's device, which is unproven for tract's output geometry/fence contract. |

**Bottom line:** neither path is blocked in principle; both need an implementation workstream plus one device validation (Adreno external-memory AHB import) before committing. The input path is further along (exotic-storage passthrough verified, INT32 gpu_split head landed); the output path depends on the user's presenter coordination ("syncing this soon").

---

## 2 Current state — where the copies happen (file:line)

### Input (~10 MB/frame host memcpy + upload)

`cam-rust/cam-tract/src/engine.rs`:
- `process()` (engine.rs:1066) → `prepare_inputs()` (engine.rs:541) → `frame_tensor()` (engine.rs:1363) reads `p.buf`, a host `&[u8]` slice (the camera frame copied to host by anw staging, worker.rs:1236 `engine.process(&params)`).
  - `FrameLayout::Planar`/`F32` arm: per-sample `u16→f32` loop over the full sensor buffer (engine.rs:1376-1385), then `Tensor::from_shape` copies again (engine.rs:1385).
  - `FrameLayout::Verbatim`/`I32` arm (gpu_split head, engine.rs:1418-1436): one `copy_from_slice` of IDENTICAL ~10 MB bytes into a `[1,1,H,W/2]` I32 tensor, then `Tensor::from_shape` copies again (engine.rs:1435). This is the B2a-interim (still one host memcpy, no per-sample loop).
- `run_plan()` (engine.rs:605-610) → `plan.run(values)`. tract-core `set_input` (tract-core-0.23.11 `src/plan.rs:905-927`) stores the TValue AS-IS (`self.turn_state.values[outlet.node] = Some(tvec!(t))`) — no upload at input time.
- The host→device upload happens inside vendored tract-wgpu's `tensor_to_device` → `create_storage_buffer` + `write_buffer`, counted as `upload_bytes`/`upload_count` (context.rs:79-106 timing telemetry). Telemetry rev `528e4f7b`: `upload_bytes=10057068 upload_count=7` on the main inference flush (~one 10 MB input tensor + parameter tensors).

### Output (~2.5–5 MB/frame device→host readback)

`cam-rust/cam-tract/src/engine.rs`:
- `frame_from_output()` (engine.rs:1490-1554) decodes the display tensor into a fresh host `Vec<u8>` — per-pixel planar-F32→BGRA interleave (`data.push` per pixel per channel, engine.rs:1520-1540, ~5 MB alloc for 970×1296×4) — then `FrameBytes::from(data)` (engine.rs:1552). **NOT AHB-backed.**
- `process()` post phase calls it at engine.rs:1111 (inside `process()` wall time, outside `inference_duration_ns` after the timing split). Time-critical: never deferred (TODO marker engine.rs:1141-1153).
- `decode_stats_snapshot` (engine.rs:647-727) does a small blocking device→host readback of stats tensors, but that is pipelined one frame late (engine.rs:1174-1197) and off the picture's critical path.
- Telemetry rev `528e4f7b`: `readback_bytes=2514336` plus separate display-queue readbacks (vendored tract-wgpu `download()` at context.rs:1819, `poll_wait()` blocking sync point).

### What crosses host↔device today (VERIFIED)
- Input: host `p.buf` → owned tract Tensor (one memcpy) → wgpu storage buffer upload (~10 MB) every frame.
- Output: wgpu device tensor → blocking `download()`/`poll_wait()` readback to host `Vec<u8>` (~2.5–5 MB) every frame.
- Neither path touches `ProcessParams.input_ahb`/`output_ahb` on the tract side — those fields exist in the shared contract (cam-rust/cam-isp/src/engine.rs:197 input_buffer, :218 input_ahb, :211 output_buffer, :225 output_ahb) but are consumed only by MNN/direct_vulkan/burn, not tract (cam-tract `frame_tensor` ignores them entirely, engine.rs:1363).

---

## 3 Input-side analysis

### User-directed precedence (binding, docs/isp/20261219-zero-copy-architecture.md §4 item 4)
1. **Preferred:** wgpu/vulkan imports the AHB directly; the engine consumes the AHB buffer as-is.
2. **Last resort:** AHB API → mmap'd address (ptr) wrapped as a GPU buffer fed to tract through `wrap_external_tensor` as a raw INT32 tensor — conditional on assuring wgpu/vulkan can import the mmap'd buffer.

Tract has no native AHB support, so both branches route through wgpu/Vulkan external memory + the exotic-storage passthrough.

### Branch 1 — direct AHB import (mechanism + what exists)
- Import shape already implemented in anw (VERIFIED): `import_ahb_buffer(device, ahb_ptr, size)` (anw/src/wgpu_ahb.rs:57-61) — `device.as_hal::<Vulkan>()` for the raw `VkDevice`, then `AHardwareBuffer_getNativeHandle` → dma-buf fd / `vkGetMemoryAndroidHardwareBufferANDROID` external memory → `wgpu::Buffer` with usage STORAGE\|COPY_SRC\|COPY_DST (wgpu_ahb.rs:99-101). `ahb_fd()` extracts the first dma-buf fd (wgpu_ahb.rs:33-46). `create_device_with_ahb()` builds a VkDevice with the AHB extension (wgpu_ahb.rs:297).
- Extension detection is runtime, not compile-time (wgpu_ahb.rs:80-81): checks `vkGetAndroidHardwareBufferPropertiesANDROID` + `vkGetMemoryAndroidHardwareBufferANDROID`; falls back to `VK_KHR_external_memory_fd` + `VK_EXT_external_memory_dma_buf` via `vkGetMemoryFdKHR` (wgpu_ahb.rs:86-91). So the import code path EXISTS and is Adreno-validated in the Burn surface path (20261219-presenter-device-isolation.md:50).
- The exotic-storage passthrough needs NO tract-core fork (VERIFIED against registry sources):
  - `wrap_external_tensor(buffer, I32, shape, strides)` → `WgpuTensor` (vendored tract-wgpu src/context.rs:872-891).
  - → `DeviceTensor::Owned(Box<dyn OwnedDeviceTensor>)` (tract-gpu-0.23.11 src/tensor/mod.rs:24-25).
  - → `into_tensor()` → `Tensor::from_storage(dt, &shape, self)` (tract-gpu mod.rs:188-191).
  - → `Tensor` with `StorageKind::Exotic` (tract-data-0.23.11 src/tensor.rs:378-390, `from_storage` :378).
  - → `set_input` stores the TValue as-is, no upload/clone (tract-core plan.rs:905-927).
  - → `GpuBinOp::eval` extracts via `to_device_tensor()` = `try_storage_as::<DeviceTensor>()` (tract-gpu src/ops/binary.rs:66-69; tensor/mod.rs:387-391) — an exotic DeviceTensor-storage Tensor unwraps with NO host copy; dispatch runs directly on the AHB-backed memory.
- Full path: fd → raw-Vulkan import → `wgpu::Buffer` on tract's device → `wrap_external_tensor(I32,[1,1,H,W/2])` → `plan.run()` input → head op reads AHB directly. ZERO host copies, zero tract forks.

### Branch 1 — what's missing
(a) **AHB-handle contract gap:** `AhbBinding{ptr,len,fences}` (cam-rust/cam-types/src/lib.rs:425-428) carries the MAPPED POINTER, not the raw `AHardwareBuffer*` handle/fd `import_ahb_buffer` needs (it calls `AHardwareBuffer_getNativeHandle` on the AHB ptr, wgpu_ahb.rs:37). Add the handle/fd to the contract (additive to `ProcessParams.input_ahb`; user's fd mandate). INFERRED: the ptr alone is insufficient; `import_ahb_buffer` takes the AHB pointer and derives the handle itself, so actually the ptr IS enough for import — but a separate fd-based path would need the fd exposed. Tagged INFERRED; confirm which form cam-tract needs.
(b) **Import-path exposure:** `import_ahb_buffer` is `pub(crate)` in anw (wgpu_ahb.rs:57); cam-tract is a dlopen'd `libcam_tract.so` (anw/src/engine_loader.rs:41) and cannot call into anw. Options: move it to a shared crate (cam-engine-common — existing; adds ash/wgpu-hal deps there) or replicate the raw-Vulkan import in cam-tract. cam-tract CAN reach `tract_wgpu::wgpu_context().device()` (tract-wgpu-0.23.11 src/lib.rs:52 `wgpu_context()` public, `.device()` per lib.rs:70) but has NO ash/wgpu-hal dependency to do the raw Vulkan import itself (cam-rust/cam-tract/Cargo.toml:13-23). INFERRED: this is the main input-side implementation fork.
(c) **Acquire-fence handling (CORRECTNESS):** nobody waits `AhbBinding.fences.acquire` today — `AhbFenceTokens{acquire,release,generation}` (cam-types lib.rs:391-412); MNN doesn't wait it; wgpu_ahb.rs doesn't. The GPU must not read the AHB before the camera acquire fence signals, or frames corrupt silently. VERIFIED absence; fix required.
(d) **On-device validation:** Adreno ICD advertises `VK_ANDROID_external_memory_android_hardware_buffer`; wgpu 30 `create_buffer_from_hal`/raw-ash import path. KNOWABLE statically: the proc checks exist (wgpu_ahb.rs:80-81). NEEDS-DEVICE-TEST: whether the import succeeds on the Adreno 642L at runtime.

### Branch 2 — mmap'd-addr → wrap_external_tensor as raw INT32 (mechanism + gaps)
- Mechanism: `AHardwareBuffer_lock`/mmap pointer → cam-tract wraps the memory as a `wgpu::Buffer` (host-visible, COPY_SRC) → `wrap_external_tensor(I32,[1,1,H,W/2])` → same exotic-storage passthrough as Branch 1 (no fork). The GPU reads the mmap'd AHB memory directly; the host does zero frame-byte copies/conversions — but there is still a host→device transfer from AHB memory into GPU-visible memory (likely acceptable per the user's "mmaped buffer ptr" phrasing).
- **Gap:** wgpu has no public "wrap a host pointer as a Buffer" API; creating a `wgpu::Buffer` backed by an arbitrary mmap'd pointer requires either a mapped memory allocation or a one-time upload. Conditional on assuring wgpu/vulkan can import the mmap'd buffer — NEEDS-DEVICE-TEST. If that assurance fails, Branch 2 collapses to Branch 1.
- **INT32 verbatim tensor contract** (VERIFIED): the gpu_split head declares graph input `[1,1,H,W/2]` I32 (engine.rs:48-60 `FrameLayout::Verbatim`, engine.rs:1418-1436). The GPU splits each packed int32 word into two int32s in the INTEGER domain (`BitwiseAnd(0xFFFF)` even, `BitShift(16,RIGHT)`+`BitwiseAnd(0xFFFF)` odd, sign-safe post-mask) then `Cast` I32→F32 (vendored tract-wgpu README.softisp.md: `ShaderDtype::I32` + `bitand`/`shiftright` binary WGSL kernels + `I32→F32` cast kernel, all landed via `[patch.crates-io]`). B2a interim already lands the verbatim boundary (one `copy_from_slice` of identical bytes, engine.rs:1430-1434); B2b removes even that memcpy.

### Input risks (INFERRED unless tagged)
- cam-tract forces `BlockOpsetMode::Primitive` on every block at build (engine.rs:806-808) — the gpu_split head's BitwiseAnd/BitShift/Cast are standard ONNX, tract-wgpu-covered (INFERRED: all head ops GPU-covered per the `full GPU coverage` device evidence rev dac016d3, but re-confirm after any head change).
- `p.buf` lifetime: the AHB/mmap memory must stay locked and unmodified until the GPU reads it (slot-stage rules, worker.rs comments near :670-693).

---

## 4 Output-side analysis

### Current thing to replace (VERIFIED)
- `frame_from_output()` (engine.rs:1490-1554) is the host decode: per-pixel BGRA interleave into `Vec<u8>`, then `FrameBytes::from(data)` (engine.rs:1552). `frame.data` is mmap-backed or heap `FrameBytes` (cam-rust/cam-types/src/frame_bytes.rs:46-99) but today it is always a heap-owned copy from `Vec::from` (engine.rs:1550-1551 comment: "tract has no mapping-backed output producer yet").
- Time-critical: `process()` decodes the display tensor in the post phase (engine.rs:1111) and the TODO marker (engine.rs:1146-1153) explicitly says the DISPLAY HALF is intentionally not implemented and must cooperate with the presenter logic; never deferred.

### How the tract output tensor could become AHB-backed
Two window models (from the Burn surface path, 20261219-presenter-device-isolation.md):
- **CPU window:** engine packs into the locked AHB CPU mapping (`begin_worker_window`, worker.rs:1058-1064 sets `params.output_buffer` + `output_ahb`), unlocks, hands the `AhbView` to the presenter; the presenter's own device imports the AHB (`wgpu_present.rs:import()`, :664-693, cached per (address,size)) and copies into the swapchain image.
- **GPU window:** engine writes straight into an AHB-imported storage buffer on the GPU (`begin_gpu_window`, worker.rs:1040-1056 sets `output_ahb`; `gpu_ahb` path worker.rs:1000-1056) — but this is behind `#[cfg(feature = "burn-wgpu")]` (worker.rs:1000) and only wired for burn. Tract uses neither today.

### Cross-`.so` device-sharing question (the 4d3456d2 Burn caveat)
- Tract runs in `libcam_tract.so` (dlopen'd, engine_loader.rs:41) with its own wgpu context from `try_wgpu_context()` (engine.rs:1313). The presenter runs in `libsoftisp.so` with its own `wgpu::Instance`/`Device`/`Queue` (20261219-presenter-device-isolation.md:41-50). `wgpu_present::import()` (wgpu_present.rs:664-693) calls `crate::wgpu_ahb::import_ahb_buffer(&self.device, …)` on the PRESENTER's device, where `as_hal::<Vulkan>()` works because both are in libsoftisp.so.
- The Burn caveat (20261219-presenter-device-isolation.md:52-64, VERIFIED for Burn): `as_hal` compares `TypeId`s; two statically-linked wgpu/wgpu-hal copies across `.so` never share a `TypeId`, so the inference device cannot import the AHB and the cross-`.so` import can never work. INFERRED the same applies to tract: tract's wgpu context and the presenter's device do NOT share a device/TypeId space. Therefore tract cannot hand a device buffer to the presenter directly; the output must go through the AHB as the shared memory, with the presenter importing on its own device.
- KNOWABLE statically: separate `.so`s, separate wgpu runtimes. NEEDS-DEVICE-TEST: whether the presenter's import of a tract-produced AHB (same address/size cache key) works for tract's output geometry/format at runtime.

### Output path options
1. **GPU window (zero-copy endgame):** tract's wgpu device writes the display tensor straight into an AHB-backed `wgpu::Buffer` (mirror burn's `wgpu_pack.rs` GPU pack), then `end_cpu_write`/unlock + presenter import on its own device. Requires tract to bind an AHB-imported buffer as an output — i.e. the input-side external-buffer machinery mirrored for output, plus an output-AHB contract (tract currently sets no `external_data`, engine.rs never sets `IspFrame.external_data`; contract fields exist, cam-isp engine.rs:211/225). Biggest tract-internal slice: replace `frame_from_output`'s CPU loop with a GPU pack writing into the output AHB (perf doc item #7, `docs/performance/20261219-tract-internal-perf-prep.md` sketch #7).
2. **CPU window (interim):** tract packs BGRA into the AHB CPU mapping on the host (still a host-side pack, but no device→host readback into a `Vec`; the presenter then imports). Removes `readback_bytes`; keeps host pack cost (~6–16 ms post phase, engine.rs:1112).
3. **Deferred readback (REJECTED for output):** `to_host_async`/`download_async` still block inside `poll_wait()` on native (context.rs:1863-1872, vendor comment engine.rs:1166-1173) — not a deferrable handle. The display output is time-critical; never defer it (TODO marker engine.rs:1146-1153).

### Output risks
- Frame output must stay fast: handoff, not deferral. Any GPU pack must match `frame_from_output`'s BGRA interleave + clamp(0,255) exactly (byte-identity vs golden, perf doc item #2 risk).
- The presenter's AHB import cache keyed by (address,size) (wgpu_present.rs:664-693) — a recreated slot at the same address/size would keep the old import (20261219-presenter-device-isolation.md:100, residual risk).
- No Vulkan semaphore between tract's device and the presenter's device (20261219-presenter-device-isolation.md:93-96); correctness rests on AHB coherence after unlock + external synchronization.

---

## 5 Shared concerns

| Concern | Status | Evidence |
|---------|--------|----------|
| Cross-`.so` boundary | cam-tract = dlopen'd `libcam_tract.so`; presenter = `libsoftisp.so`; separate wgpu devices; `as_hal` TypeId mismatch blocks cross-`.so` device/buffer sharing | VERIFIED: engine_loader.rs:41; engine.rs:1313; wgpu_present.rs:677-684; 20261219-presenter-device-isolation.md:52-64 (Burn, verified). INFERRED for tract (same shape, not re-run). |
| Acquire fence | `AhbBinding.fences.acquire` never waited today (MNN doesn't; wgpu_ahb.rs doesn't) — GPU could read the camera AHB before acquire signals | VERIFIED absence: cam-types lib.rs:391-428; wgpu_ahb.rs; worker.rs:648-652 (camera_ahb from `frame.ahb.ptr()`, no fence wait). CORRECTNESS item. |
| wgpu/Adreno external-memory | `import_ahb_buffer` runtime-checks `vkGetAndroidHardwareBufferPropertiesANDROID` + `vkGetMemoryAndroidHardwareBufferANDROID`; falls back to `VK_KHR_external_memory_fd` + `VK_EXT_external_memory_dma_buf` (`vkGetMemoryFdKHR`) | VERIFIED statically: wgpu_ahb.rs:80-91, :33-46. NEEDS-DEVICE-TEST: Adreno 642L ICD actually advertises + import succeeds at runtime. |
| Exotic-storage passthrough (no fork) | `wrap_external_tensor` → `DeviceTensor::Owned` → `into_tensor` → `StorageKind::Exotic` → `set_input` as-is → `GpuBinOp::eval` via `to_device_tensor()` | VERIFIED against registry sources: tract-wgpu context.rs:872-891; tract-gpu mod.rs:24-25, :188-191, :317; tract-data tensor.rs:378-390; tract-core plan.rs:837-845, 905-927; tract-gpu ops/binary.rs:66-69, mod.rs:387-391. |
| Time-critical output | Display readback must be replaced by an AHB handoff, not deferred; `to_host_async` still blocks on native | VERIFIED: engine.rs:1146-1153; context.rs:1863-1872. |
| cam-tract can reach its wgpu device | `tract_wgpu::wgpu_context().device()` public | VERIFIED: tract-wgpu lib.rs:52, 70. But cam-tract has no ash/wgpu-hal dep to create an AHB-backed `wgpu::Buffer` itself (Cargo.toml:13-23). INFERRED gap. |

---

## 6 Recommended approach + sequencing

**Step 0 (gate everything): device-validate Adreno external-memory AHB import.** Run `import_ahb_buffer` (wgpu_ahb.rs:57) on the device against a camera RAW16 AHB and confirm the proc checks pass and the imported `wgpu::Buffer` is GPU-readable. This is the single NEEDS-DEVICE-TEST that gates both input branches and the output GPU window. Do not commit to Branch 1 or 2 until this passes.

**Step 1 — input interim (already landed, B2a):** keep the verbatim packed INT32 `[1,1,H,W/2]` boundary (engine.rs:1418-1436) — removes the per-sample `u16→f32` loop, keeps one `copy_from_slice` of identical bytes (~10 MB memcpy). No new work; it is the baseline B2b improves on.

**Step 2 — input endgame (B2b):** feed tract via `wrap_external_tensor` with an AHB-backed `wgpu::Buffer`:
- Fix (a) AHB-handle contract (expose fd/handle alongside `AhbBinding.ptr`, additive).
- Fix (b) import-path exposure: move `import_ahb_buffer` to cam-engine-common (shared, adds ash/wgpu-hal deps there) or replicate in cam-tract; cam-tract must obtain a `wgpu::Buffer` it can pass to `wrap_external_tensor`.
- Fix (c) acquire-fence wait before the GPU reads the input AHB.
- Then the 10 MB upload (`upload_bytes=10057068`) disappears; the GPU reads the AHB/mmap'd memory directly.

**Step 3 — output:** replace `frame_from_output`'s host `Vec<u8>` decode (engine.rs:1490-1554) with a GPU pack into the output AHB (mirror burn's `wgpu_pack.rs`), then the presenter imports that AHB on its own device (`wgpu_present.rs:import()`, :664-693) and copies into the swapchain. Choose CPU window vs GPU window for tract; GPU window requires tract to bind an AHB-backed output buffer (tract sets no `external_data` today). This must coordinate with the presenter work the user is syncing soon — the handoff must not add latency (never defer the display output).

**Step 4 — deprioritize:** any direct device-buffer hand-off from tract to the presenter across the `.so` boundary — blocked by the TypeId/device isolation (20261219-presenter-device-isolation.md:52-64).

**Dependencies:** Step 2 and Step 3 both depend on the AHB-handle contract + import-path exposure + acquire-fence wait (shared input/output contract). Step 3 additionally depends on presenter coordination (user syncing soon) for the output AHB consumption contract (geometry, format, fence ownership).

---

## 7 Open questions for the presenter sync

1. Which output window does the presenter expect from tract — CPU window (host pack, presenter imports + copies) or GPU window (tract writes into AHB-backed storage buffer)? The Burn surface path used the CPU window because cross-`.so` import was impossible (20261219-presenter-device-isolation.md:68-76); confirm the same constraint/choice for tract.
2. Can the presenter's AHB import cache (keyed by address/size, wgpu_present.rs:664-693) safely consume a tract-produced AHB for tract's output geometry/format at runtime? NEEDS-DEVICE-TEST.
3. Who owns the acquire/release fences between tract inference and presenter display for the output AHB? Today nobody waits `AhbBinding.fences.acquire` (CORRECTNESS gap, §5).
4. Does the presenter's own device (libsoftisp.so) successfully import an AHB that tract's device (libcam_tract.so) wrote, given separate wgpu runtimes? The AHB is the shared-memory crossing point; the import itself is per-presenter-device, so it should work, but it is unproven for tract output.
5. Timing: the output handoff must not add latency vs the current ~6–16 ms post decode — what is the acceptable presenter-copy budget, and is the display output still on the critical path after the stats-readback pipelining (engine.rs:1174-1197)?

---

## 8 Deliverable metadata

- **Path:** `docs/isp/20261220-tract-ahb-zero-copy-feasibility.md` (this file), worktree `/data/data/com.termux/files/home/worktree/ahb-zero-copy-feasibility`, branch `agent-ahb-zero-copy-feasibility` @ `8bb5e66a`.
- **Kind:** docs-only deliverable. No code changed. No `cargo build/check/test/clippy` run; `cargo fmt` not needed.
- **Commit:** docs-only, explicit path, marked UNVERIFIED + assumptions. No push/land/rebase (per §1.10, landing is the main agent's job).
- **Assumptions:** (1) the telemetry byte figures (`upload_bytes=10057068`, `readback_bytes=2514336`) come from the device run rev `528e4f7b` cited by the user; the telemetry infra (`SOFTISP_VK_TIMING`, vendored tract-wgpu context.rs:79-106) is VERIFIED present, the exact numbers are trusted from the directive. (2) tract-core/tract-gpu 0.23.11 registry sources match the pinned `Cargo.lock` (verified by reading them); only tract-wgpu is vendored/patched, tract-core/tract-gpu are registry. (3) the cross-`.so` TypeId problem verified for Burn applies identically to tract (INFERRED; tract has its own wgpu context via `try_wgpu_context`, engine.rs:1313).
