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

---

## 9 User-proposed output design (2026-12-20): anw-allocated AHB output slot

**Status:** docs-only feasibility addendum to §4 (output side). UNVERIFIED + assumptions. No code changed. Read-only: every non-trivial claim is tagged `VERIFIED` (file:line cited against this worktree), `INFERRED`, or `NEEDS-DEVICE-TEST`.

### 9.1 The design, decoded

The user's verbatim directive (2026-12-20): anw (libsoftisp.so, which holds the AHardwareBuffer API; cam-tract is a dlopen'd `libcam_tract.so` and does not) allocates the output `AHardwareBuffer` once as an RGBA image (VkImage), mmaps/imports it, and feeds it to tract as the output tensor so the GPU writes the display straight into it — no per-frame host readback, no per-frame alloc. Per-frame lifecycle: lock → hand to tract → unlock when ready. The AHB lives in a slot, allocated once and freed only on pipeline destroy (a pooled/persistent output buffer).

Hard constraint (landed c77f30fd, docs/build/PRESENT_TRIALS.md:58-64): the display AHB must be an image (VkImage / RGBA), not a BLOB — a BLOB AHB (`width = capacity, height = 1`) makes SurfaceFlinger build an ExternalTexture of (capacity*4, 1) over the 16384 render-target limit → ANR, activity killed. The design must allocate the output AHB as a VkImage.

### 9.2 Verdict

**FEASIBLE-WITH-PATCHES, NEEDS-DEVICE-TEST.** One-line mechanism: anw allocates one persistent RGBA VkImage AHB slot; tract's GPU writes the display into it (via an AHB-backed output buffer imported on tract's device, or a GPU pack from tract's owned output tensor into it — neither exists for tract today); the presenter imports/presents that same AHB on its own device; no per-frame host readback or alloc. Biggest risk: tract-wgpu output tensors are tract-owned (no externally-backed output tensor), and tract (libcam_tract.so, its own wgpu context via `try_wgpu_context()`, engine.rs:1313) cannot import the anw-allocated AHB on its device today — `import_ahb_buffer` is `pub(crate)` in anw (wgpu_ahb.rs:57) and cam-tract has no ash/wgpu-hal dependency (cam-tract/Cargo.toml:13-23). So the literal "tract writes directly into the AHB as its output tensor" is not how tract-wgpu works; the realistic realization is a GPU pack into the AHB-backed output buffer (mirror burn's `wgpu_pack.rs`, §4 item 1), still zero host readback. The presenter-side consumption of an image-format (VkImage) AHB is unproven at runtime on Adreno 642L.

### 9.3 The lifecycle question, resolved: lock ≠ GPU gate

`AHardwareBuffer_lock`/`unlock` gates **CPU access only**, not GPU access:
- `relock_cpu_window` (ahb_output.rs:353-372) and `AhbView::begin_cpu_read`/`end_cpu_write` (ahb_output.rs:216-242) open/close a CPU mapping; `AhbOutputSlot::begin_gpu_window` (ahb_output.rs:508-517) explicitly **unlocks** the CPU window before a GPU dispatch ("Keeping a CPU mapping open across that write violates the zero-copy contract").
- So a GPU write to AHB-imported memory does **not** require the CPU lock held — in fact the CPU window must be closed first.

What "lock → hand to tract → unlock when ready" maps to in code:
- "lock" = the slot busy/free protocol: `AhbOutputSlot::mark_busy` before the GPU write and `mark_free` after the presenter releases (ahb_output.rs:543-552), with `wait_free`/`wait_free_timeout` (ahb_output.rs:565-603) as the worker's backpressure point. The compositor release callback (`buffer_released`, ahb_output.rs:295-314; Path B `PfnBufferRelease`, ahb_display.rs:51) clears `busy` and drains the release fence.
- "hand to tract" = pass the AHB (ptr / `AhbBinding` / fd) to tract via `ProcessParams.output_ahb`/`output_buffer` (cam-isp/src/engine.rs:211,225) so tract's GPU can write into it — after `begin_gpu_window` closes the CPU window (ahb_output.rs:508-517).
- "unlock when ready" = the presenter releases the slot (Path B `ASurfaceTransaction` release callback or swapchain present) → `mark_free` → slot reusable next frame. Freed only on `AhbOutputSlot::Drop` (ahb_output.rs:644-666), i.e. pipeline destroy.

### 9.4 What exists vs what's missing

| Piece | Status | Evidence |
|-------|--------|----------|
| Persistent output slot (busy/free, freed on Drop) | EXISTS | `AhbOutputSlot` (ahb_output.rs:321-334), `mark_busy`/`mark_free` (:543-552), `wait_free` (:565-603), `Drop` releases the AHB (:644-666); the worker creates one slot per geometry and keeps it for the session (worker.rs:40-74 `refresh_output_slot`). |
| VkImage / RGBA AHB allocation (the ANR fix) | EXISTS, behind feature flag | `AhbOutputSlot::new_graphics` (ahb_output.rs:400-403): `AHARDWAREBUFFER_FORMAT_R8G8B8A8_UNORM` (:420), `width`/`height` not capacity×1 (:425-426), usage `GPU_FRAMEBUFFER` (:429). Gated on `#[cfg(feature = "direct_vulkan")]` (:400). The ANR + fix rationale: PRESENT_TRIALS.md:58-64. BLOB default slot: `allocate` (:405-483) with `AHARDWAREBUFFER_FORMAT_BLOB`, `width = capacity, height = 1` (:431-432). |
| VkImage import / probe precedent | EXISTS (direct_vulkan, not tract) | `direct_vulkan_sys::probe_image_ahb` (cam-vulkan/src/sys.rs:408-417), `run_ahb_image` (:386-405), `output_is_image` (:378-380); `cam-vulkan/src/engine.rs:234` chooses image vs raw-byte import by `output_is_image(output.ptr)`. Tract does not use any of this. |
| ProcessParams output contract | EXISTS (fields only) | `output_buffer: Option<(*mut u8, usize)>` (engine.rs:211), `output_ahb: Option<AhbBinding>` (:225), `output_format: OutputFormat` (:227); `AhbBinding{ptr,len,fences}` (cam-types/src/lib.rs:425-429). Tract sets only `output_format = PackedRgb` (engine.rs:1713 et al.) and never sets `output_buffer`/`output_ahb`/`external_data` — grep-confirmed absent in cam-tract/src. |
| Cross-.so handoff (anw allocates, tract consumes) | PARTIALLY EXISTS / MISSING | anw owns the AHB and can pass the ptr/fd through `ProcessParams` (shared contract, cam-isp/src/engine.rs). But tract must import the AHB on **its** wgpu device to write into it as GPU output: `import_ahb_buffer` is `pub(crate)` in anw (wgpu_ahb.rs:57), cam-tract is dlopen'd `libcam_tract.so` (engine_loader.rs:41, :172) and cannot call into anw, and cam-tract has no ash/wgpu-hal dep (cam-tract/Cargo.toml:13-23) though it can reach `tract_wgpu::wgpu_context().device()` (verified tract-wgpu lib.rs:52,70). Moving/replicating the import path is the main implementation fork. INFERRED: the cross-`.so` TypeId isolation (20261219-presenter-device-isolation.md:52-64, verified for Burn) blocks sharing a wgpu device/buffer directly, so the AHB is the shared-memory crossing point. |
| Tract writes directly into AHB as output tensor | MISSING (not how tract-wgpu works) | tract-wgpu output tensors are tract-owned; `plan.run()` returns owned `TVec<TValue>` (engine.rs:1095-1100). No externally-backed output tensor or `wrap_external_tensor` output path exists today (`wrap_external_tensor` is input-side, vendored tract-wgpu context.rs:872-891). Realization needs a GPU pack from tract's output tensor into the AHB-backed output buffer (mirror burn's `wgpu_pack.rs`, §4 item 1) — still zero host readback — or a tract-wgpu extension for externally-backed outputs (bigger change). |
| Presenter import of the slot AHB | PARTIALLY EXISTS / NEEDS-DEVICE-TEST | `wgpu_present::import()` (wgpu_present.rs:664-693) imports an AHB as a `wgpu::Buffer` on the presenter's own device, cached per (address,size); copies into the swapchain image (wgpu_present.rs:1-16). But `import_ahb_buffer` creates a **buffer**, not an image — consuming an image-format (VkImage/RGBA, typically tiled) AHB through this path is unproven. Alternative: Path B `AhbDisplay::present_ahb_raw` presents the raw `AHardwareBuffer*` via `ASurfaceTransaction` (ahb_display.rs:267-318), no swapchain copy — fits an image AHB but needs `ASurfaceControl` symbols (`AhbDisplay::probe`, ahb_display.rs:335-339; `available()` :345-347). Which presenter path consumes the slot AHB is NEEDS-DEVICE-TEST. |
| Acquire/release fences for the output AHB | MISSING | `AhbBinding.fences.acquire/release` (cam-types/src/lib.rs:391-412) exist but nobody waits `acquire` on the output side today (verified absence; camera side: worker.rs:648-652 no fence wait). Correctness gap: the presenter must not scan out before tract's GPU write completes; fence ownership between tract inference and presenter display is undefined. NEEDS-DEVICE-TEST + design decision. |

### 9.5 Comparison to the feasibility study's output section (§4)

The study's output section (§4 items 1-3) proposes replacing `frame_from_output`'s host `Vec<u8>` decode (engine.rs:1490-1554) with a **GPU pack into the output AHB** (mirror burn's `wgpu_pack.rs`), then the presenter imports that AHB on its own device and copies into the swapchain — "handoff, not deferral".

Does the user's slot design simplify it? **Yes, on allocation/ownership:** anw allocates the AHB once as a persistent slot (ahb_output.rs `new_graphics`/slot machinery exists) and hands the handle to tract via `ProcessParams`, so tract never calls `AHardwareBuffer_allocate` and never needs direct AHB API access. That removes the tract-side AHB-allocation concern.

Where it still hits the same walls: **tract still must get the GPU-written display into the AHB.** tract-wgpu has no externally-backed output tensor, so the GPU pack (tract output tensor → AHB-backed output buffer) or an externally-backed output-tensor extension is still required — the study's §4 item 1 unchanged. And the cross-`.so` / TypeId wall is unchanged: tract's device and the presenter's device don't share a `TypeId`, so the output round-trips through the AHB on the presenter's device (study §4 "Cross-`.so` device-sharing question", verified-shape INFERRED for tract). The user's design does **not** remove the need for tract to import the anw-allocated AHB on its device (`import_ahb_buffer` exposure gap), nor the presenter image-format import question. So the slot design simplifies **who allocates and the slot lifecycle**, but not **the cross-device GPU write into the AHB** or **the presenter consumption** — those remain the study's open items.

### 9.6 Risks + device validation needed

1. **Adreno external-memory AHB import into tract's wgpu context** (NEEDS-DEVICE-TEST): `import_ahb_buffer` runtime-checks `vkGetAndroidHardwareBufferPropertiesANDROID` + `vkGetMemoryAndroidHardwareBufferANDROID`, falls back to dma-buf fd (wgpu_ahb.rs:80-91). The proc checks exist statically; whether import succeeds on Adreno 642L at runtime is unproven. This is the single gate (study §6 Step 0).
2. **Presenter display of an image-format (VkImage) AHB** (NEEDS-DEVICE-TEST): `import_ahb_buffer` imports a **buffer**; an image/tiled AHB may not import cleanly as a linear `wgpu::Buffer`, and `AHardwareBuffer_lock` on a tiled image may not yield a usable linear pointer (new_graphics capacity is H*W*4, the real stride may be larger). Path B (`present_ahb_raw`, ahb_display.rs:267-318) avoids the buffer import but needs `ASurfaceControl`. Both unproven for tract's output geometry/format.
3. **The lock/unlock protocol** (resolved in §9.3; design risk remains): `begin_gpu_window` closes the CPU window before the GPU write (ahb_output.rs:508-517); the presenter must not consume before tract's GPU write completes — fence ownership undefined (acquire/release not waited today, cam-types lib.rs:391-412).
4. **tract writes directly into AHB as output tensor** (design gap): tract-wgpu output tensors are tract-owned; no externally-backed output today. Requires a GPU pack into the AHB-backed output buffer (still zero host readback) or a tract-wgpu extension.

### 9.7 Sequencing

1. **Gate everything: device-validate Adreno external-memory AHB import** (study §6 Step 0) — run `import_ahb_buffer` (wgpu_ahb.rs:57) on a camera/display AHB on the Adreno 642L. Gates both the input branches and this output design.
2. **Confirm the presenter path for an image AHB:** test Path B `present_ahb_raw` (ahb_display.rs) with a VkImage/RGBA AHB, and/or the swapchain-copy import (`wgpu_present::import`, :664-693) with the slot's geometry/format. Decide which presenter path consumes the slot AHB.
3. **Expose the AHB import to tract** (shared crate or replicate in cam-tract; add ash/wgpu-hal dep) so tract can import the anw-allocated AHB on its device — the cross-`.so` import-path gap.
4. **Decide the tract-side GPU write:** GPU pack from tract's owned output tensor into the AHB-backed output buffer (zero host readback, mirrors burn's `wgpu_pack.rs`) vs externally-backed output-tensor extension. Wire `ProcessParams.output_ahb`/`output_buffer` consumption in tract (tract sets none today).
5. **Add fence semantics:** wait on `output_ahb.fences.acquire` before the GPU write; presenter owns release; `wait_free` drains the release fence before reuse.
6. **Deprioritize:** direct device-buffer handoff from tract to presenter across the `.so` boundary — blocked by TypeId/device isolation (study §5; §4 item 4).

**Dependency on the user's presenter sync:** the presenter-coordination note (user syncing the screen-display code) is required before Steps 2-4 can be committed — the output AHB consumption contract (geometry, format R8G8B8A8_UNORM vs the swapchain, fence ownership) must be agreed with the presenter work. The display output stays time-critical: the handoff must not add latency vs the current ~6-16 ms post decode (engine.rs:1112), and must never be deferred (study §4 item 3; TODO marker engine.rs:1141-1153).

### 9.8 Deliverable metadata

- **Path:** `docs/isp/20261220-tract-ahb-zero-copy-feasibility.md` (this file), section 9, worktree `/data/data/com.termux/files/home/worktree/ahb-output-slot`, branch `agent-ahb-output-slot`, based on origin/master c77f30fd.
- **Kind:** docs-only deliverable + a comment-only TODO marker in `cam-rust/cam-tract/src/engine.rs`. No code changed. No `cargo build/check/test/clippy` run; `cargo fmt` not needed.
- **Commit:** docs + comment, explicit paths, marked UNVERIFIED + assumptions. No push/land/rebase (per §1.10, landing is the main agent's job).
- **Assumptions:** (1) the cross-`.so` TypeId isolation verified for Burn (20261219-presenter-device-isolation.md:52-64) applies identically to tract (tract has its own wgpu context via `try_wgpu_context()`, engine.rs:1313) — INFERRED, not re-run for tract. (2) `new_graphics` (ahb_output.rs:400-403) is the VkImage/RGBA allocation path referenced by the ANR fix; it exists but is behind `direct_vulkan` and unused by tract. (3) `begin_gpu_window` (ahb_output.rs:508-517) correctly expresses that the CPU window must close before a GPU write — read from comments, not device-tested. (4) The telemetry byte figures and ANR details are trusted from cited directives/docs.
