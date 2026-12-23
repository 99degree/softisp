# 2026-12-24 — Present-layer split design: AHB present in cam-engine-common, GPU staging out of the core

**Status:** design study (read-only audit of the tree + measurements on the deployed `libsoftisp.so`; no code changed).
**Authoring session:** subagent, worktree `todo-present-split` / branch `agent-present-split`, based on `origin/master` `527472db`.
**Committed as:** `docs(architecture): present-layer split design`.
**Predecessor:** [`20261222-ahb-present-layer.md`](20261222-ahb-present-layer.md) (the Path B move into cam-engine-common; C1–C3 have since landed).

## Context / mandate

User directive (2026-12-22):

> "study what else is still live in libsoftisp.so and better move out as standalone lib or move to correspondent lib"
> "move to cam-engine-common and it is valid for vulkan based engine only too. so present layer handle ahb and no need for vulkan at all"

The ROADMAP `QUEUED STUDY` entry (and its `DIRECTION` sub-bullet) asks this study to (a) inventory every `wgpu`/`ash`/`naga` use in `anw` and classify it **AHB-only** (move to cam-engine-common) / **genuinely-GPU** (keep, optional) / **deletable**, (b) answer with evidence what the GPU path provides that direct AHB display cannot, (c) design the split (target crates, dependency direction, the cam-engine-common AHB present API, the app-support crate, the remaining core content, the cut sequence), and (d) estimate size and risk per candidate.

## 0. Stale premises corrected up front (the cam-mnn/cam-vulkan lesson)

1. **"The wgpu/naga/ash presenter stack is the dominant extractable payload" is half stale.** The *payload* claim holds (≈3.26 MB of the 7.67 MB stripped core, §1.4), but after C3 (`24947d98`, "delete the wgpu swapchain presenter") there is **no presenter wgpu code left**: `wgpu_present.rs` is gone, `window_owned_by_surface()` is a constant `false` (`anw/src/present.rs:46-48`), `Done.presented` is always `false` (`anw/src/pipeline_runner/worker.rs:1324`), and `surface_presented`/`surface_handoff` are `const false` (`worker.rs:1378-1384`). What remains is **engine-side AHB staging** (`wgpu_input`, `wgpu_pack`, `wgpu_ahb`) plus the marker-gated **debug probe** (`ahb_output_probe`). It belongs with the GPU engine, not in the present layer.
2. **"The present layer should move to cam-engine-common" is already done.** `cam-engine-common::present` (landed `d892fba4`) owns the `ASurfaceControl`/`ASurfaceTransaction` layer, the release bookkeeping and the `probe`/`available` state machine; `anw/src/app/{activity,preview}.rs` call it. It is Vulkan-free by construction (`cam-rust/cam-engine-common/src/present.rs:1-12`, no wgpu/ash in its `Cargo.toml`).
3. **"Does the wgpu presenter stay as an optional fallback or is it deleted?"** It is **deleted** (`24947d98`) and there is no present-layer reason to bring it back (§2). The `ahb_display.rs` unit tests carried over into cam-engine-common; the old `anw/src/ahb_display.rs` is now a **dead duplicate** (445 lines, no references outside itself).
4. **`presentation.rs` is not dead and cannot simply move.** It is the live CPU-blit fallback (`WindowTarget`, `anw/src/presentation.rs:114`), and it is coupled to `android_activity`'s `NativeWindow` (`presentation.rs:9-13`). cam-engine-common does not depend on android-activity and should not.
5. **`cam-engine-common`'s leaf rule needs an amendment.** `cam-rust/cam-engine-common/src/lib.rs:11-13` still says "engine-specific code (AHB paths, …) stays in the engine crates" while `present.rs` is an AHB path. The rule's intent is "no engine-specific *GPU* code"; the AHB present protocol is app/display-side and shared by every engine, so it belongs here. The doc line should be updated when the slot half moves (§3.2).
6. **An in-flight branch owns the present API next.** `agent-present-fixes` (local, 4 commits on `527472db`: `e5bf7a3a`, `4784cc61`, `26aec22f`, `edabc13c`) reworks exactly the release-context ownership this design builds on: `PendingCompletion = Box<dyn FnOnce(c_int) + Send>`, Arc-based release state, a `LayerGate` (hide intent vs applied state), and an AHB CPU read-window fix. Every code step below must rebase on it (§4 S0).

## 1. Inventory

### 1.1 Measurement method

- Source: the deployed `/sdcard/download/libsoftisp.so` (26,959,016 B, 2026-12-23 16:07; `DT_NEEDED` = libcamera2ndk, libandroid, liblog, libdl, libmediandk, libm, libc only).
- Symbol sizes: `llvm-nm --defined-only --print-size --format=posix`, each symbol attributed to the first matching crate-name substring. 29,525 defined symbols, 5,408,010 B summed (the `.text` section is 4,953,832 B; the sum includes data symbols and aliases, so treat the per-crate numbers as ±10%).
- Runtime footprint: `llvm-strip` on a copy → **7,669,568 B**. The deployed file is unstripped; the other ~19 MB are `.debug_*`.
- The attribution is a **lower bound** for the wgpu stack: transitive deps of wgpu (gpu-allocator, gpu-alloc, raw-window-handle, hexf-parse, …) are not counted under the wgpu name patterns.

### 1.2 The wgpu / ash / naga sites

Legend: **A** = AHB-only (Vulkan-free; move to cam-engine-common or cam-native-android), **B** = genuinely-GPU (belongs with a Vulkan engine: cam-burn/cam-vulkan, or optional), **C** = deletable.

| # | File:line(s) | What it is | Class | Disposition |
|---|---|---|---|---|
| 1 | `anw/src/wgpu_ahb.rs:20-50` | `NativeHandle` prefix + `ahb_fd()` (first dma-buf fd behind an AHB) | **A** | Move to `cam-native-android` (`ahb.rs` already owns the AHB FFI; it has `ahb_get_native_handle` at `ahb.rs:349`). |
| 2 | `anw/src/wgpu_ahb.rs:60-309` | `import_ahb_buffer`: AHB → `wgpu::Buffer` via `ash` (AHB extension, dma-buf fallback) | **B** | Move to cam-burn (`ahb_image.rs` already imports AHB images on the Burn device). Used by probe (`ahb_output_probe.rs:287,431`) and worker (`worker.rs:1470,1731`). |
| 3 | `anw/src/wgpu_ahb.rs:311-513` | `import_ahb_texture`: AHB → sampled `wgpu::Texture` | **B** | Only the probe uses it (`ahb_output_probe.rs:555`). Move with the probe. |
| 4 | `anw/src/wgpu_ahb.rs:515-615` | `create_device_with_ahb`: raw `vkCreateDevice` + `device_from_raw` for the probe | **B** | Only the probe uses it (`ahb_output_probe.rs:820`). Move with the probe. cam-burn's own device already enables the AHB extension (`cam-burn/src/ahb_image.rs:1-10`). |
| 5 | `anw/src/wgpu_input.rs:34-227` | `DeinterleavePipeline` (RAW16 AHB → Burn i32 planes) | **B** | Move to cam-burn; expose one engine call (§3.4). Used at `worker.rs:1515`. |
| 6 | `anw/src/wgpu_input.rs:229-398` | `VerbatimPipeline` (packed INT32 copy) | **B** | Same move. Used at `worker.rs:1509`. |
| 7 | `anw/src/wgpu_input.rs:400-631` | `GpuInputFill` + `check_*` pure validation + tests | **B** | Same move; the pure checks can stay hermetic in cam-burn. |
| 8 | `anw/src/wgpu_pack.rs:35-292` | `PackPipeline` (display tensor → AHB storage buffer) + `check_pack` + tests | **B** | Move to cam-burn (the image variant of the same pass already lives there: `cam-burn/src/ahb_image.rs:400-417`). Used at `worker.rs:1741,2061`. |
| 9 | `anw/src/ahb_output_probe.rs:63-78, 80-120, 122-194, 281-418, 420-750, 752-855` | `run_probe`/`probe_geometry`, WGSL shaders, GPU checks (b) write + (c) texture import, readback, `create_probe_device`, `block_on` | **B** | Debug-only. Move to cam-burn (behind the same marker) or gate in anw behind a non-default `ahb-output-probe` feature. Invoked from `pipeline_runner/mod.rs:174-175`. |
| 10 | `anw/src/ahb_output_probe.rs:196-279, 857-932` | `allocate_image_ahb`, the gralloc usage matrix, `alloc_ahb` + tests | **A** | Pure AHB allocation probing, no GPU. Can stay in anw (it is `ndk_sys` AHB only) or move to cam-engine-common; no wgpu involved. |
| 11 | `anw/src/pipeline_runner/worker.rs:175-183, 912-916, 989-997, 1447-1530` | `burn-wgpu` state fields + camera AHB import + input fill | **B** | Replaced by the engine call in §3.4; all `wgpu::` uses deleted. |
| 12 | `anw/src/pipeline_runner/worker.rs:1614-1622, 1677-1760, 2032-2130` | output-AHB import, `GpuAhbTarget`, display pack pass | **B** | Replaced by the engine call; `GpuHandles`/`GpuBuffer`/`GpuDisplay` raw-pointer crossing deleted (§3.4). |
| 13 | `anw/src/pipeline_runner/ahb.rs:14-20` | `GpuAhbTarget { ahb, buffer: wgpu::Buffer, pack }` | **B** | Deleted with #12. |
| 14 | `anw/src/pipeline_runner/worker.rs:1372-1384` | `surface_presented` / `surface_handoff` const-false plumbing | **C** | Delete the flags and their arms now that the swapchain is gone. |
| 15 | `anw/src/ahb_display.rs:1-445` | Old Path B copy (loader, `AhbDisplay`, hide/show, tests) | **C** | Dead: `cam_engine_common::present` superseded it; delete the file + `anw/src/lib.rs:18`. |
| 16 | `anw/Cargo.toml:36,40` + `anw/src/lib.rs:30-34` | `ash = "0.38"`, `wgpu = "30"`, module declarations | **C** | Removed once #2-#13 leave; `burn-wgpu` becomes an empty feature and is deleted. |

Not wgpu dependencies at all (kept): `anw/src/crashlog.rs:1014-1025` only names `naga::front::wgsl::lower`, `wgpu::core::context`, `wgpu_hal::vulkan`, `ash::extensions::khr` as third-party log-noise filters (they still fire for the dlopen'd engines' own wgpu); `anw/src/app/activity.rs:122-133` only creates the `wgpu-pipeline-cache` directory the engine writes into; `anw/src/ahb_output.rs:880,1019,1045` and `ahb_display.rs:224,267` are comments.

### 1.3 The AHB-only present sites (no wgpu, Vulkan-free)

| # | File:line(s) | What it is | Class | Disposition |
|---|---|---|---|---|
| 17 | `anw/src/ahb_output.rs:189-221` | `AhbAllocation` (image AHB, CPU mapping window, `MAP_OWNER_*`) | **A** | Move to cam-engine-common `present::slot` (§3.2). |
| 18 | `anw/src/ahb_output.rs:276-423` | `AhbView` (pixels/stride/owner window/`ahb_ptr`/`release_context`) | **A** | Same move. |
| 19 | `anw/src/ahb_output.rs:425-585` | `SlotLease`, `AhbLease`, `BufferRelease` trampoline | **A** | Same move; this is the present protocol half. |
| 20 | `anw/src/ahb_output.rs:676-1130` | `AhbOutputSlot` (allocate, `mark_busy`, `wait_free`, `buffers`, retire) | **A** | Same move; the runtime switches (`output_ahb_enabled`, `force_host_output`, …) stay in anw. |
| 21 | `anw/src/presentation.rs:1-802` | `WindowTarget` CPU blit (letterbox, R/B swap, stride) | stays | Window-coupled via `android_activity::ndk::native_window::NativeWindow` (`presentation.rs:9-13`); keep in anw unless a window trait is introduced (§3.2 note). |
| 22 | `anw/src/present.rs:1-99` | present glue (`present_source`, `repaint_allowed`, `present_frame*`) | stays | One constant `window_owned_by_surface() -> false` to delete (`present.rs:46-48`). |

### 1.4 Classification summary

Counts over the wgpu/ash/naga inventory (rows 1–16): **A = 2** (rows 1, 10), **B = 11** (rows 2–9, 11–13), **C = 3** (rows 14–16). The AHB-only table adds four more A rows (17–20, one candidate group: the slot/lease core), so the combined classification is **A = 6 rows / 3 candidate groups, B = 11 rows, C = 3 rows**, plus two keep-only mentions and `presentation.rs` staying.

Top payloads in the deployed core (symbol-attributed bytes):

| Crate | Symbols | Bytes | Share of the 7.67 MB stripped image |
|---|---|---|---|
| naga | 2,796 | 1,427,791 | 18.6% |
| wgpu_core | 3,930 | 1,265,636 | 16.5% |
| wgpu_hal | 1,115 | 322,456 | 4.2% |
| ash | 635 | 144,734 | 1.9% |
| wgpu (facade) | 211 | 64,152 | 0.8% |
| wgpu_types | 214 | 38,384 | 0.5% |
| **wgpu stack total** | **≈8,901** | **≈3,263,153** | **≈42.5%** |

For comparison, the next largest attributed payloads: cam_isp 765,440 B, anw itself 229,887 B, android_activity 134,244 B, jni 134,116 B, cam_ipa 58,804 B, cam_engine_common 14,813 B. The parent's first pass counted only `wgpu_core + naga + ash` (≈7,300 symbols); adding `wgpu_hal`/`wgpu_types`/the `wgpu` facade gives ≈8,900 symbols and the 3.26 MB total.

## 2. Evidence question: what does the wgpu path provide that AHB display cannot?

### 2.1 What is actually left

After C3 the wgpu code in the core is **not present-layer**: `wgpu_input`/`wgpu_pack` stage camera and display tensors for the Burn engine, `wgpu_ahb` imports AHBs on the engine's device, and `ahb_output_probe` is a marker-gated capability probe. The present path is 100% `ASurfaceControl` (`cam-engine-common/src/present/{android.rs,mod.rs}`) or the CPU blit.

### 2.2 Capability comparison (deleted Path A vs Path B today)

| Capability | Deleted wgpu swapchain (Path A) | AHB / ASurfaceControl (Path B) | Evidence |
|---|---|---|---|
| Zero-copy AHB to screen | AHB → `VkImage` import + shader copy into swapchain | Direct `ASurfaceTransaction_setBuffer` of the AHB handle | `cam-engine-common/src/present/android.rs:354-419` |
| Vulkan device in the presenter | Yes (own device, own swapchain) | None (dlsym only) | `present.rs:1-12` (the directive's requirement) |
| R/B channel-order fix | Fragment shader swizzle | None — the producer must write RGBA into an `R8G8B8A8` AHB | `presentation.rs:27-36,53-64` (the CPU blit is the only swapper left) |
| Rotation | Shader modes 1–5 | Not wired; the compositor can do it via `setBufferTransform`/`setGeometry` (API 29/31), or the engine pre-rotates (cam-burn's pack already rotates) | `/data/data/com.termux/files/usr/include/android/surface_control.h:469,516` |
| Letterbox / scale | 1:1 only (`dims.scale` fixed 1.0; centre/crop) | Not wired; the compositor supports `setGeometry` (29), `setScale`/`setPosition`/`setCrop` (31) | `surface_control.h:474,488,505,528` |
| Multi-buffer pacing | `desired_maximum_frame_latency: 2`, acquire/present | Slot ring (3 for DirectVulkan, 1 otherwise) + release callback; on API < 36 the callback runs immediately after `setBuffer` | `worker.rs:74,1058-1059`; `present/android.rs:393-408`; `surface_control.h:191-214` |
| Pre-36 pacing alternative | (n/a) | `setOnComplete` (API 29) + `ASurfaceTransactionStats_getPreviousReleaseFenceFd` gives the real reuse point | `surface_control.h:309,280-303` |
| Presented-pixel readback | `COPY_SRC` + texture→buffer debug dump | Lost; debug capture dumps the AHB mapping instead | `debug_capture.rs`, `ahb_output.rs:315-351` |
| Present isolation from a wedged present | Dedicated presenter thread | Synchronous on the app thread (no `vkQueuePresentKHR` to wedge) | `20261222-ahb-present-layer.md` §2 |

### 2.3 Verdict

**No wgpu presenter is kept.** Path A stays deleted, with no optional feature fallback:

- Its presenter-unique capabilities are either debug-only (readback), anti-desirable for a live preview (2-frame latency), or achievable on Path B through the compositor (`setGeometry`/`setScale`/`setBufferTransform`, API 29/31) or the engine’s pack (rotation, channel order).
- What Path B genuinely lacks today is not a GPU presenter: it is (a) geometry wiring (letterbox/rotation via the compositor), (b) a pre-API-36 release signal (use `setOnComplete` instead of the immediate callback), and (c) an acquire fence handoff (`AhbBinding.fences.acquire` already exists in cam-types and is ignored: `present(..., acquire_fence_fd = -1)`). All three are present-layer work in cam-engine-common, none needs Vulkan.
- The remaining wgpu payload is engine staging: the right owner is cam-burn, not the present layer (§3.4).

## 3. Target shape

### 3.1 Dependency direction (after the split)

```
cam-types ◄── cam-native-android ◄── cam-engine-common   (present: layer + slot + lease; Vulkan-free)
   ▲                                      ▲
   │                                      │
cam-isp ◄── cam-burn                     anw ◄── softisp-app-support   (crashlog/startup/config/…)
              ▲                           │
              └──── dlopen'd engine ──────┘        anw keeps: camera, workers, app, CPU blit
```

Rules:
- `cam-engine-common` never depends on `wgpu`/`ash`/`naga`, and never on `android-activity`. It may use `cam-native-android` (AHB FFI + symbols), `libc`, `cam-types`.
- `cam-burn` owns every `wgpu`/`ash` shader and pipeline; `anw` owns none.
- `softisp-app-support` depends on `cam-types` (for `runtime_config::Flag`), `log`, `libc`, `ndk-sys`/`cam-native-android`; never on an engine crate.
- `anw` keeps only app policy: camera, worker orchestration, window lifecycle, CPU blit.

### 3.2 The cam-engine-common AHB present API

Target module layout (extends the landed `present.rs`):

```
cam-rust/cam-engine-common/src/present/
  mod.rs        re-exports, PresentFrame/Presented/PresentError, docs
  android.rs    ASurfaceControl loader + AhbLayer (moved from present.rs/android.rs)
  stub.rs       non-Android stubs
  slot.rs       AHB output slot + lease + release context (from anw::ahb_output)
  gate.rs       LayerGate (from agent-present-fixes)
```

Types and ownership:

```rust
// mod.rs
pub struct AhbLayer { /* loader, control, gate, pending: PendingRelease */ }

/// One frame handed to the compositor. `binding` is the cross-engine AHB
/// currency already defined in cam-types (ptr, len, fences, stride, extent).
pub struct PresentFrame<'a> {
    pub binding: &'a AhbBinding,
    pub lease: Option<AhbLease>,   // slot::AhbLease, consumed exactly once
}

pub struct Presented { pub bytes: usize }

pub fn present(layer: &mut AhbLayer, frame: PresentFrame<'_>) -> Result<Presented, PresentError>;

// slot.rs
pub struct AhbAllocation { /* id, *mut AHardwareBuffer, map: AtomicPtr<u8>, owner */ }
pub struct AhbView { /* Arc<AhbAllocation>, SlotLease, ... */ }
pub struct AhbLease { /* token, Arc<SlotLease>, ... */ }
pub struct AhbOutputSlot { /* allocation, capacity, extent, generation, lease */ }
```

Ownership contract:
- **Layer** — created by the app from its `ANativeWindow` (`create_layer`), kept for the window lifetime. cam-engine-common owns its internals and the hide/show/drop semantics; the app decides when to create/drop it.
- **Slot ring** — the app/worker owns the *policy* (how many slots, extent changes, retirement, when to lease). cam-engine-common owns each slot’s allocation, CPU-window ownership and lease state machine.
- **Lease** — created by the slot when the worker marks it busy (`mark_busy`), carried in `Done.ahb` to the presenter, and consumed exactly once: by the compositor’s release completion, or by the layer’s `hide()`/`drop()` drain with fence `-1`. A slot is never reused until its lease is released. This is the same invariant `anw/src/ahb_output.rs:587-670` implements today, moved down.
- **Release completion** — cam-engine-common owns the pending list and the trampoline; the caller’s completion closure keeps its release state alive (`PendingCompletion`, the `agent-present-fixes` direction). `PresentFrame::lease` is the only handle that can clear the busy flag.

API additions that close the §2 gaps (same step or a follow-up, all Vulkan-free):
- `PresentFrame::acquire_fence` from `binding.fences.acquire` (the fd is handed to `ASurfaceTransaction_setBuffer`, which takes ownership).
- geometry: `ASurfaceTransaction_setGeometry`/`setScale`/`setPosition` resolved optionally (API 29/31) for letterbox/rotation when the app asks for a fitted present.
- pre-36 pacing: resolve `setOnComplete` + `ASurfaceTransactionStats_getPreviousReleaseFenceFd` and complete the lease there when `setBufferWithRelease` is absent.

Note on `presentation.rs`: it stays in anw for now. A later phase could move it if cam-engine-common grows a `Window` trait (`lock/post/set_geometry`) that anw implements for `NativeWindow`; that is not part of this cut.

### 3.3 The app-support crate

New workspace member `softisp-app-support` (directory `anw-support/` or `app-support/`; the exact path is the parent’s call). Contents, moved verbatim:

| Module | Lines | Notes |
|---|---|---|
| `crashlog.rs` | 1,081 | file log + `log::` forwarder; needs `libc`, `android_logger` (Android target), `log` |
| `startup.rs` | 201 | startup timeline; depends on crashlog |
| `runtime_config.rs` | 251 | the app’s `Flag` constants; depends on `cam-types::runtime_config` |
| `capabilities.rs` | 396 | capability probe ladder; needs `ndk-sys` |
| `black_screen_trap.rs` | 209 | pure decision logic; depends on runtime_config |
| `storage.rs` | 140 | storage-path probing |
| `debug_capture.rs` | 53 | app debug state |
| **total** | **2,331** | |

`proximity.rs` (645) stays in anw: it depends on `cam-isp::eis` and `cam-types::mmap_buffer` (engine-side math).
Size: ~22 KB attributed in the deployed core today (`crashlog` 13,978 + `startup` 1,896 + `capabilities` 3,260 + `runtime_config` 1,052 + `storage` 1,040 + `black_screen_trap` 404). The win is structural (anw stops being the only home for reusable app code; the shim can reuse the logger), not MB-scale.

### 3.4 cam-burn GPU staging + ABI

Replace the raw-pointer handoff on `GpuEngine` (`cam-isp/src/engine.rs:706-778`) with data-only calls:

```rust
pub trait GpuEngine: Send + Sync {
    /// Deinterleave/verbatim-copy a camera AHB into the staged input tensor.
    fn fill_input_from_ahb(&self, ahb: *mut c_void, len: usize, width: u32, height: u32)
        -> Result<(), String> { Err("unsupported".into()) }

    /// Pack the display tensor into the output AHB (image or data-buffer).
    fn pack_display_to_ahb(&self, ahb: *mut c_void, len: usize, width: u32, height: u32)
        -> Result<Option<(u32, u32)>, String> { Ok(None) }
}
```

- `GpuHandles`, `GpuBuffer`, `GpuDisplay`, `take_gpu_display`, `drop_gpu_display`, `begin_gpu_input`, `cancel_gpu_input`, `take_gpu_ahb_written` are deleted from cam-isp; the core never sees a `wgpu::` type.
- `wgpu_input`, `wgpu_pack`, `wgpu_ahb::import_ahb_buffer` move into cam-burn (joining `ahb_image.rs`, which already owns the AHB image import and says why: "`as_hal` only matches when wgpu, wgpu-hal and ash are one crate instance" — `cam-burn/src/ahb_image.rs:8-10`). This also removes the current cross-`.so` wgpu-type sharing (`worker.rs:1458-1461,1682-1685`).
- This changes the `GpuEngine` vtable → **ENGINE_ABI_REVISION 6 → 7** (`cam-types/src/dynamic.rs:210`), so every engine `.so` is rebuilt (build-test-libs.sh already redoes them).
- The probe’s GPU half + `create_device_with_ahb` + `import_ahb_texture` move to cam-burn (or an `ahb-output-probe` feature in anw, default off). The gralloc usage matrix can stay in anw (no GPU).

### 3.5 What anw keeps (the remaining core content)

| Content | Lines today | After the split |
|---|---|---|
| `camera/` (HAL3 session, callbacks, metadata, sensor, frame, 3A) | 2,174 | unchanged |
| `pipeline_runner/` (worker, reorder, AHB bridge) | ~3,325 | ~3,000 (staging arms replaced by engine calls; dead surface flags removed) |
| `ahb_output.rs` (switches + ring policy) | 1,451 | ~450 (slot/lease moved) |
| `ahb_input.rs` | 196 | unchanged |
| `presentation.rs` + `present.rs` | 901 | ~850 (constant ownership helper removed) |
| `proximity.rs` | 645 | unchanged |
| `app/` (activity, preview, profile/engine select) | 2,435 | ~2,400 |
| `pipeline.rs`, `engine_loader.rs`, `lib.rs` | 745 | unchanged |
| support modules | 2,331 | moved to `softisp-app-support` |
| wgpu modules (wgpu_ahb/input/pack/probe) | 2,492 | moved to cam-burn / deleted |

Net: roughly a third of anw’s 17,140 `src/` Rust lines leave (build.rs and the benchmark test are outside the table), and the core ends with **zero wgpu/ash**.

## 4. Cut sequence

Each step is a separate atomic commit (or short branch) and leaves the tree buildable. `S0` is a prerequisite, not a commit.

### S0 — prerequisites (parent-owned)

- Land `agent-present-fixes` (present release-context rework). This design’s present steps rebase on it; its `PendingCompletion`/`LayerGate`/read-window changes are assumed as the base API.
- Confirm the gpu-output device gate (already landed `9ad00523`, user-confirmed 2026-12-22) and rebase onto the latest `origin/master` before each step.
- No cut; gate: `cargo fmt --all -- --check`, present-fixes’ own gate green.

### S1 — delete the dead `anw/src/ahb_display.rs`

- Delete the file and `anw/src/lib.rs:18`.
- Gate: `cargo fmt --all -- --check`; `cargo check -p softisp-anw --all-targets` and `--no-default-features`; `cargo clippy -p softisp-anw --lib --no-default-features -- -D warnings`.
- Risk: none (no references; verified by grep).

### S2 — app-support crate (independent of the present files)

- Create the workspace member, move the seven modules, keep `anw` re-exports (`pub(crate) use support::{crashlog, runtime_config, ...}`) so call sites change in one line each.
- Gate: `cargo fmt --all -- --check`; `cargo clippy -p softisp-app-support --lib -- -D warnings`; `cargo test -p softisp-app-support --lib --no-fail-fast`; `cargo check -p softisp-anw --all-targets` ± default features; anw lib tests unchanged.
- Risk: low–medium (mechanical import churn across ~15 files; `runtime_config` is used everywhere).

### S3 — wgpu staging into cam-burn (the size win)

- Add `fill_input_from_ahb`/`pack_display_to_ahb` to `GpuEngine` (cam-isp), implement them in cam-burn using the moved `wgpu_input`/`wgpu_pack`/`import_ahb_buffer`, and rework `worker.rs` to call them (delete `GpuAhbTarget`, the wgpu state fields and the raw-pointer boxes).
- Bump `ENGINE_ABI_REVISION` to 7 and rebuild every engine.
- Gate: `cargo clippy -p cam-burn --features wgpu --all-targets -- -D warnings`; `cargo test -p cam-burn --lib --features wgpu --no-fail-fast` (the wgpu tests run where a Vulkan device exists); `cargo clippy -p cam-isp --lib --features rectifier -- -D warnings`; `cargo check -p softisp-anw --all-targets`; anw lib tests; a device run of one frame path (image slot + data-buffer slot) before landing.
- Risk: high (cross-`.so` ABI, GPU staging correctness, device-only validation). It removes a fragile assumption (the shared wgpu instance) at the cost of one ABI bump.

### S4 — probe out, drop `wgpu`/`ash` from anw

- Move the GPU probe half (+ `import_ahb_texture`, `create_device_with_ahb`) to cam-burn behind its marker, or feature-gate `ahb_output_probe` in anw as `ahb-output-probe` (default off). Keep the gralloc matrix where it stays.
- Remove `ash`/`wgpu` from `anw/Cargo.toml`, the module declarations, and the now-empty `burn-wgpu`/`burn-vulkan` features (`burn-dynamic = ["burn"]`).
- Gate: `cargo tree -p softisp-anw --target aarch64-linux-android | grep -E 'wgpu|ash|naga'` → empty; `cargo check -p softisp-anw --all-targets` ± default; clippy `-D warnings`; rebuild the core (`./build-test-libs.sh --core`) and confirm the deployed `.so` loses the wgpu stack (`llvm-nm` count), then a device smoke run.
- Risk: medium (probe availability, feature cleanup); the size measurement is the acceptance test.

### S5 — AHB slot/lease into cam-engine-common

- Move `AhbAllocation`/`AhbView`/`SlotLease`/`AhbLease`/`BufferRelease`/`AhbOutputSlot` (with their hermetic tests) to `cam-engine-common/src/present/slot.rs`; re-point `ndk_sys` uses to `cam-native-android`’s AHB wrappers (extend `ahb.rs` only for the calls it lacks); keep the app switches in anw.
- Update `cam-engine-common/src/lib.rs:11-13`’s leaf-rule wording (AHB present is shared app/display protocol, not engine-specific).
- Gate: `cargo fmt --all -- --check`; `cargo clippy -p cam-engine-common --lib -- -D warnings`; `cargo test -p cam-engine-common --lib --no-fail-fast`; `cargo test -p softisp-anw --lib --no-fail-fast`; a device present run.
- Risk: medium–high (lease lifecycle is where the past UAF/stranding defects lived; rebase on present-fixes required).

### S6 — present API completion

- Add `PresentFrame`/`Presented`, pass the acquire fence, wire geometry (optional symbols) and pre-36 `setOnComplete` pacing.
- Gate: hermetic cam-engine-common tests; anw tests; device A/B (letterbox/rotation, no tearing on a pre-36 device if available).
- Risk: medium (device behavior of compositor transforms).

### S7 — cleanup + docs

- Delete the dead surface flags (`Done.presented`, `surface_presented`, `surface_handoff`), the constant `window_owned_by_surface`, stale comments in `ahb_output.rs`/`ahb_display` references, and the `preview_presents` surface argument if it simplifies.
- Gate: fmt; clippy; anw lib tests.

Recommended execution order: **S1 → S2 → S3 → S4 → S5 → S6 → S7** (S2 can run in parallel with S3: disjoint files; S5/S6 must wait for present-fixes).

## 5. Size and risk per candidate

| Candidate | Source lines | Runtime bytes removed | Risk | Notes |
|---|---|---|---|---|
| S1 dead `ahb_display.rs` | 445 | ≈0 (linker-GC’d today) | none | pure confusion removal |
| S2 app-support | 2,331 moved | ≈0 (moves, does not remove) | low–medium | enables shim reuse |
| S3 wgpu staging | ~1,550 moved | see S4 | high | ABI rev 7, device gate |
| S4 probe + deps drop | 932 moved/gated | **≈3.26 MB** (≈42% of the stripped core; ≈8,900 symbols) | medium | the acceptance measurement |
| S5 AHB slot/lease | ~1,000 moved | ≈0 (moves) | medium–high | architecture + lease correctness |
| S6 present API | ~150 added | 0 | medium | device-only validation |
| S7 cleanup | ~100 | small | low | |

The deployed `.so` is 26,959,016 B unstripped (7,669,568 B stripped). S3+S4 remove the wgpu stack from the runtime image; the unstripped file shrinks by its debug share too (the debug sections are ~19 MB and roughly proportional to code volume, so expect the file to drop by several MB; the exact number is only measurable after the cut).

## 6. Risks and open questions

1. **ABI bump (S3).** `GpuEngine` vtable changes; every engine `.so` must be rebuilt together (`build-test-libs.sh` does). A stale staged lib with a new core is a vtable mismatch → crash. Mitigation: the `ENGINE_ABI_REVISION` handshake already guards registration.
2. **wgpu instance identity.** Today anw casts the engine’s raw device/queue pointers into its own `wgpu::Device` (`worker.rs:1458-1461`); cam-burn’s own docs say the two copies are different instances (`cam-burn/src/ahb_image.rs:8-10`). Moving staging into cam-burn removes the hazard; until then it is a latent soundness question.
3. **Present-fixes rebase.** S5/S6 touch the same `present.{rs,android.rs,stub.rs}` and `ahb_output.rs` the in-flight branch rewrites. Serialize after it lands; do not start S5 from `527472db`.
4. **Device-only validation.** GPU staging, present geometry, pre-36 pacing and lease timing cannot be verified on this host. Each of S3–S6 needs a user-run device check (§1.7 of AGENTS.md: the user installs and launches; the agent builds).
5. **API-level floor.** minSdk 24: `ASurfaceControl` is 29+, `setGeometry` 29, `setScale`/`setPosition`/`setBufferTransform` 31, `setBufferWithRelease` 36. The present layer must degrade to the CPU blit below 29 and must not require 31/36 symbols (resolve optionally, like the existing loader does).
6. **Feature cleanup.** After S4, `burn-wgpu`/`burn-vulkan` gate nothing in anw. Removing them touches `engine_select.rs`’s `cfg!` and the docs; do it in S4, not S7, to keep the feature graph honest.
7. **cam-isp static rlib.** The core still statically links cam-isp (765 KB attributed) and cam-ipa (59 KB). That is outside this study; the ROADMAP already asks for a separate inventory.
8. **Probe value.** The probe answered real device questions (gralloc usage matrix, AHB import visibility). Moving it to cam-burn keeps it runnable for developers; deleting it loses the answer record. Recommendation: move, do not delete.

## 7. Follow-ups the parent should record in the ROADMAP

1. **Present-fixes prerequisite** for S5/S6 (rebase point), with its own gate. *Dependencies:* none; blocks the present AHB consolidation.
2. **wgpu staging → cam-burn** (S3+S4), including the `GpuEngine` data-only API and `ENGINE_ABI_REVISION` 7. *Dependencies:* gpu-output device gate (satisfied); serialize with present-fixes on `worker.rs`/`ahb_output.rs`? (S3 touches worker.rs; present-fixes touches preview/ahb_output/present.rs — overlap only on `ahb_output.rs` for S5, so S3 can run first.)
3. **Pre-36 present pacing** via `setOnComplete` + `getPreviousReleaseFenceFd`, and the acquire-fence handoff from `AhbBinding.fences.acquire`. *Dependencies:* S5/S6.
- **Compositor geometry wiring** (`setGeometry`/`setScale`/`setBufferTransform`, optional symbols) for AHB letterbox/rotation. *Dependencies:* S6; device test.
5. **AHB CPU read-window ownership** follow-up already covered by present-fixes; do not duplicate.
6. **Probe relocation** decision record (cam-burn marker vs `ahb-output-probe` anw feature). *Dependencies:* S3.
7. **Leaf-rule doc amendment** in `cam-engine-common/src/lib.rs` (AHB present is shared display protocol, not engine-specific). *Dependencies:* S5.
8. **`presentation.rs` window abstraction** (optional later move to cam-engine-common). *Dependencies:* S6, a `Window` trait design.
9. **cam-isp/cam-ipa static rlib inventory** (already in the ROADMAP QUEUED STUDY; unchanged by this study). *Dependencies:* none.

## 8. Headline summary (report-back)

- **Classification:** A = 6 rows / 3 candidate groups (AHB native-handle helper, probe gralloc matrix, the AHB slot/lease core), B = 11 rows (wgpu_ahb imports + device creation, wgpu_input, wgpu_pack, probe GPU checks, worker staging arms, `GpuAhbTarget`), C = 3 rows (dead `anw/src/ahb_display.rs`, dead surface flags, the `ash`/`wgpu` dependency declarations).
- **Top payload:** the wgpu stack ≈3.26 MB (42.5% of the 7.67 MB stripped core; ≈8,900 symbols: naga 1.43 MB, wgpu_core 1.27 MB, wgpu_hal 0.32 MB, ash 0.14 MB, wgpu 0.06 MB, wgpu_types 0.04 MB).
- **The stale-label correction:** this payload is no longer the presenter. It is engine-side AHB staging plus a debug probe; the present layer is already AHB/Vulkan-free in cam-engine-common.
- **Verdict on the wgpu presenter:** stays deleted; no optional fallback. Path B’s real gaps are geometry wiring, pre-36 release pacing and the acquire fence — all Vulkan-free present-layer work.
- **Recommended cut order:** S1 (dead delete) → S2 (app-support) → S3 (wgpu staging to cam-burn) → S4 (probe out; drop wgpu/ash from anw) → S5 (AHB slot/lease to cam-engine-common, after present-fixes) → S6 (present API completion) → S7 (cleanup).
