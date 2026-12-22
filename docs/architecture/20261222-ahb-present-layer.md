# 2026-12-22 — AHB-centric present layer design (Vulkan-free core)

**Status:** design study (read-only audit of code; no code changed).  
**Authoring session:** subagent, worktree `todo-present-layer` / branch `agent-present-layer`, based on `origin/master` `76d09050`.  
**Committed as:** `docs(architecture): AHB-centric present layer design`.

## Context / mandate

User directive (2026-12-22):

> "move to cam-engine-common and it is valid for vulkan based engine only too. so present layer handle ahb and no need for vulkan at all"
> + "study what else is still live in libsoftisp.so and better move out as standalone lib or move to correspondent lib"

ROADMAP `QUEUED STUDY` / `DIRECTION` entry (docs/overview/ROADMAP.md:3286-3287) confirms the scope: inventory every `wgpu`/`ash`/`naga` use in `anw`, classify each as **AHB-only** (move to cam-engine-common), **genuinely-GPU** (keep optional / engine-side), or **deletable**; decide whether the wgpu swapchain presenter (Path A) is deleted or kept optional behind a feature; sketch the AHB-centric present API for cam-engine-common (Vulkan-free, must also serve cam-vulkan/cam-burn); give a cut sequence with gates and risks.

Measured evidence (parent, deployed 27 MB `libsoftisp.so`): `DT_NEEDED` = system libs only; every engine already `dlopen`s. Static content ≈ 30,207 defined symbols, of which **wgpu_core 3,188 + naga 2,710 + ash 1,363 ≈ 7,300 symbols are the presenter GPU stack** — by far the largest extractable payload in the core. `tract 0`, `isp_rectifier 0`, `cam_engine_common 8`, `cam_types 6`.

Key sources read (read-only, this worktree):
- `anw/src/ahb_display.rs` — Path B (ASurfaceControl / ASurfaceTransaction direct AHB display), complete.
- `anw/src/wgpu_present.rs` — Path A (wgpu swapchain presenter), complete.
- `anw/src/wgpu_ahb.rs`, `wgpu_pack.rs`, `wgpu_input.rs` — the GPU half.
- `anw/src/presentation.rs`, `present.rs`, `lib.rs`, `app/preview.rs`, `app/activity.rs`, `pipeline_runner/{mod,worker,ahb}.rs`, `debug_capture.rs`, `crashlog.rs`.
- `docs/isp/20261220-ahb-present-lifecycle-audit.md` (defects #1-#14).
- `docs/isp/20261219-presenter-device-isolation.md` (the `.so`-boundary / TypeId isolation findings).
- `cam-rust/cam-engine-common/src/lib.rs` (the leaf rule) and `src/display.rs` (what lives there today).
- `anw/Cargo.toml` (features + `ash`/`wgpu` deps).

## 1. INVENTORY — every wgpu/ash/naga use in anw, file:line, classified

Legend: **AHB-only** = pure `AHardwareBuffer`/`ANativeWindow`/`ASurfaceControl` plumbing, no GPU, can move to cam-engine-common (which must stay Vulkan-free). **Genuinely-GPU** = shader/swapchain/import/compute on a Vulkan device; belongs with a Vulkan engine (cam-vulkan/cam-burn) or stays optional in anw. **Deletable** = dead code or the whole swapchain Path A pending the verdict in §2.

### AHB-only → cam-engine-common (Vulkan-free)

| # | File:line(s) | What it is | Classification | Notes |
|---|---|---|---|---|
| 1 | `anw/src/ahb_display.rs` (whole file, 1-445) | Path B: `SurfaceControlLoader` dlsyms `ASurfaceControl_*`/`ASurfaceTransaction_*` from `libnativewindow.so`/`libandroid.so`; `AhbDisplay::present_ahb_raw()` attaches an `AHardwareBuffer*` to a layer via `ASurfaceTransaction_apply()`; `hide()`/`show()`/`probe()`/`available()`. | **AHB-only** | Zero Vulkan. This IS the present layer the directive wants. `REQUIRED_SYMBOLS` (line 70) names all 6 entry points. Has unit tests (line 411). |
| 2 | `anw/src/presentation.rs` (whole file, 1-709) | `WindowTarget`: `ANativeWindow_lock` + nearest-neighbour blit, aspect-preserving letterbox (`Viewport::fit`), R/B swap (`PixelCopy::SwapRedBlue`), black bars. Pure host, no GPU. | **AHB-only** (CPU present fallback) | The CPU blit path used when Path B is unavailable. Vulkan-free host code + NDK window only. |
| 3 | `anw/src/present.rs` (1-77) | `present_frame`, `present_source`, `cpu_bytes_for_presentation`, `repaint_allowed`; `window_owned_by_surface()` (line 44) — **except** its `burn-wgpu` arm which calls `wgpu_present::owns_window()` (line 47). | **AHB-only** (one cfg line to sever) | Glue between `Done` and the present sink. The `owns_window()` coupling is the only GPU touch. |
| 4 | `anw/src/ahb_output.rs` | `AhbOutputSlot`/`AhbView`/`AhbLease`, `MAP_OWNER_PREVIEW`, CPU window + GPU window on AHB slots. | **AHB-only** (already) | Part of the AHB present chain; not wgpu, listed for completeness. |
| 5 | `anw/src/ahb_input.rs` | Camera AHB input slots. | **AHB-only** (already) | Listed for completeness. |

### Genuinely-GPU → stays with a Vulkan engine, or optional in anw

| # | File:line(s) | What it is | Classification | Notes |
|---|---|---|---|---|
| 6 | `anw/src/wgpu_present.rs` (whole file, 1-1839) | Path A: `SurfacePresenter` — own `wgpu::Instance`/`Device`/`Queue`/surface (line 278 `new()`), WGSL present shader (line 114 `SHADER`) with rotation + R/B swizzle, `layout()` 1:1 placement (line 99), `import()` AHB→`VkImage` texture on the presenter device (line 753 via `wgpu_ahb::import_ahb_texture`), swapchain acquire/render/`present()` (line 473), job channel + presenter thread (line 1365 `presenter_loop`), `prewarm()` (line 1190), `on_window_terminated()` (line 1228), `submit()` (line 1271). | **Genuinely-GPU** (Path A — the verdict in §2) | The dominant payload: wgpu_core 3,188 + naga 2,710 symbols live here and in its transitive deps. |
| 7 | `anw/src/wgpu_ahb.rs` (641 lines) | `import_ahb_texture()` (line 315): AHB→`VkImage` sampled texture on a Vulkan device (uses `ash::vk`, `device.as_hal::<Vulkan>()` line 340). `import_ahb_buffer()` (line 64): AHB→`VkBuffer`, `#[allow(dead_code)]`. `create_device_with_ahb()` (line 519): raw `vkCreateDevice` + `device_from_raw`/`create_device_from_hal` for the presenter device. | **Genuinely-GPU** | `import_ahb_texture` is the presenter-side half of Path A. `import_ahb_buffer` is dead (see #17). Uses `ash` (lines 69, 204, 323, 359, 522, 595) + `wgpu::hal` (line 19). |
| 8 | `anw/src/wgpu_pack.rs` (285 lines) | `PackPipeline`: GPU compute pass that packs Burn's `[1,3,H,W]` f32 display tensor into BGRA u32 words in an AHB-backed buffer (`PACK_SHADER`, line 13). | **Genuinely-GPU** (engine-side) | Feature-gated `burn`. cam-burn's GPU display pack; belongs with the Burn engine, not the present layer. |
| 9 | `anw/src/wgpu_input.rs` (622 lines) | `DeinterleavePipeline`/`VerbatimPipeline`: GPU compute passes that de-interleave RAW16 AHBs into Burn's i32 input tensor (`DEINTERLEAVE_SHADER` line 12, `VERBATIM_SHADER` line 204). | **Genuinely-GPU** (engine-side) | Feature-gated `burn`. Input-side GPU compute; belongs with the engine that consumes it. |
| 10 | `anw/src/lib.rs` lines 30-36 | Module declarations: `wgpu_ahb` (always), `wgpu_input` (cfg burn), `wgpu_pack` (cfg burn), `wgpu_present` (cfg burn-wgpu). | **Mixed** | The `burn-wgpu` gate is what pulls wgpu into the core cdylib. |
| 11 | `anw/Cargo.toml` line 32, 36 | `ash = "0.38"`; `wgpu = { version = "30", default-features = false, features = ["vulkan", "wgsl"] }` (android target). | **Genuinely-GPU** | The dependency declaration that brings ~7,300 symbols into `libsoftisp.so`. |
| 12 | `anw/src/pipeline_runner/worker.rs` lines 1504-1531, 1566-1660, 1886-1951, 2021-2043 | `burn-wgpu`-gated: `wgpu_present::ready()`/`in_flight()`/`submit()`, `wgpu::Device`/`Queue` downcast from `gpu_handles` (line 1571), `wgpu_pack::PackPipeline` (line 1626), `wgpu_ahb::import_ahb_buffer` (line 1616), surface handoff (line 2025). | **Genuinely-GPU** (engine→presenter handoff) | The worker is where the engine's AHB meets the presenter. The `burn-wgpu` arms are the coupling to cut. |
| 13 | `anw/src/app/preview.rs` lines 460-463, 688-691 | `wgpu_present::prewarm()` (line 462), `wgpu_present::failed()` (line 689); `window_owned_by_surface()` via `present.rs`. | **Genuinely-GPU** (Path A control) | Preview decides Path B vs surface path. |
| 14 | `anw/src/app/activity.rs` lines 158-159, 236-237 | `wgpu_present::on_window_terminated()` (cfg burn-wgpu). | **Genuinely-GPU** (Path A teardown) | Window-lifetime teardown of the swapchain presenter. |
| 15 | `anw/src/debug_capture.rs` lines 29-33, 41-42, 65-66, 82-83 | `DISPLAY_PATH`/`SURFACE_PATH`, `take()`, `release_present()`, `claim_present()` — all cfg `burn-wgpu`, consumed only by `wgpu_present`. | **Genuinely-GPU** (debug, Path A only) | `arm()`/`reset()`/`freeze_armed()` are ungated and used by the worker loop; keep those. |

### Deletable

| # | File:line(s) | What it is | Why deletable |
|---|---|---|---|
| 16 | `anw/src/wgpu_present.rs` (whole file) | Path A swapchain presenter. | **The §2 verdict** — delete or keep optional. |
| 17 | `anw/src/wgpu_ahb.rs` line 64 `import_ahb_buffer()` | `#[allow(dead_code)]` — "consumed by the output handoff once the tensor handle is exposed"; never called (line 63 comment). | Dead code today; delete now or when GPU output lands. |

### No wgpu/ash/naga at all (for completeness)
`anw/src/crashlog.rs` — only *comments* naming `naga`/`wgpu` as third-party noise in the `WORKSPACE_MODULES` filter (line 708, 1015-1026). No actual wgpu/ash/naga code. `anw/src/pipeline_runner/{mod,ahb}.rs` — no wgpu (ahb.rs line 14-19 has a cfg burn-wgpu `wgpu::Buffer` field in `GpuAhbTarget`, see worker.rs usage). `cam-engine-common/` — none by design (leaf rule, lib.rs:11-13).

---

## 2. EVIDENCE QUESTION — Path A (wgpu swapchain) vs Path B (ASurfaceControl direct AHB)

### What Path A actually provides (quoted from wgpu_present.rs)

**Geometry placement — 1:1, centred, cropped, rotated (no scaling).** `layout()` (line 99):
> "1:1 contract: one display pixel maps to exactly one surface pixel (`scale == 1.0`), so a screen capture can be compared directly against the engine's output frame. The frame is centred when it is smaller than the surface and centre-cropped when it is larger ... `rotate` 1 and 3 transpose the frame first."

`dims.scale` is hard-coded `1.0` (line 107). There is **no scaling** — only centering/cropping and 90° rotations.

**Channel-order fix — R/B swizzle in the shader.** `SHADER` fragment (line 166-207), comment at lines 200-205:
> "The CPU display pack (OutputFormat::PackedRgb) stores little-endian BGRA words - bytes B,G,R,A - while the AHB image format is R8G8B8A8_UNORM - bytes R,G,B,A - so those frames arrive R/B-swapped and are swapped back here."

Line 206: `let rgb = select(vec3<f32>(c.r, c.g, c.b), vec3<f32>(c.b, c.g, c.r), dims.swizzle == 1u);`

**Rotation.** `source_uv()` (line 141) applies rotate modes 1-5 (transpose/flip permutations) in the shader.

**Multi-buffer pacing.** `SurfaceConfiguration { desired_maximum_frame_latency: 2, present_mode: capabilities.present_modes[0], ... }` (lines 346-347). `vkQueuePresentKHR` (line 722) can block forever; containment is the dedicated presenter thread + `IN_FLIGHT` token (isolation doc, 20261219-presenter-device-isolation.md).

**Debug readback.** `COPY_SRC` usage (line 337-339), `dump_source()` (line 1546), `write_surface_capture()` (line 1621) — read back the presented pixels to `/sdcard/download/capture_surface.bin` (`SSPC` format, line 1649).

### What Path B (ASurfaceControl) can and cannot do

Path B (`ahb_display.rs`): `ASurfaceTransaction_setBuffer(txn, control, ahb, -1)` then `ASurfaceTransaction_apply(txn)` (lines 344-373) hands the AHB handle to SurfaceFlinger, which latches it on the next VSYNC — no CPU blit, no swapchain, no Vulkan device, no import. `hide()` (line 274) attaches a null buffer to clear the layer; `show()` (line 297) re-enables. `probe()` (line 395) checks all 6 `ASurfaceControl_*` entry points at startup.

| Capability | Path A (wgpu) | Path B (ASurfaceControl) | Assessment |
|---|---|---|---|
| Zero-copy AHB → screen | Yes (import as VkImage, shader-copy into swapchain) | Yes (ASurfaceTransaction with the AHB handle) | Equivalent. |
| No Vulkan device in the presenter | No — owns its own Vulkan device | Yes — dlsym only | Path B wins; this is the directive. |
| Rotation | Shader `source_uv()` modes 1-5 | SurfaceFlinger layer transform (`ASurfaceTransaction_setMatrix`/buffer transform) — **to confirm on device**; or engine pre-rotates into the AHB | Open question (§2.1). |
| Letterbox / scale to fit window | Shader `layout()` (center + crop; scale fixed 1.0) | SurfaceFlinger layer `setScale`/`setPosition`/`setMatrix`, or engine renders at window size into the AHB | Open question; scale is not actually used by Path A today (always 1.0). |
| R/B channel-order fix | Shader swizzle (line 206) | None — SurfaceFlinger reads the AHB format as-is; engine must write the correct channel order into the AHB | Real gap: engine writes RGBA (or BGRA-into-R8G8B8A8 consistently); the swapchain's swizzle exists because the CPU pack emits BGRA into R8G8B8A8 memory. Move channel-order correctness to the engine pack. |
| Multi-buffer pacing | `desired_maximum_frame_latency: 2`, explicit acquire/present | Implicit VSYNC pacing via `ASurfaceTransaction_apply`; one buffer latched at a time | Lower latency is better for camera preview; explicit 2-buffer latency is not obviously desirable. |
| Presented-pixel readback (debug) | `COPY_SRC` + texture→buffer copy (lines 1546, 1621) | None — SurfaceFlinger does not expose readback | Debug-only gap; acceptable loss (debug capture can target the AHB mapping instead, as `dump_source` already dumps the AHB image at line 1546). |
| Presenter-thread isolation from a wedged present | Dedicated `isp-present` thread; `vkQueuePresentKHR` blocked there (isolation doc) | Synchronous `present_ahb_raw()` on the app thread; no presenter thread, no `vkQueuePresentKHR` to wedge | Path B removes the audit defect #1 UAF class entirely (no presenter thread, no swapchain). |

### Verdict

**Delete Path A (the wgpu swapchain presenter) from the core present layer.** Path B (ASurfaceControl direct AHB) becomes the single present path, hosted in cam-engine-common. Rationale:

1. The directive is explicit: "present layer handle ahb and no need for vulkan at all." Path A's entire reason to exist (its own Vulkan device, swapchain, AHB→VkImage import) is exactly what must leave the core.
2. Path A's unique contributions are almost all *geometry/channel-order* concerns that correctly belong to the **engine writing the AHB** (channel order) and/or **SurfaceFlinger layer transforms** (rotation/letterbox), not to a separate GPU presenter. The one genuinely-unique item — explicit multi-buffer pacing — is anti-desirable for a live camera preview (you want the latest frame, low latency, VSYNC-paced).
3. Path B already exists, is complete, tested (`ahb_display.rs` unit tests), and is wired into `app/activity.rs` (`probe()`) and `app/preview.rs` (`ahb_display`). Deleting Path A removes ~1,840 lines of wgpu code plus `wgpu_ahb`'s presenter-side import and `create_device_with_ahb`, and the `ash`/`wgpu` dependencies from `anw/Cargo.toml`.
4. The fallback for devices without `ASurfaceControl` is the **CPU blit** (`presentation.rs`, `WindowTarget`) — pure host, no Vulkan — not a second GPU path.

**Alternative (not recommended):** keep Path A optional behind `burn-wgpu` in anw only. This preserves the R/B swizzle/rotation/readback for devices lacking ASurfaceControl but keeps ~7,300 symbols in the core, contradicting the directive. Revisit only if device testing shows Path B cannot cover rotation/letterbox on a shipping device.

> Note on the gpu-output branch: `agent-burn-gpu-output` (@`15dceda7` on origin) owns the presenter files and must pass its device gate and land before any cut (ROADMAP: "any cut depends on the gpu-output device gate landing"). See §4.

---

## 3. TARGET SHAPE — AHB-centric present API for cam-engine-common

### Design principle

cam-engine-common's leaf rule (lib.rs:11-13): "It must stay always-on and import nothing feature-gated: engine-specific code (AHB paths, session pools, `ExternalBuffer` wrappers, controller-feed adapters) stays in the engine crates." The present layer therefore:

- **Stays Vulkan-free:** no `wgpu`, `ash`, `naga`; only `libc` (dlopen/dlsym), `ndk_sys` (optional, for `AHardwareBuffer` type — currently `*mut c_void` suffices), `cam_types`.
- **Serves Vulkan engines too:** cam-vulkan/cam-burn/MNN/CPU each write a frame into an `AHardwareBuffer` on their own device/host, then hand the **AHB handle** to cam-engine-common's present API. The present layer never touches a Vulkan device, never imports an AHB as `VkImage`, never creates a swapchain. This matches the isolation doc's conclusion (20261219-presenter-device-isolation.md:52-64): cross-`.so` `as_hal::<Vulkan>()`/`TypeId` matching cannot work, so the AHB is the shared-memory crossing point and each side imports on its own device — the present side imports nothing at all, it just passes the handle to SurfaceFlinger.

### Dependency direction

```
cam-types ◄── cam-engine-common  [NEW: src/present.rs — AHB present + ASurfaceControl dlsym;
                                   optional: src/cpu_present.rs — ANativeWindow_lock CPU blit]
                        ▲
                        │  engines write into an AHB (their own Vulkan/host concern),
                        │  then hand the AHB handle to cam-engine-common present API
 cam-vulkan / cam-burn / cam-mnn / cam-cpu  (each dlopen'd, owns its device)
                        │
 anw: window lifecycle (NativeWindow), feature gate, choose Path B vs CPU fallback
```

### Public API sketch (cam-engine-common, new `src/present.rs`)

```rust
//! AHB-centric presentation: hand an `AHardwareBuffer` to SurfaceFlinger
//! via `ASurfaceTransaction`. Vulkan-free by construction — the present
//! layer never owns a Vulkan device, never imports an AHB as a VkImage,
//! and never touches a swapchain. cam-vulkan / cam-burn / cam-mnn / cam-cpu
//! each write a frame into an `AHardwareBuffer` on their own side and hand
//! the handle here; SurfaceFlinger consumes it on the next VSYNC.

use std::os::raw::{c_int, c_void};

/// Opaque handle to one present layer bound to a single `ANativeWindow`.
///
/// The layer lives for the window lifetime; `hide()`/`show()` detach and
/// re-attach its buffer so exactly one presenter owns the window at a time.
pub struct AhbLayer;

/// Release callback reported by the compositor when the buffer is reusable.
/// Matches `ASurfaceTransaction_OnBufferRelease`: `release_fence_fd >= 0`
/// means the buffer is not yet released and the recipient owns the fd;
/// `-1` means already released.
pub type ReleaseCb = extern "C" fn(*mut c_void, release_fence_fd: c_int);

/// Probe whether this device exports every Path B entry point
/// (`ASurfaceControl_createFromWindow`, `ASurfaceTransaction_create`,
/// `ASurfaceTransaction_setBuffer`, `ASurfaceTransaction_apply`, ...).
///
/// Called once at app startup (currently `anw/src/app/activity.rs:87`).
/// Returns a message naming every absent symbol on failure.
pub fn probe() -> Result<(), String>;

/// Whether the last `probe()` found a usable Path B presenter.
pub fn available() -> bool;

/// Create a present layer bound to `window` (an `ANativeWindow*`).
///
/// Resolves the `ASurfaceControl_*`/`ASurfaceTransaction_*` entry points by
/// `dlsym` from `libnativewindow.so`/`libandroid.so` at runtime, so the
/// crate links cleanly on any NDK version shipping `libnativewindow.so`.
///
/// # Safety
/// `window` must be a valid `ANativeWindow*` pointer.
pub unsafe fn create_layer(window: *mut c_void) -> Result<AhbLayer, String>;

/// Present `ahb` on the layer.
///
/// `ahb` is the producer-owned `AHardwareBuffer*` (R8G8B8A8 image at
/// `width`×`height`) whose pixels are already valid — the engine flushed
/// it (`AHardwareBuffer_unlock`, or GPU completion waited) before this call.
/// `release`, when supplied, is forwarded to `ASurfaceTransaction_setBufferWithRelease`
/// (API 36+) so the compositor reports when the buffer is reusable; on older
/// devices the callback is invoked immediately with fence `-1`.
///
/// Returns a bytes-touched hint (`width * height * 4`) for bookkeeping.
///
/// # Safety
/// `ahb` must remain valid until SurfaceFlinger releases it; `release`'s
/// context/callback must outlive the present call.
pub unsafe fn present(
    layer: &mut AhbLayer,
    ahb: *mut c_void,
    width: u32,
    height: u32,
    release: Option<(*mut c_void, ReleaseCb)>,
) -> Result<usize, String>;

/// Detach the layer's buffer and drop further presents until `show()`.
/// Used once the swapchain (or another presenter) owns the window.
pub fn hide(&mut self) -> Result<(), String>;

/// Re-enable the layer; the next `present()` attaches a buffer again.
/// Used when the other presenter path retires.
pub fn show(&mut self);
```

And the CPU fallback (moved from `anw/src/presentation.rs`, optional second module `src/cpu_present.rs` in cam-engine-common, or kept in anw as the fallback):

```rust
//! CPU present fallback: `ANativeWindow_lock` + nearest-neighbour blit
//! with aspect-preserving letterbox. Vulkan-free host code; used when the
//! device lacks `ASurfaceControl`.

pub struct WindowTarget<'a> { /* wraps &NativeWindow */ }

impl<'a> WindowTarget<'a> {
    pub fn new(window: &'a NativeWindow, width: i32, height: i32) -> Result<Self, String>;
    /// Blit BGRA `src` (`src_w`×`src_h`) into the window, letterboxed.
    pub fn present(&self, src: &[u8], src_w: u32, src_h: u32) -> Result<usize, String>;
    /// Blit planar RGB f32 into the window.
    pub fn present_planar_rgb(&self, src: &[f32], src_w: u32, src_h: u32) -> Result<usize, String>;
}
```

### What anw keeps (after the cut)

| Item | Disposition |
|---|---|
| `app/activity.rs` — window lifecycle (`NativeWindow`, `set_native_window`, `TerminateWindow`→`release_native_window`) | **kept** (app owns the window) |
| `app/activity.rs` — `ahb_display::probe()`, choose Path B vs CPU fallback | **kept**, now calls cam-engine-common `probe()`/`create_layer()` |
| `app/preview.rs` — present-path selection, `ahb_sink_allowed`, repaint, black-screen trap | **kept**, calls cam-engine-common `present()`/`hide()`/`show()` |
| `app/preview.rs` `ahb_display: Option<AhbDisplay>` | becomes `Option<cam_engine_common::present::AhbLayer>` (or CPU fallback) |
| `presentation.rs` (`WindowTarget` CPU blit) | **move to cam-engine-common** as `cpu_present.rs` (Vulkan-free host code) OR keep in anw as the fallback — either satisfies the directive |
| `present.rs` glue (`present_frame`, `present_source`, `repaint_allowed`) | **move to cam-engine-common**; `window_owned_by_surface()`'s `owns_window()` arm is removed (Path A gone) |
| `crashlog.rs`, `debug_capture.rs` (`arm`/`reset`/`freeze_armed` ungated parts) | **kept** in anw (app-support, see §5 follow-up) |
| `wgpu_present.rs`, `wgpu_ahb.rs` (presenter side), `wgpu_pack.rs`, `wgpu_input.rs` | **deleted from the core** (§4); `wgpu_pack`/`wgpu_input` only if the GPU-output engine does not take them over |
| `ash`/`wgpu` in `anw/Cargo.toml`, `burn-wgpu` feature gate on present code | **removed** |

### What changes for Vulkan-based engines (cam-vulkan / cam-burn)

Today the presenter imports the engine's AHB as a `VkImage` on *its own* device (`wgpu_present::import()` → `wgpu_ahb::import_ahb_texture`). After the cut:
- cam-vulkan / cam-burn write the display frame into the output AHB on **their own** device/host (already the direction of `agent-burn-gpu-output`: engine-side GPU output window, `AhbBinding` extent).
- The engine hands the `AHardwareBuffer*` handle through `ProcessParams`/`Done.ahb` to the preview.
- The preview calls cam-engine-common `present(layer, ahb, w, h, release)` — SurfaceFlinger displays it; no Vulkan involved on the present side.

This is exactly the isolation-doc model: "the output must go through the AHB as the shared-memory crossing point; the import itself is per-presenter-device" — except now the presenter side does not import at all.

---

## 4. CUT SEQUENCE — commits, gates per step, risks

### Prerequisite (blocks everything)

**P0.** `agent-burn-gpu-output` (@`15dceda7` on origin) passes its user-owned device gate and lands. ROADMAP (docs/overview/ROADMAP.md:3286): "any cut depends on the gpu-output device gate landing (it edits the presenter files)." Until P0 lands, `wgpu_present.rs`/presenter files are owned by that branch; do not touch them.

### Commit sequence (each is a separate, atomic, testable change)

**C1 — cam-engine-common: add the AHB present API (`src/present.rs`).**
- Move/adapt `anw/src/ahb_display.rs` into cam-engine-common as `src/present.rs` (Path B: `SurfaceControlLoader`, `AhbLayer`, `probe`, `available`, `create_layer`, `present`, `hide`, `show`). Keep the existing unit tests.
- No `wgpu`/`ash`/`naga`; only `libc` + `cam_types`.
- Gate: `cargo fmt --all -- --check`; `cargo clippy -p cam-engine-common --lib -- -D warnings`; `cargo test -p cam-engine-common --lib --no-fail-fast` (hermetic — no device, no GPU).
- anw is not yet changed; both copies coexist.

**C2 — anw: switch preview/activity to cam-engine-common present.**
- `app/activity.rs`: call `cam_engine_common::present::{probe, create_layer}` instead of `ahb_display::{probe, AhbDisplay::new}`; remove the `burn-wgpu` gate around `on_window_terminated`'s swapchain teardown (replaced by cam-engine-common layer teardown or no-op).
- `app/preview.rs`: `ahb_display: Option<AhbLayer>`; `present()`/`hide()`/`show()` from cam-engine-common; `window_owned_by_surface()` no longer calls `wgpu_present::owns_window()`.
- `present.rs`: remove the `burn-wgpu` arm of `window_owned_by_surface()`.
- Gate: `cargo clippy -p softisp-anw --lib --no-default-features -- -D warnings` (proves the Vulkan-free path compiles); `cargo fmt --all -- --check`. Do **not** run `--all-features` yet (wgpu still present but unused → dead-code warnings may fail `-D warnings`; handle with `#[allow(dead_code)]` temporarily or remove wgpu modules in C3).

**C3 — anw: delete the wgpu presenter stack.**
- Delete `wgpu_present.rs`, `wgpu_ahb.rs` (presenter-side `import_ahb_texture` + `create_device_with_ahb`; `import_ahb_buffer` already dead — delete too, #17).
- Remove `wgpu`/`ash` from `anw/Cargo.toml`; remove the `burn-wgpu` feature's present gating (keep `burn-wgpu` only if some other consumer needs it — after C3 there is none).
- Remove `debug_capture.rs` burn-wgpu-gated constants/helpers (`DISPLAY_PATH`, `SURFACE_PATH`, `take()`, `release_present()`, `claim_present()` — consumed only by `wgpu_present`); keep `arm()`/`reset()`/`freeze_armed()`.
- Gate: `cargo clippy -p softisp-anw --lib --no-default-features -- -D warnings`; `cargo test -p softisp-anw --lib --no-fail-fast --no-default-features`; `cargo fmt --all -- --check`.

**C4 — engine-side GPU output (follows P0; not part of this study's code).**
- cam-burn/cam-vulkan write the display frame into the output AHB on their own device (`agent-burn-gpu-output` scope); anw hands the AHB handle to cam-engine-common `present()`. No wgpu in the core.
- Gate: cam-burn/cam-vulkan clippy + lib tests; anw `--no-default-features` still green.

### Risks

| Risk | Mitigation |
|---|---|
| **gpu-output branch owns presenter files** — C1-C3 must wait for P0; rebasing onto a moved `origin/master` may conflict in `anw/src/{wgpu_present,worker,preview,activity}.rs`. | Sequence strictly after P0 lands; rebase the present branch onto the new `origin/master` before C2/C3. |
| **R/B channel order** — Path A swizzled BGRA→RGBA in the shader; Path B displays the AHB as-is. The engine pack must write the channel order SurfaceFlinger expects (R8G8B8A8), or the CPU fallback swaps. | Verify on device: no red/blue swap on Path B frames; adjust the engine pack or add the swap to the CPU blit. |
| **Rotation / letterbox** — Path A did these in the shader; Path B relies on SurfaceFlinger layer transforms or engine pre-rotation. `ASurfaceTransaction_setMatrix`/`setScale`/`setPosition` availability must be confirmed per device. | Evidence item (§2): confirm SurfaceFlinger honors layer transform on the target device; if not, engine pre-rotates/renders at window size into the AHB (the `layout()` scale is fixed 1.0 today, so scaling was never actually provided by Path A). |
| **Audit defects #6/#7 (hide/show error paths, 2 s heuristic)** move with `AhbLayer` into cam-engine-common; must preserve "failed hide does not present while swapchain owns window" and "re-show only after retirement". | Port the `ahb_sink_allowed` gating (preview.rs:15-17) and hide/show semantics unchanged into the cam-engine-common wrapper; the unit tests in `ahb_display.rs` carry over. |
| **Defect #1 (presenter-thread UAF)** disappears with Path A (no presenter thread, no swapchain) — a benefit, not a risk. | None needed. |
| **`import_ahb_buffer` dead code** — deleting it (#17) removes a future GPU-output hook; the engine-side GPU path (cam-vulkan/cam-burn) imports on its own device instead. | Documented in C3; the isolation doc confirms cross-`.so` import cannot work anyway. |

---

## 5. FOLLOW-UPS

1. **Device-test Path B** on the shipping device: confirm `ASurfaceControl_*` entry points exist (`probe()`), no R/B swap, rotation/letterbox acceptable via SurfaceFlinger layer transform or engine pre-rotation, VSYNC pacing sufficient for a live preview.
2. **Confirm SurfaceFlinger layer-transform support** (`ASurfaceTransaction_setMatrix`/`setScale`/`setPosition`) for rotation/letterbox; if absent, move geometry into the engine pack (cam-burn/cam-vulkan) so the AHB already contains the final geometry.
3. **Move app-support odds** (crashlog, startup, black_screen_trap, capabilities) into a standalone app-support crate — secondary ROADMAP candidate ("app-support odds → an app-support crate").
4. **cam-isp static rlib + rectifier feature inventory** — what the core actually calls vs what engines duplicate (ROADMAP: "the cam-isp static rlib + rectifier feature in the core needs its own inventory").
5. **Update docs referencing the surface path:** `docs/build/PRESENT_TRIALS.md`, `docs/isp/20261220-ahb-display-image.md`, `scripts/screen_vs_dump.py` (`capture_surface.bin` SSPC format) — they describe Path A; either repoint to Path B or mark historical.
6. **ROADMAP sync:** mark the `QUEUED STUDY` entry done and add the follow-ups above (parent-owned; not edited in this session per constraints).
7. **Consider whether `wgpu_pack`/`wgpu_input` (engine-side GPU compute)** should move into cam-burn/cam-vulkan with `agent-burn-gpu-output` rather than live in anw — keeps anw free of GPU code entirely.

---

## Delivered

- **Doc:** `docs/architecture/20261222-ahb-present-layer.md` (this file).
- **Commit:** `docs(architecture): AHB-centric present layer design` (one markdown doc; no code touched).

### Report-back summary

- **Inventory headline:** ≈7,300 of 30,207 static symbols in `libsoftisp.so` are the wgpu/naga/ash presenter GPU stack, concentrated in `anw/src/wgpu_present.rs` (Path A swapchain), `wgpu_ahb.rs` (AHB→Vulkan import), `wgpu_pack.rs`, `wgpu_input.rs`, with the only AHB-only present code being `ahb_display.rs` (Path B) + `presentation.rs` (CPU blit) + `present.rs` glue.
- **Path A vs B verdict:** **Delete Path A (wgpu swapchain)** from the core; Path B (ASurfaceControl direct AHB) becomes the single present path in cam-engine-common; CPU blit (`presentation.rs`) is the fallback for devices without `ASurfaceControl`. Path A's unique contributions (R/B swizzle, rotation/letterbox shader, multi-buffer pacing, presented-pixel readback) are better owned by the engine (channel order/geometry) and SurfaceFlinger (layer transforms) or are debug-only.
- **Recommended first PR:** **C1** — cam-engine-common `src/present.rs` carrying Path B (moved from `anw/src/ahb_display.rs`), Vulkan-free, gated by fmt + cam-engine-common clippy `-D warnings` + lib tests. Depends on P0 (`agent-burn-gpu-output` device gate + landing) before C2/C3 touch the presenter files.
