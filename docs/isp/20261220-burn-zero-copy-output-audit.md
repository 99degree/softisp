# 2026-12-20 — Burn zero-copy output: feasibility audit

## Verdict

FEASIBLE. The import and the GPU write must happen inside `libcam_burn`,
where `wgpu`/`wgpu-hal`/`ash` are one crate instance (the `.so` TypeId
boundary only breaks `as_hal` from `libsoftisp.so`). Two device gates remain:
(a) the Adreno ICD accepts the display AHB as an external `VkImage` on the
inference device, and (b) the presenter can sample what the engine wrote
without a layout transition discarding it.

## Where the display tensor reaches the CPU today

- `pipeline/exec.rs:842` `decode()` from `run()` (`:440`); output slice from
  `params.output_buffer` (`:852-860`); the staging branch (`:865-872`) is not
  taken on the surface path because `output_buffer` is set.
- `decode_rgb` → `pipeline/decode.rs:85` `pack_display_words(tensor).into_data()`
  (blocking GPU→host copy), optional CPU rotation (`:89-92`), copy into the AHB
  window (`:99-107`).
- `exec.rs:940-960` returns `ExternalBuffer`; `engine.rs:888-898` sets
  `external_data`; worker reads it as `ahb_host_written`
  (`anw/src/pipeline_runner/worker.rs:1250`, `:1310`).
- The window is opened by `begin_worker_window` (`worker.rs:1063-1069`,
  `ahb_output.rs:542-549`) and unlocked before handoff
  (`worker.rs:1349-1367` → `ahb_output.rs:267-279`).

Replacement: in `decode()`, when the output is an AHB image with no
`output_buffer`, import the AHB as `VkImage` on the Burn device and run one
render pass (fragment reads the display tensor as a read-only storage buffer,
writes `vec4(r,g,b,1)`). Writing RGBA natively also removes the presenter's R/B
swizzle TODO.

## Handles inside libcam_burn

- `WgpuSetup` (`vendor/cubecl-wgpu/src/runtime.rs:395-406`), stored at
  `cam-burn/src/engine.rs:245-246`, accessors `:264-267`, `:300-302`, raw
  pointers in `gpu_handles()` (`:1094-1102`).
- `wgpu_output::wgpu_tensor_buffer` (`wgpu_output.rs:40-47`) →
  `WgpuResource` (`:22-37`, `vendor/cubecl-wgpu/src/compute/storage.rs:41-56`);
  cubecl buffers have `STORAGE | COPY_SRC | COPY_DST | INDIRECT`.
- `device.as_hal::<Vulkan>()` IS usable there: `burn_wgpu` re-exports the one
  wgpu instance, wgpu re-exports wgpu-hal as `hal`, so the TypeIds match.
- The AHB extension is already enabled on the inference device
  (`vendor/cubecl-wgpu/src/backend/vulkan/features.rs:92-104`,
  `backend/wgsl.rs:78-175`; `cam-burn/src/engine.rs:357-360`).
- Gaps: cam-burn needs `ash = "0.38"` (same crate wgpu-hal uses; NOT
  `tracel-ash`); `vk::AHardwareBuffer` is `c_void`, so `AhbBinding.ptr`
  casts straight in; no `ndk-sys` needed.

## Contract change

`AhbBinding` (`cam-types/src/lib.rs:425-439`) carries only ptr/len/fence
tokens; `output_ahb` (`cam-isp/src/engine.rs:226-238`) has no extent.
The engine needs the image extent (a transposed frame is indistinguishable
from `len` alone). Minimal: add `width`/`height` (+ optional format tag) to
`AhbBinding` with `Default` 0 and a builder, filled by
`AhbOutputSlot::buffers()` (`ahb_output.rs:513-520`), so existing
constructors keep compiling. Semantics: `output_ahb` with no
`output_buffer` means the AHB is unlocked and owned by the engine until the
slot handoff (the current doc says the caller keeps it locked).

Latent bug noted: the CPU-window path writes tightly packed rows
(`decode.rs:99-107`) although the AHB mapping has its own stride
(`desc.stride` is never read for the output slot). The `VkImage` path is
immune.

## Synchronization

Today: busy flag + condvar (`ahb_output.rs:196-198`, `:563-572`, `:585-623`),
unlock-before-handoff (`:267-279`), presenter bounded copy wait
(`wgpu_present.rs:620-635`, `:1360-1375`) → lease release (`:636`,
`:1382-1407`) → present (`:641-647`), Path B release callback
(`ahb_output.rs:325-351`). `AhbFenceTokens` are placeholders (-1); no Vulkan
semaphore crosses devices.

If the engine writes on its GPU:
1. Engine submits and blocks with `device.poll(Wait)` before returning
   (precedent `wgpu_pack.rs:126-129`) — the existing busy-flag handoff then
   needs no new fence contract, and it is not a regression (the current path
   already blocks on `into_data()`).
2. Worker opens no CPU window (`begin_gpu_window`) and passes no
   `output_buffer`.
3. CPU consumers afterwards must re-lock (`begin_cpu_read`,
   `ahb_output.rs:253-259`; used at `preview.rs:556`).
4. `surface_handoff` must accept a GPU-written AHB
   (`worker.rs:1292-1296`).

Layout hazard: the presenter wraps the AHB with `initial_state =
UNINITIALIZED` (`wgpu_ahb.rs:465-484`), i.e. `oldLayout = UNDEFINED`, which may
discard the engine's writes on a tiler. The engine should leave a known layout
and the presenter should wrap with the matching `initial_state`.

## Ranked steps

| # | Step | Risk |
|---|------|------|
| 1 | Extent contract in cam-types/cam-isp, filled by `AhbOutputSlot::buffers()` | Low |
| 2 | `ash` dep + `cam-burn/src/ahb_image.rs` (VkImage over the AHB, dedicated import, `texture_from_raw`, cached) | **Device gate** |
| 3 | Pack-into-image render pass in `decode()` + `WgpuSetup` plumbing into `BurnPipeline` (`engine.rs:995-1002`, `pipeline/mod.rs:90-115`) | Medium |
| 4 | Worker plumbing (GPU window, no output_buffer, relax `surface_handoff`, keep slot busy until presenter releases) | Medium |
| 5 | Presenter import with matching `initial_state`; verify via `dump_source` + `scripts/screen_vs_dump.py` | **Device gate** |
| 6 | Rotation ownership (engine shader or pass `display.rotate`) | Low |
| 7 | Optional: export the submission sync fd into `AhbFenceTokens.release` (needs the semaphore extension) | High |

Device tests: (a) VkImage import + render pass over the AHB on the inference
device; (b) presenter samples the engine's pixels correctly (no swizzle);
(c) no tearing under load; (d) CPU-blit and Path B fallbacks after a GPU
write; (e) frame rate vs the CPU-window path.
