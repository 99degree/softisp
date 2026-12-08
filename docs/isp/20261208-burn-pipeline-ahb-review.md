# Review: Burn pipeline path and AHB zero-copy (2026-12-08)

Scope: `cam-rust/cam-burn/src/{pipeline,engine}.rs`, `anw/src/ahb_input.rs`,
`anw/src/ahb_output.rs`, and the AHB wiring in `anw/src/pipeline_runner.rs`.

Severity: **H** = correctness/memory-safety, **M** = behaviour or resource
risk, **L** = cleanup.

## Burn pipeline path

- **H1 · Fixed-size constants baked into the models.** The committed models
  were generated from profiles built at 64×64. `cubek`/Burn modules carry
  concrete pool kernels (`AvgPool2dConfig::new([11, 8])` for FUSED zone stats)
  and the stats reductions are shaped by that geometry. At 1600×1200 the zone
  pool therefore produces a different grid than MNN's 6×8. The RGB path is
  resolution-generic, but statistics are not. Fix by making the stats blocks
  emit resolution-independent reductions (e.g. a Resize to the fixed grid)
  and regenerating the models, or generate per-resolution models.
- **M1 · Canonical chains rebuilt per engine.** `BurnPipeline::new` still calls
  `canonical_blocks(kind)` after detection (chain ids are now cached), so each
  of the two engines re-composes and logs a full profile. Cache the canonical
  blocks (or at least the `Inputs` template) next to the ids.
- **M2 · Neural outputs are degenerate.** The rectifier's CCM rows sum to
  ≈ -0.6/-0.1/-0.3 and barely move across metadata layouts (training layout,
  current layout, zeros). The engine rejects the CCM and keeps the controller,
  but the model is still executed every frame for tone/zoom. Consider skipping
  the model until it is retrained, or gate it behind a switch.
- **L1 · `ldci_strength` mapping.** `RuntimeContext::ldci_strength` is set from
  `isp_params.sharpen.radius.max(0.1)`, which conflates sharpening radius with
  LDCI strength. It is unused on the FUSED chain, but the mapping is
  misleading.

## AHB zero-copy

### Input staging (`ahb_input.rs`)

- **H2 · `unsafe impl Sync` is unsound.** `stage(&self)` writes through the raw
  mapping with no synchronization, so sharing `&AhbInputSlot` across threads
  would be a data race. `Send` is required (the slot moves to a worker);
  `Sync` is not, unless a sharing requirement exists elsewhere. Same question
  applies to `AhbOutputSlot` (`begin_worker_window(&self)` mutates the map).
- **M3 · Long-lived CPU lock.** The slot is `AHardwareBuffer_lock`ed in `new()`
  and only unlocked in `Drop`. For a GPU import (MNN) the lock is held while
  the GPU accesses the buffer, and gralloc producers may block on it. Verify
  the driver contract, or lock per stage and unlock after the copy.
- **M4 · No cache maintenance per frame.** `stage()` copies into a persistent
  mapping without unlock/relock or a fence. CPU readers see the data; GPU
  consumers (MNN zero-copy import) may see stale memory on non-coherent
  gralloc. The MNN input path is opt-in and currently off by default, so this
  is latent, not observed.
- **M5 · Capacity depends on a compile-time feature, not the runtime engine.**
  With `direct_vulkan` enabled, `slot_capacity_bytes` allocates 2 bytes/pixel;
  the MNN branch documents 4 bytes/element plus margin. A build that enables
  both and runs MNN gets the smaller buffer. Size from the largest consumer or
  pass the requirement in.

### Output slot (`ahb_output.rs`)

- **M6 · Oversized allocation.** `slot_capacity_bytes` = `W*H*4*16` rounded to
  a power of two: 128 MiB per worker at 1600×1200, while `display_bytes` is
  7.3 MiB. Two workers reserve ~256 MiB of AHB for a 15 MiB need. The 16×
  margin predates the BGRA-only display; `W*H*4` plus a small margin would do.
- **H3 · CPU writes are handed to the compositor without a fence.** In Path B
  (`ASurfaceTransaction_setBuffer`) the AHB goes to SurfaceFlinger. MNN's GPU
  writes are ordered by the GPU fence; Burn writes on the CPU and never
  unlocks/flushes the mapping before the handoff. The CPU-blit presenter is
  fine (it re-locks), but Path B can read stale pixels. Signal a fence or
  unlock/relock after the Burn write.
- **M7 · No fence tokens.** `AhbBinding` carries `AhbFenceTokens::new(-1, -1,
  generation)` for both slots; the acquire/release fences are never wired.
  Acceptable for CPU-only paths today, but it is the same gap as H3 for GPU
  consumers.

### Wiring (`pipeline_runner.rs`)

- **M8 · Burn now takes AHB slots but is still CPU-bound.** `uses_ahb`
  includes Burn, the output uses the CPU window, and Burn reads the pooled
  staging AHB. On this device output AHB is already forced to host mode
  (missing `ASurfaceControl_*`), so the practical gain is one copy on input
  only. True zero-copy for Burn needs the Vulkan backend plus the fence work
  above.
- **L2 · Naming.** Timing and log fields still say `mnn_*`
  (`t_mnn_inference_ns`, `mnn_prepare`); they now carry any engine's phases.

## Critical path

From the last device run (exclusive phases once `a448a92f` is deployed):

| phase | cost | note |
|---|---|---|
| camera capture wait | ~0.5–0.7 s | blocks each worker |
| staging | ~20–30 ms | one copy when AHB input is off |
| Burn inference (CPU) | ~0.5–1.3 s | dominant |
| present | ~20–60 ms | |

The CPU graph is the bottleneck by 1–2 orders of magnitude. The Burn Vulkan
backend (`burn_vulkan` feature) compiles on this target; it is the only path to
real-time. If it does not run on the Adreno driver, cap the RAW16 capture size
(a quarter of the pixels at half resolution) since the window blit already
upscales.
