# DirectVulkan display extent and output-AHB lease

Date: 2026-12-22
Branch: `agent-dv-downscale` (worktree `~/worktree/dv-downscale`)
Status: implemented, waiting for the device gate

## Symptom (device run 07:18)

DirectVulkan selected, profile FUSED, capture 2592x1940, orientation 270
(`rotate_mode = 3`). The input regulation ladder worked (the moving frame was
visible), but the output was wrong: only the upper-left portion of the image
was shown. The worker's stats lines from both workers said `last 2592x1940`,
and the run ended with:

```
FATAL [panic] output AHB slot leased twice
```

right after `Pause` / `TerminateWindow` (36.8 s).

## Evidence

* The chain log is `rotate: mode 3 (1296x970 -> 970x1296)`: demosaic turns the
  2592x1940 Bayer frame into a 1296x970 RGB tail, and the orientation stage
  swaps it to 970x1296.
* There is **no** `post-CCM downscale:` line (`anw/src/app/preview.rs` logs it
  whenever `profile.post_ccm_downscale != (0, 0)`), and the chain listing has no
  downscale block. At 1296x970 the tail already fits `TAIL_MAX_EDGE = 1920`, so
  the pipeline requested no tail downscale for any engine, Burn included. The
  DV plan's `downscale: false` is therefore correct - the mismatch is not a
  missing downscale stage.
* The DV plan logged `display: true, rotate: true, downscale: false`.
* `DirectVulkanEngine::process` returned an `IspFrame` at
  `ProcessParams::target_width/height`, which the app fills with the capture
  extent, so the worker latched `output extent 2592x1940 (capture 2592x1940)`
  and allocated the output AHB at 2592x1940.

## Root cause 1 - the shader was told to write the capture geometry

The fused shader folds the whole tail into one dispatch: `isp_color` maps an
output pixel onto the Bayer frame with a `max(in/out, 2)`-wide, Bayer-aligned
window (`isp_image_in.comp`). Declaring the chain's RGB extent makes that
window exactly one 2x2 CFA cell (demosaic 1:1); a smaller extent widens it
(demosaic + downscale together). `isp_src_color` applies the orientation
permutation around that geometry, and its own comment states the contract:
"the caller must declare the rotated output geometry in
`ProcessParams::target_width/height` (`RotateBlock::out_dims`)".

The caller did not: it declared the capture extent. At out == in the rotate
mapping reads the wrong range (for mode 3 it swaps by the capture height, and
most of the frame clamps at the input edge), which is the upper-left crop that
was observed. The engine then reported the same capture extent back, so the
AHB slot and the presenter agreed with each other but not with the pixels.

### Fix

The chain is the authority on its own geometry, so the plan now reads it from
the chain instead of trusting the caller's target:

* `DisplayBlock::declared_extents()` reports its concrete `(in_h, in_w)` input
  and output extents. It is the last geometry stage, built with the post-tail,
  post-rotate display size (`profile/chain/display.rs`).
* `DirectVulkanPlan::display_extent` records the extent declared by the
  geometry stages (`RotateBlock` and `DisplayBlock` only - the statistics
  branches appended by `build_aux_blocks` also declare extents, but for their
  reduced tensors).
* `DirectVulkanPlan::output_extent()` is the extent the engine writes:
  `display_extent`, or `None` for a crop chain (the crop rectangle is a caller
  contract) and for a hand-built chain without a display stage.
* `DirectVulkanPlan::params` fills `DvIspParams::out_width/out_height` from it
  (falling back to `ProcessParams::target_*`), and
  `DirectVulkanEngine::process` returns the `IspFrame` at the same extent.
* `AhbEngine::output_extent(input)` (new, default `None`) lets the worker size
  the output AHB from the engine's display geometry *before* the first finished
  frame and after a capture change; `output_slot_extent` now prefers it over
  the capture extent.
* `DirectVulkanEngine::process` refuses a frame whose output-AHB allocation
  extent differs from the written extent when the chain declares one, and the
  C++ import (`create_ahb_image`) re-checks the allocation's real extent from
  the AHB native handle before creating the `VkImage` - a linear `VkImage`
  narrower than the buffer's rows would shear the picture, and the 07:18 crop
  is exactly that class of silent mismatch.

No downscale stage was added: the shader already resamples through its output
geometry, and the pipeline requested no post-CCM downscale. `post_ccm_downscale`
stays `(0, 0)` here; if a profile requests one, the display extent carries it
(the same `max(in/out, 2)` window then covers demosaic + downscale).

## Root cause 2 - the lease was declared ready after a cancelled wait

`AhbOutputSlot::wait_free(&stop)` returns when the wait is cancelled
(`stop` set by `cancel()` / `TerminateWindow`) **without** freeing the slot,
because the worker is exiting and must not retire the presenter's lease. The
worker's readiness closure then returned `true` unconditionally and called
`mark_busy()`, whose CAS fails while the presenter still owns the slot:

```rust
slot.wait_free(&stop);
true                       // <- the slot may still be busy
...
ahb_lease = Some(slot.mark_busy());   // panics: "output AHB slot leased twice"
```

The device timeline matches: `TerminateWindow` at 36.30 s, the panic at
36.80 s, from a worker that had entered its iteration before `stop` was set
and reached the lease after it.

### Fix

* `AhbOutputSlot::wait_ready(stop, block)` waits (optionally) and then reports
  the lease's **real** state with a final non-blocking check, so a cancelled
  wait or a wedged-presenter deadline never reports ready. The worker uses it:
  `slot.wait_ready(&stop, !presenter_in_flight)`. The lease contract stays
  strict - `mark_busy` is only called on a slot proven free.
* `AhbOutputSlot::drop` now sets `SlotLease::dropped`, which the compositor's
  release callback already reads to close a fence itself instead of storing it
  for a drain that will never run (the documented audit defect #9 - the flag
  existed but was never set).

## Files changed

* `anw/src/ahb_output.rs` - `wait_ready`, `dropped` on slot drop, two tests.
* `anw/src/pipeline_runner/worker.rs` - declared extent in the slot policy,
  `wait_ready` for the lease, test updates.
* `cam-rust/cam-isp/src/blocks/display.rs` - `DisplayBlock::declared_extents`.
* `cam-rust/cam-isp/src/engine.rs` - `AhbEngine::output_extent` (defaulted).
* `cam-rust/cam-vulkan/src/plan.rs` - `display_extent`, `output_extent`,
  params, warp-grid guard, tests.
* `cam-rust/cam-vulkan/src/engine.rs` - frame extent, AHB extent check,
  `output_extent`, plan log.
* `cam-rust/cam-vulkan/direct_vulkan/direct_vulkan.cpp` - `create_ahb_image`
  verifies the allocation extent from the AHB native handle before importing.

## Expected log next run

At engine build (both workers):

```
DirectVulkanEngine ready - ... plan=DirectVulkanStages { ..., downscale: false, stats: true } display_extent=Some((970, 1296))
```

At the first finished frame:

```
worker N: output extent 970x1296 (capture 2592x1940)
```

and the stats lines report `last 970x1296`. The output AHB is 970x1296, the
presented layer is 970x1296, and shutdown no longer panics.

## Assumptions

* No build was run in this worktree (the main agent owns verification). The
  changes are type-reviewed against the existing signatures only.
* `DisplayBlock` carries concrete dims in every profile chain
  (`push_display` always calls `with_concrete_dims`); a chain without them
  falls back to the caller's target.
* The output AHB can be allocated at the display extent (it is smaller than
  the camera frame, and the presenter imports exactly that extent).
* The orientation rotate stage in the shader is correct at the right output
  geometry (verified analytically against `RotateBlock::steps()` for modes
  0-5; it has had no device validation yet - `rotate_mode` was 0 in every
  profile until the app started mapping the sensor orientation).
* Crop chains keep the caller-declared geometry (the shader maps output
  pixels 1:1 onto the input's top-left corner).

## Follow-ups

* Warp grid: the stabilizer grid is per input pixel but the shader indexes it
  per output pixel. At non-1:1 display geometry the host must resample it;
  until then `DV_FLAG_WARP` stays clear (nominal sample) instead of
  mis-indexing the grid. No shipped chain emits a Warp block.
* Capture-change slot sizing now uses the engine's declared extent; a slot
  still held by the presenter at that moment is swapped on a later iteration
  (the frame in between is refused by the AHB extent check).

## Verification

* `cargo fmt --all -- --check` (run: clean).
* Hermetic tests added (main agent runs the build):
  `cargo test -p cam-vulkan --lib` (display extent, rotate, requested tail
  downscale, crop exception, warp-grid guard, params geometry) and
  `cargo test -p softisp-anw --lib` (`output_slot_extent` policy,
  `wait_ready` after a cancelled wait, `dropped` on slot drop).
* Device gate: relaunch the shim APK with DirectVulkan + FUSED, confirm the
  `display_extent=Some((970, 1296))` line, `output extent 970x1296`, an upright
  uncropped preview, and a clean shutdown (no `leased twice` panic).
