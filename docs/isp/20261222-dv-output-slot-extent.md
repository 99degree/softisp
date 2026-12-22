# DV output AHB: gralloc-padded allocation is not an extent mismatch

Date: 2026-12-22
Status: fixed in `agent-dv-slot-extent` (device gate pending)
Related: `docs/isp/20261222-dv-display-extent-and-ahb-lease.md` (`79d3ddaf`)

## Symptom

Device run 2026-12-22 14:26, rev `49740bad`, engine `direct_vulkan`, profile
`FUSED`, capture 2592x1940, orientation 270 (rotate 3). The pipeline builds in
431 ms (DV pipeline cache), then **every frame fails**:

```
ERROR [isp] process failed: pipeline error: output AHB is 1280x1296 but the display writes 970x1296
```

The worker logged `output AHB on (presenter uses CPU blit)`; no frame ever
reached the presenter, so no `output extent` line was latched.

## Root cause

The output slot policy is **correct**: it already follows the engine extent.

* `anw/src/pipeline_runner/worker.rs:157-166` (`output_slot_extent`): with no
  latch, `declared.or(capture)`. `declared` is
  `AhbEngine::output_extent` (`worker.rs:947-950`) and the DV plan returns its
  display geometry (`cam-rust/cam-vulkan/src/plan.rs:570-575`,
  `cam-rust/cam-vulkan/src/engine.rs:396-402`).
* The device log shows `display_extent=Some((970, 1296))` for both engines and
  `crop: false`, so `declared = (970, 1296)` and the slot was requested at
  970x1296. The AHB cannot have been requested at 1280x1296: the latch is only
  set from a *successful* frame (none), and the capture is 2592x1940 (logged
  `captured frame 1 (2592x1940)`), not 1280x1296. The task's initial hypothesis
  ("the slot follows the presenter/surface target width") is therefore not what
  happened - the window is 1080x2264 (`window geometry 1080x2264`), not 1280.

The rejection comes from the C++ extent guard in
`cam-rust/cam-vulkan/direct_vulkan/direct_vulkan.cpp:909-914`
(`create_ahb_image`):

```cpp
if (ahb_layout(ahb, &allocation) && ... &&
    (allocation.width != width || allocation.height != height)) { fail(...); }
```

`ahb_layout` reads the gralloc **allocation** width from the AHB native handle
(`direct_vulkan.cpp:409-423`, `ints[2]`). Gralloc row-aligns the allocation: a
970-wide `R8G8B8A8_UNORM` slot is allocated 1280 pixels per row on the Adreno
642L. So `allocation.width` is 1280 for a legitimate 970-wide image, and the
equality check rejected a padded - but perfectly valid - allocation. Vulkan
explicitly permits an imported image narrower than the AHB
(`VUID-VkImageCreateInfo-pNext-02397`); only a *wider or taller* image would
run past the buffer's rows.

The 1280 is gralloc padding, not the surface: `AHardwareBuffer_describe` gives
the padded row stride, which the slot already stores as `row_stride`
(`anw/src/ahb_output.rs:836-838`), and `AhbOutputSlot::window_bytes`
(`ahb_output.rs:903-908`) already accounts for it.

## Why a second fix was needed

Once the guard admits the padded allocation, the CPU-blit presenter reads the
AHB mapping through `AhbView::bytes()`, a tightly packed `width * height * 4`
slice (`ahb_output.rs:333-345`). Walking a 5120-byte-stride mapping as if it
were 3880-byte rows shears the picture row by row. The presenter already
scales the frame into the surface (`Viewport::fit`,
`anw/src/presentation.rs:133-182`), but the *source* read must use the
allocation stride.

## Fix

* `cam-rust/cam-vulkan/direct_vulkan/direct_vulkan.cpp` - `create_ahb_image`
  now rejects only a display extent that does not fit the allocation
  (`width > allocation.width || height > allocation.height`), keeping the
  guard that prevents writing outside the AHB.
* `anw/src/ahb_output.rs` - `AhbView` carries the slot's `row_stride`;
  new `row_stride()` (falls back to `width * 4` when unknown) and
  `pixels()` -> `(&[u8], stride)` covering every padded row. A padded slot
  allocation logs one INFO line.
* `anw/src/presentation.rs` - `present_with_order_strided` (the tight
  `present_with_order` delegates to it); `blit_bytes`/`blit_words` address
  source rows by `src_stride`.
* `anw/src/present.rs` - `present_frame_strided`.
* `anw/src/app/preview.rs` - the AHB CPU-blit source (first present and
  repaint) passes the mapping stride; Path B and host sources stay tight.

Burn behaviour is untouched: the burn paths never call the new functions with
a stride, and `present_frame` keeps its exact semantics (it delegates with a
tight stride).

## Expected log next run

Once (per slot allocation, when gralloc pads):

```
output AHB 970x1296 rows padded to 5120B by gralloc (content 3880B/row)
```

At the first finished frame:

```
worker N: output extent 970x1296 (capture 2592x1940)
```

and the stats lines report `last 970x1296`; no
`output AHB is ... but the display writes ...` errors. The preview window
scales the 970x1296 frame into 1080x2264 with letterboxing.

## Assumptions

* The AHB native handle integer at `ints[2]` is an upper bound of the image
  width (aligned width or row stride) - the same assumption the existing input
  checks make (`direct_vulkan.cpp:3976` `desc.width < width`,
  `direct_vulkan.cpp:1857` `layout.stride >= width`).
* The Vulkan driver accepts a linear image narrower than the AHB (spec-legal;
  the presenter's `wgpu_ahb` import already does this).
* No build was run in the worktree (the main agent owns verification); only
  `cargo fmt --all` was executed.

## Verification

* `cargo fmt --all` (run: clean, only the changed files touched).
* Hermetic tests added: `blit_words_walks_padded_rows_by_stride` and
  `row_stride_falls_back_to_the_tight_extent`; existing extent-policy tests
  already cover `output_slot_extent` preferring the engine extent
  (`worker.rs:2183-2193`).
* Main agent: `cargo test -p softisp-anw --lib`,
  `cargo test -p cam-vulkan --lib`, then the device gate (upright preview, no
  extent errors).

## Follow-ups

* The stats line still summarizes `bytes()` (tight view over padded rows), so
  its mean is a diagnostic mix of content and padding - harmless but not
  exact.
* `AhbView::capacity()` is the tight content size while the allocation holds
  `stride * height`; consumers only use it as a lower bound today.
