# Downscale + rotate fusion in the display tail

Read-only design analysis. Repo: `softisp` @ `master` (`49740bad`).
No builds, no code changes.

## 0. What the code actually does today

**Chain order is demosaic → post-CCM downscale → tone → post ops → rotate → display.**

* `PipelineProfile::build_blocks` calls `push_core_stages`, then `push_tone_stage`,
  `push_post_ops`, `push_display` (`cam-rust/cam-isp/src/profile/chain.rs:102-114`).
* The post-CCM downscale is inserted inside `push_core_stages`
  (`cam-rust/cam-isp/src/profile/chain/core.rs:155-221`). It is `RgbDownscaleBlock`
  (`isp.downscale`, bilinear + aspect-fit + letterbox, `blocks/rgb_downscale.rs:1-14`)
  when the fused shader applies, otherwise `AdaptiveDownscaleBlock`
  (`Resize`/Slice/Pad, `blocks/adaptive_downscale.rs:145-153`).
* `RotateBlock` is pushed by `push_display`, immediately before `DisplayBlock`
  (`cam-rust/cam-isp/src/profile/chain/display.rs:13-24`), so rotate always runs on the
  already-downscaled tail and `DisplayBlock` is built with the rotated dims.
* `RotateBlock` is a 90°-multiple permutation only: `steps()` is
  `Transpose`/`HFlip`/`VFlip` (`blocks/rotate.rs:64-73`), emitted as ONNX
  `Transpose(perm=[0,1,3,2])` + `Gather(axis=2|3)` with reversed-index initializers
  (`blocks/rotate.rs:180-244`). Mode 3 (rot270) = `Transpose` + `VFlip`. Modes 1/3
  swap H/W (`out_dims`, `blocks/rotate.rs:49-59`).
* `DisplayBlock::declared_extents()` reports `((in_h,in_w),(in_h,in_w))`
  (`blocks/display.rs:393-404`); `RotateBlock::declared_extents()` reports the swap
  (`blocks/rotate.rs:172-174`).

Per engine:

* **DirectVulkan already fuses the whole tail into one dispatch.** The shader maps an
  output pixel back through the rotate permutation (`isp_src_color`,
  `cam-rust/cam-vulkan/direct_vulkan/isp_image_in.comp:196-227`) and then evaluates the
  `max(in/out,2)`-wide Bayer-aligned window in the pre-rotation frame (`isp_color`,
  same file `:107-190`), writing the final geometry in `main` (`:705-717`). The plan
  carries the mode in flags (`cam-rust/cam-vulkan/src/plan.rs:670-672`) and the output
  extent from the chain's geometry stages (`plan.rs:224-239, 285-298, 570-575`).
* **Burn replays rotate on the host after read-back.** The generated models are
  rotate-free; `detect_kind` strips the orientation block and returns its mode
  (`cam-rust/cam-burn/src/pipeline/kind.rs:128-160`), and `decode_rgb` calls
  `rotate_frame` (`cam-rust/cam-burn/src/pipeline/decode.rs:26-33, 163, 250, 303`,
  core in `cam-rust/cam-engine-common/src/display.rs:35-104`). Burn also forces
  `post_ccm_downscale = (0,0)` (`anw/src/app/preview.rs:206-213`), so for Burn the
  downscale+rotate pair never coexists in the graph.
* **MNN keeps both in the graph**: `isp.downscale` (or `Resize`) then
  `Transpose`+`Gather` then `isp.display_*`. The stage probe even reads
  `RotateBlock/frame` as an in-graph tensor (`cam-rust/cam-mnn/src/engine/staged.rs:876-883`).

Two corrections to the premise:

1. `post_ccm_dim` does not exist. The tail geometry is `(tail_w, tail_h)` returned by
   `push_core_stages` (`core.rs:221`) and threaded through the later stages.
2. The example `2592x1940 → 1296x970 → rotate 970x1296` has no downscale in it:
   demosaic already halves both edges (2592×1940 Bayer → 1296×970 RGB,
   `core.rs:164-167`). A post-CCM downscale only appears when the RGB tail exceeds
   the cap, e.g. 2320×1736 → 1160×868 (`cam-engine-common/src/geometry.rs:24-45`,
   `anw/src/app/preview.rs:206-241`).

## 1. Good: what fusion would save

The saving is **not** a dimension resize. `Transpose`/`Gather` shapes are static
`value_info` metadata; the swap costs nothing. The saving is **one full-frame tensor
write + read** per eliminated pass, plus dispatches/barriers.

Sizes (f32, 3 channels, 1 MiB = 2^20 B):

| tensor | pixels | bytes |
|---|---|---|
| 1296×970 RGB tail | 1,257,120 | 14.39 MiB |
| 648×485 RGB tail | 314,280 | 3.60 MiB |
| packed display 1296×970×4 B | 1,257,120 | 4.80 MiB |

**Case A – rotate only (no downscale), mode 3:** `Transpose` (14.39 W + 14.39 R) +
`Gather` (14.39 W + 14.39 R) = **57.6 MiB** of pure permutation traffic. Folding the
rotate into the display pack (they are adjacent) leaves 14.39 R + 4.80 W = 19.2 MiB,
saving **57.6 MiB and two dispatches**. At an effective 5–10 GB/s on a memory-bound
mobile GPU pass that is roughly 6–12 ms/frame (estimate, not measured) – significant
in a 33 ms frame budget.

**Case B – downscale 1296×970 → 648×485 then rotate:** the intermediate is the
*small* tensor (3.60 MiB) because downscale comes first. Today: downscale write 3.60 +
transpose 7.2 + gather 7.2 = 14.4 MiB of permutation overhead; fused: 0. Saves
**14.4 MiB and two dispatches**.

So fusing downscale+rotate saves less than fusing rotate into display, and the reason
is the chain order: the rotate happens after the frame has already been shrunk.
Fusing the *whole* tail (downscale+rotate+display+pack) is the form that saves both,
which is exactly what DirectVulkan does.

Secondary gains: fewer dispatches and barriers at the very end of the graph (display
latency), and removing the generic `Gather` node, which is the one op in the rotate
that is not a native image op and may not be GPU-lowered (MNN is external here, so
this cannot be verified in-repo).

## 2. Bad / risks

### 2.1 Fusion vs. commutation – the distinction that matters

Two different things get conflated:

* **Composition fusion** (safe): keep the downscale exactly as it is and only permute
  *where its output is stored*: for each rotated destination pixel `(ox,oy)`, apply
  the inverse rotate to get `(dx,dy)`, evaluate the existing downscale at `(dx,dy)`,
  store once. Because rotate is a bijection on the integer grid, every pre-rotation
  downscale pixel is evaluated exactly once. The output is the same numbers, bit for
  bit, if the arithmetic is the same – independent of kernel, factor, or parity.
  This is what the DV shader does.
* **Reordering** (unsafe in general): move the resample into the rotated frame, i.e.
  compute the fitted scale/offset on rotated dims. For a 90° rotation with an exact
  integer factor and a symmetric kernel this *can* commute, but:
  * `RgbDownscaleBlock` is bilinear with aspect-fit + letterbox (`rgb_downscale.rs:1-14`),
    not a box average; bilinear phases under `asymmetric` mapping are not symmetric
    about pixel centres, so source sample positions differ after reordering.
  * centering/letterbox offsets are integer-rounded; when `(target - scaled)` is odd,
    rotate-then-fit and fit-then-rotate differ by one pixel of padding.
  * edge clamp is applied in source space; after rotation the clamped edges are
    different ones.
  * the primitive `Resize` path (`adaptive_downscale.rs`, `mode=linear`,
    `coordinate_transformation_mode=asymmetric`) has the same issues plus the
    aspect-adjust slice/pad rounding (`adaptive_downscale.rs:160-200`).
  Conclusion: for non-integer factors or arbitrary kernels they generally do **not**
  commute. Don't reorder.

### 2.2 The rotate mapping itself

* Mode 3 is `Transpose` then `VFlip`, and the flip index vector is built on the
  *post-transpose* extent (`blocks/rotate.rs:225-244`). A fused kernel must map
  through the same composition `out[y][x] = P[x][w0-1-y]` (`isp_image_in.comp:212-214`),
  not an ad-hoc "rotate 270". Off-by-one on the flip is the classic bug.
* The pre-rotation frame dimensions are the *swapped* ones. DV's `49740bad` doc records
  exactly this failure: the caller declared the capture extent instead of the rotated
  extent, and the mode-3 mapping clamped at the input edge, producing the upper-left
  crop (`docs/isp/20261222-dv-display-extent-and-ahb-lease.md`, "Root cause 1").
  Any fused block must keep `RotateBlock::out_dims` as the authority.

### 2.3 Extent declarations and the DV contract

* `plan.rs` derives `display_extent` only from blocks that report `rotate_mode()` or
  `BlockKind::Display` (`plan.rs:285-298`), and `params` writes `out_width/out_height`
  from it (`plan.rs:714-724`). A fused block that stops reporting `rotate_mode()`
  silently loses both the rotate flag (`plan.rs:670-672`) and the extent.
* `declared_extents` carries the invariant "a later stage never reads more pixels than
  the stage before produced" (`cam-rust/cam-isp/src/pipeline/types/block.rs:128-145`).
  A fused block must report `((in_h,in_w), rotated_out)` and stay consistent with
  `DisplayBlock`'s declaration (which is built from the rotated dims,
  `display.rs:13-24, 398-404`).
* `AhbEngine::output_extent` and the output-AHB allocation now follow the display
  extent, not the capture extent (same doc). Fusion must not change the final extent –
  it is the same permutation – but it must not lose the declaration either.

### 2.4 Stats, probes, chain detection

* The statistics branch taps at `aux_hook_src/out`, which sits *above* the post-CCM
  downscale (`core.rs:38-41`, `chain.rs:154-171`), so fusion does not change stats
  inputs – as long as the tap is left alone.
* The MNN stage probe reads tensor names such as `RotateBlock/frame`
  (`staged.rs:876-883`). Removing/renaming that tensor breaks diagnostics.
* Burn's `detect_kind` strips any block whose `rotate_mode()` is `Some` and matches the
  remainder against canonical chain ids (`kind.rs:128-160`). A fused block that
  reports both `Downscale` and `Rotate` and returns `rotate_mode()` would be stripped
  *entirely*, including its downscale, and the chain would no longer match a canonical
  model → Burn rejects it. Burn would need explicit handling, or the fused block must
  only appear on non-Burn paths. (Burn already never runs the tail downscale,
  `preview.rs:206-213`.)

### 2.5 Access pattern / coalescing

A rotate is a stride-reversing access pattern: for a transpose, adjacent output
pixels read adjacent *rows*. A naive 1D output-indexed dispatch (as the DV shader does,
`isp_image_in.comp:705-717`) turns the box/bilinear window into a column walk with
poor locality. The two-stage path's standalone `Transpose` inside MNN may well be a
tiled, coalesced kernel. So fusion can trade one saved pass for worse cache behaviour;
it must be measured, not assumed. This is also true of the current DV fused tail and
is exactly what a device gate can measure.

### 2.6 Where the work lands per engine

* **DV**: already fused – nothing to do.
* **Burn**: rotate is host-side and downscale is disabled; folding rotate into the
  host pack loop would save a host memcpy pass, but there is no GPU dispatch to save.
* **MNN**: the only engine where a real in-graph fusion is unclaimed. But the
  `isp.downscale` and `isp.display_*` shaders live in MNN, not in this repo (grep finds
  no `isp_downscale.comp` here; only the Rust block that emits the node,
  `rgb_downscale.rs:140-171`). A fused `isp.downscale` with an orientation field, or a
  `VulkanFuse` pattern, is MNN-side work. The in-repo fusion table
  (`cam-rust/cam-isp/src/pipeline/fusion_patterns.rs:46-82`) maps primitive id
  sequences to *MNN fused op names*, so adding an entry without the MNN shader helps
  nothing.

## 3. What the combined op would look like

Single-pass gather, output-driven, inverse-mapped:

```
for each (ox, oy) in rotated output:
    (dx, dy) = rotate_inverse(ox, oy)          # pure integer permutation
    c        = downscale_eval(dx, dy)          # unchanged bilinear/box + fit + clamp
    store(out, ox, oy, c)
```

Properties:

* exact by construction (same arithmetic, permuted store); no tolerance needed;
* one source read per destination pixel, one write, no intermediate;
* the rotate is free – it only changes the index arithmetic;
* the downscale's fit/letterbox/clamp is evaluated in the frame it was designed for.

Three implementation vehicles, in increasing scope:

1. **Rotate into display** (`cam-isp` + engine): the display pack is already a custom
   shader on the fused path; folding the permutation into its store index is a pure
   index change. Biggest saving (§1 Case A) and removes the `Gather`.
2. **Downscale + rotate into one `isp.downscale`** (MNN-side shader): add an
   orientation field to the params, exactly like DV's `FLAG_ROTATE` sub-field. This is
   the only way to remove the downscale→rotate intermediate in the MNN graph.
3. **`GridSample` with a static grid** as a pure-ONNX single node: the grid is the
   composed coordinate per output pixel (separable, but it materialises
   `out_h*out_w*2` floats – ~10 MB at 970×1296 as an initializer, versus a runtime
   grid like `GpuWarpBlock`). Its padding mode must reproduce the downscale's letterbox
   (zeros) and edge clamp exactly, which is the subtle part. Not recommended over (2).

Belongs in: the engine/shader for the actual pass elimination; in `cam-isp` only the
block composition that keeps the semantics and the extent declarations honest.

## 4. Verdict

**Worth doing only for the MNN graph path, and the target should be rotate→display
first, not downscale→rotate.**

* The premise "combining saves a dim resize" is not the value: shape bookkeeping is
  free. The value is one memory pass and one dispatch per eliminated stage.
* DV already fuses the entire tail in one dispatch (`isp_image_in.comp:196-227`,
  `plan.rs:670-672, 714-724`). Burn has no tail downscale and replays rotate on the
  host. Neither gains from a new `cam-isp` fused block.
* MNN is the only engine that pays for `Transpose`+`Gather` as separate graph passes.
  Fusing them into the display shader (or into `isp.downscale`) requires MNN-side
  shader work, not just a block change.

Safe form if it is pursued:

1. Fuse by **destination-index permutation**, never by re-deriving the resample in the
   rotated frame (§2.1).
2. Keep the **exact integer factor** – already guaranteed by
   `post_ccm_downscale`'s gcd-based divisor choice (`geometry.rs:24-45`).
3. Keep the **existing resample math and edge/letterbox semantics**; declare the final
   rotated extent through `declared_extents` and keep `rotate_mode()` populated
   (§2.3).
4. Verify with a probe comparing fused vs. two-stage output: expect **bit-exact**
   equality for the composition form; a tolerance is only justified if the
   implementation changes evaluation order or coordinate derivation – and then it
   must be documented with the measured max delta.
5. Measure the coalescing cost (§2.5) on device before declaring the pass saved.

If MNN-side shader changes are out of scope, the correct action is to record the idea
in `docs/overview/ROADMAP.md` with the MNN dependency and do nothing at the block
level – a fused `cam-isp` block that MNN still lowers to `Resize`+`Transpose`+`Gather`
saves nothing and only adds a chain-detection hazard for Burn.
