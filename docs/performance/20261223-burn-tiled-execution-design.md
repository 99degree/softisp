# Burn tiled execution: design, traffic model and minimal prototype (2026-12-23)

- **Scope:** the Burn IR-IR runtime graph (`cam-burn` -> `onnx-ir-burn-ir` ->
  `burn-ir` interpreter -> cubecl-wgpu), the zero-copy AHB input/output path and
  the camera row stride that feeds it.
- **User directive (2026-12-23):** tile-based design is the current first target,
  with stride stripping, and the pipeline must stay parameter-driven for the
  per-frame 3A/rectifier coefficients.
- **Prototype landed:** `cam-rust/cam-burn/src/pipeline/tiling.rs` - a
  stride-aware plane layout, an exact tile/stitch executor for pointwise
  segments, and the `SOFTISP_BURN_TILE=WxH` seam in the display pack (default
  off = the existing full-frame path). The halo-aware tile geometry and the
  `TileConfig` request moved to `cam-rust/cam-engine-common/src/tiling.rs`
  (back-end-neutral, shared by every engine), and `TilePlan` now owns the
  reusable tile-vs-non-tile decision so a caller opts in without duplicating
  its segment. The geometry also carries per-axis alignment (`TileAlignment`,
  `SegmentAlignment`): origins and non-final extents snap to it, the ragged
  remainder is checked against the segment's capability, and a segment that
  cannot consume a short last tile falls back to the full frame. Hermetic tests
  cover extents, halos, alignment, last partial tiles, padded vs tight stride,
  plan selection and the parameter-freshness contract.
- **No build was run in this lane** (per the task): the code is written and
  formatted (`cargo fmt --all`); compilation and the test suite are the main
  agent's gate.

---

## 0. Verdict

1. Tiling alone cannot buy much on this stack: the build does not enable
   burn-wgpu's `fusion` feature (`cam-rust/cam-burn/Cargo.toml:23` takes
   burn-wgpu with `default-features = false`, and no crate enables
   `burn/fusion`), so one lowered op is one cubecl kernel, and splitting an
   `n`-op segment into `T` tiles multiplies the dispatch count by `T` (~0.08 ms
   of CPU per dispatch, measured). At 128x128 tiles the CPU cost of the replay
   dwarfs the DRAM saving.
2. Tiling pays only when the per-tile segment is **one fused dispatch**
   ("tile + fuse"): then the dispatch count is `T` and the saving is the
   `(n - 1)` full-frame intermediates that stay cache-resident instead of
   round-tripping DRAM. The crossover for a 10-op segment at 88 tiles is
   roughly break-even; it grows with segment length and shrinks with tile count.
3. Reductions and statistics must **not** be tiled under the bit-identical
   contract: per-tile partials change the float accumulation order. They stay
   full-frame (or become a two-stage reduce with a documented, non-bit-identical
   tolerance, which this project does not accept).
4. The camera row stride is already stripped once per frame on the Burn input
   path (CPU row copy, or the GPU de-interleave shader writing a tight buffer),
   so tiles read a tight pitch today. The padded case only re-enters if a tile
   reads the camera AHB directly; the geometry helper and the design below
   quantify it and prescribe 64-byte-aligned tile origins.
5. The measured ~265 ms "unattributed" wall in the long zero-copy bench is not
   queue idle: `gpu_ms` is 291-302 ms of the 330 ms frame, i.e. it is the GPU
   executing the chain. Tiling can only help by cutting GPU DRAM traffic; it can
   never help by removing waits.

---

## 1. What the chain is, and what is tileable

The runtime graph replays a flat list of `OperationIr` (`cam-rust/cam-burn/src/
pipeline/runtime_graph.rs:1071-1125`) through the interpreter
(`runtime_graph.rs:419-531`). The graph is the composed block chain, retargeted
to the primitive opset, so a block is a small ONNX subgraph, not one op.

| class | what it does | blocks (examples, cited) | tiling |
|---|---|---|---|
| **pointwise** | one output pixel from the same input pixel (channel mixing included) | `isp_unpack32_blc` head split (`normalize_blc_unpack32_cfa.rs`), BLC (`blc.rs`), WB (`bayer_wb.rs`), CCM `Conv(1x1)` + `Clip` (`ccm.rs:1,186-198`), demosaic `Conv(1x1)` (`demosaic.rs:5`), tone `Mul/Add/Clip/Pow` (`tone.rs:198-227`), saturation (`saturation.rs`), gamma, FCS, LSC gain multiply (`vignetting.rs`), display `Conv(1x1)`/`Pow`/`Clip` (`display.rs:472-554`) | trivially, `halo = 0`, any tile size, bit-identical |
| **neighborhood** | output pixel from a small window | EE `Conv(3x3)` (`ee.rs:4-8,203-204`), sharpen `AvgPool(3x3)` (`sharpen.rs:113-121`), LDCI `Pool(AVG,3x3)` (`ldci.rs:179-187`), bilateral `kernel_size` pool (`bilateral.rs:143-150`), wavelet 3x3 per level (`wavelet_denoise.rs:138-151`) | `halo` = window radius (1 for 3x3; `kernel/2` for bilateral; per-level for wavelet), bit-identical when the input region is clamped to the image so the op's border padding sees the real image border |
| **resample / remap** | output pixel from a scale-dependent source window | `rgb_downscale` (resize, `rgb_downscale.rs:161`), aspect crop, dynamic resize, rotate permutation (`rotate.rs`) | gather semantics: halo = ceil(source radius), or map output tiles to input tiles (rotate is a 1:1 permutation, no halo) |
| **reduction / stats** | one output from many pixels | zone (`stats/zone.rs:143`), channel means (`stats/channel_means.rs:151`), tone (`stats/tone.rs`), histogram (`stats/histogram.rs:112-202`), calibration (`stats/calibration.rs`), stats downscale | **not** bit-identical as per-tile partials (summation order changes); keep full-frame |
| **metadata** | reshape/permute/cast/cat on handles | `runtime_graph.rs` base ops | free: they move no pixels, and the optimizer already removes redundant ones |

The head is the important part for a tile pipeline: the packed32 input is split
and widened to `[1,4,H/2,W/2]` by the `gpu_split` head, and everything after the
demosaic is a 3-channel half-resolution tail. So the expensive, full-res traffic
is concentrated in the head, and the long pointwise tail is the tiling target.

---

## 2. Why tile: the traffic and dispatch model against the measurement

### 2.1 The measured frame

Long zero-copy bench (`bench_4k_to_fhd_zero_copy_long`, LITE, 86 frames,
2026-12-23, `.tmp/bench-zc-long.log`):

```
Average wall 330.2 ms/frame
phases: upload 0.3 + forward 55.6 + decode 8.5 + stats 0.0
burn_wgpu timing: fwd_ms=34-66 gpu_ms=291-302 wait_ms=168-273 (= rect_ms)
                  drain_ms=2-5 display_ms=0 stats_ms=0-3
                  dispatches≈61 upload_bytes=1232-1316 sync_points=2-4
```

`gpu_ms` is the device-timestamp span of the forward replay: ~295 ms, 89% of the
frame. The 330 - 64 = 265 ms gap between the wall and the phase sum is the
`GpuProfile::finish()` resolve wait (`cam-rust/cam-burn/src/pipeline/exec.rs:
53-89, 608-611`): it blocks for the forward's GPU completion before decode, and
it is not counted in any phase. It is GPU execution, not idle queue. The
production FUSED shape (290 dispatches after the optimizer, 2592x1940) is
~536-559 ms/frame.

### 2.2 Bytes per intermediate

At 2592x1940 (`F = 5,028,480 px`):

| tensor | bytes |
|---|---|
| full-res RGB f32 `[1,3,H,W]` | 60.3 MB (read + write = 120.7 MB per pass) |
| half-res RGB f32 `[1,3,H/2,W/2]` (1,257,120 px) | 15.1 MB (30.2 MB per pass) |
| Bayer 4ch f32 `[1,4,H/2,W/2]` | 20.1 MB |
| packed32 input i32 `[1,1,H,W/2]` | 10.06 MB |
| split input i32 `[1,2,H,W/2]` | 20.1 MB |

### 2.3 What the 536 ms implies

- If all 290 ops were full-res RGB passes: 290 x 120.7 MB = 35 GB in 536 ms =
  **65 GB/s** - beyond what this LPDDR4X-class part can deliver.
- If ~200 tail ops run at half-res and the head is a few full-res passes:
  0.8 GB + 6.0 GB + stats ~ 7 GB in 536 ms = **13 GB/s** - plausible, near the
  practical ceiling.

So the chain is plausibly **DRAM-bandwidth-bound**, and the exact split is what
per-op `gpu_ms` would settle (the study's §6.1 already recommends dumping the
per-pass timestamps). Either way the wall is GPU time, so the only lever is
fewer bytes or fewer kernels.

### 2.4 Tiled traffic

For a segment of `n` pointwise ops over one tensor of size `X`:

- **full-frame:** `2nX` of DRAM traffic (each op reads and writes the frame);
- **tiled, op-by-op dispatch:** the slice in and the stitch out are themselves
  kernels, so `2X (slice) + 2X (segment) + 2X (stitch) = 6X`, saving `(2n - 6)X`
  when the intermediates stay in cache;
- **tiled, one fused dispatch per tile:** `2X`, saving `(2n - 2)X`.

Cache residency is the other half: a 128x128x3 f32 tile is 192 KiB, so two live
tile tensors fit in a few-hundred-KiB L2; a 256x256 tile is 768 KiB and does not.
The tile working set, not the frame, is what must fit.

### 2.5 Dispatch cost is the binding constraint

The replay floor is ~0.08 ms per dispatch (measured, forward study §3). At
half-res and 128x128 tiles, `T = 11 x 8 = 88`:

| scheme for a 10-op segment | dispatches | CPU ms | saved DRAM (MB) | saved ms @ 16 GB/s |
|---|---|---|---|---|
| op-by-op, full frame | 10 | 0.8 | 0 | 0 |
| op-by-op, tiled | 880 (+176) | ~85 | 14 x 15.1 = 211 | ~13 |
| fused per tile | 88 | ~7 | 211 | ~13 |

Same conclusion at `n = 50`: op-by-op tiled is ~20x the CPU cost of the saving,
fused-per-tile is ~7 ms CPU for ~89 ms of traffic. **Tiling and fusion are one
feature**: without a fused per-tile kernel the tile loop is a loss, and with it
the win grows with the segment length. Full-width bands (`T = 8`) reduce the
CPU cost 11x but also reduce cache locality (a band is a whole row of tiles, so
its intermediates are the full frame width - only the height is cache-bounded).

This is why the prototype tiles only a **provably pointwise segment** and keeps
the full-frame fallback: it is the exactness harness the fused kernel will be
verified against, not a speedup by itself.

---

## 3. Stride: where the camera pitch enters, and how to strip it

### 3.1 Entry points

| # | site | stride | direction |
|---|---|---|---|
| 1 | `AImage_getPlaneRowStride` - `anw/src/camera/mod.rs:834-857, 880-903` | camera RAW16 plane pitch (bytes) | source |
| 2 | `RawFrame` de-stride - `anw/src/camera/mod.rs:683, 859+, 900-910` | copies `w*2` bytes per row into a tight buffer | source (CPU path) |
| 3 | `row_stride = desc.stride * 2`, `size = row_stride * height` - `anw/src/pipeline_runner/mod.rs:365-390`, `worker.rs:1465-1531` | AHB pitch | source |
| 4 | `row_words = row_stride / 4` in the GPU input fill - `anw/src/wgpu_input.rs:123-138, 318-333` | shader reads strided, writes the tight staged tensor | source (GPU path) |
| 5 | `stage_frame_planes(dst, src, row_stride, ...)` - `cam-rust/cam-burn/src/pipeline/exec.rs:119-139` | copies `w*2` bytes per row into tight staging | source |
| 6 | `IoLayout::stride` - `cam-rust/cam-types/src/isp_io.rs:37-55, 260-275, 418-423`; folded in `cam-rust/cam-burn/src/engine.rs:1330-1336, 1414-1464` | input and output pitch | both |
| 7 | AHB pack row writes - `cam-rust/cam-burn/src/ahb_image.rs` pack pass | output pitch | sink |

The camera owns the allocation: the app only calls `AImageReader_newWithUsage`
(`anw/src/camera/mod.rs:523-549`) and reads the plane stride. There is no API to
request a tighter pitch - option (c) below is not available.

### 3.2 Quantified waste (2592 px RAW16, row = 5184 B)

| pitch | padding/row | frame span (1940 rows) | wasted span | live bytes |
|---|---|---|---|---|
| 5184 (tight) | 0 | 10.06 MB | 0 | 10.06 MB |
| 5376 (64 B aligned) | 192 B (3.7%) | 10.43 MB | 0.37 MB | 10.06 MB |
| 8192 (4 KiB aligned) | 3008 B (58%) | 15.90 MB | 5.84 MB | 10.06 MB |

The bytes actually transferred are always the live 10.06 MB; the padding costs
DRAM row activations, TLB entries and prefetch distance, and it costs real
bandwidth whenever a row's live bytes do not end on a cache line: a tile that
reads `TW` pixels starting at `x` touches `ceil((TW*2 + (x*2 mod 64))/64)` lines,
so an unaligned tile origin wastes up to one line per row end.

### 3.3 Options

- **(a) Tight staging copy once per frame - recommended (and already the
  case).** Cost: read 10.06 MB (strided) + write 10.06 MB (tight) = 20.1 MB per
  frame, paid once. Benefit: every downstream reader - tiles included - sees a
  contiguous pitch; a full-width band is one contiguous byte range; tile origins
  are exact. The CPU path already does this (`stage_frame_planes`), and the GPU
  path's de-interleave shader already writes tight.
- **(b) Per-tile compaction.** Same total bytes copied, `T` extra dispatches
  and `T` extra allocations: strictly worse than (a). Rejected.
- **(c) Configure the source for a tight stride.** Not possible: the pitch is
  the camera HAL/gralloc allocation's property, and the app only reads it
  (`camera/mod.rs:834-857`). Rejected.

Rule that follows: **tile geometries must be stride-aware, and tile origins
64-byte aligned** (for RAW16, a 32-pixel tile width). The prototype's
`PlaneLayout` encodes exactly this (`padding_bytes`, `span_bytes`,
`tile_span`, `tile_live_bytes`, `tile_rows_aligned`) with hermetic tests for
padded vs tight, the last row and a partial tile.

---

## 4. Architecture

### 4.1 Geometry and halo policy

- `TileGrid::new(width, height, tile_width, tile_height, halo)` lays tiles
  row-major; the last column/row is partial. `Tile { output, input }`: output
  regions partition the image, input regions overlap by the halo and clamp to
  the image.
- **Halo = the sum of the radii of the neighborhood ops in the segment** (a
  3x3 op contributes 1, bilateral `k/2`, wavelet 1 per level). Clamping to the
  image is what makes the border exact: at the image border the tile's input
  edge coincides with the image edge, so the op's own padding behaves as it
  does full-frame; at interior tile edges the halo supplies real pixels and the
  op's padding is never reached.
- One halo per segment, computed from its ops, not per op.

### 4.1.1 Alignment

A tile boundary is not free: the packed32 head reads `W/2` i32 words (an even
width), a CFA op reads a 2x2 Bayer quad (even x and y), a SIMD kernel wants a
whole number of 4/8/16-lane vectors, and a cache-line-conscious kernel wants
64-byte-aligned origins. The geometry therefore carries a per-axis
`TileAlignment`:

- the **step** between origins is the requested extent rounded up to the
  alignment (`step = ceil(tile / align) * align`), so every origin and every
  non-final tile extent is a multiple of the alignment. A 250-px tile at 32-px
  alignment is a 256-px step; a 100-px tile at 64-px alignment is 128;
- the **last** tile is the remainder clamped to the image and is allowed to be
  ragged. `TileGrid::remainder_width/height` expose it and
  `respects_remainder` checks it against a constraint;
- **coverage is unchanged**: alignment moves boundaries, it never duplicates or
  drops a pixel. The partition test runs the whole extent/tile/halo matrix under
  several alignments;
- a **zero extent** stays an empty grid, and an alignment larger than the image
  collapses to one clamped tile.

A segment declares its capability with `SegmentAlignment { alignment,
remainder }`. Defaults: `SCALAR` (pointwise, no constraint, any remainder),
`BAYER` (even origins/extents *and* an even remainder for the packed32 head and
CFA ops), `vector(lanes)` (a whole vector, including the remainder), and
`cache_line(pixel_bytes)` (origins on a 64-byte line - 32 px for RAW16, 16 for
RGBA32, 64 for 3-byte RGB - with any remainder, since that is a performance
constraint).

The remainder rule is what makes an odd image explicit: for 970x1296 with a
128-px step the last column is 74 px and the last row 16 px. A scalar or
cache-line segment consumes those; a 64-lane vector segment (or the packed32
head on an odd width) cannot, and `TilePlan` then returns the full-frame plan
instead of a short tile. **The image extent is never padded**: a kernel either
handles the ragged tile or the segment is marked non-tileable. 970 and 1296 are
both even, so the Bayer quad accepts this frame; a 971-px width falls back.

### 4.1.2 Stride and local pitch

Tile blocks are fixed geometry; the memory layout is what absorbs alignment,
and it must never assume tight rows. Two pitches are independent:

- the **source pitch** (`PlaneStride`): bytes between consecutive rows of the
  camera/staging plane, plus the element size. The camera can hand 970 px of
  content in a 1280 px / 5120 B row, and a halo row is at its absolute plane
  row, not at `tile_row * tile_width`;
- the **tile-local pitch** (`TileLayout::local_stride`): the row pitch of the
  buffer the kernel writes. It is tight by default, or rounded up to the
  segment's vector/cache-line alignment (`with_alignment`), so the row bytes and
  the padding are separate: the padding is never read or written.

`TileLayout` ties them together for one tile window: it carries the
halo-expanded, image-clamped source rect, the source pitch and the local pitch,
and exposes `source_row_offset(row)` (absolute plane byte offset),
`source_row_range(row)` / `tile_row_range(row)` (the row to copy and where it
lands locally), `row_bytes()` / `row_elems()` (what is copied per row),
`local_row_span()` / `local_padding_bytes()` / `local_stride_elems()`,
`source_index(x, y)` / `tile_index(x, y)` (tile-local element to source byte and
to local byte), and `source_span()` / `total_span()` (address spans of the source
rows and of the local buffer).

The last tile needs no special case: its source rect is clamped to the image,
so `row_bytes()` is the ragged width and every row range stays in bounds; a
zero-extent window has a zero span. The Burn adapter (`PlaneLayout::tile_layout`)
builds it from the AHB pitch and pixel size, so a padded camera row and a
vector-aligned tile coexist. The full-frame path does not use a tile layout at
all, so it stays byte-identical.

### 4.2 Dispatch mapping

Two shapes were considered:

1. **One dispatch per tile per op** (what `map_tiles` does today): exact, but
   costs `n x T` dispatches - §2.5 shows it is a loss.
2. **One dispatch per tile for the whole fused segment** - the target. The
   segment's ops compile into one kernel that reads the tile (with halo) and
   writes the owned region. This is the "barrier-free connected component"
   middle ground the single-shader study already identified
   (`docs/performance/20261222-isp-opset-batching-and-single-shader-feasibility.md`
   §2.2), with the tile as the workgroup's ownership region.

The prototype implements (1) as the reference, because (2) needs a custom
kernel; (1) is what (2) must match bit for bit, and it is already useful: it is
the only tiling path that can run today, behind `SOFTISP_BURN_TILE`.

### 4.3 Stats and reductions

Per-tile partials for `Sum`/`Mean`/histogram/zone change the accumulation order,
so they are **out of contract** for byte identity. They stay full-frame. If a
future tiled kernel wants them in-tile, it must accumulate in the exact order the
full-frame reduce uses (a fixed reduction tree over the same operand order),
which is a per-op proof, not a generic rule. The histogram is safe only if it is
an integer count (order-independent) and its normalization is a separate pass.

### 4.4 Display tail and rotate

The display tail is pointwise (`Conv(1x1)` permutation, scale, clip), so it tiles
with `halo = 0`; the zero-copy AHB pack is a render pass the GPU already
rasterizes tile-wise. Rotate is a 1:1 permutation: tile the **output** and map
each output tile to its input region with the inverse permutation
(`TileGrid::tile_at` is the primitive for that), which is exact with no halo.
Keeping rotate as a full-frame tail is equally acceptable: the display tensor is
the smallest one in the chain.

### 4.5 Parameter delivery (per-frame, per-tile)

The pipeline is parameter-driven: the 3A controller and the rectifier write ISP
coefficients every frame, and they arrive as runtime tensor inputs
(`apply_runtime_inputs`, `cam-rust/cam-burn/src/pipeline/runtime.rs:108-303`;
bound in `runtime_graph.rs:1071-1125`). The tiled design preserves that:

- Only **spatial** tensors are sliced for a tile (the frame and full-res
  intermediates). Every parameter tensor keeps its single device binding and is
  passed unchanged into each tile's segment, so each tile reads the current
  frame's coefficients.
- The tile loop runs inside one frame, so all tiles see the same frame's values;
  across frames the input cache re-uploads changed values and skips unchanged
  ones by payload comparison (`runtime_graph.rs:1094-1116`). Nothing caches a
  coefficient across frames.
- No parameter is ever turned into a constant or baked into the geometry: tile
  size/halo depend on shapes and window radii only.
- The Burn-IR optimizer folds **initializers only**: constant folding reads
  `lowered.initializers` (`cam-rust/onnx-ir-burn-ir/src/optimize.rs:594-640`)
  and the scalar helper only looks at single-element F32 initializers
  (`optimize.rs:882-890`); graph inputs are never folded. Tiling does not touch
  that pass.
- The parameter upload path stays intact: the prototype tiles the tensor ops,
  not the input binding, and the upload cache is upstream of the segment.

Covered by the test `tiled_segment_reads_the_current_parameters`: the segment
reads a coefficient that changes between runs, and each run matches the
full-frame result for that value (no stale cache).

---

## 5. Correctness contract

A tiled run is **bit-identical** to the full-frame run when, for every output
pixel, the segment performs the same op sequence on the same input values:

- pointwise segments: any tile size, exact;
- neighborhood segments: exact iff `halo >= radius` and the input region is
  clamped to the image (border padding then matches);
- resample: exact iff the halo covers the source support and the resize's edge
  handling is reproduced;
- rotate: exact when tiled in output space through the inverse permutation;
- reductions: **not** exact with per-tile partials (documented, not shipped).

`map_tiles` documents this contract and `debug_assert`s the grid/tile
consistency. The tests pin the pointwise case across many tile sizes and
non-divisible extents.

---

## 6. Prototype

The tile support is split by dependency: geometry and the tiling request are
back-end-neutral, execution needs Burn tensors.

`cam-rust/cam-engine-common/src/tiling.rs` (no burn/wgpu dependency - the crate
is shared by every engine):

- `TileRect`, `Tile`, `TileGrid` (columns/rows/len, `tile`, `tiles`, `tile_at`,
  `config`, `alignment`, `step_width/height`, `remainder_width/height`,
  `respects_remainder`);
- `TileAlignment` (`NONE`, `new`, `uniform`, `is_none`) and
  `SegmentAlignment` (`SCALAR`, `BAYER`, `vector(lanes)`,
  `cache_line(pixel_bytes)`, `with_remainder`) - the per-axis origin/extent
  constraint and a segment's capability (alignment plus what the ragged
  remainder must satisfy);
- `PlaneStride` (`tight`, `padded`, `row_bytes`, `row_elems`, `element_bytes`)
  and `TileLayout` (`new`, `with_alignment`, `with_local_stride`, `source`,
  `source_stride`, `row_elems/bytes`, `local_stride(_elems)`,
  `local_padding_bytes`, `local_row_span`, `source_row_offset/range`,
  `tile_row_range`, `source_index`, `tile_index`, `source_span`, `total_span`)
  - the source row pitch and one tile window's stride-correct address layout;
- `TileConfig` (`new`, `with_halo`, `with_alignment`, `with_tile_alignment`,
  `parse` for `WxH`, `grid`) - the caller's request: tile extent plus the
  segment's halo and alignment. Halo and alignment are segment properties
  (§4.1), so they travel with the request instead of being hardcoded in an
  engine.

`cam-rust/cam-burn/src/pipeline/tiling.rs` (needs `Tensor<4>`):

- `PlaneLayout` (tight/padded, `padding_bytes`, `span_bytes`, `live_bytes`,
  `tile_span`, `tile_live_bytes`, `tile_rows_aligned`, `tile_layout`) - it
  describes the Burn input staging buffer's address span and adapts it to the
  neutral `TileLayout`;
- `configured_tile_config` (`SOFTISP_BURN_TILE=WxH`, read per frame);
- `map_tiles(tensor, grid, &segment)` - exact tile/stitch for a shape-preserving,
  halo-local segment;
- `TilePlan` + `TilePlanBuilder` - the reusable tile-vs-non-tile decision:
  `TilePlan::from_env(w, h)` (or `builder(w, h).config(Some(cfg))
  .alignment(segment).build()`) yields either the single full-frame call or
  per-tile calls with halos and an exact stitch. The builder drops the tiled
  arm when the ragged remainder does not satisfy the segment's remainder
  constraint, so a vector kernel never receives a short tile. `run(tensor,
  &segment)` and `run_with(tensor, &params, &segment)` take the same closure in
  both arms, so a caller never duplicates the ops; `run_with` forwards the
  frame's parameter reference into every tile, so each tile reads the current
  coefficients with no per-tile cache;
- wired into `pack_display_words` via `map_pointwise` (`pipeline/decode.rs`), so
  the display tail can be tiled with the env var, default off.

A future fused segment (or another engine) reuses the split as-is: the neutral
module gives the same grid/halo/partial-tile geometry to any backend, and each
engine keeps only its tensor slice/execute/stitch adapter. MNN and tract already
depend on `cam-engine-common`, so adopting the helper there means writing the
equivalent of `TilePlan::run`, not re-deriving the geometry.

Tests (hermetic): the neutral geometry suite covers output tiles partitioning
the image for a matrix of extents/tile sizes/halos under several alignments
(origins and non-final extents snapped, every pixel covered once), halo
clamping at borders, `tile_at` ownership, a tile larger than the image, zero
extents (with alignment), `WxH` parsing, the `TileConfig` -> grid round trip
(with and without alignment), alignment snapping, an alignment larger than the
image, the ragged remainder of 970x1296, the Bayer/odd-remainder rejection,
cache-line element sizing, alignment combined with halo, padded-vs-tight
`PlaneStride` addressing (halo rows at absolute plane rows), a source pitch
that is not a multiple of the tile width, local-pitch alignment and padding, a
zero-height window, and a byte round trip: every tile's halo rows are read
through `TileLayout` and the owned region stitched back, reproducing the
logical full frame exactly once from a padded source. The Burn suite
(ndarray backend) covers plane span vs live bytes for tight and padded pitches,
partial/last-row tile spans, cache-line alignment, the plane pitch feeding a
tile layout with an aligned local pitch, tiled vs full-frame byte
equality for pointwise segments over non-divisible extents, a multi-op chain, a
plan with no config running the segment exactly once, a tiled plan matching the
full-frame bytes, the halo reaching the grid, parameter freshness (every tile
call sees the current frame's value, once per tile), vector-remainder fallback,
Bayer odd-extent fallback, cache-line origin snapping and an aligned plan still
matching the full-frame bytes.

Run:

```
cargo test -p cam-engine-common --lib tiling
cargo test -p cam-burn --lib tiling
SOFTISP_BURN_TILE=256x128 cargo test -p cam-burn --features wgpu \
    --test bench_4k_to_fhd -- --ignored --nocapture
```

---

## 7. Expected effect and next steps

The prototype alone is neutral-to-slightly-negative on the display tail (the
slice/stitch copies cost more than a 3-op pointwise run saves), which is why it
is off by default. The expected win is the fused version:

1. Measure per-op `gpu_ms` (the timestamps already exist) to find the dominant
   barrier ops - the ranking decides which segment to fuse first.
2. Build one fused tiled pointwise kernel for the longest pointwise run and
   compare against `map_tiles` (exactness) and against the full-frame chain
   (`gpu_ms`).
3. Add reductions only with an order-preserving two-stage proof.

Until then, the full-frame path is the shipped path, unchanged.
