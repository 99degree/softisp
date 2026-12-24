//! Burn execution of a tiled segment: the exact tile/stitch contract and the
//! tile-vs-full-frame plan.
//!
//! The runtime graph replays one full-frame dispatch per lowered op, so every
//! intermediate is a multi-MB DRAM round trip. Tiling splits a spatially
//! uniform op run into regions small enough to stay cache-resident, at the
//! cost of halo overlap for neighborhood ops and cross-tile accumulation for
//! reductions. The back-end-neutral geometry ([`TileGrid`], [`TileRect`],
//! [`TileConfig`]) lives in `cam-engine-common::tiling` so every engine can
//! share it; this module owns what needs Burn tensors: the assemble contract
//! ([`map_tiles`]), the execution choice ([`TilePlan`]) and the staging
//! address layout ([`PlaneLayout`]). The tileability classification, the
//! traffic estimate and the architecture live in
//! `docs/performance/20261223-burn-tiled-execution-design.md`.

use super::*;

pub(crate) use cam_engine_common::tiling::{
    PlaneStride, SegmentAlignment, Tile, TileAlignment, TileConfig, TileGrid, TileLayout, TileRect,
};

/// Apply a shape-preserving, spatially local `segment` to `tensor` one tile at
/// a time and stitch the results back into a full frame.
///
/// `segment` must be spatially local within the grid's halo: an output pixel
/// may read only input pixels inside its tile's `input` region (a pointwise
/// segment with `halo == 0` is the trivial case). Then every output pixel is
/// computed from exactly the same inputs as in the full-frame run, so the
/// stitched result is **bit-identical whatever the tile size** - there is no
/// reassociation, only a different grouping of independent work. A segment
/// that is not local in that sense (a global reduction, a resize that gathers
/// outside the halo, a rotate) is out of contract; see the design doc for the
/// reductions/rotate variants.
///
/// Applying the whole segment per tile (rather than one op across all tiles)
/// is what keeps a tile's intermediates cache-resident: the ops of tile `i`
/// run back to back before tile `i + 1` starts.
///
/// A `Tensor` carries its own strides, so slicing by the logical `input` rect
/// is already stride-correct here. [`TileLayout`] is the corresponding model
/// for a raw staging plane (padded pitch, halo rows, local pitch), reachable
/// through [`PlaneLayout::tile_layout`].
pub(crate) fn map_tiles(
    tensor: Tensor<4>,
    grid: &TileGrid,
    segment: &impl Fn(Tensor<4>) -> Tensor<4>,
) -> Tensor<4> {
    let [batch, channels, height, width] = tensor.dims();
    debug_assert_eq!((width, height), (grid.width(), grid.height()));
    if grid.is_empty() {
        return segment(tensor);
    }
    let columns = grid.columns();
    let mut rows = Vec::with_capacity(grid.rows());
    let mut row_tiles = Vec::with_capacity(columns);
    for (index, Tile { output, input }) in grid.tiles().enumerate() {
        debug_assert_eq!(grid.tile_at(output.x, output.y), Some(index));
        let part = tensor.clone().slice([
            0..batch,
            0..channels,
            input.y..input.bottom(),
            input.x..input.right(),
        ]);
        let stitched = segment(part);
        // Keep only the owned region: the halo was read, never written.
        row_tiles.push(stitched.slice([
            0..batch,
            0..channels,
            output.y - input.y..output.bottom() - input.y,
            output.x - input.x..output.right() - input.x,
        ]));
        if row_tiles.len() == columns {
            rows.push(Tensor::cat(std::mem::take(&mut row_tiles), 3));
        }
    }
    Tensor::cat(rows, 2)
}

/// Environment override for the tile extent: `SOFTISP_BURN_TILE=WxH`.
pub(crate) const TILE_ENV: &str = "SOFTISP_BURN_TILE";

/// The configured tiling request, or `None` for the full-frame path.
///
/// Read per call (once per frame) rather than cached: the override is a debug
/// knob and a cached value would outlive a test that toggles it.
pub(crate) fn configured_tile_config() -> Option<TileConfig> {
    TileConfig::parse(&std::env::var(TILE_ENV).ok()?)
}

/// A chosen execution shape for one spatially local segment.
///
/// This is the reusable tile-vs-non-tile decision: the caller builds a plan
/// from an optional [`TileConfig`], its segment's [`SegmentAlignment`] and runs
/// its segment through it. No config runs the segment once over the whole
/// tensor; a config runs it per tile with the segment's halo and an exact
/// stitch. Both arms take the same closure, so opting in or out never
/// duplicates the ops.
///
/// The plan also refuses a tiling its segment cannot consume: when the image
/// extent is not a multiple of the aligned step, the last tile is ragged, and a
/// segment that requires a whole-vector remainder (`SegmentAlignment::vector`,
/// the packed32 head) gets the full-frame plan instead of a short tile.
///
/// Per-frame parameters are passed by reference into every call
/// ([`Self::run_with`]), never captured into the plan or cached per tile, so a
/// tile always reads the current frame's coefficients. The plan itself holds
/// only geometry.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct TilePlan {
    grid: Option<TileGrid>,
}

impl TilePlan {
    /// Start a plan for a `width` x `height` tensor.
    pub(crate) fn builder(width: usize, height: usize) -> TilePlanBuilder {
        TilePlanBuilder {
            width,
            height,
            config: None,
            alignment: SegmentAlignment::SCALAR,
        }
    }

    /// The plan from the `SOFTISP_BURN_TILE` override, defaulting off.
    pub(crate) fn from_env(width: usize, height: usize) -> Self {
        match configured_tile_config() {
            Some(config) => Self::builder(width, height).config(Some(config)).build(),
            None => Self::full(),
        }
    }

    /// The plan that always runs the segment over the whole tensor.
    pub(crate) fn full() -> Self {
        Self { grid: None }
    }

    /// The grid this plan runs, or `None` for the full-frame path.
    pub(crate) fn grid(&self) -> Option<&TileGrid> {
        self.grid.as_ref()
    }

    /// Whether this plan executes per tile.
    ///
    /// Prototype API: the display pack picks the plan directly, so only the
    /// tests ask the plan what it chose until a fused segment consumes it.
    #[cfg_attr(not(test), allow(dead_code))]
    pub(crate) fn is_tiled(&self) -> bool {
        self.grid.is_some()
    }

    /// Run `segment` under this plan.
    pub(crate) fn run(
        &self,
        tensor: Tensor<4>,
        segment: &impl Fn(Tensor<4>) -> Tensor<4>,
    ) -> Tensor<4> {
        self.run_with(tensor, &(), &|tile, _| segment(tile))
    }

    /// Run `segment` under this plan with the frame's `params` passed to every
    /// call. The reference is forwarded into each tile, so the segment always
    /// sees the current frame's values; nothing is captured or cached.
    pub(crate) fn run_with<P>(
        &self,
        tensor: Tensor<4>,
        params: &P,
        segment: &impl Fn(Tensor<4>, &P) -> Tensor<4>,
    ) -> Tensor<4> {
        match self.grid() {
            Some(grid) => map_tiles(tensor, grid, &|tile| segment(tile, params)),
            None => segment(tensor, params),
        }
    }
}

/// Builder for a [`TilePlan`]: set the optional tiling request and the
/// segment's alignment capability, then build.
pub(crate) struct TilePlanBuilder {
    width: usize,
    height: usize,
    config: Option<TileConfig>,
    alignment: SegmentAlignment,
}

impl TilePlanBuilder {
    /// Take the caller's tiling request; `None` selects the full-frame path.
    pub(crate) fn config(mut self, config: Option<TileConfig>) -> Self {
        self.config = config;
        self
    }

    /// Declare what the segment's ops require of the tile geometry. Defaults
    /// to [`SegmentAlignment::SCALAR`] (no constraint, any remainder).
    #[cfg_attr(not(test), allow(dead_code))]
    pub(crate) fn alignment(mut self, alignment: SegmentAlignment) -> Self {
        self.alignment = alignment;
        self
    }

    /// Freeze the choice into a plan. The tiled arm is dropped when the grid's
    /// ragged remainder does not satisfy the segment's remainder constraint
    /// (a whole-vector kernel cannot read a short last tile).
    pub(crate) fn build(self) -> TilePlan {
        let grid = self.config.and_then(|config| {
            let grid = config
                .with_tile_alignment(self.alignment.alignment)
                .grid(self.width, self.height);
            grid.respects_remainder(self.alignment.remainder)
                .then_some(grid)
        });
        TilePlan { grid }
    }
}

/// Byte layout of one image plane: `width` pixels of `pixel_bytes` each,
/// stored once every `stride` bytes.
///
/// The camera AHB's row pitch is a gralloc property, not a frame property:
/// `AImage_getPlaneRowStride` reports it and nothing in the app can change it
/// (`anw/src/camera/mod.rs` only reads it). The Burn input staging already
/// strips it once per frame (a row-by-row copy into a tight buffer, or the
/// GPU de-interleave shader), so tiles read a tight pitch today. This type
/// keeps the padded case addressable for the direct-AHB path and quantifies
/// the waste. It stays in this crate (not the neutral geometry module)
/// because it describes the Burn input staging buffer's address span.
///
/// Prototype API: the tiled executor addresses planes through this once the
/// runtime-graph integration lands; the geometry tests pin it now.
#[cfg_attr(not(test), allow(dead_code))]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct PlaneLayout {
    pub(crate) width: usize,
    pub(crate) height: usize,
    pub(crate) pixel_bytes: usize,
    pub(crate) stride: usize,
}

#[cfg_attr(not(test), allow(dead_code))]
impl PlaneLayout {
    /// A plane with no row padding: the tight pitch the staging buffer uses.
    pub(crate) fn tight(width: usize, height: usize, pixel_bytes: usize) -> Self {
        Self {
            width,
            height,
            pixel_bytes,
            stride: width * pixel_bytes,
        }
    }

    /// A plane stored at `stride` bytes per row; a stride shorter than one
    /// row is impossible, so it is raised to the tight pitch.
    pub(crate) fn padded(width: usize, height: usize, pixel_bytes: usize, stride: usize) -> Self {
        Self {
            stride: stride.max(width * pixel_bytes),
            ..Self::tight(width, height, pixel_bytes)
        }
    }

    /// Bytes one row actually holds.
    pub(crate) fn row_bytes(&self) -> usize {
        self.width * self.pixel_bytes
    }

    /// Padding after each row (0 for a tight plane).
    pub(crate) fn padding_bytes(&self) -> usize {
        self.stride - self.row_bytes()
    }

    /// Address span of the whole plane. The last row has no trailing padding.
    pub(crate) fn span_bytes(&self) -> usize {
        if self.height == 0 {
            return 0;
        }
        (self.height - 1) * self.stride + self.row_bytes()
    }

    /// Bytes actually read by a full-plane pass (the padding is never read).
    pub(crate) fn live_bytes(&self) -> usize {
        self.row_bytes() * self.height
    }

    /// Address range a tile touches: from the first byte of its first row to
    /// the last byte of its last row. Intermediate rows contribute their
    /// padding to the span even though it is not read, which is exactly what
    /// the memory system (prefetch, DRAM row activation) sees.
    pub(crate) fn tile_span(&self, tile: TileRect) -> std::ops::Range<usize> {
        debug_assert!(tile.width > 0 && tile.height > 0);
        let start = tile.y * self.stride + tile.x * self.pixel_bytes;
        let end = (tile.bottom() - 1) * self.stride + (tile.x + tile.width) * self.pixel_bytes;
        start..end
    }

    /// Bytes a tile actually reads.
    pub(crate) fn tile_live_bytes(&self, tile: TileRect) -> usize {
        tile.width * tile.height * self.pixel_bytes
    }

    /// Address layout of one tile's source window over this plane, with the
    /// tile-local pitch aligned to `alignment` pixels (the segment's
    /// [`TileAlignment`]). The source rect is normally the grid's halo-expanded
    /// `input`; it must stay inside the plane.
    #[cfg_attr(not(test), allow(dead_code))]
    pub(crate) fn tile_layout(&self, source: TileRect, alignment: TileAlignment) -> TileLayout {
        debug_assert!(source.right() <= self.width && source.bottom() <= self.height);
        TileLayout::new(source, PlaneStride::padded(self.stride, self.pixel_bytes))
            .with_alignment(alignment)
    }

    /// Whether every tile row segment starts on an `align`-byte boundary, so
    /// a tile read never straddles a cache line at its start. Tiles start at
    /// multiples of `tile_width` (and rows at multiples of the stride), so it
    /// is enough that both pitches are aligned. For RAW16 (`pixel_bytes == 2`)
    /// a 64-byte line needs a 32-pixel tile width.
    pub(crate) fn tile_rows_aligned(&self, tile_width: usize, align: usize) -> bool {
        align != 0
            && self.stride.is_multiple_of(align)
            && (tile_width * self.pixel_bytes).is_multiple_of(align)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cell::{Cell, RefCell};

    /// Tight vs padded: padding is address span, never live bytes, and the
    /// last row carries no trailing padding.
    #[test]
    fn plane_layout_separates_span_from_live_bytes() {
        // 2592-pixel RAW16 rows: 5184 live bytes.
        let tight = PlaneLayout::tight(2592, 1940, 2);
        assert_eq!(tight.row_bytes(), 5184);
        assert_eq!(tight.padding_bytes(), 0);
        assert_eq!(tight.span_bytes(), tight.live_bytes());
        assert_eq!(tight.live_bytes(), 2592 * 1940 * 2);

        // A 4 KiB-aligned pitch wastes 3008 B per row of address span.
        let padded = PlaneLayout::padded(2592, 1940, 2, 8192);
        assert_eq!(padded.padding_bytes(), 8192 - 5184);
        assert_eq!(padded.live_bytes(), tight.live_bytes());
        assert_eq!(padded.span_bytes(), 1939 * 8192 + 5184);
        assert_eq!(padded.span_bytes() - padded.live_bytes(), 1939 * 3008);

        // A stride below one row is not a layout: it is raised to tight.
        assert_eq!(PlaneLayout::padded(2592, 1940, 2, 16), tight);
    }

    /// A partial tile on the last row still spans whole padded rows before it.
    #[test]
    fn tile_span_covers_partial_and_last_row_tiles() {
        let layout = PlaneLayout::padded(100, 10, 2, 256);
        let tile = TileRect {
            x: 40,
            y: 8,
            width: 20,
            height: 2,
        };
        assert_eq!(layout.tile_live_bytes(tile), 20 * 2 * 2);
        assert_eq!(
            layout.tile_span(tile),
            (8 * 256 + 40 * 2)..(9 * 256 + (40 + 20) * 2)
        );
        // A tight full-width band is one contiguous range.
        let tight = PlaneLayout::tight(100, 10, 2);
        let band = TileRect {
            x: 0,
            y: 3,
            width: 100,
            height: 4,
        };
        assert_eq!(tight.tile_span(band), (3 * 200)..(7 * 200));
        assert_eq!(tight.tile_span(band).len(), tight.tile_live_bytes(band));
    }

    /// Tile origins land on cache lines only for aligned pitches and widths.
    #[test]
    fn tile_rows_align_to_cache_lines_only_for_aligned_pitches() {
        let raw16 = PlaneLayout::padded(2592, 1940, 2, 5376); // 64-byte multiple
        assert!(raw16.tile_rows_aligned(32, 64)); // 32 px * 2 B = 64 B
        assert!(!raw16.tile_rows_aligned(24, 64)); // 48 B
        assert!(!raw16.tile_rows_aligned(32, 4096)); // 5376 is not 4 KiB aligned
        let page_aligned = PlaneLayout::padded(2592, 1940, 2, 8192);
        assert!(page_aligned.tile_rows_aligned(2048, 4096));
        assert!(!raw16.tile_rows_aligned(32, 0));
    }

    /// The plane's pitch is the tile's source pitch; the local pitch is
    /// aligned separately, so a padded camera row and a vector tile coexist.
    #[test]
    fn a_tile_layout_uses_the_plane_pitch_and_aligns_locally() {
        // 970 px of RAW16 content in 1280 px / 5120 B rows.
        let plane = PlaneLayout::padded(970, 10, 2, 5120);
        let grid = TileGrid::new(970, 10, 250, 4, 1);
        let tile = grid.tile(grid.columns() + 1).unwrap();
        let layout = plane.tile_layout(tile.input, TileAlignment::uniform(32));
        assert_eq!(layout.source_stride().row_bytes(), 5120);
        assert_eq!(layout.source_row_offset(0), tile.input.y * 5120);
        assert_eq!(
            layout.source_row_range(0).start,
            tile.input.y * 5120 + tile.input.x * 2
        );
        assert_eq!(layout.row_bytes(), tile.input.width * 2);
        // 32 px * 2 B = 64 B, so the local pitch is a cache line.
        assert_eq!(layout.local_stride() % 64, 0);
        assert!(layout.local_stride() >= layout.row_bytes());
        // A tight plane keeps the same tile windows without row padding.
        let tight = PlaneLayout::tight(970, 10, 2);
        assert_eq!(
            tight
                .tile_layout(tile.input, TileAlignment::NONE)
                .local_stride(),
            tile.input.width * 2
        );
    }

    // The hermetic CPU test backend. Upstream deprecated `ndarray` in favour
    // of `flex`, but `flex` is a different CubeCL backend and is not enabled
    // in this crate's burn dependency — not a drop-in for bit-identity tests.
    #[allow(deprecated)]
    fn cpu_device() -> Device {
        Device::ndarray()
    }

    fn frame(device: &Device, height: usize, width: usize) -> Tensor<4> {
        let values: Vec<f32> = (0..3 * height * width)
            .map(|index| (index as f32) * 0.125 - 7.0)
            .collect();
        Tensor::<4>::from_data(TensorData::new(values, [1, 3, height, width]), device)
    }

    /// The exactness contract: for a pointwise segment, every tiling of the
    /// frame produces the full-frame bytes.
    #[test]
    fn tiled_pointwise_segment_is_bit_identical_to_the_full_frame() {
        let device = cpu_device();
        for (height, width) in [(4, 4), (7, 5), (13, 6)] {
            let input = frame(&device, height, width);
            let segment = |tile: Tensor<4>| tile.mul_scalar(255.0).clamp(0.0, 255.0).floor();
            let full = segment(input.clone()).into_data();
            for (tile_width, tile_height) in [(1, 1), (2, 3), (4, 4), (5, 7), (64, 64)] {
                let grid = TileGrid::new(width, height, tile_width, tile_height, 0);
                let tiled = map_tiles(input.clone(), &grid, &segment).into_data();
                assert_eq!(
                    tiled, full,
                    "{height}x{width} tiled {tile_width}x{tile_height} differs"
                );
            }
        }
    }

    /// A multi-op chain is still one pointwise segment, and the stitching
    /// keeps the layout intact (TensorData equality covers shape and bytes).
    #[test]
    fn tiled_segment_keeps_the_layout_for_a_longer_chain() {
        let device = cpu_device();
        let input = frame(&device, 9, 11);
        let segment = |tile: Tensor<4>| {
            tile.mul_scalar(2.0)
                .add_scalar(1.0)
                .mul_scalar(0.5)
                .clamp(-4.0, 4.0)
                .neg()
        };
        let full = segment(input.clone()).into_data();
        let grid = TileGrid::new(11, 9, 3, 2, 0);
        let tiled = map_tiles(input, &grid, &segment).into_data();
        assert_eq!(tiled, full);
    }

    /// Runtime parameters stay live across tiles and frames: the segment reads
    /// the coefficient at every call, so a value changed between two runs shows
    /// up in the second run's tiles (no per-tile or per-frame cache).
    #[test]
    fn tiled_segment_reads_the_current_parameters() {
        let device = cpu_device();
        let input = frame(&device, 6, 5);
        let gain = Cell::new(2.0f32);
        let segment = |tile: Tensor<4>| tile.mul_scalar(gain.get());
        let grid = TileGrid::new(5, 6, 2, 2, 0);
        for value in [2.0f32, 0.5, -1.0] {
            gain.set(value);
            let tiled = map_tiles(input.clone(), &grid, &segment).into_data();
            let full = input.clone().mul_scalar(value).into_data();
            assert_eq!(tiled, full, "gain {value}");
        }
    }

    /// No config means the full-frame path: the segment runs exactly once over
    /// the whole tensor, and the plan reports no grid.
    #[test]
    fn a_plan_without_config_runs_the_segment_once() {
        let device = cpu_device();
        let input = frame(&device, 5, 7);
        let calls = Cell::new(0usize);
        let seen = RefCell::new(Vec::new());
        let segment = |tile: Tensor<4>| {
            calls.set(calls.get() + 1);
            seen.borrow_mut().push(tile.dims());
            tile.mul_scalar(2.0)
        };
        let plan = TilePlan::builder(7, 5).build();
        assert!(!plan.is_tiled());
        assert_eq!(plan.grid(), None);
        let output = plan.run(input.clone(), &segment);
        assert_eq!(calls.get(), 1);
        assert_eq!(seen.borrow().clone(), vec![[1, 3, 5, 7]]);
        assert_eq!(output.into_data(), input.mul_scalar(2.0).into_data());
    }

    /// With a config the same closure runs per tile and stitches back to the
    /// full-frame bytes: choosing tiled vs non-tiled never changes the ops.
    #[test]
    fn a_tiled_plan_matches_the_full_frame_bytes() {
        let device = cpu_device();
        for (height, width) in [(4, 4), (7, 5), (13, 6)] {
            let input = frame(&device, height, width);
            let segment = |tile: Tensor<4>| tile.mul_scalar(255.0).clamp(0.0, 255.0).floor();
            let full = TilePlan::full().run(input.clone(), &segment).into_data();
            for (tile_width, tile_height) in [(1, 1), (2, 3), (4, 4), (5, 7), (64, 64)] {
                let plan = TilePlan::builder(width, height)
                    .config(Some(TileConfig::new(tile_width, tile_height)))
                    .build();
                assert!(plan.is_tiled());
                assert_eq!(
                    plan.grid().map(TileGrid::len),
                    Some(plan.grid().unwrap().tiles().count())
                );
                let tiled = plan.run(input.clone(), &segment).into_data();
                assert_eq!(
                    tiled, full,
                    "{height}x{width} tiled {tile_width}x{tile_height}"
                );
            }
        }
    }

    /// The halo of the request reaches the plan's grid, and a neighborhood
    /// segment reads context outside its owned region.
    #[test]
    fn a_plan_carries_the_segment_halo_into_the_grid() {
        let plan = TilePlan::builder(10, 10)
            .config(Some(TileConfig::new(4, 4).with_halo(1)))
            .build();
        let grid = plan.grid().expect("tiled");
        assert_eq!(grid.halo(), 1);
        let interior = grid.tile(grid.columns() + 1).unwrap();
        assert!(interior.input.right() > interior.output.right());
        assert!(interior.input.bottom() > interior.output.bottom());
    }

    /// Every tile call sees the current frame's parameters, passed by
    /// reference rather than captured: changing the params between runs
    /// changes every tile of the next run, with no stale cache.
    #[test]
    fn a_tiled_plan_passes_the_current_parameters_to_every_tile() {
        let device = cpu_device();
        let input = frame(&device, 6, 5);
        let plan = TilePlan::builder(5, 6)
            .config(Some(TileConfig::new(2, 2)))
            .build();
        let tile_count = plan.grid().unwrap().len();
        let seen = RefCell::new(Vec::new());
        let segment = |tile: Tensor<4>, gain: &f32| {
            seen.borrow_mut().push(*gain);
            tile.mul_scalar(*gain)
        };
        for gain in [2.0f32, 0.5, -1.0] {
            seen.borrow_mut().clear();
            let tiled = plan.run_with(input.clone(), &gain, &segment).into_data();
            let full = input.clone().mul_scalar(gain).into_data();
            assert_eq!(tiled, full, "gain {gain}");
            assert_eq!(seen.borrow().len(), tile_count, "one call per tile");
            assert!(
                seen.borrow().iter().all(|value| *value == gain),
                "a tile saw a stale parameter: {:?}",
                seen.borrow()
            );
        }
    }

    /// A segment that reads whole vectors rejects a ragged last tile: the plan
    /// falls back to the full frame instead of handing it a short one.
    #[test]
    fn a_vector_segment_falls_back_when_the_remainder_is_short() {
        let vector = SegmentAlignment::vector(4);
        let ragged = TilePlan::builder(10, 8)
            .config(Some(TileConfig::new(4, 4)))
            .alignment(vector)
            .build();
        assert!(!ragged.is_tiled());
        assert_eq!(ragged.grid(), None);
        let exact = TilePlan::builder(12, 8)
            .config(Some(TileConfig::new(4, 4)))
            .alignment(vector)
            .build();
        assert!(exact.is_tiled());
        assert_eq!(exact.grid().unwrap().step_width(), 4);
    }

    /// The packed32 head/CFA segment needs an even remainder; an odd width
    /// stays full-frame.
    #[test]
    fn bayer_segments_reject_odd_extents() {
        let odd = TilePlan::builder(9, 8)
            .config(Some(TileConfig::new(4, 4)))
            .alignment(SegmentAlignment::BAYER)
            .build();
        assert!(!odd.is_tiled());
        let even = TilePlan::builder(10, 8)
            .config(Some(TileConfig::new(4, 4)))
            .alignment(SegmentAlignment::BAYER)
            .build();
        assert!(even.is_tiled());
        assert_eq!(even.grid().unwrap().remainder_width(), 2);
    }

    /// Cache-line alignment snaps the step (250 -> 256 for RAW16) so every tile
    /// origin starts a 64-byte line.
    #[test]
    fn cache_line_alignment_snaps_tile_origins_to_lines() {
        let plan = TilePlan::builder(2592, 100)
            .config(Some(TileConfig::new(250, 32)))
            .alignment(SegmentAlignment::cache_line(2))
            .build();
        let grid = plan.grid().expect("tiled");
        assert_eq!(grid.step_width(), 256);
        for tile in grid.tiles() {
            assert_eq!((tile.output.x * 2) % 64, 0);
        }
    }

    /// Alignment changes only where tile boundaries fall, never the bytes: the
    /// stitched result still equals the full-frame run.
    #[test]
    fn an_aligned_tiled_plan_matches_the_full_frame_bytes() {
        let device = cpu_device();
        for (height, width) in [(8, 10), (7, 13)] {
            let input = frame(&device, height, width);
            let segment = |tile: Tensor<4>| tile.mul_scalar(1.5).add_scalar(-2.0);
            let full = TilePlan::full().run(input.clone(), &segment).into_data();
            for alignment in [
                SegmentAlignment::BAYER,
                SegmentAlignment::cache_line(4),
                SegmentAlignment::vector(2),
            ] {
                let plan = TilePlan::builder(width, height)
                    .config(Some(TileConfig::new(4, 3)))
                    .alignment(alignment)
                    .build();
                if plan.is_tiled() {
                    assert_eq!(
                        plan.run(input.clone(), &segment).into_data(),
                        full,
                        "{height}x{width} with {alignment:?}"
                    );
                }
            }
        }
    }
}
