//! Backend-neutral tile geometry and the tile request configuration.
//!
//! Tiling splits a spatially uniform op run into regions small enough to stay
//! cache-resident, at the cost of halo overlap for neighborhood ops and
//! cross-tile accumulation for reductions. The geometry is pure `usize` math
//! over image planes, so every ISP engine (Burn, MNN, tract) can share it; the
//! engine-specific execution - slicing a tensor, running the segment, stitching
//! the owned regions - stays in the engine crate (Burn's is
//! `cam-burn/src/pipeline/tiling.rs`, documented in
//! `docs/performance/20261223-burn-tiled-execution-design.md`).
//!
//! This crate has no burn/wgpu dependency by design, so nothing here may touch
//! a tensor.

/// A rectangular region of an image plane, in pixels.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TileRect {
    pub x: usize,
    pub y: usize,
    pub width: usize,
    pub height: usize,
}

impl TileRect {
    /// One past the right edge.
    pub fn right(&self) -> usize {
        self.x + self.width
    }

    /// One past the bottom edge.
    pub fn bottom(&self) -> usize {
        self.y + self.height
    }
}

/// Alignment, in pixels, that tile geometry must respect on each axis.
///
/// A tile origin is always a multiple of the alignment, and a non-final tile
/// extent is a multiple as well: the step between origins is the requested
/// tile extent rounded up to the alignment. The final tile is the remainder
/// clamped to the image extent, so it can be narrower than the alignment when
/// the image itself is not a multiple - see [`TileGrid::remainder_width`].
///
/// A zero axis means "no constraint" and is stored as `1`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TileAlignment {
    pub x: usize,
    pub y: usize,
}

impl TileAlignment {
    /// No constraint: origins and extents may be any pixel.
    pub const NONE: TileAlignment = TileAlignment { x: 1, y: 1 };

    /// Alignment on each axis; a zero axis is clamped to `1`.
    pub fn new(x: usize, y: usize) -> Self {
        Self {
            x: x.max(1),
            y: y.max(1),
        }
    }

    /// The same alignment on both axes.
    pub fn uniform(alignment: usize) -> Self {
        Self::new(alignment, alignment)
    }

    /// Whether neither axis constrains the geometry.
    pub fn is_none(&self) -> bool {
        self.x <= 1 && self.y <= 1
    }

    /// `value` rounded up to the next multiple of `alignment` (a no-op for
    /// `alignment <= 1`).
    fn align_up(value: usize, alignment: usize) -> usize {
        if alignment <= 1 {
            return value;
        }
        value.div_ceil(alignment).saturating_mul(alignment)
    }
}

/// What a segment's ops require of the tile geometry beyond the halo.
///
/// `alignment` constrains tile origins and non-final tile extents.
/// `remainder` constrains the final, ragged tile: when the image extent is not
/// a multiple of the step, the last column/row is shorter, and a kernel that
/// reads whole vectors (or a 2x2 Bayer quad) cannot consume a short one. An
/// engine's tile plan checks the remainder before choosing the tiled path and
/// falls back to the full frame when it is not satisfied; a scalar/pointwise
/// kernel accepts any remainder.
///
/// Defaults: [`Self::SCALAR`] for pointwise work, [`Self::BAYER`] for the
/// packed32 head and CFA ops (even x/y for the 2x2 quad), [`Self::vector`] for
/// SIMD lanes, [`Self::cache_line`] for 64-byte-aligned origins.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct SegmentAlignment {
    pub alignment: TileAlignment,
    pub remainder: TileAlignment,
}

impl SegmentAlignment {
    /// Pointwise scalar work: no alignment constraint, any remainder.
    pub const SCALAR: Self = Self {
        alignment: TileAlignment::NONE,
        remainder: TileAlignment::NONE,
    };

    /// The packed32 head and CFA ops: even origins and extents for the 2x2
    /// Bayer quad (the packed32 head reads `W/2` i32 words, so an odd width
    /// has no whole word), and an even remainder.
    pub const BAYER: Self = Self {
        alignment: TileAlignment { x: 2, y: 2 },
        remainder: TileAlignment { x: 2, y: 2 },
    };

    /// A SIMD/vector kernel with `elements` lanes: origins and extents are a
    /// multiple of the lane count, including the remainder tile.
    pub fn vector(elements: usize) -> Self {
        let alignment = TileAlignment::uniform(elements);
        Self {
            alignment,
            remainder: alignment,
        }
    }

    /// Cache-line-friendly origins for `pixel_bytes`-byte pixels: a tile
    /// origin starts a 64-byte line. The element count is chosen so
    /// `elements * pixel_bytes` is a multiple of 64 (32 pixels for RAW16, 16
    /// for RGBA32, 64 for 3-byte RGB). A short remainder is fine - this is a
    /// performance constraint, not a correctness one.
    pub fn cache_line(pixel_bytes: usize) -> Self {
        let pixel_bytes = pixel_bytes.max(1);
        let elements = 64 / gcd(64, pixel_bytes);
        Self {
            alignment: TileAlignment::uniform(elements),
            remainder: TileAlignment::NONE,
        }
    }

    /// Override the remainder constraint.
    pub fn with_remainder(mut self, remainder: TileAlignment) -> Self {
        self.remainder = remainder;
        self
    }
}

impl Default for SegmentAlignment {
    fn default() -> Self {
        Self::SCALAR
    }
}

/// Greatest common divisor, used to size a cache-line alignment.
fn gcd(mut a: usize, mut b: usize) -> usize {
    while b != 0 {
        let rest = a % b;
        a = b;
        b = rest;
    }
    a
}

/// Row pitch of a source plane, with the element size needed to turn element
/// offsets into bytes.
///
/// A camera AHB and the staging buffer can pad rows - 970 px of content in a
/// 1280 px / 5120 B row - so a plane is addressed by its pitch, never by its
/// content width. `element_bytes` is the size of one sample (2 for RAW16, 4
/// for f32, 1 for a mask).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct PlaneStride {
    /// Distance between the starts of consecutive rows, in bytes.
    pub row_bytes: usize,
    /// Bytes per element.
    pub element_bytes: usize,
}

impl PlaneStride {
    /// A pitch from a row length in elements and the element size.
    pub fn tight(width_elems: usize, element_bytes: usize) -> Self {
        let element_bytes = element_bytes.max(1);
        Self::padded(width_elems.saturating_mul(element_bytes), element_bytes)
    }

    /// A pitch in bytes; the element size is clamped to at least 1.
    pub fn padded(row_bytes: usize, element_bytes: usize) -> Self {
        Self {
            row_bytes,
            element_bytes: element_bytes.max(1),
        }
    }

    /// Bytes between the starts of consecutive rows.
    pub fn row_bytes(&self) -> usize {
        self.row_bytes
    }

    /// Whole elements between rows (rounded down if the pitch is byte-padded).
    pub fn row_elems(&self) -> usize {
        self.row_bytes / self.element_bytes
    }

    /// Bytes per element.
    pub fn element_bytes(&self) -> usize {
        self.element_bytes
    }
}

/// Address layout of one tile's source window: a halo-expanded rect inside a
/// strided source plane, and the tile-local row pitch a kernel writes into.
///
/// The source rect is already clamped to the image by [`TileGrid`], so every
/// [`Self::source_row_range`] is in bounds. Rows are addressed with the source
/// pitch, never `width * element_bytes`: the halo's top rows are at their
/// absolute plane row, and a padded plane keeps its padding between rows. The
/// local pitch is tight by default and can be rounded up to a vector/cache-line
/// alignment; the padding after each row is never read or written.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TileLayout {
    source: TileRect,
    source_stride: PlaneStride,
    local_stride: usize,
}

impl TileLayout {
    /// A tight local layout for `source` rows addressed with `source_stride`.
    pub fn new(source: TileRect, source_stride: PlaneStride) -> Self {
        let row_bytes = source.width * source_stride.element_bytes;
        debug_assert!(source_stride.row_bytes >= row_bytes);
        Self {
            source,
            source_stride,
            local_stride: row_bytes,
        }
    }

    /// Round the local row pitch up to a multiple of `alignment` elements (the
    /// segment's [`TileAlignment`]); a no-op alignment keeps it tight.
    pub fn with_alignment(self, alignment: TileAlignment) -> Self {
        let align_bytes = alignment.x.max(1) * self.source_stride.element_bytes;
        let local = TileAlignment::align_up(self.row_bytes(), align_bytes);
        self.with_local_stride(local)
    }

    /// Set the local row pitch explicitly; a pitch shorter than one row is
    /// raised to the row length.
    pub fn with_local_stride(mut self, local_stride: usize) -> Self {
        self.local_stride = local_stride.max(self.row_bytes());
        self
    }

    /// The halo-expanded source window.
    pub fn source(&self) -> TileRect {
        self.source
    }

    /// The source plane pitch.
    pub fn source_stride(&self) -> PlaneStride {
        self.source_stride
    }

    /// Bytes per element.
    pub fn element_bytes(&self) -> usize {
        self.source_stride.element_bytes
    }

    /// Elements one tile row holds (the source window width).
    pub fn row_elems(&self) -> usize {
        self.source.width
    }

    /// Bytes copied per tile row.
    pub fn row_bytes(&self) -> usize {
        self.source.width * self.source_stride.element_bytes
    }

    /// The tile-local pitch, in bytes.
    pub fn local_stride(&self) -> usize {
        self.local_stride
    }

    /// The tile-local pitch, in elements (rounded down if not a whole number).
    pub fn local_stride_elems(&self) -> usize {
        self.local_stride / self.source_stride.element_bytes
    }

    /// Padding between one row's bytes and the next local row.
    pub fn local_padding_bytes(&self) -> usize {
        self.local_stride - self.row_bytes()
    }

    /// Bytes one local row spans, padding included.
    pub fn local_row_span(&self) -> usize {
        self.local_stride
    }

    /// Byte offset of `row` in the source plane. Row 0 is [`Self::source`]'s
    /// top, so halo rows are counted at their absolute plane row.
    pub fn source_row_offset(&self, row: usize) -> usize {
        (self.source.y + row) * self.source_stride.row_bytes
    }

    /// Byte range of one tile row in the source plane.
    pub fn source_row_range(&self, row: usize) -> std::ops::Range<usize> {
        let start = self.source_row_offset(row) + self.source.x * self.source_stride.element_bytes;
        start..start + self.row_bytes()
    }

    /// Byte range of one tile row in the local buffer.
    pub fn tile_row_range(&self, row: usize) -> std::ops::Range<usize> {
        let start = row * self.local_stride;
        start..start + self.row_bytes()
    }

    /// Source byte index of tile-local element `(x, y)`.
    pub fn source_index(&self, x: usize, y: usize) -> usize {
        self.source_row_offset(y) + (self.source.x + x) * self.source_stride.element_bytes
    }

    /// Local byte index of tile-local element `(x, y)`.
    pub fn tile_index(&self, x: usize, y: usize) -> usize {
        y * self.local_stride + x * self.source_stride.element_bytes
    }

    /// Address span of the source rows this tile reads.
    pub fn source_span(&self) -> usize {
        if self.source.height == 0 {
            return 0;
        }
        (self.source.height - 1) * self.source_stride.row_bytes + self.row_bytes()
    }

    /// Address span of the local tile buffer: every row at the local pitch,
    /// with the last row ending at its row bytes.
    pub fn total_span(&self) -> usize {
        if self.source.height == 0 {
            return 0;
        }
        (self.source.height - 1) * self.local_stride + self.row_bytes()
    }
}

/// One scheduled tile.
///
/// `output` is the region this tile owns and writes exactly once (output
/// regions partition the image); `input` is the region it reads, grown by the
/// grid's halo and clamped to the image. For pointwise work `input == output`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Tile {
    pub output: TileRect,
    pub input: TileRect,
}

/// A caller's tiling request for one segment: the tile extent plus the halo
/// the segment's ops need.
///
/// `halo` is a property of the *segment*, not of the engine: it is the sum of
/// the neighborhood radii of its ops (a 3x3 op contributes 1, a bilateral
/// `k/2`, wavelet 1 per level). A pointwise segment uses `halo == 0`.
/// `alignment` is the segment's origin/extent constraint (see
/// [`SegmentAlignment`] and [`TileAlignment`]).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TileConfig {
    pub width: usize,
    pub height: usize,
    pub halo: usize,
    pub alignment: TileAlignment,
}

impl TileConfig {
    /// A pointwise request (`halo == 0`, no alignment). Zero extents are
    /// clamped to 1 by [`Self::grid`] so the grid always terminates.
    pub fn new(width: usize, height: usize) -> Self {
        Self {
            width,
            height,
            halo: 0,
            alignment: TileAlignment::NONE,
        }
    }

    /// The same request with the segment's halo.
    pub fn with_halo(self, halo: usize) -> Self {
        Self { halo, ..self }
    }

    /// The same request with the segment's per-axis alignment.
    pub fn with_alignment(self, align_x: usize, align_y: usize) -> Self {
        self.with_tile_alignment(TileAlignment::new(align_x, align_y))
    }

    /// The same request with a typed alignment.
    pub fn with_tile_alignment(self, alignment: TileAlignment) -> Self {
        Self { alignment, ..self }
    }

    /// Parse a `WxH` tile extent. Both edges must be positive; anything else
    /// is rejected rather than silently clamped, so a typo falls back to the
    /// full-frame path instead of tiling with a nonsense extent.
    pub fn parse(value: &str) -> Option<Self> {
        let (width, height) = value.trim().split_once(['x', 'X'])?;
        let width = width.trim().parse::<usize>().ok()?;
        let height = height.trim().parse::<usize>().ok()?;
        (width > 0 && height > 0).then_some(Self::new(width, height))
    }

    /// Lay this request over a `width` x `height` image.
    pub fn grid(self, width: usize, height: usize) -> TileGrid {
        TileGrid::new(width, height, self.width, self.height, self.halo)
            .with_tile_alignment(self.alignment)
    }
}

/// The tile grid of a `width` x `height` image.
///
/// Tiles are laid out row-major from the top-left; the last column/row of the
/// grid is a partial tile whenever the extent does not divide evenly.
/// `halo` is the number of context pixels a neighborhood op needs on every
/// side of its output region; a pointwise op uses `halo == 0`.
///
/// The step between tile origins is the requested tile extent rounded up to
/// the grid's [`TileAlignment`], so every origin and every non-final extent is
/// a multiple of the alignment. The final tile is the remainder clamped to the
/// image extent and is allowed to be ragged: an image whose extent is not a
/// multiple of the step (an odd width, 970x1296) ends in a short tile that a
/// vector kernel must handle or the segment must be marked non-tileable
/// through [`SegmentAlignment::remainder`].
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TileGrid {
    width: usize,
    height: usize,
    tile_width: usize,
    tile_height: usize,
    halo: usize,
    alignment: TileAlignment,
}

impl TileGrid {
    /// Build a grid; a zero tile extent is clamped to 1 so the grid always
    /// terminates, and a zero image extent yields an empty grid.
    pub fn new(
        width: usize,
        height: usize,
        tile_width: usize,
        tile_height: usize,
        halo: usize,
    ) -> Self {
        Self {
            width,
            height,
            tile_width: tile_width.max(1),
            tile_height: tile_height.max(1),
            halo,
            alignment: TileAlignment::NONE,
        }
    }

    /// The same grid with origin/extent alignment constraints.
    pub fn with_tile_alignment(self, alignment: TileAlignment) -> Self {
        Self { alignment, ..self }
    }

    /// Image width.
    pub fn width(&self) -> usize {
        self.width
    }

    /// Image height.
    pub fn height(&self) -> usize {
        self.height
    }

    /// Requested tile width (at least 1, before alignment rounding).
    pub fn tile_width(&self) -> usize {
        self.tile_width
    }

    /// Requested tile height (at least 1, before alignment rounding).
    pub fn tile_height(&self) -> usize {
        self.tile_height
    }

    /// Context pixels around each output region.
    pub fn halo(&self) -> usize {
        self.halo
    }

    /// The origin/extent alignment constraints.
    pub fn alignment(&self) -> TileAlignment {
        self.alignment
    }

    /// Pixel step between tile origins on the x axis: the requested tile
    /// width rounded up to the x alignment.
    pub fn step_width(&self) -> usize {
        TileAlignment::align_up(self.tile_width, self.alignment.x)
    }

    /// Pixel step between tile origins on the y axis: the requested tile
    /// height rounded up to the y alignment.
    pub fn step_height(&self) -> usize {
        TileAlignment::align_up(self.tile_height, self.alignment.y)
    }

    /// The configuration this grid was built from.
    pub fn config(&self) -> TileConfig {
        TileConfig {
            width: self.tile_width,
            height: self.tile_height,
            halo: self.halo,
            alignment: self.alignment,
        }
    }

    /// Number of tile columns.
    pub fn columns(&self) -> usize {
        self.width.div_ceil(self.step_width())
    }

    /// Number of tile rows.
    pub fn rows(&self) -> usize {
        self.height.div_ceil(self.step_height())
    }

    /// Total number of tiles.
    pub fn len(&self) -> usize {
        self.columns() * self.rows()
    }

    /// Whether the image has no tiles.
    pub fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// The tile at row-major `index`, or `None` out of range.
    pub fn tile(&self, index: usize) -> Option<Tile> {
        if index >= self.len() {
            return None;
        }
        let columns = self.columns();
        let (column, row) = (index % columns, index / columns);
        let x = column * self.step_width();
        let y = row * self.step_height();
        let output = TileRect {
            x,
            y,
            width: self.step_width().min(self.width - x),
            height: self.step_height().min(self.height - y),
        };
        let input_x = x.saturating_sub(self.halo);
        let input_y = y.saturating_sub(self.halo);
        let input = TileRect {
            x: input_x,
            y: input_y,
            width: (output.right() + self.halo).min(self.width) - input_x,
            height: (output.bottom() + self.halo).min(self.height) - input_y,
        };
        Some(Tile { output, input })
    }

    /// Every tile in row-major order.
    pub fn tiles(&self) -> impl Iterator<Item = Tile> + '_ {
        (0..self.len()).filter_map(|index| self.tile(index))
    }

    /// Width of the last tile column (`0` for an empty image). It equals
    /// [`Self::step_width`] when the image width is an exact multiple and is
    /// shorter - ragged - otherwise.
    pub fn remainder_width(&self) -> usize {
        if self.width == 0 || self.height == 0 {
            return 0;
        }
        self.width - (self.columns() - 1) * self.step_width()
    }

    /// Height of the last tile row (`0` for an empty image).
    pub fn remainder_height(&self) -> usize {
        if self.width == 0 || self.height == 0 {
            return 0;
        }
        self.height - (self.rows() - 1) * self.step_height()
    }

    /// Whether the ragged remainder satisfies `remainder` on each axis, i.e.
    /// a kernel constrained to whole `remainder` units can consume the last
    /// tile. A zero remainder extent is trivially a multiple.
    pub fn respects_remainder(&self, remainder: TileAlignment) -> bool {
        self.remainder_width().is_multiple_of(remainder.x)
            && self.remainder_height().is_multiple_of(remainder.y)
    }

    /// Index of the tile whose output region contains `(x, y)`, or `None`
    /// outside the image. This is the mapping an output-space pass (the rotate
    /// tail) uses to decide which tile owns a destination pixel.
    pub fn tile_at(&self, x: usize, y: usize) -> Option<usize> {
        if x >= self.width || y >= self.height {
            return None;
        }
        Some((y / self.step_height()) * self.columns() + x / self.step_width())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every pixel belongs to exactly one output tile, and the input region of
    /// that tile contains it and stays inside the image. Alignment only moves
    /// tile boundaries, never the partition.
    #[test]
    fn output_tiles_partition_the_image() {
        for (width, height) in [(1, 1), (7, 5), (16, 9), (13, 17)] {
            for (tile_width, tile_height) in [(1, 1), (2, 3), (4, 4), (64, 64)] {
                for halo in [0, 1, 5] {
                    for align in [1, 2, 3, 8] {
                        let alignment = TileAlignment::uniform(align);
                        let grid = TileGrid::new(width, height, tile_width, tile_height, halo)
                            .with_tile_alignment(alignment);
                        assert_eq!(grid.len(), grid.tiles().count());
                        let mut coverage = vec![0u8; width * height];
                        for tile in grid.tiles() {
                            assert!(tile.output.width > 0 && tile.output.height > 0);
                            assert!(tile.input.width > 0 && tile.input.height > 0);
                            assert!(
                                tile.input.x <= tile.output.x
                                    && tile.input.y <= tile.output.y
                                    && tile.input.right() >= tile.output.right()
                                    && tile.input.bottom() >= tile.output.bottom(),
                                "input {:?} must contain output {:?}",
                                tile.input,
                                tile.output
                            );
                            assert!(tile.input.right() <= width && tile.input.bottom() <= height);
                            assert!(
                                tile.output.x.is_multiple_of(alignment.x)
                                    && tile.output.y.is_multiple_of(alignment.y),
                                "origin {:?} not aligned to {:?}",
                                tile.output,
                                alignment
                            );
                            if tile.output.right() < width {
                                assert!(
                                    tile.output.width.is_multiple_of(alignment.x),
                                    "non-final width {} not aligned to {}",
                                    tile.output.width,
                                    alignment.x
                                );
                            }
                            if tile.output.bottom() < height {
                                assert!(
                                    tile.output.height.is_multiple_of(alignment.y),
                                    "non-final height {} not aligned to {}",
                                    tile.output.height,
                                    alignment.y
                                );
                            }
                            for y in tile.output.y..tile.output.bottom() {
                                for x in tile.output.x..tile.output.right() {
                                    coverage[y * width + x] += 1;
                                }
                            }
                        }
                        assert!(
                            coverage.iter().all(|count| *count == 1),
                            "{width}x{height} tile {tile_width}x{tile_height} halo {halo} \
                             align {align} does not partition the image"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn halo_grows_the_read_region_only_inside_the_image() {
        let grid = TileGrid::new(10, 10, 4, 4, 1);
        // Interior tile (column 1, row 1): 1-pixel halo on every side.
        let interior = grid.tile(grid.columns() + 1).unwrap();
        assert_eq!(
            interior,
            Tile {
                output: TileRect {
                    x: 4,
                    y: 4,
                    width: 4,
                    height: 4
                },
                input: TileRect {
                    x: 3,
                    y: 3,
                    width: 6,
                    height: 6
                },
            }
        );
        // Corner tile: the halo is clamped at the image border.
        let corner = grid.tile(0).unwrap();
        assert_eq!(
            corner,
            Tile {
                output: TileRect {
                    x: 0,
                    y: 0,
                    width: 4,
                    height: 4
                },
                input: TileRect {
                    x: 0,
                    y: 0,
                    width: 5,
                    height: 5
                },
            }
        );
    }

    #[test]
    fn tile_at_maps_every_pixel_to_its_owner() {
        let grid = TileGrid::new(9, 7, 3, 2, 1);
        for y in 0..7 {
            for x in 0..9 {
                let index = grid.tile_at(x, y).expect("inside the image");
                let output = grid.tile(index).unwrap().output;
                assert!(
                    x >= output.x && x < output.right() && y >= output.y && y < output.bottom(),
                    "({x},{y}) not in {:?}",
                    output
                );
            }
        }
        assert_eq!(grid.tile_at(9, 0), None);
        assert_eq!(grid.tile_at(0, 7), None);
    }

    #[test]
    fn a_tile_larger_than_the_image_is_one_tile() {
        let grid = TileGrid::new(5, 3, 64, 64, 0);
        assert_eq!(grid.len(), 1);
        assert_eq!(
            grid.tile(0).unwrap(),
            Tile {
                output: TileRect {
                    x: 0,
                    y: 0,
                    width: 5,
                    height: 3
                },
                input: TileRect {
                    x: 0,
                    y: 0,
                    width: 5,
                    height: 3
                },
            }
        );
        assert_eq!(grid.tile(1), None);
    }

    #[test]
    fn a_zero_image_extent_has_no_tiles() {
        for (width, height) in [(0, 5), (5, 0), (0, 0)] {
            let grid = TileGrid::new(width, height, 4, 4, 0);
            assert!(grid.is_empty());
            assert_eq!(grid.tiles().count(), 0);
            assert_eq!(grid.tile_at(0, 0), None);
        }
    }

    /// The last column and row are partial tiles when the extent does not
    /// divide evenly; the corner is partial in both axes.
    #[test]
    fn the_last_column_and_row_are_partial_tiles() {
        let grid = TileGrid::new(10, 7, 4, 3, 0);
        assert_eq!((grid.columns(), grid.rows()), (3, 3));
        let last_column = grid.tile(2).unwrap().output;
        assert_eq!((last_column.x, last_column.width), (8, 2));
        let last_row = grid.tile(6).unwrap().output;
        assert_eq!((last_row.y, last_row.height), (6, 1));
        let corner = grid.tile(8).unwrap().output;
        assert_eq!((corner.width, corner.height), (2, 1));
    }

    #[test]
    fn parse_tile_size_accepts_positive_extents_only() {
        assert_eq!(
            TileConfig::parse("512x256"),
            Some(TileConfig::new(512, 256))
        );
        assert_eq!(
            TileConfig::parse(" 128 X 64 "),
            Some(TileConfig::new(128, 64))
        );
        assert_eq!(TileConfig::parse("8x8"), Some(TileConfig::new(8, 8)));
        assert_eq!(TileConfig::parse(""), None);
        assert_eq!(TileConfig::parse("512"), None);
        assert_eq!(TileConfig::parse("512x"), None);
        assert_eq!(TileConfig::parse("0x64"), None);
        assert_eq!(TileConfig::parse("64x0"), None);
        assert_eq!(TileConfig::parse("-4x8"), None);
        assert_eq!(TileConfig::parse("a x b"), None);
    }

    /// The config carries the segment's halo into the grid, and the grid can
    /// hand its request back unchanged.
    #[test]
    fn config_round_trips_through_the_grid() {
        let config = TileConfig::new(4, 3).with_halo(2);
        let grid = config.grid(13, 11);
        assert_eq!(grid.config(), config);
        assert_eq!((grid.width(), grid.height()), (13, 11));
        assert_eq!((grid.tile_width(), grid.tile_height()), (4, 3));
        assert_eq!(grid.halo(), 2);
    }

    /// Alignment is part of the request, so it round-trips too, and the step
    /// is the requested extent rounded up.
    #[test]
    fn config_round_trips_with_alignment() {
        let config = TileConfig::new(4, 3).with_halo(2).with_alignment(8, 4);
        let grid = config.grid(13, 11);
        assert_eq!(grid.config(), config);
        assert_eq!(grid.alignment(), TileAlignment::new(8, 4));
        assert_eq!((grid.step_width(), grid.step_height()), (8, 4));
        assert_eq!((grid.tile_width(), grid.tile_height()), (4, 3));
    }

    /// Origins and non-final extents snap to the alignment; the step is the
    /// requested extent rounded up.
    #[test]
    fn alignment_snaps_origins_and_non_final_extents() {
        let alignment = TileAlignment::uniform(4);
        let grid = TileGrid::new(100, 53, 10, 9, 0).with_tile_alignment(alignment);
        assert_eq!((grid.step_width(), grid.step_height()), (12, 12));
        for tile in grid.tiles() {
            assert!(tile.output.x.is_multiple_of(4));
            assert!(tile.output.y.is_multiple_of(4));
            if tile.output.right() < 100 {
                assert!(tile.output.width.is_multiple_of(4));
            }
            if tile.output.bottom() < 53 {
                assert!(tile.output.height.is_multiple_of(4));
            }
        }
    }

    /// The alignment can be larger than the requested tile and the image: the
    /// grid then has one tile, clamped to the image, and never exceeds it.
    #[test]
    fn alignment_larger_than_the_image_still_covers_it_once() {
        let grid = TileGrid::new(5, 3, 2, 2, 0).with_tile_alignment(TileAlignment::uniform(64));
        assert_eq!(grid.len(), 1);
        assert_eq!(grid.step_width(), 64);
        let tile = grid.tile(0).unwrap().output;
        assert_eq!((tile.x, tile.y, tile.width, tile.height), (0, 0, 5, 3));
        assert_eq!(grid.remainder_width(), 5);
    }

    /// 970x1296 is a real frame size; a 100-px tile snapped to 64 gives a
    /// 128-px step and a short last column/row. The remainder is ragged, so a
    /// 64-lane vector segment would have to reject the grid while a 2-lane
    /// Bayer-capable one accepts it.
    #[test]
    fn an_image_extent_that_is_not_a_multiple_leaves_a_ragged_tile() {
        let grid =
            TileGrid::new(970, 1296, 100, 100, 0).with_tile_alignment(TileAlignment::uniform(64));
        assert_eq!(grid.step_width(), 128);
        assert_eq!(grid.columns(), 970usize.div_ceil(128));
        assert_eq!(grid.remainder_width(), 970 - 7 * 128);
        assert_eq!(grid.remainder_height(), 1296 - 10 * 128);
        let last = grid.tile(grid.columns() - 1).unwrap().output;
        assert_eq!(last.x, 7 * 128);
        assert_eq!((last.width, last.right()), (74, 970));
        assert!(!grid.respects_remainder(TileAlignment::uniform(64)));
        assert!(grid.respects_remainder(TileAlignment::uniform(2)));
    }

    /// An odd image extent leaves an odd remainder: the 2x2 Bayer quad (and
    /// the packed32 head's W/2 words) cannot consume it.
    #[test]
    fn bayer_alignment_rejects_an_odd_remainder() {
        let bayer = SegmentAlignment::BAYER;
        let even = TileGrid::new(10, 8, 4, 4, 0).with_tile_alignment(bayer.alignment);
        assert_eq!(even.remainder_width(), 2);
        assert!(even.respects_remainder(bayer.remainder));
        let odd = TileGrid::new(9, 8, 4, 4, 0).with_tile_alignment(bayer.alignment);
        assert_eq!(odd.remainder_width(), 1);
        assert!(!odd.respects_remainder(bayer.remainder));
    }

    /// Cache-line alignment is sized so `elements * pixel_bytes` is a whole
    /// 64-byte line; it tolerates a short remainder.
    #[test]
    fn cache_line_alignment_covers_a_64_byte_line() {
        assert_eq!(
            SegmentAlignment::cache_line(2).alignment,
            TileAlignment::uniform(32)
        );
        assert_eq!(
            SegmentAlignment::cache_line(4).alignment,
            TileAlignment::uniform(16)
        );
        assert_eq!(
            SegmentAlignment::cache_line(1).alignment,
            TileAlignment::uniform(64)
        );
        assert_eq!(
            SegmentAlignment::cache_line(3).alignment,
            TileAlignment::uniform(64)
        );
        assert_eq!(
            SegmentAlignment::cache_line(0).alignment,
            TileAlignment::uniform(64)
        );
        assert!(SegmentAlignment::cache_line(2).remainder.is_none());
        assert_eq!(
            SegmentAlignment::vector(4).remainder,
            TileAlignment::uniform(4)
        );
        assert_eq!(SegmentAlignment::default(), SegmentAlignment::SCALAR);
    }

    /// A zero image extent stays empty under alignment, and the remainder
    /// helpers do not panic.
    #[test]
    fn a_zero_image_extent_stays_empty_with_alignment() {
        for (width, height) in [(0, 5), (5, 0), (0, 0)] {
            let grid = TileGrid::new(width, height, 4, 4, 1)
                .with_tile_alignment(TileAlignment::uniform(64));
            assert!(grid.is_empty());
            assert_eq!(grid.tiles().count(), 0);
            assert_eq!(grid.tile_at(0, 0), None);
            assert_eq!((grid.remainder_width(), grid.remainder_height()), (0, 0));
            assert!(grid.respects_remainder(TileAlignment::uniform(2)));
        }
    }

    /// Alignment moves the origin but not the halo: an aligned interior tile
    /// still reads exactly `halo` context pixels on every side.
    #[test]
    fn alignment_interacts_with_halo_without_growing_the_owned_region() {
        let grid = TileGrid::new(50, 50, 6, 6, 3).with_tile_alignment(TileAlignment::uniform(4));
        assert_eq!(grid.step_width(), 8);
        let interior = grid.tile(grid.columns() + 1).unwrap();
        assert_eq!(interior.output.x, 8);
        assert_eq!(interior.output.width, 8);
        assert_eq!(interior.input.x, 5);
        assert_eq!(interior.input.right(), 19);
        for tile in grid.tiles() {
            assert!(tile.input.x <= tile.output.x);
            assert!(tile.input.right() >= tile.output.right());
            assert!(tile.input.right() <= 50 && tile.input.bottom() <= 50);
        }
    }

    /// Rows are addressed by the source pitch, not by the content width: a
    /// halo row keeps its absolute plane row and a padded plane keeps its
    /// padding between rows.
    #[test]
    fn plane_stride_addresses_rows_by_pitch() {
        let source = TileRect {
            x: 2,
            y: 1,
            width: 4,
            height: 3,
        };
        let padded = TileLayout::new(source, PlaneStride::padded(16, 2));
        assert_eq!(padded.source_row_offset(0), 16);
        assert_eq!(padded.source_row_offset(2), 3 * 16);
        assert_eq!(padded.source_row_range(0), 16 + 4..16 + 4 + 8);
        assert_eq!(padded.source_index(3, 2), 3 * 16 + 4 + 6);
        assert_eq!(padded.source_span(), 2 * 16 + 8);

        let tight = TileLayout::new(source, PlaneStride::tight(4, 2));
        assert_eq!(tight.source_stride().row_bytes(), 8);
        // Row 0 is the window's top, which sits at plane row `source.y == 1`,
        // so local row 2 is plane row 3 - the offset uses the absolute row.
        assert_eq!(tight.source_row_offset(2), (1 + 2) * 8);
        assert_eq!(tight.source_span(), 2 * 8 + 8);
    }

    /// A source pitch that is not a multiple of the tile width is normal; the
    /// local pitch is a separate alignment knob and never changes the source.
    #[test]
    fn a_source_pitch_need_not_be_a_multiple_of_the_tile_width() {
        let source = TileRect {
            x: 0,
            y: 0,
            width: 5,
            height: 4,
        };
        let layout = TileLayout::new(source, PlaneStride::padded(8, 1));
        assert_eq!(layout.row_bytes(), 5);
        assert_eq!(layout.source_span(), 3 * 8 + 5);

        let aligned = layout.with_alignment(TileAlignment::uniform(8));
        assert_eq!(aligned.local_stride(), 8);
        assert_eq!(aligned.local_stride_elems(), 8);
        assert_eq!(aligned.local_padding_bytes(), 3);
        assert_eq!(aligned.local_row_span(), 8);
        assert_eq!(aligned.total_span(), 3 * 8 + 5);
        assert_eq!(aligned.tile_row_range(0), 0..5);
        assert_eq!(aligned.tile_row_range(3), 24..29);
        // A local pitch shorter than the row is not a layout.
        assert_eq!(layout.with_local_stride(1).local_stride(), 5);
    }

    /// A zero-height window has no span, and element sizes below 1 are clamped.
    #[test]
    fn a_zero_height_tile_has_no_span() {
        let source = TileRect {
            x: 0,
            y: 0,
            width: 4,
            height: 0,
        };
        let layout = TileLayout::new(source, PlaneStride::padded(8, 0));
        assert_eq!(layout.element_bytes(), 1);
        assert_eq!(layout.row_bytes(), 4);
        assert_eq!(layout.total_span(), 0);
        assert_eq!(layout.source_span(), 0);

        // A zero-width window has no row to copy either.
        let empty = TileRect {
            x: 0,
            y: 0,
            width: 0,
            height: 3,
        };
        let layout = TileLayout::new(empty, PlaneStride::padded(8, 2));
        assert_eq!(layout.row_bytes(), 0);
        assert_eq!(layout.local_stride(), 0);
        assert_eq!(layout.total_span(), 0);
        assert_eq!(layout.tile_row_range(1), 0..0);
    }

    /// Read each tile's halo rows through its local layout, then stitch the
    /// owned region back: a padded source reproduces the logical full frame
    /// exactly once, for a ragged last tile and an aligned local pitch.
    #[test]
    fn a_padded_source_round_trips_through_tile_layout() {
        let (width, height, stride) = (10usize, 7usize, 13usize);
        let source: Vec<u8> = (0..stride * height + width)
            .map(|index| (index % 251) as u8)
            .collect();
        let mut reference = Vec::with_capacity(width * height);
        for y in 0..height {
            for x in 0..width {
                reference.push(source[y * stride + x]);
            }
        }

        let grid =
            TileGrid::new(width, height, 4, 3, 1).with_tile_alignment(TileAlignment::uniform(2));
        let plane = PlaneStride::padded(stride, 1);
        let mut stitched = vec![u8::MAX; width * height];
        let mut covered = vec![0u8; width * height];
        for tile in grid.tiles() {
            let layout =
                TileLayout::new(tile.input, plane).with_alignment(TileAlignment::uniform(2));
            assert!(layout.local_stride().is_multiple_of(2));
            let mut local = vec![0u8; layout.total_span()];
            for row in 0..tile.input.height {
                local[layout.tile_row_range(row)]
                    .copy_from_slice(&source[layout.source_row_range(row)]);
            }
            for y in tile.output.y..tile.output.bottom() {
                for x in tile.output.x..tile.output.right() {
                    let value = local[layout.tile_index(x - tile.input.x, y - tile.input.y)];
                    stitched[y * width + x] = value;
                    covered[y * width + x] += 1;
                }
            }
        }
        assert!(covered.iter().all(|count| *count == 1));
        assert_eq!(stitched, reference);
    }
}
