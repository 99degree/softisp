//! Tile geometry and the tile/stitch contract for a tiled Burn execution.
//!
//! The runtime graph replays one full-frame dispatch per lowered op, so every
//! intermediate is a multi-MB DRAM round trip. Tiling splits a spatially
//! uniform op run into regions small enough to stay cache-resident, at the
//! cost of halo overlap for neighborhood ops and cross-tile accumulation for
//! reductions. This module owns the geometry ([`TileGrid`]) and the exact
//! assemble contract ([`map_tiles`]); the tileability classification, the
//! traffic estimate and the architecture live in
//! `docs/performance/20261223-burn-tiled-execution-design.md`.

use super::*;

/// A rectangular region of an image plane, in pixels.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct TileRect {
    pub(crate) x: usize,
    pub(crate) y: usize,
    pub(crate) width: usize,
    pub(crate) height: usize,
}

impl TileRect {
    pub(crate) fn right(&self) -> usize {
        self.x + self.width
    }

    pub(crate) fn bottom(&self) -> usize {
        self.y + self.height
    }
}

/// One scheduled tile.
///
/// `output` is the region this tile owns and writes exactly once (output
/// regions partition the image); `input` is the region it reads, grown by the
/// grid's halo and clamped to the image. For pointwise work `input == output`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct Tile {
    pub(crate) output: TileRect,
    pub(crate) input: TileRect,
}

/// The tile grid of a `width` x `height` image.
///
/// Tiles are laid out row-major from the top-left; the last column/row of the
/// grid is a partial tile whenever the extent does not divide evenly.
/// `halo` is the number of context pixels a neighborhood op needs on every
/// side of its output region; a pointwise op uses `halo == 0`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct TileGrid {
    width: usize,
    height: usize,
    tile_width: usize,
    tile_height: usize,
    halo: usize,
}

impl TileGrid {
    /// Build a grid; a zero tile extent is clamped to 1 so the grid always
    /// terminates, and a zero image extent yields an empty grid.
    pub(crate) fn new(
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
        }
    }

    pub(crate) fn columns(&self) -> usize {
        self.width.div_ceil(self.tile_width)
    }

    pub(crate) fn rows(&self) -> usize {
        self.height.div_ceil(self.tile_height)
    }

    pub(crate) fn len(&self) -> usize {
        self.columns() * self.rows()
    }

    pub(crate) fn is_empty(&self) -> bool {
        self.len() == 0
    }

    /// The tile at row-major `index`, or `None` out of range.
    pub(crate) fn tile(&self, index: usize) -> Option<Tile> {
        if index >= self.len() {
            return None;
        }
        let columns = self.columns();
        let (column, row) = (index % columns, index / columns);
        let x = column * self.tile_width;
        let y = row * self.tile_height;
        let output = TileRect {
            x,
            y,
            width: self.tile_width.min(self.width - x),
            height: self.tile_height.min(self.height - y),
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

    pub(crate) fn tiles(&self) -> impl Iterator<Item = Tile> + '_ {
        (0..self.len()).filter_map(|index| self.tile(index))
    }

    /// Index of the tile whose output region contains `(x, y)`, or `None`
    /// outside the image. This is the mapping an output-space pass (the rotate
    /// tail) uses to decide which tile owns a destination pixel.
    pub(crate) fn tile_at(&self, x: usize, y: usize) -> Option<usize> {
        if x >= self.width || y >= self.height {
            return None;
        }
        Some((y / self.tile_height) * self.columns() + x / self.tile_width)
    }
}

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
pub(crate) fn map_tiles(
    tensor: Tensor<4>,
    grid: &TileGrid,
    segment: &impl Fn(Tensor<4>) -> Tensor<4>,
) -> Tensor<4> {
    let [batch, channels, height, width] = tensor.dims();
    debug_assert_eq!((width, height), (grid.width, grid.height));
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

/// Byte layout of one image plane: `width` pixels of `pixel_bytes` each,
/// stored once every `stride` bytes.
///
/// The camera AHB's row pitch is a gralloc property, not a frame property:
/// `AImage_getPlaneRowStride` reports it and nothing in the app can change it
/// (`anw/src/camera/mod.rs` only reads it). The Burn input staging already
/// strips it once per frame (a row-by-row copy into a tight buffer, or the
/// GPU de-interleave shader), so tiles read a tight pitch today. This type
/// keeps the padded case addressable for the direct-AHB path and quantifies
/// the waste.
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

/// Parse a `WxH` tile extent. Both edges must be positive; anything else is
/// rejected rather than silently clamped, so a typo falls back to full frame.
pub(crate) fn parse_tile_size(value: &str) -> Option<(usize, usize)> {
    let (width, height) = value.trim().split_once(['x', 'X'])?;
    let width = width.trim().parse::<usize>().ok()?;
    let height = height.trim().parse::<usize>().ok()?;
    (width > 0 && height > 0).then_some((width, height))
}

/// The configured tile grid for a frame, or `None` for the full-frame path.
///
/// Read per call (once per frame) rather than cached: the override is a debug
/// knob and a cached value would outlive a test that toggles it.
pub(crate) fn configured_tile_grid(width: usize, height: usize) -> Option<TileGrid> {
    let value = std::env::var(TILE_ENV).ok()?;
    let (tile_width, tile_height) = parse_tile_size(&value)?;
    Some(TileGrid::new(width, height, tile_width, tile_height, 0))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Every pixel belongs to exactly one output tile, and the input region of
    /// that tile contains it and stays inside the image.
    #[test]
    fn output_tiles_partition_the_image() {
        for (width, height) in [(1, 1), (7, 5), (16, 9), (13, 17)] {
            for (tile_width, tile_height) in [(1, 1), (2, 3), (4, 4), (64, 64)] {
                for halo in [0, 1, 5] {
                    let grid = TileGrid::new(width, height, tile_width, tile_height, halo);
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
                        for y in tile.output.y..tile.output.bottom() {
                            for x in tile.output.x..tile.output.right() {
                                coverage[y * width + x] += 1;
                            }
                        }
                    }
                    assert!(
                        coverage.iter().all(|count| *count == 1),
                        "{width}x{height} tile {tile_width}x{tile_height} halo {halo} \
                         does not partition the image"
                    );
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

    #[test]
    fn parse_tile_size_accepts_positive_extents_only() {
        assert_eq!(parse_tile_size("512x256"), Some((512, 256)));
        assert_eq!(parse_tile_size(" 128 X 64 "), Some((128, 64)));
        assert_eq!(parse_tile_size("8x8"), Some((8, 8)));
        assert_eq!(parse_tile_size(""), None);
        assert_eq!(parse_tile_size("512"), None);
        assert_eq!(parse_tile_size("512x"), None);
        assert_eq!(parse_tile_size("0x64"), None);
        assert_eq!(parse_tile_size("64x0"), None);
        assert_eq!(parse_tile_size("-4x8"), None);
        assert_eq!(parse_tile_size("a x b"), None);
    }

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
        let device = Device::ndarray();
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
        let device = Device::ndarray();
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
        let device = Device::ndarray();
        let input = frame(&device, 6, 5);
        let gain = std::cell::Cell::new(2.0f32);
        let segment = |tile: Tensor<4>| tile.mul_scalar(gain.get());
        let grid = TileGrid::new(5, 6, 2, 2, 0);
        for value in [2.0f32, 0.5, -1.0] {
            gain.set(value);
            let tiled = map_tiles(input.clone(), &grid, &segment).into_data();
            let full = input.clone().mul_scalar(value).into_data();
            assert_eq!(tiled, full, "gain {value}");
        }
    }
}
