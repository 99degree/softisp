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
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TileConfig {
    pub width: usize,
    pub height: usize,
    pub halo: usize,
}

impl TileConfig {
    /// A pointwise request (`halo == 0`). Zero extents are clamped to 1 by
    /// [`Self::grid`] so the grid always terminates.
    pub fn new(width: usize, height: usize) -> Self {
        Self {
            width,
            height,
            halo: 0,
        }
    }

    /// The same request with the segment's halo.
    pub fn with_halo(self, halo: usize) -> Self {
        Self { halo, ..self }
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
    }
}

/// The tile grid of a `width` x `height` image.
///
/// Tiles are laid out row-major from the top-left; the last column/row of the
/// grid is a partial tile whenever the extent does not divide evenly.
/// `halo` is the number of context pixels a neighborhood op needs on every
/// side of its output region; a pointwise op uses `halo == 0`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct TileGrid {
    width: usize,
    height: usize,
    tile_width: usize,
    tile_height: usize,
    halo: usize,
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
        }
    }

    /// Image width.
    pub fn width(&self) -> usize {
        self.width
    }

    /// Image height.
    pub fn height(&self) -> usize {
        self.height
    }

    /// Requested tile width (at least 1).
    pub fn tile_width(&self) -> usize {
        self.tile_width
    }

    /// Requested tile height (at least 1).
    pub fn tile_height(&self) -> usize {
        self.tile_height
    }

    /// Context pixels around each output region.
    pub fn halo(&self) -> usize {
        self.halo
    }

    /// The configuration this grid was built from.
    pub fn config(&self) -> TileConfig {
        TileConfig {
            width: self.tile_width,
            height: self.tile_height,
            halo: self.halo,
        }
    }

    /// Number of tile columns.
    pub fn columns(&self) -> usize {
        self.width.div_ceil(self.tile_width)
    }

    /// Number of tile rows.
    pub fn rows(&self) -> usize {
        self.height.div_ceil(self.tile_height)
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

    /// Every tile in row-major order.
    pub fn tiles(&self) -> impl Iterator<Item = Tile> + '_ {
        (0..self.len()).filter_map(|index| self.tile(index))
    }

    /// Index of the tile whose output region contains `(x, y)`, or `None`
    /// outside the image. This is the mapping an output-space pass (the rotate
    /// tail) uses to decide which tile owns a destination pixel.
    pub fn tile_at(&self, x: usize, y: usize) -> Option<usize> {
        if x >= self.width || y >= self.height {
            return None;
        }
        Some((y / self.tile_height) * self.columns() + x / self.tile_width)
    }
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
}
