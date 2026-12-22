//! Presentation of processed frames into an `ANativeWindow`.
//!
//! The window buffer is locked, filled with the ISP's BGRA output, and posted.
//! Scaling is nearest-neighbour: preview is a live view, and a nearest-neighbour
//! blit costs a fraction of a resample while staying trivially correct for
//! arbitrary aspect ratios. When the source's channel order already matches
//! the locked window format the pixels are copied word-wise instead of
//! converted (see [`PixelOrder`]).

use android_activity::ndk::hardware_buffer_format::HardwareBufferFormat;
use android_activity::ndk::native_window::NativeWindow;

/// The NDK's `ARect`, which is what `NativeWindow::lock` expects for its
/// dirty-bounds argument.
type Rect = android_activity::ndk_sys::ARect;

/// Bytes per pixel in the `R8G8B8A8_UNORM` buffer the window is configured for.
const BYTES_PER_PIXEL: usize = 4;

/// Byte order of one 4-byte RGB display pixel.
///
/// `AHardwareBuffer` has no BGRA format: an `R8G8B8A8_UNORM` allocation is
/// always `R,G,B,A` in memory. The ISP display pack, however, emits
/// little-endian BGRA words, so the source order belongs to the producer, not
/// to the buffer it lands in.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PixelOrder {
    /// Bytes `R,G,B,A`.
    Rgba,
    /// Bytes `B,G,R,A`.
    Bgra,
}

/// What the blit does to one source pixel before it lands in the window.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum PixelCopy {
    /// Source and window share a byte order: copy the 4-byte word unchanged.
    SameOrder,
    /// BGRA source into an RGBA window: swap R and B, force opaque alpha.
    SwapRedBlue,
    /// The window format is not a 4-byte RGBA-order format: keep the legacy
    /// byte-wise RGBA write.
    Unknown,
}

/// Decide the per-pixel copy from the source order and the locked window
/// format.
///
/// The window is configured `R8G8B8A8_UNORM`, but the locked format is the
/// platform's answer, and only the source can be BGRA. `Unknown` keeps the
/// legacy byte path for every format this decision does not understand, so a
/// device that ignores the geometry request behaves exactly as before.
fn pixel_copy(src: PixelOrder, dst: HardwareBufferFormat) -> PixelCopy {
    match dst {
        HardwareBufferFormat::R8G8B8A8_UNORM | HardwareBufferFormat::R8G8B8X8_UNORM => match src {
            PixelOrder::Rgba => PixelCopy::SameOrder,
            PixelOrder::Bgra => PixelCopy::SwapRedBlue,
        },
        _ => PixelCopy::Unknown,
    }
}

/// One destination word for a little-endian source word under `copy`.
fn convert_word(word: u32, copy: PixelCopy) -> u32 {
    const OPAQUE: u32 = 0xFF00_0000;
    match copy {
        // No conversion at all: the caller declared the source already in the
        // window's order, alpha included.
        PixelCopy::SameOrder => word,
        // word is A,R,G,B from the most significant byte down.
        PixelCopy::SwapRedBlue => {
            OPAQUE
                | (word & 0x0000_FF00)
                | ((word >> 16) & 0x0000_00FF)
                | ((word & 0x0000_00FF) << 16)
        }
        PixelCopy::Unknown => word,
    }
}

/// Nearest-neighbour source index, stepped without a per-pixel division.
///
/// Yields exactly `floor(i * src_len / dst_len)` for `i = 0..dst_len`, the
/// mapping the blit used to recompute with a multiply and a divide per pixel.
struct NearestIndex {
    index: usize,
    acc: usize,
    src_len: usize,
    dst_len: usize,
}

impl NearestIndex {
    fn new(src_len: usize, dst_len: usize) -> Self {
        Self {
            index: 0,
            acc: 0,
            src_len,
            dst_len,
        }
    }

    fn next_index(&mut self) -> usize {
        let index = self.index;
        self.acc += self.src_len;
        while self.acc >= self.dst_len {
            self.acc -= self.dst_len;
            self.index += 1;
        }
        index
    }
}

/// A window configured for RGBA8888 buffers.
pub struct WindowTarget<'a> {
    window: &'a NativeWindow,
}

/// Where a source frame lands in the window buffer.
///
/// Both axes used to be mapped independently (`x * src_w / dst_w`,
/// `y * src_h / dst_h`), which stretches any frame whose aspect differs from
/// the surface's. A 4:3 sensor frame on a 1080x2264 portrait surface came out
/// 2.8x too tall. The frame now keeps its aspect and the leftover area is
/// painted black — the same letterbox a camera app shows.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct Viewport {
    left: usize,
    top: usize,
    width: usize,
    height: usize,
}

impl Viewport {
    /// Largest `src_w`×`src_h`-shaped rectangle that fits in `dst_w`×`dst_h`.
    fn fit(dst_w: usize, dst_h: usize, src_w: usize, src_h: usize) -> Self {
        if dst_w == 0 || dst_h == 0 || src_w == 0 || src_h == 0 {
            return Self {
                left: 0,
                top: 0,
                width: 0,
                height: 0,
            };
        }
        // Compare as a ratio to avoid overflowing on huge dimensions.
        let width = if dst_w * src_h <= dst_h * src_w {
            // Surface is narrower than the frame: full width, reduced height.
            dst_w
        } else {
            // Surface is wider: full height, reduced width.
            dst_h * src_w / src_h
        };
        let height = if width == dst_w {
            dst_w * src_h / src_w
        } else {
            dst_h
        };
        let width = width.max(1).min(dst_w);
        let height = height.max(1).min(dst_h);
        Self {
            left: (dst_w - width) / 2,
            top: (dst_h - height) / 2,
            width,
            height,
        }
    }

    fn right(&self) -> usize {
        self.left + self.width
    }

    fn bottom(&self) -> usize {
        self.top + self.height
    }

    fn area(&self) -> usize {
        self.width * self.height
    }

    fn empty(&self) -> bool {
        self.width == 0 || self.height == 0
    }
}

/// Source pixels for a window blit.
///
/// A source is `width`×`height` content pixels whose rows start `stride`
/// bytes apart: gralloc-padded AHB mappings are wider than the frame they
/// hold, so the stride is always carried alongside the data.
#[derive(Clone, Copy)]
struct SourceRows<'a> {
    data: &'a [u8],
    stride: usize,
    width: usize,
    height: usize,
}

impl<'a> WindowTarget<'a> {
    /// Reject geometries the platform cannot allocate buffers for.
    fn geometry_check(width: i32, height: i32) -> Result<(), String> {
        if width <= 0 || height <= 0 {
            return Err(format!("invalid window geometry {width}x{height}"));
        }
        Ok(())
    }

    /// Configure `window` to provide `width`×`height` RGBA8888 buffers.
    pub fn new(window: &'a NativeWindow, width: i32, height: i32) -> Result<Self, String> {
        Self::geometry_check(width, height)?;
        window
            .set_buffers_geometry(width, height, Some(HardwareBufferFormat::R8G8B8A8_UNORM))
            .map_err(|e| format!("set_buffers_geometry({width}x{height}) -> {e}"))?;
        Ok(Self { window })
    }

    /// Blit planar RGB (`[1,3,H,W]` f32 in `[0,1]`) into the window.
    ///
    /// The graph emits planar RGB because every u8 display format needs a
    /// `Conv(1x1)` to permute channels, and on Vulkan that Conv's kernel is
    /// zero-filled (the backend reads weights from the operator, not from a
    /// graph input) — the picture comes back black with a 255 alpha plane.
    /// Converting here costs one pass over the frame and cannot be wrong.
    ///
    /// Returns the number of destination pixels written.
    pub fn present_planar_rgb(&self, src: &[f32], src_w: u32, src_h: u32) -> Result<usize, String> {
        let src_w = src_w as usize;
        let src_h = src_h as usize;
        if src_w == 0 || src_h == 0 {
            return Err("source frame has a zero dimension".into());
        }
        let plane = src_w * src_h;
        if src.len() < plane * 3 {
            return Err(format!(
                "planar RGB too small: {} f32 for {src_w}x{src_h}, need {}",
                src.len(),
                plane * 3
            ));
        }
        let (r_plane, rest) = src.split_at(plane);
        let (g_plane, rest) = rest.split_at(plane);
        let b_plane = &rest[..plane];

        let mut dirty = Rect {
            left: 0,
            top: 0,
            right: 0,
            bottom: 0,
        };
        let mut guard = self
            .window
            .lock(Some(&mut dirty))
            .map_err(|e| format!("ANativeWindow_lock -> {e}"))?;

        let dst_w = guard.width();
        let dst_h = guard.height();
        let stride = guard.stride();
        if dst_w == 0 || dst_h == 0 || stride < dst_w {
            return Err(format!(
                "window buffer unusable: {dst_w}x{dst_h} stride {stride}"
            ));
        }
        let bits = guard.bits() as *mut u8;
        if bits.is_null() {
            return Err("window buffer has a null pixel pointer".into());
        }

        let viewport = Viewport::fit(dst_w, dst_h, src_w, src_h);
        if viewport.empty() {
            return Ok(0);
        }
        let scale = 255.0f32;

        for y in viewport.top..viewport.bottom() {
            let sy = (y - viewport.top) * src_h / viewport.height;
            let src_row = sy * src_w;
            let dst_row = unsafe { bits.add(y * stride * BYTES_PER_PIXEL) };
            for x in viewport.left..viewport.right() {
                let sx = (x - viewport.left) * src_w / viewport.width;
                let p = src_row + sx;
                // The window format is R8G8B8A8: store R,G,B,A in that order.
                let r = (r_plane[p] * scale).clamp(0.0, 255.0) as u8;
                let g = (g_plane[p] * scale).clamp(0.0, 255.0) as u8;
                let b = (b_plane[p] * scale).clamp(0.0, 255.0) as u8;
                let d = x * BYTES_PER_PIXEL;
                unsafe {
                    *dst_row.add(d) = r;
                    *dst_row.add(d + 1) = g;
                    *dst_row.add(d + 2) = b;
                    *dst_row.add(d + 3) = 255;
                }
            }
        }

        // Bars: the frame keeps its own aspect, so whatever the viewport does
        // not cover has to be painted or it shows stale buffer contents.
        let bars = dst_w * dst_h - viewport.area();
        if bars > 0 {
            self.paint_bars(bits, stride, dst_w, dst_h, viewport);
        }
        Ok(viewport.area())
    }

    /// Blit `src` (BGRA, `src_w`×`src_h`) into the window, scaling to fit.
    ///
    /// Returns the number of destination pixels written.
    pub fn present(&self, src: &[u8], src_w: u32, src_h: u32) -> Result<usize, String> {
        self.present_with_order(src, src_w, src_h, PixelOrder::Bgra)
    }

    /// Blit `src` (`src_w`×`src_h`, 4-byte pixels in `order`) into the window.
    ///
    /// The locked window format decides whether the channel order has to
    /// change ([`pixel_copy`]): when it already matches, whole 4-byte words
    /// are copied unchanged (one row `memcpy` at 1:1) instead of converting
    /// every pixel. The production pack emits BGRA, so [`Self::present`]
    /// passes [`PixelOrder::Bgra`]; an RGBA-native pack passes
    /// [`PixelOrder::Rgba`] here and pays no conversion at all.
    ///
    /// Returns the number of destination pixels written.
    pub fn present_with_order(
        &self,
        src: &[u8],
        src_w: u32,
        src_h: u32,
        order: PixelOrder,
    ) -> Result<usize, String> {
        self.present_with_order_strided(src, src_w, src_h, src_w as usize * BYTES_PER_PIXEL, order)
    }

    /// Like [`Self::present_with_order`], but source rows start `src_stride`
    /// bytes apart.
    ///
    /// A gralloc-padded AHB mapping is wider than the frame it holds: each row
    /// is `src_stride` bytes and only its first `src_w` pixels are content.
    /// Walking such a mapping as if it were tight shears the picture row by
    /// row, so the stride must always come from the allocation.
    ///
    /// Returns the number of destination pixels written.
    pub fn present_with_order_strided(
        &self,
        src: &[u8],
        src_w: u32,
        src_h: u32,
        src_stride: usize,
        order: PixelOrder,
    ) -> Result<usize, String> {
        let src_w = src_w as usize;
        let src_h = src_h as usize;
        if src_w == 0 || src_h == 0 {
            return Err("source frame has a zero dimension".into());
        }
        let row_bytes = src_w * BYTES_PER_PIXEL;
        if src_stride < row_bytes {
            return Err(format!(
                "source row stride {src_stride}B is shorter than {src_w} pixels ({row_bytes}B)"
            ));
        }
        let needed = src_stride
            .saturating_mul(src_h - 1)
            .saturating_add(row_bytes);
        if src.len() < needed {
            return Err(format!(
                "source frame too small: {} bytes for {src_w}x{src_h} {order:?}, need {needed} (stride {src_stride})",
                src.len()
            ));
        }

        // A resize may race this call; the dirty bounds let the compositor
        // redraw only the region that changed.
        let mut dirty = Rect {
            left: 0,
            top: 0,
            right: 0,
            bottom: 0,
        };
        let mut guard = self
            .window
            .lock(Some(&mut dirty))
            .map_err(|e| format!("ANativeWindow_lock -> {e}"))?;

        let dst_w = guard.width();
        let dst_h = guard.height();
        let stride = guard.stride();
        if dst_w == 0 || dst_h == 0 || stride < dst_w {
            return Err(format!(
                "window buffer unusable: {dst_w}x{dst_h} stride {stride}"
            ));
        }
        let format = guard.format();
        let bits = guard.bits() as *mut u8;
        if bits.is_null() {
            return Err("window buffer has a null pixel pointer".into());
        }

        let viewport = Viewport::fit(dst_w, dst_h, src_w, src_h);
        if viewport.empty() {
            return Ok(0);
        }
        let source = SourceRows {
            data: src,
            stride: src_stride,
            width: src_w,
            height: src_h,
        };

        match pixel_copy(order, format) {
            PixelCopy::Unknown => Self::blit_bytes(bits, stride, source, viewport),
            copy => Self::blit_words(bits, stride, source, viewport, copy),
        }

        let bars = dst_w * dst_h - viewport.area();
        if bars > 0 {
            self.paint_bars(bits, stride, dst_w, dst_h, viewport);
        }
        Ok(viewport.area())
    }

    /// Byte-wise BGRA→RGBA conversion: the legacy path, kept for window
    /// formats [`pixel_copy`] does not understand.
    fn blit_bytes(bits: *mut u8, stride: usize, src: SourceRows<'_>, viewport: Viewport) {
        for y in viewport.top..viewport.bottom() {
            let sy = (y - viewport.top) * src.height / viewport.height;
            let src_row = sy * src.stride;
            let dst_row = unsafe { bits.add(y * stride * BYTES_PER_PIXEL) };
            for x in viewport.left..viewport.right() {
                let sx = (x - viewport.left) * src.width / viewport.width;
                let s = src_row + sx * BYTES_PER_PIXEL;
                // The ISP emits BGRA; the window format is R8G8B8A8.
                let d = x * BYTES_PER_PIXEL;
                unsafe {
                    *dst_row.add(d) = src.data[s + 2];
                    *dst_row.add(d + 1) = src.data[s + 1];
                    *dst_row.add(d + 2) = src.data[s];
                    *dst_row.add(d + 3) = 255;
                }
            }
        }
    }

    /// Word-wise blit: one 4-byte load and store per pixel, with the source x
    /// index stepped instead of divided. At 1:1 with no conversion the inner
    /// loop is a single row `memcpy`.
    fn blit_words(
        bits: *mut u8,
        stride: usize,
        src: SourceRows<'_>,
        viewport: Viewport,
        copy: PixelCopy,
    ) {
        let row_bytes = src.width * BYTES_PER_PIXEL;
        for y in viewport.top..viewport.bottom() {
            let sy = (y - viewport.top) * src.height / viewport.height;
            let src_row = &src.data[sy * src.stride..];
            let dst_row = unsafe { bits.add(y * stride * BYTES_PER_PIXEL) };
            if copy == PixelCopy::SameOrder && viewport.width == src.width {
                unsafe {
                    std::ptr::copy_nonoverlapping(
                        src_row.as_ptr(),
                        dst_row.add(viewport.left * BYTES_PER_PIXEL),
                        row_bytes,
                    );
                }
                continue;
            }
            let mut x_map = NearestIndex::new(src.width, viewport.width);
            for x in viewport.left..viewport.right() {
                let s = x_map.next_index() * BYTES_PER_PIXEL;
                let word = u32::from_le_bytes([
                    src_row[s],
                    src_row[s + 1],
                    src_row[s + 2],
                    src_row[s + 3],
                ]);
                let out = convert_word(word, copy).to_le();
                unsafe {
                    (dst_row.add(x * BYTES_PER_PIXEL) as *mut u32).write_unaligned(out);
                }
            }
        }
    }

    /// Fill the area outside `viewport` with opaque black.
    ///
    /// The window buffer is reused across frames, so an uncovered column would
    /// otherwise keep showing whatever the previous frame put there.
    fn paint_bars(
        &self,
        bits: *mut u8,
        stride: usize,
        dst_w: usize,
        dst_h: usize,
        viewport: Viewport,
    ) {
        let row = |y: usize| unsafe { bits.add(y * stride * BYTES_PER_PIXEL) };
        for y in 0..dst_h {
            let inside = y >= viewport.top && y < viewport.bottom();
            if !inside {
                // Whole row is a bar.
                let dst_row = row(y);
                unsafe {
                    std::ptr::write_bytes(dst_row, 0, dst_w * BYTES_PER_PIXEL);
                }
                continue;
            }
            // Side bars only.
            if viewport.left > 0 {
                unsafe {
                    std::ptr::write_bytes(row(y), 0, viewport.left * BYTES_PER_PIXEL);
                }
            }
            let right_bar = dst_w - viewport.right();
            if right_bar > 0 {
                unsafe {
                    std::ptr::write_bytes(
                        row(y).add(viewport.right() * BYTES_PER_PIXEL),
                        0,
                        right_bar * BYTES_PER_PIXEL,
                    );
                }
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn geometry_rejects_non_positive_edges() {
        assert!(WindowTarget::geometry_check(0, 100).is_err());
        assert!(WindowTarget::geometry_check(100, 0).is_err());
        assert!(WindowTarget::geometry_check(100, -1).is_err());
    }

    #[test]
    fn geometry_accepts_positive_edges() {
        assert!(WindowTarget::geometry_check(1, 1).is_ok());
        assert!(WindowTarget::geometry_check(1920, 1080).is_ok());
    }

    #[test]
    fn pixel_copy_swaps_only_a_bgra_source_in_an_rgba_window() {
        use HardwareBufferFormat::{R5G6B5_UNORM, R8G8B8A8_UNORM, R8G8B8X8_UNORM};
        assert_eq!(
            pixel_copy(PixelOrder::Bgra, R8G8B8A8_UNORM),
            PixelCopy::SwapRedBlue
        );
        assert_eq!(
            pixel_copy(PixelOrder::Rgba, R8G8B8A8_UNORM),
            PixelCopy::SameOrder
        );
        // The X variant has the same byte order; only alpha is ignored.
        assert_eq!(
            pixel_copy(PixelOrder::Bgra, R8G8B8X8_UNORM),
            PixelCopy::SwapRedBlue
        );
        assert_eq!(
            pixel_copy(PixelOrder::Rgba, R8G8B8X8_UNORM),
            PixelCopy::SameOrder
        );
        // Formats the blit does not understand keep the legacy byte path.
        assert_eq!(
            pixel_copy(PixelOrder::Bgra, R5G6B5_UNORM),
            PixelCopy::Unknown
        );
        assert_eq!(
            pixel_copy(PixelOrder::Bgra, HardwareBufferFormat::__Unknown(5)),
            PixelCopy::Unknown
        );
    }

    #[test]
    fn convert_word_swaps_red_and_blue_and_forces_opaque() {
        // Source BGRA [B=1,G=2,R=3,A=4] -> window RGBA [R=3,G=2,B=1,A=255].
        let bgra = u32::from_le_bytes([1, 2, 3, 4]);
        assert_eq!(
            convert_word(bgra, PixelCopy::SwapRedBlue).to_le_bytes(),
            [3, 2, 1, 255]
        );
        // Same order copies the bytes untouched (alpha included).
        let rgba = u32::from_le_bytes([1, 2, 3, 4]);
        assert_eq!(
            convert_word(rgba, PixelCopy::SameOrder).to_le_bytes(),
            [1, 2, 3, 4]
        );
    }

    #[test]
    fn word_blit_keeps_the_legacy_bytes() {
        // The word path must be byte-identical to the byte path it replaces
        // for the production BGRA source.
        let src: Vec<u8> = (0..8 * 4 * 4).map(|b| (b * 37) as u8).collect();
        let viewport = Viewport::fit(12, 9, 8, 4);
        let mut legacy = vec![0u8; 12 * 9 * 4];
        let mut words = vec![0u8; 12 * 9 * 4];
        let rows = SourceRows {
            data: &src,
            stride: 8 * 4,
            width: 8,
            height: 4,
        };
        WindowTarget::blit_bytes(legacy.as_mut_ptr(), 12, rows, viewport);
        WindowTarget::blit_words(
            words.as_mut_ptr(),
            12,
            rows,
            viewport,
            PixelCopy::SwapRedBlue,
        );
        assert_eq!(legacy, words);
    }

    #[test]
    fn blit_words_walks_padded_rows_by_stride() {
        // A gralloc-padded source: 2 content pixels per row, rows 16 bytes
        // apart. The blit must read row 1 from offset 16, not from the tight
        // offset 8 (which would shear the picture).
        let src = [
            1u8, 2, 3, 4, 5, 6, 7, 8, 0xEE, 0xEE, 0xEE, 0xEE, 0xEE, 0xEE, 0xEE,
            0xEE, // row 0 + padding
            9, 10, 11, 12, 13, 14, 15, 16, 0xEE, 0xEE, 0xEE, 0xEE, 0xEE, 0xEE, 0xEE,
            0xEE, // row 1 + padding
        ];
        let tight: Vec<u8> = src
            .chunks(16)
            .flat_map(|row| row[..8].iter().copied())
            .collect();
        let viewport = Viewport::fit(2, 2, 2, 2);
        let mut padded = vec![0u8; 2 * 2 * 4];
        let mut packed = vec![0u8; 2 * 2 * 4];
        WindowTarget::blit_words(
            padded.as_mut_ptr(),
            2,
            SourceRows {
                data: &src,
                stride: 16,
                width: 2,
                height: 2,
            },
            viewport,
            PixelCopy::SwapRedBlue,
        );
        WindowTarget::blit_words(
            packed.as_mut_ptr(),
            2,
            SourceRows {
                data: &tight,
                stride: 8,
                width: 2,
                height: 2,
            },
            viewport,
            PixelCopy::SwapRedBlue,
        );
        assert_eq!(padded, packed);
    }

    #[test]
    fn blit_words_swaps_bgra_and_scales_nearest() {
        // 2x2 BGRA source into a 4x4 window: each source pixel covers 2x2.
        let src = [
            1u8, 2, 3, 4, 5, 6, 7, 8, // row 0
            9, 10, 11, 12, 13, 14, 15, 16, // row 1
        ];
        let mut dst = vec![0u8; 4 * 4 * 4];
        let viewport = Viewport::fit(4, 4, 2, 2);
        WindowTarget::blit_words(
            dst.as_mut_ptr(),
            4,
            SourceRows {
                data: &src,
                stride: 2 * 4,
                width: 2,
                height: 2,
            },
            viewport,
            PixelCopy::SwapRedBlue,
        );
        for y in 0..4 {
            for x in 0..4 {
                let s = (y / 2 * 2 + x / 2) * 4;
                let d = (y * 4 + x) * 4;
                assert_eq!(
                    &dst[d..d + 4],
                    &[src[s + 2], src[s + 1], src[s], 255],
                    "({x},{y})"
                );
            }
        }
    }

    #[test]
    fn blit_words_memcpys_a_matching_source_into_the_letterbox() {
        // 4x4 RGBA source centred in an 8x4 window: whole rows are copied
        // into the left offset and the side bars stay untouched.
        let src: Vec<u8> = (0..4 * 4 * 4).map(|b| b as u8).collect();
        let mut dst = vec![0xAAu8; 8 * 4 * 4];
        let viewport = Viewport::fit(8, 4, 4, 4);
        assert_eq!((viewport.left, viewport.width, viewport.height), (2, 4, 4));
        WindowTarget::blit_words(
            dst.as_mut_ptr(),
            8,
            SourceRows {
                data: &src,
                stride: 4 * 4,
                width: 4,
                height: 4,
            },
            viewport,
            PixelCopy::SameOrder,
        );
        for y in 0..4 {
            let row = y * 8 * 4;
            assert_eq!(
                &dst[row + 8..row + 24],
                &src[y * 16..(y + 1) * 16],
                "row {y}"
            );
            assert!(dst[row..row + 8].iter().all(|&b| b == 0xAA));
            assert!(dst[row + 24..row + 32].iter().all(|&b| b == 0xAA));
        }
    }

    #[test]
    fn nearest_index_matches_the_per_pixel_division() {
        for (src_len, dst_len) in [
            (1usize, 1usize),
            (1, 1080),
            (970, 808),
            (1296, 1080),
            (4000, 1080),
            (1080, 2264),
        ] {
            let mut map = NearestIndex::new(src_len, dst_len);
            for i in 0..dst_len {
                assert_eq!(
                    map.next_index(),
                    i * src_len / dst_len,
                    "{src_len}->{dst_len} at {i}"
                );
            }
        }
    }
}

#[cfg(test)]
mod viewport_tests {
    use super::Viewport;

    #[test]
    fn landscape_frame_on_portrait_surface_bars_top_and_bottom() {
        // The device case: 1296x970 into 1080x2264. Aspect must be preserved,
        // so the frame keeps full width and is centred vertically. Filling the
        // surface instead is the 2.8x vertical stretch this fixes.
        let v = Viewport::fit(1080, 2264, 1296, 970);
        assert_eq!(v.left, 0, "full width, no side bars");
        assert_eq!(v.width, 1080);
        assert_eq!(v.height, 1080 * 970 / 1296);
        assert_eq!(v.top, (2264 - v.height) / 2);
        assert_eq!(v.right(), 1080);
        assert_eq!(v.bottom(), v.top + v.height);
    }

    #[test]
    fn aspect_ratio_is_preserved() {
        for (dw, dh, sw, sh) in [
            (1080usize, 2264usize, 1296usize, 970usize),
            (1920, 1080, 1296, 970),
            (1000, 1000, 4000, 3000),
            (640, 480, 640, 480),
        ] {
            let v = Viewport::fit(dw, dh, sw, sh);
            let src = sw as f64 / sh as f64;
            let dst = v.width as f64 / v.height as f64;
            assert!(
                (src - dst).abs() < 0.01,
                "{sw}x{sh} into {dw}x{dh}: aspect {src:.3} became {dst:.3}"
            );
        }
    }

    #[test]
    fn viewport_never_exceeds_the_surface() {
        let v = Viewport::fit(1080, 2264, 1296, 970);
        assert!(v.right() <= 1080);
        assert!(v.bottom() <= 2264);
        assert!(v.area() < 1080 * 2264, "there must be bars to paint");
    }

    #[test]
    fn matching_aspect_fills_the_surface() {
        let v = Viewport::fit(640, 480, 1280, 960);
        assert_eq!((v.left, v.top, v.width, v.height), (0, 0, 640, 480));
        assert_eq!(v.area(), 640 * 480);
    }

    #[test]
    fn degenerate_geometry_is_empty_not_panicking() {
        assert!(Viewport::fit(0, 100, 10, 10).empty());
        assert!(Viewport::fit(100, 100, 0, 10).empty());
    }
}
