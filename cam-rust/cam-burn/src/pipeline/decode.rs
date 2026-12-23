//! Display decode: rotate, quantize and pack the RGB tensor into the
//! output bytes. Split out of `pipeline/mod.rs`.
//!
//! The tensor-free rotate/f16/narrow core lives in `cam-engine-common`;
//! what stays here is the `OutputFormat`-dispatching pack family and the GPU
//! quantize fast path, because `OutputFormat` is a cam-isp type and
//! cam-engine-common sits below cam-isp (see the crate's `display` module
//! doc).

use super::*;
use cam_engine_common::display::f32_to_f16;

/// One decoded display frame: mapping-backed bytes, optional float data,
/// width, height and the number of bytes written into a caller buffer (when
/// one was supplied).
pub(super) type DecodedDisplay = (FrameBytes, Option<Vec<f32>>, usize, usize, Option<usize>);

/// Decoded display frame: host bytes (empty when written externally), optional
/// float planes, width, height, and the bytes written into the caller's output
/// buffer when one was supplied.
type DecodedRgb = (FrameBytes, Option<Vec<f32>>, usize, usize, Option<usize>);

/// Replay `RotateBlock`'s permutation on a planar `[3,H,W]` buffer through the
/// shared core in `cam-engine-common`, mapping its mmap failure into the
/// engine's memory error.
pub(super) fn rotate_frame<T: Pod>(
    values: &[T],
    height: usize,
    width: usize,
    mode: i32,
) -> IspResult<(MmapVec<T>, usize, usize)> {
    cam_engine_common::display::rotate_frame(values, height, width, mode)
        .map_err(|error| IspError::Memory(format!("frame rotation mmap failed: {error}")))
}

/// Copy packed i32 BGRA words into `out` as little-endian BGRA bytes.
///
/// On little-endian targets this is a single contiguous memcpy because the
/// GPU-produced word layout (`B | G<<8 | R<<16 | A<<24`) is already `[B,G,R,A]`
/// in native memory — no per-pixel scalar conversion.
#[inline]
fn copy_i32_words_as_bgra_bytes(words: &[i32], out: &mut [u8]) {
    debug_assert_eq!(out.len(), std::mem::size_of_val(words));
    #[cfg(target_endian = "little")]
    {
        // SAFETY: i32 is plain data with no padding, u8 alignment is 1, and
        // the slice covers exactly `words.len() * 4` contiguous bytes. On
        // little-endian targets the native i32 representation matches the
        // little-endian BGRA bytes the presenter consumes.
        let src = unsafe { std::slice::from_raw_parts(words.as_ptr().cast::<u8>(), out.len()) };
        out.copy_from_slice(src);
    }
    #[cfg(not(target_endian = "little"))]
    {
        for (chunk, word) in out.as_chunks_mut::<4>().0.iter_mut().zip(words) {
            *chunk = word.to_le_bytes();
        }
    }
}

/// Extend `out` with the little-endian bytes of `values`.
///
/// On little-endian targets this is a single contiguous memcpy instead of a
/// per-element `to_le_bytes()` loop.
#[inline]
fn extend_le_bytes_f32(out: &mut Vec<u8>, values: &[f32]) {
    #[cfg(target_endian = "little")]
    {
        // SAFETY: f32 is plain data with no padding, u8 alignment is 1.
        let src = unsafe {
            std::slice::from_raw_parts(values.as_ptr().cast::<u8>(), std::mem::size_of_val(values))
        };
        out.extend_from_slice(src);
    }
    #[cfg(not(target_endian = "little"))]
    {
        for value in values {
            out.extend_from_slice(&value.to_le_bytes());
        }
    }
}

/// Extend `out` with the little-endian bytes of `values` (u16 elements).
#[inline]
fn extend_le_bytes_u16(out: &mut Vec<u8>, values: &[u16]) {
    #[cfg(target_endian = "little")]
    {
        // SAFETY: u16 is plain data with no padding, u8 alignment is 1.
        let src = unsafe {
            std::slice::from_raw_parts(values.as_ptr().cast::<u8>(), std::mem::size_of_val(values))
        };
        out.extend_from_slice(src);
    }
    #[cfg(not(target_endian = "little"))]
    {
        for value in values {
            out.extend_from_slice(&value.to_le_bytes());
        }
    }
}

/// Apply the pointwise float `segment` to `tensor`, tiled when
/// `SOFTISP_BURN_TILE` requests a tile extent.
///
/// The choice goes through [`TilePlan`], so the tiled and full-frame arms share
/// the same segment closure. Every parameter the segment reads is resolved at
/// call time, so a tiled run re-reads the current frame's coefficients for each
/// tile exactly like the full-frame run - there is no per-tile cache to go
/// stale. The tiled and full-frame results are bit-identical because the
/// segment has no cross-pixel dependency (see `tiling::map_tiles`).
fn map_pointwise(tensor: Tensor<4>, segment: impl Fn(Tensor<4>) -> Tensor<4>) -> Tensor<4> {
    let [_, _, height, width] = tensor.dims();
    TilePlan::from_env(width, height).run(tensor, &segment)
}

/// Environment override that keeps the legacy shift/or pack chain:
/// `SOFTISP_BURN_PACK_LEGACY=1`. An A/B knob like `SOFTISP_BURN_TILE`, read
/// per call so a device run can toggle it without a rebuild.
const PACK_LEGACY_ENV: &str = "SOFTISP_BURN_PACK_LEGACY";

fn pack_legacy_enabled() -> bool {
    std::env::var(PACK_LEGACY_ENV).is_ok_and(|value| !value.is_empty() && value != "0")
}

/// Pack the 3-plane float display tensor into one BGRA word per pixel on the
/// GPU, matching the fused `isp.display_uint32_bgra` layout MNN presents.
///
/// The word is `B | G<<8 | R<<16 | 0xFF<<24` (little-endian bytes = BGRA), so
/// the readback is 4 bytes/pixel instead of 12 and the presenter consumes it
/// unchanged.
fn pack_display_words(rgb: Tensor<4>) -> Tensor<4, Int> {
    let quantized = map_pointwise(rgb, |tile| tile.mul_scalar(255.0).clamp(0.0, 255.0).floor());
    if pack_legacy_enabled() {
        pack_display_words_bitwise(quantized.cast(IntDType::I32))
    } else {
        pack_display_words_weighted(quantized)
    }
}

/// The legacy shift/or chain: three channel slices + five bitwise ops.
///
/// Kept as the `SOFTISP_BURN_PACK_LEGACY=1` fallback and as the byte-identity
/// reference of [`pack_display_words_weighted`].
fn pack_display_words_bitwise(quantized: Tensor<4, Int>) -> Tensor<4, Int> {
    let [_, _, height, width] = quantized.dims();
    let plane = |channel: usize| {
        quantized
            .clone()
            .slice([0..1, channel..channel + 1])
            .reshape([height, width])
    };
    let red = plane(0);
    let green = plane(1);
    let blue = plane(2);
    blue.bitwise_or(green.bitwise_left_shift_scalar(DisplayBlock::PACKED_RGB_SHIFT_G as i32))
        .bitwise_or(red.bitwise_left_shift_scalar(DisplayBlock::PACKED_RGB_SHIFT_R as i32))
        .bitwise_or_scalar(DisplayBlock::PACKED_RGB_ALPHA)
        .reshape([1, 1, height, width])
}

/// The compact pack: one broadcast multiply by the channel place-values, one
/// 3-wide channel reduction, one cast, one alpha or.
///
/// Every quantized channel is a whole float in `0..=255`, so
/// `R*2^16 + G*2^8 + B` is an exact integer below `2^24` (f32 represents every
/// such integer exactly and no field carries into the next): the sum has
/// exactly the bits of the shift/or chain. The weighted sum stays in float
/// because `Tensor::<Int>::from_data` resolves to the device's default int
/// dtype (I64 on the CPU backend), which would mismatch the explicit I32 cast.
/// The alpha byte is OR-ed in after the cast instead of added: the signed
/// `0xFF000000` word would overflow the CPU backend's checked i32 add. No
/// channel slice means no layout-materializing copy either.
fn pack_display_words_weighted(quantized: Tensor<4>) -> Tensor<4, Int> {
    let device = quantized.device();
    let weights = Tensor::<4>::from_data(
        TensorData::new(
            vec![
                (1u32 << DisplayBlock::PACKED_RGB_SHIFT_R) as f32,
                (1u32 << DisplayBlock::PACKED_RGB_SHIFT_G) as f32,
                1.0f32,
            ],
            [1, 3, 1, 1],
        ),
        &device,
    );
    quantized
        .mul(weights)
        .sum_dim(1)
        .cast(IntDType::I32)
        .bitwise_or_scalar(DisplayBlock::PACKED_RGB_ALPHA)
}

/// The display tensor the pipeline hands to decode.
///
/// `Planes` is the `[1,3,H,W]` float RGB the pack family converts; `Words` is
/// the already packed Android display word (`[1,1,H,W]` int, one BGRA word per
/// pixel) the fused `isp.display_uint32_bgra` op and the primitive
/// `PackedRgb` display emit - it needs no conversion, only the write to the
/// output allocation.
pub(super) enum DisplayOutput {
    Planes(Tensor<4>),
    Words(Tensor<4, Int>),
}

impl DisplayOutput {
    /// The display tensor's host data, whichever layout it carries.
    ///
    /// Test-only: callers that only need the bytes (memoization parity, cache
    /// stability). A consumer that interprets pixels matches the arm instead,
    /// so production code never flattens the layouts.
    #[cfg(test)]
    pub(super) fn into_data(self) -> TensorData {
        match self {
            Self::Planes(tensor) => tensor.into_data(),
            Self::Words(words) => words.into_data(),
        }
    }
}

/// Whether `tensor` is the one-word-per-pixel display layout.
///
/// The legacy two-pixel word pack (`[1,1,H,W/2]`, `pack_two_pixels`) is not
/// accepted: its words interleave two pixels' R|G and B|A fields, which is not
/// the presenter's byte layout.
fn is_packed_display(tensor: &Tensor<4, Int>) -> bool {
    let dims = tensor.dims();
    dims[0] == 1 && dims[1] == 1 && dims[2] > 0 && dims[3] > 0
}

/// Write packed BGRA words into the caller's output window (row-strided) or
/// into an owned mapping, replaying a rotation first.
///
/// `width`/`height` are the visible extent; `row_stride` is the destination
/// allocation's byte pitch (`0`, or anything below the tight row length,
/// keeps tight rows). Only the address span follows the stride: the returned
/// geometry stays the visible extent.
fn write_bgra_words(
    values: &[i32],
    width: usize,
    height: usize,
    rotate_mode: Option<i32>,
    out: Option<&mut [u8]>,
    row_stride: usize,
) -> IspResult<DecodedRgb> {
    let rotated = match rotate_mode {
        Some(mode) if mode != 0 => Some(rotate_frame(values, height, width, mode)?),
        _ => None,
    };
    let (height, width) = rotated
        .as_ref()
        .map_or((height, width), |(_, h, w)| (*h, *w));
    let values: &[i32] = rotated
        .as_ref()
        .map_or(values, |(data, ..)| data.as_slice());
    let row_bytes = width * 4;
    // A rotation swaps width/height and cannot fit the unrotated allocation,
    // so a stride narrower than the (possibly rotated) row stays tight.
    let stride = row_stride.max(row_bytes);
    let span = stride
        .saturating_mul(height.saturating_sub(1))
        .saturating_add(row_bytes);
    if let Some(out) = out {
        if out.len() >= span {
            write_bgra_rows(values, out, width, height, stride);
            return Ok((FrameBytes::default(), None, width, height, Some(span)));
        }
    }
    // Pack the words into one pre-sized mapping instead of a heap Vec: the
    // pages return to the kernel when the frame drops. The mapping carries the
    // full address span (padded rows included), so a caller can hand it to a
    // strided display allocation unchanged.
    let mut map = MmapVec::<u8>::zeroed(span)
        .map_err(|error| IspError::Memory(format!("decode output mmap failed: {error}")))?;
    write_bgra_rows(values, map.as_mut_slice(), width, height, stride);
    Ok((FrameBytes::from_mmap(map), None, width, height, None))
}

/// Copy `values` row by row into `out` at `stride` bytes per row: one
/// contiguous memcpy for tight rows, one per row when gralloc pads the pitch.
fn write_bgra_rows(values: &[i32], out: &mut [u8], width: usize, height: usize, stride: usize) {
    let row_bytes = width * 4;
    if stride == row_bytes {
        copy_i32_words_as_bgra_bytes(values, &mut out[..row_bytes * height]);
        return;
    }
    for (row, words_row) in values.chunks_exact(width).enumerate() {
        let start = row * stride;
        copy_i32_words_as_bgra_bytes(words_row, &mut out[start..start + row_bytes]);
    }
}

/// Decode an already packed display word: read the words back and write them
/// into the caller's output window (row-strided) or an owned mapping.
///
/// This is the no-conversion path: the tensor is already the Android display
/// layout the presenter consumes, so there is no Burn pack - `pack_ms` stays
/// 0 while `display_ms` carries the readback.
pub(super) fn decode_packed_words(
    tensor: Tensor<4, Int>,
    rotate_mode: Option<i32>,
    out: Option<&mut [u8]>,
    row_stride: usize,
) -> IspResult<DecodedDisplay> {
    if !is_packed_display(&tensor) {
        return Err(IspError::Unsupported(format!(
            "Burn packed display output has unexpected shape {:?}; expected [1,1,H,W]",
            tensor.dims()
        )));
    }
    let dims = tensor.dims();
    let (height, width) = (dims[2], dims[3]);
    let readback = telemetry::bracket();
    let words = tensor.into_data();
    if let Some(start) = readback {
        // One BGRA word per pixel: 4 B/px readback.
        telemetry::note_display(
            start.elapsed().as_nanos() as u64,
            (height * width * 4) as u64,
        );
    }
    // The word dtype is i32 by contract; the CPU backend may hand it back as
    // its default int width, so convert only when it differs.
    let words = words.try_cast_as::<i32>().map_err(|error| {
        IspError::Unsupported(format!("Burn packed display output is not a word: {error}"))
    })?;
    let values = words.as_slice::<i32>().map_err(|error| {
        IspError::Unsupported(format!("Burn packed display output is not i32: {error}"))
    })?;
    write_bgra_words(values, width, height, rotate_mode, out, row_stride)
}

pub(super) fn decode_rgb(
    tensor: Tensor<4>,
    format: OutputFormat,
    rotate_mode: Option<i32>,
    quantize_on_gpu: bool,
    out: Option<&mut [u8]>,
    row_stride: usize,
) -> IspResult<DecodedRgb> {
    let dims = tensor.dims().to_vec();
    if dims.len() != 4 || dims[0] != 1 || dims[1] != 3 {
        return Err(IspError::Unsupported(format!(
            "Burn RGB pipeline output has unexpected shape {dims:?}; expected [1,3,H,W]"
        )));
    }
    let (height, width) = (dims[2], dims[3]);
    let plane = height * width;

    // PackedRgb is one BGRA word per pixel, exactly what the fused
    // `isp.display_uint32_bgra` shader emits and what the presenter consumes.
    // Pack it on the GPU so the readback is 4 bytes/pixel instead of the
    // 12 bytes/pixel of the three f32 planes.
    if format == OutputFormat::PackedRgb {
        // The pack chain only *builds* the word tensor: with Burn fusion the
        // launches are deferred to the readback's drain, so this bracket is
        // the eager encode cost and `display_ms` below carries the wait.
        let pack = telemetry::bracket();
        let packed = pack_display_words(tensor);
        if let Some(start) = pack {
            telemetry::note_pack(start.elapsed().as_nanos() as u64);
        }
        let readback = telemetry::bracket();
        let words = packed.into_data();
        if let Some(start) = readback {
            // One i32 BGRA word per pixel: 4 B/px readback.
            telemetry::note_display(start.elapsed().as_nanos() as u64, (plane * 4) as u64);
        }
        let values = words.as_slice::<i32>().map_err(|error| {
            IspError::Unsupported(format!("Burn packed display output is not i32: {error}"))
        })?;
        return write_bgra_words(values, width, height, rotate_mode, out, row_stride);
    }

    // u8 handoff on the GPU: quantize (mul -> clamp -> floor -> cast) so the
    // readback carries 1 byte/element (6.2 MB at 1080p) instead of f32
    // (24.9 MB), mirroring MNN's in-graph u8 output. floor() before the cast
    // pins the result to truncation, i.e. identical to `as u8` on the host.
    // Quantization is elementwise and rotation is a permutation, so rotating
    // the u8 planes commutes with the f32 path's rotate-then-quantize order.
    if quantize_on_gpu
        && matches!(
            format,
            OutputFormat::Bgra
                | OutputFormat::Rgba
                | OutputFormat::Argb
                | OutputFormat::Abgr
                | OutputFormat::Rgb
                | OutputFormat::Bgr
        )
    {
        let quantized = tensor
            .mul_scalar(255.0)
            .clamp(0.0, 255.0)
            .floor()
            .cast(IntDType::U8);
        let readback = telemetry::bracket();
        let data = quantized.into_data();
        if let Some(start) = readback {
            // u8 handoff: 1 B per element across the three planes.
            telemetry::note_display(start.elapsed().as_nanos() as u64, (plane * 3) as u64);
        }
        let values = data.as_slice::<u8>().map_err(|error| {
            IspError::Unsupported(format!("Burn RGB pipeline output is not u8: {error}"))
        })?;
        if values.len() < plane * 3 {
            return Err(IspError::Unsupported(format!(
                "Burn RGB output has {} values, needs {}",
                values.len(),
                plane * 3
            )));
        }
        let rotated = match rotate_mode {
            Some(mode) if mode != 0 => Some(rotate_frame(values, height, width, mode)?),
            _ => None,
        };
        let (height, width) = rotated
            .as_ref()
            .map_or((height, width), |(_, h, w)| (*h, *w));
        let values: &[u8] = rotated
            .as_ref()
            .map_or(&values[..plane * 3], |(data, ..)| data.as_slice());
        let plane = height * width;
        let written = out.and_then(|buffer| {
            pack_u8_into(
                format,
                &values[..plane],
                &values[plane..plane * 2],
                &values[plane * 2..plane * 3],
                width,
                height,
                buffer,
            )
        });
        let bytes = if written.is_some() {
            FrameBytes::default()
        } else {
            pack_u8_mapped(
                format,
                &values[..plane],
                &values[plane..plane * 2],
                &values[plane * 2..plane * 3],
                width,
                height,
            )?
        };
        return Ok((bytes, None, width, height, written));
    }

    let readback = telemetry::bracket();
    let data = tensor.into_data();
    if let Some(start) = readback {
        // Three f32 planes: 12 B/pixel readback.
        telemetry::note_display(start.elapsed().as_nanos() as u64, (plane * 3 * 4) as u64);
    }
    let values = data.as_slice::<f32>().map_err(|error| {
        IspError::Unsupported(format!("Burn RGB pipeline output is not f32: {error}"))
    })?;
    if values.len() < plane * 3 {
        return Err(IspError::Unsupported(format!(
            "Burn RGB output has {} values, needs {}",
            values.len(),
            plane * 3
        )));
    }
    let rotated = match rotate_mode {
        Some(mode) if mode != 0 => Some(rotate_frame(values, height, width, mode)?),
        _ => None,
    };
    let (height, width) = rotated
        .as_ref()
        .map_or((height, width), |(_, h, w)| (*h, *w));
    let values: &[f32] = rotated
        .as_ref()
        .map_or(&values[..plane * 3], |(data, ..)| data.as_slice());
    let plane = height * width;
    let r = &values[..plane];
    let g = &values[plane..plane * 2];
    let b = &values[plane * 2..plane * 3];
    let bytes;
    let mut floats = None;
    let mut written = None;

    // The float formats are diagnostic-only (not the preview path) and their
    // byte buffers stay on the heap; `FrameBytes::from(vec)` keeps that
    // transfer copy-free. `floats` remains `Vec<f32>` — consumers mutate the
    // planes in place.
    match format {
        OutputFormat::FloatRgb => {
            let mut raw = Vec::with_capacity(values.len() * 4);
            extend_le_bytes_f32(&mut raw, values);
            bytes = FrameBytes::from(raw);
            floats = Some(values.to_vec());
        }
        OutputFormat::FloatBgra => {
            let mut planar = Vec::with_capacity(plane * 4);
            planar.extend(b.iter().map(|value| value * 255.0));
            planar.extend(g.iter().map(|value| value * 255.0));
            planar.extend(r.iter().map(|value| value * 255.0));
            planar.extend(std::iter::repeat_n(255.0, plane));
            let mut raw = Vec::with_capacity(planar.len() * 4);
            extend_le_bytes_f32(&mut raw, &planar);
            bytes = FrameBytes::from(raw);
            floats = Some(planar);
        }
        OutputFormat::Float16Rgb => {
            let planar: Vec<f32> = values.iter().map(|value| value * 255.0).collect();
            let halfs: Vec<u16> = planar.iter().map(|value| f32_to_f16(*value)).collect();
            let mut raw = Vec::with_capacity(halfs.len() * 2);
            extend_le_bytes_u16(&mut raw, &halfs);
            bytes = FrameBytes::from(raw);
            floats = Some(planar);
        }
        OutputFormat::Float16Bgra => {
            let mut planar = Vec::with_capacity(plane * 4);
            planar.extend(b.iter().map(|value| value * 255.0));
            planar.extend(g.iter().map(|value| value * 255.0));
            planar.extend(r.iter().map(|value| value * 255.0));
            planar.extend(std::iter::repeat_n(255.0, plane));
            let halfs: Vec<u16> = planar.iter().map(|value| f32_to_f16(*value)).collect();
            let mut raw = Vec::with_capacity(halfs.len() * 2);
            extend_le_bytes_u16(&mut raw, &halfs);
            bytes = FrameBytes::from(raw);
            floats = Some(planar);
        }
        OutputFormat::PackedRgb => {
            unreachable!("PackedRgb is packed on the GPU and returns via the fast path above")
        }
        OutputFormat::Bgra
        | OutputFormat::Rgba
        | OutputFormat::Argb
        | OutputFormat::Abgr
        | OutputFormat::Rgb
        | OutputFormat::Bgr => {
            // Quantize into one anonymous mapping (three plane slices) instead
            // of three heap Vecs: the planes are read once by pack and dropped,
            // so the pages return to the kernel instead of churning scudo.
            let mut planes = MmapVec::zeroed(plane * 3)
                .map_err(|error| IspError::Memory(format!("decode plane mmap failed: {error}")))?;
            {
                let slice = planes.as_mut_slice();
                let (red, rest) = slice.split_at_mut(plane);
                let (green, blue) = rest.split_at_mut(plane);
                let quantize = |target: &mut [u8], source: &[f32]| {
                    for (byte, value) in target.iter_mut().zip(source) {
                        *byte = (*value * 255.0).clamp(0.0, 255.0) as u8;
                    }
                };
                quantize(red, r);
                quantize(green, g);
                quantize(blue, b);
            }
            let planes: &[u8] = planes.as_slice();
            let (red, green, blue) = (
                &planes[..plane],
                &planes[plane..plane * 2],
                &planes[plane * 2..plane * 3],
            );
            written = out
                .and_then(|buffer| pack_u8_into(format, red, green, blue, width, height, buffer));
            bytes = if written.is_some() {
                FrameBytes::default()
            } else {
                // The packed bytes are mapping-backed: they ride straight
                // into IspFrame.data and the pages return on drop.
                pack_u8_mapped(format, red, green, blue, width, height)?
            };
        }
    }
    Ok((bytes, floats, width, height, written))
}

/// Bytes `pack_u8_mapped` writes for `format`; 0 for the float formats.
fn packed_u8_len(format: OutputFormat, width: usize, height: usize) -> usize {
    let plane = width * height;
    match format {
        OutputFormat::PackedRgb => plane * 4,
        OutputFormat::Bgra | OutputFormat::Rgba | OutputFormat::Argb | OutputFormat::Abgr => {
            plane * 4
        }
        OutputFormat::Rgb | OutputFormat::Bgr => plane * 3,
        _ => 0,
    }
}

/// Pack already-quantized u8 planes into a caller-owned buffer.
///
/// Returns the bytes written, or `None` when the format is not a u8 layout or
/// `out` is too small. The locked output AHB is passed here so the display
/// frame is written once, straight into the buffer the presenter reads.
fn pack_u8_into(
    format: OutputFormat,
    r: &[u8],
    g: &[u8],
    b: &[u8],
    width: usize,
    height: usize,
    out: &mut [u8],
) -> Option<usize> {
    let needed = packed_u8_len(format, width, height);
    if needed == 0 || out.len() < needed {
        return None;
    }
    let plane = width * height;
    let mut offset = 0;
    match format {
        OutputFormat::PackedRgb => {
            for index in 0..plane {
                let word = (b[index] as u32)
                    | ((g[index] as u32) << 8)
                    | ((r[index] as u32) << 16)
                    | (255u32 << 24);
                out[offset..offset + 4].copy_from_slice(&word.to_le_bytes());
                offset += 4;
            }
        }
        OutputFormat::Bgra
        | OutputFormat::Rgba
        | OutputFormat::Argb
        | OutputFormat::Abgr
        | OutputFormat::Rgb
        | OutputFormat::Bgr => {
            for index in 0..plane {
                let (red, green, blue) = (r[index], g[index], b[index]);
                let pixel: &[u8] = match format {
                    OutputFormat::Bgra => &[blue, green, red, 255],
                    OutputFormat::Rgba => &[red, green, blue, 255],
                    OutputFormat::Argb => &[255, red, green, blue],
                    OutputFormat::Abgr => &[255, blue, green, red],
                    OutputFormat::Rgb => &[red, green, blue],
                    OutputFormat::Bgr => &[blue, green, red],
                    _ => unreachable!("float formats handled above"),
                };
                out[offset..offset + pixel.len()].copy_from_slice(pixel);
                offset += pixel.len();
            }
        }
        _ => unreachable!("float formats handled above"),
    }
    Some(offset)
}

/// Pack already-quantized u8 planes into the host output layout as a
/// mapping-backed `FrameBytes`. Shared by the f32 decode path and the
/// GPU-quantize fast path so both produce byte-identical output.
fn pack_u8_mapped(
    format: OutputFormat,
    r: &[u8],
    g: &[u8],
    b: &[u8],
    width: usize,
    height: usize,
) -> IspResult<FrameBytes> {
    let mut map = MmapVec::<u8>::zeroed(packed_u8_len(format, width, height))
        .map_err(|error| IspError::Memory(format!("decode output mmap failed: {error}")))?;
    pack_u8_into(format, r, g, b, width, height, map.as_mut_slice());
    Ok(FrameBytes::from_mmap(map))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The compact weighted pack is byte-identical to the legacy shift/or
    /// chain: the clamp ends (negative, > 1), exact 0/1 and fractional
    /// truncation all land on the same BGRA word, including the alpha byte.
    /// Finite inputs only: a NaN channel is garbage on both paths (the
    /// legacy chain zeroes that channel, the weighted sum zeroes the word).
    #[test]
    fn weighted_pack_matches_the_bitwise_pack() {
        #[allow(deprecated)]
        let device = Device::ndarray();
        let (height, width) = (5usize, 7usize);
        let mut values = Vec::with_capacity(3 * height * width);
        for index in 0..3 * height * width {
            values.push((index as f32) / (3 * height * width) as f32 * 1.4 - 0.2);
        }
        // Values that exercise the clamp and the floor boundary.
        values[0] = -1.0;
        values[1] = 2.0;
        values[2] = 0.0;
        values[3] = 1.0;
        values[4] = 0.999;
        let tensor: Tensor<4> =
            Tensor::from_data(TensorData::new(values, [1, 3, height, width]), &device);
        let quantized = tensor.mul_scalar(255.0).clamp(0.0, 255.0).floor();
        let legacy = pack_display_words_bitwise(quantized.clone().cast(IntDType::I32)).into_data();
        let weighted = pack_display_words_weighted(quantized).into_data();
        assert_eq!(
            weighted, legacy,
            "weighted pack differs from the bitwise one"
        );
    }

    /// A packed-word display tensor skips the Burn pack entirely: the words it
    /// carries are exactly the bytes the 3-plane pack produces.
    #[test]
    fn packed_word_tensor_skips_the_pack() {
        #[allow(deprecated)]
        let device = Device::ndarray();
        let (height, width) = (4usize, 6usize);
        let values: Vec<f32> = (0..3 * height * width)
            .map(|index| (index as f32) / (3 * height * width) as f32)
            .collect();
        let rgb: Tensor<4> =
            Tensor::from_data(TensorData::new(values, [1, 3, height, width]), &device);
        let (expected, ..) = decode_rgb(rgb.clone(), OutputFormat::PackedRgb, None, false, None, 0)
            .expect("plane pack");
        // The same words as a packed display tensor ([1,1,H,W] int). The CPU
        // backend hands Int back as its default width, so this also exercises
        // the skip's word-dtype conversion.
        let words = pack_display_words(rgb).into_data();
        let packed: Tensor<4, Int> = Tensor::from_data(words, &device);
        let (bytes, floats, w, h, written) =
            decode_packed_words(packed, None, None, 0).expect("word skip");
        assert_eq!((w, h, written), (width, height, None));
        assert!(floats.is_none());
        assert_eq!(bytes, expected);
    }

    /// The skip path writes rows at the destination pitch: the last row is not
    /// clipped and the padding between rows is untouched.
    #[test]
    fn packed_word_skip_writes_rows_at_the_stride() {
        #[allow(deprecated)]
        let device = Device::ndarray();
        let (height, width) = (3usize, 5usize);
        let values: Vec<f32> = (0..3 * height * width)
            .map(|index| (index as f32) / (3 * height * width) as f32)
            .collect();
        let rgb: Tensor<4> =
            Tensor::from_data(TensorData::new(values, [1, 3, height, width]), &device);
        let words = pack_display_words(rgb).into_data();
        let packed: Tensor<4, Int> = Tensor::from_data(words, &device);
        let (tight, ..) = decode_packed_words(packed.clone(), None, None, 0).expect("tight");
        let tight = tight.as_ref().to_vec();

        let row_bytes = width * 4;
        let stride = row_bytes + 12;
        let span = stride * (height - 1) + row_bytes;
        let mut out = vec![0xAAu8; span];
        let (bytes, _, w, h, written) =
            decode_packed_words(packed, None, Some(&mut out), stride).expect("strided");
        assert!(bytes.is_empty());
        assert_eq!((w, h), (width, height));
        assert_eq!(written, Some(span));
        for row in 0..height {
            assert_eq!(
                &out[row * stride..row * stride + row_bytes],
                &tight[row * row_bytes..(row + 1) * row_bytes],
                "row {row} shifted"
            );
        }
        for row in 0..height - 1 {
            assert!(
                out[row * stride + row_bytes..(row + 1) * stride]
                    .iter()
                    .all(|byte| *byte == 0xAA),
                "row {row} padding was overwritten"
            );
        }
    }

    #[test]
    fn packed_u8_len_matches_format_contract() {
        let (w, h) = (8usize, 4usize);
        assert_eq!(packed_u8_len(OutputFormat::PackedRgb, w, h), w * h * 4);
        for fmt in [
            OutputFormat::Bgra,
            OutputFormat::Rgba,
            OutputFormat::Argb,
            OutputFormat::Abgr,
        ] {
            assert_eq!(packed_u8_len(fmt, w, h), w * h * 4, "{fmt:?}");
        }
        assert_eq!(packed_u8_len(OutputFormat::Rgb, w, h), w * h * 3);
        assert_eq!(packed_u8_len(OutputFormat::Bgr, w, h), w * h * 3);
        assert_eq!(packed_u8_len(OutputFormat::FloatRgb, w, h), 0);
        assert_eq!(packed_u8_len(OutputFormat::FloatBgra, w, h), 0);
        assert_eq!(packed_u8_len(OutputFormat::Float16Rgb, w, h), 0);
        assert_eq!(packed_u8_len(OutputFormat::Float16Bgra, w, h), 0);
    }

    #[test]
    fn pack_u8_into_writes_bgra_and_refuses_short_buffer() {
        let (w, h) = (3usize, 2usize);
        let plane = w * h;
        let r: Vec<u8> = (0..plane as u8).collect();
        let g: Vec<u8> = (10..(10 + plane) as u8).collect();
        let b: Vec<u8> = (20..(20 + plane) as u8).collect();

        let mut out = vec![0u8; plane * 4];
        let written = pack_u8_into(OutputFormat::Bgra, &r, &g, &b, w, h, &mut out);
        assert_eq!(written, Some(plane * 4));
        // BGRA: [blue, green, red, 255] per pixel.
        for index in 0..plane {
            let base = index * 4;
            assert_eq!(out[base], b[index], "pixel {index} blue");
            assert_eq!(out[base + 1], g[index], "pixel {index} green");
            assert_eq!(out[base + 2], r[index], "pixel {index} red");
            assert_eq!(out[base + 3], 255, "pixel {index} alpha");
        }

        // Too-short buffer: nothing written.
        let mut short = vec![0u8; plane * 4 - 1];
        assert_eq!(
            pack_u8_into(OutputFormat::Bgra, &r, &g, &b, w, h, &mut short),
            None
        );

        // Float formats pack nothing.
        let mut float_out = vec![0u8; plane * 4];
        assert_eq!(
            pack_u8_into(OutputFormat::FloatRgb, &r, &g, &b, w, h, &mut float_out),
            None
        );
    }

    #[test]
    fn pack_u8_into_writes_rgb_tight() {
        let (w, h) = (2usize, 2usize);
        let plane = w * h;
        let r: Vec<u8> = [1, 2, 3, 4].to_vec();
        let g: Vec<u8> = [5, 6, 7, 8].to_vec();
        let b: Vec<u8> = [9, 10, 11, 12].to_vec();

        let mut out = vec![0u8; plane * 3];
        let written = pack_u8_into(OutputFormat::Rgb, &r, &g, &b, w, h, &mut out);
        assert_eq!(written, Some(plane * 3));
        let expected: Vec<u8> = vec![1, 5, 9, 2, 6, 10, 3, 7, 11, 4, 8, 12];
        assert_eq!(out, expected);
    }
}
