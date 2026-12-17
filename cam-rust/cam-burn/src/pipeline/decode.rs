//! Display decode: rotate, quantize and pack the RGB tensor into the
//! output bytes. Split out of `pipeline/mod.rs`.

use super::*;

/// One decoded display frame: bytes, optional float data, width, height and
/// the number of bytes written into a caller buffer (when one was supplied).
pub(super) type DecodedDisplay = (Vec<u8>, Option<Vec<f32>>, usize, usize, Option<usize>);

/// Decoded display frame: host bytes (empty when written externally), optional
/// float planes, width, height, and the bytes written into the caller's output
/// buffer when one was supplied.
type DecodedRgb = (Vec<u8>, Option<Vec<f32>>, usize, usize, Option<usize>);

/// One orientation step, matching `RotateBlock`'s ONNX decomposition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RotateStep {
    Transpose,
    HFlip,
    VFlip,
}

fn rotate_steps(mode: i32) -> &'static [RotateStep] {
    match mode {
        1 => &[RotateStep::Transpose, RotateStep::HFlip],
        2 => &[RotateStep::HFlip, RotateStep::VFlip],
        3 => &[RotateStep::Transpose, RotateStep::VFlip],
        4 => &[RotateStep::HFlip],
        5 => &[RotateStep::VFlip],
        _ => &[],
    }
}

/// Replay `RotateBlock`'s permutation on a planar `[3,H,W]` f32 buffer.
///
/// The same steps run per plane: `Transpose` swaps H/W (perm `[0,1,3,2]`),
/// `HFlip` reverses each row, `VFlip` reverses the row order. Keeping the
/// decomposition identical to the ONNX block is what makes the Burn output
/// match the MNN path pixel for pixel.
pub(super) fn rotate_frame<T: Pod>(
    values: &[T],
    height: usize,
    width: usize,
    mode: i32,
) -> IspResult<(MmapVec<T>, usize, usize)> {
    let mmap_err =
        |error: std::io::Error| IspError::Memory(format!("frame rotation mmap failed: {error}"));
    let mut current = MmapVec::from_slice(values).map_err(mmap_err)?;
    let mut height = height;
    let mut width = width;
    for step in rotate_steps(mode) {
        match step {
            RotateStep::Transpose => {
                let plane = height * width;
                let planes = current.len() / plane;
                let mut transposed = MmapVec::zeroed(current.len()).map_err(mmap_err)?;
                for p in 0..planes {
                    let source = &current.as_slice()[p * plane..(p + 1) * plane];
                    let target = &mut transposed.as_mut_slice()[p * plane..(p + 1) * plane];
                    for y in 0..height {
                        for x in 0..width {
                            target[x * height + y] = source[y * width + x];
                        }
                    }
                }
                std::mem::swap(&mut height, &mut width);
                current = transposed;
            }
            RotateStep::HFlip => {
                for row in current.as_mut_slice().chunks_exact_mut(width) {
                    row.reverse();
                }
            }
            RotateStep::VFlip => {
                let plane = height * width;
                let planes = current.len() / plane;
                let mut flipped = MmapVec::zeroed(current.len()).map_err(mmap_err)?;
                for p in 0..planes {
                    for y in 0..height {
                        let source =
                            &current.as_slice()[p * plane + y * width..p * plane + (y + 1) * width];
                        let target = &mut flipped.as_mut_slice()[p * plane
                            + (height - 1 - y) * width
                            ..p * plane + (height - y) * width];
                        target.copy_from_slice(source);
                    }
                }
                current = flipped;
            }
        }
    }
    Ok((current, height, width))
}

/// Pack the 3-plane float display tensor into one BGRA word per pixel on the
/// GPU, matching the fused `isp.display_uint32_bgra` layout MNN presents.
///
/// The word is `B | G<<8 | R<<16 | 0xFF<<24` (little-endian bytes = BGRA), so
/// the readback is 4 bytes/pixel instead of 12 and the presenter consumes it
/// unchanged.
fn pack_display_words(rgb: Tensor<4>) -> Tensor<4, Int> {
    let [_, _, height, width] = rgb.dims();
    let quantized = rgb
        .mul_scalar(255.0)
        .clamp(0.0, 255.0)
        .floor()
        .cast(IntDType::I32);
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

pub(super) fn decode_rgb(
    tensor: Tensor<4>,
    format: OutputFormat,
    rotate_mode: Option<i32>,
    quantize_on_gpu: bool,
    out: Option<&mut [u8]>,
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
        let words = pack_display_words(tensor).into_data();
        let values = words.as_slice::<i32>().map_err(|error| {
            IspError::Unsupported(format!("Burn packed display output is not i32: {error}"))
        })?;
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
        if let Some(out) = out {
            let needed = values.len() * 4;
            if out.len() >= needed {
                for (chunk, word) in out.as_chunks_mut::<4>().0.iter_mut().zip(values.iter()) {
                    *chunk = word.to_le_bytes();
                }
                return Ok((Vec::new(), None, width, height, Some(needed)));
            }
        }
        let bytes = values.iter().flat_map(|word| word.to_le_bytes()).collect();
        return Ok((bytes, None, width, height, None));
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
        let data = quantized.into_data();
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
            Vec::new()
        } else {
            pack_u8(
                format,
                &values[..plane],
                &values[plane..plane * 2],
                &values[plane * 2..plane * 3],
                width,
                height,
            )
        };
        return Ok((bytes, None, width, height, written));
    }

    let data = tensor.into_data();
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
    let mut bytes = Vec::new();
    let mut floats = None;
    let mut written = None;

    match format {
        OutputFormat::FloatRgb => {
            bytes.reserve(values.len() * 4);
            for value in values {
                bytes.extend_from_slice(&value.to_le_bytes());
            }
            floats = Some(values.to_vec());
        }
        OutputFormat::FloatBgra => {
            let mut planar = Vec::with_capacity(plane * 4);
            planar.extend(b.iter().map(|value| value * 255.0));
            planar.extend(g.iter().map(|value| value * 255.0));
            planar.extend(r.iter().map(|value| value * 255.0));
            planar.extend(std::iter::repeat_n(255.0, plane));
            bytes.reserve(planar.len() * 4);
            for value in &planar {
                bytes.extend_from_slice(&value.to_le_bytes());
            }
            floats = Some(planar);
        }
        OutputFormat::Float16Rgb => {
            let planar: Vec<f32> = values.iter().map(|value| value * 255.0).collect();
            bytes.reserve(planar.len() * 2);
            for value in &planar {
                bytes.extend_from_slice(&f32_to_f16(*value).to_le_bytes());
            }
            floats = Some(planar);
        }
        OutputFormat::Float16Bgra => {
            let mut planar = Vec::with_capacity(plane * 4);
            planar.extend(b.iter().map(|value| value * 255.0));
            planar.extend(g.iter().map(|value| value * 255.0));
            planar.extend(r.iter().map(|value| value * 255.0));
            planar.extend(std::iter::repeat_n(255.0, plane));
            bytes.reserve(planar.len() * 2);
            for value in &planar {
                bytes.extend_from_slice(&f32_to_f16(*value).to_le_bytes());
            }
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
                Vec::new()
            } else {
                // The packed Vec stays on the heap: it is handed to
                // IspFrame.data, the host-output contract.
                pack_u8(format, red, green, blue, width, height)
            };
        }
    }
    Ok((bytes, floats, width, height, written))
}

/// Bytes `pack_u8` writes for `format`; 0 for the float formats.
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

/// Pack already-quantized u8 planes into the host output layout. Shared by
/// the f32 decode path and the GPU-quantize fast path so both produce
/// byte-identical output.
fn pack_u8(
    format: OutputFormat,
    r: &[u8],
    g: &[u8],
    b: &[u8],
    width: usize,
    height: usize,
) -> Vec<u8> {
    let mut bytes = vec![0u8; packed_u8_len(format, width, height)];
    match pack_u8_into(format, r, g, b, width, height, &mut bytes) {
        Some(_) => bytes,
        None => Vec::new(),
    }
}

fn f32_to_f16(value: f32) -> u16 {
    let bits = value.to_bits();
    let sign = ((bits >> 16) & 0x8000) as u16;
    let exponent = ((bits >> 23) & 0xff) as i32 - 127 + 15;
    let mantissa = bits & 0x7f_ffff;
    if exponent <= 0 {
        if exponent < -10 {
            return sign;
        }
        let shifted = (mantissa | 0x80_0000) >> (14 - exponent);
        let rounded = ((shifted + 1) >> 1) << 1;
        return sign | (rounded as u16 >> 1);
    }
    if exponent >= 31 {
        return sign | 0x7c00;
    }
    let mut rounded = (mantissa + 0x1000) >> 13;
    let mut adjusted = exponent;
    if rounded == 0x800 {
        rounded = 0;
        adjusted += 1;
        if adjusted >= 31 {
            return sign | 0x7c00;
        }
    }
    sign | (((adjusted as u16) << 10) | rounded as u16)
}
