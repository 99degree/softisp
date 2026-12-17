//! Tensor-free display core: orientation replay and the two float narrowings.
//!
//! After inference the engines decode the graph's display tensor on the host.
//! Three pieces of that decode are pure math over arrays and are needed by
//! more than one engine, so they live here:
//!
//!   * [`rotate_frame`] — replays `RotateBlock`'s ONNX decomposition
//!     (transpose / horizontal flip / vertical flip) on a planar buffer;
//!   * [`f32_to_f16`] — the IEEE binary16 encode behind the float16 output
//!     formats;
//!   * [`f32_to_u8`] / [`f32_to_u8_into`] — the clamp-then-truncate
//!     narrowing of the graph's `f32 [0,255]` display output to u8 bytes.
//!
//! What stays engine-specific and why: the `OutputFormat`-dispatching pack
//! family (`pack_u8_mapped`, `pack_u8_into`, `packed_u8_len`,
//! `pack_display_words`) remains in cam-burn. `OutputFormat` is declared in `cam-isp` and this
//! crate sits *below* cam-isp in the dependency graph
//! (`cam-types ◄── cam-engine-common ◄── cam-isp`), so moving those functions
//! here would invert that direction; `pack_display_words` needs Burn tensors
//! anyway. The GPU quantize fast path and the rotate/pack orchestration in
//! `decode_rgb` are Burn-tensor concerns for the same reason.

use cam_types::mmap_buffer::{MmapVec, Pod};

/// One orientation step, matching `RotateBlock`'s ONNX decomposition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum RotateStep {
    Transpose,
    HFlip,
    VFlip,
}

/// The orientation steps for a sensor-rotation mode, matching `RotateBlock`'s
/// ONNX decomposition. Mode 0 and anything unknown rotate nothing.
pub fn rotate_steps(mode: i32) -> &'static [RotateStep] {
    match mode {
        1 => &[RotateStep::Transpose, RotateStep::HFlip],
        2 => &[RotateStep::HFlip, RotateStep::VFlip],
        3 => &[RotateStep::Transpose, RotateStep::VFlip],
        4 => &[RotateStep::HFlip],
        5 => &[RotateStep::VFlip],
        _ => &[],
    }
}

/// Replay `RotateBlock`'s permutation on a planar `[C,H,W]` buffer.
///
/// The same steps run per plane: `Transpose` swaps H/W (perm `[0,1,3,2]`),
/// `HFlip` reverses each row, `VFlip` reverses the row order. Keeping the
/// decomposition identical to the ONNX block is what makes the Burn output
/// match the MNN path pixel for pixel.
///
/// The only failure mode is the backing mapping allocation; callers map the
/// [`std::io::Error`] into their own error type.
pub fn rotate_frame<T: Pod>(
    values: &[T],
    height: usize,
    width: usize,
    mode: i32,
) -> std::io::Result<(MmapVec<T>, usize, usize)> {
    let mut current = MmapVec::from_slice(values)?;
    let mut height = height;
    let mut width = width;
    for step in rotate_steps(mode) {
        match step {
            RotateStep::Transpose => {
                let plane = height * width;
                let planes = current.len() / plane;
                let mut transposed = MmapVec::zeroed(current.len())?;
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
                let mut flipped = MmapVec::zeroed(current.len())?;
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

/// Encode one f32 as IEEE binary16 (half precision).
pub fn f32_to_f16(value: f32) -> u16 {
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

/// Narrow an f32 `[0,255]` display tensor to one u8 byte per element.
///
/// The display graph emits every non-`Float*` format as FLOAT — the final
/// Conv already applies the 255 scale and the channel permutation, but ONNX
/// cannot hand a `u8` consumer its bytes — so each engine narrows on the host
/// after readback.
///
/// `raw` holds little-endian f32 elements (4 bytes each), the layout the
/// engine output buffers hand back; a trailing partial chunk is ignored.
/// Decoding each element by value instead of reinterpreting the slice as
/// `[f32]` avoids the alignment UB a `Vec<u8>` would invite — the compiler
/// lowers `from_le_bytes` to a single unaligned load on aarch64.
///
/// Values are clamped to `[0,255]` before truncation: Vulkan FP16 kernels can
/// overshoot slightly on saturated pixels, and an unclamped cast wraps
/// negatives to ~255 instead of 0. `f32::clamp` passes NaN through unchanged
/// and the saturating `as u8` cast maps NaN to 0.
///
/// The math is single-sourced in [`f32_to_u8_into`]; this is the owned-`Vec`
/// convenience for callers without a pre-sized target buffer.
pub fn f32_to_u8(raw: &[u8]) -> Vec<u8> {
    let mut out = vec![0u8; raw.len() / 4];
    f32_to_u8_into(raw, &mut out);
    out
}

/// Narrow f32 `[0,255]` display bytes into a caller-provided u8 buffer.
///
/// Same clamp-then-truncate math as [`f32_to_u8`], written into `out`
/// instead of a fresh `Vec` so callers can narrow straight into an anonymous
/// mapping. One byte is written per complete 4-byte chunk of `raw` — a
/// trailing partial chunk is ignored — and writing stops at `out.len()`: a
/// short `out` truncates, a longer one keeps its remaining bytes untouched.
pub fn f32_to_u8_into(raw: &[u8], out: &mut [u8]) {
    raw.as_chunks::<4>()
        .0
        .iter()
        .map(|b| f32::from_le_bytes(*b).clamp(0.0, 255.0) as u8)
        .zip(out)
        .for_each(|(byte, slot)| *slot = byte);
}

#[cfg(test)]
mod tests {
    use super::*;

    // ── rotate_frame ──────────────────────────────────────────────────────

    #[test]
    fn rotate_frame_replays_the_orientation_permutation() {
        // 2x3 image, one plane repeated: rot90 swaps the dimensions.
        let values: Vec<f32> = (0..18).map(|value| value as f32).collect();
        let (rotated, height, width) = rotate_frame(&values, 2, 3, 1).unwrap();
        assert_eq!((height, width), (3, 2));
        // Transpose of [[0,1,2],[3,4,5]] is [[0,3],[1,4],[2,5]];
        // HFlip then gives [[3,0],[4,1],[5,2]].
        let first_plane: Vec<f32> = rotated[..6].to_vec();
        assert_eq!(first_plane, vec![3.0, 0.0, 4.0, 1.0, 5.0, 2.0]);
    }

    #[test]
    fn rotate_frame_covers_every_mode() {
        // Single plane, row-major [[0,1,2],[3,4,5]].
        let values: Vec<f32> = (0..6).map(|value| value as f32).collect();
        // Mode 0 (and anything unknown): identity.
        let (plain, height, width) = rotate_frame(&values, 2, 3, 0).unwrap();
        assert_eq!((height, width), (2, 3));
        assert_eq!(plain.as_slice(), &[0.0, 1.0, 2.0, 3.0, 4.0, 5.0]);
        // Mode 2 (180°): HFlip then VFlip reverses the row-major order.
        let (rot180, height, width) = rotate_frame(&values, 2, 3, 2).unwrap();
        assert_eq!((height, width), (2, 3));
        assert_eq!(rot180.as_slice(), &[5.0, 4.0, 3.0, 2.0, 1.0, 0.0]);
        // Mode 3: transpose then VFlip gives [[2,5],[1,4],[0,3]].
        let (rot270, height, width) = rotate_frame(&values, 2, 3, 3).unwrap();
        assert_eq!((height, width), (3, 2));
        assert_eq!(rot270.as_slice(), &[2.0, 5.0, 1.0, 4.0, 0.0, 3.0]);
        // Mode 4: HFlip.
        let (hflip, _, _) = rotate_frame(&values, 2, 3, 4).unwrap();
        assert_eq!(hflip.as_slice(), &[2.0, 1.0, 0.0, 5.0, 4.0, 3.0]);
        // Mode 5: VFlip.
        let (vflip, _, _) = rotate_frame(&values, 2, 3, 5).unwrap();
        assert_eq!(vflip.as_slice(), &[3.0, 4.0, 5.0, 0.0, 1.0, 2.0]);
    }

    #[test]
    fn rotate_frame_permutes_multiplane_integers() {
        // The PackedRgb path rotates i32 BGRA words and the GPU-quantize path
        // rotates u8 planes: the permutation is per-plane and type-generic,
        // not f32-specific.
        let words: Vec<i32> = vec![0x1111_1111, 0x2222_2222, 0x3333_3333, 0x4444_4444];
        let (rotated, height, width) = rotate_frame(&words, 2, 2, 1).unwrap();
        assert_eq!((height, width), (2, 2));
        // Transpose of [[a,b],[c,d]] is [[a,c],[b,d]]; HFlip: [[c,a],[d,b]].
        assert_eq!(
            rotated.as_slice(),
            &[0x3333_3333, 0x1111_1111, 0x4444_4444, 0x2222_2222]
        );
    }

    // ── f32_to_u8 ─────────────────────────────────────────────────────────

    #[test]
    fn f32_to_u8_narrows_display_output() {
        // The graph hands back f32 [0,255] for the u8 display formats; the
        // narrowing must produce one byte per element, not reinterpret it.
        let floats: [f32; 4] = [0.0, 127.5, 255.0, 12.25];
        let raw: Vec<u8> = floats.iter().flat_map(|v| v.to_le_bytes()).collect();
        assert_eq!(f32_to_u8(&raw), vec![0u8, 127, 255, 12]);
    }

    #[test]
    fn f32_to_u8_clamps_out_of_range() {
        // Vulkan FP16 kernels can overshoot on saturated pixels; negatives
        // must clamp to 0 rather than wrap to ~255 on the cast.
        let floats: [f32; 3] = [-8.0, 256.0, 300.5];
        let raw: Vec<u8> = floats.iter().flat_map(|v| v.to_le_bytes()).collect();
        assert_eq!(f32_to_u8(&raw), vec![0u8, 255, 255]);
    }

    #[test]
    fn f32_to_u8_truncates_toward_zero() {
        // Values inside [0,255] truncate rather than round: 0.9999 -> 0,
        // 1.9999 -> 1, 254.9999 -> 254; the exact endpoints survive.
        let floats: [f32; 6] = [0.9999, 1.0, 1.9999, 254.9999, 255.0, -0.5];
        let raw: Vec<u8> = floats.iter().flat_map(|v| v.to_le_bytes()).collect();
        assert_eq!(f32_to_u8(&raw), vec![0u8, 1, 1, 254, 255, 0]);
    }

    #[test]
    fn f32_to_u8_nan_narrows_to_zero() {
        // `f32::clamp` passes NaN through unchanged and the saturating
        // `as u8` cast maps NaN to 0 — the behaviour the MNN engine has
        // always had, preserved verbatim here.
        let floats: [f32; 1] = [f32::NAN];
        let raw: Vec<u8> = floats.iter().flat_map(|v| v.to_le_bytes()).collect();
        assert_eq!(f32_to_u8(&raw), vec![0u8]);
    }

    #[test]
    fn f32_to_u8_empty() {
        assert!(f32_to_u8(&[]).is_empty());
    }

    // ── f32_to_u8_into ────────────────────────────────────────────────────

    #[test]
    fn f32_to_u8_into_writes_the_caller_buffer() {
        let floats: [f32; 4] = [0.0, 127.5, 255.0, 12.25];
        let raw: Vec<u8> = floats.iter().flat_map(|v| v.to_le_bytes()).collect();
        let mut out = vec![0xFFu8; 4];
        f32_to_u8_into(&raw, &mut out);
        assert_eq!(out, vec![0u8, 127, 255, 12]);
    }

    #[test]
    fn f32_to_u8_into_writes_only_complete_chunks() {
        // One full f32 chunk plus two stray bytes: the stray tail is
        // ignored and the surplus of `out` keeps its previous contents.
        let raw = vec![0u8; 6];
        let mut out = vec![0xFFu8; 4];
        f32_to_u8_into(&raw, &mut out);
        assert_eq!(out, vec![0u8, 0xFF, 0xFF, 0xFF]);
    }

    #[test]
    fn f32_to_u8_into_truncates_a_short_buffer() {
        let floats: [f32; 4] = [1.0, 2.0, 3.0, 4.0];
        let raw: Vec<u8> = floats.iter().flat_map(|v| v.to_le_bytes()).collect();
        let mut out = vec![0xFFu8; 2];
        f32_to_u8_into(&raw, &mut out);
        assert_eq!(out, vec![1u8, 2]);
    }

    // ── f32_to_f16 ────────────────────────────────────────────────────────

    #[test]
    fn f32_to_f16_encodes_the_common_values() {
        assert_eq!(f32_to_f16(0.0), 0x0000);
        assert_eq!(f32_to_f16(1.0), 0x3c00);
        assert_eq!(f32_to_f16(2.0), 0x4000);
        assert_eq!(f32_to_f16(0.5), 0x3800);
        assert_eq!(f32_to_f16(-2.0), 0xc000);
        // 255 = 1.9921875 * 2^7 is exact in binary16.
        assert_eq!(f32_to_f16(255.0), 0x5bf8);
        assert_eq!(f32_to_f16(f32::INFINITY), 0x7c00);
        assert_eq!(f32_to_f16(f32::NEG_INFINITY), 0xfc00);
    }
}
