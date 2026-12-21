//! ISP pixel processing operations — DPC, denoise, BLC/WB, LSC, CCM, tone, etc.
//!
//! All functions operate on flat float arrays. Ported from `cpu.rs`.

use cam_types::ToneParams;

/// Generate simulated raw Bayer data from RGBA test pattern (BGGR).
pub(crate) fn generate_simulated_raw(width: u32, height: u32, rgba: &[u8]) -> Vec<u16> {
    let mut raw = Vec::with_capacity((width * height) as usize);
    for y in 0..height {
        for x in 0..width {
            let idx = (y * width + x) as usize * 4;
            let r = if idx + 3 < rgba.len() {
                rgba[idx] as u32
            } else {
                128
            };
            let g = if idx + 2 < rgba.len() {
                rgba[idx + 1] as u32
            } else {
                128
            };
            let b = if idx + 3 < rgba.len() {
                rgba[idx + 2] as u32
            } else {
                128
            };
            // BGGR pattern
            let raw_val = if y % 2 == 0 {
                if x % 2 == 0 {
                    b
                } else {
                    g
                }
            } else {
                if x % 2 == 0 {
                    g
                } else {
                    r
                }
            };
            raw.push((raw_val * 257) as u16);
        }
    }
    raw
}

/// Build gamma lookup table (4096 entries covering `[0, 1]`).
///
/// `inv_gamma` is the exponent `1/γ`, derived from the display gamma on the CPU.
pub(crate) fn build_gamma_lut(inv_gamma: f32) -> [f32; 4096] {
    let mut lut = [0.0f32; 4096];
    for i in 0..4096 {
        let x = i as f32 / 4095.0;
        lut[i] = x.powf(inv_gamma);
    }
    lut
}

/// Apply defective pixel correction (DPC) — 3x3 median-based hot pixel removal.
pub(crate) fn apply_dpc(cfa: &[f32], w: usize, h: usize, threshold: f32) -> Vec<f32> {
    let mut out = cfa.to_vec();
    let mut neighbors = [0.0f32; 9];
    for y in 1..h - 1 {
        for x in 1..w - 1 {
            let idx = y * w + x;
            let center = cfa[idx];

            // Collect 3x3 neighborhood into fixed array (no heap alloc)
            let mut ni = 0;
            for dy in -1..=1 {
                for dx in -1..=1 {
                    let nx = (x as isize + dx) as usize;
                    let ny = (y as isize + dy) as usize;
                    neighbors[ni] = cfa[ny * w + nx];
                    ni += 1;
                }
            }
            // Insertion sort for 9 elements (fast: O(9) swaps)
            for i in 1..9 {
                let key = neighbors[i];
                let mut j = i;
                while j > 0 && neighbors[j - 1] > key {
                    neighbors[j] = neighbors[j - 1];
                    j -= 1;
                }
                neighbors[j] = key;
            }
            let median = neighbors[4];

            if (center - median).abs() > threshold {
                out[idx] = median;
            }
        }
    }
    out
}

/// Apply Gaussian denoise — 3x3 blur with strength blend.
pub(crate) fn apply_gaussian_denoise(raw: &[f32], w: usize, h: usize, strength: f32) -> Vec<f32> {
    if strength <= 0.0 {
        return raw.to_vec();
    }
    let kernel: [f32; 9] = [1.0, 2.0, 1.0, 2.0, 4.0, 2.0, 1.0, 2.0, 1.0];
    let k_sum: f32 = kernel.iter().sum();
    let mut out = raw.to_vec();

    for y in 1..h - 1 {
        for x in 1..w - 1 {
            let mut sum = 0.0f32;
            for ky in 0..3 {
                for kx in 0..3 {
                    let px = (x as isize + kx as isize - 1) as usize;
                    let py = (y as isize + ky as isize - 1) as usize;
                    sum += raw[py * w + px] * kernel[ky * 3 + kx];
                }
            }
            let blurred = sum / k_sum;
            let idx = y * w + x;
            out[idx] = raw[idx] * (1.0 - strength) + blurred * strength;
        }
    }
    out
}

/// Apply black level correction + white balance on raw CFA.
///
/// `blc` and `gains` are four-element arrays in RGGB plane order
/// `[TL=R, TR=Gr, BL=Gb, BR=B]` (i.e. `[R, G, G, B]` channel-wise). For a
/// sensor whose planes carry a different colour per `pattern`, each physical
/// quad plane receives the blc/gain of the channel it actually holds, as given
/// by [`crate::bayer_planes::plane_channels(pattern)`]. Pattern 0 (RGGB)
/// reduces to the historical per-plane indexing byte-for-byte.
pub(crate) fn apply_blc_wb_raw(
    float: &[f32],
    width: usize,
    height: usize,
    blc: &[f32; 4],
    gains: &[f32; 4],
    pattern: i32,
) -> Vec<f32> {
    let mut out = float.to_vec();
    // Channel (0=R, 1=G, 2=B) held by each physical quad plane TL,TR,BL,BR.
    let planes = crate::bayer_planes::plane_channels(pattern);
    for y in 0..height {
        for x in 0..width {
            let idx = y * width + x;
            let quad = (y % 2) * 2 + (x % 2); // 0=TL, 1=TR, 2=BL, 3=BR
            let ch = planes[quad];
            // Map channel -> index into the [R, G, G, B] array while keeping
            // pattern 0 (RGGB) identical to the historical per-plane indexing:
            // plane_channels(0) = [0,1,1,2] and plane i used to index blc[i]/gains[i].
            let gi = match ch {
                0 => 0,
                2 => 3,
                _ => {
                    if quad == 1 {
                        1
                    } else {
                        2
                    }
                }
            };
            let val = (float[idx] - blc[gi]) * gains[gi];
            out[idx] = val.clamp(0.0, 1.0);
        }
    }
    out
}

/// Apply lens shading correction — radial gain model.
pub(crate) fn apply_lsc(raw: &[f32], w: usize, h: usize, k: f32) -> Vec<f32> {
    if k <= 0.0 {
        return raw.to_vec();
    }
    let cx = (w - 1) as f32 / 2.0;
    let cy = (h - 1) as f32 / 2.0;
    let max_r2 = cx * cx + cy * cy;
    let mut out = raw.to_vec();
    for y in 0..h {
        for x in 0..w {
            let dx = x as f32 - cx;
            let dy = y as f32 - cy;
            let r2 = dx * dx + dy * dy;
            let gain = 1.0 + k * r2 / max_r2;
            let idx = y * w + x;
            out[idx] = (raw[idx] * gain).min(1.0);
        }
    }
    out
}

/// Apply 3x3 color correction matrix to RGB.
#[allow(dead_code)]
pub(crate) fn apply_ccm(rgb: &[f32], matrix: &[f32; 9]) -> Vec<f32> {
    let count = rgb.len() / 3;
    let mut out = Vec::with_capacity(rgb.len());
    for i in 0..count {
        let idx = i * 3;
        let r = rgb[idx];
        let g = rgb[idx + 1];
        let b = rgb[idx + 2];
        let nr = (matrix[0] * r + matrix[1] * g + matrix[2] * b).clamp(0.0, 1.0);
        let ng = (matrix[3] * r + matrix[4] * g + matrix[5] * b).clamp(0.0, 1.0);
        let nb = (matrix[6] * r + matrix[7] * g + matrix[8] * b).clamp(0.0, 1.0);
        out.push(nr);
        out.push(ng);
        out.push(nb);
    }
    out
}

/// Apply tone curve: gamma (via 4096-entry LUT), contrast, brightness, saturation, unsharp mask.
pub(crate) fn apply_tone(rgb: &[f32], params: &ToneParams, w: usize, h: usize) -> Vec<f32> {
    let inv_gamma = if params.gamma > 0.0 {
        1.0 / params.gamma
    } else {
        1.0
    };
    let contrast = params.contrast;
    let brightness = params.brightness;
    let saturation = params.saturation;
    let sharpness = params.sharpness;

    let count = rgb.len() / 3;
    let mut toned = Vec::with_capacity(rgb.len());

    // Build gamma lookup table (4096 entries, ~16KB)
    let gamma_lut = build_gamma_lut(inv_gamma);

    for i in 0..count {
        let idx = i * 3;
        let r_in = rgb[idx];
        let g_in = rgb[idx + 1];
        let b_in = rgb[idx + 2];

        // Gamma via LUT (avoid powf — 50-100× faster)
        let mut r = gamma_lut[((r_in * 4095.0f32).min(4095.0) as usize) & 4095];
        let mut g = gamma_lut[((g_in * 4095.0f32).min(4095.0) as usize) & 4095];
        let mut b = gamma_lut[((b_in * 4095.0f32).min(4095.0) as usize) & 4095];

        r = ((r - 0.5) * contrast) + 0.5;
        g = ((g - 0.5) * contrast) + 0.5;
        b = ((b - 0.5) * contrast) + 0.5;

        r += brightness;
        g += brightness;
        b += brightness;

        let luma = 0.299 * r + 0.587 * g + 0.114 * b;
        r = luma + (r - luma) * saturation;
        g = luma + (g - luma) * saturation;
        b = luma + (b - luma) * saturation;

        toned.push(r.clamp(0.0, 1.0));
        toned.push(g.clamp(0.0, 1.0));
        toned.push(b.clamp(0.0, 1.0));
    }

    // Apply unsharp mask edge enhancement
    if sharpness > 0.0 {
        apply_unsharp_mask(&mut toned, w, h, sharpness);
    }

    toned
}

/// Apply unsharp mask edge enhancement — 3x3 Laplacian.
pub(crate) fn apply_unsharp_mask(rgb: &mut [f32], w: usize, h: usize, strength: f32) {
    if w < 3 || h < 3 {
        return;
    }
    // The Laplacian must read the ORIGINAL image: convolving in place feeds
    // each rewritten pixel back into its neighbours' taps, which oscillates
    // and saturates (a constant field grew a CFA-period 0/1 checkerboard).
    let source = rgb.to_vec();
    let laplacian: [f32; 9] = [0.0, -1.0, 0.0, -1.0, 4.0, -1.0, 0.0, -1.0, 0.0];
    for y in 1..h - 1 {
        for x in 1..w - 1 {
            let idx = (y * w + x) * 3;
            for c in 0..3 {
                let mut edge = 0.0f32;
                for ky in 0..3 {
                    for kx in 0..3 {
                        let px = x + kx - 1;
                        let py = y + ky - 1;
                        edge += source[(py * w + px) * 3 + c] * laplacian[ky * 3 + kx];
                    }
                }
                rgb[idx + c] = (source[idx + c] + edge * strength).clamp(0.0, 1.0);
            }
        }
    }
}

/// Apply AE gain to RGB.
#[allow(dead_code)]
pub(crate) fn apply_ae_gain(rgb: &[f32], gain: f32) -> Vec<f32> {
    if (gain - 1.0).abs() < 0.001 {
        return rgb.to_vec();
    }
    rgb.iter().map(|&v| (v * gain).min(1.0)).collect()
}

/// Calculate AE gain targeting 18% gray from RGB stats.
pub(crate) fn calculate_ae_gain(rgb: &[f32]) -> f32 {
    let target_luma = 0.18;
    let count = rgb.len() / 3;
    if count == 0 {
        return 1.0;
    }
    let mut sum_luma = 0.0f64;
    for i in 0..count {
        let idx = i * 3;
        let luma =
            0.299 * rgb[idx] as f64 + 0.587 * rgb[idx + 1] as f64 + 0.114 * rgb[idx + 2] as f64;
        sum_luma += luma;
    }
    let mean_luma = sum_luma / count as f64;
    if mean_luma > 0.0 {
        (target_luma / mean_luma).min(4.0) as f32
    } else {
        1.0
    }
}

/// Calculate auto white balance gains using gray world assumption on raw CFA.
#[allow(dead_code)]
pub(crate) fn calculate_awb_gains(cfa: &[f32], width: usize, height: usize) -> [f32; 4] {
    let mut sum_r = 0.0f32;
    let mut sum_gr = 0.0f32;
    let mut sum_gb = 0.0f32;
    let mut sum_b = 0.0f32;
    let mut count_r = 0u32;
    let mut count_gr = 0u32;
    let mut count_gb = 0u32;
    let mut count_b = 0u32;

    for y in 0..height {
        for x in 0..width {
            let v = cfa[y * width + x];
            if y % 2 == 0 {
                if x % 2 == 0 {
                    sum_b += v;
                    count_b += 1;
                } else {
                    sum_gb += v;
                    count_gb += 1;
                }
            } else {
                if x % 2 == 0 {
                    sum_gr += v;
                    count_gr += 1;
                } else {
                    sum_r += v;
                    count_r += 1;
                }
            }
        }
    }

    let avg_r = sum_r / count_r.max(1) as f32;
    let avg_gr = sum_gr / count_gr.max(1) as f32;
    let avg_gb = sum_gb / count_gb.max(1) as f32;
    let avg_b = sum_b / count_b.max(1) as f32;
    let avg_g = (avg_gr + avg_gb) / 2.0;

    let r_gain = if avg_r > 0.0 {
        (avg_g / avg_r).clamp(0.25, 4.0)
    } else {
        1.0
    };
    let gr_gain = if avg_gr > 0.0 {
        (avg_g / avg_gr).clamp(0.25, 4.0)
    } else {
        1.0
    };
    let gb_gain = if avg_gb > 0.0 {
        (avg_g / avg_gb).clamp(0.25, 4.0)
    } else {
        1.0
    };
    let b_gain = if avg_b > 0.0 {
        (avg_g / avg_b).clamp(0.25, 4.0)
    } else {
        1.0
    };

    [r_gain, gr_gain, gb_gain, b_gain]
}

/// Display output: resize (nearest neighbor) + convert to UINT8 BGRA.
#[allow(dead_code)]
pub(crate) fn display_output(rgb: &[f32], src_w: usize, src_h: usize, target_w: usize) -> Vec<u8> {
    if rgb.len() < 3 {
        return Vec::new();
    }
    let target_h = if target_w < src_w {
        (src_h as f32 * target_w as f32 / src_w as f32) as usize
    } else {
        src_h
    };
    let mut out = vec![0u8; target_w * target_h * 4];
    for y in 0..target_h {
        for x in 0..target_w {
            let sx = x * src_w / target_w;
            let sy = y * src_h / target_h;
            let src_idx = (sy * src_w + sx) * 3;
            let dst_idx = (y * target_w + x) * 4;
            if src_idx + 2 < rgb.len() {
                out[dst_idx] = (rgb[src_idx] * 255.0) as u8;
                out[dst_idx + 1] = (rgb[src_idx + 1] * 255.0) as u8;
                out[dst_idx + 2] = (rgb[src_idx + 2] * 255.0) as u8;
                out[dst_idx + 3] = 255;
            }
        }
    }
    out
}

/// False Color Suppression — edge-aware chroma desaturation (in-place).
pub(crate) fn apply_fcs(rgb: &mut [f32], w: usize, h: usize, strength: f32) {
    if strength <= 0.0 || rgb.len() < 9 {
        return;
    }
    // 3x5 edge detection kernel (openISP style)
    let kernel: [f32; 15] = [
        -0.125, 0.0, -0.125, 0.0, -0.125, -0.125, 0.0, 1.0, 0.0, -0.125, -0.125, 0.0, -0.125, 0.0,
        -0.125,
    ];
    let gain = strength * 0.125;
    for y in 0..h {
        for x in 0..w {
            let idx = (y * w + x) * 3;
            if idx + 2 >= rgb.len() {
                continue;
            }
            let mut edge_y = 0.0f32;
            for ky in 0..3 {
                for kx in 0..5 {
                    let py = y as isize + ky as isize - 1;
                    let px = x as isize + kx as isize - 2;
                    if py < 0 || py >= h as isize || px < 0 || px >= w as isize {
                        continue;
                    }
                    let p_idx = (py as usize * w + px as usize) * 3;
                    if p_idx + 2 >= rgb.len() {
                        continue;
                    }
                    let lum = 0.299 * rgb[p_idx] + 0.587 * rgb[p_idx + 1] + 0.114 * rgb[p_idx + 2];
                    edge_y += lum * kernel[ky * 5 + kx];
                }
            }
            let edge_strength = (edge_y.abs() * gain).clamp(0.0, 1.0);
            let atten = 1.0 - edge_strength;
            let r = rgb[idx];
            let g = rgb[idx + 1];
            let b = rgb[idx + 2];
            let luma = 0.299 * r + 0.587 * g + 0.114 * b;
            rgb[idx] = luma + (r - luma) * atten;
            rgb[idx + 1] = luma + (g - luma) * atten;
            rgb[idx + 2] = luma + (b - luma) * atten;
        }
    }
}

/// Local Dynamic Contrast Improvement — integral-image-based local contrast stretch.
/// Uses prefix sum (integral image) for O(1) box filter instead of O(r²) naive loop.
pub(crate) fn apply_ldci(rgb: &[f32], w: usize, h: usize, strength: f32) -> Vec<f32> {
    if strength <= 0.0 || rgb.len() < 9 {
        return rgb.to_vec();
    }
    let mut out = vec![0.0f32; rgb.len()];
    let radius: usize = 4; // 9x9 box

    // Build luminance integral image (prefix sum)
    // ii[y][x] = sum of luma for all pixels (0..y, 0..x)
    let mut ii = vec![0.0f32; (h + 1) * (w + 1)];
    for y in 0..h {
        let row_sum = y * w * 3;
        let ii_row = (y + 1) * (w + 1);
        let ii_prev = y * (w + 1);
        let mut row_acc = 0.0f32;
        for x in 0..w {
            let idx = row_sum + x * 3;
            let luma = 0.299 * rgb[idx] + 0.587 * rgb[idx + 1] + 0.114 * rgb[idx + 2];
            row_acc += luma;
            ii[ii_row + x + 1] = ii[ii_prev + x + 1] + row_acc;
        }
    }

    let r = radius;
    for y in 0..h {
        for x in 0..w {
            let idx = (y * w + x) * 3;
            if idx + 2 >= rgb.len() {
                continue;
            }
            let r_val = rgb[idx];
            let g = rgb[idx + 1];
            let b = rgb[idx + 2];
            let luma = 0.299 * r_val + 0.587 * g + 0.114 * b;

            // Box sum via integral image (4 lookups)
            let y0 = y.saturating_sub(r);
            let y1 = (y + r + 1).min(h);
            let x0 = x.saturating_sub(r);
            let x1 = (x + r + 1).min(w);
            let area = ((y1 - y0) * (x1 - x0)) as f32;
            let sum = ii[y1 * (w + 1) + x1] - ii[y0 * (w + 1) + x1] - ii[y1 * (w + 1) + x0]
                + ii[y0 * (w + 1) + x0];
            let local_mean = sum / area.max(1.0);

            let local_contrast = luma - local_mean;
            let boost = local_contrast * strength.clamp(0.0, 1.0);
            let enhanced_luma = (luma + boost).clamp(0.0, 1.0);
            let scale = if luma > 0.001 {
                enhanced_luma / luma
            } else {
                1.0
            };
            out[idx] = (r_val * scale).clamp(0.0, 1.0);
            out[idx + 1] = (g * scale).clamp(0.0, 1.0);
            out[idx + 2] = (b * scale).clamp(0.0, 1.0);
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_build_gamma_lut() {
        let lut = build_gamma_lut(2.2);
        assert_eq!(lut.len(), 4096);
        assert!((lut[0] - 0.0).abs() < 0.001);
        // At i=4095, x=1.0, so 1.0^2.2 = 1.0
        assert!((lut[4095] - 1.0).abs() < 0.001);
        // Monotonically increasing
        for i in 1..4096 {
            assert!(lut[i] >= lut[i - 1]);
        }
    }

    #[test]
    fn test_apply_tone_gamma_is_display_gamma() {
        let params = ToneParams {
            contrast: 1.0,
            brightness: 0.0,
            gamma: 2.2,
            saturation: 1.0,
            sharpness: 0.0,
            ..Default::default()
        };
        let out = apply_tone(&[0.25, 0.25, 0.25], &params, 1, 1);
        let expected = 0.25f32.powf(1.0 / 2.2);
        assert!(
            (out[0] - expected).abs() < 0.01,
            "gamma must be encoded as pow(x, 1/gamma): {} vs {}",
            out[0],
            expected
        );
    }

    #[test]
    fn test_apply_ccm_identity() {
        let identity = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
        let rgb = vec![0.5, 0.3, 0.8, 0.1, 0.9, 0.2];
        let result = apply_ccm(&rgb, &identity);
        assert!((result[0] - 0.5).abs() < 0.001);
        assert!((result[1] - 0.3).abs() < 0.001);
        assert!((result[2] - 0.8).abs() < 0.001);
    }

    #[test]
    fn test_apply_ae_gain() {
        let rgb = vec![0.1, 0.2, 0.3];
        let result = apply_ae_gain(&rgb, 2.0);
        assert!((result[0] - 0.2).abs() < 0.001);
        assert!((result[1] - 0.4).abs() < 0.001);
        assert!((result[2] - 0.6).abs() < 0.001);
    }

    #[test]
    fn test_apply_ae_gain_noop() {
        let rgb = vec![0.1, 0.2, 0.3];
        let result = apply_ae_gain(&rgb, 1.0);
        assert_eq!(result, rgb);
    }

    #[test]
    fn test_apply_blc_wb_raw() {
        // Small values within [0,1] range
        let raw = vec![0.5, 0.3, 0.4, 0.6]; // 2x2 Bayer RGGB
        let blc = [0.05, 0.02, 0.02, 0.05];
        let wb = [1.0, 1.0, 1.0, 1.0];
        let result = apply_blc_wb_raw(&raw, 2, 2, &blc, &wb, 0);
        // R at (0,0): (0.5 - 0.05) * 1.0 = 0.45
        assert!((result[0] - 0.45).abs() < 0.001);
        // Gr at (0,1): (0.3 - 0.02) * 1.0 = 0.28
        assert!((result[1] - 0.28).abs() < 0.001);
    }

    #[test]
    fn test_apply_blc_wb_raw_follows_pattern() {
        // Each physical quad plane must receive the blc/gain of the channel it
        // actually holds for the given pattern. Use distinct blc/gain per
        // channel so a wrong plane mapping shows up as a wrong value. The
        // inputs are normalized ([0,1]) like the real call path - the output
        // is clamped to that range.
        let blc = [0.1, 0.2, 0.3, 0.4]; // [R, G, G, B] array
        let gains = [1.0, 1.0, 1.0, 1.0];
        let raw = vec![0.9f32; 16]; // 4x4 uniform
        for pattern in 0..4 {
            let planes = crate::bayer_planes::plane_channels(pattern);
            let result = apply_blc_wb_raw(&raw, 4, 4, &blc, &gains, pattern);
            for y in 0..4 {
                for x in 0..4 {
                    let idx = y * 4 + x;
                    let quad = (y % 2) * 2 + (x % 2);
                    let ch = planes[quad];
                    let gi = match ch {
                        0 => 0,
                        2 => 3,
                        _ => {
                            if quad == 1 {
                                1
                            } else {
                                2
                            }
                        }
                    };
                    let expected = ((0.9 - blc[gi]) * gains[gi]).clamp(0.0, 1.0);
                    assert!(
                        (result[idx] - expected).abs() < 1e-6,
                        "pattern {pattern} quad {quad:?} ch {ch} at ({x},{y}): got {}, expected {}",
                        result[idx],
                        expected
                    );
                }
            }
        }
        // Pattern 0 (RGGB) keeps the historical per-plane indexing byte-for-byte.
        let rggb = apply_blc_wb_raw(&raw, 4, 4, &blc, &gains, 0);
        // Quad positions in the 4-wide row-major buffer: TL=0, TR=1, BL=4, BR=5.
        assert!((rggb[0] - 0.8).abs() < 1e-6); // TL=R -> blc[0]
        assert!((rggb[1] - 0.7).abs() < 1e-6); // TR=G -> blc[1]
        assert!((rggb[4] - 0.6).abs() < 1e-6); // BL=G -> blc[2]
        assert!((rggb[5] - 0.5).abs() < 1e-6); // BR=B -> blc[3]
    }

    #[test]
    fn test_generate_simulated_raw() {
        // 2 pixels RGBA = 8 bytes, width=2, height=1
        let rgba = vec![255u8, 128, 64, 255, 0, 200, 100, 255];
        let raw = generate_simulated_raw(2, 1, &rgba);
        assert_eq!(raw.len(), 2); // width * height pixels
        assert!(raw[0] > 0);
    }

    #[test]
    fn test_apply_lsc_center() {
        let w = 4;
        let h = 4;
        let raw = vec![1.0f32; w * h];
        let result = apply_lsc(&raw, w, h, 0.1);
        assert!(result[w * 2 + 2] > 0.95);
    }

    #[test]
    fn test_display_output() {
        let rgb = vec![0.5f32; 3 * 10 * 10]; // 10x10 RGB
        let out = display_output(&rgb, 10, 10, 10);
        // Output is RGBA (4 channels)
        assert_eq!(out.len(), 10 * 10 * 4);
        assert!(out[0] > 120 && out[0] < 140);
    }

    #[test]
    fn test_calculate_awb_gains_uniform() {
        // Uniform CFA should give equal gains
        let cfa = vec![100.0, 100.0, 100.0, 100.0];
        let gains = calculate_awb_gains(&cfa, 2, 2);
        // All gains should be ~1.0 for uniform input
        assert!(gains[0] > 0.9 && gains[0] < 1.1, "R gain={}", gains[0]);
    }

    #[test]
    fn unsharp_mask_keeps_a_constant_field_constant() {
        // In-place convolution used to oscillate here (each rewritten pixel fed
        // back into its neighbours' taps), growing a CFA-period 0/1 pattern.
        let (w, h) = (64usize, 48usize);
        let mut rgb = vec![0.4f32; w * h * 3];
        apply_unsharp_mask(&mut rgb, w, h, 1.0);
        for (i, v) in rgb.iter().enumerate() {
            assert!((v - 0.4).abs() < 1e-6, "pixel {i} moved to {v}");
        }
    }
}
