//! Demosaic — Malvar (2004) gradient-based directional demosaicing.
//!
//! Ported from `cpu.rs` to reduce file size. Contains all demosaic-related
//! functions: Malvar demosaic, interpolate helpers, and Bayer-to-quad conversion.

/// Malvar gradient-based demosaic: raw CFA → RGB.
///
/// Implements the algorithm from:
///   Malvar, He, and Cutler, "High-Quality Linear Interpolation for
///   Demosaicing of Bayer-Patterned Color Images" (2004).
///
/// Works on single-channel float CFA data of size H×W. Which quad site holds
/// red/green/blue is derived from `pattern` via [`crate::bayer_planes::plane_channels`],
/// so every Bayer pattern is demosaiced with its own quad layout instead of
/// hardcoding one. Pattern 0 (RGGB) uses the RGGB layout (TL=R, TR=G, BL=G,
/// BR=B), matching the plane order assumed by `apply_blc_wb_raw`,
/// `bayer_to_quads` and `compute_calibration_stats` elsewhere in the CPU path.
/// Output is interleaved RGB float (H×W×3).
pub(crate) fn demosaic_malvar(
    cfa: &[f32],
    width: usize,
    height: usize,
    pattern: i32,
    _awb: Option<&[f32; 3]>,
) -> Vec<f32> {
    let total = width * height;
    let mut rgb = vec![0.0f32; total * 3];

    // Quad site (row % 2, col % 2) of the red and blue pixels for this pattern.
    let (red_site, blue_site) = bayer_site_parity(pattern);

    // Phase 1: Interpolate green at red and blue pixels
    for y in 0..height {
        for x in 0..width {
            let parity = (y % 2, x % 2);
            let is_red = parity == red_site;
            let is_blue = parity == blue_site;

            let cfa_val = cfa[y * width + x];

            if is_red {
                let g = interpolate_green_at_rb(cfa, width, height, x, y);
                set_rgb(&mut rgb, x, y, width, cfa_val, g, 0.0);
            } else if is_blue {
                let g = interpolate_green_at_rb(cfa, width, height, x, y);
                set_rgb(&mut rgb, x, y, width, 0.0, g, cfa_val);
            } else {
                // Green pixel: interpolate R toward the red site and B toward
                // the blue site, whichever direction each lies in.
                let r = interpolate_red_at_green(cfa, width, height, x, y, red_site);
                let b = interpolate_blue_at_green(cfa, width, height, x, y, blue_site);
                set_rgb(&mut rgb, x, y, width, r, cfa_val, b);
            }
        }
    }

    // Phase 2: Interpolate R and B at green pixels (already done above)
    // Phase 3: Interpolate R at B and B at R
    for y in 0..height {
        for x in 0..width {
            let parity = (y % 2, x % 2);
            let is_red = parity == red_site;
            let is_blue = parity == blue_site;
            let idx = (y * width + x) * 3;
            let g = rgb[idx + 1];

            if is_red {
                let b = interpolate_blue_at_red(cfa, width, height, x, y, g);
                rgb[idx + 2] = b;
            } else if is_blue {
                let r = interpolate_red_at_blue(cfa, width, height, x, y, g);
                rgb[idx] = r;
            }
        }
    }

    rgb
}

/// Quad site `(row % 2, col % 2)` of the red and blue pixels for `pattern`.
///
/// Quad `q = (row % 2) * 2 + (col % 2)` is 0=TL, 1=TR, 2=BL, 3=BR, and
/// `plane_channels(pattern)[q]` is the channel sitting in that plane; red is
/// channel 0 and blue channel 2.
fn bayer_site_parity(pattern: i32) -> ((usize, usize), (usize, usize)) {
    let planes = crate::bayer_planes::plane_channels(pattern);
    let mut red = (0usize, 0usize);
    let mut blue = (0usize, 0usize);
    for (quad, &ch) in planes.iter().enumerate() {
        let site = (quad >> 1, quad & 1usize);
        match ch {
            0 => red = site,
            2 => blue = site,
            _ => {}
        }
    }
    (red, blue)
}

/// Interpolate green at a red or blue pixel using directional gradients.
fn interpolate_green_at_rb(cfa: &[f32], width: usize, height: usize, x: usize, y: usize) -> f32 {
    // Compute horizontal and vertical gradients
    let left = if x > 0 {
        cfa[y * width + (x - 1)]
    } else {
        cfa[y * width + x]
    };
    let right = if x + 1 < width {
        cfa[y * width + (x + 1)]
    } else {
        cfa[y * width + x]
    };
    let up = if y > 0 {
        cfa[(y - 1) * width + x]
    } else {
        cfa[y * width + x]
    };
    let down = if y + 1 < height {
        cfa[(y + 1) * width + x]
    } else {
        cfa[y * width + x]
    };

    let center = cfa[y * width + x];
    let dh = (center - left).abs() + (center - right).abs();
    let dv = (center - up).abs() + (center - down).abs();

    if dh < dv {
        // Horizontal interpolation
        let g2 = if x > 0 {
            cfa[y * width + (x - 1)]
        } else {
            cfa[y * width + x]
        };
        let g4 = if x + 1 < width {
            cfa[y * width + (x + 1)]
        } else {
            cfa[y * width + x]
        };
        (g2 + g4) / 2.0
    } else if dv < dh {
        // Vertical interpolation
        let g1 = if y > 0 {
            cfa[(y - 1) * width + x]
        } else {
            cfa[y * width + x]
        };
        let g3 = if y + 1 < height {
            cfa[(y + 1) * width + x]
        } else {
            cfa[y * width + x]
        };
        (g1 + g3) / 2.0
    } else {
        // Equal gradients: average all four
        let g1 = if y > 0 {
            cfa[(y - 1) * width + x]
        } else {
            cfa[y * width + x]
        };
        let g2 = if x > 0 {
            cfa[y * width + (x - 1)]
        } else {
            cfa[y * width + x]
        };
        let g3 = if y + 1 < height {
            cfa[(y + 1) * width + x]
        } else {
            cfa[y * width + x]
        };
        let g4 = if x + 1 < width {
            cfa[y * width + (x + 1)]
        } else {
            cfa[y * width + x]
        };
        (g1 + g2 + g3 + g4) / 4.0
    }
}

/// Interpolate red at a blue pixel using color differences with the green channel.
fn interpolate_red_at_blue(
    cfa: &[f32],
    width: usize,
    height: usize,
    x: usize,
    y: usize,
    _g: f32,
) -> f32 {
    // R at B: average of 4 diagonal neighbors
    let mut sum = 0.0f32;
    let mut cnt = 0u32;
    let neighbors = [(-1, -1), (-1, 1), (1, -1), (1, 1)];
    for &(dx, dy) in &neighbors {
        let nx = x as isize + dx;
        let ny = y as isize + dy;
        if nx >= 0 && nx < width as isize && ny >= 0 && ny < height as isize {
            sum += cfa[ny as usize * width + nx as usize];
            cnt += 1;
        }
    }
    if cnt > 0 {
        sum / cnt as f32
    } else {
        0.0
    }
}

/// Interpolate blue at a red pixel using color differences with the green channel.
fn interpolate_blue_at_red(
    cfa: &[f32],
    width: usize,
    height: usize,
    x: usize,
    y: usize,
    _g: f32,
) -> f32 {
    // B at R: average of 4 diagonal neighbors
    let mut sum = 0.0f32;
    let mut cnt = 0u32;
    let neighbors = [(-1, -1), (-1, 1), (1, -1), (1, 1)];
    for &(dx, dy) in &neighbors {
        let nx = x as isize + dx;
        let ny = y as isize + dy;
        if nx >= 0 && nx < width as isize && ny >= 0 && ny < height as isize {
            sum += cfa[ny as usize * width + nx as usize];
            cnt += 1;
        }
    }
    if cnt > 0 {
        sum / cnt as f32
    } else {
        0.0
    }
}

/// Interpolate red at a green pixel, looking toward the red quad site.
fn interpolate_red_at_green(
    cfa: &[f32],
    width: usize,
    height: usize,
    x: usize,
    y: usize,
    red_site: (usize, usize),
) -> f32 {
    let gp = (y % 2, x % 2);
    // Parity of the vertical neighbours (y±1, x) and horizontal neighbours (y, x±1).
    let vertical = (1 - gp.0, gp.1);
    let red_vertical = vertical == red_site; // otherwise red lies horizontally

    let mut sum = 0.0f32;
    let mut cnt = 0u32;

    if red_vertical {
        if y > 0 {
            sum += cfa[(y - 1) * width + x];
            cnt += 1;
        }
        if y + 1 < height {
            sum += cfa[(y + 1) * width + x];
            cnt += 1;
        }
    } else {
        if x > 0 {
            sum += cfa[y * width + (x - 1)];
            cnt += 1;
        }
        if x + 1 < width {
            sum += cfa[y * width + (x + 1)];
            cnt += 1;
        }
    }

    if cnt > 0 {
        sum / cnt as f32
    } else {
        0.0
    }
}

/// Interpolate blue at a green pixel, looking toward the blue quad site.
fn interpolate_blue_at_green(
    cfa: &[f32],
    width: usize,
    height: usize,
    x: usize,
    y: usize,
    blue_site: (usize, usize),
) -> f32 {
    let gp = (y % 2, x % 2);
    let vertical = (1 - gp.0, gp.1);
    let blue_vertical = vertical == blue_site; // otherwise blue lies horizontally

    let mut sum = 0.0f32;
    let mut cnt = 0u32;

    if blue_vertical {
        if y > 0 {
            sum += cfa[(y - 1) * width + x];
            cnt += 1;
        }
        if y + 1 < height {
            sum += cfa[(y + 1) * width + x];
            cnt += 1;
        }
    } else {
        if x > 0 {
            sum += cfa[y * width + (x - 1)];
            cnt += 1;
        }
        if x + 1 < width {
            sum += cfa[y * width + (x + 1)];
            cnt += 1;
        }
    }

    if cnt > 0 {
        sum / cnt as f32
    } else {
        0.0
    }
}

/// Set an RGB pixel in the output buffer.
fn set_rgb(rgb: &mut [f32], x: usize, y: usize, width: usize, r: f32, g: f32, b: f32) {
    let idx = (y * width + x) * 3;
    if idx + 2 < rgb.len() {
        rgb[idx] = r;
        rgb[idx + 1] = g;
        rgb[idx + 2] = b;
    }
}

/// Split flat raw Bayer data into 4-channel quad format for calibration stats.
///
/// Takes a flat `[H*W]` float array of raw Bayer pixels (RGGB pattern)
/// and produces a flat `[4 * ((H+1)/2) * ((W+1)/2)]` array where each of
/// the 4 channels represents one Bayer quadrant.
pub fn bayer_to_quads(bayer: &[f32], w: usize, h: usize) -> Vec<f32> {
    let qh = h.div_ceil(2);
    let qw = w.div_ceil(2);
    let mut quads = vec![0.0f32; 4 * qh * qw];

    for y in 0..h {
        let qy = y / 2;
        for x in 0..w {
            let qx = x / 2;
            let chan = ((y & 1) << 1) | (x & 1); // 0=TL=R, 1=TR=Gr, 2=BL=Gb, 3=BR=B
            let src = y * w + x;
            let dst = chan * (qh * qw) + qy * qw + qx;
            if src < bayer.len() && dst < quads.len() {
                quads[dst] = bayer[src];
            }
        }
    }

    quads
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_bayer_to_quads_basic() {
        // 4x4 Bayer RGGB
        let bayer = vec![
            0.8, 0.2, 0.3, 0.9, 0.1, 0.7, 0.6, 0.4, 0.5, 0.3, 0.4, 0.6, 0.2, 0.8, 0.7, 0.1,
        ];
        let quads = bayer_to_quads(&bayer, 4, 4);
        // 4 channels * (2 * 2) = 16 elements
        assert_eq!(quads.len(), 16);
    }

    #[test]
    fn test_bayer_to_quads_2x2() {
        let bayer = vec![0.5, 0.3, 0.4, 0.6];
        let quads = bayer_to_quads(&bayer, 2, 2);
        assert_eq!(quads.len(), 4);
    }

    #[test]
    fn test_bayer_to_quads_keeps_physical_plane_order() {
        // Unique value per pixel: plane `quad` must collect exactly the sites
        // of that physical quad (0=TL, 1=TR, 2=BL, 3=BR) in row-major order.
        // RGGB is the identity case: plane 0 = red, 1 = Gr, 2 = Gb, 3 = blue.
        let bayer: Vec<f32> = (0..16).map(|i| i as f32).collect();
        let quads = bayer_to_quads(&bayer, 4, 4);
        let (qh, qw) = (2usize, 2usize);
        for y in 0..4 {
            for x in 0..4 {
                let quad = (y % 2) * 2 + (x % 2);
                let got = quads[quad * qh * qw + (y / 2) * qw + (x / 2)];
                assert_eq!(got, bayer[y * 4 + x], "quad {quad} at ({x},{y})");
            }
        }
    }

    #[test]
    fn test_demosaic_malvar_basic() {
        // 4x4 uniform CFA → RGB should be approximately uniform
        let cfa = vec![0.5; 16];
        let rgb = demosaic_malvar(&cfa, 4, 4, 0, None);
        assert_eq!(rgb.len(), 4 * 4 * 3);
        // All RGB channels should be close to 0.5
        for i in 0..rgb.len() {
            assert!((rgb[i] - 0.5).abs() < 0.1, "pixel {} = {}", i, rgb[i]);
        }
    }

    #[test]
    fn test_demosaic_malvar_with_awb() {
        let cfa = vec![0.3; 16];
        let awb = [1.2, 1.0, 0.8];
        let rgb = demosaic_malvar(&cfa, 4, 4, 0, Some(&awb));
        assert_eq!(rgb.len(), 48);
    }

    #[test]
    fn test_demosaic_malvar_gradient() {
        // Gradient CFA: left=0.2, right=0.8
        let mut cfa = vec![0.0f32; 16];
        for y in 0..4 {
            for x in 0..4 {
                cfa[y * 4 + x] = if x < 2 { 0.2 } else { 0.8 };
            }
        }
        let rgb = demosaic_malvar(&cfa, 4, 4, 0, None);
        assert_eq!(rgb.len(), 48);
    }

    #[test]
    fn test_demosaic_set_rgb() {
        let mut rgb = vec![0.0f32; 12]; // 2x2 image
        set_rgb(&mut rgb, 0, 0, 2, 1.0, 0.5, 0.25);
        assert!((rgb[0] - 1.0).abs() < 0.001);
        assert!((rgb[1] - 0.5).abs() < 0.001);
        assert!((rgb[2] - 0.25).abs() < 0.001);
    }

    #[test]
    fn test_bayer_site_parity_matches_plane_channels() {
        // Red is channel 0, blue channel 2 of plane_channels(pattern); every
        // pattern must have exactly one red and one blue site.
        let expected = [
            ((0, 0), (1, 1)), // RGGB: TL=R, BR=B
            ((0, 1), (1, 0)), // GRBG: TR=R, BL=B
            ((1, 0), (0, 1)), // GBRG: BL=R, TR=B
            ((1, 1), (0, 0)), // BGGR: BR=R, TL=B
        ];
        for (pattern, &(exp_red, exp_blue)) in expected.iter().enumerate() {
            let (red, blue) = bayer_site_parity(pattern as i32);
            assert_eq!(red, exp_red, "pattern {pattern} red site");
            assert_eq!(blue, exp_blue, "pattern {pattern} blue site");
        }
    }

    #[test]
    fn test_demosaic_malvar_passes_each_site_to_its_channel() {
        // Each quad site carries a distinct value; for every pattern the value
        // of a site must appear exactly in that site's assigned channel at
        // every pixel of that site.
        let site_val: [f32; 4] = [10.0, 20.0, 30.0, 40.0]; // TL, TR, BL, BR
        let (w, h) = (8usize, 8usize);
        for pattern in 0..4 {
            let (red_site, blue_site) = bayer_site_parity(pattern);
            let planes = crate::bayer_planes::plane_channels(pattern);
            let mut cfa = vec![0.0f32; w * h];
            for y in 0..h {
                for x in 0..w {
                    let quad = (y % 2) * 2 + (x % 2);
                    cfa[y * w + x] = site_val[quad];
                }
            }
            let rgb = demosaic_malvar(&cfa, w, h, pattern, None);
            for y in 0..h {
                for x in 0..w {
                    let quad = (y % 2) * 2 + (x % 2);
                    let idx = (y * w + x) * 3;
                    let ch = planes[quad];
                    let expected = site_val[quad];
                    let got = rgb[idx + ch];
                    assert!(
                        (got - expected).abs() < 1e-6,
                        "pattern {pattern} quad {quad:?} ch {ch} at ({x},{y}): got {got}, expected {expected}; red_site={red_site:?} blue_site={blue_site:?}"
                    );
                }
            }
        }
    }
}
