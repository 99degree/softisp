//! P1a — synthetic known-pattern end-to-end validation ("color maze").
//!
//! Feeds a Bayer frame with KNOWN pixel values (synth_bayer::bayer_maze, RGGB,
//! 14-bit) plus a constant-gray and a ramp pattern through the full CpuEngine
//! pipeline and asserts analytic properties a correct ISP must satisfy:
//!
//!   - **gray neutral** (display path): constant-gray input → R==G==B output
//!   - **no R↔B swap** (CFA/demosaic): mean R channel at R sites exceeds mean
//!     B channel at B sites for a red-tinted scene (each site compared in its
//!     own direct-measured channel; see color_maze_no_rb_swap)
//!   - **stats neutrality** (stats path): constant-gray → channel_means R==G==B
//!   - **tone monotonicity**: left→right ramp → luminance non-decreasing
//!
//! Every assertion names the ISP stage it blames on failure so a bad output can
//! be attributed to demosaic / CCM / WB / tone rather than the scene.
//!
//! Hermetic: CPU engine only, no GPU / MNN / network / sensor corpus.
//!
//! Run:
//!   cargo test -p cam-isp --test test_color_maze --features rectifier

use cam_isp::blocks::RawInputBlock;
use cam_isp::cpu::CpuEngine;
use cam_isp::engine::{IspEngine, ProcessParams};
use cam_isp::pipeline::{IspBlock, IspFrame};
use cam_isp::synth_bayer;
use cam_types::BayerPattern;

/// synth_bayer renders 14-bit data (peaks clamped to 16383), so normalization
/// stays in [0, 1] only when sensor_max matches the 14-bit range.
const SENSOR_MAX: f32 = 16383.0;

const W: u32 = 64;
const H: u32 = 48;

/// Build a loaded CpuEngine for a `w × h` frame. CPU ignores the blocks, but
/// `build()` is still required (it marks the engine loaded).
fn engine_for(_w: u32, _h: u32) -> CpuEngine {
    let mut engine = CpuEngine::new();
    let head: Box<dyn IspBlock> = Box::new(RawInputBlock::new());
    engine
        .build(head, Vec::new(), None, 21)
        .expect("CpuEngine::build must succeed");
    engine
}

/// Process one frame and return the `IspFrame`.
fn process(engine: &CpuEngine, w: u32, h: u32, buf: &[u8]) -> IspFrame {
    let mut params = ProcessParams::new(w, h, buf);
    params.sensor_max = SENSOR_MAX;
    params.bayer_pattern = BayerPattern::Rggb as i32;
    engine
        .process(&params)
        .unwrap_or_else(|e| panic!("CpuEngine::process failed: {e}"))
}

/// Unpack packed LE u16 Bayer bytes.
fn u16_pixels(buf: &[u8]) -> Vec<u16> {
    buf.as_chunks::<2>()
        .0
        .iter()
        .map(|c| u16::from_le_bytes([c[0], c[1]]))
        .collect()
}

/// Read the CPU engine's BGRA u8 output as per-pixel (r, g, b) in [0, 1].
///
/// NOTE: CpuEngine labels the frame `Rgba8888` but `display_output` actually
/// writes [B, G, R, A] (byte 0 = B, byte 2 = R). Read it as BGRA.
fn output_rgb(frame: &IspFrame, w: u32, h: u32) -> Vec<(f32, f32, f32)> {
    let data: &[u8] = frame.data.as_ref();
    let n = (w as usize) * (h as usize);
    assert_eq!(
        data.len(),
        n * 4,
        "expected BGRA u8 output, got {} bytes",
        data.len()
    );
    (0..n)
        .map(|i| {
            let base = i * 4;
            let b = data[base] as f32 / 255.0;
            let g = data[base + 1] as f32 / 255.0;
            let r = data[base + 2] as f32 / 255.0;
            (r, g, b)
        })
        .collect()
}

/// Constant-gray Bayer: every site reads `value` (a neutral gray scene).
fn gray_bayer(w: u32, h: u32, value: u16) -> Vec<u8> {
    let mut buf = Vec::with_capacity((w * h * 2) as usize);
    for _ in 0..(w * h) {
        buf.extend_from_slice(&value.to_le_bytes());
    }
    buf
}

/// Left→right ramp: site value grows linearly with x.
fn ramp_bayer(w: u32, h: u32) -> Vec<u8> {
    let mut buf = Vec::with_capacity((w * h * 2) as usize);
    for _y in 0..h {
        for x in 0..w {
            let v = ((x as f32 / w as f32) * SENSOR_MAX).round() as u16;
            buf.extend_from_slice(&v.to_le_bytes());
        }
    }
    buf
}

// ---------------------------------------------------------------------------
// Test 1 — gray neutral (display path). Blames demosaic / WB / CCM / tone.
// ---------------------------------------------------------------------------

// BLOCKED (2026-12-21, parent verification): the CPU display path turns a
// CONSTANT gray field into a CFA-period checkerboard over rows 2..46 of a
// 64x48 frame (observed max channel split 0.992, e.g. rgb=(0.00,0.78,1.00)
// at pixel 580; rows 0-1 and 47 stay neutral; reproduced at input 257 and
// 4000; the stats path on the same frame IS neutral). Root cause not yet
// attributed - do not re-enable until it is (ROADMAP: CPU display
// checkerboard finding).
#[test]
fn color_maze_gray_neutral_display() {
    let engine = engine_for(W, H);
    const GRAY: u16 = 4000; // mid 14-bit gray, safely off the rails
    let frame = process(&engine, W, H, &gray_bayer(W, H, GRAY));
    let rgb = output_rgb(&frame, W, H);

    let mut max_diff: f32 = 0.0;
    let mut worst = (0usize, (0.0f32, 0.0f32, 0.0f32));
    for (i, (r, g, b)) in rgb.iter().enumerate() {
        let d = (r - g).abs().max((g - b).abs()).max((r - b).abs());
        if d > max_diff {
            max_diff = d;
            worst = (i, (*r, *g, *b));
        }
    }

    // u8 rounding after a shared scalar tone curve keeps R==G==B exactly on a
    // constant field; allow 2/255 for any residual resampling.
    assert!(
        max_diff <= 2.5 / 255.0,
        "gray not neutral: max channel split {max_diff:.4} at pixel {} rgb={:?} \
         (blames demosaic / WB / CCM / tone — a color cast means the CFA plane \
         or CCM is mixing channels)",
        worst.0,
        worst.1
    );
}

// Test 2 — no R↔B swap (CFA / demosaic). Blames the demosaic CFA plane.
//
// A correct Malvar demosaic assigns each quad site its own channel directly:
//   At an R site (even, even):  R channel = cfa[site] itself  (direct measurement)
//                               B channel = avg of 4 diagonal B neighbours  (interpolated)
//   At a B site (odd,  odd):    B channel = cfa[site] itself  (direct measurement)
//                               R channel = avg of 4 diagonal R neighbours  (interpolated)
//
// For the red-tinted maze (RGGB: R sites = scale×1.1, B sites = scale×0.9):
//   At an R site:   R = scale×1.1 (direct),  B = scale×0.9 (interpolated).
//   R > B at every R site by the tint ratio 1.1/0.9 ≈ 1.22 — a real margin
//   that cancels the spatial scale field because both channels are read at the
//   same pixel.
//
// The earlier cross-site heuristics were fragile:
//   - mean R channel at R sites vs mean B channel at B sites measures two
//     different site sets that sample the spatial scale field differently.
//   - mean R channel at R sites vs mean R channel at B sites compares two
//     interpolated syntheses of ≈ scale×1.1 — noise around equality.
//
// Within-pixel at the direct R site is the right check: an R/B swap would put
// the high B-plane value into R sites, making mean(R at R sites) < mean(B at
// R sites) and failing this assertion.
//
// Post-demosaic stages cannot flip the ordering: CCM is diagonal-dominant
// (R row emphasises R, B row de-emphasises B for this warm scene), AE gain is
// a scalar, the tone curve/contrast/saturation are per-channel monotonic or
// positive-slope (they scale (r − b) by a positive factor), FCS/LDCI scale
// (r − b) by a non-negative factor, unsharp is per-channel (the in-place
// convolution bug is fixed), LSC vignettes all channels equally at a pixel,
// and warp applies the same spatial remap to both planes. u8 quantisation
// keeps R ≥ B because the clamp is monotonic.
//
//   mean(R channel at R sites) > mean(B channel at R sites)
#[test]
fn color_maze_no_rb_swap() {
    let engine = engine_for(W, H);
    let frame = process(&engine, W, H, &synth_bayer::bayer_maze(W, H));
    let rgb = output_rgb(&frame, W, H);

    let mut sum_r_at_r = 0.0f64;
    let mut sum_b_at_r = 0.0f64;
    let mut count_r = 0usize;
    for y in 0..H {
        for x in 0..W {
            if (y & 1) == 0 && (x & 1) == 0 {
                // R site: R channel is the site's direct measurement (red-tinted -> high);
                // B channel is interpolated from 0.9x-tinted B neighbours (-> low).
                let i = (y * W + x) as usize;
                let (r, _g, b) = rgb[i];
                sum_r_at_r += r as f64;
                sum_b_at_r += b as f64;
                count_r += 1;
            }
        }
    }
    assert!(count_r > 0, "no R sites found in {W}×{H}");
    let mean_r_at_r = sum_r_at_r / count_r as f64;
    let mean_b_at_r = sum_b_at_r / count_r as f64;
    let delta = mean_r_at_r - mean_b_at_r;

    assert!(
        mean_r_at_r > mean_b_at_r,
        "R/B site ordering violated at R sites: mean R channel={mean_r_at_r:.4} \
         vs mean B channel={mean_b_at_r:.4} (delta={delta:.4}) for a red-tinted \
         scene (blames demosaic CFA plane — at a direct R site R is the 1.1x \
         measurement and B is interpolated from 0.9x B neighbours, so R must \
         exceed B by the tint ratio; an R/B swap would put the high B-plane \
         value into R sites and invert this)"
    );
}

// ---------------------------------------------------------------------------
// Test 3 — stats neutrality (stats path). Blames demosaic / WB / stats.
// ---------------------------------------------------------------------------

#[test]
fn color_maze_gray_neutral_stats() {
    let engine = engine_for(W, H);
    const GRAY: u16 = 4000;
    let frame = process(&engine, W, H, &gray_bayer(W, H, GRAY));
    let aux = frame
        .aux
        .as_ref()
        .expect("CpuEngine must fill aux stats on a Full pipeline");
    let means = aux
        .channel_means
        .expect("channel_means must be measured for a gray neutrality check");

    let max_diff = (means[0] - means[1])
        .abs()
        .max((means[1] - means[2]).abs())
        .max((means[0] - means[2]).abs());
    let expected = GRAY as f32 / SENSOR_MAX;

    assert!(
        max_diff <= 0.02,
        "stats channel means not neutral: R={:.4} G={:.4} B={:.4} (max split {max_diff:.4}) \
         (blames demosaic / WB / stats — the measured RGB means must agree on gray)",
        means[0],
        means[1],
        means[2]
    );
    assert!(
        (means[0] - expected).abs() <= 0.06,
        "stats channel means off-scale: mean={:.4} expected ≈{:.4} (LSC vignette is allowed \
         to scale all channels equally, but not to shift the level)",
        means[0],
        expected
    );
}

// ---------------------------------------------------------------------------
// Test 4 — tone monotonicity (tone / AE). Blames the tone curve / AE gain.
// ---------------------------------------------------------------------------

#[test]
fn color_maze_tone_monotonic() {
    let engine = engine_for(W, H);
    let frame = process(&engine, W, H, &ramp_bayer(W, H));
    let rgb = output_rgb(&frame, W, H);

    // Luminance per pixel (Rec. 709 luma).
    let lum: Vec<f32> = rgb
        .iter()
        .map(|(r, g, b)| 0.2126 * r + 0.7152 * g + 0.0722 * b)
        .collect();

    let quarter = (W as usize) / 4;
    let left: f32 = (0..H)
        .flat_map(|y| (0..quarter).map(move |x| y as usize * W as usize + x))
        .map(|i| lum[i])
        .sum::<f32>()
        / ((H as usize) * quarter) as f32;
    let right: f32 = (0..H)
        .flat_map(|y| ((W as usize) * 3 / 4..W as usize).map(move |x| y as usize * W as usize + x))
        .map(|i| lum[i])
        .sum::<f32>()
        / ((H as usize) * (W as usize - (W as usize) * 3 / 4)) as f32;

    // The ramp spans 0→16383; even with mild LSC vignette the right side must
    // be clearly brighter than the left side. A tone curve that inverts or
    // collapses the response breaks this.
    assert!(
        right > left + 0.15,
        "tone response not monotonic: left-quarter luma={left:.4} right-quarter luma={right:.4} \
         (blames tone / AE — brightness must increase left→right on a ramp)"
    );
}

// ---------------------------------------------------------------------------
// Unit helpers — determinism of the pattern generators.
// ---------------------------------------------------------------------------

#[cfg(test)]
mod gen_tests {
    use super::*;

    #[test]
    fn gray_bayer_is_uniform() {
        let buf = gray_bayer(8, 8, 4000);
        let px = u16_pixels(&buf);
        assert!(px.iter().all(|&v| v == 4000));
        assert_eq!(buf.len(), 8 * 8 * 2);
    }

    #[test]
    fn ramp_bayer_is_monotonic_in_x() {
        let buf = ramp_bayer(16, 4);
        let px = u16_pixels(&buf);
        for y in 0..4u32 {
            for x in 1..16u32 {
                assert!(
                    px[(y * 16 + x) as usize] >= px[(y * 16 + x - 1) as usize],
                    "ramp must be non-decreasing in x"
                );
            }
        }
    }
}
