//! Frame statistics helpers.
//!
//! Pure BGRA, raw Bayer and planar-RGB summaries shared by the app shell and
//! the ISP engines.

/// Summary of a BGRA frame's brightness, for the periodic status line.
#[derive(Default)]
pub struct FrameStats {
    pub mean_r: f64,
    pub mean_g: f64,
    pub mean_b: f64,
    pub max: u8,
    pub non_black_pct: f64,
}
/// Highest alpha byte in a BGRA buffer.
///
/// [`frame_stats`] measures RGB only, so a frame that carries opaque alpha and
/// no colour still reports `max 0`. Separating the two tells a display shader
/// that wrote only alpha apart from one that wrote nothing at all.
pub fn alpha_max(bgra: &[u8]) -> u8 {
    bgra.as_chunks::<4>()
        .0
        .iter()
        .map(|px| px[3])
        .max()
        .unwrap_or(0)
}
/// First `count` BGRA words as `AARRGGBB` hex, for the black-frame report.
pub fn bgra_word_hex(bgra: &[u8], count: usize) -> String {
    bgra.as_chunks::<4>()
        .0
        .iter()
        .take(count)
        .map(|px| format!("{:02x}{:02x}{:02x}{:02x}", px[3], px[2], px[1], px[0]))
        .collect::<Vec<_>>()
        .join(" ")
}
/// Mean BGRA channels, brightest channel value and non-black percentage.
///
/// Incomplete trailing pixels (fewer than four bytes) are ignored, and a
/// buffer shorter than one pixel reports the default all-zero summary.
pub fn frame_stats(bgra: &[u8]) -> FrameStats {
    if bgra.len() < 4 {
        return FrameStats::default();
    }
    let pixels = bgra.len() / 4;
    let (mut sr, mut sg, mut sb) = (0u64, 0u64, 0u64);
    let mut max = 0u8;
    let mut non_black = 0usize;
    for px in bgra.as_chunks::<4>().0 {
        // BGRA: [b, g, r, a]
        sr += px[2] as u64;
        sg += px[1] as u64;
        sb += px[0] as u64;
        let brightest = px[0].max(px[1]).max(px[2]);
        max = max.max(brightest);
        if brightest > 0 {
            non_black += 1;
        }
    }
    let n = pixels as f64;
    FrameStats {
        mean_r: sr as f64 / n,
        mean_g: sg as f64 / n,
        mean_b: sb as f64 / n,
        max,
        non_black_pct: non_black as f64 * 100.0 / n,
    }
}
/// Range and mean of the raw Bayer samples.
pub struct RawStats {
    pub min: u16,
    pub max: u16,
    pub mean: f64,
}
/// Min, max and mean of the raw Bayer samples; an empty slice is all zero.
pub fn raw_stats(samples: &[u16]) -> RawStats {
    if samples.is_empty() {
        return RawStats {
            min: 0,
            max: 0,
            mean: 0.0,
        };
    }
    let mut min = u16::MAX;
    let mut max = 0u16;
    let mut sum = 0u64;
    for &v in samples {
        min = min.min(v);
        max = max.max(v);
        sum += v as u64;
    }
    RawStats {
        min,
        max,
        mean: sum as f64 / samples.len() as f64,
    }
}
/// Brightness summary of a planar RGB f32 frame.
pub fn planar_rgb_stats(floats: &[f32]) -> FrameStats {
    let plane = floats.len() / 3;
    if plane == 0 {
        return FrameStats::default();
    }
    let mean = |p: &[f32]| p.iter().map(|v| *v as f64).sum::<f64>() / plane as f64 * 255.0;
    let r = mean(&floats[0..plane]);
    let g = mean(&floats[plane..2 * plane]);
    let b = mean(&floats[2 * plane..3 * plane]);
    let max = floats
        .iter()
        .cloned()
        .fold(0.0f32, f32::max)
        .mul_add(255.0, 0.0)
        .clamp(0.0, 255.0) as u8;
    let non_black = floats.iter().filter(|v| **v > 0.0).count();
    FrameStats {
        mean_r: r,
        mean_g: g,
        mean_b: b,
        max,
        non_black_pct: non_black as f64 * 100.0 / floats.len() as f64,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn black_frame_reports_zeros() {
        let black = vec![0u8; 4 * 100];
        let s = frame_stats(&black);
        assert_eq!(s.max, 0);
        assert_eq!(s.non_black_pct, 0.0);
        assert_eq!(s.mean_r, 0.0);
        assert_eq!(s.mean_g, 0.0);
        assert_eq!(s.mean_b, 0.0);
    }

    #[test]
    fn bgra_channels_are_read_in_order() {
        // Memory order is B,G,R,A; the summary must not swap red and blue.
        let px = [10u8, 20, 30, 255];
        let s = frame_stats(&px);
        assert_eq!(s.mean_b, 10.0);
        assert_eq!(s.mean_g, 20.0);
        assert_eq!(s.mean_r, 30.0);
        assert_eq!(s.max, 30);
        assert_eq!(s.non_black_pct, 100.0);
    }

    #[test]
    fn short_buffer_is_handled() {
        assert_eq!(frame_stats(&[]).max, 0);
        assert_eq!(frame_stats(&[1, 2]).max, 0);
    }

    #[test]
    fn alpha_max_separates_alpha_only_frames() {
        let mut bgra = vec![0u8; 8];
        bgra[3] = 255;
        bgra[7] = 255;
        assert_eq!(frame_stats(&bgra).max, 0);
        assert_eq!(alpha_max(&bgra), 255);
    }

    #[test]
    fn bgra_words_print_as_aarrggbb() {
        // BGRA little-endian: b=1 g=2 r=3 a=4 prints as 04030201.
        let px = [1u8, 2, 3, 4];
        assert_eq!(bgra_word_hex(&px, 1), "04030201");
        assert_eq!(
            bgra_word_hex(&[1, 2, 3, 4, 5, 6, 7, 8], 2),
            "04030201 08070605"
        );
        assert_eq!(bgra_word_hex(&px, 0), "");
    }

    #[test]
    fn raw_stats_report_range_and_mean() {
        let s = raw_stats(&[0, 512, 1023]);
        assert_eq!(s.min, 0);
        assert_eq!(s.max, 1023);
        assert!((s.mean - 511.67).abs() < 0.1);
    }

    #[test]
    fn raw_stats_handle_an_empty_capture() {
        let s = raw_stats(&[]);
        assert_eq!((s.min, s.max), (0, 0));
        assert_eq!(s.mean, 0.0);
    }

    #[test]
    fn planar_rgb_stats_scale_planes_to_bytes() {
        // Two pixels, planar RGB in [0,1]: R={0,1}, G={0.5,0.5}, B={0,0}.
        let floats = [0.0, 1.0, 0.5, 0.5, 0.0, 0.0];
        let s = planar_rgb_stats(&floats);
        assert!((s.mean_r - 127.5).abs() < 1e-6);
        assert!((s.mean_g - 127.5).abs() < 1e-6);
        assert_eq!(s.mean_b, 0.0);
        assert_eq!(s.max, 255);
        // Three of the six channel samples are positive.
        assert!((s.non_black_pct - 50.0).abs() < 1e-6);
    }

    #[test]
    fn planar_rgb_stats_of_empty_input_default() {
        assert_eq!(planar_rgb_stats(&[]).max, 0);
    }
}
