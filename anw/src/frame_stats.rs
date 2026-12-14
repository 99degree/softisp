//! Frame statistics helpers. Split out of `app.rs`.

/// Summary of a BGRA frame's brightness, for the periodic status line.
#[derive(Default)]
pub(crate) struct FrameStats {
    pub(crate) mean_r: f64,
    pub(crate) mean_g: f64,
    pub(crate) mean_b: f64,
    pub(crate) max: u8,
    pub(crate) non_black_pct: f64,
}
/// Highest alpha byte in a BGRA buffer.
///
/// [`frame_stats`] measures RGB only, so a frame that carries opaque alpha and
/// no colour still reports `max 0`. Separating the two tells a display shader
/// that wrote only alpha apart from one that wrote nothing at all.
pub(crate) fn alpha_max(bgra: &[u8]) -> u8 {
    bgra.as_chunks::<4>()
        .0
        .iter()
        .map(|px| px[3])
        .max()
        .unwrap_or(0)
}
/// First `count` BGRA words as `AARRGGBB` hex, for the black-frame report.
pub(crate) fn bgra_word_hex(bgra: &[u8], count: usize) -> String {
    bgra.as_chunks::<4>()
        .0
        .iter()
        .take(count)
        .map(|px| format!("{:02x}{:02x}{:02x}{:02x}", px[3], px[2], px[1], px[0]))
        .collect::<Vec<_>>()
        .join(" ")
}
pub(crate) fn frame_stats(bgra: &[u8]) -> FrameStats {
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
pub(crate) struct RawStats {
    pub(crate) min: u16,
    pub(crate) max: u16,
    pub(crate) mean: f64,
}
pub(crate) fn raw_stats(samples: &[u16]) -> RawStats {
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
pub(crate) fn planar_rgb_stats(floats: &[f32]) -> FrameStats {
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
