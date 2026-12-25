//! Geometry helpers: tail downscale and sensor orientation.
//!
//! Pure integer/float math shared by the app shell and the ISP engines.

/// Longest RGB edge the tail is allowed to run at.
///
/// The cosmetic stages and the display tensor all pay per RGB pixel, while the
/// Bayer stages above them cost a quarter of that per pixel. Demosaic halves
/// both edges, so this cap applies to the *post-demosaic* frame: a 2592x1940
/// sensor is 1296x970 RGB and already fits, while a 4640x3472 one is
/// 2320x1736 and gets divided by two.
pub const TAIL_MAX_EDGE: u32 = 1920;
/// Choose the post-CCM (RGB tail) geometry for a sensor of `w`x`h`.
///
/// Returns `(0, 0)` when the sensor already fits: downscaling a frame that is
/// already small enough would cost a resample and lose detail for nothing.
///
/// Otherwise the longest edge is aspect-fitted to `edge_cap` (the caller passes
/// the smaller of [`TAIL_MAX_EDGE`] and what the display can show) — the
/// *mildest* downscale that brings the frame under the cap, at any ratio.
///
/// The old rule required an exact integer divisor of `gcd(w, h)` and returned
/// `(0, 0)` when none fit, because a naive Resize path let MNN derive the output
/// extent from a floored float scale and reject a non-integer ratio. The tail now
/// uses `AdaptiveDownscaleBlock`, whose `out_dims` reproduces MNN's
/// `floor(scale * input)` arithmetic exactly and declares *that* extent, so a
/// non-integer source->target ratio is MNN-safe. Rotation makes the input and
/// output resolutions differ, so the exact-divisor rule left the RGB tail at
/// demosaic size for most real frames; aspect-fitting to the cap always lands it
/// at the display-fitted extent.
pub fn post_ccm_downscale(w: u32, h: u32, edge_cap: u32) -> (u32, u32) {
    if w.max(h) <= edge_cap {
        return (0, 0);
    }
    // Aspect-fit the longest edge to the cap (mildest downscale that fits), any
    // ratio. f64 rounding keeps both edges integral and square with the aspect.
    let scale = edge_cap as f64 / w.max(h) as f64;
    let tw = ((w as f64 * scale).round() as u32).max(2);
    let th = ((h as f64 * scale).round() as u32).max(2);
    (tw, th)
}
/// Longest edge of `w`x`h` that the window can actually show, aspect-fit.
///
/// The surface fits the (possibly rotated) frame into the window, so pixels
/// beyond that fit never reach the screen. `None` when the display is at least
/// as large as the frame: this never upscales.
pub fn display_fitted_edge(w: u32, h: u32, window: (u32, u32), rotate: i32) -> Option<u32> {
    let swapped = rotate == 1 || rotate == 3;
    let (dst_w, dst_h) = if swapped { (h, w) } else { (w, h) };
    if dst_w == 0 || dst_h == 0 || window.0 == 0 || window.1 == 0 {
        return None;
    }
    let scale = (window.0 as f32 / dst_w as f32).min(window.1 as f32 / dst_h as f32);
    if scale.is_nan() || scale <= 0.0 || scale >= 1.0 {
        return None;
    }
    Some((w.max(h) as f32 * scale) as u32)
}
/// Map Camera2 `SENSOR_ORIENTATION` to a `RotateBlock` mode.
///
/// Camera2 already reports the clockwise rotation needed to make the output
/// upright in the device's native orientation. `RotateBlock` modes 1/2/3 are
/// the same clockwise quarter turns, so no counter-rotation is needed here.
/// Normalising the angle keeps malformed metadata from selecting a mode the
/// block does not define.
pub fn rotate_mode_from_sensor_orientation(sensor_orientation: i32) -> i32 {
    match sensor_orientation.rem_euclid(360) {
        90 => 1,
        180 => 2,
        270 => 3,
        _ => 0,
    }
}
/// Greatest common divisor.
pub fn gcd(a: u32, b: u32) -> u32 {
    if b == 0 {
        a
    } else {
        gcd(b, a % b)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gcd_is_the_largest_common_divisor() {
        assert_eq!(gcd(2320, 1736), 8);
        assert_eq!(gcd(1920, 1080), 120);
        assert_eq!(gcd(7, 0), 7);
        assert_eq!(gcd(0, 5), 5);
        assert_eq!(gcd(0, 0), 0);
    }

    #[test]
    fn post_ccm_downscale_aspect_fits_the_longest_edge_to_the_cap() {
        // Relaxed: no exact-integer-factor requirement. The longest edge is
        // aspect-fitted to the cap (the mildest downscale that fits), at any
        // ratio. AdaptiveDownscaleBlock carries the non-integer source->target
        // scale (its `out_dims` reproduces MNN's floor(scale*input)).
        let (w, h) = post_ccm_downscale(2320, 1736, TAIL_MAX_EDGE);
        assert_eq!((w, h), (1920, 1437));
        // The longest edge lands exactly on the cap; aspect is preserved to
        // within the integer rounding of the short edge.
        assert_eq!(w.max(h), TAIL_MAX_EDGE);
        let src = 2320.0 / 1736.0;
        let dst = w as f64 / h as f64;
        assert!((src - dst).abs() < 1e-3, "aspect drifted: {src} vs {dst}");
    }

    #[test]
    fn post_ccm_downscale_is_the_mildest_fit_and_off_when_it_already_fits() {
        // 2320x1736 exceeds the 1920 cap -> aspect-fit to the cap (mildest).
        assert_eq!(post_ccm_downscale(2320, 1736, TAIL_MAX_EDGE), (1920, 1437));
        // 1634x1224 already fits -> no resample.
        assert_eq!(post_ccm_downscale(1634, 1224, TAIL_MAX_EDGE), (0, 0));
    }

    #[test]
    fn post_ccm_downscale_no_longer_skips_a_sensor_without_an_exact_factor() {
        // Old rule: no exact divisor of gcd(w,h) under the cap -> (0,0), so the
        // RGB tail stayed at demosaic size. Relaxed: aspect-fit to the cap at
        // any ratio, so a 4000x3001 sensor still lands at the cap.
        assert_eq!(post_ccm_downscale(4000, 3001, TAIL_MAX_EDGE), (1920, 1440));
    }

    #[test]
    fn post_ccm_downscale_is_off_when_the_sensor_already_fits() {
        assert_eq!(post_ccm_downscale(1920, 1080, TAIL_MAX_EDGE), (0, 0));
        assert_eq!(post_ccm_downscale(1280, 720, TAIL_MAX_EDGE), (0, 0));
        assert_eq!(post_ccm_downscale(1920, 1920, TAIL_MAX_EDGE), (0, 0));
    }

    #[test]
    fn post_ccm_downscale_caps_a_tall_frame_by_its_long_edge() {
        // Portrait frame: the cap applies to the longer (vertical) edge; the
        // width aspect-fits alongside it.
        assert_eq!(post_ccm_downscale(1940, 2592, TAIL_MAX_EDGE), (1437, 1920));
        let (w, h) = post_ccm_downscale(1940, 2592, TAIL_MAX_EDGE);
        assert!(w <= TAIL_MAX_EDGE && h <= TAIL_MAX_EDGE);
    }

    #[test]
    fn display_fitted_edge_never_upscales() {
        assert_eq!(display_fitted_edge(1920, 1080, (1920, 1080), 0), None);
        assert_eq!(display_fitted_edge(1920, 1080, (3840, 2160), 0), None);
        assert_eq!(display_fitted_edge(0, 1080, (100, 100), 0), None);
        assert_eq!(display_fitted_edge(1920, 1080, (0, 100), 0), None);
    }

    #[test]
    fn display_fitted_edge_fits_the_rotated_frame_into_the_window() {
        // A landscape frame shown unrotated in a half-size window.
        assert_eq!(display_fitted_edge(1920, 1080, (960, 540), 0), Some(960));

        // The same frame rotated by 90° has a 1080x1920 destination, so a
        // 540x960 window scales it by 0.5 as well.
        assert_eq!(display_fitted_edge(1920, 1080, (540, 960), 1), Some(960));

        // A window matching the rotated frame exactly needs no downscale.
        assert_eq!(display_fitted_edge(1920, 1080, (1080, 1920), 1), None);
    }

    #[test]
    fn sensor_orientation_maps_directly_to_clockwise_rotate_mode() {
        assert_eq!(rotate_mode_from_sensor_orientation(0), 0);
        assert_eq!(rotate_mode_from_sensor_orientation(90), 1);
        assert_eq!(rotate_mode_from_sensor_orientation(180), 2);
        assert_eq!(rotate_mode_from_sensor_orientation(270), 3);
        assert_eq!(rotate_mode_from_sensor_orientation(360), 0);
        assert_eq!(rotate_mode_from_sensor_orientation(-90), 3);
    }
}
