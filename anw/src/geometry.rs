//! Geometry helpers: tail downscale and sensor orientation.
//!
//! Split out of `app.rs`.

/// Longest RGB edge the tail is allowed to run at.
///
/// The cosmetic stages and the display tensor all pay per RGB pixel, while the
/// Bayer stages above them cost a quarter of that per pixel. Demosaic halves
/// both edges, so this cap applies to the *post-demosaic* frame: a 2592x1940
/// sensor is 1296x970 RGB and already fits, while a 4640x3472 one is
/// 2320x1736 and gets divided by two.
pub(crate) const TAIL_MAX_EDGE: u32 = 1920;
/// Choose the post-CCM (RGB tail) geometry for a sensor of `w`x`h`.
///
/// Returns `(0, 0)` when the sensor already fits: downscaling a frame that is
/// already small enough would cost a resample and lose detail for nothing.
///
/// Otherwise the factor is the largest divisor of `gcd(w, h)` that brings the
/// longest edge under [`TAIL_MAX_EDGE`]. An integer factor is not a preference
/// — it is required for the graph to run. MNN computes a Resize's extent from
/// the scale as a floor of a float multiply, so a non-integer ratio rounds to a
/// width nobody declared and the session fails (see
/// `TAIL_DOWNSCALE_ENABLED`). Dividing exactly keeps `scale == 1/k` precise and
/// the result square with both the block's own `out_dims` and the tail.
pub(crate) fn post_ccm_downscale(w: u32, h: u32) -> (u32, u32) {
    if w.max(h) <= TAIL_MAX_EDGE {
        return (0, 0);
    }
    let g = gcd(w, h);
    // Divisors of the gcd, ascending, so the first that fits is the mildest.
    let mut best = 0;
    for k in 1..=g {
        if g.is_multiple_of(k) && w.max(h) / k <= TAIL_MAX_EDGE {
            best = k;
            break;
        }
    }
    if best <= 1 {
        // No exact reduction fits the budget. Leave the tail at full size
        // rather than feed the graph a geometry it cannot reproduce.
        return (0, 0);
    }
    ((w / best).max(2), (h / best).max(2))
}
/// Map Camera2 `SENSOR_ORIENTATION` to a `RotateBlock` mode.
///
/// Camera2 already reports the clockwise rotation needed to make the output
/// upright in the device's native orientation. `RotateBlock` modes 1/2/3 are
/// the same clockwise quarter turns, so no counter-rotation is needed here.
/// Normalising the angle keeps malformed metadata from selecting a mode the
/// block does not define.
pub(crate) fn rotate_mode_from_sensor_orientation(sensor_orientation: i32) -> i32 {
    match sensor_orientation.rem_euclid(360) {
        90 => 1,
        180 => 2,
        270 => 3,
        _ => 0,
    }
}
/// Greatest common divisor.
pub(crate) fn gcd(a: u32, b: u32) -> u32 {
    if b == 0 {
        a
    } else {
        gcd(b, a % b)
    }
}
