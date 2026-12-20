//! HAL/vendor 3A reference: what the camera HAL's own 3A stack decided for
//! a captured frame, kept beside the internal controllers' outputs so the two
//! can be compared (is the AWB/CCM/tone wander ours or the HAL's?).
//!
//! This NDK build ships no `ACaptureResult` getters — `NdkCaptureResult.h`
//! is absent from the sysroot and the capture-result callback delivers the
//! result as a plain `const ACameraMetadata*` (the
//! `ACameraCaptureSession_captureCallback_result` typedef in
//! `NdkCameraCaptureSession.h`). The grab is therefore standard-tag reads
//! through `ACameraMetadata_getConstEntry`, the same surface the static
//! metadata readers in [`super::metadata`] use. Vendor-specific 3A tags are
//! not enumerated by the NDK and stay unreachable from this path.
//!
//! The comparison line itself is pure data in / string out ([`format_comparison`])
//! so it is unit-testable without a camera; the NDK glue is [`extract_hal3a_ref`].

use super::*;
use std::fmt::Write as _;

/// The HAL/vendor 3A state reported with one capture result. Every field is
/// optional: a camera that does not publish a tag leaves it `None`, and the
/// formatter prints `-` for those. Enum fields carry the raw `ACAMERA_*`
/// enum values (the NDK's byte-typed metadata enums); the name mappings live
/// in `NdkCameraMetadataTags.h`.
#[derive(Debug, Clone, Copy)]
pub(crate) struct Hal3aRef {
    /// `ACAMERA_SENSOR_TIMESTAMP` (ns) of the frame the result describes.
    pub sensor_ts_ns: Option<u64>,
    /// `ACAMERA_CONTROL_AWB_STATE` (`acamera_metadata_enum_acamera_control_awb_state_t`).
    pub awb_state: Option<u8>,
    /// `ACAMERA_CONTROL_AWB_MODE` (`acamera_metadata_enum_acamera_control_awb_mode_t`).
    pub awb_mode: Option<u8>,
    /// `ACAMERA_COLOR_CORRECTION_TRANSFORM`: the vendor CCM, row-major 3x3.
    pub cc_transform: Option<[f32; 9]>,
    /// `ACAMERA_COLOR_CORRECTION_GAINS`: `[R, G_even, G_odd, B]` Bayer gains.
    pub cc_gains: Option<[f32; 4]>,
    /// `ACAMERA_TONEMAP_MODE` (`acamera_metadata_enum_acamera_tonemap_mode_t`).
    pub tonemap_mode: Option<u8>,
    /// `ACAMERA_SENSOR_EXPOSURE_TIME` (ns).
    pub exposure_ns: Option<i64>,
    /// `ACAMERA_SENSOR_SENSITIVITY` (ISO).
    pub sensitivity: Option<i32>,
    /// `ACAMERA_CONTROL_AE_STATE` (`acamera_metadata_enum_acamera_control_ae_state_t`).
    pub ae_state: Option<u8>,
    /// `ACAMERA_CONTROL_AF_STATE` (`acamera_metadata_enum_acamera_control_af_state_t`).
    pub af_state: Option<u8>,
    /// `ACAMERA_LENS_STATE` (`acamera_metadata_enum_android_lens_state_t`). This
    /// NDK's tag set has no lens/VCM *position* tag, so position stays a
    /// controller-side-only value.
    pub lens_state: Option<u8>,
}

/// The "nothing published" reference: every tag absent.
impl Default for Hal3aRef {
    fn default() -> Self {
        Self {
            sensor_ts_ns: None,
            awb_state: None,
            awb_mode: None,
            cc_transform: None,
            cc_gains: None,
            tonemap_mode: None,
            exposure_ns: None,
            sensitivity: None,
            ae_state: None,
            af_state: None,
            lens_state: None,
        }
    }
}

/// The internal controller's current values for one comparison line. Plain
/// data only: the camera module stays free of `cam-isp` types, and the
/// worker fills this in from `IspController`'s getters.
#[derive(Debug, Clone, Copy)]
pub(crate) struct CtrlSnapshot {
    /// `IspController::get_awb_gains` — smoothed `[R, G, B]`.
    pub awb_gains: [f32; 3],
    /// `IspController::get_ccm` — 3x3 row-major.
    pub ccm: [f32; 9],
    /// `IspController::get_effective_exposure_gain`.
    pub exposure_gain: f32,
    /// `IspController::get_lsc_strength`.
    pub lsc_strength: f32,
    /// `IspController::get_vcm_position`, when the camera supplied one.
    pub vcm_position: Option<f32>,
    /// `IspController::get_brightness`.
    pub brightness: f32,
}

/// Whether the comparison line is due for this captured-frame count. The
/// scheme is "first frame plus every `every`-th frame": bounded volume that
/// matches the capture/handoff diagnostic cadence, never per-frame.
pub(crate) fn comparison_due(frames_captured: u64, every: u64) -> bool {
    match frames_captured {
        0 => false,
        1 => true,
        n => n.is_multiple_of(every),
    }
}

/// One grep-friendly comparison line: the HAL/vendor 3A reference, then the
/// internal controller's values. Fixed key order and fixed array widths keep
/// the line diffable across frames and sessions; absent values print `-`.
/// Floats use a fixed 3-decimal width for the same reason.
pub(crate) fn format_comparison(hal: &Hal3aRef, ctrl: &CtrlSnapshot) -> String {
    let mut out = String::with_capacity(384);
    out.push_str("hal-3a ref");
    push_opt(&mut out, " ts", hal.sensor_ts_ns);
    push_opt(&mut out, " awb_state", hal.awb_state);
    push_opt(&mut out, " awb_mode", hal.awb_mode);
    push_array(&mut out, " cc_t", hal.cc_transform.as_ref().map(|m| &m[..]));
    push_array(&mut out, " cc_g", hal.cc_gains.as_ref().map(|g| &g[..]));
    push_opt(&mut out, " tonemap", hal.tonemap_mode);
    push_opt(&mut out, " exp", hal.exposure_ns);
    push_opt(&mut out, " iso", hal.sensitivity);
    push_opt(&mut out, " ae", hal.ae_state);
    push_opt(&mut out, " af", hal.af_state);
    push_opt(&mut out, " lens", hal.lens_state);
    out.push_str(" | ctrl");
    push_array(&mut out, " awb", Some(&ctrl.awb_gains[..]));
    push_array(&mut out, " ccm", Some(&ctrl.ccm[..]));
    push_f32(&mut out, " exp_gain", ctrl.exposure_gain);
    push_f32(&mut out, " lsc", ctrl.lsc_strength);
    push_opt_f32(&mut out, " vcm", ctrl.vcm_position);
    push_f32(&mut out, " bright", ctrl.brightness);
    out
}

/// Append `key=<value>`, or `key=-` when absent. The key carries its own
/// leading space (the call sites pass `" ts"` etc.), so the helpers must not
/// add another — the line stays single-spaced and column-diffable.
fn push_opt(out: &mut String, key: &str, value: Option<impl std::fmt::Display>) {
    match value {
        Some(value) => {
            let _ = write!(out, "{key}={value}");
        }
        None => push_none(out, key),
    }
}

/// Append ` key=<value>` with 3 decimals — a fixed width keeps the line
/// diffable column-wise.
fn push_f32(out: &mut String, key: &str, value: f32) {
    let _ = write!(out, "{key}={value:.3}");
}

/// [`push_f32`] for an optional value; `-` when absent.
fn push_opt_f32(out: &mut String, key: &str, value: Option<f32>) {
    match value {
        Some(value) => push_f32(out, key, value),
        None => push_none(out, key),
    }
}

/// Append ` key=[a,b,c]` (3-decimal values), or ` key=-` when absent.
/// Non-finite elements (a malformed vendor rational) print as `inf`/`NaN`
/// rather than being fabricated into a number.
fn push_array(out: &mut String, key: &str, values: Option<&[f32]>) {
    match values {
        Some(values) => {
            let _ = write!(out, "{key}=[");
            for (i, value) in values.iter().enumerate() {
                if i != 0 {
                    out.push(',');
                }
                let _ = write!(out, "{value:.3}");
            }
            out.push(']');
        }
        None => push_none(out, key),
    }
}

/// Append ` key=-`.
fn push_none(out: &mut String, key: &str) {
    let _ = write!(out, "{key}=-");
}

/// Read one capture-result entry as a slice of `T` through the union arm
/// `pick`, or `None` when the tag is absent or empty. Mirrors the
/// [`super::metadata`] readers, but for the `const` result pointer the
/// capture callback delivers.
fn entry_of<'a, T>(
    md: *const sys::ACameraMetadata,
    tag: u32,
    pick: impl FnOnce(&sys::ACameraMetadata_const_entry) -> *const T,
) -> Option<&'a [T]> {
    let mut entry: sys::ACameraMetadata_const_entry = unsafe { std::mem::zeroed() };
    if unsafe { sys::ACameraMetadata_getConstEntry(md, tag, &mut entry) }
        != sys::camera_status_t::ACAMERA_OK
    {
        return None;
    }
    if entry.count == 0 {
        return None;
    }
    // SAFETY: for the entry's declared type the framework points the union
    // arm at `count` consecutive values it owns for the duration of the
    // callback; `pick` selects the arm matching that type.
    Some(unsafe { std::slice::from_raw_parts(pick(&entry), entry.count as usize) })
}

/// Pull the standard 3A fields out of one capture result. The result memory
/// is framework-owned and only valid for the duration of the callback, so
/// everything is copied out into plain data here.
pub(super) fn extract_hal3a_ref(result: *const sys::ACameraMetadata) -> Hal3aRef {
    let tag = |t: sys::acamera_metadata_tag| t.0;
    // SAFETY (the `pick` closures below): `entry_of` invokes `pick` only
    // after `ACameraMetadata_getConstEntry` returned OK for the tag, so the
    // union arm holding a `count`-long array of the tag's declared type is
    // initialized; each closure reads exactly that arm.
    let i64_entry =
        |t: u32| entry_of(result, t, |e| unsafe { e.data.i64_ }).and_then(|v| v.first().copied());
    let i32_entry =
        |t: u32| entry_of(result, t, |e| unsafe { e.data.i32_ }).and_then(|v| v.first().copied());
    let u8_entry =
        |t: u32| entry_of(result, t, |e| unsafe { e.data.u8_ }).and_then(|v| v.first().copied());
    let cc_transform = entry_of(
        result,
        tag(sys::acamera_metadata_tag::ACAMERA_COLOR_CORRECTION_TRANSFORM),
        |e| unsafe { e.data.r },
    )
    .filter(|v| v.len() >= 9)
    .map(|v| {
        let mut matrix = [0f32; 9];
        for (slot, entry) in matrix.iter_mut().zip(&v[..9]) {
            // A zero denominator is malformed vendor data; the division
            // yields inf/NaN, which the formatter prints as-is.
            *slot = entry.numerator as f32 / entry.denominator as f32;
        }
        matrix
    });
    let cc_gains = entry_of(
        result,
        tag(sys::acamera_metadata_tag::ACAMERA_COLOR_CORRECTION_GAINS),
        |e| unsafe { e.data.f },
    )
    .filter(|v| v.len() >= 4)
    .map(|v| [v[0], v[1], v[2], v[3]]);
    Hal3aRef {
        sensor_ts_ns: i64_entry(tag(sys::acamera_metadata_tag::ACAMERA_SENSOR_TIMESTAMP))
            .map(|ts| ts.max(0) as u64),
        awb_state: u8_entry(tag(sys::acamera_metadata_tag::ACAMERA_CONTROL_AWB_STATE)),
        awb_mode: u8_entry(tag(sys::acamera_metadata_tag::ACAMERA_CONTROL_AWB_MODE)),
        cc_transform,
        cc_gains,
        tonemap_mode: u8_entry(tag(sys::acamera_metadata_tag::ACAMERA_TONEMAP_MODE)),
        exposure_ns: i64_entry(tag(sys::acamera_metadata_tag::ACAMERA_SENSOR_EXPOSURE_TIME)),
        sensitivity: i32_entry(tag(sys::acamera_metadata_tag::ACAMERA_SENSOR_SENSITIVITY)),
        ae_state: u8_entry(tag(sys::acamera_metadata_tag::ACAMERA_CONTROL_AE_STATE)),
        af_state: u8_entry(tag(sys::acamera_metadata_tag::ACAMERA_CONTROL_AF_STATE)),
        lens_state: u8_entry(tag(sys::acamera_metadata_tag::ACAMERA_LENS_STATE)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_hal() -> Hal3aRef {
        Hal3aRef {
            sensor_ts_ns: Some(1_234_567_890_123),
            awb_state: Some(2),
            awb_mode: Some(1),
            cc_transform: Some([
                0.998, 0.051, -0.049, 0.031, 0.988, -0.019, -0.021, 0.043, 0.978,
            ]),
            cc_gains: Some([1.85, 1.0, 1.0, 1.62]),
            tonemap_mode: Some(0),
            exposure_ns: Some(33_000_000),
            sensitivity: Some(200),
            ae_state: Some(2),
            af_state: Some(3),
            lens_state: Some(0),
        }
    }

    fn sample_ctrl() -> CtrlSnapshot {
        CtrlSnapshot {
            awb_gains: [1.72, 1.0, 1.55],
            ccm: [1.1, -0.1, 0.0, -0.05, 1.2, -0.15, 0.0, -0.1, 1.1],
            exposure_gain: 1.15,
            lsc_strength: 0.82,
            vcm_position: Some(0.4),
            brightness: 0.55,
        }
    }

    #[test]
    fn comparison_line_has_every_key_in_fixed_order() {
        let line = format_comparison(&sample_hal(), &sample_ctrl());
        let mut prev = 0usize;
        for key in [
            "hal-3a ref",
            " ts=",
            " awb_state=",
            " awb_mode=",
            " cc_t=",
            " cc_g=",
            " tonemap=",
            " exp=",
            " iso=",
            " ae=",
            " af=",
            " lens=",
            " | ctrl",
            " awb=",
            " ccm=",
            " exp_gain=",
            " lsc=",
            " vcm=",
            " bright=",
        ] {
            let at = line
                .find(key)
                .unwrap_or_else(|| panic!("missing {key:?} in {line}"));
            assert!(at >= prev, "key {key:?} out of order in {line}");
            prev = at;
        }
    }

    #[test]
    fn present_values_render_with_fixed_widths() {
        let line = format_comparison(&sample_hal(), &sample_ctrl());
        assert!(line.contains(" ts=1234567890123"), "{line}");
        assert!(line.contains(" awb_state=2"), "{line}");
        assert!(line.contains(" cc_t=[0.998,0.051,-0.049"), "{line}");
        assert!(line.contains(" cc_g=[1.850,1.000,1.000,1.620]"), "{line}");
        assert!(line.contains(" exp=33000000 iso=200"), "{line}");
        assert!(
            line.contains(" exp_gain=1.150 lsc=0.820 vcm=0.400"),
            "{line}"
        );
        assert!(line.contains(" awb=[1.720,1.000,1.550]"), "{line}");
    }

    #[test]
    fn missing_fields_render_as_dash() {
        let line = format_comparison(&Hal3aRef::default(), &sample_ctrl());
        for key in [
            " ts=-",
            " awb_state=-",
            " awb_mode=-",
            " cc_t=-",
            " cc_g=-",
            " tonemap=-",
            " exp=-",
            " iso=-",
            " ae=-",
            " af=-",
            " lens=-",
        ] {
            assert!(line.contains(key), "missing {key:?} in {line}");
        }
        // The controller side is always present.
        assert!(line.contains(" exp_gain=1.150"), "{line}");
        assert!(line.contains(" awb=[1.720,1.000,1.550]"), "{line}");
    }

    #[test]
    fn zero_gains_and_absent_vcm_format_without_panic() {
        let hal = Hal3aRef {
            cc_gains: Some([0.0; 4]),
            cc_transform: Some([0.0; 9]),
            ..Hal3aRef::default()
        };
        let ctrl = CtrlSnapshot {
            vcm_position: None,
            ..sample_ctrl()
        };
        let line = format_comparison(&hal, &ctrl);
        assert!(line.contains("cc_g=[0.000,0.000,0.000,0.000]"), "{line}");
        assert!(line.contains("cc_t=[0.000,0.000,0.000"), "{line}");
        assert!(line.contains(" vcm=-"), "{line}");
    }

    #[test]
    fn non_finite_rational_results_print_instead_of_panicking() {
        // A malformed vendor rational reaches the formatter as inf/NaN; the
        // line must still render (and stay diffable) rather than panic.
        let hal = Hal3aRef {
            cc_transform: Some([
                f32::NAN,
                f32::INFINITY,
                f32::NEG_INFINITY,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
                0.0,
            ]),
            ..Hal3aRef::default()
        };
        let line = format_comparison(&hal, &sample_ctrl());
        assert!(line.contains("NaN"), "{line}");
        assert!(line.contains("inf"), "{line}");
    }

    #[test]
    fn comparison_is_due_on_the_first_frame_and_every_nth() {
        assert!(comparison_due(1, 100));
        assert!(comparison_due(100, 100));
        assert!(comparison_due(200, 100));
        assert!(!comparison_due(0, 100));
        assert!(!comparison_due(50, 100));
        assert!(!comparison_due(101, 100));
    }
}
