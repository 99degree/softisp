//! Camera metadata parsing. Split out of `camera.rs`.

use super::*;

/// Map the sensor CFA phase byte to the ISP's `bayer_pattern` encoding.
///
/// The ISP uses 0=RGGB, 1=GRBG, 2=GBRG, 3=BGGR — the same numbering the
/// camera2 `COLOR_FILTER_ARRANGEMENT` enum uses.
pub(super) fn cfa_to_bayer(cfa: i32) -> i32 {
    match cfa {
        0 => RGGB,
        1 => GRBG,
        2 => GBRG,
        3 => BGGR,
        // 4 = RGB (non-Bayer) or vendor-specific: BGGR is the safe default
        // for a Bayer pipeline.
        _ => BGGR,
    }
}
/// Shrink `size` proportionally so its longest edge is at most [`MAX_RAW_DIM`].
pub(super) fn fit_to_limit(size: CaptureSize) -> CaptureSize {
    let longest = size.longest_edge();
    if longest <= MAX_RAW_DIM {
        return size;
    }
    let scale = f64::from(MAX_RAW_DIM) / f64::from(longest);
    CaptureSize::even(
        (f64::from(size.width) * scale).round() as i32,
        (f64::from(size.height) * scale).round() as i32,
    )
}
/// Output geometries the sensor can actually stream, in `RAW16`.
///
/// `ACAMERA_SCALER_AVAILABLE_STREAM_CONFIGURATIONS` is an INT32 array of
/// quadruples `(format, width, height, isInput)`; only the OUTPUT
/// (`isInput == 0`) RAW16 entries describe what an `AImageReader` may be
/// created at. Requesting anything else makes `AImageReader_new` fail, which is
/// how the previous fixed-1920 path ended up with no frame source at all.
///
/// Returns an empty vec when the camera publishes no configuration list.
pub(super) fn raw_capture_sizes(md: *mut sys::ACameraMetadata) -> Vec<CaptureSize> {
    let tag = sys::acamera_metadata_tag::ACAMERA_SCALER_AVAILABLE_STREAM_CONFIGURATIONS.0;
    let Some(entries) = entry_i32(md, tag) else {
        return Vec::new();
    };
    let output =
        sys::acamera_metadata_enum_acamera_scaler_available_stream_configurations::ACAMERA_SCALER_AVAILABLE_STREAM_CONFIGURATIONS_OUTPUT;
    entries
        .as_chunks::<4>()
        .0
        .iter()
        .filter(|q| q[0] == HAL_PIXEL_FORMAT_RAW16 && q[3] == output.0 as i32)
        .filter(|q| q[1] > 0 && q[2] > 0)
        .map(|q| CaptureSize::even(q[1], q[2]))
        .collect()
}
/// `true` when the camera lists `REQUEST_AVAILABLE_CAPABILITIES_RAW`.
pub(super) fn has_raw_capability(md: *mut sys::ACameraMetadata) -> bool {
    let tag = sys::acamera_metadata_tag::ACAMERA_REQUEST_AVAILABLE_CAPABILITIES.0;
    let Some(caps) = entry_i32(md, tag) else {
        return false;
    };
    let raw = sys::acamera_metadata_enum_acamera_request_available_capabilities::ACAMERA_REQUEST_AVAILABLE_CAPABILITIES_RAW;
    caps.contains(&(raw.0 as i32))
}
/// Read a metadata entry as a slice of `u8`, or `None` when absent.
pub(super) fn entry_u8<'a>(md: *mut sys::ACameraMetadata, tag: u32) -> Option<&'a [u8]> {
    let mut entry: sys::ACameraMetadata_const_entry = unsafe { std::mem::zeroed() };
    if unsafe { sys::ACameraMetadata_getConstEntry(md, tag, &mut entry) }
        != sys::camera_status_t::ACAMERA_OK
    {
        return None;
    }
    if entry.count == 0 {
        return None;
    }
    // SAFETY: for a BYTE entry the framework points this arm at `count`
    // consecutive `u8` values owned by the metadata object.
    Some(unsafe { std::slice::from_raw_parts(entry.data.u8_, entry.count as usize) })
}
/// Read a metadata entry as a slice of `i32`, or `None` when absent.
///
/// The slice borrows framework-owned memory and is valid only while `md` is
/// alive, so callers must finish with it before calling
/// [`sys::ACameraMetadata_free`].
pub(super) fn entry_i32<'a>(md: *mut sys::ACameraMetadata, tag: u32) -> Option<&'a [i32]> {
    let mut entry: sys::ACameraMetadata_const_entry = unsafe { std::mem::zeroed() };
    if unsafe { sys::ACameraMetadata_getConstEntry(md, tag, &mut entry) }
        != sys::camera_status_t::ACAMERA_OK
    {
        return None;
    }
    if entry.count == 0 {
        return None;
    }
    // SAFETY: for an INT32 entry the framework points this arm at `count`
    // consecutive `i32` values owned by the metadata object.
    Some(unsafe { std::slice::from_raw_parts(entry.data.i32_, entry.count as usize) })
}
/// Halide pixel format code for `AIMAGE_FORMAT_RAW16` (MIPI RAW16 = 0x20).
pub(super) const HAL_PIXEL_FORMAT_RAW16: i32 = 32;
