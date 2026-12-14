//! AHB format checks for the pipeline worker. Split out of `pipeline_runner.rs`.

/// Describe an AHB and return its pixel format (0 when it is null).
pub(super) fn ahb_format(ahb: *mut ndk_sys::AHardwareBuffer) -> u32 {
    if ahb.is_null() {
        return 0;
    }
    let mut desc: ndk_sys::AHardwareBuffer_Desc = unsafe { std::mem::zeroed() };
    unsafe { ndk_sys::AHardwareBuffer_describe(ahb, &mut desc) };
    desc.format
}
/// Whether a camera AHB may back the MNN input tensor.
///
/// RAW16 planes are row-padded and the Vulkan backend rejects them for the
/// packed-int32 input; a rejected rebind also leaves the session input
/// unusable, so they must stay on the host-upload path.
pub(super) fn mnn_input_ahb_supported(format: u32) -> bool {
    format != AHARDWAREBUFFER_FORMAT_RAW16
}
/// `AHARDWAREBUFFER_FORMAT_RAW16`, the camera's Bayer plane format.
pub(super) const AHARDWAREBUFFER_FORMAT_RAW16: u32 = 0x20;
