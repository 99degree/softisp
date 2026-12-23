//! AHB ownership for the pipeline worker. Split out of `pipeline_runner.rs`.

/// CPU mapping of the camera AHB held for the duration of one inference.///
/// `Drop` unlocks the buffer, so the success, engine-error and early-continue
/// paths all release it exactly once.
pub(super) struct CameraAhbLock {
    pub(super) ahb: *mut ndk_sys::AHardwareBuffer,
    pub(super) ptr: *mut u8,
    pub(super) len: usize,
    pub(super) row_stride: usize,
}
