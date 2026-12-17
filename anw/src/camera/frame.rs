//! Camera frame ownership: the raw frame, its AHB reference and image guard.
//!
//! Split out of `camera.rs`.

use super::*;
use cam_types::mmap_buffer::MmapVec;

/// Closes an `AImage` exactly once when dropped.
pub(super) struct ImageGuard(pub(super) *mut sys::AImage);
impl Drop for ImageGuard {
    fn drop(&mut self) {
        if !self.0.is_null() {
            unsafe { sys::AImage_delete(self.0) };
            self.0 = null_mut();
        }
    }
}
/// A tightly packed Bayer frame ready for the ISP.
pub struct RawFrame {
    /// At least `width * height` little-endian `u16` samples. AHB skip-CPU
    /// frames carry no host copy at all — the pixels live only in the AHB and
    /// `ahb_capacity_bytes` carries the size the binding needs.
    pub data: MmapVec<u16>,
    /// Frame width in pixels.
    pub width: u32,
    /// Frame height in pixels.
    pub height: u32,
    /// Capture timestamp in nanoseconds, or 0 when the sensor gave none.
    pub timestamp_ns: u64,
    /// Byte capacity reported for the frame's AHB binding: the AHB's padded
    /// size on the skip-CPU path, the packed host copy's size on the fallback
    /// path; zero when the frame carries no AHB. A skip-CPU frame has no host
    /// mapping, so this is the only place its size exists.
    pub ahb_capacity_bytes: usize,
    /// Acquired MediaNDK AHB to bind directly as MNN input. Only set for a
    /// tight RAW16 plane; YUV and padded RAW frames stay on the host path.
    pub(crate) ahb: Option<AhbRef>,
}
impl RawFrame {
    /// An AHB skip-CPU frame: the pixels live only in the acquired AHB, with
    /// no host copy and no placeholder mapping.
    ///
    /// `ahb_capacity_bytes` is the binding capacity the worker reports for the
    /// AHB; the zero-filled placeholder mapping this replaces used to carry it
    /// as `data.len() * 2` and cost a ~10 MB mmap plus first-touch faults per
    /// frame.
    pub(crate) fn ahb_skip_cpu(
        width: u32,
        height: u32,
        timestamp_ns: u64,
        ahb_capacity_bytes: usize,
        ahb: Option<AhbRef>,
    ) -> Self {
        Self {
            data: MmapVec::empty(),
            width,
            height,
            timestamp_ns,
            ahb_capacity_bytes,
            ahb,
        }
    }
    /// View the samples as the little-endian byte stream MNN expects.
    ///
    /// The pipeline runs only on little-endian Android targets, so the in-memory
    /// `u16` representation is already the required byte order. Callers that
    /// need a stable upload buffer borrow this slice directly instead of
    /// widening every sample a second time.
    pub(crate) fn data_bytes(&self) -> &[u8] {
        unsafe {
            std::slice::from_raw_parts(
                self.data.as_ptr() as *const u8,
                self.data.len().saturating_mul(2),
            )
        }
    }
}
/// An acquired reference to the reader's `AHardwareBuffer`.
///
/// `AImage_delete()` only drops the reader's reference; acquiring keeps the
/// buffer alive until inference has consumed the frame.
pub(crate) struct AhbRef(pub(super) *mut sys::AHardwareBuffer);
impl AhbRef {
    pub(crate) fn ptr(&self) -> *mut sys::AHardwareBuffer {
        self.0
    }
}
unsafe impl Send for AhbRef {}
impl Drop for AhbRef {
    fn drop(&mut self) {
        if !self.0.is_null() {
            unsafe { sys::AHardwareBuffer_release(self.0) };
            self.0 = std::ptr::null_mut();
        }
    }
}
