//! Minimal `AHardwareBuffer` allocation with RAII release.
//!
//! The bindings are hand-rolled instead of pulled from `ndk-sys`: that crate
//! carries `#[link(name = "android")]` attributes which would leak `-landroid`
//! into non-Android CI links. Every symbol reference here is gated on
//! `target_os = "android"`.

use std::ffi::c_void;

/// `AHARDWAREBUFFER_FORMAT_BLOB` (0x21) — raw byte containers such as the
/// camera input slot.
pub const FORMAT_BLOB: u32 = 33;

/// Usage bits of the camera input slot: `CPU_READ_OFTEN | CPU_WRITE_OFTEN |
/// GPU_DATA_BUFFER`, the same combination `softisp-anw` allocates its input
/// slots with (values as spelled by the NDK header / ndk-sys 0.6, verified
/// against working device allocations).
pub const USAGE_INPUT_SLOT: u64 = 3 | 48 | 16_777_216;

/// `AHardwareBuffer_Desc` — mirrors the NDK struct layout exactly; the field
/// order and sizes are asserted by a unit test so a drift fails CI.
#[repr(C)]
#[derive(Debug, Default, Clone, Copy)]
pub struct Desc {
    pub width: u32,
    pub height: u32,
    pub layers: u32,
    pub format: u32,
    pub usage: u64,
    pub stride: u32,
    pub rfu0: u32,
    pub rfu1: u64,
}

/// Opaque NDK `AHardwareBuffer` handle.
#[repr(C)]
pub struct AHardwareBuffer {
    _private: [u8; 0],
}

/// Errors from [`Ahb::allocate`].
#[derive(Debug, thiserror::Error)]
pub enum Error {
    #[error("AHardwareBuffer allocation is only available on Android targets")]
    Unsupported,
    #[error("AHardwareBuffer_allocate({width}x{height}) failed: rc={rc}")]
    Allocate { width: u32, height: u32, rc: i32 },
}

/// An owned `AHardwareBuffer`: released on drop.
pub struct Ahb {
    ptr: *mut AHardwareBuffer,
}

impl Ahb {
    /// Allocates a buffer described by `desc`.
    pub fn allocate(desc: &Desc) -> Result<Self, Error> {
        Self::allocate_impl(desc)
    }

    /// A small BLOB buffer shaped like the camera input slot — the exact
    /// import kind the direct Vulkan path must handle. Used to probe whether
    /// the Vulkan driver survives an AHB property query on this device.
    pub fn probe_input_slot() -> Result<Self, Error> {
        Self::allocate(&Desc {
            width: 4096,
            height: 1,
            layers: 1,
            format: FORMAT_BLOB,
            usage: USAGE_INPUT_SLOT,
            ..Desc::default()
        })
    }

    /// The raw NDK handle.
    pub fn as_ptr(&self) -> *mut AHardwareBuffer {
        self.ptr
    }

    /// The handle erased to `void*` for the C FFI boundary.
    pub fn as_void_ptr(&self) -> *mut c_void {
        self.ptr.cast::<c_void>()
    }
}

#[cfg(target_os = "android")]
extern "C" {
    fn AHardwareBuffer_allocate(desc: *const Desc, out: *mut *mut AHardwareBuffer) -> i32;
    fn AHardwareBuffer_release(buffer: *mut AHardwareBuffer);
}

#[cfg(target_os = "android")]
impl Ahb {
    fn allocate_impl(desc: &Desc) -> Result<Self, Error> {
        let mut ptr: *mut AHardwareBuffer = std::ptr::null_mut();
        // SAFETY: `desc` is a valid pointer to a NDK-layout struct and `ptr`
        // is the required out-parameter; the NDK writes a handle or fails.
        let rc = unsafe { AHardwareBuffer_allocate(desc, &mut ptr) };
        if rc != 0 || ptr.is_null() {
            return Err(Error::Allocate {
                width: desc.width,
                height: desc.height,
                rc,
            });
        }
        Ok(Self { ptr })
    }
}

#[cfg(not(target_os = "android"))]
impl Ahb {
    fn allocate_impl(_desc: &Desc) -> Result<Self, Error> {
        Err(Error::Unsupported)
    }
}

impl Drop for Ahb {
    fn drop(&mut self) {
        #[cfg(target_os = "android")]
        if !self.ptr.is_null() {
            // SAFETY: the handle came from `AHardwareBuffer_allocate` and is
            // released exactly once here.
            unsafe { AHardwareBuffer_release(self.ptr) };
        }
        #[cfg(not(target_os = "android"))]
        {
            let _ = &self.ptr;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn desc_matches_ndk_layout() {
        // NDK AHardwareBuffer_Desc: 4×u32, u64 usage, u32 stride + rfu0, u64 rfu1.
        assert_eq!(std::mem::size_of::<Desc>(), 40);
        assert_eq!(std::mem::offset_of!(Desc, usage), 16);
        assert_eq!(std::mem::offset_of!(Desc, stride), 24);
        assert_eq!(std::mem::offset_of!(Desc, rfu1), 32);
    }

    #[test]
    fn probe_desc_is_blob_input_slot() {
        let desc = Desc {
            width: 4096,
            height: 1,
            layers: 1,
            format: FORMAT_BLOB,
            usage: USAGE_INPUT_SLOT,
            ..Desc::default()
        };
        assert_eq!(desc.format, 0x21);
        assert_ne!(desc.usage & 0x1000000, 0, "GPU_DATA_BUFFER bit must be set");
    }

    #[cfg(not(target_os = "android"))]
    #[test]
    fn allocate_is_unsupported_off_android() {
        assert!(matches!(
            Ahb::allocate(&Desc::default()),
            Err(Error::Unsupported)
        ));
    }
}
