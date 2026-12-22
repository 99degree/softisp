//! Minimal `AHardwareBuffer` allocation with RAII release.
//!
//! The bindings are hand-rolled instead of pulled from `ndk-sys`, and the
//! entry points are never linked directly: the NDK stub is the API-24
//! `libandroid.so`, which predates `AHardwareBuffer` (API 26), so a direct
//! `extern` left the symbols undefined in the consuming cdylib with no
//! `DT_NEEDED libandroid.so` entry (the linker drops `-landroid` under
//! `--as-needed`), and `dlopen` then failed. They are resolved at first use
//! with `dlopen`/`dlsym` against the device's `libandroid.so` (with a
//! `libnativewindow.so` fallback), and a device that lacks them reports
//! [`Error::Unavailable`] instead of failing to load the library. Every
//! symbol reference is gated on `target_os = "android"`.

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
    #[error("AHardwareBuffer entry points unavailable: {0}")]
    Unavailable(String),
    #[error("AHardwareBuffer_allocate({width}x{height}) failed: rc={rc}")]
    Allocate { width: u32, height: u32, rc: i32 },
}

/// Libraries that export the AHB entry points, in probe order.
#[cfg(any(target_os = "android", test))]
const AHB_LIBS: [&str; 2] = ["libandroid.so", "libnativewindow.so"];

/// The entry points this crate calls; all are API 26+.
#[cfg(any(target_os = "android", test))]
const REQUIRED_SYMBOLS: [&str; 2] = ["AHardwareBuffer_allocate", "AHardwareBuffer_release"];

/// Names from [`REQUIRED_SYMBOLS`] that `resolve` cannot find.
///
/// Pure so the host tests can exercise the error mapping without a device.
#[cfg(any(target_os = "android", test))]
fn missing_symbols(resolve: impl Fn(&str) -> *const c_void) -> Vec<&'static str> {
    REQUIRED_SYMBOLS
        .into_iter()
        .filter(|name| resolve(name).is_null())
        .collect()
}

/// Message for a device that does not export the AHB API.
#[cfg(any(target_os = "android", test))]
fn missing_api_message(missing: &[&str]) -> String {
    format!(
        "AHardwareBuffer API missing from {}: {}",
        AHB_LIBS.join("/"),
        missing.join(", ")
    )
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

/// AHB entry points resolved at runtime from the device's libraries.
#[cfg(target_os = "android")]
mod api {
    use std::ffi::{c_void, CString};
    use std::sync::OnceLock;

    use super::{missing_api_message, missing_symbols, AHardwareBuffer, Desc, Error, AHB_LIBS};

    pub(super) type AllocateFn =
        unsafe extern "C" fn(*const Desc, *mut *mut AHardwareBuffer) -> i32;
    pub(super) type ReleaseFn = unsafe extern "C" fn(*mut AHardwareBuffer);

    pub(super) struct AhbApi {
        pub allocate: AllocateFn,
        pub release: ReleaseFn,
    }

    static API: OnceLock<Result<AhbApi, String>> = OnceLock::new();

    /// The cached entry points, or the reason the device lacks them.
    pub(super) fn get() -> Result<&'static AhbApi, Error> {
        match API.get_or_init(load) {
            Ok(api) => Ok(api),
            Err(message) => Err(Error::Unavailable(message.clone())),
        }
    }

    fn load() -> Result<AhbApi, String> {
        let mut handles: Vec<*mut c_void> = Vec::new();
        for name in AHB_LIBS {
            let name = CString::new(name).expect("static library name has no NUL");
            // SAFETY: `name` is a valid NUL-terminated string and the flags are
            // plain constants. The handles are intentionally never closed: the
            // resolved pointers are cached for the process lifetime.
            let handle = unsafe { libc::dlopen(name.as_ptr(), libc::RTLD_NOW | libc::RTLD_LOCAL) };
            if !handle.is_null() {
                handles.push(handle);
            }
        }
        if handles.is_empty() {
            return Err(format!("dlopen {} failed", AHB_LIBS.join("/")));
        }
        let resolve = |symbol: &str| -> *const c_void {
            let symbol = CString::new(symbol).expect("static symbol name has no NUL");
            handles
                .iter()
                .map(|&handle| unsafe { libc::dlsym(handle, symbol.as_ptr()).cast_const() })
                .find(|pointer| !pointer.is_null())
                .unwrap_or(std::ptr::null())
        };
        let missing = missing_symbols(resolve);
        if !missing.is_empty() {
            return Err(missing_api_message(&missing));
        }
        // SAFETY: `missing_symbols` just proved both symbols resolve to real
        // functions matching the NDK signatures, and the never-closed handles
        // keep them valid for the process lifetime.
        Ok(AhbApi {
            allocate: unsafe {
                std::mem::transmute::<*const c_void, AllocateFn>(resolve(
                    "AHardwareBuffer_allocate",
                ))
            },
            release: unsafe {
                std::mem::transmute::<*const c_void, ReleaseFn>(resolve("AHardwareBuffer_release"))
            },
        })
    }
}

#[cfg(target_os = "android")]
impl Ahb {
    fn allocate_impl(desc: &Desc) -> Result<Self, Error> {
        let api = api::get()?;
        let mut ptr: *mut AHardwareBuffer = std::ptr::null_mut();
        // SAFETY: `desc` is a valid pointer to a NDK-layout struct and `ptr`
        // is the required out-parameter; the NDK writes a handle or fails.
        let rc = unsafe { (api.allocate)(desc, &mut ptr) };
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
            // released exactly once here. The resolver is cached and an `Ahb`
            // only exists if allocation resolved both entry points; on the
            // impossible miss, leak the buffer rather than call a null pointer.
            if let Ok(api) = api::get() {
                unsafe { (api.release)(self.ptr) };
            }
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

    fn present() -> *const c_void {
        std::ptr::NonNull::<c_void>::dangling().as_ptr()
    }

    #[test]
    fn every_missing_ahb_symbol_is_named() {
        // Stopping at the first miss hid the rest: report all absent entry
        // points so one message distinguishes a pre-AHB device from a device
        // that lost a single symbol.
        let absent = ["AHardwareBuffer_release"];
        let missing = missing_symbols(|name| {
            if absent.contains(&name) {
                std::ptr::null()
            } else {
                present()
            }
        });
        assert_eq!(missing, absent.to_vec());
    }

    #[test]
    fn a_complete_device_reports_no_missing_symbols() {
        assert!(missing_symbols(|_| present()).is_empty());
    }

    #[test]
    fn missing_api_message_names_every_symbol_and_library() {
        let message = missing_api_message(&["AHardwareBuffer_allocate"]);
        assert!(message.contains("AHardwareBuffer_allocate"), "{message}");
        assert!(message.contains("libandroid.so"), "{message}");
        assert!(message.contains("libnativewindow.so"), "{message}");
    }
}
