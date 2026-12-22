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

use cam_types::isp_io::AhbHandle;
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
    /// Optional entry points (API 26+): resolved when present, null otherwise.
    pub(super) type AcquireFn = unsafe extern "C" fn(*mut AHardwareBuffer);
    pub(super) type DescribeFn = unsafe extern "C" fn(*const AHardwareBuffer, *mut Desc);
    pub(super) type GetNativeHandleFn = unsafe extern "C" fn(*const AHardwareBuffer) -> *mut c_void;
    /// Optional entry points (API 26+): resolved when present, null otherwise.
    pub(super) type LockFn =
        unsafe extern "C" fn(*mut c_void, u64, i32, *const c_void, *mut *mut c_void) -> i32;
    pub(super) type UnlockFn = unsafe extern "C" fn(*mut c_void, *mut i32) -> i32;

    pub(super) struct AhbApi {
        pub allocate: AllocateFn,
        pub release: ReleaseFn,
        /// Optional: absent on devices predating the symbol.
        pub acquire: Option<AcquireFn>,
        pub describe: Option<DescribeFn>,
        pub get_native_handle: Option<GetNativeHandleFn>,
        /// Optional: absent on devices predating the symbol.
        pub lock: Option<LockFn>,
        /// Optional: absent on devices predating the symbol.
        pub unlock: Option<UnlockFn>,
    }

    /// Transmute a resolved symbol into its fn pointer, or None when absent.
    ///
    /// # Safety
    ///
    /// `symbol` must be null or point to a function matching `T`.
    unsafe fn optional<T: Copy>(symbol: *const c_void) -> Option<T> {
        if symbol.is_null() {
            None
        } else {
            Some(unsafe { std::mem::transmute_copy(&symbol) })
        }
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
            // SAFETY: each resolved pointer is checked non-null and, when
            // present, matches the NDK signature; the handles stay open for
            // the process lifetime. An absent symbol stays None.
            acquire: unsafe { optional(resolve("AHardwareBuffer_acquire")) },
            describe: unsafe { optional(resolve("AHardwareBuffer_describe")) },
            get_native_handle: unsafe { optional(resolve("AHardwareBuffer_getNativeHandle")) },
            lock: unsafe { optional(resolve("AHardwareBuffer_lock")) },
            unlock: unsafe { optional(resolve("AHardwareBuffer_unlock")) },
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

// ── Operations over a borrowed handle (the AHB sidecar of cam-types' io) ──

/// Acquire an extra reference on `handle`.
///
/// No-op on a null handle, on hosts, and on devices predating
/// `AHardwareBuffer_acquire` (API 26): the symbol is resolved at runtime, so
/// the call degrades instead of failing to link.
///
/// # Safety
///
/// `handle` must be a live `AHardwareBuffer*` (or null).
pub unsafe fn ahb_acquire(handle: AhbHandle) {
    if handle.is_null() {
        return;
    }
    #[cfg(target_os = "android")]
    if let Ok(api) = api::get() {
        if let Some(acquire) = api.acquire {
            // SAFETY: the caller vouches for the handle; the fn matches the NDK.
            unsafe { acquire(handle.as_ptr().cast()) }
        }
    }
    #[cfg(not(target_os = "android"))]
    let _ = handle;
}

/// Release the reference taken by [`ahb_acquire`] (the same rules apply).
///
/// # Safety
///
/// `handle` must be a live `AHardwareBuffer*` (or null).
pub unsafe fn ahb_release(handle: AhbHandle) {
    if handle.is_null() {
        return;
    }
    #[cfg(target_os = "android")]
    if let Ok(api) = api::get() {
        // SAFETY: the caller vouches for the handle; release is a required
        // symbol (the API would not have loaded without it).
        unsafe { (api.release)(handle.as_ptr().cast()) }
    }
    #[cfg(not(target_os = "android"))]
    let _ = handle;
}

/// Describe `handle`, or `None` on a null handle / host / a device without
/// `AHardwareBuffer_describe`.
///
/// # Safety
///
/// `handle` must be a live `AHardwareBuffer*` (or null).
pub unsafe fn ahb_describe(handle: AhbHandle) -> Option<Desc> {
    if handle.is_null() {
        return None;
    }
    #[cfg(target_os = "android")]
    if let Ok(api) = api::get() {
        if let Some(describe) = api.describe {
            let mut desc = Desc::default();
            // SAFETY: the caller vouches for the handle; `desc` is a valid
            // out-parameter with the NDK layout (asserted by a unit test).
            unsafe { describe(handle.as_ptr().cast(), &mut desc) };
            return Some(desc);
        }
    }
    None
}

/// The dma-buf fd behind `handle`, or null when unavailable.
///
/// # Safety
///
/// `handle` must be a live `AHardwareBuffer*` (or null).
pub unsafe fn ahb_get_native_handle(handle: AhbHandle) -> *mut c_void {
    if handle.is_null() {
        return std::ptr::null_mut();
    }
    #[cfg(target_os = "android")]
    if let Ok(api) = api::get() {
        if let Some(get_native_handle) = api.get_native_handle {
            // SAFETY: the caller vouches for the handle.
            return unsafe { get_native_handle(handle.as_ptr().cast()) };
        }
    }
    std::ptr::null_mut()
}

/// Allocate an `AHardwareBuffer` via `AHardwareBuffer_allocate`, resolved at
/// runtime from the device's `libandroid.so`. Returns the NDK status code
/// (0 on success); on success `*out` receives the buffer handle. The caller
/// owns the returned handle and must pair it with [`ahb_release`].
///
/// Returns a negative error code when `AHardwareBuffer_allocate` is absent
/// from the device's libraries or on non-Android hosts.
///
/// # Safety
///
/// `desc` must point to a valid NDK-layout [`Desc`]; `out` must be a valid
/// out-parameter.
pub unsafe fn ahb_allocate(desc: *const Desc, out: *mut *mut AHardwareBuffer) -> i32 {
    if desc.is_null() || out.is_null() {
        return -1;
    }
    #[cfg(target_os = "android")]
    if let Ok(api) = api::get() {
        return unsafe { (api.allocate)(desc, out) };
    }
    #[cfg(not(target_os = "android"))]
    let _ = (desc, out);
    -1
}

/// Lock an `AHardwareBuffer` for CPU access via `AHardwareBuffer_lock`,
/// resolved at runtime from the device's `libandroid.so`. Returns the NDK
/// status code (0 on success). Degrades to `-1` on hosts and on devices
/// predating `AHardwareBuffer_lock` (API 26).
///
/// # Safety
///
/// `handle` must be a live `AHardwareBuffer*` (or null). `out` must be a
/// valid out-parameter when the lock succeeds.
pub unsafe fn ahb_lock(
    handle: AhbHandle,
    usage: u64,
    fence: i32,
    rect: *const c_void,
    out: *mut *mut c_void,
) -> i32 {
    if handle.is_null() {
        return -1;
    }
    #[cfg(target_os = "android")]
    if let Ok(api) = api::get() {
        if let Some(lock) = api.lock {
            return unsafe { lock(handle.as_ptr(), usage, fence, rect, out) };
        }
    }
    #[cfg(not(target_os = "android"))]
    let _ = (handle, usage, fence, rect, out);
    -1
}

/// Unlock an `AHardwareBuffer` via `AHardwareBuffer_unlock`, resolved at
/// runtime from the device's `libandroid.so`. Returns the NDK status code
/// (0 on success). Degrades to `-1` on hosts and on devices predating
/// `AHardwareBuffer_unlock` (API 26).
///
/// # Safety
///
/// `handle` must be a live `AHardwareBuffer*` (or null). `fence` must be a
/// valid out-parameter.
pub unsafe fn ahb_unlock(handle: AhbHandle, fence: *mut i32) -> i32 {
    if handle.is_null() {
        return -1;
    }
    #[cfg(target_os = "android")]
    if let Ok(api) = api::get() {
        if let Some(unlock) = api.unlock {
            return unsafe { unlock(handle.as_ptr(), fence) };
        }
    }
    #[cfg(not(target_os = "android"))]
    let _ = (handle, fence);
    -1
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
