//! Path B presentation: `AHardwareBuffer` + `ASurfaceControl` / `ASurfaceTransaction`.
//!
//! This is the **no-Vulkan-context, no-swapchain** presentation path. Instead of
//! `VkSwapchainKHR` + `vkQueuePresentKHR`, we take the worker's already-GPU-written
//! `AHardwareBuffer` mapping (`AhbOutputSlot` / `AhbView`), create an
//! `ASurfaceControl` from the app's `ANativeWindow`, build an
//! `ASurfaceTransaction` attaching that AHB to the control, and call
//! `ASurfaceTransaction_apply()` — SurfaceFlinger consumes the buffer on the next
//! VSYNC, no CPU blit, no intermediate `ANativeWindow_lock` copy.
//!
//! This mirrors ncnn's output recommendation: a separate exportable AHB buffer
//! + `vkGetMemoryAndroidHardwareBufferANDROID` / `ASurfaceTransaction` handoff.
//!
//! The MNN Vulkan backend already imported the AHB as `VkDeviceMemory` and wrote
//! the display shader output straight into it; `mnn_run_ahb_output()` already
//! waited for GPU completion (`output->wait(MAP_TENSOR_READ, true)`), so the
//! mapping contains valid pixels by the time we reach here.
//!
//! `ASurfaceControl` / `ASurfaceTransaction` are **not** in `ndk-sys` 0.6, so we
//! dlsym them from `libnativewindow.so` at runtime (same pattern as
//! `vulkan_display.rs` dlsyms the Vulkan loader).

use std::ffi::CString;
use std::os::raw::{c_int, c_void};
use std::sync::atomic::{AtomicBool, Ordering};

// ── Function pointer types ──────────────────────────────────────────────────

type PfnAsurfaceControlCreateFromWindow =
    extern "C" fn(*mut c_void /*ANativeWindow*/) -> *mut ASurfaceControl;
type PfnAsurfaceControlRelease = extern "C" fn(*mut ASurfaceControl);
type PfnAsurfaceTransactionCreate = extern "C" fn() -> *mut ASurfaceTransaction;
type PfnAsurfaceTransactionDelete = extern "C" fn(*mut ASurfaceTransaction);
type PfnAsurfaceTransactionSetBuffer = extern "C" fn(
    *mut ASurfaceTransaction,
    *mut ASurfaceControl,
    *mut c_void, /*AHardwareBuffer*/
    i32,         /*acquire_fence_fd, -1 for none; the framework takes ownership*/
);
type PfnAsurfaceTransactionApply = extern "C" fn(*mut ASurfaceTransaction);

/// Invoked when the compositor releases a presented buffer.
///
/// Matches the NDK `ASurfaceTransaction_OnBufferRelease` typedef
/// (`surface_control.h`): `release_fence_fd` is the fence that signals when
/// the buffer has actually been released. `>= 0` means the buffer is **not
/// yet released** and the recipient owns the fd (it must be closed); `-1`
/// means the buffer is already released. Freeing the slot without honouring
/// the fence lets the next GPU write land in a buffer that is still being
/// scanned out — the torn-frame artifact this callback exists to prevent.
pub type PfnBufferRelease = extern "C" fn(*mut c_void, release_fence_fd: c_int);

type PfnAsurfaceTransactionSetBufferWithRelease = extern "C" fn(
    *mut ASurfaceTransaction,
    *mut ASurfaceControl,
    *mut c_void, /*AHardwareBuffer*/
    i32,         /*acquire_fence_fd, -1 for none*/
    *mut c_void, /*context*/
    PfnBufferRelease,
);

/// Opaque handle types for `libnativewindow.so`.
pub type ASurfaceControl = c_void;
pub type ASurfaceTransaction = c_void;

/// Entry points the Path B presenter needs.
///
/// Listed once so a device that is missing several of them reports all of
/// them, instead of dying on whichever `dlsym` happened to run first.
pub const REQUIRED_SYMBOLS: [&str; 6] = [
    "ASurfaceControl_createFromWindow",
    "ASurfaceControl_release",
    "ASurfaceTransaction_create",
    "ASurfaceTransaction_delete",
    "ASurfaceTransaction_setBuffer",
    "ASurfaceTransaction_apply",
];

/// Names from [`REQUIRED_SYMBOLS`] that `resolve` cannot find.
fn missing_symbols(resolve: impl Fn(&str) -> *const c_void) -> Vec<&'static str> {
    REQUIRED_SYMBOLS
        .into_iter()
        .filter(|name| resolve(name).is_null())
        .collect()
}

/// Message for a device that does not export the Path B API.
///
/// Names every absent symbol: one line has to be enough to tell a device that
/// predates `ASurfaceControl` apart from one that lost a single entry point.
fn missing_api_message(missing: &[&str]) -> String {
    format!(
        "AHB display API missing from libnativewindow.so/libandroid.so: {}",
        missing.join(", ")
    )
}

/// Loader for `libnativewindow.so` surface-control entry points.
///
/// All symbols are resolved via `dlsym` at runtime so the crate links cleanly
/// on any NDK version that ships `libnativewindow.so`.
pub struct SurfaceControlLoader {
    pub create_from_window: PfnAsurfaceControlCreateFromWindow,
    pub release: PfnAsurfaceControlRelease,
    pub txn_create: PfnAsurfaceTransactionCreate,
    pub txn_delete: PfnAsurfaceTransactionDelete,
    pub txn_set_buffer: PfnAsurfaceTransactionSetBuffer,
    /// `ASurfaceTransaction_setBufferWithRelease` (API 36+), when the device
    /// exports it: the release callback reports when the buffer is reusable.
    pub txn_set_buffer_with_release: Option<PfnAsurfaceTransactionSetBufferWithRelease>,
    pub txn_apply: PfnAsurfaceTransactionApply,
    /// The opened libraries, kept alive while the entry points are used.
    pub handle: *mut c_void,
    pub extra: *mut c_void,
}

unsafe impl Send for SurfaceControlLoader {}
unsafe impl Sync for SurfaceControlLoader {}

impl SurfaceControlLoader {
    /// Open `libnativewindow.so` and resolve all entry points.
    ///
    /// # Safety
    ///
    /// Must be called on Android where `libnativewindow.so` is present.
    pub unsafe fn open() -> Result<Self, String> {
        // The ASurfaceControl entry points are in libandroid.so on current
        // Android, but some NDK versions put them in libnativewindow.so. Open
        // both and resolve across them: picking one up front silently missed
        // them when libnativewindow.so existed but did not export them.
        let mut handles = [std::ptr::null_mut(); 2];
        for (slot, name) in handles
            .iter_mut()
            .zip(["libnativewindow.so", "libandroid.so"])
        {
            let name = CString::new(name).unwrap();
            *slot = libc::dlopen(name.as_ptr(), libc::RTLD_NOW);
        }
        let opened: Vec<*mut c_void> = handles
            .into_iter()
            .filter(|handle| !handle.is_null())
            .collect();
        if opened.is_empty() {
            return Err("dlopen libnativewindow.so/libandroid.so failed".to_string());
        }
        let sym = |s: &str| -> *const c_void {
            let c = CString::new(s).unwrap();
            opened
                .iter()
                .map(|&handle| libc::dlsym(handle, c.as_ptr()))
                .find(|&pointer| !pointer.is_null())
                .unwrap_or(std::ptr::null_mut())
        };
        let missing = missing_symbols(sym);
        if !missing.is_empty() {
            for handle in opened {
                libc::dlclose(handle);
            }
            return Err(missing_api_message(&missing));
        }
        // `missing_symbols` just proved every one of these resolves, so the
        // casts below never see a null pointer.
        Ok(Self {
            create_from_window: unsafe {
                std::mem::transmute::<*const c_void, PfnAsurfaceControlCreateFromWindow>(sym(
                    "ASurfaceControl_createFromWindow",
                ))
            },
            release: unsafe {
                std::mem::transmute::<*const c_void, PfnAsurfaceControlRelease>(sym(
                    "ASurfaceControl_release",
                ))
            },
            txn_create: unsafe {
                std::mem::transmute::<*const c_void, PfnAsurfaceTransactionCreate>(sym(
                    "ASurfaceTransaction_create",
                ))
            },
            txn_delete: unsafe {
                std::mem::transmute::<*const c_void, PfnAsurfaceTransactionDelete>(sym(
                    "ASurfaceTransaction_delete",
                ))
            },
            txn_set_buffer: unsafe {
                std::mem::transmute::<*const c_void, PfnAsurfaceTransactionSetBuffer>(sym(
                    "ASurfaceTransaction_setBuffer",
                ))
            },
            txn_apply: unsafe {
                std::mem::transmute::<*const c_void, PfnAsurfaceTransactionApply>(sym(
                    "ASurfaceTransaction_apply",
                ))
            },
            txn_set_buffer_with_release: {
                // Optional: Android 16 added it, older systems do not have it.
                let pointer = sym("ASurfaceTransaction_setBufferWithRelease");
                (!pointer.is_null()).then(|| unsafe {
                    std::mem::transmute::<
                        *const c_void,
                        PfnAsurfaceTransactionSetBufferWithRelease,
                    >(pointer)
                })
            },
            handle: opened[0],
            extra: opened.get(1).copied().unwrap_or(std::ptr::null_mut()),
        })
    }
}

impl Drop for SurfaceControlLoader {
    fn drop(&mut self) {
        for handle in [self.handle, self.extra] {
            if !handle.is_null() {
                unsafe { libc::dlclose(handle) };
            }
        }
    }
}

/// Zero-copy display sink: presents an `AHardwareBuffer` directly to
/// SurfaceFlinger via `ASurfaceTransaction`, with no CPU blit.
///
/// The layer stays attached to the window for the whole window lifetime, so it
/// can outlive its usefulness: once the wgpu swapchain owns the window, the AHB
/// layer is hidden ([`AhbDisplay::hide`]) or both previews would show at once.
/// Hiding is reversible: if the surface path retires, [`AhbDisplay::show`] lets
/// the next present re-attach a buffer.
pub struct AhbDisplay {
    loader: SurfaceControlLoader,
    control: *mut ASurfaceControl,
    window_width: u32,
    window_height: u32,
    /// The layer's buffer was cleared and further presents are dropped until
    /// [`AhbDisplay::show`]. See the struct docs.
    hidden: bool,
}

unsafe impl Send for AhbDisplay {}
unsafe impl Sync for AhbDisplay {}

impl AhbDisplay {
    /// Create an `ASurfaceControl` bound to `window`.
    ///
    /// `window` is the `ANativeWindow*` from `android_app.window` (via
    /// `NativeWindow::as_ptr()` or equivalent).
    ///
    /// # Safety
    ///
    /// `window` must be a valid `ANativeWindow*` pointer.
    pub unsafe fn new(window: *mut c_void) -> Result<Self, String> {
        let loader = SurfaceControlLoader::open()?;
        let control = (loader.create_from_window)(window);
        if control.is_null() {
            return Err("ASurfaceControl_createFromWindow returned null".into());
        }
        Ok(Self {
            loader,
            control,
            window_width: 0,
            window_height: 0,
            hidden: false,
        })
    }

    /// Detach the layer's buffer and drop further presents until [`Self::show`].
    ///
    /// Used once the wgpu swapchain owns the window: the AHB layer was latched
    /// on the window from earlier frames and would keep showing a second
    /// preview next to the swapchain's. A transaction with a null buffer
    /// clears the layer, and the framework releases its reference on the old
    /// buffer (running any pending buffer-release callback).
    ///
    /// Idempotent: a second call is a no-op.
    pub fn hide(&mut self) -> Result<(), String> {
        if self.hidden {
            return Ok(());
        }
        let txn = (self.loader.txn_create)();
        if txn.is_null() {
            return Err("ASurfaceTransaction_create returned null".into());
        }
        // Null AHB: the documented way to clear a layer's buffer. The acquire
        // fence is -1 (none) and the framework takes ownership of it anyway.
        (self.loader.txn_set_buffer)(txn, self.control, std::ptr::null_mut(), -1);
        (self.loader.txn_apply)(txn);
        (self.loader.txn_delete)(txn);
        self.hidden = true;
        log::info!("ahb-display: hid the AHB layer (swapchain owns the window)");
        Ok(())
    }

    /// Re-enable the layer after [`Self::hide`]; the next present attaches a
    /// buffer again.
    ///
    /// Used when the surface path retires (a wedged `vkQueuePresentKHR`) so the
    /// AHB preview can take over instead of leaving a frozen swapchain image.
    pub fn show(&mut self) {
        if !self.hidden {
            return;
        }
        self.hidden = false;
        log::info!("ahb-display: showing the AHB layer again (surface path retired)");
    }

    /// Present a raw `AHardwareBuffer*` directly to SurfaceFlinger.
    ///
    /// `ahb` is the producer-owned `AHardwareBuffer*` (e.g. from
    /// `AhbOutputSlot` via `AhbBinding.ptr`). `bytes` is the CPU-mapped slice
    /// of the same buffer — passed for the caller's bookkeeping but SurfaceFlinger
    /// reads from the AHB handle itself, not from `bytes`.
    ///
    /// # Safety
    ///
    /// `ahb` must be a valid, live `AHardwareBuffer*` that remains valid until
    /// SurfaceFlinger releases it. `bytes` must describe the same buffer's
    /// mapped range.
    pub unsafe fn present_ahb_raw(
        &mut self,
        ahb: *mut c_void,
        _bytes: &[u8],
        width: u32,
        height: u32,
        release: Option<(*mut c_void, PfnBufferRelease)>,
    ) -> Result<usize, String> {
        if self.hidden {
            // The swapchain owns the window and this layer is hidden: dropping
            // the buffer keeps the single-preview contract. The release
            // callback still runs (fence -1, never reached the compositor), so
            // the worker's slot is not left busy.
            if let Some((context, callback)) = release {
                callback(context, -1);
            }
            return Ok(0);
        }
        if ahb.is_null() {
            if let Some((context, callback)) = release {
                // The buffer never reached the compositor: per the release
                // contract it is already released (fence -1).
                callback(context, -1);
            }
            return Err("null AHardwareBuffer".into());
        }

        let txn = (self.loader.txn_create)();
        if txn.is_null() {
            if let Some((context, callback)) = release {
                callback(context, -1);
            }
            return Err("ASurfaceTransaction_create returned null".into());
        }

        // No acquire fence: the AHB write has completed before present, and the
        // framework takes ownership of whatever fd is passed. With the API 36
        // entry point the compositor reports the buffer as reusable through the
        // callback (possibly via a release fence the callback must drain);
        // without it the callback runs right away with fence -1, as before.
        match (self.loader.txn_set_buffer_with_release, release) {
            (Some(set_buffer_with_release), Some((context, callback))) => {
                set_buffer_with_release(txn, self.control, ahb, -1, context, callback);
            }
            (_, release) => {
                (self.loader.txn_set_buffer)(txn, self.control, ahb, -1);
                if let Some((context, callback)) = release {
                    callback(context, -1);
                }
            }
        }

        // Optionally set a desired present time (VSYNC-aligned). We skip it
        // here for simplicity; SurfaceFlinger presents on the next VSYNC.

        (self.loader.txn_apply)(txn);
        (self.loader.txn_delete)(txn);

        self.window_width = width;
        self.window_height = height;
        Ok((width as usize) * (height as usize) * 4)
    }
}

impl Drop for AhbDisplay {
    fn drop(&mut self) {
        if !self.control.is_null() {
            (self.loader.release)(self.control);
        }
    }
}

/// Check that this device exports every Path B entry point.
///
/// Probed before the pipeline starts: AHB output is only useful when the
/// presenter can read the AHB. Discovering the API is absent after the engines
/// are already running leaves MNN writing into a buffer the screen never
/// shows — indistinguishable from a black frame.
pub fn probe() -> Result<(), String> {
    let result = unsafe { SurfaceControlLoader::open().map(|_| ()) };
    AVAILABLE.store(result.is_ok(), Ordering::Release);
    result
}

/// Whether the last [`probe`] found a presenter that consumes AHBs directly.
///
/// The direct Vulkan engine cannot produce host pixels, so when this is false
/// the AHB output has to stay enabled and the CPU blit reads its mapping.
pub fn available() -> bool {
    AVAILABLE.load(Ordering::Acquire)
}

static AVAILABLE: AtomicBool = AtomicBool::new(false);

#[cfg(test)]
mod tests {
    use super::*;

    fn present() -> *const c_void {
        std::ptr::NonNull::<c_void>::dangling().as_ptr()
    }

    #[test]
    fn every_missing_ahb_symbol_is_named() {
        // Stopping at the first miss hid the rest: a device that predates
        // `ASurfaceControl` looked like it was missing a single entry point.
        let absent = [
            "ASurfaceControl_createFromWindow",
            "ASurfaceTransaction_apply",
        ];
        let missing = missing_symbols(|name| {
            if absent.contains(&name) {
                std::ptr::null()
            } else {
                present()
            }
        });
        assert_eq!(missing, absent.to_vec());
        let message = missing_api_message(&missing);
        for name in absent {
            assert!(message.contains(name), "message omits {name}: {message}");
        }
    }

    #[test]
    fn a_complete_device_reports_no_missing_symbols() {
        assert!(missing_symbols(|_| present()).is_empty());
    }
}
