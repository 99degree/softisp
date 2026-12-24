//! Android implementation: real `dlopen`/`dlsym` of `libnativewindow.so` /
//! `libandroid.so` plus the `ASurfaceControl` / `ASurfaceTransaction` calls.

use std::ffi::CString;
use std::os::raw::{c_int, c_void};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::Arc;

use super::{
    missing_api_message, missing_symbols, LayerGate, PendingRelease, PresentError, PresentFrame,
    Presented,
};

// ── Function pointer types ──────────────────────────────────────────────

/// `ASurfaceControl_createFromWindow(ANativeWindow*) -> ASurfaceControl*`.
type PfnAsurfaceControlCreateFromWindow =
    extern "C" fn(*mut c_void /*ANativeWindow*/) -> *mut ASurfaceControl;

/// `ASurfaceControl_release(ASurfaceControl*)`.
type PfnAsurfaceControlRelease = extern "C" fn(*mut ASurfaceControl);

/// `ASurfaceTransaction_create() -> ASurfaceTransaction*`.
type PfnAsurfaceTransactionCreate = extern "C" fn() -> *mut ASurfaceTransaction;

/// `ASurfaceTransaction_delete(ASurfaceTransaction*)`.
type PfnAsurfaceTransactionDelete = extern "C" fn(*mut ASurfaceTransaction);

/// `ASurfaceTransaction_setBuffer(txn, control, AHardwareBuffer*,
/// acquire_fence_fd)` — the framework takes ownership of the fence fd.
type PfnAsurfaceTransactionSetBuffer = extern "C" fn(
    *mut ASurfaceTransaction,
    *mut ASurfaceControl,
    *mut c_void, /*AHardwareBuffer*/
    i32,         /*acquire_fence_fd, -1 for none*/
);

/// `ASurfaceTransaction_apply(ASurfaceTransaction*)` — hands the transaction
/// to SurfaceFlinger, which latches the buffer on the next VSYNC.
type PfnAsurfaceTransactionApply = extern "C" fn(*mut ASurfaceTransaction);

/// Release callback reported by the compositor when a presented buffer is
/// reusable. Matches `ASurfaceTransaction_OnBufferRelease`:
/// `release_fence_fd >= 0` means the buffer is not yet released and the
/// recipient owns the fd (it must be closed); `-1` means already released.
pub type ReleaseCb = extern "C" fn(*mut c_void, release_fence_fd: c_int);

/// `ASurfaceTransaction_setBufferWithRelease(txn, control, ahb, acquire_fd,
/// context, on_release)` — Android 16+; optional, absent on older systems.
type PfnAsurfaceTransactionSetBufferWithRelease = extern "C" fn(
    *mut ASurfaceTransaction,
    *mut ASurfaceControl,
    *mut c_void, /*AHardwareBuffer*/
    i32,         /*acquire_fence_fd, -1 for none*/
    *mut c_void, /*context*/
    ReleaseCb,
);

/// Opaque handle types for `libnativewindow.so` (mirror the NDK's
/// `surface_control.h`: both are pointers to opaque structs).
pub type ASurfaceControl = c_void;
pub type ASurfaceTransaction = c_void;

// ── Loader ──────────────────────────────────────────────────────────────

/// Loader for `libnativewindow.so` surface-control entry points.
///
/// All symbols are resolved via `dlsym` at runtime so the crate links
/// cleanly on any NDK version that ships `libnativewindow.so`. The opened
/// libraries are kept alive (and `dlclose`d on drop) while the entry points
/// are in use.
///
/// Ported from `anw/src/ahb_display.rs` (`SurfaceControlLoader`).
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
    /// The `ASurfaceControl` entry points are in `libandroid.so` on current
    /// Android, but some NDK versions put them in `libnativewindow.so`. Open
    /// both and resolve across them: picking one up front silently missed
    /// them when `libnativewindow.so` existed but did not export them.
    ///
    /// # Safety
    ///
    /// Must be called on Android where `libnativewindow.so` is present.
    pub unsafe fn open() -> Result<Self, String> {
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
        // Resolve every symbol across the two libraries through
        // cam-native-android's shared runtime resolver, so the dlsym logic
        // lives in one place instead of being repeated per crate. `opened`
        // is still tracked so the libraries can be dlclosed on drop/error.
        let libs = ["libnativewindow.so", "libandroid.so"];
        let sym =
            |s: &str| -> *const c_void { cam_native_android::symbol::runtime_symbol(&libs, s) };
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

// ── Layer ───────────────────────────────────────────────────────────────

/// Present layer bound to a single `ANativeWindow`.
///
/// The layer lives for the window lifetime; `hide()` detaches its buffer and
/// drops further presents until `show()` re-attaches, so exactly one
/// presenter owns the window at a time.
///
/// Ported from `anw/src/ahb_display.rs` (`AhbDisplay`, renamed `AhbLayer`).
pub struct AhbLayer {
    loader: SurfaceControlLoader,
    control: *mut ASurfaceControl,
    window_width: u32,
    window_height: u32,
    /// Hide/show intent and applied state. Presents are gated on the intent,
    /// not on the transaction succeeding (audit defect #6).
    gate: LayerGate,
    /// Release callbacks handed to SurfaceFlinger via `setBufferWithRelease`
    /// whose buffers the compositor has not released yet. Completed with
    /// fence `-1` by `hide()`/`drop()` so a never-consumed buffer on a hidden
    /// layer cannot strand a slot lease forever.
    ///
    /// Shared: a release context keeps a handle after the layer is gone, so a
    /// late compositor callback never touches a freed list.
    pending: Arc<PendingRelease>,
}

unsafe impl Send for AhbLayer {}
unsafe impl Sync for AhbLayer {}

impl AhbLayer {
    /// Create an `ASurfaceControl` bound to `window`.
    ///
    /// `window` is the `ANativeWindow*` pointer from the app's native window.
    ///
    /// # Safety
    ///
    /// `window` must be a valid `ANativeWindow*` pointer.
    fn new(window: *mut c_void) -> Result<Self, String> {
        // SAFETY: the caller contract above guarantees `window` is a valid
        // ANativeWindow; the loader resolves the system entry points.
        let loader = unsafe { SurfaceControlLoader::open() }?;
        let control = (loader.create_from_window)(window);
        if control.is_null() {
            return Err("ASurfaceControl_createFromWindow returned null".into());
        }
        Ok(Self {
            loader,
            control,
            window_width: 0,
            window_height: 0,
            gate: LayerGate::default(),
            pending: Arc::new(PendingRelease::new()),
        })
    }

    /// Shared handle to this layer's pending-release list, for the release
    /// context to register its completion with. The handle keeps the list
    /// alive after the layer is gone, so a late compositor callback never
    /// touches a freed list; the completion unregisters itself on first fire.
    pub fn pending(&self) -> Arc<PendingRelease> {
        Arc::clone(&self.pending)
    }

    /// Detach the layer's buffer and drop further presents until
    /// [`Self::show`].
    ///
    /// Used once another presenter owns the window: the AHB layer was latched
    /// on the window from earlier frames and would keep showing a second
    /// preview next to it. A transaction with a null buffer clears the layer,
    /// and the framework releases its reference on the old buffer (running
    /// any pending buffer-release callback).
    ///
    /// Idempotent: a second call is a no-op.
    pub fn hide(&mut self) -> Result<(), String> {
        if self.gate.is_hidden() {
            return Ok(());
        }
        // Record the intent before the transaction: presents stop even if it
        // fails, so a hide error cannot leave two producers on the window
        // (audit defect #6).
        self.gate.request_hide();
        let txn = (self.loader.txn_create)();
        if txn.is_null() {
            self.gate.hide_failed();
            return Err("ASurfaceTransaction_create returned null".into());
        }
        // Null AHB: the documented way to clear a layer's buffer. The acquire
        // fence is -1 (none) and the framework takes ownership of it anyway.
        (self.loader.txn_set_buffer)(txn, self.control, std::ptr::null_mut(), -1);
        (self.loader.txn_apply)(txn);
        (self.loader.txn_delete)(txn);
        self.gate.hide_applied();
        // The null-buffer transaction detaches any buffer the compositor has
        // not yet released. Complete the pending release callbacks with fence
        // -1: the compositor will not consume a buffer on a hidden layer, so
        // its callbacks for these buffers never fire and the slots would be
        // stranded forever without this.
        self.pending.complete_all(-1);
        log::info!("ahb-present: hid the AHB layer (another presenter owns the window)");
        Ok(())
    }

    /// Re-enable the layer after [`Self::hide`]; the next [`present`]
    /// attaches a buffer again.
    ///
    /// Used when the other presenter path retires so the AHB preview can take
    /// over instead of leaving a frozen image.
    pub fn show(&mut self) {
        if self.gate.may_present() && !self.gate.is_hidden() {
            return;
        }
        self.gate.show();
        log::info!("ahb-present: showing the AHB layer again (other presenter retired)");
    }
}

impl Drop for AhbLayer {
    fn drop(&mut self) {
        // Complete any pending release callbacks before detaching the layer:
        // the compositor will never consume buffers on a layer that is going
        // away, so their callbacks never fire and the slots would be stranded.
        self.pending.complete_all(-1);
        if !self.control.is_null() {
            (self.loader.release)(self.control);
        }
    }
}

// ── Free functions (the public Path B API) ──────────────────────────────

/// Create a present layer bound to `window` (an `ANativeWindow*`).
///
/// Resolves the `ASurfaceControl_*`/`ASurfaceTransaction_*` entry points by
/// `dlsym` from `libnativewindow.so`/`libandroid.so` at runtime, so the
/// crate links cleanly on any NDK version shipping `libnativewindow.so`.
///
/// # Safety
///
/// `window` must be a valid `ANativeWindow*` pointer.
///
/// Ported from `anw/src/ahb_display.rs` (`AhbDisplay::new`).
pub unsafe fn create_layer(window: *mut c_void) -> Result<AhbLayer, String> {
    AhbLayer::new(window)
}

/// Present one frame on the layer.
///
/// `frame.binding` is the producer-owned `AHardwareBuffer*` (`R8G8B8A8` image
/// at `width`×`height`) whose pixels are already valid — the engine flushed it
/// (`AHardwareBuffer_unlock`, or GPU completion waited) before this call. The
/// acquire fence, when valid, is handed to `ASurfaceTransaction_setBuffer`
/// (the framework takes ownership). `frame.lease`, when supplied, becomes the
/// release context: with `ASurfaceTransaction_setBufferWithRelease` (API 36+)
/// the compositor reports when the buffer is reusable; on older devices the
/// callback is invoked immediately with fence `-1`.
///
/// Returns a bytes-touched hint (`width * height * 4`) for bookkeeping, `0`
/// when the layer is hidden and the buffer was dropped.
///
/// # Source of truth
///
/// This layer has no `IspIoBuffer` parameter, so it cannot reach into the
/// shared AHB sidecar (`IspIoBuffer.ahb`). `frame.binding.ptr` is the sole
/// source of truth for the buffer to present: the caller resolves it (for
/// example from `IspIoBuffer.ahb` via `AhbHandle::as_ptr()` on Android) and
/// passes it in here. When it is null the call explicitly fails with `"null
/// AHardwareBuffer"` rather than silently falling back to a stale or
/// sidecar-derived buffer.
///
/// # Safety
///
/// `frame.binding.ptr` must remain valid until SurfaceFlinger releases it,
/// and its fence fds must be valid (or `-1`). The acquire fence fd is owned by
/// the caller until the transaction is submitted. The release context is
/// registered with [`AhbLayer::pending`] here, so a hide/drop can complete it
/// if the compositor never does.
///
/// Ported from `anw/src/ahb_display.rs` (`AhbDisplay::present_ahb_raw`).
pub unsafe fn present(
    layer: &mut AhbLayer,
    frame: PresentFrame<'_>,
) -> Result<Presented, PresentError> {
    let PresentFrame { binding, lease } = frame;
    let ahb = binding.ptr;
    let acquisition_fd = binding.fences.acquire.fd;
    // The release's completion is registered before anything can fail: every
    // path below that does not hand it to the compositor invokes it with -1,
    // so the lease is always released exactly once.
    let release = lease.map(|lease| lease.into_release_context(layer.pending()));
    if layer.gate.hide_pending() {
        // A previous hide transaction failed: retry before touching the
        // buffer. Attaching a buffer while the layer is meant to be detached
        // would leave two producers on the window (audit defect #6).
        if let Err(e) = layer.hide() {
            log::debug!("ahb-present: hide retry failed: {e}");
        }
    }
    if !layer.gate.may_present() {
        // Another presenter owns the window and this layer is hidden (or its
        // hide was requested): dropping the buffer keeps the single-presenter
        // contract. The release callback still runs (fence -1, never reached
        // the compositor), so the caller's slot is not left busy.
        if let Some((context, callback)) = release {
            callback(context, -1);
        }
        return Ok(Presented::default());
    }
    if ahb.is_null() {
        if let Some((context, callback)) = release {
            // The buffer never reached the compositor: per the release
            // contract it is already released (fence -1).
            callback(context, -1);
        }
        return Err("null AHardwareBuffer".into());
    }

    let txn = (layer.loader.txn_create)();
    if txn.is_null() {
        if let Some((context, callback)) = release {
            callback(context, -1);
        }
        return Err("ASurfaceTransaction_create returned null".into());
    }

    // The acquire fence (when valid) is handed over with the buffer: the
    // framework takes ownership of the fd. With the API 36 entry point the
    // compositor reports the buffer as reusable through the callback
    // (possibly via a release fence the callback must drain); without it the
    // callback runs right away with fence -1. Pre-36 pacing (setOnComplete +
    // getPreviousReleaseFenceFd) is a recorded follow-up: it needs the
    // ASurfaceControl lifetime question answered on a device first.
    match (layer.loader.txn_set_buffer_with_release, release) {
        (Some(set_buffer_with_release), Some((context, callback))) => {
            // The caller registered this release's completion with
            // `AhbLayer::pending` when it built the context, so hide()/drop()
            // can complete it with fence -1 if the layer is detached before
            // the compositor fires it. A buffer never consumed on a hidden
            // layer never generates a release, so the caller's slot would
            // otherwise stay busy forever.
            set_buffer_with_release(txn, layer.control, ahb, acquisition_fd, context, callback);
        }
        (_, release) => {
            (layer.loader.txn_set_buffer)(txn, layer.control, ahb, acquisition_fd);
            // No per-buffer release hook on this device: report the buffer as
            // released right away (the pre-existing behavior).
            if let Some((context, callback)) = release {
                callback(context, -1);
            }
        }
    }

    // Optionally set a desired present time (VSYNC-aligned). Skipped here for
    // simplicity; SurfaceFlinger presents on the next VSYNC.

    (layer.loader.txn_apply)(txn);
    (layer.loader.txn_delete)(txn);

    let width = binding.width;
    let height = binding.height;
    layer.window_width = width;
    layer.window_height = height;
    // The binding's extent is the allocation geometry; fall back to the
    // content length when a producer left it unknown.
    let bytes = if width > 0 && height > 0 {
        (width as usize) * (height as usize) * 4
    } else {
        binding.len
    };
    Ok(Presented { bytes })
}

/// Check that this device exports every Path B entry point.
///
/// Called once at app startup. Returns a message naming every absent symbol
/// on failure, so a device without `ASurfaceControl` is distinguished from
/// one that lost a single entry point.
///
/// Ported from `anw/src/ahb_display.rs` (`probe`).
pub fn probe() -> Result<(), String> {
    let result = unsafe { SurfaceControlLoader::open().map(|_| ()) };
    AVAILABLE.store(result.is_ok(), Ordering::Release);
    result
}

/// Whether the last [`probe`] found a usable Path B presenter.
///
/// When this is false the AHB output has to fall back to the CPU blit path
/// (kept by the app layer).
pub fn available() -> bool {
    AVAILABLE.load(Ordering::Acquire)
}

static AVAILABLE: AtomicBool = AtomicBool::new(false);
