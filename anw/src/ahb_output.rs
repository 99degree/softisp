//! AHB-backed output slots for the two ISP workers.
//!
//! The display path used to pay a `buf_bytes.to_vec()` copy of the whole
//! display tensor (~33 MB at 4K) on every frame. A slot here is an
//! `AHardwareBuffer` that the presenter (or, on the direct path, MNN's Vulkan
//! backend) imports, so display pixels land straight in the buffer the
//! presenter reads. There is no device→host copy and no host allocation on the
//! visible path.
//!
//! The slot is allocated as an **image** AHB —
//! `AHARDWAREBUFFER_FORMAT_R8G8B8A8_UNORM` at the frame's real width/height —
//! not as a BLOB. A BLOB (`width = capacity, height = 1`) is not displayable:
//! handing one to SurfaceFlinger via `ASurfaceTransaction` makes it build an
//! ExternalTexture of (capacity*4, 1), which exceeds the 16384 render-target
//! limit and ANRs the app (see `docs/build/PRESENT_TRIALS.md` and
//! `docs/isp/20261220-ahb-display-image.md`). The image shape is what the
//! presenter imports as a `VkImage` texture on its own device, and what
//! SurfaceFlinger can display on the AHB-present fallback.
//!
//! The CPU read/write usage is kept: the engine's CPU-window decode fills the
//! slot through the CPU mapping (the surface data path writes through it).
//! `GPU_FRAMEBUFFER | GPU_SAMPLED_IMAGE` lets the presenter import the same
//! memory as an image. `GPU_DATA_BUFFER` is deliberately absent — the GPU
//! storage-buffer pack path needs it, and that path is gated off for image
//! slots (the worker logs the gate once).
//!
//! MNN's fork has no public API to allocate an AHB or export one from a
//! tensor: `TensorUtils::getSharedMem` lives in `source/core` (not `include/MNN`)
//! and `getDeviceInfo` returns a `VkBuffer`, not the AHB pointer. The caller
//! therefore owns allocation/locking and passes the buffer in via
//! `Tensor::setDevicePtr(..., MNN_MEMORY_AHARDWAREBUFFER)`.
//!
//! The optimization is **on by default**. Disable it without rebuilding via
//! `SOFTISP_OUTPUT_AHB=0` (also `off`, `false` or `no`), `SOFTISP_OUTPUT_AHB_OFF`,
//! or `/sdcard/download/softisp-output-ahb-off`. Per-frame slot diagnostics
//! still need a second switch (`SOFTISP_VERBOSE` / `/sdcard/download/softisp-verbose`);
//! the switch state itself is always written once at INFO.
//!
//! One slot is bound per worker and reused for every frame. Swapping AHBs
//! between frames would be silent corruption: MNN's Vulkan backend imports the
//! AHB in `onAcquire`, which runs only while the output tensor has no backing
//! memory. Each worker owns one slot sized for its frame for its session
//! lifetime; the other worker has its own, so the two engines never contend.

use std::ffi::c_int;
use std::ffi::c_void;
#[cfg(target_os = "android")]
use std::ffi::{c_char, CStr};
use std::ptr::null_mut;
use std::sync::atomic::{AtomicBool, AtomicI32, AtomicPtr, AtomicU64, Ordering};
use std::sync::{Arc, Condvar, Mutex, OnceLock};
use std::time::{Duration, Instant};

use cam_types::{AhbBinding, AhbFenceTokens};
use ndk_sys as sys;

#[cfg(target_os = "android")]
unsafe extern "C" {
    fn __system_property_get(name: *const c_char, value: *mut c_char) -> c_int;
}

#[cfg(target_os = "android")]
pub(crate) fn device_api_level() -> i32 {
    let mut value = [0u8; 8];
    let len = unsafe {
        __system_property_get(
            c"ro.build.version.sdk".as_ptr(),
            value.as_mut_ptr() as *mut c_char,
        )
    };
    if len <= 0 {
        return 0;
    }
    let value = unsafe { CStr::from_ptr(value.as_ptr() as *const c_char) };
    value
        .to_str()
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(0)
}

static ENABLED: AtomicBool = AtomicBool::new(true);
static VERBOSE: AtomicBool = AtomicBool::new(false);
static SWITCHES: OnceLock<()> = OnceLock::new();

/// First Android release with `AHardwareBuffer_*` in the NDK.
#[cfg(target_os = "android")]
const AHB_MIN_API: i32 = 26;

/// Whether the platform predates the AHB API.
#[cfg(target_os = "android")]
fn ahb_api_unavailable(api: i32) -> bool {
    api < AHB_MIN_API
}

fn env_disables_output_ahb(value: &str) -> bool {
    matches!(
        value.trim().to_ascii_lowercase().as_str(),
        "0" | "off" | "false" | "no"
    )
}

fn init_switches() {
    SWITCHES.get_or_init(|| {
        let disabled = crate::runtime_config::OUTPUT_AHB
            .value()
            .is_some_and(|value| env_disables_output_ahb(&value))
            || crate::runtime_config::OUTPUT_AHB_OFF.enabled();
        ENABLED.store(!disabled, Ordering::Relaxed);
        if crate::runtime_config::VERBOSE.enabled() {
            VERBOSE.store(true, Ordering::Relaxed);
        }
        #[cfg(target_os = "android")]
        {
            // AHardwareBuffer entered the NDK in API 26. The APK still
            // declares minSdk 24, so the default-on path must fail closed
            // instead of resolving a missing symbol at first frame.
            let api = device_api_level();
            if ahb_api_unavailable(api) && ENABLED.load(Ordering::Relaxed) {
                ENABLED.store(false, Ordering::Relaxed);
                log::error!(
                    "AHB output disabled: the AHardwareBuffer API is absent on device API {api} \
                     (needs >= {AHB_MIN_API}); output stays in host memory and the CPU blit presents"
                );
            }
        }
    });
}

/// Once the AHB-present surface path is unavailable, writing results into an
/// AHB buys nothing and leaves `Done.data` empty, which makes the CPU blit
/// show black. Workers re-check this every frame, so flipping it after the
/// window probe takes effect immediately.
static FORCE_HOST_OUTPUT: AtomicBool = AtomicBool::new(false);

pub(crate) fn force_host_output() {
    FORCE_HOST_OUTPUT.store(true, Ordering::SeqCst);
}

/// Whether the output AHB should be allocated from the CPU/system heap
/// (no GPU usage). Opt-in experiment: the `ahb_cpu_heap` runtime flag.
///
/// On an image slot this drops `GPU_FRAMEBUFFER | GPU_SAMPLED_IMAGE`, so the
/// allocation lands on the CPU heap and the presenter's texture import fails
/// cleanly: the surface path retires and the preview falls back to the CPU
/// blit / AHB present. (The original Turnip dma-buf motivation predates the
/// image shape; an image import over dma-buf is not wired up.)
fn cpu_heap_requested() -> bool {
    crate::runtime_config::AHB_CPU_HEAP.enabled()
}

pub(crate) fn output_ahb_enabled() -> bool {
    init_switches();
    !FORCE_HOST_OUTPUT.load(Ordering::SeqCst) && ENABLED.load(Ordering::Relaxed)
}

pub(crate) fn verbose_enabled() -> bool {
    init_switches();
    VERBOSE.load(Ordering::Relaxed)
}

/// Write the switch state once, before any worker starts.
pub(crate) fn log_switch_state() {
    init_switches();
    log::info!(
        "output AHB={} verbose={} ({} / {} / {})",
        if output_ahb_enabled() { "on" } else { "off" },
        if verbose_enabled() { "on" } else { "off" },
        crate::runtime_config::OUTPUT_AHB.env(),
        crate::runtime_config::OUTPUT_AHB_OFF.env(),
        crate::runtime_config::VERBOSE.env()
    );
}

/// Verbose-only diagnostic for slot binding and reuse.
pub(crate) fn slot_debug(message: impl std::fmt::Display) {
    if verbose_enabled() {
        log::debug!("ahb-output: {message}");
    }
}

/// One AHB allocation, shared by the slot, every view of it and the
/// presenter's import cache.
///
/// The handle and the CPU mapping are released exactly once, when the last
/// owner drops: a view that outlives its slot (the preview's last frame, a
/// queued present job, a cached `VkDeviceMemory` import) keeps the allocation
/// alive instead of pointing at freed memory.
pub(crate) struct AhbAllocation {
    ahb: *mut sys::AHardwareBuffer,
    map: AtomicPtr<u8>,
    /// Owner of the CPU mapping lock (`0` = unlocked). See [`MAP_OWNER_WORKER`]
    /// / [`MAP_OWNER_PREVIEW`].
    map_owner: AtomicU64,
    // Read by the test-only id().
    #[allow(dead_code)]
    id: u64,
}

// The handle and mapping are process-wide resources; access to the mapping is
// serialized by the slot lease and by the Vulkan/gralloc contracts.
unsafe impl Send for AhbAllocation {}
unsafe impl Sync for AhbAllocation {}

/// Source of unique non-zero ids for allocations and slot leases. `0` is the
/// "free"/"none" sentinel everywhere it is used.
static NEXT_ID: AtomicU64 = AtomicU64::new(1);

fn next_id() -> u64 {
    NEXT_ID.fetch_add(1, Ordering::Relaxed)
}

/// Owner tokens for the AHB CPU mapping lock. `0` = unlocked. The mapping is
/// locked/unlocked from both the inference worker and the preview (CPU blit)
/// with no other synchronisation, so each context is tagged: a context may
/// only unlock what it locked, which prevents the worker's relock from
/// silently releasing the preview's read window (audit defect #10).
pub(crate) const MAP_OWNER_FREE: u64 = 0;
pub(crate) const MAP_OWNER_WORKER: u64 = 1;
pub(crate) const MAP_OWNER_PREVIEW: u64 = 2;

impl AhbAllocation {
    /// Unique id: the presenter keys its import cache on it, so a recycled
    /// AHB address can never hit an import of a different allocation.
    // Test-only: the ahb_output tests assert distinct slot identities.
    #[allow(dead_code)]
    pub(crate) fn id(&self) -> u64 {
        self.id
    }

    pub(crate) fn ahb(&self) -> *mut sys::AHardwareBuffer {
        self.ahb
    }

    fn map(&self) -> &AtomicPtr<u8> {
        &self.map
    }

    fn map_owner(&self) -> &AtomicU64 {
        &self.map_owner
    }

    #[cfg(test)]
    fn detached() -> Arc<Self> {
        Arc::new(Self {
            ahb: null_mut(),
            map: AtomicPtr::new(null_mut()),
            map_owner: AtomicU64::new(MAP_OWNER_FREE),
            id: next_id(),
        })
    }
}

impl Drop for AhbAllocation {
    fn drop(&mut self) {
        if !self.map.load(Ordering::Acquire).is_null() && !self.ahb.is_null() {
            unsafe { sys::AHardwareBuffer_unlock(self.ahb, null_mut()) };
            self.map.store(null_mut(), Ordering::Release);
        }
        if !self.ahb.is_null() {
            unsafe { sys::AHardwareBuffer_release(self.ahb) };
            self.ahb = null_mut();
        }
    }
}

/// A shareable view of one worker's AHB mapping.
///
/// The worker marks the slot busy before inference; the presenter releases it
/// after the blit. A worker starting its next frame waits for its own slot to
/// come free — never for the other engine — so the GPU cannot overwrite pixels
/// the surface is still reading. The view holds the allocation and the lease
/// they were created from, so it keeps both alive when the slot itself is
/// dropped.
#[derive(Clone)]
pub(crate) struct AhbView {
    allocation: Arc<AhbAllocation>,
    len: usize,
    width: u32,
    height: u32,
    /// Row stride of the mapping in bytes (`0` = unknown, rows are tight).
    row_stride: u32,
    lease: Arc<SlotLease>,
}

impl AhbView {
    fn new(slot: &AhbOutputSlot) -> Self {
        Self {
            allocation: Arc::clone(&slot.allocation),
            len: slot.display_bytes(),
            width: slot.width,
            height: slot.height,
            row_stride: slot.row_stride,
            lease: Arc::clone(&slot.lease),
        }
    }

    #[cfg(test)]
    fn detached(allocation: Arc<AhbAllocation>) -> Self {
        Self {
            allocation,
            len: 0,
            width: 0,
            height: 0,
            row_stride: 0,
            lease: Arc::new(SlotLease::new()),
        }
    }

    /// Bytes the presenter is allowed to read: one BGRA pixel per output pixel.
    ///
    /// This is the tightly packed content extent (`width * height * 4`); the
    /// mapping's rows may be longer (gralloc padding), so a consumer that
    /// walks rows by index must use [`Self::pixels`] instead.
    pub(crate) fn bytes(&self) -> &[u8] {
        let ptr = self.allocation.map().load(Ordering::Acquire);
        if ptr.is_null() {
            return &[];
        }
        unsafe { std::slice::from_raw_parts(ptr, self.len) }
    }

    /// Row stride of the mapping in bytes: gralloc pads rows, so a row starts
    /// here rather than at `width * 4`. `width * 4` when the platform reports
    /// no stride.
    pub(crate) fn row_stride(&self) -> usize {
        effective_row_stride(self.row_stride, self.width)
    }

    /// The mapped pixels plus the row stride, covering every row.
    ///
    /// Unlike [`Self::bytes`], the slice spans the whole padded allocation
    /// (`row_stride * height`), so row `y` is valid at `y * stride` for every
    /// row. Empty when the mapping is closed.
    pub(crate) fn pixels(&self) -> (&[u8], usize) {
        let stride = self.row_stride();
        let ptr = self.allocation.map().load(Ordering::Acquire);
        if ptr.is_null() {
            return (&[], stride);
        }
        let span = stride.saturating_mul(self.height as usize).max(self.len);
        (unsafe { std::slice::from_raw_parts(ptr, span) }, stride)
    }

    /// Open a CPU read window when the AHB is presented by CPU blit. The
    /// mapping is stable, but re-locking after the GPU fence makes the shader's
    /// writes visible. Only the CPU-blit fallback calls this; the AHB-present
    /// path must never wait on the fence.
    ///
    /// `owner` identifies the context locking the mapping so a different
    /// context cannot unlock it later (see [`MAP_OWNER_PREVIEW`]).
    pub(crate) fn begin_cpu_read(&self, owner: u64) -> Result<(), String> {
        relock_cpu_window(
            self.allocation.ahb(),
            self.allocation.map(),
            self.allocation.map_owner(),
            sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_CPU_READ_OFTEN.0,
            owner,
        )
    }

    /// Close the CPU window before the AHB is presented by Path B.
    ///
    /// CPU writes to a locked AHB are not guaranteed visible to the
    /// compositor until `AHardwareBuffer_unlock`, so Path B could otherwise
    /// show a black or stale buffer. A GPU-written AHB is already unlocked
    /// (the map is null) and this is a no-op.
    ///
    /// `owner` must be the context that locked the mapping (see
    /// [`MAP_OWNER_WORKER`]); a different context is refused (audit defect
    /// #10).
    pub(crate) fn end_cpu_write(&self, owner: u64) -> Result<(), String> {
        if self.allocation.map().load(Ordering::Acquire).is_null() {
            return Ok(());
        }
        unlock_map(
            self.allocation.ahb(),
            self.allocation.map(),
            self.allocation.map_owner(),
            owner,
        )
    }

    /// Close a read window opened with [`Self::begin_cpu_read`].
    ///
    /// The read-side counterpart of [`Self::end_cpu_write`]: only the context
    /// that locked the mapping may unlock it, so a reader never releases
    /// another context's window (audit defect #10).
    pub(crate) fn end_cpu_read(&self, owner: u64) -> Result<(), String> {
        self.end_cpu_write(owner)
    }

    /// Raw `AHardwareBuffer*` backing this view, for `ASurfaceTransaction_setBuffer`
    /// (Path B presentation — no CPU blit).
    pub(crate) fn ahb_ptr(&self) -> *mut std::ffi::c_void {
        self.allocation.ahb() as *mut std::ffi::c_void
    }

    pub(crate) fn is_busy(&self) -> bool {
        !self.lease.is_free()
    }

    /// Release context for [`cam_engine_common::present::ReleaseCb`].
    ///
    /// The compositor invokes the callback when it releases the presented
    /// buffer, possibly with a fence fd that signals only when the release
    /// completes. The callback clears the lease only while `lease` is still the
    /// slot's owner; the fence is drained in `wait_free` before the buffer is
    /// written again.
    pub(crate) fn release_context(
        &self,
        lease: AhbLease,
        pending: Arc<cam_engine_common::present::PendingRelease>,
    ) -> (*mut std::ffi::c_void, cam_engine_common::present::ReleaseCb) {
        // The compositor may hold the buffer after the preview stopped
        // tracking it, so the callback context keeps the allocation alive
        // until the release callback actually runs. `pending` lets the
        // completion be drained by the layer if the compositor never fires it.
        lease.into_release_context(Arc::clone(&self.allocation), pending)
    }
}

/// Owner-tokened lease on one output slot.
///
/// `owner` is `0` while the slot is free, otherwise the token of the single
/// component allowed to clear it: the worker that marked it busy, the surface
/// presenter it handed it to, or the compositor's release callback. A stale
/// holder can therefore never clear a newer owner's lease.
///
/// `dropped` records that the owning `AhbOutputSlot` has been released while
/// a compositor release callback may still run. The callback then closes its
/// release fence itself instead of storing it for a drain that will never
/// happen (audit defect #9).
struct SlotLease {
    owner: AtomicU64,
    handoff: (Mutex<()>, Condvar),
    fence: AtomicI32,
    dropped: AtomicBool,
}

impl SlotLease {
    fn new() -> Self {
        Self {
            owner: AtomicU64::new(0),
            handoff: (Mutex::new(()), Condvar::new()),
            fence: AtomicI32::new(-1),
            dropped: AtomicBool::new(false),
        }
    }

    fn acquire(self: &Arc<Self>) -> Option<AhbLease> {
        let token = next_id();
        self.owner
            .compare_exchange(0, token, Ordering::AcqRel, Ordering::Acquire)
            .ok()
            .map(|_| AhbLease {
                lease: Arc::clone(self),
                token: Some(token),
            })
    }

    /// Clear the lease only while `token` is still its owner.
    fn clear(&self, token: u64) -> bool {
        if self
            .owner
            .compare_exchange(token, 0, Ordering::AcqRel, Ordering::Acquire)
            .is_err()
        {
            return false;
        }
        self.handoff.1.notify_all();
        true
    }

    fn is_free(&self) -> bool {
        self.owner.load(Ordering::Acquire) == 0
    }

    /// Wait (bounded) until the slot is free, then drain any pending release
    /// fence. Returns `false` on timeout without draining.
    fn wait_timeout(&self, timeout: Duration, generation: u64) -> bool {
        let deadline = Instant::now() + timeout;
        let (lock, cv) = &self.handoff;
        let mut guard = lock.lock().unwrap();
        while !self.is_free() {
            let now = Instant::now();
            if now >= deadline {
                return false;
            }
            let (next, _) = cv.wait_timeout(guard, deadline - now).unwrap();
            guard = next;
        }
        let fd = self.fence.swap(-1, Ordering::Acquire);
        drop(guard);
        if fd >= 0 {
            drain_release_fence(fd, generation);
        }
        true
    }

    /// Force-release the slot after the presenter wedged: clear the lease
    /// regardless of the owner token and close any pending release fence so
    /// it cannot leak. Only [`AhbOutputSlot::wait_free`]'s deadline path calls
    /// this; the presenter (owner of a pending fence) will not drain it again.
    fn retire(&self) -> bool {
        let (lock, cv) = &self.handoff;
        let _guard = lock.lock().unwrap();
        let mut retired = false;
        let was = self.owner.swap(0, Ordering::AcqRel);
        if was != 0 {
            retired = true;
            cv.notify_all();
        }
        let fd = self.fence.swap(-1, Ordering::AcqRel);
        if fd >= 0 {
            unsafe { libc::close(fd) };
        }
        retired
    }
}

/// One held slot lease.
///
/// Dropping it releases the slot, but only while this lease is still the
/// owner: a lease superseded by a newer frame turns into a logged no-op
/// instead of clearing the new owner's busy state. The `Drop` is what keeps
/// every error path from leaking a busy slot.
pub(crate) struct AhbLease {
    lease: Arc<SlotLease>,
    token: Option<u64>,
}

impl AhbLease {
    fn clear(&mut self) {
        if let Some(token) = self.token.take() {
            if !self.lease.clear(token) {
                slot_debug(format!(
                    "lease {token} released after a newer owner took the slot"
                ));
            }
        }
    }

    pub(crate) fn release(mut self) {
        self.clear();
    }

    /// Whether this lease still owns the slot. A released (or superseded)
    /// lease must not be published as a presentable AHB.
    pub(crate) fn is_current(&self) -> bool {
        self.token
            .is_some_and(|token| self.lease.owner.load(Ordering::Acquire) == token)
    }

    /// Move the lease into the compositor's buffer-release callback.
    ///
    /// Builds the refcounted release state, registers its completion with the
    /// layer's `pending` list (so a hide/drop can finish it when the
    /// compositor never fires), and returns the raw context plus the
    /// trampoline. Two strong references exist from here on: one owned by the
    /// list, one encoded in the returned context pointer.
    pub(crate) fn into_release_context(
        mut self,
        allocation: Arc<AhbAllocation>,
        pending: Arc<cam_engine_common::present::PendingRelease>,
    ) -> (*mut std::ffi::c_void, cam_engine_common::present::ReleaseCb) {
        let token = self
            .token
            .take()
            .expect("release context needs an owned lease");
        let release = Arc::new(BufferRelease {
            completed: AtomicBool::new(false),
            pending: Arc::clone(&pending),
            lease: Arc::clone(&self.lease),
            token,
            // Kept until the callback runs: the compositor is still reading
            // the AHB after the preview may have dropped its view.
            _allocation: allocation,
        });
        // The compositor's reference: consumed by `buffer_released`.
        let context = Arc::into_raw(Arc::clone(&release)) as *mut BufferRelease;
        let context = context.cast::<std::ffi::c_void>();
        // The list's reference: dropped when the entry is drained or
        // unregistered. Both sides CAS `completed`, so exactly one does the
        // release work whichever runs first.
        pending.register(context, Box::new(move |fence| release.complete(fence)));
        (context, buffer_released)
    }
}

impl Drop for AhbLease {
    fn drop(&mut self) {
        self.clear();
    }
}

/// A presentable AHB view together with the lease that keeps its slot busy.
///
/// One value, so a view can never travel to the presenter without the lease
/// that proves the allocation is still owned (and a released slot can never be
/// published as a presentable frame).
pub(crate) struct AhbFrame {
    pub(crate) view: AhbView,
    pub(crate) lease: AhbLease,
}

/// Release state shared by the compositor's callback and the layer's pending
/// list.
///
/// Refcounted (`Arc`): the callback owns one strong reference (encoded in the
/// raw context pointer handed to `setBufferWithRelease`) and the pending list
/// owns another. Whichever side completes first, the other can still run
/// safely because its own reference keeps this struct alive; `completed` CASes
/// exactly one winner. This is what makes the free-before-check window
/// impossible: the trampoline never dereferences memory that another thread
/// may have freed.
struct BufferRelease {
    /// Set by the first completer. The winner owns the release work and the
    /// fence fd it was handed; a loser still closes its own fd.
    completed: AtomicBool,
    /// The layer's pending-release list, kept alive after the layer is gone
    /// so a late compositor callback never touches a freed list.
    pending: Arc<cam_engine_common::present::PendingRelease>,
    lease: Arc<SlotLease>,
    token: u64,
    /// Outlives the preview's view: the compositor may still be reading the
    /// AHB when the next frame replaces the last presented one.
    _allocation: Arc<AhbAllocation>,
}

impl BufferRelease {
    /// Complete the release exactly once.
    ///
    /// The winner (compositor callback or the layer's `complete_all`) does the
    /// lease work and owns its fence fd. A loser touches nothing shared: it
    /// only closes the fd it was handed (the NDK makes the recipient
    /// responsible for closing it), so no fd leaks and no fd is closed twice.
    fn complete(&self, release_fence_fd: c_int) {
        if self.completed.swap(true, Ordering::AcqRel) {
            if release_fence_fd >= 0 {
                unsafe { libc::close(release_fence_fd) };
            }
            slot_debug(format!(
                "late buffer release (fence fd={release_fence_fd}) after completion; fd closed"
            ));
            return;
        }
        let (lock, cv) = &self.lease.handoff;
        let _guard = lock.lock().unwrap();
        if self.lease.dropped.load(Ordering::Acquire) {
            // The slot that owns this lease was already dropped: nothing will
            // ever drain a fence stored here, so softisp closes the fd itself
            // (the NDK makes the recipient responsible for closing it).
            // Clearing the lease still wakes any waiter.
            if release_fence_fd >= 0 {
                unsafe { libc::close(release_fence_fd) };
            }
            self.lease.clear(self.token);
            slot_debug(format!(
                "buffer released after slot drop, fence fd={release_fence_fd} closed"
            ));
            cv.notify_all();
            return;
        }
        let pending = self.lease.fence.swap(release_fence_fd, Ordering::AcqRel);
        if pending != -1 {
            // Two releases in flight without an intervening drain: a protocol
            // violation (the worker reuses a slot it never freed). The stale
            // fd is closed here rather than leaked; the wait for it is lost,
            // so this one frame may tear. Never expected on a correctly paced
            // pipeline.
            log::warn!(
                "ahb-output: buffer release overwrote a pending fence ({pending} -> \
                 {release_fence_fd}); closing the undrained fd"
            );
            unsafe { libc::close(pending) };
        }
        slot_debug(format!("buffer released, fence_fd={release_fence_fd}"));
        if !self.lease.clear(self.token) {
            slot_debug(format!(
                "release callback for lease {} ran after a newer owner took the slot",
                self.token
            ));
        }
        cv.notify_all();
    }
}

/// Runs on any thread the compositor releases the buffer from.
///
/// The release fence (when `>= 0`) means the buffer is *not yet* released:
/// it is stored under the handoff lock — ordering it before the busy clear
/// the worker waits on — and drained (bounded wait + close) by the worker
/// in [`AhbOutputSlot::wait_free`] before the next GPU write. Waiting here
/// instead would block a framework-controlled callback thread per frame.
///
/// The call consumes the strong reference encoded in `context`; the pending
/// list holds another, so the release state stays alive for the whole call
/// even if `complete_all` ran concurrently.
extern "C" fn buffer_released(context: *mut std::ffi::c_void, release_fence_fd: c_int) {
    let release = unsafe { Arc::from_raw(context.cast::<BufferRelease>().cast_const()) };
    release.complete(release_fence_fd);
    // Drop the pending list's reference (if the list still holds it): a
    // completed release is never run by `complete_all` afterwards.
    release.pending.unregister(context);
}

/// One CPU-mapped AHB bound to a worker's output tensor.
///
/// The buffer is allocated once as an `R8G8B8A8_UNORM` image at the frame's
/// real geometry and never swapped: MNN imports it in `onAcquire` at session
/// resize, and the presenter caches its image import. It stays mapped for its
/// whole lifetime so the pointer handed to MNN and to the presenter is stable.
pub(crate) struct AhbOutputSlot {
    /// The AHB handle and mapping, shared with every view and presenter
    /// import; released once, by [`AhbAllocation::drop`].
    allocation: Arc<AhbAllocation>,
    capacity: usize,
    width: u32,
    height: u32,
    /// Row stride of the mapping in bytes (from `AHardwareBuffer_describe`).
    row_stride: u32,
    generation: u64,
    /// Owner-tokened busy handoff and the pending compositor release fence
    /// (`-1` when none), shared with views and release callbacks.
    lease: Arc<SlotLease>,
}

impl std::fmt::Debug for AhbOutputSlot {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("AhbOutputSlot")
            .field("width", &self.width)
            .field("height", &self.height)
            .field("capacity", &self.capacity)
            .field("generation", &self.generation)
            .finish_non_exhaustive()
    }
}

/// Lock the mapping for `owner`, taking it over from any previous owner.
///
/// A relock is an explicit handoff: it force-unlocks a mapping held by another
/// context, so callers must only use it when they intend to become the owner
/// (the worker before inference, the preview before a CPU blit).
fn relock_cpu_window(
    ahb: *mut sys::AHardwareBuffer,
    map: &AtomicPtr<u8>,
    map_owner: &AtomicU64,
    usage: u64,
    owner: u64,
) -> Result<(), String> {
    if !map.load(Ordering::Acquire).is_null() {
        let rc = unsafe { sys::AHardwareBuffer_unlock(ahb, null_mut()) };
        if rc != 0 {
            return Err(format!("AHardwareBuffer_unlock(output) failed: rc={rc}"));
        }
        map.store(null_mut(), Ordering::Release);
        map_owner.store(MAP_OWNER_FREE, Ordering::Release);
    }
    let mut ptr = null_mut();
    let rc = unsafe { sys::AHardwareBuffer_lock(ahb, usage, -1, null_mut(), &mut ptr) };
    if rc != 0 || ptr.is_null() {
        return Err(format!("AHardwareBuffer_lock(output) failed: rc={rc}"));
    }
    map.store(ptr as *mut u8, Ordering::Release);
    map_owner.store(owner, Ordering::Release);
    Ok(())
}

/// Unlock the mapping, but only if `owner` is the context that locked it.
///
/// A context must never release another context's window: the worker's
/// `begin_gpu_window`/`end_cpu_write` must not unlock the preview's read
/// window, and vice versa (audit defect #10). Returns `Ok` when already
/// unlocked.
fn unlock_map(
    ahb: *mut sys::AHardwareBuffer,
    map: &AtomicPtr<u8>,
    map_owner: &AtomicU64,
    owner: u64,
) -> Result<(), String> {
    if map.load(Ordering::Acquire).is_null() {
        return Ok(());
    }
    if map_owner.load(Ordering::Acquire) != owner {
        return Err(format!(
            "AHB mapping is owned by another context; refusing to unlock for {owner}"
        ));
    }
    let rc = unsafe { sys::AHardwareBuffer_unlock(ahb, null_mut()) };
    if rc != 0 {
        return Err(format!("AHardwareBuffer_unlock(output) failed: rc={rc}"));
    }
    map.store(null_mut(), Ordering::Release);
    map_owner.store(MAP_OWNER_FREE, Ordering::Release);
    Ok(())
}

/// Bytes an `R8G8B8A8_UNORM` image AHB holds: one byte quad per pixel at the
/// frame's real geometry. No BLOB-era tensor slack — the presenter imports a
/// `VkImage` of exactly this extent.
fn image_capacity_bytes(width: u32, height: u32) -> usize {
    (width as usize)
        .saturating_mul(height as usize)
        .saturating_mul(4)
}

/// Row stride (bytes) the CPU mapping actually uses.
///
/// Gralloc pads image rows, and the descriptor stride is the only authority on
/// where a row starts. When the platform reports no stride (`0`), rows are
/// assumed tightly packed at `width * 4`.
fn effective_row_stride(row_stride: u32, width: u32) -> usize {
    if row_stride == 0 {
        width as usize * 4
    } else {
        row_stride as usize
    }
}

impl AhbOutputSlot {
    /// Allocate and map one display slot: an `R8G8B8A8_UNORM` image AHB at the
    /// frame's real width/height (one byte quad per pixel). MNN fits VkBuffers
    /// to the tensor and re-acquires them on resize; an AHB cannot be
    /// reallocated in place, so the binding is never swapped. The image shape
    /// is what makes the AHB displayable (SurfaceFlinger) and importable as a
    /// `VkImage` texture (the presenter); see the module docs.
    pub(crate) fn new(width: u32, height: u32, generation: u64) -> Result<Self, String> {
        Self::allocate(width, height, generation)
    }

    fn allocate(width: u32, height: u32, generation: u64) -> Result<Self, String> {
        let capacity = image_capacity_bytes(width, height);
        if capacity == 0 || capacity > u32::MAX as usize {
            return Err(format!("invalid AHB output capacity {capacity}"));
        }

        let mut desc: sys::AHardwareBuffer_Desc = unsafe { std::mem::zeroed() };
        desc.layers = 1;
        desc.format = sys::AHardwareBuffer_Format::AHARDWAREBUFFER_FORMAT_R8G8B8A8_UNORM.0;
        desc.width = width;
        desc.height = height;
        // CPU read/write keeps the engine's CPU-window decode working (the
        // surface data path writes through the mapping). GPU_FRAMEBUFFER lets
        // the direct/MNN path import the AHB for GPU writes; GPU_SAMPLED_IMAGE
        // lets the presenter import it as a sampled texture on its own device.
        // GPU_DATA_BUFFER is deliberately absent: the storage-buffer pack path
        // needs it and is gated off for image slots (see worker.rs).
        let mut usage = sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_CPU_READ_OFTEN.0
            | sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_CPU_WRITE_OFTEN.0;
        if !cpu_heap_requested() {
            usage |= sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_GPU_FRAMEBUFFER.0
                | sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_GPU_SAMPLED_IMAGE.0;
        }
        desc.usage = usage;

        let mut ahb: *mut sys::AHardwareBuffer = null_mut();
        let rc = unsafe { sys::AHardwareBuffer_allocate(&desc, &mut ahb) };
        if rc != 0 || ahb.is_null() {
            return Err(format!(
                "AHardwareBuffer_allocate({capacity}B) failed: rc={rc}"
            ));
        }

        let mut map: *mut c_void = null_mut();
        let rc = unsafe {
            sys::AHardwareBuffer_lock(
                ahb,
                sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_CPU_READ_OFTEN.0
                    | sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_CPU_WRITE_OFTEN.0,
                -1,
                null_mut(),
                &mut map,
            )
        };
        if rc != 0 || map.is_null() {
            unsafe { sys::AHardwareBuffer_release(ahb) };
            return Err(format!("AHardwareBuffer_lock failed: rc={rc}"));
        }

        // Gralloc pads image rows: the descriptor stride (pixels) is the only
        // source of truth for where each row starts in the mapping. Consumers
        // writing rows tightly packed shear the picture when it is padded.
        let mut info: sys::AHardwareBuffer_Desc = unsafe { std::mem::zeroed() };
        unsafe { sys::AHardwareBuffer_describe(ahb, &mut info) };
        let row_stride = info.stride.saturating_mul(4);

        slot_debug(format!(
            "allocated {width}x{height} R8G8B8A8 image slot generation={generation} capacity={capacity}B stride={row_stride}B"
        ));
        // A padded allocation is normal (gralloc row-aligns), but it is the
        // reason an image narrower than the AHB is legal while a wider one is
        // not: say it once so a future extent mismatch is diagnosable.
        if row_stride != 0 && row_stride as usize != width as usize * 4 {
            log::info!(
                "output AHB {width}x{height} rows padded to {row_stride}B by gralloc (content {}B/row)",
                width as usize * 4
            );
        }
        Ok(Self {
            allocation: Arc::new(AhbAllocation {
                ahb,
                map: AtomicPtr::new(map as *mut u8),
                map_owner: AtomicU64::new(MAP_OWNER_FREE),
                id: next_id(),
            }),
            capacity,
            width,
            height,
            row_stride,
            generation,
            lease: Arc::new(SlotLease::new()),
        })
    }

    /// Whether this slot is an `R8G8B8A8` image AHB — always true for the
    /// display slot now. The GPU storage-buffer pack path
    /// (`crate::wgpu_ahb::import_ahb_buffer`) needs a data-buffer/BLOB AHB
    /// with `GPU_DATA_BUFFER` usage, which the display allocation no longer
    /// carries; the worker gates that path on this flag and keeps the CPU
    /// output window.
    pub(crate) fn is_image(&self) -> bool {
        true
    }

    fn display_bytes(&self) -> usize {
        (self.width as usize)
            .saturating_mul(self.height as usize)
            .saturating_mul(4)
            .min(self.capacity)
    }

    /// The AHB for `setDevicePtr` and the mapping for `ProcessParams::output_buffer`.
    pub(crate) fn buffers(&self) -> (AhbBinding, (*mut u8, usize)) {
        let binding = AhbBinding::new(
            self.allocation.ahb() as *mut c_void,
            self.capacity,
            AhbFenceTokens::new(-1, -1, self.generation),
        )
        .with_row_stride(self.row_stride)
        .with_extent(self.width, self.height);
        (
            binding,
            (
                self.allocation.map().load(Ordering::Acquire),
                self.window_bytes(),
            ),
        )
    }

    /// Bytes the CPU window may touch: the strided span when gralloc padded
    /// the rows (`row_stride * height`), else the tight extent.
    fn window_bytes(&self) -> usize {
        let strided = (self.row_stride as usize).saturating_mul(self.height as usize);
        strided.max(self.display_bytes())
    }

    /// Close the CPU window before a direct Vulkan dispatch.
    ///
    /// The direct engine imports the AHB as `VkDeviceMemory` and writes from
    /// the GPU. Keeping a CPU mapping open across that write violates the
    /// zero-copy contract, so the slot is unmapped here and reopened by the
    /// presenter after the fence wait.
    ///
    /// `owner` must be the worker that locked the mapping (see
    /// [`MAP_OWNER_WORKER`]); a different context is refused (audit defect
    /// #10).
    pub(crate) fn begin_gpu_window(&self, owner: u64) -> Result<(), String> {
        let map_owner = self.allocation.map_owner();
        // A freshly allocated slot is CPU-mapped but untagged (`MAP_OWNER_FREE`).
        // That initial mapping is the worker's own, so tag it before the
        // ownership-checked unlock; a window held by another context (e.g. the
        // preview's read) is still refused.
        if !self.allocation.map().load(Ordering::Acquire).is_null()
            && map_owner.load(Ordering::Acquire) == MAP_OWNER_FREE
        {
            map_owner.store(owner, Ordering::Release);
        }
        unlock_map(
            self.allocation.ahb(),
            self.allocation.map(),
            map_owner,
            owner,
        )
    }

    /// Restore a CPU window for the worker before the next inference. The
    /// presenter leaves the slot mapped for reads; re-locking here invalidates
    /// stale mappings before MNN can write into the same AHB again.
    ///
    /// `owner` is the worker taking over the mapping (see
    /// [`MAP_OWNER_WORKER`]); relocking force-releases a previous owner.
    pub(crate) fn begin_worker_window(&self, owner: u64) -> Result<(), String> {
        relock_cpu_window(
            self.allocation.ahb(),
            self.allocation.map(),
            self.allocation.map_owner(),
            sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_CPU_READ_OFTEN.0
                | sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_CPU_WRITE_OFTEN.0,
            owner,
        )
    }

    pub(crate) fn view(&self) -> AhbView {
        AhbView::new(self)
    }

    pub(crate) fn width(&self) -> u32 {
        self.width
    }

    pub(crate) fn height(&self) -> u32 {
        self.height
    }

    /// Whether a presenter still owns this slot.
    pub(crate) fn is_busy(&self) -> bool {
        !self.lease.is_free()
    }

    /// Take the slot lease for one frame. Only called after [`Self::wait_free`]
    /// proved the slot free; a second owner is a pipeline bug, not a race the
    /// caller could recover from.
    pub(crate) fn mark_busy(&self) -> AhbLease {
        self.lease.acquire().expect("output AHB slot leased twice")
    }

    /// Block until the presenter has released this worker's slot.
    ///
    /// The waiter sleeps on a condition variable instead of burning CPU: a
    /// worker can outrun the presenter, and that backpressure is normal. The
    /// lease still prevents the GPU from overwriting pixels in flight.
    ///
    /// Clearing the lease alone is not enough on the Path B handoff: the
    /// compositor's release callback may carry a fence that signals only when
    /// the buffer has actually been released. The fence fd is drained here —
    /// bounded wait, then close — so the caller's `mark_busy` and the next
    /// GPU write happen strictly after the buffer is reusable.
    ///
    /// `stop` is the pipeline cancellation flag. When it is set the wait is
    /// aborted immediately (the worker is exiting, e.g. `cancel()`/`TerminateWindow`)
    /// so the join cannot hang on a lost callback. If the presenter never
    /// releases the slot before [`WAIT_FREE_DEADLINE`], the slot is retired
    /// (force-released, the pending fence closed and the in-flight frame
    /// dropped) and this returns; the worker is never wedged forever.
    pub(crate) fn wait_free(&self, stop: &AtomicBool) {
        self.wait_free_until(stop, WAIT_FREE_DEADLINE);
    }

    /// [`Self::wait_free`] with an explicit deadline.
    ///
    /// Split out so the deadline/retire path is hermetically testable without
    /// waiting the production timeout.
    fn wait_free_until(&self, stop: &AtomicBool, deadline: Duration) {
        let start = Instant::now();
        loop {
            if stop.load(Ordering::Acquire) {
                return; // cancellation: abort the wait, do not retire
            }
            let remaining = deadline.saturating_sub(start.elapsed());
            if remaining.is_zero() {
                self.retire_wedged_lease(deadline);
                return;
            }
            if self.wait_free_timeout(remaining.min(WAIT_FREE_POLL)) {
                return; // the slot came free
            }
        }
    }

    /// Reclaim a slot whose presenter never released it before the deadline.
    ///
    /// The presenter is wedged (a lost release callback or a stall below the
    /// compositor), so the frame it was working on is retired: the lease is
    /// force-cleared and any pending release fence is closed instead of
    /// leaking. Logged once so a recurring wedge stays visible. A healthy
    /// pipeline renews the slot every frame and never gets here.
    fn retire_wedged_lease(&self, deadline: Duration) {
        if self.lease.retire() {
            static LOGGED: OnceLock<()> = OnceLock::new();
            if LOGGED.set(()).is_ok() {
                log::warn!(
                    "ahb-output: wait_free deadline ({deadline:?}) exceeded for \
                     generation {} slot — the presenter never released it; \
                     slot retired and the in-flight frame is dropped",
                    self.generation
                );
            }
        }
    }

    /// Bounded [`Self::wait_free`]: returns `false` when the presenter still
    /// owns the slot after `timeout`.
    ///
    /// The surface path shares its staging AHB with a presenter that may be
    /// wedged below wgpu, so it must be able to walk away instead of blocking
    /// the worker. A pending compositor release fence is drained only once the
    /// slot really came free; a timeout leaves it for the eventual unbounded
    /// wait.
    pub(crate) fn wait_free_timeout(&self, timeout: Duration) -> bool {
        self.lease.wait_timeout(timeout, self.generation)
    }

    /// Whether the slot can be leased right now, optionally waiting first.
    ///
    /// The answer is the slot's real state, never "the wait returned": a
    /// blocking [`Self::wait_free`] also returns when the wait was cancelled
    /// (`stop`, worker exiting) or when its deadline retired a wedged lease.
    /// A caller that treats the return as permission to `mark_busy` would
    /// panic on a slot the presenter still owns; this only reports `true`
    /// when the lease is free afterwards.
    pub(crate) fn wait_ready(&self, stop: &AtomicBool, block: bool) -> bool {
        if self.wait_free_timeout(Duration::from_millis(0)) {
            return true;
        }
        if !block {
            return false;
        }
        self.wait_free(stop);
        self.wait_free_timeout(Duration::from_millis(0))
    }
}

/// Longest `wait_free` waits for a wedged presenter before reclaiming the
/// slot. The deadline only fires when a compositor release callback or the
/// presenter's `lease.release()` never runs: normal operation renews the slot
/// every frame, so a healthy pipeline never gets here.
const WAIT_FREE_DEADLINE: Duration = Duration::from_secs(10);

/// Longest one wait round sleeps before re-checking the stop flag and the
/// deadline. Bounds how late a cancellation is noticed, not how long the wait
/// may take in total.
const WAIT_FREE_POLL: Duration = Duration::from_millis(500);

/// Longest the worker waits on a compositor release fence before reusing the
/// slot anyway. Generous against a VSYNC-paced compositor; on timeout the
/// frame may tear, which is logged instead of stalling the pipeline forever.
const RELEASE_FENCE_TIMEOUT_MS: i64 = 250;

/// Wait (bounded) for a compositor release fence to signal, then close it.
///
/// The fd is owned by softisp from the moment the release callback hands it
/// over (NDK contract: "the recipient takes ownership ... and is responsible
/// for closing it"), so every drain path ends in `close`. A poll error is
/// treated like a signal: the fd must still be closed, and a failed wait is
/// already the degraded case the timeout logs.
fn drain_release_fence(fd: c_int, generation: u64) {
    let mut pfd = libc::pollfd {
        fd,
        events: libc::POLLIN,
        revents: 0,
    };
    let rc = unsafe { libc::poll(&mut pfd, 1, RELEASE_FENCE_TIMEOUT_MS as i32) };
    if rc == 0 {
        log::warn!(
            "ahb-output: release fence {fd} (generation {generation}) not signaled within \
             {RELEASE_FENCE_TIMEOUT_MS}ms; reusing the slot early"
        );
    } else if rc < 0 {
        slot_debug(format!(
            "poll(release fence {fd}) failed; closing without wait"
        ));
    }
    let closed = unsafe { libc::close(fd) };
    if closed != 0 {
        log::warn!("ahb-output: close(release fence {fd}) failed");
    }
    slot_debug(format!(
        "drained release fence {fd} (generation {generation})"
    ));
}

impl Drop for AhbOutputSlot {
    fn drop(&mut self) {
        // A compositor release callback may still run after this slot is
        // gone. Tell it up front: it then closes its release fence itself
        // instead of storing it for a drain that will never happen (audit
        // defect #9).
        self.lease.dropped.store(true, Ordering::Release);
        // A fence can still be pending if the slot is torn down between a
        // Path B present and the next `wait_free` (engine switch, stop).
        // Close it: the callback that owns it is gone with the slot.
        let fd = self.lease.fence.swap(-1, Ordering::AcqRel);
        if fd >= 0 {
            unsafe { libc::close(fd) };
        }
        // The AHB handle and mapping are owned by the shared allocation: views
        // still held by the preview or the presenter's import cache keep it
        // alive, and the last owner releases it exactly once.
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Serializes the tests that probe raw fd numbers: a parallel test opening
    /// a pipe could reuse the number between the close under test and the
    /// `fcntl` probe.
    static FD_PROBE: std::sync::Mutex<()> = std::sync::Mutex::new(());

    fn fd_probe() -> std::sync::MutexGuard<'static, ()> {
        FD_PROBE
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner())
    }

    #[test]
    fn missing_surface_presenter_forces_host_output() {
        // With no ASurfaceControl the CPU blit is the only presenter. Keeping
        // output in an AHB leaves `Done.data` empty and the screen black.
        force_host_output();
        assert!(!output_ahb_enabled());
        force_host_output();
        assert!(!output_ahb_enabled());
    }

    #[test]
    fn image_slot_capacity_is_one_byte_quad_per_pixel() {
        // The display slot is an R8G8B8A8 image: capacity is exactly
        // width*height*4 — no BLOB-era tensor slack. A larger capacity would
        // make the presenter import an image extent the AHB does not have.
        assert_eq!(image_capacity_bytes(1920, 1080), 1920 * 1080 * 4);
        assert_eq!(image_capacity_bytes(1, 1), 4);
        assert_eq!(image_capacity_bytes(0, 100), 0);
    }

    #[test]
    fn output_ahb_disable_values() {
        for value in ["0", "off", "OFF", " false ", "no"] {
            assert!(env_disables_output_ahb(value), "{value} should disable AHB");
        }
        for value in ["1", "on", "true", ""] {
            assert!(
                !env_disables_output_ahb(value),
                "{value} should keep AHB on"
            );
        }
    }

    #[cfg(target_os = "android")]
    #[test]
    fn a_platform_without_the_ahb_api_disables_output() {
        // The APK declares minSdk 24 but AHardwareBuffer_* starts at 26.
        // Treating an absent API as available resolves a null symbol at the
        // first frame; the check has to fail closed.
        assert!(ahb_api_unavailable(24));
        assert!(ahb_api_unavailable(25));
        assert!(!ahb_api_unavailable(26));
        assert!(!ahb_api_unavailable(36));
    }

    #[test]
    fn only_the_current_lease_owner_can_release_the_slot() {
        let lease = Arc::new(SlotLease::new());
        let first = lease.acquire().expect("first owner");
        let first_token = first.token.expect("owned lease has a token");
        assert!(!lease.is_free());
        // One owner at a time.
        assert!(lease.acquire().is_none());
        // A stale token cannot clear the live owner.
        assert!(!lease.clear(first_token + 1));
        assert!(!lease.is_free());
        assert!(first.is_current());
        drop(first);
        assert!(lease.is_free());

        let second = lease.acquire().expect("second owner");
        let second_token = second.token.expect("owned lease has a token");
        assert_ne!(second_token, first_token);
        // The previous owner's token is dead: it cannot clear the new owner.
        assert!(!lease.clear(first_token));
        assert!(!lease.is_free());
        assert!(second.is_current());
        second.release();
        assert!(lease.is_free());
    }

    #[test]
    fn a_view_keeps_its_allocation_alive_after_the_slot_is_gone() {
        let allocation = AhbAllocation::detached();
        let view = AhbView::detached(Arc::clone(&allocation));
        assert_eq!(Arc::strong_count(&allocation), 2);
        // The slot drops its reference; the view still owns the allocation.
        drop(allocation);
        assert_eq!(Arc::strong_count(&view.allocation), 1);
        // Dropping the view releases the last reference exactly once.
        drop(view);
    }

    #[test]
    fn allocations_get_distinct_import_ids() {
        // The presenter keys imports by id: two allocations cannot share one
        // even if gralloc hands the second the first one's address.
        let a = AhbAllocation::detached();
        let b = AhbAllocation::detached();
        assert_ne!(a.id(), b.id());
    }

    #[test]
    fn wait_free_timeout_returns_false_while_busy() {
        // 50 ms is a real but short wait: the slot is busy and nothing
        // releases it, so the bounded wait must time out instead of hanging.
        let lease = Arc::new(SlotLease::new());
        let _held = lease.acquire().expect("acquire");
        assert!(!lease.is_free());
        assert!(!lease.wait_timeout(Duration::from_millis(50), 0));
        assert!(!lease.is_free());
    }

    #[test]
    fn wait_free_timeout_returns_true_after_release() {
        let lease = Arc::new(SlotLease::new());
        {
            let _held = lease.acquire().expect("acquire");
            assert!(!lease.is_free());
        }
        assert!(lease.is_free());
        assert!(lease.wait_timeout(Duration::from_millis(50), 0));
    }

    #[test]
    fn a_wedged_presenter_lease_is_retired_at_the_deadline() {
        let _fd = fd_probe();
        // The presenter never releases the slot (lost compositor callback):
        // the deadline path must reclaim it instead of wedging the worker, and
        // close the pending release fence rather than leaking its fd.
        let slot = AhbOutputSlot {
            allocation: AhbAllocation::detached(),
            capacity: 4,
            width: 1,
            height: 1,
            row_stride: 4,
            generation: 7,
            lease: Arc::new(SlotLease::new()),
        };
        let held = slot.mark_busy();
        let mut fds = [0i32; 2];
        assert_eq!(unsafe { libc::pipe(fds.as_mut_ptr()) }, 0);
        slot.lease.fence.store(fds[0], Ordering::Release);

        // A short deadline stands in for the 10 s production one.
        let stop = AtomicBool::new(false);
        slot.wait_free_until(&stop, Duration::from_millis(20));

        assert!(!slot.is_busy(), "the wedged lease was retired");
        assert!(!held.is_current(), "the in-flight frame lost its lease");
        assert_eq!(slot.lease.fence.load(Ordering::Acquire), -1);
        // retire() closed the pending fence fd (fcntl probes without closing
        // a possibly-reused descriptor number).
        assert_eq!(unsafe { libc::fcntl(fds[0], libc::F_GETFD) }, -1);
        unsafe { libc::close(fds[1]) };
    }

    #[test]
    fn retire_reclaims_the_slot_and_closes_a_pending_fence() {
        let _fd = fd_probe();
        let lease = Arc::new(SlotLease::new());
        let first = lease.acquire().expect("acquire");
        assert!(first.is_current());
        assert!(!lease.is_free());

        // A pending fence is stored on the lease.
        let mut fds = [0i32; 2];
        assert_eq!(unsafe { libc::pipe(fds.as_mut_ptr()) }, 0);
        lease.fence.store(fds[0], Ordering::Release);

        // Force-retire: reclaims the slot even though `first` still owns it,
        // and closes the pending fence instead of leaking it.
        assert!(lease.retire());
        assert!(lease.is_free());
        assert!(!first.is_current());
        assert_eq!(lease.fence.load(Ordering::Acquire), -1);
        // The fd was closed by retire.
        assert_eq!(unsafe { libc::close(fds[0]) }, -1);
        unsafe { libc::close(fds[1]) };
    }

    #[test]
    fn wait_free_aborts_on_stop_without_retiring() {
        let allocation = AhbAllocation::detached();
        let slot = AhbOutputSlot {
            allocation: Arc::clone(&allocation),
            capacity: 4,
            width: 1,
            height: 1,
            row_stride: 4,
            generation: 1,
            lease: Arc::new(SlotLease::new()),
        };
        let _held = slot.mark_busy();
        assert!(slot.is_busy());

        // Cancellation stops the wait immediately: the slot stays busy and is
        // not retired (the worker is exiting).
        let stop = AtomicBool::new(true);
        slot.wait_free(&stop);
        assert!(slot.is_busy());
    }

    #[test]
    fn a_cancelled_wait_does_not_report_the_slot_ready() {
        // Regression for "output AHB slot leased twice": `wait_free` returns
        // immediately on `stop` while the presenter still holds the slot, and
        // the worker used to treat that return as permission to `mark_busy`.
        // `wait_ready` reports the lease's real state instead.
        let slot = AhbOutputSlot {
            allocation: AhbAllocation::detached(),
            capacity: 4,
            width: 1,
            height: 1,
            row_stride: 4,
            generation: 1,
            lease: Arc::new(SlotLease::new()),
        };
        let held = slot.mark_busy();
        let stop = AtomicBool::new(true);
        assert!(!slot.wait_ready(&stop, true));
        assert!(slot.is_busy());

        // Once the holder releases, a non-blocking check is ready again.
        drop(held);
        assert!(slot.wait_ready(&stop, false));
    }

    #[test]
    fn row_stride_falls_back_to_the_tight_extent() {
        // Gralloc's stride is authoritative when reported; without it rows are
        // assumed tightly packed.
        assert_eq!(effective_row_stride(5120, 970), 5120);
        assert_eq!(effective_row_stride(0, 970), 970 * 4);
    }

    #[test]
    fn a_context_cannot_close_another_contexts_read_window() {
        // The worker owns the mapping: the preview's end_cpu_read must refuse
        // instead of unlocking the worker's window (audit defect #10). The
        // pointer is never dereferenced: the ownership check refuses first.
        let allocation = AhbAllocation::detached();
        let view = AhbView::detached(Arc::clone(&allocation));
        allocation.map().store(
            std::ptr::NonNull::<u8>::dangling().as_ptr(),
            Ordering::Release,
        );
        allocation
            .map_owner()
            .store(MAP_OWNER_WORKER, Ordering::Release);

        assert!(view.end_cpu_read(MAP_OWNER_PREVIEW).is_err());
        assert_eq!(
            allocation.map_owner().load(Ordering::Acquire),
            MAP_OWNER_WORKER
        );

        // With no open window the close is a no-op for any context.
        allocation.map().store(null_mut(), Ordering::Release);
        assert!(view.end_cpu_read(MAP_OWNER_PREVIEW).is_ok());
    }

    #[test]
    fn dropping_the_slot_tells_a_late_release_callback() {
        // The compositor may release the buffer after the preview dropped its
        // slot: the callback must then close its fence itself instead of
        // storing it for a drain that will never run (audit defect #9).
        let lease = Arc::new(SlotLease::new());
        let slot = AhbOutputSlot {
            allocation: AhbAllocation::detached(),
            capacity: 4,
            width: 1,
            height: 1,
            row_stride: 4,
            generation: 1,
            lease: Arc::clone(&lease),
        };
        assert!(!lease.dropped.load(Ordering::Acquire));
        drop(slot);
        assert!(lease.dropped.load(Ordering::Acquire));
    }

    #[test]
    fn a_late_release_fence_is_closed_when_the_slot_is_gone() {
        let _fd = fd_probe();
        // The compositor can release the buffer after the slot dropped. The
        // callback then owns the fence fd and must close it (audit defect #9)
        // instead of storing it for a drain that will never happen.
        let lease = Arc::new(SlotLease::new());
        let held = lease.acquire().expect("acquire");
        let pending = Arc::new(cam_engine_common::present::PendingRelease::new());
        let (context, cb) = held.into_release_context(AhbAllocation::detached(), pending);
        lease.dropped.store(true, Ordering::Release);

        let mut fds = [0i32; 2];
        assert_eq!(unsafe { libc::pipe(fds.as_mut_ptr()) }, 0);
        cb(context, fds[0]);

        assert!(lease.is_free());
        // The fence was closed by the callback, not stored.
        assert_eq!(lease.fence.load(Ordering::Acquire), -1);
        assert_eq!(unsafe { libc::fcntl(fds[0], libc::F_GETFD) }, -1);
        unsafe { libc::close(fds[1]) };
    }

    #[test]
    fn buffer_released_clears_lease_once_with_minus_one_fence() {
        // A single completion with fence -1 clears the slot lease and does
        // not close any fd (there is none). The refcounted release state is
        // shared with the pending list, so the callback can run even though
        // the list still holds a reference.
        let lease = Arc::new(SlotLease::new());
        let held = lease.acquire().expect("acquire");
        assert!(!lease.is_free());
        let pending = Arc::new(cam_engine_common::present::PendingRelease::new());
        let (context, cb) = held.into_release_context(AhbAllocation::detached(), pending);
        cb(context, -1);
        assert!(lease.is_free());
        assert_eq!(lease.fence.load(Ordering::Acquire), -1);
    }

    #[test]
    fn a_completed_release_is_not_run_again_by_the_pending_drain() {
        // The compositor fires first and unregisters itself; the later
        // hide()/drop() drain finds nothing and leaves the lease alone.
        let lease = Arc::new(SlotLease::new());
        let held = lease.acquire().expect("acquire");
        let pending = Arc::new(cam_engine_common::present::PendingRelease::new());
        let (context, cb) =
            held.into_release_context(AhbAllocation::detached(), Arc::clone(&pending));

        cb(context, -1);
        assert!(lease.is_free());
        pending.complete_all(-1);
        assert!(lease.is_free());
        assert_eq!(lease.fence.load(Ordering::Acquire), -1);
    }

    #[test]
    fn a_release_completes_once_when_the_drain_and_the_callback_race() {
        let _fd = fd_probe();
        // hide()/drop() drain the pending list and the compositor fires the
        // same release afterwards. Both sides hold their own reference to the
        // release state, so the late caller reads live memory, loses the
        // completion CAS and only closes its own fence fd.
        let lease = Arc::new(SlotLease::new());
        let held = lease.acquire().expect("acquire");
        let pending = Arc::new(cam_engine_common::present::PendingRelease::new());
        let (context, cb) =
            held.into_release_context(AhbAllocation::detached(), Arc::clone(&pending));

        // The layer completes it first (hide/drop with no fence).
        pending.complete_all(-1);
        assert!(lease.is_free());

        // The compositor fires later with a real fence fd.
        let mut fds = [0i32; 2];
        assert_eq!(unsafe { libc::pipe(fds.as_mut_ptr()) }, 0);
        cb(context, fds[0]);

        // The late fd was closed (not stored, not leaked) and the lease was
        // not claimed again.
        assert!(lease.is_free());
        assert_eq!(lease.fence.load(Ordering::Acquire), -1);
        assert_eq!(unsafe { libc::fcntl(fds[0], libc::F_GETFD) }, -1);
        unsafe { libc::close(fds[1]) };
    }

    #[test]
    fn releasing_a_lease_twice_only_succeeds_once() {
        // The owner token can clear the slot exactly once. A second clear
        // with the same (now-stale) token finds no matching owner and is a
        // no-op, so a double release cannot corrupt a newer owner's lease.
        let lease = Arc::new(SlotLease::new());
        let held = lease.acquire().expect("acquire");
        let token = held.token.expect("owned lease has a token");
        assert!(!lease.is_free());
        assert!(lease.clear(token));
        assert!(lease.is_free());
        assert!(!lease.clear(token));
        assert!(lease.is_free());
        // Dropping the lease after its token was already consumed is a no-op.
        drop(held);
        assert!(lease.is_free());
    }

    #[test]
    fn a_stale_owner_cannot_clear_a_newer_owners_lease() {
        // Two successive owners: the first owner's token is dead once the
        // second owner took the slot, so it cannot clear the second lease.
        let lease = Arc::new(SlotLease::new());
        let first = lease.acquire().expect("first owner");
        let first_token = first.token.expect("owned lease has a token");
        drop(first); // release the first owner
        let second = lease.acquire().expect("second owner");
        let second_token = second.token.expect("owned lease has a token");
        assert_ne!(first_token, second_token);
        assert!(!lease.clear(first_token));
        assert!(!lease.is_free());
        assert!(second.is_current());
        assert!(lease.clear(second_token));
        assert!(lease.is_free());
        drop(second);
        assert!(lease.is_free());
    }

    #[test]
    fn mark_busy_and_drop_release_makes_slot_free_again() {
        // The worker's `mark_busy` / `AhbLease::Drop` round trip: marking
        // busy makes the slot busy, and releasing the lease (via Drop) makes
        // it free again for the next frame.
        let slot = AhbOutputSlot {
            allocation: AhbAllocation::detached(),
            capacity: 4,
            width: 1,
            height: 1,
            row_stride: 4,
            generation: 1,
            lease: Arc::new(SlotLease::new()),
        };
        assert!(!slot.is_busy());
        let held = slot.mark_busy();
        assert!(slot.is_busy());
        drop(held);
        assert!(!slot.is_busy());
    }

    #[test]
    fn wait_ready_reports_busy_until_the_slot_is_released() {
        // `wait_ready(block=false)` reports the slot's real state without
        // waiting: busy while the lease is held, ready once it is released.
        let slot = AhbOutputSlot {
            allocation: AhbAllocation::detached(),
            capacity: 4,
            width: 1,
            height: 1,
            row_stride: 4,
            generation: 1,
            lease: Arc::new(SlotLease::new()),
        };
        let stop = AtomicBool::new(false);
        let held = slot.mark_busy();
        assert!(slot.is_busy());
        assert!(!slot.wait_ready(&stop, false));
        drop(held);
        assert!(slot.wait_ready(&stop, false));
    }
}
