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
    id: u64,
}

// The handle and mapping are process-wide resources; access to the mapping is
// serialized by the slot handoff and by the Vulkan/gralloc contracts.
unsafe impl Send for AhbAllocation {}
unsafe impl Sync for AhbAllocation {}

/// Source of unique non-zero ids for allocations. `0` is the "none" sentinel
/// everywhere it is used.
static NEXT_ID: AtomicU64 = AtomicU64::new(1);

fn next_id() -> u64 {
    NEXT_ID.fetch_add(1, Ordering::Relaxed)
}

impl AhbAllocation {
    /// Unique id: the presenter keys its import cache on it, so a recycled
    /// AHB address can never hit an import of a different allocation.
    pub(crate) fn id(&self) -> u64 {
        self.id
    }

    pub(crate) fn ahb(&self) -> *mut sys::AHardwareBuffer {
        self.ahb
    }

    fn map(&self) -> &AtomicPtr<u8> {
        &self.map
    }

    #[cfg(test)]
    fn detached() -> Arc<Self> {
        Arc::new(Self {
            ahb: null_mut(),
            map: AtomicPtr::new(null_mut()),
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
/// the surface is still reading. The view holds the allocation it points into,
/// so it stays valid when the slot itself is dropped.
#[derive(Clone)]
pub(crate) struct AhbView {
    allocation: Arc<AhbAllocation>,
    len: usize,
    capacity: usize,
    width: u32,
    height: u32,
    busy: Arc<AtomicBool>,
    handoff: Arc<(Mutex<()>, Condvar)>,
    fence: Arc<AtomicI32>,
}

impl AhbView {
    fn new(slot: &AhbOutputSlot) -> Self {
        Self {
            allocation: Arc::clone(&slot.allocation),
            len: slot.display_bytes(),
            capacity: slot.capacity,
            width: slot.width,
            height: slot.height,
            busy: Arc::clone(&slot.busy),
            handoff: Arc::clone(&slot.handoff),
            fence: Arc::clone(&slot.fence),
        }
    }

    /// Bytes the AHB holds: the full image extent (`width * height * 4`). The
    /// presenter imports the AHB as a `VkImage` of exactly this extent on its
    /// own device.
    pub(crate) fn capacity(&self) -> usize {
        self.capacity
    }

    /// The allocation backing this view, for the presenter's import cache.
    pub(crate) fn allocation(&self) -> Arc<AhbAllocation> {
        Arc::clone(&self.allocation)
    }

    /// The AHB's allocated width/height in pixels — the extent any image
    /// import must use (it is the allocation shape, not the frame geometry the
    /// engine happened to decode).
    pub(crate) fn image_width(&self) -> u32 {
        self.width
    }

    pub(crate) fn image_height(&self) -> u32 {
        self.height
    }

    /// Bytes the presenter is allowed to read: one BGRA pixel per output pixel.
    pub(crate) fn bytes(&self) -> &[u8] {
        let ptr = self.allocation.map().load(Ordering::Acquire);
        if ptr.is_null() {
            return &[];
        }
        unsafe { std::slice::from_raw_parts(ptr, self.len) }
    }

    /// Open a CPU read window when the AHB is presented by CPU blit. The
    /// mapping is stable, but re-locking after the GPU fence makes the shader's
    /// writes visible. Only the CPU-blit fallback calls this; the AHB-present
    /// path must never wait on the fence.
    pub(crate) fn begin_cpu_read(&self) -> Result<(), String> {
        relock_cpu_window(
            self.allocation.ahb(),
            self.allocation.map(),
            sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_CPU_READ_OFTEN.0,
        )
    }

    /// Close the CPU window before the AHB is presented by Path B.
    ///
    /// CPU writes to a locked AHB are not guaranteed visible to the
    /// compositor until `AHardwareBuffer_unlock`, so Path B could otherwise
    /// show a black or stale buffer. A GPU-written AHB is already unlocked
    /// (the map is null) and this is a no-op.
    pub(crate) fn end_cpu_write(&self) -> Result<(), String> {
        if self.allocation.map().load(Ordering::Acquire).is_null() {
            return Ok(());
        }
        let rc = unsafe { sys::AHardwareBuffer_unlock(self.allocation.ahb(), null_mut()) };
        if rc != 0 {
            return Err(format!("AHardwareBuffer_unlock(output) failed: rc={rc}"));
        }
        self.allocation.map().store(null_mut(), Ordering::Release);
        Ok(())
    }

    /// Raw `AHardwareBuffer*` backing this view, for `ASurfaceTransaction_setBuffer`
    /// (Path B presentation — no CPU blit).
    pub(crate) fn ahb_ptr(&self) -> *mut std::ffi::c_void {
        self.allocation.ahb() as *mut std::ffi::c_void
    }

    pub(crate) fn is_busy(&self) -> bool {
        self.busy.load(Ordering::Acquire)
    }

    pub(crate) fn mark_free(&self) {
        let (lock, cv) = self.handoff.as_ref();
        let _guard = lock.lock().unwrap();
        self.busy.store(false, Ordering::Release);
        cv.notify_all();
    }

    /// Release context for [`crate::ahb_display::PfnBufferRelease`].
    ///
    /// The compositor invokes the callback when it releases the presented
    /// buffer, possibly with a fence fd that signals only when the release
    /// completes. The slot is marked free immediately (the worker's
    /// backpressure point), but the fence is drained in `wait_free` before
    /// the buffer is written again.
    pub(crate) fn release_context(
        &self,
    ) -> (*mut std::ffi::c_void, crate::ahb_display::PfnBufferRelease) {
        let context = Box::into_raw(Box::new(BufferRelease {
            busy: Arc::clone(&self.busy),
            handoff: Arc::clone(&self.handoff),
            fence: Arc::clone(&self.fence),
        }))
        .cast::<std::ffi::c_void>();
        (context, buffer_released)
    }
}

/// Heap context handed to the compositor's buffer-release callback.
struct BufferRelease {
    busy: Arc<AtomicBool>,
    handoff: Arc<(Mutex<()>, Condvar)>,
    fence: Arc<AtomicI32>,
}

/// Runs on any thread the compositor releases the buffer from.
///
/// The release fence (when `>= 0`) means the buffer is *not yet* released:
/// it is stored under the handoff lock — ordering it before the busy clear
/// the worker waits on — and drained (bounded wait + close) by the worker
/// in [`AhbOutputSlot::wait_free`] before the next GPU write. Waiting here
/// instead would block a framework-controlled callback thread per frame.
extern "C" fn buffer_released(context: *mut std::ffi::c_void, release_fence_fd: c_int) {
    let release = unsafe { Box::from_raw(context.cast::<BufferRelease>()) };
    let (lock, cv) = release.handoff.as_ref();
    let _guard = lock.lock().unwrap();
    let pending = release.fence.swap(release_fence_fd, Ordering::AcqRel);
    if pending != -1 {
        // Two releases in flight without an intervening drain: a protocol
        // violation (the worker reuses a slot it never freed). The stale fd
        // is closed here rather than leaked; the wait for it is lost, so this
        // one frame may tear. Never expected on a correctly paced pipeline.
        log::warn!(
            "ahb-output: buffer release overwrote a pending fence ({pending} -> {release_fence_fd}); \
             closing the undrained fd"
        );
        unsafe { libc::close(pending) };
    }
    slot_debug(format!("buffer released, fence_fd={release_fence_fd}"));
    release.busy.store(false, Ordering::Release);
    cv.notify_all();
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
    busy: Arc<AtomicBool>,
    handoff: Arc<(Mutex<()>, Condvar)>,
    /// Pending compositor release fence fd (`-1` when none). Owned by the
    /// slot; stored by the release callback, drained by [`Self::wait_free`].
    fence: Arc<AtomicI32>,
}

// The NDK handles are owned by the shared allocation and only touched on the
// worker that owns the session. `busy` is the explicit handoff flag read by the
// presenter.
unsafe impl Send for AhbOutputSlot {}
unsafe impl Sync for AhbOutputSlot {}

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

fn relock_cpu_window(
    ahb: *mut sys::AHardwareBuffer,
    map: &AtomicPtr<u8>,
    usage: u64,
) -> Result<(), String> {
    if !map.load(Ordering::Acquire).is_null() {
        let rc = unsafe { sys::AHardwareBuffer_unlock(ahb, null_mut()) };
        if rc != 0 {
            return Err(format!("AHardwareBuffer_unlock(output) failed: rc={rc}"));
        }
        map.store(null_mut(), Ordering::Release);
    }
    let mut ptr = null_mut();
    let rc = unsafe { sys::AHardwareBuffer_lock(ahb, usage, -1, null_mut(), &mut ptr) };
    if rc != 0 || ptr.is_null() {
        return Err(format!("AHardwareBuffer_lock(output) failed: rc={rc}"));
    }
    map.store(ptr as *mut u8, Ordering::Release);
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
        Ok(Self {
            allocation: Arc::new(AhbAllocation {
                ahb,
                map: AtomicPtr::new(map as *mut u8),
                id: next_id(),
            }),
            capacity,
            width,
            height,
            row_stride,
            generation,
            busy: Arc::new(AtomicBool::new(false)),
            handoff: Arc::new((Mutex::new(()), Condvar::new())),
            fence: Arc::new(AtomicI32::new(-1)),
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
        .with_row_stride(self.row_stride);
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
    pub(crate) fn begin_gpu_window(&self) -> Result<(), String> {
        if !self.allocation.map().load(Ordering::Acquire).is_null() {
            let rc = unsafe { sys::AHardwareBuffer_unlock(self.allocation.ahb(), null_mut()) };
            if rc != 0 {
                return Err(format!("AHardwareBuffer_unlock(output) failed: rc={rc}"));
            }
            self.allocation.map().store(null_mut(), Ordering::Release);
        }
        Ok(())
    }

    /// Restore a CPU window for the worker before the next inference. The
    /// presenter leaves the slot mapped for reads; re-locking here invalidates
    /// stale mappings before MNN can write into the same AHB again.
    pub(crate) fn begin_worker_window(&self) -> Result<(), String> {
        relock_cpu_window(
            self.allocation.ahb(),
            self.allocation.map(),
            sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_CPU_READ_OFTEN.0
                | sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_CPU_WRITE_OFTEN.0,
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

    /// Whether a presenter still owns this slot. A slot is only safe to drop
    /// once this is false: views handed out to the presenter hold a raw AHB
    /// handle, not a reference that keeps the allocation alive.
    pub(crate) fn is_busy(&self) -> bool {
        self.busy.load(Ordering::Acquire)
    }

    pub(crate) fn mark_busy(&self) {
        self.busy.store(true, Ordering::Release);
    }

    pub(crate) fn mark_free(&self) {
        let (lock, cv) = self.handoff.as_ref();
        let _guard = lock.lock().unwrap();
        self.busy.store(false, Ordering::Release);
        cv.notify_all();
    }

    /// Block until the presenter has released this worker's slot.
    ///
    /// The waiter sleeps on a condition variable instead of burning CPU: a
    /// worker can outrun the presenter, and that backpressure is normal. The
    /// busy flag still prevents the GPU from overwriting pixels in flight.
    ///
    /// Clearing `busy` alone is not enough on the Path B handoff: the
    /// compositor's release callback may carry a fence that signals only when
    /// the buffer has actually been released. The fence fd is drained here —
    /// bounded wait, then close — so the caller's `mark_busy` and the next
    /// GPU write happen strictly after the buffer is reusable.
    pub(crate) fn wait_free(&self) {
        let start = Instant::now();
        while !self.wait_free_timeout(Duration::from_millis(500)) {}
        let waited = start.elapsed();
        if waited >= Duration::from_millis(100) {
            slot_debug(format!(
                "waited {waited:?} for generation {} presenter handoff",
                self.generation
            ));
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
        let deadline = Instant::now() + timeout;
        let (lock, cv) = self.handoff.as_ref();
        let mut guard = lock.lock().unwrap();
        while self.busy.load(Ordering::Acquire) {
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
            drain_release_fence(fd, self.generation);
        }
        true
    }
}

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
        // A fence can still be pending if the slot is torn down between a
        // Path B present and the next `wait_free` (engine switch, stop).
        // Close it: the callback that owns it is gone with the slot.
        let fd = self.fence.swap(-1, Ordering::AcqRel);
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
    fn a_view_keeps_its_allocation_alive_after_the_slot_is_gone() {
        let allocation = AhbAllocation::detached();
        let held = Arc::clone(&allocation);
        assert_eq!(Arc::strong_count(&allocation), 2);
        // The slot drops its reference; the view still owns the allocation.
        drop(allocation);
        assert_eq!(Arc::strong_count(&held), 1);
        // Dropping the last owner releases it exactly once.
        drop(held);
    }

    #[test]
    fn allocations_get_distinct_import_ids() {
        // The presenter keys imports by id: two allocations cannot share one
        // even if gralloc hands the second the first one's address.
        let a = AhbAllocation::detached();
        let b = AhbAllocation::detached();
        assert_ne!(a.id(), b.id());
    }
}
