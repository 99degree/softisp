//! NDK camera2 capture via raw `ndk-sys` FFI.
//!
//! The capture path is deliberately RAW16-first: the ISP pipeline consumes
//! Bayer `u16` frames, and `AIMAGE_FORMAT_RAW16` is the only NDK image format
//! that delivers exactly that. A `YUV_420_888` fallback exists for sensors that
//! do not advertise the RAW capability; there the luma plane is expanded into a
//! `GG` mosaic so the pipeline still receives Bayer-shaped input of the same
//! geometry.

use std::ffi::{c_char, c_void, CStr, CString};
use std::ptr::null_mut;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::time::Instant;

use cam_types::mmap_buffer::MmapVec;
use ndk_sys as sys;

mod callbacks;
mod sensor;
use sensor::*;
mod frame;
mod hal3a;
mod hal_controller;
mod metadata;
pub(crate) use callbacks::latest_hal3a_ref;
pub(crate) use callbacks::mark_frame_presented;
pub use callbacks::take_fatal_camera_error;
use callbacks::*;
pub(crate) use frame::AhbRef;
use frame::ImageGuard;
pub use frame::RawFrame;
pub(crate) use hal3a::{comparison_due, format_comparison, CtrlSnapshot};
pub(crate) use hal_controller::hal_controller_input;
use metadata::*;

/// Longest capture edge accepted. Larger sensors are downscaled at capture
/// time to bound ISP latency and per-frame memory.
pub const MAX_RAW_DIM: i32 = 1920;

/// The camera AHB must be GPU-readable before MNN can import it as a Vulkan
/// `VkBuffer`. Gralloc rejects `GPU_DATA_BUFFER` for private RAW16 on this
/// device, but a `GPU_SAMPLED_IMAGE` RAW16 AHB imports through the same
/// external-memory path, so that is the usage the reader must request.
const DIRECT_INPUT_USAGE: u64 =
    sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_CPU_READ_OFTEN.0
        | sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_GPU_SAMPLED_IMAGE.0;

impl CaptureSize {
    /// Snap to even dimensions of at least 2×2.
    ///
    /// The ISP splits packed Bayer into even/odd columns, so an odd width makes
    /// the last column unreachable; an odd height breaks the 2×2 quad.
    fn even(width: i32, height: i32) -> Self {
        Self {
            width: (width & !1).max(2),
            height: (height & !1).max(2),
        }
    }

    fn area(&self) -> i64 {
        i64::from(self.width) * i64::from(self.height)
    }

    fn longest_edge(&self) -> i32 {
        self.width.max(self.height)
    }
}

/// Frames the `AImageReader` queue may hold. The fused fp32 path falls back
/// to host upload (about 190 ms of staging per frame) on devices where the
/// camera AHB cannot be imported into the Vulkan input tensor. Three slots
/// leave the camera producer no headroom at that rate and it eventually
/// reports `ERROR_CAMERA_DEVICE`; six absorbs the staging jitter while
/// still bounding the backlog to ~60 MB of RAW16 buffers.
const MAX_IMAGES: i32 = 6;

/// Runtime capability probe for NDK media symbols (`libmediandk.so`).
///
/// This is the small seed of a configurator/auto-probe mechanism: probe which
/// symbols are available on the running OS image, then pick the best supported
/// rung automatically. Ladder: explicit override/config (future) > auto-probed
/// best > safe fallback. Env options are debug overrides in that model, not the
/// source of truth; the default is probe-and-pick-the-best. Today only two
/// rungs are needed (link-time workaround for newer NDK symbols); new
/// symbols/OS features should extend this table, not add ad-hoc scattered
/// dlsym/env checks.
struct MediaNdkCaps {
    /// API 33+: non-blocking acquire (returns NO_BUFFER_AVAILABLE instead of
    /// blocking on the HAL fence when the queue is empty). Preferred rung.
    acquire_latest_async: Option<
        unsafe extern "C" fn(
            *mut sys::AImageReader,
            *mut *mut sys::AImage,
            *mut std::ffi::c_int,
        ) -> sys::media_status_t,
    >,
    /// API 26+: zero-copy access to the backing AHardwareBuffer of an AImage.
    /// When unavailable, callers fall back to the CPU plane-copy path.
    image_get_hardware_buffer: Option<
        unsafe extern "C" fn(
            *const sys::AImage,
            *mut *mut sys::AHardwareBuffer,
        ) -> sys::media_status_t,
    >,
}

impl MediaNdkCaps {
    fn probe() -> Self {
        // Resolve from libmediandk.so (NDK media API). A null handle or a
        // missing symbol is not fatal: the caller takes the next ladder rung.
        let lib = unsafe { libc::dlopen(c"libmediandk.so".as_ptr(), libc::RTLD_NOW) };
        let caps = Self {
            acquire_latest_async: unsafe {
                resolve_sym(lib, c"AImageReader_acquireLatestImageAsync".as_ptr())
            },
            image_get_hardware_buffer: unsafe {
                resolve_sym(lib, c"AImage_getHardwareBuffer".as_ptr())
            },
        };
        // Intentionally leak the handle: resolved function pointers may be used
        // for the process lifetime, so dlclose would be unsafe here.
        let _ = lib;
        caps
    }
}

/// Resolve one symbol from a dlopen handle. `T` must be a function-pointer
/// type with the matching signature.
unsafe fn resolve_sym<T: Copy>(
    lib: *mut std::ffi::c_void,
    name: *const std::ffi::c_char,
) -> Option<T> {
    if lib.is_null() {
        return None;
    }
    let sym = unsafe { libc::dlsym(lib, name) };
    if sym.is_null() {
        None
    } else {
        Some(unsafe { std::mem::transmute_copy(&sym) })
    }
}

fn media_ndk_caps() -> &'static MediaNdkCaps {
    static CAPS: std::sync::OnceLock<MediaNdkCaps> = std::sync::OnceLock::new();
    CAPS.get_or_init(MediaNdkCaps::probe)
}

/// Acquire the newest queued image without blocking.
///
/// Ladder (auto-probed, best -> fallback):
/// 1. `AImageReader_acquireLatestImageAsync` (API 33, non-blocking) when the
///    symbol resolves at runtime — returns `NO_BUFFER_AVAILABLE` immediately
///    instead of blocking on the HAL acquire fence when the queue is empty.
/// 2. `AImageReader_acquireLatestImage` (stable baseline, link-time symbol) —
///    blocking acquire, always available at this binary's NDK link target.
///
/// The async symbol is resolved via dlsym (no link-time reference) so the
/// binary links on older NDK targets; the probe result is cached. The worker
/// already polls, so both rungs behave identically when a frame is ready.
fn acquire_latest(
    reader: *mut sys::AImageReader,
    image: &mut *mut sys::AImage,
) -> sys::media_status_t {
    if let Some(acquire_async) = media_ndk_caps().acquire_latest_async {
        // The third argument is the acquire fence fd; null means the image is
        // already usable by the caller.
        return unsafe { acquire_async(reader, image, null_mut()) };
    }
    unsafe { sys::AImageReader_acquireLatestImage(reader, image) }
}

/// Query an AImage's backing AHardwareBuffer (zero-copy rung).
///
/// Auto-probed: uses `AImage_getHardwareBuffer` (API 26) when the symbol is
/// present. Returns `false` when the symbol is unavailable or the call fails,
/// so the caller falls back to the CPU plane-copy path (no handle fabricated).
fn image_get_hardware_buffer(
    image: *const sys::AImage,
    out: &mut *mut sys::AHardwareBuffer,
) -> bool {
    let Some(get_hwb) = media_ndk_caps().image_get_hardware_buffer else {
        return false;
    };
    let status = unsafe { get_hwb(image, out) };
    status == sys::media_status_t::AMEDIA_OK && !(*out).is_null()
}

/// Start of the current run of empty `acquireLatestImage` calls and the last
/// stall length already logged, so a stuck producer is reported periodically
/// instead of every loop tick.
static EMPTY_ACQUIRE: std::sync::Mutex<Option<(Instant, u64)>> = std::sync::Mutex::new(None);

/// Bayer phase, matching the ISP's `bayer_pattern` encoding.
pub const RGGB: i32 = 0;
pub const GRBG: i32 = 1;
pub const GBRG: i32 = 2;
pub const BGGR: i32 = 3;

/// White level assumed when the sensor does not report one. A 10-bit sensor is
/// the common case among phones that omit `SENSOR_INFO_WHITE_LEVEL`.
const DEFAULT_WHITE_LEVEL: i32 = 1023;

/// Black level assumed when the sensor does not report one.
const DEFAULT_BLACK_LEVEL: f32 = 0.0;

impl SensorInfo {
    /// RAW16 geometries to try, best first.
    ///
    /// Falls back to the active array when the camera publishes no
    /// configuration list — a camera always accepts its own active array.
    fn raw_candidates(&self) -> Vec<CaptureSize> {
        if self.sizes.is_empty() {
            vec![self.capture]
        } else {
            self.sizes.clone()
        }
    }
}

/// Errors surfaced to the app loop as displayable strings.
pub type CamResult<T> = Result<T, String>;

/// A live capture session: open device + repeating request + image reader.
pub struct CameraSession {
    manager: *mut sys::ACameraManager,
    device: *mut sys::ACameraDevice,
    session: *mut sys::ACameraCaptureSession,
    request: *mut sys::ACaptureRequest,
    reader: *mut sys::AImageReader,
    output_target: *mut sys::ACameraOutputTarget,
    session_output: *mut sys::ACaptureSessionOutput,
    output_container: *mut sys::ACaptureSessionOutputContainer,
    /// Capture-result callbacks for the HAL 3A reference grab, boxed so the
    /// framework's pointer stays valid across moves of this struct (it is
    /// moved into the pipeline runner after `start_capture`). `None` when the
    /// grab is disabled — then no capture callback is installed at all.
    capture_callbacks: Option<Box<sys::ACameraCaptureSession_captureCallbacks>>,
    bayer_pattern: i32,
    sensor_max: f32,
    black_level: [f32; 4],
    raw: bool,
    sensor_width: u32,
    sensor_height: u32,
    sensor_orientation: i32,
}

// The NDK handles are owned exclusively by this struct: it is created and
// dropped on the app loop thread and never aliased anywhere else, so moving it
// across threads is sound.
unsafe impl Send for CameraSession {}

impl CameraSession {
    /// Open the first camera that yields a working capture configuration.
    pub fn open_default() -> CamResult<Self> {
        let manager = unsafe { sys::ACameraManager_create() };
        if manager.is_null() {
            return Err("ACameraManager_create returned null".into());
        }
        let mut session = Self {
            manager,
            device: null_mut(),
            session: null_mut(),
            request: null_mut(),
            reader: null_mut(),
            output_target: null_mut(),
            session_output: null_mut(),
            output_container: null_mut(),
            capture_callbacks: None,
            bayer_pattern: BGGR,
            sensor_max: DEFAULT_WHITE_LEVEL as f32,
            black_level: [DEFAULT_BLACK_LEVEL; 4],
            raw: true,
            sensor_width: 0,
            sensor_height: 0,
            sensor_orientation: 0,
        };

        let ids = session.list_camera_ids()?;
        if ids.is_empty() {
            return Err("no cameras reported by ACameraManager".into());
        }

        // First, enumerate all cameras and log their capabilities
        log::info!("=== Enumerating all cameras ===");
        let mut raw_supported_ids = Vec::new();
        let mut yuv_only_ids = Vec::new();
        for id in &ids {
            if let Ok(info) = session.read_sensor_info_for_id(id) {
                log::info!(
                    "Camera '{}': {}x{}, bayer={}, max={}, raw_supported={}",
                    id,
                    info.width,
                    info.height,
                    info.bayer_pattern,
                    info.sensor_max,
                    info.raw_supported
                );
                if info.raw_supported {
                    raw_supported_ids.push(id.clone());
                } else {
                    yuv_only_ids.push(id.clone());
                }
            }
        }

        // Try RAW16 cameras first
        let mut last_err = String::from("no camera could be opened");
        for id in &raw_supported_ids {
            match session.try_open(id) {
                Ok(()) => {
                    // `try_open` falls back to YUV internally, so the id being
                    // raw-capable says nothing about what was actually opened.
                    log::info!(
                        "Opened camera {id} ({})",
                        if session.is_raw() {
                            "RAW16"
                        } else {
                            "YUV fallback"
                        }
                    );
                    return Ok(session);
                }
                Err(e) => {
                    log::warn!("RAW16 camera '{id}' failed: {e}");
                    last_err = format!("RAW16 camera '{id}': {e}");
                }
            }
        }

        // Fall back to YUV cameras if no RAW16 camera worked
        for id in &yuv_only_ids {
            match session.try_open(id) {
                Ok(()) => {
                    log::info!("Opened YUV fallback camera: {id}");
                    return Ok(session);
                }
                Err(e) => {
                    log::warn!("YUV camera '{id}' failed: {e}");
                    last_err = format!("YUV camera '{id}': {e}");
                }
            }
        }
        Err(last_err)
    }

    /// Read sensor info for a specific camera ID without opening it.
    fn read_sensor_info_for_id(&self, id: &str) -> CamResult<SensorInfo> {
        let c_id = CString::new(id).map_err(|_| "camera id contains a NUL".to_string())?;
        self.read_sensor_info(c_id.as_ptr())
    }

    /// Camera IDs reported by the manager, as owned strings.
    fn list_camera_ids(&self) -> CamResult<Vec<String>> {
        let mut list: *mut sys::ACameraIdList = null_mut();
        check(
            unsafe { sys::ACameraManager_getCameraIdList(self.manager, &mut list) },
            "ACameraManager_getCameraIdList",
        )?;
        if list.is_null() {
            return Err("ACameraManager_getCameraIdList returned a null list".into());
        }
        let n = unsafe { (*list).numCameras } as usize;
        let ids_ptr = unsafe { (*list).cameraIds };
        let mut out = Vec::with_capacity(n);
        for i in 0..n {
            let s = unsafe { CStr::from_ptr(*ids_ptr.add(i)) };
            out.push(s.to_string_lossy().into_owned());
        }
        unsafe { sys::ACameraManager_deleteCameraIdList(list) };
        Ok(out)
    }

    /// Open one camera and start a repeating request, preferring RAW16.
    fn try_open(&mut self, id: &str) -> CamResult<()> {
        let c_id = CString::new(id).map_err(|_| "camera id contains a NUL".to_string())?;

        let mut device: *mut sys::ACameraDevice = null_mut();
        let mut cb = device_callbacks();
        check(
            unsafe {
                sys::ACameraManager_openCamera(self.manager, c_id.as_ptr(), &mut cb, &mut device)
            },
            "ACameraManager_openCamera",
        )?;
        if device.is_null() {
            return Err("ACameraManager_openCamera returned a null device".into());
        }
        self.device = device;

        let info = self.read_sensor_info(c_id.as_ptr())?;
        log::info!(
            "camera '{id}': {}x{} bayer={} max={} raw={} capture={}x{}",
            info.width,
            info.height,
            info.bayer_pattern,
            info.sensor_max,
            info.raw_supported,
            info.capture.width,
            info.capture.height
        );

        let w = info.capture.width;
        let h = info.capture.height;

        if info.raw_supported {
            // Try the chosen geometry first, then every smaller advertised
            // size. A camera may advertise a RAW16 configuration that the ISP
            // pipeline still rejects (e.g. one only valid with a private
            // format pair), so a single attempt is not enough evidence that
            // RAW capture is unavailable.
            for size in info.raw_candidates() {
                if self.device.is_null() {
                    // First iteration still owns the device opened above;
                    // later ones need a fresh handle because close_partial()
                    // closed it.
                    let mut device: *mut sys::ACameraDevice = null_mut();
                    let mut cb = device_callbacks();
                    check(
                        unsafe {
                            sys::ACameraManager_openCamera(
                                self.manager,
                                c_id.as_ptr(),
                                &mut cb,
                                &mut device,
                            )
                        },
                        "ACameraManager_openCamera (retry)",
                    )?;
                    self.device = device;
                }
                match self.start_capture(
                    size.width,
                    size.height,
                    sys::AIMAGE_FORMATS::AIMAGE_FORMAT_RAW16,
                ) {
                    Ok(()) => {
                        log::info!("RAW16 accepted at {}x{}", size.width, size.height);
                        self.raw = true;
                        self.bayer_pattern = info.bayer_pattern;
                        self.sensor_max = info.sensor_max;
                        self.black_level = info.black_level;
                        // Record the *capture* geometry, not the sensor's
                        // active array: the reader is created at this size, so
                        // frames arrive at these dimensions and the ISP chain
                        // must be built from them.
                        self.sensor_width = size.width as u32;
                        self.sensor_height = size.height as u32;
                        self.sensor_orientation = info.sensor_orientation;
                        return Ok(());
                    }
                    Err(e) => {
                        log::warn!(
                            "RAW16 rejected at {}x{} ({e}); trying a smaller size",
                            size.width,
                            size.height
                        );
                        self.close_partial();
                    }
                }
            }
        }

        // No RAW16 geometry worked: fall back to YUV at the same budgeted size.
        if self.device.is_null() {
            let mut device: *mut sys::ACameraDevice = null_mut();
            let mut cb = device_callbacks();
            check(
                unsafe {
                    sys::ACameraManager_openCamera(
                        self.manager,
                        c_id.as_ptr(),
                        &mut cb,
                        &mut device,
                    )
                },
                "ACameraManager_openCamera (retry)",
            )?;
            self.device = device;
        }

        self.start_capture(w, h, sys::AIMAGE_FORMATS::AIMAGE_FORMAT_YUV_420_888)?;
        self.raw = false;
        self.bayer_pattern = info.bayer_pattern;
        self.sensor_width = w as u32;
        self.sensor_height = h as u32;
        self.sensor_orientation = info.sensor_orientation;
        // `copy_pixels` scales the 8-bit luma plane to full `u16` range
        // (`v * 257`), so the YUV path saturates at 65535 — not at the RAW
        // white level, which would clip everything above ~4 % of full scale.
        self.sensor_max = 65535.0;
        Ok(())
    }

    /// Query static characteristics: geometry, CFA phase, white level, RAW.
    fn read_sensor_info(&self, c_id: *const c_char) -> CamResult<SensorInfo> {
        let mut chars: *mut sys::ACameraMetadata = null_mut();
        check(
            unsafe { sys::ACameraManager_getCameraCharacteristics(self.manager, c_id, &mut chars) },
            "ACameraManager_getCameraCharacteristics",
        )?;

        // ACTIVE_ARRAY_SIZE is [left, top, right, bottom].
        let array_tag = sys::acamera_metadata_tag::ACAMERA_SENSOR_INFO_ACTIVE_ARRAY_SIZE.0;
        let (width, height) = match entry_i32(chars, array_tag) {
            Some(v) if v.len() >= 4 => (v[2] - v[0], v[3] - v[1]),
            _ => (1920, 1080),
        };
        let cfa_tag = sys::acamera_metadata_tag::ACAMERA_SENSOR_INFO_COLOR_FILTER_ARRANGEMENT.0;
        let bayer_pattern = match entry_u8(chars, cfa_tag) {
            Some(v) if !v.is_empty() => cfa_to_bayer(v[0] as i32),
            _ => BGGR,
        };
        let orientation_tag = sys::acamera_metadata_tag::ACAMERA_SENSOR_ORIENTATION.0;
        let sensor_orientation = entry_i32(chars, orientation_tag)
            .and_then(|v| v.first().copied())
            .unwrap_or(0);
        let white_tag = sys::acamera_metadata_tag::ACAMERA_SENSOR_INFO_WHITE_LEVEL.0;
        let white_level = entry_i32(chars, white_tag)
            .and_then(|v| v.first().copied())
            .unwrap_or(DEFAULT_WHITE_LEVEL);
        // `ACAMERA_SENSOR_BLACK_LEVEL_PATTERN` is `[4]` i32 per Bayer channel
        // `[R, Gr, Gb, B]` in raw sensor counts; `ACAMERA_SENSOR_DYNAMIC_BLACK_LEVEL`
        // is a single scalar fallback if the pattern is absent.
        let black_level = match entry_i32(
            chars,
            sys::acamera_metadata_tag::ACAMERA_SENSOR_BLACK_LEVEL_PATTERN.0,
        ) {
            Some(v) if v.len() >= 4 => [v[0] as f32, v[1] as f32, v[2] as f32, v[3] as f32],
            _ => match entry_i32(
                chars,
                sys::acamera_metadata_tag::ACAMERA_SENSOR_DYNAMIC_BLACK_LEVEL.0,
            ) {
                Some(v) if !v.is_empty() => [v[0] as f32; 4],
                _ => [DEFAULT_BLACK_LEVEL; 4],
            },
        };
        let raw_supported = has_raw_capability(chars);
        // Resolve the stream geometry while the metadata is still alive: the
        // configuration list is the only authority on which reader sizes the
        // camera will actually accept.
        let sizes = capture_size_candidates(width, height, &raw_capture_sizes(chars));

        unsafe { sys::ACameraMetadata_free(chars) };

        Ok(SensorInfo {
            width,
            height,
            bayer_pattern,
            sensor_orientation,
            sensor_max: white_level.max(1) as f32,
            black_level,
            raw_supported,
            capture: sizes[0],
            sizes,
        })
    }

    /// Create an image reader in `format` and drive a repeating preview request.
    fn start_capture(
        &mut self,
        width: i32,
        height: i32,
        format: sys::AIMAGE_FORMATS,
    ) -> CamResult<()> {
        let name = if format == sys::AIMAGE_FORMATS::AIMAGE_FORMAT_RAW16 {
            "RAW16"
        } else {
            "YUV_420_888"
        };
        let mut reader: *mut sys::AImageReader = null_mut();
        let mut status = if format == sys::AIMAGE_FORMATS::AIMAGE_FORMAT_RAW16 {
            unsafe {
                sys::AImageReader_newWithUsage(
                    width,
                    height,
                    format.0 as i32,
                    DIRECT_INPUT_USAGE,
                    MAX_IMAGES,
                    &mut reader,
                )
            }
        } else {
            sys::media_status_t::AMEDIA_OK
        };
        if (status != sys::media_status_t::AMEDIA_OK || reader.is_null())
            && format == sys::AIMAGE_FORMATS::AIMAGE_FORMAT_RAW16
        {
            log::warn!(
                "AImageReader_newWithUsage({name} {width}x{height}) -> {}; retrying default usage",
                status.0
            );
            reader = null_mut();
            status = unsafe {
                sys::AImageReader_new(width, height, format.0 as i32, MAX_IMAGES, &mut reader)
            };
        }
        if status != sys::media_status_t::AMEDIA_OK || reader.is_null() {
            return Err(format!(
                "AImageReader_new({name} {width}x{height}) -> {}",
                status.0
            ));
        }
        self.reader = reader;

        let mut window: *mut sys::ACameraWindowType = null_mut();
        media_check(
            unsafe { sys::AImageReader_getWindow(self.reader, &mut window) },
            "AImageReader_getWindow",
        )?;

        check(
            unsafe { sys::ACameraOutputTarget_create(window, &mut self.output_target) },
            "ACameraOutputTarget_create",
        )?;
        check(
            unsafe { sys::ACaptureSessionOutput_create(window, &mut self.session_output) },
            "ACaptureSessionOutput_create",
        )?;
        check(
            unsafe { sys::ACaptureSessionOutputContainer_create(&mut self.output_container) },
            "ACaptureSessionOutputContainer_create",
        )?;
        check(
            unsafe {
                sys::ACaptureSessionOutputContainer_add(self.output_container, self.session_output)
            },
            "ACaptureSessionOutputContainer_add",
        )?;
        check(
            unsafe {
                sys::ACameraDevice_createCaptureRequest(
                    self.device,
                    sys::ACameraDevice_request_template::TEMPLATE_PREVIEW,
                    &mut self.request,
                )
            },
            "ACameraDevice_createCaptureRequest",
        )?;
        check(
            unsafe { sys::ACaptureRequest_addTarget(self.request, self.output_target) },
            "ACaptureRequest_addTarget",
        )?;

        let cb = session_callbacks();
        check(
            unsafe {
                sys::ACameraDevice_createCaptureSession(
                    self.device,
                    self.output_container,
                    &cb,
                    &mut self.session,
                )
            },
            "ACameraDevice_createCaptureSession",
        )?;
        // HAL 3A reference grab (marker-gated): install the capture-result
        // callback only when enabled, so the default path keeps its exact
        // behavior — no callback, no per-result work. The struct is boxed
        // (see `CameraSession::capture_callbacks`): the framework keeps the
        // pointer for the session's lifetime, and this struct is moved into
        // the pipeline runner after this point.
        //
        // Two consumers read the same latest-ref static: the comparison log
        // (gated on `HAL_3A_REF` at its own log site) and the HAL fallback
        // controller (gated on `HAL_CONTROLLER` in the worker). Either flag
        // installs the callback; with both off there is no callback at all.
        let mut result_callbacks: *mut sys::ACameraCaptureSession_captureCallbacks = null_mut();
        if crate::runtime_config::HAL_3A_REF.enabled()
            || crate::runtime_config::HAL_CONTROLLER.enabled()
        {
            self.capture_callbacks = Some(Box::new(hal3a_capture_callbacks()));
            if let Some(callbacks) = self.capture_callbacks.as_mut() {
                result_callbacks = &mut **callbacks;
            }
        }
        check(
            unsafe {
                sys::ACameraCaptureSession_setRepeatingRequest(
                    self.session,
                    result_callbacks,
                    1,
                    &mut self.request,
                    null_mut(),
                )
            },
            "ACameraCaptureSession_setRepeatingRequest",
        )?;
        log::info!("capture started: {name} {width}x{height}");
        Ok(())
    }

    /// Bayer phase for this session's frames.
    pub fn bayer_pattern(&self) -> i32 {
        self.bayer_pattern
    }

    /// `true` when frames are Bayer RAW16, `false` for the YUV fallback.
    pub fn is_raw(&self) -> bool {
        self.raw
    }

    /// Full-well capacity the sensor reported, or the 10-bit default.
    pub fn sensor_max(&self) -> f32 {
        self.sensor_max
    }

    /// Black level per Bayer channel `[R, Gr, Gb, B]` reported by the sensor,
    /// or zeros when the sensor does not report one.
    pub fn black_level(&self) -> [f32; 4] {
        self.black_level
    }

    /// Active array width of the sensor.
    pub fn sensor_width(&self) -> u32 {
        self.sensor_width
    }

    /// Active array height of the sensor.
    pub fn sensor_height(&self) -> u32 {
        self.sensor_height
    }

    /// Sensor orientation in degrees clockwise from device natural orientation.
    pub fn sensor_orientation(&self) -> i32 {
        self.sensor_orientation
    }

    /// Acquire the next queued frame.
    ///
    /// Returns `Ok(None)` when the queue is empty — the caller should redraw
    /// the previous frame rather than stall.
    ///
    /// The returned `RawFrame` carries de-strided `u16` pixels as a valid host
    /// fallback. For a tight RAW16 plane it also carries an acquired reference
    /// to the reader's AHB, which the worker binds directly; the reference
    /// outlives `AImage_delete`. When the CPU path is skipped the frame carries
    /// no host copy at all — only the AHB reference and its byte capacity.
    pub fn next_frame(&self) -> CamResult<Option<RawFrame>> {
        let mut image: *mut sys::AImage = null_mut();
        // `acquireLatestImage` drops everything but the newest queued frame, so
        // a stalled consumer resumes on the current scene rather than working
        // through a backlog of stale ones.
        let acquire_t0 = Instant::now();
        let status = acquire_latest(self.reader, &mut image);
        // The reader locks the buffer for CPU read while acquiring it, so this
        // call waits on the HAL's acquire fence. Anything above the frame
        // budget means the capture path — not the ISP — is what is stuck.
        let acquire_ms = acquire_t0.elapsed().as_millis();
        if acquire_ms >= 250 {
            log::warn!(
                "AImageReader_acquireLatestImage took {acquire_ms}ms (status {})",
                status.0
            );
        }
        if status != sys::media_status_t::AMEDIA_OK {
            // A non-OK status can still hand back an image; deleting it here is
            // what keeps the reader's buffer count from draining.
            if !image.is_null() {
                unsafe { sys::AImage_delete(image) };
            }
            if status == sys::media_status_t::AMEDIA_IMGREADER_NO_BUFFER_AVAILABLE {
                // An empty queue is normal between frames, but a producer
                // that never refills it is the difference between "the HAL is
                // stuck" and "the ISP is slow". Log the stall periodically so
                // the log says which one it is.
                if let Ok(mut guard) = EMPTY_ACQUIRE.lock() {
                    let (start, last) = guard.get_or_insert((Instant::now(), 0));
                    let seconds = start.elapsed().as_secs();
                    if seconds >= *last + 5 {
                        *last = seconds;
                        log::warn!("no camera frame for {seconds}s (AImageReader queue empty)");
                    }
                }
                return Ok(None);
            }
            return Err(format!("AImageReader_acquireLatestImage -> {}", status.0));
        }
        if image.is_null() {
            return Ok(None);
        }
        if let Ok(mut guard) = EMPTY_ACQUIRE.lock() {
            *guard = None;
        }
        // Every path below drops the guard, which closes the image exactly once.
        let guard = ImageGuard(image);

        // The Burn worker sets `raw_ahb_input` when it can map the camera AHB
        // directly, so the expensive de-stride copy is skipped automatically.
        // The env/file switches stay as a manual opt-in for experiments.
        let skip_cpu = self.raw
            && (crate::ahb_input::raw_ahb_input()
                || crate::runtime_config::RAW_AHB_SKIP_CPU.enabled());
        if skip_cpu {
            let mut width = 0i32;
            let mut height = 0i32;
            let mut candidate: *mut sys::AHardwareBuffer = null_mut();
            let dimensions_ok = unsafe {
                sys::AImage_getWidth(image, &mut width) == sys::media_status_t::AMEDIA_OK
                    && sys::AImage_getHeight(image, &mut height) == sys::media_status_t::AMEDIA_OK
                    && width > 0
                    && height > 0
            };
            let ahb_ok = dimensions_ok
                && image_get_hardware_buffer(image, &mut candidate)
                && Self::direct_ahb_usable(guard.0, width as u32, height as u32, candidate);
            // The Burn worker reads this AHB through `AHardwareBuffer_lock`
            // with `CPU_READ_OFTEN`; skipping the copy for a buffer that was
            // not created with that usage would leave the frame with no host
            // data at all (a black frame) when the lock fails. Only take the
            // zero-copy path when the mapping the runner will ask for is
            // actually permitted, otherwise fall through to the host copy.
            let mut desc: sys::AHardwareBuffer_Desc = unsafe { std::mem::zeroed() };
            if ahb_ok {
                unsafe { sys::AHardwareBuffer_describe(candidate, &mut desc) };
            }
            let cpu_readable = desc.usage
                & sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_CPU_READ_OFTEN.0
                != 0;
            if ahb_ok && cpu_readable {
                unsafe { sys::AHardwareBuffer_acquire(candidate) };
                let tight = (width as usize).saturating_mul(height as usize);
                let padded = (desc.stride as usize).saturating_mul(height as usize);
                let mut ts = 0i64;
                let ts_ok = unsafe { sys::AImage_getTimestamp(image, &mut ts) };
                // No host copy: the pixels live only in the AHB. The binding
                // capacity the worker needs is the padded sample count, which
                // used to ride along as a zero-filled placeholder mapping.
                return Ok(Some(RawFrame::ahb_skip_cpu(
                    width as u32,
                    height as u32,
                    if ts_ok == sys::media_status_t::AMEDIA_OK {
                        ts.max(0) as u64
                    } else {
                        0
                    },
                    padded.max(tight).saturating_mul(2),
                    Some(AhbRef(candidate)),
                )));
            }
        }

        let copied = self.copy_pixels(guard.0);
        let ahb = match copied {
            Ok(ref frame) if self.raw => {
                let mut candidate: *mut sys::AHardwareBuffer = null_mut();
                if image_get_hardware_buffer(image, &mut candidate) {
                    if Self::direct_ahb_usable(guard.0, frame.width, frame.height, candidate) {
                        unsafe { sys::AHardwareBuffer_acquire(candidate) };
                        Some(AhbRef(candidate))
                    } else {
                        None
                    }
                } else {
                    None
                }
            }
            _ => None,
        };

        copied.map(|mut frame| {
            if ahb.is_some() {
                // Same capacity the worker used to derive from the sample
                // count: the packed host copy's byte size.
                frame.ahb_capacity_bytes = frame.data.len().saturating_mul(2);
            }
            frame.ahb = ahb;
            Some(frame)
        })
    }

    /// A media AHB can be bound as MNN input only when its plane is RAW16 with
    /// two-byte samples; row padding is handled by the direct Vulkan shader.
    /// YUV needs 8→16-bit expansion and a Bayer mosaic, so it must keep the
    /// host staging path.
    fn direct_ahb_usable(
        image: *mut sys::AImage,
        width: u32,
        height: u32,
        ahb: *mut sys::AHardwareBuffer,
    ) -> bool {
        if width == 0 || height == 0 {
            return false;
        }
        let mut row_stride = 0i32;
        let mut pixel_stride = 0i32;
        let strides_ok = unsafe {
            sys::AImage_getPlaneRowStride(image, 0, &mut row_stride)
                == sys::media_status_t::AMEDIA_OK
                && sys::AImage_getPlanePixelStride(image, 0, &mut pixel_stride)
                    == sys::media_status_t::AMEDIA_OK
        };
        if !strides_ok || pixel_stride != 2 || row_stride < (width as i32).saturating_mul(2) {
            return false;
        }

        let mut desc: sys::AHardwareBuffer_Desc = unsafe { std::mem::zeroed() };
        unsafe { sys::AHardwareBuffer_describe(ahb, &mut desc) };
        let gpu_sampled =
            sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_GPU_SAMPLED_IMAGE.0;
        desc.format == 0x20
            && desc.usage & gpu_sampled == gpu_sampled
            && desc.width >= width
            && desc.height >= height
            && desc.stride >= width
    }

    /// Read plane 0 into a tightly packed `u16` Bayer buffer.
    ///
    /// RAW16 is a de-stride of little-endian samples. The YUV fallback expands
    /// the 8-bit luma plane into a `GG` mosaic, halving the non-green values so
    /// the demosaic sees a plausible chroma ratio.
    fn copy_pixels(&self, image: *mut sys::AImage) -> CamResult<RawFrame> {
        let mut width = 0i32;
        let mut height = 0i32;
        media_check(
            unsafe { sys::AImage_getWidth(image, &mut width) },
            "AImage_getWidth",
        )?;
        media_check(
            unsafe { sys::AImage_getHeight(image, &mut height) },
            "AImage_getHeight",
        )?;

        let mut data: *mut u8 = null_mut();
        let mut data_len = 0i32;
        media_check(
            unsafe { sys::AImage_getPlaneData(image, 0, &mut data, &mut data_len) },
            "AImage_getPlaneData",
        )?;
        let mut row_stride = 0i32;
        media_check(
            unsafe { sys::AImage_getPlaneRowStride(image, 0, &mut row_stride) },
            "AImage_getPlaneRowStride",
        )?;
        let mut pixel_stride = 0i32;
        media_check(
            unsafe { sys::AImage_getPlanePixelStride(image, 0, &mut pixel_stride) },
            "AImage_getPlanePixelStride",
        )?;
        if data.is_null() || width <= 0 || height <= 0 {
            return Err("image reported a null or empty plane 0".into());
        }

        let w = width as usize;
        let h = height as usize;
        let mut out = MmapVec::<u16>::zeroed(w * h)
            .map_err(|error| format!("frame buffer mmap failed: {error}"))?;

        if self.raw {
            if pixel_stride != 2 {
                return Err(format!("unexpected RAW16 pixel stride {pixel_stride}"));
            }
            let src_stride = (row_stride as usize).max(w * 2);
            for y in 0..h {
                let row = unsafe { (data as *const u8).add(y * src_stride) };
                for x in 0..w {
                    let p = unsafe { row.add(x * 2) };
                    let lo = unsafe { *p } as u16;
                    let hi = unsafe { *p.add(1) } as u16;
                    out[y * w + x] = lo | (hi << 8);
                }
            }
        } else {
            if pixel_stride != 1 {
                return Err(format!("unexpected YUV pixel stride {pixel_stride}"));
            }
            let src_stride = (row_stride as usize).max(w);
            for y in 0..h {
                let row = unsafe { (data as *const u8).add(y * src_stride) };
                for x in 0..w {
                    // 8-bit → 16-bit full scale; 257 is 0xFFFF/0xFF.
                    let v = unsafe { *row.add(x) } as u16 * 257;
                    let is_green = ((x ^ y) & 1) == 0;
                    out[y * w + x] = if is_green { v } else { v / 2 };
                }
            }
        }

        let mut ts = 0i64;
        let ts_ok = unsafe { sys::AImage_getTimestamp(image, &mut ts) };
        Ok(RawFrame {
            timestamp_ns: if ts_ok == sys::media_status_t::AMEDIA_OK {
                ts.max(0) as u64
            } else {
                0
            },
            data: out,
            width: w as u32,
            height: h as u32,
            ahb_capacity_bytes: 0,
            ahb: None,
        })
    }

    /// Release everything created so far, leaving the manager intact.
    fn close_partial(&mut self) {
        if !self.session.is_null() {
            unsafe {
                sys::ACameraCaptureSession_stopRepeating(self.session);
                sys::ACameraCaptureSession_close(self.session);
            }
            self.session = null_mut();
            // Dropped only after the session is closed, so the framework can
            // never fire a callback into freed memory.
            self.capture_callbacks = None;
        }
        if !self.request.is_null() {
            unsafe { sys::ACaptureRequest_free(self.request) };
            self.request = null_mut();
        }
        if !self.output_container.is_null() {
            unsafe { sys::ACaptureSessionOutputContainer_free(self.output_container) };
            self.output_container = null_mut();
        }
        if !self.session_output.is_null() {
            unsafe { sys::ACaptureSessionOutput_free(self.session_output) };
            self.session_output = null_mut();
        }
        if !self.output_target.is_null() {
            unsafe { sys::ACameraOutputTarget_free(self.output_target) };
            self.output_target = null_mut();
        }
        if !self.reader.is_null() {
            unsafe { sys::AImageReader_delete(self.reader) };
            self.reader = null_mut();
        }
        if !self.device.is_null() {
            unsafe { sys::ACameraDevice_close(self.device) };
            self.device = null_mut();
        }
    }
}

impl Drop for CameraSession {
    fn drop(&mut self) {
        self.close_partial();
        if !self.manager.is_null() {
            unsafe { sys::ACameraManager_delete(self.manager) };
            self.manager = null_mut();
        }
    }
}

/// Sort the advertised RAW16 sizes best-first: largest area whose longest edge
/// fits [`MAX_RAW_DIM`] comes first, so a 50 MP sensor costs 1080p rather than
/// 50 MP while a 720p sensor keeps its native size.
///
/// `available` is the camera's advertised list. When the camera publishes
/// nothing usable, the active array clipped to [`MAX_RAW_DIM`] is the only
/// candidate (every camera in the wild accepts its own active array).
pub fn capture_size_candidates(
    active_width: i32,
    active_height: i32,
    available: &[CaptureSize],
) -> Vec<CaptureSize> {
    if available.is_empty() {
        return vec![fit_to_limit(CaptureSize::even(active_width, active_height))];
    }

    let mut fitting: Vec<CaptureSize> = available
        .iter()
        .copied()
        .filter(|s| s.longest_edge() <= MAX_RAW_DIM)
        .collect();
    // Largest first; ties keep the advertised order so the result is stable.
    fitting.sort_by_key(|s| -s.area());

    if fitting.is_empty() {
        // Every advertised size exceeds the budget. Return them *smallest
        // first*, and never invent a geometry.
        //
        // `ACAMERA_SCALER_AVAILABLE_STREAM_CONFIGURATIONS` is exhaustive: a
        // streamer accepts those geometries and nothing else. Inventing
        // `1920x1436` from the advertised `2592x1940` therefore cannot succeed
        // — on this device it was rejected by
        // `ACameraDevice_createCaptureSession` with status -10000 (UNKNOWN),
        // which dropped the whole capture to YUV. Overshooting the
        // `MAX_RAW_DIM` budget is the lesser evil: the ISP chain is built from
        // the real capture geometry, so only a sensor whose *smallest* RAW16
        // stream is still larger pays for it.
        let mut all: Vec<CaptureSize> = available.to_vec();
        all.sort_by_key(|s| s.area());
        return all;
    }
    fitting
}

// ── NDK callbacks ───────────────────────────────────────────────────────
// These fire on framework-owned threads and only log + raise a flag, so they
// touch no state shared with the app loop and need no locking.

unsafe extern "C" fn on_device_disconnected(_ctx: *mut c_void, _device: *mut sys::ACameraDevice) {
    log::warn!("ACameraDevice: disconnected");
    FATAL_CAMERA_ERROR.store(true, Ordering::Release);
}

unsafe extern "C" fn on_device_error(
    _ctx: *mut c_void,
    _device: *mut sys::ACameraDevice,
    error: i32,
) {
    let last = LAST_FRAME_MS.load(Ordering::Relaxed);
    log::error!(
        "ACameraDevice: error {} ({}), last frame presented {} ms ago",
        error,
        camera_error_name(error),
        crate::crashlog::now_millis().saturating_sub(last)
    );
    FATAL_CAMERA_ERROR.store(true, Ordering::Release);
    crate::crashlog::write_line(
        "ERROR",
        "camera",
        &format!(
            "on_device_error received error={error} ({}); FATAL_CAMERA_ERROR set",
            camera_error_name(error)
        ),
    );
}

unsafe extern "C" fn on_session_closed(_ctx: *mut c_void, _s: *mut sys::ACameraCaptureSession) {
    log::warn!("ACameraCaptureSession: closed");
}

unsafe extern "C" fn on_session_ready(_ctx: *mut c_void, _s: *mut sys::ACameraCaptureSession) {
    log::info!("ACameraCaptureSession: ready");
}

unsafe extern "C" fn on_session_active(_ctx: *mut c_void, _s: *mut sys::ACameraCaptureSession) {
    log::info!("ACameraCaptureSession: active");
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cfa_maps_to_isp_bayer_codes() {
        assert_eq!(cfa_to_bayer(0), RGGB);
        assert_eq!(cfa_to_bayer(1), GRBG);
        assert_eq!(cfa_to_bayer(2), GBRG);
        assert_eq!(cfa_to_bayer(3), BGGR);
    }

    #[test]
    fn cfa_falls_back_to_bggr() {
        // 4 = RGB filter array; anything unknown must still be in range.
        for cfa in [4, 5, 99, -1] {
            assert_eq!(cfa_to_bayer(cfa), BGGR);
        }
    }

    fn size(w: i32, h: i32) -> CaptureSize {
        CaptureSize {
            width: w,
            height: h,
        }
    }

    #[test]
    fn capture_size_is_forced_even() {
        // Odd edges cannot carry a complete 2×2 Bayer quad.
        assert_eq!(CaptureSize::even(1921, 1441), size(1920, 1440));
        assert_eq!(CaptureSize::even(1, 1), size(2, 2));
        assert_eq!(CaptureSize::even(-5, 0), size(2, 2));
    }

    #[test]
    fn prefers_largest_advertised_size_within_budget() {
        // A 50 MP sensor advertises far more than the capture budget allows;
        // the biggest that fits must win, not the sensor's full array.
        let advertised = [
            size(4000, 3000),
            size(1920, 1080),
            size(1280, 720),
            size(640, 480),
        ];
        assert_eq!(
            capture_size_candidates(4000, 3000, &advertised)[0],
            size(1920, 1080)
        );
    }

    #[test]
    fn keeps_native_size_when_camera_is_small() {
        let advertised = [size(1280, 720), size(640, 480)];
        assert_eq!(
            capture_size_candidates(1280, 720, &advertised)[0],
            size(1280, 720)
        );
    }

    #[test]
    fn candidates_are_sorted_largest_first_and_bounded() {
        let advertised = [
            size(640, 480),
            size(3840, 2160),
            size(1920, 1080),
            size(1280, 720),
        ];
        let got = capture_size_candidates(3840, 2160, &advertised);
        // 3840x2160 exceeds MAX_RAW_DIM, so it is dropped — not scaled.
        assert_eq!(got, vec![size(1920, 1080), size(1280, 720), size(640, 480)]);
        assert!(got.iter().all(|s| s.longest_edge() <= MAX_RAW_DIM));
    }

    #[test]
    fn reader_has_headroom_for_host_staging() {
        // The fused fp32 path stages ~190 ms per frame on devices where the
        // camera AHB cannot be imported. Fewer slots starve the producer and
        // surface as ERROR_CAMERA_DEVICE after a few minutes.
        const {
            assert!(
                super::MAX_IMAGES >= 6,
                "image reader must keep enough slots for a stalled consumer"
            );
        }
    }

    #[test]
    fn falls_back_to_active_array_when_unadvertised() {
        // No configuration list: trust the active array, scaled to the budget.
        let got = capture_size_candidates(4000, 3000, &[]);
        assert_eq!(got.len(), 1);
        assert_eq!(got[0].longest_edge(), MAX_RAW_DIM);
        // Aspect ratio is preserved within rounding.
        let aspect = f64::from(got[0].width) / f64::from(got[0].height);
        assert!(
            (aspect - 4.0 / 3.0).abs() < 0.01,
            "aspect drifted: {aspect}"
        );
    }

    #[test]
    fn oversize_only_list_returns_advertised_sizes_smallest_first() {
        // Every advertised size is above the budget. The candidates must still
        // be geometries the camera actually advertises — a scaled invention
        // like 1920x1436 is not streamable and `createCaptureSession` rejects
        // it outright.
        let advertised = [size(4000, 3000), size(2592, 1940)];
        let got = capture_size_candidates(2592, 1940, &advertised);
        assert_eq!(got, vec![size(2592, 1940), size(4000, 3000)]);
        assert!(
            got.iter().all(|s| advertised.contains(s)),
            "every candidate must be an advertised geometry, got {got:?}"
        );
    }
}
