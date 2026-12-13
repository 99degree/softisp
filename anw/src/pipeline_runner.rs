//! Two-worker ISP pipeline.
//!
//! `DualGpuEngine::process()` is a round-robin selector, not a pipeline: it
//! waits for engine A to finish before engine B starts, so the second engine
//! only doubled session memory. This module drives one engine per worker
//! thread instead. Camera capture is serialized behind a mutex; each finished
//! frame carries a sequence number assigned at capture time, and the
//! presenting thread reorders results before blitting them. Presentation and
//! window lifetime stay on the main thread — `ANativeWindow` is not touched
//! from a worker.

use std::collections::BTreeMap;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

#[cfg(feature = "direct_vulkan")]
use cam_isp::direct_vulkan::DirectVulkanEngine;
use cam_isp::engine::{IspEngine, PrepareParams};
use cam_isp::mnnengine::{MnnEngine, PreparedFrame};

use crate::ahb_input::AhbInputSlot;
use crate::ahb_output::{self, AhbOutputSlot, AhbView};
use crate::app::{raw_stats, raw_to_grayscale_bgra, FrameKind, RawStats};
use crate::camera::{CameraSession, RawFrame};
use crate::pipeline::PipelineConfig;
use crate::proximity::{SensorReading, SensorSource, WarpStabilizer};

/// Cloneable cancellation signal shared with code outside the workers.
#[derive(Clone, Debug)]
pub struct PipelineHandle {
    stop: Arc<AtomicBool>,
}

impl PipelineHandle {
    pub(crate) fn new(stop: Arc<AtomicBool>) -> Self {
        Self { stop }
    }

    /// Request cancellation. Repeated calls have no additional effect.
    pub fn cancel(&self) {
        self.stop.store(true, Ordering::Release);
    }

    /// Whether cancellation has been requested.
    pub fn is_cancelled(&self) -> bool {
        self.stop.load(Ordering::Acquire)
    }
}

/// One finished frame, handed back to the presenting thread.
pub(crate) struct Done {
    pub(crate) seq: u64,
    pub(crate) worker: usize,
    pub(crate) raw: RawStats,
    /// Monotonic timestamp (ns) when the frame was captured from the camera.
    pub(crate) t_capture_ns: u64,
    /// Monotonic timestamp (ns) when staging finished.
    pub(crate) t_stage_ns: u64,
    /// Monotonic timestamp (ns) when MNN prepare finished.
    pub(crate) t_mnn_prepare_ns: u64,
    /// Monotonic timestamp (ns) when MNN inference finished.
    pub(crate) t_mnn_inference_ns: u64,
    /// Monotonic timestamp (ns) when MNN output finished.
    pub(crate) t_mnn_output_ns: u64,
    /// ISP failure. Reported without stalling the reorder queue: the sequence
    /// is consumed so later frames are not held behind a failed one.
    pub(crate) error: Option<String>,
    pub(crate) data: Vec<u8>,
    /// The worker already presented this frame (wgpu surface); the app must
    /// not present it again.
    pub(crate) presented: bool,
    /// Presenter-facing view of an AHB-backed output. When `Some`, `data` is
    /// empty and the pixels live in this view's mapping.
    pub(crate) ahb: Option<AhbView>,
    pub(crate) width: u32,
    pub(crate) height: u32,
    pub(crate) kind: FrameKind,
}

/// Owns the camera, the two pinned engines, and the reorder queue.
///
/// Dropping the runner signals both workers and joins them, so engines are
/// never torn down while a `process()` call is in flight.
pub(crate) struct PipelineRunner {
    camera: Arc<Mutex<Option<CameraSession>>>,
    handle: PipelineHandle,
    show_raw: Arc<AtomicBool>,
    ahb_present: Arc<AtomicBool>,
    rx: Receiver<Done>,
    workers: Vec<JoinHandle<()>>,
    next_to_present: u64,
    pending: BTreeMap<u64, Done>,
}

/// State shared by both workers. Bundled so `worker_loop` stays below the
/// clippy argument limit without weakening any of the ownership guarantees.
struct WorkerShared {
    camera: Arc<Mutex<Option<CameraSession>>>,
    stop: Arc<AtomicBool>,
    seq: Arc<AtomicU64>,
    show_raw: Arc<AtomicBool>,
    /// Whether the presenter can consume an AHB directly (Path B). When it
    /// falls back to a CPU blit, the AHB's CPU mapping is the only way to read
    /// the pixels and it is not coherent with the GPU's writes, so workers
    /// must return host copies instead.
    ahb_present: Arc<AtomicBool>,
    config: PipelineConfig,
    tx: Sender<Done>,
}

impl WorkerShared {
    fn clone_for_worker(&self) -> Self {
        Self {
            camera: Arc::clone(&self.camera),
            stop: Arc::clone(&self.stop),
            seq: Arc::clone(&self.seq),
            show_raw: Arc::clone(&self.show_raw),
            ahb_present: Arc::clone(&self.ahb_present),
            config: self.config,
            tx: self.tx.clone(),
        }
    }
}

impl PipelineRunner {
    /// Start one worker per engine. `camera` may be `None` on first launch
    /// while permission is pending; `set_camera` installs it later.
    pub(crate) fn new(
        camera: Option<CameraSession>,
        engines: [Box<dyn IspEngine>; 2],
        config: PipelineConfig,
        show_raw: Arc<AtomicBool>,
    ) -> Self {
        ahb_output::log_switch_state();
        let camera = Arc::new(Mutex::new(camera));
        let handle = PipelineHandle::new(Arc::new(AtomicBool::new(false)));
        let seq = Arc::new(AtomicU64::new(0));
        let ahb_present = Arc::new(AtomicBool::new(false));
        let (tx, rx) = mpsc::channel();
        let shared = WorkerShared {
            camera: Arc::clone(&camera),
            stop: Arc::clone(&handle.stop),
            seq,
            show_raw: Arc::clone(&show_raw),
            ahb_present: Arc::clone(&ahb_present),
            config,
            tx,
        };

        let workers = engines
            .into_iter()
            .enumerate()
            .map(|(i, engine)| {
                let shared = shared.clone_for_worker();
                thread::Builder::new()
                    .name(format!("isp-worker-{i}"))
                    .spawn(move || worker_loop(i, engine, shared))
                    .expect("spawn ISP worker")
            })
            .collect();

        Self {
            camera,
            handle,
            show_raw,
            ahb_present,
            rx,
            workers,
            next_to_present: 0,
            pending: BTreeMap::new(),
        }
    }

    /// Shared AHB presentation switch. The owner sets it when it knows whether
    /// the window can display a GPU-written AHB without a CPU read (Path B).
    pub(crate) fn ahb_present(&self) -> Arc<AtomicBool> {
        Arc::clone(&self.ahb_present)
    }

    /// Install (or replace) the camera session. Palette probe on the main
    /// thread calls this once permission has been granted.
    pub(crate) fn set_camera(&self, camera: CameraSession) {
        *self.camera.lock().unwrap() = Some(camera);
    }

    /// Drop the current session after a fatal camera callback.
    ///
    /// Workers hold the mutex only for the duration of `next_frame()`, so this
    /// waits for an in-flight capture to finish and then leaves both workers
    /// idle until `set_camera()` installs a fresh device.
    pub(crate) fn clear_camera(&self) {
        *self.camera.lock().unwrap() = None;
    }

    pub(crate) fn has_camera(&self) -> bool {
        self.camera.lock().unwrap().is_some()
    }

    /// Toggle the debug raw-grayscale preview without restarting workers.
    pub(crate) fn set_show_raw(&self, value: bool) {
        self.show_raw.store(value, Ordering::Relaxed);
    }

    /// Return a cloneable handle for external cancellation.
    pub(crate) fn handle(&self) -> PipelineHandle {
        self.handle.clone()
    }

    /// Stop the pipeline and release camera/engine/frame resources.
    ///
    /// Workers finish the frame already in flight, then exit. Joining drops the
    /// engine (and any staged tensor guards) on the worker thread before the
    /// camera session is cleared here. Repeated calls are harmless.
    pub(crate) fn cancel(&mut self) {
        self.handle.cancel();
        for worker in self.workers.drain(..) {
            let _ = worker.join();
        }
        while self.rx.try_recv().is_ok() {}
        self.pending.clear();
        *self.camera.lock().unwrap() = None;
    }

    /// Return the next completed frame in capture order, if one is ready.
    ///
    /// A worker that finishes second is buffered until its predecessor
    /// arrives, so the surface never shows frame N+1 before N.
    /// Frames currently held in the reorder queue. A growing count means the
    /// presenter cannot keep up with the workers and the camera reader will
    /// eventually starve.
    pub(crate) fn pending_len(&self) -> usize {
        self.pending.len()
    }

    pub(crate) fn poll(&mut self) -> Option<Done> {
        while let Ok(done) = self.rx.try_recv() {
            self.pending.insert(done.seq, done);
        }
        match self.pending.remove(&self.next_to_present) {
            Some(done) => {
                self.next_to_present += 1;
                Some(done)
            }
            None => None,
        }
    }
}

impl Drop for PipelineRunner {
    fn drop(&mut self) {
        self.cancel();
    }
}

/// Body of one pinned worker. At most one frame is in flight per worker, so
/// the result channel is naturally bounded to two entries.
/// Whether the camera AHB is kept away from the MNN frame input.
///
/// The import is opt-in. `run_prepared` warns that an input AHB's acquire fence
/// is not waited yet, and both run helpers skip the host→device upload whenever
/// the input tensor is AHardwareBuffer-backed. The GPU then reads the imported
/// buffer while the camera/ISP may still be writing it, and the fused chain
/// infers on zeros — a black preview over a perfectly healthy host copy. That
/// copy is already staged (`RawFrame::data_bytes`), so the upload is the
/// correct source and costs one 10 MB transfer per frame.
///
/// `SOFTISP_INPUT_AHB=1` (or `/sdcard/download/softisp-input-ahb-on`) turns the
/// import back on for experiments; the `_OFF` switch always wins.
fn input_ahb_disabled(opt_in: bool, opt_out: bool) -> bool {
    opt_out || !opt_in
}

fn worker_loop(worker: usize, engine: Box<dyn IspEngine>, shared: WorkerShared) {
    let WorkerShared {
        camera,
        stop,
        seq,
        show_raw,
        ahb_present,
        config,
        tx,
    } = shared;
    let mnn = engine.as_any().downcast_ref::<MnnEngine>();
    #[cfg(feature = "burn")]
    let burn_active = engine
        .as_any()
        .downcast_ref::<cam_burn::BurnEngine>()
        .is_some();
    #[cfg(not(feature = "burn"))]
    let burn_active = false;
    // wgpu-backed Burn engine: its device can import the output AHB, so the
    // display pack runs on the GPU straight into the buffer the presenter
    // reads (no readback, no CPU blit).
    #[cfg(feature = "burn-wgpu")]
    let burn_wgpu_engine = engine
        .as_any()
        .downcast_ref::<cam_burn::BurnEngine>()
        .filter(|engine| engine.wgpu_setup().is_some());
    #[cfg(feature = "burn-wgpu")]
    let mut gpu_ahb: Option<GpuAhbTarget> = None;
    // Escape hatch for field debugging: force the CPU output window even
    // when the AHB import works. `SOFTISP_BURN_GPU_AHB_OFF` or the marker file.
    #[cfg(feature = "burn-wgpu")]
    let mut gpu_ahb_disabled = std::env::var_os("SOFTISP_BURN_GPU_AHB_OFF").is_some()
        || std::path::Path::new("/sdcard/download/softisp-burn-gpu-ahb-off").exists();
    // Input counterpart: de-interleave the camera AHB into Burn's input tensor
    // on the GPU. Same off switches, `-input-` in the name.
    #[cfg(feature = "burn-wgpu")]
    let mut gpu_input: Option<crate::wgpu_input::DeinterleavePipeline> = None;
    #[cfg(feature = "burn-wgpu")]
    let mut gpu_input_disabled = std::env::var_os("SOFTISP_BURN_GPU_INPUT_OFF").is_some()
        || std::path::Path::new("/sdcard/download/softisp-burn-gpu-input-off").exists();
    #[cfg(feature = "burn-wgpu")]
    let mut gpu_input_warned = false;
    #[cfg(feature = "direct_vulkan")]
    let direct = engine.as_any().downcast_ref::<DirectVulkanEngine>();
    #[cfg(feature = "direct_vulkan")]
    let direct_active = direct.is_some();
    #[cfg(not(feature = "direct_vulkan"))]
    let direct_active = false;
    #[cfg(feature = "direct_vulkan")]
    let direct_fd_input = direct.is_some_and(|engine| engine.supports_dma_buf());
    #[cfg(not(feature = "direct_vulkan"))]
    let direct_fd_input = false;
    #[cfg(feature = "direct_vulkan")]
    let uses_ahb = mnn.is_some() || burn_active || direct.is_some();
    #[cfg(not(feature = "direct_vulkan"))]
    let uses_ahb = mnn.is_some() || burn_active;
    let input_ahb_off = input_ahb_disabled(
        std::env::var_os("SOFTISP_INPUT_AHB").is_some()
            || std::path::Path::new("/sdcard/download/softisp-input-ahb-on").exists(),
        std::env::var_os("SOFTISP_INPUT_AHB_OFF").is_some()
            || std::path::Path::new("/sdcard/download/softisp-input-ahb-off").exists(),
    );
    // Burn can read the camera AHB through a CPU mapping, so capture may skip
    // its de-stride copy. Cleared again below if a lock ever fails.
    crate::ahb_input::set_raw_ahb_input(burn_active && !input_ahb_off);
    // Proximity-gated gyro/IMU stabilization for the warp block. Opt-in: it
    // builds a full-resolution `[1, H, W, 2]` grid per frame, which is only
    // worth paying for when the warp block is actually in the chain.
    let eis_enabled = std::env::var_os("SOFTISP_EIS").is_some()
        || std::path::Path::new("/sdcard/download/softisp-eis-on").exists();
    let sensor = if eis_enabled {
        SensorSource::open()
    } else {
        None
    };
    let mut stabilizer = WarpStabilizer::new();
    let mut reading = SensorReading::default();
    // Active input configuration for this worker, logged once up front: every
    // frame in the loop below is gated on these flags.
    log::info!(
        "worker {worker}: config input_ahb={} dma_buf={} direct={} mnn={}",
        !input_ahb_off || direct_active,
        direct_fd_input,
        direct_active,
        mnn.is_some()
    );
    let mut geometry: Option<(u32, u32)> = None;
    let mut prepared: Option<PreparedFrame<'_>> = None;
    let mut ahb_slot: Option<AhbOutputSlot> = None;
    let mut input_ahb_slot: Option<AhbInputSlot> = None;
    let mut ahb_wanted_last = false;
    // Latched from the first camera frame: RAW16 camera AHBs cannot back the
    // packed-int32 MNN input, so the MNN worker must not offer one. Direct
    // Vulkan has its own RAW16 shader and keeps the AHB.
    let mut mnn_input_ahb_ok = true;
    // Capture diagnostics: both the empty and the error arm of the capture
    // match swallow their outcome, so a frame source that dies would
    // otherwise leave no trace in the log at all.
    let mut frames_captured: u64 = 0;
    let mut empty_polls: u64 = 0;
    let mut capture_errors: u64 = 0;
    let mut camera_lock_warned = false;

    while !stop.load(Ordering::Acquire) {
        // The AHB output only pays off when the presenter hands the buffer to
        // the compositor (Path B). A CPU blit reads the AHB through its CPU
        // mapping, which does not observe the GPU's writes, so a frame staged
        // into an AHB would present black. Direct Vulkan writes its own AHB
        // and is unaffected.
        // The surface path presents the window swapchain directly, so it
        // needs no AHB slot at all (a bound AHB would force the host output
        // path and starve the surface).
        #[cfg(feature = "burn-wgpu")]
        let surface_frame = burn_wgpu_engine.is_some() && crate::wgpu_present::enabled();
        #[cfg(not(feature = "burn-wgpu"))]
        let surface_frame = false;
        let ahb_wanted = ahb_output::output_ahb_enabled()
            && uses_ahb
            && !surface_frame
            && (mnn.is_none() || ahb_present.load(Ordering::Acquire));
        if ahb_wanted != ahb_wanted_last {
            // A prepared frame captured the previous binding mode; reusing it
            // would pair an AHB-bound run with a host-bound prepare (or the
            // reverse) and could leave the slot busy forever.
            prepared = None;
            ahb_wanted_last = ahb_wanted;
            log::info!(
                "worker {worker}: output AHB {} (presenter {})",
                if ahb_wanted { "on" } else { "off" },
                if ahb_present.load(Ordering::Acquire) {
                    "consumes AHB"
                } else {
                    "uses CPU blit"
                }
            );
        }
        if !ahb_wanted && ahb_slot.is_some() {
            ahb_slot = None;
        }
        // One AHB per worker, allocated once the geometry is known and reused
        // for the session lifetime. Rebinding would leave MNN's imported
        // VkBuffer pointing at the old buffer, so a size change drops and
        // recreates the slot (and invalidates any staged prepare).
        if ahb_wanted {
            if let Some((w, h)) = geometry {
                let stale = ahb_slot
                    .as_ref()
                    .is_none_or(|s| s.width() != w || s.height() != h);
                if stale {
                    #[cfg(feature = "direct_vulkan")]
                    let created =
                        if direct_active && mnn.is_none() && crate::ahb_display::available() {
                            AhbOutputSlot::new_graphics(w, h, 0)
                        } else {
                            AhbOutputSlot::new(w, h, 0)
                        };
                    #[cfg(not(feature = "direct_vulkan"))]
                    let created = AhbOutputSlot::new(w, h, 0);
                    match created {
                        Ok(slot) => {
                            ahb_slot = Some(slot);
                            prepared = None;
                        }
                        Err(e) => log::warn!("AHB output slot unavailable: {e}"),
                    }
                }
            }
        }

        // MNN caches the imported AHB for a tensor/geometry, so the input slot
        // must stay stable until the geometry changes. A new slot invalidates
        // the prepared session; the binding is reinstalled before its resize.
        //
        // The camera AHB import is opt-in for MNN because its acquire fence is
        // not waited and MNN skips the host upload when the input tensor is
        // AHB-backed (9e9f67ba), inferring on zeros. The direct Vulkan worker
        // is exempt: its engine has no host input path at all — `process`
        // requires `input_ahb` — so gating it on the MNN switch left
        // `input_ahb_slot` permanently None and the warmup guard below
        // dropped every captured frame at debug level.
        let input_ahb_ok = (!input_ahb_off || direct_active) && (mnn.is_none() || mnn_input_ahb_ok);
        if uses_ahb && input_ahb_ok {
            if let Some((w, h)) = geometry {
                let stale = input_ahb_slot
                    .as_ref()
                    .is_none_or(|slot| !slot.matches(w, h));
                if stale {
                    match AhbInputSlot::new(w, h, 0) {
                        Ok(slot) => {
                            input_ahb_slot = Some(slot);
                            prepared = None;
                        }
                        Err(e) => {
                            input_ahb_slot = None;
                            log::warn!("AHB input slot unavailable: {e}; using host staging");
                        }
                    }
                }
            }
        }

        // Prep the next frame while the camera is still filling its buffer.
        // The controller already holds the values this frame will consume, so
        // no sensor pixels are needed for the tensor uploads or session resize.
        if prepared.is_none() {
            if let (Some(mnn), Some((w, h))) = (mnn, geometry) {
                let mut prepare_params = config.params(w, h, &[], 0);
                if let Some(slot) = input_ahb_slot.as_ref().filter(|s| s.matches(w, h)) {
                    let (binding, buf) = slot.buffers();
                    prepare_params.input_buffer = Some(buf);
                    prepare_params.input_ahb = Some(binding);
                }
                if let Some(slot) = ahb_slot.as_ref() {
                    let (binding, buf) = slot.buffers();
                    prepare_params.output_buffer = Some(buf);
                    prepare_params.output_ahb = Some(binding);
                }
                let prep_t0 = Instant::now();
                prepared = mnn.prepare(&prepare_params).ok();
                let _ = prep_t0.elapsed().as_nanos() as u64; // engine-internal timing in PreparedMeta
            }
        }
        if stop.load(Ordering::Acquire) {
            break;
        }

        let capture_t0 = Instant::now();
        let captured = {
            let guard = camera.lock().unwrap();
            match guard.as_ref() {
                Some(cam) => cam.next_frame(),
                None => Ok(None),
            }
        };
        // The camera mutex is held for the whole capture, including the pixel
        // copy, so this is the one measurement that says whether the render
        // loop is waiting behind it.
        let capture_ms = capture_t0.elapsed().as_millis();
        if capture_ms >= 250 {
            log::warn!("worker {worker}: capture held the camera lock for {capture_ms}ms");
        }
        if stop.load(Ordering::Acquire) {
            break;
        }

        let frame: RawFrame = match captured {
            Ok(Some(frame)) => {
                frames_captured += 1;
                if frames_captured == 1 || frames_captured.is_multiple_of(100) {
                    log::info!(
                        "worker {worker}: captured frame {frames_captured} ({}x{})",
                        frame.width,
                        frame.height
                    );
                }
                frame
            }
            Ok(None) => {
                empty_polls += 1;
                if empty_polls.is_multiple_of(1000) {
                    log::info!("worker {worker}: {empty_polls} polls with no frame");
                }
                if stop.load(Ordering::Acquire) {
                    break;
                }
                thread::sleep(Duration::from_millis(2));
                continue;
            }
            Err(e) => {
                capture_errors += 1;
                if capture_errors <= 3 || capture_errors.is_multiple_of(1000) {
                    log::warn!("worker {worker}: next_frame error x{capture_errors}: {e}");
                }
                if stop.load(Ordering::Acquire) {
                    break;
                }
                thread::sleep(Duration::from_millis(5));
                continue;
            }
        };
        geometry = Some((frame.width, frame.height));
        // The three worker phases must be exclusive or the log's "frame took"
        // sums the same milliseconds two or three times: capture used to
        // include staging and inference, staging included inference.
        let capture_ns = capture_t0.elapsed().as_nanos() as u64;

        // RAW16 camera buffers are padded and the MNN Vulkan backend rejects
        // them as the packed-int32 input; a rejected rebind leaves the session
        // input unusable, so the MNN worker stays on the host upload. Direct
        // Vulkan reads RAW16 AHBs with its own strided shader and is exempt.
        if mnn.is_some() && mnn_input_ahb_ok {
            if let Some(ahb) = frame.ahb.as_ref() {
                if !mnn_input_ahb_supported(ahb_format(ahb.ptr())) {
                    mnn_input_ahb_ok = false;
                    input_ahb_slot = None;
                    prepared = None;
                    log::warn!(
                        "camera AHB is RAW16; MNN input stays on host upload \
                         (direct Vulkan keeps its AHB path)"
                    );
                }
            }
        }
        // Re-evaluated: this frame's AHB may have latched `mnn_input_ahb_ok`
        // above. Direct stays exempt from the MNN-oriented opt-out for the
        // same reason as the slot creation — the camera fd binding is the
        // only input `DirectVulkanEngine::process` accepts.
        let input_ahb_ok = (!input_ahb_off || direct_active) && (mnn.is_none() || mnn_input_ahb_ok);

        #[cfg(feature = "direct_vulkan")]
        if direct_active && mnn.is_none() && (input_ahb_slot.is_none() || ahb_slot.is_none()) {
            if let Some(slot) = ahb_slot.as_ref() {
                slot.mark_free();
            }
            log::debug!("direct Vulkan waiting for AHB slots; dropping warmup frame");
            continue;
        }

        // Assigned under the camera lock above, so sequence order == capture
        // order even though the two workers finish in either order. Every
        // assigned sequence must reach the presenter: skipping one would stall
        // `PipelineRunner::poll()` forever at that missing sequence.
        let s = seq.fetch_add(1, Ordering::SeqCst);
        let raw = raw_stats(&frame.data);

        let stage_t0 = Instant::now();
        // On dma_buf-capable drivers the camera AHB fd is imported straight
        // into Vulkan and the shader follows its row stride. Drivers without
        // that extension still need the stable BLOB input slot and its single
        // de-stride copy.
        // Burn consumes the camera AHB through a CPU mapping (locked below),
        // so it keeps the handle instead of dropping to the host copy.
        let camera_ahb = if !input_ahb_ok || (direct_active && !direct_fd_input) {
            None
        } else {
            frame.ahb.as_ref().map(|ahb| ahb.ptr())
        };
        // The `u16` samples are already little-endian bytes in memory; expose
        // them without a second widening pass. A camera AHB is bound directly
        // to MNN, so this slice is only the fallback upload source.
        let host_bytes = frame.data_bytes();
        let (staged, pooled_ahb_staged) = if camera_ahb.is_some() {
            (host_bytes, false)
        } else if uses_ahb {
            match input_ahb_slot
                .as_ref()
                .filter(|slot| slot.matches(frame.width, frame.height))
            {
                Some(slot) => match slot.stage(&frame) {
                    Ok(()) => (slot.bytes(), true),
                    Err(e) => {
                        log::warn!("input AHB staging failed: {e}; using host staging");
                        (host_bytes, false)
                    }
                },
                None => (host_bytes, false),
            }
        } else {
            (host_bytes, false)
        };

        let mut engine_inference_ns = 0u64;
        let mut stage_ns = 0u64;
        // Holds the camera AHB CPU mapping for exactly one inference. Dropping
        // it unlocks the buffer on every exit path.
        let mut input_lock: Option<CameraAhbLock> = None;
        #[cfg(feature = "burn-wgpu")]
        let mut gpu_ahb_written = false;
        // The worker presented the frame through the window surface.
        #[allow(unused_mut)]
        let mut surface_presented = false;
        // The Burn engine wrote this frame into the caller's AHB (GPU pack, or
        // the CPU window fallback), so the presenter must consume the handle -
        // the same signal MNN raises through `external_data`.
        #[cfg(feature = "burn")]
        let mut burn_ahb_written = false;
        // Whether this frame marked the output AHB slot busy.
        let mut ahb_bound = false;
        // Whether the AHB CPU window is open (CPU-written frame).
        let mut cpu_window_open = false;
        let (data, width, height, kind, error) = if show_raw.load(Ordering::Relaxed) {
            prepared = None;
            (
                raw_to_grayscale_bgra(&frame),
                frame.width,
                frame.height,
                FrameKind::Bgra,
                None,
            )
        } else {
            let mut params = config.params(frame.width, frame.height, staged, frame.timestamp_ns);
            if let Some(sensor) = sensor.as_ref() {
                sensor.poll(&mut reading);
                let accel = reading.accel.last().map(|&(_, a)| a);
                reading.accel.clear();
                for gyro in reading.gyro.drain(..) {
                    stabilizer.push_imu(gyro, accel);
                }
                stabilizer.update_proximity(reading.proximity.take());
                // Focal length ≈ frame width (≈ 1 rad horizontal FOV); a
                // calibrated value would only scale the pixel shift.
                let focal = frame.width as f32;
                if let Some(grid) =
                    stabilizer.update(frame.timestamp_ns as i64, focal, frame.width, frame.height)
                {
                    params.warp_grid = Some(grid);
                }
            }
            if let Some(ahb) = camera_ahb {
                if burn_active {
                    #[cfg(feature = "burn-wgpu")]
                    let mut gpu_input_used = false;
                    #[cfg(not(feature = "burn-wgpu"))]
                    let gpu_input_used = false;
                    // Import the camera AHB into wgpu and let Burn's
                    // de-interleave pass fill the persistent input tensor on
                    // the GPU. Falls back to the CPU mapping below.
                    #[cfg(feature = "burn-wgpu")]
                    if !gpu_input_disabled {
                        if let Some(engine) = burn_wgpu_engine {
                            if let Some(setup) = engine.wgpu_setup() {
                                let mut desc: ndk_sys::AHardwareBuffer_Desc =
                                    unsafe { std::mem::zeroed() };
                                unsafe { ndk_sys::AHardwareBuffer_describe(ahb, &mut desc) };
                                // `desc.stride` is in pixels for RAW16.
                                let row_stride = desc.stride.max(frame.width) as usize * 2;
                                let size = row_stride.saturating_mul(frame.height as usize);
                                if size > 0 {
                                    match unsafe {
                                        crate::wgpu_ahb::import_ahb_buffer(
                                            &setup.device,
                                            ahb,
                                            size as u64,
                                        )
                                    } {
                                        Ok(buffer) => {
                                            match engine.begin_gpu_input(frame.width, frame.height)
                                            {
                                                Ok(dst) => {
                                                    let (dst_offset, dst_size) =
                                                        (dst.offset, dst.size);
                                                    // SAFETY: cam-burn handed
                                                    // over one boxed buffer
                                                    // clone; reclaim it once.
                                                    let dst = unsafe {
                                                        *Box::from_raw(dst.raw as *mut wgpu::Buffer)
                                                    };
                                                    let pass =
                                                        gpu_input.get_or_insert_with(|| {
                                                            crate::wgpu_input::DeinterleavePipeline::new(
                                                                &setup.device,
                                                            )
                                                        });
                                                    match pass.deinterleave(
                                                        &setup.device,
                                                        &setup.queue,
                                                        &buffer,
                                                        size as u64,
                                                        &dst,
                                                        dst_offset,
                                                        dst_size,
                                                        frame.width,
                                                        frame.height,
                                                        row_stride as u32,
                                                    ) {
                                                        Ok(()) => gpu_input_used = true,
                                                        Err(e) => {
                                                            engine.cancel_gpu_input();
                                                            if !gpu_input_warned {
                                                                gpu_input_warned = true;
                                                                log::warn!(
                                                                    "AHB GPU input pass failed: {e}; using the CPU mapping"
                                                                );
                                                            }
                                                        }
                                                    }
                                                }
                                                Err(e) => {
                                                    if !gpu_input_warned {
                                                        gpu_input_warned = true;
                                                        log::warn!(
                                                            "AHB GPU input tensor unavailable: {e}; using the CPU mapping"
                                                        );
                                                    }
                                                }
                                            }
                                        }
                                        Err(e) => {
                                            gpu_input_disabled = true;
                                            if !gpu_input_warned {
                                                gpu_input_warned = true;
                                                log::warn!(
                                                    "AHB GPU input import unavailable: {e}; using the CPU mapping"
                                                );
                                            }
                                        }
                                    }
                                }
                            }
                        }
                    }
                    if !gpu_input_used {
                        // Lock only around inference: the camera mutex is already
                        // released and the presenter never touches this buffer.
                        match CameraAhbLock::acquire(ahb, frame.width, frame.height) {
                            Ok(lock) => {
                                params.input_buffer = Some((lock.ptr, lock.len));
                                params.input_row_stride = lock.row_stride as u32;
                                input_lock = Some(lock);
                            }
                            Err(e) => {
                                if !camera_lock_warned {
                                    camera_lock_warned = true;
                                    log::warn!(
                                        "camera AHB lock failed: {e}; falling back to the host copy"
                                    );
                                }
                                // Let the next capture de-stride on the CPU again.
                                crate::ahb_input::set_raw_ahb_input(false);
                            }
                        }
                    }
                } else {
                    // MediaNDK owns the frame AHB; `AhbRef` keeps it alive
                    // through inference. `run_prepared` rebinds when this
                    // pointer changes.
                    let capacity = frame.data.len().saturating_mul(2);
                    params.input_ahb = Some(cam_types::AhbBinding::new(
                        ahb as *mut std::ffi::c_void,
                        capacity,
                        cam_types::AhbFenceTokens::new(-1, -1, 0),
                    ));
                }
            } else if pooled_ahb_staged {
                if let Some(slot) = input_ahb_slot
                    .as_ref()
                    .filter(|slot| slot.matches(frame.width, frame.height))
                {
                    let (binding, buf) = slot.buffers();
                    params.input_buffer = Some(buf);
                    params.input_ahb = Some(binding);
                }
            }
            let mut gpu_ahb_used = false;
            if let Some(slot) = ahb_slot.as_ref() {
                // Wait only for this worker's presenter handoff; the other
                // engine keeps running. Marking busy here prevents the GPU
                // from overwriting pixels the surface may still be reading.
                slot.wait_free();
                slot.mark_busy();
                ahb_bound = true;
                #[cfg(feature = "burn-wgpu")]
                if let Some(engine) = burn_wgpu_engine {
                    if let Some(setup) = engine.wgpu_setup() {
                        if !gpu_ahb_disabled {
                            let (binding, _) = slot.buffers();
                            let key = binding.ptr as usize;
                            if gpu_ahb.as_ref().is_none_or(|target| target.ahb != key) {
                                match unsafe {
                                    crate::wgpu_ahb::import_ahb_buffer(
                                        &setup.device,
                                        binding.ptr as *mut ndk_sys::AHardwareBuffer,
                                        binding.len as u64,
                                    )
                                } {
                                    Ok(buffer) => {
                                        gpu_ahb = Some(GpuAhbTarget {
                                            ahb: key,
                                            buffer,
                                            pack: crate::wgpu_pack::PackPipeline::new(
                                                &setup.device,
                                            ),
                                        });
                                        log::info!("worker {worker}: Burn output AHB GPU pack on");
                                    }
                                    Err(e) => {
                                        gpu_ahb_disabled = true;
                                        gpu_ahb = None;
                                        log::warn!(
                                            "AHB GPU import unavailable: {e}; using the CPU output window"
                                        );
                                    }
                                }
                            }
                            if gpu_ahb.is_some() {
                                match slot.begin_gpu_window() {
                                    Ok(()) => {
                                        let (binding, _) = slot.buffers();
                                        params.output_ahb = Some(binding);
                                        gpu_ahb_used = true;
                                    }
                                    Err(e) => {
                                        log::warn!(
                                            "AHB output GPU window failed: {e}; using host copy"
                                        );
                                        prepared = None;
                                    }
                                }
                            }
                        }
                    }
                }
                if !gpu_ahb_used && (mnn.is_some() || burn_active) {
                    match slot.begin_worker_window() {
                        Ok(()) => {
                            cpu_window_open = true;
                            let (binding, buf) = slot.buffers();
                            params.output_buffer = Some(buf);
                            params.output_ahb = Some(binding);
                        }
                        Err(e) => {
                            log::warn!("AHB output CPU window failed: {e}; using host copy");
                            slot.mark_free();
                            prepared = None;
                        }
                    }
                } else if !gpu_ahb_used && !burn_active && mnn.is_none() {
                    match slot.begin_gpu_window() {
                        Ok(()) => {
                            let (binding, _) = slot.buffers();
                            params.output_ahb = Some(binding);
                        }
                        Err(e) => {
                            log::warn!("AHB output GPU window failed: {e}; using host copy");
                            slot.mark_free();
                        }
                    }
                }
            }
            #[cfg(feature = "burn-wgpu")]
            if crate::wgpu_present::enabled()
                && params.output_ahb.is_none()
                && burn_wgpu_engine.is_some()
            {
                // The surface path only needs the display tensor staged:
                // cam-burn keys that on `output_ahb` with no `output_buffer`.
                params.output_ahb = Some(cam_types::AhbBinding::new(
                    std::ptr::null_mut(),
                    0,
                    cam_types::AhbFenceTokens::new(-1, -1, 0),
                ));
                gpu_ahb_used = true;
            }
            #[cfg(feature = "direct_vulkan")]
            if direct.is_some() && mnn.is_none() {
                stage_ns = stage_t0.elapsed().as_nanos() as u64;
                match engine.process(&params) {
                    Ok(out) => {
                        let kind = if config.float_output() {
                            FrameKind::PlanarRgbF32
                        } else {
                            FrameKind::Bgra
                        };
                        let done = Done {
                            seq: s,
                            worker,
                            raw,
                            t_capture_ns: capture_ns,
                            t_stage_ns: stage_ns,
                            t_mnn_prepare_ns: 0,
                            t_mnn_inference_ns: out.inference_duration_ns,
                            t_mnn_output_ns: 0,
                            error: None,
                            data: out.data,
                            presented: false,
                            ahb: ahb_slot.as_ref().map(|slot| slot.view()),
                            width: out.width,
                            height: out.height,
                            kind,
                        };
                        let ok = tx.send(done).is_ok();
                        if !ok {
                            if let Some(slot) = ahb_slot.as_ref() {
                                slot.mark_free();
                            }
                        }
                        if !ok || stop.load(Ordering::Acquire) {
                            break;
                        }
                        continue;
                    }
                    Err(e) => {
                        if let Some(slot) = ahb_slot.as_ref() {
                            slot.mark_free();
                        }
                        let done = Done {
                            seq: s,
                            worker,
                            raw,
                            t_capture_ns: capture_ns,
                            t_stage_ns: stage_ns,
                            t_mnn_prepare_ns: 0,
                            t_mnn_inference_ns: 0,
                            t_mnn_output_ns: 0,
                            error: Some(e.to_string()),
                            data: Vec::new(),
                            presented: false,
                            ahb: None,
                            width: frame.width,
                            height: frame.height,
                            kind: FrameKind::Bgra,
                        };
                        let ok = tx.send(done).is_ok();
                        if !ok || stop.load(Ordering::Acquire) {
                            break;
                        }
                        continue;
                    }
                }
            }

            stage_ns = stage_t0.elapsed().as_nanos() as u64;
            let expected = PrepareParams::from(&params);
            let staged_result = match (mnn, prepared.take()) {
                (Some(mnn), Some(prep)) if prep.prepare_params() == expected => {
                    Some(mnn.run_prepared(prep, &params))
                }
                (Some(mnn), Some(_)) => Some(mnn.process_staged(&params)),
                (Some(mnn), None) => Some(mnn.process_staged(&params)),
                (None, _) => None,
            };
            match staged_result {
                Some(Ok((out, pending))) => {
                    let kind = if config.float_output() {
                        FrameKind::PlanarRgbF32
                    } else {
                        FrameKind::Bgra
                    };
                    // Extract engine-internal phase timings from the returned frame.
                    let inf_ns = out.inference_duration_ns;
                    let out_ns = out
                        .aux
                        .as_ref()
                        .and_then(|a| a.timing)
                        .map(|t| t.output_meta_ns.saturating_add(t.output_copy_ns))
                        .unwrap_or(0);
                    // `external_data` is set only when the GPU wrote the frame
                    // into this worker's AHB. Claiming the handle otherwise
                    // makes the presenter read memory MNN never filled.
                    let pixels_in_ahb = out.external_data.is_some();
                    let done = Done {
                        seq: s,
                        worker,
                        raw,
                        t_capture_ns: capture_ns,
                        t_stage_ns: stage_ns,
                        t_mnn_prepare_ns: 0, // engine-internal; see PreparedMeta.prep_setup_ns/prep_tensors_ns
                        t_mnn_inference_ns: inf_ns,
                        t_mnn_output_ns: out_ns,
                        error: None,
                        data: out.data,
                        presented: false,
                        ahb: ahb_slot
                            .as_ref()
                            .filter(|_| pixels_in_ahb)
                            .map(|s| s.view()),
                        width: out.width,
                        height: out.height,
                        kind,
                    };
                    let ok = tx.send(done).is_ok();
                    if let Some(mnn) = mnn {
                        let _ = mnn.finish(pending);
                    }
                    if !ok {
                        if let Some(slot) = ahb_slot.as_ref() {
                            slot.mark_free();
                        }
                    }
                    if !ok || stop.load(Ordering::Acquire) {
                        break;
                    }
                    continue;
                }
                Some(Err(e)) => {
                    if let Some(slot) = ahb_slot.as_ref() {
                        slot.mark_free();
                    }
                    (
                        Vec::new(),
                        frame.width,
                        frame.height,
                        FrameKind::Bgra,
                        Some(e.to_string()),
                    )
                }
                None => {
                    let result = engine.process(&params);
                    match result {
                        Ok(out) => {
                            #[cfg(feature = "burn-wgpu")]
                            if let Some(engine) = burn_wgpu_engine {
                                if gpu_ahb_used {
                                    if let Some(display) = engine.take_gpu_display() {
                                        let setup = engine
                                            .wgpu_setup()
                                            .expect("burn_wgpu_engine has a setup");
                                        // SAFETY: `raw` is the boxed buffer clone
                                        // handed over by cam-burn; the guard
                                        // keeps the tensor allocation alive
                                        // until it is dropped after the pass.
                                        let src = unsafe {
                                            *Box::from_raw(display.buffer.raw as *mut wgpu::Buffer)
                                        };
                                        if crate::wgpu_present::enabled() {
                                            match crate::wgpu_present::present(
                                                &setup.device,
                                                &setup.queue,
                                                &src,
                                                display.buffer.offset,
                                                display.buffer.size,
                                                display.width,
                                                display.height,
                                                display.rotate,
                                            ) {
                                                Ok(presented) => surface_presented = presented,
                                                Err(e) => log::warn!(
                                                    "surface present failed: {e}; dropping this frame"
                                                ),
                                            }
                                        } else if let Some(target) = gpu_ahb.as_ref() {
                                            match target.pack.pack(
                                                &setup.device,
                                                &setup.queue,
                                                &src,
                                                display.buffer.offset,
                                                display.buffer.size,
                                                &target.buffer,
                                                display.width,
                                                display.height,
                                            ) {
                                                Ok(()) => gpu_ahb_written = true,
                                                Err(e) => log::warn!(
                                                    "AHB GPU pack failed: {e}; dropping this frame"
                                                ),
                                            }
                                        }
                                    }
                                }
                                if ahb_bound && !gpu_ahb_written {
                                    if let Some(slot) = ahb_slot.as_ref() {
                                        slot.mark_free();
                                    }
                                }
                            }
                            let kind = if config.float_output() {
                                FrameKind::PlanarRgbF32
                            } else {
                                FrameKind::Bgra
                            };
                            #[cfg(feature = "burn")]
                            {
                                burn_ahb_written = out.external_data.is_some();
                            }
                            #[cfg(feature = "burn-wgpu")]
                            {
                                burn_ahb_written |= gpu_ahb_written;
                            }
                            engine_inference_ns = out.inference_duration_ns;
                            (out.data, out.width, out.height, kind, None)
                        }
                        Err(e) => {
                            // The run may have failed before consuming the
                            // staged input; clear it so the next frame does
                            // not inherit a stale tensor (no-op otherwise).
                            #[cfg(feature = "burn-wgpu")]
                            if let Some(engine) = burn_wgpu_engine {
                                engine.cancel_gpu_input();
                            }
                            (
                                Vec::new(),
                                frame.width,
                                frame.height,
                                FrameKind::Bgra,
                                Some(e.to_string()),
                            )
                        }
                    }
                }
            }
        };
        // Inference is done: release the camera AHB before the frame is handed
        // to the presenter.
        drop(input_lock);

        // CPU writes are only visible to the compositor after unlock; Path B
        // presents the AHB, so close the window now (a GPU-written AHB is
        // already unlocked and this is a no-op).
        if cpu_window_open {
            if let Some(slot) = ahb_slot.as_ref() {
                if let Err(e) = slot.view().end_cpu_write() {
                    log::warn!("AHB unlock before present failed: {e}");
                }
            }
        }

        #[cfg(feature = "burn")]
        let gpu_pixels_in_ahb = burn_ahb_written;
        #[cfg(not(feature = "burn"))]
        let gpu_pixels_in_ahb = false;
        // A bound slot is presented (and released by the presenter) only when
        // the frame carries its handle. On an engine error nothing presents
        // it, so release it here or the next frame waits forever.
        if ahb_bound && !gpu_pixels_in_ahb {
            if let Some(slot) = ahb_slot.as_ref() {
                slot.mark_free();
            }
        }

        let done = Done {
            seq: s,
            worker,
            raw,
            t_capture_ns: capture_ns,
            t_stage_ns: stage_ns,
            t_mnn_prepare_ns: 0,
            t_mnn_inference_ns: engine_inference_ns,
            t_mnn_output_ns: 0,
            error,
            data,
            presented: surface_presented,
            ahb: if gpu_pixels_in_ahb {
                ahb_slot.as_ref().map(|slot| slot.view())
            } else {
                None
            },
            width,
            height,
            kind,
        };
        if tx.send(done).is_err() || stop.load(Ordering::Acquire) {
            break;
        }
    }
}

/// `AHARDWAREBUFFER_FORMAT_RAW16`, the camera's Bayer plane format.
const AHARDWAREBUFFER_FORMAT_RAW16: u32 = 0x20;

/// Whether a camera AHB may back the MNN input tensor.
///
/// RAW16 planes are row-padded and the Vulkan backend rejects them for the
/// packed-int32 input; a rejected rebind also leaves the session input
/// unusable, so they must stay on the host-upload path.
fn mnn_input_ahb_supported(format: u32) -> bool {
    format != AHARDWAREBUFFER_FORMAT_RAW16
}

/// The output AHB imported on the Burn device, plus the pack pass that fills it.
#[cfg(feature = "burn-wgpu")]
struct GpuAhbTarget {
    /// Identity of the AHB this buffer was imported from.
    ahb: usize,
    buffer: wgpu::Buffer,
    pack: crate::wgpu_pack::PackPipeline,
}

/// CPU mapping of the camera AHB held for the duration of one inference.///
/// `Drop` unlocks the buffer, so the success, engine-error and early-continue
/// paths all release it exactly once.
struct CameraAhbLock {
    ahb: *mut ndk_sys::AHardwareBuffer,
    ptr: *mut u8,
    len: usize,
    row_stride: usize,
}

impl CameraAhbLock {
    fn acquire(
        ahb: *mut ndk_sys::AHardwareBuffer,
        width: u32,
        height: u32,
    ) -> Result<Self, String> {
        if ahb.is_null() {
            return Err("camera AHB is null".into());
        }
        let mut desc: ndk_sys::AHardwareBuffer_Desc = unsafe { std::mem::zeroed() };
        unsafe { ndk_sys::AHardwareBuffer_describe(ahb, &mut desc) };
        // `desc.stride` is in pixels for RAW16; the unpack wants bytes.
        let row_stride = (desc.stride as usize).max(width as usize) * 2;
        let len = row_stride.saturating_mul(height as usize);
        if len == 0 {
            return Err(format!("camera AHB {width}x{height} has an empty mapping"));
        }
        let mut ptr = std::ptr::null_mut();
        // `-1` waits on the producer fence the reader set when it queued the
        // frame, so the mapping observes the completed capture.
        let rc = unsafe {
            ndk_sys::AHardwareBuffer_lock(
                ahb,
                ndk_sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_CPU_READ_OFTEN.0,
                -1,
                std::ptr::null(),
                &mut ptr,
            )
        };
        if rc != 0 || ptr.is_null() {
            return Err(format!("AHardwareBuffer_lock(camera) failed: rc={rc}"));
        }
        Ok(Self {
            ahb,
            ptr: ptr as *mut u8,
            len,
            row_stride,
        })
    }
}

impl Drop for CameraAhbLock {
    fn drop(&mut self) {
        if !self.ahb.is_null() {
            // The ISP only read through the mapping, so there is no consumer
            // fence to hand back.
            unsafe { ndk_sys::AHardwareBuffer_unlock(self.ahb, std::ptr::null_mut()) };
            self.ahb = std::ptr::null_mut();
        }
    }
}

/// Describe an AHB and return its pixel format (0 when it is null).
fn ahb_format(ahb: *mut ndk_sys::AHardwareBuffer) -> u32 {
    if ahb.is_null() {
        return 0;
    }
    let mut desc: ndk_sys::AHardwareBuffer_Desc = unsafe { std::mem::zeroed() };
    unsafe { ndk_sys::AHardwareBuffer_describe(ahb, &mut desc) };
    desc.format
}

#[cfg(test)]
mod tests {
    use super::*;
    use cam_ipa::{BufferManager, ZeroPolicy};
    use cam_isp::controller::IspController;
    use cam_isp::engine::{IspEngine, ProcessParams};
    use cam_isp::error::{IspError, IspResult};
    use cam_isp::pipeline::{IspBlock, IspFrame};
    use cam_types::FrameFormat;
    use std::any::Any;
    use std::sync::atomic::{AtomicUsize, Ordering as AtomicOrdering};

    #[test]
    fn camera_ahb_input_is_opt_in() {
        // Default: host upload. The AHB import is only taken when asked for,
        // and the explicit off switch always wins.
        assert!(input_ahb_disabled(false, false));
        assert!(input_ahb_disabled(false, true));
        assert!(input_ahb_disabled(true, true));
        assert!(!input_ahb_disabled(true, false));
    }

    struct TrackedEngine {
        drops: Arc<AtomicUsize>,
        controller: Mutex<IspController>,
        output: Option<IspFrame>,
    }

    impl Drop for TrackedEngine {
        fn drop(&mut self) {
            self.drops.fetch_add(1, AtomicOrdering::SeqCst);
        }
    }

    impl IspEngine for TrackedEngine {
        fn backend_name(&self) -> &'static str {
            "tracked"
        }

        fn priority(&self) -> i32 {
            1
        }

        fn is_loaded(&self) -> bool {
            false
        }

        fn as_any(&self) -> &dyn Any {
            self
        }

        fn as_any_mut(&mut self) -> &mut dyn Any {
            self
        }

        fn build(
            &mut self,
            _pipeline_head: Box<dyn IspBlock>,
            _aux_blocks: Vec<Box<dyn IspBlock>>,
            _warp_block: Option<Box<dyn IspBlock>>,
            _opset_version: i64,
        ) -> IspResult<()> {
            Ok(())
        }

        fn controller(&self) -> &Mutex<IspController> {
            &self.controller
        }

        fn process(&self, _params: &ProcessParams<'_>) -> IspResult<IspFrame> {
            match &self.output {
                Some(frame) => Ok(frame.clone()),
                None => Err(IspError::Unsupported("tracked test engine".into())),
            }
        }
    }

    #[test]
    fn handle_cancel_is_idempotent_and_shared_by_clones() {
        let handle = PipelineHandle::new(Arc::new(AtomicBool::new(false)));
        let clone = handle.clone();
        assert!(!handle.is_cancelled());
        assert!(!clone.is_cancelled());
        handle.cancel();
        handle.cancel();
        clone.cancel();
        assert!(handle.is_cancelled());
        assert!(clone.is_cancelled());
    }

    #[test]
    fn cancel_joins_workers_and_releases_engine_and_camera() {
        let drops = Arc::new(AtomicUsize::new(0));
        let make_engine = || -> Box<dyn IspEngine> {
            Box::new(TrackedEngine {
                drops: Arc::clone(&drops),
                controller: Mutex::new(IspController::new()),
                output: None,
            })
        };
        let mut runner = PipelineRunner::new(
            None,
            [make_engine(), make_engine()],
            PipelineConfig {
                sensor_max: 1023.0,
                black_level: [0.0; 4],
                bayer_pattern: 0,
            },
            Arc::new(AtomicBool::new(false)),
        );
        let handle = runner.handle();
        assert!(!handle.is_cancelled());
        handle.cancel();
        handle.cancel();
        assert!(handle.is_cancelled());

        runner.cancel();
        assert!(runner.workers.is_empty());
        assert!(runner.pending.is_empty());
        assert!(runner.poll().is_none());
        assert!(!runner.has_camera());
        assert_eq!(drops.load(AtomicOrdering::SeqCst), 2);
    }

    #[test]
    #[ignore = "on-device warm-up and cancel/restart check"]
    fn device_warmup_and_cancel_restart_no_stale_frame() {
        let mut manager = BufferManager::new();
        let warmup_t0 = Instant::now();
        let warm = manager.allocate_mem_with_policy(1600 * 1200 * 4, ZeroPolicy::FullOverwrite);
        let warmup = warmup_t0.elapsed();
        assert_eq!(warm.len(), 1600 * 1200 * 4);
        eprintln!("warm-up allocation {} bytes in {warmup:?}", warm.len());

        let drops = Arc::new(AtomicUsize::new(0));
        let config = PipelineConfig {
            sensor_max: 1023.0,
            black_level: [0.0; 4],
            bayer_pattern: 0,
        };
        let show_raw = Arc::new(AtomicBool::new(false));
        let make_engine = || -> Box<dyn IspEngine> {
            Box::new(TrackedEngine {
                drops: Arc::clone(&drops),
                controller: Mutex::new(IspController::new()),
                output: None,
            })
        };

        let mut first = PipelineRunner::new(
            None,
            [make_engine(), make_engine()],
            config,
            Arc::clone(&show_raw),
        );
        let handle = first.handle();
        handle.cancel();
        handle.cancel();
        first.cancel();
        assert!(first.poll().is_none());
        assert_eq!(drops.load(AtomicOrdering::SeqCst), 2);

        let mut frame = IspFrame::new(4, 4, FrameFormat::Rgba8888);
        frame.data.fill(0x7f);
        let params = ProcessParams::new(4, 4, &[0u8; 32]);
        let probe = TrackedEngine {
            drops: Arc::clone(&drops),
            controller: Mutex::new(IspController::new()),
            output: Some(frame),
        };
        let produced = probe.process(&params).expect("non-blank probe frame");
        assert!(produced.data.iter().any(|byte| *byte != 0));
        drop(probe);

        let mut restarted =
            PipelineRunner::new(None, [make_engine(), make_engine()], config, show_raw);
        assert!(!restarted.handle().is_cancelled());
        assert!(restarted.poll().is_none());
        restarted.pending.insert(
            0,
            Done {
                seq: 0,
                worker: 0,
                raw: RawStats {
                    min: 0,
                    max: 255,
                    mean: 127.0,
                },
                t_capture_ns: 0,
                t_stage_ns: 0,
                t_mnn_prepare_ns: 0,
                t_mnn_inference_ns: 0,
                t_mnn_output_ns: 0,
                error: None,
                data: produced.data.clone(),
                presented: false,
                ahb: None,
                width: produced.width,
                height: produced.height,
                kind: FrameKind::Bgra,
            },
        );
        let presented = restarted.poll().expect("fresh frame after restart");
        assert_eq!(presented.seq, 0);
        assert!(presented.data.iter().any(|byte| *byte != 0));
        restarted.cancel();
        assert!(restarted.poll().is_none());
        assert!(drops.load(AtomicOrdering::SeqCst) >= 5);
    }

    #[test]
    fn reorder_queue_stays_bounded_for_in_order_frames() {
        // The camera error was preceded by a multi-second presenter stall.
        // Verify the reorder queue itself cannot be the accumulating backlog:
        // in-order frames are consumed immediately and leave at most one
        // out-of-order successor buffered.
        let drops = Arc::new(AtomicUsize::new(0));
        let config = PipelineConfig {
            sensor_max: 1023.0,
            black_level: [64.0; 4],
            bayer_pattern: 2,
        };
        let show_raw = Arc::new(AtomicBool::new(false));
        let make_engine = || -> Box<dyn IspEngine> {
            Box::new(TrackedEngine {
                drops: Arc::clone(&drops),
                controller: Mutex::new(IspController::new()),
                output: None,
            })
        };
        let mut runner = PipelineRunner::new(
            None,
            [make_engine(), make_engine()],
            config,
            Arc::clone(&show_raw),
        );
        let make_done = |seq| Done {
            seq,
            worker: (seq % 2) as usize,
            raw: RawStats {
                min: 0,
                max: 1023,
                mean: 128.0,
            },
            t_capture_ns: 0,
            t_stage_ns: 0,
            t_mnn_prepare_ns: 0,
            t_mnn_inference_ns: 0,
            t_mnn_output_ns: 0,
            error: None,
            data: Vec::new(),
            presented: false,
            ahb: None,
            width: 4,
            height: 4,
            kind: FrameKind::Bgra,
        };

        runner.pending.insert(0, make_done(0));
        runner.pending.insert(1, make_done(1));
        assert_eq!(runner.pending_len(), 2);
        for seq in 0..100 {
            runner.pending.insert(seq + 2, make_done(seq + 2));
            let presented = runner.poll().expect("in-order frame");
            assert_eq!(presented.seq, seq);
            assert!(
                runner.pending_len() <= 2,
                "reorder queue grew to {}",
                runner.pending_len()
            );
        }
        runner.cancel();
    }

    #[test]
    fn raw16_camera_ahbs_are_not_bound_to_the_mnn_input() {
        // RAW16 is the only camera plane format we hand over today, and the
        // Vulkan backend rejects it. A BLOB (opaque buffer) stays eligible.
        assert!(!mnn_input_ahb_supported(AHARDWAREBUFFER_FORMAT_RAW16));
        assert!(mnn_input_ahb_supported(0x21)); // AHARDWAREBUFFER_FORMAT_BLOB
        assert!(mnn_input_ahb_supported(1)); // R8G8B8A8
    }

    #[test]
    fn null_ahb_has_no_format() {
        assert_eq!(ahb_format(std::ptr::null_mut()), 0);
    }

    #[test]
    fn pipeline_handle_registry_tracks_cancellation() {
        assert!(!crate::pipeline_cancel_requested());
        assert_eq!(crate::softisp_anw_pipeline_cancelled(), 0);
        crate::softisp_anw_cancel_pipeline();
        assert_eq!(crate::softisp_anw_pipeline_cancelled(), 0);

        let handle = PipelineHandle::new(Arc::new(AtomicBool::new(false)));
        crate::set_pipeline_handle(handle.clone());
        crate::softisp_anw_cancel_pipeline();
        crate::softisp_anw_cancel_pipeline();
        assert!(crate::pipeline_cancel_requested());
        assert_eq!(crate::softisp_anw_pipeline_cancelled(), 1);
        assert!(handle.is_cancelled());

        crate::clear_pipeline_handle();
        assert_eq!(crate::softisp_anw_pipeline_cancelled(), 0);
    }
}
