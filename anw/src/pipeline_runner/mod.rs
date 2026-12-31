//! Multi-worker ISP pipeline (one pinned worker per engine).
//!
//! `DualGpuEngine::process()` is a round-robin selector, not a pipeline: it
//! waits for engine A to finish before engine B starts, so the second engine
//! only doubled session memory. This module drives one engine per worker
//! thread instead. The worker count is the engine count the caller builds:
//! two by default (the A/B stats pair), one when the A0 knob
//! (`crate::runtime_config::pipeline_workers`, `SOFTISP_PIPELINE_WORKERS=1`)
//! resolves to a single worker. Camera capture is serialized behind a mutex;
//! each finished frame carries a sequence number assigned at capture time,
//! and the presenting thread reorders results before blitting them.
//! Presentation and window lifetime stay on the main thread — `ANativeWindow`
//! is not touched from a worker.

use std::collections::BTreeMap;

mod ahb;
mod ahb_format;
mod reorder;
mod worker;
use ahb::*;
use ahb_format::*;
use reorder::*;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::mpsc::{self, Receiver, Sender};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};
use worker::*;

use cam_isp::engine::{IspEngine, PrepareParams};
#[cfg(feature = "mnn")]
use cam_mnn::engine::{MnnEngine, PreparedFrame};
use cam_types::frame_bytes::FrameBytes;

/// Without the MNN feature the engine only exists in `libcam_mnn.so`, so the
/// in-core prepared-frame bookkeeping stays but never holds anything.
#[cfg(not(feature = "mnn"))]
pub(super) type PreparedFrame<'a> = std::marker::PhantomData<&'a ()>;

use crate::ahb_input::AhbInputSlot;
use crate::ahb_output::{self, AhbFrame, AhbLease, AhbOutputSlot};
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
    /// Engine prepare duration (ns): parameter folding + input tensor
    /// construction. Historical name `t_mnn_prepare_ns`; generic across
    /// engines (tract is the production engine).
    pub(crate) t_mnn_prepare_ns: u64,
    /// Engine inference duration (ns): `plan.run()` only, not input
    /// construction or output decode. Historical name `t_mnn_inference_ns`.
    pub(crate) t_mnn_inference_ns: u64,
    /// Engine output/decode duration (ns): decoding the display tensor into
    /// presenter bytes. Historical name `t_mnn_output_ns`.
    pub(crate) t_mnn_output_ns: u64,
    /// ISP failure. Reported without stalling the reorder queue: the sequence
    /// is consumed so later frames are not held behind a failed one.
    pub(crate) error: Option<String>,
    pub(crate) data: FrameBytes,
    /// The worker already presented this frame; the app must not present it
    /// again.
    pub(crate) presented: bool,
    /// Presenter-facing view of an AHB-backed output, together with the slot
    /// lease that owns it. When `Some`, `data` is empty and the pixels live in
    /// this view's mapping; the lease travels with the view so the preview can
    /// release it after presenting (or hand it to the compositor callback).
    pub(crate) ahb: Option<AhbFrame>,
    /// The worker dropped this frame's AHB handoff: the engine's deferred
    /// display pack wait exceeded its bound, so the AHB write may not have
    /// completed. The frame carries no pixels (`data` empty, `ahb` `None`,
    /// the slot lease released by the worker); the preview must present
    /// nothing and keep the last good frame.
    pub(crate) ahb_dropped: bool,
    pub(crate) width: u32,
    pub(crate) height: u32,
    pub(crate) kind: FrameKind,
}

/// Owns the camera, the pinned engines, and the reorder queue.
///
/// Dropping the runner signals every worker and joins them, so engines are
/// never torn down while a `process()` call is in flight.
pub(crate) struct PipelineRunner {
    camera: Arc<Mutex<Option<CameraSession>>>,
    handle: PipelineHandle,
    show_raw: Arc<AtomicBool>,
    ahb_present: Arc<AtomicBool>,
    /// Frames sent by workers but not yet consumed by poll(). Used as
    /// backpressure so workers stop acquiring when the presenter is behind.
    queued: Arc<AtomicUsize>,
    rx: Receiver<Done>,
    workers: Vec<JoinHandle<()>>,
    pending: ReorderQueue,
    /// Whether the first completed frame has been attributed. Per runner (not
    /// process-global) so a foreground rebuild reports `first_infer#2` instead
    /// of being suppressed by the previous pipeline's latch.
    first_infer_reported: bool,
}

/// State shared by every worker. Bundled so `worker_loop` stays below the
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
    /// Frames captured but not yet handed to the presenter. Bounded to keep the
    /// camera's AImageReader queue from filling up when the pipeline stalls.
    in_flight: Arc<AtomicUsize>,
    /// Frames sent to the presenter but not yet polled. Used as backpressure.
    queued: Arc<AtomicUsize>,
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
            in_flight: Arc::clone(&self.in_flight),
            queued: Arc::clone(&self.queued),
            config: self.config,
            tx: self.tx.clone(),
        }
    }
}

impl PipelineRunner {
    /// Start one worker per engine. `camera` may be `None` on first launch
    /// while permission is pending; `set_camera` installs it later.
    ///
    /// The engine count is the worker count: `app/preview.rs` resolves it via
    /// [`crate::runtime_config::pipeline_workers`] (the A0 knob: one engine
    /// for a single-worker run, two for the default A/B stats pair) and this
    /// runner spawns exactly what it is given. One worker keeps every
    /// invariant: the in-flight permit and the reorder queue are
    /// worker-count-agnostic, each worker owns its output AHB ring (no lease
    /// races), and every seq-assigned frame reaches the presenter.
    pub(crate) fn new(
        camera: Option<CameraSession>,
        engines: Vec<Box<dyn IspEngine>>,
        config: PipelineConfig,
        show_raw: Arc<AtomicBool>,
    ) -> Self {
        ahb_output::log_switch_state();
        // Marker-gated one-shot capability probe for the output-side
        // zero-copy gate. Default OFF: when the marker is unset this is a
        // no-op and pipeline start is unchanged. When enabled it runs once
        // per session and logs PASS/FAIL for the dual-purpose usage, the
        // engine-context import + GPU write, and texture-import visibility
        // questions. The GPU checks run in the engine's own context; probe
        // failure is never fatal.
        let (probe_w, probe_h) = crate::ahb_output_probe::probe_geometry();
        crate::ahb_output_probe::run_probe(
            probe_w,
            probe_h,
            engines.iter().find_map(|engine| engine.as_gpu()),
        );
        // A rebuilt pipeline starts unfrozen even if the previous one was.
        crate::debug_capture::reset();
        // Debug loop: arm the paired capture a fixed delay after the pipeline
        // starts, so a relaunch produces the tensor/surface dumps without an
        // external intent (the intent needs the activity in front to arrive).
        if std::env::var_os("SOFTISP_CAPTURE_ON_START").is_some()
            || std::path::Path::new("/sdcard/download/softisp-capture-on-start").exists()
        {
            // Freezing keeps the captured frame on screen. It is opt-in: a
            // capture-on-start run should leave the preview live by default.
            let freeze = std::env::var_os("SOFTISP_FREEZE_ON_CAPTURE").is_some()
                || std::path::Path::new("/sdcard/download/softisp-freeze-on-capture").exists();
            thread::spawn(move || {
                thread::sleep(Duration::from_secs(10));
                crate::debug_capture::arm(1);
                if freeze {
                    crate::debug_capture::arm_freeze();
                }
                log::info!(
                    "capture armed 10 s after pipeline start{}",
                    if freeze { " (freezing after it)" } else { "" }
                );
            });
        }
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
            in_flight: Arc::new(AtomicUsize::new(0)),
            queued: Arc::new(AtomicUsize::new(0)),
            config,
            tx,
        };

        // The resolved worker count, logged once per pipeline build: the A0
        // A/B reads this line to confirm which configuration the run used.
        log::info!("pipeline runner: starting {} worker(s)", engines.len());
        if engines.len() < 2 && crate::runtime_config::HAL_CONTROLLER.enabled() {
            log::warn!(
                "HAL fallback controller needs the second worker (engine B of the \
                 stats pair); with {} worker(s) it never activates",
                engines.len()
            );
        }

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
            queued: Arc::clone(&shared.queued),
            rx,
            workers,
            pending: ReorderQueue::new(),
            first_infer_reported: false,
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
    /// waits for an in-flight capture to finish and then leaves the workers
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
        while self.rx.try_recv().is_ok() {
            self.queued.fetch_sub(1, Ordering::AcqRel);
        }
        // Pending frames were already dequeued from `queued` accounting.
        self.pending.clear();
        self.queued.store(0, Ordering::Release);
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
            if !self.pending.push(done) {
                // A resync moved `next` past this late frame. It never
                // entered the queue, so release the `queued` entry the
                // worker took at send time, or capture stays throttled
                // against a frame that is already gone.
                self.queued.fetch_sub(1, Ordering::AcqRel);
            }
        }
        let done = self.pending.pop();
        if done.is_some() {
            self.queued.fetch_sub(1, Ordering::AcqRel);
            // The first frame out of the workers: capture and inference are
            // complete for frame 1. Per runner, so a rebuilt pipeline reports
            // its own first inference.
            if !self.first_infer_reported {
                self.first_infer_reported = true;
                crate::startup::mark(crate::startup::Phase::FirstInfer);
            }
        }
        if let Some(frame) = done.as_ref() {
            if worker::frame_dump_requested() {
                worker::dump_presented_frame(frame);
            }
        }
        done
    }
}

impl Drop for PipelineRunner {
    fn drop(&mut self) {
        self.cancel();
    }
}

/// Body of one pinned worker. At most one frame is in flight per worker, so
/// the result channel is naturally bounded to one entry per worker.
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

#[cfg(test)]
mod tests {
    use super::*;
    use cam_ipa::{BufferManager, ZeroPolicy};
    use cam_isp::controller::IspController;
    use cam_isp::engine::{IspEngine, ProcessParams};
    use cam_isp::error::{IspError, IspResult};
    use cam_isp::pipeline::{IspBlock, IspFrame};
    use cam_types::frame_bytes::FrameBytes;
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
            vec![make_engine(), make_engine()],
            PipelineConfig {
                sensor_max: 1023.0,
                black_level: [0.0; 4],
                bayer_pattern: 0,
                input_geometry: None,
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
    fn cancel_joins_single_worker_and_releases_engine() {
        // The A0 single-worker knob resolves to one engine; the runner must
        // spawn, join and release exactly that worker. The backpressure and
        // reorder invariants are worker-count-agnostic, so one worker needs
        // no separate teardown path.
        let drops = Arc::new(AtomicUsize::new(0));
        let mut runner = PipelineRunner::new(
            None,
            vec![Box::new(TrackedEngine {
                drops: Arc::clone(&drops),
                controller: Mutex::new(IspController::new()),
                output: None,
            })],
            PipelineConfig {
                sensor_max: 1023.0,
                black_level: [0.0; 4],
                bayer_pattern: 0,
                input_geometry: None,
            },
            Arc::new(AtomicBool::new(false)),
        );
        runner.cancel();
        assert!(runner.workers.is_empty());
        assert!(runner.pending.is_empty());
        assert!(runner.poll().is_none());
        assert!(!runner.has_camera());
        assert_eq!(drops.load(AtomicOrdering::SeqCst), 1);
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
            input_geometry: None,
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
            vec![make_engine(), make_engine()],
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
        frame.data =
            FrameBytes::filled((4 * 4 * 4) as usize, 0x7f).expect("test frame mapping failed");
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
            PipelineRunner::new(None, vec![make_engine(), make_engine()], config, show_raw);
        assert!(!restarted.handle().is_cancelled());
        assert!(restarted.poll().is_none());
        restarted.pending.push(Done {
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
            ahb_dropped: false,
            width: produced.width,
            height: produced.height,
            kind: FrameKind::Bgra,
        });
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
            input_geometry: None,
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
            vec![make_engine(), make_engine()],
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
            data: FrameBytes::default(),
            presented: false,
            ahb: None,
            ahb_dropped: false,
            width: 4,
            height: 4,
            kind: FrameKind::Bgra,
        };

        runner.pending.push(make_done(0));
        runner.pending.push(make_done(1));
        assert_eq!(runner.pending_len(), 2);
        for seq in 0..100 {
            runner.pending.push(make_done(seq + 2));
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
