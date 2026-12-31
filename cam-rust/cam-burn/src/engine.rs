//! Burn-backed ISP engine.

use std::sync::atomic::{AtomicU32, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Arc, Mutex, Once};
use std::time::Instant;

use burn::prelude::Device;
use cam_engine_common::bayer::gains_by_plane;
use cam_isp::contracts::{
    derive_pipeline_mode, register_engine, BlockOpsetMode, ChainRequest, EngineCapabilities,
    EngineFactory, IspBlock, IspController, IspEngine, IspError, IspResult, OutputFormat,
    PipelineMode, ProcessParams,
};
use cam_types::frame::{FramePhaseTimings, IspAuxOutput, IspFrame};
use cam_types::frame_bytes::FrameBytes;
use cam_types::isp_io::{
    fold_input_row_stride, validate_io_handle, IoBacking, IoFdMapping, IspIo, IspIoBuffer,
};
use cam_types::runtime_config::Flag;
use cam_types::{AhbBinding, AhbFenceTokens, FrameFormat};

use crate::error::BurnEngineError;
use crate::features::RectifierFeatures;
use crate::model::{IspRectifier, RectifierConfig, RectifierOutput};
use crate::pipeline::{BurnPipeline, PipelineStats};
use crate::telemetry;

/// Selection priority when the Burn factories are registered.
///
/// Higher than MNN's Vulkan backend (99) and the CPU engine (70): a build that
/// opts into Burn wants the Burn path to be the one auto-selection returns.
/// Registration stays feature-gated, so MNN-only builds are unaffected.
pub(crate) const BURN_PRIORITY: i32 = 120;

const RECTIFIER_STRIDE: Flag = Flag::new(
    "SOFTISP_BURN_RECTIFIER_STRIDE",
    "debug.softisp.burn_rectifier_stride",
    None,
);
const STATS_STRIDE: Flag = Flag::new(
    "SOFTISP_BURN_STATS_STRIDE",
    "debug.softisp.burn_stats_stride",
    None,
);

/// Peak output channel mean below which a frame counts as black.
const BLACK_OUTPUT_PEAK: f32 = 0.004;

/// Normalized raw signal above which the sensor is considered to carry data.
const INPUT_SIGNAL: f32 = 0.02;

/// Effective exposure gain at or below this is the AE floor (0.15 × 1.0).
const EXPOSURE_FLOOR: f32 = 0.17;

/// Why a black frame was unexpected.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum BlackOutput {
    /// The sensor carries signal but the output is black: a contradiction.
    Contradiction,
    /// AE pinned at the exposure floor while the highlight ratio is saturated.
    AeLatch,
}

impl BlackOutput {
    fn headline(self) -> &'static str {
        match self {
            Self::Contradiction => "black output despite input signal",
            Self::AeLatch => "AE latched at the exposure floor chasing highlights",
        }
    }
}

/// What the black-output trap should report, if anything.
///
/// `input` is the normalized raw signal of the same frame that produced
/// `means`, `means` the stats-tap channel means (pre-gain, at `aux_hook_src`),
/// `gain` the effective exposure gain and `hl` the AE highlight ratio.
/// Returns `None` when the frame is not black or the state explains it (a
/// genuinely dark scene).
fn black_output_report(input: f32, means: [f32; 3], gain: f32, hl: f32) -> Option<BlackOutput> {
    let peak = means[0].max(means[1]).max(means[2]);
    if peak >= BLACK_OUTPUT_PEAK {
        return None;
    }
    if input > INPUT_SIGNAL {
        Some(BlackOutput::Contradiction)
    } else if gain <= EXPOSURE_FLOOR && hl > 0.9 {
        Some(BlackOutput::AeLatch)
    } else {
        None
    }
}

/// The trap's decision for one frame's paired statistics.
///
/// Both the input estimate and the channel means come from `stats`, i.e. from
/// the same run, so a bright frame can never be compared against a previous
/// frame's dark means. A missing input estimate reads as no signal, leaving
/// only the AE-floor branch.
fn black_output_from_stats(stats: &PipelineStats, gain: f32, hl: f32) -> Option<BlackOutput> {
    let means = stats.channel_means?;
    black_output_report(stats.input.unwrap_or(0.0), means, gain, hl)
}

/// `SOFTISP_BURN_RECTIFIER_STRIDE` — frame cadence for the neural rectifier
/// (`predict`'s `features + infer`). Values `< 1` fall back to 1 (every frame).
fn rectifier_stride_from_env() -> usize {
    RECTIFIER_STRIDE
        .value()
        .and_then(|value| value.trim().parse::<usize>().ok())
        .filter(|&n| n >= 1)
        .unwrap_or(1)
}

/// Whether to bypass the neural controller prediction.
///
/// `SOFTISP_BURN_RECTIFIER_OFF` (or the `softisp-burn-rectifier-off` marker)
/// keeps the classical 3A controller in charge of CCM, AWB and tone. Useful
/// when isolating a colour problem: the neural prediction and the rule-based
/// path can then be compared on the same frame.
fn rectifier_disabled() -> bool {
    std::env::var_os("SOFTISP_BURN_RECTIFIER_OFF").is_some()
        || std::path::Path::new("/sdcard/download/softisp-burn-rectifier-off").exists()
}

/// `SOFTISP_BURN_STATS_STRIDE` — read ISP statistics every N frames. The graph
/// still computes them; only the host readback is skipped. Values `< 1` fall
/// back to 1 (every frame).
fn stats_stride_from_env() -> usize {
    STATS_STRIDE
        .value()
        .and_then(|value| value.trim().parse::<usize>().ok())
        .unwrap_or(1)
        .max(1)
}

/// Runtime switch for the launch-time IR-IR graph lowering (default path).
///
/// Enabled by `SOFTISP_BURN_RUNTIME_GRAPH`, the Android property
/// `debug.softisp.burn_runtime_graph`, or
/// `/sdcard/download/softisp-burn-runtime-graph`. Only read when cam-burn is
/// built with the `burn-runtime-graph` feature.
const RUNTIME_GRAPH: Flag = Flag::new(
    "SOFTISP_BURN_RUNTIME_GRAPH",
    "debug.softisp.burn_runtime_graph",
    Some("/sdcard/download/softisp-burn-runtime-graph"),
);

/// Whether to execute the launch-time IR-IR runtime graph.
///
/// Default ON (IR-IR is the primary path). An explicit `0`/`off` from any
/// flag source forces the generated-model fallback (maintenance-only) for one
/// launch without a rebuild.
fn runtime_graph_enabled() -> bool {
    match RUNTIME_GRAPH.value() {
        Some(value) => Flag::is_enabled(Some(&value)),
        None => true,
    }
}

/// The `SOFTISP_VK_TIMING` telemetry switch: env `SOFTISP_VK_TIMING`, then
/// the Android property `debug.softisp.vk_timing`, then the
/// `/sdcard/download/softisp-vk-timing` marker. The same switch drives the
/// tract-wgpu queue timing, so one marker profiles both engines in one device
/// session (design `docs/performance/20261220-burn-telemetry-design.md` §3).
const VK_TIMING: Flag = Flag::new(
    "SOFTISP_VK_TIMING",
    "debug.softisp.vk_timing",
    Some("/sdcard/download/softisp-vk-timing"),
);

/// Whether the per-frame GPU sync telemetry is enabled. Read once per
/// [`BurnEngine::build`] and latched into [`crate::telemetry`]; every hook is
/// then one relaxed load, so execution is byte-identical when off.
fn burn_vk_timing() -> bool {
    VK_TIMING.enabled()
}

/// The end-of-frame drain probe, an opt-in on top of the telemetry switch.
///
/// The probe is a full `poll(wait_indefinitely)` after every frame: it forces
/// the CPU to wait for the whole queue, so it is a measurement
/// (`drain_ms` = "cost if fully drained"), not production latency, and a run
/// that reports fps must not have it on. Keeping it behind its own flag lets
/// `SOFTISP_VK_TIMING` produce the timing line without it; `drain_ms` then
/// reads 0 for its absence, not for a free drain.
#[cfg(feature = "wgpu")]
const DRAIN_PROBE: Flag = Flag::new(
    "SOFTISP_BURN_DRAIN_PROBE",
    "debug.softisp.burn_drain_probe",
    Some("/sdcard/download/softisp-burn-drain-probe"),
);

#[cfg(feature = "wgpu")]
fn drain_probe_enabled() -> bool {
    DRAIN_PROBE.enabled()
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BurnBackend {
    Cpu,
    #[cfg(feature = "vulkan")]
    Vulkan,
    #[cfg(feature = "wgpu")]
    Wgpu,
}

impl BurnBackend {
    pub fn id(self) -> &'static str {
        match self {
            Self::Cpu => "burn_cpu",
            #[cfg(feature = "vulkan")]
            Self::Vulkan => "burn_vulkan",
            #[cfg(feature = "wgpu")]
            Self::Wgpu => "burn_wgpu",
        }
    }

    /// Quantize u8 outputs on the GPU before the readback. Only the wgpu
    /// backend benefits: NdArray computes on the host, where the f32 -> u8
    /// conversion is already part of the decode loop.
    fn quantize_on_gpu(self) -> bool {
        match self {
            Self::Cpu => false,
            #[cfg(feature = "vulkan")]
            Self::Vulkan => true,
            // The WGSL backend cannot store `u8` tensors (`array<u8>` is not
            // valid WGSL), so the u8 quantize handoff stays on the host here.
            #[cfg(feature = "wgpu")]
            Self::Wgpu => false,
        }
    }

    fn device(self) -> Device {
        match self {
            // NdArray is the portable host fallback; Flex/CubeCL are not
            // available on every Android toolchain target.
            #[allow(deprecated)]
            Self::Cpu => Device::ndarray(),
            #[cfg(feature = "vulkan")]
            Self::Vulkan => Device::vulkan(burn::prelude::DeviceKind::default()),
            #[cfg(feature = "wgpu")]
            // Pinned to Vulkan: `Device::wgpu` lets wgpu pick the API by its
            // own heuristics, and only the Vulkan API compiles kernels to
            // SPIR-V. On a device with no Vulkan this fails loudly instead of
            // silently settling on a slower shader language.
            Self::Wgpu => Device::vulkan(burn::prelude::DeviceKind::default()),
        }
    }
}

pub struct BurnEngine {
    backend: BurnBackend,
    pipeline: Option<BurnPipeline>,
    controller: Arc<Mutex<IspController>>,
    model: Option<Arc<IspRectifier>>,
    /// Background rectifier: feature vectors go out, predictions come back.
    /// The thread keeps the pipeline worker from waiting on the neural
    /// controller's synchronous readback (the MLP runs on the CPU device, so
    /// it never queues behind frame work on the wgpu device).
    rectifier_jobs: Option<std::sync::mpsc::Sender<RectifierFeatures>>,
    rectifier_results: Mutex<Option<std::sync::mpsc::Receiver<RectifierOutput>>>,
    rectifier_busy: Arc<std::sync::atomic::AtomicBool>,
    loaded: bool,
    /// Whether this engine feeds the shared 3A controller.
    ///
    /// Two engines run ping-pong; only the measuring one updates the
    /// controller, the other consumes its state. Mirrors `MnnEngine`.
    stats_enabled: bool,
    /// Sub-phase timings of the last `predict()`: feature extraction (CPU)
    /// and rectifier inference (CPU MLP + synchronous readback).
    predict_features_ns: AtomicU64,
    predict_infer_ns: AtomicU64,
    /// Run the full `features + infer` only every `rectifier_stride`-th
    /// frame (see `predict`); the cached raw output is reused in between.
    rectifier_stride: AtomicUsize,
    /// Monotonic frame counter driving the stride cadence.
    rectifier_frame: AtomicUsize,
    /// Frames processed, for first-frame and slow-frame timing logs.
    frames_done: AtomicUsize,
    /// Raw (pre-gatekeeper) rectifier output from the last actual inference.
    cached_rectifier: Mutex<Option<RectifierOutput>>,
    /// How far the neural controller moved this frame (0..1), from the delta
    /// between consecutive rectifier outputs. Known before the stats readback,
    /// so it can gate the stats cadence on the same frame.
    rectifier_change: AtomicU32,
    /// This engine's telemetry accumulator tag (construction order, assigned
    /// by [`crate::telemetry::next_engine_tag`]): the two ping-pong
    /// `BurnEngine`s write disjoint `telemetry` slots, so each
    /// `burn_wgpu timing:` line carries one engine's work (`engine=<tag>`).
    telemetry_tag: usize,
    /// The wgpu device and its setup, created once. The setup carries the
    /// `wgpu::Device`/`Queue`/`Instance` handles the AHB output import needs.
    #[cfg(feature = "wgpu")]
    wgpu: Option<(Device, burn_wgpu::WgpuSetup)>,
    /// The output AHB imported for the GPU storage-buffer pack, reused while
    /// the same slot allocation is targeted.
    #[cfg(feature = "wgpu")]
    output_ahb: Mutex<Option<crate::wgpu_pack::OutputAhbTarget>>,
    /// Decode contract derived from the assembled chain at `build()`.
    mode: PipelineMode,
}

/// The wgpu runtime is process-wide: every `BurnEngine` shares one setup.
/// Registering the same device twice fails with "Service already initialized".
#[cfg(feature = "wgpu")]
static WGPU_SETUP: std::sync::OnceLock<(Device, burn_wgpu::WgpuSetup)> = std::sync::OnceLock::new();
#[cfg(feature = "wgpu")]
static WGPU_INIT: Mutex<()> = Mutex::new(());

#[cfg(feature = "wgpu")]
pub fn shared_wgpu_setup() -> Option<&'static burn_wgpu::WgpuSetup> {
    WGPU_SETUP.get().map(|(_, setup)| setup)
}

impl BurnEngine {
    pub fn new(backend: BurnBackend) -> Self {
        Self {
            backend,
            pipeline: None,
            controller: Arc::new(Mutex::new(IspController::new())),
            model: None,
            loaded: false,
            stats_enabled: true,
            predict_features_ns: AtomicU64::new(0),
            predict_infer_ns: AtomicU64::new(0),
            rectifier_stride: AtomicUsize::new(rectifier_stride_from_env()),
            rectifier_frame: AtomicUsize::new(0),
            frames_done: AtomicUsize::new(0),
            cached_rectifier: Mutex::new(None),
            rectifier_change: AtomicU32::new(0),
            rectifier_jobs: None,
            rectifier_results: Mutex::new(None),
            rectifier_busy: Arc::new(std::sync::atomic::AtomicBool::new(false)),
            telemetry_tag: telemetry::next_engine_tag(),
            #[cfg(feature = "wgpu")]
            wgpu: None,
            #[cfg(feature = "wgpu")]
            output_ahb: Mutex::new(None),
            mode: PipelineMode::Full,
        }
    }

    /// The wgpu handles behind the display tensor, once the engine is built.
    ///
    /// The caller imports the output AHB as a `wgpu::Buffer` on this device,
    /// so the GPU writes the frame where the presenter reads it.
    #[cfg(feature = "wgpu")]
    pub fn wgpu_setup(&self) -> Option<&burn_wgpu::WgpuSetup> {
        self.wgpu.as_ref().map(|(_, setup)| setup)
    }

    /// Take the display tensor staged for the caller's AHB pack pass.
    #[cfg(feature = "wgpu")]
    pub fn take_gpu_display(&self) -> Option<crate::GpuDisplay> {
        self.pipeline.as_ref()?.take_gpu_display()
    }

    /// Stage the next input on the GPU and return the wgpu buffer to fill.
    ///
    /// The caller imports the camera AHB as a `wgpu::Buffer` on this device,
    /// de-interleaves it into the returned buffer, and the next `process` call
    /// uses that tensor as its frame input.
    ///
    /// Scoped to this engine's telemetry slot: the staging readback and the
    /// `cube.client.flush()` wall inside land in this engine's line (the
    /// caller thread may be the presenter, not the frame worker).
    #[cfg(feature = "wgpu")]
    pub fn begin_gpu_input(
        &self,
        width: u32,
        height: u32,
    ) -> IspResult<crate::wgpu_output::WgpuTensorBuffer> {
        let _scope = telemetry::scoped(self.telemetry_tag);
        self.pipeline
            .as_ref()
            .ok_or_else(|| IspError::Config("Burn pixel pipeline is not built".into()))?
            .begin_gpu_input(width, height)
    }

    /// Abandon a staged GPU input because the caller's pass failed.
    #[cfg(feature = "wgpu")]
    pub fn cancel_gpu_input(&self) {
        if let Some(pipeline) = self.pipeline.as_ref() {
            pipeline.cancel_gpu_input();
        }
    }

    /// The device for this backend, creating the wgpu runtime once.
    fn backend_device(&mut self) -> IspResult<Device> {
        match self.backend {
            #[cfg(feature = "wgpu")]
            BurnBackend::Wgpu => {
                if let Some((device, setup)) = WGPU_SETUP.get() {
                    self.wgpu = Some((device.clone(), setup.clone()));
                    return Ok(device.clone());
                }
                // Two workers build engines concurrently: serialise the first
                // registration, then share it. Registering twice fails with
                // "Service already initialized".
                let _guard = WGPU_INIT.lock().unwrap_or_else(|error| error.into_inner());
                if let Some((device, setup)) = WGPU_SETUP.get() {
                    self.wgpu = Some((device.clone(), setup.clone()));
                    return Ok(device.clone());
                }
                // Pin the graphics API to Vulkan: the SPIR-V compiler is only
                // selected on a Vulkan runtime, and `Auto` would let wgpu
                // settle on another API (GLES) where naga translates WGSL.
                // `Device::vulkan` only builds the device descriptor; the
                // runtime is created here, so the API is pinned on the options.
                let (device, setup) = Device::wgpu_options()
                    .graphics_api(burn_dispatch::devices::WgpuBackend::Vulkan)
                    .init_with_setup()
                    .map_err(|error| to_isp_error(BurnEngineError::Backend(error.to_string())))?;
                // Which Vulkan ICD the engine actually loaded: the softisp
                // vulkan_loader picks between the staged Mesa Turnip HAL and
                // the vendor Adreno ICD, and "which driver handled this run"
                // is the first question a freeze/stall log has to answer
                // (design doc §6 follow-up (a)). Log the adapter/driver once,
                // from the app side, so the ICD is attributable without
                // logcat. Only the creating worker reaches this line (the
                // `WGPU_SETUP` fast paths above return first).
                let adapter = setup.adapter.get_info();
                log::info!(
                    "burn wgpu: Vulkan adapter {} ({:?}, vendor 0x{:04x} device 0x{:04x}), \
                     driver {} ({}), backend {:?}",
                    adapter.name,
                    adapter.device_type,
                    adapter.vendor,
                    adapter.device,
                    adapter.driver,
                    adapter.driver_info,
                    adapter.backend,
                );
                let _ = WGPU_SETUP.set((device.clone(), setup.clone()));
                self.wgpu = Some((device.clone(), setup));
                Ok(device)
            }
            backend => Ok(backend.device()),
        }
    }

    pub fn backend(&self) -> BurnBackend {
        self.backend
    }

    /// Run the expensive `features + infer` only every `n`-th frame,
    /// reusing the cached rectifier output in between (the per-frame
    /// `sanitize_ccm`/`guard_awb_gains` gatekeepers still run every frame).
    /// `n = 1` (default) runs it every frame.
    pub fn set_rectifier_stride(&self, n: usize) {
        self.rectifier_stride.store(n.max(1), Ordering::Relaxed);
    }

    /// Use an externally owned 3A controller shared with the other worker.
    pub fn share_controller(&mut self, controller: &Arc<Mutex<IspController>>) {
        self.controller = Arc::clone(controller);
    }

    /// Whether this engine updates the shared controller from its stats.
    ///
    /// Also stops the pipeline's host stats readback when disabled: the graph
    /// still computes the stats outputs, but `cat` + the reader thread are
    /// skipped, since this engine's controller update is a no-op anyway.
    pub fn set_stats_enabled(&mut self, enabled: bool) {
        self.stats_enabled = enabled;
        if let Some(pipeline) = self.pipeline.as_ref() {
            pipeline.set_stats_enabled(enabled);
        }
    }

    /// Compile the pipeline's kernels for `width`x`height` before the first
    /// frame (see `BurnPipeline::warm_up`).
    ///
    /// The warm-up frame is not a measurement: the engine's telemetry slot is
    /// scoped AND suppressed for its duration, so the frame's contributions
    /// (including its deferred stats readback, drained before
    /// `pipeline.warm_up` returns) drop instead of polluting the first real
    /// frame's timing line.
    pub fn warm_up(&self, width: u32, height: u32) {
        let Some(pipeline) = self.pipeline.as_ref() else {
            return;
        };
        let _suppressed = telemetry::suppress(self.telemetry_tag);
        let _scope = telemetry::scoped(self.telemetry_tag);
        match pipeline.warm_up(width, height) {
            Ok(()) => log::info!("burn warm-up done for {width}x{height}"),
            Err(error) => log::warn!("burn warm-up failed for {width}x{height}: {error}"),
        }
    }

    /// Self-verifying soak log: the rectifier feature metadata plus the
    /// ready-stats slot state the features were derived from, every 30th
    /// feature extraction, at INFO so a device soak proves the stats-slot
    /// feed (S3) works without external tooling (same visibility as the
    /// `burn context` line).
    ///
    /// `hist_sum` proves what the slot carried: the parse_stats
    /// normalization contract writes luminance fractions summing to ~1.0,
    /// while a raw pixel-count feed would sum to ~1e5. `source` mirrors
    /// `features::histogram_from_stats_or_raw`'s slot guard — the coarse
    /// slot is expanded only when valid and carrying a nonzero bin;
    /// anything else means `from_frame` used the per-frame raw-buffer
    /// fallback. Called under the caller's controller lock; adds no lock
    /// and no allocation beyond the format args.
    fn log_rectifier_metadata(features: &RectifierFeatures, controller: &IspController) {
        static METADATA_LOG_SEQ: AtomicU64 = AtomicU64::new(0);
        const METADATA_LOG_EVERY: u64 = 30;
        let seq = METADATA_LOG_SEQ.fetch_add(1, Ordering::Relaxed);
        if !seq.is_multiple_of(METADATA_LOG_EVERY) {
            return;
        }
        let ready = controller.ready_stats();
        let bright = features.metadata[8];
        let contrast = features.metadata[9];
        let noise = features.metadata[10];
        let hist_sum: f32 = ready.histogram.iter().sum();
        let from_slot = ready.histogram_valid && ready.histogram.iter().any(|&value| value > 0.0);
        log::info!(
            "rectifier metadata seq={seq} bright={bright:.4} contrast={contrast:.4} noise={noise:.4} \
             | slot: valid={} hist_sum={hist_sum:.4} source={}",
            ready.histogram_valid,
            if from_slot { "slot" } else { "raw" },
        );
    }

    fn predict(&self, params: &ProcessParams<'_>) -> IspResult<RectifierOutput> {
        let mut controller = self
            .controller
            .lock()
            .map_err(|_| IspError::Config("Burn controller mutex poisoned".into()))?;

        // Apply a prediction that finished on the background thread. The
        // change signal is computed here, where both values are known.
        let completed = self
            .rectifier_results
            .lock()
            .ok()
            .and_then(|results| results.as_ref().and_then(|rx| rx.try_recv().ok()));
        if let Some(output) = completed {
            let mut cached = self
                .cached_rectifier
                .lock()
                .map_err(|_| IspError::Config("Burn rectifier cache poisoned".into()))?;
            let change = cached
                .as_ref()
                .map_or(0.0, |old| rectifier_change(old, &output));
            self.rectifier_change
                .store(change.to_bits(), Ordering::Relaxed);
            *cached = Some(output);
        }

        // Cadence: submit the expensive features+infer only every stride-th
        // frame (and always the first), reusing the cached raw output in
        // between. The gatekeepers at the bottom still run every frame.
        let stride = self.rectifier_stride.load(Ordering::Relaxed).max(1);
        let frame_idx = self.rectifier_frame.fetch_add(1, Ordering::Relaxed);
        let cached = *self
            .cached_rectifier
            .lock()
            .map_err(|_| IspError::Config("Burn rectifier cache poisoned".into()))?;
        let run_infer = stride == 1 || frame_idx.is_multiple_of(stride);

        // A cached prediction exists and the cadence allows a fresh one: hand
        // it to the background thread instead of running it here.
        if run_infer
            && cached.is_some()
            && !self.rectifier_busy.load(Ordering::Acquire)
            && !self.rectifier_busy.swap(true, Ordering::AcqRel)
        {
            if let Some(jobs) = self.rectifier_jobs.as_ref() {
                let features_started = Instant::now();
                let features = RectifierFeatures::from_frame(params, &controller);
                self.predict_features_ns.store(
                    features_started.elapsed().as_nanos() as u64,
                    Ordering::Relaxed,
                );
                Self::log_rectifier_metadata(&features, &controller);
                if jobs.send(features).is_err() {
                    self.rectifier_busy.store(false, Ordering::Release);
                }
            }
        }

        let raw = if let Some(cached) = cached {
            // The background thread carries the neural work; this frame uses
            // the last completed prediction.
            self.predict_infer_ns.store(0, Ordering::Relaxed);
            cached
        } else {
            // First frame: nothing to reuse, so run it inline once.
            let model = self
                .model
                .as_ref()
                .ok_or_else(|| IspError::Config("Burn model is not built".into()))?;
            let features_started = Instant::now();
            let features = RectifierFeatures::from_frame(params, &controller);
            self.predict_features_ns.store(
                features_started.elapsed().as_nanos() as u64,
                Ordering::Relaxed,
            );
            Self::log_rectifier_metadata(&features, &controller);
            let infer_started = Instant::now();
            let output = model.infer(&features).map_err(to_isp_error)?;
            self.predict_infer_ns
                .store(infer_started.elapsed().as_nanos() as u64, Ordering::Relaxed);
            *self
                .cached_rectifier
                .lock()
                .map_err(|_| IspError::Config("Burn rectifier cache poisoned".into()))? =
                Some(output);
            output
        };

        // Last gatekeeper (every frame, fresh CCT): the neural CCM must pass
        // sanitize_ccm — the same goalkeeper the IspController path applies.
        // The clamp feedback is masked before it reaches the AWB reaction:
        // this CCM is a function of the CCT that reaction resets, so its
        // diagonal clamp must not drive the reset.
        let mut output = raw;
        let cct = controller.estimated_cct.unwrap_or(5500);
        // Validate the model's RAW matrix: sanitize_ccm repairs any matrix
        // into a neutral-preserving one, so only keep the neural CCM if it
        // passes is_usable_ccm. An unusable CCM keeps the controller CCM.
        if !is_usable_ccm(&output.ccm) && neural_ccm_warn_due() {
            log::warn!(
                "neural CCM {:?} is not usable; keeping the controller CCM",
                output.ccm
            );
        }
        // NOTE: do NOT replace output.ccm with controller CCM here — keep the
        // neural CCM prediction so that apply_runtime_inputs can tell whether
        // the neural CCM was usable via is_usable_ccm(&predicted.ccm).
        let mut flags = 0;
        let mut cct_ref = cct;
        if is_usable_ccm(&output.ccm) {
            cam_isp::ccm_engine::sanitize_ccm(
                &mut output.ccm,
                cct,
                "burn",
                Some(&mut flags),
                Some(&mut cct_ref),
            );
            let reaction = cam_isp::ccm_engine::neural_reaction_flags(flags);
            if reaction != 0 {
                controller.clamp_flags |= reaction;
                controller.clamp_cct_ref = cct;
            }
        }
        // Same last gatekeeper for WB: reference G=1, register range,
        // CCT-capped B — the invariants the rule-based path maintains.
        output.wb = cam_isp::controller::guard_awb_gains(
            &output.wb,
            controller.estimated_cct.unwrap_or(5500),
        );
        Ok(output)
    }

    pub(crate) fn tuned_params<'a>(
        &self,
        params: &'a ProcessParams<'a>,
        predicted: &RectifierOutput,
        isp_params: &'a cam_types::isp_params::IspParams,
    ) -> ProcessParams<'a> {
        let mut controller = self
            .controller
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());

        // Validate before feeding the EMA state: an unusable neural CCM must
        // neither poison `smoothed_ccm` nor overwrite the controller CCM that
        // the fallback branch keeps. `predict` already validates the raw
        // output; this rejects direct callers that bypass it.
        let neural = if rectifier_disabled() {
            None
        } else {
            validated_ccm(&predicted.ccm)
        };
        // Apply EMA smoothing to the usable neural predictions so rapid
        // frame-to-frame changes are limited (same running-contract EMA as the
        // ONNX path's set_onnx_awb_gains). Tone contrast/brightness/gamma
        // already come from the controller's parametric tone, smoothed
        // elsewhere.
        let ctrl: &mut cam_isp::controller::IspController = &mut controller;
        if let Some(ccm) = neural {
            ctrl.set_onnx_awb_gains(&predicted.wb, 0.3);
            ctrl.set_onnx_ccm(&ccm, 0.3);
        }

        let (controller_ccm, controller_awb, controller_tone, controller_scene) = (
            controller.get_ccm(),
            controller.get_awb_gains(),
            controller.get_tone_params(),
            controller.scene_change,
        );

        let mut tuned_isp = predicted.to_isp_params(isp_params);
        // The bypass switch feeds the controller branch below, which replaces
        // the predicted CCM, AWB and tone with the rule-based ones.
        let tone = cam_types::isp_params::ToneParams {
            contrast: controller_tone.contrast,
            brightness: controller_tone.brightness,
            gamma: controller_tone.gamma,
            black_crush: 0.0,
            white_clip: 1.0,
            curve_lut: Vec::new(),
        };
        tuned_isp.tone = tone;
        let (ccm, wb, process_tone) = match neural {
            Some(ccm) => {
                if is_usable_ccm(&ccm) {
                    // Neural CCM was usable — use neural CCM and neural WB.
                    (
                        ccm,
                        normalize_wb(predicted.wb),
                        predicted.to_process_tone_params(&params.tone_params),
                    )
                } else {
                    // Neural CCM was not usable — use controller CCM and AWB.
                    (
                        controller_ccm,
                        controller_awb,
                        predicted.to_process_tone_params(&params.tone_params),
                    )
                }
            }
            None => {
                static WARNED: Once = Once::new();
                if !rectifier_disabled() {
                    WARNED.call_once(|| {
                        log::warn!(
                            "neural CCM {:?} is not neutral-preserving; using the controller CCM, AWB and tone",
                            predicted.ccm
                        );
                    });
                }
                (controller_ccm, controller_awb, controller_tone)
            }
        };
        tuned_isp.wb = cam_types::isp_params::WbParams::new(wb[0], wb[1], wb[2]);
        tuned_isp.ccm = cam_types::isp_params::CcmParams::new(ccm);
        tuned_isp.saturation.factor = process_tone.saturation;
        tuned_isp.sharpen.amount = process_tone.sharpness;
        let bayer = gains_by_plane(&wb, params.bayer_pattern);
        ProcessParams {
            width: params.width,
            height: params.height,
            stride_width: params.stride_width,
            input_row_stride: params.input_row_stride,
            buf: params.buf,
            sensor_max: params.sensor_max,
            target_width: params.target_width,
            target_height: params.target_height,
            ccm_matrix: Some(ccm),
            tone_params: process_tone,
            bayer_gains: Some(bayer),
            awb_gains: Some(wb),
            bayer_pattern: params.bayer_pattern,
            analog_gain: params.analog_gain,
            scene_change: params
                .scene_change
                .max(controller_scene)
                .max(f32::from_bits(
                    self.rectifier_change.load(Ordering::Relaxed),
                )),
            lsc_gains: params.lsc_gains,
            blc_values: params.blc_values,
            warp_grid: params.warp_grid,
            warp_shading: params.warp_shading,
            input_buffer: params.input_buffer,
            output_buffer: params.output_buffer,
            input_ahb: params.input_ahb,
            output_ahb: params.output_ahb,
            output_format: params.output_format,
            timestamp_ns: params.timestamp_ns,
            isp_params: Some(tuned_isp),
        }
    }

    fn update_controller(&self, stats: &PipelineStats) -> IspResult<()> {
        if !self.stats_enabled {
            return Ok(());
        }
        let mut controller = self
            .controller
            .lock()
            .map_err(|_| IspError::Config("Burn controller mutex poisoned".into()))?;
        if let Some((rows, cols)) = stats.zone_dims {
            if rows > 0 && cols > 0 && !controller.zone_stats_enabled {
                controller.init_zone_stats(rows, cols);
            }
        }
        if let Some(means) = stats.channel_means {
            controller.update_channel_stats(&means);
        }
        if let Some(tone) = stats.tone_stats {
            controller.update_tone_stats(&[tone[0], tone[1], tone[2]]);
        }
        if let Some(histogram) = stats.histogram.as_ref() {
            controller.update_histogram(histogram);
        }
        // History: this feed was pulled (93a53ebe) because the zone tensor is
        // channel-major [1, C, rows, cols] while `PipelineStats.zone_stats`
        // decoded it as interleaved [R, G, B] — plane-mean slices posed as
        // per-zone RGB, which the zone-weighted AWB overwrite inside
        // `update_zone_stats` then chased as scene truth. The decode is honest
        // now (`pipeline/stats.rs::decode_zone_stats` folds the CFA planes to
        // RGB per zone) and the AWB overwrite was stripped from
        // `update_zone_stats` (80c54edd), so the feed is bookkeeping-only:
        // zone_rgb/zone_lum/zone_cct and the CCT clusters; `awb_gains` stay
        // owned by the channel-means AWB above.
        if let Some(zone_stats) = stats.zone_stats.as_ref() {
            controller.update_zone_stats(zone_stats);
        }
        // Fill the triple-buffered rolling-stats slot from the parsed stats:
        // features.rs reads the rectifier's histogram from `ready_stats()`,
        // and without this write the slot stays at its default placeholder
        // (the MNN path feeds it every stats frame). The histogram section
        // carries luminance fractions per the parse_stats normalization
        // contract; the features.rs estimators are sum-normalised, so counts
        // would compose equally. Zone stats are not written into the slot —
        // features.rs does not read them, and the controller's zone
        // bookkeeping is fed above — and `rotate_stats` below promotes the
        // written slot to ready.
        {
            let slot = controller.write_stats();
            if let Some(cm) = stats.channel_means {
                slot.channel_means = cm;
            }
            if let Some(ts) = stats.tone_stats {
                slot.tone_stats = ts;
            }
            if let Some(h) = stats.histogram {
                slot.histogram = h;
                slot.histogram_valid = true;
            }
        }
        controller.rotate_stats();
        Ok(())
    }

    /// Catch a preview that collapses to black although the input carries
    /// signal and the 3A metadata is known.
    ///
    /// This case should not happen - a non-trivial sensor signal with sane
    /// metadata has no path to an all-black output - so when it does, the
    /// cause is a control loop, not the scene. The loudest known loop is the
    /// AE latch: a saturated tone histogram pins `highlight_ratio` at 1.0,
    /// `hist_constrained_gain` drops to its 0.3 floor, exposure follows, and
    /// the darker frame keeps the same saturated bins, so the loop stays
    /// latched and the preview fades out. Logging the whole state once per
    /// second is what makes that visible after the fact.
    ///
    /// The channel, tone and histogram statistics are read at `aux_hook_src`
    /// (the head of the chain, right after BLC, pre-gain) - not from the
    /// display output - and the input estimate travels in the same
    /// [`PipelineStats`], so the trap only ever compares one frame with
    /// itself.
    ///
    /// The input estimate is best-effort: an AHB frame exposes only a
    /// zero-filled host placeholder, so the raw check simply finds no signal
    /// and only the AE-floor branch can fire.
    fn trap_black_output(&self, params: &ProcessParams<'_>, stats: &PipelineStats) {
        let Some(means) = stats.channel_means else {
            return;
        };
        let peak = means[0].max(means[1]).max(means[2]);
        if peak >= BLACK_OUTPUT_PEAK {
            return;
        }
        // One line per second: a long black stretch stays readable.
        static LAST: AtomicU64 = AtomicU64::new(0);
        let now = params.timestamp_ns;
        if now.saturating_sub(LAST.load(Ordering::Relaxed)) < 1_000_000_000 {
            return;
        }
        LAST.store(now, Ordering::Relaxed);

        let (gain, exposure, hl, lum, bayer, ccm, tone) = match self.controller.lock() {
            Ok(controller) => (
                controller.get_effective_exposure_gain(),
                controller.exposure_gain,
                controller.highlight_ratio,
                controller.avg_lum_mean,
                controller.get_awb_gains(),
                controller.get_ccm(),
                controller.get_tone_params(),
            ),
            Err(_) => return,
        };
        let hist = stats.histogram.unwrap_or([0.0; 16]);
        let context = format!(
            "ae=[exposure {exposure:.3} gain {gain:.3} hl {hl:.3} lum {lum:.3}] \
             tone=[c {:.3} b {:.3} g {:.3}] ccm={ccm:?} awb={bayer:?} \
             hist={hist:?} sensor_max={:.0}",
            tone.contrast, tone.brightness, tone.gamma, params.sensor_max
        );
        if let Some(report) = black_output_from_stats(stats, gain, hl) {
            let input = stats.input.unwrap_or(0.0);
            log::error!(
                "{}: input {input:.3} stats-tap means {means:?} {context}",
                report.headline()
            );
        }
    }

    fn process_frame(&self, params: &ProcessParams<'_>) -> IspResult<IspFrame> {
        let result = self.process_frame_inner(params);
        #[cfg(feature = "wgpu")]
        if result.is_err() {
            // A failed run may leave the staged GPU input unconsumed; clear it
            // so the next frame does not inherit a stale tensor.
            if let Some(pipeline) = self.pipeline.as_ref() {
                pipeline.cancel_gpu_input();
            }
        }
        result
    }

    fn process_frame_inner(&self, params: &ProcessParams<'_>) -> IspResult<IspFrame> {
        // Route this frame's telemetry hooks to this engine's slot: the
        // pipeline run/decode, the inline rectifier inference and the drain
        // probe all fire below, and the stats reader thread spawned by the
        // decode inherits the tag from this thread's scope.
        let _scope = telemetry::scoped(self.telemetry_tag);
        if !self.loaded {
            return Err(IspError::Config("Burn engine not initialized".into()));
        }

        let started = Instant::now();
        let pipeline = self
            .pipeline
            .as_ref()
            .ok_or_else(|| IspError::Config("Burn pixel pipeline is not built".into()))?;
        // Resolve the previous frame's stats first: that frame's display
        // readback already synchronised the queue, so this blocking copy is
        // off the visible path. Updating the controller here (before `predict`)
        // keeps it seeing every frame in order, one frame of pipelining later.
        let pending_stats = pipeline.take_pending_stats()?;
        if let Some(stats) = pending_stats.as_ref() {
            self.update_controller(stats)?;
            // After the controller consumed the stats, so the trap sees the
            // gains and highlight ratio this frame will run with.
            self.trap_black_output(params, stats);
        }
        let predict_started = Instant::now();
        let predicted = self.predict(params)?;
        let predict_ns = predict_started.elapsed().as_nanos() as u64;
        // Feed the lens focus position to the controller so LSC follows it;
        // `0.0` means "unknown" and leaves the exposure-based estimate.
        if let Some(isp) = params.isp_params.as_ref() {
            if let Ok(mut controller) = self.controller.lock() {
                controller.set_vcm_position(isp.vcm_position);
            }
        }
        let base_params = params
            .isp_params
            .clone()
            .unwrap_or_else(cam_types::isp_params::IspParams::identity);
        let tuned = self.tuned_params(params, &predicted, &base_params);
        // TODO(zero-copy-api): INPUT frame binding — `pipeline.run` below feeds
        // `params.buf`/`params.input_buffer` through `frame_tensor`
        // (pipeline/exec.rs), which stages an owned mmap INT32 plane and
        // uploads it per frame. Adopt `IspIoBuffer` (cam-types/src/isp_io.rs;
        // design docs/isp/20261220-unified-zero-copy-api-design.md) with
        // `IoBacking::Device` to bind the camera AHB/dma-buf directly: no
        // host staging copy/upload. Pass as `Option<IspIoBuffer>` input_io
        // alongside `ProcessParams` — do NOT edit its exhaustive struct
        // literals (61-site blast radius).
        let run_started = Instant::now();
        let output = pipeline.run(
            &tuned,
            tuned
                .isp_params
                .as_ref()
                .ok_or_else(|| IspError::Config("Burn ISP params are missing".into()))?,
            &self.controller,
        )?;
        let inference_ns = run_started.elapsed().as_nanos() as u64;
        let prep_ns = (run_started - started).as_nanos() as u64;
        let total_ns = started.elapsed().as_nanos() as u64;
        let phases = pipeline.last_phase_ns();
        // End-of-frame drain (telemetry-only): wait for everything this frame
        // submitted. A measurement probe, not production work — it forces the
        // CPU to wait for work the production path may overlap with the next
        // frame's upload (the stats worker is deliberately off the critical
        // path), so `drain_ms` reads as "cost if fully drained", not production
        // latency. Requires the telemetry switch AND its own opt-in
        // (`SOFTISP_BURN_DRAIN_PROBE`): a timing run without the probe keeps
        // the line but pays no per-frame wait. Needs a device A/B (fps + `burn
        // phases` with/without the probe) before any default-on discussion
        // (design §6 risk 1).
        #[cfg(feature = "wgpu")]
        if telemetry::enabled() && drain_probe_enabled() {
            if let Some((_, setup)) = self.wgpu.as_ref() {
                let drain_started = Instant::now();
                if let Err(error) = setup
                    .device
                    .poll(burn_wgpu::wgpu::PollType::wait_indefinitely())
                {
                    log::warn!("burn telemetry drain poll failed: {error}");
                }
                telemetry::note_drain(drain_started.elapsed().as_nanos() as u64);
            }
        }
        static PHASE_LOG_SEQ: AtomicU64 = AtomicU64::new(0);
        let seq = PHASE_LOG_SEQ.fetch_add(1, Ordering::Relaxed);
        if seq < 3 || seq.is_multiple_of(10) {
            let ms = |ns: u64| ns as f64 / 1e6;
            let features = self.predict_features_ns.load(Ordering::Relaxed);
            let rectifier = self.predict_infer_ns.load(Ordering::Relaxed);
            let rp = self
                .model
                .as_ref()
                .map(|model| model.phase_ns())
                .unwrap_or([0; 4]);
            log::info!(
                "burn phases: stats {:.1} (deferred) | predict {:.1} ms [features {:.1} + rectifier {:.1} \
                 (up {:.1} + fwd {:.1} + first {:.1} + rest {:.1}) + guard {:.1}] \
                 tuned {:.1} | run upload {:.1} + forward {:.1} + decode {:.1}",
                ms(phases[3]),
                ms(predict_ns),
                ms(features),
                ms(rectifier),
                ms(rp[0]),
                ms(rp[1]),
                ms(rp[2]),
                ms(rp[3]),
                ms(predict_ns.saturating_sub(features + rectifier)),
                ms(prep_ns
                    .saturating_sub(predict_ns)
                    .saturating_sub(phases[3])),
                ms(phases[0]),
                ms(phases[1]),
                ms(phases[2]),
            );
        }
        // Per-frame GPU sync telemetry (gated by `SOFTISP_VK_TIMING`, default
        // off): per-source columns, NOT folded — `stats_ms` stays its own
        // column so the deferred readback's frame skew stays visible (design §6
        // risk 5). `wait_ms` already FOLDS `display_ms` + `rect_ms` + `drain_ms`
        // (+ unattributed), so comparing against tract is either `drain_ms` vs
        // tract's `wait_ms` (both are queue-completion polls; drain is coarser,
        // design §6 risk 3) or `(wait_ms + stats_ms)` as burn's total same-frame
        // GPU-sync cost vs tract's `wait_ms` PLUS tract's unreported readback
        // waits (tract's known under-count) — never summing display/rect on top
        // of wait (design §6 risk 6b, corrected 2026-12-20). `fwd_ms` is the
        // phase-1 submit proxy: forward wall + `cube.client.flush()` wall.
        // The label carries the engine's backend id (`burn_cpu` /
        // `burn_vulkan` / `burn_wgpu`): the columns are recorded on every
        // backend, but only the GPU backends' drain/sync columns describe GPU
        // waits — a CPU line's `drain_ms=0` is the wgpu-only drain probe being
        // absent, not a free drain — so the tag keeps the CPU phase walls
        // visible without letting their lines be compared against tract's
        // wgpu-only ones. `gpu_ms` is the device-timestamp span inside
        // `fwd_ms` (cubecl profile window over the forward replay): `gpu_ms ≈
        // fwd_ms` means the forward wall is GPU execution, `gpu_ms ≪ fwd_ms`
        // means it is CPU submission/queue latency. It reads 0 when the
        // adapter has no `TIMESTAMP_QUERY`. `pack_ms` is the display pack
        // op-chain encode: the readback that drains it is `display_ms`, so
        // pack_ms ≪ display_ms means the decode is waiting, not packing. The
        // trailing `engine=<tag>` field
        // separates the two ping-pong engines' lines (per-engine accumulator
        // slots, keyed by construction order). New columns are only ever
        // APPENDED at the end of the line (the `pack_ms`, `engine=` and now
        // `decode_*_ms` rule) so the existing column set and order stay stable
        // for device-log parsing: the four `decode_*_ms` columns follow
        // `engine=` and split the bench's `decode` phase wall into `decode()`'s
        // three mutually exclusive branches — `decode_image_ms` (AHB image
        // write), `decode_stage_ms` (staged GPU display), `decode_host_ms`
        // (host readback + row copy) — plus `decode_host_write_ms`, the host
        // branch minus its readback (`display_ms`, the only `note_display`
        // source), i.e. the copy/write half. `decode_stage_reshape_ms` /
        // `decode_stage_buffer_ms` then split `decode_stage_ms` itself (they
        // nest inside it, so they do not add to the frame total); the buffer
        // column contains the flush that also feeds `fwd_ms`. The final
        // `pack_wait_ms` is the deferred image-pack wait: the wall the next
        // frame's backpressure valve, the per-frame `flush_pending_display`
        // flush, or teardown spent completing a pack this engine submitted
        // without waiting inline — it never folds into `wait_ms` (that
        // contract is same-frame waits). `decode_image_reshape_ms` /
        // `decode_image_flush_ms` / `decode_image_submit_ms` then split
        // `decode_image_ms` itself (they nest inside it): the permuted-layout
        // reshape copy, the `wgpu_tensor_buffer` resolve (whose flush also feeds
        // `fwd_ms`), and the encoder+submit — so the residual image-branch cost
        // is attributable without another run.
        if telemetry::enabled() {
            let snapshot = telemetry::take_frame(self.telemetry_tag);
            let ms = |ns: u64| ns as f64 / 1e6;
            log::info!(
                "{} timing: fwd_ms={:.3} gpu_ms={:.3} wait_ms={:.3} drain_ms={:.3} \
                 display_ms={:.3} stats_ms={:.3} rect_ms={:.3} dispatches≈{} \
                 upload_bytes={} readback_bytes={} sync_points={} gpu_input={} gpu_display={} \
                 pack_ms={:.3} engine={} decode_image_ms={:.3} decode_stage_ms={:.3} \
                 decode_host_ms={:.3} decode_host_write_ms={:.3} \
                 decode_stage_reshape_ms={:.3} decode_stage_buffer_ms={:.3} \
                 pack_wait_ms={:.3} decode_image_reshape_ms={:.3} \
                 decode_image_flush_ms={:.3} decode_image_submit_ms={:.3}",
                self.backend.id(),
                ms(snapshot.fwd_ns),
                ms(snapshot.gpu_ns),
                ms(snapshot.wait_ns),
                ms(snapshot.drain_ns),
                ms(snapshot.display_ns),
                ms(snapshot.stats_ns),
                ms(snapshot.rect_ns),
                snapshot.dispatches,
                snapshot.upload_bytes,
                snapshot.readback_bytes,
                snapshot.sync_points,
                snapshot.gpu_input as u8,
                snapshot.gpu_display as u8,
                ms(snapshot.pack_ns),
                self.telemetry_tag,
                ms(snapshot.decode_image_ns),
                ms(snapshot.decode_stage_ns),
                ms(snapshot.decode_host_ns),
                ms(snapshot.decode_host_ns.saturating_sub(snapshot.display_ns)),
                ms(snapshot.decode_stage_reshape_ns),
                ms(snapshot.decode_stage_buffer_ns),
                ms(snapshot.pack_wait_ns),
                ms(snapshot.decode_image_reshape_ns),
                ms(snapshot.decode_image_flush_ns),
                ms(snapshot.decode_image_submit_ns),
            );
        }

        let aux_stats = pending_stats.as_ref();
        let tone_stats = aux_stats.and_then(|stats| stats.tone_stats).map(|stats| {
            let [mean, min, max, ..] = stats;
            [mean, min, max]
        });
        // TODO(zero-copy-api): OUTPUT frame production — the decode phase hands
        // back mapping-backed bytes (`output.external`) or an owned `Vec`
        // assigned below. Adopt `IspIoBuffer` (cam-types/src/isp_io.rs; design
        // docs/isp/20261220-unified-zero-copy-api-design.md) with a `Device`
        // output buffer so the display AHB is written in place — no host
        // readback/copy — and its `release` fence signalled. Pass as
        // `Option<IspIoBuffer>` output_io alongside `ProcessParams` (do NOT
        // edit its exhaustive struct literals — 61-site blast radius).
        let mut frame = IspFrame::new_external(output.width, output.height, FrameFormat::Rgba8888);
        // The decode phase hands back mapping-backed bytes; the external
        // branch keeps `data` empty because the pixels live in the caller's
        // buffer (`external_data`).
        frame.data = if output.external.is_some() {
            FrameBytes::default()
        } else {
            output.data
        };
        frame.float_data = output.float_data;
        frame.external_data = output.external;
        frame.aux = Some(IspAuxOutput {
            // The stats readback happens after the previous frame was
            // presented, so frame N reports frame N-1's measurements (one
            // frame of lag). The controller is not lagged: it is updated
            // before `predict`.
            channel_means: aux_stats.and_then(|stats| stats.channel_means),
            tone_stats,
            wb_gains: Some(predicted.wb),
            histogram: aux_stats
                .and_then(|stats| stats.histogram)
                .map(|histogram| histogram.to_vec()),
            zone_stats: aux_stats.and_then(|stats| stats.zone_stats.clone()),
            ae_gain: None,
            calibration_stats: aux_stats.and_then(|stats| stats.calibration),
            stats_measured: aux_stats.is_some(),
            timing: Some(FramePhaseTimings {
                setup_ns: prep_ns.saturating_sub(phases[3]),
                tensor_upload_ns: phases[0],
                inference_ns: phases[1],
                output_copy_ns: phases[2],
                readback_ns: phases[3],
                ..Default::default()
            }),
            ..Default::default()
        });
        frame.params = tuned
            .isp_params
            .clone()
            .unwrap_or_else(cam_types::isp_params::IspParams::identity);
        frame.timestamp_ns = params.timestamp_ns;
        frame.prep_duration_ns = prep_ns;
        frame.inference_duration_ns = inference_ns;
        frame.total_duration_ns = total_ns;
        Ok(frame)
    }
}

impl IspEngine for BurnEngine {
    fn backend_name(&self) -> &'static str {
        self.backend.id()
    }

    fn priority(&self) -> i32 {
        BURN_PRIORITY
    }

    fn is_loaded(&self) -> bool {
        self.loaded
    }

    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }

    fn flush_pending_display(&self) -> bool {
        // The deferred image-path pack waits live behind the wgpu setup;
        // without it every pack waited inline and there is nothing pending.
        #[cfg(feature = "wgpu")]
        if let Some(pipeline) = self.pipeline.as_ref() {
            return pipeline.flush_pending_display();
        }
        true
    }

    fn build(
        &mut self,
        mut pipeline_head: Box<dyn IspBlock>,
        mut aux_blocks: Vec<Box<dyn IspBlock>>,
        warp_block: Option<Box<dyn IspBlock>>,
        opset_version: i64,
    ) -> IspResult<()> {
        // The session build records the telemetry dispatch bound into this
        // engine's slot (`RuntimeSession::from_lowered` ← `BurnPipeline::new`
        // below), so the build runs under the engine's scope.
        let _scope = telemetry::scoped(self.telemetry_tag);
        if warp_block.is_some() {
            return Err(IspError::Unsupported(
                "Burn pixel pipeline does not support a GDC warp block".into(),
            ));
        }
        // Derive the decode contract from the assembled chain shape (head +
        // next() links, then aux blocks), mirroring BurnPipeline's assembly.
        let mut chain: Vec<&dyn IspBlock> = Vec::with_capacity(1 + aux_blocks.len());
        let mut current: Option<&dyn IspBlock> = Some(pipeline_head.as_ref());
        while let Some(block) = current {
            chain.push(block);
            current = block.next().map(|b| b.as_ref());
        }
        for aux in &aux_blocks {
            chain.push(aux.as_ref());
        }
        self.mode = derive_pipeline_mode(&chain);
        // Profiles request fused `isp.*` ops for the MNN path, but the committed
        // Burn models are generated from the primitive form of the same chains.
        // Retarget exactly like `build.rs` does before matching the chain.
        pipeline_head.set_opset_mode(BlockOpsetMode::Primitive);
        for block in &mut aux_blocks {
            block.set_opset_mode(BlockOpsetMode::Primitive);
        }
        let device = self.backend_device()?;
        // Default path: IR-IR runtime graph (ONNX composed at launch, lowered
        // to Burn IR). The build-time generated Rust models are maintenance-
        // only fallback (see docs/architecture/CAM_BURN_RUNTIME_GRAPH_PLAN.md).
        let runtime_graph = cfg!(feature = "burn-runtime-graph") && runtime_graph_enabled();
        if cfg!(feature = "burn-runtime-graph") {
            log::info!(
                "Burn IR-IR runtime graph: {} (generated fallback is maintenance-only)",
                if runtime_graph {
                    "on (default)"
                } else {
                    "off, forcing fallback"
                }
            );
        } else {
            log::warn!(
                "Burn IR-IR runtime graph feature not compiled; using generated model fallback (maintenance-only)"
            );
        }
        // Latch the telemetry switch once per build, only-on like tract's
        // `set_queue_timing`: the flag is fixed for the process lifetime, so a
        // later engine rebuild never turns a running session off. Latched
        // before `BurnPipeline::new` because the runtime-graph session build
        // already records the telemetry dispatch bound.
        if burn_vk_timing() {
            telemetry::set_enabled(true);
        }
        #[cfg(feature = "wgpu")]
        if drain_probe_enabled() {
            log::info!(
                "burn drain probe ON: the per-frame device poll(wait) is a measurement \
                 (drain_ms), not production latency - do not compare fps from this run"
            );
        }
        let pipeline = BurnPipeline::new(
            pipeline_head.as_ref(),
            &aux_blocks,
            device.clone(),
            opset_version,
            self.backend.quantize_on_gpu(),
            runtime_graph,
        )?;
        // The AHB output import needs the raw Vulkan handles behind the Burn
        // device; only the wgpu backend has them (and `as_hal` only matches
        // inside this library, where wgpu is one crate instance).
        #[cfg(feature = "wgpu")]
        if let Some((_, setup)) = self.wgpu.as_ref() {
            pipeline.set_wgpu_setup(setup.clone(), self.telemetry_tag);
        }
        // The controller MLP runs on the CPU device, never the frame
        // pipeline's: its inference ends in a synchronous readback, which on
        // the shared wgpu queue would serialize behind the frame's GPU work.
        // Features come off the frame as host data and the 20 predicted
        // params go back as host data, so no tensor crosses the boundary
        // (A2a, docs/performance/20261224-realtime-redesign-plan.md).
        let config = RectifierConfig::default();
        pipeline.set_stats_stride(stats_stride_from_env());
        pipeline.set_stats_enabled(self.stats_enabled);
        self.pipeline = Some(pipeline);
        // The neural controller runs on its own thread: `infer` ends in a
        // synchronous readback, which would otherwise stall this worker
        // between the frame's upload and forward.
        let model = Arc::new(IspRectifier::new(config));
        let (job_tx, job_rx) = std::sync::mpsc::channel::<RectifierFeatures>();
        let (out_tx, out_rx) = std::sync::mpsc::channel::<RectifierOutput>();
        let worker_model = Arc::clone(&model);
        let worker_busy = Arc::clone(&self.rectifier_busy);
        // The rectifier worker is engine-spawned: scope the thread to this
        // engine's telemetry slot for its whole life, so the inference
        // upload/readback hooks (`model.rs`) land in this engine's line.
        let worker_tag = self.telemetry_tag;
        std::thread::Builder::new()
            .name("burn-rectifier".into())
            .spawn(move || {
                let _scope = telemetry::scoped(worker_tag);
                while let Ok(features) = job_rx.recv() {
                    match worker_model.infer(&features) {
                        Ok(output) => {
                            let _ = out_tx.send(output);
                        }
                        Err(error) => log::warn!("rectifier inference failed: {error}"),
                    }
                    worker_busy.store(false, Ordering::Release);
                }
            })
            .map_err(|error| IspError::Config(format!("spawn rectifier thread: {error}")))?;
        self.rectifier_jobs = Some(job_tx);
        *self
            .rectifier_results
            .lock()
            .map_err(|_| IspError::Config("Burn rectifier results mutex poisoned".into()))? =
            Some(out_rx);
        self.model = Some(model);
        // A rebuilt model invalidates any cached rectifier prediction.
        *self
            .cached_rectifier
            .lock()
            .map_err(|_| IspError::Config("Burn rectifier cache poisoned".into()))? = None;
        self.rectifier_frame.store(0, Ordering::Relaxed);
        self.loaded = true;
        Ok(())
    }

    /// C5 S3: build from a plain-data `ChainRequest`. Constructs Burn's
    /// canonical chain from `req.profile` (profile.label + stats flag →
    /// PipelineKind), retargets to Primitive, and runs the existing
    /// `BurnPipeline::new` + kind-detection path.
    fn build_from(&mut self, req: crate::engine::ChainRequest) -> IspResult<()> {
        // Build Burn's own canonical chain from the descriptor's profile.
        let mut all: Vec<Box<dyn IspBlock>> = if req.profile.label == "STATS" {
            req.profile
                .build_stats_only_blocks(req.width, req.height, req.bayer_pattern)
        } else {
            let mut blocks = req
                .profile
                .build_blocks(req.width, req.height, req.bayer_pattern);
            blocks.extend(
                req.profile
                    .build_aux_blocks(req.height as i64, req.width as i64),
            );
            blocks
        };

        // Split head from aux (head carries next() links for the rest).
        // build_blocks returns head-first: [head, block2, ..., aux_m].
        // build_stats_only_blocks also returns head-first.
        let mut head = all.remove(0);
        let mut aux_blocks = all;

        // Derive the decode contract from the assembled chain shape.
        let mut chain: Vec<&dyn IspBlock> = Vec::with_capacity(1 + aux_blocks.len());
        let mut current: Option<&dyn IspBlock> = Some(head.as_ref());
        while let Some(block) = current {
            chain.push(block);
            current = block.next().map(|b| b.as_ref());
        }
        for aux in &aux_blocks {
            chain.push(aux.as_ref());
        }
        self.mode = derive_pipeline_mode(&chain);

        // Burn rejects a GDC warp block.
        if head.id() == "warp" || aux_blocks.iter().any(|b| b.id() == "warp") {
            return Err(IspError::Unsupported(
                "Burn pixel pipeline does not support a GDC warp block".into(),
            ));
        }

        // Retarget to Primitive (committed Burn models are primitive form).
        head.set_opset_mode(BlockOpsetMode::Primitive);
        for block in &mut aux_blocks {
            block.set_opset_mode(BlockOpsetMode::Primitive);
        }

        let device = self.backend_device()?;
        let runtime_graph = cfg!(feature = "burn-runtime-graph") && runtime_graph_enabled();
        if cfg!(feature = "burn-runtime-graph") {
            log::info!(
                "Burn IR-IR runtime graph: {} (generated fallback is maintenance-only)",
                if runtime_graph {
                    "on (default)"
                } else {
                    "off, forcing fallback"
                }
            );
        } else {
            log::warn!(
                "Burn IR-IR runtime graph feature not compiled; using generated model fallback (maintenance-only)"
            );
        }
        if burn_vk_timing() {
            telemetry::set_enabled(true);
        }
        #[cfg(feature = "wgpu")]
        if drain_probe_enabled() {
            log::info!(
                "burn drain probe ON: the per-frame device poll(wait) is a measurement \
                 (drain_ms), not production latency - do not compare fps from this run"
            );
        }
        let pipeline = BurnPipeline::new(
            head.as_ref(),
            &aux_blocks,
            device.clone(),
            req.opset_version,
            self.backend.quantize_on_gpu(),
            runtime_graph,
        )?;
        #[cfg(feature = "wgpu")]
        if let Some((_, setup)) = self.wgpu.as_ref() {
            pipeline.set_wgpu_setup(setup.clone(), self.telemetry_tag);
        }
        pipeline.set_stats_stride(stats_stride_from_env());
        pipeline.set_stats_enabled(self.stats_enabled);
        self.pipeline = Some(pipeline);
        // Rectifier setup (same as build's tail).
        let config = RectifierConfig::default();
        let model = Arc::new(IspRectifier::new(config));
        let (job_tx, job_rx) = std::sync::mpsc::channel::<RectifierFeatures>();
        let (out_tx, out_rx) = std::sync::mpsc::channel::<RectifierOutput>();
        let worker_model = Arc::clone(&model);
        let worker_busy = Arc::clone(&self.rectifier_busy);
        let worker_tag = self.telemetry_tag;
        std::thread::Builder::new()
            .name("burn-rectifier".into())
            .spawn(move || {
                let _scope = telemetry::scoped(worker_tag);
                while let Ok(features) = job_rx.recv() {
                    match worker_model.infer(&features) {
                        Ok(output) => {
                            let _ = out_tx.send(output);
                        }
                        Err(error) => log::warn!("rectifier inference failed: {error}"),
                    }
                    worker_busy.store(false, Ordering::Release);
                }
            })
            .map_err(|error| IspError::Config(format!("spawn rectifier thread: {error}")))?;
        self.rectifier_jobs = Some(job_tx);
        *self
            .rectifier_results
            .lock()
            .map_err(|_| IspError::Config("Burn rectifier results mutex poisoned".into()))? =
            Some(out_rx);
        self.model = Some(model);
        *self
            .cached_rectifier
            .lock()
            .map_err(|_| IspError::Config("Burn rectifier cache poisoned".into()))? = None;
        self.rectifier_frame.store(0, Ordering::Relaxed);
        self.loaded = true;
        Ok(())
    }

    fn controller(&self) -> &Mutex<IspController> {
        self.controller.as_ref()
    }

    fn process(&self, params: &ProcessParams<'_>) -> IspResult<IspFrame> {
        // The first frame compiles every kernel, and a frame that never
        // returns is otherwise invisible in the log: bracket the work.
        let n = self
            .frames_done
            .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        if n == 0 {
            log::info!("burn: first frame {}x{} start", params.width, params.height);
        }
        let start = std::time::Instant::now();
        let result = self.process_frame(params);
        let ms = start.elapsed().as_millis();
        if n == 0 || ms > 1000 {
            match &result {
                Ok(_) => log::info!("burn: frame {n} done in {ms} ms"),
                Err(error) => log::warn!("burn: frame {n} failed in {ms} ms: {error}"),
            }
        }
        result
    }

    fn process_with_io(&self, params: &ProcessParams<'_>, io: &IspIo) -> IspResult<IspFrame> {
        if io.is_empty() {
            return self.process(params);
        }
        // The fd-only handles need CPU mappings that outlive the param fold:
        // the mappings are owned here and dropped (munmap) after the frame
        // is processed.
        let mut mappings = IoFdMappings::default();
        let mapped = io_mapped_params(params, io, &mut mappings, None)?;
        self.process(&mapped)
    }

    fn share_controller(&mut self, controller: &Arc<Mutex<IspController>>) {
        BurnEngine::share_controller(self, controller)
    }

    fn set_stats_enabled(&mut self, enabled: bool) {
        BurnEngine::set_stats_enabled(self, enabled)
    }

    fn pipeline_mode(&self) -> PipelineMode {
        self.mode
    }

    fn warm_up(&self, width: u32, height: u32) {
        BurnEngine::warm_up(self, width, height)
    }

    #[cfg(feature = "wgpu")]
    fn as_gpu(&self) -> Option<&dyn cam_isp::engine::GpuEngine> {
        Some(self)
    }
}

/// Fold the zero-copy handles into the legacy `ProcessParams` fields Burn reads.
///
/// `ProcessParams` keeps its shape (exhaustive literals across the workspace),
/// so this is where a Burn caller's [`IspIo`] becomes the
/// `input_buffer`/`output_buffer`/`input_ahb`/`output_ahb` fields the pipeline
/// already consumes. Fields `io` does not set stay as the caller supplied them.
///
/// The handles are fd-only (the flat `IspIoBuffer`: a dma-buf fd or a
/// memfd — no `Ptr`/`Fd` enum): each fd is mapped for the duration of the
/// frame (`mappings`, munmap on drop) — the CPU-access step on the fd — and
/// the mapping pointer feeds the legacy fields: `Host` (memfd) →
/// `input_buffer`/`output_buffer`; `Device` (dma-buf) → `input_ahb`/
/// `output_ahb` (a CPU view carrying the fence pair + the row stride; the GPU
/// zero-copy import and the exec.rs input_buffer pairing stay the pipeline's
/// documented limits).
///
/// The layout fields are folded in:
/// - **Extent:** `layout.width`/`height` fill `width`/`height` only when the
///   caller left them zero, input handle first then output; a non-zero param
///   always wins.
/// - **Format:** on the output side `layout.format` fills `output_format` only
///   when the caller left the default (`Bgra`) and the format has an exact
///   `OutputFormat` counterpart (see [`output_format_of`]).
/// - **Input stride:** `layout.stride` fills `input_row_stride` when the
///   caller left it `0` (the mapping's real row pitch); an explicit value
///   always wins. `ProcessParams::new` defaults it to `width * 2`, so a
///   padded host caller must pass `0` (or the stride itself) for the layout
///   to apply.
/// - **Output stride:** there is no `output_row_stride` field in
///   `ProcessParams`. Only a `Device` output carries `layout.stride`, via
///   [`AhbBinding::row_stride`] on `output_ahb` (the display decode's stride
///   source). A `Host` output is written tightly packed; a non-zero layout
///   stride there is dropped with a one-shot warning rather than mislabeled
///   onto `output_ahb` (which means AHB memory).
///
/// # Fences (honest limits)
///
/// The tokens ride only on the `Device` bindings: `ProcessParams` has no
/// host-fence field, so a `Host` handle's acquire/release are dropped.
/// `AhbFenceTokens` carries ONE generation shared by both tokens, so
/// [`ahb_fences`] preserves the pair only when the generations agree (an
/// absent token is normalized to `NONE`); a split valid pair is dropped with
/// a one-shot warning. Burn does not wait the acquire fence or signal the
/// release fence itself yet — it only forwards the tokens to consumers such
/// as MNN's staged path.
///
/// # GPU zero-copy: what stays BLOCKED on this device
///
/// The `Device` branch below is a CPU view, not a GPU import:
/// - The Adreno GPU on this device does not expose
///   `VK_EXT_external_memory_dma_buf` (the direct-vulkan device tests skip on
///   `supports_dma_buf`), so a dma-buf fd cannot be imported as GPU memory.
/// - Android's working external-memory route is
///   `VK_ANDROID_external_memory_android_hardware_buffer`, which imports an
///   **AHB handle** (what `AhbBinding.ptr` carries on the MNN path); the
///   fd-only `IspIoBuffer` does not carry that handle.
///
/// A future fix needs one of: (a) a platform-specific AHB handle alongside
/// the fd in the handle (an extra optional field or a handle variant), or
/// (b) an AHB→fd bridge at the boundary that also yields the AHB handle for
/// import. The output side additionally needs the image-write path (the
/// display AHB is a `GPU_FRAMEBUFFER`/`GPU_SAMPLED_IMAGE` image; the
/// storage-buffer pack path is gralloc-blocked) and a real release signal
/// (semaphore export), per `docs/isp/20261220-burn-zero-copy-output-audit.md`.
fn io_mapped_params<'a>(
    params: &ProcessParams<'a>,
    io: &IspIo,
    mappings: &mut IoFdMappings,
    // AHB-described row stride (bytes) from `AHardwareBuffer_describe`.
    //
    // cam-burn cannot resolve the AHB on host — fd-based describe is
    // Android-only and lives in `cam-native-android` (dev-dependency only) —
    // so the caller passes `None` there and the fold falls back to
    // `IoLayout.stride` exactly as before. On Android a caller that has
    // described the AHB passes `Some`, and the shared handle's precedence
    // (`IspIoBuffer::row_stride_or`) lets the AHB stride win over the layout
    // stride.
    ahb_stride: Option<u32>,
) -> IspResult<ProcessParams<'a>> {
    let mut input_buffer = params.input_buffer;
    let mut output_buffer = params.output_buffer;
    let mut input_ahb = params.input_ahb;
    let mut output_ahb = params.output_ahb;
    let mut width = params.width;
    let mut height = params.height;
    let mut input_row_stride = params.input_row_stride;
    let mut output_format = params.output_format;

    for buffer in [io.input.as_ref(), io.output.as_ref()]
        .into_iter()
        .flatten()
    {
        if width == 0 {
            width = buffer.layout.width;
        }
        if height == 0 {
            height = buffer.layout.height;
        }
    }

    if let Some(buffer) = io.input.as_ref() {
        let mapping = map_io_fd(buffer, "input")?;
        // The input mapping's real row pitch: honored only when the caller
        // left `input_row_stride` unset (an explicit value wins). Applies to
        // both backings - a `Device` CPU view reads rows exactly like a
        // `Host` memfd.
        // Row stride through the shared handle: the AHB-described stride
        // (when the caller resolved it) wins over `layout.stride`; on host
        // `ahb_stride` is `None` so the layout stride applies unchanged.
        input_row_stride = fold_input_row_stride(
            input_row_stride,
            buffer.row_stride_or(ahb_stride, buffer.layout.stride),
        );
        match buffer.backing {
            IoBacking::Host => input_buffer = Some((mapping.ptr, buffer.len)),
            IoBacking::Device => {
                let fences = ahb_fences(buffer);
                // TODO(zero-copy-api): this binding is a CPU view, not a GPU
                // import: `ptr` is the mmap of the fd, NOT an AHB handle.
                // GPU zero-copy stays BLOCKED on this device (no
                // VK_EXT_external_memory_dma_buf) and the AHB import route
                // needs the AHB handle the fd-only API does not carry - see
                // the `io_mapped_params` doc for the future fix shape. Never
                // hand this binding to MNN's AHB import.
                input_ahb = Some(
                    AhbBinding::new(mapping.ptr.cast(), buffer.len, fences)
                        .with_row_stride(buffer.row_stride_or(ahb_stride, buffer.layout.stride)),
                )
            }
        }
        mappings.input = Some(mapping);
    }
    if let Some(buffer) = io.output.as_ref() {
        let mapping = map_io_fd(buffer, "output")?;
        match buffer.backing {
            IoBacking::Host => {
                output_buffer = Some((mapping.ptr, buffer.len));
                // No output_row_stride field exists to carry this: the decode
                // reads a stride only from `output_ahb.row_stride`, and a
                // Host handle must not claim to be AHB memory. Say so once
                // instead of silently shearing a padded output.
                if buffer.layout.stride > 0 {
                    static STRIDE_WARNED: Once = Once::new();
                    STRIDE_WARNED.call_once(|| {
                        log::warn!(
                            "IspIo host output layout stride {} cannot be honored: \
                             ProcessParams has no output row stride, rows are written \
                             tightly packed",
                            buffer.layout.stride
                        );
                    });
                }
            }
            IoBacking::Device => {
                let fences = ahb_fences(buffer);
                output_ahb = Some(
                    AhbBinding::new(mapping.ptr.cast(), buffer.len, fences)
                        .with_row_stride(buffer.row_stride_or(ahb_stride, buffer.layout.stride)),
                )
            }
        }
        mappings.output = Some(mapping);
        if output_format == OutputFormat::default() {
            output_format = output_format_of(buffer.layout.format).unwrap_or(output_format);
        }
    }

    Ok(ProcessParams {
        width,
        height,
        stride_width: params.stride_width,
        input_row_stride,
        buf: params.buf,
        sensor_max: params.sensor_max,
        target_width: params.target_width,
        target_height: params.target_height,
        ccm_matrix: params.ccm_matrix,
        tone_params: params.tone_params.clone(),
        bayer_gains: params.bayer_gains,
        awb_gains: params.awb_gains,
        bayer_pattern: params.bayer_pattern,
        analog_gain: params.analog_gain,
        scene_change: params.scene_change,
        lsc_gains: params.lsc_gains,
        blc_values: params.blc_values,
        warp_grid: params.warp_grid,
        warp_shading: params.warp_shading,
        input_buffer,
        output_buffer,
        input_ahb,
        output_ahb,
        output_format,
        timestamp_ns: params.timestamp_ns,
        isp_params: params.isp_params.clone(),
    })
}

/// Exact `FrameFormat` -> `OutputFormat` counterparts for the output side.
///
/// Only the u8 display encodings have a lossless match: `Rgba8888` -> `Rgba`
/// and `Rgb888` -> `Rgb`. The rest have none: `Yuv420888` has no YUV
/// `OutputFormat`; `NchwFloat` is a tensor layout, not a pixel packing (the
/// `Float*` formats are f32 planar RGB/BGRA, not NCHW); `RawSensor`/`Raw10`/
/// `Raw12` describe Bayer *input*, and `PackedRgb` is INT32-packed RGB, not raw
/// Bayer. Conversely `FrameFormat` has no BGRA/ARGB/ABGR/f16 variants.
fn output_format_of(format: FrameFormat) -> Option<OutputFormat> {
    match format {
        FrameFormat::Rgba8888 => Some(OutputFormat::Rgba),
        FrameFormat::Rgb888 => Some(OutputFormat::Rgb),
        FrameFormat::Yuv420888
        | FrameFormat::NchwFloat
        | FrameFormat::RawSensor
        | FrameFormat::Raw10
        | FrameFormat::Raw12 => None,
    }
}

/// Map one io fd for the duration of a frame (the CPU-access step on the
/// fd; design docs/isp/20261220-unified-zero-copy-api-design.md §3).
///
/// Read/write + shared: the input side only reads, the output side writes the
/// display back into the memfd (a private mapping would silently drop the
/// writes). The handle is rejected before any mmap when it cannot be live: a
/// zero length, a default/placeholder fd (`<= 0`), or a length the fd cannot
/// back (a mapping past the object's end SIGBUSes on first touch instead of
/// failing the mmap). A failed mmap itself surfaces as a `Memory` error.
fn map_io_fd(buffer: &IspIoBuffer, side: &str) -> IspResult<IoFdMapping> {
    // The shared dead-handle guard (empty extent, default fd, claimed length
    // past what the fd backs) runs before any mmap; a failed mmap itself
    // surfaces as a `Memory` error naming the fd.
    validate_io_handle(side, buffer)?;
    IoFdMapping::map(buffer.fd, buffer.len).map_err(|error| {
        IspError::Memory(format!(
            "Burn io {side} fd {} mmap failed: {error}",
            buffer.fd
        ))
    })
}

/// The fd mappings one `process_with_io` call owns (input + output sides).
#[derive(Default)]
struct IoFdMappings {
    input: Option<IoFdMapping>,
    output: Option<IoFdMapping>,
}

/// Map the io fence pair onto `AhbFenceTokens`' single-generation shape.
///
/// `AhbFenceTokens` carries one generation shared by both tokens, so the pair
/// is lossless only when the generations agree. A token with no fd carries no
/// fence and is normalized to `NONE` (so the other side's generation is kept
/// instead of being dropped along with it); a pair of two *valid* tokens with
/// different generations keeps the all-`NONE` default, with a one-shot
/// warning, rather than mislabeling a fence.
fn ahb_fences(buffer: &IspIoBuffer) -> AhbFenceTokens {
    let acquire = if buffer.acquire.is_valid() {
        buffer.acquire
    } else {
        cam_types::SyncFenceToken::NONE
    };
    let release = if buffer.release.is_valid() {
        buffer.release
    } else {
        cam_types::SyncFenceToken::NONE
    };
    let generation = match (acquire.generation, release.generation) {
        (acquire, release) if acquire == release => acquire,
        (acquire, 0) => acquire,
        (0, release) => release,
        (acquire, release) => {
            static WARNED: Once = Once::new();
            WARNED.call_once(|| {
                log::warn!(
                    "IspIo fences carry split generations (acquire {acquire}, release {release}) \
                     but AhbFenceTokens holds one; dropping the pair"
                );
            });
            return AhbFenceTokens::default();
        }
    };
    AhbFenceTokens {
        acquire,
        release,
        generation,
    }
}

/// The GPU-facing hooks `anw` reaches without downcasting.
///
/// Everything wgpu-typed stays inside this crate: the caller hands over AHB
/// pointers and byte ranges, and the staging passes run on this engine's own
/// device (its wgpu is the instance the buffers and tensors belong to).
#[cfg(feature = "wgpu")]
impl cam_isp::engine::GpuEngine for BurnEngine {
    unsafe fn fill_input_from_ahb(
        &self,
        ahb: *mut std::ffi::c_void,
        len: usize,
        width: u32,
        height: u32,
        row_stride: u32,
    ) -> Result<(), String> {
        let _scope = telemetry::scoped(self.telemetry_tag);
        let (_, setup) = self
            .wgpu
            .as_ref()
            .ok_or("Burn engine has no wgpu runtime; cannot stage the AHB input")?;
        let pipeline = self
            .pipeline
            .as_ref()
            .ok_or("Burn pixel pipeline is not built; cannot stage the AHB input")?;
        // SAFETY: the caller upholds the trait contract for `ahb`.
        pipeline.fill_gpu_input(
            &setup.device,
            &setup.queue,
            crate::wgpu_input::AhbInput {
                ahb,
                len,
                width,
                height,
                row_stride,
            },
        )
    }

    unsafe fn prepare_output_ahb(
        &self,
        ahb: *mut std::ffi::c_void,
        len: usize,
    ) -> Result<(), String> {
        let (_, setup) = self
            .wgpu
            .as_ref()
            .ok_or("Burn engine has no wgpu runtime; cannot import the output AHB")?;
        let mut slot = self
            .output_ahb
            .lock()
            .map_err(|_| "Burn output AHB mutex poisoned")?;
        if slot.as_ref().is_some_and(|target| target.matches(ahb, len)) {
            return Ok(());
        }
        // SAFETY: the caller's output slot owns the AHB until the pack is
        // done, per the trait contract.
        let target = crate::wgpu_pack::OutputAhbTarget::import(&setup.device, ahb, len)?;
        *slot = Some(target);
        Ok(())
    }

    fn flush_pending_display(&self) -> bool {
        cam_isp::engine::IspEngine::flush_pending_display(self)
    }

    fn pack_display_to_ahb(&self) -> Result<Option<(u32, u32)>, String> {
        let (_, setup) = self
            .wgpu
            .as_ref()
            .ok_or("Burn engine has no wgpu runtime; cannot pack the display")?;
        let Some(display) = BurnEngine::take_gpu_display(self) else {
            return Ok(None);
        };
        let slot = self
            .output_ahb
            .lock()
            .map_err(|_| "Burn output AHB mutex poisoned")?;
        let target = slot
            .as_ref()
            .ok_or("the output AHB was not prepared before packing")?;
        // The tensor keeps the allocation; this clone is only the handle the
        // pass binds.
        // SAFETY: `wgpu_output` handed over exactly one boxed buffer clone.
        let src =
            unsafe { *Box::from_raw(display.buffer.raw as usize as *mut burn_wgpu::wgpu::Buffer) };
        target.pack(
            &setup.device,
            &setup.queue,
            &src,
            display.buffer.offset,
            display.buffer.size,
            display.width,
            display.height,
        )?;
        Ok(Some((display.width, display.height)))
    }

    unsafe fn probe_ahb_output(
        &self,
        ahb: *mut std::ffi::c_void,
        width: u32,
        height: u32,
    ) -> Result<(), String> {
        let (_, setup) = self
            .wgpu
            .as_ref()
            .ok_or("Burn engine has no wgpu runtime; cannot run the output probe")?;
        crate::ahb_probe::probe_gpu(&setup.device, &setup.queue, ahb, width, height)
    }
}

fn to_isp_error(error: BurnEngineError) -> IspError {
    IspError::Unsupported(format!("burn engine: {error}"))
}

/// Whether the predicted 3x3 is a usable colour-correction matrix.
///
/// A CCM preserves neutral, so each row sums to one and its coefficients stay
/// small. The committed rectifier currently violates both: its green row sums
/// to ~0, which turns the whole frame solid magenta when applied.
fn is_usable_ccm(ccm: &[f32; 9]) -> bool {
    ccm.iter()
        .all(|value| value.is_finite() && value.abs() <= 2.0)
        && (0..3).all(|row| {
            let sum: f32 = ccm[row * 3..row * 3 + 3].iter().sum();
            (0.5..=1.5).contains(&sum)
        })
}

/// Accept a neutral-preserving CCM, normalised per row; otherwise `None`.
fn validated_ccm(predicted: &[f32; 9]) -> Option<[f32; 9]> {
    if !is_usable_ccm(predicted) {
        return None;
    }
    let mut ccm = *predicted;
    for row in 0..3 {
        let sum: f32 = ccm[row * 3..row * 3 + 3].iter().sum();
        for column in 0..3 {
            ccm[row * 3 + column] /= sum;
        }
    }
    Some(ccm)
}

/// The neural CCM when it is usable, else the controller's (already
/// sanitized) matrix.
#[allow(dead_code)]
fn usable_ccm_or(neural: &[f32; 9], controller: &[f32; 9]) -> [f32; 9] {
    if is_usable_ccm(neural) {
        *neural
    } else {
        *controller
    }
}

/// One-line-per-second throttle for the neural-CCM rejection warning.
fn neural_ccm_warn_due() -> bool {
    use std::sync::atomic::{AtomicU64, Ordering};
    use std::sync::OnceLock;
    use std::time::Instant;

    static EPOCH: OnceLock<Instant> = OnceLock::new();
    static LAST_MS: AtomicU64 = AtomicU64::new(0);
    let now = EPOCH.get_or_init(Instant::now).elapsed().as_millis() as u64;
    let last = LAST_MS.load(Ordering::Relaxed);
    if now.saturating_sub(last) < 1_000 {
        return false;
    }
    LAST_MS.store(now, Ordering::Relaxed);
    true
}

/// Relative movement between two rectifier outputs, in `0..=1`.
///
/// Uses the largest relative change across the WB gains and CCM coefficients -
/// the outputs the controller reacts to - on the same scale as
/// `IspController::scene_change` (fraction of the previous value).
fn rectifier_change(old: &RectifierOutput, new: &RectifierOutput) -> f32 {
    let rel = |old: f32, new: f32| (new - old).abs() / old.abs().max(0.1);
    let mut change = 0.0f32;
    for (old, new) in old.wb.iter().zip(new.wb.iter()) {
        change = change.max(rel(*old, *new));
    }
    for (old, new) in old.ccm.iter().zip(new.ccm.iter()) {
        change = change.max(rel(*old, *new));
    }
    change.min(1.0)
}

/// The rectifier's WB head is specified with green as the reference channel.
fn normalize_wb(wb: [f32; 3]) -> [f32; 3] {
    let green = wb[1];
    if !green.is_finite() || green <= 0.05 || !wb.iter().all(|value| value.is_finite()) {
        return [1.0, 1.0, 1.0];
    }
    [wb[0] / green, 1.0, wb[2] / green]
}

/// Register Burn engine factories.
///
/// Registration is opt-in through the caller's feature gate, but once
/// registered the Burn backends take [`BURN_PRIORITY`] so `select_engine()`
/// returns Burn instead of MNN or the CPU engine.
pub fn register_factories() {
    let factory = EngineFactory {
        name: BurnBackend::Cpu.id(),
        priority: BURN_PRIORITY,
        capabilities: EngineCapabilities::image(),
        create_fn: Box::new(|| Box::new(BurnEngine::new(BurnBackend::Cpu)) as Box<dyn IspEngine>),
    };
    register_engine(factory);

    // When both GPU paths are compiled, prefer the portable wgpu/WGSL one:
    // it needs no native Vulkan storage-buffer extensions.
    #[cfg(all(feature = "vulkan", not(feature = "wgpu")))]
    {
        let factory = EngineFactory {
            name: BurnBackend::Vulkan.id(),
            priority: BURN_PRIORITY,
            capabilities: EngineCapabilities::image(),
            create_fn: Box::new(|| {
                Box::new(BurnEngine::new(BurnBackend::Vulkan)) as Box<dyn IspEngine>
            }),
        };
        register_engine(factory);
    }

    #[cfg(feature = "wgpu")]
    {
        let factory = EngineFactory {
            name: BurnBackend::Wgpu.id(),
            priority: BURN_PRIORITY,
            capabilities: EngineCapabilities::image(),
            create_fn: Box::new(|| {
                Box::new(BurnEngine::new(BurnBackend::Wgpu)) as Box<dyn IspEngine>
            }),
        };
        register_engine(factory);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cam_isp::contracts::select_engine_by_name;
    use cam_isp::profile::PipelineProfile;
    use cam_types::isp_io::IoLayout;
    use cam_types::SyncFenceToken;

    fn primitive_chain(profile: PipelineProfile) -> (Box<dyn IspBlock>, Vec<Box<dyn IspBlock>>) {
        let mut blocks = profile.build_blocks(64, 64, 0);
        blocks.extend(profile.build_aux_blocks(64, 64));
        for block in &mut blocks {
            block.set_opset_mode(BlockOpsetMode::Primitive);
        }
        let head = blocks.remove(0);
        (head, blocks)
    }

    fn build_engine() -> BurnEngine {
        let mut engine = BurnEngine::new(BurnBackend::Cpu);
        let (head, tail) = primitive_chain(PipelineProfile::LITE);
        engine.build(head, tail, None, 21).unwrap();
        engine
    }

    /// RAW16 Bayer frame with a deterministic, non-flat gradient.
    fn test_raw_frame(width: u32, height: u32) -> Vec<u8> {
        let mut raw = Vec::new();
        for y in 0..height {
            for x in 0..width {
                let value: u16 = 2000 + (x * 37 + y * 11) as u16;
                raw.extend_from_slice(&value.to_le_bytes());
            }
        }
        raw
    }

    #[test]
    fn burn_engine_processes_raw_frame() {
        let engine = build_engine();
        assert!(engine.is_loaded());
        assert_eq!(engine.backend_name(), "burn_cpu");
        assert_eq!(engine.priority(), BURN_PRIORITY);

        // The runtime graph bakes the shapes of the 64x64 chain the engine is
        // built from, so the frame must match it (the generated models were
        // shape-agnostic, the lowered IR is not).
        let width = 64u32;
        let height = 64u32;
        let raw = test_raw_frame(width, height);
        let frame = engine
            .process(&ProcessParams::new(width, height, &raw))
            .expect("burn engine should process a frame");
        assert_eq!(frame.width, width / 2);
        assert_eq!(frame.height, height / 2);
        assert!(!frame.data.is_empty());
        assert!(frame.params.wb.r.is_finite());
        assert!((1.0..=4.0).contains(&frame.params.zoom));
    }

    /// `burn_vk_timing` is driven by `SOFTISP_VK_TIMING` (the marker file is
    /// device-only, so the hermetic test exercises the env-var branch), and
    /// the gate latches into `crate::telemetry::enabled`. Mirrors tract's
    /// `vk_timing_follows_env_var` (the accumulator test in `telemetry.rs`
    /// drives a local `VkTiming`, so it never touches this process-wide gate).
    /// The shared `telemetry::test_lock` serializes this test's gate flips
    /// against the wrapper-guard pin in `telemetry.rs`, which drives the free
    /// `note_*` wrappers with the same global gate.
    #[test]
    fn vk_timing_follows_env_var() {
        let _lock = telemetry::test_lock();
        let prior = std::env::var_os("SOFTISP_VK_TIMING");
        std::env::set_var("SOFTISP_VK_TIMING", "1");
        telemetry::set_enabled(burn_vk_timing());
        assert!(telemetry::enabled());
        std::env::set_var("SOFTISP_VK_TIMING", "0");
        telemetry::set_enabled(burn_vk_timing());
        assert!(!telemetry::enabled());
        match prior {
            Some(value) => std::env::set_var("SOFTISP_VK_TIMING", value),
            None => std::env::remove_var("SOFTISP_VK_TIMING"),
        }
    }

    /// The drain probe is its own opt-in on top of the telemetry switch: a
    /// timing run must be able to keep the per-frame line without the full
    /// device wait it measures. Driven by `SOFTISP_BURN_DRAIN_PROBE` (the
    /// marker file is device-only), under the telemetry test lock because it
    /// mutates process env.
    #[cfg(feature = "wgpu")]
    #[test]
    fn drain_probe_is_its_own_opt_in() {
        let _lock = telemetry::test_lock();
        let prior = std::env::var_os("SOFTISP_BURN_DRAIN_PROBE");
        std::env::set_var("SOFTISP_BURN_DRAIN_PROBE", "1");
        assert!(drain_probe_enabled());
        std::env::set_var("SOFTISP_BURN_DRAIN_PROBE", "off");
        assert!(!drain_probe_enabled());
        match prior {
            Some(value) => std::env::set_var("SOFTISP_BURN_DRAIN_PROBE", value),
            None => std::env::remove_var("SOFTISP_BURN_DRAIN_PROBE"),
        }
    }

    #[test]
    fn process_with_io_empty_matches_process_byte_for_byte() {
        let raw = test_raw_frame(64, 64);
        let params = ProcessParams::new(64, 64, &raw);

        // A fresh engine per call: the controller consumes the previous
        // frame's stats, so reusing one engine would not compare like with
        // like.
        let legacy = build_engine().process(&params).expect("legacy process");
        let with_io = build_engine()
            .process_with_io(&params, &IspIo::default())
            .expect("empty io process");

        assert_eq!(with_io.width, legacy.width);
        assert_eq!(with_io.height, legacy.height);
        assert_eq!(with_io.data.as_slice(), legacy.data.as_slice());
    }

    /// The host (memfd) side of the fold: each fd is mapped for the frame and
    /// the mapping pointer fills `input_buffer`/`output_buffer` — the mapped
    /// bytes read back identical to what was written into the memfd. Gated to
    /// linux/android: `IspIoBuffer::memfd` needs `memfd_create`.
    #[test]
    #[cfg(any(target_os = "linux", target_os = "android"))]
    fn io_mapping_host_memfds_fill_the_legacy_buffers() {
        let data = vec![0u8; 64];
        let params = ProcessParams::new(8, 8, &data);
        let input_data: Vec<u8> = (0..128u32).map(|i| (i * 7 % 251) as u8).collect();
        let output_data: Vec<u8> = (0..256u32).map(|i| (i * 11 % 199) as u8).collect();
        let io = IspIo {
            input: Some(IspIoBuffer::memfd(&input_data, Default::default()).expect("input memfd")),
            output: Some(
                IspIoBuffer::memfd(&output_data, Default::default()).expect("output memfd"),
            ),
        };

        let mut mappings = IoFdMappings::default();
        let mapped = io_mapped_params(&params, &io, &mut mappings, None).expect("host io maps");

        let (input_ptr, input_len) = mapped.input_buffer.expect("host input fills input_buffer");
        assert_eq!(input_len, 128);
        // SAFETY: the mapping is valid for `len` bytes until `mappings` drops.
        let mapped_input = unsafe { std::slice::from_raw_parts(input_ptr, input_len) };
        assert_eq!(mapped_input, &input_data[..]);
        let (output_ptr, output_len) = mapped
            .output_buffer
            .expect("host output fills output_buffer");
        assert_eq!(output_len, 256);
        // SAFETY: as above.
        let mapped_output = unsafe { std::slice::from_raw_parts(output_ptr, output_len) };
        assert_eq!(mapped_output, &output_data[..]);
        assert!(mapped.input_ahb.is_none());
        assert!(mapped.output_ahb.is_none());
    }

    /// The device (dma-buf) side of the fold: the fd is mapped as a CPU view
    /// and fills `input_ahb` with the fence pair. Hermetic stand-in: a real
    /// dma-buf fd needs a device, so a memfd exercises the same
    /// map-fd → AhbBinding branch (the mapping reads back the fd's bytes).
    #[test]
    #[cfg(any(target_os = "linux", target_os = "android"))]
    fn io_mapping_device_input_fills_input_ahb_with_fences() {
        let data = vec![0u8; 64];
        let params = ProcessParams::new(8, 8, &data);
        let device_data: Vec<u8> = (0..96u32).map(|i| (i * 13 % 251) as u8).collect();
        let io = IspIo {
            input: Some(IspIoBuffer {
                backing: IoBacking::Device,
                acquire: SyncFenceToken::new(7, 3),
                release: SyncFenceToken::new(8, 3),
                ..IspIoBuffer::memfd(&device_data, Default::default()).expect("device memfd")
            }),
            output: None,
        };

        let mut mappings = IoFdMappings::default();
        let mapped =
            io_mapped_params(&params, &io, &mut mappings, None).expect("device input maps");

        assert!(
            mapped.input_buffer.is_none(),
            "device memory is not a host slice"
        );
        let ahb = mapped.input_ahb.expect("device input fills input_ahb");
        assert!(!ahb.ptr.is_null());
        assert_eq!(ahb.len, 96);
        // SAFETY: the mapping is valid for `len` bytes until `mappings` drops.
        let mapped_bytes = unsafe { std::slice::from_raw_parts(ahb.ptr as *const u8, ahb.len) };
        assert_eq!(mapped_bytes, &device_data[..]);
        assert_eq!(ahb.fences.acquire, SyncFenceToken::new(7, 3));
        assert_eq!(ahb.fences.release, SyncFenceToken::new(8, 3));
        assert_eq!(ahb.generation(), 3);
    }

    #[test]
    #[cfg(any(target_os = "linux", target_os = "android"))]
    fn io_mapping_keeps_none_for_a_split_generation_fence_pair() {
        let data = vec![0u8; 64];
        let params = ProcessParams::new(8, 8, &data);
        let io = IspIo {
            input: Some(IspIoBuffer {
                backing: IoBacking::Device,
                acquire: SyncFenceToken::new(7, 3),
                release: SyncFenceToken::new(8, 4),
                ..IspIoBuffer::memfd(&[0u8; 64], Default::default()).expect("device memfd")
            }),
            output: None,
        };

        let mut mappings = IoFdMappings::default();
        let mapped =
            io_mapped_params(&params, &io, &mut mappings, None).expect("device input maps");
        let ahb = mapped.input_ahb.expect("device input fills input_ahb");

        assert_eq!(ahb.fences, AhbFenceTokens::default());
    }

    /// A token without an fd carries no fence: it is normalized to `NONE` and
    /// the other side's valid token + generation survive (a stale generation
    /// on the absent token must not discard the real fence).
    #[test]
    #[cfg(any(target_os = "linux", target_os = "android"))]
    fn io_mapping_keeps_the_valid_fence_when_the_other_side_is_absent() {
        let data = vec![0u8; 64];
        let params = ProcessParams::new(8, 8, &data);
        let io = IspIo {
            input: Some(IspIoBuffer {
                backing: IoBacking::Device,
                acquire: SyncFenceToken::new(-1, 5),
                release: SyncFenceToken::new(8, 3),
                ..IspIoBuffer::memfd(&[0u8; 64], Default::default()).expect("device memfd")
            }),
            output: None,
        };

        let mut mappings = IoFdMappings::default();
        let mapped =
            io_mapped_params(&params, &io, &mut mappings, None).expect("device input maps");
        let ahb = mapped.input_ahb.expect("device input fills input_ahb");

        assert_eq!(ahb.fences.acquire, SyncFenceToken::NONE);
        assert_eq!(ahb.fences.release, SyncFenceToken::new(8, 3));
        assert_eq!(ahb.generation(), 3);
    }

    #[test]
    fn io_mapping_empty_keeps_the_legacy_fields() {
        let data = vec![0u8; 64];
        let mut source = vec![0u8; 32];
        let ptr = source.as_mut_ptr();
        let mut params = ProcessParams::new(8, 8, &data);
        params.input_buffer = Some((ptr, 32));
        params.output_ahb = Some(AhbBinding::new(
            std::ptr::null_mut(),
            8,
            AhbFenceTokens::new(-1, 5, 9),
        ));

        let mut mappings = IoFdMappings::default();
        let mapped = io_mapped_params(&params, &IspIo::default(), &mut mappings, None)
            .expect("empty io maps");

        assert_eq!(mapped.input_buffer, Some((ptr, 32)));
        assert_eq!(mapped.output_ahb.map(|ahb| ahb.generation()), Some(9));
        assert_eq!(mapped.width, params.width);
        assert_eq!(mapped.height, params.height);
    }

    /// A zero-length handle is never a live I/O buffer: it is rejected before
    /// any mmap (the fd-only shape has no other "unrepresentable memory"
    /// case — every handle now carries an fd).
    #[test]
    fn io_mapping_rejects_empty_buffers() {
        let data = vec![0u8; 64];
        let params = ProcessParams::new(8, 8, &data);
        let io = IspIo {
            input: Some(IspIoBuffer {
                len: 0,
                ..IspIoBuffer::default()
            }),
            output: None,
        };

        let mut mappings = IoFdMappings::default();
        // ProcessParams has no Debug impl, so match instead of expect_err.
        let error = match io_mapped_params(&params, &io, &mut mappings, None) {
            Ok(_) => panic!("an empty io buffer has no Burn consumer"),
            Err(error) => error,
        };

        assert!(matches!(error, IspError::InvalidInput(_)), "got {error:?}");
    }

    /// A default/placeholder handle (fd 0) is rejected with a clear error even
    /// when its length is non-zero: fd 0 is the `IspIoBuffer::default()`
    /// marker, never a live dma-buf/memfd in this process.
    #[test]
    fn io_mapping_rejects_a_default_handle() {
        let data = vec![0u8; 64];
        let params = ProcessParams::new(8, 8, &data);
        let io = IspIo {
            input: Some(IspIoBuffer {
                len: 64,
                ..IspIoBuffer::default()
            }),
            output: None,
        };

        let mut mappings = IoFdMappings::default();
        let error = match io_mapped_params(&params, &io, &mut mappings, None) {
            Ok(_) => panic!("a default io handle has no Burn consumer"),
            Err(error) => error,
        };

        assert!(matches!(error, IspError::InvalidInput(_)), "got {error:?}");
    }

    /// A length the fd cannot back is rejected before mmap: the mapping would
    /// succeed and the first touch past the object's end would SIGBUS.
    #[test]
    #[cfg(any(target_os = "linux", target_os = "android"))]
    fn io_mapping_rejects_a_len_larger_than_the_fd() {
        let data = vec![0u8; 64];
        let params = ProcessParams::new(8, 8, &data);
        let io = IspIo {
            input: Some(IspIoBuffer {
                len: 128,
                ..IspIoBuffer::memfd(&[0u8; 32], Default::default()).expect("memfd")
            }),
            output: None,
        };

        let mut mappings = IoFdMappings::default();
        let error = match io_mapped_params(&params, &io, &mut mappings, None) {
            Ok(_) => panic!("a len past the fd's size has no Burn consumer"),
            Err(error) => error,
        };

        assert!(matches!(error, IspError::InvalidInput(_)), "got {error:?}");
    }

    /// An fd that is not mappable surfaces as a memory error naming the fd,
    /// not as a panic or a silent fallback.
    #[test]
    fn io_mapping_reports_an_unmappable_fd() {
        let data = vec![0u8; 64];
        let params = ProcessParams::new(8, 8, &data);
        let io = IspIo {
            input: Some(IspIoBuffer {
                fd: i32::MAX,
                len: 64,
                ..IspIoBuffer::default()
            }),
            output: None,
        };

        let mut mappings = IoFdMappings::default();
        let error = match io_mapped_params(&params, &io, &mut mappings, None) {
            Ok(_) => panic!("an unmappable fd has no Burn consumer"),
            Err(error) => error,
        };

        assert!(matches!(error, IspError::Memory(_)), "got {error:?}");
    }

    /// Extent precedence: the layout width/height fill only zero params, the
    /// input handle first and the output handle only as the fallback.
    #[test]
    #[cfg(any(target_os = "linux", target_os = "android"))]
    fn io_mapping_layout_extent_fills_only_zero_dimensions() {
        let data = vec![0u8; 64];
        let handle = |layout: IoLayout| IspIoBuffer::memfd(&[0u8; 16], layout).expect("memfd");
        let wide = IoLayout {
            width: 640,
            height: 480,
            ..Default::default()
        };
        let small = IoLayout {
            width: 320,
            height: 240,
            ..Default::default()
        };

        // A set param always wins over the layout extent.
        let params = ProcessParams::new(8, 8, &data);
        let io = IspIo {
            input: Some(handle(wide)),
            output: Some(handle(small)),
        };
        let mut mappings = IoFdMappings::default();
        let mapped = io_mapped_params(&params, &io, &mut mappings, None).expect("layout maps");
        assert_eq!((mapped.width, mapped.height), (8, 8));

        // Zero params are unset: the input layout fills them, output is a
        // fallback only when the input carries no extent.
        let mut params = ProcessParams::new(8, 8, &data);
        params.width = 0;
        params.height = 0;
        let io = IspIo {
            input: Some(handle(wide)),
            output: Some(handle(small)),
        };
        let mut mappings = IoFdMappings::default();
        let mapped = io_mapped_params(&params, &io, &mut mappings, None).expect("layout maps");
        assert_eq!((mapped.width, mapped.height), (640, 480));

        let io = IspIo {
            input: None,
            output: Some(handle(small)),
        };
        let mut mappings = IoFdMappings::default();
        let mapped = io_mapped_params(&params, &io, &mut mappings, None).expect("layout maps");
        assert_eq!((mapped.width, mapped.height), (320, 240));

        // Each dimension fills independently: a set height stays.
        let mut params = ProcessParams::new(8, 8, &data);
        params.width = 0;
        let io = IspIo {
            input: Some(handle(wide)),
            output: None,
        };
        let mut mappings = IoFdMappings::default();
        let mapped = io_mapped_params(&params, &io, &mut mappings, None).expect("layout maps");
        assert_eq!((mapped.width, mapped.height), (640, 8));
    }

    /// `layout.stride` fills an unset `input_row_stride` (the mapped input's
    /// real row pitch) and never overwrites an explicit value.
    #[test]
    #[cfg(any(target_os = "linux", target_os = "android"))]
    fn io_mapping_layout_stride_fills_only_an_unset_input_row_stride() {
        let data = vec![0u8; 64];
        let io = IspIo {
            input: Some(
                IspIoBuffer::memfd(
                    &[0u8; 8 * 24],
                    IoLayout {
                        width: 8,
                        height: 8,
                        stride: 24,
                        ..Default::default()
                    },
                )
                .expect("memfd"),
            ),
            output: None,
        };

        // Unset (0): the layout's row pitch is adopted.
        let mut params = ProcessParams::new(8, 8, &data);
        params.input_row_stride = 0;
        let mut mappings = IoFdMappings::default();
        let mapped = io_mapped_params(&params, &io, &mut mappings, None).expect("stride maps");
        assert_eq!(mapped.input_row_stride, 24);

        // Explicit: the caller's value wins.
        let mut params = ProcessParams::new(8, 8, &data);
        params.input_row_stride = 20;
        let mut mappings = IoFdMappings::default();
        let mapped = io_mapped_params(&params, &io, &mut mappings, None).expect("stride maps");
        assert_eq!(mapped.input_row_stride, 20);

        // No layout stride: nothing to adopt, the unset value stays 0.
        let io = IspIo {
            input: Some(IspIoBuffer::memfd(&[0u8; 64], IoLayout::default()).expect("memfd")),
            output: None,
        };
        let mut params = ProcessParams::new(8, 8, &data);
        params.input_row_stride = 0;
        let mut mappings = IoFdMappings::default();
        let mapped = io_mapped_params(&params, &io, &mut mappings, None).expect("stride maps");
        assert_eq!(mapped.input_row_stride, 0);
    }

    /// Format precedence: the output layout's format fills `output_format`
    /// only when the caller left the default and an exact counterpart exists.
    #[test]
    #[cfg(any(target_os = "linux", target_os = "android"))]
    fn io_mapping_layout_format_fills_only_the_default_output_format() {
        let data = vec![0u8; 64];
        let params = ProcessParams::new(8, 8, &data);
        let output_io = |format: FrameFormat| IspIo {
            input: None,
            output: Some(
                IspIoBuffer::memfd(
                    &[0u8; 16],
                    IoLayout {
                        format,
                        ..Default::default()
                    },
                )
                .expect("memfd"),
            ),
        };

        let mut mappings = IoFdMappings::default();
        let mapped = io_mapped_params(
            &params,
            &output_io(FrameFormat::Rgba8888),
            &mut mappings,
            None,
        )
        .expect("maps");
        assert_eq!(mapped.output_format, OutputFormat::Rgba);
        let mut mappings = IoFdMappings::default();
        let mapped = io_mapped_params(
            &params,
            &output_io(FrameFormat::Rgb888),
            &mut mappings,
            None,
        )
        .expect("maps");
        assert_eq!(mapped.output_format, OutputFormat::Rgb);

        // A caller's non-default format wins over the layout hint.
        let mut params = ProcessParams::new(8, 8, &data);
        params.output_format = OutputFormat::Argb;
        let mut mappings = IoFdMappings::default();
        let mapped = io_mapped_params(
            &params,
            &output_io(FrameFormat::Rgba8888),
            &mut mappings,
            None,
        )
        .expect("maps");
        assert_eq!(mapped.output_format, OutputFormat::Argb);

        // A format with no exact counterpart leaves the default untouched.
        let params = ProcessParams::new(8, 8, &data);
        for format in [
            FrameFormat::Yuv420888,
            FrameFormat::NchwFloat,
            FrameFormat::RawSensor,
            FrameFormat::Raw10,
            FrameFormat::Raw12,
        ] {
            let mut mappings = IoFdMappings::default();
            let mapped =
                io_mapped_params(&params, &output_io(format), &mut mappings, None).expect("maps");
            assert_eq!(
                mapped.output_format,
                OutputFormat::default(),
                "{format:?} has no exact OutputFormat counterpart"
            );
        }

        // Only the output side is a format source: an input handle's layout
        // never changes the display format.
        let input_only = IspIo {
            input: Some(
                IspIoBuffer::memfd(
                    &[0u8; 16],
                    IoLayout {
                        format: FrameFormat::Rgba8888,
                        ..Default::default()
                    },
                )
                .expect("memfd"),
            ),
            output: None,
        };
        let mut mappings = IoFdMappings::default();
        let mapped = io_mapped_params(&params, &input_only, &mut mappings, None).expect("maps");
        assert_eq!(mapped.output_format, OutputFormat::default());
    }

    /// End-to-end byte identity of the host (memfd) path: a `Host`-backed
    /// input handle over the identical frame bytes must produce the same
    /// display bytes as the legacy `p.buf` path — the memfd mapping fills
    /// `input_buffer`, which the pipeline reads exactly like a caller-owned
    /// host slice.
    #[test]
    #[cfg(any(target_os = "linux", target_os = "android"))]
    fn host_io_memfd_input_matches_process_byte_for_byte() {
        let raw = test_raw_frame(64, 64);
        let params = ProcessParams::new(64, 64, &raw);

        // A fresh engine per call: the controller consumes the previous
        // frame's stats, so reusing one engine would not compare like with
        // like.
        let legacy = build_engine().process(&params).expect("legacy process");
        let io = IspIoBuffer::memfd(&raw, Default::default()).expect("memfd");
        let with_io = build_engine()
            .process_with_io(
                &params,
                &IspIo {
                    input: Some(io),
                    output: None,
                },
            )
            .expect("memfd io process");

        assert_eq!(with_io.width, legacy.width);
        assert_eq!(with_io.height, legacy.height);
        assert_eq!(with_io.data.as_slice(), legacy.data.as_slice());
    }

    /// End-to-end padded host input: a `Host` memfd whose row pitch exceeds
    /// `width * 2` must produce the same display bytes as the packed legacy
    /// path. `input_row_stride` is left 0 so the layout stride is the only
    /// carrier, and the padding is a sentinel a tight read would consume.
    #[test]
    #[cfg(any(target_os = "linux", target_os = "android"))]
    fn host_io_layout_stride_input_matches_process_byte_for_byte() {
        let (width, height) = (64u32, 64u32);
        let raw = test_raw_frame(width, height);
        let params = ProcessParams::new(width, height, &raw);

        let legacy = build_engine().process(&params).expect("legacy process");

        let tight = width as usize * 2;
        let stride = tight + 8;
        let mut padded = vec![0xA5u8; stride * height as usize];
        for y in 0..height as usize {
            padded[y * stride..y * stride + tight]
                .copy_from_slice(&raw[y * tight..(y + 1) * tight]);
        }
        let io = IspIoBuffer::memfd(
            &padded,
            IoLayout {
                width,
                height,
                stride: stride as u32,
                ..Default::default()
            },
        )
        .expect("memfd");
        let mut params = ProcessParams::new(width, height, &raw);
        params.input_row_stride = 0;
        let with_io = build_engine()
            .process_with_io(
                &params,
                &IspIo {
                    input: Some(io),
                    output: None,
                },
            )
            .expect("strided io process");

        assert_eq!(with_io.width, legacy.width);
        assert_eq!(with_io.height, legacy.height);
        assert_eq!(with_io.data.as_slice(), legacy.data.as_slice());
    }

    #[test]
    fn stats_are_applied_one_frame_late() {
        let engine = build_engine();
        let raw = test_raw_frame(64, 64);
        let params = ProcessParams::new(64, 64, &raw);

        // The first frame has nothing pending, so its aux is honestly empty.
        let first = engine.process(&params).expect("first frame");
        let first_aux = first.aux.expect("aux");
        assert!(!first_aux.stats_measured);
        assert!(first_aux.calibration_stats.is_none());

        // The readback runs on a reader thread, so the frame that observes it
        // may be a few frames later; poll for up to a second.
        let mut measured = None;
        for _ in 0..1000 {
            let next = engine.process(&params).expect("next frame");
            let aux = next.aux.expect("aux");
            if aux.stats_measured {
                measured = Some(aux);
                break;
            }
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        let second_aux = measured.expect("stats arrive within a second");
        assert!(second_aux.calibration_stats.is_some());
        assert!(second_aux.channel_means.is_some());
        assert!(second_aux.zone_stats.is_some());
    }

    /// The zone feed is back (honest decode in `pipeline/stats.rs` plus the
    /// AWB-overwrite strip in 80c54edd), so `update_controller` must populate
    /// the zone bookkeeping — but `awb_gains` must still come from the
    /// channel-means path alone.
    #[test]
    fn zone_stats_never_overwrite_channel_awb_gains() {
        let engine = BurnEngine::new(BurnBackend::Cpu);
        let means = [0.45f32, 0.5, 0.55];
        // 48 zones of deliberately red-dominant honest per-zone RGB — the
        // exact layout `decode_zone_stats` emits. The pre-80c54edd
        // zone-weighted AWB would drag the gains toward these; the feed must
        // not.
        let mut zone_stats = Vec::with_capacity(6 * 8 * 3);
        for _ in 0..48 {
            zone_stats.extend_from_slice(&[0.9, 0.1, 0.5]);
        }
        let stats = PipelineStats {
            channel_means: Some(means),
            zone_stats: Some(zone_stats),
            zone_dims: Some((6, 8)),
            ..Default::default()
        };
        engine.update_controller(&stats).expect("update_controller");

        let mut reference = IspController::new();
        reference.update_channel_stats(&means);
        let want = reference.get_awb_gains();
        assert!(
            (want[0] - 1.0).abs() > 1e-3 || (want[2] - 1.0).abs() > 1e-3,
            "vacuous: the channel path did not move the AWB gains"
        );
        let controller = engine.controller.lock().expect("controller");
        let got = controller.get_awb_gains();
        for (g, w) in got.iter().zip(want.iter()) {
            assert!((g - w).abs() < 1e-6, "gain {g} != channel-only {w}");
        }
        // The feed is not a no-op: `update_controller` opened the enabled
        // gate with `init_zone_stats(6, 8)` and the honest triples landed in
        // the zone bookkeeping.
        assert!(controller.zone_cct_initialized);
        assert_eq!(controller.zone_rgb.len(), 6);
        assert_eq!(controller.zone_rgb[0].len(), 8);
        assert_eq!(controller.zone_rgb[0][0], [0.9, 0.1, 0.5]);
    }

    #[cfg(feature = "vulkan")]
    #[test]
    #[ignore = "requires a Vulkan 1.2 device with buffer device address"]
    fn burn_vulkan_processes_raw_frame() {
        let mut engine = BurnEngine::new(BurnBackend::Vulkan);
        let (head, tail) = primitive_chain(PipelineProfile::LITE);
        engine.build(head, tail, None, 21).expect("vulkan build");
        assert_eq!(engine.backend_name(), "burn_vulkan");

        let width = 32u32;
        let height = 32u32;
        let raw = test_raw_frame(width, height);
        let frame = engine
            .process(&ProcessParams::new(width, height, &raw))
            .expect("vulkan engine should process a frame");
        assert_eq!(frame.width, width / 2);
        assert_eq!(frame.height, height / 2);
        assert!(!frame.data.is_empty());
    }

    #[cfg(feature = "wgpu")]
    #[test]
    #[ignore = "requires a wgpu device"]
    fn burn_wgpu_processes_raw_frame() {
        let mut engine = BurnEngine::new(BurnBackend::Wgpu);
        let (head, tail) = primitive_chain(PipelineProfile::LITE);
        engine.build(head, tail, None, 21).expect("wgpu build");
        assert_eq!(engine.backend_name(), "burn_wgpu");

        let width = 32u32;
        let height = 32u32;
        let raw = test_raw_frame(width, height);
        let frame = engine
            .process(&ProcessParams::new(width, height, &raw))
            .expect("wgpu engine should process a frame");
        assert_eq!(frame.width, width / 2);
        assert_eq!(frame.height, height / 2);
        assert!(!frame.data.is_empty());
    }

    #[test]
    fn build_retargets_fused_profile_chain_to_primitive() {
        // The app builds FUSED with `opset_mode = 2` (fused isp.* ops) and a
        // sensor-orientation RotateBlock. The Burn models are generated from
        // the primitive, rotate-free form, so `build` must accept the app chain
        // and replay the orientation itself.
        let mut profile = PipelineProfile::FUSED;
        profile.rotate_mode = 1;
        let mut blocks = profile.build_blocks(64, 64, 0);
        let head = blocks.remove(0);
        let aux = profile.build_aux_blocks(64, 64);
        blocks.extend(aux);

        let mut engine = BurnEngine::new(BurnBackend::Cpu);
        engine
            .build(head, blocks, None, 21)
            .expect("app-shaped FUSED chain should build");
        assert!(engine.is_loaded());
    }

    #[test]
    fn built_engine_runs_the_rectifier_on_the_cpu_device() {
        let engine = build_engine();
        let model = engine.model.as_ref().expect("rectifier model");
        #[allow(deprecated)]
        let cpu = Device::ndarray();
        assert_eq!(model.device(), &cpu);
    }

    /// A2a: the controller MLP must not share the frame pipeline's wgpu
    /// device. `BurnBackend::Wgpu::device()` is a lazy handle - constructing
    /// it creates no wgpu runtime - so this stays hermetic.
    #[cfg(feature = "wgpu")]
    #[test]
    fn rectifier_device_is_not_the_wgpu_frame_device() {
        let frame_device = BurnBackend::Wgpu.device();
        let model = IspRectifier::new(RectifierConfig::default());
        assert_ne!(model.device(), &frame_device);
        // Both handles are alive at once and the CPU one still computes: the
        // rectifier registers no wgpu service, so the frame runtime's single
        // registration (WGPU_SETUP) is never duplicated.
        let features = RectifierFeatures {
            histogram: [10.0; 256],
            metadata: [0.0; 52],
        };
        let output = model.infer(&features).expect("cpu rectifier inference");
        assert!(output.wb.iter().all(|value| value.is_finite()));
    }

    #[test]
    fn factories_are_named_and_preferred() {
        register_factories();
        let engine = select_engine_by_name("burn_cpu").expect("burn_cpu factory");
        assert_eq!(engine.backend_name(), "burn_cpu");
        assert_eq!(engine.priority(), BURN_PRIORITY);
    }

    #[test]
    fn rectifier_change_tracks_output_movement() {
        use crate::model::{OUTPUT_CCM_LEN, OUTPUT_TONE_LEN};

        let base = RectifierOutput::from_raw(
            &[1.0, 1.0, 1.0],
            &[1.0; OUTPUT_CCM_LEN],
            &[1.0; OUTPUT_TONE_LEN],
            &[1.0],
        )
        .expect("base output");
        assert_eq!(rectifier_change(&base, &base), 0.0);

        let mut ccm = [1.0; OUTPUT_CCM_LEN];
        ccm[0] = 2.0;
        let moved =
            RectifierOutput::from_raw(&[1.0, 1.0, 1.0], &ccm, &[1.0; OUTPUT_TONE_LEN], &[1.0])
                .expect("moved output");
        // (2.0 - 1.0) / 1.0, clamped to the 0..=1 range.
        assert_eq!(rectifier_change(&base, &moved), 1.0);
    }

    #[test]
    fn sanitize_cannot_hide_an_unusable_neural_ccm() {
        // The committed rectifier's current output is rejected raw ...
        let raw = [
            0.037, -0.290, -0.352, //
            -0.093, -0.230, 0.263, //
            -0.614, 0.479, -0.149,
        ];
        assert!(!is_usable_ccm(&raw));
        // ... but sanitize_ccm repairs it into one the post-sanitize gate
        // accepts, which is exactly why the raw matrix must be validated
        // before sanitizing.
        let mut repaired = raw;
        cam_isp::ccm_engine::sanitize_ccm(&mut repaired, 5500, "test", None, None);
        assert!(
            validated_ccm(&repaired).is_some(),
            "sanitize laundered the CCM: {repaired:?}"
        );
    }

    #[test]
    fn unusable_neural_ccm_keeps_the_controller_ccm() {
        let controller = [
            1.2, -0.2, 0.0, //
            -0.1, 1.1, 0.0, //
            0.0, -0.3, 1.3,
        ];
        let unusable = [
            0.037, -0.290, -0.352, //
            -0.093, -0.230, 0.263, //
            -0.614, 0.479, -0.149,
        ];
        assert_eq!(usable_ccm_or(&unusable, &controller), controller);
        let usable = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0];
        assert_eq!(usable_ccm_or(&usable, &controller), usable);
    }

    #[test]
    fn neural_ccm_guard_rejects_non_neutral_matrix() {
        // The committed rectifier's current output: rows sum to far from one.
        let predicted = [
            0.037, -0.290, -0.352, //
            -0.093, -0.230, 0.263, //
            -0.614, 0.479, -0.149,
        ];
        assert_eq!(validated_ccm(&predicted), None);

        let valid = [
            1.2, -0.2, 0.0, //
            -0.1, 1.1, 0.0, //
            0.0, -0.3, 1.3,
        ];
        let guarded = validated_ccm(&valid).expect("valid ccm");
        for row in 0..3 {
            let sum: f32 = guarded[row * 3..row * 3 + 3].iter().sum();
            assert!((sum - 1.0).abs() < 1e-5, "row {row} sums to {sum}");
        }
    }

    #[test]
    fn shared_controller_is_the_same_instance() {
        let shared = Arc::new(Mutex::new(IspController::new()));
        let mut engine = BurnEngine::new(BurnBackend::Cpu);
        engine.share_controller(&shared);
        assert!(Arc::ptr_eq(&engine.controller, &shared));
        assert!(engine.stats_enabled);
        engine.set_stats_enabled(false);
        assert!(!engine.stats_enabled);
    }

    #[test]
    fn wb_is_normalized_to_the_green_reference() {
        assert_eq!(normalize_wb([0.5, 0.25, 0.75]), [2.0, 1.0, 3.0]);
        assert_eq!(normalize_wb([f32::NAN, 1.0, 2.0]), [1.0, 1.0, 1.0]);
        assert_eq!(normalize_wb([1.0, 0.0, 1.0]), [1.0, 1.0, 1.0]);
    }

    #[test]
    fn black_output_trap_names_the_contradiction() {
        let black = [0.001, 0.001, 0.001];
        assert_eq!(
            black_output_report(0.2, black, 1.0, 0.1),
            Some(BlackOutput::Contradiction),
            "signal in, black out"
        );
        assert_eq!(
            black_output_report(0.0, black, 0.15, 1.0),
            Some(BlackOutput::AeLatch),
            "gain floor with a saturated highlight ratio"
        );
        assert_eq!(
            black_output_report(0.0, black, 0.5, 0.2),
            None,
            "a dark scene with a healthy gain is not a trap"
        );
        assert_eq!(
            black_output_report(0.2, [0.5, 0.5, 0.5], 1.0, 0.1),
            None,
            "a visible frame is never a trap"
        );
    }

    #[test]
    fn black_output_trap_pairs_the_input_with_its_own_frame_stats() {
        let dark = [0.001, 0.001, 0.001];
        let bright_frame_input = 0.2;

        // Stats drained from a dark frame carry that frame's input estimate,
        // so the next (bright) frame cannot turn them into a contradiction.
        let dark_stats = PipelineStats {
            channel_means: Some(dark),
            input: Some(0.002),
            ..Default::default()
        };
        assert_eq!(
            black_output_from_stats(&dark_stats, 1.0, 0.1),
            None,
            "a genuinely dark frame with dark input stays silent"
        );

        // The old cross-frame comparison - the bright current frame's raw
        // buffer against these dark means - is exactly what reported the
        // false contradiction.
        assert_eq!(
            black_output_report(bright_frame_input, dark, 1.0, 0.1),
            Some(BlackOutput::Contradiction)
        );

        // When one frame really is bright-input/black-output, it still reports.
        let bright_stats = PipelineStats {
            channel_means: Some(dark),
            input: Some(bright_frame_input),
            ..Default::default()
        };
        assert_eq!(
            black_output_from_stats(&bright_stats, 1.0, 0.1),
            Some(BlackOutput::Contradiction)
        );

        // No carried estimate reads as no signal: only the AE-floor branch.
        let unmeasured = PipelineStats {
            channel_means: Some(dark),
            ..Default::default()
        };
        assert_eq!(black_output_from_stats(&unmeasured, 1.0, 0.1), None);
    }

    /// Controller state for the `tuned_params` tests: a parametric tone and
    /// AWB gains distinct from both the base ISP params and the rectifier
    /// output, so each source is tellable apart.
    fn mock_tuned_controller(engine: &BurnEngine) {
        let mut controller = engine.controller.lock().unwrap();
        controller.tone_contrast = 1.15;
        controller.tone_brightness = 0.02;
        controller.tone_gamma = 2.2;
        controller.awb_gains = [2.5, 1.0, 3.0];
    }

    #[test]
    fn neural_path_keeps_the_controller_parametric_tone() {
        let engine = BurnEngine::new(BurnBackend::Cpu);
        mock_tuned_controller(&engine);
        // Identity CCM (neutral-preserving, so the neural CCM/WB branch stays
        // active) with a distinctive WB; the seven tone outputs are irrelevant
        // to the ISP tone stage now.
        let predicted = RectifierOutput::from_raw(
            &[0.4, 0.0, 0.8],
            &[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            &[0.0; 7],
            &[0.0],
        )
        .expect("rectifier output");
        let raw = vec![0u8; 64 * 64 * 2];
        let params = ProcessParams::new(64, 64, &raw);
        let base = cam_types::isp_params::IspParams::identity();
        let tuned = engine.tuned_params(&params, &predicted, &base);
        let isp = tuned.isp_params.expect("tuned isp params");
        // The ISP tone is the controller's parametric one (gamma 2.2 +
        // contrast + brightness), not the sigmoid curve: cam-burn has no
        // ToneLut reader for `curve_lut`.
        assert!(
            (isp.tone.gamma - 2.2).abs() < 1e-6,
            "gamma={}",
            isp.tone.gamma
        );
        assert!(
            (isp.tone.contrast - 1.15).abs() < 1e-6,
            "contrast={}",
            isp.tone.contrast
        );
        assert!(
            (isp.tone.brightness - 0.02).abs() < 1e-6,
            "brightness={}",
            isp.tone.brightness
        );
        assert!(
            isp.tone.curve_lut.is_empty(),
            "curve_lut={:?}",
            isp.tone.curve_lut
        );
        // WB and CCM still come from the prediction, not the controller.
        let expected_wb = [0.4f32.exp(), 1.0, 0.8f32.exp()];
        let wb = tuned.awb_gains.expect("awb gains");
        for (got, want) in wb.iter().zip(&expected_wb) {
            assert!((got - want).abs() < 1e-6, "wb {got} != {want}");
        }
        assert_eq!(
            tuned.ccm_matrix,
            Some([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0])
        );
    }

    #[test]
    fn tone_is_identical_with_the_neural_path_on_and_off() {
        let engine = BurnEngine::new(BurnBackend::Cpu);
        mock_tuned_controller(&engine);
        let raw = vec![0u8; 64 * 64 * 2];
        let params = ProcessParams::new(64, 64, &raw);
        let base = cam_types::isp_params::IspParams::identity();
        let neural = RectifierOutput::from_raw(
            &[0.0, 0.0, 0.0],
            &[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            &[0.0; 7],
            &[0.0],
        )
        .expect("neural output");
        // The committed rectifier's current CCM: its rows sum far from one,
        // so `validated_ccm` rejects it and the controller branch takes over
        // — the same arm the rectifier-off switch feeds, without touching
        // process-global env or marker files.
        let off_prediction = RectifierOutput::from_raw(
            &[0.0, 0.0, 0.0],
            &[
                0.037, -0.290, -0.352, //
                -0.093, -0.230, 0.263, //
                -0.614, 0.479, -0.149,
            ],
            &[0.0; 7],
            &[0.0],
        )
        .expect("off output");
        let on = engine.tuned_params(&params, &neural, &base);
        let off = engine.tuned_params(&params, &off_prediction, &base);
        let on_tone = &on.isp_params.expect("on isp params").tone;
        let off_tone = &off.isp_params.expect("off isp params").tone;
        assert!((on_tone.gamma - off_tone.gamma).abs() < 1e-6);
        assert!((on_tone.contrast - off_tone.contrast).abs() < 1e-6);
        assert!((on_tone.brightness - off_tone.brightness).abs() < 1e-6);
        assert!(on_tone.curve_lut.is_empty());
        assert!(off_tone.curve_lut.is_empty());
        // And both are the controller's tone, not the neutral 1.0/0.0/1.0.
        assert!((on_tone.gamma - 2.2).abs() < 1e-6);
        assert!((off_tone.gamma - 2.2).abs() < 1e-6);
    }

    /// A `PipelineStats` with the three sections `update_controller` writes
    /// into the rolling-stats slot; calibration/zone stay `None`.
    fn synthetic_stats(means: [f32; 3], tone: [f32; 6], histogram: [f32; 16]) -> PipelineStats {
        PipelineStats {
            channel_means: Some(means),
            tone_stats: Some(tone),
            histogram: Some(histogram),
            ..Default::default()
        }
    }

    #[test]
    fn update_controller_fills_the_ready_stats_slot() {
        let engine = BurnEngine::new(BurnBackend::Cpu);
        let means = [0.25, 0.5, 0.75];
        let tone = [0.42, 0.08, 0.91, 0.05, 0.02, 4096.0];
        let mut histogram = [0.0f32; 16];
        histogram[1] = 0.3;
        histogram[14] = 0.7;
        let stats = synthetic_stats(means, tone, histogram);
        engine.update_controller(&stats).expect("stats update");

        // The existing rotate promotes the written slot to ready.
        let controller = engine.controller.lock().unwrap();
        let ready = controller.ready_stats();
        assert_eq!(ready.channel_means, means);
        // All six tone values are copied; tone_stats[5] = total_px is what
        // makes features.rs `tone_valid` true.
        assert_eq!(ready.tone_stats, tone);
        assert_eq!(ready.tone_stats[5], 4096.0);
        assert_eq!(ready.histogram, histogram);
        assert!(ready.histogram_valid);
        // Zone stats stay out of the slot: features.rs does not read them,
        // so the slot must not claim zone validity.
        assert!(!ready.zone_stats_valid);
        assert!(ready.zone_stats.is_empty());
    }

    #[test]
    fn slot_stats_make_rectifier_features_track_the_frame() {
        // Dark frame: most energy in the lowest coarse bins; bright frame:
        // most energy in the highest ones.
        let mut dark = [0.0f32; 16];
        dark[0] = 0.7;
        dark[1] = 0.2;
        dark[2] = 0.1;
        let mut bright = [0.0f32; 16];
        bright[13] = 0.5;
        bright[14] = 0.3;
        bright[15] = 0.2;
        let engine = BurnEngine::new(BurnBackend::Cpu);
        // Zero-filled buffer: an AHB frame exposes only a host placeholder,
        // so the raw fallback could only produce the uniform histogram.
        let buf = vec![0u8; 64 * 64 * 2];
        let params = ProcessParams::new(64, 64, &buf);

        let dark_stats = synthetic_stats([0.1, 0.1, 0.1], [0.1, 0.0, 0.3, 0.0, 0.0, 4096.0], dark);
        engine.update_controller(&dark_stats).unwrap();
        let dark_features =
            RectifierFeatures::from_frame(&params, &engine.controller.lock().unwrap());
        // The slot histogram drives the features: the dark mean lands far
        // below the uniform placeholder's 0.5, and metadata[8] tracks the
        // 256-bin mean.
        assert!(dark_features.metadata[8] > 0.0 && dark_features.metadata[8] < 0.2);
        assert!(dark_features.histogram[0] > 0.0);
        assert_eq!(dark_features.histogram[255], 0.0);
        let dark_sum: f32 = dark_features.histogram.iter().sum();
        let dark_mean: f32 = dark_features
            .histogram
            .iter()
            .enumerate()
            .map(|(index, value)| index as f32 * value)
            .sum::<f32>()
            / dark_sum;
        assert!((dark_features.metadata[8] - dark_mean / 255.0).abs() < 1e-4);
        assert!((dark_sum - 10_000.0).abs() < 0.01);

        let bright_stats =
            synthetic_stats([0.6, 0.6, 0.6], [0.7, 0.3, 0.95, 0.0, 0.0, 4096.0], bright);
        engine.update_controller(&bright_stats).unwrap();
        let bright_features =
            RectifierFeatures::from_frame(&params, &engine.controller.lock().unwrap());
        // The next frame's slot write is visible: the bright mean lands far
        // above the placeholder, mirroring the dark one.
        assert!(bright_features.metadata[8] > 0.7);
        assert_eq!(bright_features.histogram[0], 0.0);
        assert!(bright_features.histogram[255] > 0.0);
        assert!(bright_features.metadata[8] > dark_features.metadata[8]);
        let bright_sum: f32 = bright_features.histogram.iter().sum();
        let bright_mean: f32 = bright_features
            .histogram
            .iter()
            .enumerate()
            .map(|(index, value)| index as f32 * value)
            .sum::<f32>()
            / bright_sum;
        assert!((bright_features.metadata[8] - bright_mean / 255.0).abs() < 1e-4);
        assert!((bright_sum - 10_000.0).abs() < 0.01);
    }

    #[test]
    fn zero_filled_ahb_placeholder_still_uses_the_stats_slot() {
        let coarse = [
            0.05, 0.0, 0.15, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.8,
        ];
        let engine = BurnEngine::new(BurnBackend::Cpu);
        let stats = synthetic_stats([0.2, 0.4, 0.6], [0.3, 0.1, 0.6, 0.0, 0.0, 4096.0], coarse);
        engine.update_controller(&stats).unwrap();

        // The AHB frame exposes only a zero-filled host placeholder buffer.
        let buf = vec![0u8; 32];
        let params = ProcessParams::new(4, 4, &buf);
        let features = RectifierFeatures::from_frame(&params, &engine.controller.lock().unwrap());

        // The features match the slot expansion exactly: each coarse bin
        // fills 16 fine bins at coarse/16, rescaled to the fixed sum. The
        // raw fallback (a uniform fill on the zero buffer) would produce
        // 10_000/256 in every bin instead.
        let mut expected = [0.0f32; crate::features::HISTOGRAM_LEN];
        let mut sum = 0.0f32;
        for (index, value) in expected.iter_mut().enumerate() {
            *value = coarse[index / 16] / 16.0;
            sum += *value;
        }
        let scale = 10_000.0 / sum;
        for value in expected.iter_mut() {
            *value *= scale;
        }
        for (index, (got, want)) in features.histogram.iter().zip(&expected).enumerate() {
            assert!(
                (got - want).abs() < 1e-3,
                "bin {index}: {got} != {want} (raw fallback fired?)"
            );
        }
        // The coarse shape survives the expansion.
        assert!(features.histogram[0] > 0.0);
        assert!(features.histogram[240] > features.histogram[0]);
        assert!(features.metadata.iter().all(|value| value.is_finite()));
    }

    #[test]
    fn empty_stats_frame_falls_back_per_frame_without_nan() {
        let engine = BurnEngine::new(BurnBackend::Cpu);
        // Every section present but zeroed: the histogram section exists,
        // so the slot marks itself valid (the MNN contract), while the
        // all-zero bins send the feature extractor to the per-frame raw
        // fallback.
        let stats = synthetic_stats([0.0; 3], [0.0; 6], [0.0; 16]);
        engine.update_controller(&stats).unwrap();

        let controller = engine.controller.lock().unwrap();
        let ready = controller.ready_stats();
        assert!(ready.histogram_valid);
        assert_eq!(ready.histogram, [0.0; 16]);
        assert_eq!(ready.channel_means, [0.0; 3]);

        let buf = vec![0u8; 64 * 64 * 2];
        let params = ProcessParams::new(64, 64, &buf);
        let features = RectifierFeatures::from_frame(&params, &controller);
        // Zero buffer -> uniform placeholder from the fallback, never NaN.
        let expected_bin = 10_000.0 / crate::features::HISTOGRAM_LEN as f32;
        assert!(features
            .histogram
            .iter()
            .all(|value| (value - expected_bin).abs() < 1e-3));
        assert!(features.metadata.iter().all(|value| value.is_finite()));
        // No usable histogram and tone_stats[5] = 0: the training defaults.
        assert!((features.metadata[8] - 0.5).abs() < 1e-6);
        assert!((features.metadata[9] - 0.5).abs() < 1e-6);
    }

    #[test]
    fn stats_slot_holds_the_last_written_values_across_cadence_gaps() {
        let mut engine = BurnEngine::new(BurnBackend::Cpu);
        let bright = synthetic_stats(
            [0.6, 0.6, 0.6],
            [0.7, 0.3, 0.95, 0.0, 0.0, 4096.0],
            [
                0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.4, 0.3, 0.2, 0.1,
            ],
        );
        engine.update_controller(&bright).unwrap();

        // A stats-stride gap: the pipeline skips the readback, so
        // `update_controller` is not called and the slot must keep the
        // last written values.
        let ready = engine.controller.lock().unwrap().ready_stats().clone();
        assert_eq!(ready.channel_means, [0.6, 0.6, 0.6]);
        assert!(ready.histogram_valid);

        // `stats_enabled = false` makes the update a no-op: the slot still
        // holds the bright frame, not the dark one below.
        let dark = synthetic_stats(
            [0.05, 0.05, 0.05],
            [0.05, 0.0, 0.1, 0.0, 0.0, 4096.0],
            [
                1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0,
            ],
        );
        engine.set_stats_enabled(false);
        engine.update_controller(&dark).unwrap();
        let controller = engine.controller.lock().unwrap();
        let ready = controller.ready_stats();
        assert_eq!(ready.channel_means, [0.6, 0.6, 0.6]);
        assert_eq!(ready.tone_stats[0], 0.7);
        assert!(ready.histogram[12] > 0.0);
    }
}
