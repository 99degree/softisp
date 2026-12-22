//! The per-worker capture → infer → present loop. Split out of
//! `pipeline_runner.rs`.

use super::*;
use crate::camera::{
    comparison_due, format_comparison, hal_controller_input, latest_hal3a_ref, CtrlSnapshot,
};
use crate::startup::{self as startup, Phase};
use std::sync::atomic::{AtomicUsize, Ordering};

/// Captured-frame cadence of the HAL 3A comparison line: the first frame,
/// then every 100th — the same rhythm as the capture/handoff diagnostics, so
/// the line cannot flood the rotating app log.
const HAL3A_LOG_EVERY: u64 = 100;

/// The worker whose engine runs with its own stats path off — engine B of
/// the ping-pong pair: `app/preview.rs` builds engine A with stats on and
/// engine B with stats off, and `PipelineRunner::new` gives worker `i`
/// engine `i`. The HAL fallback controller feeds only this worker — both
/// workers share one controller, and engine A's worker already feeds it
/// from its own stats (feeding it from both would double-apply).
const HAL_FALLBACK_WORKER: usize = 1;

/// Whether a worker needs the AHB input/output slots for its engine.
///
/// Direct Vulkan does even on its own: `DirectVulkanEngine::process` requires
/// an input and an output AHB, so gating its slots on the MNN/Burn engine being
/// active would starve it (the device symptom: every frame rejected with
/// "requires input and output AHardwareBuffers").
fn worker_uses_ahb(mnn: bool, burn: bool, ahb_native: bool) -> bool {
    mnn || burn || ahb_native
}

/// Measure-point logging: how often a per-frame phase timestamp is emitted.
/// The first frame always logs so a cold run shows the full ordering.
#[cfg(feature = "mnn")]
const MEASURE_EVERY: u64 = 100;

/// Whether a measure point should be emitted for `frame`: the first frame
/// always logs, then every `every` frame. Pure so it can be covered by a
/// hermetic test.
#[cfg(feature = "mnn")]
fn should_log_measure(frame: u64, every: u64) -> bool {
    frame == 0 || frame.is_multiple_of(every)
}

/// Log one measure point, throttled to the first frame and every
/// `MEASURE_EVERY` frame thereafter, so the per-frame log cannot flood the
/// app log. Gated by the `debug` log level: builds whose max level is above
/// Debug pay only a cheap counter check.
///
/// The device run can A/B the capture → prepare → infer → handoff → finish
/// ordering by comparing these timestamps across builds.
#[cfg(feature = "mnn")]
fn measure_point(worker: usize, frame: u64, event: &str, elapsed_ns: u64) {
    if should_log_measure(frame, MEASURE_EVERY) {
        log::debug!("worker {worker}: measure frame={frame} event={event} elapsed_ns={elapsed_ns}");
    }
}

/// Capture cadence of the input-stage sub-bracket line: the first frame, then
/// every 100th sequence number, matching the other timing lines so it cannot
/// flood the rotating app log.
const STAGE_LOG_EVERY: u64 = 100;

/// Output AHB slots kept for the DirectVulkan path.
///
/// The presenter holds one slot's lease until the compositor releases it (the
/// next present), so a single slot serializes the worker with the display: the
/// worker blocks in `wait_ready` for roughly one present interval every frame.
/// A small ring lets the worker fill a free slot while the presenter still
/// reads a previous one. MNN and Burn keep one stable slot - their sessions
/// import the AHB once and must see the same buffer every frame.
const DV_OUTPUT_RING: usize = 3;

/// Whether the input-stage line is due for sequence `frame`: the first frame
/// (0) always logs, then every `every` frame. Pure so it has a hermetic test.
fn should_log_stage(frame: u64, every: u64) -> bool {
    frame.is_multiple_of(every)
}

/// The worker's input-stage sub-brackets, aggregated into one line.
///
/// `total_ns` covers the whole window (`stage_t0` to the engine call);
/// `params_ns` is the ISP parameter build + input binding, `wait_ready_ns` the
/// output-AHB lease wait and `begin_gpu_window_ns` the AHB lock/import. Split,
/// they tell presenter backpressure (a large `wait_ready`) apart from input
/// staging cost.
#[derive(Default, Clone, Copy, PartialEq, Eq)]
struct StageTimings {
    total_ns: u64,
    params_ns: u64,
    wait_ready_ns: u64,
    begin_gpu_window_ns: u64,
}

impl StageTimings {
    fn ms(ns: u64) -> f64 {
        ns as f64 / 1_000_000.0
    }

    fn format(&self, worker: usize, frame: u64) -> String {
        format!(
            "worker {worker}: input-stage frame={frame} total={:.1}ms params={:.1}ms \
             wait_ready={:.1}ms begin_gpu_window={:.1}ms",
            Self::ms(self.total_ns),
            Self::ms(self.params_ns),
            Self::ms(self.wait_ready_ns),
            Self::ms(self.begin_gpu_window_ns),
        )
    }
}

/// Emit the input-stage line when it is due for `frame`.
fn log_stage(worker: usize, frame: u64, timings: StageTimings) {
    if should_log_stage(frame, STAGE_LOG_EVERY) {
        log::info!("{}", timings.format(worker, frame));
    }
}

/// Round-robin index of the first free slot in a ring.
///
/// Pure, so the selection is covered without a real AHB. Starts at `next` so
/// consecutive frames rotate through the ring instead of always taking slot 0
/// (which would leave the other slots idle and reintroduce the serialization
/// the ring removes).
fn pick_free_slot(busy: &[bool], next: usize) -> Option<usize> {
    if busy.is_empty() {
        return None;
    }
    (0..busy.len())
        .map(|k| (next + k) % busy.len())
        .find(|&i| !busy[i])
}

/// Loop-carried state of one pipeline worker.
struct WorkerState<'a> {
    /// Capture geometry of the camera frame: the input tensor extent.
    geometry: Option<(u32, u32)>,
    /// Presented extent, latched from finished frames (see [`OutputExtent`]).
    /// The output AHB is sized from this, never from the capture geometry.
    output_extent: Option<OutputExtent>,
    /// Slots replaced by an extent change. Views are refcounted now, but the
    /// worker's GPU import cache (`state.gpu_ahb`) keeps a `VkBuffer` bound to
    /// the old AHB without holding that reference, and the preview holds the
    /// last presented view for repaints. Retaining a few old slots keeps both
    /// safe. See [`RETIRED_OUTPUT_SLOTS`].
    retired_slots: Vec<AhbOutputSlot>,
    prepared: Option<PreparedFrame<'a>>,
    /// Output AHB slots. One for MNN/Burn (their sessions bind a stable
    /// buffer); [`DV_OUTPUT_RING`] for DirectVulkan, so a presenter lease on
    /// one slot does not stall the next frame.
    ahb_ring: Vec<AhbOutputSlot>,
    input_ahb_slot: Option<AhbInputSlot>,
    ahb_wanted_last: bool,
    /// Output buffer binding pre-prepared for the next frame during the
    /// pre-capture window: the AHB pointer/length/generation captured once
    /// per slot lifetime while the camera fills a frame's buffer. Reused on
    /// the inference critical path instead of re-deriving `slot.buffers()`
    /// per frame. Pure metadata — no lease, no window — so it can never keep
    /// the presenter from a slot it is still reading. Cleared whenever the
    /// output slot is swapped, retired or the binding mode changes.
    prepared_output: Option<cam_types::AhbBinding>,
    /// Last reason a frame had to fall back from the output AHB to the host
    /// decode, so each reason is logged once per worker instead of every frame.
    ahb_skip_reason: Option<&'static str>,
    mnn_input_ahb_ok: bool,
    frames_captured: u64,
    empty_polls: u64,
    capture_errors: u64,
    camera_lock_warned: bool,
    ahb_no_copy_warned: bool,
    stabilizer: WarpStabilizer,
    reading: SensorReading,
    #[cfg(feature = "burn-wgpu")]
    gpu_ahb: Option<GpuAhbTarget>,
    #[cfg(feature = "burn-wgpu")]
    gpu_ahb_disabled: bool,
    #[cfg(feature = "burn-wgpu")]
    gpu_input: Option<crate::wgpu_input::GpuInputFill>,
    #[cfg(feature = "burn-wgpu")]
    gpu_input_disabled: bool,
    #[cfg(feature = "burn-wgpu")]
    gpu_input_warned: bool,
}

/// Superseded output slots kept alive after an extent change.
///
/// An `AhbView` now keeps its allocation alive by itself, but the worker's GPU
/// import cache (`state.gpu_ahb`) and the engine session can still reference a
/// slot's AHB without holding such a view, and the preview keeps the last
/// presented view for repaints. Extent changes are rare (sensor mode / profile
/// / rotation), so retaining a few old allocations costs little next to a
/// use-after-free; by the time this many newer extents have retired the
/// oldest, every user of it is long gone. Sized for the [`DV_OUTPUT_RING`]
/// slots retired together on one extent change, plus a previous generation.
const RETIRED_OUTPUT_SLOTS: usize = 8;

/// Presented extent latched from a finished frame, plus the capture extent it
/// was derived from.
///
/// The engine applies rotation and the RGB tail downscale before returning, so
/// its output extent is what the presenter shows and what the output AHB must
/// hold. Keeping the capture extent alongside it lets a resolution change be
/// told apart from a transient error (see [`output_slot_extent`]).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct OutputExtent {
    presented: (u32, u32),
    capture: (u32, u32),
}

/// Next latched output extent after one frame.
///
/// A frame that reached the presenter is authoritative: `presented` replaces
/// the latch (rotation and the RGB tail are already applied). A failed frame
/// presented nothing and keeps the latch; [`output_slot_extent`] notices a
/// capture change on its own.
fn next_output_extent(
    latched: Option<OutputExtent>,
    presented: Option<(u32, u32)>,
    capture: (u32, u32),
) -> Option<OutputExtent> {
    presented.map_or(latched, |presented| {
        Some(OutputExtent { presented, capture })
    })
}

/// Extent the output AHB should have right now.
///
/// The latched presented extent while it belongs to the current capture
/// geometry. Otherwise the engine's declared output extent (the pipeline's
/// display geometry, when it fixes one) is authoritative: right after a
/// capture change the latch is stale, and the capture extent is only an upper
/// bound for a pipeline that resamples or rotates down. A capture extent is
/// the last resort - before the first frame when the engine declares nothing.
fn output_slot_extent(
    latch: Option<OutputExtent>,
    capture: Option<(u32, u32)>,
    declared: Option<(u32, u32)>,
) -> Option<(u32, u32)> {
    match (latch, capture) {
        (Some(latch), Some(capture)) if latch.capture == capture => Some(latch.presented),
        _ => declared.or(capture),
    }
}

/// Record the extent of a finished frame on the worker state.
///
/// `presented` is the extent handed to the presenter (`None` for a failed
/// frame) and `capture` the camera frame it came from. See
/// [`next_output_extent`] for the policy.
fn latch_output(
    state: &mut WorkerState<'_>,
    worker: usize,
    presented: Option<(u32, u32)>,
    capture: (u32, u32),
) {
    let next = next_output_extent(state.output_extent, presented, capture);
    if next == state.output_extent {
        return;
    }
    if let Some(latch) = next {
        log::info!(
            "worker {worker}: output extent {}x{} (capture {}x{})",
            latch.presented.0,
            latch.presented.1,
            latch.capture.0,
            latch.capture.1
        );
    }
    state.output_extent = next;
}

/// Keep a replaced slot alive until its views are gone.
/// See [`RETIRED_OUTPUT_SLOTS`].
fn retire_slot(state: &mut WorkerState<'_>, slot: AhbOutputSlot) {
    state.retired_slots.push(slot);
    if state.retired_slots.len() > RETIRED_OUTPUT_SLOTS {
        state.retired_slots.remove(0);
    }
}

/// Release this frame's output slot lease, if it still owns one.
///
/// The lease clears the slot only while it is the current owner, so a stale
/// frame can never free a slot a newer frame has taken.
fn release_lease(lease: &mut Option<AhbLease>) {
    if let Some(lease) = lease.take() {
        lease.release();
    }
}

/// Whether the pre-prepared output binding needs (re)capturing on the
/// pre-capture window: only when no binding has been cached for the current
/// slot lifetime. The worker clears [`WorkerState::prepared_output`] whenever
/// the output slot is swapped, retired or the binding mode changes, so a
/// non-`None` cache is always bound to the live slot and never holds a lease.
fn output_binding_precapture_needed(cached: &Option<cam_types::AhbBinding>) -> bool {
    cached.is_none()
}

/// Keep the worker's output AHB ring in sync with the presented extent.
///
/// `ring_len` slots per worker, reused while the extent is stable and
/// recreated when it changes (sensor mode, profile or rotation), so every
/// resolution is presented 1:1. The extent comes from [`output_slot_extent`]:
/// the latched presented size while it is current, otherwise the capture
/// geometry (before the first frame or right after a capture change).
/// Rebinding would leave MNN's imported VkBuffer pointing at the old buffer,
/// so a size change drops and recreates every slot (and invalidates any staged
/// prepare). Each slot is always an `R8G8B8A8` image AHB (displayable by
/// SurfaceFlinger, importable as a texture by the presenter), whatever the
/// present path.
fn refresh_output_slot(
    state: &mut WorkerState<'_>,
    ahb_wanted: bool,
    declared: Option<(u32, u32)>,
    ring_len: usize,
) {
    if !ahb_wanted {
        let old = std::mem::take(&mut state.ahb_ring);
        for slot in old {
            retire_slot(state, slot);
        }
        state.prepared_output = None;
        return;
    }
    let Some((w, h)) = output_slot_extent(state.output_extent, state.geometry, declared) else {
        return;
    };
    let same_extent = state
        .ahb_ring
        .first()
        .is_some_and(|s| s.width() == w && s.height() == h);
    if same_extent && state.ahb_ring.len() == ring_len {
        return;
    }
    // While the presenter still owns any slot, keep the ring and retry after
    // the handoff: swapping now would leave the staged prepare bound to a slot
    // that is no longer current.
    if state.ahb_ring.iter().any(AhbOutputSlot::is_busy) {
        return;
    }
    // Same extent, just fewer slots than wanted (a previous allocation
    // failed): grow in place so a persistent failure never churns the slots
    // that already work.
    if same_extent && state.ahb_ring.len() < ring_len {
        while state.ahb_ring.len() < ring_len {
            let index = state.ahb_ring.len();
            match AhbOutputSlot::new(w, h, index as u64) {
                Ok(slot) => state.ahb_ring.push(slot),
                Err(e) => {
                    log::warn!("AHB output slot unavailable: {e}");
                    return;
                }
            }
        }
        return;
    }
    // New extent (or a smaller ring): build the whole ring first, then retire
    // the old one, so a failed allocation leaves the working ring in place.
    let mut fresh = Vec::with_capacity(ring_len);
    for index in 0..ring_len {
        match AhbOutputSlot::new(w, h, index as u64) {
            Ok(slot) => fresh.push(slot),
            Err(e) => {
                log::warn!("AHB output slot unavailable: {e}");
                return;
            }
        }
    }
    let old = std::mem::replace(&mut state.ahb_ring, fresh);
    for slot in old {
        retire_slot(state, slot);
    }
    state.prepared = None;
    state.prepared_output = None;
}

/// Whether a raw camera frame dump is requested.
///
/// `SOFTISP_RAW_DUMP=1` or `/sdcard/download/softisp-raw-dump`. The dump is
/// re-armed by deleting the previous file, so one marker file captures one
/// frame per relaunch.
fn raw_dump_requested() -> bool {
    std::env::var_os("SOFTISP_RAW_DUMP").is_some()
        || std::path::Path::new("/sdcard/download/softisp-raw-dump").exists()
}

/// Write one tightly packed Bayer frame to `/sdcard/download/raw_frame_WxH.bin`.
///
/// Kept out of the repository: the dump contains captured imagery and is
/// deleted after the offline analysis (AGENTS.md §6).
fn dump_raw_frame(frame: &RawFrame) {
    if frame.data.is_empty() {
        // An AHB skip-CPU frame carries no host pixels; the old zero-filled
        // placeholder would have written a ~10 MB file of zeros.
        log::warn!(
            "raw dump skipped: AHB frame {}x{} carries no host copy",
            frame.width,
            frame.height
        );
        return;
    }
    let path = format!(
        "/sdcard/download/raw_frame_{}x{}.bin",
        frame.width, frame.height
    );
    if std::path::Path::new(&path).exists() {
        return;
    }
    match std::fs::write(&path, frame.data_bytes()) {
        Ok(()) => log::info!(
            "dumped raw frame {}x{} ({}B) to {path}",
            frame.width,
            frame.height,
            frame.data.len() * 2
        ),
        Err(error) => log::warn!("raw frame dump failed: {error}"),
    }
}

/// Whether the captured frame should be replaced by a synthetic pattern.
///
/// `SOFTISP_SYNTH_INPUT=1` or `/sdcard/download/softisp-synth-input`.
fn synth_input_requested() -> bool {
    std::env::var_os("SOFTISP_SYNTH_INPUT").is_some()
        || std::path::Path::new("/sdcard/download/softisp-synth-input").exists()
}

/// Swap the captured Bayer data for a known synthetic pattern.
///
/// The camera keeps running (timing, AHB slots, sensor metadata), but the ISP
/// sees `synth_bayer::bayer_maze` samples at the captured geometry, which are
/// known exactly. A wrong output is then a pipeline bug, not a scene: the
/// maze's 2x2 quads make demosaic interpolation errors visible, and its
/// per-site values make CFA-plane ordering checkable. The camera AHB is
/// dropped because the synthetic samples only exist on the host.
fn with_synth_input(mut frame: RawFrame, config: &PipelineConfig) -> RawFrame {
    if !synth_input_requested() {
        return frame;
    }
    // `synth_bayer` generates 14-bit values; scale them into this sensor's
    // range so the pattern exercises the pipeline instead of clipping it.
    let black = config.black_level.iter().copied().fold(0.0f32, f32::max);
    let span = (config.sensor_max - black).max(1.0);
    let scale = span / 16383.0;
    let bytes = cam_isp::synth_bayer::bayer_maze(frame.width, frame.height);
    let samples = frame.width as usize * frame.height as usize;
    let Ok(mut data) = cam_types::mmap_buffer::MmapVec::<u16>::zeroed(samples) else {
        log::warn!("synthetic input mmap failed; keeping camera frame");
        return frame;
    };
    for (index, pair) in bytes.as_chunks::<2>().0.iter().enumerate().take(samples) {
        let value = u16::from_le_bytes(*pair) as f32;
        data[index] = (black + value * scale).clamp(0.0, config.sensor_max) as u16;
    }
    frame.data = data;
    frame.ahb = None;
    frame.ahb_capacity_bytes = 0;
    frame
}

/// Whether a presented-frame dump is requested.
///
/// `SOFTISP_FRAME_DUMP=1` or `/sdcard/download/softisp-frame-dump`; deleting
/// the dump file re-arms it.
pub(super) fn frame_dump_requested() -> bool {
    std::env::var_os("SOFTISP_FRAME_DUMP").is_some()
        || std::path::Path::new("/sdcard/download/softisp-frame-dump").exists()
}

/// Write one presented frame (whatever the selected engine produced) to
/// `/sdcard/download/presented_frame_WxH_KIND.bin`.
///
/// This is the engine-comparison dump: Burn and MNN write the same file name
/// for the same size and layout, so the two engines can be compared offline
/// on the device without screenshots.
pub(super) fn dump_presented_frame(done: &Done) {
    if done.data.is_empty() {
        return;
    }
    let kind = match done.kind {
        FrameKind::Bgra => "bgra",
        FrameKind::PlanarRgbF32 => "rgb_f32",
    };
    let path = format!(
        "/sdcard/download/presented_frame_{}x{}_{kind}.bin",
        done.width, done.height
    );
    if std::path::Path::new(&path).exists() {
        return;
    }
    match std::fs::write(&path, &done.data) {
        Ok(()) => log::info!(
            "dumped presented frame {}x{} {kind} ({}B) to {path}",
            done.width,
            done.height,
            done.data.len()
        ),
        Err(error) => log::warn!("presented frame dump failed: {error}"),
    }
}

/// What one camera poll produced.
enum CaptureOutcome {
    /// A frame is ready: geometry latched and synthetic input applied.
    Frame(RawFrame),
    /// No frame yet, or a capture error: the caller should poll again.
    Retry,
    /// The stop flag was observed: the caller should exit.
    Stop,
}

/// Fallback fake-camera frame size when neither an explicit `WxH` value nor
/// the pipeline input geometry is known.
const FAKE_CAMERA_DEFAULT: (u32, u32) = (1920, 1080);

/// Parse `WxH` (e.g. `1920x1080`) into an even, non-zero size.
fn parse_frame_size(value: &str) -> Option<(u32, u32)> {
    let value = value.trim();
    let (w, h) = value.split_once(['x', 'X', '*'])?;
    let w: u32 = w.trim().parse().ok()?;
    let h: u32 = h.trim().parse().ok()?;
    Some(((w & !1).max(2), (h & !1).max(2)))
}

/// Choose the fake-camera frame size from an explicit request and the pipeline
/// geometry, returning the size to generate and any request it overrode.
///
/// The pipeline graph is built for one fixed input extent, so a synthetic
/// frame of any other size aborts inside the engine on a mismatched tensor
/// shape (the device crash: a 1920x1080 frame against a 2592x1940 graph). The
/// geometry therefore wins over a disagreeing request, which is returned so
/// the caller can warn instead of silently generating the wrong size. A
/// request is honored while the geometry is unknown, and the default covers
/// both being absent.
fn resolve_fake_size(
    requested: Option<(u32, u32)>,
    geometry: Option<(u32, u32)>,
) -> ((u32, u32), Option<(u32, u32)>) {
    match (requested, geometry) {
        (Some(requested), Some(geometry)) if requested != geometry => (geometry, Some(requested)),
        (Some(requested), _) => (requested, None),
        (None, Some(geometry)) => (geometry, None),
        (None, None) => (FAKE_CAMERA_DEFAULT, None),
    }
}

/// Fake-camera frame size for this pipeline, or `None` when real capture is
/// active.
///
/// Enabled by `SOFTISP_FAKE_CAMERA` (env / `debug.softisp.fake_camera` prop /
/// `/sdcard/download/softisp-fake-camera` marker) or by the plural
/// `/sdcard/downloads/softisp-fake-camera` marker. Frames are generated at the
/// pipeline's input geometry (the sensor extent the graph was built for); a
/// `WxH` value is honored only when it matches that geometry, and is ignored
/// with a warning otherwise. Without a known geometry, the value (or the
/// 1920x1080 default) is used as before.
fn fake_camera_size(config: &PipelineConfig) -> Option<(u32, u32)> {
    let flag = &crate::runtime_config::FAKE_CAMERA;
    let plural_marker = std::path::Path::new("/sdcard/downloads/softisp-fake-camera").exists();
    if !flag.enabled() && !plural_marker {
        return None;
    }
    let requested = if flag.enabled() {
        flag.value().and_then(|v| parse_frame_size(&v))
    } else {
        None
    };
    let geometry = config.input_geometry.filter(|&(w, h)| w > 0 && h > 0);
    let (size, ignored) = resolve_fake_size(requested, geometry);
    if let Some(ignored) = ignored {
        // Latched: this runs once per frame, and the mismatch cannot change.
        static WARNED: std::sync::Once = std::sync::Once::new();
        WARNED.call_once(|| {
            log::warn!(
                "fake camera: ignoring requested {}x{}; the pipeline was built for {}x{}",
                ignored.0,
                ignored.1,
                size.0,
                size.1
            );
        });
    }
    Some(size)
}

/// Vertical colour bars in the synthetic test plate.
const PLATE_BARS: usize = 8;

/// SMPTE-like bar colours `[R, G, B]` in 0..=1, in bar order.
const PLATE_BAR_COLORS: [[f32; 3]; PLATE_BARS] = [
    [1.0, 1.0, 1.0], // white
    [1.0, 1.0, 0.0], // yellow
    [0.0, 1.0, 1.0], // cyan
    [0.0, 1.0, 0.0], // green
    [1.0, 0.0, 1.0], // magenta
    [1.0, 0.0, 0.0], // red
    [0.0, 0.0, 1.0], // blue
    [0.0, 0.0, 0.0], // black
];

/// Steps in the horizontal brightness ramp (one full sawtooth across a row).
const PLATE_RAMP_STEPS: usize = 64;

/// The CFA channel at site `(x, y)`: 0 = R, 1 = G, 2 = B.
///
/// `bayer_pattern` is the ISP encoding (0 RGGB, 1 GRBG, 2 GBRG, 3 BGGR); an
/// unknown value falls back to RGGB the way the ISP blocks treat it.
fn cfa_channel(bayer_pattern: i32, x: usize, y: usize) -> usize {
    // 2x2 phase tables, `[row][column]`, in R/G/B order.
    const PHASES: [[[usize; 2]; 2]; 4] = [
        [[0, 1], [1, 2]], // RGGB
        [[1, 0], [2, 1]], // GRBG
        [[1, 2], [0, 1]], // GBRG
        [[2, 1], [1, 0]], // BGGR
    ];
    PHASES[bayer_pattern.clamp(0, 3) as usize][y & 1][x & 1]
}

/// One plate pixel: bar `bar`, ramp step `ramp`, and whether it lies in the
/// moving bright band, as linear RGB in 0..=1.
fn plate_color(bar: usize, ramp: usize, band: bool) -> [f32; 3] {
    let base = PLATE_BAR_COLORS[bar % PLATE_BARS];
    let ramp_gain = 0.3 + 0.7 * (ramp % PLATE_RAMP_STEPS) as f32 / PLATE_RAMP_STEPS as f32;
    let band_gain = if band { 1.0 } else { 0.55 };
    let gain = ramp_gain * band_gain;
    [base[0] * gain, base[1] * gain, base[2] * gain]
}

/// Emit the `width x height` colour test plate for frame `seq`.
///
/// The bars shift one position per frame, the horizontal ramp phase advances
/// and a bright band moves vertically, so consecutive frames differ visibly
/// while each frame is fully deterministic in `seq`. Everything is tracked
/// with counters, so the generator stays a single pass with no allocation of
/// its own (the caller owns the frame buffer).
fn plate_frame(
    width: usize,
    height: usize,
    seq: u64,
    mut emit: impl FnMut(usize, usize, [f32; 3]),
) {
    if width == 0 || height == 0 {
        return;
    }
    let bar_width = width.div_ceil(PLATE_BARS).max(1);
    let bar_shift = (seq as usize) % PLATE_BARS;
    let band_height = (height / 8).max(1);
    let band_shift = (seq as usize).wrapping_mul(37) % height;
    for y in 0..height {
        let band = (y + band_shift) % height < band_height;
        let mut bar = bar_shift;
        let mut in_bar = 0usize;
        let mut ramp = (seq as usize).wrapping_mul(7) % PLATE_RAMP_STEPS;
        let mut ramp_acc = 0usize;
        for x in 0..width {
            if in_bar == bar_width {
                in_bar = 0;
                bar = (bar + 1) % PLATE_BARS;
            }
            emit(x, y, plate_color(bar, ramp, band));
            in_bar += 1;
            ramp_acc += PLATE_RAMP_STEPS;
            if ramp_acc >= width {
                ramp_acc -= width;
                ramp = (ramp + 1) % PLATE_RAMP_STEPS;
            }
        }
    }
}

/// Build one deterministic synthetic RAW16 Bayer frame.
///
/// The pixel values are a CFA-aware colour test plate (each site takes its
/// Bayer channel from the plate colour) scaled into the sensor range, so the
/// demosaiced output shows recognizable, animated colour bars. No camera/AHB
/// handle is attached.
fn generate_fake_frame(
    width: u32,
    height: u32,
    config: &PipelineConfig,
    seq: u64,
) -> Option<RawFrame> {
    let samples = width as usize * height as usize;
    let Ok(mut data) = cam_types::mmap_buffer::MmapVec::<u16>::zeroed(samples) else {
        log::warn!("fake camera: frame mmap failed for {}x{}", width, height);
        return None;
    };
    let black = config.black_level.iter().copied().fold(0.0f32, f32::max);
    let span = (config.sensor_max - black).max(1.0);
    let pattern = config.bayer_pattern;
    let sensor_max = config.sensor_max;
    let stride = width as usize;
    plate_frame(stride, height as usize, seq, |x, y, color| {
        let value = color[cfa_channel(pattern, x, y)];
        data[y * stride + x] = (black + value * span).clamp(0.0, sensor_max) as u16;
    });
    Some(RawFrame {
        data,
        width,
        height,
        // Monotonic synthetic timestamp (~30 fps cadence) so downstream timing is stable.
        timestamp_ns: seq.saturating_mul(33_333_333),
        ahb_capacity_bytes: 0,
        ahb: None,
    })
}

/// Poll the camera once, updating the capture counters and latching the
/// geometry of a fresh frame.
///
/// The camera mutex is held for the whole capture, including the pixel copy,
/// so this is also where the lock-hold warning is measured.
fn capture_one(
    worker: usize,
    state: &mut WorkerState<'_>,
    camera: &Mutex<Option<CameraSession>>,
    config: &PipelineConfig,
    stop: &AtomicBool,
) -> CaptureOutcome {
    if let Some((w, h)) = fake_camera_size(config) {
        if stop.load(Ordering::Acquire) {
            return CaptureOutcome::Stop;
        }
        // Pace synthetic frames roughly like a real camera (~30 fps) so the
        // worker does not spin and flood the presenter/logs.
        thread::sleep(Duration::from_millis(33));
        let seq = state.frames_captured;
        let Some(frame) = generate_fake_frame(w, h, config, seq) else {
            state.capture_errors += 1;
            thread::sleep(Duration::from_millis(100));
            return CaptureOutcome::Retry;
        };
        state.frames_captured += 1;
        if state.frames_captured == 1 || state.frames_captured.is_multiple_of(100) {
            log::info!(
                "worker {worker}: fake camera frame {} ({}x{}, CFA colour test plate)",
                state.frames_captured,
                frame.width,
                frame.height
            );
        }
        state.geometry = Some((frame.width, frame.height));
        return CaptureOutcome::Frame(frame);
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
        return CaptureOutcome::Stop;
    }

    let frame = match captured {
        Ok(Some(frame)) => {
            state.frames_captured += 1;
            if state.frames_captured == 1 {
                // First camera frame acquired: capture is producing frames.
                startup::mark(Phase::FirstAcquire);
            }
            if state.frames_captured == 1 || state.frames_captured.is_multiple_of(100) {
                log::info!(
                    "worker {worker}: captured frame {} ({}x{})",
                    state.frames_captured,
                    frame.width,
                    frame.height
                );
            }
            frame
        }
        Ok(None) => {
            state.empty_polls += 1;
            if state.empty_polls.is_multiple_of(1000) {
                log::info!("worker {worker}: {} polls with no frame", state.empty_polls);
            }
            if stop.load(Ordering::Acquire) {
                return CaptureOutcome::Stop;
            }
            thread::sleep(Duration::from_millis(2));
            return CaptureOutcome::Retry;
        }
        Err(e) => {
            state.capture_errors += 1;
            if state.capture_errors <= 3 || state.capture_errors.is_multiple_of(1000) {
                log::warn!(
                    "worker {worker}: next_frame error x{}: {e}",
                    state.capture_errors
                );
            }
            if stop.load(Ordering::Acquire) {
                return CaptureOutcome::Stop;
            }
            thread::sleep(Duration::from_millis(5));
            return CaptureOutcome::Retry;
        }
    };
    state.geometry = Some((frame.width, frame.height));
    CaptureOutcome::Frame(with_synth_input(frame, config))
}

/// The internal controller's current values for one HAL 3A comparison line,
/// read under its mutex. This worker owns the engine, so the only other
/// holder of the lock is this same thread's own `process()` call — and the
/// log site runs before `process()`, so there is neither contention nor a
/// deadlock risk.
fn controller_snapshot(engine: &dyn IspEngine) -> CtrlSnapshot {
    let guard = engine
        .controller()
        .lock()
        .unwrap_or_else(|e| e.into_inner());
    CtrlSnapshot {
        awb_gains: guard.get_awb_gains(),
        ccm: guard.get_ccm(),
        exposure_gain: guard.get_effective_exposure_gain(),
        lsc_strength: guard.get_lsc_strength(),
        vcm_position: guard.get_vcm_position(),
        brightness: guard.get_brightness(),
    }
}

/// RAII permit for one in-flight frame. Decremented on drop so every exit path
/// (including early `continue`/`break` after a frame was captured) releases it.
struct InFlightPermit<'a> {
    counter: &'a AtomicUsize,
}

impl Drop for InFlightPermit<'_> {
    fn drop(&mut self) {
        self.counter.fetch_sub(1, Ordering::AcqRel);
    }
}

/// The AHB CPU write window of the current frame.
///
/// Closed explicitly before the frame is handed to the presenter; `Drop`
/// unlocks it on every early exit (`continue`/`break`) too, so a branch that
/// skips the explicit close cannot leave the buffer locked.
struct CpuWindowGuard {
    view: Option<crate::ahb_output::AhbView>,
    /// The context that locked the mapping: only it may unlock it (audit
    /// defect #10). The worker owns its output slot's mapping.
    owner: u64,
}

impl CpuWindowGuard {
    fn new(owner: u64) -> Self {
        Self { view: None, owner }
    }

    fn is_open(&self) -> bool {
        self.view.is_some()
    }

    /// Unlock the window. Idempotent: a second call, or one on a GPU-written
    /// AHB that was never CPU-locked, is a no-op.
    fn close(&mut self) -> Result<(), String> {
        match self.view.take() {
            Some(view) => view.end_cpu_write(self.owner),
            None => Ok(()),
        }
    }
}

impl Drop for CpuWindowGuard {
    fn drop(&mut self) {
        if let Some(view) = self.view.take() {
            if let Err(e) = view.end_cpu_write(self.owner) {
                log::warn!("AHB unlock on exit path failed: {e}");
            }
        }
    }
}

pub(super) fn worker_loop(worker: usize, engine: Box<dyn IspEngine>, shared: WorkerShared) {
    let WorkerShared {
        camera,
        stop,
        seq,
        show_raw,
        ahb_present,
        in_flight,
        queued,
        config,
        tx,
    } = shared;
    let in_flight_cap = 2usize;
    let mut throttled_skips: u64 = 0;
    #[cfg(feature = "mnn")]
    let mnn = engine.as_any().downcast_ref::<MnnEngine>();
    // The MNN engine is a trait object from libcam_mnn.so when the feature is
    // off; its concrete type cannot be downcast across the library boundary.
    #[cfg(not(feature = "mnn"))]
    let mnn = None::<&()>;
    // The GPU-facing capability of the engine, if it has one. Reached through
    // the trait: a downcast compares TypeIds and cannot cross a shared-library
    // boundary, where the engine's type is compiled a second time.
    let gpu_engine = engine.as_gpu();
    let burn_active = gpu_engine.is_some();
    // wgpu-backed Burn engine: its device can import the output AHB, so the
    // display pack runs on the GPU straight into the buffer the presenter
    // reads (no readback, no CPU blit).
    #[cfg(feature = "burn-wgpu")]
    let burn_wgpu_engine = gpu_engine.filter(|engine| engine.gpu_handles().is_some());
    // AHB-native capability, reached through the trait like Burn's GPU hooks:
    // a concrete-type downcast cannot cross the shared-library boundary the
    // engines are loaded through.
    let ahb_native = engine.as_ahb().is_some_and(|ahb| ahb.output_handoff());
    let uses_ahb = worker_uses_ahb(mnn.is_some(), burn_active, ahb_native);
    let input_ahb_off = input_ahb_disabled(
        crate::runtime_config::INPUT_AHB.enabled(),
        crate::runtime_config::INPUT_AHB_OFF.enabled(),
    );
    // Burn can read the camera AHB through a CPU mapping, so capture may skip
    // its de-stride copy. Cleared again below if a lock ever fails.
    crate::ahb_input::set_raw_ahb_input(burn_active && !input_ahb_off);
    // Proximity-gated gyro/IMU stabilization for the warp block. Opt-in: it
    // builds a full-resolution `[1, H, W, 2]` grid per frame, which is only
    // worth paying for when the warp block is actually in the chain.
    let eis_enabled = crate::runtime_config::EIS.enabled();
    // HAL 3A reference comparison log: latch once like the other runtime
    // switches. The grab side gates on the same flag when the camera session
    // starts; a comparison line appears only when both are on.
    let hal3a_ref_log = crate::runtime_config::HAL_3A_REF.enabled();
    // HAL fallback controller: when this worker's engine runs with its own
    // stats path off (engine B of the ping-pong pair — see
    // `HAL_FALLBACK_WORKER`), the shared controller is fed from the camera
    // HAL's 3A metadata instead — see the feed site in the loop below.
    // Latched once like the other runtime switches; the capture side
    // installs the grab callback on this flag or the comparison flag when
    // the camera session starts.
    let hal_controller = crate::runtime_config::HAL_CONTROLLER.enabled();
    let sensor = if eis_enabled {
        SensorSource::open()
    } else {
        None
    };
    // Active input configuration for this worker, logged once up front: every
    // frame in the loop below is gated on these flags.
    log::info!(
        "worker {worker}: config input_ahb={} ahb_native={} mnn={}",
        !input_ahb_off || ahb_native,
        ahb_native,
        mnn.is_some()
    );
    if hal_controller && worker == HAL_FALLBACK_WORKER {
        log::info!(
            "worker {worker}: HAL fallback controller active (this engine's stats path \
             is off; the shared controller is fed from the camera HAL's 3A metadata)"
        );
    }
    // Latched from the first camera frame: RAW16 camera AHBs cannot back the
    // packed-int32 MNN input, so the MNN worker must not offer one. Direct
    // Vulkan has its own RAW16 shader and keeps the AHB.
    // Capture diagnostics: both the empty and the error arm of the capture
    // match swallow their outcome, so a frame source that dies would
    // otherwise leave no trace in the log at all.

    let mut state = WorkerState {
        geometry: None,
        output_extent: None,
        retired_slots: Vec::new(),
        prepared: None,
        ahb_ring: Vec::new(),
        input_ahb_slot: None,
        ahb_wanted_last: false,
        prepared_output: None,
        ahb_skip_reason: None,
        mnn_input_ahb_ok: true,
        frames_captured: 0,
        empty_polls: 0,
        capture_errors: 0,
        camera_lock_warned: false,
        ahb_no_copy_warned: false,
        stabilizer: WarpStabilizer::new(),
        reading: SensorReading::default(),
        #[cfg(feature = "burn-wgpu")]
        gpu_ahb: None,
        #[cfg(feature = "burn-wgpu")]
        gpu_ahb_disabled: crate::runtime_config::BURN_GPU_AHB_OFF.enabled(),
        #[cfg(feature = "burn-wgpu")]
        gpu_input: None,
        #[cfg(feature = "burn-wgpu")]
        gpu_input_disabled: crate::runtime_config::BURN_GPU_INPUT_OFF.enabled(),
        #[cfg(feature = "burn-wgpu")]
        gpu_input_warned: false,
    };
    while !stop.load(Ordering::Acquire) {
        // Freeze mode keeps one captured frame on screen: stop consuming camera
        // frames so nothing can replace it while it is inspected.
        if crate::debug_capture::frozen() {
            thread::sleep(Duration::from_millis(100));
            continue;
        }
        // Backpressure: do not pull a new camera frame while the pipeline
        // already has its cap in flight or the presenter queue is non-empty.
        // This keeps the AImageReader from exhausting its MAX_IMAGES buffers,
        // which wedges the RAW stream.
        let queued_len = queued.load(Ordering::Acquire);
        if in_flight.load(Ordering::Acquire) >= in_flight_cap || queued_len > 0 {
            throttled_skips += 1;
            if throttled_skips == 1 || throttled_skips.is_multiple_of(100) {
                log::warn!(
                    "worker {worker}: capture throttled (in_flight={}, queued={}, cap={in_flight_cap}, skips={throttled_skips})",
                    in_flight.load(Ordering::Relaxed),
                    queued_len
                );
            }
            thread::sleep(Duration::from_millis(2));
            continue;
        }
        // The AHB output only pays off when the presenter hands the buffer to
        // the compositor (Path B). A CPU blit reads the AHB through its CPU
        // mapping, which does not observe the GPU's writes, so a frame staged
        // into an AHB would present black. Direct Vulkan writes its own AHB
        // and is unaffected.
        // The surface path stages through the AHB too: the engine writes the
        // packed frame into its CPU window and the presenter's own device
        // imports it. Keeping the slot allocated when the presenter is wedged
        // also keeps the AHB present path alive.
        let ahb_wanted = ahb_output::output_ahb_enabled()
            && uses_ahb
            && (mnn.is_none() || ahb_present.load(Ordering::Acquire));
        if ahb_wanted != state.ahb_wanted_last {
            // A state.prepared frame captured the previous binding mode; reusing it
            // would pair an AHB-bound run with a host-bound prepare (or the
            // reverse) and could leave the slot busy forever.
            state.prepared = None;
            state.prepared_output = None;
            state.ahb_wanted_last = ahb_wanted;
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
        let declared_output = state
            .geometry
            .and_then(|input| engine.as_ahb().and_then(|ahb| ahb.output_extent(input)));
        // DirectVulkan binds its output AHB per frame, so it can rotate a
        // small ring; MNN/Burn sessions import one buffer once and keep it.
        let ring_len = if ahb_native && mnn.is_none() && !burn_active {
            DV_OUTPUT_RING
        } else {
            1
        };
        refresh_output_slot(&mut state, ahb_wanted, declared_output, ring_len);

        // Pre-prepare the next frame's output buffer binding while the camera
        // fills this frame's buffer. The output slot lives for the session
        // (recreated only on an extent change), so its binding is reusable
        // metadata: no allocation, no lease, no window. Capturing it here,
        // once per slot lifetime, keeps the inference critical path free of
        // the per-frame binding re-derivation. Because it holds no lease it
        // can never keep the presenter from a slot it is still reading.
        // Only the single-slot engines cache the binding: with a ring the
        // binding depends on which slot this frame leases, so it is derived
        // per frame instead (cheap metadata, no allocation).
        if state.ahb_ring.len() == 1 && output_binding_precapture_needed(&state.prepared_output) {
            if let Some(slot) = state.ahb_ring.first() {
                #[cfg(feature = "mnn")]
                let prep_t0 = Instant::now();
                state.prepared_output = Some(slot.buffers().0);
                #[cfg(feature = "mnn")]
                {
                    let prep_ns = prep_t0.elapsed().as_nanos() as u64;
                    measure_point(worker, state.frames_captured, "prep_output_end", prep_ns);
                }
            }
        }

        // MNN caches the imported AHB for a tensor/state.geometry, so the input slot
        // must stay stable until the state.geometry changes. A new slot invalidates
        // the state.prepared session; the binding is reinstalled before its resize.
        // The output slot follows the presented extent and obeys the same rule:
        // `refresh_output_slot` above clears `state.prepared` whenever it swaps in
        // a slot of a different size.
        //
        // The camera AHB import is opt-in for MNN because its acquire fence is
        // not waited and MNN skips the host upload when the input tensor is
        // AHB-backed (9e9f67ba), inferring on zeros. AHB-native engines
        // (DirectVulkan) have no such concern: they bind the camera AHB
        // directly and never use the pooled BLOB slot, so creating it would
        // only reserve a large unused AHB.
        //
        // The pooled input slot is gated on the GLOBAL AHB switch only, NOT on
        // the camera-format latch `state.mnn_input_ahb_ok`: the slot is a
        // BLOB-format AHB (0x21) that MNN's importer accepts, and the worker
        // stages identical frame bytes into it synchronously before each run
        // (no acquire-fence concern — unlike the camera's AHB). The latch only
        // disqualifies binding the camera's own RAW16 AHB (it gates
        // `camera_ahb` below). Gating slot creation on the latch too would
        // never create a slot for RAW16 cameras: `state.geometry` is only
        // known after the first capture, and the latch flips in that same
        // first frame — leaving MNN on the per-frame copyFromHostTensor upload.
        let input_slot_ok = !input_ahb_off && !ahb_native;
        if uses_ahb && input_slot_ok {
            if let Some((w, h)) = state.geometry {
                let stale = state
                    .input_ahb_slot
                    .as_ref()
                    .is_none_or(|slot| !slot.matches(w, h));
                if stale {
                    match AhbInputSlot::new(w, h, 0) {
                        Ok(slot) => {
                            state.input_ahb_slot = Some(slot);
                            state.prepared = None;
                        }
                        Err(e) => {
                            state.input_ahb_slot = None;
                            log::warn!("AHB input slot unavailable: {e}; using host staging");
                        }
                    }
                }
            }
        }

        // Prep the next frame while the camera is still filling its buffer.
        // The controller already holds the values this frame will consume, so
        // no sensor pixels are needed for the tensor uploads or session resize.
        if state.prepared.is_none() {
            #[cfg(feature = "mnn")]
            if let (Some(mnn), Some((w, h))) = (mnn, state.geometry) {
                let mut prepare_params = config.params(w, h, &[], 0);
                if let Some(slot) = state.input_ahb_slot.as_ref().filter(|s| s.matches(w, h)) {
                    let (binding, buf) = slot.buffers();
                    prepare_params.input_buffer = Some(buf);
                    prepare_params.input_ahb = Some(binding);
                }
                if let Some(slot) = state.ahb_ring.first() {
                    let (binding, buf) = slot.buffers();
                    prepare_params.output_buffer = Some(buf);
                    prepare_params.output_ahb = Some(binding);
                }
                let prep_t0 = Instant::now();
                state.prepared = mnn.prepare(&prepare_params).ok();
                // Prefill (metadata tensor upload) runs here, before capture,
                // overlapping the camera filling this frame's buffer.
                let prep_ns = prep_t0.elapsed().as_nanos() as u64;
                measure_point(worker, state.frames_captured, "prep_end", prep_ns);
                // engine-internal timing also lives in PreparedMeta.
            }
        }
        if stop.load(Ordering::Acquire) {
            break;
        }

        let capture_t0 = Instant::now();
        let frame = match capture_one(worker, &mut state, &camera, &config, &stop) {
            CaptureOutcome::Frame(frame) => frame,
            CaptureOutcome::Retry => continue,
            CaptureOutcome::Stop => break,
        };
        // HAL/vendor 3A reference vs this worker's controller
        // (marker-gated): first frame, then every 100th. The HAL side is the
        // latest capture result the framework reported; silently skipping it
        // when absent keeps the line self-explanatory instead of half-empty.
        if hal3a_ref_log && comparison_due(state.frames_captured, HAL3A_LOG_EVERY) {
            if let Some(hal) = latest_hal3a_ref() {
                log::info!(
                    "worker {worker}: {}",
                    format_comparison(&hal, &controller_snapshot(&*engine))
                );
            }
        }
        // HAL fallback controller (marker-gated): this worker's engine runs
        // with its own stats path off (engine B of the ping-pong pair — see
        // `HAL_FALLBACK_WORKER`), so the feed adds the camera HAL's 3A
        // decisions as a SECOND source on the shared controller, alongside
        // engine A's (worker 0's) stats feed, which keeps running unchanged:
        // the controller's state is a blend, not a replacement. Dynamics to
        // keep in mind when reading device runs: AWB is two EMAs toward
        // different targets at the same alpha (0.15) — a ~50/50 blend; the
        // CCM is worse than a blend — the HAL write overwrites
        // `smoothed_ccm` outright, but engine A's next stats frame pulls it
        // 85% back toward the CCT-derived model, so the vendor CCM survives
        // only as the EMA's starting point. A flag-on run is therefore NOT a
        // pure HAL-3A run. The HAL capture result lags the frame by 1-2
        // frames (noted in `camera/hal3a.rs`): the fallback is stale by
        // design, acceptable for tracking the HAL's converged 3A. Malformed
        // values (non-finite or non-positive) are sanitized into absence by
        // `hal_controller_input`; an absent or fully-malformed reference
        // feeds nothing.
        if hal_controller && worker == HAL_FALLBACK_WORKER {
            if let Some(hal) = latest_hal3a_ref() {
                let input = hal_controller_input(&hal);
                if !input.is_empty() {
                    let mut controller = engine
                        .controller()
                        .lock()
                        .unwrap_or_else(|poisoned| poisoned.into_inner());
                    controller.update_from_hardware(
                        input.awb_gains.as_ref(),
                        input.ccm.as_ref(),
                        None,
                    );
                }
            }
        }
        // Count this frame as in-flight only after a successful capture. The
        // permit drops on every subsequent path (including continue/break) so the
        // counter never leaks.
        in_flight.fetch_add(1, Ordering::AcqRel);
        let _inflight = InFlightPermit {
            counter: &in_flight,
        };
        // The three worker phases must be exclusive or the log's "frame took"
        // sums the same milliseconds two or three times: capture used to
        // include staging and inference, staging included inference.
        let capture_ns = capture_t0.elapsed().as_nanos() as u64;

        // RAW16 camera buffers are padded and the MNN Vulkan backend rejects
        // them as the packed-int32 input; a rejected rebind leaves the session
        // input unusable, so the camera's own AHB must not be bound to MNN — it
        // stays on the host-upload path for the camera handle. Direct Vulkan
        // reads RAW16 AHBs with its own strided shader and is exempt.
        //
        // The worker's pooled BLOB input slot (format 0x21, which
        // mnn_input_ahb_supported accepts) is deliberately *not* invalidated
        // here. It is staged into before every MNN run and bound as
        // params.input_ahb, so the MNN input tensor stays AHB-backed and no
        // per-frame copyFromHostTensor is paid. Only mnn_input_ahb_ok is
        // latched false, which keeps camera_ahb None below and prevents binding
        // the camera RAW16 AHB directly.
        if mnn.is_some() && state.mnn_input_ahb_ok {
            if let Some(ahb) = frame.ahb.as_ref() {
                if !mnn_input_ahb_supported(ahb_format(ahb.ptr())) {
                    state.mnn_input_ahb_ok = false;
                    log::warn!(
                        "camera AHB is RAW16; camera AHB not bound to MNN — \
                         staging into the pooled BLOB input slot instead \
                         (direct Vulkan keeps its AHB path)"
                    );
                }
            }
        }
        // Re-evaluated: this frame's AHB may have latched `state.mnn_input_ahb_ok`
        // above. An AHB-native engine stays exempt from the MNN-oriented
        // opt-out: the camera AHB is the only input `DirectVulkanEngine::process`
        // accepts.
        let input_ahb_ok =
            (!input_ahb_off || ahb_native) && (mnn.is_none() || state.mnn_input_ahb_ok);

        if ahb_native && mnn.is_none() && state.ahb_ring.is_empty() {
            // Only the output AHB slot is a hard prerequisite: the input is the
            // camera AHB, which the engine imports itself. No lease is held
            // here, so nothing can be released.
            log::debug!("direct Vulkan waiting for the output AHB slot; dropping warmup frame");
            continue;
        }

        // Assigned under the camera lock above, so sequence order == capture
        // order even though the two workers finish in either order. Every
        // assigned sequence must reach the presenter: skipping one would stall
        // `PipelineRunner::poll()` forever at that missing sequence.
        let s = seq.fetch_add(1, Ordering::SeqCst);
        // `raw_stats` is O(1) on the empty `data` of an AHB skip-CPU frame and
        // returns the same no-data result the zero-filled placeholder used to
        // produce after a full scan of its ~10 MB of zeros.
        let raw = raw_stats(&frame.data);
        if raw_dump_requested() {
            dump_raw_frame(&frame);
        }

        let stage_t0 = Instant::now();
        // Direct Vulkan reads the camera AHB as a sampled VkImage (or its
        // dma-buf fd) and owns stride handling itself, so it binds the camera
        // AHB whenever one is attached regardless of the dma-buf capability.
        // MNN and Burn keep the existing policy: an AHB input that is not
        // allowed falls back to the host / pooled staging path.
        let camera_ahb = if !input_ahb_ok {
            None
        } else {
            frame.ahb.as_ref().map(|ahb| ahb.ptr())
        };
        // An AHB skip-CPU frame this worker can neither bind (no AHB input
        // path) nor stage (no host copy) has no pixels at all. Fail the frame
        // instead of feeding the engine zeros or a stale input slot; the
        // production Burn path always binds the AHB above, so this only fires
        // on debug configurations (e.g. RAW_AHB_SKIP_CPU with a host-upload
        // engine). The raw-grayscale debug view renders its own frame and is
        // exempt.
        if frame.ahb.is_some()
            && frame.data.is_empty()
            && camera_ahb.is_none()
            && !show_raw.load(Ordering::Relaxed)
        {
            if !state.ahb_no_copy_warned {
                state.ahb_no_copy_warned = true;
                log::warn!(
                    "worker {worker}: AHB frame has no host copy and no AHB input path; \
                     failing frames until the capture configuration changes"
                );
            }
            let done = Done {
                seq: s,
                worker,
                raw,
                t_capture_ns: capture_ns,
                t_stage_ns: 0,
                t_mnn_prepare_ns: 0,
                t_mnn_inference_ns: 0,
                t_mnn_output_ns: 0,
                error: Some(
                    "camera AHB frame carries no host copy and this worker cannot bind it".into(),
                ),
                data: FrameBytes::default(),
                presented: false,
                ahb: None,
                width: frame.width,
                height: frame.height,
                kind: FrameKind::Bgra,
            };
            queued.fetch_add(1, Ordering::AcqRel);
            if tx.send(done).is_err() {
                queued.fetch_sub(1, Ordering::AcqRel);
                break;
            }
            if stop.load(Ordering::Acquire) {
                break;
            }
            continue;
        }
        // The `u16` samples are already little-endian bytes in memory; expose
        // them without a second widening pass. A camera AHB is bound directly
        // to MNN, so this slice is only the fallback upload source.
        let host_bytes = frame.data_bytes();
        let (staged, pooled_ahb_staged) = if camera_ahb.is_some() {
            (host_bytes, false)
        } else if uses_ahb {
            match state
                .input_ahb_slot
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
        let mut engine_prepare_ns = 0u64;
        let mut engine_post_ns = 0u64;
        let mut stage_ns = 0u64;
        // Holds the camera AHB CPU mapping for exactly one inference. Dropping
        // it unlocks the buffer on every exit path.
        let mut input_lock: Option<CameraAhbLock> = None;
        #[cfg(feature = "burn-wgpu")]
        let mut gpu_ahb_written = false;
        // The Burn engine rendered the display frame straight into the output
        // AHB image on its own GPU (no CPU window). The AHB holds native RGBA
        // and was left in COLOR_ATTACHMENT_OPTIMAL.
        #[cfg(feature = "burn-wgpu")]
        let mut gpu_rgba_written = false;
        // The worker presented the frame through the window surface.
        #[cfg(feature = "burn-wgpu")]
        let mut surface_presented = false;
        #[cfg(not(feature = "burn-wgpu"))]
        let surface_presented = false;
        // The surface presenter took this frame's AHB (filled through the AHB
        // CPU window); the slot stays busy until the presenter releases it.
        #[cfg(feature = "burn-wgpu")]
        let mut surface_handoff = false;
        // The Burn engine wrote this frame into the caller's AHB (GPU pack, or
        // the CPU window fallback), so the presenter must consume the handle -
        // the same signal MNN raises through `external_data`.
        #[cfg(feature = "burn")]
        let mut burn_ahb_written = false;
        // Whether this frame marked the output AHB slot busy.
        let mut ahb_bound = false;
        // Which ring slot this frame leased (`ahb_lease` was taken from it).
        let mut leased_slot: Option<usize> = None;
        // The output slot lease this frame holds. Dropping it releases the
        // slot (only while it is still the owner), so every early exit path is
        // covered; a presentable AHB travels with it in `Done.ahb`.
        //
        // Lease / display-release invariant (P2h output-side overlap): the
        // slot stays leased until the presenter consumes it — the lease
        // travels in `Done.ahb` and is cleared only by the compositor's
        // buffer-release callback, which the worker drains in
        // `AhbOutputSlot::wait_free` before reusing the slot. `finish()`
        // (the deferred 3A/histogram/zone readback) runs after the handoff,
        // never between inference and display, and completes synchronously
        // before the next iteration. The slot is therefore never recycled
        // until both the display release and the readback have finished.
        let mut ahb_lease: Option<AhbLease> = None;
        // The AHB CPU window (CPU-written frame), closed explicitly before the
        // handoff and unlocked by `Drop` on every early exit path.
        let mut cpu_window = CpuWindowGuard::new(crate::ahb_output::MAP_OWNER_WORKER);
        let (data, width, height, kind, error) = if show_raw.load(Ordering::Relaxed) {
            state.prepared = None;
            (
                FrameBytes::from_mmap(raw_to_grayscale_bgra(&frame)),
                frame.width,
                frame.height,
                FrameKind::Bgra,
                None,
            )
        } else {
            let mut params = config.params(frame.width, frame.height, staged, frame.timestamp_ns);
            if let Some(sensor) = sensor.as_ref() {
                sensor.poll(&mut state.reading);
                let accel = state.reading.accel.last().map(|&(_, a)| a);
                state.reading.accel.clear();
                for gyro in state.reading.gyro.drain(..) {
                    state.stabilizer.push_imu(gyro, accel);
                }
                state
                    .stabilizer
                    .update_proximity(state.reading.proximity.take());
                // Focal length ≈ frame width (≈ 1 rad horizontal FOV); a
                // calibrated value would only scale the pixel shift.
                let focal = frame.width as f32;
                if let Some(grid) = state.stabilizer.update(
                    frame.timestamp_ns as i64,
                    focal,
                    frame.width,
                    frame.height,
                ) {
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
                    if !state.gpu_input_disabled {
                        if let Some(gpu) = burn_wgpu_engine {
                            if let Some(handles) = gpu.gpu_handles() {
                                // SAFETY: the handles point into the wgpu runtime
                                // the engine keeps alive for its lifetime.
                                let device = unsafe { &*(handles.device as *const wgpu::Device) };
                                let queue = unsafe { &*(handles.queue as *const wgpu::Queue) };
                                let mut desc: ndk_sys::AHardwareBuffer_Desc =
                                    unsafe { std::mem::zeroed() };
                                unsafe { ndk_sys::AHardwareBuffer_describe(ahb, &mut desc) };
                                // `desc.stride` is in pixels for RAW16.
                                let row_stride = desc.stride.max(frame.width) as usize * 2;
                                let size = row_stride.saturating_mul(frame.height as usize);
                                if size > 0 {
                                    match unsafe {
                                        crate::wgpu_ahb::import_ahb_buffer(device, ahb, size as u64)
                                    } {
                                        Ok(buffer) => {
                                            match gpu.begin_gpu_input(frame.width, frame.height) {
                                                Some(dst) => {
                                                    let (dst_offset, dst_size) =
                                                        (dst.offset, dst.size);
                                                    // LITE's gpu_split head stages the packed INT32
                                                    // input verbatim ([1,1,H,W/2] = width*height*2
                                                    // bytes); MED/HEAVY/FUSED de-interleave into
                                                    // two planes ([1,2,H,W/2] = width*height*4
                                                    // bytes). cam-burn sizes the buffer per head,
                                                    // so its size tells us which fill to run.
                                                    // TODO(engine-seams): size is a proxy for the
                                                    // head kind — the fill checks enforce the exact
                                                    // layout (anw/src/wgpu_input.rs), so a mismatch
                                                    // fails loudly, but a future head that is
                                                    // exactly width*height*2 bytes without being
                                                    // verbatim-packed32 would still be misdetected.
                                                    // The robust fix is an explicit kind tag riding
                                                    // the buffer across the dlopen boundary
                                                    // (begin_gpu_input knows the kind; WgpuTensorBuffer
                                                    // would need a layout field on both sides).
                                                    let verbatim = dst_size
                                                        == (frame.width as u64)
                                                            * (frame.height as u64)
                                                            * 2;
                                                    // SAFETY: cam-burn handed
                                                    // over one boxed buffer
                                                    // clone; reclaim it once.
                                                    let dst = unsafe {
                                                        *Box::from_raw(
                                                            dst.buffer as *mut wgpu::Buffer,
                                                        )
                                                    };
                                                    let pass =
                                                        state.gpu_input.get_or_insert_with(|| {
                                                            if verbatim {
                                                                crate::wgpu_input::GpuInputFill::Verbatim(
                                                                    crate::wgpu_input::VerbatimPipeline::new(
                                                                        device,
                                                                    ),
                                                                )
                                                            } else {
                                                                crate::wgpu_input::GpuInputFill::Deinterleave(
                                                                    crate::wgpu_input::DeinterleavePipeline::new(
                                                                        device,
                                                                    ),
                                                                )
                                                            }
                                                        });
                                                    match pass.fill(
                                                        device,
                                                        queue,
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
                                                            gpu.cancel_gpu_input();
                                                            if !state.gpu_input_warned {
                                                                state.gpu_input_warned = true;
                                                                log::warn!(
                                                                    "AHB GPU input pass failed: {e}; using the CPU mapping"
                                                                );
                                                            }
                                                        }
                                                    }
                                                }
                                                None => {
                                                    if !state.gpu_input_warned {
                                                        state.gpu_input_warned = true;
                                                        log::warn!(
                                                            "AHB GPU input tensor unavailable; using the CPU mapping"
                                                        );
                                                    }
                                                }
                                            }
                                        }
                                        Err(e) => {
                                            state.gpu_input_disabled = true;
                                            if !state.gpu_input_warned {
                                                state.gpu_input_warned = true;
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
                                if !state.camera_lock_warned {
                                    state.camera_lock_warned = true;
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
                    // pointer changes. The capacity rides on the frame
                    // itself: a skip-CPU frame has no host mapping to derive
                    // it from.
                    let capacity = frame.ahb_capacity_bytes;
                    params.input_ahb = Some(cam_types::AhbBinding::new(
                        ahb as *mut std::ffi::c_void,
                        capacity,
                        cam_types::AhbFenceTokens::new(-1, -1, 0),
                    ));
                }
            } else if pooled_ahb_staged {
                if let Some(slot) = state
                    .input_ahb_slot
                    .as_ref()
                    .filter(|slot| slot.matches(frame.width, frame.height))
                {
                    let (binding, buf) = slot.buffers();
                    params.input_buffer = Some(buf);
                    params.input_ahb = Some(binding);
                }
            }
            #[cfg(feature = "burn-wgpu")]
            let mut gpu_ahb_used = false;
            #[cfg(not(feature = "burn-wgpu"))]
            let gpu_ahb_used = false;
            // The engine rendered this frame into the output AHB image itself
            // (no CPU window, no output_buffer).
            #[cfg(feature = "burn-wgpu")]
            let mut gpu_image_used = false;
            #[cfg(not(feature = "burn-wgpu"))]
            let gpu_image_used = false;
            // The surface presenter is taking this frame: the AHB is filled
            // through its CPU window and imported by the presenter's own
            // device, never by the inference device. The surface shader reads
            // packed BGRA, so the float debug output stays on the AHB path.
            #[cfg(feature = "burn-wgpu")]
            let surface_frame = burn_wgpu_engine.is_some()
                && crate::wgpu_present::ready()
                && !config.float_output();
            // A surface presenter job may be wedged below wgpu holding this
            // slot: when one is outstanding, never block the worker behind it
            // (a busy slot means this frame goes through the CPU present
            // path). With no job outstanding the slot cannot belong to the
            // surface, so the normal AHB backpressure wait is kept exactly as
            // before.
            #[cfg(feature = "burn-wgpu")]
            let presenter_in_flight = crate::wgpu_present::in_flight();
            #[cfg(not(feature = "burn-wgpu"))]
            let presenter_in_flight = false;
            // Sub-brackets of the input-stage window: everything before the
            // slot pick is parameter build + input binding, the pick is the
            // presenter lease wait, and the window calls below are AHB
            // lock/import. They are logged together by `log_stage`.
            let params_ns = stage_t0.elapsed().as_nanos() as u64;
            let wait_t0 = Instant::now();
            let mut begin_gpu_window_ns = 0u64;
            // Prefer a free slot (round-robin, so the ring is used evenly);
            // only block when every slot is leased and the presenter is not
            // wedged. A blocked wait is the usual presenter backpressure; it
            // may also be aborted by `stop` or by the wedged-presenter
            // deadline. Only a slot that is actually free afterwards may be
            // leased again - reporting ready after a cancelled wait is what
            // made `mark_busy` panic ("output AHB slot leased twice") on
            // shutdown while the presenter still held it.
            let busy: Vec<bool> = state.ahb_ring.iter().map(AhbOutputSlot::is_busy).collect();
            let rotation = (s as usize) % busy.len().max(1);
            let mut slot_idx = pick_free_slot(&busy, rotation);
            if slot_idx.is_none()
                && !presenter_in_flight
                && !busy.is_empty()
                && state.ahb_ring[rotation].wait_ready(&stop, true)
            {
                slot_idx = Some(rotation);
            }
            let slot_idx = slot_idx.filter(|&index| state.ahb_ring[index].wait_ready(&stop, false));
            let wait_ready_ns = wait_t0.elapsed().as_nanos() as u64;
            let slot_ready = slot_idx.is_some();
            if !slot_ready && ahb_wanted {
                // No GPU window for this frame. Name the reason once per
                // episode: the first frame after a pipeline (re)start is
                // expected (the slot extent is only known from a finished
                // frame), a busy slot or a later repeat is not.
                let reason = if state.ahb_ring.is_empty() {
                    "no output AHB yet (first frame after pipeline start or extent change)"
                } else {
                    "output AHB still leased by the presenter"
                };
                if state.ahb_skip_reason != Some(reason) {
                    state.ahb_skip_reason = Some(reason);
                    log::info!("worker {worker}: {reason}; this frame uses the host decode");
                }
            }
            if let Some(index) = slot_idx {
                let slot = &state.ahb_ring[index];
                // Marking busy here prevents the GPU from overwriting pixels
                // the presenter may still be reading. The lease is the only
                // handle that may clear it again.
                ahb_lease = Some(slot.mark_busy());
                ahb_bound = true;
                leased_slot = Some(index);
                #[cfg(feature = "burn-wgpu")]
                if let Some(gpu) = burn_wgpu_engine {
                    if let Some(handles) = gpu.gpu_handles() {
                        // SAFETY: the handles point into the wgpu runtime the
                        // engine keeps alive for its lifetime.
                        let device = unsafe { &*(handles.device as *const wgpu::Device) };
                        // Image slots are written by the engine itself (the
                        // AHB is imported as a `VkImage` inside libcam_burn,
                        // where wgpu is one crate instance). Data-buffer slots
                        // keep the storage-buffer pack below.
                        if slot.is_image() {
                            // The display AHB is allocated as an R8G8B8A8
                            // image: the engine renders the display tensor
                            // into it as a VkImage on the inference device
                            // (cam-burn's AHB image output). No CPU window and
                            // no output_buffer: the engine owns the write and
                            // reports it through the external buffer.
                            if !state.gpu_ahb_disabled && burn_active && !config.float_output() {
                                let window_t0 = Instant::now();
                                let window =
                                    slot.begin_gpu_window(crate::ahb_output::MAP_OWNER_WORKER);
                                begin_gpu_window_ns += window_t0.elapsed().as_nanos() as u64;
                                match window {
                                    Ok(()) => {
                                        let (binding, _) = slot.buffers();
                                        params.output_ahb = Some(binding);
                                        params.output_buffer = None;
                                        gpu_image_used = true;
                                        static LOGGED: std::sync::OnceLock<()> =
                                            std::sync::OnceLock::new();
                                        if LOGGED.set(()).is_ok() {
                                            log::info!(
                                                "worker {worker}: Burn output AHB image render on"
                                            );
                                        }
                                    }
                                    Err(e) => {
                                        log::warn!(
                                            "AHB output GPU window failed: {e}; using the CPU output window"
                                        );
                                        state.prepared = None;
                                    }
                                }
                            }
                        } else if !state.gpu_ahb_disabled && !surface_frame {
                            {
                                let (binding, _) = slot.buffers();
                                let key = binding.ptr as usize;
                                if state
                                    .gpu_ahb
                                    .as_ref()
                                    .is_none_or(|target| target.ahb != key)
                                {
                                    match unsafe {
                                        crate::wgpu_ahb::import_ahb_buffer(
                                            device,
                                            binding.ptr as *mut ndk_sys::AHardwareBuffer,
                                            binding.len as u64,
                                        )
                                    } {
                                        Ok(buffer) => {
                                            state.gpu_ahb = Some(GpuAhbTarget {
                                                ahb: key,
                                                buffer,
                                                pack: crate::wgpu_pack::PackPipeline::new(device),
                                            });
                                            log::info!(
                                                "worker {worker}: Burn output AHB GPU pack on"
                                            );
                                        }
                                        Err(e) => {
                                            state.gpu_ahb_disabled = true;
                                            state.gpu_ahb = None;
                                            log::warn!(
                                                "AHB GPU import unavailable: {e}; using the CPU output window"
                                            );
                                        }
                                    }
                                }
                                if state.gpu_ahb.is_some() {
                                    let window_t0 = Instant::now();
                                    let window =
                                        slot.begin_gpu_window(crate::ahb_output::MAP_OWNER_WORKER);
                                    begin_gpu_window_ns += window_t0.elapsed().as_nanos() as u64;
                                    match window {
                                        Ok(()) => {
                                            let (binding, _) = slot.buffers();
                                            params.output_ahb = Some(binding);
                                            gpu_ahb_used = true;
                                        }
                                        Err(e) => {
                                            log::warn!(
                                                "AHB output GPU window failed: {e}; using host copy"
                                            );
                                            state.prepared = None;
                                        }
                                    }
                                }
                            }
                        }
                    }
                }
                if !gpu_ahb_used && !gpu_image_used && (mnn.is_some() || burn_active) {
                    match slot.begin_worker_window(crate::ahb_output::MAP_OWNER_WORKER) {
                        Ok(()) => {
                            cpu_window.view = Some(slot.view());
                            let (binding, buf) = slot.buffers();
                            // Reuse the binding pre-prepared for this slot
                            // lifetime instead of re-deriving it per frame.
                            let binding = state.prepared_output.unwrap_or(binding);
                            params.output_buffer = Some(buf);
                            params.output_ahb = Some(binding);
                        }
                        Err(e) => {
                            log::warn!("AHB output CPU window failed: {e}; using host copy");
                            release_lease(&mut ahb_lease);
                            state.prepared = None;
                        }
                    }
                } else if !gpu_ahb_used && !gpu_image_used && !burn_active && mnn.is_none() {
                    let window_t0 = Instant::now();
                    let window = slot.begin_gpu_window(crate::ahb_output::MAP_OWNER_WORKER);
                    begin_gpu_window_ns += window_t0.elapsed().as_nanos() as u64;
                    match window {
                        Ok(()) => {
                            // With a ring the pre-prepared binding belongs to
                            // slot 0 only, so derive it from the leased slot.
                            let binding = if state.ahb_ring.len() == 1 {
                                state.prepared_output.unwrap_or_else(|| slot.buffers().0)
                            } else {
                                slot.buffers().0
                            };
                            params.output_ahb = Some(binding);
                        }
                        Err(e) => {
                            log::warn!("AHB output GPU window failed: {e}; using host copy");
                            release_lease(&mut ahb_lease);
                        }
                    }
                }
            }
            if gpu_image_used {
                // The zero-copy path is back: a later fallback is a new
                // episode and gets its own reason line.
                state.ahb_skip_reason = None;
            }
            if ahb_native && mnn.is_none() {
                let total_ns = stage_t0.elapsed().as_nanos() as u64;
                log_stage(
                    worker,
                    s,
                    StageTimings {
                        total_ns,
                        params_ns,
                        wait_ready_ns,
                        begin_gpu_window_ns,
                    },
                );
                stage_ns = total_ns;
                match engine.process(&params) {
                    Ok(out) => {
                        let kind = if config.float_output() {
                            FrameKind::PlanarRgbF32
                        } else {
                            FrameKind::Bgra
                        };
                        latch_output(
                            &mut state,
                            worker,
                            Some((out.width, out.height)),
                            (frame.width, frame.height),
                        );
                        let done = Done {
                            seq: s,
                            worker,
                            raw,
                            t_capture_ns: capture_ns,
                            t_stage_ns: stage_ns,
                            t_mnn_prepare_ns: out.prep_duration_ns,
                            t_mnn_inference_ns: out.inference_duration_ns,
                            t_mnn_output_ns: out.post_duration_ns,
                            error: None,
                            data: out.data,
                            presented: false,
                            ahb: ahb_lease.take().map(|lease| AhbFrame {
                                view: state
                                    .ahb_ring
                                    .get(leased_slot.expect("an output lease implies a slot"))
                                    .expect("an output lease implies a live ring slot")
                                    .view(),
                                lease,
                            }),
                            width: out.width,
                            height: out.height,
                            kind,
                        };
                        queued.fetch_add(1, Ordering::AcqRel);
                        let ok = tx.send(done).is_ok();
                        if !ok {
                            queued.fetch_sub(1, Ordering::AcqRel);
                            // The failed send dropped `done`, which dropped
                            // the frame's lease and released the slot.
                        }
                        if !ok || stop.load(Ordering::Acquire) {
                            break;
                        }
                        continue;
                    }
                    Err(e) => {
                        release_lease(&mut ahb_lease);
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
                            data: FrameBytes::default(),
                            presented: false,
                            ahb: None,
                            width: frame.width,
                            height: frame.height,
                            kind: FrameKind::Bgra,
                        };
                        queued.fetch_add(1, Ordering::AcqRel);
                        let ok = tx.send(done).is_ok();
                        if !ok {
                            queued.fetch_sub(1, Ordering::AcqRel);
                        }
                        if !ok || stop.load(Ordering::Acquire) {
                            break;
                        }
                        continue;
                    }
                }
            }

            let total_ns = stage_t0.elapsed().as_nanos() as u64;
            log_stage(
                worker,
                s,
                StageTimings {
                    total_ns,
                    params_ns,
                    wait_ready_ns,
                    begin_gpu_window_ns,
                },
            );
            stage_ns = total_ns;
            let expected = PrepareParams::from(&params);
            #[cfg(feature = "mnn")]
            let staged_result = match (mnn, state.prepared.take()) {
                (Some(mnn), Some(prep)) if prep.prepare_params() == expected => {
                    Some(mnn.run_prepared(prep, &params))
                }
                (Some(mnn), Some(_)) => Some(mnn.process_staged(&params)),
                (Some(mnn), None) => Some(mnn.process_staged(&params)),
                (None, _) => None,
            };
            #[cfg(not(feature = "mnn"))]
            let staged_result = {
                let _ = (mnn, &expected);
                state.prepared = None;
                None::<std::convert::Infallible>
            };
            match staged_result {
                #[cfg(feature = "mnn")]
                Some(Ok((out, pending))) => {
                    let kind = if config.float_output() {
                        FrameKind::PlanarRgbF32
                    } else {
                        FrameKind::Bgra
                    };
                    // Extract engine-internal phase timings from the returned frame.
                    let pixels_in_ahb = out.external_data.is_some();
                    let inference_ns = out.inference_duration_ns;
                    latch_output(
                        &mut state,
                        worker,
                        Some((out.width, out.height)),
                        (frame.width, frame.height),
                    );
                    let done = Done {
                        seq: s,
                        worker,
                        raw,
                        t_capture_ns: capture_ns,
                        t_stage_ns: stage_ns,
                        t_mnn_prepare_ns: out.prep_duration_ns,
                        t_mnn_inference_ns: out.inference_duration_ns,
                        t_mnn_output_ns: out.post_duration_ns,
                        error: None,
                        data: out.data,
                        presented: false,
                        ahb: if pixels_in_ahb {
                            ahb_lease.take().map(|lease| AhbFrame {
                                view: state
                                    .ahb_ring
                                    .first()
                                    .expect("an output lease implies a slot")
                                    .view(),
                                lease,
                            })
                        } else {
                            None
                        },
                        width: out.width,
                        height: out.height,
                        kind,
                    };
                    queued.fetch_add(1, Ordering::AcqRel);
                    // Hand the finished output AHB to the presenter FIRST.
                    // The deferred metadata readback (`finish()`) runs after
                    // the handoff, never between inference and display: the
                    // presenter already owns the slot lease and can display
                    // while the GPU->CPU stat readback proceeds.
                    let handoff_t0 = Instant::now();
                    let ok = tx.send(done).is_ok();
                    let handoff_ns = handoff_t0.elapsed().as_nanos() as u64;
                    if let Some(mnn) = mnn {
                        let finish_t0 = Instant::now();
                        let _ = mnn.finish(pending);
                        let finish_ns = finish_t0.elapsed().as_nanos() as u64;
                        measure_point(worker, s, "finish_end", finish_ns);
                    }
                    measure_point(worker, s, "inference_end", inference_ns);
                    measure_point(worker, s, "handoff_end", handoff_ns);
                    if !ok {
                        queued.fetch_sub(1, Ordering::AcqRel);
                        // The failed send dropped `done`, which dropped the
                        // frame's lease and released the slot.
                    }
                    if !ok || stop.load(Ordering::Acquire) {
                        break;
                    }
                    continue;
                }
                #[cfg(feature = "mnn")]
                Some(Err(e)) => {
                    release_lease(&mut ahb_lease);
                    (
                        FrameBytes::default(),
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
                            if let Some(gpu) = burn_wgpu_engine {
                                // The engine rendered the display frame into
                                // the output AHB image on its own GPU (no CPU
                                // window): the presenter must consume the AHB
                                // handle and the slot stays leased until it
                                // does.
                                gpu_rgba_written = gpu.take_gpu_ahb_written();
                                // The engine filled this frame's AHB (CPU window
                                // or GPU image pass): keep the slot busy until
                                // the presenter consumed it.
                                let ahb_written = out.external_data.is_some();
                                if gpu_ahb_used {
                                    if let Some(display) = gpu.take_gpu_display() {
                                        let handles = gpu
                                            .gpu_handles()
                                            .expect("burn_wgpu_engine has handles");
                                        // SAFETY: the handles point into the wgpu
                                        // runtime the engine keeps alive.
                                        let device =
                                            unsafe { &*(handles.device as *const wgpu::Device) };
                                        let queue =
                                            unsafe { &*(handles.queue as *const wgpu::Queue) };
                                        // SAFETY: `buffer` is the boxed buffer
                                        // clone handed over by cam-burn; the
                                        // local keeps the tensor allocation
                                        // alive until it is dropped after the
                                        // pass.
                                        let src = unsafe {
                                            *Box::from_raw(
                                                display.buffer.buffer as *mut wgpu::Buffer,
                                            )
                                        };
                                        if let Some(target) = state.gpu_ahb.as_ref() {
                                            match target.pack.pack(
                                                device,
                                                queue,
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
                                        gpu.drop_gpu_display();
                                    }
                                }
                                surface_handoff = ahb_bound
                                    && (gpu_rgba_written || (cpu_window.is_open() && ahb_written))
                                    && !config.float_output()
                                    && crate::wgpu_present::ready();
                                // Only release here when the frame will
                                // neither be packed on the GPU nor presented:
                                // a written AHB still travels to the preview
                                // in `Done.ahb` with this lease.
                                if ahb_bound && !gpu_ahb_written && !surface_handoff && !ahb_written
                                {
                                    release_lease(&mut ahb_lease);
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
                            engine_prepare_ns = out.prep_duration_ns;
                            engine_post_ns = out.post_duration_ns;
                            (out.data, out.width, out.height, kind, None)
                        }
                        Err(e) => {
                            // The run may have failed before consuming the
                            // staged input; clear it so the next frame does
                            // not inherit a stale tensor (no-op otherwise).
                            #[cfg(feature = "burn-wgpu")]
                            if let Some(gpu) = burn_wgpu_engine {
                                gpu.cancel_gpu_input();
                                // A flag set by a decode that failed after
                                // writing must not leak into the next frame.
                                let _ = gpu.take_gpu_ahb_written();
                            }
                            (
                                FrameBytes::default(),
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
        // The presenter's extent is the engine output (rotation and the RGB
        // tail applied), not the capture geometry. Latch it so the output AHB
        // follows every resolution; `refresh_output_slot` picks the change up
        // on the next iteration and invalidates the staged prepare.
        latch_output(
            &mut state,
            worker,
            error.is_none().then_some((width, height)),
            (frame.width, frame.height),
        );
        // Inference is done: release the camera AHB before the frame is handed
        // to the presenter. Keep post-inference work minimal here so the AHB is
        // returned to the camera/reader as early as possible (backpressure).
        drop(input_lock);

        // CPU writes are only visible to the compositor after unlock; Path B
        // presents the AHB, so close the window now (a GPU-written AHB is
        // already unlocked and this is a no-op).
        if cpu_window.is_open() {
            match cpu_window.close() {
                Ok(()) => {}
                Err(e) => log::warn!("AHB unlock before present failed: {e}"),
            }
        }
        // The frame is in the AHB (CPU window or engine GPU render pass):
        // hand it to the surface presenter, whose own device imports it and
        // copies it into the swapchain image. The engine already applied the
        // rotation, so the presenter gets the final geometry.
        #[cfg(feature = "burn-wgpu")]
        if surface_handoff {
            match (state.ahb_ring.first(), ahb_lease.take()) {
                (Some(slot), Some(lease)) => {
                    surface_presented = crate::wgpu_present::submit(
                        slot.view(),
                        lease,
                        width,
                        height,
                        0,
                        gpu_rgba_written,
                    );
                }
                (_, lease) => {
                    drop(lease);
                    log::warn!("surface handoff without an output lease; dropping the frame");
                }
            }
        }
        #[cfg(feature = "burn-wgpu")]
        if surface_handoff && !surface_presented {
            release_lease(&mut ahb_lease);
        }

        #[cfg(feature = "burn")]
        let gpu_pixels_in_ahb = burn_ahb_written;
        #[cfg(not(feature = "burn"))]
        let gpu_pixels_in_ahb = false;
        // A bound slot is presented (and released by the presenter) only when
        // the frame carries its handle. On an engine error nothing presents
        // it, so release it here or the next frame waits forever.
        if ahb_bound && !gpu_pixels_in_ahb {
            release_lease(&mut ahb_lease);
        }

        let done = Done {
            seq: s,
            worker,
            raw,
            t_capture_ns: capture_ns,
            t_stage_ns: stage_ns,
            t_mnn_prepare_ns: engine_prepare_ns,
            t_mnn_inference_ns: engine_inference_ns,
            t_mnn_output_ns: engine_post_ns,
            error,
            data,
            presented: surface_presented,
            ahb: if gpu_pixels_in_ahb && !surface_presented {
                match (state.ahb_ring.first(), ahb_lease.take()) {
                    (Some(slot), Some(lease)) if lease.is_current() => Some(AhbFrame {
                        view: slot.view(),
                        lease,
                    }),
                    (_, lease) => {
                        // No slot or no current lease: never publish a view
                        // whose slot may already be free. Dropping a lease
                        // releases it.
                        drop(lease);
                        None
                    }
                }
            } else {
                None
            },
            width,
            height,
            kind,
        };
        queued.fetch_add(1, Ordering::AcqRel);
        if tx.send(done).is_err() {
            queued.fetch_sub(1, Ordering::AcqRel);
            break;
        }
        if state.frames_captured == 1 || state.frames_captured.is_multiple_of(100) {
            log::info!(
                "worker {worker}: frame {s} handed off (queued={}, in_flight={})",
                queued.load(Ordering::Relaxed),
                in_flight.load(Ordering::Relaxed)
            );
        }
        if stop.load(Ordering::Acquire) {
            break;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ahb_native_alone_needs_the_ahb_slots() {
        // Regression: the direct engine was excluded from `uses_ahb` in the
        // production build, so no output AHB slot was ever created and every
        // frame was rejected. Direct alone must request the slots.
        assert!(worker_uses_ahb(false, false, true));
        // The pre-existing engines keep their behaviour.
        assert!(worker_uses_ahb(true, false, false));
        assert!(worker_uses_ahb(false, true, false));
        assert!(worker_uses_ahb(true, true, true));
        // No AHB engine: no slots.
        assert!(!worker_uses_ahb(false, false, false));
    }

    #[test]
    fn output_extent_latches_the_presented_size() {
        // The engine output is authoritative: rotation and the RGB tail
        // downscale are already applied, so a 1600x1200 capture presenting
        // 600x800 must size the AHB to 600x800.
        let latch = next_output_extent(None, Some((600, 800)), (1600, 1200));
        assert_eq!(
            latch,
            Some(OutputExtent {
                presented: (600, 800),
                capture: (1600, 1200),
            })
        );
    }

    #[test]
    fn output_extent_follows_every_resolution_change() {
        let first = next_output_extent(None, Some((600, 800)), (1600, 1200));
        // A new sensor mode presents a different extent: the latch replaces
        // the old one instead of keeping the first resolution forever.
        let second = next_output_extent(first, Some((1200, 1600)), (3200, 2400));
        assert_eq!(second.map(|latch| latch.presented), Some((1200, 1600)));
        // And it can shrink again.
        let third = next_output_extent(second, Some((320, 240)), (1600, 1200));
        assert_eq!(third.map(|latch| latch.presented), Some((320, 240)));
    }

    #[test]
    fn output_extent_survives_an_error_at_the_same_capture_size() {
        // A transient inference failure presents nothing and must not churn
        // the slot: the capture geometry is unchanged, so the latch stays.
        let latch = next_output_extent(None, Some((600, 800)), (1600, 1200));
        let after = next_output_extent(latch, None, (1600, 1200));
        assert_eq!(after, latch);
    }

    #[test]
    fn output_slot_prefers_the_engine_extent_after_a_capture_change() {
        // While the capture geometry matches the latch, the presented extent
        // sizes the slot (1:1).
        let latch = next_output_extent(None, Some((600, 800)), (1600, 1200));
        assert_eq!(
            output_slot_extent(latch, Some((1600, 1200)), Some((600, 800))),
            Some((600, 800))
        );
        // A new sensor mode leaves the latch stale: the engine's declared
        // output extent is authoritative until the next successful frame
        // re-latches, not the (now only upper-bound) capture extent.
        assert_eq!(
            output_slot_extent(latch, Some((3200, 2400)), Some((1200, 1600))),
            Some((1200, 1600))
        );
        // An engine that declares nothing keeps the capture extent as the
        // safe upper bound.
        assert_eq!(
            output_slot_extent(latch, Some((3200, 2400)), None),
            Some((3200, 2400))
        );
    }

    #[test]
    fn output_slot_is_the_capture_extent_before_the_first_frame() {
        assert_eq!(
            output_slot_extent(None, Some((1600, 1200)), None),
            Some((1600, 1200))
        );
        assert_eq!(output_slot_extent(None, None, None), None);
    }

    #[test]
    fn output_slot_is_the_engine_extent_before_the_first_frame() {
        // A fused engine whose display geometry differs from the capture
        // (demosaic halving + rotate) sizes its AHB correctly from the first
        // frame instead of importing a smaller VkImage over a capture-sized
        // allocation.
        assert_eq!(
            output_slot_extent(None, Some((2592, 1940)), Some((970, 1296))),
            Some((970, 1296))
        );
    }

    #[cfg(feature = "mnn")]
    #[test]
    fn measure_point_throttles_after_the_first_frame() {
        // The first frame always logs so a cold run shows the full ordering.
        assert!(should_log_measure(0, MEASURE_EVERY));
        assert!(should_log_measure(0, 1));
        // Interior frames are suppressed.
        assert!(!should_log_measure(1, MEASURE_EVERY));
        assert!(!should_log_measure(MEASURE_EVERY - 1, MEASURE_EVERY));
        // Every `MEASURE_EVERY` frame logs again.
        assert!(should_log_measure(MEASURE_EVERY, MEASURE_EVERY));
        assert!(!should_log_measure(MEASURE_EVERY + 1, MEASURE_EVERY));
        assert!(should_log_measure(2 * MEASURE_EVERY, MEASURE_EVERY));
    }

    #[test]
    fn pre_prepared_output_binding_is_captured_once_per_slot() {
        // Pure decision: (re)capture only when nothing is cached for the
        // current slot lifetime. No AHB, no lease, no window involved.
        assert!(output_binding_precapture_needed(&None));
        let binding = cam_types::AhbBinding::new(
            std::ptr::null_mut(),
            0,
            cam_types::AhbFenceTokens::new(-1, -1, 0),
        );
        assert!(!output_binding_precapture_needed(&Some(binding)));
        // A fresh `None` (e.g. after a slot swap retires the cache) re-arms
        // capture on the next pre-capture window.
        assert!(output_binding_precapture_needed(&None));
    }

    #[test]
    fn fake_size_follows_the_pipeline_geometry() {
        // The graph is built for the sensor extent: an absent or `1` request
        // must generate exactly that size (the device pipeline was 2592x1940).
        assert_eq!(
            resolve_fake_size(None, Some((2592, 1940))),
            ((2592, 1940), None)
        );
        // A matching explicit request is honored as-is.
        assert_eq!(
            resolve_fake_size(Some((2592, 1940)), Some((2592, 1940))),
            ((2592, 1940), None)
        );
    }

    #[test]
    fn fake_size_rejects_an_override_the_pipeline_cannot_process() {
        // A 1920x1080 override against a 2592x1940 pipeline was the device
        // crash: the geometry wins and the ignored request is reported so the
        // caller warns instead of silently generating the wrong size.
        assert_eq!(
            resolve_fake_size(Some((1920, 1080)), Some((2592, 1940))),
            ((2592, 1940), Some((1920, 1080)))
        );
    }

    #[test]
    fn fake_size_falls_back_when_geometry_is_unknown() {
        assert_eq!(
            resolve_fake_size(Some((1600, 1200)), None),
            ((1600, 1200), None)
        );
        assert_eq!(resolve_fake_size(None, None), (FAKE_CAMERA_DEFAULT, None));
    }

    fn render_plate(width: usize, height: usize, seq: u64) -> Vec<[f32; 3]> {
        let mut out = vec![[0.0f32; 3]; width * height];
        plate_frame(width, height, seq, |x, y, color| out[y * width + x] = color);
        out
    }

    #[test]
    fn cfa_channel_follows_each_bayer_phase() {
        let phases =
            |pattern| [(0, 0), (1, 0), (0, 1), (1, 1)].map(|(x, y)| cfa_channel(pattern, x, y));
        assert_eq!(phases(0), [0, 1, 1, 2]); // RGGB
        assert_eq!(phases(1), [1, 0, 2, 1]); // GRBG
        assert_eq!(phases(2), [1, 2, 0, 1]); // GBRG
        assert_eq!(phases(3), [2, 1, 1, 0]); // BGGR

        // The 2x2 phase repeats, and an unknown encoding falls back to RGGB.
        assert_eq!(cfa_channel(0, 6, 4), cfa_channel(0, 0, 0));
        assert_eq!(cfa_channel(-1, 1, 0), cfa_channel(0, 1, 0));
        assert_eq!(cfa_channel(9, 1, 1), cfa_channel(3, 1, 1));
    }

    #[test]
    fn cfa_sites_take_only_their_own_channel() {
        // Under RGGB a pure red plate lights only the R sites.
        let red = [1.0, 0.0, 0.0];
        let mut sites = [[0.0f32; 2]; 2];
        for (y, row) in sites.iter_mut().enumerate() {
            for (x, site) in row.iter_mut().enumerate() {
                *site = red[cfa_channel(0, x, y)];
            }
        }
        assert_eq!(sites, [[1.0, 0.0], [0.0, 0.0]]);
        // White lights every site, black none.
        for y in 0..2 {
            for x in 0..2 {
                let channel = cfa_channel(0, x, y);
                assert_eq!([1.0f32, 1.0, 1.0][channel], 1.0);
                assert_eq!([0.0f32; 3][channel], 0.0);
            }
        }
    }

    #[test]
    fn plate_color_keeps_the_bar_hue() {
        let white = plate_color(0, PLATE_RAMP_STEPS - 1, true);
        assert!(white.iter().all(|&channel| channel > 0.9));
        let red = plate_color(5, PLATE_RAMP_STEPS - 1, true);
        assert!(red[0] > red[1] && red[0] > red[2]);
        let blue = plate_color(6, PLATE_RAMP_STEPS - 1, true);
        assert!(blue[2] > blue[0] && blue[2] > blue[1]);
        assert_eq!(plate_color(7, PLATE_RAMP_STEPS - 1, true), [0.0; 3]);
        // The ramp and band only scale brightness, never reorder channels.
        let dim = plate_color(5, 0, false);
        assert!(dim[0] > dim[1] && dim[0] > dim[2] && dim[0] < red[0]);
    }

    #[test]
    fn plate_known_coordinates() {
        // 80 wide is exactly 8 bars of 10; 8 tall makes the moving band one row.
        let frame = render_plate(80, 8, 0);
        let pixel = |frame: &[[f32; 3]], x: usize, y: usize| frame[y * 80 + x];
        // seq 0 starts on the white bar: all channels equal; row 0 is the
        // bright band, row 1 is not.
        let (band, plain) = (pixel(&frame[..], 0, 0), pixel(&frame[..], 0, 1));
        assert!(band[0] == band[1] && band[1] == band[2]);
        assert!(band[0] > plain[0]);
        // Which channels are lit identifies the bar; the ramp only scales
        // brightness, so every pixel inside one bar keeps the same hue.
        let hue = |p: [f32; 3]| (p[0] > 0.0, p[1] > 0.0, p[2] > 0.0);
        assert_eq!(hue(pixel(&frame[..], 9, 0)), (true, true, true)); // white
        assert_eq!(hue(pixel(&frame[..], 10, 0)), (true, true, false)); // yellow
        assert_eq!(hue(pixel(&frame[..], 19, 0)), (true, true, false)); // yellow
        assert_eq!(hue(pixel(&frame[..], 70, 0)), (false, false, false)); // black

        // seq 1 shifts the bars one position: x = 0 is now the yellow bar.
        let shifted = render_plate(80, 8, 1);
        assert_eq!(hue(pixel(&shifted[..], 0, 0)), (true, true, false));
    }

    #[test]
    fn ring_picks_the_first_free_slot_round_robin() {
        // Empty ring: nothing to lease.
        assert_eq!(pick_free_slot(&[], 0), None);
        // All free: the rotation start wins, so frames spread over the ring.
        assert_eq!(pick_free_slot(&[false, false, false], 0), Some(0));
        assert_eq!(pick_free_slot(&[false, false, false], 1), Some(1));
        assert_eq!(pick_free_slot(&[false, false, false], 2), Some(2));
        assert_eq!(pick_free_slot(&[false, false, false], 3), Some(0));
        // A leased slot is skipped, and the search wraps.
        assert_eq!(pick_free_slot(&[true, false, false], 0), Some(1));
        assert_eq!(pick_free_slot(&[false, false, true], 2), Some(0));
        assert_eq!(pick_free_slot(&[false, true, false], 1), Some(2));
        // Every slot leased: the caller decides whether to block.
        assert_eq!(pick_free_slot(&[true, true, true], 0), None);
    }

    #[test]
    fn input_stage_line_is_rate_limited() {
        // First frame always logs, then every STAGE_LOG_EVERY.
        assert!(should_log_stage(0, STAGE_LOG_EVERY));
        assert!(!should_log_stage(1, STAGE_LOG_EVERY));
        assert!(!should_log_stage(STAGE_LOG_EVERY - 1, STAGE_LOG_EVERY));
        assert!(should_log_stage(STAGE_LOG_EVERY, STAGE_LOG_EVERY));
        assert!(should_log_stage(2 * STAGE_LOG_EVERY, STAGE_LOG_EVERY));
    }

    #[test]
    fn stage_timings_format_every_sub_bracket() {
        let line = StageTimings {
            total_ns: 305_000_000,
            params_ns: 1_500_000,
            wait_ready_ns: 300_000_000,
            begin_gpu_window_ns: 3_500_000,
        }
        .format(1, 42);
        assert!(line.contains("worker 1: input-stage frame=42"));
        assert!(line.contains("total=305.0ms"));
        assert!(line.contains("params=1.5ms"));
        assert!(line.contains("wait_ready=300.0ms"));
        assert!(line.contains("begin_gpu_window=3.5ms"));
        // The default (nothing measured) still formats as zero, never panics.
        assert!(StageTimings::default().format(0, 0).contains("total=0.0ms"));
    }

    #[test]
    fn plate_is_deterministic_and_animates_with_seq() {
        assert_eq!(render_plate(8, 8, 3), render_plate(8, 8, 3));
        // Consecutive frames move the bars, the ramp and the band.
        assert_ne!(render_plate(8, 8, 0), render_plate(8, 8, 1));
        // Even a full bar cycle still differs (ramp/band phase advanced).
        assert_ne!(render_plate(8, 8, 0), render_plate(8, 8, PLATE_BARS as u64));
        // Every sample is a valid plate colour.
        for color in render_plate(8, 8, 5) {
            assert!(color.iter().all(|&channel| (0.0..=1.0).contains(&channel)));
        }
    }
}
