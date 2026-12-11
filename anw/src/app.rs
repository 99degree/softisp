//! `com.softisp.camera` — the NativeActivity loop owned by the `softisp` cdylib.
//!
//! The app has no Java or C layer: `android-activity` provides the
//! `NativeActivity` lifecycle, the NDK camera2 API is called directly through
//! `ndk-sys`, and the resulting Bayer frames go through `cam-isp` before being
//! blitted to the `ANativeWindow`. Diagnostics land in
//! `/sdcard/download/softisp-app.log`; see [`crate::crashlog`].
//!
//! The supporting modules are declared at the crate root; this module owns the
//! activity entry point and the frame presentation loop.

use std::ffi::c_void;
use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use crate::ahb_display::AhbDisplay;
use crate::ahb_output::AhbView;
use crate::camera::{take_fatal_camera_error, CameraSession, RawFrame};
use crate::crashlog::{self, write_line};
use crate::pipeline::PipelineConfig;
use crate::pipeline_runner::PipelineRunner;
use crate::presentation::WindowTarget;
use crate::storage::{probe, Access};
use android_activity::ndk::native_window::NativeWindow;
use android_activity::{AndroidApp, InputStatus, MainEvent, PollEvent};
#[cfg(feature = "burn")]
use cam_burn::BurnEngine;
use cam_isp::controller::IspController;
use cam_isp::engine::{select_engine_by_name, IspEngine};
use cam_isp::mnnengine::MnnEngine;
use cam_isp::profile::PipelineProfile;
use cam_isp::{release_native_window, set_native_window};

/// Frames processed between two stat lines.
///
/// The preview runs at ~1 fps on this hardware, so the old value of 30 meant a
/// status line every half minute — and a session that ended before frame 30
/// (the camera reports an error after ~20 s) never printed one at all. That is
/// why a black preview produced no content report to compare against. Five
/// gives a line every few seconds.
const STATS_INTERVAL_FRAMES: u64 = 5;

/// How long the event loop blocks waiting for a new frame or lifecycle event.
///
/// A finite timeout keeps the preview ticking even when the camera produces
/// nothing, so the surface is repainted instead of freezing.
const POLL_TIMEOUT: Duration = Duration::from_millis(10);

/// Wall-clock budget for one capture + ISP + present pass.
///
/// The capture queue holds three frames, so exceeding this self-throttles the
/// preview instead of letting latency grow without bound.
const FRAME_BUDGET: Duration = Duration::from_millis(500);

/// Route `log::` records to the app log *and* logcat.
///
/// The app has no Java layer, and the default `log` implementation discards
/// everything, which would make the engine/block-chain diagnostics invisible.
///
/// The file half matters more than it looks: `android_logger` alone sends
/// records to logcat, which needs the READ_LOGS grant to read and whose 256 KiB
/// ring buffers drain quickly. Everything that distinguishes "the ISP failed"
/// from "the ISP succeeded but nothing was drawn" lives in those records, and
/// losing them makes the two look identical. See [`crate::crashlog::install_logger`].
fn init_logger() {
    crashlog::install_logger();
}

/// Longest RGB edge the tail is allowed to run at.
///
/// The cosmetic stages and the display tensor all pay per RGB pixel, while the
/// Bayer stages above them cost a quarter of that per pixel. Demosaic halves
/// both edges, so this cap applies to the *post-demosaic* frame: a 2592x1940
/// sensor is 1296x970 RGB and already fits, while a 4640x3472 one is
/// 2320x1736 and gets divided by two.
const TAIL_MAX_EDGE: u32 = 1920;

/// Whether the post-CCM downscale is enabled.
///
/// **On by default.** The cosmetic stages and the display tensor all pay per RGB
/// pixel, while the Bayer stages above them cost a quarter of that per pixel.
/// Demosaic halves both edges, so this cap applies to the *post-demosaic* frame:
/// a 2592x1940 sensor is 1296x970 RGB and already fits, while a 4640x3472 one is
/// 2320x1736 and gets divided by two.
///
/// Enabling this prevents window geometry mismatches that cause continuous
/// window recreation and frame flickering on devices where the display size
/// doesn't match the pipeline output size.
const TAIL_DOWNSCALE_ENABLED: bool = true;

/// Choose the post-CCM (RGB tail) geometry for a sensor of `w`x`h`.
///
/// Returns `(0, 0)` when the sensor already fits: downscaling a frame that is
/// already small enough would cost a resample and lose detail for nothing.
///
/// Otherwise the factor is the largest divisor of `gcd(w, h)` that brings the
/// longest edge under [`TAIL_MAX_EDGE`]. An integer factor is not a preference
/// — it is required for the graph to run. MNN computes a Resize's extent from
/// the scale as a floor of a float multiply, so a non-integer ratio rounds to a
/// width nobody declared and the session fails (see
/// `TAIL_DOWNSCALE_ENABLED`). Dividing exactly keeps `scale == 1/k` precise and
/// the result square with both the block's own `out_dims` and the tail.
fn post_ccm_downscale(w: u32, h: u32) -> (u32, u32) {
    if w.max(h) <= TAIL_MAX_EDGE {
        return (0, 0);
    }
    let g = gcd(w, h);
    // Divisors of the gcd, ascending, so the first that fits is the mildest.
    let mut best = 0;
    for k in 1..=g {
        if g.is_multiple_of(k) && w.max(h) / k <= TAIL_MAX_EDGE {
            best = k;
            break;
        }
    }
    if best <= 1 {
        // No exact reduction fits the budget. Leave the tail at full size
        // rather than feed the graph a geometry it cannot reproduce.
        return (0, 0);
    }
    ((w / best).max(2), (h / best).max(2))
}

/// Map Camera2 `SENSOR_ORIENTATION` to a `RotateBlock` mode.
///
/// Camera2 already reports the clockwise rotation needed to make the output
/// upright in the device's native orientation. `RotateBlock` modes 1/2/3 are
/// the same clockwise quarter turns, so no counter-rotation is needed here.
/// Normalising the angle keeps malformed metadata from selecting a mode the
/// block does not define.
fn rotate_mode_from_sensor_orientation(sensor_orientation: i32) -> i32 {
    match sensor_orientation.rem_euclid(360) {
        90 => 1,
        180 => 2,
        270 => 3,
        _ => 0,
    }
}

/// Greatest common divisor.
fn gcd(a: u32, b: u32) -> u32 {
    if b == 0 {
        a
    } else {
        gcd(b, a % b)
    }
}

/// AHB-presented frames are handed to SurfaceFlinger by buffer handle; the
/// presenter never needs a CPU view of their pixels.
fn cpu_bytes_for_presentation(ahb_presented: bool, host: &[u8]) -> &[u8] {
    if ahb_presented {
        &[]
    } else {
        host
    }
}

/// Which copy of a finished frame actually holds the pixels.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum PresentSource {
    /// Pixels are in host memory and must be blitted.
    Host,
    /// The GPU wrote the frame into the worker's AHB.
    Ahb,
}

/// A non-empty host buffer always wins: it is the only copy the presenter can
/// prove was written. The AHB is used only when the engine left no host data,
/// which is exactly the true zero-copy case.
fn present_source(host_bytes: usize, ahb_present: bool) -> PresentSource {
    if host_bytes > 0 || !ahb_present {
        PresentSource::Host
    } else {
        PresentSource::Ahb
    }
}

/// SurfaceFlinger keeps the last buffer after `ASurfaceTransaction_apply`.
/// Replaying the same transaction on every idle event-loop turn floods its
/// queue and eventually blocks the presenter.
fn repaint_allowed(ahb_display: bool) -> bool {
    !ahb_display
}

/// Resource snapshot around engine construction. The fused Vulkan death
/// happens inside MNN's `createSession` with no tombstone, so the only way to
/// tell which construction step exhausts the process is a paired before/after
/// record of virtual size, resident pages and open descriptors.
fn log_build_resources(stage: &str) {
    let status = std::fs::read_to_string("/proc/self/status").unwrap_or_default();
    let mut vm_size = "?";
    let mut vm_rss = "?";
    for line in status.lines() {
        if let Some(value) = line.strip_prefix("VmSize:") {
            vm_size = value.trim();
        } else if let Some(value) = line.strip_prefix("VmRSS:") {
            vm_rss = value.trim();
        }
    }
    let fds = std::fs::read_dir("/proc/self/fd").map_or(0, |dir| dir.count());
    log::info!("build resources [{stage}]: VmSize={vm_size} VmRSS={vm_rss} fds={fds}");
}

/// Summary of a BGRA frame's brightness, for the periodic status line.
#[derive(Default)]
pub(crate) struct FrameStats {
    mean_r: f64,
    mean_g: f64,
    mean_b: f64,
    max: u8,
    non_black_pct: f64,
}

/// Highest alpha byte in a BGRA buffer.
///
/// [`frame_stats`] measures RGB only, so a frame that carries opaque alpha and
/// no colour still reports `max 0`. Separating the two tells a display shader
/// that wrote only alpha apart from one that wrote nothing at all.
fn alpha_max(bgra: &[u8]) -> u8 {
    bgra.as_chunks::<4>()
        .0
        .iter()
        .map(|px| px[3])
        .max()
        .unwrap_or(0)
}

/// First `count` BGRA words as `AARRGGBB` hex, for the black-frame report.
fn bgra_word_hex(bgra: &[u8], count: usize) -> String {
    bgra.as_chunks::<4>()
        .0
        .iter()
        .take(count)
        .map(|px| format!("{:02x}{:02x}{:02x}{:02x}", px[3], px[2], px[1], px[0]))
        .collect::<Vec<_>>()
        .join(" ")
}

fn frame_stats(bgra: &[u8]) -> FrameStats {
    if bgra.len() < 4 {
        return FrameStats::default();
    }
    let pixels = bgra.len() / 4;
    let (mut sr, mut sg, mut sb) = (0u64, 0u64, 0u64);
    let mut max = 0u8;
    let mut non_black = 0usize;
    for px in bgra.as_chunks::<4>().0 {
        // BGRA: [b, g, r, a]
        sr += px[2] as u64;
        sg += px[1] as u64;
        sb += px[0] as u64;
        let brightest = px[0].max(px[1]).max(px[2]);
        max = max.max(brightest);
        if brightest > 0 {
            non_black += 1;
        }
    }
    let n = pixels as f64;
    FrameStats {
        mean_r: sr as f64 / n,
        mean_g: sg as f64 / n,
        mean_b: sb as f64 / n,
        max,
        non_black_pct: non_black as f64 * 100.0 / n,
    }
}

/// Range and mean of the raw Bayer samples.
pub(crate) struct RawStats {
    pub(crate) min: u16,
    pub(crate) max: u16,
    pub(crate) mean: f64,
}

pub(crate) fn raw_stats(samples: &[u16]) -> RawStats {
    if samples.is_empty() {
        return RawStats {
            min: 0,
            max: 0,
            mean: 0.0,
        };
    }
    let mut min = u16::MAX;
    let mut max = 0u16;
    let mut sum = 0u64;
    for &v in samples {
        min = min.min(v);
        max = max.max(v);
        sum += v as u64;
    }
    RawStats {
        min,
        max,
        mean: sum as f64 / samples.len() as f64,
    }
}

/// How the bytes in a [`LastFrame`] are laid out.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum FrameKind {
    /// Interleaved BGRA bytes, one pixel per 4 bytes.
    Bgra,
    /// Planar RGB f32 (`[1,3,H,W]` in `[0,1]`), only for non-production
    /// chains built with `DisplayBlock::FloatRgb`. The camera preview uses
    /// packed RGB and never takes this path.
    PlanarRgbF32,
}

/// The last successfully processed frame, kept to repaint the surface.
///
/// The optional view points into a worker-owned AHB. It is released after the
/// present that stored it; a repaint skips it while the worker has marked the
/// slot busy for the next inference.
type LastFrame = (Vec<u8>, u32, u32, FrameKind, Option<AhbView>);

/// Present a frame regardless of how it is encoded.
fn present_frame(
    target: &WindowTarget<'_>,
    data: &[u8],
    w: u32,
    h: u32,
    kind: FrameKind,
) -> Result<usize, String> {
    match kind {
        FrameKind::Bgra => target.present(data, w, h),
        FrameKind::PlanarRgbF32 => {
            // Reinterpret the f32 payload without copying: the caller owns a
            // Vec<u8> whose alignment is only 1, so decode through
            // `from_le_bytes` rather than casting a slice.
            let floats: Vec<f32> = data
                .as_chunks::<4>()
                .0
                .iter()
                .map(|b| f32::from_le_bytes(*b))
                .collect();
            target.present_planar_rgb(&floats, w, h)
        }
    }
}

/// Brightness summary of a planar RGB f32 frame.
fn planar_rgb_stats(floats: &[f32]) -> FrameStats {
    let plane = floats.len() / 3;
    if plane == 0 {
        return FrameStats::default();
    }
    let mean = |p: &[f32]| p.iter().map(|v| *v as f64).sum::<f64>() / plane as f64 * 255.0;
    let r = mean(&floats[0..plane]);
    let g = mean(&floats[plane..2 * plane]);
    let b = mean(&floats[2 * plane..3 * plane]);
    let max = floats
        .iter()
        .cloned()
        .fold(0.0f32, f32::max)
        .mul_add(255.0, 0.0)
        .clamp(0.0, 255.0) as u8;
    let non_black = floats.iter().filter(|v| **v > 0.0).count();
    FrameStats {
        mean_r: r,
        mean_g: g,
        mean_b: b,
        max,
        non_black_pct: non_black as f64 * 100.0 / floats.len() as f64,
    }
}

/// All per-window state, dropped and rebuilt when the window changes.
struct Preview {
    /// Two pinned ISP workers. The runner owns the camera and both engines;
    /// this struct only consumes ordered results and presents them.
    runner: PipelineRunner,
    config: PipelineConfig,
    last_frame: Option<LastFrame>,
    /// Most recent present() error, so a persistent surface failure is logged
    /// once (and again only when the message changes) instead of per frame.
    last_present_error: Option<String>,
    frames: u64,
    /// Shared with the workers so the debug raw-grayscale view can be toggled
    /// without restarting the pipeline.
    show_raw: Arc<AtomicBool>,
    /// Shared with the workers: whether the presenter consumes an AHB without
    /// a CPU read (Path B). Cleared when the window falls back to a CPU blit.
    ahb_present: Arc<AtomicBool>,
    /// Path B (AHB + ASurfaceControl) presenter — avoids the per-pixel CPU
    /// BGRA→RGBA blit in `WindowTarget::present()`. Owned once per window
    /// lifetime; falls back to `WindowTarget::present()` if it fails to open.
    ahb_display: Option<AhbDisplay>,
}

impl Preview {
    /// Build an engine and its block chain for `target_width` pixels wide.
    ///
    /// `engine_name` is passed straight to
    /// [`cam_isp::engine::select_engine_by_name`], so `"cpu"`, `"mnn_vulkan"`
    /// or `"auto"` all work; the choice is a build-time matter of whether the
    /// `mnn` feature (and its bundled native runtime) is present.
    fn new(engine_name: &str, _target_width: u32, _target_height: u32) -> Result<Self, String> {
        let mut engine: Box<dyn IspEngine> = select_engine_by_name(engine_name)
            .ok_or_else(|| format!("no ISP engine matching '{engine_name}'"))?;
        log::info!("ISP engine: {}", engine.backend_name());

        // Try to open a camera session to read sensor capabilities.
        // If the camera permission isn't granted yet (common on first launch),
        // fall back to safe defaults so the pipeline can still be built and the
        // app can launch instead of crashing.
        let (
            session,
            has_raw,
            sensor_max,
            black_level,
            bayer_pattern,
            sensor_width,
            sensor_height,
            sensor_orientation,
        ) = match CameraSession::open_default() {
            Ok(s) => {
                log::info!(
                        "Camera supports RAW16={}, sensor_max={}, bayer={}, sensor={}x{} orientation={}, black_level={:?}",
                        s.is_raw(),
                        s.sensor_max(),
                        s.bayer_pattern(),
                        s.sensor_width(),
                        s.sensor_height(),
                        s.sensor_orientation(),
                        s.black_level()
                    );
                let props = (
                    s.is_raw(),
                    s.sensor_max(),
                    s.black_level(),
                    s.bayer_pattern(),
                    s.sensor_width(),
                    s.sensor_height(),
                    s.sensor_orientation(),
                );
                (
                    Some(s),
                    props.0,
                    props.1,
                    props.2,
                    props.3,
                    props.4,
                    props.5,
                    props.6,
                )
            }
            Err(e) => {
                log::warn!("Could not open camera for capability check: {e}");
                (
                    None,
                    false,
                    1023.0,
                    [0.0; 4],
                    crate::camera::BGGR,
                    1600,
                    1200,
                    0,
                )
            }
        };

        // Determine profile based on camera capabilities
        let mut profile = if has_raw {
            log::info!("Camera supports RAW16, using RAW Bayer pipeline (fused isp.* opset)");
            PipelineProfile::FUSED
        } else {
            log::info!("Camera only supports YUV, using YUV input pipeline");
            PipelineProfile::YUV
        };

        // The session used for the capability probe is the one we capture from.
        // Opening a second session would fail — a camera device allows a
        // single active client — and the failure was silently discarded, which
        // left the preview with no frame source at all.

        // Build the pipeline for the *camera sensor* dimensions, not the
        // window dimensions.  The engine must process frames exactly as the
        // camera produces them; WindowTarget::present() scales the output to
        // fit the surface via nearest-neighbour blit.
        let pipeline_width = sensor_width.max(1);
        let pipeline_height = sensor_height.max(1);

        // Shrink the RGB tail (tone, EE, bilateral, sharpen, display) after
        // CCM. The display tensor dominates GPU memory: at 5 Mpx it is 77 MB
        // (fp32) or 38 MB (fp16) per session, and the whole cosmetic chain runs
        // on it. Downscaling here keeps demosaic full resolution — Bayer is a
        // quarter the elements — while making everything downstream cheaper.
        // Expressed in *RGB* coordinates: demosaic halves both edges, so the
        // frame entering the tail is already half the sensor's size.
        profile.post_ccm_downscale = if TAIL_DOWNSCALE_ENABLED {
            post_ccm_downscale(pipeline_width / 2, pipeline_height / 2)
        } else {
            (0, 0)
        };
        if profile.post_ccm_downscale != (0, 0) {
            log::info!(
                "post-CCM downscale: {}x{} -> {}x{}",
                pipeline_width,
                pipeline_height,
                profile.post_ccm_downscale.0,
                profile.post_ccm_downscale.1
            );
        }

        // Camera2 reports the clockwise rotation needed for an upright image
        // in the device's native orientation. RotateBlock's 1/2/3 modes use
        // the same convention, so the metadata maps straight through.
        let rotate_mode = rotate_mode_from_sensor_orientation(sensor_orientation);
        profile.rotate_mode = rotate_mode;
        log::info!(
            "sensor_orientation={}, pipeline rotate_mode={}",
            sensor_orientation,
            rotate_mode
        );

        // The *graph* must be built for the same output format the engine is
        // told to expect. `profile.output_format` decides whether DisplayBlock
        // emits a Conv(1x1) permutation or the convolution-free Pow+Clip path;
        // `params.output_format` decides how the engine decodes what comes back.
        // Letting the two disagree is silent: the graph emits `[1,4,H,W]`
        // B,G,R,A planes in 0..255, the engine decodes them as `[1,3,H,W]` f32
        // in 0..1, and every pixel lands 8x too large in the wrong channel.
        profile.output_format = crate::pipeline::OUTPUT_FORMAT;

        // Build the pipeline blocks once, then build two engines with identical chains
        // for dual-GPU ping-pong (engine A / engine B).
        let mut blocks = profile.build_blocks(pipeline_width, pipeline_height, bayer_pattern);
        if blocks.is_empty() {
            return Err(format!("profile {} produced no blocks", profile.label));
        }
        let head_a = blocks.remove(0);
        let aux_a = profile.build_aux_blocks(pipeline_height as i64, pipeline_width as i64);
        blocks.extend(aux_a);

        // Build a second identical set of blocks for the second engine.
        let mut blocks_b = profile.build_blocks(pipeline_width, pipeline_height, bayer_pattern);
        if blocks_b.is_empty() {
            return Err(format!(
                "profile {} produced no blocks (second set)",
                profile.label
            ));
        }
        let head_b = blocks_b.remove(0);
        let aux_b = profile.build_aux_blocks(pipeline_height as i64, pipeline_width as i64);
        blocks_b.extend(aux_b);

        // One 3A controller for both workers. Engine A measures stats and
        // advances it; engine B skips the GPU->host readback and consumes the
        // same tuned AWB/CCM/tone state on the next frame.
        let shared_controller = Arc::new(Mutex::new(IspController::new()));

        // Tell the engine whether the chain divides by `sensor_max` up front.
        // With `normalize_at_display` there is no NormalizeBlock, so the graph
        // stays in raw sensor counts and the engine scales the display weights
        // and the clamp bounds itself.
        if let Some(mnn) = engine.as_any_mut().downcast_mut::<MnnEngine>() {
            mnn.set_normalizes_at_input(!profile.normalize_at_display);
            mnn.share_controller(&shared_controller);
            mnn.set_stats_enabled(true);
        }
        #[cfg(feature = "burn")]
        if let Some(burn) = engine.as_any_mut().downcast_mut::<BurnEngine>() {
            burn.share_controller(&shared_controller);
            burn.set_stats_enabled(true);
        }

        log_build_resources("engine A build start");
        engine
            .build(head_a, blocks, None, 21)
            .map_err(|e| format!("engine.build failed: {e}"))?;
        log_build_resources("engine A build done");
        let engine_a = engine;

        let mut engine_b: Box<dyn IspEngine> = select_engine_by_name(engine_name)
            .ok_or_else(|| format!("no ISP engine matching '{engine_name}'"))?;
        if let Some(mnn) = engine_b.as_any_mut().downcast_mut::<MnnEngine>() {
            mnn.set_normalizes_at_input(!profile.normalize_at_display);
            mnn.share_controller(&shared_controller);
            mnn.set_stats_enabled(false);
        }
        #[cfg(feature = "burn")]
        if let Some(burn) = engine_b.as_any_mut().downcast_mut::<BurnEngine>() {
            burn.share_controller(&shared_controller);
            burn.set_stats_enabled(false);
        }
        log_build_resources("engine B build start");
        engine_b
            .build(head_b, blocks_b, None, 21)
            .map_err(|e| format!("engine.build failed: {e}"))?;
        log_build_resources("engine B build done");

        // One worker per engine: the two interpreters can enter `runSession`
        // concurrently, so camera capture and staging for frame N+1 overlap
        // inference on frame N. `PipelineRunner` owns both engines and the
        // camera; this struct only presents ordered results.
        let show_raw = Arc::new(AtomicBool::new(false));
        let config = PipelineConfig {
            sensor_max,
            black_level,
            bayer_pattern,
        };
        let runner =
            PipelineRunner::new(session, [engine_a, engine_b], config, Arc::clone(&show_raw));
        crate::set_pipeline_handle(runner.handle());
        let ahb_present = runner.ahb_present();

        log::info!(
            "pipeline built: profile {} at {}x{}px{} (two ISP workers)",
            profile.label,
            pipeline_width,
            pipeline_height,
            match profile.post_ccm_downscale {
                (0, 0) => String::new(),
                (w, h) => format!(", RGB tail {w}x{h}"),
            }
        );

        Ok(Self {
            runner,
            config,
            last_frame: None,
            last_present_error: None,
            frames: 0,
            show_raw,
            ahb_present,
            ahb_display: None,
        })
    }

    /// Switch between the debug raw-grayscale view and the ISP output.
    fn set_show_raw(&self, value: bool) {
        self.show_raw.store(value, Ordering::Relaxed);
        self.runner.set_show_raw(value);
    }

    /// Stop workers and release camera/engine resources before the runner drops.
    fn cancel(&mut self) {
        self.runner.cancel();
        crate::clear_pipeline_handle();
    }

    /// Open the camera on first use, and remember what the sensor reported.
    ///
    /// Retries on every call until it succeeds, so a transient camera
    /// open failure (e.g. sensor still initializing) doesn't leave the
    /// preview blank forever.
    fn ensure_camera(&mut self) {
        // `has_camera()` takes the session mutex that `next_frame()` holds for
        // the whole capture, so a slow capture stalls the render loop right
        // here. Time it: this is the one place in the loop that can block.
        let lock_t0 = Instant::now();
        let has_camera = self.runner.has_camera();
        let waited = lock_t0.elapsed();
        if waited >= Duration::from_millis(250) {
            write_line(
                "WARN",
                "camera",
                &format!("camera lock held for {}ms by a capture", waited.as_millis()),
            );
        }
        if has_camera {
            return;
        }
        match CameraSession::open_default() {
            Ok(s) => {
                let raw = s.is_raw();
                // The sensor's own white level matters: normalisation divides
                // by it, so a hardcoded 10-bit value clips a sensor that
                // actually saturates higher.
                self.config = PipelineConfig {
                    sensor_max: s.sensor_max(),
                    black_level: s.black_level(),
                    bayer_pattern: s.bayer_pattern(),
                };
                log::info!(
                    "camera open (raw={raw}, sensor_max={})",
                    self.config.sensor_max
                );
                self.runner.set_camera(s);
            }
            Err(e) => {
                // Don't spam the log — only log once every ~1 second.
                static mut LAST_CAMERA_ERROR: Option<Instant> = None;
                let now = Instant::now();
                let should_log = unsafe {
                    match LAST_CAMERA_ERROR {
                        None => {
                            LAST_CAMERA_ERROR = Some(now);
                            true
                        }
                        Some(t) if now.duration_since(t).as_secs() >= 1 => {
                            LAST_CAMERA_ERROR = Some(now);
                            true
                        }
                        _ => false,
                    }
                };
                if should_log {
                    write_line("ERROR", "camera", &e);
                }
            }
        }
    }

    /// Capture one frame, run the ISP, and present it to `target`.
    ///
    /// Never breaks the loop on transient errors — if ISP fails we still
    /// repaint the last good frame so the UI never goes blank.
    /// Present the next ordered ISP result, or repaint the last good frame.
    ///
    /// Capture and inference run on the two workers owned by `runner`. This
    /// method never blocks on the camera and never touches the surface from a
    /// worker thread.
    fn render_once(&mut self, target: &WindowTarget<'_>) {
        // Diagnostic heartbeat: proves the render path is being reached and how
        // far the result queue has drained, which is what starves the camera
        // reader when presentation stops.
        {
            static RENDER_TICK: AtomicU64 = AtomicU64::new(0);
            let tick = RENDER_TICK.fetch_add(1, Ordering::Relaxed);
            if tick.is_multiple_of(200) {
                write_line(
                    "INFO",
                    "camera",
                    &format!(
                        "render_once #{tick} pending={} frames={}",
                        self.runner.pending_len(),
                        self.frames
                    ),
                );
            }
        }
        // `ERROR_CAMERA_DEVICE` and disconnects arrive on a binder thread. They
        // cannot close the session there; dropping it here makes `ensure_camera`
        // open a fresh device on the next call instead of polling a dead one.
        if take_fatal_camera_error() {
            write_line(
                "ERROR",
                "camera",
                "fatal camera callback: closing session and reopening",
            );
            self.runner.clear_camera();
        }
        self.ensure_camera();
        let Some(done) = self.runner.poll() else {
            self.repaint_last(target);
            return;
        };

        if let Some(e) = done.error {
            write_line("ERROR", "isp", &format!("process failed: {e}"));
            self.repaint_last(target);
            return;
        }

        if self.frames == 0 || self.frames.is_multiple_of(STATS_INTERVAL_FRAMES) {
            write_line(
                "INFO",
                "capture",
                &format!(
                    "worker {} raw {}x{} min {} max {} mean {:.1} (sensor_max {})",
                    done.worker,
                    done.width,
                    done.height,
                    done.raw.min,
                    done.raw.max,
                    done.raw.mean,
                    self.config.sensor_max
                ),
            );
        }

        // ISP succeeded but the surface can still reject the frame: record
        // that instead of leaving a black preview with no diagnostic.
        //
        // An AHB frame has no owned bytes: reading its mapping is the whole
        // point of the zero-copy path. Release the handoff flag as soon as the
        // blit returns, whether it succeeded or not, so the worker is never
        // held behind a broken surface.
        // SurfaceFlinger consumes the AHB handle, not a CPU blit. Opening a
        // mapping on every frame made the previous slot's release wait on that
        // window; only the periodic stats line actually needs pixels on the CPU.
        // Only the AHB-present path can skip CPU pixels: opening a read window
        // waits for the GPU fence and used to stall the presenter. When Path B
        // is unavailable the CPU blit still needs real pixels after the fence.
        let source = present_source(done.data.len(), done.ahb.is_some());
        let bytes = match (source, done.ahb.as_ref()) {
            (PresentSource::Ahb, Some(_)) if self.ahb_display.is_some() => {
                cpu_bytes_for_presentation(true, &[])
            }
            (PresentSource::Ahb, Some(view)) => match view.begin_cpu_read() {
                Ok(()) => cpu_bytes_for_presentation(false, view.bytes()),
                Err(e) => {
                    write_line("ERROR", "display", &format!("AHB read window failed: {e}"));
                    &[] as &[u8]
                }
            },
            _ => cpu_bytes_for_presentation(false, done.data.as_slice()),
        };
        let ahb_view = done.ahb.clone();

        let present_t0 = Instant::now();
        let presented = match (source, self.ahb_display.as_mut()) {
            // Path B: hand the GPU-written AHB straight to SurfaceFlinger,
            // no CPU blit, no `ANativeWindow_lock`.
            (PresentSource::Ahb, Some(display)) => {
                let ahb_ptr = ahb_view
                    .as_ref()
                    .map_or(std::ptr::null_mut(), |v| v.ahb_ptr());
                unsafe { display.present_ahb_raw(ahb_ptr, bytes, done.width, done.height) }
            }
            _ => present_frame(target, bytes, done.width, done.height, done.kind),
        };
        let t_present = present_t0.elapsed();
        if let Some(view) = ahb_view.as_ref() {
            view.mark_free();
        }
        match presented {
            Ok(_) => self.last_present_error = None,
            Err(e) => {
                if self.last_present_error.as_deref() != Some(e.as_str()) {
                    write_line("ERROR", "display", &format!("present failed: {e}"));
                    self.last_present_error = Some(e);
                }
            }
        }

        self.frames += 1;
        crate::camera::mark_frame_presented();
        let stored_ahb = if source == PresentSource::Ahb {
            ahb_view
        } else {
            None
        };
        self.last_frame = Some((done.data, done.width, done.height, done.kind, stored_ahb));

        // Per-stage timing diagnostic (all ns → ms). Everything came from the
        // worker via `Done` except `t_present` measured here.
        let pipeline_ms = (done.t_capture_ns
            + done.t_stage_ns
            + done.t_mnn_prepare_ns
            + done.t_mnn_inference_ns
            + done.t_mnn_output_ns
            + t_present.as_nanos() as u64) as f64
            / 1_000_000.0;
        if pipeline_ms > FRAME_BUDGET.as_secs_f64() * 1000.0 {
            write_line(
                "WARN",
                "loop",
                &format!(
                    "frame took {:.1} ms (media_ndk_capture {:.1} / input_stage {:.1} / mnn_prepare {:.1} / mnn_inference {:.1} / mnn_output {:.1} / present {:.1} ms)",
                    pipeline_ms,
                    done.t_capture_ns as f64 / 1_000_000.0,
                    done.t_stage_ns as f64 / 1_000_000.0,
                    done.t_mnn_prepare_ns as f64 / 1_000_000.0,
                    done.t_mnn_inference_ns as f64 / 1_000_000.0,
                    done.t_mnn_output_ns as f64 / 1_000_000.0,
                    t_present.as_nanos() as f64 / 1_000_000.0,
                ),
            );
        }

        // The first frame always reports: a session may end before frame 5,
        // and a black preview is indistinguishable from a healthy one by
        // frame count and size alone.
        if self.frames == 1
            || (self.frames > 0 && self.frames.is_multiple_of(STATS_INTERVAL_FRAMES))
        {
            let (w, h) = self.last_frame.as_ref().map_or((0, 0), |f| (f.1, f.2));
            let content = self
                .last_frame
                .as_ref()
                .map(|(data, _, _, kind, ahb)| {
                    let bytes = ahb.as_ref().map_or(data.as_slice(), |v| v.bytes());
                    match kind {
                        FrameKind::Bgra => frame_stats(bytes),
                        FrameKind::PlanarRgbF32 => {
                            let floats: Vec<f32> = bytes
                                .as_chunks::<4>()
                                .0
                                .iter()
                                .map(|b| f32::from_le_bytes(*b))
                                .collect();
                            planar_rgb_stats(&floats)
                        }
                    }
                })
                .unwrap_or_default();
            if self.frames.is_multiple_of(100) {
                log_build_resources(&format!(
                    "frame {} pending={}",
                    self.frames,
                    self.runner.pending_len()
                ));
            }
            if content.max == 0 && (self.frames == 1 || self.frames.is_multiple_of(100)) {
                let (src, data_len, ahb_len, alpha, head) = self.last_frame.as_ref().map_or(
                    ("none", 0, 0, 0, String::new()),
                    |(data, _, _, _, ahb)| {
                        (
                            if ahb.is_some() { "ahb" } else { "host" },
                            data.len(),
                            ahb.as_ref().map_or(0, |v| v.bytes().len()),
                            alpha_max(data),
                            bgra_word_hex(data, 4),
                        )
                    },
                );
                write_line(
                    "WARN",
                    "stats",
                    &format!(
                        "presented frame is black: source={src} host={data_len}B ahb={ahb_len}B \
                         display={} alpha_max={alpha} first=[{head}]",
                        if self.ahb_display.is_some() {
                            "ahb"
                        } else {
                            "cpu-blit"
                        }
                    ),
                );
            }
            write_line(
                "INFO",
                "stats",
                &format!(
                    "{} frames processed, last {w}x{h}, rgb mean [{:.1},{:.1},{:.1}], max {}, non-black {:.1}%",
                    self.frames,
                    content.mean_r,
                    content.mean_g,
                    content.mean_b,
                    content.max,
                    content.non_black_pct
                ),
            );
        }
    }

    /// Repaint the last good frame when no new result is ready.
    fn repaint_last(&mut self, target: &WindowTarget<'_>) {
        // SurfaceFlinger keeps the last AHB after `setBuffer`; replaying the
        // same transaction on every event-loop turn floods its queue and can
        // block the presenter for seconds, which starves the camera reader.
        if !repaint_allowed(self.ahb_display.is_some()) {
            return;
        }
        let Some((data, w, h, kind, ahb)) = self.last_frame.as_ref() else {
            return;
        };
        // The worker marks its slot busy before the next inference. Reading it
        // now would tear, so leave the surface showing the previous buffer.
        if ahb.as_ref().is_some_and(|v| v.is_busy()) {
            return;
        }
        let (w, h, kind) = (*w, *h, *kind);
        let view = ahb.clone();
        let fallback = data.clone();
        if let Some(view) = view {
            if let Some(display) = self.ahb_display.as_mut() {
                let _ = unsafe { display.present_ahb_raw(view.ahb_ptr(), &[], w, h) };
                return;
            }
            let _ = present_frame(target, view.bytes(), w, h, kind);
        } else {
            let _ = present_frame(target, &fallback, w, h, kind);
        }
    }
}

impl Drop for Preview {
    fn drop(&mut self) {
        crate::clear_pipeline_handle();
    }
}

/// Convert a raw u16 Bayer frame to grayscale BGRA for the debug preview.
pub(crate) fn raw_to_grayscale_bgra(frame: &RawFrame) -> Vec<u8> {
    // This is a debug-only preview path, never the production APK flow: the
    // real path runs the fused ISP and presents packed BGRA. A line here makes
    // an accidental `set_show_raw(true)` visible instead of silently showing a
    // grayscale frame that looks like a broken ISP.
    log::info!(
        "DEBUG raw_to_grayscale_bgra: showing raw {}x{} grayscale (production path is packed ISP BGRA)",
        frame.width,
        frame.height
    );
    write_line(
        "INFO",
        "debug",
        &format!(
            "raw_to_grayscale_bgra DEBUG path active ({}x{}), production uses packed ISP BGRA",
            frame.width, frame.height
        ),
    );
    let w = frame.width as usize;
    let h = frame.height as usize;
    let mut bgra = vec![0u8; w * h * 4];
    let mut min_val = u16::MAX;
    let mut max_val = u16::MIN;
    for &sample in &frame.data {
        min_val = min_val.min(sample);
        max_val = max_val.max(sample);
    }
    let range = (max_val.saturating_sub(min_val)).max(1) as u32;
    for (i, &sample) in frame.data.iter().enumerate() {
        let normalized = ((sample.saturating_sub(min_val)) as u32 * 255) / range;
        let gray = normalized as u8;
        let idx = i * 4;
        bgra[idx] = gray; // B
        bgra[idx + 1] = gray; // G
        bgra[idx + 2] = gray; // R
        bgra[idx + 3] = 255; // A
    }
    bgra
}

/// ISP backend requested at build time.
///
/// `burn` is the default and names the Burn engine, which executes the ISP
/// graph as standard ONNX primitive ops. `mnn` builds name the Vulkan MNN
/// engine, whose runtime libraries are bundled into the APK's
/// `lib/arm64-v8a` by `runtime_libs`; Burn takes precedence when both are
/// enabled. Without either feature the CPU engine is the only choice.
#[cfg(feature = "burn-wgpu")]
const ENGINE_NAME: &str = "burn_wgpu";
#[cfg(all(feature = "burn-vulkan", not(feature = "burn-wgpu")))]
const ENGINE_NAME: &str = "burn_vulkan";
#[cfg(all(
    feature = "burn",
    not(any(feature = "burn-vulkan", feature = "burn-wgpu"))
))]
const ENGINE_NAME: &str = "burn_cpu";
#[cfg(all(feature = "direct_vulkan", not(feature = "burn")))]
const ENGINE_NAME: &str = "direct_vulkan";
#[cfg(all(feature = "mnn", not(any(feature = "burn", feature = "direct_vulkan"))))]
const ENGINE_NAME: &str = "mnn_vulkan";
#[cfg(not(any(feature = "burn", feature = "mnn", feature = "direct_vulkan")))]
const ENGINE_NAME: &str = "cpu";

/// Whether the selected engine can fill `IspFrame::data` with host pixels.
///
/// The direct Vulkan engine only writes into the worker's output
/// `AHardwareBuffer`, so on a device without an AHB presenter the output AHB
/// must stay enabled and the CPU blit reads its mapping. Forcing host output
/// would leave the direct engine without a destination and drop every frame.
fn engine_needs_ahb_output() -> bool {
    cfg!(all(feature = "direct_vulkan", not(feature = "burn")))
}

/// Stop the workers from writing into the output AHB after a presenter miss.
///
/// Host-pixel engines fall back to the CPU blit, so the AHB is dead weight and
/// leaving it on would present a buffer MNN never filled. The direct Vulkan
/// engine has no host-pixel path at all: without the AHB it drops every frame,
/// so the AHB stays enabled and the CPU blit reads its mapping.
fn disable_ahb_output_after_presenter_failure() {
    if engine_needs_ahb_output() {
        write_line(
            "WARN",
            "ahb",
            "keeping AHB output enabled: the direct Vulkan engine has no host-pixel path, \
             so the CPU blit reads the AHB mapping",
        );
    } else {
        crate::ahb_output::force_host_output();
    }
}

/// Log where the loader's `$ORIGIN` actually resolves at runtime.
///
/// `cargo-apk2` bundles libs under `lib/arm64-v8a`, but Android flattens them
/// into a single private `nativeLibraryDir` (typically `lib/arm64`). Reading
/// the mapped path of this cdylib is the only reliable way to tell whether a
/// relative rpath such as `$ORIGIN/lib/arm64-v8a` points somewhere real.
fn log_origin() {
    let mapped = std::fs::read_to_string("/proc/self/maps").unwrap_or_default();
    let origin = mapped
        .lines()
        .filter_map(|line| line.rsplit_once(' ').map(|(_, path)| path))
        .find(|path| path.ends_with("/libsoftisp.so"))
        .and_then(|path| Path::new(path).parent());

    match origin {
        Some(dir) => {
            log::info!("loader $ORIGIN: {}", dir.display());
            let mut libs: Vec<String> = std::fs::read_dir(dir)
                .into_iter()
                .flatten()
                .filter_map(Result::ok)
                .filter_map(|entry| {
                    let name = entry.file_name().to_string_lossy().into_owned();
                    name.ends_with(".so").then_some(name)
                })
                .collect();
            libs.sort();
            log::info!(
                "libs visible in $ORIGIN: {}",
                if libs.is_empty() {
                    "NONE".to_owned()
                } else {
                    libs.join(", ")
                }
            );
        }
        None => log::warn!("could not resolve loader $ORIGIN from /proc/self/maps"),
    }
}

/// Entry point the `NativeActivity` glue spawns on its own thread.
///
/// This symbol has the Rust ABI, not the C one, and may be called again if the
/// activity is recreated.
#[unsafe(no_mangle)]
fn android_main(app: AndroidApp) {
    // The external data directory needs no runtime permission, so it is the
    // guaranteed-writable fallback when /sdcard/download is out of reach.
    let fallback = app.external_data_path();
    // File first: the logger forwards into it, so the path has to be resolved
    // before any record is emitted or the early lines would be dropped.
    crashlog::install(fallback.as_deref());
    init_logger();

    // Register the ISP engines and builtin blocks before anything selects one.
    // The registry starts empty: without this call `select_engine_by_name`
    // matches nothing, and the first frame dies with "no ISP engine matching
    // ...". It is idempotent, so a recreated activity may call it again.
    cam_isp::init();
    #[cfg(feature = "burn")]
    cam_burn::register_factories();

    let sdk = AndroidApp::sdk_version();
    log::info!("softisp camera starting (sdk {sdk}, engine {ENGINE_NAME})");
    if let Some(p) = crashlog::active_path() {
        log::info!("log file: {}", p.display());
    }
    log_origin();
    // Recording why the spec path was skipped turns a silent log-location
    // change into something the user can act on.
    if crashlog::active_path() != Some(Path::new(crashlog::LOG_PATH)) {
        write_line("WARN", "storage", &storage_note(sdk, fallback.as_deref()));
    }

    // Path B needs the `ASurfaceControl_*` entry points. Probe them before the
    // pipeline exists: switching AHB output on and only then finding that no
    // presenter can read the AHB leaves MNN writing into a buffer the screen
    // never shows, which looks exactly like a black frame. The failure is
    // logged at ERROR with every absent symbol named, and output AHB is
    // disabled before the first worker starts.
    let ahb_display_api = match crate::ahb_display::probe() {
        Ok(()) => true,
        Err(e) => {
            write_line(
                "ERROR",
                "ahb",
                &format!(
                    "{e}; AHB output disabled before pipeline start — \
                     presenting through WindowTarget (CPU blit)"
                ),
            );
            disable_ahb_output_after_presenter_failure();
            false
        }
    };

    let mut exit = false;
    // The event loop revisits the window on every iteration; logging an
    // unchanged pointer/geometry each time fills the diagnostic file with
    // noise and hides the frame-level diagnostics.
    let mut last_window_signature = String::new();
    let mut window: Option<NativeWindow> = None;
    // Built once the window reports a size, since the block chain is sized
    // from the preview's output width.
    let mut preview: Option<Preview> = None;
    // Reused WindowTarget across frames so surface buffers are configured
    // only once per window lifetime, not every frame. Recreating it each
    // iteration re-runs set_buffers_geometry and causes the compositor to
    // drop/delay frames, so we keep it stable until the window is replaced.
    let mut target: Option<WindowTarget<'static>> = None;

    while !exit {
        app.poll_events(Some(POLL_TIMEOUT), |event| {
            match event {
                PollEvent::Main(MainEvent::Destroy) => exit = true,
                // A resize or config change re-runs InitWindow on some
                // framework versions and not on others, so all three
                // re-take the window rather than trusting one of them.
                PollEvent::Main(MainEvent::InitWindow { .. })
                | PollEvent::Main(MainEvent::WindowResized { .. })
                | PollEvent::Main(MainEvent::ConfigChanged { .. }) => {
                    if let Some(win) = app.native_window() {
                        // Hand the ANativeWindow to cam-isp so it can render
                        // output into this surface. This is called before any
                        // ISP processing happens, so the window is ready when
                        // the first frame arrives.
                        unsafe { set_native_window(win.ptr().as_ptr() as *mut c_void) };
                        window = Some(win);
                    }
                }
                PollEvent::Main(MainEvent::TerminateWindow { .. }) => {
                    // Drop the surface: release the ANativeWindow ref held by
                    // cam-isp so the surface can be destroyed cleanly.
                    release_native_window();
                    // Drop the cached WindowTarget so its NativeWindow borrow
                    // is released before the window is destroyed by the framework.
                    target = None;
                    window = None;
                }
                PollEvent::Main(MainEvent::InputAvailable) => {
                    // The preview owns the whole surface, so input has no
                    // effect. Drain the queue anyway: leaving events pending
                    // makes Android redeliver this callback every loop.
                    if let Ok(mut events) = app.input_events_iter() {
                        while events.next(|_ev| InputStatus::Handled) {}
                    }
                }
                PollEvent::Wake | PollEvent::Timeout => {}
                _ => {}
            }
        });

        // Diagnostic heartbeat: when frames stop, this line separates a stalled
        // event loop from one that is alive but skipping the render path.
        {
            static LOOP_TICK: AtomicU64 = AtomicU64::new(0);
            let tick = LOOP_TICK.fetch_add(1, Ordering::Relaxed);
            if tick.is_multiple_of(200) {
                write_line(
                    "INFO",
                    "loop",
                    &format!(
                        "loop tick {tick} window={} preview={} target={}",
                        window.is_some(),
                        preview.is_some(),
                        target.is_some()
                    ),
                );
            }
        }

        if crate::pipeline_cancel_requested() {
            write_line(
                "INFO",
                "pipeline",
                "external cancellation: joining workers, releasing camera and exiting",
            );
            if let Some(preview) = preview.as_mut() {
                preview.cancel();
            } else {
                crate::clear_pipeline_handle();
            }
            preview = None;
            target = None;
            window = None;
            release_native_window();
            exit = true;
        }

        if exit {
            break;
        }
        let Some(win) = window.as_ref() else {
            continue;
        };
        // Diagnostic proxy: report that we got an ANativeWindow from the
        // activity glue and what geometry it claims.
        let (w, h) = (win.width() as u32, win.height() as u32);
        let signature = format!("{:p}|{w}x{h}", win.ptr().as_ptr());
        if signature != last_window_signature {
            last_window_signature = signature;
            write_line(
                "WARN",
                "window",
                &format!(
                    "InitWindow callback reached: NativeWindow ptr={:p}",
                    win.ptr().as_ptr()
                ),
            );
            write_line("WARN", "window", &format!("window geometry {w}x{h}"));
        }
        // A freshly created surface reports 0×0 until the activity is laid
        // out. Sizing a block chain to zero pixels divides by zero inside the
        // profile builder, so wait for a real geometry instead.
        if w == 0 || h == 0 {
            static ZERO_GEOMETRY_TICKS: AtomicU64 = AtomicU64::new(0);
            let ticks = ZERO_GEOMETRY_TICKS.fetch_add(1, Ordering::Relaxed);
            if ticks.is_multiple_of(200) {
                write_line(
                    "WARN",
                    "window",
                    &format!("window geometry {w}x{h}; render_once is being skipped"),
                );
            }
            continue;
        }
        if preview.is_none() {
            match Preview::new(ENGINE_NAME, w, h) {
                Ok(p) => {
                    // ISP output by default. `set_show_raw(true)` switches the
                    // workers to grayscale raw Bayer for capture debugging.
                    p.set_show_raw(false);
                    preview = Some(p);
                }
                Err(e) => {
                    write_line("FATAL", "engine", &e);
                    return;
                }
            }
        }
        // Create the WindowTarget once per window lifetime (not every frame).
        // Re-running set_buffers_geometry each iteration forces the compositor
        // to reallocate/reconfigure surface buffers, which causes frame drops
        // and can crash the Vulkan/Gralloc path.
        let target: &mut WindowTarget<'static> = match target.as_mut() {
            Some(t) => t,
            None => {
                let t = WindowTarget::new(win, w as i32, h as i32);
                match t {
                    Ok(t) => {
                        // SAFETY: WindowTarget<'static> borrows `win`
                        // (a &NativeWindow) which lives for the duration of the
                        // activity. NativeWindow is Send+Sync and its pointer
                        // is stable while the window is active.
                        let t = unsafe {
                            std::mem::transmute::<WindowTarget<'_>, WindowTarget<'static>>(t)
                        };

                        // Path B needs the API probed at startup. Creating the
                        // control can still fail (null window, driver quirk);
                        // that failure is loud too and also forces host output.
                        if ahb_display_api {
                            let ahb_display =
                                unsafe { AhbDisplay::new(win.ptr().as_ptr() as *mut c_void) };
                            match ahb_display {
                                Ok(display) => {
                                    // The presenter consumes the AHB on the GPU, so
                                    // workers may write their output straight into it.
                                    let preview = preview.as_mut().unwrap();
                                    preview.ahb_present.store(true, Ordering::Release);
                                    preview.ahb_display = Some(display);
                                }
                                Err(e) => {
                                    write_line(
                                        "ERROR",
                                        "ahb",
                                        &format!(
                                            "AHB display presenter failed: {e}; \
                                             disabling AHB output, CPU blit will present"
                                        ),
                                    );
                                    disable_ahb_output_after_presenter_failure();
                                }
                            }
                        }

                        target.insert(t)
                    }
                    Err(e) => {
                        static TARGET_FAILS: AtomicU64 = AtomicU64::new(0);
                        let fails = TARGET_FAILS.fetch_add(1, Ordering::Relaxed);
                        if fails.is_multiple_of(200) {
                            write_line(
                                "WARN",
                                "window",
                                &format!(
                                    "window target not ready: {e}; render_once is being skipped"
                                ),
                            );
                        }
                        continue;
                    }
                }
            }
        };
        preview.as_mut().unwrap().render_once(target);
    }

    let frames = preview.as_ref().map_or(0, |p| p.frames);
    log::info!("exiting after {frames} frames");
    write_line("INFO", "exit", &format!("processed {frames} frames"));
}

/// Explain, in the log, why the mandated `/sdcard/download` path was skipped.
///
/// Re-probes the spec path so the message reports the live error rather than a
/// guess, and names the concrete grant the user needs.
fn storage_note(sdk: i32, fallback: Option<&Path>) -> String {
    let spec = Path::new(crashlog::LOG_PATH);
    let (access, reason) = probe(spec, false);
    let mut note = match access {
        Access::Writable => format!("{} became writable after startup", spec.display()),
        Access::Denied => {
            let why = reason.unwrap_or_else(|| "unknown reason".into());
            let grant = if sdk >= 30 {
                "grant 'All files access' for com.softisp.camera in Settings"
            } else {
                "grant android.permission.WRITE_EXTERNAL_STORAGE"
            };
            format!(
                "{} unavailable: {why}; the log went to the app's external \
                 directory — {grant} to use this path",
                spec.display()
            )
        }
    };
    if let Some(dir) = fallback {
        note.push_str(&format!(" (fallback: {})", dir.display()));
    }
    note
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ahb_presentation_never_reads_pixels_on_the_cpu() {
        // Opening a CPU read window waits for the GPU fence and used to stall
        // the presenter long enough to kill the camera session.
        let host = [1u8, 2, 3, 4];
        assert!(cpu_bytes_for_presentation(true, &host).is_empty());
        assert_eq!(cpu_bytes_for_presentation(false, &host), &host);
    }

    #[test]
    fn cpu_blit_presentation_uses_real_pixels() {
        // Path B (`ASurfaceControl_createFromWindow`) is missing on some
        // devices; the fallback blit must not be handed an empty slice.
        let pixels = [0x11u8, 0x22, 0x33, 0x44];
        assert_eq!(cpu_bytes_for_presentation(false, &pixels), &pixels);
    }

    #[test]
    fn idle_repaint_is_disabled_for_ahb_display() {
        // SurfaceFlinger retains the last buffer; replaying the transaction
        // only floods its queue. Host-blit presentation still needs repaints.
        assert!(!repaint_allowed(true));
        assert!(repaint_allowed(false));
    }

    #[test]
    fn host_pixels_are_never_shadowed_by_an_ahb_handle() {
        // A worker can hold an output slot while the engine still returned the
        // frame in host memory. Preferring the handle there reads memory MNN
        // never filled, which is how the preview went black.
        assert_eq!(present_source(970 * 1296 * 4, true), PresentSource::Host);
        assert_eq!(present_source(4, false), PresentSource::Host);
    }

    #[test]
    fn only_a_true_zero_copy_frame_presents_from_the_ahb() {
        assert_eq!(present_source(0, true), PresentSource::Ahb);
        assert_eq!(present_source(0, false), PresentSource::Host);
    }

    #[test]
    fn alpha_only_frames_are_not_mistaken_for_empty_ones() {
        // A display shader that writes alpha but no colour leaves RGB at 0.
        // The diagnostic has to say so instead of blaming a missing buffer.
        let mut bgra = vec![0u8; 8];
        bgra[3] = 255;
        bgra[7] = 255;
        assert_eq!(frame_stats(&bgra).max, 0);
        assert_eq!(alpha_max(&bgra), 255);
        assert_eq!(bgra_word_hex(&bgra, 2), "ff000000 ff000000");
    }

    #[test]
    fn packed_words_report_their_real_channels() {
        // BGRA little-endian: b=1 g=2 r=3 a=4 prints as 04030201.
        let px = [1u8, 2, 3, 4];
        assert_eq!(bgra_word_hex(&px, 1), "04030201");
        assert_eq!(alpha_max(&px), 4);
    }

    #[test]
    fn post_ccm_downscale_uses_an_exact_integer_factor() {
        // The factor must divide both RGB edges exactly. (The Resize path now
        // also survives an inexact ratio, but an exact one keeps the declared
        // and computed shapes identical instead of relying on that.)
        let (w, h) = post_ccm_downscale(2320, 1736);
        assert_eq!((w, h), (1160, 868));
        assert_eq!(2320 % 2, 0);
        assert_eq!(1736 % 2, 0);
        let src = 2320.0 / 1736.0;
        let dst = w as f64 / h as f64;
        assert!((src - dst).abs() < 1e-9, "aspect drifted: {src} vs {dst}");
    }

    #[test]
    fn post_ccm_downscale_prefers_the_mildest_factor_that_fits() {
        // 4640x3472 Bayer is 2320x1736 RGB; /2 is the first exact factor that
        // brings it under the cap.
        assert_eq!(post_ccm_downscale(2320, 1736), (1160, 868));
        // 3268x2448 Bayer is 1634x1224 RGB, which already fits -> no resample.
        assert_eq!(post_ccm_downscale(1634, 1224), (0, 0));
    }

    #[test]
    fn post_ccm_downscale_skips_sensors_with_no_exact_factor() {
        // 1921 is prime-ish with the height: no factor brings it under the cap
        // without inventing a size, so the tail stays full-resolution.
        assert_eq!(post_ccm_downscale(4000, 3001), (0, 0));
    }

    #[test]
    fn post_ccm_downscale_is_off_when_the_sensor_already_fits() {
        // Resampling a frame that already fits would cost detail for nothing.
        assert_eq!(post_ccm_downscale(1920, 1080), (0, 0));
        assert_eq!(post_ccm_downscale(1280, 720), (0, 0));
        assert_eq!(post_ccm_downscale(1920, 1920), (0, 0));
    }

    #[test]
    fn post_ccm_downscale_caps_a_tall_frame_by_its_long_edge() {
        // Portrait frame: the cap applies to the longer (vertical) edge.
        // 1940x2592 RGB shares only small factors with the cap, so this stays
        // full-size rather than inventing a geometry.
        assert_eq!(post_ccm_downscale(1940, 2592), (970, 1296));
        let (w, h) = post_ccm_downscale(1940, 2592);
        assert!(w <= super::TAIL_MAX_EDGE && h <= super::TAIL_MAX_EDGE);
    }

    #[test]
    fn sensor_orientation_maps_directly_to_clockwise_rotate_mode() {
        assert_eq!(rotate_mode_from_sensor_orientation(0), 0);
        assert_eq!(rotate_mode_from_sensor_orientation(90), 1);
        assert_eq!(rotate_mode_from_sensor_orientation(180), 2);
        assert_eq!(rotate_mode_from_sensor_orientation(270), 3);
        assert_eq!(rotate_mode_from_sensor_orientation(360), 0);
        assert_eq!(rotate_mode_from_sensor_orientation(-90), 3);
    }
}

#[cfg(test)]
mod frame_stats_tests {
    use super::frame_stats;

    #[test]
    fn black_frame_reports_zeros() {
        // This is the report that makes a black preview visible: every other
        // signal (frame count, size, present()) looks healthy.
        let black = vec![0u8; 4 * 100];
        let s = frame_stats(&black);
        assert_eq!(s.max, 0);
        assert_eq!(s.non_black_pct, 0.0);
        assert_eq!(s.mean_r, 0.0);
    }

    #[test]
    fn bgra_channels_are_read_in_order() {
        // Memory order is B,G,R,A; the summary must not swap red and blue.
        let px = [10u8, 20, 30, 255];
        let s = frame_stats(&px);
        assert_eq!(s.mean_b, 10.0);
        assert_eq!(s.mean_g, 20.0);
        assert_eq!(s.mean_r, 30.0);
        assert_eq!(s.max, 30);
        assert_eq!(s.non_black_pct, 100.0);
    }

    #[test]
    fn short_buffer_is_handled() {
        assert_eq!(frame_stats(&[]).max, 0);
        assert_eq!(frame_stats(&[1, 2]).max, 0);
    }
}

#[cfg(test)]
mod raw_stats_tests {
    use super::raw_stats;

    #[test]
    fn reports_range_and_mean() {
        let s = raw_stats(&[0, 512, 1023]);
        assert_eq!(s.min, 0);
        assert_eq!(s.max, 1023);
        assert!((s.mean - 511.67).abs() < 0.1);
    }

    #[test]
    fn black_capture_is_visible_in_the_numbers() {
        // An unexposed frame is all near-zero; this is what distinguishes
        // "sensor dark" from "ISP crushed it".
        let s = raw_stats(&[1, 2, 0, 3]);
        assert_eq!(s.max, 3);
        assert!(s.mean < 2.0);
    }

    #[test]
    fn empty_is_handled() {
        assert_eq!(raw_stats(&[]).max, 0);
    }
}
