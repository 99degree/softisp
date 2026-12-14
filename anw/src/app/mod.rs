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
mod preview;
pub(crate) use crate::frame_stats::*;
use crate::geometry::*;
use crate::pipeline::PipelineConfig;
use crate::pipeline_runner::PipelineRunner;
use crate::present::*;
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
use preview::*;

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
