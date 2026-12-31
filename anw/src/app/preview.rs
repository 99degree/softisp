//! The preview engine, camera and presentation loop. Split out of `app.rs`.

use super::*;
use crate::black_screen_trap::{should_trap, BlackScreenConfig};
use crate::startup::{self as startup, Phase};
use cam_isp::engine::ChainRequest;
use std::time::{SystemTime, UNIX_EPOCH};

/// Whether the AHB sink should present this frame.
///
/// After its first present the swapchain owns the window, and the AHB layer is
/// hidden so only one preview shows. The layer is shown again only once the
/// surface path retires (`surface_failed`): re-showing while the swapchain
/// still owns the window would put two producers on it (audit defect #7).
fn ahb_sink_allowed(surface_owns_window: bool) -> bool {
    !surface_owns_window
}

/// Whether the preview should present this frame itself (CPU blit or Path B)
/// rather than leaving the window to the surface swapchain.
///
/// The preview presents only when the worker did not already submit the frame
/// to the swapchain and the AHB sink is allowed: before the surface takes the
/// window, or once the surface path has retired. The GPU swapchain is deleted,
/// so the surface never owns the window and the AHB/SurfaceControl path always
/// presents when the worker did not.
fn preview_presents(worker_presented: bool, surface_owns_window: bool) -> bool {
    !worker_presented && ahb_sink_allowed(surface_owns_window)
}

/// Whether the black-screen trap may log right now: at most once per second,
/// so a sustained black period prints one line per second instead of spam.
static LAST_BLACK_SCREEN_WARN: AtomicU64 = AtomicU64::new(0);

fn black_screen_warn_due() -> bool {
    let now = SystemTime::now()
        .duration_since(UNIX_EPOCH)
        .map_or(0, |d| d.as_nanos() as u64);
    const NANOS_PER_SEC: u64 = 1_000_000_000;
    let last = LAST_BLACK_SCREEN_WARN.load(Ordering::Relaxed);
    if now.saturating_sub(last) >= NANOS_PER_SEC {
        LAST_BLACK_SCREEN_WARN.store(now, Ordering::Relaxed);
        true
    } else {
        false
    }
}

/// All per-window state, dropped and rebuilt when the window changes.
pub(super) struct Preview {
    /// The pinned ISP workers (one or two; the A0 knob resolves the count).
    /// The runner owns the camera and every engine; this struct only consumes
    /// ordered results and presents them.
    pub(super) runner: PipelineRunner,
    pub(super) config: PipelineConfig,
    /// Shared 3A controller: engine A measures stats and advances it; the
    /// preview reads the current AE/AWB/tone state for the black-screen trap.
    pub(super) controller: Arc<Mutex<IspController>>,
    /// Backend name of the built engine, for the trap's evidence line.
    pub(super) engine_label: &'static str,
    pub(super) last_frame: Option<LastFrame>,
    /// Most recent present() error, so a persistent surface failure is logged
    /// once (and again only when the message changes) instead of per frame.
    pub(super) last_present_error: Option<String>,
    pub(super) frames: u64,
    /// Shared with the workers so the debug raw-grayscale view can be toggled
    /// without restarting the pipeline.
    pub(super) show_raw: Arc<AtomicBool>,
    /// Shared with the workers: whether the presenter consumes an AHB without
    /// a CPU read (Path B). Cleared when the window falls back to a CPU blit.
    pub(super) ahb_present: Arc<AtomicBool>,
    /// Path B (AHB + ASurfaceControl) presenter — avoids the per-pixel CPU
    /// BGRA→RGBA blit in `WindowTarget::present()`. Owned once per window
    /// lifetime; falls back to `WindowTarget::present()` if it fails to open.
    pub(super) ahb_display: Option<cam_engine_common::present::AhbLayer>,
}

/// What a build attempt needs to know about the camera and the window.
struct BuildContext {
    has_raw: bool,
    pipeline_width: u32,
    pipeline_height: u32,
    target_width: u32,
    target_height: u32,
    bayer_pattern: i32,
    rotate_mode: i32,
}

/// A successful [`Preview::build_engines`] result: the per-worker engines,
/// the profile they were built from, and the shared 3A controller.
struct EnginesBuilt {
    engines: Vec<Box<dyn IspEngine>>,
    profile: PipelineProfile,
    controller: Arc<Mutex<IspController>>,
}

/// The default post-CCM tail extent: display-fitted, for every engine.
///
/// The surface aspect-fits the (possibly rotated) frame into the window, so
/// anything above that fit is invisible; the RGB tail runs at that fit instead
/// of the demosaic RGB size. The same rule applies to every engine (A3a):
/// Burn's `detect_kind` accepts the tail-downscale block, so Burn runs the
/// same display-fitted tail the other engines run instead of scaling at
/// presentation, and the presented extent and the output AHB follow it.
fn display_fitted_tail_extent(
    tail_w: u32,
    tail_h: u32,
    window: (u32, u32),
    rotate: i32,
) -> (u32, u32) {
    let edge_cap = display_fitted_edge(tail_w, tail_h, window, rotate)
        .map_or(TAIL_MAX_EDGE, |edge| edge.min(TAIL_MAX_EDGE));
    post_ccm_downscale(tail_w, tail_h, edge_cap)
}

impl Preview {
    /// Build the pipeline engines for `engine_name`: one per worker. `workers`
    /// is the count resolved by [`crate::runtime_config::pipeline_workers`]
    /// (the A0 knob): one engine for a single-worker run, two for the default
    /// A/B stats pair.
    ///
    /// Returns the engines and the profile they were built from. An error
    /// means this engine cannot run the pipeline, so the caller tries the
    /// next one.
    fn build_engines(
        engine_name: &str,
        ctx: &BuildContext,
        workers: usize,
    ) -> Result<EnginesBuilt, String> {
        let mut engine: Box<dyn IspEngine> = select_engine_by_name(engine_name)
            .or_else(cam_isp::engine::select_engine)
            .ok_or_else(|| format!("no ISP engine matching '{engine_name}'"))?;
        // Direct Vulkan and the CPU engine are backend test engines. Reaching
        // one here means every real engine failed to register or build, which
        // a normal run must never hide.
        assert!(
            !crate::engine_loader::is_test_only_engine(engine.backend_name())
                || crate::engine_loader::is_test_only_engine(engine_name),
            "fell back to the test-only engine '{}' (requested '{engine_name}')",
            engine.backend_name()
        );
        log::info!("ISP engine: {}", engine.backend_name());

        // FUSED is the canonical default for every engine; it is demoted only
        // when the camera or the engine cannot run it (see `default_profile`).
        let (mut profile, demotion) = default_profile(engine.backend_name(), ctx.has_raw);
        match demotion {
            Some(reason) => log::info!(
                "profile default {} for {}: demoted from FUSED ({reason})",
                profile.label,
                engine.backend_name()
            ),
            None => log::info!(
                "profile default {} for {} (RAW Bayer fused isp.* opset)",
                profile.label,
                engine.backend_name()
            ),
        }
        // Runtime override: /sdcard/download/softisp-profile first, then
        // SOFTISP_PROFILE (env) or debug.softisp.profile (property). An engine
        // that cannot execute the requested chain keeps its default instead of
        // building a graph it will fail to run.
        if let Some(requested) = configured_profile() {
            let (resolved, rejected) =
                apply_override(profile, engine.backend_name(), Some(requested.profile));
            if rejected.is_some() {
                log::warn!(
                    "ignoring {} profile from {}: the {} engine cannot run it; keeping {}",
                    requested.name,
                    requested.source,
                    engine.backend_name(),
                    resolved.label
                );
            } else {
                log::info!(
                    "profile override from {}: {} (was {})",
                    requested.source,
                    resolved.label,
                    profile.label
                );
            }
            profile = resolved;
        }
        // LITE declares the packed32 gpu_split head
        // (PipelineProfile::use_gpu_split_head): graph input is packed INT32
        // [1,1,H,W/2] handed over verbatim, the GPU splits each word into two
        // int32 lanes (BitwiseAnd/BitShift), then Cast/Div/Concat/Conv/Sub
        // produce [1,4,H/2,W/2] F32 identical to the host-split primitive
        // form. Replaces force_input16 (host F32 widening) for the tract path.
        // The profile const owns the declaration — no runtime patch needed here.
        // TODO(engine-seams): use_gpu_split_head is set by the LITE profile const for all graph
        // engines (profile/mod.rs:334), no longer patched per engine here; the tract path still
        // builds LITE explicitly. Extend to mnn (and any other graph engine) before mnn can run
        // LITE post-flip; cpu ignores the flag (no graph). See docs/isp/20261219-engine-profile-matrix.md
        profile.rotate_mode = ctx.rotate_mode;

        // The session used for the capability probe is the one we capture from.
        // Opening a second session would fail — a camera device allows a
        // single active client — and the failure was silently discarded, which
        // left the preview with no frame source at all.

        // Shrink the RGB tail (tone, EE, bilateral, sharpen, display) after
        // CCM. The display tensor dominates GPU memory: at 5 Mpx it is 77 MB
        // (fp32) or 38 MB (fp16) per session, and the whole cosmetic chain runs
        // on it. Downscaling here keeps demosaic full resolution — Bayer is a
        // quarter the elements — while making everything downstream cheaper.
        // Expressed in *RGB* coordinates: demosaic halves both edges, so the
        // frame entering the tail is already half the sensor's size.
        //
        // The cap is display-fitting by default: the surface aspect-fits the
        // frame into the window, so anything above that fit is invisible. An
        // explicit `WxH` override (env or marker file) exercises a geometry on
        // device without a rebuild.
        let tail_w = (ctx.pipeline_width / 2).max(2);
        let tail_h = (ctx.pipeline_height / 2).max(2);
        profile.post_ccm_downscale = if !TAIL_DOWNSCALE_ENABLED {
            (0, 0)
        } else if let Some((ow, oh)) = tail_downscale_override() {
            if ow < tail_w || oh < tail_h {
                log::info!("post-CCM downscale override: {tail_w}x{tail_h} -> {ow}x{oh}");
                (ow, oh)
            } else {
                log::warn!(
                    "tail-downscale override {ow}x{oh} is not smaller than {tail_w}x{tail_h}"
                );
                (0, 0)
            }
        } else {
            display_fitted_tail_extent(
                tail_w,
                tail_h,
                (ctx.target_width, ctx.target_height),
                ctx.rotate_mode,
            )
        };
        if profile.post_ccm_downscale != (0, 0) {
            log::info!(
                "post-CCM downscale: {}x{} -> {}x{}",
                ctx.pipeline_width,
                ctx.pipeline_height,
                profile.post_ccm_downscale.0,
                profile.post_ccm_downscale.1
            );
        }

        // The *graph* must be built for the same output format the engine is
        // told to expect. `profile.output_format` decides whether DisplayBlock
        // emits a Conv(1x1) permutation or the convolution-free Pow+Clip path;
        // `params.output_format` decides how the engine decodes what comes back.
        // Letting the two disagree is silent: the graph emits `[1,4,H,W]`
        // B,G,R,A planes in 0..255, the engine decodes them as `[1,3,H,W]` f32
        // in 0..1, and every pixel lands 8x too large in the wrong channel.
        profile.output_format = crate::pipeline::OUTPUT_FORMAT;

        // The display word pattern is baked into the graph at build time too
        // (the display stage's packed-word pack selects its byte order from
        // it); the engines transport the words unchanged, so there is no
        // engine-side counterpart to keep in agreement. Resolved from
        // /sdcard/download/softisp-display-format or SOFTISP_DISPLAY_FORMAT;
        // the default Bgra is the layout every engine emitted before the
        // pattern existed.
        profile.display_pattern = configured_pattern();
        log::info!(
            "display output pattern: {} (baked into the graph's display pack)",
            profile.display_pattern.name()
        );

        // One 3A controller for all workers. Engine A measures stats and
        // advances it; engine B (when built) skips the GPU->host readback and
        // consumes the same tuned AWB/CCM/tone state on the next frame.
        let shared_controller = Arc::new(Mutex::new(IspController::new()));

        // C5: build one ChainRequest per engine from the same profile. The
        // descriptor carries the same mutated profile the core used to hand
        // the chain builder, so every engine sees identical inputs.
        let build_req = ChainRequest {
            profile,
            width: ctx.pipeline_width,
            height: ctx.pipeline_height,
            bayer_pattern: ctx.bayer_pattern,
            output_format: crate::pipeline::OUTPUT_FORMAT,
            opset_version: 21,
        };

        // Tell the engine whether the chain divides by `sensor_max` up front.
        // With `normalize_at_display` there is no NormalizeBlock, so the graph
        // stays in raw sensor counts and the engine scales the display weights
        // and the clamp bounds itself.
        engine.set_normalizes_at_input(!profile.normalize_at_display);
        engine.share_controller(&shared_controller);
        engine.set_stats_enabled(true);

        log_build_resources("engine A build start");
        engine
            .build_from(build_req)
            .map_err(|e| format!("engine.build_from failed: {e}"))?;
        log_build_resources("engine A build done");

        // Compile the graph's kernels now, during engine build, instead of
        // stalling the first camera frame. On by default; opt out with
        // SOFTISP_BURN_WARM_UP=0 to trade a smooth first frame for a faster
        // launch.
        let warm_up = crate::runtime_config::burn_warm_up();
        if warm_up {
            engine.warm_up(ctx.pipeline_width, ctx.pipeline_height);
        }
        let mut engines = vec![engine];

        // The second engine (and its identical chain) exists only when the
        // knob asks for more than one worker.
        if workers > 1 {
            let mut engine_b: Box<dyn IspEngine> = select_engine_by_name(engine_name)
                .or_else(cam_isp::engine::select_engine)
                .ok_or_else(|| format!("no ISP engine matching '{engine_name}'"))?;
            engine_b.set_normalizes_at_input(!profile.normalize_at_display);
            engine_b.share_controller(&shared_controller);
            engine_b.set_stats_enabled(false);
            log_build_resources("engine B build start");
            engine_b
                .build_from(build_req)
                .map_err(|e| format!("engine.build_from failed: {e}"))?;
            log_build_resources("engine B build done");
            // Warm B too: its stream is separate, and a cold first B frame
            // would stall the ping-pong right after A's warm frame. Warm-up
            // telemetry is suppressed per engine, so neither frame pollutes
            // the timing lines.
            if warm_up {
                engine_b.warm_up(ctx.pipeline_width, ctx.pipeline_height);
            }
            engines.push(engine_b);
        }

        Ok(EnginesBuilt {
            engines,
            profile,
            controller: shared_controller,
        })
    }
}

impl Preview {
    /// Build an engine and its block chain for `target_width` pixels wide.
    ///
    /// `engine_name` is resolved at runtime against the registered engines
    /// ([`cam_isp::engine::select_engine_by_name`]): `"burn"`, `"tract"`,
    /// `"mnn"`, `"cpu"` or `"auto"`. If the preferred engine cannot build the
    /// pipeline, the next one by priority is tried.
    pub(super) fn new(
        engine_name: &str,
        target_width: u32,
        target_height: u32,
    ) -> Result<Self, String> {
        // Engine candidates, best first: the requested one, then every
        // registered engine by priority. A high-priority engine that fails to
        // build the pipeline falls through to the next.
        // Cold-start attribution: the probe instantiates every registered
        // factory; time the window (docs/isp/20261221-engine-probe-cost.md §2d).
        let probe_t0 = Instant::now();
        let candidates = crate::engine_loader::candidate_names(engine_name);
        log::info!(
            "engine probe: {} candidates in {} ms",
            candidates.len(),
            probe_t0.elapsed().as_millis()
        );
        startup::mark(Phase::EngineProbe);
        if candidates.is_empty() {
            return Err("no ISP engine registered".to_string());
        }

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
                // Camera open (capability probe): the first frame source is ready.
                startup::mark(Phase::CameraOpen);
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

        // Build the pipeline for the *camera sensor* dimensions, not the
        // window dimensions.  The engine must process frames exactly as the
        // camera produces them; WindowTarget::present() scales the output to
        // fit the surface via nearest-neighbour blit.
        let pipeline_width = sensor_width.max(1);
        let pipeline_height = sensor_height.max(1);

        // Camera2 reports the clockwise rotation needed for an upright image
        // in the device's native orientation. RotateBlock's 1/2/3 modes use
        // the same convention, so the metadata maps straight through.
        let rotate_mode = rotate_mode_from_sensor_orientation(sensor_orientation);
        log::info!(
            "sensor_orientation={}, pipeline rotate_mode={}",
            sensor_orientation,
            rotate_mode
        );

        let context = BuildContext {
            has_raw,
            pipeline_width,
            pipeline_height,
            target_width,
            target_height,
            bayer_pattern,
            rotate_mode,
        };
        // Resolved once per pipeline build (the A0 knob): one engine for a
        // single-worker run, two for the default A/B stats pair.
        let workers = crate::runtime_config::pipeline_workers();
        let mut built = None;
        for name in &candidates {
            match Self::build_engines(name, &context, workers) {
                Ok(result) => {
                    built = Some(result);
                    break;
                }
                Err(error) => {
                    log::warn!("engine '{name}' failed ({error}); trying the next one")
                }
            }
        }
        let Some(EnginesBuilt {
            engines,
            profile,
            controller,
        }) = built
        else {
            return Err(format!(
                "no ISP engine could build the pipeline (tried {})",
                candidates.join(", ")
            ));
        };
        let worker_count = engines.len();

        // One worker per engine: with two, the interpreters can enter
        // `runSession` concurrently, so camera capture and staging for frame
        // N+1 overlap inference on frame N. A single-worker run (the A0 knob)
        // serializes capture, inference and handoff on one stream — the
        // queue-wait A/B baseline. `PipelineRunner` owns every engine and the
        // camera; this struct only presents ordered results.
        let show_raw = Arc::new(AtomicBool::new(false));
        let config = PipelineConfig {
            sensor_max,
            black_level,
            bayer_pattern,
            input_geometry: Some((pipeline_width, pipeline_height)),
        };
        let engine_label = engines[0].backend_name();
        let runner = PipelineRunner::new(session, engines, config, Arc::clone(&show_raw));
        crate::set_pipeline_handle(runner.handle());
        let ahb_present = runner.ahb_present();

        log::info!(
            "pipeline built: profile {} with {} at {}x{}px{} ({} ISP workers)",
            profile.label,
            engine_label,
            pipeline_width,
            pipeline_height,
            match profile.post_ccm_downscale {
                (0, 0) => String::new(),
                (w, h) => format!(", RGB tail {w}x{h}"),
            },
            worker_count
        );
        // Plan/build done: all engines and the block chain are constructed.
        startup::mark(Phase::PlanBuild);

        Ok(Self {
            runner,
            config,
            controller,
            engine_label,
            last_frame: None,
            last_present_error: None,
            frames: 0,
            show_raw,
            ahb_present,
            ahb_display: None,
        })
    }

    /// Switch between the debug raw-grayscale view and the ISP output.
    pub(super) fn set_show_raw(&self, value: bool) {
        self.show_raw.store(value, Ordering::Relaxed);
        self.runner.set_show_raw(value);
    }

    /// Stop workers and release camera/engine resources before the runner drops.
    pub(super) fn cancel(&mut self) {
        self.runner.cancel();
        crate::clear_pipeline_handle();
    }

    /// Open the camera on first use, and remember what the sensor reported.
    ///
    /// Retries on every call until it succeeds, so a transient camera
    /// open failure (e.g. sensor still initializing) doesn't leave the
    /// preview blank forever.
    pub(super) fn ensure_camera(&mut self) {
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
                    // The graph was built from the geometry probed at startup;
                    // a later open must not move the synthetic frame size off it.
                    input_geometry: self.config.input_geometry,
                };
                log::info!(
                    "camera open (raw={raw}, sensor_max={})",
                    self.config.sensor_max
                );
                self.runner.set_camera(s);
                startup::mark(Phase::CameraOpen);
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
    /// Capture and inference run on the workers owned by `runner`. This
    /// method never blocks on the camera and never touches the surface from a
    /// worker thread.
    pub(super) fn render_once(&mut self, target: &WindowTarget<'_>) {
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
        let Some(mut done) = self.runner.poll() else {
            self.repaint_last(target);
            return;
        };

        if let Some(e) = done.error {
            write_line("ERROR", "isp", &format!("process failed: {e}"));
            self.repaint_last(target);
            return;
        }

        // The worker dropped this frame's AHB handoff: the engine's deferred
        // display pack wait exceeded its bound, so the AHB write may not have
        // completed and the frame carries no pixels (no host data, no AHB,
        // lease released). Present nothing — the screen keeps the last
        // SurfaceFlinger-latched buffer and `last_frame` stays the last good
        // frame, so the next idle turn repaints it instead of tearing in an
        // unfinished frame.
        if done.ahb_dropped {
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
        // Clone the view for the byte access and the repaint cache; the lease
        // travels separately so the preview releases exactly the frame it
        // presented instead of inferring ownership from `Done.ahb`.
        let ahb_view = done.ahb.as_ref().map(|frame| frame.view.clone());
        // The AHB mapping's rows are gralloc-padded, so an AHB source travels
        // with its row stride; every other source is tightly packed.
        // `read_window` records that the preview locked the mapping, so it
        // closes exactly the window it opened (audit defect #10).
        let mut read_window = false;
        let (bytes, src_stride) = match (source, ahb_view.as_ref()) {
            (PresentSource::Ahb, Some(_)) if self.ahb_display.is_some() => {
                (cpu_bytes_for_presentation(true, &[]), None)
            }
            (PresentSource::Ahb, Some(view)) => {
                match view.begin_cpu_read(crate::ahb_output::MAP_OWNER_PREVIEW) {
                    Ok(()) => {
                        read_window = true;
                        let (pixels, stride) = view.pixels();
                        (cpu_bytes_for_presentation(false, pixels), Some(stride))
                    }
                    Err(e) => {
                        write_line("ERROR", "display", &format!("AHB read window failed: {e}"));
                        (&[] as &[u8], None)
                    }
                }
            }
            _ => (
                cpu_bytes_for_presentation(false, done.data.as_slice()),
                None,
            ),
        };
        // Lease invariant: `Done.ahb`'s lease is taken here and released exactly
        // once on every path out of this function. There is no `return` between
        // this point and the release below, `AhbLease::Drop` covers any scope
        // exit that drops it without an explicit release, and Path B hands the
        // lease to `present` inside `PresentFrame` (which always completes it,
        // even on error).
        let mut ahb_lease = done.ahb.take().map(|frame| frame.lease);

        let present_t0 = Instant::now();
        // The swapchain owns the window after its first successful present.
        // From then on the AHB layer is hidden so only one preview is visible;
        // once the surface path retires (fails) the AHB layer is shown again.
        // Re-showing while the swapchain still owns the window would put two
        // producers on it, so the re-show is gated on surface retirement, not
        // on the submit-based stall clock (audit defect #7).
        let surface_owns = window_owned_by_surface();
        let presented: Result<cam_engine_common::present::Presented, String> =
            if !preview_presents(done.presented, surface_owns) {
                // The worker already presented it through the swapchain, or the
                // swapchain owns the window and the surface path is healthy:
                // keep the AHB layer hidden.
                if let Some(display) = self.ahb_display.as_mut() {
                    if let Err(e) = display.hide() {
                        write_line("WARN", "display", &format!("AHB layer hide failed: {e}"));
                    }
                }
                Ok(Default::default())
            } else {
                // The surface path never took the window (no swapchain), so the
                // preview presents through the AHB/SurfaceControl layer itself.
                match (source, self.ahb_display.as_mut()) {
                    // Path B: hand the GPU-written AHB straight to SurfaceFlinger,
                    // no CPU blit, no `ANativeWindow_lock`.
                    (PresentSource::Ahb, Some(display)) => match ahb_view.as_ref() {
                        Some(view) => {
                            // The slot's binding carries the presentable
                            // pointer, extent and acquire fence; the lease rides
                            // along and becomes the compositor release context.
                            let binding = view.binding();
                            unsafe {
                                cam_engine_common::present::present(
                                    display,
                                    cam_engine_common::present::PresentFrame {
                                        binding: &binding,
                                        lease: ahb_lease.take(),
                                    },
                                )
                            }
                        }
                        None => Ok(Default::default()),
                    },
                    _ => present_frame_strided(
                        target,
                        bytes,
                        src_stride,
                        done.width,
                        done.height,
                        done.kind,
                    )
                    .map(|bytes| cam_engine_common::present::Presented { bytes }),
                }
            };
        let t_present = present_t0.elapsed();
        // Any lease not handed to `present` is released here: the CPU blit and
        // hidden-layer paths never give it to the compositor. A lease `present`
        // took is completed by the release callback (or by the layer's drain).
        if let Some(lease) = ahb_lease.take() {
            lease.release();
        }
        let is_first_frame = self.frames == 0;
        // A zero-byte `Presented` means the frame was not shown (AHB layer
        // hidden, or the surface dropped it): it is not "presented" (audit
        // defect #13).
        let shown = presented_ok(&presented);
        match presented {
            Ok(_) => {
                self.last_present_error = None;
                if is_first_frame {
                    startup::mark(Phase::FirstPresent);
                }
            }
            Err(e) => {
                if self.last_present_error.as_deref() != Some(e.as_str()) {
                    write_line("ERROR", "display", &format!("present failed: {e}"));
                    self.last_present_error = Some(e);
                }
            }
        }

        self.frames += 1;
        crate::camera::mark_frame_presented();
        if is_first_frame && shown {
            startup::mark(Phase::FirstFrameShown);
            startup::report_once();
        }
        let stored_ahb = if source == PresentSource::Ahb {
            // The stored view outlives the read window closed below; repaint
            // opens its own window before reading.
            ahb_view.clone()
        } else {
            None
        };
        self.last_frame = Some((done.data, done.width, done.height, done.kind, stored_ahb));

        // Per-stage timing diagnostic (all ns → ms). Everything came from the
        // worker via `Done` except `t_present` measured here. The `t_mnn_*`
        // fields on `Done` are historical names; they carry the engine's
        // generic prepare / inference / output (post) durations regardless of
        // which engine is selected (tract is the production engine).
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
                    "frame took {:.1} ms (media_ndk_capture {:.1} / input_stage {:.1} / prepare {:.1} / inference {:.1} / post {:.1} / present {:.1} ms)",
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
            // A zero-copy AHB frame has no host mapping (the worker unlocked it
            // for the GPU write and the presenter owns the lease), so there are
            // no bytes to summarize: that is "unmeasured", not "black". Only a
            // frame with readable pixels can prove the output black.
            let (content, measured) = self
                .last_frame
                .as_ref()
                .map(|(data, _, _, kind, ahb)| {
                    let bytes = ahb.as_ref().map_or(data.as_slice(), |v| v.bytes());
                    let content = match kind {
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
                    };
                    (content, !bytes.is_empty())
                })
                .unwrap_or_default();
            if self.frames.is_multiple_of(100) {
                log_build_resources(&format!(
                    "frame {} pending={}",
                    self.frames,
                    self.runner.pending_len()
                ));
            }
            if content.max == 0 && measured && (self.frames <= 30 || self.frames.is_multiple_of(10))
            {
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
                        "worker {} presented a black frame: source={src} host={data_len}B ahb={ahb_len}B \
                         display={} alpha_max={alpha} first=[{head}]",
                        done.worker,
                        if self.ahb_display.is_some() {
                            "ahb"
                        } else {
                            "cpu-blit"
                        }
                    ),
                );
            }
            // Black-screen trap: the input mean comes from the worker's raw
            // stats (zero extra cost) and the output means are in `content`
            // above. A lit input with a black output is a contradiction worth
            // a loud, throttled diagnostic with the full AE/AWB/tone context.
            // Rate-limited to once per second. Only a MEASURED output can
            // prove the screen black: an unmeasured zero-copy AHB frame
            // reports zero means without reading any pixels.
            let cfg = BlackScreenConfig::from_flags();
            if measured
                && should_trap(
                    done.raw.mean,
                    (content.mean_r, content.mean_g, content.mean_b),
                    &cfg,
                )
                && black_screen_warn_due()
            {
                let controller = self
                    .controller
                    .lock()
                    .unwrap_or_else(|poisoned| poisoned.into_inner());
                let awb = controller.get_awb_gains();
                let ccm = controller.get_ccm();
                let ae_gain = controller.get_effective_exposure_gain();
                let exposure_gain = controller.exposure_gain;
                let brightness = controller.get_brightness();
                let contrast = controller.tone_contrast;
                let gamma = controller.tone_gamma;
                let highlight_ratio = controller.highlight_ratio;
                drop(controller);
                write_line(
                    "WARN",
                    "black_screen",
                    &format!(
                        "black-screen trap: seq={} engine={} input_mean={:.1} output_r={:.1} output_g={:.1} output_b={:.1} \
                         ae_gain={:.2} exp_gain={:.2} awb=[{:.2},{:.2},{:.2}] \
                         ccm=[{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2},{:.2}] \
                         tone=[contrast={:.2} brightness={:.2} gamma={:.2}] highlight_ratio={:.2}",
                        done.seq,
                        self.engine_label,
                        done.raw.mean,
                        content.mean_r,
                        content.mean_g,
                        content.mean_b,
                        ae_gain,
                        exposure_gain,
                        awb[0],
                        awb[1],
                        awb[2],
                        ccm[0],
                        ccm[1],
                        ccm[2],
                        ccm[3],
                        ccm[4],
                        ccm[5],
                        ccm[6],
                        ccm[7],
                        ccm[8],
                        contrast,
                        brightness,
                        gamma,
                        highlight_ratio,
                    ),
                );
                // Stash the frame via the existing debug-capture mechanism
                // (best-effort: arms the next presented frame for capture;
                // no behavior change in builds without a capture consumer).
                crate::debug_capture::arm(1);
            }
            write_line(
                "INFO",
                "stats",
                &format!(
                    "worker {} {} frames processed, last {w}x{h}, rgb mean [{:.1},{:.1},{:.1}], max {}, non-black {:.1}%{}",
                    done.worker,
                    self.frames,
                    content.mean_r,
                    content.mean_g,
                    content.mean_b,
                    content.max,
                    content.non_black_pct,
                    if measured {
                        ""
                    } else {
                        " (zero-copy AHB: content unmeasured)"
                    }
                ),
            );
        }

        // The preview's read window ends with the frame, after the stats that
        // also read the mapping. Closing it means the worker's next relock is
        // an ordinary handoff instead of a forced takeover of a window the
        // preview still claims to own (audit defect #10).
        let read_close = if read_window {
            ahb_view
                .as_ref()
                .map(|view| view.end_cpu_read(crate::ahb_output::MAP_OWNER_PREVIEW))
        } else {
            None
        };
        if let Some(Err(e)) = read_close {
            write_line(
                "WARN",
                "display",
                &format!("AHB read window close failed: {e}"),
            );
        }
    }

    /// Repaint the last good frame when no new result is ready.
    pub(super) fn repaint_last(&mut self, target: &WindowTarget<'_>) {
        // Once the surface swapchain has presented, it owns the window's
        // buffer queue and locking the window from here fails.
        if window_owned_by_surface() {
            return;
        }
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
        if let Some(view) = view {
            if let Some(display) = self.ahb_display.as_mut() {
                let binding = view.binding();
                let _ = unsafe {
                    cam_engine_common::present::present(
                        display,
                        cam_engine_common::present::PresentFrame {
                            binding: &binding,
                            lease: None,
                        },
                    )
                };
                return;
            }
            // The repaint reads the mapping like any other consumer: own the
            // read window for exactly the blit (audit defect #10).
            if view
                .begin_cpu_read(crate::ahb_output::MAP_OWNER_PREVIEW)
                .is_err()
            {
                return;
            }
            let (pixels, stride) = view.pixels();
            let _ = present_frame_strided(target, pixels, Some(stride), w, h, kind);
            let _ = view.end_cpu_read(crate::ahb_output::MAP_OWNER_PREVIEW);
        } else {
            // Present in place: `data` borrows only `self.last_frame`, which is
            // disjoint from the `ahb_display` borrow above, and nothing mutates
            // `self` here — a clone would copy ~5 MB on every idle repaint.
            let _ = present_frame(target, data, w, h, kind);
        }
    }
}
impl Drop for Preview {
    fn drop(&mut self) {
        crate::clear_pipeline_handle();
    }
}

/// Explicit tail-downscale target, `WxH`.
///
/// `SOFTISP_TAIL_DOWNSCALE` or the contents of
/// `/sdcard/download/softisp-tail-downscale` (e.g. `648x485`) override the
/// display-fitted default, so a geometry can be exercised on device without a
/// rebuild. An unparseable value is ignored with a warning.
fn tail_downscale_override() -> Option<(u32, u32)> {
    let text = match std::env::var("SOFTISP_TAIL_DOWNSCALE") {
        Ok(value) => value,
        Err(_) => std::fs::read_to_string("/sdcard/download/softisp-tail-downscale").ok()?,
    };
    let text = text.trim();
    if text.is_empty() {
        return None;
    }
    let parsed = text
        .split_once(['x', 'X'])
        .and_then(|(w, h)| Some((w.trim().parse::<u32>().ok()?, h.trim().parse::<u32>().ok()?)))
        .filter(|(w, h)| *w >= 2 && *h >= 2);
    if parsed.is_none() {
        log::warn!("ignoring tail-downscale override '{text}' (expected WxH)");
    }
    parsed
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ahb_sink_yields_to_the_surface_until_it_stalls() {
        // The swapchain presenter is deleted: the surface never owns the
        // window, so the AHB/SurfaceControl layer is the only sink whenever
        // the surface does not own the window.
        assert!(ahb_sink_allowed(false));
        // `surface_owns_window == true` is now unreachable (no swapchain), but
        // the sink correctly yields the window to it if it ever did.
        assert!(!ahb_sink_allowed(true));
    }

    #[test]
    fn preview_presents_follows_the_window_ownership_table() {
        // `preview_presents` decides whether the preview itself presents (true)
        // or skips (false). worker_presented, surface_owns_window => presents.
        assert_eq!(preview_presents(false, false), true); // cold start: preview presents
        assert_eq!(preview_presents(false, true), false); // surface owns: skip
        assert_eq!(preview_presents(true, false), false); // worker presented: skip
        assert_eq!(preview_presents(true, true), false); // worker presented: skip
    }

    /// A3a: the tail extent follows the display fit, for every engine. The
    /// helper takes no engine argument — Burn included since `detect_kind`
    /// accepts the tail downscale — and the extent it returns is what the
    /// presented frame and the output AHB latch.
    #[test]
    fn tail_extent_is_display_fitted_for_every_engine() {
        // The device geometry: 2592x1940 capture, 1296x970 demosaic RGB, a
        // 600x800 window, the sensor rotated a quarter turn for upright
        // display. The relaxed rule aspect-fits the longest edge to the fit
        // (the mildest downscale under it, any ratio) — AdaptiveDownscaleBlock
        // carries the non-integer scale (its `out_dims` reproduces MNN's
        // `floor(scale * input)`), so no exact-factor constraint applies.
        let extent = display_fitted_tail_extent(1296, 970, (600, 800), 1);
        assert_eq!(extent, (800, 599));
        assert_ne!(extent, (1296, 970), "not the full capture tail");
        // The presented extent is the rotated tail; the presenter scales it to
        // fit the window and never crops, so it must not exceed the window.
        let presented = (extent.1, extent.0);
        assert!(presented.0 <= 600 && presented.1 <= 800);

        // The same frame shown unrotated: the fit is 600 on the long edge, so
        // the tail aspect-fits to it. (The old exact-factor rule left this at
        // (0, 0) — 1296/2 = 648 > 600 and no exact divisor reaches the fit —
        // which is why rotation used to make the input and output resolutions
        // differ; now every mismatch downscales.)
        assert_eq!(
            display_fitted_tail_extent(1296, 970, (600, 800), 0),
            (600, 449)
        );

        // A portrait sensor reports the RGB frame already upright: the cap
        // applies to the long edge the same way.
        assert_eq!(
            display_fitted_tail_extent(970, 1296, (600, 800), 0),
            (599, 800)
        );

        // A window at least as large as the tail needs no downscale at all.
        assert_eq!(
            display_fitted_tail_extent(1296, 970, (1296, 970), 0),
            (0, 0)
        );
    }
}
