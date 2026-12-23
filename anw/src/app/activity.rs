//! NativeActivity entry point and storage diagnostics.

use super::*;
use crate::startup::{self as startup, Phase};

/// Give cubecl a persistent kernel-cache root before any Burn/cubecl
/// initialisation.
///
/// cubecl-environment resolves its cache dir via etcetera:
///     user_cache_dir = choose_base_strategy().cache_dir().join("cubecl")
/// etcetera's Xdg strategy calls `std::env::home_dir()` unconditionally in
/// `Xdg::new()`, so on Android — where HOME is unset —
/// `choose_base_strategy()` errors with "could not locate home directory" and
/// falls back to the temp dir, which is neither writable nor persistent for
/// the app: kernels are re-JIT-compiled on every launch (measured:
/// plan_build ~2.9s).
///
/// Precedence (highest first):
///   1. `SOFTISP_CUBECL_CACHE` (env / `debug.softisp.cubecl_cache`):
///      - unset            -> auto-detect below
///      - "0"/"off"/..."   -> leave the environment untouched (disabled)
///      - any other value  -> used as `XDG_CACHE_HOME` (HOME is set if absent,
///                            because etcetera requires it)
///   2. HOME already set (Termux/shim context) -> respected, nothing changed
///   3. Android app, HOME absent -> set HOME to the app's internal data dir
///      (required by etcetera) and `XDG_CACHE_HOME` to
///      `<internal_data>/cubecl-cache`, both under storage the app owns.
///
/// The chosen directory is created with `create_dir_all` and write-probed
/// (a probe file is created and removed); on failure the old behavior is kept
/// and a warning is logged once.
fn init_cubecl_cache(app: &AndroidApp) {
    let override_dir = crate::runtime_config::CUBECL_CACHE.value();
    let disabled = override_dir.as_deref().is_some_and(|value| {
        matches!(
            value.trim().to_ascii_lowercase().as_str(),
            "0" | "off" | "false" | "no"
        )
    });
    if disabled {
        log::info!("cubecl cache root: disabled (SOFTISP_CUBECL_CACHE=off)");
        return;
    }

    let cache_home = match override_dir.as_deref().filter(|path| !path.is_empty()) {
        Some(path) => std::path::PathBuf::from(path),
        None => {
            // Auto mode.
            if std::env::var("HOME").is_ok() {
                // HOME already set (e.g. Termux/shim): etcetera can locate a
                // cache dir, so leave the environment unchanged.
                log::info!("cubecl cache root: HOME already set, environment unchanged");
                return;
            }
            match app.internal_data_path() {
                Some(internal) => internal.join("cubecl-cache"),
                None => {
                    log::warn!(
                        "cubecl cache: no internal data directory; keeping default cache location"
                    );
                    return;
                }
            }
        }
    };

    let cubecl_root = cache_home.join("cubecl");

    // Create and write-probe the directory before advertising it: on failure
    // keep the old behavior and warn once (nothing in the environment changes).
    if let Err(error) = std::fs::create_dir_all(&cubecl_root) {
        log::warn!(
            "cubecl cache: could not create {}: {error}; keeping default cache location",
            cubecl_root.display()
        );
        return;
    }
    let probe = cubecl_root.join(".cubecl-cache-write-probe");
    match std::fs::File::create(&probe) {
        Ok(_) => {
            let _ = std::fs::remove_file(&probe);
        }
        Err(error) => {
            log::warn!(
                "cubecl cache: {} not writable: {error}; keeping default cache location",
                cubecl_root.display()
            );
            return;
        }
    }

    // etcetera needs HOME for `Xdg::new()` to succeed at all; only set it when
    // absent (Termux/shim already provide one). `XDG_CACHE_HOME` is the actual
    // cache root cubecl-environment uses (it appends "cubecl").
    if std::env::var("HOME").is_err() {
        if let Some(internal) = app.internal_data_path() {
            std::env::set_var("HOME", internal);
        }
    }
    std::env::set_var("XDG_CACHE_HOME", cache_home);
    log::info!("cubecl cache root: {}", cubecl_root.display());
}

/// Entry point the `NativeActivity` glue spawns on its own thread.
///
/// This symbol has the Rust ABI, not the C one, and may be called again if the
/// activity is recreated.
#[unsafe(no_mangle)]
pub(super) fn android_main(app: AndroidApp) {
    // The external data directory needs no runtime permission, so it is the
    // guaranteed-writable fallback when /sdcard/download is out of reach.
    let fallback = app.external_data_path();
    // File first: the logger forwards into it, so the path has to be resolved
    // before any record is emitted or the early lines would be dropped.
    crashlog::install(fallback.as_deref());
    // t0 of the startup timeline: process start, the same origin as the
    // `{elapsed_ms}ms` prefix on every log line.
    startup::mark(Phase::ProcessStart);
    init_logger();
    crate::runtime_config::log_resolved();

    // Persist the wgpu driver pipeline cache across launches: the Adreno
    // SPIR-V -> ISA compile is the expensive part of the first frame, and the
    // app's private directory is the one cache root it is guaranteed to own
    // (the process has no HOME). The engine logs and ignores a failure.
    if let Some(dir) = app.internal_data_path() {
        let cache_dir = dir.join("wgpu-pipeline-cache");
        // The engine writes the cache file into this directory; a missing one
        // makes the save fail silently (the load then starts empty every
        // launch and the SPIR-V -> ISA compile is paid again).
        if let Err(error) = std::fs::create_dir_all(&cache_dir) {
            log::warn!(
                "could not create the pipeline cache dir {}: {error}",
                cache_dir.display()
            );
        }
        std::env::set_var("SOFTISP_PIPELINE_CACHE_DIR", cache_dir);
    }

    // Give cubecl a persistent kernel-cache root before any Burn/cubecl
    // initialisation (cubecl-environment's etcetera-based cache dir errors on
    // Android where HOME is unset and falls back to the non-persistent temp
    // dir, so kernels are re-JIT'd every launch). See init_cubecl_cache.
    init_cubecl_cache(&app);

    // Register the ISP engines and builtin blocks before anything selects one.
    // The registry starts empty: without this call `select_engine_by_name`
    // matches nothing, and the first frame dies with "no ISP engine matching
    // ...". It is idempotent, so a recreated activity may call it again.
    cam_isp::init();
    // The statically linked MNN engine registers here when the `mnn` feature
    // is on (backend extraction C2: `cam_isp::init()` no longer registers it).
    // Re-registration by name is idempotent, so the dynamic path below may
    // still replace these factories when the shim staged libcam_mnn.so.
    #[cfg(feature = "mnn")]
    cam_mnn::register();
    // The statically linked DirectVulkan engine registers here when the
    // `direct_vulkan` feature is on (backend extraction: `cam_isp::init()`
    // no longer registers it). Idempotent like the MNN call above.
    #[cfg(feature = "direct_vulkan")]
    cam_vulkan::register();
    // Every engine library the shim staged registers here (Burn, tract, MNN
    // when present); the runtime then picks one by name.
    crate::engine_loader::register();
    // Engine registration done: every candidate `Preview::new` may probe is
    // now in the registry.
    startup::mark(Phase::EngineRegistered);

    let engine_name = engine_name();
    let sdk = AndroidApp::sdk_version();
    log::info!("softisp camera starting (sdk {sdk}, engine {engine_name})");
    // The core's build stamp: a grabbed log then names the exact changeset the
    // deployed libsoftisp.so came from (shim-debug.sh verify compares it).
    log::info!("softisp git rev: {}", cam_types::version::GIT_REV);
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
    let ahb_display_api = match cam_engine_common::present::probe() {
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
                PollEvent::Main(MainEvent::Destroy) => {
                    write_line("INFO", "event", "Destroy");
                    exit = true
                }
                // A resize or config change re-runs InitWindow on some
                // framework versions and not on others, so all three
                // re-take the window rather than trusting one of them.
                PollEvent::Main(MainEvent::InitWindow { .. })
                | PollEvent::Main(MainEvent::WindowResized { .. })
                | PollEvent::Main(MainEvent::ConfigChanged { .. }) => {
                    write_line("INFO", "event", "InitWindow/WindowResized/ConfigChanged");
                    if let Some(win) = app.native_window() {
                        // Hand the ANativeWindow to cam-isp so it can render
                        // output into this surface. This is called before any
                        // ISP processing happens, so the window is ready when
                        // the first frame arrives.
                        unsafe { set_native_window(win.ptr().as_ptr() as *mut c_void) };
                        window = Some(win);
                        // The window is available: the preview (and the engine
                        // probe it runs) can now be built.
                        startup::mark(Phase::InitWindow);
                    }
                }
                PollEvent::Main(MainEvent::TerminateWindow { .. }) => {
                    write_line("INFO", "event", "TerminateWindow");
                    // Switching away or minimizing tears the pipeline down; the
                    // lazy build below recreates it on the next InitWindow, so
                    // the user does not have to kill the app. `cancel` joins the
                    // workers and releases the camera before the surfaces go.
                    if let Some(mut preview) = preview.take() {
                        preview.cancel();
                    }
                    // Park the surface presenter and drop its window-scoped
                    // state (surface, swapchain, AHB imports, failure latches)
                    // before the window reference below is released. The
                    // presenter holds its own window reference if a wedged
                    // present keeps it from parking in time.
                    #[cfg(feature = "burn-wgpu")]
                    crate::wgpu_present::on_window_terminated();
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
                PollEvent::Main(event) => {
                    // Lifecycle/focus/window events decide whether a relaunch
                    // brings the activity back: log them so a failing `am`
                    // launch can be compared with a working one.
                    let name = match event {
                        MainEvent::GainedFocus => Some("GainedFocus"),
                        MainEvent::LostFocus => Some("LostFocus"),
                        MainEvent::Start => Some("Start"),
                        MainEvent::Resume { .. } => Some("Resume"),
                        MainEvent::Pause => Some("Pause"),
                        MainEvent::Stop => Some("Stop"),
                        MainEvent::RedrawNeeded { .. } => Some("RedrawNeeded"),
                        MainEvent::ContentRectChanged { .. } => Some("ContentRectChanged"),
                        MainEvent::LowMemory => Some("LowMemory"),
                        MainEvent::SaveState { .. } => Some("SaveState"),
                        MainEvent::InsetsChanged { .. } => Some("InsetsChanged"),
                        _ => None,
                    };
                    if let Some(name) = name {
                        write_line("INFO", "event", name);
                    }
                }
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
            #[cfg(feature = "burn-wgpu")]
            crate::wgpu_present::on_window_terminated();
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
            match Preview::new(&engine_name, w, h) {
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
                            match unsafe {
                                cam_engine_common::present::create_layer(
                                    win.ptr().as_ptr() as *mut c_void
                                )
                            } {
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
pub(super) fn storage_note(sdk: i32, fallback: Option<&Path>) -> String {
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
