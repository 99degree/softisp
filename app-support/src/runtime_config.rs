//! App-level runtime flags.
//!
//! Each flag resolves through [`cam_types::runtime_config::Flag`]: environment
//! variable first, then the Android system property, then the legacy marker
//! file. On a device, flip a flag without rebuilding:
//!
//! ```text
//! setprop debug.softisp.input_ahb_off 1
//! getprop debug.softisp.input_ahb_off
//! setprop debug.softisp.input_ahb_off 0   # back to the default
//! ```

use cam_types::runtime_config::Flag;

pub const INPUT_AHB: Flag = Flag::new(
    "SOFTISP_INPUT_AHB",
    "debug.softisp.input_ahb",
    Some("/sdcard/download/softisp-input-ahb-on"),
);
pub const INPUT_AHB_OFF: Flag = Flag::new(
    "SOFTISP_INPUT_AHB_OFF",
    "debug.softisp.input_ahb_off",
    Some("/sdcard/download/softisp-input-ahb-off"),
);
pub const EIS: Flag = Flag::new(
    "SOFTISP_EIS",
    "debug.softisp.eis",
    Some("/sdcard/download/softisp-eis-on"),
);
pub const BURN_GPU_AHB_OFF: Flag = Flag::new(
    "SOFTISP_BURN_GPU_AHB_OFF",
    "debug.softisp.burn_gpu_ahb_off",
    Some("/sdcard/download/softisp-burn-gpu-ahb-off"),
);
pub const BURN_GPU_INPUT_OFF: Flag = Flag::new(
    "SOFTISP_BURN_GPU_INPUT_OFF",
    "debug.softisp.burn_gpu_input_off",
    Some("/sdcard/download/softisp-burn-gpu-input-off"),
);
pub const BURN_SURFACE: Flag = Flag::new(
    "SOFTISP_BURN_SURFACE",
    "debug.softisp.burn_surface",
    Some("/sdcard/download/softisp-burn-surface"),
);
pub const OUTPUT_AHB: Flag = Flag::new("SOFTISP_OUTPUT_AHB", "debug.softisp.output_ahb", None);
pub const OUTPUT_AHB_OFF: Flag = Flag::new(
    "SOFTISP_OUTPUT_AHB_OFF",
    "debug.softisp.output_ahb_off",
    Some("/sdcard/download/softisp-output-ahb-off"),
);
/// Marker-gated device-validation probe for the output-side zero-copy gate.
/// Default OFF: zero behavior change to every allocation/import/present path.
/// When enabled, runs once per session (from `PipelineRunner::new`, engine-
/// agnostic) and logs PASS/FAIL for the three questions that gate the
/// output-side zero-copy fix: dual-purpose gralloc usage, engine-context AHB
/// import + GPU write, and presenter texture-import visibility of the GPU-
/// written pixels.
pub const AHB_OUTPUT_PROBE: Flag = Flag::new(
    "SOFTISP_AHB_OUTPUT_PROBE",
    "debug.softisp.ahb_output_probe",
    Some("/sdcard/download/softisp-ahb-output-probe"),
);
pub const AHB_CPU_HEAP: Flag = Flag::new(
    "SOFTISP_AHB_CPU_HEAP",
    "debug.softisp.ahb_cpu_heap",
    Some("/sdcard/download/softisp-ahb-cpu-heap"),
);
pub const RAW_AHB_SKIP_CPU: Flag = Flag::new(
    "SOFTISP_RAW_AHB_SKIP_CPU",
    "debug.softisp.raw_ahb_skip_cpu",
    Some("/sdcard/download/softisp-raw-ahb-skip-cpu"),
);
pub const BURN_WARM_UP: Flag = Flag::new(
    "SOFTISP_BURN_WARM_UP",
    "debug.softisp.burn_warm_up",
    Some("/sdcard/download/softisp-burn-warm-up"),
);

/// Whether to compile the Burn graph's kernels at startup.
///
/// On by default: the warm-up frame runs during engine build instead of
/// stalling the first camera frame (a 763 ms forward spike was measured
/// without it). `SOFTISP_BURN_WARM_UP=0` (or the property/marker equivalent)
/// opts out when the startup latency matters more than a smooth first frame.
pub fn burn_warm_up() -> bool {
    burn_warm_up_from(BURN_WARM_UP.value().as_deref())
}

/// [`burn_warm_up`] on a raw flag value: absent means on.
fn burn_warm_up_from(value: Option<&str>) -> bool {
    value.is_none_or(|value| Flag::is_enabled(Some(value)))
}
pub const VERBOSE: Flag = Flag::new(
    "SOFTISP_VERBOSE",
    "debug.softisp.verbose",
    Some("/sdcard/download/softisp-verbose"),
);
/// cubecl kernel-cache location. Unset (auto): the app points `XDG_CACHE_HOME`
/// at a directory under its internal data path so JIT-compiled cubecl kernels
/// persist across launches. `HOME` is also set when absent, because etcetera's
/// Xdg strategy calls `std::env::home_dir()` unconditionally and errors on
/// Android where HOME is unset — that error is exactly the
/// "could not locate home directory" warning that falls back to the temp dir.
/// Set to a path: that path is used as `XDG_CACHE_HOME` instead. Set to
/// `0`/`off`/`false`/`no`: leave the environment untouched (cubecl uses its
/// default, non-persistent location).
pub const CUBECL_CACHE: Flag =
    Flag::new("SOFTISP_CUBECL_CACHE", "debug.softisp.cubecl_cache", None);
/// ISP backend name (`burn`, `tract`, `mnn`, `cpu`, `auto`, ...).
pub const ENGINE: Flag = Flag::new("SOFTISP_ENGINE", "debug.softisp.engine", None);
/// ISP pipeline profile name (`FUSED`, `LITE`, `HEAVY`, `MED`, `PRO`,
/// `UNIFIED`, `YUV`), matched case-insensitively. Unset keeps the
/// capability default. A plain `/sdcard/download/softisp-profile` file
/// carrying the name is read *before* this flag (a `Flag` marker can only
/// enable, it cannot carry a value), exactly like `SOFTISP_ENGINE` and
/// `/sdcard/download/softisp-engine`; see `anw/src/app/profile_select.rs`.
pub const PROFILE: Flag = Flag::new("SOFTISP_PROFILE", "debug.softisp.profile", None);
/// Display output word pattern: a number `0`-`5` (`0`=rgba, `1`=bgra,
/// `2`=argb, `3`=abgr, `4`=rgbx, `5`=xrgb) or the name itself, matched
/// case-insensitively. Unset keeps `Bgra` — the layout every engine emitted
/// before the pattern existed, so an unset knob changes nothing. A plain
/// `/sdcard/download/softisp-display-format` file carrying the value is read
/// *before* this flag (a `Flag` marker can only enable, it cannot carry a
/// value), exactly like `SOFTISP_ENGINE`/`SOFTISP_PROFILE`; see
/// `anw/src/app/display_format_select.rs`.
pub const DISPLAY_FORMAT: Flag = Flag::new(
    "SOFTISP_DISPLAY_FORMAT",
    "debug.softisp.display_format",
    None,
);
/// Number of ISP pipeline workers. `1` forces a single-worker pipeline — the
/// A0 re-baseline A/B that isolates the multi-worker queue-wait contribution
/// to the ~500 ms/frame (two workers on one in-order wgpu queue multiply the
/// sync waits; see
/// `docs/performance/20261224-realtime-redesign-plan.md`). A plain marker
/// file counts as `1`. Absent, or any value other than `1`, keeps
/// [`DEFAULT_PIPELINE_WORKERS`]; a garbage value is logged and ignored. Flip
/// it before launch: the count is resolved when the pipeline is built.
pub const PIPELINE_WORKERS: Flag = Flag::new(
    "SOFTISP_PIPELINE_WORKERS",
    "debug.softisp.pipeline_workers",
    Some("/sdcard/download/softisp-pipeline-workers"),
);

/// Worker count the pipeline runs with when [`PIPELINE_WORKERS`] does not
/// request `1`: one engine per worker, built as the A/B stats pair.
pub const DEFAULT_PIPELINE_WORKERS: usize = 2;

/// Resolved pipeline worker count: [`DEFAULT_PIPELINE_WORKERS`] unless the
/// knob requests `1`. A present-but-unhonoured value is logged and ignored.
pub fn pipeline_workers() -> usize {
    let value = PIPELINE_WORKERS.value();
    let workers = pipeline_workers_from(value.as_deref());
    if let Some(raw) = value.as_deref().filter(|raw| raw.trim() != "1") {
        log::warn!(
            "ignoring pipeline_workers '{raw}': only '1' selects the single-worker \
             pipeline, keeping {DEFAULT_PIPELINE_WORKERS} workers"
        );
    }
    workers
}

/// [`pipeline_workers`] on a raw flag value: only `1` (trimmed) selects the
/// single-worker pipeline; absent or anything else keeps
/// [`DEFAULT_PIPELINE_WORKERS`]. Pure so the parsing is covered without
/// env/property/marker state.
fn pipeline_workers_from(value: Option<&str>) -> usize {
    if value.is_some_and(|value| value.trim() == "1") {
        1
    } else {
        DEFAULT_PIPELINE_WORKERS
    }
}

/// Marker-gated HAL/vendor 3A reference capture + comparison log. Default
/// OFF: the capture session installs no capture callback and no line is
/// logged. When enabled, each capture result's standard 3A metadata (AWB
/// state/mode, color-correction transform/gains, tonemap, exposure, ISO,
/// AE/AF/lens state) is kept as the vendor reference and logged beside the
/// internal controllers' outputs, throttled to the first frame and every
/// 100th frame. Flip it before launch: the grab side resolves the flag when
/// the camera session starts.
pub const HAL_3A_REF: Flag = Flag::new(
    "SOFTISP_HAL_3A_REF",
    "debug.softisp.hal_3a_ref",
    Some("/sdcard/download/softisp-hal-3a-ref"),
);
/// Marker-gated HAL fallback controller. Default OFF: no behavior change.
/// When enabled, the worker whose engine runs with its own stats path off
/// (engine B of the ping-pong pair) feeds the shared 3A controller from the
/// camera HAL's metadata — `cc_gains` → AWB gains and `cc_transform` → CCM,
/// via `IspController::update_from_hardware` (the `StatsFeed` carries only
/// pixel-measured signals, which the HAL reference does not publish) — so
/// the tract engine can drop its stats blocks entirely and still run
/// closed-loop 3A on the HAL's own decisions. Also installs the capture
/// callback when `HAL_3A_REF` is off (the comparison log stays gated on its
/// own flag). Flip it before launch: the capture side resolves the flag when
/// the camera session starts.
pub const HAL_CONTROLLER: Flag = Flag::new(
    "SOFTISP_HAL_CONTROLLER",
    "debug.softisp.hal_controller",
    Some("/sdcard/download/softisp-hal-controller"),
);
/// Threshold (0..255) below which every output channel mean counts as black
/// for the black-screen trap. Default 1.0; a fully black frame reports 0.
/// See [`crate::black_screen_trap::BlackScreenConfig`].
pub const BLACK_OUTPUT_FLOOR: Flag = Flag::new(
    "SOFTISP_BLACK_OUTPUT_FLOOR",
    "debug.softisp.black_output_floor",
    Some("/sdcard/download/softisp-black-output-floor"),
);
/// Input raw mean (sensor counts) above which the input counts as carrying
/// signal for the black-screen trap. Default 32.0; genuinely dark scenes stay
/// below it and never trip the trap.
/// See [`crate::black_screen_trap::BlackScreenConfig`].
pub const INPUT_NONTRIVIAL_MEAN: Flag = Flag::new(
    "SOFTISP_INPUT_NONTRIVIAL_MEAN",
    "debug.softisp.input_nontrivial_mean",
    Some("/sdcard/download/softisp-input-nontrivial-mean"),
);
/// Replace real camera capture with a deterministic synthetic RAW16 frame.
/// Default OFF: real camera path. When enabled (env/prop/marker), the worker
/// generates a Bayer-like frame instead of reading from the camera, so the
/// pipeline can run without camera capture. Frames are generated at the
/// pipeline's input geometry (the sensor extent the graph was built for) so
/// they can never mismatch it. The value may be `1` (pipeline geometry) or
/// `WxH` (e.g. `1600x1200`), which is honored only when it matches that
/// geometry and ignored with a warning otherwise.
pub const FAKE_CAMERA: Flag = Flag::new(
    "SOFTISP_FAKE_CAMERA",
    "debug.softisp.fake_camera",
    Some("/sdcard/download/softisp-fake-camera"),
);

/// Every named flag, for the startup dump.
pub const ALL: &[(&str, &Flag)] = &[
    ("input_ahb", &INPUT_AHB),
    ("input_ahb_off", &INPUT_AHB_OFF),
    ("eis", &EIS),
    ("burn_gpu_ahb_off", &BURN_GPU_AHB_OFF),
    ("burn_gpu_input_off", &BURN_GPU_INPUT_OFF),
    ("burn_surface", &BURN_SURFACE),
    ("output_ahb", &OUTPUT_AHB),
    ("output_ahb_off", &OUTPUT_AHB_OFF),
    ("ahb_output_probe", &AHB_OUTPUT_PROBE),
    ("ahb_cpu_heap", &AHB_CPU_HEAP),
    ("raw_ahb_skip_cpu", &RAW_AHB_SKIP_CPU),
    ("burn_warm_up", &BURN_WARM_UP),
    ("engine", &ENGINE),
    ("profile", &PROFILE),
    ("display_format", &DISPLAY_FORMAT),
    ("pipeline_workers", &PIPELINE_WORKERS),
    ("hal_3a_ref", &HAL_3A_REF),
    ("hal_controller", &HAL_CONTROLLER),
    ("fake_camera", &FAKE_CAMERA),
    ("black_output_floor", &BLACK_OUTPUT_FLOOR),
    ("input_nontrivial_mean", &INPUT_NONTRIVIAL_MEAN),
    ("verbose", &VERBOSE),
    ("cubecl_cache", &CUBECL_CACHE),
];

/// Log the resolved value of every flag once at startup.
pub fn log_resolved() {
    let resolved: Vec<String> = ALL
        .iter()
        .map(|(name, flag)| format!("{name}={}", flag.value().as_deref().unwrap_or("-")))
        .collect();
    log::info!("runtime flags: {}", resolved.join(" "));
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn every_flag_has_a_unique_name_env_and_property() {
        for pick in [
            (|flag: &Flag| flag.prop().to_owned()) as fn(&Flag) -> String,
            |flag| flag.env().to_owned(),
        ] {
            let mut seen: Vec<String> = ALL.iter().map(|(_, flag)| pick(flag)).collect();
            seen.sort();
            seen.dedup();
            assert_eq!(seen.len(), ALL.len());
        }
        let mut names: Vec<&str> = ALL.iter().map(|(name, _)| *name).collect();
        names.sort_unstable();
        names.dedup();
        assert_eq!(names.len(), ALL.len());
    }

    #[test]
    fn burn_warm_up_defaults_on_and_can_be_disabled() {
        assert!(burn_warm_up_from(None), "absent flag keeps warm-up on");
        assert!(burn_warm_up_from(Some("1")));
        assert!(!burn_warm_up_from(Some("0")));
        assert!(!burn_warm_up_from(Some("off")));
        assert!(!burn_warm_up_from(Some("false")));
    }

    #[test]
    fn pipeline_workers_defaults_to_two_and_only_one_forces_single() {
        // Absent keeps the two-worker default.
        assert_eq!(pipeline_workers_from(None), DEFAULT_PIPELINE_WORKERS);
        // Only `1` (trimmed) selects the single-worker pipeline.
        assert_eq!(pipeline_workers_from(Some("1")), 1);
        assert_eq!(pipeline_workers_from(Some(" 1 ")), 1);
        // Any other value — the default itself, zero, garbage, empty — keeps
        // the default; the marker file resolves to "1" upstream, so it is
        // covered by the `Some("1")` arm.
        assert_eq!(pipeline_workers_from(Some("2")), DEFAULT_PIPELINE_WORKERS);
        assert_eq!(pipeline_workers_from(Some("0")), DEFAULT_PIPELINE_WORKERS);
        assert_eq!(
            pipeline_workers_from(Some("garbage")),
            DEFAULT_PIPELINE_WORKERS
        );
        assert_eq!(pipeline_workers_from(Some("")), DEFAULT_PIPELINE_WORKERS);
    }

    #[test]
    fn marker_paths_live_in_download() {
        for (_, flag) in ALL {
            if let Some(marker) = flag.marker() {
                assert!(marker.starts_with("/sdcard/download"), "{marker}");
            }
        }
    }
}
