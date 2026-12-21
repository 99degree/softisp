//! The neural ISP controller (rectifier) as a loadable engine plugin.
//!
//! This library owns the ONNX runtime, the model weights and the
//! default-model probing, and is loaded as `libcam_rectifier.so` beside the
//! other ISP engines. Rebuilding or replacing it never relinks the core.
//!
//! Host plumbing is shared with every engine plugin through
//! [`cam_types::dynamic`]: the [`LogRecord`](cam_types::dynamic::LogRecord)
//! callback type, [`install_host_logger`](cam_types::dynamic::install_host_logger)
//! and the [`abi_revision_matches`](cam_types::dynamic::abi_revision_matches)
//! check. [`softisp_rectifier_register`] is the one entry point: it publishes
//! the neural controller as an `IspEngine` in the engine registry
//! (`docs/architecture/RECTIFIER_ENGINE_UNIFICATION.md`).

pub mod engine;
pub(crate) mod types;

use cam_types::dynamic::{
    abi_revision_matches, EngineCapabilities, EngineFactory, EngineHost, ENGINE_ABI_REVISION,
};
use isp_rectifier::{
    AutoExposure, AutoFocus, AutoWhiteBalance, FrameMetadata, ISPOptimizedParams,
    OptimizedInference,
};
use std::ffi::CString;
#[cfg(test)]
use std::ffi::{c_char, CStr};
use std::path::Path;
use std::sync::atomic::{AtomicU64, Ordering};

use crate::types::{RectifierMetadata, RectifierParams};

/// Priority of the rectifier factory in the host registry.
pub const RECTIFIER_PRIORITY: i32 = 100;

/// Priority of the unloaded factory.
///
/// Below [`RECTIFIER_PRIORITY`] so the automatic selection in `create()` keeps
/// preferring the instance with the default model; the core asks for this one
/// by name when it loads its own model.
pub const RECTIFIER_UNLOADED_PRIORITY: i32 = 90;

/// Engine-registry name of the rectifier with its default model.
///
/// The `_unloaded` name also contains this one, so the priority ordering must
/// keep the default-model entry first for a substring lookup.
pub const RECTIFIER_ENGINE: &str = "rectifier";

/// Engine-registry name of the rectifier with no model loaded.
pub const RECTIFIER_UNLOADED_ENGINE: &str = "rectifier_unloaded";

/// Default pre-trained model candidates, in priority order (fastest first).
/// All variants share the same interface: hist[256] + meta[52] →
/// wb/ccm/tone/zoom.
const DEFAULT_MODEL_CANDIDATES: &[&str] = &[
    concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../isp-rectifier/models/fusedispcontroller_light_int8.onnx"
    ),
    concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../isp-rectifier/models/fusedispcontroller_light.onnx"
    ),
    concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../isp-rectifier/models/fusedispcontroller_light_fp16.onnx"
    ),
    concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../isp-rectifier/fusedispcontroller_light_int8.onnx"
    ),
    concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../isp-rectifier/fusedispcontroller_light.onnx"
    ),
    concat!(
        env!("CARGO_MANIFEST_DIR"),
        "/../../isp-rectifier/fusedispcontroller_light_fp16.onnx"
    ),
];

/// Embedded INT8 model bytes (compiled into the plugin at build time).
/// This is the fallback used on Android where the `isp-rectifier/models/`
/// directory is not present on the device filesystem.
const EMBEDDED_MODEL_INT8: &[u8] = include_bytes!(concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../isp-rectifier/models/fusedispcontroller_light_int8.onnx"
));

/// Embedded FP32 model bytes (compiled into the plugin at build time).
const EMBEDDED_MODEL_FP32: &[u8] = include_bytes!(concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../../isp-rectifier/models/fusedispcontroller_light.onnx"
));

/// Loads the default pre-trained model.
///
/// Tries each candidate path in order (dev/CI runs from the repo), then the
/// embedded model bytes (device), and finally gives up: the caller stays
/// usable without a model and the core falls back to its rule-based
/// controller.
pub(crate) fn load_default_model() -> Option<OptimizedInference> {
    for &path in DEFAULT_MODEL_CANDIDATES {
        if Path::new(path).exists() {
            if let Some(inference) = load_path(path) {
                log::info!("rectifier plugin: loaded model from {path}");
                return Some(inference);
            }
        }
    }

    for embedded in [EMBEDDED_MODEL_INT8, EMBEDDED_MODEL_FP32] {
        if !embedded.is_empty() {
            if let Some(inference) = load_bytes(embedded) {
                log::info!(
                    "rectifier plugin: loaded embedded model ({} bytes)",
                    embedded.len()
                );
                return Some(inference);
            }
        }
    }

    log::warn!("rectifier plugin: no pre-trained ONNX model found");
    None
}

/// Loads a model from a filesystem path.
pub(crate) fn load_path(path: &str) -> Option<OptimizedInference> {
    match OptimizedInference::new(Path::new(path), true) {
        Ok(inference) => Some(inference),
        Err(error) => {
            log::warn!("rectifier plugin: failed to load {path}: {error}");
            None
        }
    }
}

/// Loads a model from memory.
///
/// tract's API takes a path, so the bytes are bridged through a unique
/// temporary file that is removed immediately after the plan is built. No
/// model file survives the call.
pub(crate) fn load_bytes(bytes: &[u8]) -> Option<OptimizedInference> {
    static NEXT: AtomicU64 = AtomicU64::new(0);
    let sequence = NEXT.fetch_add(1, Ordering::Relaxed);
    let path = std::env::temp_dir().join(format!(
        "cam_rectifier_{}_{}.onnx",
        std::process::id(),
        sequence
    ));
    if let Err(error) = std::fs::write(&path, bytes) {
        log::warn!("rectifier plugin: failed to stage model bytes: {error}");
        return None;
    }
    let inference = match OptimizedInference::new(path.as_path(), true) {
        Ok(inference) => Some(inference),
        Err(error) => {
            log::warn!("rectifier plugin: failed to load model bytes: {error}");
            None
        }
    };
    let _ = std::fs::remove_file(&path);
    inference
}

/// Converts the plain-data metadata to the model crate's type.
pub(crate) fn frame_metadata(metadata: &RectifierMetadata) -> FrameMetadata {
    FrameMetadata {
        histogram: metadata.histogram.to_vec(),
        cct: metadata.cct,
        wb_gains: metadata.wb_gains,
        ae: AutoExposure {
            exposure_time: metadata.exposure_time,
            iso_gain: metadata.iso_gain,
            target_brightness: metadata.target_brightness,
        },
        af: AutoFocus {
            position: metadata.af_position,
            sharpness: metadata.af_sharpness,
        },
        awb: AutoWhiteBalance {
            gains: metadata.awb_gains,
            confidence: metadata.awb_confidence,
        },
        brightness: metadata.brightness,
        contrast: metadata.contrast,
        noise_level: metadata.noise_level,
        timestamp: metadata.timestamp,
    }
}

/// Packs the model output into the ABI struct (row-major CCM, fixed tone LUT).
pub(crate) fn abi_params(params: &ISPOptimizedParams) -> RectifierParams {
    let mut out = RectifierParams {
        wb_gains: [params.wb_r_gain, params.wb_g_gain, params.wb_b_gain],
        ccm: [
            params.ccm[0][0],
            params.ccm[0][1],
            params.ccm[0][2],
            params.ccm[1][0],
            params.ccm[1][1],
            params.ccm[1][2],
            params.ccm[2][0],
            params.ccm[2][1],
            params.ccm[2][2],
        ],
        zoom_factor: params.zoom_factor,
        ..RectifierParams::default()
    };
    for (slot, value) in out
        .tone_curve_lut
        .iter_mut()
        .zip(params.tone_curve_lut.iter())
    {
        *slot = *value;
    }
    out
}

/// Publishes one engine factory under `name`.
fn register_engine_one(
    host: &EngineHost,
    name: &str,
    priority: i32,
    capabilities: EngineCapabilities,
    factory: EngineFactory,
) {
    let Ok(name) = CString::new(name) else {
        return;
    };
    // SAFETY: the host table is live for the process lifetime, and the
    // factory stays mapped because the host never unloads this library.
    unsafe { (host.register)(name.as_ptr(), priority, capabilities, factory) };
}

/// Reports a host/plugin revision mismatch through the host logger.
fn log_abi_mismatch(log: cam_types::dynamic::LogRecord, family: &str, found: u32, expected: u32) {
    // Function pointers can arrive as null from C; `as *const () as usize` is
    // the null test for them (`is_null` needs a raw pointer).
    if (log as *const () as usize) == 0 {
        return;
    }
    let Ok(message) = CString::new(format!(
        "{family} ABI revision mismatch: host {found}, plugin {expected}"
    )) else {
        return;
    };
    // SAFETY: the host table is live for the process lifetime and `log` is
    // non-null; the C string lives for the call.
    unsafe { log(2, c"cam_rectifier".as_ptr(), message.as_ptr()) };
}

/// Registers the neural controller as an `IspEngine` plugin.
///
/// Publishes two factories: `"rectifier"` (priority 100) with the default
/// pre-trained model and `"rectifier_unloaded"` (priority 90) for callers
/// that load their own model.
///
/// # Safety
///
/// `host` must point at a valid [`EngineHost`] whose callbacks stay live for
/// the process lifetime (the host keeps the loaded library resident).
#[no_mangle]
pub unsafe extern "C" fn softisp_rectifier_register(host: *const EngineHost) -> i32 {
    let registered = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let Some(host) = (unsafe { host.as_ref() }) else {
            return -1;
        };
        if !abi_revision_matches(host.abi_revision, ENGINE_ABI_REVISION) {
            log_abi_mismatch(host.log, "engine", host.abi_revision, ENGINE_ABI_REVISION);
            return -1;
        }
        let log = host.log as *const () as usize;
        if (host.register as *const () as usize) == 0 {
            return -1;
        }
        if log != 0 {
            // This shared object has its own `log` facade: route its records
            // to the host logger, or every log call here is dropped.
            cam_types::dynamic::install_host_logger(host.log);
        }
        register_engine_one(
            host,
            RECTIFIER_ENGINE,
            RECTIFIER_PRIORITY,
            engine::RECTIFIER_CAPABILITIES,
            engine::create_default_engine,
        );
        register_engine_one(
            host,
            RECTIFIER_UNLOADED_ENGINE,
            RECTIFIER_UNLOADED_PRIORITY,
            engine::RECTIFIER_CAPABILITIES,
            engine::create_unloaded_engine,
        );
        0
    }));
    registered.unwrap_or(-1)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn embedded_models_are_present() {
        assert!(!EMBEDDED_MODEL_INT8.is_empty());
        assert!(!EMBEDDED_MODEL_FP32.is_empty());
    }

    #[test]
    fn abi_params_packs_row_major() {
        let params = ISPOptimizedParams {
            wb_r_gain: 1.5,
            wb_g_gain: 1.0,
            wb_b_gain: 0.8,
            ccm: [[1.0, 0.1, 0.2], [0.3, 1.1, 0.4], [0.5, 0.6, 0.9]],
            tone_curve_lut: vec![0.0, 0.25, 0.5, 0.75, 1.0, 1.0, 1.0],
            zoom_factor: 1.5,
        };

        let abi = abi_params(&params);
        assert_eq!(abi.wb_gains, [1.5, 1.0, 0.8]);
        assert_eq!(abi.ccm, [1.0, 0.1, 0.2, 0.3, 1.1, 0.4, 0.5, 0.6, 0.9]);
        assert_eq!(abi.tone_curve_lut, [0.0, 0.25, 0.5, 0.75, 1.0, 1.0, 1.0]);
        assert_eq!(abi.zoom_factor, 1.5);
    }

    #[test]
    fn short_tone_curve_keeps_the_default_tail() {
        let params = ISPOptimizedParams {
            tone_curve_lut: vec![0.0, 0.5],
            ..ISPOptimizedParams::default()
        };
        let abi = abi_params(&params);
        let defaults = RectifierParams::default();
        assert_eq!(abi.tone_curve_lut[0], 0.0);
        assert_eq!(abi.tone_curve_lut[1], 0.5);
        assert_eq!(abi.tone_curve_lut[2], defaults.tone_curve_lut[2]);
    }

    #[test]
    fn frame_metadata_copies_every_field() {
        let metadata = RectifierMetadata {
            cct: 5500.0,
            brightness: 0.6,
            timestamp: 42,
            ..RectifierMetadata::default()
        };
        let frame = frame_metadata(&metadata);
        assert_eq!(frame.histogram.len(), 256);
        assert_eq!(frame.cct, 5500.0);
        assert_eq!(frame.brightness, 0.6);
        assert_eq!(frame.timestamp, 42);
    }

    #[test]
    fn engine_registration_publishes_both_factories() {
        use std::sync::Mutex;

        static NAMES: Mutex<Vec<String>> = Mutex::new(Vec::new());

        unsafe extern "C" fn record(
            name: *const c_char,
            _priority: i32,
            _capabilities: EngineCapabilities,
            _factory: EngineFactory,
        ) {
            if name.is_null() {
                return;
            }
            let name = unsafe { CStr::from_ptr(name) }
                .to_string_lossy()
                .into_owned();
            NAMES.lock().unwrap().push(name);
        }
        unsafe extern "C" fn discard(_level: i32, _target: *const c_char, _message: *const c_char) {
        }

        let host = EngineHost {
            abi_revision: ENGINE_ABI_REVISION,
            register: record,
            log: discard,
        };
        let rc = unsafe { softisp_rectifier_register(&host) };
        assert_eq!(rc, 0);
        assert_eq!(
            *NAMES.lock().unwrap(),
            [
                RECTIFIER_ENGINE.to_string(),
                RECTIFIER_UNLOADED_ENGINE.to_string()
            ]
        );
    }

    #[test]
    fn stale_engine_host_is_refused() {
        use std::sync::Mutex;

        static NAMES: Mutex<Vec<String>> = Mutex::new(Vec::new());

        unsafe extern "C" fn record(
            name: *const c_char,
            _priority: i32,
            _capabilities: EngineCapabilities,
            _factory: EngineFactory,
        ) {
            if name.is_null() {
                return;
            }
            let name = unsafe { CStr::from_ptr(name) }
                .to_string_lossy()
                .into_owned();
            NAMES.lock().unwrap().push(name);
        }
        unsafe extern "C" fn discard(_level: i32, _target: *const c_char, _message: *const c_char) {
        }

        // One revision behind: the entry point must refuse the table before
        // reading any callback, so a stale engine library cannot register a
        // vtable the core would then call through.
        let host = EngineHost {
            abi_revision: ENGINE_ABI_REVISION - 1,
            register: record,
            log: discard,
        };
        let rc = unsafe { softisp_rectifier_register(&host) };
        assert_eq!(rc, -1);
        assert!(NAMES.lock().unwrap().is_empty());
    }

    #[test]
    fn null_host_is_refused() {
        let rc = unsafe { softisp_rectifier_register(std::ptr::null()) };
        assert_eq!(rc, -1);
    }
}
