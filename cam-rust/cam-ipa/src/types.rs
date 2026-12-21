//! Public types for cam-ipa stable API

use cam_isp::controller::IspController;
use cam_isp::profile::PipelineProfile;
use cam_types::AhbFenceTokens;
use serde::{Deserialize, Serialize};
use std::os::fd::RawFd;
use std::path::PathBuf;
use std::sync::{Arc, Mutex};

/// Alias for the serializable control map shared by [`ControlList`] and
/// [`ControlInfoMap`].
pub type ControlMap = std::collections::HashMap<String, serde_json::Value>;

/// Alias for the shared, mutex-guarded ISP controller used by the IPA context
/// and the engine manager.
pub(crate) type IspControllerRef = Arc<Mutex<IspController>>;
/// HAL callback: metadata is ready for a request id.
pub type MetadataReadyFn = Box<dyn Fn(u32, &ControlList) + Send + Sync>;
/// HAL callback: push sensor controls.
pub type SetSensorControlsFn = Box<dyn Fn(&ControlList) + Send + Sync>;

/// Configuration for IPA context
#[derive(Debug, Clone)]
pub struct IpaConfig {
    /// Directory containing model files (algo.mnn, applier.mnn)
    pub model_dir: Option<PathBuf>,
    /// Input image width
    pub image_width: u32,
    /// Input image height
    pub image_height: u32,
    /// Output format
    pub format: IpaFormat,
    /// Number of output buffers to allocate
    pub num_output_buffers: u32,
    /// Backend engine to use
    pub backend: EngineBackend,
    /// Enable dual-GPU ping-pong inference
    pub enable_dual_gpu: bool,
    /// Stats inference interval (1 = every frame)
    pub stats_interval: u32,
    /// Pipeline profile preset (LITE, MED, FUSED, HEAVY, PRO, TEST, UNIFIED, HDR, YUV)
    pub profile: PipelineProfile,
    /// Enable NeuralController (isp-rectifier) instead of rule-based IspController
    pub neural_enabled: bool,
}

impl Default for IpaConfig {
    fn default() -> Self {
        Self {
            model_dir: None,
            image_width: 1920,
            image_height: 1080,
            format: IpaFormat::BGRA,
            num_output_buffers: 2,
            backend: EngineBackend::MnnVulkan,
            enable_dual_gpu: false,
            stats_interval: 1,
            profile: PipelineProfile::FUSED,
            neural_enabled: false,
        }
    }
}

/// Output format for processed frames
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum IpaFormat {
    RGB,
    RGBA,
    BGRA,
    ARGB,
    ABGR,
    YUV,
    NV12,
    P010,
}

/// Backend engine type
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub enum EngineBackend {
    MnnVulkan,
    Cpu,
    OnnxRuntime,
}

/// Settings passed during initialization
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct IpaSettings {
    /// Optional configuration file path
    pub config_file: Option<String>,
    /// Sensor model name
    pub sensor_model: String,
}

/// Camera sensor information
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct IpaSensorInfo {
    pub model: String,
    pub bits_per_pixel: u32,
    pub cfa_pattern: u32,
    pub active_area_size: Size,
    pub analog_crop: Rectangle,
    pub output_size: Size,
    pub pixel_rate: u64,
    pub min_line_length: u32,
    pub max_line_length: u32,
    pub min_frame_length: u32,
    pub max_frame_length: u32,
}

/// Configuration info for configure()
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct IpaConfigureInfo {
    pub sensor_controls: ControlInfoMap,
}

/// Initialization result
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct IpaInitResult {
    pub ipa_controls: ControlInfoMap,
    pub ccm_enabled: bool,
}

/// Size (width/height)
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct Size {
    pub width: u32,
    pub height: u32,
}

/// Rectangle (x, y, width, height)
#[derive(Debug, Clone, Copy, PartialEq, Eq, Serialize, Deserialize)]
pub struct Rectangle {
    pub x: i32,
    pub y: i32,
    pub width: u32,
    pub height: u32,
}

/// Control list - simplified serializable version
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ControlList {
    // For MVP, use JSON-serializable map
    // Real implementation would use proper control IDs
    pub data: ControlMap,
}

impl ControlList {
    pub fn new() -> Self {
        Self {
            data: ControlMap::new(),
        }
    }

    pub fn set_f32(&mut self, key: &str, value: f32) {
        // serde_json::Number cannot represent non-finite floats (NaN/inf); ignore them.
        if !value.is_finite() {
            return;
        }
        self.data.insert(
            key.to_string(),
            serde_json::Value::Number(
                serde_json::Number::from_f64(value as f64)
                    .expect("finite f32 must convert to serde_json::Number"),
            ),
        );
    }

    pub fn set_i32(&mut self, key: &str, value: i32) {
        self.data
            .insert(key.to_string(), serde_json::Value::Number(value.into()));
    }

    pub fn set_f32_array(&mut self, key: &str, values: &[f32]) {
        // Filter non-finite floats (NaN/inf) — serde_json::Number cannot represent them.
        self.data.insert(
            key.to_string(),
            serde_json::Value::Array(
                values
                    .iter()
                    .filter(|v| v.is_finite())
                    .map(|v| {
                        serde_json::Value::Number(
                            serde_json::Number::from_f64(*v as f64)
                                .expect("finite f32 must convert to serde_json::Number"),
                        )
                    })
                    .collect(),
            ),
        );
    }

    pub fn get_f32(&self, key: &str) -> Option<f32> {
        self.data
            .get(key)
            .and_then(|v| v.as_f64())
            .map(|v| v as f32)
    }

    pub fn get_f32_array(&self, key: &str) -> Option<Vec<f32>> {
        self.data.get(key).and_then(|v| v.as_array()).map(|arr| {
            arr.iter()
                .filter_map(|v| v.as_f64().map(|f| f as f32))
                .collect()
        })
    }

    pub fn is_empty(&self) -> bool {
        self.data.is_empty()
    }

    /// Create ControlList from ControlInfoMap
    pub fn from_info_map(info: &ControlInfoMap) -> Self {
        let mut data = ControlMap::new();
        for (k, v) in &info.data {
            data.insert(k.clone(), v.clone());
        }
        Self { data }
    }
}

/// Control info map - metadata about available controls
#[derive(Debug, Clone, Default, Serialize, Deserialize)]
pub struct ControlInfoMap {
    pub data: ControlMap,
}

/// Buffer trait for zero-copy abstraction
pub trait Buffer: Send + Sync {
    fn as_ptr(&self) -> *const u8;
    fn as_mut_ptr(&mut self) -> *mut u8;
    fn len(&self) -> usize;
    /// Returns `true` if the buffer contains no bytes.
    fn is_empty(&self) -> bool {
        self.len() == 0
    }
    fn fd(&self) -> Option<RawFd>;
    fn is_ahb(&self) -> bool {
        false
    }
    fn ahb_ptr(&self) -> Option<*mut std::ffi::c_void> {
        None
    }
    /// Fence tokens for an AHB slot. Non-AHB buffers return no tokens.
    fn fences(&self) -> AhbFenceTokens {
        AhbFenceTokens::default()
    }
    /// Generation these fence tokens apply to.
    fn generation(&self) -> u64 {
        self.fences().generation
    }
}

/// Callbacks for async events
#[derive(Default)]
pub struct IpaCallbacks {
    pub metadata_ready: Option<MetadataReadyFn>,
    pub frame_done: Option<Box<dyn Fn(u32, u32) + Send + Sync>>,
    pub set_sensor_controls: Option<SetSensorControlsFn>,
    pub set_isp_params: Option<Box<dyn Fn() + Send + Sync>>,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn control_list_set_get_f32_round_trip() {
        let mut controls = ControlList::new();
        assert!(controls.is_empty());

        controls.set_f32("exposure", 0.5);
        controls.set_i32("iso", 800);

        assert!(!controls.is_empty());
        assert_eq!(controls.get_f32("exposure"), Some(0.5));
        assert_eq!(controls.get_f32("iso"), Some(800.0));
        assert_eq!(controls.get_f32("missing"), None);
    }

    #[test]
    fn control_list_f32_array_round_trip() {
        let mut controls = ControlList::new();
        controls.set_f32_array("wb_gains", &[1.2, 1.0, 1.8]);

        let values = controls.get_f32_array("wb_gains").unwrap();
        assert_eq!(values.len(), 3);
        assert!((values[0] - 1.2).abs() < 1e-6);
        assert!((values[1] - 1.0).abs() < 1e-6);
        assert!((values[2] - 1.8).abs() < 1e-6);
        assert_eq!(controls.get_f32_array("missing"), None);
    }

    #[test]
    fn control_list_from_info_map_copies_entries() {
        let mut info = ControlInfoMap::default();
        info.data.insert(
            "sensor.black_level".to_string(),
            serde_json::Value::Number(64.into()),
        );

        let controls = ControlList::from_info_map(&info);
        assert_eq!(controls.get_f32("sensor.black_level"), Some(64.0));
        // The copied list is independent of the source map contents.
        assert_eq!(controls.data.len(), 1);
    }

    #[test]
    fn ipa_config_default_matches_expected_pipeline_defaults() {
        let config = IpaConfig::default();
        assert_eq!(config.model_dir, None);
        assert_eq!(config.image_width, 1920);
        assert_eq!(config.image_height, 1080);
        assert_eq!(config.format, IpaFormat::BGRA);
        assert_eq!(config.num_output_buffers, 2);
        assert_eq!(config.backend, EngineBackend::MnnVulkan);
        assert!(!config.enable_dual_gpu);
        assert_eq!(config.stats_interval, 1);
        assert_eq!(config.profile.label, PipelineProfile::FUSED.label);
        assert!(!config.neural_enabled);
    }

    #[test]
    fn control_list_set_f32_ignores_non_finite() {
        let mut controls = ControlList::new();
        controls.set_f32("nan", f32::NAN);
        controls.set_f32("pos_inf", f32::INFINITY);
        controls.set_f32("neg_inf", f32::NEG_INFINITY);

        assert_eq!(controls.get_f32("nan"), None);
        assert_eq!(controls.get_f32("pos_inf"), None);
        assert_eq!(controls.get_f32("neg_inf"), None);
        assert!(controls.is_empty());

        // Non-finite must not overwrite an existing finite value.
        controls.set_f32("exposure", 1.5);
        controls.set_f32("exposure", f32::NAN);
        controls.set_f32("exposure", f32::INFINITY);
        assert_eq!(controls.get_f32("exposure"), Some(1.5));

        // Finite values still work after ignored non-finite writes.
        controls.set_f32("gain", 2.0);
        assert_eq!(controls.get_f32("gain"), Some(2.0));
    }

    #[test]
    fn control_list_set_f32_array_filters_non_finite() {
        let mut controls = ControlList::new();
        controls.set_f32_array("bad", &[f32::NAN, f32::INFINITY, f32::NEG_INFINITY]);
        assert_eq!(controls.get_f32_array("bad"), Some(vec![]));

        // Mixed finite/non-finite: keep finite values only, no panic.
        controls.set_f32_array("mixed", &[1.0, f32::NAN, 2.5, f32::INFINITY, -3.0]);
        assert_eq!(controls.get_f32_array("mixed"), Some(vec![1.0, 2.5, -3.0]));

        // Finite values still work.
        controls.set_f32_array("wb_gains", &[1.2, 1.0, 1.8]);
        assert_eq!(
            controls.get_f32_array("wb_gains"),
            Some(vec![1.2, 1.0, 1.8])
        );
    }
}
