//! Backend-agnostic inference engine for the ISP pipeline.
//! Ported from com.camcore.isp.engine.IspEngine

use cam_types::isp_io::IspIo;
use cam_types::{AhbBinding, ToneParams};
use log::{info, warn};
use std::collections::BTreeMap;
use std::fmt;
use std::sync::{Arc, Mutex};

use crate::controller::IspController;
use crate::pipeline::{BlockKind, IspBlock, IspFrame};
use crate::profile::PipelineProfile;

/// Output pixel format selector.
///
/// Controls whether the engine converts the MNN output to a specific byte
/// format (BGRA, RGBA, ARGB, etc.) or returns raw bytes with no conversion.
///
/// # Format Table
///
/// | Format       | ONNX shape     | Data type  | B/px | ONNX subgraph                    |
/// |--------------|----------------|------------|------|----------------------------------|
/// | `FloatRgb`   | `[1,3,H,W]`    | f32×3      | 12   | identity Mul(1.0)                |
/// | `FloatBgra`  | `[1,4,H,W]`    | f32×4      | 16   | Conv(1×1): B←R, G←G, R←B, A←255 |
/// | `PackedRgb`  | `[1,1,H,W]`    | INT32      |  4   | one BGRA word per pixel           |
/// | `Bgra`       | `[1,4,H,W]`    | f32×4      |  4   | Conv(1×1): B←R, G←G, R←B, A←255 |
/// | `Rgba`       | `[1,4,H,W]`    | f32×4      |  4   | Conv(1×1): R←R, G←G, B←B, A←255 |
/// | `Argb`       | `[1,4,H,W]`    | f32×4      |  4   | Conv(1×1): A←255, R←R, G←G, B←B |
/// | `Abgr`       | `[1,4,H,W]`    | f32×4      |  4   | Conv(1×1): A←255, B←B, G←G, R←R |
/// | `Rgb`        | `[1,3,H,W]`    | f32×3      |  3   | Conv(1×1): R←R, G←G, B←B        |
/// | `Bgr`        | `[1,3,H,W]`    | f32×3      |  3   | Conv(1×1): B←B, G←G, R←R        |
///
/// Notes:
/// - `Float*` and `PackedRgb` are model-native — ONNX graph outputs data in
///   exactly this layout, engine memcpys the raw bytes, zero copy.
/// - `Bgra`/`Rgba`/etc. (no `Float` prefix) also use the same Conv(1×1) ONNX
///   subgraph, producing `f32 [0,255]` values. Consumer truncates to u8.
/// - All Conv-based formats also multiply by 255 (weights include the scale).
/// - `PackedRgb` is one BGRA word per pixel: little-endian bytes are
///   `B, G, R, A` (`A = 255`), matching `isp.display_uint32_bgra` and
///   `ANativeWindow` RGBA8888.
/// - Per default (`PackedRgb`), every frame is `[1,1,H,W]` INT32.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum OutputFormat {
    /// Float RGB `[0,1]` — return raw f32×3 planar bytes.
    FloatRgb,
    /// Float BGRA `[0,255]` — return raw f32×4 planar bytes (bg4a).
    FloatBgra,
    /// INT32 packed — return raw packed bytes (R<<16|G<<8|B, 4B/pixel).
    PackedRgb,
    /// BGRA u8 (4 bytes/pixel). Always converted.
    #[default]
    Bgra,
    /// RGBA u8 (4 bytes/pixel). Always converted.
    Rgba,
    /// ARGB u8 (4 bytes/pixel). Always converted.
    Argb,
    /// ABGR u8 (4 bytes/pixel). Always converted.
    Abgr,
    /// RGB u8 (3 bytes/pixel). Always converted.
    Rgb,
    /// BGR u8 (3 bytes/pixel). Always converted.
    Bgr,
    /// Float16 RGB `[0,255]` — return raw f16×3 planar bytes. Halves GPU→CPU bandwidth.
    Float16Rgb,
    /// Float16 BGRA `[0,255]` — return raw f16×4 planar bytes. Halves GPU→CPU bandwidth.
    Float16Bgra,
}

impl OutputFormat {
    /// Model output channel count for this format.
    pub fn channel_count(self) -> usize {
        match self {
            Self::PackedRgb => 1,
            Self::FloatRgb | Self::Float16Rgb | Self::Rgb | Self::Bgr => 3,
            _ => 4,
        }
    }
    /// Bytes per pixel in the final output.
    pub fn bytes_per_pixel(self) -> usize {
        match self {
            Self::FloatRgb => 12,   // f32×3
            Self::FloatBgra => 16,  // f32×4
            Self::Float16Rgb => 6,  // f16×3
            Self::Float16Bgra => 8, // f16×4
            Self::PackedRgb => 4,   // one BGRA word per pixel
            Self::Rgb | Self::Bgr => 3,
            _ => 4,
        }
    }
    /// Whether this format outputs float16 tensors (halves GPU→CPU bandwidth).
    pub fn is_fp16(self) -> bool {
        matches!(self, Self::Float16Rgb | Self::Float16Bgra)
    }
    /// Whether the graph already emits the bytes the consumer reads, so no
    /// narrowing is needed on the host. `Float*` and `PackedRgb` models encode
    /// the final layout in the graph itself; the plain `Bgra`/`Rgba`/`Argb`/
    /// `Abgr`/`Rgb`/`Bgr` formats build a Conv(1×1) that emits `f32 [0,255]`,
    /// which the engine still has to truncate to `u8`.
    pub fn is_raw_output(self) -> bool {
        matches!(
            self,
            Self::FloatRgb
                | Self::FloatBgra
                | Self::Float16Rgb
                | Self::Float16Bgra
                | Self::PackedRgb
        )
    }
    /// ONNX elem_type for the output tensor: 10=FLOAT16, 6=INT32, 1=FLOAT.
    ///
    /// `PackedRgb` is the one integer output: one BGRA word per pixel (or the
    /// legacy two-pixel word), declared INT32 so a runtime's type inference
    /// sees the type the pack nodes actually produce.
    pub fn onnx_elem_type(self) -> i32 {
        if self.is_fp16() {
            10
        } else if self == Self::PackedRgb {
            6
        } else {
            1
        }
    }
    /// Returns the MNN `isp.display_*` op type string for this output format.
    ///
    /// MNN's VulkanFuse selects shaders by exact op type name (e.g.,
    /// `"isp.display_uint32_rgba"`), not by reading an `output_format`
    /// attribute. This method maps each `OutputFormat` to the corresponding
    /// fused shader op type that produces the desired output layout.
    pub fn isp_display_op_type(self) -> &'static str {
        match self {
            Self::FloatRgb => "isp.display", // [1,3,H,W] float32 planar RGB [0,1]
            Self::FloatBgra => "isp.display_rgb", // [1,3,H,W] float32 planar (fallback, uses Conv in primitive path)
            // The BGRA variant writes BGRA bytes into the low three bytes of
            // each uint32, which is what the host's window blit expects. The
            // RGBA variant swaps R/B and shows an inverted-colour preview.
            Self::PackedRgb => "isp.display_uint32_bgra", // [1,1,H,W] uint32, one BGRA pixel/word
            Self::Bgra => "isp.display_uint8_bgra",       // [1,4,H,W] uint8 interleaved BGRA
            Self::Rgba => "isp.display_uint8_rgba",       // [1,4,H,W] uint8 interleaved RGBA
            Self::Argb => "isp.display_uint8_argb",       // [1,4,H,W] uint8 interleaved ARGB
            Self::Abgr => "isp.display_uint8_bgra", // [1,4,H,W] uint8 interleaved ABGR (same shader as BGRA, diff channel order)
            Self::Rgb => "isp.display_rgb",         // [1,3,H,W] float32 planar RGB [0,255]
            Self::Bgr => "isp.display_rgb",         // [1,3,H,W] float32 planar BGR [0,255]
            Self::Float16Rgb => "isp.display_rgba_f16", // [1,4,H,W] float16 interleaved RGBA [0,1]
            Self::Float16Bgra => "isp.display_rgba_f16", // [1,4,H,W] float16 interleaved BGRA [0,1]
        }
    }
}

/// Default tone parameters for the ISP pipeline.
pub fn default_tone_params() -> ToneParams {
    ToneParams {
        contrast: 1.2,
        brightness: 0.05,
        gamma: 2.2,
        saturation: 1.3,
        ..Default::default()
    }
}

// TODO(zero-copy-api): FOLLOW-UP (user, 2026-12-20) — ONE common zero-copy
// API for input + output, used by every path (zero-copy and non-zero-copy
// where possible). Deliberately NOT AHB-based: platform-agnostic so V4L2
// dma-buf / host buffers share the same API, with AHB as the best-effort
// Android backend (the camera AHB is vendor-owned). Natural home is this
// boundary: `ProcessParams` (input_buffer/input_ahb/
// output_buffer/output_ahb) + `IspEngine::process` -> `IspFrame`
// (`FrameBytes`); cam-isp owns the API shape, cam-types owns `AhbBinding`/
// `FrameBytes`, anw owns AHB allocation. LANDED: the unified API is
// `cam_types::isp_io::{IspIoBuffer, IspIo}` — a flat, fd-only handle (a
// dma-buf fd = `Device`, a memfd = `Host`; external mmap/pointer buffers are
// memfd-ified at the boundary, logged) — consumed through
// `IspEngine::process_with_io` below; the legacy `ProcessParams` fields stay
// as the fallback. Remaining: per-engine adoption. Same zero-copy vision as
// the burn input TODO (ROADMAP tail, 2026-12-20): each engine marks its own
// seam; this is the shared unification point.
///
/// Unified parameter bundle for ISP pipeline processing.
/// Instead of passing 15 positional args to process(), construct this once.
pub struct ProcessParams<'a> {
    pub width: u32,
    pub height: u32,
    pub stride_width: u32,
    /// Row stride in bytes of the input plane. Defaults to `width * 2`
    /// (packed RAW16). Set this when `input_buffer` points at a padded mapping
    /// (for example a locked camera `AHardwareBuffer`) so the unpack copies
    /// row by row from `ptr + y * input_row_stride` instead of assuming the
    /// rows are packed.
    pub input_row_stride: u32,
    pub buf: &'a [u8],
    pub sensor_max: f32,
    pub target_width: u32,
    /// Output frame height (default: same as height). For pipelines with
    /// fused downscale, this is the actual output height (e.g., H/2 for stride=2).
    pub target_height: u32,
    pub ccm_matrix: Option<[f32; 9]>,
    pub tone_params: ToneParams,
    pub bayer_gains: Option<[f32; 4]>,
    pub awb_gains: Option<[f32; 3]>,
    pub bayer_pattern: i32,
    pub analog_gain: f32,
    pub scene_change: f32,
    pub lsc_gains: Option<&'a [f32]>,
    pub blc_values: Option<[f32; 4]>,
    pub warp_grid: Option<&'a [f32]>,
    /// Warp shading LUT `[1,3,H,W]` f32 — fed as runtime extra_input.
    pub warp_shading: Option<&'a [f32]>,
    /// Optional caller-supplied input buffer for zero-copy inference.
    ///
    /// When `Some`, MNN reads the sensor frame directly from this buffer
    /// instead of from `buf`. The caller (e.g. Android HAL) must ensure:
    ///   1. The buffer remains valid (and locked) for the duration of `process()`.
    ///   2. `input_len` matches the expected input size.
    ///   3. The data type matches what the graph's input tensor expects.
    ///
    /// This avoids the intermediate `Vec<u8>` allocation and the
    /// `AHardwareBuffer → Vec` memcpy on the input side. On the Vulkan
    /// backend MNN still does a host→device transfer internally unless
    /// `input_ahb` is also set, in which case the AHardwareBuffer is imported
    /// as Vulkan device memory via `mnn_import_ahb_as_device_memory`.
    pub input_buffer: Option<(*mut u8, usize)>,

    /// Optional caller-supplied output buffer for zero-copy inference.
    ///
    /// When `Some`, MNN writes the inference result directly into this buffer
    /// via `mnn_run_true_zero_copy` instead of allocating a temporary
    /// `Vec<u8>` and copying. The caller must ensure:
    ///   1. The buffer remains valid for the duration of `process()`.
    ///   2. `output_len` is at least as large as the graph output will produce.
    ///   3. The data type matches what the graph's output tensor expects.
    ///
    /// The engine still reads back the output tensor shape/type to validate
    /// the buffer size; if the graph output exceeds `output_len`, inference
    /// is aborted with an error rather than silently truncating.
    pub output_buffer: Option<(*mut u8, usize)>,

    /// Optional `AHardwareBuffer*` imported as Vulkan device memory for the
    /// input tensor. When `Some` alongside `input_buffer`, MNN's Vulkan
    /// backend binds the AHB fd as device memory and reads directly from GPU
    /// memory, eliminating the host→device copy on Vulkan. The caller keeps
    /// the buffer locked and owns the fence fds for the duration of `process()`.
    pub input_ahb: Option<AhbBinding>,

    /// Optional `AHardwareBuffer*` imported as Vulkan device memory for the
    /// output tensor. When `Some` alongside `output_buffer`, MNN's Vulkan
    /// backend binds the AHB fd as device memory and writes directly to GPU
    /// memory, eliminating the device→host copy on Vulkan. The release fence
    /// is owned by the caller until the display has consumed it.
    ///
    /// With no `output_buffer`, the AHB is handed over unlocked and the engine
    /// owns it until the frame handoff: the Burn wgpu backend imports it as a
    /// `VkImage` and renders the display frame into it on the GPU (no CPU
    /// mapping is opened for the write). `AhbBinding::width`/`height` carry the
    /// allocation extent the image must be created with.
    pub output_ahb: Option<AhbBinding>,
    /// Output format: PackedInt32 (raw) or Bgra (converted).
    pub output_format: OutputFormat,
    /// Capture timestamp in nanoseconds (from HAL/framework). Passed through to IspFrame.
    pub timestamp_ns: u64,
    /// Full ISP parameters from controller (WB, CCM, tone, etc.)
    pub isp_params: Option<crate::isp_params::IspParams>,
}

impl<'a> ProcessParams<'a> {
    /// Create params with minimal required fields; rest get defaults.
    pub fn new(width: u32, height: u32, buf: &'a [u8]) -> Self {
        Self {
            width,
            height,
            stride_width: width,
            input_row_stride: width.saturating_mul(2),
            buf,
            isp_params: None,
            sensor_max: 1023.0,
            target_width: width,
            target_height: height,
            ccm_matrix: None,
            tone_params: default_tone_params(),
            bayer_gains: None,
            awb_gains: None,
            bayer_pattern: 0,
            analog_gain: 1.0,
            scene_change: 0.0,
            output_format: OutputFormat::default(),
            timestamp_ns: 0,
            lsc_gains: None,
            blc_values: None,
            warp_grid: None,
            warp_shading: None,
            input_buffer: None,
            output_buffer: None,
            input_ahb: None,
            output_ahb: None,
        }
    }

    /// Fill ccm/bayer/awb from a controller reference.
    pub fn with_controller(mut self, ctrl: &IspController) -> Self {
        self.ccm_matrix = Some(ctrl.get_ccm());
        self.awb_gains = Some(ctrl.get_awb_gains());
        self.tone_params = ctrl.get_tone_params();
        self
    }
}

/// Geometry and format needed to prepare a frame before its pixels arrive.
///
/// `cam_mnn::engine::MnnEngine::prepare()` writes the controller's current 3A
/// tensors and resizes/reserves a session. None of those values depend on the
/// sensor buffer, so a camera loop can call it while waiting for the next
/// capture.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PrepareParams {
    pub width: u32,
    pub height: u32,
    pub target_width: u32,
    pub target_height: u32,
    pub sensor_max: f32,
    pub bayer_pattern: i32,
    pub output_format: OutputFormat,
    /// AHB slot generation whose metadata was prepared. `run_prepared()`
    /// rejects a frame from a different generation.
    pub input_generation: u64,
    pub output_generation: u64,
}

impl<'a> From<&ProcessParams<'a>> for PrepareParams {
    fn from(p: &ProcessParams<'a>) -> Self {
        Self {
            width: p.width,
            height: p.height,
            target_width: p.target_width,
            target_height: p.target_height,
            sensor_max: p.sensor_max,
            bayer_pattern: p.bayer_pattern,
            output_format: p.output_format,
            input_generation: p.input_ahb.map_or(0, |b| b.generation()),
            output_generation: p.output_ahb.map_or(0, |b| b.generation()),
        }
    }
}

/// What the core asks an engine to build: the resolved profile, the input
/// geometry, and the two build-time knobs the core decides. Plain data —
/// no trait objects, no closures — so nothing but data crosses the
/// shared-object boundary at build time.
///
/// The engine constructs its own chain from `profile` (its own `cam-isp`
/// copy of the builders, or its own canonical builder); the core never
/// sees the blocks.
#[derive(Debug, Clone, Copy)]
pub struct ChainRequest {
    /// The resolved profile: stage flags, stats flags, fuse stages,
    /// downscales, rotate_mode, output_format default. `Copy` plain data.
    pub profile: PipelineProfile,
    /// Pipeline input extent (the sensor's active array, post-orientation
    /// as the core sees it). `build_blocks`/`build_stats_only_blocks`
    /// defensive-normalise `< 2` themselves (chain.rs:68-69, :309-310).
    pub width: u32,
    /// Pipeline input height.
    pub height: u32,
    /// Android Bayer pattern 0..=3; out-of-range falls back to RGGB with a
    /// log inside the builders (chain.rs:73-82).
    pub bayer_pattern: i32,
    /// The format the graph must emit AND the engine must decode — the two
    /// must agree or every pixel lands wrong silently (preview.rs:253-260).
    /// anw sets this from `crate::pipeline::OUTPUT_FORMAT` before build.
    pub output_format: OutputFormat,
    /// ONNX opset for graph composition (21 from anw, 18 from cam-ipa).
    /// Chain-less engines ignore it.
    pub opset_version: i64,
}

/// Runtime capabilities of a backend engine.
/// Queried before building pipelines to select optimal input mode.
#[derive(Debug, Clone)]
pub struct BackendCapabilities {
    /// Backend name (matches `IspEngine::backend_name()`).
    pub name: String,
    /// Whether the backend supports int16 native input directly.
    /// CPU, Vulkan, and OpenCL support int16; OpenGL may not.
    pub supports_native_int16: bool,
    /// Whether the backend supports fp16 storage for internal tensors.
    pub supports_fp16_storage: bool,
    /// Best guess at whether GPU acceleration is actually in use
    /// (vs CPU fallback in a container).
    pub has_gpu_acceleration: bool,
}

impl BackendCapabilities {
    /// Probe capabilities for a given backend name.
    /// Returns a conservative estimate based on known backend characteristics.
    pub fn probe(backend_name: &str) -> Self {
        let lower = backend_name.to_lowercase();
        let (native_int16, fp16, gpu) = if lower.contains("cpu") || lower.contains("neon") {
            (true, false, false)
        } else if lower.contains("vulkan") {
            (true, true, true)
        } else {
            (false, false, false)
        };
        Self {
            name: backend_name.to_string(),
            supports_native_int16: native_int16,
            supports_fp16_storage: fp16,
            has_gpu_acceleration: gpu,
        }
    }

    /// Returns `true` if NativeInt16 mode is recommended for this backend.
    /// NativeInt16 uses `preserve_input_type=true` and `UnpackMode::NativeInt16`.
    pub fn recommend_native_int16(&self) -> bool {
        self.supports_native_int16
    }

    /// Returns `true` if PackedInt32 mode should be used (fallback).
    pub fn recommend_packed_int32(&self) -> bool {
        !self.supports_native_int16
    }
}

/// Factory for creating an IspEngine instance.
/// Engine factory — creates engine instances for a specific backend.
///
/// The `priority` field determines selection order (higher = preferred).
/// This is separate from `IspEngine::priority()` which returns the
/// runtime-computed priority of a specific instance.
pub struct EngineFactory {
    pub name: &'static str,
    pub priority: i32,
    /// What engines this factory creates do with a frame.
    ///
    /// Declared here rather than queried from a created engine so selection
    /// can filter factories without constructing one (a GPU engine may
    /// initialize its device on construction).
    pub capabilities: EngineCapabilities,
    pub create_fn: Box<dyn Fn() -> Box<dyn IspEngine> + Send>,
}

impl fmt::Debug for EngineFactory {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        f.debug_struct("EngineFactory")
            .field("name", &self.name)
            .field("priority", &self.priority)
            .field("capabilities", &self.capabilities)
            .finish()
    }
}

/// What an engine actually does with a frame.
///
/// Lives in `cam-types` because it travels with a factory across the
/// shared-library registration ABI; re-exported here where engine selection
/// consumes it.
pub use cam_types::dynamic::EngineCapabilities;

/// Trait for an ISP processing engine.
///
/// Implementations compile an IspBlock chain into a fused model and run per-frame inference.
///
/// # Implementations
///
/// - `CpuEngine`: Pure CPU implementation (priority 70)
/// - `MnnEngine`: MNN-based GPU/NPU acceleration (priority 90)
/// - `OnnxEngine`: ONNX Runtime backend (priority 80)
///
/// # Lifecycle
///
/// ```text
/// 1. select_engine()  → Box<dyn IspEngine>
/// 2. engine.build(blocks, ...)  → compiles pipeline
/// 3. engine.process(params)  → IspFrame
/// ```
/// What an engine's built pipeline produces — the decode contract.
///
/// Derived at `build()` time from the chain's shape (does it contain a
/// display block? stats blocks?) via [`derive_pipeline_mode`], and exposed
/// through [`IspEngine::pipeline_mode`]. The engines' decode paths branch on
/// it: `StatsOnly` skips the display decode (there is no display tensor — the
/// output carries the stats for the controller feed), `FrameOnly` skips the
/// stats-side processing (the graph has no stats tensors), `Full` is the
/// traditional display+stats behaviour.
///
/// Orthogonal to [`EngineCapabilities`] (which classifies engines for
/// SELECTION — the neural rectifier `extracts_stats` as its INPUT) and to the
/// runtime `stats_enabled` readback gate (which controls whether stats are
/// read back to the host, independent of the chain's shape).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum PipelineMode {
    /// Display chain + aux stats blocks — the traditional behaviour.
    #[default]
    Full,
    /// Display chain only (no aux/stats blocks) — e.g. the no-stats FUSED
    /// perf chain.
    FrameOnly,
    /// Stats chain only (no display block) — the output carries the stats
    /// for the controller feed; the display fields stay empty.
    StatsOnly,
}

/// Derive the [`PipelineMode`] from an assembled chain.
///
/// Scans every block's [`IspBlock::kinds`]: a display block present →
/// display output; any stats-block kind present → stats output. The chain
/// walk must mirror the engine's own assembly (head + `next()` links, then
/// the aux blocks appended). A degenerate chain with neither falls back to
/// [`PipelineMode::Full`] (the historical default).
pub fn derive_pipeline_mode(chain: &[&dyn IspBlock]) -> PipelineMode {
    let mut has_display = false;
    let mut has_stats = false;
    for block in chain {
        for kind in block.kinds() {
            match kind {
                BlockKind::Display => has_display = true,
                BlockKind::StatsDownscale
                | BlockKind::ZoneStats
                | BlockKind::ChannelMeans
                | BlockKind::ToneStats
                | BlockKind::Histogram
                | BlockKind::Calibration => has_stats = true,
                _ => {}
            }
        }
    }
    match (has_display, has_stats) {
        (true, false) => PipelineMode::FrameOnly,
        (false, true) => PipelineMode::StatsOnly,
        _ => PipelineMode::Full,
    }
}

pub trait IspEngine: Send + Sync {
    /// Backend identifier (e.g., "CPU", "MNN/Vulkan", "ONNX")
    fn backend_name(&self) -> &'static str;

    /// Engine priority (higher = preferred). Used by select_engine().
    fn priority(&self) -> i32;

    /// What this engine does with a frame.
    ///
    /// Defaults to a full image engine. A coefficient-only engine (the neural
    /// rectifier) overrides this so the automatic image-engine selection
    /// skips it.
    fn capabilities(&self) -> EngineCapabilities {
        EngineCapabilities::default()
    }

    /// What the built pipeline produces — the decode contract.
    ///
    /// Defaults to [`PipelineMode::Full`] so engines that do not override it
    /// keep today's behaviour byte-identical. `build()` derives the mode from
    /// the chain via [`derive_pipeline_mode`]; the decode paths consult it
    /// (`StatsOnly` skips the display decode, `FrameOnly` the stats-side
    /// processing).
    fn pipeline_mode(&self) -> PipelineMode {
        PipelineMode::Full
    }

    /// Whether the engine has been built and is ready for inference.
    fn is_loaded(&self) -> bool;

    /// Downcast to `dyn Any` for engine-specific configuration before `build()`.
    ///
    /// Every engine MUST implement this (returning `self`) so callers can
    /// downcast to the concrete type. There is intentionally **no default**:
    /// a missing implementation would otherwise panic at runtime the first
    /// time a caller tries to downcast (see `integration.rs`).
    fn as_any(&self) -> &dyn std::any::Any;

    /// Mutable variant of [`IspEngine::as_any`].
    fn as_any_mut(&mut self) -> &mut dyn std::any::Any;

    /// Wait for every display pack this engine submitted but has not waited
    /// on yet (the deferred image-path pack waits).
    ///
    /// An engine may submit the pass that writes the display into the caller's
    /// output AHB and return from `process()` before that pass completed; this
    /// forces every outstanding pack to finish. Call it where no next frame
    /// follows — teardown, the end of a bench loop, a retiring slot — and
    /// before a frame whose AHB is about to be read without a
    /// [`DisplayCompletion`] handle to wait on. The default is a no-op for
    /// engines whose packs wait inline.
    ///
    /// This lives on `IspEngine` (not only [`GpuEngine`]) because `anw` loads
    /// engines through `dlopen` and rebuilds `Box<dyn IspEngine>` from the
    /// shared library's vtable: only this trait's methods cross that boundary.
    fn flush_pending_display(&self) {}

    /// Build the engine from a pipeline of blocks.
    ///
    /// Compiles the block chain into an executable model (ONNX/MNN/etc.)
    /// and prepares the engine for inference.
    ///
    /// # Arguments
    /// * `pipeline_head` - First block in the processing chain
    /// * `aux_blocks` - Additional blocks (stats, etc.)
    /// * `warp_block` - Optional geometric correction block
    /// * `opset_version` - ONNX opset version for model generation
    fn build(
        &mut self,
        pipeline_head: Box<dyn IspBlock>,
        aux_blocks: Vec<Box<dyn IspBlock>>,
        warp_block: Option<Box<dyn IspBlock>>,
        opset_version: i64,
    ) -> crate::error::IspResult<()>;

    /// Build the engine from a `ChainRequest` descriptor.
    ///
    /// Plain-data replacement for [`IspEngine::build`]: no `Box<dyn IspBlock>`
    /// crosses the shared-object boundary, so engine `.so`s can be built
    /// against a different cam-isp revision than the core as long as the
    /// descriptor layout matches. Engines construct their own chain from
    /// `req.profile` using their own `cam-isp` copy, then run their existing
    /// internal build path unchanged.
    ///
    /// Defaults to `Err(Unsupported)` so unmigrated engines keep compiling
    /// while the old `build` still works. Engines override this in C5 S3; the
    /// core switches to it at S4; `build` is removed at S5.
    ///
    /// ABI: added at `ENGINE_ABI_REVISION` 8, old `build` removed at revision 9.
    fn build_from(&mut self, req: ChainRequest) -> crate::error::IspResult<()> {
        let _ = req;
        Err(crate::error::IspError::Unsupported(
            "engine does not accept a ChainRequest yet".into(),
        ))
    }

    /// Access the ISP controller for reading AWB/AE/tone state.
    fn controller(&self) -> &Mutex<IspController>;

    /// Process a raw frame through the pipeline.
    ///
    /// Takes raw sensor data and returns a processed IspFrame.
    /// The engine applies all configured blocks in sequence.
    fn process(&self, params: &ProcessParams) -> crate::error::IspResult<IspFrame>;

    /// Process a frame with optional zero-copy I/O handles.
    ///
    /// The non-breaking wrapper around [`IspEngine::process`]: `io` travels
    /// beside `ProcessParams` because that struct is an exhaustive literal
    /// contract across every caller. An empty `io` keeps the engine's existing
    /// behavior. A non-empty `io` on an engine that has not adopted the
    /// handles is an explicit error, never a silent fallback: the caller
    /// would otherwise believe zero-copy happened.
    fn process_with_io(
        &self,
        params: &ProcessParams,
        io: &IspIo,
    ) -> crate::error::IspResult<IspFrame> {
        if io.is_empty() {
            return self.process(params);
        }
        Err(crate::error::IspError::Unsupported(
            "process_with_io: this engine does not consume IspIo handles yet".into(),
        ))
    }

    /// Process a frame with the metadata the controller derived from the
    /// previous frame's statistics.
    ///
    /// Image engines keep [`IspEngine::process`]: the default forwards to it
    /// and ignores `metadata`. A statistics engine (the neural rectifier)
    /// reads `metadata` as its model input and may still read `params.buf`
    /// when no statistics were measured.
    fn process_with_metadata(
        &self,
        params: &ProcessParams,
        _metadata: &cam_types::frame_metadata::FrameMetadata,
    ) -> crate::error::IspResult<IspFrame> {
        self.process(params)
    }

    // ── Engine-specific configuration ───────────────────────────────────
    //
    // These are object-safe hooks so a caller never has to downcast to a
    // concrete engine (a downcast cannot work across a shared-library
    // boundary). Engines that have nothing to configure keep the defaults.

    /// Share the 3A controller with another engine instance.
    ///
    /// Two engines run ping-pong on one controller: the measuring engine
    /// updates it and the other consumes the tuned AWB/CCM/tone state.
    fn share_controller(&mut self, _controller: &std::sync::Arc<Mutex<IspController>>) {}

    /// Whether this engine updates the shared controller from its statistics.
    fn set_stats_enabled(&mut self, _enabled: bool) {}

    /// Whether this engine updates the shared controller from its statistics.
    ///
    /// Defaults to `true`. Engines whose graph has no stats branch (tract's R3
    /// composition, `profile_blocks_without_stats`) or whose feed was disabled
    /// with `set_stats_enabled(false)` return `false`, so the worker can select
    /// the camera-SDK stats fallback instead of relying on the A/B slot
    /// convention.
    fn stats_enabled(&self) -> bool {
        true
    }

    /// Tell the engine whether its graph normalizes at input.
    ///
    /// With normalization at display there is no NormalizeBlock, so the graph
    /// stays in raw sensor counts and the engine scales the display weights
    /// and the clamp bounds itself.
    fn set_normalizes_at_input(&mut self, _normalize: bool) {}

    /// Compile the graph's kernels now instead of on the first frame.
    fn warm_up(&self, _width: u32, _height: u32) {}

    /// Load a model from a filesystem path. Returns true on success.
    ///
    /// The object-safe counterpart of [`ControllerApi::load_model`]: a caller
    /// cannot downcast to the concrete engine across a shared-library
    /// boundary, so engines that own a model expose loading here. Engines
    /// without a model keep the default.
    ///
    /// [`ControllerApi::load_model`]: crate::controller_api::ControllerApi::load_model
    fn load_model(&mut self, _path: &str) -> bool {
        false
    }

    /// Load a model from memory. Returns true on success.
    ///
    /// The in-memory twin of [`IspEngine::load_model`], used by tests and by
    /// callers that already hold the model bytes.
    fn load_model_bytes(&mut self, _bytes: &[u8]) -> bool {
        false
    }

    /// The GPU capability, when this engine owns a GPU runtime.
    ///
    /// Downcasting to the concrete engine cannot cross a shared-library
    /// boundary, so the GPU-facing hooks live in [`GpuEngine`] and are
    /// reached through here. Non-GPU engines return `None`.
    fn as_gpu(&self) -> Option<&dyn GpuEngine> {
        None
    }

    /// The AHB I/O capability, when this engine reads and writes the caller's
    /// Android hardware buffers directly.
    ///
    /// Same reason as [`IspEngine::as_gpu`]: the engine may be loaded from a
    /// shared library, where a concrete-type downcast cannot cross the
    /// boundary. Engines that do not touch AHBs return `None`.
    fn as_ahb(&self) -> Option<&dyn AhbEngine> {
        None
    }
}

/// The AHB I/O an engine performs directly on the caller's buffers.
///
/// Reached through [`IspEngine::as_ahb`] instead of a concrete-type downcast,
/// mirroring [`GpuEngine`]: the engine may live in a shared object, so the
/// capability must be dispatched through the trait object.
pub trait AhbEngine: Send + Sync {
    /// The engine writes its display into `ProcessParams::output_ahb`, so the
    /// worker must hand that buffer's lease to the presenter instead of
    /// expecting owned bytes in the returned frame.
    fn output_handoff(&self) -> bool;

    /// Output extent `(width, height)` this engine will write for an input
    /// frame of `input`, when the pipeline (not the frame) fixes it.
    ///
    /// The worker sizes the output AHB from this before the first finished
    /// frame and after a capture change, instead of assuming the capture
    /// extent. An engine whose output geometry follows the caller's target
    /// keeps the default: `None` means "not stated", and the worker falls
    /// back to the capture geometry.
    fn output_extent(&self, _input: (u32, u32)) -> Option<(u32, u32)> {
        None
    }
}

/// One frame's deferred display-pack wait.
///
/// An engine may submit the pass that writes the display into the caller's
/// output AHB and return from `process()` before that pass completed, so the
/// frame's AHB is only safe to read once this handle has been waited. The
/// presenter waits it at its frame-acquire point — before it maps, blits or
/// hands the AHB to the compositor — because the AHB fence tokens carry no
/// acquire fence (`AhbView::binding()` reports `acquire = -1`).
///
/// `wait` is idempotent: whoever waits first performs the blocking wait (and
/// records the telemetry), every later caller returns only once the pack's
/// writes reached the AHB. Implementations must be `Send + Sync` — the handle
/// travels from the worker thread that ran `process()` to the presenting
/// thread.
pub trait DisplayCompletion: Send + Sync {
    /// Block until this frame's display pack completed.
    fn wait(&self);
}

/// The GPU-facing part of an engine: AHB staging on the engine's own GPU.
///
/// The engine owns every `wgpu` type. Callers hand it plain data - an
/// `AHardwareBuffer` pointer with its byte range and extent - and the engine
/// does the AHB import, the compute pass and the GPU wait internally. That
/// keeps the caller free of a `wgpu` dependency, and only the engine's own
/// wgpu instance ever touches its device (sharing `wgpu` types across a
/// shared-object boundary is unsound unless both sides link the same crate
/// instance).
///
/// All methods are optional: an engine without GPU staging keeps the
/// defaults, and the caller falls back to its host paths.
pub trait GpuEngine: Send + Sync {
    /// Deinterleave (or verbatim-copy) the camera AHB into the staged input
    /// tensor.
    ///
    /// `ahb` is the camera `AHardwareBuffer`, `len` its byte size,
    /// `width`x`height` the frame extent and `row_stride` the source row pitch
    /// in bytes. Waits for the GPU before returning, so the caller may release
    /// the AHB as soon as this returns; the next frame the engine processes
    /// then reads the staged tensor instead of the host input.
    ///
    /// # Safety
    /// `ahb` must be a live `AHardwareBuffer` of at least `len` bytes, kept
    /// alive for the whole call.
    unsafe fn fill_input_from_ahb(
        &self,
        _ahb: *mut std::ffi::c_void,
        _len: usize,
        _width: u32,
        _height: u32,
        _row_stride: u32,
    ) -> Result<(), String> {
        Err("AHB GPU input staging is not supported by this engine".into())
    }

    /// Import the output AHB for the GPU display pack.
    ///
    /// After this succeeds, [`GpuEngine::pack_display_to_ahb`] can write the
    /// display tensor of the next processed frame into it. `ahb` is the output
    /// slot's `AHardwareBuffer` and `len` its byte size. An error means the
    /// AHB cannot be imported, so the caller falls back to its CPU window
    /// before running inference.
    ///
    /// # Safety
    /// `ahb` must be a live `AHardwareBuffer` of at least `len` bytes, kept
    /// alive until the pack of the next processed frame is done.
    unsafe fn prepare_output_ahb(
        &self,
        _ahb: *mut std::ffi::c_void,
        _len: usize,
    ) -> Result<(), String> {
        Err("AHB GPU output is not supported by this engine".into())
    }

    /// Pack the staged display tensor into the AHB prepared by
    /// [`GpuEngine::prepare_output_ahb`].
    ///
    /// Returns the written extent, or `None` when the last frame left no
    /// display tensor to pack (e.g. the engine already wrote the AHB itself).
    fn pack_display_to_ahb(&self) -> Result<Option<(u32, u32)>, String> {
        Ok(None)
    }

    /// Wait for every display pack this engine submitted but has not waited
    /// on yet (the image path's deferred pack waits).
    ///
    /// Engines that defer the pack wait bound the unwaited set themselves (a
    /// backpressure valve inside the pack path waits the oldest once too many
    /// are in flight), so this only has to run where no next frame follows:
    /// teardown, a bench after its frame loop, a slot about to be retired,
    /// and — while no [`DisplayCompletion`] handle travels to the presenter —
    /// right after `process()` and before the frame's AHB is handed on.
    /// No-op default for engines whose packs wait inline.
    fn flush_pending_display(&self) {}

    /// The newest pack this engine submitted but has not waited on — the pack
    /// of the frame just processed, when that frame took the deferred image
    /// path.
    ///
    /// `None` when this frame left no unwaited pack. The handle lets the
    /// frame's consumer wait at its acquire point instead of the producer
    /// flushing synchronously, so the pack wait can overlap the next frame's
    /// work. NOTE: this does not yet cross the `dlopen` boundary `anw` loads
    /// engines through (only `IspEngine`'s vtable is rebuilt there), so the
    /// producer-side flush is the interim correctness path; carrying the
    /// handle to the presenter is a recorded ROADMAP follow-up.
    fn display_completion(&self) -> Option<Arc<dyn DisplayCompletion>> {
        None
    }

    /// Run the marker-gated output-capability probe on this engine's GPU:
    /// import `ahb` as a storage buffer, GPU-write and verify it, then import
    /// it as a sampled texture and verify the GPU-written pattern is visible.
    ///
    /// Debug-only; the caller gates it on the output-probe marker. Errors are
    /// reported, never fatal.
    ///
    /// # Safety
    /// `ahb` must be a live `AHardwareBuffer` covering `width`x`height`
    /// RGBA8 pixels, kept alive for the whole call.
    unsafe fn probe_ahb_output(
        &self,
        _ahb: *mut std::ffi::c_void,
        _width: u32,
        _height: u32,
    ) -> Result<(), String> {
        Err("GPU output probe is not supported by this engine".into())
    }
}

/// Global registry of engine factories.
///
/// Maintains a priority-ordered map of registered backends.
/// Thread-safe: all operations go through a Mutex.
static REGISTRY: std::sync::LazyLock<Mutex<EngineRegistry>> =
    std::sync::LazyLock::new(|| Mutex::new(EngineRegistry::new()));

/// Priority-ordered collection of engine factories.
/// Uses ``BTreeMap`` so iteration is always in priority order (ascending).
struct EngineRegistry {
    /// Map from priority → factory. Priority value is negated on insertion
    /// so iteration yields highest-priority first.
    factories: BTreeMap<i32, EngineFactory>,
    /// Counter to break ties for engines with equal priority.
    next_id: i32,
}

impl EngineRegistry {
    fn new() -> Self {
        Self {
            factories: BTreeMap::new(),
            next_id: 0,
        }
    }

    /// Insert a factory, generating a unique key from ``-priority`` + tiebreaker.
    /// Iterating ``factories.values()`` yields highest-priority first.
    ///
    /// A factory with an existing name replaces it: a dynamically loaded
    /// engine library registers after the core, and a name must resolve to
    /// exactly one engine.
    fn insert(&mut self, factory: EngineFactory) {
        self.factories
            .retain(|_, existing| existing.name != factory.name);
        let key = -factory.priority * 10000 + self.next_id;
        self.next_id += 1;
        self.factories.insert(key, factory);
    }

    fn remove_by_name(&mut self, name: &str) {
        self.factories.retain(|_, f| f.name != name);
    }

    fn all(&self) -> impl Iterator<Item = &EngineFactory> {
        self.factories.values()
    }

    fn len(&self) -> usize {
        self.factories.len()
    }

    /// Comma-separated registered engine names, for diagnostics.
    fn names_csv(&self) -> String {
        self.all()
            .map(|factory| factory.name)
            .collect::<Vec<_>>()
            .join(", ")
    }
}

/// Register an engine factory.
///
/// Called when an engine registers itself: the static `register()` paths
/// (`cam_mnn::register()`, `cam_vulkan::register()`), the dynamic engine
/// loader (`libcam_*.so` hosts), and tests (`cpu::register_cpu_engine()`).
/// `cam_isp::init()` no longer registers any engine (C3, core rlib inventory).
pub fn register_engine(factory: EngineFactory) {
    let mut registry = REGISTRY
        .lock()
        .expect("Engine registry mutex poisoned - previous thread panicked during init");
    let name = factory.name;
    let priority = factory.priority;
    registry.insert(factory);
    info!(
        "Registered engine: {} (priority={}, total={})",
        name,
        priority,
        registry.len()
    );
}

/// Every registered engine name, highest priority first.
///
/// A caller uses this to fall back to the next engine when the preferred one
/// cannot build the pipeline.
pub fn engine_names() -> Vec<&'static str> {
    let registry = REGISTRY
        .lock()
        .expect("Engine registry mutex poisoned - previous thread panicked during init");
    registry.all().map(|factory| factory.name).collect()
}

/// Unregister an engine factory by name.
///
/// Returns ``true`` if an engine was removed.
pub fn unregister_engine(name: &str) -> bool {
    let mut registry = REGISTRY
        .lock()
        .expect("Engine registry mutex poisoned - previous thread panicked during init");
    let len_before = registry.len();
    registry.remove_by_name(name);
    let removed = registry.len() < len_before;
    if removed {
        info!("Unregistered engine: {} (total={})", name, registry.len());
    }
    removed
}

/// Every registered engine name that provides `caps`, highest priority first.
///
/// Reads each factory's declared [`EngineCapabilities`]; it never constructs
/// an engine. This runs on every startup (the candidate list), and creating a
/// GPU engine can initialize its device - the DirectVulkan context takes
/// minutes on device - even when another engine is selected.
pub fn engine_names_with(caps: EngineCapabilities) -> Vec<&'static str> {
    let registry = REGISTRY
        .lock()
        .expect("Engine registry mutex poisoned - previous thread panicked during init");
    registry
        .all()
        .filter(|factory| factory.capabilities.satisfies(caps))
        .map(|factory| factory.name)
        .collect()
}

/// Select the best available engine by priority.
///
/// Returns the highest-priority engine that can be created **and** is a full
/// image engine: the neural rectifier registers at a high priority but only
/// predicts coefficients, so it must never win the automatic image-engine
/// selection ([`select_engine_with`] is the general form).
pub fn select_engine() -> Option<Box<dyn IspEngine>> {
    select_engine_with(EngineCapabilities::image())
}

/// Select the highest-priority engine that provides `caps`.
///
/// A named selection ([`select_engine_by_name`]) deliberately skips this
/// filter: asking for an engine by name is an explicit opt-in.
pub fn select_engine_with(caps: EngineCapabilities) -> Option<Box<dyn IspEngine>> {
    let registry = REGISTRY
        .lock()
        .expect("Engine registry mutex poisoned - previous thread panicked during init");
    for factory in registry.all() {
        // Filter on the declared capabilities first: an engine whose factory
        // cannot satisfy the request is never constructed (its device may
        // initialize on construction).
        if !factory.capabilities.satisfies(caps) {
            continue;
        }
        let engine = (factory.create_fn)();
        info!(
            "Trying engine: {} (priority={})",
            factory.name, factory.priority
        );
        if engine.priority() > 0 {
            return Some(engine);
        }
    }
    None
}
// TODO(engine-seams): engine selection is priority-ordered (burn 120 > tract 110 > mnn 99 > cpu 70)
// via engine_loader::candidate_names and select_engine_by_name; the softisp-engine marker file
// forces a name (anw/src/app/engine_select.rs:14-29). Confirm the selected engine can build the
// LITE chain (use_gpu_split_head) before switching, since a failed build falls through to the next
// priority. See docs/isp/20261219-engine-profile-matrix.md

/// Select a specific engine by name, or `"auto"` for best available.
///
/// `"auto"` is matched exactly (case-sensitively) and delegates to
/// [`select_engine`]: the highest-priority registered engine whose runtime
/// priority is positive and whose capabilities satisfy
/// [`EngineCapabilities::image`].
///
/// Any other name is matched case-insensitively against the registered
/// factory names, exact match first:
///
/// 1. **Exact match** - the query equals a registered name. That engine is
///    selected regardless of priority: an exact name never loses to a
///    higher-priority engine whose name merely starts with it.
/// 2. **Family-prefix fallback** - only when nothing matches exactly, the
///    query is treated as a family name and the first registered name that
///    *starts with* it wins (registry order: highest factory priority first,
///    insertion order breaking ties). This keeps the dual-instance families
///    (`mnn`, `mnn_vulkan`, `burn`, `direct_vulkan`) selectable by one name;
///    a fallback selection is logged so it is visible, not accidental.
///
/// A mid-string substring does not match (`"vulkan"` resolves nothing), and
/// neither does a query longer than every registered name. An empty query
/// resolves nothing. An unmatched query logs a warning listing the available
/// engine names and returns `None`.
///
/// Name selection deliberately bypasses the automatic-selection gates
/// ([`select_engine_with`]'s positive-priority and capability filters):
/// asking for an engine by name is an explicit opt-in (this is how the
/// opt-in-only direct Vulkan engines are selected).
///
/// Test helpers that must pin one exact engine should still resolve the
/// registered name first (exact → case-insensitive exact → prefix) and pass
/// that resolved name: the family-prefix fallback is a convenience for
/// callers, not a pin.
pub fn select_engine_by_name(name: &str) -> Option<Box<dyn IspEngine>> {
    if name == "auto" {
        return select_engine();
    }
    let registry = REGISTRY
        .lock()
        .expect("Engine registry mutex poisoned - previous thread panicked during init");
    if name.is_empty() {
        warn!("No engine named '' (available: {})", registry.names_csv());
        return None;
    }
    let matched = registry
        .all()
        .find(|factory| factory.name.eq_ignore_ascii_case(name))
        .map(|factory| (factory, false))
        .or_else(|| {
            let lower = name.to_lowercase();
            registry
                .all()
                .find(|factory| factory.name.to_lowercase().starts_with(&lower))
                .map(|factory| (factory, true))
        });
    let Some((factory, family_fallback)) = matched else {
        warn!(
            "No engine named '{}' (available: {})",
            name,
            registry.names_csv()
        );
        return None;
    };
    let engine = (factory.create_fn)();
    if family_fallback {
        info!(
            "Selected engine by family prefix: {} -> {} (priority={})",
            name, factory.name, factory.priority
        );
    } else {
        info!(
            "Selected engine: {} (priority={})",
            factory.name, factory.priority
        );
    }
    // Named selection is an explicit opt-in and must not apply the
    // auto-selection priority gate (direct Vulkan is opt-in only).
    Some(engine)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn pipeline_mode_derives_from_chain_shape() {
        use crate::blocks::{DisplayBlock, ZoneStatsBlock};
        let display = DisplayBlock::new(960);
        let stats = ZoneStatsBlock::new(8, 8);

        // Full: display + stats blocks — the traditional chain.
        let chain_full: Vec<&dyn IspBlock> = vec![&display, &stats];
        assert_eq!(derive_pipeline_mode(&chain_full), PipelineMode::Full);

        // FrameOnly: display only — the no-stats perf chain.
        let chain_frame: Vec<&dyn IspBlock> = vec![&display];
        assert_eq!(derive_pipeline_mode(&chain_frame), PipelineMode::FrameOnly);

        // StatsOnly: stats only — the stats-only chain.
        let chain_stats: Vec<&dyn IspBlock> = vec![&stats];
        assert_eq!(derive_pipeline_mode(&chain_stats), PipelineMode::StatsOnly);

        // Degenerate (empty) chain → Full, the historical default.
        let chain_empty: Vec<&dyn IspBlock> = vec![];
        assert_eq!(derive_pipeline_mode(&chain_empty), PipelineMode::Full);

        // The trait accessor's default keeps non-overriding engines on Full.
        assert_eq!(PipelineMode::default(), PipelineMode::Full);
    }

    #[test]
    fn test_output_format_channel_count() {
        assert_eq!(OutputFormat::Rgb.channel_count(), 3);
        assert_eq!(OutputFormat::Rgba.channel_count(), 4);
        assert_eq!(OutputFormat::FloatRgb.channel_count(), 3);
        assert_eq!(OutputFormat::FloatBgra.channel_count(), 4);
        assert_eq!(OutputFormat::PackedRgb.channel_count(), 1);
        assert_eq!(OutputFormat::Float16Rgb.channel_count(), 3);
        assert_eq!(OutputFormat::Float16Bgra.channel_count(), 4);
    }

    #[test]
    fn test_output_format_bytes_per_pixel() {
        assert_eq!(OutputFormat::Rgb.bytes_per_pixel(), 3);
        assert_eq!(OutputFormat::Rgba.bytes_per_pixel(), 4);
        assert_eq!(OutputFormat::FloatRgb.bytes_per_pixel(), 12);
        assert_eq!(OutputFormat::FloatBgra.bytes_per_pixel(), 16);
        assert_eq!(OutputFormat::PackedRgb.bytes_per_pixel(), 4);
        assert_eq!(OutputFormat::Float16Rgb.bytes_per_pixel(), 6);
        assert_eq!(OutputFormat::Float16Bgra.bytes_per_pixel(), 8);
    }

    #[test]
    fn test_output_format_is_fp16() {
        assert!(!OutputFormat::Rgb.is_fp16());
        assert!(!OutputFormat::FloatRgb.is_fp16());
        assert!(OutputFormat::Float16Rgb.is_fp16());
        assert!(OutputFormat::Float16Bgra.is_fp16());
    }

    #[test]
    fn test_output_format_is_raw_output() {
        // Graph-native layouts: the bytes MNN writes are the bytes the
        // consumer reads, so the engine must not narrow them.
        assert!(OutputFormat::FloatRgb.is_raw_output());
        assert!(OutputFormat::FloatBgra.is_raw_output());
        assert!(OutputFormat::Float16Rgb.is_raw_output());
        assert!(OutputFormat::Float16Bgra.is_raw_output());
        assert!(OutputFormat::PackedRgb.is_raw_output());

        // u8 display formats: the graph emits f32 [0,255] and the engine
        // truncates, so these are NOT raw.
        assert!(!OutputFormat::Bgra.is_raw_output());
        assert!(!OutputFormat::Rgba.is_raw_output());
        assert!(!OutputFormat::Argb.is_raw_output());
        assert!(!OutputFormat::Abgr.is_raw_output());
        assert!(!OutputFormat::Rgb.is_raw_output());
        assert!(!OutputFormat::Bgr.is_raw_output());
    }

    #[test]
    fn test_process_params_new() {
        let data = vec![0u8; 64];
        let p = ProcessParams::new(8, 8, &data);
        assert_eq!(p.width, 8);
        assert_eq!(p.height, 8);
        assert_eq!(p.buf.len(), 64);
    }

    #[test]
    fn test_prepare_params_from_process_params() {
        let data = vec![0u8; 64];
        let mut p = ProcessParams::new(8, 8, &data);
        p.target_width = 4;
        p.target_height = 2;
        p.sensor_max = 4095.0;
        p.bayer_pattern = 2;
        p.output_format = OutputFormat::PackedRgb;

        let prep = PrepareParams::from(&p);
        assert_eq!(prep.width, 8);
        assert_eq!(prep.height, 8);
        assert_eq!(prep.target_width, 4);
        assert_eq!(prep.target_height, 2);
        assert_eq!(prep.sensor_max, 4095.0);
        assert_eq!(prep.bayer_pattern, 2);
        assert_eq!(prep.output_format, OutputFormat::PackedRgb);
    }

    #[test]
    fn test_prepare_params_carries_ahb_generation() {
        let data = vec![0u8; 64];
        let mut p = ProcessParams::new(8, 8, &data);
        p.input_ahb = Some(AhbBinding::new(
            std::ptr::null_mut(),
            64,
            cam_types::AhbFenceTokens::new(3, -1, 17),
        ));
        p.output_ahb = Some(AhbBinding::new(
            std::ptr::null_mut(),
            64,
            cam_types::AhbFenceTokens::new(-1, 4, 18),
        ));
        let prep = PrepareParams::from(&p);
        assert_eq!(prep.input_generation, 17);
        assert_eq!(prep.output_generation, 18);
    }

    #[test]
    fn test_prepare_params_detects_geometry_change() {
        let data = vec![0u8; 64];
        let p = ProcessParams::new(8, 8, &data);
        let prep = PrepareParams::from(&p);
        let mut changed = p;
        changed.height = 9;
        assert_ne!(prep, PrepareParams::from(&changed));
    }

    #[test]
    fn test_default_tone_params() {
        let tp = default_tone_params();
        assert!(tp.contrast >= 0.0 && tp.contrast <= 2.0);
    }

    #[test]
    fn test_select_engine() {
        crate::init();
        // C3 (core rlib inventory): `init()` no longer registers the CPU
        // engine; tests register it explicitly (dynamic hosts load
        // `libcam_cpu.so` instead).
        crate::cpu::register_cpu_engine();
        let engine = select_engine();
        assert!(engine.is_some());
    }

    #[test]
    fn test_engine_capabilities_default_is_image() {
        let caps = EngineCapabilities::default();
        assert_eq!(caps, EngineCapabilities::image());
        assert!(caps.processes_frames);
        assert!(!caps.extracts_stats);
        assert!(caps.applies_coefficients);
    }

    #[test]
    fn test_engine_capabilities_satisfies() {
        let image = EngineCapabilities::image();
        let stats_only = EngineCapabilities {
            processes_frames: false,
            extracts_stats: true,
            applies_coefficients: true,
        };
        assert!(image.satisfies(image));
        assert!(stats_only.satisfies(stats_only));
        assert!(!stats_only.satisfies(image));
        assert!(!image.satisfies(stats_only));
    }

    #[test]
    fn ahb_capability_is_reached_without_a_backend_name() {
        // A probe with a deliberately unrelated backend name: the worker must
        // learn the AHB contract from the capability, never from the name.
        struct AhbProbe;
        impl AhbEngine for AhbProbe {
            fn output_handoff(&self) -> bool {
                true
            }
        }
        struct Probe {
            ahb: AhbProbe,
            controller: Mutex<IspController>,
        }
        impl IspEngine for Probe {
            fn backend_name(&self) -> &'static str {
                "unrelated_engine_name"
            }
            fn priority(&self) -> i32 {
                0
            }
            fn is_loaded(&self) -> bool {
                true
            }
            fn as_any(&self) -> &dyn std::any::Any {
                self
            }
            fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
                self
            }
            fn as_ahb(&self) -> Option<&dyn AhbEngine> {
                Some(&self.ahb)
            }
            fn controller(&self) -> &Mutex<IspController> {
                &self.controller
            }
            fn build(
                &mut self,
                _pipeline_head: Box<dyn IspBlock>,
                _aux_blocks: Vec<Box<dyn IspBlock>>,
                _warp_block: Option<Box<dyn IspBlock>>,
                _opset_version: i64,
            ) -> crate::error::IspResult<()> {
                Ok(())
            }
            fn process(&self, _params: &ProcessParams) -> crate::error::IspResult<IspFrame> {
                Err(crate::error::IspError::Unsupported("probe".into()))
            }
        }
        let probe = Probe {
            ahb: AhbProbe,
            controller: Mutex::new(IspController::new()),
        };
        assert_eq!(probe.backend_name(), "unrelated_engine_name");
        assert!(probe.as_ahb().is_some_and(|ahb| ahb.output_handoff()));
    }

    /// Minimal engine whose only interesting property is its capability set.
    struct CapabilityProbe {
        caps: EngineCapabilities,
        controller: Mutex<IspController>,
    }

    impl IspEngine for CapabilityProbe {
        fn backend_name(&self) -> &'static str {
            "capability_probe"
        }
        fn priority(&self) -> i32 {
            0
        }
        fn capabilities(&self) -> EngineCapabilities {
            self.caps
        }
        fn is_loaded(&self) -> bool {
            true
        }
        fn as_any(&self) -> &dyn std::any::Any {
            self
        }
        fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
            self
        }
        fn controller(&self) -> &Mutex<IspController> {
            &self.controller
        }
        fn build(
            &mut self,
            _pipeline_head: Box<dyn IspBlock>,
            _aux_blocks: Vec<Box<dyn IspBlock>>,
            _warp_block: Option<Box<dyn IspBlock>>,
            _opset_version: i64,
        ) -> crate::error::IspResult<()> {
            Ok(())
        }
        fn process(&self, _params: &ProcessParams) -> crate::error::IspResult<IspFrame> {
            Err(crate::error::IspError::Unsupported(
                "capability probe".into(),
            ))
        }
    }

    #[test]
    fn test_engine_names_with_filters_by_capability() {
        register_engine(EngineFactory {
            name: "test_capability_image",
            priority: 0,
            capabilities: EngineCapabilities::image(),
            create_fn: Box::new(|| {
                Box::new(CapabilityProbe {
                    caps: EngineCapabilities::image(),
                    controller: Mutex::new(IspController::new()),
                }) as Box<dyn IspEngine>
            }),
        });
        register_engine(EngineFactory {
            name: "test_capability_stats",
            priority: 0,
            capabilities: EngineCapabilities {
                processes_frames: false,
                extracts_stats: true,
                applies_coefficients: true,
            },
            create_fn: Box::new(|| {
                Box::new(CapabilityProbe {
                    caps: EngineCapabilities {
                        processes_frames: false,
                        extracts_stats: true,
                        applies_coefficients: true,
                    },
                    controller: Mutex::new(IspController::new()),
                }) as Box<dyn IspEngine>
            }),
        });

        let image_names = engine_names_with(EngineCapabilities::image());
        assert!(image_names.contains(&"test_capability_image"));
        assert!(!image_names.contains(&"test_capability_stats"));

        let stats_names = engine_names_with(EngineCapabilities {
            processes_frames: false,
            extracts_stats: true,
            applies_coefficients: true,
        });
        assert!(stats_names.contains(&"test_capability_stats"));

        unregister_engine("test_capability_image");
        unregister_engine("test_capability_stats");
    }

    /// A capability set no other test asks for, so a concurrently registered
    /// probe can only be constructed by its own test.
    const PROBE_CAPS: EngineCapabilities = EngineCapabilities {
        processes_frames: true,
        extracts_stats: true,
        applies_coefficients: false,
    };

    /// `engine_names_with` must read the factory's declared capabilities and
    /// never call `create_fn` - constructing an engine can initialize a GPU
    /// device.
    #[test]
    fn test_engine_names_with_does_not_construct() {
        register_engine(EngineFactory {
            name: "test_declared_caps_probe",
            priority: 0,
            capabilities: PROBE_CAPS,
            create_fn: Box::new(|| panic!("engine_names_with must not construct engines")),
        });

        let names = engine_names_with(PROBE_CAPS);
        assert!(names.contains(&"test_declared_caps_probe"));

        unregister_engine("test_declared_caps_probe");
    }

    /// `select_engine_with` must filter on the declared capabilities before
    /// constructing: a factory that cannot satisfy the request is skipped.
    #[test]
    fn test_select_engine_with_filters_before_constructing() {
        register_engine(EngineFactory {
            name: "test_select_caps_probe",
            priority: i32::MAX,
            capabilities: PROBE_CAPS,
            create_fn: Box::new(|| {
                panic!("select_engine_with must not construct an engine it can filter out")
            }),
        });

        // PROBE_CAPS lacks `applies_coefficients`, so it cannot be an image
        // engine; the probe's `create_fn` would panic if it were called.
        let _ = select_engine_with(EngineCapabilities::image());

        unregister_engine("test_select_caps_probe");
    }

    /// Minimal engine whose identity is its registered name, so the
    /// selection tests can tell apart which factory won.
    struct NamedProbe {
        name: &'static str,
        priority: i32,
        controller: Mutex<IspController>,
    }

    impl IspEngine for NamedProbe {
        fn backend_name(&self) -> &'static str {
            self.name
        }
        fn priority(&self) -> i32 {
            self.priority
        }
        fn is_loaded(&self) -> bool {
            true
        }
        fn as_any(&self) -> &dyn std::any::Any {
            self
        }
        fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
            self
        }
        fn controller(&self) -> &Mutex<IspController> {
            &self.controller
        }
        fn build(
            &mut self,
            _pipeline_head: Box<dyn IspBlock>,
            _aux_blocks: Vec<Box<dyn IspBlock>>,
            _warp_block: Option<Box<dyn IspBlock>>,
            _opset_version: i64,
        ) -> crate::error::IspResult<()> {
            Ok(())
        }
        fn process(&self, _params: &ProcessParams) -> crate::error::IspResult<IspFrame> {
            Err(crate::error::IspError::Unsupported(
                "named selection probe".into(),
            ))
        }
    }

    /// Register a [`NamedProbe`] factory; the probe reports `name` as its
    /// backend name and `priority` as its runtime priority.
    fn register_named_probe(name: &'static str, priority: i32) {
        register_engine(EngineFactory {
            name,
            priority,
            capabilities: EngineCapabilities::image(),
            create_fn: Box::new(move || {
                Box::new(NamedProbe {
                    name,
                    priority,
                    controller: Mutex::new(IspController::new()),
                }) as Box<dyn IspEngine>
            }),
        });
    }

    /// Pins the documented matching semantics of [`select_engine_by_name`]:
    /// case-insensitive exact match first, family-prefix fallback second,
    /// mid-string substrings never, unknown/empty name → ``None``, and the
    /// case-sensitive ``"auto"`` special case.
    #[test]
    fn test_select_engine_by_name_exact_prefix_and_case() {
        register_named_probe("test_sel_probe_Partial_Target", 1);

        // Exact query, any case, resolves the registered name.
        for query in [
            "test_sel_probe_Partial_Target",
            "TEST_SEL_PROBE_PARTIAL_TARGET",
            "test_sel_probe_partial_target",
        ] {
            let engine = select_engine_by_name(query).expect("exact query must match");
            assert_eq!(engine.backend_name(), "test_sel_probe_Partial_Target");
        }

        // Family-prefix fallback: no name equals the query, but a registered
        // name starts with it.
        let engine = select_engine_by_name("test_sel_probe").expect("family prefix must match");
        assert_eq!(engine.backend_name(), "test_sel_probe_Partial_Target");

        // Mid-string substrings do NOT match: the query must be a prefix.
        assert!(
            select_engine_by_name("partial_target").is_none(),
            "a mid-string substring must not match"
        );

        // A query longer than the registered name does not match either.
        assert!(
            select_engine_by_name("test_sel_probe_Partial_Target_and_more").is_none(),
            "a query must be a prefix of the name, not longer than it"
        );

        // Unknown name → None.
        assert!(select_engine_by_name("zz_no_such_engine_registered_zz").is_none());

        // Empty query → None (it is a prefix of every name, so it is
        // rejected explicitly instead of matching everything).
        assert!(select_engine_by_name("").is_none());

        // "auto" is matched exactly (case-sensitively): "AUTO" is a plain
        // query, and no registered name starts with "auto".
        assert!(
            select_engine_by_name("AUTO").is_none(),
            "\"auto\" is case-sensitive; \"AUTO\" is a plain (non-matching) query"
        );

        unregister_engine("test_sel_probe_Partial_Target");
    }

    /// Pins that an exact name beats a higher-priority family member: the
    /// prefix fallback never hijacks an exact match.
    #[test]
    fn test_select_engine_by_name_exact_wins_over_higher_priority_prefix() {
        register_named_probe("test_sel_exact_win", 1);
        register_named_probe("test_sel_exact_win_extended", 100);

        let engine = select_engine_by_name("test_sel_exact_win").expect("exact name");
        assert_eq!(
            engine.backend_name(),
            "test_sel_exact_win",
            "the exact name must win over a higher-priority name that merely starts with it"
        );

        // Case-insensitive exact match keeps the same precedence.
        let engine = select_engine_by_name("TEST_SEL_EXACT_WIN").expect("exact name, any case");
        assert_eq!(engine.backend_name(), "test_sel_exact_win");

        // The longer name stays reachable exactly.
        let engine =
            select_engine_by_name("test_sel_exact_win_extended").expect("exact longer name");
        assert_eq!(engine.backend_name(), "test_sel_exact_win_extended");

        unregister_engine("test_sel_exact_win");
        unregister_engine("test_sel_exact_win_extended");
    }

    /// Pins the family-prefix fallback: with no exact match, the first
    /// registered name starting with the query wins in priority order.
    #[test]
    fn test_select_engine_by_name_family_prefix_fallback() {
        register_named_probe("test_sel_family_a", 10);
        register_named_probe("test_sel_family_b", 20);

        let engine = select_engine_by_name("test_sel_family").expect("family prefix");
        assert_eq!(engine.backend_name(), "test_sel_family_b");

        // A mid-string substring of the same family does not resolve.
        assert!(
            select_engine_by_name("sel_family").is_none(),
            "only a prefix, never a mid-string substring, is a family match"
        );

        unregister_engine("test_sel_family_a");
        unregister_engine("test_sel_family_b");
    }

    /// Pins the diagnostic list attached to an unresolved name: every
    /// registered engine is named so the caller can correct the query.
    #[test]
    fn test_registry_names_csv_lists_registered_engines() {
        register_named_probe("test_sel_csv_probe", 1);
        let names = {
            let registry = REGISTRY.lock().expect("registry");
            registry.names_csv()
        };
        assert!(
            names.split(", ").any(|name| name == "test_sel_csv_probe"),
            "the available-engine list must name every registered engine: {names}"
        );
        unregister_engine("test_sel_csv_probe");
    }

    /// Pins the registry-order tiebreak of [`select_engine_by_name`]: the
    /// first match in registry order wins — highest factory priority first,
    /// insertion order breaking ties.
    #[test]
    fn test_select_engine_by_name_registry_order() {
        register_named_probe("test_sel_order_low", 10);
        register_named_probe("test_sel_order_high", 20);

        // Both names start with the query; the higher priority wins even
        // though it was registered second.
        let engine = select_engine_by_name("test_sel_order").expect("query matches two names");
        assert_eq!(engine.backend_name(), "test_sel_order_high");

        unregister_engine("test_sel_order_low");
        unregister_engine("test_sel_order_high");

        // Equal priority: insertion order breaks the tie (first registered
        // wins).
        register_named_probe("test_sel_tie_first", 5);
        register_named_probe("test_sel_tie_second", 5);
        let engine = select_engine_by_name("test_sel_tie").expect("query matches two names");
        assert_eq!(engine.backend_name(), "test_sel_tie_first");

        unregister_engine("test_sel_tie_first");
        unregister_engine("test_sel_tie_second");
    }

    /// Pins the priority-gate bypass of [`select_engine_by_name`]: named
    /// selection is an explicit opt-in and returns engines the automatic
    /// selection ([`select_engine`] / [`select_engine_with`]) would skip.
    #[test]
    fn test_select_engine_by_name_bypasses_priority_gate() {
        // Runtime priority 0 fails select_engine_with's `priority() > 0`
        // gate, so auto selection can never return this probe...
        register_named_probe("test_sel_gate_probe", 0);
        let named = select_engine_by_name("test_sel_gate_probe")
            .expect("named selection is an explicit opt-in");
        assert_eq!(named.backend_name(), "test_sel_gate_probe");

        // ...while named selection returns it regardless.
        if let Some(auto) = select_engine_with(EngineCapabilities::image()) {
            assert_ne!(
                auto.backend_name(),
                "test_sel_gate_probe",
                "a runtime-priority-0 engine must not win auto selection"
            );
        }

        unregister_engine("test_sel_gate_probe");
    }

    /// Minimal engine that counts how often `process` runs, so the default
    /// `process_with_metadata` can be shown to delegate to it.
    struct MetadataDelegationProbe {
        controller: Mutex<IspController>,
        process_calls: std::sync::atomic::AtomicUsize,
    }

    impl IspEngine for MetadataDelegationProbe {
        fn backend_name(&self) -> &'static str {
            "metadata_delegation_probe"
        }
        fn priority(&self) -> i32 {
            0
        }
        fn is_loaded(&self) -> bool {
            true
        }
        fn as_any(&self) -> &dyn std::any::Any {
            self
        }
        fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
            self
        }
        fn controller(&self) -> &Mutex<IspController> {
            &self.controller
        }
        fn build(
            &mut self,
            _pipeline_head: Box<dyn IspBlock>,
            _aux_blocks: Vec<Box<dyn IspBlock>>,
            _warp_block: Option<Box<dyn IspBlock>>,
            _opset_version: i64,
        ) -> crate::error::IspResult<()> {
            Ok(())
        }
        fn process(&self, _params: &ProcessParams) -> crate::error::IspResult<IspFrame> {
            self.process_calls
                .fetch_add(1, std::sync::atomic::Ordering::Relaxed);
            Ok(IspFrame::new_external(
                0,
                0,
                cam_types::FrameFormat::RawSensor,
            ))
        }
    }

    #[test]
    fn test_process_with_metadata_defaults_to_process() {
        use std::sync::atomic::Ordering;

        let probe = MetadataDelegationProbe {
            controller: Mutex::new(IspController::new()),
            process_calls: std::sync::atomic::AtomicUsize::new(0),
        };
        let data = vec![0u8; 16];
        let params = ProcessParams::new(4, 4, &data);
        let metadata = cam_types::frame_metadata::FrameMetadata::default();

        probe
            .process_with_metadata(&params, &metadata)
            .expect("the default implementation delegates to process");

        assert_eq!(probe.process_calls.load(Ordering::Relaxed), 1);
    }

    #[test]
    fn test_process_with_io_defaults_to_process_when_empty() {
        use std::sync::atomic::Ordering;

        let probe = MetadataDelegationProbe {
            controller: Mutex::new(IspController::new()),
            process_calls: std::sync::atomic::AtomicUsize::new(0),
        };
        let data = vec![0u8; 16];
        let params = ProcessParams::new(4, 4, &data);

        probe
            .process_with_io(&params, &cam_types::isp_io::IspIo::default())
            .expect("an empty io keeps the engine's existing path");

        assert_eq!(probe.process_calls.load(Ordering::Relaxed), 1);
    }

    #[test]
    fn test_process_with_io_rejects_non_empty_io_by_default() {
        use std::sync::atomic::Ordering;

        let probe = MetadataDelegationProbe {
            controller: Mutex::new(IspController::new()),
            process_calls: std::sync::atomic::AtomicUsize::new(0),
        };
        let data = vec![0u8; 16];
        let params = ProcessParams::new(4, 4, &data);
        let io = cam_types::isp_io::IspIo {
            input: Some(cam_types::isp_io::IspIoBuffer::default()),
            output: None,
        };

        let error = probe
            .process_with_io(&params, &io)
            .expect_err("a non-empty io must not be silently ignored");

        assert!(
            matches!(error, crate::error::IspError::Unsupported(_)),
            "got {error:?}"
        );
        assert_eq!(probe.process_calls.load(Ordering::Relaxed), 0);
    }
}
