//! Composed Burn pipeline execution for primitive ISP graphs.
//!
//! The generated models in `src/generated` are imported from the same ONNX
//! protobuf that `MnnEngine` consumes. Normal builds load the committed Rust
//! plus BurnPack weights; `onnx-import` only regenerates them.

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Mutex, OnceLock};
use std::time::Instant;

use burn::prelude::{Device, Int, Tensor};
use burn::tensor::{IntDType, TensorData};
use cam_isp::bayer_planes::{gains_by_plane, planes_to_rgb};
use cam_isp::blocks::{DisplayBlock, VignettingBlock};
use cam_isp::controller::IspController;
use cam_isp::engine::{OutputFormat, ProcessParams};
use cam_isp::error::{IspError, IspResult};
use cam_isp::isp_params::{IspParams, ToneParams as IspToneParams};
use cam_isp::pipeline::{BlockOpsetMode, ExternalBuffer, IspBlock};
use cam_isp::profile::PipelineProfile;
use cam_isp::tensor_names::{
    ccm_matrix_aliases, BAYER_PATTERN_ALIASES, BAYER_WB_GAINS_ALIASES, BLC_VALS_ALIASES,
    CLIP_ONE_ALIASES, CLIP_ZERO_ALIASES, DEMOSAIC_CCM_B_ALIASES, DEMOSAIC_CCM_W_ALIASES,
    ISP_WHITE_LEVEL_ALIASES, TONE_BRIGHTNESS_ALIASES, TONE_CONTRAST_ALIASES, TONE_EXPOSURE_ALIASES,
    TONE_INV_GAMMA_ALIASES,
};

// burn-onnx emits one positional argument per ONNX input. The generated code is
// machine-written, so its arity is outside the project's normal style rules.
#[allow(clippy::too_many_arguments)]
#[path = "generated/pipeline_fused.rs"]
mod pipeline_fused;
#[allow(clippy::too_many_arguments)]
#[path = "generated/pipeline_heavy.rs"]
mod pipeline_heavy;
#[allow(clippy::too_many_arguments)]
#[path = "generated/pipeline_lite.rs"]
mod pipeline_lite;
#[allow(clippy::too_many_arguments)]
#[path = "generated/pipeline_med.rs"]
mod pipeline_med;
#[path = "generated/pipeline_meta.rs"]
mod pipeline_meta;

const DEMO_RGGB: [f32; 12] = [1.0, 0.0, 0.0, 0.0, 0.0, 0.5, 0.5, 0.0, 0.0, 0.0, 0.0, 1.0];
const DEMO_GRBG: [f32; 12] = [0.0, 1.0, 0.0, 0.0, 0.5, 0.0, 0.0, 0.5, 0.0, 0.0, 1.0, 0.0];
const DEMO_GBRG: [f32; 12] = [0.0, 0.0, 1.0, 0.0, 0.5, 0.0, 0.0, 0.5, 0.0, 1.0, 0.0, 0.0];
const DEMO_BGGR: [f32; 12] = [0.0, 0.0, 0.0, 1.0, 0.0, 0.5, 0.5, 0.0, 1.0, 0.0, 0.0, 0.0];

#[cfg(test)]
const ALL_OUTPUT_FORMATS: [OutputFormat; 11] = [
    OutputFormat::FloatRgb,
    OutputFormat::FloatBgra,
    OutputFormat::Float16Rgb,
    OutputFormat::Float16Bgra,
    OutputFormat::PackedRgb,
    OutputFormat::Bgra,
    OutputFormat::Rgba,
    OutputFormat::Argb,
    OutputFormat::Abgr,
    OutputFormat::Rgb,
    OutputFormat::Bgr,
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum PipelineKind {
    Lite,
    Med,
    Heavy,
    Fused,
}

impl PipelineKind {
    const ALL: [Self; 4] = [Self::Lite, Self::Med, Self::Heavy, Self::Fused];

    fn profile(self) -> PipelineProfile {
        match self {
            Self::Lite => PipelineProfile::LITE,
            Self::Med => PipelineProfile::MED,
            Self::Heavy => PipelineProfile::HEAVY,
            Self::Fused => PipelineProfile::FUSED,
        }
    }

    fn label(self) -> &'static str {
        match self {
            Self::Lite => "LITE",
            Self::Med => "MED",
            Self::Heavy => "HEAVY",
            Self::Fused => "FUSED",
        }
    }

    fn inputs(self) -> &'static [&'static str] {
        match self {
            Self::Lite => pipeline_meta::PIPELINE_LITE_INPUTS,
            Self::Med => pipeline_meta::PIPELINE_MED_INPUTS,
            Self::Heavy => pipeline_meta::PIPELINE_HEAVY_INPUTS,
            Self::Fused => pipeline_meta::PIPELINE_FUSED_INPUTS,
        }
    }

    fn frame_input(self) -> &'static str {
        if self == Self::Fused {
            "raw_frame"
        } else {
            "raw_input_packed_block_frame"
        }
    }

    #[cfg(test)]
    fn outputs(self) -> &'static [&'static str] {
        match self {
            Self::Lite => pipeline_meta::PIPELINE_LITE_OUTPUTS,
            Self::Med => pipeline_meta::PIPELINE_MED_OUTPUTS,
            Self::Heavy => pipeline_meta::PIPELINE_HEAVY_OUTPUTS,
            Self::Fused => pipeline_meta::PIPELINE_FUSED_OUTPUTS,
        }
    }
}

#[derive(Debug, Clone)]
struct TensorSpec {
    dims: Vec<i64>,
    f32_values: Vec<f32>,
    int_values: Vec<i64>,
}

#[derive(Debug, Clone)]
struct Inputs {
    canonical_by_key: HashMap<String, String>,
    specs: HashMap<String, TensorSpec>,
}

impl Inputs {
    fn from_blocks(blocks: &[Box<dyn IspBlock>], kind: PipelineKind) -> IspResult<Self> {
        let input_names = kind.inputs();
        let mut canonical_by_key = HashMap::new();
        for name in input_names {
            canonical_by_key.insert(tensor_key(name), (*name).to_string());
        }

        let mut declared = HashMap::new();
        let mut defaults = HashMap::new();
        for block in blocks {
            for (name, elem_type, dims) in block.extra_inputs() {
                declared.insert(tensor_key(&name), (elem_type, dims));
            }
            for (name, bytes) in block.extra_input_defaults() {
                defaults.insert(tensor_key(&name), bytes);
            }
        }

        let mut specs = HashMap::new();
        let mut unbound = Vec::new();
        for name in input_names {
            if *name == kind.frame_input() {
                continue;
            }
            let key = tensor_key(name);
            let (elem_type, dims) = declared.remove(&key).ok_or_else(|| {
                IspError::Unsupported(format!(
                    "Burn {} graph input `{name}` is not declared by the primitive block chain",
                    kind.label()
                ))
            })?;
            if !defaults.contains_key(&key) {
                unbound.push(*name);
            }
            specs.insert(
                (*name).to_string(),
                decode_spec(elem_type, &dims, defaults.get(&key))?,
            );
        }
        if !unbound.is_empty() {
            // Not fatal: the engine binds these per frame. Naming them at build
            // time is the safety net that turns a later "tensor has no runtime
            // value" into an actionable list.
            log::warn!(
                "Burn {} graph inputs without a block default (must be bound at runtime): {}",
                kind.label(),
                unbound.join(", ")
            );
        }

        Ok(Self {
            canonical_by_key,
            specs,
        })
    }

    fn spec(&self, name: &str) -> IspResult<&TensorSpec> {
        let canonical = self
            .canonical_by_key
            .get(&tensor_key(name))
            .ok_or_else(|| {
                IspError::Unsupported(format!(
                    "Burn pipeline tensor `{name}` is not part of the generated graph"
                ))
            })?;
        self.specs.get(canonical).ok_or_else(|| {
            IspError::Unsupported(format!(
                "Burn pipeline tensor `{name}` has no runtime value"
            ))
        })
    }

    fn has(&self, name: &str) -> bool {
        let key = tensor_key(name);
        self.canonical_by_key
            .get(&key)
            .is_some_and(|canonical| self.specs.contains_key(canonical))
    }

    fn set_f32(&mut self, name: &str, values: &[f32]) {
        self.set_values(name, values.to_vec(), Vec::new(), None);
    }

    fn set_f32_shaped(&mut self, name: &str, values: &[f32], dims: &[i64]) {
        self.set_values(name, values.to_vec(), Vec::new(), Some(dims.to_vec()));
    }

    fn set_i32(&mut self, name: &str, values: &[i64]) {
        self.set_values(name, Vec::new(), values.to_vec(), None);
    }

    fn set_values(
        &mut self,
        name: &str,
        f32_values: Vec<f32>,
        int_values: Vec<i64>,
        dims: Option<Vec<i64>>,
    ) {
        let Some(canonical) = self.canonical_by_key.get(&tensor_key(name)).cloned() else {
            return;
        };
        let Some(spec) = self.specs.get_mut(&canonical) else {
            return;
        };
        spec.f32_values = f32_values;
        spec.int_values = int_values;
        if let Some(dims) = dims {
            spec.dims = dims;
        }
    }

    fn scalar(&self, name: &str) -> IspResult<f32> {
        let spec = self.spec(name)?;
        if !spec.int_values.is_empty() {
            return Err(IspError::Unsupported(format!(
                "Burn pipeline scalar `{name}` was bound as an integer tensor"
            )));
        }
        spec.f32_values.first().copied().ok_or_else(|| {
            IspError::Unsupported(format!("Burn pipeline scalar `{name}` has no value"))
        })
    }
}

struct RuntimeInputs<'a> {
    inputs: &'a Inputs,
    device: &'a Device,
}

impl RuntimeInputs<'_> {
    fn scalar(&self, name: &str) -> IspResult<f32> {
        self.inputs.scalar(name)
    }

    fn f32<const D: usize>(&self, name: &str) -> IspResult<Tensor<D>> {
        let spec = self.inputs.spec(name)?;
        if !spec.int_values.is_empty() {
            return Err(IspError::Unsupported(format!(
                "Burn pipeline tensor `{name}` was bound as an integer tensor"
            )));
        }
        let dims = shape::<D>(&spec.dims, spec.f32_values.len())
            .map_err(|error| IspError::Unsupported(format!("Burn tensor `{name}`: {error}")))?;
        Ok(Tensor::from_data(
            TensorData::new(spec.f32_values.clone(), dims),
            self.device,
        ))
    }

    fn i32<const D: usize>(&self, name: &str) -> IspResult<Tensor<D, Int>> {
        let spec = self.inputs.spec(name)?;
        if !spec.f32_values.is_empty() {
            return Err(IspError::Unsupported(format!(
                "Burn pipeline tensor `{name}` was bound as a float tensor"
            )));
        }
        let dims = shape::<D>(&spec.dims, spec.int_values.len())
            .map_err(|error| IspError::Unsupported(format!("Burn tensor `{name}`: {error}")))?;
        Ok(Tensor::from_data(
            TensorData::new(spec.int_values.clone(), dims),
            self.device,
        ))
    }
}

fn tensor_key(name: &str) -> String {
    name.chars()
        .filter(|character| character.is_ascii_alphanumeric())
        .flat_map(|character| character.to_lowercase())
        .collect()
}

fn decode_spec(elem_type: i64, dims: &[i64], bytes: Option<&Vec<u8>>) -> IspResult<TensorSpec> {
    let count = dims.iter().map(|dim| (*dim).max(1)).product::<i64>().max(1) as usize;
    let mut spec = TensorSpec {
        dims: dims.to_vec(),
        f32_values: Vec::new(),
        int_values: Vec::new(),
    };
    let empty = bytes.is_none_or(|bytes| bytes.is_empty());
    match elem_type {
        1 => {
            if empty {
                spec.f32_values = vec![0.0; count];
            } else {
                let bytes = bytes.expect("non-empty");
                if !bytes.len().is_multiple_of(4) {
                    return Err(IspError::Unsupported(format!(
                        "Burn tensor default has {} bytes, not a multiple of f32",
                        bytes.len()
                    )));
                }
                spec.f32_values = bytes
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .map(|chunk| f32::from_le_bytes(*chunk))
                    .collect();
            }
        }
        6 | 7 => {
            let width = if elem_type == 6 { 4 } else { 8 };
            if empty {
                spec.int_values = vec![0; count];
            } else {
                let bytes = bytes.expect("non-empty");
                if !bytes.len().is_multiple_of(width) {
                    return Err(IspError::Unsupported(format!(
                        "Burn tensor default has {} bytes, not a multiple of {width}",
                        bytes.len()
                    )));
                }
                spec.int_values = bytes
                    .chunks_exact(width)
                    .map(|chunk| {
                        if width == 4 {
                            i64::from(i32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]))
                        } else {
                            i64::from_le_bytes([
                                chunk[0], chunk[1], chunk[2], chunk[3], chunk[4], chunk[5],
                                chunk[6], chunk[7],
                            ])
                        }
                    })
                    .collect();
            }
        }
        other => {
            return Err(IspError::Unsupported(format!(
                "Burn pipeline does not support ONNX element type {other} in extra inputs"
            )));
        }
    }
    Ok(spec)
}

fn shape<const D: usize>(dims: &[i64], len: usize) -> IspResult<[usize; D]> {
    let mut shape = [1usize; D];
    let mut declared = 1usize;
    for dim in dims {
        declared = declared
            .checked_mul((*dim).max(1) as usize)
            .ok_or_else(|| {
                IspError::Unsupported(format!(
                    "Burn tensor shape {dims:?} overflows its element count"
                ))
            })?;
    }
    if dims.is_empty() && len > 1 {
        declared = len;
    }
    if declared != len {
        return Err(IspError::Unsupported(format!(
            "Burn tensor has {len} values but shape {dims:?} needs {declared}"
        )));
    }
    for (index, dim) in dims.iter().rev().take(D).enumerate() {
        shape[D - 1 - index] = (*dim).max(1) as usize;
    }
    if dims.is_empty() && len > 1 {
        shape[D - 1] = len;
    }
    let elements = shape.iter().product::<usize>();
    if elements != len {
        return Err(IspError::Unsupported(format!(
            "Burn tensor has {len} values but shape {shape:?} needs {elements}"
        )));
    }
    Ok(shape)
}

fn chain_blocks<'a>(head: &'a dyn IspBlock, aux: &'a [Box<dyn IspBlock>]) -> Vec<&'a dyn IspBlock> {
    let mut blocks = Vec::new();
    let mut current = Some(head);
    while let Some(block) = current {
        blocks.push(block);
        current = block.next().map(|next| next.as_ref());
    }
    blocks.extend(aux.iter().map(|block| block.as_ref()));
    blocks
}

fn chain_ids(head: &dyn IspBlock, aux: &[Box<dyn IspBlock>]) -> Vec<String> {
    chain_blocks(head, aux)
        .iter()
        .map(|block| block.id().to_string())
        .collect()
}

fn canonical_blocks(kind: PipelineKind) -> Vec<Box<dyn IspBlock>> {
    let profile = kind.profile();
    let mut blocks = profile.build_blocks(64, 64, 0);
    blocks.extend(profile.build_aux_blocks(64, 64));
    for block in &mut blocks {
        block.set_opset_mode(BlockOpsetMode::Primitive);
    }
    blocks
}

/// Canonical chain ids for LITE, MED, HEAVY and FUSED, in `PipelineKind::ALL`
/// order. Built once: composing a profile wires blocks and logs every stage,
/// and both engines call detection during startup.
fn canonical_chain_ids() -> &'static [Vec<String>; 4] {
    static IDS: OnceLock<[Vec<String>; 4]> = OnceLock::new();
    IDS.get_or_init(|| {
        std::array::from_fn(|index| {
            let blocks = canonical_blocks(PipelineKind::ALL[index]);
            chain_ids(blocks[0].as_ref(), &blocks[1..])
        })
    })
}

fn detect_kind(
    head: &dyn IspBlock,
    aux: &[Box<dyn IspBlock>],
) -> IspResult<(PipelineKind, Option<i32>)> {
    // The committed models are generated from canonical chains built at a
    // fixed size. The app adds two stages that depend on the real sensor:
    // a RotateBlock for the orientation and, above the stats downscale limit,
    // a StatsDownscaleBlock. Neither exists in the generated graph, so strip
    // them from the structural match; the orientation is replayed on the host.
    let mut rotate_mode = None;
    let mut actual = Vec::new();
    for block in chain_blocks(head, aux) {
        if block.is_stats_preprocess() {
            continue;
        }
        if let Some(mode) = block.rotate_mode() {
            if rotate_mode.replace(mode).is_some() {
                return Err(IspError::Unsupported(
                    "Burn engine chain has more than one orientation block".into(),
                ));
            }
            continue;
        }
        actual.push(block.id().to_string());
    }
    for (index, expected) in canonical_chain_ids().iter().enumerate() {
        if *expected == actual {
            return Ok((PipelineKind::ALL[index], rotate_mode));
        }
    }
    Err(IspError::Unsupported(format!(
        "Burn engine only supports the LITE, MED, HEAVY and FUSED primitive profile chains; got [{}]",
        actual.join(", ")
    )))
}

// Boxed: the generated models differ a lot in size and the enum is built
// once per engine, so the indirection is free and keeps the variants small.
enum PipelineModel {
    Lite(Box<pipeline_lite::Model>),
    Med(Box<pipeline_med::Model>),
    Heavy(Box<pipeline_heavy::Model>),
    Fused(Box<pipeline_fused::Model>),
}

/// Channel-mean trend above which a frame counts as a scene change and is
/// always measured. The controller reports `scene_change` in `0..=1`.
const SCENE_CHANGE_THRESHOLD: f32 = 0.1;

pub(crate) struct BurnPipeline {
    device: Device,
    inputs: Inputs,
    model: PipelineModel,
    /// Sensor-orientation permutation replayed after the generated model.
    rotate_mode: Option<i32>,
    /// Quantize u8 outputs on the GPU before the readback (6.2 MB u8
    /// instead of 24.9 MB f32, mirroring MNN's in-graph u8 handoff).
    /// Only the wgpu backend benefits; NdArray keeps the host conversion.
    quantize_on_gpu: bool,
    /// Statistics readbacks run on short-lived reader threads: this receives
    /// their parsed results and the flag keeps at most one in flight. The
    /// worker drains the channel at the start of the next frame, so the GPU
    /// sync never blocks the frame loop.
    stats_rx: Mutex<std::sync::mpsc::Receiver<PipelineStats>>,
    stats_tx: std::sync::mpsc::Sender<PipelineStats>,
    stats_inflight: std::sync::Arc<std::sync::atomic::AtomicBool>,
    /// Display tensor kept alive on the GPU for the caller's AHB pack pass.
    #[cfg(feature = "wgpu")]
    gpu_display: Mutex<Option<GpuDisplay>>,
    /// Input tensor kept on the GPU so the caller can fill it from the camera
    /// AHB with a compute pass instead of a host de-interleave and upload.
    #[cfg(feature = "wgpu")]
    gpu_input: Mutex<Option<GpuInput>>,
    /// Whether the caller staged [`Self::gpu_input`] for the next run.
    #[cfg(feature = "wgpu")]
    gpu_input_pending: AtomicBool,
    /// Run the statistics readback only every `stats_stride`-th frame
    /// (1 = every frame, the default). The graph still computes the stats
    /// branch; only the host readback is skipped. A frame the 3A controller
    /// flags as a scene change is always measured.
    stats_stride: AtomicUsize,
    stats_frame: AtomicUsize,
    /// Timing of the last `run()`, split for `FramePhaseTimings`:
    /// context/upload prep, forward (GPU dispatch + small tensor uploads),
    /// decode (display readback + pixel conversion), and the deferred
    /// statistics readback resolved at the start of the next frame. Relaxed
    /// atomics — the owning engine thread is the only reader.
    last_prep_ns: AtomicU64,
    last_forward_ns: AtomicU64,
    last_decode_ns: AtomicU64,
    last_stats_ns: AtomicU64,
}

struct RuntimeContext {
    bayer_pattern: i32,
    sensor_max: f32,
    blc_values: Option<[f32; 4]>,
    width: u32,
    height: u32,
    isp_tone: IspToneParams,
    isp_saturation: f32,
    isp_sharpen: f32,
    bayer: [f32; 4],
    ccm: [f32; 9],
    exposure: f32,
    lsc_strength: f32,
    ldci_strength: f32,
}

pub(crate) struct PipelineOutput {
    pub width: u32,
    pub height: u32,
    pub data: Vec<u8>,
    pub float_data: Option<Vec<f32>>,
    pub external: Option<ExternalBuffer>,
}

/// Statistics parsed from the batched readback produced by one frame.
///
/// They are resolved at the start of the *next* frame so the GPU sync stays
/// off the display critical path. `zone_dims` is the grid behind `zone_stats`.
#[derive(Debug, Clone, Default)]
pub(crate) struct PipelineStats {
    pub calibration: Option<[f32; 24]>,
    pub channel_means: Option<[f32; 3]>,
    pub tone_stats: Option<[f32; 6]>,
    pub histogram: Option<[f32; 16]>,
    pub zone_stats: Option<Vec<f32>>,
    pub zone_dims: Option<(usize, usize)>,
}

struct OutputTensors {
    calibration: Tensor<2>,
    zone: Tensor<4>,
    channel: Tensor<2>,
    tone: Option<Tensor<1>>,
    histogram: Option<Tensor<1>>,
}

/// Offsets and shapes of the concatenated stats tensor, captured before
/// `Tensor::cat` discards them. Tensor metadata needs no GPU sync.
struct StatsLayout {
    cal_n: usize,
    channel_dims: Vec<usize>,
    channel_n: usize,
    zone_dims: Vec<usize>,
    zone_n: usize,
    tone_n: Option<usize>,
    histogram_n: Option<usize>,
    channel_off: usize,
    zone_off: usize,
    tone_off: usize,
    histogram_off: usize,
    total: usize,
    bayer_pattern: i32,
}

impl StatsLayout {
    fn new(tensors: &OutputTensors, bayer_pattern: i32) -> Self {
        let cal_n = tensors.calibration.dims().iter().product::<usize>();
        let channel_dims = tensors.channel.dims().to_vec();
        let channel_n = channel_dims.iter().product::<usize>();
        let zone_dims = tensors.zone.dims().to_vec();
        let zone_n = zone_dims.iter().product::<usize>();
        let tone_n = tensors
            .tone
            .as_ref()
            .map(|tensor| tensor.dims().iter().product::<usize>());
        let histogram_n = tensors
            .histogram
            .as_ref()
            .map(|tensor| tensor.dims().iter().product::<usize>());
        let channel_off = cal_n;
        let zone_off = channel_off + channel_n;
        let mut next = zone_off + zone_n;
        let tone_off = next;
        if let Some(n) = tone_n {
            next += n;
        }
        let histogram_off = next;
        if let Some(n) = histogram_n {
            next += n;
        }
        Self {
            cal_n,
            channel_dims,
            channel_n,
            zone_dims,
            zone_n,
            tone_n,
            histogram_n,
            channel_off,
            zone_off,
            tone_off,
            histogram_off,
            total: next,
            bayer_pattern,
        }
    }
}

/// One frame's concatenated statistics tensor waiting for its readback.
struct PendingStats {
    tensor: Tensor<2>,
    layout: StatsLayout,
}

/// One decoded display frame: bytes, optional float data, width, height and
/// the number of bytes written into a caller buffer (when one was supplied).
type DecodedDisplay = (Vec<u8>, Option<Vec<f32>>, usize, usize, Option<usize>);

/// A display tensor kept on the GPU until the caller's AHB pack pass reads it.
///
/// Holding the tensor keeps cubecl's allocation bound, so the pass can read
/// the buffer without the pool reusing it.
#[cfg(feature = "wgpu")]
pub struct GpuDisplay {
    _tensor: Tensor<4>,
    pub buffer: crate::wgpu_output::WgpuTensorBuffer,
    pub width: u32,
    pub height: u32,
}

/// An input tensor kept on the GPU across frames.
///
/// The caller's de-interleave pass writes the wgpu buffer each frame; holding
/// the tensor keeps cubecl's allocation bound so the pool cannot reuse it.
#[cfg(feature = "wgpu")]
struct GpuInput {
    tensor: Tensor<4, Int>,
    width: u32,
    height: u32,
}

impl BurnPipeline {
    pub(crate) fn new(
        head: &dyn IspBlock,
        aux: &[Box<dyn IspBlock>],
        device: Device,
        opset_version: i64,
        quantize_on_gpu: bool,
    ) -> IspResult<Self> {
        if opset_version != 21 {
            return Err(IspError::Unsupported(format!(
                "Burn pipeline models are generated for opset 21, got {opset_version}"
            )));
        }
        let (kind, rotate_mode) = detect_kind(head, aux)?;
        let mut chain: Vec<&dyn IspBlock> = Vec::new();
        let mut current = Some(head);
        while let Some(block) = current {
            chain.push(block);
            current = block.next().map(|next| next.as_ref());
        }
        chain.extend(aux.iter().map(|block| block.as_ref()));
        if chain.iter().any(|block| {
            block.custom_op_types().is_some() && block.opset_mode() != BlockOpsetMode::Primitive
        }) {
            return Err(IspError::Unsupported(
                "Burn pixel pipeline requires every block to emit primitive ONNX ops; custom or MNN opsets are not supported"
                    .into(),
            ));
        }
        let blocks = canonical_blocks(kind);
        let inputs = Inputs::from_blocks(&blocks, kind)?;
        let model = match kind {
            PipelineKind::Lite => {
                PipelineModel::Lite(Box::new(pipeline_lite::Model::from_embedded(&device)))
            }
            PipelineKind::Med => {
                PipelineModel::Med(Box::new(pipeline_med::Model::from_embedded(&device)))
            }
            PipelineKind::Heavy => {
                PipelineModel::Heavy(Box::new(pipeline_heavy::Model::from_embedded(&device)))
            }
            PipelineKind::Fused => {
                PipelineModel::Fused(Box::new(pipeline_fused::Model::from_embedded(&device)))
            }
        };
        let (stats_tx, stats_rx) = std::sync::mpsc::channel();
        Ok(Self {
            device,
            inputs,
            model,
            rotate_mode,
            quantize_on_gpu,
            stats_rx: Mutex::new(stats_rx),
            stats_tx,
            stats_inflight: std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false)),
            #[cfg(feature = "wgpu")]
            gpu_display: Mutex::new(None),
            #[cfg(feature = "wgpu")]
            gpu_input: Mutex::new(None),
            #[cfg(feature = "wgpu")]
            gpu_input_pending: AtomicBool::new(false),
            stats_stride: AtomicUsize::new(1),
            stats_frame: AtomicUsize::new(0),
            last_prep_ns: AtomicU64::new(0),
            last_forward_ns: AtomicU64::new(0),
            last_decode_ns: AtomicU64::new(0),
            last_stats_ns: AtomicU64::new(0),
        })
    }

    pub(crate) fn run(
        &self,
        params: &ProcessParams<'_>,
        isp_params: &IspParams,
        controller: &Mutex<IspController>,
    ) -> IspResult<PipelineOutput> {
        if params.input_ahb.is_some() && params.input_buffer.is_none() {
            return Err(IspError::Unsupported(
                "Burn engine cannot read an AHardwareBuffer input without a mapped input_buffer"
                    .into(),
            ));
        }
        #[cfg(not(feature = "wgpu"))]
        if params.output_ahb.is_some() && params.output_buffer.is_none() {
            return Err(IspError::Unsupported(
                "Burn engine cannot write an AHardwareBuffer output without a mapped output_buffer"
                    .into(),
            ));
        }
        if params.warp_grid.is_some() || params.warp_shading.is_some() {
            return Err(IspError::Unsupported(
                "Burn primitive pipeline graph has no WarpGrid inputs; use the GDC warp block with MNN"
                    .into(),
            ));
        }

        let prep_started = Instant::now();
        let context = self.context(params, isp_params, controller)?;
        let mut inputs = self.inputs.clone();
        apply_runtime_inputs(&mut inputs, &context);

        let frame = self.frame_tensor(params)?;
        self.last_prep_ns
            .store(prep_started.elapsed().as_nanos() as u64, Ordering::Relaxed);
        let forward_started = Instant::now();
        let runtime = RuntimeInputs {
            inputs: &inputs,
            device: &self.device,
        };
        let (tensors, rgb) = match &self.model {
            PipelineModel::Lite(model) => {
                let (calibration, rgb, zone, channel) = model.forward(
                    frame,
                    runtime.f32::<1>("normalize_block_max_val")?,
                    runtime.f32::<4>("cfa_block_packed_w")?,
                    runtime.f32::<1>("cfa_block_packed_b")?,
                    runtime.f32::<4>("blc_block_blc_vals")?,
                    runtime.scalar("blc_block_zero")?,
                    runtime.scalar("blc_block_one")?,
                    runtime.f32::<4>("demosaic_block_w")?,
                    runtime.f32::<1>("demosaic_block_b")?,
                    runtime.f32::<4>("ccmblock_ccm_matrix")?,
                    runtime.f32::<1>("ccmblock_ccm_bias")?,
                    runtime.scalar("ccm_block_ccm_zero")?,
                    runtime.scalar("ccm_block_ccm_one")?,
                    runtime.i32::<1>("rgb_downscale_block_sizes")?,
                    runtime.f32::<1>("tone_block_contrast")?,
                    runtime.f32::<1>("tone_block_brightness")?,
                    runtime.f32::<1>("tone_block_exposure")?,
                    runtime.scalar("tone_block_zero")?,
                    runtime.scalar("tone_block_one")?,
                    runtime.f32::<1>("tone_block_inv_gamma")?,
                    runtime.scalar("calibration_block_eps")?,
                );
                (
                    OutputTensors {
                        calibration,
                        zone,
                        channel,
                        tone: None,
                        histogram: None,
                    },
                    rgb,
                )
            }
            PipelineModel::Med(model) => {
                let (calibration, rgb, zone, channel, tone_stats) = model.forward(
                    frame,
                    runtime.f32::<1>("normalize_block_max_val")?,
                    runtime.f32::<4>("cfa_block_packed_w")?,
                    runtime.f32::<1>("cfa_block_packed_b")?,
                    runtime.f32::<4>("blc_block_dpc_blc_vals")?,
                    runtime.scalar("blc_block_dpc_zero")?,
                    runtime.scalar("blc_block_dpc_one")?,
                    runtime.f32::<4>("blc_block_blc_vals")?,
                    runtime.scalar("blc_block_zero")?,
                    runtime.scalar("blc_block_one")?,
                    runtime.f32::<4>("demosaic_block_w")?,
                    runtime.f32::<1>("demosaic_block_b")?,
                    runtime.f32::<4>("ccmblock_ccm_matrix")?,
                    runtime.f32::<1>("ccmblock_ccm_bias")?,
                    runtime.scalar("ccm_block_ccm_zero")?,
                    runtime.scalar("ccm_block_ccm_one")?,
                    runtime.f32::<1>("tone_block_contrast")?,
                    runtime.f32::<1>("tone_block_brightness")?,
                    runtime.f32::<1>("tone_block_exposure")?,
                    runtime.scalar("tone_block_zero")?,
                    runtime.scalar("tone_block_one")?,
                    runtime.f32::<1>("tone_block_inv_gamma")?,
                    runtime.f32::<4>("ee_block_kernel_ee")?,
                    runtime.f32::<1>("ee_block_bias_ee")?,
                    runtime.f32::<4>("saturation_scale")?,
                    runtime.f32::<4>("tone_stats_block_luma_w")?,
                    runtime.f32::<1>("tone_stats_block_luma_b")?,
                    runtime.scalar("tone_stats_block_clip_thresh")?,
                    runtime.scalar("tone_stats_block_shadow_thresh")?,
                    runtime.scalar("calibration_block_eps")?,
                );
                (
                    OutputTensors {
                        calibration,
                        zone,
                        channel,
                        tone: Some(tone_stats),
                        histogram: None,
                    },
                    rgb,
                )
            }
            PipelineModel::Heavy(model) => {
                let (calibration, rgb, zone, channel, tone_stats, histogram) = model.forward(
                    frame,
                    runtime.f32::<1>("normalize_block_max_val")?,
                    runtime.f32::<4>("cfa_block_packed_w")?,
                    runtime.f32::<1>("cfa_block_packed_b")?,
                    runtime.f32::<4>("blc_block_dpc_blc_vals")?,
                    runtime.scalar("blc_block_dpc_zero")?,
                    runtime.scalar("blc_block_dpc_one")?,
                    runtime.f32::<4>("blc_block_blc_vals")?,
                    runtime.scalar("blc_block_zero")?,
                    runtime.scalar("blc_block_one")?,
                    runtime.f32::<4>("vignetting_lsc_gain_map")?,
                    runtime.f32::<4>("demosaic_block_w")?,
                    runtime.f32::<1>("demosaic_block_b")?,
                    runtime.f32::<4>("ccmblock_ccm_matrix")?,
                    runtime.f32::<1>("ccmblock_ccm_bias")?,
                    runtime.scalar("ccm_block_ccm_zero")?,
                    runtime.scalar("ccm_block_ccm_one")?,
                    runtime.f32::<1>("tone_block_contrast")?,
                    runtime.f32::<1>("tone_block_brightness")?,
                    runtime.f32::<1>("tone_block_exposure")?,
                    runtime.scalar("tone_block_zero")?,
                    runtime.scalar("tone_block_one")?,
                    runtime.f32::<1>("tone_block_inv_gamma")?,
                    runtime.f32::<4>("fcs_block_gain")?,
                    runtime.f32::<4>("fcs_block_bias")?,
                    runtime.f32::<1>("ldci_block_strength")?,
                    runtime.f32::<4>("ee_block_kernel_ee")?,
                    runtime.f32::<1>("ee_block_bias_ee")?,
                    runtime.f32::<1>("sharpen_strength")?,
                    runtime.f32::<4>("tone_stats_block_luma_w")?,
                    runtime.f32::<1>("tone_stats_block_luma_b")?,
                    runtime.scalar("tone_stats_block_clip_thresh")?,
                    runtime.scalar("tone_stats_block_shadow_thresh")?,
                    runtime.f32::<4>("coarse_histogram_block_luma_w")?,
                    runtime.f32::<1>("coarse_histogram_block_luma_b")?,
                    runtime.scalar("coarse_histogram_block_e1")?,
                    runtime.scalar("coarse_histogram_block_e2")?,
                    runtime.scalar("coarse_histogram_block_e3")?,
                    runtime.scalar("coarse_histogram_block_e4")?,
                    runtime.scalar("coarse_histogram_block_e5")?,
                    runtime.scalar("coarse_histogram_block_e6")?,
                    runtime.scalar("coarse_histogram_block_e7")?,
                    runtime.scalar("coarse_histogram_block_e8")?,
                    runtime.scalar("coarse_histogram_block_e9")?,
                    runtime.scalar("coarse_histogram_block_e10")?,
                    runtime.scalar("coarse_histogram_block_e11")?,
                    runtime.scalar("coarse_histogram_block_e12")?,
                    runtime.scalar("coarse_histogram_block_e13")?,
                    runtime.scalar("coarse_histogram_block_e14")?,
                    runtime.scalar("coarse_histogram_block_e15")?,
                    runtime.scalar("calibration_block_eps")?,
                );
                (
                    OutputTensors {
                        calibration,
                        zone,
                        channel,
                        tone: Some(tone_stats),
                        histogram: Some(histogram),
                    },
                    rgb,
                )
            }
            PipelineModel::Fused(model) => {
                let (calibration, rgb, zone, channel, tone_stats, histogram) = model.forward(
                    frame,
                    runtime.f32::<4>("isp_unpack32_blc_blc_vals")?,
                    runtime.f32::<1>("isp_unpack32_blc_max_val")?,
                    runtime.f32::<4>("isp_unpack32_blc_cfa_w")?,
                    runtime.f32::<1>("isp_unpack32_blc_cfa_b")?,
                    runtime.f32::<4>("vignetting_lsc_gain_map")?,
                    runtime.f32::<4>("demosaicccmblock_w")?,
                    runtime.f32::<1>("demosaicccmblock_b")?,
                    runtime.scalar("demosaic_ccm_block_zero")?,
                    runtime.scalar("demosaic_ccm_block_one")?,
                    runtime.f32::<1>("tone_block_contrast")?,
                    runtime.f32::<1>("tone_block_brightness")?,
                    runtime.f32::<1>("tone_block_exposure")?,
                    runtime.scalar("tone_block_zero")?,
                    runtime.scalar("tone_block_one")?,
                    runtime.f32::<1>("tone_block_inv_gamma")?,
                    runtime.f32::<4>("ee_block_kernel_ee")?,
                    runtime.f32::<1>("ee_block_bias_ee")?,
                    runtime.f32::<4>("saturation_scale")?,
                    runtime.f32::<4>("tone_stats_block_luma_w")?,
                    runtime.f32::<1>("tone_stats_block_luma_b")?,
                    runtime.scalar("tone_stats_block_clip_thresh")?,
                    runtime.scalar("tone_stats_block_shadow_thresh")?,
                    runtime.f32::<4>("coarse_histogram_block_luma_w")?,
                    runtime.f32::<1>("coarse_histogram_block_luma_b")?,
                    runtime.scalar("coarse_histogram_block_e1")?,
                    runtime.scalar("coarse_histogram_block_e2")?,
                    runtime.scalar("coarse_histogram_block_e3")?,
                    runtime.scalar("coarse_histogram_block_e4")?,
                    runtime.scalar("coarse_histogram_block_e5")?,
                    runtime.scalar("coarse_histogram_block_e6")?,
                    runtime.scalar("coarse_histogram_block_e7")?,
                    runtime.scalar("coarse_histogram_block_e8")?,
                    runtime.scalar("coarse_histogram_block_e9")?,
                    runtime.scalar("coarse_histogram_block_e10")?,
                    runtime.scalar("coarse_histogram_block_e11")?,
                    runtime.scalar("coarse_histogram_block_e12")?,
                    runtime.scalar("coarse_histogram_block_e13")?,
                    runtime.scalar("coarse_histogram_block_e14")?,
                    runtime.scalar("coarse_histogram_block_e15")?,
                    runtime.scalar("calibration_block_eps")?,
                );
                (
                    OutputTensors {
                        calibration,
                        zone,
                        channel,
                        tone: Some(tone_stats),
                        histogram: Some(histogram),
                    },
                    rgb,
                )
            }
        };

        self.last_forward_ns.store(
            forward_started.elapsed().as_nanos() as u64,
            Ordering::Relaxed,
        );
        let decode_started = Instant::now();
        let output = self.decode(tensors, rgb, params);
        self.last_decode_ns.store(
            decode_started.elapsed().as_nanos() as u64,
            Ordering::Relaxed,
        );
        output
    }

    /// Phase timings recorded by the last [`Self::run`] call, in order:
    /// prep (context + input clone + frame deinterleave/upload), forward
    /// (GPU dispatch + runtime tensor uploads), decode (display readback +
    /// copy), and the deferred statistics readback resolved by
    /// [`Self::take_pending_stats`] at the start of the next frame.
    pub(crate) fn last_phase_ns(&self) -> [u64; 4] {
        [
            self.last_prep_ns.load(Ordering::Relaxed),
            self.last_forward_ns.load(Ordering::Relaxed),
            self.last_decode_ns.load(Ordering::Relaxed),
            self.last_stats_ns.load(Ordering::Relaxed),
        ]
    }

    /// Set the statistics readback cadence (`1` = every frame).
    pub(crate) fn set_stats_stride(&self, stride: usize) {
        self.stats_stride.store(stride.max(1), Ordering::Relaxed);
    }

    /// Drain the statistics parsed by background reader threads.
    ///
    /// Non-blocking: returns the newest result available, or `None` when no
    /// readback finished since the last call. `process_frame` calls it at the
    /// start of each frame.
    pub(crate) fn take_pending_stats(&self) -> IspResult<Option<PipelineStats>> {
        let started = Instant::now();
        let mut latest = None;
        {
            let rx = self
                .stats_rx
                .lock()
                .map_err(|_| IspError::Config("Burn stats channel mutex poisoned".into()))?;
            while let Ok(stats) = rx.try_recv() {
                latest = Some(stats);
            }
        }
        self.last_stats_ns
            .store(started.elapsed().as_nanos() as u64, Ordering::Relaxed);
        Ok(latest)
    }

    /// Take the display tensor staged for the caller's AHB pack pass.
    ///
    /// The guard keeps the tensor's GPU allocation bound until it is dropped;
    /// the caller must finish reading the buffer first.
    #[cfg(feature = "wgpu")]
    pub(crate) fn take_gpu_display(&self) -> Option<GpuDisplay> {
        self.gpu_display
            .lock()
            .ok()
            .and_then(|mut slot| slot.take())
    }

    /// Stage the display tensor for the AHB pack pass instead of reading it back.
    #[cfg(feature = "wgpu")]
    fn stage_gpu_display(&self, tensor: Tensor<4>) -> IspResult<DecodedDisplay> {
        let dims = tensor.dims();
        if dims.len() != 4 || dims[0] != 1 || dims[1] != 3 {
            return Err(IspError::Unsupported(format!(
                "Burn RGB pipeline output has unexpected shape {dims:?}; expected [1,3,H,W]"
            )));
        }
        let [_, _, height, width] = dims;
        let buffer = crate::wgpu_output::wgpu_tensor_buffer(tensor.clone()).ok_or_else(|| {
            IspError::Unsupported(
                "Burn display tensor is not on the wgpu backend; cannot share it with the AHB output"
                    .into(),
            )
        })?;
        let mut slot = self
            .gpu_display
            .lock()
            .map_err(|_| IspError::Config("Burn GPU display mutex poisoned".into()))?;
        *slot = Some(GpuDisplay {
            _tensor: tensor,
            buffer,
            width: width as u32,
            height: height as u32,
        });
        Ok((Vec::new(), None, width, height, None))
    }

    /// Stage the next input on the GPU and return the wgpu buffer to fill.
    ///
    /// The returned buffer belongs to a persistent `[1, 2, H, W/2]` i32 tensor
    /// that the next [`Self::run`] uses as its frame input instead of reading
    /// `ProcessParams::input_buffer`. The caller writes the de-interleaved
    /// Bayer planes into it with a compute pass before calling `run`.
    #[cfg(feature = "wgpu")]
    pub(crate) fn begin_gpu_input(
        &self,
        width: u32,
        height: u32,
    ) -> IspResult<crate::wgpu_output::WgpuTensorBuffer> {
        if width == 0 || height == 0 || !width.is_multiple_of(2) {
            return Err(IspError::Unsupported(format!(
                "Burn GPU input needs even, non-zero dimensions; got {width}x{height}"
            )));
        }
        let mut slot = self
            .gpu_input
            .lock()
            .map_err(|_| IspError::Config("Burn GPU input mutex poisoned".into()))?;
        let matches = slot
            .as_ref()
            .is_some_and(|input| input.width == width && input.height == height);
        if !matches {
            let tensor = Tensor::<4, Int>::zeros(
                [1, 2, height as usize, (width / 2) as usize],
                &self.device,
            );
            // Materialise the allocation now: a fill left queued behind the
            // caller's pass would run after it and overwrite the frame.
            let _ = tensor.clone().into_data();
            *slot = Some(GpuInput {
                tensor,
                width,
                height,
            });
        }
        let buffer = crate::wgpu_output::wgpu_tensor_buffer_int(
            slot.as_ref().expect("input slot set above").tensor.clone(),
        )
        .ok_or_else(|| {
            IspError::Unsupported(
                "Burn input tensor is not on the wgpu backend; cannot fill it from the camera AHB"
                    .into(),
            )
        })?;
        self.gpu_input_pending.store(true, Ordering::Relaxed);
        Ok(buffer)
    }

    /// Abandon a staged GPU input because the caller's pass failed.
    #[cfg(feature = "wgpu")]
    pub(crate) fn cancel_gpu_input(&self) {
        self.gpu_input_pending.store(false, Ordering::Relaxed);
    }

    fn context(
        &self,
        params: &ProcessParams<'_>,
        isp_params: &IspParams,
        controller: &Mutex<IspController>,
    ) -> IspResult<RuntimeContext> {
        let (ctrl_ccm, ctrl_awb, exposure, lsc_strength) = {
            let state = controller.lock().map_err(|_| {
                IspError::Config("Burn controller mutex poisoned while feeding tensors".into())
            })?;
            (
                state.get_ccm(),
                state.get_awb_gains(),
                state.get_effective_exposure_gain(),
                state.get_lsc_strength(),
            )
        };
        let awb = params.awb_gains.unwrap_or(ctrl_awb);
        let bayer = params
            .bayer_gains
            .unwrap_or_else(|| gains_by_plane(&awb, params.bayer_pattern));
        let ccm = params.ccm_matrix.unwrap_or(ctrl_ccm);
        // Applied per-frame parameters (exposure/tone/CCM/WB) are the
        // diagnosis channel for colour divergence on device, where debug
        // logging is off: emit them at info for the first frames and then
        // every 10th, keep the full cadence at debug.
        static CONTEXT_LOG_SEQ: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        let seq = CONTEXT_LOG_SEQ.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        if seq < 3 || seq.is_multiple_of(10) {
            log::info!(
                "burn context: exposure={:.4} tone=[c={:.4} b={:.4} g={:.4}] ccm=[{:.4},{:.4},{:.4} | \
                 {:.4},{:.4},{:.4} | {:.4},{:.4},{:.4}] rowsums=[{:.3},{:.3},{:.3}] \
                 bayer=[{:.3},{:.3},{:.3},{:.3}] sensor_max={:.1}",
                exposure,
                isp_params.tone.contrast,
                isp_params.tone.brightness,
                isp_params.tone.gamma,
                ccm[0],
                ccm[1],
                ccm[2],
                ccm[3],
                ccm[4],
                ccm[5],
                ccm[6],
                ccm[7],
                ccm[8],
                ccm[0] + ccm[1] + ccm[2],
                ccm[3] + ccm[4] + ccm[5],
                ccm[6] + ccm[7] + ccm[8],
                params.bayer_gains.unwrap_or([1.0; 4])[0],
                params.bayer_gains.unwrap_or([1.0; 4])[1],
                params.bayer_gains.unwrap_or([1.0; 4])[2],
                params.bayer_gains.unwrap_or([1.0; 4])[3],
                params.sensor_max,
            );
        } else {
            log::debug!(
                "burn context: exposure={:.4} tone=[c={:.4} b={:.4} g={:.4}] ccm=[{:.4},{:.4},{:.4} | \
                 {:.4},{:.4},{:.4} | {:.4},{:.4},{:.4}] rowsums=[{:.3},{:.3},{:.3}] \
                 bayer=[{:.3},{:.3},{:.3},{:.3}] sensor_max={:.1}",
                exposure,
                isp_params.tone.contrast,
                isp_params.tone.brightness,
                isp_params.tone.gamma,
                ccm[0],
                ccm[1],
                ccm[2],
                ccm[3],
                ccm[4],
                ccm[5],
                ccm[6],
                ccm[7],
                ccm[8],
                ccm[0] + ccm[1] + ccm[2],
                ccm[3] + ccm[4] + ccm[5],
                ccm[6] + ccm[7] + ccm[8],
                params.bayer_gains.unwrap_or([1.0; 4])[0],
                params.bayer_gains.unwrap_or([1.0; 4])[1],
                params.bayer_gains.unwrap_or([1.0; 4])[2],
                params.bayer_gains.unwrap_or([1.0; 4])[3],
                params.sensor_max,
            );
        }
        Ok(RuntimeContext {
            bayer_pattern: params.bayer_pattern,
            sensor_max: params.sensor_max,
            blc_values: params.blc_values,
            width: params.width,
            height: params.height,
            isp_tone: isp_params.tone.clone(),
            isp_saturation: isp_params.saturation.factor,
            isp_sharpen: isp_params.sharpen.amount,
            bayer,
            ccm,
            exposure,
            lsc_strength,
            ldci_strength: isp_params.sharpen.radius.max(0.1),
        })
    }

    fn frame_tensor(&self, params: &ProcessParams<'_>) -> IspResult<Tensor<4, Int>> {
        // The app filled the persistent input tensor from the camera AHB on
        // the GPU; use it instead of de-interleaving and uploading the host
        // mapping (or the captured bytes).
        #[cfg(feature = "wgpu")]
        if self.gpu_input_pending.swap(false, Ordering::Relaxed) {
            if let Ok(slot) = self.gpu_input.lock() {
                if let Some(input) = slot.as_ref() {
                    return Ok(input.tensor.clone());
                }
            }
        }
        if params.width == 0 || params.height == 0 || !params.width.is_multiple_of(2) {
            return Err(IspError::Unsupported(format!(
                "Burn pipeline needs even, non-zero frame dimensions; got {}x{}",
                params.width, params.height
            )));
        }
        let width = params.width as usize;
        let height = params.height as usize;
        // A locked AHB (or any caller-supplied mapping) carries its own byte
        // row stride; the packed host slice stays on `stride_width`.
        let (bytes, row_bytes) = if let Some((ptr, len)) = params.input_buffer {
            let row_bytes = (params.input_row_stride as usize).max(width * 2);
            let needed = row_bytes.saturating_mul(height);
            if ptr.is_null() || len < needed {
                return Err(IspError::Unsupported(format!(
                    "Burn input_buffer is {len} bytes (needs {needed})"
                )));
            }
            (
                unsafe { std::slice::from_raw_parts(ptr, needed) },
                row_bytes,
            )
        } else {
            let row_bytes = params.stride_width.max(params.width) as usize * 2;
            let needed = row_bytes.saturating_mul(height);
            if params.buf.len() < needed {
                return Err(IspError::Unsupported(format!(
                    "Burn frame buffer is {} bytes (needs {needed})",
                    params.buf.len()
                )));
            }
            (&params.buf[..needed], row_bytes)
        };

        let half_width = width / 2;
        let mut even = Vec::with_capacity(height * half_width);
        let mut odd = Vec::with_capacity(height * half_width);
        for y in 0..height {
            let row = &bytes[y * row_bytes..y * row_bytes + width * 2];
            for (x, pixel) in row.as_chunks::<2>().0.iter().enumerate() {
                let value = i32::from(u16::from_le_bytes(*pixel));
                if x % 2 == 0 {
                    even.push(value);
                } else {
                    odd.push(value);
                }
            }
        }
        even.extend(odd);
        Ok(Tensor::from_data(
            TensorData::new(even, [1, 2, height, half_width]),
            &self.device,
        ))
    }

    fn decode(
        &self,
        tensors: OutputTensors,
        rgb: Tensor<4>,
        params: &ProcessParams<'_>,
    ) -> IspResult<PipelineOutput> {
        // Decode the display tensor first: it is the frame the presenter
        // needs, and it must not sit behind any statistics work in the queue.
        // When the caller mapped an output buffer (the locked AHB window), the
        // u8 pack writes straight into it instead of allocating a host Vec.
        let output_slice = params.output_buffer.and_then(|(ptr, len)| {
            if ptr.is_null() || len == 0 {
                None
            } else {
                // SAFETY: the caller owns and keeps `output_buffer` alive for
                // the returned frame's lifetime (same contract as MNN).
                Some(unsafe { std::slice::from_raw_parts_mut(ptr, len) })
            }
        });
        // GPU display handoff: the caller imported the output AHB on this
        // device and asked for the raw display tensor instead of a readback.
        // Keep the tensor alive (allocation bound) until its pack pass ran.
        #[cfg(feature = "wgpu")]
        let gpu_output = if params.output_ahb.is_some()
            && params.output_buffer.is_none()
            && params.output_format == OutputFormat::PackedRgb
            && self.rotate_mode.is_none_or(|mode| mode == 0)
        {
            Some(self.stage_gpu_display(rgb.clone())?)
        } else {
            None
        };
        #[cfg(not(feature = "wgpu"))]
        let gpu_output: Option<DecodedDisplay> = None;

        let (data, float_data, width, height, written) = match gpu_output {
            Some(output) => output,
            None => decode_rgb(
                rgb,
                params.output_format,
                self.rotate_mode,
                self.quantize_on_gpu,
                output_slice,
            )?,
        };

        // Shapes come from tensor metadata, which needs no GPU sync; capture
        // the layout before `cat` flattens it. The five stats tensors are
        // batched into one transfer: each `into_data()` costs a full wgpu
        // queue round trip (~4.5 ms on device).
        //
        // Cadence: on frames that are not measured the tensors are dropped
        // instead of queued, so no host readback is paid. The graph still
        // computed them; only the transfer is skipped.
        let stride = self.stats_stride.load(Ordering::Relaxed).max(1);
        let frame_idx = self.stats_frame.fetch_add(1, Ordering::Relaxed);
        // `scene_change` is the 3A controller's channel-mean trend (0..1):
        // measure every frame while it is above the noise floor so a rapid
        // change is followed, and let the cadence skip steady frames.
        let forced = params.scene_change > SCENE_CHANGE_THRESHOLD;
        if forced || stride == 1 || frame_idx.is_multiple_of(stride) {
            let layout = StatsLayout::new(&tensors, params.bayer_pattern);
            let mut parts = vec![
                tensors.calibration.reshape([1, layout.cal_n]),
                tensors.channel.reshape([1, layout.channel_n]),
                tensors.zone.reshape([1, layout.zone_n]),
            ];
            if let Some(tensor) = tensors.tone {
                parts.push(tensor.reshape([1, layout.tone_n.unwrap_or(0)]));
            }
            if let Some(tensor) = tensors.histogram {
                parts.push(tensor.reshape([1, layout.histogram_n.unwrap_or(0)]));
            }
            let batched = Tensor::cat(parts, 1);
            // Parse off the worker thread: `into_data()` synchronises the GPU
            // queue, and the worker must stay free to submit the next frame.
            // At most one readback is in flight; a frame that arrives while
            // the previous one is still running is skipped.
            if self.stats_inflight.swap(true, Ordering::AcqRel) {
                log::debug!("Burn stats readback still in flight; skipping this frame");
            } else {
                let tx = self.stats_tx.clone();
                let inflight = std::sync::Arc::clone(&self.stats_inflight);
                let pending = PendingStats {
                    tensor: batched,
                    layout,
                };
                std::thread::spawn(move || {
                    match parse_stats(pending) {
                        Ok(stats) => {
                            let _ = tx.send(stats);
                        }
                        Err(error) => log::warn!("Burn stats readback failed: {error}"),
                    }
                    inflight.store(false, Ordering::Release);
                });
            }
        }
        let external = match (written, params.output_buffer) {
            (Some(len), Some((ptr, _))) => Some(ExternalBuffer { ptr, len }),
            (_, Some((ptr, len))) => {
                if ptr.is_null() || len < data.len() {
                    return Err(IspError::Unsupported(format!(
                        "Burn output_buffer is {len} bytes (needs {})",
                        data.len()
                    )));
                }
                if !data.is_empty() {
                    // SAFETY: the caller owns and keeps `output_buffer` alive
                    // for the returned frame's lifetime (same contract as MNN).
                    unsafe { std::ptr::copy_nonoverlapping(data.as_ptr(), ptr, data.len()) };
                }
                Some(ExternalBuffer {
                    ptr,
                    len: data.len(),
                })
            }
            (_, None) => None,
        };

        Ok(PipelineOutput {
            width: width as u32,
            height: height as u32,
            data,
            float_data,
            external,
        })
    }
}

/// Read back one pending stats tensor and decode its concatenated sections.
fn parse_stats(pending: PendingStats) -> IspResult<PipelineStats> {
    let PendingStats { tensor, layout } = pending;
    let data = tensor.into_data();
    let values = data
        .as_slice::<f32>()
        .map_err(|error| IspError::Unsupported(format!("Burn stats tensor is not f32: {error}")))?;
    if values.len() < layout.total {
        return Err(IspError::Unsupported(format!(
            "Burn stats readback has {} values, needs {}",
            values.len(),
            layout.total
        )));
    }

    let mut calibration = [0.0f32; 24];
    let n = layout.cal_n.min(24);
    calibration[..n].copy_from_slice(&values[..n]);

    let channel_values = &values[layout.channel_off..layout.channel_off + layout.channel_n];
    let channel_means = match channel_values.len() {
        3 => Some([channel_values[0], channel_values[1], channel_values[2]]),
        4 => Some(planes_to_rgb(
            &[
                channel_values[0],
                channel_values[1],
                channel_values[2],
                channel_values[3],
            ],
            layout.bayer_pattern,
        )),
        other => {
            return Err(IspError::Unsupported(format!(
                "Burn channel-means output has {other} values (expected 3 or 4); dims {:?}",
                layout.channel_dims
            )));
        }
    };

    let zone_values = &values[layout.zone_off..layout.zone_off + layout.zone_n];
    if layout.zone_dims.len() != 4 || layout.zone_dims[1] < 3 {
        return Err(IspError::Unsupported(format!(
            "Burn zone-stats output has unexpected shape {:?}",
            layout.zone_dims
        )));
    }
    let rows = layout.zone_dims[2];
    let cols = layout.zone_dims[3];
    let zones = rows * cols;
    if zone_values.len() < zones * 3 {
        return Err(IspError::Unsupported(format!(
            "Burn zone-stats output has {} values, needs {}",
            zone_values.len(),
            zones * 3
        )));
    }
    let mut zone_stats = Vec::with_capacity(zones * 3);
    for zone in 0..zones {
        zone_stats.push(zone_values[zone * 3]);
        zone_stats.push(zone_values[zone * 3 + 1]);
        zone_stats.push(zone_values[zone * 3 + 2]);
    }

    let tone_stats = layout.tone_n.map(|tone_len| {
        let mut stats = [0.0f32; 6];
        let n = tone_len.min(6);
        stats[..n].copy_from_slice(&values[layout.tone_off..layout.tone_off + n]);
        stats
    });
    let histogram = layout.histogram_n.map(|hist_len| {
        let mut bins = [0.0f32; 16];
        let n = hist_len.min(16);
        bins[..n].copy_from_slice(&values[layout.histogram_off..layout.histogram_off + n]);
        bins
    });

    Ok(PipelineStats {
        calibration: Some(calibration),
        channel_means,
        tone_stats,
        histogram,
        zone_stats: Some(zone_stats),
        zone_dims: Some((rows, cols)),
    })
}

/// Decoded display frame: host bytes (empty when written externally), optional
/// float planes, width, height, and the bytes written into the caller's output
/// buffer when one was supplied.
type DecodedRgb = (Vec<u8>, Option<Vec<f32>>, usize, usize, Option<usize>);

/// One orientation step, matching `RotateBlock`'s ONNX decomposition.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum RotateStep {
    Transpose,
    HFlip,
    VFlip,
}

fn rotate_steps(mode: i32) -> &'static [RotateStep] {
    match mode {
        1 => &[RotateStep::Transpose, RotateStep::HFlip],
        2 => &[RotateStep::HFlip, RotateStep::VFlip],
        3 => &[RotateStep::Transpose, RotateStep::VFlip],
        4 => &[RotateStep::HFlip],
        5 => &[RotateStep::VFlip],
        _ => &[],
    }
}

/// Replay `RotateBlock`'s permutation on a planar `[3,H,W]` f32 buffer.
///
/// The same steps run per plane: `Transpose` swaps H/W (perm `[0,1,3,2]`),
/// `HFlip` reverses each row, `VFlip` reverses the row order. Keeping the
/// decomposition identical to the ONNX block is what makes the Burn output
/// match the MNN path pixel for pixel.
fn rotate_frame<T: Copy + Default>(
    values: &[T],
    height: usize,
    width: usize,
    mode: i32,
) -> (Vec<T>, usize, usize) {
    let mut current = values.to_vec();
    let mut height = height;
    let mut width = width;
    for step in rotate_steps(mode) {
        match step {
            RotateStep::Transpose => {
                let plane = height * width;
                let planes = current.len() / plane;
                let mut transposed = vec![T::default(); current.len()];
                for p in 0..planes {
                    let source = &current[p * plane..(p + 1) * plane];
                    let target = &mut transposed[p * plane..(p + 1) * plane];
                    for y in 0..height {
                        for x in 0..width {
                            target[x * height + y] = source[y * width + x];
                        }
                    }
                }
                std::mem::swap(&mut height, &mut width);
                current = transposed;
            }
            RotateStep::HFlip => {
                for row in current.chunks_exact_mut(width) {
                    row.reverse();
                }
            }
            RotateStep::VFlip => {
                let plane = height * width;
                let planes = current.len() / plane;
                let mut flipped = vec![T::default(); current.len()];
                for p in 0..planes {
                    for y in 0..height {
                        let source = &current[p * plane + y * width..p * plane + (y + 1) * width];
                        let target = &mut flipped[p * plane + (height - 1 - y) * width
                            ..p * plane + (height - y) * width];
                        target.copy_from_slice(source);
                    }
                }
                current = flipped;
            }
        }
    }
    (current, height, width)
}

/// Pack the 3-plane float display tensor into one BGRA word per pixel on the
/// GPU, matching the fused `isp.display_uint32_bgra` layout MNN presents.
///
/// The word is `B | G<<8 | R<<16 | 0xFF<<24` (little-endian bytes = BGRA), so
/// the readback is 4 bytes/pixel instead of 12 and the presenter consumes it
/// unchanged.
fn pack_display_words(rgb: Tensor<4>) -> Tensor<4, Int> {
    let [_, _, height, width] = rgb.dims();
    let quantized = rgb
        .mul_scalar(255.0)
        .clamp(0.0, 255.0)
        .floor()
        .cast(IntDType::I32);
    let plane = |channel: usize| {
        quantized
            .clone()
            .slice([0..1, channel..channel + 1])
            .reshape([height, width])
    };
    let red = plane(0);
    let green = plane(1);
    let blue = plane(2);
    blue.bitwise_or(green.bitwise_left_shift_scalar(DisplayBlock::PACKED_RGB_SHIFT_G as i32))
        .bitwise_or(red.bitwise_left_shift_scalar(DisplayBlock::PACKED_RGB_SHIFT_R as i32))
        .bitwise_or_scalar(DisplayBlock::PACKED_RGB_ALPHA)
        .reshape([1, 1, height, width])
}

fn decode_rgb(
    tensor: Tensor<4>,
    format: OutputFormat,
    rotate_mode: Option<i32>,
    quantize_on_gpu: bool,
    out: Option<&mut [u8]>,
) -> IspResult<DecodedRgb> {
    let dims = tensor.dims().to_vec();
    if dims.len() != 4 || dims[0] != 1 || dims[1] != 3 {
        return Err(IspError::Unsupported(format!(
            "Burn RGB pipeline output has unexpected shape {dims:?}; expected [1,3,H,W]"
        )));
    }
    let (height, width) = (dims[2], dims[3]);
    let plane = height * width;

    // PackedRgb is one BGRA word per pixel, exactly what the fused
    // `isp.display_uint32_bgra` shader emits and what the presenter consumes.
    // Pack it on the GPU so the readback is 4 bytes/pixel instead of the
    // 12 bytes/pixel of the three f32 planes.
    if format == OutputFormat::PackedRgb {
        let words = pack_display_words(tensor).into_data();
        let values = words.as_slice::<i32>().map_err(|error| {
            IspError::Unsupported(format!("Burn packed display output is not i32: {error}"))
        })?;
        let (values, height, width) = match rotate_mode {
            Some(mode) if mode != 0 => rotate_frame(values, height, width, mode),
            _ => (values.to_vec(), height, width),
        };
        if let Some(out) = out {
            let needed = values.len() * 4;
            if out.len() >= needed {
                for (chunk, word) in out.as_chunks_mut::<4>().0.iter_mut().zip(values.iter()) {
                    *chunk = word.to_le_bytes();
                }
                return Ok((Vec::new(), None, width, height, Some(needed)));
            }
        }
        let bytes = values.iter().flat_map(|word| word.to_le_bytes()).collect();
        return Ok((bytes, None, width, height, None));
    }

    // u8 handoff on the GPU: quantize (mul -> clamp -> floor -> cast) so the
    // readback carries 1 byte/element (6.2 MB at 1080p) instead of f32
    // (24.9 MB), mirroring MNN's in-graph u8 output. floor() before the cast
    // pins the result to truncation, i.e. identical to `as u8` on the host.
    // Quantization is elementwise and rotation is a permutation, so rotating
    // the u8 planes commutes with the f32 path's rotate-then-quantize order.
    if quantize_on_gpu
        && matches!(
            format,
            OutputFormat::PackedRgb
                | OutputFormat::Bgra
                | OutputFormat::Rgba
                | OutputFormat::Argb
                | OutputFormat::Abgr
                | OutputFormat::Rgb
                | OutputFormat::Bgr
        )
    {
        let quantized = tensor
            .mul_scalar(255.0)
            .clamp(0.0, 255.0)
            .floor()
            .cast(IntDType::U8);
        let data = quantized.into_data();
        let values = data.as_slice::<u8>().map_err(|error| {
            IspError::Unsupported(format!("Burn RGB pipeline output is not u8: {error}"))
        })?;
        if values.len() < plane * 3 {
            return Err(IspError::Unsupported(format!(
                "Burn RGB output has {} values, needs {}",
                values.len(),
                plane * 3
            )));
        }
        let (values, height, width) = match rotate_mode {
            Some(mode) if mode != 0 => rotate_frame(values, height, width, mode),
            _ => (values[..plane * 3].to_vec(), height, width),
        };
        let plane = height * width;
        let written = out.and_then(|buffer| {
            pack_u8_into(
                format,
                &values[..plane],
                &values[plane..plane * 2],
                &values[plane * 2..plane * 3],
                width,
                height,
                buffer,
            )
        });
        let bytes = if written.is_some() {
            Vec::new()
        } else {
            pack_u8(
                format,
                &values[..plane],
                &values[plane..plane * 2],
                &values[plane * 2..plane * 3],
                width,
                height,
            )
        };
        return Ok((bytes, None, width, height, written));
    }

    let data = tensor.into_data();
    let values = data.as_slice::<f32>().map_err(|error| {
        IspError::Unsupported(format!("Burn RGB pipeline output is not f32: {error}"))
    })?;
    if values.len() < plane * 3 {
        return Err(IspError::Unsupported(format!(
            "Burn RGB output has {} values, needs {}",
            values.len(),
            plane * 3
        )));
    }
    let (values, height, width) = match rotate_mode {
        Some(mode) if mode != 0 => rotate_frame(values, height, width, mode),
        _ => (values[..plane * 3].to_vec(), height, width),
    };
    let plane = height * width;
    let r = &values[..plane];
    let g = &values[plane..plane * 2];
    let b = &values[plane * 2..plane * 3];
    let mut bytes = Vec::new();
    let mut floats = None;
    let mut written = None;

    match format {
        OutputFormat::FloatRgb => {
            bytes.reserve(values.len() * 4);
            for value in &values {
                bytes.extend_from_slice(&value.to_le_bytes());
            }
            floats = Some(values.clone());
        }
        OutputFormat::FloatBgra => {
            let mut planar = Vec::with_capacity(plane * 4);
            planar.extend(b.iter().map(|value| value * 255.0));
            planar.extend(g.iter().map(|value| value * 255.0));
            planar.extend(r.iter().map(|value| value * 255.0));
            planar.extend(std::iter::repeat_n(255.0, plane));
            bytes.reserve(planar.len() * 4);
            for value in &planar {
                bytes.extend_from_slice(&value.to_le_bytes());
            }
            floats = Some(planar);
        }
        OutputFormat::Float16Rgb => {
            let planar: Vec<f32> = values.iter().map(|value| value * 255.0).collect();
            bytes.reserve(planar.len() * 2);
            for value in &planar {
                bytes.extend_from_slice(&f32_to_f16(*value).to_le_bytes());
            }
            floats = Some(planar);
        }
        OutputFormat::Float16Bgra => {
            let mut planar = Vec::with_capacity(plane * 4);
            planar.extend(b.iter().map(|value| value * 255.0));
            planar.extend(g.iter().map(|value| value * 255.0));
            planar.extend(r.iter().map(|value| value * 255.0));
            planar.extend(std::iter::repeat_n(255.0, plane));
            bytes.reserve(planar.len() * 2);
            for value in &planar {
                bytes.extend_from_slice(&f32_to_f16(*value).to_le_bytes());
            }
            floats = Some(planar);
        }
        OutputFormat::PackedRgb
        | OutputFormat::Bgra
        | OutputFormat::Rgba
        | OutputFormat::Argb
        | OutputFormat::Abgr
        | OutputFormat::Rgb
        | OutputFormat::Bgr => {
            let quantize = |plane_values: &[f32]| -> Vec<u8> {
                plane_values
                    .iter()
                    .map(|value| (value * 255.0).clamp(0.0, 255.0) as u8)
                    .collect()
            };
            let red = quantize(r);
            let green = quantize(g);
            let blue = quantize(b);
            written = out.and_then(|buffer| {
                pack_u8_into(format, &red, &green, &blue, width, height, buffer)
            });
            bytes = if written.is_some() {
                Vec::new()
            } else {
                pack_u8(format, &red, &green, &blue, width, height)
            };
        }
    }
    Ok((bytes, floats, width, height, written))
}

/// Bytes `pack_u8` writes for `format`; 0 for the float formats.
fn packed_u8_len(format: OutputFormat, width: usize, height: usize) -> usize {
    let plane = width * height;
    match format {
        OutputFormat::PackedRgb => plane * 4,
        OutputFormat::Bgra | OutputFormat::Rgba | OutputFormat::Argb | OutputFormat::Abgr => {
            plane * 4
        }
        OutputFormat::Rgb | OutputFormat::Bgr => plane * 3,
        _ => 0,
    }
}

/// Pack already-quantized u8 planes into a caller-owned buffer.
///
/// Returns the bytes written, or `None` when the format is not a u8 layout or
/// `out` is too small. The locked output AHB is passed here so the display
/// frame is written once, straight into the buffer the presenter reads.
fn pack_u8_into(
    format: OutputFormat,
    r: &[u8],
    g: &[u8],
    b: &[u8],
    width: usize,
    height: usize,
    out: &mut [u8],
) -> Option<usize> {
    let needed = packed_u8_len(format, width, height);
    if needed == 0 || out.len() < needed {
        return None;
    }
    let plane = width * height;
    let mut offset = 0;
    match format {
        OutputFormat::PackedRgb => {
            for index in 0..plane {
                let word = (b[index] as u32)
                    | ((g[index] as u32) << 8)
                    | ((r[index] as u32) << 16)
                    | (255u32 << 24);
                out[offset..offset + 4].copy_from_slice(&word.to_le_bytes());
                offset += 4;
            }
        }
        OutputFormat::Bgra
        | OutputFormat::Rgba
        | OutputFormat::Argb
        | OutputFormat::Abgr
        | OutputFormat::Rgb
        | OutputFormat::Bgr => {
            for index in 0..plane {
                let (red, green, blue) = (r[index], g[index], b[index]);
                let pixel: &[u8] = match format {
                    OutputFormat::Bgra => &[blue, green, red, 255],
                    OutputFormat::Rgba => &[red, green, blue, 255],
                    OutputFormat::Argb => &[255, red, green, blue],
                    OutputFormat::Abgr => &[255, blue, green, red],
                    OutputFormat::Rgb => &[red, green, blue],
                    OutputFormat::Bgr => &[blue, green, red],
                    _ => unreachable!("float formats handled above"),
                };
                out[offset..offset + pixel.len()].copy_from_slice(pixel);
                offset += pixel.len();
            }
        }
        _ => unreachable!("float formats handled above"),
    }
    Some(offset)
}

/// Pack already-quantized u8 planes into the host output layout. Shared by
/// the f32 decode path and the GPU-quantize fast path so both produce
/// byte-identical output.
fn pack_u8(
    format: OutputFormat,
    r: &[u8],
    g: &[u8],
    b: &[u8],
    width: usize,
    height: usize,
) -> Vec<u8> {
    let mut bytes = vec![0u8; packed_u8_len(format, width, height)];
    match pack_u8_into(format, r, g, b, width, height, &mut bytes) {
        Some(_) => bytes,
        None => Vec::new(),
    }
}

fn f32_to_f16(value: f32) -> u16 {
    let bits = value.to_bits();
    let sign = ((bits >> 16) & 0x8000) as u16;
    let exponent = ((bits >> 23) & 0xff) as i32 - 127 + 15;
    let mantissa = bits & 0x7f_ffff;
    if exponent <= 0 {
        if exponent < -10 {
            return sign;
        }
        let shifted = (mantissa | 0x80_0000) >> (14 - exponent);
        let rounded = ((shifted + 1) >> 1) << 1;
        return sign | (rounded as u16 >> 1);
    }
    if exponent >= 31 {
        return sign | 0x7c00;
    }
    let mut rounded = (mantissa + 0x1000) >> 13;
    let mut adjusted = exponent;
    if rounded == 0x800 {
        rounded = 0;
        adjusted += 1;
        if adjusted >= 31 {
            return sign | 0x7c00;
        }
    }
    sign | (((adjusted as u16) << 10) | rounded as u16)
}

fn apply_runtime_inputs(inputs: &mut Inputs, context: &RuntimeContext) {
    let pattern = context.bayer_pattern.clamp(0, 3) as usize;
    let demo: &[f32; 12] = match pattern {
        1 => &DEMO_GRBG,
        2 => &DEMO_GBRG,
        3 => &DEMO_BGGR,
        _ => &DEMO_RGGB,
    };
    let wb_folded = !inputs.has("BAYERWBBLOCK/BAYER_GAINS");
    let fused_ccm = inputs.has("DEMOSAICCCMBLOCK/W");
    let primitive_demosaic = inputs.has("DemosaicBlock/w");
    let tone_stage = inputs.has("ToneBlock/contrast");
    let tone = &context.isp_tone;

    if inputs.has("RgbDownscaleBlock/sizes") {
        // LITE declares its RGB working size with an explicit Resize. The
        // output size is a runtime tensor, so bind it to the actual frame
        // (half the sensor, the post-demosaic working size) instead of the
        // 64x64 canonical default baked at build time.
        let out_h = (context.height() / 2).max(1);
        let out_w = (context.width() / 2).max(1);
        inputs.set_i32("RgbDownscaleBlock/sizes", &[1, 3, out_h, out_w]);
    }

    for name in BAYER_WB_GAINS_ALIASES {
        inputs.set_f32(name, &context.bayer);
    }
    if fused_ccm {
        let mut fused = [0.0f32; 12];
        for i in 0..3 {
            for j in 0..4 {
                let mut value = 0.0f32;
                for k in 0..3 {
                    value += context.ccm[i * 3 + k] * demo[k * 4 + j];
                }
                if wb_folded {
                    value *= context.bayer[j];
                }
                fused[i * 4 + j] = if tone_stage {
                    value
                } else {
                    value * tone.contrast
                };
            }
        }
        for name in DEMOSAIC_CCM_W_ALIASES {
            inputs.set_f32(name, &fused);
        }
        let bias = if tone_stage {
            [0.0f32; 3]
        } else {
            [tone.brightness; 3]
        };
        for name in DEMOSAIC_CCM_B_ALIASES {
            inputs.set_f32(name, &bias);
        }
    }

    let mut demo_wb = *demo;
    if wb_folded && !fused_ccm {
        for k in 0..3 {
            for j in 0..4 {
                demo_wb[k * 4 + j] *= context.bayer[j];
            }
        }
    }
    inputs.set_f32("DemosaicBlock/w", &demo_wb);
    inputs.set_f32("DemosaicBlock/b", &[0.0f32; 3]);

    let mut ccm_matrix = context.ccm;
    if wb_folded && !fused_ccm && !primitive_demosaic {
        for i in 0..3 {
            for k in 0..3 {
                let mut weighted = 0.0f32;
                let mut total = 0.0f32;
                for j in 0..4 {
                    let weight = demo[k * 4 + j];
                    weighted += weight * context.bayer[j];
                    total += weight;
                }
                if total > 0.0 {
                    ccm_matrix[i * 3 + k] *= weighted / total;
                }
            }
        }
    }
    for name in ccm_matrix_aliases("ccm") {
        inputs.set_f32(&name, &ccm_matrix);
    }

    let ee_kernel: [f32; 27] = [
        0.0, -0.5, 0.0, -0.5, 3.0, -0.5, 0.0, -0.5, 0.0, //
        0.0, -0.5, 0.0, -0.5, 3.0, -0.5, 0.0, -0.5, 0.0, //
        0.0, -0.5, 0.0, -0.5, 3.0, -0.5, 0.0, -0.5, 0.0,
    ];
    inputs.set_f32("EeBlock/kernel_ee", &ee_kernel);
    inputs.set_f32("EeBlock/bias_ee", &[0.0f32; 3]);

    for namespace in [
        "isp_unpack_blc",
        "isp_unpack16_blc",
        "isp_unpack32_blc",
        "BlcBlock",
        "BlcBlock_dpc",
    ] {
        inputs.set_f32(&format!("{namespace}/bayer_pattern"), &[pattern as f32]);
        inputs.set_f32(
            &format!("{namespace}/max_val"),
            &[context.sensor_max.max(1.0)],
        );
    }
    for name in BAYER_PATTERN_ALIASES {
        inputs.set_f32(name, &[pattern as f32]);
    }
    for name in ISP_WHITE_LEVEL_ALIASES {
        inputs.set_f32(name, &[context.sensor_max.max(1.0)]);
    }
    inputs.set_f32("NormalizeBlock/max_val", &[context.sensor_max.max(1.0)]);
    if let Some(blc) = context.blc_values {
        // The primitive graph divides the frame by `max_val` before subtracting
        // BLC, so the sensor-count offsets must be normalized by the same
        // white level. Subtracting raw counts from a [0,1] tensor clamps the
        // whole frame to zero (or, through a non-neutral CCM, to magenta).
        let scale = if context.sensor_max > 0.0 {
            1.0 / context.sensor_max
        } else {
            0.0
        };
        let normalized = blc.map(|value| value * scale);
        for name in BLC_VALS_ALIASES {
            inputs.set_f32(name, &normalized);
        }
    }

    let inv_gamma = if tone.gamma > 0.0 {
        1.0 / tone.gamma
    } else {
        1.0
    };
    for name in TONE_INV_GAMMA_ALIASES {
        inputs.set_f32(name, &[inv_gamma]);
    }
    for name in TONE_CONTRAST_ALIASES {
        inputs.set_f32(name, &[tone.contrast]);
    }
    for name in TONE_BRIGHTNESS_ALIASES {
        inputs.set_f32(name, &[tone.brightness]);
    }
    for name in TONE_EXPOSURE_ALIASES {
        inputs.set_f32(name, &[context.exposure.max(0.05)]);
    }
    for name in CLIP_ZERO_ALIASES {
        inputs.set_f32(name, &[0.0]);
    }
    for name in CLIP_ONE_ALIASES {
        inputs.set_f32(name, &[1.0]);
    }
    for namespace in [
        "BayerWbBlock",
        "CcmBlock_ccm",
        "SaturationBlock",
        "BlcBlock_dpc",
    ] {
        inputs.set_f32(&format!("{namespace}/zero"), &[0.0]);
        inputs.set_f32(&format!("{namespace}/one"), &[1.0]);
    }

    let sat = context.isp_saturation.clamp(0.0, 2.0);
    inputs.set_f32("saturation/scale", &[sat; 3]);
    inputs.set_f32("Sharpen/strength", &[context.isp_sharpen]);
    inputs.set_f32("LdciBlock/strength", &[context.ldci_strength]);
    inputs.set_f32(
        "FcsBlock/gain",
        &[context.ccm[0], context.ccm[4], context.ccm[8]],
    );
    inputs.set_f32("FcsBlock/bias", &[tone.brightness; 3]);

    for (name, channels, scale) in [
        ("vignetting_lsc/gain_map", 4i64, 2i64),
        ("vignetting/gain_map", 3i64, 2i64),
    ] {
        if !inputs.has(name) {
            continue;
        }
        let gain_height = (context.height() / scale).max(1);
        let gain_width = (context.width() / scale).max(1);
        let gain = if context.lsc_strength <= 0.001 {
            vec![1.0f32; gain_height as usize * gain_width as usize * channels as usize]
        } else {
            VignettingBlock::gain_map_channels(
                gain_height as u32,
                gain_width as u32,
                context.lsc_strength,
                2.0,
                channels as u32,
            )
        };
        inputs.set_f32_shaped(name, &gain, &[1, channels, gain_height, gain_width]);
    }
}

impl RuntimeContext {
    fn height(&self) -> i64 {
        self.height as i64
    }

    fn width(&self) -> i64 {
        self.width as i64
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cam_isp::blocks::RawInputBlock;

    const WIDTH: u32 = 8;
    const HEIGHT: u32 = 8;

    fn ndarray() -> Device {
        #[allow(deprecated)]
        Device::ndarray()
    }

    fn raw_frame() -> Vec<u8> {
        let mut raw = Vec::new();
        for y in 0..HEIGHT {
            for x in 0..WIDTH {
                let value: u16 = 2000 + (x * 37 + y * 11) as u16;
                raw.extend_from_slice(&value.to_le_bytes());
            }
        }
        raw
    }

    fn build_pipeline(kind: PipelineKind) -> BurnPipeline {
        let mut blocks = canonical_blocks(kind);
        let head = blocks.remove(0);
        BurnPipeline::new(head.as_ref(), &blocks, ndarray(), 21, false)
            .unwrap_or_else(|error| panic!("{} pipeline: {error}", kind.label()))
    }

    fn process(
        kind: PipelineKind,
        format: OutputFormat,
    ) -> IspResult<(PipelineOutput, Option<PipelineStats>)> {
        let pipeline = build_pipeline(kind);
        let raw = raw_frame();
        let mut params = ProcessParams::new(WIDTH, HEIGHT, &raw);
        params.sensor_max = 4095.0;
        params.output_format = format;
        let controller = Mutex::new(IspController::new());
        let output = pipeline.run(&params, &IspParams::identity(), &controller)?;
        let stats = wait_stats(&pipeline);
        Ok((output, stats))
    }

    /// Drain stats for up to a second: readbacks run on reader threads now.
    fn wait_stats(pipeline: &BurnPipeline) -> Option<PipelineStats> {
        for _ in 0..1000 {
            if let Some(stats) = pipeline.take_pending_stats().expect("take stats") {
                return Some(stats);
            }
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        None
    }

    #[test]
    fn normalizes_black_level_to_the_graph_scale() {
        // The primitive graph divides the frame by `max_val` before it
        // subtracts BLC. Feeding raw sensor counts (64 on this 10-bit sensor)
        // into the [0,1] tensor pushed every pixel negative: the frame came out
        // black, or magenta through a non-neutral CCM.
        let pipeline = build_pipeline(PipelineKind::Fused);
        let raw: Vec<u8> = (0..64 * 64)
            .flat_map(|index| (300 + (index % 500) as u16).to_le_bytes())
            .collect();
        let mut params = ProcessParams::new(64, 64, &raw);
        params.sensor_max = 1023.0;
        params.blc_values = Some([64.0; 4]);
        params.ccm_matrix = Some([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]);
        params.awb_gains = Some([1.0, 1.0, 1.0]);
        params.bayer_gains = Some([1.0, 1.0, 1.0, 1.0]);
        params.output_format = OutputFormat::FloatRgb;
        let controller = Mutex::new(IspController::new());
        let output = pipeline
            .run(&params, &IspParams::identity(), &controller)
            .expect("run");
        let floats = output.float_data.expect("float output");
        assert!(
            floats.iter().any(|value| *value > 0.2),
            "normalised BLC must not zero the frame"
        );
    }

    #[test]
    fn writes_display_frame_into_output_buffer() {
        // With a mapped output buffer the u8 pack writes straight into it and
        // returns no host Vec, so the presenter reads exactly the bytes the
        // host path would have produced.
        let raw = raw_frame();
        let mut params = ProcessParams::new(WIDTH, HEIGHT, &raw);
        params.sensor_max = 4095.0;
        params.output_format = OutputFormat::Bgra;

        let host_pipeline = build_pipeline(PipelineKind::Fused);
        let host_controller = Mutex::new(IspController::new());
        let host = host_pipeline
            .run(&params, &IspParams::identity(), &host_controller)
            .expect("host run");
        let _ = host_pipeline.take_pending_stats().expect("stats");

        let direct_pipeline = build_pipeline(PipelineKind::Fused);
        let direct_controller = Mutex::new(IspController::new());
        let mut buffer = vec![0u8; host.data.len()];
        params.output_buffer = Some((buffer.as_mut_ptr(), buffer.len()));
        let direct = direct_pipeline
            .run(&params, &IspParams::identity(), &direct_controller)
            .expect("direct run");
        let _ = direct_pipeline.take_pending_stats().expect("stats");

        assert!(direct.data.is_empty(), "host Vec must be empty");
        assert_eq!(
            direct.external.map(|external| external.len),
            Some(host.data.len())
        );
        assert_eq!(buffer, host.data, "buffer bytes must match the host path");
    }

    #[test]
    fn input_buffer_unpacks_with_row_stride() {
        // A locked camera AHB is row-padded. The unpack must follow
        // `input_row_stride` instead of assuming the rows are packed, or every
        // row after the first skews by the padding.
        let pipeline = build_pipeline(PipelineKind::Fused);
        let raw = raw_frame();
        let params = ProcessParams::new(WIDTH, HEIGHT, &raw);
        let packed = pipeline
            .frame_tensor(&params)
            .expect("packed rows")
            .into_data()
            .as_slice::<i64>()
            .expect("int tensor")
            .to_vec();

        let padding = 6usize;
        let stride = WIDTH as usize * 2 + padding;
        let mut padded = vec![0xA5u8; stride * HEIGHT as usize];
        for y in 0..HEIGHT as usize {
            let src = y * WIDTH as usize * 2;
            padded[y * stride..y * stride + WIDTH as usize * 2]
                .copy_from_slice(&raw[src..src + WIDTH as usize * 2]);
        }
        let ptr = padded.as_mut_ptr();
        let mut strided = ProcessParams::new(WIDTH, HEIGHT, &[]);
        strided.input_buffer = Some((ptr, padded.len()));
        strided.input_row_stride = stride as u32;
        let strided = pipeline
            .frame_tensor(&strided)
            .expect("strided rows")
            .into_data()
            .as_slice::<i64>()
            .expect("int tensor")
            .to_vec();

        assert_eq!(packed, strided);
    }

    #[test]
    fn detects_all_supported_profile_chains() {
        for kind in PipelineKind::ALL {
            let blocks = canonical_blocks(kind);
            let detected = detect_kind(blocks[0].as_ref(), &blocks[1..])
                .unwrap_or_else(|error| panic!("{} chain not detected: {error}", kind.label()));
            assert_eq!(detected, (kind, None));
        }
    }

    #[test]
    fn detects_chain_with_stats_downscale() {
        // Above `stats_downscale_max` the profile inserts a shared
        // StatsDownscaleBlock into the aux chain. It is not part of the
        // generated model, so detection must ignore it.
        let profile = PipelineProfile::FUSED;
        let mut blocks = profile.build_blocks(1024, 768, 0);
        blocks.extend(profile.build_aux_blocks(768, 1024));
        for block in &mut blocks {
            block.set_opset_mode(BlockOpsetMode::Primitive);
        }
        assert!(
            blocks.iter().any(|block| block.id() == "stats_downscale"),
            "1024x768 should insert the stats downscale"
        );
        let head = blocks.remove(0);
        let (kind, rotate_mode) = detect_kind(head.as_ref(), &blocks)
            .unwrap_or_else(|error| panic!("downscaled chain not detected: {error}"));
        assert_eq!(kind, PipelineKind::Fused);
        assert_eq!(rotate_mode, None);
    }

    #[test]
    fn detects_orientation_block_and_replays_it() {
        let mut blocks = canonical_blocks(PipelineKind::Fused);
        let rotate = cam_isp::blocks::RotateBlock::new(1, 8, 8);
        let position = blocks
            .iter()
            .position(|block| block.id() == "display")
            .expect("FUSED chain has a display block");
        blocks.insert(position, Box::new(rotate));
        let head = blocks.remove(0);
        let (kind, rotate_mode) = detect_kind(head.as_ref(), &blocks)
            .unwrap_or_else(|error| panic!("rotated chain not detected: {error}"));
        assert_eq!(kind, PipelineKind::Fused);
        assert_eq!(rotate_mode, Some(1));

        // 2x3 image, one plane repeated: rot90 swaps the dimensions.
        let values: Vec<f32> = (0..18).map(|value| value as f32).collect();
        let (rotated, height, width) = rotate_frame(&values, 2, 3, 1);
        assert_eq!((height, width), (3, 2));
        // Transpose of [[0,1,2],[3,4,5]] is [[0,3],[1,4],[2,5]];
        // HFlip then gives [[3,0],[4,1],[5,2]].
        let first_plane: Vec<f32> = rotated[..6].to_vec();
        assert_eq!(first_plane, vec![3.0, 0.0, 4.0, 1.0, 5.0, 2.0]);
    }

    #[test]
    fn rejects_unsupported_chains_explicitly() {
        let head = RawInputBlock::new();
        let error = detect_kind(&head, &[]).expect_err("unsupported chain must fail");
        assert!(error.to_string().contains("only supports"));
    }

    #[test]
    fn rejects_custom_and_mnn_opsets_explicitly() {
        for mode in [BlockOpsetMode::Custom, BlockOpsetMode::MnnIspMin] {
            let mut blocks = canonical_blocks(PipelineKind::Lite);
            for block in &mut blocks {
                block.set_opset_mode(mode);
            }
            let head = blocks.remove(0);
            let Err(error) = BurnPipeline::new(head.as_ref(), &blocks, ndarray(), 21, false) else {
                panic!("non-primitive opset must fail")
            };
            assert!(error.to_string().contains("primitive ONNX ops"));
        }
    }

    #[test]
    fn rejects_unsupported_opset_version() {
        let mut blocks = canonical_blocks(PipelineKind::Lite);
        let head = blocks.remove(0);
        let Err(error) = BurnPipeline::new(head.as_ref(), &blocks, ndarray(), 20, false) else {
            panic!("opset 20 must fail")
        };
        assert!(error.to_string().contains("opset 21"));
    }

    #[test]
    fn generated_metadata_matches_forward_contract() {
        for (kind, outputs) in [
            (PipelineKind::Lite, 4),
            (PipelineKind::Med, 5),
            (PipelineKind::Heavy, 6),
            (PipelineKind::Fused, 6),
        ] {
            assert_eq!(kind.outputs().len(), outputs);
            assert!(kind.inputs().contains(&kind.frame_input()));
        }
    }

    #[test]
    fn packed_display_word_is_bgra() {
        // One pixel, r=1.0 g=0.5 b=0.25: the packed word must be
        // B|G<<8|R<<16|0xFF<<24, i.e. little-endian bytes [b, g, r, 255] =
        // [63, 127, 255, 255], the layout the fused shader and the window use.
        let tensor = Tensor::from_data(
            TensorData::new(vec![1.0f32, 0.5, 0.25], [1, 3, 1, 1]),
            &ndarray(),
        );
        let (bytes, floats, width, height, written) =
            decode_rgb(tensor, OutputFormat::PackedRgb, None, false, None).unwrap();
        assert_eq!((width, height), (1, 1));
        assert!(floats.is_none());
        assert_eq!(written, None);
        assert_eq!(bytes, vec![63, 127, 255, 255]);
    }

    #[test]
    fn decodes_every_output_format() {
        let device = ndarray();
        // Fractional (v * 255) values plus the 0.0/1.0 clamps, so the
        // truncation the fast path must reproduce is actually exercised.
        let mut values = Vec::with_capacity(3 * 4 * 4);
        for index in 0..3 * 4 * 4 {
            values.push(index as f32 / (3 * 4 * 4) as f32);
        }
        values[0] = 0.0;
        values[1] = 1.0;
        let tensor = Tensor::from_data(TensorData::new(values, [1, 3, 4, 4]), &device);
        for format in ALL_OUTPUT_FORMATS {
            let (bytes, floats, width, height, written) =
                decode_rgb(tensor.clone(), format, None, false, None)
                    .unwrap_or_else(|error| panic!("{format:?}: {error}"));
            assert_eq!((width, height), (4, 4));
            assert_eq!(written, None);
            assert_eq!(bytes.len(), 4 * 4 * format.bytes_per_pixel());
            assert_eq!(
                floats.is_some(),
                format.is_raw_output() && format != OutputFormat::PackedRgb
            );
            // The GPU-quantize path must be byte-identical to the f32 path
            // for every u8 format (here run on ndarray, same arithmetic).
            if !format.is_raw_output() || format == OutputFormat::PackedRgb {
                let (gpu_bytes, gpu_floats, gw, gh, gpu_written) =
                    decode_rgb(tensor.clone(), format, None, true, None)
                        .unwrap_or_else(|error| panic!("{format:?} gpu: {error}"));
                assert_eq!((gw, gh), (width, height));
                assert_eq!(gpu_written, None);
                assert_eq!(gpu_bytes, bytes, "{format:?} gpu path differs");
                assert!(gpu_floats.is_none());

                // Writing into a caller buffer must produce exactly the same
                // bytes with no host Vec allocated, for both decode paths.
                for quantize in [false, true] {
                    let mut out = vec![0u8; bytes.len()];
                    let (direct, _, dw, dh, direct_written) =
                        decode_rgb(tensor.clone(), format, None, quantize, Some(&mut out))
                            .unwrap_or_else(|error| panic!("{format:?} direct: {error}"));
                    assert_eq!((dw, dh), (width, height));
                    assert_eq!(direct_written, Some(bytes.len()));
                    assert!(direct.is_empty(), "{format:?}: host Vec must be empty");
                    assert_eq!(out, bytes, "{format:?}: direct write differs");
                }
            }
        }
        // Rotation commutes with quantization: rotating the u8 planes after
        // quantizing equals rotating f32 first, then quantizing.
        for mode in 1..=3 {
            let (cpu_bytes, ..) =
                decode_rgb(tensor.clone(), OutputFormat::Bgra, Some(mode), false, None).unwrap();
            let (gpu_bytes, ..) =
                decode_rgb(tensor.clone(), OutputFormat::Bgra, Some(mode), true, None).unwrap();
            assert_eq!(gpu_bytes, cpu_bytes, "rotate mode {mode}");
        }
    }

    #[test]
    fn processes_every_supported_profile() {
        for kind in PipelineKind::ALL {
            let (output, stats) = process(kind, OutputFormat::Bgra)
                .unwrap_or_else(|error| panic!("{}: {error}", kind.label()));
            assert_eq!((output.width, output.height), (WIDTH / 2, HEIGHT / 2));
            assert_eq!(
                output.data.len(),
                (WIDTH / 2) as usize * (HEIGHT / 2) as usize * 4
            );
            let stats = stats
                .unwrap_or_else(|| panic!("{}: one run must leave stats pending", kind.label()));
            assert!(stats.calibration.is_some());
            assert!(stats.channel_means.is_some());
            assert!(stats.zone_stats.is_some());
            assert_eq!(stats.tone_stats.is_some(), kind != PipelineKind::Lite);
            assert_eq!(
                stats.histogram.is_some(),
                matches!(kind, PipelineKind::Heavy | PipelineKind::Fused)
            );
        }
    }

    #[test]
    fn stats_are_deferred_until_taken() {
        let pipeline = build_pipeline(PipelineKind::Lite);
        let raw = raw_frame();
        let mut params = ProcessParams::new(WIDTH, HEIGHT, &raw);
        params.sensor_max = 4095.0;
        let controller = Mutex::new(IspController::new());

        pipeline
            .run(&params, &IspParams::identity(), &controller)
            .expect("first run");
        let stats = wait_stats(&pipeline).expect("pending stats");
        assert!(stats.calibration.is_some());
        assert!(pipeline
            .take_pending_stats()
            .expect("empty readback")
            .is_none());
    }

    #[test]
    fn stats_cadence_skips_unmeasured_frames() {
        let pipeline = build_pipeline(PipelineKind::Lite);
        pipeline.set_stats_stride(2);
        let raw = raw_frame();
        let mut params = ProcessParams::new(WIDTH, HEIGHT, &raw);
        params.sensor_max = 4095.0;
        let controller = Mutex::new(IspController::new());

        // Frame 0 is measured.
        pipeline
            .run(&params, &IspParams::identity(), &controller)
            .expect("first run");
        assert!(wait_stats(&pipeline).is_some());
        // Frame 1 is skipped: its stats tensors are dropped, not read back.
        pipeline
            .run(&params, &IspParams::identity(), &controller)
            .expect("second run");
        assert!(pipeline.take_pending_stats().expect("readback").is_none());
        // Frame 2 is measured again.
        pipeline
            .run(&params, &IspParams::identity(), &controller)
            .expect("third run");
        assert!(wait_stats(&pipeline).is_some());
    }

    #[test]
    fn scene_change_overrides_the_stats_cadence() {
        let pipeline = build_pipeline(PipelineKind::Lite);
        pipeline.set_stats_stride(100);
        let raw = raw_frame();
        let mut params = ProcessParams::new(WIDTH, HEIGHT, &raw);
        params.sensor_max = 4095.0;
        let controller = Mutex::new(IspController::new());

        // Frame 0 is measured by the modulo cadence.
        pipeline
            .run(&params, &IspParams::identity(), &controller)
            .expect("first run");
        assert!(wait_stats(&pipeline).is_some());

        // Frame 1 would be skipped by the 100-frame cadence, but the
        // controller's scene-change flag forces a measurement.
        params.scene_change = 0.5;
        pipeline
            .run(&params, &IspParams::identity(), &controller)
            .expect("second run");
        assert!(wait_stats(&pipeline).is_some());

        // Frame 2 is steady again: the cadence skips it.
        params.scene_change = 0.0;
        pipeline
            .run(&params, &IspParams::identity(), &controller)
            .expect("third run");
        assert!(pipeline.take_pending_stats().expect("readback").is_none());
    }

    #[test]
    fn processes_every_output_format() {
        let raw = raw_frame();
        for format in ALL_OUTPUT_FORMATS {
            let pipeline = build_pipeline(PipelineKind::Lite);
            let mut params = ProcessParams::new(WIDTH, HEIGHT, &raw);
            params.sensor_max = 4095.0;
            params.output_format = format;
            let controller = Mutex::new(IspController::new());
            let output = pipeline
                .run(&params, &IspParams::identity(), &controller)
                .unwrap_or_else(|error| panic!("{format:?}: {error}"));
            assert_eq!(
                output.data.len(),
                (WIDTH / 2) as usize * (HEIGHT / 2) as usize * format.bytes_per_pixel()
            );
            assert_eq!(
                output.float_data.is_some(),
                format.is_raw_output() && format != OutputFormat::PackedRgb
            );
        }
    }

    #[test]
    fn rejects_warp_runtime_inputs() {
        let pipeline = build_pipeline(PipelineKind::Lite);
        let raw = raw_frame();
        let grid = [0.0f32; 2];
        let mut params = ProcessParams::new(WIDTH, HEIGHT, &raw);
        params.warp_grid = Some(&grid);
        let controller = Mutex::new(IspController::new());
        let Err(error) = pipeline.run(&params, &IspParams::identity(), &controller) else {
            panic!("warp inputs must fail")
        };
        assert!(error.to_string().contains("no WarpGrid inputs"));
    }

    #[test]
    fn rejects_malformed_tensor_bindings() {
        assert!(decode_spec(11, &[1], None).is_err());
        assert!(shape::<2>(&[2, 2, 2], 4).is_err());
        assert!(shape::<4>(&[1, 3, 2, 2], 16).is_err());
    }
}
