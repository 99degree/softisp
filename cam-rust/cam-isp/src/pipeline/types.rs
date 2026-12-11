//! ISP pipeline types: block trait, frame, graph composer.
//!
//! This module defines the core types for the ISP processing pipeline:
//! - `IspBlock` trait: interface for processing blocks
//! - `IspFrame`: output frame from the pipeline
//! - `GraphComposer`: builds ONNX models from block chains
//!
//! # Pipeline Architecture
//!
//! ```text
//! Raw Input → Block1 → Block2 → ... → BlockN → Output
//!     ↓
//!   Stats (AE, AWB, etc.)
//! ```

use cam_types::FrameFormat;
use log::{info, warn};
use std::collections::{HashMap, HashSet};

use crate::isp_params::IspParams;

use super::BlockKind;
use crate::onnx::proto::Proto;

/// Fine-grained engine phase durations (nanoseconds) for one frame.
///
/// `IspFrame::prep_duration_ns` / `inference_duration_ns` are the coarse
/// contract. This struct splits them so the visible path can be separated from
/// work that is deliberately deferred: camera fill and 3A readback are not in
/// here because they live outside the engine, but every phase the engine owns
/// is, so a caller can see how much of the frame is actually `runSession`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct FramePhaseTimings {
    /// Controller snapshot and session/slot selection before tensor upload.
    pub setup_ns: u64,
    /// Runtime metadata tensor uploads (`copyFromHostTensor` flushes).
    pub tensor_upload_ns: u64,
    /// MNN `runSession` — the GPU dispatch itself.
    pub inference_ns: u64,
    /// Output tensor shape/format resolution after inference.
    pub output_meta_ns: u64,
    /// Output pixel copy (or external-buffer handoff) to the returned frame.
    pub output_copy_ns: u64,
    /// Deferred 3A statistics readback, filled in by `MnnEngine::process` /
    /// reportable from `StagedFinish` for staged callers.
    pub readback_ns: u64,
}

impl FramePhaseTimings {
    /// Everything done before the frame is ready for inference.
    pub fn prefill_ns(&self) -> u64 {
        self.setup_ns.saturating_add(self.tensor_upload_ns)
    }

    /// Output handling on the visible path (before presentation).
    pub fn output_ns(&self) -> u64 {
        self.output_meta_ns.saturating_add(self.output_copy_ns)
    }

    /// Phases that sit on the visible critical path.
    ///
    /// Readback is excluded: staged callers present the frame before paying it.
    pub fn visible_ns(&self) -> u64 {
        self.prefill_ns()
            .saturating_add(self.inference_ns)
            .saturating_add(self.output_ns())
    }

    /// All engine-owned phases, including deferred readback.
    pub fn total_ns(&self) -> u64 {
        self.visible_ns().saturating_add(self.readback_ns)
    }
}

/// Auxiliary outputs from ISP processing.
///
/// Contains statistics and metadata extracted during pipeline processing.
/// These are used for 3A (AE, AWB, AF) control and diagnostics.
///
/// # Usage
///
/// ```rust,ignore
/// let frame = engine.process(&params)?;
/// if let Some(aux) = frame.aux_output {
///     println!("AE gain: {:?}", aux.ae_gain);
///     println!("AWB gains: {:?}", aux.wb_gains);
/// }
/// ```
#[derive(Debug, Clone)]
pub struct IspAuxOutput {
    /// RGB channel means for AWB statistics
    pub channel_means: Option<[f32; 3]>,
    /// Tone curve statistics
    pub tone_stats: Option<[f32; 3]>,
    /// White balance gains [R, G, B]
    pub wb_gains: Option<[f32; 3]>,
    /// RGB histogram (256 bins per channel)
    pub histogram: Option<Vec<f32>>,
    /// Zone statistics for AE metering
    pub zone_stats: Option<Vec<f32>>,
    /// Focus metric (higher = sharper)
    pub focus_metric: Option<f32>,
    /// Correlated color temperature (Kelvin)
    pub cct: Option<f32>,
    /// Auto-exposure gain
    pub ae_gain: Option<f32>,
    /// Calibration statistics `[24]` from quad-level Bayer analysis.
    pub calibration_stats: Option<[f32; 24]>,
    /// Scene classification for adaptive ISP.
    pub scene_category: Option<String>,
    /// AF phase display string.
    pub af_phase: Option<String>,
    /// Current VCM lens position.
    pub vcm_position: Option<i32>,
    /// EIS compensation `[dx_px, dy_px, roll_deg]`.
    pub eis_compensation: Option<[f32; 3]>,
    /// Whether this frame carried 3A statistics at all.
    ///
    /// `false` means the engine skipped the statistics readback for this frame —
    /// the stats run at a fraction of the frame rate, so most frames have none.
    /// Every `Option` field above is `None` in that case, which is also what a
    /// *tensor that failed to read* looks like; this flag is what tells a consumer
    /// "nothing to update" from "something broke".
    ///
    /// Defaults to `true` so a frame from a chain that always measures (and any
    /// caller-built frame) keeps its old meaning.
    pub stats_measured: bool,
    /// Fine-grained engine timing, when the engine reports it.
    ///
    /// `None` for engines that only fill the coarse `IspFrame` durations.
    pub timing: Option<FramePhaseTimings>,
}

/// ISP frame carrying pixel data.
///
/// Output from `IspEngine::process()`. Contains the processed image
/// and optional auxiliary outputs (statistics, metadata).
///
/// # Layout
///
/// ```text
/// IspFrame {
///     data: [u8]           // Pixel data (format depends on OutputFormat)
///     width: u32           // Width in pixels
///     height: u32          // Height in pixels
///     format: FrameFormat  // Pixel format
///     float_data: Option   // Raw float data (if FloatRgb/FloatBgra)
///     aux: Option          // Statistics and metadata
///     timestamp_ns: u64    // Sensor capture timestamp
///     *_duration_ns: u64   // Performance timing
/// }
/// ```
#[derive(Debug, Clone)]
pub struct IspFrame {
    /// Processed pixel data
    pub data: Vec<u8>,
    /// Width in pixels
    pub width: u32,
    /// Height in pixels
    pub height: u32,
    /// Pixel format of output data
    pub format: FrameFormat,
    /// Raw float data (only for FloatRgb/FloatBgra formats)
    pub float_data: Option<Vec<f32>>,
    /// Auxiliary outputs (statistics, metadata)
    pub aux: Option<IspAuxOutput>,
    /// Per-frame ISP parameters from controller (WB, CCM, tone, etc.)
    pub params: IspParams,
    /// Capture timestamp from sensor (ns since epoch, monotonic).
    pub timestamp_ns: u64,
    /// Frame preparation duration (ns) - time from capture to inference input ready.
    pub prep_duration_ns: u64,
    /// Inference duration (ns).
    pub inference_duration_ns: u64,
    /// Total pipeline duration (ns).
    pub total_duration_ns: u64,
    /// Optional externally-owned buffer that MNN wrote into directly.
    ///
    /// When zero-copy inference is used (`ProcessParams.output_buffer`),
    /// MNN writes the result into the caller's buffer instead of the
    /// engine's heap-allocated `data`. This field holds a pointer + length
    /// into that external memory, and `data` will be empty.
    ///
    /// SAFETY: The pointer must remain valid for the lifetime of the frame
    /// consumer; the engine does not own this memory.
    pub external_data: Option<ExternalBuffer>,
}

/// An externally-owned byte buffer that is not `Send`/`Sync` by virtue of
/// containing a raw pointer, but is explicitly marked `Send` because the
/// caller guarantees the buffer outlives any frame that references it.
///
/// Used for zero-copy inference output: MNN writes into caller-provided
/// memory (e.g. an `AHardwareBuffer` or memfd) and the engine hands back
/// a descriptor instead of copying pixels.
#[derive(Debug, Clone)]
pub struct ExternalBuffer {
    pub ptr: *mut u8,
    pub len: usize,
}

// The buffer is owned by the caller (Android HAL, memfd, CMA, etc.) and
// its lifetime is managed externally, so it is safe to move between threads
// as long as the caller guarantees it outlives the frame.
unsafe impl Send for ExternalBuffer {}
unsafe impl Sync for ExternalBuffer {}

impl Default for IspAuxOutput {
    /// Everything empty except `stats_measured`, which defaults to `true`.
    ///
    /// The derive would give `false`, and a chain that never sets the flag would
    /// then look like one that never measured — silently freezing the 3A loop.
    fn default() -> Self {
        Self {
            channel_means: None,
            tone_stats: None,
            wb_gains: None,
            histogram: None,
            zone_stats: None,
            focus_metric: None,
            cct: None,
            ae_gain: None,
            calibration_stats: None,
            scene_category: None,
            af_phase: None,
            vcm_position: None,
            eis_compensation: None,
            stats_measured: true,
            timing: None,
        }
    }
}

impl IspFrame {
    pub fn new(width: u32, height: u32, format: FrameFormat) -> Self {
        let data = vec![0u8; (width * height * 4) as usize];
        Self {
            data,
            width,
            height,
            format,
            float_data: None,
            aux: None,
            params: IspParams::default(),
            timestamp_ns: 0,
            prep_duration_ns: 0,
            inference_duration_ns: 0,
            total_duration_ns: 0,
            external_data: None,
        }
    }

    /// Build a frame whose pixels live in caller-owned memory.
    ///
    /// `new()` would allocate `width * height * 4` bytes that the zero-copy
    /// branch immediately discards; at 4K that is a pointless ~33 MB resident
    /// allocation per frame. The caller sets `external_data` afterwards.
    pub fn new_external(width: u32, height: u32, format: FrameFormat) -> Self {
        Self {
            data: Vec::new(),
            width,
            height,
            format,
            float_data: None,
            aux: None,
            params: IspParams::default(),
            timestamp_ns: 0,
            prep_duration_ns: 0,
            inference_duration_ns: 0,
            total_duration_ns: 0,
            external_data: None,
        }
    }
}

/// ISP block that contributes ONNX graph fragments to a fused pipeline.
///
/// Blocks form a linked list via `[next]`/`[prev]`, defining the frame buffer flow.
/// GraphComposer takes the head block and traverses via `[next]`.
#[allow(clippy::borrowed_box)]
pub trait IspBlock: Send + std::fmt::Debug {
    /// Unique block identifier.
    fn id(&self) -> &str;

    /// Namespace for tensor names. Defaults to class name.
    fn tensor_ns(&self) -> String;

    /// Tensor name this block reads as its frame buffer input.
    fn input_source(&self) -> Option<&str>;
    fn set_input_source(&mut self, name: &str);

    /// Tensor name this block writes as its frame buffer output.
    fn frame_tensor(&self) -> Option<&str>;

    /// Linked list navigation.
    fn prev(&self) -> Option<&Box<dyn IspBlock>>;
    fn set_prev(&mut self, block: Box<dyn IspBlock>);

    fn next(&self) -> Option<&Box<dyn IspBlock>>;
    fn set_next(&mut self, block: Box<dyn IspBlock>);

    fn is_head(&self) -> bool {
        self.prev().is_none()
    }

    fn is_tail(&self) -> bool {
        self.next().is_none()
    }

    /// Graph-fragment API — ONNX nodes as serialized NodeProto bytes.
    fn nodes(&self) -> Vec<Vec<u8>> {
        vec![]
    }

    /// ONNX initializers as serialized TensorProto bytes.
    fn initializers(&self) -> Vec<Vec<u8>> {
        vec![]
    }

    /// Tensor names this block reads. GraphComposer walks `[prev]` chain to
    /// find the producing block. Unresolved tensors become graph inputs.
    fn input_tensors(&self) -> Vec<String> {
        self.input_source()
            .map(|s| vec![s.to_string()])
            .unwrap_or_default()
    }

    /// Tensor names this block writes.
    fn output_tensors(&self) -> Vec<String> {
        self.frame_tensor()
            .map(|s| vec![s.to_string()])
            .unwrap_or_default()
    }

    /// If non-None, this block is the pipeline input.
    fn graph_input_name(&self) -> Option<&str> {
        if self.is_head() {
            self.frame_tensor()
        } else {
            None
        }
    }

    /// If non-None, this block produces the pipeline output.
    /// Default: tail only. Override in specific blocks (stats, aux hooks) to always output.
    fn graph_output_name(&self) -> Option<&str> {
        if self.is_tail() {
            self.frame_tensor()
        } else {
            None
        }
    }

    fn input_elem_type(&self) -> i32 {
        1 // FLOAT
    }

    fn output_elem_type(&self) -> i32 {
        1 // FLOAT
    }

    fn input_value_info(&self) -> Option<Vec<u8>> {
        None
    }

    fn output_value_info(&self) -> Option<Vec<u8>> {
        None
    }

    /// Every output this block registers with the graph, in order.
    ///
    /// Most blocks produce one tensor and never override this. The plural form
    /// exists because a fused op can legitimately produce more than one: a head
    /// that writes a reduced copy of its frame for the statistics branch has two
    /// outputs, and the graph has to declare both or MNN drops the second —
    /// `OpType_Extra`'s shape computer sizes `outputs[0]` and leaves the rest
    /// copying the *input* shape, which is a mismatch no message explains.
    ///
    /// Defaults to the singular `graph_output_name()`, so nothing that produces one
    /// tensor has to change.
    fn graph_output_names(&self) -> Vec<&str> {
        match self.graph_output_name() {
            Some(n) => vec![n],
            None => vec![],
        }
    }

    /// Value-info for each output, aligned with [`Self::graph_output_names`].
    ///
    /// A block that produces several outputs must override this too: the default
    /// repeats the singular value-info, which is only correct when there is one.
    fn graph_output_value_infos(&self) -> Vec<Vec<u8>> {
        match self.output_value_info() {
            Some(vi) => vec![vi],
            None => vec![],
        }
    }

    /// Spatial extent this block reads, and the one it writes, when it knows.
    ///
    /// `None` means "not stated" — most blocks pass a tensor through unchanged and
    /// have nothing to say. The pairs exist so a chain can be checked for the one
    /// invariant every stage in this pipeline holds: a later stage never reads more
    /// pixels than the stage before it produced. A block that breaks that is not
    /// slow, it is wrong — it is reading a tensor whose geometry it has mis-derived.
    fn declared_extents(&self) -> Option<((i64, i64), (i64, i64))> {
        None
    }

    /// Orientation permutation this block applies to the display frame.
    ///
    /// Only [`RotateBlock`](crate::blocks::RotateBlock) reports one. Engines
    /// that execute a generated graph built from a rotate-free canonical chain
    /// (Burn) use it to reproduce the permutation on the host instead of
    /// rejecting the app's chain. Default `None`: not an orientation stage.
    fn rotate_mode(&self) -> Option<i32> {
        None
    }

    /// Stage interfaces this block provides.
    ///
    /// A single-function block reports one tag; a fused block reports every
    /// stage it replaces (`ToneBlock` is `[Tone, Gamma]`). A specialised stage
    /// reports its general interface and its subtype (`[Demosaic,
    /// DemosaicBilinear]`). Metadata only - behaviour stays in `nodes()`.
    fn kinds(&self) -> &'static [BlockKind] {
        &[]
    }

    /// True for input-shape-dependent preprocessing of the statistics branch.
    ///
    /// `StatsDownscaleBlock` is inserted only when the statistics tensor
    /// exceeds `stats_downscale_max`, so one profile yields different chains
    /// at different resolutions. Engines matching a chain against a canonical
    /// graph (Burn) ignore it: it feeds reductions the generated model
    /// computes internally. Default `false`: a regular pipeline stage.
    fn is_stats_preprocess(&self) -> bool {
        false
    }

    /// Interface tensor names this block's output can be addressed by.
    ///
    /// Derived from [`IspBlock::kinds`]: a fused block is addressable as any
    /// stage it provides, so a consumer wired against a primitive alias
    /// (`demosaic/frame`, `ccm/frame`) still resolves after substitution.
    /// Concrete [`IspBlock::frame_tensor`] names remain the wiring currency;
    /// `GraphComposer::resolve_aliases` rewrites aliases to them.
    fn tensor_aliases(&self) -> Vec<&'static str> {
        self.kinds()
            .iter()
            .map(|kind| kind.tensor_alias())
            .collect()
    }

    /// Additional graph inputs (e.g., "sensor_max", "sizes").
    /// Each entry: (tensor_name, elem_type, shape_dims as i64).
    fn extra_inputs(&self) -> Vec<(String, i64, Vec<i64>)> {
        vec![]
    }

    /// Default raw tensor bytes for each extra input this block formerly
    /// baked as a Const initializer.  The engine caches these at build time
    /// and writes them into MNN input tensors before inference; per-frame
    /// overrides from `isp_params` take precedence.  Returned in any order,
    /// keyed by tensor name.  Empty by default (blocks with no baked values).
    fn extra_input_defaults(&self) -> Vec<(String, Vec<u8>)> {
        vec![]
    }

    /// Auxiliary blocks this block depends on.
    ///
    /// Returns ids of aux blocks (e.g. `"fcs"`, `"ldci"`, `"ee"`)
    /// that must be inserted after this block in the pipeline.
    /// `build_blocks()` collects signals from all main blocks and only
    /// includes aux blocks that are both requested AND profile-allowed.
    fn signals_aux(&self) -> Vec<String> {
        vec![]
    }

    /// Optional custom ONNX op types this block emits, one per entry in
    /// `nodes()`.  When `Some`, each `&str` is the domain-prefixed op_type
    /// for the corresponding node (e.g. "isp::Fcs").  Default `None`
    /// means all nodes are standard ONNX primitive ops.
    fn custom_op_types(&self) -> Option<&[&str]> {
        None
    }

    /// Custom opsets this block requires.  Each entry is `(domain, version)`.
    /// GraphComposer deduplicates across blocks and emits one
    /// `OperatorSetIdProto` per unique `(domain, version)`.  Default empty
    /// means the block only uses the standard ONNX opset.
    fn custom_opsets(&self) -> Vec<(String, i64)> {
        vec![]
    }

    /// Whether this block's ONNX fragment uses custom or primitive ops.
    /// - `Primitive` (default): `custom_op_types()` is metadata only; the
    ///   emitted ONNX uses standard ONNX op types.  GraphComposer may lower
    ///   custom names to primitives before MNN conversion.
    /// - `Custom`: the block emits custom op types in ONNX; the consumer
    ///   must understand them.
    fn opset_mode(&self) -> BlockOpsetMode {
        BlockOpsetMode::Custom
    }

    /// Ask this block to emit a different opset, or ignore the request.
    ///
    /// Only blocks with a fused `isp.*` form can honour it; everything else
    /// keeps emitting standard ONNX ops. The default does nothing, so a caller
    /// can retarget a whole chain without knowing which blocks support it.
    fn set_opset_mode(&mut self, _mode: BlockOpsetMode) {}

    /// True when this block passes its input through unchanged.
    ///
    /// The pipeline builder emits these for stages a profile has turned off, so
    /// positions stay stable when a flag flips. Each one is still a real ONNX
    /// node — an `Identity` or an identity-permutation `Transpose` — which on the
    /// GPU means a full-frame read and write that computes nothing.
    ///
    /// `GraphComposer::elide_noops` removes them and rewires the chain, so this
    /// is the hook that lets a chain keep its structure while the graph does not
    /// pay for it.
    fn is_noop(&self) -> bool {
        false
    }

    /// True for the block that *is* a graph input rather than a stage over one.
    ///
    /// `RawInputPackedBlock` emits no node: its whole job is to declare
    /// `[1,2,H,W/2]` INT32 on the graph boundary. When the block that consumes
    /// that tensor declares the same boundary itself, the placeholder has
    /// nothing left to do and can be dropped.
    fn is_graph_input_placeholder(&self) -> bool {
        false
    }

    /// Does this block read the graph input directly?
    ///
    /// A fused stage that spans the whole head — unpack, normalise, black level,
    /// CFA — takes the sensor tensor as its *own* input, so keeping a
    /// placeholder in front of it would leave two declarations of one boundary,
    /// and one more block in the chain for no node in the graph.
    fn is_graph_input_placeholder_for(&self) -> bool {
        false
    }
}

/// Whether a block's ONNX fragment uses custom or primitive ops.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BlockOpsetMode {
    /// Emit standard primitives; custom names are metadata only.
    Primitive,
    /// Emit custom op types in ONNX; consumer must understand them.
    Custom,
    /// Emit MNN ISP minimum opset — fused isp.* ops matching MNN's
    /// IspChainFusion patterns (e.g., isp.demosaic_g2_ccm, isp.ldci_a).
    /// This is the DEFAULT for MNN Vulkan backend.
    MnnIspMin,
}

impl BlockOpsetMode {
    /// Translate `PipelineProfile::opset_mode` (the integer the profile table
    /// stores) into the enum.
    ///
    /// 0 = Primitive, 1 = Custom, 2 = MnnIspMin; anything else is treated as
    /// Primitive so a bad profile value degrades to the safe form rather than
    /// emitting an op type no backend understands.
    pub fn from_profile(mode: i32) -> Self {
        match mode {
            2 => Self::MnnIspMin,
            1 => Self::Custom,
            _ => Self::Primitive,
        }
    }
}

/// Helper to build a chain of blocks as a Vec.
pub struct PipelineBuilder {
    pub blocks: Vec<Box<dyn IspBlock>>,
}

impl Default for PipelineBuilder {
    fn default() -> Self {
        Self::new()
    }
}

impl PipelineBuilder {
    pub fn new() -> Self {
        Self { blocks: Vec::new() }
    }

    pub fn add_block(mut self, block: Box<dyn IspBlock>) -> Self {
        self.blocks.push(block);
        self
    }

    pub fn build(self) -> Option<Box<dyn IspBlock>> {
        self.blocks.into_iter().next()
    }
}

// =========================================================================
// GraphComposer — merges block graph fragments into a single ONNX model
// Ported from com.camcore.isp.graph.GraphComposer
// =========================================================================

/// Merges block graph fragments into a single ONNX model.
pub struct GraphComposer;

/// Statistics about a pipeline.
#[derive(Debug, Clone)]
pub struct PipelineStats {
    pub block_count: usize,
    pub block_names: Vec<String>,
    pub total_nodes: usize,
    pub total_initializers: usize,
    pub onnx_bytes: usize,
    pub estimated_flops: u64,
    pub estimated_memory_bytes: u64,
}

impl std::fmt::Display for PipelineStats {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "Pipeline: {} blocks ({}), {} ops, {} params, {} bytes ONNX, {:.1} MFLOPs, {:.1} KB",
            self.block_count,
            self.block_names.join(" → "),
            self.total_nodes,
            self.total_initializers,
            self.onnx_bytes,
            self.estimated_flops as f64 / 1e6,
            self.estimated_memory_bytes as f64 / 1024.0,
        )
    }
}

impl GraphComposer {
    const TAG: &'static str = "GraphComposer";

    /// Compose blocks from a Vec into a single ONNX model.
    /// Blocks are in order: index 0 = head, index N-1 = tail.
    /// This is simpler than linked-list walking and avoids ownership issues.
    /// Lower custom domain-prefixed op types in serialized NodeProto bytes
    /// back to their primitive equivalents by stripping the domain prefix.
    ///
    /// For example, `"isp::Mul"` becomes `"Mul"`, `"isp.ml::Conv"` becomes
    /// `"Conv"`.  This is a simple byte-level replacement because the
    /// op_type string is unique within a node and does not collide with
    /// tensor names or attribute values in SoftISP graphs.
    fn lower_custom_op_types(node_bytes: &[u8], custom_types: &[&str]) -> Vec<u8> {
        let Ok(s) = std::str::from_utf8(node_bytes) else {
            return node_bytes.to_vec();
        };
        let mut result = s.to_string();
        for &custom in custom_types {
            if let Some((_, primitive)) = custom.rsplit_once("::") {
                if primitive != custom {
                    result = result.replace(custom, primitive);
                }
            }
        }
        result.into_bytes()
    }

    ///
    /// * `pipeline` — Ordered list of pipeline blocks (head to tail).
    /// * `aux_blocks` — Auxiliary parameter blocks (not in the main pipeline).
    /// * `opset_version` — ONNX opset version.
    ///
    /// Returns serialized ModelProto bytes.
    /// Compose blocks into ONNX, using each block's own `opset_mode()`.
    /// This is the backward-compatible default: blocks in `Primitive` mode
    /// have their custom op types lowered to standard primitives.
    pub fn compose_from_vec(
        pipeline: &[&dyn IspBlock],
        aux_blocks: &[&dyn IspBlock],
        opset_version: i64,
    ) -> Result<Vec<u8>, String> {
        Self::compose_from_vec_with_mode(pipeline, aux_blocks, opset_version, None)
    }

    /// Compose blocks into ONNX with a global opset mode override.
    ///
    /// * `force_mode` — When `Some`, overrides every block's `opset_mode()`:
    ///   - `Primitive` → lower all custom op types to primitives
    ///   - `Custom` → emit custom op types verbatim
    ///     When `None`, use each block's own `opset_mode()`.
    pub fn compose_from_vec_with_mode(
        pipeline: &[&dyn IspBlock],
        aux_blocks: &[&dyn IspBlock],
        opset_version: i64,
        force_mode: Option<BlockOpsetMode>,
    ) -> Result<Vec<u8>, String> {
        eprintln!(
            "GraphComposer::compose_from_vec: pipeline len={}, aux len={}",
            pipeline.len(),
            aux_blocks.len()
        );
        if pipeline.is_empty() {
            return Err("Empty pipeline".to_string());
        }

        // 0. Auto-fusion prepass: detect contiguous primitive runs matching a
        // supported MNN fusion pattern and replace them with a single fused
        // block before node collection. Only the `normalize → blc50 →
        // unpack_cfa` (and `blc` variant) chains are auto-replaced — their
        // semantics are fully representable by `NormalizeBlcUnpackCfa`.
        // Everything else passes through unchanged (conservative).
        let fused_pipeline: Vec<&dyn IspBlock> = Self::auto_fuse_pipeline(pipeline, force_mode);
        let pipeline: &[&dyn IspBlock] = fused_pipeline.as_slice();

        // 1. Validate chain count
        let names: Vec<String> = pipeline
            .iter()
            .map(|b| format!("{}[{}]", b.id(), b.tensor_ns()))
            .collect();
        info!(
            "{}: Pipeline: {} blocks: {}",
            Self::TAG,
            pipeline.len(),
            names.join(" → ")
        );

        let pipeline_head = pipeline[0];
        let pipeline_tail = pipeline[pipeline.len() - 1];
        eprintln!(
            "GraphComposer::compose_from_vec: head={}, tail={}",
            pipeline_head.id(),
            pipeline_tail.id()
        );

        // 2. Walk blocks and set inputSource based on predecessor
        // Since blocks hold their own `input_source` as mutable state,
        // but we only have & references, the caller must set input_source
        // properly before calling this function.
        // We validate the input_source is set to the previous block's frame_tensor.

        // Validate pipeline (warnings only — callers may not call wire_blocks)
        let issues = Self::validate_pipeline(pipeline);
        if !issues.is_empty() {
            warn!(
                "{}: Pipeline validation ({} issues): {}",
                Self::TAG,
                issues.len(),
                issues.join("; ")
            );
        }

        // And the invariant the chain depends on: a stage never reads more pixels
        // than its predecessor wrote. The pipeline only shrinks spatially, so a
        // violation means a block derived its geometry from the wrong size — which
        // shows up as quietly wrong statistics rather than as an error.
        let extents = Self::check_extent_monotonicity(pipeline);
        if !extents.is_empty() {
            warn!(
                "{}: extent check ({} violations): {}",
                Self::TAG,
                extents.len(),
                extents.join("; ")
            );
        }

        // 3. Index all produced tensor names
        let mut produced_by = HashMap::new();
        for blk in pipeline {
            for t in blk.output_tensors() {
                produced_by.insert(t.clone(), blk.id().to_string());
            }
        }
        for blk in aux_blocks {
            for t in blk.output_tensors() {
                produced_by.insert(t.clone(), blk.id().to_string());
            }
        }

        // 4. Validate resolvability of every tensor read by the chain. An
        // unproduced, undeclared tensor becomes a graph input the engine has
        // no value for, which surfaces as a missing-input failure at
        // inference; report it here with the block's stage kinds instead.
        for issue in super::validation::validate_chain(pipeline, aux_blocks) {
            warn!("{}: {}", Self::TAG, issue);
        }

        // 5. Collect nodes, initializers, value infos
        let all_blocks: Vec<&dyn IspBlock> = {
            let mut v: Vec<&dyn IspBlock> = pipeline.to_vec();
            v.extend(aux_blocks.iter().copied());
            v
        };

        // Collect all graph output names up front so we can skip their value_infos.
        // Plural: a fused op may register more than one output tensor.
        let mut graph_output_names: HashSet<String> = HashSet::new();
        for blk in &all_blocks {
            for name in blk.graph_output_names() {
                graph_output_names.insert(name.to_string());
            }
        }

        let mut all_nodes = Vec::new();
        // GraphProto field 5 (initializer). Most baked constants were migrated
        // to runtime graph inputs (see `extra_inputs()`), but some tensors
        // cannot be runtime inputs at all: MNN consults their *contents* while
        // propagating shapes during `resizeSession`, long before the engine
        // could write a value. Resize `scales` is the case that forced this —
        // as a graph input it dereferenced a null host pointer
        // (`InterpComputer` → `scalePtr[i]`) and the session was never created.
        //
        // These come from `IspBlock::initializers()`, which returns serialized
        // `TensorProto`s. They are NOT also registered as graph inputs: MNN's
        // converter only emits an `OpType_Input` op for a graph input that has
        // no matching initializer.
        let mut all_initializers: Vec<Vec<u8>> = Vec::new();
        let mut graph_inputs = Vec::new();
        let mut all_outputs = Vec::new();
        let mut value_infos = Vec::new();
        let mut extra_input_names = HashSet::new();
        let graph_name = format!("{}_pipeline", pipeline_head.id());

        for blk in &all_blocks {
            let mut nodes = blk.nodes();
            // Determine whether to lower custom op types for this block.
            // - If force_mode is set, it overrides per-block opset_mode().
            // - Otherwise, use the block's own opset_mode().
            // MnnIspMin mode: emit exact MNN isp.* opset names (no lowering).
            let should_lower = match force_mode {
                Some(BlockOpsetMode::Primitive) => true,
                Some(BlockOpsetMode::Custom) => false,
                Some(BlockOpsetMode::MnnIspMin) => false,
                None => blk.opset_mode() == BlockOpsetMode::Primitive,
            };
            // Lowering pass: for blocks in Primitive mode, rewrite custom
            // domain-prefixed op types back to their primitive equivalents
            // (strip the domain prefix, e.g. "isp::Mul" -> "Mul").
            // This lets blocks declare semantic names while keeping MNN
            // compatibility — MNN sees only standard primitives.
            if should_lower {
                if let Some(custom_types) = blk.custom_op_types() {
                    for node_bytes in &mut nodes {
                        *node_bytes = Self::lower_custom_op_types(node_bytes, custom_types);
                    }
                }
            }
            all_nodes.extend(nodes);
            all_initializers.extend(blk.initializers());

            // Intermediate tensor value info for type inference (→ field 13)
            // Only for non-Identity blocks
            let is_identity = blk.id() == "normalize"
                || blk.id() == "cfa"
                || blk.id() == "blc"
                || blk.id() == "wb"
                || blk.id() == "ccm"
                || blk.id() == "tone"
                || blk.id() == "demosaic";
            if !is_identity {
                // Add value_info for all output tensors (except graph input/output)
                for tname in blk.output_tensors() {
                    let is_input = pipeline_head.graph_input_name().is_some_and(|n| n == tname);
                    let is_output = graph_output_names.contains(&tname);
                    if !is_input && !is_output {
                        value_infos.push(Proto::value_info(
                            &tname,
                            &[
                                Proto::tensor_dim_param("N"),
                                Proto::tensor_dim_param("C"),
                                Proto::tensor_dim_param("H"),
                                Proto::tensor_dim_param("W"),
                            ],
                            blk.output_elem_type(),
                        ));
                    }
                }
                // Add value_info for all input tensors that have a producer
                for tname in blk.input_tensors() {
                    if produced_by.contains_key(&tname) && !tname.is_empty() {
                        let is_input = pipeline_head.graph_input_name().is_some_and(|n| n == tname);
                        if !is_input {
                            value_infos.push(Proto::value_info(
                                &tname,
                                &[
                                    Proto::tensor_dim_param("N"),
                                    Proto::tensor_dim_param("C"),
                                    Proto::tensor_dim_param("H"),
                                    Proto::tensor_dim_param("W"),
                                ],
                                blk.input_elem_type(),
                            ));
                        }
                    }
                }
            }

            // Graph input from head block (→ field 11)
            if std::ptr::eq(*blk as *const _, pipeline_head as *const _) {
                if let Some(name) = blk.graph_input_name() {
                    let vi = blk.input_value_info().ok_or_else(|| {
                        format!("Head block {} has no input_value_info", blk.id())
                    })?;
                    graph_inputs.push(vi);
                    info!("{}: graph input: {} → {}", Self::TAG, blk.id(), name);
                }
            }

            // Graph output: all non-head blocks register outputs to prevent MNN DCE.
            // A single-block graph (head == tail) must still register its output.
            //
            // Plural so a fused op can register a second (auxiliary) output: every
            // one it declares has to reach the graph, or MNN drops the extra tensor
            // and the consumer of it reads nothing.
            let is_tail = std::ptr::eq(*blk as *const _, pipeline_tail as *const _);
            let is_head = std::ptr::eq(*blk as *const _, pipeline_head as *const _);
            let names = blk.graph_output_names();
            let infos = blk.graph_output_value_infos();
            if !names.is_empty() && infos.len() == names.len() {
                for (name, vi) in names.iter().zip(infos) {
                    // Only the *first* output is the pipeline's frame; any further
                    // ones are auxiliary and go after it so downstream consumers of
                    // the frame keep their index.
                    if is_tail && name == &names[0] {
                        all_outputs.insert(0, vi);
                    } else if !is_head || name != &names[0] {
                        all_outputs.push(vi);
                    }
                    info!("{}: graph output: {} → {}", Self::TAG, blk.id(), name);
                }
            } else if is_tail && !is_head {
                if let Some(vi) = blk.output_value_info() {
                    all_outputs.insert(0, vi);
                    info!(
                        "{}: graph output (tail): {} → {}",
                        Self::TAG,
                        blk.id(),
                        blk.frame_tensor().unwrap_or("?")
                    );
                }
            }

            // Extra runtime inputs — add to graph inputs even if also an initializer
            // (ONNX allows a tensor in both field 5 initializers and field 11 inputs;
            // the input value overrides the initializer at runtime.)
            for (name, elem_type, dims) in blk.extra_inputs() {
                if extra_input_names.contains(&name) {
                    continue; // Already registered (dedup across blocks)
                }
                extra_input_names.insert(name.clone());
                let shape_dims: Vec<Vec<u8>> =
                    dims.iter().map(|d| Proto::tensor_dim_value(*d)).collect();
                let vi = Proto::value_info(&name, &shape_dims, elem_type as i32);
                value_infos.push(vi.clone());
                graph_inputs.push(vi);
                info!(
                    "{}: extra input: {} (elem_type={})",
                    Self::TAG,
                    name,
                    elem_type
                );
            }
        }

        if graph_inputs.is_empty() {
            return Err("No graph inputs".to_string());
        }
        if all_outputs.is_empty() {
            return Err("No graph outputs".to_string());
        }

        info!(
            "{}: {} nodes, {} initializers, {} graph inputs, {} outputs, {} value_infos",
            Self::TAG,
            all_nodes.len(),
            all_initializers.len(),
            graph_inputs.len(),
            all_outputs.len(),
            value_infos.len()
        );

        let graph = Proto::graph(
            &graph_name,
            &all_nodes,
            &graph_inputs,
            &all_outputs,
            &all_initializers,
            &value_infos,
        );

        // Collect custom opsets from all blocks and emit one
        // OperatorSetIdProto per unique (domain, version).
        let mut custom_domains: std::collections::HashSet<(String, i64)> =
            std::collections::HashSet::new();
        for blk in &all_blocks {
            for (domain, version) in blk.custom_opsets() {
                custom_domains.insert((domain.clone(), version));
            }
        }
        let mut opset_imports: Vec<Vec<u8>> = vec![Proto::opset("", opset_version)];
        for (domain, version) in &custom_domains {
            opset_imports.push(Proto::opset_domain(domain, *version));
        }
        let opset_refs: Vec<&[u8]> = opset_imports.iter().map(|o| o.as_slice()).collect();
        let model = Proto::model_multi_opset(11, &opset_refs, "cam_rust_graph_composer", &graph);

        info!(
            "{}: model has {} opset imports",
            Self::TAG,
            opset_refs.len()
        );

        Ok(model)
    }

    /// Legacy: walk the linked list via next() pointers.
    pub fn compose(
        head: &dyn IspBlock,
        aux_blocks: &[&dyn IspBlock],
        opset_version: i64,
    ) -> Result<Vec<u8>, String> {
        let chain = Self::walk_chain(head)?;
        eprintln!("GraphComposer::compose: chain length = {}", chain.len());
        eprintln!(
            "GraphComposer::compose: aux_blocks length = {}",
            aux_blocks.len()
        );
        // If the chain only has the head and there are aux_blocks,
        // treat aux_blocks as part of the main pipeline
        if chain.len() == 1 && !aux_blocks.is_empty() {
            let mut full_chain = chain;
            full_chain.extend_from_slice(aux_blocks);
            eprintln!(
                "GraphComposer::compose: using full_chain length = {}",
                full_chain.len()
            );
            Self::compose_from_vec_with_mode(&full_chain, &[], opset_version, None)
        } else {
            eprintln!("GraphComposer::compose: using chain + aux_blocks");
            Self::compose_from_vec_with_mode(&chain, aux_blocks, opset_version, None)
        }
    }

    /// Walk the main chain starting from head.
    fn walk_chain(mut block: &dyn IspBlock) -> Result<Vec<&dyn IspBlock>, String> {
        let mut chain = Vec::new();
        loop {
            chain.push(block);
            match block.next() {
                Some(next) => {
                    block = &**next;
                }
                None => break,
            }
        }
        if chain.is_empty() {
            return Err("Empty main chain".to_string());
        }
        Ok(chain)
    }

    /// Wire each block's input_source to the previous block's frame_tensor.
    /// Must be called before `compose_from_vec`.
    pub fn wire_blocks(blocks: &mut [Box<dyn IspBlock>]) {
        // Set the head block's input_source to its graph_input_name
        if let Some(name) = blocks[0].graph_input_name().map(|s| s.to_string()) {
            blocks[0].set_input_source(&name);
        }
        for i in 1..blocks.len() {
            let prev = blocks[i - 1].frame_tensor().unwrap_or("--").to_string();
            blocks[i].set_input_source(&prev);
        }
    }

    /// Remove pass-through blocks and rewire the chain around them.
    ///
    /// A `noop` block exists so the builder can leave a stage slot empty without
    /// every other stage shifting. In the graph it is a whole node — an
    /// `Identity`, or a `Transpose(perm=[0,1,2,3])` — that reads and writes a
    /// full frame to compute nothing. On the FUSED chain that is 13 of 14
    /// remaining nodes, so eliding them is the difference between a graph that
    /// is mostly copies and one that is mostly work.
    ///
    /// Returns the blocks that do something, wired to each other. A chain of
    /// nothing but noops comes back empty: there is no work to express.
    /// Rewrite interface-alias inputs to the concrete producer tensor.
    ///
    /// A block may wire its input to a [`BlockKind::tensor_alias`] instead of a
    /// concrete `frame_tensor()`. That is what lets a fused block substitute
    /// for a primitive sequence: the consumer keeps asking for `demosaic/frame`
    /// or `ccm/frame`, and whichever producer provides that interface is
    /// found. Resolution is forward-only and nearest-producer wins, so
    /// concrete names are never touched and duplicate instances stay ordered.
    pub fn resolve_aliases(blocks: &mut [Box<dyn IspBlock>]) {
        let mut produced: HashMap<&'static str, String> = HashMap::new();
        let mut concrete: HashSet<String> = HashSet::new();
        for block in blocks.iter_mut() {
            if let Some(current) = block.input_source().map(str::to_string) {
                if !concrete.contains(&current) {
                    if let Some(target) = produced.get(current.as_str()) {
                        block.set_input_source(target);
                    }
                }
            }
            if let Some(tensor) = block.frame_tensor() {
                let tensor = tensor.to_string();
                concrete.insert(tensor.clone());
                for alias in block.tensor_aliases() {
                    produced.insert(alias, tensor.clone());
                }
            }
        }
    }

    pub fn elide_noops(blocks: Vec<Box<dyn IspBlock>>) -> Vec<Box<dyn IspBlock>> {
        // A graph-input placeholder whose first consumer declares the boundary
        // itself has nothing to declare. This is what makes the head one block:
        // `raw_input_packed` -> `isp_unpack_blc_normal_cfa` is two blocks and one
        // ONNX node, and the placeholder's only lasting effect was to be counted.
        let adopts_input = blocks
            .iter()
            .any(|b| !b.is_graph_input_placeholder() && b.is_graph_input_placeholder_for());
        let mut kept: Vec<Box<dyn IspBlock>> = blocks
            .into_iter()
            .filter(|b| !b.is_noop() && !(adopts_input && b.is_graph_input_placeholder()))
            .collect();
        if kept.is_empty() {
            return kept;
        }
        Self::wire_blocks(&mut kept);
        kept
    }

    /// Auto-fusion prepass: scan for contiguous runs whose block IDs match a
    /// supported MNN fusion pattern and replace each run with a single fused
    /// block. Currently the only auto-fused pattern is
    /// `normalize → blc50 → unpack_cfa` (or the `blc` variant), whose chain
    /// semantics are fully representable by `NormalizeBlcUnpackCfa`.
    ///
    /// The fused block preserves the first block's graph input and the last
    /// block's frame tensor so downstream wiring still resolves. All other
    /// blocks pass through unchanged. A global `Primitive` override is carried
    /// into the replacement block so consumers that cannot execute `isp.*`
    /// still receive a standard ONNX graph.
    fn auto_fuse_pipeline<'a>(
        pipeline: &'a [&'a dyn IspBlock],
        force_mode: Option<BlockOpsetMode>,
    ) -> Vec<&'a dyn IspBlock> {
        use crate::blocks::NormalizeBlcUnpackCfa;
        use crate::pipeline::IspFusionPatterns;

        let ids: Vec<&str> = pipeline.iter().map(|b| b.id()).collect();
        let mut result: Vec<&dyn IspBlock> = Vec::with_capacity(pipeline.len());
        let mut i = 0;
        while i < pipeline.len() {
            // Try the 3-block normalize → blc50/blc → unpack_cfa pattern.
            let matched = i + 3 <= ids.len()
                && ids[i] == "normalize"
                && (ids[i + 1] == "blc50" || ids[i + 1] == "blc")
                && ids[i + 2] == "unpack_cfa"
                && IspFusionPatterns::match_fused(&ids[i..i + 3]).is_some();
            if matched {
                let chain: [&dyn IspBlock; 3] = [pipeline[i], pipeline[i + 1], pipeline[i + 2]];
                let mut fused = NormalizeBlcUnpackCfa::from_chain(&chain);
                if force_mode == Some(BlockOpsetMode::Primitive) {
                    fused.set_opset_mode(BlockOpsetMode::Primitive);
                }
                info!(
                    "{}: auto-fused {} + {} + {} → {}",
                    Self::TAG,
                    ids[i],
                    ids[i + 1],
                    ids[i + 2],
                    fused.id()
                );
                // Leak the fused block into a 'static reference so it can be
                // returned alongside the borrowed pipeline slices. The fused
                // block owns no resources that escape the model (tensors are
                // identified by name), so this is safe for the single
                // compose_from_vec_with_mode pass.
                let fused_ref: &'a dyn IspBlock = Box::leak(Box::new(fused));
                result.push(fused_ref);

                i += 3;
            } else {
                result.push(pipeline[i]);
                i += 1;
            }
        }
        result
    }

    /// Insert a BridgeIdentityBlock between every pair of consecutive blocks,
    /// then wire the expanded chain. Returns the new Vec with identity
    /// passthroughs bridging each block pair. Bridge blocks emit `Transpose`
    /// with identity permutation `[0,1,2,3]` — distinct from bare `Identity`
    /// ops — so bridge boundaries are unambiguous in the MNN opset.
    ///
    /// Each bridge block is named `id_{prev_id}_{next_id}` so every
    /// pipeline position is uniquely identifiable in the ONNX graph.
    pub fn wire_blocks_with_identities(blocks: Vec<Box<dyn IspBlock>>) -> Vec<Box<dyn IspBlock>> {
        if blocks.is_empty() {
            return blocks;
        }
        let cap = blocks.len() * 2 - 1;
        let mut expanded: Vec<Box<dyn IspBlock>> = Vec::with_capacity(cap);
        for (i, block) in blocks.into_iter().enumerate() {
            if i > 0 {
                let prev_id = expanded.last().map(|b| b.id()).unwrap_or("?");
                let bridge_name = format!("id_{}_{}", prev_id, block.id());
                expanded.push(Box::new(crate::blocks::BridgeIdentityBlock::new(
                    &bridge_name,
                )));
            }
            expanded.push(block);
        }
        Self::wire_blocks(&mut expanded);
        expanded
    }

    /// Validate pipeline before ONNX emission.
    /// Returns list of warnings/errors.
    pub fn validate_pipeline(pipeline: &[&dyn IspBlock]) -> Vec<String> {
        let mut issues = Vec::new();

        if pipeline.is_empty() {
            issues.push("Pipeline is empty".into());
            return issues;
        }

        // Check for duplicate block IDs
        let mut seen_ids = std::collections::HashSet::new();
        for blk in pipeline {
            if !seen_ids.insert(blk.id()) {
                issues.push(format!("Duplicate block ID: '{}'", blk.id()));
            }
        }

        // Check input_source is set for all blocks except the first
        for (i, blk) in pipeline.iter().enumerate() {
            if i > 0 {
                if let Some(src) = blk.input_source() {
                    if src.is_empty() {
                        issues.push(format!("Block '{}' has empty input_source", blk.id()));
                    }
                } else {
                    issues.push(format!("Block '{}' has no input_source", blk.id()));
                }
            }
        }

        // Check tensor connectivity: each block's input should be produced by a predecessor
        let mut produced: std::collections::HashSet<String> = std::collections::HashSet::new();
        for (i, blk) in pipeline.iter().enumerate() {
            if i > 0 {
                if let Some(src) = blk.input_source() {
                    if !produced.contains(src) && !src.is_empty() {
                        issues.push(format!(
                            "Block '{}' input '{}' not produced by any predecessor",
                            blk.id(),
                            src
                        ));
                    }
                }
            }
            for t in blk.output_tensors() {
                produced.insert(t);
            }
        }

        // Check for empty output tensors
        for blk in pipeline {
            if blk.output_tensors().is_empty() {
                issues.push(format!("Block '{}' has no output tensors", blk.id()));
            }
        }

        issues
    }

    /// Check that no stage reads more pixels than its predecessor wrote.
    ///
    /// The pipeline only ever shrinks spatially — demosaic halves, a downscale
    /// reduces, a statistics tap pools. A stage that declares a *larger* input than
    /// the tensor feeding it has mis-derived its geometry from the size it was given
    /// at build time, and the usual symptom is silently wrong values rather than an
    /// error: `ZoneStatsBlock` computes its kernel as `h / rows`, so a stale `h`
    /// makes the zones the wrong size and nothing in the graph complains.
    ///
    /// Returns the violations as human-readable strings; empty means the chain is
    /// consistent. Blocks that do not state their extents are skipped.
    pub fn check_extent_monotonicity(chain: &[&dyn IspBlock]) -> Vec<String> {
        let mut issues = Vec::new();
        let mut produced: std::collections::HashMap<String, (i64, i64)> =
            std::collections::HashMap::new();

        for blk in chain {
            if let Some((inp, out)) = blk.declared_extents() {
                if let Some(src) = blk.input_source() {
                    if let Some(produced_dims) = produced.get(src) {
                        if inp.0 > produced_dims.0 || inp.1 > produced_dims.1 {
                            issues.push(format!(
                                "Block '{}' reads {}x{} but '{}' produced {}x{}: \
                                 a stage cannot grow",
                                blk.id(),
                                inp.1,
                                inp.0,
                                src,
                                produced_dims.1,
                                produced_dims.0
                            ));
                        }
                    }
                }
                produced.insert(blk.frame_tensor().unwrap_or("").to_string(), out);
            }
        }
        issues
    }

    /// Validate pipeline and generate auto-fix suggestions.
    pub fn validate_with_fixes(pipeline: &[&dyn IspBlock]) -> (Vec<String>, Vec<String>) {
        let issues = Self::validate_pipeline(pipeline);
        let mut fixes = Vec::new();

        for issue in &issues {
            if issue.contains("empty input_source") {
                fixes.push(
                    "Set input_source to predecessor's frame_tensor via wire_blocks()".into(),
                );
            }
            if issue.contains("not produced by any predecessor") {
                fixes.push(
                    "Add missing block before this one to produce the required tensor".into(),
                );
            }
            if issue.contains("Duplicate block ID") {
                fixes.push("Remove duplicate block or give it a unique ID".into());
            }
            if issue.contains("Pipeline is empty") {
                fixes.push("Add at least an UnpackBlock and DisplayBlock".into());
            }
        }

        (issues, fixes)
    }

    /// Compose with auto-wiring and return pipeline stats.
    pub fn compose_auto(
        blocks: &mut [Box<dyn IspBlock>],
        aux_blocks: &[&dyn IspBlock],
        opset_version: i64,
        force_mode: Option<BlockOpsetMode>,
    ) -> Result<(Vec<u8>, PipelineStats), String> {
        // Auto-wire input sources
        Self::wire_blocks(blocks);

        // Collect stats before composing
        let block_names: Vec<String> = blocks.iter().map(|b| b.id().to_string()).collect();
        let total_nodes: usize = blocks.iter().map(|b| b.nodes().len()).sum();
        let total_inits: usize = blocks.iter().map(|b| b.extra_input_defaults().len()).sum();

        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        let onnx = Self::compose_from_vec_with_mode(&refs, aux_blocks, opset_version, force_mode)?;

        let stats = PipelineStats {
            block_count: blocks.len(),
            block_names,
            total_nodes,
            total_initializers: total_inits,
            onnx_bytes: onnx.len(),
            estimated_flops: 0,
            estimated_memory_bytes: 0,
        };

        Ok((onnx, stats))
    }

    /// Full pipeline composition: validate → auto-wire → compose → stats.
    /// Returns (onnx_bytes, stats, validation_issues).
    pub fn compose_full(
        blocks: &mut [Box<dyn IspBlock>],
        aux_blocks: &[&dyn IspBlock],
        opset_version: i64,
        force_mode: Option<BlockOpsetMode>,
    ) -> Result<(Vec<u8>, PipelineStats, Vec<String>), String> {
        // Auto-wire
        Self::wire_blocks(blocks);

        // Validate
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        let issues = Self::validate_pipeline(&refs);

        // Compute FLOPs/memory estimates before mutable borrow
        let (flops, _) = Self::pipeline_flops_estimate(&refs, 1920, 1080);
        let (mem, _) = Self::pipeline_memory_estimate(&refs, 1920, 1080);
        drop(refs);

        // Compose
        let (onnx, mut stats) = Self::compose_auto(blocks, aux_blocks, opset_version, force_mode)?;

        // Auto-populate estimates
        stats.estimated_flops = flops;
        stats.estimated_memory_bytes = mem;

        Ok((onnx, stats, issues))
    }

    /// Full pipeline composition with specific resolution for accurate estimates.
    /// FLOPs and memory estimates use the given width/height instead of default 1080p.
    pub fn compose_full_at(
        blocks: &mut [Box<dyn IspBlock>],
        aux_blocks: &[&dyn IspBlock],
        opset_version: i64,
        w: u32,
        h: u32,
        force_mode: Option<BlockOpsetMode>,
    ) -> Result<(Vec<u8>, PipelineStats, Vec<String>), String> {
        // Auto-wire
        Self::wire_blocks(blocks);

        // Validate
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        let issues = Self::validate_pipeline(&refs);

        // Compute FLOPs/memory at requested resolution
        let (flops, _) = Self::pipeline_flops_estimate(&refs, w, h);
        let (mem, _) = Self::pipeline_memory_estimate(&refs, w, h);
        drop(refs);

        // Compose
        let (onnx, mut stats) = Self::compose_auto(blocks, aux_blocks, opset_version, force_mode)?;

        stats.estimated_flops = flops;
        stats.estimated_memory_bytes = mem;

        Ok((onnx, stats, issues))
    }

    /// Generate a text report of the pipeline.
    pub fn pipeline_report(blocks: &[&dyn IspBlock]) -> String {
        let mut lines = Vec::new();
        lines.push(format!("Pipeline Report ({} blocks)", blocks.len()));
        lines.push("─".repeat(60));

        for (i, blk) in blocks.iter().enumerate() {
            let nodes = blk.nodes().len();
            let inits = blk.extra_input_defaults().len();
            let inputs = blk.input_tensors().join(", ");
            let outputs = blk.output_tensors().join(", ");
            lines.push(format!(
                "  {:2}. {:<20} nodes={:<3} inits={:<2} [{}] → [{}]",
                i + 1,
                blk.id(),
                nodes,
                inits,
                inputs,
                outputs
            ));
        }

        lines.push("─".repeat(60));
        let total_nodes: usize = blocks.iter().map(|b| b.nodes().len()).sum();
        let total_inits: usize = blocks.iter().map(|b| b.extra_input_defaults().len()).sum();
        lines.push(format!(
            "  Total: {} ops, {} initializers",
            total_nodes, total_inits
        ));

        lines.join("\n")
    }

    /// One-line pipeline summary.
    pub fn pipeline_summary(blocks: &[&dyn IspBlock]) -> String {
        let total_nodes: usize = blocks.iter().map(|b| b.nodes().len()).sum();
        let names: Vec<&str> = blocks.iter().map(|b| b.id()).collect();
        format!(
            "{} blocks ({} ops): {}",
            blocks.len(),
            total_nodes,
            names.join(" → ")
        )
    }

    /// Compose ONNX + convert to MNN in one call.
    /// Returns (onnx_bytes, mnn_path, stats).
    #[cfg(feature = "mnn")]
    pub fn compose_and_convert(
        blocks: &mut [Box<dyn IspBlock>],
        aux_blocks: &[&dyn IspBlock],
        opset_version: i64,
        mnn_dir: &std::path::Path,
        name: &str,
        force_mode: Option<BlockOpsetMode>,
    ) -> Result<(Vec<u8>, std::path::PathBuf, PipelineStats), String> {
        let (onnx, stats, issues) =
            Self::compose_full(blocks, aux_blocks, opset_version, force_mode)?;
        if !issues.is_empty() {
            eprintln!("Warning: {} validation issues", issues.len());
            for issue in &issues {
                eprintln!("  - {}", issue);
            }
        }

        let mnn_path = mnn_dir.join(format!("{}.mnn", name));

        let mnn_bytes = crate::mnn_converter::convert_onnx_buffer(&onnx)
            .map_err(|e| format!("convert: {}", e))?;
        std::fs::write(&mnn_path, &mnn_bytes).map_err(|e| format!("write mnn: {}", e))?;

        Ok((onnx, mnn_path, stats))
    }

    /// Benchmark ONNX emission: generate + measure time.
    pub fn compose_benchmark(
        blocks: &mut [Box<dyn IspBlock>],
        aux_blocks: &[&dyn IspBlock],
        opset_version: i64,
        force_mode: Option<BlockOpsetMode>,
    ) -> Result<(Vec<u8>, PipelineStats, f64), String> {
        let t0 = std::time::Instant::now();
        let (onnx, stats, _issues) =
            Self::compose_full(blocks, aux_blocks, opset_version, force_mode)?;
        let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
        Ok((onnx, stats, elapsed_ms))
    }

    /// Estimate FLOPs for the pipeline at given resolution.
    /// Returns (total_flops, per_block_flops).
    pub fn pipeline_flops_estimate(
        blocks: &[&dyn IspBlock],
        w: u32,
        h: u32,
    ) -> (u64, Vec<(String, u64)>) {
        let pixels = (w as u64) * (h as u64);
        let mut total = 0u64;
        let mut per_block = Vec::new();

        for blk in blocks {
            let flops = match blk.id() {
                // Conv: 2 * out_ch * in_ch * kH * kW * pixels
                id if id.starts_with("demosaic") => 9 * pixels, // 3x3 conv per channel
                id if id.starts_with("ccm") => 18 * pixels,     // 3x3 matrix * 3 channels
                id if id.starts_with("warp") => 5 * pixels,     // bilinear sample + grid
                id if id.starts_with("chromatic") => 15 * pixels, // 3x GridSample
                id if id.starts_with("sharpen") => 8 * pixels,  // AvgPool + Sub + Add
                id if id.starts_with("colorspace") => 18 * pixels, // 3x3 matrix
                id if id.starts_with("gamma") => 6 * pixels,    // Log + Mul + Exp
                id if id.starts_with("auto_contrast") => 4 * pixels, // Sub + Mul + Add
                id if id.starts_with("display") => 3 * pixels,  // scale + clamp
                id if id.starts_with("unpack") => 2 * pixels,   // scale + channel extract
                _ => pixels,                                    // default: 1 flop/pixel
            };
            total += flops;
            per_block.push((blk.id().to_string(), flops));
        }

        (total, per_block)
    }

    /// Estimate memory usage (bytes) for the pipeline at given resolution.
    /// Returns (total_bytes, per_block_bytes).
    pub fn pipeline_memory_estimate(
        blocks: &[&dyn IspBlock],
        w: u32,
        h: u32,
    ) -> (u64, Vec<(String, u64)>) {
        let f32_size = 4u64;
        let pixels = (w as u64) * (h as u64);
        let mut total = 0u64;
        let mut per_block = Vec::new();

        for blk in blocks {
            // Each block typically has one [1,3,H,W] output = 3*H*W*4 bytes
            // Some blocks (unpack) produce 4ch, some (demosaic) produce 3ch
            let channels: u64 = match blk.id() {
                id if id.starts_with("display") => 4, // RGBA
                id if id.starts_with("noise") => 1,   // noise map
                _ => 3,                               // RGB
            };
            let output_bytes = channels * pixels * f32_size;
            // Initializer data
            let init_bytes: u64 = blk
                .extra_input_defaults()
                .iter()
                .map(|i| i.1.len() as u64)
                .sum();
            let block_total = output_bytes + init_bytes;
            total += block_total;
            per_block.push((blk.id().to_string(), block_total));
        }

        (total, per_block)
    }

    /// Full pipeline benchmark: validate + auto-wire + compose + measure time.
    pub fn compose_full_benchmark(
        blocks: &mut [Box<dyn IspBlock>],
        aux_blocks: &[&dyn IspBlock],
        opset_version: i64,
        force_mode: Option<BlockOpsetMode>,
    ) -> Result<(Vec<u8>, PipelineStats, Vec<String>, f64), String> {
        let t0 = std::time::Instant::now();
        let (onnx, stats, issues) =
            Self::compose_full(blocks, aux_blocks, opset_version, force_mode)?;
        let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
        Ok((onnx, stats, issues, elapsed_ms))
    }

    /// Generate a complete pipeline analysis report.
    pub fn compose_report(blocks: &[&dyn IspBlock], w: u32, h: u32) -> String {
        let mut lines = Vec::new();
        lines.push(format!("Pipeline Analysis ({}×{})", w, h));
        lines.push("═".repeat(60));
        lines.push("".to_string());

        // Structure
        lines.push("Structure:".into());
        lines.push(Self::pipeline_report(blocks));
        lines.push("".into());

        // Summary
        lines.push("Summary:".into());
        lines.push(format!("  {}", Self::pipeline_summary(blocks)));
        lines.push("".into());

        // FLOPs
        let (flops, flops_detail) = Self::pipeline_flops_estimate(blocks, w, h);
        lines.push(format!("Compute: {:.1} MFLOPs", flops as f64 / 1e6));
        for (name, f) in &flops_detail {
            lines.push(format!("  {:<20} {:.1} MFLOPs", name, *f as f64 / 1e6));
        }
        lines.push("".into());

        // Memory
        let (mem, mem_detail) = Self::pipeline_memory_estimate(blocks, w, h);
        lines.push(format!("Memory:  {:.1} KB output", mem as f64 / 1024.0));
        for (name, m) in &mem_detail {
            lines.push(format!("  {:<20} {:.1} KB", name, *m as f64 / 1024.0));
        }

        lines.join("\n")
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::blocks::*;

    #[test]
    fn test_frame_phase_timings_split_visible_and_deferred() {
        let t = FramePhaseTimings {
            setup_ns: 1_000_000,
            tensor_upload_ns: 2_000_000,
            inference_ns: 10_000_000,
            output_meta_ns: 500_000,
            output_copy_ns: 1_500_000,
            readback_ns: 4_000_000,
        };
        assert_eq!(t.prefill_ns(), 3_000_000);
        assert_eq!(t.output_ns(), 2_000_000);
        assert_eq!(t.visible_ns(), 15_000_000);
        assert_eq!(t.total_ns(), 19_000_000);
    }

    #[test]
    fn test_frame_phase_timings_default_is_identity() {
        assert_eq!(FramePhaseTimings::default().visible_ns(), 0);
        assert_eq!(FramePhaseTimings::default().total_ns(), 0);
        assert!(IspAuxOutput::default().timing.is_none());
    }

    #[test]
    fn external_frame_does_not_allocate_pixels() {
        let frame = IspFrame::new_external(3840, 2160, FrameFormat::Rgba8888);
        assert!(frame.data.is_empty());
        assert!(frame.external_data.is_none());
        assert_eq!(frame.width, 3840);
        assert_eq!(frame.height, 2160);
        assert_eq!(frame.format, FrameFormat::Rgba8888);
    }

    #[test]
    fn test_default_pipeline_composition() {
        // Build the standard 9-block pipeline
        let raw = RawInputBlock::new();
        let mut norm = NormalizeBlock::new();
        let mut cfa = CfaBlock::new();
        let mut blc = BlcBlock::new();
        let mut wb = BayerWbBlock::new();
        let mut dem = DemosaicBlock::new(2); // GBRG
        let mut ccm = CcmBlock::new();
        let mut tone = ToneBlock::new();
        let mut tone_lut = ToneLutBlock::new();
        let mut disp = DisplayBlock::new(1280);

        // Link blocks
        norm.set_input_source(raw.frame_tensor().unwrap_or(""));
        cfa.set_input_source(norm.frame_tensor().unwrap_or(""));
        blc.set_input_source(cfa.frame_tensor().unwrap_or(""));
        wb.set_input_source(blc.frame_tensor().unwrap_or(""));
        dem.set_input_source(wb.frame_tensor().unwrap_or(""));
        ccm.set_input_source(dem.frame_tensor().unwrap_or(""));
        tone.set_input_source(ccm.frame_tensor().unwrap_or(""));
        tone_lut.set_input_source(tone.frame_tensor().unwrap_or(""));
        disp.set_input_source(tone_lut.frame_tensor().unwrap_or(""));

        let pipeline: Vec<&dyn IspBlock> = vec![
            &raw, &norm, &cfa, &blc, &wb, &dem, &ccm, &tone, &tone_lut, &disp,
        ];
        let model = GraphComposer::compose_from_vec(&pipeline, &[], 16).expect("Compose failed");
        assert!(!model.is_empty());
        assert!(model.len() > 2000); // Expected ~2719 bytes
    }

    #[test]
    fn test_validate_empty_pipeline() {
        let issues = GraphComposer::validate_pipeline(&[]);
        assert_eq!(issues.len(), 1);
        assert!(issues[0].contains("empty"));
    }

    #[test]
    fn test_validate_with_fixes_empty() {
        let (issues, fixes) = GraphComposer::validate_with_fixes(&[]);
        assert_eq!(issues.len(), 1);
        assert!(!fixes.is_empty());
        assert!(fixes[0].contains("UnpackBlock"));
    }

    #[test]
    fn test_validate_with_fixes_duplicate() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(480, 640)),
            Box::new(UnpackBlock::new().with_concrete_dims(480, 640)),
        ];
        GraphComposer::wire_blocks(&mut blocks);
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        let (issues, fixes) = GraphComposer::validate_with_fixes(&refs);
        assert!(issues.iter().any(|i| i.contains("Duplicate")));
        assert!(!fixes.is_empty());
    }

    #[test]
    fn test_validate_good_pipeline() {
        let _unpack = UnpackBlock::new().with_concrete_dims(480, 640);
        let _demosaic = DemosaicCcmBlock::new(0);
        let _display = DisplayBlock::new(640);
        // Wire them
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(480, 640)),
            Box::new(DemosaicCcmBlock::new(0)),
            Box::new(DisplayBlock::new(640)),
        ];
        GraphComposer::wire_blocks(&mut blocks);
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        let issues = GraphComposer::validate_pipeline(&refs);
        assert!(
            issues.is_empty(),
            "good pipeline should have no issues: {:?}",
            issues
        );
    }

    #[test]
    fn test_validate_empty_input_source() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(480, 640)),
            Box::new(DemosaicCcmBlock::new(0)), // input_source not set
            Box::new(DisplayBlock::new(640)),
        ];
        // Only wire first->second, skip second->third
        let first_tensor = blocks[0].frame_tensor().unwrap().to_string();
        blocks[1].set_input_source(&first_tensor);
        // blocks[2] input_source is empty by default
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        let issues = GraphComposer::validate_pipeline(&refs);
        assert!(!issues.is_empty(), "should detect empty input_source");
    }

    #[test]
    fn test_compose_auto_wires_and_composes() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(480, 640)),
            Box::new(DemosaicCcmBlock::new(0)),
            Box::new(DisplayBlock::new(640)),
        ];
        let (onnx, stats) = GraphComposer::compose_auto(&mut blocks, &[], 16, None).unwrap();
        assert!(!onnx.is_empty());
        assert_eq!(stats.block_count, 3);
        assert_eq!(stats.block_names, vec!["unpack", "demosaic_ccm", "display"]);
        assert!(stats.total_nodes > 0);
        assert!(stats.onnx_bytes > 200);
        println!("Stats: {}", stats);
    }

    #[test]
    fn test_pipeline_stats_display() {
        let stats = PipelineStats {
            block_count: 2,
            block_names: vec!["a".into(), "b".into()],
            total_nodes: 10,
            total_initializers: 5,
            onnx_bytes: 1024,
            estimated_flops: 5_000_000,
            estimated_memory_bytes: 2048 * 1024,
        };
        let s = format!("{}", stats);
        assert!(s.contains("2 blocks"));
        assert!(s.contains("10 ops"));
        assert!(s.contains("1024 bytes"));
        assert!(s.contains("5.0 MFLOPs"));
        assert!(s.contains("2048.0 KB"));
    }

    #[test]
    fn test_compose_full_validates_and_composes() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(480, 640)),
            Box::new(DemosaicCcmBlock::new(0)),
            Box::new(DisplayBlock::new(640)),
        ];
        let (onnx, stats, issues) =
            GraphComposer::compose_full(&mut blocks, &[], 16, None).unwrap();
        assert!(!onnx.is_empty());
        assert_eq!(stats.block_count, 3);
        assert!(
            issues.is_empty(),
            "wired pipeline should have no issues: {:?}",
            issues
        );
        assert!(stats.estimated_flops > 0, "FLOPs should be auto-populated");
        assert!(
            stats.estimated_memory_bytes > 0,
            "memory should be auto-populated"
        );
    }

    #[test]
    fn test_compose_full_at_4k() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(2160, 3840)),
            Box::new(DemosaicCcmBlock::new(2)),
            Box::new(DisplayBlock::new(3840)),
        ];
        let (onnx, stats, _) =
            GraphComposer::compose_full_at(&mut blocks, &[], 16, 3840, 2160, None).unwrap();
        assert!(!onnx.is_empty());
        assert!(stats.estimated_flops > 0);
        println!(
            "4K: {} MFLOPs, {} KB",
            stats.estimated_flops / 1_000_000,
            stats.estimated_memory_bytes / 1024
        );
    }

    #[test]
    fn test_pipeline_report() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(480, 640)),
            Box::new(DemosaicCcmBlock::new(0)),
            Box::new(DisplayBlock::new(640)),
        ];
        GraphComposer::wire_blocks(&mut blocks);
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        let report = GraphComposer::pipeline_report(&refs);
        assert!(report.contains("Pipeline Report"));
        assert!(report.contains("3 blocks"));
        assert!(report.contains("unpack"));
        assert!(report.contains("display"));
        println!("{}", report);
    }

    #[test]
    fn test_pipeline_summary() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(480, 640)),
            Box::new(DemosaicCcmBlock::new(0)),
            Box::new(DisplayBlock::new(640)),
        ];
        GraphComposer::wire_blocks(&mut blocks);
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        let summary = GraphComposer::pipeline_summary(&refs);
        assert!(summary.contains("3 blocks"));
        assert!(summary.contains("unpack"));
        assert!(summary.contains("display"));
        println!("Summary: {}", summary);
    }

    #[test]
    #[ignore = "benchmark"]
    fn test_compose_benchmark_returns_time() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(480, 640)),
            Box::new(DemosaicCcmBlock::new(0)),
            Box::new(DisplayBlock::new(640)),
        ];
        let (onnx, stats, elapsed_ms) =
            GraphComposer::compose_benchmark(&mut blocks, &[], 16, None).unwrap();
        assert!(!onnx.is_empty());
        assert!(elapsed_ms >= 0.0);
        assert!(stats.block_count == 3);
        println!("Emission: {:.2} ms, {} bytes", elapsed_ms, onnx.len());
    }

    #[test]
    fn test_pipeline_flops_estimate() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(1080, 1920)),
            Box::new(DemosaicCcmBlock::new(0)),
            Box::new(DisplayBlock::new(1920)),
        ];
        GraphComposer::wire_blocks(&mut blocks);
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        let (total, per_block) = GraphComposer::pipeline_flops_estimate(&refs, 1920, 1080);
        assert!(total > 0);
        assert_eq!(per_block.len(), 3);
        println!("FHD FLOPs: {} ({:.1} MFLOPs)", total, total as f64 / 1e6);
    }

    #[test]
    fn test_pipeline_memory_estimate() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(1080, 1920)),
            Box::new(DemosaicCcmBlock::new(0)),
            Box::new(DisplayBlock::new(1920)),
        ];
        GraphComposer::wire_blocks(&mut blocks);
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        let (total, per_block) = GraphComposer::pipeline_memory_estimate(&refs, 1920, 1080);
        assert!(total > 0);
        assert_eq!(per_block.len(), 3);
        println!("FHD memory: {} ({:.1} KB)", total, total as f64 / 1024.0);
    }

    #[test]
    fn test_compose_report() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(1080, 1920)),
            Box::new(DemosaicCcmBlock::new(0)),
            Box::new(DisplayBlock::new(1920)),
        ];
        GraphComposer::wire_blocks(&mut blocks);
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        let report = GraphComposer::compose_report(&refs, 1920, 1080);
        assert!(report.contains("Pipeline Analysis"));
        assert!(report.contains("1920×1080"));
        assert!(report.contains("Compute:"));
        assert!(report.contains("Memory:"));
        println!("{}", report);
    }

    #[test]
    #[ignore = "benchmark"]
    fn test_compose_full_benchmark() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(480, 640)),
            Box::new(DemosaicCcmBlock::new(0)),
            Box::new(DisplayBlock::new(640)),
        ];
        let (onnx, stats, issues, elapsed) =
            GraphComposer::compose_full_benchmark(&mut blocks, &[], 16, None).unwrap();
        assert!(!onnx.is_empty());
        assert_eq!(stats.block_count, 3);
        assert!(issues.is_empty());
        assert!(elapsed >= 0.0);
        println!("Full benchmark: {:.2} ms, {} bytes", elapsed, onnx.len());
    }

    // ── Custom opset tests ─────────────────────────────────────────────

    #[test]
    fn test_custom_opset_emits_domain() {
        #[derive(Debug)]
        struct CustomBlock {
            id: String,
            input_source: String,
            frame_tensor: String,
        }
        impl CustomBlock {
            fn new() -> Self {
                Self {
                    id: "custom_test".into(),
                    input_source: "prev/out".into(),
                    frame_tensor: "CustomBlock/out".into(),
                }
            }
        }
        impl IspBlock for CustomBlock {
            fn id(&self) -> &str {
                &self.id
            }
            fn tensor_ns(&self) -> String {
                "CustomBlock".to_string()
            }
            fn input_source(&self) -> Option<&str> {
                Some(&self.input_source)
            }
            fn set_input_source(&mut self, name: &str) {
                self.input_source = name.to_string();
            }
            fn prev(&self) -> Option<&Box<dyn IspBlock>> {
                None
            }
            fn set_prev(&mut self, _block: Box<dyn IspBlock>) {}
            fn next(&self) -> Option<&Box<dyn IspBlock>> {
                None
            }
            fn set_next(&mut self, _block: Box<dyn IspBlock>) {}
            fn frame_tensor(&self) -> Option<&str> {
                Some(&self.frame_tensor)
            }
            fn input_tensors(&self) -> Vec<String> {
                vec![self.input_source.clone()]
            }
            fn output_tensors(&self) -> Vec<String> {
                vec![self.frame_tensor.clone()]
            }
            fn graph_output_name(&self) -> Option<&str> {
                Some(&self.frame_tensor)
            }
            fn output_value_info(&self) -> Option<Vec<u8>> {
                Some(Proto::value_info(
                    &self.frame_tensor,
                    &[
                        Proto::tensor_dim_value(1),
                        Proto::tensor_dim_value(3),
                        Proto::tensor_dim_param("H"),
                        Proto::tensor_dim_param("W"),
                    ],
                    1,
                ))
            }
            fn custom_op_types(&self) -> Option<&[&str]> {
                Some(&["isp::CustomOp", "isp::Mul"])
            }
            fn custom_opsets(&self) -> Vec<(String, i64)> {
                vec![("isp".to_string(), 1)]
            }
            fn nodes(&self) -> Vec<Vec<u8>> {
                vec![
                    Proto::node("Mul", &[&self.input_source, "const"], &["mid"], &[]),
                    Proto::node("Add", &["mid", "bias"], &[&self.frame_tensor], &[]),
                ]
            }
        }

        let raw = RawInputBlock::new();
        let mut custom = CustomBlock::new();
        custom.set_input_source(raw.frame_tensor().unwrap_or(""));
        let pipeline: Vec<&dyn IspBlock> = vec![&raw, &custom];
        let model = GraphComposer::compose_from_vec(&pipeline, &[], 16).expect("compose");
        assert!(!model.is_empty());

        let model_str = String::from_utf8_lossy(&model);
        assert!(
            model_str.contains("isp"),
            "model should contain custom opset domain 'isp': {}",
            model_str
        );
    }

    #[test]
    fn test_custom_opset_lowering_primitive_mode() {
        // A block in Primitive mode that declares custom op types and emits
        // custom nodes. The lowering pass should rewrite them to primitives.
        #[derive(Debug)]
        struct LoweringBlock {
            id: String,
            input_source: String,
            frame_tensor: String,
        }
        impl LoweringBlock {
            fn new() -> Self {
                Self {
                    id: "lowering_test".into(),
                    input_source: "prev/out".into(),
                    frame_tensor: "LoweringBlock/out".into(),
                }
            }
        }
        impl IspBlock for LoweringBlock {
            fn id(&self) -> &str {
                &self.id
            }
            fn tensor_ns(&self) -> String {
                "LoweringBlock".to_string()
            }
            fn input_source(&self) -> Option<&str> {
                Some(&self.input_source)
            }
            fn set_input_source(&mut self, name: &str) {
                self.input_source = name.to_string();
            }
            fn prev(&self) -> Option<&Box<dyn IspBlock>> {
                None
            }
            fn set_prev(&mut self, _block: Box<dyn IspBlock>) {}
            fn next(&self) -> Option<&Box<dyn IspBlock>> {
                None
            }
            fn set_next(&mut self, _block: Box<dyn IspBlock>) {}
            fn frame_tensor(&self) -> Option<&str> {
                Some(&self.frame_tensor)
            }
            fn input_tensors(&self) -> Vec<String> {
                vec![self.input_source.clone()]
            }
            fn output_tensors(&self) -> Vec<String> {
                vec![self.frame_tensor.clone()]
            }
            fn graph_output_name(&self) -> Option<&str> {
                Some(&self.frame_tensor)
            }
            fn output_value_info(&self) -> Option<Vec<u8>> {
                Some(Proto::value_info(
                    &self.frame_tensor,
                    &[
                        Proto::tensor_dim_value(1),
                        Proto::tensor_dim_value(3),
                        Proto::tensor_dim_param("H"),
                        Proto::tensor_dim_param("W"),
                    ],
                    1,
                ))
            }
            fn custom_op_types(&self) -> Option<&[&str]> {
                Some(&["isp::Mul", "isp::Add"])
            }
            fn custom_opsets(&self) -> Vec<(String, i64)> {
                vec![("isp".to_string(), 1)]
            }
            fn opset_mode(&self) -> BlockOpsetMode {
                BlockOpsetMode::Primitive
            }
            fn nodes(&self) -> Vec<Vec<u8>> {
                vec![
                    Proto::node("isp::Mul", &[&self.input_source, "const"], &["mid"], &[]),
                    Proto::node("isp::Add", &["mid", "bias"], &[&self.frame_tensor], &[]),
                ]
            }
        }

        let raw = RawInputBlock::new();
        let mut lowering = LoweringBlock::new();
        lowering.set_input_source(raw.frame_tensor().unwrap_or(""));
        let pipeline: Vec<&dyn IspBlock> = vec![&raw, &lowering];
        let model = GraphComposer::compose_from_vec(&pipeline, &[], 16).expect("compose");
        assert!(!model.is_empty());

        let model_str = String::from_utf8_lossy(&model);
        // The custom opset domain should still be emitted
        assert!(
            model_str.contains("isp"),
            "model should contain custom opset domain"
        );
        // But the node op types should be lowered to primitives
        assert!(
            model_str.contains("\"Mul\"") || model_str.contains("Mul"),
            "lowered model should contain primitive Mul, got: {}",
            model_str
        );
        assert!(
            model_str.contains("\"Add\"") || model_str.contains("Add"),
            "lowered model should contain primitive Add, got: {}",
            model_str
        );
        // The custom-prefixed versions should NOT appear in nodes
        assert!(
            !model_str.contains("isp::Mul"),
            "lowered model should not contain custom isp::Mul: {}",
            model_str
        );
        assert!(
            !model_str.contains("isp::Add"),
            "lowered model should not contain custom isp::Add: {}",
            model_str
        );
    }

    #[test]
    fn test_custom_opset_backward_compat() {
        let raw = RawInputBlock::new();
        let mut norm = NormalizeBlock::new();
        norm.set_input_source(raw.frame_tensor().unwrap_or(""));
        let pipeline: Vec<&dyn IspBlock> = vec![&raw, &norm];
        let model = GraphComposer::compose_from_vec(&pipeline, &[], 16).expect("compose");
        assert!(!model.is_empty());

        let model_str = String::from_utf8_lossy(&model);
        let has_isp = model_str.contains("\nisp\n") || model_str.contains("\"isp\"");
        assert!(
            !has_isp,
            "standard pipeline should not emit custom opset domain: {}",
            model_str
        );
    }
}
