//! Block extension types: the `IspBlock` trait and its opset mode.
//! Split out of `types/mod.rs`; re-exported from the parent module.

use super::*;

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

    /// Row pitch in pixels of this block's packed display output, or `None`
    /// for the tight default (the output width).
    ///
    /// Only [`DisplayBlock`](crate::blocks::DisplayBlock) reports one. It is
    /// an address-span property, not geometry: the visible extent stays the
    /// output width, and only a consumer writing a padded (gralloc) display
    /// allocation uses it. A consumer that already has the allocation's pitch
    /// (the AHB binding's `row_stride`) treats that as authoritative.
    fn display_output_stride(&self) -> Option<u32> {
        None
    }

    /// The packed display word's byte pattern this block bakes into its
    /// output, or `None` for blocks that do not produce packed display words.
    ///
    /// Only [`DisplayBlock`](crate::blocks::DisplayBlock) reports one. A
    /// consumer that replaces the display block (Burn's runtime graph) must
    /// carry the pattern over, or the replacement silently reverts to the
    /// default `Bgra` pack.
    fn display_pattern(&self) -> Option<crate::blocks::DisplayPattern> {
        None
    }

    /// Constructor values a fused single-pass engine needs from this block.
    ///
    /// A block's behaviour normally lives in its `nodes()` ONNX fragment,
    /// which a fused engine cannot execute node by node. The few blocks whose
    /// math depends on constructor values rather than tensor inputs report
    /// them here so the engine can reproduce the stage without downcasting.
    /// Default: neutral (the block owns no tuning).
    fn stage_tuning(&self) -> StageTuning {
        StageTuning::default()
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

    /// True when this head declares its graph input as verbatim packed INT32
    /// words `[1,1,H,W/2]` (each int32 = two adjacent RAW16 pixels), as
    /// opposed to the host-split `[1,2,H,W/2]` even/odd lanes. Engines use
    /// this to select the verbatim frame_tensor arm (one identical-bytes
    /// memcpy) instead of the per-pair lane split.
    fn input_is_verbatim_packed(&self) -> bool {
        false
    }
}

/// Constructor values a fused single-pass engine needs from a block.
///
/// Every field is `None` by default; a block fills only the ones it owns, so
/// adding a block's tuning never touches the other blocks or the trait's
/// implementors. The values mirror the fields of the block that reports them
/// (see [`IspBlock::stage_tuning`]).
#[derive(Debug, Clone, Copy, Default, PartialEq)]
pub struct StageTuning {
    /// `BilateralBlock`: `(sigma_range, kernel_size)`.
    pub bilateral: Option<(f32, u32)>,
    /// `AutoContrastBlock`: `(contrast, shadow_lift, highlight_compress)`.
    pub auto_contrast: Option<(f32, f32, f32)>,
    /// `ColorSpaceBlock`: the conversion mode the block carries. The mode
    /// lives on the block and `IspBlock` has no downcast, so this is the
    /// channel a fused engine reads it through.
    pub colorspace: Option<crate::blocks::ColorSpace>,
    /// `BayerProcBlock`: the processing mode the block carries. Like the
    /// colorspace mode it lives on the block and `IspBlock` has no
    /// downcast; a fused engine reads the mode through this channel to
    /// decide whether the block's head/demosaic math has a direct form
    /// (the `Int16Direct` raw-forwarding mode does not).
    pub bayer_proc: Option<crate::blocks::BayerMode>,
    /// `ChromaticAberrationBlock`: the constructor corner strength its
    /// radial grids are generated from (`with_radial_correction`); `None`
    /// when the block was built without correction grids — its `GridSample`
    /// nodes then reference grid inputs the block never declares.
    pub ca_strength: Option<f32>,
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
