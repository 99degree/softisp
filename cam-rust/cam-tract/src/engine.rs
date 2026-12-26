//! The tract-backed ISP engine: the composed ONNX graph run on the CPU.
//!
//! `build()` composes the block chain into ONNX exactly like the other graph
//! engines do, then loads and optimizes it with tract instead of handing it to
//! a native runtime. `process()` feeds the frame (and the chain's parameter
//! tensors) through the optimized plan and decodes the display output.
//!
//! The engine lives in its own shared object (`libcam_tract.so`): tract is
//! pure Rust, so the library has none of the C++ runtime concerns the MNN and
//! Burn engines have.

use std::collections::HashMap;
use std::io::Cursor;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::{Arc, Mutex};
use std::time::Instant;

use cam_isp::contracts::{
    BlockOpsetMode, ChainRequest, IspBlock, IspController, IspEngine, IspError, IspFrame,
    IspResult, PipelineMode, ProcessParams,
};
use cam_types::frame_bytes::FrameBytes;
use cam_types::isp_io::{IoBacking, IspIo, IspIoBuffer};
use cam_types::FrameFormat;
use tract_core::internal::SimplePlan;
use tract_onnx::prelude::*;

/// Selection priority: above MNN (99) and the direct Vulkan engine (98/97),
/// just below Burn (120), so `auto` prefers the Rust engines over the native
/// ones. `SOFTISP_ENGINE=tract` selects it explicitly regardless.
pub const TRACT_PRIORITY: i32 = 110;

/// The optimized, runnable tract plan.
///
/// Since tract 0.23 a runnable plan is handed out as an `Arc` and `run` takes
/// `&Arc<Self>`, so the engine keeps the shared handle.
type Plan = Arc<SimplePlan<TypedFact, Box<dyn TypedOp>>>;

/// Where the plan's ops run.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Backend {
    /// Every op on the CPU.
    Cpu,
    /// Ops tract-wgpu covers run on the wgpu device (Vulkan on Android); the
    /// rest stay on the CPU inside the same plan.
    Wgpu,
}

/// How the host fills the frame input tensor.
#[derive(Debug, Clone, Copy)]
enum FrameLayout {
    /// `[1, 1, H, W]` - one sample per pixel.
    Planar,
    /// `[1, 2, H, W/2]` - packed u16 pairs split into even/odd lanes.
    Packed,
    /// `[1, 1, H, W/2]` - packed INT32 words verbatim (each int32 = two
    /// adjacent RAW16 pixels, low 16 bits = even pixel, high 16 bits = odd
    /// pixel). The GPU splits each word into two int32 lanes; the host does
    /// one identical-bytes memcpy, no per-sample loop, no lane split.
    Verbatim,
}

impl FrameLayout {
    /// The layout the head block declares (see `blocks/raw_input.rs`).
    fn of(head: &dyn IspBlock) -> Self {
        // The packed32 gpu_split head declares the graph input as verbatim
        // INT32 words [1,1,H,W/2]; the host copies identical bytes into an
        // owned I32 tensor. Detect via the block trait (id() alone can't
        // distinguish it from the host-split isp_unpack32_blc head, which
        // keeps the Packed [1,2,H,W/2] form).
        if head.input_is_verbatim_packed() {
            return Self::Verbatim;
        }
        match head.id() {
            "raw_input_packed" => Self::Packed,
            // The fused head declares a `[1, 1, H, W/2]` INT32 boundary, but
            // `build` forces `BlockOpsetMode::Primitive` on every block before
            // this runs, and the Primitive form re-declares the boundary as the
            // same `[1, 2, H, W/2]` even/odd-lane tensor `raw_input_packed`
            // uses: its primitive chain is Cast→Div→Conv→Sub with a 2x1 `cfa_w`
            // `[4, 2, 2, 1]` kernel (normalize_blc_unpack32_cfa.rs,
            // `emit_primitive_nodes`), which only combines rows, so column
            // parity must already be split into the two channels
            // (`input_value_info` declares channels = 2 in Primitive mode).
            // The `(Packed, I32)` arm of `frame_tensor` builds exactly that
            // tensor.
            "isp_unpack32_blc" => Self::Packed,
            _ => Self::Planar,
        }
    }
}

/// A parameter tensor the plan reads: its type, shape and current bytes.
struct Param {
    datum: DatumType,
    dims: Vec<usize>,
    /// Static bytes fed every frame: the block default, or — for a gain map
    /// that is dead in the in-graph LSC form — the one-time identity map
    /// built at plan time. Empty for the controller-bound cases below.
    bytes: Vec<u8>,
    /// The tensor is the in-graph LSC strength scalar, bound per frame from
    /// the controller (MNN/Burn threshold semantics); the block's
    /// build-time default is ignored.
    strength: bool,
    /// The tensor is a lens-shading / vignetting gain map the controller
    /// tunes, so its value is rebuilt per frame instead of baked as default.
    /// Only the legacy runtime-input form takes this path: in the in-graph
    /// form the graph computes the map from the strength scalar and the
    /// declared gain map is dead (fed the static `bytes` instead).
    gain_map: bool,
    /// Last gain map built, keyed by the strength it encodes. Legacy form
    /// only; the in-graph form never rebuilds a host map.
    gain_cache: Option<(f32, Vec<u8>)>,
}

impl Param {
    /// Gain-map bytes for this frame, cached by strength. Legacy
    /// runtime-input form only; the in-graph form binds the strength scalar
    /// and never builds a host map.
    ///
    /// Below the threshold MNN and Burn use, the map is the identity (all
    /// ones) exactly; above it, it is the same radial lens model they build.
    fn gain_map_bytes(&mut self, strength: f32) -> IspResult<&[u8]> {
        let strength = threshold_lsc_strength(strength);
        let cached = matches!(&self.gain_cache, Some((cached, _)) if *cached == strength);
        if !cached {
            self.gain_cache = Some((strength, build_gain_map(&self.dims, strength)?));
        }
        Ok(&self.gain_cache.as_ref().expect("cached above").1)
    }
}

/// Whether a plan input is a lens-shading / vignetting gain map.
///
/// Both `VignettingBlock` instances name theirs `.../gain_map`: one radial
/// f32 map, `[1, channels, h, w]`, multiplied plane by plane. A neutral
/// default at pipeline resolution would be megabytes baked for a value the
/// controller tunes. The legacy runtime-input form reads the map, so the
/// engine binds it per frame; the in-graph form's copy of the declaration is
/// dead and gets a one-time static identity (see `build`).
fn is_gain_map(name: &str, datum: DatumType, dims: &[usize]) -> bool {
    name.ends_with("/gain_map")
        && datum == DatumType::F32
        && dims.len() == 4
        && dims[0] == 1
        && dims.iter().all(|&d| d > 0)
}

/// Whether a plan input is the in-graph LSC strength scalar.
///
/// `VignettingBlock`'s Primitive (in-graph) form computes the gain map from
/// a `{ns}/strength` f32 `[1]` input, which the engine binds per frame from
/// the controller instead of the block's build-time default. The name check
/// is an allow-list of the vignetting namespaces (`vignetting`,
/// `vignetting_*`): `SharpenBlock` and `LdciBlock` also declare a
/// `/strength` scalar and take their own controller values (Burn binds them
/// from `isp_sharpen` / `ldci_strength`), so a bare `/strength` suffix would
/// misbind them.
fn is_strength(name: &str, datum: DatumType, dims: &[usize]) -> bool {
    let vignetting_strength = match name.split_once('/') {
        Some((ns, "strength")) => ns == "vignetting" || ns.starts_with("vignetting_"),
        _ => false,
    };
    vignetting_strength
        && datum == DatumType::F32
        && !dims.is_empty()
        && dims.iter().product::<usize>() == 1
}

/// The LSC strength a graph input receives. The 0.001 "no correction"
/// threshold is the MNN/Burn one: at or below it the value is exactly 0.0 —
/// the bit-exact identity gain. The [0, 1] clamp is tract-side defence in
/// depth (the controller clamps upstream; MNN/Burn bind the raw value).
fn threshold_lsc_strength(strength: f32) -> f32 {
    if strength <= 0.001 {
        0.0
    } else {
        strength.clamp(0.0, 1.0)
    }
}

/// Serialize the `[1, channels, h, w]` gain map a `VignettingBlock` input
/// expects, as little-endian f32.
fn build_gain_map(dims: &[usize], strength: f32) -> IspResult<Vec<u8>> {
    if dims.len() != 4 || dims[0] != 1 || dims.contains(&0) {
        return Err(IspError::Onnx(format!(
            "tract: gain map shape {dims:?} is not a non-empty [1, channels, h, w]"
        )));
    }
    let (channels, height, width) = (dims[1], dims[2], dims[3]);
    let values = if strength == 0.0 {
        vec![1.0f32; channels * height * width]
    } else {
        cam_isp::blocks::VignettingBlock::gain_map_channels(
            height as u32,
            width as u32,
            strength,
            2.0,
            channels as u32,
        )
    };
    Ok(values.iter().flat_map(|v| v.to_le_bytes()).collect())
}

/// A parameter tensor as the chain declares it, with its default bytes.
#[derive(Clone)]
struct ParamSpec {
    name: String,
    datum: DatumType,
    dims: Vec<usize>,
    bytes: Vec<u8>,
}

/// One tensor the plan reads at run time.
struct Input {
    name: String,
    /// `None` for the frame buffer itself.
    param: Option<Param>,
}

/// One stats tensor the plan exposes, and its output index.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum StatsKind {
    ChannelMeans,
    Zone,
    Tone,
    Histogram,
}

/// One frame of decoded 3A statistics, owned so it can be kept across the
/// frame boundary for the pipelined (deferred) controller feed. The values
/// are small (16-192 B) so cloning them between frames is free.
#[derive(Debug, Clone, Default)]
struct StatsSnapshot {
    zone_dims: Option<(usize, usize)>,
    channel_means: Option<[f32; 3]>,
    tone_stats: Option<[f32; 3]>,
    histogram: Option<Vec<f32>>,
    zone_stats: Option<Vec<f32>>,
}

/// Everything `process()` needs, set up by `build()`.
struct Runtime {
    plan: Plan,
    inputs: Vec<Input>,
    layout: FrameLayout,
    frame_datum: DatumType,
    /// Index of the display tensor in the plan's outputs.
    output: usize,
    /// The stats tensors the plan exposes, by kind.
    stats: Vec<(StatsKind, usize)>,
    /// Whether the plan runs on the wgpu device or the CPU.
    // Diagnostic state: the backend-selection tests read it; production
    // logs the local value at plan time.
    #[allow(dead_code)]
    backend: Backend,
}

/// ISP engine that executes the composed ONNX graph with tract.
pub struct TractEngine {
    controller: Mutex<IspController>,
    /// The 3A controller shared with another engine instance, when the app
    /// runs two engines ping-pong on one controller.
    shared: Option<Arc<Mutex<IspController>>>,
    runtime: Mutex<Option<Runtime>>,
    normalizes_at_input: bool,
    /// Whether this instance feeds the controller from its stats outputs.
    /// The second engine of a ping-pong pair runs with this off.
    stats_enabled: bool,
    /// The previous frame's decoded stats, fed to the controller on the next
    /// `process()` so the blocking stats readback never sits on this frame's
    /// critical path (see the `TODO(readback):` marker in `process`).
    previous_stats: Mutex<Option<StatsSnapshot>>,
    /// Frames already inspected by the display-speckle probe (see
    /// [`display_channel_stats`]). The probe scans the first frames' display
    /// bytes once each, so the hot path pays for at most that many scans.
    speckle_probe: AtomicU32,
    /// Last-value dedup cache for parameter tensors: input name → (last bytes,
    /// last tensor). When a parameter's bytes are unchanged from the previous
    /// frame, the cached tensor is cloned instead of rebuilding from bytes via
    /// `tensor_from_bytes`. Mirrors the MNN `set_extra_inputs` dedup pattern
    /// (`docs/isp/20261126-upload-dedup-critical-path.md`); always on because
    /// tract's overrides are pure functions of controller state + params.
    param_tensor_cache: Mutex<HashMap<String, (Vec<u8>, TValue)>>,
    /// Decode contract derived from the assembled chain at `build()`.
    mode: PipelineMode,
}

impl Default for TractEngine {
    fn default() -> Self {
        Self::new()
    }
}

impl TractEngine {
    pub fn new() -> Self {
        Self {
            controller: Mutex::new(IspController::new()),
            shared: None,
            runtime: Mutex::new(None),
            normalizes_at_input: true,
            stats_enabled: true,
            previous_stats: Mutex::new(None),
            speckle_probe: AtomicU32::new(0),
            param_tensor_cache: Mutex::new(HashMap::new()),
            mode: PipelineMode::Full,
        }
    }

    /// Shared compose path: retarget the chain to Primitive opset, compose
    /// ONNX, bind parameter inputs, build and optimize the plan. Used by both
    /// `build` (core-supplied chain) and `build_from` (engine-built chain).
    fn build_from_blocks(
        &mut self,
        mut all: Vec<Box<dyn IspBlock>>,
        opset_version: i64,
    ) -> IspResult<()> {
        // Profiles may request MNN's fused `isp.*` ops, but tract executes
        // standard ONNX only - an unknown op parses as an `UnimplementedOp`
        // that cannot be made typed. Retarget the chain to the primitive form
        // of the same stages, exactly as the Burn engine does.
        for block in &mut all {
            block.set_opset_mode(BlockOpsetMode::Primitive);
        }

        let head = all[0].as_ref();
        let frame_name = head.graph_input_name().map(str::to_string);
        let frame_datum = datum_from_onnx(head.input_elem_type() as i64)?;
        let layout = FrameLayout::of(head);

        // Shared startup: assemble chain, derive mode, compose ONNX.
        let head = all.remove(0);
        let aux = all;
        let cam_isp::onnx_startup::OnnxStartup {
            blocks,
            mode,
            onnx: model_bytes,
        } = cam_isp::onnx_startup::build_onnx_startup(head, aux, opset_version)?;
        self.mode = mode;

        // Parameter tensors: the chain declares them, and each block queues the
        // default it used to bake as a Const initializer.
        let mut defaults: HashMap<String, Vec<u8>> = HashMap::new();
        let mut declared: Vec<(String, i64, Vec<i64>)> = Vec::new();
        for block in &blocks {
            declared.extend(block.extra_inputs());
            for (name, bytes) in block.extra_input_defaults() {
                defaults.insert(name, bytes);
            }
        }

        let display_name = blocks
            .iter()
            .find(|block| block.id() == "display")
            .and_then(|block| block.frame_tensor().map(str::to_string));

        let mut specs: Vec<ParamSpec> = Vec::new();
        for (name, elem, dims) in &declared {
            if specs.iter().any(|spec| spec.name == *name) {
                continue;
            }
            let Some(bytes) = defaults.get(name) else {
                continue;
            };
            specs.push(ParamSpec {
                name: name.clone(),
                datum: datum_from_onnx(*elem)?,
                dims: dims.iter().map(|&d| d.max(0) as usize).collect(),
                bytes: bytes.clone(),
            });
        }

        log::info!("tract: composed {} bytes of ONNX", model_bytes.len());
        // The composer emits fully symbolic N,C,H,W value infos for the
        // intermediate tensors. They are hints, but tract unifies them with the
        // concrete shapes its ops infer and refuses (Sym(N) vs Val(1)), so the
        // parser is told to ignore them.
        let parsed = tract_onnx::onnx()
            .with_ignore_value_info(true)
            .model_for_read(&mut Cursor::new(&model_bytes))
            .map_err(|e| IspError::Onnx(format!("tract parse: {e:?}")))?;
        let typed = match parsed.clone().into_typed() {
            Ok(model) => model,
            Err(error) => {
                // Some blocks keep geometry (Resize sizes) as run-time inputs,
                // so tract cannot infer their output shape. Retry, pinning the
                // smallest set of parameter inputs that lets shapes resolve.
                log::warn!(
                    "tract: type analysis failed ({error:?}); pinning parameter inputs until shapes resolve"
                );
                pin_until_typed(parsed, &specs)?
            }
        };
        let (model, backend) = apply_backend(typed);
        let plan: Plan = model
            .into_optimized()
            .and_then(|model| model.into_runnable())
            .map_err(|e| IspError::Onnx(format!("tract load: {e:?}")))?;

        // Declared inputs the engine binds as the in-graph LSC strength
        // scalar. Collected before the input loop because a gain map's
        // deadness depends on its own namespace having one of these, and the
        // plan's input order is not guaranteed to put a strength before its
        // gain map.
        let strength_inputs: Vec<String> = declared
            .iter()
            .filter(|(name, elem, dims)| {
                let Ok(datum) = datum_from_onnx(*elem) else {
                    return false;
                };
                let dims: Vec<usize> = dims.iter().map(|&d| d.max(0) as usize).collect();
                is_strength(name, datum, &dims)
            })
            .map(|(name, _, _)| name.clone())
            .collect();

        let mut inputs = Vec::new();
        for outlet in &plan.model().inputs {
            let name = plan.model().node(outlet.node).name.clone();
            if Some(name.as_str()) == frame_name.as_deref() {
                log::info!("tract: frame input '{name}' ({frame_datum:?}, {layout:?})");
                inputs.push(Input { name, param: None });
                continue;
            }
            let Some((_, elem, dims)) = declared.iter().find(|(n, _, _)| *n == name) else {
                return Err(IspError::Onnx(format!(
                    "tract: graph input '{name}' is not declared by any block"
                )));
            };
            let datum = datum_from_onnx(*elem)?;
            let dims: Vec<usize> = dims.iter().map(|&d| d.max(0) as usize).collect();
            // The strength check runs before the default lookup on purpose:
            // the in-graph form pins a build-time strength default (the
            // block's static fallback), and consuming it here would freeze
            // the controller's value at build time — the staleness this
            // binding exists to prevent.
            let param = if is_strength(&name, datum, &dims) {
                log::info!(
                    "tract: LSC strength input '{name}' ({datum:?} {dims:?}) bound from the controller"
                );
                Param {
                    datum,
                    dims,
                    bytes: Vec::new(),
                    strength: true,
                    gain_map: false,
                    gain_cache: None,
                }
            } else {
                match defaults.remove(&name) {
                    Some(bytes) => {
                        log::info!("tract: parameter input '{name}' ({datum:?} {dims:?})");
                        Param {
                            datum,
                            dims,
                            bytes,
                            strength: false,
                            gain_map: false,
                            gain_cache: None,
                        }
                    }
                    None if is_gain_map(&name, datum, &dims) => {
                        // In the in-graph form the graph computes the map
                        // from the namespace's `/strength` scalar, so this
                        // declaration is dead — no node reads it, yet tract
                        // still lists it as a plan input. Rebuilding it per
                        // frame would burn a host-side [1,C,H,W] build and
                        // binding for a value nothing consumes; the static
                        // identity (all ones) satisfies the input once, at
                        // build time. A legacy form (no strength sibling in
                        // the same namespace) keeps the per-frame
                        // controller-bound rebuild.
                        //
                        // Limitation: a Primitive block with a custom falloff
                        // declares the strength scalar but keeps the legacy
                        // `Mul` on `gain_map`; no profile builds one today
                        // (`with_falloff` is test-only), and such a chain
                        // would get the static identity here instead of the
                        // controller-bound map.
                        let ns = name
                            .strip_suffix("/gain_map")
                            .expect("is_gain_map guarantees the suffix");
                        let in_graph = strength_inputs
                            .iter()
                            .any(|strength| strength.strip_suffix("/strength") == Some(ns));
                        if in_graph {
                            let bytes = build_gain_map(&dims, 0.0)?;
                            log::info!(
                                "tract: gain-map input '{name}' is dead in the in-graph LSC form; feeding a static identity map"
                            );
                            Param {
                                datum,
                                dims,
                                bytes,
                                strength: false,
                                gain_map: false,
                                gain_cache: None,
                            }
                        } else {
                            log::info!(
                                "tract: parameter input '{name}' ({datum:?} {dims:?}) per-frame binding"
                            );
                            Param {
                                datum,
                                dims,
                                bytes: defaults.remove(&name).unwrap_or_default(),
                                strength: false,
                                gain_map: false,
                                gain_cache: None,
                            }
                        }
                    }
                    None => {
                        // Gain-map declarations without a `/strength` sibling
                        // are legacy (pre-in-graph-LSC) forms. They keep the
                        // per-frame controller-bound rebuild path.
                        log::info!(
                            "tract: parameter input '{name}' ({datum:?} {dims:?}) per-frame binding (legacy gain map)"
                        );
                        Param {
                            datum,
                            dims,
                            bytes: defaults.remove(&name).unwrap_or_default(),
                            strength: false,
                            gain_map: false,
                            gain_cache: None,
                        }
                    }
                }
            };
            inputs.push(Input {
                name,
                param: Some(param),
            });
        }

        // Stats output mapping: which labelled outputs the stats blocks
        // produce, so the controller can read them back via `stats()`.
        let labelled_output = |name: &str| -> Option<usize> {
            plan.model().outputs.iter().position(|outlet| {
                plan.model()
                    .outlet_labels
                    .get(outlet)
                    .is_some_and(|label| label == name)
            })
        };
        let output = if self.mode == PipelineMode::StatsOnly {
            // No display tensor by contract; do not fall back to output 0,
            // which would decode a stats tensor as pixels.
            0
        } else {
            display_name
                .as_ref()
                .and_then(|name| labelled_output(name))
                .unwrap_or(0)
        };
        let stats: Vec<(StatsKind, usize)> = [
            ("ChannelMeansBlock/frame", StatsKind::ChannelMeans),
            ("ZoneStatsBlock/frame", StatsKind::Zone),
            ("ToneStatsBlock/frame", StatsKind::Tone),
            ("CoarseHistogramBlock/frame", StatsKind::Histogram),
        ]
        .into_iter()
        .filter_map(|(name, kind)| labelled_output(name).map(|ix| (kind, ix)))
        .collect();
        let stats_empty = stats.is_empty();
        log::info!(
            "tract: plan ready on {backend:?} mode={:?} ({} inputs, {} outputs, display '{}' at {output}, {} stats)",
            self.mode,
            inputs.len(),
            plan.model().outputs.len(),
            display_name.as_deref().unwrap_or("?"),
            stats.len(),
        );
        let mut runtime = self
            .runtime
            .lock()
            .map_err(|_| IspError::Config("tract runtime mutex poisoned".into()))?;
        // A rebuild can change the input shapes/datasets; drop any parameter
        // tensors cached against the previous plan so dedup cannot push a
        // stale-shaped tensor into the new plan. Lock order matches
        // `prepare_inputs` (runtime guard held, then cache).
        self.param_tensor_cache
            .lock()
            .map(|mut cache| cache.clear())
            .map_err(|_| IspError::Config("tract param cache mutex poisoned".into()))?;
        *runtime = Some(Runtime {
            plan,
            inputs,
            layout,
            frame_datum,
            output,
            stats,
            backend,
        });
        // A chain without stats outputs cannot feed the controller: record
        // that so `stats_enabled()` reports it and the worker selects the
        // camera-SDK fallback instead of silently feeding nothing. This only
        // ever disables the feed, so `set_stats_enabled(false)` ahead of
        // `build()` is respected and a full chain keeps its stats.
        if self.stats_enabled && stats_empty {
            self.stats_enabled = false;
        }
        // A new plan invalidates any stats snapshot held for the next frame.
        *self
            .previous_stats
            .lock()
            .map_err(|_| IspError::Config("tract previous-stats mutex poisoned".into()))? = None;
        Ok(())
    }

    /// Per-frame parameter tensors, as raw little-endian bytes by tensor name.
    ///
    /// The block defaults are already in the graph inputs; these are the
    /// values that only the frame knows (sensor calibration, the controller's
    /// 3A state, tone settings).
    ///
    /// The fold math lives in `cam_engine_common::folding`, shared with the
    /// MNN and Burn engines (`docs/architecture/ENGINE_COMMON_ANALYSIS.md`
    /// §4 step 5); sink detection and the write plumbing stay here.
    /// `available` is the set of input names the plan actually declares, and
    /// the WB/CCM fold resolves per plan exactly as MNN's
    /// `cam-mnn/src/engine/tensors/mod.rs` and Burn's `apply_runtime_inputs` resolve
    /// it:
    ///
    /// - the plan has a WB-gains input → the gains bind there, fold nothing;
    /// - the plan has the fused demosaic+CCM sink (`DEMOSAICCCMBLOCK/W`) →
    ///   the gains (and the tone, when no separate tone stage is present)
    ///   fold into the fused 3×4 matrix;
    /// - the plan has the primitive demosaic sink (`DemosaicBlock/w`) but no
    ///   WB-gains input → the per-plane gains fold into the demosaic columns;
    /// - neither demosaic sink → the last-resort per-colour CCM column fold.
    ///
    /// `exposure_gain` is the controller's effective AE gain (floored by
    /// `tone_scalar_set`). `isp_params` is deliberately NOT consumed for tone
    /// sourcing here — the full 3A-precedence resolution is an explicit
    /// follow-up.
    fn overrides(
        &self,
        p: &ProcessParams,
        available: &[&str],
        exposure_gain: f32,
    ) -> HashMap<String, Vec<u8>> {
        use cam_engine_common::folding;
        use cam_types::tensor_names as names;

        fn put(
            values: &mut HashMap<String, Vec<u8>>,
            aliases: impl IntoIterator<Item = impl AsRef<str>>,
            bytes: &[u8],
        ) {
            for name in aliases {
                values.insert(name.as_ref().to_string(), bytes.to_vec());
            }
        }
        fn f32s(values: &[f32]) -> Vec<u8> {
            values.iter().flat_map(|v| v.to_le_bytes()).collect()
        }

        // Sink detection over the plan's declared input names. The alias
        // lists are the MNN writer's (a legacy spelling still detects);
        // Burn's `apply_runtime_inputs` uses the same checks on canonical
        // names only. `tone_stage_present` MUST gate the tone fold: on a
        // fused chain the `ToneBlock` is still there and reads its own
        // contrast/brightness further down, so folding tone into the
        // weights unconditionally would apply it twice.
        let wb_gains_present = names::BAYER_WB_GAINS_ALIASES
            .iter()
            .any(|a| available.contains(a));
        let fused_ccm_sink = names::DEMOSAIC_CCM_W_ALIASES
            .iter()
            .any(|a| available.contains(a));
        let primitive_demosaic_sink = available.contains(&"DemosaicBlock/w");
        let tone_stage_present = available.contains(&"ToneBlock/contrast");

        let mut values: HashMap<String, Vec<u8>> = HashMap::new();
        if self.normalizes_at_input {
            put(
                &mut values,
                names::ISP_WHITE_LEVEL_ALIASES,
                &f32s(&[p.sensor_max.max(1.0)]),
            );
        }
        if let Some(blc) = p.blc_values {
            // Drift fix (P2h step 5): the primitive graph divides the frame
            // by the white level before subtracting BLC, so the sensor-count
            // offsets must be normalized by the same white level — raw counts
            // subtracted from a [0,1] frame clamp the picture to black
            // (or, through a non-neutral CCM, to magenta). MNN keeps the raw
            // form for its fused RAW heads: a kept divergence, documented in
            // `folding::blc_normalized`, not silently unified.
            put(
                &mut values,
                names::BLC_VALS_ALIASES,
                &f32s(&folding::blc_normalized(&blc, p.sensor_max)),
            );
        }
        put(
            &mut values,
            names::BAYER_PATTERN_ALIASES,
            &p.bayer_pattern.to_le_bytes(),
        );

        // The controller's 3A state fills whatever the caller did not set.
        // It is updated from this engine's stats outputs (`feed_stats`), so
        // AWB, CCM and tone converge on the tract leg like on Burn/MNN. Tone
        // is taken from the controller only once tone stats were actually fed:
        // `avg_lum_mean` stays at 0 until `update_tone_stats` runs, while the
        // frame count moves on channel means alone (LITE emits no tone stats).
        let (ctrl_awb, ctrl_ccm, ctrl_tone, ctrl_tone_fed) = self
            .controller()
            .lock()
            .map(|c| {
                (
                    c.get_awb_gains(),
                    c.get_ccm(),
                    c.get_tone_params(),
                    c.frame_count > 0 && c.avg_lum_mean > 0.0,
                )
            })
            .unwrap_or((
                [1.0; 3],
                [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                Default::default(),
                false,
            ));

        // WB/CCM folding. The gains default to identity when the frame does
        // not carry them (MNN's `unwrap_or([1.0; 4])`), and both alias sets
        // are written unconditionally — `infer` only binds the names the plan
        // actually declares, so the extras are dropped harmlessly.
        let demo = folding::demo_table(p.bayer_pattern);
        let awb = p.awb_gains.unwrap_or(ctrl_awb);
        let wb_gains: [f32; 4] = p
            .bayer_gains
            .unwrap_or_else(|| cam_isp::bayer_planes::gains_by_plane(&awb, p.bayer_pattern));
        let ccm_base: [f32; 9] = p.ccm_matrix.unwrap_or(ctrl_ccm);
        put(&mut values, names::BAYER_WB_GAINS_ALIASES, &f32s(&wb_gains));
        if fused_ccm_sink {
            let (fused, bias) = folding::fused_demosaic_ccm(
                &ccm_base,
                &demo,
                &wb_gains,
                p.tone_params.contrast,
                p.tone_params.brightness,
                !wb_gains_present,
                tone_stage_present,
            );
            put(&mut values, names::DEMOSAIC_CCM_W_ALIASES, &f32s(&fused));
            put(&mut values, names::DEMOSAIC_CCM_B_ALIASES, &f32s(&bias));
        }
        if primitive_demosaic_sink && !wb_gains_present {
            // The WB gains have no block/input of their own: their per-plane
            // scale belongs in the demosaic conv's columns — exact even
            // though a colour's row can cover two same-colour CFA sites.
            // This is the live fix for 3A WB on primitive chains (the gains
            // input was folded away, so without the fold they never reach the
            // picture). When a fused sink coexists it takes the same fold
            // inside its own 3×4 matrix, so the plain demosaic stays the
            // pattern table.
            let demo_wb = folding::demosaic_wb_fold(&demo, &wb_gains, !fused_ccm_sink);
            put(&mut values, ["DemosaicBlock/w"], &f32s(&demo_wb));
            put(&mut values, ["DemosaicBlock/b"], &f32s(&[0.0f32; 3]));
        }
        if let Some(ccm) = p.ccm_matrix {
            // Last-resort fold: only when neither demosaic sink exists. Each
            // output colour's rows from the demosaic table touch same-colour
            // sites, so their weighted WB gain is the right per-colour scale
            // for the CCM column (`total > 0.0` guard inside keeps an empty
            // CFA row's column alone). Normally inert on Primitive chains.
            let ccm_mat = folding::ccm_wb_fold(
                &ccm,
                &demo,
                &wb_gains,
                !wb_gains_present && !fused_ccm_sink && !primitive_demosaic_sink,
            );
            put(
                &mut values,
                names::ccm_matrix_aliases("ccm"),
                &f32s(&ccm_mat),
            );
        }

        // Tone scalars: inv_gamma/contrast/brightness are identical across
        // the engines; the exposure alias (the floored AE gain reaching every
        // alias) and the (0.0, 1.0) clip pair follow Burn's semantics —
        // tract normalizes at the head, so the clip upper bound is always
        // 1.0. MNN keeps its own exposure split and `input_scale` clip rule
        // at its call site: kept divergences, documented in `folding.rs`.
        let tone = if ctrl_tone_fed {
            &ctrl_tone
        } else {
            &p.tone_params
        };
        let scalars =
            folding::tone_scalar_set(tone.gamma, tone.contrast, tone.brightness, exposure_gain);
        put(
            &mut values,
            names::TONE_INV_GAMMA_ALIASES,
            &f32s(&[scalars.inv_gamma]),
        );
        put(
            &mut values,
            names::TONE_CONTRAST_ALIASES,
            &f32s(&[scalars.contrast]),
        );
        put(
            &mut values,
            names::TONE_BRIGHTNESS_ALIASES,
            &f32s(&[scalars.brightness]),
        );
        put(
            &mut values,
            names::TONE_EXPOSURE_ALIASES,
            &f32s(&[scalars.exposure]),
        );
        put(
            &mut values,
            names::CLIP_ZERO_ALIASES,
            &f32s(&[scalars.clip_zero]),
        );
        put(
            &mut values,
            names::CLIP_ONE_ALIASES,
            &f32s(&[scalars.clip_one]),
        );

        // Saturation is a per-channel multiply; the shared clamp keeps a wild
        // controller estimate from inverting the colours.
        put(
            &mut values,
            ["saturation/scale"],
            &f32s(&folding::saturation_scale(tone.saturation)),
        );

        values
    }

    /// Build the per-frame input tensors (overrides + frame buffer) without
    /// running the plan. Split out of [`infer`] so the caller can time
    /// preparation separately from inference — the prepare window can be
    /// pipelined ahead of the capture buffer arriving.
    ///
    /// `lsc_strength` and `exposure_gain` are read from the controller before
    /// the runtime lock is taken (consistent controller → runtime lock order).
    /// Returns the tensor values ready for `runtime.plan.run()`.
    ///
    /// `input_io` is the optional unified zero-copy frame handle threaded
    /// into [`frame_tensor_io`]; `None` is the legacy `p.buf` path.
    fn prepare_inputs(
        &self,
        p: &ProcessParams,
        input_io: Option<&IspIoBuffer>,
        runtime: &mut Runtime,
        lsc_strength: f32,
        exposure_gain: f32,
    ) -> IspResult<TVec<TValue>> {
        // The plan's declared input names drive the sink detection inside
        // `overrides` (which demosaic/CCM/tone tensors this chain actually
        // has), so the WB/CCM fold resolves per plan exactly as the MNN and
        // Burn engines resolve it.
        let available: Vec<&str> = runtime
            .inputs
            .iter()
            .map(|input| input.name.as_str())
            .collect();
        let overrides = self.overrides(p, &available, exposure_gain);
        let mut values: TVec<TValue> = TVec::new();
        let mut cache = self
            .param_tensor_cache
            .lock()
            .map_err(|_| IspError::Config("tract param cache mutex poisoned".into()))?;
        for input in &mut runtime.inputs {
            let tensor = match &mut input.param {
                None => frame_tensor_io(runtime.layout, runtime.frame_datum, p, input_io)?,
                Some(param) => {
                    let datum = param.datum;
                    let dims = param.dims.clone();
                    if param.strength {
                        // The in-graph LSC form: bind the controller's
                        // strength with the MNN/Burn threshold so strength 0
                        // stays a bit-exact identity gain.
                        let bytes = threshold_lsc_strength(lsc_strength).to_le_bytes();
                        tensor_from_bytes(datum, &dims, &bytes)?
                    } else if param.gain_map {
                        tensor_from_bytes(datum, &dims, param.gain_map_bytes(lsc_strength)?)?
                    } else {
                        let bytes = overrides
                            .get(&input.name)
                            .map(|v| v.as_slice())
                            .unwrap_or(&param.bytes);
                        // Last-value dedup: skip the per-chunk from_le_bytes +
                        // collect + from_shape when the bytes are unchanged.
                        if let Some((cached_bytes, cached_tensor)) = cache.get(&input.name) {
                            if cached_bytes == bytes {
                                values.push(cached_tensor.clone());
                                continue;
                            }
                        }
                        let tensor = tensor_from_bytes(datum, &dims, bytes)?;
                        cache.insert(input.name.clone(), (bytes.to_vec(), tensor.clone().into()));
                        tensor
                    }
                }
            };
            values.push(tensor.into());
        }
        drop(cache);
        Ok(values)
    }

    /// Run the plan with pre-built input tensors. This is the inference
    /// phase proper — `plan.run()` only, no input construction or output
    /// decode. Call [`prepare_inputs`] first to build the tensors.
    fn run_plan(&self, runtime: &Runtime, values: TVec<TValue>) -> IspResult<TVec<TValue>> {
        runtime
            .plan
            .run(values)
            .map_err(|e| IspError::Onnx(format!("tract run: {e:?}")))
    }

    /// Feed one frame through the plan in one call: prepare the inputs and
    /// run the plan, returning every output plus the display index. Test
    /// convenience — production `process()` calls [`prepare_inputs`] +
    /// [`run_plan`] directly so it can time each phase.
    #[cfg(test)]
    fn infer(&self, p: &ProcessParams) -> IspResult<(TVec<TValue>, usize)> {
        // Read the controller before taking the runtime lock: the LSC
        // strength (and the legacy gain maps derived from it) and the
        // effective exposure gain are the only values sourced from it, and
        // keeping the two locks apart leaves no lock-order question for
        // process().
        let (lsc_strength, exposure_gain) = self
            .controller()
            .lock()
            .map(|c| (c.get_lsc_strength(), c.get_effective_exposure_gain()))
            .unwrap_or((0.0, 1.0));

        let mut guard = self
            .runtime
            .lock()
            .map_err(|_| IspError::Config("tract runtime mutex poisoned".into()))?;
        let Some(runtime) = guard.as_mut() else {
            return Err(IspError::Config("tract engine not built".into()));
        };
        let values = self.prepare_inputs(p, None, runtime, lsc_strength, exposure_gain)?;
        let outputs = self.run_plan(runtime, values)?;
        Ok((outputs, runtime.output))
    }

    /// Decode the plan's stats outputs into an owned [`StatsSnapshot`].
    ///
    /// No controller lock is taken here; the only blocking work is the
    /// tensor views, which trigger the lazy device→host readback of the
    /// small (16-192 B) stats tensors. Returns `None` when the plan exposes
    /// no stats outputs.
    fn decode_stats_snapshot(
        outputs: &[TValue],
        stats: &[(StatsKind, usize)],
        bayer_pattern: i32,
    ) -> Option<StatsSnapshot> {
        if stats.is_empty() {
            return None;
        }

        let mut channel_means = None;
        let mut zone_dims = None;
        let mut zone_stats: Option<Vec<f32>> = None;
        let mut tone_stats = None;
        let mut histogram: Option<Vec<f32>> = None;
        for (kind, ix) in stats {
            let Some(value) = outputs.get(*ix) else {
                continue;
            };
            let tensor: &Tensor = value;
            let Ok(values) = tensor.view().as_slice::<f32>() else {
                continue;
            };
            match kind {
                StatsKind::ChannelMeans => match values {
                    [r, gr, gb, b, ..] => {
                        channel_means = Some(cam_isp::bayer_planes::planes_to_rgb(
                            &[*r, *gr, *gb, *b],
                            bayer_pattern,
                        ));
                    }
                    [r, g, b] => channel_means = Some([*r, *g, *b]),
                    _ => {}
                },
                StatsKind::Zone => {
                    let shape = tensor.shape();
                    if shape.len() != 4 || !(3..=4).contains(&shape[1]) {
                        continue;
                    }
                    let (channels, rows, cols) = (shape[1], shape[2], shape[3]);
                    let zones = rows * cols;
                    if values.len() < channels * zones {
                        continue;
                    }
                    let mut rgb = Vec::with_capacity(zones * 3);
                    for zone in 0..zones {
                        if channels == 4 {
                            let planes = [
                                values[zone],
                                values[zone + zones],
                                values[zone + 2 * zones],
                                values[zone + 3 * zones],
                            ];
                            rgb.extend_from_slice(&cam_isp::bayer_planes::planes_to_rgb(
                                &planes,
                                bayer_pattern,
                            ));
                        } else {
                            rgb.push(values[zone]);
                            rgb.push(values[zone + zones]);
                            rgb.push(values[zone + 2 * zones]);
                        }
                    }
                    zone_dims = Some((rows, cols));
                    zone_stats = Some(rgb);
                }
                StatsKind::Tone => {
                    if values.len() >= 3 {
                        tone_stats = Some([values[0], values[1], values[2]]);
                    }
                }
                StatsKind::Histogram => {
                    let mut bins = values.to_vec();
                    cam_types::stats::normalize_histogram_counts(&mut bins);
                    histogram = Some(bins);
                }
            }
        }

        Some(StatsSnapshot {
            zone_dims,
            channel_means,
            tone_stats,
            histogram,
            zone_stats,
        })
    }

    /// Feed an already-decoded stats snapshot to the shared 3A controller.
    ///
    /// Fields that are `None` leave that part of the controller untouched,
    /// mirroring [`StatsFeed`] semantics.
    fn feed_stats_from_snapshot(&self, snapshot: &StatsSnapshot) {
        use cam_isp::control::stats_feed::StatsFeed;

        let feed = StatsFeed {
            zone_dims: snapshot.zone_dims,
            channel_means: snapshot.channel_means,
            tone_stats: snapshot.tone_stats,
            histogram: snapshot.histogram.as_deref(),
            zone_stats: snapshot.zone_stats.as_deref(),
        };
        if let Ok(mut controller) = self.controller().lock() {
            controller.feed_stats(&feed);
        }
    }
}

impl IspEngine for TractEngine {
    fn backend_name(&self) -> &'static str {
        "tract"
    }

    fn priority(&self) -> i32 {
        TRACT_PRIORITY
    }

    fn is_loaded(&self) -> bool {
        self.runtime.lock().map(|r| r.is_some()).unwrap_or(false)
    }

    fn as_any(&self) -> &dyn std::any::Any {
        self
    }

    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }

    fn controller(&self) -> &Mutex<IspController> {
        self.shared.as_deref().unwrap_or(&self.controller)
    }

    fn share_controller(&mut self, controller: &Arc<Mutex<IspController>>) {
        self.shared = Some(controller.clone());
    }

    fn set_normalizes_at_input(&mut self, normalize: bool) {
        self.normalizes_at_input = normalize;
    }

    fn set_stats_enabled(&mut self, enabled: bool) {
        self.stats_enabled = enabled;
    }

    fn stats_enabled(&self) -> bool {
        self.stats_enabled
    }

    fn pipeline_mode(&self) -> PipelineMode {
        self.mode
    }

    fn build(
        &mut self,
        pipeline_head: Box<dyn IspBlock>,
        aux_blocks: Vec<Box<dyn IspBlock>>,
        _warp_block: Option<Box<dyn IspBlock>>,
        opset_version: i64,
    ) -> IspResult<()> {
        let mut all: Vec<Box<dyn IspBlock>> = Vec::with_capacity(aux_blocks.len() + 1);
        all.push(pipeline_head);
        all.extend(aux_blocks);
        self.build_from_blocks(all, opset_version)
    }

    /// C5 S3: build from a plain-data `ChainRequest`. Constructs the chain
    /// from `req.profile` (mirroring anw's preview.rs logic), then runs the
    /// existing Primitive retarget + ONNX compose path unchanged — byte-identical
    /// output because retarget is a per-block `set_opset_mode` call.
    fn build_from(&mut self, req: crate::engine::ChainRequest) -> IspResult<()> {
        let all: Vec<Box<dyn IspBlock>> = if req.profile.label == "STATS" {
            req.profile
                .build_stats_only_blocks(req.width, req.height, req.bayer_pattern)
        } else {
            let mut blocks = req
                .profile
                .build_blocks(req.width, req.height, req.bayer_pattern);
            blocks.extend(
                req.profile
                    .build_aux_blocks(req.height as i64, req.width as i64),
            );
            blocks
        };
        self.build_from_blocks(all, req.opset_version)
    }

    fn process(&self, p: &ProcessParams) -> IspResult<IspFrame> {
        self.process_frame(p, None)
    }

    /// Unified zero-copy I/O entry (design
    /// `docs/isp/20261220-unified-zero-copy-api-design.md` §5): consumes
    /// `io.input` via [`frame_tensor_io`]. The handle is uniformly fd-based
    /// (the flat `IspIoBuffer`: a dma-buf fd or a memfd), and the dma-buf fd
    /// is the canonical zero-copy handle (libcamera/V4L2/Android-AHB/
    /// GStreamer all pass an fd; mmap is CPU-only), so the canonical
    /// zero-copy path is a dma-buf `fd` + `IoBacking::Device`: the fd crosses
    /// the anw→engine .so boundary as a plain `i32` — no anw/libsoftisp
    /// reference on the tract side — and tract imports it through ITS OWN
    /// Vulkan device, the B2b goal stubbed in [`frame_tensor_io`] until the
    /// device gate clears. `IoBacking::Host` (a memfd, memfd-ified at the
    /// boundary) is the byte-identical host fallback (the same tensor arms
    /// as the legacy `p.buf` path).
    ///
    /// An empty `io` is the legacy [`IspEngine::process`] path,
    /// byte-identical by construction. `io.output` is not consumed yet:
    /// `Some` is rejected with a clear error rather than silently ignored —
    /// this rework is the INPUT consumer (the B2b prereq); the OUTPUT seam
    /// stays on the host-decode path until the gralloc gate clears (Phase
    /// 3, see the `TODO(zero-copy):` output blocker in `process_frame`).
    fn process_with_io(&self, p: &ProcessParams, io: &IspIo) -> IspResult<IspFrame> {
        if io.is_empty() {
            return self.process(p);
        }
        if io.output.is_some() {
            return Err(IspError::Unsupported(
                "tract: io.output zero-copy is not wired yet (unified-API OUTPUT seam, \
                 design docs/isp/20261220-unified-zero-copy-api-design.md Phase 3); \
                 pass None to keep the host-decode output path"
                    .into(),
            ));
        }
        self.process_frame(p, io.input.as_ref())
    }
}

impl TractEngine {
    /// The io-aware frame pipeline: the former `process` body with the
    /// optional unified zero-copy `input_io` handle threaded into the
    /// prepare phase. `input_io: None` is byte-identical to the legacy path
    /// by construction — both [`IspEngine::process`] and
    /// [`IspEngine::process_with_io`] with an empty `io` land here with no
    /// io.
    fn process_frame(
        &self,
        p: &ProcessParams,
        input_io: Option<&IspIoBuffer>,
    ) -> IspResult<IspFrame> {
        // Read the controller before taking the runtime lock (consistent
        // controller → runtime lock order). These are the only controller
        // values the prepare phase needs.
        let (lsc_strength, exposure_gain) = self
            .controller()
            .lock()
            .map(|c| (c.get_lsc_strength(), c.get_effective_exposure_gain()))
            .unwrap_or((0.0, 1.0));

        let mut guard = self
            .runtime
            .lock()
            .map_err(|_| IspError::Config("tract runtime mutex poisoned".into()))?;
        let Some(runtime) = guard.as_mut() else {
            return Err(IspError::Config("tract engine not built".into()));
        };

        // Phase 1: prepare — controller read (done above) + override folding
        // + input tensor construction. This window can be pipelined ahead of
        // the capture buffer arriving; only the frame bytes change per frame.
        let t_prepare = Instant::now();
        let values = self.prepare_inputs(p, input_io, runtime, lsc_strength, exposure_gain)?;
        let prep_ns = t_prepare.elapsed().as_nanos() as u64;

        // Phase 2: inference — `plan.run()` only. No input construction, no
        // output decode. This is the pure GPU/CPU dispatch the hot path must
        // minimize.
        let t_infer = Instant::now();
        let outputs = self.run_plan(runtime, values)?;
        let inference_ns = t_infer.elapsed().as_nanos() as u64;

        // The stats output indices (and the frame's bayer pattern) are needed
        // after the guard drops; clone the (Copy) index list now.
        let stats_refs = runtime.stats.clone();
        let bayer_pattern = p.bayer_pattern;
        let display_output = if self.mode == PipelineMode::StatsOnly {
            None
        } else {
            Some(
                outputs
                    .get(runtime.output)
                    .ok_or_else(|| IspError::Onnx("tract: plan produced no output".into()))?,
            )
        };
        drop(guard);

        // Phase 3: post — decode the display tensor into the presenter's byte
        // layout. StatsOnly has no display tensor (and must not decode a stats
        // tensor as pixels), so it returns an empty frame carrying only stats.
        let t_post = Instant::now();
        let mut frame = if let Some(output) = display_output {
            let frame = frame_from_output(output)?;

            // Silent-corruption guard: a backend kernel bug can leave whole
            // display planes as stale device memory - per-pixel white noise with
            // a perfectly healthy per-channel mean, which no byte-level assertion
            // notices and which reaches the screen as chroma speckle (observed on
            // device with the Wgpu plan: healthy rgb means, per-pixel green/
            // magenta noise). Scan the first frames' display bytes once each and
            // say out loud what a smooth and a corrupted frame look like.
            if self.speckle_probe.fetch_add(1, Ordering::Relaxed) < SPECKLE_PROBE_FRAMES {
                let stats = display_channel_stats(&frame.data);
                let summary = stats
                    .iter()
                    .enumerate()
                    .map(|(channel, s)| format!("ch{channel} {s}"))
                    .collect::<Vec<_>>()
                    .join(", ");
                if stats.iter().any(ChannelBytes::is_speckle) {
                    log::warn!(
                        "tract: display output carries per-pixel noise ({summary}); \
                         compare against SOFTISP_TRACT_CPU=1 before trusting the picture"
                    );
                } else {
                    log::info!("tract: display output is smooth ({summary})");
                }
            }
            frame
        } else {
            IspFrame {
                params: cam_isp::isp_params::IspParams::default(),
                width: 0,
                height: 0,
                format: FrameFormat::Rgba8888,
                data: FrameBytes::default(),
                float_data: None,
                aux: None,
                timestamp_ns: 0,
                prep_duration_ns: 0,
                inference_duration_ns: 0,
                post_duration_ns: 0,
                total_duration_ns: 0,
                external_data: None,
            }
        };
        let post_ns = t_post.elapsed().as_nanos() as u64;

        let elapsed_ns = prep_ns.saturating_add(inference_ns).saturating_add(post_ns);

        // TODO(readback): per-frame mid-inference host readback. STATS HALF
        // IMPLEMENTED — the controller no longer blocks on a fresh stats
        // readback: it consumes the PREVIOUS frame's decoded stats (fed
        // below), while the current frame's stats are decoded AFTER the
        // display decode (off the picture's critical path) and stored for the
        // next frame's feed. The display/output readback (~2.5-5 MB) is
        // decoded above and remains time-critical — never deferred.
        // TODO(user directive, 2026-12-20): make the tract output tensor
        // AHB-backed at best — anw allocates the output AHB once as an RGBA
        // image (VkImage, `AhbOutputSlot::new_graphics`, NOT the BLOB that
        // ANRs SurfaceFlinger), mmaps/imports it and feeds it to tract as the
        // output tensor so the GPU writes the display straight into it — no
        // per-frame host readback, no alloc per frame. Per-frame lifecycle:
        // mark the slot busy → hand the AHB to tract → the GPU writes into it
        // (CPU window closed first via `begin_gpu_window`) → the presenter
        // releases → mark the slot free. `AHardwareBuffer_lock`/`unlock`
        // gates CPU access only; the GPU write does not need the CPU lock held,
        // so lock/hand/unlock is the slot busy/free protocol, not a GPU gate.
        // The slot is freed only on pipeline destroy (`AhbOutputSlot::Drop`):
        // a pooled, persistent output buffer. `frame_from_output` (engine.rs:
        // 1525) still decodes to a host `Vec<u8>` today; it must cooperate
        // with the presenter logic (user syncing soon); the DISPLAY HALF is
        // intentionally not implemented here. The display/output readback
        // (~2.5-5 MB) decoded above remains time-critical — never deferred.
        //
        // TODO(zero-copy-api): unified-API OUTPUT seam — `frame_from_output`
        // (engine.rs:1525) decodes the display tensor into a host `Vec<u8>`;
        // the engine-specific `TODO(zero-copy):` blocker below stays (gralloc
        // gate). The unified path is `IspIoBuffer` (cam-types/src/isp_io.rs;
        // design docs/isp/20261220-unified-zero-copy-api-design.md): write the
        // display AHB via the image-write path — no host readback — and signal
        // its `release` fence. Pass as `Option<IspIoBuffer>` output_io
        // alongside `ProcessParams` (do NOT edit its exhaustive struct
        // literals — 61 sites).
        //
        // Status (consumer wired, input half only): the unified API now
        // enters through `IspEngine::process_with_io(&params, &IspIo)` (the
        // canonical landed wrapper; ProcessParams untouched), and
        // `TractEngine::process_with_io` consumes `io.input` only — a
        // `Some(io.output)` handle is rejected with a clear error (never
        // silently ignored); `None` keeps this host-decode path. The
        // gralloc gate below stays the blocker for the real output zero
        // copy (Phase 3).
        //
        // TODO(zero-copy): output blocker — device-validated: gralloc rejects
        // the dual-purpose AHB (`GPU_DATA_BUFFER|GPU_SAMPLED_IMAGE|GPU_FRAMEBUFFER`
        // on RGBA → rc=1 BAD_PARAMETER; `ahb-output-probe` usage matrix +
        // `gralloc_dual_purpose_usage` test in anw/src/ahb_output_probe.rs),
        // so one dual-purpose AHB for "GPU packs + presenter imports" is
        // BLOCKED on this device (design docs/isp/20261220-tract-ahb-zero-copy-feasibility.md
        // §9; probe docs/isp/20261220-ahb-output-zero-copy-probe.md). Remaining
        // options: keep the CPU output window (status quo; `frame_from_output`
        // readback, engine.rs:~1501) or GPU-blit into a separate data-buffer
        // AHB (zero HOST copy, a GPU copy remains).
        //
        // Mechanism: `feed_stats` used to read this frame's stats and block
        // on a fresh device→host readback every frame. Now `process()` feeds
        // the previous frame's `StatsSnapshot` to the 3A controller and
        // snapshots the current frame's stats for the next frame, so the
        // controller is always one frame behind the picture and the stats
        // sync overlaps the next frame's inference. The first frame has
        // nothing pending (`previous_stats` starts empty), so cold start
        // keeps today's "first frame aux honestly empty" semantics. 3A
        // latency grows by ~one frame, which the user accepts: stats readback
        // is not time-critical (user note, 2026-12-19).
        //
        // Async-pipeline verdict: `vendor/tract-wgpu::to_host_async` returns a
        // concrete host `Tensor` (lib.rs:108) and, on native, blocks inside
        // `download_async`→`download`→`poll_wait()` (context.rs:1819) — it is
        // not a deferrable readback handle you can wait on a later frame, so
        // a true overlap (kick the read now, wait next frame) is not feasible
        // with this hook on this platform. The readback therefore still
        // completes per-frame, but it now happens after the display decode
        // and feeds a frame late instead of blocking the critical path.
        if self.stats_enabled && self.mode != PipelineMode::FrameOnly {
            // Feed the previous frame's stats to the controller now: the
            // controller consumes stats decoded on the previous frame (one
            // frame late), never blocking on a fresh readback on this path.
            let previous = {
                let mut guard = self
                    .previous_stats
                    .lock()
                    .map_err(|_| IspError::Config("tract previous-stats mutex poisoned".into()))?;
                guard.take()
            };
            if let Some(previous) = previous {
                self.feed_stats_from_snapshot(&previous);
            }
            // Decode this frame's stats and store them for the next feed.
            let snapshot = Self::decode_stats_snapshot(&outputs, &stats_refs, bayer_pattern);
            {
                let mut guard = self
                    .previous_stats
                    .lock()
                    .map_err(|_| IspError::Config("tract previous-stats mutex poisoned".into()))?;
                *guard = snapshot;
            }
        }
        frame.prep_duration_ns = prep_ns;
        frame.inference_duration_ns = inference_ns;
        frame.post_duration_ns = post_ns;
        frame.total_duration_ns = elapsed_ns;
        frame.timestamp_ns = p.timestamp_ns;
        Ok(frame)
    }
}

/// Pin the smallest set of parameter inputs that lets type analysis succeed.
///
/// Used only when tract's type analysis cannot resolve the graph with the
/// parameters as plain inputs. Pinning *every* parameter would freeze the
/// image parameters (white level, CCM, tone, ...) to their block defaults,
/// and the optimizer then folds them away, so the controller's per-frame
/// bindings never reach the picture. Instead, try one input at a time,
/// integer-typed geometry parameters first, and keep the first pin that makes
/// the graph type; pin everything only if no single pin does.
fn pin_until_typed(model: InferenceModel, specs: &[ParamSpec]) -> IspResult<TypedModel> {
    let mut order: Vec<&ParamSpec> = specs.iter().collect();
    order.sort_by_key(|spec| {
        !matches!(spec.datum, DatumType::I64 | DatumType::I32 | DatumType::U32)
    });
    for spec in &order {
        match pin_one(model.clone(), spec)?.into_typed() {
            Ok(typed) => {
                log::info!("tract: pinned '{}' to resolve shapes", spec.name);
                return Ok(typed);
            }
            Err(_) => continue,
        }
    }
    // No single pin sufficed: accumulate in the same order (geometry first)
    // and stop at the first set that types, so image parameters stay live
    // whenever possible instead of being pinned wholesale.
    let mut pinned = model;
    for spec in &order {
        pinned = pin_one(pinned, spec)?;
        if let Ok(typed) = pinned.clone().into_typed() {
            log::info!(
                "tract: pinned '{}' (accumulated) to resolve shapes",
                spec.name
            );
            return Ok(typed);
        }
    }
    pinned
        .into_typed()
        .map_err(|e| IspError::Onnx(format!("tract parse: {e:?}")))
}

/// Give one parameter input its block default as a value fact.
///
/// The input is not removed: names the optimizer keeps as inputs are still fed
/// per frame in `process`, but a constant fact lets shape propagation finish
/// (and may let the optimizer fold the tensor).
fn pin_one(mut model: InferenceModel, spec: &ParamSpec) -> IspResult<InferenceModel> {
    let outlets = model.inputs.clone();
    for (ix, outlet) in outlets.iter().enumerate() {
        if model.node(outlet.node).name != spec.name {
            continue;
        }
        let tensor = tensor_from_bytes(spec.datum, &spec.dims, &spec.bytes).map_err(|error| {
            IspError::Onnx(format!(
                "tract pin {}: {error} (dims {:?}, {} bytes)",
                spec.name,
                spec.dims,
                spec.bytes.len()
            ))
        })?;
        model
            .set_input_fact(ix, InferenceFact::from(tensor))
            .map_err(|e| IspError::Onnx(format!("tract pin {}: {e:?}", spec.name)))?;
        return Ok(model);
    }
    Ok(model)
}

/// Whether the pure-CPU plan is forced, for A/B comparisons.
///
/// `SOFTISP_TRACT_CPU` is the host/golden path; a device launched through
/// `am start` never sees it (the app inherits the zygote environment), so the
/// marker file below is the on-device switch — same pattern as the cam-burn
/// `/sdcard/download/softisp-burn-*` markers.
#[cfg(feature = "wgpu")]
fn tract_cpu_forced() -> bool {
    if let Ok(value) = std::env::var("SOFTISP_TRACT_CPU") {
        return value != "0";
    }
    std::path::Path::new("/sdcard/download/softisp-tract-cpu").exists()
}

/// `SOFTISP_VK_TIMING=1` (or the `/sdcard/download/softisp-vk-timing` marker
/// on device) enables per-frame submit-vs-wait breakdown logging in the
/// vendored tract-wgpu queue. No-op for the CPU plan (no wgpu context).
#[cfg(feature = "wgpu")]
fn tract_vk_timing() -> bool {
    if let Ok(value) = std::env::var("SOFTISP_VK_TIMING") {
        return value != "0";
    }
    std::path::Path::new("/sdcard/download/softisp-vk-timing").exists()
}

/// Translate the typed model to the GPU when a wgpu device is available.
///
/// `WgpuTransform` only translates the ops tract-wgpu covers; everything else
/// stays a CPU op in the same plan. So the engine still runs on a host without
/// a usable adapter, and `SOFTISP_TRACT_CPU=1` (or the
/// `/sdcard/download/softisp-tract-cpu` marker on device) forces the pure-CPU
/// plan for A/B comparisons.
fn apply_backend(model: TypedModel) -> (TypedModel, Backend) {
    #[cfg(feature = "wgpu")]
    {
        let forced_cpu = tract_cpu_forced();
        if !forced_cpu {
            match tract_wgpu::try_wgpu_context() {
                Err(error) => {
                    log::warn!("tract: no wgpu device ({error}); running on the CPU");
                }
                Ok(_) => {
                    if tract_vk_timing() {
                        tract_wgpu::set_queue_timing(true);
                    }
                    use tract_core::transform::ModelTransform;
                    // The transform consumes the model; keep the CPU plan as
                    // the fallback when it fails halfway.
                    match tract_wgpu::WgpuTransform.transform_into(model.clone()) {
                        Ok(translated) => return (translated, Backend::Wgpu),
                        Err(error) => {
                            log::warn!(
                                "tract: wgpu transform failed ({error:?}); running on the CPU"
                            );
                        }
                    }
                }
            }
        }
    }
    (model, Backend::Cpu)
}

/// Map an ONNX element type to a tract datum type.
fn datum_from_onnx(elem: i64) -> IspResult<DatumType> {
    Ok(match elem {
        1 => DatumType::F32,
        2 => DatumType::U8,
        3 => DatumType::I8,
        4 => DatumType::U16,
        5 => DatumType::I16,
        6 => DatumType::I32,
        7 => DatumType::I64,
        9 => DatumType::Bool,
        10 => DatumType::F16,
        11 => DatumType::F64,
        12 => DatumType::U32,
        13 => DatumType::U64,
        other => {
            return Err(IspError::Onnx(format!(
                "tract: unsupported ONNX element type {other}"
            )))
        }
    })
}

// TODO(zero-copy-api): unified-API INPUT seam for `frame_tensor` below — the
// engine-specific `TODO(zero-copy):` blocker stays (device gate). The unified
// path is `IspIoBuffer` (cam-types/src/isp_io.rs; design
// docs/isp/20261220-unified-zero-copy-api-design.md): a flat, fd-only handle
// — a dma-buf `fd` + `IoBacking::Device` feeds the camera AHB/dma-buf
// directly instead of the per-frame host memcpy. Pass as
// `Option<IspIoBuffer>` input_io alongside `ProcessParams` — do NOT edit its
// exhaustive struct literals (61 sites).
//
// Status (consumer wired, input half only): the unified API now enters
// through `IspEngine::process_with_io(&params, &IspIo)` (the canonical
// landed wrapper; ProcessParams untouched). `frame_tensor_io` below
// consumes `io.input`: the dma-buf fd (+ `IoBacking::Device`) is the
// canonical zero-copy handle and stays a documented B2b stub until the
// Adreno external-memory gate clears; `Host` backing (a memfd, memfd-ified
// at the boundary) is the byte-identical host fallback; `None` is the legacy
// `p.buf` path. The engine-specific blocker below stays as-is.
//
// TODO(zero-copy): INPUT — the camera RAW16 AHB (~10 MB/frame) is copied to
// host then uploaded to the GPU every frame (`upload_bytes=10057068`).
// `frame_tensor` below reads `p.buf` and memcpy's it into an owned INT32
// `[1,1,H,W/2]` tensor; `run_plan` (engine.rs:~605) then uploads via
// tract-wgpu. Goal: feed the AHB directly — wgpu/Vulkan AHB import
// preferred (docs/isp/20261219-zero-copy-architecture.md §4 item 4,
// direct wgpu/vulkan AHB import); last resort: mmap'd AHB addr wrapped via
// `wrap_external_tensor` as verbatim INT32 [1,1,H,W/2], no tract fork
// (vendored tract-wgpu exotic-storage passthrough). Status: B2b PAUSED by
// the user; design recorded. Gate: Adreno external-memory AHB import
// device validation (wgpu_ahb::import_ahb_buffer on a camera RAW16 AHB;
// docs/isp/20261220-tract-ahb-zero-copy-feasibility.md §6 Step 0).
///
/// Build the frame input tensor from the raw sensor buffer.
///
/// Thin wrapper: the byte-source body lives in [`frame_tensor_from_bytes`],
/// shared with the zero-copy [`frame_tensor_io`] path so the legacy `p.buf`
/// path and the io path cannot drift.
fn frame_tensor(layout: FrameLayout, datum: DatumType, p: &ProcessParams) -> IspResult<Tensor> {
    frame_tensor_from_bytes(layout, datum, p.width as usize, p.height as usize, p.buf)
}

/// The byte-source body of [`frame_tensor`]: every layout/datum arm builds
/// the same tensor from `buf` — today `p.buf`, and the Host-backed
/// `IspIoBuffer` path (see [`frame_tensor_io`]) hands the identical bytes
/// here — so the legacy and the zero-copy consumer paths cannot drift.
fn frame_tensor_from_bytes(
    layout: FrameLayout,
    datum: DatumType,
    width: usize,
    height: usize,
    buf: &[u8],
) -> IspResult<Tensor> {
    let samples = width * height;
    if buf.len() < samples * 2 {
        return Err(IspError::InvalidInput(format!(
            "tract: frame buffer is {} bytes, need {} for {width}x{height} RAW16",
            buf.len(),
            samples * 2
        )));
    }

    let tensor = match (layout, datum) {
        (FrameLayout::Planar, DatumType::F32) => {
            let raw: Vec<u16> = buf
                .as_chunks::<2>()
                .0
                .iter()
                .map(|c| u16::from_le_bytes(*c))
                .collect();
            let values: Vec<f32> = raw.iter().map(|&s| s as f32).collect();
            Tensor::from_shape(&[1, 1, height, width], &values)
        }
        // INT16 frame input: single memcpy of the RAW16 bytes. u16 and i16
        // share the same little-endian layout, so no per-sample cast loop is
        // needed — the graph head widens INT16→FLOAT32 on the GPU.
        (FrameLayout::Planar, DatumType::I16) => {
            let byte_count = samples * 2;
            let mut values = vec![0i16; samples];
            let value_bytes: &mut [u8] = unsafe {
                std::slice::from_raw_parts_mut(values.as_mut_ptr() as *mut u8, byte_count)
            };
            value_bytes.copy_from_slice(&buf[..byte_count]);
            Tensor::from_shape(&[1, 1, height, width], &values)
        }
        (FrameLayout::Packed, DatumType::I32) => {
            let raw: Vec<u16> = buf
                .as_chunks::<2>()
                .0
                .iter()
                .map(|c| u16::from_le_bytes(*c))
                .collect();
            let (even, odd) = split_lanes(&raw, width, height);
            let mut values = even;
            values.extend(odd);
            Tensor::from_shape(&[1, 2, height, width / 2], &values)
        }
        // Verbatim packed32 input: reinterpret buf as I32 words — ONE
        // copy_from_slice of IDENTICAL bytes into the owned [1,1,H,W/2]
        // I32 tensor. No per-sample loop, no lane split, no widening;
        // the GPU splits each word into two int32 lanes. This identical-
        //-bytes memcpy is the B2a interim before the fd/mmap zero-copy
        // path (B2b).
        (FrameLayout::Verbatim, DatumType::I32) => {
            let half_w = width / 2;
            let word_count = half_w * height;
            let byte_count = word_count * 4;
            if buf.len() < byte_count {
                return Err(IspError::InvalidInput(format!(
                    "tract: frame buffer is {} bytes, need {} for {width}x{height} \
                     packed INT32 [1,1,H,W/2] verbatim input",
                    buf.len(),
                    byte_count
                )));
            }
            let mut values = vec![0i32; word_count];
            let value_bytes: &mut [u8] = unsafe {
                std::slice::from_raw_parts_mut(values.as_mut_ptr() as *mut u8, byte_count)
            };
            value_bytes.copy_from_slice(&buf[..byte_count]);
            Tensor::from_shape(&[1, 1, height, half_w], &values)
        }
        (other_layout, other_datum) => {
            return Err(IspError::Onnx(format!(
                "tract: unsupported frame input {other_datum:?} {other_layout:?}"
            )))
        }
    };
    tensor.map_err(|e| IspError::Onnx(format!("tract: frame tensor: {e}")))
}

/// The graph-input shape a `Device`-backed RAW16 plane can bind with no host
/// copy or transform.
///
/// Only heads that consume the plane verbatim have a device form: the
/// packed-INT32 verbatim head (`[1,1,H,W/2]` I32) and the planar INT16 head
/// (`[1,1,H,W]` I16). The other arms are host transformations by definition
/// (Planar/F32 widens u16→f32, Packed/I32 splits the even/odd lanes), so they
/// stay on the host-copy path.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct DeviceInputSpec {
    datum: DatumType,
    shape: [usize; 4],
}

fn device_input_spec(
    layout: FrameLayout,
    datum: DatumType,
    width: usize,
    height: usize,
) -> Option<DeviceInputSpec> {
    match (layout, datum) {
        (FrameLayout::Verbatim, DatumType::I32) if width.is_multiple_of(2) => {
            Some(DeviceInputSpec {
                datum: DatumType::I32,
                shape: [1, 1, height, width / 2],
            })
        }
        (FrameLayout::Planar, DatumType::I16) => Some(DeviceInputSpec {
            datum: DatumType::I16,
            shape: [1, 1, height, width],
        }),
        _ => None,
    }
}

/// Byte extent of a strided RAW16 plane.
///
/// The last row is never clipped: it starts at `(height-1)*stride` and holds
/// `width*2` bytes, so the region that must be backed is
/// `(height-1)*stride + width*2`. A stride below one row cannot hold a row.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct DeviceInputExtent {
    row_bytes: usize,
    stride: usize,
    needed: usize,
    /// Rows are already at the graph pitch (no GPU repack needed).
    tight: bool,
}

fn device_input_extent(stride: u32, width: usize, height: usize) -> IspResult<DeviceInputExtent> {
    let row_bytes = width.checked_mul(2).ok_or_else(|| {
        IspError::InvalidInput(format!("tract: device input width {width} overflows a row"))
    })?;
    let stride = if stride == 0 {
        row_bytes
    } else {
        stride as usize
    };
    if stride < row_bytes {
        return Err(IspError::InvalidInput(format!(
            "tract: device input stride {stride} B is smaller than one {row_bytes} B RAW16 row"
        )));
    }
    let needed = height
        .saturating_sub(1)
        .checked_mul(stride)
        .and_then(|rows| rows.checked_add(row_bytes))
        .ok_or_else(|| {
            IspError::InvalidInput(format!(
                "tract: device input {width}x{height} at stride {stride} B overflows"
            ))
        })?;
    Ok(DeviceInputExtent {
        row_bytes,
        stride,
        needed,
        tight: stride == row_bytes,
    })
}

/// What the tract device can actually do with a `Device`-backed handle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct DeviceInputCaps {
    /// cam-tract can import the handle's memory as a wgpu buffer on its own
    /// Vulkan device (`wgpu::Device::create_buffer_from_hal` over an
    /// AHB/dma-buf allocation).
    import: bool,
    /// Rows are tightly packed at the graph pitch.
    tight: bool,
    /// The memory can be read on the host (memfd read / AHB CPU lock).
    host_readable: bool,
}

/// The selected input rung for a `Device`-backed handle, mirroring the
/// DirectVulkan regulation ladder's policy for a buffer consumer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum DeviceInputRung {
    /// Import and bind the buffer directly (tight rows, no repack).
    ImportDirect,
    /// Import and repack padded rows on the GPU before the head.
    ImportRepack,
    /// No import: read the memory on the host and upload (the copy path).
    HostCopy,
    /// Nothing can read the memory: reject the handle.
    Reject,
}

fn select_device_input_rung(caps: DeviceInputCaps) -> DeviceInputRung {
    match caps {
        DeviceInputCaps {
            import: true,
            tight: true,
            ..
        } => DeviceInputRung::ImportDirect,
        DeviceInputCaps {
            import: true,
            tight: false,
            ..
        } => DeviceInputRung::ImportRepack,
        DeviceInputCaps {
            import: false,
            host_readable: true,
            ..
        } => DeviceInputRung::HostCopy,
        DeviceInputCaps {
            import: false,
            host_readable: false,
            ..
        } => DeviceInputRung::Reject,
    }
}

/// Build the frame input tensor with the optional unified zero-copy io
/// handle (design `docs/isp/20261220-unified-zero-copy-api-design.md` §5).
///
/// The handle is uniformly fd-based (the flat `IspIoBuffer`), and the dma-buf
/// fd is the canonical zero-copy handle (libcamera/V4L2/Android-AHB/
/// GStreamer all pass an fd; mmap is CPU-only): a dma-buf `fd` +
/// `IoBacking::Device` — the fd imported through tract's own Vulkan device,
/// crossing the anw→engine .so boundary as a plain `i32` with no
/// anw/libsoftisp reference — is the B2b goal and stays a documented stub
/// until the Adreno external-memory gate clears. `None` is the legacy path
/// ([`frame_tensor`], byte-identical by construction). `IoBacking::Host` (a
/// memfd, memfd-ified at the boundary) is the byte-identical host fallback:
/// the identical bytes go through the SAME tensor arms via
/// [`frame_tensor_from_bytes`], so the legacy and the io paths cannot drift.
///
/// The Host fallback follows the engine's own frame contract
/// (`p.width`/`p.height`); `io.layout.stride` is the memfd's real row pitch
/// and is honored (padded rows are repacked tight); the rest of `io.layout`
/// describes the memory region for the future Device bind.
///
/// The Device arm first checks the zero-copy tensor form
/// ([`device_input_spec`]) and the strided extent ([`device_input_extent`]),
/// then consults the rung policy ([`select_device_input_rung`]). With no
/// AHB/dma-buf import available it rejects rather than silently memcpy: the
/// caller asked for zero copy and a hidden host copy would defeat the purpose
/// without saying so. A handle that cannot even hold its rows is rejected as
/// invalid input, not as "unsupported".
fn frame_tensor_io(
    layout: FrameLayout,
    datum: DatumType,
    p: &ProcessParams,
    input_io: Option<&IspIoBuffer>,
) -> IspResult<Tensor> {
    let Some(io) = input_io else {
        return frame_tensor(layout, datum, p);
    };
    match io.backing {
        IoBacking::Host => {
            let bytes = io_host_frame_bytes(io)?;
            // Honor the memfd's real row pitch (`layout.stride`, `0` = tight):
            // the graph reads tightly packed rows, so a padded memfd is
            // repacked row-by-row (padding skipped) instead of being read as
            // one flat buffer — a flat read would shear the picture, consuming
            // row N's padding as row N+1's head. A stride smaller than one
            // row cannot hold a row and is rejected.
            let bytes =
                host_rows_tight(io.layout.stride, p.width as usize, p.height as usize, bytes)?;
            frame_tensor_from_bytes(layout, datum, p.width as usize, p.height as usize, &bytes)
        }
        IoBacking::Device => {
            // The zero-copy device bind is only meaningful for a head that
            // consumes the RAW16 plane verbatim; anything else is a host
            // transform and has no device tensor form.
            let spec = device_input_spec(layout, datum, p.width as usize, p.height as usize)
                .ok_or_else(|| {
                    IspError::Unsupported(format!(
                        "tract: Device-backed input has no zero-copy tensor form for \
                         {datum:?} {layout:?} (only Verbatim/I32 and Planar/I16 bind a RAW16 \
                         plane without a host transform)"
                    ))
                })?;
            let extent =
                device_input_extent(io.layout.stride, p.width as usize, p.height as usize)?;
            if io.len < extent.needed {
                return Err(IspError::InvalidInput(format!(
                    "tract: device input handle backs {} bytes, but {} rows of {} B at stride \
                     {} B need {} B",
                    io.len, p.height, extent.row_bytes, extent.stride, extent.needed
                )));
            }
            // The import capability is the blocker: cam-tract has no
            // AHB/dma-buf import of its own (see the feasibility doc
            // docs/isp/20261223-tract-input-device-arm.md). A dma-buf fd is
            // not host-readable (only an AHB CPU lock is), so with no import
            // there is no rung left but reject.
            let caps = DeviceInputCaps {
                import: false,
                tight: extent.tight,
                host_readable: false,
            };
            match select_device_input_rung(caps) {
                DeviceInputRung::ImportDirect | DeviceInputRung::ImportRepack => {
                    // Unreachable while `import` is false; the bind itself is
                    // `tract_wgpu::WgpuContext::wrap_external_tensor(buffer,
                    // spec.datum, &spec.shape, &strides)` once the buffer can
                    // be created from the handle.
                    Err(IspError::Unsupported(
                        "tract: Device-backed input import is not wired yet".into(),
                    ))
                }
                DeviceInputRung::HostCopy => {
                    let bytes = io_host_frame_bytes(io)?;
                    let bytes = host_rows_tight(
                        io.layout.stride,
                        p.width as usize,
                        p.height as usize,
                        bytes,
                    )?;
                    frame_tensor_from_bytes(
                        layout,
                        datum,
                        p.width as usize,
                        p.height as usize,
                        &bytes,
                    )
                }
                DeviceInputRung::Reject => Err(IspError::Unsupported(format!(
                    "tract: Device-backed IspIoBuffer input ({:?} -> {:?} {:?}, \
                     {}x{}, stride {} B, {} B) is not wired yet: importing it as a wgpu buffer \
                     on tract's own Vulkan device needs an AHB/dma-buf import that cam-tract \
                     does not have (no ash/wgpu dep; tract-wgpu only wraps an existing \
                     buffer). B2b zero-copy, device-gated; design \
                     docs/isp/20261220-unified-zero-copy-api-design.md Phase 2, feasibility \
                     docs/isp/20261223-tract-input-device-arm.md",
                    layout, spec.datum, spec.shape, p.width, p.height, extent.stride, io.len
                ))),
            }
        }
    }
}

/// Read a `Host`-backed io handle's bytes — the byte-identical FALLBACK of
/// the canonical fd zero copy. The handle IS a memfd now (the flat
/// fd-only `IspIoBuffer`: the `Ptr` borrow path is gone — external raw
/// mmap/pointer buffers are memfd-ified at the boundary via
/// [`cam_types::isp_io::IspIoBuffer::memfd`], logged), so the bytes are read
/// through a procfs reopen (never `File::from_raw_fd`, which would close the
/// caller's fd). Feeds the SAME tensor arms as the legacy path.
fn io_host_frame_bytes(io: &IspIoBuffer) -> IspResult<Vec<u8>> {
    io_fd_frame_bytes(io.fd, io.len)
}

/// Read a `Host`-backed io handle's rows at the real row pitch.
///
/// `layout.stride` is the memfd's row pitch in bytes (`0` = tightly packed).
/// The graph and the legacy `p.buf` path read tightly packed RAW16 rows
/// (`width * 2` bytes per row, shared by the Planar/Packed/Verbatim arms), so
/// a padded memfd is repacked row-by-row (padding skipped) instead of being
/// interpreted as one flat contiguous buffer — a flat read would shear the
/// picture. A stride of `0` or exactly one row is already tight; a stride
/// smaller than one row cannot hold a row and is rejected.
fn host_rows_tight(stride: u32, width: usize, height: usize, bytes: Vec<u8>) -> IspResult<Vec<u8>> {
    let row_bytes = width.saturating_mul(2);
    match stride as usize {
        s if s == 0 || s == row_bytes => Ok(bytes),
        s if s > row_bytes => {
            let needed = (height.saturating_sub(1))
                .saturating_mul(s)
                .saturating_add(row_bytes);
            if bytes.len() < needed {
                return Err(IspError::InvalidInput(format!(
                    "tract: io host handle backs {} bytes, but {height} rows at stride {s} B \
                     need {needed} B",
                    bytes.len()
                )));
            }
            let mut out = Vec::with_capacity(height.saturating_mul(row_bytes));
            for row in 0..height {
                let start = row * s;
                out.extend_from_slice(&bytes[start..start + row_bytes]);
            }
            Ok(out)
        }
        s => Err(IspError::InvalidInput(format!(
            "tract: io host layout stride {s} B is smaller than one {row_bytes} B RAW16 row"
        ))),
    }
}

#[cfg(any(target_os = "linux", target_os = "android"))]
fn io_fd_frame_bytes(fd: i32, len: usize) -> IspResult<Vec<u8>> {
    // Read the fd DIRECTLY with `pread` — NOT a procfs reopen (`/proc/self/fd`
    // is SELinux/permission-denied on Android/Termux — device-confirmed
    // os error 13), and NOT `File::from_raw_fd` (which would CLOSE the
    // caller's fd on drop). `pread` reads at offset 0 without advancing the
    // fd's offset, so the original fd stays owned by the caller. Works for
    // memfd + dma-heap/ION fds.
    let mut bytes = vec![0u8; len];
    let read = unsafe { libc::pread(fd, bytes.as_mut_ptr() as *mut libc::c_void, len, 0) };
    if read < 0 {
        return Err(IspError::Io(format!(
            "tract: pread io fd {fd}: {}",
            std::io::Error::last_os_error()
        )));
    }
    let read = read as usize;
    if read != len {
        return Err(IspError::InvalidInput(format!(
            "tract: io fd {fd} read {read} of {len} bytes"
        )));
    }
    Ok(bytes)
}

#[cfg(not(any(target_os = "linux", target_os = "android")))]
fn io_fd_frame_bytes(_fd: i32, _len: usize) -> IspResult<Vec<u8>> {
    Err(IspError::Unsupported(
        "tract: fd-backed IspIoBuffer requires linux/android (/proc/self/fd)".into(),
    ))
}

/// Split packed u16 pairs into even/odd lanes, as `[2, H, W/2]` planes.
fn split_lanes(raw: &[u16], width: usize, height: usize) -> (Vec<i32>, Vec<i32>) {
    let half = width / 2;
    let mut even = Vec::with_capacity(half * height);
    let mut odd = Vec::with_capacity(half * height);
    for row in raw.chunks_exact(width.max(1)).take(height) {
        for pair in row.as_chunks::<2>().0 {
            even.push(pair[0] as i32);
            odd.push(pair[1] as i32);
        }
    }
    (even, odd)
}

/// Decode raw little-endian parameter bytes into a tensor.
fn tensor_from_bytes(datum: DatumType, dims: &[usize], bytes: &[u8]) -> IspResult<Tensor> {
    macro_rules! values {
        ($ty:ty, $n:expr) => {
            bytes
                .chunks_exact($n)
                .map(|chunk| <$ty>::from_le_bytes(chunk.try_into().expect("chunk size")))
                .collect::<Vec<$ty>>()
        };
    }
    let tensor = match datum {
        DatumType::F32 => Tensor::from_shape(dims, &values!(f32, 4)),
        DatumType::F64 => Tensor::from_shape(dims, &values!(f64, 8)),
        DatumType::I64 => Tensor::from_shape(dims, &values!(i64, 8)),
        DatumType::I32 => Tensor::from_shape(dims, &values!(i32, 4)),
        DatumType::U32 => Tensor::from_shape(dims, &values!(u32, 4)),
        DatumType::I16 => Tensor::from_shape(dims, &values!(i16, 2)),
        DatumType::U16 => Tensor::from_shape(dims, &values!(u16, 2)),
        DatumType::I8 => Tensor::from_shape(dims, bytes),
        DatumType::U8 => Tensor::from_shape(dims, bytes),
        other => {
            return Err(IspError::Onnx(format!(
                "tract: unsupported parameter type {other:?}"
            )))
        }
    };
    tensor.map_err(|e| IspError::Onnx(format!("tract: parameter tensor: {e}")))
}

/// Decode the display tensor into the interleaved bytes the presenter reads.
fn frame_from_output(value: &TValue) -> IspResult<IspFrame> {
    let tensor: &Tensor = value;
    let shape = tensor.shape();
    let (height, width) = match shape.len() {
        4 => (shape[2], shape[3]),
        3 => (shape[1], shape[2]),
        2 => (shape[0], shape[1]),
        _ => {
            return Err(IspError::Onnx(format!(
                "tract: unexpected output shape {shape:?}"
            )))
        }
    };
    let fail = |e: &dyn std::fmt::Display| IspError::Onnx(format!("tract: output: {e}"));

    let mut data = Vec::new();
    match tensor.datum_type() {
        DatumType::I32 => {
            for v in tensor.view().as_slice::<i32>().map_err(|e| fail(&e))? {
                data.extend_from_slice(&v.to_le_bytes());
            }
        }
        DatumType::I16 => {
            for v in tensor.view().as_slice::<i16>().map_err(|e| fail(&e))? {
                data.extend_from_slice(&v.to_le_bytes());
            }
        }
        DatumType::U8 => {
            data.extend_from_slice(tensor.view().as_slice::<u8>().map_err(|e| fail(&e))?)
        }
        DatumType::F32 => {
            let values = tensor.view().as_slice::<f32>().map_err(|e| fail(&e))?;
            let pixels = height * width;
            let channels = values.len().checked_div(pixels).unwrap_or(0);
            if channels == 3 || channels == 4 {
                // Planar [C,H,W] -> interleaved BGRA, the presenter's layout.
                for i in 0..pixels {
                    for c in 0..4 {
                        let v = if c < channels {
                            values[c * pixels + i]
                        } else {
                            255.0
                        };
                        data.push(v.clamp(0.0, 255.0) as u8);
                    }
                }
            } else {
                for v in values {
                    data.push(v.clamp(0.0, 255.0) as u8);
                }
            }
        }
        other => {
            return Err(IspError::Onnx(format!(
                "tract: unsupported output type {other:?}"
            )))
        }
    }

    let mut frame = IspFrame::new(width as u32, height as u32, FrameFormat::Rgba8888);
    // Push-built bytes stay on the heap path (`From<Vec>`); tract has no
    // mapping-backed output producer yet.
    frame.data = FrameBytes::from(data);
    Ok(frame)
}

/// How many of the first frames the display-speckle probe inspects.
const SPECKLE_PROBE_FRAMES: u32 = 3;

/// Byte statistics of one display channel: mean, std and the mean absolute
/// delta to the next pixel of the same channel ("roughness").
#[derive(Debug, Clone, Copy)]
struct ChannelBytes {
    mean: f64,
    std: f64,
    rough: f64,
}

impl ChannelBytes {
    /// Whether the channel looks like per-pixel white noise rather than an
    /// image: a wide spread (more than a few codes of sensor noise) whose
    /// neighbour delta is as large as the spread itself. A smooth picture has
    /// a roughness far below its std; iid noise has rough ≈ std (≈1.13 for
    /// uniform bytes), which is the chroma-speckle signature.
    fn is_speckle(&self) -> bool {
        self.std > 32.0 && self.rough / self.std > 0.9
    }
}

impl std::fmt::Display for ChannelBytes {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        write!(
            f,
            "mean {:.1} std {:.1} rough {:.1}",
            self.mean, self.std, self.rough
        )
    }
}

/// Per-channel (B, G, R, A) [`ChannelBytes`] of an interleaved BGRA byte
/// frame. A constant channel (the packed alpha) keeps std ≈ 0 and never trips
/// [`ChannelBytes::is_speckle`].
fn display_channel_stats(bytes: &[u8]) -> [ChannelBytes; 4] {
    let pixels = bytes.len() / 4;
    let mut stats = [ChannelBytes {
        mean: 0.0,
        std: 0.0,
        rough: 0.0,
    }; 4];
    for (channel, stat) in stats.iter_mut().enumerate() {
        let (mut sum, mut sumsq, mut delta) = (0u64, 0u64, 0u64);
        let mut previous = None;
        for pixel in 0..pixels {
            let value = u64::from(bytes[pixel * 4 + channel]);
            sum += value;
            sumsq += value * value;
            if let Some(previous) = previous {
                delta += value.abs_diff(previous);
            }
            previous = Some(value);
        }
        let mean = sum as f64 / pixels.max(1) as f64;
        let variance = (sumsq as f64 / pixels.max(1) as f64) - mean * mean;
        *stat = ChannelBytes {
            mean,
            std: variance.max(0.0).sqrt(),
            rough: delta as f64 / pixels.saturating_sub(1).max(1) as f64,
        };
    }
    stats
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::MutexGuard;

    use cam_types::isp_io::IoLayout;
    use cam_types::isp_params::IspParams;
    use cam_types::ToneParams;

    /// Serializes the tests that observe the backend-selection environment:
    /// the checksum golden forces `SOFTISP_TRACT_CPU=1` for its whole body,
    /// and `lite_profile_uses_wgpu_when_available` builds against the
    /// unmodified environment. Every test that asserts on backend selection
    /// takes this lock first; the wgpu test holds it across its plan build.
    /// Tests that merely build without asserting the backend may race the
    /// env read harmlessly (std env mutation is not thread-safe; the race
    /// window only shifts which plan they pick, which they never inspect).
    static BACKEND_ENV_LOCK: Mutex<()> = Mutex::new(());

    /// Holds [`BACKEND_ENV_LOCK`] and forces the pure-CPU plan
    /// (`SOFTISP_TRACT_CPU=1`) until it drops — including on panic, and
    /// before the lock is released, so the wgpu-selection test can never
    /// observe the forcing. The prior value is restored, not deleted: a
    /// developer running `SOFTISP_TRACT_CPU=1 cargo test` (the documented
    /// A/B workflow) keeps their environment after the golden.
    struct CpuPlanGuard {
        _lock: MutexGuard<'static, ()>,
        prior: Option<std::ffi::OsString>,
    }

    impl CpuPlanGuard {
        fn new() -> Self {
            // A panicking test must not poison the lock for the others.
            let lock = BACKEND_ENV_LOCK
                .lock()
                .unwrap_or_else(|poisoned| poisoned.into_inner());
            let prior = std::env::var_os("SOFTISP_TRACT_CPU");
            std::env::set_var("SOFTISP_TRACT_CPU", "1");
            Self { _lock: lock, prior }
        }
    }

    impl Drop for CpuPlanGuard {
        fn drop(&mut self) {
            match &self.prior {
                Some(value) => std::env::set_var("SOFTISP_TRACT_CPU", value),
                None => std::env::remove_var("SOFTISP_TRACT_CPU"),
            }
        }
    }

    /// dtype, shape, range and spread of one output tensor.
    fn summarize(value: &TValue) -> String {
        let tensor: &Tensor = value;
        let shape = format!("{:?}", tensor.shape());
        match tensor.datum_type() {
            DatumType::F32 => {
                match tensor.view().as_slice::<f32>() {
                    Ok(values) if !values.is_empty() => {
                        let min = values.iter().copied().fold(f32::INFINITY, f32::min);
                        let max = values.iter().copied().fold(f32::NEG_INFINITY, f32::max);
                        let mean = values.iter().sum::<f32>() / values.len() as f32;
                        let spread = values.iter().map(|v| (v - mean).abs()).fold(0.0, f32::max);
                        format!("f32 {shape} min {min:.4} max {max:.4} mean {mean:.4} spread {spread:.4}")
                    }
                    Ok(_) => format!("f32 {shape} empty"),
                    Err(e) => format!("f32 {shape} unreadable: {e}"),
                }
            }
            DatumType::I32 => match tensor.view().as_slice::<i32>() {
                Ok(values) if !values.is_empty() => {
                    let min = *values.iter().min().unwrap();
                    let max = *values.iter().max().unwrap();
                    format!("i32 {shape} min {min} max {max}")
                }
                Ok(_) => format!("i32 {shape} empty"),
                Err(e) => format!("i32 {shape} unreadable: {e}"),
            },
            other => format!("{other:?} {shape}"),
        }
    }
    use cam_isp::contracts::OutputFormat;
    use cam_isp::profile::PipelineProfile;

    /// The app's engine-facing profile setup for the tract backend.
    fn profile_blocks(
        profile: PipelineProfile,
        width: u32,
        height: u32,
    ) -> (Box<dyn IspBlock>, Vec<Box<dyn IspBlock>>) {
        let mut profile = profile;
        profile.use_gpu_split_head = true;
        profile.output_format = OutputFormat::PackedRgb;
        let mut blocks = profile.build_blocks(width, height, 2);
        let head = blocks.remove(0);
        let aux = profile.build_aux_blocks(height as i64, width as i64);
        blocks.extend(aux);
        (head, blocks)
    }

    /// The main chain WITHOUT the aux/stats blocks — the R3 composition
    /// (`docs/performance/20261220-tract-perf-targets.md` R3: engine B's
    /// stats kernels run every frame but are never read). The stats blocks
    /// are not merely unread here, they are absent from the graph, so their
    /// GPU work does not run at all. The `aux_hook_src`/`aux_hook_out` taps
    /// the stats blocks used to read remain in the main chain as outputs
    /// nothing consumes — harmless: the chain validates on read-tensor
    /// resolvability only, and an unconsumed tensor is a dead end the plan
    /// computes and drops.
    fn profile_blocks_without_stats(
        profile: PipelineProfile,
        width: u32,
        height: u32,
    ) -> (Box<dyn IspBlock>, Vec<Box<dyn IspBlock>>) {
        let mut profile = profile;
        profile.use_gpu_split_head = true;
        profile.output_format = OutputFormat::PackedRgb;
        let mut blocks = profile.build_blocks(width, height, 2);
        let head = blocks.remove(0);
        (head, blocks)
    }

    /// A chain has to survive tract's type analysis - that is where an ONNX
    /// fragment with inconsistent shapes shows up.
    fn plans_with_tract(profile: PipelineProfile, name: &str) {
        let (head, blocks) = profile_blocks(profile, 320, 240);
        let mut engine = TractEngine::new();
        engine.set_normalizes_at_input(true);
        if let Err(error) = engine.build(head, blocks, None, 21) {
            panic!("tract refused the {name} graph: {error}");
        }
        assert!(engine.is_loaded());
    }

    /// One synthetic frame goes through the plan and comes back as display
    /// bytes: this exercises the frame input, the parameter binding and the
    /// output decoding together.
    fn processes_a_frame(profile: PipelineProfile) {
        let (width, height) = (320u32, 240u32);
        let (head, blocks) = profile_blocks(profile, width, height);
        let mut engine = TractEngine::new();
        engine.set_normalizes_at_input(true);
        engine.build(head, blocks, None, 21).expect("plan");
        let backend = engine.runtime.lock().unwrap().as_ref().map(|r| r.backend);
        eprintln!("backend: {backend:?}");

        // A [0,1] period-3 column pattern in RAW16 counts. The engine is told
        // the graph normalizes at its head, so the frame is in the normalized
        // domain; larger values would be clamped to one by every Clip stage
        // and the picture would collapse to a constant no matter what the
        // stages did. Every 2x2 window contains at least one 1, so a conv
        // that sums the window into a single plane still clips to a constant,
        // while a correct per-Bayer-site extraction keeps the 3-column period
        // visible.
        let buf: Vec<u8> = (0..width as usize * height as usize)
            .flat_map(|i| (!((i % width as usize).is_multiple_of(3)) as u16).to_le_bytes())
            .collect();
        let mut params = ProcessParams::new(width, height, &buf);
        params.sensor_max = 1.0;
        params.bayer_pattern = 2;
        params.target_width = width / 2;
        params.target_height = height / 2;
        params.output_format = OutputFormat::PackedRgb;

        let (outputs, display) = engine.infer(&params).expect("inference");
        for (ix, value) in outputs.iter().enumerate() {
            eprintln!(
                "OUT {ix}{}: {}",
                if ix == display { " (display)" } else { "" },
                summarize(value)
            );
        }
        let frame = engine.process(&params).expect("inference");
        assert!(!frame.data.is_empty(), "no display bytes");
        assert!(
            frame.width > 1 && frame.height > 1,
            "display is a 1x1 tensor"
        );
        assert!(
            frame.data.iter().any(|&byte| byte != 0),
            "the display frame is all black"
        );
        // A constant display means a stage collapsed the image (a zero conv
        // plane, an unbound parameter, a wrong reduction). Count whole words,
        // not bytes: one packed word already has four distinct bytes.
        let words: std::collections::BTreeSet<[u8; 4]> =
            frame.data.as_chunks::<4>().0.iter().copied().collect();
        assert!(
            words.len() > 1,
            "the display frame is one constant word ({words:?}): {}",
            summarize(outputs.get(display).expect("display output"))
        );
    }

    #[test]
    fn lite_profile_plans_with_tract() {
        plans_with_tract(PipelineProfile::LITE, "LITE");
    }

    #[test]
    fn fused_profile_plans_with_tract() {
        plans_with_tract(PipelineProfile::FUSED, "FUSED");
    }

    #[test]
    fn lite_profile_processes_a_frame() {
        processes_a_frame(PipelineProfile::LITE);
    }

    /// The device's RAW16 contract: real sensor counts with a real white
    /// level. The native head used to hand counts to blocks that clamp
    /// against one, so every frame saturated to white.
    #[test]
    fn raw_counts_are_normalized_by_the_sensor_max() {
        let _cpu = CpuPlanGuard::new();
        let (width, height) = (320u32, 240u32);
        let (head, blocks) = profile_blocks(PipelineProfile::LITE, width, height);
        let mut engine = TractEngine::new();
        engine.set_normalizes_at_input(true);
        engine.build(head, blocks, None, 21).expect("plan");
        let buf: Vec<u8> = (0..width as usize * height as usize)
            .map(|i| {
                let (x, y) = (i % width as usize, i / width as usize);
                (100 + (x * 7 + y * 3) % 300) as u16
            })
            .flat_map(|v| v.to_le_bytes())
            .collect();
        let mut params = ProcessParams::new(width, height, &buf);
        params.sensor_max = 1023.0;
        params.blc_values = Some([64.0; 4]);
        params.bayer_pattern = 2;
        params.output_format = OutputFormat::PackedRgb;
        let frame = engine.process(&params).expect("process");
        let (mean, _, max) = color_byte_summary(&frame.data);
        eprintln!("raw counts: mean {mean:.1} max {max}");
        assert!(
            mean < 240.0,
            "the RAW16 frame saturated to white (mean {mean:.1} max {max})"
        );
        assert!(mean > 1.0, "the frame collapsed to black (mean {mean:.1})");
    }

    /// The stats readback is pipelined by one frame: the controller consumes
    /// the PREVIOUS frame's decoded stats, so stats are applied two frames
    /// late relative to the picture they were measured from. Frame 1 has
    /// nothing pending (`previous_stats` starts empty), so the controller is
    /// honestly empty after the first frame; frame 2 feeds frame 1's stats.
    /// This is the runtime counterpart of the build-time contract in
    /// `lsc_strength_and_dead_gain_map_resolve_at_build`: the latency
    /// increased by one frame by design (the user accepts it — stats readback
    /// is not time-critical), so the test is strengthened, not weakened.
    #[test]
    fn stats_outputs_update_the_controller() {
        let _cpu = CpuPlanGuard::new();
        let (width, height) = (320u32, 240u32);
        let (head, blocks) = profile_blocks(PipelineProfile::LITE, width, height);
        let mut engine = TractEngine::new();
        engine.set_normalizes_at_input(true);
        engine.build(head, blocks, None, 21).expect("plan");
        assert!(
            !engine
                .runtime
                .lock()
                .unwrap()
                .as_ref()
                .unwrap()
                .stats
                .is_empty(),
            "the LITE plan exposes no stats outputs"
        );
        let buf: Vec<u8> = (0..width as usize * height as usize)
            .map(|i| {
                let (x, y) = (i % width as usize, i / width as usize);
                (100 + (x * 7 + y * 3) % 300) as u16
            })
            .flat_map(|v| v.to_le_bytes())
            .collect();
        let mut params = ProcessParams::new(width, height, &buf);
        params.sensor_max = 1023.0;
        params.bayer_pattern = 2;
        params.output_format = OutputFormat::PackedRgb;

        // Frame 1: nothing pending — the controller must not be advanced yet.
        engine.process(&params).expect("frame 1");
        let controller = engine.controller().lock().unwrap();
        assert_eq!(
            controller.frame_count, 0,
            "frame 1 must not advance the controller (nothing pending)"
        );
        drop(controller);

        // Frame 2: frame 1's stats are fed during frame 2's process(), so the
        // controller advances exactly one frame late.
        engine.process(&params).expect("frame 2");
        let controller = engine.controller().lock().unwrap();
        assert!(
            controller.frame_count > 0,
            "frame 1's stats must have reached the controller by frame 2"
        );
        assert!(controller.zone_stats_enabled, "zone stats were not decoded");
    }

    /// Only engine A of a ping-pong pair feeds the shared controller: anw
    /// calls `set_stats_enabled(false)` on engine B, so one frame is never
    /// applied twice.
    #[test]
    fn stats_disabled_engine_leaves_the_controller_alone() {
        let _cpu = CpuPlanGuard::new();
        let (width, height) = (320u32, 240u32);
        let shared = Arc::new(Mutex::new(IspController::new()));
        let mut engines = Vec::new();
        for stats in [false, true] {
            let (head, blocks) = profile_blocks(PipelineProfile::LITE, width, height);
            let mut engine = TractEngine::new();
            engine.set_normalizes_at_input(true);
            engine.set_stats_enabled(stats);
            engine.share_controller(&shared);
            engine.build(head, blocks, None, 21).expect("plan");
            engines.push(engine);
        }
        let buf: Vec<u8> = (0..width as usize * height as usize)
            .map(|i| {
                let (x, y) = (i % width as usize, i / width as usize);
                (100 + (x * 7 + y * 3) % 300) as u16
            })
            .flat_map(|v| v.to_le_bytes())
            .collect();
        let mut params = ProcessParams::new(width, height, &buf);
        params.sensor_max = 1023.0;
        params.bayer_pattern = 2;
        params.output_format = OutputFormat::PackedRgb;

        // Engine B (stats disabled) must never feed the shared controller —
        // process it twice so the second frame is confirmed silent too.
        engines[0].process(&params).expect("engine B frame 1");
        engines[0].process(&params).expect("engine B frame 2");
        assert_eq!(
            shared.lock().unwrap().frame_count,
            0,
            "engine B must not feed the controller (on either frame)"
        );
        // Engine A (stats enabled) feeds from its SECOND frame: the pipelined
        // design hands the controller the PREVIOUS frame's stats, so frame 1
        // is a cold start (nothing pending — the snapshot is stored) and frame
        // 2 delivers frame 1's stats. One process() call no longer observes a
        // feed; this mirrors stats_outputs_update_the_controller's two-frame
        // contract rather than weakening it.
        engines[1].process(&params).expect("engine A frame 1");
        engines[1].process(&params).expect("engine A frame 2");
        assert!(
            shared.lock().unwrap().frame_count > 0,
            "engine A feeds the controller (from frame 2 — stats pipelined one frame)"
        );
    }

    /// `stats_enabled()` reports the feed flag so the worker can select the
    /// camera-SDK fallback without downcasting the engine (the trait default
    /// is `true`; tract overrides it to mirror `set_stats_enabled`).
    #[test]
    fn stats_enabled_reports_the_feed_flag() {
        let mut engine = TractEngine::new();
        assert!(engine.stats_enabled(), "stats on by default");
        engine.set_stats_enabled(false);
        assert!(!engine.stats_enabled(), "stats off after disable");
    }

    /// The R3 composition as a hermetic test: the tract chain WITHOUT the
    /// graph's stats blocks (`docs/performance/20261220-tract-perf-targets.md`
    /// R3 — engine B's stats kernels run every frame but are never read;
    /// removing them is GPU work saved plus two fewer graph outputs).
    /// `stats_enabled=false` alone is NOT this: it stops the read but the
    /// graph still computes the stats; here the stats kernels are absent
    /// from the plan.
    ///
    /// What it proves: (1) the stats-free composition is expressible with
    /// the existing public API — build the main chain, omit
    /// `build_aux_blocks` (no cam-isp change); (2) the plan exposes no stats
    /// outputs; (3) the picture pipeline still runs end to end — the smooth
    /// gradient stays smooth on every colour channel (the same discriminator
    /// as `lite_packed_rgb_smooth_gradient_stays_smooth`, so dropping the
    /// stats chain cannot have introduced pack corruption); (4) the
    /// controller never advances — there is no stats to feed, even with the
    /// feed path left enabled (`stats_enabled` stays at its default true),
    /// and with no stats feedback the engine carries no state between
    /// frames, so the same input produces the same bytes.
    ///
    /// What it does NOT prove: the GPU-time saving itself — the stats-reduce
    /// dispatches are gone from the graph by construction, but measuring the
    /// saving is the device perf-profile item's job (ROADMAP R3).
    #[test]
    fn lite_profile_runs_without_the_stats_blocks() {
        let _cpu = CpuPlanGuard::new();

        let (width, height) = (320u32, 240u32);
        let (head, blocks) = profile_blocks_without_stats(PipelineProfile::LITE, width, height);
        let mut engine = TractEngine::new();
        engine.set_normalizes_at_input(true);
        engine.build(head, blocks, None, 21).expect("plan");

        let stats_count = engine
            .runtime
            .lock()
            .unwrap()
            .as_ref()
            .expect("plan")
            .stats
            .len();
        assert_eq!(
            stats_count, 0,
            "the stats-free plan must expose no stats outputs (R3: the stats \
             kernels are not in the graph, not merely unread)"
        );

        // The same smooth gradient as the smoothness discriminator: every
        // colour channel of a correct plan is a monotonic ramp after gamma.
        let buf: Vec<u8> = (0..width as usize * height as usize)
            .flat_map(|i| {
                let x = i % width as usize;
                ((1023 * x / (width as usize - 1)) as u16).to_le_bytes()
            })
            .collect();
        let params = golden_params(&buf, width, height);

        let first = engine.process(&params).expect("first frame");
        let second = engine.process(&params).expect("second frame");
        assert_eq!(
            first.data, second.data,
            "the stats-free engine moved between frames (a stats path leaked in?)"
        );

        // The CFA/demosaic pair halves both edges; the pack emits one BGRA
        // word per display pixel.
        assert_eq!(
            (first.width, first.height),
            (width / 2, height / 2),
            "display geometry"
        );
        assert_eq!(
            first.data.len(),
            4 * (width / 2 * height / 2) as usize,
            "one BGRA word per pixel"
        );
        assert!(
            first.data.iter().any(|&byte| byte != 0),
            "the display frame is all black"
        );

        let stats = display_channel_stats(&first.data);
        eprintln!("stats-free smooth-gradient channel stats: {stats:#?}");
        for (channel, stat) in stats.iter().enumerate().take(3) {
            assert!(
                stat.std > 20.0,
                "channel {channel} is dead (std {:.1}): the stats-free plan collapsed the frame",
                stat.std
            );
            assert!(
                stat.rough / stat.std < 0.5,
                "channel {channel} is not smooth (mean {:.1} std {:.1} rough {:.1})",
                stat.mean,
                stat.std,
                stat.rough
            );
        }

        // Nothing was ever fed: the controller stayed at its cold-start
        // state across both frames.
        assert_eq!(
            engine.controller().lock().unwrap().frame_count,
            0,
            "the controller must not advance without stats outputs"
        );
    }

    /// The same R3 composition on the FUSED chain: the plan must build and
    /// expose no stats outputs. Build-only — the frame-run coverage is the
    /// LITE test above; FUSED exercises the fused-op retargeting path
    /// (`build` forces `Primitive` on every block), and its stats labels come
    /// from the same four-name registration table; FUSED populates all four,
    /// LITE only two (tone stats and histogram off).
    #[test]
    fn fused_profile_plans_without_the_stats_blocks() {
        let _cpu = CpuPlanGuard::new();
        let (head, blocks) = profile_blocks_without_stats(PipelineProfile::FUSED, 320, 240);
        let mut engine = TractEngine::new();
        engine.set_normalizes_at_input(true);
        engine.build(head, blocks, None, 21).expect("plan");
        assert!(engine.is_loaded());
        assert!(
            engine
                .runtime
                .lock()
                .unwrap()
                .as_ref()
                .expect("plan")
                .stats
                .is_empty(),
            "the stats-free FUSED plan must expose no stats outputs"
        );
    }

    /// The no-stats FUSED perf profile end to end: the named entry point
    /// (`PipelineProfile::with_stats(false)` in cam-isp) composes the
    /// production FUSED display chain with an EMPTY aux list, the plan
    /// exposes no stats outputs, and one synthetic frame still produces a
    /// smooth display picture. The stats kernels are gone from the graph —
    /// not merely unread — and dropping them cannot have damaged the display
    /// path (the same smoothness discriminator as
    /// `lite_profile_runs_without_the_stats_blocks`).
    #[test]
    fn fused_profile_runs_without_the_stats_blocks() {
        let _cpu = CpuPlanGuard::new();

        let (width, height) = (320u32, 240u32);
        // The app's engine-facing setup for the no-stats FUSED perf profile.
        // `use_gpu_split_head` is inert on FUSED (its fused MnnIspMin head
        // wins the head selection); the output format is the pack the display
        // decodes.
        let mut profile = PipelineProfile::FUSED.with_stats(false);
        profile.use_gpu_split_head = true;
        profile.output_format = OutputFormat::PackedRgb;
        let mut blocks = profile.build_blocks(width, height, 2);
        // The entry point's guarantee: the aux/stats chain is empty, so
        // engine/bench code that extends with `build_aux_blocks` unchanged
        // composes the same display-only chain.
        let aux = profile.build_aux_blocks(height as i64, width as i64);
        assert!(
            aux.is_empty(),
            "with_stats(false) must leave no aux blocks: {:?}",
            aux.iter().map(|b| b.id()).collect::<Vec<_>>()
        );
        let head = blocks.remove(0);
        assert_eq!(
            head.id(),
            "isp_unpack32_blc",
            "the production packed-INT32 head"
        );
        blocks.extend(aux);

        let mut engine = TractEngine::new();
        engine.set_normalizes_at_input(true);
        engine.build(head, blocks, None, 21).expect("plan");

        // Part A's assert: the plan exposes zero stats outputs.
        assert!(
            engine
                .runtime
                .lock()
                .unwrap()
                .as_ref()
                .expect("plan")
                .stats
                .is_empty(),
            "the stats-free FUSED plan must expose no stats outputs"
        );

        // The same smooth gradient as the LITE no-stats run: every colour
        // channel of a correct plan is a monotonic ramp after gamma.
        let buf: Vec<u8> = (0..width as usize * height as usize)
            .flat_map(|i| {
                let x = i % width as usize;
                ((1023 * x / (width as usize - 1)) as u16).to_le_bytes()
            })
            .collect();
        let params = golden_params(&buf, width, height);

        let first = engine.process(&params).expect("first frame");
        let second = engine.process(&params).expect("second frame");
        assert_eq!(
            first.data, second.data,
            "the stats-free engine moved between frames (a stats path leaked in?)"
        );

        // The CFA/demosaic pair halves both edges; the pack emits one BGRA
        // word per display pixel.
        assert_eq!(
            (first.width, first.height),
            (width / 2, height / 2),
            "display geometry"
        );
        assert_eq!(
            first.data.len(),
            4 * (width / 2 * height / 2) as usize,
            "one BGRA word per pixel"
        );
        assert!(
            first.data.iter().any(|&byte| byte != 0),
            "the display frame is all black"
        );

        let stats = display_channel_stats(&first.data);
        eprintln!("stats-free FUSED smooth-gradient channel stats: {stats:#?}");
        for (channel, stat) in stats.iter().enumerate().take(3) {
            assert!(
                stat.std > 20.0,
                "channel {channel} is dead (std {:.1}): the stats-free plan collapsed the frame",
                stat.std
            );
            assert!(
                stat.rough / stat.std < 0.5,
                "channel {channel} is not smooth (mean {:.1} std {:.1} rough {:.1})",
                stat.mean,
                stat.std,
                stat.rough
            );
        }

        // Nothing was ever fed: the controller stayed at its cold-start
        // state across both frames.
        assert_eq!(
            engine.controller().lock().unwrap().frame_count,
            0,
            "the controller must not advance without stats outputs"
        );
    }

    fn f32_values(bytes: &[u8]) -> Vec<f32> {
        bytes
            .as_chunks::<4>()
            .0
            .iter()
            .map(|chunk| f32::from_le_bytes(*chunk))
            .collect()
    }

    /// The saturation stage reads its factor as a runtime tensor; the engine
    /// must bind it per channel, clamped like MNN and Burn do.
    #[test]
    fn overrides_bind_the_saturation_scale() {
        let engine = TractEngine::new();
        let buf = [0u8; 16];
        let mut params = ProcessParams::new(4, 4, &buf);
        for (requested, expected) in [(1.5f32, 1.5f32), (3.0, 2.0), (-1.0, 0.0)] {
            params.tone_params.saturation = requested;
            let values = engine.overrides(&params, &[], 1.0);
            let bytes = values
                .get("saturation/scale")
                .expect("saturation scale is bound");
            assert_eq!(bytes.len(), 3 * 4, "one f32 per RGB channel");
            assert_eq!(
                f32_values(bytes),
                vec![expected; 3],
                "saturation {requested}"
            );
        }
    }

    /// The BLC drift fix (P2h step 5): sensor-count offsets are normalized by
    /// the white level before they are written — a raw 64 against sensor_max
    /// 1023 would subtract 64 from a [0,1] frame and clamp the whole picture
    /// to black (or magenta through a non-neutral CCM). The white level
    /// floors at 1.0 and the normalization guard collapses to zeros when the
    /// sensor_max is not positive.
    #[test]
    fn overrides_normalize_black_level_by_the_white_level() {
        let engine = TractEngine::new();
        let buf = [0u8; 16];
        let mut params = ProcessParams::new(4, 4, &buf);
        params.sensor_max = 1023.0;
        params.blc_values = Some([64.0; 4]);
        let values = engine.overrides(&params, &[], 1.0);
        // 64/1023 ≈ 0.0625610 — the function computes value · (1/sensor_max);
        // the direct quotient can differ by an ulp, hence the epsilon.
        let bytes = values
            .get("ISPBLKBLOCK/BLC_VALS")
            .expect("canonical BLC alias is bound");
        assert_eq!(bytes.len(), 4 * 4, "one f32 per Bayer channel");
        for value in f32_values(bytes) {
            assert!(
                (value - 64.0 / 1023.0).abs() < 1e-7,
                "BLC not normalized by the white level: {value}"
            );
        }
        // Every legacy alias carries the same normalized bytes (the fused
        // INT32 head reads its own namespace).
        assert_eq!(
            values.get("isp_unpack32_blc/blc_vals"),
            values.get("ISPBLKBLOCK/BLC_VALS"),
        );
        // No BLC in the frame: nothing written, the block defaults stand.
        params.blc_values = None;
        let values = engine.overrides(&params, &[], 1.0);
        assert!(!values.contains_key("ISPBLKBLOCK/BLC_VALS"));

        // White level floor + the normalization guard: a non-positive
        // sensor_max must not divide anything — the white level is 1.0 and
        // the BLC table collapses to zeros, never NaN/inf.
        let mut params = ProcessParams::new(4, 4, &buf);
        params.sensor_max = 0.0;
        params.blc_values = Some([64.0; 4]);
        let values = engine.overrides(&params, &[], 1.0);
        assert_eq!(
            f32_values(values.get("ISP_PIPELINE/WHITE").expect("white level")),
            vec![1.0],
            "the white level must floor at 1.0"
        );
        assert_eq!(
            f32_values(values.get("ISPBLKBLOCK/BLC_VALS").expect("BLC values")),
            vec![0.0; 4],
            "sensor_max <= 0 must collapse the BLC table to zeros"
        );
    }

    /// WB/CCM sink detection, primitive chain: the plan declares
    /// `DemosaicBlock/w` but no WB-gains input, so the per-plane gains fold
    /// into the demosaic conv's columns (the live fix — without it 3A WB
    /// never reaches the picture when the gains input was folded away). When
    /// the WB-gains input IS present the fold is skipped: the gains bind
    /// there and the demosaic keeps its pattern-table default.
    #[test]
    fn overrides_fold_wb_gains_into_the_primitive_demosaic() {
        let engine = TractEngine::new();
        let buf = [0u8; 16];
        let mut params = ProcessParams::new(4, 4, &buf);
        params.bayer_pattern = 0; // RGGB
        params.bayer_gains = Some([2.0, 1.5, 0.5, 1.0]);

        let available = ["DemosaicBlock/w", "ToneBlock/contrast"];
        let values = engine.overrides(&params, &available, 1.0);
        // demo_table(0) rows: R [1,0,0,0], G [0,½,½,0], B [0,0,0,1]; folded
        // per column: k=0 ·2.0, k=1 ·1.5 and ·0.5, k=2 ·1.0. All products
        // exact in f32 (the table is 0/½/1, the gains are binary fractions).
        assert_eq!(
            f32_values(
                values
                    .get("DemosaicBlock/w")
                    .expect("folded demosaic weights")
            ),
            [2.0, 0.0, 0.0, 0.0, 0.0, 0.75, 0.25, 0.0, 0.0, 0.0, 0.0, 1.0]
        );
        assert_eq!(
            f32_values(values.get("DemosaicBlock/b").expect("demosaic bias")),
            [0.0f32; 3]
        );
        // The gains are also bound under both aliases unconditionally; the
        // plan binds only the names it declares.
        let gains = [2.0f32, 1.5, 0.5, 1.0];
        assert_eq!(
            f32_values(
                values
                    .get("BAYERWBBLOCK/BAYER_GAINS")
                    .expect("canonical WB gains")
            ),
            gains
        );
        assert_eq!(
            f32_values(values.get("BayerWbBlock/gains").expect("legacy WB gains")),
            gains
        );

        // WB-gains input present: no fold, no demosaic write.
        let available = ["BAYERWBBLOCK/BAYER_GAINS", "DemosaicBlock/w"];
        let values = engine.overrides(&params, &available, 1.0);
        assert!(
            !values.contains_key("DemosaicBlock/w"),
            "the demosaic weights must keep their default when WB has its own input"
        );
        assert_eq!(
            f32_values(values.get("BAYERWBBLOCK/BAYER_GAINS").expect("WB gains")),
            gains
        );
    }

    /// Fused chain sink detection: the plan declares `DEMOSAICCCMBLOCK/W`, so
    /// the engine writes the fused 3×4 weights and bias instead of the plain
    /// demosaic/CCM tensors. Identity CCM + identity WB makes the fused
    /// weights the demosaic table itself (exact in f32). With the tone stage
    /// present the weights must NOT absorb contrast/brightness (the
    /// double-application trap: the ToneBlock reads its own tensors further
    /// down); without it the same products absorb them and the brightness
    /// becomes the bias.
    #[test]
    fn overrides_write_the_fused_demosaic_ccm_weights() {
        let engine = TractEngine::new();
        let buf = [0u8; 16];
        let mut params = ProcessParams::new(4, 4, &buf);
        params.bayer_pattern = 0; // RGGB
        params.tone_params.contrast = 1.3;
        params.tone_params.brightness = 0.1;

        // Tone stage present: raw products, zero bias.
        let available = [
            "DEMOSAICCCMBLOCK/W",
            "DEMOSAICCCMBLOCK/B",
            "ToneBlock/contrast",
        ];
        let values = engine.overrides(&params, &available, 1.0);
        assert_eq!(
            f32_values(values.get("DEMOSAICCCMBLOCK/W").expect("fused weights")),
            [1.0, 0.0, 0.0, 0.0, 0.0, 0.5, 0.5, 0.0, 0.0, 0.0, 0.0, 1.0]
        );
        assert_eq!(
            f32_values(values.get("DEMOSAICCCMBLOCK/B").expect("fused bias")),
            [0.0f32; 3]
        );
        // No primitive demosaic write on a fused chain.
        assert!(!values.contains_key("DemosaicBlock/w"));

        // Tone stage absent: the same products absorb contrast (·1.3) and
        // the brightness becomes the bias. ½·1.3 is an exact exponent-scaled
        // product of the same literals the fold multiplies.
        let available = ["DEMOSAICCCMBLOCK/W"];
        let values = engine.overrides(&params, &available, 1.0);
        assert_eq!(
            f32_values(values.get("DEMOSAICCCMBLOCK/W").expect("fused weights")),
            [1.3, 0.0, 0.0, 0.0, 0.0, 0.65, 0.65, 0.0, 0.0, 0.0, 0.0, 1.3]
        );
        assert_eq!(
            f32_values(values.get("DEMOSAICCCMBLOCK/B").expect("fused bias")),
            [0.1f32; 3]
        );
    }

    /// The last-resort CCM fold fires only when NEITHER demosaic sink
    /// exists: each CCM column is scaled by the WB gain weighted by the
    /// demosaic mass of that CFA row. With a demosaic sink present the matrix
    /// passes through untouched (the demosaic columns carry the fold instead).
    #[test]
    fn overrides_ccm_wb_fold_is_last_resort_only() {
        let engine = TractEngine::new();
        let buf = [0u8; 16];
        let mut params = ProcessParams::new(4, 4, &buf);
        params.bayer_pattern = 0; // RGGB
        params.bayer_gains = Some([2.0, 1.5, 0.5, 1.0]);
        let ccm = [1.1f32, -0.05, -0.05, -0.05, 1.1, -0.05, -0.05, -0.05, 1.1];
        params.ccm_matrix = Some(ccm);

        // No sinks at all: column scales are the per-CFA-row weighted WB
        // gains — k=0 (R, mass 1 on j=0) → 2.0; k=1 (G, mass ½ on j=1,2) →
        // (½·1.5 + ½·0.5)/1.0 = 1.0; k=2 (B, mass 1 on j=3) → 1.0. The ·2.0
        // doublings are exact in f32 (power-of-two scaling).
        let values = engine.overrides(&params, &[], 1.0);
        assert_eq!(
            f32_values(
                values
                    .get("CCMBLOCK/CCM_MATRIX")
                    .expect("last-resort CCM matrix")
            ),
            [2.2, -0.05, -0.05, -0.1, 1.1, -0.05, -0.1, -0.05, 1.1]
        );

        // Primitive demosaic sink present: the fold is skipped, the matrix
        // passes through as given.
        let available = ["DemosaicBlock/w"];
        let values = engine.overrides(&params, &available, 1.0);
        assert_eq!(
            f32_values(values.get("CCMBLOCK/CCM_MATRIX").expect("CCM matrix")),
            ccm
        );
    }

    /// Tone scalars via the shared `tone_scalar_set`: inv_gamma/contrast/
    /// brightness pass through (inv_gamma falls back to 1.0 when gamma is not
    /// positive), the exposure alias carries the controller gain floored at
    /// 0.05, and the clip pair is the Burn (0.0, 1.0) — tract normalizes at
    /// the head, so the upper bound is always 1.0. Every alias set carries
    /// the same bytes.
    #[test]
    fn overrides_write_the_tone_scalars_with_the_exposure_floor() {
        let engine = TractEngine::new();
        let buf = [0u8; 16];
        let mut params = ProcessParams::new(4, 4, &buf);
        params.tone_params.gamma = 2.2;
        params.tone_params.contrast = 1.3;
        params.tone_params.brightness = 0.05;

        // Exposure below the floor: the alias carries 0.05, not the raw gain.
        let values = engine.overrides(&params, &[], 0.01);
        assert_eq!(
            f32_values(values.get("ISPTONEBLOCK/INV_GAMMA").expect("inv_gamma")),
            vec![1.0 / 2.2],
            "same operands, same division: bit-identical"
        );
        assert_eq!(
            f32_values(values.get("ISPTONEBLOCK/CONTRAST").expect("contrast")),
            vec![1.3]
        );
        assert_eq!(
            f32_values(values.get("ISPTONEBLOCK/BRIGHTNESS").expect("brightness")),
            vec![0.05]
        );
        assert_eq!(
            f32_values(values.get("ISPTONEBLOCK/EXPOSURE").expect("exposure")),
            vec![0.05],
            "a gain below the 0.05 floor is clamped up"
        );
        assert_eq!(
            f32_values(values.get("ISP_CLIP/ZERO").expect("clip zero")),
            vec![0.0]
        );
        assert_eq!(
            f32_values(values.get("ISP_CLIP/ONE").expect("clip one")),
            vec![1.0],
            "tract normalizes at the head: the clip upper bound is Burn's 1.0"
        );
        // Every alias carries the same bytes.
        assert_eq!(
            values.get("ToneBlock/inv_gamma"),
            values.get("ISPTONEBLOCK/INV_GAMMA")
        );
        assert_eq!(
            values.get("ToneBlock/exposure"),
            values.get("ISPTONEBLOCK/EXPOSURE")
        );
        assert_eq!(values.get("BlcBlock/one"), values.get("ISP_CLIP/ONE"));

        // Above the floor: unchanged.
        let values = engine.overrides(&params, &[], 2.0);
        assert_eq!(
            f32_values(values.get("ISPTONEBLOCK/EXPOSURE").expect("exposure")),
            vec![2.0]
        );

        // gamma not positive: the reciprocal is meaningless — 1.0 fallback.
        params.tone_params.gamma = 0.0;
        let values = engine.overrides(&params, &[], 1.0);
        assert_eq!(
            f32_values(values.get("ISPTONEBLOCK/INV_GAMMA").expect("inv_gamma")),
            vec![1.0]
        );
    }

    /// A gain map is the identity without correction and a radial boost once
    /// the controller asks for lens shading; the planes share one radial map.
    #[test]
    fn gain_maps_follow_the_lens_model() {
        let dims = [1usize, 4, 8, 8];
        let neutral = f32_values(&build_gain_map(&dims, 0.0).expect("neutral map"));
        assert_eq!(neutral.len(), 4 * 8 * 8);
        assert!(
            neutral.iter().all(|v| *v == 1.0),
            "strength 0 must be the identity"
        );

        let shaded = f32_values(&build_gain_map(&dims, 0.5).expect("shaded map"));
        let at = |y: usize, x: usize| shaded[y * 8 + x];
        assert!((at(4, 4) - 1.0).abs() < 1e-5, "centre {}", at(4, 4));
        assert!(
            at(0, 0) > at(4, 4),
            "corner {} must be boosted past centre {}",
            at(0, 0),
            at(4, 4)
        );
        for channel in 1..4 {
            assert_eq!(
                &shaded[channel * 64..(channel + 1) * 64],
                &shaded[..64],
                "every plane carries the same radial map"
            );
        }
    }

    #[test]
    fn gain_map_inputs_are_recognized() {
        assert!(is_gain_map(
            "vignetting_lsc/gain_map",
            DatumType::F32,
            &[1, 4, 120, 160]
        ));
        assert!(is_gain_map(
            "vignetting/gain_map",
            DatumType::F32,
            &[1, 3, 60, 80]
        ));
        assert!(!is_gain_map(
            "saturation/scale",
            DatumType::F32,
            &[1, 3, 1, 1]
        ));
        assert!(!is_gain_map(
            "vignetting_lsc/gain_map",
            DatumType::I32,
            &[1, 4, 120, 160]
        ));
        assert!(!is_gain_map(
            "vignetting_lsc/gain_map",
            DatumType::F32,
            &[1, 4, 0, 160]
        ));
    }

    /// The in-graph LSC form's scalar input, and the names that must not be
    /// mistaken for it (Sharpen/LDCI `/strength`, wrong type, wrong shape).
    #[test]
    fn strength_inputs_are_recognized() {
        assert!(is_strength("vignetting_lsc/strength", DatumType::F32, &[1]));
        assert!(is_strength("vignetting/strength", DatumType::F32, &[1]));
        // A numel-1 shape also counts.
        assert!(is_strength(
            "vignetting_lsc/strength",
            DatumType::F32,
            &[1, 1]
        ));
        // Sharpen and LDCI declare their own `/strength` scalars and take
        // their own controller values; binding the LSC strength into them
        // would corrupt both stages.
        assert!(!is_strength("Sharpen/strength", DatumType::F32, &[1]));
        assert!(!is_strength("LdciBlock/strength", DatumType::F32, &[1]));
        // Wrong datum, wrong shape, or no vignetting namespace.
        assert!(!is_strength(
            "vignetting_lsc/strength",
            DatumType::I32,
            &[1]
        ));
        assert!(!is_strength(
            "vignetting_lsc/strength",
            DatumType::F32,
            &[4]
        ));
        assert!(!is_strength("vignetting_lsc/strength", DatumType::F32, &[]));
        assert!(!is_strength(
            "vignetting_lsc/gain",
            DatumType::F32,
            &[1, 1, 8, 8]
        ));
    }

    /// The shared 0.001 threshold (MNN/Burn) plus tract's defensive [0, 1]
    /// clamp: at or below 0.001 the strength is exactly 0.0 (bit-exact
    /// identity); above it, the value passes through until clamped at 1.
    #[test]
    fn lsc_strength_threshold_matches_mnn_and_burn() {
        for raw in [f32::NEG_INFINITY, -0.5, 0.0, 0.0005, 0.001] {
            assert_eq!(threshold_lsc_strength(raw), 0.0, "raw {raw}");
        }
        for (raw, expected) in [(0.0011f32, 0.0011f32), (0.5, 0.5), (1.0, 1.0), (2.5, 1.0)] {
            assert_eq!(threshold_lsc_strength(raw), expected, "raw {raw}");
        }
    }

    /// The in-graph LSC form binds its strength from the controller every
    /// frame: the same plan at strength 0.0 and 0.5 must produce different
    /// display bytes (0.0 is the bit-exact identity gain, 0.5 applies the
    /// radial map). This is the regression test for the frozen strength —
    /// before the fix both runs fed the build-time default and produced
    /// identical output. Tract's optimized plan is opaque, so the bound value
    /// itself cannot be asserted through it; the differ assertion plus the
    /// build-time "bound from the controller" log line are the guard.
    #[test]
    fn lsc_strength_and_dead_gain_map_resolve_at_build() {
        // Build-time mechanism coverage for the LSC strength binding: the
        // FUSED plan must expose `vignetting_lsc/strength` as a
        // controller-bound param and the dead `vignetting_lsc/gain_map`
        // declaration as a static identity map (no per-frame rebuild flag).
        // The per-frame controller read in `infer()` and the end-to-end output
        // difference are covered by `fused_profile_lsc_strength_moves_the_display`;
        // the threshold semantics are pinned by
        // `lsc_strength_threshold_matches_mnn_and_burn`.
        let (width, height) = (320u32, 240u32);
        let mut engine = TractEngine::new();
        engine.set_normalizes_at_input(true);
        let (head, blocks) = profile_blocks(PipelineProfile::FUSED, width, height);
        engine.build(head, blocks, None, 21).expect("plan");

        let runtime = engine.runtime.lock().expect("runtime");
        let runtime = runtime.as_ref().expect("built");
        let strength = runtime
            .inputs
            .iter()
            .find(|input| input.name == "vignetting_lsc/strength")
            .expect("the FUSED chain declares the LSC strength input");
        let strength_param = strength.param.as_ref().expect("strength param");
        assert!(
            strength_param.strength,
            "the strength input must bind from the controller per frame"
        );

        let gain_map = runtime
            .inputs
            .iter()
            .find(|input| input.name == "vignetting_lsc/gain_map")
            .expect("the dead gain-map declaration stays a plan input");
        let gain_param = gain_map.param.as_ref().expect("gain-map param");
        assert!(
            !gain_param.gain_map,
            "the in-graph form must not rebuild the map per frame"
        );
        let elements: usize = gain_param.dims.iter().product();
        assert_eq!(gain_param.bytes.len(), elements * 4);
        assert!(
            gain_param
                .bytes
                .chunks(4)
                .all(|chunk| chunk == 1.0f32.to_le_bytes()),
            "the dead gain map must be the static identity (all ones)"
        );

        assert!(
            !runtime
                .inputs
                .iter()
                .filter_map(|input| input.param.as_ref())
                .any(|param| param.gain_map),
            "no param may keep the per-frame gain-map rebuild flag"
        );
    }

    /// Planar RGB ramps must decode to many distinct packed words. One
    /// constant word is the failure mode where the decoder keeps a single
    /// channel or plane (the constant-green bug class).
    #[test]
    fn display_decodes_a_gradient_to_distinct_words() {
        let (height, width) = (4usize, 8usize);
        let mut values = Vec::new();
        for channel in 0..3 {
            for y in 0..height {
                for x in 0..width {
                    values.push((channel * 40 + y * 7 + x) as f32);
                }
            }
        }
        let tensor = Tensor::from_shape(&[3, height, width], &values).expect("tensor");
        let value: TValue = tensor.into();
        let frame = frame_from_output(&value).expect("decode");
        assert_eq!(
            (frame.width as usize, frame.height as usize),
            (width, height)
        );
        let words: std::collections::BTreeSet<[u8; 4]> =
            frame.data.as_chunks::<4>().0.iter().copied().collect();
        assert!(words.len() > 1, "gradient collapsed to one word: {words:?}");
        let reds: std::collections::BTreeSet<u8> = frame
            .data
            .as_chunks::<4>()
            .0
            .iter()
            .map(|word| word[2])
            .collect();
        assert!(reds.len() > 1, "red channel is constant: {reds:?}");
    }

    /// On a host with a wgpu adapter the LITE plan must actually take the
    /// wgpu transform, not silently stay on the CPU.
    #[test]
    fn lite_profile_uses_wgpu_when_available() {
        // The checksum golden mutates SOFTISP_TRACT_CPU under this lock;
        // this test must observe the environment without it.
        let _env_lock = BACKEND_ENV_LOCK
            .lock()
            .unwrap_or_else(|poisoned| poisoned.into_inner());
        if tract_wgpu::try_wgpu_context().is_err() {
            eprintln!("no wgpu adapter; skipping the wgpu assertion");
            return;
        }
        let (head, blocks) = profile_blocks(PipelineProfile::LITE, 320, 240);
        let mut engine = TractEngine::new();
        engine.set_normalizes_at_input(true);
        engine.build(head, blocks, None, 21).expect("plan");
        let backend = engine.runtime.lock().unwrap().as_ref().map(|r| r.backend);
        assert!(
            matches!(backend, Some(Backend::Wgpu)),
            "tract did not select the wgpu backend: {backend:?}"
        );
    }

    /// `tract_vk_timing` is driven by `SOFTISP_VK_TIMING` (the marker file is
    /// device-only, so the hermetic test exercises the env-var branch). The
    /// GPU-side logging path itself runs only on device.
    #[cfg(feature = "wgpu")]
    #[test]
    fn vk_timing_follows_env_var() {
        let prior = std::env::var_os("SOFTISP_VK_TIMING");
        std::env::set_var("SOFTISP_VK_TIMING", "1");
        assert!(tract_vk_timing());
        std::env::set_var("SOFTISP_VK_TIMING", "0");
        assert!(!tract_vk_timing());
        match prior {
            Some(value) => std::env::set_var("SOFTISP_VK_TIMING", value),
            None => std::env::remove_var("SOFTISP_VK_TIMING"),
        }
    }

    /// The `(Packed, I32)` arm of `frame_tensor` — the form the FUSED head's
    /// Primitive chain consumes — had never run in a test; this is its first
    /// runtime exercise. Plane 0 must be the low u16 (even columns), plane 1
    /// the high u16 (odd columns), widened to i32 in `[1, 2, H, W/2]`
    /// row-major: the exact tensor `raw_input_packed` and the Primitive
    /// `isp_unpack32_blc` boundary declare.
    #[test]
    fn packed_frame_tensor_splits_u16_pairs_into_lanes() {
        // 4x2 RAW16, values 0..7 row-major: rows are [0,1,2,3] and [4,5,6,7].
        let buf: Vec<u8> = (0..8u16).flat_map(|v| v.to_le_bytes()).collect();
        let params = ProcessParams::new(4, 2, &buf);
        let tensor = frame_tensor(FrameLayout::Packed, DatumType::I32, &params).expect("tensor");
        let tensor: &Tensor = &tensor;
        assert_eq!(tensor.shape().to_vec(), vec![1, 2, 2, 2]);
        let values = tensor.view().as_slice::<i32>().expect("i32 values");
        // Plane 0: even columns, row-major.  Plane 1: odd columns, row-major.
        assert_eq!(&values[..4], &[0, 2, 4, 6]);
        assert_eq!(&values[4..], &[1, 3, 5, 7]);
    }

    /// The `(Verbatim, I32)` arm of `frame_tensor` — the form the gpu_split
    /// head consumes: one `copy_from_slice` of identical bytes into an owned
    /// `[1, 1, H, W/2]` I32 tensor, no per-sample loop, no lane split.
    ///
    /// 4x2 RAW16, values 0..7 row-major: rows are [0,1,2,3] and [4,5,6,7].
    /// Packed two u16 per int32 word (low = even pixel, high = odd pixel):
    ///   word0 = 0 | (1<<16) = 65536
    ///   word1 = 2 | (3<<16) = 196610
    ///   word2 = 4 | (5<<16) = 327684
    ///   word3 = 6 | (7<<16) = 458758
    #[test]
    fn verbatim_frame_tensor_copies_packed_i32_words() {
        let buf: Vec<u8> = (0..8u16).flat_map(|v| v.to_le_bytes()).collect();
        let params = ProcessParams::new(4, 2, &buf);
        let tensor = frame_tensor(FrameLayout::Verbatim, DatumType::I32, &params).expect("tensor");
        let tensor: &Tensor = &tensor;
        assert_eq!(tensor.shape().to_vec(), vec![1, 1, 2, 2]);
        assert_eq!(tensor.datum_type(), DatumType::I32);
        let values = tensor.view().as_slice::<i32>().expect("i32 values");
        assert_eq!(values, &[65536, 196610, 327684, 458758]);
    }

    /// The verbatim arm rejects a buffer shorter than H*W/2*4 bytes.
    #[test]
    fn verbatim_frame_tensor_rejects_short_buffer() {
        // 4x2 needs 4 words * 4 bytes = 16 bytes; give it only 8.
        let buf = [0u8; 8];
        let params = ProcessParams::new(4, 2, &buf);
        assert!(
            frame_tensor(FrameLayout::Verbatim, DatumType::I32, &params).is_err(),
            "short buffer must be rejected"
        );
    }

    /// Unknown layout/datum combos stay rejected; `(Verbatim, I32)` is the
    /// only new acceptance, not a widening of the error arm.
    #[test]
    fn frame_tensor_rejects_unknown_layout_datum_combos() {
        let buf = [0u8; 16];
        let params = ProcessParams::new(4, 2, &buf);
        for (layout, datum) in [
            (FrameLayout::Planar, DatumType::I32),
            (FrameLayout::Packed, DatumType::F32),
            (FrameLayout::Planar, DatumType::U8),
            (FrameLayout::Verbatim, DatumType::F32),
            (FrameLayout::Verbatim, DatumType::I16),
        ] {
            assert!(
                frame_tensor(layout, datum, &params).is_err(),
                "{datum:?} {layout:?} must stay unsupported"
            );
        }
    }

    /// The unified zero-copy consumer at the tensor seam: a `Host`-backed
    /// `IspIoBuffer` — a memfd over the identical bytes (the flat fd-only
    /// handle; the `Ptr` borrow path is gone, external buffers are
    /// memfd-ified at the boundary) — must produce the byte-identical tensor
    /// of the legacy `p.buf` path: same shape, same values — through both
    /// accepted `(Verbatim|Packed, I32)` arms, while `None` stays the legacy
    /// path and `Device` is the documented B2b stub (rejected, never
    /// silently copied).
    ///
    /// Gated to linux/android: the fd-based host path reads the memfd through
    /// `/proc/self/fd`, which only exists there.
    #[test]
    #[cfg(any(target_os = "linux", target_os = "android"))]
    fn host_io_frame_tensor_is_byte_identical_to_the_legacy_path() {
        // 4x2 RAW16, values 0..7 row-major (the verbatim-test frame).
        let buf: Vec<u8> = (0..8u16).flat_map(|v| v.to_le_bytes()).collect();
        let params = ProcessParams::new(4, 2, &buf);
        let io = IspIoBuffer::memfd(&buf, IoLayout::default()).expect("memfd");
        for layout in [FrameLayout::Verbatim, FrameLayout::Packed] {
            let legacy = frame_tensor(layout, DatumType::I32, &params).expect("legacy tensor");
            let via_io =
                frame_tensor_io(layout, DatumType::I32, &params, Some(&io)).expect("io tensor");
            let legacy: &Tensor = &legacy;
            let via_io: &Tensor = &via_io;
            assert_eq!(
                legacy.shape().to_vec(),
                via_io.shape().to_vec(),
                "{layout:?} shape drifted between the legacy and io paths"
            );
            assert_eq!(
                legacy.view().as_slice::<i32>().expect("i32 values"),
                via_io.view().as_slice::<i32>().expect("i32 values"),
                "{layout:?} values drifted between the legacy and io paths"
            );
        }
        // None is the legacy path by construction.
        let legacy = frame_tensor(FrameLayout::Verbatim, DatumType::I32, &params).expect("legacy");
        let via_none = frame_tensor_io(FrameLayout::Verbatim, DatumType::I32, &params, None)
            .expect("none tensor");
        let legacy: &Tensor = &legacy;
        let via_none: &Tensor = &via_none;
        assert_eq!(
            legacy.view().as_slice::<i32>().expect("i32 values"),
            via_none.view().as_slice::<i32>().expect("i32 values"),
            "None input_io must stay the legacy path"
        );
        // Device backing: the B2b stub rejects instead of silently copying.
        let device_io = IspIoBuffer {
            backing: IoBacking::Device,
            ..io
        };
        assert!(
            frame_tensor_io(
                FrameLayout::Verbatim,
                DatumType::I32,
                &params,
                Some(&device_io)
            )
            .is_err(),
            "Device-backed io must stay a stub until B2b"
        );
    }

    /// A `Host` memfd whose `layout.stride` pads the rows must produce the
    /// same tensor as the legacy tightly packed path: the padding is skipped,
    /// not consumed as pixel data. Both the verbatim and packed arms route
    /// through the same row repack.
    #[test]
    #[cfg(any(target_os = "linux", target_os = "android"))]
    fn host_io_padded_stride_is_repacked_to_the_legacy_tensor() {
        let width = 4u32;
        let height = 2u32;
        let row_bytes = width as usize * 2; // 8 B per RAW16 row
        let stride = row_bytes + 8; // 8 B of padding per row (0xFF sentinel)
                                    // Row-major RAW16 data rows; each padded row is `row_bytes` of data
                                    // followed by sentinel padding.
        let mut padded = vec![0xFFu8; stride * height as usize];
        let mut tight = Vec::new();
        for y in 0..height as usize {
            let base: Vec<u8> = (0..width as usize)
                .flat_map(|x| ((y * width as usize + x) as u16).to_le_bytes())
                .collect();
            tight.extend_from_slice(&base);
            padded[y * stride..y * stride + row_bytes].copy_from_slice(&base);
        }
        // A helper fn, not a closure: the closure form cannot express the
        // input-tied output lifetime (`ProcessParams<'a>`).
        fn params<'a>(w: u32, h: u32, buf: &'a [u8]) -> ProcessParams<'a> {
            ProcessParams::new(w, h, buf)
        }
        // The legacy path reads the tight buffer directly.
        for layout in [FrameLayout::Verbatim, FrameLayout::Packed] {
            let legacy = frame_tensor(layout, DatumType::I32, &params(width, height, &tight))
                .expect("legacy tensor");
            let io = IspIoBuffer::memfd(
                &padded,
                IoLayout {
                    stride: stride as u32,
                    ..Default::default()
                },
            )
            .expect("memfd");
            let via_io = frame_tensor_io(
                layout,
                DatumType::I32,
                &params(width, height, &tight),
                Some(&io),
            )
            .expect("io tensor");
            let legacy: &Tensor = &legacy;
            let via_io: &Tensor = &via_io;
            assert_eq!(
                legacy.shape().to_vec(),
                via_io.shape().to_vec(),
                "{layout:?} shape drifted between legacy and padded-stride io paths"
            );
            assert_eq!(
                legacy.view().as_slice::<i32>().expect("i32 values"),
                via_io.view().as_slice::<i32>().expect("i32 values"),
                "{layout:?} padded-stride io must match the legacy tight tensor"
            );
        }
    }

    /// A `Host` memfd whose stride is smaller than one RAW16 row cannot hold
    /// a row and is rejected instead of being read as tightly packed.
    #[test]
    #[cfg(any(target_os = "linux", target_os = "android"))]
    fn host_io_stride_below_one_row_is_rejected() {
        let width = 4u32;
        let height = 2u32;
        let stride: u32 = 4; // smaller than one 8 B RAW16 row
        let padded = vec![0u8; stride as usize * height as usize]; // 8 bytes backs the handle
        let params = ProcessParams::new(width, height, &padded);
        let io = IspIoBuffer::memfd(
            &padded,
            IoLayout {
                stride,
                ..Default::default()
            },
        )
        .expect("memfd");
        for layout in [FrameLayout::Verbatim, FrameLayout::Packed] {
            assert!(
                frame_tensor_io(layout, DatumType::I32, &params, Some(&io)).is_err(),
                "{layout:?} a sub-row stride must be rejected"
            );
        }
    }

    #[test]
    fn device_input_spec_only_admits_verbatim_heads() {
        assert_eq!(
            device_input_spec(FrameLayout::Verbatim, DatumType::I32, 8, 2),
            Some(DeviceInputSpec {
                datum: DatumType::I32,
                shape: [1, 1, 2, 4]
            })
        );
        assert_eq!(
            device_input_spec(FrameLayout::Planar, DatumType::I16, 8, 2),
            Some(DeviceInputSpec {
                datum: DatumType::I16,
                shape: [1, 1, 2, 8]
            })
        );
        // Host transforms (F32 widening, lane split) have no device form.
        assert_eq!(
            device_input_spec(FrameLayout::Planar, DatumType::F32, 8, 2),
            None
        );
        assert_eq!(
            device_input_spec(FrameLayout::Packed, DatumType::I32, 8, 2),
            None
        );
        // An odd width has no exact packed-word shape.
        assert_eq!(
            device_input_spec(FrameLayout::Verbatim, DatumType::I32, 7, 2),
            None
        );
    }

    #[test]
    fn device_input_extent_never_clips_the_last_row() {
        // Tight: stride 0 and stride == one row are the same extent.
        let tight = device_input_extent(0, 8, 3).unwrap();
        assert_eq!(
            tight,
            DeviceInputExtent {
                row_bytes: 16,
                stride: 16,
                needed: 48,
                tight: true
            }
        );
        assert_eq!(device_input_extent(16, 8, 3).unwrap(), tight);
        // Padded: 24 B rows, but the last row is 16 B (never a full stride).
        assert_eq!(
            device_input_extent(24, 8, 3).unwrap(),
            DeviceInputExtent {
                row_bytes: 16,
                stride: 24,
                needed: 64,
                tight: false
            }
        );
        // One row needs exactly one row.
        assert_eq!(device_input_extent(24, 8, 1).unwrap().needed, 16);
        // A stride below one row cannot hold a row.
        assert!(device_input_extent(8, 8, 3).is_err());
    }

    #[test]
    fn device_input_rung_prefers_import_then_host_copy_then_reject() {
        let tight = DeviceInputCaps {
            import: true,
            tight: true,
            host_readable: false,
        };
        assert_eq!(
            select_device_input_rung(tight),
            DeviceInputRung::ImportDirect
        );
        assert_eq!(
            select_device_input_rung(DeviceInputCaps {
                tight: false,
                ..tight
            }),
            DeviceInputRung::ImportRepack
        );
        // Import wins over a host-readable handle.
        assert_eq!(
            select_device_input_rung(DeviceInputCaps {
                host_readable: true,
                ..tight
            }),
            DeviceInputRung::ImportDirect
        );
        // No import but host-readable: the copy fallback.
        let copy = DeviceInputCaps {
            import: false,
            tight: true,
            host_readable: true,
        };
        assert_eq!(select_device_input_rung(copy), DeviceInputRung::HostCopy);
        // Nothing can read it: reject (padded rows do not change that).
        let reject = DeviceInputCaps {
            import: false,
            tight: true,
            host_readable: false,
        };
        assert_eq!(select_device_input_rung(reject), DeviceInputRung::Reject);
        assert_eq!(
            select_device_input_rung(DeviceInputCaps {
                tight: false,
                ..reject
            }),
            DeviceInputRung::Reject
        );
    }

    /// The Device arm validates the layout and extent before rejecting, so a
    /// handle that cannot hold its rows is an invalid-input error while a
    /// well-formed handle with no import is "unsupported".
    #[test]
    fn device_io_arm_validates_extent_then_rejects_without_import() {
        let width = 4u32;
        let height = 2u32;
        let row_bytes = width as usize * 2;
        let empty: [u8; 0] = [];
        let params = ProcessParams::new(width, height, &empty);
        let handle = |stride: u32, len: usize| IspIoBuffer {
            fd: 0,
            len,
            layout: IoLayout {
                width,
                height,
                stride,
                format: FrameFormat::RawSensor,
            },
            backing: IoBacking::Device,
            ..Default::default()
        };
        // Well-formed tight handle: no import available -> Unsupported.
        let tight = handle(0, row_bytes * height as usize);
        let error = frame_tensor_io(FrameLayout::Verbatim, DatumType::I32, &params, Some(&tight))
            .err()
            .expect("no device import yet");
        assert!(matches!(&error, IspError::Unsupported(_)), "{error:?}");
        // Padded but fully backed: still Unsupported (a repack rung would be needed).
        let padded = handle(row_bytes as u32 + 8, row_bytes * height as usize + 8);
        assert!(matches!(
            frame_tensor_io(
                FrameLayout::Verbatim,
                DatumType::I32,
                &params,
                Some(&padded)
            ),
            Err(IspError::Unsupported(_))
        ));
        // A handle shorter than its last row: InvalidInput, not Unsupported.
        let short = handle(0, row_bytes * height as usize - 1);
        assert!(matches!(
            frame_tensor_io(FrameLayout::Verbatim, DatumType::I32, &params, Some(&short)),
            Err(IspError::InvalidInput(_))
        ));
        // A sub-row stride: InvalidInput.
        let sheared = handle(4, row_bytes * height as usize);
        assert!(matches!(
            frame_tensor_io(
                FrameLayout::Verbatim,
                DatumType::I32,
                &params,
                Some(&sheared)
            ),
            Err(IspError::InvalidInput(_))
        ));
        // A layout with no device tensor form: Unsupported.
        let f32_io = handle(0, row_bytes * height as usize);
        assert!(matches!(
            frame_tensor_io(FrameLayout::Planar, DatumType::F32, &params, Some(&f32_io)),
            Err(IspError::Unsupported(_))
        ));
    }

    #[test]
    fn fused_profile_processes_a_frame() {
        processes_a_frame(PipelineProfile::FUSED);
    }

    /// The fixed RAW16 frame for the LSC differ test: a diagonal ramp spanning
    /// the full u16 range, so the post-head frame covers [0, 1] when the white
    /// level is the u16 maximum (the head divides by the bound `max_val`) and
    /// the radial LSC gain (corner ~1.33x at strength 0.5) moves display
    /// bytes whether the tone stage stays bound or is folded into the plan by
    /// the pin fallback.
    fn lsc_diff_frame(width: usize, height: usize) -> Vec<u8> {
        let span = (width + height - 2).max(1);
        (0..width * height)
            .flat_map(|i| {
                let (x, y) = (i % width, i / width);
                let v = (65535 * (x + y)) / span;
                (v as u16).to_le_bytes()
            })
            .collect()
    }

    /// End-to-end LSC coverage: one fixed frame through the FUSED plan twice,
    /// with the controller's `lsc_strength` set to 0.0 (the in-graph map is the
    /// bit-exact identity) and then 0.5 (the radial map), and the display bytes
    /// must differ. This is the runtime counterpart of the build-time binding
    /// check in `lsc_strength_and_dead_gain_map_resolve_at_build`: it proves
    /// the per-frame controller read in `infer()` reaches the plan. The CPU
    /// plan is forced so a difference can only come from the strength binding,
    /// not from GPU reduction nondeterminism.
    #[test]
    fn fused_profile_lsc_strength_moves_the_display() {
        let _cpu = CpuPlanGuard::new();

        let (width, height) = (320u32, 240u32);
        let (head, blocks) = profile_blocks(PipelineProfile::FUSED, width, height);
        let mut engine = TractEngine::new();
        engine.set_normalizes_at_input(true);
        // Keep the two frames' parameter bindings identical so the byte
        // difference is attributable to the LSC strength alone.
        engine.set_stats_enabled(false);
        engine.build(head, blocks, None, 21).expect("plan");

        let buf = lsc_diff_frame(width as usize, height as usize);
        let mut params = ProcessParams::new(width, height, &buf);
        params.sensor_max = 65535.0;
        params.bayer_pattern = 2;
        params.target_width = width / 2;
        params.target_height = height / 2;
        params.output_format = OutputFormat::PackedRgb;

        engine.controller().lock().unwrap().lsc_strength = 0.0;
        let identity = engine.process(&params).expect("identity frame");
        assert!(!identity.data.is_empty(), "no display bytes");
        assert!(
            identity.data.iter().any(|&byte| byte != 0),
            "the display frame is all black"
        );

        engine.controller().lock().unwrap().lsc_strength = 0.5;
        let shaded = engine.process(&params).expect("shaded frame");
        assert_ne!(
            shaded.data, identity.data,
            "LSC strength 0.5 produced the same display bytes as 0.0: the \
             strength binding is frozen into the plan (the pin_inputs \
             fallback may have folded the input — LITE precedent)"
        );
    }

    /// Golden checksum of the fixed-input LITE run below, captured from the
    /// first verification run (aarch64 + tract 0.23.11) and re-filled when
    /// `pin_until_typed` stopped pinning image parameters (only geometry is
    /// pinned now, so the CCM/tone/white-level bindings reach the plan).
    /// Re-filled again for the PackedRgb pack fix: the per-channel `Floor`
    /// before the weighted sum removed the fractional-bleed corruption that
    /// had been pinned here (noisy B/G bytes, mean ~147), so the display now
    /// carries the true quantized tone values (mean ~189.7).
    /// Device- and version-pinned by construction: a tract bump or a
    /// CPU-feature change may legitimately re-fail it — that is the intended
    /// re-validation. P2h step 5
    /// (`docs/architecture/ENGINE_COMMON_ANALYSIS.md` §4-§5)
    /// migrates tract onto the shared param folding — this constant turns any
    /// fold-math drift into a failing golden instead of a silent output
    /// change. See the test's range derivation for what this chain's plan
    /// actually applies.
    const GOLDEN_CHECKSUM: u64 = 0x29d5_e7f9_d85f_f925;

    /// The fixed RAW16 frame: diagonal two-value stripes `((x + 2y) % 4 < 2)`.
    ///
    /// A pure function of the pixel coordinates — no randomness, no
    /// timestamps. Exactly half the samples are full scale (every row of 320
    /// columns carries 160 of them for either parity of `y`), and every 2x2
    /// CFA quad is `[1,1,0,0]` or `[0,0,1,1]`, so all four Bayer planes stay
    /// 50% ones and the demosaic has real interpolation work on every quad.
    /// The two levels are `0` and `sensor_max` (1023): real RAW16 counts, so
    /// the head's `Div(max_val)` is exercised with the real white level.
    ///
    /// Samples are packed two u16 pixels per int32 word (low 16 bits = even
    /// pixel, high 16 bits = odd pixel), matching the gpu_split head's
    /// `[1,1,H,W/2]` verbatim input. The split is value-identical:
    /// `(w & 0xFFFF) as f32 == (u16 as f32)` for 10/12-bit data, so the
    /// golden checksum should be unchanged by the packed boundary.
    fn golden_raw_frame(width: usize, height: usize) -> Vec<u8> {
        let samples: Vec<u16> = (0..width * height)
            .map(|i| {
                let (x, y) = (i % width, i / width);
                u16::from((x + 2 * y) % 4 < 2) * 1023
            })
            .collect();
        samples
            .as_chunks::<2>()
            .0
            .iter()
            .flat_map(|pair| {
                let word = (pair[0] as u32) | ((pair[1] as u32) << 16);
                word.to_le_bytes()
            })
            .collect()
    }

    /// The fixed parameter set for the golden run: every value explicit, so
    /// the golden cannot drift when a block default or the controller moves.
    ///
    /// The overrides write BLC, the CCM matrix, the Bayer WB gains and the
    /// tone contrast/brightness/inverse-gamma. LITE's geometry Resize still
    /// breaks tract's type analysis, but the fallback pins only the geometry
    /// input(s) needed for shapes (see `pin_until_typed`), so the image
    /// parameters stay live and these bindings reach the picture.
    ///
    /// Inert by construction regardless: the Bayer WB gains (identity gains
    /// make BayerWbBlock emit an Identity passthrough that declares no graph
    /// input), `isp_params` (tract ignores it today), plus `analog_gain`,
    /// `bayer_pattern` (baked into the DemosaicBlock constructor), tone
    /// `saturation` (`use_saturation: false`), `target_width`/`output_format`
    /// (the engine ignores both) and `timestamp_ns` (frame metadata only).
    fn golden_params(buf: &[u8], width: u32, height: u32) -> ProcessParams<'_> {
        let mut params = ProcessParams::new(width, height, buf);
        params.sensor_max = 1023.0;
        params.bayer_pattern = 2;
        params.target_width = width / 2;
        params.target_height = height / 2;
        params.output_format = OutputFormat::PackedRgb;
        params.blc_values = Some([0.0, 0.0, 0.0, 0.0]);
        params.bayer_gains = Some([1.0, 1.0, 1.0, 1.0]);
        // Identity-ish: unit row sums keep the mean stable, the small
        // cross-terms keep the matrix live (an exact identity would hide a
        // dropped or transposed binding).
        params.ccm_matrix = Some([1.1, -0.05, -0.05, -0.05, 1.1, -0.05, -0.05, -0.05, 1.1]);
        params.tone_params = ToneParams {
            contrast: 1.2,
            brightness: 0.05,
            gamma: 2.2,
            shadow_lift: 0.0,
            highlight_roll: 0.0,
            sharpness: 1.0,
            saturation: 1.0,
        };
        params.analog_gain = 1.0;
        params.timestamp_ns = 0;
        params.isp_params = Some(IspParams::identity());
        params
    }

    /// FNV-1a (64-bit) over the display bytes: dependency-free, and every
    /// byte the plan produced feeds the hash.
    fn fnv1a_64(bytes: &[u8]) -> u64 {
        let mut hash: u64 = 0xcbf2_9ce4_8422_2325;
        for &byte in bytes {
            hash ^= u64::from(byte);
            hash = hash.wrapping_mul(0x0000_0100_0000_01b3);
        }
        hash
    }

    /// (mean, min, max) over the colour bytes of the packed display: the B,
    /// G and R of every BGRA word. The alpha byte is the constant 255 the
    /// pack stage adds after the INT32 cast; it carries no image information.
    fn color_byte_summary(bytes: &[u8]) -> (f64, u8, u8) {
        let mut sum = 0u64;
        let mut count = 0u64;
        let mut min = u8::MAX;
        let mut max = 0u8;
        for word in bytes.as_chunks::<4>().0 {
            for &byte in &word[..3] {
                sum += u64::from(byte);
                count += 1;
                min = min.min(byte);
                max = max.max(byte);
            }
        }
        assert!(count > 0, "no display bytes to summarize");
        (sum as f64 / count as f64, min, max)
    }

    /// The P2h step-5 safety net (`docs/architecture/ENGINE_COMMON_ANALYSIS.md`
    /// §4-§5): one fixed RAW16 frame through the LITE plan, checksummed. The
    /// existing LITE test only asserts non-black/non-constant — too weak to
    /// catch fold-math drift when tract opts into the shared folding — so
    /// this pins the exact output bytes with FNV-1a plus mean/min/max sanity
    /// bounds, and guards determinism by processing the same input twice on
    /// one engine.
    ///
    /// Hermetic: the CPU plan is forced (`SOFTISP_TRACT_CPU=1`, serialized by
    /// [`CpuPlanGuard`]) so the checksum does not depend on a GPU; no device,
    /// network or timestamp anywhere in the input.
    #[test]
    fn lite_profile_fixed_input_matches_the_golden_checksum() {
        let _cpu = CpuPlanGuard::new();

        let (width, height) = (320u32, 240u32);
        let (head, blocks) = profile_blocks(PipelineProfile::LITE, width, height);
        let mut engine = TractEngine::new();
        engine.set_normalizes_at_input(true);
        // The golden anchors the plan's math, not the 3A loop: with stats
        // feedback on, the second frame legitimately differs from the first
        // because the controller has moved.
        engine.set_stats_enabled(false);
        engine.build(head, blocks, None, 21).expect("plan");
        let backend = engine.runtime.lock().unwrap().as_ref().map(|r| r.backend);
        assert_eq!(
            backend,
            Some(Backend::Cpu),
            "the golden must run on the forced CPU plan, got {backend:?}"
        );

        // Determinism guard: one engine, one input, two runs. The controller
        // and the plan are both stateless between frames on this chain (no
        // stats feed, no gain maps), so any difference is drift.
        let buf = golden_raw_frame(width as usize, height as usize);
        let params = golden_params(&buf, width, height);
        let first = engine.process(&params).expect("first frame");
        let second = engine.process(&params).expect("second frame");
        let checksum = fnv1a_64(&first.data);
        let second_checksum = fnv1a_64(&second.data);
        assert_eq!(
            second_checksum, checksum,
            "the same engine produced different bytes for the same input"
        );

        // The CFA/demosaic pair halves both edges: 320x240 in, 160x120 packed
        // BGRA words out (4 bytes per pixel).
        assert_eq!(
            (first.width, first.height),
            (160, 120),
            "display geometry drifted"
        );
        assert_eq!(first.data.len(), 4 * 160 * 120, "display byte count");

        // Range derivation — from the OBSERVED plan behavior, not the
        // intended bindings: LITE carries a geometry Resize, so tract's type
        // analysis fails; `pin_until_typed` pins only the geometry input(s)
        // needed for shapes, so the image parameters stay live. Observed with
        // those bindings after the PackedRgb per-channel-floor pack fix:
        // mean ~189.7, min 65, max 255. The pre-fix pack averaged ~147 only
        // because its noisy B/G bytes (the fractional-bleed corruption) dragged
        // the mean toward the middle of the range; the fix restores the true
        // quantized tone values. This stripe input's tone G plane is
        // near-constant, which lifts the corrected mean above the old band.
        // Step 5 must not assume tone/WB are policed on this chain; the
        // checksum pins whatever bindings survive.
        let (mean, min, max) = color_byte_summary(&first.data);
        eprintln!("golden run: checksum {checksum:#018x} mean {mean:.2} min {min} max {max}");
        assert!(
            (170.0..=210.0).contains(&mean),
            "mean display byte {mean:.2} outside the expected band"
        );
        assert!(
            (0..=100).contains(&min),
            "min display byte {min} outside the expected band"
        );
        assert!(
            (180..=255).contains(&max),
            "max display byte {max} outside the expected band"
        );
        assert!(min < max, "the display collapsed to a constant");

        assert_eq!(
            checksum, GOLDEN_CHECKSUM,
            "golden mismatch: actual {checksum:#018x} — if the plan changed \
             legitimately (tract bump, fold fix), re-fill the constant from \
             this run"
        );
    }

    /// End-to-end byte identity of the unified consumer: the same fixed
    /// golden frame through `process` (legacy) and `process_with_io` with a
    /// `Host`-backed `IspIoBuffer` — a memfd over the identical bytes (the
    /// flat fd-only handle; the `Ptr` borrow path is gone, external buffers
    /// are memfd-ified at the boundary) — must return identical display
    /// data, and the io path must reproduce the golden checksum — the
    /// canary cannot move through the new seam. The empty-`io` call is the
    /// legacy path by construction, and a `Some` `io.output` is rejected
    /// rather than silently ignored.
    ///
    /// Hermetic like the golden: CPU plan forced (`CpuPlanGuard`), stats off
    /// so the controller cannot move between the two frames. Gated to
    /// linux/android: the fd-based host path reads the memfd through
    /// `/proc/self/fd`, which only exists there.
    #[test]
    #[cfg(any(target_os = "linux", target_os = "android"))]
    fn host_io_process_matches_process_byte_for_byte() {
        let _cpu = CpuPlanGuard::new();

        let (width, height) = (320u32, 240u32);
        let (head, blocks) = profile_blocks(PipelineProfile::LITE, width, height);
        let mut engine = TractEngine::new();
        engine.set_normalizes_at_input(true);
        engine.set_stats_enabled(false);
        engine.build(head, blocks, None, 21).expect("plan");

        let buf = golden_raw_frame(width as usize, height as usize);
        let params = golden_params(&buf, width, height);
        let legacy = engine.process(&params).expect("legacy frame");
        let io = IspIoBuffer::memfd(
            &buf,
            IoLayout {
                width,
                height,
                stride: width * 2,
                format: FrameFormat::RawSensor,
            },
        )
        .expect("memfd");
        let via_io = engine
            .process_with_io(
                &params,
                &IspIo {
                    input: Some(io),
                    output: None,
                },
            )
            .expect("io frame");
        assert_eq!(
            legacy.data, via_io.data,
            "Host-backed io changed the display bytes"
        );
        assert_eq!(
            (legacy.width, legacy.height),
            (via_io.width, via_io.height),
            "io path drifted the display geometry"
        );
        assert_eq!(
            fnv1a_64(&via_io.data),
            GOLDEN_CHECKSUM,
            "the io path must reproduce the golden checksum exactly"
        );
        // The empty-io call is the legacy path by construction.
        let via_none = engine
            .process_with_io(&params, &IspIo::default())
            .expect("empty io frame");
        assert_eq!(legacy.data, via_none.data);
        // A Some output handle is rejected, never silently ignored.
        assert!(
            engine
                .process_with_io(
                    &params,
                    &IspIo {
                        input: None,
                        output: Some(io),
                    }
                )
                .is_err(),
            "Some(io.output) must be rejected until Phase 3"
        );
    }

    /// The speckle guard must fire on per-pixel noise (the device's chroma
    /// speckle signature: a healthy per-channel mean with white neighbour
    /// deltas) and stay silent on smooth ramps, whose roughness is orders of
    /// magnitude below their std.
    #[test]
    fn speckle_guard_fires_on_noise_and_passes_ramps() {
        let pixels = 64usize * 32;
        let mut smooth = Vec::with_capacity(pixels * 4);
        let mut noise = Vec::with_capacity(pixels * 4);
        let mut state = 0x2545_f491_4f6c_dd1d_u64;
        for i in 0..pixels {
            let ramp = (255 * i) / (pixels - 1);
            for channel in 0..3 {
                smooth.push(((ramp + channel * 40) % 256) as u8);
                state = state
                    .wrapping_mul(6364136223846793005)
                    .wrapping_add(1442695040888963407);
                noise.push((state >> 33) as u8);
            }
            smooth.push(255);
            noise.push(255);
        }
        let smooth_stats = display_channel_stats(&smooth);
        assert!(
            smooth_stats.iter().all(|s| !s.is_speckle()),
            "a full-range ramp is not speckle: {smooth_stats:?}"
        );
        let noise_stats = display_channel_stats(&noise);
        assert!(
            noise_stats[..3].iter().all(|s| s.is_speckle()),
            "uniform noise must be flagged: {noise_stats:?}"
        );
        assert!(
            !noise_stats[3].is_speckle(),
            "the constant alpha channel must stay silent: {:?}",
            noise_stats[3]
        );
    }

    /// Discriminator for the device chroma-speckle corruption (the
    /// `tract: display output carries per-pixel noise` WARN): a smooth RAW
    /// gradient through the LITE PackedRgb plan must stay smooth on every
    /// colour channel.
    ///
    /// The primitive PackedRgb pack used to shift the *fractional* float
    /// channels by their byte weights and truncate once at the Cast, so the R
    /// and G terms' fractional parts (v*255*65536, v*255*256) bled into the
    /// lower bytes — per-pixel noise on exactly the channels the device showed
    /// (R smooth, G/B speckle). A correct plan floors each channel to an
    /// integer byte before shifting (matching `anw/src/wgpu_pack.rs` and the
    /// fused `isp.display_uint32_bgra` shader), which keeps every channel a
    /// smooth ramp and the channels mutually consistent on a neutral input.
    ///
    /// Hermetic: CPU plan forced by [`CpuPlanGuard`], explicit golden-style
    /// parameters, no 3A feedback. The Wgpu plan carries the same graph; it is
    /// covered by `lite_profile_uses_wgpu_when_available` (build) and the
    /// on-device picture.
    #[test]
    fn lite_packed_rgb_smooth_gradient_stays_smooth() {
        let _cpu = CpuPlanGuard::new();

        let (width, height) = (320u32, 240u32);
        let (head, blocks) = profile_blocks(PipelineProfile::LITE, width, height);
        let mut engine = TractEngine::new();
        engine.set_normalizes_at_input(true);
        engine.set_stats_enabled(false);
        engine.build(head, blocks, None, 21).expect("plan");
        let backend = engine.runtime.lock().unwrap().as_ref().map(|r| r.backend);
        assert_eq!(
            backend,
            Some(Backend::Cpu),
            "the discriminator must run on the forced CPU plan, got {backend:?}"
        );

        // Smooth horizontal gradient over the full golden scale (0..1023):
        // every colour channel of a correct plan is a monotonic ramp after
        // gamma, with a neighbour delta far below its spread.
        let buf: Vec<u8> = (0..width as usize * height as usize)
            .flat_map(|i| {
                let x = i % width as usize;
                ((1023 * x / (width as usize - 1)) as u16).to_le_bytes()
            })
            .collect();
        let params = golden_params(&buf, width, height);

        let first = engine.process(&params).expect("first frame");
        let second = engine.process(&params).expect("second frame");
        assert_eq!(
            first.data, second.data,
            "the same engine produced different bytes for the same input"
        );

        let stats = display_channel_stats(&first.data);
        eprintln!("smooth-gradient channel stats: {stats:#?}");
        for (channel, stat) in stats.iter().enumerate().take(3) {
            assert!(
                stat.std > 20.0,
                "channel {channel} is dead (std {:.1}): the plan emitted a near-constant frame",
                stat.std
            );
            assert!(
                stat.rough / stat.std < 0.5,
                "channel {channel} is not smooth (mean {:.1} std {:.1} rough {:.1}): \
                 the device chroma-speckle signature",
                stat.mean,
                stat.std,
                stat.rough
            );
        }
        // Neutral gradient + unit WB gains + row-sum-1 CCM: the three colour
        // channels must stay close; a layout or channel-order bug breaks it.
        let means = [stats[0].mean, stats[1].mean, stats[2].mean];
        let spread = means.iter().fold(f64::MIN, |a, m| a.max(*m))
            - means.iter().fold(f64::MAX, |a, m| a.min(*m));
        assert!(
            spread < 12.0,
            "colour channels disagree on a neutral gradient (means {means:?}, spread {spread:.1})"
        );
    }

    /// Characterization of the LITE PackedRgb plan on the high-contrast
    /// period-3 pattern: pins determinism, the packed-word geometry and a
    /// non-black display. NOT a smoothness test — a binary pattern
    /// legitimately produces mixed values through demosaic interpolation and
    /// a rough ≈ std profile, so the speckle guard does not apply here.
    #[test]
    fn lite_packed_rgb_binary_pattern_is_deterministic() {
        let _cpu = CpuPlanGuard::new();

        let (width, height) = (320u32, 240u32);
        let (head, blocks) = profile_blocks(PipelineProfile::LITE, width, height);
        let mut engine = TractEngine::new();
        engine.set_normalizes_at_input(true);
        engine.set_stats_enabled(false);
        engine.build(head, blocks, None, 21).expect("plan");

        let buf: Vec<u8> = (0..width as usize * height as usize)
            .flat_map(|i| {
                let on = !(i % width as usize).is_multiple_of(3);
                (on as u16).to_le_bytes()
            })
            .collect();
        let params = golden_params(&buf, width, height);

        let frame = engine.process(&params).expect("process");
        let again = engine.process(&params).expect("second process");
        assert_eq!(
            frame.data, again.data,
            "the same engine produced different bytes for the same input"
        );
        // The CFA/demosaic pair halves both edges; the per-pixel pack path
        // emits one BGRA word per display pixel.
        assert_eq!(
            (frame.width, frame.height),
            (width / 2, height / 2),
            "display geometry"
        );
        assert_eq!(
            frame.data.len(),
            4 * (width / 2 * height / 2) as usize,
            "one BGRA word per pixel"
        );
        assert!(
            frame.data.iter().any(|&byte| byte != 0),
            "display frame should not be all black"
        );
    }
}
