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
use std::sync::{Arc, Mutex};

use cam_isp::controller::IspController;
use cam_isp::engine::{IspEngine, ProcessParams};
use cam_isp::error::{IspError, IspResult};
use cam_isp::pipeline::{BlockOpsetMode, GraphComposer, IspBlock, IspFrame};
use cam_types::frame_bytes::FrameBytes;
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
}

impl FrameLayout {
    /// The layout the head block declares (see `blocks/raw_input.rs`).
    fn of(head: &dyn IspBlock) -> Self {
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

/// Everything `process()` needs, set up by `build()`.
struct Runtime {
    plan: Plan,
    inputs: Vec<Input>,
    layout: FrameLayout,
    frame_datum: DatumType,
    /// Index of the display tensor in the plan's outputs.
    output: usize,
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
        }
    }

    /// Per-frame parameter tensors, as raw little-endian bytes by tensor name.
    ///
    /// The block defaults are already in the graph inputs; these are the
    /// values that only the frame knows (sensor calibration, the controller's
    /// 3A state, tone settings).
    fn overrides(&self, p: &ProcessParams) -> HashMap<String, Vec<u8>> {
        use cam_isp::tensor_names as names;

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

        let mut values: HashMap<String, Vec<u8>> = HashMap::new();
        if self.normalizes_at_input {
            put(
                &mut values,
                names::ISP_WHITE_LEVEL_ALIASES,
                &f32s(&[p.sensor_max]),
            );
        }
        if let Some(blc) = p.blc_values {
            put(&mut values, names::BLC_VALS_ALIASES, &f32s(&blc));
        }
        put(
            &mut values,
            names::BAYER_PATTERN_ALIASES,
            &p.bayer_pattern.to_le_bytes(),
        );
        if let Some(ccm) = p.ccm_matrix {
            put(&mut values, names::ccm_matrix_aliases("ccm"), &f32s(&ccm));
        }
        if let Some(gains) = p.bayer_gains {
            put(&mut values, names::BAYER_WB_GAINS_ALIASES, &f32s(&gains));
        }
        let tone = &p.tone_params;
        if tone.gamma > 0.0 {
            put(
                &mut values,
                names::TONE_INV_GAMMA_ALIASES,
                &f32s(&[1.0 / tone.gamma]),
            );
        }
        put(
            &mut values,
            names::TONE_CONTRAST_ALIASES,
            &f32s(&[tone.contrast]),
        );
        put(
            &mut values,
            names::TONE_BRIGHTNESS_ALIASES,
            &f32s(&[tone.brightness]),
        );
        // Saturation is a per-channel multiply; the same clamp the MNN and
        // Burn engines use keeps a wild controller estimate from inverting
        // the colours.
        put(
            &mut values,
            ["saturation/scale"],
            &f32s(&[tone.saturation.clamp(0.0, 2.0); 3]),
        );

        values
    }

    /// Feed one frame through the plan and return every output, plus the
    /// index of the display tensor.
    fn infer(&self, p: &ProcessParams) -> IspResult<(TVec<TValue>, usize)> {
        // Read the controller before taking the runtime lock: the LSC
        // strength (and the legacy gain maps derived from it) are the only
        // values sourced from it, and keeping the two locks apart leaves no
        // lock-order question for process().
        let lsc_strength = self
            .controller()
            .lock()
            .map(|c| c.get_lsc_strength())
            .unwrap_or(0.0);

        let mut guard = self
            .runtime
            .lock()
            .map_err(|_| IspError::Config("tract runtime mutex poisoned".into()))?;
        let Some(runtime) = guard.as_mut() else {
            return Err(IspError::Config("tract engine not built".into()));
        };

        let overrides = self.overrides(p);
        let mut values: TVec<TValue> = TVec::new();
        for input in &mut runtime.inputs {
            let tensor = match &mut input.param {
                None => frame_tensor(runtime.layout, runtime.frame_datum, p)?,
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
                        tensor_from_bytes(datum, &dims, bytes)?
                    }
                }
            };
            values.push(tensor.into());
        }
        let outputs = runtime
            .plan
            .run(values)
            .map_err(|e| IspError::Onnx(format!("tract run: {e:?}")))?;
        Ok((outputs, runtime.output))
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

        // Parameter tensors: the chain declares them, and each block queues the
        // default it used to bake as a Const initializer.
        let mut defaults: HashMap<String, Vec<u8>> = HashMap::new();
        let mut declared: Vec<(String, i64, Vec<i64>)> = Vec::new();
        for block in &all {
            declared.extend(block.extra_inputs());
            for (name, bytes) in block.extra_input_defaults() {
                defaults.insert(name, bytes);
            }
        }

        let display_name = all
            .iter()
            .find(|block| block.id() == "display")
            .and_then(|block| block.frame_tensor().map(str::to_string));
        let model_bytes = {
            let refs: Vec<&dyn IspBlock> = all.iter().map(|b| b.as_ref()).collect();
            GraphComposer::compose_from_vec(&refs, &[], opset_version)
                .map_err(IspError::Pipeline)?
        };
        drop(all);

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
                // so tract cannot infer their output shape. Retry with every
                // parameter input pinned to its block default: shapes resolve,
                // at the cost of per-frame updates for those tensors.
                log::warn!(
                    "tract: type analysis failed ({error:?}); pinning parameter inputs to their defaults"
                );
                pin_inputs(parsed, &specs)?
                    .into_typed()
                    .map_err(|e| IspError::Onnx(format!("tract parse: {e:?}")))?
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
                                "tract: gain-map input '{name}' ({datum:?} {dims:?}) bound from the controller"
                            );
                            Param {
                                datum,
                                dims,
                                bytes: Vec::new(),
                                strength: false,
                                gain_map: true,
                                gain_cache: None,
                            }
                        }
                    }
                    None => {
                        return Err(IspError::Onnx(format!(
                            "tract: no value for graph input '{name}' \
                             (no block default and the engine cannot bind it)"
                        )))
                    }
                }
            };
            inputs.push(Input {
                name,
                param: Some(param),
            });
        }

        // Every block registers its output, so the plan's output order is
        // not the chain order: find the display tensor by its ONNX label.
        let output = display_name
            .as_ref()
            .and_then(|name| {
                plan.model().outputs.iter().position(|outlet| {
                    plan.model()
                        .outlet_labels
                        .get(outlet)
                        .is_some_and(|label| label == name)
                })
            })
            .unwrap_or(0);
        log::info!(
            "tract: plan ready on {backend:?} ({} inputs, {} outputs, display '{}' at {output})",
            inputs.len(),
            plan.model().outputs.len(),
            display_name.as_deref().unwrap_or("?"),
        );
        let mut runtime = self
            .runtime
            .lock()
            .map_err(|_| IspError::Config("tract runtime mutex poisoned".into()))?;
        *runtime = Some(Runtime {
            plan,
            inputs,
            layout,
            frame_datum,
            output,
            backend,
        });
        Ok(())
    }

    fn process(&self, p: &ProcessParams) -> IspResult<IspFrame> {
        let start = std::time::Instant::now();
        let (outputs, display) = self.infer(p)?;
        let elapsed_ns = start.elapsed().as_nanos() as u64;

        let output = outputs
            .get(display)
            .ok_or_else(|| IspError::Onnx("tract: plan produced no output".into()))?;
        let mut frame = frame_from_output(output)?;
        frame.inference_duration_ns = elapsed_ns;
        frame.timestamp_ns = p.timestamp_ns;
        Ok(frame)
    }
}

/// Give every parameter input its block default as a value fact.
///
/// Used only when tract's type analysis cannot resolve the graph with the
/// parameters as plain inputs. The plan then runs with these values; names the
/// optimizer keeps as inputs are still fed per frame in `process`.
fn pin_inputs(mut model: InferenceModel, specs: &[ParamSpec]) -> IspResult<InferenceModel> {
    let outlets = model.inputs.clone();
    for (ix, outlet) in outlets.iter().enumerate() {
        let name = model.node(outlet.node).name.clone();
        let Some(spec) = specs.iter().find(|spec| spec.name == name) else {
            continue;
        };
        let tensor = tensor_from_bytes(spec.datum, &spec.dims, &spec.bytes).map_err(|error| {
            IspError::Onnx(format!(
                "tract pin {name}: {error} (dims {:?}, {} bytes)",
                spec.dims,
                spec.bytes.len()
            ))
        })?;
        log::info!("tract: pinning input '{name}' to its default");
        model
            .set_input_fact(ix, InferenceFact::from(tensor))
            .map_err(|e| IspError::Onnx(format!("tract pin {name}: {e:?}")))?;
    }
    Ok(model)
}

/// Translate the typed model to the GPU when a wgpu device is available.
///
/// `WgpuTransform` only translates the ops tract-wgpu covers; everything else
/// stays a CPU op in the same plan. So the engine still runs on a host without
/// a usable adapter, and `SOFTISP_TRACT_CPU=1` forces the pure-CPU plan for
/// A/B comparisons.
fn apply_backend(model: TypedModel) -> (TypedModel, Backend) {
    #[cfg(feature = "wgpu")]
    {
        let forced_cpu = std::env::var("SOFTISP_TRACT_CPU")
            .map(|value| value != "0")
            .unwrap_or(false);
        if !forced_cpu {
            match tract_wgpu::try_wgpu_context() {
                Err(error) => {
                    log::warn!("tract: no wgpu device ({error}); running on the CPU");
                }
                Ok(_) => {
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

/// Build the frame input tensor from the raw sensor buffer.
fn frame_tensor(layout: FrameLayout, datum: DatumType, p: &ProcessParams) -> IspResult<Tensor> {
    let width = p.width as usize;
    let height = p.height as usize;
    let samples = width * height;
    if p.buf.len() < samples * 2 {
        return Err(IspError::InvalidInput(format!(
            "tract: frame buffer is {} bytes, need {} for {width}x{height} RAW16",
            p.buf.len(),
            samples * 2
        )));
    }
    let raw: Vec<u16> = p
        .buf
        .as_chunks::<2>()
        .0
        .iter()
        .map(|c| u16::from_le_bytes(*c))
        .collect();

    let tensor = match (layout, datum) {
        (FrameLayout::Planar, DatumType::F32) => {
            let values: Vec<f32> = raw.iter().map(|&s| s as f32).collect();
            Tensor::from_shape(&[1, 1, height, width], &values)
        }
        (FrameLayout::Planar, DatumType::I16) => {
            let values: Vec<i16> = raw.iter().map(|&s| s as i16).collect();
            Tensor::from_shape(&[1, 1, height, width], &values)
        }
        (FrameLayout::Packed, DatumType::I32) => {
            let (even, odd) = split_lanes(&raw, width, height);
            let mut values = even;
            values.extend(odd);
            Tensor::from_shape(&[1, 2, height, width / 2], &values)
        }
        (other_layout, other_datum) => {
            return Err(IspError::Onnx(format!(
                "tract: unsupported frame input {other_datum:?} {other_layout:?}"
            )))
        }
    };
    tensor.map_err(|e| IspError::Onnx(format!("tract: frame tensor: {e}")))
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

#[cfg(test)]
mod tests {
    use super::*;
    use std::sync::MutexGuard;

    use cam_isp::isp_params::IspParams;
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
    use cam_isp::engine::OutputFormat;
    use cam_isp::profile::PipelineProfile;

    /// The app's engine-facing profile setup for the tract backend.
    fn profile_blocks(
        profile: PipelineProfile,
        width: u32,
        height: u32,
    ) -> (Box<dyn IspBlock>, Vec<Box<dyn IspBlock>>) {
        let mut profile = profile;
        profile.force_input16 = true;
        profile.output_format = OutputFormat::PackedRgb;
        let mut blocks = profile.build_blocks(width, height, 2);
        let head = blocks.remove(0);
        let aux = profile.build_aux_blocks(height as i64, width as i64);
        blocks.extend(aux);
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
            .flat_map(|i| (((i % width as usize) % 3 != 0) as u16).to_le_bytes())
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
            let values = engine.overrides(&params);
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

    /// Genuinely unknown layout/datum combinations must stay rejected — the
    /// `(Packed, I32)` arm above is the only new acceptance, not a widening of
    /// the error arm.
    #[test]
    fn frame_tensor_rejects_unknown_layout_datum_combos() {
        let buf = [0u8; 16];
        let params = ProcessParams::new(4, 2, &buf);
        for (layout, datum) in [
            (FrameLayout::Planar, DatumType::I32),
            (FrameLayout::Packed, DatumType::F32),
            (FrameLayout::Planar, DatumType::U8),
        ] {
            assert!(
                frame_tensor(layout, datum, &params).is_err(),
                "{datum:?} {layout:?} must stay unsupported"
            );
        }
    }

    #[test]
    fn fused_profile_processes_a_frame() {
        processes_a_frame(PipelineProfile::FUSED);
    }

    /// The fixed RAW16 frame for the LSC differ test: a diagonal ramp spanning
    /// the full u16 range, so the post-head frame covers [0, 1] (the Primitive
    /// head divides by its own `max_val` default of 65535.0 — the white-level
    /// aliases do not reach it) and the radial LSC gain (corner ~1.33x at
    /// strength 0.5) moves display bytes whether the tone stage stays bound or
    /// is folded into the plan by the pin_inputs fallback.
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
        engine.build(head, blocks, None, 21).expect("plan");

        let buf = lsc_diff_frame(width as usize, height as usize);
        let mut params = ProcessParams::new(width, height, &buf);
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
    /// first verification run (aarch64 + tract 0.23.11). Device- and
    /// version-pinned by construction: a tract bump or a CPU-feature change
    /// may legitimately re-fail it — that is the intended re-validation.
    /// P2h step 5 (`docs/architecture/ENGINE_COMMON_ANALYSIS.md` §4-§5)
    /// migrates tract onto the shared param folding — this constant turns any
    /// fold-math drift into a failing golden instead of a silent output
    /// change. See the test's range derivation for what this chain's plan
    /// actually applies (the pin_inputs fallback folds some bindings).
    const GOLDEN_CHECKSUM: u64 = 0xb8cb_7745_e797_4b25;

    /// The fixed RAW16 frame: diagonal two-value stripes `((x + 2y) % 4 < 2)`.
    ///
    /// A pure function of the pixel coordinates — no randomness, no
    /// timestamps. Exactly half the samples are 1 (every row of 320 columns
    /// carries 160 ones for either parity of `y`), and every 2x2 CFA quad is
    /// `[1,1,0,0]` or `[0,0,1,1]`, so all four Bayer planes stay 50% ones and
    /// the demosaic has real interpolation work on every quad. The values live
    /// in [0,1] on purpose: the LITE head widens RAW16 to FLOAT without
    /// normalizing (the `force_input16` chain has no `NormalizeBlock`), and
    /// the BLC `Clip(0,1)` would collapse any larger counts to a constant.
    fn golden_raw_frame(width: usize, height: usize) -> Vec<u8> {
        (0..width * height)
            .flat_map(|i| {
                let (x, y) = (i % width, i / width);
                u16::from((x + 2 * y) % 4 < 2).to_le_bytes()
            })
            .collect()
    }

    /// The fixed parameter set for the golden run: every value explicit, so
    /// the golden cannot drift when a block default or the controller moves.
    ///
    /// The overrides write BLC, the CCM matrix, the Bayer WB gains and the
    /// tone contrast/brightness/inverse-gamma — but on THIS chain the
    /// pin_inputs fallback (LITE's geometry Resize breaks tract's type
    /// analysis) pins every parameter to its block default, and the optimizer
    /// can fold identity-default chains and drop their inputs: the first
    /// verification run showed the tone stage NOT applied (see the test's
    /// range derivation). The golden anchors the resulting plan, not the
    /// intended bindings.
    ///
    /// Inert by construction regardless: the Bayer WB gains (identity gains
    /// make BayerWbBlock emit an Identity passthrough that declares no graph
    /// input), `sensor_max` (the `force_input16` chain has no block declaring
    /// a white-level alias), `isp_params` (tract ignores it today), plus
    /// `analog_gain`, `bayer_pattern` (baked into the DemosaicBlock
    /// constructor), tone `saturation` (`use_saturation: false`),
    /// `target_width`/`output_format` (the engine ignores both) and
    /// `timestamp_ns` (frame metadata only).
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
        for word in bytes.chunks_exact(4) {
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
        // analysis fails and the pin_inputs fallback pins every parameter to
        // its block default; the optimizer can then fold identity-default
        // chains and drop their inputs. The first verification run showed the
        // tone stage NOT applied (mean 127.5 = 0.5*255 and min 0, versus
        // ~209/~65 with the golden tone bindings live). What the plan does
        // apply: density-1/2 stripes through demosaic/CCM/pack — mean ~0.5*255,
        // min 0 (the binary field reaches black), max 255 (it reaches
        // white). Step 5 must not assume tone/WB are policed on this chain;
        // the checksum pins whatever bindings survive.
        let (mean, min, max) = color_byte_summary(&first.data);
        eprintln!("golden run: checksum {checksum:#018x} mean {mean:.2} min {min} max {max}");
        assert!(
            (80.0..=180.0).contains(&mean),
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
}
