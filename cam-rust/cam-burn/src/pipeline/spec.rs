//! Tensor specs and the graph inputs built from them. Split out of
//! `pipeline/mod.rs`.

use super::*;

/// Total number of f32 values in the `isp_params` batched parameter tensor
/// (A3c). Must match the number of `push_*` calls in
/// [`cam_burn::pipeline::runtime::apply_runtime_inputs`].
pub(super) const ISP_PARAMS_LEN: usize = 136;

#[derive(Debug, Clone)]
pub(super) struct TensorSpec {
    pub(super) dims: Vec<i64>,
    pub(super) f32_values: Vec<f32>,
    pub(super) int_values: Vec<i64>,
}

#[derive(Debug, Clone)]
pub(super) struct Inputs {
    canonical_by_key: HashMap<String, String>,
    specs: HashMap<String, TensorSpec>,
}

impl Inputs {
    /// The graph-input specs for `kind`, collected from the chain that will
    /// actually run: the app chain may carry blocks the canonical one does not
    /// (the post-CCM tail downscale, A3a), and a graph composed from that chain
    /// consumes their declared inputs.
    pub(super) fn from_blocks(
        blocks: &[&dyn IspBlock],
        kind: PipelineKind,
        runtime_graph: bool,
    ) -> IspResult<Self> {
        let input_names = kind.inputs();
        let mut canonical_by_key = HashMap::new();
        for name in input_names {
            canonical_by_key.insert(tensor_key(name), (*name).to_string());
        }

        let mut declared = HashMap::new();
        let mut declared_names = HashMap::new();
        let mut defaults = HashMap::new();
        for block in blocks {
            // The runtime graph substitutes the display block with the
            // `PackedRgb` word producer (`packed_display_block`), so the graph
            // it composes consumes the pack chain's `scale_255`/`pack_w` inputs
            // even for a profile whose native display format (Bgra/FloatRgb)
            // declares neither. Collect the substituted display's inputs and
            // defaults so the spec map matches the graph that actually runs —
            // otherwise the first forward fails with "not part of the generated
            // graph" for every non-`PackedRgb` profile. Gated on the feature
            // (not the `runtime_graph` flag): a `RuntimeSession` built directly
            // against `runtime_graph=false` inputs still substitutes.
            #[cfg(feature = "burn-runtime-graph")]
            let packed = crate::pipeline::runtime_graph::packed_display_block(*block);
            #[cfg(feature = "burn-runtime-graph")]
            let (extra_inputs, extra_defaults) = match packed.as_ref() {
                Some(producer) => (producer.extra_inputs(), producer.extra_input_defaults()),
                None => ((*block).extra_inputs(), (*block).extra_input_defaults()),
            };
            #[cfg(not(feature = "burn-runtime-graph"))]
            let (extra_inputs, extra_defaults) =
                ((*block).extra_inputs(), (*block).extra_input_defaults());
            for (name, elem_type, dims) in extra_inputs {
                let key = tensor_key(&name);
                declared_names.insert(key.clone(), name.clone());
                declared.insert(key, (elem_type, dims));
            }
            for (name, bytes) in extra_defaults {
                defaults.insert(tensor_key(&name), bytes);
            }
        }

        let mut specs = HashMap::new();
        let mut unbound = Vec::new();
        let mut stale = Vec::new();
        for name in input_names {
            if *name == kind.frame_input() {
                continue;
            }
            let key = tensor_key(name);
            // `isp_params` is declared by the chain infrastructure (A3c),
            // not by individual blocks. It carries all per-frame ISP
            // parameters packed into one f32 tensor; blocks read slices of
            // it via ONNX `Slice` nodes instead of dedicated graph inputs.
            if key == tensor_key("isp_params") {
                specs.insert(
                    "isp_params".to_string(),
                    TensorSpec {
                        dims: vec![ISP_PARAMS_LEN as i64],
                        f32_values: vec![0.0; ISP_PARAMS_LEN],
                        int_values: Vec::new(),
                    },
                );
                canonical_by_key.insert(key, name.to_string());
                continue;
            }
            let Some((elem_type, dims)) = declared.remove(&key) else {
                // The kind's input list comes from the committed model's
                // metadata, and the chain's blocks no longer declare all of
                // it: the universal `AdaptiveDownscaleBlock` (scales
                // initializer) replaced the `RgbDownscaleBlock` that declared
                // `rgb_downscale_block_sizes`. The IR-IR graph is composed
                // from the chain and validated at run time against its real
                // input list, so the stale entry is simply not consumed there
                // — warn instead of failing the build. The generated model's
                // forward really does ask for it, so that path keeps the hard
                // error.
                stale.push(*name);
                continue;
            };
            if !defaults.contains_key(&key) {
                unbound.push(*name);
            }
            specs.insert(
                (*name).to_string(),
                decode_spec(elem_type, &dims, defaults.get(&key))?,
            );
        }
        if !stale.is_empty() {
            if runtime_graph {
                log::warn!(
                    "Burn {} metadata lists graph inputs the primitive block chain no longer declares (stale generated-model contract; the runtime graph ignores them): {}",
                    kind.label(),
                    stale.join(", ")
                );
            } else {
                return Err(IspError::Unsupported(format!(
                    "Burn {} graph inputs [{}] are not declared by the primitive block chain; the committed model predates the chain — regenerate it under `onnx-import` or run the runtime graph",
                    kind.label(),
                    stale.join(", ")
                )));
            }
        }
        if !unbound.is_empty() {
            // Not fatal: the engine binds these per frame. Naming them at build
            // time is the safety net that turns a later "tensor has no runtime
            // value" into an actionable list.
            if runtime_graph {
                // The IR-IR path is validated against the lowered graph's
                // real input list at run time (`RuntimeSession::run` errors
                // instead of zero-filling), and the LSC gain map is computed
                // in-graph from the strength scalar there.
                log::debug!(
                    "Burn {} graph inputs without a block default (bound at runtime): {}",
                    kind.label(),
                    unbound.join(", ")
                );
            } else {
                log::warn!(
                    "Burn {} graph inputs without a block default (must be bound at runtime): {}",
                    kind.label(),
                    unbound.join(", ")
                );
            }
        }

        // Inputs the chain declares but the generated model's metadata does not
        // list (a display format or stage the committed model was not
        // generated with). Bind them from their block defaults so a graph
        // composed at runtime can consume them too; the generated model simply
        // never asks for them.
        for (key, (elem_type, dims)) in declared {
            let Some(name) = declared_names.remove(&key) else {
                continue;
            };
            if name == kind.frame_input() || specs.contains_key(&name) {
                continue;
            }
            if !defaults.contains_key(&key) {
                // Same stance as the first loop: on the runtime graph an input
                // with no block default is normal (the engine binds it per
                // frame, or it is a dead declaration the lowered graph never
                // consumes). The no-stats FUSED chain is runtime-only, and its
                // `vignetting_lsc/gain_map` is exactly that dead declaration:
                // the in-graph LSC form reads `vignetting_lsc/strength`, which
                // `apply_runtime_inputs` rebinds every frame from the
                // controller. Only the generated-model path needs the loud
                // warning, because there a zero-filled spec would silently
                // become a black frame.
                if runtime_graph {
                    log::debug!(
                        "Burn {} graph input `{name}` has no block default (bound at runtime or unused)",
                        kind.label()
                    );
                } else {
                    log::warn!(
                        "Burn {} graph input `{name}` is declared by the chain but has no default",
                        kind.label()
                    );
                }
            }
            specs.insert(
                name.clone(),
                decode_spec(elem_type, &dims, defaults.get(&key))?,
            );
            canonical_by_key.insert(key, name);
        }

        Ok(Self {
            canonical_by_key,
            specs,
        })
    }

    pub(super) fn spec(&self, name: &str) -> IspResult<&TensorSpec> {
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

    pub(super) fn has(&self, name: &str) -> bool {
        let key = tensor_key(name);
        self.canonical_by_key
            .get(&key)
            .is_some_and(|canonical| self.specs.contains_key(canonical))
    }

    pub(super) fn set_f32(&mut self, name: &str, values: &[f32]) {
        self.set_values(name, values.to_vec(), Vec::new(), None);
    }

    pub(super) fn set_f32_shaped(&mut self, name: &str, values: &[f32], dims: &[i64]) {
        self.set_values(name, values.to_vec(), Vec::new(), Some(dims.to_vec()));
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

    pub(super) fn scalar(&self, name: &str) -> IspResult<f32> {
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

fn tensor_key(name: &str) -> String {
    name.chars()
        .filter(|character| character.is_ascii_alphanumeric())
        .flat_map(|character| character.to_lowercase())
        .collect()
}

pub(super) fn decode_spec(
    elem_type: i64,
    dims: &[i64],
    bytes: Option<&Vec<u8>>,
) -> IspResult<TensorSpec> {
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

pub(super) fn shape<const D: usize>(dims: &[i64], len: usize) -> IspResult<[usize; D]> {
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
