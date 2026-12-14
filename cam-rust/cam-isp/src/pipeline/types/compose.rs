//! Graph composition: block fragments to ONNX, from a vec, a chain or
//! auto-wired. Split out of `types/mod.rs`; methods stay on `GraphComposer`.

use super::*;

impl GraphComposer {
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
        for issue in crate::pipeline::validation::validate_chain(pipeline, aux_blocks) {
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
}
