//! Graph wiring: chain walking, link repair, alias resolution, noop
//! elision and fusion. Split out of `types/mod.rs`; the methods stay on
//! `GraphComposer`.

use super::*;

impl GraphComposer {
    /// Walk the main chain starting from head.
    pub(super) fn walk_chain(mut block: &dyn IspBlock) -> Result<Vec<&dyn IspBlock>, String> {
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
    pub(super) fn auto_fuse_pipeline<'a>(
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
}
