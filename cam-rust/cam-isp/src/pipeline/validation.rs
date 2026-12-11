//! Chain validation: every tensor a block reads must be resolvable.
//!
//! A tensor is resolvable when another block produces it, when it is the
//! pipeline head's graph input, or when a block declares it as a runtime input
//! (`IspBlock::extra_inputs`). Anything else becomes an ONNX graph input that
//! no engine knows how to bind - the "missing tensor input" failure this
//! module is meant to catch at build time.
//!
//! Issues carry the offending block's [`BlockKind`] tags so a report names the
//! interface, not only the implementation.

use std::collections::{BTreeMap, HashSet};
use std::fmt;

use super::{BlockKind, IspBlock};

/// What is wrong with one tensor.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum ChainIssueKind {
    /// Nothing produces the tensor, it is not the head input, and no block
    /// declares it as a runtime input.
    NoProducer,
    /// Two blocks claim to produce the same tensor.
    DuplicateProducer,
}

/// One resolvability problem in a block chain.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct ChainIssue {
    /// Block that reads the tensor (or the producers, for a duplicate).
    pub block: String,
    /// Stage interfaces of that block.
    pub kinds: Vec<BlockKind>,
    /// The tensor name.
    pub tensor: String,
    pub kind: ChainIssueKind,
}

impl fmt::Display for ChainIssue {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        let kinds = if self.kinds.is_empty() {
            String::new()
        } else {
            format!(
                " [{}]",
                self.kinds
                    .iter()
                    .map(|kind| kind.name())
                    .collect::<Vec<_>>()
                    .join(", ")
            )
        };
        match self.kind {
            ChainIssueKind::NoProducer => write!(
                f,
                "block `{}`{kinds} reads `{}`, which nothing produces and no block declares as a runtime input",
                self.block, self.tensor
            ),
            ChainIssueKind::DuplicateProducer => write!(
                f,
                "tensor `{}` is produced by more than one block: {}",
                self.tensor, self.block
            ),
        }
    }
}

/// Validate a main chain plus its auxiliary blocks.
///
/// Returns every problem found, sorted by block and tensor, so a caller can
/// log or fail with a stable message. An empty result means every read tensor
/// is produced, is the head input, or is a declared runtime input.
pub fn validate_chain(pipeline: &[&dyn IspBlock], aux: &[&dyn IspBlock]) -> Vec<ChainIssue> {
    let blocks: Vec<&dyn IspBlock> = pipeline.iter().chain(aux.iter()).copied().collect();
    if blocks.is_empty() {
        return Vec::new();
    }

    let mut producers: BTreeMap<String, Vec<String>> = BTreeMap::new();
    let mut alias_producers: BTreeMap<&'static str, Vec<String>> = BTreeMap::new();
    let mut runtime_inputs: HashSet<String> = HashSet::new();
    for block in &blocks {
        for tensor in block.output_tensors() {
            producers
                .entry(tensor)
                .or_default()
                .push(block.id().to_string());
        }
        for alias in block.tensor_aliases() {
            alias_producers
                .entry(alias)
                .or_default()
                .push(block.id().to_string());
        }
        for (name, _, _) in block.extra_inputs() {
            runtime_inputs.insert(name);
        }
    }
    let head_input = pipeline
        .first()
        .and_then(|block| block.graph_input_name())
        .map(str::to_string);

    let mut issues = Vec::new();
    for block in &blocks {
        for tensor in block.input_tensors() {
            if tensor.is_empty() {
                continue;
            }
            let alias_served = alias_producers
                .get(tensor.as_str())
                .is_some_and(|ids| ids.iter().any(|id| id != block.id()));
            if producers.contains_key(&tensor)
                || alias_served
                || head_input.as_deref() == Some(tensor.as_str())
                || runtime_inputs.contains(&tensor)
            {
                continue;
            }
            issues.push(ChainIssue {
                block: block.id().to_string(),
                kinds: block.kinds().to_vec(),
                tensor,
                kind: ChainIssueKind::NoProducer,
            });
        }
    }
    for (tensor, ids) in producers {
        if ids.len() > 1 {
            issues.push(ChainIssue {
                block: ids.join(", "),
                kinds: Vec::new(),
                tensor,
                kind: ChainIssueKind::DuplicateProducer,
            });
        }
    }

    issues.sort_by(|a, b| (&a.block, &a.tensor, a.kind).cmp(&(&b.block, &b.tensor, b.kind)));
    issues
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::blocks::{CcmBlock, RawInputBlock};
    use crate::pipeline::IspBlock;

    #[test]
    fn a_wired_chain_has_no_issues() {
        let mut raw = RawInputBlock::new();
        let mut ccm = CcmBlock::new();
        raw.set_input_source("raw_frame");
        ccm.set_input_source(raw.frame_tensor().expect("raw output"));
        let chain: [&dyn IspBlock; 2] = [&raw, &ccm];
        assert_eq!(validate_chain(&chain, &[]), Vec::new());
    }

    #[test]
    fn a_fused_producer_satisfies_an_alias_consumer() {
        use crate::blocks::DemosaicCcmBlock;

        let mut raw = RawInputBlock::new();
        raw.set_input_source("raw_frame");
        let mut fused = DemosaicCcmBlock::new(0);
        fused.set_input_source(raw.frame_tensor().expect("raw output"));
        let mut ccm = CcmBlock::new();
        ccm.set_input_source("ccm/frame"); // interface alias, not a concrete name
        let chain: [&dyn IspBlock; 3] = [&raw, &fused, &ccm];
        assert_eq!(validate_chain(&chain, &[]), Vec::new());
    }

    #[test]
    fn an_unproduced_tensor_is_reported_with_its_kinds() {
        let mut ccm = CcmBlock::new();
        ccm.set_input_source("nowhere/out");
        let chain: [&dyn IspBlock; 1] = [&ccm];
        let issues = validate_chain(&chain, &[]);
        assert!(issues.iter().any(|issue| {
            issue.tensor == "nowhere/out"
                && issue.kind == ChainIssueKind::NoProducer
                && issue.kinds.contains(&BlockKind::Ccm)
        }));
    }
}
