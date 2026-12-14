//! Chain introspection: the linked block list as references or ids.
//! Split out of `pipeline/mod.rs`.

use super::*;

pub(super) fn chain_blocks<'a>(
    head: &'a dyn IspBlock,
    aux: &'a [Box<dyn IspBlock>],
) -> Vec<&'a dyn IspBlock> {
    let mut blocks = Vec::new();
    let mut current = Some(head);
    while let Some(block) = current {
        blocks.push(block);
        current = block.next().map(|next| next.as_ref());
    }
    blocks.extend(aux.iter().map(|block| block.as_ref()));
    blocks
}

pub(super) fn chain_ids(head: &dyn IspBlock, aux: &[Box<dyn IspBlock>]) -> Vec<String> {
    chain_blocks(head, aux)
        .iter()
        .map(|block| block.id().to_string())
        .collect()
}
