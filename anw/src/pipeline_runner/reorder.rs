//! Capture-order reorder window for worker results. Split out of
//! `pipeline_runner.rs`.

use super::*;

/// Sequence-numbered reorder window.
///
/// A worker that finishes second is buffered until its predecessor arrives,
/// so the surface never shows frame N+1 before N.
pub(super) struct ReorderQueue {
    next: u64,
    pending: BTreeMap<u64, Done>,
}

impl ReorderQueue {
    pub(super) fn new() -> Self {
        Self {
            next: 0,
            pending: BTreeMap::new(),
        }
    }

    /// Frames currently held. A growing count means the presenter cannot keep
    /// up with the workers and the camera reader will eventually starve.
    pub(super) fn len(&self) -> usize {
        self.pending.len()
    }

    #[cfg(test)]
    pub(super) fn is_empty(&self) -> bool {
        self.pending.is_empty()
    }

    pub(super) fn push(&mut self, done: Done) {
        self.pending.insert(done.seq, done);
    }

    /// Remove the next frame in capture order, if it has arrived.
    pub(super) fn pop(&mut self) -> Option<Done> {
        let done = self.pending.remove(&self.next)?;
        self.next += 1;
        Some(done)
    }

    pub(super) fn clear(&mut self) {
        self.pending.clear();
    }
}
