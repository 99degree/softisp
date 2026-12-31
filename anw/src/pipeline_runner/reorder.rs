//! Capture-order reorder window for worker results. Split out of
//! `pipeline_runner.rs`.

use super::*;

/// How long the `next` seq may stay missing while later frames are queued
/// before the queue gives up on strict capture order. One frame stuck behind
/// a wedged present fence used to freeze the preview until the slot's 10 s
/// retire deadline force-retired it; a live preview prefers liveness over
/// order, and the skipped frame is gone either way.
///
/// The bound must exceed the worst *healthy* gap: with two workers in
/// parallel, a finished frame legitimately waits in the queue for its
/// predecessor's remaining inference (~500-870 ms/frame observed on the
/// device, plus jitter), so a too-tight bound would drop healthy frames on
/// every completion skew. 1500 ms is ~1.7x the worst observed frame time —
/// resyncs stay rare in healthy operation while turning an 8-10 s freeze
/// into a <=1.5 s hitch. Revisit (adaptive, e.g. scaled to the observed
/// frame period) after device observation.
const RESYNC_STALENESS: Duration = Duration::from_millis(1500);

/// Sequence-numbered reorder window.
///
/// A worker that finishes second is buffered until its predecessor arrives,
/// so the surface never shows frame N+1 before N. A predecessor that never
/// arrives must not freeze the preview: past [`RESYNC_STALENESS`] the queue
/// resyncs to the lowest available seq instead of waiting forever.
pub(super) struct ReorderQueue {
    next: u64,
    pending: BTreeMap<u64, Done>,
    /// When the current missing-`next` gap was first observed; `None` while
    /// the queue is whole or empty. Bounds the staleness wait and makes the
    /// resync log fire once per episode instead of on every pop.
    gap_since: Option<Instant>,
}

impl ReorderQueue {
    pub(super) fn new() -> Self {
        Self {
            next: 0,
            pending: BTreeMap::new(),
            gap_since: None,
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

    /// Queue a finished frame. Returns `false` when the frame is dropped
    /// because a resync already moved `next` past it: a late frame must not
    /// wedge the queue again, and dropping the `Done` releases its AHB slot
    /// lease, which is exactly what a discarded frame needs.
    pub(super) fn push(&mut self, done: Done) -> bool {
        if done.seq < self.next {
            log::debug!(
                "reorder: dropping late frame seq {} (resynced past {})",
                done.seq,
                self.next
            );
            return false;
        }
        self.pending.insert(done.seq, done);
        true
    }

    /// Remove the next frame in capture order, if it has arrived.
    ///
    /// A gap (the `next` seq missing while later frames are queued) is not
    /// waited on forever: once it has persisted beyond [`RESYNC_STALENESS`],
    /// [`ReorderQueue::resync`] skips ahead to the lowest queued seq.
    pub(super) fn pop(&mut self) -> Option<Done> {
        if self.pending.is_empty() {
            self.gap_since = None;
            return None;
        }
        if !self.pending.contains_key(&self.next) {
            let now = Instant::now();
            match self.gap_since {
                // The gap outstayed the bound: skip ahead instead of
                // holding the finished frames (and their leases) hostage.
                Some(since) if now.duration_since(since) >= RESYNC_STALENESS => self.resync(),
                Some(_) => {}
                // First pop to see this gap: start the staleness clock.
                None => self.gap_since = Some(now),
            }
        }
        let done = self.pending.remove(&self.next)?;
        self.next += 1;
        self.gap_since = None;
        Some(done)
    }

    /// Skip ahead to the lowest queued seq and discard everything older.
    ///
    /// `push()` keeps every queued seq at or above `next`, so the lowest key
    /// is never behind the current one; the discard is the backstop for a
    /// stale `Done` that predates the new `next`. Dropping such a `Done`
    /// releases its AHB slot lease, which is what a discarded frame needs.
    fn resync(&mut self) {
        let Some((&lowest, _)) = self.pending.iter().next() else {
            return;
        };
        let stuck = self.next;
        log::info!(
            "reorder: seq {stuck} missing past {RESYNC_STALENESS:?}; resync to seq {lowest}"
        );
        self.next = lowest;
        let next = self.next;
        self.pending.retain(|&seq, _| seq >= next);
        self.gap_since = None;
    }

    pub(super) fn clear(&mut self) {
        self.pending.clear();
        self.gap_since = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_done(seq: u64) -> Done {
        Done {
            seq,
            worker: (seq % 2) as usize,
            raw: RawStats {
                min: 0,
                max: 1023,
                mean: 128.0,
            },
            t_capture_ns: 0,
            t_stage_ns: 0,
            t_mnn_prepare_ns: 0,
            t_mnn_inference_ns: 0,
            t_mnn_output_ns: 0,
            error: None,
            data: FrameBytes::default(),
            presented: false,
            ahb: None,
            ahb_dropped: false,
            width: 4,
            height: 4,
            kind: FrameKind::Bgra,
        }
    }

    #[test]
    fn healthy_path_pops_in_order_without_resync() {
        // The A1c shape: the second worker finishes ahead of the first, so
        // frame 1 buffers until frame 0 arrives. Strict order holds and the
        // fresh gap must not resync.
        let mut queue = ReorderQueue::new();
        assert!(queue.push(make_done(1)));
        assert_eq!(queue.len(), 1);
        assert!(queue.pop().is_none());
        assert_eq!(queue.next, 0);
        assert!(queue.push(make_done(0)));
        assert_eq!(queue.pop().expect("frame 0").seq, 0);
        assert_eq!(queue.pop().expect("frame 1").seq, 1);
        assert!(queue.is_empty());
    }

    #[test]
    fn fresh_gap_waits_within_the_staleness_bound() {
        // A gap younger than RESYNC_STALENESS must not resync: the missing
        // frame is merely in flight, and strict capture order still holds.
        let mut queue = ReorderQueue::new();
        assert!(queue.push(make_done(1)));
        assert!(queue.push(make_done(2)));
        assert!(queue.pop().is_none());
        assert_eq!(queue.next, 0);
        assert_eq!(queue.len(), 2);
        assert!(queue.push(make_done(0)));
        assert_eq!(queue.pop().expect("frame 0").seq, 0);
        assert_eq!(queue.pop().expect("frame 1").seq, 1);
        assert_eq!(queue.pop().expect("frame 2").seq, 2);
        assert!(queue.is_empty());
    }

    #[test]
    fn stale_gap_resyncs_to_the_lowest_available_seq() {
        // The freeze scenario: frame 0 never finishes while 2-4 are done.
        // Past the staleness bound the queue skips ahead instead of holding
        // the finished frames (and their AHB leases) hostage.
        let mut queue = ReorderQueue::new();
        assert!(queue.push(make_done(2)));
        assert!(queue.push(make_done(3)));
        assert!(queue.push(make_done(4)));
        assert!(queue.pop().is_none());
        thread::sleep(RESYNC_STALENESS + Duration::from_millis(50));
        assert_eq!(queue.pop().expect("resynced frame 2").seq, 2);
        assert_eq!(queue.pop().expect("frame 3").seq, 3);
        assert_eq!(queue.pop().expect("frame 4").seq, 4);
        assert!(queue.is_empty());
    }

    #[test]
    fn late_frame_after_a_resync_is_dropped_not_queued() {
        // The frame behind the gap finally finishes after the resync:
        // pushing it must drop it (releasing its lease via the Done drop)
        // and leave the queue un-wedged for the frames that follow.
        let mut queue = ReorderQueue::new();
        assert!(queue.push(make_done(1)));
        assert!(queue.push(make_done(2)));
        assert!(queue.pop().is_none());
        thread::sleep(RESYNC_STALENESS + Duration::from_millis(50));
        assert_eq!(queue.pop().expect("resynced frame 1").seq, 1);
        assert!(!queue.push(make_done(0)));
        assert_eq!(queue.len(), 1);
        assert_eq!(queue.pop().expect("frame 2").seq, 2);
        assert!(queue.push(make_done(3)));
        assert_eq!(queue.pop().expect("frame 3").seq, 3);
    }

    #[test]
    fn clear_resets_the_gap_state() {
        let mut queue = ReorderQueue::new();
        assert!(queue.push(make_done(1)));
        assert!(queue.pop().is_none());
        assert!(queue.gap_since.is_some());
        queue.clear();
        assert!(queue.is_empty());
        assert!(queue.gap_since.is_none());
    }
}
