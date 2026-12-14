//! One-shot diagnostic probes. Split out of `mnnengine/mod.rs`.

use std::sync::atomic::{AtomicBool, Ordering};

/// A diagnostic that is logged once, on the first frame that reaches it.
pub(super) struct ProbeOnce {
    seen: AtomicBool,
}

impl ProbeOnce {
    pub(super) const fn new() -> Self {
        Self {
            seen: AtomicBool::new(false),
        }
    }

    /// Run `msg` on the first call; later calls are no-ops.
    pub(super) fn report(&self, msg: impl FnOnce()) {
        if !self.seen.swap(true, Ordering::Relaxed) {
            msg();
        }
    }
}

/// Set once the graph's channel count disagrees with the requested format.
///
/// The condition holds for every frame, so it is reported exactly once.
pub(super) static CHANNEL_MISMATCH: ProbeOnce = ProbeOnce::new();

/// Set once the resolved output layout is logged.
///
/// The layout decides how many bytes the host copy takes and whether the
/// display tensor is packed words or one value per element; a wrong guess here
/// turns real pixels into a buffer the presenter reads as black.
pub(super) static OUTPUT_LAYOUT: ProbeOnce = ProbeOnce::new();

/// Set once the first frame's upload buffer is sampled.
///
/// An all-black preview is either an empty upload or a graph that zeroes real
/// input. Sampling the source buffer separates the two before any shader runs.
pub(super) static INPUT_PROBE: ProbeOnce = ProbeOnce::new();

/// Set once the fused demosaic+CCM coefficients are logged.
///
/// A fused CCM whose weights never reach the session multiplies the frame by
/// zero; the tone stage then has nothing to lift and the display packs opaque
/// black words. The values themselves are the evidence.
pub(super) static CCM_PROBE: ProbeOnce = ProbeOnce::new();

/// Set once the intermediate stage tensors are sampled.
///
/// Reading `DemosaicCcmBlock/frame`, `ToneBlock/frame` and `RotateBlock/frame`
/// after the first inference names the stage that first goes to zero instead of
/// blaming the display shader for every upstream loss.
pub(super) static STAGE_PROBE: ProbeOnce = ProbeOnce::new();

/// Set once the first frame's display words are decoded.
///
/// A non-black guard only proves the output is not all zero. The pack Conv
/// writes INT32 words whose byte layout encodes the pixel channels, so
/// printing the first few decoded words distinguishes a correct pack from a
/// merely non-zero one — and from a buffer that holds some other tensor.
pub(super) static OUTPUT_WORDS: ProbeOnce = ProbeOnce::new();

/// Set once the frame input's device-memory binding is reported.
///
/// The run helpers skip the host upload when the input tensor is
/// AHardwareBuffer-backed, so this flag decides whether the graph sees the
/// caller's buffer or an imported one that may never have been filled.
pub(super) static INPUT_MEMORY: ProbeOnce = ProbeOnce::new();
