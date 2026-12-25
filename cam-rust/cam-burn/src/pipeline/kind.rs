//! Pipeline kinds: the profile chain variants and their tensor
//! metadata. Split out of `pipeline/mod.rs`.

use super::*;

/// The FUSED display chain without the aux/stats blocks
/// (`PipelineProfile::FUSED.with_stats(false)`). It has no committed
/// generated model, so it runs only on the IR-IR runtime graph.
const FUSED_NO_STATS_INPUTS: &[&str] = &["raw_frame", "isp_params"];
/// The no-stats chain's only graph output: the display RGB tensor. Its
/// position (0) is the whole output contract, unlike the stats-bearing
/// kinds whose display sits at index 1 behind the calibration tensor.
#[cfg(any(test, feature = "burn-runtime-graph"))]
const FUSED_NO_STATS_OUTPUTS: &[&str] = &["saturation/output"];

/// The STATS-only chain's frame input: the packed INT32 `[1,1,H,W/2]` RAW16
/// view verbatim (`isp_unpack32_blc`, the gpu_split head).
const STATS_ONLY_INPUTS: &[&str] = &["raw_frame"];
/// The STATS-only chain's graph outputs: the statistics tensors, in the order
/// the decode consumes them, and **no display output**. There is deliberately
/// no RGB tensor here: a consumer must never treat the resulting
/// `IspFrame::data` as pixels (it is empty); the measurements travel through
/// the aux/stats path for the controller.
#[cfg(any(test, feature = "burn-runtime-graph"))]
const STATS_ONLY_OUTPUTS: &[&str] = &[
    "CalibrationBlock/frame",
    "ZoneStatsBlock/frame",
    "ChannelMeansBlock/frame",
    "ToneStatsBlock/frame",
    "CoarseHistogramBlock/frame",
];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum PipelineKind {
    Lite,
    Med,
    Heavy,
    Fused,
    FusedNoStats,
    StatsOnly,
}

impl PipelineKind {
    pub(crate) const ALL: [Self; 6] = [
        Self::Lite,
        Self::Med,
        Self::Heavy,
        Self::Fused,
        Self::FusedNoStats,
        Self::StatsOnly,
    ];

    pub(crate) fn profile(self) -> PipelineProfile {
        match self {
            Self::Lite => PipelineProfile::LITE,
            Self::Med => PipelineProfile::MED,
            Self::Heavy => PipelineProfile::HEAVY,
            Self::Fused => PipelineProfile::FUSED,
            Self::FusedNoStats => PipelineProfile::FUSED.with_stats(false),
            Self::StatsOnly => PipelineProfile::STATS,
        }
    }

    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::Lite => "LITE",
            Self::Med => "MED",
            Self::Heavy => "HEAVY",
            Self::Fused => "FUSED",
            Self::FusedNoStats => "FUSED_NO_STATS",
            Self::StatsOnly => "STATS",
        }
    }

    pub(crate) fn inputs(self) -> &'static [&'static str] {
        match self {
            Self::Lite => pipeline_meta::PIPELINE_LITE_INPUTS,
            Self::Med => pipeline_meta::PIPELINE_MED_INPUTS,
            Self::Heavy => pipeline_meta::PIPELINE_HEAVY_INPUTS,
            Self::Fused => pipeline_meta::PIPELINE_FUSED_INPUTS,
            // Only the frame boundary is fixed; every parameter input comes
            // from the canonical chain itself (`Inputs::from_blocks`
            // collects the extras the blocks declare).
            Self::FusedNoStats => FUSED_NO_STATS_INPUTS,
            Self::StatsOnly => STATS_ONLY_INPUTS,
        }
    }

    /// The graph input name the frame binds to. LITE's gpu_split head is the
    /// packed INT32 `[1,1,H,W/2]` verbatim boundary declared `"raw_frame"` (the
    /// head block's `input_source` default), same as FUSED; MED/HEAVY keep the
    /// host-split head `"raw_input_packed_block_frame"`.
    pub(crate) fn frame_input(self) -> &'static str {
        match self {
            Self::Lite | Self::Fused | Self::FusedNoStats | Self::StatsOnly => "raw_frame",
            Self::Med | Self::Heavy => "raw_input_packed_block_frame",
        }
    }
    // TODO(engine-seams): burn's frame_input() now returns "raw_frame" for LITE (post-flip binding
    // fix) and frame_input_verbatim()=true; frame_tensor (exec.rs:716) still stages [1,2,H,W/2]
    // with a CPU lane split — confirm exec.rs adds a verbatim I32 arm so burn can run LITE after
    // the flip. See docs/isp/20261219-engine-profile-matrix.md

    /// True when the frame input is the packed INT32 `[1,1,H,W/2]` verbatim
    /// boundary (LITE's gpu_split head: one i32 word holds two adjacent u16
    /// pixels) rather than the host-split `[1,2,H,W/2]` even/odd planes.
    pub(crate) fn frame_input_verbatim(self) -> bool {
        // LITE and STATS share the packed32 gpu_split head (`isp_unpack32_blc`):
        // the frame arrives as the packed INT32 word, not even/odd planes.
        matches!(self, Self::Lite | Self::StatsOnly)
    }

    #[cfg(any(test, feature = "burn-runtime-graph"))]
    pub(crate) fn outputs(self) -> &'static [&'static str] {
        match self {
            Self::Lite => pipeline_meta::PIPELINE_LITE_OUTPUTS,
            Self::Med => pipeline_meta::PIPELINE_MED_OUTPUTS,
            Self::Heavy => pipeline_meta::PIPELINE_HEAVY_OUTPUTS,
            Self::Fused => pipeline_meta::PIPELINE_FUSED_OUTPUTS,
            Self::FusedNoStats => FUSED_NO_STATS_OUTPUTS,
            Self::StatsOnly => STATS_ONLY_OUTPUTS,
        }
    }

    /// Whether the graph emits the statistics tensors (calibration, zone,
    /// channel means and the optional tone/histogram sections). False for the
    /// no-stats chain: its decode must not touch stats outputs that the
    /// pruned graph does not produce. True for STATS, whose whole output is
    /// statistics.
    #[cfg(any(test, feature = "burn-runtime-graph"))]
    pub(crate) fn has_stats_outputs(self) -> bool {
        self != Self::FusedNoStats
    }

    /// The display stage's tensor: the last block of the main chain.
    #[cfg(any(test, feature = "burn-runtime-graph"))]
    const DISPLAY_OUTPUT: &'static str = "DisplayBlock/frame";

    /// The graph outputs the runtime graph exports: [`Self::outputs`] with the
    /// display slot pointing at the display block's own tensor.
    ///
    /// The display stage is the last block of the main chain, so its tensor is
    /// the frame the presenter consumes. [`Self::outputs`] stays the generated
    /// models' contract (they predate the display output); only the runtime
    /// graph composes from the chain and can export it.
    #[cfg(any(test, feature = "burn-runtime-graph"))]
    pub(crate) fn runtime_outputs(self) -> Vec<&'static str> {
        let mut outputs = self.outputs().to_vec();
        if let Some(index) = self.rgb_output_index() {
            outputs[index] = Self::DISPLAY_OUTPUT;
        }
        outputs
    }

    /// Position of the display RGB tensor in [`Self::outputs`], or `None`
    /// when the chain has no display output at all.
    ///
    /// The stats-bearing kinds put the calibration tensor first, so the
    /// display rides at index 1; the no-stats chain has the display alone at
    /// index 0; STATS has only statistics, so there is no RGB tensor and a
    /// consumer must not decode one (its `IspFrame::data` is not pixels).
    #[cfg(any(test, feature = "burn-runtime-graph"))]
    pub(crate) fn rgb_output_index(self) -> Option<usize> {
        match self {
            Self::FusedNoStats => Some(0),
            Self::StatsOnly => None,
            _ => Some(1),
        }
    }
}
pub(super) fn canonical_blocks(kind: PipelineKind) -> Vec<Box<dyn IspBlock>> {
    canonical_blocks_at(kind, 64, 64)
}

/// The canonical chain configured for an arbitrary frame size. The parity
/// tests run the real sensor geometry through the same block list.
pub(super) fn canonical_blocks_at(
    kind: PipelineKind,
    width: u32,
    height: u32,
) -> Vec<Box<dyn IspBlock>> {
    canonical_blocks_with(kind, width, height, 0, None)
}

/// Test hook: the app adds the orientation block and may shrink the
/// statistics, neither of which exist in the canonical 64x64 chain the
/// committed models were generated from.
pub(super) fn canonical_blocks_with(
    kind: PipelineKind,
    width: u32,
    height: u32,
    rotate_mode: i32,
    stats_downscale_max: Option<u32>,
) -> Vec<Box<dyn IspBlock>> {
    let mut profile = kind.profile();
    profile.rotate_mode = rotate_mode;
    if let Some(max) = stats_downscale_max {
        profile.stats_downscale_max = max;
    }
    // STATS has no display chain: its `build_blocks` would return one, so use
    // the dedicated head → stats tap → aux builder instead.
    let mut blocks = if kind == PipelineKind::StatsOnly {
        profile.build_stats_only_blocks(width, height, 0)
    } else {
        let mut blocks = profile.build_blocks(width, height, 0);
        blocks.extend(profile.build_aux_blocks(height as i64, width as i64));
        blocks
    };
    for block in &mut blocks {
        block.set_opset_mode(BlockOpsetMode::Primitive);
    }
    blocks
}

/// Canonical chain ids for every `PipelineKind`, in `PipelineKind::ALL`
/// order (LITE, MED, HEAVY, FUSED, FUSED_NO_STATS, STATS). Built once:
/// composing a profile wires blocks and logs every stage, and both engines
/// call detection during startup.
fn canonical_chain_ids() -> &'static [Vec<String>; 6] {
    // One entry per `PipelineKind::ALL` variant.
    static IDS: OnceLock<[Vec<String>; 6]> = OnceLock::new();
    IDS.get_or_init(|| {
        std::array::from_fn(|index| {
            let blocks = canonical_blocks(PipelineKind::ALL[index]);
            chain_ids(blocks[0].as_ref(), &blocks[1..])
        })
    })
}

/// Whether a chain id is a post-CCM tail downscale block.
///
/// The profile builder emits an `AdaptiveDownscaleBlock` ("adaptive_downscale")
/// for every *real* `post_ccm_downscale` — fused opset where tail fusion is
/// allowed, primitive otherwise — filling the same role the app's orientation
/// block plays: the RGB tail runs at the display fit (A3a). LITE's canonical
/// chain also carries a downscale slot (its identity working-size declaration,
/// an `RgbDownscaleBlock` — the declared-`Resize` form whose `sizes` input the
/// committed model consumes), which the stripped match removes from both sides.
fn is_tail_downscale_id(id: &str) -> bool {
    id == "rgb_downscale" || id == "adaptive_downscale"
}

/// [`canonical_chain_ids`] with the tail-downscale blocks removed: the
/// expected side of [`detect_kind`]'s downscale-tolerant retry.
fn canonical_chain_ids_without_downscale() -> &'static [Vec<String>; 6] {
    static IDS: OnceLock<[Vec<String>; 6]> = OnceLock::new();
    IDS.get_or_init(|| {
        std::array::from_fn(|index| {
            canonical_chain_ids()[index]
                .iter()
                .filter(|id| !is_tail_downscale_id(id))
                .cloned()
                .collect()
        })
    })
}

pub(super) fn detect_kind(
    head: &dyn IspBlock,
    aux: &[Box<dyn IspBlock>],
) -> IspResult<(PipelineKind, Option<i32>)> {
    // The committed models are generated from canonical chains built at a
    // fixed size. The app adds stages that depend on the real sensor: a
    // RotateBlock for the orientation, a StatsDownscaleBlock above the stats
    // downscale limit, and the post-CCM tail downscale (A3a). None exists in
    // the generated graph, so strip them from the structural match; the
    // orientation is replayed on the host.
    let mut rotate_mode = None;
    let mut actual = Vec::new();
    for block in chain_blocks(head, aux) {
        if block.is_stats_preprocess() {
            continue;
        }
        if let Some(mode) = block.rotate_mode() {
            if rotate_mode.replace(mode).is_some() {
                return Err(IspError::Unsupported(
                    "Burn engine chain has more than one orientation block".into(),
                ));
            }
            continue;
        }
        actual.push(block.id().to_string());
    }
    for (index, expected) in canonical_chain_ids().iter().enumerate() {
        if *expected == actual {
            return Ok((PipelineKind::ALL[index], rotate_mode));
        }
    }
    // The tail downscale is a geometry stage, not a chain identity: the
    // executed graph is composed from the actual chain either way, so classify
    // the kind with it ignored on both sides. The exact match above ran first,
    // so chains without a downscale are unaffected, and a chain that reaches
    // this retry is one the strict match already rejected.
    let stripped: Vec<String> = actual
        .iter()
        .filter(|id| !is_tail_downscale_id(id))
        .cloned()
        .collect();
    if stripped.len() != actual.len() {
        for (index, expected) in canonical_chain_ids_without_downscale().iter().enumerate() {
            if *expected == stripped {
                return Ok((PipelineKind::ALL[index], rotate_mode));
            }
        }
    }
    Err(IspError::Unsupported(format!(
        "Burn engine only supports the LITE, MED, HEAVY, FUSED, FUSED_NO_STATS and STATS primitive profile chains; got [{}]",
        actual.join(", ")
    )))
}

#[cfg(test)]
mod tests {
    use super::*;

    /// An app-shaped chain with the post-CCM tail downscale: the profile
    /// builder inserts it after CCM, every block retargeted to Primitive
    /// exactly like `BurnEngine::build` does before the match.
    fn downscaled_chain(
        kind: PipelineKind,
        width: u32,
        height: u32,
        downscale: (u32, u32),
    ) -> Vec<Box<dyn IspBlock>> {
        let mut profile = kind.profile();
        profile.post_ccm_downscale = downscale;
        let mut blocks = profile.build_blocks(width, height, 0);
        blocks.extend(profile.build_aux_blocks(height as i64, width as i64));
        for block in &mut blocks {
            block.set_opset_mode(BlockOpsetMode::Primitive);
        }
        blocks
    }

    #[test]
    fn detect_kind_accepts_the_post_ccm_tail_downscale() {
        // FUSED: the tail block is the AdaptiveDownscaleBlock, which no
        // canonical FUSED chain has.
        let mut blocks = downscaled_chain(PipelineKind::Fused, 64, 48, (16, 12));
        let head = blocks.remove(0);
        let (kind, _) = detect_kind(head.as_ref(), &blocks).expect("downscaled FUSED chain");
        assert_eq!(kind, PipelineKind::Fused);

        // LITE: the tail block is the AdaptiveDownscaleBlock (primitive opset);
        // the canonical LITE chain's own identity working-size
        // RgbDownscaleBlock sits at the same position with a different id, so
        // the strict match misses and the stripped retry accepts it (both ids
        // are tail downscale ids).
        let mut blocks = downscaled_chain(PipelineKind::Lite, 64, 48, (16, 12));
        let head = blocks.remove(0);
        let (kind, _) = detect_kind(head.as_ref(), &blocks).expect("downscaled LITE chain");
        assert_eq!(kind, PipelineKind::Lite);
    }

    #[test]
    fn detect_kind_still_rejects_a_chain_no_kind_matches() {
        // The stripped retry tolerates only the tail downscale; any other
        // unmatched stage keeps the chain rejected.
        let mut blocks = downscaled_chain(PipelineKind::Fused, 64, 48, (16, 12));
        blocks.push(Box::new(cam_isp::blocks::IdentityBlock::new(
            "burn_unmatched_extra",
        )));
        let head = blocks.remove(0);
        assert!(detect_kind(head.as_ref(), &blocks).is_err());
    }
}
