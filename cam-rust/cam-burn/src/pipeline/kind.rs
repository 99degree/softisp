//! Pipeline kinds: the profile chain variants and their tensor
//! metadata. Split out of `pipeline/mod.rs`.

use super::*;

/// The FUSED display chain without the aux/stats blocks
/// (`PipelineProfile::FUSED.with_stats(false)`). It has no committed
/// generated model, so it runs only on the IR-IR runtime graph.
const FUSED_NO_STATS_INPUTS: &[&str] = &["raw_frame"];
/// The no-stats chain's only graph output: the display RGB tensor. Its
/// position (0) is the whole output contract, unlike the stats-bearing
/// kinds whose display sits at index 1 behind the calibration tensor.
#[cfg(any(test, feature = "burn-runtime-graph"))]
const FUSED_NO_STATS_OUTPUTS: &[&str] = &["saturation/output"];

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(crate) enum PipelineKind {
    Lite,
    Med,
    Heavy,
    Fused,
    FusedNoStats,
}

impl PipelineKind {
    pub(crate) const ALL: [Self; 5] = [
        Self::Lite,
        Self::Med,
        Self::Heavy,
        Self::Fused,
        Self::FusedNoStats,
    ];

    pub(crate) fn profile(self) -> PipelineProfile {
        match self {
            Self::Lite => PipelineProfile::LITE,
            Self::Med => PipelineProfile::MED,
            Self::Heavy => PipelineProfile::HEAVY,
            Self::Fused => PipelineProfile::FUSED,
            Self::FusedNoStats => PipelineProfile::FUSED.with_stats(false),
        }
    }

    pub(crate) fn label(self) -> &'static str {
        match self {
            Self::Lite => "LITE",
            Self::Med => "MED",
            Self::Heavy => "HEAVY",
            Self::Fused => "FUSED",
            Self::FusedNoStats => "FUSED_NO_STATS",
        }
    }

    pub(crate) fn inputs(self) -> &'static [&'static str] {
        match self {
            Self::Lite => pipeline_meta::PIPELINE_LITE_INPUTS,
            Self::Med => pipeline_meta::PIPELINE_MED_INPUTS,
            Self::Heavy => pipeline_meta::PIPELINE_HEAVY_INPUTS,
            Self::Fused => pipeline_meta::PIPELINE_FUSED_INPUTS,
            // Only the frame boundary is fixed; every parameter input comes
            // from the canonical no-stats chain itself (`Inputs::from_blocks`
            // collects the extras the blocks declare).
            Self::FusedNoStats => FUSED_NO_STATS_INPUTS,
        }
    }

    /// The graph input name the frame binds to. LITE's gpu_split head is the
    /// packed INT32 `[1,1,H,W/2]` verbatim boundary declared `"raw_frame"` (the
    /// head block's `input_source` default), same as FUSED; MED/HEAVY keep the
    /// host-split head `"raw_input_packed_block_frame"`.
    pub(crate) fn frame_input(self) -> &'static str {
        match self {
            Self::Lite | Self::Fused | Self::FusedNoStats => "raw_frame",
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
        self == Self::Lite
    }

    #[cfg(any(test, feature = "burn-runtime-graph"))]
    pub(crate) fn outputs(self) -> &'static [&'static str] {
        match self {
            Self::Lite => pipeline_meta::PIPELINE_LITE_OUTPUTS,
            Self::Med => pipeline_meta::PIPELINE_MED_OUTPUTS,
            Self::Heavy => pipeline_meta::PIPELINE_HEAVY_OUTPUTS,
            Self::Fused => pipeline_meta::PIPELINE_FUSED_OUTPUTS,
            Self::FusedNoStats => FUSED_NO_STATS_OUTPUTS,
        }
    }

    /// Whether the graph emits the statistics tensors (calibration, zone,
    /// channel means and the optional tone/histogram sections). False for the
    /// no-stats chain: its decode must not touch stats outputs that the
    /// pruned graph does not produce.
    #[cfg(any(test, feature = "burn-runtime-graph"))]
    pub(crate) fn has_stats_outputs(self) -> bool {
        self != Self::FusedNoStats
    }

    /// Position of the display RGB tensor in [`Self::outputs`].
    ///
    /// The stats-bearing kinds put the calibration tensor first, so the
    /// display rides at index 1; the no-stats chain has the display alone at
    /// index 0.
    #[cfg(any(test, feature = "burn-runtime-graph"))]
    pub(crate) fn rgb_output_index(self) -> Option<usize> {
        match self {
            Self::FusedNoStats => Some(0),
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
    let mut blocks = profile.build_blocks(width, height, 0);
    blocks.extend(profile.build_aux_blocks(height as i64, width as i64));
    for block in &mut blocks {
        block.set_opset_mode(BlockOpsetMode::Primitive);
    }
    blocks
}

/// Canonical chain ids for every `PipelineKind`, in `PipelineKind::ALL`
/// order (LITE, MED, HEAVY, FUSED, FUSED_NO_STATS). Built once: composing a
/// profile wires blocks and logs every stage, and both engines call detection
/// during startup.
fn canonical_chain_ids() -> &'static [Vec<String>; 5] {
    // One entry per `PipelineKind::ALL` variant.
    static IDS: OnceLock<[Vec<String>; 5]> = OnceLock::new();
    IDS.get_or_init(|| {
        std::array::from_fn(|index| {
            let blocks = canonical_blocks(PipelineKind::ALL[index]);
            chain_ids(blocks[0].as_ref(), &blocks[1..])
        })
    })
}

pub(super) fn detect_kind(
    head: &dyn IspBlock,
    aux: &[Box<dyn IspBlock>],
) -> IspResult<(PipelineKind, Option<i32>)> {
    // The committed models are generated from canonical chains built at a
    // fixed size. The app adds two stages that depend on the real sensor:
    // a RotateBlock for the orientation and, above the stats downscale limit,
    // a StatsDownscaleBlock. Neither exists in the generated graph, so strip
    // them from the structural match; the orientation is replayed on the host.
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
    Err(IspError::Unsupported(format!(
        "Burn engine only supports the LITE, MED, HEAVY, FUSED and FUSED_NO_STATS primitive profile chains; got [{}]",
        actual.join(", ")
    )))
}
