//! Stage-interface tags for ISP blocks.
//!
//! A tag describes the interface a block provides, not its implementation:
//! every demosaic algorithm is `Demosaic`, and a fused block reports every
//! stage it replaces (`ToneBlock` is `Tone` + `Gamma`). Tags are metadata for
//! wiring, substitution and diagnostics - behaviour stays on `IspBlock`.

/// One primitive ISP stage interface.
///
/// The set is open: a block outside the taxonomy returns an empty slice. A
/// specialised stage reports both itself and its general interface, so
/// [`BlockKind::is_a`] can be used to test compatibility.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, PartialOrd, Ord)]
#[non_exhaustive]
pub enum BlockKind {
    RawInput,
    Unpack,
    Normalize,
    Cfa,
    Blc,
    BayerWb,
    /// General demosaic interface. Every algorithm also reports a subtype.
    Demosaic,
    DemosaicConv,
    DemosaicBilinear,
    DemosaicBinning,
    DemosaicMhc,
    DemosaicFast,
    Ccm,
    /// General tone interface. `ToneBlock` also reports [`BlockKind::Gamma`].
    Tone,
    Gamma,
    Saturation,
    Ee,
    Fcs,
    Ldci,
    Sharpen,
    Vignetting,
    Bilateral,
    Colorspace,
    AutoContrast,
    Rotate,
    Display,
    StatsDownscale,
    ZoneStats,
    ChannelMeans,
    ToneStats,
    Histogram,
    Calibration,
    NoiseEstimate,
    Warp,
    Identity,
    BayerProc,
    Crop,
    ChromaticAberration,
    Depth,
    Downscale,
    Grayscale,
    HdrMerge,
    Plugin,
    Pyramid,
    Resize,
    SuperRes,
    TemporalDenoise,
    Watermark,
    WaveletDenoise,
    YuvInput,
    Pipeline,
}

impl BlockKind {
    /// The general stage this tag specialises, if any.
    pub fn parent(self) -> Option<Self> {
        match self {
            Self::DemosaicConv
            | Self::DemosaicBilinear
            | Self::DemosaicBinning
            | Self::DemosaicMhc
            | Self::DemosaicFast => Some(Self::Demosaic),
            _ => None,
        }
    }

    /// True when `self` is `other` or a transitive subtype of it.
    pub fn is_a(self, other: Self) -> bool {
        let mut current = Some(self);
        while let Some(kind) = current {
            if kind == other {
                return true;
            }
            current = kind.parent();
        }
        false
    }

    /// Stable lowercase name for logs and metadata.
    pub fn name(self) -> &'static str {
        match self {
            Self::RawInput => "raw_input",
            Self::Unpack => "unpack",
            Self::Normalize => "normalize",
            Self::Cfa => "cfa",
            Self::Blc => "blc",
            Self::BayerWb => "bayer_wb",
            Self::Demosaic => "demosaic",
            Self::DemosaicConv => "demosaic_conv",
            Self::DemosaicBilinear => "demosaic_bilinear",
            Self::DemosaicBinning => "demosaic_binning",
            Self::DemosaicMhc => "demosaic_mhc",
            Self::DemosaicFast => "demosaic_fast",
            Self::Ccm => "ccm",
            Self::Tone => "tone",
            Self::Gamma => "gamma",
            Self::Saturation => "saturation",
            Self::Ee => "ee",
            Self::Fcs => "fcs",
            Self::Ldci => "ldci",
            Self::Sharpen => "sharpen",
            Self::Vignetting => "vignetting",
            Self::Bilateral => "bilateral",
            Self::Colorspace => "colorspace",
            Self::AutoContrast => "auto_contrast",
            Self::Rotate => "rotate",
            Self::Display => "display",
            Self::StatsDownscale => "stats_downscale",
            Self::ZoneStats => "zone_stats",
            Self::ChannelMeans => "channel_means",
            Self::ToneStats => "tone_stats",
            Self::Histogram => "histogram",
            Self::Calibration => "calibration",
            Self::NoiseEstimate => "noise_estimate",
            Self::Warp => "warp",
            Self::Identity => "identity",
            Self::Pipeline => "pipeline",
            Self::BayerProc => "bayer_proc",
            Self::Crop => "crop",
            Self::ChromaticAberration => "chromatic_aberration",
            Self::Depth => "depth",
            Self::Downscale => "downscale",
            Self::Grayscale => "grayscale",
            Self::HdrMerge => "hdr_merge",
            Self::Plugin => "plugin",
            Self::Pyramid => "pyramid",
            Self::Resize => "resize",
            Self::SuperRes => "super_res",
            Self::TemporalDenoise => "temporal_denoise",
            Self::Watermark => "watermark",
            Self::WaveletDenoise => "wavelet_denoise",
            Self::YuvInput => "yuv_input",
        }
    }

    /// Canonical frame tensor for this interface.
    ///
    /// Metadata only: a block keeps its concrete `frame_tensor()`. A fused
    /// block's output is valid for a consumer wired against any alias of the
    /// interfaces it reports. Subtypes reuse their parent's alias.
    pub fn tensor_alias(self) -> &'static str {
        if let Some(parent) = self.parent() {
            return parent.tensor_alias();
        }
        match self {
            Self::RawInput => "raw_input/frame",
            Self::Unpack => "unpack/frame",
            Self::Normalize => "normalize/frame",
            Self::Cfa => "cfa/frame",
            Self::Blc => "blc/frame",
            Self::BayerWb => "bayer_wb/frame",
            Self::Demosaic => "demosaic/frame",
            Self::Ccm => "ccm/frame",
            Self::Tone => "tone/frame",
            Self::Gamma => "gamma/frame",
            Self::Saturation => "saturation/frame",
            Self::Ee => "ee/frame",
            Self::Fcs => "fcs/frame",
            Self::Ldci => "ldci/frame",
            Self::Sharpen => "sharpen/frame",
            Self::Vignetting => "vignetting/frame",
            Self::Bilateral => "bilateral/frame",
            Self::Colorspace => "colorspace/frame",
            Self::AutoContrast => "auto_contrast/frame",
            Self::Rotate => "rotate/frame",
            Self::Display => "display/frame",
            Self::StatsDownscale => "stats_downscale/frame",
            Self::ZoneStats => "zone_stats/frame",
            Self::ChannelMeans => "channel_means/frame",
            Self::ToneStats => "tone_stats/frame",
            Self::Histogram => "histogram/frame",
            Self::Calibration => "calibration/frame",
            Self::NoiseEstimate => "noise_estimate/frame",
            Self::Warp => "warp/frame",
            Self::Identity => "identity/frame",
            Self::Pipeline => "pipeline/frame",
            Self::BayerProc => "bayer_proc/frame",
            Self::Crop => "crop/frame",
            Self::ChromaticAberration => "chromatic_aberration/frame",
            Self::Depth => "depth/frame",
            Self::Downscale => "downscale/frame",
            Self::Grayscale => "grayscale/frame",
            Self::HdrMerge => "hdr_merge/frame",
            Self::Plugin => "plugin/frame",
            Self::Pyramid => "pyramid/frame",
            Self::Resize => "resize/frame",
            Self::SuperRes => "super_res/frame",
            Self::TemporalDenoise => "temporal_denoise/frame",
            Self::Watermark => "watermark/frame",
            Self::WaveletDenoise => "wavelet_denoise/frame",
            Self::YuvInput => "yuv_input/frame",
            // Subtypes returned above through `parent()`.
            Self::DemosaicConv
            | Self::DemosaicBilinear
            | Self::DemosaicBinning
            | Self::DemosaicMhc
            | Self::DemosaicFast => unreachable!("demosaic subtypes alias their parent"),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pipeline::IspBlock;

    const ALL: &[BlockKind] = &[
        BlockKind::RawInput,
        BlockKind::Unpack,
        BlockKind::Normalize,
        BlockKind::Cfa,
        BlockKind::Blc,
        BlockKind::BayerWb,
        BlockKind::Demosaic,
        BlockKind::DemosaicConv,
        BlockKind::DemosaicBilinear,
        BlockKind::DemosaicBinning,
        BlockKind::DemosaicMhc,
        BlockKind::DemosaicFast,
        BlockKind::Ccm,
        BlockKind::Tone,
        BlockKind::Gamma,
        BlockKind::Saturation,
        BlockKind::Ee,
        BlockKind::Fcs,
        BlockKind::Ldci,
        BlockKind::Sharpen,
        BlockKind::Vignetting,
        BlockKind::Bilateral,
        BlockKind::Colorspace,
        BlockKind::AutoContrast,
        BlockKind::Rotate,
        BlockKind::Display,
        BlockKind::StatsDownscale,
        BlockKind::ZoneStats,
        BlockKind::ChannelMeans,
        BlockKind::ToneStats,
        BlockKind::Histogram,
        BlockKind::Calibration,
        BlockKind::NoiseEstimate,
        BlockKind::Warp,
        BlockKind::Identity,
        BlockKind::BayerProc,
        BlockKind::Crop,
        BlockKind::ChromaticAberration,
        BlockKind::Depth,
        BlockKind::Downscale,
        BlockKind::Grayscale,
        BlockKind::HdrMerge,
        BlockKind::Plugin,
        BlockKind::Pyramid,
        BlockKind::Resize,
        BlockKind::SuperRes,
        BlockKind::TemporalDenoise,
        BlockKind::Watermark,
        BlockKind::WaveletDenoise,
        BlockKind::YuvInput,
        BlockKind::Pipeline,
    ];

    #[test]
    fn every_demosaic_algorithm_is_a_demosaic() {
        for &kind in ALL {
            if kind.parent() == Some(BlockKind::Demosaic) {
                assert!(kind.is_a(BlockKind::Demosaic), "{kind:?}");
                assert!(!kind.is_a(BlockKind::Ccm), "{kind:?}");
            }
        }
    }

    #[test]
    fn is_a_is_reflexive_and_transitive() {
        for &kind in ALL {
            assert!(kind.is_a(kind), "{kind:?}");
        }
        assert!(BlockKind::DemosaicMhc.is_a(BlockKind::Demosaic));
    }

    #[test]
    fn fused_raw_head_covers_its_primitive_stages() {
        use crate::blocks::{
            BlcBlock, CfaBlockPacked, NormalizeBlcUnpack32Cfa, NormalizeBlock, UnpackBlock,
        };

        let fused = NormalizeBlcUnpack32Cfa::new().kinds();
        let primitives: Vec<BlockKind> = [
            UnpackBlock::new().kinds(),
            NormalizeBlock::new().kinds(),
            CfaBlockPacked::new().kinds(),
            BlcBlock::new().kinds(),
        ]
        .concat();
        assert!(!primitives.is_empty());
        for kind in primitives {
            assert!(fused.contains(&kind), "fused head misses {kind:?}");
        }
    }

    #[test]
    fn multi_function_blocks_report_every_stage() {
        use crate::blocks::{DemosaicCcmBlock, EeBlock, ToneBlock};

        let tone = ToneBlock::new().kinds();
        assert!(tone.contains(&BlockKind::Tone));
        assert!(tone.contains(&BlockKind::Gamma));

        let demosaic_ccm = DemosaicCcmBlock::new(0).kinds();
        assert!(demosaic_ccm
            .iter()
            .any(|kind| kind.is_a(BlockKind::Demosaic)));
        assert!(demosaic_ccm.contains(&BlockKind::Ccm));

        assert_eq!(EeBlock::new().kinds(), &[BlockKind::Ee]);
    }

    #[test]
    fn every_block_in_a_profile_chain_is_classified() {
        use crate::profile::PipelineProfile;

        for profile in [
            PipelineProfile::LITE,
            PipelineProfile::MED,
            PipelineProfile::HEAVY,
            PipelineProfile::FUSED,
        ] {
            let mut blocks = profile.build_blocks(64, 64, 0);
            blocks.extend(profile.build_aux_blocks(64, 64));
            for block in &blocks {
                assert!(
                    !block.kinds().is_empty(),
                    "{} ({}) has no BlockKind classification",
                    block.id(),
                    profile.label
                );
            }
        }
    }

    #[test]
    fn aliases_are_unique_per_general_stage() {
        let mut seen = std::collections::BTreeMap::new();
        for &kind in ALL {
            let alias = kind.tensor_alias();
            let root = kind.parent().unwrap_or(kind);
            if let Some(previous) = seen.insert(alias, root) {
                assert_eq!(
                    previous, root,
                    "alias {alias} is shared by {previous:?} and {root:?}"
                );
            }
        }
        for &kind in ALL {
            if let Some(parent) = kind.parent() {
                assert_eq!(kind.tensor_alias(), parent.tensor_alias());
            }
        }
    }
}
