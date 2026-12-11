use crate::pipeline::IspBlock;

pub struct IspFusionPatterns;

impl IspFusionPatterns {
    /// Pattern 1: Normalize + BLC50 + UnpackCfa -> NormalizeBlcUnpackCfa
    /// This fuses three common operations into one for efficiency.
    pub fn pattern_normalize_blc_unpack_cfa() -> Vec<&'static str> {
        vec!["normalize", "blc50", "unpack_cfa"]
    }

    /// Pattern 2: CFA + DemosaicCcm -> DemosaicCcm
    /// CFA (sensor data extraction) + DemosaicCcm (demosaicing + CCM) fused
    pub fn pattern_cfa_demosaic_ccm() -> Vec<&'static str> {
        vec!["cfa", "demosaic_ccm"]
    }

    /// Pattern 3: UnpackCfa + Blc -> UnpackCfaWithBlc
    /// UnpackCfa with optional BLC fusion (already handled by DemosaicCcm)
    pub fn pattern_unpack_cfa_blc() -> Vec<&'static str> {
        vec!["unpack_cfa", "blc"]
    }

    /// Pattern 4: UnpackCfa -> UnpackCfa (identity pass-through)
    /// Used for pass-through optimization
    pub fn pattern_unpack_cfa_only() -> Vec<&'static str> {
        vec!["unpack_cfa"]
    }

    /// Pattern 5: Normalize -> Normalize (identity)
    /// Simple normalization pass-through
    pub fn pattern_normalize_only() -> Vec<&'static str> {
        vec!["normalize"]
    }

    /// Match a sequence of block IDs to a fused block kind.
    /// Returns the fused block's `IspBlock::id()` value (e.g. "isp.unpack_blc")
    /// on exact match, or `None` if no pattern matches.
    /// Primitive id sequence -> fused MNN op name.
    ///
    /// One table instead of a 70-arm `match`: it can be iterated for
    /// validation and documentation, and there is a single place to add a
    /// pattern.
    pub const PATTERNS: &'static [(&'static [&'static str], &'static str)] = &[
        (&["normalize", "blc50", "unpack_cfa"], "isp.unpack_blc"),
        (
            &["normalize", "blc", "unpack_cfa", "cfa"],
            "isp.unpack_packed",
        ),
        (&["normalize", "blc", "unpack_cfa"], "isp.unpack_blc"),
        (
            &["normalize", "blc", "cfa", "demosaic_ccm"],
            "isp.unpack_packed",
        ),
        (&["normalize", "blc", "cfa"], "isp.unpack_packed"),
        (&["normalize", "blc"], "isp.unpack_blc"),
        (&["normalize", "unpack_cfa"], "isp.unpack_packed"),
        (&["normalize", "blc50"], "isp.unpack_blc"),
        (&["blc50", "unpack_cfa"], "isp.unpack_blc"),
        (&["unpack_cfa", "cfa", "demosaic_ccm"], "isp.unpack_packed"),
        (&["unpack_cfa", "cfa"], "isp.unpack_packed"),
        (&["unpack_cfa", "demosaic_ccm"], "isp.unpack_packed"),
        (&["cfa", "demosaic_ccm"], "isp.demosaic_ccm"),
        (&["cfa", "demosaic"], "isp.demosaic_a"),
        (&["cfa", "bilateral"], "isp.demosaic_edge"),
        (&["bilateral", "ee"], "isp.ee"),
        (&["sharpen", "bilateral"], "isp.ee"),
        (&["fcs", "ee"], "isp.ee"),
        (&["ldci", "ee"], "isp.ee"),
        (&["ee", "fcs"], "isp.ee"),
        (&["ee", "ldci"], "isp.ee"),
        (&["awb", "wb"], "isp.awb"),
        (&["ae", "wb"], "isp.ae"),
        (&["ae", "awb"], "isp.ae"),
        (&["fcs", "tone"], "isp.tone"),
        (&["ldci", "tone"], "isp.tone"),
        (&["ee", "tone"], "isp.tone"),
        (&["vignetting", "lsc"], "isp.lsc"),
        (&["lsc", "colorspace"], "isp.colorspace"),
        (&["warp", "gamma"], "isp.gamma"),
        (&["display", "cfa"], "isp.display"),
        (&["fcs", "ldci"], "isp.ldci"),
        (&["fcs", "ldci", "ee"], "isp.ee"),
        (&["normalize"], "isp.normalize"),
        (&["blc50"], "isp.unpack_blc"),
        (&["blc"], "isp.unpack_blc"),
        (&["unpack_cfa"], "isp.unpack_packed"),
        (&["cfa"], "isp.pyramid"),
        (&["cfa", "bayer_wb"], "isp.fcs"),
        (&["bayer_wb"], "isp.awb"),
        (&["ccm"], "isp.fcs"),
        (&["demosaic_ccm"], "isp.demosaic_ccm"),
        (&["demosaic"], "isp.demosaic_debayer"),
        (&["demosaic_interp"], "isp.demosaic_interp"),
        (&["fcs"], "isp.fcs"),
        (&["ee"], "isp.ee"),
        (&["ldci"], "isp.ldci"),
        (&["ldci_a"], "isp.ldci_a"),
        (&["lsc"], "isp.lsc"),
        (&["tone"], "isp.tone"),
        (&["gamma"], "isp.gamma"),
        (&["vignetting"], "isp.vignetting"),
        (&["auto_contrast"], "isp.auto_contrast"),
        (&["bilateral"], "isp.bilateral"),
        (&["warp"], "isp.warp"),
        (&["display"], "isp.display"),
        (&["colorspace"], "isp.colorspace"),
        (&["saturation"], "isp.fcs"),
        (&["sharpen"], "isp.ee"),
        (&["wavelet_denoise"], "isp.demosaic_edge"),
        (&["pyramid"], "isp.pyramid"),
        (&["resize"], "isp.interp"),
        (&["adaptive_downscale"], "isp.interp"),
        (&["temporal_denoise"], "isp.fcs"),
        (&["hdr_tone"], "isp.tone"),
        (&["wb"], "isp.awb"),
        (&["ae"], "isp.ae"),
        (&["af_focus"], "isp.af_focus"),
        (&["calibration"], "isp.calibration"),
        (&["histogram"], "isp.histogram"),
        (&["tone_stats"], "isp.tone_stats"),
        (&["cal_stats"], "isp.calib_stats"),
    ];

    /// Match a sequence of block IDs to a fused block kind.
    /// Returns the fused block's `IspBlock::id()` value (e.g. "isp.unpack_blc")
    /// on exact match, or `None` if no pattern matches.
    pub fn match_fused(block_ids: &[&str]) -> Option<&'static str> {
        Self::PATTERNS
            .iter()
            .find(|(pattern, _)| *pattern == block_ids)
            .map(|(_, fused)| *fused)
    }

    /// Check if a sequence of block IDs matches any fused pattern.
    /// Returns the fused block's `IspBlock::id()` value, or None.
    /// Delegates to `match_fused`.
    pub fn check_fused(block_ids: &[&str]) -> Option<&'static str> {
        Self::match_fused(block_ids)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn patterns_are_unique_and_non_empty() {
        let mut seen = std::collections::HashSet::new();
        for (pattern, fused) in IspFusionPatterns::PATTERNS {
            assert!(!pattern.is_empty(), "empty pattern for {fused}");
            assert!(seen.insert(*pattern), "duplicate pattern {pattern:?}");
            assert!(fused.starts_with("isp."), "unexpected fused op {fused}");
        }
    }

    #[test]
    fn match_fused_agrees_with_the_table() {
        for (pattern, fused) in IspFusionPatterns::PATTERNS {
            assert_eq!(IspFusionPatterns::match_fused(pattern), Some(*fused));
        }
        assert_eq!(
            IspFusionPatterns::match_fused(&["not", "a", "pattern"]),
            None
        );
    }
}
