//! Stage planning for the direct Vulkan engine.
//!
//! The direct Vulkan engine runs one fused compute dispatch, so it cannot
//! execute a block chain node by node. This module reads the chain the engine
//! was built with and decides which of its stages the fused shader can apply,
//! which ones have no direct-Vulkan form yet, and what per-frame parameters
//! the shader needs.
//!
//! The fused profile (`PipelineProfile::FUSED`) is the reference: its chain is
//! head → LSC → demosaic+CCM → tone → EE → saturation → display. The shader
//! folds all of those into one pass; the stages it has no form for (the extra
//! statistics branches, cosmetic tail blocks) are reported as unsupported
//! rather than silently dropped.
//!
//! Stage ORDER deviates from the chain's: the chain
//! (`profile/chain/post.rs`) runs FCS → LDCI → EE → bilateral → … → sharpen →
//! wavelet → auto-contrast, while the shader evaluates
//! CA (geometric resample) → LDCI → wavelet → bilateral → EE → saturation →
//! colorspace → auto-contrast → grayscale (`isp_image_in.comp` `isp_pixel`;
//! crop is a geometry change applied to the output window, not a per-pixel
//! tail stage). The swaps are documented approximations: wavelet and
//! saturation commute exactly (both linear); EE, bilateral and colorspace do
//! not — on real frames the output can differ from a literal chain replay by
//! the size of those stages' neighbourhoods.

use crate::sys::{
    DvIspParams, DV_CS_HSV_TO_RGB, DV_CS_LAB_TO_RGB, DV_CS_RGB_TO_HSV, DV_CS_RGB_TO_LAB,
    DV_CS_RGB_TO_YCBCR, DV_CS_YCBCR_TO_RGB, DV_FLAG_AUTO_CONTRAST, DV_FLAG_BILATERAL, DV_FLAG_CA,
    DV_FLAG_CROP, DV_FLAG_EE, DV_FLAG_GRAYSCALE, DV_FLAG_ISP, DV_FLAG_LDCI, DV_FLAG_ROTATE_MASK,
    DV_FLAG_ROTATE_SHIFT, DV_FLAG_WARP, DV_FLAG_WAVELET,
};
use cam_isp::blocks::BayerMode;
use cam_isp::contracts::{BlockKind, ColorSpace, StageTuning};
use cam_isp::controller::IspController;
use cam_isp::engine::ProcessParams;
use cam_isp::pipeline::IspBlock;

/// Map a block conversion mode onto its `DV_CS_*` selector.
fn colorspace_selector(mode: ColorSpace) -> u32 {
    match mode {
        ColorSpace::RgbToHsv => DV_CS_RGB_TO_HSV,
        ColorSpace::HsvToRgb => DV_CS_HSV_TO_RGB,
        ColorSpace::RgbToLab => DV_CS_RGB_TO_LAB,
        ColorSpace::LabToRgb => DV_CS_LAB_TO_RGB,
        ColorSpace::RgbToYCbCr => DV_CS_RGB_TO_YCBCR,
        ColorSpace::YCbCrToRgb => DV_CS_YCBCR_TO_RGB,
    }
}

/// Reorder channel-ordered black levels `[R, Gr, Gb, B]` into physical plane
/// order (TL, TR, BL, BR) — the order the fused shader indexes `blc[site]`
/// by. R and B follow [`cam_isp::bayer_planes::plane_channels`]; the two
/// green planes are the diagonal pair (one per row), and the convention both
/// blc producers document is Gr = the green in R's row, Gb = the green in
/// B's row. RGGB reduces to the identity.
fn blc_by_plane(blc: &[f32; 4], pattern: i32) -> [f32; 4] {
    let planes = cam_isp::bayer_planes::plane_channels(pattern);
    let red_row = planes.iter().position(|&c| c == 0).unwrap_or(0) >> 1;
    std::array::from_fn(|plane| match planes[plane] {
        0 => blc[0],
        2 => blc[3],
        _ => {
            if plane >> 1 == red_row {
                blc[1]
            } else {
                blc[2]
            }
        }
    })
}

/// Stages of a block chain the direct Vulkan fused shader can apply.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct DirectVulkanStages {
    /// RAW unpack, black level, normalisation and CFA quad extraction.
    ///
    /// A chain may carry more than one `Blc` slot — HEAVY/PRO emit a second
    /// `BlcBlock` ("dpc", the bad-pixel slot) next to the black-level one —
    /// and both are the same block class: a `Sub(cfa, blc_vals)+Clip`
    /// subtraction, not a median filter (blocks/blc.rs). The head applies
    /// the subtraction once, which is the physically correct single
    /// subtraction; the primitive chain's two BlcBlocks subtract twice, the
    /// same double-subtraction the fused head avoids by folding BLC into
    /// itself (profile/chain/core.rs).
    pub head: bool,
    /// Lens-shading correction on the Bayer quad.
    pub lsc: bool,
    /// Bayer demosaic (box footprint, includes the CFA quad).
    ///
    /// The chain's demosaic blocks are point/box reconstructions —
    /// `DemosaicBlock` is a Conv 1x1 `[3,4,1,1]` over the CFA quad
    /// (blocks/demosaic.rs) and `DemosaicCcmBlock` fuses that with the CCM —
    /// and the fused shader's per-plane box footprint reproduces both exactly.
    /// `BayerProcBlock` (BuiltinDemosaic/FullProc modes) lands here too: its
    /// Conv 1x1 weights are the same `[3,4,1,1]` box form
    /// (blocks/bayer_proc.rs demosaic_weights) — see its classify arm.
    /// Neither carries an edge-directed option, so there is no quality mode to
    /// replicate for chain parity: the edge-directed algorithms that exist
    /// (`demosaic_malvar` in src/demosaic.rs, which `CpuEngine` uses; the MHC
    /// `BayerDemosaicBlock`; `DemosaicInterpBlock`) are outside the profile
    /// chains — `build_blocks` never pushes them, and `DemosaicQuality::Edge`
    /// is a profile field the chain builder does not consume. An edge-directed
    /// form in the fused window would also need a separate 1:1 code path
    /// (the window is also the downscaler), per-site correction kernels and a
    /// device-validated parity run. Note the classifier maps every demosaic
    /// subtype onto this stage via `is_a`; a chain that starts emitting
    /// `BayerDemosaicBlock` (MHC) would be classified here while the shader
    /// still runs the box form — revisit then.
    ///
    /// The quality gap is measured, not hidden: the CPU engine's reference
    /// demosaic IS the edge-directed Malvar form, and the device parity test
    /// compares box-vs-Malvar on a smooth frame with explicit difference
    /// bounds (tests/test_direct_vulkan_ahb.rs).
    pub demosaic: bool,
    /// White balance folded into the demosaic.
    pub white_balance: bool,
    /// Colour-correction matrix.
    pub ccm: bool,
    /// False Color Suppression (`FcsBlock`).
    ///
    /// The chain block is `Mul(gain)+Add(bias)` with runtime tensors, and the
    /// engine feeds `gain` = the CCM diagonal and `bias` = the tone brightness
    /// (`mnnengine/tensors/defaults.rs`, `write_isp_overrides`). The fused
    /// shader's CCM stage already applies the full matrix — whose diagonal is
    /// exactly that gain — and its tone stage applies that brightness once, so
    /// the CCM + tone stages ARE the direct form of FCS. A second pass would
    /// double-apply the diagonal and the brightness; this flag records that
    /// the chain's FCS slot is satisfied, not that the shader runs an extra
    /// stage. (The `CpuEngine`'s fixed pipeline runs a different algorithm —
    /// edge-aware chroma suppression, `isp_ops::apply_fcs` — which the fused
    /// engine does not replicate; the parity tolerances document that gap.)
    pub fcs: bool,
    /// Tone curve and gamma encode.
    pub tone: bool,
    /// Edge enhancement: the unsharp laplacian on the tone-mapped colour.
    /// `EeBlock` and `SharpenBlock` both map here (the shader applies one
    /// laplacian; a chain carrying both is sharpened once, not twice).
    pub ee: bool,
    /// Local dynamic contrast (`LdciBlock`): the 9x9 box-mean contrast
    /// stretch over the tone-mapped colour, strength from
    /// `isp.sharpen.radius` like the MNN binder.
    pub ldci: bool,
    /// Wavelet denoise (`WaveletDenoiseBlock`): the block's emitted ONNX is
    /// a single 3x3 AveragePool, so the direct form is the same 3x3 box mean.
    pub wavelet: bool,
    /// Auto contrast (`AutoContrastBlock`): the gated lift/S-curve/clip
    /// phases; the shader flag rides only when a phase is active.
    pub auto_contrast: bool,
    /// Orientation permutation (`RotateBlock`): the mode rides in `flags`
    /// and the shader maps the output pixel through the block's
    /// Transpose/Gather decomposition.
    pub rotate: bool,
    /// Bilateral denoise (`BilateralBlock`): the single-pass Gaussian
    /// bilateral approximation of the block's box-cascade joint bilateral,
    /// with the range sigma and kernel selector from the block's
    /// constructor riding in `config_y`.
    pub bilateral: bool,
    /// Colour-space conversion (`ColorSpaceBlock`): the mode rides in the
    /// `flags` selector sub-field; the shader mirrors the block's helpers.
    pub colorspace: bool,
    /// Grayscale (`GrayscaleBlock`): the block's Conv(1x1, 3→1) luma
    /// (blocks/grayscale.rs:128-137) replicated into every channel — the
    /// fused display contract is three-channel, so the single-channel luma
    /// tensor has no other direct form.
    pub grayscale: bool,
    /// Crop geometry (`AspectCropBlock`): the block's Slice keeps the
    /// top-left `target_h × target_w` sub-rectangle (the docstring says
    /// "center-crop", the emitted ONNX is an origin slice — the shader
    /// mirrors the ONNX). The output geometry maps 1:1 onto the input's
    /// top-left corner; the caller declares the crop rectangle as the
    /// output geometry.
    pub crop: bool,
    /// Chromatic aberration (`ChromaticAberrationBlock`): the per-channel
    /// radial resample. The block's grids are analytically derivable from
    /// the constructor strength, so the shader regenerates them over the
    /// sampled geometry; the strength rides in the `flags` sub-field.
    pub chromatic_aberration: bool,
    /// Warp (`WarpGridBlock` / EIS grid): the output-frame geometric stage.
    /// The per-frame sampling grid is `[out_h * out_w * 2]` f32 — too large for
    /// the 128-byte push block — so it rides a storage-buffer binding backed by
    /// a persistent host-visible staging buffer, uploaded per dispatch through
    /// the `run_*_isp` FFI grid params. `grid` availability is read from
    /// `ProcessParams::warp_grid`; the stage applies only when a grid is
    /// present, else it stays out of `DV_FLAG_WARP` and the shader skips it.
    pub warp: bool,
    /// Saturation around luma.
    pub saturation: bool,
    /// Display conversion to the output format.
    pub display: bool,
    /// Resampling to the output geometry.
    ///
    /// Set when the chain carries an explicit downscale/resize stage (the
    /// post-CCM RGB tail, LITE's declared working size). The demosaic's 2x
    /// reduction and the orientation rotate are not stages of their own:
    /// they are part of the base geometry the shader always maps through
    /// `max(in/out, 2)` windows, and they are what
    /// [`DirectVulkanPlan::display_extent`] describes.
    pub downscale: bool,
    /// Coarse luma histogram and CFA channel means.
    pub stats: bool,
}

impl DirectVulkanStages {
    /// Every stage the fused shader implements.
    pub const SHADER: Self = Self {
        head: true,
        lsc: true,
        demosaic: true,
        white_balance: true,
        ccm: true,
        fcs: true,
        tone: true,
        ee: true,
        ldci: true,
        wavelet: true,
        auto_contrast: true,
        rotate: true,
        bilateral: true,
        colorspace: true,
        grayscale: true,
        crop: true,
        chromatic_aberration: true,
        warp: true,
        saturation: true,
        display: true,
        downscale: true,
        stats: true,
    };
}

/// What the direct Vulkan engine can do with the chain it was built with.
///
/// No `Eq`: the tuning carries `f32` fields.
#[derive(Debug, Clone, Default, PartialEq)]
pub struct DirectVulkanPlan {
    /// Stages present in the chain and supported by the fused shader.
    pub stages: DirectVulkanStages,
    /// Stages present in the chain with no direct-Vulkan form yet.
    pub unsupported: Vec<String>,
    /// Constructor tuning reported by the chain's blocks (first non-`None`
    /// value per field wins; a real chain carries at most one of each —
    /// `profile/chain/post.rs` pushes every slot once). A hand-built chain
    /// with two blocks of a tuned kind (e.g. two `ColorSpaceBlock`s) applies
    /// only the first mode and still reports the stage applied.
    pub tuning: StageTuning,
    /// The `RotateBlock` mode the chain declares (0 = none). Read through
    /// [`IspBlock::rotate_mode`], the same channel the Burn engine uses.
    pub rotate_mode: i32,
    /// Final display geometry `(width, height)` the chain declares, in chain
    /// order: of the geometry stages that report
    /// [`IspBlock::declared_extents`] (`RotateBlock`, then `DisplayBlock`), the
    /// last one wins - `DisplayBlock` is the tail stage, with the post-CCM
    /// downscale and orientation already applied. `None` for a hand-built
    /// chain with no display stage.
    ///
    /// This is the geometry the fused shader must write: `isp_color` maps an
    /// output pixel onto the Bayer frame with a `max(in/out, 2)`-wide window,
    /// so declaring the chain's RGB extent is what folds demosaic (and any
    /// requested tail downscale) into the one dispatch. See
    /// [`DirectVulkanPlan::params`].
    pub display_extent: Option<(u32, u32)>,
}

impl DirectVulkanPlan {
    /// Classify the chain the engine receives from `IspEngine::build`.
    ///
    /// Blocks are not linked through `next()` in this codebase: the pipeline
    /// builder hands the engine the head plus the remaining blocks as a slice
    /// (`pipeline/build.rs`), so the order of `rest` is the chain order.
    pub fn from_blocks(head: &dyn IspBlock, rest: &[Box<dyn IspBlock>]) -> Self {
        let mut plan = Self::default();
        plan.classify(head);
        for block in rest.iter().take(Self::MAX_CHAIN) {
            plan.classify(block.as_ref());
        }
        plan
    }

    /// Upper bound on a chain walk; real profiles stay well under this.
    pub const MAX_CHAIN: usize = 512;

    fn classify(&mut self, block: &dyn IspBlock) {
        // Constructor tuning reaches the plan through the stage-tuning
        // channel; the first non-`None` value per field wins (a real chain
        // carries at most one block of each kind).
        let tuning = block.stage_tuning();
        if self.tuning.bilateral.is_none() {
            self.tuning.bilateral = tuning.bilateral;
        }
        if self.tuning.auto_contrast.is_none() {
            self.tuning.auto_contrast = tuning.auto_contrast;
        }
        if self.tuning.colorspace.is_none() {
            self.tuning.colorspace = tuning.colorspace;
        }
        if self.tuning.bayer_proc.is_none() {
            self.tuning.bayer_proc = tuning.bayer_proc;
        }
        if self.tuning.ca_strength.is_none() {
            self.tuning.ca_strength = tuning.ca_strength;
        }
        if self.rotate_mode == 0 {
            if let Some(mode) = block.rotate_mode() {
                self.rotate_mode = mode;
            }
        }
        // The chain's geometry is declared by its geometry stages, in order:
        // `RotateBlock` declares the swap, `DisplayBlock` the final display
        // extent. The last declaration is the output the shader must write.
        // Only those two stages are read: the statistics branches appended
        // after the display (`build_aux_blocks`) also declare extents, but for
        // their reduced tensors.
        let kinds = block.kinds();
        if block.rotate_mode().is_some() || kinds.iter().any(|k| k.is_a(BlockKind::Display)) {
            if let Some((_, (out_h, out_w))) = block.declared_extents() {
                if out_h > 0 && out_w > 0 {
                    self.display_extent = Some((out_w as u32, out_h as u32));
                }
            }
        }
        if kinds.is_empty() {
            // Blocks that report no kind (e.g. `AdaptiveDownscaleBlock`) are
            // recognised by what they do.
            let id = block.id().to_ascii_lowercase();
            if id.contains("downscale") || id.contains("resize") {
                self.stages.downscale = true;
            }
            return;
        }
        for &kind in kinds {
            self.classify_kind(kind);
        }
    }

    fn classify_kind(&mut self, kind: BlockKind) {
        let stages = &mut self.stages;
        if kind.is_a(BlockKind::RawInput)
            || kind.is_a(BlockKind::Unpack)
            || kind.is_a(BlockKind::Normalize)
            || kind.is_a(BlockKind::Cfa)
            || kind.is_a(BlockKind::Blc)
        {
            stages.head = true;
        } else if kind.is_a(BlockKind::Demosaic) {
            stages.demosaic = true;
        } else if kind.is_a(BlockKind::BayerWb) {
            stages.white_balance = true;
        } else if kind.is_a(BlockKind::Ccm) {
            stages.ccm = true;
        } else if kind.is_a(BlockKind::Fcs) {
            // Covered by the CCM + tone stages: the block's runtime gain is
            // the CCM diagonal and its bias is the tone brightness, both of
            // which the fused shader already applies once (see
            // `DirectVulkanStages::fcs`). No extra pass — that would
            // double-apply them.
            stages.fcs = true;
        } else if kind.is_a(BlockKind::Tone) || kind.is_a(BlockKind::Gamma) {
            stages.tone = true;
        } else if kind.is_a(BlockKind::Ee) || kind.is_a(BlockKind::Sharpen) {
            stages.ee = true;
        } else if kind.is_a(BlockKind::Ldci) {
            stages.ldci = true;
        } else if kind.is_a(BlockKind::WaveletDenoise) {
            stages.wavelet = true;
        } else if kind.is_a(BlockKind::AutoContrast) {
            stages.auto_contrast = true;
        } else if kind.is_a(BlockKind::Rotate) {
            stages.rotate = true;
        } else if kind.is_a(BlockKind::Bilateral) {
            stages.bilateral = true;
        } else if kind.is_a(BlockKind::Colorspace) {
            stages.colorspace = true;
        } else if kind.is_a(BlockKind::Grayscale) {
            stages.grayscale = true;
        } else if kind.is_a(BlockKind::Crop) {
            stages.crop = true;
        } else if kind.is_a(BlockKind::ChromaticAberration) {
            // The radial grids are analytically derivable from the
            // constructor strength (generate_ca_grids), so the shader
            // regenerates them over the sampled geometry. A block built
            // without with_radial_correction reports no strength and emits
            // GridSample nodes referencing grid inputs it never declares —
            // no direct form.
            if self.tuning.ca_strength.is_some() {
                stages.chromatic_aberration = true;
            } else if !self.unsupported.contains(&format!("{kind:?}")) {
                self.unsupported.push(format!("{kind:?}"));
            }
        } else if kind.is_a(BlockKind::Warp) {
            // The per-frame sampling grid IS obtainable as data:
            // `ProcessParams::warp_grid` is set every frame by the app's EIS
            // stabilizer (anw) and the CPU engine consumes it (`warp_image`).
            // The direct form now exists: a storage-buffer binding on every
            // ISP descriptor layout, a persistent host-visible staging buffer
            // (allocated once per context, memcpy per dispatch), and an FFI
            // grid param on all four `run_*_isp` entries. Whether the stage
            // actually runs this frame is decided in `params()` from
            // `p.warp_grid` — no grid means `DV_FLAG_WARP` stays clear and the
            // shader falls back to the nominal sample, so a Warp block without
            // a grid degrades gracefully instead of being silently dropped.
            stages.warp = true;
        } else if kind.is_a(BlockKind::BayerProc) {
            // BayerProcBlock is a mode-flexible head+demosaic. Its
            // BuiltinDemosaic graph is Cast -> SpaceToDepth -> Conv 1x1
            // [3,4,1,1] box weights — identical to DemosaicBlock's
            // (blocks/demosaic.rs conv_weights) — then Clip, so the fused
            // head+demosaic stages ARE its direct form. FullProc folds the
            // same BLC/WB/CCM values the fused head/wb/ccm stages apply
            // from the push constants (blocks/bayer_proc.rs nodes(),
            // full_weights()), so it satisfies those slots too. The
            // Int16Direct mode is the exception: it forwards the raw CFA
            // quad as INT16 [1,4,H/2,W/2] — an input/output-format variant
            // the BGRA display path has no form for.
            match self.tuning.bayer_proc {
                Some(BayerMode::Int16Direct) => {
                    if !self.unsupported.contains(&format!("{kind:?}")) {
                        self.unsupported.push(format!("{kind:?}"));
                    }
                }
                _ => {
                    stages.demosaic = true;
                    if self.tuning.bayer_proc == Some(BayerMode::FullProc) {
                        stages.white_balance = true;
                        stages.ccm = true;
                    }
                }
            }
        } else if kind.is_a(BlockKind::Saturation) {
            stages.saturation = true;
        } else if kind.is_a(BlockKind::Display) {
            stages.display = true;
        } else if kind.is_a(BlockKind::Vignetting) {
            stages.lsc = true;
        } else if kind.is_a(BlockKind::Downscale) || kind.is_a(BlockKind::Resize) {
            stages.downscale = true;
        } else if kind.is_a(BlockKind::StatsDownscale)
            || kind.is_a(BlockKind::Histogram)
            || kind.is_a(BlockKind::ChannelMeans)
            || kind.is_a(BlockKind::ToneStats)
            || kind.is_a(BlockKind::ZoneStats)
            || kind.is_a(BlockKind::Calibration)
        {
            // The stats pass covers the shared pre-pool and every reduction the
            // aux chain asks for: the histogram and channel means are the
            // shader's direct outputs, and the tone stats, zone means and
            // calibration statistics are folded from its readback on the host.
            stages.stats = true;
        } else if kind.is_a(BlockKind::Identity) {
            // Statistics taps and elided stage slots: nothing to run.
        } else {
            // The remaining kinds have no direct-Vulkan form yet, each for a
            // concrete reason. Fcs is no longer here: its gain/bias are the
            // CCM diagonal and the tone brightness, which the fused CCM +
            // tone stages already apply — see `DirectVulkanStages::fcs`.
            // Ldci, WaveletDenoise, AutoContrast, Rotate, Bilateral,
            // Colorspace, Grayscale, Crop and ChromaticAberration are no
            // longer here either: they landed as fused stages (or, for
            // BayerProc's demosaic modes, as the existing head/demosaic/
            // wb/ccm stages) — see `DirectVulkanStages` and the shader's
            // stage functions.
            //   * Warp - now HAS a direct form (classify_kind sets
            //     `stages.warp`): a storage-buffer binding (binding 2) on every
            //     ISP descriptor layout, a persistent host-visible staging
            //     buffer allocated once per context and memcpy'd per dispatch
            //     (fence-safe because every submit waits synchronously), and an
            //     FFI grid param (ptr + w/h) on all four `run_*_isp` entries.
            //     `params()` sets `DV_FLAG_WARP` only when `p.warp_grid` is
            //     present; without a grid the flag stays clear and the shader
            //     falls back to the nominal sample — a Warp block without a grid
            //     degrades gracefully instead of being silently dropped.
            //
            //     Two semantic questions were resolved for the implementation
            //     (both still need a device run to confirm):
            //     1. Grid domain: the grid is output geometry
            //        `[out_h * out_w * 2]` of (u, v) in [-1, 1], one pair per
            //        output pixel, a normalized position over the INPUT
            //        geometry (align_corners=0 inverse:
            //        source = (g + 1) * extent / 2 - 0.5). The stabilizer's
            //        grid is sensor geometry over the sensor-oriented frame
            //        `[in_h * in_w * 2]`; when in != out geometry the host must
            //        resample it to output geometry before upload — that
            //        resample is not part of this engine (device question #1).
            //     2. Timing: warp-after-demosaic (bilinear RGB over the
            //        tone-mapped domain), matching the CPU `warp_image`/
            //        GridSample(mode=linear, padding=border, align_corners=0)
            //        reference. Warp-at-input-sampling (box-footprint raw) is
            //        the documented deviation (device question #2).
            //     WARP replaces the base `isp_src_color` sample and takes
            //     precedence over CA (mutually exclusive geometric resamples);
            //     tail stages run on the warped result (neighbourhood
            //     approximation documented in the shader).
            //     Scope note: no profile chain emits a Warp kind — the
            //     `use_warp` slot is a `CcmBlock` instance (chain/tone.rs) — so
            //     this entry guards hand-built chains, not a shipped profile.
            //   * HdrMerge - mathematically unavailable in one dispatch, not
            //     merely unwired: the block's blend is
            //     `under*w_under + neutral*w_neutral + over*w_over` with the
            //     weight maps `w_over = clip(2*lum_neutral)`,
            //     `w_under = 1 - w_over`, `w_neutral = 1 - 2*|lum_neutral -
            //     0.5|` taken from THREE distinct exposure frames (neutral is
            //     the graph input; under/over are extra inputs,
            //     blocks/hdr_merge.rs). A single-pass approximation over one
            //     frame can only evaluate the identity — one exposure has
            //     nothing to merge with — which is the absence of the stage,
            //     not an approximation of it. The direct engine processes one
            //     frame per dispatch and has no multi-frame input path. The
            //     product HDR flow does not need it here either: the HDR
            //     profile merges on the async capture worker (HdrCaptureQueue:
            //     Align -> Merge -> Neural Enhance -> Encode) outside the ISP
            //     chain, and no profile chain emits an HdrMergeBlock.
            //   * Pipeline - the WHOLE profile's single-dispatch shape: the
            //     chain IS one `isp.pipeline` op (MNN's own fused op, with its
            //     stage mask, white-level scaling and fit/letterbox resample).
            //     The direct shader is a different fused implementation with
            //     its own stage set and approximations, so a WHOLE chain is
            //     reported unsupported rather than silently reinterpreted.
            //   * The remaining kinds are specialised blocks no profile
            //     chain emits — `build_blocks` never pushes them — each
            //     with a concrete structural gap, reported by label:
            //   * YuvInput - the YUV_420_888/NV12/NV21 plane input
            //     contract (blocks/yuv_input.rs). The DV engine's input
            //     path is the RAW16 AHB buffer/image; a YUV head is a
            //     different input format the C++ import path does not
            //     provide. (The YuvToRgbBlock that follows it reports
            //     Colorspace and classifies above, but the chain still
            //     lacks a YUV input.)
            //   * NoiseEstimate - the block's product is a per-pixel
            //     [1,1,H,W] luma-Laplacian noise map (blocks/
            //     noise_estimate.rs nodes(): Conv 3->1 luma, 3x3
            //     Laplacian, Abs, AvgPool, Mul scale) consumed by
            //     adaptive denoise OUTSIDE the dispatch. The fused engine
            //     has no side-output path and no consumer for it; the
            //     stats readback's noise surrogate (calibration
            //     frame_noise) is a different measurement — raw CFA plane
            //     variance, not the luma-Laplacian local mean — so it is
            //     not an equivalent direct form.
            //   * Depth - StereoDepthBlock needs a second (right-eye)
            //     frame input and produces a [1,1,H,W] disparity map
            //     (blocks/stereo_depth.rs). The direct engine processes
            //     one frame per dispatch with a single input binding.
            //   * Plugin - an arbitrary runtime .onnx model with no fixed
            //     semantics (blocks/plugin.rs); the fused shader has a
            //     fixed stage set.
            //   * Pyramid - PyramidBlock is a Conv(2x2, stride 2) box
            //     average halving the frame into a side [1,3,H/2,W/2]
            //     tensor for the DeshakeEngine's block matching (blocks/
            //     pyramid.rs), and LaplacianPyramidBlock is a multi-level
            //     Gaussian/Laplacian decomposition with upsampling
            //     reconstruction (blocks/laplacian_pyramid.rs). Both
            //     produce side/multi-scale tensors; the fused display
            //     dispatch writes one BGRA frame at the declared geometry
            //     and has no side-output or multi-level path. (The fused
            //     downscale stage resamples the display frame itself — a
            //     different contract.)
            //   * SuperRes - multi-frame fusion: N frame inputs with
            //     contrast-weighted averaging (blocks/super_res.rs). One
            //     frame per dispatch.
            //   * TemporalDenoise - needs the previous frame as a second
            //     input (blocks/temporal_denoise.rs input_tensors()); one
            //     frame per dispatch, no frame-history buffer.
            //   * Watermark - the blend is out = c + alpha*(wm - c) with
            //     the watermark colour the runtime extra input wm_rgb
            //     [1,3,1,1] (blocks/watermark.rs extra_inputs()), which
            //     the block declares with no default and does not retain.
            //     The fused push block sits at its 128-byte minimum with
            //     config.y consumed through bit 30, and the engine has no
            //     watermark colour/texture upload path: the blend has no
            //     defined direct form without a reachable wm.
            //
            // With these entries the table is complete: every `BlockKind` is
            // either classified onto a stage above or covered by one of the
            // documented reasons here.
            let label = format!("{kind:?}");
            if !self.unsupported.contains(&label) {
                self.unsupported.push(label);
            }
        }
    }

    /// Whether every stage of the chain has a direct-Vulkan form.
    pub fn is_shader_complete(&self) -> bool {
        self.unsupported.is_empty()
    }

    /// Output extent `(width, height)` this plan writes, when the chain fixes
    /// it.
    ///
    /// The display geometry the chain declares, except for a crop chain: the
    /// crop rectangle is the caller's declaration (`ProcessParams::target_*`),
    /// which the plan cannot know. `None` means the caller's target stays
    /// authoritative.
    pub fn output_extent(&self) -> Option<(u32, u32)> {
        if self.stages.crop {
            return None;
        }
        self.display_extent
    }

    /// Build the shader's parameter block for one frame.
    ///
    /// Values come from [`ProcessParams`] first; `controller` fills the ones
    /// the caller left at their neutral default (the app's worker does not
    /// attach the controller to `ProcessParams`, but the engine shares it).
    pub fn params(&self, p: &ProcessParams<'_>, controller: Option<&IspController>) -> DvIspParams {
        let fallback_ccm = controller.map(|c| c.get_ccm());
        let fallback_awb = controller.map(|c| c.get_awb_gains());
        let fallback_tone = controller.map(|c| c.get_tone_params());
        let fallback_lsc = controller.map(|c| c.lsc_strength);

        let isp = p.isp_params.as_ref();

        // Both blc producers are channel-ordered [R, Gr, Gb, B] (anw's
        // `black_level()` and the isp_params fallback alike), while the
        // shader indexes `blc` by physical CFA site — reorder by the
        // sensor's pattern (the same class as the WB fix below; RGGB is
        // the identity).
        let blc = p
            .blc_values
            .or_else(|| isp.map(|i| [i.blc.r, i.blc.gr, i.blc.gb, i.blc.b]))
            .map(|b| blc_by_plane(&b, p.bayer_pattern));

        let awb = p
            .awb_gains
            .or_else(|| isp.map(|i| [i.wb.r, i.wb.g, i.wb.b]).or(fallback_awb));
        // The shader indexes `wb` by physical CFA plane (TL/TR/BL/BR), so the
        // [R, G, B] AWB gains must be reordered by the sensor's pattern; a
        // hardcoded RGGB order lands on the wrong sites of a GBRG/BGGR sensor.
        let wb = p
            .bayer_gains
            .or_else(|| awb.map(|g| cam_isp::bayer_planes::gains_by_plane(&g, p.bayer_pattern)));

        let ccm = p
            .ccm_matrix
            .or_else(|| isp.map(|i| i.ccm.matrix))
            .or(fallback_ccm);

        let tone = &p.tone_params;
        let tone_fallback = fallback_tone.unwrap_or_default();
        // Frame metadata (`IspParams`) sits between the caller's ProcessParams
        // and the controller: an explicit value wins, then the HAL's per-frame
        // tuning, then the shared controller. A neutral value means "not set"
        // at every level.
        let isp_tone = isp.map(|i| i.tone.clone());
        let isp_saturation = isp.map(|i| i.saturation.factor);
        // A neutral 1.0 gamma/saturation means "not set" here: the FUSED
        // profile applies gamma 2.2 and the controller's default is 2.2.
        let gamma = if tone.gamma > 1.0 {
            tone.gamma
        } else if let Some(gamma) = isp_tone.as_ref().map(|t| t.gamma).filter(|g| *g > 1.0) {
            gamma
        } else {
            tone_fallback.gamma
        };
        let saturation = if (tone.saturation - 1.0).abs() > f32::EPSILON {
            tone.saturation
        } else if let Some(saturation) = isp_saturation.filter(|s| (*s - 1.0).abs() > f32::EPSILON)
        {
            saturation
        } else {
            tone_fallback.saturation
        };

        let lsc_strength = p
            .lsc_gains
            .and_then(|g| g.first().copied())
            .or_else(|| isp.map(|i| i.lens.vignetting_strength).filter(|s| *s > 0.0))
            .or(fallback_lsc)
            .unwrap_or(0.0);

        // The flags are the shader's stage mask: the fused ISP bit turns the
        // preview into the ISP pass, and each optional stage adds its own bit.
        // An empty plan stays the legacy preview.
        let mut flags = if self.stages == DirectVulkanStages::default() {
            0
        } else {
            DV_FLAG_ISP
        };
        if self.stages.ee {
            flags |= DV_FLAG_EE;
        }
        if self.stages.ldci {
            flags |= DV_FLAG_LDCI;
        }
        if self.stages.wavelet {
            flags |= DV_FLAG_WAVELET;
        }
        // The auto-contrast phases the block would emit nodes for: the block
        // gates each phase on its constructor values (blocks/auto_contrast.rs
        // 141-200), and an all-neutral block emits nothing — the shader must
        // not pay a pass for it either.
        let (ac_lift, ac_contrast, ac_compress) = self
            .tuning
            .auto_contrast
            .map(|(contrast, lift, compress)| {
                (lift > 0.01, (contrast - 1.0).abs() > 0.01, compress > 0.01)
            })
            .unwrap_or((false, false, false));
        if ac_lift || ac_contrast || ac_compress {
            flags |= DV_FLAG_AUTO_CONTRAST;
        }
        if self.stages.rotate && self.rotate_mode != 0 {
            flags |= (self.rotate_mode as u32 & DV_FLAG_ROTATE_MASK) << DV_FLAG_ROTATE_SHIFT;
        }
        if self.stages.bilateral {
            flags |= DV_FLAG_BILATERAL;
        }
        if self.stages.grayscale {
            flags |= DV_FLAG_GRAYSCALE;
        }
        if self.stages.crop {
            flags |= DV_FLAG_CROP;
        }
        if self.stages.chromatic_aberration {
            flags |= DV_FLAG_CA;
        }
        // The warp stage runs only when a grid is actually present this frame;
        // without one `DV_FLAG_WARP` stays clear and the shader falls back to
        // the nominal sample (no silent mis-warp). The grid itself travels out
        // of band: `p.warp_grid` + `out_width/out_height` are passed to the
        // `run_*_isp` FFI entries and staged to binding 2 per dispatch.
        // The stabilizer's grid carries one sample per INPUT pixel, but the
        // shader indexes it by output pixel. When the display geometry differs
        // from the input geometry (the normal case: demosaic halves it and a
        // 90/270 turn swaps it) the host must resample the grid to the output
        // geometry first - a step this engine does not implement (device
        // question #1 in `classify_kind`'s Warp arm). Leaving the flag clear
        // degrades to the nominal sample exactly like a Warp block without a
        // grid, instead of mis-indexing the grid.
        let grid_fits_output = match self.output_extent() {
            Some((w, h)) => (w, h) == (p.width.max(1), p.height.max(1)),
            None => true,
        };
        if self.stages.warp && p.warp_grid.is_some() && grid_fits_output {
            flags |= DV_FLAG_WARP;
        }
        // The colour-space selector rides in its own flags sub-field; a chain
        // whose block did not report its mode (no stage tuning) leaves it at
        // DV_CS_NONE rather than guessing a conversion.
        let colorspace = if self.stages.colorspace {
            self.tuning.colorspace.map(colorspace_selector)
        } else {
            None
        };

        // The shader writes the chain's display geometry, not the caller's
        // target: the fused ISP reproduces the chain, and the chain's tail
        // (demosaic -> optional post-CCM downscale -> orientation) is what
        // defines the output extent. `ProcessParams::target_width/height` is
        // only a fallback for a hand-built chain with no display stage. The
        // crop stage is the exception: its rectangle is a caller contract
        // (the shader maps output pixels 1:1 onto the input's top-left
        // corner), so the caller's declared geometry stays authoritative.
        let (out_width, out_height) = self
            .output_extent()
            .unwrap_or((p.target_width.max(1), p.target_height.max(1)));

        let mut params = DvIspParams {
            in_width: p.width.max(1),
            in_height: p.height.max(1),
            out_width,
            out_height,
            flags,
            config_y: p.bayer_pattern.clamp(0, 3) as u32,
            input_stride_bytes: p.input_row_stride.max(p.width.saturating_mul(2)),
            sensor_max: p.sensor_max,
            blc: blc.unwrap_or([0.0; 4]),
            wb: wb.unwrap_or([1.0; 4]),
            ccm: ccm.unwrap_or([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]),
            gamma,
            contrast: tone.contrast,
            brightness: tone.brightness,
            saturation,
            lsc_strength,
            exposure: controller.map(|c| c.exposure_gain).unwrap_or(1.0),
            ..DvIspParams::default()
        };
        if self.stages.ldci {
            // The MNN binder feeds LdciBlock/strength from isp.sharpen.radius
            // floored at 0.1 (defaults.rs write_isp_overrides), or 1.0 on the
            // default path when no frame metadata is attached.
            params.set_ldci_strength(isp.map(|i| i.sharpen.radius.max(0.1)).unwrap_or(1.0));
        }
        if ac_lift || ac_contrast || ac_compress {
            params.set_ac_gates(ac_lift, ac_contrast, ac_compress);
            // AutoContrast/lift <- isp.tone.black_crush (the MNN binder).
            params.set_ac_lift(isp.map(|i| i.tone.black_crush).unwrap_or(0.0));
        }
        if self.stages.bilateral {
            if let Some((sigma, kernel)) = self.tuning.bilateral {
                params.set_bilateral_sigma(sigma);
                params.set_bilateral_kernel(kernel);
            }
        }
        if self.stages.chromatic_aberration {
            // The stage flag is only set when the block reported its
            // constructor strength (the classify arm), so the value is
            // always present here.
            if let Some(strength) = self.tuning.ca_strength {
                params.set_ca_strength(strength);
            }
        }
        if let Some(selector) = colorspace {
            params.set_colorspace(selector);
        }
        params
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::sys::DV_CS_NONE;
    use cam_isp::profile::PipelineProfile;

    fn walk(profile: PipelineProfile) -> DirectVulkanPlan {
        let mut blocks = profile.build_blocks(320, 180, 0);
        // The app appends the aux (statistics) blocks to the same chain, so
        // the plan must see them too.
        blocks.extend(profile.build_aux_blocks(180, 320));
        let head = blocks.remove(0);
        DirectVulkanPlan::from_blocks(head.as_ref(), &blocks)
    }

    #[test]
    fn fused_profile_is_fully_planned() {
        let plan = walk(PipelineProfile::FUSED);
        assert!(plan.stages.head);
        assert!(plan.stages.lsc);
        assert!(plan.stages.demosaic);
        assert!(plan.stages.ccm);
        assert!(plan.stages.tone);
        assert!(plan.stages.saturation);
        assert!(plan.stages.display);
        // FUSED runs `isp.ee`; the shader now applies the same unsharp kernel.
        assert!(plan.stages.ee);
        assert!(!plan.unsupported.contains(&"Ee".to_string()));
        // Every aux block the FUSED chain builds has a direct form now: the
        // histogram, channel means, tone stats, zone means and calibration
        // statistics all come from the one stats pass.
        assert!(plan.stages.stats);
        assert!(plan.is_shader_complete(), "{:?}", plan.unsupported);
    }

    #[test]
    fn lite_profile_has_no_lsc_or_ee() {
        let plan = walk(PipelineProfile::LITE);
        assert!(plan.stages.head);
        assert!(plan.stages.demosaic);
        assert!(plan.stages.display);
        assert!(!plan.stages.lsc);
        // LITE measures zone and channel means but no histogram; all of them
        // are served by the one stats pass.
        assert!(plan.stages.stats);
        assert!(!plan.unsupported.contains(&"Histogram".to_string()));
        assert!(!plan.unsupported.contains(&"ChannelMeans".to_string()));
        assert!(!plan.unsupported.contains(&"ZoneStats".to_string()));
    }

    #[test]
    fn plan_reports_downscale_for_declared_working_size() {
        // LITE declares its RGB working size with an explicit downscale.
        let plan = walk(PipelineProfile::LITE);
        assert!(plan.stages.downscale);
    }

    #[test]
    fn display_extent_is_the_chain_tail_not_the_capture_geometry() {
        // FUSED at 320x180 demosaics to a 160x90 RGB tail (no tail downscale
        // at this size), and the display block declares exactly that. The
        // fused shader's output extent must be the chain's, not the sensor's.
        let plan = walk(PipelineProfile::FUSED);
        assert_eq!(plan.display_extent, Some((160, 90)));
        assert_ne!(plan.display_extent, Some((320, 180)));
    }

    #[test]
    fn display_extent_follows_the_orientation_rotate() {
        let mut profile = PipelineProfile::FUSED;
        profile.rotate_mode = 3;
        let plan = walk(profile);
        // RotateBlock mode 3 swaps the RGB tail: 160x90 -> 90x160.
        assert_eq!(plan.display_extent, Some((90, 160)));
        let raw = vec![0u8; 320 * 180 * 2];
        let params = plan.params(&ProcessParams::new(320, 180, &raw), None);
        assert_eq!((params.out_width, params.out_height), (90, 160));
        assert_eq!(params.rotate_mode(), 3);
    }

    #[test]
    fn display_extent_follows_a_requested_tail_downscale() {
        let mut profile = PipelineProfile::FUSED;
        // 160x90 RGB tail -> 80x45 post-CCM, then display at 80x45.
        profile.post_ccm_downscale = (80, 45);
        let plan = walk(profile);
        assert_eq!(plan.display_extent, Some((80, 45)));
    }

    #[test]
    fn a_crop_chain_leaves_the_output_geometry_to_the_caller() {
        // AspectCropBlock's rectangle is a caller declaration: the shader maps
        // output pixels 1:1 onto the input's top-left corner, so the plan must
        // not impose the display extent over the caller's target.
        let crop = cam_isp::blocks::AspectCropBlock::ratio_16_9();
        let display = cam_isp::blocks::DisplayBlock::new(64).with_concrete_dims(36, 64);
        let plan = DirectVulkanPlan::from_blocks(&crop, &[Box::new(display)]);
        assert!(plan.stages.crop);
        assert_eq!(plan.display_extent, Some((64, 36)));
        assert_eq!(plan.output_extent(), None);
    }

    #[test]
    fn warp_is_skipped_when_the_grid_geometry_no_longer_matches_the_output() {
        // The stabilizer's grid is one sample per input pixel and the shader
        // indexes it by output pixel. At 16x8 in and 8x4 out the grid would be
        // mis-indexed, so the stage stays off (nominal sample) rather than
        // warping with a quarter of the grid.
        let warp = cam_isp::blocks::WarpGridBlock::new(16, 8);
        let display = cam_isp::blocks::DisplayBlock::new(8).with_concrete_dims(4, 8);
        let plan = DirectVulkanPlan::from_blocks(&warp, &[Box::new(display)]);
        assert_eq!(plan.display_extent, Some((8, 4)));
        let raw = vec![0u8; 16 * 8 * 2];
        let grid = [0.0f32; 16 * 8 * 2];
        let mut p = ProcessParams::new(16, 8, &raw);
        p.warp_grid = Some(&grid[..]);
        assert_eq!(plan.params(&p, None).flags & DV_FLAG_WARP, 0);

        // At 1:1 geometry the grid lines up and the flag rides.
        let warp_only = DirectVulkanPlan::from_blocks(&warp, &[]);
        assert_eq!(warp_only.display_extent, None);
        assert_eq!(
            warp_only.params(&p, None).flags & DV_FLAG_WARP,
            DV_FLAG_WARP
        );
    }

    #[test]
    fn params_fold_process_values_and_declare_the_chain_geometry() {
        let plan = walk(PipelineProfile::FUSED);
        let raw = vec![0u8; 64 * 32 * 2];
        let mut p = ProcessParams::new(64, 32, &raw);
        p.target_width = 32;
        p.target_height = 16;
        p.sensor_max = 4095.0;
        p.bayer_pattern = 1;
        p.blc_values = Some([16.0, 16.0, 16.0, 16.0]);
        p.bayer_gains = Some([2.0, 1.0, 1.0, 0.5]);
        p.ccm_matrix = Some([0.5, 0.25, 0.25, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]);
        let params = plan.params(&p, None);
        assert_eq!(params.in_width, 64);
        assert_eq!(params.in_height, 32);
        // The chain declares its display geometry (FUSED built at 320x180 is
        // 160x90 after demosaic), and the fused shader reproduces the chain:
        // it supersedes the caller's capture-sized target.
        assert_eq!(params.out_width, 160);
        assert_eq!(params.out_height, 90);
        assert_eq!(params.flags & DV_FLAG_ISP, DV_FLAG_ISP);
        assert_eq!(params.bayer_pattern(), 1);
        assert_eq!(params.sensor_max, 4095.0);
        assert_eq!(params.blc, [16.0; 4]);
        assert_eq!(params.wb, [2.0, 1.0, 1.0, 0.5]);
        assert_eq!(params.ccm[0], 0.5);
    }

    #[test]
    fn awb_fallback_orders_wb_gains_by_bayer_pattern() {
        // The AWB fallback (no explicit `bayer_gains`) reorders the [R, G, B]
        // gains by the sensor's CFA pattern: the shader indexes `wb` by the
        // physical plane (TL/TR/BL/BR). A hardcoded RGGB order puts the red
        // gain on a green plane of a GBRG sensor — the device green-cast bug.
        let plan = walk(PipelineProfile::FUSED);
        let raw = vec![0u8; 16 * 8 * 2];
        let mut p = ProcessParams::new(16, 8, &raw);
        p.bayer_pattern = 2; // GBRG
        p.awb_gains = Some([1.5, 1.0, 2.0]);
        let params = plan.params(&p, None);
        // GBRG planes are G, B, R, G: [g, b, r, g] = [1.0, 2.0, 1.5, 1.0].
        assert_eq!(params.wb, [1.0, 2.0, 1.5, 1.0]);
        assert_eq!(
            params.wb,
            cam_isp::bayer_planes::gains_by_plane(&[1.5, 1.0, 2.0], 2)
        );

        // RGGB is unchanged: the pattern-aware order matches the old
        // hardcoded [R, G, G, B] byte for byte.
        let mut rggb = ProcessParams::new(16, 8, &raw);
        rggb.bayer_pattern = 0;
        rggb.awb_gains = Some([1.5, 1.0, 2.0]);
        assert_eq!(plan.params(&rggb, None).wb, [1.5, 1.0, 1.0, 2.0]);
    }

    #[test]
    fn blc_values_are_reordered_by_bayer_pattern() {
        // Both blc producers are channel-ordered [R, Gr, Gb, B] (anw's
        // `black_level()` and the isp_params fallback), while the shader
        // indexes `blc` by the physical plane (TL/TR/BL/BR) — the same
        // order class as the WB fix. Distinct values per channel so a
        // misplaced slot shows up as a wrong value.
        let plan = walk(PipelineProfile::FUSED);
        let raw = vec![0u8; 16 * 8 * 2];
        let mut p = ProcessParams::new(16, 8, &raw);
        p.bayer_pattern = 2; // GBRG
        p.blc_values = Some([10.0, 20.0, 30.0, 40.0]);
        let params = plan.params(&p, None);
        // GBRG planes are Gb, B, R, Gr: [30.0, 40.0, 10.0, 20.0].
        assert_eq!(params.blc, [30.0, 40.0, 10.0, 20.0]);

        // The isp_params fallback is channel-ordered too.
        let mut fallback = ProcessParams::new(16, 8, &raw);
        fallback.bayer_pattern = 2;
        let mut isp = cam_isp::isp_params::IspParams::identity();
        isp.blc = cam_isp::isp_params::BlcParams::new(10.0, 20.0, 30.0, 40.0);
        fallback.isp_params = Some(isp);
        assert_eq!(plan.params(&fallback, None).blc, [30.0, 40.0, 10.0, 20.0]);

        // RGGB is unchanged: channel order IS plane order there.
        let mut rggb = ProcessParams::new(16, 8, &raw);
        rggb.bayer_pattern = 0;
        rggb.blc_values = Some([10.0, 20.0, 30.0, 40.0]);
        assert_eq!(plan.params(&rggb, None).blc, [10.0, 20.0, 30.0, 40.0]);
    }

    #[test]
    fn params_fall_back_to_the_requested_geometry_without_a_display_stage() {
        // A hand-built chain with no display block declares no output
        // extent: the caller's target stays authoritative.
        let head = cam_isp::blocks::BayerProcBlock::new();
        let plan = DirectVulkanPlan::from_blocks(&head, &[]);
        assert_eq!(plan.display_extent, None);
        let raw = vec![0u8; 64 * 32 * 2];
        let mut p = ProcessParams::new(64, 32, &raw);
        p.target_width = 32;
        p.target_height = 16;
        let params = plan.params(&p, None);
        assert_eq!((params.out_width, params.out_height), (32, 16));
    }

    #[test]
    fn params_identity_when_nothing_is_set() {
        let plan = walk(PipelineProfile::LITE);
        let raw = vec![0u8; 16 * 8 * 2];
        let p = ProcessParams::new(16, 8, &raw);
        let params = plan.params(&p, None);
        assert_eq!(params.blc, [0.0; 4]);
        assert_eq!(params.wb, [1.0; 4]);
        assert_eq!(params.ccm, [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]);
        // ProcessParams::new carries the golden tone defaults (gamma 2.2,
        // from default_tone_params), so the plan passes them through even
        // without a controller.
        assert_eq!(params.gamma, 2.2);
    }

    #[test]
    fn isp_params_fill_tone_when_process_params_are_neutral() {
        let plan = walk(PipelineProfile::FUSED);
        let raw = vec![0u8; 16 * 8 * 2];
        let mut p = ProcessParams::new(16, 8, &raw);
        p.tone_params.gamma = 1.0;
        p.tone_params.saturation = 1.0;
        let mut isp = cam_isp::isp_params::IspParams::identity();
        isp.tone.gamma = 1.8;
        isp.saturation.factor = 1.4;
        isp.lens.vignetting_strength = 0.3;
        p.isp_params = Some(isp);
        let params = plan.params(&p, None);
        assert_eq!(params.gamma, 1.8);
        assert_eq!(params.saturation, 1.4);
        assert_eq!(params.lsc_strength, 0.3);
        // An explicit ProcessParams value still wins over the frame metadata.
        p.tone_params.gamma = 2.4;
        assert_eq!(plan.params(&p, None).gamma, 2.4);
    }

    #[test]
    fn params_request_ee_only_when_the_chain_has_it() {
        let raw = vec![0u8; 16 * 8 * 2];
        let p = ProcessParams::new(16, 8, &raw);
        let fused = walk(PipelineProfile::FUSED).params(&p, None);
        assert_eq!(fused.flags & DV_FLAG_ISP, DV_FLAG_ISP);
        assert_eq!(fused.flags & DV_FLAG_EE, DV_FLAG_EE);
        // LITE has no EE stage, so the shader must not pay for the 3x3 pass.
        let lite = walk(PipelineProfile::LITE).params(&p, None);
        assert_eq!(lite.flags & DV_FLAG_EE, 0);
    }

    #[test]
    fn sharpen_maps_to_the_ee_stage() {
        // A standalone SharpenBlock is the same unsharp family as isp.ee; the
        // fused shader's laplacian is its direct form.
        let head = cam_isp::blocks::SharpenBlock::new(0.5);
        let plan = DirectVulkanPlan::from_blocks(&head, &[]);
        assert!(plan.stages.ee);
        assert!(plan.is_shader_complete(), "{:?}", plan.unsupported);
        let raw = vec![0u8; 16 * 8 * 2];
        let params = plan.params(&ProcessParams::new(16, 8, &raw), None);
        assert_eq!(params.flags & DV_FLAG_EE, DV_FLAG_EE);
    }

    #[test]
    fn heavy_and_pro_chains_carry_the_new_tail_stages() {
        // HEAVY enables fcs/ldci/ee/bilateral; every kind its chain emits now
        // has a direct form (bad-pixel correction is a BlcBlock, the LSC a
        // VignettingBlock, the sharpen a SharpenBlock — all classified).
        let heavy = walk(PipelineProfile::HEAVY);
        assert!(heavy.stages.fcs);
        assert!(heavy.stages.ldci);
        assert!(heavy.stages.ee);
        assert!(heavy.stages.bilateral);
        assert!(heavy.is_shader_complete(), "{:?}", heavy.unsupported);

        // PRO adds the warp slot — a CcmBlock instance, not a warp block — and
        // its HDR flag feeds unified_pipeline only, so no HdrMerge kind reaches
        // the chain.
        let pro = walk(PipelineProfile::PRO);
        assert!(pro.stages.fcs);
        assert!(pro.stages.ldci);
        assert!(pro.stages.bilateral);
        assert!(pro.stages.ccm);
        assert!(pro.is_shader_complete(), "{:?}", pro.unsupported);
    }

    #[test]
    fn heavy_and_pro_params_pack_the_tail_stage_flags() {
        // The same two chains through the parameter pack: every stage the
        // chain carries sets its flag, the stages it does not carry stay
        // off, and the constructor tuning rides config_y.
        let raw = vec![0u8; 16 * 8 * 2];
        let p = ProcessParams::new(16, 8, &raw);

        let heavy = walk(PipelineProfile::HEAVY).params(&p, None);
        assert_eq!(heavy.flags & DV_FLAG_ISP, DV_FLAG_ISP);
        assert_eq!(heavy.flags & DV_FLAG_EE, DV_FLAG_EE);
        assert_eq!(heavy.flags & DV_FLAG_LDCI, DV_FLAG_LDCI);
        assert_eq!(heavy.flags & DV_FLAG_BILATERAL, DV_FLAG_BILATERAL);
        // HEAVY carries neither wavelet, auto contrast nor a colorspace.
        assert_eq!(heavy.flags & DV_FLAG_WAVELET, 0);
        assert_eq!(heavy.flags & DV_FLAG_AUTO_CONTRAST, 0);
        assert_eq!(heavy.colorspace(), DV_CS_NONE);
        // The bilateral constructor (sigma_range 0.1, kernel 5) reaches
        // config_y through the stage-tuning channel.
        assert!((heavy.bilateral_sigma() - 0.1).abs() < 0.01);
        assert_eq!(heavy.bilateral_kernel(), 1);
        // No frame metadata: the MNN-binder default path feeds LDCI 1.0.
        assert!((heavy.ldci_strength() - 1.0).abs() < 1e-4);

        let pro = walk(PipelineProfile::PRO).params(&p, None);
        assert_eq!(pro.flags & DV_FLAG_ISP, DV_FLAG_ISP);
        assert_eq!(pro.flags & DV_FLAG_WAVELET, DV_FLAG_WAVELET);
        // PRO's AutoContrastBlock::new(1.0) is all-neutral: no phase gate
        // opens, so the flag stays off like HEAVY's.
        assert_eq!(pro.flags & DV_FLAG_AUTO_CONTRAST, 0);
        // PRO's chain carries the RGB->HSV colorspace block; its mode rides
        // the flags selector sub-field.
        assert_eq!(pro.colorspace(), DV_CS_RGB_TO_HSV);
    }

    #[test]
    fn local_stages_reach_the_shader_params() {
        // LDCI + wavelet + rotate in one chain: each stage sets its flag, the
        // rotate mode rides in the flags sub-field, and the LDCI strength
        // comes from the frame metadata the way the MNN binder feeds it.
        let ldci = cam_isp::blocks::LdciBlock::new();
        let wavelet = cam_isp::blocks::WaveletDenoiseBlock::new();
        let rotate = cam_isp::blocks::RotateBlock::new(3, 8, 8);
        let plan = DirectVulkanPlan::from_blocks(&ldci, &[Box::new(wavelet), Box::new(rotate)]);
        assert!(plan.stages.ldci);
        assert!(plan.stages.wavelet);
        assert!(plan.stages.rotate);
        assert!(plan.is_shader_complete(), "{:?}", plan.unsupported);

        let raw = vec![0u8; 16 * 8 * 2];
        let mut p = ProcessParams::new(16, 8, &raw);
        let mut isp = cam_isp::isp_params::IspParams::identity();
        isp.sharpen.radius = 2.0;
        p.isp_params = Some(isp);
        let params = plan.params(&p, None);
        assert_eq!(params.flags & DV_FLAG_ISP, DV_FLAG_ISP);
        assert_eq!(params.flags & DV_FLAG_LDCI, DV_FLAG_LDCI);
        assert_eq!(params.flags & DV_FLAG_WAVELET, DV_FLAG_WAVELET);
        assert_eq!(params.rotate_mode(), 3);
        // radius 2.0 quantises exactly into the q/32 field.
        assert!((params.ldci_strength() - 2.0).abs() < 1e-4);
    }

    #[test]
    fn auto_contrast_flag_follows_the_phase_gates() {
        let raw = vec![0u8; 16 * 8 * 2];
        // The profile's AutoContrastBlock::new(1.0) is all-neutral: no phase
        // emits a node, so the shader flag stays off.
        let neutral = cam_isp::blocks::AutoContrastBlock::new(1.0);
        let plan = DirectVulkanPlan::from_blocks(&neutral, &[]);
        assert!(plan.stages.auto_contrast);
        assert!(plan.is_shader_complete(), "{:?}", plan.unsupported);
        let params = plan.params(&ProcessParams::new(16, 8, &raw), None);
        assert_eq!(params.flags & DV_FLAG_AUTO_CONTRAST, 0);

        // A contrasted block opens the S-curve gate; the lift value rides the
        // black-crush field and the lift/compress gates stay closed while the
        // block configures neither.
        let active = cam_isp::blocks::AutoContrastBlock::new(1.5);
        let plan = DirectVulkanPlan::from_blocks(&active, &[]);
        let mut p = ProcessParams::new(16, 8, &raw);
        let mut isp = cam_isp::isp_params::IspParams::identity();
        isp.tone.black_crush = 0.5;
        p.isp_params = Some(isp);
        let params = plan.params(&p, None);
        assert_eq!(params.flags & DV_FLAG_AUTO_CONTRAST, DV_FLAG_AUTO_CONTRAST);
        assert!(params.ac_contrast_gate());
        assert!(!params.ac_lift_gate());
        assert!(!params.ac_compress_gate());
        assert!((params.ac_lift() - 0.5).abs() < 0.01);
    }

    #[test]
    fn bilateral_and_colorspace_reach_the_shader_params() {
        // The default bilateral (sigma_range 0.1, kernel 5) and the profile's
        // RGB->HSV colorspace: the stage bits ride in flags, the sigma and
        // kernel selector in config_y, the conversion mode in the flags
        // selector sub-field.
        let bilateral = cam_isp::blocks::BilateralBlock::new_default();
        let colorspace = cam_isp::blocks::ColorSpaceBlock::rgb_to_hsv();
        let plan = DirectVulkanPlan::from_blocks(&bilateral, &[Box::new(colorspace)]);
        assert!(plan.stages.bilateral);
        assert!(plan.stages.colorspace);
        assert!(plan.is_shader_complete(), "{:?}", plan.unsupported);

        let raw = vec![0u8; 16 * 8 * 2];
        let params = plan.params(&ProcessParams::new(16, 8, &raw), None);
        assert_eq!(params.flags & DV_FLAG_BILATERAL, DV_FLAG_BILATERAL);
        // 0.1 quantises to 26/256 = 0.1016 (q/256 field).
        assert!((params.bilateral_sigma() - 0.1).abs() < 0.01);
        // Kernel 5 maps onto the 5x5 selector.
        assert_eq!(params.bilateral_kernel(), 1);
        assert_eq!(params.colorspace(), DV_CS_RGB_TO_HSV);
    }

    #[test]
    fn grayscale_and_crop_reach_the_shader_flags() {
        // The grayscale luma stage and the crop geometry stage are pure flag
        // stages: no constructor tuning rides, the crop rectangle is the
        // caller-declared output geometry.
        let grayscale = cam_isp::blocks::GrayscaleBlock::new();
        let crop = cam_isp::blocks::AspectCropBlock::ratio_16_9();
        let plan = DirectVulkanPlan::from_blocks(&grayscale, &[Box::new(crop)]);
        assert!(plan.stages.grayscale);
        assert!(plan.stages.crop);
        assert!(plan.is_shader_complete(), "{:?}", plan.unsupported);

        let raw = vec![0u8; 16 * 8 * 2];
        let params = plan.params(&ProcessParams::new(16, 8, &raw), None);
        assert_eq!(params.flags & DV_FLAG_ISP, DV_FLAG_ISP);
        assert_eq!(params.flags & DV_FLAG_GRAYSCALE, DV_FLAG_GRAYSCALE);
        assert_eq!(params.flags & DV_FLAG_CROP, DV_FLAG_CROP);
        // The legacy preview bits stay clear.
        assert_eq!(
            params.flags & (DV_FLAG_ROTATE_MASK << DV_FLAG_ROTATE_SHIFT),
            0
        );
    }

    #[test]
    fn chromatic_aberration_strength_rides_the_flags_field() {
        // The radial grids are analytically derivable, so a block built
        // with with_radial_correction reports its strength and the stage
        // applies: the flag rides bit 16, the strength the q/64 sub-field.
        let ca =
            cam_isp::blocks::ChromaticAberrationBlock::new().with_radial_correction(8, 16, 1.5);
        let plan = DirectVulkanPlan::from_blocks(&ca, &[]);
        assert!(plan.stages.chromatic_aberration);
        assert!(plan.is_shader_complete(), "{:?}", plan.unsupported);

        let raw = vec![0u8; 16 * 8 * 2];
        let params = plan.params(&ProcessParams::new(16, 8, &raw), None);
        assert_eq!(params.flags & DV_FLAG_ISP, DV_FLAG_ISP);
        assert_eq!(params.flags & DV_FLAG_CA, DV_FLAG_CA);
        // 1.5 quantises exactly into the q/64 field.
        assert!((params.ca_strength() - 1.5).abs() < 1e-4);
    }

    #[test]
    fn chromatic_aberration_without_grids_is_unsupported() {
        // A bare ChromaticAberrationBlock emits GridSample nodes referencing
        // grid inputs it never declares: no strength, no direct form.
        let ca = cam_isp::blocks::ChromaticAberrationBlock::new();
        let plan = DirectVulkanPlan::from_blocks(&ca, &[]);
        assert!(!plan.stages.chromatic_aberration);
        assert!(plan
            .unsupported
            .contains(&"ChromaticAberration".to_string()));
        assert!(!plan.is_shader_complete());
    }

    #[test]
    fn bayer_proc_modes_classify() {
        // BuiltinDemosaic (the default): the Cast -> SpaceToDepth -> Conv
        // 1x1 box weights -> Clip graph is the fused head+demosaic.
        let plan = DirectVulkanPlan::from_blocks(&cam_isp::blocks::BayerProcBlock::new(), &[]);
        assert!(plan.stages.demosaic);
        assert!(plan.is_shader_complete(), "{:?}", plan.unsupported);

        // FullProc folds the WB/CCM the fused stages apply from the same
        // push-constant values, so it satisfies those slots too.
        let plan = DirectVulkanPlan::from_blocks(
            &cam_isp::blocks::BayerProcBlock::new().with_mode(BayerMode::FullProc),
            &[],
        );
        assert!(plan.stages.demosaic);
        assert!(plan.stages.white_balance);
        assert!(plan.stages.ccm);
        assert!(plan.is_shader_complete(), "{:?}", plan.unsupported);

        // Int16Direct forwards the raw CFA quad as INT16: no display form.
        let plan = DirectVulkanPlan::from_blocks(
            &cam_isp::blocks::BayerProcBlock::new().with_mode(BayerMode::Int16Direct),
            &[],
        );
        assert!(!plan.stages.demosaic);
        assert!(plan.unsupported.contains(&"BayerProc".to_string()));
        assert!(!plan.is_shader_complete());
    }

    #[test]
    fn structural_kinds_are_reported_not_dropped() {
        // The kinds with no single-dispatch form — multi-frame, dual-input,
        // side-output, multi-scale, input-format or open-ended models. Each
        // must be reported by label so is_shader_complete() stays honest for
        // a hand-built chain carrying them; no profile chain emits any of
        // them and the catch-all comment documents why each has no direct
        // form. Warp is no longer here: it now has a direct form
        // (grid-conditional, set in `params()` from `ProcessParams::warp_grid`),
        // so it classifies as applied rather than unsupported.
        let cases: Vec<(&str, Box<dyn IspBlock>)> = vec![
            (
                "NoiseEstimate",
                Box::new(cam_isp::blocks::NoiseEstimateBlock::new()),
            ),
            ("SuperRes", Box::new(cam_isp::blocks::SuperResBlock::new())),
            (
                "TemporalDenoise",
                Box::new(cam_isp::blocks::TemporalDenoiseBlock::new()),
            ),
            (
                "Watermark",
                Box::new(cam_isp::blocks::WatermarkBlock::new()),
            ),
            ("Depth", Box::new(cam_isp::blocks::StereoDepthBlock::new())),
            ("Pyramid", Box::new(cam_isp::blocks::PyramidBlock::new())),
            (
                "Pyramid",
                Box::new(cam_isp::blocks::LaplacianPyramidBlock::new()),
            ),
            (
                "Plugin",
                Box::new(cam_isp::blocks::PluginBlock::new("x.onnx", "plugin")),
            ),
            (
                "YuvInput",
                Box::new(cam_isp::blocks::Yuv420InputBlock::new()),
            ),
            ("HdrMerge", Box::new(cam_isp::blocks::HdrMergeBlock::new())),
            (
                "Pipeline",
                Box::new(cam_isp::blocks::PipelineAllBlock::new(64, 48, 32, 24)),
            ),
        ];
        for (label, block) in &cases {
            let plan = DirectVulkanPlan::from_blocks(block.as_ref(), &[]);
            assert!(
                plan.unsupported.contains(&label.to_string()),
                "{label} must be reported unsupported, got {:?}",
                plan.unsupported
            );
            assert!(!plan.is_shader_complete(), "{label} must not be complete");
        }
    }

    #[test]
    fn warp_classifies_as_applied_when_a_grid_is_present() {
        // A hand-built chain carrying a WarpGridBlock now has a direct form:
        // `stages.warp` is set and the plan stays complete (no profile chain
        // emits Warp — this guards hand-built chains). The per-frame decision
        // to actually run the stage lives in `params()` from `warp_grid`.
        let warp = cam_isp::blocks::WarpGridBlock::new(16, 8);
        let plan = DirectVulkanPlan::from_blocks(&warp, &[]);
        assert!(plan.stages.warp);
        assert!(plan.is_shader_complete(), "{:?}", plan.unsupported);
    }

    #[test]
    fn warp_sets_the_flag_only_when_the_grid_is_present() {
        let warp = cam_isp::blocks::WarpGridBlock::new(16, 8);
        let plan = DirectVulkanPlan::from_blocks(&warp, &[]);
        assert!(plan.stages.warp);

        let raw = vec![0u8; 16 * 8 * 2];
        // No grid: DV_FLAG_WARP stays clear, the shader falls back to nominal.
        let no_grid = plan.params(&ProcessParams::new(16, 8, &raw), None);
        assert_eq!(no_grid.flags & DV_FLAG_WARP, 0);

        // A grid present: the flag is set (width/height are the output
        // geometry the grid covers).
        let mut with_grid = ProcessParams::new(16, 8, &raw);
        let grid = [0.0f32; 16 * 8 * 2];
        with_grid.warp_grid = Some(&grid[..]);
        let flagged = plan.params(&with_grid, None);
        assert_eq!(flagged.flags & DV_FLAG_WARP, DV_FLAG_WARP);
    }

    #[test]
    fn fcs_is_covered_by_the_ccm_and_tone_stages() {
        // The chain's FcsBlock is Mul(gain)+Add(bias) with the engine feeding
        // the CCM diagonal and the tone brightness; the fused shader applies
        // both once inside its CCM + tone stages, so the slot is satisfied
        // without a second pass (which would double-apply them).
        let head = cam_isp::blocks::FcsBlock::new();
        let plan = DirectVulkanPlan::from_blocks(&head, &[]);
        assert!(plan.stages.fcs);
        assert!(plan.is_shader_complete(), "{:?}", plan.unsupported);
    }

    #[test]
    fn controller_fills_neutral_tone_and_ccm() {
        let plan = walk(PipelineProfile::FUSED);
        let raw = vec![0u8; 16 * 8 * 2];
        let p = ProcessParams::new(16, 8, &raw);
        let ctrl = IspController::new();
        let params = plan.params(&p, Some(&ctrl));
        assert_eq!(params.gamma, ctrl.get_tone_params().gamma);
        assert_eq!(params.ccm, ctrl.get_ccm());
    }
}
