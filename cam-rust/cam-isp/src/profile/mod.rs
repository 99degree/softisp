//! Pipeline profiles — feature complexity presets for ISP block chain construction.
//!
//! Each profile defines which blocks are enabled, trading off image quality vs
//! processing cost. Ported from `com.camcore.isp.pipeline.PipelineProfile` (Java).

use crate::blocks::DisplayPattern;
use crate::engine::OutputFormat;

pub mod chain;
mod types;
pub use types::*;

/// Pipeline profile defining which ISP blocks to enable.
///
/// Each profile has a fixed set of feature flags and can build a block chain
/// via `build_chain()`.
#[derive(Debug, Clone, Copy)]
pub struct PipelineProfile {
    /// Human-readable label.
    pub label: &'static str,
    /// This profile is a **stats-only** workload: it has no display chain and
    /// its output is statistics only (built by `build_stats_only_blocks`).
    ///
    /// Display-last enforcement (`ensure_display_last`) must never
    /// force-append a display stage to such a profile — the main chain ends at
    /// the DisplayBlock for every display-bearing profile, but a stats-only
    /// profile deliberately does not. `STATS` sets this; every display-bearing
    /// profile leaves it `false`.
    pub stats_only: bool,
    /// Feature level for controller gating.
    pub level: PipelineLevel,
    /// Input type: "raw" for Bayer RAW, "yuv" for YUV formats.
    pub input_type: &'static str,
    /// Enable packed INT32 input with UnpackBlock for true zero-copy.
    /// When true (default), RawInputBlock uses INT32 at half-width and
    /// UnpackBlock is injected after it. When false, uses legacy FLOAT path.
    pub use_unpack: bool,
    /// Force the pure 16-bit raw input convention: one FLOAT32 sample per
    /// pixel via `RawFloatInputBlock`, instead of the packed 2×int16-as-int32
    /// tensor (`[1,2,H,W/2]`, `RawInputPackedBlock`). The engine widens the
    /// u16 sensor buffer to f32 before inference because MNN's Vulkan
    /// backend cannot execute an INT16→FLOAT Cast inside the graph.
    /// Takes precedence over `use_unpack`. Default: false.
    pub force_input16: bool,
    /// Use the packed32 gpu_split head (`NormalizeBlcUnpack32Cfa` with
    /// `.with_gpu_split()`, `BlockOpsetMode::Primitive`) as the pipeline
    /// input head: graph input is packed INT32 `[1,1,H,W/2]` handed over
    /// verbatim, the GPU splits each word into two int32 lanes
    /// (BitwiseAnd/BitShift), then Cast/Div/Concat/Conv/Sub produce
    /// `[1,4,H/2,W/2]` F32 identical to the host-split primitive form.
    ///
    /// All profiles share the same packed32 head, so this is declared on
    /// the profile const rather than patched at runtime: LITE owns the
    /// declaration (`use_gpu_split_head: true`) and every other profile
    /// const keeps the current head byte-identical with `false`. The
    /// burn-ir lowering arms for BitwiseAnd/BitShift landed first
    /// (62b2a73e) so burn's LITE build does not hard-error on the head.
    pub use_gpu_split_head: bool,
    /// Enable false color suppression (FCS).
    pub use_fcs: bool,
    /// Enable local contrast enhancement (LDCI).
    pub use_ldci: bool,
    /// Enable edge enhancement / unsharp mask (EE).
    pub use_ee: bool,
    /// Enable defective pixel correction (hot pixel removal).
    pub use_bad_pixel: bool,
    /// Demosaic quality.
    pub demosaic_quality: DemosaicQuality,
    /// Enable local contrast enhancement.
    pub use_local_contrast: bool,
    /// Enable unsharp mask edge enhancement.
    pub use_unsharp: bool,
    /// Enable lens shading correction.
    pub use_lsc: bool,
    /// Lens shading strength (0.0 = off, 1.0 = full correction).
    ///
    /// The gain map is computed from this at frame time; it is not a
    /// per-sensor calibration table, so a device with a real LSC grid would
    /// override the map rather than this scalar.
    pub lsc_strength: f32,
    /// Enable image warping (EIS/deshake).
    pub use_warp: bool,
    /// Enable HDR merge.
    pub use_hdr: bool,
    /// Orientation transform: 0=none, 1=rot90, 2=rot180, 3=rot270, 4=hflip, 5=vflip.
    pub rotate_mode: i32,
    /// Enable per-zone RGB means (AveragePool) for multi-illuminant AWB.
    pub use_zone_stats: bool,
    /// Enable global channel means (ReduceMean) for grey-world AWB.
    pub use_channel_means: bool,
    /// Enable tone stats (luma mean/min/max, clipped/shadows) for AE.
    pub use_tone_stats: bool,
    /// Enable coarse luminance histogram (16 bins) for AE metering.
    pub use_histogram: bool,
    /// Maximum pixel dimension for stats processing.
    /// If the input resolution exceeds this, the stats blocks are preceded
    /// by a ResizeBlock that downsamples to ≤ this dimension (preserving
    /// aspect ratio).  Set to 0 to always process at full resolution.
    ///
    /// Example: for 4K input (2160×3840), setting this to 1080 downsamples
    /// stats to 540×960 — 16× fewer pixels, 16× faster stats.
    pub stats_downscale_max: u32,
    /// Maximum pixel dimension for the main pipeline processing.
    /// If the sensor resolution exceeds this, a ResizeBlock is inserted
    /// after CFA/BLC to downsample before the expensive blocks
    /// (demosaic, CCM, tone, cosmetic, display).
    ///
    /// Set to 0 to always process at full resolution.
    /// Example: 4K sensor (3840) → set to 1920 for FHD-equivalent processing.
    pub pipeline_downscale_target: u32,
    /// Downscale to `(w, h)` immediately **after** `CcmBlock`, before tone and
    /// the cosmetic stages. `(0, 0)` leaves the size alone, except for LITE,
    /// which declares its CFA-derived RGB working size explicitly (see
    /// [`PipelineProfile::declares_rgb_working_size`]).
    ///
    /// This is the cheap place to shrink the frame. Everything before CCM runs
    /// on Bayer mosaics (¼ the elements of RGB at the same pixel count), so
    /// demosaic input stays full resolution and only the RGB tail — tone, EE,
    /// bilateral, sharpen, display — is processed at the smaller size. The
    /// display tensor is the largest allocation in the graph, so this is what
    /// decides whether the pipeline fits on the GPU.
    pub post_ccm_downscale: (u32, u32),
    /// EIS margin fraction (0.05 = 5%). Passed to AdaptiveDownscaleBlock for
    /// reserving edge pixels for EIS/deshake warp shifts.
    pub eis_margin: f64,
    /// Enable bilateral filter (edge-preserving noise reduction).
    pub use_bilateral: bool,
    /// Enable saturation control.
    pub use_saturation: bool,
    /// Enable vignetting correction on the RGB tail.
    ///
    /// Prefer `use_lsc`: lens shading is a radial gain on linear raw light, so
    /// correcting in the Bayer domain before demosaic/CCM is more accurate.
    /// Never enable both — the same radial model would be applied twice.
    pub use_vignetting: bool,
    /// Enable color space conversion (HSV/LAB).
    pub use_colorspace: bool,
    /// Enable gamma correction.
    pub use_gamma: bool,
    /// Enable sharpening (unsharp mask).
    pub use_sharpen: bool,
    /// Enable wavelet denoising.
    pub use_wavelet_denoise: bool,
    /// Enable auto contrast adjustment.
    pub use_auto_contrast: bool,
    /// Enable normalization (zero-mean, unit-variance).
    pub use_normalize: bool,
    /// Fold the input normalisation into the *display* stage instead of
    /// dividing the Bayer frame up front.
    ///
    /// The ISP chain works on `[0,1]` floats: `BlcBlock`, `BayerWbBlock`,
    /// `CcmBlock`, `ToneBlock` and the display Conv all clamp or scale against
    /// `<ns>/one`, which is 1.0. Inserting `NormalizeBlock` (a Cast + Div by
    /// `sensor_max`) is what establishes that range.
    ///
    /// With this flag the divide is skipped at the input and every block before
    /// the display keeps working in sensor counts; the display Conv weights and
    /// the tone contrast are divided by the same factor so the final image is
    /// identical. That removes one full-frame pass over the Bayer data, but it
    /// assumes no `Clip` in the chain saturates below the sensor's white level.
    /// Real sensor data reaches ~0.97 full scale, which the 1.0 clips will cut,
    /// so this is **off by default**.
    pub normalize_at_display: bool,
    /// Enable tiled rendering for high-resolution output (e.g., 4K→4K).
    /// When true, the output is split into tiles processed independently.
    pub use_tiled_rendering: bool,
    /// Number of tiles horizontally (e.g., 2 for 4K→4K with 2×2 tiles).
    pub tile_count_x: u32,
    /// Number of tiles vertically (e.g., 2 for 4K→4K with 2×2 tiles).
    pub tile_count_y: u32,
    /// Overlap pixels between tiles for convolution boundary handling.
    /// Set to kernel_radius for convolution-based blocks (e.g., 2 for 5×5).
    pub tile_overlap: u32,
    /// Output pixel format.
    pub output_format: OutputFormat,
    /// Byte order of the packed display word (`PackedRgb` output), baked
    /// into the graph by the display stage at build time. Runtime config
    /// (`/sdcard/download/softisp-display-format`) overrides it per launch;
    /// the default `Bgra` is the layout every engine emitted before the
    /// pattern existed.
    pub display_pattern: DisplayPattern,
    /// Opset mode for ONNX emission: 0=Primitive, 1=Custom, 2=MnnIspMin.
    /// Default is 0 (Primitive) for maximum compatibility.
    pub opset_mode: i32,
    /// Which stages may emit a fused `isp.*` op, even when `opset_mode` says
    /// MnnIspMin.
    ///
    /// Fusion is all-or-nothing per block otherwise: `opset_mode = 2` switches
    /// every fusion-capable stage at once, so a single bad shader takes the
    /// whole preview with it. This lets a stage be turned on after it has been
    /// verified, one at a time, and keeps the rest on the primitive path.
    pub fuse_stages: FuseStages,
}

/// Per-stage permission for fused `isp.*` emission.
///
/// Every stage defaults to **off**. A stage is switched on only after its fused
/// form has been measured against the primitive one it replaces — see
/// `probe_fusion_stepwise`, which does that comparison one block at a time.
///
/// The gate is deliberately separate from `opset_mode`: that field says what
/// the backend *can* run, this one says what this profile has decided to trust.
/// Emit a `Transpose(perm=[0,1,2,3])` bridge between every pair of blocks.
///
/// A bridge is a semantic no-op and a full-frame GPU read + write. They exist so
/// every pipeline position has a named node (`id_{prev}_{next}`) in a graph dump;
/// on the FUSED chain they are 19 of 33 nodes. Off by default — turn it on when
/// reading a converted model, not when running one.
pub const BRIDGE_IDENTITIES: bool = false;

#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct FuseStages {
    /// The RAW head as one `isp.unpack_blc_normal_cfa`.
    ///
    /// Replaces `RawInputPacked + Unpack + Normalize + Blc + CfaPacked` — five
    /// blocks that between them cast, divide, clip and slice the full-resolution
    /// frame — with a single dispatch that reads the packed sensor buffer and
    /// emits the quad directly.
    pub unpack_blc_normal_cfa: bool,
    /// The RAW head as one `isp.unpack16_blc_normal_cfa`.
    ///
    /// Replaces `RawInput16 + UnpackCfa + Normalize + Blc` — four blocks that
    /// convert INT16 to float, extract the CFA quad, divide by sensor_max, and
    /// subtract BLC — with a single dispatch that reads the INT16 sensor buffer
    /// directly.
    pub unpack16_blc_normal_cfa: bool,
    /// The RAW head as one `isp.unpack32_blc_normal_cfa`.
    ///
    /// Same as `unpack16_blc_normal_cfa` but reads FLOAT32 sensor samples
    /// (engine `RawFloat` mode) instead of INT16.
    pub unpack32_blc_normal_cfa: bool,
    /// `DemosaicBlock` + `CcmBlock` as one `isp.demosaic_ccm`.
    pub demosaic_ccm: bool,
    /// Fold `BayerWbBlock` into the `isp.demosaic_ccm` weights.
    ///
    /// The op already multiplies the CFA quad by a 3x4 matrix, and white balance
    /// is a per-plane scalar — so it is a scale on that matrix's columns, not
    /// another stage. Only meaningful together with `demosaic_ccm`; on its own it
    /// would drop the gains on the floor.
    pub wb_into_demosaic: bool,
    /// `CcmBlock` as `isp.ccm`.
    pub ccm: bool,
    /// `EeBlock` as `isp.ee`.
    pub ee: bool,
    /// `LdciBlock` as `isp.ldci`.
    pub ldci: bool,
    /// `ToneBlock` as one `isp.tone` dispatch (exposure * contrast + brightness).
    pub tone: bool,
    /// `ToneLutBlock` as one `isp.tonelut` dispatch (7-point curve + parametric tone).
    pub tonelut: bool,
    /// `DisplayBlock` as `isp.display`.
    pub display: bool,
    /// The post-CCM RGB tail downscale as `isp.downscale`.
    pub tail_downscale: bool,
    /// The WHOLE RAW chain as one `isp.pipeline` dispatch.
    ///
    /// Not a peer of the stages above: when this is on, everything from the raw
    /// sensor plane to the display tensor is one node, so the other bits describe
    /// *inside* it and are read as the op's stage mask rather than as separate
    /// dispatches. It is off for every profile that emits a per-stage chain.
    pub whole_pipeline: bool,
}

impl FuseStages {
    /// Every stage that has a verified fused form.
    ///
    /// Each entry was measured against its primitive form before being added
    /// here; see `probe_enable_fused_stages` and `probe_fused_head`.
    pub const ALL: Self = Self {
        unpack_blc_normal_cfa: true,
        unpack16_blc_normal_cfa: true,
        unpack32_blc_normal_cfa: true,
        demosaic_ccm: true,
        ccm: true,
        ee: true,
        ldci: true,
        tone: true,
        tonelut: true,
        display: true,
        // Verified against `AdaptiveDownscaleBlock` (Resize): mean|Δ| 0.00037,
        // peak|Δ| 0.00037 on a 1296x970 -> 648x485 tail.
        tail_downscale: true,
        whole_pipeline: false,
        // Verified pixel-identical against the separate block on a patterned
        // frame: mean|Δ| 0.000000, peak|Δ| 0.000000.
        wb_into_demosaic: true,
    };

    /// Nothing fused — every stage emits its primitive form.
    pub const NONE: Self = Self {
        unpack_blc_normal_cfa: false,
        unpack16_blc_normal_cfa: false,
        unpack32_blc_normal_cfa: false,
        demosaic_ccm: false,
        ccm: false,
        ee: false,
        ldci: false,
        tone: false,
        tonelut: false,
        display: false,
        tail_downscale: false,
        whole_pipeline: false,
        wb_into_demosaic: false,
    };

    /// Whether `stage` is allowed, given the profile-wide `opset_mode`.
    ///
    /// A stage only fuses when the profile asked for MnnIspMin *and* the stage
    /// is on the allowlist. Asking for MnnIspMin with an empty allowlist is a
    /// no-op rather than a surprise.
    pub fn allows(&self, opset_mode: i32, stage: bool) -> bool {
        opset_mode == 2 && stage
    }

    /// The shader paths this stage set's fused heads select, in the order
    /// `profile_builder` tries them.
    ///
    /// Both INT16 and INT32 fused heads are compiled in together
    /// (`FuseStages::ALL` sets both), and the enum alone does not decide which
    /// one a frame takes — `MnnEngine`'s `InputMode` does. A chain whose sensor
    /// mode is `RawFloat` reads `isp.unpack32_*` (host already converted u16→f32),
    /// and one that is `RawInt`/`SplitInt16` reads `isp.unpack16_*` (the shader
    /// does the conversion). `FuseStages` gates *whether* fusion applies; the
    /// raw buffer's element type decides which fused form.
    pub fn fused_head_shader_paths(&self) -> Vec<&'static str> {
        if self.unpack32_blc_normal_cfa {
            vec![
                "isp.unpack32_blc_normal_cfa",
                "isp.unpack16_blc_normal_cfa",
                "isp.unpack_blc_normal_cfa",
            ]
        } else if self.unpack16_blc_normal_cfa {
            vec!["isp.unpack16_blc_normal_cfa", "isp.unpack_blc_normal_cfa"]
        } else if self.unpack_blc_normal_cfa {
            vec!["isp.unpack_blc_normal_cfa"]
        } else {
            vec![]
        }
    }
}

impl PipelineProfile {
    /// Minimal pipeline: raw → norm → CFA → BLC → WB → demosaic → CCM → tone → display.
    pub const LITE: Self = Self {
        label: "LITE",
        stats_only: false,
        level: PipelineLevel::Lite,
        input_type: "raw",
        use_unpack: true,
        force_input16: false,
        use_gpu_split_head: true,
        // TODO(engine-seams): LITE declares use_gpu_split_head=true (packed32 gpu_split head).
        // MNN/cpu/burn do not read this flag; before selecting mnn for LITE, confirm MNN Vulkan
        // accepts BitwiseAnd/BitShift on INT32 (UNKNOWN — device test required) and that burn's
        // frame_tensor has a verbatim I32 arm for [1,1,H,W/2]. See docs/isp/20261219-engine-profile-matrix.md
        use_fcs: false,
        use_ldci: false,
        use_ee: false,
        use_bad_pixel: false,
        demosaic_quality: DemosaicQuality::HqLinear,
        use_local_contrast: false,
        use_unsharp: false,
        use_lsc: false,
        lsc_strength: 0.5,
        use_warp: false,
        use_hdr: false,
        rotate_mode: 0,
        use_zone_stats: true,    // zone RGB means for basic AWB
        use_channel_means: true, // channel means for grey-world AWB
        use_tone_stats: false,   // skip AE tone stats (LITE)
        use_histogram: false,    // skip histogram (LITE)
        stats_downscale_max: 0,  // full resolution
        pipeline_downscale_target: 0,
        post_ccm_downscale: (0, 0),
        eis_margin: 0.0,
        use_bilateral: false,
        use_saturation: false,
        use_vignetting: false,
        use_colorspace: false,
        use_gamma: false,
        use_sharpen: false,
        use_wavelet_denoise: false,
        use_auto_contrast: false,
        use_normalize: false,
        normalize_at_display: false,
        use_tiled_rendering: false,
        tile_count_x: 1,
        tile_count_y: 1,
        tile_overlap: 0,
        output_format: OutputFormat::PackedRgb,
        display_pattern: DisplayPattern::Bgra,
        opset_mode: 0, // Primitive by default
        fuse_stages: FuseStages::NONE,
    };

    /// Medium: adds bad pixel correction + unsharp mask.
    pub const MED: Self = Self {
        label: "MED",
        stats_only: false,
        level: PipelineLevel::Medium,
        input_type: "raw",
        use_unpack: true,
        force_input16: false,
        use_gpu_split_head: false,
        use_fcs: false,
        use_ldci: false,
        use_ee: true,
        use_bad_pixel: true,
        demosaic_quality: DemosaicQuality::Standard,
        use_local_contrast: false,
        use_unsharp: true,
        use_lsc: false,
        lsc_strength: 0.5,
        use_warp: false,
        use_hdr: false,
        rotate_mode: 0,
        use_zone_stats: true,    // zone stats for multi-illuminant AWB
        use_channel_means: true, // channel means for grey-world AWB
        use_tone_stats: true,    // tone stats for AE metering
        use_histogram: false,    // skip histogram (MED)
        stats_downscale_max: 0,  // full resolution
        pipeline_downscale_target: 0,
        post_ccm_downscale: (0, 0),
        eis_margin: 0.0,
        use_bilateral: false,
        use_saturation: true,
        use_vignetting: false,
        use_colorspace: false,
        use_gamma: false,
        use_sharpen: false,
        use_wavelet_denoise: false,
        use_auto_contrast: false,
        use_normalize: false,
        normalize_at_display: false,
        use_tiled_rendering: false,
        tile_count_x: 1,
        tile_count_y: 1,
        tile_overlap: 0,
        output_format: OutputFormat::Bgra,
        display_pattern: DisplayPattern::Bgra,
        opset_mode: 0, // Primitive by default
        fuse_stages: FuseStages::NONE,
    };

    /// Fused: MED's stage set, with every fusion-capable stage emitting a
    /// single `isp.*` dispatch instead of its primitive block chain.
    ///
    /// This is the profile the app runs. The difference from [`Self::MED`] is
    /// only how the stages are expressed — the pixel maths is the same, and
    /// `probe_fused_head` / `probe_enable_fused_stages` check each substitution
    /// against its primitive form before it is allowed in here.
    ///
    /// Fusing changes the memory picture in two ways worth knowing:
    ///
    ///   * the head becomes one dispatch over the packed sensor buffer instead
    ///     of five blocks that cast, split, divide, clip and slice the
    ///     full-resolution frame;
    ///   * a chain containing an `isp.*` op cannot use fp16 tensor storage —
    ///     those shaders declare `float[]` buffers, and MNN allocates two bytes
    ///     per element when fp16 is on. `cam_mnn::engine::chain_has_fused_op` detects
    ///     that and drops to fp32 with a warning.
    pub const FUSED: Self = Self {
        label: "FUSED",
        stats_only: false,
        level: PipelineLevel::Medium,
        input_type: "raw",
        use_unpack: true,
        force_input16: false,
        use_gpu_split_head: false,
        use_fcs: false,
        use_ldci: false,
        use_ee: true,
        use_bad_pixel: true,
        demosaic_quality: DemosaicQuality::Standard,
        use_local_contrast: false,
        use_unsharp: true,
        use_lsc: true, // post-CFA Bayer-domain LSC (preferred over tail vignetting)
        lsc_strength: 0.5,
        use_warp: false,
        use_hdr: false,
        rotate_mode: 0,
        use_zone_stats: true,
        use_channel_means: true,
        use_tone_stats: true,
        // AE clipping needs the histogram: without it `histogram_valid` is
        // always false and `IspController::update_histogram()` never runs, so
        // the production FUSED chain had an open AE loop. It reads the same
        // pooled stats tensor as the other reductions.
        use_histogram: true,
        // The one downscale every statistics block shares.
        //
        // Measured at 3840x2160 (`probe_4k_stats_shared`): 438.6 ms with the
        // statistics reading the full frame against 270.7 ms pooled to 540 — about
        // 38% of the frame. The numbers it produces do not move: calibration quad
        // means [0.9963, 1.0000, 0.9987] at full resolution against [0.9962,
        // 1.0000, 0.9987] at 648 and [0.9961, 1.0000, 0.9987] at 324, and the
        // displayed frame is identical to four decimals at every level.
        //
        // 540 rather than a smaller edge: past it the pool's own dispatch cost
        // dominates the reduction it saves (324 measured *slower* than 648 in one
        // sweep), and a mean is exact under the box filter at any factor, so there
        // is nothing to gain from going further.
        stats_downscale_max: 540,
        pipeline_downscale_target: 0,
        post_ccm_downscale: (0, 0),
        eis_margin: 0.0,
        use_bilateral: false,
        use_saturation: true,
        // The tail vignetting is a plain Mul against a runtime gain map, not an
        // `isp.*` fused op, so it coexists with the fused stages: MNN executes
        // the primitive node like any other in the session. Both engines already
        // fill `vignetting/gain_map` for this geometry.
        use_vignetting: false, // LSC covers this
        use_colorspace: false,
        // Gamma is encoded by isp.tone now; keep it enabled so the fused
        // preview matches the gamma the display shader used to apply.
        use_gamma: true,
        use_sharpen: false,
        use_wavelet_denoise: false,
        use_auto_contrast: false,
        use_normalize: false,
        normalize_at_display: false,
        use_tiled_rendering: false,
        tile_count_x: 1,
        tile_count_y: 1,
        tile_overlap: 0,
        output_format: OutputFormat::Bgra,
        display_pattern: DisplayPattern::Bgra,
        // MnnIspMin is what lets `fuse_stages` have any effect at all.
        opset_mode: 2,
        fuse_stages: FuseStages::ALL,
        // The tail downscale only engages when `post_ccm_downscale` is set;
        // FUSED leaves the geometry alone unless the caller asks for it.
    };

    /// The whole RAW→display chain as one `isp.pipeline` dispatch.
    ///
    /// Not a ninth stage in `FuseStages::ALL` — a different *shape* of pipeline.
    /// Where `FUSED` is seven dispatches with six full-frame round trips between
    /// them, this is one dispatch with none. The cost of that is real and is worth
    /// naming:
    ///
    /// * the demosaic is a box filter over the output pixel's footprint, not an
    ///   edge-directed reconstruction. It is exact for a 1:1 crop and progressive
    ///   as the reduction grows — the same thing `isp.downscale` does, applied to
    ///   the CFA instead of to RGB;
    /// * there is no statistics readback, so the 3A loop is open. Wavelet, LDCI,
    ///   FCS, bilateral, the EIS warp and the per-format display permutations are
    ///   all absent — the op writes planar RGB in 0..1 and nothing else.
    ///
    /// What it keeps is everything the head of the chain does, which is where the
    /// cost was: bad-pixel correction before the footprint sum, lens shading, white
    /// balance and black level on the raw site, CCM, shadow lift, gamma and the
    /// fit/letterbox resample.
    ///
    ///   MED    270.0 ms   15 blocks
    ///   FUSED  141.4 ms    9 blocks
    ///   WHOLE  114.2 ms    2 blocks   mean 0.6019 vs MED's 0.6243
    pub const WHOLE: Self = Self {
        label: "WHOLE",
        stats_only: false,
        level: PipelineLevel::Medium,
        input_type: "raw",
        // No unpack: `isp.pipeline` reads one sample per pixel, so there is no
        // packed pair to split. The head is a plain full-resolution raw plane.
        use_unpack: false,
        force_input16: true,
        use_gpu_split_head: false,
        // Match FUSED's feature set so the single `isp.pipeline` dispatch has
        // every stage bit enabled via `PipelineStages::PREVIEW` (ALL_STAGES).
        use_fcs: false,
        use_ldci: false,
        use_ee: true,
        use_bad_pixel: true,
        demosaic_quality: DemosaicQuality::Standard,
        use_local_contrast: false,
        use_unsharp: true,
        use_lsc: false,
        lsc_strength: 0.5,
        use_warp: false,
        use_hdr: false,
        rotate_mode: 0,
        // No stats blocks: the fused op has no way to emit their inputs, and a
        // chain that pretends to close the 3A loop while measuring nothing is
        // worse than one that says it is open.
        use_zone_stats: false,
        use_channel_means: false,
        use_tone_stats: false,
        use_histogram: false,
        stats_downscale_max: 0,
        pipeline_downscale_target: 0,
        post_ccm_downscale: (0, 0),
        eis_margin: 0.0,
        use_bilateral: false,
        use_saturation: true,
        use_vignetting: false,
        use_colorspace: false,
        use_gamma: false,
        use_sharpen: false,
        use_wavelet_denoise: false,
        use_auto_contrast: false,
        use_normalize: false,
        normalize_at_display: false,
        use_tiled_rendering: false,
        tile_count_x: 1,
        tile_count_y: 1,
        tile_overlap: 0,
        // The op emits planar RGB in 0..1; `FloatRgb` is the consumer that means
        // exactly that.
        output_format: OutputFormat::FloatRgb,
        display_pattern: DisplayPattern::Bgra,
        opset_mode: 2,
        fuse_stages: FuseStages {
            whole_pipeline: true,
            ..FuseStages::NONE
        },
    };

    /// Heavy: bad pixel + edge demosaic + local contrast + unsharp + LSC.
    pub const HEAVY: Self = Self {
        label: "HEAVY",
        stats_only: false,
        level: PipelineLevel::Heavy,
        input_type: "raw",
        use_unpack: true,
        force_input16: false,
        use_gpu_split_head: false,
        use_fcs: true,
        use_ldci: true,
        use_ee: true,
        use_bad_pixel: true,
        demosaic_quality: DemosaicQuality::Edge,
        use_local_contrast: true,
        use_unsharp: true,
        use_lsc: true,
        lsc_strength: 0.5,
        use_warp: false,
        use_hdr: false,
        rotate_mode: 0,
        use_zone_stats: true,
        use_channel_means: true,
        use_tone_stats: true,
        use_histogram: true,
        stats_downscale_max: 540, // stats read from ~540p (downscaled from aux_hook_src)
        pipeline_downscale_target: 0, // 0 = disabled; set to e.g. 1920 for perf measurement
        post_ccm_downscale: (0, 0),
        eis_margin: 0.0,
        use_bilateral: true,
        use_saturation: false,
        use_vignetting: false, // LSC (Bayer domain) covers this; tail vignetting would double-correct
        use_colorspace: false,
        use_gamma: true,
        use_sharpen: true,
        use_wavelet_denoise: false,
        use_auto_contrast: false,
        use_normalize: false,
        normalize_at_display: false,
        use_tiled_rendering: false,
        tile_count_x: 1,
        tile_count_y: 1,
        tile_overlap: 0,
        output_format: OutputFormat::PackedRgb,
        display_pattern: DisplayPattern::Bgra,
        opset_mode: 0, // Primitive by default
        fuse_stages: FuseStages::NONE,
    };

    /// Everything-on profile: all available blocks enabled.
    pub const PRO: Self = Self {
        label: "PRO",
        stats_only: false,
        level: PipelineLevel::Pro,
        input_type: "raw",
        use_unpack: true,
        force_input16: false,
        use_gpu_split_head: false,
        use_fcs: true,
        use_ldci: true,
        use_ee: true,
        use_bad_pixel: true,
        demosaic_quality: DemosaicQuality::Edge,
        use_local_contrast: true,
        use_unsharp: true,
        use_lsc: true,
        lsc_strength: 0.5,
        use_warp: true,
        use_hdr: true,
        rotate_mode: 0,
        use_zone_stats: true,    // zone stats for multi-illuminant AWB
        use_channel_means: true, // channel means for grey-world AWB
        use_tone_stats: true,    // tone stats for AE metering
        use_histogram: true,     // 16-bin histogram (full AE stats)
        stats_downscale_max: 0,  // full resolution
        pipeline_downscale_target: 0,
        post_ccm_downscale: (0, 0),
        eis_margin: 0.0,
        use_bilateral: true,
        use_saturation: true,
        use_vignetting: false, // LSC (Bayer domain) covers this; tail vignetting would double-correct
        use_colorspace: true,
        use_gamma: true,
        use_sharpen: true,
        use_wavelet_denoise: true,
        use_auto_contrast: true,
        use_normalize: false,
        normalize_at_display: false,
        use_tiled_rendering: false,
        tile_count_x: 1,
        tile_count_y: 1,
        tile_overlap: 0,
        output_format: OutputFormat::PackedRgb,
        display_pattern: DisplayPattern::Bgra,
        opset_mode: 0, // Primitive by default
        fuse_stages: FuseStages::NONE,
    };

    /// Test profile: minimal blocks for fast unit testing.
    /// Uses identity/placeholder blocks that skip expensive computation.
    pub const TEST: Self = Self {
        label: "TEST",
        stats_only: false,
        level: PipelineLevel::Lite,
        input_type: "raw",
        use_unpack: true,
        force_input16: false,
        use_gpu_split_head: false,
        use_bad_pixel: false,
        demosaic_quality: DemosaicQuality::Standard,
        use_fcs: false,
        use_ldci: false,
        use_ee: false,
        use_lsc: false,
        lsc_strength: 0.5,
        use_warp: false,
        use_hdr: false,
        use_local_contrast: false,
        use_unsharp: false,
        rotate_mode: 0,
        use_zone_stats: true,     // zone stats for AWB (single block test)
        use_channel_means: false, // skip channel means
        use_tone_stats: false,    // skip tone stats
        use_histogram: false,     // skip histogram
        stats_downscale_max: 0,   // full resolution
        pipeline_downscale_target: 0,
        post_ccm_downscale: (0, 0),
        eis_margin: 0.0,
        use_bilateral: false,
        use_saturation: false,
        use_vignetting: false,
        use_colorspace: false,
        use_gamma: false,
        use_sharpen: false,
        use_wavelet_denoise: false,
        use_auto_contrast: false,
        use_normalize: false,
        normalize_at_display: false,
        use_tiled_rendering: false,
        tile_count_x: 1,
        tile_count_y: 1,
        tile_overlap: 0,
        output_format: OutputFormat::PackedRgb,
        display_pattern: DisplayPattern::Bgra,
        opset_mode: 0, // Primitive by default
        fuse_stages: FuseStages::NONE,
    };

    /// Unified profile — full ISP pipeline with all blocks enabled.
    /// Combines raw input, unpack, BLC, CCM, white balance, demosaic,
    /// tone, FCS, LDCI, EE, and post-processing blocks.
    /// Note: bilateral, vignetting, colorspace are CPU-only, not GPU-fused.
    pub const UNIFIED: Self = Self {
        label: "UNIFIED",
        stats_only: false,
        level: PipelineLevel::Heavy,
        input_type: "raw",
        use_unpack: true,
        force_input16: false,
        use_gpu_split_head: false,
        use_fcs: false,
        use_ldci: false,
        use_ee: true,
        use_bad_pixel: true,
        demosaic_quality: DemosaicQuality::Edge,
        use_local_contrast: false,
        use_unsharp: false,
        use_lsc: false,
        lsc_strength: 0.5,
        use_warp: true,
        use_hdr: false,
        rotate_mode: 0,
        use_zone_stats: true,
        use_channel_means: true,
        use_tone_stats: true,
        use_histogram: false,
        stats_downscale_max: 540,
        pipeline_downscale_target: 0,
        post_ccm_downscale: (0, 0),
        eis_margin: 0.0,
        use_bilateral: false,
        use_saturation: true,
        use_vignetting: false,
        use_colorspace: false,
        use_gamma: false,
        use_sharpen: false,
        use_wavelet_denoise: false,
        use_auto_contrast: false,
        use_normalize: false,
        normalize_at_display: false,
        use_tiled_rendering: true, // Enable for 4K→4K
        tile_count_x: 2,
        tile_count_y: 2,
        tile_overlap: 2,
        output_format: OutputFormat::Bgra,
        display_pattern: DisplayPattern::Bgra,
        opset_mode: 2, // MnnIspMin for Vulkan GPU backend
        fuse_stages: FuseStages::ALL,
    };

    /// HDR profile — multi-exposure burst with async HDR merge.
    /// Pipeline processes each exposure individually (MED-level quality),
    /// then queues ARGB frames for async HDR worker.
    ///
    /// Capture flow:
    ///   1. 3-frame burst: -2EV, 0EV, +2EV
    ///   2. Each frame processed by ISP: BayerWB → Demosaic+CCM → Tone→ ARGB
    ///   3. Frames queued to HdrCaptureQueue (MPSC channel)
    ///   4. Async worker: Align → Merge → Neural Enhance → Encode
    ///
    /// Memory: 3× ISP output buffers + 2× worker buffers (<200MB peak)
    /// Latency: ~100ms ISP + ~20ms HDR = ~120ms total
    pub const HDR: Self = Self {
        label: "HDR",
        stats_only: false,
        level: PipelineLevel::Heavy,
        input_type: "raw",
        use_unpack: true,
        force_input16: false,
        use_gpu_split_head: false,
        use_fcs: true,
        use_ldci: false,
        use_ee: false,
        use_bad_pixel: true,
        demosaic_quality: DemosaicQuality::HqLinear,
        use_local_contrast: false,
        use_unsharp: false,
        use_lsc: true,
        lsc_strength: 0.5,
        use_warp: true, // EIS alignment between exposures
        use_hdr: true,
        rotate_mode: 0,
        use_zone_stats: true,
        use_channel_means: true,
        use_tone_stats: true,
        use_histogram: false,
        stats_downscale_max: 0,
        pipeline_downscale_target: 0,
        post_ccm_downscale: (0, 0),
        eis_margin: 0.05, // 5% margin for EIS alignment warp
        use_bilateral: false,
        use_saturation: false,
        use_vignetting: false, // LSC (Bayer domain) covers this; tail vignetting would double-correct
        use_colorspace: false,
        use_gamma: false,
        use_sharpen: false,
        use_wavelet_denoise: false,
        use_auto_contrast: false,
        use_normalize: false,
        normalize_at_display: false,
        use_tiled_rendering: false,
        tile_count_x: 1,
        tile_count_y: 1,
        tile_overlap: 0,
        output_format: OutputFormat::PackedRgb,
        display_pattern: DisplayPattern::Bgra,
        opset_mode: 0, // Primitive by default
        fuse_stages: FuseStages::NONE,
    };

    /// YUV-source profile — for cameras that only deliver `YUV_420_888`.
    ///
    /// The capture layer (`softisp_anw::camera::copy_pixels`) expands the
    /// 8-bit luma plane into a `GG` mosaic and scales it to full `u16` range,
    /// so by the time a frame reaches the engine it is Bayer-shaped `u16` — the
    /// same tensor the RAW profiles consume. The head must therefore be the
    /// packed RAW head, not `Yuv420InputBlock`: that block declares a
    /// `[1,3,H,W]` FLOAT tensor (three planes), which cannot be fed from a
    /// single-channel `u16` buffer and makes MNN's resize-on-demand refuse the
    /// session outright.
    pub const YUV: Self = Self {
        label: "YUV",
        stats_only: false,
        level: PipelineLevel::Medium,
        input_type: "raw",
        use_unpack: true,
        force_input16: false,
        use_gpu_split_head: false,
        use_fcs: false,
        use_ldci: false,
        use_ee: true,
        use_bad_pixel: true,
        demosaic_quality: DemosaicQuality::Standard,
        use_local_contrast: false,
        use_unsharp: true,
        use_lsc: false,
        lsc_strength: 0.5,
        use_warp: false,
        use_hdr: false,
        rotate_mode: 0,
        use_zone_stats: true,    // zone stats for multi-illuminant AWB
        use_channel_means: true, // channel means for grey-world AWB
        use_tone_stats: true,    // tone stats for AE metering
        use_histogram: false,    // skip histogram
        stats_downscale_max: 0,  // full resolution
        pipeline_downscale_target: 0,
        post_ccm_downscale: (0, 0),
        eis_margin: 0.0,
        use_bilateral: false,
        use_saturation: true,
        use_vignetting: false,
        use_colorspace: false,
        use_gamma: false,
        use_sharpen: false,
        use_wavelet_denoise: false,
        use_auto_contrast: false,
        use_normalize: false,
        normalize_at_display: false,
        use_tiled_rendering: false,
        tile_count_x: 1,
        tile_count_y: 1,
        tile_overlap: 0,
        output_format: OutputFormat::Bgra,
        display_pattern: DisplayPattern::Bgra,
        opset_mode: 0, // Primitive by default
        fuse_stages: FuseStages::NONE,
    };

    /// Stats-only profile: raw frame in, statistics out, no display chain.
    ///
    /// Not a display-quality preset — the other profiles trade image quality
    /// against processing cost, this one removes the picture entirely. It
    /// exists to isolate the statistics path's cost (the 4K→FHD bench's
    /// head+stats portion, without demosaic/CCM/tone/display) and to feed the
    /// 3A/rectifier controller without paying the full display pipeline per
    /// frame. Build its chain with
    /// [`PipelineProfile::build_stats_only_blocks`](Self::build_stats_only_blocks),
    /// NOT `build_blocks` — that method returns the display chain this profile
    /// deliberately does not carry.
    ///
    /// The chain is the gpu_split packed32 head (`isp_unpack32_blc`, the
    /// `use_gpu_split_head` declaration below) → the `aux_hook_src` stats tap
    /// → the aux blocks every stats flag below turns on (shared
    /// `StatsDownscaleBlock` + zone stats + channel means + tone stats +
    /// coarse histogram + calibration). The stats tap sits where the display
    /// chain's tap sits — after the head's BLC, *before* demosaic — and the
    /// stats blocks read the 4-plane CFA quad there, so no demosaic is needed
    /// for statistics (see `profile/chain/core.rs`).
    ///
    /// Deliberately NOT in [`Self::ALL`]: that list is the display-profile
    /// enumeration (FUSED, WHOLE and YUV are also outside it), and a chain
    /// with no display output does not belong in a list the CLI/UI walk as
    /// "available pipelines".
    ///
    /// Output contract: the composed graph's outputs are the stats tensors
    /// (`ZoneStatsBlock/frame`, `ChannelMeansBlock/frame`,
    /// `ToneStatsBlock/frame`, `CoarseHistogramBlock/frame`,
    /// `CalibrationBlock/frame`) — there is no display output. A consumer
    /// must NOT treat a resulting `IspFrame`'s `data` as pixels; the
    /// statistics travel through the engine's stats path (the controller
    /// feed — e.g. tract's `decode_stats_snapshot` → `StatsFeed`).
    /// `pipeline_downscale_target` must stay 0: there is no main chain to
    /// shrink, and a non-zero value would point the aux blocks at an
    /// `aux_hook_ds/out` tap this chain does not build.
    pub const STATS: Self = Self {
        label: "STATS",
        stats_only: true,
        // A 3A-only workload is the lightest class of work the level gates.
        level: PipelineLevel::Lite,
        input_type: "raw",
        use_unpack: true,
        force_input16: false,
        // The packed32 gpu_split head: graph input is the packed INT32
        // [1,1,H,W/2] RAW16 view verbatim (id `isp_unpack32_blc`), the
        // required head for the stats-only chain.
        use_gpu_split_head: true,
        // No display stages: everything below the tap is statistics only.
        use_fcs: false,
        use_ldci: false,
        use_ee: false,
        use_bad_pixel: false,
        demosaic_quality: DemosaicQuality::Standard,
        use_local_contrast: false,
        use_unsharp: false,
        use_lsc: false,
        lsc_strength: 0.5,
        use_warp: false,
        use_hdr: false,
        rotate_mode: 0,
        // Every statistics block on: this profile's whole purpose is the
        // aux outputs.
        use_zone_stats: true,    // zone RGB means for multi-illuminant AWB
        use_channel_means: true, // channel means for grey-world AWB
        use_tone_stats: true,    // luma stats for AE metering
        use_histogram: true,     // 16-bin histogram for AE clipping detection
        // The same pooled-stats choice the production FUSED/HEAVY chains
        // made (measured: ~38% of the frame's stats cost, the means do not
        // move); set 0 to measure the stats path at full resolution.
        stats_downscale_max: 540,
        // No main chain: the display downscale lever does not apply (see the
        // doc comment above).
        pipeline_downscale_target: 0,
        post_ccm_downscale: (0, 0),
        eis_margin: 0.0,
        use_bilateral: false,
        use_saturation: false,
        use_vignetting: false,
        use_colorspace: false,
        use_gamma: false,
        use_sharpen: false,
        use_wavelet_denoise: false,
        use_auto_contrast: false,
        use_normalize: false,
        normalize_at_display: false,
        use_tiled_rendering: false,
        tile_count_x: 1,
        tile_count_y: 1,
        tile_overlap: 0,
        // No display stage emits, so no format is produced; PackedRgb is the
        // inert default the other no-display paths fall back to.
        output_format: OutputFormat::PackedRgb,
        display_pattern: DisplayPattern::Bgra,
        // Primitive: the stats-only chain must run on every engine that
        // accepts arbitrary chains (tract, direct_vulkan, MNN), and fused
        // `isp.*` ops are a display-chain optimisation this profile does not
        // carry.
        opset_mode: 0,
        fuse_stages: FuseStages::NONE,
    };

    /// All built-in profiles.
    pub const ALL: [Self; 7] = [
        Self::LITE,
        Self::MED,
        Self::HEAVY,
        Self::PRO,
        Self::TEST,
        Self::UNIFIED,
        Self::HDR,
    ];

    /// Create a custom profile with override flags.
    pub const fn custom(
        label: &'static str,
        level: PipelineLevel,
        input_type: &'static str,
        use_unpack: bool,
        use_fcs: bool,
        use_ldci: bool,
        use_ee: bool,
        use_bad_pixel: bool,
        demosaic_quality: DemosaicQuality,
        use_local_contrast: bool,
        use_unsharp: bool,
        use_lsc: bool,
        use_warp: bool,
        use_hdr: bool,
        rotate_mode: i32, // 0=none, 1=rot90, 2=rot180, 3=rot270, 4=hflip, 5=vflip
        use_zone_stats: bool, // per-zone RGB means (AveragePool) for multi-illuminant AWB
        use_channel_means: bool, // global channel means (ReduceMean) for grey-world AWB
        use_tone_stats: bool, // luma mean/min/max + clipped/shadows for AE metering
        use_histogram: bool, // 16-bin luminance histogram for AE and clipping detection
        stats_downscale_max: u32, // max pixel dimension for stats (0 = full res)
        pipeline_downscale_target: u32, // max pixel dimension for main pipeline (0 = full res)
        post_ccm_downscale: (u32, u32), // (w, h) downscale right after CCM, (0,0) = off
        eis_margin: f64,  // EIS margin fraction (0.05 = 5%), default 0.0
        use_bilateral: bool, // bilateral filter (edge-preserving denoise)
        use_saturation: bool, // saturation control
        use_vignetting: bool, // vignetting correction
        use_colorspace: bool, // color space conversion
        use_gamma: bool,  // gamma correction
        use_sharpen: bool, // sharpening
        use_wavelet_denoise: bool, // wavelet denoising
        use_auto_contrast: bool, // auto contrast
        use_normalize: bool, // normalization
        normalize_at_display: bool, // fold the normalise divide into the display stage
        use_tiled_rendering: bool, // enable tiled rendering for high-res output
        tile_count_x: u32, // horizontal tile count (e.g., 2 for 4K→4K)
        tile_count_y: u32, // vertical tile count (e.g., 2 for 4K→4K)
        tile_overlap: u32, // overlap pixels between tiles for convolution
        opset_mode: i32,  // 0=Primitive, 1=Custom, 2=MnnIspMin
        fuse_stages: FuseStages, // per-stage allowlist for fused isp.* emission
    ) -> Self {
        Self {
            label,
            // Custom profiles built here are display-bearing chains; the
            // stats-only shape is the dedicated `STATS` const (built by
            // `build_stats_only_blocks`), never a user-configured profile.
            stats_only: false,
            level,
            input_type,
            use_unpack,
            force_input16: false,
            use_gpu_split_head: false,
            use_fcs,
            use_ldci,
            use_ee,
            use_bad_pixel,
            demosaic_quality,
            use_local_contrast,
            use_unsharp,
            use_lsc,
            fuse_stages,
            lsc_strength: 0.5,
            use_warp,
            use_hdr,
            rotate_mode,
            use_zone_stats,            // per-zone RGB means (AWB multi-illuminant)
            use_channel_means,         // global channel means (grey-world AWB)
            use_tone_stats,            // luma stats for AE metering
            use_histogram,             // 16-bin luminance histogram
            stats_downscale_max,       // adaptive stats downscale
            pipeline_downscale_target, // main pipeline downscale target
            post_ccm_downscale,        // post-CCM downscale (w, h)
            eis_margin,                // EIS margin fraction
            use_bilateral,             // bilateral filter
            use_saturation,            // saturation control
            use_vignetting,            // vignetting correction
            use_colorspace,            // color space conversion
            use_gamma,                 // gamma correction
            use_sharpen,               // sharpening
            use_wavelet_denoise,       // wavelet denoising
            use_auto_contrast,         // auto contrast
            use_normalize,             // normalization
            normalize_at_display,      // defer the divide to display
            use_tiled_rendering,       // enable tiled rendering
            tile_count_x,              // horizontal tile count
            tile_count_y,              // vertical tile count
            tile_overlap,              // overlap pixels
            output_format: OutputFormat::PackedRgb,
            display_pattern: DisplayPattern::Bgra,
            opset_mode,
        }
    }

    /// Whether this profile states its RGB working size with an explicit
    /// downscale stage instead of leaving it implicit in the packed-CFA and
    /// demosaic strides.
    ///
    /// `CfaBlockPacked` extracts 2×2 Bayer quads (halving both edges) and the
    /// demosaic mixes 4→3 channels at that same grid, so the RGB tail of every
    /// RAW profile runs at half the sensor resolution. For LITE that was an
    /// undeclared side effect; the builder now emits an explicit downscale to
    /// the same geometry so the chain carries the size it actually produces.
    pub fn declares_rgb_working_size(&self) -> bool {
        self.label == "LITE"
    }

    /// True when the input head is the packed32 gpu_split head
    /// (`NormalizeBlcUnpack32Cfa` with `.with_gpu_split()`), which applies
    /// BLC inside the head, so the core stage must not emit a second
    /// `BlcBlock`. The head is selected only when `use_gpu_split_head` is
    /// set on a RAW profile: LITE declares it (`true`, the shared packed32
    /// head), every other profile const keeps `false`, and the tract path
    /// no longer patches it at runtime (the const owns the declaration).
    pub fn head_applies_blc(&self) -> bool {
        self.use_gpu_split_head && self.input_type == "raw"
    }

    /// Force the pure 16-bit raw input convention (`[1,1,H,W]` INT16) instead
    /// of the packed 2×int16-as-int32 tensor. The MNN converter upcasts the
    /// INT16 input to FLOAT32; the engine adapts to either convention.
    pub fn with_force_input16(mut self) -> Self {
        self.force_input16 = true;
        self
    }

    /// Override the packed-split input convention (`[1,2,H,W/2]` INT32).
    /// `false` selects the legacy raw `[1,1,H,W]` INT32 head (unless
    /// `force_input16` is set, which takes precedence).
    pub fn with_use_unpack(mut self, use_unpack: bool) -> Self {
        self.use_unpack = use_unpack;
        self
    }

    /// Turn the statistics (aux) stage set off — the perf-profile lever.
    ///
    /// `false` clears the four stats flags ([`Self::use_zone_stats`],
    /// [`Self::use_channel_means`], [`Self::use_tone_stats`],
    /// [`Self::use_histogram`]) and zeroes `stats_downscale_max`, so
    /// [`Self::build_aux_blocks`] returns an empty vector at any input size
    /// and the profile composes the display chain alone. This is the R3
    /// mirror (`docs/performance/20261220-tract-perf-targets.md`): an
    /// engine that never reads the stats reduces must not compute them —
    /// the stats kernels are absent from the graph, not merely unread.
    ///
    /// The main chain is unchanged — `build_blocks` reads no stats flag —
    /// and the `aux_hook_src`/`aux_hook_out` identity taps stay in it as
    /// unconsumed dead-end outputs (chain validation checks read-tensor
    /// resolvability only, so they are harmless).
    ///
    /// [`Self::FUSED`].with_stats(false) is the no-stats FUSED perf chain:
    /// the production display chain with zero stats overhead. The 3A loop
    /// is open on it by design — the same stance as [`Self::WHOLE`]: a
    /// chain that measures nothing should say so, not pretend to close the
    /// loop.
    ///
    /// `true` is a no-op: the method exists to turn stats OFF, and which
    /// stats a profile carries is the profile's own declaration.
    ///
    /// Engine acceptance: engines that compose arbitrary chains (CPU,
    /// direct_vulkan, tract, MNN) run a no-aux chain unchanged. The Burn
    /// engine accepts it as its `FUSED_NO_STATS` pipeline kind (display chain
    /// only, no stats outputs) on the IR-IR runtime graph; the structural
    /// match lives in `cam-burn/src/pipeline/kind.rs`.
    pub fn with_stats(mut self, stats: bool) -> Self {
        if !stats {
            self.use_zone_stats = false;
            self.use_channel_means = false;
            self.use_tone_stats = false;
            self.use_histogram = false;
            self.stats_downscale_max = 0;
        }
        self
    }

    /// Whether the profile declares any statistics block.
    ///
    /// True when one of the four stats flags ([`Self::use_zone_stats`],
    /// [`Self::use_channel_means`], [`Self::use_tone_stats`],
    /// [`Self::use_histogram`]) is on, i.e. when [`Self::build_aux_blocks`]
    /// produces the statistics chain. [`Self::FUSED`].with_stats(false) is the
    /// no-stats perf profile and answers `false`; [`Self::STATS`] answers
    /// `true`.
    pub fn has_stats(&self) -> bool {
        self.use_zone_stats || self.use_channel_means || self.use_tone_stats || self.use_histogram
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pipeline::IspBlock;

    #[test]
    fn test_fused_demosaic_ccm_omits_bayer_wb_block() {
        let mut p = PipelineProfile::FUSED;
        let fused = p.build_blocks(64, 64, 2);
        assert!(
            !fused.iter().any(|b| b.id() == "bayer_wb"),
            "fused demosaic+CCM must absorb WB instead of emitting BayerWbBlock"
        );

        p.fuse_stages.demosaic_ccm = false;
        let primitive = p.build_blocks(64, 64, 2);
        assert!(
            primitive.iter().any(|b| b.id() == "bayer_wb"),
            "primitive demosaic needs the separate WB block"
        );
    }

    #[test]
    fn test_fused_heads_are_compiled_together() {
        let f = FuseStages::ALL;
        assert!(f.unpack32_blc_normal_cfa);
        assert!(f.unpack16_blc_normal_cfa);
        assert!(f.unpack_blc_normal_cfa);
        let n = FuseStages::NONE;
        assert!(!n.unpack32_blc_normal_cfa);
        assert!(!n.unpack16_blc_normal_cfa);
        assert!(!n.unpack_blc_normal_cfa);
    }

    #[test]
    fn test_fused_head_shader_paths_all() {
        let paths = FuseStages::ALL.fused_head_shader_paths();
        assert_eq!(
            paths,
            vec![
                "isp.unpack32_blc_normal_cfa",
                "isp.unpack16_blc_normal_cfa",
                "isp.unpack_blc_normal_cfa",
            ]
        );
    }

    #[test]
    fn test_fused_head_shader_paths_none_is_empty() {
        assert!(FuseStages::NONE.fused_head_shader_paths().is_empty());
    }

    #[test]
    fn test_fused_heads_require_mnn_isp_min() {
        // Both fused heads only ever emit under opset 2 (MnnIspMin).
        let f = FuseStages::ALL;
        assert!(!f.allows(0, f.unpack32_blc_normal_cfa)); // Primitive
        assert!(!f.allows(1, f.unpack16_blc_normal_cfa)); // Custom
        assert!(f.allows(2, f.unpack32_blc_normal_cfa)); // MnnIspMin
        assert!(f.allows(2, f.unpack16_blc_normal_cfa));
    }

    #[test]
    fn test_lite_profile() {
        let p = PipelineProfile::LITE;
        assert_eq!(p.label, "LITE");
        assert_eq!(p.level, PipelineLevel::Lite);
        assert!(!p.use_fcs);
        assert!(!p.use_ldci);
        assert!(!p.use_ee);
        assert!(!p.use_bad_pixel);
    }

    #[test]
    fn test_heavy_profile() {
        let p = PipelineProfile::HEAVY;
        assert!(p.use_fcs);
        assert!(p.use_ldci);
        assert!(p.use_ee);
        assert!(p.use_bad_pixel);
        assert!(p.use_lsc);
        assert_eq!(p.demosaic_quality, DemosaicQuality::Edge);
    }

    /// Chains keep their *stage* count; the identity bridges that used to pad
    /// it are an emission detail and are off by default (see
    /// `BRIDGE_IDENTITIES`), so the expected length follows that switch.
    #[test]
    fn test_build_blocks_lite() {
        let blocks = PipelineProfile::LITE.build_blocks(128, 72, 0);
        // The count is not the contract — the *shape* is. Pass-through blocks
        // are elided (see `GraphComposer::elide_noops`), so asserting a length
        // would pin an emission detail instead of the pipeline.
        assert!(!blocks.is_empty(), "LITE built no blocks");
        assert_eq!(
            blocks[0].id(),
            "isp_unpack32_blc",
            "LITE's sensor stage is the gpu_split packed32 head, got '{}'",
            blocks[0].id()
        );
        assert_eq!(
            blocks.last().unwrap().id(),
            "display",
            "LITE must end at the display stage"
        );
        assert!(
            !blocks.iter().any(|b| b.is_noop()),
            "no pass-through block should survive into the graph"
        );
    }

    #[test]
    fn test_build_blocks_heavy() {
        let blocks = PipelineProfile::HEAVY.build_blocks(128, 72, 0);
        assert!(!blocks.is_empty(), "HEAVY built no blocks");
        assert!(
            blocks[0].id().starts_with("raw_input"),
            "HEAVY must start at the sensor, got '{}'",
            blocks[0].id()
        );
        assert_eq!(blocks.last().unwrap().id(), "display");
        assert!(
            !blocks.iter().any(|b| b.is_noop()),
            "no pass-through block should survive into the graph"
        );
        // HEAVY's distinguishing feature is the bad-pixel stage.
        assert!(
            blocks.iter().any(|b| b.id().starts_with("blc_dpc")),
            "HEAVY should keep its bad-pixel correction"
        );
    }

    /// HEAVY is the "everything that must still be correct" profile: every
    /// stage it turns on has to survive into the wired chain.
    #[test]
    fn test_heavy_chain_keeps_its_stages() {
        let blocks = PipelineProfile::HEAVY.build_blocks(640, 480, 0);
        let ids: Vec<&str> = blocks.iter().map(|b| b.id()).collect();
        for stage in [
            "blc_dpc",
            "fcs",
            "ldci",
            "ee",
            "bilateral",
            "vignetting",
            "sharpen",
        ] {
            assert!(
                ids.iter().any(|id| id.starts_with(stage)),
                "HEAVY lost the {stage} stage: {ids:?}"
            );
        }
        assert_eq!(ids.first(), Some(&"raw_input_packed"));
        assert_eq!(ids.last(), Some(&"display"));
    }

    /// The stats branch must build for any tap size, including the degenerate
    /// ones a failed or tiny chain produces.
    #[test]
    fn test_build_aux_blocks_survives_edge_case_dims() {
        for profile in [
            PipelineProfile::LITE,
            PipelineProfile::HEAVY,
            PipelineProfile::PRO,
        ] {
            for (h, w) in [(0i64, 0i64), (-4, -4), (1, 1), (3, 5), (1080, 1920)] {
                let aux = profile.build_aux_blocks(h, w);
                assert!(
                    !aux.is_empty(),
                    "{} built no stats for {h}x{w}",
                    profile.label
                );
            }
        }
    }

    /// LITE's RGB working size used to be an undeclared side effect of the
    /// packed-CFA stride and the 4→3 demosaic. It is now an explicit stage.
    #[test]
    fn test_lite_declares_rgb_working_size() {
        assert!(PipelineProfile::LITE.declares_rgb_working_size());
        assert!(!PipelineProfile::HEAVY.declares_rgb_working_size());

        let blocks = PipelineProfile::LITE.build_blocks(1920, 1080, 0);
        assert!(
            blocks.iter().any(|b| b.id().contains("downscale")),
            "LITE must carry an explicit downscale stage, got {:?}",
            blocks.iter().map(|b| b.id()).collect::<Vec<_>>()
        );
        // The declared size is the half-resolution RGB grid, and the chain
        // still ends at display (the downscale sits in the tail, not after it).
        assert_eq!(blocks.last().unwrap().id(), "display");
    }

    /// A caller-supplied `post_ccm_downscale` still wins over the declaration.
    #[test]
    fn test_lite_explicit_downscale_honours_override() {
        let mut p = PipelineProfile::LITE;
        p.post_ccm_downscale = (320, 180);
        let blocks = p.build_blocks(1920, 1080, 0);
        let ds = blocks
            .iter()
            .find(|b| b.id() == "adaptive_downscale")
            .expect("explicit downscale stage");
        let dbg = format!("{:?}", ds);
        assert!(dbg.contains("320"), "override not applied: {}", dbg);
        assert!(dbg.contains("180"), "override not applied: {}", dbg);
    }

    /// Degenerate geometry and an unsupported Bayer pattern must build a
    /// usable chain rather than panic. This used to assert on height and
    /// packed width.
    #[test]
    fn test_build_blocks_survives_edge_case_dims() {
        for profile in [PipelineProfile::LITE, PipelineProfile::HEAVY] {
            for (w, h) in [
                (0u32, 0u32),
                (1, 1),
                (2, 2),
                (3, 3),
                (1, 100),
                (100, 1),
                (127, 71),
            ] {
                for pattern in [-1, 0, 3, 4, 99] {
                    let blocks = profile.build_blocks(w, h, pattern);
                    assert!(
                        !blocks.is_empty(),
                        "{} built nothing for {w}x{h} pattern {pattern}",
                        profile.label
                    );
                    // LITE's sensor stage is the gpu_split packed32 head; HEAVY
                    // keeps the legacy raw_input_packed head.
                    let head_ok = if profile.label == "LITE" {
                        blocks[0].id() == "isp_unpack32_blc"
                    } else {
                        blocks[0].id().starts_with("raw_input")
                    };
                    assert!(
                        head_ok,
                        "{} must start at its sensor head for {w}x{h} pattern {pattern}, got '{}'",
                        profile.label,
                        blocks[0].id()
                    );
                    assert_eq!(
                        blocks.last().unwrap().id(),
                        "display",
                        "{} must end at display for {w}x{h} pattern {pattern}",
                        profile.label
                    );
                }
            }
        }
    }

    /// Same inputs, same chain: the count must not drift between builds.
    #[test]
    fn test_profile_block_counts_are_stable() {
        for profile in [
            PipelineProfile::LITE,
            PipelineProfile::HEAVY,
            PipelineProfile::FUSED,
        ] {
            let first = profile.build_blocks(128, 72, 0).len();
            let second = profile.build_blocks(128, 72, 0).len();
            assert_eq!(
                first, second,
                "{} chain count drifted between identical builds",
                profile.label
            );
            assert!(first > 0, "{} built no blocks", profile.label);
        }
    }

    /// FUSED carries lens shading in the Bayer domain (post-CFA LSC), not the
    /// RGB-tail vignetting stage: the same primitive `Mul` against a runtime
    /// gain map, but applied before demosaic where the physical model holds.
    #[test]
    fn test_fused_includes_lsc_stage() {
        let blocks = PipelineProfile::FUSED.build_blocks(640, 480, 0);
        let ids: Vec<&str> = blocks.iter().map(|b| b.id()).collect();
        assert!(
            ids.contains(&"vignetting"),
            "FUSED lost the LSC stage: {ids:?}"
        );
        // The LSC block declares the four Bayer planes the engine writes.
        let lsc = blocks
            .iter()
            .find(|b| b.id() == "vignetting")
            .expect("LSC stage");
        let extra = lsc.extra_inputs();
        assert_eq!(extra.len(), 1, "one gain map per LSC instance");
        assert_eq!(extra[0].0, "vignetting_lsc/gain_map");
        assert_eq!(
            extra[0].2.get(1).copied(),
            Some(4),
            "LSC gain map is [1,4,h,w], got {:?}",
            extra[0].2
        );
    }

    /// The FUSED chain must stay resolvable and compose, fused ops included.
    #[test]
    fn test_fused_chain_validates_and_composes() {
        let blocks = PipelineProfile::FUSED.build_blocks(640, 480, 0);
        let aux = PipelineProfile::FUSED.build_aux_blocks(480, 640);
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        let aux_refs: Vec<&dyn IspBlock> = aux.iter().map(|b| b.as_ref()).collect();

        let issues = crate::pipeline::validate_chain(&refs, &aux_refs);
        assert!(
            issues.is_empty(),
            "FUSED chain has unresolvable tensors: {issues:?}"
        );

        let onnx = crate::pipeline::GraphComposer::compose_from_vec(&refs, &aux_refs, 16);
        assert!(
            onnx.is_ok(),
            "FUSED chain failed to compose: {:?}",
            onnx.err()
        );
        assert!(!onnx.unwrap().is_empty());
    }

    /// The no-stats perf profile (the R3 mirror: an engine that never reads
    /// the stats reduces must not compute them): `with_stats(false)` clears
    /// the four stats flags and the stats downscale, so the flag-driven aux
    /// builder returns nothing at any tap size — including the sizes where
    /// the stats-enabled profile inserts the shared downscale.
    #[test]
    fn test_with_stats_false_clears_the_stats_stages() {
        let no_stats = PipelineProfile::FUSED.with_stats(false);
        assert!(!no_stats.use_zone_stats);
        assert!(!no_stats.use_channel_means);
        assert!(!no_stats.use_tone_stats);
        assert!(!no_stats.use_histogram);
        assert_eq!(no_stats.stats_downscale_max, 0);

        for (h, w) in [(72i64, 128i64), (480, 640), (2160, 3840)] {
            let aux = no_stats.build_aux_blocks(h, w);
            assert!(
                aux.is_empty(),
                "with_stats(false) must build no aux blocks for {h}x{w}: {:?}",
                aux.iter().map(|b| b.id()).collect::<Vec<_>>()
            );
        }
        // Contrast: the stats-enabled FUSED profile builds its full aux
        // chain (shared downscale + four reductions + calibration) at the
        // size the perf profile stays empty for.
        let aux = PipelineProfile::FUSED.build_aux_blocks(2160, 3840);
        assert!(
            !aux.is_empty(),
            "FUSED must build its stats chain at 2160x3840"
        );
    }

    /// `with_stats(true)` is a no-op — the method exists to turn stats OFF,
    /// and which stats a profile carries is the profile's own declaration.
    #[test]
    fn test_with_stats_true_is_a_noop() {
        let p = PipelineProfile::FUSED.with_stats(true);
        assert!(p.use_zone_stats);
        assert!(p.use_channel_means);
        assert!(p.use_tone_stats);
        assert!(p.use_histogram);
        assert_eq!(
            p.stats_downscale_max,
            PipelineProfile::FUSED.stats_downscale_max
        );
        assert_eq!(
            p.build_aux_blocks(480, 640).len(),
            PipelineProfile::FUSED.build_aux_blocks(480, 640).len()
        );
    }

    /// The stats flags drive `build_aux_blocks` only: the main chain is
    /// identical with stats on or off — the `aux_hook_src`/`aux_hook_out`
    /// taps stay as unconsumed dead-end outputs. The head remains the
    /// production packed-INT32 head and the chain stays display-complete.
    #[test]
    fn test_with_stats_false_keeps_the_display_chain() {
        let with_stats = PipelineProfile::FUSED.build_blocks(640, 480, 0);
        let no_stats = PipelineProfile::FUSED
            .with_stats(false)
            .build_blocks(640, 480, 0);
        let with_stats_ids: Vec<&str> = with_stats.iter().map(|b| b.id()).collect();
        let ids: Vec<&str> = no_stats.iter().map(|b| b.id()).collect();
        assert_eq!(
            with_stats_ids, ids,
            "the stats flags must not change the main chain"
        );
        assert_eq!(
            ids.first(),
            Some(&"isp_unpack32_blc"),
            "the production packed-INT32 head"
        );
        assert_eq!(
            ids.last(),
            Some(&"display"),
            "the chain must end at display"
        );
        for id in &ids {
            for stats_stage in [
                "zone_stats",
                "channel_means",
                "tone_stats",
                "histogram",
                "calibration",
                "stats_downscale",
            ] {
                assert!(
                    !id.starts_with(stats_stage),
                    "a stats block leaked into the main chain: {id}"
                );
            }
        }
    }

    /// The no-stats FUSED chain validates and composes with an empty aux
    /// list: every read tensor resolves, the taps are dead ends, and the
    /// composer emits the display graph (the plan-level proof an engine
    /// builds).
    #[test]
    fn test_fused_no_stats_chain_validates_and_composes() {
        let blocks = PipelineProfile::FUSED
            .with_stats(false)
            .build_blocks(640, 480, 0);
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        let issues = crate::pipeline::validate_chain(&refs, &[]);
        assert!(
            issues.is_empty(),
            "no-stats FUSED chain has unresolvable tensors: {issues:?}"
        );
        let onnx = crate::pipeline::GraphComposer::compose_from_vec(&refs, &[], 16);
        assert!(
            onnx.is_ok(),
            "no-stats FUSED chain failed to compose: {:?}",
            onnx.err()
        );
        assert!(!onnx.unwrap().is_empty());
    }

    /// The stats-only chain is the packed32 head, the stats tap and the aux
    /// blocks the stats flags enable — and no display chain.
    #[test]
    fn test_stats_only_chain_is_head_tap_and_stats_without_display() {
        assert_eq!(
            PipelineProfile::STATS.pipeline_downscale_target,
            0,
            "a stats-only chain has no main-chain downscale stage"
        );
        let blocks = PipelineProfile::STATS.build_stats_only_blocks(3840, 2160, 0);
        assert!(!blocks.is_empty(), "STATS built no blocks");
        let ids: Vec<&str> = blocks.iter().map(|b| b.id()).collect();
        assert_eq!(
            ids.first(),
            Some(&"isp_unpack32_blc"),
            "STATS's head is the gpu_split packed32 head: {ids:?}"
        );
        assert!(
            ids.contains(&"aux_hook_src"),
            "missing the stats tap: {ids:?}"
        );
        assert!(
            !ids.contains(&"display"),
            "stats-only must have no display stage: {ids:?}"
        );
        for want in [
            "stats_downscale",
            "zone_stats",
            "channel_means",
            "tone_stats",
            "histogram",
            "calibration",
        ] {
            assert!(ids.contains(&want), "missing stats block {want}: {ids:?}");
        }
        for unwanted in ["demosaic", "ccm", "tone", "bayer_wb"] {
            assert!(
                !ids.contains(&unwanted),
                "{unwanted} leaked into the stats-only chain: {ids:?}"
            );
        }
        assert!(
            blocks.iter().all(|b| !b.is_noop()),
            "no pass-through block should survive into the graph"
        );
    }

    /// The stats-only chain validates and composes, and its shape derives the
    /// StatsOnly decode contract (no display tensor; the frame carries stats).
    #[test]
    fn test_stats_only_chain_validates_composes_and_derives_stats_mode() {
        let blocks = PipelineProfile::STATS.build_stats_only_blocks(640, 480, 0);
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        let issues = crate::pipeline::validate_chain(&refs, &[]);
        assert!(
            issues.is_empty(),
            "stats-only chain has unresolvable tensors: {issues:?}"
        );
        assert_eq!(
            crate::engine::derive_pipeline_mode(&refs),
            crate::engine::PipelineMode::StatsOnly,
            "the chain must derive the StatsOnly decode contract"
        );
        let onnx = crate::pipeline::GraphComposer::compose_from_vec(&refs, &[], 16);
        assert!(
            onnx.is_ok(),
            "stats-only chain failed to compose: {:?}",
            onnx.err()
        );
        assert!(!onnx.unwrap().is_empty());
    }

    /// `has_stats` reflects the four stats flags: STATS and FUSED carry stats,
    /// the no-stats perf profile does not.
    #[test]
    fn test_has_stats_reflects_the_flags() {
        assert!(PipelineProfile::STATS.has_stats());
        assert!(PipelineProfile::FUSED.has_stats());
        assert!(!PipelineProfile::FUSED.with_stats(false).has_stats());
    }

    #[test]
    fn test_build_blocks_inserts_rotate_before_display() {
        let mut p = PipelineProfile::LITE;
        p.rotate_mode = 3;
        let blocks = p.build_blocks(128, 72, 0);
        let rotate = blocks
            .iter()
            .position(|b| b.id() == "rotate")
            .expect("rotate mode must insert a standalone RotateBlock");
        let display = blocks
            .iter()
            .position(|b| b.id() == "display")
            .expect("chain must still end at display");
        assert_eq!(display, rotate + 1, "rotate must feed display directly");
        assert_eq!(blocks.last().unwrap().id(), "display");
    }

    #[test]
    fn test_rotate_mode_falls_back_from_whole_pipeline_fusion() {
        let mut p = PipelineProfile::WHOLE;
        p.rotate_mode = 1;
        let blocks = p.build_blocks(128, 72, 0);
        assert!(
            blocks.iter().any(|b| b.id() == "rotate"),
            "whole-pipeline fusion must fall back so RotateBlock can run"
        );
        assert!(blocks.iter().any(|b| b.id() == "display"));
    }

    #[test]
    fn test_yuv_profile_uses_packed_raw_head() {
        // The app hands the engine a Bayer-shaped `u16` buffer even on the YUV
        // fallback, so the YUV profile must compose the same packed RAW head
        // the RAW profiles use. A `Yuv420InputBlock` head would declare a
        // `[1,3,H,W]` float tensor that no `u16` frame can fill.
        let p = PipelineProfile::YUV;
        assert_eq!(p.input_type, "raw");
        assert!(p.use_unpack);
        assert!(!p.force_input16);

        let blocks = p.build_blocks(128, 72, 0);
        assert!(!blocks.is_empty());
        assert_eq!(
            blocks[0].id(),
            "raw_input_packed",
            "YUV profile head should be the packed RAW head, got '{}'",
            blocks[0].id()
        );
    }

    #[test]
    fn test_custom_profile() {
        let p = PipelineProfile::custom(
            "CUSTOM",
            PipelineLevel::Pro,
            "raw",
            true,
            true,
            true,
            true,
            true,
            DemosaicQuality::Edge,
            true,
            true,
            true,
            true,
            false,
            0,      // rotate_mode: none
            true,   // use_zone_stats
            false,  // use_channel_means
            true,   // use_tone_stats
            false,  // use_histogram
            0,      // stats_downscale_max
            0,      // pipeline_downscale_target
            (0, 0), // post_ccm_downscale
            0.0,    // eis_margin
            true,   // use_bilateral
            true,   // use_saturation
            true,   // use_vignetting
            false,  // use_colorspace
            true,   // use_gamma
            true,   // use_sharpen
            false,  // use_wavelet_denoise
            false,  // use_auto_contrast
            false,  // use_normalize
            false,  // normalize_at_display
            false,  // use_tiled_rendering
            1,      // tile_count_x
            1,      // tile_count_y
            0,      // tile_overlap
            0,      // opset_mode: Primitive
            FuseStages::NONE,
        );
        assert_eq!(p.label, "CUSTOM");
        assert!(p.use_warp);
        assert!(!p.use_hdr);
        assert!(p.use_zone_stats);
        assert!(!p.use_channel_means);
        assert!(p.use_tone_stats);
        assert!(!p.use_histogram);
    }

    #[test]
    fn test_legacy_float_path() {
        // Old FLOAT path: use_unpack=false, no UnpackBlock in pipeline
        let p = PipelineProfile::custom(
            "LEGACY",
            PipelineLevel::Lite,
            "raw",
            false,
            false,
            false,
            false,
            false,
            DemosaicQuality::Standard,
            false,
            false,
            false,
            false,
            false,
            0,      // rotate_mode: none
            false,  // use_zone_stats
            false,  // use_channel_means
            false,  // use_tone_stats
            false,  // use_histogram
            0,      // stats_downscale_max
            0,      // pipeline_downscale_target
            (0, 0), // post_ccm_downscale
            0.0,    // eis_margin
            false,  // use_bilateral
            false,  // use_saturation
            false,  // use_vignetting
            false,  // use_colorspace
            false,  // use_gamma
            false,  // use_sharpen
            false,  // use_wavelet_denoise
            false,  // use_auto_contrast
            false,  // use_normalize
            false,  // normalize_at_display
            false,  // use_tiled_rendering
            1,      // tile_count_x
            1,      // tile_count_y
            0,      // tile_overlap
            0,      // opset_mode: Primitive
            FuseStages::NONE,
        );
        let blocks = p.build_blocks(128, 72, 0);
        assert!(!blocks.is_empty(), "legacy profile built no blocks");
        assert!(
            blocks[0].id().starts_with("raw_input"),
            "legacy must start at the sensor, got '{}'",
            blocks[0].id()
        );

        // The point of this profile is the *absence* of `unpack`: the old float
        // path feeds a `[1,1,H,W]` plane straight into normalize.
        let ids: Vec<&str> = blocks.iter().map(|b| b.id()).collect();
        assert!(
            !ids.iter().any(|id| id.starts_with("unpack")),
            "legacy float path should have no Unpack block, got {ids:?}"
        );
        let normalize_at = ids
            .iter()
            .position(|id| *id == "normalize")
            .unwrap_or_else(|| panic!("legacy chain has no normalize: {ids:?}"));
        assert_eq!(
            normalize_at, 1,
            "normalize should follow raw_input directly, got {ids:?}"
        );
    }

    #[test]
    fn test_block_count() {
        // `block_count()` feeds memory estimates, so it has to be the count the
        // graph really contains. Pass-through blocks are elided and bridges are
        // off by default, so a literal number would go stale every time either
        // of those changes — assert the relationship instead.
        let lite = PipelineProfile::LITE.block_count();
        let lite_stages = PipelineProfile::LITE.build_blocks(128, 72, 0).len();
        let lite_aux = PipelineProfile::LITE.build_aux_blocks(72, 128).len();
        assert_eq!(
            lite,
            lite_stages + lite_aux,
            "LITE count must match its parts"
        );

        let heavy = PipelineProfile::HEAVY.block_count();
        let heavy_stages = PipelineProfile::HEAVY.build_blocks(128, 72, 0).len();
        // block_count() queries the aux blocks at the same tiny geometry it uses
        // for the main chain, and build_aux_blocks can add a stats downscale
        // depending on the size it is given. Mirror the call exactly.
        let heavy_aux = PipelineProfile::HEAVY.build_aux_blocks(72, 128).len();
        assert_eq!(
            heavy,
            heavy_stages + heavy_aux,
            "HEAVY count must match its parts"
        );

        // HEAVY has strictly more work in it than LITE (bad pixel, LSC, edge
        // demosaic), which is the property the number is there to express.
        assert!(heavy > lite, "HEAVY should carry more stages than LITE");
    }

    #[test]
    fn test_build_aux_blocks_lite() {
        let aux = PipelineProfile::LITE.build_aux_blocks(1080, 1920);
        // LITE: zone_stats + channel_means + calibration
        assert_eq!(aux.len(), 3, "LITE stats: zone + channel + calibration");
        assert_eq!(aux[0].id(), "zone_stats");
        assert_eq!(aux[1].id(), "channel_means");
    }

    #[test]
    fn test_build_aux_blocks_pro() {
        let aux = PipelineProfile::PRO.build_aux_blocks(1080, 1920);
        // PRO: zone_stats + channel_means + tone_stats + histogram + calibration
        assert_eq!(aux.len(), 5, "PRO stats: all 4 + calibration");
    }

    #[test]
    fn test_build_aux_blocks_test() {
        let aux = PipelineProfile::TEST.build_aux_blocks(1080, 1920);
        // TEST: zone_stats + calibration
        assert_eq!(aux.len(), 2, "TEST stats: zone_stats + calibration");
    }

    /// LITE is the exception: it declares the shared packed32 gpu_split
    /// head (`use_gpu_split_head: true`). Every other profile const, WHOLE,
    /// YUV and `custom()` keep the flag false, so their chains stay
    /// byte-identical to before.
    #[test]
    fn test_gpu_split_head_defaults_false() {
        assert!(
            PipelineProfile::LITE.use_gpu_split_head,
            "LITE must declare use_gpu_split_head true (the packed32 head)"
        );
        for profile in [
            PipelineProfile::MED,
            PipelineProfile::HEAVY,
            PipelineProfile::PRO,
            PipelineProfile::TEST,
            PipelineProfile::UNIFIED,
            PipelineProfile::HDR,
        ] {
            assert!(
                !profile.use_gpu_split_head,
                "{} must keep use_gpu_split_head false",
                profile.label
            );
        }
        assert!(!PipelineProfile::WHOLE.use_gpu_split_head);
        assert!(!PipelineProfile::YUV.use_gpu_split_head);
        // `custom()` takes 39 positional args and hardcodes
        // `use_gpu_split_head: false` in its body — a custom profile can
        // never opt in through this constructor (only the profile consts /
        // field assignment can), which is exactly what this asserts.
        assert!(
            !PipelineProfile::custom(
                "CUSTOM",
                PipelineLevel::Pro,
                "raw",
                true,  // use_unpack
                false, // use_fcs
                false, // use_ldci
                false, // use_ee
                false, // use_bad_pixel
                DemosaicQuality::Standard,
                false,  // use_local_contrast
                false,  // use_unsharp
                false,  // use_lsc
                false,  // use_warp
                false,  // use_hdr
                0,      // rotate_mode: none
                false,  // use_zone_stats
                false,  // use_channel_means
                false,  // use_tone_stats
                false,  // use_histogram
                0,      // stats_downscale_max
                0,      // pipeline_downscale_target
                (0, 0), // post_ccm_downscale
                0.0,    // eis_margin
                false,  // use_bilateral
                false,  // use_saturation
                false,  // use_vignetting
                false,  // use_colorspace
                false,  // use_gamma
                false,  // use_sharpen
                false,  // use_wavelet_denoise
                false,  // use_auto_contrast
                false,  // use_normalize
                false,  // normalize_at_display
                false,  // use_tiled_rendering
                1,      // tile_count_x
                1,      // tile_count_y
                0,      // tile_overlap
                0,      // opset_mode: Primitive
                FuseStages::NONE,
            )
            .use_gpu_split_head
        );
    }

    /// LITE declares the packed32 gpu_split head, so its default composition
    /// already starts at `NormalizeBlcUnpack32Cfa` (id `isp_unpack32_blc`)
    /// with the packed INT32 `[1,1,H,W/2]` verbatim boundary — no runtime
    /// patch needed. Setting the flag on another RAW profile selects the
    /// same head.
    #[test]
    fn test_gpu_split_head_selects_gpu_split_head_block() {
        // LITE: the const owns the declaration.
        let lite = PipelineProfile::LITE;
        let blocks = lite.build_blocks(128, 72, 0);
        assert!(!blocks.is_empty());
        assert_eq!(
            blocks[0].id(),
            "isp_unpack32_blc",
            "LITE's declared head must be NormalizeBlcUnpack32Cfa, got '{}'",
            blocks[0].id()
        );
        // The head declares INT32 input [1,1,H,W/2].
        assert_eq!(
            blocks[0].input_elem_type(),
            6,
            "gpu_split head input must be INT32"
        );
        // The flag still selects the gpu_split head on any RAW profile that opts in.
        let mut med = PipelineProfile::MED;
        med.use_gpu_split_head = true;
        let blocks = med.build_blocks(128, 72, 0);
        assert_eq!(
            blocks[0].id(),
            "isp_unpack32_blc",
            "gpu_split head must be NormalizeBlcUnpack32Cfa, got '{}'",
            blocks[0].id()
        );
    }

    /// LITE's gpu_split head applies BLC itself, so the core stage must not
    /// emit a second `BlcBlock` (BLC would otherwise be subtracted twice).
    /// Opting back out restores the host-split head with its BlcBlock.
    #[test]
    fn test_gpu_split_head_skips_blc_block() {
        let lite = PipelineProfile::LITE;
        assert!(
            lite.head_applies_blc(),
            "head_applies_blc must be true for gpu_split RAW"
        );
        let blocks = lite.build_blocks(128, 72, 0);
        let ids: Vec<&str> = blocks.iter().map(|b| b.id()).collect();
        assert!(
            !ids.iter().any(|id| id.starts_with("blc")),
            "gpu_split head applies BLC; no BlcBlock may follow: {ids:?}"
        );
        // Opting out restores the BlcBlock.
        let mut opt_out = PipelineProfile::LITE;
        opt_out.use_gpu_split_head = false;
        let blocks = opt_out.build_blocks(128, 72, 0);
        let ids: Vec<&str> = blocks.iter().map(|b| b.id()).collect();
        assert!(
            ids.iter().any(|id| id.starts_with("blc")),
            "without gpu_split, BlcBlock must be present: {ids:?}"
        );
        assert!(!opt_out.head_applies_blc());
    }

    /// With the flag false, every unpacked-raw profile (fuse NONE, rung
    /// `use_unpack` in `profile/chain/head.rs`) keeps its composition
    /// byte-identical to before: starts at raw_input_packed and carries a
    /// BlcBlock. LITE is the exception (declares the gpu_split head on;
    /// covered by test_gpu_split_head_selects_gpu_split_head_block). UNIFIED
    /// and WHOLE are NOT in this loop: their heads are separate lineages that
    /// predate the gpu_split flag — UNIFIED composes the fused
    /// `isp.unpack32_blc_normal_cfa` head (id `isp_unpack32_blc`, MnnIspMin)
    /// and WHOLE the whole-pipeline/force_input16 head; both keep the flag
    /// false (covered by test_gpu_split_head_defaults_false).
    #[test]
    fn test_gpu_split_head_off_is_byte_identical() {
        for profile in [
            PipelineProfile::MED,
            PipelineProfile::HEAVY,
            PipelineProfile::PRO,
            PipelineProfile::TEST,
            PipelineProfile::HDR,
            PipelineProfile::YUV,
        ] {
            let blocks = profile.build_blocks(128, 72, 0);
            let ids: Vec<&str> = blocks.iter().map(|b| b.id()).collect();
            assert_eq!(
                ids.first(),
                Some(&"raw_input_packed"),
                "{} must keep the legacy packed head, got '{}'",
                profile.label,
                blocks.first().map(|b| b.id()).unwrap_or("<none>")
            );
            assert!(
                ids.iter().any(|id| id.starts_with("blc")),
                "{} without gpu_split must keep the BlcBlock: {ids:?}",
                profile.label
            );
            assert!(
                !profile.head_applies_blc(),
                "{} head_applies_blc must be false",
                profile.label
            );
        }
    }
}
