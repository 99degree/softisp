//! Tensor binding and per-family parameter uploads. Split out of
//! `mnnengine/mod.rs`.

use super::*;

/// Look up a cached tensor handle by name prefix (fast — no CString alloc).
fn find<'a>(
    pool: &'a [(String, crate::mnn_sys::MnnTensorSafe)],
    name: &str,
) -> Option<&'a crate::mnn_sys::MnnTensorSafe> {
    pool.iter().find(|(n, _)| n == name).map(|(_, t)| t)
}

// Defaults and per-frame overrides frequently target the same tensor.
// Queue writes by name and upload each tensor once with its FINAL
// value: on Vulkan every copyFromHostTensor is a separate host→device
// transfer with its own barrier, and that per-call latency dominated
// the frame budget (~60 uploads, ~174 ms/frame at 800x600).
enum PendingWrite {
    /// Uploaded with an explicit `[1]` shape — MNN reports a rank-0
    /// tensor's shape as empty, so an empty-shape upload carries no
    /// elements.
    Scalar(f32),
    Array(Vec<f32>),
    /// `extra_input_defaults` are serialized f32 values.
    Raw(Vec<u8>),
}
type Pending = HashMap<String, PendingWrite>;

/// Queues tensor writes by name and owns the reusable upload buffers.
///
/// Every family writer takes `&mut TensorBinder`, so a write never has to
/// thread `pending` and `cache` through by hand. Uploading happens once in
/// [`TensorBinder::flush`] after all families have queued their values.
struct TensorBinder<'a> {
    pending: Pending,
    cache: &'a mut UploadCache,
}

impl<'a> TensorBinder<'a> {
    fn new(cache: &'a mut UploadCache) -> Self {
        Self {
            pending: HashMap::new(),
            cache,
        }
    }

    fn write_f32(&mut self, name: &str, val: f32) {
        self.pending
            .insert(name.to_owned(), PendingWrite::Scalar(val));
    }

    fn write_array(&mut self, name: &str, vals: &[f32]) {
        let mut buf = self.cache.take_f32(name, vals.len());
        buf.extend_from_slice(vals);
        self.pending
            .insert(name.to_owned(), PendingWrite::Array(buf));
    }

    fn write_raw(&mut self, name: &str, data: &[u8]) {
        let mut buf = self.cache.take_raw(name, data.len());
        buf.extend_from_slice(data);
        self.pending.insert(name.to_owned(), PendingWrite::Raw(buf));
    }
}

// Colour-critical tensors only: one compact line per frame keeps the
// on-device log readable while showing which value the GPU actually got.
const TRACE_NAMES: &[&str] = &[
    "DEMOSAICCCMBLOCK/W",
    "BAYERWBBLOCK/BAYER_GAINS",
    "BayerWbBlock/gains",
    "CCMBLOCK/CCM_MATRIX",
    "CcmBlock_ccm/matrix",
    "saturation/scale",
    "ToneBlock/exposure",
    "ToneBlock/contrast",
    "ToneBlock/brightness",
    "ToneBlock/inv_gamma",
    "FcsBlock/gain",
    "isp_pipeline/wb",
    "isp_pipeline/ccm",
    "isp_pipeline/gamma",
    "DisplayBlock/gamma",
    "DisplayBlock/one",
    "isp_unpack32_blc/blc_vals",
    "isp_unpack32_blc/max_val",
    "NormalizeBlock/max_val",
];
fn trace_name(name: &str) -> bool {
    TRACE_NAMES.contains(&name)
}

impl MnnEngine {
    pub(super) fn set_extra_inputs(
        &self,
        pool: &[(String, crate::mnn_sys::MnnTensorSafe)],
        cache: &mut UploadCache,
        ccm: Option<&[f32; 9]>,
        tone: &ToneParams,
        bayer: Option<&[f32; 4]>,
        _awb: Option<&[f32; 3]>,
        bayer_pattern: i32,
        isp_params: Option<&crate::isp_params::IspParams>,
        warp_grid: Option<&[f32]>,
        warp_shading: Option<&[f32]>,
        input_scale: f32,
        white_level: f32,
        blc_values: Option<&[f32; 4]>,
        exposure_gain: f32,
    ) {
        let mut binder = TensorBinder::new(cache);

        self.write_block_defaults(&mut binder, input_scale);

        // DEMOSAICCCMBLOCK/W [3,4,1,1] — fused CCM × demosaic weights
        //
        // The demosaic operation extracts 2×2 Bayer quadrants into 3 RGB
        // output channels.  The weights depend on the sensor's Bayer pattern:
        //
        //   Pattern 0 (RGGB):  R=[1,0,0,0]  G=[0,½,½,0]  B=[0,0,0,1]
        //   Pattern 1 (GRBG):  R=[0,1,0,0]  G=[½,0,0,½]  B=[0,0,1,0]
        //   Pattern 2 (GBRG):  R=[0,0,1,0]  G=[½,0,0,½]  B=[0,1,0,0]
        //   Pattern 3 (BGGR):  R=[0,0,0,1]  G=[0,½,½,0]  B=[1,0,0,0]
        //
        // fused[i,j] = Σₖ ccm[i,k] * demo[k,j]   (i=RGB, j=quadrant)
        const DEMO_RGGB: [f32; 12] = [1.0, 0.0, 0.0, 0.0, 0.0, 0.5, 0.5, 0.0, 0.0, 0.0, 0.0, 1.0];
        const DEMO_BGGR: [f32; 12] = [0.0, 0.0, 0.0, 1.0, 0.0, 0.5, 0.5, 0.0, 1.0, 0.0, 0.0, 0.0];
        const DEMO_GRBG: [f32; 12] = [0.0, 1.0, 0.0, 0.0, 0.5, 0.0, 0.0, 0.5, 0.0, 0.0, 1.0, 0.0];
        const DEMO_GBRG: [f32; 12] = [0.0, 0.0, 1.0, 0.0, 0.5, 0.0, 0.0, 0.5, 0.0, 1.0, 0.0, 0.0];

        // Select demosaic weights by pattern.
        //
        // The encoding is Android's `SENSOR_INFO_COLOR_FILTER_ARRANGEMENT`:
        // 0=RGGB, 1=GRBG, 2=GBRG, 3=BGGR (`softisp_anw::camera::cfa_to_bayer`).
        // This match previously answered 1->BGGR, 2->GRBG, 3->GBRG, which
        // rotates the three non-RGGB patterns by one — so a GRBG sensor got
        // BGGR weights and swapped red and blue outright. The pair chosen must
        // be the one whose planes hold the colours the table assumes, i.e. the
        // table's own name.
        let demo: &[f32; 12] = match bayer_pattern & 3 {
            1 => &DEMO_GRBG,
            2 => &DEMO_GBRG,
            3 => &DEMO_BGGR,
            _ => &DEMO_RGGB,
        };

        // White balance has several possible sinks. Pick the one that survived
        // conversion from the *session*, not from the profile declaration: a
        // fused demosaic+CCM renames both the demosaic and CCM tensors, while a
        // primitive chain keeps them separate, and either may omit BayerWbBlock.
        //
        //   BAYERWBBLOCK/BAYER_GAINS present -> write gains there, fold nothing.
        //   DEMOSAICCCMBLOCK/W present       -> fold gains into the fused 3x4 matrix.
        //   DemosaicBlock/w present          -> fold gains into its 3x4 columns.
        //   CCMBLOCK/CCM_MATRIX only         -> fold a per-colour gain into CCM.
        // Legacy aliases are accepted so already-converted models keep loading.
        let wb_gains: [f32; 4] = bayer.copied().unwrap_or([1.0; 4]);
        let wb_folded =
            tensor_names::find_first(pool, &tensor_names::BAYER_WB_GAINS_ALIASES).is_none();
        let fused_ccm_sink =
            tensor_names::find_first(pool, &tensor_names::DEMOSAIC_CCM_W_ALIASES).is_some();
        let primitive_demosaic_sink = find(pool, "DemosaicBlock/w").is_some();
        let ccm_base: [f32; 9] = ccm
            .copied()
            .unwrap_or([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]);

        // Is a separate tone stage present?
        //
        // The demosaic weights below can absorb contrast and brightness, but only
        // when nothing else will apply them. On the fused chain the `ToneBlock`
        // is still there, and it reads `ToneBlock/contrast` /
        // `ToneBlock/brightness` from its own tensors further down — so folding
        // tone into the weights would apply it twice. On a flat grey test frame
        // with contrast 1.0 and brightness 0.0 that is invisible; on a real scene
        // with the controller at contrast 1.3 it multiplies the channels by 1.69
        // and clips.
        let tone_stage_present = find(pool, "ToneBlock/contrast").is_some();

        self.write_fused_ccm(
            &mut binder,
            demo,
            &ccm_base,
            &wb_gains,
            wb_folded,
            fused_ccm_sink,
            tone_stage_present,
            tone,
            white_level,
            input_scale,
        );

        self.write_coefficient_buffers(
            &mut binder,
            bayer_pattern,
            input_scale,
            white_level,
            blc_values,
        );

        self.write_tone_aliases(&mut binder, isp_params, white_level, input_scale);

        self.write_bayer_gains(
            &mut binder,
            demo,
            &wb_gains,
            wb_folded,
            fused_ccm_sink,
            primitive_demosaic_sink,
            &ccm_base,
        );

        // ToneBlock/contrast, ToneBlock/brightness, ToneBlock/inv_gamma and
        // white level / clip bounds are now written via canonical-first aliases
        // in the `if let Some(isp) = isp_params` block above — they cover both
        // the fused and primitive profiles and overwrite any session tensor the
        // profile actually declares.
        // ToneLutBlock runs after ToneBlock with identity parametric defaults;
        // only the neural 7-point curve needs a per-frame override. Slopes are
        // scalar derivations, so compute them here on the CPU before inference
        // and feed them as tensor inputs — the graph stays strictly per-pixel.
        if let Some(neural) = isp_params {
            let curve = &neural.tone.curve_lut;
            if curve.len() == 7 {
                let points: [f32; 7] = [
                    curve[0], curve[1], curve[2], curve[3], curve[4], curve[5], curve[6],
                ];
                binder.write_f32("ToneLutBlock/y0", points[0]);
                for (i, slope) in crate::blocks::tone_curve_slopes(&points).iter().enumerate() {
                    binder.write_f32(&format!("ToneLutBlock/s{}", i), *slope);
                }
            }
        }
        self.write_stage_defaults(&mut binder, tone, exposure_gain, input_scale, white_level);

        // GammaBlock / AutoContrastBlock / DisplayBlock — always write
        // defaults so pure-input tensors are never left uninitialized when
        // no isp_params are supplied; the isp_params branch below overrides.
        binder.write_f32("Gamma/inv_gamma", 1.0 / 2.2);
        binder.write_f32("Gamma/min", 0.0);
        binder.write_f32("Gamma/max", 1.0);
        binder.write_f32("Gamma/lift", 0.0);
        binder.write_f32("Gamma/norm", 1.0);
        binder.write_f32("AutoContrast/lift", 0.0);
        binder.write_f32("AutoContrast/half", 0.5);
        binder.write_f32("AutoContrast/contrast_w", 1.0);
        binder.write_f32("AutoContrast/zero", 0.0);
        binder.write_f32("AutoContrast/one", 1.0);
        binder.write_f32("DisplayBlock/scale", 1.0);
        binder.write_f32("DisplayBlock/gamma_exp", 1.0);
        // The packed `isp.display_*` shaders read gamma from the const buffer,
        // which VulkanFuse fills from this tensor and inverts
        // (`pow(v, 1/gamma)`). It is a declared graph input with no
        // initializer, so an unwritten value is whatever the session
        // allocated — zero on the device, where `pow(v, 1e6)` collapses every
        // pixel to opaque black.
        binder.write_f32("DisplayBlock/gamma", Self::DISPLAY_GAMMA);
        binder.write_f32("DisplayBlock/zero", 0.0);
        binder.write_f32("DisplayBlock/one", input_scale);
        self.write_pipeline_coefficients(
            &mut binder,
            pool,
            white_level,
            bayer,
            ccm,
            tone,
            bayer_pattern,
        );

        self.write_clip_bounds(&mut binder, input_scale);

        self.write_isp_overrides(&mut binder, isp_params, ccm, input_scale, white_level);

        self.write_warp(&mut binder, warp_grid, warp_shading);

        binder.flush(pool, self);
    }
}

impl MnnEngine {
    /// White-balance gains, demosaic weights and the last-resort CCM fold.
    fn write_bayer_gains(
        &self,
        binder: &mut TensorBinder,
        demo: &[f32; 12],
        wb_gains: &[f32; 4],
        wb_folded: bool,
        fused_ccm_sink: bool,
        primitive_demosaic_sink: bool,
        ccm_base: &[f32; 9],
    ) {
        // BAYERWBBLOCK/BAYER_GAINS [1,4,1,1] — white balance per-channel gains.
        // Written under both the canonical and legacy names; the flush below
        // drops names this session does not have. When the block is absent the
        // gains are folded into whichever demosaic/CCM tensor exists instead,
        // so 3A feedback still reaches the picture.
        for name in tensor_names::BAYER_WB_GAINS_ALIASES {
            binder.write_array(name, &wb_gains);
        }
        // DemosaicBlock/w + b [3,4,1,1]/[3] — production demosaic conv weights
        // (depend on the sensor Bayer pattern). When WB has no block of its own
        // and no fused demosaic+CCM exists, its per-plane scale belongs in these
        // columns: demo_wb[k,j] = demo[k,j] * wb[j]. This is exact even though
        // a colour's row can cover two same-colour CFA sites.
        let mut demo_wb = *demo;
        if wb_folded && !fused_ccm_sink {
            for k in 0..3 {
                for j in 0..4 {
                    demo_wb[k * 4 + j] *= wb_gains[j];
                }
            }
        }
        binder.write_array("DemosaicBlock/w", &demo_wb);
        binder.write_array("DemosaicBlock/b", &[0.0f32; 3]);
        // CCMBLOCK/CCM_MATRIX [3,3]. Last-resort fold: only when neither
        // demosaic sink exists. Each output colour's rows from the demosaic
        // table touch same-colour sites, so their weighted WB gain is the right
        // per-colour scale for the CCM column. Legacy instances are written too.
        let mut ccm_mat = ccm_base;
        if wb_folded && !fused_ccm_sink && !primitive_demosaic_sink {
            for i in 0..3 {
                for k in 0..3 {
                    let mut weighted = 0.0f32;
                    let mut total = 0.0f32;
                    for j in 0..4 {
                        let w = demo[k * 4 + j];
                        weighted += w * wb_gains[j];
                        total += w;
                    }
                    if total > 0.0 {
                        ccm_mat[i * 3 + k] *= weighted / total;
                    }
                }
            }
        }
        for name in tensor_names::ccm_matrix_aliases("ccm") {
            binder.write_array(&name, &ccm_mat);
        }
    }

    /// Tone aliases, white level and clip bounds, for every profile that has
    /// `IspParams`.
    fn write_tone_aliases(
        &self,
        binder: &mut TensorBinder,
        isp_params: Option<&crate::isp_params::IspParams>,
        white_level: f32,
        input_scale: f32,
    ) {
        // Tone inverse gamma exponent `[1]` — canonical + legacy spellings so
        // whichever block (`ToneBlock` or `GammaBlock`) the profile uses gets
        // the value. Names the session lacks are silently dropped by the flush.
        if let Some(isp) = isp_params {
            let inv_gamma = if isp.tone.gamma > 0.0 {
                1.0 / isp.tone.gamma
            } else {
                1.0
            };
            for name in crate::tensor_names::TONE_INV_GAMMA_ALIASES {
                binder.write_f32(name, inv_gamma);
            }
            for name in crate::tensor_names::TONE_CONTRAST_ALIASES {
                binder.write_f32(name, isp.tone.contrast);
            }
            for name in crate::tensor_names::TONE_BRIGHTNESS_ALIASES {
                binder.write_f32(name, isp.tone.brightness);
            }
            for name in crate::tensor_names::TONE_EXPOSURE_ALIASES {
                binder.write_f32(name, 1.0);
            }
            // White level — sensor full-well value for normalization.
            for name in crate::tensor_names::ISP_WHITE_LEVEL_ALIASES {
                binder.write_f32(name, white_level.max(1.0));
            }
            // Clip bounds — shared across BlcBlock/ToneBlock/AutoContrastBlock/
            // DisplayBlock.
            for name in crate::tensor_names::CLIP_ZERO_ALIASES {
                binder.write_f32(name, 0.0);
            }
            for name in crate::tensor_names::CLIP_ONE_ALIASES {
                binder.write_f32(name, if input_scale != 1.0 { input_scale } else { 1.0 });
            }
        }
    }

    /// Baseline values for the tone/sharpen/saturation stages before overrides.
    fn write_stage_defaults(
        &self,
        binder: &mut TensorBinder,
        tone: &ToneParams,
        exposure_gain: f32,
        input_scale: f32,
        white_level: f32,
    ) {
        // SaturationBlock/scale [3] — per-channel saturation, from the tone
        // controller. Its `tone_saturation` was previously ignored here, so the
        // stage always ran at 1.0 and the controller's tuning never reached the
        // picture.
        let sat = tone.saturation.clamp(0.0, 2.0);
        binder.write_array("saturation/scale", &[sat; 3]);
        // ToneBlock/exposure [1] — AE gain, applied before contrast/brightness.
        binder.write_f32("ToneBlock/exposure", exposure_gain.max(0.05));
        // Sharpen/strength [1] — sharpening strength
        binder.write_f32("Sharpen/strength", 1.0);
        // LdciBlock/strength [1] — local contrast strength
        binder.write_f32("LdciBlock/strength", 1.0);
        // FcsBlock/gain [3] — per-channel gain (default: identity)
        binder.write_array("FcsBlock/gain", &[1.0f32; 3]);
        // FcsBlock/bias [3] — per-channel bias (default: zero)
        binder.write_array("FcsBlock/bias", &[0.0f32; 3]);
        // NormalizeBlock/max_val [1] — the divisor that maps sensor counts to
        // [0,1].
        //
        // This used to be a fixed 65535. A 10-bit sensor reports a white level
        // of 1023, so a fully exposed pixel arrived at 1023/65535 = 0.0156 and
        // the display — whose Conv carries the [0,1]→[0,255] scale — handed
        // back 4/255. Every frame rendered essentially black while every stage
        // reported success, which is exactly what the log showed.
        //
        // `input_scale` is 1.0 when the pipeline defers the divide (no
        // NormalizeBlock then), so `white_level` is the sensor's own scale.
        let divisor = if input_scale > 1.0 {
            input_scale
        } else {
            white_level
        };
        binder.write_f32("NormalizeBlock/max_val", divisor.max(1.0));
    }

    /// Per-frame overrides for every block that reads an `IspParams` value.
    fn write_isp_overrides(
        &self,
        binder: &mut TensorBinder,
        isp_params: Option<&crate::isp_params::IspParams>,
        ccm: Option<&[f32; 9]>,
        input_scale: f32,
        white_level: f32,
    ) {
        // GammaBlock — inv_gamma, min, max, lift, norm; AutoContrastBlock;
        // DisplayBlock — clip bounds and white level. These all overlap the
        // canonical-first aliases written above for `isp_params`; writing them
        // here too keeps primitive-only profiles (which may skip ToneBlock)
        // covered for whichever block they actually declare.
        if let Some(isp) = isp_params {
            let inv_gamma = if isp.tone.gamma > 0.0 {
                1.0 / isp.tone.gamma
            } else {
                1.0
            };
            for name in crate::tensor_names::TONE_INV_GAMMA_ALIASES {
                binder.write_f32(name, inv_gamma);
            }
            binder.write_f32("Gamma/min", isp.tone.black_crush);
            binder.write_f32("Gamma/max", isp.tone.white_clip);
            binder.write_f32("Gamma/lift", isp.tone.black_crush);
            binder.write_f32("Gamma/norm", 1.0);
            // AutoContrastBlock — lift, half, contrast_w
            binder.write_f32("AutoContrast/lift", isp.tone.black_crush);
            binder.write_f32("AutoContrast/half", 0.5);
            for name in crate::tensor_names::TONE_CONTRAST_ALIASES {
                binder.write_f32(name, isp.tone.contrast);
            }
            // SaturationBlock/scale [3] — from saturation.factor
            binder.write_array("saturation/scale", &[isp.saturation.factor; 3]);
            // Sharpen/strength [1] — from sharpen.amount
            binder.write_f32("Sharpen/strength", isp.sharpen.amount);
            // LdciBlock/strength [1] — local contrast strength
            binder.write_f32("LdciBlock/strength", isp.sharpen.radius.max(0.1));
            // FcsBlock/gain [3] — per-channel gain from CCM diagonal
            let fcs_gain = if let Some(ccm) = ccm {
                [ccm[0], ccm[4], ccm[8]]
            } else {
                [1.0f32; 3]
            };
            binder.write_array("FcsBlock/gain", &fcs_gain);
            // FcsBlock/bias [3] — per-channel bias
            binder.write_array("FcsBlock/bias", &[isp.tone.brightness; 3]);
            // NormalizeBlock/max_val [1] — the sensor's white level, same
            // value as the default path above. Deriving it from `blc.r` was
            // wrong: black level and white level are unrelated quantities.
            let divisor = if input_scale > 1.0 {
                input_scale
            } else {
                white_level
            };
            for name in crate::tensor_names::ISP_WHITE_LEVEL_ALIASES {
                binder.write_f32(name, divisor.max(1.0));
            }
        }
    }

    /// Clip bounds shared across the fused and primitive profiles.
    fn write_clip_bounds(&self, binder: &mut TensorBinder, input_scale: f32) {
        // Clip bounds shared across BlcBlock/ToneBlock/AutoContrastBlock/
        // DisplayBlock (and BayerWbBlock/CcmBlock_ccm/SaturationBlock/BlcBlock_dpc
        // in non-fused profiles). Canonical-first aliases cover the registered
        // namespaces; the loop below adds the namespaces the aliases don't.
        if input_scale != 1.0 {
            let one = input_scale;
            for name in crate::tensor_names::CLIP_ONE_ALIASES {
                binder.write_f32(name, one);
            }
            for ns in [
                "BayerWbBlock",
                "CcmBlock_ccm",
                "SaturationBlock",
                "BlcBlock_dpc",
            ] {
                binder.write_f32(&format!("{ns}/one"), one);
            }
        } else {
            for name in crate::tensor_names::CLIP_ONE_ALIASES {
                binder.write_f32(name, 1.0);
            }
            for ns in [
                "BayerWbBlock",
                "CcmBlock_ccm",
                "SaturationBlock",
                "BlcBlock_dpc",
            ] {
                binder.write_f32(&format!("{ns}/one"), 1.0);
            }
        }
        for name in crate::tensor_names::CLIP_ZERO_ALIASES {
            binder.write_f32(name, 0.0);
        }
        for ns in [
            "BayerWbBlock",
            "CcmBlock_ccm",
            "SaturationBlock",
            "BlcBlock_dpc",
        ] {
            binder.write_f32(&format!("{ns}/zero"), 0.0);
        }
    }

    /// Coefficients of the whole-pipeline `isp.pipeline` op, when the session has it.
    fn write_pipeline_coefficients(
        &self,
        binder: &mut TensorBinder,
        pool: &[(String, crate::mnn_sys::MnnTensorSafe)],
        white_level: f32,
        bayer: Option<&[f32; 4]>,
        ccm: Option<&[f32; 9]>,
        tone: &ToneParams,
        bayer_pattern: i32,
    ) {
        // ── The whole-pipeline op's own coefficients ──
        //
        // `isp.pipeline` has no ONNX attributes to carry these: VulkanFuse is
        // positional and reads none of the attribute keys it knows as
        // coefficients, so each value has to be a tensor the engine writes before
        // every frame. The names are the ones `PipelineAllBlock` declares.
        //
        // Gated on the session actually having the tensors, so a per-stage chain
        // pays nothing for this.
        if find(pool, "isp_pipeline/stages").is_some() {
            // `hw` is deliberately not written: it is the source and target rect,
            // which only the block knows at build time. Its
            // `extra_input_defaults` already carry the right numbers, and
            // overwriting them from here — where there is no geometry — would
            // replace them with zeroes and make the shader return immediately.
            //
            // White level: the shader divides by it, and it is also the scale a
            // black level or a bad-pixel threshold means something against.
            binder.write_f32("isp_pipeline/white", white_level.max(1.0));
            // Bayer gains per plane, in the plane order the phase table uses.
            if let Some(g) = bayer {
                binder.write_array("isp_pipeline/wb", g);
            }
            if let Some(m) = ccm {
                binder.write_array("isp_pipeline/ccm", m);
            }
            // The shader calls binding 9 `TONE_CURVE/GAMMA_RECIP` and uses it
            // directly as the pow exponent (`pow(v, gamma_recip)`). Despite the
            // tensor being named `/gamma`, it must carry 1/γ — the same
            // reciprocal `Gamma/inv_gamma` carries. Passing γ here inverts the
            // display curve and darkens every frame.
            binder.write_f32("isp_pipeline/gamma", 1.0 / tone.gamma.max(1e-4));
            binder.write_f32("isp_pipeline/lift", tone.shadow_lift.clamp(0.0, 1.0));
            binder.write_f32("isp_pipeline/pattern", bayer_pattern.clamp(0, 3) as f32);
            binder.write_array("isp_pipeline/sat", &[tone.saturation.clamp(0.0, 2.0)]);
            // A bad pixel is one further from its 3x3 median than this, in raw
            // counts — scaled off the white level so a 10-bit and a 12-bit sensor
            // get the same *relative* threshold.
            binder.write_f32("isp_pipeline/dpc", white_level.max(1.0) * 0.02);
        }
    }

    /// Fused CCM weights and bias, or a one-time warning when the sink is absent.
    fn write_fused_ccm(
        &self,
        binder: &mut TensorBinder,
        demo: &[f32; 12],
        ccm_base: &[f32; 9],
        wb_gains: &[f32; 4],
        wb_folded: bool,
        fused_ccm_sink: bool,
        tone_stage_present: bool,
        tone: &ToneParams,
        white_level: f32,
        input_scale: f32,
    ) {
        // Fused CCM weights: w[i,j] = Σₖ ccm[i,k] · demo[k,j] · wb[j].
        // The WB fold belongs here only when this fused tensor is the real sink;
        // when the primitive demosaic survives, folding it below into
        // DemosaicBlock/w keeps the same exact per-plane scale.
        if fused_ccm_sink {
            let mut fused = [0.0f32; 12];
            for i in 0..3 {
                for j in 0..4 {
                    let mut s = 0.0;
                    for k in 0..3 {
                        s += ccm_base[i * 3 + k] * demo[k * 4 + j];
                    }
                    if wb_folded {
                        s *= wb_gains[j];
                    }
                    fused[i * 4 + j] = if tone_stage_present {
                        s
                    } else {
                        s * tone.contrast
                    };
                }
            }
            for name in tensor_names::DEMOSAIC_CCM_W_ALIASES {
                binder.write_array(name, &fused);
            }
            // DEMOSAICCCMBLOCK/B [3] — CCM bias, plus tone brightness when the
            // tone stage is not there to add it itself.
            let demosaic_bias = if tone_stage_present {
                [0.0f32; 3]
            } else {
                [tone.brightness; 3]
            };
            for name in tensor_names::DEMOSAIC_CCM_B_ALIASES {
                binder.write_array(name, &demosaic_bias);
            }
            CCM_PROBE.report(|| {
                info!(
                    "fused CCM probe: w0=[{:.4},{:.4},{:.4},{:.4}] ccm0=[{:.4},{:.4},{:.4}] \
                 wb=[{:.3},{:.3},{:.3},{:.3}] bias=[{:.3},{:.3},{:.3}] tone_stage={} \
                 contrast={:.3} brightness={:.3} gamma={:.3} disp_gamma={:.3} white={:.1} \
                 input_scale={:.1}",
                    fused[0],
                    fused[1],
                    fused[2],
                    fused[3],
                    ccm_base[0],
                    ccm_base[1],
                    ccm_base[2],
                    wb_gains[0],
                    wb_gains[1],
                    wb_gains[2],
                    wb_gains[3],
                    demosaic_bias[0],
                    demosaic_bias[1],
                    demosaic_bias[2],
                    tone_stage_present,
                    tone.contrast,
                    tone.brightness,
                    tone.gamma,
                    Self::DISPLAY_GAMMA,
                    white_level,
                    input_scale
                );
            });
        } else {
            CCM_PROBE.report(|| {
                warn!(
                    "fused CCM sink missing: the session exposes no DEMOSAICCCMBLOCK/W, so \
             CCM/WB overrides cannot reach the graph (tone_stage={tone_stage_present})"
                );
            });
        }
    }

    /// Coefficient buffers for the fused `isp.*` ops.
    fn write_coefficient_buffers(
        &self,
        binder: &mut TensorBinder,
        bayer_pattern: i32,
        input_scale: f32,
        white_level: f32,
        blc_values: Option<&[f32; 4]>,
    ) {
        // ── Coefficient buffers for the fused isp.* ops ──
        //
        // The Extra ops are positional: coefficients arrive as descriptor
        // buffers at bindings 5+, never as node attributes. VulkanFuse reads 12
        // attribute keys and none of them is a coefficient, so a block that
        // emits `kernel_shape`/`blc_offsets`/`rotate_mode` is talking to nobody.
        // These three writes are what actually reach the shaders.
        //
        // EeBlock: depthwise unsharp kernel [3,1,3,3] + bias [3]. Values match
        // `EeBlock::extra_input_defaults` (centre 3.0, orthogonal -0.5, sum 1.0)
        // so the fused path and the primitive Conv agree exactly.
        let ee_kernel: [f32; 27] = [
            0.0, -0.5, 0.0, //
            -0.5, 3.0, -0.5, //
            0.0, -0.5, 0.0,
        ]
        .iter()
        .cycle()
        .take(27)
        .copied()
        .collect::<Vec<f32>>()
        .try_into()
        .unwrap_or([0.0; 27]);
        binder.write_array("EeBlock/kernel_ee", &ee_kernel);
        binder.write_array("EeBlock/bias_ee", &[0.0f32; 3]);

        // The fused RAW heads — `isp.unpack_blc_normal_cfa` (packed INT32),
        // `isp.unpack16_blc_normal_cfa` (INT16), `isp.unpack32_blc_normal_cfa`
        // (packed INT32, W/2 words per row) — all read the same three
        // coefficient tensors, each under its own block namespace.
        //
        // The head subtracts black level by *colour* but emits planes in
        // physical quad order, so it needs the phase to know which plane is
        // which. Both are written from `ProcessParams`, not from the block's
        // construction-time defaults, so a profile cannot carry a stale phase or
        // white level into a different sensor.
        //
        // Writing only the packed-form name was a real defect: a profile that
        // fused its head to one of the other two kept the block default of
        // 65535, so a 10-bit sensor's 1023-count frame came out at 0.016 — a
        // nearly black picture at the end of an otherwise correct chain.
        //
        // When the head is NOT fused (primitive/non-fused profile), a standalone
        // `BlcBlock` (or `BlcBlock_dpc` for bad-pixel) owns the `blc_vals`
        // tensor instead. Those namespaces are included here too so black level
        // reaches whichever head the profile actually uses. Names the session
        // lacks are silently dropped by the flush below.
        let blc_namespaces = [
            "isp_unpack_blc",
            "isp_unpack16_blc",
            "isp_unpack32_blc",
            "BlcBlock",
            "BlcBlock_dpc",
        ];
        for ns in blc_namespaces {
            // `int bayer_pattern[]` in every one of these shaders — four bytes of
            // int, not four bytes of float bits. Uploading `2.0f` put 0x40000000
            // in the buffer, which matches none of the four phases and fell
            // through to the BGGR `else`, rotating every plane.
            binder.write_raw(&format!("{ns}/bayer_pattern"), &bayer_pattern.to_le_bytes());
            binder.write_f32(
                &format!("{ns}/max_val"),
                if input_scale > 1.0 {
                    input_scale
                } else {
                    white_level
                }
                .max(1.0),
            );
        }

        // Black level per Bayer channel `[R, Gr, Gb, B]` — canonical-first
        // aliases mirror `BAYER_WB_GAINS_ALIASES` / `DEMOSAIC_CCM_W_ALIASES`
        // so the value reaches whatever namespace the profile's head declares.
        if let Some(blc) = blc_values {
            for name in crate::tensor_names::BLC_VALS_ALIASES {
                binder.write_array(name, blc);
            }
        }
    }

    /// Queue raw tensor bytes from each block's `extra_input_defaults()`.
    ///
    /// These are queued FIRST so the per-frame writes take precedence.
    ///
    /// `input_scale` is 1.0 unless the pipeline deferred the divide: then the
    /// frame is still in raw counts, so the display Conv — whose weights carry
    /// the [0,1] to [0,255] scaling — must be divided by the same factor or
    /// every pixel saturates on the first clamp.
    fn write_block_defaults(&self, binder: &mut TensorBinder, input_scale: f32) {
        let defaults = self.default_inputs.lock().unwrap();
        for (name, data) in defaults.iter() {
            if input_scale != 1.0 && name == "DisplayBlock/conv_w" {
                let scaled: Vec<u8> = data
                    .as_chunks::<4>()
                    .0
                    .iter()
                    .flat_map(|b| {
                        (f32::from_le_bytes(*b) / input_scale)
                            .to_le_bytes()
                            .to_vec()
                    })
                    .collect();
                binder.write_raw(name, &scaled);
                continue;
            }
            binder.write_raw(name, data);
        }
    }

    /// Warp grid + shading LUT (runtime extra_inputs).
    ///
    /// These are declared as graph inputs (not initializers) to prevent MNN
    /// from DCE-ing the ISP graph. The engine writes the actual per-frame data
    /// here.
    fn write_warp(&self, binder: &mut TensorBinder, grid: Option<&[f32]>, shading: Option<&[f32]>) {
        if let Some(grid) = grid {
            binder.write_array("WarpGrid/grid", grid);
        }
        if let Some(lut) = shading {
            binder.write_array("WarpGrid/shading_lut", lut);
        }
    }
}

impl TensorBinder<'_> {
    /// Upload every queued tensor once and report the names the session lacks.
    fn flush(self, pool: &[(String, crate::mnn_sys::MnnTensorSafe)], engine: &MnnEngine) {
        // One upload per tensor, using the value that won. A fused/converted
        // graph legitimately lacks many primitive-sink names: warn once per
        // build (with the reason) instead of paying a file write per frame.
        // Dedup is opt-in: a reused session cannot be assumed to retain its
        // previous tensor bytes, so the default is one write per queued value.
        let mut missing = Vec::new();
        let dedup = cache_enabled();
        let trace = trace_enabled();
        let mut trace_lines = Vec::new();
        for (name, value) in self.pending {
            let Some(t) = find(pool, &name) else {
                missing.push(name.clone());
                match value {
                    PendingWrite::Array(vals) => self.cache.put_f32(name, vals),
                    PendingWrite::Raw(data) => self.cache.put_raw(name, data),
                    PendingWrite::Scalar(_) => {}
                }
                continue;
            };
            match value {
                PendingWrite::Scalar(val) => {
                    let needed = !dedup || self.cache.needs_scalar(&name, val);
                    if trace && trace_name(&name) {
                        let action = if needed { "upload" } else { "hit" };
                        trace_lines.push(format!("{name}({action})= {val:.4}"));
                    }
                    if needed && t.upload_f32_shaped(&[1], &[val]) && dedup {
                        self.cache.record_scalar(&name, val);
                    }
                }
                PendingWrite::Array(vals) => {
                    let needed = !dedup || self.cache.needs_f32(&name, &vals);
                    if trace && trace_name(&name) {
                        let action = if needed { "upload" } else { "hit" };
                        let shown = vals
                            .iter()
                            .take(6)
                            .map(|v| format!("{v:.4}"))
                            .collect::<Vec<_>>()
                            .join(",");
                        trace_lines.push(format!("{name}({action})= [{shown}]"));
                    }
                    if !needed {
                        self.cache.put_f32(name, vals);
                        continue;
                    }
                    // A failed upload leaves the tensor at whatever it was
                    // allocated with — usually zeros. Say so instead of
                    // swallowing the bool into a silently black frame.
                    if t.upload_f32(&vals) {
                        if dedup {
                            self.cache.record_f32(&name, &vals);
                        }
                    } else {
                        warn!(
                            "{name}: upload of {} f32 rejected (tensor wants a different size)",
                            vals.len()
                        );
                    }
                    self.cache.put_f32(name, vals);
                }
                PendingWrite::Raw(data) => {
                    let needed = !dedup || self.cache.needs_bytes(&name, &data);
                    if trace && trace_name(&name) {
                        let action = if needed { "upload" } else { "hit" };
                        let shown = data
                            .iter()
                            .take(8)
                            .map(|b| format!("{b:02x}"))
                            .collect::<Vec<_>>()
                            .join("");
                        trace_lines.push(format!("{name}({action})= {}B:{shown}", data.len()));
                    }
                    if !needed {
                        self.cache.put_raw(name, data);
                        continue;
                    }
                    if t.upload_bytes(&data, 2, 32) {
                        if dedup {
                            self.cache.record_bytes(&name, &data);
                        }
                    } else {
                        warn!("default for {name} ({} B) failed to upload", data.len());
                    }
                    self.cache.put_raw(name, data);
                }
            }
        }
        if trace && !trace_lines.is_empty() {
            debug!("tensor cache frame [{}]", trace_lines.join(" "));
        }
        if !missing.is_empty() {
            let mut reported = engine.missing_inputs_reported.lock().unwrap();
            for name in missing {
                if reported.insert(name.clone()) {
                    debug!(
                        "extra input '{name}' is not a session input; skipped \
                     (fused into another tensor or its block is absent)"
                    );
                }
            }
        }
    }
}
