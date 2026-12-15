//! Tensor binding and per-family parameter uploads. Split out of
//! `mnnengine/mod.rs`; the family writers live in the submodules.

use super::*;

mod bayer;
mod binder;
mod ccm;
mod clip;
mod defaults;
mod pipeline;
mod tone;

use binder::{find, trace_name, PendingWrite, TensorBinder};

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
