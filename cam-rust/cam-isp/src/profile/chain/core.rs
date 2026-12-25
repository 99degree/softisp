//! Core Bayer and RGB stages: black level, LSC, demosaic/CCM, the
//! working-size downscale, and the tail geometry they produce. Split out
//! of `profile/chain.rs`.

use super::*;

impl PipelineProfile {
    /// Push the core stages and return the tail geometry.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn push_core_stages(
        &self,
        blocks: &mut Vec<Box<dyn IspBlock>>,
        full_w: i64,
        concrete_h: i64,
        bayer_pattern: i32,
        target_width: u32,
        sensor_height: u32,
    ) -> (u32, u32) {
        // The fused head subtracts the black level itself, on the packed
        // samples before the quad split — which is where it belongs. Emitting
        // the BLC blocks as well would subtract it twice. The packed32
        // gpu_split head (`NormalizeBlcUnpack32Cfa` with `.with_gpu_split()`)
        // also applies BLC via its trailing `Sub(cfa, blc_vals)`, so it is
        // treated the same way.
        let head_did_blc = self
            .fuse_stages
            .allows(self.opset_mode, self.fuse_stages.unpack_blc_normal_cfa)
            || self.head_applies_blc();
        if head_did_blc {
            info!("  blc: fused into the head (isp.unpack_blc_normal_cfa)");
        } else {
            if self.use_bad_pixel {
                blocks.push(Box::new(BlcBlock::with_instance("dpc")));
            }
            blocks.push(Box::new(BlcBlock::new()));
        }

        // Tap point: the stats blocks read `aux_hook_src/out`, so this identity
        // must survive elision or the stats branches lose their source.
        blocks.push(Box::new(
            crate::blocks::IdentityBlock::new("aux_hook_src").with_tap("aux_hook_src/out"),
        ));

        let pipeline_factor = if self.pipeline_downscale_target > 0 {
            let tw = target_width as f32;
            let target = self.pipeline_downscale_target as f32;
            if tw > target {
                Some(target / tw)
            } else {
                None
            }
        } else {
            None
        };
        if let Some(factor) = pipeline_factor {
            info!(
                "Pipeline downscale: width={} → {} (factor={:.3})",
                target_width,
                (target_width as f32 * factor) as u32,
                factor
            );
            let down_w = (target_width as f64 * factor as f64).round() as i64;
            let down_h = (target_width as f64 * factor as f64 / 1.5).round() as i64;
            blocks.push(Box::new(
                AdaptiveDownscaleBlock::new(down_w.max(1), down_h.max(1), 0, "edge", "pad")
                    .with_margin(self.eis_margin),
            ));
            blocks.push(Box::new(crate::blocks::IdentityBlock::new("aux_hook_ds")));
        }

        if self.use_lsc {
            // Lens shading is a radial gain on the raw quad, applied here —
            // before demosaic, so the four Bayer sites each get corrected at
            // their own position rather than after they have been mixed.
            //
            // The gain map is a runtime graph input (the engine fills it at the
            // frame's geometry), which is why this is the vignetting block with
            // a 4-plane map and not a CCM: the previous 4x4 identity Conv here
            // was a placeholder that did nothing.
            info!("  lsc: VignettingBlock (4-plane, post-CFA)");
            blocks.push(Box::new(
                // The post-CFA quad is the demosaiced geometry: half the
                // sensor in each axis.
                crate::blocks::VignettingBlock::new(
                    (target_width / 2).max(1),
                    (sensor_height / 2).max(1),
                    self.lsc_strength,
                )
                .with_instance("lsc")
                .with_channels(4),
            ));
        } else {
            info!("  lsc: IDENTITY");
            blocks.push(Box::new(crate::blocks::IdentityBlock::new("lsc")));
        }

        // The fused demosaic+CCM op already multiplies the CFA quad by a 3x4
        // matrix, so per-plane WB is a scale on that matrix's columns. Whenever
        // that op is present, do not emit a separate BayerWbBlock: the engine
        // folds the controller gains into `DEMOSAICCCMBLOCK/W` instead.
        // `wb_into_demosaic` is kept for compatibility but is not what decides
        // block presence — a fused chain without the allow bit must still be
        // able to apply WB.
        let demosaic_ccm_enabled = self
            .fuse_stages
            .allows(self.opset_mode, self.fuse_stages.demosaic_ccm);
        if demosaic_ccm_enabled {
            info!("  white balance: folded into isp.demosaic_ccm weights");
        } else {
            blocks.push(Box::new(BayerWbBlock::new()));
        }

        // Demosaic and CCM are one fused op or two primitive ones — never a mix.
        // `isp.demosaic_ccm` applies `CCM x demosaic` weights, so leaving a
        // separate CcmBlock behind would apply the colour matrix twice.
        if demosaic_ccm_enabled {
            info!("  demosaic+ccm: DemosaicCcmBlock (fused isp.demosaic_ccm)");
            // UnpackCfaBlock halves both edges, so its output is H/2 × W/2.
            // DemosaicCcmBlock does 4→3 channels at the SAME spatial resolution.
            let cfa_h = (concrete_h / 2).max(1);
            let cfa_w = (full_w / 2).max(1);
            blocks.push(Box::new(
                DemosaicCcmBlock::new(bayer_pattern)
                    .with_concrete_dims(cfa_h, cfa_w)
                    .with_opset_mode(BlockOpsetMode::MnnIspMin),
            ));
        } else {
            // UnpackCfaBlock (or CfaBlockPacked/CfaBlock) halves both edges.
            // DemosaicBlock does 4→3 channels at the SAME spatial resolution.
            let cfa_h = (concrete_h / 2).max(1);
            let cfa_w = (full_w / 2).max(1);
            blocks.push(Box::new(
                DemosaicBlock::new(bayer_pattern).with_concrete_dims(cfa_h, cfa_w),
            ));
            // Unique instance names: multiple CcmBlocks share the default
            // "CcmBlock/applied|frame" tensors, which alias in the ONNX→MNN
            // converter and silently drop the demosaic chain.
            //
            // CCM can emit a fused `isp.ccm` instead of Conv(1x1) + Clip, but
            // only while its bias is zero — `isp_ccm.comp` has coefficients for
            // the matrix and none for an offset.
            let ccm_mode = if self
                .fuse_stages
                .allows(self.opset_mode, self.fuse_stages.ccm)
            {
                BlockOpsetMode::MnnIspMin
            } else {
                BlockOpsetMode::Primitive
            };
            blocks.push(Box::new(
                CcmBlock::with_instance("ccm").with_opset_mode(ccm_mode),
            ));
        }

        // Post-CCM downscale: everything from here on is RGB at 3+ channels,
        // so this is the last point where shrinking the frame is cheap. Bayer
        // stages above run on mosaics; tone/EE/bilateral/sharpen/display below
        // all pay per RGB pixel, and the display tensor is the largest
        // allocation in the graph.
        //
        // `tail_*` is the geometry every block below this point sees, so the
        // ones that declare concrete dims (vignetting gain map, display
        // output) have to be told the reduced size rather than the sensor's.
        // Demosaic halves both edges: a 2592x1940 Bayer frame becomes
        // 1296x970 RGB (the CFA conv is a 2x2 stride-2 extract). Everything
        // below this point therefore lives in *RGB* coordinates, half the
        // sensor's, and `post_ccm_downscale` is expressed in those too.
        let rgb_w = (target_width / 2).max(1);
        let rgb_h = ((concrete_h as u32) / 2).max(1);
        // LITE declares its RGB working size with an explicit downscale stage
        // instead of leaving it implicit in the packed-CFA stride (ROADMAP:
        // "LITE explicit downscale block"). The reduction is the same one the
        // CFA/demosaic pair already performs; the block makes the geometry a
        // property of the chain rather than an artifact of two blocks' strides.
        let declare_working_size =
            self.declares_rgb_working_size() && self.post_ccm_downscale == (0, 0);
        let (ds_w, ds_h) = if declare_working_size {
            (rgb_w, rgb_h)
        } else {
            self.post_ccm_downscale
        };
        let (tail_w, tail_h) = if ds_w > 0 && ds_h > 0 && (ds_w != rgb_w || declare_working_size) {
            info!("  post-CCM downscale: {rgb_w}x{rgb_h} -> {ds_w}x{ds_h}");

            // AdaptiveDownscaleBlock is the RGB downscale *stage* for every
            // *real* post-CCM downscale — it is not the tail. The tail is the
            // run of cosmetic stages that ends at the `DisplayBlock` (the last
            // block of the main chain, whose output is the presented artifact);
            // this downscale shrinks the frame *before* that run, setting the
            // extent the tail runs at. The fused form emits the same single
            // `isp.downscale` dispatch (bilinear + aspect-fit + letterbox — the
            // shader understands neither `crop` nor an EIS margin, so those keep
            // the primitive form via `fused()`); the primitive form adds `crop`,
            // an EIS margin and codec alignment, and its `out_dims` reproduces
            // MNN's `floor(scale * input)` Resize arithmetic, so a non-integer
            // source->target ratio is MNN-safe.
            let fused = self
                .fuse_stages
                .allows(self.opset_mode, self.fuse_stages.tail_downscale);
            if declare_working_size {
                // LITE's identity working-size declaration: the scale is 1.0
                // and the point is the *declared* `Resize` plus its `sizes`
                // graph input — the committed LITE model's input list consumes
                // it (`rgb_downscale_block_sizes`). `AdaptiveDownscaleBlock`'s
                // scales-initializer form declares no such input, so this
                // identity stage keeps the `RgbDownscaleBlock` primitive form;
                // every real downscale (the `else` branch) runs the universal
                // block.
                let mut ds = RgbDownscaleBlock::new(ds_w as i64, ds_h as i64)
                    .with_concrete_dims(rgb_h as i64, rgb_w as i64);
                if !fused {
                    ds = ds.with_opset_mode(BlockOpsetMode::Primitive);
                }
                blocks.push(Box::new(ds));
                (ds_w, ds_h)
            } else {
                let mut ds =
                    AdaptiveDownscaleBlock::new(ds_w as i64, ds_h as i64, 0, "edge", "fit")
                        .with_concrete_dims(rgb_h as i64, rgb_w as i64);
                if fused {
                    ds = ds.with_opset_mode(BlockOpsetMode::MnnIspMin);
                }
                // The fused shader always writes exactly the target size (it
                // pads the margins with black); the primitive form ends at the
                // fitted content size, which for an inexact ratio is a pixel or
                // two away from the nominal target because MNN floors
                // `scale * input`. Use the block's own idea of its output size
                // so every downstream shape check agrees with the tensor.
                let (tail_h_i, tail_w_i) = if fused {
                    (ds.target_h, ds.target_w)
                } else {
                    ds.out_dims()
                };
                blocks.push(Box::new(ds));
                (tail_w_i as u32, tail_h_i as u32)
            }
        } else {
            (rgb_w, rgb_h)
        };
        (tail_w, tail_h)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A3a: a caller-supplied `post_ccm_downscale` must reach the tail
    /// geometry every block below CCM is built at — this is the extent the
    /// Burn display tail runs at once `detect_kind` accepts the block. The
    /// demosaic RGB size stays the no-downscale default.
    #[test]
    fn post_ccm_downscale_sets_the_tail_geometry() {
        // 2592x1940 sensor -> 1296x970 demosaic RGB; the display-fitted tail
        // is 648x485 (the FUSED form: AdaptiveDownscaleBlock at the fused
        // opset — one `isp.downscale` dispatch, exact target size).
        let mut profile = PipelineProfile::FUSED;
        profile.post_ccm_downscale = (648, 485);
        let mut blocks = Vec::new();
        let (tail_w, tail_h) = profile.push_core_stages(&mut blocks, 2592, 1940, 0, 2592, 1940);
        assert_eq!((tail_w, tail_h), (648, 485));
        assert!(
            blocks
                .iter()
                .any(|block| block.id() == "adaptive_downscale"),
            "the FUSED tail downscale must be the AdaptiveDownscaleBlock"
        );

        // Without the downscale the tail stays at the demosaic RGB size and
        // no downscale block is emitted.
        let mut plain = PipelineProfile::FUSED;
        let mut blocks = Vec::new();
        let (tail_w, tail_h) = plain.push_core_stages(&mut blocks, 2592, 1940, 0, 2592, 1940);
        assert_eq!((tail_w, tail_h), (1296, 970));
        assert!(!blocks.iter().any(|block| block.id() == "rgb_downscale"));
    }

    /// LITE's identity working-size declaration stays the `RgbDownscaleBlock`:
    /// its declared `Resize` + `sizes` graph input is the committed LITE
    /// model's contract (`rgb_downscale_block_sizes`), which the
    /// AdaptiveDownscaleBlock's scales-initializer form does not declare.
    #[test]
    fn lite_identity_working_size_is_the_rgb_downscale_block() {
        let profile = PipelineProfile::LITE;
        assert_eq!(profile.post_ccm_downscale, (0, 0));
        let mut blocks = Vec::new();
        // 64x48 sensor -> 32x24 demosaic RGB; the identity declaration is the
        // same size (scale 1.0), and the block still declares it.
        let (tail_w, tail_h) = profile.push_core_stages(&mut blocks, 64, 48, 0, 64, 48);
        assert_eq!((tail_w, tail_h), (32, 24));
        assert!(
            blocks.iter().any(|block| block.id() == "rgb_downscale"),
            "LITE's identity working size must be the RgbDownscaleBlock"
        );
    }

    /// The primitive-opset profiles (LITE here) take the AdaptiveDownscaleBlock
    /// form for the tail downscale; the tail geometry is the same contract.
    #[test]
    fn post_ccm_downscale_covers_the_primitive_profiles() {
        let mut profile = PipelineProfile::LITE;
        profile.post_ccm_downscale = (16, 12);
        let mut blocks = Vec::new();
        let (tail_w, tail_h) = profile.push_core_stages(&mut blocks, 64, 48, 0, 64, 48);
        assert_eq!((tail_w, tail_h), (16, 12));
        assert!(
            blocks
                .iter()
                .any(|block| block.id() == "adaptive_downscale"),
            "a primitive-opset tail downscale must be the AdaptiveDownscaleBlock"
        );
    }
}
