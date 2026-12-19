//! Input head selection: the first blocks of the chain, from the sensor
//! plane to the CFA quad. Split out of `profile/chain.rs`.

use super::*;

impl PipelineProfile {
    /// Push the input head, or return the finished chain when the head is
    /// the whole pipeline.
    #[allow(clippy::too_many_arguments)]
    pub(super) fn push_input_head(
        &self,
        blocks: &mut Vec<Box<dyn IspBlock>>,
        full_w: i64,
        concrete_h: i64,
        bayer_pattern: i32,
        target_width: u32,
        sensor_height: u32,
    ) -> Option<Vec<Box<dyn IspBlock>>> {
        match self.input_type {
            "yuv" => {
                // YUV input path: YUV input block -> YuvToRgbBlock
                info!("  Using YUV input pipeline");
                blocks.push(Box::new(
                    Yuv420InputBlock::new()
                        .with_concrete_width(full_w)
                        .with_concrete_height(concrete_h),
                ));
                blocks.push(Box::new(YuvToRgbBlock::new()));
            }
            "raw" => {
                // ── WHOLE PIPELINE ──────────────────────────────────────
                //
                // One `isp.pipeline` dispatch from the sensor plane to the
                // display tensor. Checked first because it subsumes every
                // per-stage decision below: there is no unpack, no normalize, no
                // demosaic node — the op's stage mask is the chain.
                //
                // It takes a full-resolution float raw plane, so the head is
                // `RawInput16Block` (declared INT16, upcast to f32 by the
                // converter) even though the per-stage chain uses the packed
                // INT32 head. That is not an inconsistency: the fused op reads
                // one sample per pixel, so there is no packed pair to split.
                // The whole-chain shader returns a display tensor directly; a
                // non-zero rotate_mode needs a standalone RotateBlock on the
                // RGB frame before that conversion, so fall through to the
                // per-stage chain in that case.
                if self.rotate_mode == 0
                    && self
                        .fuse_stages
                        .allows(self.opset_mode, self.fuse_stages.whole_pipeline)
                {
                    let stages = crate::blocks::PipelineStages::PREVIEW
                        // The 3A needs BLC/WB/CCM applied to the *same* values it
                        // measures; with no stats readback in this chain there is
                        // nothing to close the loop on, so leave them running but
                        // fed from the controller snapshot the engine writes.
                        .0;
                    // `LIFT` is the S-curve; with shadow_lift 0 it is a no-op, so
                    // leave it on — the bit is what makes `ToneParams` reachable
                    // if a caller ever sets it.
                    info!(
                        "  head: isp.pipeline (whole RAW->display chain, stage mask 0x{stages:x})"
                    );
                    blocks.push(Box::new(
                        RawInput16Block::new()
                            .with_concrete_width(full_w)
                            .with_concrete_height(concrete_h),
                    ));
                    blocks.push(Box::new(
                        PipelineAllBlock::new(
                            full_w,
                            concrete_h,
                            target_width as i64 / 2,
                            (sensor_height / 2) as i64,
                        )
                        .with_bayer_pattern(bayer_pattern)
                        .with_stages(crate::blocks::PipelineStages(
                            stages | crate::blocks::PipelineStages::LEVELS,
                        )),
                    ));
                    // Done: the op *is* the chain. Everything below builds the
                    // per-stage version of the same picture, and appending it
                    // after the fused op applies the whole ISP twice — which
                    // renders (a second demosaic of an RGB frame) but is not what
                    // this profile means.
                    return Some(crate::pipeline::GraphComposer::elide_noops(std::mem::take(
                        blocks,
                    )));
                } else if self
                    .fuse_stages
                    .allows(self.opset_mode, self.fuse_stages.unpack32_blc_normal_cfa)
                {
                    // One `isp.unpack32_blc_normal_cfa` dispatch replaces the four
                    // blocks RawInput16 → UnpackCfa → Normalize → Blc, converting
                    // the packed INT32 RAW word pair into float, dividing by
                    // sensor_max, subtracting BLC, and extracting the CFA quad —
                    // all in one GPU pass. The host passes the sensor buffer
                    // verbatim (W*H u16 samples are W/2 int32 words per row); no
                    // host-side split and no widening.
                    info!(
                        "  head: isp.unpack32_blc_normal_cfa \
                         (fused unpack+normalize+blc+cfa from packed INT32 RAW, owns the graph input)"
                    );
                    blocks.push(Box::new(
                        NormalizeBlcUnpack32Cfa::new()
                            .with_concrete_dims(concrete_h, full_w)
                            .with_sensor_max(65535.0)
                            .with_bayer_pattern(bayer_pattern)
                            .with_opset_mode(BlockOpsetMode::MnnIspMin),
                    ));
                } else if self
                    .fuse_stages
                    .allows(self.opset_mode, self.fuse_stages.unpack16_blc_normal_cfa)
                {
                    // One `isp.unpack16_blc_normal_cfa` dispatch replaces the four
                    // blocks RawInput16 → UnpackCfa → Normalize → Blc, converting
                    // INT16→FLOAT32, dividing by sensor_max, subtracting BLC, and
                    // extracting the CFA quad — all in one GPU pass. The host passes
                    // the INT16 sensor buffer verbatim; no host-side even/odd split.
                    info!(
                        "  head: isp.unpack16_blc_normal_cfa \
                         (fused unpack+normalize+blc+cfa from INT16, owns the graph input)"
                    );
                    blocks.push(Box::new(
                        NormalizeBlcUnpack16Cfa::new()
                            .with_concrete_dims(concrete_h, full_w)
                            .with_sensor_max(65535.0)
                            .with_bayer_pattern(bayer_pattern)
                            .with_opset_mode(BlockOpsetMode::MnnIspMin),
                    ));
                } else if self
                    .fuse_stages
                    .allows(self.opset_mode, self.fuse_stages.unpack_blc_normal_cfa)
                {
                    // One `isp.unpack_blc_normal_cfa` dispatch replaces the five
                    // blocks that cast, split, divide, clip and slice the
                    // full-resolution frame. The graph still starts with the
                    // packed input block — the shader reads those INT32 words
                    // directly — so this changes the middle of the head, not its
                    // interface.
                    // One block, not two. The shader declares
                    // `[1,2,H,W/2]` INT32 on the graph boundary itself, so a
                    // `RawInputPackedBlock` in front of it would be a second
                    // declaration of a boundary this block already owns — two
                    // blocks and one ONNX node.
                    info!(
                        "  head: isp.unpack_blc_normal_cfa \
                         (fused unpack+normalize+blc+cfa, owns the graph input)"
                    );
                    blocks.push(Box::new(
                        NormalizeBlcUnpackCfa::new()
                            .with_concrete_dims(concrete_h, full_w)
                            .with_sensor_max(65535.0)
                            .with_bayer_pattern(bayer_pattern)
                            .with_opset_mode(BlockOpsetMode::MnnIspMin),
                    ));
                } else if self.use_gpu_split_head {
                    // Packed32 gpu_split head: graph input is packed INT32
                    // `[1,1,H,W/2]` handed over verbatim. The block emits
                    // BitwiseAnd/BitShift/Cast/Div/Concat/Conv/Sub — the GPU
                    // splits each packed word into two int32 lanes, then
                    // normalize, BLC and the CFA quad extract — all producing
                    // `[1,4,H/2,W/2]` F32 identical to the host-split
                    // primitive form. The block applies BLC itself, so
                    // `core.rs` must skip the second `BlcBlock`
                    // (`head_applies_blc`); DemosaicBlock+CcmBlock still run
                    // for the 4→3 channel mix.
                    info!(
                        "  head: NormalizeBlcUnpack32Cfa (gpu_split, packed INT32 \
                         [1,1,H,W/2] verbatim, Primitive opset)"
                    );
                    blocks.push(Box::new(
                        NormalizeBlcUnpack32Cfa::new()
                            .with_concrete_dims(concrete_h, full_w)
                            .with_sensor_max(65535.0)
                            .with_bayer_pattern(bayer_pattern)
                            .with_opset_mode(BlockOpsetMode::Primitive)
                            .with_gpu_split(),
                    ));
                } else if self.force_input16 {
                    // One FLOAT32 sample per pixel, widened by the engine from
                    // the u16 sensor buffer before inference. MNN's Vulkan
                    // backend cannot execute the INT16→FLOAT Cast that the
                    // native-INT16 head would put in the graph, so the head
                    // declares FLOAT32 and UnpackCfaBlock goes straight to
                    // its stride-2 Conv → [1,4,H/2,W/2].
                    blocks.push(Box::new(
                        RawFloatInputBlock::new()
                            .with_concrete_width(full_w)
                            .with_concrete_height(concrete_h),
                    ));
                    blocks.push(Box::new(
                        crate::blocks::UnpackCfaBlock::new()
                            .with_mode(crate::blocks::UnpackMode::NativeFloat)
                            .with_fast_unpack(true) // Conv-based extract (unpack_w/unpack_b)
                            .with_downscale(2) // stride_w=2 for proper 2×2 CFA extraction
                            .with_concrete_dims(concrete_h, full_w),
                    ));
                } else if self.use_unpack {
                    // Packed 2×int16-as-int32 input [1,2,H,W/2]: engine splits the u16
                    // pairs into even/odd lanes on the host; the graph only needs a
                    // Vulkan-safe Cast INT32→FLOAT32 (UnpackBlock).
                    blocks.push(Box::new(
                        RawInputPackedBlock::new()
                            .with_concrete_width(full_w) // full sensor width; block halves it
                            .with_concrete_height(concrete_h),
                    ));
                    blocks.push(Box::new(UnpackBlock::new().with_concrete_width(full_w)));
                    // NormalizeBlock (Cast + Div by sensor_max) is what puts the
                    // frame in [0,1]; every downstream block clamps against
                    // `<ns>/one`. `normalize_at_display` skips it here and folds
                    // the same factor into the display weights instead.
                    if !self.normalize_at_display {
                        blocks.push(Box::new(NormalizeBlock::new()));
                    }
                    // UnpackBlock splits packed INT32 into even/odd channels [1,2,H,W/2];
                    // CfaBlockPacked consumes them as 2 conv input channels (kernel
                    // [2,1], stride [2,1]) instead of an interleaved [1,1,H,W] tensor —
                    // keeps every op rank-4 and resize-safe for MNN resizeSession.
                    blocks.push(Box::new(CfaBlockPacked::new()));
                } else {
                    blocks.push(Box::new(
                        RawInputBlock::new()
                            .with_concrete_width(full_w)
                            .with_concrete_height(concrete_h),
                    ));
                    if !self.normalize_at_display {
                        blocks.push(Box::new(NormalizeBlock::new()));
                    }
                    blocks.push(Box::new(CfaBlock::new()));
                }
            }
            _ => {
                // Default to RAW pipeline for backward compatibility
                if self.use_gpu_split_head {
                    blocks.push(Box::new(
                        NormalizeBlcUnpack32Cfa::new()
                            .with_concrete_dims(concrete_h, full_w)
                            .with_sensor_max(65535.0)
                            .with_bayer_pattern(bayer_pattern)
                            .with_opset_mode(BlockOpsetMode::Primitive)
                            .with_gpu_split(),
                    ));
                } else if self.force_input16 {
                    blocks.push(Box::new(
                        RawFloatInputBlock::new()
                            .with_concrete_width(full_w)
                            .with_concrete_height(concrete_h),
                    ));
                    blocks.push(Box::new(
                        crate::blocks::UnpackCfaBlock::new()
                            .with_mode(crate::blocks::UnpackMode::NativeFloat)
                            .with_fast_unpack(true)
                            .with_downscale(2) // stride_w=2 for proper 2×2 CFA extraction
                            .with_concrete_dims(concrete_h, full_w),
                    ));
                } else if self.use_unpack {
                    blocks.push(Box::new(
                        RawInputPackedBlock::new()
                            .with_concrete_width(full_w)
                            .with_concrete_height(concrete_h),
                    ));
                    blocks.push(Box::new(UnpackBlock::new().with_concrete_width(full_w)));
                    if !self.normalize_at_display {
                        blocks.push(Box::new(NormalizeBlock::new()));
                    }
                    blocks.push(Box::new(CfaBlockPacked::new()));
                } else {
                    blocks.push(Box::new(
                        RawInputBlock::new()
                            .with_concrete_width(full_w)
                            .with_concrete_height(concrete_h),
                    ));
                    if !self.normalize_at_display {
                        blocks.push(Box::new(NormalizeBlock::new()));
                    }
                    blocks.push(Box::new(CfaBlock::new()));
                }
            }
        }
        None
    }
}
