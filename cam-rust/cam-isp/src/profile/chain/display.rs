//! Display tail: orientation rotate and the display conversion. Split
//! out of `profile/chain.rs`.

use super::*;

impl PipelineProfile {
    pub(super) fn push_display(
        &self,
        blocks: &mut Vec<Box<dyn IspBlock>>,
        tail_w: u32,
        tail_h: u32,
    ) {
        let (display_h, display_w) = if self.rotate_mode == 0 {
            (tail_h as i64, tail_w as i64)
        } else {
            let rotate = RotateBlock::new(self.rotate_mode, tail_h as i64, tail_w as i64);
            let (out_h, out_w) = rotate.out_dims();
            info!(
                "  rotate: mode {} ({}x{} -> {}x{})",
                self.rotate_mode, tail_w, tail_h, out_w, out_h
            );
            blocks.push(Box::new(rotate));
            (out_h, out_w)
        };

        blocks.push(Box::new(
            DisplayBlock::new(display_w as u32)
                .with_output_format(self.output_format)
                .with_opset_mode(if self.display_opset_mode() == BlockOpsetMode::MnnIspMin {
                    2
                } else {
                    0
                })
                .with_concrete_dims(display_h, display_w),
        ));
    }
}
