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
                .with_display_pattern(self.display_pattern)
                .with_opset_mode(if self.display_opset_mode() == BlockOpsetMode::MnnIspMin {
                    2
                } else {
                    0
                })
                .with_concrete_dims(display_h, display_w),
        ));
    }

    /// Guarantee the display stage is the last block of the main chain.
    ///
    /// The display stage is the frame's final format conversion: a block after
    /// it would be applied to already-displayed bytes, and an output selection
    /// that exports the display tensor would silently drop it. A profile that
    /// ever appends past the display gets the display moved back to the end
    /// (the later block cannot have been meant to consume displayed bytes); a
    /// chain that lost its display gets one appended at the tail geometry.
    ///
    /// The aux/stats branch is not part of this list - it is a side branch
    /// built by [`Self::build_aux_blocks`], so statistics still exist with the
    /// display last. `build_stats_only_blocks` is the deliberate exception: its
    /// chain has no display by design (its output is statistics only).
    pub(super) fn ensure_display_last(
        &self,
        blocks: &mut Vec<Box<dyn IspBlock>>,
        tail_w: u32,
        tail_h: u32,
    ) {
        // Defensive guard: a stats-only profile has NO display chain by design
        // (its output is statistics only — `build_stats_only_blocks` never
        // pushes a display). The display-last rule ("the main chain ends at the
        // DisplayBlock") applies to every display-bearing profile, never to a
        // stats-only one, so never force-append a display stage here. Stats-only
        // is routed through `build_stats_only_blocks` today (which does not call
        // this); the guard keeps the rule explicit if any future path reaches
        // `ensure_display_last` with a stats-only profile.
        if self.stats_only {
            return;
        }
        let display = blocks
            .iter()
            .rposition(|block| block.kinds().contains(&crate::pipeline::BlockKind::Display));
        match display {
            Some(index) if index + 1 == blocks.len() => {}
            Some(index) => {
                log::warn!(
                    "{} profile: {} block(s) followed the display stage; moving it last",
                    self.label,
                    blocks.len() - 1 - index
                );
                let display = blocks.remove(index);
                blocks.push(display);
            }
            None => {
                log::warn!("{} profile: no display stage; appending one", self.label);
                self.push_display(blocks, tail_w, tail_h);
            }
        }
    }
}
