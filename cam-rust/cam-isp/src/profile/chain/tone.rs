//! Tone stage: the warp tap, tone curve and the statistics tap point.
//! Split out of `profile/chain.rs`.

use super::*;

impl PipelineProfile {
    pub(super) fn push_tone_stage(&self, blocks: &mut Vec<Box<dyn IspBlock>>) {
        if self.use_warp {
            blocks.push(Box::new(CcmBlock::with_instance("warp")));
        }

        let tone_mode = self.tone_opset_mode();
        if tone_mode == BlockOpsetMode::MnnIspMin {
            info!("  tone: isp.tone (fused)");
        }
        let tone_gamma = if self.use_gamma { 2.2 } else { 1.0 };
        blocks.push(Box::new(
            ToneBlock::new()
                .with_opset_mode(tone_mode)
                .with_gamma(tone_gamma),
        ));

        // Tap point: tone stats read `aux_hook_out/out`.
        blocks.push(Box::new(
            crate::blocks::IdentityBlock::new("aux_hook_out").with_tap("aux_hook_out/out"),
        ));
    }
}
