//! Fused CCM weights, bias and the probe line. Split out of
//! `mnnengine/tensors/mod.rs`.

use super::*;

impl MnnEngine {
    /// Fused CCM weights and bias, or a one-time warning when the sink is absent.
    pub(super) fn write_fused_ccm(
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
        // DemosaicBlock/w keeps the same exact per-plane scale. The math is
        // shared with Burn (`folding::fused_demosaic_ccm`, moved verbatim);
        // `tone_stage_present` must stay a parameter — folding tone
        // unconditionally would apply it twice on chains where ToneBlock
        // reads its own contrast further down.
        if fused_ccm_sink {
            let (fused, demosaic_bias) = folding::fused_demosaic_ccm(
                ccm_base,
                demo,
                wb_gains,
                tone.contrast,
                tone.brightness,
                wb_folded,
                tone_stage_present,
            );
            for name in tensor_names::DEMOSAIC_CCM_W_ALIASES {
                binder.write_array(name, &fused);
            }
            // DEMOSAICCCMBLOCK/B [3] — CCM bias, plus tone brightness when the
            // tone stage is not there to add it itself.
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
}
