//! White-balance gains, demosaic weights and the last-resort CCM fold.
//! Split out of `mnnengine/tensors/mod.rs`.

use super::*;

impl MnnEngine {
    /// White-balance gains, demosaic weights and the last-resort CCM fold.
    pub(super) fn write_bayer_gains(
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
            binder.write_array(name, wb_gains);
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
        let mut ccm_mat = *ccm_base;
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
}
