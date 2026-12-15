//! Whole-pipeline `isp.pipeline` coefficients and the fused `isp.*`
//! coefficient buffers. Split out of `mnnengine/tensors/mod.rs`.

use super::*;

impl MnnEngine {
    /// Coefficients of the whole-pipeline `isp.pipeline` op, when the session has it.
    pub(super) fn write_pipeline_coefficients(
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

    /// Coefficient buffers for the fused `isp.*` ops.
    pub(super) fn write_coefficient_buffers(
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

    /// Warp grid + shading LUT (runtime extra_inputs).
    ///
    /// These are declared as graph inputs (not initializers) to prevent MNN
    /// from DCE-ing the ISP graph. The engine writes the actual per-frame data
    /// here.
    pub(super) fn write_warp(
        &self,
        binder: &mut TensorBinder,
        grid: Option<&[f32]>,
        shading: Option<&[f32]>,
    ) {
        if let Some(grid) = grid {
            binder.write_array("WarpGrid/grid", grid);
        }
        if let Some(lut) = shading {
            binder.write_array("WarpGrid/shading_lut", lut);
        }
    }
}
