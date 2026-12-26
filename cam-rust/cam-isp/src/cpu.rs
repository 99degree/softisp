//! Pure Rust CPU fallback engine.
//!
//! Orchestrates the 16-stage ISP pipeline using sub-modules for pixel ops.
//!
//! Pipeline:
//!   RawInput(INT16) → Normalize(FLOAT) → DPC → Denoise → Calibration
//!   → `[AF stats]` → `[EIS gyro]` → AWB → BLC/WB → LSC → Demosaic(RGB)
//!   → `[IspController feedback]` → CCM → AE → Tone → FCS → LDCI
//!   → Warp → Display(UINT8 BGRA)

use std::sync::Mutex;
use std::time::Instant;

use log::{debug, error, info, warn};

use crate::af::AfState;
use crate::controller::IspController;
use crate::eis::EisEngine;
use crate::engine::{
    derive_pipeline_mode, register_engine, EngineCapabilities, EngineFactory, IspEngine,
    PipelineMode, ProcessParams,
};
use crate::pipeline::{IspBlock, IspFrame};
use crate::profile::PipelineProfile;

use crate::demosaic::{bayer_to_quads, demosaic_malvar};
use crate::isp_ops::{
    apply_blc_wb_raw, apply_dpc, apply_fcs, apply_gaussian_denoise, apply_ldci, apply_lsc,
    apply_tone, calculate_ae_gain, generate_simulated_raw,
};
use crate::simd::selector::{best_backend, SimdEngine};
use crate::stats::{
    compute_channel_means, compute_histogram, compute_tone_stats, compute_zone_stats,
};
use crate::warp::{generate_identity_grid, warp_image};

// ── Engine registration ──

pub struct CpuEngine {
    loaded: bool,
    _target_width: u32,
    /// ISP controller for AWB/AE/CCM/tone parameter estimation.
    pub controller: Mutex<IspController>,
    /// AF engine for autofocus state machine.
    pub af_engine: Mutex<AfState>,
    /// EIS engine for gyro stabilization.
    pub eis_engine: Mutex<EisEngine>,
    /// Auto-selected SIMD backend (Neon, SSE2, or Scalar).
    simd: &'static dyn SimdEngine,
    /// Cached raw Bayer buffer to avoid reallocation when frame dimensions are unchanged.
    raw_buffer: Mutex<Option<Vec<u16>>>,
    /// Decode contract derived from the assembled chain at `build()`.
    mode: PipelineMode,
}

impl Default for CpuEngine {
    fn default() -> Self {
        Self::new()
    }
}

impl CpuEngine {
    pub fn new() -> Self {
        let simd = best_backend();
        info!("CpuEngine: SIMD backend selected: {}", simd.name());
        Self {
            loaded: false,
            _target_width: 0,
            controller: Mutex::new(IspController::new()),
            af_engine: Mutex::new(AfState::default()),
            eis_engine: Mutex::new(EisEngine::new()),
            simd,
            raw_buffer: Mutex::new(None),
            mode: PipelineMode::Full,
        }
    }
}

/// `ProcessParams.bayer_pattern` as the typed enum: the i32 field carries
/// `cam_types::BayerPattern`'s discriminants (0=RGGB, 1=GRBG, 2=GBRG, 3=BGGR).
/// Out-of-range values keep the historical RGGB default.
fn bayer_pattern_from_i32(pattern: i32) -> cam_types::BayerPattern {
    match pattern {
        1 => cam_types::BayerPattern::Grbg,
        2 => cam_types::BayerPattern::Gbrg,
        3 => cam_types::BayerPattern::Bggr,
        _ => cam_types::BayerPattern::Rggb,
    }
}

impl IspEngine for CpuEngine {
    fn backend_name(&self) -> &'static str {
        "CPU"
    }
    fn priority(&self) -> i32 {
        70
    }
    fn is_loaded(&self) -> bool {
        self.loaded
    }
    fn as_any(&self) -> &dyn std::any::Any {
        self
    }
    fn as_any_mut(&mut self) -> &mut dyn std::any::Any {
        self
    }
    fn controller(&self) -> &Mutex<IspController> {
        &self.controller
    }

    fn pipeline_mode(&self) -> PipelineMode {
        self.mode
    }

    fn build(
        &mut self,
        pipeline_head: Box<dyn IspBlock>,
        aux_blocks: Vec<Box<dyn IspBlock>>,
        _warp_block: Option<Box<dyn IspBlock>>,
        _opset_version: i64,
    ) -> crate::error::IspResult<()> {
        let n_aux = aux_blocks.len();
        let head_id = pipeline_head.id();
        // Derive the decode contract from the assembled chain shape (head, then
        // its next() links, then aux blocks) before the blocks are consumed.
        let mut chain: Vec<&dyn IspBlock> = Vec::with_capacity(1 + n_aux);
        let mut current: Option<&dyn IspBlock> = Some(pipeline_head.as_ref());
        while let Some(block) = current {
            chain.push(block);
            current = block.next().map(|b| b.as_ref());
        }
        for aux in &aux_blocks {
            chain.push(aux.as_ref());
        }
        self.mode = derive_pipeline_mode(&chain);
        info!(
            "CpuEngine::build head={} aux={} blocks mode={:?}",
            head_id, n_aux, self.mode
        );
        // Blocks are consumed for compatibility with IspEngine trait
        // (CPU engine doesn't need block composition)
        self.loaded = true;
        Ok(())
    }

    /// C5 S3: build from a plain-data `ChainRequest`. Constructs its own chain
    /// from `req.profile` (option (a) in §2.4 of the C5 design) so nothing but
    /// data crosses the shared-object boundary at build time.
    fn build_from(&mut self, req: crate::engine::ChainRequest) -> crate::error::IspResult<()> {
        // Build the chain from the profile, mirroring anw's preview.rs logic.
        let blocks: Vec<Box<dyn IspBlock>> = if req.profile.label == "STATS" {
            req.profile
                .build_stats_only_blocks(req.width, req.height, req.bayer_pattern)
        } else {
            let mut blocks = req
                .profile
                .build_blocks(req.width, req.height, req.bayer_pattern);
            blocks.extend(
                req.profile
                    .build_aux_blocks(req.height as i64, req.width as i64),
            );
            blocks
        };

        // Split head from the rest; the head carries next() links for the rest.
        let Some(head) = blocks.into_iter().next() else {
            return Err(crate::error::IspError::Unsupported(
                "profile built an empty block chain".into(),
            ));
        };

        // Derive the decode contract from the assembled chain shape.
        let mut chain: Vec<&dyn IspBlock> = Vec::with_capacity(1);
        let mut current: Option<&dyn IspBlock> = Some(head.as_ref());
        while let Some(block) = current {
            chain.push(block);
            current = block.next().map(|b| b.as_ref());
        }
        self.mode = derive_pipeline_mode(&chain);

        info!(
            "CpuEngine::build_from profile={} width={} height={} mode={:?}",
            req.profile.label, req.width, req.height, self.mode
        );
        self.loaded = true;
        Ok(())
    }

    #[allow(clippy::too_many_arguments)]
    fn process(&self, p: &ProcessParams) -> crate::error::IspResult<IspFrame> {
        let width = p.width;
        let height = p.height;
        let buf = p.buf;
        let target_width = p.target_width;
        let ccm_matrix = p.ccm_matrix.as_ref();
        let bayer_gains = p.bayer_gains.as_ref();
        let awb_gains = p.awb_gains.as_ref();
        let blc_values = p.blc_values.as_ref();
        let bayer_pattern = p.bayer_pattern;

        if !self.loaded {
            error!("CpuEngine::process called before build()");
            return Err(crate::error::IspError::Config(
                "Engine not initialized".into(),
            ));
        }
        let mode = self.mode;
        let want_stats = mode != PipelineMode::FrameOnly;
        let want_display = mode != PipelineMode::StatsOnly;
        let t0 = Instant::now();

        debug!(
            "CpuEngine::process start {}x{} → target {} mode={:?}",
            width, height, target_width, mode
        );
        macro_rules! stage_time {
            ($name:expr) => {
                debug!("  stage {:>2}: {} = {:?}", line!(), $name, t0.elapsed());
            };
        }
        // Per-5-lines progress tracker for hang debugging
        macro_rules! progress {
            () => {
                debug!("  prog >> line {} t={:?}", line!(), t0.elapsed());
            };
        }

        // TODO(zero-copy-api): INPUT frame binding — `p.buf` is copied into the
        // cached owned `Vec<u16>` raw buffer below (per-frame host copy +
        // widen). Adopt `IspIoBuffer` (cam-types/src/isp_io.rs; design
        // docs/isp/20261220-unified-zero-copy-api-design.md): `Host` backing
        // keeps today's copy under the unified API; a `Device`/mapped input
        // lets the front stages read the AHB/dma-buf mapping directly. Pass as
        // `Option<IspIoBuffer>` input_io alongside `ProcessParams` (do NOT
        // edit its exhaustive struct literals — 61-site blast radius).
        // ── 1. RawInput: interpret as INT16 Bayer ──
        let expected = (width * height * 2) as usize;

        // Reuse cached raw buffer if dimensions match to avoid reallocation.
        // On dimension mismatch (or first frame) a fresh Vec<u16> is allocated
        // and cached for subsequent frames — the per-frame path then only does
        // a lock + fill rather than a heap alloc.
        let cached_len = (width * height) as usize;
        let raw: Vec<u16> = {
            let mut cache = self.raw_buffer.lock().expect("raw_buffer mutex poisoned");
            // Determine whether we can reuse the existing allocation.
            let reuse = cache.as_ref().is_some_and(|c| c.len() == cached_len);
            if !reuse {
                // Dimensions changed (or first frame): allocate fresh and cache it.
                let allocated = if buf.len() >= expected {
                    let (chunks, _) = buf.as_chunks::<2>();
                    chunks
                        .iter()
                        .take(cached_len)
                        .map(|c| u16::from_le_bytes([c[0], c[1]]))
                        .collect()
                } else {
                    warn!(
                        "CpuEngine: input buffer too small ({} < {}), using simulated data",
                        buf.len(),
                        expected
                    );
                    generate_simulated_raw(width, height, buf)
                };
                let out = allocated.clone();
                *cache = Some(allocated);
                out
            } else if buf.len() >= expected {
                // Fast path: reuse cached buffer, refill in place.
                let cached = cache.as_mut().expect("checked non-None above");
                let (chunks, _) = buf.as_chunks::<2>();
                let n = cached_len.min(chunks.len());
                for (c, dst) in chunks.iter().zip(cached.iter_mut().take(n)) {
                    *dst = u16::from_le_bytes([c[0], c[1]]);
                }
                cached[..n].to_vec()
            } else {
                // Cached but input too small this frame — fall back to simulate.
                let simulated = generate_simulated_raw(width, height, buf);
                let out = simulated.clone();
                *cache = Some(simulated);
                out
            }
        };
        let _t_input = t0.elapsed();

        // ── 2. Normalize: INT16 → FLOAT [0, 1] ──
        let max_val = if p.sensor_max > 0.0 {
            p.sensor_max
        } else {
            65535.0
        };
        let mut float = vec![0.0f32; raw.len()];
        self.simd.normalize_u16_to_f32(&raw, &mut float, max_val);
        stage_time!("2. Normalize");

        // ── 2b. DPC (defective pixel correction) ──
        let dpc_data = apply_dpc(
            &float,
            width as usize,
            height as usize,
            p.lsc_gains.and_then(|g| g.first()).copied().unwrap_or(0.15),
        );
        stage_time!("2b. DPC");

        // ── 2c. Gaussian denoise ──
        let denoised = apply_gaussian_denoise(&dpc_data, width as usize, height as usize, 0.3);
        stage_time!("2c. Denoise");

        // ── 2d. Calibration stats ──
        let calibration_stats = if want_stats {
            let quads = bayer_to_quads(&denoised, width as usize, height as usize);
            Some(crate::calibration::compute_calibration_stats(
                &quads,
                4,
                (height as usize).div_ceil(2),
                (width as usize).div_ceil(2),
                bayer_pattern_from_i32(bayer_pattern),
            ))
        } else {
            None
        };

        stage_time!("2d. Calibration");

        progress!();

        // ── 2e. AF engine ──
        let focus_metric = calibration_stats
            .as_ref()
            .map(|s| AfState::focus_metric_from_calibration(&s.0))
            .unwrap_or(0.0);
        if let Ok(mut af) = self.af_engine.try_lock() {
            af.feed_metric(focus_metric);
            if af.scan_phase == crate::af::AfScanPhase::Idle {
                af.start_scan();
            }
            af.advance_scan();
        }

        // ── 2f. EIS ──
        let eis_frame_count = self
            .controller
            .try_lock()
            .map(|g| g.frame_count)
            .unwrap_or(0);
        let eis_compensation = match self.eis_engine.try_lock() {
            Ok(mut eis) => {
                if !eis.enabled {
                    eis.enabled = true;
                }
                let t_ns = eis_frame_count as i64 * 33_333_333;
                let jitter = (eis_frame_count as f32 * 0.1).sin() * 0.02;
                eis.push_sample(crate::eis::GyroSample {
                    timestamp_ns: t_ns,
                    x: 0.01 + jitter,
                    y: 0.02 + jitter * 0.5,
                    z: 0.005 + jitter * 0.3,
                });
                if p.warp_grid.is_some() {
                    None
                } else {
                    let fl = width as f32 * 1.2;
                    eis.update(t_ns + 33_333_333, fl, width, height)
                }
            }
            Err(_) => None,
        };
        stage_time!("2f. EIS");
        let _t_pre = t0.elapsed();

        progress!();

        // ── 3. AWB ──
        let awb_gains = if let Some(g) = awb_gains {
            *g
        } else {
            self.controller
                .try_lock()
                .map(|g| g.get_awb_gains())
                .unwrap_or([1.0, 1.0, 1.0])
        };
        let default_bayer_gains = if let Some(bg) = bayer_gains {
            *bg
        } else {
            [awb_gains[0], awb_gains[1], awb_gains[1], awb_gains[2]]
        };
        let wb_gains: &[f32; 4] = bayer_gains.unwrap_or(&default_bayer_gains);

        // ── 4. BLC + WB + LSC ──
        let blc = *blc_values.unwrap_or(&[0.0, 0.0, 0.0, 0.0]);
        let blc_wb = apply_blc_wb_raw(
            &denoised,
            width as usize,
            height as usize,
            &blc,
            wb_gains,
            bayer_pattern,
        );
        let lsc_k = p.lsc_gains.and_then(|g| g.first()).copied().unwrap_or(0.15);
        let corrected = apply_lsc(&blc_wb, width as usize, height as usize, lsc_k);

        // ── 5. Demosaic → RGB ──
        let rgb = demosaic_malvar(
            &corrected,
            width as usize,
            height as usize,
            bayer_pattern,
            Some(&awb_gains),
        );
        stage_time!("5. Demosaic");

        // ── 5b. Stats → IspController ──
        // FrameOnly: the graph/chain carries no stats blocks, so skip stats
        // computation and controller update but keep the display path. StatsOnly:
        // skip display stages but still compute/feed stats (CPU computes stats
        // from the demosaiced rgb today, so demosaic above is intentional even
        // without a display output). Full keeps both, unchanged.
        progress!();
        let (channel_means, tone_stats, histogram, zone_stats, ctrl_ccm, stats_measured) =
            if want_stats {
                let channel_means = compute_channel_means(&rgb);
                let tone_stats = compute_tone_stats(&rgb);
                let histogram = compute_histogram(&rgb);
                let zone_stats = compute_zone_stats(&rgb, width as usize, height as usize, 6, 8);
                progress!();
                let ctrl_ccm = match self.controller.try_lock() {
                    Ok(mut ctrl) => {
                        if !ctrl.zone_stats_enabled {
                            ctrl.init_zone_stats(6, 8);
                        }
                        ctrl.update_channel_stats(&channel_means);
                        if let Some(isp) = p.isp_params.as_ref() {
                            ctrl.set_vcm_position(isp.vcm_position);
                        }
                        ctrl.update_tone_stats(&tone_stats);
                        ctrl.update_histogram(&histogram);
                        ctrl.update_zone_stats(&zone_stats);
                        let bias = ctrl.brightness_bias;
                        let _ = ctrl.compute_exposure(bias);
                        ctrl.get_ccm()
                    }
                    Err(_) => {
                        warn!("CpuEngine: controller lock contention, using fallback CCM");
                        [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
                    }
                };
                (
                    Some(channel_means),
                    Some(tone_stats),
                    Some(histogram.to_vec()),
                    Some(zone_stats),
                    ctrl_ccm,
                    true,
                )
            } else {
                (
                    None,
                    None,
                    None,
                    None,
                    [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
                    false,
                )
            };

        stage_time!("5b. Stats → Ctrl");

        let (out_width, out_bytes, ae_gain) = if want_display {
            progress!();

            // ── 6. AE ──
            let ae_gain = if p.analog_gain <= 0.0 {
                self.controller
                    .try_lock()
                    .map(|g| g.get_effective_exposure_gain())
                    .unwrap_or(1.0)
            } else {
                calculate_ae_gain(&rgb)
            };

            stage_time!("6. AE");

            progress!();

            // ── 7. CCM ──
            let ccm: &[f32; 9] = ccm_matrix.unwrap_or(&ctrl_ccm);
            let ccm_applied = self.simd.apply_ccm(&rgb, ccm);

            progress!();

            // ── 8. Tone + FCS + LDCI + Warp ──
            let adjusted = self.simd.apply_ae_gain(&ccm_applied, ae_gain);
            let mut toned = apply_tone(&adjusted, &p.tone_params, width as usize, height as usize);
            apply_fcs(&mut toned, width as usize, height as usize, 0.4);
            toned = apply_ldci(&toned, width as usize, height as usize, 0.3);

            // Warp (EIS or external)
            toned = {
                if let Some(comp) = eis_compensation {
                    let identity = generate_identity_grid(height as usize, width as usize);
                    let mut warp = identity.clone();
                    let cos_r = comp[2].to_radians().cos();
                    let sin_r = comp[2].to_radians().sin();
                    let hf = height as f32 / 2.0;
                    let wf = width as f32 / 2.0;
                    for idx in (0..warp.len()).step_by(2) {
                        if idx + 1 >= warp.len() {
                            break;
                        }
                        let cy = warp[idx];
                        let cx = warp[idx + 1];
                        let ry = cy * cos_r - cx * sin_r;
                        let rx = cy * sin_r + cx * cos_r;
                        warp[idx] = (ry * hf - comp[1]) / hf;
                        warp[idx + 1] = (rx * wf - comp[0]) / wf;
                    }
                    warp_image(&toned, &warp, height as usize, width as usize)
                } else if let Some(grid) = p.warp_grid {
                    warp_image(&toned, grid, height as usize, width as usize)
                } else {
                    toned
                }
            };
            stage_time!("8. Tone+FCS+LDCI+Warp");
            progress!();
            let _t_process = t0.elapsed();

            // ── 9. Display ──
            let out_width = if target_width > 0 {
                target_width
            } else {
                width
            };
            let out_bytes = self.simd.display_output(
                &toned,
                width as usize,
                height as usize,
                out_width as usize,
            );
            stage_time!("9. Display");
            (out_width, out_bytes, Some(ae_gain))
        } else {
            // StatsOnly: no display tensor to decode — the stats were the point.
            (0, Vec::new(), None)
        };
        let t_total = t0.elapsed();

        progress!();

        // Build aux output BEFORE the Ok expression to avoid lock-in-expression issues
        // Use try_lock with fallback to avoid mysterious deadlock on Android
        let scene_category = match self.controller.try_lock() {
            Ok(guard) => Some(guard.scene_category.name().to_string()),
            Err(_) => {
                warn!("CpuEngine: controller lock contention in aux build");
                None
            }
        };
        let (af_phase, vcm_position) = match self.af_engine.try_lock() {
            Ok(guard) => (Some(guard.display_string()), Some(guard.vcm_pos)),
            Err(_) => (None, None),
        };
        let aux = Some(crate::pipeline::IspAuxOutput {
            channel_means,
            tone_stats,
            wb_gains: Some(awb_gains),
            histogram,
            zone_stats,
            focus_metric: Some(focus_metric),
            cct: None,
            ae_gain,
            calibration_stats: calibration_stats.map(|s| s.0),
            scene_category,
            af_phase,
            vcm_position,
            eis_compensation,
            // Reflects this frame: true when stats were measured (Full/StatsOnly),
            // false for FrameOnly (no stats chain / no controller update).
            stats_measured,
            timing: None,
        });

        info!(
            "CpuEngine: frame processed ({} bytes) total={:?}",
            out_bytes.len(),
            t_total
        );

        // TODO(zero-copy-api): OUTPUT frame production — `display_output`
        // (stage 9 above) builds an owned BGRA `Vec<u8>` that becomes
        // `frame.data` here. Adopt `IspIoBuffer` (cam-types/src/isp_io.rs;
        // design docs/isp/20261220-unified-zero-copy-api-design.md) with a
        // `Device` output buffer so the display AHB is written in place — no
        // host readback — and its `release` fence signalled. Pass as
        // `Option<IspIoBuffer>` output_io alongside `ProcessParams` (do NOT
        // edit its exhaustive struct literals — 61-site blast radius).
        Ok(IspFrame {
            params: crate::isp_params::IspParams::default(),
            width: out_width,
            height: if want_display { height } else { 0 },
            format: cam_types::FrameFormat::Rgba8888,
            data: cam_types::frame_bytes::FrameBytes::from(out_bytes),
            float_data: None,
            aux,
            timestamp_ns: p.timestamp_ns,
            prep_duration_ns: t_total.as_nanos() as u64, // CPU: full pipeline is prep
            inference_duration_ns: 0,
            post_duration_ns: 0,
            total_duration_ns: t_total.as_nanos() as u64,
            external_data: None,
        })
    }
}

// ── Engine registration ──

/// Register the CPU engine factory.
///
/// No longer called by `cam_isp::init()` (C3, core rlib inventory: the core
/// must not carry the CPU cluster statically). Tests and static hosts call it
/// directly; dynamic hosts load `libcam_cpu.so`, whose `softisp_cpu_register`
/// pushes the same factory through the dynamic engine ABI. Re-registration by
/// name replaces the factory (idempotent).
pub fn register_cpu_engine() {
    let factory = EngineFactory {
        name: "CPU",
        priority: 70,
        capabilities: EngineCapabilities::image(),
        create_fn: Box::new(|| Box::new(CpuEngine::new()) as Box<dyn IspEngine>),
    };
    register_engine(factory);
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::blocks::RawInputBlock;

    #[test]
    fn test_cpu_engine_process() {
        let mut engine = CpuEngine::new();
        assert!(engine
            .build(Box::new(RawInputBlock::new()), vec![], None, 21)
            .is_ok());

        let w = 16u32;
        let h = 16u32;
        let mut raw_buf = Vec::new();
        for y in 0..h {
            for x in 0..w {
                let val: u16 = if y % 2 == 0 {
                    if x % 2 == 0 {
                        2000
                    } else {
                        4000
                    }
                } else {
                    if x % 2 == 0 {
                        4000
                    } else {
                        6000
                    }
                };
                raw_buf.extend_from_slice(&val.to_le_bytes());
            }
        }

        let result = engine.process(&crate::engine::ProcessParams::new(w, h, &raw_buf));
        assert!(result.is_ok(), "process failed: {:?}", result.err());
        let frame = result.unwrap();
        assert_eq!(frame.width, w);
        assert_eq!(frame.height, h);
        assert!(!frame.data.is_empty());
        // display_output produces BGRA bytes; data[2] is Red channel
        assert!(
            frame.data[2] > 0,
            "first pixel R channel is zero: data[0..4]={:?}",
            &frame.data[..4]
        );
    }

    #[test]
    fn test_cpu_engine_new() {
        let engine = CpuEngine::new();
        assert!(engine.backend_name().is_empty() || engine.backend_name() == "CPU");
    }

    #[test]
    fn test_cpu_engine_name() {
        let engine = CpuEngine::new();
        assert_eq!(engine.backend_name(), "CPU");
    }

    #[test]
    fn test_register_cpu_engine() {
        register_cpu_engine();
        // Should not panic on double registration
        register_cpu_engine();
    }

    #[test]
    fn bayer_pattern_from_i32_matches_the_plane_map() {
        use cam_types::BayerPattern;
        assert_eq!(bayer_pattern_from_i32(0), BayerPattern::Rggb);
        assert_eq!(bayer_pattern_from_i32(1), BayerPattern::Grbg);
        assert_eq!(bayer_pattern_from_i32(2), BayerPattern::Gbrg);
        assert_eq!(bayer_pattern_from_i32(3), BayerPattern::Bggr);
        // Out-of-range values keep the historical RGGB default.
        assert_eq!(bayer_pattern_from_i32(-1), BayerPattern::Rggb);
        assert_eq!(bayer_pattern_from_i32(7), BayerPattern::Rggb);
        // The typed enum must describe the same quad layout the pixel stages
        // consume as a bare i32.
        for pattern in 0..4 {
            assert_eq!(
                crate::bayer_planes::plane_channels_of(bayer_pattern_from_i32(pattern)),
                crate::bayer_planes::plane_channels(pattern),
                "pattern {pattern}"
            );
        }
    }

    /// The same scene encoded as each of the four patterns must render to the
    /// same colour. AWB/CCM are pinned neutral so every pattern is measured
    /// through the same colour path: the controller adapts across frames, and
    /// on one engine instance that adaptation would otherwise dominate the
    /// pattern difference.
    #[test]
    fn test_cpu_engine_renders_every_bayer_pattern_the_same() {
        let (w, h) = (32u32, 32u32);
        let scene = [900u16, 450, 200]; // R-dominant: a swapped plane moves the means
        let mut means: Vec<[f64; 3]> = Vec::new();

        for pattern in 0..4 {
            let planes = crate::bayer_planes::plane_channels(pattern);
            let mut raw = Vec::with_capacity((w * h * 2) as usize);
            for y in 0..h {
                for x in 0..w {
                    let quad = ((y % 2) * 2 + (x % 2)) as usize;
                    raw.extend_from_slice(&scene[planes[quad]].to_le_bytes());
                }
            }

            let mut engine = CpuEngine::new();
            assert!(engine
                .build(Box::new(RawInputBlock::new()), vec![], None, 21)
                .is_ok());
            let params = ProcessParams {
                bayer_pattern: pattern,
                awb_gains: Some([1.0, 1.0, 1.0]),
                ccm_matrix: Some([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]),
                ..ProcessParams::new(w, h, &raw)
            };
            let frame = engine.process(&params).expect("cpu process");
            let n = (w * h) as f64;
            let mut sum = [0.0f64; 3];
            for px in frame.data.as_ref().as_chunks::<4>().0 {
                // Display bytes are BGRA.
                sum[0] += px[2] as f64;
                sum[1] += px[1] as f64;
                sum[2] += px[0] as f64;
            }
            means.push(sum.map(|s| s / n));
        }

        let rggb = means[0];
        for (pattern, m) in means.iter().enumerate().skip(1) {
            for (channel, name) in ["R", "G", "B"].iter().enumerate() {
                let rel = (m[channel] - rggb[channel]).abs() / rggb[channel].max(1.0);
                assert!(
                    rel < 0.10,
                    "pattern {pattern} {name} mean {:.4} differs from RGGB {:.4} by {:.1}%",
                    m[channel],
                    rggb[channel],
                    rel * 100.0
                );
            }
        }
    }
}
