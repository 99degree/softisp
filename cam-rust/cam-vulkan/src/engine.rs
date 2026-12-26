//! Standalone Vulkan compute engine.
//!
//! This `IspEngine` bypasses MNN. The worker supplies an input AHB containing
//! opaque little-endian RAW16 words and an output AHB for packed BGRA words.
//! Both are imported as Vulkan external-memory `VkBuffer`s and remain
//! GPU-owned for the whole dispatch: no host upload and no device→host copy.

use std::sync::{Arc, Mutex};
use std::time::Instant;

use cam_isp::controller::IspController;
use cam_isp::engine::{
    AhbEngine, ChainRequest, EngineCapabilities, EngineFactory, IspEngine, ProcessParams,
};
use cam_isp::error::{IspError, IspResult};
use cam_isp::pipeline::types::{IspAuxOutput, IspFrame};
use cam_isp::pipeline::IspBlock;
use cam_types::FrameFormat;
use log::info;

use crate::plan::DirectVulkanPlan;
use crate::sys::{DirectVulkanContext, DvStats};

/// Runtime capability profile of the direct Vulkan context.
///
/// Decided once at build time by probing the driver — not by environment
/// switches — and logged as the active configuration.
#[derive(Debug, Clone)]
pub struct DirectVulkanProfile {
    /// `SOFTISP_DIRECT_VULKAN_MODE` tuning value: selects shader variants,
    /// not capabilities, so it stays the one env-tunable knob.
    pub mode: u32,
    /// The dma_buf fd import is available for input and output.
    pub dma_buf: bool,
    /// The guarded driver probe approved the AHB import path.
    pub ahb_import: bool,
    /// The `dv_profile_summary` capability line (driver, components, probe
    /// reason).
    pub summary: String,
}

/// `SOFTISP_DIRECT_VULKAN_MODE` tuning value: selects shader variants, not
/// capabilities.
const DIRECT_VULKAN_MODE: cam_isp::runtime_config::Flag = cam_isp::runtime_config::Flag::new(
    "SOFTISP_DIRECT_VULKAN_MODE",
    "debug.softisp.direct_vulkan_mode",
    None,
);

/// A Vulkan compute engine with no neural model and no MNN session.
pub struct DirectVulkanEngine {
    context: Option<DirectVulkanContext>,
    controller: Arc<Mutex<IspController>>,
    loaded: bool,
    profile: DirectVulkanProfile,
    /// What the fused shader can apply from the chain this engine was built
    /// with. Set by [`IspEngine::build`]; the empty plan (no ISP stages) is
    /// the preview-only shape a default engine starts in.
    plan: DirectVulkanPlan,
}

impl DirectVulkanEngine {
    pub fn new() -> Self {
        let mode = DIRECT_VULKAN_MODE
            .value()
            .and_then(|v| v.parse::<u32>().ok())
            .unwrap_or(0);
        let context = DirectVulkanContext::new().ok();
        let profile = Self::profile_of(&context, mode);
        Self {
            context,
            controller: Arc::new(Mutex::new(IspController::new())),
            loaded: false,
            profile,
            plan: DirectVulkanPlan::default(),
        }
    }

    fn profile_of(context: &Option<DirectVulkanContext>, mode: u32) -> DirectVulkanProfile {
        match context {
            Some(ctx) => DirectVulkanProfile {
                mode,
                dma_buf: ctx.supports_dma_buf(),
                ahb_import: ctx.ahb_import_supported(),
                summary: ctx.profile_summary().to_string(),
            },
            None => DirectVulkanProfile {
                mode,
                dma_buf: false,
                ahb_import: false,
                summary: "no Vulkan context".to_string(),
            },
        }
    }

    pub fn share_controller(&mut self, controller: &Arc<Mutex<IspController>>) {
        self.controller = Arc::clone(controller);
    }

    pub fn register_factories() {
        cam_isp::engine::register_engine(EngineFactory {
            name: "direct_vulkan_a",
            priority: 98,
            capabilities: EngineCapabilities::image(),
            create_fn: Box::new(|| Box::new(DirectVulkanEngine::new())),
        });
        cam_isp::engine::register_engine(EngineFactory {
            name: "direct_vulkan_b",
            priority: 97,
            capabilities: EngineCapabilities::image(),
            create_fn: Box::new(|| Box::new(DirectVulkanEngine::new())),
        });
    }

    fn context(&self) -> IspResult<&DirectVulkanContext> {
        self.context
            .as_ref()
            .ok_or_else(|| IspError::Pipeline("direct Vulkan context was not created".to_string()))
    }

    /// Whether the camera AHB fd can be imported without a CPU de-stride copy.
    pub fn supports_dma_buf(&self) -> bool {
        self.context
            .as_ref()
            .is_some_and(|ctx| ctx.supports_dma_buf())
    }

    /// Whether the camera AHB can be imported through the Android AHB
    /// extension (the non-fd path). The two capabilities are independent:
    /// a driver may expose either, both, or neither.
    pub fn supports_ahb_import(&self) -> bool {
        self.context
            .as_ref()
            .is_some_and(|ctx| ctx.ahb_import_supported())
    }

    /// One-shot diagnostic used while evaluating a storage-image output path.
    pub fn probe_image_ahb(
        &self,
        ahb: *mut std::ffi::c_void,
        width: u32,
        height: u32,
    ) -> (bool, String) {
        self.context
            .as_ref()
            .map_or((false, "no Vulkan context".to_string()), |ctx| {
                ctx.probe_image_ahb(ahb, width, height)
            })
    }
}

impl Default for DirectVulkanEngine {
    fn default() -> Self {
        Self::new()
    }
}

impl IspEngine for DirectVulkanEngine {
    fn backend_name(&self) -> &'static str {
        "direct_vulkan"
    }

    fn priority(&self) -> i32 {
        // Explicit opt-in only: auto selection would pick this engine over MNN
        // and then fail because host pipelines have no AHardwareBuffers.
        0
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

    fn as_ahb(&self) -> Option<&dyn AhbEngine> {
        Some(self)
    }

    fn build(
        &mut self,
        pipeline_head: Box<dyn IspBlock>,
        aux_blocks: Vec<Box<dyn IspBlock>>,
        _warp_block: Option<Box<dyn IspBlock>>,
        _opset_version: i64,
    ) -> IspResult<()> {
        if self.context.is_none() {
            self.context = Some(DirectVulkanContext::new().map_err(IspError::Pipeline)?);
        }
        self.profile = Self::profile_of(&self.context, self.profile.mode);
        // The fused shader runs the chain as one pass, so the chain is read
        // once here: which stages it contains, and which of those have no
        // direct-Vulkan form yet.
        self.plan = DirectVulkanPlan::from_blocks(pipeline_head.as_ref(), &aux_blocks);
        if !self.plan.unsupported.is_empty() {
            log::warn!(
                "DirectVulkanEngine: stages without a direct Vulkan form are not applied: {:?}",
                self.plan.unsupported
            );
        }
        self.loaded = true;
        info!(
            "DirectVulkanEngine ready — direct vulkan profile: {} mode={} plan={:?} display_extent={:?}",
            self.profile.summary, self.profile.mode, self.plan.stages, self.plan.display_extent
        );
        Ok(())
    }

    /// C5 S3: build from a plain-data `ChainRequest`. Constructs the chain
    /// from `req.profile` via the shared builder, then runs the existing
    /// `DirectVulkanPlan::from_blocks` unchanged.
    fn build_from(&mut self, req: crate::engine::ChainRequest) -> IspResult<()> {
        if self.context.is_none() {
            self.context = Some(DirectVulkanContext::new().map_err(IspError::Pipeline)?);
        }
        self.profile = Self::profile_of(&self.context, 0);

        // Build the chain from the descriptor's profile.
        let mut all: Vec<Box<dyn IspBlock>> = if req.profile.label == "STATS" {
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

        // Split head from aux.
        let head = all.remove(0);
        let aux_blocks = all;

        // Derive the decode contract from the chain shape.
        let mut chain: Vec<&dyn IspBlock> = Vec::with_capacity(1 + aux_blocks.len());
        let mut current: Option<&dyn IspBlock> = Some(head.as_ref());
        while let Some(block) = current {
            chain.push(block);
            current = block.next().map(|b| b.as_ref());
        }
        for aux in &aux_blocks {
            chain.push(aux.as_ref());
        }

        // The fused shader runs the chain as one pass, so the chain is read
        // once here: which stages it contains, and which of those have no
        // direct-Vulkan form yet.
        self.plan = DirectVulkanPlan::from_blocks(head.as_ref(), &aux_blocks);
        if !self.plan.unsupported.is_empty() {
            log::warn!(
                "DirectVulkanEngine: stages without a direct Vulkan form are not applied: {:?}",
                self.plan.unsupported
            );
        }
        self.loaded = true;
        info!(
            "DirectVulkanEngine ready — direct vulkan profile: {} mode={} plan={:?} display_extent={:?}",
            self.profile.summary, self.profile.mode, self.plan.stages, self.plan.display_extent
        );
        Ok(())
    }

    fn controller(&self) -> &Mutex<IspController> {
        &self.controller
    }

    fn process(&self, p: &ProcessParams<'_>) -> IspResult<IspFrame> {
        if !self.loaded {
            return Err(IspError::Config(
                "DirectVulkanEngine::process called before build()".to_string(),
            ));
        }
        // TODO(zero-copy-api): INPUT frame binding — this engine already runs
        // GPU-only on `p.input_ahb` (dma_buf fd or AHB import, dispatch
        // below), but via the ad-hoc `AhbBinding` field. Adopt `IspIoBuffer`
        // (cam-types/src/isp_io.rs; design
        // docs/isp/20261220-unified-zero-copy-api-design.md): the flat
        // dma-buf `fd` + `IoBacking::Device` + the `acquire` fence replace
        // the raw binding. Pass as `Option<IspIoBuffer>` input_io alongside
        // `ProcessParams` — do NOT edit its exhaustive struct literals
        // (61-site blast radius).
        let (Some(input), Some(output)) = (p.input_ahb, p.output_ahb) else {
            return Err(IspError::InvalidInput(
                "DirectVulkanEngine requires input and output AHardwareBuffers".to_string(),
            ));
        };
        let ctx = self.context()?;
        let t0 = Instant::now();
        let dma = self.profile.dma_buf;
        let ahb_in = self.profile.ahb_import;
        // Read the controller under a short lock; the guard is dropped before
        // the GPU dispatch so a slow frame never holds the 3A state.
        let params = {
            let controller = self.controller.try_lock().ok();
            let mut params = self.plan.params(p, controller.as_deref());
            // A chain with no ISP stage (a bare engine, the legacy preview)
            // keeps the env-selected shader variant.
            if params.flags == 0 && self.profile.mode & 1 != 0 {
                params.flags |= crate::sys::DV_FLAG_AVERAGE;
            }
            params
        };
        // The output VkImage is created at the shader's output extent over the
        // AHB, so the AHB allocation must be exactly that extent: a linear
        // image narrower than the buffer's rows would shear the picture (the
        // 07:18 device run presented an upper-left crop this way). When the
        // chain declares its display geometry the worker sizes the slot from
        // it (`AhbEngine::output_extent`), so a mismatch is a slot-lifecycle
        // bug: fail the frame instead of writing a wrongly-strided image. The
        // slot is swapped on a later iteration once its presenter releases it.
        if self.plan.output_extent().is_some()
            && output.width != 0
            && output.height != 0
            && (output.width != params.out_width || output.height != params.out_height)
        {
            return Err(IspError::Pipeline(format!(
                "output AHB is {}x{} but the chain writes {}x{}",
                output.width, output.height, params.out_width, params.out_height
            )));
        }
        // Input side: the AHB path binds the camera slot as a sampled VkImage;
        // the dma_buf fd route stays for drivers without the AHB extension.
        // Output side: the slot's own format decides image vs raw-byte import.
        let want_stats = self.plan.stages.stats;
        let mut stats = DvStats::default();
        let image_out = ctx.output_is_image(output.ptr);
        if ahb_in && image_out {
            ctx.run_ahb_image_isp(
                input.ptr,
                input.len,
                output.ptr,
                &params,
                p.warp_grid,
                params.out_width,
                params.out_height,
                want_stats.then_some(&mut stats),
            )
            .map_err(IspError::Pipeline)?;
        } else if dma && image_out {
            ctx.run_ahb_fd_image_isp(
                input.ptr,
                input.len,
                output.ptr,
                &params,
                p.warp_grid,
                params.out_width,
                params.out_height,
                want_stats.then_some(&mut stats),
            )
            .map_err(IspError::Pipeline)?;
        } else if dma {
            ctx.run_fd_isp(
                input.ptr,
                input.len,
                output.ptr,
                output.len,
                &params,
                p.warp_grid,
                params.out_width,
                params.out_height,
                want_stats.then_some(&mut stats),
            )
            .map_err(IspError::Pipeline)?;
        } else if ahb_in {
            ctx.run_ahb_isp(
                input.ptr,
                input.len,
                output.ptr,
                output.len,
                &params,
                p.warp_grid,
                params.out_width,
                params.out_height,
                want_stats.then_some(&mut stats),
            )
            .map_err(IspError::Pipeline)?;
        } else {
            return Err(IspError::Pipeline(format!(
                "no usable direct Vulkan AHB import path (dma_buf=0, ahb_import=0): {}",
                self.profile.summary
            )));
        }

        // TODO(zero-copy-api): OUTPUT frame production — the GPU already wrote
        // the display into the caller's `p.output_ahb`; the frame carries no
        // pixels (`new_external`, empty data). Adopt `IspIoBuffer` (cam-types/
        // src/isp_io.rs; design docs/isp/20261220-unified-zero-copy-api-
        // design.md) as the output handle and signal its `release` fence when
        // the GPU write completes. Pass as `Option<IspIoBuffer>` output_io
        // alongside `ProcessParams` (do NOT edit its exhaustive struct
        // literals — 61-site blast radius).
        // The frame extent is what the shader actually wrote: the chain's
        // display geometry (demosaic halving, any post-CCM tail downscale and
        // the orientation rotate), not the capture extent. The worker latches
        // this and sizes the output AHB from it, so the slot, the imported
        // VkImage and the presenter all agree.
        let mut frame = IspFrame::new_external(
            params.out_width.max(1),
            params.out_height.max(1),
            FrameFormat::Rgba8888,
        );
        if want_stats {
            let aux = aux_from_stats(
                &stats,
                params.bayer_pattern(),
                params.in_width,
                params.in_height,
            );
            // Close the 3A loop: the controller that supplies next frame's
            // parameters consumes this frame's measurement. `try_lock` keeps a
            // busy controller from stalling the frame.
            if aux.stats_measured {
                if let Ok(mut controller) = self.controller.try_lock() {
                    if let Some(means) = aux.channel_means {
                        controller.update_channel_stats(&means);
                    }
                    if let Some(tone) = aux.tone_stats {
                        controller.update_tone_stats(&tone);
                    }
                    if let Some(zones) = aux.zone_stats.as_deref() {
                        if !controller.zone_stats_enabled {
                            controller.init_zone_stats(DvStats::ZONE_ROWS, DvStats::ZONE_COLS);
                        }
                        controller.update_zone_stats(zones);
                    }
                    if let Some(histogram) = aux.histogram.as_deref() {
                        controller.update_histogram(histogram);
                    }
                }
            }
            frame.aux = Some(aux);
        }
        frame.inference_duration_ns = t0.elapsed().as_nanos() as u64;
        frame.timestamp_ns = p.timestamp_ns;
        Ok(frame)
    }
}

impl AhbEngine for DirectVulkanEngine {
    fn output_handoff(&self) -> bool {
        // process() writes the display into the caller's output AHB and
        // returns an external frame with no owned bytes; the worker must hand
        // the buffer lease to the presenter.
        true
    }

    fn output_extent(&self, _input: (u32, u32)) -> Option<(u32, u32)> {
        // The chain fixes the written extent (display geometry), so the
        // worker can size the output AHB before the first finished frame.
        // A crop chain is the exception: its rectangle is the caller's
        // declaration, which the plan does not know.
        self.plan.output_extent()
    }
}

/// Turn one statistics readback into the engine's aux contract.
///
/// The histogram is 16 coarse luma bins (fractions), the channel means are the
/// folded CFA plane means, the WB gains are the grey-world estimate that
/// equalises them, the zone stats are the 6x8 interleaved RGB means and the
/// calibration stats are the quad-level analysis the AF path consumes.
/// `stats_measured` is only true when the pass actually recorded samples.
fn aux_from_stats(stats: &DvStats, bayer_pattern: u32, width: u32, height: u32) -> IspAuxOutput {
    // An unmeasured pass reports nothing: every Option is None, which is what
    // the aux contract distinguishes from "a tensor failed to read" through
    // `stats_measured`.
    if stats.pixels == 0 {
        return IspAuxOutput {
            stats_measured: false,
            ..Default::default()
        };
    }
    let histogram = stats.histogram_fractions();
    IspAuxOutput {
        channel_means: Some(stats.channel_means(bayer_pattern, width, height)),
        wb_gains: Some(stats.wb_gains(bayer_pattern, width, height)),
        tone_stats: Some(tone_stats_from_histogram(&histogram)),
        histogram: Some(histogram.to_vec()),
        zone_stats: Some(stats.zone_rgb(bayer_pattern)),
        calibration_stats: Some(stats.calibration(width, height)),
        stats_measured: true,
        ..Default::default()
    }
}

/// `[mean, min, max]` luma of the measured samples, reconstructed from the
/// 16-bin histogram at its bin centres.
///
/// The direct path has no tone-output tap, so this is the head distribution -
/// the same source the histogram itself comes from - rather than the
/// tone-mapped one the MNN aux chain reads. It is still a real measurement of
/// the frame, and the controller consumes it like any other tone stats.
fn tone_stats_from_histogram(fractions: &[f32; DvStats::HISTOGRAM_BINS]) -> [f32; 3] {
    let bins = fractions.len() as f32;
    let (mut mean, mut min, mut max) = (0.0f32, 1.0f32, 0.0f32);
    let mut measured = false;
    for (bin, &fraction) in fractions.iter().enumerate() {
        if fraction <= 0.0 {
            continue;
        }
        measured = true;
        let centre = (bin as f32 + 0.5) / bins;
        mean += centre * fraction;
        min = min.min(centre);
        max = max.max(centre);
    }
    if measured {
        [mean, min, max]
    } else {
        [0.0; 3]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn aux_is_measured_only_when_samples_were_recorded() {
        let empty = aux_from_stats(&DvStats::default(), 0, 4, 4);
        assert!(!empty.stats_measured);

        let mut stats = DvStats::default();
        stats.pixels = 16;
        stats.histogram[0] = 16;
        stats.plane_sum = [8190; 4];
        let aux = aux_from_stats(&stats, 0, 4, 4);
        assert!(aux.stats_measured);
        let histogram = aux.histogram.expect("histogram");
        assert_eq!(histogram.len(), 16);
        assert!((histogram[0] - 1.0).abs() < 1e-6);
        assert_eq!(aux.channel_means, Some([0.5, 0.5, 0.5]));
        assert_eq!(aux.wb_gains, Some([1.0, 1.0, 1.0]));
        assert!(aux
            .zone_stats
            .as_ref()
            .is_some_and(|zones| zones.len() == DvStats::ZONES * 3));
        assert!(aux.calibration_stats.is_some());
        // Every sample landed in the first bin: mean/min/max are its centre.
        let tone = aux.tone_stats.expect("tone stats");
        assert!((tone[0] - 1.0 / 32.0).abs() < 1e-6);
        assert_eq!(tone[1], tone[2]);
    }

    #[test]
    fn tone_stats_reconstruct_luma_extremes_from_the_histogram() {
        let mut fractions = [0.0f32; 16];
        fractions[0] = 0.5;
        fractions[15] = 0.5;
        let tone = tone_stats_from_histogram(&fractions);
        assert!((tone[0] - 0.5).abs() < 1e-6);
        assert!((tone[1] - 1.0 / 32.0).abs() < 1e-6);
        assert!((tone[2] - 31.0 / 32.0).abs() < 1e-6);
        // An unmeasured histogram has no distribution to report.
        assert_eq!(tone_stats_from_histogram(&[0.0; 16]), [0.0; 3]);
    }
}
