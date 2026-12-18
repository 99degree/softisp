//! Standalone Vulkan compute engine.
//!
//! This `IspEngine` bypasses MNN. The worker supplies an input AHB containing
//! opaque little-endian RAW16 words and an output AHB for packed BGRA words.
//! Both are imported as Vulkan external-memory `VkBuffer`s and remain
//! GPU-owned for the whole dispatch: no host upload and no device→host copy.

use std::sync::{Arc, Mutex};
use std::time::Instant;

use cam_types::FrameFormat;
use log::info;

use crate::controller::IspController;
use crate::direct_vulkan_plan::DirectVulkanPlan;
use crate::direct_vulkan_sys::DirectVulkanContext;
use crate::engine::{EngineFactory, IspEngine, ProcessParams};
use crate::error::{IspError, IspResult};
use crate::pipeline::types::IspFrame;
use crate::pipeline::IspBlock;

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
const DIRECT_VULKAN_MODE: crate::runtime_config::Flag = crate::runtime_config::Flag::new(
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
        crate::engine::register_engine(EngineFactory {
            name: "direct_vulkan_a",
            priority: 98,
            create_fn: Box::new(|| Box::new(DirectVulkanEngine::new())),
        });
        crate::engine::register_engine(EngineFactory {
            name: "direct_vulkan_b",
            priority: 97,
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
            "DirectVulkanEngine ready — direct vulkan profile: {} mode={} plan={:?}",
            self.profile.summary, self.profile.mode, self.plan.stages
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
                params.flags |= crate::direct_vulkan_sys::DV_FLAG_AVERAGE;
            }
            params
        };
        // Input side: the dma_buf fd whenever the device exposes it (the only
        // path that works where the AHB property query segfaults), otherwise
        // the AHB import the guarded probe approved. Output side: the slot's
        // own format decides image vs raw-byte import.
        if ahb_in && ctx.output_is_image(output.ptr) {
            if dma {
                ctx.run_ahb_fd_image_isp(input.ptr, input.len, output.ptr, &params)
                    .map_err(IspError::Pipeline)?;
            } else {
                ctx.run_ahb_image_isp(input.ptr, input.len, output.ptr, &params)
                    .map_err(IspError::Pipeline)?;
            }
        } else if dma {
            ctx.run_fd_isp(input.ptr, input.len, output.ptr, output.len, &params)
                .map_err(IspError::Pipeline)?;
        } else if ahb_in {
            ctx.run_ahb_isp(input.ptr, input.len, output.ptr, output.len, &params)
                .map_err(IspError::Pipeline)?;
        } else {
            return Err(IspError::Pipeline(format!(
                "no usable direct Vulkan AHB import path (dma_buf=0, ahb_import=0): {}",
                self.profile.summary
            )));
        }

        let mut frame = IspFrame::new_external(
            p.target_width.max(1),
            p.target_height.max(1),
            FrameFormat::Rgba8888,
        );
        frame.inference_duration_ns = t0.elapsed().as_nanos() as u64;
        frame.timestamp_ns = p.timestamp_ns;
        Ok(frame)
    }
}
