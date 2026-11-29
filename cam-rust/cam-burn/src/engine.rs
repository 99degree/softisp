//! Burn-backed ISP engine.

use std::sync::Mutex;
use std::time::Instant;

use burn::prelude::Device;
use cam_isp::controller::IspController;
use cam_isp::cpu::CpuEngine;
use cam_isp::engine::{register_engine, EngineFactory, IspEngine, ProcessParams};
use cam_isp::error::{IspError, IspResult};
use cam_isp::pipeline::{IspBlock, IspFrame};

use crate::error::BurnEngineError;
use crate::features::RectifierFeatures;
use crate::model::{IspRectifier, RectifierConfig, RectifierOutput};

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum BurnBackend {
    Cpu,
    #[cfg(feature = "vulkan")]
    Vulkan,
}

impl BurnBackend {
    pub fn id(self) -> &'static str {
        match self {
            Self::Cpu => "burn_cpu",
            #[cfg(feature = "vulkan")]
            Self::Vulkan => "burn_vulkan",
        }
    }

    fn device(self) -> Device {
        match self {
            // NdArray is the portable host fallback; Flex/CubeCL are not
            // available on every Android toolchain target.
            #[allow(deprecated)]
            Self::Cpu => Device::ndarray(),
            #[cfg(feature = "vulkan")]
            Self::Vulkan => Device::vulkan(burn::prelude::DeviceKind::default()),
        }
    }
}

pub struct BurnEngine {
    backend: BurnBackend,
    cpu: CpuEngine,
    controller: Mutex<IspController>,
    model: Option<IspRectifier>,
    loaded: bool,
}

impl BurnEngine {
    pub fn new(backend: BurnBackend) -> Self {
        Self {
            backend,
            cpu: CpuEngine::new(),
            controller: Mutex::new(IspController::new()),
            model: None,
            loaded: false,
        }
    }

    pub fn backend(&self) -> BurnBackend {
        self.backend
    }

    fn predict(&self, params: &ProcessParams<'_>) -> IspResult<RectifierOutput> {
        let model = self
            .model
            .as_ref()
            .ok_or_else(|| IspError::Config("Burn model is not built".into()))?;
        let controller = self
            .controller
            .lock()
            .map_err(|_| IspError::Config("Burn controller mutex poisoned".into()))?;
        let features = RectifierFeatures::from_frame(params, &controller);
        model.infer(&features).map_err(to_isp_error)
    }

    fn tuned_params<'a>(
        &self,
        params: &'a ProcessParams<'a>,
        predicted: &RectifierOutput,
        isp_params: &'a cam_isp::isp_params::IspParams,
    ) -> ProcessParams<'a> {
        ProcessParams {
            width: params.width,
            height: params.height,
            stride_width: params.stride_width,
            buf: params.buf,
            sensor_max: params.sensor_max,
            target_width: params.target_width,
            target_height: params.target_height,
            ccm_matrix: Some(predicted.ccm),
            tone_params: predicted.to_process_tone_params(&params.tone_params),
            bayer_gains: Some([
                predicted.wb[0],
                predicted.wb[1],
                predicted.wb[1],
                predicted.wb[2],
            ]),
            awb_gains: Some(predicted.wb),
            bayer_pattern: params.bayer_pattern,
            analog_gain: params.analog_gain,
            scene_change: params.scene_change,
            lsc_gains: params.lsc_gains,
            blc_values: params.blc_values,
            warp_grid: params.warp_grid,
            warp_shading: params.warp_shading,
            input_buffer: params.input_buffer,
            output_buffer: params.output_buffer,
            input_ahb: params.input_ahb,
            output_ahb: params.output_ahb,
            output_format: params.output_format,
            timestamp_ns: params.timestamp_ns,
            isp_params: Some(isp_params.clone()),
        }
    }

    fn update_controller(&self, frame: &IspFrame) -> IspResult<()> {
        let Some(aux) = frame.aux.as_ref() else {
            return Ok(());
        };
        let mut controller = self
            .controller
            .lock()
            .map_err(|_| IspError::Config("Burn controller mutex poisoned".into()))?;
        if let Some(means) = aux.channel_means {
            controller.update_channel_stats(&means);
        }
        if let Some(tone) = aux.tone_stats {
            controller.update_tone_stats(&tone);
        }
        if let Some(histogram) = aux.histogram.as_ref() {
            controller.update_histogram(histogram);
        }
        if let Some(zone_stats) = aux.zone_stats.as_ref() {
            controller.update_zone_stats(zone_stats);
        }
        controller.rotate_stats();
        Ok(())
    }

    fn process_frame(&self, params: &ProcessParams<'_>) -> IspResult<IspFrame> {
        if !self.loaded {
            return Err(IspError::Config("Burn engine not initialized".into()));
        }

        let started = Instant::now();
        let predicted = self.predict(params)?;
        let base_params = params
            .isp_params
            .clone()
            .unwrap_or_else(cam_isp::isp_params::IspParams::identity);
        let tuned = self.tuned_params(params, &predicted, &base_params);
        let mut frame = self.cpu.process(&tuned)?;
        frame.params = predicted.to_isp_params(&base_params);
        let elapsed = started.elapsed().as_nanos() as u64;
        frame.inference_duration_ns = elapsed;
        frame.total_duration_ns = elapsed;
        self.update_controller(&frame)?;
        Ok(frame)
    }
}

impl IspEngine for BurnEngine {
    fn backend_name(&self) -> &'static str {
        self.backend.id()
    }

    fn priority(&self) -> i32 {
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
        warp_block: Option<Box<dyn IspBlock>>,
        opset_version: i64,
    ) -> IspResult<()> {
        self.cpu
            .build(pipeline_head, aux_blocks, warp_block, opset_version)?;
        let config = RectifierConfig {
            device: self.backend.device(),
        };
        self.model = Some(IspRectifier::new(config));
        self.loaded = true;
        Ok(())
    }

    fn controller(&self) -> &Mutex<IspController> {
        &self.controller
    }

    fn process(&self, params: &ProcessParams<'_>) -> IspResult<IspFrame> {
        self.process_frame(params)
    }
}

fn to_isp_error(error: BurnEngineError) -> IspError {
    IspError::Unsupported(format!("burn engine: {error}"))
}

/// Register Burn engine factories.
///
/// Both factories are opt-in: `priority()` returns zero so `select_engine()`
/// keeps the CPU/MNN behaviour unchanged, while
/// `select_engine_by_name("burn_cpu")` resolves explicitly.
pub fn register_factories() {
    let factory = EngineFactory {
        name: BurnBackend::Cpu.id(),
        priority: 0,
        create_fn: Box::new(|| Box::new(BurnEngine::new(BurnBackend::Cpu)) as Box<dyn IspEngine>),
    };
    register_engine(factory);

    #[cfg(feature = "vulkan")]
    {
        let factory = EngineFactory {
            name: BurnBackend::Vulkan.id(),
            priority: 0,
            create_fn: Box::new(|| {
                Box::new(BurnEngine::new(BurnBackend::Vulkan)) as Box<dyn IspEngine>
            }),
        };
        register_engine(factory);
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use cam_isp::blocks::RawInputBlock;
    use cam_isp::engine::select_engine_by_name;

    fn build_engine() -> BurnEngine {
        let mut engine = BurnEngine::new(BurnBackend::Cpu);
        engine
            .build(Box::new(RawInputBlock::new()), vec![], None, 21)
            .unwrap();
        engine
    }

    #[test]
    fn burn_engine_processes_raw_frame() {
        let engine = build_engine();
        assert!(engine.is_loaded());
        assert_eq!(engine.backend_name(), "burn_cpu");
        assert_eq!(engine.priority(), 0);

        let width = 8u32;
        let height = 8u32;
        let mut raw = Vec::new();
        for y in 0..height {
            for x in 0..width {
                let value: u16 = 2000 + (x * 37 + y * 11) as u16;
                raw.extend_from_slice(&value.to_le_bytes());
            }
        }
        let frame = engine
            .process(&ProcessParams::new(width, height, &raw))
            .expect("burn engine should process a frame");
        assert_eq!(frame.width, width);
        assert_eq!(frame.height, height);
        assert!(!frame.data.is_empty());
        assert!(frame.params.wb.r.is_finite());
        assert!((1.0..=4.0).contains(&frame.params.zoom));
    }

    #[test]
    fn factories_are_named_and_opt_in() {
        register_factories();
        let engine = select_engine_by_name("burn_cpu").expect("burn_cpu factory");
        assert_eq!(engine.backend_name(), "burn_cpu");
        assert_eq!(engine.priority(), 0);
    }
}
