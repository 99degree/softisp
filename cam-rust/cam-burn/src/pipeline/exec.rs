//! Pipeline execution: model construction, per-frame run, frame input
//! assembly, display decode and the GPU input/output handoff. Split out of
//! `pipeline/mod.rs`.

use super::*;
#[cfg(feature = "wgpu")]
use burn_wgpu::wgpu;

/// Overlay runtime weights on a generated model.
///
/// `weights` is the BurnPack payload of the installed model source; `None`
/// keeps the model's embedded weights. Applying a BurnPack materializes the
/// tensors on the device, so the mapping only needs to outlive this call.
fn load_weights<M>(model: &mut M, store: Option<&mut burn_store::BurnpackStore>) -> IspResult<()>
where
    M: burn_store::ModuleSnapshot,
{
    let Some(store) = store else { return Ok(()) };
    model.load_from(store).map_err(|error| {
        IspError::Config(format!(
            "load Burn weights from the runtime artifact: {error}"
        ))
    })?;
    Ok(())
}

/// Set once the adapter turns out to have no `TIMESTAMP_QUERY`: later frames
/// skip the profile window entirely (its system-timing fallback syncs).
#[cfg(feature = "wgpu")]
static GPU_TIMING_UNSUPPORTED: std::sync::atomic::AtomicBool =
    std::sync::atomic::AtomicBool::new(false);
#[cfg(feature = "wgpu")]
static GPU_TIMING_WARNED: std::sync::Once = std::sync::Once::new();

/// An open cubecl device-timestamp window over the forward replay.
///
/// Dropping it without [`GpuProfile::finish`] abandons the window, so an error
/// inside the replay cannot leave it open (an open window costs on every
/// backend until it is ended or abandoned).
#[cfg(feature = "wgpu")]
struct GpuProfile {
    client: cubecl::client::Client,
    window: Option<cubecl::client::ProfileWindow>,
}

#[cfg(feature = "wgpu")]
impl Drop for GpuProfile {
    fn drop(&mut self) {
        if let Some(window) = self.window.take() {
            self.client.profile_abandon(window);
        }
    }
}

#[cfg(feature = "wgpu")]
impl GpuProfile {
    /// Close the window and record the device-timestamp span as `gpu_ms`.
    ///
    /// The span is the GPU execution inside `fwd_ms`; comparing the two
    /// separates a GPU-bound forward from CPU submission/queue latency. A
    /// system-timing fallback (no `TIMESTAMP_QUERY`) is discarded, not
    /// reported as a GPU span, and latches [`GPU_TIMING_UNSUPPORTED`] so later
    /// frames do not pay its sync.
    fn finish(mut self) {
        use std::sync::atomic::Ordering;

        let Some(window) = self.window.take() else {
            return;
        };
        let Ok(duration) = self.client.profile_end(window) else {
            return;
        };
        if duration.timing_method() != cubecl::profile::TimingMethod::Device {
            GPU_TIMING_UNSUPPORTED.store(true, Ordering::Relaxed);
            GPU_TIMING_WARNED.call_once(|| {
                log::info!(
                    "burn gpu_ms unavailable: adapter has no TIMESTAMP_QUERY (system timing fallback)"
                )
            });
            return;
        }
        match cubecl_environment::future::block_on(duration.resolve()) {
            Some(ticks) => telemetry::note_gpu(ticks.duration().as_nanos() as u64),
            None => GPU_TIMING_WARNED.call_once(|| {
                log::info!(
                    "burn gpu_ms unavailable: the profiling window carried no GPU measurement"
                )
            }),
        }
    }
}

/// Open a cubecl device-timestamp window on the pipeline's wgpu stream.
///
/// `None` when telemetry is off, off the wgpu backend, when the adapter lacks
/// `TIMESTAMP_QUERY` (latched after the first detection), or when the client
/// refuses a window.
#[cfg(feature = "wgpu")]
fn gpu_profile_start(device: &Device) -> Option<GpuProfile> {
    use std::sync::atomic::Ordering;

    if !telemetry::enabled() || GPU_TIMING_UNSUPPORTED.load(Ordering::Relaxed) {
        return None;
    }
    let burn_dispatch::DispatchDevice::Cube(cube) = device.as_dispatch() else {
        return None;
    };
    let client = cube.client();
    let window = client.profile_start().ok()?;
    Some(GpuProfile {
        client,
        window: Some(window),
    })
}

/// De-interleave a RAW16 frame into the Burn graph input staging planes.
///
/// `src` is the sensor bytes with `row_stride` bytes per row; `dst` is the
/// staging buffer (`height * width / 2` i32 words for the verbatim packed
/// input, twice that for the even/odd split). Returns the graph input shape.
fn stage_frame_planes(
    dst: &mut [i32],
    src: &[u8],
    row_stride: usize,
    width: usize,
    height: usize,
    verbatim: bool,
) -> [usize; 4] {
    let half_width = width / 2;
    let plane = height * half_width;
    if verbatim {
        for y in 0..height {
            let row = &src[y * row_stride..y * row_stride + width * 2];
            let index = y * half_width;
            for (x, word) in row.as_chunks::<4>().0.iter().enumerate() {
                dst[index + x] = i32::from_le_bytes(*word);
            }
        }
        [1, 1, height, half_width]
    } else {
        let (even, odd) = dst.split_at_mut(plane);
        for y in 0..height {
            let row = &src[y * row_stride..y * row_stride + width * 2];
            for (x, pixel) in row.as_chunks::<2>().0.iter().enumerate() {
                let value = i32::from(u16::from_le_bytes(*pixel));
                let index = y * half_width + x / 2;
                if x % 2 == 0 {
                    even[index] = value;
                } else {
                    odd[index] = value;
                }
            }
        }
        [1, 2, height, half_width]
    }
}

/// Batch one frame's statistics into the single tensor the reader thread
/// reads back, with the layout that describes it.
///
/// Every section is scoped to the values the host decodes (the fixed
/// `PipelineStats` field widths) before it is concatenated, so a block output
/// wider than the field it fills (padding, extra histogram bins) costs no
/// readback bytes for the excess. The layout is built from the scoped tensors,
/// so the offsets `parse_stats` decodes are exactly the batched bytes. Zone and
/// channel means are decoded in full: every zone and plane feeds the 3A update.
fn batch_stats(tensors: OutputTensors, bayer_pattern: i32) -> IspResult<(Tensor<2>, StatsLayout)> {
    let OutputTensors {
        calibration,
        zone,
        channel,
        tone,
        histogram,
    } = tensors;
    let (Some(calibration), Some(zone), Some(channel)) = (calibration, zone, channel) else {
        return Err(IspError::Config(
            "Burn pipeline mode requested statistics but the graph produced none".into(),
        ));
    };
    let calibration = scope_section(calibration, CALIBRATION_VALUES);
    let tone = tone.map(|tensor| scope_section(tensor, TONE_VALUES));
    let histogram = histogram.map(|tensor| scope_section(tensor, HISTOGRAM_BINS));
    let layout = StatsLayout::new(
        &calibration,
        &zone,
        &channel,
        tone.as_ref(),
        histogram.as_ref(),
        bayer_pattern,
    );
    let mut parts = vec![
        calibration.reshape([1, layout.cal_n]),
        channel.reshape([1, layout.channel_n]),
        zone.reshape([1, layout.zone_n]),
    ];
    if let Some(tensor) = tone {
        parts.push(tensor.reshape([1, layout.tone_n.unwrap_or(0)]));
    }
    if let Some(tensor) = histogram {
        parts.push(tensor.reshape([1, layout.histogram_n.unwrap_or(0)]));
    }
    Ok((Tensor::cat(parts, 1), layout))
}

/// Truncate a section tensor's last dimension to at most `len` elements.
fn scope_section<const D: usize>(tensor: Tensor<D>, len: usize) -> Tensor<D> {
    let dims = tensor.dims();
    let mut ranges: [std::ops::Range<usize>; D] = std::array::from_fn(|index| 0..dims[index]);
    ranges[D - 1] = 0..dims[D - 1].min(len);
    tensor.slice(ranges)
}

impl BurnPipeline {
    pub(crate) fn new(
        head: &dyn IspBlock,
        aux: &[Box<dyn IspBlock>],
        device: Device,
        opset_version: i64,
        quantize_on_gpu: bool,
        runtime_graph: bool,
    ) -> IspResult<Self> {
        if opset_version != 21 {
            return Err(IspError::Unsupported(format!(
                "Burn pipeline models are generated for opset 21, got {opset_version}"
            )));
        }
        let (kind, rotate_mode) = detect_kind(head, aux)?;
        let mut chain: Vec<&dyn IspBlock> = Vec::new();
        let mut current = Some(head);
        while let Some(block) = current {
            chain.push(block);
            current = block.next().map(|next| next.as_ref());
        }
        chain.extend(aux.iter().map(|block| block.as_ref()));
        let mode = cam_isp::contracts::derive_pipeline_mode(&chain);
        // The display block may declare a row pitch for its packed output
        // (an Android-display workaround); the per-frame AHB binding still
        // wins when it carries one.
        let display_stride = chain
            .iter()
            .find_map(|block| block.display_output_stride())
            .unwrap_or(0) as usize;
        if chain.iter().any(|block| {
            block.custom_op_types().is_some() && block.opset_mode() != BlockOpsetMode::Primitive
        }) {
            return Err(IspError::Unsupported(
                "Burn pixel pipeline requires every block to emit primitive ONNX ops; custom or MNN opsets are not supported"
                    .into(),
            ));
        }
        // A3a: the specs come from the *actual* chain, not the canonical one.
        // The app's post-CCM tail downscale (`AdaptiveDownscaleBlock`) bakes
        // its output geometry into the graph (scales initializer / fused `/hw`
        // defaults), and the runtime graph is composed from this very chain, so
        // the spec must carry the chain's own geometry; built from the canonical
        // chain (no downscale) that geometry would be unbound and the first
        // forward would fail loudly. The chain carries every block the canonical
        // one has, so the kind's declared inputs still resolve.
        let inputs = Inputs::from_blocks(&chain, kind, runtime_graph)?;
        // IR-IR runtime graph is the default execution path: compose the block
        // chain to ONNX at launch, lower it to Burn IR, and execute it. The
        // generated Rust models (`src/generated/`) are maintenance/reference
        // fallback only.
        #[cfg(feature = "burn-runtime-graph")]
        if runtime_graph {
            match RuntimeSession::from_blocks(kind, &chain, opset_version, device.clone()) {
                Ok(program) => {
                    log::info!("Burn pipeline using IR-IR runtime graph ({})", kind.label());
                    let (stats_tx, stats_rx) = std::sync::mpsc::channel();
                    return Ok(Self {
                        device,
                        inputs,
                        model: PipelineModel::Runtime(program),
                        // The IR-IR graph is composed from the actual chain and
                        // executes its RotateBlock (the Transpose/Gather steps
                        // lower to Permute/Gather), so the graph's display output
                        // is already post-rotate. Replaying the orientation in the
                        // host decode would rotate a second time and cancel the
                        // correction (the frame comes out pre-rotate). The
                        // generated-model fallback below keeps the mode because
                        // its model has no rotate.
                        rotate_mode: None,
                        frame_input_verbatim: kind.frame_input_verbatim(),
                        quantize_on_gpu,
                        stats_rx: Mutex::new(stats_rx),
                        stats_tx,
                        stats_inflight: std::sync::Arc::new(std::sync::atomic::AtomicBool::new(
                            false,
                        )),
                        #[cfg(feature = "wgpu")]
                        gpu_display: Mutex::new(None),
                        #[cfg(feature = "wgpu")]
                        gpu_input: Mutex::new(None),
                        #[cfg(feature = "wgpu")]
                        gpu_input_pending: AtomicBool::new(false),
                        #[cfg(feature = "wgpu")]
                        gpu_input_fill: Mutex::new(None),
                        #[cfg(feature = "wgpu")]
                        gpu_output: Mutex::new(None),
                        stats_stride: AtomicUsize::new(1),
                        stats_frame: AtomicUsize::new(0),
                        stats_enabled: AtomicBool::new(true),
                        frame_staging: Mutex::new(None),
                        last_prep_ns: AtomicU64::new(0),
                        last_forward_ns: AtomicU64::new(0),
                        last_decode_ns: AtomicU64::new(0),
                        last_stats_ns: AtomicU64::new(0),
                        mode,
                        display_stride,
                    });
                }
                Err(error) => {
                    // The failed session may have stored its dispatch bound
                    // before the initializer upload failed (`from_lowered`
                    // records the op count up front); the generated model runs
                    // now, so clear the stale bound rather than report a graph
                    // that never executes.
                    telemetry::reset_dispatches();
                    log::warn!(
                        "Burn runtime graph could not be built; using generated model fallback (maintenance-only): {error}"
                    );
                }
            }
        }
        #[cfg(not(feature = "burn-runtime-graph"))]
        {
            let _ = runtime_graph;
            log::warn!(
                "Burn runtime graph feature is disabled; using generated model fallback (maintenance-only)"
            );
        }
        log::warn!(
            "Burn pipeline using generated model fallback (maintenance-only, {})",
            kind.label()
        );
        let mut store = crate::model_source::payload()
            .map_err(|error| IspError::Config(format!("map the Burn model artifact: {error}")))?
            .into_store();
        let model = match kind {
            PipelineKind::Lite => {
                let mut model = pipeline_lite::Model::new(&device);
                load_weights(&mut model, store.as_mut())?;
                PipelineModel::Lite(Box::new(model))
            }
            PipelineKind::Med => {
                let mut model = pipeline_med::Model::new(&device);
                load_weights(&mut model, store.as_mut())?;
                PipelineModel::Med(Box::new(model))
            }
            PipelineKind::Heavy => {
                let mut model = pipeline_heavy::Model::new(&device);
                load_weights(&mut model, store.as_mut())?;
                PipelineModel::Heavy(Box::new(model))
            }
            PipelineKind::Fused => {
                let mut model = pipeline_fused::Model::new(&device);
                load_weights(&mut model, store.as_mut())?;
                PipelineModel::Fused(Box::new(model))
            }
            PipelineKind::FusedNoStats | PipelineKind::StatsOnly => {
                // No committed reference model was generated for these
                // non-display chains; only the IR-IR runtime graph can
                // execute them.
                return Err(IspError::Unsupported(format!(
                    "Burn {} has no generated model; it requires the IR-IR runtime graph",
                    kind.label()
                )));
            }
        };
        let (stats_tx, stats_rx) = std::sync::mpsc::channel();
        Ok(Self {
            device,
            inputs,
            model,
            rotate_mode,
            frame_input_verbatim: kind.frame_input_verbatim(),
            quantize_on_gpu,
            stats_rx: Mutex::new(stats_rx),
            stats_tx,
            stats_inflight: std::sync::Arc::new(std::sync::atomic::AtomicBool::new(false)),
            #[cfg(feature = "wgpu")]
            gpu_display: Mutex::new(None),
            #[cfg(feature = "wgpu")]
            gpu_input: Mutex::new(None),
            #[cfg(feature = "wgpu")]
            gpu_input_pending: AtomicBool::new(false),
            #[cfg(feature = "wgpu")]
            gpu_input_fill: Mutex::new(None),
            #[cfg(feature = "wgpu")]
            gpu_output: Mutex::new(None),
            stats_stride: AtomicUsize::new(1),
            stats_frame: AtomicUsize::new(0),
            stats_enabled: AtomicBool::new(true),
            frame_staging: Mutex::new(None),
            last_prep_ns: AtomicU64::new(0),
            last_forward_ns: AtomicU64::new(0),
            last_decode_ns: AtomicU64::new(0),
            last_stats_ns: AtomicU64::new(0),
            mode,
            display_stride,
        })
    }

    /// Dispatch the graph once with a synthetic frame so CubeCL compiles every
    /// kernel for this shape before the first real frame arrives.
    ///
    /// The 3A state is untouched: a throwaway controller supplies the values
    /// and the queued statistics are drained. Kernel compilation is keyed by
    /// op, dtype and shape, not by pixel values, so a zero frame compiles the
    /// same kernels a real one would.
    pub(crate) fn warm_up(&self, width: u32, height: u32) -> IspResult<()> {
        let raw = MmapVec::<u8>::zeroed(width as usize * height as usize * 2).map_err(|error| {
            IspError::Memory(format!("Burn warm-up frame mmap failed: {error}"))
        })?;
        let params = ProcessParams::new(width, height, raw.as_slice());
        let controller = Mutex::new(IspController::new());
        let _ = self.run(&params, &IspParams::identity(), &controller)?;
        // The statistics readback runs on a detached thread, so draining
        // immediately can miss the zero-frame result and let it arrive as the
        // first real frame's statistics (a bogus all-zero 3A update). Wait for
        // the in-flight readback with a bounded timeout, then drain.
        let deadline = Instant::now() + std::time::Duration::from_secs(2);
        while self.stats_inflight.load(Ordering::Acquire) && Instant::now() < deadline {
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        let _ = self.take_pending_stats()?;
        Ok(())
    }

    pub(crate) fn run(
        &self,
        params: &ProcessParams<'_>,
        isp_params: &IspParams,
        controller: &Mutex<IspController>,
    ) -> IspResult<PipelineOutput> {
        if params.input_ahb.is_some() && params.input_buffer.is_none() {
            return Err(IspError::Unsupported(
                "Burn engine cannot read an AHardwareBuffer input without a mapped input_buffer"
                    .into(),
            ));
        }
        #[cfg(not(feature = "wgpu"))]
        if params.output_ahb.is_some() && params.output_buffer.is_none() {
            return Err(IspError::Unsupported(
                "Burn engine cannot write an AHardwareBuffer output without a mapped output_buffer"
                    .into(),
            ));
        }
        if params.warp_grid.is_some() || params.warp_shading.is_some() {
            return Err(IspError::Unsupported(
                "Burn primitive pipeline graph has no WarpGrid inputs; use the GDC warp block with MNN"
                    .into(),
            ));
        }

        let prep_started = Instant::now();
        let context = self.context(params, isp_params, controller)?;
        let mut inputs = self.inputs.clone();
        // The runtime graph consumes the in-graph LSC strength scalar; the
        // generated models consume the host-built gain map instead.
        #[cfg(feature = "burn-runtime-graph")]
        let runtime_graph = matches!(self.model, PipelineModel::Runtime(_));
        #[cfg(not(feature = "burn-runtime-graph"))]
        let runtime_graph = false;
        apply_runtime_inputs(&mut inputs, &context, runtime_graph);

        let frame = self.frame_tensor(params)?;
        self.last_prep_ns
            .store(prep_started.elapsed().as_nanos() as u64, Ordering::Relaxed);
        let forward_started = Instant::now();
        #[cfg(feature = "wgpu")]
        let gpu_profile = gpu_profile_start(&self.device);
        let runtime = RuntimeInputs {
            inputs: &inputs,
            device: &self.device,
        };
        let (tensors, rgb) = match &self.model {
            PipelineModel::Lite(model) => {
                let (calibration, rgb, zone, channel) = model.forward(
                    frame,
                    runtime.f32::<4>("isp_unpack32_blc_blc_vals")?,
                    runtime.f32::<1>("isp_unpack32_blc_max_val")?,
                    runtime.f32::<4>("isp_unpack32_blc_cfa_w")?,
                    runtime.f32::<1>("isp_unpack32_blc_cfa_b")?,
                    runtime.i32::<1>("isp_unpack32_blc_mask")?,
                    runtime.i32::<1>("isp_unpack32_blc_shifts")?,
                    runtime.f32::<4>("demosaic_block_w")?,
                    runtime.f32::<1>("demosaic_block_b")?,
                    runtime.f32::<4>("ccmblock_ccm_matrix")?,
                    runtime.f32::<1>("ccmblock_ccm_bias")?,
                    runtime.scalar("ccm_block_ccm_zero")?,
                    runtime.scalar("ccm_block_ccm_one")?,
                    runtime.i32::<1>("rgb_downscale_block_sizes")?,
                    runtime.f32::<1>("tone_block_contrast")?,
                    runtime.f32::<1>("tone_block_brightness")?,
                    runtime.f32::<1>("tone_block_exposure")?,
                    runtime.scalar("tone_block_zero")?,
                    runtime.scalar("tone_block_one")?,
                    runtime.f32::<1>("tone_block_inv_gamma")?,
                    runtime.scalar("calibration_block_eps")?,
                );
                (
                    OutputTensors {
                        calibration: Some(calibration),
                        zone: Some(zone),
                        channel: Some(channel),
                        tone: None,
                        histogram: None,
                    },
                    Some(DisplayOutput::Planes(rgb)),
                )
            }
            PipelineModel::Med(model) => {
                let (calibration, rgb, zone, channel, tone_stats) = model.forward(
                    frame,
                    runtime.f32::<1>("normalize_block_max_val")?,
                    runtime.f32::<4>("cfa_block_packed_w")?,
                    runtime.f32::<1>("cfa_block_packed_b")?,
                    runtime.f32::<4>("blc_block_dpc_blc_vals")?,
                    runtime.scalar("blc_block_dpc_zero")?,
                    runtime.scalar("blc_block_dpc_one")?,
                    runtime.f32::<4>("blc_block_blc_vals")?,
                    runtime.scalar("blc_block_zero")?,
                    runtime.scalar("blc_block_one")?,
                    runtime.f32::<4>("demosaic_block_w")?,
                    runtime.f32::<1>("demosaic_block_b")?,
                    runtime.f32::<4>("ccmblock_ccm_matrix")?,
                    runtime.f32::<1>("ccmblock_ccm_bias")?,
                    runtime.scalar("ccm_block_ccm_zero")?,
                    runtime.scalar("ccm_block_ccm_one")?,
                    runtime.f32::<1>("tone_block_contrast")?,
                    runtime.f32::<1>("tone_block_brightness")?,
                    runtime.f32::<1>("tone_block_exposure")?,
                    runtime.scalar("tone_block_zero")?,
                    runtime.scalar("tone_block_one")?,
                    runtime.f32::<1>("tone_block_inv_gamma")?,
                    runtime.f32::<4>("ee_block_kernel_ee")?,
                    runtime.f32::<1>("ee_block_bias_ee")?,
                    runtime.f32::<4>("saturation_scale")?,
                    runtime.f32::<4>("tone_stats_block_luma_w")?,
                    runtime.f32::<1>("tone_stats_block_luma_b")?,
                    runtime.scalar("tone_stats_block_clip_thresh")?,
                    runtime.scalar("tone_stats_block_shadow_thresh")?,
                    runtime.scalar("calibration_block_eps")?,
                );
                (
                    OutputTensors {
                        calibration: Some(calibration),
                        zone: Some(zone),
                        channel: Some(channel),
                        tone: Some(tone_stats),
                        histogram: None,
                    },
                    Some(DisplayOutput::Planes(rgb)),
                )
            }
            PipelineModel::Heavy(model) => {
                let (calibration, rgb, zone, channel, tone_stats, histogram) = model.forward(
                    frame,
                    runtime.f32::<1>("normalize_block_max_val")?,
                    runtime.f32::<4>("cfa_block_packed_w")?,
                    runtime.f32::<1>("cfa_block_packed_b")?,
                    runtime.f32::<4>("blc_block_dpc_blc_vals")?,
                    runtime.scalar("blc_block_dpc_zero")?,
                    runtime.scalar("blc_block_dpc_one")?,
                    runtime.f32::<4>("blc_block_blc_vals")?,
                    runtime.scalar("blc_block_zero")?,
                    runtime.scalar("blc_block_one")?,
                    runtime.f32::<4>("vignetting_lsc_gain_map")?,
                    runtime.f32::<4>("demosaic_block_w")?,
                    runtime.f32::<1>("demosaic_block_b")?,
                    runtime.f32::<4>("ccmblock_ccm_matrix")?,
                    runtime.f32::<1>("ccmblock_ccm_bias")?,
                    runtime.scalar("ccm_block_ccm_zero")?,
                    runtime.scalar("ccm_block_ccm_one")?,
                    runtime.f32::<1>("tone_block_contrast")?,
                    runtime.f32::<1>("tone_block_brightness")?,
                    runtime.f32::<1>("tone_block_exposure")?,
                    runtime.scalar("tone_block_zero")?,
                    runtime.scalar("tone_block_one")?,
                    runtime.f32::<1>("tone_block_inv_gamma")?,
                    runtime.f32::<4>("fcs_block_gain")?,
                    runtime.f32::<4>("fcs_block_bias")?,
                    runtime.f32::<1>("ldci_block_strength")?,
                    runtime.f32::<4>("ee_block_kernel_ee")?,
                    runtime.f32::<1>("ee_block_bias_ee")?,
                    runtime.f32::<1>("sharpen_strength")?,
                    runtime.f32::<4>("tone_stats_block_luma_w")?,
                    runtime.f32::<1>("tone_stats_block_luma_b")?,
                    runtime.scalar("tone_stats_block_clip_thresh")?,
                    runtime.scalar("tone_stats_block_shadow_thresh")?,
                    runtime.f32::<4>("coarse_histogram_block_luma_w")?,
                    runtime.f32::<1>("coarse_histogram_block_luma_b")?,
                    runtime.scalar("coarse_histogram_block_e1")?,
                    runtime.scalar("coarse_histogram_block_e2")?,
                    runtime.scalar("coarse_histogram_block_e3")?,
                    runtime.scalar("coarse_histogram_block_e4")?,
                    runtime.scalar("coarse_histogram_block_e5")?,
                    runtime.scalar("coarse_histogram_block_e6")?,
                    runtime.scalar("coarse_histogram_block_e7")?,
                    runtime.scalar("coarse_histogram_block_e8")?,
                    runtime.scalar("coarse_histogram_block_e9")?,
                    runtime.scalar("coarse_histogram_block_e10")?,
                    runtime.scalar("coarse_histogram_block_e11")?,
                    runtime.scalar("coarse_histogram_block_e12")?,
                    runtime.scalar("coarse_histogram_block_e13")?,
                    runtime.scalar("coarse_histogram_block_e14")?,
                    runtime.scalar("coarse_histogram_block_e15")?,
                    runtime.scalar("calibration_block_eps")?,
                );
                (
                    OutputTensors {
                        calibration: Some(calibration),
                        zone: Some(zone),
                        channel: Some(channel),
                        tone: Some(tone_stats),
                        histogram: Some(histogram),
                    },
                    Some(DisplayOutput::Planes(rgb)),
                )
            }
            #[cfg(feature = "burn-runtime-graph")]
            PipelineModel::Runtime(program) => program.run(frame, &inputs)?,
            PipelineModel::Fused(model) => {
                let (calibration, rgb, zone, channel, tone_stats, histogram) = model.forward(
                    frame,
                    runtime.f32::<4>("isp_unpack32_blc_blc_vals")?,
                    runtime.f32::<1>("isp_unpack32_blc_max_val")?,
                    runtime.f32::<4>("isp_unpack32_blc_cfa_w")?,
                    runtime.f32::<1>("isp_unpack32_blc_cfa_b")?,
                    runtime.f32::<4>("vignetting_lsc_gain_map")?,
                    runtime.f32::<4>("demosaicccmblock_w")?,
                    runtime.f32::<1>("demosaicccmblock_b")?,
                    runtime.scalar("demosaic_ccm_block_zero")?,
                    runtime.scalar("demosaic_ccm_block_one")?,
                    runtime.f32::<1>("tone_block_contrast")?,
                    runtime.f32::<1>("tone_block_brightness")?,
                    runtime.f32::<1>("tone_block_exposure")?,
                    runtime.scalar("tone_block_zero")?,
                    runtime.scalar("tone_block_one")?,
                    runtime.f32::<1>("tone_block_inv_gamma")?,
                    runtime.f32::<4>("ee_block_kernel_ee")?,
                    runtime.f32::<1>("ee_block_bias_ee")?,
                    runtime.f32::<4>("saturation_scale")?,
                    runtime.f32::<4>("tone_stats_block_luma_w")?,
                    runtime.f32::<1>("tone_stats_block_luma_b")?,
                    runtime.scalar("tone_stats_block_clip_thresh")?,
                    runtime.scalar("tone_stats_block_shadow_thresh")?,
                    runtime.f32::<4>("coarse_histogram_block_luma_w")?,
                    runtime.f32::<1>("coarse_histogram_block_luma_b")?,
                    runtime.scalar("coarse_histogram_block_e1")?,
                    runtime.scalar("coarse_histogram_block_e2")?,
                    runtime.scalar("coarse_histogram_block_e3")?,
                    runtime.scalar("coarse_histogram_block_e4")?,
                    runtime.scalar("coarse_histogram_block_e5")?,
                    runtime.scalar("coarse_histogram_block_e6")?,
                    runtime.scalar("coarse_histogram_block_e7")?,
                    runtime.scalar("coarse_histogram_block_e8")?,
                    runtime.scalar("coarse_histogram_block_e9")?,
                    runtime.scalar("coarse_histogram_block_e10")?,
                    runtime.scalar("coarse_histogram_block_e11")?,
                    runtime.scalar("coarse_histogram_block_e12")?,
                    runtime.scalar("coarse_histogram_block_e13")?,
                    runtime.scalar("coarse_histogram_block_e14")?,
                    runtime.scalar("coarse_histogram_block_e15")?,
                    runtime.scalar("calibration_block_eps")?,
                );
                (
                    OutputTensors {
                        calibration: Some(calibration),
                        zone: Some(zone),
                        channel: Some(channel),
                        tone: Some(tone_stats),
                        histogram: Some(histogram),
                    },
                    Some(DisplayOutput::Planes(rgb)),
                )
            }
        };

        let forward_ns = forward_started.elapsed().as_nanos() as u64;
        self.last_forward_ns.store(forward_ns, Ordering::Relaxed);
        // The forward wall bridges into the telemetry `fwd_ms` (the phase-1
        // submit proxy, together with the `cube.client.flush()` wall).
        telemetry::note_forward(forward_ns);
        // Close the device-timestamp window after the wall is captured: the
        // resolve waits for the GPU readback, which is the `gpu_ms` span, not
        // part of `fwd_ms`.
        #[cfg(feature = "wgpu")]
        if let Some(profile) = gpu_profile {
            profile.finish();
        }
        let decode_started = Instant::now();
        let output = self.decode(tensors, rgb, params);
        self.last_decode_ns.store(
            decode_started.elapsed().as_nanos() as u64,
            Ordering::Relaxed,
        );
        output
    }

    /// Phase timings recorded by the last [`Self::run`] call, in order:
    /// prep (context + input clone + frame deinterleave/upload), forward
    /// (GPU dispatch + runtime tensor uploads), decode (display readback +
    /// copy), and the deferred statistics readback resolved by
    /// [`Self::take_pending_stats`] at the start of the next frame.
    pub(crate) fn last_phase_ns(&self) -> [u64; 4] {
        [
            self.last_prep_ns.load(Ordering::Relaxed),
            self.last_forward_ns.load(Ordering::Relaxed),
            self.last_decode_ns.load(Ordering::Relaxed),
            self.last_stats_ns.load(Ordering::Relaxed),
        ]
    }

    /// Set the statistics readback cadence (`1` = every frame).
    pub(crate) fn set_stats_stride(&self, stride: usize) {
        self.stats_stride.store(stride.max(1), Ordering::Relaxed);
    }

    /// Whether to read the statistics back to the host at all.
    ///
    /// Engine B of the ping-pong pair consumes the shared controller's state
    /// instead of feeding it, so its stats readback is pure overhead: the
    /// graph still computes the stats outputs, only the `cat` + reader thread
    /// are skipped. The display path is unaffected.
    pub(crate) fn set_stats_enabled(&self, enabled: bool) {
        self.stats_enabled.store(enabled, Ordering::Relaxed);
    }

    /// Drain the statistics parsed by background reader threads.
    ///
    /// Non-blocking: returns the newest result available, or `None` when no
    /// readback finished since the last call. `process_frame` calls it at the
    /// start of each frame.
    pub(crate) fn take_pending_stats(&self) -> IspResult<Option<PipelineStats>> {
        let started = Instant::now();
        let mut latest = None;
        {
            let rx = self
                .stats_rx
                .lock()
                .map_err(|_| IspError::Config("Burn stats channel mutex poisoned".into()))?;
            while let Ok(stats) = rx.try_recv() {
                latest = Some(stats);
            }
        }
        self.last_stats_ns
            .store(started.elapsed().as_nanos() as u64, Ordering::Relaxed);
        Ok(latest)
    }

    /// Take the display tensor staged for the caller's AHB pack pass.
    ///
    /// The guard keeps the tensor's GPU allocation bound until it is dropped;
    /// the caller must finish reading the buffer first.
    #[cfg(feature = "wgpu")]
    pub(crate) fn take_gpu_display(&self) -> Option<GpuDisplay> {
        self.gpu_display
            .lock()
            .ok()
            .and_then(|mut slot| slot.take())
    }

    /// Attach the wgpu runtime behind the Burn device, enabling the AHB image
    /// output. Called once by the engine build with the shared setup; without
    /// it the output stays on the host path.
    #[cfg(feature = "wgpu")]
    pub(crate) fn set_wgpu_setup(&self, setup: burn_wgpu::WgpuSetup, tag: usize) {
        if let Ok(mut output) = self.gpu_output.lock() {
            *output = Some(GpuOutput::new(setup, tag));
        }
    }

    /// Wait for every display pack this engine submitted but has not waited
    /// on yet (the image path's deferred pack waits): teardown, the end of a
    /// bench loop, a retiring slot. No-op without a wgpu setup.
    #[cfg(feature = "wgpu")]
    pub(crate) fn flush_pending_display(&self) {
        if let Ok(output) = self.gpu_output.lock() {
            if let Some(output) = output.as_ref() {
                output.flush_pending();
            }
        }
    }

    /// The newest submitted-but-unwaited display pack (the frame just
    /// processed, when it took the deferred image path), for the frame's
    /// consumer to wait at its acquire point. `None` without a wgpu setup or
    /// when every pack was already waited.
    #[cfg(feature = "wgpu")]
    pub(crate) fn display_completion(
        &self,
    ) -> Option<std::sync::Arc<dyn cam_isp::engine::DisplayCompletion>> {
        self.gpu_output.lock().ok().and_then(|output| {
            output
                .as_ref()
                .and_then(crate::ahb_image::GpuOutput::completion)
        })
    }

    /// Stage the display tensor for the AHB pack pass instead of reading it back.
    #[cfg(feature = "wgpu")]
    fn stage_gpu_display(&self, tensor: Tensor<4>) -> IspResult<DecodedDisplay> {
        let dims = tensor.dims();
        if dims.len() != 4 || dims[0] != 1 || dims[1] != 3 {
            return Err(IspError::Unsupported(format!(
                "Burn RGB pipeline output has unexpected shape {dims:?}; expected [1,3,H,W]"
            )));
        }
        // The surface and AHB-pack shaders index the planes as tightly packed
        // NCHW rows. The logical shape is NCHW, but cubecl may keep a permuted
        // physical layout (channels last after a convolution), and an
        // elementwise op preserves it. Merging C and H into one axis is a view
        // in the canonical layout and a copy otherwise, so this reshape pair
        // materializes the buffer in logical NCHW order exactly when needed.
        let [_, _, height, width] = dims;
        // Sub-phase telemetry: the reshape pair alone (`decode_stage_reshape_ms`)
        // vs the buffer resolve + slot store (`decode_stage_buffer_ms`), both
        // nesting inside `decode()`'s `decode_stage_ms`. The fusion backend
        // defers the materializing copy to the resolve/flush inside
        // `wgpu_tensor_buffer`, so a near-zero reshape column with a large
        // buffer column means the wall is the resolve, not the reshape calls.
        let reshape = telemetry::bracket();
        let tensor = tensor
            .reshape([3 * height, width])
            .reshape([1, 3, height, width]);
        if let Some(start) = reshape {
            telemetry::note_decode_stage_reshape(start.elapsed().as_nanos() as u64);
        }
        let buffer_started = telemetry::bracket();
        let buffer = crate::wgpu_output::wgpu_tensor_buffer(tensor.clone()).ok_or_else(|| {
            IspError::Unsupported(
                "Burn display tensor is not on the wgpu backend; cannot share it with the AHB output"
                    .into(),
            )
        })?;
        let mut slot = self
            .gpu_display
            .lock()
            .map_err(|_| IspError::Config("Burn GPU display mutex poisoned".into()))?;
        *slot = Some(GpuDisplay {
            _tensor: tensor,
            buffer,
            width: width as u32,
            height: height as u32,
            rotate: self.rotate_mode.unwrap_or(0),
        });
        // The buffer column spans the resolve (which drains the fusion stream)
        // and this slot store: together they are the "give the caller a
        // shareable buffer" half of the stage branch.
        if let Some(start) = buffer_started {
            telemetry::note_decode_stage_buffer(start.elapsed().as_nanos() as u64);
        }
        // The display tensor stays on the GPU: zero readback bytes this frame,
        // flagged so the timing line stays comparable across display paths.
        telemetry::note_gpu_display();
        Ok((FrameBytes::default(), None, width, height, None))
    }

    /// Stage the next input on the GPU and return the wgpu buffer to fill.
    ///
    /// The returned buffer belongs to a persistent i32 tensor that the next
    /// [`Self::run`] uses as its frame input instead of reading
    /// `ProcessParams::input_buffer`. LITE's gpu_split head stages the packed
    /// INT32 `[1, 1, H, W/2]` verbatim (one i32 word holds two adjacent u16
    /// pixels, same byte count as the RAW16 source); MED/HEAVY/FUSED keep the
    /// host-split `[1, 2, H, W/2]` even/odd planes. The caller fills it with a
    /// compute pass before calling `run`.
    #[cfg(feature = "wgpu")]
    pub(crate) fn begin_gpu_input(
        &self,
        width: u32,
        height: u32,
    ) -> IspResult<crate::wgpu_output::WgpuTensorBuffer> {
        if width == 0 || height == 0 || !width.is_multiple_of(2) {
            return Err(IspError::Unsupported(format!(
                "Burn GPU input needs even, non-zero dimensions; got {width}x{height}"
            )));
        }
        let mut slot = self
            .gpu_input
            .lock()
            .map_err(|_| IspError::Config("Burn GPU input mutex poisoned".into()))?;
        let matches = slot
            .as_ref()
            .is_some_and(|input| input.width == width && input.height == height);
        if !matches {
            let shape = if self.frame_input_verbatim() {
                // LITE's gpu_split head: `[1, 1, H, W/2]` INT32 verbatim. One
                // i32 word holds two adjacent u16 pixels; same byte count as
                // the RAW16 source, no split.
                [1, 1, height as usize, (width / 2) as usize]
            } else {
                // MED/HEAVY/FUSED: `[1, 2, H, W/2]` INT32, plane 0 = even
                // columns, plane 1 = odd columns.
                [1, 2, height as usize, (width / 2) as usize]
            };
            let tensor = Tensor::<4, Int>::zeros(shape, &self.device);
            // Materialise the allocation now: a fill left queued behind the
            // caller's pass would run after it and overwrite the frame. The
            // readback is a blocking sync point (only on the first frame /
            // resolution change; later frames reuse the staged tensor).
            let materialize = telemetry::bracket();
            let _ = tensor.clone().into_data();
            if let Some(start) = materialize {
                telemetry::note_wait(start.elapsed().as_nanos() as u64);
                telemetry::note_readback(shape.iter().product::<usize>() as u64 * 4);
            }
            *slot = Some(GpuInput {
                tensor,
                width,
                height,
            });
        }
        let buffer = crate::wgpu_output::wgpu_tensor_buffer_int(
            slot.as_ref().expect("input slot set above").tensor.clone(),
        )
        .ok_or_else(|| {
            IspError::Unsupported(
                "Burn input tensor is not on the wgpu backend; cannot fill it from the camera AHB"
                    .into(),
            )
        })?;
        self.gpu_input_pending.store(true, Ordering::Relaxed);
        Ok(buffer)
    }

    /// Abandon a staged GPU input because the caller's pass failed.
    #[cfg(feature = "wgpu")]
    pub(crate) fn cancel_gpu_input(&self) {
        self.gpu_input_pending.store(false, Ordering::Relaxed);
    }

    /// Import the camera AHB and fill the staged input tensor on the GPU.
    ///
    /// The import, the fill pass (verbatim or de-interleaved, decided by the
    /// head) and the GPU wait all happen here; the next [`Self::run`] consumes
    /// the staged tensor. On any failure the staged input is abandoned so the
    /// next run falls back to the host input.
    #[cfg(feature = "wgpu")]
    pub(crate) fn fill_gpu_input(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        input: crate::wgpu_input::AhbInput,
    ) -> Result<(), String> {
        let crate::wgpu_input::AhbInput {
            ahb,
            len,
            width,
            height,
            row_stride,
        } = input;
        // SAFETY: the caller keeps the AHB alive for the whole call, and the
        // imported buffer is dropped before returning.
        let src = unsafe { crate::wgpu_ahb::import_ahb_buffer(device, ahb, len as u64) }?;
        let dst = self
            .begin_gpu_input(width, height)
            .map_err(|error| error.to_string())?;
        let result = {
            let verbatim = self.frame_input_verbatim();
            let mut slot = self
                .gpu_input_fill
                .lock()
                .map_err(|_| "Burn GPU input fill mutex poisoned")?;
            if slot.as_ref().is_none_or(|(cached, _)| *cached != verbatim) {
                *slot = Some((
                    verbatim,
                    crate::wgpu_input::GpuInputFill::new(device, verbatim),
                ));
            }
            let (_, fill) = slot.as_ref().expect("fill set above");
            // The tensor keeps the allocation; this clone is only the handle
            // the pass binds, so reclaim and drop it after the pass.
            // SAFETY: `wgpu_tensor_buffer_int` handed over exactly one boxed
            // buffer clone.
            let dst_buffer = unsafe { *Box::from_raw(dst.raw as usize as *mut wgpu::Buffer) };
            fill.fill(
                device,
                queue,
                &src,
                len as u64,
                &dst_buffer,
                dst.offset,
                dst.size,
                width,
                height,
                row_stride,
            )
        };
        if result.is_err() {
            self.cancel_gpu_input();
        }
        result
    }

    /// Whether this pipeline's frame input is the packed INT32 `[1,1,H,W/2]`
    /// verbatim boundary (LITE's gpu_split head) rather than the host-split
    /// `[1,2,H,W/2]` even/odd planes. Drives the GPU-input fill choice
    /// (verbatim row copy vs. de-interleave) and the frame-staging shape.
    pub fn frame_input_verbatim(&self) -> bool {
        self.frame_input_verbatim
    }

    pub(super) fn context(
        &self,
        params: &ProcessParams<'_>,
        isp_params: &IspParams,
        controller: &Mutex<IspController>,
    ) -> IspResult<RuntimeContext> {
        let (ctrl_ccm, ctrl_awb, exposure, lsc_strength, ae, means) = {
            let state = controller.lock().map_err(|_| {
                IspError::Config("Burn controller mutex poisoned while feeding tensors".into())
            })?;
            (
                state.get_ccm(),
                state.get_awb_gains(),
                state.get_effective_exposure_gain(),
                state.get_lsc_strength(),
                (
                    state.exposure_gain,
                    state.hist_constrained_gain,
                    state.highlight_ratio,
                    state.avg_lum_mean,
                ),
                state.prev_channel_means.unwrap_or([0.0; 3]),
            )
        };
        let awb = params.awb_gains.unwrap_or(ctrl_awb);
        let bayer = params
            .bayer_gains
            .unwrap_or_else(|| gains_by_plane(&awb, params.bayer_pattern));
        let ccm = params.ccm_matrix.unwrap_or(ctrl_ccm);
        // Applied per-frame parameters (exposure/tone/CCM/WB) are the
        // diagnosis channel for colour divergence on device, where debug
        // logging is off: emit them at info for the first frames and then
        // every 10th, keep the full cadence at debug.
        static CONTEXT_LOG_SEQ: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
        let seq = CONTEXT_LOG_SEQ.fetch_add(1, std::sync::atomic::Ordering::Relaxed);
        if seq < 3 || seq.is_multiple_of(10) {
            log::info!(
                "burn context: exposure={:.4} ae=[gain {:.2} hist {:.2} hl {:.3} lum {:.3}] tone=[c={:.4} b={:.4} g={:.4}] ccm=[{:.4},{:.4},{:.4} | \
                 {:.4},{:.4},{:.4} | {:.4},{:.4},{:.4}] rowsums=[{:.3},{:.3},{:.3}] \
                 bayer=[{:.3},{:.3},{:.3},{:.3}] means=[{:.4},{:.4},{:.4}] sensor_max={:.1}",
                exposure,
                ae.0,
                ae.1,
                ae.2,
                ae.3,
                isp_params.tone.contrast,
                isp_params.tone.brightness,
                isp_params.tone.gamma,
                ccm[0],
                ccm[1],
                ccm[2],
                ccm[3],
                ccm[4],
                ccm[5],
                ccm[6],
                ccm[7],
                ccm[8],
                ccm[0] + ccm[1] + ccm[2],
                ccm[3] + ccm[4] + ccm[5],
                ccm[6] + ccm[7] + ccm[8],
                params.bayer_gains.unwrap_or([1.0; 4])[0],
                params.bayer_gains.unwrap_or([1.0; 4])[1],
                params.bayer_gains.unwrap_or([1.0; 4])[2],
                params.bayer_gains.unwrap_or([1.0; 4])[3],
                means[0],
                means[1],
                means[2],
                params.sensor_max,
            );
        } else {
            log::debug!(
                "burn context: exposure={:.4} ae=[gain {:.2} hist {:.2} hl {:.3} lum {:.3}] tone=[c={:.4} b={:.4} g={:.4}] ccm=[{:.4},{:.4},{:.4} | \
                 {:.4},{:.4},{:.4} | {:.4},{:.4},{:.4}] rowsums=[{:.3},{:.3},{:.3}] \
                 bayer=[{:.3},{:.3},{:.3},{:.3}] means=[{:.4},{:.4},{:.4}] sensor_max={:.1}",
                exposure,
                ae.0,
                ae.1,
                ae.2,
                ae.3,
                isp_params.tone.contrast,
                isp_params.tone.brightness,
                isp_params.tone.gamma,
                ccm[0],
                ccm[1],
                ccm[2],
                ccm[3],
                ccm[4],
                ccm[5],
                ccm[6],
                ccm[7],
                ccm[8],
                ccm[0] + ccm[1] + ccm[2],
                ccm[3] + ccm[4] + ccm[5],
                ccm[6] + ccm[7] + ccm[8],
                params.bayer_gains.unwrap_or([1.0; 4])[0],
                params.bayer_gains.unwrap_or([1.0; 4])[1],
                params.bayer_gains.unwrap_or([1.0; 4])[2],
                params.bayer_gains.unwrap_or([1.0; 4])[3],
                means[0],
                means[1],
                means[2],
                params.sensor_max,
            );
        }
        Ok(RuntimeContext {
            bayer_pattern: params.bayer_pattern,
            sensor_max: params.sensor_max,
            blc_values: params.blc_values,
            width: params.width,
            height: params.height,
            isp_tone: isp_params.tone.clone(),
            isp_saturation: isp_params.saturation.factor,
            isp_sharpen: isp_params.sharpen.amount,
            bayer,
            ccm,
            exposure,
            lsc_strength,
            ldci_strength: isp_params.sharpen.radius.max(0.1),
        })
    }

    pub(super) fn frame_tensor(&self, params: &ProcessParams<'_>) -> IspResult<Tensor<4, Int>> {
        // The app filled the persistent input tensor from the camera AHB on
        // the GPU; use it instead of de-interleaving and uploading the host
        // mapping (or the captured bytes).
        #[cfg(feature = "wgpu")]
        if self.gpu_input_pending.swap(false, Ordering::Relaxed) {
            if let Ok(slot) = self.gpu_input.lock() {
                if let Some(input) = slot.as_ref() {
                    // The app filled the persistent tensor on the GPU: no host
                    // upload this frame, flagged so the timing line stays
                    // comparable across input paths.
                    telemetry::note_gpu_input();
                    return Ok(input.tensor.clone());
                }
            }
        }
        if params.width == 0 || params.height == 0 || !params.width.is_multiple_of(2) {
            return Err(IspError::Unsupported(format!(
                "Burn pipeline needs even, non-zero frame dimensions; got {}x{}",
                params.width, params.height
            )));
        }
        let width = params.width as usize;
        let height = params.height as usize;
        // A locked AHB (or any caller-supplied mapping) carries its own byte
        // row stride; the packed host slice stays on `stride_width`.
        let (bytes, row_bytes) = if let Some((ptr, len)) = params.input_buffer {
            let row_bytes = (params.input_row_stride as usize).max(width * 2);
            let needed = row_bytes.saturating_mul(height);
            if ptr.is_null() || len < needed {
                return Err(IspError::Unsupported(format!(
                    "Burn input_buffer is {len} bytes (needs {needed})"
                )));
            }
            (
                unsafe { std::slice::from_raw_parts(ptr, needed) },
                row_bytes,
            )
        } else {
            let row_bytes = params.stride_width.max(params.width) as usize * 2;
            let needed = row_bytes.saturating_mul(height);
            if params.buf.len() < needed {
                return Err(IspError::Unsupported(format!(
                    "Burn frame buffer is {} bytes (needs {needed})",
                    params.buf.len()
                )));
            }
            (&params.buf[..needed], row_bytes)
        };

        let half_width = width / 2;
        let plane = height * half_width;
        // LITE's gpu_split head stages the packed INT32 `[1, 1, H, W/2]`
        // verbatim: each i32 word already holds two adjacent u16 pixels
        // little-endian, so the raw bytes are reinterpreted as i32 row-major
        // — same byte count as the RAW16 source, no even/odd split, no
        // widening pass. MED/HEAVY/FUSED keep the host-split `[1, 2, H, W/2]`
        // even/odd planes. The shape must agree with the persistent GPU-input
        // tensor staged by `begin_gpu_input` (same `frame_input_verbatim`
        // branch).
        let verbatim = self.frame_input_verbatim();
        let (elements, shape) = if verbatim {
            (plane, [1, 1, height, half_width])
        } else {
            (plane * 2, [1, 2, height, half_width])
        };
        let shared = self.stage_frame(elements, shape, |dst| {
            stage_frame_planes(dst, bytes, row_bytes, width, height, verbatim);
        })?;
        let data = TensorData::try_from_bytes(shared, shape, burn::tensor::DType::I32).map_err(
            |error| {
                IspError::Memory(format!(
                    "Burn frame staging bytes do not match the plane shape: {error}"
                ))
            },
        )?;
        // The frame-tensor host upload: i32 staging planes, 4 B/element.
        telemetry::note_upload(data.num_elements() as u64 * 4);
        Ok(Tensor::from_data(data, &self.device))
    }

    /// Fill the reusable frame staging mapping and hand it to Burn.
    ///
    /// The mapping is kept across frames and refilled in place, but only when
    /// no other handle references it: the previous frame's upload may still
    /// read it, so [`SharedMmapVec::try_as_mut_slice`] is the guard. A shape
    /// change (or an upload still in flight) allocates a fresh mapping and
    /// replaces the slot; the in-flight owner keeps the old one alive.
    fn stage_frame(
        &self,
        elements: usize,
        shape: [usize; 4],
        fill: impl FnOnce(&mut [i32]),
    ) -> IspResult<burn::tensor::Bytes> {
        let mut slot = self
            .frame_staging
            .lock()
            .map_err(|_| IspError::Config("Burn frame staging mutex poisoned".into()))?;
        let mut staged = slot.take().filter(|staged| staged.shape == shape);
        let reusable = staged
            .as_mut()
            .and_then(|staged| staged.mapping.try_as_mut_slice())
            .is_some();
        if !reusable {
            let mapping = MmapVec::<i32>::zeroed(elements)
                .map_err(|error| {
                    IspError::Memory(format!("Burn frame staging mmap failed: {error}"))
                })?
                .into_shared();
            staged = Some(FrameStaging { mapping, shape });
        }
        let dst = staged
            .as_mut()
            .and_then(|staged| staged.mapping.try_as_mut_slice())
            .expect("a fresh or reusable mapping is writable");
        fill(dst);
        let shared = staged
            .as_ref()
            .expect("staged above")
            .mapping
            .clone()
            .into_bytes();
        *slot = staged;
        Ok(burn::tensor::Bytes::from_shared(
            shared,
            burn::tensor::AllocationProperty::Other,
        ))
    }

    fn decode(
        &self,
        tensors: OutputTensors,
        rgb: Option<DisplayOutput>,
        params: &ProcessParams<'_>,
    ) -> IspResult<PipelineOutput> {
        // Decode the display tensor first: it is the frame the presenter
        // needs, and it must not sit behind any statistics work in the queue.
        // When the caller mapped an output buffer (the locked AHB window), the
        // u8 pack writes straight into it instead of allocating a host Vec.
        let output_slice = params.output_buffer.and_then(|(ptr, len)| {
            if ptr.is_null() || len == 0 {
                None
            } else {
                // SAFETY: the caller owns and keeps `output_buffer` alive for
                // the returned frame's lifetime (same contract as MNN).
                Some(unsafe { std::slice::from_raw_parts_mut(ptr, len) })
            }
        });
        // GPU display handoff: the caller imported the output AHB on this
        // device and asked for the raw display tensor instead of a readback.
        // Keep the tensor alive (allocation bound) until its pack pass ran.
        // StatsOnly has no display tensor to decode — the stats readback below
        // is the point of the frame, and `IspFrame.data` is empty, never pixels
        // (the same contract as tract's StatsOnly branch).
        let want_display = self.mode != cam_isp::contracts::PipelineMode::StatsOnly;
        // The runtime graph reports the display tensor only when the kind has
        // one (`rgb_output_index`); the generated models always do. A display
        // decode without a tensor would be a wiring bug, not a blank frame.
        let rgb = match (want_display, rgb) {
            (true, Some(rgb)) => Some(rgb),
            (true, None) => {
                return Err(IspError::Config(
                    "Burn display decode requested but the graph produced no display output".into(),
                ))
            }
            (false, _) => None,
        };
        // Split the display tensor by layout: only 3-plane float RGB can go
        // through the AHB image render pass or the staged pack (both shaders
        // read three f32 planes); the packed word goes straight to its writer.
        let (planes, words) = match rgb {
            Some(DisplayOutput::Planes(tensor)) => (Some(tensor), None),
            Some(DisplayOutput::Words(words)) => (None, Some(words)),
            None => (None, None),
        };
        //
        // Image-shaped AHBs take the engine's own render pass below instead:
        // the storage-buffer pack path needs a data-buffer AHB, while a
        // display image is written through a `VkImage` render target.
        #[cfg(feature = "wgpu")]
        let image_slot = params
            .output_ahb
            .is_some_and(|ahb| ahb.width != 0 && ahb.height != 0);
        #[cfg(feature = "wgpu")]
        let mut gpu_image: Option<(u32, u32)> = None;
        #[cfg(feature = "wgpu")]
        let mut gpu_image_external: Option<ExternalBuffer> = None;
        #[cfg(feature = "wgpu")]
        if want_display
            && params.output_buffer.is_none()
            && matches!(
                params.output_format,
                OutputFormat::PackedRgb | OutputFormat::FloatRgb
            )
            && params.output_ahb.is_some()
        {
            // `Planes` (Float4) goes through `write_display` with rotation;
            // `Words` (INT32 packed RGBA8888) is already oriented by the graph
            // and goes through `write_display_int` with a straight copy.
            let rotate = self.rotate_mode.unwrap_or(0);
            // Sub-phase telemetry: the whole image-write branch (import check,
            // encoder, submit, scoped poll) lands in `decode_image_ms`.
            let image = telemetry::bracket();
            if let Some(binding) = params.output_ahb {
                let written = match self.gpu_output.lock() {
                    Ok(output) => match (output.as_ref(), planes.clone(), words.clone()) {
                        (Some(output), Some(planes), None) => {
                            Some(output.write_display(planes, binding, rotate))
                        }
                        (Some(output), None, Some(words)) => {
                            Some(output.write_display_int(words.clone(), binding))
                        }
                        (Some(_), None, None) => None,
                        // Both set should not happen, but if it does prefer Planes.
                        (Some(output), Some(planes), Some(_)) => {
                            Some(output.write_display(planes, binding, rotate))
                        }
                        (None, _, _) => {
                            static NO_SETUP: std::sync::OnceLock<()> = std::sync::OnceLock::new();
                            if NO_SETUP.set(()).is_ok() {
                                log::warn!(
                                    "burn: output AHB image path unavailable: the engine has no \
                                     wgpu setup; using the host decode"
                                );
                            }
                            None
                        }
                    },
                    Err(_) => None,
                };
                match written {
                    Some(Ok(Some(extent))) => {
                        gpu_image = Some(extent);
                        gpu_image_external = Some(ExternalBuffer {
                            ptr: binding.ptr.cast::<u8>(),
                            len: extent.0 as usize * extent.1 as usize * 4,
                        });
                        // The image path wrote the display tensor into the AHB on
                        // the GPU with zero host readback, same as the stage path
                        // (exec.rs:682): flag it so `gpu_display` is accurate for
                        // both image-path variants.
                        telemetry::note_gpu_display();
                    }
                    Some(Ok(None)) => {}
                    Some(Err(error)) => {
                        // First failure only: a persistently failing import
                        // would otherwise rotate the log every frame.
                        static FAILED_LOGGED: std::sync::OnceLock<()> = std::sync::OnceLock::new();
                        if FAILED_LOGGED.set(()).is_ok() {
                            log::warn!(
                                "burn: GPU AHB output failed: {error}; using the host decode"
                            )
                        }
                    }
                    None => {}
                }
            }
            if let Some(start) = image {
                telemetry::note_decode_image(start.elapsed().as_nanos() as u64);
            }
        }
        #[cfg(feature = "wgpu")]
        let gpu_output = if want_display
            && gpu_image.is_none()
            && !image_slot
            && params.output_ahb.is_some()
            && params.output_buffer.is_none()
            && params.output_format == OutputFormat::FloatRgb
        {
            // Sub-phase telemetry: the stage branch (reshape pair + the
            // `wgpu_tensor_buffer` flush) lands in `decode_stage_ms`.
            let stage = telemetry::bracket();
            let staged = match planes.clone() {
                Some(planes) => Some(self.stage_gpu_display(planes)?),
                None => None,
            };
            if let Some(start) = stage {
                telemetry::note_decode_stage(start.elapsed().as_nanos() as u64);
            }
            staged
        } else {
            None
        };
        #[cfg(not(feature = "wgpu"))]
        let gpu_output: Option<DecodedDisplay> = None;
        #[cfg(not(feature = "wgpu"))]
        let gpu_image: Option<(u32, u32)> = None;
        #[cfg(not(feature = "wgpu"))]
        let gpu_image_external: Option<ExternalBuffer> = None;

        let (data, float_data, width, height, written) = if !want_display {
            (FrameBytes::default(), None, 0usize, 0usize, None)
        } else {
            match (gpu_image, gpu_output) {
                // The image pass wrote the AHB on the GPU: no host bytes.
                (Some((width, height)), _) => (
                    FrameBytes::default(),
                    None,
                    width as usize,
                    height as usize,
                    None,
                ),
                (None, Some(output)) => output,
                (None, None) => {
                    // The AHB mapping's pitch is authoritative only when the
                    // decode writes into the caller's AHB window
                    // (`output_buffer`): that window is the very mapping the
                    // presenter walks by the allocation's stride. With no
                    // window the decode owns a host mapping that travels as
                    // `IspFrame.data`, and the presenter blits it as tight
                    // rows - so the display block's declared stride (host
                    // path) must rule. Using the AHB's gralloc pitch here
                    // shears the owned buffer row by row (the 970x1296
                    // device shear: a 5120B AHB pitch met a 3880B tight
                    // read).
                    let ahb_stride = if output_slice.is_some() {
                        params.output_ahb.map_or(0, |ahb| ahb.row_stride as usize)
                    } else {
                        0
                    };
                    let row_stride = if ahb_stride == 0 {
                        self.display_stride
                    } else {
                        ahb_stride
                    };
                    // Sub-phase telemetry: the host branch wall lands in
                    // `decode_host_ms`; its readback half is `display_ms`
                    // (noted inside the decode fn), the row-copy half is the
                    // difference at the emit site.
                    let host = telemetry::bracket();
                    let decoded = match (planes, words) {
                        (_, Some(words)) => {
                            decode_packed_words(words, self.rotate_mode, output_slice, row_stride)?
                        }
                        (Some(planes), None) => decode_rgb(
                            planes,
                            params.output_format,
                            self.rotate_mode,
                            self.quantize_on_gpu,
                            output_slice,
                            row_stride,
                        )?,
                        (None, None) => {
                            return Err(IspError::Config(
                                "Burn display decode has no display tensor".into(),
                            ))
                        }
                    };
                    if let Some(start) = host {
                        telemetry::note_decode_host(start.elapsed().as_nanos() as u64);
                    }
                    decoded
                }
            }
        };

        // Shapes come from tensor metadata, which needs no GPU sync; capture
        // the layout before `cat` flattens it. The five stats tensors are
        // batched into one transfer: each `into_data()` costs a full wgpu
        // queue round trip (~4.5 ms on device).
        //
        // Cadence: on frames that are not measured the tensors are dropped
        // instead of queued, so no host readback is paid. The graph still
        // computed them; only the transfer is skipped. FrameOnly has no stats
        // tensors in the graph, so skip the readback entirely.
        let stride = self.stats_stride.load(Ordering::Relaxed).max(1);
        let frame_idx = self.stats_frame.fetch_add(1, Ordering::Relaxed);
        // `scene_change` is the 3A controller's channel-mean trend (0..1):
        // measure every frame while it is above the noise floor so a rapid
        // change is followed, and let the cadence skip steady frames.
        let forced = params.scene_change > SCENE_CHANGE_THRESHOLD;
        let want_stats = self.mode != cam_isp::contracts::PipelineMode::FrameOnly
            && self.stats_enabled.load(Ordering::Relaxed);
        if want_stats && (forced || stride == 1 || frame_idx.is_multiple_of(stride)) {
            // At most one readback is in flight: a frame that arrives while
            // the previous one runs is dropped *before* its sections are
            // batched, so a skipped frame queues no concat on the shared queue
            // (the batch is a GPU op whose result would be discarded).
            if self.stats_inflight.swap(true, Ordering::AcqRel) {
                log::debug!("Burn stats readback still in flight; skipping this frame");
            } else {
                let (batched, layout) = match batch_stats(tensors, params.bayer_pattern) {
                    Ok(batched) => batched,
                    Err(error) => {
                        self.stats_inflight.store(false, Ordering::Release);
                        return Err(error);
                    }
                };
                let tx = self.stats_tx.clone();
                let inflight = std::sync::Arc::clone(&self.stats_inflight);
                let pending = PendingStats {
                    tensor: batched,
                    layout,
                    input: input_estimate(params),
                };
                // Parse off the worker thread: `into_data()` synchronises the GPU
                // queue, and the worker must stay free to submit the next frame.
                // The reader thread runs off the frame worker: carry the
                // worker's engine tag into the thread's TLS so its
                // `note_stats` hook lands in the same engine's slot (`None`
                // when the spawning thread is unscoped — the hook then drops
                // as unattributed instead of misattributing).
                let stats_tag = telemetry::current_tag();
                std::thread::spawn(move || {
                    let _scope = stats_tag.map(telemetry::scoped);
                    match parse_stats(pending) {
                        Ok(stats) => {
                            let _ = tx.send(stats);
                        }
                        Err(error) => log::warn!("Burn stats readback failed: {error}"),
                    }
                    inflight.store(false, Ordering::Release);
                });
            }
        }
        // A stats-only frame has no pixels to place in an output buffer: leave
        // the external slot empty instead of claiming a zero-length write.
        let external = if !want_display {
            None
        } else {
            match (written, params.output_buffer) {
                (Some(len), Some((ptr, _))) => Some(ExternalBuffer { ptr, len }),
                (_, Some((ptr, len))) => {
                    if ptr.is_null() || len < data.len() {
                        return Err(IspError::Unsupported(format!(
                            "Burn output_buffer is {len} bytes (needs {})",
                            data.len()
                        )));
                    }
                    if !data.is_empty() {
                        // SAFETY: the caller owns and keeps `output_buffer` alive
                        // for the returned frame's lifetime (same contract as MNN).
                        unsafe { std::ptr::copy_nonoverlapping(data.as_ptr(), ptr, data.len()) };
                    }
                    Some(ExternalBuffer {
                        ptr,
                        len: data.len(),
                    })
                }
                (_, None) => gpu_image_external,
            }
        };

        Ok(PipelineOutput {
            width: width as u32,
            height: height as u32,
            data,
            float_data,
            external,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// RAW16 pixels with padded rows: only `width * 2` bytes per row are pixels.
    fn padded_source(width: usize, height: usize, row_stride: usize) -> Vec<u8> {
        let mut src = vec![0u8; row_stride * height];
        for y in 0..height {
            for x in 0..width {
                let value = (y * 100 + x) as u16;
                let offset = y * row_stride + x * 2;
                src[offset..offset + 2].copy_from_slice(&value.to_le_bytes());
            }
        }
        src
    }

    #[test]
    fn verbatim_staging_packs_u16_pairs_into_i32_words() {
        let (width, height) = (4, 2);
        let row_stride = width * 2 + 8;
        let src = padded_source(width, height, row_stride);
        let mut dst = vec![0i32; height * width / 2];
        let shape = stage_frame_planes(&mut dst, &src, row_stride, width, height, true);
        assert_eq!(shape, [1, 1, height, width / 2]);
        for y in 0..height {
            for x in (0..width).step_by(2) {
                let lo = (y * 100 + x) as i32;
                let hi = (y * 100 + x + 1) as i32;
                assert_eq!(dst[y * width / 2 + x / 2], lo | (hi << 16));
            }
        }
    }

    #[test]
    fn split_staging_writes_even_and_odd_planes() {
        let (width, height) = (4, 2);
        let row_stride = width * 2;
        let src = padded_source(width, height, row_stride);
        let half = width / 2;
        let mut dst = vec![0i32; height * half * 2];
        let shape = stage_frame_planes(&mut dst, &src, row_stride, width, height, false);
        assert_eq!(shape, [1, 2, height, half]);
        let (even, odd) = dst.split_at(height * half);
        for y in 0..height {
            for x in (0..width).step_by(2) {
                assert_eq!(even[y * half + x / 2], (y * 100 + x) as i32);
                assert_eq!(odd[y * half + x / 2], (y * 100 + x + 1) as i32);
            }
        }
    }

    /// The scoped stats batch decodes to the same `PipelineStats` as the
    /// pre-scoping full read, while reading back only the host-consumed
    /// prefixes: 32 calibration values (24 kept), 8 tone values (6 kept) and
    /// a 32-bin histogram (16 kept) are read as 24/6/16, and the fully
    /// decoded channel means and zone grid are unchanged.
    #[test]
    fn scoped_stats_read_matches_the_full_read() {
        #[allow(deprecated)]
        let device = Device::ndarray();
        let calibration = Tensor::from_data(
            TensorData::new((0..32).map(|index| index as f32 * 0.25).collect(), [1, 32]),
            &device,
        );
        let channel = Tensor::from_data(
            TensorData::new(vec![0.1f32, 0.2, 0.3, 0.4], [1, 4]),
            &device,
        );
        let zone = Tensor::from_data(
            TensorData::new(
                (0..4 * 6 * 8).map(|index| index as f32 / 100.0).collect(),
                [1, 4, 6, 8],
            ),
            &device,
        );
        let tone = Tensor::from_data(
            TensorData::new((0..8).map(|index| 10.0 + index as f32).collect(), [8]),
            &device,
        );
        let histogram = Tensor::from_data(
            TensorData::new((0..32).map(|index| index as f32).collect(), [32]),
            &device,
        );

        // The pre-scoping readback: every section concatenated whole.
        let full_layout = StatsLayout::new(
            &calibration,
            &zone,
            &channel,
            Some(&tone),
            Some(&histogram),
            2,
        );
        let full = Tensor::cat(
            vec![
                calibration.clone().reshape([1, full_layout.cal_n]),
                channel.clone().reshape([1, full_layout.channel_n]),
                zone.clone().reshape([1, full_layout.zone_n]),
                tone.clone().reshape([1, full_layout.tone_n.unwrap()]),
                histogram
                    .clone()
                    .reshape([1, full_layout.histogram_n.unwrap()]),
            ],
            1,
        );
        let full = parse_stats(PendingStats {
            tensor: full,
            layout: full_layout,
            input: 0.5,
        })
        .expect("full read");

        let (scoped, scoped_layout) = batch_stats(
            OutputTensors {
                calibration: Some(calibration),
                zone: Some(zone),
                channel: Some(channel),
                tone: Some(tone),
                histogram: Some(histogram),
            },
            2,
        )
        .expect("scoped batch");
        assert_eq!(scoped.dims(), [1, 24 + 4 + 4 * 6 * 8 + 6 + 16]);
        let scoped = parse_stats(PendingStats {
            tensor: scoped,
            layout: scoped_layout,
            input: 0.5,
        })
        .expect("scoped read");

        assert_eq!(full.calibration, scoped.calibration);
        assert_eq!(full.channel_means, scoped.channel_means);
        assert_eq!(full.tone_stats, scoped.tone_stats);
        assert_eq!(full.histogram, scoped.histogram);
        assert_eq!(full.zone_stats, scoped.zone_stats);
        assert_eq!(full.zone_dims, scoped.zone_dims);
        assert_eq!(full.input, scoped.input);
    }
}
