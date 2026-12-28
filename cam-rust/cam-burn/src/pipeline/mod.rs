//! Composed Burn pipeline execution for primitive ISP graphs.
//!
//! Default execution path is IR-IR runtime graph lowering:
//! compose the block chain to ONNX, lower it via `onnx-ir` + `onnx-ir-burn-ir`,
//! then execute Burn IR. The generated Rust models in `src/generated/` are a
//! maintenance/reference fallback only (`onnx-import` regenerates them).

use std::collections::HashMap;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
use std::sync::{Mutex, OnceLock};
use std::time::Instant;

use crate::telemetry;
use burn::prelude::{Device, Int, Tensor};
use burn::tensor::{IntDType, TensorData};
use cam_engine_common::bayer::{gains_by_plane, planes_to_rgb};
use cam_isp::blocks::DisplayBlock;
use cam_isp::contracts::{
    BlockOpsetMode, IspBlock, IspController, IspError, IspResult, OutputFormat, ProcessParams,
};
use cam_isp::profile::PipelineProfile;
use cam_types::frame::ExternalBuffer;
use cam_types::frame_bytes::FrameBytes;
use cam_types::isp_params::IspParams;
use cam_types::mmap_buffer::{MmapVec, Pod, SharedMmapVec};

#[cfg(feature = "wgpu")]
use crate::ahb_image::GpuOutput;

// burn-onnx emits one positional argument per ONNX input. The generated code is
// machine-written, so its arity is outside the project's normal style rules.
mod chain;
mod decode;
mod exec;
mod kind;
mod model;
mod runtime;
#[cfg(feature = "burn-runtime-graph")]
mod runtime_graph;
#[cfg(feature = "burn-runtime-graph")]
use runtime_graph::RuntimeSession;
mod spec;
mod stats;
mod tiling;
use chain::*;
use decode::*;
use kind::*;
use model::*;
pub(crate) use runtime::PipelineStats;
use runtime::*;
use spec::*;
use stats::*;
use tiling::*;
#[allow(clippy::too_many_arguments)]
#[path = "../generated/pipeline_fused.rs"]
mod pipeline_fused;
#[allow(clippy::too_many_arguments)]
#[path = "../generated/pipeline_heavy.rs"]
mod pipeline_heavy;
#[allow(clippy::too_many_arguments)]
#[path = "../generated/pipeline_lite.rs"]
mod pipeline_lite;
#[allow(clippy::too_many_arguments)]
#[path = "../generated/pipeline_med.rs"]
mod pipeline_med;
#[path = "../generated/pipeline_meta.rs"]
mod pipeline_meta;

#[cfg(test)]
const ALL_OUTPUT_FORMATS: [OutputFormat; 11] = [
    OutputFormat::FloatRgb,
    OutputFormat::FloatBgra,
    OutputFormat::Float16Rgb,
    OutputFormat::Float16Bgra,
    OutputFormat::PackedRgb,
    OutputFormat::Bgra,
    OutputFormat::Rgba,
    OutputFormat::Argb,
    OutputFormat::Abgr,
    OutputFormat::Rgb,
    OutputFormat::Bgr,
];

/// Channel-mean trend above which a frame counts as a scene change and is
/// always measured. The controller reports `scene_change` in `0..=1`.
const SCENE_CHANGE_THRESHOLD: f32 = 0.1;

pub(crate) struct BurnPipeline {
    device: Device,
    inputs: Inputs,
    model: PipelineModel,
    /// Sensor-orientation permutation replayed after the generated model.
    rotate_mode: Option<i32>,
    /// Whether the frame input is the packed INT32 `[1,1,H,W/2]` verbatim
    /// boundary (LITE's gpu_split head, one i32 word holds two adjacent u16
    /// pixels) instead of the host-split `[1,2,H,W/2]` even/odd planes. Drives
    /// the frame-staging shape in `frame_tensor` and the persistent GPU-input
    /// tensor shape in `begin_gpu_input` so both paths agree per head.
    frame_input_verbatim: bool,
    /// Quantize u8 outputs on the GPU before the readback (6.2 MB u8
    /// instead of 24.9 MB f32, mirroring MNN's in-graph u8 handoff).
    /// Only the wgpu backend benefits; NdArray keeps the host conversion.
    quantize_on_gpu: bool,
    /// Statistics readbacks run on short-lived reader threads: this receives
    /// their parsed results and the flag keeps at most one in flight. The
    /// worker drains the channel at the start of the next frame, so the GPU
    /// sync never blocks the frame loop.
    stats_rx: Mutex<std::sync::mpsc::Receiver<PipelineStats>>,
    stats_tx: std::sync::mpsc::Sender<PipelineStats>,
    stats_inflight: std::sync::Arc<std::sync::atomic::AtomicBool>,
    /// Display tensor kept alive on the GPU for the caller's AHB pack pass.
    #[cfg(feature = "wgpu")]
    gpu_display: Mutex<Option<GpuDisplay>>,
    /// Input tensor kept on the GPU so the caller can fill it from the camera
    /// AHB with a compute pass instead of a host de-interleave and upload.
    #[cfg(feature = "wgpu")]
    gpu_input: Mutex<Option<GpuInput>>,
    /// Whether the caller staged [`Self::gpu_input`] for the next run.
    #[cfg(feature = "wgpu")]
    gpu_input_pending: std::sync::atomic::AtomicBool,
    /// The cached input-fill pass (verbatim flag + pipeline) that writes the
    /// camera AHB into [`Self::gpu_input`].
    #[cfg(feature = "wgpu")]
    gpu_input_fill: Mutex<Option<(bool, crate::wgpu_input::GpuInputFill)>>,
    /// The Burn device's wgpu runtime plus the imported display AHB images
    /// and their pack pipeline. Set once by the engine build; `None` keeps
    /// every output on the host path.
    #[cfg(feature = "wgpu")]
    gpu_output: Mutex<Option<GpuOutput>>,
    /// Run the statistics readback only every `stats_stride`-th frame
    /// (1 = every frame, the default). The graph still computes the stats
    /// branch; only the host readback is skipped. A frame the 3A controller
    /// flags as a scene change is always measured.
    stats_stride: AtomicUsize,
    stats_frame: AtomicUsize,
    /// Whether this engine's statistics are consumed. When false the graph
    /// still computes them but the host readback (`cat` + reader thread) is
    /// skipped: the display path is unchanged. Engine B of the ping-pong pair
    /// sets it false (its controller update is a no-op).
    stats_enabled: AtomicBool,
    /// Reusable host staging for the frame tensor: one mapping per frame
    /// shape, refilled in place while no upload still reads it.
    frame_staging: Mutex<Option<FrameStaging>>,
    /// Timing of the last `run()`, split for `FramePhaseTimings`:
    /// context/upload prep, forward (GPU dispatch + small tensor uploads),
    /// decode (display readback + pixel conversion), and the deferred
    /// statistics readback resolved at the start of the next frame. Relaxed
    /// atomics — the owning engine thread is the only reader.
    last_prep_ns: AtomicU64,
    last_forward_ns: AtomicU64,
    last_decode_ns: AtomicU64,
    last_stats_ns: AtomicU64,
    /// Decode contract derived from the assembled chain at `build()`.
    mode: cam_isp::contracts::PipelineMode,
    /// Row pitch in pixels the chain's display block declares for its packed
    /// output (`0` = tight). Used as the decode's row stride only when the
    /// caller's AHB binding carries none.
    display_stride: usize,
}

/// A display tensor kept on the GPU until the caller's AHB pack pass reads it.
///
/// Holding the tensor keeps cubecl's allocation bound, so the pass can read
/// the buffer without the pool reusing it.
#[cfg(feature = "wgpu")]
pub struct GpuDisplay {
    _tensor: Tensor<4>,
    pub buffer: crate::wgpu_output::WgpuTensorBuffer,
    pub width: u32,
    pub height: u32,
    /// Sensor-orientation permutation the presenter must replay.
    pub rotate: i32,
}

/// An input tensor kept on the GPU across frames.
///
/// The caller's de-interleave pass writes the wgpu buffer each frame; holding
/// the tensor keeps cubecl's allocation bound so the pool cannot reuse it.
#[cfg(feature = "wgpu")]
struct GpuInput {
    tensor: Tensor<4, Int>,
    width: u32,
    height: u32,
}

/// The reusable frame-input staging mapping and the shape it was sized for.
struct FrameStaging {
    mapping: SharedMmapVec<i32>,
    shape: [usize; 4],
}

#[cfg(test)]
mod tests {
    use super::*;
    use cam_isp::blocks::RawInputBlock;

    // The canonical geometry every generated model + runtime graph in this
    // module is built at (`canonical_blocks` = 64x64). The fed frame must match
    // it: the generated models read their downscale target at run time, so an
    // 8x8 frame against the 64x64-baked `rgb_downscale_block_sizes` ([1,3,32,32])
    // made the Resize upscale 4x4 -> 32x32 and the display ran at an extent no
    // input produced. At 64x64 the frame demosaics natively to the 32x32 display.
    const WIDTH: u32 = 64;
    const HEIGHT: u32 = 64;

    fn ndarray() -> Device {
        #[allow(deprecated)]
        Device::ndarray()
    }

    fn raw_frame() -> Vec<u8> {
        let mut raw = Vec::new();
        for y in 0..HEIGHT {
            for x in 0..WIDTH {
                let value: u16 = 2000 + (x * 37 + y * 11) as u16;
                raw.extend_from_slice(&value.to_le_bytes());
            }
        }
        raw
    }

    fn build_pipeline(kind: PipelineKind) -> BurnPipeline {
        let mut blocks = canonical_blocks_at(kind, WIDTH, HEIGHT);
        let head = blocks.remove(0);
        // The non-display chains have no generated model; they run on the IR-IR
        // runtime graph. Every other kind keeps the generated-model path the
        // surrounding tests were written against.
        let runtime_graph = matches!(kind, PipelineKind::FusedNoStats | PipelineKind::StatsOnly);
        BurnPipeline::new(head.as_ref(), &blocks, ndarray(), 21, false, runtime_graph)
            .unwrap_or_else(|error| panic!("{} pipeline: {error}", kind.label()))
    }

    fn process(
        kind: PipelineKind,
        format: OutputFormat,
    ) -> IspResult<(PipelineOutput, Option<PipelineStats>)> {
        let pipeline = build_pipeline(kind);
        let raw = raw_frame();
        let mut params = ProcessParams::new(WIDTH, HEIGHT, &raw);
        params.sensor_max = 4095.0;
        params.output_format = format;
        let controller = Mutex::new(IspController::new());
        let output = pipeline.run(&params, &IspParams::identity(), &controller)?;
        // The no-stats chain produces no statistics tensors; waiting for one
        // would just burn the timeout. Drain the (empty) channel instead.
        let stats = if kind.has_stats_outputs() {
            wait_stats(&pipeline)
        } else {
            pipeline.take_pending_stats()?
        };
        Ok((output, stats))
    }

    /// Drain stats for up to a second: readbacks run on reader threads now.
    fn wait_stats(pipeline: &BurnPipeline) -> Option<PipelineStats> {
        for _ in 0..1000 {
            if let Some(stats) = pipeline.take_pending_stats().expect("take stats") {
                return Some(stats);
            }
            std::thread::sleep(std::time::Duration::from_millis(1));
        }
        None
    }

    #[test]
    fn normalizes_black_level_to_the_graph_scale() {
        // The primitive graph divides the frame by `max_val` before it
        // subtracts BLC. Feeding raw sensor counts (64 on this 10-bit sensor)
        // into the [0,1] tensor pushed every pixel negative: the frame came out
        // black, or magenta through a non-neutral CCM.
        let pipeline = build_pipeline(PipelineKind::Fused);
        let raw: Vec<u8> = (0..64 * 64)
            .flat_map(|index| (300 + (index % 500) as u16).to_le_bytes())
            .collect();
        let mut params = ProcessParams::new(64, 64, &raw);
        params.sensor_max = 1023.0;
        params.blc_values = Some([64.0; 4]);
        params.ccm_matrix = Some([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]);
        params.awb_gains = Some([1.0, 1.0, 1.0]);
        params.bayer_gains = Some([1.0, 1.0, 1.0, 1.0]);
        params.output_format = OutputFormat::FloatRgb;
        let controller = Mutex::new(IspController::new());
        let output = pipeline
            .run(&params, &IspParams::identity(), &controller)
            .expect("run");
        let floats = output.float_data.expect("float output");
        assert!(
            floats.iter().any(|value| *value > 0.2),
            "normalised BLC must not zero the frame"
        );
    }

    #[test]
    fn channel_order_survives_the_fused_chain() {
        // A flat CFA quad with R < G < B must keep that ordering for every
        // Bayer phase: the demosaic's plane → RGB permutation is the one place
        // a red/blue swap could hide, and a monotonic tone curve cannot reorder
        // channels. The device sensor is GBRG, so testing only RGGB would miss
        // exactly the phase that runs on hardware.
        for pattern in 0..4 {
            let channels = cam_engine_common::bayer::plane_channels(pattern);
            let value = |channel: usize| -> u16 {
                match channel {
                    0 => 1000, // R
                    1 => 2000, // G
                    _ => 3000, // B
                }
            };
            let mut raw = Vec::new();
            for y in 0..HEIGHT {
                for x in 0..WIDTH {
                    let plane = ((y & 1) * 2 + (x & 1)) as usize;
                    raw.extend_from_slice(&value(channels[plane]).to_le_bytes());
                }
            }
            let pipeline = build_pipeline(PipelineKind::Fused);
            let mut params = ProcessParams::new(WIDTH, HEIGHT, &raw);
            params.sensor_max = 4095.0;
            params.bayer_pattern = pattern;
            params.output_format = OutputFormat::FloatRgb;
            let controller = Mutex::new(IspController::new());
            let output = pipeline
                .run(&params, &IspParams::identity(), &controller)
                .expect("run");
            let _ = wait_stats(&pipeline);
            let floats = output.float_data.expect("float output");
            // Demosaic halves both edges, so the RGB tail is a quarter of the
            // sensor's pixels - take the plane from the tensor, not the input.
            let plane = floats.len() / 3;
            let mean =
                |p: usize| floats[p * plane..(p + 1) * plane].iter().sum::<f32>() / plane as f32;
            let (r, g, b) = (mean(0), mean(1), mean(2));
            assert!(
                r < g && g < b,
                "pattern {pattern}: channel order changed: R {r} G {g} B {b}"
            );
        }
    }

    #[test]
    fn flat_input_gives_a_flat_output() {
        // A constant CFA frame must come out constant away from the border:
        // any periodic structure (a tiling kernel, a row-pitch mismatch, a
        // plane interleave) shows up immediately as stripes, which is what a
        // wrong preview looks like on device. The outermost ring is a
        // separate edge effect - the fused head's convolution has no
        // neighbours there - so it is excluded instead of mixed into this
        // check (tracked in the roadmap).
        const W: u32 = 64;
        const H: u32 = 48;
        let raw: Vec<u8> = (0..W * H).flat_map(|_| 1200u16.to_le_bytes()).collect();
        // LITE is the minimal chain and FUSED is what the app runs; MED/HEAVY
        // are the same stage sets in between.
        for kind in [PipelineKind::Lite, PipelineKind::Fused] {
            let pipeline = build_pipeline(kind);
            let mut params = ProcessParams::new(W, H, &raw);
            params.sensor_max = 4095.0;
            params.output_format = OutputFormat::FloatRgb;
            let controller = Mutex::new(IspController::new());
            let output = pipeline
                .run(&params, &IspParams::identity(), &controller)
                .expect("run");
            let _ = wait_stats(&pipeline);
            let width = output.width as usize;
            let height = output.height as usize;
            let floats = output.float_data.expect("float output");
            assert_eq!(
                floats.len(),
                3 * width * height,
                "{}: planes do not match {width}x{height}",
                kind.label()
            );
            let border = 2;
            for c in 0..3 {
                let values = &floats[c * width * height..(c + 1) * width * height];
                let mut min = f32::INFINITY;
                let mut max = f32::NEG_INFINITY;
                for y in border..height - border {
                    for x in border..width - border {
                        let value = values[y * width + x];
                        min = min.min(value);
                        max = max.max(value);
                    }
                }
                assert!(
                    max - min < 0.02,
                    "{} plane {c} is not flat: min {min} max {max} (periodic artifact?)",
                    kind.label()
                );
            }
        }
    }

    #[test]
    fn writes_display_frame_into_output_buffer() {
        // With a mapped output buffer the u8 pack writes straight into it and
        // returns no host Vec, so the presenter reads exactly the bytes the
        // host path would have produced.
        let raw = raw_frame();
        let mut params = ProcessParams::new(WIDTH, HEIGHT, &raw);
        params.sensor_max = 4095.0;
        params.output_format = OutputFormat::Bgra;

        let host_pipeline = build_pipeline(PipelineKind::Fused);
        let host_controller = Mutex::new(IspController::new());
        let host = host_pipeline
            .run(&params, &IspParams::identity(), &host_controller)
            .expect("host run");
        let _ = host_pipeline.take_pending_stats().expect("stats");

        let direct_pipeline = build_pipeline(PipelineKind::Fused);
        let direct_controller = Mutex::new(IspController::new());
        let mut buffer = vec![0u8; host.data.len()];
        params.output_buffer = Some((buffer.as_mut_ptr(), buffer.len()));
        let direct = direct_pipeline
            .run(&params, &IspParams::identity(), &direct_controller)
            .expect("direct run");
        let _ = direct_pipeline.take_pending_stats().expect("stats");

        assert!(direct.data.is_empty(), "host Vec must be empty");
        assert_eq!(
            direct.external.map(|external| external.len),
            Some(host.data.len())
        );
        assert_eq!(
            buffer.as_slice(),
            host.data.as_ref(),
            "buffer bytes must match the host path"
        );
    }

    #[test]
    fn input_buffer_unpacks_with_row_stride() {
        // A locked camera AHB is row-padded. The unpack must follow
        // `input_row_stride` instead of assuming the rows are packed, or every
        // row after the first skews by the padding.
        let pipeline = build_pipeline(PipelineKind::Fused);
        let raw = raw_frame();
        let params = ProcessParams::new(WIDTH, HEIGHT, &raw);
        let packed = pipeline
            .frame_tensor(&params)
            .expect("packed rows")
            .into_data()
            .as_slice::<i64>()
            .expect("int tensor")
            .to_vec();

        let padding = 6usize;
        let stride = WIDTH as usize * 2 + padding;
        let mut padded = vec![0xA5u8; stride * HEIGHT as usize];
        for y in 0..HEIGHT as usize {
            let src = y * WIDTH as usize * 2;
            padded[y * stride..y * stride + WIDTH as usize * 2]
                .copy_from_slice(&raw[src..src + WIDTH as usize * 2]);
        }
        let ptr = padded.as_mut_ptr();
        let mut strided = ProcessParams::new(WIDTH, HEIGHT, &[]);
        strided.input_buffer = Some((ptr, padded.len()));
        strided.input_row_stride = stride as u32;
        let strided = pipeline
            .frame_tensor(&strided)
            .expect("strided rows")
            .into_data()
            .as_slice::<i64>()
            .expect("int tensor")
            .to_vec();

        assert_eq!(packed, strided);
    }

    #[test]
    fn detects_all_supported_profile_chains() {
        for kind in PipelineKind::ALL {
            let blocks = canonical_blocks(kind);
            let detected = detect_kind(blocks[0].as_ref(), &blocks[1..])
                .unwrap_or_else(|error| panic!("{} chain not detected: {error}", kind.label()));
            assert_eq!(detected, (kind, None));
        }
    }

    #[test]
    fn detects_chain_with_stats_downscale() {
        // Above `stats_downscale_max` the profile inserts a shared
        // StatsDownscaleBlock into the aux chain. It is not part of the
        // generated model, so detection must ignore it.
        let profile = PipelineProfile::FUSED;
        let mut blocks = profile.build_blocks(1024, 768, 0);
        blocks.extend(profile.build_aux_blocks(768, 1024));
        for block in &mut blocks {
            block.set_opset_mode(BlockOpsetMode::Primitive);
        }
        assert!(
            blocks.iter().any(|block| block.id() == "stats_downscale"),
            "1024x768 should insert the stats downscale"
        );
        let head = blocks.remove(0);
        let (kind, rotate_mode) = detect_kind(head.as_ref(), &blocks)
            .unwrap_or_else(|error| panic!("downscaled chain not detected: {error}"));
        assert_eq!(kind, PipelineKind::Fused);
        assert_eq!(rotate_mode, None);
    }

    #[test]
    fn detects_orientation_block_and_reports_its_mode() {
        // The permutation replay itself lives in cam-engine-common's display
        // module and is tested there; this keeps the chain-detection half.
        let mut blocks = canonical_blocks(PipelineKind::Fused);
        let rotate = cam_isp::blocks::RotateBlock::new(1, 8, 8);
        let position = blocks
            .iter()
            .position(|block| block.id() == "display")
            .expect("FUSED chain has a display block");
        blocks.insert(position, Box::new(rotate));
        let head = blocks.remove(0);
        let (kind, rotate_mode) = detect_kind(head.as_ref(), &blocks)
            .unwrap_or_else(|error| panic!("rotated chain not detected: {error}"));
        assert_eq!(kind, PipelineKind::Fused);
        assert_eq!(rotate_mode, Some(1));
    }

    /// The IR-IR runtime graph is composed from the actual chain and executes
    /// its RotateBlock (the Transpose/Gather steps lower to Permute/Gather), so
    /// the graph's display output is already post-rotate. The host decode must
    /// not replay the orientation a second time or the two rotations cancel and
    /// the frame comes out pre-rotate (the on-device regression). The
    /// generated-model fallback keeps the mode because its model has no rotate.
    #[cfg(feature = "burn-runtime-graph")]
    #[test]
    fn runtime_graph_pipeline_leaves_rotation_to_the_graph() {
        let mut blocks = canonical_blocks_with(PipelineKind::Fused, 64, 48, 1, None);
        let head = blocks.remove(0);
        // The chain really carries the orientation block, so a `None` below can
        // only mean the runtime-graph branch dropped it on purpose.
        let (kind, detected) = detect_kind(head.as_ref(), &blocks).expect("detect kind");
        assert_eq!(kind, PipelineKind::Fused);
        assert_eq!(
            detected,
            Some(1),
            "the chain must carry the orientation block"
        );
        let pipeline = BurnPipeline::new(head.as_ref(), &blocks, ndarray(), 21, false, true)
            .expect("the rotated app chain must build");
        assert!(
            matches!(pipeline.model, PipelineModel::Runtime(_)),
            "the runtime graph must be the active model for this assertion to hold"
        );
        assert_eq!(
            pipeline.rotate_mode, None,
            "the graph rotates the frame; the host decode must not replay it a second time"
        );
    }

    #[test]
    fn rejects_unsupported_chains_explicitly() {
        let head = RawInputBlock::new();
        let error = detect_kind(&head, &[]).expect_err("unsupported chain must fail");
        assert!(error.to_string().contains("only supports"));
    }

    /// The no-stats FUSED perf profile (`PipelineProfile::with_stats(false)`
    /// in cam-isp — the R3 mirror: an engine that never reads the stats
    /// reduces must not compute them) composes the FUSED display chain
    /// WITHOUT the aux stats blocks. It is its own `PipelineKind`
    /// (`FusedNoStats`): the display chain alone, with the display tensor as
    /// the only graph output.
    #[test]
    fn detects_the_stats_free_fused_chain() {
        let profile = PipelineProfile::FUSED.with_stats(false);
        let mut blocks = profile.build_blocks(64, 64, 0);
        for block in &mut blocks {
            block.set_opset_mode(BlockOpsetMode::Primitive);
        }
        let head = blocks.remove(0);
        let (kind, rotate_mode) = detect_kind(head.as_ref(), &blocks)
            .unwrap_or_else(|error| panic!("stats-free FUSED chain not detected: {error}"));
        assert_eq!(kind, PipelineKind::FusedNoStats);
        assert_eq!(rotate_mode, None);
        // The pruned graph keeps exactly the display tensor, at index 0.
        assert_eq!(kind.outputs().len(), 1);
        assert_eq!(kind.outputs()[0], "saturation/output");
        assert_eq!(kind.rgb_output_index(), Some(0));
        // The runtime graph exports the display stage's own tensor (the packed
        // word); the generated model predates it.
        assert_eq!(kind.runtime_outputs()[0], "DisplayBlock/frame");
        assert!(!kind.has_stats_outputs());
    }

    /// The no-stats chain runs end to end and leaves no statistics behind:
    /// its pruned graph has only the display output, so the decode must skip
    /// the stats readback instead of looking for missing tensors.
    #[test]
    fn no_stats_chain_runs_without_stats_outputs() {
        if !cfg!(feature = "burn-runtime-graph") {
            return;
        }
        let kind = PipelineKind::FusedNoStats;
        // Build at the canonical 64x64 geometry this test feeds; the
        // statically-shaped runtime graph runs at its own geometry.
        let mut blocks = canonical_blocks_at(kind, 64, 64);
        let head = blocks.remove(0);
        let runtime_graph = matches!(kind, PipelineKind::FusedNoStats | PipelineKind::StatsOnly);
        let pipeline =
            BurnPipeline::new(head.as_ref(), &blocks, ndarray(), 21, false, runtime_graph)
                .unwrap_or_else(|error| panic!("{} pipeline: {error}", kind.label()));
        // The canonical chain is 64x64; feed the matching frame so the
        // statically-shaped runtime graph runs at its own geometry.
        let raw: Vec<u8> = (0..64 * 64)
            .flat_map(|index| (2000 + (index % 500) as u16).to_le_bytes())
            .collect();
        let mut params = ProcessParams::new(64, 64, &raw);
        params.target_width = 32;
        params.target_height = 32;
        params.sensor_max = 4095.0;
        params.output_format = OutputFormat::Bgra;
        let controller = Mutex::new(IspController::new());
        let output = pipeline
            .run(&params, &IspParams::identity(), &controller)
            .expect("no-stats run");
        assert_eq!((output.width, output.height), (32, 32));
        assert!(
            pipeline
                .take_pending_stats()
                .expect("drain stats")
                .is_none(),
            "the stats-free chain must not queue a statistics readback"
        );
    }

    /// Detection matches whole canonical chains only: the display chain plus
    /// one stray stats block is not a shape any kind describes.
    #[test]
    fn rejects_a_display_chain_with_a_partial_stats_tail() {
        let mut blocks = PipelineProfile::FUSED
            .with_stats(false)
            .build_blocks(64, 64, 0);
        blocks.push(Box::new(cam_isp::blocks::ZoneStatsBlock::new(6, 8)));
        for block in &mut blocks {
            block.set_opset_mode(BlockOpsetMode::Primitive);
        }
        let head = blocks.remove(0);
        let error = detect_kind(head.as_ref(), &blocks)
            .expect_err("a partial stats tail must not match a canonical kind");
        assert!(error.to_string().contains("only supports"));
    }

    /// The stats-only chain (`PipelineProfile::STATS` in cam-isp) is its own
    /// `PipelineKind` (`StatsOnly`): the packed32 head → stats tap → aux stats
    /// blocks, with the statistics tensors as the only graph outputs. There is
    /// no display tensor, so `rgb_output_index` is honestly `None`: a consumer
    /// must never decode the frame as pixels.
    #[test]
    fn detects_the_stats_only_chain() {
        let mut blocks = PipelineProfile::STATS.build_stats_only_blocks(64, 64, 0);
        for block in &mut blocks {
            block.set_opset_mode(BlockOpsetMode::Primitive);
        }
        let head = blocks.remove(0);
        let (kind, rotate_mode) = detect_kind(head.as_ref(), &blocks)
            .unwrap_or_else(|error| panic!("stats-only chain not detected: {error}"));
        assert_eq!(kind, PipelineKind::StatsOnly);
        assert_eq!(rotate_mode, None);
        // The stats tensors are the whole output contract, in decode order.
        assert_eq!(
            kind.outputs(),
            [
                "CalibrationBlock/frame",
                "ZoneStatsBlock/frame",
                "ChannelMeansBlock/frame",
                "ToneStatsBlock/frame",
                "CoarseHistogramBlock/frame",
            ]
            .as_slice()
        );
        assert_eq!(kind.rgb_output_index(), None);
        // No display output, so the runtime contract is the generated one.
        assert_eq!(kind.runtime_outputs(), kind.outputs());
        assert!(kind.has_stats_outputs());
        assert_eq!(kind.frame_input(), "raw_frame");
        assert!(kind.frame_input_verbatim());
    }

    /// The stats-only chain runs end to end with no display decode: the frame
    /// is empty (never pixels) and the statistics are queued for the
    /// controller.
    #[test]
    fn stats_only_chain_runs_without_a_display_output() {
        if !cfg!(feature = "burn-runtime-graph") {
            return;
        }
        let pipeline = build_pipeline(PipelineKind::StatsOnly);
        // The canonical chain is 64x64; feed the matching frame so the
        // statically-shaped runtime graph runs at its own geometry.
        let raw: Vec<u8> = (0..64 * 64)
            .flat_map(|index| (2000 + (index % 500) as u16).to_le_bytes())
            .collect();
        let mut params = ProcessParams::new(64, 64, &raw);
        params.sensor_max = 4095.0;
        params.output_format = OutputFormat::Bgra;
        let controller = Mutex::new(IspController::new());
        let output = pipeline
            .run(&params, &IspParams::identity(), &controller)
            .expect("stats-only run");
        assert_eq!(
            (output.width, output.height),
            (0, 0),
            "a stats-only frame has no display geometry"
        );
        assert!(
            output.data.is_empty(),
            "a stats-only frame's data is not pixels"
        );
        assert!(output.float_data.is_none());
        assert_eq!(pipeline.mode, cam_isp::contracts::PipelineMode::StatsOnly);
        let stats = wait_stats(&pipeline).expect("stats-only chain must queue statistics");
        assert!(stats.calibration.is_some());
        assert!(stats.channel_means.is_some());
        assert!(stats.zone_stats.is_some());
        assert!(stats.tone_stats.is_some());
        assert!(stats.histogram.is_some());
    }

    #[test]
    fn rejects_custom_and_mnn_opsets_explicitly() {
        for mode in [BlockOpsetMode::Custom, BlockOpsetMode::MnnIspMin] {
            let mut blocks = canonical_blocks(PipelineKind::Lite);
            for block in &mut blocks {
                block.set_opset_mode(mode);
            }
            let head = blocks.remove(0);
            let Err(error) = BurnPipeline::new(head.as_ref(), &blocks, ndarray(), 21, false, false)
            else {
                panic!("non-primitive opset must fail")
            };
            assert!(error.to_string().contains("primitive ONNX ops"));
        }
    }

    #[test]
    fn rejects_unsupported_opset_version() {
        let mut blocks = canonical_blocks(PipelineKind::Lite);
        let head = blocks.remove(0);
        let Err(error) = BurnPipeline::new(head.as_ref(), &blocks, ndarray(), 20, false, false)
        else {
            panic!("opset 20 must fail")
        };
        assert!(error.to_string().contains("opset 21"));
    }

    #[test]
    fn generated_metadata_matches_forward_contract() {
        for (kind, outputs) in [
            (PipelineKind::Lite, 4),
            (PipelineKind::Med, 5),
            (PipelineKind::Heavy, 6),
            (PipelineKind::Fused, 6),
        ] {
            assert_eq!(kind.outputs().len(), outputs);
            assert!(kind.inputs().contains(&kind.frame_input()));
        }
    }

    #[test]
    fn packed_display_word_is_bgra() {
        // One pixel, r=1.0 g=0.5 b=0.25: the packed word must be
        // B|G<<8|R<<16|0xFF<<24, i.e. little-endian bytes [b, g, r, 255] =
        // [63, 127, 255, 255], the layout the fused shader and the window use.
        let tensor = Tensor::from_data(
            TensorData::new(vec![1.0f32, 0.5, 0.25], [1, 3, 1, 1]),
            &ndarray(),
        );
        let (bytes, floats, width, height, written) =
            decode_rgb(tensor, OutputFormat::PackedRgb, None, false, None, 0).unwrap();
        assert_eq!((width, height), (1, 1));
        assert!(floats.is_none());
        assert_eq!(written, None);
        assert_eq!(bytes.as_ref(), [63u8, 127, 255, 255].as_slice());
    }

    #[test]
    fn packed_rgb_rotation_permutes_pixels() {
        let device = ndarray();
        // k/256 is exact in f32 and floor(k * 255 / 256) = k - 1, so every
        // channel byte of the 2x3 image is distinct and no pixel saturates.
        let values: Vec<f32> = (1..=3 * 2 * 3).map(|k| k as f32 / 256.0).collect();
        let tensor = Tensor::from_data(TensorData::new(values, [1, 3, 2, 3]), &device);
        let (plain, ..) = decode_rgb(
            tensor.clone(),
            OutputFormat::PackedRgb,
            None,
            false,
            None,
            0,
        )
        .unwrap();
        let (rotated, _, width, height, _) =
            decode_rgb(tensor, OutputFormat::PackedRgb, Some(1), false, None, 0).unwrap();
        assert_eq!((width, height), (2, 3));
        // Mode 1 is transpose + HFlip: out[y][x] = in[1 - x][y].
        let mut expected = Vec::with_capacity(6 * 4);
        for y in 0..3 {
            for x in 0..2 {
                expected.extend_from_slice(&plain[((1 - x) * 3 + y) * 4..][..4]);
            }
        }
        assert_eq!(rotated.as_ref(), expected.as_slice());
    }

    #[test]
    fn strided_window_writes_rows_at_the_real_stride() {
        let device = ndarray();
        let mut values = Vec::with_capacity(3 * 4 * 4);
        for index in 0..3 * 4 * 4 {
            values.push(index as f32 / (3 * 4 * 4) as f32);
        }
        let tensor = Tensor::from_data(TensorData::new(values, [1, 3, 4, 4]), &device);
        let (tight, ..) = decode_rgb(
            tensor.clone(),
            OutputFormat::PackedRgb,
            None,
            false,
            None,
            0,
        )
        .unwrap();
        let tight = tight.as_ref().to_vec();

        let row_bytes = 4 * 4;
        let stride = row_bytes + 8;
        let span = stride * 3 + row_bytes;
        let mut out = vec![0xAAu8; span];
        let (bytes, floats, width, height, written) = decode_rgb(
            tensor,
            OutputFormat::PackedRgb,
            None,
            false,
            Some(&mut out),
            stride,
        )
        .unwrap();

        assert!(
            bytes.is_empty(),
            "strided write must not allocate a host Vec"
        );
        assert!(floats.is_none());
        assert_eq!((width, height), (4, 4));
        assert_eq!(written, Some(span));
        for row in 0..4 {
            assert_eq!(
                &out[row * stride..row * stride + row_bytes],
                &tight[row * row_bytes..(row + 1) * row_bytes],
                "row {row} shifted"
            );
        }
        for row in 0..3 {
            assert!(
                out[row * stride + row_bytes..(row + 1) * stride]
                    .iter()
                    .all(|byte| *byte == 0xAA),
                "row {row} padding was overwritten"
            );
        }
    }

    #[test]
    fn decodes_every_output_format() {
        let device = ndarray();
        // Fractional (v * 255) values plus the 0.0/1.0 clamps, so the
        // truncation the fast path must reproduce is actually exercised.
        let mut values = Vec::with_capacity(3 * 4 * 4);
        for index in 0..3 * 4 * 4 {
            values.push(index as f32 / (3 * 4 * 4) as f32);
        }
        values[0] = 0.0;
        values[1] = 1.0;
        let tensor = Tensor::from_data(TensorData::new(values, [1, 3, 4, 4]), &device);
        for format in ALL_OUTPUT_FORMATS {
            let (bytes, floats, width, height, written) =
                decode_rgb(tensor.clone(), format, None, false, None, 0)
                    .unwrap_or_else(|error| panic!("{format:?}: {error}"));
            assert_eq!((width, height), (4, 4));
            assert_eq!(written, None);
            assert_eq!(bytes.len(), 4 * 4 * format.bytes_per_pixel());
            assert_eq!(
                floats.is_some(),
                format.is_raw_output() && format != OutputFormat::PackedRgb
            );
            // The GPU-quantize path must be byte-identical to the f32 path
            // for every u8 format (here run on ndarray, same arithmetic).
            if !format.is_raw_output() || format == OutputFormat::PackedRgb {
                let (gpu_bytes, gpu_floats, gw, gh, gpu_written) =
                    decode_rgb(tensor.clone(), format, None, true, None, 0)
                        .unwrap_or_else(|error| panic!("{format:?} gpu: {error}"));
                assert_eq!((gw, gh), (width, height));
                assert_eq!(gpu_written, None);
                assert_eq!(gpu_bytes, bytes, "{format:?} gpu path differs");
                assert!(gpu_floats.is_none());

                // Writing into a caller buffer must produce exactly the same
                // bytes with no host Vec allocated, for both decode paths.
                for quantize in [false, true] {
                    let mut out = vec![0u8; bytes.len()];
                    let (direct, _, dw, dh, direct_written) =
                        decode_rgb(tensor.clone(), format, None, quantize, Some(&mut out), 0)
                            .unwrap_or_else(|error| panic!("{format:?} direct: {error}"));
                    assert_eq!((dw, dh), (width, height));
                    assert_eq!(direct_written, Some(bytes.len()));
                    assert!(direct.is_empty(), "{format:?}: host Vec must be empty");
                    assert_eq!(
                        out.as_slice(),
                        bytes.as_ref(),
                        "{format:?}: direct write differs"
                    );
                }
            }
        }
        // Rotation commutes with quantization: rotating the u8 planes after
        // quantizing equals rotating f32 first, then quantizing.
        for mode in 1..=3 {
            let (cpu_bytes, ..) = decode_rgb(
                tensor.clone(),
                OutputFormat::Bgra,
                Some(mode),
                false,
                None,
                0,
            )
            .unwrap();
            let (gpu_bytes, ..) = decode_rgb(
                tensor.clone(),
                OutputFormat::Bgra,
                Some(mode),
                true,
                None,
                0,
            )
            .unwrap();
            assert_eq!(gpu_bytes, cpu_bytes, "rotate mode {mode}");
        }
    }

    #[test]
    fn processes_every_supported_profile() {
        for kind in PipelineKind::ALL {
            // The non-display chains have no generated model and no FHD
            // display output; they run at the canonical geometry in their own
            // tests (`no_stats_chain_runs_without_stats_outputs`,
            // `stats_only_chain_runs_without_a_display_output`).
            if matches!(kind, PipelineKind::FusedNoStats | PipelineKind::StatsOnly) {
                continue;
            }
            let (output, stats) = process(kind, OutputFormat::Bgra)
                .unwrap_or_else(|error| panic!("{}: {error}", kind.label()));
            assert_eq!((output.width, output.height), (WIDTH / 2, HEIGHT / 2));
            assert_eq!(
                output.data.len(),
                (WIDTH / 2) as usize * (HEIGHT / 2) as usize * 4
            );
            let stats = stats
                .unwrap_or_else(|| panic!("{}: one run must leave stats pending", kind.label()));
            assert!(stats.calibration.is_some());
            assert!(stats.channel_means.is_some());
            assert!(stats.zone_stats.is_some());
            assert_eq!(stats.tone_stats.is_some(), kind != PipelineKind::Lite);
            assert_eq!(
                stats.histogram.is_some(),
                matches!(kind, PipelineKind::Heavy | PipelineKind::Fused)
            );
        }
    }

    #[test]
    fn stats_are_deferred_until_taken() {
        let pipeline = build_pipeline(PipelineKind::Lite);
        let raw = raw_frame();
        let mut params = ProcessParams::new(WIDTH, HEIGHT, &raw);
        params.sensor_max = 4095.0;
        let controller = Mutex::new(IspController::new());

        pipeline
            .run(&params, &IspParams::identity(), &controller)
            .expect("first run");
        let stats = wait_stats(&pipeline).expect("pending stats");
        assert!(stats.calibration.is_some());
        assert!(pipeline
            .take_pending_stats()
            .expect("empty readback")
            .is_none());
    }

    #[test]
    fn stats_cadence_skips_unmeasured_frames() {
        let pipeline = build_pipeline(PipelineKind::Lite);
        pipeline.set_stats_stride(2);
        let raw = raw_frame();
        let mut params = ProcessParams::new(WIDTH, HEIGHT, &raw);
        params.sensor_max = 4095.0;
        let controller = Mutex::new(IspController::new());

        // Frame 0 is measured.
        pipeline
            .run(&params, &IspParams::identity(), &controller)
            .expect("first run");
        assert!(wait_stats(&pipeline).is_some());
        // Frame 1 is skipped: its stats tensors are dropped, not read back.
        pipeline
            .run(&params, &IspParams::identity(), &controller)
            .expect("second run");
        assert!(pipeline.take_pending_stats().expect("readback").is_none());
        // Frame 2 is measured again.
        pipeline
            .run(&params, &IspParams::identity(), &controller)
            .expect("third run");
        assert!(wait_stats(&pipeline).is_some());
    }

    #[test]
    fn disabled_stats_skip_the_readback_entirely() {
        let pipeline = build_pipeline(PipelineKind::Lite);
        pipeline.set_stats_enabled(false);
        let raw = raw_frame();
        let mut params = ProcessParams::new(WIDTH, HEIGHT, &raw);
        params.sensor_max = 4095.0;
        // A scene change forces a measurement on an enabled pipeline; the
        // disabled one must still drop it.
        params.scene_change = 0.5;
        let controller = Mutex::new(IspController::new());

        pipeline
            .run(&params, &IspParams::identity(), &controller)
            .expect("run");
        assert!(
            !pipeline.stats_inflight.load(Ordering::Acquire),
            "a disabled stats readback must not spawn a reader thread"
        );
        assert!(pipeline.take_pending_stats().expect("readback").is_none());
    }

    #[test]
    fn scene_change_overrides_the_stats_cadence() {
        let pipeline = build_pipeline(PipelineKind::Lite);
        pipeline.set_stats_stride(100);
        let raw = raw_frame();
        let mut params = ProcessParams::new(WIDTH, HEIGHT, &raw);
        params.sensor_max = 4095.0;
        let controller = Mutex::new(IspController::new());

        // Frame 0 is measured by the modulo cadence.
        pipeline
            .run(&params, &IspParams::identity(), &controller)
            .expect("first run");
        assert!(wait_stats(&pipeline).is_some());

        // Frame 1 would be skipped by the 100-frame cadence, but the
        // controller's scene-change flag forces a measurement.
        params.scene_change = 0.5;
        pipeline
            .run(&params, &IspParams::identity(), &controller)
            .expect("second run");
        assert!(wait_stats(&pipeline).is_some());

        // Frame 2 is steady again: the cadence skips it.
        params.scene_change = 0.0;
        pipeline
            .run(&params, &IspParams::identity(), &controller)
            .expect("third run");
        assert!(pipeline.take_pending_stats().expect("readback").is_none());
    }

    #[test]
    fn processes_every_output_format() {
        let raw = raw_frame();
        for format in ALL_OUTPUT_FORMATS {
            let pipeline = build_pipeline(PipelineKind::Lite);
            let mut params = ProcessParams::new(WIDTH, HEIGHT, &raw);
            params.sensor_max = 4095.0;
            params.output_format = format;
            let controller = Mutex::new(IspController::new());
            let output = pipeline
                .run(&params, &IspParams::identity(), &controller)
                .unwrap_or_else(|error| panic!("{format:?}: {error}"));
            assert_eq!(
                output.data.len(),
                (WIDTH / 2) as usize * (HEIGHT / 2) as usize * format.bytes_per_pixel()
            );
            assert_eq!(
                output.float_data.is_some(),
                format.is_raw_output() && format != OutputFormat::PackedRgb
            );
        }
    }

    #[test]
    fn rejects_warp_runtime_inputs() {
        let pipeline = build_pipeline(PipelineKind::Lite);
        let raw = raw_frame();
        let grid = [0.0f32; 2];
        let mut params = ProcessParams::new(WIDTH, HEIGHT, &raw);
        params.warp_grid = Some(&grid);
        let controller = Mutex::new(IspController::new());
        let Err(error) = pipeline.run(&params, &IspParams::identity(), &controller) else {
            panic!("warp inputs must fail")
        };
        assert!(error.to_string().contains("no WarpGrid inputs"));
    }

    #[test]
    fn rejects_malformed_tensor_bindings() {
        assert!(decode_spec(11, &[1], None).is_err());
        assert!(shape::<2>(&[2, 2, 2], 4).is_err());
        assert!(shape::<4>(&[1, 3, 2, 2], 16).is_err());
    }
}
