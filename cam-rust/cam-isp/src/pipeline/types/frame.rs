//! Frame types shared by every engine: pixel data plus 3A metadata and
//! timing. Split out of `types/mod.rs`; re-exported from the parent module.

use super::*;
use cam_types::frame_bytes::FrameBytes;

/// Fine-grained engine phase durations (nanoseconds) for one frame.
///
/// `IspFrame::prep_duration_ns` / `inference_duration_ns` are the coarse
/// contract. This struct splits them so the visible path can be separated from
/// work that is deliberately deferred: camera fill and 3A readback are not in
/// here because they live outside the engine, but every phase the engine owns
/// is, so a caller can see how much of the frame is actually `runSession`.
#[derive(Debug, Clone, Copy, Default, PartialEq, Eq)]
pub struct FramePhaseTimings {
    /// Controller snapshot and session/slot selection before tensor upload.
    pub setup_ns: u64,
    /// Runtime metadata tensor uploads (`copyFromHostTensor` flushes).
    pub tensor_upload_ns: u64,
    /// MNN `runSession` — the GPU dispatch itself.
    pub inference_ns: u64,
    /// Output tensor shape/format resolution after inference.
    pub output_meta_ns: u64,
    /// Output pixel copy (or external-buffer handoff) to the returned frame.
    pub output_copy_ns: u64,
    /// Deferred 3A statistics readback, filled in by `MnnEngine::process` /
    /// reportable from `StagedFinish` for staged callers.
    pub readback_ns: u64,
}

impl FramePhaseTimings {
    /// Everything done before the frame is ready for inference.
    pub fn prefill_ns(&self) -> u64 {
        self.setup_ns.saturating_add(self.tensor_upload_ns)
    }

    /// Output handling on the visible path (before presentation).
    pub fn output_ns(&self) -> u64 {
        self.output_meta_ns.saturating_add(self.output_copy_ns)
    }

    /// Phases that sit on the visible critical path.
    ///
    /// Readback is excluded: staged callers present the frame before paying it.
    pub fn visible_ns(&self) -> u64 {
        self.prefill_ns()
            .saturating_add(self.inference_ns)
            .saturating_add(self.output_ns())
    }

    /// All engine-owned phases, including deferred readback.
    pub fn total_ns(&self) -> u64 {
        self.visible_ns().saturating_add(self.readback_ns)
    }
}

/// Auxiliary outputs from ISP processing.
///
/// Contains statistics and metadata extracted during pipeline processing.
/// These are used for 3A (AE, AWB, AF) control and diagnostics.
///
/// # Usage
///
/// ```rust,ignore
/// let frame = engine.process(&params)?;
/// if let Some(aux) = frame.aux_output {
///     println!("AE gain: {:?}", aux.ae_gain);
///     println!("AWB gains: {:?}", aux.wb_gains);
/// }
/// ```
#[derive(Debug, Clone)]
pub struct IspAuxOutput {
    /// RGB channel means for AWB statistics
    pub channel_means: Option<[f32; 3]>,
    /// Tone curve statistics
    pub tone_stats: Option<[f32; 3]>,
    /// White balance gains [R, G, B]
    pub wb_gains: Option<[f32; 3]>,
    /// RGB histogram (256 bins per channel)
    pub histogram: Option<Vec<f32>>,
    /// Zone statistics for AE metering
    pub zone_stats: Option<Vec<f32>>,
    /// Focus metric (higher = sharper)
    pub focus_metric: Option<f32>,
    /// Correlated color temperature (Kelvin)
    pub cct: Option<f32>,
    /// Auto-exposure gain
    pub ae_gain: Option<f32>,
    /// Calibration statistics `[24]` from quad-level Bayer analysis.
    pub calibration_stats: Option<[f32; 24]>,
    /// Scene classification for adaptive ISP.
    pub scene_category: Option<String>,
    /// AF phase display string.
    pub af_phase: Option<String>,
    /// Current VCM lens position.
    pub vcm_position: Option<i32>,
    /// EIS compensation `[dx_px, dy_px, roll_deg]`.
    pub eis_compensation: Option<[f32; 3]>,
    /// Whether this frame carried 3A statistics at all.
    ///
    /// `false` means the engine skipped the statistics readback for this frame —
    /// the stats run at a fraction of the frame rate, so most frames have none.
    /// Every `Option` field above is `None` in that case, which is also what a
    /// *tensor that failed to read* looks like; this flag is what tells a consumer
    /// "nothing to update" from "something broke".
    ///
    /// Defaults to `true` so a frame from a chain that always measures (and any
    /// caller-built frame) keeps its old meaning.
    pub stats_measured: bool,
    /// Fine-grained engine timing, when the engine reports it.
    ///
    /// `None` for engines that only fill the coarse `IspFrame` durations.
    pub timing: Option<FramePhaseTimings>,
}

/// ISP frame carrying pixel data.
///
/// Output from `IspEngine::process()`. Contains the processed image
/// and optional auxiliary outputs (statistics, metadata).
///
/// # Layout
///
/// ```text
/// IspFrame {
///     data: FrameBytes     // Pixel data (format depends on OutputFormat)
///     width: u32           // Width in pixels
///     height: u32          // Height in pixels
///     format: FrameFormat  // Pixel format
///     float_data: Option   // Raw float data (if FloatRgb/FloatBgra)
///     aux: Option          // Statistics and metadata
///     timestamp_ns: u64    // Sensor capture timestamp
///     *_duration_ns: u64   // Performance timing
/// }
/// ```
#[derive(Debug, Clone)]
pub struct IspFrame {
    /// Processed pixel data.
    ///
    /// Shared, mapping- or heap-backed bytes ([`FrameBytes`]): reads go
    /// through `Deref<Target = [u8]>`, owned moves to `Vec<u8>`
    /// boundaries use `into_vec()`, and producers that build a `Vec`
    /// wrap it with `FrameBytes::from`.
    pub data: FrameBytes,
    /// Width in pixels
    pub width: u32,
    /// Height in pixels
    pub height: u32,
    /// Pixel format of output data
    pub format: FrameFormat,
    /// Raw float data (only for FloatRgb/FloatBgra formats)
    pub float_data: Option<Vec<f32>>,
    /// Auxiliary outputs (statistics, metadata)
    pub aux: Option<IspAuxOutput>,
    /// Per-frame ISP parameters from controller (WB, CCM, tone, etc.)
    pub params: IspParams,
    /// Capture timestamp from sensor (ns since epoch, monotonic).
    pub timestamp_ns: u64,
    /// Frame preparation duration (ns) - time from capture to inference input ready.
    pub prep_duration_ns: u64,
    /// Inference duration (ns).
    pub inference_duration_ns: u64,
    /// Total pipeline duration (ns).
    pub total_duration_ns: u64,
    /// Optional externally-owned buffer that MNN wrote into directly.
    ///
    /// When zero-copy inference is used (`ProcessParams.output_buffer`),
    /// MNN writes the result into the caller's buffer instead of the
    /// engine's heap-allocated `data`. This field holds a pointer + length
    /// into that external memory, and `data` will be empty.
    ///
    /// SAFETY: The pointer must remain valid for the lifetime of the frame
    /// consumer; the engine does not own this memory.
    pub external_data: Option<ExternalBuffer>,
}

/// An externally-owned byte buffer that is not `Send`/`Sync` by virtue of
/// containing a raw pointer, but is explicitly marked `Send` because the
/// caller guarantees the buffer outlives any frame that references it.
///
/// Used for zero-copy inference output: MNN writes into caller-provided
/// memory (e.g. an `AHardwareBuffer` or memfd) and the engine hands back
/// a descriptor instead of copying pixels.
#[derive(Debug, Clone)]
pub struct ExternalBuffer {
    pub ptr: *mut u8,
    pub len: usize,
}

// The buffer is owned by the caller (Android HAL, memfd, CMA, etc.) and
// its lifetime is managed externally, so it is safe to move between threads
// as long as the caller guarantees it outlives the frame.
unsafe impl Send for ExternalBuffer {}
unsafe impl Sync for ExternalBuffer {}

impl Default for IspAuxOutput {
    /// Everything empty except `stats_measured`, which defaults to `true`.
    ///
    /// The derive would give `false`, and a chain that never sets the flag would
    /// then look like one that never measured — silently freezing the 3A loop.
    fn default() -> Self {
        Self {
            channel_means: None,
            tone_stats: None,
            wb_gains: None,
            histogram: None,
            zone_stats: None,
            focus_metric: None,
            cct: None,
            ae_gain: None,
            calibration_stats: None,
            scene_category: None,
            af_phase: None,
            vcm_position: None,
            eis_compensation: None,
            stats_measured: true,
            timing: None,
        }
    }
}

impl IspFrame {
    pub fn new(width: u32, height: u32, format: FrameFormat) -> Self {
        // A refused anonymous mapping at frame size is an OOM in all but
        // name (the kernel would not give the process the pages the old
        // `vec![0u8; ..]` asked for either), so panic here rather than
        // thread a `Result` through every engine. A fallible `try_new`
        // is the follow-up if any caller ever needs graceful degradation.
        let data = FrameBytes::zeroed((width * height * 4) as usize)
            .expect("IspFrame::new: frame mapping failed (treated as OOM)");
        Self {
            data,
            width,
            height,
            format,
            float_data: None,
            aux: None,
            params: IspParams::default(),
            timestamp_ns: 0,
            prep_duration_ns: 0,
            inference_duration_ns: 0,
            total_duration_ns: 0,
            external_data: None,
        }
    }

    /// Build a frame whose pixels live in caller-owned memory.
    ///
    /// `new()` would allocate `width * height * 4` bytes that the zero-copy
    /// branch immediately discards; at 4K that is a pointless ~33 MB resident
    /// allocation per frame. The caller sets `external_data` afterwards.
    pub fn new_external(width: u32, height: u32, format: FrameFormat) -> Self {
        Self {
            data: FrameBytes::default(),
            width,
            height,
            format,
            float_data: None,
            aux: None,
            params: IspParams::default(),
            timestamp_ns: 0,
            prep_duration_ns: 0,
            inference_duration_ns: 0,
            total_duration_ns: 0,
            external_data: None,
        }
    }
}
