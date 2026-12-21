//! Frame types shared by every engine: pixel data plus 3A metadata and
//! timing.
//!
//! Moved down from `cam_isp::pipeline::types::frame` in Phase 3 of the
//! cam-burn / cam-isp decoupling. cam-isp keeps `pub use cam_types::frame::*`
//! so `cam_isp::pipeline::IspFrame` etc. continue to work.
//!
//! See `docs/architecture/BURN_CAM_ISP_DECOUPLING.md`, Phase 3.

use crate::frame_bytes::FrameBytes;
use crate::frame_metadata::FrameMetadata;
use crate::isp_params::IspParams;
use crate::stats::{expand_histogram_to_256, normalize_histogram_counts};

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
    pub format: crate::FrameFormat,
    /// Raw float data (only for FloatRgb/FloatBgra formats)
    pub float_data: Option<Vec<f32>>,
    /// Auxiliary outputs (statistics, metadata)
    pub aux: Option<IspAuxOutput>,
    /// Per-frame ISP parameters from controller (WB, CCM, tone, etc.)
    pub params: IspParams,
    /// Capture timestamp from sensor (ns since epoch, monotonic).
    pub timestamp_ns: u64,
    /// Frame preparation duration (ns) - time from capture to inference input ready.
    ///
    /// For the tract engine this is the parameter-overhead + frame-tensor
    /// construction window that precedes `plan.run()`. For engines that stage
    /// parameters ahead of the capture (prepare pipelining) it can be zero on
    /// the hot path.
    pub prep_duration_ns: u64,
    /// Inference duration (ns) - `plan.run()` only, not input construction or
    /// output decode.
    pub inference_duration_ns: u64,
    /// Output decode duration (ns) - decoding the plan's display tensor into
    /// the presenter's byte layout.
    pub post_duration_ns: u64,
    /// Total pipeline duration (ns) - prep + inference + post.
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
    pub fn new(width: u32, height: u32, format: crate::FrameFormat) -> Self {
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
            post_duration_ns: 0,
            total_duration_ns: 0,
            external_data: None,
        }
    }

    /// Build a frame whose pixels live in caller-owned memory.
    ///
    /// `new()` would allocate `width * height * 4` bytes that the zero-copy
    /// branch immediately discards; at 4K that is a pointless ~33 MB resident
    /// allocation per frame. The caller sets `external_data` afterwards.
    pub fn new_external(width: u32, height: u32, format: crate::FrameFormat) -> Self {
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
            post_duration_ns: 0,
            total_duration_ns: 0,
            external_data: None,
        }
    }

    /// The frame's metadata in the common engine-neutral format.
    ///
    /// This is the neural engine's input stage — **stats → metadata**, the
    /// reverse of the image engine's `metadata → stats`. The engine's
    /// measured statistics (`aux`) are preferred; when the frame carries
    /// none (or `stats_measured` is false), a luminance histogram is parsed
    /// from the pixel buffer so a caller-built frame still yields usable
    /// metadata.
    ///
    /// The histogram is canonicalized to [`FrameMetadata`]'s contract (256
    /// fractions summing to 1.0; coarse 16-bin readbacks are expanded) and
    /// the derived fields are filled from it unless the engine measured
    /// them.
    ///
    /// [`FrameMetadata`]: crate::frame_metadata::FrameMetadata
    pub fn metadata(&self) -> FrameMetadata {
        let Some(aux) = self.aux.as_ref().filter(|aux| aux.stats_measured) else {
            return Self::metadata_from_pixels(&self.data, self.format, self.timestamp_ns);
        };

        let mut bins = aux.histogram.clone().unwrap_or_default();
        if bins.is_empty() {
            bins = luma_histogram_from_pixels(&self.data, self.format);
        }
        let mut histogram = expand_histogram_to_256(&bins);
        normalize_histogram_counts(&mut histogram);

        let mut metadata = FrameMetadata::from_histogram(histogram);
        metadata.timestamp_ns = self.timestamp_ns;
        // Sanitize against a corrupt readback (un-clamped engine, partial
        // stats write): the projection emits cct/wb_gains verbatim and the
        // plugin divides by 10 000 without clamping, so only finite,
        // positive values are accepted — anything else drops and the
        // neutral defaults apply.
        metadata.cct = aux.cct.filter(|cct| cct.is_finite() && *cct > 0.0);
        let wb_gains = aux
            .wb_gains
            .filter(|gains| gains.iter().all(|gain| gain.is_finite() && *gain > 0.0));
        metadata.wb_gains = wb_gains;
        // The measured gains are the best available AWB estimate.
        metadata.awb_gains = wb_gains;
        metadata.derive_missing();
        metadata
    }

    /// The same input stage as [`IspFrame::metadata`] from pixel bytes alone.
    ///
    /// An engine's `process` receives per-frame params carrying pixels but no
    /// frame to read aux statistics from; this parses the luma histogram from
    /// `data`, canonicalizes it and fills the derived fields, without owning
    /// or copying the buffer.
    pub fn metadata_from_pixels(
        data: &[u8],
        format: crate::FrameFormat,
        timestamp_ns: u64,
    ) -> FrameMetadata {
        let bins = luma_histogram_from_pixels(data, format);
        let mut histogram = expand_histogram_to_256(&bins);
        normalize_histogram_counts(&mut histogram);

        let mut metadata = FrameMetadata::from_histogram(histogram);
        metadata.timestamp_ns = timestamp_ns;
        metadata.derive_missing();
        metadata
    }
}

/// Parse a 256-bin luminance histogram from raw pixel bytes, as counts.
///
/// The sampling matches what the neural controller did inline before the
/// metadata format unification: RAW16 little-endian high byte for
/// `RawSensor`, one byte per stride step otherwise. An empty buffer yields
/// all-zero counts — "not measured", which normalization leaves untouched.
fn luma_histogram_from_pixels(data: &[u8], format: crate::FrameFormat) -> Vec<f32> {
    let mut counts = vec![0u32; crate::frame_metadata::HISTOGRAM_BINS];
    if data.is_empty() {
        return counts.into_iter().map(|count| count as f32).collect();
    }

    let bytes_per_pixel = match format {
        crate::FrameFormat::RawSensor => 2,
        crate::FrameFormat::Raw10 => 1,
        crate::FrameFormat::Raw12 => 1,
        _ => 4,
    };

    let step = bytes_per_pixel.max(1);
    for i in (0..data.len()).step_by(step) {
        let val = if bytes_per_pixel == 2 && i + 1 < data.len() {
            let raw = (data[i] as u16) | ((data[i + 1] as u16) << 8);
            (raw >> 8) as u8
        } else {
            data[i]
        };
        counts[val as usize] += 1;
    }

    counts.into_iter().map(|count| count as f32).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::frame_bytes::FrameBytes;

    #[test]
    fn metadata_prefers_engine_stats_and_expands_coarse_histograms() {
        let mut aux = IspAuxOutput::default();
        let mut coarse = vec![0.0f32; 16];
        coarse[0] = 1.0;
        aux.histogram = Some(coarse);
        aux.wb_gains = Some([2.0, 1.0, 0.5]);
        aux.cct = Some(3_200.0);

        let frame = IspFrame {
            aux: Some(aux),
            ..IspFrame::new(4, 4, crate::FrameFormat::RawSensor)
        };
        let metadata = frame.metadata();

        assert_eq!(
            metadata.histogram.len(),
            crate::frame_metadata::HISTOGRAM_BINS
        );
        let total: f32 = metadata.histogram.iter().sum();
        assert!((total - 1.0).abs() < 1e-5, "total={total}");
        // Coarse bin 0 spreads over fine bins 0..=16, each 1/16.
        assert!((metadata.histogram[0] - 1.0 / 16.0).abs() < 1e-6);
        assert_eq!(metadata.wb_gains, Some([2.0, 1.0, 0.5]));
        assert_eq!(metadata.cct, Some(3_200.0));
        assert!(metadata.is_measured());
        // Derived from the measured histogram, not defaulted.
        assert!(metadata.brightness.unwrap() < 0.1);
    }

    #[test]
    fn metadata_falls_back_to_the_pixel_histogram_without_stats() {
        let mut frame = IspFrame::new(4, 4, crate::FrameFormat::RawSensor);
        // RAW16 words of 0x8080 -> high byte 128 for every pixel.
        frame.data = FrameBytes::from(vec![0x80u8; 4 * 4 * 2]);
        let metadata = frame.metadata();

        assert!(metadata.is_measured());
        assert!((metadata.brightness.unwrap() - 128.0 / 255.0).abs() < 1e-6);
        // Nothing was measured but the pixels: no invented wb gains.
        assert_eq!(metadata.wb_gains, None);
        // Warm/cool balance is empty -> neutral ratio -> 6000 K.
        assert_eq!(metadata.cct, Some(6_000.0));
    }

    #[test]
    fn metadata_ignores_stats_that_were_not_measured() {
        let mut aux = IspAuxOutput::default();
        aux.stats_measured = false;
        aux.histogram = Some(vec![1.0; 16]);
        aux.wb_gains = Some([9.0, 9.0, 9.0]);

        let mut frame = IspFrame::new(2, 1, crate::FrameFormat::RawSensor);
        // Two RAW16 words with high byte 64.
        frame.data = FrameBytes::from(vec![0x40u8; 4]);
        frame.aux = Some(aux);

        let metadata = frame.metadata();
        assert_eq!(metadata.wb_gains, None);
        assert!((metadata.brightness.unwrap() - 64.0 / 255.0).abs() < 1e-6);
    }

    #[test]
    fn metadata_of_an_empty_frame_reports_not_measured() {
        let mut frame = IspFrame::new(2, 2, crate::FrameFormat::RawSensor);
        // No pixels at all (new() would zero-fill a measurable all-black
        // histogram).
        frame.data = FrameBytes::default();
        let metadata = frame.metadata();

        assert!(!metadata.is_measured());
        // Derived fields fall back to the neutral defaults.
        assert_eq!(
            metadata.brightness,
            Some(crate::frame_metadata::DEFAULT_BRIGHTNESS)
        );
    }

    #[test]
    fn frame_phase_timings_accumulate_and_saturate() {
        let timings = FramePhaseTimings {
            setup_ns: 10,
            tensor_upload_ns: 20,
            inference_ns: 30,
            output_meta_ns: 40,
            output_copy_ns: 50,
            readback_ns: 60,
        };

        assert_eq!(timings.prefill_ns(), 30);
        assert_eq!(timings.output_ns(), 90);
        assert_eq!(timings.visible_ns(), 150);
        assert_eq!(timings.total_ns(), 210);

        let saturated = FramePhaseTimings {
            setup_ns: u64::MAX,
            tensor_upload_ns: 1,
            ..FramePhaseTimings::default()
        };
        assert_eq!(saturated.prefill_ns(), u64::MAX);
    }

    #[test]
    fn new_external_has_no_owned_pixel_buffer() {
        let frame = IspFrame::new_external(1920, 1080, crate::FrameFormat::Rgba8888);
        assert!(frame.data.is_empty());
        assert_eq!(frame.width, 1920);
        assert_eq!(frame.height, 1080);
        assert_eq!(frame.format, crate::FrameFormat::Rgba8888);
        assert!(frame.external_data.is_none());
        assert!(frame.float_data.is_none());
        assert!(frame.aux.is_none());
        assert_eq!(frame.total_duration_ns, 0);
    }

    #[test]
    fn aux_default_marks_stats_as_measured() {
        let aux = IspAuxOutput::default();
        assert!(aux.stats_measured);
        assert!(aux.histogram.is_none());
        assert!(aux.wb_gains.is_none());
        assert!(aux.timing.is_none());
    }

    #[test]
    fn metadata_from_pixels_uses_raw16_high_byte() {
        // 4 RAW16 pixels, high bytes 0x00, 0x40, 0x80, 0xFF.
        let data = vec![0x00, 0x00, 0x34, 0x40, 0x56, 0x80, 0x78, 0xFF];
        let metadata = IspFrame::metadata_from_pixels(&data, crate::FrameFormat::RawSensor, 99);

        assert_eq!(metadata.timestamp_ns, 99);
        assert!(metadata.is_measured());
        // Mean of 0, 64, 128, 255 = 111.75.
        let expected = (111.75f32 / 255.0).clamp(0.0, 1.0);
        assert!((metadata.brightness.unwrap() - expected).abs() < 1e-5);
        assert_eq!(metadata.wb_gains, None);
    }
}
