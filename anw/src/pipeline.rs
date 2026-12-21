//! Adapter between the camera capture path and the `cam-isp` pipeline.
//!
//! Frames arrive as little-endian `u16` Bayer samples; the engine's
//! `ProcessParams` wants a byte buffer plus the sensor's full-well value. The
//! frame exposes its samples as a byte slice directly, so this module only
//! supplies the shared graph/display configuration.

use cam_isp::engine::{OutputFormat, ProcessParams};

/// The output format both the graph and the engine must agree on.
///
/// `PackedRgb` is the production path: the fused `isp.display_uint32_bgra`
/// shader writes one INT32 word per two pixels, whose bytes are already
/// little-endian BGRA. The host presents them directly, with no plane
/// interleave and no per-pixel conversion. Float RGB is not a camera-preview
/// format — it leaves the display in the graph's float tail and needs a host
/// conversion path that hides readback errors.
///
/// This is shared so the graph's `DisplayBlock` and `ProcessParams` cannot
/// disagree: a mismatch is silent, because the frame keeps the right length and
/// `present()` still returns `Ok`.
pub const OUTPUT_FORMAT: OutputFormat = OutputFormat::PackedRgb;

/// Format the engine is asked to decode for the camera preview.
///
/// Both engines now emit the same layout: `PackedRgb`, one BGRA word per
/// pixel (4 bytes), which is exactly what the fused
/// `isp.display_uint32_bgra` shader writes and what `present()` consumes.
/// Burn packs it on the GPU at runtime so its readback is 4 bytes/pixel
/// instead of the 12 bytes/pixel of the three f32 planes.
pub const ENGINE_OUTPUT_FORMAT: OutputFormat = OUTPUT_FORMAT;

/// Description of the sensor the pipeline is being driven from.
#[derive(Debug, Clone, Copy)]
pub struct PipelineConfig {
    /// Full-well capacity of the sensor.
    pub sensor_max: f32,
    /// Black level per Bayer channel `[R, Gr, Gb, B]` in raw sensor counts.
    pub black_level: [f32; 4],
    /// CFA phase, as the ISP's `bayer_pattern` encoding.
    pub bayer_pattern: i32,
    /// Input extent the pipeline graph was built for (the sensor's active
    /// array), or `None` when unknown. Synthetic frame sources use it so their
    /// frames match the fixed input geometry every ISP block is sized from.
    pub input_geometry: Option<(u32, u32)>,
}

impl PipelineConfig {
    /// Whether the engine emits planar f32 RGB rather than bytes.
    ///
    /// The production path emits packed RGB (BGRA bytes), so this is always
    /// false; the flag keeps the frame loop from duplicating the format choice.
    pub fn float_output(&self) -> bool {
        false
    }

    /// Build `ProcessParams` for one frame.
    ///
    /// # Panics
    /// Never — but the returned params borrow `staged`, so the caller must
    /// keep the staging buffer alive across the `process` call.
    pub fn params<'a>(
        &self,
        width: u32,
        height: u32,
        staged: &'a [u8],
        ts_ns: u64,
    ) -> ProcessParams<'a> {
        let mut params = ProcessParams::new(width, height, staged);
        params.sensor_max = self.sensor_max;
        params.bayer_pattern = self.bayer_pattern;
        // Black level from the sensor's `ACAMERA_SENSOR_BLACK_LEVEL_PATTERN`
        // drives BlcBlock / Blc50Block subtraction at the head of the chain.
        params.blc_values = Some(self.black_level);
        // See `ENGINE_OUTPUT_FORMAT`: MNN presents the fused shader's words
        // directly, while Burn host-decodes to interleaved BGRA.
        params.output_format = ENGINE_OUTPUT_FORMAT;
        params.timestamp_ns = ts_ns;
        params
    }

    /// Like [`Self::params`], but attaches a per-frame warp sampling grid
    /// (`[1, H, W, 2]`, normalized) for the warp block's EIS/GDC path.
    ///
    /// `warp_grid` must outlive the returned `ProcessParams`; the caller keeps
    /// the stabilizer's grid buffer alive across the `process` call.
    pub fn params_with_warp<'a>(
        &self,
        width: u32,
        height: u32,
        staged: &'a [u8],
        ts_ns: u64,
        warp_grid: Option<&'a [f32]>,
    ) -> ProcessParams<'a> {
        let mut params = self.params(width, height, staged, ts_ns);
        params.warp_grid = warp_grid;
        params
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::app::raw_stats;
    use crate::camera::RawFrame;
    use cam_types::mmap_buffer::MmapVec;

    #[test]
    fn frame_data_bytes_are_little_endian() {
        let frame = RawFrame {
            data: MmapVec::from_slice(&[0x0102, 0xFF00]).unwrap(),
            width: 2,
            height: 1,
            timestamp_ns: 0,
            ahb_capacity_bytes: 0,
            ahb: None,
        };
        assert_eq!(frame.data_bytes(), &[0x02, 0x01, 0x00, 0xFF]);
    }

    #[test]
    fn frame_data_bytes_of_empty_frame_are_empty() {
        let frame = RawFrame {
            data: MmapVec::empty(),
            width: 0,
            height: 0,
            timestamp_ns: 0,
            ahb_capacity_bytes: 0,
            ahb: None,
        };
        assert!(frame.data_bytes().is_empty());
    }

    #[test]
    fn ahb_skip_cpu_frame_carries_capacity_without_host_copy() {
        // The skip-CPU frame keeps the binding capacity the worker reports for
        // the AHB, with no host mapping behind it: `data` stays empty, so the
        // old ~10 MB zero-filled placeholder mapping is gone.
        let frame = RawFrame::ahb_skip_cpu(2592, 1940, 42, 2592 * 1940 * 2, None);
        assert!(frame.data.is_empty());
        assert!(frame.data_bytes().is_empty());
        assert_eq!(frame.ahb_capacity_bytes, 2592 * 1940 * 2);
        assert_eq!(frame.width, 2592);
        assert_eq!(frame.height, 1940);
        assert_eq!(frame.timestamp_ns, 42);
    }

    #[test]
    fn raw_stats_of_an_ahb_skip_cpu_frame_is_the_no_data_result() {
        // The worker's per-frame stats scan is O(1) on such a frame and
        // reports the same no-data result the zero placeholder produced.
        let frame = RawFrame::ahb_skip_cpu(64, 32, 0, 64 * 32 * 2, None);
        let stats = raw_stats(&frame.data);
        assert_eq!(stats.min, 0);
        assert_eq!(stats.max, 0);
        assert_eq!(stats.mean, 0.0);
    }

    #[test]
    fn params_carry_sensor_and_bayer() {
        let cfg = PipelineConfig {
            sensor_max: 4095.0,
            black_level: [0.0; 4],
            bayer_pattern: 2,
            input_geometry: None,
        };
        let staged = [0u8; 8];
        let p = cfg.params(2, 1, &staged, 1234);
        assert_eq!(p.sensor_max, 4095.0);
        assert_eq!(p.bayer_pattern, 2);
        assert_eq!(p.timestamp_ns, 1234);
        assert_eq!(p.output_format, ENGINE_OUTPUT_FORMAT);
        assert_eq!(p.width, 2);
        assert_eq!(p.height, 1);
        assert_eq!(p.blc_values, Some([0.0; 4]));
    }
}
