//! Shared `ProcessParams` construction for integration tests.
//!
//! The suite duplicated exhaustive `ProcessParams` literals across dozens of
//! probes; these helpers are the single place a test builds its params, so a
//! future field addition touches the helper, not every probe.

use cam_isp::engine::{OutputFormat, ProcessParams};

/// Baseline params for a packed RAW16 synthetic frame — the values every
/// probe in the suite converged on, i.e. `ProcessParams::new`'s defaults:
/// `sensor_max` 1023.0, packed stride (`stride_width = width`,
/// `input_row_stride = width * 2`), target = input size, default tone,
/// `OutputFormat::Bgra`, no controller coefficients, no zero-copy handles.
/// Delegates to the library constructor so the field set can never drift
/// from it.
pub fn default_params(width: u32, height: u32, buf: &[u8]) -> ProcessParams<'_> {
    ProcessParams::new(width, height, buf)
}

/// Builder for the overrides tests actually vary on top of [`default_params`].
pub struct Builder<'a> {
    params: ProcessParams<'a>,
}

impl<'a> Builder<'a> {
    pub fn new(width: u32, height: u32, buf: &'a [u8]) -> Self {
        Self {
            params: default_params(width, height, buf),
        }
    }

    /// Displayed-picture format. Engines interpret this differently: CpuEngine
    /// always writes u8 BGRA; MNN writes the graph's native layout for
    /// `Float*` formats. See `frames::frame_mean`.
    pub fn with_output_format(mut self, format: OutputFormat) -> Self {
        self.params.output_format = format;
        self
    }

    /// CFA arrangement of `buf` (0=RGGB .. 3=BGGR). Frames from
    /// `cam_isp::synth_bayer` are RGGB; probes keep whatever literal they used
    /// before.
    pub fn with_bayer_pattern(mut self, pattern: i32) -> Self {
        self.params.bayer_pattern = pattern;
        self
    }

    pub fn build(self) -> ProcessParams<'a> {
        self.params
    }
}
