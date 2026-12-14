//! Sensor identity, capture sizes and capabilities.

/// Sensor properties that shape how frames must be interpreted.
#[derive(Debug, Clone, PartialEq)]
pub struct SensorInfo {
    /// Active array width in pixels.
    pub width: i32,
    /// Active array height in pixels.
    pub height: i32,
    /// CFA phase, one of [`RGGB`], [`GRBG`], [`GBRG`], [`BGGR`].
    pub bayer_pattern: i32,
    /// Sensor orientation in degrees (0, 90, 180, 270) clockwise from
    /// the device's natural orientation. Matches
    /// `ACAMERA_SENSOR_INFO_ORIENTATION`.
    pub sensor_orientation: i32,
    /// Full-well capacity: the sample value the sensor saturates at.
    pub sensor_max: f32,
    /// Black level per Bayer channel `[R, Gr, Gb, B]` in raw sensor counts.
    pub black_level: [f32; 4],
    /// `true` when the camera advertises the RAW capability.
    pub raw_supported: bool,
    /// Stream geometry to create the reader at, chosen from the camera's own
    /// advertised RAW16 configurations (see [`capture_size_candidates`]).
    pub capture: CaptureSize,
    /// Advertised RAW16 output sizes that fit the capture budget, largest
    /// first. Empty when the camera publishes no usable list.
    pub sizes: Vec<CaptureSize>,
}

/// A capture geometry the sensor can actually deliver.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct CaptureSize {
    /// Reader width in pixels (always even).
    pub width: i32,
    /// Reader height in pixels (always even).
    pub height: i32,
}
