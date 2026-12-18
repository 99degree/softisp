//! The ABI between the core and a dynamically loaded neural ISP controller.
//!
//! The rectifier ("neural controller") is a small ONNX model that predicts ISP
//! parameters from frame metadata. It ships as its own shared object
//! (`libcam_rectifier.so`) so it can be rebuilt or replaced without relinking
//! the core - the same goal as the engine ABI in [`crate::dynamic`].
//!
//! Only plain data crosses the boundary: `#[repr(C)]` structs, raw pointers
//! and integers. A trait object crosses as its raw data/vtable parts
//! ([`RectifierBox`]), which is sound only while both artifacts are built by
//! the same compiler from the same sources.

use std::ffi::{c_char, c_void};

pub use crate::dynamic::LogRecord;

/// Number of luminance histogram bins in [`RectifierMetadata`].
pub const HISTOGRAM_BINS: usize = 256;

/// Number of tone-curve control points in [`RectifierParams`].
pub const TONE_CURVE_POINTS: usize = 7;

/// Revision of the host/plugin ABI.
///
/// Bumped whenever [`RectifierHost`], the crossing types or the trait layout
/// change incompatibly; the plugin refuses a host table from another revision.
pub const RECTIFIER_ABI_REVISION: u32 = 1;

/// Registry name of the factory that creates a rectifier with its default
/// pre-trained model already loaded.
pub const RECTIFIER_FACTORY: &str = "isp_rectifier";

/// Registry name of the factory that creates a rectifier with no model.
///
/// Callers that immediately load their own model use this one, so the plugin
/// does not load the default model only to replace it.
pub const RECTIFIER_UNLOADED_FACTORY: &str = "isp_rectifier_unloaded";

/// Frame metadata the core hands to the model.
///
/// Mirrors the fields of `isp_rectifier::FrameMetadata`, but as plain data:
/// the histogram is inline instead of a `Vec`, and the 3A sub-structs are
/// flattened. The plugin owns the feature-vector layout; the core only
/// measures.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct RectifierMetadata {
    /// 256-bin luminance histogram.
    pub histogram: [u32; HISTOGRAM_BINS],
    /// Correlated color temperature in Kelvin.
    pub cct: f32,
    /// White-balance gains `[R, G, B]`.
    pub wb_gains: [f32; 3],
    /// Auto-exposure exposure time, seconds.
    pub exposure_time: f32,
    /// Auto-exposure ISO gain.
    pub iso_gain: f32,
    /// Auto-exposure target brightness.
    pub target_brightness: f32,
    /// Auto-focus lens position, `0..=1`.
    pub af_position: f32,
    /// Auto-focus sharpness, `0..=1`.
    pub af_sharpness: f32,
    /// Auto-white-balance gains `[R, G, B]`.
    pub awb_gains: [f32; 3],
    /// Auto-white-balance confidence, `0..=1`.
    pub awb_confidence: f32,
    /// Frame brightness, `0..=1`.
    pub brightness: f32,
    /// Frame contrast, `0..=1`.
    pub contrast: f32,
    /// Estimated noise level, `0..=1`.
    pub noise_level: f32,
    /// Frame timestamp, nanoseconds.
    pub timestamp: u64,
}

impl Default for RectifierMetadata {
    fn default() -> Self {
        Self {
            histogram: [0; HISTOGRAM_BINS],
            cct: 0.0,
            wb_gains: [1.0; 3],
            exposure_time: 0.0,
            iso_gain: 1.0,
            target_brightness: 0.0,
            af_position: 0.0,
            af_sharpness: 0.0,
            awb_gains: [1.0; 3],
            awb_confidence: 0.0,
            brightness: 0.0,
            contrast: 0.0,
            noise_level: 0.0,
            timestamp: 0,
        }
    }
}

/// ISP parameters the model predicts.
///
/// Mirrors `isp_rectifier::ISPOptimizedParams` as fixed-size plain data. The
/// plugin clamps to the register limits before filling this.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct RectifierParams {
    /// White-balance gains `[R, G, B]`.
    pub wb_gains: [f32; 3],
    /// 3x3 color correction matrix, row-major (`ccm[row * 3 + col]`).
    pub ccm: [f32; 9],
    /// Tone curve control points.
    pub tone_curve_lut: [f32; TONE_CURVE_POINTS],
    /// Digital zoom / crop factor.
    pub zoom_factor: f32,
}

impl Default for RectifierParams {
    fn default() -> Self {
        Self {
            wb_gains: [1.0; 3],
            ccm: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            tone_curve_lut: [0.0, 0.15, 0.35, 0.5, 0.65, 0.85, 1.0],
            zoom_factor: 1.0,
        }
    }
}

/// Object-safe interface a rectifier plugin implements.
///
/// The trait lives here, beside the plain-data ABI, so the plugin does not
/// need to link the core: it is the smallest surface both sides share.
pub trait RectifierInference: Send {
    /// Whether a model is loaded and [`optimize`](Self::optimize) can run.
    fn has_model(&self) -> bool;

    /// Loads the ONNX model at `path` (NUL-terminated). Returns true on
    /// success.
    ///
    /// # Safety
    ///
    /// `path` must be a valid NUL-terminated C string.
    unsafe fn load_model(&mut self, path: *const c_char) -> bool;

    /// Loads an ONNX model from `bytes[..len]`. Returns true on success.
    ///
    /// # Safety
    ///
    /// `bytes` must point at `len` readable bytes.
    unsafe fn load_model_bytes(&mut self, bytes: *const u8, len: usize) -> bool;

    /// Runs inference. Returns 0 and fills `out` on success, negative on
    /// failure (no model, bad input, runtime error).
    fn optimize(&mut self, metadata: &RectifierMetadata, out: &mut RectifierParams) -> i32;
}

/// Raw parts of a `Box<dyn RectifierInference>`.
///
/// The controller lives in the shared object, so the host rebuilds the trait
/// object from its data and vtable pointers instead of naming the type. Both
/// sides must be built by the same compiler from the same sources for the
/// vtable to line up.
#[repr(C)]
#[derive(Clone, Copy, Debug)]
pub struct RectifierBox {
    pub data: *mut c_void,
    pub vtable: *mut c_void,
}

/// Splits a boxed trait object into the raw parts the host rebuilds it from.
///
/// # Safety
///
/// `T` must be an unsized trait object (e.g. `dyn RectifierInference`) - the
/// turbofish at every call site is mandatory: passing a `Box` of a sized type
/// leaves the vtable half uninitialized. The halves are only valid when
/// reassembled by a host built by the same compiler from the same sources.
pub unsafe fn rectifier_box<T: ?Sized>(rectifier: Box<T>) -> RectifierBox {
    debug_assert_eq!(
        std::mem::size_of::<*mut T>(),
        std::mem::size_of::<[*mut c_void; 2]>(),
        "rectifier_box needs an unsized trait object (turbofish `dyn RectifierInference`)"
    );
    let raw = Box::into_raw(rectifier);
    let [data, vtable] = unsafe { std::mem::transmute_copy::<*mut T, [*mut c_void; 2]>(&raw) };
    RectifierBox { data, vtable }
}

/// Creates one rectifier instance. Called once per registered name.
pub type RectifierFactory = unsafe extern "C" fn() -> RectifierBox;

/// Registers a factory under `name` with `priority`.
///
/// Higher priority wins when the host creates an instance.
pub type RegisterRectifier =
    unsafe extern "C" fn(name: *const c_char, priority: i32, factory: RectifierFactory);

/// The host services a loaded rectifier library may call.
#[repr(C)]
pub struct RectifierHost {
    /// Must equal [`RECTIFIER_ABI_REVISION`]; checked first by the plugin.
    pub abi_revision: u32,
    pub register: RegisterRectifier,
    pub log: LogRecord,
}

/// Exported by the rectifier shared object to publish its factory.
///
/// Returns 0 on success, negative on a bad host table.
pub type RegisterRectifiers = unsafe extern "C" fn(host: *const RectifierHost) -> i32;

#[cfg(test)]
mod tests {
    use super::*;

    struct Thing;

    impl RectifierInference for Thing {
        fn has_model(&self) -> bool {
            true
        }
        unsafe fn load_model(&mut self, _path: *const c_char) -> bool {
            true
        }
        unsafe fn load_model_bytes(&mut self, _bytes: *const u8, _len: usize) -> bool {
            true
        }
        fn optimize(&mut self, _metadata: &RectifierMetadata, out: &mut RectifierParams) -> i32 {
            *out = RectifierParams {
                zoom_factor: 2.0,
                ..RectifierParams::default()
            };
            0
        }
    }

    /// The split must be the exact inverse of the host's reassembly
    /// (`cam-isp/src/rectifier_plugin.rs`): the two words travel as
    /// (data, vtable) and rebuild the same trait object.
    #[test]
    fn rectifier_box_round_trips_through_the_halves() {
        let half = unsafe { rectifier_box::<dyn RectifierInference>(Box::new(Thing)) };
        assert!(!half.data.is_null());
        assert!(!half.vtable.is_null());
        // SAFETY: the halves came from `Box::into_raw` on a
        // `dyn RectifierInference` box above.
        unsafe {
            let raw: *mut dyn RectifierInference = std::mem::transmute([half.data, half.vtable]);
            let mut object = Box::from_raw(raw);
            let mut out = RectifierParams::default();
            assert_eq!(object.optimize(&RectifierMetadata::default(), &mut out), 0);
            assert_eq!(out.zoom_factor, 2.0);
        }
    }

    #[test]
    fn params_default_is_identity() {
        let params = RectifierParams::default();
        assert_eq!(params.wb_gains, [1.0; 3]);
        assert_eq!(params.ccm, [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]);
        assert_eq!(params.zoom_factor, 1.0);
    }
}
