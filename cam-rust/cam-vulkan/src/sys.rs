//! Minimal FFI for the standalone Vulkan RAW16→BGRA compute module.
//!
//! The module is intentionally independent of MNN. It imports AHardwareBuffer
//! handles as Vulkan external memory and binds them to `VkBuffer` objects, so
//! the input and output remain opaque byte containers.

use std::ffi::{c_char, c_float, c_int, c_void, CStr, CString, OsStr};
use std::path::PathBuf;
use std::ptr;

extern "C" {
    fn dv_context_create(cache_path: *const c_char) -> *mut c_void;
    fn dv_context_timings(ctx: *mut c_void) -> *const c_char;
    fn dv_context_destroy(ctx: *mut c_void);
    fn dv_run_ahb(
        ctx: *mut c_void,
        input_ahb: *mut c_void,
        input_len: usize,
        output_ahb: *mut c_void,
        output_len: usize,
        width: u32,
        height: u32,
        mode: u32,
    ) -> c_int;
    fn dv_last_error() -> *const c_char;
    fn dv_run_ahb_fd(
        ctx: *mut c_void,
        input_ahb: *mut c_void,
        input_len: usize,
        output_ahb: *mut c_void,
        output_len: usize,
        width: u32,
        height: u32,
        mode: u32,
    ) -> c_int;
    fn dv_run_ahb_image(
        ctx: *mut c_void,
        input_ahb: *mut c_void,
        input_len: usize,
        output_ahb: *mut c_void,
        width: u32,
        height: u32,
        mode: u32,
    ) -> c_int;
    fn dv_probe_image_ahb(
        ctx: *mut c_void,
        ahb: *mut c_void,
        width: u32,
        height: u32,
        out: *mut c_char,
        out_len: usize,
    ) -> c_int;
    fn dv_probe_raw16_image_ahb(
        ctx: *mut c_void,
        ahb: *mut c_void,
        width: u32,
        height: u32,
        out: *mut c_char,
        out_len: usize,
    ) -> c_int;
    fn dv_probe_external_memory_extensions(
        ctx: *mut c_void,
        ahb: *mut c_void,
        out: *mut c_char,
        out_len: usize,
    ) -> c_int;
    fn dv_probe_dmabuf_ahb_global(ahb: *mut c_void, out: *mut c_char, out_len: usize) -> c_int;
    fn dv_probe_opaque_fd_ahb_global(ahb: *mut c_void, out: *mut c_char, out_len: usize) -> c_int;
    fn dv_supports_dma_buf_external_memory(ctx: *mut c_void) -> c_int;
    fn dv_ahb_import_probe(ctx: *mut c_void, ahb: *mut c_void) -> c_int;
    fn dv_ahb_is_image_kind(ahb: *mut c_void) -> c_int;
    fn dv_profile_summary(ctx: *mut c_void) -> *const c_char;
    fn dv_run_ahb_fd_image(
        ctx: *mut c_void,
        input_ahb: *mut c_void,
        input_len: usize,
        output_ahb: *mut c_void,
        width: u32,
        height: u32,
        mode: u32,
    ) -> c_int;
    fn dv_run_ahb_isp(
        ctx: *mut c_void,
        input_ahb: *mut c_void,
        input_len: usize,
        output_ahb: *mut c_void,
        output_len: usize,
        params: *const DvIspParams,
        grid: *const c_float,
        grid_w: u32,
        grid_h: u32,
        stats: *mut DvStats,
    ) -> c_int;
    fn dv_run_ahb_fd_isp(
        ctx: *mut c_void,
        input_ahb: *mut c_void,
        input_len: usize,
        output_ahb: *mut c_void,
        output_len: usize,
        params: *const DvIspParams,
        grid: *const c_float,
        grid_w: u32,
        grid_h: u32,
        stats: *mut DvStats,
    ) -> c_int;
    fn dv_run_ahb_image_isp(
        ctx: *mut c_void,
        input_ahb: *mut c_void,
        input_len: usize,
        output_ahb: *mut c_void,
        params: *const DvIspParams,
        grid: *const c_float,
        grid_w: u32,
        grid_h: u32,
        stats: *mut DvStats,
    ) -> c_int;
    fn dv_run_ahb_fd_image_isp(
        ctx: *mut c_void,
        input_ahb: *mut c_void,
        input_len: usize,
        output_ahb: *mut c_void,
        params: *const DvIspParams,
        grid: *const c_float,
        grid_w: u32,
        grid_h: u32,
        stats: *mut DvStats,
    ) -> c_int;
}

/// `flags` bit: run the fused ISP instead of the grey preview.
pub const DV_FLAG_ISP: u32 = 1;
/// `flags` bit: legacy preview averages each packed pair.
pub const DV_FLAG_AVERAGE: u32 = 2;
/// `flags` bit: legacy strided preview inverts the sample.
pub const DV_FLAG_INVERT: u32 = 4;
/// `flags` bit: edge-enhance the tone-mapped colour (the fused `isp.ee`).
pub const DV_FLAG_EE: u32 = 8;
/// `flags` bit: local-contrast stage (`LdciBlock`).
pub const DV_FLAG_LDCI: u32 = 1 << 4;
/// `flags` bit: bilateral denoise stage (`BilateralBlock`).
pub const DV_FLAG_BILATERAL: u32 = 1 << 5;
/// `flags` bit: wavelet denoise stage (`WaveletDenoiseBlock`).
pub const DV_FLAG_WAVELET: u32 = 1 << 6;
/// `flags` bit: auto-contrast stage (`AutoContrastBlock`).
pub const DV_FLAG_AUTO_CONTRAST: u32 = 1 << 7;
/// `flags` bit: grayscale stage (`GrayscaleBlock`): the luma of the final
/// colour replicated into every channel.
pub const DV_FLAG_GRAYSCALE: u32 = 1 << 14;
/// `flags` bit: crop geometry stage (`AspectCropBlock`): the output geometry
/// maps 1:1 onto the input's top-left corner instead of stretching the whole
/// frame. The caller declares the crop rectangle as the output geometry
/// (`ProcessParams::target_width/height`), the same contract
/// [`RotateBlock::out_dims`](cam_isp::blocks::RotateBlock) declares for rotate.
pub const DV_FLAG_CROP: u32 = 1 << 15;
/// `flags` bit: chromatic-aberration stage (`ChromaticAberrationBlock`).
pub const DV_FLAG_CA: u32 = 1 << 16;

/// `flags` bit: warp stage (`WarpGridBlock` / EIS grid). The per-frame
/// sampling grid is supplied out of band through a storage-buffer binding
/// (a persistent host-visible staging buffer allocated once per context)
/// because the push-constant block is fixed at the 128-byte Vulkan minimum
/// and cannot carry a per-frame `[out_h * out_w * 2]` grid. The grid pointer
/// plus dimensions ride in the `run_*_isp` FFI entry points; the shader reads
/// the grid through binding 2 of every ISP descriptor layout.
///
/// Grid domain: output geometry `[out_h x out_w x 2]` of (u, v) pairs in
/// [-1, 1], one per output pixel, a normalized position over the INPUT
/// (sensor) geometry (align_corners=0 inverse:
/// source = (g + 1) * extent / 2 - 0.5). The shader samples the tone-mapped
/// domain bilinearly at that position — warp-after-demosaic, matching the CPU
/// `warp_image`/GridSample reference — see the geometry contract in
/// `direct_vulkan/direct_vulkan.cpp` and `plan.rs`.
///
/// Bits 25..31 were free after the chromatic-aberration strength field
/// (bits 17..24); this is bit 25. `config_y` is untouched (still consumed
/// through bit 30); `DvIspParams` stays 128 bytes.
pub const DV_FLAG_WARP: u32 = 1 << 25;

/// `flags` shift: chromatic-aberration corner strength, 8 bits (`q / 64`,
/// range 0..3.984 px).
///
/// The strength rides in `flags` rather than `config_y`: `config_y` is
/// consumed through bit 30 by the established fields (Bayer pattern, LDCI
/// strength, bilateral sigma/kernel, the auto-contrast gates and the black
/// crush), while the flags word has room — bits 25..31 stay free after this
/// field.
pub const DV_FLAG_CA_SHIFT: u32 = 17;
/// `flags` mask for [`DV_FLAG_CA_SHIFT`].
pub const DV_FLAG_CA_MASK: u32 = 0xFF;

/// `flags` shift: orientation permutation, 3 bits.
///
/// `0` = none, `1..=5` = the `RotateBlock` modes (rot90, rot180, rot270,
/// hflip, vflip), applied to the display geometry the shader writes.
pub const DV_FLAG_ROTATE_SHIFT: u32 = 8;
/// `flags` mask for [`DV_FLAG_ROTATE_SHIFT`].
pub const DV_FLAG_ROTATE_MASK: u32 = 0x7;

/// `flags` shift: colour-space conversion, 3 bits ([`DV_CS_NONE`]..[`DV_CS_YCBCR_TO_RGB`]).
pub const DV_FLAG_COLORSPACE_SHIFT: u32 = 11;
/// `flags` mask for [`DV_FLAG_COLORSPACE_SHIFT`].
pub const DV_FLAG_COLORSPACE_MASK: u32 = 0x7;

/// Colour-space selector: no conversion.
pub const DV_CS_NONE: u32 = 0;
/// Colour-space selector: RGB→HSV (`ColorSpaceBlock::rgb_to_hsv`).
pub const DV_CS_RGB_TO_HSV: u32 = 1;
/// Colour-space selector: HSV→RGB.
pub const DV_CS_HSV_TO_RGB: u32 = 2;
/// Colour-space selector: RGB→Lab (D65, sRGB transfer).
pub const DV_CS_RGB_TO_LAB: u32 = 3;
/// Colour-space selector: Lab→RGB.
pub const DV_CS_LAB_TO_RGB: u32 = 4;
/// Colour-space selector: RGB→YCbCr (full-range BT.601).
pub const DV_CS_RGB_TO_YCBCR: u32 = 5;
/// Colour-space selector: YCbCr→RGB.
pub const DV_CS_YCBCR_TO_RGB: u32 = 6;

// `config_y` (the push-constant word at offset 20, `config.y` in GLSL) carries
// the Bayer pattern in its low two bits plus the per-stage selectors that do
// not fit in `flags`. The layout is mirrored by the C++ `DvIspParams` struct
// in `direct_vulkan/direct_vulkan.cpp` (the `config_y` word) and by the GLSL
// `Params` block (`config.y`) in `direct_vulkan/*.comp`; change all three
// together.

/// `config_y` mask: Bayer pattern (0 RGGB, 1 GRBG, 2 GBRG, 3 BGGR).
pub const DV_Y_BAYER_MASK: u32 = 0x3;
/// `config_y` shift: LDCI strength, 8 bits (`q / 32`, range 0..7.96875).
pub const DV_Y_LDCI_SHIFT: u32 = 2;
/// `config_y` shift: bilateral range sigma, 8 bits (`q / 256`, range 0..0.996).
pub const DV_Y_BILATERAL_SIGMA_SHIFT: u32 = 10;
/// `config_y` shift: bilateral kernel selector (0 = 3×3, 1 = 5×5, 2 = 7×7).
pub const DV_Y_BILATERAL_KERNEL_SHIFT: u32 = 18;
/// `config_y` bit: auto-contrast shadow-lift gate.
pub const DV_Y_AC_LIFT: u32 = 1 << 20;
/// `config_y` bit: auto-contrast contrast gate.
pub const DV_Y_AC_CONTRAST: u32 = 1 << 21;
/// `config_y` bit: auto-contrast highlight-compress gate.
pub const DV_Y_AC_COMPRESS: u32 = 1 << 22;
/// `config_y` shift: black crush for the auto-contrast lift, 8 bits (`q / 255`).
pub const DV_Y_BLACK_CRUSH_SHIFT: u32 = 23;

/// Quantise an LDCI strength into its 8-bit `config_y` field.
pub fn ldci_strength_q(strength: f32) -> u32 {
    (strength.clamp(0.0, 255.0 / 32.0) * 32.0).round() as u32
}

/// Quantise a bilateral range sigma into its 8-bit `config_y` field.
pub fn bilateral_sigma_q(sigma: f32) -> u32 {
    (sigma.clamp(0.0, 255.0 / 256.0) * 256.0).round() as u32
}

/// Kernel selector for a bilateral kernel size (`0` 3×3, `1` 5×5, `2` 7×7).
pub fn bilateral_kernel_q(kernel: u32) -> u32 {
    match kernel {
        0..=3 => 0,
        4..=5 => 1,
        _ => 2,
    }
}

/// Quantise the black crush into its 8-bit `config_y` field.
pub fn black_crush_q(value: f32) -> u32 {
    (value.clamp(0.0, 1.0) * 255.0).round() as u32
}

/// Quantise a chromatic-aberration strength into its 8-bit `flags` field.
///
/// Strengths above 255/64 ≈ 3.98 px clamp: the field is 8 bits at q/64,
/// and the block's own grids are generated for corner shifts of a few
/// pixels (`with_radial_correction`'s doc example is 2.0). Negative
/// strengths (the reversed outward/inward pattern) clamp to 0 — the fused
/// stage carries the sign in the per-channel constants, not in the value.
pub fn ca_strength_q(strength: f32) -> u32 {
    (strength.clamp(0.0, 255.0 / 64.0) * 64.0).round() as u32
}

/// Push-constant payload shared with `direct_vulkan/direct_vulkan.cpp`.
///
/// Exactly 128 bytes, the minimum `maxPushConstantsSize` every Vulkan device
/// supports. The field order mirrors the GLSL `Params` block in
/// `direct_vulkan/*.comp` and the C++ `DvIspParams`; change all three
/// together.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DvIspParams {
    pub in_width: u32,
    pub in_height: u32,
    pub out_width: u32,
    pub out_height: u32,
    pub flags: u32,
    /// `config.y`: Bayer pattern in bits 0..1 plus the stage selectors
    /// (`DV_Y_*`). Use [`DvIspParams::bayer_pattern`] and the other accessors
    /// instead of reading the bits by hand.
    pub config_y: u32,
    pub input_stride_bytes: u32,
    /// Buffer-input path: unused. Image-input path: the f32 bit pattern of the
    /// scale that maps the normalised sampled RAW channel back to sensor
    /// counts, filled by the C++ entry point from the imported AHB format.
    pub reserved: u32,
    pub sensor_max: f32,
    pub blc: [f32; 4],
    pub wb: [f32; 4],
    pub ccm: [f32; 9],
    pub gamma: f32,
    pub contrast: f32,
    pub brightness: f32,
    pub saturation: f32,
    pub lsc_strength: f32,
    pub exposure: f32,
}

const _: () = assert!(std::mem::size_of::<DvIspParams>() == 128);

/// Bytes of one RAW16 camera plane, from the AHB gralloc row stride (in
/// samples) and the height.
///
/// Mirrors the extent math of the C++ input regulation ladder
/// (`regulate_input_image` in `direct_vulkan/direct_vulkan.cpp`): the AHB is
/// imported as a VkBuffer sized `row_stride * height * 2`, and a stride
/// smaller than the width is not a usable layout, so the tight `width * 2`
/// stride is assumed instead. Both the compute repack and the transfer pack
/// address rows with this stride, so a mismatch here would clip the last rows.
pub fn raw16_plane_bytes(width: u32, height: u32, row_stride_samples: Option<u32>) -> u64 {
    let stride = match row_stride_samples {
        Some(stride) if stride >= width => u64::from(stride),
        _ => u64::from(width),
    };
    stride * u64::from(height) * 2
}

/// Allocation sizes the input-AHB buffer import tries, in order.
///
/// Mirrors `create_ahb_buffer` in `direct_vulkan/direct_vulkan.cpp`: the
/// buffer's own memory requirement first (the size the Burn engine's
/// camera-input AHB import uses successfully on this Adreno driver even when
/// the AHB allocation is larger), then the larger of that requirement and the
/// AHB allocation size (the size the Vulkan AHB-import rule asks for, kept as
/// the second attempt for importers that rely on it). Both entries are at
/// least `buffer_requirement`; the second is never smaller than
/// `ahb_allocation`.
pub fn ahb_import_allocation_sizes(buffer_requirement: u64, ahb_allocation: u64) -> [u64; 2] {
    [buffer_requirement, buffer_requirement.max(ahb_allocation)]
}

/// Rank of a Vulkan memory type for the AHB buffer import; lower is tried
/// first.
///
/// Mirrors `ahb_memory_type_rank` in
/// `direct_vulkan/direct_vulkan.cpp`: the import prefers a `DEVICE_LOCAL`
/// type (as `anw/src/wgpu_ahb.rs` does) and falls back to any compatible one,
/// but orders the guesses as
///
/// 0. `DEVICE_LOCAL | HOST_VISIBLE | HOST_COHERENT`
/// 1. `DEVICE_LOCAL | HOST_VISIBLE`
/// 2. `DEVICE_LOCAL`
/// 3. `HOST_VISIBLE | HOST_COHERENT`
/// 4. `HOST_VISIBLE`
/// 5. anything else
/// 6. `LAZILY_ALLOCATED` (only ever backs a transient attachment)
/// 7. `PROTECTED` (this device never enables protected memory)
///
/// `property_flags` is a `VkMemoryPropertyFlags` value.
pub fn ahb_memory_type_rank(property_flags: u32) -> u32 {
    const DEVICE_LOCAL: u32 = 0x1;
    const HOST_VISIBLE: u32 = 0x2;
    const HOST_COHERENT: u32 = 0x4;
    const LAZILY_ALLOCATED: u32 = 0x10;
    const PROTECTED: u32 = 0x20;

    if (property_flags & LAZILY_ALLOCATED) != 0 {
        return 6;
    }
    if (property_flags & PROTECTED) != 0 {
        return 7;
    }
    let device_local = (property_flags & DEVICE_LOCAL) != 0;
    let host_visible = (property_flags & HOST_VISIBLE) != 0;
    let host_coherent = (property_flags & HOST_COHERENT) != 0;
    if device_local && host_visible && host_coherent {
        return 0;
    }
    if device_local && host_visible {
        return 1;
    }
    if device_local {
        return 2;
    }
    if host_visible && host_coherent {
        return 3;
    }
    if host_visible {
        return 4;
    }
    5
}

impl Default for DvIspParams {
    fn default() -> Self {
        Self {
            in_width: 0,
            in_height: 0,
            out_width: 0,
            out_height: 0,
            flags: 0,
            config_y: 0,
            input_stride_bytes: 0,
            reserved: 0,
            sensor_max: 1023.0,
            blc: [0.0; 4],
            wb: [1.0; 4],
            ccm: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            gamma: 1.0,
            contrast: 1.0,
            brightness: 0.0,
            saturation: 1.0,
            lsc_strength: 0.0,
            exposure: 1.0,
        }
    }
}

/// Width of an 8-bit `config_y` sub-field.
const DV_Y_FIELD: u32 = 0xFF;

impl DvIspParams {
    /// The legacy grey preview: no ISP stage, output geometry equal to the
    /// input, and `mode` mapped onto the preview bit.
    pub fn preview(width: u32, height: u32, mode: u32) -> Self {
        Self {
            in_width: width,
            in_height: height,
            out_width: width,
            out_height: height,
            flags: if mode & 1 != 0 { DV_FLAG_AVERAGE } else { 0 },
            input_stride_bytes: width.saturating_mul(2),
            ..Self::default()
        }
    }

    /// Read an 8-bit `config_y` sub-field.
    fn y_field(&self, shift: u32) -> u32 {
        (self.config_y >> shift) & DV_Y_FIELD
    }

    /// Write an 8-bit `config_y` sub-field.
    fn set_y_field(&mut self, shift: u32, value: u32) {
        self.config_y = (self.config_y & !(DV_Y_FIELD << shift)) | ((value & DV_Y_FIELD) << shift);
    }

    /// The Bayer pattern (0 RGGB, 1 GRBG, 2 GBRG, 3 BGGR).
    pub fn bayer_pattern(&self) -> u32 {
        self.config_y & DV_Y_BAYER_MASK
    }

    /// Set the Bayer pattern; the other `config_y` fields are kept.
    pub fn set_bayer_pattern(&mut self, pattern: u32) {
        self.config_y = (self.config_y & !DV_Y_BAYER_MASK) | (pattern & DV_Y_BAYER_MASK);
    }

    /// The LDCI local-contrast strength (8-bit field, `q / 32`).
    pub fn ldci_strength(&self) -> f32 {
        self.y_field(DV_Y_LDCI_SHIFT) as f32 / 32.0
    }

    /// Quantise the LDCI strength into its `config_y` field.
    pub fn set_ldci_strength(&mut self, strength: f32) {
        self.set_y_field(DV_Y_LDCI_SHIFT, ldci_strength_q(strength));
    }

    /// The bilateral range sigma (8-bit field, `q / 256`).
    pub fn bilateral_sigma(&self) -> f32 {
        self.y_field(DV_Y_BILATERAL_SIGMA_SHIFT) as f32 / 256.0
    }

    /// Quantise the bilateral range sigma into its `config_y` field.
    pub fn set_bilateral_sigma(&mut self, sigma: f32) {
        self.set_y_field(DV_Y_BILATERAL_SIGMA_SHIFT, bilateral_sigma_q(sigma));
    }

    /// The bilateral kernel selector (0 = 3×3, 1 = 5×5, 2 = 7×7).
    pub fn bilateral_kernel(&self) -> u32 {
        (self.config_y >> DV_Y_BILATERAL_KERNEL_SHIFT) & 0x3
    }

    /// Map a bilateral kernel size (3, 5 or 7) onto its `config_y` selector.
    pub fn set_bilateral_kernel(&mut self, kernel: u32) {
        let shift = DV_Y_BILATERAL_KERNEL_SHIFT;
        self.config_y = (self.config_y & !(0x3 << shift)) | (bilateral_kernel_q(kernel) << shift);
    }

    /// Whether the auto-contrast shadow-lift phase is active.
    pub fn ac_lift_gate(&self) -> bool {
        self.config_y & DV_Y_AC_LIFT != 0
    }

    /// Whether the auto-contrast S-curve phase is active.
    pub fn ac_contrast_gate(&self) -> bool {
        self.config_y & DV_Y_AC_CONTRAST != 0
    }

    /// Whether the auto-contrast highlight-compress clip is active.
    pub fn ac_compress_gate(&self) -> bool {
        self.config_y & DV_Y_AC_COMPRESS != 0
    }

    /// Set the auto-contrast phase gates from the block's constructor values.
    pub fn set_ac_gates(&mut self, lift: bool, contrast: bool, compress: bool) {
        self.config_y &= !(DV_Y_AC_LIFT | DV_Y_AC_CONTRAST | DV_Y_AC_COMPRESS);
        if lift {
            self.config_y |= DV_Y_AC_LIFT;
        }
        if contrast {
            self.config_y |= DV_Y_AC_CONTRAST;
        }
        if compress {
            self.config_y |= DV_Y_AC_COMPRESS;
        }
    }

    /// The auto-contrast shadow-lift amount, the quantised black crush
    /// (`q / 255`) the engine feeds the block's `lift` input.
    pub fn ac_lift(&self) -> f32 {
        self.y_field(DV_Y_BLACK_CRUSH_SHIFT) as f32 / 255.0
    }

    /// Quantise the black crush into the auto-contrast lift field.
    pub fn set_ac_lift(&mut self, value: f32) {
        self.set_y_field(DV_Y_BLACK_CRUSH_SHIFT, black_crush_q(value));
    }

    /// The orientation permutation mode (0 none, 1..=5 the `RotateBlock`
    /// modes) carried in `flags`.
    pub fn rotate_mode(&self) -> u32 {
        (self.flags >> DV_FLAG_ROTATE_SHIFT) & DV_FLAG_ROTATE_MASK
    }

    /// Set the orientation permutation mode; the other flag bits are kept.
    pub fn set_rotate_mode(&mut self, mode: u32) {
        self.flags = (self.flags & !(DV_FLAG_ROTATE_MASK << DV_FLAG_ROTATE_SHIFT))
            | ((mode & DV_FLAG_ROTATE_MASK) << DV_FLAG_ROTATE_SHIFT);
    }

    /// The colour-space conversion selector (0..=6) carried in `flags`.
    pub fn colorspace(&self) -> u32 {
        (self.flags >> DV_FLAG_COLORSPACE_SHIFT) & DV_FLAG_COLORSPACE_MASK
    }

    /// Set the colour-space conversion selector; the other flag bits are kept.
    pub fn set_colorspace(&mut self, conversion: u32) {
        self.flags = (self.flags & !(DV_FLAG_COLORSPACE_MASK << DV_FLAG_COLORSPACE_SHIFT))
            | ((conversion & DV_FLAG_COLORSPACE_MASK) << DV_FLAG_COLORSPACE_SHIFT);
    }

    /// The chromatic-aberration corner strength (8-bit `flags` field,
    /// `q / 64`).
    pub fn ca_strength(&self) -> f32 {
        ((self.flags >> DV_FLAG_CA_SHIFT) & DV_FLAG_CA_MASK) as f32 / 64.0
    }

    /// Quantise the chromatic-aberration strength into its `flags` field;
    /// the other flag bits are kept.
    ///
    /// A non-zero quantised strength also sets [`DV_FLAG_CA`] (the stage
    /// enable), so the setter alone cannot leave the shader reading a
    /// strength it never applies. It never clears the bit: disabling the
    /// stage stays the caller's explicit choice.
    pub fn set_ca_strength(&mut self, strength: f32) {
        let shift = DV_FLAG_CA_SHIFT;
        let q = ca_strength_q(strength) & DV_FLAG_CA_MASK;
        self.flags = (self.flags & !(DV_FLAG_CA_MASK << shift)) | (q << shift);
        if q > 0 {
            self.flags |= DV_FLAG_CA;
        }
    }
}

/// Host-readback statistics from the direct Vulkan statistics pass.
///
/// Mirrors the C++ `DvStats` in `direct_vulkan/direct_vulkan.cpp`.
/// `plane_sum` holds 12-bit fixed-point sums per CFA plane (TL, TR, BL, BR),
/// so a plane mean is `plane_sum[p] / (plane_samples(p) * SUM_SCALE)`.
/// `zone_plane_sum` uses the same fixed point per zone (6 rows × 8 columns),
/// `plane_sq_sum` is the unscaled sum of squared normalised samples and
/// `plane_min`/`plane_max` are the normalised extrema.
///
/// LAYOUT: the struct is an FFI contract with the C++ twin; both sides assert
/// the same size and the layout change needs device validation.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DvStats {
    pub histogram: [u32; 16],
    pub plane_sum: [u32; 4],
    pub pixels: u32,
    pub zone_plane_sum: [[u32; 4]; 48],
    pub zone_samples: [[u32; 4]; 48],
    pub plane_sq_sum: [f32; 4],
    pub plane_min: [f32; 4],
    pub plane_max: [f32; 4],
}

impl Default for DvStats {
    fn default() -> Self {
        Self {
            histogram: [0; 16],
            plane_sum: [0; 4],
            pixels: 0,
            zone_plane_sum: [[0; 4]; 48],
            zone_samples: [[0; 4]; 48],
            plane_sq_sum: [0.0; 4],
            plane_min: [0.0; 4],
            plane_max: [0.0; 4],
        }
    }
}

const _: () = assert!(std::mem::size_of::<DvStats>() == 1668);

impl DvStats {
    pub const HISTOGRAM_BINS: usize = 16;
    /// Fixed-point scale the shader stores plane sums with.
    pub const SUM_SCALE: f32 = 4095.0;
    /// Zone grid the statistics pass accumulates on.
    pub const ZONE_ROWS: usize = 6;
    pub const ZONE_COLS: usize = 8;
    pub const ZONES: usize = Self::ZONE_ROWS * Self::ZONE_COLS;

    /// Number of CFA samples per plane for a `width`×`height` Bayer frame.
    pub fn plane_samples(width: u32, height: u32) -> [u64; 4] {
        let even_rows = (height as u64).div_ceil(2);
        let odd_rows = height as u64 / 2;
        let even_cols = (width as u64).div_ceil(2);
        let odd_cols = width as u64 / 2;
        [
            even_rows * even_cols,
            even_rows * odd_cols,
            odd_rows * even_cols,
            odd_rows * odd_cols,
        ]
    }

    /// The 16-bin luma histogram as fractions of the measured samples.
    pub fn histogram_fractions(&self) -> [f32; Self::HISTOGRAM_BINS] {
        let mut out = [0.0f32; Self::HISTOGRAM_BINS];
        let total: u32 = self.histogram.iter().sum();
        if total == 0 {
            return out;
        }
        let inv = 1.0 / total as f32;
        for (fraction, &count) in out.iter_mut().zip(self.histogram.iter()) {
            *fraction = count as f32 * inv;
        }
        out
    }

    /// Per-CFA-plane means in `[0, 1]`, in TL, TR, BL, BR order.
    pub fn plane_means(&self, width: u32, height: u32) -> [f32; 4] {
        let samples = Self::plane_samples(width, height);
        let mut out = [0.0f32; 4];
        for (plane, &n) in samples.iter().enumerate() {
            if n > 0 {
                out[plane] = self.plane_sum[plane] as f32 / (n as f32 * Self::SUM_SCALE);
            }
        }
        out
    }

    /// Fold the plane means into `[R, G, B]` for the sensor's Bayer pattern.
    pub fn channel_means(&self, bayer_pattern: u32, width: u32, height: u32) -> [f32; 3] {
        cam_isp::bayer_planes::planes_to_rgb(&self.plane_means(width, height), bayer_pattern as i32)
    }

    /// Grey-world white-balance gains `[R, G, B]` that equalise the channels.
    pub fn wb_gains(&self, bayer_pattern: u32, width: u32, height: u32) -> [f32; 3] {
        let means = self.channel_means(bayer_pattern, width, height);
        let g = means[1].max(1e-4);
        [g / means[0].max(1e-4), 1.0, g / means[2].max(1e-4)]
    }

    /// Per-zone `[R, G, B]` means, interleaved row-major (the aux contract's
    /// layout): `zone[(row * ZONE_COLS + col) * 3 + channel]`.
    pub fn zone_rgb(&self, bayer_pattern: u32) -> Vec<f32> {
        let mut out = Vec::with_capacity(Self::ZONES * 3);
        for zone in 0..Self::ZONES {
            let mut planes = [0.0f32; 4];
            for (plane, value) in planes.iter_mut().enumerate() {
                let samples = self.zone_samples[zone][plane];
                if samples > 0 {
                    *value = self.zone_plane_sum[zone][plane] as f32
                        / (samples as f32 * Self::SUM_SCALE);
                }
            }
            out.extend_from_slice(&cam_isp::bayer_planes::planes_to_rgb(
                &planes,
                bayer_pattern as i32,
            ));
        }
        out
    }

    /// The `[24]` calibration statistics the aux contract carries, assembled
    /// exactly like `calibration::compute_calibration_stats`:
    /// means, variances, mins, maxes, ranges, frame luma/noise/min/max.
    pub fn calibration(&self, width: u32, height: u32) -> [f32; 24] {
        let samples = Self::plane_samples(width, height);
        let means = self.plane_means(width, height);
        let mut vars = [0.0f32; 4];
        for (plane, &n) in samples.iter().enumerate() {
            if n > 0 {
                let e2 = self.plane_sq_sum[plane] / n as f32;
                vars[plane] = (e2 - means[plane] * means[plane]).max(0.0);
            }
        }
        let mins = self.plane_min;
        let maxs = self.plane_max;
        let mut ranges = [0.0f32; 4];
        for (range, (&max, &min)) in ranges.iter_mut().zip(maxs.iter().zip(mins.iter())) {
            *range = if max > 0.0 { (max - min) / max } else { 0.0 };
        }
        let frame_lum: f32 = means.iter().sum::<f32>() / 4.0;
        let frame_noise: f32 = vars.iter().sum::<f32>() / 4.0;
        let frame_min = mins.iter().fold(f32::MAX, |a, &b| a.min(b));
        let frame_max = maxs.iter().fold(f32::MIN, |a, &b| a.max(b));
        let mut data = [0.0f32; 24];
        data[0..4].copy_from_slice(&means);
        data[4..8].copy_from_slice(&vars);
        data[8..12].copy_from_slice(&mins);
        data[12..16].copy_from_slice(&maxs);
        data[16..20].copy_from_slice(&ranges);
        data[20] = frame_lum;
        data[21] = frame_noise;
        data[22] = frame_min;
        data[23] = frame_max;
        data
    }
}

fn last_error() -> String {
    unsafe {
        let ptr = dv_last_error();
        if ptr.is_null() {
            return "unknown direct Vulkan error".to_string();
        }
        CStr::from_ptr(ptr).to_string_lossy().into_owned()
    }
}

/// Null for a skipped statistics pass, otherwise the caller's readback slot.
fn stats_ptr(stats: Option<&mut DvStats>) -> *mut DvStats {
    stats.map_or(ptr::null_mut(), |stats| stats as *mut DvStats)
}

fn probe_ahb_fd(
    probe: unsafe extern "C" fn(*mut c_void, *mut c_char, usize) -> c_int,
    ahb: *mut c_void,
) -> (bool, String) {
    let mut buf = [0 as c_char; 1024];
    let rc = unsafe { probe(ahb, buf.as_mut_ptr(), buf.len()) };
    let text = unsafe { CStr::from_ptr(buf.as_ptr()) }
        .to_string_lossy()
        .into_owned();
    (rc == 0, text)
}

/// Probe AHB → `VkBuffer` import through `VK_EXT_external_memory_dma_buf`.
///
/// This works without `VK_ANDROID_external_memory_android_hardware_buffer`, so
/// it can be used with ICDs such as Mesa Turnip that expose dma_buf import but
/// not AHardwareBuffer import.
pub fn probe_dmabuf_ahb(ahb: *mut c_void) -> (bool, String) {
    probe_ahb_fd(dv_probe_dmabuf_ahb_global, ahb)
}

/// Probe AHB fd import as a Vulkan opaque fd.
///
/// The camera AHB fd is a dma_buf fd, so vendor drivers that expose only
/// `VK_KHR_external_memory_fd` may reject it. This probe decides whether the
/// built-in Adreno HAL can consume camera buffers without Turnip.
pub fn probe_opaque_fd_ahb(ahb: *mut c_void) -> (bool, String) {
    probe_ahb_fd(dv_probe_opaque_fd_ahb_global, ahb)
}

/// Filename of the persistent DirectVulkan pipeline cache inside the host's
/// cache directory.
const DV_PIPELINE_CACHE_FILE: &str = "direct-vulkan.bin";

/// Fallback when the host set no cache directory: the public path the app's
/// logs and debug captures already use.
const DV_PIPELINE_CACHE_FALLBACK: &str = "/sdcard/download/softisp-dv-pipeline-cache.bin";

/// Resolve the pipeline-cache file from the host cache directory.
///
/// `SOFTISP_PIPELINE_CACHE_DIR` is set by the app to its private cache root
/// (`anw/src/app/activity.rs`), the one place guaranteed writable; empty or
/// unset falls back to the public download dir. Pure so the unit tests pin it.
fn pipeline_cache_path_from(cache_dir: Option<&OsStr>) -> PathBuf {
    match cache_dir {
        Some(dir) if !dir.is_empty() => PathBuf::from(dir).join(DV_PIPELINE_CACHE_FILE),
        _ => PathBuf::from(DV_PIPELINE_CACHE_FALLBACK),
    }
}

fn pipeline_cache_path() -> PathBuf {
    pipeline_cache_path_from(std::env::var_os("SOFTISP_PIPELINE_CACHE_DIR").as_deref())
}

/// One Vulkan device/pipeline owned by a single ISP worker.
pub struct DirectVulkanContext {
    ctx: *mut c_void,
    dma_buf: bool,
    ahb_import: bool,
    summary: String,
}

// The context is touched only by the worker that created it. The marker is
// needed because `IspEngine` requires `Send + Sync` and the engine moves to its
// worker thread after construction.
unsafe impl Send for DirectVulkanContext {}
unsafe impl Sync for DirectVulkanContext {}

impl DirectVulkanContext {
    pub fn new() -> Result<Self, String> {
        // A path with an interior NUL cannot cross the FFI boundary; send the
        // empty string instead and the C++ side uses its default. The cache is
        // an optimization, so it never fails context creation.
        let cache_path =
            CString::new(pipeline_cache_path().to_string_lossy().as_bytes()).unwrap_or_default();
        let ctx = unsafe { dv_context_create(cache_path.as_ptr()) };
        if ctx.is_null() {
            return Err(format!(
                "Vulkan compute context unavailable: {}",
                last_error()
            ));
        }
        unsafe {
            let ptr = dv_context_timings(ctx);
            if !ptr.is_null() {
                let timings = CStr::from_ptr(ptr).to_string_lossy();
                if !timings.is_empty() {
                    log::info!("direct Vulkan context {timings}");
                }
            }
        }
        let mut this = Self {
            ctx,
            dma_buf: unsafe { dv_supports_dma_buf_external_memory(ctx) != 0 },
            ahb_import: false,
            summary: String::new(),
        };
        // Judge AHB import early with a guarded driver probe instead of an
        // env switch: allocate a stand-in AHB shaped like the camera input
        // slot and let the C++ crash guard catch drivers that segfault in
        // `vkGetAndroidHardwareBufferPropertiesANDROID`.
        match cam_native_android::ahb::Ahb::probe_input_slot() {
            Ok(probe) => {
                let rc = unsafe { dv_ahb_import_probe(ctx, probe.as_void_ptr()) };
                this.ahb_import = rc == 1;
            }
            Err(e) => {
                log::warn!("direct Vulkan AHB probe buffer unavailable: {e}");
            }
        }
        this.summary = unsafe {
            let ptr = dv_profile_summary(ctx);
            if ptr.is_null() {
                String::new()
            } else {
                CStr::from_ptr(ptr).to_string_lossy().into_owned()
            }
        };
        Ok(this)
    }

    /// The `dv_profile_summary` capability line captured after the probe.
    pub fn profile_summary(&self) -> &str {
        &self.summary
    }

    /// Whether the guarded driver probe approved the AHB import path.
    pub fn ahb_import_supported(&self) -> bool {
        self.ahb_import
    }

    /// Whether this AHB is an image slot (graphics/linear formats) rather
    /// than a raw byte BLOB container.
    pub fn output_is_image(&self, ahb: *mut c_void) -> bool {
        unsafe { dv_ahb_is_image_kind(ahb) != 0 }
    }

    /// Dispatch one RAW16 word pass into an AHB-backed storage `VkImage`.
    ///
    /// No CPU mapping is opened on the output AHB, so the same handle can be
    /// handed to SurfaceFlinger immediately after the fence wait.
    pub fn run_ahb_image(
        &self,
        input: *mut c_void,
        input_len: usize,
        output: *mut c_void,
        width: u32,
        height: u32,
        mode: u32,
    ) -> Result<(), String> {
        if input.is_null() || output.is_null() {
            return Err("null AHardwareBuffer in direct Vulkan image run".to_string());
        }
        let rc =
            unsafe { dv_run_ahb_image(self.ctx, input, input_len, output, width, height, mode) };
        if rc == 0 {
            Ok(())
        } else {
            Err(last_error())
        }
    }

    /// One-shot probe: can this AHB be imported as a storage `VkImage`?
    pub fn probe_image_ahb(&self, ahb: *mut c_void, width: u32, height: u32) -> (bool, String) {
        let mut buf = [0 as c_char; 512];
        let rc = unsafe {
            dv_probe_image_ahb(self.ctx, ahb, width, height, buf.as_mut_ptr(), buf.len())
        };
        let text = unsafe { CStr::from_ptr(buf.as_ptr()) }
            .to_string_lossy()
            .into_owned();
        (rc == 0, text)
    }

    /// Which external-memory fd extensions the device exposes.
    pub fn probe_external_memory_extensions(&self, ahb: *mut c_void) -> String {
        let mut buf = [0 as c_char; 1024];
        let rc = unsafe {
            dv_probe_external_memory_extensions(self.ctx, ahb, buf.as_mut_ptr(), buf.len())
        };
        if rc != 0 {
            return "probe failed".to_string();
        }
        unsafe { CStr::from_ptr(buf.as_ptr()) }
            .to_string_lossy()
            .into_owned()
    }

    /// Probe explicit 16-bit Vulkan formats against a RAW16 AHardwareBuffer.
    ///
    /// The AHB property query reports `VK_FORMAT_UNDEFINED` on this device, but
    /// some drivers still accept an explicit `R16_UINT`/`R16_UNORM` import.
    pub fn probe_raw16_image_ahb(
        &self,
        ahb: *mut c_void,
        width: u32,
        height: u32,
    ) -> (bool, String) {
        let mut buf = [0 as c_char; 1024];
        let rc = unsafe {
            dv_probe_raw16_image_ahb(self.ctx, ahb, width, height, buf.as_mut_ptr(), buf.len())
        };
        let text = unsafe { CStr::from_ptr(buf.as_ptr()) }
            .to_string_lossy()
            .into_owned();
        (rc == 0, text)
    }

    /// Whether this Vulkan device can import camera AHB dma_buf fds directly.
    pub fn supports_dma_buf(&self) -> bool {
        self.dma_buf
    }

    /// Dispatch a strided RAW16 dma_buf fd into an AHB-backed storage `VkImage`.
    ///
    /// The input AHB stays opaque to the CPU: its native fd is imported as
    /// `VkBuffer` device memory and the shader follows the plane's row stride.
    pub fn run_ahb_fd_image(
        &self,
        input: *mut c_void,
        input_len: usize,
        output: *mut c_void,
        width: u32,
        height: u32,
        mode: u32,
    ) -> Result<(), String> {
        if input.is_null() || output.is_null() {
            return Err("null AHardwareBuffer in direct Vulkan fd run".to_string());
        }
        let rc =
            unsafe { dv_run_ahb_fd_image(self.ctx, input, input_len, output, width, height, mode) };
        if rc == 0 {
            Ok(())
        } else {
            Err(last_error())
        }
    }

    /// Dispatch one raw-word → packed-BGRA pass between two dma_buf imports.
    ///
    /// Both buffers are imported through their gralloc file descriptor. This is
    /// the zero-copy path for drivers where
    /// `vkGetAndroidHardwareBufferPropertiesANDROID` is unusable (some
    /// Mesa/freedreno builds segfault inside the driver).
    pub fn run_fd(
        &self,
        input: *mut c_void,
        input_len: usize,
        output: *mut c_void,
        output_len: usize,
        width: u32,
        height: u32,
        mode: u32,
    ) -> Result<(), String> {
        if input.is_null() || output.is_null() {
            return Err("null AHardwareBuffer in direct Vulkan fd run".to_string());
        }
        let rc = unsafe {
            dv_run_ahb_fd(
                self.ctx, input, input_len, output, output_len, width, height, mode,
            )
        };
        if rc == 0 {
            Ok(())
        } else {
            Err(last_error())
        }
    }

    /// Dispatch one raw-word → packed-BGRA pass between two AHBs.
    ///
    /// Both buffers stay GPU-owned for the whole call. Imports are cached by
    /// the C++ layer, so a steady-state frame only rewrites descriptors when
    /// the camera slot or output slot pointer changes.
    pub fn run_ahb(
        &self,
        input: *mut c_void,
        input_len: usize,
        output: *mut c_void,
        output_len: usize,
        width: u32,
        height: u32,
        mode: u32,
    ) -> Result<(), String> {
        if input.is_null() || output.is_null() {
            return Err("null AHardwareBuffer in direct Vulkan run".to_string());
        }
        let rc = unsafe {
            dv_run_ahb(
                self.ctx, input, input_len, output, output_len, width, height, mode,
            )
        };
        if rc == 0 {
            Ok(())
        } else {
            Err(last_error())
        }
    }

    /// Dispatch the fused ISP from an AHB into an AHB.
    ///
    /// `stats` requests the statistics pass; its readback is folded into the
    /// provided struct after the dispatch completes.
    pub fn run_ahb_isp(
        &self,
        input: *mut c_void,
        input_len: usize,
        output: *mut c_void,
        output_len: usize,
        params: &DvIspParams,
        grid: Option<&[f32]>,
        grid_w: u32,
        grid_h: u32,
        stats: Option<&mut DvStats>,
    ) -> Result<(), String> {
        if input.is_null() || output.is_null() {
            return Err("null AHardwareBuffer in direct Vulkan ISP run".to_string());
        }
        let rc = unsafe {
            dv_run_ahb_isp(
                self.ctx,
                input,
                input_len,
                output,
                output_len,
                params,
                grid.map_or(ptr::null(), |g| g.as_ptr()),
                grid_w,
                grid_h,
                stats_ptr(stats),
            )
        };
        if rc == 0 {
            Ok(())
        } else {
            Err(last_error())
        }
    }

    /// Dispatch the fused ISP from a dma_buf-backed camera AHB into an AHB.
    pub fn run_fd_isp(
        &self,
        input: *mut c_void,
        input_len: usize,
        output: *mut c_void,
        output_len: usize,
        params: &DvIspParams,
        grid: Option<&[f32]>,
        grid_w: u32,
        grid_h: u32,
        stats: Option<&mut DvStats>,
    ) -> Result<(), String> {
        if input.is_null() || output.is_null() {
            return Err("null AHardwareBuffer in direct Vulkan fd ISP run".to_string());
        }
        let rc = unsafe {
            dv_run_ahb_fd_isp(
                self.ctx,
                input,
                input_len,
                output,
                output_len,
                params,
                grid.map_or(ptr::null(), |g| g.as_ptr()),
                grid_w,
                grid_h,
                stats_ptr(stats),
            )
        };
        if rc == 0 {
            Ok(())
        } else {
            Err(last_error())
        }
    }

    /// Dispatch the fused ISP from an AHB into an AHB-backed storage image.
    pub fn run_ahb_image_isp(
        &self,
        input: *mut c_void,
        input_len: usize,
        output: *mut c_void,
        params: &DvIspParams,
        grid: Option<&[f32]>,
        grid_w: u32,
        grid_h: u32,
        stats: Option<&mut DvStats>,
    ) -> Result<(), String> {
        if input.is_null() || output.is_null() {
            return Err("null AHardwareBuffer in direct Vulkan image ISP run".to_string());
        }
        let rc = unsafe {
            dv_run_ahb_image_isp(
                self.ctx,
                input,
                input_len,
                output,
                params,
                grid.map_or(ptr::null(), |g| g.as_ptr()),
                grid_w,
                grid_h,
                stats_ptr(stats),
            )
        };
        if rc == 0 {
            Ok(())
        } else {
            Err(last_error())
        }
    }

    /// Dispatch the fused ISP from a strided dma_buf camera AHB into an
    /// AHB-backed storage image.
    pub fn run_ahb_fd_image_isp(
        &self,
        input: *mut c_void,
        input_len: usize,
        output: *mut c_void,
        params: &DvIspParams,
        grid: Option<&[f32]>,
        grid_w: u32,
        grid_h: u32,
        stats: Option<&mut DvStats>,
    ) -> Result<(), String> {
        if input.is_null() || output.is_null() {
            return Err("null AHardwareBuffer in direct Vulkan fd image ISP run".to_string());
        }
        let rc = unsafe {
            dv_run_ahb_fd_image_isp(
                self.ctx,
                input,
                input_len,
                output,
                params,
                grid.map_or(ptr::null(), |g| g.as_ptr()),
                grid_w,
                grid_h,
                stats_ptr(stats),
            )
        };
        if rc == 0 {
            Ok(())
        } else {
            Err(last_error())
        }
    }
}

impl Drop for DirectVulkanContext {
    fn drop(&mut self) {
        if !self.ctx.is_null() {
            unsafe { dv_context_destroy(self.ctx) };
            self.ctx = ptr::null_mut();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Fixed-point value the stats shader stores for `n`: `round(n * 4095)`
    /// (`uint(n * SUM_SCALE + 0.5)` in stats.comp).
    fn fixed(n: f32) -> u32 {
        (n * DvStats::SUM_SCALE + 0.5) as u32
    }

    /// Worst-case error of a folded mean: the shader keeps 12-bit fixed point,
    /// so a stored value is at most half an LSB off and a plane mean inherits
    /// that (an average of planes cannot exceed it). A full LSB is used as the
    /// bound so the f32 evaluation of the comparison has room; it is still
    /// four orders of magnitude below any real fold error.
    const FIXED_POINT_TOL: f32 = 1.0 / 4095.0;

    #[test]
    fn push_constant_block_is_the_guaranteed_vulkan_minimum() {
        // Every Vulkan implementation must accept 128 bytes of push constants;
        // the shaders rely on that instead of a descriptor set for parameters.
        assert_eq!(std::mem::size_of::<DvIspParams>(), 128);
    }

    #[test]
    fn default_params_are_an_identity_isp() {
        let p = DvIspParams::default();
        assert_eq!(p.flags, 0);
        assert_eq!(p.blc, [0.0; 4]);
        assert_eq!(p.wb, [1.0; 4]);
        assert_eq!(p.ccm, [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]);
        assert_eq!(p.gamma, 1.0);
        assert_eq!(p.contrast, 1.0);
        assert_eq!(p.saturation, 1.0);
    }

    #[test]
    fn preview_maps_mode_onto_the_preview_bit_and_keeps_geometry() {
        let p = DvIspParams::preview(640, 480, 1);
        assert_eq!(p.in_width, 640);
        assert_eq!(p.out_width, 640);
        assert_eq!(p.in_height, 480);
        assert_eq!(p.out_height, 480);
        assert_eq!(p.flags, DV_FLAG_AVERAGE);
        assert_eq!(p.input_stride_bytes, 1280);
        assert_eq!(DvIspParams::preview(640, 480, 0).flags, 0);
    }

    #[test]
    fn ca_strength_rides_flags_and_keeps_the_other_fields() {
        let mut p = DvIspParams::default();
        p.set_rotate_mode(5);
        p.set_colorspace(6);
        p.set_ca_strength(2.0);
        assert_eq!(p.flags & DV_FLAG_CA, DV_FLAG_CA);
        // 2.0 quantises exactly into the q/64 field.
        assert!((p.ca_strength() - 2.0).abs() < 1e-4);
        // The rotate and colorspace sub-fields survive the write.
        assert_eq!(p.rotate_mode(), 5);
        assert_eq!(p.colorspace(), 6);
        // The field clamps at its 8-bit q/64 maximum.
        p.set_ca_strength(100.0);
        assert!((p.ca_strength() - 255.0 / 64.0).abs() < 1e-4);
        // Negative strengths clamp to 0 (the fused stage carries the
        // per-channel signs in its constants, not in the value).
        p.set_ca_strength(-1.0);
        assert_eq!(p.ca_strength(), 0.0);
    }

    #[test]
    fn stats_layout_matches_the_cpp_struct() {
        // histogram[16] + plane_sum[4] + pixels + zone_plane_sum[48][4] +
        // zone_samples[48][4] + plane_sq_sum[4] + plane_min[4] + plane_max[4].
        assert_eq!(
            std::mem::size_of::<DvStats>(),
            16 * 4 + 4 * 4 + 4 + 48 * 4 * 4 + 48 * 4 * 4 + 4 * 4 + 4 * 4 + 4 * 4
        );
    }

    #[test]
    fn plane_samples_split_the_bayer_quad() {
        assert_eq!(DvStats::plane_samples(4, 4), [4, 4, 4, 4]);
        // 3x5: even rows 2, odd rows 1, even cols 3, odd cols 2.
        assert_eq!(DvStats::plane_samples(5, 3), [6, 4, 3, 2]);
        assert_eq!(DvStats::plane_samples(5, 3).iter().sum::<u64>(), 15);
    }

    #[test]
    fn histogram_fractions_normalise_counts() {
        let mut stats = DvStats::default();
        stats.histogram[0] = 1;
        stats.histogram[3] = 3;
        let fractions = stats.histogram_fractions();
        assert!((fractions[0] - 0.25).abs() < 1e-6);
        assert!((fractions[3] - 0.75).abs() < 1e-6);
        assert_eq!(fractions.iter().sum::<f32>(), 1.0);
        // An unmeasured histogram stays all-zero rather than dividing by zero.
        assert_eq!(DvStats::default().histogram_fractions(), [0.0; 16]);
    }

    #[test]
    fn plane_means_undo_the_fixed_point_scale() {
        let (w, h) = (4u32, 4u32);
        let samples = DvStats::plane_samples(w, h);
        let mut stats = DvStats::default();
        for (sum, &n) in stats.plane_sum.iter_mut().zip(samples.iter()) {
            *sum = (n as f32 * DvStats::SUM_SCALE * 0.25) as u32;
        }
        for mean in stats.plane_means(w, h) {
            assert!((mean - 0.25).abs() < 1e-4);
        }
    }

    #[test]
    fn zone_rgb_folds_plane_sums_and_keeps_the_interleaved_layout() {
        let mut stats = DvStats::default();
        // Zone 0: one sample per plane, every plane at a quarter.
        stats.zone_samples[0] = [1; 4];
        stats.zone_plane_sum[0] = [fixed(0.25); 4];
        let zones = stats.zone_rgb(0);
        assert_eq!(zones.len(), DvStats::ZONES * 3);
        for value in &zones[0..3] {
            assert!((value - 0.25).abs() <= FIXED_POINT_TOL);
        }
        // A zone with no samples stays neutral rather than dividing by zero.
        assert_eq!(&zones[3..6], &[0.0f32; 3][..]);
    }

    #[test]
    fn zone_rgb_uses_each_planes_own_count() {
        let mut stats = DvStats::default();
        // Zone 0: red seen once at 0.5, both green planes twice at 0.25, blue
        // never.
        stats.zone_samples[0] = [1, 2, 2, 0];
        stats.zone_plane_sum[0] = [fixed(0.5), fixed(0.25) * 2, fixed(0.25) * 2, 0];
        let zones = stats.zone_rgb(0);
        assert!((zones[0] - 0.5).abs() <= FIXED_POINT_TOL);
        assert!((zones[1] - 0.25).abs() <= FIXED_POINT_TOL);
        assert!((zones[2] - 0.0).abs() <= FIXED_POINT_TOL);
    }

    #[test]
    fn zone_rgb_matches_the_reference_block_on_a_flat_frame() {
        let (w, h) = (16u32, 12u32);
        let flat = 0.5f32;
        let rgb = vec![flat; (w * h * 3) as usize];
        let reference = cam_isp::stats::compute_zone_stats(&rgb, w as usize, h as usize, 6, 8);
        let mut stats = DvStats::default();
        for zone in 0..DvStats::ZONES {
            stats.zone_samples[zone] = [1; 4];
            stats.zone_plane_sum[zone] = [fixed(flat); 4];
        }
        let direct = stats.zone_rgb(0);
        assert_eq!(direct.len(), reference.len());
        for (i, (d, r)) in direct.iter().zip(reference.iter()).enumerate() {
            assert!(
                (d - r).abs() <= FIXED_POINT_TOL,
                "zone value {i}: direct={d} reference={r}"
            );
        }
    }

    #[test]
    fn calibration_matches_the_reference_block_on_the_same_quads() {
        let (w, h) = (6u32, 4u32);
        let cfa: Vec<f32> = (0..(w * h) as usize)
            .map(|i| (i as f32 + 1.0) / 64.0)
            .collect();
        // The block's view: the CFA quad at H/2 x W/2.
        let quads = cam_isp::demosaic::bayer_to_quads(&cfa, w as usize, h as usize);
        let reference = cam_isp::calibration::compute_calibration_stats(
            &quads,
            4,
            (h as usize).div_ceil(2),
            (w as usize).div_ceil(2),
            cam_types::BayerPattern::Rggb,
        );
        // The shader's accumulators, filled the way stats.comp fills them.
        let mut stats = DvStats {
            plane_min: [f32::MAX; 4],
            ..Default::default()
        };
        for y in 0..h as usize {
            for x in 0..w as usize {
                let plane = (y & 1) * 2 + (x & 1);
                let n = cfa[y * w as usize + x];
                stats.plane_sum[plane] += (n * DvStats::SUM_SCALE) as u32;
                stats.plane_sq_sum[plane] += n * n;
                stats.plane_min[plane] = stats.plane_min[plane].min(n);
                stats.plane_max[plane] = stats.plane_max[plane].max(n);
            }
        }
        let direct = stats.calibration(w, h);
        for i in 0..24 {
            assert!(
                (direct[i] - reference.0[i]).abs() < 2e-3,
                "field {i}: direct={} reference={}",
                direct[i],
                reference.0[i]
            );
        }
    }

    #[test]
    fn calibration_matches_the_reference_quad_analysis() {
        let (w, h) = (4u32, 4u32);
        let mut stats = DvStats::default();
        for plane in 0..4 {
            stats.plane_sum[plane] = (4.0 * DvStats::SUM_SCALE * 0.5) as u32;
            stats.plane_sq_sum[plane] = 4.0 * 0.25;
            stats.plane_min[plane] = 0.5;
            stats.plane_max[plane] = 0.5;
        }
        let calib = stats.calibration(w, h);
        for mean in &calib[0..4] {
            assert!((mean - 0.5).abs() < 1e-4);
        }
        for var in &calib[4..8] {
            assert!(var.abs() < 1e-4);
        }
        assert_eq!(&calib[8..12], &[0.5f32; 4][..]);
        assert_eq!(&calib[12..16], &[0.5f32; 4][..]);
        assert_eq!(&calib[16..20], &[0.0f32; 4][..]);
        assert!((calib[20] - 0.5).abs() < 1e-4);
        assert!(calib[21].abs() < 1e-4);
        assert!((calib[22] - 0.5).abs() < 1e-4);
        assert!((calib[23] - 0.5).abs() < 1e-4);
    }

    #[test]
    fn channel_means_fold_planes_by_pattern() {
        let (w, h) = (4u32, 4u32);
        let samples = DvStats::plane_samples(w, h);
        let mut stats = DvStats::default();
        // RGGB planes: TL=R=0.5, TR=G=0.25, BL=G=0.75, BR=B=0.1.
        let values = [0.5, 0.25, 0.75, 0.1];
        for ((sum, &n), &value) in stats
            .plane_sum
            .iter_mut()
            .zip(samples.iter())
            .zip(values.iter())
        {
            *sum = (n as f32 * DvStats::SUM_SCALE * value) as u32;
        }
        let rgb = stats.channel_means(0, w, h);
        assert!((rgb[0] - 0.5).abs() < 1e-3);
        assert!((rgb[1] - 0.5).abs() < 1e-3, "two greens average");
        assert!((rgb[2] - 0.1).abs() < 1e-3);
        // The same planes under BGGR swap red and blue.
        let bggr = stats.channel_means(3, w, h);
        assert!((bggr[0] - 0.1).abs() < 1e-3);
        assert!((bggr[2] - 0.5).abs() < 1e-3);
    }

    #[test]
    fn wb_gains_equalise_toward_green() {
        let (w, h) = (4u32, 4u32);
        let samples = DvStats::plane_samples(w, h);
        let mut stats = DvStats::default();
        // RGGB with red half of green and blue twice green.
        let values = [0.1, 0.2, 0.2, 0.4];
        for ((sum, &n), &value) in stats
            .plane_sum
            .iter_mut()
            .zip(samples.iter())
            .zip(values.iter())
        {
            *sum = (n as f32 * DvStats::SUM_SCALE * value) as u32;
        }
        let gains = stats.wb_gains(0, w, h);
        assert!((gains[0] - 2.0).abs() < 1e-2);
        assert_eq!(gains[1], 1.0);
        assert!((gains[2] - 0.5).abs() < 1e-2);
    }

    #[test]
    fn pipeline_cache_path_uses_the_host_cache_dir() {
        let dir = OsStr::new("/data/user/0/com.softisp.camera/files/wgpu-pipeline-cache");
        assert_eq!(
            pipeline_cache_path_from(Some(dir)),
            PathBuf::from(dir).join("direct-vulkan.bin")
        );
    }

    #[test]
    fn pipeline_cache_path_falls_back_when_unset_or_empty() {
        let fallback = PathBuf::from("/sdcard/download/softisp-dv-pipeline-cache.bin");
        assert_eq!(pipeline_cache_path_from(None), fallback);
        assert_eq!(pipeline_cache_path_from(Some(OsStr::new(""))), fallback);
    }

    #[test]
    fn raw16_plane_bytes_is_two_bytes_per_sample() {
        // Tightly packed 640x480: 640 * 480 * 2.
        assert_eq!(raw16_plane_bytes(640, 480, None), 640u64 * 480 * 2);
        assert_eq!(raw16_plane_bytes(640, 480, Some(640)), 640u64 * 480 * 2);
    }

    #[test]
    fn raw16_plane_bytes_keeps_the_gralloc_row_padding() {
        // A 640-wide frame in a 768-sample gralloc row: every row is padded.
        assert_eq!(raw16_plane_bytes(640, 480, Some(768)), 768u64 * 480 * 2);
    }

    #[test]
    fn raw16_plane_bytes_rejects_a_stride_narrower_than_the_width() {
        // A bogus layout must not under-size the import; fall back to tight.
        assert_eq!(raw16_plane_bytes(640, 480, Some(320)), 640u64 * 480 * 2);
        assert_eq!(raw16_plane_bytes(640, 480, Some(0)), 640u64 * 480 * 2);
    }

    #[test]
    fn ahb_import_tries_the_buffer_requirement_before_the_ahb_size() {
        // The camera case from the device log: the AHB allocation is larger
        // than the VkBuffer requirement (10059776 vs 10056960), and the
        // requirement-sized attempt is the one Burn's import succeeds with.
        assert_eq!(
            ahb_import_allocation_sizes(10056960, 10059776),
            [10056960, 10059776]
        );
    }

    #[test]
    fn ahb_import_never_allocates_below_the_buffer_requirement() {
        // The requirement is the floor for every attempt, whatever the AHB
        // reports: a smaller allocation could not back the buffer.
        for ahb in [0u64, 4096, 10056959, 10056960, 10059776, u64::MAX] {
            let sizes = ahb_import_allocation_sizes(10056960, ahb);
            assert!(sizes[0] >= 10056960, "{sizes:?}");
            assert!(sizes[1] >= 10056960, "{sizes:?}");
            // The second attempt covers the AHB-import rule: never smaller
            // than the AHB allocation itself.
            assert!(sizes[1] >= ahb, "{sizes:?}");
        }
    }

    #[test]
    fn ahb_import_second_attempt_never_shrinks_below_the_first() {
        // No AHB allocation (or an exactly matching one): both attempts are
        // the same size, so the C++ loop's second pass repeats the first.
        assert_eq!(ahb_import_allocation_sizes(4096, 0), [4096, 4096]);
        assert_eq!(ahb_import_allocation_sizes(4096, 4096), [4096, 4096]);
        // A requirement larger than the AHB keeps the requirement for both.
        assert_eq!(ahb_import_allocation_sizes(8192, 4096), [8192, 8192]);
    }

    #[test]
    fn ahb_memory_type_rank_prefers_host_visible_device_local() {
        // Adreno's two AHB-compatible types: 3 = DEVICE_LOCAL,
        // 4 = DEVICE_LOCAL|HOST_VISIBLE|HOST_COHERENT. The host-visible one is
        // the better guess, so it is tried first.
        assert_eq!(ahb_memory_type_rank(0x7), 0);
        assert_eq!(ahb_memory_type_rank(0x1), 2);
    }

    #[test]
    fn ahb_memory_type_rank_keeps_lazily_allocated_and_protected_last() {
        // A lazily allocated type can never back a bound buffer, and this
        // device never enables protected memory, so both are only attempts of
        // last resort - after every ordinary type.
        for ordinary in [0x0, 0x1, 0x2, 0x3, 0x4, 0x5, 0x6, 0x7, 0x8, 0xf] {
            assert!(ahb_memory_type_rank(ordinary) < ahb_memory_type_rank(0x10));
            assert!(ahb_memory_type_rank(ordinary) < ahb_memory_type_rank(0x20));
        }
        assert!(ahb_memory_type_rank(0x10) < ahb_memory_type_rank(0x20));
    }

    #[test]
    fn ahb_memory_type_rank_orders_the_non_device_local_fallbacks() {
        // When no DEVICE_LOCAL type is compatible, host-visible types are the
        // better guess than a type with no host access at all.
        assert_eq!(ahb_memory_type_rank(0x6), 3); // HOST_VISIBLE|HOST_COHERENT
        assert_eq!(ahb_memory_type_rank(0x2), 4); // HOST_VISIBLE
        assert_eq!(ahb_memory_type_rank(0x8), 5); // HOST_CACHED only
        assert_eq!(ahb_memory_type_rank(0x0), 5);
    }
}
