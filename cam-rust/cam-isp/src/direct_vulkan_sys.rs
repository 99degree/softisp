//! Minimal FFI for the standalone Vulkan RAW16→BGRA compute module.
//!
//! The module is intentionally independent of MNN. It imports AHardwareBuffer
//! handles as Vulkan external memory and binds them to `VkBuffer` objects, so
//! the input and output remain opaque byte containers.

use std::ffi::{c_char, c_int, c_void, CStr};
use std::ptr;

extern "C" {
    fn dv_context_create() -> *mut c_void;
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
    ) -> c_int;
    fn dv_run_ahb_fd_isp(
        ctx: *mut c_void,
        input_ahb: *mut c_void,
        input_len: usize,
        output_ahb: *mut c_void,
        output_len: usize,
        params: *const DvIspParams,
    ) -> c_int;
    fn dv_run_ahb_image_isp(
        ctx: *mut c_void,
        input_ahb: *mut c_void,
        input_len: usize,
        output_ahb: *mut c_void,
        params: *const DvIspParams,
    ) -> c_int;
    fn dv_run_ahb_fd_image_isp(
        ctx: *mut c_void,
        input_ahb: *mut c_void,
        input_len: usize,
        output_ahb: *mut c_void,
        params: *const DvIspParams,
    ) -> c_int;
}

/// `flags` bit: run the fused ISP instead of the grey preview.
pub const DV_FLAG_ISP: u32 = 1;
/// `flags` bit: legacy preview averages each packed pair.
pub const DV_FLAG_AVERAGE: u32 = 2;
/// `flags` bit: legacy strided preview inverts the sample.
pub const DV_FLAG_INVERT: u32 = 4;

/// Push-constant payload shared with `direct_vulkan/direct_vulkan.cpp`.
///
/// Exactly 128 bytes, the minimum `maxPushConstantsSize` every Vulkan device
/// supports. The field order mirrors the GLSL `Params` block in
/// `direct_vulkan/raw16_bgra*.comp` and the C++ `DvIspParams`; change all
/// three together.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DvIspParams {
    pub in_width: u32,
    pub in_height: u32,
    pub out_width: u32,
    pub out_height: u32,
    pub flags: u32,
    pub bayer_pattern: u32,
    pub input_stride_bytes: u32,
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

impl Default for DvIspParams {
    fn default() -> Self {
        Self {
            in_width: 0,
            in_height: 0,
            out_width: 0,
            out_height: 0,
            flags: 0,
            bayer_pattern: 0,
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
        let ctx = unsafe { dv_context_create() };
        if ctx.is_null() {
            return Err(format!(
                "Vulkan compute context unavailable: {}",
                last_error()
            ));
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
    pub fn run_ahb_isp(
        &self,
        input: *mut c_void,
        input_len: usize,
        output: *mut c_void,
        output_len: usize,
        params: &DvIspParams,
    ) -> Result<(), String> {
        if input.is_null() || output.is_null() {
            return Err("null AHardwareBuffer in direct Vulkan ISP run".to_string());
        }
        let rc = unsafe { dv_run_ahb_isp(self.ctx, input, input_len, output, output_len, params) };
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
    ) -> Result<(), String> {
        if input.is_null() || output.is_null() {
            return Err("null AHardwareBuffer in direct Vulkan fd ISP run".to_string());
        }
        let rc =
            unsafe { dv_run_ahb_fd_isp(self.ctx, input, input_len, output, output_len, params) };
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
    ) -> Result<(), String> {
        if input.is_null() || output.is_null() {
            return Err("null AHardwareBuffer in direct Vulkan image ISP run".to_string());
        }
        let rc = unsafe { dv_run_ahb_image_isp(self.ctx, input, input_len, output, params) };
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
    ) -> Result<(), String> {
        if input.is_null() || output.is_null() {
            return Err("null AHardwareBuffer in direct Vulkan fd image ISP run".to_string());
        }
        let rc = unsafe { dv_run_ahb_fd_image_isp(self.ctx, input, input_len, output, params) };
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
}
