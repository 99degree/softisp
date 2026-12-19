//! Input mode and output layout types. Split out of `mnnengine/mod.rs`.

use super::*;

/// Output tensor facts fixed once the session has been resized.
///
/// Derived in `prepare()` so `run_prepared()` does not pay for another tensor
/// lookup, FFI shape read or packing decision on the visible path.
#[cfg(any(feature = "mnn", test))]
#[derive(Debug, Clone, Copy)]
pub(super) struct OutputLayout {
    pub(super) out_type: i32,
    pub(super) out_h: usize,
    pub(super) out_w: usize,
    pub(super) graph_channels: usize,
    pub(super) pixels: usize,
    pub(super) graph_elem: usize,
    pub(super) packed_u32: bool,
    pub(super) packed_display: bool,
    pub(super) is_raw_output: bool,
    pub(super) channel_mismatch: bool,
}

#[cfg(feature = "mnn")]
pub(crate) struct PreparedMeta {
    pub(super) w: u32,
    pub(super) h: u32,
    pub(super) target_width: u32,
    pub(super) target_height: u32,
    pub(super) sensor_max: f32,
    pub(super) bayer_pattern: i32,
    pub(super) output_format: OutputFormat,
    pub(super) mode: InputMode,
    pub(super) shape: Vec<i32>,
    pub(super) output_name: String,
    pub(super) output_name_c: CString,
    pub(super) layout: OutputLayout,
    pub(super) out_ptr: *mut f32,
    pub(super) max_out: i32,
    pub(super) buf_id: Option<usize>,
    pub(super) zero_copy: bool,
    /// The output tensor was bound to a caller-owned AHB before `resizeSession`,
    /// so inference must skip `copyToHostTensor` and read from the AHB mapping.
    pub(super) output_ahb: bool,
    pub(super) input_generation: u64,
    /// Exact AHB pointer bound before resize. Camera frames change this every
    /// capture, so `run_prepared()` must rebind and force tensor re-acquisition.
    pub(super) input_ahb_ptr: *mut std::ffi::c_void,
    pub(super) output_generation: u64,
    pub(super) prep_setup_ns: u64,
    pub(super) prep_tensors_ns: u64,
}

/// Where a finished frame's pixels can be read from.
#[cfg(feature = "mnn")]
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum OutputHome {
    /// The GPU wrote the frame into the caller's AHB; host memory is empty.
    Ahb,
    /// The caller supplied a host-mapped output buffer, but the AHB binding
    /// was unusable, so MNN ran the zero-copy path into that buffer.
    CallerBuffer,
    /// The engine's own pool buffer holds the frame.
    PoolBuffer,
}

#[cfg(feature = "mnn")]
pub(super) fn output_home(output_ahb: bool, caller_buffer: bool) -> OutputHome {
    match (output_ahb, caller_buffer) {
        (true, _) => OutputHome::Ahb,
        (false, true) => OutputHome::CallerBuffer,
        (false, false) => OutputHome::PoolBuffer,
    }
}

/// How the engine feeds the model's input tensor. Inferred at build() from
/// the MNN model's declared input shape (channels) and element type.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum InputMode {
    /// `[1,2,H,W/2]` INT32 — packed u16 pairs split into even/odd i32 lanes
    /// on CPU (the packed-INT32 convention).
    SplitInt32,
    /// `[1,2,H,W/2]` INT16 — packed u16 pairs split into even/odd **i16**
    /// lanes on CPU. The graph input was declared INT16 and MNN kept the
    /// width, so the split stays 16-bit: half the scratch memory of
    /// [`Self::SplitInt32`] and no widening pass.
    SplitInt16,
    /// `[1,2,H,W/2]` FLOAT32 — the same two lanes, widened to f32 on the host.
    ///
    /// Reached only when the converted model really declares a float input with
    /// two channels. The width the graph ends up with is decided by the block's
    /// ONNX `value_info` (INT16 stays INT16 / INT32 stays INT32), not by the
    /// converter widening anything, so a two-lane float model is a deliberate
    /// declaration rather than an accidental upcast.
    SplitFloat,
    /// `[1,1,H,W]` FLOAT32 — native int16 buffer converted to f32 on CPU
    /// (unpack_blc16 / UnpackCfa-style heads).
    RawFloat,
    /// `[1,1,H,W]` integer — caller buffer passed through as-is, at the
    /// width the graph declared (INT16 or INT32).
    RawInt,
}
// TODO(engine-seams): MNN Vulkan int-op coverage for the gpu_split head (BitwiseAnd/BitShift on
// INT32) is UNKNOWN from code; code assumes MNN Vulkan cannot run integer elementwise ops
// (unpack.rs:7-10, mnnengine/mod.rs:220-222). Settle with a device run of LITE+use_gpu_split_head
// through mnn before selecting mnn. See docs/isp/20261219-engine-profile-matrix.md
impl MnnEngine {
    #[cfg(any(feature = "mnn", test))]
    pub(super) fn derive_output_layout(
        shape: &[i32],
        out_type: i32,
        output_format: OutputFormat,
        has_fused_display: bool,
        target_width: u32,
        target_height: u32,
    ) -> OutputLayout {
        let is_raw_output = output_format.is_raw_output();
        let mut out_h = target_height as usize;
        let mut out_w = target_width as usize;
        let mut graph_channels = output_format.channel_count();
        let mut channel_mismatch = false;

        if shape.len() == 4 && shape[2] > 0 && shape[3] > 0 {
            graph_channels = shape[1].max(1) as usize;
            out_h = shape[2] as usize;
            out_w = shape[3] as usize;
            let packed_u8_tail = !is_raw_output
                && !matches!(output_format, OutputFormat::PackedRgb)
                && graph_channels == 1
                && (out_type != 4 || has_fused_display);
            let expected = if packed_u8_tail {
                1
            } else {
                output_format.channel_count()
            };
            channel_mismatch = graph_channels != expected;
        }

        let packed_word_tail = !is_raw_output && graph_channels == 1;
        let packed_display_by_type = packed_word_tail && out_type != 4;
        let packed_u32 =
            matches!(output_format, OutputFormat::PackedRgb) && matches!(out_type, 5 | 6);
        let is_u8_format = !is_raw_output && !matches!(output_format, OutputFormat::PackedRgb);
        let packed_display = packed_u32
            || packed_display_by_type
            || (has_fused_display && is_u8_format && packed_word_tail);

        OutputLayout {
            out_type,
            out_h,
            out_w,
            graph_channels,
            pixels: out_h * out_w,
            graph_elem: if output_format.is_fp16() { 2 } else { 4 },
            packed_u32,
            packed_display,
            is_raw_output,
            channel_mismatch,
        }
    }
}
