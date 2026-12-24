//! Frame presentation helpers. Split out of `app.rs`.

use crate::app::FrameKind;
use crate::presentation::WindowTarget;
use cam_engine_common::present::{PresentError, Presented};

/// AHB-presented frames are handed to SurfaceFlinger by buffer handle; the
/// presenter never needs a CPU view of their pixels.
pub(crate) fn cpu_bytes_for_presentation(ahb_presented: bool, host: &[u8]) -> &[u8] {
    if ahb_presented {
        &[]
    } else {
        host
    }
}
/// Which copy of a finished frame actually holds the pixels.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum PresentSource {
    /// Pixels are in host memory and must be blitted.
    Host,
    /// The GPU wrote the frame into the worker's AHB.
    Ahb,
}
/// A non-empty host buffer always wins: it is the only copy the presenter can
/// prove was written. The AHB is used only when the engine left no host data,
/// which is exactly the true zero-copy case.
pub(crate) fn present_source(host_bytes: usize, ahb_present: bool) -> PresentSource {
    if host_bytes > 0 || !ahb_present {
        PresentSource::Host
    } else {
        PresentSource::Ahb
    }
}
/// SurfaceFlinger keeps the last buffer after `ASurfaceTransaction_apply`.
/// Replaying the same transaction on every idle event-loop turn floods its
/// queue and eventually blocks the presenter.
pub(crate) fn repaint_allowed(ahb_display: bool) -> bool {
    !ahb_display
}

/// Whether a present result actually put a frame on screen.
///
/// A zero-byte `Presented` means the sink dropped the frame (AHB layer hidden,
/// buffer refused): that is not a present, so it must not mark the first frame
/// shown or advance the caller's shown-frame accounting (audit defect #13).
pub(crate) fn presented_ok(result: &Result<Presented, PresentError>) -> bool {
    result.as_ref().is_ok_and(|presented| presented.bytes > 0)
}

/// Whether the present layer owns the window's buffer queue.
///
/// The wgpu swapchain presenter (Path A) is deleted, so no GPU surface ever
/// latches the window: `ANativeWindow_lock`/dequeue and the AHB present path
/// are free to use the window. The AHB/SurfaceControl path (cam-engine-common)
/// is the only presenter and never claims exclusive ownership.
pub(crate) fn window_owned_by_surface() -> bool {
    false
}
/// Present a frame regardless of how it is encoded.
pub(crate) fn present_frame(
    target: &WindowTarget<'_>,
    data: &[u8],
    w: u32,
    h: u32,
    kind: FrameKind,
) -> Result<usize, String> {
    match kind {
        FrameKind::Bgra => target.present(data, w, h),
        FrameKind::PlanarRgbF32 => {
            // Reinterpret the f32 payload without copying: the caller owns a
            // Vec<u8> whose alignment is only 1, so decode through
            // `from_le_bytes` rather than casting a slice.
            let floats: Vec<f32> = data
                .as_chunks::<4>()
                .0
                .iter()
                .map(|b| f32::from_le_bytes(*b))
                .collect();
            target.present_planar_rgb(&floats, w, h)
        }
    }
}

/// Present a frame whose rows may be padded (`stride` bytes apart).
///
/// The AHB output slot is gralloc-allocated, so its mapping rows can be wider
/// than the frame; the blit must walk them by `stride` or the picture shears.
/// Only the packed BGRA layout is row-addressed - a planar f32 frame has no
/// per-row stride - so it falls back to [`present_frame`] (the slot is always
/// an `R8G8B8A8` image, which the worker only reads as BGRA).
pub(crate) fn present_frame_strided(
    target: &WindowTarget<'_>,
    data: &[u8],
    stride: Option<usize>,
    w: u32,
    h: u32,
    kind: FrameKind,
) -> Result<usize, String> {
    match (kind, stride) {
        (FrameKind::Bgra, Some(stride)) => target.present_with_order_strided(
            data,
            w,
            h,
            stride,
            crate::presentation::PixelOrder::Bgra,
        ),
        _ => present_frame(target, data, w, h, kind),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_zero_byte_present_is_not_a_presented_frame() {
        // A zero-byte `Presented` is the sink's "dropped" answer (hidden
        // layer, refused buffer); only a positive byte count proves a frame
        // was shown (audit defect #13).
        assert!(!presented_ok(&Ok(Presented { bytes: 0 })));
        assert!(presented_ok(&Ok(Presented { bytes: 4 })));
        assert!(!presented_ok(&Err("dropped".to_string())));
    }
}
