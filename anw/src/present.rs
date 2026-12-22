//! Frame presentation helpers. Split out of `app.rs`.

use crate::app::FrameKind;
use crate::presentation::WindowTarget;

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

/// Whether the wgpu surface swapchain owns the window's buffer queue.
///
/// After the swapchain presented once, `ANativeWindow_lock`/dequeue from the
/// CPU or AHB present paths fails, so they must stay out of the window.
/// `wgpu_present::owns_window` tracks the latch: it is set once `present_job`
/// queues a frame to the swapchain and reset by `on_window_terminated`.
/// Without `burn-wgpu` there is no surface, so it never owns the window.
pub(crate) fn window_owned_by_surface() -> bool {
    #[cfg(feature = "burn-wgpu")]
    {
        crate::wgpu_present::owns_window()
    }
    #[cfg(not(feature = "burn-wgpu"))]
    {
        false
    }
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
