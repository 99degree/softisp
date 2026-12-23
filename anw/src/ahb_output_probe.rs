//! Marker-gated device-validation probe for the output-side zero-copy gate.
//!
//! Default OFF: when `SOFTISP_AHB_OUTPUT_PROBE` / `debug.softisp.ahb_output_probe`
//! (or the `/sdcard/download/softisp-ahb-output-probe` marker) is unset this
//! module never runs and every allocation/import/present path keeps its
//! production behavior exactly as today — no code path is changed, no flag is
//! flipped, no allocation gains `GPU_DATA_BUFFER`.
//!
//! When enabled, `run_probe` runs once per session (from
//! [`crate::pipeline_runner::PipelineRunner::new`]) and answers the three
//! capability questions that gate the output-side zero-copy fix:
//!
//!   (a) Can gralloc allocate one RGBA AHB carrying both `GPU_DATA_BUFFER`
//!       and `GPU_SAMPLED_IMAGE` at once, so the GPU can pack/write into it
//!       and the presenter can import the same memory as a sampled texture?
//!       A matrix phase first maps which usage combinations gralloc accepts
//!       at all, and (a) runs against the first accepted dual-purpose
//!       combination instead of a hardcoded guess. gralloc rejects
//!       `GPU_DATA_BUFFER` for private RAW16 on this device
//!       (anw/src/camera/mod.rs:36), so image-shaped RGBA is its own question.
//!   (b) Can the engine's GPU context import an AHB via external memory,
//!       GPU-write into it, and read the write back?
//!   (c) Can the same AHB be imported as a sampled texture, and does the
//!       texture see the GPU-written pixels (fence/sync)?
//!
//! (b) and (c) run inside the engine's own GPU context
//! (`cam-burn/src/ahb_probe.rs`, reached through
//! [`cam_isp::engine::GpuEngine::probe_ahb_output`]): the AHB is imported on
//! the device that really stages the frames, not on a throwaway context.
//!
//! The matrix phase logs one `ahb-output-probe: matrix <usage>: ACCEPTED /
//! FAILED(rc)` line per combination at INFO; each check then logs a single
//! `ahb-output-probe: (N) ... PASS/FAIL/SKIP ...` line. The user runs the app
//! with the marker set and reads the log.
//!
//! No production allocation is changed: the probe allocates its own temporary
//! AHB, frees it, and never touches the worker's slot. Nothing is wired into
//! `frame_from_output`, the pack path, or the engine session.

use cam_isp::engine::GpuEngine;
use ndk_sys as sys;

use crate::runtime_config::AHB_OUTPUT_PROBE;

/// Run the one-shot capability probe.
///
/// Probe failures are logged, never fatal: a probe failure must never change
/// production behavior. `gpu` is the first engine's GPU capability, if any:
/// without one the GPU checks are skipped (the gralloc matrix still runs).
/// Called once per session from [`crate::pipeline_runner::PipelineRunner::new`].
pub(crate) fn run_probe(width: u32, height: u32, gpu: Option<&dyn GpuEngine>) {
    if !AHB_OUTPUT_PROBE.enabled() {
        return;
    }
    let _ = probe(width, height, gpu);
}

/// Geometry used for the probe AHBs. The probe answers device-capability
/// questions (gralloc usage acceptance, AHB import + GPU write, texture
/// visibility), so the exact size does not affect the go/no-go answer; 1080p
/// is a common display size that exercises real allocation paths. It is
/// intentionally fixed so the probe runs for every engine family.
pub(crate) fn probe_geometry() -> (u32, u32) {
    (1920, 1080)
}

fn probe(width: u32, height: u32, gpu: Option<&dyn GpuEngine>) -> Result<(), String> {
    let capacity = (width as usize)
        .saturating_mul(height as usize)
        .saturating_mul(4);

    // ---- usage matrix: what does gralloc accept on this device? ----------
    // The previously hardcoded combination was rejected on device
    // (rc=1, BAD_PARAMETER), so map the accepted usage space first; (a)/(b)/(c)
    // then run against the first accepted dual-purpose combination.
    let dual = probe_usage_matrix(width, height);

    // ---- (a) dual-purpose allocation -------------------------------------
    // Pure gralloc test: does it accept the chosen usage on an RGBA image?
    let Some((usage_label, usage)) = dual else {
        log::info!(
            "ahb-output-probe: (a) dual-purpose allocation {}x{} R8G8B8A8: FAIL \
             (no matrix combination accepted GPU_DATA_BUFFER|GPU_SAMPLED_IMAGE)",
            width,
            height
        );
        log::info!("ahb-output-probe: (b) GPU write: SKIPPED (no dual-purpose allocation)");
        log::info!("ahb-output-probe: (c) texture import: SKIPPED (no dual-purpose allocation)");
        return Ok(());
    };
    let (rc, ahb) = allocate_image_ahb(width, height, usage);
    if rc != 0 || ahb.is_null() {
        log::info!(
            "ahb-output-probe: (a) dual-purpose allocation {}x{} R8G8B8A8 + {usage_label}: \
             FAIL (re-allocation after matrix acceptance, rc={rc})",
            width,
            height
        );
        log::info!("ahb-output-probe: (b) GPU write: SKIPPED (dual-purpose allocation failed)");
        log::info!(
            "ahb-output-probe: (c) texture import: SKIPPED (dual-purpose allocation failed)"
        );
        return Ok(());
    }
    log::info!(
        "ahb-output-probe: (a) dual-purpose allocation {}x{} R8G8B8A8 + {usage_label}: PASS \
         (gralloc accepted the combined usage, {capacity}B)",
        width,
        height
    );

    // ---- (b) and (c) need the engine's GPU context -----------------------
    let result = match gpu {
        // SAFETY: the probe allocated `ahb` just above and keeps it alive
        // for the call.
        Some(gpu) => unsafe { gpu.probe_ahb_output(ahb as *mut std::ffi::c_void, width, height) },
        None => {
            log::info!("ahb-output-probe: (b) GPU write: SKIPPED (no GPU engine)");
            log::info!("ahb-output-probe: (c) texture import: SKIPPED (no GPU engine)");
            Ok(())
        }
    };

    unsafe { sys::AHardwareBuffer_release(ahb) };
    result
}

/// Allocate one `R8G8B8A8_UNORM` image AHB at `width`x`height` with `usage`.
///
/// Returns gralloc's raw result code and handle; the caller owns a non-null
/// handle and must release it.
fn allocate_image_ahb(width: u32, height: u32, usage: u64) -> (i32, *mut sys::AHardwareBuffer) {
    let mut desc: sys::AHardwareBuffer_Desc = unsafe { std::mem::zeroed() };
    desc.layers = 1;
    desc.format = sys::AHardwareBuffer_Format::AHARDWAREBUFFER_FORMAT_R8G8B8A8_UNORM.0;
    desc.width = width;
    desc.height = height;
    desc.usage = usage;

    let mut ahb: *mut sys::AHardwareBuffer = std::ptr::null_mut();
    let rc = unsafe { sys::AHardwareBuffer_allocate(&desc, &mut ahb) };
    (rc, ahb)
}

/// The usage combinations the matrix phase tries, in order.
///
/// The `+` rows extend the `CPU_READ|CPU_WRITE` base; the standalone rows
/// isolate which single usage gralloc refuses. The production display
/// combination and the production combination plus `GPU_DATA_BUFFER` are
/// included so one run shows whether the slot's own usage is still accepted
/// and whether it can simply gain the data-buffer bit. The previous (a)
/// combination is kept as the last row for comparison with earlier runs.
fn usage_matrix() -> [(&'static str, u64); 12] {
    let cpu = sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_CPU_READ_OFTEN.0
        | sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_CPU_WRITE_OFTEN.0;
    let sampled = sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_GPU_SAMPLED_IMAGE.0;
    let framebuffer = sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_GPU_FRAMEBUFFER.0;
    let data = sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_GPU_DATA_BUFFER.0;
    [
        ("CPU_READ|CPU_WRITE", cpu),
        ("CPU_READ|CPU_WRITE|GPU_SAMPLED_IMAGE", cpu | sampled),
        ("CPU_READ|CPU_WRITE|GPU_FRAMEBUFFER", cpu | framebuffer),
        ("CPU_READ|CPU_WRITE|GPU_DATA_BUFFER", cpu | data),
        ("GPU_SAMPLED_IMAGE|GPU_DATA_BUFFER", sampled | data),
        ("GPU_FRAMEBUFFER|GPU_DATA_BUFFER", framebuffer | data),
        ("GPU_DATA_BUFFER", data),
        ("GPU_SAMPLED_IMAGE", sampled),
        ("GPU_FRAMEBUFFER", framebuffer),
        (
            "CPU_READ|CPU_WRITE|GPU_FRAMEBUFFER|GPU_SAMPLED_IMAGE (production)",
            cpu | framebuffer | sampled,
        ),
        (
            "CPU_READ|CPU_WRITE|GPU_FRAMEBUFFER|GPU_SAMPLED_IMAGE|GPU_DATA_BUFFER",
            cpu | framebuffer | sampled | data,
        ),
        (
            "GPU_DATA_BUFFER|GPU_SAMPLED_IMAGE|GPU_FRAMEBUFFER",
            data | sampled | framebuffer,
        ),
    ]
}

/// Whether `usage` serves both zero-copy purposes the probe exercises: the
/// GPU storage-buffer pack (`GPU_DATA_BUFFER`) and the sampled texture import
/// (`GPU_SAMPLED_IMAGE`). `GPU_FRAMEBUFFER` is optional.
fn is_dual_purpose(usage: u64) -> bool {
    let data = sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_GPU_DATA_BUFFER.0;
    let sampled = sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_GPU_SAMPLED_IMAGE.0;
    let dual = data | sampled;
    (usage & dual) == dual
}

/// Try every usage combination once, logging `ACCEPTED` or `FAILED(rc)` per
/// line and releasing each allocation immediately. Returns the first accepted
/// dual-purpose combination, if any.
fn probe_usage_matrix(width: u32, height: u32) -> Option<(&'static str, u64)> {
    let mut dual = None;
    for (label, usage) in usage_matrix() {
        let (rc, ahb) = allocate_image_ahb(width, height, usage);
        if rc == 0 && !ahb.is_null() {
            log::info!("ahb-output-probe: matrix {label}: ACCEPTED");
            unsafe { sys::AHardwareBuffer_release(ahb) };
            if dual.is_none() && is_dual_purpose(usage) {
                dual = Some((label, usage));
            }
        } else {
            log::info!("ahb-output-probe: matrix {label}: FAILED(rc={rc})");
        }
    }
    dual
}

/// Allocate one RGBA AHB with the given usage flags. `Ok(())` on success (the
/// buffer is released again); `Err(rc)` when gralloc rejects the request.
#[cfg(test)]
fn alloc_ahb(width: u32, height: u32, usage: u64) -> Result<(), i32> {
    let mut desc: sys::AHardwareBuffer_Desc = unsafe { std::mem::zeroed() };
    desc.layers = 1;
    desc.format = sys::AHardwareBuffer_Format::AHARDWAREBUFFER_FORMAT_R8G8B8A8_UNORM.0;
    desc.width = width;
    desc.height = height;
    desc.usage = usage;
    let mut ahb: *mut sys::AHardwareBuffer = std::ptr::null_mut();
    let rc = unsafe { sys::AHardwareBuffer_allocate(&desc, &mut ahb) };
    if rc == 0 && !ahb.is_null() {
        unsafe { sys::AHardwareBuffer_release(ahb) };
        Ok(())
    } else {
        Err(rc)
    }
}

/// gralloc unit test for probe question (a): can one RGBA AHB carry
/// `GPU_DATA_BUFFER` alongside `GPU_SAMPLED_IMAGE | GPU_FRAMEBUFFER` — the
/// combination the zero-copy pack path (GPU writes the display) AND the
/// sampled texture import both need?
///
/// A CONTROL allocation (the production display flags, no `GPU_DATA_BUFFER`)
/// runs first so a failure disambiguates "gralloc rejects the flag" (control
/// OK, dual FAIL) from "gralloc is unavailable in this test context" (control
/// FAIL — the on-device probe is then the only answer). Pure gralloc: no GPU
/// device, no display. This is a diagnostic — the printed verdict is the
/// answer; the test body itself does not assert on the unknown result.
#[cfg(test)]
mod tests {
    use super::{alloc_ahb, probe_geometry};
    use ndk_sys as sys;

    /// The production display-slot usage (post ANR fix): CPU + framebuffer +
    /// sampled image, deliberately WITHOUT GPU_DATA_BUFFER.
    const CONTROL_USAGE: u64 = sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_CPU_READ_OFTEN
        .0
        | sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_CPU_WRITE_OFTEN.0
        | sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_GPU_FRAMEBUFFER.0
        | sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_GPU_SAMPLED_IMAGE.0;

    const GPU_DATA_BUFFER: u64 =
        sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_GPU_DATA_BUFFER.0;

    #[test]
    fn gralloc_dual_purpose_usage() {
        let (w, h) = probe_geometry();
        let control = alloc_ahb(w, h, CONTROL_USAGE);
        let dual = alloc_ahb(w, h, CONTROL_USAGE | GPU_DATA_BUFFER);
        println!("gralloc-test: geometry {w}x{h} R8G8B8A8");
        println!(
            "gralloc-test: control (CPU|FRAMEBUFFER|SAMPLED_IMAGE) -> {}",
            if control.is_ok() { "OK" } else { "REJECTED" }
        );
        println!(
            "gralloc-test: dual-purpose (+GPU_DATA_BUFFER)     -> {}",
            if dual.is_ok() { "OK" } else { "REJECTED" }
        );
        match (&control, &dual) {
            (Ok(_), Ok(_)) => println!(
                "gralloc-test: (a) PASS — dual-purpose usage accepted; \
                 the zero-copy pack path (GPU_DATA_BUFFER + displayable image) is viable"
            ),
            (Ok(_), Err(rc)) => println!(
                "gralloc-test: (a) FAIL — gralloc rejected GPU_DATA_BUFFER on an RGBA \
                 image (control OK, dual rc={rc}); hard wall: keep the CPU output window \
                 or use a separate data-buffer AHB"
            ),
            (Err(rc), _) => println!(
                "gralloc-test: (a) INCONCLUSIVE — control allocation rejected (rc={rc}); \
                 gralloc is unavailable in this test context, so the dual-purpose question \
                 needs the on-device probe (SOFTISP_AHB_OUTPUT_PROBE)"
            ),
        }
    }
}
