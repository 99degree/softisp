//! `com.softisp.camera` — the NativeActivity loop owned by the `softisp` cdylib.
//!
//! The app has no Java or C layer: `android-activity` provides the
//! `NativeActivity` lifecycle, the NDK camera2 API is called directly through
//! `ndk-sys`, and the resulting Bayer frames go through `cam-isp` before being
//! blitted to the `ANativeWindow`. Diagnostics land in
//! `/sdcard/download/softisp-app.log`; see [`crate::crashlog`].
//!
//! The supporting modules are declared at the crate root; this module owns the
//! activity entry point and the frame presentation loop.

use std::ffi::c_void;
use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use crate::ahb_output::AhbView;
use crate::camera::{take_fatal_camera_error, CameraSession, RawFrame};
use crate::crashlog::{self, write_line};
mod activity;
mod display_format_select;
mod engine_select;
use engine_select::*;
mod preview;
mod profile_select;
pub(crate) use crate::frame_stats::*;
use crate::geometry::*;
use crate::pipeline::PipelineConfig;
use crate::pipeline_runner::PipelineRunner;
use crate::present::*;
use crate::presentation::WindowTarget;
use crate::storage::{probe, Access};
use android_activity::ndk::native_window::NativeWindow;
use android_activity::{AndroidApp, InputStatus, MainEvent, PollEvent};
use cam_isp::controller::IspController;
use cam_isp::engine::{select_engine_by_name, IspEngine};
use cam_isp::profile::PipelineProfile;
use cam_isp::{release_native_window, set_native_window};
use cam_types::frame_bytes::FrameBytes;
use cam_types::mmap_buffer::MmapVec;
use display_format_select::configured_pattern;
use preview::*;
use profile_select::{apply_override, configured_profile, default_profile};

/// Frames processed between two stat lines.
///
/// The preview runs at ~1 fps on this hardware, so the old value of 30 meant a
/// status line every half minute — and a session that ended before frame 30
/// (the camera reports an error after ~20 s) never printed one at all. That is
/// why a black preview produced no content report to compare against. Five
/// gives a line every few seconds.
const STATS_INTERVAL_FRAMES: u64 = 5;

/// How long the event loop blocks waiting for a new frame or lifecycle event.
///
/// A finite timeout keeps the preview ticking even when the camera produces
/// nothing, so the surface is repainted instead of freezing.
const POLL_TIMEOUT: Duration = Duration::from_millis(10);

/// Wall-clock budget for one capture + ISP + present pass.
///
/// The capture queue holds three frames, so exceeding this self-throttles the
/// preview instead of letting latency grow without bound.
const FRAME_BUDGET: Duration = Duration::from_millis(500);

/// Route `log::` records to the app log *and* logcat.
///
/// The app has no Java layer, and the default `log` implementation discards
/// everything, which would make the engine/block-chain diagnostics invisible.
///
/// The file half matters more than it looks: `android_logger` alone sends
/// records to logcat, which needs the READ_LOGS grant to read and whose 256 KiB
/// ring buffers drain quickly. Everything that distinguishes "the ISP failed"
/// from "the ISP succeeded but nothing was drawn" lives in those records, and
/// losing them makes the two look identical. See [`crate::crashlog::install_logger`].
fn init_logger() {
    crashlog::install_logger();
}

/// Whether the post-CCM downscale is enabled.
///
/// **On by default.** The cosmetic stages and the display tensor all pay per RGB
/// pixel, while the Bayer stages above them cost a quarter of that per pixel.
/// Demosaic halves both edges, so this cap applies to the *post-demosaic* frame:
/// a 2592x1940 sensor is 1296x970 RGB and already fits, while a 4640x3472 one is
/// 2320x1736 and gets divided by two.
///
/// Enabling this prevents window geometry mismatches that cause continuous
/// window recreation and frame flickering on devices where the display size
/// doesn't match the pipeline output size.
const TAIL_DOWNSCALE_ENABLED: bool = true;

/// Resource snapshot around engine construction. The fused Vulkan death
/// happens inside MNN's `createSession` with no tombstone, so the only way to
/// tell which construction step exhausts the process is a paired before/after
/// record of virtual size, resident pages and open descriptors.
fn log_build_resources(stage: &str) {
    let status = std::fs::read_to_string("/proc/self/status").unwrap_or_default();
    let mut vm_size = "?";
    let mut vm_rss = "?";
    for line in status.lines() {
        if let Some(value) = line.strip_prefix("VmSize:") {
            vm_size = value.trim();
        } else if let Some(value) = line.strip_prefix("VmRSS:") {
            vm_rss = value.trim();
        }
    }
    let fds = std::fs::read_dir("/proc/self/fd").map_or(0, |dir| dir.count());
    log::info!("build resources [{stage}]: VmSize={vm_size} VmRSS={vm_rss} fds={fds}");
}

/// How the bytes in a [`LastFrame`] are laid out.
#[derive(Clone, Copy, PartialEq, Eq)]
pub(crate) enum FrameKind {
    /// Interleaved BGRA bytes, one pixel per 4 bytes.
    Bgra,
    /// Planar RGB f32 (`[1,3,H,W]` in `[0,1]`), only for non-production
    /// chains built with `DisplayBlock::FloatRgb`. The camera preview uses
    /// packed RGB and never takes this path.
    PlanarRgbF32,
}

/// The last successfully processed frame, kept to repaint the surface.
///
/// The payload is [`FrameBytes`]: storing it or cloning it for a repaint is a
/// refcount bump, not a frame copy.
///
/// The optional view shares ownership of its AHB allocation, so it stays valid
/// even after the worker's slot is replaced; a repaint skips it while the
/// worker has marked the slot busy for the next inference.
type LastFrame = (FrameBytes, u32, u32, FrameKind, Option<AhbView>);

/// Convert a raw u16 Bayer frame to grayscale BGRA for the debug preview.
///
/// Mapping-backed ([`MmapVec`]) instead of a heap `Vec`: 20.1 MB per debug
/// frame at 2592x1940 would churn the scudo quarantine. A failed mapping
/// returns an empty frame with a warning instead of failing the frame.
pub(crate) fn raw_to_grayscale_bgra(frame: &RawFrame) -> MmapVec<u8> {
    // This is a debug-only preview path, never the production APK flow: the
    // real path runs the fused ISP and presents packed BGRA. A line here makes
    // an accidental `set_show_raw(true)` visible instead of silently showing a
    // grayscale frame that looks like a broken ISP.
    log::info!(
        "DEBUG raw_to_grayscale_bgra: showing raw {}x{} grayscale (production path is packed ISP BGRA)",
        frame.width,
        frame.height
    );
    write_line(
        "INFO",
        "debug",
        &format!(
            "raw_to_grayscale_bgra DEBUG path active ({}x{}), production uses packed ISP BGRA",
            frame.width, frame.height
        ),
    );
    let w = frame.width as usize;
    let h = frame.height as usize;
    let samples = w * h;
    let Ok(mut bgra) = MmapVec::<u8>::zeroed(samples * 4) else {
        log::warn!("raw_to_grayscale_bgra: mmap failed; showing an empty debug frame");
        return MmapVec::empty();
    };
    let mut min_val = u16::MAX;
    let mut max_val = u16::MIN;
    // Clamp to the frame geometry: the display buffer is exactly `w * h`
    // pixels, so padded or oversized sample counts must not index past it.
    // An AHB skip-CPU frame (`data` empty) renders fully black.
    for &sample in frame.data.iter().take(samples) {
        min_val = min_val.min(sample);
        max_val = max_val.max(sample);
    }
    let range = (max_val.saturating_sub(min_val)).max(1) as u32;
    for (i, &sample) in frame.data.iter().take(samples).enumerate() {
        let normalized = ((sample.saturating_sub(min_val)) as u32 * 255) / range;
        let gray = normalized as u8;
        let idx = i * 4;
        bgra[idx] = gray; // B
        bgra[idx + 1] = gray; // G
        bgra[idx + 2] = gray; // R
        bgra[idx + 3] = 255; // A
    }
    bgra
}

/// Log where the loader's `$ORIGIN` actually resolves at runtime.
///
/// `cargo-apk2` bundles libs under `lib/arm64-v8a`, but Android flattens them
/// into a single private `nativeLibraryDir` (typically `lib/arm64`). Reading
/// the mapped path of this cdylib is the only reliable way to tell whether a
/// relative rpath such as `$ORIGIN/lib/arm64-v8a` points somewhere real.
fn log_origin() {
    let mapped = std::fs::read_to_string("/proc/self/maps").unwrap_or_default();
    let origin = mapped
        .lines()
        .filter_map(|line| line.rsplit_once(' ').map(|(_, path)| path))
        .find(|path| path.ends_with("/libsoftisp.so"))
        .and_then(|path| Path::new(path).parent());

    match origin {
        Some(dir) => {
            log::info!("loader $ORIGIN: {}", dir.display());
            let mut libs: Vec<String> = std::fs::read_dir(dir)
                .into_iter()
                .flatten()
                .filter_map(Result::ok)
                .filter_map(|entry| {
                    let name = entry.file_name().to_string_lossy().into_owned();
                    name.ends_with(".so").then_some(name)
                })
                .collect();
            libs.sort();
            log::info!(
                "libs visible in $ORIGIN: {}",
                if libs.is_empty() {
                    "NONE".to_owned()
                } else {
                    libs.join(", ")
                }
            );
        }
        None => log::warn!("could not resolve loader $ORIGIN from /proc/self/maps"),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ahb_presentation_never_reads_pixels_on_the_cpu() {
        // Opening a CPU read window waits for the GPU fence and used to stall
        // the presenter long enough to kill the camera session.
        let host = [1u8, 2, 3, 4];
        assert!(cpu_bytes_for_presentation(true, &host).is_empty());
        assert_eq!(cpu_bytes_for_presentation(false, &host), &host);
    }

    #[test]
    fn cpu_blit_presentation_uses_real_pixels() {
        // Path B (`ASurfaceControl_createFromWindow`) is missing on some
        // devices; the fallback blit must not be handed an empty slice.
        let pixels = [0x11u8, 0x22, 0x33, 0x44];
        assert_eq!(cpu_bytes_for_presentation(false, &pixels), &pixels);
    }

    #[test]
    fn idle_repaint_is_disabled_for_ahb_display() {
        // SurfaceFlinger retains the last buffer; replaying the transaction
        // only floods its queue. Host-blit presentation still needs repaints.
        assert!(!repaint_allowed(true));
        assert!(repaint_allowed(false));
    }

    #[test]
    fn host_pixels_are_never_shadowed_by_an_ahb_handle() {
        // A worker can hold an output slot while the engine still returned the
        // frame in host memory. Preferring the handle there reads memory MNN
        // never filled, which is how the preview went black.
        assert_eq!(present_source(970 * 1296 * 4, true), PresentSource::Host);
        assert_eq!(present_source(4, false), PresentSource::Host);
    }

    #[test]
    fn only_a_true_zero_copy_frame_presents_from_the_ahb() {
        assert_eq!(present_source(0, true), PresentSource::Ahb);
        assert_eq!(present_source(0, false), PresentSource::Host);
    }

    #[test]
    fn alpha_only_frames_are_not_mistaken_for_empty_ones() {
        // A display shader that writes alpha but no colour leaves RGB at 0.
        // The diagnostic has to say so instead of blaming a missing buffer.
        let mut bgra = vec![0u8; 8];
        bgra[3] = 255;
        bgra[7] = 255;
        assert_eq!(frame_stats(&bgra).max, 0);
        assert_eq!(alpha_max(&bgra), 255);
        assert_eq!(bgra_word_hex(&bgra, 2), "ff000000 ff000000");
    }

    #[test]
    fn packed_words_report_their_real_channels() {
        // BGRA little-endian: b=1 g=2 r=3 a=4 prints as 04030201.
        let px = [1u8, 2, 3, 4];
        assert_eq!(bgra_word_hex(&px, 1), "04030201");
        assert_eq!(alpha_max(&px), 4);
    }

    #[test]
    fn post_ccm_downscale_aspect_fits_the_longest_edge_to_the_cap() {
        // Relaxed: no exact-integer-factor requirement. The longest edge is
        // aspect-fitted to the cap (mildest downscale that fits), at any ratio.
        // AdaptiveDownscaleBlock carries the non-integer source->target scale
        // (its `out_dims` reproduces MNN's floor(scale*input)), so the declared
        // and computed shapes stay consistent on MNN too.
        let (w, h) = post_ccm_downscale(2320, 1736, TAIL_MAX_EDGE);
        assert_eq!((w, h), (1920, 1437));
        assert_eq!(w.max(h), TAIL_MAX_EDGE);
        let src = 2320.0 / 1736.0;
        let dst = w as f64 / h as f64;
        assert!((src - dst).abs() < 1e-3, "aspect drifted: {src} vs {dst}");
    }

    #[test]
    fn post_ccm_downscale_is_the_mildest_fit_and_off_when_it_already_fits() {
        // 4640x3472 Bayer is 2320x1736 RGB; over the cap -> aspect-fit to it.
        assert_eq!(post_ccm_downscale(2320, 1736, TAIL_MAX_EDGE), (1920, 1437));
        // 3268x2448 Bayer is 1634x1224 RGB, which already fits -> no resample.
        assert_eq!(post_ccm_downscale(1634, 1224, TAIL_MAX_EDGE), (0, 0));
    }

    #[test]
    fn post_ccm_downscale_no_longer_skips_a_sensor_without_an_exact_factor() {
        // Old rule: no exact divisor under the cap -> (0,0), tail stayed at
        // demosaic size. Relaxed: aspect-fit to the cap at any ratio.
        assert_eq!(post_ccm_downscale(4000, 3001, TAIL_MAX_EDGE), (1920, 1440));
    }

    #[test]
    fn post_ccm_downscale_is_off_when_the_sensor_already_fits() {
        // Resampling a frame that already fits would cost detail for nothing.
        assert_eq!(post_ccm_downscale(1920, 1080, TAIL_MAX_EDGE), (0, 0));
        assert_eq!(post_ccm_downscale(1280, 720, TAIL_MAX_EDGE), (0, 0));
        assert_eq!(post_ccm_downscale(1920, 1920, TAIL_MAX_EDGE), (0, 0));
    }

    #[test]
    fn post_ccm_downscale_caps_a_tall_frame_by_its_long_edge() {
        // Portrait frame: the cap applies to the longer (vertical) edge; the
        // width aspect-fits alongside it.
        assert_eq!(post_ccm_downscale(1940, 2592, TAIL_MAX_EDGE), (1437, 1920));
        let (w, h) = post_ccm_downscale(1940, 2592, TAIL_MAX_EDGE);
        assert!(w <= super::TAIL_MAX_EDGE && h <= super::TAIL_MAX_EDGE);
    }

    #[test]
    fn sensor_orientation_maps_directly_to_clockwise_rotate_mode() {
        assert_eq!(rotate_mode_from_sensor_orientation(0), 0);
        assert_eq!(rotate_mode_from_sensor_orientation(90), 1);
        assert_eq!(rotate_mode_from_sensor_orientation(180), 2);
        assert_eq!(rotate_mode_from_sensor_orientation(270), 3);
        assert_eq!(rotate_mode_from_sensor_orientation(360), 0);
        assert_eq!(rotate_mode_from_sensor_orientation(-90), 3);
    }
}

#[cfg(test)]
mod frame_stats_tests {
    use super::frame_stats;

    #[test]
    fn black_frame_reports_zeros() {
        // This is the report that makes a black preview visible: every other
        // signal (frame count, size, present()) looks healthy.
        let black = vec![0u8; 4 * 100];
        let s = frame_stats(&black);
        assert_eq!(s.max, 0);
        assert_eq!(s.non_black_pct, 0.0);
        assert_eq!(s.mean_r, 0.0);
    }

    #[test]
    fn bgra_channels_are_read_in_order() {
        // Memory order is B,G,R,A; the summary must not swap red and blue.
        let px = [10u8, 20, 30, 255];
        let s = frame_stats(&px);
        assert_eq!(s.mean_b, 10.0);
        assert_eq!(s.mean_g, 20.0);
        assert_eq!(s.mean_r, 30.0);
        assert_eq!(s.max, 30);
        assert_eq!(s.non_black_pct, 100.0);
    }

    #[test]
    fn short_buffer_is_handled() {
        assert_eq!(frame_stats(&[]).max, 0);
        assert_eq!(frame_stats(&[1, 2]).max, 0);
    }
}

#[cfg(test)]
mod raw_stats_tests {
    use super::raw_stats;

    #[test]
    fn reports_range_and_mean() {
        let s = raw_stats(&[0, 512, 1023]);
        assert_eq!(s.min, 0);
        assert_eq!(s.max, 1023);
        assert!((s.mean - 511.67).abs() < 0.1);
    }

    #[test]
    fn black_capture_is_visible_in_the_numbers() {
        // An unexposed frame is all near-zero; this is what distinguishes
        // "sensor dark" from "ISP crushed it".
        let s = raw_stats(&[1, 2, 0, 3]);
        assert_eq!(s.max, 3);
        assert!(s.mean < 2.0);
    }

    #[test]
    fn empty_is_handled() {
        assert_eq!(raw_stats(&[]).max, 0);
    }
}

#[cfg(test)]
mod raw_to_grayscale_bgra_tests {
    use super::raw_to_grayscale_bgra;
    use crate::camera::RawFrame;
    use cam_types::mmap_buffer::MmapVec;

    #[test]
    fn ahb_skip_cpu_frame_renders_black_without_a_host_copy() {
        // An AHB frame carries no host samples any more (the zero-filled
        // placeholder is gone): the debug view must render a fully black
        // frame instead of scanning a ~10 MB mapping that never existed.
        let frame = RawFrame::ahb_skip_cpu(4, 2, 0, 4 * 2 * 2, None);
        let bgra = raw_to_grayscale_bgra(&frame);
        assert_eq!(bgra.len(), 4 * 2 * 4);
        assert!(bgra.iter().all(|&byte| byte == 0));
    }

    #[test]
    fn padded_sample_counts_are_clamped_to_the_frame_geometry() {
        // The display buffer is exactly `w * h` pixels. The old AHB
        // placeholder carried the padded stride length, so iterating it
        // unclamped indexed past the buffer; only the first `w * h` samples
        // may be read.
        let frame = RawFrame {
            data: MmapVec::from_slice(&[0x0000, 0x8000, 0xFFFF]).unwrap(),
            width: 2,
            height: 1,
            timestamp_ns: 0,
            ahb_capacity_bytes: 0,
            ahb: None,
        };
        let bgra = raw_to_grayscale_bgra(&frame);
        assert_eq!(bgra.len(), 2 * 4);
        // min 0, max 0x8000 over the first two samples: they normalize to
        // 0 and 255; the third (padded) sample must not appear.
        assert_eq!(&bgra[0..4], &[0, 0, 0, 255]);
        assert_eq!(&bgra[4..8], &[255, 255, 255, 255]);
    }
}
