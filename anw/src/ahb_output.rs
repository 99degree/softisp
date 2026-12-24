//! AHB-backed output slots for the two ISP workers.
//!
//! The display path used to pay a `buf_bytes.to_vec()` copy of the whole
//! display tensor (~33 MB at 4K) on every frame. A slot here is an
//! `AHardwareBuffer` that the presenter imports, so display pixels land
//! straight in the buffer the presenter reads. There is no device→host copy
//! and no host allocation on the visible path.
//!
//! The slot is allocated as an **image** AHB —
//! `AHARDWAREBUFFER_FORMAT_R8G8B8A8_UNORM` at the frame's real width/height —
//! not as a BLOB. A BLOB (`width = capacity, height = 1`) is not displayable:
//! handing one to SurfaceFlinger via `ASurfaceTransaction` makes it build an
//! ExternalTexture of (capacity*4, 1), which exceeds the 16384 render-target
//! limit and ANRs the app (see `docs/build/PRESENT_TRIALS.md` and
//! `docs/isp/20261220-ahb-display-image.md`).
//!
//! The CPU read/write usage is kept: the engine's CPU-window decode fills the
//! slot through the CPU mapping (the surface data path writes through it).
//! `GPU_FRAMEBUFFER | GPU_SAMPLED_IMAGE` lets the presenter import the same
//! memory as an image. `GPU_DATA_BUFFER` is deliberately absent — the GPU
//! storage-buffer pack path needs it, and that path is gated off for image
//! slots (the worker logs the gate once).
//!
//! The optimization is **on by default**. Disable it without rebuilding via
//! `SOFTISP_OUTPUT_AHB=0` (also `off`, `false` or `no`), `SOFTISP_OUTPUT_AHB_OFF`,
//! or `/sdcard/download/softisp-output-ahb-off`. Per-frame slot diagnostics
//! still need a second switch (`SOFTISP_VERBOSE` / `/sdcard/download/softisp-verbose`);
//! the switch state itself is always written once at INFO.
//!
//! One slot is bound per worker and reused for every frame. Swapping AHBs
//! between frames would be silent corruption: an engine imports the AHB once,
//! at session resize. Each worker owns one slot sized for its frame for its
//! session lifetime; the other worker has its own, so the two engines never
//! contend.
//!
//! **Split (present-layer S5):** the slot/lease core (`AhbAllocation`,
//! `AhbView`, `AhbLease`, `AhbOutputSlot`, the release context) lives in
//! `cam_engine_common::present::slot` as shared display protocol. This module
//! keeps the app-side policy: the runtime switches, the allocation-usage
//! choice, and the worker handoff bundle.

#[cfg(target_os = "android")]
use std::ffi::{c_char, c_int, CStr};
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::OnceLock;

use cam_engine_common::present::slot;
use cam_types::runtime_config::Flag;

pub(crate) use cam_engine_common::present::slot::{
    AhbLease, AhbView, MAP_OWNER_PREVIEW, MAP_OWNER_WORKER,
};

#[cfg(target_os = "android")]
unsafe extern "C" {
    fn __system_property_get(name: *const c_char, value: *mut c_char) -> c_int;
}

#[cfg(target_os = "android")]
pub(crate) fn device_api_level() -> i32 {
    let mut value = [0u8; 8];
    let len = unsafe {
        __system_property_get(
            c"ro.build.version.sdk".as_ptr(),
            value.as_mut_ptr() as *mut c_char,
        )
    };
    if len <= 0 {
        return 0;
    }
    let value = unsafe { CStr::from_ptr(value.as_ptr() as *const c_char) };
    value
        .to_str()
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(0)
}

/// Host builds have no Android system properties: report an API level below
/// every Android gate so platform-dependent defaults fail closed. The ring
/// depth and the AHB API gate both resolve to their conservative value here;
/// the device-only paths are `#[cfg]`-gated anyway.
#[cfg(not(target_os = "android"))]
pub(crate) fn device_api_level() -> i32 {
    0
}

static ENABLED: AtomicBool = AtomicBool::new(true);
static VERBOSE: AtomicBool = AtomicBool::new(false);
static SWITCHES: OnceLock<()> = OnceLock::new();

/// First Android release with `AHardwareBuffer_*` in the NDK.
#[cfg(target_os = "android")]
const AHB_MIN_API: i32 = 26;

/// Whether the platform predates the AHB API.
#[cfg(target_os = "android")]
fn ahb_api_unavailable(api: i32) -> bool {
    api < AHB_MIN_API
}

fn env_disables_output_ahb(value: &str) -> bool {
    matches!(
        value.trim().to_ascii_lowercase().as_str(),
        "0" | "off" | "false" | "no"
    )
}

fn init_switches() {
    SWITCHES.get_or_init(|| {
        let disabled = crate::runtime_config::OUTPUT_AHB
            .value()
            .is_some_and(|value| env_disables_output_ahb(&value))
            || crate::runtime_config::OUTPUT_AHB_OFF.enabled();
        ENABLED.store(!disabled, Ordering::Relaxed);
        if crate::runtime_config::VERBOSE.enabled() {
            VERBOSE.store(true, Ordering::Relaxed);
        }
        #[cfg(target_os = "android")]
        {
            // AHardwareBuffer entered the NDK in API 26. The APK still
            // declares minSdk 24, so the default-on path must fail closed
            // instead of resolving a missing symbol at first frame.
            let api = device_api_level();
            if ahb_api_unavailable(api) && ENABLED.load(Ordering::Relaxed) {
                ENABLED.store(false, Ordering::Relaxed);
                log::error!(
                    "AHB output disabled: the AHardwareBuffer API is absent on device API {api} \
                     (needs >= {AHB_MIN_API}); output stays in host memory and the CPU blit presents"
                );
            }
        }
    });
}

/// Once the AHB-present surface path is unavailable, writing results into an
/// AHB buys nothing and leaves `Done.data` empty, which makes the CPU blit
/// show black. Workers re-check this every frame, so flipping it after the
/// window probe takes effect immediately.
static FORCE_HOST_OUTPUT: AtomicBool = AtomicBool::new(false);

pub(crate) fn force_host_output() {
    FORCE_HOST_OUTPUT.store(true, Ordering::SeqCst);
}

/// Whether the output AHB should be allocated from the CPU/system heap
/// (no GPU usage). Opt-in experiment: the `ahb_cpu_heap` runtime flag.
///
/// On an image slot this drops `GPU_FRAMEBUFFER | GPU_SAMPLED_IMAGE`, so the
/// allocation lands on the CPU heap and the presenter's texture import fails
/// cleanly: the surface path retires and the preview falls back to the CPU
/// blit / AHB present. (The original Turnip dma-buf motivation predates the
/// image shape; an image import over dma-buf is not wired up.)
fn cpu_heap_requested() -> bool {
    crate::runtime_config::AHB_CPU_HEAP.enabled()
}

/// Allocation usage for this app: the `ahb_cpu_heap` experiment drops the GPU
/// image bits, the normal display slot keeps them.
fn slot_usage() -> slot::AhbSlotUsage {
    if cpu_heap_requested() {
        slot::AhbSlotUsage::CpuHeap
    } else {
        slot::AhbSlotUsage::Display
    }
}

// ── Output AHB ring depth (real-time redesign A1a) ──────────────────────
//
// The Burn output ring lets the worker fill one slot while the presenter (and
// below it the compositor) still holds the previous one, removing the
// per-frame lease wait. It is only safe where the compositor reports a real
// buffer release: below API 36 the release callback fires immediately (fence
// `-1`, `cam_engine_common::present::android`), so a second slot could be
// overwritten while the surface is still scanning it out. Depth stays 1 there.

/// Output ring depth when the platform has a real compositor release callback:
/// the worker can be one buffer ahead of the display.
pub(crate) const BURN_RING_DEPTH: usize = 2;

/// Output ring depth where the release callback is not real (or the engine
/// binds one stable buffer): a single slot, serialized with the display.
pub(crate) const SINGLE_RING_DEPTH: usize = 1;

/// First Android release exporting
/// `ASurfaceTransaction_setBufferWithRelease`, the entry point through which
/// the compositor reports a presented buffer as reusable. The device trace
/// proved `buffer_released` fires from it on API 36+.
pub(crate) const RELEASE_CALLBACK_MIN_API: i32 = 36;

/// Runtime override for the Burn output ring depth, consistent with the
/// `SOFTISP_OUTPUT_AHB*` switches: `SOFTISP_OUTPUT_AHB_RING=1` (or
/// `debug.softisp.output_ahb_ring` / `/sdcard/download/softisp-output-ahb-ring`)
/// forces depth 1 for an A/B against the ring. Absent or any other value keeps
/// the platform default. The override can only lower the depth, never raise it
/// past what the release callback supports (see [`burn_output_ring_len_for`]).
pub(crate) const OUTPUT_AHB_RING: Flag = Flag::new(
    "SOFTISP_OUTPUT_AHB_RING",
    "debug.softisp.output_ahb_ring",
    Some("/sdcard/download/softisp-output-ahb-ring"),
);

/// Whether the platform reports a real compositor buffer-release callback.
/// Pure so the API gate is covered without a device.
pub(crate) fn release_callback_available(api: i32) -> bool {
    api >= RELEASE_CALLBACK_MIN_API
}

/// [`ring_override_from`] on a raw flag value: a positive depth, else `None`
/// (absent, `0`, garbage all keep the platform default).
fn ring_override_from(value: Option<&str>) -> Option<usize> {
    value
        .and_then(|value| value.trim().parse::<usize>().ok())
        .filter(|depth| *depth >= SINGLE_RING_DEPTH)
}

/// The Burn output ring depth for a platform API level and an optional runtime
/// override. Pure so the A1a gate is hermetically testable.
///
/// The platform default is [`BURN_RING_DEPTH`] when the release callback is
/// real (API 36+) and [`SINGLE_RING_DEPTH`] otherwise. The override may force
/// depth 1 (disable the ring) but is clamped to the platform default, so it can
/// never ask for a depth the compositor cannot honour on this device.
pub(crate) fn burn_output_ring_len_for(api: i32, override_depth: Option<usize>) -> usize {
    let platform = if release_callback_available(api) {
        BURN_RING_DEPTH
    } else {
        SINGLE_RING_DEPTH
    };
    override_depth.map_or(platform, |depth| depth.clamp(SINGLE_RING_DEPTH, platform))
}

/// The resolved Burn output ring depth for this device: the platform default
/// from [`device_api_level`] with the [`OUTPUT_AHB_RING`] override applied.
pub(crate) fn burn_output_ring_len() -> usize {
    burn_output_ring_len_for(
        device_api_level(),
        ring_override_from(OUTPUT_AHB_RING.value().as_deref()),
    )
}

pub(crate) fn output_ahb_enabled() -> bool {
    init_switches();
    !FORCE_HOST_OUTPUT.load(Ordering::SeqCst) && ENABLED.load(Ordering::Relaxed)
}

pub(crate) fn verbose_enabled() -> bool {
    init_switches();
    VERBOSE.load(Ordering::Relaxed)
}

/// Write the switch state once, before any worker starts.
pub(crate) fn log_switch_state() {
    init_switches();
    log::info!(
        "output AHB={} verbose={} ring={} ({} / {} / {} / {})",
        if output_ahb_enabled() { "on" } else { "off" },
        if verbose_enabled() { "on" } else { "off" },
        burn_output_ring_len(),
        crate::runtime_config::OUTPUT_AHB.env(),
        crate::runtime_config::OUTPUT_AHB_OFF.env(),
        crate::runtime_config::VERBOSE.env(),
        OUTPUT_AHB_RING.env()
    );
}

/// The output slot with this app's allocation policy applied.
///
/// `cam_engine_common::present::slot::AhbOutputSlot` owns the allocation, the
/// CPU mapping window and the lease state machine; this wrapper only chooses
/// the allocation usage from the app's runtime switches. Call sites use it
/// like the slot itself (`Deref`).
pub(crate) struct AhbOutputSlot(slot::AhbOutputSlot);

impl AhbOutputSlot {
    pub(crate) fn new(width: u32, height: u32, generation: u64) -> Result<Self, String> {
        slot::AhbOutputSlot::new(width, height, generation, slot_usage()).map(Self)
    }

    pub(crate) fn is_busy(&self) -> bool {
        self.0.is_busy()
    }
}

impl std::ops::Deref for AhbOutputSlot {
    type Target = slot::AhbOutputSlot;

    fn deref(&self) -> &Self::Target {
        &self.0
    }
}

/// A presentable AHB view together with the lease that keeps its slot busy.
///
/// One value, so a view can never travel to the presenter without the lease
/// that proves the allocation is still owned (and a released slot can never be
/// published as a presentable frame).
pub(crate) struct AhbFrame {
    pub(crate) view: AhbView,
    pub(crate) lease: AhbLease,
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn missing_surface_presenter_forces_host_output() {
        // With no ASurfaceControl the CPU blit is the only presenter. Keeping
        // output in an AHB leaves `Done.data` empty and the screen black.
        force_host_output();
        assert!(!output_ahb_enabled());
        force_host_output();
        assert!(!output_ahb_enabled());
    }

    #[test]
    fn output_ahb_disable_values() {
        for value in ["0", "off", "OFF", " false ", "no"] {
            assert!(env_disables_output_ahb(value), "{value} should disable AHB");
        }
        for value in ["1", "on", "true", ""] {
            assert!(
                !env_disables_output_ahb(value),
                "{value} should keep AHB on"
            );
        }
    }

    #[cfg(target_os = "android")]
    #[test]
    fn a_platform_without_the_ahb_api_disables_output() {
        // The APK declares minSdk 24 but AHardwareBuffer_* starts at 26.
        // Treating an absent API as available resolves a null symbol at the
        // first frame; the check has to fail closed.
        assert!(ahb_api_unavailable(24));
        assert!(ahb_api_unavailable(25));
        assert!(!ahb_api_unavailable(26));
        assert!(!ahb_api_unavailable(36));
    }

    #[test]
    fn ring_depth_is_two_only_with_a_real_release_callback() {
        // A1a: the API 36+ compositor reports a real buffer release, so the
        // Burn output ring may be depth 2. Below it the release callback fires
        // immediately and a second slot could be overwritten while displayed.
        assert!(release_callback_available(36));
        assert!(release_callback_available(37));
        assert!(!release_callback_available(35));
        assert!(!release_callback_available(26));

        assert_eq!(burn_output_ring_len_for(36, None), BURN_RING_DEPTH);
        assert_eq!(burn_output_ring_len_for(35, None), SINGLE_RING_DEPTH);
        assert_eq!(burn_output_ring_len_for(24, None), SINGLE_RING_DEPTH);
        // An absent/unknown API level (0 - what the non-Android build reports)
        // stays at depth 1. Asserted on the explicit value, never on
        // `device_api_level()`: the lib tests compile for the host, which on a
        // device build is `aarch64-linux-android` and would report the real
        // (possibly 36+) API, making the expectation run-dependent.
        assert_eq!(burn_output_ring_len_for(0, None), SINGLE_RING_DEPTH);
    }

    #[test]
    fn ring_override_can_only_lower_the_depth() {
        // Forcing depth 1 disables the ring on any platform (the A/B knob).
        assert_eq!(burn_output_ring_len_for(36, Some(1)), SINGLE_RING_DEPTH);
        // An override above the platform default is clamped: depth 2 is never
        // asked of a platform whose release callback fires immediately.
        assert_eq!(burn_output_ring_len_for(35, Some(2)), SINGLE_RING_DEPTH);
        assert_eq!(burn_output_ring_len_for(36, Some(2)), BURN_RING_DEPTH);
        assert_eq!(burn_output_ring_len_for(36, Some(4)), BURN_RING_DEPTH);
    }

    #[test]
    fn ring_override_parses_only_a_positive_depth() {
        assert_eq!(ring_override_from(None), None);
        assert_eq!(ring_override_from(Some("1")), Some(1));
        assert_eq!(ring_override_from(Some(" 2 ")), Some(2));
        // `0`, empty and garbage keep the platform default.
        assert_eq!(ring_override_from(Some("0")), None);
        assert_eq!(ring_override_from(Some("")), None);
        assert_eq!(ring_override_from(Some("garbage")), None);
    }
}
