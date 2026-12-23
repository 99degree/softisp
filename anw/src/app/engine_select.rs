//! Runtime ISP backend selection and AHB output policy.

use super::write_line;

/// ISP engine requested for this run.
///
/// Resolved at runtime, not at build time: every engine library the shim
/// staged is registered first (`libcam_burn.so`, `libcam_tract.so`,
/// `libcam_mnn.so`), then `SOFTISP_ENGINE` (or
/// `setprop debug.softisp.engine <name>`) picks one by name: `burn`, `tract`,
/// `mnn`, `cpu`, or `auto` for the highest-priority registered engine.
/// Matching is case-insensitive: an exact engine name wins, then a family
/// prefix (e.g. `mnn_vulkan`), so one core image can run any backend the
/// device has.
pub(super) fn engine_name() -> String {
    // A marker file cannot carry a value, so the name is read from a plain
    // file first: `echo tract > /sdcard/download/softisp-engine`.
    if let Ok(value) = std::fs::read_to_string(ENGINE_FILE) {
        let name = value.trim();
        if !name.is_empty() {
            return name.to_string();
        }
    }
    crate::runtime_config::ENGINE
        .value()
        .unwrap_or_else(|| "auto".to_string())
}

/// File naming the engine to run, see [`engine_name`].
const ENGINE_FILE: &str = "/sdcard/download/softisp-engine";

/// Whether the selected engine can fill `IspFrame::data` with host pixels.
///
/// The direct Vulkan engine only writes into the worker's output
/// `AHardwareBuffer`, so on a device without an AHB presenter the output AHB
/// must stay enabled and the CPU blit reads its mapping. Forcing host output
/// would leave the direct engine without a destination and drop every frame.
pub(super) fn engine_needs_ahb_output() -> bool {
    cfg!(all(feature = "direct_vulkan", not(feature = "burn")))
}

/// Stop the workers from writing into the output AHB after a presenter miss.
///
/// Host-pixel engines fall back to the CPU blit, so the AHB is dead weight and
/// leaving it on would present a buffer MNN never filled. The direct Vulkan
/// engine has no host-pixel path at all: without the AHB it drops every frame,
/// so the AHB stays enabled and the CPU blit reads its mapping.
pub(super) fn disable_ahb_output_after_presenter_failure() {
    if engine_needs_ahb_output() {
        write_line(
            "WARN",
            "ahb",
            "keeping AHB output enabled: the direct Vulkan engine has no host-pixel path, \
             so the CPU blit reads the AHB mapping",
        );
    } else {
        crate::ahb_output::force_host_output();
    }
}
