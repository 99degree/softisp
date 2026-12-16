//! Build-time ISP backend selection and AHB output policy.

use super::write_line;

/// ISP backend requested at build time.
///
/// `burn` is the default and names the Burn engine, which executes the ISP
/// graph as standard ONNX primitive ops. `mnn` builds name the Vulkan MNN
/// engine, whose runtime libraries are bundled into the APK's
/// `lib/arm64-v8a` by `runtime_libs`; Burn takes precedence when both are
/// enabled. `tract` selects the CPU engine loaded from `libcam_tract.so`.
/// Without any of them the CPU engine is the only choice.
#[cfg(feature = "tract")]
pub(super) const ENGINE_NAME: &str = "tract";
#[cfg(all(feature = "burn-wgpu", not(feature = "tract")))]
pub(super) const ENGINE_NAME: &str = "burn_wgpu";
#[cfg(all(
    feature = "burn-vulkan",
    not(feature = "burn-wgpu"),
    not(feature = "tract")
))]
pub(super) const ENGINE_NAME: &str = "burn_vulkan";
#[cfg(all(
    feature = "burn",
    not(any(feature = "burn-vulkan", feature = "burn-wgpu")),
    not(feature = "tract")
))]
pub(super) const ENGINE_NAME: &str = "burn_cpu";
#[cfg(all(
    feature = "direct_vulkan",
    not(feature = "burn"),
    not(feature = "tract")
))]
pub(super) const ENGINE_NAME: &str = "direct_vulkan";
#[cfg(all(
    feature = "mnn",
    not(any(feature = "burn", feature = "direct_vulkan")),
    not(feature = "tract")
))]
pub(super) const ENGINE_NAME: &str = "mnn_vulkan";
#[cfg(not(any(
    feature = "burn",
    feature = "mnn",
    feature = "direct_vulkan",
    feature = "tract"
)))]
pub(super) const ENGINE_NAME: &str = "cpu";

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
