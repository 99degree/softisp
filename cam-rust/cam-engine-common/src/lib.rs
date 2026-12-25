//! Engine logic shared by the ISP engine crates.
//!
//! Pure functions over arrays and `cam_types` parameters that more than one
//! engine needs. The crate sits below `cam-isp` so the engines share the
//! math without depending on each other:
//!
//! ```text
//! cam-types ◄── cam-engine-common ◄── cam-isp (re-exports)
//! ```
//!
//! It must stay always-on and import nothing feature-gated: engine-specific
//! code (session pools, `ExternalBuffer` wrappers, controller-feed adapters)
//! stays in the engine crates. The AHB present layer is the exception: it is
//! app/display-side protocol shared by every engine (the `ASurfaceControl`
//! layer, the output slot and its lease), so it lives here too — Vulkan-free,
//! with no `wgpu`/`ash` dependency (`present` only calls into
//! `cam-native-android` and the platform's own surface-control entry points).

pub mod bayer;
pub mod display;
pub mod folding;
pub mod frame_stats;
pub mod geometry;
pub mod isp_params_layout;
pub mod present;
pub mod stats;
pub mod tiling;
