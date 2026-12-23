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
//! code (AHB paths, session pools, `ExternalBuffer` wrappers, controller-feed
//! adapters) stays in the engine crates.

pub mod bayer;
pub mod display;
pub mod folding;
pub mod frame_stats;
pub mod geometry;
pub mod present;
pub mod stats;
pub mod tiling;
