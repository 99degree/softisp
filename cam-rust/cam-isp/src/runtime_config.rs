//! Re-exports the `Flag` type and `system_property` helper from
//! `cam_types::runtime_config`.
//!
//! cam-isp keeps this shim so internal `crate::runtime_config::Flag` paths
//! (direct_vulkan, mnnengine, upload_cache) keep working after `Flag` moved
//! down to `cam-types`. Engine backends should prefer `cam_types::runtime_config::Flag`
//! or `cam_isp::contracts::Flag` to make the boundary real.
//!
//! See `docs/architecture/BURN_CAM_ISP_DECOUPLING.md`, Phase 2.

pub use cam_types::runtime_config::{system_property, Flag};
