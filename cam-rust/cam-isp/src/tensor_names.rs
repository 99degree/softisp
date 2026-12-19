//! Re-exports the tensor-name constants from `cam_types::tensor_names`.
//!
//! This module exists so that existing `crate::tensor_names::*` paths in
//! cam-isp keep working after the constants moved down to `cam-types`.
//! See `docs/architecture/BURN_CAM_ISP_DECOUPLING.md`, Phase 2.

pub use cam_types::tensor_names::*;
