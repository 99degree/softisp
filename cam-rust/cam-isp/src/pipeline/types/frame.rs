//! Frame types shared by every engine: pixel data plus 3A metadata and
//! timing.
//!
//! The definitions moved down to `cam_types::frame` in Phase 3 of the
//! cam-burn / cam-isp decoupling. This module re-exports them so
//! `cam_isp::pipeline::IspFrame` etc. continue to work.
//!
//! See `docs/architecture/BURN_CAM_ISP_DECOUPLING.md`, Phase 3.

pub use cam_types::frame::*;
