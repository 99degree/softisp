//! Statistics math shared by the ISP engine crates.
//!
//! Re-exports from `cam_types::stats` (Phase 3 of the cam-burn / cam-isp
//! decoupling moved the implementations down to cam-types). Existing
//! `cam_engine_common::stats::*` paths keep working.

pub use cam_types::stats::{expand_histogram_to_256, normalize_histogram_counts};
