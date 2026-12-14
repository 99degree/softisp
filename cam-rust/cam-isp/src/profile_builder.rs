//! Compatibility path for the profile chain builder.
//!
//! The code moved to [`crate::profile::chain`]; this module keeps the old
//! `cam_isp::profile_builder` path working for downstream users.

pub use crate::profile::chain::*;
