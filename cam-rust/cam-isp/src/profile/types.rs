//! Profile-level value types: orientation constants, demosaic quality
//! and feature level. Split out of `profile/mod.rs`; re-exported there.

use super::*;

/// Orientation transform constants (32-bit integer for fast comparison).
pub const ROTATE_NONE: i32 = 0; // No transform
pub const ROTATE_ROT90: i32 = 1; // 90° clockwise
pub const ROTATE_ROT180: i32 = 2; // 180°
pub const ROTATE_ROT270: i32 = 3; // 90° counter-clockwise
pub const ROTATE_HFLIP: i32 = 4; // Horizontal mirror
pub const ROTATE_VFLIP: i32 = 5; // Vertical mirror

/// Demosaic quality selector.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DemosaicQuality {
    /// Fast bilinear demosaic.
    #[default]
    Standard,
    /// Higher-quality gradient-based (Malvar 2004).
    HqLinear,
    /// Edge-aware demosaic with false color suppression.
    Edge,
}

/// Feature complexity level — gates controller features.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum PipelineLevel {
    Lite = 0,
    Medium = 1,
    Heavy = 2,
    Pro = 3,
}
