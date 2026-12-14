//! Temporal smoothing modes for the ISP controller.

/// Smoothing mode for temporal filtering.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SmoothingMode {
    /// Fast initial convergence (first N frames)
    Fast,
    /// Steady-state slow smoothing
    Slow,
}
