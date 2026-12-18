//! Engine-agnostic 3A statistics feed.
//!
//! Every engine's stats branch produces the same signals (channel means,
//! tone stats, a coarse histogram and per-zone means); the controller update
//! that follows was copy-pasted per engine. This module is the shared mapping
//! of decoded statistics onto [`IspController`], so an engine only has to
//! decode its graph outputs into a [`StatsFeed`]. `cam-burn` still carries
//! its own richer copy (it also fills the rolling stats slot) until that is
//! migrated.

use crate::controller::IspController;

/// One frame of decoded 3A statistics.
///
/// Every field is optional: an engine (or a profile) may not emit all of the
/// stats tensors, and a missing one simply leaves that part of the controller
/// untouched.
#[derive(Debug, Default, Clone, Copy)]
pub struct StatsFeed<'a> {
    /// Zone grid dimensions `(rows, cols)` of [`Self::zone_stats`].
    pub zone_dims: Option<(usize, usize)>,
    /// Per-channel means `[R, G, B]`, already folded from the CFA planes.
    pub channel_means: Option<[f32; 3]>,
    /// Tone statistics: mean, min and max luminance.
    pub tone_stats: Option<[f32; 3]>,
    /// Coarse histogram, as fractions summing to 1.0.
    pub histogram: Option<&'a [f32]>,
    /// Interleaved per-zone RGB triples, row-major (`zones * 3` values).
    pub zone_stats: Option<&'a [f32]>,
}

impl IspController {
    /// Apply one decoded stats frame to the 3A state.
    pub fn feed_stats(&mut self, feed: &StatsFeed<'_>) {
        if let Some((rows, cols)) = feed.zone_dims {
            if rows > 0 && cols > 0 && !self.zone_stats_enabled {
                self.init_zone_stats(rows, cols);
            }
        }
        if let Some(means) = feed.channel_means {
            self.update_channel_stats(&means);
        }
        if let Some(tone) = feed.tone_stats {
            self.update_tone_stats(&tone);
        }
        if let Some(histogram) = feed.histogram {
            self.update_histogram(histogram);
        }
        if let Some(zone_stats) = feed.zone_stats {
            self.update_zone_stats(zone_stats);
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn feed_updates_the_channel_means() {
        let mut controller = IspController::new();
        controller.feed_stats(&StatsFeed {
            channel_means: Some([0.4, 0.2, 0.1]),
            ..StatsFeed::default()
        });
        assert!(
            controller.get_awb_gains()[0] < 1.0,
            "bright red is pulled down"
        );
        assert!(controller.get_awb_gains()[2] > 1.0, "dim blue is lifted");
    }

    #[test]
    fn empty_feed_leaves_the_controller_alone() {
        let mut controller = IspController::new();
        let gains = controller.get_awb_gains();
        controller.feed_stats(&StatsFeed::default());
        assert_eq!(controller.get_awb_gains(), gains);
    }

    #[test]
    fn zone_dims_initialize_the_grid_once() {
        let mut controller = IspController::new();
        let zones = [0.5f32; 6 * 8 * 3];
        controller.feed_stats(&StatsFeed {
            zone_dims: Some((6, 8)),
            zone_stats: Some(&zones),
            ..StatsFeed::default()
        });
        assert!(controller.zone_stats_enabled);
    }
}
