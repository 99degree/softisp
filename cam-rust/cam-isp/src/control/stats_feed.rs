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
use log::info;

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

/// The source of the controller's per-frame 3A/metadata update.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum StatsSource {
    /// The engine decoded statistics from the picture it produced.
    #[default]
    Engine,
    /// The camera SDK / HAL metadata (AE/AWB/lens) — a fallback used when the
    /// engine cannot produce stats (stats-free tract chain, stats disabled).
    ///
    /// A fallback run is a BLEND, not pure HAL 3A: any engine that still feeds
    /// its own stats writes the shared controller too, so AWB converges as two
    /// EMAs toward different targets and the vendor CCM is pulled back toward
    /// the CCT-derived model on the next stats frame. The HAL capture result
    /// also lags the frame by 1-2 frames (stale by design), exposure/ISO are
    /// deliberately not fed (no unit-consistent mapping), and the convergence
    /// states (`awb_state`/`ae_state`) have no controller input.
    CameraSdkFallback,
}

/// Pick the controller's stats source: engine stats when the engine can
/// produce them, the camera-SDK / HAL metadata otherwise.
///
/// `engine_can_produce_stats` is `false` when the engine's graph has no stats
/// branch or the feed was disabled (`set_stats_enabled(false)` /
/// `stats_enabled() == false`). In that case the controller must not wait on
/// engine stats and instead takes the camera-SDK metadata feed through
/// [`IspController::update_from_hardware`].
pub fn select_stats_source(engine_can_produce_stats: bool) -> StatsSource {
    if engine_can_produce_stats {
        StatsSource::Engine
    } else {
        StatsSource::CameraSdkFallback
    }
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

    /// The current stats source: `Engine` or `CameraSdkFallback`.
    pub fn stats_source(&self) -> StatsSource {
        self.stats_source
    }

    /// Select the controller's stats source. Logs once when the source
    /// changes, so a device run can be told at a glance whether 3A is driven
    /// by the engine's own stats or by the camera-SDK metadata fallback.
    pub fn set_stats_source(&mut self, source: StatsSource) {
        if self.stats_source != source {
            self.stats_source = source;
            match source {
                StatsSource::Engine => info!("stats source: engine"),
                StatsSource::CameraSdkFallback => {
                    info!("stats source: camera-sdk fallback")
                }
            }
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

    #[test]
    fn select_stats_source_prefers_the_engine() {
        assert_eq!(
            select_stats_source(true),
            StatsSource::Engine,
            "engine stats available -> engine source"
        );
        assert_eq!(
            select_stats_source(false),
            StatsSource::CameraSdkFallback,
            "engine stats unavailable -> camera-sdk fallback"
        );
    }

    #[test]
    fn set_stats_source_switches_and_logs_once() {
        let mut controller = IspController::new();
        assert_eq!(controller.stats_source(), StatsSource::Engine);
        controller.set_stats_source(StatsSource::CameraSdkFallback);
        assert_eq!(
            controller.stats_source(),
            StatsSource::CameraSdkFallback,
            "fallback source sticks"
        );
        // Re-selecting the same source is a no-op: logged once, not per frame.
        let before = controller.stats_source();
        controller.set_stats_source(StatsSource::CameraSdkFallback);
        assert_eq!(controller.stats_source(), before);
    }
}
