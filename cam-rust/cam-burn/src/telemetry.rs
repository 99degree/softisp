//! Per-frame GPU↔CPU sync telemetry for the Burn wgpu path (phase 1).
//!
//! Mirrors the tract-wgpu queue timing (`vendor/tract-wgpu/src/context.rs`:
//! accumulator + per-frame `timing_log_frame` + one `AtomicBool` gate), but
//! with **atomics instead of thread-locals**: the deferred-stats and
//! rectifier readbacks run on worker threads, so a thread-local accumulator
//! would split one frame's numbers across threads. Design:
//! `docs/performance/20261220-burn-telemetry-design.md` (§2.3 field mapping,
//! §5.1 accumulator, §6 risks).
//!
//! Gating: `SOFTISP_VK_TIMING` (env → Android prop `debug.softisp.vk_timing`
//! → `/sdcard/download/softisp-vk-timing` marker) is read once at
//! `BurnEngine::build` and latched into the `ENABLED` gate; every hook is one
//! relaxed load, so execution is byte-identical when off. The same switch
//! profiles tract and burn in one device session.
//!
//! The accumulation logic lives in [`VkTiming`]'s methods; the free `note_*`
//! hooks are gated one-line wrappers over the process-wide `TIMING`
//! instance, so the hermetic test can drive a local instance without flipping
//! the process-global gate (which the engine tests' frame emit observes).
//!
//! Phase-1 field semantics (per-source, NOT folded — fixes tract's
//! readback-wait under-count):
//! - `fwd_ns`: forward wall + `cube.client.flush()` wall — the phase-1
//!   submit proxy (cam-burn has no single submit call to time).
//! - `wait_ns`: sum of the same-frame blocking waits (display + rect +
//!   drain + unattributed), i.e. this frame's GPU-sync cost.
//! - `stats_ns`: deliberately excluded from `wait_ns` — the deferred stats
//!   readback belongs to the previous frame's tensors, so keeping it its own
//!   column makes the frame skew visible (design §6 risk 5).
//! - `dispatches`: an UPPER BOUND — the lowered-graph op count captured at
//!   session build (the runtime graph replays the same op list every frame);
//!   exact counting needs the vendored cubecl-wgpu counter (Option A).

use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::time::Instant;

/// Per-frame accumulators. Relaxed atomics: the ordering between the hooks
/// and the per-frame read carries no data dependencies, only sums.
struct VkTiming {
    /// Forward wall + `cube.client.flush()` wall (phase-1 submit proxy).
    fwd_ns: AtomicU64,
    /// Sum of the same-frame blocking waits (display + rect + drain + other).
    wait_ns: AtomicU64,
    /// End-of-frame `device.poll(wait_indefinitely)` wall.
    drain_ns: AtomicU64,
    /// Display readback wall (the `into_data` in decode).
    display_ns: AtomicU64,
    /// Deferred stats readback wall (reader thread; previous frame's tensors).
    stats_ns: AtomicU64,
    /// Rectifier readback wall (rectifier worker thread).
    rect_ns: AtomicU64,
    /// Dispatch upper bound: the lowered-graph op count (per-graph constant).
    dispatches: AtomicU64,
    /// Host→device upload bytes.
    upload_bytes: AtomicU64,
    /// Host→device uploads.
    upload_count: AtomicU64,
    /// Device→host readback bytes.
    readback_bytes: AtomicU64,
    /// Device→host readbacks.
    readback_count: AtomicU64,
    /// CPU↔GPU sync points (each blocking wait / readback round trip).
    sync_points: AtomicU64,
    /// The frame input came from the GPU-input handoff (no host upload).
    gpu_input: AtomicBool,
    /// The display tensor went to the GPU-display handoff (no readback).
    gpu_display: AtomicBool,
}

impl VkTiming {
    const fn new() -> Self {
        Self {
            fwd_ns: AtomicU64::new(0),
            wait_ns: AtomicU64::new(0),
            drain_ns: AtomicU64::new(0),
            display_ns: AtomicU64::new(0),
            stats_ns: AtomicU64::new(0),
            rect_ns: AtomicU64::new(0),
            dispatches: AtomicU64::new(0),
            upload_bytes: AtomicU64::new(0),
            upload_count: AtomicU64::new(0),
            readback_bytes: AtomicU64::new(0),
            readback_count: AtomicU64::new(0),
            sync_points: AtomicU64::new(0),
            gpu_input: AtomicBool::new(false),
            gpu_display: AtomicBool::new(false),
        }
    }

    fn upload(&self, bytes: u64) {
        self.upload_bytes.fetch_add(bytes, Ordering::Relaxed);
        self.upload_count.fetch_add(1, Ordering::Relaxed);
    }

    fn readback(&self, bytes: u64) {
        self.readback_bytes.fetch_add(bytes, Ordering::Relaxed);
        self.readback_count.fetch_add(1, Ordering::Relaxed);
    }

    /// An unattributed blocking wait: feeds `wait_ns` and `sync_points`.
    fn wait(&self, ns: u64) {
        self.wait_ns.fetch_add(ns, Ordering::Relaxed);
        self.sync_points.fetch_add(1, Ordering::Relaxed);
    }

    /// A sync point with no wall attribution.
    fn sync(&self) {
        self.sync_points.fetch_add(1, Ordering::Relaxed);
    }

    /// The dispatch UPPER BOUND, stored (not accumulated): the runtime graph
    /// replays the same op list every frame, so the session build sets it once.
    fn dispatch(&self, ops: u64) {
        self.dispatches.store(ops, Ordering::Relaxed);
    }

    fn forward(&self, ns: u64) {
        self.fwd_ns.fetch_add(ns, Ordering::Relaxed);
    }

    /// A `cube.client.flush()` wall: with the forward wall it is the phase-1
    /// proxy for tract's `submit_ms` (design §2.3).
    fn flush(&self, ns: u64) {
        self.fwd_ns.fetch_add(ns, Ordering::Relaxed);
    }

    /// One display readback: feeds `display_ns`, `wait_ns` and `sync_points`,
    /// and counts the readback.
    fn display(&self, ns: u64, bytes: u64) {
        self.display_ns.fetch_add(ns, Ordering::Relaxed);
        self.wait_ns.fetch_add(ns, Ordering::Relaxed);
        self.sync_points.fetch_add(1, Ordering::Relaxed);
        self.readback_bytes.fetch_add(bytes, Ordering::Relaxed);
        self.readback_count.fetch_add(1, Ordering::Relaxed);
    }

    /// The deferred stats readback: feeds `stats_ns`, `sync_points` and the
    /// readback counts — deliberately NOT `wait_ns`: the readback carries the
    /// previous frame's tensors, so folding it in would hide the frame skew
    /// (design §6 risk 5).
    fn stats(&self, ns: u64, bytes: u64) {
        self.stats_ns.fetch_add(ns, Ordering::Relaxed);
        self.sync_points.fetch_add(1, Ordering::Relaxed);
        self.readback_bytes.fetch_add(bytes, Ordering::Relaxed);
        self.readback_count.fetch_add(1, Ordering::Relaxed);
    }

    /// One rectifier readback: feeds `rect_ns`, `wait_ns` and `sync_points`,
    /// and counts the readback.
    fn rect(&self, ns: u64, bytes: u64) {
        self.rect_ns.fetch_add(ns, Ordering::Relaxed);
        self.wait_ns.fetch_add(ns, Ordering::Relaxed);
        self.sync_points.fetch_add(1, Ordering::Relaxed);
        self.readback_bytes.fetch_add(bytes, Ordering::Relaxed);
        self.readback_count.fetch_add(1, Ordering::Relaxed);
    }

    /// The end-of-frame drain poll: feeds `drain_ns`, `wait_ns` and
    /// `sync_points`. `drain_ms` reads as "cost if fully drained", not
    /// production latency (observer effect — design §6 risk 1).
    fn drain(&self, ns: u64) {
        self.drain_ns.fetch_add(ns, Ordering::Relaxed);
        self.wait_ns.fetch_add(ns, Ordering::Relaxed);
        self.sync_points.fetch_add(1, Ordering::Relaxed);
    }

    fn gpu_input(&self) {
        self.gpu_input.store(true, Ordering::Relaxed);
    }

    fn gpu_display(&self) {
        self.gpu_display.store(true, Ordering::Relaxed);
    }

    /// Read one frame's accumulators and reset them (the frame boundary).
    fn snapshot(&self) -> FrameSnapshot {
        FrameSnapshot {
            fwd_ns: self.fwd_ns.swap(0, Ordering::Relaxed),
            wait_ns: self.wait_ns.swap(0, Ordering::Relaxed),
            drain_ns: self.drain_ns.swap(0, Ordering::Relaxed),
            display_ns: self.display_ns.swap(0, Ordering::Relaxed),
            stats_ns: self.stats_ns.swap(0, Ordering::Relaxed),
            rect_ns: self.rect_ns.swap(0, Ordering::Relaxed),
            // The dispatch bound is a per-graph constant, not a per-frame
            // count: read it, do not reset it.
            dispatches: self.dispatches.load(Ordering::Relaxed),
            upload_bytes: self.upload_bytes.swap(0, Ordering::Relaxed),
            upload_count: self.upload_count.swap(0, Ordering::Relaxed),
            readback_bytes: self.readback_bytes.swap(0, Ordering::Relaxed),
            readback_count: self.readback_count.swap(0, Ordering::Relaxed),
            sync_points: self.sync_points.swap(0, Ordering::Relaxed),
            gpu_input: self.gpu_input.swap(false, Ordering::Relaxed),
            gpu_display: self.gpu_display.swap(false, Ordering::Relaxed),
        }
    }
}

static TIMING: VkTiming = VkTiming::new();

/// The telemetry gate. Off by default; one relaxed load per hook.
static ENABLED: AtomicBool = AtomicBool::new(false);

/// Latch the `SOFTISP_VK_TIMING` gate. Called once from `BurnEngine::build`;
/// only-on in production (a later build never turns a running session off),
/// like tract's `set_queue_timing`.
pub fn set_enabled(on: bool) {
    ENABLED.store(on, Ordering::Relaxed);
}

/// Whether the telemetry gate is latched on.
pub fn enabled() -> bool {
    ENABLED.load(Ordering::Relaxed)
}

/// A gated timing bracket: `Some(Instant)` only while the gate is on, so the
/// clock is not even read when off (tract's `submit_frame`/`flush` pattern).
/// Pair with the `note_*` hooks: `if let Some(start) = bracket() { note(start.elapsed()) }`.
pub fn bracket() -> Option<Instant> {
    enabled().then(Instant::now)
}

/// Count a host→device upload of `bytes`.
pub fn note_upload(bytes: u64) {
    if enabled() {
        TIMING.upload(bytes);
    }
}

/// Count a device→host readback of `bytes`.
pub fn note_readback(bytes: u64) {
    if enabled() {
        TIMING.readback(bytes);
    }
}

/// Count an unattributed blocking wait of `ns` (a GPU sync point with no
/// per-source column): feeds `wait_ms` and `sync_points`.
pub fn note_wait(ns: u64) {
    if enabled() {
        TIMING.wait(ns);
    }
}

/// Count a sync point with no wall attribution (phase-2 anw-side polls are
/// the expected caller; no phase-1 site needs it yet).
pub fn note_sync() {
    if enabled() {
        TIMING.sync();
    }
}

/// Record the per-frame dispatch UPPER BOUND: the lowered-graph op count,
/// captured once per session build (an upper bound — it includes non-dispatch
/// metadata ops; design §6 risk 2). Stored, not accumulated; [`take_frame`]
/// reads it without resetting.
pub fn note_dispatch(ops: u64) {
    if enabled() {
        TIMING.dispatch(ops);
    }
}

/// Clear the dispatch bound when a runtime-graph session build fails and the
/// pipeline falls back to a generated model (`pipeline/exec.rs`): the failed
/// session may have stored its op count before the initializer upload failed
/// ([`note_dispatch`] fires up front in `RuntimeSession::from_lowered`), and
/// the bound must not be reported for a graph that never runs. The generated
/// model's op count is not tracked, so the bound reads as 0 ("unknown") until
/// the next successful session build stores one.
pub fn reset_dispatches() {
    if enabled() {
        TIMING.dispatches.store(0, Ordering::Relaxed);
    }
}

/// Add the forward wall to `fwd_ms` (bridged from the pipeline's
/// `last_forward_ns` phase timing).
pub fn note_forward(ns: u64) {
    if enabled() {
        TIMING.forward(ns);
    }
}

/// Add a `cube.client.flush()` wall to `fwd_ms`: with the forward wall it is
/// the phase-1 proxy for tract's `submit_ms` (design §2.3).
pub fn note_flush(ns: u64) {
    if enabled() {
        TIMING.flush(ns);
    }
}

/// Attribute one display readback: `ns` wall + `bytes` payload. Feeds
/// `display_ms`, `wait_ms` and `sync_points`, and counts the readback.
pub fn note_display(ns: u64, bytes: u64) {
    if enabled() {
        TIMING.display(ns, bytes);
    }
}

/// Attribute the deferred stats readback: `ns` wall + `bytes` payload, run on
/// the reader thread. Feeds `stats_ms` and `sync_points` — deliberately NOT
/// `wait_ms` (frame skew visible, design §6 risk 5).
pub fn note_stats(ns: u64, bytes: u64) {
    if enabled() {
        TIMING.stats(ns, bytes);
    }
}

/// Attribute one rectifier readback: `ns` wall + `bytes` payload, run on the
/// rectifier worker thread (inline on the first frame). Feeds `rect_ms`,
/// `wait_ms` and `sync_points`, and counts the readback.
pub fn note_rect(ns: u64, bytes: u64) {
    if enabled() {
        TIMING.rect(ns, bytes);
    }
}

/// Attribute the end-of-frame drain poll: `ns` wall. Feeds `drain_ms`,
/// `wait_ms` and `sync_points`. `drain_ms` reads as "cost if fully drained",
/// not production latency (observer effect — design §6 risk 1).
pub fn note_drain(ns: u64) {
    if enabled() {
        TIMING.drain(ns);
    }
}

/// Flag the frame input as the GPU-input handoff (no host upload that frame).
pub fn note_gpu_input() {
    if enabled() {
        TIMING.gpu_input();
    }
}

/// Flag the display as the GPU-display handoff (zero readback bytes).
pub fn note_gpu_display() {
    if enabled() {
        TIMING.gpu_display();
    }
}

/// One frame's telemetry snapshot, read-and-reset like tract's
/// `timing_log_frame` (except `dispatches`, a per-graph constant that is read
/// without resetting).
#[derive(Debug, Clone, Copy)]
pub struct FrameSnapshot {
    pub fwd_ns: u64,
    pub wait_ns: u64,
    pub drain_ns: u64,
    pub display_ns: u64,
    pub stats_ns: u64,
    pub rect_ns: u64,
    pub dispatches: u64,
    pub upload_bytes: u64,
    pub upload_count: u64,
    pub readback_bytes: u64,
    pub readback_count: u64,
    pub sync_points: u64,
    pub gpu_input: bool,
    pub gpu_display: bool,
}

/// Read one frame's accumulators and reset them (the frame boundary).
pub fn take_frame() -> FrameSnapshot {
    TIMING.snapshot()
}

/// Test-only serialization seam for the process-global `ENABLED` gate: the
/// tests that flip it — `vk_timing_follows_env_var` in `engine.rs` and the
/// wrapper-guard pin in the tests module below — run in parallel threads
/// (cargo's default), so they take this lock to keep their gate mutations
/// from interleaving. Poison-safe like the engine's `WGPU_INIT` lock: a
/// panicked holder must not wedge the other test.
#[cfg(test)]
pub(crate) fn test_lock() -> std::sync::MutexGuard<'static, ()> {
    static TEST_LOCK: std::sync::Mutex<()> = std::sync::Mutex::new(());
    TEST_LOCK.lock().unwrap_or_else(|error| error.into_inner())
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The accumulation logic the `note_*` hooks wrap: every hook's fields,
    /// the `wait_ns` aggregation (stats excluded — frame skew), the readback
    /// counts folded into display/stats/rect, and `snapshot`'s read-and-reset
    /// (the dispatch bound survives the reset). Driven on a LOCAL instance so
    /// the process-global gate/accumulator stays untouched — flipping them
    /// here would race the engine tests' frame emit, which reads the same
    /// globals when the gate is on.
    #[test]
    fn hooks_accumulate_and_take_frame_resets() {
        let timing = VkTiming::new();
        timing.upload(100);
        timing.upload(50);
        timing.readback(80);
        timing.display(1_000, 400);
        timing.stats(2_000, 200);
        timing.rect(500, 80);
        timing.drain(300);
        timing.wait(100);
        timing.sync();
        timing.forward(7_000);
        timing.flush(10);
        timing.dispatch(42);
        timing.gpu_input();
        timing.gpu_display();
        let snapshot = timing.snapshot();
        // fwd = forward wall + flush wall (the phase-1 submit proxy).
        assert_eq!(snapshot.fwd_ns, 7_010);
        // wait = display + rect + drain + unattributed (NOT stats: frame skew).
        assert_eq!(snapshot.wait_ns, 1_000 + 500 + 300 + 100);
        assert_eq!(snapshot.drain_ns, 300);
        assert_eq!(snapshot.display_ns, 1_000);
        assert_eq!(snapshot.stats_ns, 2_000);
        assert_eq!(snapshot.rect_ns, 500);
        assert_eq!(snapshot.dispatches, 42);
        assert_eq!(snapshot.upload_bytes, 150);
        assert_eq!(snapshot.upload_count, 2);
        // readback = note_readback + the bytes folded into display/stats/rect.
        assert_eq!(snapshot.readback_bytes, 80 + 400 + 200 + 80);
        assert_eq!(snapshot.readback_count, 4);
        // sync = display + stats + rect + drain + wait + note_sync.
        assert_eq!(snapshot.sync_points, 6);
        assert!(snapshot.gpu_input);
        assert!(snapshot.gpu_display);

        // snapshot resets every accumulating field; the dispatch bound is read
        // without resetting.
        let empty = timing.snapshot();
        assert_eq!(empty.fwd_ns, 0);
        assert_eq!(empty.wait_ns, 0);
        assert_eq!(empty.drain_ns, 0);
        assert_eq!(empty.display_ns, 0);
        assert_eq!(empty.stats_ns, 0);
        assert_eq!(empty.rect_ns, 0);
        assert_eq!(empty.dispatches, 42);
        assert_eq!(empty.upload_bytes, 0);
        assert_eq!(empty.upload_count, 0);
        assert_eq!(empty.readback_bytes, 0);
        assert_eq!(empty.readback_count, 0);
        assert_eq!(empty.sync_points, 0);
        assert!(!empty.gpu_input);
        assert!(!empty.gpu_display);
    }

    /// Pin the `enabled()` guards inside the free `note_*` wrappers: with the
    /// gate latched OFF, every wrapper must be a no-op on the process-wide
    /// accumulator. The test above drives a LOCAL `VkTiming` and never calls
    /// the wrappers, so a dropped guard would go unnoticed there. The shared
    /// `test_lock` serializes this test's gate flip against the engine's
    /// env-var test, which drives the same global `ENABLED`.
    ///
    /// Residual race window (documented; the marker/prop exposure predates
    /// this test): a device run with the `/sdcard/download/softisp-vk-timing`
    /// marker latches the gate for every engine build, and a concurrent
    /// engine test can read the env-var test's `SOFTISP_VK_TIMING=1` inside
    /// its brief ON window — an engine frame landing between the priming
    /// drain and the assertion would fail it. Hermetic runs (no marker, no
    /// prop) have no gate-ON writer outside the locked env-var test, whose
    /// critical section this test serializes against.
    #[test]
    fn free_note_wrappers_are_gated() {
        let _lock = test_lock();
        let prior = enabled();
        set_enabled(false);
        // Prime the process-wide accumulator: discard anything a gate-ON run
        // left behind before the guards are exercised (read-and-reset). The
        // dispatch bound survives the reset (it is a per-graph constant that
        // `take_frame` reads without clearing), so capture it to compare
        // against below instead of assuming zero.
        let primed = take_frame();
        note_upload(999);
        note_readback(999);
        note_wait(999);
        note_sync();
        note_dispatch(999);
        note_forward(999);
        note_flush(999);
        note_display(999, 999);
        note_stats(999, 999);
        note_rect(999, 999);
        note_drain(999);
        note_gpu_input();
        note_gpu_display();
        let snapshot = take_frame();
        // Every accumulating field zero: the priming take_frame above reset
        // them, and no wrapper wrote while the gate was off.
        assert_eq!(snapshot.fwd_ns, 0);
        assert_eq!(snapshot.wait_ns, 0);
        assert_eq!(snapshot.drain_ns, 0);
        assert_eq!(snapshot.display_ns, 0);
        assert_eq!(snapshot.stats_ns, 0);
        assert_eq!(snapshot.rect_ns, 0);
        // `note_dispatch` stores (not accumulates) and `take_frame` reads the
        // bound WITHOUT resetting it, so it is the one field that can carry a
        // value in from an earlier gate-ON run: compare against the primed
        // value instead of assuming zero. A dropped guard would overwrite it
        // with the distinctive 999 (never a real lowered-graph op count).
        assert_eq!(snapshot.dispatches, primed.dispatches);
        assert_eq!(snapshot.upload_bytes, 0);
        assert_eq!(snapshot.upload_count, 0);
        assert_eq!(snapshot.readback_bytes, 0);
        assert_eq!(snapshot.readback_count, 0);
        assert_eq!(snapshot.sync_points, 0);
        assert!(!snapshot.gpu_input);
        assert!(!snapshot.gpu_display);
        set_enabled(prior);
    }
}
