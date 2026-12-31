//! Per-frame GPU↔CPU sync telemetry for the Burn wgpu path (phase 1).
//!
//! Mirrors the tract-wgpu queue timing (`vendor/tract-wgpu/src/context.rs`:
//! accumulator + per-frame `timing_log_frame` + one `AtomicBool` gate), but
//! with **atomics instead of thread-local accumulators**: the deferred-stats
//! and rectifier readbacks run on worker threads, so a thread-local
//! accumulator would split one frame's numbers across threads. Design:
//! `docs/performance/20261220-burn-telemetry-design.md` (§2.3 field mapping,
//! §5.1 accumulator, §6 risks).
//!
//! Gating: `SOFTISP_VK_TIMING` (env → Android prop `debug.softisp.vk_timing`
//! → `/sdcard/download/softisp-vk-timing` marker) is read once at
//! `BurnEngine::build` and latched into the `ENABLED` gate; every hook is one
//! relaxed load, so execution is byte-identical when off. The same switch
//! profiles tract and burn in one device session. The gate stays
//! process-global on purpose: one marker profiles both ping-pong engines.
//!
//! Per-engine accumulation: the two ping-pong `BurnEngine`s (anw worker 0/1)
//! each own one slot of the process-wide [`SLOTS`] bank, keyed by a
//! construction-order tag ([`next_engine_tag`]; cam-burn does not know anw's
//! worker index — separating the engines is all the tag has to do). A thread
//! enters an engine's slot through [`scoped`]: the engine entry points
//! (`process_frame`/`build`/`warm_up`/`begin_gpu_input`) scope themselves,
//! and the engine-spawned threads (the rectifier worker, the per-frame
//! stats reader) capture the tag in their closure. The `note_*` hooks route
//! through the thread-local tag to that engine's slot, and the emit line
//! carries the tag (`engine=0`/`engine=1`). Two drop rules keep the lines
//! attributable: a hook on an unscoped thread drops as unattributed (never
//! folded into another engine's line), and a warm-up-suppressed tag drops
//! too ([`suppress`]), so the warm-up frame cannot pollute frame 0's
//! measurement.
//!
//! The accumulation logic lives in [`VkTiming`]'s methods; the free `note_*`
//! hooks are gated one-line wrappers over the thread's slot, so the hermetic
//! test can drive a local instance without flipping the process-global gate
//! (which the engine tests' frame emit observes).
//!
//! Phase-1 field semantics (per-source, NOT folded — fixes tract's
//! readback-wait under-count):
//! - `fwd_ns`: forward wall + `cube.client.flush()` wall — the phase-1
//!   submit proxy (cam-burn has no single submit call to time).
//! - `wait_ns`: sum of the same-frame blocking waits (display + rect +
//!   drain + unattributed), i.e. this frame's GPU-sync cost.
//! - `pack_ns`: the display pack op-chain wall (building the packed word
//!   tensor), kept apart from `display_ns`, the readback that drains it. A
//!   large `display_ns` with a small `pack_ns` is a wait, not pixel math.
//! - `decode_image_ns` / `decode_stage_ns` / `decode_host_ns`: the three
//!   mutually exclusive `decode()` branches (AHB image write, staged
//!   GPU-display, host readback+copy) — they sum to (nearly) the phase wall
//!   the bench reports as `decode`, so one line attributes it. The host
//!   branch's readback half is `display_ns` (unchanged); its copy half is
//!   `decode_host_ns - display_ns` at the emit site. The stage branch nests
//!   two sub-columns — `decode_stage_reshape_ns` (the reshape pair) and
//!   `decode_stage_buffer_ns` (`wgpu_tensor_buffer` + slot store, which
//!   overlaps `fwd_ms` by the flush) — splitting `decode_stage_ns` rather
//!   than adding to the frame total.
//! - `stats_ns`: deliberately excluded from `wait_ns` — the deferred stats
//!   readback belongs to the previous frame's tensors, so keeping it its own
//!   column makes the frame skew visible (design §6 risk 5).
//! - `gpu_ns`: the device-timestamp span of the forward replay window
//!   (`cubecl` `profile_start`/`profile_end`), i.e. how much of `fwd_ns` was
//!   GPU execution rather than CPU submission/queue latency. Zero (omitted
//!   from the line) when the adapter has no `TIMESTAMP_QUERY`.
//! - `dispatches`: an UPPER BOUND — the lowered-graph op count captured at
//!   session build (the runtime graph replays the same op list every frame);
//!   exact counting needs the vendored cubecl-wgpu counter (Option A).

use std::cell::Cell;
use std::sync::atomic::{AtomicBool, AtomicU64, AtomicUsize, Ordering};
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
    /// Display pack op-chain wall (the tensor ops that build the readback
    /// source, before the readback).
    pack_ns: AtomicU64,
    /// `decode()`'s AHB image-write branch wall (`GpuOutput::write_display`):
    /// encoder + submit + the scoped poll inside it (which feeds `wait_ns`
    /// itself — this column does not double-count it).
    decode_image_ns: AtomicU64,
    /// `decode()`'s staged GPU-display branch wall (the reshape pair +
    /// `wgpu_tensor_buffer` flush in `stage_gpu_display`).
    decode_stage_ns: AtomicU64,
    /// `decode()`'s host fallback branch wall (`decode_packed_words` /
    /// `decode_rgb`): the readback half is `display_ns`, the row-copy half is
    /// `decode_host_ns - display_ns`.
    decode_host_ns: AtomicU64,
    /// `stage_gpu_display`'s reshape pair wall (the `[3*H,W]` +
    /// `[1,3,H,W]` view-or-materialize step), split out of `decode_stage_ns`.
    decode_stage_reshape_ns: AtomicU64,
    /// `stage_gpu_display`'s `wgpu_tensor_buffer` + slot-store wall. It
    /// contains the `cube.client.flush()` that ALSO folds into `fwd_ms`
    /// (`note_flush`), so this column and `fwd_ms` overlap by that flush.
    decode_stage_buffer_ns: AtomicU64,
    /// `write_display`'s reshape pair wall (the `[3*H,W]` + `[1,3,H,W]`
    /// view-or-materialize step), split out of `decode_image_ns`.
    decode_image_reshape_ns: AtomicU64,
    /// `write_display`'s `wgpu_tensor_buffer` wall (the `cube.client.flush()`
    /// that resolves the reshape + any pending ops), split out of
    /// `decode_image_ns`; it also folds into `fwd_ms` via `note_flush`.
    decode_image_flush_ns: AtomicU64,
    /// `write_display`'s `pack_submit` wall (encoder + `queue.submit`, no
    /// wait), split out of `decode_image_ns`.
    decode_image_submit_ns: AtomicU64,
    /// Deferred image-pack wait: the wall the *next* frame's decode (or the
    /// presenter's acquire, or teardown) spent waiting for a pack this engine
    /// submitted but did not wait inline. Its own column — deliberately NOT
    /// `wait_ns`, whose contract is same-frame waits (this one is attributed
    /// to the frame that performed it, not the frame that submitted it).
    pack_wait_ns: AtomicU64,
    /// Deferred stats readback wall (reader thread; previous frame's tensors).
    stats_ns: AtomicU64,
    /// Rectifier readback wall (rectifier worker thread).
    rect_ns: AtomicU64,
    /// Device-timestamp span of the forward replay (cubecl GPU profile).
    gpu_ns: AtomicU64,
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
            pack_ns: AtomicU64::new(0),
            decode_image_ns: AtomicU64::new(0),
            decode_stage_ns: AtomicU64::new(0),
            decode_host_ns: AtomicU64::new(0),
            decode_stage_reshape_ns: AtomicU64::new(0),
            decode_stage_buffer_ns: AtomicU64::new(0),
            decode_image_reshape_ns: AtomicU64::new(0),
            decode_image_flush_ns: AtomicU64::new(0),
            decode_image_submit_ns: AtomicU64::new(0),
            pack_wait_ns: AtomicU64::new(0),
            stats_ns: AtomicU64::new(0),
            rect_ns: AtomicU64::new(0),
            gpu_ns: AtomicU64::new(0),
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

    /// Clear the dispatch bound (the runtime-graph-build-failure fallback:
    /// the failed session may have stored its op count before the upload
    /// failed). See [`reset_dispatches`].
    fn reset_dispatch(&self) {
        self.dispatches.store(0, Ordering::Relaxed);
    }

    fn forward(&self, ns: u64) {
        self.fwd_ns.fetch_add(ns, Ordering::Relaxed);
    }

    /// The forward replay's device-timestamp span: GPU execution time, kept
    /// separate from the `fwd_ns` wall it is compared against.
    fn gpu(&self, ns: u64) {
        self.gpu_ns.fetch_add(ns, Ordering::Relaxed);
    }

    /// A `cube.client.flush()` wall: with the forward wall it is the phase-1
    /// proxy for tract's `submit_ms` (design §2.3).
    fn flush(&self, ns: u64) {
        self.fwd_ns.fetch_add(ns, Ordering::Relaxed);
    }

    /// The display pack op chain: feeds `pack_ns` only. The GPU launches it
    /// defers to land in the readback (`display_ns`), so the two columns
    /// separate encode from wait.
    fn pack(&self, ns: u64) {
        self.pack_ns.fetch_add(ns, Ordering::Relaxed);
    }

    /// One `decode()` branch wall: feeds `decode_image_ns`, `decode_stage_ns`
    /// or `decode_host_ns` only — never `wait_ns` (the blocking waits inside
    /// a branch, the image path's scoped poll and the host readback, already
    /// feed `wait_ns`/`display_ns` through their own hooks).
    fn decode_image(&self, ns: u64) {
        self.decode_image_ns.fetch_add(ns, Ordering::Relaxed);
    }

    fn decode_stage(&self, ns: u64) {
        self.decode_stage_ns.fetch_add(ns, Ordering::Relaxed);
    }

    fn decode_host(&self, ns: u64) {
        self.decode_host_ns.fetch_add(ns, Ordering::Relaxed);
    }

    /// The `stage_gpu_display` sub-phases: feeds `decode_stage_reshape_ns`
    /// (the reshape pair) or `decode_stage_buffer_ns` (the buffer resolve +
    /// slot store) only. Both nest inside `decode_stage_ns`, so they split it
    /// rather than add to the frame total.
    fn decode_stage_reshape(&self, ns: u64) {
        self.decode_stage_reshape_ns
            .fetch_add(ns, Ordering::Relaxed);
    }

    fn decode_stage_buffer(&self, ns: u64) {
        self.decode_stage_buffer_ns.fetch_add(ns, Ordering::Relaxed);
    }

    /// `write_display`'s sub-phases: feed `decode_image_reshape_ns`,
    /// `decode_image_flush_ns` or `decode_image_submit_ns` only. All three
    /// nest inside `decode_image_ns`, so they split it rather than add to the
    /// frame total.
    fn decode_image_reshape(&self, ns: u64) {
        self.decode_image_reshape_ns
            .fetch_add(ns, Ordering::Relaxed);
    }

    fn decode_image_flush(&self, ns: u64) {
        self.decode_image_flush_ns.fetch_add(ns, Ordering::Relaxed);
    }

    fn decode_image_submit(&self, ns: u64) {
        self.decode_image_submit_ns.fetch_add(ns, Ordering::Relaxed);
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

    /// A deferred image-pack wait: feeds ONLY `pack_wait_ns` — never
    /// `wait_ns`/`sync_points`, whose contract is same-frame waits.
    fn pack_wait(&self, ns: u64) {
        self.pack_wait_ns.fetch_add(ns, Ordering::Relaxed);
    }

    /// Read one frame's accumulators and reset them (the frame boundary).
    fn snapshot(&self) -> FrameSnapshot {
        FrameSnapshot {
            fwd_ns: self.fwd_ns.swap(0, Ordering::Relaxed),
            wait_ns: self.wait_ns.swap(0, Ordering::Relaxed),
            drain_ns: self.drain_ns.swap(0, Ordering::Relaxed),
            display_ns: self.display_ns.swap(0, Ordering::Relaxed),
            pack_ns: self.pack_ns.swap(0, Ordering::Relaxed),
            decode_image_ns: self.decode_image_ns.swap(0, Ordering::Relaxed),
            decode_stage_ns: self.decode_stage_ns.swap(0, Ordering::Relaxed),
            decode_host_ns: self.decode_host_ns.swap(0, Ordering::Relaxed),
            decode_stage_reshape_ns: self.decode_stage_reshape_ns.swap(0, Ordering::Relaxed),
            decode_stage_buffer_ns: self.decode_stage_buffer_ns.swap(0, Ordering::Relaxed),
            decode_image_reshape_ns: self.decode_image_reshape_ns.swap(0, Ordering::Relaxed),
            decode_image_flush_ns: self.decode_image_flush_ns.swap(0, Ordering::Relaxed),
            decode_image_submit_ns: self.decode_image_submit_ns.swap(0, Ordering::Relaxed),
            pack_wait_ns: self.pack_wait_ns.swap(0, Ordering::Relaxed),
            stats_ns: self.stats_ns.swap(0, Ordering::Relaxed),
            rect_ns: self.rect_ns.swap(0, Ordering::Relaxed),
            gpu_ns: self.gpu_ns.swap(0, Ordering::Relaxed),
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

/// How many engines keep their accumulators apart. Tags wrap modulo this, so
/// a process that builds more engines than this reuses slots: production runs
/// the two anw ping-pong engines (tags 0 and 1, construction order), while a
/// test process builds many short-lived engines with the gate off — the wrap
/// only matters there, and the gate-off hooks never write a slot.
const MAX_ENGINE_TAGS: usize = 8;

/// One accumulator per engine tag. The two ping-pong `BurnEngine`s write
/// disjoint slots, so each `burn_wgpu timing:` line carries one engine's
/// work (the emit line tags it `engine=<tag>`).
static SLOTS: [VkTiming; MAX_ENGINE_TAGS] = [const { VkTiming::new() }; MAX_ENGINE_TAGS];

/// Per-tag warm-up suppression: set while an engine runs its warm-up frame
/// ([`suppress`]), so the frame's contributions — including its deferred
/// stats readback, which lands on the engine's reader thread — drop instead
/// of polluting the first real frame's timing line.
static SUPPRESSED: [AtomicBool; MAX_ENGINE_TAGS] =
    [const { AtomicBool::new(false) }; MAX_ENGINE_TAGS];

/// Construction-order engine tag counter (cam-burn-internal: anw's worker
/// index is not visible here, and separating the engines is all the tag has
/// to do).
static NEXT_TAG: AtomicUsize = AtomicUsize::new(0);

thread_local! {
    /// The engine slot this thread's hooks currently attribute to, if the
    /// thread is inside an engine scope ([`scoped`]). `None` = unattributed:
    /// the hooks drop instead of folding into another engine's line.
    static ENGINE_TAG: Cell<Option<usize>> = const { Cell::new(None) };
}

/// Assign the next engine tag at construction, wrapped into the slot bank.
///
/// Called by `BurnEngine::new`: the two anw ping-pong engines built in order
/// get tags 0 and 1, so their timing lines are separable by construction
/// order alone.
pub(crate) fn next_engine_tag() -> usize {
    NEXT_TAG.fetch_add(1, Ordering::Relaxed) % MAX_ENGINE_TAGS
}

/// The engine tag this thread's hooks attribute to, if any. Read at
/// thread-spawn time to carry the tag into an engine-spawned thread (the
/// deferred-stats reader): the spawning thread is inside the engine's scope,
/// so the child inherits the same engine's slot.
pub(crate) fn current_tag() -> Option<usize> {
    ENGINE_TAG.with(|cell| cell.get())
}

/// Route this thread's telemetry hooks to engine `tag`'s slot for the
/// duration of the returned guard (set/restore, panic-safe). The engine
/// entry points (`process_frame`/`build`/`warm_up`/`begin_gpu_input`) and
/// the engine-spawned threads scope themselves; the hooks deep inside the
/// pipeline keep their plain signatures.
pub(crate) fn scoped(tag: usize) -> TagScope {
    let tag = tag % MAX_ENGINE_TAGS;
    let previous = ENGINE_TAG.with(|cell| cell.replace(Some(tag)));
    TagScope { previous }
}

/// Scope guard returned by [`scoped`]: restores the thread's previous tag on
/// drop.
pub(crate) struct TagScope {
    previous: Option<usize>,
}

impl Drop for TagScope {
    fn drop(&mut self) {
        ENGINE_TAG.with(|cell| cell.set(self.previous));
    }
}

/// Suppress engine `tag`'s accumulation for the duration of the returned
/// guard: every hook routed to the tag drops (the warm-up frame is not a
/// measurement — its contributions must not pollute frame 0's timing line).
///
/// Set by `BurnEngine::warm_up` around `BurnPipeline::warm_up`, which drains
/// the frame's deferred stats reader before returning, so the reader's
/// `note_stats` lands inside the suppression window. A readback still running
/// past the warm-up drain's 2 s deadline is the documented residual: its
/// `note_stats` then arrives after the guard drops and lands in frame 0.
pub(crate) fn suppress(tag: usize) -> Suppression {
    let tag = tag % MAX_ENGINE_TAGS;
    SUPPRESSED[tag].store(true, Ordering::Relaxed);
    Suppression { tag }
}

/// Suppression guard returned by [`suppress`]: clears the tag's flag on drop.
pub(crate) struct Suppression {
    tag: usize,
}

impl Drop for Suppression {
    fn drop(&mut self) {
        SUPPRESSED[self.tag].store(false, Ordering::Relaxed);
    }
}

/// The hook target for this thread: the scoped, unsuppressed engine's slot.
///
/// `None` when the thread carries no engine scope (unattributed work drops —
/// never folded into another engine's line) or when the tag is warm-up
/// suppressed. This is the one resolution point the `note_*` wrappers share,
/// so the tag routing and the suppression are pinned by one test.
fn slot() -> Option<&'static VkTiming> {
    ENGINE_TAG.with(|cell| match cell.get() {
        Some(tag) if !SUPPRESSED[tag].load(Ordering::Relaxed) => Some(&SLOTS[tag]),
        _ => None,
    })
}

/// The telemetry gate. Off by default; one relaxed load per hook. Process-
/// global on purpose: one `SOFTISP_VK_TIMING` marker profiles both ping-pong
/// engines in one device session.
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
        if let Some(slot) = slot() {
            slot.upload(bytes);
        }
    }
}

/// Count a device→host readback of `bytes`.
pub fn note_readback(bytes: u64) {
    if enabled() {
        if let Some(slot) = slot() {
            slot.readback(bytes);
        }
    }
}

/// Count an unattributed blocking wait of `ns` (a GPU sync point with no
/// per-source column): feeds `wait_ms` and `sync_points`.
pub fn note_wait(ns: u64) {
    if enabled() {
        if let Some(slot) = slot() {
            slot.wait(ns);
        }
    }
}

/// Record a deferred image-pack wait of `ns` against engine `tag`'s slot.
///
/// Unlike the other hooks this takes the tag explicitly: the wait may run on
/// the presenter thread, which carries no engine scope, so thread-local
/// routing would drop it. Warm-up suppression still applies. Feeds only the
/// `pack_wait_ms` column — never `wait_ms`/`sync_points`, whose contract is
/// same-frame waits (this wait belongs to the frame that performed it, not
/// the frame that submitted the pack).
///
/// During a stall episode the column includes the bounded-wait timeout wall
/// (up to `PACK_WAIT_TIMEOUT` per timed-out pack): values at/above the bound
/// are the expected stall signature, not GPU time (design
/// `docs/isp/20261231-ahb-native-design.md` §4 stage 1).
pub fn note_pack_wait(tag: usize, ns: u64) {
    let tag = tag % MAX_ENGINE_TAGS;
    if enabled() && !SUPPRESSED[tag].load(Ordering::Relaxed) {
        SLOTS[tag].pack_wait(ns);
    }
}

/// Count a sync point with no wall attribution (phase-2 anw-side polls are
/// the expected caller; no phase-1 site needs it yet).
pub fn note_sync() {
    if enabled() {
        if let Some(slot) = slot() {
            slot.sync();
        }
    }
}

/// Record the per-frame dispatch UPPER BOUND: the lowered-graph op count,
/// captured once per session build (an upper bound — it includes non-dispatch
/// metadata ops; design §6 risk 2). Stored, not accumulated; [`take_frame`]
/// reads it without resetting. Per-engine state: each engine's build stores
/// the bound in its own slot.
pub fn note_dispatch(ops: u64) {
    if enabled() {
        if let Some(slot) = slot() {
            slot.dispatch(ops);
        }
    }
}

/// Clear the dispatch bound when a runtime-graph session build fails and the
/// pipeline falls back to a generated model (`pipeline/exec.rs`): the failed
/// session may have stored its op count before the initializer upload failed
/// ([`note_dispatch`] fires up front in `RuntimeSession::from_lowered`), and
/// the bound must not be reported for a graph that never runs. The generated
/// model's op count is not tracked, so the bound reads as 0 ("unknown") until
/// the next successful session build stores one. Clears the calling thread's
/// engine slot (the build runs under the engine's scope).
pub fn reset_dispatches() {
    if enabled() {
        if let Some(slot) = slot() {
            slot.reset_dispatch();
        }
    }
}

/// Add the forward wall to `fwd_ms` (bridged from the pipeline's
/// `last_forward_ns` phase timing).
pub fn note_forward(ns: u64) {
    if enabled() {
        if let Some(slot) = slot() {
            slot.forward(ns);
        }
    }
}

/// Add a `cube.client.flush()` wall to `fwd_ms`: with the forward wall it is
/// the phase-1 proxy for tract's `submit_ms` (design §2.3).
pub fn note_flush(ns: u64) {
    if enabled() {
        if let Some(slot) = slot() {
            slot.flush(ns);
        }
    }
}

/// Add the forward replay's device-timestamp span to `gpu_ms`: the GPU
/// execution time inside the `fwd_ms` wall (cubecl `profile_start`/
/// `profile_end`). Omitted when the adapter has no `TIMESTAMP_QUERY`.
pub fn note_gpu(ns: u64) {
    if enabled() {
        if let Some(slot) = slot() {
            slot.gpu(ns);
        }
    }
}

/// Attribute the display pack op chain: `ns` wall of building the packed word
/// tensor. Feeds `pack_ms` only: the readback it defers to is `display_ms`, so
/// comparing the two says whether the decode cost is packing or waiting.
pub fn note_pack(ns: u64) {
    if enabled() {
        if let Some(slot) = slot() {
            slot.pack(ns);
        }
    }
}

/// Attribute `decode()`'s AHB image-write branch: `ns` wall of
/// `GpuOutput::write_display` (encoder + submit + its scoped poll). Feeds
/// `decode_image_ms` only — the scoped poll already feeds `wait_ms`.
pub fn note_decode_image(ns: u64) {
    if enabled() {
        if let Some(slot) = slot() {
            slot.decode_image(ns);
        }
    }
}

/// Attribute `decode()`'s staged GPU-display branch: `ns` wall of
/// `stage_gpu_display` (the reshape pair + `wgpu_tensor_buffer` flush). Feeds
/// `decode_stage_ms` only (the flush itself feeds `fwd_ms` through
/// `note_flush`).
pub fn note_decode_stage(ns: u64) {
    if enabled() {
        if let Some(slot) = slot() {
            slot.decode_stage(ns);
        }
    }
}

/// Attribute `decode()`'s host fallback branch: `ns` wall of
/// `decode_packed_words` / `decode_rgb` — readback (`display_ms`) plus the
/// row copy. Feeds `decode_host_ms` only; the emit site splits the two as
/// `display_ms` and `decode_host_ms - display_ms`.
pub fn note_decode_host(ns: u64) {
    if enabled() {
        if let Some(slot) = slot() {
            slot.decode_host(ns);
        }
    }
}

/// Attribute `stage_gpu_display`'s reshape pair: `ns` wall of the
/// `[3*H,W]` + `[1,3,H,W]` reshapes (a view in the canonical layout, a
/// materializing copy otherwise). Feeds `decode_stage_reshape_ms`, which
/// nests inside `decode_stage_ms`.
pub fn note_decode_stage_reshape(ns: u64) {
    if enabled() {
        if let Some(slot) = slot() {
            slot.decode_stage_reshape(ns);
        }
    }
}

/// Attribute `stage_gpu_display`'s buffer resolve + slot store: `ns` wall of
/// `wgpu_tensor_buffer` (including its `cube.client.flush()`, which also
/// feeds `fwd_ms` through `note_flush` — the two columns overlap by that
/// flush) plus the `gpu_display` slot store. Feeds `decode_stage_buffer_ms`,
/// which nests inside `decode_stage_ms`.
pub fn note_decode_stage_buffer(ns: u64) {
    if enabled() {
        if let Some(slot) = slot() {
            slot.decode_stage_buffer(ns);
        }
    }
}

/// Attribute `write_display`'s reshape pair: `ns` wall of the `[3*H,W]` +
/// `[1,3,H,W]` reshapes (a view in the canonical layout, a materializing copy
/// otherwise). Feeds `decode_image_reshape_ms`, which nests inside
/// `decode_image_ms`.
pub fn note_decode_image_reshape(ns: u64) {
    if enabled() {
        if let Some(slot) = slot() {
            slot.decode_image_reshape(ns);
        }
    }
}

/// Attribute `write_display`'s buffer resolve: `ns` wall of
/// `wgpu_tensor_buffer` (including its `cube.client.flush()`, which also feeds
/// `fwd_ms` through `note_flush` — the two columns overlap by that flush).
/// Feeds `decode_image_flush_ms`, which nests inside `decode_image_ms`.
pub fn note_decode_image_flush(ns: u64) {
    if enabled() {
        if let Some(slot) = slot() {
            slot.decode_image_flush(ns);
        }
    }
}

/// Attribute `write_display`'s pack submit: `ns` wall of `pack_submit`
/// (encoder + `queue.submit`, no wait — the wait is deferred to
/// `pack_wait_ms`). Feeds `decode_image_submit_ms`, which nests inside
/// `decode_image_ms`.
pub fn note_decode_image_submit(ns: u64) {
    if enabled() {
        if let Some(slot) = slot() {
            slot.decode_image_submit(ns);
        }
    }
}

/// Attribute one display readback: `ns` wall + `bytes` payload. Feeds
/// `display_ms`, `wait_ms` and `sync_points`, and counts the readback.
pub fn note_display(ns: u64, bytes: u64) {
    if enabled() {
        if let Some(slot) = slot() {
            slot.display(ns, bytes);
        }
    }
}

/// Attribute the deferred stats readback: `ns` wall + `bytes` payload, run on
/// the reader thread. Feeds `stats_ms` and `sync_points` — deliberately NOT
/// `wait_ms` (frame skew visible, design §6 risk 5). The reader thread
/// carries the spawning engine's tag, so the readback lands in that engine's
/// slot.
pub fn note_stats(ns: u64, bytes: u64) {
    if enabled() {
        if let Some(slot) = slot() {
            slot.stats(ns, bytes);
        }
    }
}

/// Attribute one rectifier readback: `ns` wall + `bytes` payload, run on the
/// rectifier worker thread (inline on the first frame). Feeds `rect_ms`,
/// `wait_ms` and `sync_points`, and counts the readback. The rectifier worker
/// is engine-spawned and carries that engine's tag.
pub fn note_rect(ns: u64, bytes: u64) {
    if enabled() {
        if let Some(slot) = slot() {
            slot.rect(ns, bytes);
        }
    }
}

/// Attribute the end-of-frame drain poll: `ns` wall. Feeds `drain_ms`,
/// `wait_ms` and `sync_points`. The probe is a separate opt-in on top of the
/// telemetry gate (`SOFTISP_BURN_DRAIN_PROBE`, gated in `engine.rs`), so
/// `drain_ms` reads as "cost if fully drained", not production latency
/// (observer effect — design §6 risk 1), and 0 without the probe is the
/// probe's absence, not a free drain.
pub fn note_drain(ns: u64) {
    if enabled() {
        if let Some(slot) = slot() {
            slot.drain(ns);
        }
    }
}

/// Flag the frame input as the GPU-input handoff (no host upload that frame).
pub fn note_gpu_input() {
    if enabled() {
        if let Some(slot) = slot() {
            slot.gpu_input();
        }
    }
}

/// Flag the display as the GPU-display handoff (zero readback bytes).
pub fn note_gpu_display() {
    if enabled() {
        if let Some(slot) = slot() {
            slot.gpu_display();
        }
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
    /// Display pack op-chain wall (the encode half of `display_ns`'s wait).
    pub pack_ns: u64,
    /// `decode()`'s AHB image-write branch wall (0 when another branch ran).
    pub decode_image_ns: u64,
    /// `decode()`'s staged GPU-display branch wall (0 when another branch ran).
    pub decode_stage_ns: u64,
    /// `decode()`'s host fallback branch wall — includes `display_ns`, its
    /// readback half.
    pub decode_host_ns: u64,
    /// `stage_gpu_display`'s reshape-pair wall (nests in `decode_stage_ns`).
    pub decode_stage_reshape_ns: u64,
    /// `stage_gpu_display`'s `wgpu_tensor_buffer` + slot-store wall (nests in
    /// `decode_stage_ns`; contains the flush that also feeds `fwd_ms`).
    pub decode_stage_buffer_ns: u64,
    /// `write_display`'s reshape-pair wall (nests in `decode_image_ns`).
    pub decode_image_reshape_ns: u64,
    /// `write_display`'s `wgpu_tensor_buffer` flush wall (nests in
    /// `decode_image_ns`; contains the flush that also feeds `fwd_ms`).
    pub decode_image_flush_ns: u64,
    /// `write_display`'s `pack_submit` wall (nests in `decode_image_ns`).
    pub decode_image_submit_ns: u64,
    /// Deferred image-pack wait wall (the next frame's decode, the presenter's
    /// acquire, or teardown — whoever waited first).
    pub pack_wait_ns: u64,
    pub stats_ns: u64,
    pub rect_ns: u64,
    /// Device-timestamp span of the forward replay (0 when unmeasured).
    pub gpu_ns: u64,
    pub dispatches: u64,
    pub upload_bytes: u64,
    pub upload_count: u64,
    pub readback_bytes: u64,
    pub readback_count: u64,
    pub sync_points: u64,
    pub gpu_input: bool,
    pub gpu_display: bool,
}

/// Read one engine's frame accumulators and reset them (the frame boundary).
///
/// `tag` is the engine's tag ([`next_engine_tag`]); the emit site in
/// `process_frame` passes the engine's own tag, so each
/// `burn_wgpu timing: ... engine=<tag>` line carries one engine's work. The
/// dispatch bound is read without resetting (per-graph constant). Suppression
/// does not apply here: reading a warm-up-suppressed slot is a harmless
/// read-and-reset, and no emit runs during warm-up.
pub fn take_frame(tag: usize) -> FrameSnapshot {
    SLOTS[tag % MAX_ENGINE_TAGS].snapshot()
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
        timing.pack(750);
        timing.decode_image(1_100);
        timing.decode_stage(2_200);
        timing.decode_host(3_300);
        timing.decode_stage_reshape(1_400);
        timing.decode_stage_buffer(800);
        timing.decode_image_reshape(1_500);
        timing.decode_image_flush(700);
        timing.decode_image_submit(900);
        timing.pack_wait(600);
        timing.stats(2_000, 200);
        timing.rect(500, 80);
        timing.drain(300);
        timing.wait(100);
        timing.sync();
        timing.forward(7_000);
        timing.flush(10);
        timing.gpu(4_000);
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
        // The pack chain is its own column: it never folds into the wait.
        assert_eq!(snapshot.pack_ns, 750);
        // So are the three decode branches: they split the bench's `decode`
        // phase wall, and none of them folds into the wait either.
        assert_eq!(snapshot.decode_image_ns, 1_100);
        assert_eq!(snapshot.decode_stage_ns, 2_200);
        assert_eq!(snapshot.decode_host_ns, 3_300);
        // The stage sub-columns split `decode_stage_ns` (they nest inside it).
        assert_eq!(snapshot.decode_stage_reshape_ns, 1_400);
        assert_eq!(snapshot.decode_stage_buffer_ns, 800);
        // The image sub-columns split `decode_image_ns` (they nest inside it).
        assert_eq!(snapshot.decode_image_reshape_ns, 1_500);
        assert_eq!(snapshot.decode_image_flush_ns, 700);
        assert_eq!(snapshot.decode_image_submit_ns, 900);
        // The deferred pack wait is its own column: never the same-frame wait.
        assert_eq!(snapshot.pack_wait_ns, 600);
        assert_eq!(snapshot.stats_ns, 2_000);
        assert_eq!(snapshot.rect_ns, 500);
        assert_eq!(snapshot.gpu_ns, 4_000);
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
        assert_eq!(empty.pack_ns, 0);
        assert_eq!(empty.decode_image_ns, 0);
        assert_eq!(empty.decode_stage_ns, 0);
        assert_eq!(empty.decode_host_ns, 0);
        assert_eq!(empty.decode_stage_reshape_ns, 0);
        assert_eq!(empty.decode_stage_buffer_ns, 0);
        assert_eq!(empty.decode_image_reshape_ns, 0);
        assert_eq!(empty.decode_image_flush_ns, 0);
        assert_eq!(empty.decode_image_submit_ns, 0);
        assert_eq!(empty.pack_wait_ns, 0);
        assert_eq!(empty.stats_ns, 0);
        assert_eq!(empty.rect_ns, 0);
        assert_eq!(empty.gpu_ns, 0);
        assert_eq!(empty.dispatches, 42);
        assert_eq!(empty.upload_bytes, 0);
        assert_eq!(empty.upload_count, 0);
        assert_eq!(empty.readback_bytes, 0);
        assert_eq!(empty.readback_count, 0);
        assert_eq!(empty.sync_points, 0);
        assert!(!empty.gpu_input);
        assert!(!empty.gpu_display);
    }

    /// A tag reserved for this module's tests: engine tags come from
    /// `next_engine_tag()` (construction order, wrapping through
    /// `0..MAX_ENGINE_TAGS`), so a high literal keeps this test's slot clear
    /// of the engine tags the other tests' engines consume while the gate is
    /// off (the only state the hermetic runs share).
    const TEST_TAG: usize = MAX_ENGINE_TAGS - 1;

    /// Pin the `enabled()` guards inside the free `note_*` wrappers: with the
    /// gate latched OFF, every wrapper must be a no-op on the engine slot.
    /// The test above drives a LOCAL `VkTiming` and never calls the wrappers,
    /// so a dropped guard would go unnoticed there. The thread is scoped to
    /// `TEST_TAG` first: without a scope the hooks drop as unattributed and
    /// the assertions would pass vacuously — the scope is what makes "the
    /// gate dropped them" the only possible reason for the zeros. The shared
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
        let _scope = scoped(TEST_TAG);
        // Prime the engine slot: discard anything a gate-ON run left behind
        // before the guards are exercised (read-and-reset). The dispatch
        // bound survives the reset (it is a per-graph constant that
        // `take_frame` reads without clearing), so capture it to compare
        // against below instead of assuming zero.
        let primed = take_frame(TEST_TAG);
        note_upload(999);
        note_readback(999);
        note_wait(999);
        note_sync();
        note_dispatch(999);
        note_forward(999);
        note_flush(999);
        note_gpu(999);
        note_display(999, 999);
        note_pack(999);
        note_decode_image(999);
        note_decode_stage(999);
        note_decode_host(999);
        note_decode_stage_reshape(999);
        note_decode_stage_buffer(999);
        note_decode_image_reshape(999);
        note_decode_image_flush(999);
        note_decode_image_submit(999);
        note_pack_wait(TEST_TAG, 999);
        note_stats(999, 999);
        note_rect(999, 999);
        note_drain(999);
        note_gpu_input();
        note_gpu_display();
        let snapshot = take_frame(TEST_TAG);
        // Every accumulating field zero: the priming take_frame above reset
        // them, and no wrapper wrote while the gate was off.
        assert_eq!(snapshot.fwd_ns, 0);
        assert_eq!(snapshot.wait_ns, 0);
        assert_eq!(snapshot.drain_ns, 0);
        assert_eq!(snapshot.display_ns, 0);
        assert_eq!(snapshot.pack_ns, 0);
        assert_eq!(snapshot.decode_image_ns, 0);
        assert_eq!(snapshot.decode_stage_ns, 0);
        assert_eq!(snapshot.decode_host_ns, 0);
        assert_eq!(snapshot.decode_stage_reshape_ns, 0);
        assert_eq!(snapshot.decode_stage_buffer_ns, 0);
        assert_eq!(snapshot.decode_image_reshape_ns, 0);
        assert_eq!(snapshot.decode_image_flush_ns, 0);
        assert_eq!(snapshot.decode_image_submit_ns, 0);
        assert_eq!(snapshot.pack_wait_ns, 0);
        assert_eq!(snapshot.stats_ns, 0);
        assert_eq!(snapshot.rect_ns, 0);
        assert_eq!(snapshot.gpu_ns, 0);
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

    /// Pin the hook-target resolver the `note_*` wrappers route through: a
    /// scoped, unsuppressed tag resolves to its own slot; an untagged thread
    /// or a warm-up-suppressed tag resolves to `None` — the work drops
    /// instead of landing in another engine's line (the dual-engine
    /// separation and the warm-up frame-0 attribution both live here).
    ///
    /// No gate flip and no `test_lock`: the resolver is the one piece of the
    /// hook path that does not consult `ENABLED`, the thread-local tag is
    /// per-thread, and `SUPPRESSED[TEST_TAG]` is written only by this test
    /// (engines never suppress — only `BurnEngine::warm_up` does, and no
    /// hermetic test calls it). The wrapper-level composition (gate ON +
    /// scoped + unsuppressed writes; gate OFF drops) is pinned by the test
    /// above plus the local-instance accumulation test; the device A/B is the
    /// end-to-end validator.
    #[test]
    fn slot_resolution_separates_engines_and_drops_suppressed() {
        // Untagged thread: every hook drops (no engine scope).
        assert!(current_tag().is_none());
        assert!(slot().is_none());
        {
            let _scope = scoped(TEST_TAG);
            assert_eq!(current_tag(), Some(TEST_TAG));
            // Scoped and unsuppressed: the engine's own slot resolves.
            assert!(slot().is_some());
            {
                // Warm-up suppression: the tag's hooks drop even though the
                // scope is active (the warm-up frame must not pollute frame 0).
                let _suppressed = suppress(TEST_TAG);
                assert!(slot().is_none());
            }
            // The suppression guard restored the slot.
            assert!(slot().is_some());
        }
        // The scope guard restored the thread to untagged.
        assert!(current_tag().is_none());
        assert!(slot().is_none());
    }
}
