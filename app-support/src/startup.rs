//! Startup timeline: process start -> first frame shown.
//!
//! Every phase latches once (the first `Instant` wins), so the
//! instrumentation is ~10 `Instant`s with no per-frame cost after a phase has
//! latched. Each mark emits its own INFO line so a truncated log still
//! attributes the window, and [`report_once`] emits one summary line at first
//! frame shown.
//!
//! A phase may legitimately run again after the first start: the activity
//! tears the preview down on `TerminateWindow` (background/minimize) and
//! rebuilds it on the next `InitWindow`, re-running the engine probe, the
//! camera open, the plan build and the first-frame phases. Repeats keep the
//! cold-start latch untouched and log with an occurrence suffix
//! (`engine_probe#2=…ms`) so the rebuild is attributed too.
//!
//! All lines go through [`crate::crashlog::write_line`], so they carry the
//! same `{elapsed_ms}ms` process-start prefix as the rest of the app log and
//! survive the 512 KB rotation. Always on at INFO: cold-start attribution must
//! work even when verbose tracing is off.
//!
//! Summary line shape (see `docs/overview/ROADMAP.md`):
//! `startup timeline: t0=0 init_window=… engine_probe=… camera_open=… first_acquire=… plan_build=… first_infer=… first_present=… first_frame_shown=…`

use std::sync::{Mutex, OnceLock};
use std::time::Instant;

use crate::crashlog::write_line;

/// Tag for every startup line, so the timeline is grep-able in the log.
const TAG: &str = "startup";

/// Phases of the startup window, in program order. `ProcessStart` is `t0=0`.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
#[repr(usize)]
pub enum Phase {
    ProcessStart = 0,
    InitWindow,
    EngineRegistered,
    EngineProbe,
    CameraOpen,
    FirstAcquire,
    PlanBuild,
    FirstInfer,
    FirstPresent,
    FirstFrameShown,
}

/// How many phases are latched. Keeps the mark table fixed-size (no
/// allocation after process start).
const PHASE_COUNT: usize = 10;

/// Human-readable name for each [`Phase`], matched to the summary-line shape.
const PHASE_NAMES: [&str; PHASE_COUNT] = [
    "process_start",
    "init_window",
    "engine_registered",
    "engine_probe",
    "camera_open",
    "first_acquire",
    "plan_build",
    "first_infer",
    "first_present",
    "first_frame_shown",
];

/// Process-global clock origin. Latched on the first [`mark`] call, which is
/// `ProcessStart` at the top of `android_main` — process start for all
/// practical purposes, and the same origin as the `{elapsed_ms}ms` log prefix.
static START: OnceLock<Instant> = OnceLock::new();

/// One latched `Instant` per phase plus how many times the phase has run.
///
/// `latched` keeps the cold-start timeline intact (first writer wins);
/// `occurrences` attributes repeats without touching it.
struct Marks {
    latched: [Option<Instant>; PHASE_COUNT],
    occurrences: [u32; PHASE_COUNT],
}

/// Process-global mark table.
static MARKS: Mutex<Marks> = Mutex::new(Marks {
    latched: [None; PHASE_COUNT],
    occurrences: [0; PHASE_COUNT],
});

/// Record that `phase` completed.
///
/// The first call per phase latches and emits one INFO line (`{name}={ms}ms`).
/// Later calls never move the latch; they emit `{name}#{n}={ms}ms` with the
/// occurrence number, so a foreground rebuild is attributed without corrupting
/// the cold-start numbers. Safe to call before [`crate::crashlog::install`]:
/// the record is latched, the line is simply dropped until the log is ready.
pub fn mark(phase: Phase) {
    let now = Instant::now();
    // The first writer sets the process origin; every phase measures against it.
    let _ = START.set(now);
    let mut marks = MARKS.lock().unwrap_or_else(|e| e.into_inner());
    let slot = phase as usize;
    marks.occurrences[slot] = marks.occurrences[slot].saturating_add(1);
    let occurrence = marks.occurrences[slot];
    if marks.latched[slot].is_none() {
        marks.latched[slot] = Some(now);
    }
    let origin = START.get().unwrap_or(&now);
    let elapsed = now.duration_since(*origin).as_millis() as u64;
    write_line(
        "INFO",
        TAG,
        &mark_line(PHASE_NAMES[slot], occurrence, elapsed),
    );
}

/// Render one mark line.
///
/// The first occurrence keeps the established `{name}={ms}ms` shape; a repeat
/// gains an occurrence suffix, `{name}#{n}={ms}ms`. Values are cumulative
/// since process start, so a segment is the difference of two consecutive
/// lines.
fn mark_line(name: &str, occurrence: u32, elapsed_ms: u64) -> String {
    if occurrence <= 1 {
        format!("{name}={elapsed_ms}ms")
    } else {
        format!("{name}#{occurrence}={elapsed_ms}ms")
    }
}

/// Elapsed milliseconds since process start for `phase`, or `None` if it has
/// not completed yet. Pure: no logging.
pub(crate) fn elapsed(phase: Phase) -> Option<u64> {
    let marks = MARKS.lock().unwrap_or_else(|e| e.into_inner());
    // t0 is the ProcessStart mark specifically (by definition 0ms): the
    // first-mark origin is only a fallback for phases latched before it.
    let origin = marks.latched[Phase::ProcessStart as usize].or_else(|| START.get().copied())?;
    marks.latched[phase as usize].map(|t| t.duration_since(origin).as_millis() as u64)
}

/// Build the one-line startup summary (pure, used by [`report_once`]).
fn summary() -> String {
    format!(
        "startup timeline: t0=0 init_window={}ms engine_probe={}ms camera_open={}ms \
         first_acquire={}ms plan_build={}ms first_infer={}ms first_present={}ms \
         first_frame_shown={}ms",
        elapsed(Phase::InitWindow).unwrap_or(0),
        elapsed(Phase::EngineProbe).unwrap_or(0),
        elapsed(Phase::CameraOpen).unwrap_or(0),
        elapsed(Phase::FirstAcquire).unwrap_or(0),
        elapsed(Phase::PlanBuild).unwrap_or(0),
        elapsed(Phase::FirstInfer).unwrap_or(0),
        elapsed(Phase::FirstPresent).unwrap_or(0),
        elapsed(Phase::FirstFrameShown).unwrap_or(0),
    )
}

/// Emit the startup summary once, at first frame shown.
///
/// Latched with [`OnceLock`] so repeated calls are no-ops. Returns `true` the
/// first time (the summary was emitted), `false` thereafter — used by tests to
/// cover the once-latch without depending on log output.
pub fn report_once() -> bool {
    static REPORTED: OnceLock<()> = OnceLock::new();
    if REPORTED.set(()).is_err() {
        return false;
    }
    write_line("INFO", TAG, &summary());
    true
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn process_start_is_zero_and_later_marks_are_non_decreasing() {
        mark(Phase::ProcessStart);
        mark(Phase::InitWindow);
        let start = elapsed(Phase::ProcessStart).expect("process start latched");
        assert_eq!(start, 0, "process start is t0=0");
        let window = elapsed(Phase::InitWindow).expect("init window latched");
        assert!(
            window >= start,
            "init window ({window}ms) must not precede process start ({start}ms)"
        );
    }

    #[test]
    fn mark_latches_once_per_phase() {
        mark(Phase::ProcessStart);
        let first = elapsed(Phase::ProcessStart).expect("process start latched");
        assert_eq!(first, 0);
        // Re-marking must not move the latch.
        mark(Phase::ProcessStart);
        mark(Phase::ProcessStart);
        assert_eq!(elapsed(Phase::ProcessStart), Some(first));
    }

    #[test]
    fn repeated_marks_keep_the_first_latch() {
        // The activity rebuilds the preview on every background→foreground
        // cycle, so these phases run again; the cold-start numbers must stay.
        mark(Phase::FirstPresent);
        let first = elapsed(Phase::FirstPresent);
        assert!(first.is_some(), "first mark latches");
        mark(Phase::FirstPresent);
        mark(Phase::FirstPresent);
        assert_eq!(
            elapsed(Phase::FirstPresent),
            first,
            "repeats must not move the cold-start latch"
        );
    }

    #[test]
    fn first_occurrence_keeps_the_plain_shape() {
        assert_eq!(mark_line("engine_probe", 1, 42), "engine_probe=42ms");
        assert_eq!(mark_line("init_window", 0, 3), "init_window=3ms");
    }

    #[test]
    fn repeats_carry_an_occurrence_suffix() {
        assert_eq!(mark_line("engine_probe", 2, 42), "engine_probe#2=42ms");
        assert_eq!(mark_line("plan_build", 3, 7), "plan_build#3=7ms");
    }

    #[test]
    fn summary_has_the_expected_shape() {
        mark(Phase::ProcessStart);
        mark(Phase::InitWindow);
        mark(Phase::EngineProbe);
        mark(Phase::CameraOpen);
        mark(Phase::FirstAcquire);
        mark(Phase::PlanBuild);
        mark(Phase::FirstInfer);
        mark(Phase::FirstPresent);
        mark(Phase::FirstFrameShown);
        let s = summary();
        assert!(s.starts_with("startup timeline: t0=0 "), "summary: {s}");
        for seg in [
            "init_window=",
            "engine_probe=",
            "camera_open=",
            "first_acquire=",
            "plan_build=",
            "first_infer=",
            "first_present=",
            "first_frame_shown=",
        ] {
            let after = s
                .split_once(seg)
                .map(|(_, rest)| rest.split(' ').next().unwrap())
                .and_then(|n| n.strip_suffix("ms"))
                .and_then(|n| n.parse::<u64>().ok());
            assert!(
                after.is_some(),
                "summary segment {seg} is not a non-negative integer: {s}"
            );
        }
    }

    #[test]
    fn report_once_latches() {
        assert!(report_once(), "first report_once should emit");
        assert!(!report_once(), "repeat report_once should be a no-op");
        assert!(!report_once(), "repeat report_once should be a no-op");
    }
}
