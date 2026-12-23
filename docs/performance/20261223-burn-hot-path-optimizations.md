# Burn hot-path optimizations (2026-12-23)

## Issue

The burn per-frame path is ~510-620 ms on device while the GPU is demonstrably
not compute-limited (see `20261222-gpu-busy-vs-cpu-wait.md`): the CPU is blocked
~86% of the frame in GPU-completion waits, the AHB pack used an unscoped
`wait_indefinitely` that could drain the peer worker's queue, the first frame
paid kernel compilation (763 ms spike), and every frame allocated a fresh
20 MB staging mapping for the packed32 input.

## Changes (landed `73b4c68d`, 5 commits)

1. **Scoped waits** - the anw display pack, both wgpu input fill passes and the
   diagnostic readback now wait on the `SubmissionIndex` they queued instead of
   `wait_indefinitely` (the main AHB image pack was already scoped).
2. **Warm-up on by default** - `SOFTISP_BURN_WARM_UP=0` opts out; engine B is
   warmed too. Removes the frame-0 forward spike.
3. **Staging reuse** - `cam-types::SharedMmapVec` is a refcounted mapping:
   `try_as_mut_slice` succeeds only for the sole owner, so the next frame
   refills the same 20 MB mapping in place once the upload released it
   (shape change or in-flight upload -> fresh allocation).
4. **u16 staging** - documented as not feasible without a graph change: the
   20 MB is inherent to the `[1,2,H,W/2]` i32 split head
   (`20261223-burn-u16-staging-feasibility.md`).
5. **Engine-B stats skip** - the graph still computes stats but the `cat` and
   reader thread are skipped; the controller update on engine B was already a
   no-op, so behavior is unchanged.

## Gate

fmt; cam-types 77/0; cam-burn clippy, 97/0/1 default, 107/0/2 wgpu; anw clippy,
199/0/1.

## Measured effect

Baseline before the optimizations (`bench_4k_to_fhd_fused_ab_long`, 10 frames
per variant): FUSED **358.9 ms/frame** (forward 342.8, decode 5.2), FUSED_NO_STATS
**296.7 ms/frame** (forward 34.0, decode 60.7).

After (`bench_4k_to_fhd_fused_ab_long` on `73b4c68d`): FUSED **357.6 ms/frame**
(forward 291.7, decode 4.6), FUSED_NO_STATS **302.5 ms/frame** (forward 29.6,
decode 3.9).

Verdict: no measurable end-to-end win in this bench - both deltas are within
run-to-run noise. That is expected for these changes: warm-up only affects the
first frame (not measured here), staging reuse targets the ~0.2 ms upload, and
scoped waits do not change steady-state GPU time. The changes are therefore
primarily robustness (no draining of the peer worker's queue) and first-frame
latency / allocation churn, not steady-state throughput. A device A/B with
`gpu_ms` and the frame-0 spike is the meaningful measurement for warm-up; the
throughput lever remains reducing GPU work (fewer/fused dispatches).
