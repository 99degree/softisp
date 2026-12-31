# Preview freeze diagnosis — 8-10 s stalls, "mostly frozen, brief moves" (2026-12-31)

**Date:** 2026-12-31
**Session:** device run on `699258ee0080` (IntWordPack render pass), Burn wgpu, FUSED, 970x1296
**User report:** "a bit sluggish live frame" → log diagnosis → user confirmed: preview
**mostly frozen with brief moves**, screen **on**, app **in foreground** the whole time.

## Symptom

Of a ~24 s live session, two multi-second freeze windows dominated:

| window | evidence |
|---|---|
| ~4.9 s → 15.2 s | `frames=8` frozen across `render_once #400→#1200` (8.3 s); engine timing lines silent 5.4→15.2 s |
| ~18.4 s → shutdown | `frames=23` frozen 4.1 s; last frame is the shutdown host-decode frame |

Steady state between freezes: ~500-870 ms/frame (`frame took` lines, inference 500-667 ms
dominant) ≈ 1.2-2 fps — the known inference bottleneck. But a post-freeze burst ran
**5.5 fps** (frames 8→19 in ~2 s), so the pipeline is faster than the sustained rate when
nothing blocks it.

## Mechanism (traced end-to-end in code + log)

1. **A pack submission's fence took ~9.8 s to complete.** The frame completing at 15169 ms
   reports `pack_wait_ms=9.830` — the deferred pack contract waits on the *previous* frame's
   `QueueSubmission`; that submission (made ~5.3 s) did not complete until ~15.1 s.
2. **The frame holding seq N therefore never finished** → the `ReorderQueue` blocked:
   `pop()` requires the *exact* next seq (`reorder.rs:39-43`), so completed frames N+1, N+2
   sat in `pending` (`pending=2` frozen for 8 s while `poll()` returned `None` at ~97 Hz).
3. **Queued `Done`s hold their AHB slot leases.** With both of worker A's ring slots leased
   by queued Dones, worker A blocked in `wait_ready` (slot pick prefers free slots and only
   blocks when *every* slot is leased — `worker.rs:1588-1597`).
4. **`wait_free` hit its 10 s deadline** (`WAIT_FREE_DEADLINE = 10 s`, `slot.rs:1015`):
   `wait_free deadline (10s) exceeded for generation 0 slot — the presenter never released
   it; slot retired`. `retire()` force-cleared the lease and **closed the pending fence**
   (`slot.rs:389-403`) — which is what unblocked the stuck wait; frame N completed at
   15169 ms, the queue popped N, N+1, N+2, and frames flowed again.
5. **A late SF release callback fired at 15210 ms**: `buffer release overwrote a pending
   fence (212 -> 211); closing the undrained fd` (`slot.rs:537-548`) — the compositor's
   release for the pre-freeze buffer arrived ~10 s after submission, after a newer frame
   had already been submitted (fence 212).

So: one slow fence/present interaction froze seq N; the reorder queue converted that single
late frame into a full stop; the held leases starved both workers; the 10 s deadline was the
only escape.

## What is NOT the cause

- **Not the render pass itself**: `gpu_display=1`, `readback_bytes=80`, `decode_image_ms`
  4.5-25 ms throughout; the IntWordPack gate passed (see
  `20261231-intwordpack-render-pass.md`).
- **Not screen-off throttling**: user confirmed screen on + app foreground; SF should
  consume at vsync rate (~16-33 ms releases), making a 10 s hold pathological.
- **Not the fence drain**: `RELEASE_FENCE_TIMEOUT_MS = 250 ms` (`slot.rs:1025`) — bounded,
  never the 10 s blocker.
- **Not worker errors**: ISP-failure Dones advance the seq without stalling the queue
  (`mod.rs:89`).

## Open root cause (vendor stack — user green-lit 2026-12-31)

Why did the pack submission's fence and SF's release callback both take ~10 s with the
screen on? The AHB present path is the suspect:

- The present hands SF `binding.fences.acquire.fd` with
  `ASurfaceTransaction_setBufferWithRelease`. If that acquire fence (GPU completion of the
  AHB image write, on the wgpu/Turnip external-image path) signals late or never, SF cannot
  acquire/scan out the buffer → no scanout → no release callback → the lease strands until
  our 10 s deadline. The intermittent "brief moves" fit occasional fence recovery.
- The IntWordPack render pass writes the AHB `VkImage` imported into the wgpu device
  (vendored `cubecl-wgpu` AHB extension path); its fence lifecycle vis-à-vis the present
  acquire fence has not been audited end-to-end.

**User directive 2026-12-31:** ok to modify the vendored Vulkan/wgpu code to natively
support AHB — best Android support, true zero-copy. This diagnosis is its first input:
the fence/present path for AHB images is the concrete bug to fix, and "graph output tensor
lands in the AHB without a separate blit" is the end goal.

## Fix plan

### W1 — anw/cam-engine-common liveness (mitigation, small, hermetic)

Make one stuck buffer unable to freeze the preview:

1. **Reorder-queue gap resync**: if `next` is missing but `pending` is non-empty beyond a
   short staleness bound (~300 ms), advance `next` to the lowest available seq (log once).
   A live preview prefers liveness over strict capture order; the skipped frame is gone
   either way (it was stuck behind a wedged fence).
2. **Re-evaluate `WAIT_FREE_DEADLINE`** (10 s) once resync lands: with the reorder
   amplification gone, a stuck slot costs one frame, not the pipeline. Shortening to
   ~1-2 s is candidate, but retiring a slot SF legitimately still reads can tear — needs
   the ring-depth interaction reasoned through before changing.
3. Hermetic tests for the resync (gap arrival, resync, no-resync-while-fresh).

### W2 — vendored native AHB support (cure, design-first)

Design doc before code (large change to `vendor/cubecl-wgpu` + present path):

1. Audit the AHB `VkImage` import + fence lifecycle in the vendored stack: how
   `binding.fences.acquire` is created, what signals it, and its interaction with
   `setBufferWithRelease` + the Turnip external-memory path. Reproduce/explain the ~10 s
   fence hold.
2. Design "true zero-copy": the graph's display output landing in the AHB with native
   fence handling (no separate blit if achievable; otherwise the render pass with correct,
   promptly-signaling fences), and the present acquire fence derived from the actual write
   completion.
3. Propose the patch plan + gate; implementation follows the design.

## Verification status

- Diagnosis: log + code trace complete (this doc). No code change yet.
- W1/W2: pending — delegated per AGENTS.md §1.10 (worktrees, central verification).