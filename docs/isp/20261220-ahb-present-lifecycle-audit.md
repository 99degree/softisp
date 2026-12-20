# 2026-12-20 — AHB and present layer lifecycle audit

Read-only audit of the display path: `AhbOutputSlot`/`AhbView`
(`anw/src/ahb_output.rs`), `AhbDisplay` (`anw/src/ahb_display.rs`), the wgpu
surface/swapchain (`anw/src/wgpu_present.rs`), the worker→presenter handoff
(`anw/src/pipeline_runner/worker.rs`, `anw/src/app/preview.rs`) and the window
plumbing (`activity.rs`, `presentation.rs`, `present.rs`, `cam-isp/src/lib.rs`,
`wgpu_ahb.rs`).

Tags: **[V]** verified in the code · **[I]** inferred from ownership
conventions / Vulkan / Android framework contracts.

## 1. Object / state / owner

### AhbOutputSlot + AhbView

| State | Owner | Transitions |
|---|---|---|
| `ahb` handle | slot only (released in `Drop`) | allocated; released on lock failure and drop. Non-owning readers: `AhbView`, presenter import cache, `ASurfaceTransaction` [I]. |
| `map` (CPU mapping) | **no enforced owner** — whichever thread holds the AHB lock | mapped at allocation, `begin_worker_window`, `begin_cpu_read`; unmapped by `begin_gpu_window`, `end_cpu_write`, `Drop`; `relock_cpu_window` unlocks first. |
| `busy` | conventionally worker → presenter/preview/release callback | 13 `mark_free` sites across worker, presenter, preview and the compositor callback; one `mark_busy` (worker). |
| `fence` (release fd) | shared slot ↔ callback context | stored by the callback, drained by `wait_free_timeout` or closed by `Drop`. |
| `generation` | immutable | always 0 from the worker; logging only. |

`AhbView` is a non-owning cloneable bundle (no `Drop`); it never releases
`busy` or touches the AHB. `Send`/`Sync` are hand-declared on that basis.

### AhbDisplay

`control` (`ASurfaceControl*`) is owned and released only by `Drop`;
`hidden` is main-thread state (`hide`/`show`, read by `present_ahb_raw`);
`window_width/height` are written but never read (dead).

### wgpu surface / swapchain

`SurfacePresenter` (surface, config, device, import cache) is owned by the
presenter thread or the `PREWARMED` static. `IN_FLIGHT` is set by any worker
and cleared by the presenter or the submitter; `WINDOW_OWNED` and `FAILED`
are **only ever set**; the presenter thread is never stopped or joined.

## 2. Ranked defects

1. **Presenter thread is never stopped or joined; AHB slots and the
   `VkSurface` are torn down underneath it. REAL (timing-dependent UAF).**
   The thread is spawned with its `JoinHandle` discarded and a static sender,
   so `rx.recv()` never disconnects. `TerminateWindow` cancels the preview and
   releases the window ref without signalling the presenter, while
   `AhbOutputSlot::Drop` releases the AHB unconditionally and
   `import_ahb_texture` requires the AHB to outlive the texture. A queued job
   can import a freed AHB, and a cached `VkDeviceMemory` can be freed after
   the AHB is destroyed. Fix shape: refcount the AHB (`AhbView` holds an
   `Arc`), add a presenter shutdown handshake from `TerminateWindow` before
   `release_native_window`, and a generation tag to drop stale jobs.
2. **`busy` is a single bool with no owner token. REAL (silent
   corruption).** The worker clears `busy` at `worker.rs:1427-1436` while
   the same view is still travelling to the preview; the compositor callback
   for frame N can then clear the busy of frame N+1 and the worker
   overwrites an AHB the compositor still scans out. Fix shape: an owner
   id/generation that only the current owner may clear; never publish
   `Done.ahb` for an already-released slot.
3. **Unbounded `wait_free` can hang `cancel()`/`TerminateWindow`. REAL.**
   The wait loop has no stop check or deadline; a lost compositor callback
   wedges the join forever. Fix shape: deadline + stop check, retire the
   frame on timeout with a loud log.
4. **Window-scoped state is latched process-wide and the swapchain outlives
   its window. REAL.** `WINDOW_OWNED`/`FAILED` never reset; after one failure
   the surface path is dead for the process, the AHB layer stays hidden for
   the first 2 s of the next window, and `SurfacePresenter` stays configured
   against a destroyed `ANativeWindow`. Fix shape: `on_window_terminated()`
   resetting the statics under a window generation and dropping the
   presenter/prewarmed presenter before the window is released.
5. **`PREWARMED` can hand the thread a presenter built for a destroyed
   window. REAL (narrow).** Store `(window_ptr, SurfacePresenter)` and
   discard on mismatch; clear the slot on failure.
6. **A failed `hide()` keeps the AHB layer presenting while the swapchain
   owns the window. REAL (error path).** `hidden` is only set on success and
   the caller just logs. Gate AHB presents independently of `hidden` or
   retry before any further `setBuffer`.
7. **The 2 s stall heuristic can false-positive and re-show the AHB layer
   while the swapchain owns the window. REAL (design risk).** The clock is
   reset on job *acceptance*, not present completion, so a >2 s present
   triggers `show()`, giving two producers and a guaranteed
   `ANativeWindow_lock` failure for the CPU-blit fallback. Conversely it
   never fires when frames stop arriving. Drive the decision from a
   presenter-side completion counter and only re-show after the swapchain is
   retired.
8. **`AhbView` raw pointer can outlive its slot. THEORETICAL today, REAL by
   construction.** `RETIRED_OUTPUT_SLOTS = 4` is an assumption with no
   refcount; `last_frame` holds a view and `repaint_last` has a TOCTOU with
   `mark_busy`. The worst path is currently unreachable because
   `repaint_allowed` is false whenever an AHB display exists.
9. **Release-fence fd can leak when the callback runs after the slot is
   dropped. REAL (small).** The callback stores into the `Arc<AtomicI32>`
   after `Drop` already swapped it. Give the fence its own owner with `Drop`.
10. **The AHB CPU mapping is locked/unlocked from two threads with no
    ownership. REAL (consequence of #2).** The worker's relock unlocks the
    preview's read window; there is no `end_cpu_read` after the blit.
11. **Import cache keyed by AHB address. THEORETICAL.** Address reuse after
    release can return a texture of a different AHB. Key by a unique
    allocation id.
12. **Window pointer can change without `TerminateWindow`. THEORETICAL
    (framework-dependent).** `WindowTarget` keeps a transmuted
    `&'static NativeWindow`; rebuild on any pointer change.
13. **`present()` returning `Ok(false)` is reported as "presented".
    REAL (minor).** The preview hides the AHB layer even when the frame was
    dropped later.
14. **Minor dead/mismatched state.** `AhbDisplay.window_width/height` never
    read; `show()` attaches no buffer; `preview.rs:798-802` unreachable;
    `AhbView::bytes()` exposes a possibly strided mapping as tight rows
    (same class as the write-side stride bug).

## 3. Direct answers

- **Slot busy forever?** Yes: the Path B release callback is the only clear
  for a handed-off present and `wait_free` has no timeout/stop check. A lost
  callback wedges the worker and `cancel()`'s join.
- **Per-frame/per-window leaks?** Not in the reviewed paths (AHB handle,
  mapping, `ASurfaceControl` are released). Found: release-fence fd (#9), a
  bounded `Box<BufferRelease>` if the callback never runs, and `SurfacePresenter`
  instances kept alive for dead windows (#4/#5).
- **hide/show balanced?** Logically yes within a window (idempotent
  `hidden`), but `show()` can run while the swapchain still owns the window
  (#7) and a failed `hide()` leaves both producers active (#6).
- **Swapchain left configured after its window is gone?** Yes (#4).
- **UAF risk between presenter thread and window?** Yes: the presenter
  creates/uses a `VkSurfaceKHR` from the raw window without acquiring a
  window reference, and `release_native_window` is not synchronized with it.
- **2 s heuristic risk?** False re-show on a slow present; never fires when
  frames stop. It is a wall-clock proxy for "`vkQueuePresentKHR` never
  returns", which needs a presenter-side completion signal to be reliable.
