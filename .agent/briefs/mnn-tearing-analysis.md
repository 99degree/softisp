# MNN torn-image regression — root-cause analysis (analysis-first)

- Worktree: `~/worktree/mnn-tearing` (branch `agent-mnn-tearing`, base `origin/master` 49717801)
- Date: 2026-12-18
- Scope: MNN engine Path B presentation only. The tract engine's chroma-noise
  corruption is owned by a parallel analysis; nothing here touches tract code.
- Method: read-only code reading of the presentation/synchronization path plus
  the NDK r29 public header (`android/surface_control.h`) and the local MNN
  tree (`~/MNN`). No build, no device run (subagent constraint, AGENTS.md §1.10).

## 1. Symptom

On the device (Android 16 / SDK 36, aarch64), the MNN engine's preview is
**torn**: the displayed frame is visually split/misaligned between versions of
two different frames (temporal mixing — top vs bottom rows from different
frames). The tract engine on the same device shows a *different* artifact
(chroma noise, not tearing), so the cause is specific to the MNN path. The MNN
path's distinguishing feature is **Path B**: the worker's output AHB — written
directly by MNN's Vulkan display shader — is handed to SurfaceFlinger via
`ASurfaceTransaction_setBufferWithRelease` + `apply`, with no CPU blit.

## 2. Ranked root-cause assessment

### Rank 1 — (d) Release-callback fence contract violated: the slot is freed
while the buffer is *not yet released* → worker overwrites a buffer the
compositor may still be reading. **(a) is the mechanism; (d) is the root
cause. Evidence is documentary, not speculative.**

The NDK header that ships with this repo's own pinned toolchain
(`~/android-sdk/ndk/29.0.14206865/.../usr/include/android/surface_control.h`,
lines 194–220) defines the callback the Path B presenter relies on:

```c
typedef void (*ASurfaceTransaction_OnBufferRelease)(void* context,
                                                    int release_fence_fd);
```

> "Returns the fence file descriptor used to signal the release of buffer
> associated with this callback. **If this fence is valid (>=0), the buffer has
> not yet been released and the fence will signal when the buffer has been
> released.** If the fence is -1, the buffer is already released. The recipient
> of the callback takes ownership of the fence fd and is responsible for
> closing it."

The symbol is exported by the device (`readelf /system/lib64/libandroid.so`
shows `ASurfaceTransaction_setBufferWithRelease@@LIBANDROID`, 640 bytes), and
the function-pointer type the loader declares
(`anw/src/ahb_display.rs:45-52`) matches the 6-argument function signature.
The **callback type does not match**, and the callback implementation violates
the contract in three ways:

1. **Wrong arity** — `anw/src/ahb_display.rs:43`:
   `pub type PfnBufferRelease = extern "C" fn(*mut c_void);`
   The real callback takes `(void*, int)`. On aarch64 this is ABI-tolerant
   (the extra `int` arrives in `x1` and is simply ignored), which is why the
   app runs without crashing — but it makes the release fence **structurally
   unreachable**: the fd is never seen by softisp code.
2. **Premature free** — `anw/src/ahb_output.rs:270-277`:
   `buffer_released()` marks `busy = false` and notifies immediately. Per the
   header, at callback time a `>= 0` fence means the buffer **has not yet been
   released**. The worker's `wait_free()` (`anw/src/ahb_output.rs:518-534`)
   returns the moment `busy` clears, then `mark_busy()` +
   `begin_worker_window()` + MNN inference begin writing the AHB
   (`anw/src/pipeline_runner/worker.rs:828-834`, `:891-904`) — potentially
   while SurfaceFlinger / the display hardware is still scanning that buffer
   out. Result: the buffer being displayed is overwritten row-by-row mid-frame
   → exactly the reported "split between two frames' versions" tearing.
3. **fd leak** — the recipient "takes ownership of the fence fd and is
   responsible for closing it"; `buffer_released()` never closes it. If the
   fence is `>= 0` on this device (the common case for a GPU-composited or
   overlay buffer — the header explicitly provides for it), the process leaks
   ~1 fd per presented frame (~30/s at 30 fps). At the usual 1024-fd limit
   that is exhaustion in well under a minute; afterwards
   `AHardwareBuffer_lock` in `relock_cpu_window`
   (`anw/src/ahb_output.rs:313-332`) fails, `begin_worker_window` errors, the
   slot is marked free and the frame falls back to the host-copy CPU blit
   (`worker.rs:899-903`, `params.output_ahb` stays `None` →
   `staged.rs:57` `zero_copy=false` → host pool → `PresentSource::Host`).
   Predicted corroboration: tearing is worst right after launch and changes
   character (or stops) after tens of seconds; `ls /proc/<pid>/fd | wc -l`
   climbs monotonically at ~frame rate.

Introduced by **2d3b9855** ("feat(anw): release AHB slots through the
compositor callback", 2026-12-16 20:43). Note the pre-2d3b9855 behavior was
*worse*, not better: `render_once` called `view.mark_free()` unconditionally
right after `txn_apply` (see the 2d3b9855 diff of `anw/src/app/preview.rs`),
freeing the slot before the compositor had even latched the buffer. So the
tearing is inherent to Path B's "free without honoring the release fence"
design; 2d3b9855 narrowed the race window but still violates the documented
contract. See §5 (regression window).

The rest of the busy/handoff protocol is sound — this is *not* a general
protocol hole:

- `busy` is set **before** any write: `wait_free()` → `mark_busy()` →
  `begin_worker_window()` → inference (`worker.rs:828-834`, `:891-904`).
- `wait_free()` has **no timeout escape**: it loops on the condvar while
  `busy` (`ahb_output.rs:522-525`); the 500 ms poll is a wake interval, and
  the 100 ms threshold only logs (`:527-533`). It cannot let the worker
  proceed while displayed.
- The presenter defers `mark_free` when the release was handed off
  (`anw/src/app/preview.rs:568-584`: `release_handed_off = release.is_some()`
  is always true on Path B).
- Error paths inside `present_ahb_raw` invoke the callback themselves
  (`ahb_display.rs:267-279`), so a failed present cannot strand the slot busy.
- Idle repaint is **disabled** under Path B (`anw/src/present.rs:36-38`
  `repaint_allowed() = !ahb_display`; `preview.rs:713-715`), so the
  re-present-without-release race I initially suspected cannot fire here.

### Rank 2 — (a) Worker overwrites a slot SurfaceFlinger is still scanning
out: **true, as the mechanism** — but the hole is not in the protocol above;
it is that the protocol delegates "when is reuse safe" to a callback that
fires *before* the buffer is released (Rank 1). All other candidate holes were
checked and closed:

- Release callback never fires → slot leaks busy → worker blocks in
  `wait_free` forever → **frozen** preview, not tearing. (The last buffer's
  callback legitimately waits for a newer one; that is backpressure.)
- `repaint_last` re-presenting the same AHB without a release callback
  (`preview.rs:726-729`) — unreachable under Path B (Rank 1 note above).
- Double-free of the `BufferRelease` box — impossible: one context per
  present, one present per slot cycle, presenter never `mark_free`s when
  handed off.

### Rank 3 — (b) MNN GPU write not fully covered by the wait: **ruled out
for the current build** (verified against the local MNN tree, assumed to be
the device libMNN's source — see assumptions).

- `mnn_run_ahb_output` ends with `output->wait(MAP_TENSOR_READ, true)`
  (`cam-rust/cam-isp/mnn_sys/mnn_wrapper.cpp:1198-1204`).
- `Tensor::wait` → `VulkanBackend::onSync` → `_finish()`
  (`~/MNN/source/core/Tensor.cpp:489-496`;
  `~/MNN/source/backend/vulkan/buffer/backend/VulkanBackend.cpp:844-847`).
- `_finish()` submits **all** queued command buffers (including indirect
  segments) and waits the last submit's fence: `vkQueueSubmit(..., fenceReal)`
  + `mFence->wait()` (`VulkanBackend.cpp:553-587`). `onExecuteEnd` calls the
  same `_finish()` (`:506-546`).
- The fused `isp.*` display op runs inside the session's command stream, so
  its write to the AHB-backed `VkBuffer` is fence-covered before
  `mnn_run_ahb_output` returns. The worker then unlocks the AHB
  (`worker.rs:1200-1209`) only after that.
- The per-frame rebind (`setDevicePtr` when the flag was cleared,
  `mnn_wrapper.cpp:1130-1173`) cannot target a different buffer: the slot AHB
  pointer is stable for the session lifetime, and `onAcquire` reuses the
  existing import when `ahbId` matches and the size fits
  (`VulkanBackend.cpp:351-383`).
- Residual risk: if the device's `libMNN_Vulkan.so` was built from a
  different MNN revision than `~/MNN`, this verification does not transfer.
  The diagnostic in §6 discriminates this.

### Rank 4 — (c) Stride/capacity mismatch: **unlikely as the tearing cause.**

- Slot capacity is `W_sensor*H_sensor*64` B, page-aligned
  (`ahb_output.rs:334-346`); `prepare()` requires
  `target_w*h*16*4` = the same bound (`mnnengine/staged.rs:64-79`) — exact
  fit, never short. MNN writes a packed `ow*oh*4` BGRA frame at offset 0.
- A geometry/stride disagreement would produce a **consistent** shear/stretch
  (identical artifact every frame), not content from two different frames.
  The reported symptom is temporal mixing.
- Secondary observation (not the tearing cause, but a latent risk): the slot
  AHB is `AHARDWAREBUFFER_FORMAT_BLOB` with
  `CPU_READ|CPU_WRITE|GPU_DATA_BUFFER` usage (`ahb_output.rs:377-401`), while
  the NDK `setBuffer` docs state "the buffer must be allocated with
  `AHARDWAREBUFFER_USAGE_GPU_SAMPLED_IMAGE` as the surface control might be
  composited using the GPU" (`surface_control.h:383-384`, `:404-405`). The
  device evidently tolerates the BLOB (the picture is recognizable), but a
  future SF revision that GPU-composites strictly could break Path B.
  Also note the presented AHB carries `width=capacity, height=1` (BLOB
  descriptor), so SF's notion of the image geometry comes from the surface
  control, not the buffer — another reason a geometry bug would look
  constant, not torn.

### Rank 5 — (e) Two workers presenting without serialization: **ruled out.**

- Each worker owns its own `AhbOutputSlot` (per-worker `WorkerState.ahb_slot`,
  `worker.rs:10`, `:39-73`); the two engines never share an output buffer
  (`ahb_output.rs:22-26`).
- Presentation is single-threaded and in capture order: seq assigned under the
  camera lock (`worker.rs:542`), reorder queue drains in order
  (`pipeline_runner/mod.rs:265-287`), `render_once` presents on the render
  thread only (`activity.rs:321`).
- Ping-pong alternation (screen shows N, N+1, N, N+1 …) is normal; the only
  cross-worker coupling is that presenting frame N+1 causes frame N's buffer
  release callback — which is precisely the Rank 1 early-free path.

### Rank 6 — (f) Regression window: bisected by reading the diffs.

| Commit | Date | Effect on this path |
|---|---|---|
| Path B introduction (`present_ahb_raw`, before `630c7a55`) | ≤ Dec 14 | AHB presented via `ASurfaceTransaction_setBuffer`; slot freed **immediately after apply** — earliest free, worst tearing window |
| `e9c339a7` "unlock the output AHB before Path B presents it" | 2026-12-14 00:57 | Correctness fix for CPU-written (fallback) frames: `end_cpu_write()` unlocks before present. Does not change GPU-write visibility (the MNN wait already covers it) |
| `744948e8` "stop doubling the output AHB slot capacity" | 2026-12-15 15:51 | `next_power_of_two` → `next_multiple_of(4096)`. Capacity still ≥ the fused worst case; no semantic change to the window |
| `88295344` "pass the acquire fence argument" | 2026-12-16 16:03 | Fixed a garbage 4th-arg fdsan abort on the first present. Before this commit the first Path B present aborted the process — so any build showing tearing at all necessarily includes this fix |
| `2d3b9855` "release AHB slots through the compositor callback" | 2026-12-16 20:43 | **The current defect**: defers the free to `ASurfaceTransaction_setBufferWithRelease`'s callback but ignores the `release_fence_fd` (wrong arity, no wait, fd leak). Narrows the race vs. free-after-apply but still frees before the buffer is released |
| `dbdc038d` (clippy) | 2026-12-17 17:46 | No semantic change |

Conclusion: the tearing has existed since Path B landed (free-at-apply), was
mitigated but **not fixed** by 2d3b9855 (free-at-callback, fence ignored). The
user-visible regression on the current build is the callback path.

## 3. Recommended fix (not implemented here — see §7)

Worker-side fence drain. Keeps the blocking wait off the framework's callback
thread (the header warns the callback "can be invoked on any thread" —
blocking it per frame could stall other SurfaceFlinger client callbacks), and
reuses the existing backpressure point where the worker already blocks.

1. `anw/src/ahb_display.rs`
   - `pub type PfnBufferRelease = extern "C" fn(*mut c_void, c_int);`
     (match the NDK typedef exactly).
   - The three synchronous invocations — null-ahb (`:267-271`), null-txn
     (`:274-279`), and the no-`setBufferWithRelease` fallback (`:290-295`) —
     pass `-1` as the fence: the buffer was never handed to the compositor,
     so per the header it "is already released". This preserves today's
     behavior on pre-API-36 devices and on error paths.
2. `anw/src/ahb_output.rs`
   - Add `fence: Arc<AtomicI32>` (init `-1`) to `AhbOutputSlot`; clone into
     `AhbView` and into `BufferRelease` (alongside `busy`/`handoff`).
   - `buffer_released(context, release_fence_fd)`: under the handoff lock,
     `fence.store(release_fence_fd)` (warn if a fence is already pending —
     would indicate a protocol violation), **then** `busy = false` + notify.
     Storing under the same mutex the worker reads in `wait_free` orders the
     fd before the busy clear.
   - `AhbOutputSlot::wait_free`: after the busy loop, under the lock
     `let fd = self.fence.swap(-1, Ordering::Acquire)`; drop the lock; if
     `fd >= 0`, bounded-wait on the sync fence (e.g. `libc::poll` with
     `POLLIN`, ~250 ms timeout; `log::warn` on timeout — degraded, proceed),
     then `libc::close(fd)`. `wait_free` returns only after this, so the
     caller's `mark_busy()` + first GPU write (`worker.rs:832-834`) happen
     strictly after the compositor released the buffer.
   - Alternative (smaller diff, rejected): wait inside the callback. Blocks a
     framework-controlled thread up to the fence signal each frame — not
     "safe" per the task's bar.
3. Optional hardening, separate commit: pass the drained fd to the next
   `AHardwareBuffer_lock` (`relock_cpu_window`, `ahb_output.rs:313-332`)
   instead of `-1`, so the AHB lock itself waits on the fence natively; or
   fix the BLOB usage flags per `surface_control.h:383-384` (Rank 4 note).

Verification needed before landing (main agent, §1.10): `cargo fmt`,
`cargo clippy -p softisp-anw --all-features --no-deps -- -D warnings`,
`cargo test -p softisp-anw --lib`, then an on-device run watching the new
fence logs.

## 4. Why the symptom matches this root cause specifically

- **MNN-only**: Path B (AHB + ASurfaceTransaction) is taken only when the
  engine wrote pixels into the worker's AHB (`present_source` = `Ahb` requires
  empty host data + an AHB view, `present.rs:26-32`, `preview.rs:539-552`).
  MNN zero-copy is the only engine that produces that on this device; tract
  runs host-output + CPU blit (`uses_ahb = mnn.is_some() || burn_active`,
  `worker.rs:330-332` → no slot → `Done.ahb = None`), hence its different,
  non-temporal corruption.
- **Torn, not black/stale**: the write is complete and correct (Rank 3); the
  buffer simply gets reused too early, so the scanout catches it mid-overwrite.
- **"Split between versions of different frames"**: the overwriting frame is
  the *next* frame for that worker (N+2 while N is still displayed/released),
  i.e. two frames' pixels in one buffer — exactly the reported artifact.

## 5. Regression window (summary)

Tearing is inherent to Path B since its introduction (free-at-apply). The
current build's window is the 2d3b9855 callback path: free-at-callback with
the release fence ignored. No commit between 2d3b9855 and master (49717801)
changes this path except the clippy-only `dbdc038d`.

## 6. Most discriminating next diagnostic (if the cause is not yet pinned on
device)

**Log the release fence fd in `buffer_released`** (one line, behind
`SOFTISP_VERBOSE`): `log::debug!("ahb-output: buffer released, fence_fd={fd}")`
— plus, in `wait_free`, the drained fd and the poll outcome.

- `fd >= 0` observed → the early-free bug is live on this device; the §3 fix
  is the cure. This single log line confirms Rank 1 outright.
- `fd == -1` always → the buffer is genuinely released at callback time;
  Rank 1's premature-free arm dies (the fd-leak arm dies with it), and the
  search pivots to (b)/(c): next step would be a per-frame checksum of the
  AHB contents at present time vs. after a delay, and a tearing-geometry
  check (variable split row → producer/consumer race; fixed bands aligned to
  workgroup size → GPU-write coverage).
- Cheap A/B in the same session: `SOFTISP_OUTPUT_AHB=0` (host output + CPU
  blit, no Path B). Tearing disappears → presentation path confirmed
  ((a)/(d)); tearing persists → MNN write path ((b)/(c)).
- Corroborating: `ls /proc/<pid>/fd | wc -l` growth ≈ frame rate confirms the
  fd-leak arm independently.

## 7. Code changes in this worktree

**None.** The root cause is unambiguous from the documented contract, but the
fix changes a cross-module FFI type and adds a new bounded-wait + fd-close
path that I could not compile-verify (subagent constraint, AGENTS.md §1.10),
and it carries a real design choice (callback-side wait vs. worker-side
drain, timeout policy). Per the task bar ("fix only if … small and safe"),
the fix is delivered as the §3 design for the main agent to implement and
verify. This brief is the only commit.

## 8. Assumptions (not verifiable without building / device access)

1. The device's `libandroid.so` `ASurfaceTransaction_setBufferWithRelease`
   matches the NDK r29 header's signature and fence semantics (symbol presence
   verified via readelf; semantics taken from the header at the same API
   level 36).
2. The device's `libMNN_Vulkan.so` was built from the same MNN revision as
   `~/MNN` (where `onSync → _finish`, the per-tensor AHB import with `ahbId`
   reuse, and the `_finish` fence wait were verified). If it differs, Rank 3
   is not fully excluded.
3. On aarch64, invoking the 2-arg C callback through the 1-arg fn pointer is
   ABI-harmless (extra arg in `x1` ignored) — consistent with the app running
   without crashes while leaking the fd. If the framework validated callback
   arity or used a different calling convention, behavior could differ; no
   evidence of that on this device.
4. The release fence is frequently `>= 0` and unsignaled at callback time on
   this device (the header explicitly provides for this case; the actual
   frequency needs the §6 log). If it is always `-1`, Rank 1's premature-free
   arm is dead and §6 pivots the search.
5. The tract engine never takes Path B on this device (`uses_ahb` false for
   non-MNN/non-burn engines → host output + CPU blit), consistent with its
   different observed artifact.
6. The APK's `burn` feature state does not alter this analysis: the MNN Done
   arm is `#[cfg(feature = "mnn")]` and independent of `burn`
   (`worker.rs:1002-1071`).
7. `AhbDisplay::new` is given the same `ANativeWindow` whose geometry
   `WindowTarget::new` configured (`activity.rs:263-286`), so the surface
   control and the CPU-blit window describe the same layer.

## 9. Key file:line index

| Evidence | Location |
|---|---|
| Callback typedef `(void*, int)` + fence semantics | NDK r29 `surface_control.h:194-220` |
| `setBufferWithRelease` docs (API 36) | NDK r29 `surface_control.h:396-417` |
| GPU_SAMPLED_IMAGE usage note | NDK r29 `surface_control.h:383-384` |
| Wrong-arity callback type | `anw/src/ahb_display.rs:43` |
| setBufferWithRelease fn type (6 args, matches) | `anw/src/ahb_display.rs:45-52` |
| Callback dispatch / fallback / error paths | `anw/src/ahb_display.rs:267-296` |
| Premature free + fd leak | `anw/src/ahb_output.rs:264-277` |
| `wait_free` (no timeout escape) | `anw/src/ahb_output.rs:518-534` |
| Slot capacity / BLOB usage flags | `anw/src/ahb_output.rs:334-346`, `:377-401` |
| Worker: wait_free → mark_busy → lock → write | `anw/src/pipeline_runner/worker.rs:828-834`, `:891-904` |
| Worker: end_cpu_write after inference | `anw/src/pipeline_runner/worker.rs:1200-1209` |
| Presenter: Path B + release handoff + deferred mark_free | `anw/src/app/preview.rs:556-584` |
| repaint disabled under Path B | `anw/src/present.rs:36-38`, `preview.rs:713-715` |
| MNN GPU wait before return | `cam-rust/cam-isp/mnn_sys/mnn_wrapper.cpp:1198-1204` |
| Per-frame rebind | `cam-rust/cam-isp/mnn_sys/mnn_wrapper.cpp:1130-1173` |
| `mnn_run_ahb_output` call + `-10` fallback | `cam-rust/cam-isp/src/mnnengine/staged.rs:743-788` |
| `external_data` assignment | `cam-rust/cam-isp/src/mnnengine/staged.rs:1093-1105` |
| MNN `Tensor::wait` → `onSync` | `~/MNN/source/core/Tensor.cpp:489-496` |
| MNN `onSync` → `_finish` | `~/MNN/source/backend/vulkan/buffer/backend/VulkanBackend.cpp:844-847` |
| MNN `_finish` submit + fence wait | `~/MNN/source/backend/vulkan/buffer/backend/VulkanBackend.cpp:553-587` |
| MNN per-tensor AHB import (ahbId reuse) | `~/MNN/source/backend/vulkan/buffer/backend/VulkanBackend.cpp:351-383` |
