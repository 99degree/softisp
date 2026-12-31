# Native AHB support — audit of the ~10 s freeze path + design (W2)

**Date:** 2026-12-31 (audit), 2027-01-01 (this document)
**Scope:** READ-ONLY architecture audit of the AHB display path (acquire fence,
VkImage import, IntWordPack write, present handoff) + ranked root-cause
hypotheses for the 8-10 s preview freeze + the native-AHB design the user
green-lit on 2026-12-31 ("ok to modify the vendored Vulkan/wgpu code to
natively support AHB — best Android support, true zero-copy").
**Inputs:** [`20261231-preview-freeze-diagnosis.md`](20261231-preview-freeze-diagnosis.md),
[`20261231-intwordpack-render-pass.md`](20261231-intwordpack-render-pass.md),
[`20261219-postprocess-stall-diagnosis.md`](20261219-postprocess-stall-diagnosis.md)
(the prior wgpu-wedge audit on this device — load-bearing precedent),
`vendor/cubecl-wgpu/README.softisp.md`, `docs/guides/SOFTISP_VULKAN_LOADER.md`.
**Registry sources cited:** `wgpu-core-30.0.2`, `wgpu-hal-30.0.2` under
`~/.cargo/registry/src/index.crates.io-*/` (the versions in `Cargo.lock`).

---

## 1. Audit findings (every hop traced)

### 1.1 The acquire fence handed to SurfaceFlinger is always `-1` — there is no acquire fence

The freeze diagnosis' primary hypothesis ("the acquire fence handed to SF
signals late/never") is **falsified by the code**: the output AHB path never
creates an acquire fence at all.

- `present()` reads the fd it hands the compositor from the binding:
  `let acquisition_fd = binding.fences.acquire.fd;`
  (`cam-rust/cam-engine-common/src/present/android.rs:377`), and passes it to
  `ASurfaceTransaction_setBufferWithRelease(txn, control, ahb, acquisition_fd,
  context, callback)` (`android.rs:432`) / `setBuffer` (`android.rs:435`).
- For the output slots the binding is built by `AhbView::binding()`
  (`cam-rust/cam-engine-common/src/present/slot.rs:235-243`) and
  `AhbOutputSlot::buffers()` (`slot.rs:820-835`) — **both construct
  `AhbFenceTokens::new(-1, -1, generation)`**. The doc comment at `slot.rs:231-234`
  states the contract: "Carries no acquire fence (`-1`): the display AHB is
  written synchronously before it is handed to the present layer."
- Preview call sites: `anw/src/app/preview.rs:763-772` (frame present) and
  `anw/src/app/preview.rs:1057-1069` (idle repaint, `lease: None`).
- The AHB itself is allocated with plain `AHardwareBuffer_allocate`
  (`cam-rust/cam-native-android/src/ahb.rs:375-386`, usage
  `CPU_READ|CPU_WRITE|GPU_FRAMEBUFFER|GPU_SAMPLED_IMAGE`,
  `slot.rs:726-743`). The CPU window is locked with `fence = -1`
  (`slot.rs:636`, `slot.rs:756-762`) and unlocked with a **null** fence
  out-param (`slot.rs:628`, `slot.rs:666`, `slot.rs:138`) — so no gralloc
  fence is ever created, waited on, or captured on the output path either.
- This absence was already documented (as a camera-side correctness gap) in
  `docs/isp/20261220-unified-zero-copy-api-design.md:460` and
  `docs/isp/20261219-zero-copy-architecture.md:121` ("nobody waits
  `AhbBinding.fences.acquire` today"); on the **output** side it is benign
  because of the ordering contract below, but it means **SF never waits on any
  GPU fence to scan the buffer out**.

**Consequence for the freeze:** the ~10 s SF release-callback delay cannot be
caused by an acquire-fence wait — SF receives "ready immediately". Whatever
held SF's release back, it was not our acquire fence.

The ordering contract that makes `-1` safe today: the worker waits for the
pack's GPU completion **before** the frame (with its lease) travels to the
preview — `engine.flush_pending_display()` immediately after `process()`
(`anw/src/pipeline_runner/worker.rs:1750-1757`, `worker.rs:1953-1962`), which
drains every pending pack of that engine (`cam-rust/cam-burn/src/pipeline/exec.rs:779-785`
→ `ahb_image.rs:738-753`). SF therefore only ever receives an AHB whose write
was already waited on. **The whole GPU→compositor synchronization story rests
on that one host-side wait completing promptly — which is exactly what the
freeze broke.**

### 1.2 The AHB VkImage import in the vendored stack: no fences of its own

Device creation (vendored `cubecl-wgpu`, the two AHB patches):

- `vendor/cubecl-wgpu/src/backend/vulkan/features.rs:98-104` — pushes
  `VK_ANDROID_external_memory_android_hardware_buffer` onto the device
  extension list when the driver advertises it.
- `vendor/cubecl-wgpu/src/backend/wgsl.rs:78-180` — `request_vulkan_device_with_ahb`
  builds the `VkDevice` itself (wgpu-hal `required_device_extensions` + the AHB
  extension, `wgsl.rs:95-106`), on the first COMPUTE queue family
  (`wgsl.rs:108-119`), and wraps it through `device_from_raw` +
  `create_device_from_hal` (`wgsl.rs:141-173`). Any failure falls back to
  wgpu's normal `request_device` (`wgsl.rs:40-64`).

Image import (`cam-rust/cam-burn/src/ahb_image.rs:1150-1319`,
`import_ahb_texture`):

- Extension entry points probed first (`ahb_image.rs:1170-1181`);
  `vkGetAndroidHardwareBufferPropertiesANDROID` → AHB memory-type bits
  (`ahb_image.rs:1187-1190`).
- `VkImage` `R8G8B8A8_UNORM`, `OPTIMAL` tiling, usage
  `SAMPLED | COLOR_ATTACHMENT | TRANSFER_SRC`, initial layout
  `COLOR_ATTACHMENT_OPTIMAL`, with `ExternalMemoryImageCreateInfo` /
  `ANDROID_HARDWARE_BUFFER` handle type (`ahb_image.rs:1192-1218`).
- Memory: image requirements ∩ AHB-provided types, DEVICE_LOCAL preferred
  (`ahb_image.rs:1224-1247`); dedicated allocation
  (`MemoryDedicatedAllocateInfo`) + `ImportAndroidHardwareBufferInfoANDROID`
  (`ahb_image.rs:1249-1263`); `vkBindImageMemory` (`ahb_image.rs:1264`).
- Wrapped into wgpu via `texture_from_raw` with
  `TextureMemory::Dedicated(memory)` + `create_texture_from_hal`
  (`ahb_image.rs:1280-1317`).

**No `VkFence`, no semaphore, no timeline object is created for the image or
its memory anywhere in softisp code.** The only completion signal for a write
to this image is wgpu's internal per-submission tracking (next section). The
buffer-shaped counterpart (`wgpu_ahb.rs:60+`, used by the BLOB/data-buffer
path) imports via the same AHB extension, or via the AHB's dma-buf fd
(`AHardwareBuffer_getNativeHandle`, `wgpu_ahb.rs:31-49`) +
`VK_EXT_external_memory_dma_buf` when the AHB extension is absent
(`wgpu_ahb.rs:86-110`). Note the comment at `wgpu_ahb.rs:76-79` claims "Mesa
Turnip has dma_buf, not AHB" — see §5 open question 1 (it contradicts the
device gate passing, or identifies the active ICD).

**Which ICD handles the import is a deployment question, not a code one:**
`vulkan_loader/softisp_vulkan_loader.cpp` is a passthrough wrapper — tier 1
Mesa loader + ICD json (`:116-140`, `:240-321`), tier 2 HMI HAL candidates
(app-private Turnip → Freedreno → built-in Adreno, `:433-534`), tier 3 system
loader (`:92-109`). It has **no WSI/swapchain translation**
(`docs/guides/SOFTISP_VULKAN_LOADER.md:122-128`) — fine here, because the
engine device is compute/AHB-only (presentation goes through
`ASurfaceControl`, not a Vulkan swapchain). Its capability report logs
`bda/ahb/dma_buf/external_fd` per driver (`softisp_vulkan_loader.cpp:146-206`);
the recorded example is built-in Adreno 618: `bda=yes ahb=yes dma_buf=no`
(`SOFTISP_VULKAN_LOADER.md:108-110`). The loader is packaged per-variant by
`anw/build.rs:64-142` (the Turnip variant stages the real Mesa HAL as
`libsoftisp_vulkan_turnip.so`, `anw/build.rs:194-202`). **The freeze run's
active ICD is not recorded in the repo** — open question 1.

### 1.3 The IntWordPack write path: an unbounded host wait on a wgpu-internal fence

- `IntWordPack::submit` (`ahb_image.rs:551-657`): one fullscreen-triangle
  render pass into the imported AHB image view; `queue.submit` returns a
  `wgpu::SubmissionIndex` (`ahb_image.rs:654-656`). The `dims` uniform is
  re-uploaded only on extent change (`ahb_image.rs:600-608`).
- The deferred wait (`ahb_image.rs:678-688`, `PackSubmission::wait`):
  `device.poll(PollType::Wait { submission_index: Some(idx), timeout: None })`
  — **an unbounded blocking host wait**, attributed to `pack_wait_ms`
  (`ahb_image.rs:686`; semantics: `cam-rust/cam-burn/src/telemetry.rs:528-541`).
- Pending bookkeeping: `PendingPack` = keep-alive tensor + submission
  (`ahb_image.rs:693-699`); `MAX_PENDING = 2` (`ahb_image.rs:704`);
  `flush_pending` waits all (`ahb_image.rs:738-753`);
  `flush_if_backpressured` waits the oldest at ≥2 (`ahb_image.rs:757-779`);
  `completion()` hands a `PackCompletion` to a consumer
  (`ahb_image.rs:783-792`, `1104-1123`) — **but no anw code calls
  `display_completion()`** (grep-verified absence in `anw/`); the worker's
  per-frame `flush_pending_display()` (`worker.rs:1757`, `worker.rs:1962`) is
  the only wait in production. So every frame's worker blocks on **all** of
  its engine's outstanding packs before its `Done` travels.
- What the wait actually waits on (wgpu 30.0.2):
  - wgpu-core `device_poll` → `maintain`
    (`wgpu-core-30.0.2/src/device/resource.rs:793-905`): the device's
    `snatchable_lock` **read guard is held across the whole maintain,
    including the wait** (`resource.rs:797`); the wait itself is
    `self.raw().wait(self.fence.as_ref(), target_submission_index, timeout)`
    (`resource.rs:877-879`); `command_indices.read()` follows (`resource.rs:902`).
  - One fence per wgpu device; each `queue.submit` signals it with an
    ascending value (`wgpu-hal-30.0.2/src/vulkan/mod.rs:1373-1377`,
    `:1444`).
  - `wait` = `vkWaitSemaphores` on a timeline semaphore (or
    `vkWaitForFences` on the FencePool variant) with `timeout: None` →
    `u64::MAX`, i.e. **indefinite** (`wgpu-hal-30.0.2/src/vulkan/device.rs:2581-2593`,
    `:3045-3110`).
  - **Relay semaphores serialize every submission on the queue on the GPU:**
    submission *k* waits on submission *k-1*'s signal semaphore before it
    begins execution (`wgpu-hal-30.0.2/src/vulkan/mod.rs:576-645`,
    `RelaySemaphores`). One submission whose GPU execution stalls therefore
    delays the completion fence of **every later submission on the shared
    queue** — including a pack that is itself fast.
- The device is shared: both ping-pong `BurnEngine`s use one process-wide
  `WGPU_SETUP` (`cam-rust/cam-burn/src/engine.rs:304-314`) — one `VkQueue` for
  both workers + cubecl's server thread + the rectifier. This matches the
  device-log reading ("2 workers sharing one in-order queue",
  `20261231-intwordpack-render-pass.md:85`).

**Where a ~10 s delay can originate** (the wait is real; the question is what
made it long):

1. **GPU-side:** the pack submission's GPU execution — or anything ahead of it
   in the relay chain on the shared queue — stalled ~9.8 s. The AHB image is
   gralloc memory the compositor also references (it was presented two slots
   ago in the ring); a driver that serializes GPU writes against the
   display/compositor hold (or an external-image write path that blocks) would
   produce exactly this.
2. **Host-side:** the wait blocked on a wgpu-core lock (`snatchable_lock` read
   at `resource.rs:797`, or `command_indices` at `resource.rs:902`) held by
   another submitter whose `vkQueueSubmit` blocked in the driver —
   `command_indices.write()` is held across the submit driver call
   (`wgpu-core-30.0.2/src/device/queue.rs:1600`). **This failure mode is
   demonstrated on this exact device**: the 2026-12-19 audit observed
   `device.poll(Wait { timeout: 500 ms })` "does not honor its timeout … it
   blocks before the timed wait, on locks held by the inference submission
   path" (`20261219-postprocess-stall-diagnosis.md:226-230`, and its wgpu
   source audit at `:155-195`).
3. **Not** fence-fd bookkeeping, the render pass itself (gate passed:
   `decode_image_ms` 4.5-25 ms steady state), the 250 ms release-fence drain
   (`slot.rs:1025`), or worker errors (freeze diagnosis §"What is NOT the
   cause").

### 1.4 The present handoff: what SF gets, and why its release can be ~10 s late

- `present()` (`android.rs:371-462`): acquire fd `-1` (§1.1); the release
  context is registered **before** any failure check (`android.rs:378-381`) so
  the lease always completes exactly once; `setBufferWithRelease` +
  `txn_apply` + `txn_delete` (`android.rs:424-448`). Runs on the preview/UI
  thread (`render_once` path, `preview.rs:652-786`).
- The release callback fires on **whatever thread the compositor calls it
  from** (framework binder thread): trampoline `buffer_released`
  (`slot.rs:572-578`) → `BufferRelease::complete` (`slot.rs:510-558`): stores
  the release fence fd into the slot lease (`slot.rs:537`), clears the lease
  (`slot.rs:551`), `notify_all`. The worker's `wait_free` then drains that fd
  with a **250 ms cap** (`RELEASE_FENCE_TIMEOUT_MS`, `slot.rs:1025`,
  `drain_release_fence` `slot.rs:1034-1054`) before reusing the slot — on cap
  expiry it logs "reusing the slot early" and proceeds (**a tearing window**:
  the GPU can write a buffer whose gralloc release fence has not signaled).
- Why SF could hold a buffer ~10 s with the screen on and the app foreground:
  - **Not** an acquire-fence wait (`-1`, §1.1).
  - **Standard BufferQueue semantics:** the most recently latched buffer stays
    latched (and is released) only when it is *replaced* (or the layer is
    hidden). During the freeze no new present occurs, so the pre-freeze buffer
    is never replaced → its release callback is late **by construction**. The
    ~10 s release delay is therefore most consistent with being *downstream*
    of the freeze, not its cause. (The freeze diagnosis' fence-211/212 fd
    choreography — "212 stored, then 211 arrived late" — cannot be fully
    reconstructed from static code; it needs the raw log + systrace. Open
    question 5.)
  - The `repaint_last` path re-presents the same AHB when idle, and is gated
    because "replaying the same transaction on every event-loop turn floods
    [SF's] queue and can block the presenter for seconds"
    (`preview.rs:1041-1046`) — a second, known SF-queue interaction on this
    path.
- Turnip staging does not change *which* driver handles the import at runtime
  beyond the loader's selection order (§1.2): the loader is a passthrough; the
  selected ICD (staged Turnip or vendor Adreno) performs the AHB import, the
  render pass, and the fence signaling. **The A/B lever is
  `SOFTISP_VULKAN_DRIVER` / `SOFTISP_VULKAN_PLATFORM`** (`SOFTISP_VULKAN_LOADER.md:71-102`).

### 1.5 The freeze mechanism, restated with the audit's corrections

The freeze diagnosis' chain stands, with one correction: the stuck wait is a
**GPU-completion fence wait on the shared wgpu queue** (§1.3), not an
acquire-fence wait (§1.1). Corrected chain:

1. A pack submission made ~5.3 s did not complete until ~15.1 s
   (`pack_wait_ms=9.830`). Its completion is wgpu's device-fence signal for
   that submission index — delayed either by a GPU-side stall in the relay
   chain (§1.3 item 1) or by a host-side wgpu-core lock block (§1.3 item 2).
2. The frame holding seq N blocked in `flush_pending_display` → never finished
   → `ReorderQueue::pop` (exact-next-seq, `anw/src/pipeline_runner/reorder.rs:39-43`)
   blocked; completed frames N+1, N+2 sat in `pending` **holding their AHB
   slot leases**.
3. Both workers starved in `wait_ready` (`worker.rs:1588-1597`);
   `wait_free` hit `WAIT_FREE_DEADLINE = 10 s` (`slot.rs:1015`);
   `retire()` force-cleared the lease and closed the pending fence
   (`slot.rs:389-403`) — the escape that unblocked everything.
4. SF's late release callback (~15.21 s) then hit the "overwrote a pending
   fence" path (`slot.rs:537-548`) — consistent with the latched-buffer
    semantics of §1.4 (late release = consequence of the freeze), with the fd
    choreography still to be confirmed against the raw log.

---

## 2. Ranked root-cause hypotheses for the ~9.8 s fence

### H1 (most probable): GPU/driver-side stall on the shared in-order queue, with the AHB external-image write path the prime suspect

**Evidence:**
- The pack wait is a genuine GPU fence wait (§1.3); the fence took 9.8 s.
- The relay-semaphore chain serializes all submissions on the one shared queue
  (`wgpu-hal mod.rs:576-645`): a single stalled submission (the pack itself,
  or anything ahead of it) delays every later fence — the whole pipeline's
  completion signals ride on it.
- The novel element in this run vs. every previous green run is the AHB
  `VkImage` write: gralloc memory imported into the engine's device
  (§1.2) that the compositor also references via `ASurfaceControl`. A driver
  that serializes GPU writes against the buffer's display hold — or a Turnip
  external-image path with implicit sync — would stall the render pass.
- The log correlation fits one event with downstream effects: the pack fence
  and SF's release both went ~10 s late and both resolved within ~50 ms of
  each other (~15.1-15.2 s) — a single stall/unstall, not two independent
  delays.
- This device's GPU stack has a documented history of multi-second wedges
  around submit/present interactions (`20261219-postprocess-stall-diagnosis.md`
  — `vkQueuePresentKHR` blocking the shared device; the unbounded
  `device.poll` family).

**Weakness:** not directly distinguishable from H2 with current telemetry
(both produce an identical `pack_wait_ms`).

### H2 (plausible): host-side wgpu-core lock block during the wait

**Evidence:**
- Demonstrated precedent on this device: `device.poll(Wait)` blocked on locks
  held by the inference submission path, ignoring even a 500 ms timeout
  (`20261219-postprocess-stall-diagnosis.md:226-230`); `command_indices.write()`
  is held across the submit driver call (`wgpu-core queue.rs:1600`);
  `maintain` holds the `snatchable_lock` read across the wait
  (`wgpu-core resource.rs:797`).
- Two workers + cubecl server + rectifier submit concurrently to one device;
  one wedged `vkQueueSubmit` (Turnip driver) would block every other submitter
  **and** every `device.poll` on those locks — including the pack wait, which
  would then block on the lock rather than on the GPU.
- Explains the all-at-once recovery (~15.1-15.2 s): the lock holder unblocks,
  everyone proceeds.

**Weakness:** the 2026-12-19 wedge involved the Vulkan swapchain path
(`vkQueuePresentKHR`), which is retired in the current configuration (AHB
present is framework-side, no Vulkan swapchain on the device) — the remaining
lock holders would have to be plain submits, which are normally fast.

### H3 (unlikely as primary cause): SF-side hold as an independent stall source

**Evidence against:** acquire fd is `-1` (§1.1) — SF waits on nothing to
acquire; the release-callback lateness is explained as downstream of the
freeze (§1.4, BufferQueue latch semantics).
**Residual relevance:** the 250 ms release-fence drain cap (`slot.rs:1025`)
permits slot reuse while SF's release fence is still unsignaled — a real
contention window (GPU writes a buffer the display may still hold) that could
*feed* H1 on a driver that serializes such writes. It is a correctness/tearing
risk today regardless of the freeze.

### The single most decisive confirming experiment

**Perfetto/systrace with GPU (Adreno/kgsl) + sync-fence tracking during a
reproduction run** (user-owned device action):

- A GPU submission visibly executing (or a sync fence waiting) for ~9.8 s
  around the stall → **H1** (and the trace shows *which* submission and
  whether it waits on a compositor/display fence).
- GPU idle / queue empty while `pack_wait_ms` accumulates, and the worker
  thread blocked in `vkWaitSemaphores`/lock (thread state in the trace) →
  **H2**.

Supporting experiments (cheaper, run alongside):

1. **ICD A/B** (user-owned): `SOFTISP_VULKAN_DRIVER=/vendor/lib64/hw/vulkan.adreno.so`
   (vendor Adreno; `ahb=yes` per `SOFTISP_VULKAN_LOADER.md:108-110`) vs the
   staged Turnip HAL. Freeze present on both → stack-level (H2 or
   driver-independent); only on one → driver-specific (sharpens H1).
2. **Stall watchdog** (small code change, stage 1 below): a marker-gated
   watchdog thread that calls `device.poll(PollType::Poll)` (non-waiting)
   every ~500 ms during a stall and logs its latency + `QueueEmpty` status.
   A `Poll` that also blocks ⇒ lock block (H2); a `Poll` that returns fast
   with work in flight ⇒ GPU busy (H1). This discriminates H1/H2 from inside
   the app, no trace tooling needed.
3. **Raw-log reconstruction** of the 211/212 release-fence choreography
   (open question 5) — confirms or refutes the §1.4 downstream reading.

---

## 3. Native AHB support — design options, ranked

The user directive has two parts: (a) fix the freeze's root cause in the
vendored/wgpu stack if needed, (b) end-state "true zero-copy" — the graph's
display output landing in the AHB with native fence handling, no separate
blit if achievable.

### Option A — Fix the wait lifecycle; keep the render-pass blit (RECOMMENDED FIRST)

**What changes:**
- `cam-rust/cam-burn/src/ahb_image.rs`: bound the deferred waits —
  `PackSubmission::wait` (`:678-688`) and `PackCompletion::wait` (`:1111-1123`)
  get a timeout (start: 500 ms, matching the `bounded_poll` precedent
  `6673c189` / `20261219-postprocess-stall-diagnosis.md:64-74`; marker-tunable)
  instead of `timeout: None`. On expiry: log once per episode with the
  submission index + engine tag; **keep the pending entry** (the keep-alive
  tensor must outlive the still-in-flight pass — dropping it would let
  cubecl's pool recycle the source allocation mid-read); the backpressure
  valve retries later, bounded by `MAX_PENDING`.
- `anw/src/pipeline_runner/worker.rs:1757/1962`: `flush_pending_display()`
  reports whether every wait completed in bound; on failure the frame is not
  presented via AHB (lease released, `Done.ahb` dropped) — the preview keeps
  showing the last good frame via `repaint_last` (`preview.rs:1035-1069`), so
  a stalled pack costs one frame, never a tear and never the pipeline.
- Marker-gated stall watchdog (§2 experiment 2) in the same change.
- Pairs with W1 (reorder-queue resync, `reorder.rs:39-43`) — already PENDING
  and independent — so even a wait that outlives the bound cannot freeze the
  preview.

**Risk:** low. Worst case a frame is dropped on timeout (better than a frozen
preview). No vendored change. Memory safety preserved by keeping the pending
entry on timeout.
**GPL:** no vendored code touched.
**Effect on the freeze:** converts an 8-10 s pipeline-killing stall into a
bounded, logged, single-frame loss — *if* the underlying GPU/driver stall is
real, it still happens (the preview stays live but may skip frames); the
watchdog + timeout logs are what finally attribute H1 vs H2 on-device.
**Effect on zero-copy:** none (unchanged).

### Option B — AHB-backed output tensor (the "true zero-copy" end-state)

Two sub-shapes; only B1 is feasible.

**B1 — image-shaped AHB with dual usage; the graph's final display block
writes packed words directly into AHB memory.**

- The display slot's AHB gains `GPU_DATA_BUFFER` alongside
  `GPU_FRAMEBUFFER | GPU_SAMPLED_IMAGE` (today deliberately absent:
  `slot.rs:731-742`; the image slot gates the storage-buffer path off at
  `worker.rs:1628-1660`). The same memory is then importable as **both** a
  `VkImage` (present/SF view) and a `VkBuffer` (GPU write target).
- The write target becomes an AHB-backed `wgpu::Buffer` — the import recipe
  already exists in-repo (`wgpu_ahb.rs:60+`; the vendored README documents
  `Buffer::from_raw_managed` + `create_buffer_from_hal`,
  `README.softisp.md:16-19`) — and the graph's last display block writes the
  BGRA words into it. **No pack render pass, no second pass over the frame:
  the graph's output lands in the AHB.**
- Colour: words are BGRA; the AHB image interprets bytes as `R8G8B8A8` →
  B/R swap unless the existing calibration marker is used
  (`softisp-display-format=rgba`, `20261231-intwordpack-render-pass.md:51-56`)
  or the final block swizzles (the pattern-aware-shader follow-up,
  `intwordpack-render-pass.md:94-96`). B1 + the rgba marker is correct
  colour with zero shader work.
- Fences: unchanged contract — write completion via the wgpu submission,
  present after the (now much shorter) wait; acquire stays `-1` (see the C
  analysis for why a real GPU→SF fd is not achievable here).

**What it takes (the honest cost):**
1. **Device gate (blocking):** gralloc must accept `GPU_DATA_BUFFER` on an
   image-shaped `R8G8B8A8` AHB on this device. The usage-matrix probe already
   exists for exactly this question (`anw/src/ahb_output_probe.rs:13-20,
   72-110`; marker `SOFTISP_AHB_OUTPUT_PROBE`) — its device result is open
   question 3. (Known negative precedent: gralloc rejects `GPU_DATA_BUFFER`
   for private RAW16, `ahb_output_probe.rs:18-20`.)
2. **Burn/cubecl API gap (the real work):** Burn tensors own their storage via
   cubecl's memory pool; there is no today API "make this graph output tensor
   live in *that* external buffer". Options: (a) a vendored cubecl-wgpu
   extension exposing AHB-buffer-backed storage + a Burn-side output-binding
   API (deep, touches graph compilation); (b) register the AHB buffer with
   cubecl's pool as a pre-made allocation (hacky — the pool assumes ownership
   and frees what it allocated; `vendor/cubecl-wgpu/src/compute/mem_manager.rs`);
   (c) **stop short**: keep the existing one-pass pack (today's
   `wgpu_pack.rs` compute pass, or the IntWordPack render pass) but with the
   Option-A bounded waits — this is *not* "true zero-copy" (one extra
   read+write pass over ~5 MB/frame remains) but it is 90% of the benefit at
   10% of the risk. The design recommendation is (c) now, (a) only if the
   device evidence justifies the vendored surgery.
3. **Vendored surface:** `vendor/cubecl-wgpu` is MIT OR Apache-2.0
   (`vendor/cubecl-wgpu/Cargo.toml:32`) — GPL-compatible per AGENTS.md §4;
   the patch-plus-README pattern (`README.softisp.md`) is established.

**Risk:** medium-high for the full B1(a) (vendored + Burn API + gralloc
dependency); low for B1(c).
**Effect on the freeze:** if H1's stall is specific to the *pack submission*
(relay-chain/external-image interaction), removing the pack submission
removes the stall site. If H1's stall is "any GPU write to AHB memory", B1
inherits it — evidence first (§2 experiments).
**Effect on zero-copy:** full (B1a/b) or near-full (B1c).

**B2 — graph display output as an image tensor backed by the AHB `VkImage`:
rejected.** Burn/cubecl emit compute outputs into storage buffers; there is no
mechanism to back a graph output tensor with an arbitrary `VkImage`, and
adding one is far beyond a vendored patch.

### Option C — keep the render-pass blit but with "native, correctly-signaling fences"

**C1 — hand SF a real acquire fence fd derived from GPU write completion:
not achievable on this stack; documented so it is not re-litigated.**
- The fd SF consumes must be a sync fence fd (gralloc/sync-framework domain).
  Vulkan `VkFence`/`VkSemaphore` objects are **not exportable as fds** — there
  is no `vkGetFenceFdKHR`; the standard fd-capable path is gralloc
  (`AHardwareBuffer_lock/unlock`), and the engine's Vulkan write is invisible
  to the AHB API (the slot unlocks with a null fence out-param, §1.1 — there
  is no gralloc operation whose completion the GPU write feeds).
- The completion signal that *does* exist is wgpu's internal submission fence
  (timeline semaphore, §1.3) — host-side only, no fd, and it lives in
  wgpu-hal, which is not vendored (vendoring wgpu-hal to expose it would not
  conjure an fd anyway).
- **Conclusion:** `-1` + "wait the write completion before present" (the
  current contract, §1.1) *is* the correct fence handling for this stack. The
  fix is making that wait prompt and bounded (Option A), not adding a fence.

**C2 — own the pack submission in raw Vulkan with a custom fence, export via
`AHardwareBuffer_unlock`'s fence: rejected.** The gralloc fence from unlock
says nothing about a Vulkan write's completion (the AHB API never sees the
write) — it would be a fake acquire fence, strictly worse than `-1` (it
implies a guarantee that does not exist).

**C3 — vendor wgpu-hal to bridge timeline semaphore → fd: rejected.** No such
bridge exists in Vulkan semantics (§C1).

### Ranking

1. **Option A** — land first: it is the mitigation *and* the H1/H2
   discriminator; independently landable; hermetic-testable.
2. **Option B1(c)** — the bounded, single-pass write path with the existing
   import recipe; the pragmatic zero-copy ceiling without Burn API surgery.
3. **Option B1(a/b)** — the true-zero-copy end-state, gated on device
   evidence (gralloc dual usage, H1/H2 discrimination, ICD decision).
4. **Option C** — rejected with reasons (this document is the record).

---

## 4. Recommended patch plan (staged, each independently landable + gated)

### Stage 1 — bounded pack wait + stall watchdog + ICD logging (cam-burn; small)

- `ahb_image.rs`: bounded waits (§3 Option A) + timeout logs + marker-gated
  watchdog thread (`device.poll(PollType::Poll)` latency/`QueueEmpty` logger
  during stalls) + one-shot startup INFO line with the active adapter
  (`wgpu::AdapterInfo` device/driver fields — answers "which ICD" from the app
  log without logcat).
- `worker.rs:1757/1962` + `exec.rs:779-785`: flush returns completion status;
  worker drops the AHB handoff on timeout (lease released; `repaint_last`
  covers the screen).
- **Gate:** `cargo fmt --all -- --check`; `cargo clippy -p cam-burn
  --features wgpu,burn-runtime-graph --lib -D warnings`; `cargo test -p
  cam-burn --features wgpu,burn-runtime-graph --lib` (hermetic; the bounded
  wait's timeout path gets a unit test with a fake/instant timeout if
  feasible, else the logic is factored into a testable helper); anw lib tests
  for the worker handoff change.
- **Device A/B (user-owned):** normal run + `SOFTISP_VULKAN_DRIVER` override
  runs; read `pack_wait_ms` distribution, timeout logs, watchdog lines, and
  the adapter line from `/sdcard/download/softisp-app.log`.

### Stage 2 — W1 reorder-queue resync (anw; hermetic; independent of stage 1)

- Per the freeze diagnosis W1 spec: gap resync when `next` is missing but
  `pending` is non-empty beyond ~300 ms (advance to lowest available seq, log
  once); hermetic tests (gap arrival, resync, no-resync-while-fresh);
  `WAIT_FREE_DEADLINE` review deferred until after resync lands (ring-depth
  interaction must be reasoned through first — tearing risk on a slot SF
  legitimately reads).
- **Gate:** anw lib tests + one device run (freeze reproduction attempt with
  resync armed: preview must stay live through a stuck fence).

### Stage 3 — device evidence run (mostly user-owned; no/minimal code)

- Perfetto/systrace with GPU counters during a reproducing run (§2 decisive
  experiment).
- ICD A/B matrix: staged Turnip vs vendor Adreno (`ahb=yes`) vs
  `SOFTISP_VULKAN_PLATFORM=system`.
- `SOFTISP_AHB_OUTPUT_PROBE` marker run → gralloc dual-usage matrix answer
  (B1 gate).
- Raw-log/systrace reconstruction of the 211/212 release choreography
  (open question 5).
- **Output:** this document's §2/§5 updated with findings; B1 go/no-go.

### Stage 4 — B1 implementation (vendored + cam-burn; gated on stages 1-3)

- Only if: gralloc accepts the dual usage (stage 3) AND the evidence shows a
  fixable mechanism (or B1 sidesteps it).
- Sequence: vendored cubecl-wgpu AHB-buffer import exposure (README recipe) →
  Burn/cubecl external-output binding (or the B1(c) one-pass variant) →
  display-slot usage change (`slot.rs:731-742`) + worker gate removal
  (`worker.rs:1628-1660`) → colour calibration decision (rgba marker vs
  pattern-aware final block) → device gate.
- **Gate per sub-step:** the §3 CI gate matrix (fmt/clippy/tests per touched
  crate) + `--all-targets` for type changes rippling across crates
  (AGENTS.md §1.10) + device gate (user-owned).

---

## 5. Open questions needing device evidence

1. **Which ICD was active in the freeze run** — staged Mesa Turnip HAL or
   vendor Adreno? The loader prints `[softisp-vulkan] ... ready: ...` to
   stderr (`softisp_vulkan_loader.cpp:312, 406`) and `SOFTISP_VULKAN_PROBE=1`
   reports `bda/ahb/dma_buf` per device (`:146-206`); neither is captured in
   the repo's docs for this run. Also resolves the stale-looking comment at
   `wgpu_ahb.rs:76-79` ("Mesa Turnip has dma_buf, not AHB") vs the gate
   passing on-device.
2. **H1 vs H2** — GPU stall vs host lock block (§2 decisive experiment +
   watchdog). Everything downstream (B1 viability, whether vendoring anything
   helps at all) depends on this.
3. **Does gralloc accept `GPU_DATA_BUFFER` on an image-shaped `R8G8B8A8` AHB
   on this device?** (B1 blocking gate; usage-matrix probe exists.)
4. **Does the freeze reproduce on the vendor Adreno ICD?** (ICD A/B;
   `ahb=yes` there per `SOFTISP_VULKAN_LOADER.md:108-110`.)
5. **The 211/212 release-fence choreography** — exact ordering of SF release
   callbacks vs presents vs the retire, from the raw log + systrace
   BufferQueue events; confirms or refutes the §1.4 "late release =
   downstream of freeze" reading.
6. **Does the 250 ms release-fence drain cap ever fire** ("release fence ...
   not signaled within 250ms", `slot.rs:1042-1045`)? If yes, the H3→H1
   contention window is real on this device.
7. **Does the stage-1 bounded wait keep the preview live** under the same
   conditions that froze it (user observation on the next device run)?
8. **Turnip's AHB write-path semantics** — whether it serializes GPU writes
   against the compositor hold (the mechanism behind H1) requires
   driver-level tracing (drm/sync frameworks); deep-dive only if stage 3
   points there.

## 6. Discovered follow-ups (reported to parent; ROADMAP is parent-owned)

1. `wgpu_ahb.rs:76-79` comment ("Mesa Turnip has dma_buf, not AHB") conflicts
   with the device gate passing — verify the active ICD and correct or confirm
   the comment (folds into open question 1).
2. `PackCompletion` / `display_completion()` (`ahb_image.rs:783-792`,
   `exec.rs:792-800`, `engine.rs:1879-1882`) has **no consumer in anw** — the
   consumer-side acquire-point wait the deferred design intended was never
   wired; the worker's per-frame flush is the only wait. Wire it (the
   presenter thread waits at its acquire point) or retire the API.
3. `wgpu_pack.rs:132-136` (`PackPipeline::pack`, the BLOB/data-buffer path)
   has the same unbounded `timeout: None` wait — give it the stage-1 bounded
   treatment when that path is live again (it is gated off for image slots,
   `worker.rs:1628-1660`).
4. `diagnose_pack` (`ahb_image.rs:1390-1393`) and the `ahb_probe.rs` submits
   also wait with `timeout: None` (trace/probe-only paths — same bounded
   treatment for consistency).
5. The AHB unlock fence out-param is null everywhere on the output path
   (`slot.rs:138, 628, 666`) — gralloc release fences are never captured. If
   a real acquire fd ever becomes needed (it cannot come from Vulkan, §3 C1),
   this is the only place it could come from; record the decision.
6. `repaint_last`'s SF-queue-flood gate (`preview.rs:1041-1046`) — the same
   "SF queue contention" family as the freeze; worth a look while stage 3
   traces are running.