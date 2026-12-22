# DirectVulkan `input_stage` ~305 ms per frame - what it actually is

Read-only investigation of `master` (2b6ccc3a) and the device log
`.tmp/softisp-app.log` (run 15:30-15:31, DirectVulkan, FUSED, 2592x1940 in,
970x1296 out, two workers). No builds, no code changes.

Representative line (log:1072):

```
frame took 665.9 ms (media_ndk_capture 35.3 / input_stage 324.6 /
prepare 0.0 / inference 305.0 / post 0.0 / present 1.0 ms)
```

## 0. Verdict

`input_stage` is **not** camera work, a CPU copy, or GPU work. It is the
worker blocking in `AhbOutputSlot::wait_ready()` on the **output-AHB lease
held by the compositor** (the display layer), i.e. presenter backpressure.
The lease is normally released when the *next* buffer is latched by
SurfaceFlinger, so the wait is roughly one present interval (~330 ms) minus
capture+present - exactly the ~305 ms observed.

That wait is pipelining slack, not the throughput limit. The worker period is
~650 ms (two workers, one frame logged every ~330 ms), so
`period = capture + stage + inference + present ≈ 2 x inference` and
throughput ≈ `1 / inference`. The real cost is the **~305 ms inference**, and
the GPU is essentially saturated (2 x 305 ms of inference per ~660 ms).

The DV input path also adds avoidable per-frame work inside `inference`: the
failed direct AHB-image import is retried every frame (no negative cache) and
the regulation ladder is a second full submit + fence wait per frame.

## 1. What `input_stage` measures

`t_stage_ns` is measured by the worker, not the engine:

* `stage_t0 = Instant::now()` - `anw/src/pipeline_runner/worker.rs:1165`
* DV path (`ahb_native && mnn.is_none()`): `stage_ns = stage_t0.elapsed()`
  right *before* `engine.process(&params)` - `worker.rs:1688-1690`
* put into `Done.t_stage_ns` - `worker.rs:1708`
* printed as `input_stage` - `anw/src/app/preview.rs:805-826`

Explicitly outside the bracket:

* camera mutex + `cam.next_frame()` - `capture_t0` at `worker.rs:1048`,
  `capture_ns` at `worker.rs:1110` (printed as `media_ndk_capture`);
* the engine itself - `inference` is `DirectVulkanEngine::process`'s own
  wall time (`cam-rust/cam-vulkan/src/engine.rs:237` -> `:382`,
  `inference_duration_ns`), which includes both the input import/ladder and
  the ISP dispatch.

Inside the bracket, for this DV configuration, only four things happen:

1. `config.params(...)` - cheap struct fill, `anw/src/pipeline.rs:62-80`;
2. input binding: `params.input_ahb = AhbBinding::new(...)` - no CPU lock for
   DV (`burn_active` is false, `worker.rs:1474-1486`);
3. `slot.wait_ready(&stop, !presenter_in_flight)` - `worker.rs:1526-1534`
   (blocking: `presenter_in_flight` is false without burn-wgpu), then
   `slot.mark_busy()` - `worker.rs:1554`;
4. `slot.begin_gpu_window(...)` - `worker.rs:1668-1680`.

Nothing here is a pixel copy or a GPU dispatch.

## 2. Why it is the lease wait, not the other three

* The wait is bounded by the presenter: `AhbOutputSlot::wait_free` sleeps on a
  condvar until the lease owner clears it (`anw/src/ahb_output.rs:1002-1033`,
  `SlotLease::wait_timeout` `:496-514`), with a 250 ms release-fence drain cap
  (`:1076`, `:1085-1109`).
* The preview takes the lease and, on the AHB display path, hands it to the
  compositor's release callback instead of releasing it after the blit:
  `preview.rs:730-746` (`view.release_context(lease)` ->
  `present_ahb_raw`), `ahb_display.rs:344-357`. Only when the lease is not
  handed off is it released immediately (`preview.rs:762-765`).
* The startup line `presenter uses CPU blit` (log:1045-1046) is stale: it is
  printed at 400 ms, before the window event creates the AHB layer
  (`anw/src/app/activity.rs:314-325`, which also sets `ahb_present = true`),
  and is only emitted when `ahb_wanted` changes (`worker.rs:930-946`). No
  `AHB display presenter failed` line exists, so Path B is live afterwards.
* The first frame has `input_stage 0.0` and `inference 529.2` (log:1069): the
  slot was freshly created and free, and the inference paid the one-time
  image/pipeline setup. From the second frame on the slot is always leased
  when the worker comes back to it.
* Arithmetic: consecutive `[loop]` lines are ~330 ms apart (1171, 1526, 1850,
  2168 ...), i.e. worker period ~650 ms. Release at the next present gives
  `stage ≈ P/2 - capture - present ≈ 330 - 40 - 1 ≈ 289-325` - the observed
  range. `stage + inference + capture + present ≈ P`.
* Same conclusion reached twice before on this code: the 2026-11-28 DV
  latency analysis (`docs/isp/20261128-direct-vulkan-latency-analysis.md:40-46`,
  "`media_ndk_capture`/`input_stage` inflated numbers ... mostly the
  output-slot `wait_free()` blocked on the presenter") and the Burn/GPU study
  (`docs/performance/20261222-gpu-busy-vs-cpu-wait.md:162-169`, DV run with
  `input_stage` 953 ms). The Burn number (0.3-1.6 ms) differs because Burn's
  worker presents through its own surface presenter (`done.presented = true`),
  so the AHB branch is skipped and the lease is released immediately
  (`preview.rs:701-710`, `:762-765`).
* Corroborating edge case: at shutdown the worker logged
  `output AHB still leased by the presenter; this frame uses the host decode`
  (log:1196) - the only time the slot was still busy when checked
  (`worker.rs:1540-1548`).

`begin_gpu_window` (`worker.rs:1669` -> `ahb_output.rs:924-941`) is the only
other possible blocker; it is a CPU unlock and cannot consume 305 ms
consistently (ranked #2 below because it is not separately timed).

## 3. The DV input path (per frame)

* Rung 1 (direct sampled AHB image) is tried **every frame** and fails on this
  driver: `create_sampled_ahb_image` (`direct_vulkan.cpp:1285-1361`) is called
  from `get_input_image` (`:1923-1944`), whose cache only stores *successes*
  (`:1932`). A failure is never cached, so every frame redoes
  `vkGetAndroidHardwareBufferPropertiesANDROID` plus a failing import before
  falling into the ladder. This is CPU work inside `inference`.
* The ladder re-runs per frame (`regulate_input_image`, `:1854-1919`): the
  camera AHB ring's contents change every frame, so the pack must rerun; only
  the buffer import (`get_ahb_buffer`, `:742-762`) and the pack target
  (`ensure_regulated_image`, `:1404-1466`) are reused (documented at
  `:562-567`).
* The rung **order** is sticky since f683d604: `ctx->regulated_rung` puts the
  last successful rung first (`:1874-1884`).
* Each pack is its own command buffer, submit and **full fence wait**
  (`begin_regulation_commands`/`end_regulation_commands`, `:1486-1507`),
  followed by a second submit + fence wait for the ISP pass
  (`submit_isp_image`, `:2171-2223`). Two synchronous GPU round trips per
  frame per worker, on one shared GPU.
* Rung 4 is a real CPU lock/copy (`record_cpu_pack`, `:1739-1840`):
  `AHardwareBuffer_lock(CPU_READ_OFTEN, -1)` (blocks on the camera producer
  fence), a 2592x1940x2 B ~10 MB row copy, then an upload. Whether it is the
  active rung cannot be told from this log.
* **Why no rung lines appear:** the ladder logs with `fprintf(stderr, ...)`
  (`:1298-1303`, `:1343-1346`, `log_regulated_rung` `:1842-1850`), and
  `log_regulated_rung` prints each rung only once. The app log is written by
  the Rust `FileLogger` (`anw/src/crashlog.rs:800-828`); nothing redirects
  stderr into it (no `dup2`/`freopen` in `anw/src`), so the lines only reach
  logcat. `slot_debug` lease lines are also gated on `SOFTISP_VERBOSE`
  (`ahb_output.rs:176-180`), which was off (`verbose=off`, log:1040).

## 4. Telemetry that would pin it down

1. Sub-brackets inside `worker.rs:1165-1689`, logged per frame at INFO for a
   short A/B: `wait_ready`, `begin_gpu_window`, `params`. (The existing
   `measure_point` helper is `#[cfg(feature = "mnn")]` only - `worker.rs:36-59`
   - so the DV build has no measure points at all.)
2. C++ side: log the chosen rung and elapsed ms with `log::info` (or
   `__android_log_print`) instead of `fprintf(stderr)`, and time each of
   `get_input_image` (incl. the failed direct import), the pack fence wait and
   `submit_isp_image` separately. Expose `regulated_rung` through
   `dv_profile_summary`/a stats getter so the app log names the active rung.
3. Run once with `SOFTISP_VERBOSE` to get the `ahb-output` lease/fence lines
   with the present cadence (`buffer released, fence_fd=...`).
4. A/B with an output-slot ring of 2-3 slots per worker (or with the surface
   presenter): if `input_stage` collapses to ~0 and the frame period stays
   ~2 x inference, the lease-slack attribution is proven.

## 5. Ranked likely causes

| # | Cause | Evidence | Confidence |
|---|-------|----------|------------|
| 1 | Output-AHB lease held by the compositor; release follows the next present | `worker.rs:1526-1534`, `preview.rs:730-746`, stage ≈ P/2 - capture - present, first frame stage 0 | High |
| 2 | `AHardwareBuffer_unlock` in `begin_gpu_window` blocked behind the display/compositor read of the same buffer | `ahb_output.rs:924-941`, `:732-753`; not separately timed | Low |
| 3 | Overlap mis-attribution: the ~305 ms inference includes waiting behind the peer worker on the shared GPU queue | `engine.rs:237-382` (process wall), two synchronous submits per frame (`direct_vulkan.cpp:1497-1507`, `:2221-2223`) | Medium (affects inference, not stage) |
| 4 | Ladder per-frame overhead: failed rung-1 retry + extra fence round trip (+ possibly rung 4 CPU copy) | `direct_vulkan.cpp:1923-1944`, `:1854-1919`, `:1739-1840` | Medium for inference |

## 6. Recommended fix

1. **Measure first** (§4.1-4.2): one sub-bracket patch settles #1 vs #2 and
   names the rung. Without it the 305 ms cannot be split further.
2. **Latency, not fps:** ring the output AHB slots (2-3 per worker) so a
   worker is not serialized with the compositor's release, and/or present
   through the surface path as Burn does. This removes ~305 ms of per-frame
   latency but barely moves throughput while the GPU is the limit.
3. **Throughput:** cut GPU work in `inference` - the fused ISP pass is the
   bulk. On the input side, cache the rung-1 failure (skip the per-frame
   import attempt once the driver has refused it) and merge the pack and ISP
   into one command buffer so the frame pays one fence round trip instead of
   two. If rung 4 is active, moving it to rung 2/3 removes the per-frame
   ~10 MB CPU copy.
