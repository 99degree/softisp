# Shim Freedreno launch stops before MNN sessions

## Symptom

After installing shim APK `559e4545f7adac402a77d3e6b93dfadb`, the 20:25 launch
loads all nine staged libraries from `/sdcard/download`, forwards
`android_main`, selects `mnn_vulkan_a`, and reaches ONNX→MNN conversion at
331 ms. The app log then stops at:

- `ONNX [tid=ThreadId(1)]: 25608 bytes for MNN conversion`
- `chain contains fused isp.* ops — forcing fp32 tensor storage ...`
- `preserve_input_type: false, optimize_level: 1`

No `[stats] frames processed`, `MNN engine loaded`, tombstone, Rust panic, or
`SIGSEGV` line follows. The process is gone within ~30 s. There is no
`libadreno_utils.so`, `dlopen failed`, invalid `vkGetInstanceProcAddr`, or
unresolved `vkCreateFence` line, so the Freedreno dependency fix is holding.

## Evidence

- Fresh session at 12:25 UTC from `/sdcard/download/softisp-app.log`, 25,377
  bytes. MD5s in the log match the nine pushed libraries.
- `ps -A` shows no `com.softisp.camera` process afterward.
- `logcat -b crash` and `/data/tombstones` are empty; Android's low-memory
  killer or a native abort outside Termux's log visibility is not captured
  there.
- `cam-rust/cam-isp/src/mnnengine.rs` sets `self.fp16_storage = false` when a
  fused `isp.*` chain is present, but still passes `self.pool_size.max(1)` (four
  by default) to `SessionPool::new`.
- `docs/isp/ISP_FUSION_VERIFICATION.md` records that a 2592×1940 pipeline fits
  in fp16 but OOMs in fp32, and recommends a pool of one session with fused
  fp32. `history.md` records an earlier four-session fp32 death mid-frame.

## Root cause

The Freedreno HAL chain is no longer the failing component. The fused profile
now selects fp32 storage for correctness, but keeps four full-resolution Vulkan
sessions. Each session allocates the whole graph; at 1940×2592 that exhausts
device memory during session creation, so the process disappears before any
frame can be processed.

## Fix applied

`MnnEngine::build` now tracks whether the chain contains a fused `isp.*` op.
When it does, the session pool is capped to one regardless of the configured
pool size, and the cap is logged as
`fused fp32 chain — capping MNN session pool from 4 to 1`. This keeps the fp32
correctness fix while respecting the single-session memory budget recorded in
`ISP_FUSION_VERIFICATION.md`.

`./build-test-libs.sh --core-only` rebuilt the core with MD5
`6c0d49e97a2b23fae3a0135aab1624cf`, and `./push-test-libs.sh` restaged all
nine libraries into `/sdcard/download`. The shim APK itself is unchanged
(`559e4545f7adac402a77d3e6b93dfadb`), so relaunching the installed APK is
enough.

## Result of the 20:44 and 21:55 relaunches

The new core ran and logged
`fused fp32 chain — capping MNN session pool from 4 to 1` at 396 ms (356 ms on
the 21:55 relaunch), confirming the fix is present on device. The Freedreno
dependency chain again loaded cleanly. However the log still stopped before
`MNN model input type` and `MNN engine loaded`, with no frame stats.

That stop point is significant: `MNN model input type` is logged only after
`MnnInterpreterSafe::create_session` returns. The pool cap was computed before
that probe session and passed only to `SessionPool::new` afterwards, so it never
affected the failing allocation. The first Vulkan session was created only to
discover the frame tensor, then dropped; with `Session_Memory_Cache` that
redundant graph could still consume memory before the real session existed.

## Fix applied (this change)

Removed the probe session. Added `mnn_model_inputs_from_buffer` (C++ using
MNN's flatbuffer headers from `schema/current`) exposed via `mnn_sys`, and
`MnnInterpreterSafe::model_inputs_from_buffer_bytes` in Rust. `MnnEngine::build`
now parses `OpType_Input` entries (name, ndim, dims, dtype/bits) directly from
the serialized MNN model, derives `InputMode`/`expected_input_elements`, then
creates the session pool once. This avoids allocating any Vulkan session during
input introspection.

## On-device result after removing the probe session

The installed shim loaded the new core (`libsoftisp.so` md5
`07d9feb8431049169f3211582c3d2a8c`) in three launches (14:39, 15:30:26 and
15:30:29 UTC). Each launch now gets past input discovery:

- `fused fp32 chain — capping MNN session pool from 4 to 1`
- `MNN model input type: code=0, bits=32 mode=RawInt ndim=4 dims=[1, 1, 1940, 1296] expected_elems=2514240`
- `MNN model inputs: 47 total (1 frame + 46 extras)`

The log still ends there, before `MNN engine loaded ... 1 sessions`, and the
process is gone. Therefore the throwaway probe session was the first allocation
problem but **not the final one**.

The instrumented launch (15:56/15:57 UTC, core md5
`9d01d3572fe6c393cd71e8a7b6c33891`) confirms the exact failure point:

- `MNN creating session pool: requested=4, used=1, fp16=false, backend=Vulkan`
- `SessionPool: creating session 1 of 1 (backend=Vulkan, fp16=false)`
- no `SessionPool: session 1 of 1 created`, no `... failed to allocate: <last_error>`

So `mnn_session_create` does not return a clean nullptr; the process dies inside
the MNN Vulkan `createSession` call. No tombstone or logcat crash record is
available from Termux.

The first side-file run (two launches at 16:10 UTC, core md5
`3091df455f56713f6e6c197862dee8b2`) ruled out the plugin layer:

- Vulkan runtime creator was non-null before and after `ensure_vulkan_loaded`
- `bare dlopen OK` succeeded; memory before `createSession` was ~17.8 GB VmSize
  and ~160 MB VmRSS
- `mnn_session_create: calling createSession type=7 precision=1 threads=4 mode=11`
  is the last line; no `createSession returned` follows

The wrapper now splits `MNN::Interpreter::createRuntime({config})` from
`net->createSession(config, runtime)` and temporarily captures stdout/stderr into
the side file around both calls. This distinguishes Vulkan runtime creation
(device/instance/fuse registration) from `Schedule`/`Session::prepare`, and keeps
MNN's own `[MNN-ISP-SESSION]`/`MNN_ERROR` output when the process dies. All of
this is debug-only and compiles out of release builds.

`shim-debug.sh verify` also mismatched because it derived expected MD5s from
`cam-rust/lib/arm64-v8a`, which `build-apk.sh` refreshes with unretuned MNN
copies. The pushed files in `/sdcard/download` were correct; the verifier now
uses a manifest written by `push-test-libs.sh`.

## Verification notes

`cargo test -p cam-isp --lib --features rectifier` crashed in
`gpu_probe::tests::test_probe_is_cached_and_stable`: that default-path test calls
the Vulkan probe, which SIGSEGVs in Termux's host process because the loader
directory contains Android `.so` files. Per `AGENTS.md` GPU-only tests must not
run in the default hermetic path, so the test is marked `#[ignore]` and remains
available explicitly with `--ignored`.

The split-runtime launch (core md5 `b7503d4e9004f299416716f876614c24`, two
launches at 17:17 UTC) narrows it further:

- `Interpreter::createRuntime({config})` returns successfully: one Vulkan
  backend (`type=7`) plus a CPU fallback runtime
- `net->createSession(config, runtime)` is entered and emits the custom
  `[MNN-ISP-SESSION]` inventory: `tensorNumber=0`, `oplists=168`, and five
  fused ops (`isp.unpack32_blc_normal_cfa`, `isp.demosaic_ccm`, `isp.tone`,
  `isp.ee`, `isp.display_uint32_bgra`)
- no `createSession returned` line follows, so Vulkan device/runtime creation
  is not the failure; the death is in scheduling/preparing the fused graph

To avoid requiring a full APK relaunch for every experiment, there is now an
ignored integration test at
`cam-rust/cam-isp/tests/test_fused_vulkan_session.rs`. It builds the same FUSED
graph the app uses (2592×1940, bayer pattern 2, `rotate_mode=3`, PackedRgb,
opset 21), converts it in-process, checks flatbuffer input discovery, then runs
the Vulkan session **and a full frame** in a child process. The frame follows
the existing dummy-AHB pattern from `test_mnn_engine.rs`: a null `AhbBinding`
is fed as `ProcessParams::input_ahb`, import fails safely, the engine falls
back to host upload, and `prepare` → `run_prepared` → `finish` must still
produce pixels. The child process contains any native death so `cargo test`
reports a normal failure with the appended `mnn-create-diag.log` lines instead
of taking down the test harness.

Run the non-Vulkan part:

```bash
cargo test -p cam-isp --test test_fused_vulkan_session --features mnn \
  fused_model_inputs_are_discovered_without_a_session -- --nocapture
```

Run the isolated Vulkan pipeline check (requires staged Freedreno libs):

```bash
LD_LIBRARY_PATH="$PWD/cam-rust/lib/arm64-v8a:$PWD/cam-rust/lib/aarch64-v8a" \
  cargo test -p cam-isp --test test_fused_vulkan_session --features mnn \
  -- --ignored --nocapture --test-threads=1 fused_fp32_vulkan_pipeline
```

Result: the child reaches the same `oplists=168` inventory as the app, prints
`createSession returned ...`, and processes a full dummy-AHB frame to a
non-empty output. The isolated process peaks around 12 GB VmSize / 77 MB VmRSS,
versus 17.8 GB / 160+ MB in the app. Holding 1 GB of touched host pages in the
child (`SOFTISP_FUSED_SESSION_PRESSURE_MB=1000`) also passes, so plain host RSS
is not the trigger either. The remaining difference is app-side state — camera/
AHB buffers, the second engine, or accumulated Vulkan mappings — not the graph
or converter.

An explicit Vulkan-probe run with the staged libs now passes:

```bash
LD_LIBRARY_PATH="$PWD/cam-rust/lib/arm64-v8a:$PWD/cam-rust/lib/aarch64-v8a" \
  cargo test -p cam-isp --lib --features mnn \
  gpu_probe::tests::test_probe_is_cached_and_stable -- --ignored --nocapture
```

It logs `[softisp-vulkan] HAL ready via HMI: libvulkan_freedreno.so id=vulkan`,
so the loader path itself is healthy. The earlier SIGSEGV was caused by running
the probe in the default multi-test process, not by Freedreno.

Caveat: the host test binary links `libMNN_Vulkan.so` from `aarch64-v8a`, which
carries `NEEDED libvulkan.so` and therefore resolves the already-loaded system
Adreno loader at startup. `SOFTISP_VULKAN_DRIVER` and a test-local
`libvulkan.so -> libsoftisp_vulkan.so` symlink cannot override that; `LD_PRELOAD`
crashes the Termux `cargo` process before the test starts.

To exercise the app's loader chain, copy the `aarch64-v8a` `libMNN_Vulkan.so`
into a staged directory and rewrite its `NEEDED libvulkan.so` entry to
`libsoftisp_vulkan.so` with `patchelf --replace-needed`, then put that directory
first on `LD_LIBRARY_PATH` alongside symlinks to the `arm64-v8a` runtime libs.
The FUSED pipeline child still passes with this patched chain: it emits
`createSession returned`, accepts the dummy AHB, and produces a non-empty frame;
no Adreno driver logs appear in `logcat`. So even the app-equivalent Freedreno
loader does not reproduce the death without camera-side state.

## Real-AHB pipeline test and next diagnostic step

The Termux `libandroid.so` stub does not export `AHardwareBuffer_*`, which is
why the earlier AHB fixture could not link. Adding `/system/lib64` to the
linker search path fixes it without changing the crate:

```bash
RUSTFLAGS="-L native=/system/lib64" \
  cargo test -p cam-isp --test test_ahb_rebind_glue --features mnn --no-run
```

`cam-rust/cam-isp/tests/test_fused_vulkan_real_ahb.rs` uses that pattern. It
allocates eight real 2592x1940 RAW16 `AHardwareBuffer`s with camera usage
(`CPU_RW | GPU_SAMPLED_IMAGE`), holds them across the entire FUSED Vulkan
session creation, binds one as `ProcessParams::input_ahb`, and runs
`prepare` → `run_prepared` → `finish` plus a healthy follow-up frame. The
session runs in a child so a native death is a normal test failure.

```bash
RUSTFLAGS="-L native=/system/lib64" \
LD_LIBRARY_PATH="$PWD/.tmp/freedreno-test-libs:$PWD/cam-rust/lib/arm64-v8a:$PWD/cam-rust/lib/aarch64-v8a" \
  cargo test -p cam-isp --test test_fused_vulkan_real_ahb --features mnn \
  -- --ignored --nocapture --test-threads=1 fused_vulkan_real_ahb_pipeline
```

Result: 2 passed, 0 failed. `createSession returned ...`, the real AHB is
accepted, and 5028480 output bytes are produced. So a live reader-sized AHB
set alone still does not reproduce the app death.

No current unit test reproduces the exact app death; the remaining difference
is genuinely app-only (camera capture session actively streaming, Android
window/surface, or the second engine).

## First on-device diagnostic launch

The first manual relaunch with these diagnostics confirmed the failure is a
real native `SIGSEGV`: the app log ends with `FATAL native signal 11` immediately
after `SessionPool: creating session 1 of 1`, and the diag tail again stops
after the five `[VulkanFuse] ACCEPT` lines. `backtrace_symbols_fd` captured only
the handler frames (the memfd-loaded core prints `(+0x0)` because the linker
cannot compute a module offset). The resource snapshot showed
`VmSize=17726972 kB VmRSS=152620 kB fds=162` at `engine A build start`, with the
diag recording `VmRSS=164724 kB` just before `createSession` — no runaway growth.

`anw/src/crashlog.rs` now installs handlers for
`SIGSEGV`/`SIGABRT`/`SIGBUS`/`SIGILL`/`SIGFPE` that append the signal, a
symbolised backtrace, and (new) the faulting `pc`, `sp`, `si_addr` plus a copy
of `/proc/self/maps` to the same log, then re-raise so Android still sees the
crash. The memfd mapping addresses in that dump make it possible to turn the
fault PC into a library-relative offset for `addr2line`.

`anw/src/app.rs` logs paired `VmSize`/`VmRSS`/fd snapshots before and after
each engine build (`build resources [engine A build start|done]` and B). The
real-AHB child now also builds and exercises a second engine, matching the
app's ping-pong construction; it still passes.

## Ready-to-launch state and post-launch triage

Debug core staged at `/sdcard/download/libsoftisp.so` md5
`b6cda4c894bb06a93fcae60d9963d4c4`; self-contained APK at
`target/debug/apk/softisp-camera.apk`. Launch from the launcher (Termux `am
start` is blocked by Android's background-activity restriction).

After the launch crashes, read:

```bash
grep -E 'FATAL (native signal|pc=|sp=|fault=)' /sdcard/download/softisp-app.log | tail -8
grep -E 'softisp_libsoftisp|libMNN_Vulkan|libvulkan_freedreno|libMNN.so' \
  /sdcard/download/softisp-app.log | tail -20
tail -40 /sdcard/download/mnn-create-diag.log
```

For the module owning the fault PC, subtract the mapping start address from
`FATAL pc=` and resolve with `addr2line -f -C -e` against the matching
unstripped library under `target/aarch64-linux-android/debug/` or
`cam-rust/lib/arm64-v8a/`. Only then choose the fix; no speculative behavior
change has been made.

Second diagnostic launch result: `FATAL pc=0x0`, `fault=0x0`, with a valid SP.
That is the signature of a call through a null function pointer, not a bad
memory operand. The maps dump shows both the memfd Freedreno HAL and the
platform `/system/lib64/libvulkan.so` mapped, but the generated loader selects
Freedreno because `ro.hardware.vulkan=adreno`. The handler now also records
`lr` (x30) and `fp` (x29): on AArch64 a `blr` to a null pointer leaves LR
pointing at the call site, which resolves the caller even when PC itself is
zero. The next launch supplied it: `lr=0x7ae81ade14`, inside
`/memfd:softisp_libMNN_Vulkan.so` (`r-xp` base `0x7ae816b000`, file offset
`0x202000`; the executable LOAD segment has a `0x4000` vaddr/offset delta).
The virtual address is therefore `0x248e14`, the return site of
`bl vkCreateFence@plt` in `MNN::VulkanDevice::createFence`
(`VulkanDevice.cpp:447`). With PC=0 that is a call through a null Vulkan
function pointer.

The generated loader's `resolve()` returns null for every non-global entry
while its `g_instance` is null. MNN can reach the loader wrappers without a
prior `vkCreateInstance` (the platform `/system/lib64/libvulkan.so` is also
mapped and handles part of the Vulkan traffic), so the first command lookup —
`vkCreateFence` — went through null. The loader now adopts the live handle
every wrapper passes into `resolve()` when `g_instance` is still null, logs
`[softisp-vulkan] adopted instance via <name>`, and uses it for GIPA lookups.
`vulkan_loader/softisp_vulkan_loader.cpp` was regenerated from
`scripts/gen_vulkan_loader.py`, not hand edited.

## Current state: session creation fixed, runtime failover

With the retained instance the app now gets much further: both sessions call
`createSession returned`, `MNN engine loaded (29020 bytes, backend=Vulkan, 1
sessions, 46 extra inputs)` appears, and 130 frames are processed. The new
failure is a runtime stall: every frame logs
`input AHB rebind failed: rc=-6 ... AHB import failed for 'raw_frame'`, so the
session falls back to host upload. Because the pointer is never accepted,
`run_prepared()` retries the release/re-acquire cycle on every frame, the
camera reader's buffers are held longer, and `media_ndk_capture` plus
`input_stage` grow from ~500 ms to ~79 s while `mnn_inference` stays ~100 ms.
No tombstone or native signal appears; this is resource starvation, not the
old SIGSEGV.

Fail-safe changes:
- `MnnEngine` caches a failed AHB import in `ahb_import_available`. After the
  first `rc=-6` (or an undersized AHB) it stops rebinding entirely and keeps a
  stable host-upload path, with one diagnostic warning instead of one per
  frame. `-7` (tensor left without device memory) remains fatal as before.
- The fused dummy-AHB child test now runs a second frame with another unusable
  AHB to prove the failover keeps producing pixels.
- `anw/src/app.rs` logs `build resources [frame N]` every 100 frames and only
  logs the window pointer/geometry when it actually changes, so memory growth
  and frame-level errors are visible in the diagnostic file.

The camera AHB itself still needs a real import fix (the gralloc buffer's usage
does not satisfy MNN's Vulkan `VkBuffer` import on this device); the fail-over
is deliberately the safe, bounded path until that is addressed.

The next launch confirmed the fail-over: only two `disabling AHB import`
warnings (one per engine), frame times stayed near 520 ms through frame 95,
and `build resources [frame 100]` showed `VmRSS=675292 kB`, `fds=187`. That
memory is mostly one-time allocation, not a per-frame leak: each engine grows
its output buffer pool to 20,113,920 f32 (80 MB) × 3 buffers = 240 MB, so two
engines account for ~480 MB of the 675 MB. Each engine has a single worker with
at most one frame in flight, so the pool is now created with one buffer,
cutting ~320 MB.

The shim-APK launch after that change showed `bufpool grow: 1 buffers -> ...
76.7 MB` twice and `build resources [frame 100]: VmRSS=349856 kB` — a ~325 MB
reduction, with frame time still ~520 ms. The camera nevertheless reported
`ERROR_CAMERA_DEVICE` (error 4) at ~15 s. With ~190 ms of host staging per
frame, the three-slot image reader leaves the producer no headroom, so
`MAX_IMAGES` was raised from 3 to 6 (~30 MB of extra RAW16 buffers) to absorb
that jitter. The black preview is a separate output/presentation issue: raw
capture stats are non-zero while the stats scan reads an empty AHB window.

## Hermetic coverage for the runtime fixes

The camera error and surface stall themselves need real hardware, but the
parts this project controls are now covered by unit tests:

- `cam-rust/cam-isp/src/mnn_buffer/mod.rs`:
  `test_single_buffer_engine_pool_is_reused` runs 1000 acquire/release frames
  against a one-buffer pool and asserts no second buffer or reallocation ever
  appears.
- `cam-rust/cam-isp/tests/test_fused_vulkan_session.rs`: the fused dummy-AHB
  child now runs 31 consecutive unusable-AHB frames and asserts every one
  produces pixels, covering the one-shot AHB import failover.
- `anw/src/camera.rs`: `reader_has_headroom_for_host_staging` pins
  `MAX_IMAGES >= 6`.

`cargo test -p softisp-anw --lib` needs
`RUSTFLAGS="-L native=/system/lib64"` on Termux because the Termux
`libandroid.so` stub lacks the MediaNDK symbols. With that flag: 52 passed,
1 ignored. `cargo test -p cam-isp --lib --features rectifier` reports 862
passed, and the ignored fused Vulkan pipeline test passes with 2/0.

The black-screen log revealed a regression: `ASurfaceControl_createFromWindow`
is missing, so AHB presentation falls back to CPU blit, but the presentation
policy was handing the blit an empty slice. The policy now distinguishes the
AHB-present path (no CPU pixels) from the CPU-blit fallback (real pixels after
re-locking the AHB). `cpu_blit_presentation_uses_real_pixels` and
`ahb_presentation_never_reads_pixels_on_the_cpu` cover both branches; 56
`softisp-anw` tests pass.

A second black-screen cause turned up in the next launch. `[stats]` still
reported `rgb mean [0,0,0]` with `present` well under budget while raw
captures were healthy, which means the presenter read a buffer nothing wrote.
Two defects combined:

- `pipeline_runner` attached the worker's AHB view to every MNN result, even
  when the engine had returned the frame in host memory (`zero_copy` false).
  The presenter then read an AHB that MNN never filled.
- `mnnengine` returned `data_out = Vec::new()` on the zero-copy path even when
  the AHB binding was unusable and MNN had written the frame into the caller's
  host-mapped buffer, so the host copy did not exist either.

The frame now carries an explicit `OutputHome` (`Ahb` / `CallerBuffer` /
`PoolBuffer`); only `Ahb` leaves `data` empty, `CallerBuffer` copies the
result out, and the runner claims the AHB handle only for `Ahb`. The presenter
prefers a non-empty host buffer and uses the AHB only for a true zero-copy
frame. The worker also drops its AHB slot once output AHB is disabled, so a
late surface probe cannot leave MNN writing into a mapping nobody presents.
A black preview now logs its source and both buffer lengths
(`presented frame is black: source=… host=…B ahb=…B display=…`), and a black
GPU-written AHB logs `black AHB output` instead of failing silently.

Coverage: `output_home_keeps_pixels_where_mnn_wrote_them` (engine),
`host_pixels_are_never_shadowed_by_an_ahb_handle` and
`only_a_true_zero_copy_frame_presents_from_the_ahb` (presenter policy). The
fused Vulkan child still passes with 2/0, `softisp-anw` has 59 passing tests,
and `cam-isp --features rectifier` stays at 862.

That first loader fix was insufficient: the next launch logged
`adopted instance via vkCreateFence` followed by
`unresolved vkCreateFence`, and crashed at the same `vkCreateFence` call.
The handle wrappers pass to `resolve()` is a `VkDevice`, which Freedreno's
GIPA will not accept for a non-global entrypoint. The retained-instances fix
goes further: `vkDestroyInstance` no longer clears `g_instance` (MNN destroys
probe instances before session creation), and `resolve()` retries GIPA with a
null instance when the retained one does not resolve the name. Both changes
came from the generator and were regenerated.

### AHB API availability must fail loudly

The device run that still showed a black preview also logged, at WARN level,

```
Path B AHB display unavailable, falling back to CPU blit: missing symbol
ASurfaceControl_createFromWindow
```

and the pipeline had already switched AHB output on. That ordering is the
problem: the engines are built (and AHB output enabled) before the presenter is
probed, so a device without the Path B API lets MNN write frames into an AHB
that nothing can present. On the screen that is indistinguishable from a black
frame, and the only trace was a soft warning.

Now:

- `ahb_display::probe()` runs before `Preview::new`, i.e. before any engine or
  worker exists. A missing API is logged at ERROR with **every** absent symbol
  named, and `force_host_output()` is called immediately so output AHB is off
  from the first frame.
- `SurfaceControlLoader::open()` resolves all six entry points before failing.
  Previously it returned on the first miss, so a device that predates
  `ASurfaceControl` looked like it lacked exactly one symbol.
- Creating the control can still fail (null window, driver quirk); that is also
  an ERROR and also forces host output, instead of `warn!` + `.ok()`.
- `AHardwareBuffer_*` availability (API < 26) is now reported at ERROR with the
  required API level, not WARN.

Coverage: `every_missing_ahb_symbol_is_named`,
`a_complete_device_reports_no_missing_symbols` (symbol collection),
`a_platform_without_the_ahb_api_disables_output` (API gate). `softisp-anw` is at
62 passing tests; both default and `--all-features` clippy are clean.

### Black preview: locate the zero before touching the graph

The black-frame report separated buffer loss from shader output: the device
logs `alpha_max=255 first=[ff000000 …]`, i.e. `isp.display_uint32_bgra` ran and
packed opaque words, so the RGB planes reaching it were already zero. The host
fused test returns non-black RGB with the same graph and nearly the same
params, so the remaining suspects are (a) an empty upload buffer, (b) the fused
demosaic+CCM coefficients never reaching the session, and (c) a tone parameter
that zeroes the frame.

Three one-shot probes now answer that on the next launch, without another
guess-and-rebuild cycle:

- `input probe: mode=… WxH buf=…B samples=… min=… max=… mean=… first=[…]`
  samples the upload buffer before MNN runs. Healthy camera counts (min 67,
  max 814) prove the staging copy, the AHB slot and the split lanes are fine.
- `fused CCM probe: w0=[…] ccm0=[…] wb=[…] bias=[…] tone_stage=… contrast=…
  brightness=… gamma=… white=… input_scale=…` logs the exact 3x4 matrix the
  engine folds and writes into `DEMOSAICCCMBLOCK/W`.
- `fused CCM sink missing: …` fires instead when the converted session has no
  `DEMOSAICCCMBLOCK/W` tensor, which is the failure that leaves the Conv at its
  converted (zero) weights.

All three are `AtomicBool`-gated so a 70 ms/frame run pays nothing after the
first frame.

The device answered the first two, and both are healthy:

```
input probe: mode=RawInt 2592x1940 buf=10056960B samples=5028480
             min=71 max=418 mean=181.8 first=[0056 004a 0059 004a]
fused CCM probe: w0=[0.0000,0.0000,1.0000,0.0000] ccm0=[1.0000,0.0000,0.0000]
                 wb=[1.000,1.000,1.000,1.000] bias=[0.000,0.000,0.000]
                 tone_stage=true contrast=1.200 brightness=0.050 gamma=2.200
                 white=1023.0 input_scale=1.0
```

So the upload buffer carries real sensor counts, and the folded CCM row that
reaches the fused Conv is non-zero. The zero therefore happens *inside* the
graph, between the unpack head and the display.

A fourth probe samples the intermediate tensors after the first inference —
`DemosaicCcmBlock/frame`, `ToneBlock/frame`, `RotateBlock/frame` — and reports
`min`/`max`/`mean`/`nonfinite` for each. `Interpreter::getSessionOutput`
resolves intermediate session tensors, not just declared outputs, which the
host fused test confirms:

```
stage probe DemosaicCcmBlock/frame: n=3771360 min=0.0000 max=0.1867 mean=0.0700 nonfinite=0
stage probe ToneBlock/frame:        n=3771360 min=0.0000 max=0.5607 mean=0.2960 nonfinite=0
stage probe RotateBlock/frame:      n=3771360 min=0.0000 max=1.3000 mean=0.4959 nonfinite=0
FUSED RGB: min=0 max=255 mean=153.6
```

The host run reaches the display with signal, so a device line of
`min=0 max=0` names the first stage that loses the frame instead of leaving the
display shader as the suspect.

### The zero is the camera AHB, not the shader chain

The stage probe named the first stage that loses the frame, and it is the very
first one after the input:

```
stage probe DemosaicCcmBlock/frame: n=3771360 min=0.0000 max=0.0000 mean=0.0000
stage probe ToneBlock/frame:        n=3771360 min=0.0000 max=0.0000 mean=0.0000
stage probe RotateBlock/frame:      n=3771360 min=0.0000 max=0.0000 mean=0.0000
```

The same graph, same params, same shader library on the host gives
`0.1867 / 0.5607 / 1.3000` for those three tensors. The upload buffer is
healthy on the device too (`min=70 max=431 mean=190.2`), so the graph is simply
not reading it.

It is reading something else. Both run helpers gate the upload on one field:

```cpp
if (in_tensor->buffer().flags != MNN_MEMORY_AHARDWAREBUFFER) {
    in_tensor->copyFromHostTensor(host_in);
}
```

`pipeline_runner` rebinds the camera's AHardwareBuffer onto the frame input for
every capture, and `run_prepared` already warns that its acquire fence is not
waited ("staged inference must not consume it until P2b lands"). The GPU
therefore reads the imported buffer while the camera/ISP may still be filling
it, while the CPU copy the reader took — the one the probe and `[capture]`
stats sample — is complete. That is the whole black preview: a healthy host
frame that never reaches the graph.

A one-shot line makes the binding visible:

```
input binding: flags=0x… ahb_backed=… frame_ahb=… bound_ahb=… ahb_import_available=… host_buf=…B
```

The host fused test reports `flags=0x0 ahb_backed=false` and produces colour;
that is the upload path the device has to take.

The camera AHB input is now opt-in: `SOFTISP_INPUT_AHB=1` (or
`/sdcard/download/softisp-input-ahb-on`) re-enables the import, the existing
`_OFF` switch and file always win, and the default is the host upload that the
fused test proves. `input_ahb_disabled()` carries the rule and
`camera_ahb_input_is_opt_in` pins it.

## The direct Vulkan path (2026-12-02)

### 1. The loader crashed because it adopted a bogus instance

`scripts/gen_vulkan_loader.py` emitted every wrapper with

```cpp
static Fn fn = resolve(reinterpret_cast<VkInstance>(<first Vk handle>), "<name>");
```

For `vkCreateInstance` that first handle is `pCreateInfo`, `resolve()` adopted it
as the global instance, and the HAL GIPA was then called with that pointer. The
freedreno GIPA dereferences the instance, so the process died *inside*
`vkCreateInstance`, right after printing `adopted instance via vkCreateInstance`.

The generator now resolves global commands (`vkCreateInstance`,
`vkEnumerateInstance*`, `vkGetInstanceProcAddr`) with `VK_NULL_HANDLE` and never
adopts their argument. Each wrapper also re-resolves a cached null entry point
and reports `no entry point for <name>` instead of jumping to a null pointer.
`SOFTISP_VK_TRACE=1` prints every resolution, which is how the crash was located.

### 2. AHB import crashes the driver; dma_buf import works

With the loader fixed, context creation, device creation and pipeline creation
all succeed. The next crash is inside the driver:

```
[crash] libvulkan_freedreno.so +0xac027c
```

`0xac01e4 + 0x98` is `vk_common_GetAndroidHardwareBufferPropertiesANDROID`. This
Mesa/freedreno build exposes the entry point but faults for any buffer, so
neither `VkImportAndroidHardwareBufferInfoANDROID` nor the AHB image path can be
used. The same import works through the gralloc fd:

```
cargo test -p cam-isp --test test_direct_vulkan_ahb --features direct_vulkan \
  -- --ignored --nocapture raw16_words_to_bgra_ahb_via_dma_buf_import
```

(with `RUSTFLAGS="-L native=/system/lib64"`, `LD_LIBRARY_PATH=<loader dir>`,
and `cam-isp`'s feature `direct_vulkan`, which the test name above selects as
`cam-isp/direct_vulkan` when built through `softisp-anw`)

produces non-black BGRA words on the device. `dv_run_ahb_fd` imports both
buffers with `VK_EXT_external_memory_dma_buf` (`vkGetMemoryFdPropertiesKHR` +
`VkImportMemoryFdInfoKHR`), and `DirectVulkanEngine::process` uses it whenever
the device reports dma_buf support.

AHB import is now opt-in (`SOFTISP_DV_ALLOW_AHB_IMPORT=1`). Without the switch
`run_ahb`/`run_ahb_image` fail loudly with `AHB import is off` instead of taking
the process down; `raw16_words_to_bgra_ahb_via_vulkan_buffer` asserts that
refusal. `dv_supports_dma_buf_external_memory` no longer requires the AHB
properties entry point, because the fd path never calls it.

### 3. The direct path has to hand its AHB to the presenter

Engine-level proof is not enough. On this device the probe in `app.rs` finds no
`ASurfaceControl_*`, so `force_host_output()` runs; and `pipeline_runner`
attaches the output slot to `Done::ahb`. With no output AHB the direct engine
drops every frame; with the output AHB kept and `ahb: None` the presenter would
blank-present an empty `data`. The direct arm of the worker already sends
`Done::ahb`. Both halves are wired:

- `disable_ahb_output_after_presenter_failure()` keeps AHB output on for a
  direct-Vulkan build. `engine_needs_ahb_output()` is `cfg!(all(feature =
  "direct_vulkan", not(feature = "burn")))`, matching `ENGINE_NAME`, because
  the direct engine has no host-pixel path at all. The CPU blit then reads the
  slot's mapping, which is already behind a waited Vulkan fence.
- `ahb_display::available()` records whether `probe()` found a presenter, and
  the direct slot is a graphics `R8G8B8A8_UNORM` slot only when it did; on the
  CPU-blit path it is a linear BLOB slot, because tiling would corrupt the
  mapping read.

### Build for a device test

```bash
DIRECT_VULKAN=1 DIRECT_ONLY=1 ./build-test-libs.sh --core-only   # or with MNN
./push-test-libs.sh
# user force-stop + tap icon; then:
./shim-debug.sh verify
```

`DIRECT_ONLY=1` builds `softisp-anw` without its `mnn` feature; `ENGINE_NAME`
selects `direct_vulkan` because `direct_vulkan` wins over `mnn`.
(`cam-ipa` still turns on `cam-isp/mnn`, so the MNN runtime libs remain
DT_NEEDED; only the engine choice changes.)
