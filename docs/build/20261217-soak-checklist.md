# Device soak checklist — 2026-12-17 batch

What to assert after the comprehensive device build + reload. The batch
touches core **and all five engine libs**, so use the full
`build-test-libs.sh` → `push-test-libs.sh` → `shim-debug.sh cycle`
sequence — a `--core-only` build would soak a stale `libcam_tract.so`.
Logs: `/sdcard/download/softisp-app.log` + logcat. Covers: the FrameBytes
zero-copy program (phases 1–4, 6 + show_raw mmap), the param-folding
migration incl. the tract opt-in, memmap2 host buffers, in-graph LSC, the
four color-cast fixes (S1–S4), the MNN histogram/LSC fixes, and the
stats-slot feed. User-side install only (AGENTS §1.7); logs are read from
the shared locations above.

## 1. Startup / registration

- Core loads; `dynamic engine:` lines register the staged libraries
  (`burn_wgpu`/`burn_vulkan`/`burn_cpu`, `libcam_tract.so`, MNN when
  present). Engine selected: Burn (priority 120).
- No `fell back to the test-only engine` assert fires.
- `neural CCM [...] is not neutral-preserving; using the controller CCM,
  AWB and tone` appears **exactly once per process** with the committed
  rectifier model (proves `validated_ccm` rejects the degenerate CCM and
  the controller branch feeds the frame). Absent ⇒ check
  `/sdcard/download/softisp-burn-rectifier-off` / `SOFTISP_BURN_RECTIFIER_OFF`.

## 2. Color-cast fixes (S1–S4)

- **S1 (histogram fractions):** if the AE-latch/trap line ever fires, its
  `hist=[...]` must show 16 **fractions** (each ≤ 1.0, sum ≈ 1.0), not
  thousands-scale counts; `tone=[c b g]` with **g ≈ 2.2** (S4: the neural
  path no longer forces γ=1.0); `gain` not pinned at the 0.3 floor across
  consecutive traps.
- **S4 (parametric tone):** the frame no longer looks "linear,
  exposure-only" — γ 2.2 + contrast visible; identical tone with
  `SOFTISP_BURN_RECTIFIER_OFF` on/off (parity test pins this offline).
- **S3 (stats slot → rectifier features):** scene/lighting changes move
  WB/CCM within a few stats frames instead of constant predictions.
  **Self-verifying log line landed (`c0ea397e`):** every 30 feature
  extractions, INFO
  `rectifier metadata seq=N bright=… contrast=… noise=… | slot: valid=… hist_sum=… source=…`.
  Assert during the soak: `source=slot` once stats frames exist (sustained
  `source=raw` after startup = the regression this catches); `hist_sum ≈ 1.0`
  (fractions contract — ≈1e5/4096 would mean a raw counts feed, the S1 /
  MNN-histogram regression signature); `bright`/`contrast` spread across
  scenes instead of pinning at the 0.5/0.5/0.333 placeholder defaults.
  Note: the 16→256 expansion is blocky, so `noise` (metadata[10]) reads
  lower than the per-pixel path — interpret rectifier noise output
  accordingly.
- **S2 (zone stats):** internal bookkeeping only (the AWB overwrite was
  stripped); no visual assertion. The honest decode + feed re-addition
  (landed `e8186454`) restores the zone bookkeeping without
  touching AWB.

## 3. LSC in-graph (20.1 MB/frame churn removed)

- `burn phases:` telemetry (frames 0–2, then every 10th): the prep-phase
  time prints under the **`tuned`** label (plus `run upload`) — it should
  drop vs the pre-change baseline (the host-side gain-map build + 3 copies
  + 20 MB upload are gone; a 4-byte strength scalar is bound instead);
  **forward** roughly constant (the map now computes on-GPU in 5 unfused
  dispatches, ~+1–2 ms estimated). Compare before/after from this batch's
  first logs; direction matters more than absolute numbers.
- Corner brightness under LSC strength > 0.001: unchanged vs the host-map
  path within ~1e-6 (formula-equivalence unit test pins the math).

## 4. Memory (memmap2 + FrameBytes zero-copy)

- `build resources` line (`anw/src/app/mod.rs`, logs
  `VmSize=… VmRSS=… fds=…`): **VmRSS plateau** — after ~frame 50 with
  `show_raw` off, RSS must go flat (no monotonic climb = the mappings
  return to the kernel rather than piling up in scudo quarantine);
  **`fds=` constant** across ≥500 frames (no per-frame mapping-fd leak;
  memmap2 closes the fd at map time). Compare `VmRSS` against the 217284 kB
  reference (2026-12-17 04:37 run) — that baseline **predates the mmap
  changes**, so treat it as a pre-batch reference point, not a pass/fail
  threshold; expect flatter growth than it showed. The per-frame 10–40 MB
  heap churn (RAW16 copies, warp grid, staging planes, decode planes, AHB
  placeholder, and now the host-output `IspFrame::new` zero-fill) is gone.
- AHB skip-CPU frames: no `raw_stats` zero-scan warning patterns; the
  placeholder mapping is gone entirely (`ahb_capacity_bytes` rides on the
  frame).

## 5. MNN path (when MNN is the selected/secondary engine)

- LSC gain map refreshes when `lsc_strength` crosses a 1/512 bucket
  (no more freeze-until-resize); steady state costs one scalar compare.
- Histogram normalized to fractions before `update_histogram` (the
  re-anchor still fires; AE convergence may differ slightly from counts —
  this is the intended fix; watch for black-frame regressions).
- CallerBuffer output home: no 5 MB/frame host copy (frame uses
  `external_data`).

## 5b. Tract engine leg (folding opt-in + I32-Planar FUSED)

Switch engines for this leg: `echo tract > /sdcard/download/softisp-engine`
(read at `engine_select.rs`; Burn is the default at priority 120), reload,
then revert with `echo burn > …` when done.

- Tract registers (`dynamic engine:` line) and processes frames with **no
  `tract: unsupported frame input` error** — the LITE path and the FUSED
  head's Packed-I32 even/odd-lane layout (`isp_unpack32_blc`) both feed
  `frame_tensor` now.
- No visual regression vs the Burn leg. The folding opt-in's device-visible
  deltas (BLC normalized by the white level, 3A WB reaching the picture via
  `DemosaicBlock/w`, tone scalars + the exposure alias) are pinned by the
  hermetic `overrides()` unit tests and the unchanged LITE golden; they
  surface on-device only when the caller supplies non-zero `blc_values` /
  non-identity WB gains, which the current anw LITE wiring does not — so
  treat this leg as a registration + no-regression + no-unsupported-input
  check, not a BLC/WB proof.

## 6. General regression sweep

- `Burn stats readback still in flight; skipping this frame` under stride
  is normal (`SOFTISP_BURN_STATS_STRIDE`); it is `log::debug!`, so observe
  it only with `SOFTISP_VERBOSE`/`softisp-verbose` (default level INFO).
- Preview smoothness: no new stutter from the 5 unfused LSC dispatches
  (if it regresses, the Option A host-cache fallback is designed and
  documented in `docs/isp/20261217-lsc-ingraph-gain-map-design.md`).
- Rotation/orientation: PackedRgb rotation path changed (MmapVec planes +
  dead-arm removal) — verify portrait/landscape presentation.
- Crash log / fd table unchanged.

## Results (2026-12-18 first run, master `25579bd8`-era libs)

Observed from `/sdcard/download/softisp-app.log` on the Burn/wgpu leg:

- **§1 registration ✓** `burn_wgpu (120)`, `burn_cpu (120)`, `tract (110)`,
  `mnn_vulkan_a (99)` all registered from their cdylibs (`rc 0`); selected
  `burn_wgpu`, no test-only fallback.
- **§2 S3 ✓** `rectifier metadata seq=30/60 … valid=true hist_sum=1.0000
  source=slot`; `bright`/`contrast` move between windows (0.0805/0.0671 →
  0.0946/0.0861), not pinned at the placeholder. `seq=0` is `source=raw`
  before stats frames exist, as expected.
- **§3 ✓** in-graph LSC: prep phase (`tuned`) 0.1–0.2 ms (no host gain-map
  build); `forward` 148–164 ms. Corner-brightness equivalence is unit-pinned.
- **§4 partial** VmRSS 166 → 189 MB across engine builds, `fds=` 179 → 181
  (the 217284 kB baseline is pre-batch; the plateau needs a longer run).
- **Throughput** ~578 ms/frame (decode 313–328 ms dominates, forward
  ~150 ms), 170+ frames processed by two workers.
- **Watch item:** occasional all-black worker window (`rgb mean [0,0,0]`,
  ~2 of 8 recent windows); the black-output trap did not fire and the
  presented frame is unaffected — track whether the ratio grows.
- **Startup blocker found and fixed this run:** `libcam_vulkan.so` carried
  `AHardwareBuffer_getNativeHandle` as undefined (no `libandroid.so`
  DT_NEEDED), so the shim's dlopen FATAL'd the whole app at launch. Fixed in
  `659d164c`; after it the app starts and runs.

Still needs the operator: visual S4 (γ/contrast, rectifier-off parity),
rotation, the tract leg (`echo tract > /sdcard/download/softisp-engine`), the
MNN leg, and a multi-minute RSS/fd plateau.

### Tract leg (2026-12-18, master `fd32da3d`-era libs)

- **§5b registration ✓** `tract (110)` selected from the marker file; frames
  processed at 970x1296 with no `tract: unsupported frame input` error.
- **All-white output found and fixed** (`0c306a6f`): the native
  `UnpackCfaBlock` head widened RAW16 counts but never divided by the
  `max_val` it declares, and the type-analysis fallback pinned every
  parameter (including `max_val`) to its block default, which the optimizer
  then folded. Device stats went from `rgb mean [255,255,255]` to
  `[~107,127,128]`; the fallback now pins only `RgbDownscaleBlock/sizes`.
- **3A feedback added** (`fd32da3d`): the plan's stats outputs now update the
  shared controller, and AWB/CCM/tone bindings reach the plan through
  `overrides()`. Device stats settle around `rgb mean [~120,124,128]` (R
  lifted from 107 toward G/B instead of the uncorrected cast).
- **MNN leg not reached:** with `echo mnn > …/softisp-engine` the app still
  selected `tract (110)`; the MNN engine did not register in that run.
- RSS/fd plateau and rotation still need the operator.

## Follow-ups spawned by this batch

- `log::debug!` dump of `features.metadata[8..11]` + slot histogram
  sum/validity (self-verifying S3 soak).
- MNN staged zone decode (staged.rs:1213-1236) still misdecodes the
  channel-major tensor — dead data (no readers), same fix shape as the
  Burn honest decode.
- `process_tone` still neural-driven when `validated_ccm` accepts
  (engine.rs:554 vs :575) — dormant with the committed model; a retrained
  model that passes validation reintroduces the split.
- FrameBytes zero-copy program — phases 1–4, 6 + the show_raw mmap landed
  on master this batch (`ded9712d` / `aa5dbb12` / `dc69e119` / `dde042d1` /
  `129c22d8` / `9ead67ee` / `799cf40f`); the producer-side heap paths are
  gone and the host-output `IspFrame::new` zero-fill is removed.