# Repo modularization: remaining tasks

Companion to [REPO_MODULARIZATION_PLAN.md](REPO_MODULARIZATION_PLAN.md). That
document says *what* each unit should become; this one cuts the remaining work
into small, independently committable tasks.

Snapshot 2026-12-14 (line counts from `wc -l`; ✅ = landed):

| unit | files | state |
|---|---|---|
| `mnnengine/` | `mod` 1037, `staged` 1311, `tensors/` 952 (8 files: `mod` 308, `pipeline` 149, `defaults` 141, `ccm` 94, `binder` 92, `bayer` 66, `clip` 51, `tone` 51), `session_build` 343, `layout` 157, `tests` 150, `params` 99, `probes` 70, `output` 26 | structure + family writers done; tensors split done |
| `anw app/` | `mod` 392, `preview` 614, `activity` 305, `engine_select` 55 | done |
| `anw camera/` | `mod` 1065, `metadata` 101, `callbacks` 79, `frame` 66, `sensor` 37 | capture/session split open |
| `anw pipeline_runner/` | `worker` 1006, `mod` 632, `reorder` 48, `ahb_format` 21, `ahb` 20 | worker loop staged; capture/dispatch split open |
| `control/` | `ccm_engine` 820, `isp` 757, `neural` 624, `af` 586, `analyzer` 347, `awb` 287, `ae` 254, `zone` 180, `tone` 178, `scene` 139, `exposure` 118, `smoothing` 13, `mod` 15 | move done; sub-state composition open |

## Workflow per task

Every task is **one commit**: move code first, change behaviour never. Run the
gate for its crate before committing, then `git fetch origin && git rebase
origin/master && git push origin HEAD:master` (AGENTS §1.4).

Gates:

- **cam-isp:** `cargo fmt --all -- --check`; `cargo clippy -p cam-isp --lib
  --features rectifier -- -D warnings`; `cargo test -p cam-isp --lib --features
  rectifier --no-fail-fast`; plus the `mnn`-cfg type-check when the file is
  `mnn`-gated:
  `cargo rustc -p cam-isp --lib --features rectifier -- --cfg 'feature="mnn"' --cfg 'feature="mnn_buffer"'`.
- **anw:** `cargo clippy -p softisp-anw --no-deps --tests` with
  `MNN_PREBUILT_WRAPPER=$PWD/.tmp/master-promotion/cam-rust/lib/aarch64-v8a/libmnn_wrapper.a`
  (check-only fallback; `--all-features` needs a real MNN tree). Runtime changes
  can be smoked on the device through the shim:
  `MNN_PREBUILT_WRAPPER=... ./shim-debug.sh cycle` (build core → push → reload →
  logs → verify; see `docs/build/SHIM_DEBUG_WORKFLOW.md`).
- **cam-burn:** `cargo clippy -p cam-burn --features wgpu --lib -- -D warnings`
  and `cargo test -p cam-burn --features wgpu --lib`.

## A. mnnengine `ParamWriter` peel (§2.1 step 5)

`set_extra_inputs` is now a sequence of family writers over a `TensorBinder`;
each family writer was extracted in its own commit and the upload pass lives in
`TensorBinder::flush`.

| id | task | status |
|---|---|---|
| A1 | `TensorBinder<'a> { pending, cache }` with `write_f32` / `write_array` / `write_raw`; `set_extra_inputs` ends with `binder.flush(pool, self)`. | ✅ |
| A2 | `write_warp` (warp grid + shading LUT). | ✅ |
| A3 | Vignetting / LSC strength family. | n/a — no such writes in `tensors.rs` |
| A4 | Tone family: `write_tone_aliases` (inv-gamma, contrast, brightness, exposure, white level, clip aliases) + `write_stage_defaults` (saturation, exposure gain, sharpen, LDCI, FCS, normalize). | ✅ (ToneLut block still inline) |
| A5 | Bayer/AWB gains, demosaic weights and the last-resort CCM fold: `write_bayer_gains`. | ✅ |
| A6 | Fused CCM weights, bias and the probe: `write_fused_ccm`. | ✅ |
| A7 | Split `tensors.rs` (918 lines) into a `tensors/` directory: `binder.rs`, `defaults.rs`, `ccm.rs`, `bayer.rs`, `tone.rs`, `pipeline.rs`, `clip.rs`; `mod.rs` keeps `set_extra_inputs` + `flush`. | ✅ (2026-12-15: `mod` 308, `pipeline` 149, `defaults` 141, `ccm` 94, `binder` 92, `bayer` 66, `clip` 51, `tone` 51) |

Also extracted along the way: `write_block_defaults`, `write_coefficient_buffers`,
`write_pipeline_coefficients`, `write_clip_bounds`, `write_isp_overrides`.
The "under ~400 lines" criterion was optimistic: the file is *more* cohesive but
longer, because each writer carries its signature and docs. A7 is the real size
fix.

## B. anw `worker_loop` (§2.5 step 4)

| id | task | status |
|---|---|---|
| B1 | Bundle loop-carried locals into `WorkerState<'a>` (`geometry`, `prepared`, `ahb_slot`, `input_ahb_slot`, `ahb_wanted_last`, `mnn_input_ahb_ok`, counters, `stabilizer`, `reading`, and the `burn-wgpu` GPU slots). | ✅ |
| B2 | Extract the AHB output-slot refresh into `refresh_output_slot(..)`. | ✅ |
| B7 | Move `worker_loop` to `pipeline_runner/worker.rs` (mod.rs 1566 → 632). | ✅ |
| B3 | Extract capture (`camera.lock()` + `next_frame` + pixel copy) into `fn capture_one(..) -> CaptureOutcome`. | ✅ code + host gate (2026-12-15); shim smoke pending |
| B4 | Extract staged MNN dispatch into `fn process_mnn(..)`. | open — needs the shim smoke |
| B5 | Extract Burn dispatch + surface/AHB present into `fn process_burn(..)`. | open — needs the shim smoke |
| B6 | Extract the `tx.send(Done)` + slot release into `fn enqueue_result(..)`. | open |

On-device check (2026-12-15): the shim cycle pushed the current core, the
device md5 matched `target/aarch64-linux-android/debug/libsoftisp.so`, the
preview loop kept ticking with `window/preview/target=true`, and the log had no
`FATAL` or panic. This covers B1, B2, B7 and the configurator migrations at
runtime.

## C. control sub-states (§2.4 steps 3–5)

Goal: one state type per concern. 63 public fields; the C3 inventory below
counts the reads that live outside `control/`.

| id | task | status |
|---|---|---|
| C1 | Move `SmoothingMode` to `control/smoothing.rs`; re-export in `control/isp.rs`. | ✅ |
| C2 | Move `guard_awb_gains` to `control/awb.rs`; `crate::controller::guard_awb_gains` still works via `pub use`. | ✅ |
| C3 | Inventory external reads. | ✅ (below) |
| C4 | Add `AwbState` with the AWB fields; `IspController` keeps forwarding accessors. Fields stay public in phase 1. | open |
| C5 | Migrate AWB call sites crate by crate: cam-isp → cam-burn → cam-ipa → anw. Then flip the AWB fields private. | open |
| C6–C9 | Repeat C4–C5 for `ExposureState`, `ToneState`, `ZoneState`, `CcmState`. | open |
| C10 | Move `controller_api.rs` to `control/api.rs` (old path aliased). | open |

### C3 inventory

31 of 63 public fields are read outside `control/` (154 reads; counts include
tests/examples). Grouping for C4+:

| group | fields (external reads) |
|---|---|
| AWB / CCT | `awb_gains` (27), `estimated_cct` (11), `target_r/g/b` (1 each), `clamp_flags`, `clamp_cct_ref`, `brightness_bias` (2) |
| Exposure / AE | `frame_count` (17), `exposure_gain` (4), `analog_gain` (5), `exposure_time_ns` (2), `hist_constrained_gain` (2), `highlight_ratio` (1), `ae_state` (4), `avg_lum_mean` (3) |
| Tone | `tone_gamma` (2), `tone_contrast` (2), `tone_brightness` (2), `smoothing_alpha` (4) |
| Zone | `zone_cols` (4), `zone_rows` (4), `zone_stats_enabled` (3) |
| CCM / scene | `ccm_matrix` (11), `lsc_strength` (4), `scene_change` (5), `scene_category` (1), `vcm_position` (17) |
| Stats | `avg_r/g/b` (4 each), `avg_lum_max` |

Notes: `awb_gains` and `vcm_position` are the highest-churn fields (cam-ipa,
examples, tests, `unified_pipeline`, `warp_engine`); `frame_count` is mostly
read by smoothing code in `postprocess`/`deshake`. Migrate the AWB group first.

## D. Smaller moves

| id | task | status |
|---|---|---|
| D1 | `camera/sensor.rs`: `SensorInfo`, `CaptureSize`, capabilities. | ✅ |
| D2 | `camera/session.rs`: `CameraSession` lifecycle + `Drop` (keep field order). | open |
| D3 | `camera/capture.rs`: `start_capture`, `next_frame`, `copy_pixels`, `direct_ahb_usable`. | open |
| D4 | `app/engine_select.rs`: `ENGINE_NAME` consts + `engine_needs_ahb_output` + `disable_ahb_output_after_presenter_failure`. | ✅ |
| D5 | `app/activity.rs`: `android_main` + `storage_note` (app/mod.rs 743 → 392). | ✅ |

## E. Runtime configurator

Goal: main code never reads `std::env` or marker files for a feature switch;
it asks a `Flag`. On Android the same flag is settable with `setprop`.

| id | task | status |
|---|---|---|
| E1 | `cam_isp::runtime_config::Flag` (`env` → Android property → marker) and the `__system_property_get` reader. | ✅ |
| E2 | `anw/src/runtime_config.rs`: the app flag table, startup dump, and migration of the AHB/EIS/surface/camera switches. | ✅ |
| E3 | Migrate the cam-isp flags (`cache_on`, `cache_trace`, `mnn_ahb_input`, `direct_vulkan_mode`) and the cam-burn stride flags. | ✅ |
| E4 | `docs/guides/RUNTIME_CONFIG.md` with the full flag/property table. | ✅ |
| E5 | Snapshot every flag once in the shim startup and pass the snapshot to workers (instead of each consumer resolving lazily). | open — semantics are already startup-stable because consumers cache the first read |

## Suggested order next session

1. A7 (split `tensors.rs` into a directory) to cash in the family writers.
2. B3–B6 with a shim smoke after each (`./shim-debug.sh cycle`).
3. C4 + C5 for the AWB group, then the remaining groups.
4. D2/D3 (camera session/capture) now that the sensor types are out.
5. E5 if a live-toggle config becomes a requirement.
