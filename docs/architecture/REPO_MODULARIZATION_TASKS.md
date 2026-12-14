# Repo modularization: remaining tasks

Companion to [REPO_MODULARIZATION_PLAN.md](REPO_MODULARIZATION_PLAN.md). That
document says *what* each unit should become; this one cuts the remaining work
into small, independently committable tasks.

Snapshot 2026-12-14 (line counts from `wc -l`):

| unit | files | state |
|---|---|---|
| `mnnengine/` | `mod` 1037, `staged` 1311, `tensors` 800, `session_build` 343, `layout` 157, `tests` 150, `params` 99, `probes` 70, `output` 26 | structure done; `ParamWriter` peel open |
| `anw app/` | `mod` 743, `preview` 614 | split done |
| `anw camera/` | `mod` 1100, `metadata` 101, `callbacks` 79, `frame` 66 | capture/session split open |
| `anw pipeline_runner/` | `mod` 1566, `reorder` 48, `ahb_format` 21, `ahb` 20 | `worker_loop` split open |
| `control/` | `isp` 787, `ccm_engine` 820, `neural` 624, `af` 586, `analyzer` 347, `awb` 287, `ae` 254, `zone` 180, `tone` 178, `scene` 139, `exposure` 118, `mod` 13 | move done; sub-state composition open |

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
  (check-only fallback; `--all-features` needs a real MNN tree). On-device smoke
  through the shim for runtime changes (`docs/build/SHIM_DEBUG_WORKFLOW.md`).
- **cam-burn:** `cargo clippy -p cam-burn --features wgpu --lib -- -D warnings`
  and `cargo test -p cam-burn --features wgpu --lib`.

## A. mnnengine `ParamWriter` peel (§2.1 step 5)

Goal: `tensors.rs` becomes a binder plus one writer per parameter family.
Current: helpers at module scope, `set_extra_inputs` writes every family in
one body, `flush_pending` uploads.

| id | task | files | risk |
|---|---|---|---|
| A1 | Introduce `TensorBinder<'a> { pending: Pending, cache: &'a mut UploadCache }` with `write_f32` / `write_array` / `write_raw`, and rewrite call sites mechanically (`write_f32(&mut pending, ..)` → `binder.write_f32(..)`). `set_extra_inputs` ends with `binder.flush(pool, self)`. | `tensors.rs` | medium (mechanical, ~60 sites) |
| A2 | Move the warp writes into `fn write_warp(&self, b: &mut TensorBinder, grid: Option<&[f32]>, shading: Option<&[f32]>)`; call at the same position. | `tensors.rs` | low |
| A3 | Same for vignetting / LSC strength. | `tensors.rs` | low |
| A4 | Same for the tone family (contrast, brightness, inv-gamma, exposure, saturation). | `tensors.rs` | medium |
| A5 | Same for Bayer/AWB gains and the white-level aliases. | `tensors.rs` | medium |
| A6 | Same for the fused CCM family (last: needs `demo`, `ccm`, `tone`, `bayer`, `white_level`, `input_scale` and the probe). | `tensors.rs` | high |

Done when `set_extra_inputs` is a short sequence of `self.write_*(..)` calls and
`tensors.rs` is under ~400 lines. A1 is the enabler; A2–A6 are independent after it.

## B. anw `worker_loop` (§2.5 step 4)

Goal: named stages, same channel topology. `worker_loop` is ~900 lines inside
`pipeline_runner/mod.rs`.

| id | task | risk |
|---|---|---|
| B1 | Bundle the loop-carried locals (`prepared`, `ahb_slot`, `geometry`, `gpu_ahb`, counters, `ahb_wanted_last`) into `WorkerState`; body reads `state.*`. No logic change. | medium |
| B2 | Extract the AHB output-slot refresh (wanted/stale/allocate) into `fn refresh_output_slot(&mut WorkerState, ..)`. | medium |
| B3 | Extract capture (`camera.lock()` + `next_frame` + pixel copy) into `fn capture_one(..) -> CaptureOutcome`. | high |
| B4 | Extract staged MNN dispatch into `fn process_mnn(..)`. | high |
| B5 | Extract Burn dispatch + surface/AHB present into `fn process_burn(..)`. | high |
| B6 | Extract the `tx.send(Done)` + slot release into `fn enqueue_result(..)`. | medium |
| B7 | Move `worker_loop` and its helpers to `pipeline_runner/worker.rs`; leave the structs in `mod.rs`. | low |

B1–B2 are safe wins; B3–B6 need the on-device smoke each time.

## C. control sub-states (§2.4 steps 3–5)

Goal: one state type per concern. 63 public fields and ~93 external reads make
this the highest-churn unit; do it one group at a time.

| id | task | risk |
|---|---|---|
| C1 | Move `SmoothingMode` to `control/smoothing.rs`; re-export in `control/isp.rs`. | low |
| C2 | Move `guard_awb_gains` to `control/awb.rs`; keep `crate::controller::guard_awb_gains` working via `pub use`. | low |
| C3 | Inventory external reads per group (`grep -rn '\.\(target_r\|awb_gains\|avg_r\|..\)\b' --include=*.rs cam-rust anw`), write the list into this doc or the plan. | low |
| C4 | Add `AwbState` with the AWB fields; `IspController` keeps forwarding accessors (`fn target_r(&self) -> f32`). Fields stay public in phase 1. | medium |
| C5 | Migrate AWB call sites crate by crate: cam-isp → cam-burn → cam-ipa → anw. Then flip the AWB fields private. | high |
| C6–C9 | Repeat C4–C5 for `ExposureState`, `ToneState`, `ZoneState`, `CcmState`. | high |
| C10 | Move `controller_api.rs` to `control/api.rs` (old path aliased). | low |

C1–C2 are quick wins; C4 onwards should be one group per session.

## D. Smaller moves

| id | task | crate |
|---|---|---|
| D1 | `camera/sensor.rs`: `SensorInfo`, `CaptureSize`, capabilities. | anw |
| D2 | `camera/session.rs`: `CameraSession` lifecycle + `Drop` (keep field order). | anw |
| D3 | `camera/capture.rs`: `start_capture`, `next_frame`, `copy_pixels`, `direct_ahb_usable`. | anw |
| D4 | `app/engine_select.rs`: `ENGINE_NAME` consts + `engine_needs_ahb_output` + `disable_ahb_output_after_presenter_failure`. | anw |
| D5 | `app/activity.rs`: `android_main` + `storage_note` (keep the `app` path working). | anw |

## Suggested order next session

1. A1 (binder), then A2/A3 (small families).
2. B1 + B2 (worker state and AHB slot).
3. C1 + C2, then C3 inventory.
4. D4/D5 (small app moves) whenever a quick win is wanted.
