# MNN removal checklist (implementation brief)

**Status:** PENDING — queued behind W3 (bounded pack waits); the implementation
subagent starts from this doc once W3 lands (`worker.rs` overlaps).
**Mapped against:** master `f4bdbc0e` (2027-01-01). Line numbers drift — the
implementer must locate every site by SYMBOL/CONTENT, not line number.
**Reference branch:** `archive/pre-mnn-removal` @ `c0cb0be7` (preserves all
pre-removal code; local-only sibling `libcamera-dropin` is unrelated).
**User policy:** "Remove code+legacy, keep docs as history."
**Prep:** read-only exploration pass, 2027-01-01 (verified by repo-wide grep;
`cam-core`, `cam-hal`, `cam-hal-linux`, `cam-motion`, `cam-onnx`, `cam-disp`,
`cam-native-android`, `cam-cpu`, `isp-rectifier`, `cam-rust/fuzz`, `models/`,
`release.yml`, `train.yml` are MNN-clean).

## Decisions (made 2027-01-01 by the parent agent; user may override)

| # | Question | Decision |
|---|---|---|
| Q1 | `rust-lint-full` CI job | **Delete it; fold `cam-vulkan` into `rust-lint`'s clippy loop** (its only added value was cam-mnn + cam-vulkan coverage). |
| Q2 | `MnnIspMin` / `SOFTISP_OPSET_MNN_ISP_MIN` / `BlockOpsetMode` | **KEEP** — verified NOT MNN-engine plumbing: it's the "minimal custom opset" mode the ONNX emitter sets unconditionally for every engine (profile/chain/*, consumed by Burn/tract/direct_vulkan). Only reword `cabi.rs`'s "ONNX→MNN conversion failed" string + stale comments. Renaming is ABI-visible cross-crate churn. |
| Q3 | Replacement defaults | cam-ipa `IpaConfig::default().backend` → **`Cpu`**; the cli's four `default_value = "mnn-vulkan"` → **`"cpu"`**; `unified_pipeline.rs` engine-preference fallback → **`"auto"`**; `bench_interp_demosaic.rs` ENGINE fallback → **`"cpu"`**. |
| Q4 | `bench_4k_to_fhd.rs` `select_engine_by_name("mnn_vulkan")` | **Repoint to `direct_vulkan_a`** — preserves the AGENTS.md §3 offscreen-Vulkan-bench doc reference. |
| Q5 | `vulkan_isp/` tree | **Delete the whole tree** (45/53 test files MNN-API-coupled; headers include MNN; no CMake integration; the engines carry their own fused shaders). No salvage — user policy is code+legacy deleted; the archive branch preserves it. |
| Q6 | `cpp/old_tests/` | **Delete the whole dir** (17/18 files MNN-coupled legacy). |
| Q7 | Orphan `cam-rust/examples/generate_{and_test_lite,lite_model}.rs` | **Delete** (already dead — reference a module that no longer exists). |
| Q8 | `--allow-shlib-undefined` (`anw/build.rs`, `libcamera-ipa/build.rs`) | **Remove** (stated reason — prebuilt MNN .so files — is void; central verification catches any link surprise). |
| Q9 | `t_mnn_*` timing field names (anw `Done`) | **Keep the historical names** (documented as engine-generic; renaming touches ~20 sites for zero gain). |
| Q10 | `cam-isp/tests/test_mnn_heavy_profiler.rs` | **Keep as-is** (verified engine-agnostic; rename is optional churn). |
| Q11 | In-code MNN parity comments (~80 files) | **Leave untouched** (design history explaining Burn/tract behavior vs the historical MNN writer set). Only the truly stale ones flagged inline below are edited. |

## 1. Files to DELETE

### 1a. The crate
- `cam-rust/cam-mnn/` — **entire directory** (146 files, ~21.1k Rust LOC + ~39.6k C++/header LOC; incl. `build.rs`, all `src/**`, 6 `examples/*`, 44 `tests/*`, 5 `mnn_sys/*.cpp|h`, all `vendor/mnn/**`).

### 1b. cam-isp modules consumed ONLY by cam-mnn (same commit as the crate)
- `cam-rust/cam-isp/src/mnn_io_plan.rs` (802 LOC; sole consumer `cam-mnn/src/engine/io.rs`).
- `cam-rust/cam-isp/src/upload_cache.rs` (246 LOC; sole consumers `cam-mnn/src/engine/mod.rs`, `.../tensors/binder.rs`).
- Their `mod` declarations in `cam-rust/cam-isp/src/lib.rs` (`pub mod mnn_io_plan;`, `pub mod upload_cache;`).

### 1c. MNN-only C++ legacy / diagnostics / artifacts
- `cam-rust/tests/mnn_diag/` — entire dir (54 files; `cam-rust/tests/` contains only this dir, so the dir disappears).
- `cpp/old_tests/` — entire dir (Q6).
- `cam-rust/tools/MNNConvert` (tracked ELF); `cam-rust/tools/` becomes empty → remove the dir.
- Tracked MNN-named artifacts in cam-isp (17 files): `.mnn_bench_*.onnx` (4), `.mnn_temp_*.onnx` (12), `test_profile.mnn`.
- `scripts/build_mnn_libs.sh`, `scripts/mnn_host_stubs.c`.
- Orphan examples (Q7): `cam-rust/examples/generate_and_test_lite.rs`, `cam-rust/examples/generate_lite_model.rs`.

### 1d. `vulkan_isp/` — entire tree (Q5)

## 2. Files to EDIT

### 2a. Cargo manifests
- Root `Cargo.toml`: remove member `"cam-rust/cam-mnn"`. Nothing else (no `[patch]`/workspace-dep touches MNN).
- `anw/Cargo.toml`: remove optional dep `cam-mnn` + feature `mnn = ["dep:cam-mnn"]` + their comment blocks; scrub MNN prose. Default `burn-dynamic` unaffected.
- `cam-isp/Cargo.toml`, `android-shim-app/Cargo.toml`: comment-only (optional tidy).

### 2b. anw (the `mnn` feature's code — all in ONE commit with the crate deletion)
- `anw/src/pipeline_runner/mod.rs`: `#[cfg(feature="mnn")] use cam_mnn::...`; the `#[cfg(not(feature="mnn"))] PreparedFrame` PhantomData alias + doc; test `raw16_camera_ahbs_are_not_bound_to_the_mnn_input`. KEEP `Done` fields `t_mnn_prepare_ns`/`t_mnn_inference_ns`/`t_mnn_output_ns` (Q9 — documented historical names) and their init literals.
- `anw/src/pipeline_runner/worker.rs` (57 sites): `worker_uses_ahb(mnn: bool, ...)` param; `MEASURE_EVERY`/`should_log_measure`/`measure_point` (all cfg(mnn)); `WorkerState.mnn_input_ahb_ok` field + init + logic; the `MnnEngine` downcast + `cfg(not) let mnn = None`; `mnn={}` log; `t_mnn_*` literals (keep if fields kept); `prep_t0`/`measure_point` cfg blocks; the `state.prepared = mnn.prepare(...)` block + all `state.prepared` clearing (field becomes dead → remove field + refs); `mnn.is_some()/is_none()` branch conditions (simplify); `staged_result` cfg pair + MNN arms; `mnn.finish(pending)` + measure calls; test `measure_point_throttles_after_the_first_frame`.
- `anw/src/pipeline_runner/ahb_format.rs`: remove `mnn_input_ahb_supported` + `AHARDWAREBUFFER_FORMAT_RAW16` const (verified: used only by it + its test). KEEP `ahb_format()` if still used elsewhere (check).
- `anw/src/app/activity.rs`: `#[cfg(feature="mnn")] cam_mnn::register();` + comments.
- `anw/src/engine_loader.rs`: remove `("libcam_mnn.so", "softisp_mnn_register")` from `ENGINE_LIBRARIES`.
- `anw/src/app/engine_select.rs`, `profile_select.rs`: doc comments; remove `"mnn"` from test engine-name lists (generic functions — behavior unchanged).
- `anw/src/app/preview.rs`: comments only (`t_mnn_*` reads stay with the fields).
- Comment-only (no behavior change): `anw/src/pipeline.rs`, `anw/src/app/mod.rs`, `anw/src/camera/frame.rs`, `anw/src/camera/mod.rs`, `anw/src/ahb_input.rs`, `pipeline_runner/mod.rs` input_ahb doc.
- `anw/build.rs`: comments + remove `cargo:rustc-link-arg=-Wl,--allow-shlib-undefined` (Q8). Keep rpaths + vulkan loader build.
- `anw/tests/bench_engine_backends.rs`: remove the `#[cfg(feature="mnn")]` MnnEngine/MnnBackend block + header comments; burn bench stays.

### 2c. android-shim-app
- `android-shim-app/src/lib.rs`: remove `libMNN.so`/`libMNN_Express.so`/`libMNN_Vulkan.so`/`libMNNConvertDeps.so` from `RUNTIME_DEPENDENCIES` + `libcam_mnn.so` (RUNTIME + OPTIONAL); fix/rewrite the ordering test asserting MNN order; comments.

### 2d. app-support
- `app-support/src/crashlog.rs`: remove `"cam_mnn"` from the DEBUG-module list + `cam_mnn::engine::staged` trace entry; swap the test assertion's `Some("cam_mnn::sys")` for another crate (e.g. `cam_burn`); comments.
- `app-support/src/runtime_config.rs`: comment-only.

### 2e. cam-types
- `cam-rust/cam-types/src/error.rs`: remove variant `Mnn(String)` + Display arm + test use (SIMULTANEOUS with 2f's cam-isp test fix — cam-isp re-exports the type).
- Comment-only (keep as history): `frame.rs`, `isp_io.rs`, `stats.rs`, `tensor_names.rs` (legacy-name aliases).

### 2f. cam-isp
- `src/error.rs`: test `test_error_clone` constructs `IspError::Mnn` → switch variant (e.g. `Io`).
- `src/unified_pipeline.rs`: engine-preference fallback `"mnn_vulkan"` → `"auto"` (Q3); `info()` hardcoded `engine: "mnn_vulkan"` → actually-selected engine's `backend_name()` or neutral; test helper `gpu_available()` (mnn_vulkan check) → generic/direct_vulkan or drop; `#[ignore]` reason reword.
- `src/manager.rs`, `src/fused.rs`: test-only `gpu_available()` helpers + the `Some("mnn_vulkan")` assertion (inert post-removal but misleading) → drop or rewrite around `direct_vulkan`/CPU.
- `examples/bench_4k_to_fhd.rs`: `select_engine_by_name("mnn_vulkan")` → `"direct_vulkan_a"` (Q4).
- `examples/bench_interp_demosaic.rs`: ENGINE fallback → `"cpu"` (Q3). `examples/bench_backends.rs`: stale comments (optional).
- `tests/common/engines.rs`: remove the `"mnn_vulkan"` matrix arm (can never resolve) + update docs; skip machinery stays.
- `src/cabi.rs`: KEEP `SOFTISP_OPSET_MNN_ISP_MIN` + match arm (Q2); reword the `SOFTISP_ERR_CONVERT_FAILED` "ONNX→MNN conversion failed" string + comments.
- `src/profile/mod.rs` + `profile/chain/{head,core,post}.rs`: `MnnIspMin` refs = opset-mode (keep, Q2). **`output_stride` confirmed NOT MNN-related** (DisplayBlock field, generic).
- Comment-only keep-as-history: ~50 files under `blocks/**`, `pipeline/**`, `onnx/proto.rs`, `auto_profile.rs`, `contracts.rs`, `deshake/**`, `engine.rs`, `gpu_probe.rs`, `hdr.rs`, `stats.rs`, `synth_bayer.rs`, `warp_engine.rs`, `fused.rs`, `onnx_startup.rs`. `lib.rs` registry doc: reword (`mnn_vulkan_a/b` no longer selectable).
- `tests/test_mnn_heavy_profiler.rs`: KEEP (Q10). `tests/probe_opset_coverage.rs` + other probe tests: comment-only, keep.

### 2g. cam-binder
- `src/session.rs`: remove field `pub mnn_bytes: Option<Vec<u8>>` + doc + init `mnn_bytes: None` (verified: no readers).
- Comment-only: `hal_bridge.rs` module doc (reword: generic AHB/fd plumbing), `lib.rs`, `v4l2_aidl_bridge.rs`, `isp_session.rs`, `tests/bridge_integration.rs` (stale "when mnn feature is active").

### 2h. cam-ipa + cli (cam-ipa-sk) + libcamera-ipa
- `cam-rust/cam-ipa/src/types.rs`: `EngineBackend::MnnVulkan` variant; default backend → `Cpu` (Q3); `model_dir` doc; test asserting default.
- `cam-rust/cam-ipa/src/engine_manager.rs`: `"mnn"` match arm; error string mentioning `cam_mnn::register()`.
- `cam-rust/cam-ipa/src/context.rs`: comment.
- `cli/src/lib.rs` (cam-ipa-sk): `BackendArg::MnnVulkan` + `From` arm + four `default_value = "mnn-vulkan"` → `"cpu"` (Q3) + status-output lines + tests/comments. All must follow the variant removal in one commit.
- `libcamera-ipa/build.rs`: remove `--allow-shlib-undefined` + MNN comment (Q8). `libcamera-ipa/src/` is clean.

### 2i. Build support / misc (comment-only unless noted)
- `cam-rust/cam-build-support/src/ndk.rs` (reword comments, keep link libs), `abi.rs` (test path string cosmetic), `stdlib.rs`.
- `cam-rust/cam-vulkan/**`, `cam-rust/cam-burn/**`, `cam-rust/cam-tract/**`, `cam-rust/cam-rectifier/build.rs`, `cam-hal-android/src/vulkan_display.rs`, `onnx-ir-burn-ir/{lower,optimize}.rs`, `cam-engine-common/src/{display,folding,geometry,present,present/slot,tiling}.rs`: comment-only, keep.

### 2j. Scripts
- `build-test-libs.sh`: **`MNN_DIR`/`MNN_DIRS` is really the runtime-lib dir (`cam-rust/lib/arm64-v8a`) — RENAME to `LIB_DIR`/`LIB_DIRS`, do not delete the dir handling** (the Vulkan loader + `libcam_*.so`/`libc++_shared.so` live there). Remove: `--no-mnn` flag, `mnn` from the `--engine` list + default engine list, `strip_mnn_libs`, `retune_mnn_libs` (incl. the `libMNNConvertDeps.so` RUNPATH check), the MNN build invocation + final call, comments.
- `build-apk.sh`: header comments; "Build MNN Vulkan libs" step; `libMNN*.so` strip loop; `cargo build -p cam-mnn`; `cp libcam_mnn.so`. Keep cargo-apk2 packaging.
- `push-test-libs.sh`: `MNN_DIR` rename; `libMNNConvertDeps.so` RUNPATH precondition; `cam_mnn` from the engine list; libc++_shared fallback path (var rename); comments. The `lib*.so` loops stop matching MNN files once the dir is clean.
- `shim-debug.sh`, `auto-debug.sh`: `MNN_DIR` rename + usage text + push loops.
- `build-test-apk.sh`: guard regex drop `libMNN` + message.
- `logged.sh`: cosmetic comment.
- `scripts/check_libcxx_symbols.sh`: remove the `cam-rust/tools/MNNConvert` exemption + `libMNN*.so|libMNNConvertDeps.so` skip (keep the script).
- Comment-only keep: `scripts/gen_isp_onnx_standard.py`, `gen_vulkan_loader.py` (the loader is NOT MNN), `migrate_blocks_to_inputs.py`, `cam-rust/bench-tests.sh`.

### 2k. Repo config / CI support
- `.cargo/config.toml`: comment block about MNN libs (keep the `runner` `LD_LIBRARY_PATH`).
- `cam-rust/ci/tsan_suppressions.txt`: remove the "Vulkan/MNN FFI" comment + `race:mnn_.*`.

## 3. Cargo / feature graph

Only anw depends on cam-mnn (optional) and only anw defines the `mnn` feature.
After removal: drop the workspace member + anw dep/feature; `Cargo.lock` refreshes
on the next build (commit the lockfile delta). `[patch.crates-io]` unaffected.

## 4. CI (`.github/workflows/ci.yml`)

- DELETE jobs: `rust-test-mnn`, `rust-clean-rebuild-mnn`, `rust-lint-full` (Q1 — fold `cam-vulkan` into `rust-lint`'s clippy loop).
- EDIT `rust-test`: doctest `--exclude cam-mnn` → remove from the exclude list; MNN comments.
- EDIT `rust-clean-rebuild`: MNN comments (loops already exclude cam-mnn).
- EDIT `summary`: `needs:` + status checks drop the deleted jobs.
- `release.yml`/`train.yml`: no changes.

## 5. Ordering constraints (tree compiles at every commit)

1. ONE atomic commit: anw `mnn` feature + dep + all `#[cfg(feature="mnn")]` blocks + workspace member + crate deletion + `mnn_io_plan.rs`/`upload_cache.rs` + their mod decls.
2. `IspError::Mnn` removal simultaneous across cam-types (variant+Display+test) and cam-isp (test).
3. `EngineBackend::MnnVulkan` removal: cam-ipa + cli in one commit, with the Q3 replacement default.
4. `unified_pipeline.rs` literals land with (or right after) step 1.
5. cam-binder `mnn_bytes`: independent, safe anytime.
6. Shim/app-support edits: independent; do before the next device run (shim stops staging `libcam_mnn.so`).
7. CI edits last — EXCEPT removing `cam-mnn` from the clippy/test loops, which must land with the crate deletion.
8. Script renames (`MNN_DIR`→`LIB_DIR`) can follow (not build-gating).
9. After landing: `cargo build` once, commit the `Cargo.lock` delta.
10. Optional device-side cleanup: `rm cam-rust/lib/arm64-v8a/libMNN*` (untracked local artifacts).

## 6. Docs to KEEP (mark historical)

All `docs/**` mentioning MNN stay. Add a one-line "historical" header to:
`docs/guides/MNN_VULKAN_GUIDE.md`, `MNN_SOLUTION_SUMMARY.md`, `mnn-inference-guide.md`,
`MEMFD_MNN_GUIDE.md`, `docs/MNN_STATUS.md`. `AGENTS.md` §2/§3/§8: update the crate
list + CI-gate section in the same changeset (agent operating contract). ROADMAP gets
a dated removal entry + the `archive/pre-mnn-removal` @ `c0cb0be7` pointer.

## 7. Gates (AGENTS.md §3 minus MNN)

`cargo fmt --all -- --check`; per-crate `clippy -D warnings` loop (add `cam-vulkan`,
drop `cam-mnn`); `cargo check/clippy -p cam-isp --lib --features cabi`;
`ORT_SKIP_DOWNLOAD=1 cargo check -p cam-isp --lib --all-features`; per-crate
`cargo test --lib --no-fail-fast` loop; `cargo test -p cam-isp --lib --features rectifier`;
workspace doc tests (exclude list minus cam-mnn); `cargo test -p cam-vulkan --lib`;
`cargo check --all-targets -p softisp-anw` (`--features direct_vulkan`, `--features burn-dynamic`);
cam-tract clippy lib+tests. No MNN-lib builds anywhere.

## 8. Estimate

~330 files deleted (~80k+ LOC, dominated by cam-mnn + vulkan_isp); ~35 files edited
(~600-800 lines; heaviest: `worker.rs` 57 sites, `mod.rs`, `ci.yml` ~300 lines,
the four scripts, `cli/src/lib.rs` + cam-ipa cascade); ~80 files comment-only keep.
Mechanical once this doc's decisions stand.