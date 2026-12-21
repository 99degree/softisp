# Engine-agnostic pilot refactor of the MNN-centric cam-isp test suite — design

> **Provenance:** read-only design analysis (subagent, 2026-12-20) at tip
> `7ecfa3d3`; 97 entries under `cam-rust/cam-isp/tests/`. No code changed.
> Every claim cites file:line read in the checkout. **Status: P1/P4 pilot
> LANDED** (2026-12-20, `d38ce612` + `888103ab`) — helpers + `engine_probe!`
> macro + `probe_stats_reduce`/`pipeline_test` refactors; P2/P3 bulk phase
> pending. See "Parent decisions" at the end. Companion ROADMAP entries:
> "make the MNN-centric cam-isp tests engine-agnostic…" + the discovered
> follow-ups recorded the same day.

**Scope:** read-only design analysis of `cam-rust/cam-isp/tests/`. No code changed, no cargo run. Every claim below cites file:line read in the main checkout.

---

## 1. Current-state findings (evidence)

### 1.1 The engine-agnostic API surface already exists and is sufficient

- **`IspEngine` trait** — `cam-rust/cam-isp/src/engine.rs:459-605`: `backend_name` (:461), `priority` (:464), `capabilities()` (:471, default = full image engine), `build(pipeline_head, aux_blocks, warp_block, opset_version)` (:499-505), `controller` (:508), `process(&ProcessParams) -> IspResult<IspFrame>` (:514), `process_with_io` default returning `IspError::Unsupported` for non-empty `IspIo` (:524-535), plus object-safe hooks `share_controller` / `set_stats_enabled` / `set_normalizes_at_input` / `warm_up` / `load_model(_bytes)` / `as_gpu` (:562-604). **No warp-capability query exists** — `capabilities()` only carries `processes_frames / extracts_stats / applies_coefficients` (:407-434), so per-engine warp/stats support must be declared statically in test code (§4).
- **Registry + selection** — `engine.rs`: global `REGISTRY` (:679-680), `register_engine` (:730-743, name-replacing insert :706-712), `engine_names` (:749-754), `select_engine()` (:795-797, highest-priority image engine), `select_engine_with` (:803-818), `select_engine_by_name` (:828-849 — `"auto"` delegates to `select_engine`; case-insensitive **partial** match; named selection deliberately bypasses the priority gate, comment :843-845). Priorities noted at `engine.rs:819-823`: burn 120 > tract 110 > mnn 99 > cpu 70.
- **Static registration** — `cam_isp::init()` (`cam-rust/cam-isp/src/lib.rs:142-168`): CPU always (:160); `direct_vulkan` is no longer registered here — it lives in `cam-vulkan` (`cam_vulkan::register()` at cam-vulkan/src/lib.rs:26-28, static path; `softisp_vulkan_register` at cam-vulkan/src/ffi.rs:34-50, dlopen path); MNN is in `cam-mnn` (registered by anw at anw/src/app/activity.rs:40-41). `register_mnn_engine!` macro at `cam-rust/cam-isp/src/mnnengine/mod.rs:1067-1075`; `MnnBackend` has exactly one variant `Vulkan` (:96-98), id `"mnn_vulkan"` (:101-103), priority 99 (:104-106); constructors `MnnEngine::new` / `with_pool_size` (:278, :282).
- **Plugin engines** — tract and burn are dlopen'd `.so`s in production (`anw/src/engine_loader.rs:40-47`), but both export the same `EngineHost` register entry points as rlibs: `softisp_tract_register` (`cam-rust/cam-tract/src/ffi.rs:31-42`, registers `"tract"` at `TRACT_PRIORITY = 110`, `cam-tract/src/engine.rs:31`) and `softisp_burn_register` (`cam-rust/cam-burn/src/ffi.rs:41`; `register_factories` registers `burn_cpu` unconditionally, `cam-burn/src/engine.rs:1427-1433`). **Precedent for linking a plugin engine into a cam-isp test binary already exists:** `cam-rectifier` is a cam-isp dev-dependency (`cam-rust/cam-isp/Cargo.toml:27`) and `tests/common/mod.rs:47-59` registers it via `cam_rectifier::softisp_rectifier_register(&host)`. cam-tract/cam-burn depend *on* cam-isp (`cam-tract/Cargo.toml:15`, `cam-burn/Cargo.toml:15`), so adding them as cam-isp **dev-dependencies** uses a Cargo-legal dev-dep cycle.
- **Error type for capability gaps** — `IspError` lives in `cam-rust/cam-types/src/error.rs:18-50` (re-exported at `cam-isp/src/error.rs:12`); the relevant variants are `Unsupported(String)` (:48-49) and `Mnn(String)` (:30-31). Burn already returns `Unsupported` for warp: `cam-burn/src/engine.rs:979-984` ("Burn pixel pipeline does not support a GDC warp block").

### 1.2 What the engines actually support at runtime

| Engine | Graph engine? | `build()` behavior | warp_block | stats in `IspFrame::aux` | host-testable? |
|---|---|---|---|---|---|
| **CPU** (`cam-isp/src/cpu.rs:35`) | **No** — `build` ignores head/aux/warp, sets `loaded=true` (cpu.rs:92-106 per the matrix survey `docs/isp/20261219-engine-profile-matrix.md` §2, verified by read); `process` runs a fixed 16-stage pure-Rust pipeline | ignores blocks | ignored (has internal warp: `use crate::warp::{generate_identity_grid, warp_image}` cpu.rs:31) | **Yes** — fills `calibration_stats` + `stats_measured: true` (cpu.rs:441-447) | always (priority 70, `lib.rs:164`) |
| **MNN** (`mnnengine/`) | Yes — needs ONNX→MNN conversion (`mnn_converter`, `mnn` feature) | composes graph; warp passes through to `build_session` (mnnengine/mod.rs:1025-1028) | supported (only engine with a warp path; `warp_engine::GpuWarpEngine` is mnn-feature-only, `unified_pipeline.rs:13-15`) | yes, incl. **phase timing** (`IspFrame::aux.timing`: setup/upload/inference/output_meta/output_copy/readback — consumed at `tests/probe_4k_perf.rs:152-180`) | only with `mnn` feature + external libs (AGENTS.md §3); Vulkan tests are device/`#[ignore]`-gated |
| **tract** (`cam-tract/src/engine.rs`) | Yes — composes profiles as ONNX primitives; verbatim packed LITE head (matrix doc §2) | `_warp_block` **ignored** (engine.rs:800) | ignored | stats via its own readback | yes — 30/30 host tests incl. golden `0x29d5e7f9d85ff925` (readiness doc §1, `cam-tract/src/engine.rs:2971-3009` area) |
| **burn** (`cam-burn/src/engine.rs`) | Yes — LITE/MED/HEAVY/FUSED primitive chains only (matrix doc §2) | warp → `IspError::Unsupported` (engine.rs:979-984); consumes `warp_grid`/`warp_shading` params (:663-664, :1198-1199) | **Unsupported** (block) / param-consumed | yes (stats readback exists; ROADMAP notes "engine-B stats blocks computed but never read" as a tract-side target) | yes — 61/0/1 → 70/0/1 host (ROADMAP status block); vulkan/wgpu variants `#[ignore]` device-gated |
| **direct_vulkan** (`cam-vulkan/src/engine.rs`) | own compute path | registers `direct_vulkan_a/b` at 98/97 (:98-109); **excluded from auto selection** (test cam-vulkan/tests/test_direct_vulkan_registry.rs; named opt-in only, :843-845) | n/a | ZoneStats/ToneStats/Calibration "still logged unsupported" (ROADMAP PENDING direct-vulkan-parity entry) | **device-only today**: its two tests are `#![cfg(all(feature = "direct_vulkan", target_os = "android"))]` (`cam-vulkan/tests/test_direct_vulkan_ahb.rs:1`, `cam-vulkan/tests/test_direct_vulkan_image.rs:1`) and exercise raw `cam-vulkan/src/sys.rs` FFI, not the trait engine |

Readiness context: `docs/isp/20261220-engine-switch-readiness.md` §1 matrix (:13-19) — tract is the only engine verified end-to-end for flipped LITE; burn code-complete but production-routed to FUSED; MNN INT32 bit-op coverage UNKNOWN (device test pending, ROADMAP:2960); CPU unaffected (no graph). Priorities verified on device: burn 120 > tract 110 > mnn 99 > direct_vulkan 98/97 > CPU 70 (readiness doc :57).

### 1.3 The test suite's dominant pattern

97 entries under `cam-rust/cam-isp/tests/`: 93 top-level `.rs` test files + `common/` + `mnn/` + `fix_process_calls.py` + a proptest-regressions file.

- **The ~40-file "profile probe" pattern** (e.g. `probe_4k_perf.rs`, `probe_stats_reduce.rs`, `probe_stats_cascade.rs`, `probe_4k_stats_shared.rs`, `probe_4k_stats_split.rs`, `probe_block_cost.rs`, `probe_bayer_patterns.rs`): `#![cfg(feature = "mnn")]` at line 1 (`probe_4k_perf.rs:24`, `probe_stats_reduce.rs:10`, `probe_stats_cascade.rs:11`, `probe_bayer_patterns.rs:16`), blocks built engine-agnostically via `PipelineProfile::build_blocks` / `build_aux_blocks` (`probe_stats_reduce.rs:32-35`), then a **hardcoded MNN driver**: `MnnEngine::with_pool_size(MnnBackend::Vulkan, 2)` (`probe_4k_perf.rs:221`, `probe_stats_reduce.rs:37`, `probe_stats_cascade.rs:55`, `probe_4k_stats_shared.rs:35`) or `select_engine_by_name("mnn_vulkan")` (`probe_bayer_patterns.rs:44`, `probe_block_cost.rs:29`, `repro_pool_resize.rs:37`, `probe_fused_head.rs:150`, `probe_input16_head.rs:45`), then `#[ignore]` + `eprintln!` diagnostics (`probe_4k_perf.rs:655-714`, `probe_stats_reduce.rs:99-131`).
- **Exhaustive `ProcessParams` literals are duplicated everywhere**: 59 sites across 49 test files (ROADMAP Phase-1 finding, `docs/overview/ROADMAP.md:3001`; e.g. the 27-field literal at `probe_4k_perf.rs:243-270`, `probe_stats_reduce.rs:41-68`, `test_mnn_engine.rs:99-123`).
- **`tests/common/` is nearly empty of shared infrastructure**: `tests/common/mod.rs` (60 lines) provides exactly one function, `register_rectifier_engine()` (:47-59, plugin `EngineHost` registration). **It does not hardcode MNN** (no MNN references anywhere in it) — but it also provides no engine construction, no frame generation, no param construction, no assertions. Only 3 of 93 test files use it: `test_rectifier_integration.rs:3`, `bench_neural_controller.rs:3`, `test_neural_controller_onnx.rs:3` (all `mod common;`).
- **`tests/mnn/` is dead code**: 4 files (`test_e2e_isp_pipeline.rs`, `test_mnn_per_block_profiling.rs`, `test_unpack_mnn_performance.rs`, `test_warp_vulkan.rs`) added by `8d58df29` as near-copies of the top-level tests (the e2e copy already differs). Cargo auto-detects only top-level `tests/*.rs`; there are **zero `[[test]]` entries** in `cam-isp/Cargo.toml` today (the parallel agent is adding them), so `tests/mnn/*.rs` is not compiled by any current command. The ROADMAP entry treats `mnn/*` as "keep MNN-gated" — in reality it currently gates nothing.
- **Genuinely engine-free tests exist** (pure ONNX/graph analysis, no engine at all): `test_new_blocks.rs`, `test_proptest.rs`, `test_property_pipeline.rs`, `test_pipeline_builder_methods.rs`, `test_unpack_bayer_logic.rs`, `test_unpack_bayer_fp16.rs`, `probe_whole_chain.rs` (dumps the MED chain, no engine), `probe_fusion_map.rs`, `probe_noop_nodes.rs`, `probe_op_inventory.rs`, `probe_multi_output.rs`, `probe_opset_coverage.rs`, `probe_ccm_sanity.rs`, `test_golden_image.rs` (sensor-corpus loader at `fuzz/testdata/sensors`; engine usage beyond the loader not fully verified — inspect before any suite-wide change), `bench_tract_models.rs` (uses `tract-onnx` directly, not the engine, :5), `test_ort_validation.rs` (`ort` feature, :9).
- **Stale ignore reasons already drift**: `pipeline_test.rs:71` marks a `CpuEngine` test `#[ignore = "runs real MNN inference"]` — the reason is wrong (CPU runs no MNN). `probe_bayer_patterns.rs:101` ignores with "renders all four Bayer patterns at 2592x1940" but `render()` is 256×192 (:29). Any parameterization work should fix reasons as it touches tests (AGENTS.md §3 requires real blocker text in ignore reasons).

### 1.4 CI reality check

- CI runs **only `--lib` unit tests** for cam-isp: rectifier-only job `cargo test -p cam-isp --lib --features rectifier` (`.github/workflows/ci.yml:312-314`); with-MNN job `--lib --features "rectifier mnn"` (:533-541) plus one **non-blocking** integration step `cargo test --test test_mnn_engine --features mnn -- --ignored --nocapture || true` (:545-553). Doc tests at :323, :557. Lint loops are `--lib` (:61-66, :241-246).
- **Integration tests under `tests/` are neither run nor compiled by CI today** (the test-build steps are `--no-run --lib`, :630-636). `--all-targets` appears nowhere in ci.yml. The parallel agent's `[[test]] required-features` work targets `cargo check -p cam-isp --all-targets --features rectifier` (ROADMAP:3016-3018: examples-gate landing is *blocked on* gating the ~70 MNN-bound tests).
- Consequence: the pilot's CI value is (a) compile-gate coverage and (b) a *new* step to actually run the hermetic CPU arms — neither exists today.

---

## 2. Classification: truly-MNN vs engine-agnostic-features

Based on full reads of `test_e2e_isp_pipeline.rs`, `probe_4k_perf.rs`, `probe_stats_reduce.rs`, `test_warp_vulkan.rs`, `test_mnn_engine.rs`, `probe_stats_cascade.rs`, `probe_bayer_patterns.rs`, `tests/common/mod.rs`, and grep-level inspection of the rest (MNN-reference counts per file).

### Truly-MNN — keep `mnn`-gated, do NOT parameterize

| File | Why (evidence) |
|---|---|
| `test_mnn_engine.rs` (1060 lines, 26 MNN refs) | Tests MNN itself: `MnnEngine::new/set_model_path/prepare/run_prepared/finish` (:76-80, :155-203), `mnn_converter` (:19), `model_input_type` (:825-837), dummy-AHB glue (:921-1017), uninitialized-engine error (:1020-1060). The canonical contrast case. |
| `test_mnn_per_block_profiling.rs` | `MnnInterpreterSafe::from_file`, `create_session(Vulkan, 4, true)`, `mnn_run_with_output` FFI (:10-12, :36-38, :74-80). Tests MNN session profiling. |
| `test_e2e_isp_pipeline.rs` | **Corrects the ROADMAP's assumption**: this file is *mostly truly-MNN*, not an engine-agnostic e2e. It verifies the MNN toolchain: Python ONNX gen (:32-60), `convert_onnx_to_mnn` (:63-66), `mnn_run_host_tensors` + `MnnBackendType::Vulkan` FFI (:73-87), expected-pixel assertions (:242-256). Only `test_heavy_profile_mnn_convert` (:284-335, conversion smoke) and `test_fp16_output_display_block` (:340-397, pure block/ONNX — already runs ungated) are not MNN-runtime tests. |
| `test_warp_vulkan.rs` | Tests MNN Vulkan's GridSampler via FFI: Python warp-ONNX gen (:17-45), convert (:48-51), `mnn_run_host_tensors` (:54-165). Its stated purpose is "standard ONNX GridSampler runs natively on Vulkan" (:4-6) — an MNN-backend claim. Warp-through-`IspEngine` is **not** a viable multi-engine pilot: burn returns `Unsupported` (cam-burn engine.rs:979-984), tract ignores the block (:800), CPU ignores it (internal warp instead), MNN's `warp_engine` is mnn-feature-only. |
| `test_ahb_rebind_glue.rs`, `test_fused_vulkan_session.rs`, `test_fused_vulkan_real_ahb.rs`, `probe_ahb_input_ds.rs` | MNN Vulkan session/AHB FFI (`mnn_sys`, `mnn_import_ahb_as_device_memory`, `MnnInterpreterSafe`); android-gated and/or `#[ignore]` with real reasons (`test_ahb_rebind_glue.rs:1, :390-392`). |
| `probe_fp16_storage.rs`, `probe_fp32_budget.rs`, `probe_fused_fp32.rs`, `probe_normalize_at_display.rs`, `probe_precision_choice.rs`, `test_parallel_submission.rs` | Test MNN session/precision behavior (`chain_has_fused_op` precision decision is MNN-specific; fp16 storage is an MNN session property). |
| `probe_isp_contract.rs`, `probe_op_inventory.rs`, `probe_primitive_workgroup.rs` | Contract/coverage analysis of the ONNX→MNN-Extra→VulkanFuse→shader chain and MNN source (file headers :1-10 each). |
| `test_unpack_mnn_performance.rs`, `test_mnn_heavy_profiler.rs` | MNN performance/profiler-build tests (name + headers). |
| `tests/mnn/*` (4 files) | Dead copies (see §1.3); ROADMAP wants them MNN-gated — they currently compile under nothing. Recommend the parent decide: delete, or keep as the MNN-only staging dir once `[[test]]` entries exist. |

### Engine-agnostic features, MNN-hardcoded driver — parameterization candidates

| File | Feature tested | Driver hardcode |
|---|---|---|
| `probe_4k_perf.rs` (714 lines) | 4K throughput per profile, stats on/off, dual-engine | `MnnEngine::with_pool_size(Vulkan, 2)` :221; `DualGpuEngine` of two MnnEngines :336-351; MNN-only phase timing :152-180 |
| `probe_stats_reduce.rs` | stats box-average reduction cost + invariance | :37 |
| `probe_stats_cascade.rs` | shared stats downscale invariant (`check_extent_monotonicity` — engine-free part :21-42 — + render :44-106) | :55 |
| `probe_4k_stats_shared.rs`, `probe_4k_stats_split.rs`, `probe_stats_cost.rs`, `probe_stats_interval.rs`, `probe_stats_switch.rs`, `probe_stats_tap_width.rs`, `probe_stats_build.rs` | stats family | `MnnEngine::with_pool_size` / `select_engine_by_name("mnn_vulkan")` |
| `probe_bayer_patterns.rs` | **real assertions**: same scene under 4 Bayer patterns within 5%/10% relative tolerance (:127-140) | `select_engine_by_name("mnn_vulkan")` :44 |
| `probe_block_cost.rs`, `probe_speed_levers.rs`, `probe_op_overhead.rs`, `probe_op_vs_bandwidth.rs`, `probe_med_chain.rs`, `probe_med_aux.rs`, `probe_med_timing.rs` | per-stage cost | select-by-name |
| `probe_controller_loop.rs`, `probe_controller_tuning.rs`, `probe_lsc_post_cfa.rs`, `probe_tail_downscale_fused.rs`, `probe_unpack_blc_fused.rs`, `probe_post_ccm_downscale.rs`, `probe_float_rgb.rs`, `probe_fused_profile.rs`, `probe_fusion_candidates.rs`, `probe_fusion_stepwise.rs`, `probe_isp_stepwise.rs`, `probe_isp_ccm_bindings.rs`, `probe_app_fused_display.rs`, `probe_black_frame.rs`, `probe_direct_opset.rs`, `probe_enable_fused_stages.rs`, `probe_whole_pipeline.rs`, `probe_tail_stage_cost.rs`, `probe_fused_head.rs`, `probe_fused_int32.rs`, `probe_input16_head.rs`, `probe_profile_compare.rs`, `repro_pool_resize.rs`, `probe_4k_drift.rs`, `probe_4k_dual.rs`, `probe_4k_prep.rs`, `probe_4k_stages.rs`, `probe_wb_fused.rs` | profile/block/pipeline behavior | same two forms |
| `pipeline_test.rs` | CpuEngine e2e + controller convergence (already CPU-driven, :10, :78-98) | none — **the best existing e2e template**; stale ignore reasons to fix |

### Engine-free (leave alone)

`test_new_blocks.rs`, `test_proptest.rs`, `test_property_pipeline.rs`, `test_pipeline_builder_methods.rs`, `test_unpack_bayer_logic.rs`, `test_unpack_bayer_fp16.rs`, `test_unpack_performance.rs`, `test_unpack_perf_logging.rs`, `probe_whole_chain.rs`, `probe_fusion_map.rs`, `probe_noop_nodes.rs`, `probe_multi_output.rs`, `probe_opset_coverage.rs`, `probe_ccm_sanity.rs`, `probe_isp_op_audit.rs`, `probe_isp_shader_audit.rs`, `probe_isp_bindings_audit.rs`, `test_golden_image.rs` (verify engine usage first), `bench_tract_models.rs`, `test_ort_validation.rs`, `test_rectifier_integration.rs` / `bench_neural_controller.rs` / `test_neural_controller_onnx.rs` (rectifier-plugin tests via `common/`).

---

## 3. Recommended parameterization mechanism

**Recommendation: declarative per-engine test macro + shared capability helper + env-var override (option b + c hybrid, with (a) as a filter layer only).**

Shape (sketch for the brief's implementers; exact syntax is theirs to finalize):

```text
engine_probe! {
    name: stats_reduce,
    engines: [cpu, mnn_vulkan],          // declared matrix
    ignore: "requires MNN Vulkan device", // per-engine ignore reasons where needed
    run(|engine: Box<dyn IspEngine>, caps: &EngineSpec| { ... });
}
```

which generates one `#[test] fn stats_reduce__cpu()` / `stats_reduce__mnn_vulkan()` per declared engine, each:
1. ensuring registration (`cam_isp::init()` + Once-guarded plugin registration, §5),
2. resolving the engine by **exact** name from the registry (`select_engine_by_name` is partial-match, engine.rs:835-837 — the helper should match exactly or document the partial semantics),
3. checking the static capability table (§4) and skipping-with-reason when a declared capability is absent,
4. honoring `SOFTISP_TEST_ENGINES=cpu,mnn_vulkan` (comma list; unset = run all declared+registered engines) as a runtime filter that early-returns with a printed SKIP for non-selected engines.

**Why this over the alternatives:**

- **(a) env-var-only** rejected as the primary mechanism: one `#[test]` name covering N engines gives terrible failure isolation in CI output, makes per-engine `#[ignore]`/capability attributes impossible to express statically, and leaves the no-env-var default ambiguous. Keep env var purely as an opt-in *narrowing* filter (device sessions: `SOFTISP_TEST_ENGINES=mnn_vulkan cargo test --test probe_stats_reduce --features mnn -- --ignored --nocapture`, extending the existing `--ignored --nocapture` convention in every probe header, e.g. `probe_4k_perf.rs:11-13`).
- **(b) alone** is right for test naming/isolation but insufficient without (c): the macro needs a place to get engines, capability flags, and shared frame/param construction — hence the helper module.
- **(c) alone** (helper returns an engine by name) leaves each test hand-rolling the engine loop — exactly the duplication the suite suffers from today.
- **Runtime `select_engine()` as the default driver is rejected**: in the with-MNN job it picks MNN (priority 99 > CPU 70, engine.rs:819-823) and the test would silently try Vulkan on a GPU-less CI runner. Production already guards against this class of mistake — `engine_loader::is_test_only_engine` excludes `direct_vulkan*` and `cpu` from auto candidates unless requested (matrix doc §1, `anw/src/engine_loader.rs:224-227`) — the test helper should follow the same principle: **declared-and-registered, GPU engines only when the test explicitly declares them and marks them device-ignored**.
- **tract/burn inclusion mechanism**: dev-dependencies `cam-tract` / `cam-burn` in `cam-isp/Cargo.toml` (dev-dep cycle is Cargo-legal; `cam-rectifier` precedent at Cargo.toml:27), registered through the same `EngineHost` pattern as `tests/common/mod.rs:19-44` calling `cam_tract::softisp_tract_register` / `cam_burn::softisp_burn_register`. Both are host-green today (cam-tract 30/30, cam-burn 61/0/1→70/0/1 per readiness doc §1 / ROADMAP status), so they are viable hermetic drivers. **Defer to phase 2**: it adds compile time and a burn feature-surface question (wgpu/vulkan defaults; only `burn_cpu` is unconditionally registered, cam-burn engine.rs:1427-1433). Phase 1 matrix: `cpu` (always) + `mnn_vulkan` (with-MNN builds only).

**Default (no env var) behavior, made explicit:** run every declared engine that is (1) registered in this process, (2) not device-only unless the generated test carries the declared `#[ignore]`. In the rectifier-only job that means CPU arms only; in with-MNN builds, CPU + MNN arms (MNN arms `#[ignore]`d as today since CI runners have no Vulkan device).

---

## 4. Capability / skip convention

Engines legitimately differ; the convention must make "passes on every engine it declares" true by construction, with the skip *visible*:

1. **Static capability table in the helper** (not runtime probing — `IspEngine` has no warp/stats-query method; `capabilities()` only covers image/stats/coefficients, engine.rs:407-434):
   ```text
   EngineSpec { name, graph_engine: bool,        // CPU = false (cpu.rs:92-106)
                warp_block: Supported|Ignored|Unsupported,  // MNN Supported; tract Ignored (:800); burn Unsupported (engine.rs:979-984); CPU Ignored
                stats_aux: bool,                  // all five fill it (cpu.rs:441-447; MNN via graph; tract/burn via readback)
                phase_timing: bool,               // MNN only (probe_4k_perf.rs:152-180)
                device_required: bool }           // mnn_vulkan (Vulkan), direct_vulkan, burn_wgpu/vulkan
   ```
2. **Two-tier handling inside a generated test:**
   - *Declared-capability missing* → print `SKIP <test> [<engine>]: <reason>` and return (green pass). Never panic on a capability gap.
   - *Runtime `Unsupported`* → match `IspError::Unsupported(_)` (cam-types/src/error.rs:48-49) only where the engine genuinely returns it at runtime (burn warp); treat as skip-with-reason, not failure. Any *other* error is a real failure.
   - *Weaker-assertion tier*: for engines where a feature is `Ignored` (tract warp, CPU graph-agnosticism), the test asserts the engine still produces a valid non-empty frame (the `expected_frame_bytes`-style check already used at `test_mnn_engine.rs:53-62`) rather than the feature-specific assertion.
3. **Numeric expectations are per-engine tables, never cross-engine equality**: `fn expectation(engine: &str) -> Option<Exp>` where `None` = report-only. Probe tests that only print (the overwhelming majority — `probe_4k_perf.rs:467-499`, `probe_stats_reduce.rs:108-135`) stay report-only; assertion-bearing tests use relative tolerances per engine (the `probe_bayer_patterns.rs:127-140` 5%/10% pattern is the template, extended per engine because fp16 storage / fused `isp.*` ops shift means across backends).
4. **Ignore reasons must quote the real blocker** (AGENTS.md §3): generated tests inherit the declared reason per engine arm; fix the stale ones touched (`pipeline_test.rs:71`, `probe_bayer_patterns.rs:101`).

---

## 5. `tests/common/` change sketch

**Current state** (`tests/common/mod.rs`, 60 lines): one function, `register_rectifier_engine()` (:47-59) — a `Once`-guarded `EngineHost` registration of the rectifier rlib plugin. **No MNN hardcode** (verified by full read). No engine construction, no frame generation, no param building, no assertions. Used by only 3 rectifier tests (§1.3).

**Proposed additions** (keep `mod.rs` as the include point; add submodules so existing `mod common;` users are unaffected):

- `common/engines.rs`:
  - `register_test_engines()` — `cam_isp::init()` + Once-guarded `softisp_tract_register` / `softisp_burn_register` / rectifier registration (phase 2; phase 1 = init + rectifier only). Must stay `#[cfg]`-free at module top level (no `mnnengine` imports) so it compiles under `--features rectifier` alone; feature-gated registration lives *inside* function bodies (the `lib.rs:165-172` pattern).
  - `engine_spec(name) -> &'static EngineSpec` — the static table (§4).
  - `make_engine(name) -> Result<Box<dyn IspEngine>, EngineUnavailable>` — exact-name registry lookup after `register_test_engines()`; `EngineUnavailable` distinguishes "not registered in this build" (→ skip) from "build failed" (→ fail).
  - `selected_engines(declared: &[&str]) -> Vec<String>` — env-filter (`SOFTISP_TEST_ENGINES`) + registration intersection.
- `common/frames.rs`: the duplicated synthetic-frame generators — the 4K ramp (`probe_4k_perf.rs:230-241` and its duplicate at :355-366), the XOR patterns (`test_mnn_engine.rs:89-97`), and a re-export/wrapper of `cam_isp::synth_bayer` (`cam-isp/src/synth_bayer.rs`, already used at `probe_stats_reduce.rs:40`).
- `common/params.rs`: `default_params(w, h, buf) -> ProcessParams` + a builder for the common overrides (`output_format`, `stats_downscale_max`, `bayer_pattern`). This amortizes the **59 exhaustive-literal sites across 49 files** (ROADMAP:3001) and pre-positions the suite for the zero-copy `IspIo` API change (the same Phase-1 finding lists `ProcessParams` as breaking-at-61-sites; ROADMAP:2962+ zero-copy block) — landing this helper *before* zero-copy phase 1 is the cheap path.
- Keep `register_rectifier_engine()` exactly as is.

**Compile-trap guard:** the helper module must not import any `mnn`-gated item at top level; MNN-specific registration/expectations go behind `#[cfg(feature = "mnn")]` inside functions. Tests that declare `mnn_vulkan` keep their file-level or target-level `required-features = ["mnn"]` gating where the *test body* touches MNN APIs; a pure-`IspEngine`-API test needs no mnn gate to compile (that is the whole point — the MNN arm resolves at runtime from the registry).

---

## 6. Pilot test list (templates) with refactoring sketches

Five slots; per-test effort assumes one implementation subagent + central verification.

### P1 — `probe_stats_reduce.rs` (stats template; 136 lines) — ~0.5 day
- **Before:** `#![cfg(feature = "mnn")]` (:10); `MnnEngine::with_pool_size(MnnBackend::Vulkan, 2)` (:37); runs 8 warmup + 11 timed frames (:70-79); reads `aux.stats_measured` / `aux.calibration_stats` (:94-95); prints a table, no hard assertions (:108-135).
- **After:** drop the file-level mnn gate; `engine_probe! { engines: [cpu, mnn_vulkan], ignore per mnn arm }`; engine from `make_engine`; frames/params from `common/frames.rs` + `common/params.rs`; per-engine expectation: CPU fills `stats_measured: true` natively (cpu.rs:441-447), MNN from graph stats blocks — assert `measured == true` for both, print means/calib per engine, **no exact-value pinning** (the test's own contract is "means are what the controller consumes", :132-135). The engine-free invariant half (`GraphComposer::check_extent_monotonicity`, as in `probe_stats_cascade.rs:21-42`) stays engine-free and ungated.
- **Declares:** cpu (hermetic, CI-runnable if runtime allows — 1296×970 CPU may be slow; add `STATS_W/STATS_H`-style env overrides following `probe_4k_perf.rs:32-37, :535-537`), mnn_vulkan (device-ignored).
- **Propagates to:** `probe_stats_cascade.rs`, `probe_4k_stats_shared.rs`, `probe_4k_stats_split.rs`, `probe_stats_cost/interval/switch/tap_width/build` (same skeleton; ~0.25 day each after P1).

### P2 — `probe_bayer_patterns.rs` (assertion-bearing e2e-correctness template; 148 lines) — ~0.5 day
- **Before:** `select_engine_by_name("mnn_vulkan")` (:44); real assertions — pattern invariance within 5% R / 10% B relative tolerance (:127-140); `#[ignore = "renders all four Bayer patterns at 2592x1940"]` (:101) but `render()` is 256×192 (:29) — stale reason.
- **After:** `engines: [cpu, mnn_vulkan]`; per-engine tolerance table (CPU's fixed 16-stage pipeline vs MNN's FUSED/MED graph will differ in absolute means; the *invariance* assertion is the engine-agnostic property and should hold for all graph engines — CPU's pattern handling is its own code path, cpu.rs:143-465); fix the ignore reason or un-ignore at 256×192 (fast enough for CI CPU runs — this is the recommended first *actually-running* CI arm).
- **Why it matters:** it is the only probe with cross-engine-meaningful assertions, so it stress-tests the per-engine expectation convention (§4.3) early.

### P3 — `probe_4k_perf.rs` (perf/probe template; 714 lines) — ~1 day
- **Before:** MNN driver at :221 and :336-351 (dual); MNN-only phase telemetry at :152-180 (`aux.timing`); 9 `#[ignore]` tests (:655-714); `PERF_W/PERF_H/PERF_FRAMES` env overrides already exist (:32-37, :535-537).
- **After:** `run_single`/`run_dual` gain an engine-factory parameter instead of the hardcoded `MnnEngine::with_pool_size` (:203-226, :319-349); `engines: [cpu, mnn_vulkan]`; **report-only stays report-only** (perf probes measure, they don't gate — keep the `eprintln!` tables); phase-timing columns gated on `EngineSpec::phase_timing` (MNN-only); the `DualGpuEngine` arm (:319-442, :581-613) stays MNN-gated (it exists to split MNN stats readback; `DualGpuEngine` itself takes `Box<dyn IspEngine>` pairs, `cam-isp/src/dual_engine.rs`, but the test builds two MnnEngines).
- **Expected skips:** all CPU arms skip the phase-timing printout; all arms honor `PERF_*` overrides; every generated test stays `#[ignore]` in CI (4K CPU runs are minutes-long; device/local only initially).
- **Largest file, mostly mechanical** — good template for the bulk phase because it exercises every helper facet (frames, params, engines, capability gating, env overrides).

### P4 — `pipeline_test.rs` (engine-agnostic e2e template; the *real* e2e) — ~0.5 day
- **Correction to the task brief:** `test_e2e_isp_pipeline.rs` is **not** a good parameterization pilot — it is genuinely MNN (Python ONNX gen + `convert_onnx_to_mnn` + `mnn_run_host_tensors` FFI, :32-87); classify it truly-MNN (§2). The engine-agnostic e2e already exists in `pipeline_test.rs`: CpuEngine-driven controller/pixel tests (:10, :70-120).
- **Before:** CpuEngine hardcoded (:78, :109); two stale `#[ignore = "runs real MNN inference"]` reasons (:71, :102) on CPU tests.
- **After:** `engines: [cpu, mnn_vulkan]`; fix the ignore reasons (AGENTS.md §3: quote the real blocker — for the MNN arm it is "requires MNN Vulkan device"; the CPU arms should be **un-ignored** and CI-run: 4×4/8×8 frames are milliseconds even on CPU). This becomes the pilot's green-CI proof point: a parameterized test that actually runs and passes in the rectifier-only job.

### P5 — `test_mnn_engine.rs` (deliberate contrast; no refactor) — 0 effort
- Stays exactly as is: MNN-internal API throughout (`MnnEngine::new/set_model_path/prepare/run_prepared/finish`, `mnn_converter`, AHB glue, :76-80, :155-203, :921-1017). It is the template for "what NOT to parameterize" and the reference for the truly-MNN classification. Only change: whatever the parallel agent's `[[test]] required-features = ["mnn"]` gating does to it.
- **Warp slot:** `test_warp_vulkan.rs` stays truly-MNN (§2). If the parent wants a warp template anyway, the only viable one is a **new small CpuEngine warp smoke test** (set `warp_grid` in `ProcessParams`, exercise cpu.rs:31's internal `warp_image` path) — ~0.25 day, new file, not a refactor. Recommend deferring: warp-through-`IspEngine` has no second engine to regression-test today (burn Unsupported, tract ignores).

**Phase 2 (after pilot lands):** tract/burn dev-deps + registration (§3); then sweep the remaining ~30 profile probes (P1/P3 skeletons make each ~0.25 day); fix stale ignore reasons suite-wide as touched.

---

## 7. CI integration plan

**No new job.** Two existing jobs, two small step additions:

1. **Compile gate (both jobs).** Once the parallel agent's `[[test]] required-features` lands, add to the rectifier-only test job (after ci.yml:314): `cargo test -p cam-isp --tests --no-run --features rectifier` — proves every ungated test target compiles without `mnn`. Add the mirror to the with-MNN job (after :541): `cargo test -p cam-isp --tests --no-run --features "rectifier mnn"`. This is the gate the ROADMAP examples-gate entry (ROADMAP:3016-3018) is blocked on; the parameterized tests are what make it pass.
2. **Hermetic run (rectifier-only job).** After P4 lands: `cargo test -p cam-isp --test pipeline_test --features rectifier` (and P2's fast CPU arm) — actually *runs* engine-agnostic tests on CPU, hermetically (AGENTS.md §3: CPU path, no GPU/network). Keep it scoped to the pilot's un-ignored fast tests; do not add the slow probes until runtime is measured (add `PERF_*`/size env overrides first, P1/P3).
3. **With-MNN job:** the same `--tests` steps compile the MNN arms; the MNN-generated tests stay `#[ignore]` (no Vulkan device on runners), so nothing GPU-related enters the hermetic path. The existing non-blocking `--test test_mnn_engine --ignored || true` step (:545-553) is unchanged — and is itself a candidate for a follow-up ROADMAP todo (a `|| true` step can never fail CI; decide whether it should be blocking or removed).
4. **Device/local convention** (documented in each pilot header, extending the existing run-command comments): `SOFTISP_TEST_ENGINES=mnn_vulkan cargo test -p cam-isp --test <probe> --features mnn -- --ignored --nocapture --test-threads=1` (the `--test-threads=1` Vulkan-queue-race caveat is already documented at `test_e2e_isp_pipeline.rs:16`).

---

## 8. Risks + open questions for the parent

**Risks**

1. **Auto-selection trap.** A helper that defaults to `select_engine()` would pick MNN (99) over CPU (70) in with-MNN builds and attempt Vulkan on GPU-less runners. Mitigation: declared-and-registered matrix only (§3); mirror `engine_loader::is_test_only_engine`'s exclusion principle (matrix doc §1).
2. **`IspFrame::aux` semantics differ per engine.** Phase timing is MNN-only (`probe_4k_perf.rs:152-180`); `stats_measured`/`calibration_stats` are filled by every engine but from *different* code (CPU's own 16-stage stats, cpu.rs:441-447, vs MNN graph stats blocks vs tract/burn readback). A stats probe "passing" on CPU does not validate the profile's stats blocks — it validates CPU's stats path. The parent should decide whether that counts as the same test (recommended: yes — it regresses the engine's observable contract) or needs a separate CPU-specific variant.
3. **Numeric drift across engines.** fp16 storage, fused `isp.*` ops vs primitive opsets, and per-engine tone paths shift frame means; only *relative/invariance* assertions (probe_bayer_patterns pattern) survive parameterization. Never port exact-value pins into parameterized tests.
4. **Compile-time feature traps.** A "cpu" test that transitively pulls `cam_isp::mnnengine` (directly or via a shared helper) breaks `--all-targets` without `mnn` — the exact failure class of the examples-gate block (ROADMAP:3016). Mitigation: helper stays cfg-free at top level (§5); target-level `required-features` as backstop.
5. **Flaky GPU leakage.** All MNN Vulkan tests are `#[ignore]` + device-only today; the parameterization must not un-ignore any MNN arm by accident (generated tests inherit declared ignore reasons; CI runs only un-ignored CPU arms).
6. **`ProcessParams` churn collision.** The zero-copy PENDING block (ROADMAP:2962+, Phase-1 finding at :3001) will touch all 61 exhaustive-literal sites including 59 in tests. Land `common/params.rs` *before* zero-copy phase 1 so the coordinated update shrinks to the helper; coordinate sequencing with the zero-copy owner.
7. **`select_engine_by_name` partial matching** (engine.rs:835-837): `"mnn_vulkan"` matches `mnn_vulkan_a/b`; a future engine name could substring-collide. Helper should exact-match or pin the semantics.
8. **Dead `tests/mnn/` copies** will silently diverge if the top-level tests are refactored (the e2e copy already differs). Cargo compiles neither today.
9. **Registry poisoning cascade:** `register_engine` panics on a poisoned mutex (engine.rs:731-733); a panicking engine test could cascade into others in the same binary. Pre-existing, not worsened, but the helper's Once-registration should not re-register per test.
10. **tract golden isolation:** `0x29d5e7f9d85ff925` lives in cam-tract's lib tests (`cam-tract/src/engine.rs:2971-3009` area), **not** in any cam-isp test — parameterizing cam-isp tests cannot move it. Do not import that golden into cam-isp tests (cross-crate golden sharing couples the crates' release cadences); if a tract-arm output check is wanted, use loose tolerances against tract's own host-test semantics.
11. **CI runtime:** CPU arms at 1296×970/4K are minutes-scale on CI runners; only 4×4/8×8/256×192 arms go un-ignored initially, and size env overrides land with P1/P3.

**Open questions for the parent** — answered in "Parent decisions" below.

---

## Parent decisions (2026-12-20)

1. **Default engine set:** approved as proposed — *declared ∩ registered ∩ (non-device OR explicitly device-ignored)*; `select_engine()` is never the default driver.
2. **Phase-1 matrix:** `cpu + mnn_vulkan` only; tract/burn dev-deps deferred to phase 2 (burn host feature-surface check is phase-2 prerequisite work).
3. **`tests/mnn/` dead copies:** decide together with the `[[test]]` gating work (recorded as a ROADMAP follow-up); default recommendation: delete in the same commit that wires real gating, since cargo compiles them under nothing today.
4. **CPU-arm validity of stats/e2e probes:** yes — a CPU arm regresses the engine's observable contract (`stats_measured`/pixels), and CPU declares `graph_engine: false` with the §4.2 weaker-assertion tier for graph-specific assertions.
5. **ci.yml:553 `|| true` step:** follow-up `ci:` todo (recorded in ROADMAP), not touched by the pilot.
6. **Sequencing:** `common/params.rs` lands BEFORE any zero-copy `ProcessParams` change (recorded as a dependency in ROADMAP).
7. **Warp:** no warp pilot; a new CpuEngine warp smoke test is optional later (deferred).
8. **Implementation scope for the first pilot run (minimum-green):** `tests/common/{engines,frames,params}.rs` + `engine_probe!` macro + P1 (`probe_stats_reduce`) + P4 (`pipeline_test`) only; P2/P3 follow as a second run after the helpers are verified. ci.yml steps are added by the parent at landing time (after the gating branch lands), not by the pilot.
9. **Macro shape evolved during implementation (landed form):** `need:` is a **per-engine-arm typed closure** (`need: { |spec: &common::engines::EngineSpec| spec.stats_aux }`), not the §3 sketch's top-level ident list — a metavariable bound outside the engine repetition cannot drive a transcriber group nested inside it (repetition-count mismatch), so the per-arm binding mirrors `ignore:`. Run-closure parameters carry **explicit types** (inference does not flow through the macro's immediate-call position). The `<name>__<engine>` family shape requires `#[allow(non_snake_case)]` on the generated fns. Function arguments do not auto-deref: passing a `Box<dyn IspEngine>` to a `&mut dyn IspEngine` parameter needs an explicit `&mut *engine`.