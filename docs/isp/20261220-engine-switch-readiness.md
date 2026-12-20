# Engine-switch readiness: flipped LITE profile (docs-only, UNVERIFIED)

**Status:** read-only decision-support document. NO Rust code touched; no `cargo build/check/test/clippy` run (subagent per AGENTS.md §1.10). All claims derived by reading sources in worktree `agent-engine-switch-readiness` @ origin/master 52cb4c7a (flip `agent-lite-packed-flip` + burn binding follow-ups already LANDED on this tree). Tagged VERIFIED (file:line, read) / INFERRED / NEEDS-DEVICE-TEST.

## Purpose

Decide, per inference engine, whether it can run the **flipped LITE** profile (`PipelineProfile::LITE.use_gpu_split_head = true`, graph input `"raw_frame"` `[1,1,H,W/2]` INT32 verbatim, ops BitwiseAnd×2/BitShift×1/Cast×2/Div×2/Concat/Conv/Sub; params `isp_unpack32_blc_blc_vals/max_val/cfa_w/cfa_b`), what is validated, what still needs a device test, and the recommendation for the perf goal (engine switch is the #1 lever: tract ~430-445 ms inference steady / 490-575 ms total vs burn_wgpu ~167-178 ms vs mnn_vulkan ~87-95 ms on Adreno 642L).

The flip is landed and centrally verified: cam-burn 61/0/1, cam-isp 975/0/6, cam-tract 30/30 golden `0x29d5e7f9d85ff925` HELD, onnx-ir-burn-ir 15/15, anw 105/0/1, clippy `-D warnings` 0, fmt clean (ROADMAP "LITE declares the shared packed32 gpu_split head (B2a follow-up)"). Device verification of the burn side is pending the deploy.

## 1. Readiness matrix (post-flip, post-telemetry)

| Engine | Can run flipped LITE? | Evidence | Validated | Perf projection | Needed / unknown | Device test to settle it |
|---|---|---|---|---|---|---|
| **tract** | **YES** | LITE const declares `use_gpu_split_head: true` (`cam-isp/src/profile/mod.rs:334`); `preview.rs` routes `tract`→LITE (`anw/src/app/preview.rs:66-76`); `cam-tract` `profile_blocks` sets the flag (`cam-rust/cam-tract/src/engine.rs:1620`); verbatim `[1,1,H,W/2]` I32 `frame_tensor` arm; vendored tract-wgpu `bitand`/`shiftright`/I32→F32-cast kernels | Host: cam-tract 29/29 golden held; device: packed-INT32 GPU-split path ran on Adreno, "display output is smooth" every frame (TRACT_THROUGHPUT_ANALYSIS.md §6) | ~430-445 ms inference (plan.run only), steady; earlier total 490-575 ms; CPU≈Wgpu (~440 ms both) → graph/device-bound, not executor-bound (TRACT_THROUGHPUT_ANALYSIS.md §2.1-2.4, §6) | None to run it. Further perf needs tract-internal work (fusion, head const-fold, decode out of timed window) — bounded ~300-350 ms ceiling (TRACT_PERF_OPTIMIZATION_ANALYSIS.md §2.7) | None for correctness. `softisp-tract-cpu=1` A/B already CLOSED (CPU≈Wgpu) |
| **burn** | **YES — code-complete for a device run** (NOT the production routing today) | `kind.rs::frame_input()` → `"raw_frame"` for Lite (and FUSED) (`cam-rust/cam-burn/src/pipeline/kind.rs:48-50`); `frame_input_verbatim()` true only for Lite (`:62-64`); `begin_gpu_input` stages `[1,1,H,W/2]` INT32 for LITE vs `[1,2,H,W/2]` otherwise (`pipeline/exec.rs:568-577`); `frame_tensor` reinterprets raw packed u16 LE as i32 row-major for LITE, no de-interleave (`:792-806`); onnx-ir-burn-ir BitwiseAnd/BitShift lowering arms; runtime-graph `int_op()`/`int_rank!` Int-executor arm | Host: cam-burn 61/0/1 (parity + engine tests + suite); LITE vulkan/wgpu engine tests are `#[ignore]` (device-gated, `engine.rs:1370-1407`) | burn_wgpu 167-178 ms @1080p (device telemetry, TRACT_THROUGHPUT_ANALYSIS.md §1) → ~2-3× faster than tract at LITE res | **Production routing gap:** `preview.rs` gives non-tract engines FUSED (`preview.rs:66-80`), so burn runs FUSED not LITE via the marker today; burn i32 arithmetic-shift + mask correctness + verbatim-staging byte layout on Adreno untested on device | Run LITE through burn on device (`primitive_chain(LITE)` path is exercised by `burn_engine_processes_raw_frame`; vulkan/wgpu variants `#[ignore]`). Compare output vs tract golden (value-identity expected); capture `mnn_inference` ms |
| **mnn** | **UNKNOWN** | MNN does **not** read `use_gpu_split_head` (no hits in `cam-mnn` or `cam-isp/mnnengine`; graph-shaped — runs whatever ONNX→MNN graph cam-isp builds); `InputMode::RawInt` passes INT32 verbatim (`mnnengine/layout.rs:79-102`, `staged.rs:662-703`, code/bits from `model_input_type` `:695-696`); `frame_input_name`/`model_input_type` fields (`mod.rs:140,145`) | Host: none for flipped LITE via MNN (no committed MNN graph uses BitwiseAnd/BitShift). Device: none | mnn_vulkan 87-95 ms (device telemetry) — best case **if** flipped LITE works through MNN; unknown whether LITE via MNN would be faster/slower than FUSED | **MNN Vulkan INT32 bit-op coverage is UNKNOWN from code.** Code assumes MNN Vulkan cannot run integer elementwise ops (`cam-isp/src/blocks/unpack.rs:7-10`, `mnnengine/mod.rs:220-222`) — but that assumption concerns the OLD host-split packed path, not the gpu_split head's `BitwiseAnd`/`BitShift`/`Cast`. Not statically resolvable (MNN is a prebuilt .so; op support is in its Vulkan backend, not repo source) | Run LITE+`use_gpu_split_head` through mnn on device; observe `runSession` success + output correctness vs tract golden. If MNN rejects `BitwiseAnd`/`BitShift` on INT32 → mnn **cannot** run flipped LITE |
| **cpu** | **YES** (not a graph engine) | `CpuEngine` ignores graph/head — `build` just stores `loaded=true`, `process` runs a fixed 16-stage pure-Rust pipeline on u16 pixels (per matrix survey `cam-isp/src/cpu.rs:92-106`, `143-465`) | Host: CPU engine is the always-registered fallback (priority 70) | No GPU; slow fallback. No projection (CPU-bound) | None — functionally unaffected by the flip | None |
| **direct_vulkan** | n/a (out of scope) | Own compute-shader path, not part of the MNN/tract/burn/cpu LITE decision (matrix §2) | — | — | — | — |

**Decision-critical cells:** MNN INT32 coverage = UNKNOWN (blocks mnn selection for flipped LITE); burn = code-complete but production-routed to FUSED, not LITE. tract is the only engine verified to run flipped LITE today (and it is the current engine).

## 2. MNN INT32 coverage — statically resolvable or device test?

**What the code shows.**
- `InputMode` enum (`cam-rust/cam-isp/src/mnnengine/layout.rs:79-102`): `SplitInt32`/`SplitInt16`/`SplitFloat` do the even/odd lane split on CPU; `RawInt`/`RawFloat` pass the buffer through. `RawInt` = caller pointer passthrough, width/dtype from the graph declaration (`staged.rs:662-703`, `:695-696` reads `model_input_type` for code/bits).
- The project's working assumption: "MNN's Vulkan backend cannot execute integer elementwise ops (Div/Mod/Sub) or INT16 casts" (`cam-rust/cam-isp/src/blocks/unpack.rs:7-10`); "MNN's Vulkan backend cannot run integer elementwise ops, so the engine splits the two u16 lanes on CPU" (`cam-rust/cam-isp/src/mnnengine/mod.rs:220-222`). **These concern the old host-split packed path (UnpackBlock), not the gpu_split head's `BitwiseAnd`/`BitShift`/`Cast`.** No committed MNN graph uses `BitwiseAnd`/`BitShift` (grep: only `normalize_blc_unpack32_cfa.rs` emits them, plus a negative test in `unpack_bayer_fp16.rs`).
- MNN does **not** read `use_gpu_split_head` and does **not** compose its own head for LITE — it is graph-shaped: the gpu_split head graph comes from `cam-isp` `build_blocks` because the LITE const declares the flag (`cam-isp/src/profile/mod.rs:334`). MNN's own fused head (`isp.unpack32_blc_normal_cfa`, MNN shader) is MNN's internal FUSED-path fusion mechanism, not LITE.

**Verdict:** NOT statically resolvable. Whether MNN's Vulkan converter/runtime accepts `BitwiseAnd`/`BitShift`/`Cast` on INT32 tensors is determined inside the prebuilt `libMNN*.so`, not in repo source. **Device test required.**

**Exact device test:**
1. Make the app route `mnn`→LITE (currently `preview.rs:66-80` gives non-tract engines FUSED; add a `mnn` branch building `PipelineProfile::LITE`, whose const already sets `use_gpu_split_head=true`).
2. `echo mnn > /sdcard/download/softisp-engine` (or `SOFTISP_ENGINE=mnn` / `setprop debug.softisp.engine mnn`), relaunch.
3. Observe `runSession` success/failure and output correctness vs the tract golden canary; capture the `mnn_inference` phase ms and `SOFTISP_VERBOSE=1` registration log.
4. If `runSession` rejects `BitwiseAnd`/`BitShift` on INT32 (or output is wrong) → mnn cannot run flipped LITE; engine switch must pick tract (or burn after routing burn→LITE).

## 3. Burn device-readiness

**Is burn + flipped LITE code-complete for a device run? YES.**
All burn-side binding fixes landed:
- `kind.rs::frame_input()` → `"raw_frame"` for Lite (matches the gpu_split head's `input_source` default) (`cam-rust/cam-burn/src/pipeline/kind.rs:48-50`).
- `BurnPipeline::frame_input_verbatim()` (true only for LITE) (`cam-rust/cam-burn/src/pipeline/mod.rs` + `pipeline/exec.rs:611-613`).
- `begin_gpu_input` stages `[1,1,H,W/2]` INT32 for LITE vs `[1,2,H,W/2]` for split heads (`pipeline/exec.rs:568-577`); the GPU-input fast path returns the same tensor, so host and GPU paths agree per head.
- `frame_tensor` reinterprets raw packed u16 LE bytes as i32 row-major for LITE (no de-interleave, same byte count as RAW16 source) vs even/odd split otherwise (`pipeline/exec.rs:792-806`).
- `anw/src/wgpu_input.rs`: `VerbatimPipeline` (packed32 row copy) + `check_verbatim_copy`; `GpuInputFill` enum selects Deinterleave vs Verbatim through one `fill` entry point.
- `anw/src/pipeline_runner/worker.rs`: `gpu_input: Option<GpuInputFill>`; variant chosen at first use from the byte count `begin_gpu_input` stages.
- onnx-ir-burn-ir `Node::BitwiseAnd`/`Node::BitShift` → `IntOperationIr` lowering arms + `binary_int` helper; runtime-graph executor `int_op()`/`int_rank!` Int arm.
- cam-burn 61/0/1 host-green (parity + engine tests + full suite). LITE vulkan/wgpu engine tests are `#[ignore]` (device-gated).

**Remaining gap (device-facing):**
1. Production routing: `preview.rs` builds LITE only for `tract`; burn/mnn/cpu get FUSED (`preview.rs:66-80`). So burn runs **FUSED, not LITE**, via the marker today. To evaluate burn+flipped-LITE specifically, the app must pass LITE to burn (a routing change in `preview.rs`), or the device test uses burn's own `primitive_chain(LITE)` path.
2. Device validation: burn i32 arithmetic-shift (sign extension) + `& 0xFFFF` mask correctness on Adreno/Vulkan; verbatim-staging byte layout (raw u16 LE pairs → i32 row-major); anw `VerbatimPipeline` fill matches `frame_tensor`; end-to-end LITE output value-identical to the tract golden (expected: the cam-tract golden `0x29d5e7f9d85ff925` held because the split is value-identical to the host-split path).

**What a burn device run would validate:** the three assumptions above — i32 shift/mask on silicon, verbatim byte layout, end-to-end LITE output vs golden — plus real burn_wgpu LITE latency (telemetry: burn_wgpu 167-178 ms @1080p reference; expect ~2-3× faster than tract at LITE res).

**How to switch to burn:** `echo burn > /sdcard/download/softisp-engine` (marker, `anw/src/app/engine_select.rs:14-29`, `ENGINE_FILE:29`), or `SOFTISP_ENGINE=burn`, or `setprop debug.softisp.engine burn`; default `"auto"` picks the highest-priority registered image engine (`candidate_names`, `engine_loader.rs:240`; `select_engine_by_name`, `preview.rs:51`). Priorities verified by device registration log: burn_wgpu/burn_cpu 120 > tract 110 > mnn_vulkan_a/b 99 > direct_vulkan 98/97 > CPU 70 (TRACT_THROUGHPUT_ANALYSIS.md §2.4, §6). All five factories register on this build, so `auto` would pick burn if the marker is removed.

**Telemetry to capture on a burn device run:** `mnn_inference` phase column before/after the switch (same run, not absolute numbers); `SOFTISP_VERBOSE=1` registration log to confirm which factory won; compare burn_wgpu ms vs tract ~430-445 ms.

## 4. Switch mechanics

**Marker/config chain (fully wired, no rebuild needed if the engine `.so` is staged):**
- `/sdcard/download/softisp-engine` marker file → `engine_name()` (`anw/src/app/engine_select.rs:14-29`), `ENGINE_FILE` at `:29`.
- Fallback `SOFTISP_ENGINE` env / `debug.softisp.engine` property → `crate::runtime_config::ENGINE` (`engine_select.rs:23-25`).
- Default `"auto"` → `select_engine_by_name(name).or_else(select_engine())` (`preview.rs:51-53`); a failed build falls through to the next candidate by priority (`preview.rs:328-344` per matrix).
- Registry: `cam_isp::engine::REGISTRY`, priority-negated `BTreeMap` so iteration yields highest priority first (`cam-rust/cam-isp/src/engine.rs:640-673`).

**Per-engine profile patching in `anw`:**
- `preview.rs:66-80`: `tract` → `PipelineProfile::LITE`; everything else → `PipelineProfile::FUSED`. `use_gpu_split_head` is now **owned by the profile const** (`cam-isp/src/profile/mod.rs:334`), not patched per engine — the runtime patch was removed from `preview.rs` (commit `ab57e91e`, "refactor(anw): remove redundant use_gpu_split_head runtime patch"). Remaining TODO marker at `preview.rs:88-91`.
- **Gap:** there is no mnn/cpu/burn analog that builds LITE. mnn/cpu get FUSED (cpu ignores the graph anyway); burn gets FUSED. To run flipped LITE on mnn or burn, `preview.rs:66-80` must be extended to route those engines to `PipelineProfile::LITE` (whose const already declares `use_gpu_split_head=true`). No flag selects the gpu_split head per engine beyond the profile const.
- Generic MNN flags only: `MNN_AHB_INPUT` (`mnnengine/mod.rs:265-266`), `SOFTISP_OUTPUT_AHB` (runtime_config). None select the gpu_split head.

## 5. Recommendation (decision-support, not a decision)

Given the perf goal (engine switch = #1 lever, ~300-450 ms headroom), the user's burn hint, and the unknowns:

**Suggested device experiments, in order:**

1. **Switch to burn via marker (lowest risk, highest confidence payoff).** `echo burn > /sdcard/download/softisp-engine`, relaunch, compare `mnn_inference` ms vs tract (~430-445 ms). burn is registered (priority 120), host-tested (cam-burn 61/0/1), and burn_wgpu telemetry is 167-178 ms @1080p → expect ~2-3× speedup (~170 ms) at LITE res. Reversible, marker-based, no rebuild. **Risk:** low. Caveat: production routing gives burn FUSED not LITE — but FUSED perf is what this lever measures, and it meets the perf goal.
2. **MNN flipped-LITE device test (highest payoff, highest risk).** Route `mnn`→LITE in `preview.rs` (one branch alongside `tract`), then `echo mnn > /sdcard/download/softisp-engine` and run. If MNN accepts the gpu_split head's `BitwiseAnd`/`BitShift`/`Cast` on INT32, mnn_vulkan 87-95 ms → ~5× speedup (~90 ms), the best payoff. If `runSession` rejects the int ops (per §2), mnn cannot run flipped LITE and this experiment dies fast. **Risk:** high (UNKNOWN int-op coverage; requires a routing change). Do as a controlled experiment; do not make mnn the default until this passes.
3. **Keep tract as the validated fallback.** tract is device-verified for flipped LITE (~430-445 ms, golden held, packed path smooth on Adreno). Keep it at priority 110 (above MNN 99) so `auto` stays correct when burn/mnn fail to register. Tract-internal levers (fusion, const-fold, decode out of timed window) are stopgaps with a ~300-350 ms ceiling — not worth pursuing if the engine switch succeeds.
4. **CPU: last-resort fallback only** (priority 70, no GPU, slow).

**Expected payoff/risk summary:**
- burn switch: payoff ~2-3× (440→170 ms), risk low (marker/reversible, host-tested).
- mnn flipped-LITE: payoff ~5× (440→90 ms) **if** int ops work on MNN Vulkan; risk high (may fail on device).
- Stay on tract: no payoff, but correct and validated.

## ROADMAP pointer

At most a one-line pointer at the tail of `docs/overview/ROADMAP.md` (merge, never drop entries; confirmed zero conflict markers):

`- **NEW** — read-only engine-switch readiness for the flipped LITE profile: docs/isp/20261220-engine-switch-readiness.md (UNVERIFIED, assumptions only; MNN INT32 coverage and burn device validation are the two decision-critical open cells).`

## Assumptions

- Line numbers cited are read from worktree `agent-engine-switch-readiness` @ 52cb4c7a (origin/master), where the flip + burn binding follow-ups are already landed. No `cargo` command was run, so nothing here is compile- or runtime-verified (UNVERIFIED per AGENTS.md §1.10).
- Device perf numbers (tract ~430-445 ms inference steady / 490-575 ms total; burn_wgpu 167-178 ms; mnn_vulkan 87-95 ms; all five factories register at priorities burn 120 > tract 110 > mnn 99 > direct_vulkan 98/97 > CPU 70) come from `docs/performance/TRACT_THROUGHPUT_ANALYSIS.md` §1, §2.4, §6 (device rev dac016d3 / 528e4f7b Adreno 642L telemetry). The task's wait-dominated (~363 ms wait/frame, ~1 ms submit), 10 MB input upload, and 2.5-5 MB display readback figures are treated as given device-telemetry context, not re-derived here.
- burn's production path receives `PipelineProfile::FUSED` from `preview.rs:66-80` (non-tract branch); burn only exercises LITE via its test `primitive_chain(LITE)` (`cam-rust/cam-burn/src/engine.rs:1242-1254`) and the `#[ignore]`-gated vulkan/wgpu engine tests (`:1370-1407`).
- MNN's INT32 bit-op acceptance cannot be determined from Rust source (MNN is a prebuilt .so); the code's "MNN Vulkan cannot run integer elementwise op" comments (`unpack.rs:7-10`, `mnnengine/mod.rs:220-222`) concern the old host-split path, not the gpu_split head.
- The cam-tract golden `0x29d5e7f9d85ff925` is expected to hold for burn's LITE path because the GPU split is value-identical to the host-split form (untested on device).
