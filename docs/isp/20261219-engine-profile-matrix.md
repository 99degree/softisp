# Engine × profile matrix survey (read-only, docs-only)

**Status:** UNVERIFIED / assumptions only. No Rust code touched; no cargo build/check/test/clippy run (subagent per AGENTS.md §1.10). Branch `agent-engine-profile-matrix` @ 2c0f5d5b (origin/master), dated 2026-12-19.

## Purpose

Survey which of the five engine `.so`s can run which `PipelineProfile`s once `agent-lite-packed-flip` (LITE declares `use_gpu_split_head = true`, graph input `"raw_frame"` shape `[1,1,H,W/2]` INT32 verbatim, ops BitwiseAnd×2/BitShift×1/Cast×2/Div×2/Concat/Conv/Sub; params `isp_unpack32_blc_blc_vals/max_val/cfa_w/cfa_b`) lands. Answers each survey question with file:line evidence. Ends with ranked gaps and proposed `TODO(engine-seams):` marker placements (proposed only — the main agent applies them).

## 1. Engine inventory — crate → .so → registration → priorities

| `.so` | crate | Cargo.toml crate-type | factory ffi symbol | registered name(s) | priority | path |
|---|---|---|---|---|---|---|
| `libcam_burn.so` | `cam-burn` | `rlib, cdylib` | `softisp_burn_register` | `burn_wgpu`, `burn_vulkan` (vulkan-only), `burn_cpu` | 120 | cam-rust/cam-burn/Cargo.toml:11; ffi.rs:54-70 |
| `libcam_tract.so` | `cam-tract` | `rlib, cdylib` | `softisp_tract_register` | `tract` | 110 | cam-rust/cam-tract/Cargo.toml:11; ffi.rs:31-42 |
| `libcam_mnn.so` | `cam-mnn` | `rlib, cdylib` | `softisp_mnn_register` | `mnn_vulkan_a`, `mnn_vulkan_b` | 99 | cam-rust/cam-mnn/Cargo.toml:11; ffi.rs:49-50 |
| `libcam_cpu.so` | `cam-cpu` | `rlib, cdylib` | `softisp_cpu_register` | `CPU` | 70 | cam-rust/cam-cpu/Cargo.toml:11; ffi.rs:34-44 |
| `libcam_vulkan.so` | `cam-vulkan` | `rlib, cdylib` | `softisp_vulkan_register` | `direct_vulkan_a`, `direct_vulkan_b` | 98 / 97 | cam-rust/cam-vulkan/Cargo.toml:11; ffi.rs:47-48 |

**Registration path.** Each engine crate is a standalone cdylib loaded by `anw/src/engine_loader.rs` (`ENGINE_LIBRARIES`, engine_loader.rs:39-48). Each library's register entry point receives an `EngineHost` callback table and pushes factories into the host registry `cam_isp::engine::REGISTRY` (engine.rs:640-673), keyed by `-priority` so iteration yields highest priority first (engine.rs:660-672). Priorities: burn 120 (cam-burn/src/engine.rs:28), tract 110 (cam-tract/src/engine.rs:30), MNN 99 (cam-mnn/ffi.rs:46), direct_vulkan 98/97 (cam-vulkan/ffi.rs:47-48), CPU 70 (cam-cpu/ffi.rs:21). Matches the device log: burn 120 > tract 110 > MNN 99 > CPU 70.

**Static vs dynamic.** `cam_isp::init()` (cam-isp/src/lib.rs:142-168) statically registers `cpu` (always, lib.rs:160); the `ort` block is a no-op placeholder (lib.rs:161-165). `direct_vulkan` and `mnn` are no longer registered here: `direct_vulkan` registers via `cam_vulkan::register()` (cam-vulkan/src/lib.rs:26-28, static path) or `softisp_vulkan_register` (cam-vulkan/src/ffi.rs:34-50, dlopen via `engine_loader::register()`), and `mnn` via `cam_mnn::register()` (anw/src/app/activity.rs:40-41). Tract and burn arrive only via `engine_loader::register()` (activity.rs:38) after the shim staged/preloaded their `.so`s. MNN's static registration is gated behind the `mnn` feature — `softisp-anw` enables `mnn` as opt-in while `burn` is default (ROADMAP 2026-12-08 status). `libsoftisp.so` still `DT_NEEDED`s `libMNN*.so` because `cam-ipa` enables `cam-isp/mnn` and `anw` uses `cam_isp::mnnengine::{MnnEngine,…}` (ROADMAP P2k tail) — so MNN libs load even when the *engine* selection never picks `mnn`.

**Marker file / engine switch.** `anw/src/app/engine_select.rs:14-29`: `engine_name()` reads `/sdcard/download/softisp-engine` (marker file) first, falling back to `runtime_config::ENGINE` (`SOFTISP_ENGINE` env / `debug.softisp.engine` prop, runtime_config.rs:73), default `"auto"`. `candidate_names()` (engine_loader.rs:240-259) returns image engines (`EngineCapabilities::image()`) highest-priority first, moves the requested name to the front if it matches a registered engine; `is_test_only_engine` (engine_loader.rs:224-227) excludes `direct_vulkan*` and `cpu` unless explicitly requested. `Preview::build_engines` (preview.rs:47-218) calls `select_engine_by_name(engine_name)` then falls back to `select_engine()`; each failure tries the next candidate (preview.rs:328-344).

## 2. Profile support per engine — which profiles each engine composes

**All five engines compose profiles via `PipelineProfile::build_blocks` / `build_aux_blocks`** (cam-isp/src/profile/mod.rs). The profile consts all set `use_gpu_split_head: false` (mod.rs:330,377,440,537,594,641,689,739,797,853,952). The trait hook `head_applies_blc()` (mod.rs:1012-1014) returns true only when `use_gpu_split_head && input_type == "raw"`.

Per engine:

- **MNN** (`cam-mnn`, wraps `MnnEngine` in `cam-isp/src/mnnengine/`): composes any profile the app passes to `build()`. No engine-side profile whitelist found in cam-mnn. MNN honors `use_gpu_split_head` **only insofar as the graph it converts contains the gpu_split head** — MNN itself has no head logic; it runs whatever ONNX→MNN graph `cam-isp` builds. The converter (`cam-isp/src/mnn_converter.rs`) is memory-only; MNN Vulkan executes the ops. MNN input staging is `InputMode`-driven (layout.rs:79-102) and can take `[1,1,H,W/2]` INT32 verbatim (`RawInt`, staged.rs:662-703) — see §3 for the int-op caveat. No `use_gpu_split_head` key anywhere in cam-mnn or cam-isp mnnengine: it is graph-shaped, not flag-shaped.

- **CPU** (`cam-cpu` → `CpuEngine` in cam-isp/src/cpu.rs): **does not compose a profile graph at all.** `CpuEngine::build` (cpu.rs:92-106) just stores `loaded = true` and ignores `pipeline_head`/`aux_blocks`; `process` runs a fixed 16-stage pure-Rust pipeline directly on u16 pixels (cpu.rs:143-465). So `use_gpu_split_head` is irrelevant to CPU — it never emits ONNX/MNN/tract/burn ops. It can process the same raw bytes any profile produces, but it is not a graph engine and does not honor profile head flags.

- **tract** (`cam-tract`): composes the profile chain as ONNX primitives. `profile_blocks` (engine.rs:1614-1627) explicitly sets `profile.use_gpu_split_head = true` and `output_format = PackedRgb`, then `build_blocks`. Detects the verbatim head via `head.input_is_verbatim_packed()` (engine.rs:70-89) and uses `FrameLayout::Verbatim` → `frame_tensor` verbatim arm (engine.rs:1326-1344): one identical-bytes `copy_from_slice` into `[1,1,H,W/2]` I32, GPU splits via bitand/shiftright kernels (vendored tract-wgpu). Covered end-to-end (B2a landed, cam-tract 29/29 golden held, ROADMAP 2026-12-19 tract packed boundary status).

- **burn** (`cam-burn`): `detect_kind` (pipeline/kind.rs:112-146) accepts **only** LITE/MED/HEAVY/FUSED primitive chains; app-shaped chains with rotate/stats-downscale are stripped. `frame_input()` (kind.rs:44-50) returns `"raw_frame"` for FUSED, `"raw_input_packed_block_frame"` for Lite/Med/Heavy. burn's `frame_tensor` (pipeline/exec.rs:716-797) does a **CPU lane split** into `[1,2,H,W/2]` I32 — **no verbatim arm**. So burn hard-codes the old `[1,2,H,W/2]` host-split binding. If LITE flips to `use_gpu_split_head` (graph input `"raw_frame"` `[1,1,H,W/2]` verbatim), burn's LITE path would stage `[1,2,H,W/2]` against a graph expecting `[1,1,H,W/2]` → shape/type mismatch → burn cannot run LITE post-flip without a verbatim arm + `frame_input` name change. Burn does not read `use_gpu_split_head` anywhere (no hits in cam-burn).

- **direct_vulkan**: compute-shader passthrough, its own head logic; not part of the MNN/tract/burn/cpu decision. Out of scope for the LITE head flip.

**Summary cell — LITE head support:** tract = yes (verbatim, landed); burn = no (hard-codes `[1,2,H,W/2]`, no verbatim arm); MNN = graph-shaped (depends on int-op coverage, §3); CPU = n/a (no graph); direct_vulkan = n/a (own path).

## 3. Backend op coverage for the gpu_split head

**The gpu_split head emits:** `BitwiseAnd ×2`, `BitShift(RIGHT) ×1`, `Cast i32→f32 ×2`, `Div ×2`, `Concat`, `Conv`, `Sub`; params `blc_vals/max_val/cfa_w/cfa_b` (normalize_blc_unpack32_cfa.rs:217-251). Graph input `"raw_frame"` `[1,1,H,W/2]` INT32 (head.rs:157-179; block id `isp_unpack32_blc` at normalize_blc_unpack32_cfa.rs:266).

**MNN Vulkan: int-op coverage is UNKNOWN from code; code says NO.** Two explicit statements:
- `cam-isp/src/blocks/unpack.rs:7-10`: "MNN's Vulkan backend cannot execute integer elementwise ops (Div/Mod/Sub) or INT16 casts, so extracting the two u16 lanes from a packed INT32 in-graph is impossible on GPU."
- `cam-isp/src/mnnengine/mod.rs:220-222`: "MNN's Vulkan backend cannot run integer elementwise ops, so the engine splits the two u16 lanes on CPU before feeding `[1,2,H,W/2]`."
- `cam-isp/src/blocks/unpack_bayer_fp16.rs:409-410`: test asserts `BitShift`/`BitwiseAnd` are NOT present in a Vulkan-safe graph; prefers arithmetic `Mod`.

This is about the *host-split* packed path (UnpackBlock), not necessarily about the gpu_split head's `BitwiseAnd`/`BitShift`/`Cast`. But it establishes the project's working assumption: **MNN Vulkan does not run integer elementwise ops in shipped graphs**. Whether MNN's converter/runtime actually accepts `BitwiseAnd`/`BitShift` on INT32 tensors is **UNVERIFIED from code** — no committed MNN graph uses them (grep found BitwiseAnd/BitShift only in `normalize_blc_unpack32_cfa.rs` and the unpack_bayer_fp16 negative test). So MNN int-op coverage for the gpu_split head = **UNKNOWN; device test required.**

**Device test to settle it:** run LITE with `use_gpu_split_head` through MNN on device and observe whether `runSession` succeeds and output is correct. If MNN rejects `BitwiseAnd`/`BitShift` on INT32, MNN cannot run LITE post-flip and the engine switch must pick tract (or burn after a verbatim arm is added).

**CPU engine:** pure Rust (cpu.rs), no ONNX/MNN/tract/burn ops at all — it does not execute graph ops, so "backend op coverage" does not apply; it handles u16 pixels natively and is unaffected by the head flip.

**tract:** covered (B2a) — vendored tract-wgpu provides `bitand`/`shiftright`/I32→F32-cast kernels (ROADMAP zero-copy architecture status); golden held.

**burn:** burn-ir arms cover the head's ops per the branch (ROADMAP: burn-ir BitwiseAnd/BitShift coverage question listed as open under B3). Not verified here; burn's LITE path is blocked by the input-binding issue (§4) regardless of op coverage.

## 4. Input binding per engine for LITE post-flip

| engine | expected graph input name | shape | dtype | verbatim? | hard-codes old binding? |
|---|---|---|---|---|---|
| tract | `"raw_frame"` (normalize_blc_unpack32_cfa.rs:60 input_source default) | `[1,1,H,W/2]` | INT32 | yes (verbatim arm, engine.rs:1326-1344) | no |
| MNN | looked up by name via `frame_input_name` (mnnengine/mod.rs:145-147); falls back to first input (session_build.rs:227-239) | declared by converted model | declared by model | `RawInt` passes INT32 buffer through verbatim (staged.rs:662-703); shape `[1,1,H,W/2]` when `model_input_type == (0,32)` (staged.rs:125-126) | no (name-driven) |
| burn | `"raw_input_packed_block_frame"` for Lite/Med/Heavy; `"raw_frame"` only for FUSED (kind.rs:44-50) | `[1,2,H,W/2]` | INT32 | no — CPU lane split (exec.rs:762-796) | **yes** — binds `[1,2,H,W/2]`; no verbatim arm; LITE post-flip breaks |
| CPU | n/a — reads `p.buf` as u16 directly (cpu.rs:144-191) | n/a | n/a | n/a | n/a (no graph binding) |

**Does any engine hard-code the old head binding in a way the flip breaks?** Yes — **burn**. burn's `frame_input()` returns `"raw_input_packed_block_frame"` for LITE (kind.rs:48) and `frame_tensor` builds `[1,2,H,W/2]` with a CPU lane split (exec.rs:762-796). LITE post-flip declares `"raw_frame"` `[1,1,H,W/2]` verbatim. burn would either fail to find the input or stage the wrong shape. burn also does not read `use_gpu_split_head` (zero hits in cam-burn). tract and MNN are name-driven and support the verbatim `[1,1,H,W/2]` binding; CPU has no graph binding.

## 5. Engine-switch requirements — softisp-engine marker + what mnn/cpu need

**Marker path** is fully wired: `engine_select.rs:14-29` → marker file `/sdcard/download/softisp-engine`, env `SOFTISP_ENGINE`, prop `debug.softisp.engine` (runtime_config.rs:73), default `"auto"`. `Preview::new` iterates `candidate_names(engine_name)` (preview.rs:236-244), each via `build_engines` (preview.rs:47-218) which `select_engine_by_name` → falls back to `select_engine` (preview.rs:51-53). A failed build logs and tries the next candidate (preview.rs:334-337). Switching engines = write the marker name, relaunch; no rebuild needed **if the engine `.so` is staged** (engine_loader.rs:39-48).

**What it takes for `mnn` to run current device config end-to-end post-flip:**
1. MNN must accept the gpu_split head's INT32 `BitwiseAnd`/`BitShift` ops (§3 = UNKNOWN; device test required). If MNN rejects them, mnn cannot run LITE post-flip at all.
2. `cam-mnn` depends on `cam-isp` with `mnn` feature (cam-mnn/Cargo.toml:14) — the `mnn` feature gates `mnn_sys` FFI and `MnnEngine` (lib.rs:183-184, mnnengine/mod.rs:107-110, 509-518). Static registration in `cam_isp::init` is behind `#[cfg(feature = "mnn")]` (lib.rs:169-172). If `softisp-anw` builds without `mnn`, `libcam_mnn.so` still loads dynamically via engine_loader, but `cam-isp`'s `init` won't statically register `mnn_vulkan_*` — only the dynamic path registers them (engine_loader.rs:42-43). Either path works if the `.so` is staged.
3. No per-engine profile patching in `anw` for mnn: `preview.rs:66-88` only special-cases `tract` (sets `use_gpu_split_head = true`, line 87). There is **no mnn analog and no cpu analog** — neither reads `use_gpu_split_head`. So after the flip, selecting `mnn` would build LITE with `use_gpu_split_head == false` (the const default) unless `preview.rs` is extended to set it for mnn too. **Gap:** `preview.rs` sets the flag only for `tract` (line 66, 81-88); mnn/cpu paths would build the old head.
4. Config/runtime flags: none engine-specific beyond `SOFTISP_ENGINE`/`softisp-engine` marker and the generic MNN flags (`MNN_AHB_INPUT`, mnnengine/mod.rs:265-266; `SOFTISP_OUTPUT_AHB`, runtime_config.rs:45-46). No flag selects the gpu_split head per engine.

**What it takes for `cpu` to run current device config end-to-end post-flip:**
- CPU needs no graph changes (pure Rust pipeline, cpu.rs). `use_gpu_split_head` irrelevant.
- But `preview.rs:66-88` sets `use_gpu_split_head = true` only when `engine.backend_name().starts_with("tract")` (line 66). For `cpu`, the flag stays false, so `build_blocks` builds the old head — CPU ignores the head anyway (it doesn't consume graph blocks), so cpu is unaffected functionally. No patch strictly required for cpu, but for consistency the flag-setting should not be tract-only if any other engine consumes graphs.

**engine-switch decision pending:** device probe shows mnn_vulkan 87–95 ms vs tract ~450–500 ms on Adreno 642L (ROADMAP tract-wgpu audit, 2026-12-19 status). tract is covered for LITE post-flip; mnn is faster but its int-op coverage is UNKNOWN and it lacks the `use_gpu_split_head` patch in `preview.rs`. burn is blocked on input binding; cpu is a fallback with no GPU.

## 6. Proposed TODO(engine-seams): marker placements (proposed only, never edited)

Sites and comment text for the main agent to apply:

1. `cam-rust/cam-isp/src/profile/mod.rs:330` — inside `PipelineProfile::LITE` const, after `use_gpu_split_head: false,`:
   `// TODO(engine-seams): LITE now declares use_gpu_split_head=true on the tract path (anw/src/app/preview.rs:87). MNN/cpu/burn do not read this flag; before selecting mnn for LITE, confirm MNN Vulkan accepts BitwiseAnd/BitShift on INT32 (UNKNOWN — device test required) and add a verbatim [1,1,H,W/2] input arm to burn's frame_tensor (cam-burn/src/pipeline/exec.rs:716).`

2. `anw/src/app/preview.rs:87` — after `profile.use_gpu_split_head = true;`:
   `// TODO(engine-seams): use_gpu_split_head is set only for the tract backend (line 66). Extend to mnn (and any other graph engine) before mnn can run LITE post-flip; cpu ignores the flag (no graph).`

3. `cam-rust/cam-burn/src/pipeline/kind.rs:44-50` — `frame_input()`:
   `// TODO(engine-seams): LITE post-flip declares graph input "raw_frame" [1,1,H,W/2] INT32 verbatim; burn returns "raw_input_packed_block_frame" and frame_tensor (exec.rs:716) stages [1,2,H,W/2] with a CPU lane split. Add a verbatim I32 arm and return "raw_frame" for LITE, or burn cannot run LITE after the flip.`

4. `cam-rust/cam-isp/src/mnnengine/layout.rs:79-102` — `InputMode` enum:
   `// TODO(engine-seams): MNN Vulkan int-op coverage for the gpu_split head (BitwiseAnd/BitShift on INT32) is UNKNOWN from code; code assumes MNN Vulkan cannot run integer elementwise ops (unpack.rs:7-10, mnnengine/mod.rs:220-222). Settle with a device run of LITE+use_gpu_split_head through mnn before selecting mnn.`

5. `cam-rust/cam-isp/src/engine.rs:756-779` — `select_engine_with` / registry:
   `// TODO(engine-seams): engine selection is priority-ordered (burn 120 > tract 110 > mnn 99 > cpu 70) via engine_loader::candidate_names and select_engine_by_name; the softisp-engine marker file forces a name (anw/src/app/engine_select.rs:14-29). Confirm the selected engine can build the LITE chain (use_gpu_split_head) before switching, since a failed build falls through to the next priority.`

6. `cam-rust/cam-isp/src/mnnengine/staged.rs:662-703` — `RawInt` arm:
   `// TODO(engine-seams): RawInt passes the INT32 frame buffer verbatim (shape [1,1,H,W/2] when model_input_type==(0,32), staged.rs:125-126). If MNN accepts the gpu_split head's integer ops, RawInt is the mnn binding for LITE post-flip; no engine-side lane split needed.`

## Matrix summary

| engine | crate/.so | priority | LITE head (use_gpu_split_head) | int-op coverage (BitwiseAnd/BitShift INT32) | LITE input binding post-flip | switch requirements | known gaps |
|---|---|---|---|---|---|---|---|
| tract | cam-tract / libcam_tract.so | 110 | yes — verbatim, landed (engine.rs:1614-1627, 1326-1344) | covered (vendored tract-wgpu kernels) | `"raw_frame"` `[1,1,H,W/2]` INT32 verbatim | none for LITE | slow (~450–500 ms) |
| burn | cam-burn / libcam_burn.so | 120 | no — hard-codes `[1,2,H,W/2]` (kind.rs:44-50, exec.rs:716-797) | burn-ir arms open (B3) | `[1,2,H,W/2]` CPU lane split — **breaks** | add verbatim arm + `"raw_frame"` for LITE | input binding hard-coded |
| mnn | cam-mnn / libcam_mnn.so | 99 | graph-shaped; flag not read (preview.rs:66-88) | **UNKNOWN** — code assumes MNN Vulkan no int ops (unpack.rs:7-10) | name-driven; `RawInt` verbatim possible (staged.rs:662-703) | verify int-ops on device; add flag to preview.rs | int-op coverage unknown |
| cpu | cam-cpu / libcam_cpu.so | 70 | n/a — no graph (cpu.rs:92-106) | n/a | n/a | none | no GPU, slow fallback |
| direct_vulkan | cam-vulkan / libcam_vulkan.so | 98/97 | own path | n/a | own path | opt-in only | out of scope |

**Decision-critical cells:** MNN int-op coverage = UNKNOWN (blocks mnn selection); LITE head support for burn = no (blocks burn). tract is the only engine verified to run LITE post-flip today.

## ROADMAP pointer

Add at most a one-line pointer at the ROADMAP tail (merge, never drop entries; verified zero conflict markers):

`- **NEW** — read-only engine × profile matrix survey: docs/isp/20261219-engine-profile-matrix.md (UNVERIFIED, assumptions only; MNN int-op coverage + LITE head support are the two decision-critical cells).`

Assumptions: line numbers are post-rebase on origin/master 2c0f5d5b; `agent-lite-packed-flip` contents as described in the task context; MNN int-op behavior not verified by code or runtime; burn `frame_tensor` shape assumption based on exec.rs:762-796.