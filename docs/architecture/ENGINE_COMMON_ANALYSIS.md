# Common engine logic — analysis & crate proposal (P2h phase 1)

Date: 2026-12-17. Base analyzed: master `93a53ebe` (read-only survey; the
tree has since gained `a38540b7`/`552111ec` and the upstream tract work in
`d1a667b1`). Roadmap entry: P2h in `docs/overview/ROADMAP.md`. No code has
moved; this document is the phase-2 gate.

## 1. Engine inventory

Five engine crates, three of which are FFI shims:

| Crate | Real engine? | Contents |
|---|---|---|
| `cam-isp` | yes — 1 engine | `CpuEngine` (`src/cpu.rs`) (`OnnxEngine` dormant, `ort` feature) |
| `cam-burn` | yes | `BurnEngine` (burn_cpu / burn_vulkan / burn_wgpu), `src/engine.rs` + `src/pipeline/*` |
| `cam-tract` | yes | `TractEngine`, `src/engine.rs` |
| `cam-mnn` | yes (backend extraction C1-C3) | `MnnEngine` (`src/engine/`, was `cam-isp/src/mnnengine/`), FFI (`src/sys.rs` + `mnn_sys/` C++ wrapper), buffer stack, converter/session pool, `DualGpuEngine` (`src/dual.rs`); no feature gates |
| `cam-cpu` | no — shim | ~60-line `src/ffi.rs` packaging an engine as `libcam_cpu.so`; the `engine_box` transmute is copy-pasted across the shim `ffi.rs` files |
| `cam-vulkan` | yes | `DirectVulkanEngine` (`src/engine.rs`, `src/sys.rs`, `src/plan.rs`) + FFI (`src/ffi.rs`); ~2.5k Rust + 3.4k C++ + shaders, packaged as `libcam_vulkan.so` |
| `onnx-ir-burn-ir` | no — support lib | ONNX→Burn IR lowerer, consumed only by cam-burn's runtime graph |

`IspEngine`/`GpuEngine` traits, the registry and `ProcessParams` live in
`cam-isp/src/engine.rs` (single copy; `GpuEngine` is implemented by Burn
only). Priorities: Burn 120 → tract 110 → MNN Vulkan 99 → direct_vulkan
(explicit opt-in) → CPU 70.

Per-engine shape (abridged):

- **MnnEngine** (~4.3 kln, 17 files): compose → in-process ONNX→MNN convert
  → session pool; staged prepare/run/finish; AHB input/output zero-copy;
  `InputMode` Raw/Split variants — split modes ignore `input_row_stride` /
  `input_buffer` (read packed `p.buf`); param folding in
  `cam-mnn/src/engine/tensors/*` (DEMO tables, fused CCM×WB×tone, BLC domain rules);
  stats per-name reads in `finish` — channel means 3-or-4 +
  `planes_to_rgb`, histogram copied RAW (not normalized — live drift, §2 #8),
  zone decoded interleaved-RGB (same misdecode Burn guards against),
  controller feed via rolling slots + `hist_constrained_gain` re-anchor;
  output: graph does the display work, host only narrows f32→u8.
- **CpuEngine** (546 ln): fixed 16-stage Rust pipeline, no tensors/ONNX;
  stats computed from true RGB (`cam-isp/src/stats.rs`, histogram normalized
  at compute); always BGRA; `IspParams::default()`; try_lock controller.
- **DirectVulkanEngine** (263 ln): fixed Vulkan compute chain AHB→AHB; no
  model/stats/params; reuse surface: none beyond the trait.
- **BurnEngine** (~9.7 kln): forces Primitive opset; runtime graph (default)
  or generated models; `onnx_compat` normalization + `select_graph_outputs`
  + process-wide lowered cache; `simplify(false)` parse (constant-fold
  workaround `ac026aba`); the only engine honoring `input_row_stride` /
  `input_buffer`; even/odd u16→i32 split into `MmapVec` planes; param
  folding mirrors MNN (`pipeline/runtime.rs:91-311`); batched stats readback
  + `StatsLayout` + reader thread; full 11-format display decoder
  (`pipeline/decode.rs`, rotate/quantize/pack on `MmapVec`); phase telemetry;
  neural rectifier (features/model/gatekeepers).
- **TractEngine** (861 ln): forces Primitive; compose → tract plan
  (`with_ignore_value_info`), no compat normalization; host `p.buf` only
  (no AHB/stride/`input_buffer`); frame input is `(Planar, F32/I16)` or
  `(Packed, I32)` — the Packed arm covers both `raw_input_packed` and the
  FUSED head `isp_unpack32_blc`, whose Primitive form (forced before layout
  resolution) re-declares the boundary as the same `[1,2,H,W/2]` even/odd-lane
  tensor (landed); a third, simpler param dialect — WB/CCM/tone/BLC
  folding landed via P2h step 5 (a)-(d) on master (`a02bfa8c`/`c27bdc2c`/
  `07c03182`/`af77643d`; shared `cam-engine-common::folding` — design:
  `docs/isp/20261217-param-folding-migration-design.md`; `isp_params` still
  ignored for tone sourcing); no
  stats; raw/planar output dump, no rotate/OutputFormat. LSC param dialect
  (landed): the in-graph form's `{ns}/strength` scalar is bound per frame
  from the controller with the MNN/Burn 0.001 threshold (the block's
  build-time default is no longer frozen into the plan input), and the dead
  transitional `{ns}/gain_map` declaration gets a one-time static identity
  map instead of a per-frame host rebuild; a legacy-form chain (no strength
  sibling in the namespace) keeps the controller-bound map rebuild. The
  matcher is an allow-list of the vignetting namespaces —
  `SharpenBlock`/`LdciBlock` declare their own `/strength` scalars and must
  not pick up the LSC value.

## 2. Reuse matrix

`=` identical copies (pure de-dup), `≈` same intent minor drift,
`≠` real drift (extraction is a behavior-fix vehicle — the actual
motivation).

| # | Component | Copies | Verdict |
|---|---|---|---|
| 1 | `IspEngine`/registry/`ProcessParams` | cam-isp (canonical) | already shared |
| 2 | FFI `engine_box` transmute | ×5 shims, `=` | **go (trivial)** — one helper in `cam_types::dynamic` |
| 3 | RAW16 de-interleave / lane split | MNN `staged.rs:585-661`, Burn `exec.rs:743-777`, tract `engine.rs:568-579` | **go — fixes real drift**: only Burn honors row stride / `input_buffer`; MNN split modes and tract silently misread row-padded mappings |
| 4 | AHB import/rebind/fences | MNN deep, Burn wgpu staging | engine-specific — do NOT touch |
| 5 | Tensor-name aliasing | `cam-isp/src/tensor_names.rs` | already shared |
| 6 | **Param folding (WB/CCM/tone/BLC/white-level/clip)** | MNN `tensors/*` ≈ Burn `runtime.rs:91-311` (two ~200-line mirrors incl. the `tone_stage_present` double-application trap); tract `overrides()` ≠ (no folding, raw BLC, no isp_params) | **strongest go** — tract opts in as a drift fix |
| 7 | Stats channel-mean decode (3-or-4 + `planes_to_rgb`) | MNN `staged.rs:1167-1194` ≡ Burn `stats.rs:94-111` | **go** (shared slice-level decoders) |
| 8 | Histogram counts→fractions | Burn `5a64a552`; CPU normalized; **MNN missing — feeds raw counts to `update_histogram`** (masked today by the `hist_constrained_gain` re-anchor) | **go — live MNN bug fix, not just de-dup** |
| 9 | Zone stats decode | three disagreeing copies (interleaved-RGB vs 4-plane CFA reality; CPU true RGB) | **defer** until the honest `[1,C,rows,cols]` decoder lands (design: S2 follow-up); extraction now would cement the wrong layout |
| 10 | Controller-feed adapters | intentional per-engine divergence (the guards) | no-go as a crate; at most a cam-isp-internal helper |
| 11 | Display rotate/pack/f16/f32→u8 core | Burn `decode.rs` (tensor-free core) ≈ MNN `mod.rs:502-511` | **qualified go** — slice-level core only; GPU/tensor paths stay Burn-specific |
| 12 | Output buffer / `ExternalBuffer` plumbing | contract-critical SAFETY wrappers differ per backend | no-go (zero-copy contract) |
| 13 | ONNX compose + normalize | composer shared (cam-isp); `onnx_compat` has one consumer engine (cam-burn, two call sites) | no-go for a new crate |
| 14 | Lifecycle/warm-up scaffolding | ~1.5 engines | no-go (churn) |
| 15 | Telemetry / phase timing | mechanism differs per engine for real reasons; `FramePhaseTimings` already shared | marginal — defer |
| 16 | Neural-controller feature vectors | different models/contracts | no-go |

Already shared via cam-types / cam-isp (wrong homes for a new crate):
`ToneParams`, `AhbBinding`/fences, `MmapVec`/`Pod`, `bayer_planes`,
`isp_params`, `rolling_stats`, `tensor_names`, `FramePhaseTimings`,
`ExternalBuffer`, `GraphComposer`, `IspController`.

## 3. Crate proposal

**`cam-engine-common`** at `cam-rust/cam-engine-common/`, GPL-3.0-or-later,
deps: `cam-types` + `log` + `thiserror` — zero new external dependencies,
no async. It may only own pure functions over arrays / `cam_types::ToneParams`
and must sit below cam-isp:

```
cam-types ◄── cam-engine-common ◄── cam-isp (re-exports)
                   ▲    ▲
             cam-burn  cam-tract   (transitive via cam-isp)
```

Honest framing: the matrix shows only components 2, 3, 6, 7, 8, 11 have ≥2
real copies, and five of those are pure functions over arrays. A new crate
is justified if that math should live physically outside cam-isp; otherwise
the same drift fixes land as cam-isp modules (`tensor_folding.rs`,
`stats_decode.rs`) with zero workspace-structure change. The crate is
proposed per the user direction; the modules below are the content either way.

```
cam-engine-common/src/
  bayer.rs       ← MOVE cam-isp/src/bayer_planes.rs verbatim (re-export in cam-isp)
  frame_input.rs ← split_raw16_lanes (+ explicit row_stride; i32/i16/f32 variants),
                   strided RAW16 window accessor (Burn's validation)
  folding.rs     ← demo_table, fused_demosaic_ccm, demosaic_wb_fold, ccm_wb_fold,
                   blc_normalized, tone_scalar_set, saturation_scale —
                   source of truth = MNN math; tract opts IN (drift fix)
  stats.rs       ← channel_means_from(values, pattern), histogram_fraction_normalize,
                   StatsLayout-lite section builder
  display.rs     ← rotate_steps/rotate_frame<T: Pod>, f32_to_f16,
                   f32_to_u8 (MNN clamp-then-truncate semantics). The pack
                   family does NOT move: pack_u8/pack_u8_into/packed_u8_len
                   take OutputFormat (a cam-isp type) and pack_display_words
                   needs Burn tensors — the crate sits below cam-isp, so they
                   stay in cam-burn (see the crate's display module doc).
```

Stays engine-specific: AHB paths, session pools, `ExternalBuffer` wrappers,
wgpu handoff, `model_source`, `onnx_compat`, `TensorBinder`/`Inputs`,
controller-feed adapters, black-frame traps, rectifier features,
`GraphComposer`.

## 4. Migration plan (each step: fmt + scoped clippy + scoped tests)

| Step | Content | Risk / parity gates |
|---|---|---|
| 0 | crate + workspace member; move `bayer_planes` (re-export) | trivial; unit tests move with it; update the §3 clippy loop list in the same commit |
| 1 | `engine_box()` into `cam_types::dynamic`; five shims call it | trivial; shim compile; must not change trait/type identity across .so boundaries |
| 2 | `display.rs` core; Burn `decode.rs` + MNN `f32_to_u8` delegate | Burn decode tests (`decodes_every_output_format`, `packed_display_word_is_bgra`, `packed_rgb_rotation_permutes_pixels`, `writes_display_frame_into_output_buffer`) |
| 3 | `stats.rs` helpers; **add normalization to MNN `finish()`** (drift fix) | Burn stats tests; MNN: behavior change on device AE — black-frame tests + sums-to-1 unit test; device soak; never ride in a "pure move" commit |
| 4 | `frame_input.rs` unified strided split; MNN split modes gain stride/`input_buffer` awareness; tract strided accessor | Burn `input_buffer_unpacks_with_row_stride`; tract LITE test; MNN black-frame (packed geometry unchanged) |
| 5 | `folding.rs`: MNN + Burn delegate; tract opts into folding + BLC normalization + exposure | **largest step** — Burn `runtime_graph_matches_the_generated_models` (LITE/MED, 1e-3) must stay bit-close (move expressions verbatim); tract: add a fixed-input checksum golden BEFORE migrating (its LITE test only asserts non-black) |
| 6 | zone honest decode → `stats.rs`; re-enable Burn zone feed behind the inverted guard test | blocked on the honest decoder (S2 follow-up design exists) |

Step status (2026-12-17): step 2 LANDED (display core move, verified:
cam-engine-common 15/15, cam-burn 60/62+1, clippy clean). The moved expressions
are verbatim; the crate's `rotate_frame` surfaces `std::io::Error` (mmap
failure is the only error path) and cam-burn's wrapper maps it back to
`IspError::Memory` with the original message. `MnnEngine::f32_to_u8` keeps a
delegating wrapper. NaN edge: `f32::clamp` passes NaN through and the
saturating `as u8` cast maps it to 0 — the behaviour the MNN engine always
had, now pinned by a crate test. `detects_orientation_block_and_replays_it`
split: detection stays in cam-burn (renamed
`detects_orientation_block_and_reports_its_mode`), the permutation
assertions moved to the crate.
**Step 3 status (2026-12-17, split into 3a/3b):** **3a — histogram
counts→fractions: done, verification pending (mega job 3: engine-common 11/11, cam-burn 56, cam-isp 963).** The shared
`cam_engine_common::stats::normalize_histogram_counts` is now the single
source of truth: Burn's `parse_histogram` and cam-isp's
`normalize_histogram_counts` (the MNN staged readback path, `3a0f1fe4`)
delegate to it, and the normalization semantics tests — merged from the
two engine copies — live in cam-engine-common. The CPU engine's
`compute_histogram` deliberately keeps its own normalization: it divides
by the processed-pixel count (pixels with rounded luma above 255 are
dropped by the `bin < 256` guard — negative luma saturates into bin 0 —
so its fractions sum to ≤ 1.0), a different contract from fractions-of-the-bin-sum — unifying it
would be a behavior change, not a move. **3b — channel-means decode (row
7): deferred** — the `staged.rs` channel-means/zone decode unification is
owned by a sibling branch right now; a shared decoder landing here would
collide with it.
**Step 5 status (2026-12-17, split into (a)-(d)):** **(a)-(d) landed**
(`a02bfa8c`/`c27bdc2c`/`07c03182`/`af77643d`; design graduated to
`docs/isp/20261217-param-folding-migration-design.md`).
(a) added `cam_engine_common::folding` — the MNN `tensors/*` expressions
moved verbatim, not re-derived (`demo_table`, `fused_demosaic_ccm`,
`demosaic_wb_fold`, `ccm_wb_fold`, `blc_normalized`, `tone_scalar_set` →
`ToneScalars`, `saturation_scale`) with hermetic tests pinning the agreed
outputs; tone inputs are resolved scalars because the engines hold
different `ToneParams` types and the crate may only depend on cam-types.
The API pins Burn's semantics for the three kept divergences (BLC
normalized, clip 1.0, exposure gain-to-all-aliases) and the doc comments
say which engine keeps which variant. (b) delegated the MNN
`set_extra_inputs` writers (`tensors/{mod,ccm,bayer,tone,defaults,clip}.rs`;
alias detection, raw BLC, the `input_scale` clip and the 1.0-canonical
exposure split stay engine-side, commented; `staged.rs` untouched —
sibling branch). (c) delegated Burn's `apply_runtime_inputs` (BLC via
`blc_normalized`; Inputs plumbing, RgbDownscale sizes, EeBlock, LSC and
`RuntimeContext` unchanged; the now-dead `DEMO_*` constants leave
`pipeline/mod.rs`). The (a)-(c) gates were the Burn LITE/MED 1e-3 parity
(`runtime_graph_matches_the_generated_models`),
`channel_order_survives_the_fused_chain`, the normalized-BLC test, and
cam-isp rectifier tests (the MNN fused-CCM probe depends on the verbatim
move). (d) — tract opt-in, unblocked now that `agent-tract-packed` and
`agent-tract-lsc` landed — rewrites `cam-tract`'s `overrides()` to consume
the folding fns: sink detection threads the plan's declared input names in
from the runtime (`overrides(p, &available, exposure_gain)`), so
`wb_folded`/`fused_ccm`/`primitive_demosaic`/`tone_stage` resolve per plan
exactly as MNN/Burn do. The behavior changes (the drift fixes): BLC is
normalized by the white level (raw counts subtracted from a [0,1] frame
used to clamp the picture to black/magenta); the WB fold reaches
`DemosaicBlock/w` on primitive chains (the live fix — 3A WB never reached
the picture when the gains input was folded away); the fused
`DEMOSAICCCMBLOCK/W` sink gets the fused 3×4 weights + bias with
`tone_stage_present` gating the tone fold; `ccm_wb_fold` is last-resort
only; tone goes through `tone_scalar_set` (NEW exposure alias from the
controller's effective AE gain floored at 0.05, NEW clip pair (0.0, 1.0) —
tract normalizes at the head, so Burn's semantics, not MNN's
`input_scale` rule); the white level floors at 1.0; saturation routes
through `saturation_scale`. Engine-side stays: the `normalizes_at_input`
gate, `put`/`f32s` serialization, the i32 bayer_pattern bytes, the LSC
gain-map binding, the `pin_inputs` fallback, and the spec/default plumbing
in `build()`. `isp_params` is still not consumed for tone sourcing (the
full 3A-precedence resolution is an explicit follow-up). Five new
hermetic `overrides()` unit tests pin the BLC-normalized bytes (+ white
level floor + zero guard), the `DemosaicBlock/w` fold with/without the
WB-gains input, the fused weights ± tone stage, the last-resort CCM fold,
and the tone scalars incl. the 0.05 exposure floor. Gate: cam-tract
fmt/clippy/tests. **Golden interaction:** the design says the LITE
checksum is UNCHANGED (BLC zeros identical, WB identity no-op, CCM
last-resort skipped, tone folded away on the pin chain). Central
verification ran the LITE golden and the checksum did not move — the new
exposure alias lands on a tensor the pin chain folds away — so no
re-fill was needed (the re-fill procedure — baseline vs post run →
mean/min/max bands → per-byte attribution before touching
`GOLDEN_CHECKSUM` — is documented in the graduated design at
`docs/isp/20261217-param-folding-migration-design.md` for any future
change that does move the golden).

Do NOT touch: AHB/GPU buffer contracts, `ExternalBuffer` semantics, MNN
session pool / fp16 pool-capping, `model_source` memfd lifecycle,
`onnx_compat`, upload-cache dedup policy, the resolution-locked runtime-graph
compose path (step 5 changes host-side values only, never composed ONNX).

## 5. Risks

1. **Bit-parity during folding migration** — runtime graph bakes shapes,
   generated models bake weights; any fold-math rounding change breaks the
   1e-3 parity gate or shifts MNN output. Move expressions verbatim first.
2. **MNN histogram normalization is a live behavior change**, not a refactor
   (AE convergence on device will differ — it should: counts latched
   `highlight_ratio`). Needs a device soak; atomic-commit separate.
3. **Feature gates** — the crate must be always-on and import nothing
   feature-gated; MNN paths stay `#[cfg(feature = "mnn")]`.
4. **tract's weak test gate** for step 5 — checksum golden first.
5. **Shim ABI** — step 1 must not change `dyn IspEngine` vtable/type identity
   across .so boundaries (re-exports fine; moving `ProcessParams` not).
6. **Shared-target verification** (§AGENTS 1.10) — touch + exported
   `CARGO_TARGET_DIR` for every step; the new member joins the §3 clippy loop.

## 6. Effort

Steps 0+1 ≈ 0.5 day; 2 ≈ 0.5–1 day; 3 ≈ 1 day (+ device soak); 4 ≈ 1 day;
5 ≈ 2–3 days; 6 ≈ 1 day after its blocker. Total ≈ 5–7 working days across
~10–14 atomic commits.