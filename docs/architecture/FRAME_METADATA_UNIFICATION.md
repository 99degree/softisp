# Frame Metadata Unification — Findings, Constraints & Implementation

- **Task**: Phase 1 of [`RECTIFIER_ENGINE_UNIFICATION.md`](RECTIFIER_ENGINE_UNIFICATION.md) — make the rectifier consume frame stats the same way every other engine/controller does, via one common metadata format shared by all engines.
- **Status**: implemented and verified on `agent-rectifier-unify` (2026-12-18, based on `origin/master` `67302d2c`). Landing is the main agent's step; phases 2–5 untouched.
- **Date**: 2026-12-18.

## 0. What landed

| Piece | Where |
|---|---|
| Common extensible format + rectifier projection + shared derivations | `cam-types/src/frame_metadata.rs` (`FrameMetadata`, `From<&FrameMetadata> for RectifierMetadata`) |
| Shared histogram math (coarse→256 expansion; normalization already lived here) | `cam-engine-common/src/stats.rs` (`expand_histogram_to_256`) |
| Stats→metadata adapter (`aux` preferred, pixel-parser fallback) + controller wiring | `cam-isp/src/pipeline/types/frame.rs` (`IspFrame::metadata()`), `neural.rs` (`extract_metadata` is now one line), `unified_pipeline.rs` (`last_aux`) |
| Burn features built from the same format (52-float packing stays local) | `cam-burn/src/features.rs` |

Verified: `cargo fmt --all -- --check`; `clippy -D warnings` for
cam-types / cam-engine-common / cam-isp (`--features rectifier`) /
cam-burn's changed module (the four `reserve_after_initialization` lints in
`cam-burn/src/pipeline/decode.rs` are pre-existing and cam-burn is outside
the CI clippy loop); `cargo test -p cam-types --lib` (27),
`cargo test -p cam-engine-common --lib` (38),
`cargo test -p cam-isp --lib --features rectifier` (970 = 966 baseline + 4
new adapter tests), `cargo test -p cam-burn --lib` (56). The
`--all-targets` check of cam-isp still fails on the pre-existing
`register_mnn_engine!` examples that need the `mnn` feature, unrelated to
this change.


---

## 1. Design intent (user-decided, non-negotiable)

These are decisions already made in conversation. They override anything the
design doc `RECTIFIER_ENGINE_UNIFICATION.md` says where they differ.

1. **Stats travel on `IspFrame::aux`** (`Option<IspAuxOutput>`), exactly as
   engines already populate it. Not a new field on `ProcessParams` — the
   `ProcessParams.stats` experiment was made and **fully reverted**
   (`engine.rs` is back to original state; the field broke 44 exhaustive
   struct literals).
   > User: *"why not rectify it and put them into stats like other engine do?
   > then if needed, update dummy frame object to store stats, then controller
   > can use that as intermediate storage as input to do what ever useful"*

2. **Metadata in → metadata out; all tensor shapes are internal to the
   rectifier engine.** The crossing is plain-data structs only
   (`RectifierMetadata` in, `RectifierParams` out); `hist[1,256] + meta[52]
   → 308` packing and every `Tensor::from_shape` stay inside the rectifier
   (plugin side: `isp-rectifier/src/types.rs`, `inference.rs`; burn side:
   `cam-burn/src/features.rs` + `model.rs`).
   > User: *"so it is best pratise input metadata, output metadata, all
   > tensor shape it internal to rectifier engine repersent. thus it is
   > clean. no aux something?"*

3. **`IspAuxOutput` is the frame's real metadata carrier** (measured stats,
   already filled by every image engine). `RectifierMetadata` is the
   rectifier's *input contract* — a projection of those stats, not a second
   stats store. Nothing of `IspAuxOutput` crosses the plugin ABI.

4. **One common, extensible metadata format with shared code for all
   engines** — not a one-off conversion buried in `neural.rs`.
   > User: *"should write a common and extensible metadata format that share
   > common code to all engine"*

5. **The engines form one loop; the neural engine runs the opposite
   direction from the image engine.**
   > User: *"stats is burn outout, it take metadata, so better neural engine
   > is reverse, it take stats and output metadata"*
   > User: *"just like burn engine take controller output as metadata as
   > input, output stats, so neural engine is take stats, output metadata…
   > neural engine take latest stats and emit estimated metadata"*

   - **Image engine (burn / mnn / cpu): `metadata → stats`.** Its metadata
     input is the **controller output** (`IspParams`: wb, ccm, tone, zoom);
     it processes pixels with it and emits measured **stats**
     (`IspAuxOutput`: histogram, channel means, wb gains, cct, focus…). It
     never constructs `FrameMetadata` itself — engines only measure.
   - **Neural engine (rectifier): `stats → metadata`.** It takes the
     **latest stats** (the most recent frame's `IspAuxOutput`, retained as
     `last_aux` — one frame of lag, §3.3), converts them into the common
     `FrameMetadata` (the *input stage* of the neural engine —
     `IspFrame::metadata()` in cam-isp), runs the model, and emits the
     **estimated metadata** — the controller output
     (`RectifierParams` → `IspParams`) that the image engine consumes on
     the next frame.

   The two directions close one loop: **controller output → image engine →
   stats → neural engine → estimated controller output**. `FrameMetadata`
   is the hinge on the neural side, `IspAuxOutput` the hinge on the image
   side.

### 1.1 Worked example — one loop iteration

```text
 frame N                                          frame N+1
 ────────                                          ─────────
 metadata in                                      metadata in
 IspParams { wb [2.10, 1.00, 0.95],               IspParams { wb [2.03, 1.00, 0.96],  ◄──┐
   ccm, tone, zoom 1.0 }                                            ccm, tone, zoom 1.0 }  │
      │                                                                 ▲               │
      ▼                                                                 │               │
 ┌────────────────────────────┐   stats out   ┌──────────────────────────────┐           │
 │ image engine (burn)        │ ────────────► │ neural engine (rectifier)    │           │
 │ process pixels with the    │  IspAuxOutput │ stats in:                   │           │
 │ metadata it was given      │  { histogram, │   histogram [256 luma bins],│           │
 └────────────────────────────┘  channel_means,│   wb [2.10, 1.00, 0.95],    │           │
                            wb gains, cct,   │   cct 3200, focus … }       │           │
                            focus … }        │        │                    │           │
                                             │        ▼                    │           │
                                             │  input stage:               │           │
                                             │   stats → FrameMetadata     │           │
                                             │  model (tensors internal):  │           │
                                             │   FrameMetadata → params    │           │
                                             │ metadata out:               │           │
                                             │   wb [2.03, 1.00, 0.96],    ────────────┘
                                             │   ccm, tone, zoom           (applied next frame)
                                             └──────────────────────────────┘
```

Concrete reading of one pass: frame N is processed with the metadata the
rectifier predicted earlier; the engine reports *"scene is warm, measured
wb = [2.10, 1.00, 0.95], cct 3200 K, histogram peaked in the shadows"*;
the neural input stage turns those raw stats into `FrameMetadata`
(`IspFrame::metadata()` — expand/normalize the histogram, derive
brightness/contrast/noise, keep measured wb/cct); the model maps it to
slightly corrected metadata (`wb [2.03, 1.00, 0.96], …`) which the image
engine consumes on frame N+1. Nothing of `IspAuxOutput` crosses the plugin
ABI — only `FrameMetadata` in, `RectifierParams` out (decision 2).

---

## 2. Constraints (hard)

| # | Constraint | Why |
|---|---|---|
| C1 | **No new field on `ProcessParams`.** | 44 exhaustive struct literals; already reverted once (§1.1). |
| C2 | **No change to the `repr(C)` rectifier ABI** (`RectifierMetadata`/`RectifierParams` layout, `RECTIFIER_ABI_REVISION = 1`). | The plugin `libcam_rectifier.so` is a separately-built artifact; a layout change requires a version bump + coordinated plugin rebuild. That is phase-4 territory (the ABI is slated for deletion), not phase 1. |
| C3 | **Crate layering must stay acyclic**: `cam-types ← cam-engine-common ← cam-isp ← cam-burn`. `cam-types` must not depend on `cam-engine-common` (it is the bottom crate). | Inherent `impl` blocks are only legal on *local* types — this decides which code may live where (see §3.5). |
| C4 | **Behavior preservation on the no-stats path.** With `aux: None` / no model, the neural controller must produce the same `RectifierMetadata` values it does today (brightness 0.5, contrast 0.5, noise 0.1, cct 5500, exposure 0.033, iso 1.0, af 0.5, awb [1,1,1] conf 0.5). | Existing tests + the mock-model contract depend on it. |
| C5 | **Histogram contracts differ per consumer and must not be conflated**: controller feed expects *fractions summing to 1.0* (`cam-engine-common::stats::normalize_histogram_counts` is the single source of truth); burn's model input expects *sum 10 000* (`HISTOGRAM_SUM`); the plugin renormalizes whatever integer counts it gets (`isp-rectifier/src/types.rs:54-58`). | `stats.rs:4-9, 29-32` documents these as deliberately separate contracts. |
| C6 | **Verification gate**: `cargo fmt --all -- --check`, clippy `-D warnings` per crate, `cargo test -p cam-isp --lib --features rectifier` (966 baseline), plus `cam-types`, `cam-engine-common`, `cam-burn` tests (cam-burn is *not* in the CI loops — known gap, run it explicitly). | §3 CI gate + §1.10 coverage caveat. |
| C7 | **Small atomic commits, no push/rebase/land from this worktree until verified**; main checkout stays clean on `master`. | §1.3/§1.10 landing workflow. |
| C8 | No `#[allow]` suppressions, no deleted/weakened tests, no `/tmp` scratch. | §1.2, §6. |

---

## 3. Findings (as-is)

### 3.1 Three copies of "frame stats → rectifier input" logic

| Copy | Location | Input | Output |
|---|---|---|---|
| A | `cam-isp/src/control/neural.rs:229-316` `extract_metadata` + `compute_histogram` (`:319`) | `&IspFrame` (raw bytes) | `RectifierMetadata` (u32 counts) |
| B | `cam-burn/src/features.rs:31-97` `RectifierFeatures::from_frame` + private `histogram_mean/std/noise` (`:157-203`) | `&ProcessParams` + `&IspController` | `RectifierFeatures { [f32;256], [f32;52] }` |
| C | `isp-rectifier/src/types.rs:51-86` `to_feature_vector` | model-side `FrameMetadata` (Vec\<u32\>) | `(Vec<f32>, Vec<f32>)` sum-10 000 + 52-float layout |

- A and B implement **the same derivations** (brightness = mean/255,
  contrast = std/255, noise = adjacent-bin estimator — B's own comment at
  `features.rs:64-65, 190-192` says *"the estimator
  `NeuralController::extract_metadata` uses"*).
- B and C implement the **same 52-float model layout** (documented mirror of
  the Python training contract).
- C is model-side and **stays** (constraint §1.2: tensor packing is internal
  to the rectifier). A and B are host-side and are what this task unifies.

### 3.2 `IspAuxOutput.histogram` is heterogeneous

Engines already fill `frame.aux`, but with different bin counts:

| Engine | Site | `aux.histogram` |
|---|---|---|
| CPU | `cam-isp/src/cpu.rs:430` | 256 luma bins, fractions (sum ≤ 1) |
| MNN staged | `cam-isp/src/mnnengine/staged.rs:1224,1280` | **16** coarse bins, normalized to sum 1 |
| Burn | `cam-burn/src/engine.rs:888-896` | **16** coarse bins (`PipelineStats.histogram: [f32;16]`) |
| Tract | `cam-tract/src/engine.rs` | does not fill `aux` at all |

So the common format needs a canonical form (**256 luma bins, fractions
summing to 1.0, all-zero = not measured**) and a shared coarse→256
expansion. Burn already has the expansion formula
(`features.rs:113-118`: `coarse[index / 16] / 16.0`) — it must become the
shared one, not a second copy.

Other `aux` fields usable as metadata: `wb_gains`, `cct`, `focus_metric`,
`vcm_position: Option<i32>`, `ae_gain`, `stats_measured` (the "nothing to
update" flag — must be honored, `frame.rs:97-109`). Note `exposure_time`,
`iso_gain`, `af_sharpness` are **not** measured on the frame today (aux has
`ae_gain`, which is not exposure time) — they stay defaulted on the frame
path; burn still reads them from `IspController` (`ae_state`).

### 3.3 Dummy analysis frames carry `aux: None`

The controller is called *before* `engine.process` (params must feed the
engine), so the analysis frame can only ever carry the **previous** frame's
stats — one frame of lag, which matches how the engines already document
their readback (`cam-burn/src/engine.rs:889-892`: *"frame N reports frame
N-1's measurements"*). Sites:

- `cam-isp/src/unified_pipeline.rs:320-336` — `process()` analysis frame.
- `cam-isp/src/unified_pipeline.rs:384-398` — `process_with_warp()` (mnn)
  analysis frame; engine result at `:409`.
- `cam-isp/src/unified_pipeline.rs:659-672` — `process_tiled()` per-tile
  analysis; tile result at `:680`.
- `cam-isp/src/unified_pipeline.rs:527-560` — non-mnn `process_with_warp`
  does **not** analyze; engine result at `:547`.
- `cam-ipa/src/context.rs:192` — IPA dummy frame (`aux: None`,
  `IpaContext` stores no last aux — see §4.7).

`UnifiedPipeline` has **no field** to retain the previous `aux`; one must be
added (`last_aux: Option<IspAuxOutput>`), initialized `None` in the `new()`
literal (`unified_pipeline.rs:269-293`).

### 3.4 Neural controller hardcodes placeholder metadata

`neural.rs:300-315` (the values the model actually receives today):

```text
wb_gains [1,1,1] · exposure_time 0.033 · iso_gain 1.0 · target_brightness 0.5
af_position 0.5 · af_sharpness 0.5 · awb_gains [1,1,1] · awb_confidence 0.5
```

Only `histogram`, `cct` (from histogram warm/cool balance), `brightness`,
`contrast`, `noise_level`, `timestamp` are computed. The whole point of
carrying `aux` into the analysis frame is that `wb_gains`/`cct`/histogram
become *measured* values instead of placeholders.

### 3.5 Crate layering decides where code may live (orphan rule)

```text
cam-types          ← bottom. Holds the rectifier ABI (rectifier.rs).
  └ cam-engine-common   ← histogram math home (stats.rs "single source of truth")
      └ cam-isp             ← IspAuxOutput / IspFrame live here
          └ cam-burn        ← depends on cam-isp + cam-engine-common + cam-types
```

- An inherent `impl FrameMetadata { ... }` is legal **only in `cam-types`**.
- The `IspAuxOutput → FrameMetadata` adapter needs `IspAuxOutput`, so it
  must live in **`cam-isp`** (as `impl IspFrame` / free fn — legal, local
  type).
- `cam-types` **cannot** call `cam-engine-common` (C3) — so the format's own
  derivations must be self-contained in `cam-types`, while coarse→256
  expansion + sum-1 normalization (which are also used by controller feeds)
  stay in `cam-engine-common::stats`.

---

## 4. Proposed implementation

### 4.1 Common format — `cam-types/src/frame_metadata.rs` (new, `pub mod frame_metadata`)

```text
FrameMetadata                     // extensible: every measured field is Option
├── timestamp_ns: u64
├── histogram: Vec<f32>           // 256 luma bins, fractions sum 1.0;
│                                 // all-zero = not measured (canonical form)
├── cct: Option<f32>              // Kelvin
├── wb_gains / awb_gains: Option<[f32; 3]>
├── awb_confidence: Option<f32>
├── exposure_time: Option<f32>    // seconds
├── iso_gain: Option<f32>
├── target_brightness: Option<f32>
├── af_position / af_sharpness: Option<f32>
└── brightness / contrast / noise_level: Option<f32>   // derived when absent
```

- **Extensible** = additive `Option` fields with `Default`; new stats never
  break an engine that doesn't produce them (C-§1.4).
- `derive_missing(&mut self)` — inherent method; fills `None`
  brightness/contrast/noise/cct **from the histogram** using the formulas
  currently duplicated in `neural.rs:234-293` and `features.rs:52-70`
  (mean/255, std/255, adjacent-bin noise ∈ [0,0.3], warm/cool cct
  2000..10000 K); with an unusable (all-zero) histogram it fills the neutral
  defaults. Defaults are single-sourced as consts
  (`DEFAULT_BRIGHTNESS = 0.5`, `DEFAULT_CONTRAST = 0.5`,
  `DEFAULT_NOISE = 0.1`, `DEFAULT_CCT = 5500`, `DEFAULT_EXPOSURE = 0.033`,
  `DEFAULT_ISO = 1.0`, `DEFAULT_AF = 0.5`, `DEFAULT_AWB = [1,1,1]`,
  `DEFAULT_AWB_CONFIDENCE = 0.5`) and reused by the projection (C4).
- `impl From<&FrameMetadata> for RectifierMetadata` — the **only**
  host-side projection to the ABI (C2 untouched): histogram scaled to a
  fixed 10 000 counts (the plugin renormalizes, C5), scalars via
  `unwrap_or(DEFAULT_*)`.
- Unit tests: derivation values, defaults, projection, all-zero histogram.

### 4.2 Shared histogram math — `cam-engine-common/src/stats.rs` (extend)

- `expand_histogram_to_256(bins: &[f32]) -> Vec<f32>` — sum-preserving
  coarse→fine: `out[i] = bins[i * n / 256] * n / 256` (for n=16 this is
  exactly burn's `coarse[i/16]/16.0`; n=256 passes through; n=0 → 256
  zeros). Non-finite/negative clamped.
- Existing `normalize_histogram_counts` (sum → 1.0) stays the single
  normalization source (C5); adapters call it after expansion.
- Tests: 16→256 equivalence with the old formula, sum preservation, empty
  input, passthrough.

### 4.3 Frame adapter — `cam-isp/src/pipeline/types/frame.rs`

```text
impl IspFrame {
    pub fn metadata(&self) -> FrameMetadata
}
```

1. `aux` present and `stats_measured` → take `aux.histogram` (16 or 256).
2. Otherwise → luma histogram parsed from `self.data` (the logic moved
   verbatim from `neural.rs:319-345`, so any consumer — neural, analyzer,
   benchmarks — shares one parser).
3. `expand_histogram_to_256` → `normalize_histogram_counts` →
   `FrameMetadata::from_histogram(...)`.
4. Copy `aux.cct`, `aux.wb_gains` (→ both `wb_gains` and `awb_gains`),
   `timestamp_ns`.
5. `derive_missing()`.

No exposure/iso/af mapping here (not measured on the frame, §3.2) — keeps
this step behavior-safe; those arrive as `None` → defaults, exactly today's
placeholders (C4).

### 4.4 `NeuralController` refactor — `cam-isp/src/control/neural.rs`

- `extract_metadata` becomes
  `RectifierMetadata::from(&frame.metadata())` — **infallible**, so
  `analyze_inner` (`:188-221`) loses its `Err` arm; `IspResult`,
  `HISTOGRAM_BINS`, `compute_histogram`, and the brightness/contrast/cct/
  noise blocks are deleted (they now live in one place).
- Result with `aux`: measured histogram + measured wb/cct + real timestamp.
  Result without `aux`: bit-identical to today (C4) — same parser, same
  formulas, same defaults.

### 4.5 `cam-burn` features refactor — `cam-burn/src/features.rs`

- `from_frame` gathers controller state into a `FrameMetadata` (histogram
  via `histogram_from_stats_or_raw` with the coarse path delegating to
  `expand_histogram_to_256`; `cct` from `estimated_cct.unwrap_or(6500)`,
  exposure/iso/awb/vcm as today), sets the unusable-histogram fallbacks
  explicitly (brightness from tone else 0.5, contrast 0.5, noise 0.1,
  histogram = uniform placeholder to preserve the model input), then calls
  `derive_missing()` and packs the 52-float layout **locally** (burn is a
  rectifier engine; its model input layout is internal to it — §1.2).
- Private `histogram_mean/std/noise` (`:157-203`) are deleted in favor of
  `FrameMetadata::derive_missing`.
- The 4 existing tests (`features.rs:213-285`) must pass unchanged: sum
  10 000, coarse expansion, `meta[4]/[5]/[7..10]` training contract, raw
  luminance histogram.

### 4.6 Pipeline wiring — `cam-isp/src/unified_pipeline.rs`

- New field `last_aux: Option<crate::pipeline::IspAuxOutput>` (+ `None` in
  the `new()` literal).
- Analysis frames at `:320`, `:384`, `:659` get `aux: self.last_aux.clone()`.
- After each `engine.process` (`:409`, `:547`, `:680`) store
  `self.last_aux = output.aux.clone()` — one frame of lag, matching the
  engines' documented readback semantics (§3.3).

### 4.7 Deferred / out of scope (recorded, not done here)

- **`cam-ipa`** (`context.rs:192`): its dummy frame also has `aux: None`
  and `IpaContext` keeps no last aux — same wiring pattern applies, but
  IPA has no frame-output path storing aux yet; defer until a consumer
  there needs measured stats.
- **`exposure_time` / `iso_gain` / `af_sharpness` / `af_position` from
  `aux.vcm_position` (i32)**: no well-defined i32→0..=1 VCM mapping is
  wired today (`af.rs` raw units); leave defaulted rather than invent a
  scale (C4). A follow-up can add `IspAuxOutput`-side normalized fields.
- **52-float layout unification** between `cam-burn` and
  `isp-rectifier` — both are rectifier-internal (§1.2); unify only if a
  third consumer appears.
- **Phase 2–5** of `RECTIFIER_ENGINE_UNIFICATION.md` (`RectifierEngine` as
  an `IspEngine` plugin, registry priorities, ABI deletion) — untouched.

---

## 5. Verification plan (C6)

```bash
cargo fmt --all -- --check
for crate in cam-types cam-engine-common cam-isp cam-burn; do
  cargo clippy -p "$crate" --lib --features ... -- -D warnings   # rectifier for cam-isp
done
cargo test -p cam-types --lib
cargo test -p cam-engine-common --lib
cargo test -p cam-isp --lib --features rectifier     # 966 baseline
cargo test -p cam-burn --lib                         # gate gap — run explicitly
cargo check -p cam-isp --all-targets                 # examples/benches not in --lib gate
```

Acceptance: exit 0, zero warnings, the 966 pre-existing cam-isp tests still
green (behavior preservation C4), new tests green, no test deleted or
weakened. Result: met — 970 cam-isp lib tests (4 new), 27 cam-types, 38
cam-engine-common, 56 cam-burn, all passing.

## 6. Risks / open questions

1. **f32 vs u32 derivations** — old neural noise used integer abs diffs on
   counts; the shared f32 version is scale-equivalent but not bit-identical.
   Mock-model tests only assert `wb > 0`, so tolerance is ample; watch the
   suite.
2. **Projection scale (10 000 counts)** — safe only because the plugin
   renormalizes (`isp-rectifier/src/types.rs:54-58`); if a future consumer
   treats counts as absolute, revisit (documented at the site).
3. **`tract` engine fills no `aux`** — its frames fall back to the pixel
   parser (same as today's behavior for any `aux: None` frame).
4. **White-frame bug** (`.agent/briefs/white-frame-investigation.md` in the
   main checkout) is a *separate open regression* — this change must not be
   conflated with it; if output is white during testing, diagnose there.
