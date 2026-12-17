# In-graph LSC/vignetting gain-map generation — design (2026-12-17)

Status: design approved (direction: generate the map within the graph from
lens-character metadata instead of uploading a big tensor per frame).
Implementation not started. Related: `docs/performance/MMAP_BUFFER_AUDIT.md`
TODO item 1 (largest remaining per-frame host churn).

## Problem

On the default runtime-graph path every frame, the Burn pipeline rebuilds and
re-uploads the LSC gain map on the host:

1. `cam-rust/cam-burn/src/pipeline/runtime.rs:268-289`
   (`apply_runtime_inputs`) builds the `[1,4,gain_h,gain_w]` f32 map
   (20.1 MB at 2592x1940 preview): `vec![1.0; ...]` when
   `lsc_strength <= 0.001`, else `VignettingBlock::gain_map_channels(...)`
   (a 1.26M-iteration `sqrt` + `powf` loop plus a 4-channel replicate).
2. `spec.rs:131-133` (`set_f32_shaped`) copies it into the per-frame `Inputs`
   clone (`values.to_vec()`).
3. `runtime_graph.rs:348-364` (`spec_data`) clones it again, and
   `RuntimeSession::run` (`runtime_graph.rs:936-954`) re-uploads every graph
   input every frame — including this static-shape map.

Only HEAVY/FUSED declare the map (`generated/pipeline_meta.rs:84,141`);
LITE/MED never bind it. The persistent `self.inputs.clone()` (`exec.rs:193`)
is *not* an extra copy — the canonical spec holds a 16 KB 32x32 zero default
(`canonical_blocks` is built at 64x64). MNN does **not** pay this per frame:
`write_vignetting_gain` runs only inside the `needs_resize` branch
(`mnnengine/staged.rs:187-192`), i.e. once per geometry (with a pre-existing
staleness quirk: the applied strength freezes until the next resize).

## Design: compute the map inside the graph (Option B)

`VignettingBlock` emits the gain-map computation as ONNX nodes instead of an
external `vignetting/gain_map` runtime input. The only per-frame runtime
input is the 4-byte scalar `lsc_strength`; falloff (2.0) and center (0.5)
are static per block instance and baked.

### Gate on opset mode

- `BlockOpsetMode::Primitive` (Burn runtime graph; `RuntimeSession::from_blocks`
  and the Burn `build()` retarget the chain to it) → in-graph form.
- `Custom` / `MnnIspMin` (MNN; `VignettingBlock` keeps the trait default) →
  legacy form unchanged (`Mul(frame, gain_map)` + `gain_map` extra input).
  MNN sessions `resizeSession`, so baked grids would break shape propagation
  at non-baked sizes — the documented reason the map is a runtime input today.

### Constants and nodes

With falloff = 2.0 baked, `r^falloff` **is** `r²`: no `Sqrt`/`Pow` needed.
Per-instance initializers (`ns` = `vignetting_lsc` / `vignetting`):

| Initializer | Shape | Values |
|---|---|---|
| `{ns}/grid_x2` | `[1,1,1,W]` | `(x − center_x·W)² / md2`, `md2 = (W/2)² + (H/2)²` |
| `{ns}/grid_y2` | `[1,1,H,1]` | `(y − center_y·H)² / md2` |
| `{ns}/one` | `[1]` | `1.0` |
| `{ns}/clip_min` | `[1]` | `0.1` |

Total ≈ 9 KB at 2592x1940 (256 B at canonical 64x64) — thin 1-D grids plus
broadcast replace any 2-D grid, so the "~5 MB initializer" concern does not
arise. Initializers (not extra-inputs-with-defaults) land in the lowered
graph's initializer list: `RuntimeSession` uploads them **once per session**
and frames clone handles (Arc bump); extra inputs would be re-uploaded every
frame (`runtime_graph.rs:945-954`). Precedent: `CoarseHistogramBlock`
initializers already lower and run (`blocks/stats/histogram.rs:212-217`).

Node sequence (Primitive mode):

```
r2   = Add({ns}/grid_x2, {ns}/grid_y2)     # [1,1,1,W]+[1,1,H,1] → [1,1,H,W]
sr   = Mul({ns}/strength, r2)              # strength: runtime input [1]
t    = Sub({ns}/one, sr)                   # 1 − strength·r²
c    = Max(t, {ns}/clip_min)               # max(·, 0.1) — host `.max(0.1)`
gain = Div({ns}/one, c)                    # 1/· — bit-identical to host 1.0/x
out  = Mul(<frame input>, gain)            # [1,C,H,W] × [1,1,H,W] broadcast
```

The map becomes `[1,1,H,W]`; the `channels` plane axis existed only so the
host `Mul` broadcast plane-by-plane. `strength_tensor()` mirrors
`gain_map_tensor()` (`vignetting_lsc/strength`, `vignetting/strength`).

All required ops are already supported end-to-end (`onnx-ir-burn-ir`:
arithmetic, `Max` via fold_pair → Lower/Greater/MaskWhere; mixed-rank
binaries left-pad the lower-rank operand, `lower.rs:221-230`). **No additions
to the lowerer are required.** The one unproven combination — mixed-rank
initializer + graph input inside a lowered chain — gets a spike test before
landing (fallback: explicit `Reshape`s, still no new ops).

Fully in-graph coordinate synthesis (no initializer) is a NO-GO: burn-ir has
no dynamic-shape ops (`Size` folds constant; no `Range`), and the runtime
graph is resolution-locked by construction anyway.

### Math parity

Host: `r = sqrt(dx²+dy²)/md`, `powf(r, 2.0)`, `1 − s·r²`, `max(·, 0.1)`,
`1/·`. In-graph: `dx²/md² + dy²/md²` directly. Deviation is a few f32 ulps
(≤1e-6 absolute on gains in [1.0, ~1.3]); GPU `powf` is not bit-equal to
`x·x` anyway, so bit-exactness against host `powf` is not achievable by any
in-graph form and not required (existing e2e tolerance is 1e-3). Pin formula
equivalence with a host-side unit test (rel tol 1e-5 across strengths/sizes).
Identity case is bit-exact: `strength = 0` ⇒ `1/1 = 1` exactly, matching
today's `vec![1.0; ...]`. `apply_runtime_inputs` keeps the `<= 0.001 → 0.0`
threshold when binding the scalar.

### Landing: runtime-graph-first, transitional dual declaration

The committed generated models **cannot** host the in-graph form: their frame
input is resolution-agnostic (`dim_param`), while baked grids compute a
fixed-size map that cannot broadcast at other resolutions. The runtime graph
composes ONNX from the live chain at launch, so it is resolution-correct.

- Chain (Primitive mode) declares **both** `{ns}/strength` and
  `{ns}/gain_map` (the latter a transitional dead declaration: nodes no longer
  read it; `select_graph_outputs` prunes it from the lowered IR; committed
  metadata still lists it, and `Inputs::from_blocks` requires the declaration
  to resolve).
- `pipeline_meta.rs`, `exec.rs` forward calls, committed generated modules:
  untouched. The generated fallback (Heavy/Fused `vignetting_lsc_gain_map`
  Tensor<4> args) keeps working as today.
- `apply_runtime_inputs(inputs, context, runtime_graph)`: binds the strength
  scalars unconditionally; the 20 MB map-build loop runs only when
  `!runtime_graph` (generated path).
- Resize: no new invalidation — grids are part of the composed ONNX bytes,
  which key the process-wide lowered cache; a resolution change produces a
  different cache entry and a fresh one-time initializer upload.
- Cleanup (when generated models are deleted per ROADMAP): drop the dead
  gain-map declaration, the metadata entries, and the map-build loop in one
  commit.

### Per-frame cost (2592x1940 preview, FUSED)

| | Today (runtime graph) | Option B |
|---|---|---|
| Host map build | 1.26M × (sqrt+powf) + 20.1 MB | 4 bytes |
| Host copies | 2 × 20.1 MB | ~0 |
| Upload | 20.1 MB/frame | 4 B/frame (+9 KB once/session) |
| GPU | ~60 MB (Mul) | ~90–95 MB (5 unfused dispatches, +1–2 ms est.) |

Directionally a clear win for the host-critical path (the CPU prep loop sheds
a 1.26M-iteration transcendental loop plus ~80 MB churn); the 5 extra
unfused dispatches land on the GPU queue. Measure with the existing
`last_phase_ns` telemetry (`exec.rs:426-433`, logged every 10 frames) before
and after — do not trust the estimates.

## Implementation plan

| # | Commit | Content |
|---|--------|---------|
| 1 | `feat(isp): emit in-graph LSC gain map from strength scalar in primitive mode` | `vignetting.rs`: `strength_tensor()`, Primitive `nodes()`/`initializers()`/`extra_inputs()`/`extra_input_defaults()`, doc reword, unit tests (formula equivalence, identity, shapes). Legacy path byte-identical. |
| 2 | `feat(burn): bind LSC strength scalar, skip host gain-map build on the runtime graph` | `runtime.rs`, `exec.rs`, `runtime_graph.rs` test call site. |
| 3 | `test(burn): prove the in-graph LSC subgraph lowers and runs` | HEAVY 64x64 `RuntimeSession` build + run (the lowering spike); strength 0.0 vs 0.5 sanity. Do this before wiring commit 2 if the spike fails. |
| 4 | `docs`: mark the audit TODO resolved; note the transitional declaration | `MMAP_BUFFER_AUDIT.md`, `ROADMAP.md`, `docs/api/CAM_BURN.md`. |

Blast radius: `cam-tract` also forces Primitive and will receive the in-graph
emission (standard ops; FUSED already does not plan under tract). `cam-cpu`/
`cam-vulkan`/`cam-mnn` do not compose. `cam-isp/tests/*` and
`profile/mod.rs:1271-1293` use default (Custom) mode → legacy → unaffected.

## Interim fallback: host-side cache (Option A)

If the spike or the phase telemetry shows the 5 unfused dispatches regress the
frame budget: cache the built map keyed by
`(name, gain_h, gain_w, channels, quantized strength)` (strength EMA α=0.05
moves every frame, so quantize, e.g. 1/512 steps; |Δgain| ≤ ~0.1%) with a
persistent device tensor per graph input (Burn `Tensor` clone is an Arc bump
on wgpu). Steady state ≈ zero host cost; scene transitions pay today's build.
Caution: MNN's `UploadCache` dedup is off by default after the colour-cast
incident (`docs/isp/20261126-upload-dedup-critical-path.md`) — test key
transitions explicitly.

## Discovered regression (independent fix)

`7a5287a0` ("fix(engine): give engine cdylibs a SONAME…", 2026-12-16) deleted
293 lines from `cam-rust/cam-burn/build.rs` — the entire `onnx-import`
regeneration path (compose canonical chain → `onnx_compat` → `select_graph_outputs`
→ `burn_onnx::ModelGen` → source patches → `pipeline_meta.rs` writer) — while
its stated scope was SONAME only. `Cargo.toml` still declares the feature;
`runtime_graph.rs:1035-1045` and `ROADMAP.md` still reference it. Restoring it
(from `7a5287a0^:cam-rust/cam-burn/build.rs`, adopting the newer
`#[cfg(any(test, feature = "burn-runtime-graph"))]` OUTPUTS consts) unblocks
committed-model regeneration and the ignored HEAVY/FUSED parity test; it is
not a dependency of the in-graph landing.

Also filed as knowledge: committed HEAVY/FUSED generated models are already
stale (last generated 2026-12-12, before the 2026-12-13/17 display changes);
`center_x/center_y` are dead fields today (`gain_map()` hardcodes 0.5); the
in-graph form finally makes the lens-metadata fields real.