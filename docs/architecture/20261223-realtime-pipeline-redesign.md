# Real-time pipeline redesign — design study

**Status:** design study only (read-only w.r.t. code). No `cargo`, no code edits, no ROADMAP/AGENTS.md touch.
**Branch / worktree:** `agent-rt-redesign` on `origin/master a20058bf`, worktree
`/data/data/com.termux/files/home/worktree/todo-rt-redesign`.
**Reference:** arXiv 2611.05008, "Learned Smartphone ISP on Mobile GPUs: Mobile AI 2026 Challenge Report"
(RAW Bayer → RGB on mobile GPUs, 5MP 1920×2560, Adreno 840 / Mali G1-Ultra).
**Trigger:** user directive 2026-12-22 ("redesign the pipeline so it is more fast to do as real time"),
ROADMAP `docs/overview/ROADMAP.md:3302`.

---

## 0. TL;DR

softisp today: **~500 ms/frame ≈ ~4.5 fps** on device (Burn wgpu path), processing the **5.03 MP capture
(2592×1940)** and presenting a **0.48 MP preview (600×800)**, dominated by GPU queue wait (~460 ms blocked on GPU
completion), not compute. The paper shows **5 MP RGB in < 100 ms** on flagship mobile GPUs with **tiny quantized
models (17–242 KB)**, INT8/FP16, depthwise + channel attention, on LiteRT/TFLite GPU delegate. Scaled by pixels
(~20 ms/MP), the paper's budget for our capture is **~100 ms/frame** (5.03 MP, the same class as the paper's 5 MP);
only a learned stage that runs at the 0.48 MP preview itself gets the cheaper **~10 ms**. Against the capture scale
we are **~5× off** (~99 ms/MP in-app today).

This study surveys three redesign directions against the landed measurements, sizes each option's latency budget,
quality evidence needed, and integration cost in *this repo* (which crate hosts it, which engine runs it), identifies the
per-frame critical path, and recommends a single small, independently verifiable first step.

Bottom line up front: option (b) (fixed pipeline + efficiency lessons) is the only one that can land without new
training data or a quality gamble, and it attacks the actually-measured dominant cost (queue wait + upload), but it
cannot by itself reach the paper's ~100 ms capture-scale budget. Option (a) (learned RAW→RGB) is the only path to the
paper's numbers and is the cheapest to *prototype* here because the rectifier already owns ONNX model generation and
CPU inference; its risk is quality at 5.03 MP capture scale (a preview-only learned tail is the cheaper 0.48 MP
variant) and the lack of any learned-ISP training data. Option (c) (hybrid tail) splits the difference. Recommended
first step: **benchmark the existing rectifier model's latency as a learned-stage baseline** on device (it is already
loaded per frame, ~1–2 ms on CPU, zero integration work), then **quantize the current Burn graph to FP16** as the
independent fix that attacks the measured upload/decode bytes without touching quality.

---

## 1. Where the 500 ms goes (landed measurements)

All numbers are from `docs/performance/20261222-hot-path-split-study.md` (device log segment
`05:07:14–05:07:31`, 2026-12-22, Burn wgpu, `FUSED`, dispatches ≈ 290, two ISP workers), cross-cited to the ROADMAP
entry at `docs/overview/ROADMAP.md:3302` which states the **~500 ms/frame (~4.5 fps) at 600×800** baseline that this
redesign must beat.

### 1.1 Measured per-frame breakdown (Burn wgpu, `burn_wgpu timing` columns, steady state)

| bucket | median | range | what it contains | code (file:line) |
|---|---|---|---|---|
| **upload** | 16–27 ms | 13.5–97.9 early | controller lock + param copies, `inputs.clone()`, per-param `Vec` rebuilds (gain map), frame tensor: 20 MB anonymous mmap, per-pixel RAW16 de-interleave into `[1,2,H,W/2]` i32, one 20 MB `queue.write_buffer` | `cam-burn/src/pipeline/exec.rs:231-244`, `:783-893` (de-interleave `:858-878`, upload `:879-892`), `cam-burn/src/pipeline/runtime.rs:104-299`, `cam-types/src/mmap_buffer.rs:105-145` |
| **forward** | 187 ms | 18–383 ms | bind ~27 graph inputs (memoized), replay ~290 lowered ops; contains cubecl implicit waits (submit every 32 tasks, `device.poll(Wait)` after 512 submitted tasks, a `Wait` after 64 pending `write_buffer`s) | `exec.rs:245-458`, `runtime_graph.rs:1068-1122`, `vendor/cubecl-wgpu/src/compute/stream.rs:850-857`, `:879-911`, `:1171-1226`, `:815-847` |
| **decode** | ~180 ms | 175–202 ms | RGB reshape to NCHW, AHB texture lookup, bind-group + dims write, one fullscreen-triangle render pass, `queue.submit`, then **`device.poll(wait_indefinitely)`** at end of AHB pack (`ahb_image.rs:390-397`). Falls back to 5 MB host readback on 9/87 frames when the output AHB is still leased by the presenter. | `exec.rs:459-465`, `:895-1023` (image path `:924-981`), `ahb_image.rs:312-398` (submit `:390`, poll `:394-397`), `pipeline/decode.rs:108-180` |
| **rect** | 115 ms | 3–358 ms | rectifier worker thread: 2 tiny uploads, its own stream's dispatches, then a 4-output `Tensor::cat` + `into_data()` of 20 f32. **The wall is queue wait, not the 80 B payload.** | `engine.rs:483-612`, `:1191-1226`, `model.rs:80-167` (`into_data` `:140`) |
| **stats** | 1.2 ms | 0–96 ms | deferred readback on a detached thread: `Tensor::cat` of 5 stats tensors, `into_data`, parse; consumed one frame later | `exec.rs:1034-1086`, `:492-507`, `engine.rs:886-892` |
| **wait / drain** | — | up to 467 ms | `wait_ms` = rect + display + drain (+ unattributed). `drain_ms` is a telemetry end-of-frame `device.poll(wait_indefinitely)`; 0 when the pack poll already drained the queue. | `engine.rs:938-950`, `telemetry.rs:118-190` |

Cadence: consecutive lines of the same engine are ~480–500 ms apart → **~4 fps aggregate, ~2 fps per worker** at
2592×1940; the `frame took` log (only emitted above the 500 ms budget) shows capture 31 ms / stage ~1 ms / prepare
~2 ms / inference 503–518 ms.

### 1.2 The three resources (CPU / GPU / queue-wait)

The study's central finding: there are **three** resources, not two, and wait is a *conserved quantity* that migrates
between `fwd`, `decode`, `drain` and `rect` (`corr(fwd, wait) = 0.16`; `corr(wait, rect) = 0.69`).

1. **CPU (worker threads):** ~45 ms/frame — de-interleave + param churn + replay (`upload` + min `fwd`). The only
   genuinely "work" part on the worker.
2. **GPU execution:** unknown per kernel (no GPU timestamps in telemetry), bounded by the constant ~180 ms pack-poll
   and drain; two workers × ~180 ms per ~480 ms period ⇒ ~70–75% busy.
3. **Queue wait:** the rest. Most of `fwd` and effectively all of `decode` (the poll) is one worker waiting for GPU
   work that is its own or the peer's. With ~73% GPU busy and a conserved wait, the throughput limit is **GPU work**,
   and the bubbles are the serialization.

Decode does not shrink when forward shrinks (`upload 26.5 + forward 189.2 + decode 179.6` vs `upload 18.2 + forward
18.2 + decode 188.4`): it is the peer's queue, i.e. waiting, not work.

### 1.3 The rectifier is already cheap (and already loaded per frame)

The rectifier is a tiny MLP (hist[256] + meta[52] → 20 ISP params, `isp-rectifier/MODEL_SPECIFICATION.md`): FP32 ~3.2 ms,
INT8 ~1.2 ms on Cortex-A78, model 0.6 MB INT8. In softisp it runs on a background thread (stride knob default 1,
`SOFTISP_BURN_RECTIFIER_STRIDE`) and its median wall (`rect` 115 ms) is almost entirely **queue wait on the shared wgpu
queue**, not inference. It is the repo's only learned stage today and runs via `tract-onnx` on CPU — *not* MNN/Vulkan and
*not* through ONNX→MNN conversion (see `docs/architecture/ARCHITECTURE.md` "Neural Controller").

### 1.4 What the numbers mean for a redesign

* The **upload** (20 MB i32 staging, per-pixel de-interleave, host→GPU write) and **decode** (~180 ms peer-queue poll)
  are the biggest *measured* buckets and are pure overhead relative to a learned RAW→RGB model, which would take the
  sensor buffer verbatim and emit display RGB in one GPU pass.
* The **forward** (~187 ms median) is dominated by submission back-pressure and waits, not kernel time (no GPU
  timestamps exist — see §9 measurement gaps).
* **Stats** (1.2 ms median) and the rectifier's *compute* are negligible; their cost is queue/readback wait.
* The paper's < 100 ms at 5 MP on a flagship implies a **~20 ms/MP** budget ⇒ **~100 ms for our 5.03 MP capture**
  (the same scale as the paper) and only **~10 ms** if a learned stage ran at the **0.48 MP preview** alone. Against
  the capture scale we are **~5× off** (~99 ms/MP in-app), not ~50× (that earlier figure compared the whole 500 ms
  frame with the preview's ~10 ms). And most of the 500 ms is synchronization (~460 ms blocked on GPU completion,
  §1.2), not per-pixel compute: the per-MP budget is a **ceiling for the learned-model track**, not a description of
  the current chain. Option (b) attacks the measurable overheads (queue waits, upload) before any learned model is
  trusted.

---

## 2. What the paper's approach would mean here (three options)

The paper (MiAlgo LKSNet, 2nd place AVC2 at 17.3 KB; UAIC_ISP best perceptual at 242 KB):
`3×3 conv preprocess → 7×7 depthwise × 3×3 conv (multiplicative features) → learnable bias + channel attention → 2×
upsample with skip-connected 3×3 conv features → 3×3 conv RGB output`; losses: MSE + FFT low/high-frequency split +
color loss + LPIPS + SSIM + cosine. Exported to LiteRT/TFLite GPU delegate, INT8/FP16.

Three redesign options, evaluated for softisp at the 5.03 MP capture (2592×1940), presented as a 0.48 MP preview (600×800):

### Option (a) — Tiny learned RAW→RGB ISP replacing stages (or parts)

**Concept:** Train a compact quantized CNN (depthwise/separable + channel attention, ~20–100 KB) that maps RAW Bayer
→ sRGB directly, replacing the hand-tuned head→demosaic→CCM→tail chain (or its enhancement tail). Run it through one of
our existing engines (Burn over wgpu/Vulkan on Android, or MNN Vulkan) as a single graph input → one output.

| aspect | assessment |
|---|---|
| **Expected latency budget** | Paper: 5 MP < 100 ms on Adreno 840 / Mali G1-Ultra ⇒ ~20 ms/MP ⇒ **~100 ms at our 5.03 MP capture** for the model alone (the ~10 ms figure only holds if the learned work itself runs at the 0.48 MP preview, e.g. a preview-only tail). Plus upload (~16–27 ms today, removable via GPU input handoff — already landed, `gpu_input=0` only because the fake camera has no AHB) and display pack. Realistic first target: **~30–50 ms/frame end-to-end** for a preview-scale learned stage at 600×800 once upload is GPU-side (inside the ~100 ms capture-scale ceiling); hitting the paper's ~100 ms with a capture-scale RAW→RGB model is unproven on our hardware (Adreno 642L, one driver build — one device only in the study). |
| **Quality evidence needed** | None exists yet in-repo for RAW→RGB. Must produce: (1) training data (RAW Bayer ↔ RGB pairs, ideally from this sensor/ISP), (2) a quality target (PSNR/SSIM vs the current fixed pipeline on device frames, plus perceptual), (3) INT8 quantization drop ≤ 1% vs FP32 (mirroring the rectifier's existing validation, `MODEL_SPECIFICATION.md` §5), (4) parity vs `CpuEngine` on the same frames (ARCHITECTURE.md §4 warning: an unrecognized ONNX pattern silently falls back to standard ops; a partially matching pattern can be dispatched to the wrong custom shader with no diagnostic). |
| **Integration cost — crate** | Model spec/training lives in **`isp-rectifier/`** (already the ONNX home: `generate_rectifier_model()`, `fusedispcontroller_light*.onnx`, distill script). The learned ISP would be a new model there + a new `IspBlock` (or `IspEngine` path) in **`cam-isp/src/blocks/`** emitting the ONNX graph; ONNX→MNN conversion stays in `cam-isp` (`mnn_io_plan.rs`, `convert_onnx_buffer`). |
| **Integration cost — engine** | **Burn** (`cam-burn`) over wgpu/Vulkan — the app default engine; or **MNN** (`cam-mnn` / `mnn_vulkan`) via the existing fused `isp.*` opset. The rectifier currently uses `tract-onnx` on CPU; a pixel pipeline model must run on GPU, so it would use Burn/MNN, not tract. No new engine crate needed. |
| **Risk** | Highest quality risk: no training data, no quality baseline, unproven on our GPU. Highest integration risk: ONNX pattern must fuse to the intended custom op or the Vulkan path silently misbehaves. Quantization calibration data needed for INT8. |

### Option (b) — Keep the fixed pipeline; apply the paper's efficiency lessons

**Concept:** No learned model. Keep the existing stage chain (head → BLC → WB → demosaic/CCM → downscale → post → display)
but adopt the paper's efficiency playbook: **op fusion** (elementwise chains into one dispatch), **quantization** (FP16
and/or INT8 staging, narrower dtypes), **memory-traffic cuts** (remove the 20 MB i32 staging, GPU input handoff,
persistent staging mapping reuse, output AHB ring), and **queue-wait removal** (scoped/deferred pack poll, fence
handoff, rectifier off the shared queue).

| aspect | assessment |
|---|---|
| **Expected latency budget** | Attacks the measured buckets: upload 16–27 ms → ~2–5 ms (GPU input handoff + staging reuse), decode ~180 ms → ~2–5 ms (scoped/waiter/fence pack poll removes peer-queue wait), forward 187 ms → lower via fusion/quantization (only lever that lowers the floor rather than moving wait, study §4.5). Study's ranked best moves: GPU input handoff (score 3.0), scoped pack wait (2.0), rectifier stride/CPU backend (2.0), output AHB ring (1.5), dispatch fusion/prune (1.25, highest absolute saving). Conservative estimate: **~200–300 ms/frame** on current hardware — a 2–2.5× improvement, still far from the paper's ~100 ms capture-scale budget but the only zero-quality-risk path. |
| **Quality evidence needed** | None for image quality (same graph semantics). Needed: **numerical parity vs `CpuEngine`** for any dtype change (i32→i16/u16 staging, FP16 quantization) and golden-checksum stability (study §4.5: fusion/pruning is high-risk to golden checksums). Perf evidence: GPU timestamps to rank fusion targets (study §6 measurement gaps). |
| **Integration cost — crate** | Changes are **in-repo, no new crates**: `cam-burn/src/pipeline/` (exec.rs upload, runtime_graph.rs writes, `pipeline_fused/med/lite/heavy` generated graphs), `cam-isp/src/blocks/` (block dtype/opset), `cam-types/src/mmap_buffer.rs` (staging reuse), `anw/src/` (presenter depth, AHB ring). |
| **Integration cost — engine** | Burn wgpu (default) primarily; MNN Vulkan secondary. All work inside existing engine crates. |
| **Risk** | Lowest risk, but cannot reach the paper's numbers alone: it removes overhead, not the per-pixel stage compute. A ~5× gap to the paper's capture-scale budget needs an algorithmic change eventually; option (b) is the "buy time" step and is required before option (a) is trustworthy (you need a fast, quantized, fused engine to run the learned model on anyway). |

### Option (c) — Hybrid: current stages for geometry/stats + a learned enhancement tail

**Concept:** Keep the fixed pipeline through demosaic/CCM (geometry + color matrix, where correctness and stats feedback
matter most), then replace the enhancement tail (tone/EE/bilateral/sharpen/wavelet/auto-contrast/display) with a small
learned residual or enhancement network. The rectifier already predicts WB/CCM/tone/zoom from metadata; this extends
the learned idea into the pixel domain, only for the tail.

| aspect | assessment |
|---|---|
| **Expected latency budget** | Tail runs at reduced RGB resolution (post-CCM downscale already shrinks the frame; `tail_w/tail_h` in `profile/chain/core.rs`). The RGB tail is 1296×970 (1.26 MP) in the Burn path today before presentation at 600×800 (0.48 MP), so a tail model at, e.g., half-resolution RGB (~0.31 MP) costs a fraction of option (a)'s 5.03 MP capture-scale model; end-to-end dominated by the unchanged head/demosaic (≈ current forward) plus a few ms tail. Estimate **~150–250 ms/frame** on current scheduling — better than (b) on quality, worse than (a) on latency ceiling. |
| **Quality evidence needed** | Tail must not regress demosaic correctness (colors, moiré) since it only sees post-CCM RGB. Evidence: (1) tail-only quality vs fixed tail on held-out frames, (2) no double-application of WB/CCM (the rectifier already controls those — the tail must not re-color), (3) parity at the tail boundary (CpuEngine vs GPU). |
| **Integration cost — crate** | New learned-tail block in **`cam-isp/src/blocks/`**, model spec in **`isp-rectifier/`**; chain wiring in `cam-isp/src/profile/chain/post.rs` (post-CCM tail). |
| **Integration cost — engine** | Burn or MNN Vulkan; tail is a sub-graph inserted into the existing ONNX emission. |
| **Risk** | Medium: splits the pipeline into two contracts (fixed head + learned tail), boundary quantization and shape
mismatches are new failure modes. Statistically the safest way to introduce a learned stage without retraining a full
RAW→RGB model. |

### Options headline (table summary)

| option | what changes | engine | crate(s) | quality risk | latency target @5.03 MP processed (0.48 MP preview) | reaches paper ~100 ms? |
|---|---|---|---|---|---|---|
| (a) learned RAW→RGB | replace head→tail with tiny quantized CNN | Burn wgpu or MNN Vulkan | `isp-rectifier` (model), `cam-isp` (block/graph), `cam-burn`/`cam-mnn` | **high** (no training data, no baseline) | ~100 ms paper ceiling at capture scale; ~10–50 ms only if the stage runs at the 0.48 MP preview | possible (paper-aligned), unproven here |
| (b) fixed pipeline + efficiency | fusion, FP16/INT8, GPU input handoff, pack-wait removal, AHB ring | Burn wgpu (default), MNN secondary | `cam-burn`, `cam-isp`, `cam-types`, `anw` | **none** (same semantics) | ~200–300 ms | no — removes overhead, not per-pixel compute |
| (c) hybrid tail | fixed head/demosaic + learned enhancement tail | Burn wgpu or MNN Vulkan | `isp-rectifier` (tail model), `cam-isp` (block + chain wiring) | **medium** (tail boundary, no re-color) | ~150–250 ms; a preview-only tail is the ~10 ms variant | no at capture scale |

---

## 3. Critical-path analysis: per-frame vs amortized/movable

### 3.1 What must run per frame (5.03 MP capture → 0.48 MP preview)

From `cam-rust/cam-isp/src/profile/chain/` (`head.rs`, `core.rs`, `post.rs`, `display.rs`) and the burn pipeline
(`cam-rust/cam-burn/src/pipeline/`):

1. **Capture → head:** acquire RAW Bayer frame, black level, unpack/pack to CFA quad (`NormalizeBlcUnpack*Cfa`, `RawInput*Block`, `UnpackBlock`, `CfaBlockPacked`/`CfaBlock`). The head *owns the graph input* — any learned stage must consume this same boundary.
2. **Demosaic + CCM:** Bayer 4→3 channels + color matrix (fused `DemosaicCcmBlock` or separate `DemosaicBlock`+`CcmBlock`). Feeds the stats tap (`aux_hook_src/out`) that the 3A/controller reads — so demosaic must complete before stats, and stats before the next frame's controller update.
3. **Tone/display:** tone curve, output format conversion (ARGB/RGB/FP16), rotate, `DisplayBlock` → present.

Everything after demosaic (post ops: FCS, LDCI, EE, bilateral, vignetting, saturation, colorspace, sharpen, wavelet
denoise, auto-contrast) is per-RGB-pixel and is where the paper's depthwise/attention tail would most naturally slot
(option c) or be replaced wholesale (option a).

### 3.2 What can be amortized or moved off-frame

| item | current cost | amortization / offload |
|---|---|---|
| **Controller / rectifier inference** | hist[256]+meta[52] → 20 params; ~1–2 ms compute, but median wall 115 ms due to queue wait | Already on a background thread with stride knob (`SOFTISP_BURN_RECTIFIER_STRIDE`, default 1 → run every N frames). Move to CPU backend (`NdArray`) to remove it from the shared wgpu queue entirely (study §4.3). Controller params are per-frame but the *inference* can trail by a frame. |
| **Stats readback** | 1.2 ms median, up to 96 ms | Deferred to a reader thread, consumed one frame later (`exec.rs:1034-1086`). Can be skipped on engine B (`set_stats_enabled(false)` — currently still builds the cat; study §4.8) and moved off the worker thread. |
| **Warp / EIS grid** | GDC/EIS grid computation (ONNX `GpuWarp` tensors, docs/architecture §8.2) | Geometry changes slowly; grid can be reused across frames and only recomputed on motion/zoom change. |
| **Upload / staging** | 16–27 ms, 20 MB i32 | GPU input handoff already landed (fill from camera AHB, `begin_gpu_input`); persistent staging-mapping reuse not landed (study §4.7). |
| **Decode / pack wait** | ~180 ms peer-queue poll | Scoped wait, waiter thread, or fence handoff (study §4.2); output AHB ring + presenter depth (study §4.4). |
| **Param uploads** | ~26 param tensors, per-frame `write_buffer`, forced drain after 64 writes | Batch into one/two uniform buffers (study §4.6) or raise `MAX_PENDING_WRITES`. |

**Critical path for a real-time redesign:** capture → head → demosaic → (stats tap → controller next frame) → tone →
display. The rectifier, stats, and warp are off the per-frame critical path already in principle; their measured cost is
queue wait, which options (b) attacks directly.

---

## 4. Recommended first step (small, independently verifiable)

**Do not rewrite the pipeline.** Take the smallest step that produces a number we can trust and that is useful under
*every* option:

> **Benchmark the existing rectifier model's latency as a learned-stage baseline on device**, and **quantize the current
> Burn graph to FP16** as an independent overhead fix.

Why this first step:
* **Zero integration risk:** the rectifier is already loaded per frame (`NeuralController`, tract-onnx CPU, `isp-rectifier/MODEL_SPECIFICATION.md`; `cam-isp/src/rectifier_model.rs` generates the mock ONNX). Its latency (~1.2 ms INT8 / ~3.2 ms FP32 on Cortex-A78 per the spec) is already measured in isolation; measuring it *end-to-end on device* as the first learned-stage baseline costs nothing and informs option (a)'s feasibility.
* **Option-agnostic:** FP16 quantization of the Burn graph helps option (b) directly and is the runtime any option-(a) model would run on. It attacks the measured upload/decode bytes without touching quality.
* **Independently verifiable:** both are pure measurement + one dtype change; each has a clear pass criterion (rectifier: end-to-end ms on device; FP16: parity vs `CpuEngine` golden + lower `upload_bytes`/`fwd_ms`).

Concrete checks:
1. Add one timing line around rectifier inference on device (already instrumented via `note_rect`/`engine.rs:1191-1226`); confirm end-to-end ms and that `rect_ms` is queue-wait-dominated on our GPU.
2. FP16 the Burn staging tensor (currently i32, 20 MB; study §4.9 flags i16/u16 as medium-high risk — FP16 staging is narrower still) and compare `upload_bytes`, `upload` column, `fwd_ms` vs the FP32/i32 baseline; require `CpuEngine` parity on golden frames.

Only after these numbers exist should the team decide between option (a) (needs training data + quality baseline) and option (b) (keep fusing/quantizing the fixed graph).

---

## 5. Risks and open questions

**Risks:**
1. **No training data for option (a).** The rectifier trains from teacher labels (WB/CCM/tone/zoom); a RAW→RGB learned ISP needs RAW↔RGB pairs from this sensor/ISP. Without them, option (a) is a quality gamble with no acceptance criterion.
2. **One device, one driver.** All measurements are Adreno 642L, one build. The paper's Adreno 840 / Mali G1-Ultra numbers will not transfer 1:1; the paper's ~100 ms at 5.03 MP (and the ~10 ms preview figure) is unproven on our silicon until measured.
3. **ONNX pattern fusion.** A learned model's ONNX graph must fuse to the intended custom op (or at least to standard ops MNN/Burn execute correctly). A partially matching pattern can be dispatched to the wrong custom shader with no diagnostic (ARCHITECTURE.md §4). Every new block's GPU result must be validated numerically against `CpuEngine`.
4. **Golden checksums.** Fusion/quantization (option b) changes op counts and bytes; cam-isp golden tests pin checksums. Expect test updates, not silent passes.
5. **Queue wait is conserved.** Removing a wait on one worker moves it to another (study §3); any wait fix must be A/B-measured per worker, not assumed.
6. **No GPU timestamps.** Telemetry cannot separate GPU execution from queue wait; fusion targets are guessed until per-kernel GPU timing lands (study §6).

**Open questions for the user:**
1. Which option to fund first: (b) now (zero quality risk, buys 2–2.5×), (a) later once training data exists (paper-aligned, unproven here), or (c) as the middle path?
2. Is there RAW↔RGB training data (or a path to capture it) for a learned ISP at 5.03 MP capture scale (or a preview-only tail at 0.48 MP)? If not, option (a) cannot be accepted on quality.
3. Is there an acceptance latency target per frame (e.g. ~33 ms for 30 fps = 6.6 ms/MP, ~16 ms for 60 fps = 3.3 ms/MP) at 5.03 MP? The paper's ~20 ms/MP is a flagship-mobile target; our hardware may need a relaxed target.
4. Should the FP16/i16 staging change (option b) proceed as a standalone clippy/golden-clean change while option (a) data is gathered?
5. Who owns the device validation runs (no adb; APK path handed to user, installed via normal Android flow, diagnostics from `/sdcard/download/softisp-app.log` + logcat per AGENTS.md §1.7)?

---

## 6. What this doc does NOT do

* No code edits, no `cargo` commands, no crate changes. Read-only study.
* No edits to `docs/overview/ROADMAP.md` or `AGENTS.md` (per the task boundary).
* No device runs — all numbers are cited from landed measurements (`hot-path-split-study.md`, ROADMAP `:3302`,
  `MODEL_SPECIFICATION.md`, `ARCHITECTURE.md`).

**Deliverable:** this single markdown doc,
`docs/architecture/20261223-realtime-pipeline-redesign.md`, committed on `agent-rt-redesign` in the worktree.
