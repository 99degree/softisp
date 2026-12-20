# Bayer scene generator + offline test loop (M1 design record; 2026-12-20)

> **Status: M1 LANDED (2026-12-20)** — branch `agent-bayer-scene-generator`
> (8 commits, rebased onto `e0a9569d`): `src/scene_generator.rs` + inline
> tests, `tests/test_scene_generator.rs`, `examples/scene_offline_loop.rs`,
> corpus gitignore safety, direct-file `CapturedSpec.file` (M2 capture shape),
> and the `test_golden_image.rs` graceful-skip fix. Central verification:
> fmt + clippy `-D warnings` clean; cam-isp lib 987/0/6 (+4 inline),
> test_scene_generator 10/0, test_golden_image 6/0 (graceful skip, corpus
> absent), example check + `--tests --no-run` compile gate clean. M2 (device
> RAW capture, user-owned install) and M3 (device loop + enhancement
> analysis) remain pending. Graduated from `.agent/briefs/` per AGENTS.md
> §1.1.

> **User request (2026-12-20):** "user want to have a bayer picture captured
> and this is as the source for bayer generator that variate slowly its like
> tone, color, white balance etc, thus as a replacement for real camera. then
> can offline test the pipeline and engine, after that, monitor the output and
> see what should be enhanced. and make it as a auto test loop."
>
> ROADMAP entry recorded (this is test/pipeline work — the libcamera no-ROADMAP
> directive does NOT apply here).

## 1. Goal

Replace the real camera with a **replay/variation generator** seeded by a
captured Bayer picture, so the pipeline + engines can be tested **offline**
(no camera), the output **monitored** for quality signals ("what should be
enhanced"), all wrapped in an **automatic test loop**.

## 2. Current state (investigated 2026-12-20)

- `cam-rust/cam-isp/src/synth_bayer.rs` — 5 pure-synthetic generators
  (`bayer_constant`, `bayer_rainbow`, `bayer_maze`, `bayer_color_diffuse`,
  `bayer_stress`), packed LE u16 for `ProcessParams::new()`. No captured base.
- `anw/src/debug_capture.rs` — captures the **display output** only
  (`/sdcard/download/capture_display.bin` + `capture_surface.bin`, armed via
  shim intent `softisp_cmd=capture`, `burn-wgpu`-gated). **No RAW-input
  capture exists.**
- Sensor-corpus infrastructure exists but is EMPTY and was **never tracked in
  git** (imagery rule: captured imagery stays out of the repo):
  `cam-rust/cam-isp/tests/test_golden_image.rs` `load_sensor()` expects
  `fuzz/testdata/sensors/<name>/` dirs with `properties.json` + `gradient.raw`
  (sensors: imx586, ov13858, hi1336, s5k3l6). The corpus tests `.expect()` →
  **they panic on a fresh checkout today** (pre-existing; CI never ran this
  target — the new compile gate only compiles it).
- `IspFrame::aux` carries `stats_measured`/`calibration_stats` (+ MNN-only
  `timing`) — the monitoring substrate (engine-agnostic pilot design §1.2).
- Engine-agnostic pilot in flight (`agent-engine-agnostic-pilot`): the offline
  driver should NOT touch `tests/common/` (pilot's territory) — it lives in
  `src/` + its own test/example files.

## 3. Design

### M1 — generator + offline driver + monitor + loop (host-side, hermetic; subagent)

1. **`cam-rust/cam-isp/src/scene_generator.rs`** (new lib module):
   - `SceneSource::Synthetic(kind)` — wraps the existing `synth_bayer` fns.
   - `SceneSource::Captured { dir_or_file, ... }` — loads a captured Bayer
     corpus: either the golden-test layout (`properties.json` + `gradient.raw`)
     or a simple raw file + explicit params (w/h/bits/bayer). Corpus location:
     `SOFTISP_SENSOR_CORPUS` env override → `fuzz/testdata/sensors` fallback
     (matches `load_sensor`'s search paths).
   - `SceneGenerator::next_frame(frame_idx) -> Vec<u8>`: base frame +
     **slow variation** — per-channel gain (white balance), gamma/exposure
     curve (tone), color-matrix-ish drift (color) — applied as a multiplicative/
     additive transform on the u16 Bayer values with saturation. Variation is
     smooth (keyframe interpolation, period of hundreds of frames) and
     **deterministic** (seeded PRNG from frame_idx → reproducible loops).
2. **`cam-rust/cam-isp/tests/test_scene_generator.rs`** (hermetic): determinism
   (same idx → identical bytes), variation smoothness (consecutive frames differ
   below a threshold), u16 saturation bounds, captured-source graceful skip when
   the corpus is absent, all synthetic kinds accept variation.
3. **`cam-rust/cam-isp/examples/scene_offline_loop.rs`** (the auto test loop +
   monitor): engine via **runtime** `select_engine_by_name` (default `cpu`; NO
   compile-time mnn references — must survive `--all-targets --features
   rectifier`); drives `SceneGenerator` frames through `IspEngine::process`;
   per-frame metrics: `stats_measured`/`calibration_stats` fields, frame
   checksum, per-channel gain estimates, wall time (+ MNN `timing` when
   present); anomaly detection (variation discontinuities, out-of-range stats,
   engine errors); report to stdout + optional JSONL path (user-supplied,
   outside the repo); env knobs `SCENE_ENGINE/SCENE_FRAMES/SCENE_W/SCENE_H/
   SCENE_SOURCE/SCENE_OUT/SCENE_VARIATION`.
4. **Imagery safety:** gitignore the corpus contents
   (`fuzz/testdata/sensors/*` + `!…/.gitkeep`) so captured files can never be
   committed accidentally.

### M2 — capture on device (user-owned; small anw change)

- Extend `anw/src/debug_capture.rs` (or a sibling) with a **RAW-input** arm:
  dump the captured RAW16 frame + a properties sidecar (w/h/bits/bayer/sensor)
  to `/sdcard/download/capture_bayer_<sensor>.bin` (+ `.json`), armed by a shim
  control intent (e.g. `softisp_cmd=capture_raw`). Build the APK; **user
  installs + runs** (§1.7 — user owns device lifecycle). Captures land outside
  the repo; user copies them into the corpus location (`SOFTISP_SENSOR_CORPUS`).

### M3 — device auto-loop + enhancement analysis

- Run the loop on device against the captured corpus (probe/example via the
  shim flow); read the monitor report; turn "what should be enhanced" into
  engine/pipeline ROADMAP todos (that ROADMAP recording happens at M3 analysis
  time).

## 4. Dependencies

- M1 is independent (host-side, hermetic). It must NOT touch `tests/common/`,
  `probe_stats_reduce.rs`, or `pipeline_test.rs` (in-flight pilot's files) and
  must not edit `cam-rust/cam-isp/Cargo.toml`/ci.yml (landing coordination).
- The offline driver benefits from the pilot's `common/params.rs` (ProcessParams
  amortization) but must not WAIT for it — inline the param construction if the
  pilot hasn't landed (note as assumption).
- M2 gates M3 (real corpus). M2 needs the user's device install.
- Related follow-up: `test_golden_image.rs` corpus tests panic when the corpus
  is absent (never tracked) — make them skip gracefully OR populate the corpus
  (M2 output) — recorded in ROADMAP.

## 5. Log

- 2026-12-20: request received; current state investigated (synth_bayer,
  debug_capture, corpus infra); brief written; ROADMAP entry recorded; M1
  subagent launched on `~/worktree/bayer-scene-generator`.
- 2026-12-20 (landing): subagent died mid-run (background-service TLS
  error) after committing the generator + tests + example; the main agent
  completed the draft (direct-file hunk, golden-image graceful skip,
  rustfmt, one example compile fix — `Duration` division), fixed a vacuous
  u16 assert in the saturation test, ran the central gate (all green, see
  header), and landed. M2/M3 open.