# Burn as the primary inference engine (2026-12-08)

## Goal

Make the Burn path the engine the camera app actually runs, doing the job MNN
does today, and keep the whole ISP graph on the standard ONNX primitive opset
rather than MNN's fused `isp.*` ops.

## Starting state

`cam-burn` on master could execute primitive LITE/MED/HEAVY/FUSED graphs, but:

- `softisp-anw` defaulted to the `mnn` feature; `burn` was opt-in.
- Burn factories registered with `priority() == 0`, so `select_engine()` could
  never return Burn even when the factories were registered.
- `BurnPipeline::new` rejected the chain the app actually builds. The app's
  FUSED profile is constructed with `opset_mode = 2` (MnnIspMin) and
  `FuseStages::ALL`, so fused `isp.*` blocks failed the primitive guard.
- A nonzero sensor orientation inserts `RotateBlock` into the app chain. The
  committed Burn models are generated from rotate-free canonical chains, so
  chain detection failed with "only supports the LITE, MED, HEAVY and FUSED
  primitive profile chains".

A probe that built the app-shaped FUSED chain reproduced both failures:
`rotate_mode 0` failed the primitive guard, `rotate_mode 1` failed chain
detection.

## Changes

- `cam-burn::engine`:
  - `BurnEngine::build` retargets the head and every aux block with
    `set_opset_mode(Primitive)` before constructing `BurnPipeline`, exactly as
    `cam-burn/build.rs` does when generating the committed models.
  - `BurnPriority = 100` for the instance and both factories (above MNN's 99
    and CPU's 70), so a Burn-enabled build auto-selects Burn. Registration is
    still feature-gated, so MNN-only builds are unchanged.
- `cam-isp::pipeline::IspBlock` gained `rotate_mode()` (default `None`);
  `RotateBlock` returns its mode. `cam-burn::pipeline` strips the orientation
  block from the structural match, keeps the mode, and replays the same
  `Transpose` / `HFlip` / `VFlip` decomposition on the host after the generated
  model. This matches the ONNX block pixel for pixel.
- `softisp-anw` now defaults to the `burn` feature. `mnn`, `direct_vulkan` and
  the CPU-only build remain available.

After the changes the app-shaped FUSED chain builds and runs in both
orientations: an 8x4 RAW frame produces a 4x2 frame with `rotate_mode 0` and a
2x4 frame with `rotate_mode 1`, with identical byte counts.

## App log findings (second pass)

The first on-device run of the Burn build selected Burn correctly
(`Registered engine: burn_cpu (priority=100)`,
`softisp camera starting (sdk 35, engine burn_cpu)`, `ISP engine: burn_cpu`)
but `engine.build` failed:

```
Burn engine only supports the LITE, MED, HEAVY and FUSED primitive profile
chains; got [..., stats_downscale, zone_stats, ...]
```

Above `stats_downscale_max` the profile inserts a shared `StatsDownscaleBlock`
into the aux chain, so the app's chain differs from the canonical 64x64 chain.
The block is not part of the generated Burn model (it only feeds reductions the
model computes internally), so `IspBlock::is_stats_preprocess()` now marks it
and Burn strips it from the structural match, like the orientation block.

## First on-device run

With the chain match fixed, the app built both Burn engines and ran:

```
Registered engine: burn_cpu (priority=100)
Selected engine: burn_cpu (priority=100)
ISP engine: burn_cpu
pipeline built: profile FUSED at 1600x1200px (two ISP workers)
```

The orientation replay worked: an 800x600 landscape RGB frame came out as
600x800 portrait. Two problems showed up in the frame loop:

1. Every frame was rejected by the presenter:
   `present failed: source frame too small: 960000 bytes for 600x800 BGRA,
   need 1920000`. Burn decoded `PackedRgb` as two pixels per word, but the
   window blit expects the fused display layout: one BGRA word per pixel
   (`isp.display_uint32_bgra`). The frame stats read the packed bytes as BGRA
   and reported magenta, a consequence of the same mismatch.
2. Frame timing showed `mnn_inference 0.0` for Burn, because only the MNN path
   propagated the engine's `inference_duration_ns` into the log line.

Fixes: the Burn build now requests `OutputFormat::Bgra` (the host-decoded,
interleaved layout the presenter consumes); MNN keeps `PackedRgb` because its
fused shader writes the words directly. The generic engine path now forwards
`inference_duration_ns`, so Burn inference time appears in the frame log.

Remaining: `burn_cpu` runs at roughly one frame per second at 1600x1200
(NdArray CPU); the Vulkan Burn backend is the follow-up for real-time rates.

## Colour analysis: black level units and the neural CCM

With the BGRA fix deployed, presentation succeeds and the frame log reports
Burn inference (`mnn_inference` ~510-690 ms). The preview statistics were
still solid magenta: `rgb mean [255.0,0.0,255.0]`.

Reproduced in a probe running the app-shaped FUSED chain at 1600x1200: the
green plane was exactly zero and R/B were ~1.07 at every resolution.

Two independent defects were found by bisecting the pipeline parameters:

1. **Black level was not normalised.** The primitive graph computes
   `raw / max_val` and only then subtracts `blc_vals`, but the engine wrote the
   sensor's raw counts (64 on this 10-bit sensor) into the tensor. Every pixel
   went negative and clamped to zero; a non-neutral CCM then turned the clipped
   values into solid magenta. The app always passes `black_level`, so every
   real run was affected. `apply_runtime_inputs` now scales BLC by
   `1 / sensor_max`, matching the graph's normalisation. With the fix the
   probe produces a full-range image (RGB means ~[156, 170, 202] at
   1600x1200) instead of a flat colour.
2. **The neural CCM is not a valid colour matrix.** The rectifier predicts

   ```
   CCM rows: [ 0.037, -0.290, -0.352]  sum -0.605
             [-0.093, -0.230,  0.263]  sum -0.060
             [-0.614,  0.479, -0.149]  sum -0.284
   WB:       [ 0.666,  0.755,  1.160]
   ```

   A CCM preserves neutral (rows sum to ~1), and `MODEL_SPECIFICATION.md` says
   the WB green channel is the reference (≈1.0). Neither holds. `tuned_params`
   now normalises WB by its green channel and rejects a CCM whose rows do not
   sum into [0.5, 1.5] or whose entries exceed ±2, falling back to the
   controller's guarded CCM *and* AWB with a one-time warning.

   The metadata encoding in `features.rs` also drifted from the training
   layout (`collect_teacher_dataset_production.py`: cct, wb[3], exposure in
   seconds, iso/100, focus, sharpness, brightness, contrast, noise, then 15
   AWB extras and 26 CCM extras), but re-encoding is not the fix: feeding the
   model the training layout, the current layout, or all zeros changes its CCM
   rows by less than 0.05 (all sum to roughly -0.9 / -0.1 / -0.4). The
   committed model is degenerate for this head, so the guard keeps it
   disabled until the model is retrained or replaced.

   The neural tone head was also overriding the controller's tone. It predicts
   gamma ≈ 1.08 while the classical controller converges to 2.2-2.6, so the
   picture lost most of its exposure lift and darkened to black over ~25 s.
   The fallback now keeps the controller's CCM, AWB **and** tone together.
   After redeploying, the on-device run is neutral grey instead of magenta or
   black (`rgb mean` ~[25, 23, 24], non-black 100%, CCT 4711) and no frame is
   fully black. It is still dim and slow (~4 s/frame in that run), which are
   the remaining quality follow-ups.

After redeploying, the on-device run (16:59) shows one guard warning and no
magenta: `rgb mean` moves from `[0,0,0]` to `[10.6, 57.6, 60.4]` over 105
frames as AWB converges (CCT 4722), `non-black` rises to 80.7%, and there are
no `ERROR`/`FATAL` lines. The frame is still dim and slow (~1.8 s/frame at
1600x1200 on `burn_cpu`), which are the remaining quality follow-ups.

## Parity with the MNN path

`BurnEngine` now mirrors `MnnEngine` on the wiring that the app relies on:

- **Shared 3A controller.** `BurnEngine::share_controller` accepts the same
  `Arc<Mutex<IspController>>` as MNN, so the two ping-pong workers agree on
  AWB/CCM/tone. `set_stats_enabled` marks engine B as a consumer only, exactly
  like the MNN wiring.
- **Zone statistics.** The zone output's `(rows, cols)` now reach the engine,
  which initialises `IspController`'s zone grid before feeding it.
- **AHB slots.** `pipeline_runner` treats Burn like MNN when deciding
  `uses_ahb`: the input staging AHB (opt-in) and output AHB (when the presenter
  consumes one) are offered to Burn, and Burn takes the CPU window for the
  output buffer. Burn is kept off the raw camera AHB handle, which needs a GPU
  import it does not have; it reads the CPU-mapped staging AHB instead.

Still different from MNN:

- **Backend.** MNN runs its fused ops on Vulkan; Burn runs the primitive graph
  on the NdArray CPU backend (`burn_cpu`). Frame time is seconds, not
  milliseconds. `cam-burn` has an optional `vulkan` feature, but enabling it on
  the device is a separate build/verification step.
- **Stats handoff.** MNN stages stats through the rolling write/process/ready
  slots; Burn updates the controller from the pipeline output directly and
  rotates afterwards. With engine B as a pure consumer the visible behaviour
  matches, but the deferred-readback path is not byte-identical.
- **Zone grid size.** The committed models bake the 64x64 AveragePool kernel,
  so at sensor resolution Burn produces a much finer zone grid than MNN's 6x8.

## Verification

## Verification

- `cargo fmt --all -- --check`
- `cargo clippy -p cam-burn --lib -- -D warnings`
- `cargo clippy -p cam-isp --lib --features rectifier -- -D warnings`
- `cargo test -p cam-burn --lib --no-fail-fast`: **20 passed**
- `cargo test -p cam-isp --lib --features rectifier --no-fail-fast`:
  **862 passed, 3 ignored**
- `cargo check -p softisp-anw` (Burn default) and
  `cargo check -p softisp-anw --no-default-features --features mnn`: both clean.

## Follow-ups

- The app shares one 3A controller between the two ping-pong MNN workers via
  `share_controller`; `BurnEngine` still owns a per-instance
  `Mutex<IspController>`. Sharing it would make the two Burn workers agree on
  AWB/CCM state. Not required for the pipeline to run.
- AHB input/output stays disabled for Burn: `pipeline_runner` only takes the
  AHB path for MNN / direct Vulkan, and Burn needs a mapped host pointer.
- The Burn backend is `burn_cpu` (NdArray). `cam-burn` already exposes a
  `vulkan` feature; enabling it on device is a separate step.
- Zone statistics: the committed FUSED model bakes the AveragePool kernel from
  the 64x64 canonical build ([11,8], 6x8 zones). At sensor resolution the
  pooled grid is larger (e.g. 35x64 at 1024x768), and `BurnEngine` never calls
  `IspController::init_zone_stats`, so multi-illuminant zone AWB is inactive on
  the Burn path. Channel means and tone stats use ReduceMean and are
  resolution-independent, so grey-world AWB and AE metering still work.
