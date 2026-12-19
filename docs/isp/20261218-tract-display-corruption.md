# Tract engine output corruption — root-cause analysis (device, 2026-12-18)

Session: `agent-tract-resize` worktree, base `origin/master` 49717801.
Device evidence: `/sdcard/download/softisp-app.log` (sessions 12:57 and 13:05 UTC =
20:57/21:05 local), screenshots `Screenshot_20261218-2057{38,53}`,
`...-205820_...` (viewed in place, never copied into the repo).

## Symptoms

1. Startup warning, every session:
   `tract: type analysis failed (Translating node #43 "RgbDownscaleBlock/frame" Resize …
   Neither sizes nor scales makes sense: input_shape: [1,3,970,1296], scale: Some(0,F32),
   sizes: None); pinning parameter inputs until shapes resolve`
   followed by `tract: pinned 'RgbDownscaleBlock/sizes' to resolve shapes`.
2. Display corruption: per-pixel green/magenta/purple speckle over the whole letterboxed
   970x1296 frame with a faint warm central blob. Frames ~500-900 ms (CPU-ish timings in
   the log are mislabelled `mnn_inference`; the selected engine is tract). App stats lines
   report healthy per-channel means ([129,127,128]-ish, max 255, non-black 100%).

## Evidence gathered

### Screenshot forensics (pure-Python PNG decode, `.tmp/pngstat.py`, scratch only)

- Channel B: mean ~133, std ~64, lag-1 autocorrelation ~0.09 → per-pixel white noise.
- Channel G: mean ~128, std ~72, lag-1 autocorrelation ~0.13 → white noise plus a smooth
  component correlated with R (corr(R,G) ≈ 0.65 ⇒ G ≈ 0.65·smooth + white).
- Channel R: mean ~130, std ~22, lag-1 autocorrelation ~0.27-0.38 → smooth image (the blob).
- Uniform-random byte statistics (std ≈ 72 ≈ uniform[0,255], mean ≈ 127.5) in G and B.
- Duplicated columns/rows in the screenshot are nearest-neighbour upscale artifacts
  (970→1078 px), not pipeline structure.

So: the presented BGRA bytes carry a smooth R field and white-noise G/B fields with
correct per-channel means. The app's "healthy rgb mean" lines are consistent with the
corruption (the means of noisy bytes with a correct distribution are also ~128), so the
stats lines are NOT independent evidence of picture health.

### The Resize warning and the pin are benign (hypotheses a/c disproved)

- `cam-rust/cam-isp/src/profile/chain/core.rs:171-201`: LITE (`declares_rgb_working_size`,
  `post_ccm_downscale == (0,0)`) builds `RgbDownscaleBlock::new(ds_w, ds_h)` with
  `(ds_w, ds_h) == (rgb_w, rgb_h) == (1296, 970)` — the Resize is an **identity** resample
  (1296x970 → 1296x970). It only exists to declare the RGB working size.
- `cam-rust/cam-isp/src/blocks/rgb_downscale.rs:157-209`: primitive form emits
  `Resize(X, roi, scales, sizes)` with empty `roi`/`scales` initializers and `sizes` as an
  INT64[4] graph input defaulting to `[1,3,970,1296]`. Tract's type analysis cannot prove
  the output shape without `sizes` (hence the warning); `pin_until_typed`
  (`cam-rust/cam-tract/src/engine.rs:982`) sorts integer geometry first, pins exactly
  `RgbDownscaleBlock/sizes`, and typing succeeds (log: "pinned 'RgbDownscaleBlock/sizes'
  to resolve shapes"). The pin gives a constant fact only; the input stays live and is fed
  the same default every frame. No wrong scale can reach the picture.
- On the wgpu backend `GpuResize` bakes an identity plan (axes empty → `forwards_input`
  passthrough, `tract-gpu/src/ops/resize.rs:36-70`); on CPU the op is identity for equal
  shapes. Either way the node is a no-op. **The warning is cosmetic.**

### Where the corruption actually lives

- Device log: `tract: plan ready on Wgpu (24 inputs, 14 outputs, display 'DisplayBlock/frame'
  at 11, 2 stats)` in every session — the device plan always takes the tract-wgpu
  (Vulkan/Adreno) transform. `anw` classifies tract frames as `FrameKind::Bgra`
  (`config.float_output()` is hard `false`, `anw/src/pipeline.rs:49`), presents them through
  the nearest-neighbour BGRA blit, and the app stats read the same host bytes — so the
  corrupted bytes are the IspFrame data the plan produced, not a present-path artifact.
- The display chain is `raw_float → unpack_cfa → blc → demosaic → ccm_ccm →
  rgb_downscale(identity) → tone → display` (log block list; lsc/bayer_wb elided).
  Every stage is linear (Convs) or pointwise (Blc adds, tone Pow/Clip, display pack
  Mul/Mul/ReduceSum/Cast/Add, `cam-rust/cam-isp/src/blocks/display.rs:583-621`).
  **No linear or pointwise op can turn smooth input into per-pixel white noise.** The
  capture-side raw stats are healthy (`raw 970x1296 min 53 max 1023 mean 173`), so the
  noise is not in the sensor buffer either.
- Therefore the G/B display input planes of the plan carry stale/arbitrary device-memory
  content: a tract-wgpu kernel reading a mis-strided or never-written device tensor at
  device scale (970x1296). The channel-selective signature (plane R smooth, planes G/B
  noise) matches a conv-style kernel that writes/reads only the first output plane
  correctly (the demosaic `[3,4,1,1]` stride-2 and the CCM `[3,3,1,1]` convs are the only
  multi-channel ops before the pack).
- Every host gate runs the CPU plan: the checksum golden forces `SOFTISP_TRACT_CPU=1`
  (`CpuPlanGuard`), and `processes_a_frame` only asserts non-black + more-than-one distinct
  word — a spatially scrambled but non-black frame passes. The wgpu plan has never been
  output-verified at any size, on this host or on device. (The device capture machinery
  `debug_capture` dumps are Burn-only: `worker.rs:919-921` gates the surface path, the only
  dump writer, on `burn_wgpu_engine.is_some()`; arming `softisp_cmd=capture` with tract
  running arms but never dumps — verified live on 2026-12-18 22:28 HKT.)

## Root cause (assessment)

> **Superseded (2026-12-19):** the on-device CPU-plan A/B refuted this. The corruption is
> identical on the pure CPU plan (`plan ready on Cpu`), so it is a graph-level
> fractional-bleed bug in the primitive PackedRgb pack, not a tract-wgpu kernel bug and not
> unwritten device memory. See "Confirmed root cause and fix" at the end of this document.

Not the Resize, not the pin (hypotheses a, b, c disproved by construction above). The
corruption is in the **tract-wgpu backend execution** at device scale: a GPU kernel leaves
display planes G/B as unwritten/stale device memory while plane R is computed. The exact
kernel could not be pinned from reading alone (tract-wgpu 0.23.11 conv/elementwise kernels
are ~5k lines with several tiling variants; the discriminating experiment needs a
device-side tensor dump, which today only the Burn path can produce). Hypothesis (d) is
partially right — the Resize warning is a red herring — but the corruption is not in the
RAW input layout either (raw capture stats are clean and the head is pointwise).

## Fix applied (diagnostic, pending central verification)

`cam-rust/cam-tract/src/engine.rs`:

- `display_channel_stats` + `ChannelBytes::is_speckle`: per-channel (B,G,R,A) mean/std/
  neighbour-delta statistics of the interleaved BGRA display bytes; a channel with
  std > 32 and rough/std > 0.9 is per-pixel white noise (iid uniform bytes give ≈1.13).
- `process()` probes the first `SPECKLE_PROBE_FRAMES = 3` frames and logs one line:
  `WARN tract: display output carries per-pixel noise (ch0 …, ch1 …, ch2 …)` when the
  signature fires, otherwise an INFO smooth-summary. This converts the silent corruption
  into a loud, backend-attributable startup line in `softisp-app.log` (the plan-ready line
  already names the backend), and gives the A/B signal (`SOFTISP_TRACT_CPU=1`) without a
  rebuild.
- Unit test `speckle_guard_fires_on_noise_and_passes_ramps`: a full-range ramp must pass,
  LCG noise must fire on all three colour channels and stay silent on the constant alpha.

No backend fallback was added: falling back to CPU would hide a third-party kernel bug
behind a working picture (§1.2). The main agent should decide, after device A/B, whether a
guarded fallback or a tract-wgpu pin/upgrade is the follow-up.

## Assumptions the main agent must verify when it compiles

1. `FrameBytes` derefs to `[u8]` (verified: `cam-rust/cam-types/src/frame_bytes.rs:101`),
   so `display_channel_stats(&frame.data)` coerces; no other API use.
2. `std::sync::atomic::{AtomicU32, Ordering}` import added; no name clash in `engine.rs`
   (previously only `Arc, Mutex` from `std::sync`).
3. `ChannelBytes: Copy` + `Display` blanket-impl usage in `format!` (`{s}` on
   `&ChannelBytes`) — standard core impls, no new deps.
4. The probe runs inside `process()` behind an `AtomicU32` counter, so no lock and no
   `Sync` implication for `TractEngine`; cost is ≤3 full-frame byte scans at startup.
5. `cargo fmt -p cam-tract` was run clean in this worktree; no fmt/clippy/test run was
   performed here (per §1.10). The main agent must run the cam-tract gates
   (`cargo clippy -p cam-tract --lib --features rectifier -- -D warnings`,
   `cargo test -p cam-tract --lib`) — note `speckle_guard_fires_on_noise_and_passes_ramps`
   is the only new test.
6. The golden checksum test is untouched by this change (the probe only logs).

## Open items / next experiments (for the main agent)

1. Device A/B: run with the CPU plan forced and with wgpu, capture `softisp-app.log`:
   the new WARN/INFO line plus the screenshot decides "wgpu kernel bug" vs "graph bug"
   definitively in one session.
2. Extend `debug_capture` (DISPLAY_PATH/SURFACE_PATH dumps) beyond the Burn-only surface
   path so a tract frame's display tensor can be dumped; then decode the f32 planes and
   name the corrupting kernel. (The Dec-15 `capture_display.bin` on /sdcard predates the
   tract lib and is Burn-era; scratch copies were deleted per §6.)
3. Suspect list for the kernel hunt, in order: tract-wgpu conv paths used by
   `[3,4,1,1]` stride-2 (`kernels/conv.rs` tiled vs implicit-GEMM vs channels-last
   `thin_nhwc_pixel` gates) and `[3,3,1,1]` stride-1; check output-plane tiling when
   `C_out != C_in` and strides > 1.
4. Graduated doc: per §1.1 this brief should move from `.agent/briefs/` to `docs/`
   (e.g. `docs/architecture/`) when the task lands.

---

## Confirmed root cause and fix (2026-12-19 — supersedes the assessment above)

### The wgpu-kernel assessment is refuted

The on-device A/B (marker `/sdcard/download/softisp-tract-cpu`) forced the pure CPU plan
(`tract: plan ready on Cpu` — tract-wgpu is not involved and no WGSL runs) and produced an
**identical** corruption signature (ch0/ch1 std ≈ 74, rough ≈ 85 = iid noise; ch2 std ≈ 27,
rough ≈ 7 = structured). A tract-wgpu kernel bug cannot survive the CPU plan, so the
corruption lives in the **graph itself**, shared by both backends. "Unwritten device memory"
was also wrong: a CPU run has no device memory, and the bytes are uniform-random, not stale.

### Root cause: fractional bleed in the primitive PackedRgb pack

`DisplayBlock`'s primitive `PackedRgb` per-pixel branch
(`cam-rust/cam-isp/src/blocks/display.rs`) packed with:

```
Mul(255) → Mul(pack_w=[65536,256,1]) → ReduceSum(axes=[1]) → Cast(INT32) → Add(0xFF000000)
```

It shifts the **fractional** float channels (`255·R`, `255·G`, `255·B` ∈ [0,255]) by their
byte weights and truncates **once** at the Cast. The R term `255·R·65536` has an integer part
that is not a multiple of 256, so its low bits bleed into the G and B byte slots, and the G
term bleeds into B. The tone output varies per pixel, so the bleed varies per pixel and reads
as iid noise — while the R byte (bits 16–23), into which nothing bleeds, stays a clean ramp.
That is exactly the device signature (R smooth, G/B speckle).

Hermetic host repro (CPU plan, 320×240): a smooth horizontal gradient — which every channel
must render as an identical smooth ramp — came out R smooth (rough 2.4) but B/G rough ≈ 52.
Decoding the packed words against the tone input confirmed the mechanism byte-for-byte: the
graph computes exactly `floor(255R·65536 + 255G·256 + 255B)`, the R byte tracks the input and
G/B do not. The golden checksum had been re-filled while this bug was live, so it pinned the
corrupted bytes (mean ≈ 147) and could not catch it — a golden only pins determinism, not
correctness.

### The fix: quantize per channel before the weighted sum

`display.rs`: a `Floor` is inserted between `Mul(255)` and `Mul(pack_w)`, so each channel is
an integer byte before the shift — matching the fused `isp.display_uint32_bgra` shader and
`anw/src/wgpu_pack.rs` (`clamp(floor(v·255), 0, 255)` per channel, then shift/OR). The tone
stage clips to [0,1], so `floor(v·255)` is already within [0,255] and no clamp is needed; the
packed sum maxes at 2^24−1, exactly representable in f32, so the weighted sum and the final
Cast are exact.

Both engines consume this graph:

- **tract** runs the ONNX graph directly (CPU and tract-wgpu plans); `Floor` is a tract-wgpu
  element-wise kernel, so the Wgpu plan is unaffected.
- **burn** runs the same composed graph through the ir-ir path
  (`onnx-ir` → `onnx-ir-burn-ir` → Burn IR). `onnx-ir-burn-ir` had no `Node::Floor` arm (it
  fell through to `UnsupportedOp`), which would have broken burn's lowering. Added the
  one-arm lowering `Node::Floor → FloatOperationIr::Floor` — Burn IR has the op natively and
  burn-wgpu executes it (burn's own display packer `pack_display_words` relies on it).

### Verification

- `cam-tract`: `lite_packed_rgb_smooth_gradient_stays_smooth` (discriminator: every colour
  channel of a neutral gradient is smooth and the channels agree) and
  `lite_packed_rgb_binary_pattern_is_deterministic` (high-contrast determinism + geometry);
  the golden re-filled to the corrected bytes (mean ≈ 189.7, checksum
  `0x29d5e7f9d85ff925`); 27/27 lib tests pass, including
  `lite_profile_uses_wgpu_when_available`, which builds the LITE plan (with the Floor node)
  on the Adreno tract-wgpu backend.
- `onnx-ir-burn-ir`: `floor_lowers_to_burn_floor` (Floor lowers to Burn IR's native floor,
  not `UnsupportedOp`); 12/12 tests pass; clippy `--all-targets -D warnings` clean.
- `cam-isp`: 941/941 lib tests pass (the added node breaks no graph-composition test);
  clippy `--lib --features rectifier -D warnings` clean.
- `cam-types`: cleared a pre-existing `needless_range_loop` clippy error in
  `CcmParams::lerp` (committed on master by the decoupling move, blocking the gate); 57/57
  tests pass, lerp math unchanged.
- Dependent sweep: cam-engine-common 46, cam-core, cam-onnx 2, cam-motion 6 — all pass;
  `cargo fmt --all -- --check` clean.

### Notes / follow-ups

- The two-pixel pack branch (`can_pack_two_pixels`, opt-in via `.with_pack_rgba(true)`) has
  the same fractional-bleed class (its Conv shifts fractional taps and Casts once). It is not
  on the device path (LITE uses the per-pixel branch; every example disables it) and was left
  as-is; a future fix should floor before that Conv too.
- `cam-tract` is not in the CI clippy loop (the documented coverage gap), so five
  pre-existing `--all-targets` warnings remain there (all outside this change); they are not
  introduced here and not gating.
- On-device confirmation: rebuild the libs and relaunch; the speckle guard should now log
  `display output is smooth` and the picture should be clean on both the Wgpu and CPU plans.