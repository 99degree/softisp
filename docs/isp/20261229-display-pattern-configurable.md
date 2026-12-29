# Configurable display output pattern (`DisplayPattern`)

**Date:** 2026-12-29
**Landed:** `79c62b37` (feature) + `53920ec9` (cabi `stats_only` restoration)
**Crates:** cam-isp, cam-core, cam-burn, app-support, anw

## Objective

Make the display block's output **channel pattern configurable at runtime**, so the
byte order of the packed display word can be calibrated to a given display /
presentation path instead of being hardcoded BGRA. The pattern is treated as
"one kind of pattern" — a small numbered enum mirroring `BayerPattern`, selected
at the **graph-build stage** via an if/switch and carried as an `i32` exactly the
way `bayer_pattern` is. Everything downstream (host decode, zero-copy) stays dumb
byte transport: the display block is the single producer of display-ready words.

## Design

### 1. `DisplayPattern` — a numbered enum (mirrors `BayerPattern`)

`cam-rust/cam-isp/src/blocks/display.rs`, re-exported as `cam_isp::blocks::DisplayPattern`:

```
Rgba = 0   bytes [R, G, B, A=255]
Bgra = 1   bytes [B, G, R, A=255]   <- #[default], today's isp.display_uint32_bgra
Argb = 2   bytes [A=255, R, G, B]
Abgr = 3   bytes [A=255, B, G, R]
Rgbx = 4   bytes [R, G, B, unused=0]
Xrgb = 5   bytes [unused=0, R, G, B]
```

`BayerPattern` (`blocks/bayer_proc.rs:27`) is the idiom this mirrors: a numbered
enum whose discriminant flows as a plain `i32` through config. `DisplayPattern`
adds `as_i32` / `from_i32` / `try_from_i32` / `parse` / `name` / `COUNT` plus the
pack-description helpers (`pack_weights`, `byte0_const`, `alpha_word`,
`high_channel`). Default is `Bgra` → **zero behaviour change until calibrated.**

### 2. Flow (build-time, not per-frame)

The pattern is consumed **only at graph-build time**, so its home is
`PipelineProfile` — exactly like `output_format` / `rotate_mode` — **not**
`ProcessParams` (which is an exhaustive struct-literal contract with 61 sites,
`cam-mnn/src/engine/mod.rs:1034`; an unread `i32` there would be a second source
of truth that can silently disagree with the baked graph).

- `PipelineProfile.display_pattern: DisplayPattern` (next to `output_format`; all
  profile consts + `custom()` set `Bgra`) → `push_display` →
  `DisplayBlock::with_display_pattern()`.
- `cam-core::pipeline::PipelineConfig.display_pattern: i32` (default `1`) →
  `build_default_chain` → `DisplayPattern::from_i32` → `DisplayBlock` — the exact
  mirror of `PipelineConfig.bayer_pattern: i32 → DemosaicBlock::new`.
- New `IspBlock::display_pattern() -> Option<DisplayPattern>` trait accessor
  (default `None`) so Burn's runtime-graph display replacement
  (`packed_display_block`, `runtime_graph.rs:~566`) carries the pattern over via
  `.with_display_pattern(block.display_pattern().unwrap_or_default())` instead of
  silently reverting to `Bgra`. **`DisplayBlock` overrides the accessor**
  (`display.rs:607`, returns `Some(self.display_pattern)`) — verified, so the
  calibrated pattern is not dropped on the default Burn path.

### 3. Graph-build-stage pack switch

`DisplayBlock` bakes the pattern into the per-pixel `PackedRgb` pack (the chain
Burn's runtime graph, tract, and the MNN primitive path execute):

```
Mul(255) → Floor → Clip(0,255)                 [quantize, unchanged]
Mul(pack_w) → ReduceSum(axes=[1]) → Cast(INT32)  [low 24 bits]
[Add(byte0)]                                    [fixed byte 0: Argb/Abgr = 255]
[Conv(one-hot) → Cast(INT32) → BitShift(<<24)]  [byte-3 channel: Argb/Abgr/Xrgb]
[Add(0xFF000000)]                               [fixed alpha: Bgra/Rgba — existing path]
```

- `pack_w` (an extra input with a build-time default) becomes
  `pattern.pack_weights()`; the byte-3 channel weighs **0** so the float sum stays
  `< 2^24` — exact in f32 for every pattern.
- The byte-3 slot is completed **after** the INT32 cast (the only formulation that
  is both exact and overflow-safe): a fixed word (`Bgra`/`Rgba`) or a per-pixel
  channel via one-hot Conv(1×1) extract → Cast → `BitShift` LEFT 24
  (`Argb`/`Abgr`/`Xrgb`). Rejected alternatives: int-domain ReduceSum/BitwiseOr
  (BitwiseOr is not lowered — `UnsupportedOp`) and a wrapping f32→i32 cast (AArch64
  `fcvtzs` **saturates**, not wraps — silent corruption on the CPU backend).
- **Fused path:** `isp.display_uint32_bgra` is a fixed-BGRA shader (MNN selects
  shaders by exact op-type name), so `uses_fused_display()` keeps it only for
  `PackedRgb + Bgra`; a calibrated pattern falls back to the primitive pack and
  drops the fused gamma extra-input. The legacy two-pixel pack stays BGRA-only.
- **Default guarantee:** `Bgra` produces the identical node sequence, identical
  `pack_w` default bytes `[1<<16, 1<<8, 1]`, and identical initializers — asserted
  byte-for-byte by `bgra_pattern_is_the_byte_identical_default`.

### 4. Runtime knob

`/sdcard/download/softisp-display-format` marker file (then `SOFTISP_DISPLAY_FORMAT`
env / `debug.softisp.display_format` prop), resolved in
`anw/src/app/display_format_select.rs` on the `profile_select` idiom. Accepts a
number `0`-`5` **or** a name (`rgba/bgra/argb/abgr/rgbx/xrgb`,
case/whitespace-insensitive) via `DisplayPattern::parse`. Unknown → `log::warn` +
keep `Bgra` (a typo never breaks the preview). Wired in `anw/src/app/preview.rs`
(`build_engines`): `profile.display_pattern = configured_pattern();`.

## The AHB / SurfaceFlinger crux (key finding)

The output AHB is a **fixed `AHARDWAREBUFFER_FORMAT_R8G8B8A8_UNORM`** image
(`anw/src/ahb_output.rs:10`), imported as `wgpu::TextureFormat::Rgba8Unorm` /
`vk::Format::R8G8B8A8_UNORM` (`cam-burn/src/ahb_image.rs:39`). The zero-copy
`write_display_int` (`ahb_image.rs:699`) does a raw `copy_buffer_to_texture` —
**buffer byte0 samples the texture's R channel.** So for correct colour the memory
bytes must be `[R, G, B, A]`:

| Pattern | memory bytes | into the fixed R8G8B8A8 AHB |
|---|---|---|
| `Rgba` (0) | R,G,B,A | **correct** |
| `Bgra` (1, default) | B,G,R,A | **R/B swapped** (today's raw-copy zero-copy path) |
| `Argb` (2) | A,R,G,B | wrong (R←255, channels shifted) |
| `Abgr` (3) | A,B,G,R | wrong |
| `Rgbx` (4) | R,G,B,0 | colour-correct; alpha byte 0 (risky only if the compositor honours alpha) |
| `Xrgb` (5) | 0,R,G,B | wrong (R←0) |

**Conclusion: "flexible pattern" does not make every pattern correct — the AHB
format is fixed, and exactly one byte order matches it (`Rgba`, plus `Rgbx` with
the alpha caveat).** The knob is still meaningful because the two presentation
paths want *different* layouts:

- the **zero-copy AHB path** (`write_display_int`) wants `Rgba`;
- the **legacy host-blit path** into an `ANativeWindow` `RGBA_8888` buffer (which
  is BGRA in memory) wants today's `Bgra`.

The default stays `Bgra` (no behaviour change). On the device today the runtime
graph emits packed `Words` and the zero-copy AHB path does **not** engage (ROADMAP
"zero-copy never engages for the runtime graph" PENDING) — the frame goes through
host decode + presenter blit, where `Bgra` is correct. When/ if the zero-copy
`Words`→AHB write engages, the user calibrates with
`echo rgba > /sdcard/download/softisp-display-format` (or `echo 0`).

## Verification (worktree, shared target, serialized)

- `cargo fmt --all -- --check` ✓
- cam-isp: **1060 passed / 0 failed / 5 ignored** (`--features rectifier`, CI-exact)
  and **1037 / 0 / 5** (default); clippy `--features rectifier -D warnings` ✓;
  `cargo check --features cabi` ✓ (after the `stats_only` fix).
- cam-core: compiles ✓.
- cam-burn: **126 / 2 / 1** (default features) — the 2 failures are the
  pre-existing `runtime_graph_matches_the_generated_models{,_at_frame_size}`
  parity reds, confirmed **byte-identical on master `7a9824e8`** (same element 95,
  mean diff 0.024723, runtime mean 0.9982 / generated 1.0230) → **no regression**.
  (The count gap vs the older "160/3" note is feature gating: default features
  exclude ~37 `wgpu`/`vulkan`-gated tests; the `_on_wgpu` parity test is
  `#[cfg(feature = "wgpu")]`, and `heavy_and_fused...` is `#[ignore]`.)
- app-support clippy ✓; anw clippy (`--lib --no-deps`, default `burn-dynamic`) ✓.
- Cross-crate ripple: `fuse_stages:`/`PipelineProfile {` literals exist only in
  `profile/mod.rs` + `cabi.rs`; all carry `display_pattern`. No other crate
  constructs a `PipelineProfile`.

## The cabi `stats_only` restoration (`53920ec9`)

`cargo check -p cam-isp --features cabi` failed with `E0063: missing field
stats_only` in the `From<CustomProfile> for PipelineProfile` literal (`cabi.rs`).
This is **pre-existing on master** — `stats_only` was added to `PipelineProfile`
by the stats-only-profile work (`4d5fda84`/`7efa4853`) without updating the cabi
literal, and CI never caught it because the cam-isp clippy/test gates run
`--features rectifier`, not `cabi`. `CustomProfile` has no stats-only knob (like
`display_pattern`), so the literal now hardcodes the general-profile default
`stats_only: false`, matching all ten non-stats `PipelineProfile` constructors.

## Follow-ups (recorded in ROADMAP)

1. **Zero-copy default-pattern decision** — whether the zero-copy AHB path should
   default to `Rgba` (a behaviour change) or stay `Bgra` + user calibration.
2. **Zero-copy engagement** — the runtime graph still emits `Words`, so the AHB
   zero-copy path does not engage (existing ROADMAP PENDING); the pattern feature
   is the colour-correctness piece that makes engaging it safe.
3. Burn plane-output fallback (`pack_display_words`, `pack_u8_into`) + the
   generated-model path still hardcode BGRA (maintenance paths only).
4. cpu engine (`simd.display_output`) and cam-vulkan (RAW16→BGRA module) ignore
   the pattern — add support or document them as BGRA-only test engines.
5. `write_display_int`'s doc comment ("the words are already in `Rgba8Unorm` byte
   order") is true only for `Rgba` — correct it alongside the default decision.
6. MNN + non-`Bgra` pattern: on-device check of the primitive pack (BitShift /
   ReduceSum / Cast / Add on MNN Vulkan) — the LITE TODO's UNKNOWN applies.
7. §5 secondary cleanup (decode→dumb transport, `wgpu_pack.rs` retirement survey)
   remains open — `wgpu_pack.rs`'s `DisplayPack` still backs `write_display`'s
   Planes→AHB render pass, so retiring it is a behaviour change beyond this
   feature.
8. `CustomProfile` (cabi C ABI) has no pattern knob — `From<CustomProfile>`
   hardcodes `Bgra`; add an FFI setter if C consumers need calibration.