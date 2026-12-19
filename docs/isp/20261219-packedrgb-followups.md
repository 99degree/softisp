# PackedRgb display pack: defensive clamp + two-pixel follow-up (2026-12-19)

Worktree: `agent-packedrgb-followups`, base `origin/master` 9fc81799.
Branch: `agent-packedrgb-followups`.
File changed: `cam-rust/cam-isp/src/blocks/display.rs` (+ its `mod tests`).
Status: Follow-up 1 implemented and VERIFIED via central verification — the subagent's UNVERIFIED test draft carried two type errors (an `Option<usize>` vs `usize` compare in the Clip-before-ReduceSum assert, and a `Vec<Vec<u8>>` destructured as a `(name, _)` tuple in the initializer-name check); both fixed and the tests renamed to drop the `unverified_` prefix. Verified: cam-isp `--features rectifier` 966/0/6, cam-tract 27/27 (golden checksum unchanged — the clamp is a no-op on well-formed graphs), clippy + fmt clean. Follow-up 2 proposed, NOT implemented — confirmed dead code: its Conv weight `[1,4,1,2]` (ci=4) is shape-incompatible with the 3-channel RGB display input, so the opt-in two-pixel path never worked; a proper fix needs a rework (disproportionate for an unused path). The sections below are the subagent's original analysis record.

## Background

The primitive `PackedRgb` per-pixel pack was fixed in `a5d59c14` ("quantize each channel before the PackedRgb weighted sum"): a `Floor` was inserted between `Mul(255)` and `Mul(pack_w)` so each channel is an integer byte before the shift, matching `anw/src/wgpu_pack.rs` and burn's `pack_display_words`. The landed fix relies SOLELY on the tone stage's `Clip(0,1)` (`tone.rs`: `Mul(exposure)→Mul(contrast)→Add(brightness)→Clip(zero,one)→Pow(inv_gamma)`) to keep `floor(v*255)` within [0,255].

A read-only logic review of the landed fix flagged two low-severity follow-ups, both in `display.rs`.

## Follow-up 1 — defensive clamp on the per-pixel PackedRgb pack (IMPLEMENTED)

### Problem
If tone ever emitted slightly outside [0,1] (misconfigured `inv_gamma <= 0`, or a future block skipping its Clip), `floor(v*255)` could reach 256+ and bleed into the next byte — the same fractional-bleed class fixed by `Floor`, now on R. The references (`wgpu_pack.rs`, `decode.rs`) all clamp defensively; the landed per-pixel path did not.

### Change
In `DisplayBlock::nodes()`, PackedRgb per-pixel `else` branch, the graph is now:

```
Mul(prev, scale_255) -> scaled
Floor(scaled) -> floored
Clip(floored, clip_min, clip_max) -> clipped        <-- NEW
Mul(clipped, pack_w) -> wweighted
ReduceSum(wweighted, rsum_axes) -> rsum
Cast(rsum, to=INT32) -> cast_out
Add(cast_out, alpha) -> packed
```

The `Clip` node reads two new graph initializers:
- `DisplayBlock/clip_min` = `0.0f32` scalar (FLOAT)
- `DisplayBlock/clip_max` = `255.0f32` scalar (FLOAT)

These are emitted in `initializers()` inside the existing
`if self.output_format == OutputFormat::PackedRgb && !self.can_pack_two_pixels()`
branch, alongside `alpha` (i32 scalar) and `rsum_axes` (int64 `[1]`). So they are
baked-in constants — no per-frame upload — exactly like `alpha`/`rsum_axes`, and
unlike `scale_255`/`pack_w` which are graph inputs with per-frame defaults
(`extra_inputs()` / `extra_input_defaults()`).

Op choice: ONNX `Clip` with min/max as tensor inputs — the same `Clip(min,max)` form already used by the identity path (`Clip(gamma, zero, one)`), so MNN/burn lowering is proven. `clip(floor(v*255), 0, 255)` matches `wgpu_pack.rs` exactly.

### Scope
Minimal and scoped to the PackedRgb per-pixel branch. No other output format is touched. The two-pixel branch is NOT changed here (see Follow-up 2).

### Line numbers (after edit, display.rs)
- Per-pixel branch comment: ~583-586
- `Clip` node + `Mul(clipped, pack_w)`: ~611-628
- `initializers()` clip_min/clip_max: ~688-695

## Follow-up 2 — two-pixel pack branch (PROPOSED, NOT IMPLEMENTED)

### Problem
`can_pack_two_pixels()` branch does `Conv(prev, pack_pair_w, pack_b)` with kernel `[1,2]`, stride `[1,2]`, where `pack_pair_w` bakes in `*255` AND the byte shifts (`255*65536`, `255*256`, `255`), then a single `Cast(to=6)`. Same fractional-bleed class: it shifts fractional taps and truncates once. Opt-in (`.with_pack_rgba(true)`), currently unused (every example passes `false`; LITE uses the per-pixel branch) — latent, but the review asked to complete the fix.

### Why not implemented
I cannot build or run cargo (`cargo build/check/test/clippy` are off-limits in this worktree), so I cannot verify:
1. The weight layout/shape. `pack_pair_w` is declared shape `[1,4,1,2]` (8 floats) and
   consumed by `Conv(..., kernel [1,2], stride [1,2])`. ONNX Conv requires the
   weight's channel dim to equal the input channel count; the Conv input here is
   RGB with 3 channels, but the weight declares 4 input channels. Whether MNN is
   strict about this or lenient cannot be determined from reading alone, and I
   cannot test it. Restructuring a Conv whose channel count I cannot confirm is
   exactly the "risky half-change" the task says not to ship.
2. The two-pixels-per-word output geometry (W/2 words) makes any value assertion
   intricate to get right without building.

Per the task's explicit fallback: a documented proposal is acceptable; a broken unused path is not. The branch is left unchanged.

### Proposed fix (exact, for the main agent to implement + verify)

In `nodes()`, PackedRgb `can_pack_two_pixels()` arm, insert quantize + clamp before the Conv:

```
Mul(prev, scale_255) -> scaled
Floor(scaled) -> floored
Clip(floored, clip_min=0, clip_max=255) -> clamped        <-- NEW (same constants as Follow-up 1)
Conv(clamped, pack_pair_w, pack_b) -> conv_out            <-- pack_pair_w drops *255
Cast(conv_out, to=INT32) -> cast_out
```

In `extra_input_defaults()`, change `pack_pair_w` default to drop the `*255` factor
(keep shape `[1,4,1,2]`):

```
before: [255*65536, 0, 255*256, 0, 0, 255, 0, 0]
 after: [65536.0, 0, 256.0, 0, 0, 1.0, 0, 0]
```

`pack_pair_b` stays `[0.0]`. With integer-byte inputs [0,255], the weighted sum
maxes at 255*65536+255*256+255 = 2^24-1, exactly representable in f32, so the
Conv sum and final Cast are exact. Apply the same defensive `Clip` (0,255) from
Follow-up 1 to this branch.

### Assumptions the main agent must verify before shipping Follow-up 2
- ONNX Conv weight shape `[1,4,1,2]` vs 3-channel RGB input: confirm MNN accepts
  it (or that the weight should be `[1,3,1,2]` with 6 floats `[65536,0,256,0,0,1]`).
- tap mapping after the change: `word = R0<<16 | G0<<8 | B1` with byte 3 = 0,
  matching the comment in `extra_input_defaults()`.
- `packed_output_width(w)` = `w/2` geometry and `output_value_info` stay consistent.
- Add `Clip` constants to `initializers()` (or declare as extra_inputs) for the
  two-pixel path too.
- Test: enable `with_pack_rgba(true)` + concrete `in_h`/`in_w`, assert two-pixels-per-word
  output yields channel-consistent bytes on a neutral gradient.

## Tests (UNVERIFIED)

Added to `cam-rust/cam-isp/src/blocks/display.rs` `mod tests`:

1. `unverified_packed_rgb_per_pixel_pack_clamps_before_weighted_sum` — asserts the
   per-pixel PackedRgb node op sequence contains `Mul -> Floor -> Clip` and
   `Clip -> Mul` (Clip between Floor and the weighted-sum Mul), and that Clip
   precedes ReduceSum. Fails before the clamp fix, passes after. Pure ONNX-node
   inspection — no MNN/GPU/device.

2. `unverified_packed_rgb_per_pixel_pack_emits_clamp_constants` — asserts
   `initializers()` contains tensors named `.../clip_min` and `.../clip_max`.

Consequential update to the existing test `primitive_packed_rgb_adds_alpha_after_cast`:
`initializers().len()` is now 4 (alpha, clip_min, clip_max, rsum_axes) instead of 2.

### How to verify (main agent)
From the repo root (worktree), with `CARGO_TARGET_DIR` pointing at the main
checkout's shared `target/` (§1.10 shared target dir — refresh mtimes + clean
first):

```
export CARGO_TARGET_DIR=/data/data/com.termux/files/home/softisp/target
find cam-rust -name '*.rs' -exec touch {} +
cargo clean -p cam-isp
cargo fmt -p cam-isp -- --check
cargo clippy -p cam-isp --lib --features rectifier -- -D warnings
cargo test -p cam-isp --lib --features rectifier -- display::tests
```

Both new tests are marked UNVERIFIED in their doc comments; the commit message
marks them UNVERIFIED too.

## Assumptions list (explicit — cannot be confirmed without compiling)

1. `Proto::tensor_proto_float_scalar(name, f32)` emits a scalar FLOAT TensorProto
   (no dims field) resolvable as a node input by MNN — same mechanism as the
   existing `tensor_proto_int32_scalar` for `alpha`, which already works.
2. `Clip` with min/max tensor inputs is supported by the ONNX opset the model
   declares and lowered by MNN — the identity path already emits
   `Clip(gamma, zero, one)` with min/max inputs, so this form is proven.
3. `initializers()` output is merged into the graph's initializer list and its
   tensors are resolvable by node-input name — proven by `alpha` (used by
   `Add(cast_out, alpha)`) and `rsum_axes` (used by `ReduceSum(wweighted, axes)`).
4. The per-pixel `Clip` placement (after `Floor`, before `Mul(pack_w)`) matches
   `wgpu_pack.rs` `clamp(floor(v*255), 0, 255)`.
5. Adding 2 initializers changes `initializers().len()` from 2 to 4 for the
   PackedRgb per-pixel block — reflected in the updated existing test.
6. No other caller asserts on `DisplayBlock` PackedRgb initializer count or node
   op sequence (grep found only the test above).
7. For Follow-up 2 (proposed): the `[1,4,1,2]` weight shape vs 3-channel input
   question is UNRESOLVED — see "Why not implemented".
8. `cargo fmt -p cam-isp -- --check` passes (verified locally); clippy/tests
   NOT run (off-limits in this worktree).
