# GPU-split primitive variant for `NormalizeBlcUnpack32Cfa` (2026-12-19)

Worktree: `agent-isp-gpu-split`, base `origin/master` 06a8ff0d.
File changed: `cam-rust/cam-isp/src/blocks/normalize_blc_unpack32_cfa.rs`
(+ its `mod tests`).

Status: implemented and VERIFIED via central verification — cam-isp
`--features rectifier` 971/0/6 (966 existing + 5 new gpu_split tests),
clippy `-D warnings` clean, fmt clean. The subagent's test draft carried two
byte-window type errors (a mixed-size byte-string array literal and a
`windows(10)` compared against the 9-byte `b"BitwiseAnd"`); both fixed during
central verification (`&[&[u8]]` array + length-matched windows).

## Purpose

The zero-copy mandate (user, 2026-12-19): the tract engine's graph input must
be the RAW16 capture buffer handed over VERBATIM as packed INT32 words
`[1,1,H,W/2]` (each int32 = two adjacent pixels, LE: low 16 bits = even
pixel, high 16 bits = odd pixel; 10/12 bits valid per pixel), with the
word→two-pixels split done ON THE GPU, then Cast INT32→FP32. The vendored
tract-wgpu (`vendor/tract-wgpu`, landed 067a170c) provides the integer
kernels (`bitand`/`shiftright` + I32→F32 cast) that execute these nodes on
GPU. This variant is the cam-isp graph side: the block emits the split as
standard ONNX nodes.

## Design

- **Gating**: constructor flag `.with_gpu_split()` (`pub gpu_split: bool`,
  default `false`) — no `BlockOpsetMode` enum ripple. Existing Primitive
  (host pre-split `[1,2,H,W/2]`) and FUSED/Custom/MnnIspMin modes are
  byte-identical.
- **Node sequence** (`emit_gpu_split_nodes`), extra graph inputs `/mask`
  (INT32 scalar 0xFFFF) and `/shifts` (INT32 scalar 16):
  1. `BitwiseAnd(input, /mask)` → even lane
  2. `BitShift(input, /shifts, direction="RIGHT")` → shifted
  3. `BitwiseAnd(/shifted, /mask)` → odd lane
  4. `Cast(even, to=FLOAT)`, `Cast(odd, to=FLOAT)`
  5. `Div(even_f, /max_val)`, `Div(odd_f, /max_val)` (sensor_max as today)
  6. `Concat([even_n, odd_n], axis=1)` → `[1,2,H,W/2]` F32
  7. `Conv(2x1 CFA, stride 2x1)` → `[1,4,H/2,W/2]` (shared with primitive)
  8. `Sub(/blc_vals)` → frame tensor `[1,4,H/2,W/2]` F32 (unchanged output —
     the downstream LITE chain sees an identical tensor)
- `input_value_info()` declares channels=1 (`[1,1,H,W/2]` INT32) in the new
  mode (primitive mode keeps channels=2).

## Sign correctness (critical)

ONNX `BitShift(direction="RIGHT")` on INT32 is an ARITHMETIC shift — for a
packed word with bit 31 set (odd pixel ≥ 32768), `input >> 16` sign-extends.
The trailing `BitwiseAnd(..., 0xFFFF)` on the odd lane removes the sign
extension — that is why the mask follows the shift and must not be "optimized"
away. The even-lane mask is harmless and keeps both lanes uniform. BitwiseAnd
/ BitShift exist since ONNX opset 18; the device graph is opset 21+.

## Tests (hermetic, `cargo test -p cam-isp --lib --features rectifier`)

`test_gpu_split_flag_defaults_false`,
`test_gpu_split_input_value_info_channels_one`,
`test_gpu_split_emits_split_nodes` (op sequence + ≥2 BitwiseAnd + RIGHT attr),
`test_gpu_split_emits_mask_and_shifts` (extra inputs elem 6, dims [1],
defaults 0xFFFF/16), `test_gpu_split_output_dims_unchanged`
(`[1,4,H/2,W/2]`). Existing tests untouched.

## Follow-up (WS-B2, not this change)

Switching the tract head to this block (head.rs/preview.rs) + cam-tract
packed `[1,1,H,W/2]` boundary (`frame_datum` I32, `frame_tensor` verbatim
words) + `input_ahb` consumption via the vendored tract-wgpu
`wrap_external_tensor` — the engine-side zero-copy path. Also: on-device
validation that tract-wgpu's integer kernels compile/run on Adreno (WGSL i32
paths were verified by reading, not execution), and the cam-tract golden
checksum expectation when the tract graph switches to the packed boundary
(split is value-identical — `(w & 0xFFFF) as f32` == `(u16 as f32)` — so the
golden SHOULD hold; if it moves, the split semantics differ somewhere).