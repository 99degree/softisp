# Tract packed32 gpu_split head + cam-tract verbatim boundary (B2a)

Date: 2026-12-19
Worktree: `agent-tract-packed-boundary`, base `origin/master` de5507f7
Status: IMPLEMENTED and VERIFIED (2026-12-19 central verification — see the
Verification record below). The subagent's original UNVERIFIED status is
superseded.

## Scope

B2a ONLY. The AHB fd / `input_ahb` consumption (B2b) is a separate later task
and is explicitly OUT OF SCOPE — `input_ahb` handling is not touched.

## Gating decision: shared-machinery opt-in (NOT a LITE hack)

Per the user constraint ("softisp pipeline is shared with all engines") and
architecture principle ("one shared block head — packed32 preferred"), the
gpu_split head is opted into through a `PipelineProfile` field:

```
pub use_gpu_split_head: bool   // default false
```

- **Default: false** — every existing profile const (LITE, MED, HEAVY, FUSED,
  PRO, TEST, UNIFIED, HDR, YUV, WHOLE) keeps `use_gpu_split_head: false`, so
  every profile's composition is byte-identical to before. Burn (uses LITE),
  MNN (uses FUSED), CPU — all unaffected.
- **Opt-in: true** — set on the tract path in `anw/src/app/preview.rs`,
  alongside the old `force_input16` (which it replaces). The tract branch in
  `preview.rs:81-85` now sets `profile.use_gpu_split_head = true` instead of
  `profile.force_input16 = true`.
- **Generalizes**: the mechanism lives in shared profile machinery
  (`head.rs`, `core.rs`), not a LITE-only special case. Another profile could
  adopt the packed head the same way without a second special case.

## Chain double-application mechanism (mirrored from FUSED)

The head becomes `NormalizeBlcUnpack32Cfa::new().with_gpu_split()`
with `BlockOpsetMode::Primitive`:

- Graph input: packed INT32 `[1,1,H,W/2]` (verbatim RAW16 view, channels=1)
- Nodes: `BitwiseAnd(input, /mask)` → even lane; `BitShift(input, /shifts,
  RIGHT)` → shifted; `BitwiseAnd(shifted, /mask)` → odd lane; `Cast×2`;
  `Div×2`; `Concat(axis=1)` → `[1,2,H,W/2]` F32; `Conv(2x1 CFA)`;
  `Sub(BLC)` → `[1,4,H/2,W/2]` F32
- Output identical to the host-split primitive form — downstream chain sees
  the same `[1,4,H/2,W/2]` F32 tensor

**Double-application guard** (mirroring how FUSED's
`isp.unpack32_blc_normal_cfa` head coexists with the FUSED chain):

- `PipelineProfile::head_applies_blc()` returns `true` when `use_gpu_split_head
  && input_type == "raw"`.
- `cam-isp/src/profile/chain/core.rs:push_core_stages()` uses it to skip the
  second `BlcBlock` (the head applies BLC via its trailing `Sub`), while
  `DemosaicBlock`+`CcmBlock` still run for the 4→3 channel mix.
- When the flag is false (default), `head_applies_blc()` returns false and the
  chain is byte-identical (BlcBlock present as before).

**`max_val` per-frame wiring**: added
`isp_unpack32_blc/max_val` (`ISP_WHITE_LEVEL_LEGACY_UNPACK32_BLC`) to
`ISP_WHITE_LEVEL_ALIASES` in `cam-types/src/tensor_names.rs` so the engine's
per-frame `sensor_max` override reaches the head's `max_val` input. `blc_vals`
was already covered by `BLC_VALS_LEGACY_INT32`. No behavior change for
non-gpu_split paths (the extra alias is just dropped when no graph input has
that name).

## cam-tract verbatim packed boundary

- `frame_datum`: set from `head.input_elem_type()` — the gpu_split head
  returns `6` (INT32), so `frame_datum = DatumType::I32` automatically. No
  datum plumbing change needed.
- `FrameLayout::of(head)`: new `Verbatim` variant (`[1,1,H,W/2] INT32 words
  as-is`), distinct from the existing `Packed` (`[1,2,H,W/2]` even/odd lanes
  from `split_lanes`). Detection via a new `IspBlock::input_is_verbatim_packed()`
  trait hook (default `false`), overridden by `NormalizeBlcUnpack32Cfa` to
  return `self.gpu_split`. `id()` alone can't distinguish the gpu_split head
  from the host-split `isp_unpack32_blc` head (both use id `isp_unpack32_blc`).
- `frame_tensor()` verbatim arm `(FrameLayout::Verbatim, DatumType::I32)`:
  - `half_w = width / 2`, `word_count = half_w * height`,
    `byte_count = word_count * 4`
  - Validate `p.buf.len() >= byte_count`, else `IspError::InvalidInput`
  - `copy_from_slice` of IDENTICAL bytes from `p.buf` into an owned
    `[1, 1, height, half_w]` I32 tensor — one memcpy, no per-sample loop, no
    lane split, no widening (this identical-bytes memcpy is the B2a interim;
    the fd/mmap zero-copy path is B2b).
- **Name/label alignment**: the `/mask`+`/shifts` extra inputs are
  build-time initializers with INT32 scalar defaults (0xFFFF / 16), declared
  via `extra_inputs()`/`extra_input_defaults()`. They do NOT appear as runtime
  plan inputs — `prepare_inputs` binds only names the plan declares, and the
  block's defaults feed them. Engine input-name/sink-detection
  (`labelled_output` for `ChannelMeansBlock/frame`, `ZoneStatsBlock/frame`,
  `ToneStatsBlock/frame`, `CoarseHistogramBlock/frame`, and the display
  output) is unchanged — the gpu_split head's `graph_input_name()` returns
  `raw_frame` (its `input_source`), matched by the existing plan-input loop.

## Golden canary

`cam-tract::lite_profile_fixed_input_matches_the_golden_checksum`
(golden `0x29d5_e7f9_d85f_f925`):

- `profile_blocks` now sets `use_gpu_split_head = true` (replacing
  `force_input16 = true`) so all LITE tract tests exercise the packed
  boundary.
- `golden_raw_frame` packs pairs of u16 samples per int32 word (low 16 bits
  = even pixel, high 16 bits = odd pixel), matching the gpu_split head's
  `[1,1,H,W/2]` verbatim input.
- The split is value-identical: `(w & 0xFFFF) as f32 == (u16 as f32)` for
  10/12-bit data (values 0..1023, always positive, < 2^15). So the golden
  SHOULD hold.
- **Stop rule**: if the golden MOVES, do NOT update the constant — report the
  delta + diagnosis (a moved golden = semantic divergence; that is what the
  canary is for). UNVERIFIED until the main agent runs the suite.

## Tests

cam-tract (`engine.rs`, `#[cfg(test)]`):
- `verbatim_frame_tensor_copies_packed_i32_words` — word construction,
  datum I32, shape `[1,1,H,W/2]`
- `verbatim_frame_tensor_rejects_short_buffer` — H*W/2*4 length validation
- `frame_tensor_rejects_unknown_layout_datum_combos` — adds
  `(Verbatim, F32)` and `(Verbatim, I16)` to the reject list
- `lite_profile_fixed_input_matches_the_golden_checksum` — input rebuilt as
  packed words; golden constant unchanged (expect HELD)

cam-isp (`profile/mod.rs`, `#[cfg(test)]`):
- `test_gpu_split_head_defaults_false` — every profile const byte-identical
- `test_gpu_split_head_selects_gpu_split_head_block` — flag on → head is
  `isp_unpack32_blc` (INT32)
- `test_gpu_split_head_skips_blc_block` — flag on → no BlcBlock (head
  applies BLC)
- `test_gpu_split_head_off_is_byte_identical` — flag off → `raw_input_packed`
  head + BlcBlock present

## Assumptions (UNVERIFIED — cannot compile in this worktree)

1. `head.input_elem_type()` returns `6` (INT32) for the gpu_split head, so
   `frame_datum = I32` automatically — confirmed by reading
   `normalize_blc_unpack32_cfa.rs:301-303`.
2. `NormalizeBlcUnpack32Cfa::id()` is `"isp_unpack32_blc"` (line 266), same
   as the fused head — `FrameLayout::of` disambiguates via
   `input_is_verbatim_packed()`, not `id()`.
3. `ISP_WHITE_LEVEL_ALIASES` write in `overrides()` reaches
   `isp_unpack32_blc/max_val` via the new alias — confirmed by reading
   `engine.rs:341-347` (writes all aliases) and `prepare_inputs` (binds by
   name).
4. The gpu_split head's output `[1,4,H/2,W/2]` F32 is identical to the
   host-split primitive form's output, so DemosaicBlock+CcmBlock produce the
   same display bytes — confirmed by reading `emit_gpu_split_nodes` (lines
   198-253) vs `emit_primitive_nodes` (lines 139-177).
5. The golden holds because `(w & 0xFFFF) as f32 == (u16 as f32)` for
   10/12-bit data — UNVERIFIED until the test suite runs.
6. All existing cam-tract tests (plans, processes_a_frame, raw_counts,
   stats, smooth_gradient, binary_pattern, packed_frame_tensor, etc.) pass
   with the gpu_split head because the output tensor is identical — UNVERIFIED.

## Verification record (central verification, 2026-12-19)

Gates (all run by the main agent in this worktree):
- cam-isp `--features rectifier`: **975/0/6** (971 + the 4 new head tests).
- cam-tract `--lib`: **29/29** — **golden checksum HELD**
  (`0x29d5e7f9d85ff925`): the packed-INT32 GPU-split path is
  value-identical to the old F32-head path, confirming the split semantics
  end-to-end at the CPU-plan level. (The GPU-kernel path — vendored
  tract-wgpu WGSL i32 — remains device-validation territory, B2b/device pass.)
- cam-types: 57/57. cam-burn `--lib`: **61/0/1** — burn's LITE chains
  byte-identical (the `use_gpu_split_head=false` default claim verified by
  burn's own suite).
- anw: `check --all-features` clean; `clippy --all-features --no-deps
  -D warnings`: 0. clippy: cam-isp 0, cam-tract `--lib --tests` 0, cam-types
  0. `cargo fmt --all -- --check`: clean.
- Ladder-hook criterion (user directive): MET — the head switch is an
  `else if self.use_gpu_split_head` branch inside the existing `head.rs`
  ladder (before `force_input16`), the `input_is_verbatim_packed()` trait
  hook is additive with a `false` default, cabi.rs is an additive ABI field,
  and the golden constant was verified untouched by diff.

Findings fixed during verification:
1. **Golden canary caught a latent bug** (9 test failures): the gpu_split
   `/mask`+`/shifts` `extra_input_defaults` were encoded as serialized
   TensorProtos (31 bytes) instead of raw LE data — `ParamSpec.bytes` feeds
   `pin_one` (datum+dims+bytes → tensor), so the pin shape check failed
   ("dims [1], 31 bytes"). Latent since the gpu_split variant landed
   (`de5507f7`) — its tests asserted byte windows, never a tract parse.
   Fixed in `5506c2c6` (raw LE + test strengthened to assert exact default
   bytes).
2. Two draft defects (`3dddf221`): the new test called the 39-positional-arg
   `PipelineProfile::custom` with 48 args (E0061); `golden_raw_frame` used
   `chunks_exact(2)` (clippy `chunks_exact_to_as_chunks` — the CI gate covers
   cam-tract `--lib --tests`).

## Commit hashes (post-rebase onto f5f3d481)

- `71002b9f` feat(isp): add use_gpu_split_head profile field and packed32 head switch
- `46618185` feat(tract): verbatim packed32 frame boundary on the gpu_split head
- `5c16579c` test(tract): verbatim packed boundary tests + golden input rebuild
- `601948a7` chore: apply rustfmt to B2a changesets
- `fd23fe13` chore: fix doc comment wording in gpu_split head test
- `cf080fd0` docs(isp): B2a design record + ROADMAP block
- `5506c2c6` fix(isp): raw-LE INT32 defaults for gpu_split mask/shifts (canary catch)
- `3dddf221` fix(isp,tract): verification fixes — custom() arg count, as_chunks clippy
