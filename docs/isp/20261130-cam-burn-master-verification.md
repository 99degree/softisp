# cam-burn verification failures on latest master (2026-11-30)

## Symptom

After pulling `aa1cbbfa` (`feat(burn): run primitive ISP pipelines with
generated models`), the commit's own verification command failed before any
test ran:

```bash
RUSTFLAGS="-C target-feature=+fullfp16" cargo test -p cam-burn --lib --no-fail-fast
```

Five compile failures/warnings were observed:

1. `E0369` at `cam-rust/cam-burn/src/pipeline.rs:1328` — `assert_eq!` compares
   `Result<PipelineKind, IspError>` values, but `IspError` does not implement
   `PartialEq`.
2. `E0277` at `pipeline.rs:1348` — `expect_err()` on
   `Result<BurnPipeline, IspError>` needs `BurnPipeline: Debug`.
3. `E0277` at `pipeline.rs:1358` — same for another `BurnPipeline` result.
4. `E0277` at `pipeline.rs:1443` — `expect_err()` on
   `Result<PipelineOutput, IspError>` needs `PipelineOutput: Debug`.
5. Unused `cam_isp::blocks::RawInputBlock` import in
   `cam-rust/cam-burn/src/engine.rs` (fails `-D warnings`).

Original logs: `.tmp/cam-burn-test.log`, `.tmp/cam-burn-test-runtime.log`,
`.tmp/cam-burn-test-final5.log`.

## Reproduction

```bash
cd /data/data/com.termux/files/home/softisp
RUSTFLAGS="-C target-feature=+fullfp16" cargo test -p cam-burn --lib --no-fail-fast
```

## First fix: test-harness trait bounds

The upstream commit added hermetic negative tests but chose assertion helpers
whose trait bounds the production types do not satisfy:

- `IspError` derives `Debug, Clone` (`cam-rust/cam-isp/src/error.rs:10`), not
  `PartialEq`. Comparing two `Result`s therefore cannot compile. Adding
  `PartialEq` to the cross-crate error type would ripple through the whole
  workspace for a test-only need.
- `BurnPipeline` holds `Device`, `Inputs`, and generated `Model` values;
  `PipelineOutput` holds an `ExternalBuffer`. Neither derives `Debug`, and
  forcing `Debug` onto them just to satisfy `expect_err` would add derive
  requirements across generated code and external types.
- `engine.rs` tests import `RawInputBlock` but build their chain via
  `PipelineProfile::build_blocks`, so the import is dead.

Applied:

- `detects_all_supported_profile_chains`: resolve the `Result` with
  `unwrap_or_else(|error| panic!(...))`, then compare the `PipelineKind`
  directly.
- Three `expect_err` sites: use `let Err(error) = ... else { panic!(...) }`,
  preserving the exact failure message and subsequent `error.to_string()`
  checks without requiring `T: Debug`.
- Remove the unused `RawInputBlock` import.
- Keep production types unchanged; no `#[allow(...)]` suppression.

After this fix, 17 tests compiled; 12 passed and 5 still failed.

## Second diagnosis: runtime opset and shape guards

Four failures had the same cause:

```
Burn pixel pipeline requires every block to emit primitive ONNX ops; custom or MNN opsets are not supported
```

`BurnPipeline::new` checked `block.opset_mode() != Primitive` for every block,
but `IspBlock::opset_mode()` defaults to `Custom` for every block that does not
override it (`cam-rust/cam-isp/src/mnnengine.rs:1816-1837` documents and relies
on that default). Only fusion-capable blocks implement `set_opset_mode`, so
`canonical_blocks()` / `primitive_chain()` could not retarget standard blocks
such as `RawInputPackedBlock`, `UnpackBlock`, `NormalizeBlock`,
`CfaBlockPacked`, `BlcBlock`, `DemosaicBlock`, stats blocks, and
`IdentityBlock`. Those blocks emit standard ONNX primitives; their `Custom`
value is metadata-only, not a custom op in the graph. The generated models are
composed with `GraphComposer::compose_from_vec_with_mode(..., Some(Primitive))`,
so the guard must use the same definition of "actually custom" as MNN's
`chain_has_fused_op`: `custom_op_types().is_some() && mode != Primitive`.

The fifth failure was `shape::<2>(&[2, 2, 2], 4).is_err()` returning `Ok`.
`shape()` validated only the last `D` dimensions, silently dropping leading
dimensions. A tensor spec declaring `[2, 2, 2]` should contain eight values;
supplying four is malformed regardless of how many Burn dimensions `Tensor<D>`
can represent.

Applied:

- `BurnPipeline::new`: replace the blanket opset check with the
  `custom_op_types()`-aware check above.
- `shape()`: validate the product of all declared dimensions before taking the
  trailing `D` dimensions. Keep the trailing-count check so a batch dimension
  that cannot be represented by `Tensor<D>` still fails explicitly.

No tests were deleted or weakened; every original assertion and message is
preserved.

## Third diagnosis: output geometry assertions

After the second fix, 14 tests passed and three failed on geometry:

- `processes_every_supported_profile`: expected `(8, 8)`, got `(4, 4)`.
- `processes_every_output_format`: expected `8*8*bpp` bytes, got `4*4*bpp`.
- `burn_engine_processes_raw_frame`: expected `8`, got `4`.

The canonical primitive chains include `CfaBlockPacked` (or equivalent CFA
extraction), a stride-2 2x2-to-1 convolution. A packed W x H RAW sensor frame
therefore produces an RGB frame of W/2 x H/2. The generated Burn models are
composed from `PipelineProfile::build_blocks(64, 64, 0)`, so the halving is
part of the graph, not a bug. `MnnEngine::derive_output_layout` already trusts
the graph output shape instead of `ProcessParams::target_*`, and
`BurnEngine::process` does the same via `decode_rgb`.

The assertions now compute expected dimensions from the graph contract:
`WIDTH/2 x HEIGHT/2` and byte count `OUT_WIDTH * OUT_HEIGHT * bpp`. No runtime
code change was needed for this failure class.

## Fourth diagnosis: histogram axis default encoding

One test still failed after the geometry fix:

```
HEAVY: unsupported: Burn tensor has 2 values but shape [1] needs 1
```

Adding the tensor name to `RuntimeInputs::f32`/`i32` error context identified
`coarse_histogram_block_axis`. `CoarseHistogramBlock::extra_inputs()` declares
that tensor as ONNX `INT32` (type 6) with dims `[1]`, but
`extra_input_defaults()` encoded it as `[1i64]` (eight bytes). Burn's
`decode_spec()` correctly decodes ONNX INT32 as four-byte little-endian
integers, so the eight-byte blob became two values. The old `shape()` silently
accepted the extra element because it checked only the Burn shape.

The default is now encoded as `[1i32]`, matching the declared ONNX element
type. Runtime error context is kept so future tensor/spec mismatches name the
offending input.

## Fifth diagnosis: coarse histogram luma weights are 3-channel

After the axis fix, HEAVY reached the generated Burn graph and panicked in
`conv2d`: input had four channels, weight expected three. The graph applies
`CoarseHistogramBlock/luma_w` to `clip2_out1`, the CFA quad tap
(`aux_hook_src/out`), which has four planes. `ToneStatsBlock` already declares
`luma_w` as `[1,4,1,1]` with four `0.25` weights (`stats.rs:744, 756`), but
`CoarseHistogramBlock` still declared `[1,3,1,1]` with three Rec.709 weights.
MNN's Vulkan path tolerated the mismatch because its fused stats path uses
different tensors; Burn executes the primitive ONNX graph literally.

`CoarseHistogramBlock` now matches the other CFA stats block: `[1,4,1,1]` with
four `0.25` weights. The generated `Tensor<4>` signature is unchanged; only the
runtime seed tensor shape changed.

## Sixth diagnosis: fused heads ignore `set_opset_mode`

HEAVY then passed, but FUSED failed the refined opset guard. The FUSED head is
`NormalizeBlcUnpack32Cfa`, built with `with_opset_mode(MnnIspMin)` and
declaring custom op types. `canonical_blocks()` calls the trait's
`set_opset_mode(Primitive)`, but `NormalizeBlcUnpack32Cfa` and its 16-bit /
packed-CFA siblings exposed a `forced_mode` field plus `with_opset_mode()` and
read it in `opset_mode()`, yet never implemented the trait setter. The default
setter is a no-op, so the head stayed `MnnIspMin`.

All three `normalize_blc_unpack*_cfa` blocks now implement
`IspBlock::set_opset_mode()` by assigning `self.forced_mode = Some(mode)`,
matching the other fusion-capable blocks. The default `Custom` is unchanged.

## Seventh diagnosis: fused primitive BLC is applied before CFA unpack

Once FUSED entered the graph, it panicked in `Sub`:

```
Lhs tensor shape [1, 2, 8, 4], Rhs tensor shape [1, 4, 1, 1]
```

All three fused heads emitted
`Cast -> Div -> Sub(blc_vals) -> Conv(CFA) -> frame` in primitive mode. At that
point the raw graph input has one or two planes (packed u16 lanes, not CFA
quads), but `blc_vals` is `[1,4,1,1]`: four per-colour offsets for the
4-plane CFA output. The custom shader can subtract per-colour BLC before
unpacking because it decodes Bayer phase internally; the primitive ONNX graph
cannot.

Primitive emission is now:

```
Cast -> Div -> Conv(CFA) -> Sub(blc_vals) -> [Clip] -> frame
```

`blc_vals` declarations and defaults stay at `[1,4,1,1]`, and the generic head
still clips after the subtraction. The committed generated FUSED model was
updated to read the subtraction output; `build.rs`'s fused `dynamic_avg_pool`
patch was updated to the same generated tensor name so regeneration stays in
sync.

## Verification

Clean gates:

- `cargo fmt --all -- --check`
- `cargo clippy -p cam-isp --lib --features rectifier -- -D warnings`
- `cargo clippy -p cam-burn --lib -- -D warnings`
- Full per-crate clippy loop from `AGENTS.md` §3, plus `softisp-anw`: no errors.
- `RUSTFLAGS="-C target-feature=+fullfp16" cargo test -p cam-burn --lib --no-fail-fast`:
  **17 passed, 0 failed**.
- Hermetic unit tests from `AGENTS.md` §3: `cam-types` 2, `cam-hal` 3,
  `cam-core` 0, `cam-onnx` 2, `cam-motion` 6, and `cam-isp --features rectifier`
  863 passed / 2 ignored; all `test result: ok`.
- `cargo test --workspace --doc --no-fail-fast`: exit 0. It emits pre-existing
  warnings for unrelated crates (`libcamera-ipa`, `cam-ipa-sk`, `softisp-anw`,
  `softisp-shim`), none from the changed crates.

Known environmental limitation:

- `cargo test --workspace --doc --all-features --no-fail-fast` cannot run on
  Termux because `--all-features` enables the optional `ort` features in
  `cam-onnx` and `cam-isp`; `ort-sys` panics with "could not determine cache
  directory" while looking for prebuilt ONNX Runtime binaries. This is
  unrelated to the cam-burn/cam-isp changes and requires the CI environment
  (or a configured `ORT_LIB_PATH`) to exercise.

## Findings / follow-ups

- `RUSTFLAGS="-C target-feature=+fullfp16"` (documented in
  `docs/isp/20261129-burn-full-pipeline-engine.md`) now emits rustc warning
  `unknown and unstable feature ... fullfp16`, with help suggesting `fp16`.
  Confirm on the pinned toolchain before changing the documented command; it
  is a build-invocation warning, not a source warning, so it does not fail
  `-D warnings`.
- Regenerating the committed Burn models requires the optional `onnx-import`
  feature. Its `burn-onnx` dependency was not cached locally during this
  session, so the generated FUSED source was patched in lockstep with the
  block-level change; `build.rs` now carries the matching dynamic-pool patch
  for the next regeneration.
- The shim entry split (`android_rust_shim`) is unaffected: all changes are
  confined to `cam-burn` and the shared `cam-isp` ISP blocks.
