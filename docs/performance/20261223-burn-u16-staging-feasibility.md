# Burn u16 frame staging: feasibility

Read-only analysis of the frame-input staging in
`cam-rust/cam-burn/src/pipeline/exec.rs` (`frame_tensor`). No builds.

## Question

The staged frame tensor is INT32, so the RAW16 source is widened: could the
staging be u16 (halving the per-frame upload)?

## What the two staging forms actually are

| frame head | staged shape | bytes/frame at 2592x1940 | source bytes |
|---|---|---|---|
| verbatim (`frame_input_verbatim`, LITE `gpu_split`) | `[1,1,H,W/2]` i32 | 10,056,960 | 10,056,960 |
| even/odd split (MED/HEAVY/FUSED) | `[1,2,H,W/2]` i32 | 20,113,920 | 10,056,960 |

The verbatim form is already exactly RAW16-sized: each i32 word is two
adjacent u16 pixels reinterpreted, not a widened sample. Only the split form
doubles the bytes, and it doubles them because it writes two i32 planes (even
columns, odd columns) instead of one packed word.

## Why u16 cannot be fed to the head

`isp_unpack32_blc` (`cam-rust/cam-isp/src/blocks/normalize_blc_unpack32_cfa.rs`)
is the graph input consumer. Its contract is INT32 packed words:

* the fused shader splits each word into two int16 lanes
  (module doc lines 4-13, bindings `InBuf@3`);
* the primitive fallback expects host pre-split `[1,2,H,W/2]` INT32 lanes and
  a 2x1 CFA Conv.

A u16 view would change the element type and the layout the shader indexes,
i.e. a graph-wide dtype change, not a staging change. The packed word must
stay INT32 for the shader to recover both pixels from one load.

## Conclusion

Skip. There is no byte win available without changing the graph input dtype:

* the verbatim path already uploads RAW16-sized data (10 MB);
* the split path's 20 MB is inherent to `[1,2,H,W/2]` i32, and shrinking it
  means feeding `[1,1,H,W/2]` packed words and using the head's `gpu_split`
  primitive variant for every kind - a graph/semantics change (the committed
  models are generated from the pre-split form) with golden-parity risk,
  outside a staging optimization.

The reusable-mapping change (commit `perf(cam-burn): reuse the frame-input
staging mapping across frames`) removes the per-frame mmap/page-fault cost of
this staging without touching the dtype.
