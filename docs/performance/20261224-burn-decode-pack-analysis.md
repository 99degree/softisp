# Burn decode: pack dispatch inventory and the wait split

Date: 2026-12-24
Branch: `agent-burn-decode`
Scope: `cam-rust/cam-burn/src/pipeline/decode.rs`,
`cam-rust/cam-burn/src/pipeline/exec.rs`, `cam-rust/cam-burn/src/telemetry.rs`

## 1. Symptom and evidence

Long zero-copy bench on master (`bench_4k_to_fhd_zero_copy_long`, LITE,
wgpu, 3840x2160 in -> 1920x1080 out):

| column | value |
| --- | --- |
| wall | 318.4 ms/frame |
| upload (prep) | 0.4 ms |
| forward (inference) | 25.0 ms |
| decode | 29.5 ms |
| stats (deferred) | 0.0 ms |
| `gpu_ms` | ~300 ms |

The FUSED/FUSED_NO_STATS A/B reports decode 27.9-31.1 ms. On device, decode
was 180-250 ms before the zero-copy display path. The question: why is decode
still this high, and what is pack math versus waiting?

## 2. Dispatch inventory of the PackedRgb pack

`pack_display_words` (decode.rs, master lines 122-139) used to emit, in
order:

1. `mul_scalar(255.0)` - 1 elementwise op
2. `clamp(0.0, 255.0)` - 1 op (the backend's own clamp)
3. `floor()` - 1 op
4. `cast(IntDType::I32)` - 1 op
5. `slice([0..1, 0..1])` + `reshape([H, W])` for R - 2 ops
6. the same for G - 2 ops
7. the same for B - 2 ops
8. `green.bitwise_left_shift_scalar(8)` - 1 op
9. `blue.bitwise_or(..)` - 1 op
10. `red.bitwise_left_shift_scalar(16)` - 1 op
11. `bitwise_or(..)` - 1 op
12. `bitwise_or_scalar(0xFF000000)` - 1 op
13. `reshape([1, 1, H, W])` - 1 op

**16 graph ops** (12 of them after the quantize). The slice+reshape pair is
not free: a slice of the channel axis is a view, but the `[1,1,H,W] ->
[H,W]` reshape only stays a view in the canonical NCHW physical layout.
After a convolution the layout is permuted, so the reshape materializes a
copy - 8.3 MB per plane at FHD i32, 24.9 MB for the three. The bitwise chain
then produces five more full-plane intermediates (8.3 MB each) unless the
fusion engine merges them.

For comparison, the other PackedRgb producers are already single-dispatch:
`ahb_image.rs` `PACK_SHADER` (one fullscreen render pass writing RGBA into
the AHB image) and `anw/src/wgpu_pack.rs` `PACK_SHADER` (one compute pass
writing BGRA words into the AHB buffer). The multi-dispatch chain only runs
on the host-readback path (`output_ahb` absent, or an `output_buffer` CPU
window present) - the AHB-only bench takes the image/staging path instead -
but it is what a CPU-window fallback frame pays.

### After this change

`pack_display_words_weighted`:

1. `mul` with a `[1,3,1,1]` place-value tensor `[2^16, 2^8, 1]` - 1 op
2. `sum_dim(1)` - 1 reduction op
3. `cast(IntDType::I32)` - 1 op
4. `bitwise_or_scalar(0xFF000000)` - 1 op

plus the same 4 quantize ops -> **8 ops** (4 after the quantize), no channel
slices, no layout copy, one 8.3 MB intermediate instead of up to eight. The
byte fields cannot carry into each other (each channel is `0..=255`), so
`R*2^16 + G*2^8 + B` is an exact integer below `2^24` - f32 represents every
such integer exactly - and the weighted sum has exactly the shift/or bits.
The sum stays in float because `Tensor::<Int>::from_data` resolves to the
device's default int dtype (I64 on the CPU backend), which would mismatch
the explicit I32 cast. The alpha byte is OR-ed in after the cast instead of
added because the signed `0xFF000000` would overflow the CPU backend's
checked i32 add.

The legacy chain stays reachable with `SOFTISP_BURN_PACK_LEGACY=1` (the
`SOFTISP_BURN_TILE` pattern: env read per call, an A/B knob without a
rebuild), and `weighted_pack_matches_the_bitwise_pack` pins the two byte for
byte on ndarray across the clamp ends, exact 0/1 and fractional truncation.

## 3. Why the wait is most of the wall

`exec.rs` opens a cubecl device-timestamp window before the forward replay
(`gpu_profile_start`) and closes it right after the forward wall is recorded
(`profile.finish`, exec.rs:608-611). `gpu_ms` is that span
(telemetry.rs:47-50): the GPU execution inside the frame.

With `gpu_ms ~= 300 ms` and `fwd_ms = 25 ms`, the frame's GPU work is an order
of magnitude larger than the CPU submit wall: the forward is GPU-bound, and
the CPU reaches the display pack while ~275 ms of this frame's GPU work is
still queued. Every blocking step after that - the pack's scoped
`device.poll(Wait { submission_index })` (ahb_image.rs:400-410,
wgpu_pack.rs:125-137), the readback drain, the end-of-frame drain - waits on
that backlog, not on the pack itself.

The bench's arithmetic makes the same point: 0.4 + 25.0 + 29.5 + 0.0 =
54.9 ms of attributed phases out of a 318.4 ms frame. The remaining
~263 ms is unattributed wait/presentation time. Of the 29.5 ms decode:

- the pack render/compute pass is one dispatch over 2 MP - a few ms of GPU
  work at most;
- the readback (`into_data`) and the fusion drain behind it are waits;
- a hidden block is possible in the flush: `cubecl-wgpu`'s submission-load
  regulation polls the device once 512 tasks are pending
  (`vendor/cubecl-wgpu/src/compute/stream.rs:1203-1215`,
  `MAX_TOTAL_TASKS`), and a flush that crosses that threshold blocks inside
  what is timed as decode.

So the pre-zero-copy 180-250 ms decode was the readback's full GPU drain plus
the 24.9 MB D2H copy; zero-copy did not remove the drain, it moved it into
`wait_ms` (the pack poll) and left the remainder in decode.

## 4. Options considered

- **(a) Collapse the chain - chosen.** Pure Burn ops, backend-neutral, no new
  kernel, byte-identical. Cuts 16 ops to 8 and removes the slice/reshape
  copies.
- **(b) Consume the FUSED profile's fused display op.** Not feasible: that is
  an MNN custom op (`isp.display_uint32_bgra`); Burn has no hook to import an
  MNN custom op as a Burn kernel, and the runtime graph path already rejects
  non-primitive opsets (exec.rs `BurnPipeline::new`).
- **(c) One custom WGSL/cubecl pack kernel in cam-burn.** Already exists where
  it matters: `ahb_image.rs` packs into the AHB image in one render pass and
  anw's `wgpu_pack.rs` packs into a data-buffer AHB in one compute pass. A new
  kernel for the host-readback path would still have to read back 4 B/px to
  the caller's buffer, so it saves dispatches, not the wait - and it is a
  larger, harder-to-verify change than (a).

The wait itself (section 3) is not a pack problem: it is the forward's GPU
work. Reducing it means reducing the forward graph or overlapping more
frames, which is outside this change.

## 5. Telemetry

`pack_ns` is a new column (`pack_ms=` on the `burn_wgpu timing:` line): the
wall of building the packed word tensor, bracketed separately from the
readback. It feeds neither `wait_ns` nor `display_ns`. With Burn fusion the
launches are deferred to the readback's drain, so on the wgpu backend
`pack_ms` is the eager encode and `display_ms` carries the drain; a large
`display_ms` with a small `pack_ms` is a wait, not pixel math.

## 6. Expected effect and verification

The pack change replaces 12 post-quantize graph ops (3 slices, 4 reshapes,
5 bitwise) with 4 (1 mul, 1 sum_dim, 1 cast, 1 or): 16 -> 8 for the whole
pack, 8 fewer, plus up to 25 MB less per-frame copy on a permuted layout. It cannot reduce the section-3 wait; the
expected decode reduction is bounded by the pack's share of decode, which
`pack_ms`/`display_ms` will now report.

Verification (main agent owns builds):

```bash
cargo fmt --all -- --check
cargo test -p cam-burn --lib --no-fail-fast
cargo clippy -p cam-burn --lib -- -D warnings
cargo test -p cam-burn --features wgpu --test bench_4k_to_fhd -- --ignored --nocapture
# A/B on device: SOFTISP_BURN_PACK_LEGACY=1 vs unset, compare pack_ms/display_ms.
```
