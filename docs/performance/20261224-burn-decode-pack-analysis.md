# Burn decode: pack dispatch inventory and the wait split

Date: 2026-12-24
Branch: `agent-burn-decode`
Scope: `cam-rust/cam-burn/src/pipeline/{decode,exec,mod}.rs`,
`cam-rust/cam-burn/src/telemetry.rs`, `cam-rust/cam-burn/src/engine.rs`,
`cam-rust/cam-isp/src/blocks/display.rs`,
`cam-rust/cam-isp/src/pipeline/types/block.rs`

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

## 2b. What the display tensor actually is per path

The DisplayBlock *can* emit the Android display word, but the Burn graph
never exposes it as the tensor the decode receives:

| configuration | display tensor Burn decodes | evidence |
| --- | --- | --- |
| LITE | `aux_hook_out/out` (3-plane f32) | `pipeline_meta::PIPELINE_LITE_OUTPUTS[1]` |
| MED | `saturation/output` | `PIPELINE_MED_OUTPUTS[1]` |
| HEAVY | `SharpenBlock/frame` | `PIPELINE_HEAVY_OUTPUTS[1]` |
| FUSED / FUSED_NO_STATS | `saturation/output` | `PIPELINE_FUSED_OUTPUTS[1]`, `kind.rs:14` |
| STATS | none (no display output) | `STATS_ONLY_OUTPUTS` |

None of these is `DisplayBlock/frame`. The primitive DisplayBlock *does*
build the word tensor (`OutputFormat::PackedRgb`, `pack_two_pixels == false`:
`Mul(255) -> Floor -> Clip -> Mul(weights) -> ReduceSum -> Cast(INT32) ->
Add(0xFF000000)`, declared `[1,1,H,W] INT32`, display.rs:596-666), but it is
the last block of the chain and its output is not in `kind.outputs()`, so
`select_graph_outputs` prunes it as dead (onnx_compat.rs:467-473: "removes
the display branch"). The committed generated models have no display block
at all (`generated/pipeline_fused.rs` ends at the saturation `mul`). The
FUSED profile also asks for `OutputFormat::Bgra` (profile/mod.rs:506), a
4-plane f32 conversion, not the packed word.

So today the decode always receives 3-plane f32 (`[1,3,H,W]`, the shape
check in `decode_rgb`), and the pack is real work - it is not re-packing an
already-formatted buffer. The skip path below is wired and tested, but no
current configuration feeds it; exposing `DisplayBlock/frame` as the RGB
output is the follow-up that would (it needs `kind.outputs()` and the
generated-model contract to change together).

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

**Sub-phase columns (2026-12-24, appended after `engine=`):** `decode_image_ms`
(AHB image write), `decode_stage_ms` (staged GPU display), `decode_host_ms`
(host readback + row copy) — the three mutually exclusive `decode()` branches,
which sum to the bench's `decode` wall — plus `decode_host_write_ms` =
`decode_host_ms - display_ms`, the host branch's copy/write half (its readback
half stays `display_ms`). Open question the next bench run must answer: with
`pack_ms = display_ms = 0` and `readback_bytes = 384`, why is `decode` still
~30 ms — which branch's non-readback work (the image path's scoped poll, or
the stage path's reshape/flush) is holding it.

**Second attribution run + stage split (2026-12-24):** the run answered it —
`decode ≈ 31.6 ms` = `decode_stage_ms 27-33` (image 0.03, host 0), i.e. all of
it is `stage_gpu_display`, with `decode_stage_reshape_ms` /
`decode_stage_buffer_ms` now splitting that branch (the buffer half contains
the `cube.client.flush()` that also feeds `fwd_ms`, so flush ≈ `fwd_ms −
forward` ≈ 3-7 ms); **open question: the ≈25 ms left in the reshape/materialize
half** — with the fusion backend the copy is deferred to the resolve, so a
near-zero reshape column plus a large buffer column names the resolve as the
site. The bench's output binding now carries its extent exactly like the
production `PresentSlot::binding()` (`with_row_stride` + `with_extent`, and a
byte-correct `len`/stride — `AHardwareBuffer_describe`'s stride is pixels, so
the old `stride * height` capacity was ~4x too small and `write_display`'s
`binding.len >= width*height*4` check rejected it), which moves the bench from
the stage branch onto the production image render pass; the run summary prints
`image/stage/host` frame counts so a log says which branch it measured.

**Third run — image path live (2026-12-24, `SOFTISP_VK_TIMING=1`):** with the
fixed binding all 83 frames take `branch=image`, and `decode` *rises* to
207.5 ms (`decode_image_ms 195-206`, stage/host 0): `write_display`'s scoped
`device.poll(Wait{submission_index})` waits for its own pack submission, which
is queued on the shared queue **behind this frame's forward**, so the poll
absorbs the whole GPU tail of the frame. Wall 323.3 ms/frame (vs 294.5 on the
stage branch), `gpu_ms ≈ 110`, `drain_ms = 0` (the end-of-frame drain now
finds nothing left — decode already waited), `fwd_ms ≈ 47`.

Conclusion (both runs): **`decode` contains no pixel work at all** — `pack_ms =
display_ms = 0`, host branch 0. It is the frame's first synchronous wait on the
GPU queue, so it absorbs whatever the queue owes: ~30 ms of reshape/flush on
the stage branch, ~200 ms of frame-GPU-tail on the image branch. The frame is
GPU/queue-bound (`gpu_ms ≈ 110`, remaining wall = submission + poll latency),
so shrinking `decode` further requires **overlap, not faster decode**: submit
the pack and defer its wait (release fence / wait at the next frame's start
after submitting that frame's work) so the CPU-side wait pipelines with the
next frame's GPU execution instead of serializing inside `decode`.

**Deferred image-pack wait (implemented 2026-12-24).** `DisplayPack::pack` now
SUBMITs and returns the `wgpu::SubmissionIndex` without polling; `GpuOutput`
records each unwaited pack (`PendingPack`: source tensor keep-alive +
submission) and the wait happens where the pixels are consumed:

- **Backpressure valve** (`flush_if_backpressured`, inside `write_display`):
  when `MAX_PENDING = 2` packs are in flight the oldest is waited — a consumer
  that never waits cannot grow the keep-alive set or the queue without bound,
  and a tight producer loop keeps ~2 frames of GPU work in flight instead of
  serializing every frame.
- **`DisplayCompletion` handle** (`GpuEngine::display_completion`, cam-isp):
  an idempotent wait token for the frame just processed. It does NOT yet cross
  the `dlopen` boundary `anw` loads engines through (only `IspEngine`'s vtable
  is rebuilt there), so the presenter-side overlap is a ROADMAP follow-up.
- **`IspEngine::flush_pending_display`** (defaulted no-op; `IspEngine` rather
  than only `GpuEngine` so it crosses the dlopen vtable): the worker calls it
  right after `process()` and before the frame's AHB travels to the presenter
  — interim correctness path, same total wait as before but out of `decode`;
  the bench calls it once after its frame loop (before the AHBs are unlocked).
- **Teardown**: `GpuOutput::drop` drains pending packs (never leave a submitted
  pack pointing at a recycled source tensor).
- **Telemetry**: new `pack_wait_ms` column (appended after
  `decode_stage_buffer_ms`) — the deferred wait's wall, fed by the valve, the
  completion handle and the flushes; deliberately never `wait_ms`/`sync_points`
  (that contract is same-frame waits). `note_pack_wait` takes the engine tag
  explicitly because the wait may run on a thread without the engine's
  telemetry scope.

Expected effect: `decode_image_ms` drops to the submit-only wall (~0); the
pack wait reappears as `pack_wait_ms` at the valve/flush. In the bench the
per-frame `process()` wall should approach GPU throughput (≈2 frames overlapped)
instead of GPU + sync serialized; in ANW the total is unchanged until the
presenter waits the completion handle itself (the follow-up).

**Image-branch sub-phases (added 2026-12-24):** the residual `decode_image_ms`
(19–48 ms) is now split into `decode_image_reshape_ms` (the permuted-layout
`[3*H,W]`+`[1,3,H,W]` view-or-copy), `decode_image_flush_ms` (the
`wgpu_tensor_buffer` `cube.client.flush()` resolve, which also feeds `fwd_ms`)
and `decode_image_submit_ms` (encoder + `queue.submit`, no wait), appended after
`pack_wait_ms`. Together with `pack_wait_ms` they account for the whole image
branch, so the residual is attributable without another instrumentation pass —
the open question is whether it is the reshape copy or the flush/submit queue
latency (the 19–48 ms spread hints at the latter).

**Attribution result (2026-12-24, zero-copy LITE long):** the reshape is a
**zero-copy view** — `decode_image_reshape_ms` = 0.14–0.19, so the display
tensor's layout is already canonical and the earlier "reshape copy" hypothesis
is wrong. The whole residual is the **flush**: `decode_image_flush_ms` =
32.8–47.8 (`resolve_tensor_float` + `cube.client.flush()`), `decode_image_submit_ms`
= 2.2–5.7, `pack_wait_ms` ≈ 0.05. The runtime graph is lazy (`program.run`
does not flush), so decode's `wgpu_tensor_buffer` is the FIRST submit/resolve
of the fused graph: ~20 ms CPU resolve + ~10–30 ms submit (the spread is queue
backpressure). **But the flush is only ~16% of the wall** — the same run shows
wall 254 ms vs `run` phases ~56 ms (predict 0.1, stats 0, tuned 0.7), so
**~200 ms/frame is inside `process()` outside every measured phase**: the known
unattributed GPU/queue wait. That, not the 40 ms flush, is the real bottleneck.

**Measured (2026-12-24, zero-copy LITE long, `SOFTISP_VK_TIMING=1`):**

| metric | inline-wait image | **deferred image** |
| --- | --- | --- |
| wall | 323.3 ms/frame | **258.1 ms/frame** (−20%, 103 frames, 3.9 fps) |
| `decode` | 207.5 | **42.5** |
| `decode_image_ms` | ~195–207 | 19–48 |
| `pack_wait_ms` | — | 0.05–0.09 |
| `wait_ms` / `drain_ms` | ~243 drain | ~0 / 0 |
| `gpu_ms` | ~110 | ~110 |

The deferred wait is the best zero-copy number yet (the stage branch topped
out at 293.2, the inline image path at 323.3). `decode` is now the image
branch's reshape/materialize + `wgpu_tensor_buffer` flush + submit, not the
GPU-tail poll; `pack_wait_ms ≈ 0` confirms the backpressure valve's wait is
free (the prior pack completes during the next frame's forward). The residual
`decode` (~42 ms) is the permuted-layout reshape copy + flush — a separate
target (make the display tensor's physical layout canonical so the reshape is a
view). The remaining wall (~258 ms) is dominated by GPU execution (`gpu_ms ≈
110`) plus queue/submission latency. In ANW the worker flushes synchronously
before the AHB travels on (both the ring path and the legacy path), so the
total is unchanged there until the presenter waits the `DisplayCompletion`
handle itself — the recorded follow-up (it does not cross the `dlopen` vtable
yet).

## 5b. Packed-word skip and the display output stride

**Skip condition** (`decode_rgb`, cam-burn): `output_format == PackedRgb`
and the tensor is an integer `[1,1,H,W]` (`is_packed_display`) - one BGRA
word per pixel, the `isp.display_uint32_bgra` / primitive `PackedRgb`
layout. The legacy two-pixel word pack (`[1,1,H,W/2]`, `pack_two_pixels`)
does not qualify: its words interleave two pixels' R|G and B|A fields, which
is not the presenter's byte layout. On the skip the decode does the readback
and then reuses `write_bgra_words` (rotate on the host if requested, copy
rows at the destination pitch); `pack_ms` stays 0 while `display_ms` carries
the readback, which is what makes the skip visible in telemetry. In
`exec.rs` the AHB image render pass and the staged pack are gated on
`!packed_display` because both shaders read 3 f32 planes.

**Display stride** (`DisplayBlock::output_stride`, cam-isp): row pitch in
pixels of the packed word output, `0` = tight (the output width), so the
normal ISP case is byte-identical. One pixel is one 32-bit word, so the
allocation's byte pitch is `output_stride * 4`. `DisplayBlock::row_stride`
returns the effective pitch and rejects a stride narrower than the output;
the value is exposed to consumers through
`IspBlock::display_output_stride()`. The visible geometry is untouched:
`declared_extents`, `output_value_info`, statistics and the presenter keep
the output width - only address spans use the stride.

**Where it is applied.** The AHB binding's `row_stride` (bytes) is
authoritative and is already threaded from `ahb_output.rs` (`info.stride *
4`) through `ProcessParams::output_ahb` into every consumer, MNN, Burn and
DirectVulkan included. Burn's `BurnPipeline` captures the display block's
declared stride and uses it only as the decode fallback when the binding
carries none; `write_bgra_words` then writes rows at that pitch for both the
caller window and the owned mapping (span `stride*(H-1) + row_bytes`). On
the AHB image path the GPU render pass writes the imported AHB image at the
allocation's native pitch already - no CPU row loop - which is the GPU-side
stride handling.

**Not done, and why.** No `Pad`/`Concat` is added to the display subgraph to
emit rows physically at the stride: Burn's lowering of a padded word output
is unverified, it would inflate the tensor by the padding, and it would make
the tensor's last dim the pitch, losing the visible width from the shape
(the opposite of the geometry rule). The stride stays a consumer-side
address property. `PipelineProfile` deliberately has no stride field: the
profile is built before the output allocation exists, so the runtime binding
is the only correct source. ANW's `build_chain` therefore has nothing new to
pass; a caller without an AHB binding can set the stride on the
`DisplayBlock` with `with_output_stride`.

Tests: `weighted_pack_matches_the_bitwise_pack`,
`packed_word_tensor_skips_the_pack` (word tensor bytes == the 3-plane pack,
including the CPU backend's int-width conversion),
`packed_word_skip_writes_rows_at_the_stride` (padded rows, last row not
clipped, padding untouched), `packed_display_word_is_bgra` /
`decodes_every_output_format` (3-plane f32 still packs),
`strided_window_writes_rows_at_the_real_stride`,
`output_stride_defaults_to_the_width_and_rejects_a_narrower_one`
(cam-isp).

## 5c. Display-last and the runtime output contract

The display stage must be the last block of the main chain, and the runtime
graph now exports its tensor:

- `PipelineProfile::build_blocks` calls `ensure_display_last` after
  `push_display`: a display that is not last is moved to the end, and a chain
  that lost it gets one appended at the tail geometry. The aux/stats branch
  is built separately (`build_aux_blocks`), so statistics survive the display
  being last. `build_stats_only_blocks` has no display by design, and the
  `WHOLE` profile runs the whole RAW->display chain as one fused op, so
  neither can end with a `DisplayBlock`; both are documented exceptions in
  `every_profile_ends_its_main_chain_with_the_display_stage`.
- `PipelineKind::runtime_outputs()` is `outputs()` with the display slot
  pointing at `DisplayBlock/frame` (the generated models keep their old
  contract in `outputs()`). `RuntimeSession::from_blocks` substitutes the
  chain's display block with a primitive `PackedRgb` one (same position,
  geometry, `input_source` and declared pitch), so the exported tensor is
  the Android word, `[1,1,H,W]` INT32. `OutputFormat::onnx_elem_type` now
  declares INT32 for `PackedRgb` instead of FLOAT.
- `RuntimeSession::run` returns `Option<DisplayOutput>` (`Planes(Tensor<4>)`
  or `Words(Tensor<4, Int>)`), classified from the output `Value`;
  `BurnPipeline::decode` sends `Words` to `decode_packed_words` and keeps the
  AHB image / staged pack for `Planes`. The Int packed tensor therefore flows
  through the real exec path, not just tests.

## 6. Expected effect and verification

The pack change replaces 12 post-quantize graph ops (3 slices, 4 reshapes,
5 bitwise) with 4 (1 mul, 1 sum_dim, 1 cast, 1 or): 16 -> 8 for the whole
pack, 8 fewer, plus up to 25 MB less per-frame copy on a permuted layout. It
cannot reduce the section-3 wait; the expected decode reduction is bounded
by the pack's share of decode, which `pack_ms`/`display_ms` will now report.
The packed-word skip removes the pack entirely when a display-ready tensor
arrives, but no current configuration produces one (section 2b), so its
measured effect is zero until the display output is exposed. The output
stride is a no-op unless a padded pitch is supplied, so the normal path is
byte-identical.

Verification (main agent owns builds):

```bash
cargo fmt --all -- --check
cargo test -p cam-isp --lib --no-fail-fast
cargo test -p cam-burn --lib --no-fail-fast
cargo clippy -p cam-isp --lib -- -D warnings
cargo clippy -p cam-burn --lib -- -D warnings
cargo test -p cam-burn --features wgpu --test bench_4k_to_fhd -- --ignored --nocapture
# A/B on device: SOFTISP_BURN_PACK_LEGACY=1 vs unset, compare pack_ms/display_ms.
```
