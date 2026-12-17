# AHB input via mmap-style buffer management

Status: **LANDED** (input `482c9e5b` + output `0fa80bd8`). Graduated from
`.agent/briefs/20261213-ahb-input-mmap.md` to `docs/isp/` per AGENTS.md §1.1;
the brief's working record lives in this file.

Graduation note: this brief was written with the commits landing as
`89d7244e` (input) and `7480ffcd` (output) on `fix/burn-master-verification`.
The branch was rebased before landing, so the commits that actually landed on
master carry different hashes: **input = `482c9e5b`**, **output =
`0fa80bd8`**. The brief's hashes are not the landed ones; do not cite them
when referencing this design. Also note (current state): the input flow
described below is now run through the GPU de-interleave path in master —
see the supersession note at the end of this document.

User direction: the display block already produces ARGB8888 for Android, so the
output side is a locked-window write; the missing piece is the input, where the
camera currently copies the RAW plane into a packed `u16` Vec and Burn uploads
that Vec. Zero-copy input is a must.

## Current flow

1. `anw/src/camera.rs::copy_pixels` reads `AImage_getPlaneData` and de-strides
   into `RawFrame.data: Vec<u16>`.
2. `anw/src/pipeline_runner.rs` forces `camera_ahb = None` for Burn, so
   `params.input_buffer` stays unset and `cam-burn/src/pipeline.rs` uploads
   `&params.buf[..needed]`.
3. `AhbRef` in `camera.rs` already holds an acquired `AHardwareBuffer` for the
   frame, so the handle outlives the `AImage`.

## Design

1. **Camera** (`camera.rs`, non-WIP lines only): when the active engine wants an
   AHB input, take the existing `SOFTISP_RAW_AHB_SKIP_CPU` path (no packed
   copy) and return the frame with `ahb: Some(AhbRef)` and empty host data.
2. **Runner** (`pipeline_runner.rs`): stop forcing `camera_ahb = None` for Burn.
   Describe the AHB, `AHardwareBuffer_lock(ahb, CPU_READ_OFTEN, -1, null, &ptr)`,
   pass `params.input_buffer = Some((ptr, len))` plus the row stride, run the
   engine, then `AHardwareBuffer_unlock(ahb, null)` in all paths (including the
   error path). Fall back to the host copy once with a warning if the lock
   fails.
3. **Burn** (`cam-burn/src/pipeline.rs`): make the input unpack stride-aware
   (row-by-row copy from `ptr + y*stride`), so the de-stride happens during the
   GPU upload instead of into an intermediate Vec. Carry the stride in
   `ProcessParams` (`input_row_stride`), defaulting to `width * 2`.
4. **Output**: the presenter already locks the window buffer and writes the
   ARGB8888/BGRA frame. The remaining output win is avoiding the GPU readback
   into that buffer (external-memory import), which wgpu-core does not expose;
   keep it as a TODO and do not regress the locked-window path.

## Status (2026-12-13) — input

Implemented and landed as `482c9e5b` (the brief's `89d7244e` was rebased away
during landing — see the graduation note above):

- `ahb_input::RAW_AHB_INPUT` flag; camera skips the de-stride copy only when
  the Burn worker wants it *and* the AHB was created CPU-readable
  (`CPU_READ_OFTEN`), so a lock that cannot succeed never yields a black frame.
- Runner locks the camera AHB around inference (`CameraAhbLock`, unlocked on
  every exit path), passes `input_buffer` + `input_row_stride`, falls back to
  the host copy on lock failure.
- Burn unpacks row-by-row from `input_row_stride`; `ProcessParams` carries the
  field with a `width * 2` default. Test `input_buffer_unpacks_with_row_stride`.
- Verified: `cargo test -p cam-burn --lib` (29), `cargo test -p cam-isp --lib
  --features rectifier` (943), `cargo check -p softisp-anw`, clippy for
  cam-burn and cam-isp, `cargo fmt --check`.
- Remaining: on-device validation of the locked-window path, and the output
  external-memory import (wgpu-core has no import API).

## Status (2026-12-13) — output buffer

Landed as `0fa80bd8` (the brief's `7480ffcd` was rebased away during landing):

- `decode_rgb` takes an optional caller buffer; `pack_u8_into` writes the
  interleaved u8 frame straight into the locked output AHB instead of
  allocating a host Vec and copying it. Both the f32 and GPU-quantize paths
  are covered; float formats keep the host path.
- `decode` maps `params.output_buffer`, returns `ExternalBuffer` with the
  bytes written, and falls back to the old allocate+copy when the buffer is
  absent or too small. `IspFrame.data` stays empty, so the presenter reads
  the AHB.
- Tests: `decodes_every_output_format` now asserts the direct write is
  byte-identical to the host path (with and without GPU quantize), plus
  `writes_display_frame_into_output_buffer` for the full pipeline.
- Still blocked: the GPU→AHB import (wgpu has `create_buffer_from_hal`,
  but burn/cubecl never expose their wgpu buffer, so the readback remains).

## Supersession (2026-12-13, after landing) — `c8cd3516` GPU de-interleave

**The input flow described above is partially superseded in master by
`c8cd3516`** (`perf(burn): de-interleave the camera AHB into the input tensor
on the GPU`). What master does today:

- The runner (`anw/src/pipeline_runner/worker.rs`, `burn-wgpu` feature) imports
  the camera AHB into wgpu via `anw/src/wgpu_ahb.rs::import_ahb_buffer` and
  runs a GPU compute pass (`anw/src/wgpu_input.rs::DeinterleavePipeline`)
  that writes the `[1, 2, H, W/2]` i32 input tensor on the GPU — burning the
  CPU lock, the per-pixel de-stride walk, and the per-frame upload. The
  persistent input tensor is staged through `cam-burn`'s `GpuInput` slot.
- The CPU flow above (camera AHB lock → `ProcessParams::input_buffer` +
  `input_row_stride` → Burn row-by-row unpack in `cam-burn/src/pipeline/exec.rs`
  `frame_tensor`) is **kept as the fallback**: if the import or the pass fails,
  or the GPU input is switched off, the frame falls back to the CPU mapping.
  The first failure disables the GPU path for the rest of the session (with a
  warning), and `SOFTISP_BURN_GPU_INPUT_OFF` /
  `/sdcard/download/softisp-burn-gpu-input-off` keeps the CPU path available
  for field debugging. The CPU fallback is also the only path when the
  `burn-wgpu` feature is off.
- The two remaining gaps in the user direction are real but no longer the
  current critical path: the output side is still host-mediated (the GPU
  readback into the locked AHB is unchanged — see the output-buffer section
  above), and the acquire fence of the camera AHB is still not waited. The
  input side's remaining gap is the per-frame import (no cached import until a
  device measurement justifies the AHB lifetime bookkeeping).

Design intent preserved: zero-copy input is a must. On the wgpu backend the
camera AHB is now read directly on the GPU; the CPU mapping remains only as a
fallback, and the locked-window output path is not regressed by any of this.

## Constraints

- Do not commit or discard the WIP lines in `anw/src/app.rs` / `anw/src/camera.rs`.
- Keep a working host-copy fallback; never drop a frame because the lock failed.
- Fence handling: the lock blocks on the producer fence; unlock must pass the
  consumer fence only if the ISP wrote through the AHB (it does not; it writes
  into a separate GPU staging buffer, so `unlock(ahb, null)` is the CPU-write
  fence).
