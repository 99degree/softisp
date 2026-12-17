# Host buffer backing audit: heap → memmap2 (2026-12-17)

## Goal

Audit the multi-megabyte host buffers in the preview/Burn path. Heap-backed
frame-sized buffers move to anonymous `memmap2` mappings (`MmapVec`, in
`cam-types`), so the Android native heap (scudo) does not quarantine or
fragment 10-40 MB of per-frame churn. AHB/GPU allocations are a separate
contract (`AHardwareBuffer`) and stay AHB.

## Implemented

| # | Site | Buffer | Size/frame | Before | After |
|---|------|--------|-----------|--------|-------|
| 1 | `anw/src/camera/mod.rs::copy_pixels` | packed RAW16 | 10.1 MB | heap `Vec<u16>` | `MmapVec<u16>` |
| 2 | `anw/src/camera/mod.rs::next_frame` (AHB skip-cpu frame) | zeroed RAW16 placeholder | 10.1 MB → 0 | heap `Vec<u16>` | no host mapping at all: `RawFrame.data` stays `MmapVec::empty()`; the binding capacity rides on `RawFrame::ahb_capacity_bytes` (see below) |
| 3 | `anw/src/proximity.rs::WarpStabilizer::grid` | `[1,H,W,2]` f32 | 40.2 MB | per-frame `Vec<f32>` from `compute_warp_grid` | `MmapVec<f32>` + `EisEngine::write_warp_grid` |
| 4 | `cam-burn/src/pipeline/exec.rs::frame_tensor` | 2 i32 Bayer planes | 20.1 MB transient (2592x1940) | two `Vec<i32>` + `extend` realloc | `MmapVec<i32>` → `bytes::Bytes::from_owner` → burn `Bytes::from_shared` → `TensorData::from_bytes` |
| 5 | `cam-burn/src/pipeline/exec.rs::warm_up` | zero RAW frame | 10.1 MB | `vec![0u8; w*h*2]` | `MmapVec<u8>` |
| 6 | `cam-burn/src/pipeline/decode.rs::rotate_frame` | rotated display planes | 5-15 MB | heap `to_vec` + transpose/flip `vec![]` | `MmapVec<T>` |
| 7 | `cam-burn/src/pipeline/decode.rs::decode_rgb` (no-rotation branches) | readback copy | 5-15 MB at preview sizes (up to 24.9 MB at 1080p f32) | `values.to_vec()` | borrows the readback slice (no copy) |
| 8 | `anw/src/pipeline_runner/worker.rs::with_synth_input` | synthetic RAW16 | 10.1 MB (debug path) | heap `Vec<u16>` | `MmapVec<u16>` |

`MmapVec<T>` is a typed anonymous `mmap` buffer: page-aligned, zero-filled on
creation, length rounded up to a multiple of 4096 (the kernel rounds up
further on larger-page devices). The element type is sealed to primitive
integers/floats (`cam_types::mmap_buffer::Pod`) so every bit pattern in the
mapping is valid and alignment never exceeds the page alignment. `ensure()`
reuses an existing mapping when it is large enough and maps the replacement
before dropping the old one, so a failed growth leaves the buffer intact;
`into_bytes()` hands the mapping to `bytes::Bytes` without copying so Burn can
keep zero-copy ownership of the staging bytes. Fresh mappings pay first-touch
page faults on the staging write — the accepted trade for returning the memory
to the kernel on drop instead of letting scudo quarantine it.

### AHB skip-cpu frame: no placeholder at all (row 2, resolved)

The AHB skip-cpu path used to allocate a zero-filled `MmapVec<u16>` placeholder
(~10.4 MB map + first-touch faults + munmap per frame) whose only real jobs
were carrying `capacity = frame.data.len() * 2` for the MNN `AhbBinding`
(`worker.rs`) and feeding `raw_stats`, which scanned 10 MB of zeros every AHB
frame. The placeholder is gone:

- `RawFrame` carries `ahb_capacity_bytes: usize` explicitly (set from the AHB
  descriptor's padded size on the skip-cpu path, from the packed host copy on
  the fallback path), and `RawFrame::data` stays `MmapVec::empty()` — zero
  allocation per AHB frame.
- `raw_stats(&frame.data)` is O(1) on the empty slice and returns the same
  no-data result (`min 0 / max 0 / mean 0.0`) the zeros produced after a full
  scan; the periodic status line is unchanged. Nothing else consumes host raw
  stats on the AHB path — the 3A controller runs inside the engines on the real
  pixels.
- The worker fails a frame that is AHB-backed with no host copy *and* no AHB
  input path instead of feeding an engine zeros or a stale input slot (only
  reachable on debug configurations such as `RAW_AHB_SKIP_CPU` with a
  host-upload engine; the production Burn path always binds the AHB).
- `dump_raw_frame` skips (with a warning) instead of writing a 10 MB file of
  zeros, and the `show_raw` grayscale view clamps its iteration to the frame
  geometry — the placeholder's padded length could once index past the
  `w*h`-sized display buffer.

## AHB / GPU buffers — unchanged (kept AHB)

- `anw/src/ahb_output.rs::AhbOutputSlot` — `AHardwareBuffer_allocate` + lock map.
- `anw/src/ahb_input.rs::AhbInputSlot` — pooled `AHardwareBuffer`.
- Camera `AhbRef` / `AImage` AHB zero-copy input.
- `anw/src/wgpu_ahb.rs` imported AHB, `wgpu_input.rs` / `wgpu_pack.rs` GPU buffers.
- Presenter swapchain / surface buffers (wgpu).

## Already off the heap

- Generated model weights: `include_bytes!` `.rodata` (and `burn-runtime-graph`
  is now the default).
- Runtime graph ONNX bytes: composed in memory at launch (small; the committed
  `.bpk` weight packs are 256 B - 1.3 KB). The lowered IR is cached once per
  process and the session uploads initializer handles once.
- Runtime model payload (when installed): sealed memfd mapped read-only
  (`model_source.rs`), handed to Burn via `bytes::Bytes::from_owner` (zero copy).

## TODO (found during the audit)

Ordered roughly by per-frame memory impact at 2592x1940 RAW16 / 1296x970
PackedRgb display:

- **Per-frame LSC/vignetting gain map (largest remaining Burn churn):**
  `cam-rust/cam-burn/src/pipeline/runtime.rs:277-289` rebuilds the
  `[1,4,970,1296]` f32 map (20.1 MB) on every frame via `vec![1.0; ...]` or
  `VignettingBlock::gain_map_channels(...)` (only HEAVY/FUSED declare the map;
  LITE/MED never bind it). `spec.rs:132` then copies it into the per-frame
  `Inputs` clone (`values.to_vec()`), and the forward path copies it again:
  `runtime.rs:27` (`f32`/`TensorData` clone) for generated models or
  `runtime_graph.rs:353` (`spec_data` clone, re-uploaded every frame by
  `RuntimeSession::run`) on the default runtime-graph path. The persistent
  `self.inputs.clone()` (`exec.rs:193`) is *not* an extra copy — the
  canonical spec holds a 16 KB 32x32 zero default (`canonical_blocks` is built
  at 64x64; the device chain only reaches the lowered IR shapes).
  Target design (per direction): generate the map **inside the graph** from
  lens-character metadata (per-frame scalar `lsc_strength`; falloff/center
  baked as constants) over constant coordinate grids, so no 20 MB tensor is
  built or uploaded per frame; an interim host-side cache keyed by
  `(name, gain_h, gain_w, channels, quantized strength)` with a cached device
  tensor (Burn `Tensor` clone is an Arc bump on wgpu) is the fallback.
- `IspFrame.data: Vec<u8>` forces a final heap output Vec on the host path
  (AHB output path already writes straight into the locked AHB). Production
  `PackedRgb` with no mapped output buffer allocates 5.03 MB at
  `decode.rs:167` (`flat_map(...).collect()`). A shared / mmap-backable frame
  bytes type would remove the last per-frame heap buffer.
- `decode_rgb` host f32->u8 arm (`decode.rs:318-326`) allocates three heap
  `Vec<u8>` planes (`quantize` closure, 1.26 MB x 3) and `pack_u8`
  (`decode.rs:421`) returns a heap `Vec<u8>` (5.03 MB PackedRgb / 3.77 MB RGB).
  The `quantize_on_gpu` branch (`decode.rs:177-240`) already borrows slices and
  allocates no planes; on wgpu `quantize_on_gpu` is false (`engine.rs:169-174`).
  `PackedRgb` is dead in both branches after the `:143-169` fast path returns.
- `decode_rgb` float formats (`decode.rs:273-310`) allocate
  `IspFrame.float_data: Option<Vec<f32>>` (15.1-20.1 MB) plus packed byte Vecs
  (15.1-20.1 MB); not the preview format, but still per-frame on that API.
- `rotate_frame` allocates up to three anonymous mappings per frame (the
  initial `from_slice` plus up to two intermediates for Transpose/VFlip;
  `decode.rs:48,56,77`). Now off-heap, but fusing rotation into the pack loop
  would remove them.
- Host presenter repaint (`anw/src/app/preview.rs:723`) clones the whole last
  host frame (`fallback = data.clone()`, 5.03 MB) on every idle repaint; the
  AHB display path returns before this at `preview.rs:710`, so it only bites
  the wgpu-surface/host path. Borrow or move the last frame instead.
- MNN staged output still copies host bytes when the output home is not AHB:
  `cam-isp/src/mnnengine/staged.rs:915` (`raw.to_vec()`) and `:931`
  (`buf_bytes.to_vec()`), 5.03 MB/frame BGRA.
- Debug `raw_to_grayscale_bgra` (`anw/src/app/mod.rs:147`) allocates its
  full-resolution BGRA `Vec<u8>` (20.1 MB at 2592x1940).
- `spec_data` (`runtime_graph.rs:348-370`) clones every bound input per frame,
  including the LSC map above; the 256-f32 tone-curve clone is
  `isp_params.tone.clone()` in `exec.rs:680`, not `spec_data`.
- Color: Burn preview output is not a real frame and saturates green/blue
  after AE settles — tracked in `.agent/briefs/burn-color-investigation.md`
  (neural WB/CCT prior and AE histogram latch are the open questions).
