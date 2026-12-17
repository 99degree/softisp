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
| 2 | `anw/src/camera/mod.rs::next_frame` (AHB skip-cpu placeholder) | zeroed RAW16 | 10.1 MB | heap `Vec<u16>` | `MmapVec<u16>` |
| 3 | `anw/src/proximity.rs::WarpStabilizer::grid` | `[1,H,W,2]` f32 | 40.2 MB | per-frame `Vec<f32>` from `compute_warp_grid` | `MmapVec<f32>` + `EisEngine::write_warp_grid` |
| 4 | `cam-burn/src/pipeline/exec.rs::frame_tensor` | 2 i32 Bayer planes | ~40 MB transient | two `Vec<i32>` + `extend` realloc | `MmapVec<i32>` → `bytes::Bytes::from_owner` → burn `Bytes::from_shared` → `TensorData::from_bytes` |
| 5 | `cam-burn/src/pipeline/exec.rs::warm_up` | zero RAW frame | 10.1 MB | `vec![0u8; w*h*2]` | `MmapVec<u8>` |
| 6 | `cam-burn/src/pipeline/decode.rs::rotate_frame` | rotated display planes | 5-15 MB | heap `to_vec` + transpose/flip `vec![]` | `MmapVec<T>` |
| 7 | `cam-burn/src/pipeline/decode.rs::decode_rgb` (no-rotation branches) | readback copy | 1.3-24.9 MB | `values.to_vec()` | borrows the readback slice (no copy) |
| 8 | `anw/src/pipeline_runner/worker.rs::with_synth_input` | synthetic RAW16 | 10.1 MB (debug path) | heap `Vec<u16>` | `MmapVec<u16>` |

`MmapVec<T>` is a typed anonymous `mmap` buffer (page-aligned, zero-filled,
page-rounded). `ensure()` reuses an existing mapping when it is large enough,
and `into_bytes()` hands the mapping to `bytes::Bytes` without copying so Burn
can keep zero-copy ownership of the staging bytes.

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

- Camera AHB skip-cpu placeholder: it exists only to carry
  `capacity = frame.data.len() * 2` (worker.rs) and is read by `raw_stats`
  (`worker.rs:529`), which scans 10 MB of zeros every AHB frame. Record the
  AHB byte capacity separately and skip host stats when `ahb.is_some()`.
- `decode_rgb`: the quantized-u8 branch still collects three heap `Vec<u8>`
  planes (`quantize` closure) and `pack_u8` returns a heap `Vec<u8>`. The
  `PackedRgb` fast path returns before the `quantize_on_gpu` u8 branch, so
  `PackedRgb` in that branch is dead.
- `IspFrame.data: Vec<u8>` forces a final heap output Vec on the host path
  (AHB output path already writes straight into the locked AHB). A shared /
  mmap-backable frame bytes type would remove the last per-frame heap buffer.
- Float output formats still allocate `IspFrame.float_data: Option<Vec<f32>>`
  plus float byte Vecs.
- `rotate_frame` allocates up to three intermediate plane buffers per frame
  (now anonymous mappings, still 3 mappings); fusing rotation into the pack
  loop would remove them.
- Debug `raw_to_grayscale_bgra` still allocates its BGRA `Vec<u8>`.
- Per-frame `spec_data` clones small input vectors (`RuntimeContext` tone curve
  256 f32 and block-bound specs); lower priority.
- Color: Burn preview output is not a real frame and saturates green/blue
  after AE settles — tracked in `.agent/briefs/burn-color-investigation.md`
  (neural WB/CCT prior and AE histogram latch are the open questions).
