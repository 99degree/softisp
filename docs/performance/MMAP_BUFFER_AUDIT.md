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
| 9 | `cam-isp/src/blocks/vignetting.rs` (Primitive form) + `cam-burn/src/pipeline/runtime.rs:272-285` | LSC/vignetting gain map | 20.1 MB → 4 B/frame | host-built `[1,4,gain_h,gain_w]` f32 map every frame: 1.26M×(sqrt+powf) build + 2 host copies + 20.1 MB upload | the graph computes the map in-graph from the 4-byte `lsc_strength` scalar over ~9 KB session initializers; the host build survives only on the generated-model path (`runtime.rs:287-310`) |
| 10 | `cam-burn/src/pipeline/decode.rs:318-352` (host f32→u8 arm) | quantize planes | 3.77 MB/frame | three heap `Vec<u8>` planes (1.26 MB x 3) | one `MmapVec<u8>` (three plane slices); the packed output Vec stays on the heap (IspFrame.data item) |
| 11 | `anw/src/app/preview.rs::repaint_last` (:709-738) | last host frame | 5.03 MB/repaint | `data.clone()` of the whole host frame on every idle repaint | present in place from the `self.last_frame` borrow — no clone |
| 12 | `cam-isp/src/mnnengine/staged.rs:923-963` | staged output (CallerBuffer home) | 5.03 MB/frame | copy of the caller's host buffer into a fresh Vec every frame | `frame.data` stays empty; the frame references the caller buffer via `external_data`; diagnostics sample a borrowed `out_probe` view |
| 13 | `cam-isp/src/mnnengine/staged.rs:143-147,217-228` (+ `mnnengine/mod.rs:977`) | MNN vignetting gain map tensor | 0 steady-state (rebuild on demand) | applied LSC strength frozen at the last resize — stale until the next geometry change | per-session quantized-strength bucket: steady 3A costs one scalar compare per frame; a real lens-shading change rebuilds + re-uploads the map |
| 14 | `cam-isp/src/mnnengine/staged.rs:1201-1209` + `cam-isp/src/stats.rs:97` | 16-bin histogram readback | 64 B/frame | raw absolute per-bin counts fed to `update_histogram` (any pixel in the top luma bin latched `highlight_ratio` toward 1.0) | `normalize_histogram_counts()` scales the bins to fractions (sum ≈ 1.0; zero-sum stays zero) before the AE update |
| 15 | `cam-isp/src/mnnengine/staged.rs:929-972` (PoolBuffer arms) + `:1088-1105` (frame build) | MNN staged PoolBuffer output | 5.03 MB/frame @1080p BGRA | pool bytes copied into a heap `Vec` (wide `to_vec`; narrow `f32_to_u8` Vec) + an `IspFrame::new` zero-fill (w·h·4) discarded at assignment | mapping-backed `FrameBytes` (wide `MmapVec::from_slice`, narrow `MmapVec::zeroed(valid_bytes/4)` + `f32_to_u8_into`); frame built via `new_external`, `data_out` assigned once — pages return to the kernel on drop |
| 16 | `cam-burn/src/pipeline/decode.rs:108-118` (PackedRgb fast path) + `:392-404` (`pack_u8_mapped`) + `pipeline/runtime.rs:63-71` (`PipelineOutput.data`) | Burn decode output | ~5-8 MB/frame @1080p | heap `Vec` (`flat_map().collect()`; `pack_u8`) | mapping-backed `FrameBytes` (pre-sized `MmapVec::zeroed` + one write pass); `PipelineOutput.data` carries it into `IspFrame.data` with no copy (`cam-burn/src/engine.rs:877-885`) |

Rows 9-14 landed 2026-12-17 (batch 2): in-graph LSC `98652548` + `940f46ce`
+ `211b2241` (with the `ac026aba` fold workaround), decode planes `eba1aa88`,
repaint clone `e631a94a`, MNN CallerBuffer copy removal `7be4a4a8`, MNN LSC
staleness fix `95d39ba0`, MNN histogram normalization `3a0f1fe4`.
Rows 15-16 (FrameBytes phases 3-4, the zero-copy producers) landed on master:
`dc69e119` (phase 3 — MNN staged `PoolBuffer` arms) + `dde042d1` (phase 4 — Burn
decode + `PipelineOutput.data`), on top of the phase-2 landing `aa5dbb12`.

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

### In-graph LSC gain map: the 20 MB per-frame map is gone on the default path (row 9, resolved)

The runtime-graph path no longer builds, copies, or uploads the
`[1,4,gain_h,gain_w]` f32 LSC/vignetting map (20.1 MB/frame at 2592x1940).
`VignettingBlock` emits the map computation as ONNX nodes in
`BlockOpsetMode::Primitive` (`cam-isp/src/blocks/vignetting.rs:208`, gate;
`:338` nodes, `:363` initializers): a six-node `Add/Mul/Sub/Max/Div/Mul`
subgraph over thin 1-D grid initializers (~9 KB at 2592x1940, uploaded once
per session — `runtime_graph.rs:925-932`), driven by the per-frame 4-byte
`lsc_strength` scalar (`runtime.rs:272-285`; the `<= 0.001 → 0.0` threshold
keeps strength 0 a bit-exact identity frame). `apply_runtime_inputs` takes a
`runtime_graph` flag (`exec.rs:194-200`): the host map build survives only
for the generated models. Landed as `98652548` (isp emission) + `940f46ce`
(burn binding/skip) + `211b2241` (lowering spike test), with `ac026aba` as
the required workaround: onnx-ir 0.22's constant folder materialises a
folded binary result with the broadcast output shape but the shorter
operand's element count, which panics on the thin-grid `Add(grid_x2,
grid_y2)` — the composed graph parses with `simplify(false)`
(`runtime_graph.rs:905`). Design + cost table:
`docs/isp/20261217-lsc-ingraph-gain-map-design.md`.

Residual host-map paths, unchanged by design:

- The generated-model path (`PipelineModel::Generated`, not the default)
  still builds the host map per frame (`runtime.rs:287-310`); the in-graph
  form cannot live in the committed resolution-agnostic generated models (the
  baked grids cannot broadcast at other resolutions).
- MNN keeps the legacy `Mul(frame, gain_map)` extra-input form; `95d39ba0`
  fixed its staleness quirk (row 13): the map now rebuilds when the
  controller's quantised strength bucket changes, not only on geometry
  resize, so steady-state 3A pays one scalar compare per frame and a real
  lens-shading change pays one rebuild + re-upload.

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

- `IspFrame.data` is `FrameBytes` (phase 2, `aa5dbb12`); the host-path output
  bytes were the last heap holdouts — production `PackedRgb` with no mapped
  output buffer allocated 5.03 MB (`flat_map(...).collect()`), `pack_u8` and
  the MNN `PoolBuffer` arm added the other per-frame host Vecs, and
  `IspFrame::new` zero-filled a frame buffer the staged path immediately
  overwrote. The migration to a shared / mmap-backable frame-bytes type is
  underway — phase tracker:
  1. **Phase 1 (type) — landed** (`ded9712d`): `FrameBytes` in
     `cam-rust/cam-types/src/frame_bytes.rs` — a `bytes::Bytes` over an
     `MmapVec<u8>` owner; `Clone` is a refcount bump (the repaint clone
     becomes free), no `DerefMut` (aliasing writes through a clone are compile
     errors), `into_vec()` escape hatch for binder boundaries.
  2. **Phase 2 (workspace migration) — landed** (`aa5dbb12`):
     `IspFrame.data: FrameBytes`; producers keep the heap path via
     `FrameBytes::from(vec)`; owned-`Vec` boundaries use `into_vec()`; anw
     `Done.data` stays `Vec<u8>` until phase 6.
  3. **Phases 3-4 (zero-copy producers) — landed** (`dc69e119` + `dde042d1`):
     staged.rs `PoolBuffer` arms → mapping-backed bytes + `new_external` frame
     construction (row 15); cam-burn PackedRgb fast path/`pack_u8_mapped` +
     `PipelineOutput.data` → mapping-backed `FrameBytes` (row 16);
     `f32_to_u8_into` single-sources the clamp-then-truncate math in
     `cam-engine-common` (`display.rs:170`).
  4. **Phases 5-6 — landed**: cam-tract/cam-binder adapters landed in phase 2 as
     heap-path producers (frame_bytes.rs; `aa5dbb12`); anw `Done.data`/`LastFrame`
     carry `FrameBytes` with no `into_vec()` copy in the worker arms
     (`9ead67ee` + bgra-mmap `799cf40f`). Full plan in
     `docs/isp/20261217-frame-bytes-design.md` and
     `docs/isp/20261217-frame-bytes-phases-3-4.md`.
- `decode_rgb` host f32->u8 arm — resolved: the three quantize planes moved
  into one `MmapVec<u8>` (row 10, `eba1aa88`), and the packed output is
  mapping-backed too (row 16, phase 4 `dde042d1`: `pack_u8_mapped` at
  `decode.rs:392-404` replaces the heap `pack_u8`; the PackedRgb fast path at
  `decode.rs:108-118` writes into a pre-sized mapping). The `quantize_on_gpu`
  branch already borrows slices and allocates no planes; on wgpu
  `quantize_on_gpu` is false (`cam-burn/src/engine.rs:163-173`). `PackedRgb`
  is dead in both u8 branches after the fast path returns.
- `decode_rgb` float formats (`decode.rs:224-271`) allocate
  `IspFrame.float_data: Option<Vec<f32>>` (`frame.rs:151`; 15.1-20.1 MB) plus
  byte buffers (15.1-20.1 MB) that stay on the heap — phase 4 carries them as
  heap-backed `FrameBytes::from(vec)` (diagnostic-only formats, minimal
  option). Not the preview format, but still per-frame on that API. The
  FrameBytes migration plan keeps `float_data` as `Vec<f32>` (non-production
  format, heavy in-place mutation) — a candidate for the same newtype pattern
  later.
- `rotate_frame` allocates up to three anonymous mappings per frame (the
  initial `from_slice` plus up to two intermediates for Transpose/VFlip;
  `cam-engine-common/src/display.rs:61,69,90` via the `decode.rs:26-34`
  wrapper). Now off-heap, but fusing rotation into the pack loop would remove
  them.
- MNN staged output — resolved: the `CallerBuffer` copy is gone (row 12,
  `7be4a4a8` — `staged.rs:933-940` keeps `frame.data` empty and references
  the caller's buffer through `external_data`), and the `PoolBuffer` arms now
  produce mapping-backed `FrameBytes` (row 15, phase 3 `dc69e119`:
  `staged.rs:941-971` — narrow `MmapVec::zeroed` + `f32_to_u8_into`, wide
  `MmapVec::from_slice`; `staged.rs:1088-1105` builds the frame via
  `new_external`, so the discarded `IspFrame::new` zero-fill is gone).
- Debug `raw_to_grayscale_bgra` (`anw/src/app/mod.rs:127-169`) is
  mmap-backed (`MmapVec<u8>` + `FrameBytes::from_mmap`; `799cf40f`) — a 20.1 MB
  heap `Vec<u8>` per debug frame at 2592x1940 would churn the scudo quarantine;
  a failed mapping degrades to an empty frame with a warning. Debug-only path,
  never the production APK flow.
- `spec_data` (`runtime_graph.rs:348-384`) still clones every bound input per
  frame, but after the in-graph LSC landing (row 9) the largest bound input is
  the 27-f32 edge kernel — the 20.1 MB map no longer flows through here and
  the residual clones are small scalars. The 256-f32 tone-curve clone is
  `isp_params.tone.clone()` in `exec.rs:686`, not `spec_data`.
- Color: the Burn preview color-cast investigation
  (`.agent/briefs/burn-color-investigation.md`) landed its S1-S4 fixes on
  master — S1 histogram counts→fractions (`5a64a552`), S2 zone AWB guard
  (`93a53ebe`), S3 rolling-stats slot fill (`552111ec`), S4 parametric tone
  guard (`5df53ff8`) — plus follow-ups: honest zone decode + feed re-addition
  (`33497f47`, `e8186454`), MNN histogram normalization (`3a0f1fe4`), and the
  rectifier metadata/slot soak logging (`c0ea397e`). Remaining: the device
  soak per `docs/build/20261217-soak-checklist.md`; the brief graduates to
  `docs/` when the soak confirms.
