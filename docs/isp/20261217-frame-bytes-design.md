# IspFrame.data → mmap-backed frame bytes — design (2026-12-17)

Status: **LANDED** (2026-12-17). The migration is merged on master; this
brief graduated from `.agent/briefs/` per AGENTS.md §1.1 and remains as the
design/analysis record.

Line numbers quoted below are the pre-landing snapshot (master @ `acfb4a29`-era);
the code has moved since. Prereqs landed: staged-output (`fddff8c7` → main
`7be4a4a8`) and decode (`16cc4023` → main `eba1aa88`).

Landed commits: phase 1 `ded9712d` (`FrameBytes` newtype); phase 2 `3016d0e7`
(`IspFrame.data: FrameBytes`) + `14c77540`/`aa5dbb12` (probe-test + hal_bridge
adaptations) + `d14ca846` (roadmap conflict resolution) + `129c22d8`
(`FrameBytes::as_slice`); phase 3 `dc69e119` (MNN staged PoolBuffer output →
mapping-backed `FrameBytes` + `f32_to_u8_into` + `new_external` frame build);
phase 4 `dde042d1` (cam-burn decode → mapping-backed `FrameBytes`;
`PipelineOutput.data` carries it); phase 6 `9ead67ee` + bgra-mmap `799cf40f`
(anw `Done.data`/`LastFrame` carry `FrameBytes`; the show_raw `raw_to_grayscale_bgra`
is mmap-backed). Tract/binder adapters landed in phase 2 as heap-path producers
(`FrameBytes::from(vec)` / owned-`Vec` boundaries via `into_vec()`); the anw
`Done.data`/`LastFrame` boundary landed in phase 6.

## Verified landed (2026-12-17)

- **Phase 1 — `ded9712d`**: `FrameBytes` in `cam-rust/cam-types/src/frame_bytes.rs`
  — `bytes::Bytes` over an `MmapVec<u8>` owner (heap `Vec` for small frames/tests);
  `Clone` is a refcount bump (the repaint clone becomes free); no `DerefMut`
  (aliasing writes through a clone are compile errors); `into_vec()` escape
  hatch for binder/serialization boundaries.
- **Phase 2 — `3016d0e7` + `14c77540` + `aa5dbb12` + `d14ca846` + `129c22d8`**:
  `IspFrame.data: FrameBytes`; producers keep the heap path via
  `FrameBytes::from(vec)`; owned-`Vec` boundaries use `into_vec()`;
  `as_slice()` (`129c22d8`) keeps Vec-compatible read call sites compiling.
- **Phase 3 — `dc69e119`**: staged.rs PoolBuffer arms → wide `MmapVec::from_slice`
  + narrow `MmapVec::zeroed(valid_bytes / 4)` + `f32_to_u8_into` (shared
  single-source in cam-engine-common; `f32_to_u8` is now a thin wrapper); Ahb/
  CallerBuffer arms → `FrameBytes::default()` (external_data wiring and borrowed
  `out_probe` untouched); diagnostics unchanged via `Deref`; frame built via
  `IspFrame::new_external` — the discarded `IspFrame::new` zero-fill (~5 MB @1080p)
  is gone.
- **Phase 4 — `dde042d1`**: decode.rs PackedRgb fast path → pre-sized
  `MmapVec::zeroed` + word fill; `pack_u8` → `pack_u8_mapped` →
  `IspResult<FrameBytes>` (zeroed mapping + `pack_u8_into` + `from_mmap`);
  `DecodedDisplay`/`DecodedRgb`/`PipelineOutput.data` → `FrameBytes`; float
  diagnostic formats keep heap bytes (`FrameBytes::from(vec)`, the minimal option);
  engine.rs hands the bytes to `IspFrame.data` by direct move.
- **Phase 6 — `9ead67ee` + bgra-mmap `799cf40f`**: anw `Done.data` and `LastFrame`
  carry `FrameBytes`; the three worker output arms (direct_vulkan / MNN staged /
  generic engine) move `IspFrame.data` across the channel with no `into_vec()`
  copy; the restart test exercises the shallow `Clone`; `raw_to_grayscale_bgra`
  returns `MmapVec<u8>` (`FrameBytes::from_mmap`; mmap failure degrades to an
  empty frame with a warning).

Not landed / deliberately deferred: `float_data` stays `Vec<f32>` (non-production
format, heavy in-place mutation); pooling stays deferred (first-touch faults are
the accepted trade — measure RSS via the soak checklist); float formats' byte
buffers stay heap-backed by design (minimal option); no AHB/ExternalBuffer/wgpu/
direct_vulkan changes (Do-NOT list).

## Inventory (verified)

- Definition: `cam-rust/cam-isp/src/pipeline/types/frame.rs:135-168` —
  `data: Vec<u8>` (:137), `float_data: Option<Vec<f32>>` (:145),
  `external_data: Option<ExternalBuffer>` (:167). `IspFrame::new` (:216)
  allocates `vec![0u8; w*h*4]`; `new_external` leaves it empty.
- Host-Vec producers: MNN staged `staged.rs:903-933` (Ahb → empty/off-heap;
  CallerBuffer → `raw.to_vec()` :915 [removed by fddff8c7]; PoolBuffer →
  `buf_bytes.to_vec()` :931 = the final allocation); Burn decode
  (`pack_u8` :413-426, PackedRgb fast path :167, float formats :272-310);
  cam-tract `engine.rs:670-672`; CPU engine `cpu.rs:449-462`;
  postprocess `:504/:268-282/:352-365`; unified_pipeline `:321/:384/:491-504/:724-730`.
  Off-heap already: Burn caller-buffer arms + `external`, direct_vulkan
  `new_external`, MNN Ahb home.
- Wasted double allocation: `staged.rs:1045` `IspFrame::new` zeroes ~5 MB
  immediately overwritten at :1054/:1057 — fixed in phase 3 (frame built via
  `IspFrame::new_external`, `data_out` assigned once at assignment).
- Consumers: anw worker `worker.rs:886/:981` → `Done.data: Vec<u8>` →
  `preview.rs:548/:599` (`LastFrame = (Vec<u8>, …)`, `app/mod.rs:124`),
  `:723` repaint clone (sibling branch removes it); `worker.rs:918/1012`
  `Vec::new()` sentinels.
- `float_data` consumers: hdr.rs, unified_pipeline (in-place `*float_data =
  warped` :434), postprocess, benches, cam-burn pipeline/mod.rs.
  NOT the production preview format.
- In-place mutators of `data`: test code only (`pipeline_runner/mod.rs:528`
  `fill(0x7f)`, `staged.rs:1307` `fill(128)`); `hdr.rs:596-607` reassigns.
- Owned-Vec boundaries: cam-binder `isp_session.rs:162` moves into
  `IspFrameResult.output: Vec<u8>`; `image::RgbaImage::from_raw` callers.

## Options

- (a) `data: MmapVec<u8>` directly — poor ergonomics: `vec![]` literals
  break, `IspFrame::new` becomes fallible, no `Clone` (breaks repaint +
  derive), pooling not expressible. Rejected.
- (b) **`FrameBytes` newtype over `bytes::Bytes` owning an `MmapVec<u8>`**
  — `From<MmapVec<u8>>` (zero-copy via `into_bytes()`), `From<Vec<u8>>`
  (tests/small frames), `Deref<Target=[u8]>`, `Clone` = refcount bump
  (fixes the 5 MB repaint clone for free), `into_vec()` escape hatch for
  binder/serialization. Write-once semantics match reality (no production
  in-place mutation). RECOMMENDED.
- (c) bare `bytes::Bytes` — `Bytes::from(Vec)` keeps the heap; degenerates
  into (b) without the controlled surface. Weakest standalone.
- (d) Vec + pooled mmap arena — not expressible cleanly; `ensure()` already
  is the reuse mechanism; per-frame anonymous mmap is what avoids scudo
  quarantine. Rejected.
- `float_data` stays `Vec<f32>` in phase 1 (non-production format, heavy
  in-place mutation); phase-2 candidate with the same newtype pattern.

## Migration plan (order: cam-types → cam-isp → cam-burn/tract/binder → anw)

1. cam-types: `FrameBytes` beside `mmap_buffer.rs` (`zeroed`, `from_mmap`,
   `From<Vec<u8>>`, `Default`, `Deref`, `Clone`, `into_vec`, `filled` test
   helper) + hermetic unit tests (round-trip, clone-sharing ptr equality,
   empty Deref, into_vec copy). — **landed** `ded9712d` (+ `129c22d8` as_slice).
2. cam-isp frame.rs: `data: FrameBytes`; `IspFrame::new` uses
   `zeroed(...).expect(...)` (mmap failure ≈ OOM; document; optional
   `try_new`); mechanical `vec![…]` → `FrameBytes::from(vec![…])` at literal
   sites keeps tests hermetic. — **landed** `3016d0e7` + `14c77540` + `aa5dbb12` + `d14ca846`.
3. cam-isp staged.rs: PoolBuffer arm → `MmapVec::zeroed` + narrow/copy +
   `into_bytes()`; drop the :1045 double allocation. Coordinate with
   fddff8c7 (landed or absorb). — **landed** `dc69e119` (PoolBuffer wide arm
   from_slice / narrow arm `zeroed` + `f32_to_u8_into`; `new_external` frame build).
4. cam-burn: `pack_u8` → pre-sized `MmapVec` + `pack_u8_into` +
   `into_bytes()`; PackedRgb fast path → `MmapVec::zeroed` + word fill;
   `PipelineOutput.data`/`DecodedRgb` → `FrameBytes`; engine.rs move.
   — **landed** `dde042d1` (`pack_u8_mapped` → `IspResult<FrameBytes>`;
   `DecodedDisplay`/`DecodedRgb`/`PipelineOutput.data` → `FrameBytes`; direct
   move in engine.rs).
5. cam-tract (`From<Vec>`); cam-binder `isp_session.rs:162` →
   `frame.data.into_vec()`. — **landed** (phase 2): tract push-build keeps
   the heap path via `FrameBytes::from(vec)`; owned-Vec boundaries use `into_vec()`.
6. anw: `Done.data: FrameBytes`; `LastFrame` type; preview clone becomes an
   Arc bump (keep call, delete TODO); test `fill` sites → `into_vec()`/
   `filled`. — **landed** `9ead67ee` (+ bgra-mmap `799cf40f` for show_raw).
7. Docs: audit TODO → done; ROADMAP status. — **landed**:
   `docs/performance/MMAP_BUFFER_AUDIT.md` rows 15-16 + phase tracker;
   `docs/overview/ROADMAP.md` batch-2 block (`69d222f6`).

Each crate compiles at every step (`From<Vec<u8>>` makes cam-isp producer
migration incremental). Existing hermetic tests pass unchanged except struct
literal field types.

## Risks

- Clone semantics: `IspFrame: Clone` goes deep→shallow; no production code
  writes through a clone (audited); absence of `DerefMut` makes accidental
  aliasing writes compile errors — a feature.
- `IspFrame::new` panic surface on mmap failure (document, or `try_new`).
- First-touch faults vs scudo dirty-page reuse — accepted trade (producers
  write every byte; drop returns memory to the kernel). Defer pooling;
  measure RSS first.
- Legit heap producers (cam-tract push-build, CPU engine out_bytes) →
  `From<Vec>` once.

## Do NOT touch

AHB slots (`ahb_output.rs`, `ahb_input.rs`), MNN `OutputHome::Ahb`, Burn
`external`/`ExternalBuffer` contract (`frame.rs:167-187`), `direct_vulkan`
external path, wgpu paths (`wgpu_ahb.rs`, `wgpu_input.rs`, `wgpu_pack.rs`,
presenter surface), camera `RawFrame` (already `MmapVec<u16>`), `float_data`.
