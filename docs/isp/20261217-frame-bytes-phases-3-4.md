# FrameBytes phases 3–4 — detailed design (2026-12-17)

Status: **LANDED** (2026-12-17). Phase 3 = `dc69e119`, phase 4 = `dde042d1`;
both landed on master and are recorded in `docs/performance/MMAP_BUFFER_AUDIT.md`
rows 15-16 and the `docs/overview/ROADMAP.md` batch-2 block (`69d222f6`). This
brief graduated from `.agent/briefs/` per AGENTS.md §1.1 and remains as the
detailed design/analysis record.

Phases 3–4 waited on `agent-frame-bytes-2` (`3425dded` + `0ab6a5e1`, landed as
`3016d0e7` + `14c77540`) and then landed on top of the phase-2 landing. Refs:
**M** = master @ acfb4a29-era, **B** = frame-bytes-2 tip (pre-landing snapshot;
line numbers below are that snapshot — the code has moved since).

## Verified landed (2026-12-17)

- **Phase 3 — `dc69e119`** (MNN staged output, `staged.rs`): `data_out` match
  became `FrameBytes`. PoolBuffer wide arm → `MmapVec::<u8>::from_slice(buf_bytes)`
  (one copy, same byte count as the old `to_vec`; pages return to the kernel on
  drop); narrow arm → `MmapVec::<u8>::zeroed(valid_bytes / 4)` +
  `f32_to_u8_into(buf_bytes, map.as_mut_slice())` (cam-engine-common; `f32_to_u8`
  is now a thin wrapper) + `FrameBytes::from_mmap`; Ahb/CallerBuffer arms →
  `FrameBytes::default()` (external_data wiring and borrowed `out_probe`
  untouched); diagnostics unchanged via `Deref` (`data_out[..]`/`.len()`/
  `.iter()`); frame.data assignments drop the redundant wrappers. The
  host-output frame is built via `IspFrame::new_external(ow, oh, Rgba8888)`
  (empty `FrameBytes::default`) with `data_out` assigned once at assignment —
  the discarded `IspFrame::new` zero-fill (~5 MB @1080p / ~33 MB @4K per frame)
  is gone.
- **Phase 4 — `dde042d1`** (cam-burn decode): `DecodedDisplay`/`DecodedRgb`
  (:15/:20) first element → `FrameBytes`; `PipelineOutput.data`
  (`pipeline/runtime.rs`) → `FrameBytes`. PackedRgb fast path → pre-sized
  `MmapVec::<u8>::zeroed(values.len()*4)` + one write pass
  (`as_chunks_mut::<4>().0.iter_mut().zip(values).for_each(|(c,w)| *c = w.to_le_bytes())`)
  + `FrameBytes::from_mmap` (caller-buffer arm stays borrowed
  `FrameBytes::default()`). `pack_u8` → `pack_u8_mapped(...) -> IspResult<FrameBytes>`
  (zeroed mapping + `pack_u8_into(..., map.as_mut_slice())` + `from_mmap`;
  `pack_u8_into` unchanged for the caller-buffer use) — shared by the GPU-quantize
  and f32 paths so both stay byte-identical. Float formats keep their heap byte
  buffers (`FrameBytes::from(vec)` per arm, the minimal option); `floats` stays
  `Vec<f32>`. `engine.rs` hands the bytes to `IspFrame.data` by direct move;
  `exec.rs` and `pipeline/mod.rs` test sites are type-adapters only.
- **Follow-on (phase 6, landed after)** — `9ead67ee` + bgra-mmap `799cf40f`:
  the anw boundary widened `Done.data`/`LastFrame` to `FrameBytes`, and the
  show_raw `raw_to_grayscale_bgra` became `MmapVec<u8>` (`FrameBytes::from_mmap`).
- **Device-soak checklist**: still open (VmRSS vs the 217284 kB baseline) — the
  landing does not claim the soak result; the checklist's FrameBytes follow-up
  note is updated by the soak review.

## Phase 3 — MNN staged output (`cam-isp/src/mnnengine/staged.rs`)

### 3.1 `data_out` match (M :923–955 / B :924–956), type becomes `FrameBytes`
- **PoolBuffer non-narrow** (B :945–956, `buf_bytes.to_vec()` at B :956):
  `MmapVec::<u8>::from_slice(buf_bytes).map_err(|e| IspError::Memory(format!("pool output mmap failed: {e}")))`
  → `.map(FrameBytes::from_mmap)`. One copy (same count as `to_vec`), pages
  return to kernel on drop. `IspError::Memory` exists (cam-isp error.rs:37–38);
  enclosing fns return `IspResult` (`process_staged` B :341, `process` B :1322)
  so `?` works.
- **PoolBuffer narrow** (B :938–944, `Self::f32_to_u8(buf_bytes)` → heap Vec):
  add `f32_to_u8_into(raw: &[u8], out: &mut [u8])` in
  `cam-engine-common/src/display.rs` (shared math single-sourced; `f32_to_u8`
  becomes a wrapper). Call site: `MmapVec::<u8>::zeroed(valid_bytes / 4)` +
  `map_err(Memory)?` + `f32_to_u8_into(buf_bytes, map.as_mut_slice())` +
  `FrameBytes::from_mmap(map)`.
- **Ahb / CallerBuffer arms** (B :927–936): stay structurally as-is, become
  `FrameBytes::default()`; `external_data` wiring (B :1080–1085) and borrowed
  `out_probe` (B :960–964) untouched.
- Diagnostics `data_out[..]`/`.len()`/`.iter()` (B :961, :1003–1011) work via
  `Deref<Target=[u8]>` — no edit. Assignments B :1086/:1089 drop the
  `FrameBytes::from(...)` wrapper → `frame.data = data_out`.

### 3.2 Double allocation (B :1074–1078; `IspFrame::new` zeroes w·h·4 ≈ 5 MB
@1080p / 33 MB @4K, overwritten at B :1089)
Verified no read of `frame.data` between construction and assignment — only
`frame.external_data` is written (B :1080–1085). Fix: else-branch
(non-zero_copy) constructs via `IspFrame::new_external(ow, oh, Rgba8888)`
(empty `FrameBytes::default`, frame.rs B :250–260), assign `data_out` once at
B :1089. No new API.

## Phase 4 — cam-burn decode (`cam-rust/cam-burn/src/pipeline/decode.rs`, master state)

Old refs → current master: PackedRgb collect **:107**, GPU-quantize
`pack_u8` **:166–177**, f32-arm `pack_u8` **:285–291**, float formats
**:210–249**.

1. **Types:** `DecodedDisplay`/`DecodedRgb` (:15/:20) first element →
   `FrameBytes`; `PipelineOutput.data` (`pipeline/runtime.rs:63`) → `FrameBytes`.
2. **PackedRgb fast path (:107):** `flat_map().collect()` →
   `MmapVec::<u8>::zeroed(values.len()*4)` + `map_err(IspError::Memory)?` +
   `as_mut_slice().as_chunks_mut::<4>().0.iter_mut().zip(values).for_each(|(c,w)| *c = w.to_le_bytes())`
   + `FrameBytes::from_mmap`. Caller-buffer arm (:98–105) stays borrowed
   (`FrameBytes::default()`).
3. **`pack_u8` (:370–383)** → `pack_u8_mapped(...) -> IspResult<FrameBytes>`:
   `MmapVec::zeroed(packed_u8_len(...))` + `pack_u8_into(..., map.as_mut_slice())`
   + `from_mmap`; `pack_u8_into` (:315) unchanged (caller-buffer use). Both
   call sites (:169, :290) gain `?` + `FrameBytes::default()` for the
   `written.is_some()` branch; delete old `pack_u8` (clippy `-D warnings`),
   update the stale comment at :288–289.
4. **Float formats (:210–249):** `floats: Option<Vec<f32>>` stays `Vec`
   (phase-2 candidate; unified_pipeline mutates in place). Bytes part: minimal
   option `FrameBytes::from(vec)` per arm (heap, diagnostic-only formats);
   optional full migration (FloatRgb `values.len()*4`; FloatBgra `plane*16`;
   Float16* `plane*8`) — recommend minimal for phase 4.
5. **Consumers:** `exec.rs:899–905` type flows (no edit); `exec.rs:867–889`
   external match uses `data.len()/as_ptr()/is_empty()` — all Deref, no edit.
   `engine.rs:876–881` (M) / ~:840–847 (B): phase-2's `FrameBytes::from(output.data)`
   becomes a direct move; `FrameBytes::default()` for external. engine.rs
   tests :1273/:1370/:1390 fine via Deref. **anw:** `Done.data` stays `Vec<u8>`
   (phase 6); `worker.rs:947/:1042` into_vec boundaries untouched until then.
   — Note: `Done.data`/`LastFrame` were widened to `FrameBytes` in phase 6
   (`9ead67ee`) after phase 4 landed; the worker boundaries moved to direct
   moves with no `into_vec()` copy in the same commit.

## Commits (each compiles + scoped tests)

- **A (phase 3):** `feat(isp): MNN staged PoolBuffer output becomes
  mapping-backed FrameBytes` — staged.rs arms + double-alloc removal +
  `f32_to_u8_into` in cam-engine-common. Gate: `cargo test -p cam-isp --lib
  --features rectifier`, mnn-feature tests where libs exist. — **landed** `dc69e119`.
- **B (phase 4):** `feat(burn): decode output bytes become mapping-backed
  FrameBytes` — decode.rs + runtime.rs + engine.rs + pipeline/mod.rs
  test type-adapters. Gate: `cargo test -p cam-burn`,
  `cargo test -p cam-engine-common --lib`. — **landed** `dde042d1`.

## Test strategy

- Decode parity green: `pipeline/mod.rs:519` (`packed_display_word_is_bgra`),
  `:536` (rotation permutation), `:558` (`decodes_every_output_format`).
  Edits are type adapters only (`FrameBytes::from(vec![..])` or compare
  `bytes.as_ref()`; indexing/len/is_empty via Deref).
- MNN black-frame: `tests/probe_black_frame.rs` (FrameBytes-adapted by
  `0ab6a5e1`); staged diagnostics unchanged via Deref. Non-mnn stub
  (B :1341–1342) stays `FrameBytes::from(vec![128..])`.
- MmapVec failure paths: not naturally triggerable (≈OOM); no new failure
  tests — one `map_err(IspError::Memory)` per site, log-visible.

## Coordination risks

- frame-bytes-2 (`3425dded` + `0ab6a5e1`, landed as `3016d0e7` + `14c77540`)
  owned staged.rs + probe tests + cam-core fixes; phases 3–4 waited for its
  landing, then landed on top of the phase-2 landing. Master had moved
  f3f502de..19c81bb8 (cam-tract + docs — no conflict expected with
  staged.rs/decode.rs).
- `cam-engine-common/src/display.rs` gained `f32_to_u8_into` — no other
  worktree owned it (frame-bytes-2 diff didn't touch it).
- Shared target (§1.10): serialized jobs; touch + clean -p per verify.
- Do NOT widen `Done.data`/`LastFrame` (phase 6); no AHB slots,
  ExternalBuffer contract, or `float_data` changes. — Landed phases 3–4 did
  not widen `Done.data`/`LastFrame`; that landed later in phase 6 (`9ead67ee`).

## Device-soak additions (checklist §4)

After phases 3+4 soak: VmRSS vs the 217284 kB baseline should grow FLATTER
by removing per-frame heap churn — MNN PoolBuffer `to_vec` (~5 MB@1080p) +
discarded `IspFrame::new` zeroing (~5 MB) + Burn pack_u8/PackedRgb host Vecs
(~8 MB@1080p); anonymous mappings return pages on drop instead of feeding
scudo quarantine. Assert: no `memory error:`/`mmap failed` log lines; MNN
black-frame warnings unchanged; Burn orientation/rotation unaffected (phase
4 does not touch the rotate path). Update the checklist's FrameBytes follow-up
note as phases land; graduate this brief to `docs/isp/` with the landing —
both done (this brief is the gradation target; the soak checklist follow-up
note is still open).
