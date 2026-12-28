# Burn display stride/padding shear fix (2026-12-28)

Fix `7d17d219` ("fix(burn): write host-decode output tight when there is no AHB
window"). After the rotate fix (`c1727882`) made the Burn preview upright, the
frame was **sheared/blocky — rows misaligned**. The user reported it as a
"stride/padding mismatch." It was: the engine wrote the host-decode buffer at
the AHB's gralloc pitch, but the presenter read it tight.

## 1. Symptom

Device (Burn `burn_wgpu`, FUSED, IR-IR runtime graph, host-decode
`gpu_display=0`), log session 13:01 UTC:

- `output extent 970x1296` · `output AHB 970x1296 rows padded to 5120B by gralloc (content 3880B/row)` · `Burn output AHB image render on` · every frame `decode_host_ms=21-26ms`, `gpu_display=0`.
- The presented frame is sheared row by row.

## 2. Root cause — write pitch ≠ read pitch on the host-decode path

The device runs the **host-decode** path and presents **`done.data` (host
bytes), `done.ahb = None`**:

- The worker leases the image slot and opens the GPU window, setting
  `params.output_ahb = Some(binding)` (`row_stride = 5120`, gralloc-padded) and
  `params.output_buffer = None` (`worker.rs:1641-1644`).
- But the FUSED runtime graph emits packed **Words**, and the engine's AHB
  image path (`exec.rs:1315-1320`) and stage path (`exec.rs:1379-1386`) both
  require `words.is_none()` (float Planes) → **both skipped** → the host branch
  runs `decode_packed_words(words, rotate_mode, output_slice, row_stride)`
  (`exec.rs:1450`).
- `output_slice = params.output_buffer = None` (`exec.rs:1266`), so
  `write_bgra_words` allocates an **owned `MmapVec`** (`decode.rs:272-275`).
- Pre-fix, `row_stride` was the AHB pitch whenever `output_ahb` was `Some`:
  `ahb_stride = output_ahb.row_stride = 5120` (`exec.rs:1425`), so
  `stride = row_stride.max(row_bytes=3880) = 5120` (`decode.rs:258`) — the owned
  host mmap was written at the **AHB's gralloc pitch (5120 B/row)**.
- That mmap travels as `IspFrame.data` (`engine.rs:1129-1135`,
  `external_data=None`), the worker sets `done.ahb = None`
  (`worker.rs:2061-2084`), and the presenter treats it as a **host source →
  `src_stride = None` → tight** (`preview.rs:707-710` → `present.rs` →
  `present_with_order_strided(bytes, 970, 1296, 970*4=3880, ...)`,
  `presentation.rs:319-326`).

**5120 written vs 3880 read → 1240 B/row (310 px) shear.** The AHB binding's
stride was applied to a buffer that is *not* the AHB. The AHB pitch is only
authoritative when the decode writes *into the AHB window* (`output_buffer`);
with `output_buffer = None` the decode owns a host mapping consumed tight.

## 3. Pre-existing, not a rotate-fix regression

The stride selection was introduced by `42956d6c` ("make the packed display
reachable"), which predates `c1727882`; `c1727882`'s diff touches only
`rotate_mode` (+ its test). The pre-fix session in the same log (06:17 UTC:
`output extent 1296x970`, `rows padded to 5376B … content 5184B/row`,
`image render on`, `decode_host_ms>0`) had the **same** bug — wrote 5376, read
5184 → a **192 B/row** shear — masked by the wrong-orientation artifact.
`c1727882` changed the width 1296→970 (pitch 5376→5120, tight 5184→3880),
raising the shear to 1240 B/row *and* making the frame upright, so the latent
shear became the dominant visible artifact. The rotate fix was correct; it
merely uncovered this.

## 4. Fix

Gate the AHB pitch on the decode actually writing into the caller's AHB window
(`exec.rs`, one hunk):

```rust
let ahb_stride = if output_slice.is_some() {
    params.output_ahb.map_or(0, |ahb| ahb.row_stride as usize)
} else {
    0
};
let row_stride = if ahb_stride == 0 { self.display_stride } else { ahb_stride };
```

- **Device path** (`output_buffer=None` → `output_slice=None`): `ahb_stride=0`
  → `row_stride = display_stride = 0` (push_display never sets `output_stride`,
  `profile/chain/display.rs:27`) → `stride = max(0,3880) = 3880` → owned mmap
  written **tight** → matches the presenter's tight read. Shear fixed.
- **AHB-window path** (`output_buffer=Some`): unchanged — still writes at
  `ahb_stride`, the pitch the presenter reads via `AhbView::pixels()`.
- **No-slot path**: unchanged (`ahb_stride=0` either way).
- Aligns the legacy path with the `IspIo` path's documented contract
  (`engine.rs:1668-1681`: a host output's rows "are written tightly packed").
- Also corrects the same latent bug in `decode_rgb`'s planes host-fallback.

## 5. Verification

`cargo test -p cam-burn --features wgpu,burn-runtime-graph --lib`: **160 passed,
3 failed** — the 3 are the pre-existing
`runtime_graph_matches_the_generated_models{,_at_frame_size,_on_wgpu}` parity
reds (stale committed generated models, `tail=calibration` numerical divergence,
unrelated to the decode stride). `cargo fmt --all -- --check` clean. The borrow
(`output_slice.is_some()` then moving `output_slice` into the decode) is valid
under NLL — confirmed by the compiling build.

## 6. Follow-ups (recorded in the ROADMAP)

- **Zero-copy GPU display never engages for packed words** (the `gpu_display=0`
  symptom): the worker leases the AHB slot + opens the GPU window every frame,
  but the engine's image/stage paths require `words.is_none()`, so packed-word
  display always falls back to host decode — the AHB is leased/released and
  **never written**. Wasteful, not a correctness bug post-fix. A real fix needs
  a GPU pack path for word output (or the worker knowing the display is words).
  This is the dominant Burn perf cost (`decode_host_write_ms` 15-230ms/frame).
- `AhbView::bytes()` (`slot.rs:201-207`) returns a *tight* slice that would shear
  if any consumer walked a padded AHB with it; the presenter correctly uses
  `pixels()`. Future consumers must use `pixels()`.
- **Test gap:** the stride *selection* is inline in `BurnPipeline::decode`
  (needs pipeline context); a regression test would require extracting it into a
  helper or a device/integration test.