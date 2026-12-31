# IntWordPack render pass — Words→AHB zero-copy display (supersedes the staging)

**Date:** 2026-12-31
**Landed:** `699258ee` (recovered from `357d7b69`, rebased over `06fe55b3`)
**Crate:** cam-burn (`ahb_image.rs`)

## Goal

Replace `write_display_int`'s per-row `copy_buffer_to_buffer` staging (added by
`06fe55b3`) with a single-dispatch fullscreen-triangle **render pass**
(`IntWordPack`) that writes texels straight into the AHB `VkImage`.

## Background

- `3f4d624e` added `write_display_int` (Words→AHB) via `copy_buffer_to_texture`.
  The device's 970 px row = 3880 B violates wgpu's 256-B
  `COPY_BYTES_PER_ROW_ALIGNMENT` → validation error → panic-by-default error
  handler → SIGABRT. (The offscreen bench's 1920 px = 7680 B was accidentally
  aligned, which is why it passed there.)
- `06fe55b3` fixed the crash by **staging**: for unaligned widths it fills a
  padded-pitch buffer one `copy_buffer_to_buffer` per row (~1296 commands/frame
  at 970×1296) then one aligned copy. Device-verified, but ~30 ms/frame of GPU
  work (`decode_image_ms`).
- This change supersedes that staging with a render pass: **one dispatch**, no
  row-alignment constraint, no per-row staging.

## Design

- `IntWordPack` — the INT/`Words` counterpart of the float `DisplayPack`. A
  fullscreen-triangle render pipeline; the fragment shader reads the packed
  words from a storage buffer + `dims` from a uniform, unpacks the BGRA word
  (`B | G<<8 | R<<16 | A<<24`) into `vec4(R, G, B, 1)`, and writes the
  R8G8B8A8 AHB image.
- `write_display_int` now: `int_pack.get_or_insert_with(IntWordPack::new)` →
  `submit(device, queue, src, offset, size, view, width, height)` → deferred
  `PendingPack` (the same deferred-wait contract as `write_display`).
- The `dims` uniform is written only when `(width, height)` changes, not every
  frame.
- A render pass writes texels directly, so there is no `bytes_per_row`
  alignment constraint — every width works, with no staging buffer.

## Colour behaviour (important)

The shader swizzles **BGRA** words into the image, so:

- **Default `Bgra` pattern → correct colour** with no calibration. This is
  *better* than `06fe55b3`'s raw copy, which needed `Rgba` calibration (the AHB
  crux from the display-pattern work).
- **`Rgba` / other calibrated patterns → R/B-swapped** (the shader assumes
  B = byte0).
- **Action taken:** the `softisp-display-format=rgba` marker (set earlier for
  the raw-copy path) was **removed** from the device, reverting to the `Bgra`
  default so the render pass produces correct colour.
- **Follow-up:** a pattern-aware shader (reads the configured `DisplayPattern`)
  so calibrated patterns work with zero-copy too. Until then zero-copy assumes
  Bgra words.

## Relationship to the display-pattern feature

The render pass (Bgra-specific swizzle) and the display-pattern feature
(configurable word order) are in tension: the render pass is only colour-correct
for `Bgra`. For the device default (`Bgra`) it is correct and fast; a calibrated
pattern needs the pattern-aware shader (follow-up).

## Verification

- `cargo fmt --all -- --check` ✓
- cam-burn (`wgpu,burn-runtime-graph`): **160 passed / 3 failed / 2 ignored** —
  the 3 are the pre-existing stale-generated-model parity reds
  (`runtime_graph_matches_the_generated_models{,_at_frame_size,_on_wgpu}`); no
  new failures. (160, not 161: `padded_row_bytes` + its test were removed as
  dead code — the render pass supersedes the staging that used them.)
- `cargo clippy -p cam-burn --features wgpu,burn-runtime-graph --lib -D warnings` ✓
  (only the vendored `cubecl-wgpu` unsafe warning).
- **Device gate: PASSED 2026-12-31.** Session loaded `rev 699258ee0080`;
  `imported 970x1296 as a render target` + `int pack 970x1296 (1257120 words)`
  logged; every live frame `gpu_display=1`, `decode_host_ms=0`,
  `readback_bytes=80` (the ~5 MB display readback gone). `decode_image_ms`:
  first pack frame 41-57 ms (pipeline creation), steady state **4.5-25 ms**
  (vs staging 15-48 ms); submit 1.1-2.8 ms. The one `gpu_display=0 /
  decode_host_ms=47` frame is the clean-shutdown host-decode path (AHB still
  leased by the presenter at TerminateWindow), not a fallback. No crash.
- **User report: "a bit sluggish live frame."** Log diagnosis: steady state
  ~500-870 ms/frame — `frame took` lines show inference 500-667 ms dominant
  (`gpu_ms` 165-205 ms × 2 workers sharing one in-order queue) ≈ 1.2-2 fps.
  This is the known inference bottleneck (realtime-redesign plan, A0-A3),
  NOT the display path — the render pass removed its staging cost as intended.
  One anomaly recorded as a ROADMAP PENDING: a single `frame took 10303.5 ms`
  line with inference 292.9 / present 1.1 (~10 s unaccounted in
  capture/prepare/post wait; one-off, unreproduced).

## Follow-ups

1. **Pattern-aware zero-copy shader** — read the configured `DisplayPattern` so
   calibrated patterns work with zero-copy (today the shader hardcodes BGRA).
2. ~~**Device gate**~~ — PASSED 2026-12-31 (see Verification above).
3. The decode-stage → dumb-transport / `wgpu_pack.rs` retirement cleanup remains
   open (unrelated to this change).
4. **10.3 s single-frame stall** (one-off, 2026-12-31 device run) — recorded as
   a ROADMAP PENDING; instrument the loop frame timer's capture/prepare/post
   sub-brackets if it reproduces.