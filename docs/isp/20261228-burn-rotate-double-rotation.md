# Burn runtime-graph double-rotation fix (2026-12-28)

Fix `c1727882` ("fix(burn): stop the host decode re-rotating the runtime graph
display"). On-device the Burn preview came out **landscape `1296x970`** instead
of the upright portrait `970x1296` — reported by the user as "missing the
rotate." It was not missing: it was applied **twice** and cancelled.

## 1. Symptom

Device log (Burn session, `burn_wgpu` selected after the stale
`/sdcard/download/softisp-engine=direct_vulkan` marker was cleared — see the
WB-green-cast doc for that side quest):

- `sensor_orientation=270, pipeline rotate_mode=3`
- chain built `rotate: mode 3 (1296x970 -> 970x1296)`, block `[17] rotate`
- `worker 1 raw 1296x970 ...` — the **output** frame is pre-rotate landscape.

DirectVulkan (the previously-forced engine) rotated correctly via its fused
shader; Burn did not.

## 2. Root cause — rotation applied twice, cancelling to 180°

Two independent rotation mechanisms were both active on the runtime-graph path:

1. **The IR-IR runtime graph rotates.** `push_display`
   (`cam-isp/src/profile/chain/display.rs:13-35`) pushes the `RotateBlock`
   before the `DisplayBlock`, and `BurnPipeline::new`
   (`cam-rust/cam-burn/src/pipeline/exec.rs:228-234,266`) composes the **full**
   chain into `RuntimeSession::from_blocks`. Since `d7b223a7` lowered the
   RotateBlock's `Transpose`/`Gather` steps to Burn IR `Permute`/`Gather`, the
   graph executes the rotation → its display output is **already post-rotate**
   (`970x1296`).
2. **The host decode rotates again.** `detect_kind`
   (`cam-rust/cam-burn/src/pipeline/kind.rs:274-281`) collects
   `rotate_mode = Some(3)` and strips the block from the structural match, but
   the runtime-graph branch of `BurnPipeline::new` still stored that
   `rotate_mode` on the pipeline. The host decode then replayed the orientation
   (`decode_packed_words(words, self.rotate_mode, ...)` /
   `decode_rgb(..., self.rotate_mode, ...)`, `exec.rs:1430/1432` →
   `rotate_frame`).

`270° + 270° = 540° ≡ 180°` on an already-rotated tensor → the frame came back
to the pre-rotate landscape extent `1296x970`.

**Why it was latent:** before `d7b223a7` the app-chain rotate graph *failed* at
the first indexing op (no `Gather` lowering), so `BurnPipeline::new` fell back
to the generated model (which has no rotate) and the host replay was the **only**
rotation → correct. `d7b223a7` made the graph rotate, and the host replay became
a second, cancelling rotation. The device never exercised this until the stale
engine marker was cleared and Burn actually ran.

## 3. Fix

`exec.rs` runtime-graph branch: `rotate_mode` → `rotate_mode: None` (the graph
owns the rotation; the host must not replay it). The generated-model fallback
keeps `rotate_mode` because its model has no rotate. Regression test
(`cam-rust/cam-burn/src/pipeline/mod.rs`, `#[cfg(feature = "burn-runtime-graph")]`)
asserts `detect_kind` returns `Some(1)` for a rotated chain, the runtime graph is
the active model, and `pipeline.rotate_mode == None`.

The runtime graph always emits the packed-word (`Words`) display, and both GPU
display paths gate on `words.is_none()` (float `Planes`), so they never engage
for the runtime graph — the fix only affects the host-decode path the device
actually uses.

## 4. Verification

`cargo test -p cam-burn --features wgpu,burn-runtime-graph --lib`: **160 passed,
3 failed**. The 3 failures are the pre-existing
`runtime_graph_matches_the_generated_models{,_at_frame_size,_on_wgpu}` parity
reds — they compare the **stats/calibration** tensor tail (`tail=calibration`,
"FUSED element N: runtime 1 vs generated 2") against the **stale committed
generated models**; they are a numerical divergence unrelated to `rotate_mode`
(host-decode only). The new rotate regression test passed. `cargo fmt --all
-- --check` clean.

## 5. Follow-ups (recorded in the ROADMAP)

- **Burn zero-copy never engages for the runtime graph** — both GPU display
  paths gate on `words.is_none()` (float `Planes`) but the runtime graph emits
  packed `Words`, so every frame falls through to host readback
  (`decode_host_ms` 65-234ms → the ~500ms/frame). This is the real Burn perf
  problem; a GPU `Words`→AHB write (or emitting `Planes`) restores zero-copy.
  Orthogonal to the rotation fix.
- Stale comment `exec.rs:~1313` ("the graph output is pre-rotate") is true for
  the generated-model fallback but false for the runtime graph.
- `neural CCM ... not usable` warning + a black frame (`min0 max0 mean0`) —
  separate from rotation; likely BLC/normalization or rectifier-CCM.
- **Device gate (user-owned):** reload + confirm the Burn preview is upright
  `970x1296`. The fix pins the mechanism (`rotate_mode=None`); the graph's
  Gather/Permute reproducing `rotate_frame`'s permutation *visually upright*
  (not "differently wrong") is confirmed only on-device.