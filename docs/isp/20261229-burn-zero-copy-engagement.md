# Burn zero-copy display output: why the runtime-graph app path "does not engage" (2026-12-29)

**Date:** 2026-12-29
**Branch:** `agent-burn-zero-copy-engage` (worktree `~/worktree/burn-zero-copy-engage`)
**Crates:** cam-burn (fix), anw (read-only trace), app-support (read-only)
**Resolves:** ROADMAP "Burn zero-copy never engages for the runtime graph" PENDING + the
same-day DisplayPattern doc's "the zero-copy AHB path does NOT engage" claim.

## 1. Symptom

The Burn runtime-graph app path was reported to fall through to the ~500 ms/frame host
readback instead of the zero-copy GPU display write. Two contradictory records existed:

- Commit `3f4d624e` (master, 12-29 10:15) removed the `words.is_none()` gate from the
  AHB image path and added `write_display_int()` (INT/Words → AHB via
  buffer-to-texture copy). Its message claims "All frames take zero-copy image path (was
  100% host readback)" — measured on the **offscreen bench** (`bench_4k_to_fhd`, LITE,
  1920×1080 output).
- The DisplayPattern doc (`docs/isp/20261229-display-pattern-configurable.md`, lines
  128-132) and ROADMAP line 10 — both written **after** `3f4d624e` — still state the
  runtime graph emits packed `Words` and the zero-copy AHB path does **not** engage; the
  frame goes through host decode + presenter blit.

## 2. Evidence — the app path and the bench path are equivalent at the gating level

Traced read-only (no anw edits):

### 2.1 What the app passes vs the bench

| Gate (`exec.rs::decode`) | Offscreen bench (`tests/bench_4k_to_fhd.rs`) | App (`anw/.../worker.rs`) |
|---|---|---|
| `want_display` (mode ≠ StatsOnly) | display chain → true | display chain → true |
| `params.output_buffer.is_none()` | never set → `None` | `None` on the image-slot path (`worker.rs:1642-1643`) |
| `params.output_format` ∈ {PackedRgb, FloatRgb} | `PackedRgb` (`bench:359`) | `PackedRgb` (`ENGINE_OUTPUT_FORMAT`, `anw/src/pipeline.rs:22/31/77`) |
| `params.output_ahb.is_some()` | extent-carrying binding (`bench:367-370`) | extent-carrying binding (`slot.buffers()` → `with_extent`, `worker.rs:1641-1642`) |
| `self.gpu_output` Some | `build()` → `set_wgpu_setup` (`engine.rs:1280-1282`) | `build_from()` → `set_wgpu_setup` (`engine.rs:1422-1425`) |

The output AHB slot is always an `R8G8B8A8` **image** AHB (`is_image()` is unconditionally
true, `cam-engine-common/src/present/slot.rs:808-810`), and the worker opens the GPU window
and clears `output_buffer` for it (`worker.rs:1628-1651`). So the app satisfies **every**
gate of the image path exactly like the bench.

### 2.2 The runtime graph emits `Words`, and `Words` reaches `write_display_int`

- `RuntimeSession::from_blocks` replaces the profile's display block with
  `packed_display_block` → a `PackedRgb` `DisplayBlock` (`runtime_graph.rs:1503-1527`,
  `560-584`), whose per-pixel pack emits `[1,1,H,W]` INT32
  (`cam-isp/src/blocks/display.rs:842-1009`).
- The graph output is extracted as `DisplayOutput::Words` (`runtime_graph.rs:1763-1781`).
- `decode()` splits it to `(planes, words) = (None, Some(words))` (`exec.rs:1297-1301`) and
  the image path dispatches `(Some(output), None, Some(words))` →
  `output.write_display_int(words, binding)` (`exec.rs:1336-1338`).
- `gpu_output` is `Some` on the runtime-graph engine: `BurnPipeline::new` initialises it to
  `None` (`exec.rs:299`), and **both** engine build paths call `set_wgpu_setup` afterwards
  (`engine.rs:1281`, `1424`), which stores `GpuOutput::new(setup, tag)` (`exec.rs:769-773`).

**Conclusion:** the zero-copy branch is **not missed** by the app path. It is entered.

### 2.3 The device evidence: the branch is entered, then panics

ROADMAP (recorded in `068e79e4`, the device's first run of the `019d3fc5` lib push — the
first lib containing `3f4d624e`):

> SIGABRT — a Rust panic in the `PipelineRunner` worker … firing right after
> `cam_burn::ahb_image: imported 970x1296 as a render target`.

The `imported … as a render target` line is emitted by `image_view()`
(`ahb_image.rs:876`, log at `:897`) — the **last step before the copy** in
`write_display_int` (`ahb_image.rs:726`). The
panic therefore fires inside `write_display_int`, after the import and before the engine's
`burn_wgpu timing:` line (which `process_frame_inner` emits only after `decode()` returns).
That places the panic in the copy itself, not in the worker's post-`process()` AHB-ring
handling (the ROADMAP note's initial hypothesis, which points at the DirectVulkan-only
`worker.rs:1784-1785` site the Burn path never executes — the Burn path's `Done.ahb` uses
the panic-free `leased_slot.and_then(...)` form, `worker.rs:2068`).

The device workaround (`/sdcard/download/softisp-output-ahb-off`) then turns the output AHB
off entirely, so **today's** device run really is host-readback — which is what the
DisplayPattern doc and ROADMAP line 10 observed. Their "does not engage" claim is accurate
about the *device* (workaround + the panic) but **stale about the code** (`3f4d624e` already
fixed the gating).

## 3. Root cause — `write_display_int` violates wgpu's 256-byte `bytes_per_row` alignment

`write_display_int` copied the packed words with the **tight** row pitch
(`ahb_image.rs:770`, pre-fix: `let bytes_per_row = width * 4;`). wgpu's
`copy_buffer_to_texture` validates the layout with alignment **required**
(`wgpu-core-30.0.2/src/command/transfer.rs:1169-1174`, `aligned = true`), and
`validate_texture_buffer_copy` rejects a `bytes_per_row` that is not a multiple of
`COPY_BYTES_PER_ROW_ALIGNMENT` = **256** (`transfer.rs:484-487`,
`wgpu-types-30.0.2/src/lib.rs:116`):

```rust
if let Some(bytes_per_row) = layout.bytes_per_row {
    if aligned && bytes_per_row % wgt::COPY_BYTES_PER_ROW_ALIGNMENT != 0 {
        return Err(TransferError::UnalignedBytesPerRow);
    }
}
```

- **Device frame:** the rotated FUSED display is `970x1296` (stride-shear doc,
  `docs/isp/20261228-burn-display-stride-shear.md:14`) → tight pitch `970 * 4 = 3880 B`;
  `3880 % 256 = 40` → **rejected**. (The pre-rotate twin `1296x970` is `5184 B`;
  `5184 % 256 = 64` → also rejected. Both device geometries fail.)
- **Bench frame:** FHD `1920x1080` → `1920 * 4 = 7680 B = 30 × 256` → **accidentally
  aligned**, which is why `3f4d624e`'s bench run passed while the device panicked.

The rejected copy is stored on the command encoder and raised at `finish()`
(`wgpu-core/.../command/mod.rs:1360-1409`). The wgpu front-end routes it to the error sink
(`wgpu-30.0.2/src/backend/wgpu_core.rs:2670-2685`); with **no error scope and no uncaptured
handler installed** (verified: none in cam-burn, anw, or the vendored cubecl-wgpu — the
instance is built with `..InstanceDescriptor::new_without_display_handle()`,
`cubecl-wgpu-0.11.4/src/runtime.rs:949-952`), wgpu's `default_error_handler` runs
(`wgpu_core.rs:657-694`):

```rust
fn default_error_handler(err: crate::Error) -> ! {
    log::error!("Handling wgpu errors as fatal by default");
    panic!("wgpu error: {err}\n");
}
```

→ a Rust panic on the worker thread → SIGABRT. The panic message was lost because the
crashlog panic hook's record did not reach the file before `abort()` (ROADMAP `068e79e4`;
the hook-flush follow-up is recorded there).

**The repo already knew about this alignment** for the *read* direction: `diagnose_pack`
pads its readback buffer with
`(width * 4).next_multiple_of(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT)` (`ahb_image.rs:1157`).
The *write* direction (`write_display_int`) simply forgot the same padding.

## 4. Fix (cam-burn only, `src/ahb_image.rs`)

1. **`padded_row_bytes(width)`** — a pure helper rounding the RGBA8888 row pitch up to
   `COPY_BYTES_PER_ROW_ALIGNMENT` (256 B), documenting the device/bench widths and the
   panic. Mirrors `diagnose_pack`'s existing padding.
2. **`write_display_int`** now copies through a **padded-pitch staging buffer** when the
   tight pitch is unaligned:
   - aligned width (`pitch == width * 4`, e.g. the bench's 1920) → the original single
     `copy_buffer_to_texture`, byte-identical to before (no regression);
   - unaligned width → a `COPY_SRC | COPY_DST` staging buffer of `pitch * height` bytes is
     filled row-by-row with `copy_buffer_to_buffer` (whose only alignment rule is
     `COPY_BUFFER_ALIGNMENT` = 4 B, `wgpu-types-30.0.2/src/lib.rs:124` — satisfied by the
     4-byte-aligned tensor offsets and the 256-aligned staging pitch), then one
     `copy_buffer_to_texture` with the aligned `pitch`.
   - The staging buffer is dropped after `queue.submit`; Vulkan defers its destruction until
     the submission completes (the same rule the source tensor handle's pre-submit drop
     relies on).
3. **Device-gate observability** — `write_display_int` now emits `trace_write`
   (`wrote WxH from tensor`) and the one-shot `diagnose_pack` content probe on success
   (`ahb_image.rs:869-870`), mirroring `write_display` (`ahb_image.rs:700-701`). Without
   this the Words path emitted only the import trace, so the gate's authoritative
   `wrote WxH from tensor` signal could never fire for packed-word output.
4. **Doc-comment correction** — `write_display_int`'s "the words are already in
   `Rgba8Unorm` byte order" claim (true only for `Rgba`; DisplayPattern doc follow-up #5)
   is corrected to state the dumb-transport contract and the AHB colour crux.

**Not touched:** the host decode path (`decode.rs`) — the Bgra host-blit default stays
byte-identical; `ProcessParams`; the AHB allocation/layout; the display pattern (the graph
remains the single producer of display-ready words; the zero-copy path stays dumb byte
transport).

### Pattern handling

`write_display_int` transports the words byte-for-byte, so the AHB shows correct colour only
for a `DisplayPattern` whose bytes already match the fixed `R8G8B8A8` AHB (`Rgba`; `Rgbx`
with the alpha caveat). The default `Bgra` is R/B-swapped on the zero-copy path — the known
AHB crux, which stays a **separate user-call decision** (ROADMAP line 10: default the
zero-copy path to `Rgba`, or keep `Bgra` + `echo rgba > /sdcard/download/softisp-display-format`).
This fix makes the path *engage* for every width; it deliberately does **not** change the
default pattern or swizzle bytes (a pattern-aware swizzle would need the pattern at decode
time, which `ProcessParams` does not carry — out of scope).

## 5. How the device gate verifies it

Prereq: rebuild + push `libcam_burn.so` from this branch (the device's current lib predates
the fix), and **remove** the `/sdcard/download/softisp-output-ahb-off` workaround marker so
the output AHB is back on.

1. `touch /sdcard/download/softisp-burn-image-trace` **before** launch (the trace latches via
   `OnceLock`, `ahb_image.rs:47-51`), plus `SOFTISP_VK_TIMING=1` (or
   `/sdcard/download/softisp-vk-timing`) for the timing line.
2. Launch; expect per frame:
   - `burn AHB image: imported 970x1296 as a render target` (the import, as before);
   - **`burn AHB image: wrote 970x1296 from tensor …`** (new for the Words path — the
     authoritative "frames flowing" signal; previously unreachable for packed words);
   - the one-shot `burn AHB image: readback 970x1296 mean […] max […] alpha_max 255`
     (content probe: non-zero means prove the pack wrote pixels);
   - **no SIGABRT / no `PipelineRunner` worker panic** (the alignment violation is gone).
3. Telemetry steady state on the `burn_wgpu timing:` line: **`gpu_display=1`** and
   **`decode_host_ms≈0`** (the host readback branch is skipped), with
   `decode_image_ms` carrying the copy.
4. Visual: the preview updates (colour may be R/B-swapped under the default `Bgra` — the
   known crux; `echo rgba > /sdcard/download/softisp-display-format` + relaunch for correct
   colour, per the ROADMAP user-call decision).

## 6. Discovered follow-ups (for the ROADMAP — parent-owned, not edited here)

1. **Words-copy leaves the AHB texture in `TRANSFER_DST`.** `write_display` (Planes) ends in
   a render pass and leaves the image in `COLOR_TARGET` — the layout the presenter imports
   (`ahb_image.rs:958`, `1033`). `write_display_int`'s `copy_buffer_to_texture`
   leaves it in `COPY_DST`; only the trace-gated `diagnose_pack` transitions it back
   (`ahb_image.rs:1190`). Pre-existing (the copy path always did this), but now
   reachable on every frame: confirm on the device gate whether the presenter reads the AHB
   correctly, or hand it back to `COLOR_TARGET` after the copy (a
   `transition_resources`, as `diagnose_pack` does).
2. **Staging fill is one `copy_buffer_to_buffer` per row** (≈ height commands/frame). Fine
   for the current 2-3 fps GPU-bound pipeline; a shader-based Words→AHB pack (one dispatch,
   like `write_display`) or a reused staging buffer is the optimisation if the command count
   ever matters.
3. **The crashlog panic-hook flush** (ROADMAP `068e79e4`): the panic message was lost
   because the hook's record did not reach the file before `abort()`. Flush it so the next
   crash carries its message.
4. **wgpu error handling is panic-by-default.** No error scope / uncaptured handler is
   installed anywhere, so *any* wgpu validation error aborts the worker. Installing a
   logging handler (or scoping the zero-copy submit) would turn future validation errors
   into fallbacks instead of SIGABRTs.

## 7. Verification status

- `cargo fmt -p cam-burn -- --check` clean (the only cam-burn file touched).
- **Not compiled/tested in this worktree** (shared target-dir lock is parent-owned):
  `cargo test -p cam-burn --features wgpu,burn-runtime-graph --lib` (the new
  `padded_row_bytes_is_256_aligned_and_covers_the_device_widths` test + the existing
  ahb_image extent tests) and the wgpu clippy gate are the parent's to run. The 3
  pre-existing `runtime_graph_matches_the_generated_models*` parity reds are untouched.
