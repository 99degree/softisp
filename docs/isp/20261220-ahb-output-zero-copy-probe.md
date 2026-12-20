# 2026-12-20 — Marker-gated output-side zero-copy capability probe (spike)

**Status:** UNVERIFIED + assumptions. No production behavior changed. First
device run rejected the hardcoded dual-purpose usage (`(a)` FAIL, rc=1 =
BAD_PARAMETER); a matrix phase now maps which usage combinations gralloc
accepts, and a second device run is pending. Bounded capability probe — answers
the three open questions, does NOT implement the output-slot feature.

## Why

The just-landed ANR fix (df3aaa48) made the display AHB an RGBA image imported
by the presenter as a texture, but deliberately omitted `GPU_DATA_BUFFER`
(anw/src/ahb_output.rs), so the GPU storage-buffer pack path is gated off
(worker.rs:995-1006). Enabling zero-copy output requires three device facts,
none of which is known on the Adreno 642L:

1. Dual-purpose usage: does gralloc accept `GPU_DATA_BUFFER` together with an
   image usage (`GPU_SAMPLED_IMAGE` / `GPU_FRAMEBUFFER`) on one RGBA image AHB?
   (gralloc rejects `GPU_DATA_BUFFER` for private RAW16 — camera/mod.rs:36 — so
   RGBA is its own question.)
2. Engine-context import + GPU write: can a wgpu context import an anw-allocated
   AHB via external memory and GPU-write into it? cam-tract cannot call
   `import_ahb_buffer` itself (no ash/wgpu-hal, dlopen'd `.so`), so the probe
   uses anw's own AHB-capable wgpu context as the engine-representative
   context. If this fails, the import path is the blocker, not the cross-`.so`
   exposure.
3. GPU-write → texture-import visibility: does the presenter's texture import
   see the GPU-written pixels (fence/sync)?

## Design

Marker `SOFTISP_AHB_OUTPUT_PROBE` / `debug.softisp.ahb_output_probe` /
`/sdcard/download/softisp-ahb-output-probe` (anw/src/runtime_config.rs). Default
OFF: `AHB_OUTPUT_PROBE.enabled()` is false unless the env var, system property,
or marker file is set, so every allocation/import/present path keeps today's
behavior exactly.

The probe runs once per session from `PipelineRunner::new` (engine-agnostic —
it runs for tract too, which allocates no production display output slot), at
fixed 1080p probe geometry (the questions are device-capability, not
geometry-dependent). A **matrix phase** runs first and tries
`AHardwareBuffer_allocate` for a 1920x1080 R8G8B8A8 image once per usage
combination, logging one line each and freeing every allocation immediately:

```
ahb-output-probe: matrix <usage>: ACCEPTED
ahb-output-probe: matrix <usage>: FAILED(rc=N)
```

The combinations, in order (rows 2–4 extend the `CPU_READ|CPU_WRITE` base;
`SAMPLED` = `GPU_SAMPLED_IMAGE`, `FRAMEBUFFER` = `GPU_FRAMEBUFFER`,
`DATA` = `GPU_DATA_BUFFER`):

1. `CPU_READ|CPU_WRITE`
2. `CPU_READ|CPU_WRITE|GPU_SAMPLED_IMAGE`
3. `CPU_READ|CPU_WRITE|GPU_FRAMEBUFFER`
4. `CPU_READ|CPU_WRITE|GPU_DATA_BUFFER`
5. `GPU_SAMPLED_IMAGE|GPU_DATA_BUFFER`
6. `GPU_FRAMEBUFFER|GPU_DATA_BUFFER`
7. `GPU_DATA_BUFFER`
8. `GPU_SAMPLED_IMAGE`
9. `GPU_FRAMEBUFFER`
10. `CPU_READ|CPU_WRITE|GPU_FRAMEBUFFER|GPU_SAMPLED_IMAGE` (production)
11. `CPU_READ|CPU_WRITE|GPU_FRAMEBUFFER|GPU_SAMPLED_IMAGE|GPU_DATA_BUFFER`
    (production + data buffer)
12. `GPU_DATA_BUFFER|GPU_SAMPLED_IMAGE|GPU_FRAMEBUFFER` (the previous hardcoded
    `(a)` combination)

The first accepted combination carrying **both** `GPU_DATA_BUFFER` and
`GPU_SAMPLED_IMAGE` (the two usages `(b)` and `(c)` actually exercise;
`GPU_FRAMEBUFFER` is optional) becomes the dual-purpose slot. `(a)` re-allocates
that exact combination once and keeps it for `(b)`/`(c)`, logging which
combination it used. If no combination qualifies, `(a)` FAILs and `(b)`/`(c)`
are SKIPPED, with the matrix lines as the evidence.

Each check logs one `ahb-output-probe: (N) ... PASS/FAIL/SKIP ...` line at INFO:

* (a) `AHardwareBuffer_allocate` of an R8G8B8A8 image with the selected
  dual-purpose usage; PASS = gralloc accepted it, FAIL = rc nonzero, slot
  freed after.
* (b) `create_device_with_ahb` → `import_ahb_buffer` → compute fill an index
  pattern → readback via staging buffer + `map_async` → verify every word.
  PASS = import + GPU write + readback all verified.
* (c) GPU-fill a solid pattern into the same AHB → `import_ahb_texture` → compute
  sample every texel → readback → verify every texel == pattern (solid color is
  layout-invariant, so stride/tile padding cannot fake a pass/fail). PASS =
  import works and sampled pixels match the GPU write.

The probe allocates its own temporary AHB, frees it, never touches the worker's
slot, and nothing is wired into `frame_from_output`, the pack path, or tract.
Probe failure is logged, never fatal.

## How the user runs it

On the device:
```
setprop debug.softisp.ahb_output_probe 1
# or: touch /sdcard/download/softisp-ahb-output-probe
# launch the app normally; the probe runs once at pipeline start
logcat | grep ahb-output-probe   # or read /sdcard/download/softisp-app.log
```
Clear the property / delete the marker to return to default-off.

## How to read the matrix

The matrix lines are the ground truth for what this gralloc accepts on an
R8G8B8A8 image, independent of any wgpu import. Read them before `(a)`–`(c)`:

- Any row with both `GPU_DATA_BUFFER` and `GPU_SAMPLED_IMAGE` ACCEPTED (rows 5,
  11, 12) makes the usage combination itself legal; the first such row becomes
  the `(a)` slot, and `(a)` repeats its name.
- `GPU_DATA_BUFFER` alone ACCEPTED but every `...|GPU_SAMPLED_IMAGE` FAILED →
  gralloc treats the data buffer as a BLOB and refuses to mix it with image
  usages: the pack path needs a separate (non-displayable) AHB, not the display
  slot.
- `GPU_SAMPLED_IMAGE` (and the production row) ACCEPTED, every
  `...|GPU_DATA_BUFFER` FAILED → the vendor gralloc is the wall: keep the CPU
  output window or copy through a second data-buffer AHB.
- Row 11 (`production|GPU_DATA_BUFFER`) ACCEPTED → the display slot can simply
  gain `GPU_DATA_BUFFER`. Row 11 FAILED while row 5 or 12 is ACCEPTED → the CPU
  or framebuffer bit is what gralloc refuses together with the data buffer; the
  dual-purpose slot cannot also be CPU-mapped/framebuffer, which changes the
  fix.
- Production row FAILED → the slot's own usage is rejected on this gralloc;
  the existing display path must already be falling back, and any zero-copy
  output fix has to start from the accepted subset.

## Decision tree from the logs

- (a) NO (no matrix row carries both `GPU_DATA_BUFFER` and
  `GPU_SAMPLED_IMAGE`) → gralloc won't accept `GPU_DATA_BUFFER` together with a
  sampled image on an RGBA image: image vs data-buffer is a hard wall; keep the
  CPU output window or copy via a separate data-buffer AHB (not displayable
  directly).
- (a) YES, (b) NO → gralloc accepts the combo but AHB external-memory import /
  GPU write fails on this Adreno ICD: the import path is the blocker; fix the
  import / expose it to tract before the pack path.
- (a) YES, (b) YES, (c) NO → engine can write but the presenter cannot import
  the dual-purpose slot as a texture (or pixels aren't visible): need a
  different presenter path (Path B raw-AHB present / CPU blit) or fence work.
- (a) YES, (b) YES, (c) YES → green light for the pack path on the display slot
  (small fix: add `GPU_DATA_BUFFER` to the display-slot usage, if row 11 was
  the accepted one; otherwise adjust the slot usage to the accepted row first).

## Files + commits

- `anw/src/ahb_output_probe.rs` (new) — the probe module.
- `anw/src/runtime_config.rs` — `AHB_OUTPUT_PROBE` flag + `ALL` entry.
- `anw/src/lib.rs` — register `pub mod ahb_output_probe`.
- `anw/src/pipeline_runner/mod.rs` — invoke `run_probe` once per session.
- Follow-up (this doc): usage matrix phase in `anw/src/ahb_output_probe.rs`,
  added after the first device run rejected the hardcoded combination with
  rc=1 (BAD_PARAMETER).

Conventional commits: `feat(anw): add marker-gated AHB output zero-copy probe`,
then `feat(anw): map accepted gralloc usages in the AHB output probe`.
Unverified (no `cargo build` per §1.10); `cargo fmt --all -- --check` clean.
Not pushed/landed.
