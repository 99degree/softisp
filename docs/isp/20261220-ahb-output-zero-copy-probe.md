# 2026-12-20 — Marker-gated output-side zero-copy capability probe (spike)

**Status:** UNVERIFIED + assumptions. No production behavior changed. Device run
pending. Bounded capability probe — answers the three open questions, does NOT
implement the output-slot feature.

## Why

The just-landed ANR fix (df3aaa48) made the display AHB an RGBA image imported
by the presenter as a texture, but deliberately omitted `GPU_DATA_BUFFER`
(anw/src/ahb_output.rs), so the GPU storage-buffer pack path is gated off
(worker.rs:995-1006). Enabling zero-copy output requires three device facts,
none of which is known on the Adreno 642L:

1. Dual-purpose usage: does gralloc accept `GPU_DATA_BUFFER |
   GPU_SAMPLED_IMAGE | GPU_FRAMEBUFFER` on one RGBA image AHB? (gralloc
   rejects `GPU_DATA_BUFFER` for private RAW16 — camera/mod.rs:36 — so RGBA is
   its own question.)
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
geometry-dependent). Each check logs one `ahb-output-probe: (N) ... PASS/FAIL/
SKIP ...` line at INFO:

* (a) `AHardwareBuffer_allocate` of an R8G8B8A8 image with the combined usage;
  PASS = gralloc accepted it, FAIL = rc nonzero, slot freed after.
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

## Decision tree from the logs

- (a) NO → gralloc won't accept `GPU_DATA_BUFFER` on an RGBA image: image vs
  data-buffer is a hard wall; keep the CPU output window or copy via a separate
  data-buffer AHB (not displayable directly).
- (a) YES, (b) NO → gralloc accepts the combo but AHB external-memory import /
  GPU write fails on this Adreno ICD: the import path is the blocker; fix the
  import / expose it to tract before the pack path.
- (a) YES, (b) YES, (c) NO → engine can write but the presenter cannot import
  the dual-purpose slot as a texture (or pixels aren't visible): need a
  different presenter path (Path B raw-AHB present / CPU blit) or fence work.
- (a) YES, (b) YES, (c) YES → green light for the pack path on the display slot
  (small fix: add `GPU_DATA_BUFFER` to the display-slot usage).

## Files + commits

- `anw/src/ahb_output_probe.rs` (new) — the probe module.
- `anw/src/runtime_config.rs` — `AHB_OUTPUT_PROBE` flag + `ALL` entry.
- `anw/src/lib.rs` — register `pub mod ahb_output_probe`.
- `anw/src/pipeline_runner/mod.rs` — invoke `run_probe` once per session.

Conventional commit: `feat(anw): add marker-gated AHB output zero-copy probe`. Unverified (no `cargo build` per §1.10); `cargo fmt --all -- --check` clean. Not pushed/landed.
