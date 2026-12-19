# Vendored `tract-wgpu` (softisp patch)

This is `tract-wgpu` 0.23.11 copied from crates.io (the Sonos `tract` crate,
https://github.com/sonos/tract), selected through `[patch.crates-io]` in the
workspace `Cargo.toml`.

License: MIT OR Apache-2.0 (GPL-compatible, see the crate's `Cargo.toml`).
The crate's own dependencies are pinned with `=` (`tract-core`,
`tract-gpu`, `tract-pulse-opl`, `tract-transformers =0.23.11`), so patching
only `tract-wgpu` leaves `tract-core`/`tract-gpu` on their registry versions
with no pin conflict.

## Why vendored

softisp needs GPU kernel surface the registry crate does not ship:

1. `ShaderDtype::I32` plus the `is_supported_dt` gate that admits I32 tensors
   and constants into the wgpu dispatch path.
2. Integer `bitand` / `shiftright` binary WGSL kernels (i32 domain only).
3. An `I32 -> F32` cast WGSL kernel.
4. `wrap_external_buffer`: wrapping a caller-owned `wgpu::Buffer` (for example
   an AHB imported from a dma-buf fd) as a device tensor without a host copy,
   and without freeing the underlying GPU memory when the wrapper drops.

These are prerequisites for the cam-tract packed-INT32 input split (the GPU
splits each packed int32 word into two int32s in the integer domain, then
Casts INT32->FP32 — zero copy, no memcpy of the camera frame).

## Patch wiring

Workspace `Cargo.toml`:

```toml
exclude = ["vendor/cubecl-wgpu", "vendor/tract-wgpu"]

[patch.crates-io]
cubecl-wgpu = { path = "vendor/cubecl-wgpu" }
tract-wgpu  = { path = "vendor/tract-wgpu" }
```

The vendored crate is excluded from the workspace so `cargo fmt --all` and the
CI per-crate gates do not touch it; it is upstream code kept byte-for-byte
except for the small patches applied in the commits that follow this one.

## Patches

This commit is the pristine vendor: no kernel changes, build equivalent to the
registry crate. Patches are applied in later commits:

- `feat(tract-wgpu): I32 shader dtype + support gates`
- `feat(tract-wgpu): integer bitand/shiftright binary kernels`
- `feat(tract-wgpu): I32-to-F32 cast kernel`
- `feat(tract-wgpu): external-buffer wrap + device-resident input path`

Each patch is documented in its own commit; this README is updated to describe
them as they land. Patches are deliberately small so they can be rebased onto a
newer `tract-wgpu` by re-copying the crate and re-applying them.

## Upstream

File the corresponding kernel additions to sonos/tract in parallel
(non-blocking); this vendor exists so softisp is not blocked on upstream.
