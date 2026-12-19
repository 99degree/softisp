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

Applied:

- `feat(tract-wgpu): I32 shader dtype + support gates` — `ShaderDtype::I32`
  (`from_datum`, `wgsl`/`suffix` `"i32"`) plus `DatumType::I32` admitted to
  `utils::is_supported_dt`, un-gating `try_make_wgpu_op` for I32 inputs and
  `translate_const` for I32 constants. Every other consumer keeps its own
  F32/F16-only check, so no existing op is retargeted to an I32 kernel it does
  not have.
- `feat(tract-wgpu): integer bitand/shiftright binary kernels` — `bitand` and
  `shiftright` join `BINARY_OPS` for name matching but carry their own
  `INT_BINARY_OPS` list (i32 only, scalar width) so the f32/f16 WGSL module is
  unchanged (`&`/`>>` are invalid on f32). `op_bitand(a,b) = a & b`;
  `op_shiftright(a,b) = a >> u32(b)` (WGSL `>>` needs a `u32` count; on i32 it
  is arithmetic/sign-extending, so the graph masks after each shift).
  `all_pipeline_keys` precompiles the scalar i32 entry points at context init.

Applied:

- `feat(tract-wgpu): I32-to-F32 cast kernel` — `cast_wgsl(I32)` emits
  `inp: array<i32> -> outp: array<f32>` with `outp[i] = f32(inp[i])`
  (WGSL int->float conversion is valid; float->int is not, so F32->I32 stays on
  CPU: `cast::is_supported_dt` remains F32/F16 and `GpuCast::new` gates on the
  output dtype `to`). `all_pipeline_keys` precompiles `cast_i32_f32` on every
  device; dispatch matches `(I32, F32)`.

Applied:

- `perf(tract-wgpu): debug submit-vs-wait timing knob` — `set_queue_timing(bool)`
  plus a one-bool-per-frame check that, when on, logs `tract-wgpu timing:
  submit_ms=.. wait_ms=.. dispatches=.. total_ms=..` at each frame boundary
  (`WgpuQueue::flush`). Off by default: no `Instant`, no log, no reordering of
  submit/wait, so execution is byte-identical to upstream. Re-exported from
  `lib.rs`; reached by cam-tract via `SOFTISP_VK_TIMING`.

- `feat(tract-wgpu): external-buffer wrap + device-resident input path` —
  `WgpuContext::wrap_external_buffer(wgpu::Buffer) -> WgpuBuffer` mirrors
  `wrap_storage` but is `pooled=false` and marks the buffer `external`; the
  new `WgpuContext::wrap_external_tensor(buffer, datum_type, shape, strides)`
  produces a `WgpuTensor { buffer: wrap_external_buffer(...), datum_type,
  shape, strides, exotic_fact: None }` device-resident input with no
  `create_storage_buffer`+`queue.write_buffer` host copy.
  - Retire finding: `Retire::drop` (context.rs:1798) only pushes the buffer id
    onto `RETIRED_BUFFERS` so `trim_bind_groups` drops cached bind groups
    naming it; it never calls `destroy_buffer`. The actual GPU-freeing path is
    `WgpuBuffer.inner` (`wgpu::Buffer`) dropping, so `inner` became
    `ManuallyDrop<wgpu::Buffer>` and `WgpuBuffer` gained a `Drop` that
    `forget`s `inner` for external buffers (caller owns the AHB/dma-buf memory)
    and `drop`s it for owned buffers. No Retire fork was needed.
  - `bind_group` keys on `WgpuBuffer.id`, allocated by `next_buffer_id` in
    `wrap`, so external buffers bind exactly like pooled ones.
  - Injection point: cam-tract (later workstream) creates the `wgpu::Buffer`
    itself from the AHB's dma-buf fd via raw Vulkan (see `anw/src/wgpu_ahb.rs`
    for the Adreno-validated import shape), obtains the `WgpuContext`
    (`wgpu_context()` after init, or downcasting the tract-gpu
    `DeviceContext`), and calls `wrap_external_tensor(buffer, I32, shape,
    strides)` to register the packed-INT32 input as a `DeviceTensor::Owned`,
    bypassing `tensor_to_device`'s host copy. Feeding that `DeviceTensor` as a
    tract-core model input is the cam-tract side of the boundary.

- `feat(tract-wgpu): cpu-op and per-frame host-work logging` — build-time positive
  coverage confirmation (`tract-wgpu: full GPU coverage — 0 ops on CPU (N ops checked)`
  via `non_glue_op_count`) and a mid-graph readback warn (`tract-wgpu mid-graph
  readbacks: ... — CPU work the GPU path still pays`) in `WgpuRuntime::prepare`.
  Per-frame, gated on the `QUEUE_TIMING` knob (zero overhead when off), `flush` logs
  `tract-wgpu timing: submit_ms=.. wait_ms=.. dispatches=.. total_ms=.. upload_bytes=..
  upload_count=.. readback_bytes=.. readback_count=.. sync_points=..`, with upload
  bytes/count from `tensor_to_device`/`create_storage_buffer`/`write_buffer`,
  readback bytes/count from `to_host`/`download`/`download_async`, and sync points
  from blocking `poll_wait` (`context.rs`, `lib.rs`, `coverage.rs`).
  Sync-point counting here covers `poll_wait` boundaries; per-op `DeviceSync`
  ToHost/ToDevice execution counting needs a tract-core hook outside this vendor.

### Telemetry keep-note (softisp directive, 2026-12-19)

The timing/coverage/host-work telemetry above (per-frame `tract-wgpu timing:`
submit/wait/dispatches/upload/readback/sync accounting, the build-time
`full GPU coverage` line, and the mid-graph readback warn) is INTENTIONAL
infrastructure, not debug leftovers. KEEP it: it is useful for the burn engine
tests too, and it gates the tract-internal perf backlog re-ranking. Do not
strip it in a future cleanup.

### Central-verification fixes (2026-12-19, main agent)

The patches above arrived UNVERIFIED (subagent may not compile). The main
agent's verification build found and fixed:

1. **Duplicate `BINARY_OPS`** (`kernels/bin_ops.rs`): the integer patch added
   a merged 9-op `BINARY_OPS` (float ops + `bitand`/`shiftright`, for
   `op_in_set` name resolution and `is_supported` membership) near the top but
   left the original 7-op const at the bottom — E0428. Removed the original;
   `FLOAT_BINARY_OPS` keeps the float-only set for WGSL generation.
2. **`ManuallyDrop::take` unsafe** (`context.rs`, `WgpuBuffer::drop`):
   `take` is an unsafe fn — wrapped both branches (external `forget` / owned
   `drop`) in `unsafe` blocks with safety comments (drop runs once; the taken
   value is consumed immediately).
3. **`ShaderDtype::I32` exhaustiveness** (E0004 ×4): added arms to
   `gelu_approximate_module` (`unreachable!` — gelu is float-only, no I32
   pipeline keys), `pool_wgsl` (`unreachable!` — pool is float-only),
   `preamble` (`""` — REACHABLE: the i32 binary module calls it; no feature
   enable needed), and the subgroup matmul tile match (`return None` —
   float-only).
4. **Rewrite rules keep upstream float-only fusion**:
   `fuse_elementwise.rs` / `fuse_epilogue.rs` / `lift_above_slices.rs` now
   match `FLOAT_BINARY_OPS` instead of `BINARY_OPS`. Consequence (deliberate):
   elementwise/epilogue chain fusion behavior is byte-identical to upstream
   for float graphs, and the integer binary ops (`bitand`/`shiftright`) are
   NOT fusion-eligible — they dispatch standalone via their I32 pipeline keys.
   Integer-chain fusion is a future optimization to validate on device first.
5. **Unused import**: dropped `BINARY_OPS` from `shaders.rs`'s bin_ops import
   (only `FLOAT_BINARY_OPS`/`binary_wgsl` are used there).

Verification (main agent): `cargo check -p tract-wgpu --lib` clean;
`cargo clippy -p tract-wgpu --lib -- -D warnings` exit 0;
`cargo check -p cam-tract --all-targets` (consumes the vendored crate via the
workspace `[patch]`) clean; `cargo test -p cam-tract --lib` 27/27 with the
PackedRgb golden checksum unchanged.

Planned: integer-chain fusion (after on-device validation of the standalone
integer dispatch path); upstream PR of the kernel additions to sonos/tract.


Each patch is documented in its own commit; this README is updated to describe
them as they land. Patches are deliberately small so they can be rebased onto a
newer `tract-wgpu` by re-copying the crate and re-applying them.

## Upstream

File the corresponding kernel additions to sonos/tract in parallel
(non-blocking); this vendor exists so softisp is not blocked on upstream.
