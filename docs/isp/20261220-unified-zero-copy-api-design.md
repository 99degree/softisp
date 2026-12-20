# Unified zero-copy I/O API design: one API for input + output, AHB as best-effort backend

**Status:** design record — the API has since LANDED in code (`cam-types/src/isp_io.rs`) and the follow-up branch simplifies it to the **flat, fd-only `IspIoBuffer`** (no `IoMem` enum / `Ptr` / `offset`: the buffer IS an fd; external raw mmap/pointer buffers are memfd-ified at the boundary via `IspIoBuffer::memfd`, logged). The fd-only code changes are UNVERIFIED (subagent constraint: no `cargo build/check/test/clippy` run, no `cargo fmt`); central verification is the main agent's job.
**Branch:** `agent-zero-copy-api-design` @ origin/master `620eb305` (worktree `zero-copy-api-design`); fd-only simplification: `agent-zero-copy-api-simplify` (worktree `zero-copy-api-simplify`).
**Location:** `docs/isp/` — co-located with the zero-copy design records it builds on
(`docs/isp/20261219-zero-copy-architecture.md`,
`docs/isp/20261220-tract-ahb-zero-copy-feasibility.md`,
`docs/isp/20261220-ahb-output-zero-copy-probe.md`) and cited by the ROADMAP
PENDING zero-copy block. It can graduate to `docs/architecture/` at landing if
the API is adopted repo-wide; nothing in this doc depends on that move.

**Tag convention:** `VERIFIED` = read in this worktree's sources, file:line cited
· `INFERRED` = shape read, not runtime-tested · `NEEDS-DEVICE-TEST` = requires
an Adreno 642L device run.

---

## 1. The problem

Zero-copy I/O today is **AHB-specific and engine-specific**, and the user
wants the opposite: **one API for input and output**, used by the zero-copy
and the non-zero-copy paths where possible, platform-agnostic (not AHB-based)
with AHB supported as the best-effort Android backend so non-Android paths
(V4L2 dma-buf, host buffers) share the same API.

Current state (VERIFIED file:line):

- `ProcessParams` carries **four parallel buffer fields** —
  `input_buffer: Option<(*mut u8, usize)>` (engine.rs:210),
  `output_buffer: Option<(*mut u8, usize)>` (engine.rs:224),
  `input_ahb: Option<AhbBinding>` (engine.rs:231),
  `output_ahb: Option<AhbBinding>` (engine.rs:238) — plus `output_format`
  (engine.rs:240). `AhbBinding{ptr, len, fences}` lives in cam-types
  (cam-types/src/lib.rs:425-429). There is **no single type** for "a buffer
  the engine may read or write with zero copy when possible".
- The boundary trait `IspEngine::process(&ProcessParams) -> IspResult<IspFrame>`
  (cam-isp/src/engine.rs:454-509) never changes shape; I/O arrives only through
  `ProcessParams`, so the API must enter through there to keep every engine
  and the `as_any`/cross-.so contract (engine.rs:526-530 comment) intact.
- **Engine seams are inconsistent** (READ the code, not assumed):
  - tract (`cam-tract/src/engine.rs`): `frame_tensor` (engine.rs:1363-1479)
    reads `p.buf` and **ignores** `input_buffer`/`input_ahb` entirely
    (feasibility doc §2, verified); `frame_from_output` (engine.rs:1490-1554)
    decodes to a fresh host `Vec<u8>`; `IspFrame.external_data` (the existing
    zero-copy output escape hatch, cam-types/src/frame.rs:201-204) is never
    set. TODO markers: input engine.rs:1384-1395, output engine.rs:1166-1175.
  - MNN (`cam-isp/src/mnnengine/staged.rs`): consumes `input_ahb`/`output_ahb`
    via staged input (staged.rs:64-183, 726-761) with its own `zero_copy`
    flag and `OutputHome` enum (layout.rs:44-69).
  - Burn (`cam-burn/src/pipeline/exec.rs:192-204`): `input_ahb` requires a
    paired `input_buffer`; `output_ahb` requires `output_buffer` unless
    `wgpu`; `cam-burn/src/engine.rs:664-667` passes the four fields straight
    through to the Burn `ProcessParams`.
  - cpu/direct_vulkan: direct_vulkan has its own RAW16 AHB shader path
    (profile/chain/head.rs:44-46 comment, cited in zero-copy architecture
    §10); cpu is host-based.
- **No non-Android path into the same API:** cam-hal-linux has a V4L2 adapter
  (cam-hal-linux/src/lib.rs:18-24, feature-gated) and a dma-heap/ION allocator
  (cam-hal-linux/src/dmabuf.rs:127-151), but neither builds `ProcessParams` or
  wires a dma-buf/fd into the engine boundary (grep found no `ProcessParams`
  usage in cam-hal-linux). A host-buffer path similarly has no type.
- The ROADMAP tail records this as the PENDING zero-copy follow-up
  (user directive 2026-12-20) with code marker `TODO(zero-copy-api):` at
  `cam-isp/src/engine.rs:154-165`.

Desiderata from the directive:

1. **One API, input + output** — not a parallel zero-copy-only path; the
   non-zero-copy path uses the same type where possible (host-backed fallback).
2. **Not AHB-based** — no `AHardwareBuffer`, no wgpu, no V4L2 in the type
   itself; platform-agnostic so the same API compiles and runs on host/linux.
3. **AHB as best-effort backend** — Android's camera AHB is the preferred
   zero-copy backend where the device supports it; other backends (dma-buf,
   host) work through the identical handle type.

---

## 2. Proposed API

### 2.1 Name and shape (LANDED, then simplified to fd-only)

Shared type in cam-types (see §4 for the home). The landed shape is **flat and
fd-only**: the buffer IS an fd. memfd and dma-buf are the same fd-handle family
(a memfd is a dma-buf-shaped fd *minus the dma-buf ioctls*), so the earlier
`IoMem` enum (`Ptr { addr, len }` | `Fd { fd, offset, len }`) collapsed: no
enum, no `Ptr` variant, no `offset` (dma-buf/memfd fds start at 0; an offset
can be re-added if a case ever needs it). External raw mmap/pointer buffers
are **memfd-ified at the boundary** (`IspIoBuffer::memfd`, logged — see the
§3 external-mmap normalization note), so the engine only ever sees an fd, and
the GPU cannot use mmap/memfd directly (dma-buf fd import is the zero-copy
path).

```text
IoBacking ::= Host | Device          // Host = memfd: mmap/CPU access (engine copies)
                                     // Device = dma-buf: zero-copy eligible (GPU import)
IoLayout  ::= { width, height, stride, format: FrameFormat }
                                     // engine interprets per its graph input contract
IspIoBuffer {
    fd:      i32,                    // dma-buf fd OR memfd — the universal handle
    len:     usize,                  // buffer extent (bytes)
    layout:  IoLayout,               // dimensions/stride/format
    backing: IoBacking,              // THE flag — the sole engine branch:
                                     //   Device = dma-buf → GPU import; Host = memfd → mmap/CPU
    acquire: SyncFenceToken,         // reuse cam-types fence tokens (lib.rs:360-364)
    release: SyncFenceToken,         // generation semantics at lib.rs:380-382
}
```

Construction:

- dma-buf fds (`backing: Device`) are built by the producers — anw AHB
  `AHardwareBuffer_getNativeHandle`, Linux dma-heap/ION, V4L2 `VIDIOC_EXPBUF`.
- `IspIoBuffer::memfd(data, layout) -> Host` — the boundary helper: creates a
  memfd, writes `data` into it, logs one line per conversion (size +
  "mmap→memfd"). This is how a caller raw mmap/pointer/slice buffer enters the
  API (linux/android; `memfd_create`).
- `IspIo::default()` / `None` — absent; engines fall back to today's `p.buf`
  path (byte-identical default).

### 2.2 How the zero-copy path produces and consumes it

**Input:** the HAL/allocator (anw on Android, cam-hal-linux on V4L2) constructs a
`Device`-backed `IspIoBuffer` from the native handle and hands it to the engine via
`ProcessParams`. The engine binds the memory as its graph input tensor backing
**without a host memcpy** when `backing == Device`:

- tract: `frame_tensor` gains an arm — when `input_io` is `Device`-backed and matches
  the verbatim INT32 `[1,1,H,W/2]` gpu_split head contract, wrap the memory through
  the existing exotic-storage passthrough `wrap_external_tensor` (no tract fork;
  feasibility doc §3 Branch 1, VERIFIED against registry sources). The GPU reads the
  AHB/dma-buf memory directly; the `upload_bytes=10057068` per-frame host upload
  disappears (telemetry figs trusted from the directive).
- MNN: staged input maps the `Device`-backed AHB into its existing
  `input_ahb` staging (staged.rs:164-183).
- Burn: `exec.rs` consumes `input_io` first; the `input_buffer`+`input_ahb` pairing
  (exec.rs:192-196) becomes one fd + `backing: Device` value.

**Output:** symmetric. A `Device`-backed `IspIoBuffer` is the output target; the
engine packs the display straight into it (GPU pack into an AHB-backed output
buffer, mirroring burn's `wgpu_pack.rs` — feasibility doc §4 item 1, INFERRED for
tract), hands back a descriptor via `IspFrame.external_data`
(cam-types/src/frame.rs:201-204), and the presenter imports the same buffer on its
own device. No per-frame host readback, no per-frame alloc.

### 2.3 How the non-zero-copy path uses the SAME API

`ProcessParams.input_io`/`output_io` may be `Host`-backed or simply `None`:

- `None` (default): every engine keeps today's behavior byte-identical — tract reads
  `p.buf` (engine.rs:1398-1479), `frame_from_output` host-decodes
  (engine.rs:1490-1554), MNN/Burn take their current paths. **This is the shared
  pipeline's byte-identical default; zero-copy is opt-in per frame.**
- `Some(IspIoBuffer { backing: Host, … })` (a memfd): same type, same engine entry
  point, but the engine treats it as a host source/sink — the fd is mmap'd/read for
  CPU access (the internal CPU-access step on the fd) and memcpy'd into the owned
  input tensor / host decode into the returned `IspFrame.data` (`FrameBytes`,
  cam-types/src/frame_bytes.rs:46-99).
  No engine branches on "is this a zero-copy call vs a normal call"; it branches on
  `backing`, which is the same check for Android and non-Android.

So there is **not** a `process_zero_copy()` alongside `process()`: one `IspEngine::process`
(engine.rs:509), one `ProcessParams`, one buffer type, two backing modes.

### 2.4 How engines bind it

Engines opt in incrementally (§5). At the boundary each engine does:

```
if let Some(io) = &p.input_io  { bind io.fd as input tensor per io.backing }
else                           { legacy p.buf / p.input_buffer path (today) }
if let Some(io) = &p.output_io { write display into io.fd per io.backing → IspFrame.external_data }
else                           { host decode → IspFrame.data (today) }
```

The fence tokens ride with the buffer: the engine waits `acquire` before GPU reads
the input (CORRECTNESS gap today — VERIFIED absence at cam-types/src/lib.rs:391-428,
wgpu_ahb.rs, worker.rs:648-652) and signals `release` when the output is consumable
(presenter owns the release side; fence ownership between inference and display is
undefined today — §6).

---

## 3. Backend mapping — one API, three backends

| Backend | Platform | Construction | Zero-copy? | Status |
|---------|----------|--------------|------------|--------|
| **AHB** (best-effort, Android) | Android camera HAL3 | `IspIoBuffer::ahb(ptr, len, fences)`; imported as wgpu buffer/texture via `import_ahb_buffer` (anw/src/wgpu_ahb.rs:57-68, `pub(crate)` — INFERRED exposure gap; cam-tract is dlopen'd `libcam_tract.so`, engine_loader.rs:41, no ash/wgpu-hal dep, cam-tract/Cargo.toml:13-23) or `import_ahb_texture` for the presenter image path | YES — GPU reads/writes the AHB directly | NEEDS-DEVICE-TEST: Adreno external-memory AHB import (feasibility doc §6 Step 0) |
| **dma-buf** | V4L2/linux | `IspIoBuffer::fd(fd, offset, len, fences)`; cam-hal-linux dma-heap/ION allocator (cam-hal-linux/src/dmabuf.rs:127-151, VERIFIED exists); Vulkan import via the `VK_EXT_external_memory_fd` + `VK_EXT_external_memory_dma_buf` route already in wgpu_ahb.rs:100-114 (dma-buf fallback, statically present) | YES (device import) | NEEDS-DEVICE-TEST: runtime fd import on the target GPU; V4L2 adapter (cam-hal-linux/src/lib.rs:18-24) does not yet build ProcessParams |
| **host** | any (incl. non-Android) | `IspIoBuffer::host(ptr/slice, len)` or `None`; `backing: Host` → engine memcpy path | no (fallback) | VERIFIED shape: today's `p.buf`/`input_buffer` paths |

**Same API over each backend:** the engine never sees `AHardwareBuffer`, `dma_buf_fd` semantics beyond the plain `i32` fd, or wgpu types. The handle carries `fd` + `len` + `layout` + `backing` + fences; each backend's adapter translates its native handle into the handle at the edge (anw for AHB, cam-hal-linux for dma-buf, the boundary memfd helper for tests/desktop).

### Backend selection policy — fd-universal, memfd preferred (user direction 2026-12-20)

Keep the API uniformly **fd-based** ("universal fd api"). When obtaining a
buffer handle, prefer in this order:

1. **dma-buf fd + `IoBacking::Device`** — GPU zero-copy (the ideal, and the
   TOP preference). dma-buf is the universal interchange format across the
   whole stack — camera dma (AHB), gpu dma, display dmabuf, and
   stagefright/MediaCodec all share buffers as dma-buf — so end-to-end
   zero-copy is dma-buf. AHB `AHardwareBuffer_getNativeHandle` → fd, or Linux
   dma-heap / V4L2 `VIDIOC_EXPBUF`. Vulkan external-memory import; gated on
   the Adreno validation (B2b).
2. **memfd fd + `IoBacking::Host`** — the PREFERRED host fallback. A memfd is
   mmap-able for CPU access *and* carries an fd, so the handle stays fd-based
   instead of degrading to a bare pointer; `memfd_create` is a bare syscall
   (always available, unlike dma-buf, which needs dma-heap/ION + a driver that
   imports it). User: "if down to that [host path], memfd this mmap and use
   universal fd api."
3. **raw mmap/pointer buffer** — memfd-ified at the boundary
   (`IspIoBuffer::memfd`, logged), so the engine still only ever sees an fd;
   the bare-pointer API variant is gone in the fd-only simplification.

Honesty: only rung 1 is zero-copy; rungs 2–3 are copy-backed host fallbacks
(memfd is NOT GPU-importable — it is shmem host memory, a GPU can never bind it
as device memory). This is a backend-*selection* policy layered on
`IoBacking`; the fd-only `IspIoBuffer` has no `IoMem`, so the dual-address gap
the enum created (an `Fd` needing to carry the mmap address too) is gone — CPU
access on any handle is a mmap/read step on its fd. Tracked in the ROADMAP
(fd-universal backend policy PENDING).

**Unification principle (user 2026-12-20, LANDED as the fd-only `IspIoBuffer`):**
memfd belongs to the same fd-based handle family as dma-buf — a dma-buf-shaped
fd *minus the dma-buf ioctls*. So for the host fallback we **choose memfd over
a bare anon mmap**, keeping ONE fd-based handle (the buffer IS an fd — no
`IoMem` enum): mmap becomes an internal CPU-access step on the fd, not a
separate API variant — thus memfd, dma-buf, and even the mmap case all ride the
same API (raw mmap/pointer buffers are memfd-ified at the boundary; the
bare-`Ptr` API variant is gone). **Caveat:** a memfd does NOT carry dma-buf
semantics — the dma-buf ioctls (import/export/sync,
`VK_EXT_external_memory_dma_buf`) do not apply and must not be attempted on it.
The engine distinguishes by `IoBacking` (`Device` = dma-buf → GPU import;
`Host` = memfd → mmap for CPU, never dma-buf ioctls). That is fine and intended:
memfd is CPU/mmap-only by design.

**External-mmap normalization (user 2026-12-20, LANDED as `IspIoBuffer::memfd`):**
the unification extends to buffers the *outside world* supplies as a raw
mmap/pointer (the old `IoMem::Ptr` case) — the implementation **memfd-ifies them
at the boundary** (back the memory with a memfd) and hands the engine an fd, so
the engine's internal API is uniformly fd-based regardless of how the buffer
arrived. Turning a non-fd-backed anon mmap into a memfd means a copy —
acceptable, since the host path copies into the engine tensor anyway. Net: the
boundary helper accepts a slice for caller convenience, but the engine only ever
sees an fd (memfd). **The copy is acceptable (user confirmed 2026-12-20) — and
the boundary normalization logs every time it memfd-ifies + copies a caller
buffer** (one line per copy: size + "mmap→memfd"), so a copied host buffer is
distinguishable in the field from a true zero-copy dma-buf one (observability
for the accepted cost). Implemented in `cam-types/src/isp_io.rs`
(`IspIoBuffer::memfd`).

### Can the GPU work with mmap? — memory-access arrangement (2026-12-20)

**No — not directly.** GPU/Vulkan do not operate on raw mmap/host pointers; they
operate on device memory or imported external memory. Verified against the
codebase (wgpu 30.0.2, Cargo.lock) + the import path softisp actually uses:

- **Zero-copy GPU access = dma-buf/AHB fd import** — the path softisp uses
  (anw/src/wgpu_ahb.rs: `VK_ANDROID_external_memory_android_hardware_buffer`, with
  a `VK_KHR_external_memory_fd` + `VK_EXT_external_memory_dma_buf` fallback, via
  wgpu-hal `create_buffer_from_hal` + ash). This is the zero-copy route (camera
  AHB, dma-heap). VERIFIED (grep: this is the only external-memory path in use).
- **Host-memory import (`VK_EXT_external_memory_host`)** exists in Vulkan (import
  malloc-style host memory as device memory; on UMA/Adreno effectively zero-copy)
  but is **not exposed by wgpu's safe API** — it would need the same raw
  Vulkan/ash route wgpu_ahb.rs uses for dma-buf — has allocation requirements (not
  arbitrary mmap/memfd), and is **unused by softisp** (VERIFIED: grep finds no
  host-pointer import anywhere). A possible future path, not the primary one.
- **wgpu's safe API** = device buffers + host mapping (`map_async`/`poll`); the
  mapping is staging (a host↔device copy) — i.e. the host fallback (copy into a
  GPU buffer).

**Arrangement:** memfd/mmap buffers are host/CPU-only. The GPU cannot use them
directly — GPU access needs either (a) a copy into a dma-buf/GPU buffer (the host
fallback; the copy the user accepted + logged above), or (b) the niche
host-memory import (raw Vulkan). On UMA the practical zero-copy route is still
**dma-heap → dma-buf fd → Vulkan import** (host memory becomes dma-buf-backed at
allocation). This reinforces the backend ladder: dma-buf (GPU zero-copy) >
memfd/mmap (host CPU) — there is no way around the dma-buf/copy requirement for
mmap'd buffers.

### Output arrangement — the display dma-buf is allocated display-side-first (2026-12-20)

**Must the output be a dma-buf? Yes — but the engine does NOT allocate it, and
Vulkan does NOT allocate it as one.** The arrangement, in order:

1. **The display side allocates first.** The presenter (anw) allocates the
   display buffer — a gralloc AHB / dma-heap dma-buf — and owns its lifecycle
   (the pooled `AhbOutputSlot`).
2. **The engine IMPORTS it.** The output fd crosses to the engine as a
   `Device`-backed `IspIoBuffer` output; the engine imports that fd on **its
   own Vulkan device** (the same handle-level crossing as the input — §3
   cross-.so caveat) and GPU-writes the display into it via the **image-write
   path** (VkImage / `GPU_FRAMEBUFFER` usage — `AhbOutputSlot::new_graphics`).
3. **The presenter consumes the same dma-buf** (BufferQueue/scanout), ordered
   by the `release` fence the engine signals when the GPU write completes.

The dual-purpose `GPU_DATA_BUFFER` usage is **gralloc-blocked** (`GPU_DATA_BUFFER`
+ `GPU_SAMPLED_IMAGE`/`GPU_FRAMEBUFFER` on RGBA is rejected rc=1
BAD_PARAMETER — device-validated FAIL, §6 item 3 and the probe doc), so the
output MUST use the image-write route, not the storage-buffer pack path.
Summary: **allocated display-side-first, imported by the engine's Vulkan
device, GPU-written via the image path, consumed by the presenter — never
Vulkan-allocated, never engine-allocated.**

### Cross-.so caveat — how the API avoids it

Tract runs in dlopen'd `libcam_tract.so` (engine_loader.rs:41) with its own wgpu
context from `try_wgpu_context()` (cam-tract/src/engine.rs:1313); the presenter
runs in `libsoftisp.so` with its own `wgpu::Device`. The Burn-verified caveat
(20261219-presenter-device-isolation.md:52-64: `as_hal` compares `TypeId`s; two
statically-linked wgpu/wgpu-hal copies across `.so`s never share a `TypeId`) is
INFERRED to apply identically to tract (same shape, not re-run). Therefore:

- **The API must NOT require sharing a wgpu Device/Buffer across `.so`s.** `IspIoBuffer`
  is handle-level only (ptr/fd + layout + fences); no wgpu type leaks into
  cam-types/cam-isp.
- The AHB/dma-buf fd **is** the shared-memory crossing point: the engine imports
  the handle on its own device, the presenter imports the same handle on its own
  device via `wgpu_present::import()` (wgpu_present.rs:664-693, cited by the
  feasibility doc), and `acquire`/`release` fence tokens order the handoff.
- Output therefore round-trips through the AHB on the presenter's device — "handoff,
  not deferral" (feasibility doc §4 item 1) — and never a direct device-buffer
  hand-off across `.so`s (deprioritized, feasibility doc §6 Step 4).

---

## 4. Where it lives

**Type:** new module in **cam-types** — alongside `FrameBytes`
(cam-types/src/frame_bytes.rs:46-99) and `AhbBinding` (cam-types/src/lib.rs:425-429),
since it is the shared I/O boundary type. Reuses `SyncFenceToken`/`AhbFenceTokens`
(cam-types/src/lib.rs:360-419). Landed module: `cam-types/src/isp_io.rs`, holding
`IspIoBuffer`, `IoBacking`, `IoLayout`, `IspIo` (+ the `IspIoBuffer::memfd`
boundary constructor; no `IoMem` — the buffer IS an fd).
No wgpu/android/v4l2 dependencies in cam-types (keeps it platform-agnostic and
compilable on host/linux — INFERRED from cam-types' current dependency set;
check Cargo.toml at landing).

**ProcessParams** (cam-isp/src/engine.rs:169-245) gains
`input_io: Option<IspIoBuffer>` / `output_io: Option<IspIoBuffer>` sitting **beside**
the four legacy fields (`input_buffer`, `output_buffer`, `input_ahb`, `output_ahb`),
not replacing them at first. `PrepareParams` (engine.rs:294-307) gains matching
`input_generation`/`output_generation` from the io fences, mirroring
engine.rs:319-320. cam-isp owns the `ProcessParams` shape; cam-types owns
`IspIoBuffer`/`AhbBinding`/`FrameBytes`; anw owns AHB allocation; cam-hal-linux
owns dma-buf.

**`IspEngine::process` signature unchanged** (engine.rs:509) — the API enters
through `ProcessParams`, so the trait, `as_any`/`as_any_mut`, and object safety
(engine.rs:526-530 comment) need no change. `IspFrame.external_data`
(cam-types/src/frame.rs:201-204) is the existing output descriptor; output io maps
to it.

Relation to the four legacy fields: **generalize, don't abolish, incrementally.**
- Phase 1: io fields sit beside the legacy fields; engines check io first, legacy
  fields as fallback; byte-identical default.
- Later (separate change, after all callers — cam-ipa/context.rs:285-310, anw
  worker, cam-hal-linux — migrate): the legacy fields become convenience
  constructors over `IspIoBuffer` (`input_buffer` → `host`/`Ptr` with
  `backing: Host`, `input_ahb` → `ahb` with `backing: Device`) and may be
  deprecated. Removal only after every engine + caller consumes io, so no
  byte-identical regression risk.

---

## 5. Integration path (incremental; byte-identical default preserved)

Sequenced to the ROADMAP PENDING zero-copy block (2026-12-20) and the existing
`TODO(zero-copy)`/`TODO(zero-copy-api)` markers. At every phase the default
(`io == None`) is today's behavior — byte-identical for tract, burn, MNN, cpu;
zero-copy is opt-in per frame.

**Phase 0 (this doc):** design record; tag the `TODO(zero-copy-api):` marker at
cam-isp/src/engine.rs:154-165 as the unification point. No API change, no code.

**Phase 1 — type + boundary fields, no consumption:** cam-types `IspIoBuffer` +
constructors; `ProcessParams.input_io`/`output_io`; `PrepareParams` io generations.
All engines ignore io fields (or treat `Some` as unimplemented-error until their
phase). Verified per engine feature combo at landing (`cargo check --all-targets`
and the feature matrix per AGENTS.md §1.10 — run by the main agent, not this
worktree).

> **BREAKING-CHANGE NOTE (verified, this branch):** `ProcessParams`
> (cam-isp/src/engine.rs:169) is constructed via **exhaustive struct literals at
> 61 sites** and **zero sites use functional-update syntax** (`..Default::default()`
> / `..ProcessParams::new()`). Breakdown:
> - cam-rust/cam-isp/src/manager.rs: 1 (lib)
> - cam-rust/cam-burn/src/engine.rs: 1 (lib)
> - cam-rust/cam-isp/tests/: 59 sites across 49 test files
>   (incl. 10 in test_mnn_engine.rs, 2 in probe_4k_perf.rs)
> - anw/: 0 literal sites (uses the `ProcessParams::new` builder — safe)
>
> Therefore adding `input_io`/`output_io` to `ProcessParams` is a **breaking
> change**, not a trivial additive step. Phase 1 requires EITHER:
>   (a) a coordinated update of all 61 sites in one change (lib + tests +
>       cam-burn, all touching `ProcessParams { … }`), or
>   (b) a non-breaking approach: keep `ProcessParams` untouched and pass the
>       zero-copy handle alongside it (a separate `Option<IspIoBuffer>` parameter
>       or a builder/wrapper), or `#[non_exhaustive]` + `Default` on
>       `ProcessParams` so existing literals keep compiling.
>
> Recommendation: **(b) non-breaking** for Phase 1. Rationale: (a) is a
> multi-crate, 61-site coordinated change that touches 49 test files and two
> engine crates — high blast radius for a "no engine consumption" phase, and
> any missed site is a silent compile failure. (b) keeps `ProcessParams`
> byte-identical, truly additive, and lets engines opt in incrementally without
> touching every caller. The cam-types `IspIoBuffer` foundation (this branch,
> Part B) is the safe first step regardless of which path is chosen; it compiles
> standalone and is consumed by nothing yet.

**Phase 2 — tract input (B2b, ROADMAP: PAUSED by the user, gate = device
validation):** `frame_tensor` arm for `Device`-backed io → `wrap_external_tensor`
verbatim INT32 `[1,1,H,W/2]` through the exotic-storage passthrough (feasibility
doc §3); `Host`/`None` → today's `p.buf` path (byte-identical). Adds acquire-fence
wait before the GPU reads the input (correctness item — §6). The B2a interim
(verbatim packed boundary, one `copy_from_slice` of identical bytes,
engine.rs:1418-1436) stays as the baseline.

**Phase 3 — tract output:** replace `frame_from_output`'s host `Vec<u8>` decode
(engine.rs:1490-1554) with a pack into `Device`-backed output io (GPU pack into
the AHB-backed output buffer, mirroring burn's `wgpu_pack.rs` — feasibility doc
§4 item 1, INFERRED for tract); `IspFrame.external_data` carries the descriptor;
`Host`/`None` → today's host decode (byte-identical). Output uses the
**image-write route** (VkImage/RGBA, `AhbOutputSlot::new_graphics`,
ahb_output.rs:400-403, behind `direct_vulkan`), **not** `GPU_DATA_BUFFER` — the
gralloc dual-purpose wall (`GPU_DATA_BUFFER` + image usage on RGBA rejected,
rc=1 BAD_PARAMETER, probe doc, device-validated FAIL). Cross-.so: the presenter
imports the same AHB on its own device (`wgpu_present::import()`, wgpu_present.rs:664-693);
no shared wgpu device (§3).

**Phase 4 — MNN:** staged.rs maps `Device`-backed io into its existing
`input_ahb`/`output_ahb` staging (staged.rs:64-183, 726-761); `Host` → today's
`copyFromHostTensor` path.

**Phase 5 — Burn:** `exec.rs` consumes `input_io`/`output_io` first (the
`input_buffer`+`input_ahb` pairing at exec.rs:192-196 becomes one io value);
legacy fields stay as fallback; byte-identical when io is absent.

**Phase 6 — cpu/direct_vulkan:** host io = today's path; `Device`-backed io
maps to direct_vulkan's existing RAW16 AHB shader path (head.rs:44-46 comment,
INFERRED via the zero-copy architecture doc §10).

**Phase 7 — callers migrate:** cam-ipa/context.rs:285-310 (already sets
`input_buffer`/`output_buffer` + `input_ahb`/`output_ahb` from AHB pointers),
anw worker (slot staging, worker.rs:1000-1064 cited by feasibility doc §4),
cam-hal-linux V4L2 (dma-buf backend constructs `io::fd`). Legacy fields deprecated
only after full migration; removal is a separate change, not part of this design.

---

## 6. Open questions + gating dependencies

| # | Question / dependency | Tag | Evidence |
|---|-----------------------|-----|----------|
| 1 | **Adreno external-memory AHB import** — run `import_ahb_buffer` (wgpu_ahb.rs:57) on a camera RAW16 AHB; confirm proc checks pass and the imported buffer is GPU-readable. **Gates both input branches and the output GPU window** (feasibility doc §6 Step 0). | NEEDS-DEVICE-TEST | proc checks exist statically (wgpu_ahb.rs:80-91); runtime import unproven on Adreno 642L. B2b PAUSED pending this (ROADMAP). |
| 2 | **Presenter consumption of an image-format (VkImage/RGBA) AHB** — Path B `present_ahb_raw` (ahb_display.rs:267-318, needs `ASurfaceControl`) vs swapchain-copy import (`wgpu_present::import()`:664-693 imports a buffer; image import unproven). Decide which presenter path consumes the slot AHB. | NEEDS-DEVICE-TEST | new_graphics exists behind `direct_vulkan` (ahb_output.rs:400-403, unused by tract — feasibility doc §9.4). |
| 3 | **gralloc dual-purpose wall** — `GPU_DATA_BUFFER` + `GPU_SAMPLED_IMAGE`/`GPU_FRAMEBUFFER` on RGBA rejected rc=1 BAD_PARAMETER (probe doc, device-validated FAIL). Output **must** use the image-write route, not the storage-buffer pack path; worker.rs:995-1006 keeps the pack path gated off for image slots. | VERIFIED (device result per probe doc) | probe doc `ahb-output-probe` matrix; `(a)` FAIL line. |
| 4 | **Cross-.so TypeId** — verified-shape for Burn (20261219-presenter-device-isolation.md:52-64), INFERRED for tract (same shape). Avoided by design (§3: handle-level API, per-device import); runtime presenter import of a tract-produced AHB still unproven. | INFERRED + NEEDS-DEVICE-TEST | engine_loader.rs:41 dlopen; engine.rs:1313 `try_wgpu_context`. |
| 5 | **Acquire/release fence ownership** — nobody waits `AhbBinding.fences.acquire` today (VERIFIED absence: cam-types/src/lib.rs:391-428; wgpu_ahb.rs; worker.rs:648-652). GPU could read the camera AHB before acquire signals; presenter must not scan out before tract's GPU write completes. | VERIFIED absence; fix required | correctness item, feasibility doc §5 / §9.3. |
| 6 | **`import_ahb_buffer` exposure** — `pub(crate)` in anw (wgpu_ahb.rs:57); cam-tract is dlopen'd (engine_loader.rs:41) with no ash/wgpu-hal dep (cam-tract/Cargo.toml:13-23) though it can reach `tract_wgpu::wgpu_context().device()` (tract-wgpu lib.rs:52,70). Move import to a shared crate (cam-engine-common — adds ash/wgpu-hal deps) or replicate in cam-tract. | INFERRED | main input-side implementation fork (feasibility doc §3.2(b)). |
| 7 | **cam-hal-linux V4L2 wiring** — V4L2 adapter + dma-heap/ION allocator exist (lib.rs:18-24, dmabuf.rs:127-151) but do not build `ProcessParams`; dma-buf backend construction (`io::fd`) is new work. | INFERRED | grep: no `ProcessParams` usage in cam-hal-linux. |
| 8 | **Byte-identity of the GPU pack** — output pack must match `frame_from_output`'s BGRA interleave + `clamp(0,255)` exactly (golden byte-identity; feasibility doc §4 output risk). | NEEDS-DEVICE-TEST | engine.rs:1520-1540 (pack loop), engine.rs:1112 (~6-16 ms post budget). |

---

## 7. Deliverable metadata + assumptions

- **Path:** `docs/isp/20261220-unified-zero-copy-api-design.md` (this file). Docs-only commit; explicit path; no push/land/rebase (landing is the main agent's job per AGENTS.md §1.10).
- **Verification:** UNVERIFIED + assumptions — no `cargo build/check/test/clippy` run from this worktree (subagent constraint); `cargo fmt` not needed for a doc.
- **ROADMAP:** one-line pointer merged into the PENDING zero-copy FOLLOW-UP bullet in `docs/overview/ROADMAP.md` (merge, never drop; no conflict markers).
- **Does not remove or weaken** any existing doc or code; all `TODO(zero-copy)`/`TODO(zero-copy-api)` markers remain in place.

**Assumptions:**
1. Telemetry byte figures (`upload_bytes=10057068`, `readback_bytes=2514336`) are trusted from the directive (device run rev `528e4f7b`); the telemetry infra is VERIFIED present (feasibility doc §2).
2. The cross-.so TypeId problem verified for Burn applies identically to tract — INFERRED, not re-run for tract (feasibility doc assumption 3).
3. `begin_gpu_window` (ahb_output.rs:508-517) correctly expresses "close the CPU window before the GPU write" — read from comments, not device-tested (feasibility doc assumption 3).
4. `IspIoBuffer` staying dependency-free in cam-types holds at landing; if cam-types pulls wgpu/android deps later, the type moves to cam-core (INFERRED fallback).
5. The dma-buf Vulkan fallback route in wgpu_ahb.rs:100-114 is statically present; runtime import on target hardware NEEDS-DEVICE-TEST (item 1/6 above).
