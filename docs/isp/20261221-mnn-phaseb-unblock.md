# MNN phase-B unblock: how the worker's AHB frames reach the unified zero-copy API

**Status:** design study — docs-only, no code change. Recommends closing MNN phase B
as a **documented exception (option c) now**, keeping option (a) (an optional
AHB-pointer field on `IspIoBuffer`) as the sanctioned follow-up with explicit
trigger conditions, and rejecting option (b) (a dma-buf fd import in MNN) as a
phase-B unblock: the production Adreno ICD does not expose
`VK_EXT_external_memory_dma_buf`, so an fd import would be dead code on the
device (evidence in §4.4).
**Branch:** `agent-mnn-phaseb-design` @ `8ecc6f77` (worktree
`~/worktree/mnn-phaseb-design`). Docs-only; not pushed; landing is the main
agent's job (AGENTS.md §1.10).
**Location:** `docs/isp/` — co-located with the zero-copy design records it
builds on (`docs/isp/20261220-unified-zero-copy-api-design.md`,
`docs/isp/20261220-tract-ahb-zero-copy-feasibility.md`,
`docs/isp/20261220-burn-zero-copy-output-audit.md`).

**Tag convention** (as in the 20261220 design doc): `VERIFIED` = read in this
worktree's sources, file:line cited · `INFERRED` = shape read, not
runtime-tested · `NEEDS-DEVICE-TEST` / `UNVERIFIED` = requires a device run or
an unverifiable-from-source claim, flagged in §8.

---

## 1. The problem

Phase A of the MNN engine's adoption of the unified zero-copy API is landed
(`593c6f41`..`8483384f`; ROADMAP entry `docs/overview/ROADMAP.md:3104-3105`):
the pure routing plan `cam-rust/cam-isp/src/mnn_io_plan.rs` and the `mnn`-gated
executor `cam-rust/cam-isp/src/mnnengine/io.rs` consume `cam_types::isp_io::{IspIo,
IspIoBuffer}` at `IspEngine::process_with_io` (VERIFIED:
`mnnengine/mod.rs:1038-1040`). The contract phase A established:

- **empty `io`** → the legacy `process` path, byte-identical
  (`mnnengine/io.rs:50-52`);
- **`Host` (memfd) handles** → the logged host-copy fallback: input fd mapped
  for the frame into `p.buf`/`p.input_buffer`, output pwritten
  (`mnnengine/io.rs:54-147`, `mnn_io_plan.rs:279-316`);
- **`Device` (dma-buf) handles** → explicit `Unsupported`, never a silent host
  copy (`mnn_io_plan.rs:179-190`);
- **fenced handles** → `Unsupported` (MNN has no fence-wait FFI;
  `mnn_io_plan.rs:235-245`);
- **legacy-field mixes** (`io.input` + `input_ahb`, `io.output` +
  `output_buffer`/`output_ahb`) → `InvalidInput` (`mnn_io_plan.rs:90-97`,
  `143-158`).

**Phase B** (the worker side — "the worker builds `IspIo` for MNN … and calls
`process_with_io`", ROADMAP `:3104`) is BLOCKED (ROADMAP `:3106`, VERIFIED
entry). The blocking facts, all re-verified for this study:

1. The anw worker holds the camera frame as an **`AHardwareBuffer` pointer**
   (`RawFrame.ahb: Option<AhbRef>`, `anw/src/camera/frame.rs:37`,
   `78-96`) and the output display slot as an AHB too (`AhbOutputSlot`,
   `anw/src/ahb_output.rs`), with the frame's host copy as a fallback
   (`RawFrame.data`, `frame.rs:23`).
2. MNN's zero-copy import FFI takes an **`AHardwareBuffer*`**, not an fd:
   `mnn_import_ahb_as_device_memory(interpreter, session, void* ahb, tensor_name,
   read_only)` (`cam-rust/cam-isp/mnn_sys/mnn_wrapper.cpp:1274-1356`). It
   validates the pointer via `ahb_capacity_bytes` → `AHardwareBuffer_describe`
   (`mnn_wrapper.cpp:96-111`, `1304-1307`) and rejects anything that is not a
   real AHB (`mnn_wrapper.cpp:1299-1307`: "otherwise MNN treats a foreign
   pointer as device memory and crashes in `VulkanBufferFromAHB::create`"). The
   dma-buf fd it reads from the AHB is **diagnostic only** — fetched then closed
   immediately (`mnn_wrapper.cpp:1330-1336`).
3. The unified handle is **fd-only**: `IspIoBuffer { fd, len, layout, backing,
   acquire, release }` (`cam-rust/cam-types/src/isp_io.rs:81-94`) — it carries
   no AHB pointer. This is the deliberate flat simplification `ec5d7a9c` landed
   (ROADMAP status `:98-110`; policy entry `:3171`).

So the worker cannot express "this camera AHB" as an `IspIoBuffer` without
losing the pointer MNN needs, and MNN's FFI cannot accept the fd the handle
carries. Meanwhile the **legacy path already works zero-copy for MNN in
production**: `ProcessParams.input_ahb`/`output_ahb` (`Option<AhbBinding>`,
`cam-rust/cam-isp/src/engine.rs:231-243`; `AhbBinding` = raw AHB pointer +
fence tokens + row stride, `cam-rust/cam-types/src/lib.rs:426-449`) feed the
staged path's AHB import (`mnnengine/staged.rs:156-199`, `724-797`), which
imports the AHB as Vulkan device memory. That is what the worker uses today
(`anw/src/pipeline_runner/worker.rs:1099-1111`, `1243-1256`).

The question this doc answers: **how should phase B be unblocked — bend the
type (a), bend MNN (b), or document the exception (c)?**

---

## 2. Current contract, end to end

### 2.1 The fd-universal policy and where it came from

The policy (ROADMAP `:3171`, user design direction 2026-12-20) keeps the
zero-copy API uniformly fd-based, with a three-rung ladder: (1) dma-buf fd +
`IoBacking::Device` → GPU zero-copy (the TOP preference; "AHB
`AHardwareBuffer_getNativeHandle` / Linux dma-heap / V4L2 `VIDIOC_EXPBUF`"),
(2) memfd fd + `IoBacking::Host` → the preferred host fallback, (3) raw
mmap/pointer → memfd-ified at the boundary (`IspIoBuffer::memfd`,
`isp_io.rs:112-181`, logged per conversion). The design record
(`docs/isp/20261220-unified-zero-copy-api-design.md:193-235`) states the
honesty rule: **only rung 1 is zero-copy**; and the unification principle:
memfd is the same fd-handle family as dma-buf minus the dma-buf ioctls, so ONE
fd-based API — the buffer IS an fd, mmap is an internal CPU step on the fd.

Two facts from the policy's own text matter for this study:

- The policy's rung 1 is defined as the **fd** (`AHardwareBuffer_getNativeHandle`
  → fd), and the design doc's backend table (`:185-190`) lists AHB as a
  *backend* with its own constructor (`IspIoBuffer::ahb(ptr, len, fences)`) —
  the original design anticipated an AHB-native construction path. The
  fd-only simplification (`ec5d7a9c`) collapsed the `IoMem` enum but the AHB
  backend row survived as "best-effort Android backend" (desideratum 3,
  `:66-74`). The landed type, however, has **no** AHB field — the fd-only
  simplification is the current contract, and the policy entry already records
  the consequence: **"MNN is the one engine the Device rung cannot yet serve"**
  (ROADMAP `:3106`).
- The policy is a **recent deliberate decision** (landed 2026-12-20, one day
  before this study). Bending it is a user-level call, not an implementation
  detail — the doc must weigh that explicitly (§3.2, §7).

### 2.2 MNN's import path: what exists, and what it does with fences

Rust FFI: `mnn_sys.rs:186-196` declares `mnn_import_ahb_as_device_memory` and
`mnn_rebind_ahb_device_memory`. The C++ side (`mnn_wrapper.cpp:1274-1356`):

1. resolves the tensor (input or output by name),
2. validates the pointer is a real AHB and big enough (`ahb_capacity_bytes`,
   tensor `usize()`),
3. rejects a tensor that already has device memory ("AHB must be bound before
   resize", `mnn_wrapper.cpp:1322-1328`),
4. fetches the dma-buf fd **for diagnostics only** and closes it
   (`mnn_wrapper.cpp:1330-1336`),
5. marks the tensor `tensor->setDevicePtr(ahb, MNN_MEMORY_AHARDWAREBUFFER)` and
   drops any host MemObj so the next `resizeSession` acquires through
   `VulkanBackend` (`mnn_wrapper.cpp:1338-1358`).

`MNN_MEMORY_AHARDWAREBUFFER = 14` is an **upstream** MNN enum value
(`~/MNN/include/MNN/MNNForwardType.h:55`; present at the CI pin `91de780e` —
VERIFIED via `git show`). The import branch itself is the **fork's**:
`VulkanBackend::onAcquire` checks the flag and imports via
`VulkanBufferFromAHB` (fork tree `~/MNN/source/backend/vulkan/buffer/backend/
VulkanBackend.cpp:295-306` `VulkanAhbMemObj`, `:351-380` the `onAcquire` AHB
branch; fork commits `2d32dc9da` "zero-copy display — import the published
display AHardwareBuffer" and `436226bc8` "bind AExternalBuffer per tensor
instead of a global"). `VulkanBufferFromAHB::create`
(`~/MNN/source/backend/vulkan/component/VulkanBuffer.cpp:126-227`) does
`vkCreateBuffer` + `VkExternalMemoryBufferCreateInfo(ANDROID_HARDWARE_BUFFER)`
+ `VkImportAndroidHardwareBufferInfoANDROID` (`:197`) + dedicated allocate +
bind.

**Fence story (VERIFIED absence):** the import is a pure memory bind — no
acquire-fence wait, no release-fence signal, no `vkQueueWaitIdle` for fences
anywhere in `VulkanBufferFromAHB::create` or the `onAcquire` branch. The
staged path only *warns* when a fence fd rides a binding
(`mnnengine/staged.rs:368-374`: "input AHB acquire fence fd {} is not waited
by the MNN Vulkan path yet"). The worker compensates structurally: the camera
acquire fence is waited by the synchronous `AImageReader_acquireLatestImage`
before the frame reaches the worker (`anw/src/camera/mod.rs:77-92`), the output
slot is ordered by the lease/CPU-window lock (`ahb_output.rs:756-777`,
worker.rs:1145-1161), and the bindings carry `-1/-1` fence placeholders with a
generation counter (`worker.rs:1109`, `ahb_output.rs:731`). The camera-AHB
*direct* input binding is additionally **opt-in** (`INPUT_AHB` flag, default
off — `anw/src/runtime_config.rs:15-24` + `cam-types/src/runtime_config.rs:56-69`
absent→disabled) precisely because of the un-waited-fence zero-inference risk
(`anw/src/pipeline_runner/mod.rs:331-347`).

**What MNN's Vulkan backend does NOT have (VERIFIED by grep):** any dma-buf fd
import. `VkImportMemoryFdInfoKHR` / `VK_EXT_external_memory_dma_buf` appear in
the fork tree only in the vendored Vulkan *header*
(`~/MNN/source/backend/vulkan/vulkan/vulkan_core.h:8448-8453`, `:11063-11065`);
no `.cpp` under `source/backend/vulkan/` references them. There is no
`mnn_import_dmabuf_*` entry point in the wrapper, no fd-based memory flag, and
no fence-passing machinery.

### 2.3 The worker's MNN path today (the reality phase B must preserve)

`anw/src/pipeline_runner/worker.rs` (VERIFIED):

- **Output (default-on):** the display slot is an `R8G8B8A8` image AHB
  (`ahb_output.rs:715-717`); `OUTPUT_AHB` is enabled unless explicitly disabled
  (`ahb_output.rs:103-128`, `152-155`). Per frame the worker takes the slot
  lease, opens the CPU window (`begin_worker_window`), and sets
  `params.output_buffer = Some(cpu_mapping)` + `params.output_ahb =
  Some(binding)` (worker.rs:1243-1256; `slot.buffers()` at `ahb_output.rs:727-741`
  returns the AHB binding + the CPU mapping). The staged path imports the AHB
  into the output tensor and the GPU writes the display straight into it
  (`staged.rs:57` `zero_copy = p.output_buffer.is_some()`, `:64-79` the AHB
  binding gate, `:724-797` `mnn_run_ahb_output` with the `-10` lost-binding
  fallback). The frame's pixels live in the AHB (`external_data`), and the
  presenter imports/consumes the slot (`Done.ahb`, worker.rs:1399-1410).
- **Input (default host staging; AHB opt-in):** by default (`INPUT_AHB` off) no
  input slot exists and MNN runs the per-frame host upload (`copyFromHostTensor`
  from the staged `p.buf` bytes). With the flag on, the worker stages frame
  bytes into a pooled **BLOB-format** AHB input slot (`AhbInputSlot`,
  `anw/src/ahb_input.rs:144-182` — format 0x21, which MNN's importer accepts)
  and binds it as `input_ahb` + `input_buffer` (worker.rs:1112-1122), removing
  the slot→GPU copy but **keeping** the camera→slot staging copy. Binding the
  camera's *own* AHB directly is further gated by the format latch
  `mnn_input_ahb_ok` (worker.rs:761-772): RAW16 camera AHBs are rejected by
  MNN's packed-INT32 input, so production RAW16 cameras never bind the camera
  AHB directly (worker.rs:748-760 comment).
- **Call shape:** the worker uses the MNN-specific staged trio
  `prepare`/`run_prepared`/`process_staged` (worker.rs:695-713, 1356-1364;
  `staged.rs:14`, `343`, `1339-1345`) with `PrepareParams` equality reuse —
  not the trait's `process_with_io`. `MnnEngine::process` itself routes through
  `process_staged` (`staged.rs:1347-1365`), so phase A's `process_with_io`
  executor ends up in the same staged machinery per call.

The worker builds **no** `IspIo`/`IspIoBuffer` for any engine today (VERIFIED:
grep finds zero references in `anw/`). "Burn is the first consumer"
(ROADMAP `:3104`) means Burn adopted the API *at the engine boundary*
(`cam-burn/src/engine.rs:1189-1199`); the worker-side adoption is exactly what
phase B would add.

### 2.4 The extension matrix — the fact that decides option (b)

Device-verified driver probe on the target device (ROADMAP `:968-971`):
Adreno 618/642L-class ICD advertises `ahb=yes`, `external_fd=yes`,
**`dma_buf=no`**. Corroborated three ways (VERIFIED):

- ROADMAP `:1333-1336`: "the Adreno vendor ICD exposes
  `VK_ANDROID_external_memory_android_hardware_buffer` but **not**
  `VK_EXT_external_memory_dma_buf`; Mesa Turnip is the opposite."
- `anw/src/wgpu_ahb.rs:488-497`: "an AHB can only be imported through its
  dma-buf fd (**which the Adreno driver refuses**)".
- `cam-rust/cam-burn/src/engine.rs:1267-1270`: "The Adreno GPU on this device
  does not expose `VK_EXT_external_memory_dma_buf` (the direct-vulkan device
  tests skip on `supports_dma_buf`), so a dma-buf fd cannot be imported as GPU
  memory."

The dma-buf fd route works on **Turnip** (ROADMAP `:1626-1632`: direct Vulkan's
RAW16 fd zero-copy path, device-measured 0.571/0.895 ms/run) and is the
expected route for Linux V4L2 — but **not** on the production Adreno device,
where the AHB-handle import is the only working external-memory path.

### 2.5 The other engines' I/O seams (who could use an AHB field)

- **Burn** (`cam-burn/src/engine.rs:1283-1400` `io_mapped_params`): maps each
  fd for the frame; `Host` → `input_buffer`/`output_buffer`; `Device` → an
  `AhbBinding` whose `ptr` is the **mmap of the fd, NOT an AHB handle**
  (`:1320-1333`), with an explicit warning: "Never hand this binding to MNN's
  AHB import" (`:1322-1328`). The doc at `:1265-1282` names the exact fix
  shapes this study evaluates: "(a) a platform-specific AHB handle alongside
  the fd in the handle (an extra optional field or a handle variant), or (b) an
  AHB→fd bridge at the boundary that also yields the AHB handle for import."
  Burn's GPU zero-copy input would consume a real AHB through anw's
  `wgpu_ahb::import_ahb_buffer` (`wgpu_ahb.rs:64-286`, which already has both
  the AHB route and the dma-buf fd fallback `:89-203`) — but that route is
  gated on the B2b Adreno validation (PAUSED, ROADMAP).
- **Tract** (`cam-tract/src/engine.rs:1095` `process_with_io`): fd-native —
  the fd + `IoBacking::Device` is "the canonical zero-copy handle"
  (`:1592`), input TODO at `:1477-1488` (AHB direct feed via exotic-storage
  passthrough, gated on the same B2b device validation). Tract has **no AHB
  import path** and gains nothing directly from an AHB pointer field; what it
  needs is the AHB→fd extraction the policy's rung 1 already describes.
- **Direct Vulkan** (C++): has its own fd import (`dv_supports_dma_buf_external_memory`,
  `cam-rust/cam-vulkan/direct_vulkan/direct_vulkan.cpp:2704`) that works where
  the driver exposes dma_buf (Turnip), with the AHB-import path opt-in
  (`docs/build/20261130-shim-freedreno-session-oom.md:600-625`).

### 2.6 Build topology: whose MNN is which

- **Device/local builds use the fork**: `scripts/build_mnn_libs.sh:23-26`
  resolves `MNN_ROOT` to `~/MNN` (the user's tree — upstream MNN plus
  softisp-specific commits, VERIFIED `git log`: `2d32dc9da`, `436226bc8`,
  `b2f05a51b`, ISP shader/fuse commits, on top of upstream `3ee10d52c`);
  `cam-rust/cam-isp/build.rs:16-25` falls back to `$HOME/MNN` for headers/libs.
  A fork change means the user rebuilds `~/MNN` (their infrastructure).
- **CI builds upstream**: `.github/workflows/ci.yml:127-205` (and the
  `rust-test-mnn` job from `:391`) clones `github.com/alibaba/MNN.git` at the
  pinned sha `91de780ededafd9212cd333da1bacf9aa45e6adb` — chosen because it is
  "the last revision with the wrapper's API and without the android-only
  include" (ci.yml:137-142). CI's MNN has **neither** the fork's AHB-import
  branch **nor** any fd import; CI's MNN tests are CPU/hermetic (no GPU).
- Consequence: any new import path in the fork is **compile-gated by CI only
  if the wrapper compiles against upstream headers**, and is **runtime-gated
  only on a Turnip device** (the one driver that would exercise an fd import).
  The production Adreno path stays the fork's AHB import, which CI cannot run.

---

## 3. Option (a): `IspIoBuffer` grows an optional AHB-pointer field

### 3.1 Shape

```text
IspIoBuffer {
    fd:      i32,            // unchanged: the dma-buf fd (Device) or memfd (Host)
    len:     usize,
    layout:  IoLayout,
    backing: IoBacking,
    acquire: SyncFenceToken,
    release: SyncFenceToken,
    ahb:     Option<AhbBinding>,   // NEW: the AHardwareBuffer* + fences + row_stride,
                                   // set iff the handle is an Android AHB-backed
                                   // Device buffer; None for every other producer
}
```

`AhbBinding` is already `Copy`, std-only, and lives in cam-types
(`lib.rs:426-449`), so `IspIoBuffer` stays `Copy` and dependency-free
(the module's platform-agnostic contract, `isp_io.rs:15-17`). The field is
`None` for memfd handles, dma-heap/V4L2 dma-bufs, and every existing
construction — all existing code paths are untouched by construction.

### 3.2 Does it violate the fd-universal policy?

Honest answer: **it bends the simplification, but not the ladder.**

- The policy's ladder (§2.1) governs *which handle a producer builds* — the
  fd remains the handle; rung 1 is still "dma-buf fd + `Device`". An optional
  AHB sidecar does not introduce a second handle family; it attaches the
  platform-native object *behind* the fd (the AHB's own dma-buf fd fills the
  `fd` field — `AHardwareBuffer_getNativeHandle`, exactly rung 1's named
  extraction). The design doc's backend table (`:185-190`) already lists AHB
  as a backend with a native construction path; the fd-only simplification
  removed the `IoMem` enum, not the AHB backend.
- What it *does* break is the "engine only ever sees an fd" purity that
  `ec5d7a9c` established (ROADMAP `:98-110`): on Android, an engine would
  again see a pointer. That purity is a **recent deliberate user decision**,
  so the bend needs explicit user sign-off — this study recommends asking for
  it only when a consumer exists (§7).
- Precedent inside the codebase: Burn's `TODO(zero-copy-api)`
  (`cam-burn/src/engine.rs:1322-1328`) names this exact fix shape — "(a) a
  platform-specific AHB handle alongside the fd in the handle (an extra
  optional field or a handle variant)". The ROADMAP phase-B-blocked entry
  (`:3106`) lists it first. So (a) is the codebase's own sanctioned direction,
  not a novel bend.

### 3.3 Which engines benefit

- **MNN (directly):** the plan maps an AHB-bearing handle onto the legacy
  `input_ahb`/`output_ahb` fold — the executor sets the legacy fields from the
  handle instead of mmapping, and the staged path's existing AHB import runs
  unchanged. This is the *only* engine whose FFI needs the pointer.
- **Burn (future):** its `Device` branch could carry a real AHB for GPU import
  (`wgpu_ahb::import_ahb_buffer`) instead of today's CPU-view binding — but
  that is gated on the B2b Adreno validation, and Burn's current CPU-view fold
  already works for its host-decode path. Benefit: real GPU zero-copy input
  once B2b clears; until then, dormant.
- **Tract (indirect):** no AHB import path; it needs AHB→fd, which the sidecar
  makes trivial *at the boundary* (the producer extracts the fd from the AHB
  it already holds — the sidecar then documents the provenance). No direct
  consumer.

### 3.4 What breaks in the boundary memfd-ification

Nothing: `IspIoBuffer::memfd` (`isp_io.rs:112-181`) stays exactly as is —
pointer/mmap buffers are still memfd-ified + logged, and the result carries
`ahb: None`. The sidecar is only set by AHB-native producers (anw's camera
AHB, the output slot). The memfd-ification study (ROADMAP `:3174-3176`) is
unaffected.

### 3.5 Memory safety and the fence story

- **AHB lifetime:** the sidecar is a non-owning pointer — the same contract as
  `AhbBinding` itself ("The AHB slot owns the buffer and the sync fds",
  `lib.rs:424-425`) and `SyncFenceToken` (`lib.rs:356-360`). The worker owns
  the camera AHB via `AhbRef` (`AHardwareBuffer_release` on drop,
  `camera/frame.rs:89-96`) and the output slot via the lease
  (`ahb_output.rs:791-799`); both outlive the `process_with_io` call exactly
  as they outlive today's `process` call. The handle adds no lifetime
  obligation the legacy fields did not already carry.
- **Lock ownership:** unchanged — the worker owns the CPU windows
  (`CameraAhbLock`, `pipeline_runner/mod.rs:349-399`; slot
  `begin_worker_window`/`begin_gpu_window`, `ahb_output.rs:756-777`). The
  engine never locks.
- **Fences:** the handle's `acquire`/`release` tokens carry what the legacy
  `AhbFenceTokens` carry today — in practice `-1/-1` placeholders + generation
  (worker.rs:1109, ahb_output.rs:731). MNN's plan keeps rejecting *valid*
  fence fds (`mnn_io_plan.rs:235-245`) because MNN has no fence-wait FFI; the
  ordering story stays the structural one (synchronous acquire wait + lease +
  CPU window), unchanged by (a). (a) does **not** fix the un-waited-fence gap
  — that is a separate P2b-class item (ROADMAP; `staged.rs:368-374`).

### 3.6 The MNN plan/executor mapping — and the output-side wrinkle

**Input side (clean):** a new plan route (e.g. `IoInputRoute::Ahb`) fires when
`io.input` carries `ahb: Some(binding)`. The executor folds
`p.input_ahb = Some(binding)` (no mmap, no host copy) — exactly the binding
the worker builds today at worker.rs:1106-1110. `p.buf` still carries the
host fallback bytes (the staged path's host-upload arm), so an import failure
degrades exactly as today (`staged.rs:174-179` warn → host upload). The
legacy-mix guard already covers it: `io.input` + a caller-supplied
`params.input_ahb` stays rejected (`mnn_io_plan.rs:90-97`) — the handle *is*
the binding now, so the fold sets the field and the guard's job is to catch a
caller passing both.

**Output side (the wrinkle, VERIFIED):** MNN's AHB *output* mechanism is gated
on `output_buffer`, not on `output_ahb`:

- `staged.rs:57`: `let zero_copy = p.output_buffer.is_some();`
- `staged.rs:64-79`: the output AHB binding is computed only when
  `zero_copy && p.output_ahb.is_some_and(...)`;
- `staged.rs:102-116`: `output_buffer` supplies `out_ptr`/`max_out` — the
  `-10` lost-binding fallback (`staged.rs:767-797`) writes the frame through
  that CPU pointer;
- `staged.rs:724`: `output_row_stride` comes from `output_ahb.row_stride`.

The worker sets **two different pointers** today: `output_buffer` = the slot's
CPU mapping (`allocation.map()`, `ahb_output.rs:736-739`) and `output_ahb` =
the AHB handle (`:728-733`). An `AhbBinding` sidecar carries only the AHB
handle. Three ways to close the gap, in increasing cost:

1. **Executor-side mmap of the handle's dma-buf fd** to reconstruct the CPU
   window pointer. Technically plausible (the slot's own CPU window *is* an
   mmap of that fd via `AHardwareBuffer_lock`) but **UNVERIFIED**: double-mapping
   a gralloc dma-buf with different cache attributes than the lock's mapping is
   subtle on Adreno, and the fallback writer would touch the same pages through
   a second VMA while the worker's window is open. Rejected as the primary
   route; flagged if anyone proposes it.
2. **A second pointer in the sidecar** (e.g. `ahb_cpu: Option<(*mut u8, usize)>`):
   faithful but grows the pointer baggage the fd-only simplification removed —
   the sidecar becomes "two pointers + fd", which is exactly the shape
   `ec5d7a9c` collapsed. Weakest version of (a).
3. **A scoped staged-path refactor**: gate the AHB output on
   `p.output_ahb.is_some() || p.output_buffer.is_some()`, and when
   `output_buffer` is absent, let the `-10` fallback degrade to the pool path
   (host copy) instead of writing through a CPU window. Honest and keeps the
   sidecar to one pointer — but it edits the hot staged path (`staged.rs:57`,
   `102-116`, `724-797`), which is the most behavior-sensitive code in the
   engine, and needs the full phase-A treatment (logic review + device test).

Whichever closes the output side, **the input-side mapping is clean and
independent** — an input-only (a) (io.input carries the AHB, output stays
legacy) passes every existing plan guard today, because the conflict checks
fire only when the *corresponding* io side is present (`mnn_io_plan.rs:86-167`).
That is the minimal (a) shape if a consumer appears that only needs input.

### 3.7 Worker code under (a) — sketch

Touchpoints (file:line = today's code the sketch replaces/extends):

```text
worker.rs:1099-1111  camera AHB input binding  → build io.input:
                        IspIoBuffer {
                            fd: ahb dma-buf fd (AHardwareBuffer_getNativeHandle,
                                cf. wgpu_ahb.rs:40-53 ahb_fd),
                            len: frame.ahb_capacity_bytes,
                            layout: { width, height, stride: desc row stride, RawSensor },
                            backing: Device,
                            acquire/release: NONE (placeholder, as today),
                            ahb: Some(AhbBinding::new(ahb.ptr(), capacity, tokens)),
                        }
                        params.input_ahb stays None (the handle carries it)
worker.rs:1112-1122  pooled BLOB slot input    → same shape, ahb = slot binding
                        (slot.buffers(), ahb_input.rs:175-182); the staging copy
                        (ahb_input.rs:144-162) is unchanged
worker.rs:1243-1256  output slot               → build io.output with ahb = slot
                        binding; output_buffer: depends on the §3.6 choice
                        (route 3: drop it; routes 1/2: carry it)
worker.rs:1356-1364  staged call               → mnn.process_with_io(&params, &io)
                        (loses the worker's PreparedFrame reuse — process_with_io
                        → process → process_staged re-prepares per call; the pool
                        makes prepare cheap but the resize-check flow changes),
                        OR a new io-aware staged variant run_prepared_io
cam-rust/cam-isp/src/mnn_io_plan.rs            → new IoInputRoute/IoOutputRoute
                        arms + the AHB validation (reuse reject_dead_handle's
                        guards on the fd side; the AHB pointer is validated by
                        the wrapper's describe check, mnn_wrapper.cpp:1304)
cam-rust/cam-isp/src/mnnengine/io.rs           → the fold: set p.input_ahb/
                        p.output_ahb from the handle; skip the mmap/pwrite routes
cam-rust/cam-isp/src/mnnengine/staged.rs       → only under §3.6 route 3
```

Cost summary: cam-types field + plan/executor routes (moderate, hermetic
tests extend `mnn_io_plan.rs`'s 29 tests), the staged wrinkle (route 3:
moderate-hot), worker rewiring (moderate), **plus a device test** (the AHB
import + output path is device-only behavior). Zero byte-wise gain for MNN
(§6) — the value is API uniformity + the future Burn GPU-input consumer.

---

## 4. Option (b): MNN grows a dma-buf fd import

### 4.1 What it would take

1. **MNN fork C++ (net-new — nothing exists, §2.2):** a `VulkanBufferFromFd`
   mirroring `VulkanBufferFromAHB::create` but with
   `VkExternalMemoryBufferCreateInfo(DMA_BUF_EXT)` +
   `vkGetMemoryFdPropertiesKHR` + `VkImportMemoryFdInfoKHR(DMA_BUF_EXT)` +
   dedicated allocate (the recipe anw already runs for Turnip,
   `wgpu_ahb.rs:89-203`), a `VulkanBackend::onAcquire` branch on a **new**
   memory flag, and a wrapper entry
   `mnn_import_dmabuf_as_device_memory(interpreter, session, fd, size,
   tensor_name)`.
2. **A new `MNN_MEMORY_*` enum value:** `MNN_MEMORY_AHARDWAREBUFFER = 14` is
   taken (`MNNForwardType.h:55`); a fd import needs its own flag (e.g. 15+).
   **Fork-hygiene trap:** if `mnn_wrapper.cpp` references the new value, CI's
   upstream-pin build (ci.yml:143-148) fails to compile — the wrapper would
   have to spell the value as a raw integer with a comment, or the CI pin must
   move to the fork (which CI deliberately does not do: the pin comment,
   ci.yml:137-142, exists because upstream's API shape is what the wrapper
   targets).
3. **Rust FFI** (`mnn_sys.rs` declaration) + **plan/executor mapping**:
   `Device` handles route to the new FFI instead of `reject_device_side`
   (`mnn_io_plan.rs:179-190`); the executor passes `buffer.fd` + `buffer.len`.
4. **Device test on Turnip** — the only driver that would exercise it.

### 4.2 What the MNN Vulkan fork already supports

The external-memory *plumbing* exists, but only for AHB: `VulkanBufferFromAHB`
(`VulkanBuffer.cpp:126-227`) proves the fork can create dedicated-allocate
external-memory buffers and bind them to tensors (`VulkanBackend.cpp:351-380`).
The fd route shares ~80% of that shape (same dedicated-allocate + bind
structure, different import struct + properties call). So the C++ effort is
moderate **for someone who owns the fork** — but it is still net-new code in a
tree outside this repo (§4.4).

### 4.3 The fence story

Identical to the AHB path: **none**. `VkImportMemoryFdInfoKHR` import carries
no fence; fence *signalling* would need `VkMemoryGetFdInfoKHR` export +
`vkQueueSubmit` wait/submit2 semaphores, which MNN's Vulkan backend does not
implement anywhere (VERIFIED: no fence-fd export in the fork's Vulkan
backend). The current AHB path "just imports" (§2.2), and (b) would too —
(b) improves nothing on ordering. The phase-A `reject_fences` guard
(`mnn_io_plan.rs:235-245`) would still be load-bearing for fenced handles.

### 4.4 Risk: the production device cannot use it

**Decisive (VERIFIED, §2.4):** the Adreno ICD does not expose
`VK_EXT_external_memory_dma_buf` (device probe `dma_buf=no`, ROADMAP `:968-971`;
"the Adreno driver refuses", `wgpu_ahb.rs:493-494`; burn's BLOCKED note,
`cam-burn/src/engine.rs:1267-1270`). An MNN fd import would be **dead code on
the production device** — the worker would still need the AHB path there, so
(b) does not unblock phase B on Adreno; it adds a second import path for
Turnip/V4L2 targets only.

Additional risks:

- **Fork ownership:** the change lands in `~/MNN` (user infrastructure;
  rebuilt by `scripts/build_mnn_libs.sh:23-26`). The repo cannot ship it; the
  user must rebuild and redeploy libs before any device test.
- **CI blind spot:** CI builds upstream `91de780e` (ci.yml:143-148) — the new
  path is compile-gated at best (and only with the raw-integer workaround,
  §4.1.2), never runtime-gated (CI's MNN tests are CPU/hermetic; no GPU, no
  Turnip runner).
- **Vendor-patch hygiene:** (b) does not touch `vendor/` (the cubecl/tract
  patches), but it shares the same class of problem — an out-of-repo tree the
  build depends on. Flagged per the task constraint: any `vendor/` proposal
  would need the vendor-patch hygiene rule applied; `~/MNN` needs at least the
  same discipline (pin + documented delta), and today its delta lives only in
  the fork's commit history.

### 4.5 Worker code under (b) — sketch

```text
worker.rs:1099-1111  → build io.input with fd = AHardwareBuffer_getNativeHandle
                        fd (wgpu_ahb.rs:40-53), backing: Device, ahb: None —
                        the fd IS the handle
worker.rs:1243-1256  → same for the output slot fd
mnn_io_plan.rs       → Device handles route to the new FFI instead of
                        reject_device_side; extent guards unchanged
mnnengine/io.rs      → call mnn_import_dmabuf_as_device_memory per frame
                        (or at prepare time, mirroring staged.rs:156-199)
+ worker-side capability check: the engine/device must advertise dma_buf
  support (cf. direct_vulkan's supports_dma_buf, cam-vulkan/src/engine.rs:118-121)
  or Adreno frames fall back to the legacy AHB path anyway — i.e. the worker
  carries BOTH paths in production
```

The capability check is the killer: on Adreno the worker keeps the legacy AHB
path *and* grows the fd path — two import mechanisms for one engine, for a
device that can only use one of them.

---

## 5. Option (c): MNN stays on the legacy AHB path; the unified API gets a documented exception

### 5.1 What phase B becomes

Phase B for MNN closes as **not applicable**: the worker keeps
`input_ahb`/`output_ahb` (worker.rs:1099-1111, 1243-1256 — unchanged), and the
unified API carries a documented engine-specific exception: *MNN's Device rung
is served by the legacy AHB-pointer fields; `process_with_io` serves MNN's
`Host` handles and rejects `Device`/fenced handles honestly.* Optionally, a
capability flag on the engine (e.g. `IspEngine::io_support()` returning which
backings the engine consumes — a defaulted, object-safe method beside
`process_with_io`, `engine.rs:524-535`) lets future callers query instead of
probing — but with the worker building no handles today (§2.3), the flag has
no current consumer and is optional polish, not a prerequisite.

### 5.2 How much of phase B's value remains

- **For MNN, byte-wise: nothing was ever on the table.** The legacy AHB path
  is already zero-copy on both sides it covers (output: default-on AHB import;
  input: opt-in AHB import / pooled-slot staging). Phase B under any option
  re-expresses the same bytes; the gain is API uniformity and future-engine
  readiness, not performance (§6 quantifies).
- **The plan/executor layer is not dead weight.** Phase A still: (1) serves
  `Host` (memfd) handles for every caller that has them (tests, benches,
  non-AHB callers, the future V4L2/dma-heap producers); (2) rejects `Device`
  and fenced handles with errors that *name the gap* (`mnn_io_plan.rs:179-190`,
  `235-245`) — the honest-rejection layer the fd-universal policy demands
  ("never a silent host copy that would let the caller believe zero-copy
  happened", `mnn_io_plan.rs:17-19`); (3) guards the legacy mixes. Under (c)
  all of that stays live.
- **The exception is already half-documented:** the rejection message itself
  says "The zero-copy path stays on the legacy input_ahb/output_ahb fields
  until the handle carries the AHB pointer (the AHB handle gap)"
  (`mnn_io_plan.rs:184-187`), and the ROADMAP records "MNN is the one engine
  the Device rung cannot yet serve" (`:3106`). (c) formalizes what the code
  already says.

### 5.3 What the extraction cut implies

The C2 cut moves the phase-A files verbatim: `mnn_io_plan.rs` →
`cam-mnn/src/io_plan.rs`, `mnnengine/io.rs` → `cam-mnn/src/engine/io.rs`
(`docs/architecture/BACKEND_EXTRACTION_PLAN.md:386-394`, `:423-424`,
`:557-568`, `:655-657`; ROADMAP `:3111-3114`). Sequencing consequences:

- **(c) touches none of those files** → C1-C4 proceed immediately, unaffected.
  The ROADMAP already unblocks the cut ("execution starts after the zero-copy
  landing (done)", `:45-47`).
- **(a)/(b) change those files** → if they land before C2, the cut moves the
  modified files (a pure move — fine, no semantic collision); if C2 lands
  first, the change happens inside `cam-mnn` (also fine, but the ROADMAP phase
  entries and this doc's citations would point at post-cut paths). Either
  order works; **(c) is the only option that makes the ordering question
  disappear**, because it changes no code.
- If (a) is adopted later, doing it **after C2** is slightly cheaper: the
  cam-types field + the `cam-mnn/src/io_plan.rs` route land in one crate
  boundary instead of straddling cam-isp/cam-mnn mid-cut.

### 5.4 Worker code under (c) — sketch

No worker change for MNN. The only possible additions:

```text
engine.rs (cam-isp)   → optional: IspEngine::io_support() defaulted method
                        (e.g. IopSupport { host: true, device_dma_buf: false,
                        device_ahb_legacy: true }) — no current consumer
mnn_io_plan.rs        → none (the rejection message already documents the
                        exception; optionally reword to cite this doc)
ROADMAP               → the phase-B entry (:3106) resolves to "closed as
                        documented exception"; the fd-policy entry (:3171)
                        gains the named-exception note
```

---

## 6. The zero-copy gap that remains under every option

Quantifying the frame paths in the app today (all VERIFIED):

| Path | Today's mechanism | Copies | Under (a) | Under (b) | Under (c) |
|------|-------------------|--------|-----------|-----------|-----------|
| MNN output (default-on) | AHB import, GPU writes the slot AHB (`staged.rs:724-797`) | **0 host copies** | same (handle-carried) | fd import — **refused on Adreno** | same (legacy) |
| MNN input, default (`INPUT_AHB` off) | host staging: `copyFromHostTensor` from `p.buf` | **1 host copy/frame** (~10 MB at 4K RAW16) | unchanged — the sidecar does not touch the default | unchanged | unchanged |
| MNN input, opt-in pooled slot (`INPUT_AHB` on) | stage camera bytes → BLOB slot (`ahb_input.rs:144-162`), import slot AHB | 1 copy (camera→slot) | same (slot handle carries its AHB) | fd import of the slot fd | same |
| MNN input, opt-in direct camera AHB | import camera AHB (tight RAW16 only; format-latched, worker.rs:761-772) | 0 copies, **fence risk** (opt-in because of it, mod.rs:331-347) | same — the sidecar does not fix fences | fd import — refused on Adreno | same |
| Burn input/output | legacy pointer fields (worker.rs:1081-1097 CPU lock; 1243-1256 windows) — worker builds no `IspIo` | as today | future: real AHB for GPU import (B2b-gated) | unchanged | unchanged |
| Tract | engine-boundary `process_with_io` exists; worker does not call it | n/a (no worker consumer) | AHB→fd provenance only | fd route (Turnip/V4L2) | n/a |

Key findings:

1. **No production frame flows through `IspIo` today** — the worker builds no
   handles (§2.3). "Burn is the first consumer" is an engine-boundary fact,
   not a worker fact. Phase B is the first moment any frame could ride the API.
2. **MNN's dominant remaining copy is the default input host staging**, and
   *no option removes it*: it exists because MNN's packed-INT32 input rejects
   padded RAW16 camera AHBs (worker.rs:748-760) and the direct-camera-AHB arm
   is fence-risky and opt-in. (a)'s sidecar does not change the RAW16 rejection
   or the fence posture; (b)'s fd import is refused on Adreno; (c) changes
   nothing. Removing that copy is a graph-format question (an INT32-head graph
   that accepts strided RAW16, or a GPU de-stride head), not an API question.
3. **The `Device` rung's lossy boundary is real but engine-shaped:** memfd-ified
   external buffers are host-only by design (GPU cannot bind shmem —
   `isp_io.rs:9-13`, design doc §3 "Can the GPU work with mmap?"), and on
   Adreno even a true dma-buf fd cannot be GPU-imported (§2.4). The only
   Adreno zero-copy currency is the AHB handle — which is exactly why the
   fd-only type cannot serve MNN's Device rung without the sidecar (a), and
   why (b) is dead code here.
4. **Device-fd vs AHB producers in anw:** none today (no `IspIo` construction).
   The future Device-fd producers are the policy's rung-1 names: AHB
   `getNativeHandle` fds (anw), dma-heap/ION (cam-hal-linux — not yet wired to
   `ProcessParams`, design doc §6 item 7), V4L2 `VIDIOC_EXPBUF`. The AHB
   sidecar (a) would make the anw producer self-describing; the fd alone does
   not.

---

## 7. Recommendation

**Recommendation: (c) now — close MNN phase B as a documented exception; keep
(a) as the sanctioned, trigger-gated follow-up; reject (b) as a phase-B
unblock.**

Rationale, in order of weight:

1. **Phase B's byte-wise value for MNN is zero under every option** (§6): the
   legacy AHB path is already the zero-copy path MNN can use on this device.
   The decision is therefore purely about API shape and policy — it should be
   made on cost and future-need, not on performance promises.
2. **(b) cannot serve the production device** (§4.4): Adreno refuses dma-buf fd
   import; (b) adds a second, device-dead import path plus a fork-only enum
   that breaks the CI upstream-pin compile unless worked around, and is only
   testable on Turnip. It is future-proofing for a target the app does not
   have, at fork-maintenance cost. **Reserved**: if a Turnip or V4L2 production
   target ever appears, (b) becomes worthwhile — and even then (a) remains the
   Adreno path, so (b) would be an addition, never a replacement.
3. **(a) is viable and pre-sanctioned but bends a one-day-old deliberate
   decision for a future consumer** (§3): the sidecar is the fix shape Burn's
   own TODO names (`cam-burn/src/engine.rs:1322-1328`), the input-side mapping
   is clean, and the output side has a scoped-close path (§3.6 route 3). But
   its only current beneficiary is Burn's GPU AHB input — which is itself
   paused on the B2b Adreno validation — and bending "engine only ever sees an
   fd" deserves explicit user sign-off rather than a phase-B side effect.
4. **(c) ships the truth at zero cost and unblocks the extraction cut
   immediately** (§5): the code already documents the exception (the rejection
   message, `mnn_io_plan.rs:184-187`; the ROADMAP, `:3106`); phase A stays
   load-bearing (Host fallback + honest rejections + mix guards); the C1-C4
   cut proceeds with no ordering dependency on this decision.

### Migration sequence

1. **Now (this study's outcome, docs-only):** record the exception —
   ROADMAP phase-B entry (`:3106`) resolved as "closed as documented
   exception; MNN's Device rung = legacy `input_ahb`/`output_ahb`"; the
   fd-universal policy entry (`:3171`) gains the named-exception note with the
   Adreno `dma_buf=no` evidence; the extraction entry (`:3111-3114`) notes
   that C2 is unaffected by the phase-B decision. (Main agent lands; this
   doc is the trail.)
2. **Unblocked by (1):** the C1-C4 extraction cut proceeds on schedule
   (`BACKEND_EXTRACTION_PLAN.md`), moving the phase-A files verbatim.
3. **Trigger for (a)** — adopt the sidecar when *any* of:
   - B2b (tract/Burn Adreno external-memory AHB import) clears device
     validation and Burn's GPU AHB input becomes active work (its
     `io_mapped_params` Device branch then wants the real handle);
   - a second AHB-native engine appears (e.g. an MNN successor, or a
     Vulkan-native engine that imports AHB handles);
   - the user explicitly wants the worker's MNN path re-expressed through
     `IspIo` for uniformity (the input-only shape, §3.6, is the minimal
     landing).
   Land it **after C2** (inside `cam-mnn/src/io_plan.rs`) unless the cut has
   not started; the cam-types field is cut-agnostic.
4. **Trigger for (b)** — a Turnip or V4L2 production target appears. Then it
   is an *addition* to the (a)-served Adreno path, with the fork delta pinned
   and documented (§4.4 hygiene), and CI's pin decision revisited then.

### ROADMAP entries this updates

- `:3106` (phase B BLOCKED) → resolved: closed as documented exception; the
  (a)/(b) analyses and triggers recorded here.
- `:3171` (fd-universal policy) → named exception: "MNN's Device rung is the
  legacy AHB-pointer path; the sidecar fix (a) is trigger-gated, the fd
  import (b) is reserved for dma_buf-capable targets (Adreno: none)."
- `:3111-3114` (extraction) → ordering note: phase-B decision does not gate
  C1-C4; a later (a) lands post-cut.
- Cross-reference (no edit needed): `cam-burn/src/engine.rs:1265-1282`
  already names fix shapes (a)/(b); this doc is the study behind them.

### What it unblocks

- The extraction cut (C1-C4) — no dependency on any phase-B code decision.
- An honest, tested status for MNN's unified-API adoption: Host handles work,
  Device handles are rejected with a message that names the gap and the two
  fix shapes — which is exactly what the fd-universal policy's honesty rule
  asks of an engine the Device rung cannot serve.
- A clean trigger list for (a)/(b), so neither is re-litigated from scratch
  and neither lands as a side effect of unrelated work.

---

## 8. Assumptions and UNVERIFIED list

Subagent constraint: no `cargo build/check/test/clippy` from this worktree
(docs-only); all Rust/C++ claims below are source reads, tagged as noted.

1. **UNVERIFIED (device behavior):** the Adreno `dma_buf=no` probe result is
   cited from ROADMAP `:968-971` and three corroborating source comments
   (§2.4) — read, not re-run. If the device driver ever gains the extension,
   (b)'s calculus changes (it would become a Turnip-*and*-Adreno option); the
   trigger list in §7 covers re-evaluation.
2. **UNVERIFIED (fork build):** `~/MNN` builds and the fork's AHB import works
   on the device — trusted from the ROADMAP/commit history and the production
   zero-copy claims; not rebuilt or run here.
3. **INFERRED (CI compile gate):** that a fork-only `MNN_MEMORY_*` value in
   `mnn_wrapper.cpp` would break CI's upstream-pin compile — inferred from
   ci.yml:143-148 (upstream pin) + the wrapper's `#include` of MNN headers;
   not compile-tested (no cargo runs allowed).
4. **INFERRED (§3.6 route 3):** that gating the AHB output on
   `output_ahb.is_some()` with a pool fallback is behavior-preserving for the
   existing worker (which always sets `output_buffer` alongside) — read from
   `staged.rs:57-116`, `724-797`; would need the phase-A treatment + device
   test if (a) is ever adopted.
5. **UNVERIFIED (§3.6 route 1, rejected):** the double-mmap cache-coherence
   question on Adreno gralloc dma-bufs — flagged, not investigated; the route
   is rejected on principle, not on a tested failure.
6. **VERIFIED (line numbers):** all file:line citations are from this
   worktree at `8ecc6f77`; the task brief's `mnn_wrapper.cpp:1217-1299`
   reference predates the current tree — the function is at `:1274-1356` here
   (the fd-diagnostic block at `:1330-1336`). `~/MNN` citations are from the
   user's fork tree (master, clean).
7. **Assumption:** the fd-universal policy and `IspIoBuffer`'s fd-only shape
   are recent deliberate user decisions (ROADMAP `:98-110`, `:3171`, dated
   2026-12-20) — treated as such; any bend (option a) is flagged for explicit
   user sign-off rather than assumed.
8. **Assumption:** no `vendor/` change is proposed by any option; (b)'s MNN
   fork change is user infrastructure (`~/MNN`), flagged with the same
   out-of-repo-tree discipline §4.4 describes.
