# 2026-12-10 — Burn Vulkan vs MNN: does the burn path out-perform MNN?

Status: bench complete on both Vulkan stacks; discriminator run complete
(mnn_vulkan black frame is driver-independent — see Analysis/Verdict).

Question: the burn engine (`cam-burn`) has had a `vulkan` feature since it
landed, but it was never enabled by the APK or exercised on-device
("Burn Vulkan remains an optional backend and is not enabled by the APK",
ROADMAP P2i). Two things need settling:

1. Does the burn Vulkan backend (cubecl/wgpu over the device libvulkan)
   actually build and run on the Adreno device?
2. If it does, can it out-perform the MNN path (`mnn_vulkan`, the app
   default) on the same workload?

## Method

One process, one synthetic frame stream, three backends — so all numbers
come from the same device, the same moment, and the same input:

* Harness: `anw/tests/bench_engine_backends.rs` (new, `#[ignore]`d —
  needs Vulkan + the bundled MNN runtime, so it stays out of the hermetic
  default suite).
* Workload: deterministic 1920x1080 RAW16 frame (gradient + checker),
  LITE profile, opset 21, 5 warmup + 20 timed `IspEngine::process()`
  calls per backend.
* Backends:
  * `burn_cpu` — cam-burn `BurnBackend::Cpu` (NdArray), the current
    burn baseline;
  * `burn_vulkan` — cam-burn `BurnBackend::Vulkan` (new `burn-vulkan`
    feature on `softisp-anw` → `cam-burn/vulkan`);
  * `mnn_vulkan` — `MnnEngine::new(MnnBackend::Vulkan)` with the app's
    engine-A setup (`set_normalizes_at_input`, `set_stats_enabled(true)`).
* Each row reports: `build()` wall time (model/session preparation),
  first-frame time (cold), average `process()` time, the engine-reported
  inner inference time, output mean, and a non-black guard. Every backend
  must produce a non-black frame or the bench fails.
* Run command (device, workspace root):

  ```text
  cargo test -p softisp-anw --features "burn burn-vulkan" \
    --test bench_engine_backends -- --ignored --nocapture
  ```

Feature wiring: `softisp-anw` gained `burn-vulkan = ["burn",
"cam-burn/vulkan"]` so the wgpu stack stays out of the default APK build
(`burn` alone still selects `burn_cpu`, per ROADMAP P2i).

Compile gate (local, aarch64): `cargo check -p cam-burn --features
vulkan --all-targets` — clean, no warnings.

## Results

The harness asserts non-black *before* printing its summary table, so the
`mnn_vulkan` rows never reach the table; the numbers below are the
per-backend `[bench]` lines from the two runs.

**Run A — Mesa Turnip** (`.tmp/bench_mesa1.log`; `mesa tier ready`,
`freedreno_icd.aarch64.json`, ICD 1.4.354, features `burn burn-vulkan`):

| backend | build ms | 1st ms | avg ms |
|---|---|---|---|
| `burn_cpu` | 1.5 | 241.1 | 235.75 |
| `burn_vulkan` | 109.4 | 1371.9 | 187.94 |
| `mnn_vulkan` | 731.2 | 115.3 | **90.98** → black-frame assert |

**Run B — vendor Adreno HAL** (`.tmp/bench_adreno2.log`; `HAL ready:
libsoftisp_vulkan_adreno.so (override)`, apiVersion 1.1.128, features
`burn` only — `burn-vulkan` is dropped because Diagnosis 3 shows the HAL
rejects cubecl's module):

| backend | build ms | 1st ms | avg ms |
|---|---|---|---|
| `burn_cpu` | 2.2 | 237.9 | 231.86 |
| `mnn_vulkan` | 837.1 | 184.5 | **74.36** → black-frame assert |

Derived:

* `burn_vulkan` (Turnip) is **2.07× slower** than `mnn_vulkan` on the same
  stack (187.94 vs 90.98 ms) and only **1.25× faster** than `burn_cpu`
  (235.75 ms). It never wins.
* `mnn_vulkan` is **1.22× faster on the Adreno HAL than on Turnip**
  (74.36 vs 90.98 ms) and **3.12× faster than `burn_cpu`** there.
* `burn_vulkan`'s cold first frame is 1371.9 ms (shader/pipeline compile),
  ~14× its steady state; `mnn_vulkan`'s build (731–837 ms) is a one-time
  model-convert + session cost.
* Every run ends in `mnn_vulkan produced a black frame`
  (`bench_engine_backends.rs:215`) on **both** stacks.

## Diagnosis: burn Vulkan SIGSEGV at first frame (2026-12-10)

The first device run did not produce timings: `burn_vulkan` built its block
chain (170–2200 ms depending on load) and **segfaulted on the first
`process()`**, after `burn_cpu` had completed normally.

Evidence trail (all on-device):

1. **Crash site** (gdb): `Thread "DSD-4-8192" SIGSEGV at PC=0x0` —
   `ash::device::Device::get_buffer_device_address`
   (`ash-0.38.0/src/device.rs:714`, `(self.device_fn_1_2.get_buffer_device_address)(...)`)
   called through a **null function pointer**, from
   `cubecl_wgpu::backend::vulkan::create_storage_buffer`
   (`vulkan.rs:287`), during `WgpuStorage::alloc` → first-frame memory
   reserve. `device_fn_1_2.get_buffer_device_address` was loaded as NULL.
2. **Driver ground truth** (`.tmp/vkver.c`, *Termux-linked* loader path —
   note this read the **Mesa/ICD stack**, not the bench's): device =
   **Adreno 7c+ Gen 3**, driver `0x6802007`, **apiVersion 1.3.354**;
   `VkPhysicalDeviceBufferDeviceAddressFeatures .bufferDeviceAddress = 0`
   **when queried from a Vulkan 1.0 instance**; `GDPA
   vkGetBufferDeviceAddress = NULL` (sanity: `vkBindBufferMemory`,
   `vkCreateFence` non-null). The bench's actual stack (wrapper → HAL,
   `.tmp/probe7.c` with `/system/lib64/libvulkan.so` and with the wrapper)
   reports **Adreno (TM) 642L, apiVersion 1.1.128** — see the second
   diagnosis below; both stacks fail the same way at the no-BDA call.
3. **cubecl's own query disagrees**: with `RUST_LOG=cubecl_wgpu=debug`,
   `Supported Vulkan features: … buffer_device_address: Some(…
   buffer_device_address: 1, …)` — **TRUE**, because wgpu creates a
   **Vulkan 1.3 instance** and Adreno gates core-1.2+ feature reports on
   instance API version. So cubecl's `has_required_features()` gate
   **passes**, `supports_vulkan_compiler = true`, `vk_storage = true`, and
   `create_storage_buffer` takes the raw-ash path that queries the address
   unconditionally.
4. **cubecl-wgpu 0.11.4 assumptions**: `create_storage_buffer` calls
   `device.get_buffer_device_address()` and allocates with
   `MemoryAllocateFlagsInfo::DEVICE_ADDRESS` with no availability check;
   `schedule.rs:198` later does `it.address.unwrap()` for
   `CompilerInfo::Vulkan`. The SPIR-V/Vulkan-compiler path is built on
   buffer-device-address existing *as a command*, not merely as a
   reported feature.
5. **The loader is not the culprit for the null**: `cam-rust/lib/libvulkan.so`
   *is* the softisp loader (643 probe strings, identical size to
   `libsoftisp_vulkan.so`; `libMNN_Vulkan.so` NEEDs `libvulkan.so`), and
   the built .so contains both the `vkGetBufferDeviceAddress` entry and its
   "null entry" message — so its `g_entries` lookup should return the
   wrapper (non-null). Which GDPA actually fed ash's
   `device_fn_1_2` table is being traced with gdb conditional breakpoints
   (`SOFTISP_VK_TRACE=1` resolve log + `gdpa.gdb`).

### Root cause (resolved 2026-12-10, proven by `.tmp/probe6.c` / `.tmp/probe7.c`)

The device reports **apiVersion 1.1.128** (`vkGetPhysicalDeviceProperties`,
through the system loader; wgpu's earlier "1.3" reading was the *instance*
version). `vkGetBufferDeviceAddress` is a **Vulkan 1.2 core** command, so:

| lookup (system loader, BDA ext + feature enabled) | result |
|---|---|
| `gdpa(dev, "vkGetBufferDeviceAddress")` (core name) | **NULL** — device is 1.1 |
| `gdpa(dev, "vkGetBufferDeviceAddressKHR")` (ext alias) | **non-NULL, call works** → returns `0x4000064000` |
| device dispatch slot #1312 (what the core-name trampoline jumps through) | **0x0** |

The chain into the SIGSEGV:

1. ash asks the **softisp wrapper's** `vkGetDeviceProcAddr` for the *core*
   name. The wrapper's `g_entries` table returns its own
   `vkGetBufferDeviceAddress` passthrough (always non-null — the table has
   no notion of device version).
2. The passthrough calls `resolve_device(dev, "vkGetBufferDeviceAddress")`:
   `g_gdpa(dev, name)` → **NULL** (loader correctly rejects a 1.2 core name
   on a 1.1 device) → the *silent instance-GIPA fallback* (added in
   `672879be`) calls `backend(g_instance, name)`, and the loader's instance
   GIPA **hands back a trampoline anyway** (instance GIPA answers by name,
   it does not gate on device version).
3. That trampoline does `ldr x8,[x0]; ldr x2,[x8,#1312]; br x2` — the
   device's dispatch slot for the core command was never populated because
   the loader rejected the command at GDPA level → **branch to 0x0 →
   SIGSEGV**.

So the feature *is* enabled and the command *is* usable — but only under
its **KHR alias**, which the loader resolves and dispatches correctly. The
wrapper never tries the alias; its instance-GIPA fallback converts a
correct "unsupported" answer into a jump through a null slot.

Fix (in `resolve_device`): when `g_gdpa` is available but returns null for
`name`, first retry `name + "KHR"` via `g_gdpa` (the promoted-extension
alias — only succeeds when the extension really is enabled, so it cannot
fabricate support); only then fall back to instance GIPA. Not a candidate:
faking/stubbing `vkGetBufferDeviceAddress` — the address is consumed by
`schedule.rs`, so a lie would corrupt kernels.

Probe results that nailed it (`.tmp/probe6.c`, `.tmp/probe7.c`, fork-isolated
child per call):

* system loader: core GDPA null, KHR GDPA non-null, **KHR call on a real
  bound buffer returns a valid address** (child survives);
* Termux Khronos loader (device reports 1.3.354): core GDPA non-null, core
  call works — consistent with the version gating;
* softisp wrapper today: hands back the instance-GIPA trampoline for the
  core name → child dies with signal 11 (the bench's exact crash).

The fix landed in both `vulkan_loader/softisp_vulkan_loader.cpp` and its
source of truth `scripts/gen_vulkan_loader.py` (the generator is what
`build-test-libs.sh` re-runs — a fix only in the generated file would be
silently reverted). Verified: `.tmp/probe7.c` through the rebuilt wrapper
resolves the core name via the KHR alias and the call returns a valid
address (`0x4000064000`); the bench then gets past buffer allocation
(`burn_vulkan: build done (83–186 ms)`) into the first frame.

## Diagnosis 2: device lost at the first compute pipeline (2026-12-10)

After the BDA fix the bench crashes deeper — in
`WgpuStream::write_mapped` (`cubecl-wgpu stream.rs:769`, `memcpy` into
`host_ptr + offset`), `si_addr` landing in a region with **no VMA at all**.
But that is a *consequence*, not the cause:

1. **The wgpu device was already lost.** The log carries
   `ERROR cubecl_wgpu::compute::device_poison: the wgpu device was lost
   (Unknown): Unexpected error variant (driver implementation is at fault)`
   before the crash; wgpu then destroys buffers and frees their memory,
   while cubecl's stream keeps a stale `host_ptr` and writes through it →
   use-after-free SIGSEGV.
2. **Why the device was lost** — captured by a new `SOFTISP_VK_TRACE`
   `VkResult` trace added to the loader generator (wgpu's message hides the
   code: it maps any non-OOM, non-`DEVICE_LOST` result to
   `DeviceError::Unexpected`, `wgpu-hal/src/vulkan/mod.rs:1669`):

   ```text
   [softisp-vulkan] vkCreateComputePipelines -> -13     # VK_ERROR_UNKNOWN
   ```

   The **first-ever** `vkCreateComputePipelines` (kernel `copy_kernel`,
   a trivial copy) fails with `VK_ERROR_UNKNOWN`; wgpu poisons the device
   and every later call is doomed.
3. **Device state was not the problem** (traced at `vkCreateDevice`):
   19 extensions enabled, including `VK_KHR_spirv_1_4`,
   `VK_KHR_shader_float_controls`, `VK_KHR_buffer_device_address`,
   `VK_KHR_vulkan_memory_model`; the pNext feature chain contains
   `PHYSICAL_DEVICE_BUFFER_DEVICE_ADDRESS_FEATURES` (1000257000) and
   `PHYSICAL_DEVICE_VULKAN_MEMORY_MODEL_FEATURES` (1000211000). Everything
   the module needs is enabled; no `null entry` messages anywhere.
4. **What the module requires**: the failing kernel's own log line —
   `collect_ver_cap_ext on spirv.module … Vulkan requires : <v1.4,
   [Shader], []>` — cubecl emits **SPIR-V 1.4**, because cubecl-wgpu's
   `features.rs::fill_extensions` selects `max_spirv_version = (1, 4)`
   whenever the device (apiVersion **1.1.128**) advertises the
   `VK_KHR_spirv_1_4` extension. The driver therefore *claims* SPIR-V 1.4
   support, and the module targets 1.4 with no module-level extensions.

Working hypothesis: the Adreno driver advertises `VK_KHR_spirv_1_4` but
its shader compiler rejects the 1.4 module with `VK_ERROR_UNKNOWN`.
Discriminating tests planned: (a) dump the real failing SPIRV (new
`SOFTISP_VK_DUMP_SPV=<dir>` hook in the generator) and inspect its header;
(b) a standalone probe creating the same device and compiling a minimal
hand-written SPIR-V module twice — version word 1.0 vs 1.4 — to isolate
the version as the failing variable.

Not the cause (ruled out by evidence above): missing features/extensions,
the BDA path (fixed and probe-verified), null entry points, or the
`write_mapped` logic itself.

## Diagnosis 3: the builtin Adreno HAL rejects the module outright (2026-12-10)

The SPIR-V dump (`SOFTISP_VK_DUMP_SPV`) recovered the three modules the
bench creates:

| # | bytes | version | content | result |
|---|-------|---------|---------|--------|
| 1 | 1948 | 1.3 | plain `Logical GLSL450` copy kernel | pipeline OK |
| 2 | 5332 | 1.3 | plain `Logical GLSL450` metadata kernel | pipeline OK |
| 3 | 3140 | 1.4 | `PhysicalStorageBuffer64` + `VulkanMemoryModel` + `UniformId` (a genuine 1.4 decoration, `spirv-val` confirms) | **`-13`** |

`spirv-val` rejects module 3 under `vulkan1.1` semantics only because of
the *version word*; content genuinely requires SPIR-V 1.4.

The ablation probe (`.tmp/probe8.c`) compiles module 3 twice — original
bytes and a byte-identical copy with the version word downgraded to 1.3 —
on a device mirroring the bench's create-info state:

```text
# /system/lib64/libvulkan.so  (builtin hwvulkan vendor driver, Adreno HAL)
[v0-1.4] createComputePipelines -> -13
[v1-1.3] createComputePipelines -> -13      # version word is NOT the variable
```

**Root cause**: the vendor Adreno HAL (apiVersion 1.1.128, driver
`0x6802007`) advertises `VK_KHR_spirv_1_4` but its shader compiler
cannot compile this module's *content* (64-bit physical storage
pointers + Vulkan memory model + `UniformId`) and reports the useless
`VK_ERROR_UNKNOWN`. wgpu maps that to `DeviceError::Unexpected`, poisons
the device, and cubecl later SIGSEGVs writing into freed mapped buffers.

The same probe against the **Mesa Turnip** stack (Termux's Khronos
loader + `freedreno_icd.aarch64.json` → `libvulkan_fulkan_freedreno.so`,
ICD `api_version 1.4.354`):

```text
# /data/data/com.termux/files/usr/lib/libvulkan.so.1  (Mesa Turnip ICD)
[v0-1.4] createComputePipelines -> 0
[v1-1.3] createComputePipelines -> 0
```

Turnip compiles the identical module — both versions — and validates the
fix direction: **Mesa hwvulkan is the working first-tier driver on this
device; the builtin vendor HAL is a (broken) fallback.**

## Analysis

### The discriminator: the black frame is driver-independent

The open question was whether `mnn_vulkan`'s black frame came from the
Mesa Turnip stack (the bench's default) or from the LITE setup. Run B
settles it: with `SOFTISP_VULKAN_DRIVER=libsoftisp_vulkan_adreno.so`
(and `/vendor/lib64` on `LD_LIBRARY_PATH`, so the HAL's
`libadreno_utils.so` resolves — without it the override probe silently
falls back to Mesa, which is what `.tmp/bench_adreno1.log` shows), the
**same black frame appears on the vendor Adreno HAL**, byte-for-byte
identical diagnostics:

```text
black frame: bytes=1036800 branch=packed out_type=5 out_elems=259200
  graph=480x540 needs_resize=false session_display=Some(259200)
  session_max_abs=0.0000
```

Two stacks, two driver generations (ICD 1.4.354 vs HAL 1.1.128), one
identical failure → the fault is in the model/graph path, not in a driver.

### Where the zeros start

The stage probe (fixed in `mnnengine.rs` — its buffer was sized from the
*output* layout, so MNN answered `-5 buffer too small` and every probe
read "not readable"; stage tensors live at the pipeline resolution) now
locates the boundary:

| probe | result (both runs) |
|---|---|
| input (`SplitInt32 1920x1080`) | `mean=930.3`, min 64, max 1023 — healthy |
| `NormalizeBlcUnpack32Cfa/frame`, `DemosaicCcmBlock/frame`, `RotateBlock/frame` | `-3` — not session outputs (fused/absent) |
| `ToneBlock/frame` | `n=1555200 min=0.0939 max=1.0000 mean=0.9523` — **healthy** |
| `DisplayBlock/frame` (session output) | `session_max_abs=0.0000` — **all zeros** |

So the frame is valid right up to the last block: `DisplayBlock` reads a
healthy `[1,3,540,960]` RGB tensor (mean 0.9523) and writes zeros, on
both drivers. In the LITE/primitive graph `DisplayBlock` is a Conv with
*runtime* weights (`DisplayBlock/pack_pair_w` `[1,4,1,2]`,
`pack_pair_b`, `scale_255` are graph inputs, not initializers), so the
prime suspect is the weight/bias feed for that final Conv rather than any
sampling or layout step.

### Geometry finding: the LITE output is half-resolution, undeclared

`output layout: shape=[1, 1, 540, 480] packed_display=true` = 960x540
pixels (2 px/word) out of a 1920x1080 input — half in each axis — while
`PipelineProfile::LITE` sets **every** downscale field to 0
(`pipeline_downscale_target`, `post_ccm_downscale`, `tail_downscale`),
and `profile.rs` documents 0 as "always process at full resolution".

The halving is not a block: `CfaBlockPacked` extracts 2x2 Bayer quads
(stride `[2,1]`, weights `[4,2,2,1]`) and `DemosaicBlock` mixes 4→3
channels **at that same grid** (`profile_builder.rs`: "DemosaicBlock does
4→3 channels at the SAME spatial resolution"), so the RGB tail runs at
`target_width/2 x H/2` by construction. Nothing declares it. This
contradicts `post_ccm_downscale`'s own doc ("demosaic input stays full
resolution") and `DEBAYER_DESIGN.md`'s selection table (FHD→FHD is Case
E: bilinear, full resolution). Direction agreed: make the reduction an
**explicit downscale block** instead of an artifact of the CFA geometry
— implementation direction pending (full-res demosaic + declared block,
vs. declaring the current half-res working size).

## Verdict

1. **Does `burn_vulkan` build and run on the device?** Yes — after the
   `resolve_device` KHR-alias fix (Diagnosis 1), cubecl/wgpu allocates,
   compiles and times frames on Mesa Turnip. On the **vendor Adreno HAL
   it cannot**: the driver rejects the module's *content* with
   `VK_ERROR_UNKNOWN` (Diagnosis 3), poisons the device and the process
   dies. So `burn_vulkan` is usable only where Mesa hwvulkan is.
2. **Can it out-perform `mnn_vulkan`?** No. 187.94 vs 90.98 ms per
   1920x1080 LITE frame on the same stack — **MNN is 2.07× faster**, and
   it is faster still on the Adreno HAL (74.36 ms). `burn_vulkan` beats
   only the burn CPU baseline (1.25×).
3. **Known issue (mnn_vulkan black frame)** — *not* driver-specific: it
   reproduces identically on Mesa Turnip and the Adreno HAL, with a
   healthy input and a healthy `ToneBlock` feeding an all-zero
   `DisplayBlock`. Next step is the `DisplayBlock` runtime-weight feed in
   the primitive LITE graph.
4. **Open item**: LITE's undeclared half-resolution output (above).
