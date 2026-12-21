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
both drivers.

### Root cause: fp16 storage overflows the pack Conv's 2^24 weights

The full DisplayBlock tail (from `.tmp/onnx_dump.txt`, the composed
graph: 38 nodes, 0 initializers, 24 graph inputs):

```
ToneBlock/frame → Identity → aux_hook_out/out
  → Conv(aux_hook_out/out, pack_pair_w[1,4,1,2], pack_pair_b[1],
         kernel 1x2, stride 2)        → DisplayBlock/pack_conv_out
  → Cast(to=6, INT32)                 → DisplayBlock/cast
  → Identity                           → DisplayBlock/frame [1,1,540,480]
```

`pack_pair_w` / `pack_pair_b` are **graph inputs** (`extra_inputs()`,
`display.rs:667`), not ONNX initializers — `initializers()` only emits
`conv_w`/`conv_b` for non-packed formats because `conv_weights()`
returns `None` for `PackedRgb`. Their defaults
(`extra_input_defaults()`, `display.rs:716`) are

```
pack_pair_w = [256, 0, 1, 0, 0, 16777216, 0, 16777216]   # [1,4,1,2]
pack_pair_b = [0.0]
```

The conv therefore computes, per output pixel,

```
out = 256·in[0][2x] + 1·in[1][2x] + 16777216·in[2][2x+1] + 16777216·in[3][2x+1]
```

— the `2^24` term shifts the green/blue bytes into the high byte of the
packed INT32 word (2 px/word, `ISP_DISPLAY_OUTPUT_FORMAT_DESIGN.md`).

**16777216 = 2^24 exceeds the fp16 maximum of 65504.** The session is
created with `Precision_Normal` → `VulkanBackend::mUseFP16 = true` →
`getTensorSize` halves the bytes for *every* float tensor
(`mnn_wrapper.cpp:467-478`), and `VulkanConvolutionSlideWindows`
converts the weights with `convertVectorToHalf` when `useFP16`
(`VulkanConvolutionImpl.cpp:53-55`). So:

1. `mKernel` gets `16777216 → +Inf`.
2. Every output pixel sums a `16777216·in` term with `in ≈ 0.95`
   (`ToneBlock/frame` mean), so the true value is ~1.6e7 — also
   `+Inf` when written to an fp16 output tensor.
3. `Cast(fp32→int32)` runs `glsl_cast_float_int_FP16_comp`
   (`VulkanUnary.cpp:160-178`) on `+Inf` → **0** (GLSL UB).
4. `DisplayBlock/frame` = all zeros.

Why each observation fits:

| observation | explanation |
|---|---|
| all zeros, not partial | every pixel sums a `2^24·in` term → every element Inf |
| driver-independent (Turnip + Adreno) | both implement IEEE fp16 → Inf; no driver bug |
| `ToneBlock/frame` healthy (mean 0.9523) | values ≈ 1 are well inside fp16 range |
| only DisplayBlock fails | only the pack Conv has 2^24 weights |
| no MNN/converter errors anywhere | Inf is a value, not an error |
| CPU baseline works | fp32 storage, no overflow |

The fp16→fp32 force-down that already exists only fires for **fused**
`isp.*` chains (`chain_has_fused_op`, `cam-rust/cam-mnn/src/engine/mod.rs:945`), because
fused shaders declare `float[]` buffers. The primitive PackedRgb path
emits no fused op (`isp Extra ops=0`), so `fp16_storage` stays `true`
and nothing guards these weights. `MNN_VULKAN_FORCE_FP32_CONV=1` fixes
only the *weight* conversion — the output tensor is still fp16 — so it
is expected to be insufficient; fp32 **tensor storage** is required.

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

## Diagnosis 4: burn near-black vs mnn bright (2026-12-11)

With the fp16 fix both rows are non-black, but the backends disagree on
brightness: `burn_cpu` mean **3.5** vs `mnn_vulkan` mean **180.1**
(`.tmp/bench_tonecmp.log`, 1920x1080 LITE).

Evidence:

* burn's input is healthy — channel means `[0.9086, 0.9088, 0.9086]`,
  sane tone (`burn context: tone=[c=1.0159 b=-0.0541 g=1.0791]`), bayer
  `[0.666,0.755,0.755,1.160]`, exposure 1.5.
* The same `burn context:` log shows the rectifier model's CCM:
  `[0.0367,-0.2890,-0.3517 | -0.0941,-0.2297,0.2636 | -0.6143,0.4790,-0.1493]`
  with rowsums `[-0.604,-0.060,-0.285]` — **every row sums negative**, so a
  neutral input maps to negative output, clipped to 0 → black frame.
* The mnn path never sees that matrix: `MnnEngine` sources
  `CCMBLOCK/CCM_MATRIX` from `p.ccm_matrix` or the rule-based
  `IspController` snapshot (`cam-rust/cam-mnn/src/engine/staged.rs:21`; `ControllerState` at `engine/params.rs:9`), and
  every CCM entering the controller passes the goalkeeper
  `ccm_engine::sanitize_ccm` (`select_ccm`, `update_from_hardware`).
  Trace: `[1.5500,-0.3916,-0.1584 | -0.1926,1.4194,-0.2268 | -0.0499,-0.2480,1.2979]`,
  rowsums 1.
* burn bypassed the guard: `tuned_params` set `ccm_matrix:
  Some(predicted.ccm)` raw (`cam-burn/src/engine.rs:101`).

**Causal proof**: forcing `ccm_matrix: None` (the pipeline then falls
back to the controller CCM, `cam-burn/src/pipeline.rs:782`) lifts
`burn_cpu` mean 3.5 → **165.3** with everything else unchanged
(`.tmp/bench_ccmnone.log`). The degenerate CCM is the sole cause.

**Canonical flow**: params come from the ISP/neural controllers, are
summarized, the guard sanitizes them, then they are fed to the engine.
Two summarize points violated it:

1. cam-burn `predict()` — raw `RectifierOutput.ccm` straight into
   `ProcessParams` (`engine.rs:101`, and `to_isp_params` →
   `isp_params.ccm`).
2. `NeuralController::params_from_optimized` (cam-isp) — raw
   `optimized.ccm` override into `IspParams`, whose callers feed
   `ccm_matrix` → mnn engine (`cam-ipa/src/context.rs:272`,
   `unified_pipeline.rs`, `bench_neural_e2e.rs:145`).

**Fix**: run the predicted CCM through the shared goalkeeper
`cam_isp::ccm_engine::sanitize_ccm` at both summarize points — the same
call `IspController::update_from_hardware` makes
(`controller.rs:368`). On the degenerate matrix the guard's row-sum step
(row sum ≤ 0.001 → identity row) yields identity: neutral, non-black. A
plausible matrix passes with only invariant violations clamped, so the
mechanism/logic is literally shared with the mnn engine's controller
path rather than reimplemented in burn.

**Verified** (`.tmp/bench_guard.log`, both rows non-black, exit 0): the
`burn context:` log now shows the guarded matrix
`ccm=[1.0000,0.0000,0.0000 | 0.0000,1.0000,0.0000 | 0.0000,0.0000,1.0000]
rowsums=[1.000,1.000,1.000]` and `burn_cpu` mean rises 3.5 → **175.3**
against `mnn_vulkan` **180.1** — the residual delta is the remaining
param difference (burn applies the model's WB/tone, mnn the
controller's), not a brightness failure.

**Follow-up (why the model predicts a degenerate CCM)**: burn's feature
vector (`cam-burn/src/features.rs::from_frame`) diverges from the
training layout (`isp-rectifier/src/types.rs::to_feature_vector`) —
`metadata[7]` is contrast (training: AF sharpness), `metadata[10]` is
`exposure_gain/4` (training: `noise_level/0.3`), `metadata[4]` uses
`exposure_ns/1e8` (training: seconds), and the fallback histogram is
chunk means rather than luminance counts. The same ONNX through
`isp_rectifier` yields a sane CCM in `test_rectifier_integration`
(diag > 0.5 asserted, passing), so the model is not uniformly broken.
Aligning the feature contract is the follow-up so the guard passes real
corrections instead of neutralizing every frame to identity.

## Diagnosis 5: burn's rectifier feature vector diverges from training (2026-12-11)

Diagnosis 4's follow-up: *why* does the model predict a degenerate CCM?
Because `cam-burn/src/features.rs::from_frame` feeds the model an input
vector that does not match the contract the model was trained on. The
authoritative contract is `isp-rectifier/MODEL_SPECIFICATION.md` (input
table), mirrored by `isp-rectifier/src/types.rs::to_feature_vector` and
the dataset builder `collect_teacher_dataset_production.py
::build_feature_vector`.

Divergences found (burn → training value):

| Dim | burn (before) | training contract | Effect |
|-----|---------------|-------------------|--------|
| `[4]` | `exposure_ns / 1e8` (33 ms → 0.333) | exposure time in **seconds** (33 ms → 0.033) | 10× off; ≥1 s exposure saturates to 1.0 |
| `[5]` | `log2(smoothed_iso)/14`, absolute ISO | `log2(iso)/14`, ISO ∈ [50,12800] | **already correct** |
| `[7]` | contrast (max−min of tone range) | AF **sharpness** metric (Laplacian var) | wrong quantity; training default 0.5 |
| `[8]` | tone mean | luma mean 0–1 | equivalent |
| `[9]` | contrast = `tone[2]−tone[1]` (range) | contrast = **luma std dev** 0–1 | range ≫ std, wrong scale |
| `[10]` | `exposure_gain/4` | `noise_level / 0.3` | wrong quantity |
| histogram fallback | chunk means of the raw byte buffer | 256-bin **luminance counts**, sum 10000 | not a luminance histogram at all |
| first frame | `tone[0]=0` → brightness 0.0 | default 0.5 | invalid stats not detected (`total_px` at `tone[5]` is 0) |

The 16-bin coarse histogram path is fine: it is a real luminance
histogram (`CoarseHistogramBlock`, fractions of pixels) expanded
piecewise into 256 bins and normalized to 10000 — same shape contract as
training.

**Fix** (in `cam-burn/src/features.rs`):

1. `[4]` = `exposure_ns / 1e9` (seconds), clamped `[0,1]`.
2. `[7]` = 0.5 constant — no AF sharpness metric exists on
   `IspController`; 0.5 is the training default and the value
   `NeuralController::extract_metadata` already uses.
3. `[9]` = luma std dev computed from the normalized histogram
   (`sqrt(var)/255`), the same estimator `NeuralController` uses and
   the same quantity as training's `std(raw)/white_level`.
4. `[10]` = histogram adjacent-bin noise estimator `/0.3`
   (`NeuralController::extract_metadata`'s estimator, shared logic),
   default 0.1 (training default).
5. Histogram fallback = real RAW16 luminance histogram (u16 words,
   normalized by frame max, binned to 256) — mirrors training's
   `_compute_histogram` (max-normalized luminance counts).
6. Brightness/contrast validity gated on `tone[5]` (total_px) instead of
   assuming valid; fallbacks 0.5/0.5.

**Expected result**: the model sees in-distribution inputs, predicts a
plausible CCM that passes `sanitize_ccm` with its real values (instead
of every row being replaced by identity), and burn gains actual color
correction.

**WB gate (same contract class, found during verification)**: after the
feature fix the model predicted a real CCM — but its WB head output
went out raw too: `bayer = [0.2, 0.334, 0.334, 2.681]`, violating the
spec's reference-channel contract (G ∈ [1.0, 1.1], rule path forces
`IspParams.wb.g = 1.0`). The G=0.334 gain crushed every frame and
halved the bench mean (175.3 → 91.5). The invariant part of the
existing ONNX gate `IspController::set_onnx_awb_gains` (clamp R/B to
[0.1, 5.0], CCT-cap B to 1.4–2.8, force G=1) was extracted into the
shared pure fn `controller::guard_awb_gains(gains, cct)` and is now
applied at **every** summarize point that turns model WB into params:

* cam-burn `predict()` — covers `bayer_gains`, `awb_gains` and
  `aux.wb_gains` in one choke point;
* `NeuralController::params_from_optimized` (was raw
  `optimized.wb_*` → `params.wb`);
* `IspController::set_onnx_awb_gains` — refactored to call the same
  fn, then EMA-smooth (`avg_r`/`avg_b`), so the guard and the running
  contract stay one mechanism.

**Verified** (`.tmp/bench_wbgate.log`, both rows non-black, exit 0):

* the model now predicts a **real, guard-passing CCM**
  `ccm=[1.5500,0.0000,-0.5500 | 0,1,0 | 0,0,1]`, rowsums `[1,1,1]`
  (previously identity-by-guard) — the feature contract fix worked;
* WB is gated: `bayer=[0.200, 1.000, 1.000, 1.475]` — G forced to the
  reference 1.0, B CCT-capped from 2.681;
* `burn_cpu` mean 91.5 → **122.1** vs `mnn_vulkan` **180.1**.

The residual delta is model-vs-rule divergence on the bench's
**synthetic** scene (the model was trained on real DNG photos; its
chroma decisions — e.g. R gain at the 0.2 floor — can only be judged
on real camera frames, not the synthetic pattern). The contract and
both guard layers are now enforced either way.

**Sibling note (not in this change)**: `NeuralController::extract_metadata`
(cam-isp) hardcodes `wb_gains=[1,1,1]`, `exposure_time=0.033`,
`iso_gain=1.0`, `focus=0.5`, `sharpness=0.5` and derives CCT from the
histogram instead of the controller's `estimated_cct` — same contract
class, tracked as a follow-up in `docs/overview/ROADMAP.md`.

## Diagnosis 6: where burn_vulkan's 186 ms goes (2026-12-11)

### Baseline on current HEAD (Mesa Turnip, `.tmp/bench_vulkan_20261211.log`)

| backend       | build ms | first ms | avg ms  | infer ms |
|---------------|----------|----------|---------|----------|
| `burn_vulkan` | —        | 6974.3   | **186.18** | 131.99 |
| `mnn_vulkan`  | —        | —        | **91.30**  | 77.95  |
| `burn_cpu`    | —        | —        | 4243.30 | —        |

All three outputs non-black. `burn_vulkan` is within 1 ms of the
Dec-10 baseline (187.94), `mnn_vulkan` within 0.4 ms (90.98) — the
gap is stable at **2.04×**, so this is a structural cost, not noise.

### The `burn_cpu` 4243 ms anomaly is a build-profile artifact, not a regression

`burn_cpu` measured 235.75 ms on Dec-10 and 4243.30 ms today (18×).
Root cause: commit `40fd8565` (`build: share compiled artifacts between
the ISP and app targets`, committer-landed 2026-12-11 14:00) added

```toml
[profile.test.package."*"]
opt-level = 0
```

Before it, the test profile's `opt-level = 2` reached third-party
dependencies too; after it, **Burn / ndarray / wgpu / cubecl compile at
opt-level 0 in every test binary**. Evidence: the `burn-ndarray` rlib
profile hash changed between the 13:10 build (opt-level 2 unit) and the
15:41 build (opt-level 0 unit), exactly straddling the commit's landing.
`burn_cpu` is host-bound (ndarray loops), so it absorbed the full 18×;
`burn_vulkan` did not move (187.94 → 186.18), which is itself a
diagnosis: **the Vulkan path is GPU-bound, not host-bound**.

Consequences for this investigation:

* The bench measures burn's *host* code (burn/wgpu/cubecl crates) at
  opt-level 0 while the release APK builds everything at opt-level 2.
  Host-side bench numbers are therefore a **lower bound**; if the phase
  breakdown (below) shows host cost, restore optimization for the hot
  deps with explicit `[profile.test.package.<name>]` overrides rather
  than reverting the build-time trade-off wholesale.
* `burn_cpu` at 4243 ms is not comparable to the Dec-10 figure and is
  out of scope (the Vulkan path is the concern).

### Phase breakdown (instrumented this change)

`pipeline.rs::run()` now records three segments in relaxed atomics on
`BurnPipeline`, surfaced through the existing `FramePhaseTimings`
aux field:

* `tensor_upload_ns` — `context()` + `inputs.clone()` +
  `apply_runtime_inputs()` + `frame_tensor()` (CPU deinterleave + frame
  upload), before the forward;
* `inference_ns` — `model.forward()` (GPU dispatch plus the ~19
  small runtime-tensor uploads evaluated as its arguments);
* `output_copy_ns` — `decode()` (6 synchronous `into_data()` readbacks
  + pixel conversion).

`setup_ns` keeps its meaning: `predict()` (4 readbacks + feature
extraction + `sanitize_ccm`) + `tuned_params()` outside `run()`.

### Run recipe root cause: cargo's runner poisons the Mesa probe (2026-12-11)

Four consecutive bench attempts died at `burn_vulkan`'s first frame with
`wgpu device was lost (Unknown)` + SIGSEGV, after

```text
[softisp-vulkan] mesa probe: physical devices=0   (×3)
[softisp-vulkan] HAL ready: libsoftisp_vulkan_adreno.so ...   ← Diagnosis 3 rejection
```

Discriminator (same binary, 10 s probe runs):

| `LD_LIBRARY_PATH` | Mesa probe | outcome |
|---|---|---|
| `$PWD/cam-rust/lib/aarch64-v8a` | **devices=1** (Adreno 7c+ Gen 3, api 1.3.354) | mesa tier, run completes |
| `…/aarch64-v8a:/system/lib64:/vendor/lib64` | **devices=0** | vendor HAL → `VK_ERROR_UNKNOWN` at first `vkCreateComputePipelines` → device lost → SIGSEGV |

The 3-entry value comes from `.cargo/config.toml`'s
`[target.aarch64-linux-android] runner` — Termux's host triple *is*
`aarch64-linux-android`, so **`cargo test` executes the harness through
that runner regardless of the `LD_LIBRARY_PATH` prefix on the cargo
command**. `/vendor/lib64`'s `libvulkan.so.1` wins the load (it is
needed by `libMNN_Vulkan.so`, a `DT_NEEDED` of the test binary, and
`/vendor/lib64` precedes `$PREFIX/lib` in the search), and the process
then enumerates 0 Mesa devices no matter which loader candidate the
wrapper tries.

**Recipe (verified exit 0, all non-black):** build with
`cargo test … --no-run`, then execute the harness binary directly:

```bash
LD_LIBRARY_PATH="$PWD/cam-rust/lib/aarch64-v8a" \
  target/debug/deps/bench_engine_backends-<hash> --ignored --nocapture
```

(The 2026-12-10 baseline went through `cargo test` and still saw
`devices=1`; how that invocation avoided the runner is unresolved — the
config has been committed since 2026-11-25. The direct-execution recipe
is deterministic and is what all numbers below use.)

### Phase breakdown — first instrumented run (direct execution, exit 0)

| backend | avg ms | setup | upload | forward | decode | (stats) | (frame) |
|---|---|---|---|---|---|---|---|
| `burn_vulkan` | 192.98 | **57.24** | 13.42 | 12.13 | **109.72** | — | — |
| `mnn_vulkan`  | 93.96  | 0.00 | 7.24 | 78.87 | 1.28 | — | — |
| `burn_cpu`    | 3509.69 | 241.99 | 61.35 | 3199.87 | 6.14 | — | — |

Reading:

* **Burn's `forward` (12.13 ms) is only graph build + kernel enqueue** —
  Burn tensors are lazy, so the GPU's actual execution is charged to the
  *first synchronous readback* inside `decode` (that is why `decode` is
  109.72 ms on Vulkan but 6.14 ms on CPU, where `into_data()` is a plain
  memcpy). The GPU compute + sync wait therefore sits in `decode`, and
  MNN's synchronous `runSession` reports it as `forward` (78.87 ms).
* **`setup` (57.24 ms) is `predict()`**: rectifier feature extraction +
  rectifier inference (its own GPU dispatch + 4 synchronous readbacks) +
  `sanitize_ccm`/`guard_awb_gains`, versus `tuned_params` (negligible).
  MNN's engine reports 0 here, so this whole column is burn-specific
  overhead on the visible path.
* **`burn_cpu`'s anomaly decomposes**: 3199.87 of 3509.69 ms (91 %) is
  `forward` — ndarray running at `opt-level = 0` (profile artifact,
  above); its `decode` at 6.14 ms confirms the CPU path has no sync
  cost, isolating Vulkan's decode excess to GPU wait/readbacks.

A second instrumentation round (split `predict` into features vs
rectifier infer, and `decode` into stats readbacks vs frame conversion)
lands with this change; its numbers fill the `(stats)`/`(frame)` columns
and the `burn phases:` info lines in the run log.

### Split run (`.tmp/bench_vulkan_split.log`, exit 0, non-black)

| backend | avg | setup | upload | forward | decode | → stats | → frame |
|---|---|---|---|---|---|---|---|
| `burn_vulkan` | 215.43 | 65.85 | 15.32 | 11.88 | 121.81 | **93.58** | **28.23** |
| `mnn_vulkan`  | 106.88 | 0.01 | 7.04 | 84.73 | 3.76 | 2.08 | 1.68 |
| `burn_cpu`    | 3690.50 | 242.37 | 61.63 | 3379.90 | 6.28 | 0.06 | 6.21 |

(`burn phases:` info lines: `predict … [features 6.4 + rectifier 40.7–41.3
+ guard 0.1]` on Vulkan; `[features 6.4 + rectifier 234–253]` on CPU —
the latter is the `opt-level = 0` ndarray artifact again.)

Gap accounting, burn_vulkan 215.43 vs mnn_vulkan 106.88 (**+108.5 ms**):

| component | burn | mnn | delta | verdict |
|---|---|---|---|---|
| rectifier predict (4 GPU syncs) | ~47 (41 + features 6.4) | ~7 (unaccounted) | **+40** | biggest lever |
| `decode_rgb` frame readback | 28.23 | 1.68 | **+22** | ~6 is CPU conversion (burn_cpu 6.21) ⇒ ~22 wgpu readback overhead |
| forward enqueue (graph build) | 11.88 | 0 | **+12** | burn rebuilds the lazy op graph per frame |
| frame upload/deinterleave | 15.32 | 7.04 | **+8** | |
| main GPU execution | 93.58 (stats) | 84.73 (forward) | +9 | **roughly at par** |
| outside phases | ~7 | ~7 | 0 | |

So the GPU kernel throughput is *not* the gap: burn pays the same ~85–95 ms
of GPU execution, then **~70 ms of synchronization and transfer structure**
around it (4 rectifier readbacks, a 22 ms frame readback, per-frame graph
build, CPU deinterleave).

### Third round: rectifier sub-split (`.tmp/bench_vulkan_rect.log`, exit 0)

| backend | avg | setup | upload | forward | decode → stats/frame |
|---|---|---|---|---|---|
| `burn_vulkan` | 191.64 | 52.83 | 13.49 | 10.97 | 113.88 → 90.28 / 23.60 |
| `mnn_vulkan`  | 88.46 | 0.00 | 5.21 | 76.33 | 2.12 → 1.30 / 0.82 |

`burn phases:` — `rectifier 42.0–56.7 (enq 21.8–25.6 + first 8.9–16.3 +
rest 11.3–14.9)`:

* **`enq` ≈ 23 ms** — the generated rectifier (3 conv1d + 11 linears,
  no per-frame weight re-upload; weights are `Param<Tensor>`) costs
  ~23 ms of *eager per-op dispatch* before any sync, more than the
  entire main LITE graph's 11 ms enqueue. On CPU the same phase absorbs
  everything (231 ms at `opt-level = 0`), confirming `enq` is where the
  backend executes/queues work.
* **`first` ≈ 8.9–16.3 ms** — first readback: rectifier GPU execution
  (~5–12 ms) + one sync round trip.
* **`rest` ≈ 11.3–14.9 ms for 3 tiny readbacks ≈ 4.5 ms each** — the
  fixed cost of one `into_data()` round trip (staging reserve + copy +
  queue flush + `map_async` + wait, `cubecl-wgpu stream.rs`). The same
  ~4.5 ms is inside `stats 90.28` (4 subsequent readbacks ≈ 18 ms of
  it) and explains the rectifier's 4-readback tax.

### Why MNN's decode is 0.82 ms: pre-allocated AHB zero-copy

The MNN path runs `zero_copy = p.output_buffer.is_some()`
(`mnnengine.rs`): when the caller supplies the output buffer (the
pre-allocated AHardwareBuffer), MNN's GPU writes land **directly in it**
— the 0.82 ms "frame" is a handoff, not a transfer. Burn has no
equivalent: `decode_rgb` always reads the f32 RGB tensor back
(~23.6 ms) and only then memcpy's into `output_buffer`. Whether
burn/wgpu can adopt this buffer management (wgpu-hal enables
`VK_KHR_external_memory_fd`, but wgpu-core exposes no import API and
burn has no external-buffer concept) is recorded as a TODO in
`docs/overview/ROADMAP.md`.

### Fourth round: batched readbacks — first fix (`.tmp/bench_vulkan_batched.log`, exit 0, non-black)

Fix: concatenate the tiny output tensors on the GPU into **one** tensor and
read them back in a **single** synchronous transfer —

* rectifier (`model.rs infer`): `Tensor::cat` of the four outputs
  (wb 3 + ccm 9 + tone 7 + zoom 1 = 20 f32) → 1 readback instead of 4;
* stats (`pipeline.rs decode`): `Tensor::cat` of calibration + channel +
  zone + tone + histogram → 1 readback instead of 5 (shapes come from
  tensor `dims()`, which is metadata and needs no sync).

| backend | avg | setup | upload | forward | decode → stats/frame |
|---|---|---|---|---|---|
| `burn_vulkan` | **167.75** | 50.34 | 13.02 | 11.42 | 92.42 → 71.20 / 21.22 |
| `mnn_vulkan`  | 87.37 | 0.00 | 4.55 | 75.44 | 2.69 → 1.57 / 1.12 |

**−23.9 ms** (191.64 → 167.75): stats 90.28 → 71.20 (−19), rectifier
`rest` 11.3–14.9 → 0 (−10-ish inside setup; setup 52.83 → 50.34). Gap to
mnn: +103 → **+80.4 ms**. `rectifier` now reads
`up + fwd + first + rest` (four-way split lands with the next run).

Notes for the gap accounting after this fix:

* **The bench is asymmetric on the rectifier**: `BurnEngine::predict()`
  runs the neural rectifier (features + GPU infer + `sanitize_ccm`/
  `guard_awb_gains`, ~50 ms) *inside* every `process()`, while
  `MnnEngine` runs no rectifier at all in this bench (no external neural
  params are fed to either engine — `ProcessParams::new` only). The
  mnn row therefore measures engine-only; burn's row includes the
  user-mandated neural-controller addition.
* Main-GPU-exec parity holds: burn `stats` 71.2 (≈67 exec + 1 readback)
  vs mnn `forward` 75.44.
* `enq`/`features`/`upload`/frame-conversion are host code compiled at
  `opt-level = 0` by `[profile.test.package."*"]` (the APK builds at
  opt 2), so those columns understate the shipped binary.

### Fifth round: rectifier up/fwd split (`.tmp/bench_vulkan_upfwd.log`, exit 0, non-black)

The rectifier's enqueue phase splits into `up` (feature-vector input
tensor) and `fwd` (lazy graph build + dispatch), separating the input
handoff from per-op host cost:

| backend | avg | setup | upload | forward | decode → stats/frame |
|---|---|---|---|---|---|
| `burn_vulkan` | **177.43** | 48.10 | 13.17 | 12.40 | 103.27 → 78.48 / 24.80 |
| `mnn_vulkan`  | 94.91 | 0.00 | 7.18 | 79.91 | 2.98 → 2.02 / 0.96 |
| `burn_cpu`    | 3591.06 | 240.12 | 61.57 | 3282.86 | 6.17 → 0.12 / 6.06 |

`burn phases:` — `predict 30.4–41.1 [features 6.5–12.8 + rectifier
23.8–28.2 (up 0.2 + fwd 15.1–18.5 + first 8.5–9.4 + rest 0.0) + guard
0.1]`:

* **`up` ≈ 0.2 ms — the feature-vector upload is free.** The entire
  rectifier input handoff costs nothing; the cost is graph-side.
* **`fwd` ≈ 15.1–18.5 ms — lazy graph build + dispatch ≈ 0.4–0.6 ms per
  lazy op** at test `opt-level = 0`, the same rate as the main graph's
  `forward` enqueue (8.5–19.3 ms). Host enqueue overhead, not GPU work;
  at APK `opt-level = 2` this shrinks substantially.
* **`first` ≈ 8.5–9.4 ms** — rectifier GPU execution + the first sync
  round trip.
* **`rest` = 0** — the batching fix holds: all four rectifier outputs
  return in that one transfer.

Where the +82.5 ms gap (177.43 vs 94.91) sits on this run: rectifier
~26 + features ~7–13 (both **burn-only** — the bench's mnn row runs no
rectifier, see asymmetry note above), frame readback delta ~24 (24.80 vs
0.96), stats delta ~76 vs 2.02 of which ~67 is the main graph's GPU
execution finally surfacing at the first sync (mnn's `forward` 79.91 is
the same work — main-GPU-exec parity holds), plus ~10 of host
enqueue/upload delta. Run-to-run noise between rounds is ±8 ms
(167.75–191.64 across runs); the stable residual after batching is the
frame readback (17.4–40.8 ms across runs, f32 24.9 MB vs mnn's u8
handoff) — addressed by the next fix.

### Sixth round: GPU-side u8 quantize before the frame readback (`.tmp/bench_vulkan_gpuquant.log`, exit 0, non-black)

Fix: `decode_rgb` now quantizes on the GPU (`mul_scalar(255) → clamp →
floor → cast(U8)`) for the seven u8 output formats, so the readback
carries **6.2 MB instead of 24.9 MB f32** (mirroring MNN's in-graph u8
handoff), then packs bytes from u8 planes. `floor()` before the cast
pins truncation to exactly Rust's `as u8`; `pack_u8` is now the single
packing implementation for both paths, and `decodes_every_output_format`
asserts **byte-identical output** between the f32 and u8 paths for every
u8 format plus all three rotation modes (quantization is elementwise,
rotation is a permutation — they commute). The bench output bytes are
unchanged (`64 21 00 00 …`, non-black, mean 139.6 = burn_cpu parity).

| backend | avg | setup | upload | forward | decode → stats/frame |
|---|---|---|---|---|---|
| `burn_vulkan` | 178.20 | 54.44 | 14.08 | 11.87 | 97.05 → 77.16 / **19.90** |
| `mnn_vulkan`  | 91.41 | 0.00 | 5.28 | 78.74 | 2.36 → 1.43 / 0.93 |

**Honest result: `frame` 24.80 → 19.90 (−4.9 ms), avg flat
(177.43 → 178.20) because run-to-run `predict` noise (rectifier `fwd`
15–18 → 27, `first` 8.5–9.4 → 12.5–14) swallowed it.** The important
finding is *why* the 4× payload cut only bought ~5 ms:

* **The readback was never payload-bound.** This SoC is unified memory
  (UMA): 24.9 MB over the bus is ~2–3 ms, not 20. What costs ~4.5 ms is
  the *fixed* wgpu round trip (staging reserve + queue flush +
  `map_async` + wait), and `mnn`'s 0.93 ms is not a faster transfer —
  it is **zero copy** (pre-allocated AHB, `zero_copy =
  p.output_buffer.is_some()`, no round trip at all).
* Residual `frame` ≈ 17–23 ms ≈ fixed sync + the u8 pack/rotate/memcpy
  host loop (opt-0) + any GPU tail surfaced by the sync.
* The lever ranking changes accordingly: **cutting bytes does not close
  this gap — eliminating the round trip does** (zero-copy output,
  ROADMAP TODO), as does keeping the payload small for 4K (99.5 →
  24.9 MB), which is why the fix stays.

### Seventh round: rectifier cadence (skip the per-frame neural predict)

**Where the rectifier's ~40 ms goes on Vulkan** (from the `burn phases`
`up/fwd/first/rest` breakdown in `.tmp/bench_vulkan_gpuquant.log`,
steady-state lines):

| sub-phase | ms | meaning |
|---|---|---|
| `up` (upload) | 0.4 | histogram `[1,256]` + metadata `[1,52]` → device |
| `fwd` (enqueue) | **27.4** | lazy graph build + wgpu dispatch (`model.forward`) |
| `first` (readback) | **12.5** | GPU executes the graph + the single sync round trip |
| **total** | **~40** | plus `features` **12.3** (CPU) ⇒ `predict` ≈ **52 ms** |

Two structural facts drive the lever:

1. **The predict is inherently on the critical path in a sequential
   loop.** `features_N` needs `params_N`, which does not exist until frame
   N arrives; `run_N` needs `predicted_N`. So the ~52 ms cannot be
   prefetched behind the previous frame's `run`/`update` — there is no
   overlap window (this is why the "metadata n−m off critical path" lever
   is an *app-level lock-contention* fix, not a bench win: in the bench
   the stats are always ready and the gap is pure work, not waiting).
2. **The neural rectifier output (wb/ccm/tone/zoom) varies slowly** —
   the per-frame gatekeepers (`sanitize_ccm`, `guard_awb_gains`) and the
   controller's running-contract already smooth it. Running the full
   `features + infer` on only every `K`-th frame and reusing the cached
   `RectifierOutput` in between removes `52·(1 − 1/K)` ms from every
   non-infer frame while re-applying the cheap guards each frame.

**Implementation** (`cam-burn/src/engine.rs`): `rectifier_stride`
(env `SOFTISP_BURN_RECTIFIER_STRIDE`, default 1 = current behaviour)
gates `predict()`; frame 0 and every `K`-th frame run `features + infer`
and store the raw `RectifierOutput` (a `Copy` type) in `cached_rectifier`;
the other frames return the cache immediately (features + infer both
skipped, `predict_features_ns`/`predict_infer_ns` logged as 0). The
`sanitize_ccm` + `guard_awb_gains` tail runs **every** frame with the
fresh `estimated_cct`, so the gatekeepers stay per-frame; only the
expensive GPU rectifier is amortised. The cache is cleared in `build()`
when the model is rebuilt.

Expected win at `K=2`: predict 52 → ~26 ms avg ⇒ `burn_vulkan` 167.75 →
~141 ms; at `K=4` ⇒ ~128 ms.

**Measured** (`.tmp/bench_stride{1,2,4}.log`, exit 0, non-black; within-run
delta vs the stride-independent `mnn_vulkan` row, which normalises the
run-to-run/thermal noise — absolute ms ran high this session, mnn 107–126
vs the earlier 91, because mnn is untouched by this change):

| stride | burn_vulkan avg | mnn avg | delta | ratio |
|---|---|---|---|---|
| 1 (baseline) | 224.36 | 126.23 | **+98** | 1.78× |
| **2** | **177.07** | 106.89 | **+70** | 1.66× |
| 4 | 188.72 | 112.19 | +77 | 1.68× |

The phase logs confirm the mechanism: skip frames log
`predict 0.1 ms [features 0.0 + rectifier 0.0]` while run frames do the
full work. Stride 2 closes ~28 ms of the gap (matching the ~52 ms predict
skipped every other frame) and is the measured optimum — stride 4 is
within noise of stride 2 but costs more quality. **Stride 2 is the
recommended default**; the shipped default stays 1 (bit-identical to
before) with `SOFTISP_BURN_RECTIFIER_STRIDE=2` opting in, so flipping the
default is a deliberate, separately-tested decision.

## Verdict

1. **Does `burn_vulkan` build and run on the device?** Yes — after the
   `resolve_device` KHR-alias fix (Diagnosis 1), cubecl/wgpu allocates,
   compiles and times frames on Mesa Turnip. On the **vendor Adreno HAL
   it cannot**: the driver rejects the module's *content* with
   `VK_ERROR_UNKNOWN` (Diagnosis 3), poisons the device and the process
   dies. So `burn_vulkan` is usable only where Mesa hwvulkan is.
2. **Can it out-perform `mnn_vulkan`?** Not yet. Baseline was 187.94
   vs 90.98 ms per 1920x1080 LITE frame (2.07×); after the batched
   readbacks (−24) and GPU-side u8 quantize (frame −4.9) it is
   **167.75–178.20 vs 87.37–94.91 (~1.85×)** on the same stack, and MNN
   is faster still on the Adreno HAL (74.36 ms). `burn_vulkan` beats
   only the burn CPU baseline (1.25×). The residual is structural:
   zero-copy output (MNN writes straight into the AHB), burn-only
   rectifier+features work in this bench, and host enqueue at test
   `opt-level = 0` — ranked in `docs/overview/ROADMAP.md`.
3. **Known issue (mnn_vulkan black frame)** — *not* driver-specific:
   it reproduces identically on Mesa Turnip and the Adreno HAL, with a
   healthy input and a healthy `ToneBlock` feeding an all-zero
   `DisplayBlock`. Root cause found: the primitive PackedRgb pack Conv
   carries `2^24` weights (`pack_pair_w`), which overflow fp16 tensor
   storage (max 65504) to `+Inf`; `Cast(INT32)` turns Inf into 0. The
   existing fp16→fp32 force-down only covers fused `isp.*` chains, so
   the primitive chain stays fp16. Fix: force fp32 storage when a graph
   input's f32 values exceed the fp16 range (see above).
4. **Open item**: LITE's undeclared half-resolution output (above).
5. **burn vs mnn brightness divergence** — *resolved*: burn applied the
   rectifier model's raw CCM, which was degenerate (rowsums negative →
   black); the mnn path only ever sees controller CCMs that pass
   `ccm_engine::sanitize_ccm`. Both summarize points (cam-burn
   `predict()`, `NeuralController::params_from_optimized`) now run the
   goalkeeper, and the rows agree (175.3 vs 180.1 mean). Follow-ups
   tracked in `docs/ROADMAP.md`: align burn's feature vector with the
   training layout so the guard passes real corrections instead of
   neutralizing to identity.
