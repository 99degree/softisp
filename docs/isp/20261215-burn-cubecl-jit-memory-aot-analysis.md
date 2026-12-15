# Burn/CubeCL JIT memory and the AOT question

Status: analysis, 2026-12-15. Companion to
[`CAM_BURN_RUNTIME_GRAPH_PLAN.md`](../architecture/CAM_BURN_RUNTIME_GRAPH_PLAN.md)
and [`BURN_FRAMEWORK.md`](../architecture/BURN_FRAMEWORK.md). Grounded in the
on-device log `/sdcard/download/softisp-app.log` (2026-12-15) and in the
`burn 0.22.1` / `cubecl 0.11.4` / `wgpu 30.0.2` sources as pinned in
`Cargo.lock`.

## 1. Current status

### 1.1 What runs on the device

The APK defaults to `burn_wgpu` (`anw` feature `burn-wgpu`), the WGSL path over
wgpu's Vulkan backend on the Adreno 618 (Vulkan 1.1.128). The log shows the
FUSED profile at 1600x1200 with two ISP workers sharing one process-wide wgpu
device (`WGPU_SETUP`, `cam-rust/cam-burn/src/engine.rs:283`).

The JIT chain per kernel is:

```
Burn op -> CubeCL IR -> WGSL text (cubecl-wgpu WgslCompiler)
        -> wgpu / naga validation -> Adreno driver: SPIR-V -> GPU ISA (at pipeline creation)
```

Nothing in that chain is persisted across launches today.

### 1.2 Measured cost (on-device log, 2026-12-15)

| Run | Warm-up | Evidence |
|---|---|---|
| 04:48 | off | first frame `run upload 37.3 + forward 869.5 + decode 290.3` ms |
| 05:38 | `burn_warm_up=1` | `burn warm-up done for 1600x1200` after ~1.03 s; first frame `forward 227.4` ms |

RSS around the warm-up (from `build resources` lines, run 05:38):

| Point | VmRSS | VmSize |
|---|---|---|
| engine A build start | 133,508 kB | 15,160,348 kB |
| engine A build done | 159,316 kB | 15,321,740 kB |
| engine B build start (after warm-up) | 196,684 kB | 15,505,424 kB |
| engine B build done | 196,476 kB | 15,523,924 kB |

So warm-up costs **~37 MB VmRSS and ~180 MB VmSize** at 1600x1200 FUSED, and
saves hundreds of ms on the first frame (the two runs are different APK
builds, so the timing comparison is indicative, not controlled). Engine B adds
nothing because it shares the device and the kernel cache. The 196 MB total
includes MNN libraries loaded by the shim.

The same setup reproduces in Termux against the same Adreno HAL: the ignored
`burn_wgpu_processes_raw_frame` test runs, and a scratch probe
(`.tmp/jit-probe`, gitignored) builds the FUSED chain at a chosen size and
prints VmRSS/VmHWM/VmSize plus the total `/dev/kgsl-3d0` mapping after each
stage. `CUBECL_DEBUG_LOG` counts the kernels the graph compiles.

| stage | 1600x1200 | 3840x2160 |
|---|---|---|
| after build (RSS) | 57.8 MB | 58.1 MB |
| after warm-up (RSS / VmHWM / kgsl) | 94.7 / 111.0 / 152.8 MB | 115.4 / 196.5 / 308.3 MB |
| after one frame (RSS / VmHWM / kgsl) | 116.1 / 133.0 / 157.6 MB | 134.2 / 255.2 / 308.5 MB |
| kernels compiled | 85 | 82 |
| WGSL text compiled | 286 kB | 276 kB |

(MB = 10^6 bytes, i.e. the kB counters divided by 1000.)

The warm-up RSS delta at 1600x1200 is 36.9 MB, matching the app's 37.4 MB
independently. Kernel count is essentially resolution-independent (85 vs 82),
so the per-kernel driver state dominates and higher resolutions mostly add
tensor/pool memory. Even at 4K the process peaks at 255 MB RSS and 308 MB of
kgsl mappings on a 5.6 GB device: the JIT is not an OOM source here.

The roadmap separately records a 5.5-7 s cold first frame (shader compile) in
[`ROADMAP.md`](../overview/ROADMAP.md) ("burn_vulkan performance" item), and
the warm-up was added by `0b963764 feat(burn): warm up the graph kernels during
engine build`.

### 1.3 Where JIT state is retained

| Site | Behavior |
|---|---|
| `WgpuServer.pipelines` (`vendor/cubecl-wgpu/src/compute/server.rs:91`) | Unbounded `CompilationCache<KernelId, PipelineEntry>`; entries are never evicted. Each entry holds `Arc<ComputePipeline>` plus buffer-IO metadata. |
| `CompilationCache` (`cubecl-server 0.11.4/src/compiler.rs:252`) | Plain `HashMap`; it is only cleared when a CubeCL *environment* switches, and no environment store exists in this build. |
| Autotune cache | Per-process map of the best candidate per key; every candidate kernel compiled during benchmarking stays in `pipelines`. Results are not persisted. |
| wgpu/driver | Each live `ComputePipeline` keeps its shader module and the Adreno-compiled ISA. |
| Tensor pool | Separate from JIT, but scales with frame size (4K is 4.3x the pixels of 1600x1200). |

Kernel identity (`cubecl-runtime 0.11.4/src/id.rs`) is the kernel type name,
address type, `cube_dim`, execution mode and compile-time `Info` (element types,
vector size). `cube_dim` is chosen from the element count for elementwise ops,
so a different resolution can produce new specializations of the same op.

There is no per-frame growth in a single session: shapes are fixed, so each
distinct kernel compiles once and is reused. The cost is a fixed working set
paid on every launch (nothing persists), plus additions if the engine is
rebuilt for another resolution or profile while the device lives.

### 1.4 Feature state relevant to AOT (verified with `cargo tree -e features`)

| Capability | State in this build |
|---|---|
| `cubecl-server/persistence` (environment store, bundles) | **off** — only `std` is enabled |
| `cubecl-wgpu/spirv` (SPIR-V compiler + persistent kernel store) | **off** — only the native Vulkan path enables it; that path cannot run on this device |
| `burn-cubecl/fusion` | **off** (deliberately, so materialized tensors stay accessible) |
| wgpu `PipelineCache` | available in wgpu 30, but `cubecl-wgpu` passes `cache: None` (`vendor/cubecl-wgpu/src/backend/base.rs:330`) |
| Cache root | the app has no `HOME`: cubecl logs `no user cache directory ... falling back to the temporary directory` at startup |

The plan doc's "TODO: persistent GPU pipeline cache" says wgpu 29; the lock is
wgpu **30.0.2**, where the API is `PipelineCacheDescriptor` ->
`Device::create_pipeline_cache` (unsafe) and `ComputePipelineDescriptor.cache`.

## 2. What "AOT" can mean here

A fully AOT GPU binary is not possible. Vulkan consumes WGSL/SPIR-V, and the
driver compiles that to GPU ISA at pipeline creation. The ISA is driver- and
device-specific and is never a portable artifact. What can be moved ahead of
time is everything around the driver compiler:

| Layer | Can be AOT? | Mechanism |
|---|---|---|
| Graph topology, weights, input contract | yes | already done: committed generated models + BurnPack (see the runtime graph plan) |
| CubeCL IR -> WGSL/SPIR-V codegen | technically yes | precompile on a dev host and ship source keyed by `KernelId` |
| Autotune decisions | yes | CubeCL environment store + bundle import |
| Driver SPIR-V -> ISA | only as an opaque cache | wgpu `PipelineCache` (Vulkan only) |
| GPU ISA binary | no | driver-owned |

CubeCL 0.11.4 already contains the machinery for the middle rows even though
this build does not enable it:

- persistent compilation store: `compilation_store()` in
  `cubecl-server/src/compiler.rs`, keyed by `KernelCacheKey` = stable hash of
  `KernelId` + build id (a rebuild invalidates it);
- an environment database (Turso/SQLite) rooted by `EnvironmentConfig`
  (`cubecl.toml` / `[cubecl]` in `burn.toml`), with
  `compilation.cache` toggling compiled-kernel caching;
- bundles: `cubecl::bundle` exports/imports a pre-warmed environment (the
  documented use case is exactly shipping precompiled kernels and autotune
  results to skip cold start);
- `cubecl::dry_run::DryRun`, which compiles, validates, tunes and caches every
  launch while dropping the actual dispatch - the upstream primitive for
  producing such a bundle.

Two limits matter for us. First, `cubecl-wgpu` only wires the store into the
**SPIR-V** path (`spirv_cache`, `#[cfg(feature = "spirv")]`); the WGSL path
constructs `CompilationCache::unbound()` with the comment "WGSL is compiled by
the driver on every run". Second, the app process has no home directory, so an
enabled store must be pointed at an app-writable cache root explicitly.

## 3. Options to eliminate the JIT cost

### A. Driver pipeline cache in the vendored `cubecl-wgpu` (recommended first)

wgpu's own docs say pipeline caches are the way to reuse GPU machine-code
generation between runs, are especially relevant on Android where drivers leave
caching to the application, and currently work on the Vulkan backend - which is
exactly what the Adreno path uses.

What it takes, all inside the crate we already vendor:

1. create one `wgpu::PipelineCache` per device in `WgpuServer::new`, from saved
   `get_data()` bytes when present (`PipelineCacheDescriptor { data, fallback:
   true, .. }`), using `wgpu::util::pipeline_cache_key(&adapter_info)` as the
   file key;
2. pass `cache: Some(&cache)` in `create_pipeline`
   (`vendor/cubecl-wgpu/src/backend/base.rs:330`);
3. persist `pipeline_cache.get_data()` to the app files dir on shutdown (or
   after warm-up), atomically (temp file + rename).

The device already requests every adapter feature except
`MAPPABLE_PRIMARY_BUFFERS`, so `Features::PIPELINE_CACHE` is enabled wherever
the adapter exposes it. This does not remove the pipelines from memory and does
not help the first launch; it removes the Adreno compile from every later
launch, which is the expensive part of the ~1 s warm-up and the 5.5-7 s cold
frame. Steady-state RSS is unchanged.

### B. Autotune AOT / reduction

- Stopgap without any feature change: `CUBECL_AUTOTUNE_LEVEL=minimal` cuts the
  candidate bounds the tuner explores (60% of peak instead of the default 80%),
  so fewer candidate pipelines are compiled and retained.
- Real fix: enable `persistence` and import a pre-warmed environment bundle, so
  tune results are reused and candidates are not recompiled each launch. This
  pulls the Turso backend into the APK and needs an explicit cache root.

### C. Persist WGSL codegen artifacts

Mirror the existing SPIR-V store for the WGSL path: store the compiled WGSL
text under `KernelCacheKey`, load it on a hit and skip `WgslCompiler`. This
requires a `cubecl-server` patch (or vendoring it) and only saves codegen plus
naga parsing, not the driver compile - so it is lower value than A unless the
Adreno compiler turns out to be cheap.

### D. Build-time kernel bundle (closest to true AOT codegen)

Use `DryRun` to warm the graph on a development host, export the environment
bundle, ship it in the APK, import at first launch. Because `KernelId` includes
`cube_dim`, which elementwise ops derive from the element count, a bundle is
per (profile, resolution): the shipped set must cover the resolutions the app
can open, or the launch-time miss recompiles. This also needs the store enabled
and a WGSL load path (C). It is a real project, and it still leaves the driver
compile to A.

### E. Bound or scope the in-memory cache

The working set is every kernel of the active graph, used every frame, so an
LRU would thrash. The useful policy is a generation-scoped clear: drop the
`pipelines` entries when an engine is rebuilt for a new resolution/profile.
That needs a clear hook in the vendored `cubecl-wgpu` and a signal from
`cam-burn`. It only matters if the app ever rebuilds engines mid-session; today
it builds one pair at startup.

### F. Reduce the number of kernels

Fusion would collapse elementwise chains into fewer kernels, but it is off
because `FusionTensor` hides the materialized buffer the AHB/display path
needs. Fixing that (or fusing only the interior of the graph) would reduce both
dispatch count and retained pipelines more than any cache tuning.

## 4. Recommendation

1. **Measure first (done 2026-12-15)**: 85 kernels at 1600x1200, +37 MB
   warm-up RSS, 111 MB VmHWM, 153 MB kgsl mappings. What is still missing is
   the cross-launch baseline: time the warm-up on two consecutive launches
   before patching, to size what the pipeline cache saves.
2. **Implement A** (pipeline cache) - small, contained in the vendored crate,
   and the only mechanism that skips the driver compiler. Verify by comparing
   warm-up time and RSS across two launches.
3. **Set `CUBECL_AUTOTUNE_LEVEL=minimal`** (or persist tune results, B) as a
   cheap companion.
4. Only pursue C/D if step 1 shows the CubeCL/naga half is a meaningful share
   of the cost; the driver half is what dominates today.

## 5. Measurement recipe

The app already logs `VmSize`/`VmRSS`/fds at engine build boundaries
(`build resources [...]` lines), which is where the warm-up delta above comes
from. To get the kernel count and the retained-vs-peak split:

```bash
# host reproduction against the same Adreno HAL (repo root, Termux)
cargo test -p cam-burn --features wgpu --lib burn_wgpu_processes_raw_frame -- --ignored

# scale it with the scratch probe (prints RSS/HWM/VmSize/kgsl per stage)
LD_LIBRARY_PATH=$PWD/target/debug/deps CUBECL_DEBUG_LOG=$PWD/.tmp/cubecl.log \
  ./target/debug/jit-probe fused 1600 1200

# kernel count: the compilation log writes one START_KERNEL_COMPILATION per kernel
grep -c START_KERNEL_COMPILATION .tmp/cubecl.log
```

On the device, the app-side equivalent:

```bash
setprop debug.softisp.burn_warm_up 1
grep "build resources" /sdcard/download/softisp-app.log
```

`CUBECL_DEBUG_LOG` is read by the app process only if it is set in its
environment (cubecl reads env vars, not system properties), so the host probe is
the practical way to count kernels.


## 6. Open questions

- Does the Adreno 618's Vulkan implementation honor `VkPipelineCache` across
  launches, and how large is `get_data()`? (wgpu validates vendor/device/driver
  version and falls back cleanly.)
- How many distinct kernels does the FUSED graph compile at 1600x1200? The
  probe answers this: 85 (82 at 4K), compiling 286 kB of WGSL.
- How much of the warm-up delta is retained pipeline/driver state versus
  transient compile memory? The probe's VmHWM answers it at 1600x1200:
  111 MB peak against 94.7 MB resident after warm-up (~16 MB transient); at
  4K the transient part is larger (~81 MB), which is the driver compiler's own
  working set.
- Is `persistence` acceptable size-wise in the APK (Turso), or should WGSL
  artifacts ride in a hand-rolled bundle section instead?
