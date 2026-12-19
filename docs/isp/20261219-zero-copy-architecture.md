# Zero-copy input architecture: RAW16 packed-INT32 verbatim → GPU split (2026-12-19)

Status: **architecture record + workstream status** — the zero-copy mandate is
mid-flight (B2a implementing, B2b feasibility-verified, B3 planned). This doc
is the permanent trail; session scratch lives in `.agent/briefs/
20261219-zero-copy-audit.md` until it graduates here.

## The mandate (user, 2026-12-19, verbatim thread)

1. "there is no preprocess of frame by cpu and user expect it is fed raw
   buffer as tensor input for process in gpu/vulkan. so if there is tensor
   create etc should be not happening."
2. "the display block is essentially the zero copy to prepare ahb buffer for
   rgba8888 format so no need to copy at all. input is as same case. raw
   buffer as tensor input, treat them all int16/uint16 where only 10/12 bits
   valid thus can do by unpack* block and thus no need to copy too."
3. "right it is 1,1,h,w/2 and split is by gpu/tract engine not cpu"
4. "this kind of zero copy really not memcpy() and the ahb is from camera api
   and user expect this ahb is used or extract its fd from ahb and fed into
   tract engine, either completely ahb or fd or get the mmaped buffer ptr to
   tract as raw tensor, where mark as int32"
5. "tract must support this kind of bitwise shift and split for true zero copy"
6. "user suspect mnn case it is still not int32 input at all but fp32 and cpu
   pack for tensor. so make it clear to support int32 split to 2 int32 and
   then cast fp32. this is pure zero copy mandate."

**Target dataflow** (all engines): the RAW16 capture buffer (10/12-bit valid
samples) reaches the graph VERBATIM as packed INT32 `[1,1,H,W/2]` (each word =
two adjacent pixels, LE: low 16 bits = even pixel, high 16 bits = odd pixel);
the GPU splits each int32 into two int32s (integer domain FIRST —
`BitwiseAnd(0xFFFF)` even lane, `BitShift(16, RIGHT)` + `BitwiseAnd(0xFFFF)`
odd lane, sign-correct), then `Cast` INT32→FP32; everything downstream on GPU.
The endgame removes even the identical-bytes host memcpy: the AHB (or its
dma-buf fd / mmap ptr) backs the input tensor directly.

## Architecture principles (user directives, binding)

- **"softisp pipeline is shared with all engines"** — profile/chain/head
  composition is shared code (tract/burn/MNN/cpu/direct_vulkan). Default
  behavior must stay byte-identical for every engine; changes are opt-in via
  shared machinery.
- **"if lite profile suffered, other profile also suffer"** — a LITE change IS
  a shared-machinery change; the opt-in must live in the shared profile
  machinery (a `PipelineProfile` field), never a LITE-only hack.
- **"all pipeline profile actually should share same block head for max
  compatibility and optimization"** — the packed32 gpu_split head is the
  preferred STANDARD primitive input head. "the primitive block is no
  different to fused blocks" — engine-specific fusion is INTERNAL
  (burn's JIT grouping opsets into a single vksubmit is the named exception
  mechanism; MNN's `isp.*` shader head is MNN's internal form).
- **"if set to use32 bit head, then unpack32* is used. that simple. use the
  fused block or not is dependent on later logic that check for avail block
  enabled in pipeline ... group them and replace the fused block"** — head
  selection is a simple flag; fused-vs-individual is the composition-time
  grouping logic (`fuse_stages.allows()` gates).
- **"there are conditions to check 16/32 head block already. if not, make it,
  if yes, use it"** — the conditions EXIST (the `head.rs` ladder below); use
  them. **"fused profile is a fused pipeline with optimizer logic to group
  primitive blocks into a fused blocks"** — confirmed: FUSED = primitive chain
  + `fuse_stages` grouping gates.
- **"should mark todo in code to go through at least mnn/tract/burn engine"**
  — in-code TODO markers at the shared seams carry the engine × profile
  matrix (added after B2a lands, to avoid rebase conflicts).

## The existing head ladder (`cam-isp/src/profile/chain/head.rs`, verified)

`push_input_head` selection ladder ("raw" path, in order):

| # | Condition | Head | Bits |
|---|---|---|---|
| 1 | `rotate_mode==0 && fuse_stages.allows(whole_pipeline)` | `RawInput16Block` + `PipelineAllBlock` (fused op: one sample/pixel, "no packed pair to split") | 16 |
| 2 | `fuse_stages.allows(unpack32_blc_normal_cfa)` | `NormalizeBlcUnpack32Cfa` MnnIspMin — packed INT32 verbatim, MNN shader splits | 32 packed fused |
| 3 | `fuse_stages.allows(unpack16_blc_normal_cfa)` | `NormalizeBlcUnpack16Cfa` MnnIspMin — INT16 verbatim | 16 fused |
| 4 | `fuse_stages.allows(unpack_blc_normal_cfa)` | `NormalizeBlcUnpackCfa` MnnIspMin — `[1,2,H,W/2]` INT32 boundary | 32 packed fused |
| 5 | `force_input16` flag | `RawFloatInputBlock` F32 + `UnpackCfaBlock(NativeFloat)` — comment: "MNN's Vulkan backend cannot execute the INT16→FLOAT Cast" (the GPU int16-limitation); tract's current CPU-widening path | F32 |
| 6 | `use_unpack` flag (LITE's DECLARED default) | `RawInputPackedBlock` `[1,2,H,W/2]` + HOST lane-split (`split_lanes`) + `UnpackBlock` ("Vulkan-safe Cast INT32→FLOAT32") + `CfaBlockPacked` | 32 packed primitive |
| 7 | else | legacy `RawInputBlock` INT32 `[1,1,H,W]` | 32 |

The landed **gpu_split variant is branch 6's GPU-split form** (`[1,1,H,W/2]`
verbatim + BitwiseAnd/BitShift on GPU instead of the host `split_lanes`).
Branch 6 is LITE's declared default — non-tract LITE users (burn's
`primitive_chain(LITE)`, `cam-burn/src/engine.rs:1254,1374,1394`) pay the
HOST lane-split today; they are B3+ zero-copy candidates (subject to
burn-ir lowering BitwiseAnd/BitShift — `onnx-ir-burn-ir` coverage question).

## Landed components (commits)

| Piece | Commit | What |
|---|---|---|
| Timing split | `025bfe12` (chain) | prepare/inference/post split — the measurement for the whole backlog; `inference_duration_ns` = `plan.run()` only |
| MNN AHB input fix | `06a8ff0d` | pooled BLOB slot bound for MNN input (drops the ~10 MB/frame `copyFromHostTensor`); central verification caught the dead-fix (slot-creation gate) and decoupled it |
| Vendored tract-wgpu | `067a170c` | `ShaderDtype::I32`, `bitand`/`shiftright` integer kernels (standalone dispatch — NOT fusion-eligible), I32→F32 cast, `wrap_external_buffer`/`wrap_external_tensor` (device-resident input, `ManuallyDrop` external lifetime); `[patch.crates-io]` per the cubecl-wgpu precedent |
| GPU-split block variant | `de5507f7` | `NormalizeBlcUnpack32Cfa::with_gpu_split()` — packed `[1,1,H,W/2]` INT32 input, sign-correct GPU split, Cast/Div/Concat → CFA Conv → BLC; output `[1,4,H/2,W/2]` F32 unchanged; cam-isp 971/0/6 |

## Audit verdicts (three read-only audits, 2026-12-19)

1. **tract-wgpu bitwise design**: buffer layer ALREADY supports I32 (tract-gpu
   `DeviceTensor::SUPPORTED_DT`); gap was only the WGSL dispatch layer (~4
   files, ~100 lines) — landed. Sign correctness: arithmetic `>>` needs the
   post-mask on the odd lane. Migration clean: host-split intermediate →
   GPU split with no graph-contract churn.
2. **MNN input path**: user's suspicion PARTIALLY CORRECT — MNN input is
   already verbatim packed INT32 RawInt (no CPU split/widening), but paid a
   ~10 MB/frame `copyFromHostTensor` because the camera RAW16 AHB (0x20) is
   rejected (`mnn_input_ahb_supported=false`) → pooled slot invalidated. Fixed
   (`06a8ff0d`); the no-memcpy endgame for MNN (binding the camera RAW16 AHB
   directly) needs an MNN importer change — documented follow-up.
3. **AHB fd feasibility**: `FEASIBLE-WITH-PATCHES` per the investigation,
   **CORRECTED by central verification**: NO tract-core fork is needed. The
   exotic-storage passthrough exists: `wrap_external_tensor` →
   `DeviceTensor::Owned(Box<dyn OwnedDeviceTensor>)` (tract-gpu
   tensor/mod.rs:25) → `.into_tensor()` (:188-191, `Tensor::from_storage`) →
   `Tensor` with `StorageKind::Exotic` (tract-data tensor.rs:390) →
   `set_inputs` stores the TValue as-is (plan.rs:837-845) → `GpuBinOp::eval`
   extracts via `to_device_tensor()` = `try_storage_as::<DeviceTensor>()`
   (ops/binary.rs:66-78) — NO upload, NO clone, NO fork. Remaining items:
   (a) `AhbBinding` carries the mapped ptr, not the raw `AHardwareBuffer*`
   handle/fd the import needs — additive contract gap; (b) `import_ahb_buffer`
   is `pub(crate)` in anw — cam-tract (dlopen'd) can't call it; move to a
   shared crate or replicate; (c) **acquire-fence handling** — nobody waits
   `AhbBinding.fences.acquire` today (MNN doesn't; wgpu_ahb.rs doesn't) —
   CORRECTNESS item for the implementing workstream; (d) on-device validation
   (Adreno ICD ext presence, wgpu 30 `create_buffer_from_hal` path).
4. **Input-side approach priority (user directive, 2026-12-20)**: "the ahb
   from camera, can use ahb api to get a mmaped addr* that fed to tract engine
   as frame input if tract engine not support ahb. it is only need to assure
   wgpu/vulkan can import it. if wgpu/vulkan support ahb directly it is fine.
   if not, this way as last resort." → precedence for feeding the camera AHB
   into tract as the frame input: **(1) preferred — wgpu/vulkan imports the
   AHB directly** (the engine consumes the AHB buffer as-is); **(2) last
   resort — AHB API → mmap'd addr (ptr)** wrapped as a GPU buffer and fed to
   tract through the exotic-storage passthrough (item 3,
   `wrap_external_tensor`) as a raw INT32 tensor — **conditional on assuring
   wgpu/vulkan can import the mmap'd buffer**. Either way the 10 MB/frame host
   upload (telemetry, rev 528e4f7b) disappears: the GPU reads the AHB/mmap'd
   memory directly, no host memcpy. Tract does not natively support AHB, so
   the mmap'd-addr last resort is the concrete near-term path unless direct
   wgpu/vulkan AHB import is verified present on the Adreno ICD.

## In-flight workstream status

Per the recording rule (mature → ROADMAP/docs, immature → brief), the
in-flight status of B2a (packed boundary + head switch), B2b (AHB fd
zero-copy) and B3 (profile unification) lives in
`.agent/briefs/20261219-zero-copy-audit.md` (landing log) until each piece is
verified and landed; it is recorded in `docs/overview/ROADMAP.md` only at
landing. This doc records the mature architecture only.

## Engine × profile input paths (current, verified)

| Engine | Input path today |
|---|---|
| tract | head ladder branch 5 (`force_input16` → F32 head, CPU u16→f32 widening at sensor resolution, inside the timed window) |
| MNN | FUSED `isp.unpack32_blc_normal_cfa` (packed INT32 verbatim, GPU shader split) + pooled-slot staging memcpy (`06a8ff0d`) |
| burn | head ladder branch 6 (`use_unpack` → `RawInputPackedBlock` + HOST `split_lanes` lane-split) |
| cpu/direct_vulkan | direct_vulkan has its own RAW16 AHB shader path (head.rs:44-46 comment); cpu = host |

Profiles share the ladder: LITE (tract, burn), FUSED (MNN, burn, anw default),
MED/HEAVY (burn), YUV (anw non-RAW), PRO/UNIFIED/HDR/TEST (tools). Any ladder
or block change here ripples across all of them — verify per this matrix. The
in-code TODO markers (user directive: "go through at least mnn/tract/burn")
will carry this matrix at the shared seams.