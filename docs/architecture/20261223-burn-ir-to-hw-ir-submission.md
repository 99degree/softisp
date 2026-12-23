# How the Burn graph reaches the hardware (IR -> SPIR-V -> HW IR)

Notes from the 2026-12-23 session, answering: is the graph IR submitted to the
hardware as a whole, or does wgpu split it into many small SPIR-V kernels?

## Answer

wgpu/cubecl splits it. Nothing submits the graph IR as one unit.

1. `onnx-ir-burn-ir` lowers each ONNX op to one Burn IR operation
   (`LoweredGraph`, one op per entry).
2. `cam-rust/cam-burn/src/pipeline/runtime_graph.rs` (`RuntimeSession::run`)
   replays the list op by op as Burn tensor operations.
3. `vendor/cubecl-wgpu/src/compute/stream.rs` compiles each operation to its
   own compute kernel/SPIR-V module (cached by kernel signature and shapes),
   records the dispatch into a command encoder and submits every
   `tasks_max` tasks (default 32) or on sync.
4. The Vulkan driver compiles each SPIR-V module to ISA and executes them as
   separate dispatches. Vulkan has no whole-graph IR submission, and a
   `vkCmdDispatch` is a global barrier; the driver fuses instructions only
   *within* one module, never across dispatches.
5. `burn-wgpu/fusion` (`ec5948b1`) fuses elementwise chains at the Burn graph
   level before codegen, so fewer modules are emitted - but they are still
   separate SPIR-V modules, not one graph.

Contrast DirectVulkan (`cam-vulkan/direct_vulkan/direct_vulkan.cpp`): a handful
of hand-written compute pipelines from precompiled SPIR-V, with the ISP tail as
one fused shader dispatch (`isp_src_color` + `isp_color`). Few big kernels
instead of hundreds of small ones.

## What the numbers say

- Frame replay: ~290 dispatches after the Burn-IR optimizer (was 336).
- `tasks_max` (32) and `MAX_TOTAL_TASKS` (512) are **cubecl heuristics**, not
  hardware limits: the stream submits when `tasks_count >= tasks_max`, and
  `SubmissionLoad::regulate` polls the oldest submission once 512 tasks were
  submitted. A `CUBECL_WGPU_MAX_TASKS=512` A/B showed no wall-time change
  (336.0 vs 335.6 ms/frame).
- `gpu_ms` is ~300 ms of a ~330 ms frame: the wall is GPU execution, not
  submission overhead or CPU interpreter work.
- Modules are cached: 290 dispatches do not mean 290 compilations after
  warm-up. The per-frame cost is dispatch/launch plus GPU execution.

## What can be chained without a sync

- **Pointwise** (saturation -> display, BLC -> WB -> CCM -> tone): output pixel
  depends only on the same input pixel; a chain can run per pixel in registers
  as one kernel with no inter-block sync.
- **Neighborhood** (demosaic, LSC, EE): fuseable as one gather kernel, with a
  halo per tile.
- **Reduction/stats**: not chainable this way under the bit-identical contract;
  the result depends on all pixels, so a barrier or a second stage is required.
- **Rotate**: pure index remap; folds into the same gather.

## FUSED-chain inventory (2026-12-23)

`isp.unpack32_blc_normal_cfa` -> LSC `Mul` -> `isp.demosaic_ccm` -> `isp.tone`
-> `isp.ee` -> 16-node `SaturationBlock` -> `isp.display_bgra`, stats tapped
after the head.

- Only real RWRW left: `SaturationBlock` - 16 full-size tensors, ~120.8 MB
  written per frame at 1296x970 for a per-pixel computation that fits in
  registers (should be 1 read + 1 write).
- The `aux_hook_*` `Identity` tap copies (~35.2 MB) can be aliased instead of
  emitted.
- Everything else in FUSED is already single-dispatch. Primitive profiles still
  ping-pong in `ColorSpaceBlock` (45 nodes), `BilateralBlock` (~11),
  `ToneBlock` (5), `AutoContrastBlock` (<=5) and the head (4).
- Tile segments: maximal halo-local, shape-preserving run between barriers
  (`LSC->DemosaicCcm->Tone->EE`, halo 1; `Saturation->Display`, halo 0).
  Reductions stay full-frame; `Rotate` tiles 1:1.

## Implication

Each dispatch boundary is a synchronization point, so fewer/fatter SPIR-V
modules is the lever - via graph-level fusion and per-tile fused segments - and
the floor is the GPU execution time of the fused kernels, not the dispatch
count.
