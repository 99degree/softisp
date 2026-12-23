# DirectVulkan read-once/write-once audit

Repo: `/data/data/com.termux/files/home/softisp` (master `44adee1f`), read-only analysis.
Question: does the read-once / write-once (single pass per pixel, no
read-write-read-write ping-pong) principle that the Burn tiled-execution design
applies to its op graph also apply to the DirectVulkan (DV) shaders?

Short answer: **yes, and it is already satisfied by construction.** The DV
FUSED path is not a chain of per-stage dispatches at all: the whole ISP chain
(head, LSC, demosaic, CCM, tone, the neighbourhood tail, saturation,
colorspace, auto-contrast, grayscale, display) is one compute dispatch of one
shader, `isp_image_in.comp`, which reads the source through gather windows and
writes the output image exactly once per pixel
(`cam-rust/cam-vulkan/direct_vulkan/isp_image_in.comp:784-802`). The only
second dispatch per frame is the statistics branch, and the only extra
staging dispatch is the input-format repack used when the AHB cannot be
imported directly. There are no intermediate `VkImage`/buffer materializations
between stages, so there is no RWRW ping-pong to remove.

---

## 1. What actually runs per frame (dispatch sequence)

`DirectVulkanEngine::process` picks one AHB path
(`cam-rust/cam-vulkan/src/engine.rs:276-331`). On the production path
(AHB in, image out) it calls `run_ahb_image_isp` which records, in a single
command buffer:

| # | dispatch | shader | evidence |
|---|---|---|---|
| 1 | fused ISP | `isp_image_in.comp` | `direct_vulkan.cpp:2436-2444` (`submit_isp_image`), `:4106` |
| 2 | stats branch (only when `plan.stages.stats`) | `stats_image_in.comp` | `direct_vulkan.cpp:2445-2447`, `:2293-2331` |

That is **1 ISP dispatch, +1 stats dispatch when statistics are requested**.
`direct_vulkan.cpp:2460-2465` counts exactly one `isp_dispatches++` per
`submit_isp_image`.

Two adjacent facts from the setup:

* Direct AHB import usually succeeds (`get_input_image`,
  `direct_vulkan.cpp:2122-2149`). Only when it fails does
  `regulate_input_image` (`:2043-2118`) run a ladder; rung 2 is a **separate**
  compute repack dispatch `raw16_repack.comp` writing an engine-owned R32F
  image (`record_compute_repack`, `:1824-1873`, dispatch at `:1871`). Rung 3 is
  a transfer copy, rung 4 a CPU copy. This is an input-format staging step,
  not an ISP stage.
* The `raw16_bgra*` shaders are the alternate single-dispatch variants for
  other input/output combinations (`submit`, `:2539-2604`; `submit_image`,
  `:2333`; `submit_strided_image`, `:2469-2537`). They are the same fused
  shader family ("Two modes share one dispatch shape",
  `raw16_bgra_image.comp:8-16`) and are mutually exclusive with
  `isp_image_in`, not additional passes.

No stage is dispatched separately. The DV engine has no per-stage `VkImage`
pool: the only persistent images are the imported input AHB view, the imported
output AHB image, the warp-grid staging buffer (`direct_vulkan.cpp:3191-3195`)
and the stats buffer.

---

## 2. Per-stage table (FUSED plan)

All rows below execute inside the **single** `isp_image_in.comp` dispatch
(`direct_vulkan.cpp:2444`), in `isp_pixel` order
(`isp_image_in.comp:741-782`). **Display is the terminal stage** - it is always
the last block of the chain (both the ONNX-composed pipeline and DV's own
chain), the orientation `rotate` is folded into it when present, and the
segment analysis below ends at display. "Intermediate bytes" is what the stage
materializes to DRAM at 2592x1940 in / 1296x970 out
(FUSED demosaics 2:1, `plan.rs:836-843`): every stage is register- or
shared-memory-only, so it is **0** for all of them; the one DRAM write is the
terminal display store, `1296*970*4 = 5,028,480 B ≈ 5.03 MB` (rgba8).

| stage | shader fn (file:line) | dispatch | single-pass? | intermediate bytes |
|---|---|---|---|---|
| head / unpack / BLC / normalize | `isp_color` window loop, `isp_image_in.comp:178-229` (`sample_at` :156, blc/wb :221) | fused #1 | yes (gather, reads source per tap) | 0 (registers) |
| LSC | `lsc_gain` :164-172, applied :222 | fused #1 | yes | 0 |
| demosaic (box/CFA quad) | `isp_color` :215-239 (per-plane box footprint) | fused #1 | yes (halo gather) | 0 |
| CCM (+ the FCS diagonal) | :241-245 | fused #1 | yes (pointwise) | 0 |
| tone / gamma | :247-251 | fused #1 | yes (pointwise) | 0 |
| rotate (orientation permutation, folded into the terminal display when present) | `isp_src_color` :263-285 | fused #1 | yes (index remap) | 0 |
| warp | `warp_stage` :705-727, `warp_bilinear` :691-703 (grid binding :30-34) | fused #1 | yes (gather, 4 taps) | 0 |
| CA | `ca_stage` :484-552 (`ca_bilinear` :450-462) | fused #1 | yes (gather, 4-12 taps) | 0 |
| LDCI | `ldci_stage` :325-343 (shared tile :87) | fused #1 | yes (halo 4, tile) | 0 (shared tile) |
| wavelet | `wavelet_stage` :353-366 | fused #1 | yes (halo 1) | 0 |
| bilateral | `bilateral_stage` :410-443 | fused #1 | yes (halo r) | 0 |
| EE | `ee_stage` :293-306 | fused #1 | yes (halo 1) | 0 |
| saturation | `isp_pixel` :770-771 | fused #1 | yes (pointwise) | 0 |
| colorspace | `colorspace_stage` :560-672 | fused #1 | yes (pointwise) | 0 |
| auto contrast | `auto_contrast_stage` :378-391 | fused #1 | yes (pointwise) | 0 |
| grayscale | `grayscale_stage` :681-683 | fused #1 | yes (pointwise) | 0 |
| display (terminal stage, rotate folded in) | `imageStore` :801 | fused #1 | one write per pixel | 5.03 MB (the output) |
| stats | `stats_image_in.comp:65-101` | dispatch #2 | yes (read input, atomic-accumulate) | 132,708 B stats buffer |

The one intra-dispatch barrier is the workgroup shared-tile barrier
(`isp_image_in.comp:794-797`, `barrier()` after `load_tile`). It is needed only
when a neighbourhood stage is present (`tile_needed()` :133-135); pointwise
chains skip it entirely. It is a workgroup-scope barrier for the haloed tile,
not a stage-to-stage global memory barrier.

The stats pass is a **branch**, not a ping-pong of the ISP output: it re-reads
the same read-only input image (10.06 MB) and accumulates into a separate
stats buffer with atomics (`stats_image_in.comp:78-100`).

---

## 3. RWRW / ping-pong hotspots ranked by bytes

There is no read-write-read-write ping-pong of any ISP tensor in DV. The
closest things to "extra passes over memory" are:

| rank | pass | traffic | note |
|---|---|---|---|
| 1 | fused ISP dispatch (`isp_image_in.comp`) | read ~10.06 MB source (× gather amplification) + write 5.03 MB | the one real pass; no intermediates |
| 2 | stats dispatch (`stats_image_in.comp`) | read 10.06 MB + write 132.7 KB atomics | second full read of the source, only when stats enabled |
| 3 | input repack staging rung 2 (`raw16_repack.comp`) | read 10.06 MB + write 10.06 MB R32F | only when direct AHB import fails |

Inside dispatch #1 there is a *compute* amplification worth naming even though
it is not a byte ping-pong: `isp_src_color` (and therefore the whole
head→demosaic→CCM→tone window) is evaluated once per shared-tile texel and per
gather tap, not once per output pixel. `load_tile` fills a 24×24 tile for a
16×16 output workgroup (`isp_image_in.comp:95-112`) = 576 evaluations per 256
output pixels (~2.25×) plus each evaluation runs the demosaic window loop
(:217-226). The CA and warp paths add 4-12 `isp_src_color` calls per output
pixel (:457-460, :519-525, :698-701). This is redundant *recomputation in
registers*, which is the DV analogue of the Burn RWRW problem, but it costs no
DRAM traffic.

---

## 4. What could be fused vs what needs a barrier

Comparing against the block inventory
(`docs/isp/20261223-isp-block-opset-inventory.md` §A, §1, §2):

**Already fused into one dispatch, no barrier needed (pointwise / index-remap):**
LSC, demosaic (1x1 box), CCM, tone, FCS, saturation, colorspace, auto-contrast,
grayscale, rotate, and the terminal display, plus the warp/CA gathers. Display
closes the chain (`imageStore`, `isp_image_in.comp:801`), with rotate folded in
as its index mapping; every segment below ends at it. The inventory's FUSED
segments `S2 = LSC→DemosaicCcm→Tone→EE` and `S4 = Saturation→Display`
(`inventory:100-102`) are exactly the pointwise runs DV already executes as one
kernel; DV folds all of them, plus warp/CA/rotate/colorspace/auto-contrast, into
the same dispatch.

**Neighbourhood (needs the workgroup shared-tile barrier, still one dispatch):**
EE (halo 1), LDCI (halo 4), wavelet (halo 1), bilateral (halo r), and the head
demosaic gather (halo 1). Inventory §1 lists these as the barrier-breaking ops
(`inventory:118-121`, `:141-151`). In DV they are already inside the single
dispatch with one shared-tile barrier (`isp_image_in.comp:796`), which is the
minimum: a neighbourhood stage cannot be merged with the next stage without
the halo being fully loaded first.

**Reduction (needs its own dispatch / full pass):** statistics
(`inventory:53-58`, `:110-115`). DV runs it as dispatch #2 over the input
domain (`stats_image_in.comp`), which is correct: it reduces 2592×1940 input
samples, while the ISP dispatch iterates 1296×970 output pixels, so they
cannot share an invocation. It could only be folded in by adding a per-input-
pixel stats branch to the ISP shader, i.e. paying stats work on every output
invocation.

Net: DV is already at the "one fused dispatch per segment" endpoint the Burn
design (`docs/performance/20261223-burn-tiled-execution-design.md`) and the
inventory are working toward. Nothing in the FUSED chain is separable into a
pointwise chain that needs re-fusing.

---

## 5. DV vs Burn, dispatch counts

* **DV:** 1 ISP dispatch + 1 stats dispatch (when enabled) = **2 dispatches
  per frame** on the production path; +1 repack staging dispatch only if
  direct import fails (`direct_vulkan.cpp:2444`, `:2330`, `:1871`). Each is a
  16×16-workgroup (ISP) or 256-wide (stats) full-frame kernel.
* **Burn:** `dispatches≈290` per frame per worker
  (`docs/performance/20261222-hot-path-split-study.md:6`, `:67`, `:221`;
  `docs/performance/20261223-burn-tiled-execution-design.md:96`), each a small
  lowered op → small SPIR-V module, with a ~22 ms replay floor at
  ~0.08 ms/op (`docs/performance/20261222-isp-opset-batching-and-single-shader-feasibility.md:72`).

So DV issues on the order of **100-145× fewer dispatches** than Burn
(≈2 vs ≈290), and the whole ISP chain runs as one kernel instead of ~290.
The trade DV pays is the register-level recomputation in §3 (halo/tap
re-evaluation) and the documented stage-order approximations
(`plan.rs:15-24`, `isp_image_in.comp:729-740`) rather than exact chain replay.
