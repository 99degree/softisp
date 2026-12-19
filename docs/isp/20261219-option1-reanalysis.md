# 2026-12-19 — Re-analysis: why option 1 (shared-device presenter) stalled

## What option 1 was

Prewarm the wgpu surface swapchain at startup while the device is idle
(`2c0f5d5b`), then present the Burn display tensor from a presenter thread
running on the **same** wgpu device/queue as inference.

## Evidence, run by run

| Run | Configuration | Trace result |
|-----|---------------|--------------|
| 12:20 | presenter thread, no prewarm, shared device | `configure: poll begin` → never returned (poll ignored its 500 ms timeout) |
| 12:58 | prewarm + presenter thread, shared device | prewarm OK (72 ms), `acquire` OK, `submit` OK, `present begin` → **no `present end`** |
| 14:41 | prewarm + shared device, AHB import failed | no presenter job at all; capture ran on the CPU path |
| 16:05 | presenter **device isolation** | AHB import 11 ms, acquire, submit, copy wait 90 ms, **present end in 4 ms** |
| 16:36 | isolation + window-ownership fix | same, present 7 ms, frames flowing |

## Is it API misuse?

The same API sequence (`get_current_texture` → render → `queue.submit` →
`queue.present`) is used in both options, and it completes in 4-7 ms on the
isolated device. So the calls themselves are not malformed - that part of the
doubt is confirmed.

What differs is **sharing one `VkDevice`/`VkQueue` between inference submits
and the present**:

- The present runs on a second thread while both workers keep submitting
  inference work to the same device/queue.
- wgpu serialises queue access with internal locks; the present holds
  `command_indices.write()` and the swapchain write lock across
  `vkQueuePresentKHR` (`wgpu-core-30.0.2/src/present.rs:355-356`,
  `vulkan/mod.rs:1504`).
- `vkQueuePresentKHR` itself has no timeout, and on Android it can block in
  the BufferQueue. Whether the shared queue/device is what *causes* the block,
  or only what makes it fatal for the rest of the pipeline, is not proven: the
  driver gives no reason.

Honest verdict: the stall is not explained by a wrong API call in our code.
It is a driver-level block that only becomes system-wide when the present
shares the device with inference. The user-visible difference between the
options is exactly that sharing.

## Decisive experiment, if wanted later

Present on the shared device once **while no inference is running** (e.g.
before the workers start). If that completes, the block is contention with
inference rather than the present API; if it still blocks, the shared
swapchain/device pairing itself is at fault. Both outcomes leave the
isolation fix valid.

## Decision: use both options' advantages

The current tree already combines them:

1. **Prewarm** (option 1's mechanism): the presenter device and swapchain are
   created and configured at startup while idle
   (`surface prewarmed in ~220-295 ms`).
2. **Device isolation** (option 2): the present runs on its own Vulkan
   instance/device, so a blocked present holds no inference lock.
3. **Containment/fallback**: `IN_FLIGHT` retires the surface path if a present
   never returns, and the AHB/CPU present path keeps the preview alive.

Measured throughput is the same for all three present methods
(~4.8-4.9 fps, inference-bound), so the combination costs nothing and keeps
the most robust handoff. See also
[`docs/performance/20261219-present-path-comparison.md`](../performance/20261219-present-path-comparison.md).
