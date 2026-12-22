# DirectVulkan input AHB: memory type selection

Date: 2026-12-23
Branch: `agent-dv-ahb-buffer` (worktree `~/worktree/dv-ahb-buffer`)
Status: implemented, waiting for the device gate

## Symptom

After `60b742d0` (allocate at the buffer requirement, `DEVICE_LOCAL`-preferred)
the input regulation ladder still falls through to the CPU copy:

```
regulation rung 2 failed after 0.0 ms: AHB import failed: req=10056960 ahb=10059776 types=0x18 last=5
regulation rung 3 failed after 0.0 ms: AHB import failed: req=10056960 ahb=10059776 types=0x18 last=5
```

`last=5` is the magnitude of `VK_ERROR_MEMORY_ALLOCATION_FAILED` (-5):
`vkAllocateMemory` refuses every memory type the AHB and the buffer have in
common. `types=0x18` is the candidate mask - bits 3 and 4.

## Memory type facts (probed on the device, 2026-12-23)

A ctypes probe against the system Vulkan loader (`vkGetPhysicalDeviceMemoryProperties`)
reports 7 memory types on this Adreno:

```
type 0: DEVICE_LOCAL
type 1: DEVICE_LOCAL|HOST_VISIBLE|HOST_CACHED
type 2: DEVICE_LOCAL|HOST_VISIBLE|HOST_CACHED|HOST_COHERENT
type 3: DEVICE_LOCAL
type 4: DEVICE_LOCAL|HOST_VISIBLE|HOST_COHERENT
type 5: DEVICE_LOCAL|PROTECTED          (256 MiB heap)
type 6: DEVICE_LOCAL|LAZILY_ALLOCATED
```

So bits 3 and 4 are **both `DEVICE_LOCAL`**: type 3 is device-local only,
type 4 is device-local and host-visible/coherent. They are not
`HOST_CACHED`/`LAZILY_ALLOCATED`, so a "skip lazily allocated" rule alone is
not what decides this import. A synthetic RAW16 `GPU_SAMPLED_IMAGE` AHB with
the camera geometry reproduces the AHB side exactly:
`allocationSize=10059776 memoryTypeBits=0x18` (types 3 and 4).

The same probe shows a buffer created with the AHB external-memory chain and
`STORAGE|TRANSFER_SRC|TRANSFER_DST` has `memoryTypeBits=0x5` (types 0 and 2)
on the vendor Adreno driver. The app runs through the softisp Vulkan loader,
which can select a Mesa/Turnip ICD instead (`vulkan.turnip.so` is loaded as
`vulkan.system.so`); the candidate mask in the device log (`0x18`) is that
driver's. The probe therefore cannot reproduce the app's exact driver from
Termux, but it does show that the memory type table is the thing to log - the
flags assumed from the mask alone were wrong.

## What wgpu (the Burn engine) actually does

`anw/src/wgpu_ahb.rs::import_ahb_buffer` does not go through wgpu-hal's
allocator for an AHB; it creates and allocates the buffer by hand:

* `VkBufferCreateInfo.usage = STORAGE_BUFFER | TRANSFER_SRC | TRANSFER_DST`,
  `sharingMode = EXCLUSIVE`, with `VkExternalMemoryBufferCreateInfo`
  (`ANDROID_HARDWARE_BUFFER_ANDROID`);
* `allocationSize = vkGetBufferMemoryRequirements(...).size` - the buffer
  requirement, not the AHB allocation size;
* `VkMemoryDedicatedAllocateInfo.buffer` plus
  `VkImportAndroidHardwareBufferInfoANDROID.buffer`, chained as
  `allocate -> dedicated -> import` (ash `push_next` inserts each struct in
  front of the existing chain);
* memory type: scan every type in `requirements.memoryTypeBits &
  props.memoryTypeBits`, keep the first and then replace it with every later
  `DEVICE_LOCAL` one - i.e. the **last** `DEVICE_LOCAL` candidate - with no
  retry pass when none is device-local (the first compatible type stays);
* no `VkMemoryAllocateFlagsInfo`: `DEVICE_ADDRESS` is only needed when the
  buffer was created with `SHADER_DEVICE_ADDRESS` usage, which the AHB import
  does not request.

## What was different in DirectVulkan

`create_ahb_buffer` already used the same usage flags, the same dedicated +
import chain in the same order, and the same two allocation sizes. The
differences were:

1. **Type order.** It tried every `DEVICE_LOCAL` type first (index order:
   type 3 before type 4) and then the non-device-local ones. wgpu lands on the
   *last* device-local type (type 4, the host-visible one) for this mask, so
   DV's first attempt was the type wgpu never tries first.
2. **No flags in the log.** The failure line named only the mask, so a device
   run could not tell which types it was and why they were refused.

## Change

`direct_vulkan.cpp`:

* `ahb_memory_type_rank()` ranks a candidate: host-visible device-local first,
  then device-local, then host-visible, then anything else, with
  `LAZILY_ALLOCATED` and `PROTECTED` last (they can never back a bound buffer
  on a device without protected memory, but they still get an attempt when
  nothing else is compatible, so the driver's answer is logged).
* `create_ahb_buffer` sorts the candidates by that rank (stable), keeps both
  allocation sizes (`req.size`, then `max(req.size, AHB allocationSize)`), and
  logs the chosen type index and its flags on success:
  `AHB imported as buffer size=... type=N flags=0x... (...) (req=... ahb=...)`.
* The failure line keeps its prefix and appends the candidate table:
  `... types=0x18 [4:DEVICE_LOCAL|HOST_VISIBLE|HOST_COHERENT 3:DEVICE_LOCAL] last=-5`.

The ladder (direct image, buffer + R32F repack, buffer + R16 transfer pack,
CPU copy) is unchanged, as is the output-AHB import that shares this function.

The Rust twin `cam_vulkan::sys::ahb_memory_type_rank` documents the order and
is unit-tested.

## Expected device log

```
direct_vulkan: AHB imported as buffer size=10056960 type=4 flags=0x7 (DEVICE_LOCAL|HOST_VISIBLE|HOST_COHERENT) (req=10056960 ahb=10059776)
direct_vulkan: input AHB regulated on the GPU (rung 2: buffer import + R32F compute repack, <ms> ms)
```

If the allocation is still refused, the failure line now names the candidate
types and their flags, which says whether the mask contains a host-visible
type at all.

## Assumptions

* The app's effective Vulkan driver is the one whose memory types are in
  `0x18`; the flags in the new log will confirm it on the next device run.
* `req.size`-sized dedicated allocation is legal for this AHB (the Burn
  recipe); the AHB-sized allocation stays as the second attempt.
* No `VkMemoryAllocateFlagsInfo` is needed: the buffer has no
  `SHADER_DEVICE_ADDRESS` usage.

## Verification commands

* `cargo fmt --all -- --check` (run in this worktree).
* `cargo test -p cam-vulkan --lib ahb_memory_type_rank` and the other
  `ahb_import_*` tests (main agent owns the build).
* `cargo clippy -p cam-vulkan --lib -- -D warnings`.
* Device gate: build + push the libs, launch with the input AHB enabled, then
  `grep -E "AHB imported as buffer|AHB import failed|regulated on the GPU" /sdcard/download/softisp-app.log`.
