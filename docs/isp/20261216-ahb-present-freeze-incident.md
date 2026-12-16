# AHB present freeze and fdsan abort

Status: fixed, 2026-12-16. Grounded in the on-device logs
(`/sdcard/download/softisp-app.log{,1}`) and in the host reproduction of the
same crash (`cargo test -p cam-burn --features wgpu --lib
burn_wgpu_processes_raw_frame -- --ignored`).

The device is the Redmi Note 9 Pro (Adreno 618, Vulkan 1.1.128, system Qualcomm
ICD). The app runs the Burn wgpu engine with two ISP workers.

## 1. Symptoms

- The preview showed a black screen (later a single lit pixel, then a real but
  frozen frame); the app aborted a few frames in.
- `stats` reported `presented a black frame: source=ahb host=0B ahb=0B
  display=ahb alpha_max=0` on every frame.
- The abort message was an fdsan violation:
  `fd 16 is owned by RandomAccessFile 0x70d3d61, was expected to be unowned`,
  with `ASurfaceTransaction_setBuffer` on the native stack.

These were three independent faults stacked on top of each other.

## 2. Root causes and fixes

### 2.1 SPIR-V compiler on a Vulkan 1.1 driver (device loss)

`cubecl-wgpu`'s runtime gate for its SPIR-V compiler only checked the extended
feature set, which the Adreno 618 ICD passes. The driver then lost the device
while compiling the first shader module:

```
ERROR [cubecl_wgpu::compute::device_poison] the wgpu device was lost (Unknown):
      Unexpected error variant (driver implementation is at fault)
```

and the process segfaulted writing through a mapping the driver had torn down.
The SPIR-V compiler needs Vulkan 1.2 (buffer device address and the SPIR-V
version it emits), which `cam-burn`'s `vulkan` feature already documents.

Fix: gate `supports_vulkan_compiler` on
`VkPhysicalDeviceProperties::api_version >= VK_API_VERSION_1_2` in the vendored
`cubecl-wgpu` (`vendor/cubecl-wgpu/src/backend/vulkan.rs`), so 1.1 drivers keep
the WGSL compiler. Commit `5f33d2e3`.

### 2.2 Missing `acquire_fence_fd` argument (fdsan abort)

`anw/src/ahb_display.rs` declared

```rust
type PfnAsurfaceTransactionSetBuffer =
    extern "C" fn(*mut ASurfaceTransaction, *mut ASurfaceControl, *mut c_void);
```

but the NDK signature is

```c
void ASurfaceTransaction_setBuffer(ASurfaceTransaction*, ASurfaceControl*,
                                   AHardwareBuffer*, int acquire_fence_fd);
```

The framework takes ownership of `acquire_fence_fd`, so `libui` closed and
exchanged ownership of a garbage register value - the fdsan abort. The fd
table dumped by the crash handler at abort time showed fd 16 already recycled
as an `eventfd`, which is why the named `RandomAccessFile` owner could not be
matched to a live descriptor.

Fix: declare the real signature and pass `-1` (no fence; the AHB write has
completed before present). Commit `88295344`.

### 2.3 Frozen preview (single buffer re-presented)

The AHB present path packs every frame into one AHB per worker and calls
`ASurfaceTransaction_setBuffer` with that same buffer again and again. The
compositor latches the first buffer, and the preview stays on it.

Fix: the wgpu surface path over the `ANativeWindow` is now the default
(`anw/src/wgpu_present.rs::enabled`), with the flag kept as an explicit
opt-out. The AHB path remains selectable with `SOFTISP_BURN_SURFACE=0` /
`debug.softisp.burn_surface=0`.

## 3. The AHB lock suspicion

The `ahb=0B` reading suggested that `AHardwareBuffer_lock` was failing, but it
is not the fault:

- `AhbOutputSlot::begin_gpu_window()` deliberately **unlocks** the CPU mapping
  before the GPU writes the AHB (the zero-copy contract), so the stats read an
  empty mapping and report black.
- A readback right after the GPU pack proved the AHB content is real:
  `len=1920000 nonzero=1850878 first=[7d, 5f, 3c, ff, ...]` - every word has
  alpha `0xff`, i.e. the pack shader ran over the whole frame.

So the AHB lock works; the black-frame warning is a stats artifact while the
GPU window owns the buffer.

### 3.1 Does the lock cause the re-present to fail?

No evidence for it, and the framework semantics point elsewhere:

- `AHardwareBuffer_lock` is only a CPU mapping. The BufferQueue tracks a
  buffer by its slot state (FREE / QUEUED / ACQUIRED / SHARED), which the CPU
  mapping does not change. A held lock cannot make `setBuffer` reject a
  buffer.
- The freeze is the single-buffer deadlock: after the first present the
  compositor keeps the buffer latched for display and does not release it
  while it is the current frame. Queueing the same slot again is rejected
  (the transaction API reports nothing), so the screen stays on frame 1 even
  though the GPU keeps rewriting that memory - the compositor has no damage
  and does not re-composite.
- The reverse experiment already ran: the wgpu surface path, which pulls
  buffers from the `ANativeWindow`'s BufferQueue (rotation across several
  slots), shows a live preview. The only difference that matters is rotation,
  not locking.

The AHB path can be made live by rotating at least two output buffers per
worker (or using the buffer-release callback); that is the experiment that
would settle it on-device.

## 4. Verification

- Host: the `cam-burn` wgpu test passes with the WGSL compiler; the SPIR-V path
  loses the device in the same way the device did.
- Device: `Burn output AHB GPU pack on`, frames processed with non-black
  content, no FATAL entries, and a live (not frozen) preview.

## 5. Follow-ups

- The first Burn frame logs `ERROR black output despite input signal`; later
  frames are fine.
- `stats` should report "AHB unmapped" instead of a black frame while the GPU
  window owns the buffer.
