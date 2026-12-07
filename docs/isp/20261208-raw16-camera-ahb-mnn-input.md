# RAW16 camera AHB as the MNN input

## Symptom

Every frame logged

```
input AHB rebind failed: rc=-6; rebind: AHB import failed for 'raw_frame';
restored backend memory; using host upload
```

and the preview stayed black (`[stats] rgb mean [0,0,0]`, `max 0`) while
inference reported success (`infer_done path=raw_zero_copy`, 480000 elements).
Disabling the input AHB (`/sdcard/download/softisp-input-ahb-off`) showed a
normal image immediately.

## Evidence

- MediaNDK delivers a padded RAW16 `AHardwareBuffer`
  (`AHARDWAREBUFFER_FORMAT_RAW16 = 0x20`, `anw/src/camera.rs`).
- Reproduced off-device with the real FUSED graph: a RAW16 AHB is rejected by
  `VulkanBufferFromAHB::create`, `mnn_rebind_ahb_device_memory` returns `-6`
  after restoring backend memory.
- Retrying is not the problem: after the first rejection the tensor stays
  unusable for the rest of the process. A build that latched off after the
  first failure still presented black frames.
- A BLOB AHB (the pooled input slot) imports fine, so the rejection is about
  the RAW16 buffer, not the AHB mechanism.
- The MNN input tensor is packed int32 words; the RAW16 plane has a row
  stride the MNN path does not follow anyway. Only the direct Vulkan engine
  has a strided RAW16 shader.

## Fix

- `pipeline_runner` latches the camera AHB format from the first frame. RAW16
  AHBs are no longer offered to the MNN worker, which uses the verified host
  upload path. Direct Vulkan keeps the AHB.
- `MnnEngine` latches a rejected AHB so a failed import is never retried
  (each attempt releases and re-acquires the input tensor's memory).

On device this removes the per-frame rebind failures and the preview is
non-black again (`[stats] rgb mean ~120-180`, `non-black 100%`).
