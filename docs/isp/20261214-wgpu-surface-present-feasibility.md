# Presenting Burn output through a wgpu surface (feasibility)

Status: validated on device, 2026-12-14. Related:
[`20261213-burn-mnn-ahb-alignment.md`](20261213-burn-mnn-ahb-alignment.md),
[`20261213-output-ahb-sharing-methods.md`](20261213-output-ahb-sharing-methods.md),
[`../architecture/BURN_FRAMEWORK.md`](../architecture/BURN_FRAMEWORK.md).

## 1. Why this route

The AHB write path is blocked twice over: the wgpu device does not enable
`VK_ANDROID_external_memory_android_hardware_buffer` (the driver advertises
it), and Path B re-setting one BLOB AHB per worker freezes after the first
frame. A wgpu surface sidesteps both: the presentation engine owns buffer
rotation, and the frame is rendered straight into the swapchain image, which
is the compositor's buffer. No AHB allocation, no import, no Path B.

## 2. Verified API facts (wgpu 30, installed sources)

- `wgpu::Instance::create_surface_unsafe(SurfaceTargetUnsafe::RawHandle {
  raw_display_handle, raw_window_handle })` exists
  (`wgpu-30.0.2/src/api/instance.rs:271`).
- `wgpu::rwh` re-exports `raw_window_handle`, which has
  `AndroidNdkWindowHandle::new(NonNull<c_void>)` and
  `RawDisplayHandle::Android(AndroidDisplayHandle::empty())`.
- `wgpu-hal` Vulkan maps `RawWindowHandle::AndroidNdk` to
  `vk::AndroidSurfaceCreateInfoKHR` (`wgpu-hal-30.0.2/src/vulkan/instance.rs:909`).
- `Surface: Send + Sync`, with `get_capabilities(&adapter)`, `configure`,
  `get_current_texture()` and `SurfaceTexture::present()`.
- `Adapter::create_device_from_hal` and `Device::as_hal` are public, so the
  raw Vulkan handles stay reachable (not needed for this route).

## 3. Design sketch

1. **Surface creation (app thread, window owner).**
   `WindowTarget` already owns the `ANativeWindow`; add an accessor for the
   raw pointer. Create the surface once:
   `instance.create_surface_unsafe(RawHandle { raw_display_handle:
   Some(AndroidDisplayHandle::empty().into()), raw_window_handle:
   AndroidNdkWindowHandle::new(ptr.cast()).into() })`.
   Keep it alive as long as the window (the surface is `'static` via the raw
   handle, so the app must guarantee the window outlives it).
2. **Device.** Use the process-wide `WgpuSetup` (instance, adapter, device,
   queue) that `BurnEngine` already owns and exposes. Configure:
   `surface.configure(&device, &SurfaceConfiguration { usage:
   RENDER_ATTACHMENT, format, width, height, present_mode, ..capabilities })`.
3. **Worker render.** After the ISP graph produces the `[1,3,H,W]` display
   tensor, the worker stages its buffer (the existing `GpuDisplay` guard),
   gets `surface.get_current_texture()`, and runs one fullscreen render pass:
   - vertex: a fullscreen triangle, no vertex buffer;
   - fragment: reads the RGB planes from a read-only storage buffer (the
     tensor buffer, with its offset), writes `vec4` in the surface format's
     channel order.
   Then `present()`. The tensor guard is held until after present.
4. **Synchronisation.** `present()` is the swapchain hand-off; no AHB fence or
   `device.poll(Wait)` is needed. Keep the tensor allocation alive until the
   submitted commands are done (wgpu keeps the buffer alive; the cubecl pool
   reuse hazard means the guard should be held until the next frame or a
   poll).
5. **Fallback.** If surface creation/configuration fails, keep the current
   CPU blit (the working path).

## 4. Open questions / risks

- **Window ownership.** The app uses the `ANativeWindow` for the CPU blit and
  (previously) the AHB presenter. Mixing `ANativeWindow_lock` with a Vulkan
  surface on the same window is undefined. Switch the Burn path to the
  surface exclusively when it is enabled, and leave the other paths for other
  engines.
- **Resize/orientation.** The surface must be reconfigured when the window
  size changes; `render_once` already tracks the window geometry.
- **Format and color.** Choose the first `Rgba8Unorm`/`Bgra8Unorm` from
  `capabilities.formats` and swizzle in the fragment shader accordingly. Tone
  mapping is already applied by the ISP graph.
- **Aspect ratio.** The CPU blit letterboxes; the shader must do the same
  (map fragment position through the display area) or the preview stretches.
- **Thread placement.** `Surface` is `Send + Sync`, so the worker can render;
  if `present()` must run on the window thread, render on the worker and send
  the finished texture back (textures are not `Send`), so prefer presenting
  from the worker and validate on device.
- **Turnip WSI.** The driver must implement `VK_KHR_android_surface` for this
  window; the app already presents to the same window through the CPU path,
  so the surface itself is valid. Not yet verified for the Vulkan WSI.

## 5. Effort and test plan

Estimated medium effort: a `wgpu_present` module (surface + pipeline +
shader), a `Done` field carrying the staged display guard, and a marker-file
switch (`softisp-burn-surface`) so the CPU blit stays the default until the
surface is proven.

Test plan on device:
1. Enable the marker, restart, confirm the log reports surface configuration
   (format, size) and that frames present without errors.
2. Visual check (motion, colour, aspect) against the CPU-blit path.
3. Measure `present` and frame time; the win is the blit (~13 ms) plus not
   locking the AHB.
4. Keep the AHB/Path B path only as a comparison, then delete it if the
   surface wins.

## 6. Recommendation

This is the only output-sharing route with no driver-matrix blocker. It is
more work than the AHB experiments, but it is the one that can actually
present a Burn frame without a CPU read of the display buffer.

## 7. Result (2026-12-14)

Implemented in `anw/src/wgpu_present.rs` and validated on device: the
preview shows live, correctly oriented frames with the surface path active
(`present 0.0 ms`, no app-side present). The path is enabled by
`/sdcard/download/softisp-burn-surface` (or `SOFTISP_BURN_SURFACE`) and is
skipped otherwise.

Fixes found while bringing it up, worth remembering:

- The surface must be configured with the `ANativeWindow` extent, not the ISP
  output size, or the image stretches.
- `Surface::configure` panics if GPU work is in flight; configure at creation
  and poll the device before any reconfigure.
- The rotation mapping must be derived as destination -> source from
  `rotate_frame`'s transpose/flip steps; modes 1 and 3 swap x/y.
- The display tensor's stream must be flushed (`ComputeClient::flush`)
  before its buffer is read outside Burn, or the surface samples zeros (a
  black frame). The CPU path hid this because `into_data()` synchronises.
