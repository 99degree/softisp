//! The output AHB as a wgpu texture on the Burn device, and the pack pass
//! that writes the display tensor into it.
//!
//! The display AHB is an `R8G8B8A8_UNORM` image allocation (see `anw`'s
//! `ahb_output`), imported here as a `VkImage` over its external memory: the
//! AHB handle is imported into a dedicated `VkDeviceMemory`, bound to the
//! image, and wrapped through `wgpu-hal`'s `texture_from_raw`. This lives
//! inside `libcam_burn` because `as_hal` only matches when wgpu, wgpu-hal and
//! ash are one crate instance; the app's copy of wgpu is a different one.
//!
//! The pack pass is one render pass: a fullscreen triangle whose fragment
//! shader reads the display tensor (a read-only storage buffer) and writes
//! native RGBA into the AHB image. The queue is waited on before returning,
//! so the existing busy-flag handoff needs no fence of its own (the CPU
//! window path already blocks on the readback it replaces).

use std::ffi::c_void;
use std::num::NonZeroU64;
use std::sync::Mutex;

use burn::prelude::Tensor;
use burn_wgpu::wgpu::{self, hal};

use cam_types::AhbBinding;

/// The AHB is an `R8G8B8A8_UNORM` image; the pack writes RGBA8 into it.
const IMAGE_FORMAT: wgpu::TextureFormat = wgpu::TextureFormat::Rgba8Unorm;

/// Entries kept in the import cache. One slot per worker is the steady state;
/// a few more cover a pipeline rebuild without holding dead allocations.
const MAX_IMAGES: usize = 4;

/// Device-test trace: `/sdcard/download/softisp-burn-image-trace` turns on
/// the import/write lines the parent reads back from the app log.
fn trace_enabled() -> bool {
    use std::sync::OnceLock;
    static ON: OnceLock<bool> = OnceLock::new();
    *ON.get_or_init(|| std::path::Path::new("/sdcard/download/softisp-burn-image-trace").exists())
}

/// Count of successful image writes (the trace cadence).
static IMAGE_WRITES: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// One trace line for the first writes, then every 30th.
fn trace_write(width: u32, height: u32, offset: u64, size: u64) {
    use std::sync::atomic::Ordering;
    if !trace_enabled() {
        return;
    }
    let count = IMAGE_WRITES.fetch_add(1, Ordering::Relaxed);
    if count < 3 || count.is_multiple_of(30) {
        log::info!("burn AHB image: wrote {width}x{height} from tensor {offset}+{size} (#{count})");
    }
}

/// Log a fallback reason once per process.
///
/// A rejected image write falls back to the host decode every frame, so a
/// per-frame line would rotate the log; one line per reason is enough to
/// explain a device run.
fn warn_once(slot: &'static std::sync::OnceLock<()>, message: std::fmt::Arguments<'_>) {
    if slot.set(()).is_ok() {
        log::warn!("{message}");
    }
}

/// Identity of one imported AHB image.
///
/// The AHB address alone is not unique over a session (gralloc can recycle
/// one), so the slot generation and the extent complete the key: a new
/// allocation at an old address never hits a stale import.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct ImageKey {
    ahb: usize,
    generation: u64,
    width: u32,
    height: u32,
}

struct AhbImage {
    key: ImageKey,
    /// Kept alive with the view: the view does not own the texture.
    _texture: wgpu::Texture,
    view: wgpu::TextureView,
}

/// The AHB extent for a source frame under a rotation mode.
///
/// Modes 1 and 3 transpose (`cam_engine_common::display::rotate_steps`), so
/// the allocation is the source extent with width and height swapped; every
/// other mode (and an unknown one) keeps it. The pixel count is invariant,
/// which is what lets the capacity check stay on the source size.
fn pack_extent(frame_width: u32, frame_height: u32, rotate: i32) -> (u32, u32) {
    if matches!(rotate, 1 | 3) {
        (frame_height, frame_width)
    } else {
        (frame_width, frame_height)
    }
}

/// The render target extent for one frame.
///
/// The AHB allocation extent wins when the caller carries it; the expected
/// rotated extent is the fallback for callers that only fill `ptr`/`len`. A
/// mismatch means the slot still follows the previous frame's extent: the
/// frame falls back to the host path instead of rendering into the wrong
/// region (the presenter samples the whole allocation, so a smaller render
/// would leave the rest stale).
fn image_extent(
    binding_width: u32,
    binding_height: u32,
    frame_width: u32,
    frame_height: u32,
    rotate: i32,
) -> Option<(u32, u32)> {
    if frame_width == 0 || frame_height == 0 {
        return None;
    }
    let expected = pack_extent(frame_width, frame_height, rotate);
    if binding_width == 0 || binding_height == 0 {
        return Some(expected);
    }
    ((binding_width, binding_height) == expected).then_some(expected)
}

/// Validate the display tensor range before binding it.
///
/// The fragment shader reads three f32 planes of `width * height` values, so
/// the binding must hold `12 * pixels` bytes and start at a storage-aligned
/// offset (wgpu validates the latter too; failing early keeps the message
/// local instead of a validation panic).
fn check_source(
    offset: u64,
    size: u64,
    capacity: u64,
    width: u32,
    height: u32,
    alignment: u64,
) -> Result<(), String> {
    if alignment == 0 || !offset.is_multiple_of(alignment) {
        return Err(format!(
            "display tensor offset {offset} is not {alignment}-aligned"
        ));
    }
    let end = offset
        .checked_add(size)
        .ok_or_else(|| format!("display tensor range {offset}+{size} overflows"))?;
    if end > capacity {
        return Err(format!(
            "display tensor range {offset}+{size} exceeds buffer {capacity}"
        ));
    }
    let needed = width as u64 * height as u64 * 12;
    if size < needed {
        return Err(format!(
            "pack {width}x{height} needs {needed} input bytes of {size}"
        ));
    }
    Ok(())
}

const PACK_SHADER: &str = r#"
@group(0) @binding(0) var<storage, read> rgb: array<f32>;
// .x/.y: destination (AHB) extent, .z: rotation mode, .w: source width.
@group(0) @binding(1) var<uniform> dims: vec4<u32>;

@vertex
fn vs_main(@builtin(vertex_index) index: u32) -> @builtin(position) vec4<f32> {
    let x = f32(i32(index) - 1) * 2.0;
    let y = f32(i32(index & 1u)) * 4.0 - 1.0;
    return vec4<f32>(x, y, 0.0, 1.0);
}

@fragment
fn fs_main(@builtin(position) position: vec4<f32>) -> @location(0) vec4<f32> {
    let x = i32(position.x);
    let y = i32(position.y);
    if (x >= i32(dims.x) || y >= i32(dims.y)) {
        return vec4<f32>(0.0, 0.0, 0.0, 1.0);
    }
    let rotate = dims.z;
    // Modes 1 and 3 transpose, so the destination is H_s x W_s.
    let swap = rotate == 1u || rotate == 3u;
    let src_w = i32(dims.w);
    let src_h = select(i32(dims.y), i32(dims.x), swap);
    var sx = x;
    var sy = y;
    switch rotate {
        case 1u: {
            sy = src_h - 1 - x;
            sx = y;
        }
        case 2u: {
            sy = src_h - 1 - y;
            sx = src_w - 1 - x;
        }
        case 3u: {
            sy = x;
            sx = src_w - 1 - y;
        }
        case 4u: {
            sx = src_w - 1 - x;
        }
        case 5u: {
            sy = src_h - 1 - y;
        }
        default: {}
    }
    let index = u32(sy) * dims.w + u32(sx);
    let count = dims.w * u32(src_h);
    let r = clamp(rgb[index], 0.0, 1.0);
    let g = clamp(rgb[count + index], 0.0, 1.0);
    let b = clamp(rgb[2u * count + index], 0.0, 1.0);
    return vec4<f32>(r, g, b, 1.0);
}
"#;

/// The fullscreen-triangle pipeline that packs the display tensor into the
/// AHB image.
struct DisplayPack {
    pipeline: wgpu::RenderPipeline,
    layout: wgpu::BindGroupLayout,
    dims: wgpu::Buffer,
}

impl DisplayPack {
    fn new(device: &wgpu::Device) -> Self {
        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("ahb-pack"),
            source: wgpu::ShaderSource::Wgsl(PACK_SHADER.into()),
        });
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("ahb-pack"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: true },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Uniform,
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
            ],
        });
        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("ahb-pack"),
            bind_group_layouts: &[Some(&layout)],
            immediate_size: 0,
        });
        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("ahb-pack"),
            layout: Some(&pipeline_layout),
            vertex: wgpu::VertexState {
                module: &module,
                entry_point: Some("vs_main"),
                compilation_options: Default::default(),
                buffers: &[],
            },
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: None,
            multisample: wgpu::MultisampleState::default(),
            fragment: Some(wgpu::FragmentState {
                module: &module,
                entry_point: Some("fs_main"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format: IMAGE_FORMAT,
                    blend: None,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            multiview_mask: None,
            cache: None,
        });
        let dims = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("ahb-pack-dims"),
            size: 16,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        Self {
            pipeline,
            layout,
            dims,
        }
    }

    /// Pack `src[offset..offset + size]` into `target` and wait for the GPU.
    ///
    /// `width`/`height` are the source tensor extent; `rotate` maps them onto
    /// the destination AHB extent (see [`pack_extent`]) and orients the gather.
    #[allow(clippy::too_many_arguments)]
    fn pack(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        src: &wgpu::Buffer,
        offset: u64,
        size: u64,
        target: &wgpu::TextureView,
        width: u32,
        height: u32,
        rotate: i32,
    ) -> Result<(), String> {
        let alignment = device.limits().min_storage_buffer_offset_alignment as u64;
        check_source(offset, size, src.size(), width, height, alignment)?;
        let (target_width, target_height) = pack_extent(width, height, rotate);

        queue.write_buffer(
            &self.dims,
            0,
            &[
                target_width.to_le_bytes(),
                target_height.to_le_bytes(),
                (rotate as u32).to_le_bytes(),
                width.to_le_bytes(),
            ]
            .concat(),
        );
        let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("ahb-pack"),
            layout: &self.layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                        buffer: src,
                        offset,
                        size: NonZeroU64::new(size),
                    }),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: self.dims.as_entire_binding(),
                },
            ],
        });

        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("ahb-pack"),
        });
        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("ahb-pack"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: target,
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations {
                        // Every pixel inside the frame extent is written; the
                        // clear only covers the impossible remainder.
                        load: wgpu::LoadOp::Clear(wgpu::Color::BLACK),
                        store: wgpu::StoreOp::Store,
                    },
                })],
                depth_stencil_attachment: None,
                timestamp_writes: None,
                occlusion_query_set: None,
                multiview_mask: None,
            });
            pass.set_pipeline(&self.pipeline);
            pass.set_bind_group(0, &bind_group, &[]);
            pass.draw(0..3, 0..1);
        }
        queue.submit(Some(encoder.finish()));
        // The caller hands the AHB to the presenter without a release fence:
        // waiting here is what makes that handoff safe (same precedent as the
        // app-side pack).
        device
            .poll(wgpu::PollType::wait_indefinitely())
            .map(|_| ())
            .map_err(|error| format!("waiting for the AHB pack: {error}"))
    }
}

/// The Burn-device half of the display output: the wgpu runtime, the imported
/// AHB images and the pack pipeline.
pub(crate) struct GpuOutput {
    setup: burn_wgpu::WgpuSetup,
    images: Mutex<Vec<AhbImage>>,
    pack: Mutex<Option<DisplayPack>>,
}

impl GpuOutput {
    pub(crate) fn new(setup: burn_wgpu::WgpuSetup) -> Self {
        Self {
            setup,
            images: Mutex::new(Vec::new()),
            pack: Mutex::new(None),
        }
    }

    /// Write the `[1,3,H,W]` display tensor into the AHB, rotated by `rotate`.
    ///
    /// Returns the written (rotated, presented) extent, or `None` when this
    /// frame cannot take the image path (no AHB handle, stale allocation
    /// extent, undersized slot): the caller then falls back to the host
    /// decode. An import or pack failure is an `Err` with the same fallback
    /// available to the caller.
    pub(crate) fn write_display(
        &self,
        rgb: Tensor<4>,
        binding: AhbBinding,
        rotate: i32,
    ) -> Result<Option<(u32, u32)>, String> {
        let dims = rgb.dims();
        if dims.len() != 4 || dims[0] != 1 || dims[1] != 3 {
            return Err(format!(
                "display tensor has unexpected shape {dims:?}; expected [1,3,H,W]"
            ));
        }
        let (height, width) = (dims[2] as u32, dims[3] as u32);
        if binding.ptr.is_null() {
            static NO_HANDLE: std::sync::OnceLock<()> = std::sync::OnceLock::new();
            warn_once(
                &NO_HANDLE,
                format_args!("burn: output AHB binding carries no handle; using the host decode"),
            );
            return Ok(None);
        }
        let Some((image_width, image_height)) =
            image_extent(binding.width, binding.height, width, height, rotate)
        else {
            static STALE_EXTENT: std::sync::OnceLock<()> = std::sync::OnceLock::new();
            let (expected_width, expected_height) = pack_extent(width, height, rotate);
            warn_once(
                &STALE_EXTENT,
                format_args!(
                    "burn: output AHB extent {}x{} follows the previous frame, not \
                     {expected_width}x{expected_height}; using the host decode",
                    binding.width, binding.height
                ),
            );
            return Ok(None);
        };
        if binding.len < width as usize * height as usize * 4 {
            static UNDERSIZED: std::sync::OnceLock<()> = std::sync::OnceLock::new();
            warn_once(
                &UNDERSIZED,
                format_args!(
                    "burn: output AHB holds {} bytes, needs {}; using the host decode",
                    binding.len,
                    width as usize * height as usize * 4
                ),
            );
            return Ok(None);
        }
        // The graph output may keep a permuted physical layout (channels last
        // after a convolution); the shader indexes tightly packed NCHW rows.
        // Merging C and H into one axis is a view in the canonical layout and
        // a copy otherwise, exactly as the app-side pack does.
        let tensor = rgb.reshape([3 * height as usize, width as usize]).reshape([
            1,
            3,
            height as usize,
            width as usize,
        ]);
        // Keep the tensor handle bound until the pass waited: the raw buffer
        // below keeps the wgpu allocation alive, but only a live tensor keeps
        // cubecl's pool from reusing it for another allocation.
        let keep_alive = tensor.clone();
        let Some(buffer) = crate::wgpu_output::wgpu_tensor_buffer(tensor) else {
            static NOT_WGPU: std::sync::OnceLock<()> = std::sync::OnceLock::new();
            warn_once(
                &NOT_WGPU,
                format_args!(
                    "burn: display tensor is not on the wgpu backend; using the host decode"
                ),
            );
            return Ok(None);
        };
        let key = ImageKey {
            ahb: binding.ptr as usize,
            generation: binding.generation(),
            width: image_width,
            height: image_height,
        };
        // SAFETY: cam-burn handed over one boxed buffer clone; reclaim it once —
        // before the fallible import, so a failed import drops `src` instead of
        // leaking the boxed buffer (a persistently failing import would leak
        // one Box<wgpu::Buffer> per frame otherwise).
        let src = unsafe { *Box::from_raw(buffer.raw as *mut wgpu::Buffer) };
        let view = self.image_view(key)?;
        let device = &self.setup.device;
        let queue = &self.setup.queue;
        let result = {
            let mut pack = self.pack.lock().map_err(|_| "AHB pack mutex poisoned")?;
            let pack = pack.get_or_insert_with(|| DisplayPack::new(device));
            pack.pack(
                device,
                queue,
                &src,
                buffer.offset,
                buffer.size,
                &view,
                width,
                height,
                rotate,
            )
        };
        drop(src);
        drop(keep_alive);
        if result.is_ok() {
            trace_write(image_width, image_height, buffer.offset, buffer.size);
        }
        result.map(|()| Some((image_width, image_height)))
    }

    /// The render-target view for `key`, importing the AHB on first use.
    fn image_view(&self, key: ImageKey) -> Result<wgpu::TextureView, String> {
        let mut images = self
            .images
            .lock()
            .map_err(|_| "AHB image cache mutex poisoned")?;
        if let Some(image) = images.iter().find(|image| image.key == key) {
            return Ok(image.view.clone());
        }
        // SAFETY: the AHB is owned by the caller's output slot for the whole
        // run; the cache entry below keeps the imported texture alive with it.
        let texture = unsafe {
            import_ahb_texture(
                &self.setup.device,
                key.ahb as *mut c_void,
                key.width,
                key.height,
            )?
        };
        let view = texture.create_view(&wgpu::TextureViewDescriptor::default());
        if trace_enabled() {
            log::info!(
                "burn AHB image: imported {}x{} as a render target",
                key.width,
                key.height
            );
        }
        if images.len() >= MAX_IMAGES {
            images.remove(0);
        }
        images.push(AhbImage {
            key,
            _texture: texture,
            view: view.clone(),
        });
        Ok(view)
    }
}

/// Import `ahb` as an `R8G8B8A8_UNORM` wgpu texture usable as a render target.
///
/// A `VkImage` is created over the AHB's external memory, a dedicated
/// `VkDeviceMemory` is imported from the AHB handle and bound, and wgpu-hal's
/// `texture_from_raw` wraps it. wgpu-hal owns the image and the imported
/// memory afterwards and destroys both when the texture drops; the AHB itself
/// stays owned by the caller's slot.
///
/// The image is created in `COLOR_ATTACHMENT_OPTIMAL` and the wgpu tracker is
/// told `COLOR_TARGET`, so the render pass needs no transition and leaves the
/// memory in the same layout: the presenter can wrap it with the matching
/// initial state.
///
/// # Safety
/// `ahb` must stay valid for as long as the returned texture, and the Burn
/// device must be the Vulkan device that owns it.
unsafe fn import_ahb_texture(
    device: &wgpu::Device,
    ahb: *mut c_void,
    width: u32,
    height: u32,
) -> Result<wgpu::Texture, String> {
    use ash::vk;

    if ahb.is_null() || width == 0 || height == 0 {
        return Err("AHB texture import needs a buffer and a non-zero extent".into());
    }
    let hal_device = device
        .as_hal::<hal::api::Vulkan>()
        .ok_or("AHB texture import needs a Vulkan device")?;
    let raw_device = hal_device.raw_device();
    let raw_physical = hal_device.raw_physical_device();
    let raw_instance = hal_device.shared_instance().raw_instance();
    // On a driver without the AHB extension the entry points are null and
    // ash's loader would panic when called: check first and let the caller
    // fall back to the host path.
    let get_proc = |name: &std::ffi::CStr| unsafe {
        raw_instance.get_device_proc_addr(raw_device.handle(), name.as_ptr())
    };
    if get_proc(c"vkGetAndroidHardwareBufferPropertiesANDROID").is_none()
        || get_proc(c"vkGetMemoryAndroidHardwareBufferANDROID").is_none()
    {
        return Err(
            "VK_ANDROID_external_memory_android_hardware_buffer is not enabled on this \
             Vulkan device"
                .into(),
        );
    }
    let ahb_loader = ash::android::external_memory_android_hardware_buffer::Device::new(
        raw_instance,
        raw_device,
    );

    let mut props = vk::AndroidHardwareBufferPropertiesANDROID::default();
    ahb_loader
        .get_android_hardware_buffer_properties(ahb as *const vk::AHardwareBuffer, &mut props)
        .map_err(|error| format!("vkGetAndroidHardwareBufferPropertiesANDROID: {error:?}"))?;

    let mut external = vk::ExternalMemoryImageCreateInfo::default()
        .handle_types(vk::ExternalMemoryHandleTypeFlags::ANDROID_HARDWARE_BUFFER_ANDROID);
    // Initial layout COLOR_ATTACHMENT_OPTIMAL: the first use is the pack render
    // pass, and the presenter is told the same state when it imports the AHB.
    let create = vk::ImageCreateInfo::default()
        .image_type(vk::ImageType::TYPE_2D)
        .format(vk::Format::R8G8B8A8_UNORM)
        .extent(vk::Extent3D {
            width,
            height,
            depth: 1,
        })
        .mip_levels(1)
        .array_layers(1)
        .samples(vk::SampleCountFlags::TYPE_1)
        .tiling(vk::ImageTiling::OPTIMAL)
        // Mirror the presenter's import (sampled, color-attachable,
        // transferable) so two images over one AHB ask the driver for the same
        // memory shape; this image is only used as a color target here.
        .usage(
            vk::ImageUsageFlags::SAMPLED
                | vk::ImageUsageFlags::COLOR_ATTACHMENT
                | vk::ImageUsageFlags::TRANSFER_SRC,
        )
        .sharing_mode(vk::SharingMode::EXCLUSIVE)
        .initial_layout(vk::ImageLayout::COLOR_ATTACHMENT_OPTIMAL)
        .push_next(&mut external);
    let raw_image = match raw_device.create_image(&create, None) {
        Ok(image) => image,
        Err(error) => return Err(format!("vkCreateImage(AHB): {error:?}")),
    };

    let requirements = raw_device.get_image_memory_requirements(raw_image);
    let compatible = requirements.memory_type_bits & props.memory_type_bits;
    if compatible == 0 {
        raw_device.destroy_image(raw_image, None);
        return Err(format!(
            "no memory type for AHB: image needs {:#x}, AHB offers {:#x}",
            requirements.memory_type_bits, props.memory_type_bits
        ));
    }
    let memory_props = raw_instance.get_physical_device_memory_properties(raw_physical);
    let mut type_index = None;
    for index in 0..memory_props.memory_type_count {
        if compatible & (1 << index) == 0 {
            continue;
        }
        let flags = memory_props.memory_types[index as usize].property_flags;
        if type_index.is_none() || flags.contains(vk::MemoryPropertyFlags::DEVICE_LOCAL) {
            type_index = Some(index);
        }
    }
    let Some(type_index) = type_index else {
        raw_device.destroy_image(raw_image, None);
        return Err("no device-local memory type for the AHB image".into());
    };

    let mut dedicated = vk::MemoryDedicatedAllocateInfo::default().image(raw_image);
    let mut import = vk::ImportAndroidHardwareBufferInfoANDROID::default()
        .buffer(ahb as *mut vk::AHardwareBuffer);
    let allocate = vk::MemoryAllocateInfo::default()
        .allocation_size(requirements.size)
        .memory_type_index(type_index)
        .push_next(&mut import)
        .push_next(&mut dedicated);
    let memory = match raw_device.allocate_memory(&allocate, None) {
        Ok(memory) => memory,
        Err(error) => {
            raw_device.destroy_image(raw_image, None);
            return Err(format!("vkAllocateMemory(AHB image): {error:?}"));
        }
    };
    if let Err(error) = raw_device.bind_image_memory(raw_image, memory, 0) {
        raw_device.free_memory(memory, None);
        raw_device.destroy_image(raw_image, None);
        return Err(format!("vkBindImageMemory(AHB): {error:?}"));
    }

    let hal_texture = hal_device.texture_from_raw(
        raw_image,
        &hal::TextureDescriptor {
            label: Some("ahb-display"),
            size: wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: IMAGE_FORMAT,
            usage: wgpu::TextureUses::COLOR_TARGET,
            memory_flags: hal::MemoryFlags::empty(),
            view_formats: Vec::new(),
        },
        None,
        hal::vulkan::TextureMemory::Dedicated(memory),
    );
    let texture = device.create_texture_from_hal::<hal::api::Vulkan>(
        hal_texture,
        &wgpu::TextureDescriptor {
            label: Some("ahb-display"),
            size: wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format: IMAGE_FORMAT,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT,
            view_formats: &[],
        },
        wgpu::TextureUses::COLOR_TARGET,
    );
    Ok(texture)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Mirror of the pack shader's gather: destination `(x, y)` in the rotated
    /// extent maps to source `(sx, sy)` in the pre-rotate `src_width x
    /// src_height` tensor.
    fn rotate_source_pixel(
        rotate: i32,
        x: u32,
        y: u32,
        src_width: u32,
        src_height: u32,
    ) -> (u32, u32) {
        let (x, y) = (x as i64, y as i64);
        let (w, h) = (src_width as i64, src_height as i64);
        let (sx, sy) = match rotate {
            1 => (y, h - 1 - x),
            2 => (w - 1 - x, h - 1 - y),
            3 => (w - 1 - y, x),
            4 => (w - 1 - x, y),
            5 => (x, h - 1 - y),
            _ => (x, y),
        };
        (sx as u32, sy as u32)
    }

    #[test]
    fn extent_prefers_the_allocation_and_rejects_a_stale_one() {
        // A caller that carries the allocation extent: only an exact match
        // renders (the presenter samples the whole allocation).
        assert_eq!(image_extent(1920, 1080, 1920, 1080, 0), Some((1920, 1080)));
        assert_eq!(image_extent(1920, 1080, 960, 540, 0), None);
        // A caller that does not fill it falls back to the frame extent.
        assert_eq!(image_extent(0, 0, 960, 540, 0), Some((960, 540)));
        // An empty frame never renders.
        assert_eq!(image_extent(0, 0, 0, 10, 0), None);
    }

    #[test]
    fn extent_swaps_only_for_transposing_modes() {
        // Modes 1 and 3 transpose; 0/2/4/5 and an unknown mode keep the shape.
        for rotate in [0, 2, 4, 5, -1] {
            assert_eq!(pack_extent(1920, 1080, rotate), (1920, 1080));
            assert_eq!(
                image_extent(1920, 1080, 1920, 1080, rotate),
                Some((1920, 1080))
            );
            assert_eq!(image_extent(1080, 1920, 1920, 1080, rotate), None);
        }
        for rotate in [1, 3] {
            assert_eq!(pack_extent(1920, 1080, rotate), (1080, 1920));
            assert_eq!(
                image_extent(1080, 1920, 1920, 1080, rotate),
                Some((1080, 1920))
            );
            // A slot still at the previous (pre-rotate) extent is rejected.
            assert_eq!(image_extent(1920, 1080, 1920, 1080, rotate), None);
        }
        // No allocation extent: the expected rotated extent is assumed.
        assert_eq!(image_extent(0, 0, 1920, 1080, 3), Some((1080, 1920)));
    }

    #[test]
    fn rotated_gather_matches_the_host_rotation() {
        use cam_engine_common::display::rotate_frame;
        for (height, width) in [(2usize, 3usize), (3, 5), (7, 11), (11, 7)] {
            let plane: Vec<u32> = (0..height * width).map(|value| value as u32).collect();
            for mode in 0..=5 {
                let (rotated, dst_h, dst_w) = rotate_frame(&plane, height, width, mode).unwrap();
                let (expected_w, expected_h) = pack_extent(width as u32, height as u32, mode);
                assert_eq!((dst_w as u32, dst_h as u32), (expected_w, expected_h));
                assert_eq!(rotated.len(), plane.len());
                for y in 0..dst_h {
                    for x in 0..dst_w {
                        let (sx, sy) = rotate_source_pixel(
                            mode,
                            x as u32,
                            y as u32,
                            width as u32,
                            height as u32,
                        );
                        assert!(sx < width as u32 && sy < height as u32);
                        assert_eq!(
                            rotated[y * dst_w + x],
                            plane[sy as usize * width + sx as usize],
                            "mode {mode} destination ({x},{y}) of {width}x{height}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn source_range_must_be_aligned_and_hold_three_planes() {
        const ALIGN: u64 = 256;
        let (w, h) = (16u32, 8u32);
        let needed = w as u64 * h as u64 * 12;
        assert!(check_source(0, needed, needed, w, h, ALIGN).is_ok());
        assert!(check_source(256, needed, 256 + needed, w, h, ALIGN).is_ok());
        // Unaligned tensor suballocation.
        assert!(check_source(128, needed, 256 + needed, w, h, ALIGN).is_err());
        // Two planes instead of three.
        assert!(check_source(0, needed - 1, needed, w, h, ALIGN).is_err());
        // Range past the buffer.
        assert!(check_source(0, needed, needed - 1, w, h, ALIGN).is_err());
        // Overflow.
        assert!(check_source(u64::MAX - 1, 4, u64::MAX, w, h, ALIGN).is_err());
    }

    #[test]
    fn image_key_distinguishes_a_recycled_ahb_address() {
        let first = ImageKey {
            ahb: 0x1000,
            generation: 1,
            width: 64,
            height: 32,
        };
        let recycled = ImageKey {
            ahb: 0x1000,
            generation: 2,
            width: 64,
            height: 32,
        };
        let resized = ImageKey {
            generation: 1,
            width: 32,
            height: 16,
            ..first
        };
        assert_ne!(first, recycled);
        assert_ne!(first, resized);
    }
}
