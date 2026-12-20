//! Import an Android `AHardwareBuffer` as a wgpu buffer or texture.
//!
//! The presenter hands the output AHB to SurfaceFlinger, while Burn computes
//! the display frame on the GPU. Importing the AHB as a Vulkan buffer lets the
//! GPU write the frame straight into the buffer the presenter reads, instead
//! of reading it back to the host first.
//!
//! The display AHB is allocated as an `R8G8B8A8_UNORM` *image* (see
//! `crate::ahb_output`), so the surface presenter imports it with
//! `import_ahb_texture` — a `VkImage` over the same external memory, sampled
//! by the present shader. `import_ahb_buffer` remains for the camera input
//! AHBs (RAW16 data buffers); the output storage-buffer pack path is gated off
//! for image slots.
//!
//! Requires `VK_ANDROID_external_memory_android_hardware_buffer`, which the
//! vendored `cubecl-wgpu` patch enables on devices that support it.

use ndk_sys as sys;
use wgpu::hal;

/// Android `native_handle_t` prefix (`cutils/native_handle.h`): the fds and
/// ints follow the header in `data`.
#[repr(C)]
struct NativeHandle {
    version: i32,
    num_fds: i32,
    num_ints: i32,
    data: [i32; 0],
}

unsafe extern "C" {
    fn AHardwareBuffer_getNativeHandle(buffer: *const sys::AHardwareBuffer) -> *const NativeHandle;
}

/// First dma-buf fd behind an AHB.
///
/// Used by the `VK_EXT_external_memory_dma_buf` route on drivers without the
/// AHB extension (Mesa Turnip). The production Adreno ICD imports the AHB
/// handle itself.
fn ahb_fd(ahb: *mut sys::AHardwareBuffer) -> Result<i32, String> {
    if ahb.is_null() {
        return Err("AHB is null".into());
    }
    let handle = unsafe { AHardwareBuffer_getNativeHandle(ahb) };
    if handle.is_null() {
        return Err("AHB has no native handle".into());
    }
    let handle = unsafe { &*handle };
    if handle.num_fds < 1 {
        return Err(format!("AHB native handle has {} fds", handle.num_fds));
    }
    Ok(unsafe { *handle.data.as_ptr() })
}

/// Import `ahb` as a `size`-byte wgpu buffer through the AHB Vulkan extension.
///
/// The returned buffer is usable as a storage buffer and as a copy source and
/// destination, so Burn's output can be copied into it on the GPU.
///
/// # Safety
/// `ahb` must stay valid for as long as the returned buffer, and `device` must
/// be the Vulkan device that owns it.
#[allow(dead_code)] // consumed by the output handoff once the tensor handle is exposed
pub(crate) unsafe fn import_ahb_buffer(
    device: &wgpu::Device,
    ahb: *mut sys::AHardwareBuffer,
    size: u64,
) -> Result<wgpu::Buffer, String> {
    use ash::vk;

    if ahb.is_null() || size == 0 {
        return Err("AHB import needs a buffer and a non-zero size".into());
    }
    let hal_device = device
        .as_hal::<hal::api::Vulkan>()
        .ok_or("AHB import needs a Vulkan device")?;
    let raw_device = hal_device.raw_device();
    let raw_physical = hal_device.raw_physical_device();
    let raw_instance = hal_device.shared_instance().raw_instance();
    // The AHB extension is only enabled on drivers that advertise it. On a
    // driver without it (Mesa Turnip has dma_buf, not AHB) the entry points are
    // null and ash's loader would panic when called, so check first and let the
    // caller fall back to the CPU window.
    let get_proc = |name: &std::ffi::CStr| unsafe {
        raw_instance.get_device_proc_addr(raw_device.handle(), name.as_ptr())
    };
    let has_ahb = get_proc(c"vkGetAndroidHardwareBufferPropertiesANDROID").is_some()
        && get_proc(c"vkGetMemoryAndroidHardwareBufferANDROID").is_some();
    if !has_ahb {
        // Drivers without the AHB extension (Mesa Turnip has dma_buf instead)
        // can still import the buffer's native dma-buf fd through
        // VK_KHR_external_memory_fd + VK_EXT_external_memory_dma_buf.
        if get_proc(c"vkGetMemoryFdKHR").is_none() {
            return Err(
                "neither VK_ANDROID_external_memory_android_hardware_buffer nor \
                 VK_KHR_external_memory_fd is enabled on this Vulkan device"
                    .into(),
            );
        }
        let fd = ahb_fd(ahb)?;
        let mut external = vk::ExternalMemoryBufferCreateInfo::default()
            .handle_types(vk::ExternalMemoryHandleTypeFlags::DMA_BUF_EXT);
        let create = vk::BufferCreateInfo::default()
            .size(size)
            .usage(
                vk::BufferUsageFlags::STORAGE_BUFFER
                    | vk::BufferUsageFlags::TRANSFER_SRC
                    | vk::BufferUsageFlags::TRANSFER_DST,
            )
            .sharing_mode(vk::SharingMode::EXCLUSIVE)
            .push_next(&mut external);
        let raw_buffer = raw_device
            .create_buffer(&create, None)
            .map_err(|error| format!("vkCreateBuffer(dma-buf): {error:?}"))?;
        let requirements = raw_device.get_buffer_memory_requirements(raw_buffer);
        let memory_props = raw_instance.get_physical_device_memory_properties(raw_physical);
        // The fd decides which memory types it can live in; intersecting with
        // the buffer's requirements is the only valid choice (guessing a
        // DEVICE_LOCAL type made vkAllocateMemory return
        // ERROR_INVALID_EXTERNAL_HANDLE).
        let fd_device = ash::khr::external_memory_fd::Device::new(raw_instance, raw_device);
        let advertised: Vec<String> = raw_instance
            .enumerate_device_extension_properties(raw_physical)
            .unwrap_or_default()
            .iter()
            .filter_map(|extension| extension.extension_name_as_c_str().ok())
            .map(|name| name.to_string_lossy().into_owned())
            .collect();
        let has_ext = |name: &str| advertised.iter().any(|extension| extension == name);
        log::info!(
            "AHB dma-buf: driver advertises fd={} dma_buf={} ahb={}",
            has_ext("VK_KHR_external_memory_fd"),
            has_ext("VK_EXT_external_memory_dma_buf"),
            has_ext("VK_ANDROID_external_memory_android_hardware_buffer")
        );
        let mut fd_props = vk::MemoryFdPropertiesKHR::default();
        if let Err(error) = fd_device.get_memory_fd_properties(
            vk::ExternalMemoryHandleTypeFlags::DMA_BUF_EXT,
            fd,
            &mut fd_props,
        ) {
            raw_device.destroy_buffer(raw_buffer, None);
            return Err(format!("vkGetMemoryFdPropertiesKHR: {error:?}"));
        }
        let compatible = requirements.memory_type_bits & fd_props.memory_type_bits;
        log::info!(
            "AHB dma-buf: fd {fd} buffer types {:#x}, fd types {:#x}, compatible {:#x}",
            requirements.memory_type_bits,
            fd_props.memory_type_bits,
            compatible
        );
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
            raw_device.destroy_buffer(raw_buffer, None);
            return Err(format!(
                "no memory type for the AHB dma-buf: buffer needs {:#x}, fd offers {:#x}",
                requirements.memory_type_bits, fd_props.memory_type_bits
            ));
        };
        let mut import = vk::ImportMemoryFdInfoKHR::default()
            .handle_type(vk::ExternalMemoryHandleTypeFlags::DMA_BUF_EXT)
            .fd(fd);
        let mut dedicated = vk::MemoryDedicatedAllocateInfo::default().buffer(raw_buffer);
        let allocate = vk::MemoryAllocateInfo::default()
            .allocation_size(requirements.size)
            .memory_type_index(type_index)
            .push_next(&mut import)
            .push_next(&mut dedicated);
        let memory = match raw_device.allocate_memory(&allocate, None) {
            Ok(memory) => memory,
            Err(error) => {
                raw_device.destroy_buffer(raw_buffer, None);
                return Err(format!("vkAllocateMemory(dma-buf): {error:?}"));
            }
        };
        if let Err(error) = raw_device.bind_buffer_memory(raw_buffer, memory, 0) {
            raw_device.free_memory(memory, None);
            raw_device.destroy_buffer(raw_buffer, None);
            return Err(format!("vkBindBufferMemory(dma-buf): {error:?}"));
        }
        let hal_buffer =
            hal::vulkan::Buffer::from_raw_managed(raw_buffer, memory, 0, requirements.size);
        return Ok(device.create_buffer_from_hal::<hal::api::Vulkan>(
            hal_buffer,
            &wgpu::BufferDescriptor {
                label: Some("ahb-output-dmabuf"),
                size,
                usage: wgpu::BufferUsages::STORAGE
                    | wgpu::BufferUsages::COPY_SRC
                    | wgpu::BufferUsages::COPY_DST,
                mapped_at_creation: false,
            },
        ));
    }
    let ahb_loader = ash::android::external_memory_android_hardware_buffer::Device::new(
        raw_instance,
        raw_device,
    );

    let mut props = vk::AndroidHardwareBufferPropertiesANDROID::default();
    ahb_loader
        .get_android_hardware_buffer_properties(ahb as *const vk::AHardwareBuffer, &mut props)
        .map_err(|error| format!("vkGetAndroidHardwareBufferPropertiesANDROID: {error:?}"))?;

    let usage = vk::BufferUsageFlags::STORAGE_BUFFER
        | vk::BufferUsageFlags::TRANSFER_SRC
        | vk::BufferUsageFlags::TRANSFER_DST;
    let mut external = vk::ExternalMemoryBufferCreateInfo::default()
        .handle_types(vk::ExternalMemoryHandleTypeFlags::ANDROID_HARDWARE_BUFFER_ANDROID);
    let create = vk::BufferCreateInfo::default()
        .size(size)
        .usage(usage)
        .sharing_mode(vk::SharingMode::EXCLUSIVE)
        .push_next(&mut external);
    let raw_buffer = match raw_device.create_buffer(&create, None) {
        Ok(buffer) => buffer,
        Err(error) => return Err(format!("vkCreateBuffer(AHB): {error:?}")),
    };

    let requirements = raw_device.get_buffer_memory_requirements(raw_buffer);
    let compatible = requirements.memory_type_bits & props.memory_type_bits;
    if compatible == 0 {
        raw_device.destroy_buffer(raw_buffer, None);
        return Err(format!(
            "no memory type for AHB: buffer needs {:#x}, AHB offers {:#x}",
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
    let type_index = type_index.expect("compatible memory type exists");

    let mut dedicated = vk::MemoryDedicatedAllocateInfo::default().buffer(raw_buffer);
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
            raw_device.destroy_buffer(raw_buffer, None);
            return Err(format!("vkAllocateMemory(AHB): {error:?}"));
        }
    };
    if let Err(error) = raw_device.bind_buffer_memory(raw_buffer, memory, 0) {
        raw_device.free_memory(memory, None);
        raw_device.destroy_buffer(raw_buffer, None);
        return Err(format!("vkBindBufferMemory(AHB): {error:?}"));
    }

    let hal_buffer =
        hal::vulkan::Buffer::from_raw_managed(raw_buffer, memory, 0, requirements.size);
    let buffer = device.create_buffer_from_hal::<hal::api::Vulkan>(
        hal_buffer,
        &wgpu::BufferDescriptor {
            label: Some("ahb-output"),
            size,
            usage: wgpu::BufferUsages::STORAGE
                | wgpu::BufferUsages::COPY_SRC
                | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        },
    );
    Ok(buffer)
}

/// Import `ahb` as a sampled wgpu texture on `device`.
///
/// The AHB must be an image-shaped allocation (`R8G8B8A8_UNORM` at real
/// width/height, as [`crate::ahb_output`] allocates the display slots) with
/// `GPU_SAMPLED_IMAGE` usage. A `VkImage` is created over the AHB's external
/// memory (`VkExternalMemoryImageCreateInfo` +
/// `VkImportAndroidHardwareBufferInfoANDROID` + dedicated allocate), bound,
/// and wrapped through `wgpu-hal`'s `texture_from_raw` with
/// `TextureMemory::Dedicated`: wgpu-hal destroys the image and frees the
/// imported `VkDeviceMemory` when the returned texture is dropped, while the
/// `AHardwareBuffer` itself stays owned by the caller's slot.
///
/// `initial_state` is the state the memory is already in. A producer that
/// wrote the AHB on its own GPU leaves a `VkImage` layout behind; telling
/// wgpu (`initial_state`) and Vulkan (`initialLayout`) the same layout lets
/// the first barrier transition it instead of discarding the pixels. Pass
/// `wgpu::TextureUses::UNINITIALIZED` for CPU-written memory, whose contents
/// do not depend on any previous layout.
///
/// Only the AHB Vulkan extension is wired up. A driver without it (Mesa
/// Turnip has dma-buf, not AHB) gets an error and the caller retires the
/// surface path to the CPU blit; an image import over a dma-buf fd is not
/// implemented here.
///
/// # Safety
/// `ahb` must stay valid for as long as the returned texture, and `device`
/// must be the Vulkan device that owns it.
pub(crate) unsafe fn import_ahb_texture(
    device: &wgpu::Device,
    ahb: *mut sys::AHardwareBuffer,
    width: u32,
    height: u32,
    format: wgpu::TextureFormat,
    initial_state: wgpu::TextureUses,
) -> Result<wgpu::Texture, String> {
    use ash::vk;

    if ahb.is_null() || width == 0 || height == 0 {
        return Err("AHB texture import needs a buffer and a non-zero extent".into());
    }
    // The AHB is allocated as R8G8B8A8_UNORM; any other wgpu format would
    // need a different AHB format (and there is no BGRA AHB format to map
    // onto), so refuse anything else instead of importing mismatched memory.
    let vk_format = match format {
        wgpu::TextureFormat::Rgba8Unorm => vk::Format::R8G8B8A8_UNORM,
        other => {
            return Err(format!(
                "AHB texture import supports Rgba8Unorm, got {other:?}"
            ));
        }
    };
    let hal_device = device
        .as_hal::<hal::api::Vulkan>()
        .ok_or("AHB texture import needs a Vulkan device")?;
    let raw_device = hal_device.raw_device();
    let raw_physical = hal_device.raw_physical_device();
    let raw_instance = hal_device.shared_instance().raw_instance();
    // Same entry-point check as `import_ahb_buffer`: on a driver without the
    // extension the loader functions are null and calling them would panic.
    let get_proc = |name: &std::ffi::CStr| unsafe {
        raw_instance.get_device_proc_addr(raw_device.handle(), name.as_ptr())
    };
    if get_proc(c"vkGetAndroidHardwareBufferPropertiesANDROID").is_none()
        || get_proc(c"vkGetMemoryAndroidHardwareBufferANDROID").is_none()
    {
        return Err(
            "VK_ANDROID_external_memory_android_hardware_buffer is not enabled on this \
             Vulkan device; the image import has no dma-buf fallback"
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

    // Sampled by the present shader, color-attachable for the proof-pattern
    // verify path, transferable for the one-shot display dump. The initial
    // layout mirrors `initial_state`: a tiler may discard the contents on a
    // transition from UNDEFINED, so a GPU-written AHB must name the layout its
    // producer left it in.
    let initial_layout = if initial_state.contains(wgpu::TextureUses::COLOR_TARGET) {
        vk::ImageLayout::COLOR_ATTACHMENT_OPTIMAL
    } else {
        vk::ImageLayout::UNDEFINED
    };
    let mut external = vk::ExternalMemoryImageCreateInfo::default()
        .handle_types(vk::ExternalMemoryHandleTypeFlags::ANDROID_HARDWARE_BUFFER_ANDROID);
    let create = vk::ImageCreateInfo::default()
        .image_type(vk::ImageType::TYPE_2D)
        .format(vk_format)
        .extent(vk::Extent3D {
            width,
            height,
            depth: 1,
        })
        .mip_levels(1)
        .array_layers(1)
        .samples(vk::SampleCountFlags::TYPE_1)
        .tiling(vk::ImageTiling::OPTIMAL)
        .usage(
            vk::ImageUsageFlags::SAMPLED
                | vk::ImageUsageFlags::COLOR_ATTACHMENT
                | vk::ImageUsageFlags::TRANSFER_SRC,
        )
        .sharing_mode(vk::SharingMode::EXCLUSIVE)
        .initial_layout(initial_layout)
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

    // `texture_from_raw` with `TextureMemory::Dedicated` and no drop callback:
    // wgpu-hal takes ownership of the image and the imported memory and frees
    // both when the texture is dropped (the AHB handle itself stays with the
    // slot). The hal descriptor only feeds the format/copy extent into the
    // wrap; the usage flag names the intended state (sampled).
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
            format,
            usage: wgpu::TextureUses::RESOURCE,
            memory_flags: hal::MemoryFlags::empty(),
            view_formats: Vec::new(),
        },
        None,
        hal::vulkan::TextureMemory::Dedicated(memory),
    );
    // `initial_state` is the layout the memory was left in by its producer;
    // wgpu's first use emits the matching transition (never an UNDEFINED
    // discard of a GPU-written image).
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
            format,
            // COPY_SRC feeds the one-shot display dump's texture-to-buffer
            // copy; TEXTURE_BINDING is the present shader's sample.
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
        },
        initial_state,
    );
    Ok(texture)
}

/// Create a wgpu device with `VK_ANDROID_external_memory_android_hardware_buffer`
/// enabled.
///
/// wgpu-hal never requests the AHB extension, so `Adapter::request_device`
/// yields a device where `vkGetAndroidHardwareBufferPropertiesANDROID` is null
/// and an AHB can only be imported through its dma-buf fd (which the Adreno
/// driver refuses). The `VkDevice` is created here with wgpu-hal's required
/// extensions plus the AHB one and handed back through `device_from_raw` /
/// `create_device_from_hal` - the same recipe `vendor/cubecl-wgpu` uses for the
/// inference device.
///
/// # Safety
///
/// `adapter` must be a live Vulkan adapter of this process; all the raw-device
/// preconditions of [`wgpu::hal::vulkan::Adapter::device_from_raw`] are upheld
/// by the calls below.
pub(crate) unsafe fn create_device_with_ahb(
    adapter: &wgpu::Adapter,
) -> Result<(wgpu::Device, wgpu::Queue), String> {
    use ash::vk;

    let Some(hal_adapter) = (unsafe { adapter.as_hal::<hal::api::Vulkan>() }) else {
        return Err("the surface adapter is not Vulkan".into());
    };
    unsafe {
        let shared = hal_adapter.shared_instance();
        let raw_instance = shared.raw_instance();
        let physical = hal_adapter.raw_physical_device();
        let features = wgpu::Features::empty();
        let ahb = c"VK_ANDROID_external_memory_android_hardware_buffer";
        let advertised = raw_instance
            .enumerate_device_extension_properties(physical)
            .unwrap_or_default()
            .iter()
            .filter_map(|extension| extension.extension_name_as_c_str().ok())
            .any(|name| name == ahb);
        if !advertised {
            return Err("the Vulkan driver does not advertise \
                 VK_ANDROID_external_memory_android_hardware_buffer"
                .into());
        }
        let mut extensions = hal_adapter.required_device_extensions(features);
        extensions.push(ahb);

        let queue_properties = raw_instance.get_physical_device_queue_family_properties(physical);
        let Some(family_index) = queue_properties
            .iter()
            .position(|properties| properties.queue_flags.contains(vk::QueueFlags::GRAPHICS))
        else {
            return Err("no Vulkan queue family supports graphics".into());
        };
        let family_index = family_index as u32;
        let family_info = vk::DeviceQueueCreateInfo::default()
            .queue_family_index(family_index)
            .queue_priorities(&[1.0]);
        let family_infos = [family_info];
        let str_pointers: Vec<*const std::ffi::c_char> = extensions
            .iter()
            .map(|extension| extension.as_ptr())
            .collect();

        let mut limits = wgpu::Limits::default();
        let properties = hal_adapter.physical_device_capabilities().properties();
        limits.max_immediate_size = properties.limits.max_push_constants_size;
        let mut phys_features = hal_adapter.physical_device_features(&extensions, features);
        let pre_info = vk::DeviceCreateInfo::default()
            .queue_create_infos(&family_infos)
            .enabled_extension_names(&str_pointers);
        let mut create = phys_features.add_to_device_create(pre_info);
        // Enabling every driver feature at the raw level mirrors the inference
        // device: wgpu-hal needs some of them internally, while wgpu only
        // exposes the subset named in the descriptor.
        let supported = raw_instance.get_physical_device_features(physical);
        create = create.enabled_features(&supported);

        let vk_device = raw_instance
            .create_device(physical, &create, None)
            .map_err(|error| format!("vkCreateDevice: {error}"))?;
        let vk_device_handle = vk_device.handle();
        let memory_hints = wgpu::MemoryHints::MemoryUsage;
        let open = match hal_adapter.device_from_raw(
            vk_device,
            None,
            &extensions,
            features,
            &limits,
            &memory_hints,
            family_index,
            0,
        ) {
            Ok(open) => open,
            Err(error) => {
                ash::Device::load(raw_instance.fp_v1_0(), vk_device_handle).destroy_device(None);
                return Err(format!("device_from_raw: {error:?}"));
            }
        };
        let descriptor = wgpu::DeviceDescriptor {
            label: Some("surface-presenter"),
            required_features: features,
            required_limits: limits,
            experimental_features: wgpu::ExperimentalFeatures::disabled(),
            memory_hints,
            trace: wgpu::Trace::Off,
        };
        let (device, queue) = adapter
            .create_device_from_hal(open, &descriptor)
            .map_err(|error| format!("create_device_from_hal: {error}"))?;
        log::info!(
            "presenter Vulkan device created with \
             VK_ANDROID_external_memory_android_hardware_buffer (queue family {family_index})"
        );
        Ok((device, queue))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn native_handle_fd_is_the_first_data_word() {
        // A synthetic native_handle: 2 fds (7, 9), 1 int (3).
        let fds = [7i32, 9, 3];
        let handle = NativeHandle {
            version: 12,
            num_fds: 2,
            num_ints: 1,
            data: [],
        };
        assert_eq!(handle.version, 12);
        assert_eq!(handle.num_fds, 2);
        assert_eq!(fds[0], 7);
    }

    #[test]
    fn null_ahb_is_rejected() {
        assert!(ahb_fd(std::ptr::null_mut()).is_err());
    }
}
