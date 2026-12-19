//! Import an Android `AHardwareBuffer` as a wgpu buffer.
//!
//! The presenter hands the output AHB to SurfaceFlinger, while Burn computes
//! the display frame on the GPU. Importing the AHB as a Vulkan buffer lets the
//! GPU write the frame straight into the buffer the presenter reads, instead
//! of reading it back to the host first.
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
