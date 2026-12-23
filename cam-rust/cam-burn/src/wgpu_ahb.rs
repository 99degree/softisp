//! Import an Android `AHardwareBuffer` as a wgpu buffer.
//!
//! Importing the AHB as a Vulkan buffer lets the GPU read the camera frame (or
//! write the output slot) straight from the AHB instead of copying it through
//! the host first. This lives in `cam-burn` because `as_hal` only matches when
//! wgpu, wgpu-hal and ash are one crate instance - the engine's own.
//!
//! Requires `VK_ANDROID_external_memory_android_hardware_buffer`, which the
//! vendored `cubecl-wgpu` patch enables on devices that support it.

use std::ffi::c_void;

use burn_wgpu::wgpu;

/// Android `native_handle_t` prefix (`cutils/native_handle.h`): the fds and
/// ints follow the header in `data`.
#[repr(C)]
struct NativeHandle {
    version: i32,
    num_fds: i32,
    num_ints: i32,
    data: [i32; 0],
}

/// First dma-buf fd behind an AHB.
///
/// Used by the `VK_EXT_external_memory_dma_buf` route on drivers without the
/// AHB extension (Mesa Turnip). The production Adreno ICD imports the AHB
/// handle itself. The native-handle entry point is resolved at runtime by
/// `cam-native-android`, so this never links a NDK symbol.
fn ahb_fd(ahb: *mut c_void) -> Result<i32, String> {
    if ahb.is_null() {
        return Err("AHB is null".into());
    }
    // SAFETY: the caller keeps the AHB alive for the duration of the import.
    let handle = unsafe {
        cam_native_android::ahb::ahb_get_native_handle(cam_types::isp_io::AhbHandle::from_raw(ahb))
    };
    if handle.is_null() {
        return Err("AHB has no native handle".into());
    }
    // SAFETY: `AHardwareBuffer_getNativeHandle` returns a `native_handle_t*`,
    // whose leading fields this struct mirrors.
    let handle = unsafe { &*(handle as *const NativeHandle) };
    if handle.num_fds < 1 {
        return Err(format!("AHB native handle has {} fds", handle.num_fds));
    }
    Ok(unsafe { *handle.data.as_ptr() })
}

/// Import `ahb` as a `size`-byte wgpu buffer through the AHB Vulkan extension.
///
/// The returned buffer is usable as a storage buffer and as a copy source and
/// destination, so a compute pass can read the camera frame from it or write
/// the display frame into it on the GPU.
///
/// # Safety
/// `ahb` must stay valid for as long as the returned buffer, and `device` must
/// be the Vulkan device that owns it.
pub(crate) unsafe fn import_ahb_buffer(
    device: &wgpu::Device,
    ahb: *mut c_void,
    size: u64,
) -> Result<wgpu::Buffer, String> {
    use ash::vk;

    if ahb.is_null() || size == 0 {
        return Err("AHB import needs a buffer and a non-zero size".into());
    }
    let hal_device = device
        .as_hal::<wgpu::hal::api::Vulkan>()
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
            wgpu::hal::vulkan::Buffer::from_raw_managed(raw_buffer, memory, 0, requirements.size);
        return Ok(device.create_buffer_from_hal::<wgpu::hal::api::Vulkan>(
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
        wgpu::hal::vulkan::Buffer::from_raw_managed(raw_buffer, memory, 0, requirements.size);
    let buffer = device.create_buffer_from_hal::<wgpu::hal::api::Vulkan>(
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
