use cubecl_core::{Compiler, prelude::Visibility, server::KernelArguments};
use cubecl_core::{
    WgpuCompilationOptions,
    ir::{ElemType, UIntKind},
};
use cubecl_ir::{DeviceProperties, Type};
use wgpu::Features;

use crate::WgslCompiler;

pub fn bindings(
    repr: &<WgslCompiler as Compiler>::Representation,
    args: &KernelArguments,
) -> (Vec<Visibility>, usize) {
    let mut bindings = repr
        .buffers
        .iter()
        .map(|vis| {
            // When slices are shared, it needs to be read-write if ANY of the slices is read-write,
            // and since we can't be sure, we'll assume everything is read-write.
            if cubecl_server::memory_management::EXCLUSIVE_MEMORY_ONLY {
                *vis
            } else {
                Visibility::ReadWrite
            }
        })
        .collect::<Vec<_>>();
    if !args.info.data.is_empty() {
        bindings.push(Visibility::Read);
    }
    (bindings, 0)
}

/// Request a WGSL device, returning device creation failures.
pub async fn try_request_device(
    adapter: &wgpu::Adapter,
) -> Result<(wgpu::Device, wgpu::Queue), crate::WgpuInitError> {
    let limits = adapter.limits();
    let features = adapter.features().difference(Features::MAPPABLE_PRIMARY_BUFFERS);
    match request_vulkan_device_with_ahb(adapter, features, limits.clone()).await {
        Ok(Some(device)) => return Ok(device),
        Ok(None) => {}
        Err(error) => log::warn!(
            "Vulkan device with AHB support failed ({error}); falling back to wgpu's request_device"
        ),
    }
    adapter
        .request_device(&wgpu::DeviceDescriptor {
            label: None,
            required_features: features,
            required_limits: limits,
            // The default is MemoryHints::Performance, which tries to do some bigger
            // block allocations. However, we already batch allocations, so we
            // can use MemoryHints::MemoryUsage to lower memory usage.
            memory_hints: wgpu::MemoryHints::MemoryUsage,
            trace: wgpu::Trace::Off,
            // SAFETY: Enabling experimental passthrough shaders.
            experimental_features: unsafe { wgpu::ExperimentalFeatures::enabled() },
        })
        .await
        .map_err(|err| crate::WgpuInitError::RequestDevice {
            message: err.to_string(),
        })
}

/// Create the Vulkan device ourselves so
/// `VK_ANDROID_external_memory_android_hardware_buffer` is enabled.
///
/// wgpu-hal never requests that extension, so a wgpu-created device cannot
/// resolve `vkGetAndroidHardwareBufferPropertiesANDROID` and an
/// `AHardwareBuffer` can only be imported through its dma-buf fd (which the
/// Adreno driver refuses). wgpu-hal exposes the raw-device path for exactly
/// this: build the `VkDevice` with the required extensions plus the AHB one,
/// then hand it back through `device_from_raw` / `create_device_from_hal`.
///
/// Returns `Ok(None)` when the adapter is not Vulkan or the driver does not
/// advertise the AHB extension, so the caller keeps wgpu's normal path.
async fn request_vulkan_device_with_ahb(
    adapter: &wgpu::Adapter,
    features: Features,
    limits: wgpu::Limits,
) -> Result<Option<(wgpu::Device, wgpu::Queue)>, crate::WgpuInitError> {
    use ash::vk;

    let Some(hal_adapter) = (unsafe { adapter.as_hal::<wgpu::hal::api::Vulkan>() }) else {
        return Ok(None);
    };
    // The raw Vulkan calls below are unsafe; their preconditions are the
    // adapter's own physical device and the extension list built from it.
    unsafe {
        let shared = hal_adapter.shared_instance();
        let raw_instance = shared.raw_instance();
        let physical = hal_adapter.raw_physical_device();

        let mut extensions = hal_adapter.required_device_extensions(features);
        let ahb = c"VK_ANDROID_external_memory_android_hardware_buffer";
        let advertised = raw_instance
            .enumerate_device_extension_properties(physical)
            .unwrap_or_default()
            .iter()
            .filter_map(|extension| extension.extension_name_as_c_str().ok())
            .any(|name| name == ahb);
        if !advertised {
            return Ok(None);
        }
        extensions.push(ahb);

        let queue_properties = raw_instance.get_physical_device_queue_family_properties(physical);
        let Some(family_index) = queue_properties
            .iter()
            .position(|properties| properties.queue_flags.contains(vk::QueueFlags::COMPUTE))
        else {
            return Ok(None);
        };
        let family_index = family_index as u32;
        let family_info = vk::DeviceQueueCreateInfo::default()
            .queue_family_index(family_index)
            .queue_priorities(&[1.0]);
        let family_infos = [family_info];
        let str_pointers: Vec<*const std::ffi::c_char> =
            extensions.iter().map(|extension| extension.as_ptr()).collect();

        let mut limits = limits;
        let properties = hal_adapter.physical_device_capabilities().properties();
        limits.max_immediate_size = properties.limits.max_push_constants_size;
        let mut phys_features = hal_adapter.physical_device_features(&extensions, features);
        let pre_info = vk::DeviceCreateInfo::default()
            .queue_create_infos(&family_infos)
            .enabled_extension_names(&str_pointers);
        let mut create = phys_features.add_to_device_create(pre_info.into());
        let supported = raw_instance.get_physical_device_features(physical);
        create = create.enabled_features(&supported);

        let vk_device = raw_instance
            .create_device(physical, &create, None)
            .map_err(|err| crate::WgpuInitError::RequestDevice {
                message: err.to_string(),
            })?;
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
            Err(err) => {
                ash::Device::load(raw_instance.fp_v1_0(), vk_device_handle)
                    .destroy_device(None);
                return Err(crate::WgpuInitError::RequestDevice {
                    message: err.to_string(),
                });
            }
        };
        let descriptor = wgpu::DeviceDescriptor {
            label: None,
            required_features: features,
            required_limits: limits,
            memory_hints,
            trace: wgpu::Trace::Off,
            // SAFETY: Enabling experimental passthrough shaders.
            experimental_features: unsafe { wgpu::ExperimentalFeatures::enabled() },
        };
        let device = adapter
            .create_device_from_hal(open, &descriptor)
            .map_err(|err| crate::WgpuInitError::RequestDevice {
                message: err.to_string(),
            })?;
        log::info!(
            "Vulkan device created with VK_ANDROID_external_memory_android_hardware_buffer \
             (queue family {family_index})"
        );
        Ok(Some(device))
    }
}

pub fn register_wgsl_features(
    adapter: &wgpu::Adapter,
    props: &mut cubecl_ir::DeviceProperties,
    comp_options: &mut WgpuCompilationOptions,
) {
    register_types(props, adapter);
    if props.supports_type(ElemType::UInt(UIntKind::U64)) {
        comp_options.supports_u64 = true;
    }
}

pub fn register_types(props: &mut DeviceProperties, adapter: &wgpu::Adapter) {
    use cubecl_core::ir::{AddressType, ElemType, FloatKind, IntKind};
    use cubecl_ir::features::*;

    props.register_address_type(AddressType::U32);

    let supported_types = [
        ElemType::Index,
        ElemType::UInt(UIntKind::U32),
        ElemType::Int(IntKind::I32),
        ElemType::Float(FloatKind::F32),
        ElemType::Float(FloatKind::Flex32),
        ElemType::Bool,
    ];

    let supported_atomic_types = [ElemType::Int(IntKind::I32), ElemType::UInt(UIntKind::U32)];

    for ty in supported_types {
        props.register_type_usage(ty, TypeUsage::all())
    }

    // Converted through the software polyfill, packed four to a u32. Buffers of fp8 do work at
    // any multiple of four lanes, but `TypeUsage` is per element type and cannot say "buffer,
    // but never scalar", and a scalar fp8 has no WGSL type at all. Callers that want fp8 in
    // memory bind it as `u32` words and reinterpret, which needs no buffer usage.
    for ty in [FloatKind::E4M3, FloatKind::E5M2, FloatKind::UE8M0] {
        props.register_type_usage(ElemType::Float(ty), TypeUsage::Conversion);
    }

    for ty in supported_atomic_types {
        props.register_atomic_type_usage(
            Type::atomic(ty),
            AtomicUsage::LoadStore | AtomicUsage::Exchange | AtomicUsage::Add,
        );
    }

    let feats = adapter.features();

    if feats.contains(wgpu::Features::SHADER_INT64) {
        props.register_type_usage(ElemType::Int(IntKind::I64), TypeUsage::all());
        props.register_type_usage(ElemType::UInt(UIntKind::U64), TypeUsage::all());
    }
    if feats.contains(wgpu::Features::SHADER_F64) {
        props.register_type_usage(ElemType::Float(FloatKind::F64), TypeUsage::all());
    }
    if feats.contains(wgpu::Features::SHADER_F16) {
        props.register_type_usage(ElemType::Float(FloatKind::F16), TypeUsage::all());
    }
    if feats.contains(wgpu::Features::SHADER_FLOAT32_ATOMIC) {
        props.register_atomic_type_usage(
            Type::atomic(ElemType::Float(FloatKind::F32)),
            AtomicUsage::LoadStore | AtomicUsage::Exchange | AtomicUsage::Add,
        );
    }
}
