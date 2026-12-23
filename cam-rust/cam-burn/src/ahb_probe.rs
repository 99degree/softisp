//! GPU half of the marker-gated output-capability probe.
//!
//! Answers the two device questions that need a GPU context:
//!
//!   (b) Can this engine's wgpu device import an AHB via external memory,
//!       GPU-write into it, and read the write back?
//!   (c) Can the same AHB be imported as a sampled texture, and does the
//!       texture see the GPU-written pixels (fence/sync)?
//!
//! The caller (`anw`) owns the gralloc allocation and the marker; this module
//! only receives the AHB handle and the engine's device. The probe fills the
//! AHB with a solid GPU-written pattern, samples every texel and verifies it -
//! layout-invariant (solid color), so AHB stride/tile padding cannot fake a
//! pass or a fail.

use std::ffi::c_void;
use std::sync::mpsc;
use std::time::Duration;

use burn_wgpu::wgpu;

/// Solid fill pattern written by the GPU for the visibility check. Any value
/// works; this one is easy to spot in a hex dump if a follow-up is needed.
const VISIBILITY_PATTERN: u32 = 0xA1B2C3D4;

const FILL_INDEX_SHADER: &str = r#"
@group(0) @binding(0) var<storage, read_write> out: array<u32>;
@group(0) @binding(1) var<uniform> count: u32;
@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
    if (gid.x < count) {
        out[gid.x] = gid.x;
    }
}
"#;

const FILL_SOLID_SHADER: &str = r#"
@group(0) @binding(0) var<storage, read_write> out: array<u32>;
@group(0) @binding(1) var<uniform> count: u32;
@group(0) @binding(2) var<uniform> pattern: u32;
@compute @workgroup_size(64)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
    if (gid.x < count) {
        out[gid.x] = pattern;
    }
}
"#;

const SAMPLE_SHADER: &str = r#"
@group(0) @binding(0) var t: texture_2d<f32>;
@group(0) @binding(1) var s: sampler;
@group(0) @binding(2) var<storage, read_write> out: array<u32>;
@group(0) @binding(3) var<uniform> dims: vec2<u32>;
@compute @workgroup_size(16, 16)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
    if (gid.x >= dims.x || gid.y >= dims.y) {
        return;
    }
    let uv = (vec2<f32>(f32(gid.x) + 0.5, f32(gid.y) + 0.5))
        / vec2<f32>(f32(dims.x), f32(dims.y));
    let c = textureSampleLevel(t, s, uv, 0.0);
    let ch = vec4<u32>(c * 255.0);
    let idx = gid.y * dims.x + gid.x;
    out[idx] = ch.x | (ch.y << 8u) | (ch.z << 16u) | (ch.w << 24u);
}
"#;

/// Run checks (b) and (c) against `ahb` on the engine's device.
///
/// `ahb` is an RGBA image AHB (the caller's allocation) and `width`x`height`
/// its extent. Failures are logged with their reason and returned, never
/// fatal.
pub(crate) fn probe_gpu(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    ahb: *mut c_void,
    width: u32,
    height: u32,
) -> Result<(), String> {
    let size = (width as u64)
        .saturating_mul(height as u64)
        .saturating_mul(4);
    let b_ok = probe_gpu_write(device, queue, ahb, size);
    let c_ok = probe_texture_import(device, queue, ahb, width, height, size);
    if b_ok && c_ok {
        Ok(())
    } else {
        Err("ahb-output-probe: (b) or (c) reported failure".into())
    }
}

/// (b): import the AHB as a storage buffer, GPU-write an index pattern,
/// read it back, and verify every word. Answers whether the engine context
/// can import + GPU-write + readback an AHB on this device.
fn probe_gpu_write(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    ahb: *mut c_void,
    size: u64,
) -> bool {
    let buffer = match unsafe { crate::wgpu_ahb::import_ahb_buffer(device, ahb, size) } {
        Ok(b) => b,
        Err(e) => {
            log::info!("ahb-output-probe: (b) GPU write: FAIL (import_ahb_buffer: {e})");
            return false;
        }
    };

    let count: u32 = (size / 4) as u32;
    let count_buf = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("ahb-probe-count"),
        size: 4,
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    queue.write_buffer(&count_buf, 0, &count.to_le_bytes());

    let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("ahb-probe-fill-index"),
        source: wgpu::ShaderSource::Wgsl(FILL_INDEX_SHADER.into()),
    });
    let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("ahb-probe-fill-index-layout"),
        entries: &[
            wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::COMPUTE,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Storage { read_only: false },
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 1,
                visibility: wgpu::ShaderStages::COMPUTE,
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
        label: Some("ahb-probe-fill-index-pipeline-layout"),
        bind_group_layouts: &[Some(&layout)],
        immediate_size: 0,
    });
    let pipeline = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
        label: Some("ahb-probe-fill-index"),
        layout: Some(&pipeline_layout),
        module: &module,
        entry_point: Some("main"),
        compilation_options: Default::default(),
        cache: None,
    });
    let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("ahb-probe-fill-index-bindgroup"),
        layout: &layout,
        entries: &[
            wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                    buffer: &buffer,
                    offset: 0,
                    size: None,
                }),
            },
            wgpu::BindGroupEntry {
                binding: 1,
                resource: count_buf.as_entire_binding(),
            },
        ],
    });
    let workgroups = ((count as u64).saturating_add(63) / 64) as u32;
    let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
        label: Some("ahb-probe-fill-index-encode"),
    });
    {
        let mut pass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
            label: Some("ahb-probe-fill-index-pass"),
            timestamp_writes: None,
        });
        pass.set_pipeline(&pipeline);
        pass.set_bind_group(0, &bind_group, &[]);
        pass.dispatch_workgroups(workgroups, 1, 1);
    }
    queue.submit(Some(encoder.finish()));

    match readback_u32s(device, queue, &buffer, size) {
        Ok(values) => {
            let mut mismatches = 0usize;
            let mut first: Option<(u64, u32, u32)> = None;
            for (i, &v) in values.iter().enumerate() {
                let want = i as u32;
                if v != want {
                    mismatches += 1;
                    if first.is_none() {
                        first = Some((i as u64, v, want));
                    }
                }
            }
            if mismatches == 0 {
                log::info!(
                    "ahb-output-probe: (b) GPU write: PASS \
                     (imported AHB as storage buffer, GPU-wrote {count} u32 indices, \
                     readback verified all)",
                );
                true
            } else {
                let (idx, got, want) = first.expect("mismatches > 0");
                log::info!(
                    "ahb-output-probe: (b) GPU write: FAIL \
                     ({mismatches} readback mismatches, first at index {idx}: got {got}, want {want})"
                );
                false
            }
        }
        Err(e) => {
            log::info!("ahb-output-probe: (b) GPU write: FAIL (readback: {e})");
            false
        }
    }
}

/// (c): fill the AHB with a solid GPU-written pattern, import it as a
/// `VkImage` texture, sample every texel, and verify the pattern came back.
/// Answers whether the texture import works on the dual-purpose slot and sees
/// GPU-written pixels. Solid color is layout-invariant, so AHB stride/tile
/// padding cannot fake a pass or a fail.
fn probe_texture_import(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    ahb: *mut c_void,
    width: u32,
    height: u32,
    size: u64,
) -> bool {
    let count: u32 = (size / 4) as u32;

    // GPU-write a known solid pattern into the AHB (as a storage buffer).
    let fill_buffer = match unsafe { crate::wgpu_ahb::import_ahb_buffer(device, ahb, size) } {
        Ok(b) => b,
        Err(e) => {
            log::info!(
                "ahb-output-probe: (c) texture import: FAIL \
                 (import_ahb_buffer for fill: {e})"
            );
            return false;
        }
    };
    let pattern_buf = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("ahb-probe-pattern"),
        size: 4,
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    queue.write_buffer(&pattern_buf, 0, &VISIBILITY_PATTERN.to_le_bytes());
    let count_buf = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("ahb-probe-fill-solid-count"),
        size: 4,
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    queue.write_buffer(&count_buf, 0, &count.to_le_bytes());

    let solid_module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("ahb-probe-fill-solid"),
        source: wgpu::ShaderSource::Wgsl(FILL_SOLID_SHADER.into()),
    });
    let solid_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("ahb-probe-fill-solid-layout"),
        entries: &[
            wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::COMPUTE,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Storage { read_only: false },
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 1,
                visibility: wgpu::ShaderStages::COMPUTE,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 2,
                visibility: wgpu::ShaderStages::COMPUTE,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            },
        ],
    });
    let solid_pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("ahb-probe-fill-solid-pipeline-layout"),
        bind_group_layouts: &[Some(&solid_layout)],
        immediate_size: 0,
    });
    let solid_pipeline = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
        label: Some("ahb-probe-fill-solid"),
        layout: Some(&solid_pipeline_layout),
        module: &solid_module,
        entry_point: Some("main"),
        compilation_options: Default::default(),
        cache: None,
    });
    let solid_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("ahb-probe-fill-solid-bindgroup"),
        layout: &solid_layout,
        entries: &[
            wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                    buffer: &fill_buffer,
                    offset: 0,
                    size: None,
                }),
            },
            wgpu::BindGroupEntry {
                binding: 1,
                resource: count_buf.as_entire_binding(),
            },
            wgpu::BindGroupEntry {
                binding: 2,
                resource: pattern_buf.as_entire_binding(),
            },
        ],
    });
    let workgroups = ((count as u64).saturating_add(63) / 64) as u32;
    let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
        label: Some("ahb-probe-fill-solid-encode"),
    });
    {
        let mut pass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
            label: Some("ahb-probe-fill-solid-pass"),
            timestamp_writes: None,
        });
        pass.set_pipeline(&solid_pipeline);
        pass.set_bind_group(0, &solid_bind_group, &[]);
        pass.dispatch_workgroups(workgroups, 1, 1);
    }
    queue.submit(Some(encoder.finish()));
    // The fill must complete before the texture samples the same memory.
    device
        .poll(wgpu::PollType::Wait {
            submission_index: None,
            timeout: Some(Duration::from_secs(30)),
        })
        .map_err(|e| log::warn!("ahb-output-probe: fill poll: {e:?}"))
        .ok();

    // ---- import the same AHB as a sampled texture ------------------------
    let texture = match unsafe {
        import_ahb_texture(
            device,
            ahb,
            width,
            height,
            wgpu::TextureFormat::Rgba8Unorm,
            wgpu::TextureUses::UNINITIALIZED,
        )
    } {
        Ok(t) => {
            log::info!(
                "ahb-output-probe: (c) texture import: PASS \
                 (imported the dual-purpose AHB as a {width}x{height} R8G8B8A8 texture)"
            );
            t
        }
        Err(e) => {
            log::info!(
                "ahb-output-probe: (c) texture import: FAIL \
                 (import_ahb_texture: {e})"
            );
            return false;
        }
    };

    // ---- sample every texel and verify the solid pattern came back ------
    let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
        label: Some("ahb-probe-sampler"),
        address_mode_u: wgpu::AddressMode::ClampToEdge,
        address_mode_v: wgpu::AddressMode::ClampToEdge,
        mag_filter: wgpu::FilterMode::Nearest,
        min_filter: wgpu::FilterMode::Nearest,
        ..Default::default()
    });
    let dims_buf = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("ahb-probe-dims"),
        size: 8,
        usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    queue.write_buffer(
        &dims_buf,
        0,
        &[width.to_le_bytes(), height.to_le_bytes()].concat(),
    );
    let out_size = (width as usize * height as usize * 4) as u64;
    let out_buf = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("ahb-probe-sample-out"),
        size: out_size,
        usage: wgpu::BufferUsages::STORAGE | wgpu::BufferUsages::COPY_SRC,
        mapped_at_creation: false,
    });
    let sample_module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
        label: Some("ahb-probe-sample"),
        source: wgpu::ShaderSource::Wgsl(SAMPLE_SHADER.into()),
    });
    let sample_layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
        label: Some("ahb-probe-sample-layout"),
        entries: &[
            wgpu::BindGroupLayoutEntry {
                binding: 0,
                visibility: wgpu::ShaderStages::COMPUTE,
                ty: wgpu::BindingType::Texture {
                    sample_type: wgpu::TextureSampleType::Float { filterable: true },
                    view_dimension: wgpu::TextureViewDimension::D2,
                    multisampled: false,
                },
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 1,
                visibility: wgpu::ShaderStages::COMPUTE,
                ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::NonFiltering),
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 2,
                visibility: wgpu::ShaderStages::COMPUTE,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Storage { read_only: false },
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            },
            wgpu::BindGroupLayoutEntry {
                binding: 3,
                visibility: wgpu::ShaderStages::COMPUTE,
                ty: wgpu::BindingType::Buffer {
                    ty: wgpu::BufferBindingType::Uniform,
                    has_dynamic_offset: false,
                    min_binding_size: None,
                },
                count: None,
            },
        ],
    });
    let sample_pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
        label: Some("ahb-probe-sample-pipeline-layout"),
        bind_group_layouts: &[Some(&sample_layout)],
        immediate_size: 0,
    });
    let sample_pipeline = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
        label: Some("ahb-probe-sample"),
        layout: Some(&sample_pipeline_layout),
        module: &sample_module,
        entry_point: Some("main"),
        compilation_options: Default::default(),
        cache: None,
    });
    let sample_bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
        label: Some("ahb-probe-sample-bindgroup"),
        layout: &sample_layout,
        entries: &[
            wgpu::BindGroupEntry {
                binding: 0,
                resource: wgpu::BindingResource::TextureView(
                    &texture.create_view(&wgpu::TextureViewDescriptor::default()),
                ),
            },
            wgpu::BindGroupEntry {
                binding: 1,
                resource: wgpu::BindingResource::Sampler(&sampler),
            },
            wgpu::BindGroupEntry {
                binding: 2,
                resource: out_buf.as_entire_binding(),
            },
            wgpu::BindGroupEntry {
                binding: 3,
                resource: dims_buf.as_entire_binding(),
            },
        ],
    });
    let wx = (width as u64).saturating_add(15) / 16;
    let hy = (height as u64).saturating_add(15) / 16;
    let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
        label: Some("ahb-probe-sample-encode"),
    });
    {
        let mut pass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
            label: Some("ahb-probe-sample-pass"),
            timestamp_writes: None,
        });
        pass.set_pipeline(&sample_pipeline);
        pass.set_bind_group(0, &sample_bind_group, &[]);
        pass.dispatch_workgroups(wx as u32, hy as u32, 1);
    }
    queue.submit(Some(encoder.finish()));
    device
        .poll(wgpu::PollType::Wait {
            submission_index: None,
            timeout: Some(Duration::from_secs(30)),
        })
        .map_err(|e| log::warn!("ahb-output-probe: sample poll: {e:?}"))
        .ok();

    match readback_u32s(device, queue, &out_buf, out_size) {
        Ok(samples) => {
            let mut mismatches = 0usize;
            let mut first: Option<(u64, u32)> = None;
            for (i, &v) in samples.iter().enumerate() {
                if v != VISIBILITY_PATTERN {
                    mismatches += 1;
                    if first.is_none() {
                        first = Some((i as u64, v));
                    }
                }
            }
            if mismatches == 0 {
                log::info!(
                    "ahb-output-probe: (c) texture visibility: PASS \
                     (every sampled texel matches the GPU-written pattern \
                     {VISIBILITY_PATTERN:08X})"
                );
                true
            } else {
                let (idx, got) = first.expect("mismatches > 0");
                log::info!(
                    "ahb-output-probe: (c) texture visibility: FAIL \
                     ({mismatches} texels differ from pattern {VISIBILITY_PATTERN:08X}, \
                     first at index {idx}: got {got:08X})"
                );
                false
            }
        }
        Err(e) => {
            log::info!("ahb-output-probe: (c) texture visibility: FAIL (readback: {e})");
            false
        }
    }
}

/// Read `size` bytes from `src` back to the host as u32 LE values.
///
/// Copies to a MAP_READ staging buffer, pumps the device, waits for the map
/// callback, then reads.
fn readback_u32s(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    src: &wgpu::Buffer,
    size: u64,
) -> Result<Vec<u32>, String> {
    let staging = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("ahb-probe-readback"),
        size,
        usage: wgpu::BufferUsages::MAP_READ | wgpu::BufferUsages::COPY_DST,
        mapped_at_creation: false,
    });
    let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
        label: Some("ahb-probe-readback-copy"),
    });
    encoder.copy_buffer_to_buffer(src, 0, &staging, 0, size);
    queue.submit(Some(encoder.finish()));
    device
        .poll(wgpu::PollType::Wait {
            submission_index: None,
            timeout: Some(Duration::from_secs(30)),
        })
        .map_err(|e| format!("poll for readback copy: {e:?}"))?;
    let slice = staging.slice(..);
    let (tx, rx) = mpsc::channel();
    slice.map_async(wgpu::MapMode::Read, move |result| {
        let _ = tx.send(result);
    });
    device
        .poll(wgpu::PollType::Wait {
            submission_index: None,
            timeout: Some(Duration::from_secs(30)),
        })
        .map_err(|e| format!("poll for map_async: {e:?}"))?;
    rx.recv_timeout(Duration::from_secs(30))
        .map_err(|e| format!("map_async channel: {e:?}"))?
        .map_err(|e| format!("map_async: {e:?}"))?;
    let data = slice
        .get_mapped_range()
        .map_err(|e| format!("get_mapped_range: {e:?}"))?;
    let count = (size / 4) as usize;
    let mut out = Vec::with_capacity(count);
    for chunk in data.as_chunks::<4>().0 {
        out.push(u32::from_le_bytes(*chunk));
    }
    drop(data);
    staging.unmap();
    Ok(out)
}

/// Import `ahb` as a sampled wgpu texture on `device`.
///
/// The AHB must be an image-shaped allocation (`R8G8B8A8_UNORM` at real
/// width/height) with `GPU_SAMPLED_IMAGE` usage. A `VkImage` is created over
/// the AHB's external memory (`VkExternalMemoryImageCreateInfo` +
/// `VkImportAndroidHardwareBufferInfoANDROID` + dedicated allocate), bound,
/// and wrapped through `wgpu-hal`'s `texture_from_raw` with
/// `TextureMemory::Dedicated`: wgpu-hal destroys the image and frees the
/// imported `VkDeviceMemory` when the returned texture is dropped, while the
/// `AHardwareBuffer` itself stays owned by the caller.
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
/// import; an image import over a dma-buf fd is not implemented here.
///
/// # Safety
/// `ahb` must stay valid for as long as the returned texture, and `device`
/// must be the Vulkan device that owns it.
unsafe fn import_ahb_texture(
    device: &wgpu::Device,
    ahb: *mut c_void,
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
        .as_hal::<wgpu::hal::api::Vulkan>()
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

    // Sampled by the probe shader, color-attachable and transferable. The
    // initial layout mirrors `initial_state`: a tiler may discard the
    // contents on a transition from UNDEFINED, so a GPU-written AHB must name
    // the layout its producer left it in.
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
    // caller). The hal descriptor only feeds the format/copy extent into the
    // wrap; the usage flag names the intended state (sampled).
    let hal_texture = hal_device.texture_from_raw(
        raw_image,
        &wgpu::hal::TextureDescriptor {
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
            memory_flags: wgpu::hal::MemoryFlags::empty(),
            view_formats: Vec::new(),
        },
        None,
        wgpu::hal::vulkan::TextureMemory::Dedicated(memory),
    );
    // `initial_state` is the layout the memory was left in by its producer;
    // wgpu's first use emits the matching transition (never an UNDEFINED
    // discard of a GPU-written image).
    let texture = device.create_texture_from_hal::<wgpu::hal::api::Vulkan>(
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
            // COPY_SRC feeds a one-shot display dump's texture-to-buffer copy;
            // TEXTURE_BINDING is the probe shader's sample.
            usage: wgpu::TextureUsages::TEXTURE_BINDING | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
        },
        initial_state,
    );
    Ok(texture)
}
