//! Marker-gated device-validation probe for the output-side zero-copy gate.
//!
//! Default OFF: when `SOFTISP_AHB_OUTPUT_PROBE` / `debug.softisp.ahb_output_probe`
//! (or the `/sdcard/download/softisp-ahb-output-probe` marker) is unset this
//! module never runs and every allocation/import/present path keeps its
//! production behavior exactly as today — no code path is changed, no flag is
//! flipped, no allocation gains `GPU_DATA_BUFFER`.
//!
//! When enabled, `run_probe` runs once per session (from
//! [`crate::pipeline_runner::PipelineRunner::new`], engine-agnostic) and
//! answers the three capability questions that gate the output-side
//! zero-copy fix:
//!
//!   (a) Can gralloc allocate one RGBA AHB carrying both `GPU_DATA_BUFFER`
//!       and `GPU_SAMPLED_IMAGE` at once, so the GPU can pack/write into it
//!       and the presenter can import the same memory as a sampled texture?
//!       A matrix phase first maps which usage combinations gralloc accepts
//!       at all, and (a) runs against the first accepted dual-purpose
//!       combination instead of a hardcoded guess. gralloc rejects
//!       `GPU_DATA_BUFFER` for private RAW16 on this device
//!       (anw/src/camera/mod.rs:36), so image-shaped RGBA is its own question.
//!   (b) Can a wgpu context import an AHB via external memory, GPU-write into
//!       it, and read the write back? This is the device-capability half of
//!       the engine-context import question: cam-tract cannot call
//!       `import_ahb_buffer` itself today (it has no ash/wgpu-hal dep and is
//!       a dlopen'd `.so`), so the probe uses anw's own AHB-capable wgpu
//!       device as the engine-representative context. If this fails on device,
//!       the import path itself is the blocker, not the cross-.so exposure.
//!   (c) Does the presenter's texture import still work on the dual-purpose
//!       slot, and does it see the GPU-written pixels (fence/sync)? The probe
//!       fills the AHB with a solid GPU-written pattern, imports it as a
//!       `VkImage` texture on the same device, samples every texel, and
//!       verifies the pattern came back — layout-invariant (solid color), so
//!       AHB stride/tile padding cannot fake a pass or a fail.
//!
//! The matrix phase logs one `ahb-output-probe: matrix <usage>: ACCEPTED /
//! FAILED(rc)` line per combination at INFO; each check then logs a single
//! `ahb-output-probe: (N) ... PASS/FAIL/SKIP ...` line. The user runs the app
//! with the marker set and reads the log.
//!
//! No production allocation is changed: the probe allocates its own temporary
//! AHB, frees it, and never touches the worker's slot. Nothing is wired into
//! `frame_from_output`, the pack path, or tract.

use std::sync::mpsc;
use std::time::Duration;

use ndk_sys as sys;

use crate::runtime_config::AHB_OUTPUT_PROBE;

/// Solid fill pattern written by the GPU for the visibility check. Any value
/// works; this one is easy to spot in a hex dump if a follow-up is needed.
const VISIBILITY_PATTERN: u32 = 0xA1B2C3D4;

/// Run the one-shot capability probe.
///
/// Probe failures are logged, never fatal: a probe failure must never change
/// production behavior. Called once per session from
/// [`crate::pipeline_runner::PipelineRunner::new`] (engine-agnostic, so it
/// runs for tract too, which does not allocate a production display output
/// slot today).
pub(crate) fn run_probe(width: u32, height: u32) {
    if !AHB_OUTPUT_PROBE.enabled() {
        return;
    }
    let _ = probe(width, height);
}

/// Geometry used for the probe AHBs. The probe answers device-capability
/// questions (gralloc usage acceptance, AHB import + GPU write, texture
/// visibility), so the exact size does not affect the go/no-go answer; 1080p
/// is a common display size that exercises real allocation paths. It is
/// intentionally fixed so the probe runs for every engine, including tract,
/// which does not allocate a production display output slot today.
pub(crate) fn probe_geometry() -> (u32, u32) {
    (1920, 1080)
}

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

fn probe(width: u32, height: u32) -> Result<(), String> {
    let capacity = (width as usize)
        .saturating_mul(height as usize)
        .saturating_mul(4);

    // ---- usage matrix: what does gralloc accept on this device? ----------
    // The previously hardcoded combination was rejected on device
    // (rc=1, BAD_PARAMETER), so map the accepted usage space first; (a)/(b)/(c)
    // then run against the first accepted dual-purpose combination.
    let dual = probe_usage_matrix(width, height);

    // ---- (a) dual-purpose allocation -------------------------------------
    // Pure gralloc test: does it accept the chosen usage on an RGBA image?
    let Some((usage_label, usage)) = dual else {
        log::info!(
            "ahb-output-probe: (a) dual-purpose allocation {}x{} R8G8B8A8: FAIL \
             (no matrix combination accepted GPU_DATA_BUFFER|GPU_SAMPLED_IMAGE)",
            width,
            height
        );
        log::info!("ahb-output-probe: (b) GPU write: SKIPPED (no dual-purpose allocation)");
        log::info!("ahb-output-probe: (c) texture import: SKIPPED (no dual-purpose allocation)");
        return Ok(());
    };
    let (rc, ahb) = allocate_image_ahb(width, height, usage);
    if rc != 0 || ahb.is_null() {
        log::info!(
            "ahb-output-probe: (a) dual-purpose allocation {}x{} R8G8B8A8 + {usage_label}: \
             FAIL (re-allocation after matrix acceptance, rc={rc})",
            width,
            height
        );
        log::info!("ahb-output-probe: (b) GPU write: SKIPPED (dual-purpose allocation failed)");
        log::info!(
            "ahb-output-probe: (c) texture import: SKIPPED (dual-purpose allocation failed)"
        );
        return Ok(());
    }
    log::info!(
        "ahb-output-probe: (a) dual-purpose allocation {}x{} R8G8B8A8 + {usage_label}: PASS \
         (gralloc accepted the combined usage, {capacity}B)",
        width,
        height
    );

    // ---- (b) and (c) need an AHB-capable wgpu device ---------------------
    let (device, queue) = match create_probe_device() {
        Ok(dq) => dq,
        Err(e) => {
            log::info!("ahb-output-probe: (b) GPU write: FAIL (no AHB-capable wgpu device: {e})");
            log::info!(
                "ahb-output-probe: (c) texture import: FAIL (no AHB-capable wgpu device: {e})"
            );
            unsafe { sys::AHardwareBuffer_release(ahb) };
            return Ok(());
        }
    };

    let b_ok = probe_gpu_write(&device, &queue, ahb, capacity as u64);
    let c_ok = probe_texture_import(&device, &queue, ahb, width, height, capacity as u64);

    unsafe { sys::AHardwareBuffer_release(ahb) };

    if b_ok && c_ok {
        Ok(())
    } else {
        Err("ahb-output-probe: (b) or (c) reported failure".into())
    }
}

/// Allocate one `R8G8B8A8_UNORM` image AHB at `width`x`height` with `usage`.
///
/// Returns gralloc's raw result code and handle; the caller owns a non-null
/// handle and must release it.
fn allocate_image_ahb(width: u32, height: u32, usage: u64) -> (i32, *mut sys::AHardwareBuffer) {
    let mut desc: sys::AHardwareBuffer_Desc = unsafe { std::mem::zeroed() };
    desc.layers = 1;
    desc.format = sys::AHardwareBuffer_Format::AHARDWAREBUFFER_FORMAT_R8G8B8A8_UNORM.0;
    desc.width = width;
    desc.height = height;
    desc.usage = usage;

    let mut ahb: *mut sys::AHardwareBuffer = std::ptr::null_mut();
    let rc = unsafe { sys::AHardwareBuffer_allocate(&desc, &mut ahb) };
    (rc, ahb)
}

/// The usage combinations the matrix phase tries, in order.
///
/// The `+` rows extend the `CPU_READ|CPU_WRITE` base; the standalone rows
/// isolate which single usage gralloc refuses. The production display
/// combination and the production combination plus `GPU_DATA_BUFFER` are
/// included so one run shows whether the slot's own usage is still accepted
/// and whether it can simply gain the data-buffer bit. The previous (a)
/// combination is kept as the last row for comparison with earlier runs.
fn usage_matrix() -> [(&'static str, u64); 12] {
    let cpu = sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_CPU_READ_OFTEN.0
        | sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_CPU_WRITE_OFTEN.0;
    let sampled = sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_GPU_SAMPLED_IMAGE.0;
    let framebuffer = sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_GPU_FRAMEBUFFER.0;
    let data = sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_GPU_DATA_BUFFER.0;
    [
        ("CPU_READ|CPU_WRITE", cpu),
        ("CPU_READ|CPU_WRITE|GPU_SAMPLED_IMAGE", cpu | sampled),
        ("CPU_READ|CPU_WRITE|GPU_FRAMEBUFFER", cpu | framebuffer),
        ("CPU_READ|CPU_WRITE|GPU_DATA_BUFFER", cpu | data),
        ("GPU_SAMPLED_IMAGE|GPU_DATA_BUFFER", sampled | data),
        ("GPU_FRAMEBUFFER|GPU_DATA_BUFFER", framebuffer | data),
        ("GPU_DATA_BUFFER", data),
        ("GPU_SAMPLED_IMAGE", sampled),
        ("GPU_FRAMEBUFFER", framebuffer),
        (
            "CPU_READ|CPU_WRITE|GPU_FRAMEBUFFER|GPU_SAMPLED_IMAGE (production)",
            cpu | framebuffer | sampled,
        ),
        (
            "CPU_READ|CPU_WRITE|GPU_FRAMEBUFFER|GPU_SAMPLED_IMAGE|GPU_DATA_BUFFER",
            cpu | framebuffer | sampled | data,
        ),
        (
            "GPU_DATA_BUFFER|GPU_SAMPLED_IMAGE|GPU_FRAMEBUFFER",
            data | sampled | framebuffer,
        ),
    ]
}

/// Whether `usage` serves both zero-copy purposes the probe exercises: the
/// GPU storage-buffer pack (`GPU_DATA_BUFFER`) and the presenter's sampled
/// texture import (`GPU_SAMPLED_IMAGE`). `GPU_FRAMEBUFFER` is optional.
fn is_dual_purpose(usage: u64) -> bool {
    let data = sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_GPU_DATA_BUFFER.0;
    let sampled = sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_GPU_SAMPLED_IMAGE.0;
    let dual = data | sampled;
    (usage & dual) == dual
}

/// Try every usage combination once, logging `ACCEPTED` or `FAILED(rc)` per
/// line and releasing each allocation immediately. Returns the first accepted
/// dual-purpose combination, if any.
fn probe_usage_matrix(width: u32, height: u32) -> Option<(&'static str, u64)> {
    let mut dual = None;
    for (label, usage) in usage_matrix() {
        let (rc, ahb) = allocate_image_ahb(width, height, usage);
        if rc == 0 && !ahb.is_null() {
            log::info!("ahb-output-probe: matrix {label}: ACCEPTED");
            unsafe { sys::AHardwareBuffer_release(ahb) };
            if dual.is_none() && is_dual_purpose(usage) {
                dual = Some((label, usage));
            }
        } else {
            log::info!("ahb-output-probe: matrix {label}: FAILED(rc={rc})");
        }
    }
    dual
}

/// (b): import the AHB as a storage buffer, GPU-write an index pattern,
/// read it back, and verify every word. Answers whether the engine context
/// can import + GPU-write + readback an AHB on this device.
fn probe_gpu_write(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    ahb: *mut sys::AHardwareBuffer,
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
/// Answers whether the presenter's texture import works on the dual-purpose
/// slot and sees GPU-written pixels. Solid color is layout-invariant, so
/// AHB stride/tile padding cannot fake a pass or a fail.
fn probe_texture_import(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    ahb: *mut sys::AHardwareBuffer,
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

    // ---- import the same AHB as a sampled texture (presenter side) -------
    let texture = match unsafe {
        crate::wgpu_ahb::import_ahb_texture(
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

    // ---- sample every texel and verify the solid pattern came back -------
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
/// Mirrors `wgpu_present::write_surface_capture`: copy to a MAP_READ staging
/// buffer, pump the device, wait for the map callback, then read.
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

/// Create an AHB-capable wgpu device for the probe.
///
/// Mirrors `wgpu_present::SurfacePresenter::new`: a Vulkan instance, an
/// adapter, then `create_device_with_ahb` which enables
/// `VK_ANDROID_external_memory_android_hardware_buffer`. No surface is
/// needed — this is a compute probe, not a present path.
fn create_probe_device() -> Result<(wgpu::Device, wgpu::Queue), String> {
    let instance = wgpu::Instance::new(wgpu::InstanceDescriptor {
        backends: wgpu::Backends::VULKAN,
        ..wgpu::InstanceDescriptor::new_without_display_handle()
    });
    let adapter = block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
        power_preference: wgpu::PowerPreference::HighPerformance,
        force_fallback_adapter: false,
        compatible_surface: None,
        ..Default::default()
    }))
    .map_err(|e| format!("request_adapter: {e:?}"))?;
    log::info!("ahb-output-probe: adapter {:?}", adapter.get_info());
    unsafe { crate::wgpu_ahb::create_device_with_ahb(&adapter) }
}

/// Drive a wgpu future to completion on the current thread.
///
/// wgpu 30's adapter request is async; the probe runs on the worker thread
/// with no executor, so park until the future resolves (same recipe as
/// `wgpu_present::block_on`).
fn block_on<F: std::future::Future>(future: F) -> F::Output {
    use std::sync::Arc;
    use std::task::{Context, Poll, Wake, Waker};

    struct ThreadWaker(std::thread::Thread);

    impl Wake for ThreadWaker {
        fn wake(self: Arc<Self>) {
            self.0.unpark();
        }
        fn wake_by_ref(self: &Arc<Self>) {
            self.0.unpark();
        }
    }

    let waker = Waker::from(Arc::new(ThreadWaker(std::thread::current())));
    let mut context = Context::from_waker(&waker);
    let mut future = std::pin::pin!(future);
    loop {
        match future.as_mut().poll(&mut context) {
            Poll::Ready(output) => return output,
            Poll::Pending => std::thread::park(),
        }
    }
}

/// Allocate one RGBA AHB with the given usage flags. `Ok(())` on success (the
/// buffer is released again); `Err(rc)` when gralloc rejects the request.
#[cfg(test)]
fn alloc_ahb(width: u32, height: u32, usage: u64) -> Result<(), i32> {
    let mut desc: sys::AHardwareBuffer_Desc = unsafe { std::mem::zeroed() };
    desc.layers = 1;
    desc.format = sys::AHardwareBuffer_Format::AHARDWAREBUFFER_FORMAT_R8G8B8A8_UNORM.0;
    desc.width = width;
    desc.height = height;
    desc.usage = usage;
    let mut ahb: *mut sys::AHardwareBuffer = std::ptr::null_mut();
    let rc = unsafe { sys::AHardwareBuffer_allocate(&desc, &mut ahb) };
    if rc == 0 && !ahb.is_null() {
        unsafe { sys::AHardwareBuffer_release(ahb) };
        Ok(())
    } else {
        Err(rc)
    }
}

/// gralloc unit test for probe question (a): can one RGBA AHB carry
/// `GPU_DATA_BUFFER` alongside `GPU_SAMPLED_IMAGE | GPU_FRAMEBUFFER` — the
/// combination the zero-copy pack path (GPU writes the display) AND the
/// presenter's texture import both need?
///
/// A CONTROL allocation (the production display flags, no `GPU_DATA_BUFFER`)
/// runs first so a failure disambiguates "gralloc rejects the flag" (control
/// OK, dual FAIL) from "gralloc is unavailable in this test context" (control
/// FAIL — the on-device probe is then the only answer). Pure gralloc: no wgpu
/// device, no display. This is a diagnostic — the printed verdict is the
/// answer; the test body itself does not assert on the unknown result.
#[cfg(test)]
mod tests {
    use super::{alloc_ahb, probe_geometry};
    use ndk_sys as sys;

    /// The production display-slot usage (post ANR fix): CPU + framebuffer +
    /// sampled image, deliberately WITHOUT GPU_DATA_BUFFER.
    const CONTROL_USAGE: u64 = sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_CPU_READ_OFTEN
        .0
        | sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_CPU_WRITE_OFTEN.0
        | sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_GPU_FRAMEBUFFER.0
        | sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_GPU_SAMPLED_IMAGE.0;

    const GPU_DATA_BUFFER: u64 =
        sys::AHardwareBuffer_UsageFlags::AHARDWAREBUFFER_USAGE_GPU_DATA_BUFFER.0;

    #[test]
    fn gralloc_dual_purpose_usage() {
        let (w, h) = probe_geometry();
        let control = alloc_ahb(w, h, CONTROL_USAGE);
        let dual = alloc_ahb(w, h, CONTROL_USAGE | GPU_DATA_BUFFER);
        println!("gralloc-test: geometry {w}x{h} R8G8B8A8");
        println!(
            "gralloc-test: control (CPU|FRAMEBUFFER|SAMPLED_IMAGE) -> {}",
            if control.is_ok() { "OK" } else { "REJECTED" }
        );
        println!(
            "gralloc-test: dual-purpose (+GPU_DATA_BUFFER)     -> {}",
            if dual.is_ok() { "OK" } else { "REJECTED" }
        );
        match (&control, &dual) {
            (Ok(_), Ok(_)) => println!(
                "gralloc-test: (a) PASS — dual-purpose usage accepted; \
                 the zero-copy pack path (GPU_DATA_BUFFER + displayable image) is viable"
            ),
            (Ok(_), Err(rc)) => println!(
                "gralloc-test: (a) FAIL — gralloc rejected GPU_DATA_BUFFER on an RGBA \
                 image (control OK, dual rc={rc}); hard wall: keep the CPU output window \
                 or use a separate data-buffer AHB"
            ),
            (Err(rc), _) => println!(
                "gralloc-test: (a) INCONCLUSIVE — control allocation rejected (rc={rc}); \
                 gralloc is unavailable in this test context, so the dual-purpose question \
                 needs the on-device probe (SOFTISP_AHB_OUTPUT_PROBE)"
            ),
        }
    }
}
