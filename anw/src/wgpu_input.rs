//! De-interleave the camera RAW16 AHB into Burn's input tensor on the GPU.
//!
//! Burn's primitive graph takes a `[1, 2, H, W/2]` i32 tensor: plane 0 holds
//! the even Bayer columns, plane 1 the odd ones. The camera delivers RAW16 in
//! an `AHardwareBuffer`; importing that buffer into wgpu (see
//! [`crate::wgpu_ahb`]) lets this pass read it directly and write the two
//! planes, instead of the CPU locking the AHB, walking every pixel and
//! uploading the result.

/// RAW16 is two little-endian u16 pixels per u32 word, so one word always
/// carries one even and one odd column.
const DEINTERLEAVE_SHADER: &str = r#"
@group(0) @binding(0) var<storage, read> raw: array<u32>;
@group(0) @binding(1) var<storage, read_write> planes: array<i32>;
// x: row words, y: height, z: half width.
@group(0) @binding(2) var<uniform> dims: vec4<u32>;

@compute @workgroup_size(16, 16)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
    let x = gid.x;
    let y = gid.y;
    let half = dims.z;
    if (x >= half || y >= dims.y) {
        return;
    }
    let word = raw[y * dims.x + x];
    let n = dims.y * half;
    planes[y * half + x] = i32(word & 0xFFFFu);
    planes[n + y * half + x] = i32(word >> 16u);
}
"#;

/// The compute pass that fills Burn's input tensor from a camera AHB.
pub(crate) struct DeinterleavePipeline {
    pipeline: wgpu::ComputePipeline,
    layout: wgpu::BindGroupLayout,
    dims: wgpu::Buffer,
}

impl DeinterleavePipeline {
    pub(crate) fn new(device: &wgpu::Device) -> Self {
        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("ahb-deinterleave"),
            source: wgpu::ShaderSource::Wgsl(DEINTERLEAVE_SHADER.into()),
        });
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("ahb-deinterleave"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: true },
                        has_dynamic_offset: false,
                        min_binding_size: None,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::COMPUTE,
                    ty: wgpu::BindingType::Buffer {
                        ty: wgpu::BufferBindingType::Storage { read_only: false },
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
        let pipeline_layout = device.create_pipeline_layout(&wgpu::PipelineLayoutDescriptor {
            label: Some("ahb-deinterleave"),
            bind_group_layouts: &[Some(&layout)],
            immediate_size: 0,
        });
        let pipeline = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("ahb-deinterleave"),
            layout: Some(&pipeline_layout),
            module: &module,
            entry_point: Some("main"),
            compilation_options: Default::default(),
            cache: None,
        });
        let dims = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("ahb-deinterleave-dims"),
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

    /// Read the RAW16 rows in `src` and write the two i32 planes into `dst`.
    ///
    /// Waits for the GPU before returning, so the caller may release the AHB
    /// (and the imported buffer) as soon as this returns.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn deinterleave(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        src: &wgpu::Buffer,
        src_size: u64,
        dst: &wgpu::Buffer,
        dst_offset: u64,
        dst_size: u64,
        width: u32,
        height: u32,
        row_stride: u32,
    ) -> Result<(), String> {
        let alignment = device.limits().min_storage_buffer_offset_alignment as u64;
        check_deinterleave(
            width,
            height,
            row_stride,
            src_size,
            src.size(),
            dst_offset,
            dst_size,
            dst.size(),
            alignment,
        )?;

        let row_words = row_stride / 4;
        let half = width / 2;
        queue.write_buffer(
            &self.dims,
            0,
            &[
                row_words.to_le_bytes(),
                height.to_le_bytes(),
                half.to_le_bytes(),
                0u32.to_le_bytes(),
            ]
            .concat(),
        );
        let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("ahb-deinterleave"),
            layout: &self.layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                        buffer: src,
                        offset: 0,
                        size: std::num::NonZeroU64::new(src_size),
                    }),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                        buffer: dst,
                        offset: dst_offset,
                        size: std::num::NonZeroU64::new(dst_size),
                    }),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: self.dims.as_entire_binding(),
                },
            ],
        });

        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("ahb-deinterleave"),
        });
        {
            let mut pass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("ahb-deinterleave"),
                timestamp_writes: None,
            });
            pass.set_pipeline(&self.pipeline);
            pass.set_bind_group(0, &bind_group, &[]);
            pass.dispatch_workgroups(half.div_ceil(16), height.div_ceil(16), 1);
        }
        queue.submit(Some(encoder.finish()));
        device
            .poll(wgpu::PollType::wait_indefinitely())
            .map_err(|error| format!("waiting for the AHB de-interleave: {error}"))?;
        Ok(())
    }
}

/// Validate the ranges the de-interleave pass will touch before any GPU work.
///
/// The source must hold one u32 word per two pixels of every row, the
/// destination must hold one i32 per pixel, and both bindings must respect
/// wgpu's storage-buffer alignment and capacity rules.
#[allow(clippy::too_many_arguments)]
fn check_deinterleave(
    width: u32,
    height: u32,
    row_stride: u32,
    src_size: u64,
    src_capacity: u64,
    dst_offset: u64,
    dst_size: u64,
    dst_capacity: u64,
    alignment: u64,
) -> Result<(), String> {
    if width == 0 || height == 0 || !width.is_multiple_of(2) {
        return Err(format!(
            "de-interleave needs even, non-zero dimensions; got {width}x{height}"
        ));
    }
    if !row_stride.is_multiple_of(4) {
        return Err(format!("RAW16 row stride {row_stride} is not word-aligned"));
    }
    let needed_src = row_stride as u64 * height as u64;
    if src_size < needed_src || src_capacity < src_size {
        return Err(format!(
            "AHB source {src_size} bytes of {src_capacity} cannot hold {needed_src}"
        ));
    }
    if alignment == 0 || !dst_offset.is_multiple_of(alignment) {
        return Err(format!(
            "input tensor offset {dst_offset} is not {alignment}-aligned"
        ));
    }
    let needed_dst = width as u64 * height as u64 * 4;
    let end = dst_offset
        .checked_add(dst_size)
        .ok_or_else(|| format!("input tensor range {dst_offset}+{dst_size} overflows"))?;
    if dst_size < needed_dst || end > dst_capacity {
        return Err(format!(
            "input tensor range {dst_offset}+{dst_size} of {dst_capacity} cannot hold {needed_dst}"
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::check_deinterleave;

    const ALIGN: u64 = 256;

    #[test]
    fn accepts_a_fitting_raw16_frame() {
        // 4x2 pixels: 8 bytes per row, 16 bytes of source, 8 i32 of output.
        assert!(check_deinterleave(4, 2, 8, 16, 16, 0, 32, 32, ALIGN).is_ok());
        // Padded rows: 6 pixels wide in an 8-byte row.
        assert!(check_deinterleave(6, 2, 8, 16, 16, 0, 48, 48, ALIGN).is_ok());
    }

    #[test]
    fn rejects_odd_width() {
        assert!(check_deinterleave(3, 2, 8, 16, 16, 0, 32, 32, ALIGN).is_err());
    }

    #[test]
    fn rejects_unaligned_row_stride() {
        assert!(check_deinterleave(4, 2, 6, 16, 16, 0, 32, 32, ALIGN).is_err());
    }

    #[test]
    fn rejects_short_source() {
        assert!(check_deinterleave(4, 2, 8, 15, 16, 0, 32, 32, ALIGN).is_err());
        assert!(check_deinterleave(4, 2, 8, 16, 8, 0, 32, 32, ALIGN).is_err());
    }

    #[test]
    fn rejects_unaligned_destination() {
        assert!(check_deinterleave(4, 2, 8, 16, 16, 128, 32, 160, ALIGN).is_err());
    }

    #[test]
    fn rejects_short_destination() {
        assert!(check_deinterleave(4, 2, 8, 16, 16, 0, 31, 32, ALIGN).is_err());
        assert!(check_deinterleave(4, 2, 8, 16, 16, 0, 32, 31, ALIGN).is_err());
    }
}
