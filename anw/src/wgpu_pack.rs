//! Pack Burn's RGB display tensor straight into the output AHB on the GPU.
//!
//! Burn leaves the display frame as a `[1,3,H,W]` f32 tensor on the wgpu
//! device. Instead of reading it back and blitting on the CPU, this module runs
//! one compute pass that reads that tensor and writes the BGRA words the
//! presenter consumes directly into the AHB, so the display buffer is written
//! exactly once by the GPU.

use std::num::NonZeroU64;
use std::time::Duration;

/// Longest the worker waits for the AHB pack before dropping the frame.
///
/// The pack is a short GPU copy on the inference device, but inference keeps
/// that device busy; a bounded wait keeps a stalled copy from stalling the
/// worker. On timeout the AHB may still be written, so the caller must drop
/// the frame instead of presenting it.
const PACK_WAIT: Duration = Duration::from_millis(500);

/// One BGRA word per pixel: `B | G<<8 | R<<16 | 0xFF<<24`, matching the fused
/// `isp.display_uint32_bgra` shader and [`crate::ahb_output`]'s consumer.
const PACK_SHADER: &str = r#"
@group(0) @binding(0) var<storage, read> rgb: array<f32>;
@group(0) @binding(1) var<storage, read_write> out: array<u32>;
@group(0) @binding(2) var<uniform> dims: vec2<u32>;

@compute @workgroup_size(16, 16)
fn main(@builtin(global_invocation_id) gid: vec3<u32>) {
    let x = gid.x;
    let y = gid.y;
    if (x >= dims.x || y >= dims.y) {
        return;
    }
    let idx = y * dims.x + x;
    let n = dims.x * dims.y;
    let r = clamp(floor(rgb[idx] * 255.0), 0.0, 255.0);
    let g = clamp(floor(rgb[n + idx] * 255.0), 0.0, 255.0);
    let b = clamp(floor(rgb[2u * n + idx] * 255.0), 0.0, 255.0);
    out[idx] = u32(b) | (u32(g) << 8u) | (u32(r) << 16u) | 0xFF000000u;
}
"#;

/// The compute pass that packs the display tensor into an AHB-backed buffer.
pub(crate) struct PackPipeline {
    pipeline: wgpu::ComputePipeline,
    layout: wgpu::BindGroupLayout,
    dims: wgpu::Buffer,
}

impl PackPipeline {
    pub(crate) fn new(device: &wgpu::Device) -> Self {
        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("ahb-pack"),
            source: wgpu::ShaderSource::Wgsl(PACK_SHADER.into()),
        });
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("ahb-pack"),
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
            label: Some("ahb-pack"),
            bind_group_layouts: &[Some(&layout)],
            immediate_size: 0,
        });
        let pipeline = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("ahb-pack"),
            layout: Some(&pipeline_layout),
            module: &module,
            entry_point: Some("main"),
            compilation_options: Default::default(),
            cache: None,
        });
        let dims = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("ahb-pack-dims"),
            size: 8,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        Self {
            pipeline,
            layout,
            dims,
        }
    }

    /// Pack `src[src_offset..src_offset + src_size]` into `dst`, one word per
    /// pixel, and wait for the GPU to finish before returning.
    ///
    /// Waiting is what lets the caller hand the AHB to the presenter without a
    /// release fence: Burn's queue and this pass are on the same device.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn pack(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        src: &wgpu::Buffer,
        src_offset: u64,
        src_size: u64,
        dst: &wgpu::Buffer,
        width: u32,
        height: u32,
    ) -> Result<(), String> {
        self.submit(device, queue, src, src_offset, src_size, dst, width, height)?;
        device
            .poll(wgpu::PollType::wait_indefinitely())
            .map(|_| ())
            .map_err(|error| format!("waiting for the AHB pack: {error}"))
    }

    /// [`Self::pack`] with a bounded wait ([`PACK_WAIT`]).
    ///
    /// The surface path stages through the AHB while inference keeps the same
    /// device busy. A timeout leaves the pack possibly in flight: the caller
    /// must drop the frame rather than present the AHB.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn pack_bounded(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        src: &wgpu::Buffer,
        src_offset: u64,
        src_size: u64,
        dst: &wgpu::Buffer,
        width: u32,
        height: u32,
    ) -> Result<(), String> {
        let index = self.submit(device, queue, src, src_offset, src_size, dst, width, height)?;
        // Wait for this pack only: the device is shared with the other
        // worker's inference, which must not extend the wait.
        match device.poll(wgpu::PollType::Wait {
            submission_index: Some(index),
            timeout: Some(PACK_WAIT),
        }) {
            Ok(_) => Ok(()),
            Err(wgpu::PollError::Timeout) => Err(format!(
                "AHB pack did not finish within {}ms; the AHB may still be written, \
                 dropping the frame",
                PACK_WAIT.as_millis()
            )),
            Err(error) => Err(format!("waiting for the AHB pack: {error}")),
        }
    }

    /// Encode and submit the pack pass without waiting for it.
    #[allow(clippy::too_many_arguments)]
    fn submit(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        src: &wgpu::Buffer,
        src_offset: u64,
        src_size: u64,
        dst: &wgpu::Buffer,
        width: u32,
        height: u32,
    ) -> Result<wgpu::SubmissionIndex, String> {
        let alignment = device.limits().min_storage_buffer_offset_alignment as u64;
        check_pack(
            src_offset,
            src_size,
            src.size(),
            dst.size(),
            width,
            height,
            alignment,
        )?;

        queue.write_buffer(
            &self.dims,
            0,
            &[width.to_le_bytes(), height.to_le_bytes()].concat(),
        );
        let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("ahb-pack"),
            layout: &self.layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::Buffer(wgpu::BufferBinding {
                        buffer: src,
                        offset: src_offset,
                        size: NonZeroU64::new(src_size),
                    }),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: dst.as_entire_binding(),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: self.dims.as_entire_binding(),
                },
            ],
        });

        let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
            label: Some("ahb-pack"),
        });
        {
            let mut pass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("ahb-pack"),
                timestamp_writes: None,
            });
            pass.set_pipeline(&self.pipeline);
            pass.set_bind_group(0, &bind_group, &[]);
            pass.dispatch_workgroups(width.div_ceil(16), height.div_ceil(16), 1);
        }
        Ok(queue.submit(Some(encoder.finish())))
    }
}

/// Validate the byte ranges the pack pass will touch before any GPU work.
///
/// The shader writes `width * height` words and reads three f32 planes, so the
/// destination must hold the words and the source binding must hold the
/// planes. The source binding also has to respect the device's storage-buffer
/// offset alignment.
#[allow(clippy::too_many_arguments)]
fn check_pack(
    src_offset: u64,
    src_size: u64,
    src_capacity: u64,
    dst_size: u64,
    width: u32,
    height: u32,
    alignment: u64,
) -> Result<(), String> {
    if alignment == 0 || !src_offset.is_multiple_of(alignment) {
        return Err(format!(
            "display tensor offset {src_offset} is not {alignment}-aligned"
        ));
    }
    let end = src_offset
        .checked_add(src_size)
        .ok_or_else(|| format!("display tensor range {src_offset}+{src_size} overflows"))?;
    if end > src_capacity {
        return Err(format!(
            "display tensor range {src_offset}+{src_size} exceeds buffer {src_capacity}"
        ));
    }
    let pixels = width as u64 * height as u64;
    if pixels * 4 > dst_size || pixels * 12 > src_size {
        return Err(format!(
            "pack {width}x{height} needs {} output bytes of {dst_size} and {} input bytes of {src_size}",
            pixels * 4,
            pixels * 12
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::check_pack;

    const ALIGN: u64 = 256;

    #[test]
    fn accepts_aligned_fitting_ranges() {
        assert!(check_pack(0, 12, 12, 4, 1, 1, ALIGN).is_ok());
        assert!(check_pack(
            256,
            3 * 1920 * 1080 * 4,
            256 + 3 * 1920 * 1080 * 4,
            1920 * 1080 * 4,
            1920,
            1080,
            ALIGN
        )
        .is_ok());
    }

    #[test]
    fn rejects_unaligned_offset() {
        assert!(check_pack(128, 12, 140, 4, 1, 1, ALIGN).is_err());
    }

    #[test]
    fn rejects_range_past_the_buffer() {
        assert!(check_pack(0, 13, 12, 4, 1, 1, ALIGN).is_err());
    }

    #[test]
    fn rejects_undersized_destination() {
        assert!(check_pack(0, 12, 12, 3, 1, 1, ALIGN).is_err());
    }

    #[test]
    fn rejects_undersized_source() {
        assert!(check_pack(0, 11, 11, 4, 1, 1, ALIGN).is_err());
    }

    #[test]
    fn rejects_overflowing_range() {
        assert!(check_pack(u64::MAX - 1, 4, u64::MAX, 4, 1, 1, ALIGN).is_err());
    }
}
