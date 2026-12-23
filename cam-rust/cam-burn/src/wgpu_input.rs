//! De-interleave the camera RAW16 AHB into Burn's input tensor on the GPU.
//!
//! Burn's primitive graph takes a `[1, 2, H, W/2]` i32 tensor: plane 0 holds
//! the even Bayer columns, plane 1 the odd ones. The camera delivers RAW16 in
//! an `AHardwareBuffer`; importing that buffer into wgpu (see
//! [`crate::wgpu_ahb`]) lets this pass read it directly and write the two
//! planes, instead of the CPU locking the AHB, walking every pixel and
//! uploading the result.

use burn_wgpu::wgpu;

/// One camera AHB input staging request: the buffer, its byte size, the frame
/// extent and the source row pitch.
pub(crate) struct AhbInput {
    pub ahb: *mut std::ffi::c_void,
    pub len: usize,
    pub width: u32,
    pub height: u32,
    pub row_stride: u32,
}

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
        let submission = queue.submit(Some(encoder.finish()));
        // Scope the wait to the fill's own submission so it cannot drain the
        // peer worker's queued forward on the shared device.
        device
            .poll(wgpu::PollType::Wait {
                submission_index: Some(submission),
                timeout: None,
            })
            .map_err(|error| format!("waiting for the AHB de-interleave: {error}"))?;
        Ok(())
    }
}

/// Copy the camera RAW16 rows verbatim into Burn's packed INT32 input tensor.
///
/// LITE's gpu_split head declares `[1, 1, H, W/2]` INT32: one i32 word holds
/// two adjacent u16 pixels and the sensor buffer is handed over unchanged,
/// so each output row is the source row's W/2 words copied straight across.
/// No even/odd split, no widening pass.
const VERBATIM_SHADER: &str = r#"
@group(0) @binding(0) var<storage, read> raw: array<u32>;
@group(0) @binding(1) var<storage, read_write> out: array<i32>;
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
    out[y * half + x] = i32(raw[y * dims.x + x]);
}
"#;

/// The compute pass that copies packed INT32 RAW16 rows verbatim into Burn's
/// input tensor (LITE's gpu_split head).
pub(crate) struct VerbatimPipeline {
    pipeline: wgpu::ComputePipeline,
    layout: wgpu::BindGroupLayout,
    dims: wgpu::Buffer,
}

impl VerbatimPipeline {
    pub(crate) fn new(device: &wgpu::Device) -> Self {
        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("ahb-verbatim-copy"),
            source: wgpu::ShaderSource::Wgsl(VERBATIM_SHADER.into()),
        });
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("ahb-verbatim-copy"),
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
            label: Some("ahb-verbatim-copy"),
            bind_group_layouts: &[Some(&layout)],
            immediate_size: 0,
        });
        let pipeline = device.create_compute_pipeline(&wgpu::ComputePipelineDescriptor {
            label: Some("ahb-verbatim-copy"),
            layout: Some(&pipeline_layout),
            module: &module,
            entry_point: Some("main"),
            compilation_options: Default::default(),
            cache: None,
        });
        let dims = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("ahb-verbatim-copy-dims"),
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

    /// Copy the RAW16 rows in `src` verbatim as i32 row words into `dst`.
    ///
    /// Waits for the GPU before returning, so the caller may release the AHB
    /// (and the imported buffer) as soon as this returns.
    #[allow(clippy::too_many_arguments)]
    pub(crate) fn verbatim_copy(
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
        check_verbatim_copy(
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
            label: Some("ahb-verbatim-copy"),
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
            label: Some("ahb-verbatim-copy"),
        });
        {
            let mut pass = encoder.begin_compute_pass(&wgpu::ComputePassDescriptor {
                label: Some("ahb-verbatim-copy"),
                timestamp_writes: None,
            });
            pass.set_pipeline(&self.pipeline);
            pass.set_bind_group(0, &bind_group, &[]);
            pass.dispatch_workgroups(half.div_ceil(16), height.div_ceil(16), 1);
        }
        let submission = queue.submit(Some(encoder.finish()));
        // Scoped like the de-interleave fill: wait for this copy only.
        device
            .poll(wgpu::PollType::Wait {
                submission_index: Some(submission),
                timeout: None,
            })
            .map_err(|error| format!("waiting for the packed32 verbatim copy: {error}"))?;
        Ok(())
    }
}

/// Which fill the GPU-input pass runs: de-interleave RAW16 into two i32
/// planes (MED/HEAVY/FUSED, `[1,2,H,W/2]`) or copy packed INT32 rows
/// verbatim (LITE's gpu_split head, `[1,1,H,W/2]`).
pub(crate) enum GpuInputFill {
    Deinterleave(DeinterleavePipeline),
    Verbatim(VerbatimPipeline),
}

impl GpuInputFill {
    /// Build the fill pass a head needs: the verbatim copy for the packed
    /// INT32 `[1,1,H,W/2]` boundary, the even/odd de-interleave for the split
    /// `[1,2,H,W/2]` one.
    pub(crate) fn new(device: &wgpu::Device, verbatim: bool) -> Self {
        if verbatim {
            Self::Verbatim(VerbatimPipeline::new(device))
        } else {
            Self::Deinterleave(DeinterleavePipeline::new(device))
        }
    }

    #[allow(clippy::too_many_arguments)]
    pub(crate) fn fill(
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
        match self {
            Self::Deinterleave(pass) => pass.deinterleave(
                device, queue, src, src_size, dst, dst_offset, dst_size, width, height, row_stride,
            ),
            Self::Verbatim(pass) => pass.verbatim_copy(
                device, queue, src, src_size, dst, dst_offset, dst_size, width, height, row_stride,
            ),
        }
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
    // The de-interleave layout is EXACT: [1,2,H,W/2] i32 = W*H*4 bytes.
    // A mismatch means the selected fill variant does not match the staged
    // tensor's head (or a cached variant outlived its geometry) — fail loudly
    // instead of writing a partial layout that would leave a plane stale.
    let needed_dst = width as u64 * height as u64 * 4;
    let end = dst_offset
        .checked_add(dst_size)
        .ok_or_else(|| format!("input tensor range {dst_offset}+{dst_size} overflows"))?;
    if dst_size != needed_dst || end > dst_capacity {
        return Err(format!(
            "input tensor {dst_size} bytes does not match the de-interleave layout {needed_dst} (range {dst_offset}+{dst_size} of {dst_capacity})"
        ));
    }
    Ok(())
}

/// Validate the ranges the verbatim packed32 copy pass will touch before any
/// GPU work.
///
/// The source must hold one u32 word per two pixels of every row (same bytes
/// as the RAW16 source), the destination must hold one i32 per two pixels
/// (W/2 i32 per row), and both bindings must respect wgpu's alignment and
/// capacity rules.
#[allow(clippy::too_many_arguments)]
fn check_verbatim_copy(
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
            "verbatim packed32 copy needs even, non-zero dimensions; got {width}x{height}"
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
    // The verbatim layout is EXACT: [1,1,H,W/2] i32 = W*H*2 bytes (one i32
    // word per two pixels). A split-head tensor ([1,2,H,W/2] = W*H*4) must
    // NOT pass here: a verbatim fill on it writes only half the buffer and
    // leaves the odd plane stale — silent wrong lanes. Fail loudly instead.
    let needed_dst = (width as u64 / 2) * height as u64 * 4;
    let end = dst_offset
        .checked_add(dst_size)
        .ok_or_else(|| format!("input tensor range {dst_offset}+{dst_size} overflows"))?;
    if dst_size != needed_dst || end > dst_capacity {
        return Err(format!(
            "input tensor {dst_size} bytes does not match the verbatim packed32 layout {needed_dst} (range {dst_offset}+{dst_size} of {dst_capacity})"
        ));
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::{check_deinterleave, check_verbatim_copy};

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

    #[test]
    fn accepts_a_fitting_packed32_frame() {
        // 4x2 pixels: 8 bytes per row, one i32 word per two pixels, 4 i32 of
        // output (W/2 * H = 4).
        assert!(check_verbatim_copy(4, 2, 8, 16, 16, 0, 16, 16, ALIGN).is_ok());
        // Padded rows: 6 pixels wide in an 8-byte row; destination holds 3
        // i32 per row.
        assert!(check_verbatim_copy(6, 2, 8, 16, 16, 0, 24, 24, ALIGN).is_ok());
    }

    #[test]
    fn rejects_odd_width_for_verbatim() {
        assert!(check_verbatim_copy(3, 2, 8, 16, 16, 0, 16, 16, ALIGN).is_err());
    }

    #[test]
    fn rejects_unaligned_row_stride_for_verbatim() {
        assert!(check_verbatim_copy(4, 2, 6, 16, 16, 0, 16, 16, ALIGN).is_err());
    }

    #[test]
    fn rejects_short_source_for_verbatim() {
        assert!(check_verbatim_copy(4, 2, 8, 15, 16, 0, 16, 16, ALIGN).is_err());
        assert!(check_verbatim_copy(4, 2, 8, 16, 8, 0, 16, 16, ALIGN).is_err());
    }

    #[test]
    fn rejects_unaligned_destination_for_verbatim() {
        assert!(check_verbatim_copy(4, 2, 8, 16, 16, 128, 16, 144, ALIGN).is_err());
    }

    #[test]
    fn rejects_short_destination_for_verbatim() {
        // 4x2 pixels need 4 i32 = 16 bytes of destination.
        assert!(check_verbatim_copy(4, 2, 8, 16, 16, 0, 15, 16, ALIGN).is_err());
        assert!(check_verbatim_copy(4, 2, 8, 16, 16, 0, 16, 15, ALIGN).is_err());
    }

    #[test]
    fn rejects_a_split_sized_destination_for_verbatim() {
        // The silent-misfire case: a split-head tensor ([1,2,H,W/2] = 4x2*4
        // = 32 bytes) must NOT satisfy the verbatim layout (16 bytes) — the
        // old at-least check passed it and wrote only half the buffer.
        assert!(check_verbatim_copy(4, 2, 8, 16, 16, 0, 32, 32, ALIGN).is_err());
    }

    #[test]
    fn rejects_a_verbatim_sized_destination_for_deinterleave() {
        // Regression coverage for the reverse direction: a verbatim-sized
        // (16-byte) destination must not satisfy the de-interleave layout
        // (32 bytes) either.
        assert!(check_deinterleave(4, 2, 8, 16, 16, 0, 16, 16, ALIGN).is_err());
    }
}
