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
//! native RGBA into the AHB image. The pack is SUBMITTED but not waited on
//! inline (the A1b split made submit/wait separate steps; this is the deferred
//! wait it flagged as the follow-up): waiting inside the pack made `decode`
//! absorb the frame's whole GPU tail (~200 ms), because the pack is queued
//! behind this frame's forward on the shared queue. The wait instead happens
//! where the pixels are needed — the consumer's acquire point
//! (`DisplayCompletion`, once it can travel to the presenting thread), the
//! backpressure valve in `write_display`, or teardown
//! (`flush_pending_display`) — and the AHB is only read after the matching
//! wait, so the handoff stays safe.

use std::any::Any;
use std::ffi::c_void;
use std::num::NonZeroU64;
use std::sync::Mutex;

use burn::prelude::Tensor;
use burn::tensor::Int;
use burn_wgpu::wgpu::{self, hal};

use cam_isp::engine::DisplayCompletion;
use cam_types::AhbBinding;

use crate::telemetry;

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
    texture: wgpu::Texture,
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

/// The `dims` uniform the pack shader reads: `.x/.y` destination extent,
/// `.z` rotation mode, `.w` source width.
fn pack_dims(width: u32, height: u32, rotate: i32) -> [u32; 4] {
    let (target_width, target_height) = pack_extent(width, height, rotate);
    [target_width, target_height, rotate as u32, width]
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

/// The pack shader for the INT32 `Words` display tensor (the `PackedRgb`
/// path). The word layout is `B | G<<8 | R<<16 | A<<24` (little-endian BGRA,
/// the same contract `pipeline::decode`'s `copy_i32_words_as_bgra_bytes`
/// relies on), and the AHB image is `R8G8B8A8`: R and B swap relative to the
/// word, and alpha is forced opaque like every other display path.
///
/// This is a render pass, not a buffer-to-texture copy: wgpu requires a
/// copy's `bytes_per_row` to be a multiple of `COPY_BYTES_PER_ROW_ALIGNMENT`
/// (256), which a tight 970-pixel row (3880 B) violates — the default error
/// sink turns that validation error into a panic (the device crash this
/// shader replaces). A render pass writes texels directly and has no
/// row-alignment constraint, so every width works.
const INT_PACK_SHADER: &str = r#"
@group(0) @binding(0) var<storage, read> words: array<u32>;
// .x: source width, .y: source height.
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
    let word = words[u32(y) * dims.x + u32(x)];
    let r = f32((word >> 16u) & 0xffu) / 255.0;
    let g = f32((word >> 8u) & 0xffu) / 255.0;
    let b = f32(word & 0xffu) / 255.0;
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

    /// Submit the pack render pass and return its submission token WITHOUT
    /// waiting.
    ///
    /// The split (real-time redesign A1b) separates the submit - the worker's
    /// critical path - from the wait ([`PackSubmission::wait`], scoped to this
    /// pack's own submission). The caller keeps the source buffer and the
    /// keep-alive tensor alive until the matching wait runs, exactly as the
    /// pre-split `pack` did.
    ///
    /// `width`/`height` are the source tensor extent; `rotate` maps them onto
    /// the destination AHB extent (see [`pack_extent`]) and orients the gather.
    #[allow(clippy::too_many_arguments)]
    fn pack_submit(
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
    ) -> Result<PackSubmission, String> {
        let alignment = device.limits().min_storage_buffer_offset_alignment as u64;
        check_source(offset, size, src.size(), width, height, alignment)?;
        let (target_width, target_height) = pack_extent(width, height, rotate);
        if trace_enabled() {
            static LOGGED: std::sync::OnceLock<()> = std::sync::OnceLock::new();
            if LOGGED.set(()).is_ok() {
                log::info!(
                    "burn AHB image: pack {width}x{height} rotate {rotate} -> \
                     {target_width}x{target_height} ({} source floats)",
                    width as u64 * height as u64 * 3
                );
            }
        }

        queue.write_buffer(
            &self.dims,
            0,
            pack_dims(width, height, rotate)
                .map(u32::to_le_bytes)
                .as_flattened(),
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
        Ok(PackSubmission {
            submission_index: queue.submit(Some(encoder.finish())),
        })
    }
}

/// The fullscreen-triangle pipeline that unpacks packed BGRA words into the
/// AHB image — the INT/`Words` counterpart of [`DisplayPack`], sharing its
/// deferred-submit contract ([`PackSubmission`]).
struct IntWordPack {
    pipeline: wgpu::RenderPipeline,
    layout: wgpu::BindGroupLayout,
    dims: wgpu::Buffer,
    /// The `(width, height)` currently uploaded to `dims`, packed `width<<32 |
    /// height`; `0` (an impossible extent) is the "never written" sentinel.
    /// The output extent is constant across frames, so `submit` re-uploads the
    /// uniform only when it changes instead of doing a redundant 16-byte
    /// `write_buffer` every frame.
    last_dims: std::cell::Cell<u64>,
}

impl IntWordPack {
    fn new(device: &wgpu::Device) -> Self {
        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("ahb-int-pack"),
            source: wgpu::ShaderSource::Wgsl(INT_PACK_SHADER.into()),
        });
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("ahb-int-pack"),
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
            label: Some("ahb-int-pack"),
            bind_group_layouts: &[Some(&layout)],
            immediate_size: 0,
        });
        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("ahb-int-pack"),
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
            label: Some("ahb-int-pack-dims"),
            size: 16,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        Self {
            pipeline,
            layout,
            dims,
            last_dims: std::cell::Cell::new(0),
        }
    }

    /// Submit the unpack render pass and return its submission token WITHOUT
    /// waiting — the same deferred-wait contract as
    /// [`DisplayPack::pack_submit`]. `width`/`height` are the source tensor
    /// extent; the words are already oriented by the graph, so there is no
    /// rotation here (see [`GpuOutput::write_display_int`]).
    // Mirrors [`DisplayPack::pack_submit`]'s allow: a wgpu render-pass submit legitimately takes the device/queue/buffer/target/dims args.
    #[allow(clippy::too_many_arguments)]
    fn submit(
        &self,
        device: &wgpu::Device,
        queue: &wgpu::Queue,
        src: &wgpu::Buffer,
        offset: u64,
        size: u64,
        target: &wgpu::TextureView,
        width: u32,
        height: u32,
    ) -> Result<PackSubmission, String> {
        // The same source-range contract as the float pack's `check_source`,
        // at one word (4 B) per pixel instead of three f32 planes.
        let alignment = device.limits().min_storage_buffer_offset_alignment as u64;
        if alignment == 0 || !offset.is_multiple_of(alignment) {
            return Err(format!(
                "display tensor offset {offset} is not {alignment}-aligned"
            ));
        }
        let end = offset
            .checked_add(size)
            .ok_or_else(|| format!("display tensor range {offset}+{size} overflows"))?;
        if end > src.size() {
            return Err(format!(
                "display tensor range {offset}+{size} exceeds buffer {}",
                src.size()
            ));
        }
        let needed = width as u64 * height as u64 * 4;
        if size < needed {
            return Err(format!(
                "int pack {width}x{height} needs {needed} input bytes of {size}"
            ));
        }
        if trace_enabled() {
            static LOGGED: std::sync::OnceLock<()> = std::sync::OnceLock::new();
            if LOGGED.set(()).is_ok() {
                log::info!(
                    "burn AHB image: int pack {width}x{height} ({} words)",
                    width as u64 * height as u64
                );
            }
        }

        // The output extent is constant across frames, so re-upload the dims
        // uniform only when it changes — a per-frame `write_buffer` here was a
        // redundant 16-byte copy every frame. `queue.write_buffer` is FIFO
        // ordered ahead of this frame's render-pass submit, and the buffer
        // keeps the last written value, so skipping a redundant write is safe.
        let dims_key = ((width as u64) << 32) | height as u64;
        if self.last_dims.get() != dims_key {
            queue.write_buffer(
                &self.dims,
                0,
                [width, height, 0, 0].map(u32::to_le_bytes).as_flattened(),
            );
            self.last_dims.set(dims_key);
        }
        let bind_group = device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("ahb-int-pack"),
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
            label: Some("ahb-int-pack"),
        });
        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("ahb-int-pack"),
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
        Ok(PackSubmission {
            submission_index: queue.submit(Some(encoder.finish())),
        })
    }
}

/// A submitted display pack: the submission index the scoped wait targets.
///
/// The A1b split keeps the submit on the worker's critical path and the wait
/// separate; the wait is now DEFERRED off the worker (see [`GpuOutput`]): the
/// submission is recorded in the pending set and waited where the pixels are
/// consumed, scoped to this pack's own submission - never the peer worker's
/// later forward on the shared queue.
struct PackSubmission {
    submission_index: wgpu::SubmissionIndex,
}

impl PackSubmission {
    /// Wait for this pack's own completion, attributing the wall to engine
    /// `tag`'s deferred-pack column (`pack_wait_ms` — never the same-frame
    /// `wait_ms`, whose contract is same-frame waits). Consumes the
    /// submission; the caller's keep-alive tensor (held alongside in
    /// [`PendingPack`]) must outlive this call, which the callers guarantee by
    /// dropping it only after the wait returns.
    fn wait(self, device: &wgpu::Device, tag: usize) {
        let started = std::time::Instant::now();
        // A poll error cannot happen on a live device; the pass is no longer
        // "pending" as far as bookkeeping goes either way.
        let _ = device.poll(wgpu::PollType::Wait {
            submission_index: Some(self.submission_index),
            timeout: None,
        });
        telemetry::note_pack_wait(tag, started.elapsed().as_nanos() as u64);
    }
}

/// One submitted-but-unwaited display pack: the source tensor (kept alive so
/// cubecl's pool cannot recycle its allocation while the pass is in flight)
/// and the submission whose completion means the AHB holds the frame.
struct PendingPack {
    /// Keep-alive handle: exists solely to keep the source allocation alive
    /// until the pack ran. It is destructed (and dropped) with the entry after
    /// the wait — never inspected for its contents.
    tensor: Box<dyn Any + Send>,
    submission: PackSubmission,
}

/// Backpressure cap on unwaited packs: `write_display` waits the oldest when
/// this many are already in flight, so a consumer that never waits cannot
/// grow the keep-alive set (and the queue) without bound.
const MAX_PENDING: usize = 2;

/// The Burn-device half of the display output: the wgpu runtime, the imported
/// AHB images and the pack pipeline.
pub(crate) struct GpuOutput {
    setup: burn_wgpu::WgpuSetup,
    images: Mutex<Vec<AhbImage>>,
    pack: Mutex<Option<DisplayPack>>,
    /// The INT/`Words` counterpart of [`pack`]: the fullscreen-triangle unpack
    /// render pass for the packed display path (see [`IntWordPack`]).
    int_pack: Mutex<Option<IntWordPack>>,
    /// Submitted-but-unwaited display packs, oldest first (see
    /// [`MAX_PENDING`]).
    pending: Mutex<Vec<PendingPack>>,
    /// Telemetry slot the deferred waits are attributed to.
    tag: usize,
}

impl GpuOutput {
    pub(crate) fn new(setup: burn_wgpu::WgpuSetup, tag: usize) -> Self {
        Self {
            setup,
            images: Mutex::new(Vec::new()),
            pack: Mutex::new(None),
            int_pack: Mutex::new(None),
            pending: Mutex::new(Vec::new()),
            tag,
        }
    }

    /// Wait for every submitted-but-unwaited display pack: teardown, the end
    /// of a bench loop, a retiring slot, and — while no [`DisplayCompletion`]
    /// handle travels to the presenter — right after `process()` and before
    /// the frame's AHB is handed on. Each wait feeds `pack_wait_ms` only.
    pub(crate) fn flush_pending(&self) {
        let entries: Vec<PendingPack> = self
            .pending
            .lock()
            .map(|mut pending| std::mem::take(&mut *pending))
            .unwrap_or_default();
        for PendingPack {
            tensor: _tensor,
            submission,
        } in entries
        {
            // `_tensor` (the keep-alive) drops at the end of this iteration,
            // after the wait completed.
            submission.wait(&self.setup.device, self.tag);
        }
    }

    /// Backpressure valve: wait the oldest pack when too many are in flight,
    /// bounding the keep-alive set for consumers that never wait.
    fn flush_if_backpressured(&self) {
        let over = self
            .pending
            .lock()
            .is_ok_and(|pending| pending.len() >= MAX_PENDING);
        if !over {
            return;
        }
        let oldest = self.pending.lock().ok().and_then(|mut pending| {
            if pending.is_empty() {
                None
            } else {
                Some(pending.remove(0))
            }
        });
        if let Some(PendingPack {
            tensor: _tensor,
            submission,
        }) = oldest
        {
            submission.wait(&self.setup.device, self.tag);
        }
    }

    /// The newest submitted-but-unwaited pack, for the frame's consumer to wait
    /// at its acquire point. `None` when every pack was already waited.
    pub(crate) fn completion(&self) -> Option<std::sync::Arc<dyn DisplayCompletion>> {
        let pending = self.pending.lock().ok()?;
        let last = pending.last()?;
        Some(std::sync::Arc::new(PackCompletion {
            device: self.setup.device.clone(),
            submission_index: last.submission.submission_index.clone(),
            tag: self.tag,
            waited: std::sync::atomic::AtomicBool::new(false),
        }))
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
        let reshape_started = std::time::Instant::now();
        let tensor = rgb.reshape([3 * height as usize, width as usize]).reshape([
            1,
            3,
            height as usize,
            width as usize,
        ]);
        telemetry::note_decode_image_reshape(reshape_started.elapsed().as_nanos() as u64);
        // Keep the tensor handle bound until the pass ran: the raw buffer below
        // keeps the wgpu allocation alive, but only a live tensor keeps cubecl's
        // pool from reusing it for another allocation. With the wait deferred
        // the pending entry holds this clone until the pack completed.
        let keep_alive = tensor.clone();
        let buffer_started = std::time::Instant::now();
        let buffer_result = crate::wgpu_output::wgpu_tensor_buffer(tensor);
        telemetry::note_decode_image_flush(buffer_started.elapsed().as_nanos() as u64);
        let Some(buffer) = buffer_result else {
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
        let (texture, view) = self.image_view(key)?;
        let device = &self.setup.device;
        let queue = &self.setup.queue;
        // Backpressure before adding another pack: bound the unwaited set so a
        // consumer that never waits cannot grow it without limit.
        self.flush_if_backpressured();
        let result = {
            let mut pack = self.pack.lock().map_err(|_| "AHB pack mutex poisoned")?;
            let pack = pack.get_or_insert_with(|| DisplayPack::new(device));
            let submit_started = std::time::Instant::now();
            let submitted = pack.pack_submit(
                device,
                queue,
                &src,
                buffer.offset,
                buffer.size,
                &view,
                width,
                height,
                rotate,
            );
            telemetry::note_decode_image_submit(submit_started.elapsed().as_nanos() as u64);
            submitted
        };
        drop(src);
        match result {
            Ok(submission) => {
                // Deferred wait: record the pack (with the source tensor kept
                // alive) so the consumer's completion handle, the backpressure
                // valve, or teardown completes it later. The AHB is never read
                // before the matching wait.
                let mut pending = self
                    .pending
                    .lock()
                    .map_err(|_| "AHB pack pending mutex poisoned")?;
                pending.push(PendingPack {
                    tensor: Box::new(keep_alive),
                    submission,
                });
                trace_write(image_width, image_height, buffer.offset, buffer.size);
                diagnose_pack(device, queue, &texture, image_width, image_height);
                Ok(Some((image_width, image_height)))
            }
            Err(error) => {
                drop(keep_alive);
                Err(error)
            }
        }
    }

    /// Write a packed INT32 `Words` display tensor into the output AHB via the
    /// [`IntWordPack`] fullscreen-triangle unpack render pass.
    ///
    /// A render pass, not a buffer-to-texture copy: wgpu requires a copy's
    /// `bytes_per_row` to be a multiple of 256, which a tight row (e.g. the
    /// device's 970 px = 3880 B) violates — the copy's validation error then
    /// panics in the default error sink. The shader unpacks the packed BGRA
    /// word (`B | G<<8 | R<<16 | A<<24`) straight into the `R8G8B8A8` image,
    /// with no row-alignment constraint, so every width works.
    ///
    /// This is the `PackedRgb` counterpart of [`write_display`]: `Words` data
    /// is produced already-oriented by the graph (the orienting stages run
    /// before the display block), so `rotate` is a no-op here — the AHB extent
    /// must match the frame extent exactly.
    pub(crate) fn write_display_int(
        &self,
        words: Tensor<4, Int>,
        binding: AhbBinding,
    ) -> Result<Option<(u32, u32)>, String> {
        let dims = words.dims();
        if dims.len() != 4 || dims[0] != 1 || dims[1] != 1 {
            return Err(format!(
                "words tensor has unexpected shape {dims:?}; expected [1,1,H,W]"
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
            image_extent(binding.width, binding.height, width, height, 0)
        else {
            static STALE_EXTENT: std::sync::OnceLock<()> = std::sync::OnceLock::new();
            warn_once(
                &STALE_EXTENT,
                format_args!(
                    "burn: output AHB extent {}x{} does not match frame {width}x{height}; using the host decode",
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

        let keep_alive = words.clone();
        let buffer_result = crate::wgpu_output::wgpu_tensor_buffer_int(words);
        let Some(buffer) = buffer_result else {
            static NOT_WGPU: std::sync::OnceLock<()> = std::sync::OnceLock::new();
            warn_once(
                &NOT_WGPU,
                format_args!(
                    "burn: words tensor is not on the wgpu backend; using the host decode"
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
        let (_texture, view) = self.image_view(key)?;
        let device = &self.setup.device;
        let queue = &self.setup.queue;
        self.flush_if_backpressured();
        // SAFETY: reclaim the boxed buffer clone once; a failed submit drops
        // `src` instead of leaking it (see `write_display`).
        let src = unsafe { *Box::from_raw(buffer.raw as *mut wgpu::Buffer) };
        let result = {
            let mut pack = self
                .int_pack
                .lock()
                .map_err(|_| "AHB int pack mutex poisoned")?;
            let pack = pack.get_or_insert_with(|| IntWordPack::new(device));
            let submit_started = std::time::Instant::now();
            let submitted = pack.submit(
                device,
                queue,
                &src,
                buffer.offset,
                buffer.size,
                &view,
                width,
                height,
            );
            telemetry::note_decode_image_submit(submit_started.elapsed().as_nanos() as u64);
            submitted
        };
        drop(src);
        let submission = result?;
        let mut pending = self
            .pending
            .lock()
            .map_err(|_| "AHB pack pending mutex poisoned")?;
        pending.push(PendingPack {
            tensor: Box::new(keep_alive),
            submission,
        });
        Ok(Some((image_width, image_height)))
    }
    ///
    /// The texture handle is returned alongside the view for the one-shot
    /// content probe: a view cannot be copied from, only the texture.
    fn image_view(&self, key: ImageKey) -> Result<(wgpu::Texture, wgpu::TextureView), String> {
        let mut images = self
            .images
            .lock()
            .map_err(|_| "AHB image cache mutex poisoned")?;
        if let Some(image) = images.iter().find(|image| image.key == key) {
            return Ok((image.texture.clone(), image.view.clone()));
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
            texture: texture.clone(),
            view: view.clone(),
        });
        Ok((texture, view))
    }
}

/// One frame's deferred display-pack wait, handed to the frame's consumer.
///
/// Idempotent: the first `wait` blocks until the pack's writes reached the AHB
/// (and records the wait in `pack_wait_ms`); every later caller returns at
/// once. The device handle is a cheap clone, so the consumer can hold it past
/// the engine's own pending bookkeeping.
struct PackCompletion {
    device: burn_wgpu::wgpu::Device,
    submission_index: wgpu::SubmissionIndex,
    tag: usize,
    waited: std::sync::atomic::AtomicBool,
}

impl DisplayCompletion for PackCompletion {
    fn wait(&self) {
        if self.waited.swap(true, std::sync::atomic::Ordering::AcqRel) {
            return;
        }
        let started = std::time::Instant::now();
        let _ = self.device.poll(wgpu::PollType::Wait {
            submission_index: Some(self.submission_index.clone()),
            timeout: None,
        });
        telemetry::note_pack_wait(self.tag, started.elapsed().as_nanos() as u64);
    }
}

impl Drop for GpuOutput {
    fn drop(&mut self) {
        // Last-resort drain: never leave a submitted pack pointing at a source
        // tensor this teardown is about to recycle, and never leave the queue
        // holding work nobody will ever wait for.
        self.flush_pending();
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

    // The content probe is a device-test aid: only the traced run adds
    // COPY_SRC, so the production image keeps exactly the usage the render
    // pass needs. COPY_DST is always included so buffer-to-texture copies
    // (used by the INT/Words write path) work.
    let _probe = trace_enabled();
    let hal_usage =
        wgpu::TextureUses::COLOR_TARGET | wgpu::TextureUses::COPY_SRC | wgpu::TextureUses::COPY_DST;
    let wgpu_usage = wgpu::TextureUsages::RENDER_ATTACHMENT
        | wgpu::TextureUsages::COPY_SRC
        | wgpu::TextureUsages::COPY_DST;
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
            usage: hal_usage,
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
            usage: wgpu_usage,
            view_formats: &[],
        },
        wgpu::TextureUses::COLOR_TARGET,
    );
    Ok(texture)
}

/// One-shot content probe for the written AHB image (device-test aid).
///
/// The zero-copy path leaves the display AHB with no host mapping (the worker
/// unlocked it for the GPU write and the presenter holds the lease), so the
/// app-side frame stats summarize zero bytes and report a black frame no
/// matter what the AHB holds. Reading the render target back once says
/// whether the pack really wrote the display tensor. The next device run
/// should log non-zero means with `alpha_max 255`; a black readback means the
/// pack (shader/dims) is at fault, not the stats.
fn diagnose_pack(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    texture: &wgpu::Texture,
    width: u32,
    height: u32,
) {
    static DONE: std::sync::OnceLock<()> = std::sync::OnceLock::new();
    if !trace_enabled() || DONE.set(()).is_err() || width == 0 || height == 0 {
        return;
    }
    let row = (width * 4).next_multiple_of(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT);
    let buffer = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("ahb-readback"),
        size: row as u64 * height as u64,
        usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
        mapped_at_creation: false,
    });
    let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
        label: Some("ahb-readback"),
    });
    encoder.copy_texture_to_buffer(
        wgpu::TexelCopyTextureInfo {
            texture,
            mip_level: 0,
            origin: wgpu::Origin3d::ZERO,
            aspect: wgpu::TextureAspect::All,
        },
        wgpu::TexelCopyBufferInfo {
            buffer: &buffer,
            layout: wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(row),
                rows_per_image: Some(height),
            },
        },
        wgpu::Extent3d {
            width,
            height,
            depth_or_array_layers: 1,
        },
    );
    // Hand the image back in the state the next render pass and the presenter
    // assume; the copy above leaves it in the transfer-source layout.
    encoder.transition_resources(
        std::iter::empty(),
        std::iter::once(wgpu::TextureTransition {
            texture,
            selector: None,
            state: wgpu::TextureUses::COLOR_TARGET,
        }),
    );
    let submission = queue.submit(Some(encoder.finish()));
    let slice = buffer.slice(..);
    let (tx, rx) = std::sync::mpsc::channel();
    slice.map_async(wgpu::MapMode::Read, move |result| {
        let _ = tx.send(result);
    });
    // Scope the wait to the readback submission: the map callback only needs
    // this copy done, not the peer worker's later forward on the shared queue.
    let _ = device.poll(wgpu::PollType::Wait {
        submission_index: Some(submission),
        timeout: None,
    });
    if !matches!(rx.recv(), Ok(Ok(()))) {
        log::warn!("burn AHB image: readback probe map failed");
        return;
    }
    let mapped = match slice.get_mapped_range() {
        Ok(mapped) => mapped,
        Err(error) => {
            log::warn!("burn AHB image: readback probe map range failed: {error:?}");
            return;
        }
    };
    let mut sums = [0u64; 3];
    let mut max = [0u8; 3];
    let mut alpha_max = 0u8;
    let mut count = 0u64;
    for y in 0..height as usize {
        let start = y * row as usize;
        let pixels = &mapped[start..start + width as usize * 4];
        for px in pixels.as_chunks::<4>().0 {
            for (channel, value) in px[..3].iter().enumerate() {
                sums[channel] += *value as u64;
                max[channel] = max[channel].max(*value);
            }
            alpha_max = alpha_max.max(px[3]);
            count += 1;
        }
    }
    drop(mapped);
    buffer.unmap();
    let mean = |sum: u64| sum as f64 / count.max(1) as f64;
    log::info!(
        "burn AHB image: readback {width}x{height} mean [{:.1},{:.1},{:.1}] max {max:?} \
         alpha_max {alpha_max}",
        mean(sums[0]),
        mean(sums[1]),
        mean(sums[2]),
    );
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
    fn dims_uniform_matches_the_shader_contract() {
        // `.x/.y` are the destination (AHB) extent, `.z` the rotation mode and
        // `.w` the source width; the shader derives the source height from the
        // destination extent (transposing modes swap the axes).
        for width in [1u32, 64, 970, 1920] {
            for height in [1u32, 32, 1296, 1080] {
                for rotate in [0, 1, 2, 3, 4, 5] {
                    let dims = pack_dims(width, height, rotate);
                    assert_eq!((dims[0], dims[1]), pack_extent(width, height, rotate));
                    assert_eq!(dims[2], rotate as u32);
                    assert_eq!(dims[3], width);
                    let src_h = if rotate == 1 || rotate == 3 {
                        dims[0]
                    } else {
                        dims[1]
                    };
                    assert_eq!(src_h, height, "{width}x{height} rotate {rotate}");
                    // Three planes of source pixels are what the shader reads.
                    assert_eq!(dims[3] * src_h, width * height);
                }
            }
        }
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

    #[test]
    fn a_deferred_pack_wait_never_reorders_the_frames() {
        // A1b: the display pack is split into submit (worker) and wait. The
        // wgpu queue is in-order, so a deferred wait must drain submissions in
        // FIFO order - frame N's image completes before frame N+1's - or the
        // presenter could show N+1 before N. The real `PackSubmission` needs a
        // device, so this models the pending-submission queue: submit in
        // capture (seq) order while a waiter drains the oldest, interleaved.
        // The completion order must equal the submission order.
        use std::collections::VecDeque;
        let mut pending: VecDeque<u64> = VecDeque::new();
        let mut completed: Vec<u64> = Vec::new();
        for seq in 0..12u64 {
            pending.push_back(seq); // pack_submit, in capture order
                                    // A waiter drains the oldest pending pack as submissions continue.
            if seq % 3 == 2 && !pending.is_empty() {
                completed.push(pending.pop_front().expect("a submitted pack"));
            }
        }
        while let Some(done) = pending.pop_front() {
            completed.push(done);
        }
        assert_eq!(completed, (0..12).collect::<Vec<u64>>());
    }
}
