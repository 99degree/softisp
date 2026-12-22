//! Present Burn's display frame through a wgpu surface on the app window.
//!
//! The AHB route needs the Vulkan AHB extension enabled on the device (and
//! Path B needs buffer rotation). A surface avoids both: the presentation
//! engine owns the swapchain images and we render the frame straight into the
//! image it hands us, so the compositor reads what the GPU wrote.
//!
//! The surface is created where the `ANativeWindow` lives and is `Send +
//! Sync`, so the render runs on a dedicated presenter thread: `vkQueuePresentKHR`
//! has no timeout and can block forever, and a capture worker must never be
//! stuck behind it. The presenter owns its **own** wgpu device: wgpu holds the
//! device-wide command-index lock across the present, so sharing the inference
//! device froze the workers' next submits. The engine writes the frame into
//! the output AHB (its CPU window), the presenter imports that AHB on its own
//! device as a `VkImage` texture (the AHB is an `R8G8B8A8` image allocation,
//! see [`crate::ahb_output`]) and renders it into the swapchain image 1:1 (no
//! scaling; see [`layout`]), so the only data crossing the boundary is the AHB.

use std::ptr::NonNull;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::mpsc::{Receiver, SyncSender};
use std::sync::{Arc, Mutex, OnceLock};
use std::time::{Duration, Instant};

use wgpu::rwh::{AndroidDisplayHandle, AndroidNdkWindowHandle, RawDisplayHandle, RawWindowHandle};

use crate::ahb_output::{AhbAllocation, AhbLease, AhbView};

/// Log each swapchain stage once, when the trace marker exists.
///
/// The present path can block below wgpu (driver acquire/present, device
/// lock), where a poll timeout cannot help: the last logged stage names the
/// call that wedged. One-shot per stage, so a normal run costs one stat per
/// stage at most and stays silent without the marker.
fn trace(stage: usize, name: &str) {
    use std::sync::atomic::{AtomicU64, Ordering};
    static ON: OnceLock<bool> = OnceLock::new();
    if !*ON.get_or_init(|| std::path::Path::new("/sdcard/download/softisp-surface-trace").exists())
    {
        return;
    }
    static SEEN: AtomicU64 = AtomicU64::new(0);
    let bit = 1u64 << stage;
    if SEEN.fetch_or(bit, Ordering::Relaxed) & bit == 0 {
        log::info!("surface trace: {name}");
    }
}

/// Whether per-job present tracing is enabled: the marker file
/// `/sdcard/download/softisp-present-trace` must exist. Checked once and
/// cached, so a normal run pays no per-frame cost and no stat syscall per
/// frame.
static PRESENT_TRACE_ON: AtomicBool = AtomicBool::new(false);

fn present_trace_enabled() -> bool {
    if PRESENT_TRACE_ON.load(Ordering::Acquire) {
        return true;
    }
    let on = std::path::Path::new("/sdcard/download/softisp-present-trace").exists();
    PRESENT_TRACE_ON.store(on, Ordering::Release);
    on
}

/// Per-job present trace, gated by [`present_trace_enabled`].
///
/// Every logged line carries the job id (seq) and the window generation, plus
/// the ms elapsed since the job was received, so a device log can be grepped
/// for a stuck job and the last stage before the wedge. When the marker is
/// absent [`PresentTrace::new`] returns `None` and every stage is a no-op.
struct PresentTrace {
    job_id: u64,
    generation: u64,
    t0: Instant,
}

impl PresentTrace {
    fn new(job_id: u64, generation: u64) -> Option<Self> {
        if !present_trace_enabled() {
            return None;
        }
        Some(Self {
            job_id,
            generation,
            t0: Instant::now(),
        })
    }

    /// Log one stage of this job.
    fn stage(&self, name: &str) {
        log::info!(
            "present trace: job={} gen={} stage={} delta={}ms",
            self.job_id,
            self.generation,
            name,
            self.t0.elapsed().as_millis()
        );
    }

    /// Watchdog tick: if this job's AHB lease has been held longer than
    /// [`LEASE_WATCHDOG_THRESHOLD_MS`], log once per second with the job
    /// state (stage, generation, whether the job was stale/dropped).
    ///
    /// `held_ms` is the elapsed time since the lease was taken. A stale or
    /// dropped job never holds the lease, so it never reaches the threshold;
    /// the flag is kept for completeness and for calls from the stale-drop
    /// path in [`presenter_loop`].
    fn watchdog(&self, stage: &str, held_ms: u128, stale: bool) {
        if held_ms < LEASE_WATCHDOG_THRESHOLD_MS as u128 {
            return;
        }
        let now = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map_or(0, |d| d.as_nanos() as u64);
        let last = WATCHDOG_LAST_LOG.load(Ordering::Relaxed);
        if now.saturating_sub(last) < LEASE_WATCHDOG_LOG_INTERVAL_NS {
            return;
        }
        WATCHDOG_LAST_LOG.store(now, Ordering::Release);
        log::warn!(
            "present watchdog: lease held {}ms job={} gen={} stage={} stale={}",
            held_ms,
            self.job_id,
            self.generation,
            stage,
            stale
        );
    }
}

/// Log one traced stage when tracing is enabled; a no-op when it is not.
fn trace_stage(trace: Option<&PresentTrace>, name: &str) {
    if let Some(t) = trace {
        t.stage(name);
    }
}

/// Longest the AHB lease may be held before the watchdog reports the job.
const LEASE_WATCHDOG_THRESHOLD_MS: u64 = 500;

/// Longest the lease watchdog waits between two log lines for the same stuck
/// job (once per second).
const LEASE_WATCHDOG_LOG_INTERVAL_NS: u64 = 1_000_000_000;

/// Last time the lease watchdog logged (nanos since the epoch), for
/// once-per-second throttling.
static WATCHDOG_LAST_LOG: AtomicU64 = AtomicU64::new(0);

/// Bound every GPU wait on the present path.
///
/// The presenter device is private to this thread, but an acquire or a
/// configure can still sit in the driver, so no wait is unbounded. The timeout
/// keeps the presenter (and the swapchain) alive; it is logged once so a real
/// stall stays visible.
fn bounded_poll(device: &wgpu::Device) {
    static TIMEOUT_LOGGED: OnceLock<()> = OnceLock::new();
    trace(10, "poll begin");
    let result = device.poll(wgpu::PollType::Wait {
        submission_index: None,
        timeout: Some(Duration::from_millis(500)),
    });
    trace(11, "poll end");
    match result {
        Ok(_) => {}
        Err(wgpu::PollError::Timeout) => {
            if TIMEOUT_LOGGED.set(()).is_ok() {
                log::warn!(
                    "surface GPU poll timed out after 500ms; continuing with the next frame"
                );
            }
        }
        Err(error) => log::warn!("surface GPU poll failed: {error}"),
    }
}

/// Uniform: display size plus the 1:1 placement computed on the host.
#[repr(C)]
#[derive(Clone, Copy, Default, Debug)]
struct Dims {
    display: [u32; 2],
    rotate: u32,
    test: u32,
    scale: f32,
    off_x: f32,
    off_y: f32,
    /// `1` swaps the sampled R/B back to the CPU pack's BGRA byte order;
    /// `0` keeps native RGBA from the engine's image render pass.
    swizzle: u32,
}

/// Place the (possibly rotated) display frame in the surface at 1:1.
///
/// 1:1 contract: one display pixel maps to exactly one surface pixel
/// (`scale == 1.0`), so a screen capture can be compared directly against the
/// engine's output frame. The frame is centred when it is smaller than the
/// surface and centre-cropped when it is larger; offsets are whole pixels so
/// texel centres stay aligned. `rotate` 1 and 3 transpose the frame first, so
/// they swap the roles of the two axes.
fn layout(surface_w: f32, surface_h: f32, width: u32, height: u32, rotate: i32) -> Dims {
    let swapped = rotate == 1 || rotate == 3;
    let placed_w = if swapped { height } else { width };
    let placed_h = if swapped { width } else { height };
    Dims {
        display: [width, height],
        rotate: rotate.max(0) as u32,
        test: 0,
        scale: 1.0,
        off_x: ((surface_w - placed_w as f32) * 0.5).floor(),
        off_y: ((surface_h - placed_h as f32) * 0.5).floor(),
        swizzle: 0,
    }
}

const SHADER: &str = r#"
struct Dims {
    display: vec2<u32>,
    rotate: u32,
    test: u32,
    scale: f32,
    off_x: f32,
    off_y: f32,
    swizzle: u32,
};
@group(0) @binding(0) var src_tex: texture_2d<f32>;
@group(0) @binding(1) var src_samp: sampler;
@group(0) @binding(2) var<uniform> dims: Dims;

@vertex
fn vs(@builtin(vertex_index) index: u32) -> @builtin(position) vec4<f32> {
    // Fullscreen triangle.
    let x = f32(i32(index) - 1) * 2.0;
    let y = f32(i32(index & 1u)) * 4.0 - 1.0;
    return vec4<f32>(x, y, 0.0, 1.0);
}

/// Destination pixel centre (fx, fy) in the rotated frame -> source UV in the
/// imported AHB image. Same axis permutations as the packed-u32 path this
/// shader replaced: 1 and 3 transpose, 2/4/5 flip axes. The rotation is a
/// multiple of 90°, so sampling after the permutation equals sampling before
/// it; the linear sampler supplies the bilinear blend.
fn source_uv(fx: f32, fy: f32, w: u32, h: u32, rotate: u32) -> vec2<f32> {
    var sx = fx;
    var sy = fy;
    if (rotate == 1u) {
        // transpose then H-flip: dst(y,x) = src(H-1-x, y)
        sy = f32(h) - 1.0 - fx;
        sx = fy;
    } else if (rotate == 2u) {
        sx = f32(w) - 1.0 - fx;
        sy = f32(h) - 1.0 - fy;
    } else if (rotate == 3u) {
        // transpose then V-flip: dst(y,x) = src(x, W-1-y)
        sy = fx;
        sx = f32(w) - 1.0 - fy;
    } else if (rotate == 4u) {
        sx = f32(w) - 1.0 - fx;
        sy = fy;
    } else if (rotate == 5u) {
        sx = fx;
        sy = f32(h) - 1.0 - fy;
    }
    return vec2<f32>(sx + 0.5, sy + 0.5) / vec2<f32>(f32(w), f32(h));
}

@fragment
fn fs(@builtin(position) pos: vec4<f32>) -> @location(0) vec4<f32> {
    let black = vec4<f32>(0.0, 0.0, 0.0, 1.0);
    let w = dims.display.x;
    let h = dims.display.y;
    let swapped = dims.rotate == 1u || dims.rotate == 3u;
    let dst_w = select(w, h, swapped);
    let dst_h = select(h, w, swapped);
    let p = pos.xy - vec2<f32>(dims.off_x, dims.off_y);
    if (p.x < 0.0 || p.y < 0.0) {
        return black;
    }
    let dx = u32(p.x / dims.scale);
    let dy = u32(p.y / dims.scale);
    if (dx >= dst_w || dy >= dst_h) {
        return black;
    }
    if (dims.test == 1u) {
        // Proof pattern: red rises to the right, green downward. Any tiling,
        // wrong pitch or wrong orientation is visible immediately.
        return vec4<f32>(
            f32(dx) / f32(dst_w),
            f32(dy) / f32(dst_h),
            0.5,
            1.0,
        );
    }
    // 1:1 contract: one display pixel per surface pixel. `dx`/`dy` are the
    // destination pixel indices, which are also the source texel indices, so
    // sampling at their centres is an exact copy (the linear sampler returns
    // that texel). `source_uv` applies the rotation to the indices.
    let fx = clamp(f32(dx), 0.0, f32(dst_w) - 1.0);
    let fy = clamp(f32(dy), 0.0, f32(dst_h) - 1.0);
    let uv = source_uv(fx, fy, w, h, dims.rotate);
    let c = textureSample(src_tex, src_samp, uv);
    // The CPU display pack (OutputFormat::PackedRgb) stores little-endian
    // BGRA words - bytes B,G,R,A - while the AHB image format is
    // R8G8B8A8_UNORM - bytes R,G,B,A - so those frames arrive R/B-swapped and
    // are swapped back here. The engine's image render pass writes native
    // RGBA, so it sets no swizzle (the AHB-present fallback cannot swap either
    // way: SurfaceFlinger reads the AHB directly).
    let rgb = select(vec3<f32>(c.r, c.g, c.b), vec3<f32>(c.b, c.g, c.r), dims.swizzle == 1u);
    return vec4<f32>(clamp(rgb, vec3<f32>(0.0), vec3<f32>(1.0)), 1.0);
}
"#;

/// A configured swapchain plus the pass that copies the staged AHB into it.
///
/// The presenter owns its own wgpu device: `vkQueuePresentKHR` can block
/// forever on Android's BufferQueue and wgpu holds the device-wide command
/// index lock across it, so sharing the inference device froze the workers'
/// next submits. The AHB written by the inference device is the only thing
/// crossing the boundary.
pub(crate) struct SurfacePresenter {
    surface: wgpu::Surface<'static>,
    config: wgpu::SurfaceConfiguration,
    device: wgpu::Device,
    queue: wgpu::Queue,
    pipeline: wgpu::RenderPipeline,
    layout: wgpu::BindGroupLayout,
    dims: wgpu::Buffer,
    /// Linear/clamp sampler for the imported AHB image: the shader computes
    /// source UVs itself, the sampler only supplies the bilinear blend.
    sampler: wgpu::Sampler,
    /// AHB texture imports on this device, keyed by allocation id and the
    /// image extent the AHB was allocated with.
    imports: Vec<AhbImport>,
    /// Keeps the `ANativeWindow` alive while the surface exists: wgpu does not
    /// acquire a reference, and this presenter can outlive the activity's
    /// window reference (a wedged present). Declared last so the surface is
    /// destroyed before the window is released.
    _window: WindowRef,
}

/// One cached AHB texture import.
struct AhbImport {
    /// The `VkImage` and its imported `VkDeviceMemory`: declared first so they
    /// are destroyed before `allocation` can release the AHB they came from.
    texture: wgpu::Texture,
    allocation: Arc<AhbAllocation>,
    width: u32,
    height: u32,
    /// Whether the producer wrote native RGBA through a GPU image pass (and
    /// left the memory in `COLOR_ATTACHMENT_OPTIMAL`).
    rgba: bool,
}

/// An acquired `ANativeWindow` reference held for a surface's lifetime.
struct WindowRef(usize);

impl WindowRef {
    /// # Safety
    /// `window` must be a valid `ANativeWindow*` (or null).
    unsafe fn acquire(window: *mut std::ffi::c_void) -> Self {
        let window = window as *mut ndk_sys::ANativeWindow;
        if !window.is_null() {
            unsafe { ndk_sys::ANativeWindow_acquire(window) };
        }
        Self(window as usize)
    }
}

impl Drop for WindowRef {
    fn drop(&mut self) {
        let window = self.0 as *mut ndk_sys::ANativeWindow;
        if !window.is_null() {
            unsafe { ndk_sys::ANativeWindow_release(window) };
        }
    }
}

impl SurfacePresenter {
    /// Wrap `window` in a surface on a private wgpu device.
    pub(crate) fn new(window: *mut std::ffi::c_void) -> Result<Self, String> {
        let handle = NonNull::new(window).ok_or("null ANativeWindow")?;
        // Hold a reference for the whole construction: the activity may release
        // its own reference concurrently (terminate path), and every use of the
        // pointer below must still be valid. Released on any error return.
        let window_ref = unsafe { WindowRef::acquire(window) };
        let instance = wgpu::Instance::new(wgpu::InstanceDescriptor {
            backends: wgpu::Backends::VULKAN,
            ..wgpu::InstanceDescriptor::new_without_display_handle()
        });
        let raw_window_handle = RawWindowHandle::AndroidNdk(AndroidNdkWindowHandle::new(handle));
        let raw_display_handle = RawDisplayHandle::Android(AndroidDisplayHandle::new());
        trace(0, "create_surface begin");
        // SAFETY: `window_ref` above keeps the window alive for the surface's
        // lifetime.
        let surface = unsafe {
            instance.create_surface_unsafe(wgpu::SurfaceTargetUnsafe::RawHandle {
                raw_display_handle: Some(raw_display_handle),
                raw_window_handle,
            })
        }
        .map_err(|error| format!("create_surface: {error}"))?;
        trace(1, "create_surface end");

        trace(23, "request_adapter begin");
        let adapter = block_on(instance.request_adapter(&wgpu::RequestAdapterOptions {
            power_preference: wgpu::PowerPreference::HighPerformance,
            force_fallback_adapter: false,
            compatible_surface: Some(&surface),
            ..Default::default()
        }))
        .map_err(|error| format!("request_adapter: {error}"))?;
        trace(24, "request_adapter end");
        // One line naming the GPU the presenter device is on: the AHB import
        // only works when it is the same physical device as the inference one.
        static ADAPTER_LOGGED: OnceLock<()> = OnceLock::new();
        if ADAPTER_LOGGED.set(()).is_ok() {
            log::info!("surface presenter adapter: {:?}", adapter.get_info());
        }
        trace(25, "request_device begin");
        // SAFETY: the adapter is a live Vulkan adapter owned by this process.
        let (device, queue) = unsafe { crate::wgpu_ahb::create_device_with_ahb(&adapter)? };
        trace(26, "request_device end");

        trace(2, "get_capabilities begin");
        let capabilities = surface.get_capabilities(&adapter);
        trace(3, "get_capabilities end");
        // Prefer a non-sRGB format: the ISP output is already
        // display-encoded, and an sRGB target would encode it a second time.
        let format = capabilities
            .formats
            .iter()
            .copied()
            .find(|format| !format.is_srgb())
            .or_else(|| capabilities.formats.first().copied())
            .ok_or("surface has no supported format")?;
        // COPY_SRC lets an intent-armed capture read back the exact pixels
        // handed to the compositor; not every surface supports it.
        let mut usage = wgpu::TextureUsages::RENDER_ATTACHMENT;
        if capabilities.usages.contains(wgpu::TextureUsages::COPY_SRC) {
            usage |= wgpu::TextureUsages::COPY_SRC;
        }
        let config = wgpu::SurfaceConfiguration {
            usage,
            format,
            color_space: wgpu::SurfaceColorSpace::Auto,
            width: window_width(window),
            height: window_height(window),
            present_mode: capabilities.present_modes[0],
            desired_maximum_frame_latency: 2,
            alpha_mode: capabilities.alpha_modes[0],
            view_formats: Vec::new(),
        };
        trace(4, "configure (new) begin");
        configure_surface(&surface, &device, &config)?;
        trace(5, "configure (new) end");

        let module = device.create_shader_module(wgpu::ShaderModuleDescriptor {
            label: Some("surface-pack"),
            source: wgpu::ShaderSource::Wgsl(SHADER.into()),
        });
        let layout = device.create_bind_group_layout(&wgpu::BindGroupLayoutDescriptor {
            label: Some("surface-pack"),
            entries: &[
                wgpu::BindGroupLayoutEntry {
                    binding: 0,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Texture {
                        sample_type: wgpu::TextureSampleType::Float { filterable: true },
                        view_dimension: wgpu::TextureViewDimension::D2,
                        multisampled: false,
                    },
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 1,
                    visibility: wgpu::ShaderStages::FRAGMENT,
                    ty: wgpu::BindingType::Sampler(wgpu::SamplerBindingType::Filtering),
                    count: None,
                },
                wgpu::BindGroupLayoutEntry {
                    binding: 2,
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
            label: Some("surface-pack"),
            bind_group_layouts: &[Some(&layout)],
            immediate_size: 0,
        });
        let pipeline = device.create_render_pipeline(&wgpu::RenderPipelineDescriptor {
            label: Some("surface-pack"),
            layout: Some(&pipeline_layout),
            vertex: wgpu::VertexState {
                module: &module,
                entry_point: Some("vs"),
                compilation_options: Default::default(),
                buffers: &[],
            },
            primitive: wgpu::PrimitiveState::default(),
            depth_stencil: None,
            multisample: wgpu::MultisampleState::default(),
            fragment: Some(wgpu::FragmentState {
                module: &module,
                entry_point: Some("fs"),
                compilation_options: Default::default(),
                targets: &[Some(wgpu::ColorTargetState {
                    format,
                    blend: None,
                    write_mask: wgpu::ColorWrites::ALL,
                })],
            }),
            multiview_mask: None,
            cache: None,
        });
        let dims = device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("surface-pack-dims"),
            size: std::mem::size_of::<Dims>() as u64,
            usage: wgpu::BufferUsages::UNIFORM | wgpu::BufferUsages::COPY_DST,
            mapped_at_creation: false,
        });
        let sampler = device.create_sampler(&wgpu::SamplerDescriptor {
            label: Some("surface-pack-sampler"),
            address_mode_u: wgpu::AddressMode::ClampToEdge,
            address_mode_v: wgpu::AddressMode::ClampToEdge,
            mag_filter: wgpu::FilterMode::Linear,
            min_filter: wgpu::FilterMode::Linear,
            ..Default::default()
        });
        let presenter = Self {
            surface,
            config,
            device,
            queue,
            pipeline,
            layout,
            dims,
            sampler,
            imports: Vec::new(),
            _window: window_ref,
        };
        Ok(presenter)
    }

    /// (Re)configure the swapchain for the window size.
    pub(crate) fn resize(&mut self, width: u32, height: u32) {
        if width == 0 || height == 0 {
            return;
        }
        if self.config.width == width && self.config.height == height {
            return;
        }
        let mut config = self.config.clone();
        config.width = width;
        config.height = height;
        match configure_surface(&self.surface, &self.device, &config) {
            Ok(()) => self.config = config,
            Err(error) => log::warn!("surface resize failed: {error}"),
        }
    }

    /// Render the AHB image into the next swapchain image at 1:1 (centred;
    /// see [`layout`]).
    ///
    /// Returns `Ok(false)` when the surface is not ready (timeout, occluded,
    /// outdated); the caller keeps the previous frame. The worker's AHB slot is
    /// released before `present`, so a wedged `vkQueuePresentKHR` cannot hold
    /// the staging buffer (or the worker) hostage.
    fn present(
        &mut self,
        present_trace: Option<&PresentTrace>,
        view: &AhbView,
        lease: AhbLease,
        frame: PresentFrame,
    ) -> Result<bool, String> {
        let PresentFrame {
            width,
            height,
            rotate,
            generation,
            rgba,
        } = frame;
        let mut lease = PresentLease::new(lease);
        // The presenter now owns the AHB slot's lease; it is released below
        // (explicitly before `queue.present`, and by `PresentLease::Drop` on
        // every early return).
        let lease_t0 = Instant::now();
        trace_stage(present_trace, "lease_taken");
        if let Some(t) = present_trace {
            t.watchdog("lease_taken", lease_t0.elapsed().as_millis(), false);
        }
        if width == 0 || height == 0 {
            return Err("empty display frame".into());
        }
        // Freeze mode: only the elected worker presents; the rest report the
        // frame as presented so the caller drops it instead of falling back to
        // another presenter that would overwrite the frozen image.
        if crate::debug_capture::freeze_armed() && !crate::debug_capture::claim_present() {
            return Ok(true);
        }
        let size = width as u64 * height as u64 * 4;
        let src = self.import(view, rgba)?;
        trace_stage(present_trace, "import");
        if let Some(t) = present_trace {
            t.watchdog("import", lease_t0.elapsed().as_millis(), false);
        }
        // The imported image has the AHB's allocated extent; the frame must
        // fit inside it (the engine writes the final geometry there).
        let capacity = view.capacity() as u64;
        if size > capacity {
            return Err(format!(
                "staged AHB {capacity}B does not hold {width}x{height} pixels"
            ));
        }

        let mut dims = layout(
            self.config.width as f32,
            self.config.height as f32,
            width,
            height,
            rotate,
        );
        dims.test = u32::from(test_requested());
        dims.swizzle = u32::from(!rgba);
        trace(8, "write dims begin");
        self.queue.write_buffer(&self.dims, 0, as_bytes(&dims));
        trace(9, "write dims end");

        if dims.test == 1 {
            static VERIFIED: std::sync::OnceLock<()> = std::sync::OnceLock::new();
            if VERIFIED.set(()).is_ok() {
                self.verify_layouts(dims, &src);
            }
        }

        // One-shot brackets: the swapchain acquire can block in the driver,
        // and without these the log cannot tell it apart from the encode.
        static ACQUIRE_LOGGED: std::sync::OnceLock<()> = std::sync::OnceLock::new();
        if ACQUIRE_LOGGED.set(()).is_ok() {
            log::info!("surface pack: acquiring swapchain image");
        }
        let texture = match self.surface.get_current_texture() {
            wgpu::CurrentSurfaceTexture::Success(texture)
            | wgpu::CurrentSurfaceTexture::Suboptimal(texture) => texture,
            wgpu::CurrentSurfaceTexture::Outdated | wgpu::CurrentSurfaceTexture::Lost => {
                if configure_surface(&self.surface, &self.device, &self.config).is_err() {
                    crate::debug_capture::release_present();
                    return Ok(false);
                }
                match self.surface.get_current_texture() {
                    wgpu::CurrentSurfaceTexture::Success(texture)
                    | wgpu::CurrentSurfaceTexture::Suboptimal(texture) => texture,
                    _ => {
                        crate::debug_capture::release_present();
                        return Ok(false);
                    }
                }
            }
            wgpu::CurrentSurfaceTexture::Timeout | wgpu::CurrentSurfaceTexture::Occluded => {
                crate::debug_capture::release_present();
                return Ok(false);
            }
            status => {
                crate::debug_capture::release_present();
                return Err(format!("surface not ready: {status:?}"));
            }
        };
        static ACQUIRED_LOGGED: std::sync::OnceLock<()> = std::sync::OnceLock::new();
        if ACQUIRED_LOGGED.set(()).is_ok() {
            log::info!("surface pack: swapchain image acquired");
        }
        // With a swapchain image in hand, dump the AHB image and read the
        // presented pixels back: both then describe a frame that really is
        // shown. The marker-file dump stays one-shot.
        let capture = crate::debug_capture::take();
        if capture {
            dump_source(
                &self.device,
                &self.queue,
                &src,
                width,
                height,
                crate::debug_capture::DISPLAY_PATH,
            );
        } else if dump_requested()
            && !std::path::Path::new("/sdcard/download/burn_display_tensor.bin").exists()
        {
            dump_source(
                &self.device,
                &self.queue,
                &src,
                width,
                height,
                "/sdcard/download/burn_display_tensor.bin",
            );
        }
        let view = texture
            .texture
            .create_view(&wgpu::TextureViewDescriptor::default());
        // The imported AHB image is sampled through its own view; the swapchain
        // view stays the render target. Both live until after the submit below.
        let src_view = src.create_view(&wgpu::TextureViewDescriptor::default());
        let bind_group = self.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("surface-pack"),
            layout: &self.layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&src_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(&self.sampler),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: self.dims.as_entire_binding(),
                },
            ],
        });
        // Readback target for the presented pixels, kept alive until after the
        // poll below. `padded` is the row pitch the copy requires.
        let capture_target = if capture {
            if self.config.usage.contains(wgpu::TextureUsages::COPY_SRC) {
                let padded =
                    (self.config.width * 4).next_multiple_of(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT);
                Some((
                    self.device.create_buffer(&wgpu::BufferDescriptor {
                        label: Some("surface-capture"),
                        size: padded as u64 * self.config.height as u64,
                        usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
                        mapped_at_creation: false,
                    }),
                    padded,
                ))
            } else {
                log::warn!("surface capture unavailable: the swapchain lacks COPY_SRC");
                None
            }
        } else {
            None
        };
        let mut encoder = self
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("surface-pack"),
            });
        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("surface-pack"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &view,
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations {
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
        if let Some((buffer, padded)) = capture_target.as_ref() {
            encoder.copy_texture_to_buffer(
                wgpu::TexelCopyTextureInfo {
                    texture: &texture.texture,
                    mip_level: 0,
                    origin: wgpu::Origin3d::ZERO,
                    aspect: wgpu::TextureAspect::All,
                },
                wgpu::TexelCopyBufferInfo {
                    buffer,
                    layout: wgpu::TexelCopyBufferLayout {
                        offset: 0,
                        bytes_per_row: Some(*padded),
                        rows_per_image: Some(self.config.height),
                    },
                },
                wgpu::Extent3d {
                    width: self.config.width,
                    height: self.config.height,
                    depth_or_array_layers: 1,
                },
            );
        }
        // Hand the imported image back in the state the engine's next render
        // pass assumes (COLOR_TARGET), so the two devices stay agreed on the
        // layout of the shared memory instead of this one leaving it sampled.
        if rgba {
            encoder.transition_resources(
                std::iter::empty(),
                std::iter::once(wgpu::TextureTransition {
                    texture: &src,
                    selector: None,
                    state: wgpu::TextureUses::COLOR_TARGET,
                }),
            );
        }
        trace(15, "submit begin");
        // Capture the submission index so we can wait for *this* render pass
        // only (submission_index: Some) instead of the whole device
        // (submission_index: None). Waiting for the whole device pulls in
        // in-flight present/display-engine work and on mobile Vulkan can take
        // 30-200 ms even though the AHB is zero-copy imported as a texture —
        // there is no CPU copy. Waiting for just our submission should be
        // ~0 ms once the GPU has finished the one-draw blit.
        let submission_index = self.queue.submit(Some(encoder.finish()));
        trace(16, "submit end");
        trace_stage(present_trace, "submit");
        if let Some(t) = present_trace {
            t.watchdog("submit", lease_t0.elapsed().as_millis(), false);
        }
        // The AHB was written on the inference device and the worker already
        // waited for that pack. Wait for this device's copy before releasing
        // the slot: afterwards the AHB may be overwritten without tearing the
        // surface image. `present` below can block forever, so it runs after
        // the release.
        trace(27, "copy wait begin");
        let copy_t0 = std::time::Instant::now();
        if !wait_for_copy(&self.device, submission_index) {
            // The copy may still be reading the AHB and the device may be
            // wedged: retire the surface path instead of racing the next pack.
            // Only for the current window: a stale job must not kill the next
            // window's fresh surface path.
            if job_is_current(generation, WINDOW_GENERATION.load(Ordering::Acquire)) {
                FAILED.store(true, Ordering::Release);
            }
        }
        trace(28, "copy wait end");
        trace_stage(present_trace, "copy_wait");
        if let Some(t) = present_trace {
            t.watchdog("copy_wait", lease_t0.elapsed().as_millis(), false);
        }
        lease.release();
        trace_stage(present_trace, "lease_released");
        log::debug!(
            "surface pack: copy waited {} ms",
            copy_t0.elapsed().as_millis()
        );
        trace_stage(present_trace, "present_begin");
        trace(17, "present begin");
        self.queue.present(texture);
        // The swapchain now feeds the window's buffer queue: ANativeWindow
        // lock/dequeue by any other presenter becomes invalid, so the preview
        // must stop presenting through the AHB/CPU paths. Guarded by the
        // window generation: a job that outlived its window must not claim
        // the next window's buffer queue.
        if job_is_current(generation, WINDOW_GENERATION.load(Ordering::Acquire)) {
            WINDOW_OWNED.store(true, Ordering::Release);
        }
        trace(18, "present end");
        trace_stage(present_trace, "present_end");
        if let Some((buffer, padded)) = capture_target {
            write_surface_capture(
                &self.device,
                &buffer,
                padded,
                self.config.width,
                self.config.height,
            );
        }
        Ok(true)
    }

    /// Import the view's AHB as a texture on this device, cached per
    /// allocation id, image extent and producer layout.
    ///
    /// The cache entry owns a reference to the allocation: the imported
    /// `VkDeviceMemory` is only valid while the `AHardwareBuffer` it came from
    /// is alive, even if the worker's slot is dropped meanwhile. `rgba` is part
    /// of the key because it decides the tracked initial layout: a texture
    /// imported as `COLOR_TARGET` must not be reused for a CPU-written frame
    /// (or the reverse).
    fn import(&mut self, view: &AhbView, rgba: bool) -> Result<wgpu::Texture, String> {
        let allocation = view.allocation();
        let width = view.image_width();
        let height = view.image_height();
        if let Some(entry) = self.imports.iter().find(|entry| {
            entry.allocation.id() == allocation.id()
                && entry.width == width
                && entry.height == height
                && entry.rgba == rgba
        }) {
            return Ok(entry.texture.clone());
        }
        // A GPU-written AHB was left in COLOR_ATTACHMENT_OPTIMAL by the
        // engine's render pass; a CPU-written one has no tracked layout, so
        // the first use may discard it.
        let initial_state = if rgba {
            wgpu::TextureUses::COLOR_TARGET
        } else {
            wgpu::TextureUses::UNINITIALIZED
        };
        // SAFETY: `allocation` is kept alive by this import entry (and by the
        // caller's view) for as long as the texture exists.
        trace(29, "AHB import begin");
        let texture = unsafe {
            crate::wgpu_ahb::import_ahb_texture(
                &self.device,
                allocation.ahb(),
                width,
                height,
                wgpu::TextureFormat::Rgba8Unorm,
                initial_state,
            )
        }?;
        trace(30, "AHB import end");
        // Two workers each keep one slot for the session; a handful of entries
        // covers a pipeline rebuild without growing without bound.
        if self.imports.len() >= 4 {
            self.imports.remove(0);
        }
        self.imports.push(AhbImport {
            texture: texture.clone(),
            allocation,
            width,
            height,
            rgba,
        });
        Ok(texture)
    }

    /// Verify the mapping for the live geometry and for uneven aspect ratios.
    ///
    /// The device window only exercises one geometry, and its aspect happens
    /// to produce a margin. A frame taller than the window (or a rotation
    /// that transposes it) must be cropped instead, so the same GPU check runs
    /// for synthetic display sizes as well: the proof pattern depends only on
    /// the placement transform, never on the source tensor, so the real
    /// imported image stays bound for every case.
    fn verify_layouts(&self, live: Dims, src: &wgpu::Texture) {
        let surface_w = self.config.width as f32;
        let surface_h = self.config.height as f32;
        let mut cases = vec![("live", live)];
        for (label, display_w, display_h, rotate) in [
            ("pillar-tall", 500u32, 2000u32, 0i32),
            ("letter-wide", 2000, 500, 0),
            ("square", 1000, 1000, 0),
            ("pillar-rotated", 500, 2000, 1),
        ] {
            let mut case = layout(surface_w, surface_h, display_w, display_h, rotate);
            case.test = 1;
            cases.push((label, case));
        }
        let mut failures = 0;
        for (label, case) in cases {
            match self.verify(&case, src) {
                Ok(()) => log::info!("surface mapping verify [{label}]: PASS"),
                Err(error) => {
                    failures += 1;
                    log::warn!("surface mapping verify [{label}]: FAIL ({error})");
                }
            }
        }
        // Restore the live transform: the present pass that follows reads it.
        self.queue.write_buffer(&self.dims, 0, as_bytes(&live));
        if failures == 0 {
            log::info!("surface mapping verify: PASS");
        } else {
            log::warn!("surface mapping verify: {failures} case(s) FAILED");
        }
    }

    /// Render the proof pattern offscreen and check sampled pixels against the
    /// expected coordinate gradient, so the mapping is verified in the log
    /// without a screenshot.
    fn verify(&self, dims: &Dims, src: &wgpu::Texture) -> Result<(), String> {
        let width = self.config.width;
        let height = self.config.height;
        let format = self.config.format;
        let bytes_per_pixel = 4u32;
        let padded = (width * bytes_per_pixel).next_multiple_of(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT);
        // The shader reads the transform from the uniform, not from this
        // argument, so the case being verified has to be uploaded before the
        // pass below is submitted.
        self.queue.write_buffer(&self.dims, 0, as_bytes(dims));
        let texture = self.device.create_texture(&wgpu::TextureDescriptor {
            label: Some("surface-verify"),
            size: wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
            mip_level_count: 1,
            sample_count: 1,
            dimension: wgpu::TextureDimension::D2,
            format,
            usage: wgpu::TextureUsages::RENDER_ATTACHMENT | wgpu::TextureUsages::COPY_SRC,
            view_formats: &[],
        });
        let view = texture.create_view(&wgpu::TextureViewDescriptor::default());
        let readback = self.device.create_buffer(&wgpu::BufferDescriptor {
            label: Some("surface-verify"),
            size: padded as u64 * height as u64,
            usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
            mapped_at_creation: false,
        });
        // The proof pattern never samples the source, but the bind group must
        // still be valid: bind the imported AHB image and the sampler.
        let src_view = src.create_view(&wgpu::TextureViewDescriptor::default());
        let bind_group = self.device.create_bind_group(&wgpu::BindGroupDescriptor {
            label: Some("surface-verify"),
            layout: &self.layout,
            entries: &[
                wgpu::BindGroupEntry {
                    binding: 0,
                    resource: wgpu::BindingResource::TextureView(&src_view),
                },
                wgpu::BindGroupEntry {
                    binding: 1,
                    resource: wgpu::BindingResource::Sampler(&self.sampler),
                },
                wgpu::BindGroupEntry {
                    binding: 2,
                    resource: self.dims.as_entire_binding(),
                },
            ],
        });
        let mut encoder = self
            .device
            .create_command_encoder(&wgpu::CommandEncoderDescriptor {
                label: Some("surface-verify"),
            });
        {
            let mut pass = encoder.begin_render_pass(&wgpu::RenderPassDescriptor {
                label: Some("surface-verify"),
                color_attachments: &[Some(wgpu::RenderPassColorAttachment {
                    view: &view,
                    depth_slice: None,
                    resolve_target: None,
                    ops: wgpu::Operations {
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
        encoder.copy_texture_to_buffer(
            wgpu::TexelCopyTextureInfo {
                texture: &texture,
                mip_level: 0,
                origin: wgpu::Origin3d::ZERO,
                aspect: wgpu::TextureAspect::All,
            },
            wgpu::TexelCopyBufferInfo {
                buffer: &readback,
                layout: wgpu::TexelCopyBufferLayout {
                    offset: 0,
                    bytes_per_row: Some(padded),
                    rows_per_image: Some(height),
                },
            },
            wgpu::Extent3d {
                width,
                height,
                depth_or_array_layers: 1,
            },
        );
        self.queue.submit(Some(encoder.finish()));

        let slice = readback.slice(..);
        let (tx, rx) = std::sync::mpsc::channel();
        slice.map_async(wgpu::MapMode::Read, move |result| {
            let _ = tx.send(result);
        });
        bounded_poll(&self.device);
        rx.recv_timeout(Duration::from_secs(5))
            .map_err(|_| "map readback timed out".to_string())?
            .map_err(|error| format!("map readback: {error:?}"))?;
        let data = slice
            .get_mapped_range()
            .map_err(|error| format!("mapped range: {error}"))?;

        let swapped = dims.rotate == 1 || dims.rotate == 3;
        let dst_w = if swapped {
            dims.display[1]
        } else {
            dims.display[0]
        };
        let dst_h = if swapped {
            dims.display[0]
        } else {
            dims.display[1]
        };
        let bgra = matches!(
            format,
            wgpu::TextureFormat::Bgra8Unorm | wgpu::TextureFormat::Bgra8UnormSrgb
        );
        let mut failures = 0;
        for &(fx, fy) in &[(0.25f32, 0.25f32), (0.5, 0.5), (0.75, 0.75)] {
            let dx = (dst_w as f32 * fx) as u32;
            let dy = (dst_h as f32 * fy) as u32;
            let px_f = dims.off_x + (dx as f32 + 0.5) * dims.scale;
            let py_f = dims.off_y + (dy as f32 + 0.5) * dims.scale;
            if px_f < 0.0 || py_f < 0.0 || px_f >= width as f32 || py_f >= height as f32 {
                // A 1:1 frame larger than the surface is centre-cropped, so
                // this sample's pixel centre is simply not visible.
                continue;
            }
            let px = px_f as u32;
            let py = py_f as u32;
            let index = (py * padded + px * bytes_per_pixel) as usize;
            let (r, g, b) = if bgra {
                (data[index + 2], data[index + 1], data[index])
            } else {
                (data[index], data[index + 1], data[index + 2])
            };
            let expected = (dx as f32 / dst_w as f32, dy as f32 / dst_h as f32, 0.5f32);
            let actual = (r as f32 / 255.0, g as f32 / 255.0, b as f32 / 255.0);
            let error = (actual.0 - expected.0)
                .abs()
                .max((actual.1 - expected.1).abs())
                .max((actual.2 - expected.2).abs());
            log::info!(
                "surface verify ({dx},{dy}): got {actual:?} expected {expected:?} err {error:.3}"
            );
            if error > 0.02 {
                failures += 1;
            }
        }
        drop(data);
        readback.unmap();
        if failures > 0 {
            Err(format!("{failures} sample(s) off"))
        } else {
            Ok(())
        }
    }
}

/// Whether the surface presentation path is enabled.
///
/// It is the default: the AHB path re-presents one buffer per worker, and the
/// compositor only latches the first one, so the preview froze on its first
/// frame. An explicit `0`/`off` in the flag still selects the AHB path.
pub(crate) fn enabled() -> bool {
    // A marker can only turn a `Flag` on, but this path needs an off switch
    // too: touch this file to fall back to the AHB output path.
    if std::path::Path::new("/sdcard/download/softisp-burn-surface-off").exists() {
        return false;
    }
    match crate::runtime_config::BURN_SURFACE.value() {
        Some(value) => cam_isp::runtime_config::Flag::is_enabled(Some(&value)),
        None => true,
    }
}

/// Whether a frame may use the surface path right now.
///
/// A presenter that never finishes keeps this false for the rest of the
/// window, and a presenter that failed (import, validation) retires it too;
/// either way the AHB present path takes over without touching the camera
/// pipeline, and the next window starts with both latches reset.
pub(crate) fn ready() -> bool {
    enabled() && !FAILED.load(Ordering::Acquire) && IN_FLIGHT.is_free()
}

/// Whether the presenter thread owns a job (possibly a wedged one).
///
/// The worker uses this to decide whether it may take its staging AHB with the
/// usual blocking wait: with a job outstanding the slot may be held below
/// wgpu, so it must use a bounded wait instead.
pub(crate) fn in_flight() -> bool {
    !IN_FLIGHT.is_free()
}

/// Per-frame geometry + format policy for one synchronous
/// [`SurfacePresenter::present`] call.
///
/// The async sibling [`PresentJob`] carries these fields plus the queue id;
/// the presenter thread bundles them here once the job is dequeued, which
/// keeps `present`'s arity within the lint threshold.
struct PresentFrame {
    width: u32,
    height: u32,
    rotate: i32,
    generation: u64,
    /// The engine wrote native RGBA through a GPU image pass (no R/B swap
    /// and a `COLOR_TARGET` initial layout on the import); `false` = the
    /// shader swizzles BGRA.
    rgba: bool,
}

/// A packed AHB handed to the presenter thread.
struct PresentJob {
    /// Unique id: only the job that owns `IN_FLIGHT` may clear it.
    id: u64,
    /// Window generation the job was submitted for. A job whose generation
    /// is no longer current is dropped without importing its AHB.
    generation: u64,
    view: AhbView,
    lease: AhbLease,
    width: u32,
    height: u32,
    rotate: i32,
    /// The engine wrote native RGBA through a GPU image pass (no R/B swap
    /// and a `COLOR_TARGET` initial layout on the import).
    rgba: bool,
}

/// Commands the presenter thread consumes.
enum PresentCommand {
    Frame(PresentJob),
    /// Drop the `SurfacePresenter` (surface, swapchain, AHB import cache) and
    /// reset the window-scoped state to the current generation. The ack tells
    /// the terminate path the presenter is parked; it is bounded-waited,
    /// since a presenter wedged in `vkQueuePresentKHR` never acks.
    Shutdown {
        ack: SyncSender<()>,
    },
}

/// One-shot owner token: `0` is free, anything else is the owner's id.
///
/// A holder clears it with a compare-exchange, so a stale owner can never
/// clear a newer owner's token.
struct OwnerToken(AtomicU64);

impl OwnerToken {
    const fn new() -> Self {
        Self(AtomicU64::new(0))
    }

    fn claim(&self, token: u64) -> bool {
        self.0
            .compare_exchange(0, token, Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
    }

    fn clear(&self, token: u64) -> bool {
        self.0
            .compare_exchange(token, 0, Ordering::AcqRel, Ordering::Acquire)
            .is_ok()
    }

    fn get(&self) -> u64 {
        self.0.load(Ordering::Acquire)
    }

    fn is_free(&self) -> bool {
        self.get() == 0
    }
}

/// Source of unique job ids (never 0, the "free" sentinel).
static NEXT_JOB_ID: AtomicU64 = AtomicU64::new(1);

/// Set while the presenter thread owns a job, holding that job's id. A
/// `vkQueuePresentKHR` has no timeout (Android's BufferQueue can stop
/// draining), so the presenter may never finish; the token then stays set and
/// the surface path is retired for this window. Cleared only by the job that
/// owns it, so a late completion cannot free a newer job's token.
static IN_FLIGHT: OwnerToken = OwnerToken::new();

/// Window generation, bumped when the window is terminated. Jobs from an
/// older generation are dropped and the presenter's window-scoped state is
/// reset under the new one.
static WINDOW_GENERATION: AtomicU64 = AtomicU64::new(0);

/// Whether a job belongs to the current window.
fn job_is_current(job_generation: u64, window_generation: u64) -> bool {
    job_generation == window_generation
}

/// Set once the swapchain has presented: the window's buffer queue then
/// belongs to it, and any other presenter on the same window would fail.
/// Window-scoped: [`on_window_terminated`] resets it.
static WINDOW_OWNED: AtomicBool = AtomicBool::new(false);

/// Whether the swapchain owns the window (it has presented at least once).
///
/// Used by [`crate::present::window_owned_by_surface`] to keep the CPU/AHB
/// present paths off the window once the swapchain owns it. Kept with an allow
/// because C3 deletes `wgpu_present` wholesale; removing it here would
/// pre-empt C3's file deletion.
#[allow(dead_code)]
pub(crate) fn owns_window() -> bool {
    WINDOW_OWNED.load(Ordering::Acquire)
}

/// Whether the surface path has failed for the current window and is retired.
///
/// A failed presenter never presents again, so the AHB layer may be re-shown
/// once the swapchain is retired instead of being hidden forever
/// (audit defects #6/#7).
pub(crate) fn failed() -> bool {
    FAILED.load(Ordering::Acquire)
}

/// Set once the presenter failed for a non-transient reason (AHB import,
/// device loss, validation). Window-scoped: [`on_window_terminated`] resets
/// it so the next window gets a fresh surface path instead of inheriting a
/// process-wide failure latch.
static FAILED: AtomicBool = AtomicBool::new(false);

/// Channel to the presenter thread, created on the first job. The thread is
/// kept for the process lifetime but holds no window resources between
/// windows: [`on_window_terminated`] parks it.
static PRESENTER_TX: OnceLock<SyncSender<PresentCommand>> = OnceLock::new();

/// A presenter built at startup for `(window generation, window pointer)`,
/// adopted by the presenter thread for a matching job.
static PREWARMED: Mutex<Option<(u64, usize, SurfacePresenter)>> = Mutex::new(None);

/// Create and configure the surface on its own device before any inference.
///
/// The presenter no longer shares the inference device, so configuring it is
/// safe at any time; doing it at startup keeps the first frame from paying the
/// swapchain setup. The presenter thread adopts it for the same window.
pub(crate) fn prewarm() {
    if !enabled() {
        return;
    }
    let window = cam_isp::native_window();
    if window.is_null() {
        return;
    }
    let started = std::time::Instant::now();
    match SurfacePresenter::new(window) {
        Ok(presenter) => {
            if let Ok(mut slot) = PREWARMED.lock() {
                *slot = Some((
                    WINDOW_GENERATION.load(Ordering::Acquire),
                    window as usize,
                    presenter,
                ));
            }
            // The surface owns the window from configuration on, not from
            // the first presented job: the CPU blit must not lock it in
            // between (ANativeWindow_lock then fails EINVAL).
            WINDOW_OWNED.store(true, Ordering::Release);
            log::info!("surface prewarmed in {} ms", started.elapsed().as_millis());
        }
        Err(error) => log::warn!("surface prewarm failed: {error}"),
    }
}

/// Park the surface presenter for a window that is going away.
///
/// Called from the activity's terminate path *before* the window reference is
/// released, after the pipeline workers have been joined. It drops the
/// prewarmed presenter, asks the presenter thread to drop its
/// `SurfacePresenter` (surface, swapchain and AHB import cache) and resets the
/// window-scoped state under a new generation: stale jobs are dropped instead
/// of importing a freed AHB, and the next window starts clean (the
/// `WINDOW_OWNED`/`FAILED` latches used to stay forever).
///
/// The wait is bounded: a presenter wedged in `vkQueuePresentKHR` never acks
/// and the window must still be released. The presenter holds its own
/// `ANativeWindow` reference in that case, so the window outlives the surface
/// even when the handshake times out.
pub(crate) fn on_window_terminated() {
    let generation = WINDOW_GENERATION.fetch_add(1, Ordering::AcqRel) + 1;
    WINDOW_OWNED.store(false, Ordering::Release);
    FAILED.store(false, Ordering::Release);
    if let Ok(mut slot) = PREWARMED.lock() {
        *slot = None;
    }
    if let Some(tx) = PRESENTER_TX.get() {
        let (ack_tx, ack_rx) = std::sync::mpsc::sync_channel(0);
        if tx
            .try_send(PresentCommand::Shutdown { ack: ack_tx })
            .is_ok()
        {
            match ack_rx.recv_timeout(Duration::from_millis(250)) {
                Ok(()) => log::info!("surface presenter parked for window generation {generation}"),
                Err(_) => log::warn!(
                    "surface presenter did not park within 250 ms; it keeps its own window \
                     reference until the pending present returns"
                ),
            }
        }
        // Channel full: a job is queued. The presenter notices the generation
        // mismatch when it processes it and parks itself then; waiting here
        // could block the terminate path behind a wedged present.
    }
    // The old window's jobs are gone (the workers were joined). The presenter
    // clears only its own token, so a late completion cannot clobber a job
    // submitted for the next window.
    let in_flight = IN_FLIGHT.get();
    if in_flight != 0 {
        IN_FLIGHT.clear(in_flight);
    }
}

/// Hand a packed AHB to the presenter thread.
///
/// Returns whether the job was accepted. On `true` the presenter owns the
/// AHB slot and releases it once its copy into the swapchain image is done
/// (or when it fails), so a wedged present cannot hold the worker's slot. On
/// `false` the lease has already been released here. `width`/`height` are the
/// final (already rotated) frame geometry, `rotate` is 0 unless the source
/// is still unrotated, and `rgba` says the AHB holds native RGBA written by a
/// GPU image pass.
pub(crate) fn submit(
    view: AhbView,
    lease: AhbLease,
    width: u32,
    height: u32,
    rotate: i32,
    rgba: bool,
) -> bool {
    if !ready() {
        lease.release();
        return false;
    }
    let id = NEXT_JOB_ID.fetch_add(1, Ordering::Relaxed);
    if !IN_FLIGHT.claim(id) {
        lease.release();
        return false;
    }
    let tx = PRESENTER_TX.get_or_init(|| {
        let (tx, rx) = std::sync::mpsc::sync_channel(1);
        std::thread::Builder::new()
            .name("isp-present".into())
            .spawn(move || presenter_loop(rx))
            .expect("spawn the presenter thread");
        tx
    });
    let job = PresentJob {
        id,
        generation: WINDOW_GENERATION.load(Ordering::Acquire),
        view,
        lease,
        width,
        height,
        rotate,
        rgba,
    };
    if let Err(error) = tx.try_send(PresentCommand::Frame(job)) {
        // The channel is full (or dead): the job never reaches the presenter,
        // so the AHB slot must be released here.
        let job = match error {
            std::sync::mpsc::TrySendError::Full(PresentCommand::Frame(job))
            | std::sync::mpsc::TrySendError::Disconnected(PresentCommand::Frame(job)) => job,
            _ => unreachable!("only frames are sent on the presenter channel"),
        };
        job.lease.release();
        // Only this job's token: a newer job may already own the flag.
        IN_FLIGHT.clear(job.id);
        return false;
    }
    true
}

/// State owned by the presenter thread. Keeping it on one thread means no
/// mutex ever sits between a worker and the swapchain.
struct PresentState {
    presenter: Option<SurfacePresenter>,
    /// The window the presenter was built from. A recreated window has a
    /// different pointer, and the old surface must not be used.
    window: usize,
    failed: bool,
    /// Window generation this state belongs to.
    generation: u64,
}

impl PresentState {
    /// Drop everything tied to the old window and start over.
    fn reset(&mut self, generation: u64) {
        // The import cache goes with the presenter: each entry drops its
        // texture (freeing the VkDeviceMemory) before its AHB allocation.
        self.presenter = None;
        self.window = 0;
        self.failed = false;
        self.generation = generation;
    }
}

/// Take the prewarmed presenter when it was built for `window` in the current
/// generation; a presenter built for a destroyed window is dropped instead of
/// being used against stale window state.
fn take_prewarmed(window: usize, generation: u64) -> Option<SurfacePresenter> {
    let mut slot = PREWARMED.lock().ok()?;
    let matches = slot
        .as_ref()
        .is_some_and(|(prewarmed_generation, prewarmed_window, _)| {
            *prewarmed_generation == generation && *prewarmed_window == window
        });
    if matches {
        slot.take().map(|(_, _, presenter)| presenter)
    } else {
        // A presenter for another (destroyed) window is dead weight.
        *slot = None;
        None
    }
}

fn presenter_loop(rx: Receiver<PresentCommand>) {
    let mut state = PresentState {
        presenter: None,
        window: 0,
        failed: false,
        generation: WINDOW_GENERATION.load(Ordering::Acquire),
    };
    while let Ok(command) = rx.recv() {
        match command {
            PresentCommand::Frame(job) => {
                let job_id = job.id;
                let job_trace = PresentTrace::new(job_id, job.generation);
                trace_stage(job_trace.as_ref(), "received");
                trace(19, "presenter job start");
                if !job_is_current(job.generation, WINDOW_GENERATION.load(Ordering::Acquire)) {
                    log::debug!(
                        "surface present: dropping stale job {job_id} (window generation {} is gone)",
                        job.generation
                    );
                    job.lease.release();
                } else {
                    if state.generation != job.generation {
                        state.reset(job.generation);
                    }
                    if let Err(error) = present_job(&mut state, job_trace.as_ref(), job) {
                        log::warn!("surface present failed: {error}");
                        // A stale job's failure must not retire the next
                        // window's fresh surface path.
                        if state.generation == WINDOW_GENERATION.load(Ordering::Acquire) {
                            FAILED.store(true, Ordering::Release);
                        }
                    }
                }
                trace(22, "presenter job end");
                // Released only after the job finished. If `present` wedged,
                // this is never reached and the surface path stays retired -
                // on its own device, so inference keeps submitting. Only the
                // owner may clear the token.
                IN_FLIGHT.clear(job_id);
                // A Shutdown may have been skipped because the channel was
                // full: park now that the job is done.
                let current = WINDOW_GENERATION.load(Ordering::Acquire);
                if state.generation != current {
                    state.reset(current);
                }
            }
            PresentCommand::Shutdown { ack } => {
                // Always park against the *current* generation: a queued
                // shutdown from an older one must not move the state back.
                state.reset(WINDOW_GENERATION.load(Ordering::Acquire));
                let _ = ack.send(());
            }
        }
    }
}

fn present_job(
    state: &mut PresentState,
    present_trace: Option<&PresentTrace>,
    job: PresentJob,
) -> Result<bool, String> {
    let PresentJob {
        view,
        lease,
        width,
        height,
        rotate,
        rgba,
        generation,
        id: _,
    } = job;
    let window = cam_isp::native_window();
    if window.is_null() {
        // The activity has no window (yet, or any more): never touch a
        // surface built from a dead one.
        lease.release();
        return Ok(false);
    }
    if state.window != window as usize {
        state.presenter = None;
        state.window = window as usize;
        state.failed = false;
    }
    if state.failed {
        lease.release();
        return Ok(false);
    }
    if state.presenter.is_none() {
        state.presenter = take_prewarmed(window as usize, generation);
    }
    if state.presenter.is_none() {
        match SurfacePresenter::new(window) {
            Ok(presenter) => state.presenter = Some(presenter),
            Err(error) => {
                log::warn!("Burn surface presentation unavailable: {error}");
                state.failed = true;
                if job_is_current(generation, WINDOW_GENERATION.load(Ordering::Acquire)) {
                    FAILED.store(true, Ordering::Release);
                }
                lease.release();
                return Ok(false);
            }
        }
    }
    let presenter = state.presenter.as_mut().expect("presenter set above");
    // Configure the swapchain at the window's real extent, not the ISP
    // output size: the shader letterboxes the (possibly rotated) frame into
    // it. Using the frame size here stretched non-matching aspect ratios.
    trace(20, "resize begin");
    presenter.resize(window_width(window), window_height(window));
    trace(21, "resize end");
    {
        // One line with the geometry the shader works from.
        static LOGGED: OnceLock<()> = OnceLock::new();
        if LOGGED.set(()).is_ok() {
            log::info!(
                "surface pack: format {:?}, window {}x{}, display {}x{}, rotate {}, test {}, copy_src {}",
                presenter.config.format,
                presenter.config.width,
                presenter.config.height,
                width,
                height,
                rotate,
                u32::from(test_requested()),
                presenter
                    .config
                    .usage
                    .contains(wgpu::TextureUsages::COPY_SRC)
            );
        }
    }
    presenter.present(
        present_trace,
        &view,
        lease,
        PresentFrame {
            width,
            height,
            rotate,
            generation,
            rgba,
        },
    )
}

/// Whether the coordinate proof pattern is requested.
fn test_requested() -> bool {
    std::env::var_os("SOFTISP_BURN_SURFACE_TEST").is_some()
        || std::path::Path::new("/sdcard/download/softisp-burn-surface-test").exists()
}

/// Configure the surface and retry if a concurrent submission races it.
///
/// wgpu raises a validation panic when the device is not idle; the presenter
/// device is private, but a previous acquire/configure can still be in flight,
/// so the configure is retried under a caught panic.
fn configure_surface(
    surface: &wgpu::Surface<'_>,
    device: &wgpu::Device,
    config: &wgpu::SurfaceConfiguration,
) -> Result<(), String> {
    for attempt in 0..5 {
        trace(12, "configure: poll begin");
        bounded_poll(device);
        trace(13, "configure: poll end");
        let result = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            surface.configure(device, config);
        }));
        trace(14, "configure: configure end");
        if result.is_ok() {
            return Ok(());
        }
        log::debug!("surface configure raced with a GPU submission (attempt {attempt})");
    }
    Err("surface configure kept racing with GPU submissions".into())
}

/// Whether a one-shot display tensor dump is requested.
fn dump_requested() -> bool {
    std::env::var_os("SOFTISP_BURN_SURFACE_DUMP").is_some()
        || std::path::Path::new("/sdcard/download/softisp-burn-surface-dump").exists()
}

/// Copy the AHB image to host memory and write it to `path` for offline
/// analysis. The copy reads the raw texel bytes, so the file holds exactly the
/// bytes the engine wrote into the AHB (one packed word per pixel) — the same
/// layout the buffer import used to dump. Rows are de-padded from the copy's
/// row pitch, which wgpu requires to be 256-byte aligned.
fn dump_source(
    device: &wgpu::Device,
    queue: &wgpu::Queue,
    src: &wgpu::Texture,
    width: u32,
    height: u32,
    path: &str,
) {
    let size = width as u64 * height as u64 * 4;
    let padded = (width * 4).next_multiple_of(wgpu::COPY_BYTES_PER_ROW_ALIGNMENT);
    let staging = device.create_buffer(&wgpu::BufferDescriptor {
        label: Some("surface-dump"),
        size: padded as u64 * height as u64,
        usage: wgpu::BufferUsages::COPY_DST | wgpu::BufferUsages::MAP_READ,
        mapped_at_creation: false,
    });
    let mut encoder = device.create_command_encoder(&wgpu::CommandEncoderDescriptor {
        label: Some("surface-dump"),
    });
    encoder.copy_texture_to_buffer(
        wgpu::TexelCopyTextureInfo {
            texture: src,
            mip_level: 0,
            origin: wgpu::Origin3d::ZERO,
            aspect: wgpu::TextureAspect::All,
        },
        wgpu::TexelCopyBufferInfo {
            buffer: &staging,
            layout: wgpu::TexelCopyBufferLayout {
                offset: 0,
                bytes_per_row: Some(padded),
                rows_per_image: Some(height),
            },
        },
        wgpu::Extent3d {
            width,
            height,
            depth_or_array_layers: 1,
        },
    );
    queue.submit(Some(encoder.finish()));
    let slice = staging.slice(..);
    let (tx, rx) = std::sync::mpsc::channel();
    slice.map_async(wgpu::MapMode::Read, move |result| {
        let _ = tx.send(result);
    });
    bounded_poll(device);
    if rx
        .recv_timeout(Duration::from_secs(5))
        .ok()
        .and_then(|result| result.ok())
        .is_some()
    {
        if let Ok(data) = slice.get_mapped_range() {
            let row = width as usize * 4;
            let mut out = Vec::with_capacity(size as usize);
            for y in 0..height as usize {
                let start = y * padded as usize;
                out.extend_from_slice(&data[start..start + row]);
            }
            match std::fs::write(path, &out) {
                Ok(()) => log::info!("dumped AHB image {width}x{height} ({size}B) to {path}"),
                Err(error) => log::warn!("AHB image dump failed: {error}"),
            }
            drop(data);
        }
    }
    staging.unmap();
}

/// Write the presented surface pixels to [`crate::debug_capture::SURFACE_PATH`].
///
/// Layout: `SSPC`, width u32 LE, height u32 LE, then width*height RGBA bytes.
/// Rows are de-padded from the copy's row pitch. `scripts/screen_vs_dump.py`
/// reads this file directly.
fn write_surface_capture(
    device: &wgpu::Device,
    buffer: &wgpu::Buffer,
    padded: u32,
    width: u32,
    height: u32,
) {
    let slice = buffer.slice(..);
    let (tx, rx) = std::sync::mpsc::channel();
    slice.map_async(wgpu::MapMode::Read, move |result| {
        let _ = tx.send(result);
    });
    // The map request itself is processed by a poll: the copy already
    // completed, but the callback is only delivered on the next device tick.
    bounded_poll(device);
    if rx
        .recv_timeout(Duration::from_secs(5))
        .ok()
        .and_then(|result| result.ok())
        .is_none()
    {
        log::warn!("surface capture map failed");
        buffer.unmap();
        return;
    }
    if let Ok(view) = slice.get_mapped_range() {
        let row = width as usize * 4;
        let mut out = Vec::with_capacity(12 + row * height as usize);
        out.extend_from_slice(b"SSPC");
        out.extend_from_slice(&width.to_le_bytes());
        out.extend_from_slice(&height.to_le_bytes());
        for y in 0..height as usize {
            let start = y * padded as usize;
            out.extend_from_slice(&view[start..start + row]);
        }
        match std::fs::write(crate::debug_capture::SURFACE_PATH, &out) {
            Ok(()) => log::info!(
                "captured presented surface {width}x{height} to {}",
                crate::debug_capture::SURFACE_PATH
            ),
            Err(error) => log::warn!("surface capture write failed: {error}"),
        }
        drop(view);
    }
    buffer.unmap();
}

fn window_width(window: *mut std::ffi::c_void) -> u32 {
    let width = unsafe { ndk_sys::ANativeWindow_getWidth(window as *mut ndk_sys::ANativeWindow) };
    width.max(1) as u32
}

fn window_height(window: *mut std::ffi::c_void) -> u32 {
    let height = unsafe { ndk_sys::ANativeWindow_getHeight(window as *mut ndk_sys::ANativeWindow) };
    height.max(1) as u32
}

fn as_bytes(dims: &Dims) -> &[u8] {
    // SAFETY: `Dims` is `repr(C)` and plain old data.
    unsafe {
        std::slice::from_raw_parts(
            (dims as *const Dims).cast::<u8>(),
            std::mem::size_of::<Dims>(),
        )
    }
}

/// Drive a wgpu future to completion on the current thread.
///
/// wgpu 30's adapter request is async, but the presenter thread has no
/// executor and this is the only future it ever runs.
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

/// Wait (bounded) for this device's copy into the swapchain image.
///
/// The device is private to the presenter, so there is no inference
/// Wait for the GPU to finish the render pass that sampled the imported AHB
/// texture, so the AHB slot can be released without tearing. Waits for the
/// *specific* submission (not the whole device): on mobile Vulkan, waiting for
/// the whole device (`submission_index: None`) pulls in in-flight
/// present/display-engine work and takes 30-200 ms even though the AHB is
/// zero-copy imported as a texture — there is no CPU copy. Waiting for just
/// our submission should be ~0 ms once the GPU has finished the one-draw blit.
///
/// Returns `true` when the submission completed before the timeout, `false` on
/// timeout or error (the AHB is released either way to keep the worker alive).
fn wait_for_copy(device: &wgpu::Device, submission_index: wgpu::SubmissionIndex) -> bool {
    match device.poll(wgpu::PollType::Wait {
        submission_index: Some(submission_index),
        timeout: Some(Duration::from_millis(500)),
    }) {
        Ok(_) => true,
        Err(wgpu::PollError::Timeout) => {
            log::warn!("surface copy poll timed out; releasing the AHB anyway (frame may tear)");
            false
        }
        Err(error) => {
            log::warn!("surface copy poll failed: {error}");
            false
        }
    }
}

/// Releases the worker's staging AHB lease on drop, unless already released.
///
/// The presenter releases it explicitly as soon as its copy finished, before
/// `present` (which can block forever); the drop is the safety net for every
/// early return.
struct PresentLease(Option<AhbLease>);

impl PresentLease {
    fn new(lease: AhbLease) -> Self {
        Self(Some(lease))
    }

    fn release(&mut self) {
        if let Some(lease) = self.0.take() {
            lease.release();
        }
    }
}

impl Drop for PresentLease {
    fn drop(&mut self) {
        self.release();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn block_on_drives_a_ready_future() {
        assert_eq!(block_on(async { 42u32 }), 42);
    }

    #[test]
    fn layout_presents_one_to_one_and_centred() {
        // 1:1 contract: the frame keeps its pixel size whatever the window
        // size, so a screen capture compares directly with the output frame.
        // A 600x800 frame in a 1080x2400 window is centred, not scaled.
        let dims = layout(1080.0, 2400.0, 600, 800, 0);
        assert_eq!(dims.scale, 1.0);
        assert_eq!((dims.off_x, dims.off_y), (240.0, 800.0));
        assert_eq!(dims.display, [600, 800]);
    }

    #[test]
    fn layout_crops_a_frame_larger_than_the_window() {
        // Still 1:1: a frame bigger than the window is centre-cropped, never
        // squeezed into it.
        let dims = layout(1080.0, 2400.0, 1600, 1200, 0);
        assert_eq!(dims.scale, 1.0);
        assert_eq!((dims.off_x, dims.off_y), (-260.0, 600.0));
    }

    #[test]
    fn layout_transposes_before_centring_on_rotation() {
        // Rotate mode 1/3 swaps the placed extent, so the centring offsets
        // follow the rotated frame, not the stored one.
        let dims = layout(1080.0, 2400.0, 800, 600, 1);
        assert_eq!(dims.scale, 1.0);
        assert_eq!((dims.off_x, dims.off_y), (240.0, 800.0));
    }

    #[test]
    fn layout_offsets_stay_on_whole_pixels() {
        // Texel centres only line up when the centring offset is integral;
        // an odd size difference would otherwise land the sample between
        // two texels and blend them.
        for (surface, frame) in [
            ((1001.0f32, 1001.0f32), (600u32, 800u32)),
            ((1080.0, 2400.0), (601, 401)),
        ] {
            let dims = layout(surface.0, surface.1, frame.0, frame.1, 0);
            assert_eq!(dims.off_x.fract(), 0.0, "{dims:?}");
            assert_eq!(dims.off_y.fract(), 0.0, "{dims:?}");
        }
    }

    #[test]
    fn a_job_from_a_terminated_window_generation_is_stale() {
        assert!(job_is_current(4, 4));
        assert!(!job_is_current(3, 4), "a job from the old window");
        assert!(!job_is_current(4, 5), "a job from a future window");
    }

    #[test]
    fn only_the_in_flight_owner_clears_the_token() {
        let token = OwnerToken::new();
        assert!(token.is_free());
        assert!(token.claim(11));
        assert!(!token.claim(12), "one presenter job at a time");
        assert!(!token.clear(12), "a stale job cannot clear a newer token");
        assert_eq!(token.get(), 11);
        assert!(token.clear(11));
        assert!(token.is_free());
        assert!(token.claim(12));
        assert!(token.clear(12));
    }

    #[test]
    fn present_trace_is_disabled_without_the_marker_file() {
        // The trace marker is absent in the test environment, so a new trace
        // is None and every stage is a no-op.
        assert!(PresentTrace::new(1, 1).is_none());
    }

    #[test]
    fn present_trace_stage_and_watchdog_exercise_their_branches() {
        let trace = PresentTrace {
            job_id: 5,
            generation: 2,
            t0: Instant::now(),
        };
        trace.stage("received");
        trace.stage("lease_taken");
        // Below the threshold: the below-threshold early return is exercised.
        trace.watchdog("submit", LEASE_WATCHDOG_THRESHOLD_MS as u128 - 1, false);
        // At and above the threshold: the above-threshold branch is exercised
        // (the logger is off in tests, so no line is emitted and no panic).
        trace.watchdog("copy_wait", LEASE_WATCHDOG_THRESHOLD_MS as u128, false);
        trace.watchdog(
            "present_begin",
            LEASE_WATCHDOG_THRESHOLD_MS as u128 + 1,
            false,
        );
        // A stale job reports its flag without reaching the threshold itself.
        trace.watchdog("lease_taken", LEASE_WATCHDOG_THRESHOLD_MS as u128 + 1, true);
    }
}
