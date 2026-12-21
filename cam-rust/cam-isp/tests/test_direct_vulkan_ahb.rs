#![cfg(all(feature = "direct_vulkan", target_os = "android"))]
//! On-device proof of the standalone Vulkan AHB/VkBuffer path.
//!
//! The first two cases use BLOB AHBs, which are opaque byte containers holding
//! little-endian RAW16 words and packed BGRA words. The direct engine imports
//! both once, reuses the imported buffers on a second dispatch, waits on a
//! Vulkan fence, and leaves non-black pixels in the output AHB.
//!
//! The tail of the file builds both engines from the same FUSED chain and
//! checks the direct ISP against `CpuEngine` (flat field: tight per-pixel
//! tolerance; smooth frame: documented statistics tolerance) and EE against
//! itself with the stage disabled.
//!
//! ```text
//! LD_LIBRARY_PATH=$PWD/cam-rust/lib/aarch64-v8a \
//!   cargo test -p cam-isp --test test_direct_vulkan_ahb --features direct_vulkan \
//!   -- --ignored --nocapture --test-threads=1
//! ```

use cam_isp::cpu::CpuEngine;
use cam_isp::direct_vulkan::DirectVulkanEngine;
use cam_isp::direct_vulkan_sys::DirectVulkanContext;
use cam_isp::engine::{IspEngine, ProcessParams};
use cam_isp::pipeline::IspBlock;
use cam_isp::profile::PipelineProfile;
use cam_isp::warp::generate_identity_grid;
use cam_types::{AhbBinding, AhbFenceTokens, ToneParams};
use std::ffi::c_void;
use std::os::raw::{c_int, c_uint};
use std::ptr::null_mut;
use std::slice;

const W: u32 = 16;
const H: u32 = 16;
const FORMAT_BLOB: c_uint = 0x21;
const FORMAT_RAW16: c_uint = 0x20;
const FORMAT_RGBA8888: c_uint = 1;
const USAGE_CPU_RW: u64 = 3 | (3 << 4);
const USAGE_CPU_READ: u64 = 1;
const USAGE_CPU_READ_WRITE: u64 = 1 | (1 << 2);
const USAGE_GPU_DATA_BUFFER: u64 = 1 << 24;
const USAGE_GPU_SAMPLED_IMAGE: u64 = 1 << 8;
const USAGE_GPU_FRAMEBUFFER: u64 = 1 << 9;

#[repr(C)]
#[derive(Default, Clone, Copy)]
struct AhbDesc {
    width: u32,
    height: u32,
    layers: u32,
    format: u32,
    usage: u64,
    stride: u32,
    rfu0: u32,
    rfu1: u64,
}

#[link(name = "android")]
extern "C" {
    fn AHardwareBuffer_allocate(desc: *const AhbDesc, out: *mut *mut c_void) -> c_int;
    fn AHardwareBuffer_describe(buffer: *const c_void, out: *mut AhbDesc);
    fn AHardwareBuffer_release(buffer: *mut c_void);
    fn AHardwareBuffer_lock(
        buffer: *mut c_void,
        usage: u64,
        fence: i32,
        rect: *const c_void,
        out: *mut *mut c_void,
    ) -> c_int;
    fn AHardwareBuffer_unlock(buffer: *mut c_void, fence: *mut i32) -> c_int;
}

struct TestAhb(*mut c_void);

impl TestAhb {
    fn allocate(bytes: usize) -> Self {
        Self::allocate_buffer(
            bytes as u32,
            1,
            FORMAT_BLOB,
            USAGE_CPU_RW | USAGE_GPU_DATA_BUFFER,
        )
    }

    fn allocate_buffer(width: u32, height: u32, format: c_uint, usage: u64) -> Self {
        let mut ptr = null_mut();
        let rc = unsafe {
            AHardwareBuffer_allocate(
                &AhbDesc {
                    width,
                    height,
                    layers: 1,
                    format,
                    usage,
                    ..Default::default()
                },
                &mut ptr,
            )
        };
        assert_eq!(rc, 0, "AHardwareBuffer_allocate failed");
        assert!(!ptr.is_null());
        Self(ptr)
    }

    fn describe(&self) -> AhbDesc {
        let mut desc = AhbDesc::default();
        unsafe { AHardwareBuffer_describe(self.0, &mut desc) };
        desc
    }

    /// Bytes of a `width`×`height` plane as the direct engine sizes it: rows
    /// padded to the gralloc stride.
    fn plane_len(&self, width: u32, height: u32) -> usize {
        self.describe().stride.max(width) as usize * height as usize * 2
    }

    /// Copy row-major `samples` into a RAW16 AHB, following its row stride.
    fn fill_raw16(&self, width: u32, height: u32, samples: &[u16]) {
        let stride = self.describe().stride.max(width) as usize;
        let ptr = self.map(USAGE_CPU_READ_WRITE);
        for y in 0..height as usize {
            let row = unsafe {
                slice::from_raw_parts_mut(ptr.add(y * stride * 2) as *mut u16, width as usize)
            };
            row.copy_from_slice(&samples[y * width as usize..(y + 1) * width as usize]);
        }
        self.unmap();
    }

    /// Tightly packed RGBA8888 bytes of an image AHB, following its stride.
    fn read_rgba(&self, width: u32, height: u32) -> Vec<u8> {
        let stride = self.describe().stride.max(width) as usize;
        let ptr = self.map(USAGE_CPU_READ);
        let mut out = Vec::with_capacity((width * height * 4) as usize);
        for y in 0..height as usize {
            let row =
                unsafe { slice::from_raw_parts(ptr.add(y * stride * 4), (width * 4) as usize) };
            out.extend_from_slice(row);
        }
        self.unmap();
        out
    }

    fn map(&self, usage: u64) -> *mut u8 {
        let mut ptr = null_mut();
        let rc = unsafe { AHardwareBuffer_lock(self.0, usage, -1, null_mut(), &mut ptr) };
        assert_eq!(rc, 0, "AHardwareBuffer_lock failed");
        assert!(!ptr.is_null());
        ptr as *mut u8
    }

    fn unmap(&self) {
        let rc = unsafe { AHardwareBuffer_unlock(self.0, null_mut()) };
        assert_eq!(rc, 0, "AHardwareBuffer_unlock failed");
    }
}

impl Drop for TestAhb {
    fn drop(&mut self) {
        unsafe { AHardwareBuffer_release(self.0) };
    }
}

#[test]
#[ignore = "requires an Android device with Vulkan dma_buf import support"]
fn raw16_words_to_bgra_ahb_via_dma_buf_import() {
    let pixels = (W as usize) * (H as usize);
    let input = TestAhb::allocate(pixels * 2);
    let output = TestAhb::allocate(pixels * 4);

    let input_ptr = input.map(USAGE_CPU_RW);
    let samples = unsafe { slice::from_raw_parts_mut(input_ptr as *mut u16, pixels) };
    for (index, value) in samples.iter_mut().enumerate() {
        *value = (index % 1024) as u16;
    }
    input.unmap();

    let ctx =
        DirectVulkanContext::new().expect("direct Vulkan context should be created on device");
    if !ctx.supports_dma_buf() {
        // The driver does not expose VK_EXT_external_memory_dma_buf (or its
        // fd-properties/requirements pieces): this import path is out of
        // reach here, so nothing about it can be exercised.
        log::info!("skipping dma_buf import test: driver does not expose the extension");
        return;
    }
    ctx.run_fd(input.0, pixels * 2, output.0, pixels * 4, W, H, 0)
        .expect("AHB->AHB dma_buf Vulkan run should succeed");

    let output_ptr = output.map(USAGE_CPU_READ);
    let words = unsafe { slice::from_raw_parts(output_ptr as *const u32, pixels) };
    assert!(
        words.iter().any(|word| *word != 0 && *word != 0xff000000),
        "output must contain non-black BGRA pixels"
    );
    output.unmap();
}

#[test]
#[ignore = "requires an Android device that imports AHardwareBuffer as Vulkan memory"]
fn raw16_words_to_bgra_ahb_via_vulkan_buffer() {
    let pixels = (W as usize) * (H as usize);
    let input = TestAhb::allocate(pixels * 2);
    let output = TestAhb::allocate(pixels * 4);

    let input_ptr = input.map(USAGE_CPU_RW);
    let samples = unsafe { slice::from_raw_parts_mut(input_ptr as *mut u16, pixels) };
    for (index, value) in samples.iter_mut().enumerate() {
        *value = (index % 1024) as u16;
    }
    input.unmap();

    let ctx =
        DirectVulkanContext::new().expect("direct Vulkan context should be created on device");
    let run = ctx.run_ahb(input.0, pixels * 2, output.0, pixels * 4, W, H, 0);
    if !ctx.ahb_import_supported() {
        // The guarded driver probe refused the import: the entry point
        // crashes on drivers where `vkGetAndroidHardwareBufferPropertiesANDROID`
        // is broken. The engine must refuse it loudly instead of taking the
        // process down.
        let error = run.expect_err("AHB import must be refused while the driver probe fails");
        assert!(
            error.contains("AHB import is off"),
            "unexpected refusal: {error}"
        );
        return;
    }
    run.expect("AHB->AHB Vulkan run should succeed");
    ctx.run_ahb(input.0, pixels * 2, output.0, pixels * 4, W, H, 0)
        .expect("a cached AHB import must survive a second run");

    let output_ptr = output.map(USAGE_CPU_READ);
    let words = unsafe { slice::from_raw_parts(output_ptr as *const u32, pixels) };
    assert!(
        words.iter().any(|word| *word != 0 && *word != 0xff000000),
        "output must contain non-black BGRA pixels"
    );
    assert_eq!(words[0] & 0xff, 0);
    output.unmap();
}

// ── CPU parity harness ───────────────────────────────────────────────
//
// Direct Vulkan writes into an AHardwareBuffer, so these cases are device
// tests like the ones above. Each one feeds a synthetic RAW16 frame through
// `CpuEngine` and `DirectVulkanEngine` built from the same FUSED chain and
// compares the BGRA output.

const PARITY_W: u32 = 64;
const PARITY_H: u32 = 48;
const PARITY_SENSOR_MAX: f32 = 1023.0;

/// The chain a profile hands an engine: head plus the rest, aux blocks
/// appended (the same shape `PipelineManager` builds).
fn parity_chain(
    profile: PipelineProfile,
    w: u32,
    h: u32,
) -> (Box<dyn IspBlock>, Vec<Box<dyn IspBlock>>) {
    let mut blocks = profile.build_blocks(w, h, 0);
    let mut rest: Vec<Box<dyn IspBlock>> = blocks.split_off(1);
    rest.extend(profile.build_aux_blocks(h as i64, w as i64));
    let head = blocks.remove(0);
    (head, rest)
}

fn identity_ccm() -> [f32; 9] {
    [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
}

/// Tone settings the two engines agree on by construction: both apply
/// `pow(x, 1/2.2)`, and contrast 1 / brightness 0 make the pivot order
/// irrelevant. Saturation stays 1.1 because the shader treats 1.0 as "unset"
/// and falls back to the controller's 1.1.
fn parity_tone() -> ToneParams {
    ToneParams {
        contrast: 1.0,
        brightness: 0.0,
        gamma: 2.2,
        saturation: 1.1,
        sharpness: 0.0,
        ..Default::default()
    }
}

fn parity_params<'a>(
    raw: &'a [u8],
    warp: &'a [f32],
    lsc: &'a [f32],
    tone: ToneParams,
    w: u32,
    h: u32,
) -> ProcessParams<'a> {
    let mut p = ProcessParams::new(w, h, raw);
    p.target_width = w;
    p.target_height = h;
    p.sensor_max = PARITY_SENSOR_MAX;
    p.bayer_pattern = 0;
    p.blc_values = Some([0.0; 4]);
    p.bayer_gains = Some([1.0; 4]);
    p.awb_gains = Some([1.0; 3]);
    p.ccm_matrix = Some(identity_ccm());
    p.lsc_gains = Some(lsc);
    p.warp_grid = Some(warp);
    // analog_gain > 0 makes the CPU engine derive its AE gain from the frame
    // mean; the frames below are built around the 18% target so that gain is
    // 1.0, the exposure the direct engine reads from its controller.
    p.analog_gain = 1.0;
    p.tone_params = tone;
    p
}

fn raw_bytes(samples: &[u16]) -> Vec<u8> {
    samples.iter().flat_map(|s| s.to_le_bytes()).collect()
}

/// 18% grey field.
fn flat_samples() -> Vec<u16> {
    vec![(0.18 * PARITY_SENSOR_MAX).round() as u16; (PARITY_W * PARITY_H) as usize]
}

/// Smooth radial falloff, shifted so the mean is the 18% AE target.
fn radial_samples() -> Vec<u16> {
    let mut values = Vec::with_capacity((PARITY_W * PARITY_H) as usize);
    for y in 0..PARITY_H {
        for x in 0..PARITY_W {
            let dx = (x as f32 - PARITY_W as f32 / 2.0) / (PARITY_W as f32 / 2.0);
            let dy = (y as f32 - PARITY_H as f32 / 2.0) / (PARITY_H as f32 / 2.0);
            let r = (dx * dx + dy * dy).sqrt().min(1.0);
            values.push(0.18 + 0.12 * (r * std::f32::consts::PI).cos());
        }
    }
    let mean = values.iter().sum::<f32>() / values.len() as f32;
    values
        .iter()
        .map(|v| (((v + (0.18 - mean)) * PARITY_SENSOR_MAX) as u16).clamp(1, 1022))
        .collect()
}

/// Half-frame step edge at mid tones, so EE overshoot stays inside [0, 1].
fn step_samples() -> Vec<u16> {
    let mut values = Vec::with_capacity((PARITY_W * PARITY_H) as usize);
    for _y in 0..PARITY_H {
        for x in 0..PARITY_W {
            let v = if x < PARITY_W / 2 { 0.15 } else { 0.45 };
            values.push((v * PARITY_SENSOR_MAX) as u16);
        }
    }
    values
}

/// Difference statistics between the CPU engine's BGRA bytes and the direct
/// engine's RGBA bytes, in 8-bit levels. The direct image shader writes
/// `vec4(r, g, b, 1)`, the CPU display writes `[B, G, R, A]`.
#[derive(Debug)]
struct ParityDiff {
    mean: f32,
    p99: i32,
    max: i32,
    /// Largest per-channel mean difference over any 8×8 region.
    worst_region: f32,
}

/// Direct RGBA channel → CPU BGRA channel.
const DIRECT_TO_CPU: [usize; 3] = [2, 1, 0];

fn parity_diff(cpu: &[u8], direct: &[u8], w: u32, h: u32) -> ParityDiff {
    let mut diffs = Vec::with_capacity((w * h * 3) as usize);
    let mut max = 0i32;
    for i in 0..(w * h) as usize {
        for c in 0..3usize {
            let delta = (direct[i * 4 + c] as i32 - cpu[i * 4 + DIRECT_TO_CPU[c]] as i32).abs();
            max = max.max(delta);
            diffs.push(delta);
        }
    }
    diffs.sort_unstable();
    let mean = diffs.iter().sum::<i32>() as f32 / diffs.len() as f32;
    let p99 = diffs[(diffs.len() * 99 / 100).min(diffs.len() - 1)];

    let region = 8u32;
    let mut worst_region = 0.0f32;
    for ry in (0..h).step_by(region as usize) {
        for rx in (0..w).step_by(region as usize) {
            let rows = (h - ry).min(region);
            let cols = (w - rx).min(region);
            let count = (rows * cols) as f32;
            for c in 0..3usize {
                let mut cpu_sum = 0i64;
                let mut direct_sum = 0i64;
                for y in ry..ry + rows {
                    for x in rx..rx + cols {
                        let i = (y * w + x) as usize;
                        cpu_sum += cpu[i * 4 + DIRECT_TO_CPU[c]] as i64;
                        direct_sum += direct[i * 4 + c] as i64;
                    }
                }
                worst_region = worst_region.max((cpu_sum - direct_sum).abs() as f32 / count);
            }
        }
    }
    ParityDiff {
        mean,
        p99,
        max,
        worst_region,
    }
}

/// Sum over rows of the strongest horizontal green gradient. EE sharpens the
/// edge so this grows; the box demosaic alone leaves a multi-pixel ramp.
fn edge_energy(rgba: &[u8], w: u32, h: u32) -> u64 {
    let mut total = 0u64;
    for y in 0..h {
        let mut best = 0u64;
        for x in 1..w {
            let a = rgba[((y * w + x) * 4 + 1) as usize] as i64;
            let b = rgba[((y * w + x - 1) * 4 + 1) as usize] as i64;
            best = best.max((a - b).unsigned_abs());
        }
        total += best;
    }
    total
}

/// Run one frame, skipping the test when the device cannot import the camera
/// AHB as a sampled image. The engine logs the AHB properties and the formats
/// it tried; a driver that offers no importable view format is a capability
/// gap, not a test failure (same shape as the existing probe tests).
fn process_or_skip(dv: &DirectVulkanEngine, p: &ProcessParams<'_>) -> bool {
    match dv.process(p) {
        Ok(_) => true,
        Err(err) => {
            let text = format!("{err:?}");
            if text.contains("AHB input image unavailable") {
                println!("skip: {text}");
                false
            } else {
                panic!("direct Vulkan process: {text}");
            }
        }
    }
}

/// Flat-field CPU parity across profiles: the whole parameter path (BLC, WB,
/// CCM, normalisation, tone/gamma, saturation, output geometry, RGBA packing)
/// on a frame where every spatial stage is exactly identity. Tolerance is ±2
/// 8-bit levels: the CPU truncates where the image store rounds (+1 at most),
/// and the CPU gamma LUT quantises its input to 12 bits.
///
/// Every profile's chain is dispatched through the same fused shader, so the
/// per-profile value is the plan it produces (FUSED enables EE + LSC + the
/// full stats set, LITE has neither EE nor LSC, MED drops LSC). HEAVY and PRO
/// extend the coverage to the two richest chains: their extra tail stages
/// (FCS, LDCI, EE, bilateral, sharpen; PRO adds wavelet, auto contrast and
/// saturation) are each exactly identity on a flat field — a box mean, a
/// bilateral, a laplacian and an edge-aware chroma attenuation all leave a
/// constant field untouched — so the ±2 bound still holds.
///
/// PRO runs with its colorspace slot elided: the CPU engine's fixed pipeline
/// has no colorspace stage, so a run with it on would compare the shader's
/// HSV output against the CPU's RGB. The colorspace path itself is covered by
/// the block's unit tests and the shader's exact mirror of them.
#[test]
#[ignore = "requires an Android device with Vulkan AHB image import support"]
fn fused_chain_cpu_parity_flat_field() {
    let (w, h) = (PARITY_W, PARITY_H);
    let pixels = (w * h) as usize;
    let samples = flat_samples();
    let raw = raw_bytes(&samples);

    let input = TestAhb::allocate_buffer(
        w,
        h,
        FORMAT_RAW16,
        USAGE_CPU_READ_WRITE | USAGE_GPU_SAMPLED_IMAGE,
    );
    input.fill_raw16(w, h, &samples);

    let warp = generate_identity_grid(h as usize, w as usize);
    let lsc = [0.0f32];
    let tone = parity_tone();

    // The CPU engine runs its own fixed pipeline, so one run is the reference
    // for every profile's plan.
    let (head, rest) = parity_chain(PipelineProfile::FUSED, w, h);
    let mut cpu = CpuEngine::new();
    cpu.build(head, rest, None, 21).expect("CPU engine build");
    let cpu_frame = cpu
        .process(&parity_params(&raw, &warp, &lsc, tone.clone(), w, h))
        .expect("CPU engine process");
    let cpu_out = cpu_frame.data.as_slice();

    let mut dv = DirectVulkanEngine::new();
    // The image-input ISP and the display image both need the AHB extension;
    // without it there is no image path to exercise.
    if !dv.supports_ahb_import() {
        println!("skip: driver does not expose VK_ANDROID_external_memory_android_hardware_buffer");
        return;
    }
    // PRO's colorspace slot is elided for the parity run (see the test doc):
    // the CPU reference has no colorspace stage, so the shader's RGB->HSV
    // output would have nothing to be compared against.
    let mut pro = PipelineProfile::PRO;
    pro.use_colorspace = false;
    for profile in [
        PipelineProfile::FUSED,
        PipelineProfile::LITE,
        PipelineProfile::MED,
        PipelineProfile::HEAVY,
        pro,
    ] {
        // The display slot is an RGBA8888 graphics image: the production
        // shape, and what the image-input ISP entry point writes through.
        let output =
            TestAhb::allocate_buffer(w, h, FORMAT_RGBA8888, USAGE_CPU_RW | USAGE_GPU_FRAMEBUFFER);
        let (head, rest) = parity_chain(profile, w, h);
        dv.build(head, rest, None, 21).expect("direct Vulkan build");
        let mut p = parity_params(&raw, &warp, &lsc, tone.clone(), w, h);
        p.input_ahb = Some(AhbBinding::new(
            input.0,
            input.plane_len(w, h),
            AhbFenceTokens::default(),
        ));
        p.output_ahb = Some(AhbBinding::new(
            output.0,
            pixels * 4,
            AhbFenceTokens::default(),
        ));
        if !process_or_skip(&dv, &p) {
            return;
        }

        let direct_out = output.read_rgba(w, h);
        for i in 0..pixels {
            for c in 0..3usize {
                let direct = direct_out[i * 4 + c] as i32;
                let cpu_v = cpu_out[i * 4 + DIRECT_TO_CPU[c]] as i32;
                assert!(
                    (direct - cpu_v).abs() <= 2,
                    "{}: flat field pixel {i} channel {c}: cpu={cpu_v} direct={direct}",
                    profile.label
                );
            }
        }
    }
}

/// Smooth-frame CPU parity with the documented tolerance. The engines
/// reconstruct differently (box footprint vs Malvar) and the CPU tail adds
/// stages the fused shader has no form for (Gaussian denoise, FCS, LDCI), so
/// the bound is on the statistics of the difference, in 8-bit levels:
///
///   mean ≤ 6, p99 ≤ 16, max ≤ 32, worst 8×8 region mean ≤ 8
///
/// An offline simulation of both paths on this frame gives mean 1.4, p99 5,
/// max 6 and region 3.2; the margin covers the CPU-only stages.
///
/// This case stays FUSED-only. HEAVY/PRO add stages on which the two engines
/// differ structurally rather than in tolerance — the shader's LDCI takes its
/// strength from `isp.sharpen.radius` (1.0 on the no-metadata path the CPU's
/// fixed 0.3 is not), and its bilateral is the single-pass form against the
/// block's box-cascade joint bilateral — so new bounds for them would need a
/// device run, not a guess. The flat-field case above covers their plans
/// exactly instead.
#[test]
#[ignore = "requires an Android device with Vulkan AHB image import support"]
fn fused_chain_cpu_parity_smooth_frame() {
    let (w, h) = (PARITY_W, PARITY_H);
    let pixels = (w * h) as usize;
    let samples = radial_samples();
    let raw = raw_bytes(&samples);

    let input = TestAhb::allocate_buffer(
        w,
        h,
        FORMAT_RAW16,
        USAGE_CPU_READ_WRITE | USAGE_GPU_SAMPLED_IMAGE,
    );
    input.fill_raw16(w, h, &samples);
    // The display slot is an RGBA8888 graphics image: the production shape,
    // and what the image-input ISP entry point writes through.
    let output =
        TestAhb::allocate_buffer(w, h, FORMAT_RGBA8888, USAGE_CPU_RW | USAGE_GPU_FRAMEBUFFER);

    let warp = generate_identity_grid(h as usize, w as usize);
    let lsc = [0.0f32];
    let tone = parity_tone();

    let (head, rest) = parity_chain(PipelineProfile::FUSED, w, h);
    let mut cpu = CpuEngine::new();
    cpu.build(head, rest, None, 21).expect("CPU engine build");
    let cpu_frame = cpu
        .process(&parity_params(&raw, &warp, &lsc, tone.clone(), w, h))
        .expect("CPU engine process");
    let cpu_out = cpu_frame.data.as_slice();

    let mut dv = DirectVulkanEngine::new();
    // The image-input ISP and the display image both need the AHB extension;
    // without it there is no image path to exercise.
    if !dv.supports_ahb_import() {
        println!("skip: driver does not expose VK_ANDROID_external_memory_android_hardware_buffer");
        return;
    }
    let (head, rest) = parity_chain(PipelineProfile::FUSED, w, h);
    dv.build(head, rest, None, 21).expect("direct Vulkan build");
    let mut p = parity_params(&raw, &warp, &lsc, tone.clone(), w, h);
    p.input_ahb = Some(AhbBinding::new(
        input.0,
        input.plane_len(w, h),
        AhbFenceTokens::default(),
    ));
    p.output_ahb = Some(AhbBinding::new(
        output.0,
        pixels * 4,
        AhbFenceTokens::default(),
    ));
    if !process_or_skip(&dv, &p) {
        return;
    }

    let direct_out = output.read_rgba(w, h);
    let diff = parity_diff(cpu_out, &direct_out, w, h);
    println!("smooth-frame parity: {diff:?}");
    assert!(diff.mean <= 6.0, "mean difference too large: {diff:?}");
    assert!(diff.p99 <= 16, "p99 difference too large: {diff:?}");
    assert!(diff.max <= 32, "max difference too large: {diff:?}");
    assert!(diff.worst_region <= 8.0, "a region drifted: {diff:?}");
}

/// The EE stage (newly supported) has no CPU counterpart in this test setup:
/// `CpuEngine`'s own sharpening lives in the tone stage and is off here. Its
/// parity case is direct-vs-direct: the same step frame through the FUSED
/// chain with and without the EE stage. EE is a zero-mean laplacian, so the
/// frame mean must not move while the strongest edge gradient grows.
#[test]
#[ignore = "requires an Android device with Vulkan AHB image import support"]
fn ee_stage_enhances_step_edge() {
    let (w, h) = (PARITY_W, PARITY_H);
    let pixels = (w * h) as usize;
    let samples = step_samples();
    let raw = raw_bytes(&samples);

    let input = TestAhb::allocate_buffer(
        w,
        h,
        FORMAT_RAW16,
        USAGE_CPU_READ_WRITE | USAGE_GPU_SAMPLED_IMAGE,
    );
    input.fill_raw16(w, h, &samples);
    let output_ee =
        TestAhb::allocate_buffer(w, h, FORMAT_RGBA8888, USAGE_CPU_RW | USAGE_GPU_FRAMEBUFFER);
    let output_plain =
        TestAhb::allocate_buffer(w, h, FORMAT_RGBA8888, USAGE_CPU_RW | USAGE_GPU_FRAMEBUFFER);

    let warp = generate_identity_grid(h as usize, w as usize);
    let lsc = [0.0f32];
    let tone = parity_tone();

    let mut dv = DirectVulkanEngine::new();
    // The image-input ISP and the display image both need the AHB extension;
    // without it there is no image path to exercise.
    if !dv.supports_ahb_import() {
        println!("skip: driver does not expose VK_ANDROID_external_memory_android_hardware_buffer");
        return;
    }
    let mut run = |profile: PipelineProfile, output: &TestAhb| -> bool {
        let (head, rest) = parity_chain(profile, w, h);
        dv.build(head, rest, None, 21).expect("direct Vulkan build");
        let mut p = parity_params(&raw, &warp, &lsc, tone.clone(), w, h);
        p.input_ahb = Some(AhbBinding::new(
            input.0,
            input.plane_len(w, h),
            AhbFenceTokens::default(),
        ));
        p.output_ahb = Some(AhbBinding::new(
            output.0,
            pixels * 4,
            AhbFenceTokens::default(),
        ));
        process_or_skip(&dv, &p)
    };

    if !run(PipelineProfile::FUSED, &output_ee) {
        return;
    }
    let mut no_ee = PipelineProfile::FUSED;
    no_ee.use_ee = false;
    if !run(no_ee, &output_plain) {
        return;
    }

    let ee_out = output_ee.read_rgba(w, h);
    let plain_out = output_plain.read_rgba(w, h);

    // Green is channel 1 in both the RGBA image and the CPU's BGRA.
    let mean = |rgba: &[u8]| -> f32 {
        rgba.chunks_exact(4).map(|px| px[1] as u64).sum::<u64>() as f32 / (rgba.len() / 4) as f32
    };
    let ee_energy = edge_energy(&ee_out, w, h);
    let plain_energy = edge_energy(&plain_out, w, h);
    println!(
        "EE edge energy: with={ee_energy} without={plain_energy} mean with={:.2} without={:.2}",
        mean(&ee_out),
        mean(&plain_out)
    );
    assert!(
        ee_energy > plain_energy * 5 / 4,
        "EE must sharpen the step edge: with={ee_energy} without={plain_energy}"
    );
    assert!(
        (mean(&ee_out) - mean(&plain_out)).abs() <= 2.0,
        "EE is a zero-mean laplacian and must not shift the frame mean"
    );
}
