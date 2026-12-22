#![cfg(target_os = "android")]
//! On-device CPU-parity tests for the direct-Vulkan fused stages that the
//! profile chains do not cover: grayscale, aspect crop, and chromatic
//! aberration.
//!
//! Each test builds a synthetic single-stage chain (the FUSED profile head
//! plus its demosaic / tone / display tail, with one stage block appended),
//! runs `CpuEngine` as the reference, computes the expected stage output on
//! the CPU side, and compares against the direct engine's RGBA output read
//! back from the output AHB. A failure message names the stage under test.
//!
//! The tests are device-gated: they import `AHardwareBuffer` as Vulkan
//! memory, which only exists on Android. They are `#[ignore]`d off-device.
//!
//! ```text
//! LD_LIBRARY_PATH=$PWD/cam-rust/lib/aarch64-v8a \
//!   cargo test -p cam-vulkan --test test_direct_vulkan_new_stages \
//!   -- --ignored --nocapture --test-threads=1
//! ```

use cam_isp::blocks::{AspectCropBlock, ChromaticAberrationBlock, GrayscaleBlock};
use cam_isp::cpu::CpuEngine;
use cam_isp::engine::{IspEngine, ProcessParams};
use cam_isp::pipeline::IspBlock;
use cam_isp::profile::PipelineProfile;
use cam_isp::warp::generate_identity_grid;
use cam_types::{AhbBinding, AhbFenceTokens, ToneParams};
use cam_vulkan::engine::DirectVulkanEngine;
use std::ffi::c_void;
use std::os::raw::{c_int, c_uint};
use std::ptr::null_mut;
use std::slice;

const PARITY_W: u32 = 64;
const PARITY_H: u32 = 48;
const PARITY_SENSOR_MAX: f32 = 1023.0;
/// Per-pixel tolerance in 8-bit levels. Matches the existing flat-field CPU
/// parity in test_direct_vulkan_ahb.rs (±2): the CPU truncates where the
/// shader rounds and the CPU gamma LUT quantises its input to 12 bits.
const TOLERANCE_U8: i32 = 2;

/// Direct RGBA channel → CPU BGRA channel (both engines write 4-byte pixels;
/// the direct image shader writes `vec4(r, g, b, 1)`, the CPU display writes
/// `[B, G, R, A]`).
const DIRECT_TO_CPU: [usize; 3] = [2, 1, 0];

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

/// Build a synthetic single-stage chain: the FUSED profile head plus its
/// demosaic / tone / display tail, with `stage` appended. `build()` consumes
/// the blocks, so callers build the chain once per engine.
fn stage_chain(
    stage: Box<dyn IspBlock>,
    w: u32,
    h: u32,
) -> (Box<dyn IspBlock>, Vec<Box<dyn IspBlock>>) {
    let mut blocks = PipelineProfile::FUSED.build_blocks(w, h, 0);
    let mut rest: Vec<Box<dyn IspBlock>> = blocks.split_off(1);
    rest.push(stage);
    let head = blocks.remove(0);
    (head, rest)
}

/// ProcessParams for the parity run: identity warp, neutral LSC, identity CCM,
/// analog_gain 1.0 so AE gain is 1.0 (the exposure the direct engine reads
/// from its controller).
fn parity_params<'a>(
    raw: &'a [u8],
    warp: &'a [f32],
    lsc: &'a [f32],
    tone: ToneParams,
    in_w: u32,
    in_h: u32,
    out_w: u32,
    out_h: u32,
) -> ProcessParams<'a> {
    let mut p = ProcessParams::new(in_w, in_h, raw);
    p.target_width = out_w;
    p.target_height = out_h;
    p.sensor_max = PARITY_SENSOR_MAX;
    p.bayer_pattern = 0;
    p.blc_values = Some([0.0; 4]);
    p.bayer_gains = Some([1.0; 4]);
    p.awb_gains = Some([1.0; 3]);
    p.ccm_matrix = Some(identity_ccm());
    p.lsc_gains = Some(lsc);
    p.warp_grid = Some(warp);
    p.analog_gain = 1.0;
    p.tone_params = tone;
    p
}

/// Skip-with-reason when the driver cannot import the camera AHB as Vulkan
/// memory: same shape as `process_or_skip` in test_direct_vulkan_ahb.rs.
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

/// CPU-side mirror of `ChromaticAberrationBlock::generate_ca_grids`: exact
/// port of the radial model (R shifts outward, G is the identity reference,
/// B shifts inward).
fn ca_grids(h: u32, w: u32, strength: f32) -> Vec<f32> {
    let cx = (w as f32 - 1.0) * 0.5;
    let cy = (h as f32 - 1.0) * 0.5;
    let max_r = (cx * cx + cy * cy).sqrt();
    let size = (h * w * 2) as usize;
    let mut grids = Vec::with_capacity(size * 3);
    let norm_factor = 2.0 / (w as f32 - 1.0);
    let norm_factor_y = 2.0 / (h as f32 - 1.0);
    for ch in 0..3usize {
        let sign = match ch {
            0 => 1.0,  // R: shift outward
            1 => 0.0,  // G: no shift (reference)
            _ => -1.0, // B: shift inward
        };
        for y in 0..h {
            for x in 0..w {
                let dx = x as f32 - cx;
                let dy = y as f32 - cy;
                let r = (dx * dx + dy * dy).sqrt();
                let norm_r = (r / max_r).min(1.0);
                let shift = sign * strength * norm_r * norm_r;
                let gx = (x as f32 + dx * shift * norm_factor) * norm_factor - 1.0;
                let gy = (y as f32 + dy * shift * norm_factor) * norm_factor_y - 1.0;
                grids.push(gx.clamp(-1.0, 1.0));
                grids.push(gy.clamp(-1.0, 1.0));
            }
        }
    }
    grids
}

/// Bilinear sample one f32 plane through a normalized grid: align_corners=0,
/// border padding — mirrors `warp_image` on a single plane.
fn sample_plane(plane: &[f32], grid: &[f32], h: usize, w: usize) -> Vec<f32> {
    let mut out = vec![0.0f32; h * w];
    for y in 0..h {
        for x in 0..w {
            let gi = (y * w + x) * 2;
            let ny = grid[gi];
            let nx = grid[gi + 1];
            let src_x = (nx + 1.0) * 0.5 * (w - 1) as f32;
            let src_y = (ny + 1.0) * 0.5 * (h - 1) as f32;
            let x0 = src_x.floor() as isize;
            let y0 = src_y.floor() as isize;
            let x1 = (x0 + 1).min(w as isize - 1);
            let y1 = (y0 + 1).min(h as isize - 1);
            let x0 = x0.max(0);
            let y0 = y0.max(0);
            let fx = src_x - x0 as f32;
            let fy = src_y - y0 as f32;
            let p00 = y0 as usize * w + x0 as usize;
            let p01 = y0 as usize * w + x1 as usize;
            let p10 = y1 as usize * w + x0 as usize;
            let p11 = y1 as usize * w + x1 as usize;
            out[y * w + x] = ((1.0 - fx) * (1.0 - fy) * plane[p00]
                + fx * (1.0 - fy) * plane[p01]
                + (1.0 - fx) * fy * plane[p10]
                + fx * fy * plane[p11])
                .clamp(0.0, 1.0);
        }
    }
    out
}

/// Read the CPU engine's BGRA u8 output as three f32 planes in [0, 1].
fn cpu_rgb_planes(bgra: &[u8], w: u32, h: u32) -> (Vec<f32>, Vec<f32>, Vec<f32>) {
    let n = (w as usize) * (h as usize);
    let (mut r, mut g, mut b) = (vec![0.0f32; n], vec![0.0f32; n], vec![0.0f32; n]);
    for i in 0..n {
        let base = i * 4;
        b[i] = bgra[base] as f32 / 255.0;
        g[i] = bgra[base + 1] as f32 / 255.0;
        r[i] = bgra[base + 2] as f32 / 255.0;
    }
    (r, g, b)
}

// ── GRAYSCALE ──────────────────────────────────────────────────────────

/// The DV output must be `(Y, Y, Y)` where `Y = 0.299R + 0.587G + 0.114B` of
/// the CPU engine's RGB output.
///
/// A flat grey field keeps `R == G == B`, so `Y` is exactly the grey level
/// and the comparison isolates stage wiring and luma replication within the
/// proven flat-field ±2 bound. The `0.299/0.587/0.114` weight precision is
/// covered by `cam-isp`'s `test_grayscale_luminance_weights`.
#[test]
#[ignore = "requires an Android device with Vulkan AHB image import support"]
fn grayscale_stage_matches_cpu_luma_replication() {
    let (w, h) = (PARITY_W, PARITY_H);
    let pixels = (w * h) as usize;
    let samples = flat_samples();
    let raw = raw_bytes(&samples);
    let warp = generate_identity_grid(h as usize, w as usize);
    let lsc = [0.0f32];
    let tone = parity_tone();

    // ── CPU reference ────────────────────────────────────────────────
    let (head, rest) = stage_chain(Box::new(GrayscaleBlock::new()), w, h);
    let mut cpu = CpuEngine::new();
    cpu.build(head, rest, None, 21).expect("CPU engine build");
    let cpu_frame = cpu
        .process(&parity_params(&raw, &warp, &lsc, tone.clone(), w, h, w, h))
        .expect("CPU engine process");
    let cpu_bgra = cpu_frame.data.as_slice();

    // Expected: luma replicated to (Y, Y, Y).
    let mut expected = Vec::with_capacity(pixels * 4);
    for i in 0..pixels {
        let b = cpu_bgra[i * 4] as f32 / 255.0;
        let g = cpu_bgra[i * 4 + 1] as f32 / 255.0;
        let r = cpu_bgra[i * 4 + 2] as f32 / 255.0;
        let y = (0.299 * r + 0.587 * g + 0.114 * b).clamp(0.0, 1.0);
        let y8 = (y * 255.0).round() as u8;
        expected.extend_from_slice(&[y8, y8, y8, 0xffu8]);
    }

    // ── Direct Vulkan ────────────────────────────────────────────────
    let input = TestAhb::allocate_buffer(
        w,
        h,
        FORMAT_RAW16,
        USAGE_CPU_READ_WRITE | USAGE_GPU_SAMPLED_IMAGE,
    );
    input.fill_raw16(w, h, &samples);
    let output =
        TestAhb::allocate_buffer(w, h, FORMAT_RGBA8888, USAGE_CPU_RW | USAGE_GPU_FRAMEBUFFER);

    let (head, rest) = stage_chain(Box::new(GrayscaleBlock::new()), w, h);
    let mut dv = DirectVulkanEngine::new();
    // The image-input ISP needs the AHB import extension; without it there is
    // no image path to exercise.
    if !dv.supports_ahb_import() {
        println!("skip: driver does not expose VK_ANDROID_external_memory_android_hardware_buffer");
        return;
    }
    dv.build(head, rest, None, 21).expect("direct Vulkan build");
    let mut p = parity_params(&raw, &warp, &lsc, tone.clone(), w, h, w, h);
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

    let dv_out = output.read_rgba(w, h);
    for i in 0..pixels {
        for c in 0..3usize {
            let direct = dv_out[i * 4 + c] as i32;
            let exp = expected[i * 4 + c] as i32;
            assert!(
                (direct - exp).abs() <= TOLERANCE_U8,
                "grayscale: pixel {i} channel {c}: dv={direct} expected={exp} \
                 (Y,Y,Y luma replication)"
            );
        }
    }
}

// ── CROP ───────────────────────────────────────────────────────────────

/// The caller declares the crop rectangle as the output geometry; the DV
/// output must equal the top-left `crop_h × crop_w` sub-rect of the CPU
/// reference.
///
/// The radial input gives a non-uniform top-left sub-rectangle so the
/// assertion checks both geometry (the output is `crop_w × crop_h`) and
/// content (the top-left position). Assumes the direct-Vulkan crop maps the
/// output geometry 1:1 onto the input's top-left sub-rectangle (per
/// `plan.rs`) and processes the full frame before windowing to the output
/// geometry.
#[test]
#[ignore = "requires an Android device with Vulkan AHB image import support"]
fn aspect_crop_stage_matches_cpu_top_left_subrect() {
    let (w, h) = (PARITY_W, PARITY_H);
    let (crop_w, crop_h) = (w / 2, h / 2); // 32 × 24 top-left sub-rectangle
    let crop_pixels = (crop_w * crop_h) as usize;
    let samples = radial_samples();
    let raw = raw_bytes(&samples);
    let warp = generate_identity_grid(h as usize, w as usize);
    let lsc = [0.0f32];
    let tone = parity_tone();

    // ── CPU reference at full geometry ───────────────────────────────
    let (head, rest) = stage_chain(
        Box::new(AspectCropBlock::new(crop_w as i64, crop_h as i64)),
        w,
        h,
    );
    let mut cpu = CpuEngine::new();
    cpu.build(head, rest, None, 21).expect("CPU engine build");
    // Full geometry: the CPU reference is the complete frame; the top-left
    // sub-rect below is the expected crop.
    let cpu_frame = cpu
        .process(&parity_params(&raw, &warp, &lsc, tone.clone(), w, h, w, h))
        .expect("CPU engine process");
    let cpu_bgra = cpu_frame.data.as_slice();

    // ── Direct Vulkan at crop geometry ───────────────────────────────
    let input = TestAhb::allocate_buffer(
        w,
        h,
        FORMAT_RAW16,
        USAGE_CPU_READ_WRITE | USAGE_GPU_SAMPLED_IMAGE,
    );
    input.fill_raw16(w, h, &samples);
    let output = TestAhb::allocate_buffer(
        crop_w,
        crop_h,
        FORMAT_RGBA8888,
        USAGE_CPU_RW | USAGE_GPU_FRAMEBUFFER,
    );

    let (head, rest) = stage_chain(
        Box::new(AspectCropBlock::new(crop_w as i64, crop_h as i64)),
        w,
        h,
    );
    let mut dv = DirectVulkanEngine::new();
    if !dv.supports_ahb_import() {
        println!("skip: driver does not expose VK_ANDROID_external_memory_android_hardware_buffer");
        return;
    }
    dv.build(head, rest, None, 21).expect("direct Vulkan build");
    let mut p = parity_params(&raw, &warp, &lsc, tone.clone(), w, h, crop_w, crop_h);
    p.input_ahb = Some(AhbBinding::new(
        input.0,
        input.plane_len(w, h),
        AhbFenceTokens::default(),
    ));
    p.output_ahb = Some(AhbBinding::new(
        output.0,
        crop_pixels * 4,
        AhbFenceTokens::default(),
    ));
    if !process_or_skip(&dv, &p) {
        return;
    }

    let dv_out = output.read_rgba(crop_w, crop_h);
    for y in 0..crop_h {
        for x in 0..crop_w {
            let d = (y * crop_w + x) as usize;
            let i = (y * w + x) as usize; // top-left sub-rect of the CPU frame
            for c in 0..3usize {
                let direct = dv_out[d * 4 + c] as i32;
                let cpu_v = cpu_bgra[i * 4 + DIRECT_TO_CPU[c]] as i32;
                assert!(
                    (direct - cpu_v).abs() <= TOLERANCE_U8,
                    "crop: pixel ({x},{y}) channel {c}: dv={direct} cpu={cpu_v} \
                     (top-left sub-rect)"
                );
            }
        }
    }
}

// ── CHROMATIC ABERRATION ───────────────────────────────────────────────

/// The DV output must match a CPU-side mirror of the block's radial grid
/// math: `R` shifts outward, `G` is the identity reference, `B` shifts
/// inward, with align_corners=0 bilinear sampling.
///
/// The CPU port mirrors `ChromaticAberrationBlock::generate_ca_grids`
/// exactly, so the residual covers the box-vs-Malvar demosaic difference
/// and the CA stage's position in the fused pipeline relative to tone.
/// Assumes the DV shader regenerates the CA grids analytically from the
/// constructor strength matching `generate_ca_grids`.
#[test]
#[ignore = "requires an Android device with Vulkan AHB image import support"]
fn chromatic_aberration_stage_matches_cpu_grid_mirror() {
    let (w, h) = (PARITY_W, PARITY_H);
    let pixels = (w * h) as usize;
    let strength = 1.5f32;
    let samples = radial_samples();
    let raw = raw_bytes(&samples);
    let warp = generate_identity_grid(h as usize, w as usize);
    let lsc = [0.0f32];
    let tone = parity_tone();

    // ── CPU reference ────────────────────────────────────────────────
    let (head, rest) = stage_chain(
        Box::new(ChromaticAberrationBlock::new().with_radial_correction(h, w, strength)),
        w,
        h,
    );
    let mut cpu = CpuEngine::new();
    cpu.build(head, rest, None, 21).expect("CPU engine build");
    let cpu_frame = cpu
        .process(&parity_params(&raw, &warp, &lsc, tone.clone(), w, h, w, h))
        .expect("CPU engine process");
    let cpu_bgra = cpu_frame.data.as_slice();
    let (r_plane, g_plane, b_plane) = cpu_rgb_planes(cpu_bgra, w, h);

    // CPU-side mirror of the block's grid math: exact port of
    // generate_ca_grids, then per-channel align_corners=0 bilinear sampling
    // (mode=linear, padding=border).
    let grids = ca_grids(h, w, strength);
    let grid_size = (h * w * 2) as usize;
    let r_sampled = sample_plane(&r_plane, &grids[0..grid_size], h as usize, w as usize);
    let g_sampled = sample_plane(
        &g_plane,
        &grids[grid_size..2 * grid_size],
        h as usize,
        w as usize,
    );
    let b_sampled = sample_plane(
        &b_plane,
        &grids[2 * grid_size..3 * grid_size],
        h as usize,
        w as usize,
    );

    let mut expected = Vec::with_capacity(pixels * 4);
    for i in 0..pixels {
        expected.extend_from_slice(&[
            (r_sampled[i] * 255.0).round() as u8,
            (g_sampled[i] * 255.0).round() as u8,
            (b_sampled[i] * 255.0).round() as u8,
            0xffu8,
        ]);
    }

    // ── Direct Vulkan ────────────────────────────────────────────────
    let input = TestAhb::allocate_buffer(
        w,
        h,
        FORMAT_RAW16,
        USAGE_CPU_READ_WRITE | USAGE_GPU_SAMPLED_IMAGE,
    );
    input.fill_raw16(w, h, &samples);
    let output =
        TestAhb::allocate_buffer(w, h, FORMAT_RGBA8888, USAGE_CPU_RW | USAGE_GPU_FRAMEBUFFER);

    let (head, rest) = stage_chain(
        Box::new(ChromaticAberrationBlock::new().with_radial_correction(h, w, strength)),
        w,
        h,
    );
    let mut dv = DirectVulkanEngine::new();
    if !dv.supports_ahb_import() {
        println!("skip: driver does not expose VK_ANDROID_external_memory_android_hardware_buffer");
        return;
    }
    dv.build(head, rest, None, 21).expect("direct Vulkan build");
    let mut p = parity_params(&raw, &warp, &lsc, tone.clone(), w, h, w, h);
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

    let dv_out = output.read_rgba(w, h);
    for i in 0..pixels {
        for c in 0..3usize {
            let direct = dv_out[i * 4 + c] as i32;
            let exp = expected[i * 4 + c] as i32;
            assert!(
                (direct - exp).abs() <= TOLERANCE_U8,
                "chromatic_aberration: pixel {i} channel {c}: dv={direct} expected={exp} \
                 (radial grid mirror)"
            );
        }
    }
}
