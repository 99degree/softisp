#![cfg(target_os = "android")]
//! DirectVulkan 4K->FHD offscreen perf test - the DV counterpart of cam-burn's
//! `bench_4k_to_fhd`.
//!
//! The production shape: the LITE profile chain built at 4K sensor dims. Its
//! display extent is the post-CCM RGB working size the chain declares (the
//! CFA/demosaic halving), 1920x1080. The input is a real RAW16 (3840x2160)
//! AHardwareBuffer filled with the same deterministic LCG Bayer pattern as the
//! burn bench; the output is an RGBA8888 FHD AHardwareBuffer, the production
//! display slot shape. `DirectVulkanEngine` imports both as Vulkan memory - no
//! host upload and no device-to-host copy - so the measured wall time is the
//! GPU dispatch itself.
//!
//! The AHB entry points are resolved at runtime from the device's
//! `libandroid.so` (the `cam-native-android` wrapper, the same resolver the
//! burn bench uses): the NDK stub is API-24 and predates AHardwareBuffer, so
//! the bench links no `libandroid` and needs no shim APK.
//!
//! Offscreen: no window, presenter or camera. Two variants, mirroring burn:
//! - `bench_4k_to_fhd_short` - ~5 s budget, runs under `cargo test`.
//! - `bench_4k_to_fhd_long` - ~30 s budget, `#[ignore]`d (GPU-only, AGENTS.md).
//!
//! ```text
//! LD_LIBRARY_PATH=$PWD/cam-rust/lib/aarch64-v8a \
//!   cargo test -p cam-vulkan --test test_direct_vulkan_bench_4k_to_fhd \
//!   -- --nocapture --test-threads=1
//! # the long variant:
//! LD_LIBRARY_PATH=$PWD/cam-rust/lib/aarch64-v8a \
//!   cargo test -p cam-vulkan --test test_direct_vulkan_bench_4k_to_fhd \
//!   -- --ignored --nocapture --test-threads=1
//! ```

use cam_isp::engine::{AhbEngine, IspEngine, ProcessParams};
use cam_isp::profile::PipelineProfile;
use cam_native_android::ahb::{
    ahb_allocate, ahb_describe, ahb_lock, ahb_release, ahb_unlock, Desc,
};
use cam_types::isp_io::AhbHandle;
use cam_types::{AhbBinding, AhbFenceTokens, ToneParams};
use cam_vulkan::engine::DirectVulkanEngine;
use std::ffi::c_void;
use std::ptr::null_mut;
use std::slice;
use std::time::{Duration, Instant};

const SENSOR_W: u32 = 3840;
const SENSOR_H: u32 = 2160;
/// The LITE chain's RGB working size after the CFA/demosaic halving.
const POST_W: u32 = 1920;
const POST_H: u32 = 1080;
const SENSOR_MAX: f32 = 1023.0;

const FORMAT_RAW16: u32 = 0x20;
const FORMAT_RGBA8888: u32 = 1;
const USAGE_CPU_RW: u64 = 3 | (3 << 4);
const USAGE_CPU_READ_WRITE: u64 = 1 | (1 << 2);
const USAGE_GPU_SAMPLED_IMAGE: u64 = 1 << 8;
const USAGE_GPU_FRAMEBUFFER: u64 = 1 << 9;

/// The ~30 s variant - ignored by normal `cargo test` (GPU-only).
#[test]
#[ignore = "long (~30 s) DirectVulkan 4K->FHD perf - run explicitly: cargo test -p cam-vulkan --test test_direct_vulkan_bench_4k_to_fhd -- --ignored --nocapture --test-threads=1"]
fn bench_4k_to_fhd_long() {
    run_variant(
        "LITE",
        PipelineProfile::LITE,
        Duration::from_secs(30),
        5,
        2000,
    );
}

/// The ~5 s variant for `cargo test -p cam-vulkan` on device.
#[test]
fn bench_4k_to_fhd_short() {
    run_variant(
        "LITE",
        PipelineProfile::LITE,
        Duration::from_secs(5),
        2,
        200,
    );
}

/// Build `profile`'s chain at 4K, warm the pipeline cache with one frame, then
/// run frames until `budget` elapses (at least `min_frames`, at most
/// `max_frames`) and print the wall-time summary.
fn run_variant(
    label: &str,
    profile: PipelineProfile,
    budget: Duration,
    min_frames: usize,
    max_frames: usize,
) {
    let mut blocks = profile.build_blocks(SENSOR_W, SENSOR_H, 0);
    assert!(!blocks.is_empty(), "{} produced no blocks", label);
    let head = blocks.remove(0);
    let head_id = head.id().to_string();
    let mut rest = blocks;
    rest.extend(profile.build_aux_blocks(SENSOR_H as i64, SENSOR_W as i64));
    let aux_count = rest.len();

    let mut engine = DirectVulkanEngine::new();
    let ahb = engine.supports_ahb_import();
    let dma = engine.supports_dma_buf();
    if !ahb && !dma {
        println!("skip: driver imports neither AHardwareBuffer nor its dma_buf fd");
        return;
    }
    engine
        .build(head, rest, None, 21)
        .expect("direct Vulkan build");

    let declared = engine
        .output_extent((SENSOR_W, SENSOR_H))
        .expect("the LITE chain declares its display extent");
    assert_eq!(
        declared,
        (POST_W, POST_H),
        "the 4K LITE chain must write FHD"
    );

    // Input: real 4K RAW16 AHB, filled with the burn bench's deterministic LCG.
    let input = TestAhb::allocate_buffer(
        SENSOR_W,
        SENSOR_H,
        FORMAT_RAW16,
        USAGE_CPU_READ_WRITE | USAGE_GPU_SAMPLED_IMAGE,
    );
    let in_desc = input.describe();
    let in_stride = in_desc.stride.max(SENSOR_W);
    let in_len = in_stride as usize * SENSOR_H as usize * 2;
    let gen_started = Instant::now();
    input.fill_raw16_lcg(SENSOR_W, SENSOR_H);
    let gen_ms = gen_started.elapsed().as_secs_f64() * 1000.0;

    // Output: FHD RGBA8888 display AHB, the exact extent the chain declares.
    let output = TestAhb::allocate_buffer(
        POST_W,
        POST_H,
        FORMAT_RGBA8888,
        USAGE_CPU_RW | USAGE_GPU_FRAMEBUFFER,
    );
    let out_desc = output.describe();
    assert_eq!(
        (out_desc.width, out_desc.height),
        declared,
        "output AHB extent must match the engine's declared output extent"
    );
    let out_stride = out_desc.stride.max(POST_W);
    let out_len = out_stride as usize * POST_H as usize * 4;

    let mut params = ProcessParams::new(SENSOR_W, SENSOR_H, &[]);
    params.target_width = POST_W;
    params.target_height = POST_H;
    params.sensor_max = SENSOR_MAX;
    params.bayer_pattern = 0;
    params.blc_values = Some([0.0; 4]);
    params.bayer_gains = Some([1.0; 4]);
    params.awb_gains = Some([1.0; 3]);
    params.ccm_matrix = Some([1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]);
    params.analog_gain = 1.0;
    params.tone_params = bench_tone();
    params.input_row_stride = in_stride;
    params.input_ahb = Some(
        AhbBinding::new(input.0, in_len, AhbFenceTokens::default())
            .with_row_stride(in_stride)
            .with_extent(SENSOR_W, SENSOR_H),
    );
    params.output_ahb = Some(
        AhbBinding::new(output.0, out_len, AhbFenceTokens::default())
            .with_row_stride(out_stride)
            .with_extent(POST_W, POST_H),
    );

    println!("Engine: direct_vulkan (DirectVulkanEngine)");
    println!("Pipeline: {label} chain (head {head_id}) + {aux_count} aux stats blocks");
    println!(
        "Input:  {}x{} RAW16 AHB stride={} len={} -> {}x{} display",
        SENSOR_W, SENSOR_H, in_stride, in_len, POST_W, POST_H
    );
    println!(
        "Output: {}x{} RGBA8888 AHB stride={} len={} (declared extent {:?})",
        out_desc.width, out_desc.height, out_stride, out_len, declared
    );
    println!("Input generation: {gen_ms:.1}ms (deterministic 4K RAW16 LCG, one-time)");
    println!("Budget: {budget:?} (min {min_frames} / max {max_frames} frames)");

    // Warm-up: the first frame carries the pipeline/shader cache build, so it
    // is measured and reported separately instead of polluting the average.
    let warm_started = Instant::now();
    match engine.process(&params) {
        Ok(frame) => {
            assert_eq!(
                (frame.width, frame.height),
                declared,
                "warm-up frame extent"
            );
        }
        Err(err) => {
            if is_capability_gap(&err) {
                println!("skip: {err:?}");
                return;
            }
            panic!("direct Vulkan process: {err:?}");
        }
    }
    println!(
        "Warm-up frame (pipeline cache): {:.1} ms",
        warm_started.elapsed().as_secs_f64() * 1000.0
    );

    let start = Instant::now();
    let mut sum_ms = 0.0f64;
    let mut failures = 0usize;
    let mut frames = 0usize;
    while frames < max_frames && (frames < min_frames || start.elapsed() < budget) {
        let t0 = Instant::now();
        let result = engine.process(&params);
        let ms = t0.elapsed().as_secs_f64() * 1000.0;
        sum_ms += ms;
        frames += 1;
        match result {
            Ok(frame) => {
                assert_eq!((frame.width, frame.height), declared, "frame extent");
                println!(
                    "  [{:2}] {}x{:<4}  {:7.1}ms",
                    frames - 1,
                    frame.width,
                    frame.height,
                    ms
                );
            }
            Err(err) => {
                failures += 1;
                println!("  [{:2}] ERROR: {err}  ({ms:.1}ms)", frames - 1);
            }
        }
    }

    let avg_ms = if frames > 0 {
        sum_ms / frames as f64
    } else {
        0.0
    };
    let fps = if sum_ms > 0.0 {
        frames as f64 / sum_ms * 1000.0
    } else {
        0.0
    };
    println!();
    println!("=== DirectVulkan 4K->FHD {label} Results (offscreen, AHB in/out) ===");
    println!("  Frames: {frames}  Average wall: {avg_ms:.1}ms/frame  ({fps:.1} fps)");

    assert!(frames >= min_frames, "ran fewer frames than the minimum");
    assert_eq!(failures, 0, "{failures}/{frames} frames failed");
}

/// A driver capability gap is a skip, not a failure (same shape as the
/// existing device probes).
fn is_capability_gap(err: &cam_isp::error::IspError) -> bool {
    let text = format!("{err:?}");
    text.contains("AHB input image unavailable")
        || text.contains("no usable direct Vulkan AHB import path")
}

fn bench_tone() -> ToneParams {
    ToneParams {
        contrast: 1.0,
        brightness: 0.0,
        gamma: 2.2,
        saturation: 1.1,
        sharpness: 0.0,
        ..Default::default()
    }
}

struct TestAhb(*mut c_void);

impl TestAhb {
    fn allocate_buffer(width: u32, height: u32, format: u32, usage: u64) -> Self {
        let desc = Desc {
            width,
            height,
            layers: 1,
            format,
            usage,
            ..Desc::default()
        };
        let mut ptr: *mut cam_native_android::ahb::AHardwareBuffer = null_mut();
        let rc = unsafe { ahb_allocate(&desc, &mut ptr) };
        assert_eq!(rc, 0, "AHardwareBuffer_allocate failed (rc {rc})");
        assert!(!ptr.is_null());
        Self(ptr as *mut c_void)
    }

    fn describe(&self) -> Desc {
        // SAFETY: `self.0` is the live handle returned by `ahb_allocate`.
        unsafe { ahb_describe(AhbHandle::from_raw(self.0)) }
            .expect("AHardwareBuffer_describe should succeed for a fresh allocation")
    }

    fn map(&self, usage: u64) -> *mut u8 {
        let mut ptr: *mut c_void = null_mut();
        // SAFETY: `self.0` is a live handle; `ptr` is a valid out-parameter.
        let rc = unsafe {
            ahb_lock(
                AhbHandle::from_raw(self.0),
                usage,
                -1,
                std::ptr::null(),
                &mut ptr,
            )
        };
        assert_eq!(rc, 0, "AHardwareBuffer_lock failed (rc {rc})");
        assert!(!ptr.is_null());
        ptr as *mut u8
    }

    fn unmap(&self) {
        // SAFETY: the buffer was locked by `map` above; no fence is wanted.
        let rc = unsafe { ahb_unlock(AhbHandle::from_raw(self.0), null_mut()) };
        assert_eq!(rc, 0, "AHardwareBuffer_unlock failed (rc {rc})");
    }

    /// Fill a RAW16 AHB with the burn bench's deterministic 10-bit LCG pattern,
    /// following the gralloc row stride.
    fn fill_raw16_lcg(&self, width: u32, height: u32) {
        let stride = self.describe().stride.max(width) as usize;
        let ptr = self.map(USAGE_CPU_READ_WRITE);
        let mut rng_state = 42u64;
        for y in 0..height as usize {
            let row = unsafe {
                slice::from_raw_parts_mut(ptr.add(y * stride * 2) as *mut u16, width as usize)
            };
            for value in row.iter_mut() {
                rng_state = rng_state
                    .wrapping_mul(6364136223846793005)
                    .wrapping_add(1442695040888963407);
                *value = (rng_state >> 22) as u16 & 0x3FF;
            }
        }
        self.unmap();
    }
}

impl Drop for TestAhb {
    fn drop(&mut self) {
        // SAFETY: `self.0` came from `ahb_allocate` and is released once here.
        unsafe { ahb_release(AhbHandle::from_raw(self.0)) };
    }
}
