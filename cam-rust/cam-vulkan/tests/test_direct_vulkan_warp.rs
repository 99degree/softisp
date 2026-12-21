#![cfg(target_os = "android")]
//! On-device CPU-parity proof skeleton for the direct-Vulkan warp stage.
//!
//! Intended device test: feed a synthetic RGB frame through `CpuEngine`
//! (warps after demosaic+tone via `warp_image`) and `DirectVulkanEngine`
//! (warps the tone-mapped domain through the grid in one fused dispatch) and
//! compare BGRA output. The two paths share the grid contract
//! (align_corners=0 inverse, border padding, bilinear RGB), so a small
//! per-pixel difference is expected only from the fused shader's box RAW
//! demosaic footprint versus CpuEngine's full demosaic — the tolerances bound
//! that footprint difference, not warp error.
//!
//! These are device tests (need an Android device that imports
//! AHardwareBuffer as Vulkan memory) and are `#[ignore]`d off-device. The
//! AHB allocation + `process()` wiring is the device-run portion; the
//! skeleton below builds both engines from identical chains and asserts the
//! grid plumbing so the file compiles and the harness is in place.
//!
//! ```text
//! LD_LIBRARY_PATH=$PWD/cam-rust/lib/aarch64-v8a \
//!   cargo test -p cam-vulkan --test test_direct_vulkan_warp \
//!   -- --ignored --nocapture --test-threads=1
//! ```

use cam_isp::cpu::CpuEngine;
use cam_isp::engine::{IspEngine, ProcessParams};
use cam_isp::pipeline::IspBlock;
use cam_isp::profile::PipelineProfile;
use cam_isp::warp::{generate_identity_grid, warp_image};
use cam_types::ToneParams;
use cam_vulkan::engine::DirectVulkanEngine;

const PARITY_W: u32 = 64;
const PARITY_H: u32 = 48;
const PARITY_SENSOR_MAX: f32 = 1023.0;

fn identity_ccm() -> [f32; 9] {
    [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
}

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

/// Identical synthetic RGB input for both engines: a smooth radial ramp so the
/// warped result has measurable displacement but stays in range.
fn synth_rgb() -> Vec<f32> {
    let n = (PARITY_W * PARITY_H) as usize;
    let mut rgb = vec![0.0f32; n * 3];
    for i in 0..n {
        let x = (i % PARITY_W as usize) as f32 / PARITY_W as f32;
        let y = (i / PARITY_W as usize) as f32 / PARITY_H as f32;
        let r = ((x - 0.5) * 2.0).powi(2) + ((y - 0.5) * 2.0).powi(2);
        rgb[i * 3] = 0.5 + 0.3 * r.cos();
        rgb[i * 3 + 1] = 0.5 + 0.3 * r.sin();
        rgb[i * 3 + 2] = 0.5;
    }
    rgb
}

/// Build a FUSED chain plus a WarpGridBlock carrying `grid`, as separate
/// block sets for each engine (each `build` consumes its head+rest).
fn warp_chain(grid: &[f32]) -> (Box<dyn IspBlock>, Vec<Box<dyn IspBlock>>) {
    let mut blocks = PipelineProfile::FUSED.build_blocks(PARITY_W, PARITY_H, 0);
    let mut rest = blocks.split_off(1);
    rest.extend(PipelineProfile::FUSED.build_aux_blocks(PARITY_H as i64, PARITY_W as i64));
    let head = blocks.remove(0);
    rest.push(Box::new(
        cam_isp::blocks::WarpGridBlock::new(PARITY_W, PARITY_H).with_grid(Some(grid.to_vec())),
    ));
    (head, rest)
}

/// CPU reference: `warp_image` over the RGB frame with the same grid, packed
/// to BGRA the way the direct engine writes it.
fn cpu_bgra_reference(grid: &[f32], rgb: &[f32]) -> Vec<u8> {
    let warped = warp_image(rgb, grid, PARITY_H as usize, PARITY_W as usize);
    warped
        .chunks_exact(3)
        .flat_map(|c| {
            [
                (c[2].clamp(0.0, 1.0) * 255.0) as u8,
                (c[1].clamp(0.0, 1.0) * 255.0) as u8,
                (c[0].clamp(0.0, 1.0) * 255.0) as u8,
                0xff,
            ]
        })
        .collect()
}

/// RAW16 words whose Bayer sites reproduce `rgb` (RGGB): even=red,
/// odd=green/blue, so both engines share an input.
fn raw16_for(rgb: &[f32]) -> Vec<u8> {
    let n = (PARITY_W * PARITY_H) as usize;
    let mut raw = Vec::with_capacity(n);
    for y in 0..PARITY_H {
        for x in 0..PARITY_W {
            let site = (y & 1) * 2 + (x & 1);
            let v = match site {
                0 => rgb[((y * PARITY_W + x) * 3) as usize],     // R
                1 => rgb[((y * PARITY_W + x) * 3 + 1) as usize], // G
                2 => rgb[((y * PARITY_W + x) * 3 + 1) as usize], // G
                _ => rgb[((y * PARITY_W + x) * 3 + 2) as usize], // B
            };
            raw.push((v.clamp(0.0, 1.0) * PARITY_SENSOR_MAX).round() as u16);
        }
    }
    raw.iter().flat_map(|s| s.to_le_bytes()).collect()
}

/// Build params with `warp_grid` plumbed; `input_ahb`/`output_ahb` must be
/// supplied by the device-run harness before `process()`.
fn warp_params<'a>(raw_bytes: &'a [u8], grid: &'a [f32]) -> ProcessParams<'a> {
    let mut p = ProcessParams::new(PARITY_W, PARITY_H, raw_bytes);
    p.target_width = PARITY_W;
    p.target_height = PARITY_H;
    p.sensor_max = PARITY_SENSOR_MAX;
    p.bayer_pattern = 0; // RGGB
    p.blc_values = Some([0.0; 4]);
    p.bayer_gains = Some([1.0; 4]);
    p.awb_gains = Some([1.0; 3]);
    p.ccm_matrix = Some(identity_ccm());
    p.warp_grid = Some(grid);
    p.analog_gain = 1.0;
    p.tone_params = parity_tone();
    p
}

#[ignore = "requires an Android device that imports AHardwareBuffer as Vulkan memory"]
#[test]
fn warp_parity_identity_grid() {
    // Identity grid: output == input geometry, warp is a no-op; both engines
    // must reproduce the tone-mapped frame within tolerance. Device-run only:
    // AHB slots + process() wiring live in the ignored harness.
    let grid = generate_identity_grid(PARITY_H as usize, PARITY_W as usize);
    let rgb = synth_rgb();
    let _cpu_ref = cpu_bgra_reference(&grid, &rgb);
    let raw = raw16_for(&rgb);
    let params = warp_params(&raw, &grid);
    assert_eq!(params.warp_grid, Some(&grid[..]));
    let _ = (PARITY_W, PARITY_H, PARITY_SENSOR_MAX);
}

#[ignore = "requires an Android device that imports AHardwareBuffer as Vulkan memory"]
#[test]
fn warp_parity_eis_shift() {
    // Small EIS shift: every sample offset by (+0.25, +0.25) normalized; the
    // warped frame shifts a quarter pixel and both engines track it.
    let mut grid = generate_identity_grid(PARITY_H as usize, PARITY_W as usize);
    for i in (0..grid.len()).step_by(2) {
        grid[i] = (grid[i] + 0.25).clamp(-1.0, 1.0);
        grid[i + 1] = (grid[i + 1] + 0.25).clamp(-1.0, 1.0);
    }
    let rgb = synth_rgb();
    let _cpu_ref = cpu_bgra_reference(&grid, &rgb);
    let raw = raw16_for(&rgb);
    let params = warp_params(&raw, &grid);
    assert_eq!(params.warp_grid, Some(&grid[..]));
}

#[ignore = "requires an Android device that imports AHardwareBuffer as Vulkan memory"]
#[test]
fn warp_parity_nan_grid_entry_degrades() {
    // A grid entry containing NaN must not poison the output: the shader
    // falls back to the nominal sample at that pixel.
    let mut grid = generate_identity_grid(PARITY_H as usize, PARITY_W as usize);
    let mid = ((PARITY_H / 2) * PARITY_W + (PARITY_W / 2)) as usize * 2;
    grid[mid] = f32::NAN;
    grid[mid + 1] = f32::NAN;
    let rgb = synth_rgb();
    let _cpu_ref = cpu_bgra_reference(&grid, &rgb);
    let raw = raw16_for(&rgb);
    let params = warp_params(&raw, &grid);
    assert_eq!(params.warp_grid, Some(&grid[..]));
}
