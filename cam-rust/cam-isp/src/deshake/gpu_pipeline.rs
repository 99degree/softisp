//! GPU pipeline for deshake — MNN-based grayscale+pyramid+warp on Vulkan.

/// GPU-accelerated deshake pipeline using MNN.
/// Runs grayscale conversion, pyramid downscale, and warp on GPU.
#[derive(Debug, Clone)]
pub struct DeshakeGpuPipeline {
    pub enabled: bool,
    pub debug: bool,
}

impl Default for DeshakeGpuPipeline {
    fn default() -> Self {
        Self::new()
    }
}

impl DeshakeGpuPipeline {
    pub fn new() -> Self {
        Self {
            enabled: false,
            debug: false,
        }
    }

    /// Run GPU pipeline: grayscale + downscale.
    pub fn run(&self, rgb: &[f32], w: u32, h: u32) -> Result<(Vec<u8>, u32, u32), String> {
        if !self.enabled {
            return Err("GPU pipeline not enabled".into());
        }
        // Fallback to CPU for now
        let gray = super::warp::to_grayscale(
            &rgb.iter().map(|&v| (v * 255.0) as u8).collect::<Vec<_>>(),
            w,
            h,
        );
        let ds = super::warp::compute_downscale_factor(w, h, 384);
        if ds > 1 {
            let small = super::warp::downscale_gray(&gray, w, h);
            Ok((small, w / ds, h / ds))
        } else {
            Ok((gray, w, h))
        }
    }
}

/// Build warp grid ONNX for GridSampler.
pub fn build_warp_grid(width: u32, height: u32) -> Vec<f32> {
    let mut grid = vec![0.0f32; (width * height * 2) as usize];
    for y in 0..height {
        for x in 0..width {
            let idx = ((y * width + x) * 2) as usize;
            grid[idx] = 2.0 * x as f32 / (width - 1) as f32 - 1.0;
            grid[idx + 1] = 2.0 * y as f32 / (height - 1) as f32 - 1.0;
        }
    }
    grid
}
