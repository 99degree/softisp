// Generated from ONNX "/data/data/com.termux/files/home/softisp/target/debug/build/cam-burn-4c345273a220b8ad/out/pipeline_lite.onnx" by burn-onnx
extern crate alloc;
use burn::nn::pool::AvgPool2d;
use burn::nn::pool::AvgPool2dConfig;
use burn::nn::PaddingConfig2d;
use burn::prelude::*;
use burn_store::BurnpackStore;
use burn_store::ModuleSnapshot;

#[derive(Module, Debug)]
pub struct Model {
    averagepool2d1: AvgPool2d,
    #[module(skip)]
    device: Device,
}

#[repr(C, align(256))]
struct Aligned256([u8; 256usize]);
static ALIGNED_DATA: Aligned256 = Aligned256(*include_bytes!("pipeline_lite.bpk"));
static EMBEDDED_STATES: &[u8] = &ALIGNED_DATA.0;

impl Default for Model {
    fn default() -> Self {
        Self::from_embedded(&Default::default())
    }
}

impl Model {
    /// Load model weights from embedded burnpack data (zero-copy at store level).
    ///
    /// The embedded data stays in the binary's .rodata section without heap allocation.
    /// Tensor data is sliced directly from the static bytes.
    ///
    /// Note: Some backends may still copy data internally.
    /// See <https://github.com/tracel-ai/burn/issues/4153> for true backend zero-copy.
    ///
    /// See <https://github.com/tracel-ai/burn/issues/4123>
    pub fn from_embedded(device: &Device) -> Self {
        let mut model = Self::new(device);
        let mut store = BurnpackStore::from_static(EMBEDDED_STATES);
        model.load_from(&mut store).unwrap_or_else(|e| {
            panic!(
                "Failed to load embedded burnpack (built from {}): {e}",
                "src/generated/pipeline_lite.bpk"
            )
        });
        model
    }
}

impl Model {
    #[allow(unused_variables)]
    pub fn new(device: &Device) -> Self {
        let averagepool2d1 = AvgPool2dConfig::new([11, 8])
            .with_strides([11, 8])
            .with_padding(PaddingConfig2d::Valid)
            .with_count_include_pad(false)
            .with_ceil_mode(true)
            .init();
        Self {
            averagepool2d1,
            device: device.clone(),
        }
    }

    #[allow(clippy::let_and_return, clippy::approx_constant)]
    pub fn forward(
        &self,
        raw_input_packed_block_frame: Tensor<4, Int>,
        normalize_block_max_val: Tensor<1>,
        cfa_block_packed_w: Tensor<4>,
        cfa_block_packed_b: Tensor<1>,
        blc_block_blc_vals: Tensor<4>,
        blc_block_zero: f32,
        blc_block_one: f32,
        demosaic_block_w: Tensor<4>,
        demosaic_block_b: Tensor<1>,
        ccmblock_ccm_matrix: Tensor<4>,
        ccmblock_ccm_bias: Tensor<1>,
        ccm_block_ccm_zero: f32,
        ccm_block_ccm_one: f32,
        rgb_downscale_block_sizes: Tensor<1, Int>,
        tone_block_contrast: Tensor<1>,
        tone_block_brightness: Tensor<1>,
        tone_block_exposure: Tensor<1>,
        tone_block_zero: f32,
        tone_block_one: f32,
        tone_block_inv_gamma: Tensor<1>,
        calibration_block_eps: f32,
    ) -> (Tensor<2>, Tensor<4>, Tensor<4>, Tensor<2>) {
        let cast1_out1 = raw_input_packed_block_frame
            .float()
            .cast(burn::tensor::DType::F32);
        let div1_out1 =
            cast1_out1.div((normalize_block_max_val).unsqueeze_dims(&[0isize, 1isize, 2isize]));
        let conv2d1_out1 = burn::tensor::module::conv2d(
            div1_out1,
            cfa_block_packed_w,
            Some(cfa_block_packed_b),
            burn::tensor::ops::ConvOptions::new_with_padding(
                [2, 1],
                [(0usize, 0usize), (0usize, 0usize)],
                [1, 1],
                1,
            ),
        );
        let sub1_out1 = conv2d1_out1.sub(blc_block_blc_vals);
        let clip1_out1 = sub1_out1.clamp(blc_block_zero as f64, blc_block_one as f64);
        let conv2d2_out1 = burn::tensor::module::conv2d(
            clip1_out1.clone(),
            demosaic_block_w,
            Some(demosaic_block_b),
            burn::tensor::ops::ConvOptions::new_with_padding(
                [1, 1],
                [(0usize, 0usize), (0usize, 0usize)],
                [1, 1],
                1,
            ),
        );
        let conv2d3_out1 = burn::tensor::module::conv2d(
            conv2d2_out1,
            ccmblock_ccm_matrix,
            Some(ccmblock_ccm_bias),
            burn::tensor::ops::ConvOptions::new_with_padding(
                [1, 1],
                [(0usize, 0usize), (0usize, 0usize)],
                [1, 1],
                1,
            ),
        );
        let clip2_out1 = conv2d3_out1.clamp(ccm_block_ccm_zero as f64, ccm_block_ccm_one as f64);
        let resize1_out1 = {
            let sizes_data = rgb_downscale_block_sizes.to_data().convert::<i64>();
            let sizes_array = sizes_data.as_slice::<i64>().unwrap();
            let target_height = sizes_array[2] as usize;
            let target_width = sizes_array[3] as usize;
            burn::tensor::module::interpolate(
                clip2_out1,
                burn::tensor::ops::InterpolateOptions::new(
                    burn::tensor::ops::InterpolateMode::Bilinear,
                )
                .with_output_size([target_height, target_width])
                .with_align_corners(false),
            )
        };
        let mul1_out1 =
            resize1_out1.mul((tone_block_exposure).unsqueeze_dims(&[0isize, 1isize, 2isize]));
        let mul2_out1 =
            mul1_out1.mul((tone_block_contrast).unsqueeze_dims(&[0isize, 1isize, 2isize]));
        let add1_out1 =
            mul2_out1.add((tone_block_brightness).unsqueeze_dims(&[0isize, 1isize, 2isize]));
        let clip3_out1 = add1_out1.clamp(tone_block_zero as f64, tone_block_one as f64);
        let pow1_out1 =
            clip3_out1.powf((tone_block_inv_gamma).unsqueeze_dims(&[0isize, 1isize, 2isize]));
        let averagepool2d1_out1 =
            crate::pipeline_support::dynamic_avg_pool(&clip1_out1.clone(), 6, 8);
        let reducemean1_out1 = {
            clip1_out1
                .clone()
                .mean_dim(2usize)
                .mean_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let mul3_out1 = clip1_out1.clone().mul(clip1_out1.clone());
        let reducemean2_out1 = { clip1_out1.clone().mean_dim(2usize).mean_dim(3usize) };
        let reducemean3_out1 = { mul3_out1.mean_dim(2usize).mean_dim(3usize) };
        let mul4_out1 = reducemean2_out1.clone().mul(reducemean2_out1.clone());
        let sub2_out1 = reducemean3_out1.sub(mul4_out1);
        let reducemin1_out1 = { clip1_out1.clone().min_dim(2usize).min_dim(3usize) };
        let reducemax1_out1 = { clip1_out1.max_dim(2usize).max_dim(3usize) };
        let sub3_out1 = reducemax1_out1.clone().sub(reducemin1_out1.clone());
        let add2_out1 = reducemax1_out1.clone().add_scalar(calibration_block_eps);
        let div2_out1 = sub3_out1.div(add2_out1);
        let reducemean4_out1 = { reducemean2_out1.clone().mean_dim(1usize) };
        let reducemean5_out1 = { sub2_out1.clone().mean_dim(1usize) };
        let reducemin2_out1 = { reducemin1_out1.clone().min_dim(1usize) };
        let reducemax2_out1 = { reducemax1_out1.clone().max_dim(1usize) };
        let concat1_out1 = burn::tensor::Tensor::cat(
            [
                reducemean2_out1,
                sub2_out1,
                reducemin1_out1,
                reducemax1_out1,
                div2_out1,
                reducemean4_out1,
                reducemean5_out1,
                reducemin2_out1,
                reducemax2_out1,
            ]
            .into(),
            1,
        );
        let squeeze1_out1 = concat1_out1.squeeze_dims::<2>(&[2, 3]);
        (
            squeeze1_out1,
            pow1_out1,
            averagepool2d1_out1,
            reducemean1_out1,
        )
    }
}
