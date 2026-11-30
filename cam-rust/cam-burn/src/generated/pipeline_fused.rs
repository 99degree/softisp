// Generated from ONNX "/data/data/com.termux/files/home/softisp/target/debug/build/cam-burn/c49086124856b703/out/pipeline_fused.onnx" by burn-onnx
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
static ALIGNED_DATA: Aligned256 = Aligned256(*include_bytes!("pipeline_fused.bpk"));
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
                "src/generated/pipeline_fused.bpk"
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
        raw_frame: Tensor<4, Int>,
        isp_unpack32_blc_blc_vals: Tensor<4>,
        isp_unpack32_blc_max_val: Tensor<1>,
        isp_unpack32_blc_cfa_w: Tensor<4>,
        isp_unpack32_blc_cfa_b: Tensor<1>,
        demosaicccmblock_w: Tensor<4>,
        demosaicccmblock_b: Tensor<1>,
        demosaic_ccm_block_zero: f32,
        demosaic_ccm_block_one: f32,
        tone_block_contrast: Tensor<1>,
        tone_block_brightness: Tensor<1>,
        tone_block_exposure: Tensor<1>,
        tone_block_zero: f32,
        tone_block_one: f32,
        tone_block_inv_gamma: Tensor<1>,
        ee_block_kernel_ee: Tensor<4>,
        ee_block_bias_ee: Tensor<1>,
        saturation_scale: Tensor<4>,
        tone_stats_block_luma_w: Tensor<4>,
        tone_stats_block_luma_b: Tensor<1>,
        tone_stats_block_clip_thresh: f32,
        tone_stats_block_shadow_thresh: f32,
        coarse_histogram_block_luma_w: Tensor<4>,
        coarse_histogram_block_luma_b: Tensor<1>,
        coarse_histogram_block_e1: f32,
        coarse_histogram_block_e2: f32,
        coarse_histogram_block_e3: f32,
        coarse_histogram_block_e4: f32,
        coarse_histogram_block_e5: f32,
        coarse_histogram_block_e6: f32,
        coarse_histogram_block_e7: f32,
        coarse_histogram_block_e8: f32,
        coarse_histogram_block_e9: f32,
        coarse_histogram_block_e10: f32,
        coarse_histogram_block_e11: f32,
        coarse_histogram_block_e12: f32,
        coarse_histogram_block_e13: f32,
        coarse_histogram_block_e14: f32,
        coarse_histogram_block_e15: f32,
        coarse_histogram_block_axis: Tensor<1, Int>,
        calibration_block_eps: f32,
    ) -> (
        Tensor<2>,
        Tensor<4>,
        Tensor<4>,
        Tensor<2>,
        Tensor<1>,
        Tensor<1>,
    ) {
        let cast1_out1 = raw_frame.float().cast(burn::tensor::DType::F32);
        let div1_out1 =
            cast1_out1.div((isp_unpack32_blc_max_val).unsqueeze_dims(&[0isize, 1isize, 2isize]));
        let sub1_out1 = div1_out1.sub(isp_unpack32_blc_blc_vals);
        let conv2d1_out1 = burn::tensor::module::conv2d(
            sub1_out1,
            isp_unpack32_blc_cfa_w,
            Some(isp_unpack32_blc_cfa_b),
            burn::tensor::ops::ConvOptions::new_with_padding(
                [2, 1],
                [(0usize, 0usize), (0usize, 0usize)],
                [1, 1],
                1,
            ),
        );
        let conv2d2_out1 = burn::tensor::module::conv2d(
            conv2d1_out1.clone(),
            demosaicccmblock_w,
            Some(demosaicccmblock_b),
            burn::tensor::ops::ConvOptions::new_with_padding(
                [1, 1],
                [(0usize, 0usize), (0usize, 0usize)],
                [1, 1],
                1,
            ),
        );
        let clip1_out1 = conv2d2_out1.clamp(
            demosaic_ccm_block_zero as f64,
            demosaic_ccm_block_one as f64,
        );
        let mul1_out1 =
            clip1_out1.mul((tone_block_exposure).unsqueeze_dims(&[0isize, 1isize, 2isize]));
        let mul2_out1 =
            mul1_out1.mul((tone_block_contrast).unsqueeze_dims(&[0isize, 1isize, 2isize]));
        let add1_out1 =
            mul2_out1.add((tone_block_brightness).unsqueeze_dims(&[0isize, 1isize, 2isize]));
        let clip2_out1 = add1_out1.clamp(tone_block_zero as f64, tone_block_one as f64);
        let pow1_out1 =
            clip2_out1.powf((tone_block_inv_gamma).unsqueeze_dims(&[0isize, 1isize, 2isize]));
        let conv2d3_out1 = burn::tensor::module::conv2d(
            pow1_out1,
            ee_block_kernel_ee,
            Some(ee_block_bias_ee),
            burn::tensor::ops::ConvOptions::new_with_padding(
                [1, 1],
                [(1usize, 1usize), (1usize, 1usize)],
                [1, 1],
                3,
            ),
        );
        let mul3_out1 = conv2d3_out1.mul(saturation_scale);
        let averagepool2d1_out1 =
            crate::pipeline_support::dynamic_avg_pool(&conv2d1_out1.clone(), 6, 8);
        let reducemean1_out1 = {
            conv2d1_out1
                .clone()
                .mean_dim(2usize)
                .mean_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let conv2d4_out1 = burn::tensor::module::conv2d(
            conv2d1_out1.clone(),
            tone_stats_block_luma_w,
            Some(tone_stats_block_luma_b),
            burn::tensor::ops::ConvOptions::new_with_padding(
                [1, 1],
                [(0usize, 0usize), (0usize, 0usize)],
                [1, 1],
                1,
            ),
        );
        let reducemean2_out1 = {
            conv2d4_out1
                .clone()
                .mean_dim(2usize)
                .mean_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let reducemin1_out1 = {
            conv2d4_out1
                .clone()
                .min_dim(2usize)
                .min_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let reducemax1_out1 = {
            conv2d4_out1
                .clone()
                .max_dim(2usize)
                .max_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let greater1_out1 = conv2d4_out1
            .clone()
            .greater_elem(tone_stats_block_clip_thresh);
        let cast2_out1 = greater1_out1.float().cast(burn::tensor::DType::F32);
        let reducesum1_out1 = {
            cast2_out1
                .sum_dim(2usize)
                .sum_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let less1_out1 = conv2d4_out1
            .clone()
            .lower_elem(tone_stats_block_shadow_thresh);
        let cast3_out1 = less1_out1.float().cast(burn::tensor::DType::F32);
        let reducesum2_out1 = {
            cast3_out1
                .sum_dim(2usize)
                .sum_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let size1_out1 = conv2d4_out1.shape().num_elements() as i64;
        let reshape1_out1 = reducemean2_out1.reshape([-1]);
        let reshape2_out1 = reducemin1_out1.reshape([-1]);
        let reshape3_out1 = reducemax1_out1.reshape([-1]);
        let reshape4_out1 = reducesum1_out1.reshape([-1]);
        let reshape5_out1 = reducesum2_out1.reshape([-1]);
        let cast9_out1 = size1_out1 as f32;
        let concat1_out1 = {
            let scalar_as_tensor_5: Tensor<1> = Tensor::from_data(
                burn::tensor::TensorData::from([cast9_out1]),
                (&self.device, burn::tensor::DType::F32),
            );
            burn::tensor::Tensor::cat(
                [
                    reshape1_out1,
                    reshape2_out1,
                    reshape3_out1,
                    reshape4_out1,
                    reshape5_out1,
                    scalar_as_tensor_5,
                ]
                .into(),
                0,
            )
        };
        let conv2d5_out1 = burn::tensor::module::conv2d(
            conv2d1_out1.clone(),
            coarse_histogram_block_luma_w,
            Some(coarse_histogram_block_luma_b),
            burn::tensor::ops::ConvOptions::new_with_padding(
                [1, 1],
                [(0usize, 0usize), (0usize, 0usize)],
                [1, 1],
                1,
            ),
        );
        let less2_out1 = conv2d5_out1.clone().lower_elem(coarse_histogram_block_e1);
        let cast10_out1 = less2_out1.float().cast(burn::tensor::DType::F32);
        let greater2_out1 = conv2d5_out1.clone().greater_elem(coarse_histogram_block_e1);
        let cast11_out1 = greater2_out1.float().cast(burn::tensor::DType::F32);
        let less3_out1 = conv2d5_out1.clone().lower_elem(coarse_histogram_block_e2);
        let cast12_out1 = less3_out1.float().cast(burn::tensor::DType::F32);
        let mul4_out1 = cast11_out1.mul(cast12_out1);
        let greater3_out1 = conv2d5_out1.clone().greater_elem(coarse_histogram_block_e2);
        let cast13_out1 = greater3_out1.float().cast(burn::tensor::DType::F32);
        let less4_out1 = conv2d5_out1.clone().lower_elem(coarse_histogram_block_e3);
        let cast14_out1 = less4_out1.float().cast(burn::tensor::DType::F32);
        let mul5_out1 = cast13_out1.mul(cast14_out1);
        let greater4_out1 = conv2d5_out1.clone().greater_elem(coarse_histogram_block_e3);
        let cast15_out1 = greater4_out1.float().cast(burn::tensor::DType::F32);
        let less5_out1 = conv2d5_out1.clone().lower_elem(coarse_histogram_block_e4);
        let cast16_out1 = less5_out1.float().cast(burn::tensor::DType::F32);
        let mul6_out1 = cast15_out1.mul(cast16_out1);
        let greater5_out1 = conv2d5_out1.clone().greater_elem(coarse_histogram_block_e4);
        let cast17_out1 = greater5_out1.float().cast(burn::tensor::DType::F32);
        let less6_out1 = conv2d5_out1.clone().lower_elem(coarse_histogram_block_e5);
        let cast18_out1 = less6_out1.float().cast(burn::tensor::DType::F32);
        let mul7_out1 = cast17_out1.mul(cast18_out1);
        let greater6_out1 = conv2d5_out1.clone().greater_elem(coarse_histogram_block_e5);
        let cast19_out1 = greater6_out1.float().cast(burn::tensor::DType::F32);
        let less7_out1 = conv2d5_out1.clone().lower_elem(coarse_histogram_block_e6);
        let cast20_out1 = less7_out1.float().cast(burn::tensor::DType::F32);
        let mul8_out1 = cast19_out1.mul(cast20_out1);
        let greater7_out1 = conv2d5_out1.clone().greater_elem(coarse_histogram_block_e6);
        let cast21_out1 = greater7_out1.float().cast(burn::tensor::DType::F32);
        let less8_out1 = conv2d5_out1.clone().lower_elem(coarse_histogram_block_e7);
        let cast22_out1 = less8_out1.float().cast(burn::tensor::DType::F32);
        let mul9_out1 = cast21_out1.mul(cast22_out1);
        let greater8_out1 = conv2d5_out1.clone().greater_elem(coarse_histogram_block_e7);
        let cast23_out1 = greater8_out1.float().cast(burn::tensor::DType::F32);
        let less9_out1 = conv2d5_out1.clone().lower_elem(coarse_histogram_block_e8);
        let cast24_out1 = less9_out1.float().cast(burn::tensor::DType::F32);
        let mul10_out1 = cast23_out1.mul(cast24_out1);
        let greater9_out1 = conv2d5_out1.clone().greater_elem(coarse_histogram_block_e8);
        let cast25_out1 = greater9_out1.float().cast(burn::tensor::DType::F32);
        let less10_out1 = conv2d5_out1.clone().lower_elem(coarse_histogram_block_e9);
        let cast26_out1 = less10_out1.float().cast(burn::tensor::DType::F32);
        let mul11_out1 = cast25_out1.mul(cast26_out1);
        let greater10_out1 = conv2d5_out1.clone().greater_elem(coarse_histogram_block_e9);
        let cast27_out1 = greater10_out1.float().cast(burn::tensor::DType::F32);
        let less11_out1 = conv2d5_out1.clone().lower_elem(coarse_histogram_block_e10);
        let cast28_out1 = less11_out1.float().cast(burn::tensor::DType::F32);
        let mul12_out1 = cast27_out1.mul(cast28_out1);
        let greater11_out1 = conv2d5_out1
            .clone()
            .greater_elem(coarse_histogram_block_e10);
        let cast29_out1 = greater11_out1.float().cast(burn::tensor::DType::F32);
        let less12_out1 = conv2d5_out1.clone().lower_elem(coarse_histogram_block_e11);
        let cast30_out1 = less12_out1.float().cast(burn::tensor::DType::F32);
        let mul13_out1 = cast29_out1.mul(cast30_out1);
        let greater12_out1 = conv2d5_out1
            .clone()
            .greater_elem(coarse_histogram_block_e11);
        let cast31_out1 = greater12_out1.float().cast(burn::tensor::DType::F32);
        let less13_out1 = conv2d5_out1.clone().lower_elem(coarse_histogram_block_e12);
        let cast32_out1 = less13_out1.float().cast(burn::tensor::DType::F32);
        let mul14_out1 = cast31_out1.mul(cast32_out1);
        let greater13_out1 = conv2d5_out1
            .clone()
            .greater_elem(coarse_histogram_block_e12);
        let cast33_out1 = greater13_out1.float().cast(burn::tensor::DType::F32);
        let less14_out1 = conv2d5_out1.clone().lower_elem(coarse_histogram_block_e13);
        let cast34_out1 = less14_out1.float().cast(burn::tensor::DType::F32);
        let mul15_out1 = cast33_out1.mul(cast34_out1);
        let greater14_out1 = conv2d5_out1
            .clone()
            .greater_elem(coarse_histogram_block_e13);
        let cast35_out1 = greater14_out1.float().cast(burn::tensor::DType::F32);
        let less15_out1 = conv2d5_out1.clone().lower_elem(coarse_histogram_block_e14);
        let cast36_out1 = less15_out1.float().cast(burn::tensor::DType::F32);
        let mul16_out1 = cast35_out1.mul(cast36_out1);
        let greater15_out1 = conv2d5_out1
            .clone()
            .greater_elem(coarse_histogram_block_e14);
        let cast37_out1 = greater15_out1.float().cast(burn::tensor::DType::F32);
        let less16_out1 = conv2d5_out1.clone().lower_elem(coarse_histogram_block_e15);
        let cast38_out1 = less16_out1.float().cast(burn::tensor::DType::F32);
        let mul17_out1 = cast37_out1.mul(cast38_out1);
        let greater16_out1 = conv2d5_out1.greater_elem(coarse_histogram_block_e15);
        let cast39_out1 = greater16_out1.float().cast(burn::tensor::DType::F32);
        let reducesum3_out1 = {
            cast10_out1
                .sum_dim(2usize)
                .sum_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let reducesum4_out1 = {
            mul4_out1
                .sum_dim(2usize)
                .sum_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let reducesum5_out1 = {
            mul5_out1
                .sum_dim(2usize)
                .sum_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let reducesum6_out1 = {
            mul6_out1
                .sum_dim(2usize)
                .sum_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let reducesum7_out1 = {
            mul7_out1
                .sum_dim(2usize)
                .sum_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let reducesum8_out1 = {
            mul8_out1
                .sum_dim(2usize)
                .sum_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let reducesum9_out1 = {
            mul9_out1
                .sum_dim(2usize)
                .sum_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let reducesum10_out1 = {
            mul10_out1
                .sum_dim(2usize)
                .sum_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let reducesum11_out1 = {
            mul11_out1
                .sum_dim(2usize)
                .sum_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let reducesum12_out1 = {
            mul12_out1
                .sum_dim(2usize)
                .sum_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let reducesum13_out1 = {
            mul13_out1
                .sum_dim(2usize)
                .sum_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let reducesum14_out1 = {
            mul14_out1
                .sum_dim(2usize)
                .sum_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let reducesum15_out1 = {
            mul15_out1
                .sum_dim(2usize)
                .sum_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let reducesum16_out1 = {
            mul16_out1
                .sum_dim(2usize)
                .sum_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let reducesum17_out1 = {
            mul17_out1
                .sum_dim(2usize)
                .sum_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let reducesum18_out1 = {
            cast39_out1
                .sum_dim(2usize)
                .sum_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let reshape7_out1 = reducesum3_out1.reshape([-1]);
        let reshape8_out1 = reducesum4_out1.reshape([-1]);
        let reshape9_out1 = reducesum5_out1.reshape([-1]);
        let reshape10_out1 = reducesum6_out1.reshape([-1]);
        let reshape11_out1 = reducesum7_out1.reshape([-1]);
        let reshape12_out1 = reducesum8_out1.reshape([-1]);
        let reshape13_out1 = reducesum9_out1.reshape([-1]);
        let reshape14_out1 = reducesum10_out1.reshape([-1]);
        let reshape15_out1 = reducesum11_out1.reshape([-1]);
        let reshape16_out1 = reducesum12_out1.reshape([-1]);
        let reshape17_out1 = reducesum13_out1.reshape([-1]);
        let reshape18_out1 = reducesum14_out1.reshape([-1]);
        let reshape19_out1 = reducesum15_out1.reshape([-1]);
        let reshape20_out1 = reducesum16_out1.reshape([-1]);
        let reshape21_out1 = reducesum17_out1.reshape([-1]);
        let reshape22_out1 = reducesum18_out1.reshape([-1]);
        let cast56_out1 = coarse_histogram_block_axis
            .float()
            .cast(burn::tensor::DType::F32);
        let concat2_out1 = burn::tensor::Tensor::cat(
            [
                reshape7_out1,
                reshape8_out1,
                reshape9_out1,
                reshape10_out1,
                reshape11_out1,
                reshape12_out1,
                reshape13_out1,
                reshape14_out1,
                reshape15_out1,
                reshape16_out1,
                reshape17_out1,
                reshape18_out1,
                reshape19_out1,
                reshape20_out1,
                reshape21_out1,
                reshape22_out1,
                cast56_out1,
            ]
            .into(),
            0,
        );
        let mul18_out1 = conv2d1_out1.clone().mul(conv2d1_out1.clone());
        let reducemean3_out1 = { conv2d1_out1.clone().mean_dim(2usize).mean_dim(3usize) };
        let reducemean4_out1 = { mul18_out1.mean_dim(2usize).mean_dim(3usize) };
        let mul19_out1 = reducemean3_out1.clone().mul(reducemean3_out1.clone());
        let sub2_out1 = reducemean4_out1.sub(mul19_out1);
        let reducemin2_out1 = { conv2d1_out1.clone().min_dim(2usize).min_dim(3usize) };
        let reducemax2_out1 = { conv2d1_out1.max_dim(2usize).max_dim(3usize) };
        let sub3_out1 = reducemax2_out1.clone().sub(reducemin2_out1.clone());
        let add2_out1 = reducemax2_out1.clone().add_scalar(calibration_block_eps);
        let div2_out1 = sub3_out1.div(add2_out1);
        let reducemean5_out1 = { reducemean3_out1.clone().mean_dim(1usize) };
        let reducemean6_out1 = { sub2_out1.clone().mean_dim(1usize) };
        let reducemin3_out1 = { reducemin2_out1.clone().min_dim(1usize) };
        let reducemax3_out1 = { reducemax2_out1.clone().max_dim(1usize) };
        let concat3_out1 = burn::tensor::Tensor::cat(
            [
                reducemean3_out1,
                sub2_out1,
                reducemin2_out1,
                reducemax2_out1,
                div2_out1,
                reducemean5_out1,
                reducemean6_out1,
                reducemin3_out1,
                reducemax3_out1,
            ]
            .into(),
            1,
        );
        let squeeze1_out1 = concat3_out1.squeeze_dims::<2>(&[2, 3]);
        (
            squeeze1_out1,
            mul3_out1,
            averagepool2d1_out1,
            reducemean1_out1,
            concat1_out1,
            concat2_out1,
        )
    }
}
