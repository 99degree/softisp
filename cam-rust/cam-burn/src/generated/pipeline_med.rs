// Generated from ONNX "/data/data/com.termux/files/home/softisp/target/debug/build/cam-burn-4c345273a220b8ad/out/pipeline_med.onnx" by burn-onnx
extern crate alloc;
use burn::nn::pool::AvgPool2d;
use burn::nn::pool::AvgPool2dConfig;
use burn::nn::PaddingConfig2d;
use burn::prelude::*;
use burn_store::BurnpackStore;
use burn_store::ModuleSnapshot;

#[derive(Module, Debug)]
pub struct Model {
    constant1: burn::module::Param<Tensor<4>>,
    constant2: burn::module::Param<Tensor<1>>,
    constant3: burn::module::Param<Tensor<1>>,
    constant4: burn::module::Param<Tensor<1>>,
    averagepool2d1: AvgPool2d,
    #[module(skip)]
    device: Device,
}

#[repr(C, align(256))]
struct Aligned256([u8; 1284usize]);
static ALIGNED_DATA: Aligned256 = Aligned256(*include_bytes!("pipeline_med.bpk"));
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
                "src/generated/pipeline_med.bpk"
            )
        });
        model
    }
}

impl Model {
    #[allow(unused_variables)]
    pub fn new(device: &Device) -> Self {
        let constant1: burn::module::Param<Tensor<4>> = burn::module::Param::uninitialized(
            burn::module::ParamId::new(),
            move |device, _require_grad| {
                Tensor::<4>::zeros([1, 3, 1, 1], (device, burn::tensor::DType::F32))
            },
            device.clone(),
            false,
            [1, 3, 1, 1].into(),
        );
        let constant2: burn::module::Param<Tensor<1>> = burn::module::Param::uninitialized(
            burn::module::ParamId::new(),
            move |device, _require_grad| {
                Tensor::<1>::from_data(
                    burn::tensor::TensorData::from([1f64]),
                    (device, burn::tensor::DType::F32),
                )
            },
            device.clone(),
            false,
            [1].into(),
        );
        let constant3: burn::module::Param<Tensor<1>> = burn::module::Param::uninitialized(
            burn::module::ParamId::new(),
            move |device, _require_grad| {
                Tensor::<1>::from_data(
                    burn::tensor::TensorData::from([0.0000009999999974752427f64]),
                    (device, burn::tensor::DType::F32),
                )
            },
            device.clone(),
            false,
            [1].into(),
        );
        let constant4: burn::module::Param<Tensor<1>> = burn::module::Param::uninitialized(
            burn::module::ParamId::new(),
            move |device, _require_grad| {
                Tensor::<1>::from_data(
                    burn::tensor::TensorData::from([0f64]),
                    (device, burn::tensor::DType::F32),
                )
            },
            device.clone(),
            false,
            [1].into(),
        );
        let averagepool2d1 = AvgPool2dConfig::new([11, 8])
            .with_strides([11, 8])
            .with_padding(PaddingConfig2d::Valid)
            .with_count_include_pad(false)
            .with_ceil_mode(true)
            .init();
        Self {
            constant1,
            constant2,
            constant3,
            constant4,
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
        blc_block_dpc_blc_vals: Tensor<4>,
        blc_block_dpc_zero: f32,
        blc_block_dpc_one: f32,
        blc_block_blc_vals: Tensor<4>,
        blc_block_zero: f32,
        blc_block_one: f32,
        demosaic_block_w: Tensor<4>,
        demosaic_block_b: Tensor<1>,
        ccmblock_ccm_matrix: Tensor<4>,
        ccmblock_ccm_bias: Tensor<1>,
        ccm_block_ccm_zero: f32,
        ccm_block_ccm_one: f32,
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
        calibration_block_eps: f32,
    ) -> (Tensor<2>, Tensor<4>, Tensor<4>, Tensor<2>, Tensor<1>) {
        let constant1_out1 = self.constant1.val();
        let constant2_out1 = self.constant2.val();
        let constant3_out1 = self.constant3.val();
        let constant4_out1 = self.constant4.val();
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
        let sub1_out1 = conv2d1_out1.sub(blc_block_dpc_blc_vals);
        let clip1_out1 = sub1_out1.clamp(blc_block_dpc_zero as f64, blc_block_dpc_one as f64);
        let sub2_out1 = clip1_out1.sub(blc_block_blc_vals);
        let clip2_out1 = sub2_out1.clamp(blc_block_zero as f64, blc_block_one as f64);
        let conv2d2_out1 = burn::tensor::module::conv2d(
            clip2_out1.clone(),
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
        let clip3_out1 = conv2d3_out1.clamp(ccm_block_ccm_zero as f64, ccm_block_ccm_one as f64);
        let mul1_out1 =
            clip3_out1.mul((tone_block_exposure).unsqueeze_dims(&[0isize, 1isize, 2isize]));
        let mul2_out1 =
            mul1_out1.mul((tone_block_contrast).unsqueeze_dims(&[0isize, 1isize, 2isize]));
        let add1_out1 =
            mul2_out1.add((tone_block_brightness).unsqueeze_dims(&[0isize, 1isize, 2isize]));
        let clip4_out1 = add1_out1.clamp(tone_block_zero as f64, tone_block_one as f64);
        let pow1_out1 =
            clip4_out1.powf((tone_block_inv_gamma).unsqueeze_dims(&[0isize, 1isize, 2isize]));
        let conv2d4_out1 = burn::tensor::module::conv2d(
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
        let mul3_out1 = conv2d4_out1.clone().mul(constant1_out1);
        let reducesum1_out1 = { mul3_out1.sum_dim(1usize) };
        let reducemax1_out1 = { conv2d4_out1.clone().max_dim(1usize) };
        let reducemin1_out1 = { conv2d4_out1.clone().min_dim(1usize) };
        let max1_out1 = reducemax1_out1
            .clone()
            .max_pair((constant3_out1).unsqueeze_dims(&[0isize, 1isize, 2isize]));
        let sub3_out1 = reducemax1_out1.sub(reducemin1_out1);
        let div2_out1 = sub3_out1.div(max1_out1);
        let sub4_out1 = (constant2_out1.clone())
            .unsqueeze_dims(&[0isize, 1isize, 2isize])
            .sub(div2_out1);
        let mul4_out1 = (constant4_out1)
            .unsqueeze_dims(&[0isize, 1isize, 2isize])
            .mul(sub4_out1);
        let add2_out1 = (constant2_out1.clone())
            .unsqueeze_dims(&[0isize, 1isize, 2isize])
            .add(mul4_out1);
        let mul5_out1 = saturation_scale.mul(add2_out1);
        let mul6_out1 = conv2d4_out1.mul(mul5_out1.clone());
        let reducemean1_out1 = { mul5_out1.mean_dim(1usize) };
        let sub5_out1 = (constant2_out1)
            .unsqueeze_dims(&[0isize, 1isize, 2isize])
            .sub(reducemean1_out1);
        let mul7_out1 = reducesum1_out1.mul(sub5_out1);
        let add3_out1 = mul7_out1.add(mul6_out1);
        let averagepool2d1_out1 =
            crate::pipeline_support::dynamic_avg_pool(&clip2_out1.clone(), 6, 8);
        let reducemean2_out1 = {
            clip2_out1
                .clone()
                .mean_dim(2usize)
                .mean_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let conv2d5_out1 = burn::tensor::module::conv2d(
            clip2_out1.clone(),
            tone_stats_block_luma_w,
            Some(tone_stats_block_luma_b),
            burn::tensor::ops::ConvOptions::new_with_padding(
                [1, 1],
                [(0usize, 0usize), (0usize, 0usize)],
                [1, 1],
                1,
            ),
        );
        let reducemean3_out1 = {
            conv2d5_out1
                .clone()
                .mean_dim(2usize)
                .mean_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let reducemin2_out1 = {
            conv2d5_out1
                .clone()
                .min_dim(2usize)
                .min_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let reducemax2_out1 = {
            conv2d5_out1
                .clone()
                .max_dim(2usize)
                .max_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let greater1_out1 = conv2d5_out1
            .clone()
            .greater_elem(tone_stats_block_clip_thresh);
        let cast3_out1 = greater1_out1.float().cast(burn::tensor::DType::F32);
        let reducesum2_out1 = {
            cast3_out1
                .sum_dim(2usize)
                .sum_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let less1_out1 = conv2d5_out1
            .clone()
            .lower_elem(tone_stats_block_shadow_thresh);
        let cast5_out1 = less1_out1.float().cast(burn::tensor::DType::F32);
        let reducesum3_out1 = {
            cast5_out1
                .sum_dim(2usize)
                .sum_dim(3usize)
                .squeeze_dims::<2usize>(&[2, 3])
        };
        let size1_out1 = conv2d5_out1.shape().num_elements() as i64;
        let cast7_out1 = size1_out1 as f32;
        let reshape1_out1 = Tensor::<1usize>::from_data(
            burn::tensor::TensorData::from([cast7_out1 as f64]),
            (&self.device, burn::tensor::DType::F32),
        )
        .reshape([1, 1]);
        let reshape2_out1 = reducemean3_out1.reshape([-1]);
        let reshape3_out1 = reducemin2_out1.reshape([-1]);
        let reshape4_out1 = reducemax2_out1.reshape([-1]);
        let reshape5_out1 = reducesum2_out1.reshape([-1]);
        let reshape6_out1 = reducesum3_out1.reshape([-1]);
        let reshape7_out1 = reshape1_out1.reshape([-1]);
        let concat1_out1 = burn::tensor::Tensor::cat(
            [
                reshape2_out1,
                reshape3_out1,
                reshape4_out1,
                reshape5_out1,
                reshape6_out1,
                reshape7_out1,
            ]
            .into(),
            0,
        );
        let mul8_out1 = clip2_out1.clone().mul(clip2_out1.clone());
        let reducemean4_out1 = { clip2_out1.clone().mean_dim(2usize).mean_dim(3usize) };
        let reducemean5_out1 = { mul8_out1.mean_dim(2usize).mean_dim(3usize) };
        let mul9_out1 = reducemean4_out1.clone().mul(reducemean4_out1.clone());
        let sub6_out1 = reducemean5_out1.sub(mul9_out1);
        let reducemin3_out1 = { clip2_out1.clone().min_dim(2usize).min_dim(3usize) };
        let reducemax3_out1 = { clip2_out1.max_dim(2usize).max_dim(3usize) };
        let sub7_out1 = reducemax3_out1.clone().sub(reducemin3_out1.clone());
        let add4_out1 = reducemax3_out1.clone().add_scalar(calibration_block_eps);
        let div3_out1 = sub7_out1.div(add4_out1);
        let reducemean6_out1 = { reducemean4_out1.clone().mean_dim(1usize) };
        let reducemean7_out1 = { sub6_out1.clone().mean_dim(1usize) };
        let reducemin4_out1 = { reducemin3_out1.clone().min_dim(1usize) };
        let reducemax4_out1 = { reducemax3_out1.clone().max_dim(1usize) };
        let concat2_out1 = burn::tensor::Tensor::cat(
            [
                reducemean4_out1,
                sub6_out1,
                reducemin3_out1,
                reducemax3_out1,
                div3_out1,
                reducemean6_out1,
                reducemean7_out1,
                reducemin4_out1,
                reducemax4_out1,
            ]
            .into(),
            1,
        );
        let squeeze1_out1 = concat2_out1.squeeze_dims::<2>(&[2, 3]);
        (
            squeeze1_out1,
            add3_out1,
            averagepool2d1_out1,
            reducemean2_out1,
            concat1_out1,
        )
    }
}
