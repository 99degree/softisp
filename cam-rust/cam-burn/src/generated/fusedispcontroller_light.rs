// Generated from ONNX "../../isp-rectifier/models/fusedispcontroller_light.onnx" by burn-onnx
extern crate alloc;
use burn::nn::conv::Conv1d;
use burn::nn::conv::Conv1dConfig;
use burn::nn::pool::AvgPool2d;
use burn::nn::pool::AvgPool2dConfig;
use burn::nn::pool::MaxPool1d;
use burn::nn::pool::MaxPool1dConfig;
use burn::nn::Linear;
use burn::nn::LinearConfig;
use burn::nn::PaddingConfig1d;
use burn::nn::PaddingConfig2d;
use burn::prelude::*;
use burn::tensor::Bytes;
use burn_store::BurnpackStore;
use burn_store::ModuleSnapshot;

#[derive(Module, Debug)]
pub struct Model {
    conv1d1: Conv1d,
    maxpool1d1: MaxPool1d,
    conv1d2: Conv1d,
    maxpool1d2: MaxPool1d,
    conv1d3: Conv1d,
    averagepool2d1: AvgPool2d,
    linear1: Linear,
    linear2: Linear,
    linear3: Linear,
    linear4: Linear,
    linear5: Linear,
    linear6: Linear,
    linear7: Linear,
    linear8: Linear,
    linear9: Linear,
    linear10: Linear,
    linear11: Linear,
    #[module(skip)]
    device: Device,
}

#[repr(C, align(256))]
struct Aligned256([u8; 465668usize]);
static ALIGNED_DATA: Aligned256 = Aligned256(*include_bytes!("fusedispcontroller_light.bpk"));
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
                "src/generated/fusedispcontroller_light.bpk"
            )
        });
        model
    }

    /// Load model weights from in-memory bytes.
    ///
    /// The bytes must be the contents of a `.bpk` file.
    pub fn from_bytes(bytes: Bytes, device: &Device) -> Self {
        let mut model = Self::new(device);
        let mut store = BurnpackStore::from_bytes(Some(bytes));
        model
            .load_from(&mut store)
            .unwrap_or_else(|e| panic!("Failed to load burnpack bytes: {e}"));
        model
    }
}

impl Model {
    #[allow(unused_variables)]
    pub fn new(device: &Device) -> Self {
        let conv1d1 = Conv1dConfig::new(1, 8, 5)
            .with_stride(1)
            .with_padding(PaddingConfig1d::Explicit(2, 2))
            .with_dilation(1)
            .with_groups(1)
            .with_bias(true)
            .init(device);
        let maxpool1d1 = MaxPool1dConfig::new(2)
            .with_stride(2)
            .with_padding(PaddingConfig1d::Valid)
            .with_dilation(1)
            .with_ceil_mode(false)
            .init();
        let conv1d2 = Conv1dConfig::new(8, 16, 3)
            .with_stride(1)
            .with_padding(PaddingConfig1d::Explicit(1, 1))
            .with_dilation(1)
            .with_groups(1)
            .with_bias(true)
            .init(device);
        let maxpool1d2 = MaxPool1dConfig::new(2)
            .with_stride(2)
            .with_padding(PaddingConfig1d::Valid)
            .with_dilation(1)
            .with_ceil_mode(false)
            .init();
        let conv1d3 = Conv1dConfig::new(16, 32, 3)
            .with_stride(1)
            .with_padding(PaddingConfig1d::Explicit(1, 1))
            .with_dilation(1)
            .with_groups(1)
            .with_bias(true)
            .init(device);
        let averagepool2d1 = AvgPool2dConfig::new([1, 4])
            .with_strides([1, 4])
            .with_padding(PaddingConfig2d::Valid)
            .with_count_include_pad(true)
            .with_ceil_mode(false)
            .init();
        let linear1 = LinearConfig::new(52, 64).with_bias(true).init(device);
        let linear2 = LinearConfig::new(64, 128).with_bias(true).init(device);
        let linear3 = LinearConfig::new(640, 128).with_bias(true).init(device);
        let linear4 = LinearConfig::new(128, 32).with_bias(true).init(device);
        let linear5 = LinearConfig::new(32, 3).with_bias(true).init(device);
        let linear6 = LinearConfig::new(128, 64).with_bias(true).init(device);
        let linear7 = LinearConfig::new(64, 9).with_bias(true).init(device);
        let linear8 = LinearConfig::new(128, 32).with_bias(true).init(device);
        let linear9 = LinearConfig::new(32, 7).with_bias(true).init(device);
        let linear10 = LinearConfig::new(128, 16).with_bias(true).init(device);
        let linear11 = LinearConfig::new(16, 1).with_bias(true).init(device);
        Self {
            conv1d1,
            maxpool1d1,
            conv1d2,
            maxpool1d2,
            conv1d3,
            averagepool2d1,
            linear1,
            linear2,
            linear3,
            linear4,
            linear5,
            linear6,
            linear7,
            linear8,
            linear9,
            linear10,
            linear11,
            device: device.clone(),
        }
    }

    #[allow(clippy::let_and_return, clippy::approx_constant)]
    pub fn forward(
        &self,
        histogram: Tensor<2>,
        metadata: Tensor<2>,
    ) -> (Tensor<2>, Tensor<2>, Tensor<2>, Tensor<2>) {
        let constant31_out1: [i64; 1] = [512i64];
        let shape1_out1: [i64; 1] = {
            let axes = &metadata.clone().dims()[0..1];
            let mut output = [0i64; 1];
            for i in 0..1 {
                output[i] = axes[i] as i64;
            }
            output
        };
        let unsqueeze1_out1: Tensor<3> = histogram.unsqueeze_dims::<3>(&[1]);
        let conv1d1_out1 = self.conv1d1.forward(unsqueeze1_out1);
        let relu1_out1 = burn::tensor::activation::relu(conv1d1_out1);
        let maxpool1d1_out1 = self.maxpool1d1.forward(relu1_out1);
        let conv1d2_out1 = self.conv1d2.forward(maxpool1d1_out1);
        let relu2_out1 = burn::tensor::activation::relu(conv1d2_out1);
        let maxpool1d2_out1 = self.maxpool1d2.forward(relu2_out1);
        let conv1d3_out1 = self.conv1d3.forward(maxpool1d2_out1);
        let relu3_out1 = burn::tensor::activation::relu(conv1d3_out1);
        let unsqueeze2_out1: Tensor<4> = relu3_out1.unsqueeze_dims::<4>(&[-2]);
        let averagepool2d1_out1 = self.averagepool2d1.forward(unsqueeze2_out1);
        let squeeze1_out1 = averagepool2d1_out1.squeeze_dims::<3>(&[-2]);
        let concat1_out1: [i64; 2usize] = [&shape1_out1[..], &constant31_out1[..]]
            .concat()
            .try_into()
            .unwrap();
        let reshape1_out1 = squeeze1_out1.reshape(concat1_out1);
        let linear1_out1 = self.linear1.forward(metadata);
        let relu4_out1 = burn::tensor::activation::relu(linear1_out1);
        let linear2_out1 = self.linear2.forward(relu4_out1);
        let relu5_out1 = burn::tensor::activation::relu(linear2_out1);
        let concat2_out1 = burn::tensor::Tensor::cat([reshape1_out1, relu5_out1].into(), 1);
        let linear3_out1 = self.linear3.forward(concat2_out1);
        let relu6_out1 = burn::tensor::activation::relu(linear3_out1);
        let linear4_out1 = self.linear4.forward(relu6_out1.clone());
        let relu7_out1 = burn::tensor::activation::relu(linear4_out1);
        let linear5_out1 = self.linear5.forward(relu7_out1);
        let linear6_out1 = self.linear6.forward(relu6_out1.clone());
        let relu8_out1 = burn::tensor::activation::relu(linear6_out1);
        let linear7_out1 = self.linear7.forward(relu8_out1);
        let linear8_out1 = self.linear8.forward(relu6_out1.clone());
        let relu9_out1 = burn::tensor::activation::relu(linear8_out1);
        let linear9_out1 = self.linear9.forward(relu9_out1);
        let linear10_out1 = self.linear10.forward(relu6_out1);
        let relu10_out1 = burn::tensor::activation::relu(linear10_out1);
        let linear11_out1 = self.linear11.forward(relu10_out1);
        (linear5_out1, linear7_out1, linear9_out1, linear11_out1)
    }
}
