//! Shared helpers patched into generated Burn pipeline models.

use burn::prelude::Tensor;
use burn::tensor::ops::AvgPoolOptions;

/// Zone pooling with a kernel derived from the live frame size.
///
/// `burn-onnx` imports `AveragePool` as a fixed `AvgPool2d` module sized for the
/// resolution used at generation time. Rebuilding that layer from the current
/// tensor shape keeps the zone count stable without a model per resolution.
pub(crate) fn dynamic_avg_pool(input: &Tensor<4>, zones_h: usize, zones_w: usize) -> Tensor<4> {
    let [_, _, height, width] = input.dims();
    let kernel_h = height.div_ceil(zones_h).max(1);
    let kernel_w = width.div_ceil(zones_w).max(1);
    burn::tensor::module::avg_pool2d(
        input.clone(),
        AvgPoolOptions::new([kernel_h, kernel_w])
            .with_count_include_pad(false)
            .with_ceil_mode(true),
    )
}
