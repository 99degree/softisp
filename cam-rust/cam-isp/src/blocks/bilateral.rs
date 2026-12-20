//! Bilateral Filter — edge-preserving noise reduction.
//!
//! Smooths images while preserving edges, ideal for low-light denoising.

use crate::onnx::proto::Proto;
use crate::pipeline::BlockKind;
use crate::pipeline::IspBlock;

/// Bilateral filter block — edge-preserving smoothing.
#[derive(Debug)]
pub struct BilateralBlock {
    /// Spatial sigma (controls smoothing radius).
    pub sigma_spatial: f32,
    /// Range sigma (controls edge preservation).
    pub sigma_range: f32,
    /// Kernel size (must be odd).
    pub kernel_size: u32,
    /// Input tensor name (set by wire_blocks).
    input_source: String,
}

impl BilateralBlock {
    /// Create with custom parameters.
    pub fn new(sigma_spatial: f32, sigma_range: f32, kernel_size: u32) -> Self {
        Self {
            sigma_spatial,
            sigma_range,
            kernel_size,
            input_source: String::new(),
        }
    }

    /// Create with default parameters.
    pub fn new_default() -> Self {
        Self::new(3.0, 0.1, 5)
    }

    /// Create for light denoising.
    pub fn new_light() -> Self {
        Self::new(2.0, 0.15, 3)
    }

    /// Create for heavy denoising.
    pub fn new_heavy() -> Self {
        Self::new(5.0, 0.08, 7)
    }
}

impl IspBlock for BilateralBlock {
    fn kinds(&self) -> &'static [BlockKind] {
        &[BlockKind::Bilateral]
    }
    fn id(&self) -> &str {
        "bilateral"
    }

    fn stage_tuning(&self) -> crate::pipeline::StageTuning {
        crate::pipeline::StageTuning {
            bilateral: Some((self.sigma_range, self.kernel_size)),
            ..Default::default()
        }
    }

    fn tensor_ns(&self) -> String {
        "BilateralBlock".to_string()
    }

    fn input_source(&self) -> Option<&str> {
        if self.input_source.is_empty() {
            Some("bilateral/input")
        } else {
            Some(&self.input_source)
        }
    }

    fn set_input_source(&mut self, name: &str) {
        self.input_source = name.into();
    }

    fn frame_tensor(&self) -> Option<&str> {
        Some("bilateral/output")
    }

    fn prev(&self) -> Option<&Box<dyn IspBlock>> {
        None
    }

    fn set_prev(&mut self, _block: Box<dyn IspBlock>) {}

    fn next(&self) -> Option<&Box<dyn IspBlock>> {
        None
    }

    fn set_next(&mut self, _block: Box<dyn IspBlock>) {}

    fn input_value_info(&self) -> Option<Vec<u8>> {
        Some(Proto::value_info(
            self.input_source().unwrap_or("bilateral/input"),
            &[
                Proto::tensor_dim_value(1),
                Proto::tensor_dim_value(3),
                Proto::tensor_dim_param("H"),
                Proto::tensor_dim_param("W"),
            ],
            1,
        ))
    }

    fn output_value_info(&self) -> Option<Vec<u8>> {
        Some(Proto::value_info(
            self.frame_tensor().unwrap_or("bilateral/output"),
            &[
                Proto::tensor_dim_value(1),
                Proto::tensor_dim_value(3),
                Proto::tensor_dim_param("H"),
                Proto::tensor_dim_param("W"),
            ],
            1,
        ))
    }

    fn nodes(&self) -> Vec<Vec<u8>> {
        // Joint (edge-aware) bilateral blend built from standard ONNX ops:
        //
        //   center = box^n(input)                     // local mean
        //   d      = input - center
        //   w      = exp(-d^2 / (2 * sigma_range^2))  // range weight
        //   num    = box(w * input)
        //   den    = box(w)
        //   output = num / (den + eps)
        //
        // `box` is AveragePool over the kernel_size window. Flat regions have
        // d ~ 0, so w ~ 1 and the pixels are averaged; across an edge |d| is
        // large, w ~ 0, and the edge survives. eps keeps the division defined
        // where den underflows. n is chosen so the box cascade approximates a
        // Gaussian of sigma_spatial: n * (kernel_size^2 - 1) / 12 ~ sigma^2.
        let input = if self.input_source.is_empty() {
            "bilateral/input"
        } else {
            &self.input_source
        };
        let ns = self.tensor_ns();
        let kernel = self.kernel_size.max(3) as i64;
        let pad = kernel / 2;

        let box_attrs = || {
            vec![
                Proto::attribute_ints("kernel_shape", &[kernel, kernel]),
                Proto::attribute_ints("strides", &[1, 1]),
                Proto::attribute_ints("pads", &[pad, pad, pad, pad]),
            ]
        };

        let mut nodes = Vec::new();

        // Spatial term: n box passes approximate the Gaussian of sigma_spatial.
        let variance = ((kernel * kernel - 1) as f32) / 12.0;
        let sigma = self.sigma_spatial.max(0.1);
        let passes = ((sigma * sigma / variance).round() as usize).clamp(1, 3);
        let mut center = input.to_string();
        for i in 0..passes {
            let next = format!("{}/center{}", ns, i);
            nodes.push(Proto::node(
                "AveragePool",
                &[&center],
                &[&next],
                &box_attrs(),
            ));
            center = next;
        }

        // Range term: Gaussian falloff on the local contrast |input - center|.
        let diff = format!("{}/diff", ns);
        nodes.push(Proto::node("Sub", &[input, &center], &[&diff], &[]));
        let sq = format!("{}/sq", ns);
        nodes.push(Proto::node("Mul", &[&diff, &diff], &[&sq], &[]));
        let exponent = format!("{}/exponent", ns);
        nodes.push(Proto::node(
            "Mul",
            &[&sq, &format!("{}/range_scale", ns)],
            &[&exponent],
            &[],
        ));
        let weight = format!("{}/weight", ns);
        nodes.push(Proto::node("Exp", &[&exponent], &[&weight], &[]));

        // Normalized weighted average: sum(w * input) / (sum(w) + eps).
        let weighted = format!("{}/weighted", ns);
        nodes.push(Proto::node("Mul", &[&weight, input], &[&weighted], &[]));
        let num = format!("{}/num", ns);
        nodes.push(Proto::node(
            "AveragePool",
            &[&weighted],
            &[&num],
            &box_attrs(),
        ));
        let den = format!("{}/den", ns);
        nodes.push(Proto::node(
            "AveragePool",
            &[&weight],
            &[&den],
            &box_attrs(),
        ));
        let den_eps = format!("{}/den_eps", ns);
        nodes.push(Proto::node(
            "Add",
            &[&den, &format!("{}/eps", ns)],
            &[&den_eps],
            &[],
        ));
        nodes.push(Proto::node(
            "Div",
            &[&num, &den_eps],
            &[self.frame_tensor().unwrap_or("bilateral/output")],
            &[],
        ));

        nodes
    }

    fn initializers(&self) -> Vec<Vec<u8>> {
        let ns = self.tensor_ns();
        let sigma = self.sigma_range.max(1e-3);
        vec![
            Proto::tensor_proto_float(
                &format!("{}/range_scale", ns),
                &[1],
                &[-1.0 / (2.0 * sigma * sigma)],
            ),
            Proto::tensor_proto_float(&format!("{}/eps", ns), &[1], &[1e-6]),
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_bilateral_creation() {
        let block = BilateralBlock::new(3.0, 0.1, 5);
        assert_eq!(block.id(), "bilateral");
        assert_eq!(block.sigma_spatial, 3.0);
    }

    #[test]
    fn test_bilateral_default() {
        let block = BilateralBlock::new_default();
        assert!(block.sigma_spatial > 0.0);
        assert!(block.sigma_range > 0.0);
    }

    fn has_op(nodes: &[Vec<u8>], op: &[u8]) -> bool {
        nodes.iter().any(|n| n.windows(op.len()).any(|w| w == op))
    }

    #[test]
    fn test_bilateral_nodes() {
        let block = BilateralBlock::new_default();
        let nodes = block.nodes();
        assert!(!nodes.is_empty());
        // Spatial term, Gaussian range term, and the normalized blend.
        assert!(has_op(&nodes, b"AveragePool"));
        assert!(has_op(&nodes, b"Exp"));
        assert!(has_op(&nodes, b"Div"));
        // The old box-blur shortcut must be gone.
        assert!(!has_op(&nodes, b"Identity"));
        // The final node writes the block output.
        let out = block.frame_tensor().unwrap();
        assert!(nodes
            .last()
            .unwrap()
            .windows(out.len())
            .any(|w| w == out.as_bytes()));
    }

    #[test]
    fn test_bilateral_initializers() {
        let block = BilateralBlock::new_default();
        let inits = block.initializers();
        assert_eq!(inits.len(), 2);
        let has_init = |name: &str| {
            inits
                .iter()
                .any(|t| t.windows(name.len()).any(|w| w == name.as_bytes()))
        };
        assert!(has_init("BilateralBlock/range_scale"));
        assert!(has_init("BilateralBlock/eps"));
    }

    #[test]
    fn test_bilateral_shapes() {
        let block = BilateralBlock::new_default();
        assert!(block.input_source().is_some());
        assert!(block.frame_tensor().is_some());
    }
}
