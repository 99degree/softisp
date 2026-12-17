//! Saturation Control — adjust color intensity.
//!
//! Modifies color saturation while preserving luminance.

use crate::onnx::proto::Proto;
use crate::pipeline::BlockKind;
use crate::pipeline::IspBlock;

/// Saturation control block.
#[derive(Debug)]
pub struct SaturationBlock {
    /// Saturation factor (0.0 = grayscale, 1.0 = normal, >1.0 = boosted).
    pub saturation: f32,
    /// Vibrance (smart saturation that protects skin tones).
    pub vibrance: f32,
    /// Input tensor name (set by wire_blocks).
    input_source: String,
}

impl SaturationBlock {
    /// Create with custom saturation.
    pub fn new(saturation: f32) -> Self {
        Self {
            saturation,
            vibrance: 0.0,
            input_source: String::new(),
        }
    }

    /// Create with saturation and vibrance.
    pub fn new_with_vibrance(saturation: f32, vibrance: f32) -> Self {
        Self {
            saturation,
            vibrance,
            input_source: String::new(),
        }
    }

    /// Create default (normal saturation).
    pub fn new_default() -> Self {
        Self::new(1.0)
    }

    /// Create for grayscale output.
    pub fn new_grayscale() -> Self {
        Self::new(0.0)
    }

    /// Create for vivid colors.
    pub fn new_vivid() -> Self {
        Self::new_with_vibrance(1.3, 0.3)
    }
}

impl IspBlock for SaturationBlock {
    fn kinds(&self) -> &'static [BlockKind] {
        &[BlockKind::Saturation]
    }
    fn id(&self) -> &str {
        "saturation"
    }

    fn tensor_ns(&self) -> String {
        "SaturationBlock".to_string()
    }

    fn input_source(&self) -> Option<&str> {
        if self.input_source.is_empty() {
            Some("saturation/input")
        } else {
            Some(&self.input_source)
        }
    }

    fn set_input_source(&mut self, name: &str) {
        self.input_source = name.into();
    }

    fn frame_tensor(&self) -> Option<&str> {
        Some("saturation/output")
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
            self.input_source().unwrap_or("saturation/input"),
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
            self.frame_tensor().unwrap_or("saturation/output"),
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
        let input = if self.input_source.is_empty() {
            "saturation/input"
        } else {
            &self.input_source
        };
        let ns = self.tensor_ns();
        let n = |suffix: &str| format!("{ns}/{suffix}");
        let reduce_channels = [
            Proto::attribute_ints("axes", &[1]),
            Proto::attribute_int("keepdims", 1),
        ];
        vec![
            // Luma Y = 0.299R + 0.587G + 0.114B.
            Proto::node("Mul", &[input, &n("luma_w")], &[&n("luma_c")], &[]),
            Proto::node(
                "ReduceSum",
                &[&n("luma_c")],
                &[&n("luma")],
                &reduce_channels,
            ),
            // Per-pixel saturation S = (max - min) / max.
            Proto::node("ReduceMax", &[input], &[&n("max_c")], &reduce_channels),
            Proto::node("ReduceMin", &[input], &[&n("min_c")], &reduce_channels),
            Proto::node("Max", &[&n("max_c"), &n("eps")], &[&n("max_safe")], &[]),
            Proto::node("Sub", &[&n("max_c"), &n("min_c")], &[&n("range")], &[]),
            Proto::node(
                "Div",
                &[&n("range"), &n("max_safe")],
                &[&n("pixel_sat")],
                &[],
            ),
            // Vibrance factor V = 1 + vibrance·(1 − S): boosts low-saturation
            // pixels more, so skin tones are protected.
            Proto::node(
                "Sub",
                &[&n("one"), &n("pixel_sat")],
                &[&n("one_minus_sat")],
                &[],
            ),
            Proto::node(
                "Mul",
                &[&n("vibrance"), &n("one_minus_sat")],
                &[&n("vibrance_term")],
                &[],
            ),
            Proto::node(
                "Add",
                &[&n("one"), &n("vibrance_term")],
                &[&n("vibrance_factor")],
                &[],
            ),
            // Effective per-channel gain = scale · V.
            Proto::node(
                "Mul",
                &["saturation/scale", &n("vibrance_factor")],
                &[&n("weighted")],
                &[],
            ),
            Proto::node("Mul", &[input, &n("weighted")], &[&n("chroma")], &[]),
            // Mean gain = s·V, used to preserve luma: out = (1 − sV)·Y + sV·C.
            Proto::node(
                "ReduceMean",
                &[&n("weighted")],
                &[&n("mean_weight")],
                &reduce_channels,
            ),
            Proto::node(
                "Sub",
                &[&n("one"), &n("mean_weight")],
                &[&n("one_minus_mean")],
                &[],
            ),
            Proto::node(
                "Mul",
                &[&n("luma"), &n("one_minus_mean")],
                &[&n("base")],
                &[],
            ),
            Proto::node(
                "Add",
                &[&n("base"), &n("chroma")],
                &["saturation/output"],
                &[],
            ),
        ]
    }

    fn initializers(&self) -> Vec<Vec<u8>> {
        // Constants only; `saturation/scale` stays a runtime input (fed by
        // the engine per frame).
        let ns = self.tensor_ns();
        vec![
            Proto::tensor_proto_float(
                &format!("{ns}/luma_w"),
                &[1, 3, 1, 1],
                &[0.299, 0.587, 0.114],
            ),
            Proto::tensor_proto_float_scalar(&format!("{ns}/one"), 1.0),
            Proto::tensor_proto_float_scalar(&format!("{ns}/eps"), 1e-6),
            Proto::tensor_proto_float_scalar(&format!("{ns}/vibrance"), self.vibrance),
        ]
    }

    fn extra_inputs(&self) -> Vec<(String, i64, Vec<i64>)> {
        vec![("saturation/scale".into(), 1, vec![1, 3, 1, 1])]
    }

    fn extra_input_defaults(&self) -> Vec<(String, Vec<u8>)> {
        // The scale is a runtime input so the engine can tune it per frame.
        // The block's own factor is the fallback for engines that do not
        // bind one; without it the tensor has no value at all and the
        // multiply cannot be planned.
        vec![(
            "saturation/scale".into(),
            [self.saturation; 3]
                .iter()
                .flat_map(|v| v.to_ne_bytes())
                .collect(),
        )]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_saturation_creation() {
        let block = SaturationBlock::new(1.5);
        assert_eq!(block.id(), "saturation");
        assert_eq!(block.saturation, 1.5);
    }

    #[test]
    fn test_saturation_default() {
        let block = SaturationBlock::new_default();
        assert_eq!(block.saturation, 1.0);
    }

    #[test]
    fn test_saturation_grayscale() {
        let block = SaturationBlock::new_grayscale();
        assert_eq!(block.saturation, 0.0);
    }

    #[test]
    fn test_saturation_vivid() {
        let block = SaturationBlock::new_vivid();
        assert!(block.saturation > 1.0);
        assert!(block.vibrance > 0.0);
    }

    #[test]
    fn test_saturation_nodes() {
        let block = SaturationBlock::new_default();
        let nodes = block.nodes();
        assert!(!nodes.is_empty());
        // Real luma-preserving math, not a bare Identity/scale.
        let joined: Vec<u8> = nodes.concat();
        let text = String::from_utf8_lossy(&joined);
        for op in [
            "Mul",
            "ReduceSum",
            "ReduceMax",
            "ReduceMin",
            "ReduceMean",
            "Add",
        ] {
            assert!(text.contains(op), "saturation graph missing {op}");
        }
        assert!(
            !text.contains("Identity"),
            "saturation must not be an Identity"
        );
    }

    #[test]
    fn test_saturation_preserves_luma_weights() {
        let block = SaturationBlock::new_default();
        let inits: Vec<u8> = block.initializers().concat();
        let text = String::from_utf8_lossy(&inits);
        // Luma weights (0.299/0.587/0.114) must be present as a constant.
        assert!(text.contains("luma_w"));
    }

    #[test]
    fn test_saturation_vibrance_initializer_tracks_field() {
        let block = SaturationBlock::new_with_vibrance(1.3, 0.3);
        assert_eq!(block.vibrance, 0.3);
        let inits: Vec<u8> = block.initializers().concat();
        assert!(String::from_utf8_lossy(&inits).contains("vibrance"));
    }

    #[test]
    fn test_saturation_scale_default_tracks_field() {
        let block = SaturationBlock::new(1.5);
        let defaults = block.extra_input_defaults();
        let (name, bytes) = defaults
            .iter()
            .find(|(name, _)| name == "saturation/scale")
            .expect("the runtime scale input needs a default");
        assert_eq!(name, "saturation/scale");
        let values: Vec<f32> = bytes
            .as_chunks::<4>()
            .0
            .iter()
            .map(|chunk| f32::from_ne_bytes(*chunk))
            .collect();
        assert_eq!(values, vec![1.5f32; 3]);
    }
}
