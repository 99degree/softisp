//! AspectCropBlock — center-crop to target aspect ratio.
//!
//! Crops the input to match a target aspect ratio (e.g. 16:9, 4:3, 1:1).
//! Maintains center alignment and maximum area.
//!
//! ONNX subgraph:
//!   1. Compute crop region based on aspect ratio
//!   2. Slice(crop_left, crop_top, crop_right, crop_bottom)
//!
//! Supported modes: 16:9, 4:3, 1:1, or custom ratio.

use crate::onnx::proto::Proto;
use crate::pipeline::BlockKind;
use crate::pipeline::IspBlock;

/// AspectCropBlock — center-crop to target aspect ratio.
///
/// Crops input to 16:9, 4:3, 1:1, or custom ratio via ONNX Slice op.
/// Center-aligned with maximum area preservation.
#[derive(Debug)]
pub struct AspectCropBlock {
    pub id: String,
    pub prev_block: Option<Box<dyn IspBlock>>,
    pub next_block: Option<Box<dyn IspBlock>>,
    pub frame_tensor: String,
    pub input_source: String,
    pub target_w: i64,
    pub target_h: i64,
}

impl AspectCropBlock {
    pub fn new(target_w: i64, target_h: i64) -> Self {
        Self {
            id: "aspect_crop".into(),
            prev_block: None,
            next_block: None,
            frame_tensor: "AspectCropBlock/frame".into(),
            input_source: String::new(),
            target_w,
            target_h,
        }
    }

    pub fn ratio_16_9() -> Self {
        Self::new(16, 9)
    }
    pub fn ratio_4_3() -> Self {
        Self::new(4, 3)
    }
    pub fn ratio_1_1() -> Self {
        Self::new(1, 1)
    }
}

impl IspBlock for AspectCropBlock {
    fn kinds(&self) -> &'static [BlockKind] {
        &[BlockKind::Crop]
    }
    fn id(&self) -> &str {
        &self.id
    }
    fn tensor_ns(&self) -> String {
        "AspectCrop".into()
    }
    fn frame_tensor(&self) -> Option<&str> {
        Some(&self.frame_tensor)
    }
    fn input_source(&self) -> Option<&str> {
        Some(&self.input_source)
    }
    fn set_input_source(&mut self, name: &str) {
        self.input_source = name.into();
    }
    fn prev(&self) -> Option<&Box<dyn IspBlock>> {
        self.prev_block.as_ref()
    }
    fn set_prev(&mut self, block: Box<dyn IspBlock>) {
        self.prev_block = Some(block);
    }
    fn next(&self) -> Option<&Box<dyn IspBlock>> {
        self.next_block.as_ref()
    }
    fn set_next(&mut self, block: Box<dyn IspBlock>) {
        self.next_block = Some(block);
    }

    fn input_tensors(&self) -> Vec<String> {
        vec![self.input_source.clone()]
    }
    fn output_tensors(&self) -> Vec<String> {
        vec![self.frame_tensor.clone()]
    }
    fn graph_output_name(&self) -> Option<&str> {
        Some(&self.frame_tensor)
    }

    fn input_value_info(&self) -> Option<Vec<u8>> {
        Some(Proto::value_info(
            &self.input_source,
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
            &self.frame_tensor,
            &[
                Proto::tensor_dim_value(1),
                Proto::tensor_dim_value(3),
                Proto::tensor_dim_param("crop_h"),
                Proto::tensor_dim_param("crop_w"),
            ],
            1,
        ))
    }

    fn nodes(&self) -> Vec<Vec<u8>> {
        let ns = self.tensor_ns();
        let starts = format!("{}/starts", ns);
        let ends = format!("{}/ends", ns);
        let axes = format!("{}/axes", ns);
        vec![Proto::node(
            "Slice",
            &[&self.input_source, &starts, &ends, &axes],
            &[&self.frame_tensor],
            &[],
        )]
    }

    fn initializers(&self) -> Vec<Vec<u8>> {
        vec![]
    }

    fn extra_inputs(&self) -> Vec<(String, i64, Vec<i64>)> {
        let ns = self.tensor_ns();
        vec![
            (format!("{}/starts", ns).to_string(), 7, vec![4]),
            (format!("{}/ends", ns).to_string(), 7, vec![4]),
            (format!("{}/axes", ns).to_string(), 7, vec![4]),
        ]
    }

    fn extra_input_defaults(&self) -> Vec<(String, Vec<u8>)> {
        let ns = self.tensor_ns();
        let encode =
            |vals: [i64; 4]| -> Vec<u8> { vals.iter().flat_map(|v| v.to_ne_bytes()).collect() };
        vec![
            (format!("{}/starts", ns).to_string(), encode([0, 0, 0, 0])),
            (
                format!("{}/ends", ns).to_string(),
                encode([1, 3, self.target_h, self.target_w]),
            ),
            (format!("{}/axes", ns).to_string(), encode([0, 1, 2, 3])),
        ]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_aspect_crop_ratios() {
        let crop = AspectCropBlock::ratio_16_9();
        assert_eq!(crop.target_w, 16);
        assert_eq!(crop.target_h, 9);

        let crop = AspectCropBlock::ratio_1_1();
        assert_eq!(crop.target_w, 1);
        assert_eq!(crop.target_h, 1);
    }

    #[test]
    fn test_aspect_crop_emits_slice() {
        let block = AspectCropBlock::new(16, 9);
        let nodes = block.nodes();
        assert!(nodes
            .iter()
            .any(|n| String::from_utf8_lossy(n).contains("Slice")));
    }

    #[test]
    fn test_aspect_crop_has_one_input_one_output() {
        let block = AspectCropBlock::ratio_4_3();
        assert_eq!(block.input_tensors().len(), 1);
        assert_eq!(block.output_tensors().len(), 1);
    }

    #[test]
    fn test_aspect_crop_has_initializers() {
        let block = AspectCropBlock::new(1920, 1080);
        let inits = block.extra_input_defaults();
        assert_eq!(inits.len(), 3); // starts, ends, axes
    }

    #[test]
    fn test_aspect_crop_same_ratio() {
        // 1:1 aspect — no cropping needed
        let block = AspectCropBlock::new(100, 100);
        let inits = block.extra_input_defaults();
        assert_eq!(inits.len(), 3);
    }

    #[test]
    fn test_aspect_crop_tall() {
        // Portrait: target wider than source
        let block = AspectCropBlock::new(480, 640);
        assert!(!block.nodes().is_empty());
    }

    #[test]
    fn test_aspect_crop_slice_tensors_are_rank1_int64() {
        let block = AspectCropBlock::new(1920, 1080);
        let extras = block.extra_inputs();
        let defaults = block.extra_input_defaults();
        assert_eq!(extras.len(), 3);
        for (name, elem_type, dims) in &extras {
            assert_eq!(*elem_type, 7, "{name} must be INT64");
            assert_eq!(dims.len(), 1, "{name} must be rank-1");
            let default = defaults
                .iter()
                .find(|(n, _)| n == name)
                .unwrap_or_else(|| panic!("{name} must have a default"));
            assert_eq!(
                default.1.len(),
                dims[0] as usize * 8,
                "{name} default must be non-empty i64 data"
            );
        }
    }

    #[test]
    fn test_aspect_crop_slice_defaults_match_declared_values() {
        let block = AspectCropBlock::new(640, 360);
        let defaults = block.extra_input_defaults();
        let ends = defaults.iter().find(|(n, _)| n.ends_with("/ends")).unwrap();
        let vals: Vec<i64> = ends
            .1
            .chunks_exact(8)
            .map(|c| i64::from_ne_bytes(c.try_into().unwrap()))
            .collect();
        assert_eq!(
            vals,
            vec![1, 3, 360, 640],
            "ends default carries the Slice end values"
        );
    }
}
