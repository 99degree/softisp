//! ChromaticAberrationBlock — corrects lateral chromatic aberration.
//!
//! Splits RGB channels, applies per-channel radial offset grid, then concatenates.
//! This corrects color fringing at edges caused by lens design limitations.
//!
//! ONNX subgraph:
//!   Split(input, axis=1) → `[R, G, B]`
//!   GridSample(R, grid_r) → R_corrected
//!   GridSample(G, grid_g) → G_corrected
//!   GridSample(B, grid_b) → B_corrected
//!   Concat(`[R_c, G_c, B_c]`, axis=1) → output
//!
//! Grid generation: radial model where R and B channels are shifted outward/inward
//! relative to G (reference channel).

use crate::onnx::proto::Proto;
use crate::pipeline::BlockKind;
use crate::pipeline::IspBlock;

/// ChromaticAberrationBlock — corrects lateral chromatic aberration.
///
/// Splits RGB channels, applies per-channel radial offset via GridSample,
/// then re-concatenates. Corrects color fringing at image edges caused
/// by lens design.
#[derive(Debug)]
pub struct ChromaticAberrationBlock {
    pub id: String,
    pub prev: Option<Box<dyn IspBlock>>,
    pub next: Option<Box<dyn IspBlock>>,
    pub frame_tensor: String,
    pub input_source: String,
    pub height: Option<i64>,
    pub width: Option<i64>,
    /// Per-channel grids: `[grid_r, grid_g, grid_b]` each `[1, H, W, 2]`
    pub grids: Option<Vec<f32>>, // flattened all 3 grids
    /// The corner strength the grids were generated from. The grids bake
    /// the value in, but a fused engine regenerates them analytically and
    /// needs the value back — reported through `stage_tuning`.
    pub strength: Option<f32>,
}

impl Default for ChromaticAberrationBlock {
    fn default() -> Self {
        Self::new()
    }
}

impl ChromaticAberrationBlock {
    pub fn new() -> Self {
        Self {
            id: "chromatic_aberration".into(),
            prev: None,
            next: None,
            frame_tensor: "ChromaticAberration/frame".into(),
            input_source: String::new(),
            height: None,
            width: None,
            grids: None,
            strength: None,
        }
    }

    /// Generate correction grids from radial CA model.
    /// `strength`: pixel shift at corners (e.g. 2.0 = 2px shift at corners).
    /// Positive = red shifts outward, blue shifts inward (typical CA pattern).
    pub fn with_radial_correction(mut self, h: u32, w: u32, strength: f32) -> Self {
        self.height = Some(h as i64);
        self.width = Some(w as i64);
        let grids = Self::generate_ca_grids(h, w, strength);
        self.grids = Some(grids);
        self.strength = Some(strength);
        self
    }

    /// Generate three sampling grids for R, G, B channels.
    /// G is reference (identity grid). R shifts outward, B shifts inward.
    fn generate_ca_grids(h: u32, w: u32, strength: f32) -> Vec<f32> {
        let cx = (w as f32 - 1.0) * 0.5;
        let cy = (h as f32 - 1.0) * 0.5;
        let max_r = (cx * cx + cy * cy).sqrt();
        let size = (h * w * 2) as usize;
        let mut grids = Vec::with_capacity(size * 3);

        for _ch in 0..3 {
            let sign = match _ch {
                0 => 1.0,  // R: shift outward
                1 => 0.0,  // G: no shift (reference)
                2 => -1.0, // B: shift inward
                _ => 0.0,
            };
            for y in 0..h {
                for x in 0..w {
                    let dx = x as f32 - cx;
                    let dy = y as f32 - cy;
                    let r = (dx * dx + dy * dy).sqrt();
                    let norm_r = (r / max_r).min(1.0);
                    let shift = sign * strength * norm_r * norm_r;
                    let norm_factor = 2.0 / (w as f32 - 1.0);
                    let gx = (x as f32 + dx * shift * norm_factor) * norm_factor - 1.0;
                    let gy = (y as f32 + dy * shift * norm_factor) * (2.0 / (h as f32 - 1.0)) - 1.0;
                    grids.push(gx.clamp(-1.0, 1.0));
                    grids.push(gy.clamp(-1.0, 1.0));
                }
            }
        }
        grids
    }

    fn grid_name(&self, ch: usize) -> String {
        format!("{}/grid_{}", self.tensor_ns(), ch)
    }

    fn channel_name(&self, ch: usize) -> String {
        format!("{}/ch_{}", self.tensor_ns(), ch)
    }
}

impl IspBlock for ChromaticAberrationBlock {
    fn kinds(&self) -> &'static [BlockKind] {
        &[BlockKind::ChromaticAberration]
    }
    fn id(&self) -> &str {
        &self.id
    }
    fn stage_tuning(&self) -> crate::pipeline::StageTuning {
        crate::pipeline::StageTuning {
            ca_strength: self.strength,
            ..Default::default()
        }
    }
    fn tensor_ns(&self) -> String {
        "ChromaticAberration".into()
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
        self.prev.as_ref()
    }
    fn set_prev(&mut self, block: Box<dyn IspBlock>) {
        self.prev = Some(block);
    }
    fn next(&self) -> Option<&Box<dyn IspBlock>> {
        self.next.as_ref()
    }
    fn set_next(&mut self, block: Box<dyn IspBlock>) {
        self.next = Some(block);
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
        let (h, w) = match (self.height, self.width) {
            (Some(h), Some(w)) => (h, w),
            _ => return None,
        };
        Some(Proto::value_info(
            &self.frame_tensor,
            &[
                Proto::tensor_dim_value(1),
                Proto::tensor_dim_value(3),
                Proto::tensor_dim_value(h),
                Proto::tensor_dim_value(w),
            ],
            1,
        ))
    }

    fn nodes(&self) -> Vec<Vec<u8>> {
        let ns = self.tensor_ns();
        let mut nodes = Vec::new();

        // Split input into 3 channels along axis=1
        let split_outputs: Vec<String> = (0..3).map(|ch| self.channel_name(ch)).collect();
        let split_refs: Vec<&str> = split_outputs.iter().map(|s| s.as_str()).collect();
        nodes.push(Proto::node(
            "Split",
            &[&self.input_source],
            &split_refs,
            &[Proto::attribute_int("axis", 1)],
        ));

        // GridSample each channel
        let mut sampled = Vec::new();
        for ch in 0..3 {
            let out_name = format!("{}/sampled_{}", ns, ch);
            nodes.push(Proto::node(
                "GridSample",
                &[&self.channel_name(ch), &self.grid_name(ch)],
                &[&out_name],
                &[
                    Proto::attribute_string("mode", "linear"),
                    Proto::attribute_string("padding_mode", "border"),
                    Proto::attribute_int("align_corners", 0),
                ],
            ));
            sampled.push(out_name);
        }

        // Concat back to [1,3,H,W]
        let sampled_refs: Vec<&str> = sampled.iter().map(|s| s.as_str()).collect();
        nodes.push(Proto::node(
            "Concat",
            &sampled_refs,
            &[&self.frame_tensor],
            &[Proto::attribute_int("axis", 1)],
        ));

        nodes
    }

    fn initializers(&self) -> Vec<Vec<u8>> {
        vec![]
    }
    fn extra_inputs(&self) -> Vec<(String, i64, Vec<i64>)> {
        let (h, w) = match (self.height, self.width) {
            (Some(h), Some(w)) => (h, w),
            _ => return vec![],
        };
        (0..3)
            .map(|ch| (self.grid_name(ch), 1, vec![1, h, w, 2]))
            .collect()
    }
    fn extra_input_defaults(&self) -> Vec<(String, Vec<u8>)> {
        let (h, w) = match (self.height, self.width) {
            (Some(h), Some(w)) => (h, w),
            _ => return vec![],
        };
        let grids = match &self.grids {
            Some(g) => g,
            None => return vec![],
        };
        let grid_size = (h * w * 2) as usize;
        (0..3)
            .map(|ch| {
                let start = ch * grid_size;
                let end = start + grid_size;
                (
                    self.grid_name(ch),
                    grids[start..end]
                        .iter()
                        .flat_map(|v| v.to_ne_bytes())
                        .collect::<Vec<u8>>(),
                )
            })
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_ca_grid_identity_at_center() {
        let grids = ChromaticAberrationBlock::generate_ca_grids(100, 100, 2.0);
        // G channel (index 1) should be identity grid
        let g_offset = 100 * 100 * 2;
        let center = 50 * 100 + 50;
        let gx = grids[g_offset + center * 2];
        let gy = grids[g_offset + center * 2 + 1];
        assert!(gx.abs() < 0.02, "G center x should be ~0, got {}", gx);
        assert!(gy.abs() < 0.02, "G center y should be ~0, got {}", gy);
    }

    #[test]
    fn test_ca_grid_r_shifts_outward() {
        let grids = ChromaticAberrationBlock::generate_ca_grids(100, 100, 2.0);
        let _h = 100usize;
        let _w = 100usize;
        // Top-left corner: R should shift outward (away from center)
        let r_offset = 0; // R channel
        let corner_idx = 0; // top-left pixel
        let rx = grids[r_offset + corner_idx * 2];
        let ry = grids[r_offset + corner_idx * 2 + 1];
        // R should shift away from center (more negative at top-left)
        assert!(rx < -0.5 || ry < -0.5, "R should shift outward at corner");
    }

    #[test]
    fn test_ca_onnx_emission() {
        let block = ChromaticAberrationBlock::new().with_radial_correction(32, 32, 1.5);
        let nodes = block.nodes();
        // Split + 3 GridSample + Concat = 5 nodes
        assert_eq!(
            nodes.len(),
            5,
            "should emit 5 nodes (Split + 3 GridSample + Concat)"
        );
        let inits = block.extra_input_defaults();
        assert_eq!(inits.len(), 3, "should have 3 grid initializers (R, G, B)");
    }

    #[test]
    fn test_ca_id() {
        assert_eq!(ChromaticAberrationBlock::new().id(), "chromatic_aberration");
    }

    #[test]
    fn test_ca_tensor_ns() {
        let b = ChromaticAberrationBlock::new();
        assert!(!b.tensor_ns().is_empty());
    }

    // ── ONNX validity tests ──────────────────────────────────────

    fn read_varint(buf: &[u8], pos: &mut usize) -> u64 {
        let mut result = 0u64;
        let mut shift = 0;
        loop {
            let byte = buf[*pos];
            *pos += 1;
            result |= ((byte & 0x7f) as u64) << shift;
            if byte & 0x80 == 0 {
                return result;
            }
            shift += 7;
        }
    }

    struct ParsedNode {
        op: String,
        inputs: Vec<String>,
    }

    fn parse_node(bytes: &[u8]) -> ParsedNode {
        let mut node = ParsedNode {
            op: String::new(),
            inputs: Vec::new(),
        };
        let mut pos = 0;
        while pos < bytes.len() {
            let key = read_varint(bytes, &mut pos);
            match key & 7 {
                0 => {
                    read_varint(bytes, &mut pos);
                }
                2 => {
                    let len = read_varint(bytes, &mut pos) as usize;
                    let data = &bytes[pos..pos + len];
                    pos += len;
                    match key >> 3 {
                        1 => node.inputs.push(String::from_utf8_lossy(data).into_owned()),
                        4 => node.op = String::from_utf8_lossy(data).into_owned(),
                        _ => {}
                    }
                }
                5 => pos += 4,
                1 => pos += 8,
                wire => panic!("unsupported wire type {wire}"),
            }
        }
        node
    }

    fn contains(haystack: &[u8], needle: &[u8]) -> bool {
        haystack.windows(needle.len()).any(|w| w == needle)
    }

    fn assert_valid_grid_sample(bytes: &[u8]) {
        assert!(
            ["linear", "nearest", "cubic"]
                .iter()
                .any(|m| contains(bytes, &Proto::attribute_string("mode", m))),
            "GridSample mode must be linear/nearest/cubic"
        );
        assert!(
            ["zeros", "border", "reflection"]
                .iter()
                .any(|p| contains(bytes, &Proto::attribute_string("padding_mode", p))),
            "GridSample padding_mode must be zeros/border/reflection"
        );
        assert!(
            contains(bytes, &Proto::attribute_int("align_corners", 0))
                || contains(bytes, &Proto::attribute_int("align_corners", 1)),
            "align_corners must be an INT attribute"
        );
        assert!(
            !contains(bytes, &Proto::attribute_string("align_corners", "false")),
            "align_corners must not be a STRING attribute"
        );
    }

    #[test]
    fn test_grid_sample_attrs_are_onnx_valid() {
        let mut block = ChromaticAberrationBlock::new().with_radial_correction(32, 32, 1.5);
        block.set_input_source("in/frame");
        let grid_samples: Vec<Vec<u8>> = block
            .nodes()
            .into_iter()
            .filter(|bytes| parse_node(bytes).op == "GridSample")
            .collect();
        assert_eq!(grid_samples.len(), 3);
        for bytes in &grid_samples {
            assert_valid_grid_sample(bytes);
        }
    }

    #[test]
    fn test_grid_extra_inputs_match_grid_sample_inputs() {
        let mut block = ChromaticAberrationBlock::new().with_radial_correction(32, 32, 1.5);
        block.set_input_source("in/frame");
        let declared: Vec<String> = block
            .extra_inputs()
            .into_iter()
            .map(|(name, _, _)| name)
            .collect();
        let mut grid_inputs = Vec::new();
        for bytes in block.nodes() {
            let node = parse_node(&bytes);
            if node.op == "GridSample" {
                grid_inputs.push(node.inputs[1].clone());
            }
        }
        assert_eq!(grid_inputs, declared);
    }
}
