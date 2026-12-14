//! ISP pipeline types: block trait, frame, graph composer.
//!
//! This module defines the core types for the ISP processing pipeline:
//! - `IspBlock` trait: interface for processing blocks
//! - `IspFrame`: output frame from the pipeline
//! - `GraphComposer`: builds ONNX models from block chains
//!
//! # Pipeline Architecture
//!
//! ```text
//! Raw Input → Block1 → Block2 → ... → BlockN → Output
//!     ↓
//!   Stats (AE, AWB, etc.)
//! ```

use cam_types::FrameFormat;
use log::{info, warn};
use std::collections::{HashMap, HashSet};

use crate::isp_params::IspParams;

use super::BlockKind;
use crate::onnx::proto::Proto;

mod block;
mod compose;
mod frame;
mod report;
mod stats;
mod validate;
mod wiring;
pub use block::*;
pub use frame::*;
pub use stats::*;

// =========================================================================
// GraphComposer — merges block graph fragments into a single ONNX model
// Ported from com.camcore.isp.graph.GraphComposer
// =========================================================================

/// Merges block graph fragments into a single ONNX model.
pub struct GraphComposer;

impl GraphComposer {
    const TAG: &'static str = "GraphComposer";

    /// Compose blocks from a Vec into a single ONNX model.
    /// Blocks are in order: index 0 = head, index N-1 = tail.
    /// This is simpler than linked-list walking and avoids ownership issues.
    /// Lower custom domain-prefixed op types in serialized NodeProto bytes
    /// back to their primitive equivalents by stripping the domain prefix.
    ///
    /// For example, `"isp::Mul"` becomes `"Mul"`, `"isp.ml::Conv"` becomes
    /// `"Conv"`.  This is a simple byte-level replacement because the
    /// op_type string is unique within a node and does not collide with
    /// tensor names or attribute values in SoftISP graphs.
    fn lower_custom_op_types(node_bytes: &[u8], custom_types: &[&str]) -> Vec<u8> {
        let Ok(s) = std::str::from_utf8(node_bytes) else {
            return node_bytes.to_vec();
        };
        let mut result = s.to_string();
        for &custom in custom_types {
            if let Some((_, primitive)) = custom.rsplit_once("::") {
                if primitive != custom {
                    result = result.replace(custom, primitive);
                }
            }
        }
        result.into_bytes()
    }

    /// Compose ONNX + convert to MNN in one call.
    /// Returns (onnx_bytes, mnn_path, stats).
    #[cfg(feature = "mnn")]
    pub fn compose_and_convert(
        blocks: &mut [Box<dyn IspBlock>],
        aux_blocks: &[&dyn IspBlock],
        opset_version: i64,
        mnn_dir: &std::path::Path,
        name: &str,
        force_mode: Option<BlockOpsetMode>,
    ) -> Result<(Vec<u8>, std::path::PathBuf, PipelineStats), String> {
        let (onnx, stats, issues) =
            Self::compose_full(blocks, aux_blocks, opset_version, force_mode)?;
        if !issues.is_empty() {
            eprintln!("Warning: {} validation issues", issues.len());
            for issue in &issues {
                eprintln!("  - {}", issue);
            }
        }

        let mnn_path = mnn_dir.join(format!("{}.mnn", name));

        let mnn_bytes = crate::mnn_converter::convert_onnx_buffer(&onnx)
            .map_err(|e| format!("convert: {}", e))?;
        std::fs::write(&mnn_path, &mnn_bytes).map_err(|e| format!("write mnn: {}", e))?;

        Ok((onnx, mnn_path, stats))
    }

    /// Benchmark ONNX emission: generate + measure time.
    pub fn compose_benchmark(
        blocks: &mut [Box<dyn IspBlock>],
        aux_blocks: &[&dyn IspBlock],
        opset_version: i64,
        force_mode: Option<BlockOpsetMode>,
    ) -> Result<(Vec<u8>, PipelineStats, f64), String> {
        let t0 = std::time::Instant::now();
        let (onnx, stats, _issues) =
            Self::compose_full(blocks, aux_blocks, opset_version, force_mode)?;
        let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
        Ok((onnx, stats, elapsed_ms))
    }

    /// Full pipeline benchmark: validate + auto-wire + compose + measure time.
    pub fn compose_full_benchmark(
        blocks: &mut [Box<dyn IspBlock>],
        aux_blocks: &[&dyn IspBlock],
        opset_version: i64,
        force_mode: Option<BlockOpsetMode>,
    ) -> Result<(Vec<u8>, PipelineStats, Vec<String>, f64), String> {
        let t0 = std::time::Instant::now();
        let (onnx, stats, issues) =
            Self::compose_full(blocks, aux_blocks, opset_version, force_mode)?;
        let elapsed_ms = t0.elapsed().as_secs_f64() * 1000.0;
        Ok((onnx, stats, issues, elapsed_ms))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::blocks::*;

    #[test]
    fn test_frame_phase_timings_split_visible_and_deferred() {
        let t = FramePhaseTimings {
            setup_ns: 1_000_000,
            tensor_upload_ns: 2_000_000,
            inference_ns: 10_000_000,
            output_meta_ns: 500_000,
            output_copy_ns: 1_500_000,
            readback_ns: 4_000_000,
        };
        assert_eq!(t.prefill_ns(), 3_000_000);
        assert_eq!(t.output_ns(), 2_000_000);
        assert_eq!(t.visible_ns(), 15_000_000);
        assert_eq!(t.total_ns(), 19_000_000);
    }

    #[test]
    fn test_frame_phase_timings_default_is_identity() {
        assert_eq!(FramePhaseTimings::default().visible_ns(), 0);
        assert_eq!(FramePhaseTimings::default().total_ns(), 0);
        assert!(IspAuxOutput::default().timing.is_none());
    }

    #[test]
    fn external_frame_does_not_allocate_pixels() {
        let frame = IspFrame::new_external(3840, 2160, FrameFormat::Rgba8888);
        assert!(frame.data.is_empty());
        assert!(frame.external_data.is_none());
        assert_eq!(frame.width, 3840);
        assert_eq!(frame.height, 2160);
        assert_eq!(frame.format, FrameFormat::Rgba8888);
    }

    #[test]
    fn test_default_pipeline_composition() {
        // Build the standard 9-block pipeline
        let raw = RawInputBlock::new();
        let mut norm = NormalizeBlock::new();
        let mut cfa = CfaBlock::new();
        let mut blc = BlcBlock::new();
        let mut wb = BayerWbBlock::new();
        let mut dem = DemosaicBlock::new(2); // GBRG
        let mut ccm = CcmBlock::new();
        let mut tone = ToneBlock::new();
        let mut tone_lut = ToneLutBlock::new();
        let mut disp = DisplayBlock::new(1280);

        // Link blocks
        norm.set_input_source(raw.frame_tensor().unwrap_or(""));
        cfa.set_input_source(norm.frame_tensor().unwrap_or(""));
        blc.set_input_source(cfa.frame_tensor().unwrap_or(""));
        wb.set_input_source(blc.frame_tensor().unwrap_or(""));
        dem.set_input_source(wb.frame_tensor().unwrap_or(""));
        ccm.set_input_source(dem.frame_tensor().unwrap_or(""));
        tone.set_input_source(ccm.frame_tensor().unwrap_or(""));
        tone_lut.set_input_source(tone.frame_tensor().unwrap_or(""));
        disp.set_input_source(tone_lut.frame_tensor().unwrap_or(""));

        let pipeline: Vec<&dyn IspBlock> = vec![
            &raw, &norm, &cfa, &blc, &wb, &dem, &ccm, &tone, &tone_lut, &disp,
        ];
        let model = GraphComposer::compose_from_vec(&pipeline, &[], 16).expect("Compose failed");
        assert!(!model.is_empty());
        assert!(model.len() > 2000); // Expected ~2719 bytes
    }

    #[test]
    fn test_validate_empty_pipeline() {
        let issues = GraphComposer::validate_pipeline(&[]);
        assert_eq!(issues.len(), 1);
        assert!(issues[0].contains("empty"));
    }

    #[test]
    fn test_validate_with_fixes_empty() {
        let (issues, fixes) = GraphComposer::validate_with_fixes(&[]);
        assert_eq!(issues.len(), 1);
        assert!(!fixes.is_empty());
        assert!(fixes[0].contains("UnpackBlock"));
    }

    #[test]
    fn test_validate_with_fixes_duplicate() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(480, 640)),
            Box::new(UnpackBlock::new().with_concrete_dims(480, 640)),
        ];
        GraphComposer::wire_blocks(&mut blocks);
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        let (issues, fixes) = GraphComposer::validate_with_fixes(&refs);
        assert!(issues.iter().any(|i| i.contains("Duplicate")));
        assert!(!fixes.is_empty());
    }

    #[test]
    fn test_validate_good_pipeline() {
        let _unpack = UnpackBlock::new().with_concrete_dims(480, 640);
        let _demosaic = DemosaicCcmBlock::new(0);
        let _display = DisplayBlock::new(640);
        // Wire them
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(480, 640)),
            Box::new(DemosaicCcmBlock::new(0)),
            Box::new(DisplayBlock::new(640)),
        ];
        GraphComposer::wire_blocks(&mut blocks);
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        let issues = GraphComposer::validate_pipeline(&refs);
        assert!(
            issues.is_empty(),
            "good pipeline should have no issues: {:?}",
            issues
        );
    }

    #[test]
    fn test_validate_empty_input_source() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(480, 640)),
            Box::new(DemosaicCcmBlock::new(0)), // input_source not set
            Box::new(DisplayBlock::new(640)),
        ];
        // Only wire first->second, skip second->third
        let first_tensor = blocks[0].frame_tensor().unwrap().to_string();
        blocks[1].set_input_source(&first_tensor);
        // blocks[2] input_source is empty by default
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        let issues = GraphComposer::validate_pipeline(&refs);
        assert!(!issues.is_empty(), "should detect empty input_source");
    }

    #[test]
    fn test_compose_auto_wires_and_composes() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(480, 640)),
            Box::new(DemosaicCcmBlock::new(0)),
            Box::new(DisplayBlock::new(640)),
        ];
        let (onnx, stats) = GraphComposer::compose_auto(&mut blocks, &[], 16, None).unwrap();
        assert!(!onnx.is_empty());
        assert_eq!(stats.block_count, 3);
        assert_eq!(stats.block_names, vec!["unpack", "demosaic_ccm", "display"]);
        assert!(stats.total_nodes > 0);
        assert!(stats.onnx_bytes > 200);
        println!("Stats: {}", stats);
    }

    #[test]
    fn test_pipeline_stats_display() {
        let stats = PipelineStats {
            block_count: 2,
            block_names: vec!["a".into(), "b".into()],
            total_nodes: 10,
            total_initializers: 5,
            onnx_bytes: 1024,
            estimated_flops: 5_000_000,
            estimated_memory_bytes: 2048 * 1024,
        };
        let s = format!("{}", stats);
        assert!(s.contains("2 blocks"));
        assert!(s.contains("10 ops"));
        assert!(s.contains("1024 bytes"));
        assert!(s.contains("5.0 MFLOPs"));
        assert!(s.contains("2048.0 KB"));
    }

    #[test]
    fn test_compose_full_validates_and_composes() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(480, 640)),
            Box::new(DemosaicCcmBlock::new(0)),
            Box::new(DisplayBlock::new(640)),
        ];
        let (onnx, stats, issues) =
            GraphComposer::compose_full(&mut blocks, &[], 16, None).unwrap();
        assert!(!onnx.is_empty());
        assert_eq!(stats.block_count, 3);
        assert!(
            issues.is_empty(),
            "wired pipeline should have no issues: {:?}",
            issues
        );
        assert!(stats.estimated_flops > 0, "FLOPs should be auto-populated");
        assert!(
            stats.estimated_memory_bytes > 0,
            "memory should be auto-populated"
        );
    }

    #[test]
    fn test_compose_full_at_4k() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(2160, 3840)),
            Box::new(DemosaicCcmBlock::new(2)),
            Box::new(DisplayBlock::new(3840)),
        ];
        let (onnx, stats, _) =
            GraphComposer::compose_full_at(&mut blocks, &[], 16, 3840, 2160, None).unwrap();
        assert!(!onnx.is_empty());
        assert!(stats.estimated_flops > 0);
        println!(
            "4K: {} MFLOPs, {} KB",
            stats.estimated_flops / 1_000_000,
            stats.estimated_memory_bytes / 1024
        );
    }

    #[test]
    fn test_pipeline_report() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(480, 640)),
            Box::new(DemosaicCcmBlock::new(0)),
            Box::new(DisplayBlock::new(640)),
        ];
        GraphComposer::wire_blocks(&mut blocks);
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        let report = GraphComposer::pipeline_report(&refs);
        assert!(report.contains("Pipeline Report"));
        assert!(report.contains("3 blocks"));
        assert!(report.contains("unpack"));
        assert!(report.contains("display"));
        println!("{}", report);
    }

    #[test]
    fn test_pipeline_summary() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(480, 640)),
            Box::new(DemosaicCcmBlock::new(0)),
            Box::new(DisplayBlock::new(640)),
        ];
        GraphComposer::wire_blocks(&mut blocks);
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        let summary = GraphComposer::pipeline_summary(&refs);
        assert!(summary.contains("3 blocks"));
        assert!(summary.contains("unpack"));
        assert!(summary.contains("display"));
        println!("Summary: {}", summary);
    }

    #[test]
    #[ignore = "benchmark"]
    fn test_compose_benchmark_returns_time() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(480, 640)),
            Box::new(DemosaicCcmBlock::new(0)),
            Box::new(DisplayBlock::new(640)),
        ];
        let (onnx, stats, elapsed_ms) =
            GraphComposer::compose_benchmark(&mut blocks, &[], 16, None).unwrap();
        assert!(!onnx.is_empty());
        assert!(elapsed_ms >= 0.0);
        assert!(stats.block_count == 3);
        println!("Emission: {:.2} ms, {} bytes", elapsed_ms, onnx.len());
    }

    #[test]
    fn test_pipeline_flops_estimate() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(1080, 1920)),
            Box::new(DemosaicCcmBlock::new(0)),
            Box::new(DisplayBlock::new(1920)),
        ];
        GraphComposer::wire_blocks(&mut blocks);
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        let (total, per_block) = GraphComposer::pipeline_flops_estimate(&refs, 1920, 1080);
        assert!(total > 0);
        assert_eq!(per_block.len(), 3);
        println!("FHD FLOPs: {} ({:.1} MFLOPs)", total, total as f64 / 1e6);
    }

    #[test]
    fn test_pipeline_memory_estimate() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(1080, 1920)),
            Box::new(DemosaicCcmBlock::new(0)),
            Box::new(DisplayBlock::new(1920)),
        ];
        GraphComposer::wire_blocks(&mut blocks);
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        let (total, per_block) = GraphComposer::pipeline_memory_estimate(&refs, 1920, 1080);
        assert!(total > 0);
        assert_eq!(per_block.len(), 3);
        println!("FHD memory: {} ({:.1} KB)", total, total as f64 / 1024.0);
    }

    #[test]
    fn test_compose_report() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(1080, 1920)),
            Box::new(DemosaicCcmBlock::new(0)),
            Box::new(DisplayBlock::new(1920)),
        ];
        GraphComposer::wire_blocks(&mut blocks);
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        let report = GraphComposer::compose_report(&refs, 1920, 1080);
        assert!(report.contains("Pipeline Analysis"));
        assert!(report.contains("1920×1080"));
        assert!(report.contains("Compute:"));
        assert!(report.contains("Memory:"));
        println!("{}", report);
    }

    #[test]
    #[ignore = "benchmark"]
    fn test_compose_full_benchmark() {
        let mut blocks: Vec<Box<dyn IspBlock>> = vec![
            Box::new(UnpackBlock::new().with_concrete_dims(480, 640)),
            Box::new(DemosaicCcmBlock::new(0)),
            Box::new(DisplayBlock::new(640)),
        ];
        let (onnx, stats, issues, elapsed) =
            GraphComposer::compose_full_benchmark(&mut blocks, &[], 16, None).unwrap();
        assert!(!onnx.is_empty());
        assert_eq!(stats.block_count, 3);
        assert!(issues.is_empty());
        assert!(elapsed >= 0.0);
        println!("Full benchmark: {:.2} ms, {} bytes", elapsed, onnx.len());
    }

    // ── Custom opset tests ─────────────────────────────────────────────

    #[test]
    fn test_custom_opset_emits_domain() {
        #[derive(Debug)]
        struct CustomBlock {
            id: String,
            input_source: String,
            frame_tensor: String,
        }
        impl CustomBlock {
            fn new() -> Self {
                Self {
                    id: "custom_test".into(),
                    input_source: "prev/out".into(),
                    frame_tensor: "CustomBlock/out".into(),
                }
            }
        }
        impl IspBlock for CustomBlock {
            fn id(&self) -> &str {
                &self.id
            }
            fn tensor_ns(&self) -> String {
                "CustomBlock".to_string()
            }
            fn input_source(&self) -> Option<&str> {
                Some(&self.input_source)
            }
            fn set_input_source(&mut self, name: &str) {
                self.input_source = name.to_string();
            }
            fn prev(&self) -> Option<&Box<dyn IspBlock>> {
                None
            }
            fn set_prev(&mut self, _block: Box<dyn IspBlock>) {}
            fn next(&self) -> Option<&Box<dyn IspBlock>> {
                None
            }
            fn set_next(&mut self, _block: Box<dyn IspBlock>) {}
            fn frame_tensor(&self) -> Option<&str> {
                Some(&self.frame_tensor)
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
            fn output_value_info(&self) -> Option<Vec<u8>> {
                Some(Proto::value_info(
                    &self.frame_tensor,
                    &[
                        Proto::tensor_dim_value(1),
                        Proto::tensor_dim_value(3),
                        Proto::tensor_dim_param("H"),
                        Proto::tensor_dim_param("W"),
                    ],
                    1,
                ))
            }
            fn custom_op_types(&self) -> Option<&[&str]> {
                Some(&["isp::CustomOp", "isp::Mul"])
            }
            fn custom_opsets(&self) -> Vec<(String, i64)> {
                vec![("isp".to_string(), 1)]
            }
            fn nodes(&self) -> Vec<Vec<u8>> {
                vec![
                    Proto::node("Mul", &[&self.input_source, "const"], &["mid"], &[]),
                    Proto::node("Add", &["mid", "bias"], &[&self.frame_tensor], &[]),
                ]
            }
        }

        let raw = RawInputBlock::new();
        let mut custom = CustomBlock::new();
        custom.set_input_source(raw.frame_tensor().unwrap_or(""));
        let pipeline: Vec<&dyn IspBlock> = vec![&raw, &custom];
        let model = GraphComposer::compose_from_vec(&pipeline, &[], 16).expect("compose");
        assert!(!model.is_empty());

        let model_str = String::from_utf8_lossy(&model);
        assert!(
            model_str.contains("isp"),
            "model should contain custom opset domain 'isp': {}",
            model_str
        );
    }

    #[test]
    fn test_custom_opset_lowering_primitive_mode() {
        // A block in Primitive mode that declares custom op types and emits
        // custom nodes. The lowering pass should rewrite them to primitives.
        #[derive(Debug)]
        struct LoweringBlock {
            id: String,
            input_source: String,
            frame_tensor: String,
        }
        impl LoweringBlock {
            fn new() -> Self {
                Self {
                    id: "lowering_test".into(),
                    input_source: "prev/out".into(),
                    frame_tensor: "LoweringBlock/out".into(),
                }
            }
        }
        impl IspBlock for LoweringBlock {
            fn id(&self) -> &str {
                &self.id
            }
            fn tensor_ns(&self) -> String {
                "LoweringBlock".to_string()
            }
            fn input_source(&self) -> Option<&str> {
                Some(&self.input_source)
            }
            fn set_input_source(&mut self, name: &str) {
                self.input_source = name.to_string();
            }
            fn prev(&self) -> Option<&Box<dyn IspBlock>> {
                None
            }
            fn set_prev(&mut self, _block: Box<dyn IspBlock>) {}
            fn next(&self) -> Option<&Box<dyn IspBlock>> {
                None
            }
            fn set_next(&mut self, _block: Box<dyn IspBlock>) {}
            fn frame_tensor(&self) -> Option<&str> {
                Some(&self.frame_tensor)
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
            fn output_value_info(&self) -> Option<Vec<u8>> {
                Some(Proto::value_info(
                    &self.frame_tensor,
                    &[
                        Proto::tensor_dim_value(1),
                        Proto::tensor_dim_value(3),
                        Proto::tensor_dim_param("H"),
                        Proto::tensor_dim_param("W"),
                    ],
                    1,
                ))
            }
            fn custom_op_types(&self) -> Option<&[&str]> {
                Some(&["isp::Mul", "isp::Add"])
            }
            fn custom_opsets(&self) -> Vec<(String, i64)> {
                vec![("isp".to_string(), 1)]
            }
            fn opset_mode(&self) -> BlockOpsetMode {
                BlockOpsetMode::Primitive
            }
            fn nodes(&self) -> Vec<Vec<u8>> {
                vec![
                    Proto::node("isp::Mul", &[&self.input_source, "const"], &["mid"], &[]),
                    Proto::node("isp::Add", &["mid", "bias"], &[&self.frame_tensor], &[]),
                ]
            }
        }

        let raw = RawInputBlock::new();
        let mut lowering = LoweringBlock::new();
        lowering.set_input_source(raw.frame_tensor().unwrap_or(""));
        let pipeline: Vec<&dyn IspBlock> = vec![&raw, &lowering];
        let model = GraphComposer::compose_from_vec(&pipeline, &[], 16).expect("compose");
        assert!(!model.is_empty());

        let model_str = String::from_utf8_lossy(&model);
        // The custom opset domain should still be emitted
        assert!(
            model_str.contains("isp"),
            "model should contain custom opset domain"
        );
        // But the node op types should be lowered to primitives
        assert!(
            model_str.contains("\"Mul\"") || model_str.contains("Mul"),
            "lowered model should contain primitive Mul, got: {}",
            model_str
        );
        assert!(
            model_str.contains("\"Add\"") || model_str.contains("Add"),
            "lowered model should contain primitive Add, got: {}",
            model_str
        );
        // The custom-prefixed versions should NOT appear in nodes
        assert!(
            !model_str.contains("isp::Mul"),
            "lowered model should not contain custom isp::Mul: {}",
            model_str
        );
        assert!(
            !model_str.contains("isp::Add"),
            "lowered model should not contain custom isp::Add: {}",
            model_str
        );
    }

    #[test]
    fn test_custom_opset_backward_compat() {
        let raw = RawInputBlock::new();
        let mut norm = NormalizeBlock::new();
        norm.set_input_source(raw.frame_tensor().unwrap_or(""));
        let pipeline: Vec<&dyn IspBlock> = vec![&raw, &norm];
        let model = GraphComposer::compose_from_vec(&pipeline, &[], 16).expect("compose");
        assert!(!model.is_empty());

        let model_str = String::from_utf8_lossy(&model);
        let has_isp = model_str.contains("\nisp\n") || model_str.contains("\"isp\"");
        assert!(
            !has_isp,
            "standard pipeline should not emit custom opset domain: {}",
            model_str
        );
    }
}
