//! Compose the pipeline ONNX at runtime, normalize it like the build-time
//! import did, and lower it onto Burn IR.
//!
//! ```text
//! cargo run -p cam-burn --features burn-runtime-graph --example lower_runtime
//! ```

use cam_burn::onnx_compat;
use cam_isp::pipeline::{BlockOpsetMode, GraphComposer, IspBlock};
use cam_isp::profile::PipelineProfile;

fn main() {
    for (label, profile) in [
        ("LITE", PipelineProfile::LITE),
        ("MED", PipelineProfile::MED),
        ("HEAVY", PipelineProfile::HEAVY),
        ("FUSED", PipelineProfile::FUSED),
    ] {
        let mut blocks = profile.build_blocks(64, 64, 0);
        blocks.extend(profile.build_aux_blocks(64, 64));
        for block in &mut blocks {
            block.set_opset_mode(BlockOpsetMode::Primitive);
        }
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|block| block.as_ref()).collect();
        let composed = GraphComposer::compose_from_vec_with_mode(
            &refs,
            &[],
            21,
            Some(BlockOpsetMode::Primitive),
        )
        .unwrap_or_else(|error| panic!("{label}: compose failed: {error}"));

        // The same protobuf fixups the build-time burn-onnx import applied.
        let normalized = onnx_compat::lift_squeeze_axes(&composed)
            .and_then(|bytes| onnx_compat::lift_concat_shapes(&bytes))
            .and_then(|bytes| onnx_compat::cast_bool_comparisons(&bytes))
            .unwrap_or_else(|error| panic!("{label}: normalize failed: {error}"));

        // Same as the runtime session: the composed chain's constant+constant
        // `Add` trips onnx-ir 0.22's broadcast-unaware constant folder.
        let graph = onnx_ir::OnnxGraphBuilder::new()
            .simplify(false)
            .parse_bytes(&normalized)
            .unwrap_or_else(|error| panic!("{label}: onnx-ir parse failed: {error}"));
        match onnx_ir_burn_ir::lower(&graph) {
            Ok(lowered) => {
                println!(
                    "{label}: {} nodes -> {} burn-ir ops, {} initializers, {} outputs",
                    graph.nodes.len(),
                    lowered.graph.operations.len(),
                    lowered.initializers.len(),
                    lowered.outputs.len()
                );
                let mut counts: std::collections::BTreeMap<String, usize> =
                    std::collections::BTreeMap::new();
                for op in &lowered.graph.operations {
                    let debug = format!("{op:?}");
                    let name = debug
                        .split(['(', ',', ' '])
                        .filter(|part| !part.is_empty())
                        .take(3)
                        .collect::<Vec<_>>()
                        .join(" ");
                    *counts.entry(name).or_default() += 1;
                }
                for (name, count) in counts {
                    println!("    {count:3}  {name}");
                }
            }
            Err(error) => println!("{label}: lowering failed: {error}"),
        }
    }
}
