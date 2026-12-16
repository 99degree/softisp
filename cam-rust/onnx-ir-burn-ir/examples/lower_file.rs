//! Parse an ONNX file and lower it onto Burn IR, reporting what the graph needs.
//!
//! ```text
//! cargo run -p onnx-ir-burn-ir --example lower_file -- .tmp/LITE.onnx
//! ```

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let path = std::env::args()
        .nth(1)
        .ok_or("usage: lower_file <model.onnx>")?;
    let bytes = std::fs::read(&path)?;
    let graph = onnx_ir::OnnxGraphBuilder::new().parse_bytes(&bytes)?;
    println!(
        "{}: {} nodes, {} inputs, {} outputs",
        path,
        graph.nodes.len(),
        graph.inputs.len(),
        graph.outputs.len()
    );
    for node in &graph.nodes {
        println!("  {:?} {}", node.node_type(), node.name());
    }
    let lowered = onnx_ir_burn_ir::lower(&graph)?;
    println!(
        "lowered: {} operations, {} initializers, {} outputs",
        lowered.graph.operations.len(),
        lowered.initializers.len(),
        lowered.outputs.len()
    );
    Ok(())
}
