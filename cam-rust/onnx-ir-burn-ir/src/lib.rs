//! Lower ONNX graphs onto Burn's intermediate representation.
//!
//! [`onnx-ir`] parses an ONNX model into a typed graph of operators with
//! inferred shapes and dtypes; [`burn-ir`] describes tensor operations as
//! serializable data. This crate is the bridge: [`lower`] walks the ONNX graph
//! and emits a [`burn_ir::GraphIr`] whose operations only reference tensors the
//! graph declares.
//!
//! The lowering reuses both crates instead of re-implementing them:
//!
//! - ONNX parsing, attribute normalization and shape inference come from
//!   `onnx-ir`: every operator is already a typed [`onnx_ir::Node`] and every
//!   [`onnx_ir::ir::Argument`] carries its dtype and static shape.
//! - Output shapes and dtypes of each Burn IR operation are computed by
//!   `burn-ir`'s own `create` constructors, so the lowering only chooses the
//!   operation variant and supplies its inputs.
//!
//! Only on-device tensor values are lowered. Constants are uploaded as
//! `Init` operations and returned in [`LoweredGraph::initializers`]; the
//! caller registers them as handles before executing the graph. Operators (or
//! configurations) without a lowering fail with [`LowerError`] instead of
//! being silently dropped.
//!
//! # Example
//!
//! ```ignore
//! let graph = onnx_ir::OnnxGraphBuilder::new().parse_file("model.onnx")?;
//! let lowered = onnx_ir_burn_ir::lower(&graph)?;
//! for init in &lowered.initializers {
//!     handles.register_float_tensor::<B>(&init.tensor.id, upload(&init.data));
//! }
//! // ... execute lowered.graph ...
//! ```

mod context;
mod error;
mod lower;
mod optimize;

use std::collections::{HashMap, HashSet};

use onnx_ir::ir::OnnxGraph;
use onnx_ir::Node;

pub use context::{Initializer, LoweredGraph, ValueBinding};
pub use error::LowerError;
pub use optimize::{batch_ranges, optimize_lowered, OptimizationStats, BATCH_BOUNDARY};

use context::LoweringContext;

/// Lower one ONNX graph onto Burn IR.
///
/// Every ONNX value is assigned a [`burn_ir::TensorId`]; [`LoweredGraph`]
/// exposes the mapping for inputs, outputs and initializers together with the
/// operations. Values that are consumed for the last time are marked
/// `ReadWrite` so the executor can reuse their storage; graph outputs are
/// never consumed in place.
pub fn lower(graph: &OnnxGraph) -> Result<LoweredGraph, LowerError> {
    let aliases = collect_aliases(graph);
    let graph_outputs: HashSet<String> = graph
        .outputs
        .iter()
        .map(|arg| resolve(&aliases, &arg.name).to_string())
        .collect();
    let uses = count_uses(graph, &aliases);
    let mut context = LoweringContext::new(uses, aliases, graph_outputs);

    for arg in &graph.inputs {
        // Old ONNX files list initializers among the inputs.
        if arg.value().is_some() {
            continue;
        }
        context.declare_input(arg)?;
    }
    for node in &graph.nodes {
        context.lower_node(node)?;
    }
    context.finish(graph)
}

/// Identity outputs alias their input, so consumers can resolve straight to
/// the producer and the identity needs no operation of its own.
fn collect_aliases(graph: &OnnxGraph) -> HashMap<String, String> {
    let mut aliases = HashMap::new();
    for node in &graph.nodes {
        if let Node::Identity(identity) = node {
            if let (Some(input), Some(output)) = (identity.inputs.first(), identity.outputs.first())
            {
                if !input.is_optional() && !output.name.is_empty() {
                    aliases.insert(output.name.clone(), input.name.clone());
                }
            }
        }
    }
    let names: Vec<String> = aliases.keys().cloned().collect();
    for name in names {
        let mut target = aliases[&name].clone();
        // The graph is a DAG, so the chase terminates.
        while let Some(next) = aliases.get(&target) {
            target = next.clone();
        }
        aliases.insert(name, target);
    }
    aliases
}

fn resolve<'a>(aliases: &'a HashMap<String, String>, name: &'a str) -> &'a str {
    let mut current = name;
    while let Some(next) = aliases.get(current) {
        current = next;
    }
    current
}

/// How many times each resolved value is read by real operations.
fn count_uses(graph: &OnnxGraph, aliases: &HashMap<String, String>) -> HashMap<String, usize> {
    let mut uses = HashMap::new();
    for node in &graph.nodes {
        // Identity is transparent and Constant values are materialized on
        // demand, so neither reads its inputs.
        if matches!(node, Node::Identity(_) | Node::Constant(_)) {
            continue;
        }
        for arg in node.inputs() {
            if arg.is_optional() {
                continue;
            }
            *uses
                .entry(resolve(aliases, &arg.name).to_string())
                .or_insert(0) += 1;
        }
    }
    uses
}
