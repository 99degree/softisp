use std::collections::{HashMap, HashSet};

use burn_backend::{DType, Shape};
use burn_ir::{GraphIr, InitOperationIr, OperationIr, TensorId, TensorIr, TensorStatus};
use onnx_ir::ir::{Argument, TensorData};

use crate::LowerError;

/// A graph value bound to its Burn IR tensor.
#[derive(Clone, Debug)]
pub struct ValueBinding {
    /// ONNX value name.
    pub name: String,
    /// Tensor the name resolves to.
    pub tensor: TensorIr,
}

/// A constant tensor the caller must register as a handle before running the
/// graph, keyed by the [`TensorId`] the operations reference.
#[derive(Clone, Debug)]
pub struct Initializer {
    /// ONNX value name (may be empty for embedded constants).
    pub name: String,
    /// Tensor produced by the `Init` operation.
    pub tensor: TensorIr,
    /// The constant payload.
    pub data: TensorData,
}

/// An ONNX graph lowered to Burn IR.
#[derive(Debug)]
pub struct LoweredGraph {
    /// Operations with an explicit tensor boundary.
    pub graph: GraphIr,
    /// Graph inputs, in ONNX order.
    pub inputs: Vec<ValueBinding>,
    /// Graph outputs, in ONNX order.
    pub outputs: Vec<ValueBinding>,
    /// Constant tensors to register before executing [`LoweredGraph::graph`].
    pub initializers: Vec<Initializer>,
}

/// State shared by the per-operator lowerings.
pub(crate) struct LoweringContext {
    next_id: u64,
    /// Latest tensor produced for each ONNX value name.
    values: HashMap<String, TensorIr>,
    /// Uses left per tensor, so the last read can be marked in-place.
    remaining: HashMap<TensorId, usize>,
    /// Tensors that must survive the graph (graph outputs).
    pinned: HashSet<TensorId>,
    ops: Vec<OperationIr>,
    initializers: Vec<Initializer>,
    /// Constant argument name -> tensor, so a constant is uploaded once.
    constants: HashMap<String, TensorId>,
    /// Total reads per resolved value name.
    uses: HashMap<String, usize>,
    /// Identity outputs resolve to the value they alias.
    aliases: HashMap<String, String>,
    /// Graph output names, already resolved through aliases.
    graph_outputs: HashSet<String>,
}

impl LoweringContext {
    pub(crate) fn new(
        uses: HashMap<String, usize>,
        aliases: HashMap<String, String>,
        graph_outputs: HashSet<String>,
    ) -> Self {
        Self {
            next_id: 0,
            values: HashMap::new(),
            remaining: HashMap::new(),
            pinned: HashSet::new(),
            ops: Vec::new(),
            initializers: Vec::new(),
            constants: HashMap::new(),
            uses,
            aliases,
            graph_outputs,
        }
    }

    pub(crate) fn next_id(&mut self) -> TensorId {
        let id = TensorId::new(self.next_id);
        self.next_id += 1;
        id
    }

    pub(crate) fn resolve(&self, name: &str) -> String {
        let mut current = name;
        while let Some(next) = self.aliases.get(current) {
            current = next;
        }
        current.to_string()
    }

    /// Record a value produced by an operation.
    pub(crate) fn register_value(&mut self, name: &str, tensor: &TensorIr) {
        if name.is_empty() {
            return;
        }
        if self.graph_outputs.contains(name) {
            self.pinned.insert(tensor.id);
        }
        if let Some(&uses) = self.uses.get(name) {
            self.remaining.insert(tensor.id, uses);
        }
        self.values.insert(name.to_string(), tensor.clone());
    }

    /// Snapshot of a tensor for one read, with the status that read deserves.
    fn use_tensor(&mut self, tensor: &TensorIr) -> TensorIr {
        let status = if self.pinned.contains(&tensor.id) {
            TensorStatus::ReadOnly
        } else {
            match self.remaining.get_mut(&tensor.id) {
                Some(left) if *left > 1 => {
                    *left -= 1;
                    TensorStatus::ReadOnly
                }
                Some(left) if *left == 1 => {
                    *left = 0;
                    TensorStatus::ReadWrite
                }
                // Already consumed: never take the same handle twice.
                Some(_) => TensorStatus::ReadOnly,
                None => TensorStatus::ReadWrite,
            }
        };
        TensorIr {
            status,
            ..tensor.clone()
        }
    }

    /// Resolve one node input, materializing constants on first use.
    pub(crate) fn tensor(&mut self, arg: &Argument) -> Result<TensorIr, LowerError> {
        let tensor = if let Some(data) = arg.value() {
            self.constant(arg, data)?
        } else {
            let name = self.resolve(&arg.name);
            self.values
                .get(&name)
                .cloned()
                .ok_or(LowerError::UnknownValue { name })?
        };
        Ok(self.use_tensor(&tensor))
    }

    /// Positional required input.
    pub(crate) fn input(
        &mut self,
        node: &str,
        inputs: &[Argument],
        index: usize,
    ) -> Result<TensorIr, LowerError> {
        let arg = inputs.get(index).ok_or_else(|| LowerError::MissingInput {
            node: node.to_string(),
            index,
        })?;
        if arg.is_optional() {
            return Err(LowerError::MissingInput {
                node: node.to_string(),
                index,
            });
        }
        self.tensor(arg)
    }

    /// Positional optional input.
    pub(crate) fn optional_input(
        &mut self,
        inputs: &[Argument],
        index: usize,
    ) -> Result<Option<TensorIr>, LowerError> {
        match inputs.get(index) {
            Some(arg) if !arg.is_optional() => Ok(Some(self.tensor(arg)?)),
            _ => Ok(None),
        }
    }

    /// Materialize a constant argument as an `Init` operation.
    fn constant(&mut self, arg: &Argument, data: TensorData) -> Result<TensorIr, LowerError> {
        let named = !arg.name.is_empty();
        if named {
            if let Some(id) = self.constants.get(&arg.name) {
                let tensor = self
                    .values
                    .get(&arg.name)
                    .cloned()
                    .unwrap_or_else(|| TensorIr::uninit(*id, Shape::new([]), data.dtype()));
                return Ok(tensor);
            }
        }

        let shape = data.shape().clone();
        let dtype = data.dtype();
        let id = self.next_id();
        let init = InitOperationIr::create(shape, dtype, || id);

        if named {
            if let Some(&uses) = self.uses.get(&arg.name) {
                self.remaining.insert(id, uses);
            }
            if self.graph_outputs.contains(&arg.name) {
                self.pinned.insert(id);
            }
            self.constants.insert(arg.name.clone(), id);
            self.values.insert(arg.name.clone(), init.out.clone());
        } else {
            self.remaining.insert(id, 1);
        }

        self.initializers.push(Initializer {
            name: arg.name.clone(),
            tensor: init.out.clone(),
            data,
        });
        self.ops.push(OperationIr::Init(init));
        Ok(self.values.get(&arg.name).cloned().unwrap_or_else(|| {
            // Anonymous constant: hand back a tensor with the same identity.
            TensorIr::uninit(id, Shape::new([]), dtype)
        }))
    }

    /// Record a node output under its ONNX name.
    pub(crate) fn output(&mut self, arg: &Argument, tensor: &TensorIr) {
        self.register_value(&arg.name, tensor);
    }

    /// Declare a graph input.
    pub(crate) fn declare_input(&mut self, arg: &Argument) -> Result<TensorIr, LowerError> {
        let shape = static_shape(arg)?;
        let dtype = dtype_of(arg)?;
        let tensor = TensorIr::uninit(self.next_id(), shape, dtype);
        self.register_value(&arg.name, &tensor);
        Ok(tensor)
    }

    pub(crate) fn push(&mut self, op: OperationIr) {
        self.ops.push(op);
    }

    /// A tensor that is the sole reader of a value produced inside an
    /// operator lowering (e.g. the reshape after a reduce).
    pub(crate) fn consume(&mut self, tensor: &TensorIr) -> TensorIr {
        self.use_tensor(tensor)
    }

    /// Close the graph: resolve outputs and build the explicit boundary.
    pub(crate) fn finish(mut self, graph: &onnx_ir::OnnxGraph) -> Result<LoweredGraph, LowerError> {
        let mut inputs = Vec::new();
        for arg in &graph.inputs {
            // Initializers listed as inputs are materialized on demand.
            if arg.value().is_some() {
                continue;
            }
            let name = self.resolve(&arg.name);
            if let Some(tensor) = self.values.get(&name) {
                inputs.push(ValueBinding {
                    name: arg.name.clone(),
                    tensor: tensor.clone(),
                });
            }
        }

        let mut outputs = Vec::new();
        for arg in &graph.outputs {
            let tensor = if let Some(data) = arg.value() {
                self.constant(arg, data)?
            } else {
                let name = self.resolve(&arg.name);
                self.values
                    .get(&name)
                    .cloned()
                    .ok_or(LowerError::UnknownValue { name })?
            };
            outputs.push(ValueBinding {
                name: arg.name.clone(),
                tensor,
            });
        }

        let mut boundary_inputs: Vec<TensorId> = inputs.iter().map(|b| b.tensor.id).collect();
        for init in &self.initializers {
            if !boundary_inputs.contains(&init.tensor.id) {
                boundary_inputs.push(init.tensor.id);
            }
        }
        let boundary_outputs: Vec<TensorId> = outputs.iter().map(|b| b.tensor.id).collect();

        Ok(LoweredGraph {
            graph: GraphIr {
                operations: self.ops,
                inputs: boundary_inputs,
                outputs: boundary_outputs,
            },
            inputs,
            outputs,
            initializers: self.initializers,
        })
    }
}

/// Static shape of an argument, or an error naming it.
pub(crate) fn static_shape(arg: &Argument) -> Result<Shape, LowerError> {
    arg.ty
        .static_shape_known()
        .map(Shape::from)
        .ok_or_else(|| LowerError::DynamicShape {
            name: arg.name.clone(),
        })
}

/// Element type of an argument.
pub(crate) fn dtype_of(arg: &Argument) -> Result<DType, LowerError> {
    match arg.ty {
        onnx_ir::ir::ArgType::Shape(_) => Err(LowerError::UnsupportedType {
            name: arg.name.clone(),
            ty: format!("{:?}", arg.ty),
        }),
        _ => Ok(arg.ty.elem_type()),
    }
}
