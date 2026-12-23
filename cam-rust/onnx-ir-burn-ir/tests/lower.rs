use burn_backend::Shape;
use burn_ir::{
    ActivationOperationIr, BaseOperationIr, FloatOperationIr, IntOperationIr, NumericOperationIr,
    OperationIr, ScalarIr, TensorStatus,
};
use onnx_ir::ir::{ArgType, Argument, DType, OnnxGraph, TensorType};
use onnx_ir::node::arithmetic::{AddNode, MulNode};
use onnx_ir::node::bitshift::{BitShiftConfig, BitShiftNode, Direction};
use onnx_ir::node::bitwiseand::BitwiseAndNode;
use onnx_ir::node::cast::{CastConfig, CastNode};
use onnx_ir::node::comparison::GreaterNode;
use onnx_ir::node::concat::{ConcatConfig, ConcatNode};
use onnx_ir::node::erf::ErfNode;
use onnx_ir::node::flatten::{FlattenConfig, FlattenNode};
use onnx_ir::node::floor::FloorNode;
use onnx_ir::node::identity::IdentityNode;
use onnx_ir::node::logic::GreaterNode;
use onnx_ir::node::reduce::{ReduceAxes, ReduceConfig, ReduceMeanNode};
use onnx_ir::node::softmax::{SoftmaxConfig, SoftmaxNode};
use onnx_ir::{Node, OnnxGraph as Graph};
use onnx_ir_burn_ir::lower;

fn tensor_arg(name: &str, shape: &[usize], dtype: DType) -> Argument {
    Argument::new(
        name,
        ArgType::Tensor(TensorType::new_known(dtype, shape.to_vec())),
    )
}

fn graph(nodes: Vec<Node>, inputs: Vec<Argument>, outputs: Vec<Argument>) -> Graph {
    let mut graph = OnnxGraph::default();
    graph.nodes = nodes;
    graph.inputs = inputs;
    graph.outputs = outputs;
    graph
}

fn add(name: &str, lhs: Argument, rhs: Argument, out: Argument) -> Node {
    Node::Add(AddNode {
        name: name.into(),
        inputs: vec![lhs, rhs],
        outputs: vec![out],
    })
}

#[test]
fn add_lowers_to_numeric_add() {
    let a = tensor_arg("a", &[2, 3], DType::F32);
    let b = tensor_arg("b", &[2, 3], DType::F32);
    let c = tensor_arg("c", &[2, 3], DType::F32);
    let graph = graph(
        vec![add("add", a.clone(), b.clone(), c.clone())],
        vec![a, b],
        vec![c],
    );

    let lowered = lower(&graph).expect("lower");
    assert_eq!(lowered.graph.operations.len(), 1);
    match &lowered.graph.operations[0] {
        OperationIr::NumericFloat(DType::F32, NumericOperationIr::Add(op)) => {
            assert_eq!(op.out.shape, Shape::new([2, 3]));
            // Both inputs are consumed exactly once, so both may be reused.
            assert_eq!(op.lhs.status, TensorStatus::ReadWrite);
            assert_eq!(op.rhs.status, TensorStatus::ReadWrite);
        }
        other => panic!("unexpected operation {other:?}"),
    }
    assert_eq!(lowered.inputs.len(), 2);
    assert_eq!(lowered.outputs.len(), 1);
    assert_eq!(
        lowered.outputs[0].tensor.id,
        match &lowered.graph.operations[0] {
            OperationIr::NumericFloat(_, NumericOperationIr::Add(op)) => op.out.id,
            _ => unreachable!(),
        }
    );
}

#[test]
fn last_use_is_read_write_earlier_uses_are_read_only() {
    let a = tensor_arg("a", &[2], DType::F32);
    let b = tensor_arg("b", &[2], DType::F32);
    let c1 = tensor_arg("c1", &[2], DType::F32);
    let c2 = tensor_arg("c2", &[2], DType::F32);
    let graph = graph(
        vec![
            add("add1", a.clone(), b.clone(), c1.clone()),
            add("add2", a.clone(), c1, c2.clone()),
        ],
        vec![a, b],
        vec![c2],
    );

    let lowered = lower(&graph).expect("lower");
    let OperationIr::NumericFloat(_, NumericOperationIr::Add(first)) = &lowered.graph.operations[0]
    else {
        panic!("expected add");
    };
    let OperationIr::NumericFloat(_, NumericOperationIr::Add(second)) =
        &lowered.graph.operations[1]
    else {
        panic!("expected add");
    };
    assert_eq!(first.lhs.status, TensorStatus::ReadOnly);
    assert_eq!(second.lhs.status, TensorStatus::ReadWrite);
}

#[test]
fn cast_lowers_to_base_cast_of_the_input_kind() {
    let x = tensor_arg("x", &[2, 2], DType::F32);
    let y = tensor_arg("y", &[2, 2], DType::I32);
    let node = Node::Cast(CastNode {
        name: "cast".into(),
        inputs: vec![x.clone()],
        outputs: vec![y.clone()],
        config: CastConfig { to: DType::I32 },
    });
    let graph = graph(vec![node], vec![x], vec![y]);

    let lowered = lower(&graph).expect("lower");
    match &lowered.graph.operations[0] {
        OperationIr::BaseFloat(BaseOperationIr::Cast(op)) => {
            assert_eq!(op.out.dtype, DType::I32);
            assert_eq!(op.out.shape, Shape::new([2, 2]));
        }
        other => panic!("unexpected operation {other:?}"),
    }
}

#[test]
fn concat_lowers_to_cat_on_the_axis() {
    let a = tensor_arg("a", &[2, 3], DType::F32);
    let b = tensor_arg("b", &[2, 4], DType::F32);
    let c = tensor_arg("c", &[2, 7], DType::F32);
    let node = Node::Concat(ConcatNode {
        name: "concat".into(),
        inputs: vec![a.clone(), b.clone()],
        outputs: vec![c.clone()],
        config: ConcatConfig { axis: 1 },
    });
    let graph = graph(vec![node], vec![a, b], vec![c]);

    let lowered = lower(&graph).expect("lower");
    match &lowered.graph.operations[0] {
        OperationIr::BaseFloat(BaseOperationIr::Cat(op)) => {
            assert_eq!(op.dim, 1);
            assert_eq!(op.out.shape, Shape::new([2, 7]));
        }
        other => panic!("unexpected operation {other:?}"),
    }
}

#[test]
fn flatten_reshapes_to_the_declared_output_shape() {
    let x = tensor_arg("x", &[2, 3, 4], DType::F32);
    let y = tensor_arg("y", &[2, 12], DType::F32);
    let node = Node::Flatten(FlattenNode {
        name: "flatten".into(),
        inputs: vec![x.clone()],
        outputs: vec![y.clone()],
        config: FlattenConfig { axis: 1 },
    });
    let graph = graph(vec![node], vec![x], vec![y]);

    let lowered = lower(&graph).expect("lower");
    match &lowered.graph.operations[0] {
        OperationIr::BaseFloat(BaseOperationIr::Reshape(op)) => {
            assert_eq!(op.out.shape, Shape::new([2, 12]));
        }
        other => panic!("unexpected operation {other:?}"),
    }
}

#[test]
fn reduce_mean_with_keepdims_stays_one_operation() {
    let x = tensor_arg("x", &[2, 3, 4], DType::F32);
    let y = tensor_arg("y", &[2, 1, 4], DType::F32);
    let node = Node::ReduceMean(ReduceMeanNode {
        name: "reduce".into(),
        inputs: vec![x.clone()],
        outputs: vec![y.clone()],
        config: ReduceConfig {
            axes: ReduceAxes::Static(vec![1]),
            keepdims: true,
            noop_with_empty_axes: false,
        },
    });
    let graph = graph(vec![node], vec![x], vec![y]);

    let lowered = lower(&graph).expect("lower");
    assert_eq!(lowered.graph.operations.len(), 1);
    match &lowered.graph.operations[0] {
        OperationIr::NumericFloat(DType::F32, NumericOperationIr::MeanDim(op)) => {
            assert_eq!(op.axis, 1);
            assert_eq!(op.out.shape, Shape::new([2, 1, 4]));
        }
        other => panic!("unexpected operation {other:?}"),
    }
}

#[test]
fn reduce_mean_without_keepdims_reshapes_afterwards() {
    let x = tensor_arg("x", &[2, 3, 4], DType::F32);
    let y = tensor_arg("y", &[2, 4], DType::F32);
    let node = Node::ReduceMean(ReduceMeanNode {
        name: "reduce".into(),
        inputs: vec![x.clone()],
        outputs: vec![y.clone()],
        config: ReduceConfig {
            axes: ReduceAxes::Static(vec![1]),
            keepdims: false,
            noop_with_empty_axes: false,
        },
    });
    let graph = graph(vec![node], vec![x], vec![y]);

    let lowered = lower(&graph).expect("lower");
    assert_eq!(lowered.graph.operations.len(), 2);
    match &lowered.graph.operations[1] {
        OperationIr::BaseFloat(BaseOperationIr::Reshape(op)) => {
            assert_eq!(op.out.shape, Shape::new([2, 4]));
        }
        other => panic!("unexpected operation {other:?}"),
    }
}

#[test]
fn identity_aliases_its_input_without_an_operation() {
    let a = tensor_arg("a", &[2], DType::F32);
    let b = tensor_arg("b", &[2], DType::F32);
    let node = Node::Identity(IdentityNode {
        name: "identity".into(),
        inputs: vec![a.clone()],
        outputs: vec![b.clone()],
    });
    let graph = graph(vec![node], vec![a], vec![b]);

    let lowered = lower(&graph).expect("lower");
    assert!(lowered.graph.operations.is_empty());
    assert_eq!(lowered.outputs[0].tensor.id, lowered.inputs[0].tensor.id);
}

#[test]
fn softmax_lowers_to_the_activation() {
    let x = tensor_arg("x", &[2, 3], DType::F32);
    let y = tensor_arg("y", &[2, 3], DType::F32);
    let node = Node::Softmax(SoftmaxNode {
        name: "softmax".into(),
        inputs: vec![x.clone()],
        outputs: vec![y.clone()],
        config: SoftmaxConfig { axis: 1 },
    });
    let graph = graph(vec![node], vec![x], vec![y]);

    let lowered = lower(&graph).expect("lower");
    match &lowered.graph.operations[0] {
        OperationIr::Activation(ActivationOperationIr::Softmax(op)) => {
            assert_eq!(op.axis, 1);
        }
        other => panic!("unexpected operation {other:?}"),
    }
}

#[test]
fn unsupported_operator_is_an_error_not_a_silent_skip() {
    let x = tensor_arg("x", &[2], DType::F32);
    let y = tensor_arg("y", &[2], DType::F32);
    let node = Node::Erf(ErfNode {
        name: "erf".into(),
        inputs: vec![x.clone()],
        outputs: vec![y.clone()],
    });
    let graph = graph(vec![node], vec![x], vec![y]);

    match lower(&graph) {
        Err(onnx_ir_burn_ir::LowerError::UnsupportedOp { op, .. }) => assert_eq!(op, "Erf"),
        other => panic!("expected UnsupportedOp, got {other:?}"),
    }
}

/// The primitive DisplayBlock PackedRgb pack floors each channel to an integer
/// byte before the weighted sum (the fractional-bleed corruption fix). Burn
/// runs the same composed graph through the ir-ir path, so `Floor` must lower
/// to Burn IR's native floor instead of hitting `UnsupportedOp` like `Erf`
/// above. burn-wgpu executes it at runtime (burn's own display packer relies
/// on it).
#[test]
fn floor_lowers_to_burn_floor() {
    let x = tensor_arg("x", &[2, 2], DType::F32);
    let y = tensor_arg("y", &[2, 2], DType::F32);
    let node = Node::Floor(FloorNode {
        name: "floor".into(),
        inputs: vec![x.clone()],
        outputs: vec![y.clone()],
    });
    let graph = graph(vec![node], vec![x], vec![y]);

    let lowered = lower(&graph).expect("floor must lower, not UnsupportedOp");
    assert!(matches!(
        lowered.graph.operations[0],
        OperationIr::Float(DType::F32, FloatOperationIr::Floor(_))
    ));
}

#[test]
fn bitwise_and_lowers_to_int_bitwise_and() {
    // The gpu_split head's even lane: `input & 0xFFFF`, both INT32.
    let x = tensor_arg("x", &[1, 1, 2, 2], DType::I32);
    let mask = tensor_arg("mask", &[1], DType::I32);
    let out = tensor_arg("out", &[1, 1, 2, 2], DType::I32);
    let node = Node::BitwiseAnd(BitwiseAndNode {
        name: "bitwise_and".into(),
        inputs: vec![x.clone(), mask.clone()],
        outputs: vec![out.clone()],
    });
    let graph = graph(vec![node], vec![x, mask], vec![out]);

    let lowered = lower(&graph).expect("BitwiseAnd must lower, not UnsupportedOp");
    // The [1]-shaped scalar mask is rank-aligned to [1,1,1,1] (a Reshape op)
    // before the bitwise op — the same path the real head's INT32 scalar
    // consts take against the packed plane.
    assert_eq!(lowered.graph.operations.len(), 2);
    match &lowered.graph.operations[0] {
        OperationIr::BaseInt(BaseOperationIr::Reshape(op)) => {
            assert_eq!(op.out.shape, Shape::new([1, 1, 1, 1]));
        }
        other => panic!("unexpected rank-alignment operation {other:?}"),
    }
    match &lowered.graph.operations[1] {
        OperationIr::Int(IntOperationIr::BitwiseAnd(op)) => {
            assert_eq!(op.out.dtype, DType::I32);
            assert_eq!(op.out.shape, Shape::new([1, 1, 2, 2]));
        }
        other => panic!("unexpected operation {other:?}"),
    }
}

#[test]
fn bit_shift_right_lowers_to_int_bitwise_right_shift() {
    // The gpu_split head's odd lane: `input >> 16` (arithmetic; mask strips sign ext).
    let x = tensor_arg("x", &[1, 1, 2, 2], DType::I32);
    let shifts = tensor_arg("shifts", &[1], DType::I32);
    let out = tensor_arg("out", &[1, 1, 2, 2], DType::I32);
    let node = Node::BitShift(BitShiftNode {
        name: "bit_shift".into(),
        inputs: vec![x.clone(), shifts.clone()],
        outputs: vec![out.clone()],
        config: BitShiftConfig {
            direction: Direction::Right,
        },
    });
    let graph = graph(vec![node], vec![x, shifts], vec![out]);

    let lowered = lower(&graph).expect("BitShift(RIGHT) must lower, not UnsupportedOp");
    // Rank-aligns the [1]-shaped shift scalar first (Reshape), then shifts.
    assert_eq!(lowered.graph.operations.len(), 2);
    match &lowered.graph.operations[0] {
        OperationIr::BaseInt(BaseOperationIr::Reshape(op)) => {
            assert_eq!(op.out.shape, Shape::new([1, 1, 1, 1]));
        }
        other => panic!("unexpected rank-alignment operation {other:?}"),
    }
    match &lowered.graph.operations[1] {
        OperationIr::Int(IntOperationIr::BitwiseRightShift(op)) => {
            assert_eq!(op.out.dtype, DType::I32);
            assert_eq!(op.out.shape, Shape::new([1, 1, 2, 2]));
        }
        other => panic!("unexpected operation {other:?}"),
    }
}

#[test]
fn bit_shift_left_lowers_to_int_bitwise_left_shift() {
    let x = tensor_arg("x", &[1, 1, 2, 2], DType::I32);
    let shifts = tensor_arg("shifts", &[1], DType::I32);
    let out = tensor_arg("out", &[1, 1, 2, 2], DType::I32);
    let node = Node::BitShift(BitShiftNode {
        name: "bit_shift".into(),
        inputs: vec![x.clone(), shifts.clone()],
        outputs: vec![out.clone()],
        config: BitShiftConfig {
            direction: Direction::Left,
        },
    });
    let graph = graph(vec![node], vec![x, shifts], vec![out]);

    let lowered = lower(&graph).expect("BitShift(LEFT) must lower, not UnsupportedOp");
    // Rank-aligns the [1]-shaped shift scalar first (Reshape), then shifts.
    assert_eq!(lowered.graph.operations.len(), 2);
    match &lowered.graph.operations[0] {
        OperationIr::BaseInt(BaseOperationIr::Reshape(op)) => {
            assert_eq!(op.out.shape, Shape::new([1, 1, 1, 1]));
        }
        other => panic!("unexpected rank-alignment operation {other:?}"),
    }
    match &lowered.graph.operations[1] {
        OperationIr::Int(IntOperationIr::BitwiseLeftShift(op)) => {
            assert_eq!(op.out.dtype, DType::I32);
            assert_eq!(op.out.shape, Shape::new([1, 1, 2, 2]));
        }
        other => panic!("unexpected operation {other:?}"),
    }
}

#[test]
fn mul_chain_keeps_tensor_identity() {
    let a = tensor_arg("a", &[4], DType::F32);
    let b = tensor_arg("b", &[4], DType::F32);
    let c = tensor_arg("c", &[4], DType::F32);
    let node = Node::Mul(MulNode {
        name: "mul".into(),
        inputs: vec![a.clone(), b.clone()],
        outputs: vec![c.clone()],
    });
    let graph = graph(vec![node], vec![a, b], vec![c]);
    let lowered = lower(&graph).expect("lower");
    assert!(matches!(
        lowered.graph.operations[0],
        OperationIr::NumericFloat(_, NumericOperationIr::Mul(_))
    ));
}

/// A single-element constant rhs is the scalar itself, so the lowerer emits
/// `AddScalar` instead of `Reshape(rhs) + Add`. `ScalarOpIr::create` keeps the
/// lhs shape/dtype, which is exactly the broadcast result of the old path.
#[test]
fn add_with_single_element_constant_lowers_to_add_scalar() {
    let a = tensor_arg("a", &[2, 3], DType::I64);
    let s = Argument::from_const_i64("", 7);
    let c = tensor_arg("c", &[2, 3], DType::I64);
    let graph = graph(vec![add("add", a.clone(), s, c.clone())], vec![a], vec![c]);

    let lowered = lower(&graph).expect("lower");
    // One op: no rank-align Reshape and no separate initializer.
    assert_eq!(lowered.graph.operations.len(), 1);
    assert!(lowered.initializers.is_empty());
    match &lowered.graph.operations[0] {
        OperationIr::NumericInt(DType::I64, NumericOperationIr::AddScalar(op)) => {
            assert_eq!(op.rhs, ScalarIr::Int(7));
            assert_eq!(op.out.shape, Shape::new([2, 3]));
            assert_eq!(op.out.dtype, DType::I64);
        }
        other => panic!("unexpected operation {other:?}"),
    }
}

/// A runtime `[1]` operand has no known value, so it cannot become a
/// `ScalarIr`: the full binary path (rank-align Reshape + Add) is kept.
#[test]
fn add_with_runtime_single_element_operand_keeps_binary_op() {
    let a = tensor_arg("a", &[2, 3], DType::F32);
    let b = tensor_arg("b", &[1], DType::F32);
    let c = tensor_arg("c", &[2, 3], DType::F32);
    let graph = graph(
        vec![add("add", a.clone(), b.clone(), c.clone())],
        vec![a, b],
        vec![c],
    );

    let lowered = lower(&graph).expect("lower");
    assert_eq!(lowered.graph.operations.len(), 2);
    assert!(matches!(
        lowered.graph.operations[0],
        OperationIr::BaseFloat(BaseOperationIr::Reshape(_))
    ));
    assert!(matches!(
        lowered.graph.operations[1],
        OperationIr::NumericFloat(_, NumericOperationIr::Add(_))
    ));
}

/// A multi-element constant rhs does not broadcast as a scalar: keep the
/// binary op.
#[test]
fn add_with_multi_element_rhs_keeps_binary_op() {
    let a = tensor_arg("a", &[2, 3], DType::F32);
    let b = tensor_arg("b", &[3], DType::F32);
    let c = tensor_arg("c", &[2, 3], DType::F32);
    let graph = graph(
        vec![add("add", a.clone(), b.clone(), c.clone())],
        vec![a, b],
        vec![c],
    );

    let lowered = lower(&graph).expect("lower");
    assert_eq!(lowered.graph.operations.len(), 2);
    assert!(matches!(
        lowered.graph.operations[0],
        OperationIr::BaseFloat(BaseOperationIr::Reshape(_))
    ));
    assert!(matches!(
        lowered.graph.operations[1],
        OperationIr::NumericFloat(_, NumericOperationIr::Add(_))
    ));
}

#[test]
fn greater_with_single_element_constant_lowers_to_greater_elem() {
    let a = tensor_arg("a", &[4, 5], DType::I64);
    let s = Argument::from_const_i64("", 3);
    let c = tensor_arg("c", &[4, 5], DType::I64);
    let node = Node::Greater(GreaterNode {
        name: "greater".into(),
        inputs: vec![a.clone(), s],
        outputs: vec![c.clone()],
    });
    let graph = graph(vec![node], vec![a], vec![c]);

    let lowered = lower(&graph).expect("lower");
    assert_eq!(lowered.graph.operations.len(), 1);
    match &lowered.graph.operations[0] {
        OperationIr::NumericInt(DType::I64, NumericOperationIr::GreaterElem(op)) => {
            assert_eq!(op.rhs, ScalarIr::Int(3));
            assert_eq!(op.out.shape, Shape::new([4, 5]));
        }
        other => panic!("unexpected operation {other:?}"),
    }
}

#[test]
fn bitwise_and_with_single_element_constant_lowers_to_scalar() {
    let x = tensor_arg("x", &[1, 1, 2, 2], DType::I64);
    let mask = Argument::from_const_i64("", 0xFFFF);
    let out = tensor_arg("out", &[1, 1, 2, 2], DType::I64);
    let node = Node::BitwiseAnd(BitwiseAndNode {
        name: "bitwise_and".into(),
        inputs: vec![x.clone(), mask],
        outputs: vec![out.clone()],
    });
    let graph = graph(vec![node], vec![x], vec![out]);

    let lowered = lower(&graph).expect("lower");
    assert_eq!(lowered.graph.operations.len(), 1);
    match &lowered.graph.operations[0] {
        OperationIr::Int(IntOperationIr::BitwiseAndScalar(op)) => {
            assert_eq!(op.rhs, ScalarIr::Int(0xFFFF));
            assert_eq!(op.out.shape, Shape::new([1, 1, 2, 2]));
        }
        other => panic!("unexpected operation {other:?}"),
    }
}
