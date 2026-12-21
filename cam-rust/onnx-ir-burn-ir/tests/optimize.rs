//! IR-level tests for the conservative Burn IR optimization pass.
//!
//! The pass is structural (it only removes or rewrites operations), so these
//! tests assert the resulting operation list directly. Value parity is covered
//! by the cam-burn runtime-graph tests, which replay the optimized graph
//! against the generated reference models on the ndarray backend; this crate
//! has no tensor backend of its own to evaluate with.

use burn_backend::{DType, Shape};
use burn_ir::{
    BinaryOpIr, GraphIr, InitOperationIr, NumericOperationIr, OperationIr, ReduceDimOpIr, ScalarIr,
    ScalarOpIr, ShapeOpIr, TensorId, TensorIr, TensorStatus,
};
use onnx_ir::ir::TensorData;
use onnx_ir_burn_ir::{optimize_lowered, Initializer, LoweredGraph, ValueBinding};

fn tensor(id: u64, shape: &[usize], status: TensorStatus) -> TensorIr {
    TensorIr {
        id: TensorId::new(id),
        shape: Shape::from(shape.to_vec()),
        status,
        dtype: DType::F32,
    }
}

fn add(lhs: TensorIr, rhs: TensorIr, out: TensorIr) -> OperationIr {
    OperationIr::NumericFloat(
        DType::F32,
        NumericOperationIr::Add(BinaryOpIr { lhs, rhs, out }),
    )
}

fn reshape(input: TensorIr, shape: &[usize], out: TensorIr) -> OperationIr {
    OperationIr::BaseFloat(burn_ir::BaseOperationIr::Reshape(ShapeOpIr::reshape(
        input,
        Shape::from(shape.to_vec()),
        || out.id,
    )))
}

fn clamp_min(lhs: TensorIr, bound: f64, out: TensorIr) -> OperationIr {
    OperationIr::NumericFloat(
        DType::F32,
        NumericOperationIr::ClampMin(ScalarOpIr {
            lhs,
            rhs: ScalarIr::Float(bound),
            out,
        }),
    )
}

fn clamp_max(lhs: TensorIr, bound: f64, out: TensorIr) -> OperationIr {
    OperationIr::NumericFloat(
        DType::F32,
        NumericOperationIr::ClampMax(ScalarOpIr {
            lhs,
            rhs: ScalarIr::Float(bound),
            out,
        }),
    )
}

fn lowered(operations: Vec<OperationIr>, outputs: Vec<TensorIr>) -> LoweredGraph {
    LoweredGraph {
        graph: GraphIr {
            operations,
            inputs: Vec::new(),
            outputs: outputs.iter().map(|tensor| tensor.id).collect(),
        },
        inputs: Vec::new(),
        outputs: outputs
            .into_iter()
            .enumerate()
            .map(|(index, tensor)| ValueBinding {
                name: format!("out{index}"),
                tensor,
            })
            .collect(),
        initializers: Vec::new(),
    }
}

#[test]
fn dead_operations_are_removed() {
    let out = tensor(3, &[2], TensorStatus::NotInit);
    let operations = vec![
        add(
            tensor(0, &[2], TensorStatus::ReadOnly),
            tensor(1, &[2], TensorStatus::ReadOnly),
            tensor(2, &[2], TensorStatus::NotInit),
        ),
        add(
            tensor(0, &[2], TensorStatus::ReadWrite),
            tensor(1, &[2], TensorStatus::ReadWrite),
            out.clone(),
        ),
    ];
    let mut graph = lowered(operations, vec![out]);

    let stats = optimize_lowered(&mut graph);

    assert_eq!(stats.dead_operations, 1);
    assert_eq!(graph.graph.operations.len(), 1);
    assert!(matches!(
        &graph.graph.operations[0],
        OperationIr::NumericFloat(_, NumericOperationIr::Add(op))
            if op.out.id == TensorId::new(3)
    ));
}

#[test]
fn unused_initializer_and_init_are_removed() {
    let init = InitOperationIr::create(Shape::new([1]), DType::F32, || TensorId::new(10));
    let constant = init.out.clone();
    let out = tensor(3, &[1], TensorStatus::NotInit);
    let operations = vec![
        OperationIr::Init(init),
        add(
            constant.clone(),
            tensor(0, &[1], TensorStatus::ReadOnly),
            tensor(2, &[1], TensorStatus::NotInit),
        ),
        add(
            tensor(0, &[1], TensorStatus::ReadWrite),
            tensor(1, &[1], TensorStatus::ReadWrite),
            out.clone(),
        ),
    ];
    let mut graph = lowered(operations, vec![out]);
    graph.graph.inputs = vec![constant.id, TensorId::new(0), TensorId::new(1)];
    graph.initializers = vec![Initializer {
        name: "c".into(),
        tensor: constant,
        data: TensorData::new(vec![1.0f32], Shape::new([1])),
    }];

    let stats = optimize_lowered(&mut graph);

    assert_eq!(stats.dead_operations, 2);
    assert_eq!(stats.dead_initializers, 1);
    assert!(graph.initializers.is_empty());
    assert_eq!(graph.graph.inputs, vec![TensorId::new(0), TensorId::new(1)]);
}

#[test]
fn identity_reshape_is_aliased_with_final_read() {
    let out = tensor(3, &[2, 3], TensorStatus::NotInit);
    let operations = vec![
        reshape(
            tensor(0, &[2, 3], TensorStatus::ReadWrite),
            &[2, 3],
            tensor(1, &[2, 3], TensorStatus::NotInit),
        ),
        add(
            tensor(1, &[2, 3], TensorStatus::ReadWrite),
            tensor(2, &[2, 3], TensorStatus::ReadOnly),
            out.clone(),
        ),
    ];
    let mut graph = lowered(operations, vec![out]);

    let stats = optimize_lowered(&mut graph);

    assert_eq!(stats.redundant_operations, 1);
    assert_eq!(graph.graph.operations.len(), 1);
    let OperationIr::NumericFloat(_, NumericOperationIr::Add(op)) = &graph.graph.operations[0]
    else {
        panic!("expected add");
    };
    assert_eq!(op.lhs.id, TensorId::new(0));
    assert_eq!(op.lhs.status, TensorStatus::ReadWrite);
}

#[test]
fn reduction_consumer_of_aliased_tensor_gets_the_final_read() {
    let out = tensor(2, &[1, 1, 1, 32], TensorStatus::NotInit);
    let operations = vec![
        reshape(
            tensor(0, &[1, 1, 32, 32], TensorStatus::ReadWrite),
            &[1, 1, 32, 32],
            tensor(1, &[1, 1, 32, 32], TensorStatus::NotInit),
        ),
        OperationIr::NumericFloat(
            DType::F32,
            NumericOperationIr::SumDim(ReduceDimOpIr {
                input: tensor(1, &[1, 1, 32, 32], TensorStatus::ReadWrite),
                out: out.clone(),
                axis: 2,
                accumulator_len: 1,
            }),
        ),
    ];
    let mut graph = lowered(operations, vec![out]);

    let stats = optimize_lowered(&mut graph);

    assert_eq!(stats.redundant_operations, 1);
    assert_eq!(graph.graph.operations.len(), 1);
    let OperationIr::NumericFloat(_, NumericOperationIr::SumDim(op)) = &graph.graph.operations[0]
    else {
        panic!("expected sum_dim");
    };
    assert_eq!(op.input.id, TensorId::new(0));
    assert_eq!(op.input.status, TensorStatus::ReadWrite);
}

#[test]
fn reshape_chain_collapses_through_shape_only_consumers() {
    let out = tensor(2, &[6], TensorStatus::NotInit);
    let operations = vec![
        reshape(
            tensor(0, &[2, 3], TensorStatus::ReadWrite),
            &[1, 6],
            tensor(1, &[1, 6], TensorStatus::NotInit),
        ),
        reshape(
            tensor(1, &[1, 6], TensorStatus::ReadWrite),
            &[6],
            out.clone(),
        ),
    ];
    let mut graph = lowered(operations, vec![out]);

    let stats = optimize_lowered(&mut graph);

    assert_eq!(stats.redundant_operations, 1);
    assert_eq!(graph.graph.operations.len(), 1);
    let OperationIr::BaseFloat(burn_ir::BaseOperationIr::Reshape(op)) = &graph.graph.operations[0]
    else {
        panic!("expected reshape");
    };
    assert_eq!(op.input.id, TensorId::new(0));
    assert_eq!(op.input.shape, Shape::new([2, 3]));
    assert_eq!(op.out.shape, Shape::new([6]));
}

#[test]
fn same_dtype_cast_is_kept() {
    // Burn IR can tag a comparison output with its operand dtype while the
    // runtime value is boolean; `cast_bool_comparisons` relies on an
    // IR-same-dtype Cast to turn that mask into a float. Removing it would
    // feed a bool tensor to a numeric consumer.
    let out = tensor(3, &[2], TensorStatus::NotInit);
    let operations = vec![
        OperationIr::BaseFloat(burn_ir::BaseOperationIr::Cast(burn_ir::CastOpIr {
            input: tensor(0, &[2], TensorStatus::ReadWrite),
            out: tensor(1, &[2], TensorStatus::NotInit),
        })),
        add(
            tensor(1, &[2], TensorStatus::ReadWrite),
            tensor(2, &[2], TensorStatus::ReadOnly),
            out.clone(),
        ),
    ];
    let mut graph = lowered(operations, vec![out]);

    let stats = optimize_lowered(&mut graph);

    assert_eq!(stats.redundant_operations, 0);
    assert_eq!(graph.graph.operations.len(), 2);
    assert!(matches!(
        graph.graph.operations[0],
        OperationIr::BaseFloat(burn_ir::BaseOperationIr::Cast(_))
    ));
}

#[test]
fn clamp_min_chains_keep_the_tighter_bound() {
    let out = tensor(2, &[2], TensorStatus::NotInit);
    let operations = vec![
        clamp_min(
            tensor(0, &[2], TensorStatus::ReadWrite),
            1.0,
            tensor(1, &[2], TensorStatus::NotInit),
        ),
        clamp_min(tensor(1, &[2], TensorStatus::ReadWrite), 3.0, out.clone()),
    ];
    let mut graph = lowered(operations, vec![out]);

    let stats = optimize_lowered(&mut graph);

    assert_eq!(stats.fused_clamps, 1);
    assert_eq!(graph.graph.operations.len(), 1);
    let OperationIr::NumericFloat(_, NumericOperationIr::ClampMin(op)) = &graph.graph.operations[0]
    else {
        panic!("expected clamp min");
    };
    assert_eq!(op.lhs.id, TensorId::new(0));
    assert_eq!(op.lhs.status, TensorStatus::ReadWrite);
    assert_eq!(op.rhs, ScalarIr::Float(3.0));
    assert_eq!(op.out.id, TensorId::new(2));
}

#[test]
fn clamp_max_chains_keep_the_tighter_bound() {
    let out = tensor(2, &[2], TensorStatus::NotInit);
    let operations = vec![
        clamp_max(
            tensor(0, &[2], TensorStatus::ReadWrite),
            5.0,
            tensor(1, &[2], TensorStatus::NotInit),
        ),
        clamp_max(tensor(1, &[2], TensorStatus::ReadWrite), 2.0, out.clone()),
    ];
    let mut graph = lowered(operations, vec![out]);

    optimize_lowered(&mut graph);

    let OperationIr::NumericFloat(_, NumericOperationIr::ClampMax(op)) = &graph.graph.operations[0]
    else {
        panic!("expected clamp max");
    };
    assert_eq!(op.rhs, ScalarIr::Float(2.0));
    assert_eq!(graph.graph.operations.len(), 1);
}

#[test]
fn reshape_of_single_use_initializer_folds_the_shape() {
    let init = InitOperationIr::create(Shape::new([1]), DType::F32, || TensorId::new(10));
    let constant = init.out.clone();
    let out = tensor(12, &[1, 1, 1, 1], TensorStatus::NotInit);
    let operations = vec![
        OperationIr::Init(init),
        reshape(
            constant.clone(),
            &[1, 1, 1, 1],
            tensor(11, &[1, 1, 1, 1], TensorStatus::NotInit),
        ),
        add(
            tensor(11, &[1, 1, 1, 1], TensorStatus::ReadWrite),
            tensor(0, &[1, 1, 1, 1], TensorStatus::ReadWrite),
            out.clone(),
        ),
    ];
    let mut graph = lowered(operations, vec![out]);
    graph.graph.inputs = vec![constant.id];
    graph.initializers = vec![Initializer {
        name: "grid".into(),
        tensor: constant.clone(),
        data: TensorData::new(vec![42.0f32], Shape::new([1])),
    }];

    let stats = optimize_lowered(&mut graph);

    assert_eq!(stats.folded_constants, 1);
    assert_eq!(graph.initializers[0].tensor.shape, Shape::new([1, 1, 1, 1]));
    assert_eq!(
        graph.initializers[0].data.shape().to_vec(),
        vec![1, 1, 1, 1]
    );
    assert_eq!(graph.graph.operations.len(), 2);
    let OperationIr::NumericFloat(_, NumericOperationIr::Add(op)) = &graph.graph.operations[1]
    else {
        panic!("expected add");
    };
    assert_eq!(op.lhs.id, constant.id);
    assert_eq!(op.lhs.shape, Shape::new([1, 1, 1, 1]));
}

#[test]
fn identical_views_are_shared() {
    let out = tensor(3, &[1, 6], TensorStatus::NotInit);
    let operations = vec![
        reshape(
            tensor(0, &[2, 3], TensorStatus::ReadOnly),
            &[1, 6],
            tensor(1, &[1, 6], TensorStatus::NotInit),
        ),
        reshape(
            tensor(0, &[2, 3], TensorStatus::ReadWrite),
            &[1, 6],
            tensor(2, &[1, 6], TensorStatus::NotInit),
        ),
        add(
            tensor(1, &[1, 6], TensorStatus::ReadOnly),
            tensor(2, &[1, 6], TensorStatus::ReadWrite),
            out.clone(),
        ),
    ];
    let mut graph = lowered(operations, vec![out]);

    let stats = optimize_lowered(&mut graph);

    assert_eq!(stats.redundant_operations, 1);
    assert_eq!(graph.graph.operations.len(), 2);
    let OperationIr::NumericFloat(_, NumericOperationIr::Add(op)) = &graph.graph.operations[1]
    else {
        panic!("expected add");
    };
    assert_eq!(op.lhs.id, TensorId::new(1));
    assert_eq!(op.rhs.id, TensorId::new(1));
    assert_eq!(op.lhs.status, TensorStatus::ReadOnly);
    assert_eq!(op.rhs.status, TensorStatus::ReadWrite);
}

#[test]
fn pinned_reshape_is_kept() {
    let out = tensor(1, &[2, 3], TensorStatus::NotInit);
    let operations = vec![reshape(
        tensor(0, &[2, 3], TensorStatus::ReadWrite),
        &[2, 3],
        out.clone(),
    )];
    let mut graph = lowered(operations, vec![out]);

    let stats = optimize_lowered(&mut graph);

    assert_eq!(stats.redundant_operations, 0);
    assert_eq!(graph.graph.operations.len(), 1);
}

#[test]
fn optimization_is_idempotent() {
    let out = tensor(2, &[2], TensorStatus::NotInit);
    let operations = vec![
        clamp_min(
            tensor(0, &[2], TensorStatus::ReadWrite),
            1.0,
            tensor(1, &[2], TensorStatus::NotInit),
        ),
        clamp_min(tensor(1, &[2], TensorStatus::ReadWrite), 3.0, out.clone()),
    ];
    let mut graph = lowered(operations, vec![out]);
    optimize_lowered(&mut graph);
    let once = graph.graph.operations.clone();

    let stats = optimize_lowered(&mut graph);

    assert_eq!(stats.eliminated(), 0);
    assert_eq!(graph.graph.operations, once);
}
