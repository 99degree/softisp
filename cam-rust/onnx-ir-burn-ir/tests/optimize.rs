//! IR-level tests for the conservative Burn IR optimization pass.
//!
//! The pass is structural (it only removes or rewrites operations), so these
//! tests assert the resulting operation list directly. Value parity is covered
//! by the cam-burn runtime-graph tests, which replay the optimized graph
//! against the generated reference models on the ndarray backend; this crate
//! has no tensor backend of its own to evaluate with.

use burn_backend::{DType, Shape};
use burn_ir::{
    BinaryOpIr, BoolOperationIr, CatOpIr, CustomOpIr, GraphIr, InitOperationIr, NumericOperationIr,
    OperationIr, PermuteOpIr, ReduceDimOpIr, ReduceOpIr, ScalarIr, ScalarOpIr, ShapeOpIr, TensorId,
    TensorIr, TensorStatus, UnaryOpIr,
};
use onnx_ir::ir::TensorData;
use onnx_ir_burn_ir::{
    batch_ranges, optimize_lowered, Initializer, LoweredGraph, ValueBinding, BATCH_BOUNDARY,
};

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

fn mul(lhs: TensorIr, rhs: TensorIr, out: TensorIr) -> OperationIr {
    OperationIr::NumericFloat(
        DType::F32,
        NumericOperationIr::Mul(BinaryOpIr { lhs, rhs, out }),
    )
}

fn neg(input: TensorIr, out: TensorIr) -> OperationIr {
    OperationIr::NumericFloat(
        DType::F32,
        NumericOperationIr::Neg(UnaryOpIr { input, out }),
    )
}

fn abs(input: TensorIr, out: TensorIr) -> OperationIr {
    OperationIr::NumericFloat(
        DType::F32,
        NumericOperationIr::Abs(UnaryOpIr { input, out }),
    )
}

fn not(input: TensorIr, out: TensorIr) -> OperationIr {
    OperationIr::Bool(BoolOperationIr::Not(UnaryOpIr { input, out }))
}

fn and(lhs: TensorIr, rhs: TensorIr, out: TensorIr) -> OperationIr {
    OperationIr::Bool(BoolOperationIr::And(BinaryOpIr { lhs, rhs, out }))
}

fn permute(input: TensorIr, axes: &[usize], out: TensorIr) -> OperationIr {
    OperationIr::BaseFloat(burn_ir::BaseOperationIr::Permute(PermuteOpIr {
        input,
        out,
        axes: axes.to_vec(),
    }))
}

fn cat(tensors: Vec<TensorIr>, axis: usize, out: TensorIr) -> OperationIr {
    OperationIr::BaseFloat(burn_ir::BaseOperationIr::Cat(CatOpIr {
        tensors,
        dim: axis,
        out,
    }))
}

fn sum_reduce(input: TensorIr, out: TensorIr) -> OperationIr {
    OperationIr::NumericFloat(
        DType::F32,
        NumericOperationIr::Sum(ReduceOpIr { input, out }),
    )
}

fn max_reduce(input: TensorIr, out: TensorIr) -> OperationIr {
    OperationIr::NumericFloat(
        DType::F32,
        NumericOperationIr::Max(ReduceOpIr { input, out }),
    )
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

    assert_eq!(stats.identity_operations, 1);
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

    assert_eq!(stats.identity_operations, 1);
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

#[test]
fn permute_chain_is_composed() {
    let out = tensor(4, &[4, 3, 2], TensorStatus::NotInit);
    let operations = vec![
        permute(
            tensor(0, &[2, 3, 4], TensorStatus::ReadWrite),
            &[2, 0, 1],
            tensor(1, &[4, 2, 3], TensorStatus::NotInit),
        ),
        permute(
            tensor(1, &[4, 2, 3], TensorStatus::ReadWrite),
            &[0, 2, 1],
            tensor(2, &[4, 3, 2], TensorStatus::NotInit),
        ),
        add(
            tensor(2, &[4, 3, 2], TensorStatus::ReadWrite),
            tensor(3, &[4, 3, 2], TensorStatus::ReadOnly),
            out.clone(),
        ),
    ];
    let mut graph = lowered(operations, vec![out]);

    let stats = optimize_lowered(&mut graph);

    assert_eq!(stats.composed_permutes, 1);
    assert_eq!(graph.graph.operations.len(), 2);
    let OperationIr::BaseFloat(burn_ir::BaseOperationIr::Permute(op)) = &graph.graph.operations[0]
    else {
        panic!("expected permute");
    };
    assert_eq!(op.input.id, TensorId::new(0));
    assert_eq!(op.axes, vec![2, 1, 0]);
    assert_eq!(op.out.shape, Shape::new([4, 3, 2]));
}

#[test]
fn permute_chain_with_a_shared_intermediate_is_kept() {
    let out = tensor(5, &[4, 3, 2], TensorStatus::NotInit);
    let operations = vec![
        permute(
            tensor(0, &[2, 3, 4], TensorStatus::ReadWrite),
            &[2, 0, 1],
            tensor(1, &[4, 2, 3], TensorStatus::NotInit),
        ),
        permute(
            tensor(1, &[4, 2, 3], TensorStatus::ReadWrite),
            &[0, 2, 1],
            tensor(2, &[4, 3, 2], TensorStatus::NotInit),
        ),
        add(
            tensor(1, &[4, 2, 3], TensorStatus::ReadOnly),
            tensor(2, &[4, 3, 2], TensorStatus::ReadWrite),
            tensor(3, &[4, 3, 2], TensorStatus::NotInit),
        ),
        add(
            tensor(3, &[4, 3, 2], TensorStatus::ReadWrite),
            tensor(4, &[4, 3, 2], TensorStatus::ReadOnly),
            out.clone(),
        ),
    ];
    let mut graph = lowered(operations, vec![out]);

    let stats = optimize_lowered(&mut graph);

    assert_eq!(stats.composed_permutes, 0);
    assert_eq!(graph.graph.operations.len(), 4);
}

#[test]
fn identity_permute_is_aliased() {
    let out = tensor(3, &[2, 3], TensorStatus::NotInit);
    let operations = vec![
        permute(
            tensor(0, &[2, 3], TensorStatus::ReadWrite),
            &[0, 1],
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

    assert_eq!(stats.identity_operations, 1);
    assert_eq!(graph.graph.operations.len(), 1);
    let OperationIr::NumericFloat(_, NumericOperationIr::Add(op)) = &graph.graph.operations[0]
    else {
        panic!("expected add");
    };
    assert_eq!(op.lhs.id, TensorId::new(0));
}

#[test]
fn single_input_concat_tap_is_aliased() {
    // A tap that only names its producer (a one-input Concat) must optimize to
    // the same graph as if the tap had never been inserted.
    let out = tensor(4, &[2, 3], TensorStatus::NotInit);
    let tapped_operations = vec![
        cat(
            vec![tensor(0, &[2, 3], TensorStatus::ReadWrite)],
            1,
            tensor(1, &[2, 3], TensorStatus::NotInit),
        ),
        add(
            tensor(1, &[2, 3], TensorStatus::ReadWrite),
            tensor(2, &[2, 3], TensorStatus::ReadOnly),
            out.clone(),
        ),
    ];
    let direct_operations = vec![add(
        tensor(0, &[2, 3], TensorStatus::ReadWrite),
        tensor(2, &[2, 3], TensorStatus::ReadOnly),
        out.clone(),
    )];
    let mut tapped = lowered(tapped_operations, vec![out.clone()]);
    let mut direct = lowered(direct_operations, vec![out]);

    let stats = optimize_lowered(&mut tapped);
    optimize_lowered(&mut direct);

    assert_eq!(stats.identity_operations, 1);
    assert_eq!(tapped.graph.operations, direct.graph.operations);
}

#[test]
fn multi_input_concat_is_not_an_identity() {
    let out = tensor(4, &[1, 6], TensorStatus::NotInit);
    let operations = vec![
        cat(
            vec![
                tensor(0, &[1, 3], TensorStatus::ReadWrite),
                tensor(1, &[1, 3], TensorStatus::ReadWrite),
            ],
            1,
            tensor(2, &[1, 6], TensorStatus::NotInit),
        ),
        add(
            tensor(2, &[1, 6], TensorStatus::ReadWrite),
            tensor(3, &[1, 6], TensorStatus::ReadOnly),
            out.clone(),
        ),
    ];
    let mut graph = lowered(operations, vec![out]);

    let stats = optimize_lowered(&mut graph);

    assert_eq!(stats.identity_operations, 0);
    assert_eq!(graph.graph.operations.len(), 2);
}

#[test]
fn identity_tap_keeps_the_final_read_of_a_shared_input() {
    // The aux-hook shape: the tapped tensor also feeds another consumer. After
    // the tap is aliased away the shared input has two reads, so only the last
    // one may be ReadWrite.
    let out = tensor(4, &[2], TensorStatus::NotInit);
    let operations = vec![
        add(
            tensor(0, &[2], TensorStatus::ReadWrite),
            tensor(1, &[2], TensorStatus::ReadOnly),
            tensor(2, &[2], TensorStatus::NotInit),
        ),
        cat(
            vec![tensor(0, &[2], TensorStatus::ReadWrite)],
            0,
            tensor(3, &[2], TensorStatus::NotInit),
        ),
        add(
            tensor(3, &[2], TensorStatus::ReadWrite),
            tensor(2, &[2], TensorStatus::ReadWrite),
            out.clone(),
        ),
    ];
    let mut graph = lowered(operations, vec![out]);

    let stats = optimize_lowered(&mut graph);

    assert_eq!(stats.identity_operations, 1);
    assert_eq!(graph.graph.operations.len(), 2);
    let OperationIr::NumericFloat(_, NumericOperationIr::Add(first)) = &graph.graph.operations[0]
    else {
        panic!("expected add");
    };
    assert_eq!(first.lhs.id, TensorId::new(0));
    assert_eq!(first.lhs.status, TensorStatus::ReadOnly);
    let OperationIr::NumericFloat(_, NumericOperationIr::Add(second)) = &graph.graph.operations[1]
    else {
        panic!("expected add");
    };
    assert_eq!(second.lhs.id, TensorId::new(0));
    assert_eq!(second.lhs.status, TensorStatus::ReadWrite);
}

#[test]
fn identity_tap_of_a_pinned_input_stays_read_only() {
    // A tensor that is a graph output must survive: even its final read stays
    // ReadOnly, so the alias cannot hand its storage to an in-place consumer.
    let shared = tensor(0, &[2], TensorStatus::ReadWrite);
    let out = tensor(4, &[2], TensorStatus::NotInit);
    let operations = vec![
        cat(
            vec![shared.clone()],
            0,
            tensor(3, &[2], TensorStatus::NotInit),
        ),
        add(
            tensor(3, &[2], TensorStatus::ReadWrite),
            shared.clone(),
            out.clone(),
        ),
    ];
    let mut graph = lowered(operations, vec![out, shared]);

    let stats = optimize_lowered(&mut graph);

    assert_eq!(stats.identity_operations, 1);
    assert_eq!(graph.graph.operations.len(), 1);
    let OperationIr::NumericFloat(_, NumericOperationIr::Add(op)) = &graph.graph.operations[0]
    else {
        panic!("expected add");
    };
    assert_eq!(op.rhs.id, TensorId::new(0));
    assert_eq!(op.rhs.status, TensorStatus::ReadOnly);
}

#[test]
fn double_negation_is_undone() {
    let out = tensor(3, &[2], TensorStatus::NotInit);
    let operations = vec![
        neg(
            tensor(0, &[2], TensorStatus::ReadWrite),
            tensor(1, &[2], TensorStatus::NotInit),
        ),
        neg(
            tensor(1, &[2], TensorStatus::ReadWrite),
            tensor(2, &[2], TensorStatus::NotInit),
        ),
        add(
            tensor(2, &[2], TensorStatus::ReadWrite),
            tensor(4, &[2], TensorStatus::ReadOnly),
            out.clone(),
        ),
    ];
    let mut graph = lowered(operations, vec![out]);

    let stats = optimize_lowered(&mut graph);

    assert_eq!(stats.fused_involutions, 1);
    assert_eq!(graph.graph.operations.len(), 1);
    let OperationIr::NumericFloat(_, NumericOperationIr::Add(op)) = &graph.graph.operations[0]
    else {
        panic!("expected add");
    };
    assert_eq!(op.lhs.id, TensorId::new(0));
}

#[test]
fn double_bool_not_is_undone() {
    let out = tensor(3, &[2], TensorStatus::NotInit);
    let operations = vec![
        not(
            tensor(0, &[2], TensorStatus::ReadWrite),
            tensor(1, &[2], TensorStatus::NotInit),
        ),
        not(
            tensor(1, &[2], TensorStatus::ReadWrite),
            tensor(2, &[2], TensorStatus::NotInit),
        ),
        and(
            tensor(2, &[2], TensorStatus::ReadWrite),
            tensor(4, &[2], TensorStatus::ReadOnly),
            out.clone(),
        ),
    ];
    let mut graph = lowered(operations, vec![out]);

    let stats = optimize_lowered(&mut graph);

    assert_eq!(stats.fused_involutions, 1);
    assert_eq!(graph.graph.operations.len(), 1);
    let OperationIr::Bool(BoolOperationIr::And(op)) = &graph.graph.operations[0] else {
        panic!("expected and");
    };
    assert_eq!(op.lhs.id, TensorId::new(0));
}

#[test]
fn abs_abs_collapses_to_one() {
    let out = tensor(3, &[2], TensorStatus::NotInit);
    let operations = vec![
        abs(
            tensor(0, &[2], TensorStatus::ReadWrite),
            tensor(1, &[2], TensorStatus::NotInit),
        ),
        abs(
            tensor(1, &[2], TensorStatus::ReadWrite),
            tensor(2, &[2], TensorStatus::NotInit),
        ),
        add(
            tensor(2, &[2], TensorStatus::ReadWrite),
            tensor(4, &[2], TensorStatus::ReadOnly),
            out.clone(),
        ),
    ];
    let mut graph = lowered(operations, vec![out]);

    let stats = optimize_lowered(&mut graph);

    assert_eq!(stats.fused_involutions, 1);
    assert_eq!(graph.graph.operations.len(), 2);
    assert!(matches!(
        &graph.graph.operations[0],
        OperationIr::NumericFloat(_, NumericOperationIr::Abs(_))
    ));
    let OperationIr::NumericFloat(_, NumericOperationIr::Add(op)) = &graph.graph.operations[1]
    else {
        panic!("expected add");
    };
    assert_eq!(op.lhs.id, TensorId::new(1));
}

#[test]
fn reduce_of_a_single_element_collapses() {
    let out = tensor(3, &[1], TensorStatus::NotInit);
    let operations = vec![
        sum_reduce(
            tensor(0, &[2, 3], TensorStatus::ReadWrite),
            tensor(1, &[1], TensorStatus::NotInit),
        ),
        max_reduce(
            tensor(1, &[1], TensorStatus::ReadWrite),
            tensor(2, &[1], TensorStatus::NotInit),
        ),
        add(
            tensor(2, &[1], TensorStatus::ReadWrite),
            tensor(4, &[1], TensorStatus::ReadOnly),
            out.clone(),
        ),
    ];
    let mut graph = lowered(operations, vec![out]);

    let stats = optimize_lowered(&mut graph);

    assert_eq!(stats.fused_reductions, 1);
    assert_eq!(graph.graph.operations.len(), 2);
    assert!(matches!(
        &graph.graph.operations[0],
        OperationIr::NumericFloat(_, NumericOperationIr::Sum(_))
    ));
    let OperationIr::NumericFloat(_, NumericOperationIr::Add(op)) = &graph.graph.operations[1]
    else {
        panic!("expected add");
    };
    assert_eq!(op.lhs.id, TensorId::new(1));
}

#[test]
fn reduce_of_a_multi_element_tensor_is_kept() {
    let out = tensor(3, &[1], TensorStatus::NotInit);
    let operations = vec![
        sum_reduce(
            tensor(0, &[2, 3], TensorStatus::ReadWrite),
            tensor(1, &[2], TensorStatus::NotInit),
        ),
        max_reduce(
            tensor(1, &[2], TensorStatus::ReadWrite),
            tensor(2, &[1], TensorStatus::NotInit),
        ),
        add(
            tensor(2, &[1], TensorStatus::ReadWrite),
            tensor(4, &[1], TensorStatus::ReadOnly),
            out.clone(),
        ),
    ];
    let mut graph = lowered(operations, vec![out]);

    let stats = optimize_lowered(&mut graph);

    assert_eq!(stats.fused_reductions, 0);
    assert_eq!(graph.graph.operations.len(), 3);
}

#[test]
fn multiply_by_one_is_removed() {
    let init = InitOperationIr::create(Shape::new([1]), DType::F32, || TensorId::new(10));
    let constant = init.out.clone();
    let out = tensor(3, &[2], TensorStatus::NotInit);
    let operations = vec![
        OperationIr::Init(init),
        mul(
            tensor(0, &[2], TensorStatus::ReadWrite),
            constant.clone(),
            tensor(1, &[2], TensorStatus::NotInit),
        ),
        add(
            tensor(1, &[2], TensorStatus::ReadWrite),
            tensor(2, &[2], TensorStatus::ReadOnly),
            out.clone(),
        ),
    ];
    let mut graph = lowered(operations, vec![out]);
    graph.graph.inputs = vec![constant.id, TensorId::new(0), TensorId::new(2)];
    graph.initializers = vec![Initializer {
        name: "one".into(),
        tensor: constant,
        data: TensorData::new(vec![1.0f32], Shape::new([1])),
    }];

    let stats = optimize_lowered(&mut graph);

    assert_eq!(stats.folded_identities, 1);
    assert!(graph.initializers.is_empty());
    assert_eq!(graph.graph.operations.len(), 1);
    let OperationIr::NumericFloat(_, NumericOperationIr::Add(op)) = &graph.graph.operations[0]
    else {
        panic!("expected add");
    };
    assert_eq!(op.lhs.id, TensorId::new(0));
}

#[test]
fn multiply_by_a_non_one_scalar_is_kept() {
    let init = InitOperationIr::create(Shape::new([1]), DType::F32, || TensorId::new(10));
    let constant = init.out.clone();
    let out = tensor(3, &[2], TensorStatus::NotInit);
    let operations = vec![
        OperationIr::Init(init),
        mul(
            tensor(0, &[2], TensorStatus::ReadWrite),
            constant.clone(),
            tensor(1, &[2], TensorStatus::NotInit),
        ),
        add(
            tensor(1, &[2], TensorStatus::ReadWrite),
            tensor(2, &[2], TensorStatus::ReadOnly),
            out.clone(),
        ),
    ];
    let mut graph = lowered(operations, vec![out]);
    graph.graph.inputs = vec![constant.id, TensorId::new(0), TensorId::new(2)];
    graph.initializers = vec![Initializer {
        name: "two".into(),
        tensor: constant,
        data: TensorData::new(vec![2.0f32], Shape::new([1])),
    }];

    let stats = optimize_lowered(&mut graph);

    assert_eq!(stats.folded_identities, 0);
    assert_eq!(graph.graph.operations.len(), 3);
}

fn boundary() -> OperationIr {
    OperationIr::Custom(CustomOpIr::new(BATCH_BOUNDARY, &[], &[]))
}

fn without_markers(operations: &[OperationIr]) -> Vec<OperationIr> {
    operations
        .iter()
        .filter(|op| !matches!(op, OperationIr::Custom(custom) if custom.id == BATCH_BOUNDARY))
        .cloned()
        .collect()
}

#[test]
fn batch_ranges_split_at_markers() {
    let operations = vec![
        add(
            tensor(0, &[2], TensorStatus::ReadOnly),
            tensor(1, &[2], TensorStatus::ReadOnly),
            tensor(2, &[2], TensorStatus::NotInit),
        ),
        boundary(),
        add(
            tensor(2, &[2], TensorStatus::ReadOnly),
            tensor(3, &[2], TensorStatus::ReadOnly),
            tensor(4, &[2], TensorStatus::NotInit),
        ),
        add(
            tensor(4, &[2], TensorStatus::ReadOnly),
            tensor(5, &[2], TensorStatus::ReadOnly),
            tensor(6, &[2], TensorStatus::NotInit),
        ),
        boundary(),
        add(
            tensor(6, &[2], TensorStatus::ReadOnly),
            tensor(7, &[2], TensorStatus::ReadOnly),
            tensor(8, &[2], TensorStatus::NotInit),
        ),
    ];

    assert_eq!(batch_ranges(&operations), vec![0..1, 2..4, 5..6]);
}

#[test]
fn batch_ranges_skip_empty_batches() {
    let operations = vec![
        boundary(),
        add(
            tensor(0, &[2], TensorStatus::ReadOnly),
            tensor(1, &[2], TensorStatus::ReadOnly),
            tensor(2, &[2], TensorStatus::NotInit),
        ),
        boundary(),
        boundary(),
        add(
            tensor(2, &[2], TensorStatus::ReadOnly),
            tensor(3, &[2], TensorStatus::ReadOnly),
            tensor(4, &[2], TensorStatus::NotInit),
        ),
        boundary(),
    ];

    assert_eq!(batch_ranges(&operations), vec![1..2, 4..5]);
}

#[test]
fn boundary_marker_survives_optimization_and_keeps_order() {
    let out = tensor(6, &[2], TensorStatus::NotInit);
    let operations = vec![
        add(
            tensor(0, &[2], TensorStatus::ReadOnly),
            tensor(1, &[2], TensorStatus::ReadOnly),
            tensor(2, &[2], TensorStatus::NotInit),
        ),
        boundary(),
        neg(
            tensor(2, &[2], TensorStatus::ReadWrite),
            tensor(3, &[2], TensorStatus::NotInit),
        ),
        neg(
            tensor(3, &[2], TensorStatus::ReadWrite),
            tensor(4, &[2], TensorStatus::NotInit),
        ),
        add(
            tensor(4, &[2], TensorStatus::ReadWrite),
            tensor(5, &[2], TensorStatus::ReadOnly),
            out.clone(),
        ),
    ];
    let mut graph = lowered(operations.clone(), vec![out]);

    let stats = optimize_lowered(&mut graph);

    assert_eq!(stats.fused_involutions, 1);
    assert_eq!(graph.graph.operations.len(), 3);
    assert!(matches!(
        &graph.graph.operations[1],
        OperationIr::Custom(custom) if custom.id == BATCH_BOUNDARY
    ));
    assert_eq!(batch_ranges(&graph.graph.operations), vec![0..1, 2..3]);
}

#[test]
fn marker_does_not_change_the_optimized_computation() {
    let out = tensor(6, &[2], TensorStatus::NotInit);
    let operations = vec![
        add(
            tensor(0, &[2], TensorStatus::ReadOnly),
            tensor(1, &[2], TensorStatus::ReadOnly),
            tensor(2, &[2], TensorStatus::NotInit),
        ),
        neg(
            tensor(2, &[2], TensorStatus::ReadWrite),
            tensor(3, &[2], TensorStatus::NotInit),
        ),
        neg(
            tensor(3, &[2], TensorStatus::ReadWrite),
            tensor(4, &[2], TensorStatus::NotInit),
        ),
        add(
            tensor(4, &[2], TensorStatus::ReadWrite),
            tensor(5, &[2], TensorStatus::ReadOnly),
            out.clone(),
        ),
    ];
    let mut with_marker = lowered(operations.clone(), vec![out.clone()]);
    with_marker.graph.operations.insert(1, boundary());
    let mut without_marker = lowered(operations, vec![out]);

    optimize_lowered(&mut with_marker);
    optimize_lowered(&mut without_marker);

    assert_eq!(
        without_markers(&with_marker.graph.operations),
        without_marker.graph.operations
    );
}
