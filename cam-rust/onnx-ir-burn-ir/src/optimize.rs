//! Conservative optimization of a lowered Burn IR graph.
//!
//! The pass runs once per lowered graph, before the runtime replays it every
//! frame, and only applies rewrites that are provably value-preserving on the
//! Burn IR surface the interpreter uses:
//!
//! - dead-code elimination (operations whose outputs feed no surviving
//!   consumer, plus the initializers of removed `Init` operations);
//! - identity-operation elimination: an op that returns its input unchanged
//!   (identity `Reshape`, identity `Permute`, a one-input `Cat`) is aliased
//!   away;
//! - redundant-view removal: `Reshape` chains whose intermediate is consumed
//!   only by other `Reshape`s, and duplicate `Reshape`/`Cast` operations
//!   (common view elimination);
//! - `ClampMin`/`ClampMax` consolidation
//!   (`ClampMin(ClampMin(x, a), b) == ClampMin(x, max(a, b))`, same for max);
//! - constant folding of a `Reshape` applied to a single-use initializer
//!   (the payload bytes are unchanged, only the declared shape moves);
//! - composition of adjacent data-movement ops and cancellation of bit-exact
//!   involutions: `Permute(Permute(x, p1), p2) == Permute(x, p2 . p1)`, an
//!   identity `Permute` is a view, `Neg(Neg(x)) == x`, `Not(Not(x)) == x`,
//!   `Abs(Abs(x)) == Abs(x)`, and a full reduction of a one-element tensor is
//!   the identity (`Sum(Sum(x)) == Sum(x)`, ...);
//! - removal of element-wise identities whose scalar operand is a constant
//!   (`Mul(x, 1) == x`, `Div(x, 1) == x`).
//!
//! It never changes a dtype, a rounding point, or broadcast semantics, and it
//! never crosses the ONNX -> MNN three-stage isolation (this is the Burn-only
//! runtime path). Operations keep their relative order; only removed entries
//! disappear, so the result is deterministic.
//!
//! Deliberately *not* fused, because they would move a rounding point or
//! change broadcast semantics and so could not stay byte-identical:
//! - `Mul(Mul(x, a), b) -> Mul(x, a*b)` and `Add(Add(x, a), b) -> Add(x, a+b)`:
//!   floating-point multiply/add are not associative, so the reassociated form
//!   rounds at a different point;
//! - `Add(Mul(x, s), b)`: Burn IR has no fused scale+bias op to land in;
//! - multi-axis reduce chains into `SumDims`/`MeanDims`: the accumulator order
//!   changes and float sums are order-dependent;
//! - `Cast` chains and cast elimination (see below);
//! - `Reshape(Transpose(x))` and similar mixed view rewrites, which are not
//!   provably equivalent for an arbitrary reshape target.
//!
//! A `Cast` is deliberately never removed just because its declared input and
//! output dtypes match. Burn IR tags a comparison output with its *operand*
//! dtype while the runtime value is boolean (see `onnx_compat::
//! cast_bool_comparisons`, which inserts a Cast to float after every
//! comparison); that Cast is what turns the boolean mask into a float, so the
//! IR dtype alone is not a proof that the cast is a no-op.

use std::collections::{HashMap, HashSet};
use std::ops::Range;

use burn_backend::{DType, Shape};
use burn_ir::{
    BaseOperationIr, BinaryOpIr, BoolOperationIr, CastOpIr, CatOpIr, IrVisitorMut,
    NumericOperationIr, OperationIr, PermuteOpIr, ReduceOpIr, ScalarIr, ScalarOpIr, ShapeOpIr,
    TensorId, TensorIr, TensorStatus, UnaryOpIr,
};
use onnx_ir::ir::TensorData;

use crate::LoweredGraph;

/// What one [`optimize_lowered`] run changed.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub struct OptimizationStats {
    /// Operations before the pass.
    pub before: usize,
    /// Operations after the pass.
    pub after: usize,
    /// Operations removed as dead code (including unused `Init`s).
    pub dead_operations: usize,
    /// Initializers dropped together with their unused `Init`.
    pub dead_initializers: usize,
    /// Duplicate view sharing and `Reshape`-chain collapses.
    pub redundant_operations: usize,
    /// Reshapes of single-use initializers folded into the initializer shape.
    pub folded_constants: usize,
    /// Clamp pairs merged into one clamp.
    pub fused_clamps: usize,
    /// Adjacent `Permute` operations composed into one.
    pub composed_permutes: usize,
    /// Bit-exact involutions/idempotent pairs collapsed (`Neg(Neg)`,
    /// `Not(Not)`, `Abs(Abs)`).
    pub fused_involutions: usize,
    /// Full reductions of a one-element tensor folded into their producer.
    pub fused_reductions: usize,
    /// Element-wise identities with a constant operand removed
    /// (`Mul(x, 1)`, `Div(x, 1)`).
    pub folded_identities: usize,
    /// Pure identity operations aliased to their input: identity
    /// `Reshape`/`Permute` and a one-input `Cat` (same shape and dtype, no
    /// layout change or rounding).
    pub identity_operations: usize,
}

impl OptimizationStats {
    /// Operations eliminated by the pass.
    pub fn eliminated(&self) -> usize {
        self.before.saturating_sub(self.after)
    }
}

impl core::fmt::Display for OptimizationStats {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        write!(
            f,
            "{} -> {} ops (dead={}, inits={}, redundant={}, folded={}, clamps={}, \
             permutes={}, involutions={}, reductions={}, identities={}, identity_ops={})",
            self.before,
            self.after,
            self.dead_operations,
            self.dead_initializers,
            self.redundant_operations,
            self.folded_constants,
            self.fused_clamps,
            self.composed_permutes,
            self.fused_involutions,
            self.fused_reductions,
            self.folded_identities,
            self.identity_operations,
        )
    }
}

/// Reserved `Custom` op id marking a conceptual ISP block boundary.
///
/// The marker carries no computation: the runtime skips it, and the optimizer
/// treats it as an opaque barrier that is never removed or reordered. It only
/// delimits submit batches ([`batch_ranges`]) so the `isp.*` block structure
/// stays explicit in the IR without collapsing the blocks into one fused op.
pub const BATCH_BOUNDARY: &str = "softisp.batch_boundary";

fn is_batch_boundary(op: &OperationIr) -> bool {
    matches!(op, OperationIr::Custom(custom) if custom.id == BATCH_BOUNDARY)
}

/// Split an operation list into the batches delimited by [`BATCH_BOUNDARY`]
/// markers.
///
/// Markers are boundaries, not batch members, so an empty batch (two markers
/// in a row, or a leading/trailing marker) is omitted. The ranges index the
/// original slice, in execution order.
pub fn batch_ranges(operations: &[OperationIr]) -> Vec<Range<usize>> {
    let mut batches = Vec::new();
    let mut start = 0;
    for (index, op) in operations.iter().enumerate() {
        if is_batch_boundary(op) {
            if start < index {
                batches.push(start..index);
            }
            start = index + 1;
        }
    }
    if start < operations.len() {
        batches.push(start..operations.len());
    }
    batches
}

/// Optimize one lowered graph in place and report what changed.
///
/// The rewrites run to a fixed point: each successful rewrite removes an
/// operation (or enables the dead-code pass to), so the loop is bounded by the
/// initial operation count.
pub fn optimize_lowered(lowered: &mut LoweredGraph) -> OptimizationStats {
    let mut stats = OptimizationStats {
        before: lowered.graph.operations.len(),
        ..OptimizationStats::default()
    };
    let pinned = pinned_tensors(lowered);
    let mut budget = stats.before + 1;
    loop {
        let mut changed = eliminate_one_identity(lowered, &pinned, &mut stats);
        changed |= eliminate_one_redundant(lowered, &pinned, &mut stats);
        changed |= consolidate_one_clamp(lowered, &pinned, &mut stats);
        changed |= fold_one_constant_reshape(lowered, &pinned, &mut stats);
        changed |= compose_one_permute(lowered, &pinned, &mut stats);
        changed |= fuse_one_involution(lowered, &pinned, &mut stats);
        changed |= fuse_one_reduction(lowered, &pinned, &mut stats);
        changed |= fold_one_identity(lowered, &pinned, &mut stats);

        let (dead, inits) = dead_code_elimination(lowered);
        stats.dead_operations += dead;
        stats.dead_initializers += inits;
        changed |= dead > 0;

        if !changed || budget == 0 {
            break;
        }
        budget -= 1;
    }
    normalize_statuses(&mut lowered.graph.operations, &pinned);
    stats.after = lowered.graph.operations.len();
    stats
}

/// Tensors whose identity a rewrite must preserve: graph outputs and the
/// bindings the runtime extracts after the replay.
fn pinned_tensors(lowered: &LoweredGraph) -> HashSet<TensorId> {
    let mut pinned: HashSet<TensorId> = lowered.graph.outputs.iter().copied().collect();
    pinned.extend(lowered.outputs.iter().map(|binding| binding.tensor.id));
    pinned
}

fn use_count(operations: &[OperationIr], id: TensorId) -> usize {
    operations
        .iter()
        .flat_map(|op| op.inputs())
        .filter(|tensor| tensor.id == id)
        .count()
}

fn producer_index(operations: &[OperationIr], id: TensorId) -> Option<usize> {
    operations
        .iter()
        .position(|op| op.outputs().any(|tensor| tensor.id == id))
}

fn as_reshape(op: &OperationIr) -> Option<&ShapeOpIr> {
    match op {
        OperationIr::BaseFloat(BaseOperationIr::Reshape(reshape))
        | OperationIr::BaseInt(BaseOperationIr::Reshape(reshape))
        | OperationIr::BaseBool(BaseOperationIr::Reshape(reshape)) => Some(reshape),
        _ => None,
    }
}

fn as_cast(op: &OperationIr) -> Option<&CastOpIr> {
    match op {
        OperationIr::BaseFloat(BaseOperationIr::Cast(cast))
        | OperationIr::BaseInt(BaseOperationIr::Cast(cast))
        | OperationIr::BaseBool(BaseOperationIr::Cast(cast)) => Some(cast),
        _ => None,
    }
}

fn as_cat(op: &OperationIr) -> Option<&CatOpIr> {
    match op {
        OperationIr::BaseFloat(BaseOperationIr::Cat(cat))
        | OperationIr::BaseInt(BaseOperationIr::Cat(cat))
        | OperationIr::BaseBool(BaseOperationIr::Cat(cat)) => Some(cat),
        _ => None,
    }
}

/// The output of an earlier, identical view operation (`Reshape`/`Cast` with
/// the same input tensor and the same output shape and dtype), if any.
///
/// Pure view ops are idempotent, so the later one can be aliased onto the
/// earlier result instead of being dispatched again.
fn identical_view_before(operations: &[OperationIr], index: usize) -> Option<TensorIr> {
    let current = &operations[index];
    for earlier in operations[..index].iter().rev() {
        if let (Some(a), Some(b)) = (as_reshape(current), as_reshape(earlier)) {
            if a.input.id == b.input.id && a.out.shape == b.out.shape && a.out.dtype == b.out.dtype
            {
                return Some(b.out.clone());
            }
        }
        if let (Some(a), Some(b)) = (as_cast(current), as_cast(earlier)) {
            if a.input.id == b.input.id && a.out.shape == b.out.shape && a.out.dtype == b.out.dtype
            {
                return Some(b.out.clone());
            }
        }
    }
    None
}

/// Whether every read of `id` belongs to a `Reshape`, i.e. no consumer can
/// observe the tensor's shape metadata.
fn all_uses_are_reshape(operations: &[OperationIr], id: TensorId) -> bool {
    operations.iter().all(|op| {
        let reshape = as_reshape(op).is_some();
        op.inputs().all(|tensor| tensor.id != id || reshape)
    })
}

/// Whether aliasing `from` away is allowed: it must not be an observable
/// boundary tensor and no `Drop` may reference it.
fn can_alias(lowered: &LoweredGraph, from: TensorId, pinned: &HashSet<TensorId>) -> bool {
    if pinned.contains(&from) {
        return false;
    }
    if lowered
        .initializers
        .iter()
        .any(|init| init.tensor.id == from)
    {
        return false;
    }
    !lowered
        .graph
        .operations
        .iter()
        .any(|op| matches!(op, OperationIr::Drop(tensor) if tensor.id == from))
}

/// Remap every use of `from` onto `to` and drop `from`'s producer.
///
/// Tensor statuses are normalized once at the end of the pass
/// ([`normalize_statuses`]): aliasing changes how often each tensor is read,
/// so the old graph's `ReadWrite` markers are no longer the ownership proof.
fn alias(lowered: &mut LoweredGraph, from: TensorId, to: &TensorIr, producer: usize) {
    debug_assert_ne!(from, to.id);
    struct Remap<'a> {
        from: TensorId,
        to: &'a TensorIr,
    }
    impl IrVisitorMut for Remap<'_> {
        fn visit_tensor_mut(&mut self, tensor: &mut TensorIr) {
            if tensor.id == self.from {
                tensor.id = self.to.id;
                tensor.shape = self.to.shape.clone();
                tensor.dtype = self.to.dtype;
            }
        }
    }

    let mut remap = Remap { from, to };
    for op in &mut lowered.graph.operations {
        op.visit_mut(&mut remap);
    }
    lowered.graph.operations.remove(producer);
}

/// Recompute every read's status from the actual read counts.
///
/// Burn IR's ownership contract is: for each tensor, at most one read is
/// `ReadWrite`, and it is the final read in execution order; every other read
/// is `ReadOnly`. Reads are visited in the same order the interpreter evaluates
/// them (`OperationIr::inputs` order within each operation), so the last
/// occurrence gets `ReadWrite` and the handle can be reused in place exactly
/// where it is safe. Graph outputs stay `ReadOnly` (they must survive).
fn normalize_statuses(operations: &mut [OperationIr], pinned: &HashSet<TensorId>) {
    let mut remaining: HashMap<TensorId, usize> = HashMap::new();
    for op in operations.iter() {
        for tensor in op.inputs() {
            *remaining.entry(tensor.id).or_insert(0) += 1;
        }
    }

    struct StatusAssign<'a> {
        remaining: &'a mut HashMap<TensorId, usize>,
        pinned: &'a HashSet<TensorId>,
        input_count: usize,
        seen: usize,
    }
    impl IrVisitorMut for StatusAssign<'_> {
        fn visit_tensor_mut(&mut self, tensor: &mut TensorIr) {
            // `visit_mut` visits inputs first, then outputs: only reads get a
            // status (outputs keep theirs).
            if self.seen >= self.input_count {
                self.seen += 1;
                return;
            }
            if let Some(left) = self.remaining.get_mut(&tensor.id) {
                *left = left.saturating_sub(1);
                tensor.status = if *left == 0 && !self.pinned.contains(&tensor.id) {
                    TensorStatus::ReadWrite
                } else {
                    TensorStatus::ReadOnly
                };
            }
            self.seen += 1;
        }
    }

    for op in operations.iter_mut() {
        let input_count = op.inputs().count();
        let mut assign = StatusAssign {
            remaining: &mut remaining,
            pinned,
            input_count,
            seen: 0,
        };
        op.visit_mut(&mut assign);
    }
}

/// The input tensor when `op` is a provable identity: it returns exactly its
/// input, with the same shape and dtype, so no layout change or rounding can
/// hide in it.
///
/// Recognized forms:
/// - an identity `Reshape` (same shape and dtype);
/// - an identity `Permute` (axes `[0, 1, ...]`);
/// - a `Cat` of a single tensor.
///
/// A same-dtype `Cast` is deliberately excluded: Burn IR tags a comparison
/// output with its operand dtype while the runtime value is boolean, so equal
/// IR dtypes do not prove the cast is a no-op (see the module docs).
fn identity_source(op: &OperationIr) -> Option<TensorIr> {
    if let Some(reshape) = as_reshape(op) {
        if reshape.out.id != reshape.input.id
            && reshape.out.dtype == reshape.input.dtype
            && reshape.out.shape == reshape.input.shape
        {
            return Some(reshape.input.clone());
        }
        return None;
    }
    if let Some(permute) = as_permute(op) {
        if permute.input.id != permute.out.id
            && permute.out.dtype == permute.input.dtype
            && permute.out.shape == permute.input.shape
            && permute.axes.len() == permute.input.shape.rank()
            && permute
                .axes
                .iter()
                .enumerate()
                .all(|(axis, &value)| axis == value)
        {
            return Some(permute.input.clone());
        }
        return None;
    }
    if let Some(cat) = as_cat(op) {
        if let [only] = cat.tensors.as_slice() {
            if only.id != cat.out.id && cat.out.dtype == only.dtype && cat.out.shape == only.shape {
                return Some(only.clone());
            }
        }
    }
    None
}

/// Alias a provable identity operation's output onto its input and drop it.
///
/// The input may have other readers (a tap): the output is remapped wherever it
/// is consumed, and [`normalize_statuses`] restores the ownership contract
/// afterwards from the real read counts.
#[allow(clippy::needless_range_loop)] // the body mutates the graph in place
fn eliminate_one_identity(
    lowered: &mut LoweredGraph,
    pinned: &HashSet<TensorId>,
    stats: &mut OptimizationStats,
) -> bool {
    for index in 0..lowered.graph.operations.len() {
        let Some(source) = identity_source(&lowered.graph.operations[index]) else {
            continue;
        };
        let Some(from) = lowered.graph.operations[index]
            .outputs()
            .next()
            .map(|tensor| tensor.id)
        else {
            continue;
        };
        if !can_alias(lowered, from, pinned) {
            continue;
        }
        let to = TensorIr {
            status: TensorStatus::ReadOnly,
            ..source
        };
        alias(lowered, from, &to, index);
        stats.identity_operations += 1;
        return true;
    }
    false
}

#[allow(clippy::needless_range_loop)] // the body mutates the graph in place
fn eliminate_one_redundant(
    lowered: &mut LoweredGraph,
    pinned: &HashSet<TensorId>,
    stats: &mut OptimizationStats,
) -> bool {
    for index in 0..lowered.graph.operations.len() {
        // Common view elimination: an identical earlier Reshape/Cast already
        // produced this tensor.
        let duplicate = {
            let op = &lowered.graph.operations[index];
            let from = as_reshape(op)
                .map(|reshape| reshape.out.id)
                .or_else(|| as_cast(op).map(|cast| cast.out.id));
            from.and_then(|from| {
                identical_view_before(&lowered.graph.operations, index).map(|to| (from, to))
            })
        };
        if let Some((from, to)) = duplicate {
            if from != to.id && can_alias(lowered, from, pinned) {
                let to = TensorIr {
                    status: TensorStatus::ReadOnly,
                    ..to
                };
                alias(lowered, from, &to, index);
                stats.redundant_operations += 1;
                return true;
            }
        }

        let op = &lowered.graph.operations[index];
        if let Some(reshape) = as_reshape(op) {
            if reshape.input.id == reshape.out.id {
                continue;
            }

            // reshape(reshape(x, s1), s2) == reshape(x, s2): collapse the
            // intermediate when only reshapes can observe its shape.
            let Some(producer) = producer_index(&lowered.graph.operations, reshape.input.id) else {
                continue;
            };
            if producer >= index {
                continue;
            }
            let Some(inner) = as_reshape(&lowered.graph.operations[producer]) else {
                continue;
            };
            if inner.out.id != reshape.input.id || inner.input.id == inner.out.id {
                continue;
            }
            if !can_alias(lowered, inner.out.id, pinned) {
                continue;
            }
            if !all_uses_are_reshape(&lowered.graph.operations, inner.out.id) {
                continue;
            }
            let to = TensorIr {
                status: TensorStatus::ReadOnly,
                ..inner.input.clone()
            };
            let from = inner.out.id;
            alias(lowered, from, &to, producer);
            stats.redundant_operations += 1;
            return true;
        }
    }
    false
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum ClampKind {
    Min,
    Max,
}

struct ClampInfo {
    kind: ClampKind,
    lhs: TensorIr,
    rhs: ScalarIr,
    out: TensorId,
}

fn clamp_info(op: &OperationIr) -> Option<ClampInfo> {
    match op {
        OperationIr::NumericFloat(_, NumericOperationIr::ClampMin(desc))
        | OperationIr::NumericInt(_, NumericOperationIr::ClampMin(desc)) => Some(ClampInfo {
            kind: ClampKind::Min,
            lhs: desc.lhs.clone(),
            rhs: desc.rhs,
            out: desc.out.id,
        }),
        OperationIr::NumericFloat(_, NumericOperationIr::ClampMax(desc))
        | OperationIr::NumericInt(_, NumericOperationIr::ClampMax(desc)) => Some(ClampInfo {
            kind: ClampKind::Max,
            lhs: desc.lhs.clone(),
            rhs: desc.rhs,
            out: desc.out.id,
        }),
        _ => None,
    }
}

fn clamp_mut(op: &mut OperationIr, kind: ClampKind) -> Option<&mut ScalarOpIr> {
    match (op, kind) {
        (OperationIr::NumericFloat(_, NumericOperationIr::ClampMin(desc)), ClampKind::Min)
        | (OperationIr::NumericInt(_, NumericOperationIr::ClampMin(desc)), ClampKind::Min) => {
            Some(desc)
        }
        (OperationIr::NumericFloat(_, NumericOperationIr::ClampMax(desc)), ClampKind::Max)
        | (OperationIr::NumericInt(_, NumericOperationIr::ClampMax(desc)), ClampKind::Max) => {
            Some(desc)
        }
        _ => None,
    }
}

/// The tighter of two clamp bounds, or `None` when the scalars cannot be
/// compared exactly in their own representation.
fn tighter_bound(kind: ClampKind, a: ScalarIr, b: ScalarIr) -> Option<ScalarIr> {
    match (a, b) {
        (ScalarIr::Float(x), ScalarIr::Float(y)) => {
            if x.is_nan() || y.is_nan() {
                return None;
            }
            Some(ScalarIr::Float(match kind {
                ClampKind::Min => x.max(y),
                ClampKind::Max => x.min(y),
            }))
        }
        (ScalarIr::Int(x), ScalarIr::Int(y)) => Some(ScalarIr::Int(match kind {
            ClampKind::Min => x.max(y),
            ClampKind::Max => x.min(y),
        })),
        (ScalarIr::UInt(x), ScalarIr::UInt(y)) => {
            // The interpreter reads an int bound through `i64`, so only
            // values that convert exactly are safe to compare here.
            if x > i64::MAX as u64 || y > i64::MAX as u64 {
                return None;
            }
            Some(ScalarIr::UInt(match kind {
                ClampKind::Min => x.max(y),
                ClampKind::Max => x.min(y),
            }))
        }
        _ => None,
    }
}

#[allow(clippy::needless_range_loop)] // the body mutates the graph in place
fn consolidate_one_clamp(
    lowered: &mut LoweredGraph,
    pinned: &HashSet<TensorId>,
    stats: &mut OptimizationStats,
) -> bool {
    for index in 0..lowered.graph.operations.len() {
        let Some(outer) = clamp_info(&lowered.graph.operations[index]) else {
            continue;
        };
        let Some(producer) = producer_index(&lowered.graph.operations, outer.lhs.id) else {
            continue;
        };
        if producer >= index {
            continue;
        }
        let Some(inner) = clamp_info(&lowered.graph.operations[producer]) else {
            continue;
        };
        if inner.kind != outer.kind || inner.out != outer.lhs.id {
            continue;
        }
        // A pinned intermediate stays in the graph, so fusing would not
        // remove any operation.
        if pinned.contains(&inner.out) || use_count(&lowered.graph.operations, inner.out) != 1 {
            continue;
        }
        let Some(bound) = tighter_bound(inner.kind, inner.rhs, outer.rhs) else {
            continue;
        };
        let lhs = TensorIr {
            status: TensorStatus::ReadOnly,
            ..inner.lhs.clone()
        };
        let kind = outer.kind;
        let Some(desc) = clamp_mut(&mut lowered.graph.operations[index], kind) else {
            continue;
        };
        desc.lhs = lhs;
        desc.rhs = bound;
        stats.fused_clamps += 1;
        return true;
    }
    false
}

/// Fold `Reshape(constant)` when the initializer has no other reader: the
/// element bytes are identical, so only the declared shape of the `Init` (and
/// of the registered initializer) needs to move to the reshape's output shape.
#[allow(clippy::needless_range_loop)] // the body mutates the graph in place
fn fold_one_constant_reshape(
    lowered: &mut LoweredGraph,
    pinned: &HashSet<TensorId>,
    stats: &mut OptimizationStats,
) -> bool {
    for index in 0..lowered.graph.operations.len() {
        let Some(reshape) = as_reshape(&lowered.graph.operations[index]) else {
            continue;
        };
        if reshape.out.dtype != reshape.input.dtype
            || reshape.out.shape == reshape.input.shape
            || reshape.out.id == reshape.input.id
        {
            continue;
        }
        if !can_alias(lowered, reshape.out.id, pinned) || pinned.contains(&reshape.input.id) {
            continue;
        }
        if use_count(&lowered.graph.operations, reshape.input.id) != 1 {
            continue;
        }
        let Some(init_index) = lowered
            .initializers
            .iter()
            .position(|init| init.tensor.id == reshape.input.id)
        else {
            continue;
        };
        let out_shape = reshape.out.shape.clone();
        let from = reshape.out.id;
        let input_id = reshape.input.id;
        let dtype = reshape.input.dtype;

        let init = &mut lowered.initializers[init_index];
        let (bytes, _, data_dtype) = init.data.clone().into_parts();
        init.data = TensorData::from_bytes(bytes, out_shape.clone(), data_dtype);
        init.tensor.shape = out_shape.clone();
        for op in &mut lowered.graph.operations {
            if let OperationIr::Init(init) = op {
                if init.out.id == input_id {
                    init.out.shape = out_shape.clone();
                }
            }
        }

        let to = TensorIr {
            id: input_id,
            shape: out_shape,
            dtype,
            status: TensorStatus::ReadOnly,
        };
        alias(lowered, from, &to, index);
        stats.folded_constants += 1;
        return true;
    }
    false
}

fn as_permute(op: &OperationIr) -> Option<&PermuteOpIr> {
    match op {
        OperationIr::BaseFloat(BaseOperationIr::Permute(permute))
        | OperationIr::BaseInt(BaseOperationIr::Permute(permute))
        | OperationIr::BaseBool(BaseOperationIr::Permute(permute)) => Some(permute),
        _ => None,
    }
}

fn permute_mut(op: &mut OperationIr) -> Option<&mut PermuteOpIr> {
    match op {
        OperationIr::BaseFloat(BaseOperationIr::Permute(permute))
        | OperationIr::BaseInt(BaseOperationIr::Permute(permute))
        | OperationIr::BaseBool(BaseOperationIr::Permute(permute)) => Some(permute),
        _ => None,
    }
}

/// `shape` reordered by `axes`, or `None` when `axes` is not a permutation of
/// the shape's dimensions.
fn permuted_shape(shape: &Shape, axes: &[usize]) -> Option<Shape> {
    if axes.len() != shape.rank() {
        return None;
    }
    let mut seen = vec![false; axes.len()];
    let mut dims = Vec::with_capacity(axes.len());
    for &axis in axes {
        if axis >= axes.len() || seen[axis] {
            return None;
        }
        seen[axis] = true;
        dims.push(shape[axis]);
    }
    Some(Shape::from(dims))
}

/// Compose `Permute(Permute(x, p1), p2)` into `Permute(x, p2 . p1)` when the
/// intermediate is single-use. Data movement only, so the values are
/// unchanged by construction.
#[allow(clippy::needless_range_loop)] // the body mutates the graph in place
fn compose_one_permute(
    lowered: &mut LoweredGraph,
    pinned: &HashSet<TensorId>,
    stats: &mut OptimizationStats,
) -> bool {
    for index in 0..lowered.graph.operations.len() {
        let Some(outer) = as_permute(&lowered.graph.operations[index]) else {
            continue;
        };
        let input_id = outer.input.id;
        let outer_axes = outer.axes.clone();
        let out_shape = outer.out.shape.clone();
        let Some(producer) = producer_index(&lowered.graph.operations, input_id) else {
            continue;
        };
        if producer >= index || pinned.contains(&input_id) {
            continue;
        }
        if use_count(&lowered.graph.operations, input_id) != 1 {
            continue;
        }
        let Some(inner) = as_permute(&lowered.graph.operations[producer]) else {
            continue;
        };
        if inner.out.id != input_id || inner.input.id == input_id {
            continue;
        }
        let inner_axes = inner.axes.clone();
        let inner_input = inner.input.clone();
        // out[k] = outer_in[outer_axes[k]] = x[inner_axes[outer_axes[k]]].
        let Some(composed) = outer_axes
            .iter()
            .map(|&axis| inner_axes.get(axis).copied())
            .collect::<Option<Vec<_>>>()
        else {
            continue;
        };
        // The composed view must still produce the shape the graph expects.
        if permuted_shape(&inner_input.shape, &composed) != Some(out_shape) {
            continue;
        }
        let Some(permute) = permute_mut(&mut lowered.graph.operations[index]) else {
            continue;
        };
        permute.input = TensorIr {
            status: TensorStatus::ReadOnly,
            ..inner_input
        };
        permute.axes = composed;
        stats.composed_permutes += 1;
        return true;
    }
    false
}

#[derive(Clone, Copy, PartialEq, Eq)]
enum UnaryKind {
    Neg,
    Not,
    Abs,
}

fn unary_info(op: &OperationIr) -> Option<(UnaryKind, &UnaryOpIr)> {
    match op {
        OperationIr::NumericFloat(_, NumericOperationIr::Neg(unary))
        | OperationIr::NumericInt(_, NumericOperationIr::Neg(unary)) => {
            Some((UnaryKind::Neg, unary))
        }
        OperationIr::Bool(BoolOperationIr::Not(unary)) => Some((UnaryKind::Not, unary)),
        OperationIr::NumericFloat(_, NumericOperationIr::Abs(unary))
        | OperationIr::NumericInt(_, NumericOperationIr::Abs(unary)) => {
            Some((UnaryKind::Abs, unary))
        }
        _ => None,
    }
}

/// Collapse bit-exact unary pairs: `Neg(Neg(x)) == x`, `Not(Not(x)) == x`,
/// `Abs(Abs(x)) == Abs(x)`.
#[allow(clippy::needless_range_loop)] // the body mutates the graph in place
fn fuse_one_involution(
    lowered: &mut LoweredGraph,
    pinned: &HashSet<TensorId>,
    stats: &mut OptimizationStats,
) -> bool {
    for index in 0..lowered.graph.operations.len() {
        let Some((kind, outer)) = unary_info(&lowered.graph.operations[index]) else {
            continue;
        };
        let input_id = outer.input.id;
        let out_id = outer.out.id;
        let Some(producer) = producer_index(&lowered.graph.operations, input_id) else {
            continue;
        };
        if producer >= index || pinned.contains(&input_id) {
            continue;
        }
        if use_count(&lowered.graph.operations, input_id) != 1 {
            continue;
        }
        let Some((inner_kind, inner)) = unary_info(&lowered.graph.operations[producer]) else {
            continue;
        };
        if inner_kind != kind || inner.out.id != input_id || inner.input.id == input_id {
            continue;
        }
        if !can_alias(lowered, out_id, pinned) {
            continue;
        }
        // Neg/Not are involutions (undo to the input); Abs is idempotent (the
        // inner result already is the answer).
        let target = match kind {
            UnaryKind::Abs => inner.out.clone(),
            UnaryKind::Neg | UnaryKind::Not => inner.input.clone(),
        };
        let to = TensorIr {
            status: TensorStatus::ReadOnly,
            ..target
        };
        alias(lowered, out_id, &to, index);
        stats.fused_involutions += 1;
        return true;
    }
    false
}

fn as_reduce_value(op: &OperationIr) -> Option<&ReduceOpIr> {
    let numeric = match op {
        OperationIr::NumericFloat(_, numeric) | OperationIr::NumericInt(_, numeric) => numeric,
        _ => return None,
    };
    match numeric {
        // MaxAbs is not an identity on a single element (it takes |x|), so it
        // is intentionally absent.
        NumericOperationIr::Mean(reduce)
        | NumericOperationIr::Sum(reduce)
        | NumericOperationIr::Prod(reduce)
        | NumericOperationIr::Max(reduce)
        | NumericOperationIr::Min(reduce) => Some(reduce),
        _ => None,
    }
}

/// A full reduction of a one-element tensor returns that element exactly, so
/// `Reduce(Reduce(x))` collapses to the inner reduction.
#[allow(clippy::needless_range_loop)] // the body mutates the graph in place
fn fuse_one_reduction(
    lowered: &mut LoweredGraph,
    pinned: &HashSet<TensorId>,
    stats: &mut OptimizationStats,
) -> bool {
    for index in 0..lowered.graph.operations.len() {
        let Some(outer) = as_reduce_value(&lowered.graph.operations[index]) else {
            continue;
        };
        let input_id = outer.input.id;
        let out_id = outer.out.id;
        let Some(producer) = producer_index(&lowered.graph.operations, input_id) else {
            continue;
        };
        if producer >= index || pinned.contains(&input_id) {
            continue;
        }
        if use_count(&lowered.graph.operations, input_id) != 1 {
            continue;
        }
        let Some(inner) = as_reduce_value(&lowered.graph.operations[producer]) else {
            continue;
        };
        if inner.out.id != input_id || inner.out.shape.num_elements() != 1 {
            continue;
        }
        if !can_alias(lowered, out_id, pinned) {
            continue;
        }
        let to = TensorIr {
            status: TensorStatus::ReadOnly,
            ..inner.out.clone()
        };
        alias(lowered, out_id, &to, index);
        stats.fused_reductions += 1;
        return true;
    }
    false
}

/// The value of a single-element F32 initializer, if `id` is one.
fn constant_f32(lowered: &LoweredGraph, id: TensorId) -> Option<f32> {
    let init = lowered
        .initializers
        .iter()
        .find(|init| init.tensor.id == id)?;
    if init.tensor.dtype != DType::F32 || init.data.num_elements() != 1 {
        return None;
    }
    init.data
        .as_slice::<f32>()
        .ok()
        .and_then(|values| values.first().copied())
}

fn as_binary_mul(op: &OperationIr) -> Option<&BinaryOpIr> {
    match op {
        OperationIr::NumericFloat(_, NumericOperationIr::Mul(binary))
        | OperationIr::NumericInt(_, NumericOperationIr::Mul(binary)) => Some(binary),
        _ => None,
    }
}

fn as_binary_div(op: &OperationIr) -> Option<&BinaryOpIr> {
    match op {
        OperationIr::NumericFloat(_, NumericOperationIr::Div(binary))
        | OperationIr::NumericInt(_, NumericOperationIr::Div(binary)) => Some(binary),
        _ => None,
    }
}

fn is_exact_one(value: f32) -> bool {
    value.to_bits() == 1.0f32.to_bits()
}

/// Remove element-wise identities with a constant operand: `Mul(x, 1) == x`
/// and `Div(x, 1) == x` (bit-exact: multiplying or dividing by exactly `1.0`
/// returns the operand unchanged).
#[allow(clippy::needless_range_loop)] // the body mutates the graph in place
fn fold_one_identity(
    lowered: &mut LoweredGraph,
    pinned: &HashSet<TensorId>,
    stats: &mut OptimizationStats,
) -> bool {
    for index in 0..lowered.graph.operations.len() {
        let op = &lowered.graph.operations[index];
        let is_div = as_binary_div(op).is_some();
        let Some(binary) = as_binary_mul(op).or_else(|| as_binary_div(op)) else {
            continue;
        };
        let (lhs, rhs, out) = (binary.lhs.clone(), binary.rhs.clone(), binary.out.id);
        // Only the right operand of Div may be the identity divisor.
        let target = if constant_f32(lowered, rhs.id).is_some_and(is_exact_one) {
            lhs
        } else if !is_div && constant_f32(lowered, lhs.id).is_some_and(is_exact_one) {
            rhs
        } else {
            continue;
        };
        if target.id == out || !can_alias(lowered, out, pinned) {
            continue;
        }
        let to = TensorIr {
            status: TensorStatus::ReadOnly,
            ..target
        };
        alias(lowered, out, &to, index);
        stats.folded_identities += 1;
        return true;
    }
    false
}

/// Drop operations whose outputs no longer feed anything, then the
/// initializers (and boundary inputs) of the removed `Init` operations.
fn dead_code_elimination(lowered: &mut LoweredGraph) -> (usize, usize) {
    let operations = std::mem::take(&mut lowered.graph.operations);
    let mut live: HashSet<TensorId> = lowered.graph.outputs.iter().copied().collect();
    live.extend(lowered.outputs.iter().map(|binding| binding.tensor.id));

    let mut keep = vec![false; operations.len()];
    for (index, op) in operations.iter().enumerate().rev() {
        match op {
            OperationIr::Init(init) => keep[index] = live.contains(&init.out.id),
            // A drop is an observable release: keep it and its operand.
            OperationIr::Drop(tensor) => {
                keep[index] = true;
                live.insert(tensor.id);
            }
            // Collectives and custom ops may have effects beyond their
            // outputs; never remove them.
            OperationIr::Distributed(_) | OperationIr::Custom(_) => {
                keep[index] = true;
                for tensor in op.inputs() {
                    live.insert(tensor.id);
                }
            }
            _ => {
                if op.outputs().any(|tensor| live.contains(&tensor.id)) {
                    keep[index] = true;
                    for tensor in op.outputs() {
                        live.insert(tensor.id);
                    }
                    for tensor in op.inputs() {
                        live.insert(tensor.id);
                    }
                }
            }
        }
    }

    let removed = keep.iter().filter(|kept| !**kept).count();
    let mut kept_operations = Vec::with_capacity(operations.len() - removed);
    let mut removed_initials = HashSet::new();
    for (op, kept) in operations.into_iter().zip(keep) {
        if kept {
            kept_operations.push(op);
        } else if let OperationIr::Init(init) = &op {
            removed_initials.insert(init.out.id);
        }
    }
    lowered.graph.operations = kept_operations;

    if !removed_initials.is_empty() {
        lowered
            .initializers
            .retain(|init| !removed_initials.contains(&init.tensor.id));
        lowered
            .graph
            .inputs
            .retain(|id| !removed_initials.contains(id));
    }
    (removed, removed_initials.len())
}
