use burn_backend::{DType, Shape};
use burn_ir::{
    ActivationOperationIr, AvgPool2dOpIr, BaseOperationIr, BinaryOpIr, BoolOperationIr, CastOpIr,
    CatOpIr, Conv2dOpIr, Conv2dOptionsIr, DimOpIr, FloatOperationIr, GatherOpIr, GridSample2dOpIr,
    GridSampleOptionsIr, GridSamplePaddingModeIr, IntOperationIr, InterpolateModeIr,
    InterpolateOpIr, InterpolateOptionsIr, MaskWhereOpIr, MatmulOpIr, MaxPool2dOpIr,
    ModuleOperationIr, NumericOperationIr, OperationIr, PermuteOpIr, ReduceDimOpIr, ScalarIr,
    ScalarOpIr, ShapeOpIr, TensorIr, TensorStatus, UnaryOpIr,
};
use onnx_ir::ir::{ArgType, Argument, TensorDataExt};
use onnx_ir::node::bitshift::Direction;
use onnx_ir::node::gather::GatherConfig;
use onnx_ir::node::padding::PaddingConfig2d;
use onnx_ir::node::reduce::ReduceConfig;
use onnx_ir::node::reshape::ReshapeInput;
use onnx_ir::Node;

use crate::context::{dtype_of, static_shape, LoweringContext};
use crate::LowerError;

impl LoweringContext {
    /// Lower one ONNX node, appending its operations.
    pub(crate) fn lower_node(&mut self, node: &Node) -> Result<(), LowerError> {
        match node {
            Node::Add(n) => self.binary_numeric(
                &n.inputs,
                &n.outputs[0],
                NumericOperationIr::Add,
                NumericOperationIr::AddScalar,
            ),
            Node::Sub(n) => self.binary_numeric(
                &n.inputs,
                &n.outputs[0],
                NumericOperationIr::Sub,
                NumericOperationIr::SubScalar,
            ),
            Node::Mul(n) => self.binary_numeric(
                &n.inputs,
                &n.outputs[0],
                NumericOperationIr::Mul,
                NumericOperationIr::MulScalar,
            ),
            Node::Div(n) => self.binary_numeric(
                &n.inputs,
                &n.outputs[0],
                NumericOperationIr::Div,
                NumericOperationIr::DivScalar,
            ),
            Node::Pow(n) => self.pow(&n.inputs, &n.outputs[0]),
            Node::Neg(n) => self.unary_numeric(&n.inputs, &n.outputs[0], NumericOperationIr::Neg),
            Node::Abs(n) => self.unary_numeric(&n.inputs, &n.outputs[0], NumericOperationIr::Abs),
            Node::Sqrt(n) => self.unary_float(&n.inputs, &n.outputs[0], FloatOperationIr::Sqrt),
            Node::Exp(n) => self.unary_float(&n.inputs, &n.outputs[0], FloatOperationIr::Exp),
            Node::Log(n) => self.unary_float(&n.inputs, &n.outputs[0], FloatOperationIr::Log),
            // ONNX Floor lowers to Burn IR's native floor (the wgpu backend
            // executes it — burn's own display packer relies on it). Needed by
            // the primitive DisplayBlock PackedRgb pack, which floors each
            // channel to an integer byte before the weighted sum; without this
            // arm the composed graph hit UnsupportedOp on the ir-ir path.
            Node::Floor(n) => self.unary_float(&n.inputs, &n.outputs[0], FloatOperationIr::Floor),
            Node::Reciprocal(n) => {
                self.unary_float(&n.inputs, &n.outputs[0], FloatOperationIr::Recip)
            }
            Node::Tanh(n) => self.unary_float(&n.inputs, &n.outputs[0], FloatOperationIr::Tanh),
            Node::Relu(n) => {
                self.unary_activation(&n.inputs, &n.outputs[0], ActivationOperationIr::Relu)
            }
            Node::Sigmoid(n) => {
                self.unary_activation(&n.inputs, &n.outputs[0], ActivationOperationIr::Sigmoid)
            }
            Node::Clip(n) => self.clip(&n.inputs, &n.outputs[0], &n.config),
            Node::Cast(n) => self.cast(&n.inputs, &n.outputs[0]),
            Node::Concat(n) => self.concat(&n.inputs, &n.outputs[0], n.config.axis),
            Node::Reshape(n) => self.reshape(&n.inputs, &n.outputs[0], &n.config),
            Node::Squeeze(n) => self.squeeze(&n.inputs, &n.outputs[0], &n.config.axes),
            Node::Unsqueeze(n) => self.unsqueeze(&n.inputs, &n.outputs[0], &n.config),
            Node::Flatten(n) => self.flatten(&n.inputs, &n.outputs[0], n.config.axis),
            Node::Transpose(n) => self.transpose(&n.inputs, &n.outputs[0], &n.config.perm),
            Node::Greater(n) => self.binary_compare(
                &n.inputs,
                &n.outputs[0],
                NumericOperationIr::Greater,
                NumericOperationIr::GreaterElem,
            ),
            Node::GreaterOrEqual(n) => self.binary_compare(
                &n.inputs,
                &n.outputs[0],
                NumericOperationIr::GreaterEqual,
                NumericOperationIr::GreaterEqualElem,
            ),
            Node::Less(n) => self.binary_compare(
                &n.inputs,
                &n.outputs[0],
                NumericOperationIr::Lower,
                NumericOperationIr::LowerElem,
            ),
            Node::LessOrEqual(n) => self.binary_compare(
                &n.inputs,
                &n.outputs[0],
                NumericOperationIr::LowerEqual,
                NumericOperationIr::LowerEqualElem,
            ),
            Node::Equal(n) => self.binary_base_equal(&n.inputs, &n.outputs[0]),
            Node::And(n) => self.logical_and(&n.inputs, &n.outputs[0]),
            Node::Or(n) => self.binary_bool(&n.inputs, &n.outputs[0], BoolOperationIr::Or),
            Node::Xor(n) => self.binary_bool(&n.inputs, &n.outputs[0], BoolOperationIr::Xor),
            Node::BitwiseAnd(n) => self.binary_int(
                &n.inputs,
                &n.outputs[0],
                IntOperationIr::BitwiseAnd,
                IntOperationIr::BitwiseAndScalar,
            ),
            Node::BitShift(n) => {
                // ONNX `direction` is mandatory ("RIGHT"/"LEFT"); it is parsed into the closed
                // `Direction` enum at graph build, so there is no unknown direction here — the
                // match maps the resolved value to the matching burn int shift variant.
                let (variant, scalar_variant): IntVariantPair = match n.config.direction {
                    Direction::Right => (
                        IntOperationIr::BitwiseRightShift,
                        IntOperationIr::BitwiseRightShiftScalar,
                    ),
                    Direction::Left => (
                        IntOperationIr::BitwiseLeftShift,
                        IntOperationIr::BitwiseLeftShiftScalar,
                    ),
                };
                self.binary_int(&n.inputs, &n.outputs[0], variant, scalar_variant)
            }
            Node::Not(n) => self.unary_bool(&n.inputs, &n.outputs[0]),
            Node::ReduceMean(n) => self.reduce(
                &n.inputs,
                &n.outputs[0],
                &n.config,
                NumericOperationIr::MeanDim,
            ),
            Node::ReduceSum(n) => self.reduce(
                &n.inputs,
                &n.outputs[0],
                &n.config,
                NumericOperationIr::SumDim,
            ),
            Node::ReduceMax(n) => self.reduce(
                &n.inputs,
                &n.outputs[0],
                &n.config,
                NumericOperationIr::MaxDim,
            ),
            Node::ReduceMin(n) => self.reduce(
                &n.inputs,
                &n.outputs[0],
                &n.config,
                NumericOperationIr::MinDim,
            ),
            Node::ReduceProd(n) => self.reduce(
                &n.inputs,
                &n.outputs[0],
                &n.config,
                NumericOperationIr::ProdDim,
            ),
            Node::MatMul(n) => self.matmul(&n.inputs, &n.outputs[0]),
            Node::Max(n) => self.fold_pair(&n.inputs, &n.outputs[0], true),
            Node::Min(n) => self.fold_pair(&n.inputs, &n.outputs[0], false),
            Node::Conv2d(n) => self.conv2d(&n.inputs, &n.outputs[0], &n.config),
            Node::AveragePool2d(n) => self.avg_pool2d(&n.inputs, &n.outputs, &n.config),
            Node::MaxPool2d(n) => self.max_pool2d(&n.inputs, &n.outputs, &n.config),
            Node::Resize(n) => self.resize(&n.inputs, &n.outputs[0], &n.config),
            Node::GridSample(n) => self.grid_sample(&n.inputs, &n.outputs[0], &n.config),
            Node::Softmax(n) => self.softmax(&n.inputs, &n.outputs[0], n.config.axis),
            Node::Size(n) => self.size(&n.inputs, &n.outputs[0]),
            Node::Gather(n) => self.gather(&n.inputs, &n.outputs[0], &n.config),
            Node::Identity(_) | Node::Constant(_) => Ok(()),
            other => Err(LowerError::UnsupportedOp {
                node: other.name().to_string(),
                op: other.node_type().to_string(),
            }),
        }
    }

    fn binary_numeric(
        &mut self,
        inputs: &[Argument],
        output: &Argument,
        variant: fn(BinaryOpIr) -> NumericOperationIr,
        scalar_variant: fn(ScalarOpIr) -> NumericOperationIr,
    ) -> Result<(), LowerError> {
        let lhs = self.peek_arg(inputs, 0)?;
        if let Some(rhs) = self.single_element_scalar(inputs, 1, lhs.shape.rank()) {
            let lhs = self.consume(&lhs);
            let id = self.next_id();
            let op = ScalarOpIr::create(lhs, rhs, || id);
            let dtype = op.out.dtype;
            self.output(output, &op.out);
            self.push_numeric(dtype, scalar_variant(op));
            return Ok(());
        }
        let (lhs, rhs) = self.binary_operands_from(lhs, inputs)?;
        let id = self.next_id();
        let op = BinaryOpIr::create(lhs, rhs, || id);
        let dtype = op.out.dtype;
        self.output(output, &op.out);
        self.push_numeric(dtype, variant(op));
        Ok(())
    }

    /// Element-wise bitwise/shift op on INT tensors: ONNX `BitwiseAnd` and `BitShift`
    /// lower to burn IR's `IntOperationIr`. Mirrors `binary_numeric`, but pushes
    /// `OperationIr::Int(...)` — no separate `DType` tag, unlike `NumericInt`, because
    /// the dtype rides on `BinaryOpIr.out` (inferred from the operands by
    /// `BinaryOpIr::create`). Operands are rank-aligned by `binary_operands`, so an
    /// INT32 scalar mask/shift broadcasts against the packed plane.
    fn binary_int(
        &mut self,
        inputs: &[Argument],
        output: &Argument,
        variant: fn(BinaryOpIr) -> IntOperationIr,
        scalar_variant: fn(ScalarOpIr) -> IntOperationIr,
    ) -> Result<(), LowerError> {
        let lhs = self.peek_arg(inputs, 0)?;
        if let Some(rhs) = self.single_element_scalar(inputs, 1, lhs.shape.rank()) {
            let lhs = self.consume(&lhs);
            let id = self.next_id();
            let op = ScalarOpIr::create(lhs, rhs, || id);
            self.output(output, &op.out);
            self.push(OperationIr::Int(scalar_variant(op)));
            return Ok(());
        }
        let (lhs, rhs) = self.binary_operands_from(lhs, inputs)?;
        let id = self.next_id();
        let op = BinaryOpIr::create(lhs, rhs, || id);
        self.output(output, &op.out);
        self.push(OperationIr::Int(variant(op)));
        Ok(())
    }

    fn pow(&mut self, inputs: &[Argument], output: &Argument) -> Result<(), LowerError> {
        let lhs = self.peek_arg(inputs, 0)?;
        if let Some(rhs) = self.single_element_scalar(inputs, 1, lhs.shape.rank()) {
            let dtype = lhs.dtype;
            let lhs = self.consume(&lhs);
            let id = self.next_id();
            let op = ScalarOpIr::create(lhs, rhs, || id);
            self.output(output, &op.out);
            if dtype.is_float() {
                self.push(OperationIr::Float(dtype, FloatOperationIr::PowfScalar(op)));
            } else {
                self.push_numeric(dtype, NumericOperationIr::PowiScalar(op));
            }
            return Ok(());
        }
        let (lhs, rhs) = self.binary_operands_from(lhs, inputs)?;
        let id = self.next_id();
        let op = BinaryOpIr::create(lhs, rhs, || id);
        let dtype = op.out.dtype;
        self.output(output, &op.out);
        if dtype.is_float() {
            self.push(OperationIr::Float(dtype, FloatOperationIr::Powf(op)));
        } else {
            self.push_numeric(dtype, NumericOperationIr::Powi(op));
        }
        Ok(())
    }

    /// The two operands of an element-wise binary op, left-padded to a common
    /// rank.
    ///
    /// Burn executes lower-rank operands with normal broadcasting, but
    /// `BinaryOpIr::create` infers the output shape with `Shape::broadcast`,
    /// which requires equal ranks. Prefixing unit dimensions keeps both
    /// behaviours identical.
    fn binary_compare(
        &mut self,
        inputs: &[Argument],
        output: &Argument,
        variant: fn(BinaryOpIr) -> NumericOperationIr,
        scalar_variant: fn(ScalarOpIr) -> NumericOperationIr,
    ) -> Result<(), LowerError> {
        let lhs = self.peek_arg(inputs, 0)?;
        if let Some(rhs) = self.single_element_scalar(inputs, 1, lhs.shape.rank()) {
            // The operation is wrapped under the input dtype: the boolean output
            // is carried by `out`, not by the enum's dtype tag.
            let dtype = lhs.dtype;
            let lhs = self.consume(&lhs);
            let id = self.next_id();
            let op = ScalarOpIr::create_comparison(lhs, rhs, dtype, || id);
            self.output(output, &op.out);
            self.push_numeric(dtype, scalar_variant(op));
            return Ok(());
        }
        let (lhs, rhs) = self.binary_operands_from(lhs, inputs)?;
        // The operation is wrapped under the input dtype: the boolean output
        // is carried by `out`, not by the enum's dtype tag.
        let dtype = lhs.dtype;
        let id = self.next_id();
        let op = BinaryOpIr::create(lhs, rhs, || id);
        self.output(output, &op.out);
        self.push_numeric(dtype, variant(op));
        Ok(())
    }

    /// ONNX `And` on bool tensors, or on numeric 0/1 masks where Burn's
    /// generated code multiplies instead.
    fn logical_and(&mut self, inputs: &[Argument], output: &Argument) -> Result<(), LowerError> {
        let (lhs, rhs) = self.binary_operands(inputs)?;
        let dtype = lhs.dtype;
        let id = self.next_id();
        let op = BinaryOpIr::create(lhs, rhs, || id);
        self.output(output, &op.out);
        if dtype.is_bool() {
            self.push(OperationIr::Bool(BoolOperationIr::And(op)));
        } else {
            self.push_numeric(dtype, NumericOperationIr::Mul(op));
        }
        Ok(())
    }

    fn binary_bool(
        &mut self,
        inputs: &[Argument],
        output: &Argument,
        variant: fn(BinaryOpIr) -> BoolOperationIr,
    ) -> Result<(), LowerError> {
        let (lhs, rhs) = self.binary_operands(inputs)?;
        let id = self.next_id();
        let op = BinaryOpIr::create(lhs, rhs, || id);
        self.output(output, &op.out);
        self.push(OperationIr::Bool(variant(op)));
        Ok(())
    }

    fn unary_bool(&mut self, inputs: &[Argument], output: &Argument) -> Result<(), LowerError> {
        let x = self.input("", inputs, 0)?;
        let id = self.next_id();
        let op = UnaryOpIr::create(x, || id);
        self.output(output, &op.out);
        self.push(OperationIr::Bool(BoolOperationIr::Not(op)));
        Ok(())
    }

    fn binary_base_equal(
        &mut self,
        inputs: &[Argument],
        output: &Argument,
    ) -> Result<(), LowerError> {
        let lhs = self.peek_arg(inputs, 0)?;
        if let Some(rhs) = self.single_element_scalar(inputs, 1, lhs.shape.rank()) {
            let dtype = lhs.dtype;
            let lhs = self.consume(&lhs);
            let id = self.next_id();
            let op = ScalarOpIr::create_comparison(lhs, rhs, dtype, || id);
            self.output(output, &op.out);
            self.push_base(dtype, BaseOperationIr::EqualElem(op));
            return Ok(());
        }
        let (lhs, rhs) = self.binary_operands_from(lhs, inputs)?;
        let dtype = lhs.dtype;
        let id = self.next_id();
        let op = BinaryOpIr::create(lhs, rhs, || id);
        self.output(output, &op.out);
        self.push_base(dtype, BaseOperationIr::Equal(op));
        Ok(())
    }

    fn binary_operands(&mut self, inputs: &[Argument]) -> Result<(TensorIr, TensorIr), LowerError> {
        let lhs = self.peek_arg(inputs, 0)?;
        self.binary_operands_from(lhs, inputs)
    }

    /// Rank-align and consume both operands, reusing an already-read `lhs`.
    fn binary_operands_from(
        &mut self,
        lhs: TensorIr,
        inputs: &[Argument],
    ) -> Result<(TensorIr, TensorIr), LowerError> {
        let rhs = self.peek_arg(inputs, 1)?;
        let rank = lhs.shape.rank().max(rhs.shape.rank());
        let lhs = self.align_rank_raw(lhs, rank)?;
        let lhs = self.consume(&lhs);
        let rhs = self.align_rank_raw(rhs, rank)?;
        let rhs = self.consume(&rhs);
        Ok((lhs, rhs))
    }

    /// Value of input `index` when it is a compile-time constant with exactly one
    /// element and a rank no greater than `lhs_rank`.
    ///
    /// A single-element operand broadcasts as the scalar itself, so the
    /// `*Scalar`/`*Elem` Burn IR form is the same IEEE operation on the same
    /// values as the rank-aligned binary op, without the alignment `Reshape`.
    /// The `rank <= lhs_rank` guard keeps the output shape equal to the lhs
    /// shape (a higher-rank rhs would raise the output rank). A single-element
    /// *runtime* tensor cannot become a `ScalarIr` (Burn IR has no
    /// tensor-to-scalar op), so it keeps the full binary path.
    fn single_element_scalar(
        &self,
        inputs: &[Argument],
        index: usize,
        lhs_rank: usize,
    ) -> Option<ScalarIr> {
        if lhs_rank == 0 {
            return None;
        }
        let arg = inputs.get(index)?;
        if arg.is_optional() {
            return None;
        }
        // Cheap shape gate before `value()`, which copies the whole constant
        // payload: a known multi-element operand cannot be a scalar. An
        // unknown static shape falls through to the exact check below.
        let elements = match &arg.ty {
            ArgType::ScalarNative(_) | ArgType::ScalarTensor(_) => Some(1),
            ArgType::Tensor(t) => t.static_shape_known().map(|dims| dims.iter().product()),
            _ => None,
        };
        if matches!(elements, Some(n) if n != 1) {
            return None;
        }
        let data = arg.value()?;
        if data.num_elements() != 1 || data.shape().rank() > lhs_rank {
            return None;
        }
        let dtype = data.dtype();
        if dtype.is_float() {
            Some(ScalarIr::Float(data.scalar_f64().ok()?))
        } else if dtype.is_int() {
            Some(ScalarIr::Int(data.scalar_i64().ok()?))
        } else if dtype.is_uint() {
            Some(ScalarIr::UInt(
                data.try_to_vec_as::<u64>().ok()?.first().copied()?,
            ))
        } else if dtype.is_bool() {
            Some(ScalarIr::Bool(
                data.try_to_vec_as::<bool>().ok()?.first().copied()?,
            ))
        } else {
            None
        }
    }

    /// Left-pad a tensor with unit dimensions, without reading the result yet.
    fn align_rank_raw(&mut self, tensor: TensorIr, rank: usize) -> Result<TensorIr, LowerError> {
        if tensor.shape.rank() == rank {
            return Ok(tensor);
        }
        if tensor.shape.rank() > rank {
            return Err(LowerError::Invalid {
                node: String::new(),
                message: format!("cannot align rank {} to {rank}", tensor.shape.rank()),
            });
        }
        let mut dims = vec![1; rank - tensor.shape.rank()];
        dims.extend(tensor.shape.iter());
        let id = self.next_id();
        let op = ShapeOpIr::reshape(tensor, Shape::from(dims), || id);
        let out = op.out.clone();
        self.push_base(out.dtype, BaseOperationIr::Reshape(op));
        Ok(out)
    }

    fn unary_numeric(
        &mut self,
        inputs: &[Argument],
        output: &Argument,
        variant: fn(UnaryOpIr) -> NumericOperationIr,
    ) -> Result<(), LowerError> {
        let x = self.input("", inputs, 0)?;
        let id = self.next_id();
        let op = UnaryOpIr::create(x, || id);
        let dtype = op.out.dtype;
        self.output(output, &op.out);
        self.push_numeric(dtype, variant(op));
        Ok(())
    }

    fn unary_float(
        &mut self,
        inputs: &[Argument],
        output: &Argument,
        variant: fn(UnaryOpIr) -> FloatOperationIr,
    ) -> Result<(), LowerError> {
        let x = self.input("", inputs, 0)?;
        let id = self.next_id();
        let op = UnaryOpIr::create(x, || id);
        let dtype = op.out.dtype;
        self.output(output, &op.out);
        self.push(OperationIr::Float(dtype, variant(op)));
        Ok(())
    }

    fn unary_activation(
        &mut self,
        inputs: &[Argument],
        output: &Argument,
        variant: fn(UnaryOpIr) -> ActivationOperationIr,
    ) -> Result<(), LowerError> {
        let x = self.input("", inputs, 0)?;
        let id = self.next_id();
        let op = UnaryOpIr::create(x, || id);
        self.output(output, &op.out);
        self.push(OperationIr::Activation(variant(op)));
        Ok(())
    }

    fn clip(
        &mut self,
        inputs: &[Argument],
        output: &Argument,
        config: &onnx_ir::node::clip::ClipConfig,
    ) -> Result<(), LowerError> {
        let mut current = self.peek_arg(inputs, 0)?;
        let rank = current.shape.rank();
        for (value, is_min) in [(&config.min, true), (&config.max, false)] {
            match resolve_bound(inputs, output, value)? {
                None => {}
                Some(Bound::Static(v)) => {
                    let dtype = current.dtype;
                    current = self.clamp_scalar(current, scalar_of(dtype, v), is_min)?;
                }
                Some(Bound::Runtime(arg)) => {
                    let bound = self.peek(arg)?;
                    let bound = self.align_rank_raw(bound, rank)?;
                    // The comparison and the mask each read the bound.
                    self.add_reads(&bound, 2);
                    current = self.clamp_tensor(current, bound, is_min)?;
                }
            }
        }
        self.output(output, &current);
        Ok(())
    }

    /// `x = max(x, bound)` (or `min`) with a tensor bound.
    ///
    /// Burn IR has no tensor-tensor max/min, so it is expressed the way the
    /// ONNX graph means it: replace `x` with `bound` where the comparison
    /// holds. Both operands are read twice (comparison, then mask), and the
    /// mask is the comparison's boolean output.
    fn clamp_tensor(
        &mut self,
        x: TensorIr,
        bound: TensorIr,
        is_min: bool,
    ) -> Result<TensorIr, LowerError> {
        let mask_id = self.next_id();
        let cmp = BinaryOpIr::create(read_only(&x), read_only(&bound), || mask_id);
        let dtype = cmp.lhs.dtype;
        let mask_out = cmp.out.clone();
        self.push_numeric(
            dtype,
            if is_min {
                NumericOperationIr::Lower(cmp)
            } else {
                NumericOperationIr::Greater(cmp)
            },
        );
        let mask = self.consume(&mask_out);

        let id = self.next_id();
        let op = MaskWhereOpIr::create(x, mask, bound, || id);
        let dtype = op.out.dtype;
        let out = op.out.clone();
        self.push_base(dtype, BaseOperationIr::MaskWhere(op));
        Ok(out)
    }

    fn clamp_scalar(
        &mut self,
        x: TensorIr,
        bound: ScalarIr,
        is_min: bool,
    ) -> Result<TensorIr, LowerError> {
        let id = self.next_id();
        let op = ScalarOpIr::create(x, bound, || id);
        let dtype = op.out.dtype;
        let out = op.out.clone();
        self.push_numeric(
            dtype,
            if is_min {
                NumericOperationIr::ClampMin(op)
            } else {
                NumericOperationIr::ClampMax(op)
            },
        );
        Ok(out)
    }

    /// Element-wise max/min of two or more tensors, folded pairwise.
    fn fold_pair(
        &mut self,
        inputs: &[Argument],
        output: &Argument,
        is_max: bool,
    ) -> Result<(), LowerError> {
        let mut acc = self.peek_arg(inputs, 0)?;
        for arg in &inputs[1..] {
            let rhs = self.peek(arg)?;
            let rank = acc.shape.rank().max(rhs.shape.rank());

            let acc_aligned = self.align_rank_raw(acc, rank)?;
            self.add_reads(&acc_aligned, 2);
            let rhs_aligned = self.align_rank_raw(rhs, rank)?;
            self.add_reads(&rhs_aligned, 2);

            let mask_id = self.next_id();
            let cmp =
                BinaryOpIr::create(self.read(&acc_aligned), self.read(&rhs_aligned), || mask_id);
            let dtype = cmp.lhs.dtype;
            let mask_out = cmp.out.clone();
            self.push_numeric(
                dtype,
                if is_max {
                    NumericOperationIr::Lower(cmp)
                } else {
                    NumericOperationIr::Greater(cmp)
                },
            );
            let mask = self.consume(&mask_out);

            let id = self.next_id();
            let op = MaskWhereOpIr::create(
                self.read(&acc_aligned),
                mask,
                self.read(&rhs_aligned),
                || id,
            );
            let dtype = op.out.dtype;
            acc = op.out.clone();
            self.push_base(dtype, BaseOperationIr::MaskWhere(op));
        }
        self.output(output, &acc);
        Ok(())
    }

    fn cast(&mut self, inputs: &[Argument], output: &Argument) -> Result<(), LowerError> {
        let x = self.input("", inputs, 0)?;
        let kind = x.dtype;
        let target = dtype_of(output)?;
        let id = self.next_id();
        let op = CastOpIr::create(x, target, || id);
        self.output(output, &op.out);
        let base = BaseOperationIr::Cast(op);
        self.push_base(kind, base);
        Ok(())
    }

    fn concat(
        &mut self,
        inputs: &[Argument],
        output: &Argument,
        axis: usize,
    ) -> Result<(), LowerError> {
        let mut tensors = Vec::with_capacity(inputs.len());
        for arg in inputs {
            tensors.push(self.tensor(arg)?);
        }
        let id = self.next_id();
        let op = CatOpIr::create(tensors, axis, || id);
        let dtype = op.out.dtype;
        self.output(output, &op.out);
        self.push_base(dtype, BaseOperationIr::Cat(op));
        Ok(())
    }

    fn reshape(
        &mut self,
        inputs: &[Argument],
        output: &Argument,
        config: &onnx_ir::node::reshape::ReshapeConfig,
    ) -> Result<(), LowerError> {
        let x = self.input("", inputs, 0)?;
        let shape = match output.ty.static_shape_known() {
            Some(shape) => Shape::from(shape),
            None => {
                // ONNX's shape inference can leave a reshape output fully dynamic even when
                // the target shape is a static constant. Resolve -1 (and 0, when the output
                // rank matches the input rank) against the concrete input shape.
                let target = match &config.shape {
                    ReshapeInput::Static(shape) => shape.clone(),
                    ReshapeInput::Runtime(_) => {
                        let Some(shape_arg) = inputs.get(1) else {
                            return Err(LowerError::DynamicShape {
                                name: output.name.clone(),
                                ty: format!("{:?}", output.ty),
                            });
                        };
                        match shape_arg.value() {
                            Some(data) =>
                            {
                                #[allow(deprecated)]
                                data.to_vec::<i64>().map_err(|_| LowerError::Invalid {
                                    node: output.name.clone(),
                                    message: "reshape shape is not a static i64 vector".into(),
                                })?
                            }
                            None => {
                                return Err(LowerError::DynamicShape {
                                    name: output.name.clone(),
                                    ty: format!("{:?}", output.ty),
                                });
                            }
                        }
                    }
                };

                let mut dims: Vec<Option<usize>> = Vec::with_capacity(target.len());
                let mut minus_one: Option<usize> = None;
                for (index, &dim) in target.iter().enumerate() {
                    match dim {
                        -1 => {
                            if minus_one.is_some() {
                                return Err(LowerError::Invalid {
                                    node: output.name.clone(),
                                    message: "reshape shape has more than one -1".into(),
                                });
                            }
                            minus_one = Some(index);
                            dims.push(None);
                        }
                        0 => {
                            // allowzero=0 semantics (default): copy input dim. Only safe when
                            // ranks match so the index is unambiguous.
                            if index < x.shape.rank() && target.len() == x.shape.rank() {
                                dims.push(Some(x.shape[index]));
                            } else {
                                return Err(LowerError::Invalid {
                                    node: output.name.clone(),
                                    message: format!(
                                        "reshape shape has 0 at index {index} but input rank {} does not match target rank {}",
                                        x.shape.rank(),
                                        target.len()
                                    ),
                                });
                            }
                        }
                        n if n > 0 => dims.push(Some(n as usize)),
                        n => {
                            return Err(LowerError::Invalid {
                                node: output.name.clone(),
                                message: format!("reshape shape has invalid dimension {n}"),
                            });
                        }
                    }
                }

                if let Some(index) = minus_one {
                    let known_product: usize = dims
                        .iter()
                        .enumerate()
                        .filter(|(i, _)| *i != index)
                        .map(|(_, d)| d.unwrap_or(1))
                        .product();
                    let input_product: usize = x.shape.iter().product();
                    if known_product == 0 || !input_product.is_multiple_of(known_product) {
                        return Err(LowerError::Invalid {
                            node: output.name.clone(),
                            message: format!(
                                "cannot infer reshape -1: input product {input_product} not divisible by known product {known_product}"
                            ),
                        });
                    }
                    dims[index] = Some(input_product / known_product);
                }

                let resolved: Option<Vec<usize>> = dims.into_iter().collect();
                let resolved = resolved.ok_or_else(|| LowerError::DynamicShape {
                    name: output.name.clone(),
                    ty: format!("{:?}", output.ty),
                })?;
                let input_product: usize = x.shape.iter().product();
                let output_product: usize = resolved.iter().product();
                if input_product != output_product {
                    return Err(LowerError::Invalid {
                        node: output.name.clone(),
                        message: format!(
                            "reshape element count mismatch: input {input_product} vs output {output_product}"
                        ),
                    });
                }
                Shape::from(resolved)
            }
        };
        self.reshape_into(x, shape, output)
    }

    /// Squeeze removes size-1 dimensions. When onnx-ir could not infer the
    /// output shape (it reports `[None, …]`), it is computed from the input
    /// tensor, which is concrete by construction.
    fn squeeze(
        &mut self,
        inputs: &[Argument],
        output: &Argument,
        axes: &Option<onnx_ir::node::squeeze::SqueezeInput>,
    ) -> Result<(), LowerError> {
        use onnx_ir::node::squeeze::SqueezeInput;

        let x = self.input("", inputs, 0)?;
        let shape = match output.ty.static_shape_known() {
            Some(shape) => Shape::from(shape),
            None => {
                let rank = x.shape.rank();
                let remove: Vec<usize> = match axes {
                    None => (0..rank).filter(|&axis| x.shape[axis] == 1).collect(),
                    Some(SqueezeInput::Static(axes)) => axes
                        .iter()
                        .map(|&axis| normalize_axis(axis, rank))
                        .collect::<Result<_, _>>()
                        .map_err(|message| LowerError::Invalid {
                            node: output.name.clone(),
                            message,
                        })?,
                    Some(SqueezeInput::Runtime(_)) => {
                        return Err(LowerError::Invalid {
                            node: output.name.clone(),
                            message: "runtime squeeze axes are not supported".into(),
                        })
                    }
                };
                let dims: Vec<usize> = (0..rank)
                    .filter(|axis| !remove.contains(axis))
                    .map(|axis| x.shape[axis])
                    .collect();
                Shape::from(dims)
            }
        };
        self.reshape_into(x, shape, output)
    }

    /// Unsqueeze inserts size-1 dimensions at the given axes.
    fn unsqueeze(
        &mut self,
        inputs: &[Argument],
        output: &Argument,
        config: &onnx_ir::node::unsqueeze::UnsqueezeConfig,
    ) -> Result<(), LowerError> {
        use onnx_ir::node::unsqueeze::UnsqueezeConfig;

        let x = self.input("", inputs, 0)?;
        let shape = match output.ty.static_shape_known() {
            Some(shape) => Shape::from(shape),
            None => {
                let axes = match config {
                    UnsqueezeConfig::Static(axes) => axes,
                    UnsqueezeConfig::Runtime(_) => {
                        return Err(LowerError::Invalid {
                            node: output.name.clone(),
                            message: "runtime unsqueeze axes are not supported".into(),
                        })
                    }
                };
                let out_rank = x.shape.rank() + axes.len();
                let mut dims = x.shape.to_vec();
                let mut insert: Vec<usize> = axes
                    .iter()
                    .map(|&axis| normalize_axis(axis, out_rank))
                    .collect::<Result<_, _>>()
                    .map_err(|message| LowerError::Invalid {
                        node: output.name.clone(),
                        message,
                    })?;
                insert.sort_unstable();
                for axis in insert {
                    dims.insert(axis, 1);
                }
                Shape::from(dims)
            }
        };
        self.reshape_into(x, shape, output)
    }

    fn reshape_into(
        &mut self,
        x: TensorIr,
        shape: Shape,
        output: &Argument,
    ) -> Result<(), LowerError> {
        let id = self.next_id();
        let op = ShapeOpIr::reshape(x, shape, || id);
        let dtype = op.out.dtype;
        self.output(output, &op.out);
        self.push_base(dtype, BaseOperationIr::Reshape(op));
        Ok(())
    }

    fn flatten(
        &mut self,
        inputs: &[Argument],
        output: &Argument,
        axis: usize,
    ) -> Result<(), LowerError> {
        let x = self.input("", inputs, 0)?;
        let shape = match output.ty.static_shape_known() {
            Some(shape) => Shape::from(shape),
            None => {
                // ONNX Flatten output is always rank 2: [prod(dims[..axis]), prod(dims[axis..])].
                if axis > x.shape.rank() {
                    return Err(LowerError::Invalid {
                        node: output.name.clone(),
                        message: format!(
                            "flatten axis {axis} is out of range for rank {}",
                            x.shape.rank()
                        ),
                    });
                }
                let left: usize = x.shape.iter().take(axis).product();
                let right: usize = x.shape.iter().skip(axis).product();
                Shape::from(vec![left, right])
            }
        };
        self.reshape_into(x, shape, output)
    }

    fn transpose(
        &mut self,
        inputs: &[Argument],
        output: &Argument,
        perm: &[i64],
    ) -> Result<(), LowerError> {
        let x = self.input("", inputs, 0)?;
        let rank = x.shape.rank();
        let axes: Vec<usize> = if perm.is_empty() {
            (0..rank).rev().collect()
        } else {
            perm.iter()
                .map(|&axis| normalize_axis(axis, rank))
                .collect::<Result<_, _>>()
                .map_err(|message| LowerError::Invalid {
                    node: output.name.clone(),
                    message,
                })?
        };
        let id = self.next_id();
        let op = PermuteOpIr::create(x, axes, || id);
        let dtype = op.out.dtype;
        self.output(output, &op.out);
        self.push_base(dtype, BaseOperationIr::Permute(op));
        Ok(())
    }

    fn reduce(
        &mut self,
        inputs: &[Argument],
        output: &Argument,
        config: &ReduceConfig,
        variant: fn(ReduceDimOpIr) -> NumericOperationIr,
    ) -> Result<(), LowerError> {
        use onnx_ir::node::reduce::ReduceAxes;

        let x = self.input("", inputs, 0)?;
        let axes = match &config.axes {
            ReduceAxes::Static(axes) => axes.clone(),
            ReduceAxes::Runtime(_) => {
                return Err(LowerError::Invalid {
                    node: output.name.clone(),
                    message: "runtime reduce axes are not supported".into(),
                })
            }
        };
        let axes = if axes.is_empty() {
            (0..x.shape.rank()).collect::<Vec<_>>()
        } else {
            axes
        };
        let input_shape = x.shape.clone();
        let mut current = x;
        let mut last_out = current.clone();
        for &axis in &axes {
            let id = self.next_id();
            let op = ReduceDimOpIr::create(current, axis, 1, || id);
            last_out = op.out.clone();
            let dtype = op.out.dtype;
            self.push_numeric(dtype, variant(op));
            // Each reduction is read once by the next one (or by the reshape).
            current = self.consume(&last_out);
        }
        if config.keepdims {
            self.output(output, &last_out);
        } else {
            let shape = match output.ty.static_shape_known() {
                Some(shape) => Shape::from(shape),
                None => {
                    // onnx-ir can leave a reduce output's shape dynamic even when
                    // the input is fully static (e.g. ReduceMean over the spatial
                    // axes of a frame-sized tensor). Compute the squeezed shape
                    // from the concrete input shape instead of failing.
                    let mut dims: Vec<usize> = input_shape.to_vec();
                    let mut removed = axes.clone();
                    removed.sort_unstable();
                    removed.dedup();
                    for axis in removed.into_iter().rev() {
                        if axis < dims.len() {
                            dims.remove(axis);
                        }
                    }
                    if dims.is_empty() {
                        Shape::new([1])
                    } else {
                        Shape::from(dims)
                    }
                }
            };
            let id = self.next_id();
            let op = ShapeOpIr::reshape(current, shape, || id);
            let dtype = op.out.dtype;
            self.output(output, &op.out);
            self.push_base(dtype, BaseOperationIr::Reshape(op));
        }
        Ok(())
    }

    fn matmul(&mut self, inputs: &[Argument], output: &Argument) -> Result<(), LowerError> {
        let lhs = self.input("", inputs, 0)?;
        let rhs = self.input("", inputs, 1)?;
        let id = self.next_id();
        let op = MatmulOpIr::create(lhs, rhs, || id);
        let dtype = op.out.dtype;
        self.output(output, &op.out);
        self.push(OperationIr::Float(dtype, FloatOperationIr::Matmul(op)));
        Ok(())
    }

    fn conv2d(
        &mut self,
        inputs: &[Argument],
        output: &Argument,
        config: &onnx_ir::node::conv2d::Conv2dConfig,
    ) -> Result<(), LowerError> {
        let x = self.input("", inputs, 0)?;
        let weight = self.input("", inputs, 1)?;
        let bias = self.optional_input(inputs, 2)?;
        let padding =
            symmetric_padding(&config.padding).map_err(|message| LowerError::Invalid {
                node: output.name.clone(),
                message,
            })?;
        let options = Conv2dOptionsIr {
            stride: config.stride,
            padding,
            dilation: config.dilation,
            groups: config.groups,
        };
        let id = self.next_id();
        let op = Conv2dOpIr::create(x, weight, bias, options, || id);
        self.output(output, &op.out);
        self.push(OperationIr::Module(ModuleOperationIr::Conv2d(op)));
        Ok(())
    }

    fn avg_pool2d(
        &mut self,
        inputs: &[Argument],
        outputs: &[Argument],
        config: &onnx_ir::node::avg_pool2d::AvgPool2dConfig,
    ) -> Result<(), LowerError> {
        let output = &outputs[0];
        if outputs.len() > 1 {
            return Err(LowerError::Invalid {
                node: output.name.clone(),
                message: "average pool indices output is not supported".into(),
            });
        }
        if config.dilation != [1, 1] {
            return Err(LowerError::Invalid {
                node: output.name.clone(),
                message: "average pool dilation is not supported".into(),
            });
        }
        let x = self.input("", inputs, 0)?;
        let padding =
            symmetric_padding_2d(&config.padding).map_err(|message| LowerError::Invalid {
                node: output.name.clone(),
                message,
            })?;
        let id = self.next_id();
        let op = AvgPool2dOpIr::create(
            x,
            config.kernel_size,
            config.strides,
            padding,
            config.count_include_pad,
            config.ceil_mode,
            || id,
        );
        self.output(output, &op.out);
        self.push(OperationIr::Module(ModuleOperationIr::AvgPool2d(op)));
        Ok(())
    }

    fn max_pool2d(
        &mut self,
        inputs: &[Argument],
        outputs: &[Argument],
        config: &onnx_ir::node::max_pool2d::MaxPool2dConfig,
    ) -> Result<(), LowerError> {
        let output = &outputs[0];
        if outputs.len() > 1 {
            return Err(LowerError::Invalid {
                node: output.name.clone(),
                message: "max pool indices output is not supported".into(),
            });
        }
        let x = self.input("", inputs, 0)?;
        let padding =
            symmetric_padding_2d(&config.padding).map_err(|message| LowerError::Invalid {
                node: output.name.clone(),
                message,
            })?;
        let id = self.next_id();
        let op = MaxPool2dOpIr::create(
            x,
            config.kernel_size,
            config.strides,
            padding,
            config.dilation,
            config.ceil_mode,
            || id,
        );
        self.output(output, &op.out);
        self.push(OperationIr::Module(ModuleOperationIr::MaxPool2d(op)));
        Ok(())
    }

    fn resize(
        &mut self,
        inputs: &[Argument],
        output: &Argument,
        config: &onnx_ir::node::resize::ResizeConfig,
    ) -> Result<(), LowerError> {
        use onnx_ir::node::resize::{
            CoordinateTransformMode, ResizeMode, ResizeScales, ResizeSizes,
        };

        let x = self.input("", inputs, 0)?;
        // The output extent of an ONNX Resize comes from the `sizes` operand
        // (the explicit output extent), else the `scales` operand times the
        // input extent. onnx-ir 0.22's Resize `infer_types` is `same_as_input`
        // (`node.outputs[0].ty = node.inputs[0].ty`), so the inferred output's
        // static shape is the *input's* shape, not the resized extent — trusting
        // it would turn every real downscale into an identity. Derive the target
        // from the operands; use the inferred shape only as a last resort (a
        // runtime scales/sizes operand, which is not a compile-time constant).
        let input_spatial = output.ty.static_shape_known();
        let (rank, output_size) = match (&config.sizes, &config.scales) {
            (Some(ResizeSizes::Static(sizes)), _) => {
                // onnx-ir 0.22's extract_sizes_input strips the batch+channel
                // dims ("ignore the first two items from sizes because they are
                // the batch and channel dimensions" — onnx-ir-0.22.0/src/node/
                // resize.rs): ResizeSizes::Static holds the spatial [H, W] pair,
                // not the full [N, C, H, W] operand.
                if sizes.len() != 2 {
                    return Err(LowerError::Invalid {
                        node: output.name.clone(),
                        message: format!(
                            "static resize sizes must be the spatial [H, W] pair onnx-ir 0.22 produces; got {} values {:?}",
                            sizes.len(),
                            sizes
                        ),
                    });
                }
                (4usize, [sizes[0], sizes[1]])
            }
            (None, Some(ResizeScales::Static(scales))) => {
                // Scales only: output = floor(scale * input), exactly MNN's
                // Interp shape arithmetic and what `AdaptiveDownscaleBlock::
                // out_dims` declares, so the Burn output matches the tail
                // geometry the chain was built at. The input's spatial extent is
                // the inferred shape (same_as_input => output shape == input
                // shape).
                if scales.len() != 2 {
                    return Err(LowerError::Invalid {
                        node: output.name.clone(),
                        message: format!(
                            "static resize scales must be the spatial [H, W] pair; got {} values {:?}",
                            scales.len(),
                            scales
                        ),
                    });
                }
                match input_spatial {
                    Some(shape) if shape.len() == 4 => {
                        let extent = |scale: f32, dim: usize| -> usize {
                            (scale * dim as f32).floor() as usize
                        };
                        (
                            4usize,
                            [extent(scales[0], shape[2]), extent(scales[1], shape[3])],
                        )
                    }
                    _ => {
                        return Err(LowerError::DynamicShape {
                            name: output.name.clone(),
                            ty: format!("{:?}", output.ty),
                        });
                    }
                }
            }
            // Runtime scales/sizes (or neither): the operand is not a
            // compile-time constant, so fall back to the inferred output shape.
            _ => match input_spatial {
                Some(shape) => {
                    if shape.len() != 4 {
                        return Err(LowerError::Invalid {
                            node: output.name.clone(),
                            message: format!("resize of rank {} is not supported", shape.len()),
                        });
                    }
                    (4usize, [shape[2], shape[3]])
                }
                None => {
                    return Err(LowerError::DynamicShape {
                        name: output.name.clone(),
                        ty: format!("{:?}", output.ty),
                    });
                }
            },
        };
        if rank != 4 {
            return Err(LowerError::Invalid {
                node: output.name.clone(),
                message: format!("resize of rank {rank} is not supported"),
            });
        }
        let mode = match config.mode {
            ResizeMode::Nearest => InterpolateModeIr::Nearest,
            ResizeMode::Linear => InterpolateModeIr::Bilinear,
            ResizeMode::Cubic => InterpolateModeIr::Bicubic,
        };
        let align_corners = matches!(
            config.coordinate_transformation_mode,
            CoordinateTransformMode::AlignCorners
        );
        let options = InterpolateOptionsIr {
            mode,
            align_corners,
        };
        let id = self.next_id();
        let op = InterpolateOpIr::create(x, output_size, options, || id);
        self.output(output, &op.out);
        self.push(OperationIr::Module(ModuleOperationIr::Interpolate(op)));
        Ok(())
    }

    fn gather(
        &mut self,
        inputs: &[Argument],
        output: &Argument,
        config: &GatherConfig,
    ) -> Result<(), LowerError> {
        let data = self.input("", inputs, 0)?;
        let indices = self.input("", inputs, 1)?;
        // `GatherOpIr::create` declares `out.shape = indices.shape` — the 1-D
        // index tensor. An ONNX Gather output has the *rank of the data*: a
        // 1-D index of length K along `axis` replaces that axis with K and
        // keeps the other dims. For the reversed-index flips this pipeline
        // uses, K equals the data's extent, so the output is the data's shape;
        // declare that so downstream shape inference stays correct. The
        // interpreter expands the 1-D indices to rank-D at run time. Read the
        // shapes before `create` moves the operands in.
        let data_dims = data.shape.as_slice().to_vec();
        let k = indices.shape.as_slice().first().copied().unwrap_or(0);
        let id = self.next_id();
        let mut op = GatherOpIr::create(data, config.axis, indices, || id);
        if config.axis < data_dims.len() {
            let mut out_dims = data_dims;
            out_dims[config.axis] = k;
            op.out.shape = Shape::from(out_dims);
        }
        let dtype = op.out.dtype;
        self.output(output, &op.out);
        self.push_base(dtype, BaseOperationIr::Gather(op));
        Ok(())
    }

    fn grid_sample(
        &mut self,
        inputs: &[Argument],
        output: &Argument,
        config: &onnx_ir::node::grid_sample::GridSampleConfig,
    ) -> Result<(), LowerError> {
        use onnx_ir::node::grid_sample::{GridSampleMode, GridSamplePaddingMode};

        let tensor = self.input("", inputs, 0)?;
        let grid = self.input("", inputs, 1)?;
        let mode = match config.mode {
            GridSampleMode::Bilinear => InterpolateModeIr::Bilinear,
            GridSampleMode::Nearest => InterpolateModeIr::Nearest,
            GridSampleMode::Bicubic => InterpolateModeIr::Bicubic,
        };
        let padding_mode = match config.padding_mode {
            GridSamplePaddingMode::Zeros => GridSamplePaddingModeIr::Zeros,
            GridSamplePaddingMode::Border => GridSamplePaddingModeIr::Border,
            GridSamplePaddingMode::Reflection => GridSamplePaddingModeIr::Reflection,
        };
        let options = GridSampleOptionsIr {
            mode,
            padding_mode,
            align_corners: config.align_corners,
        };
        let id = self.next_id();
        let op = GridSample2dOpIr::create(tensor, grid, options, || id);
        let dtype = op.out.dtype;
        self.output(output, &op.out);
        self.push(OperationIr::Float(
            dtype,
            FloatOperationIr::GridSample2d(op),
        ));
        Ok(())
    }

    /// `Size` only needs the shape, so it folds to a constant.
    fn size(&mut self, inputs: &[Argument], output: &Argument) -> Result<(), LowerError> {
        let shape = self.shape_of(&inputs[0])?;
        self.skip_use(&inputs[0])?;
        let count: usize = shape.iter().product();
        self.push_constant(
            &output.name,
            onnx_ir::ir::TensorData::new(vec![count as i64], vec![1]),
        )?;
        Ok(())
    }

    fn softmax(
        &mut self,
        inputs: &[Argument],
        output: &Argument,
        axis: usize,
    ) -> Result<(), LowerError> {
        let x = self.input("", inputs, 0)?;
        let id = self.next_id();
        let op = DimOpIr::create(x, axis, || id);
        self.output(output, &op.out);
        self.push(OperationIr::Activation(ActivationOperationIr::Softmax(op)));
        Ok(())
    }

    fn push_numeric(&mut self, dtype: DType, op: NumericOperationIr) {
        self.push(if dtype.is_float() {
            OperationIr::NumericFloat(dtype, op)
        } else {
            OperationIr::NumericInt(dtype, op)
        });
    }

    fn push_base(&mut self, dtype: DType, op: BaseOperationIr) {
        self.push(if dtype.is_float() {
            OperationIr::BaseFloat(op)
        } else if dtype.is_int() {
            OperationIr::BaseInt(op)
        } else {
            OperationIr::BaseBool(op)
        });
    }
}

fn normalize_axis(axis: i64, rank: usize) -> Result<usize, String> {
    let rank = rank as i64;
    let normalized = if axis < 0 { axis + rank } else { axis };
    if (0..rank).contains(&normalized) {
        Ok(normalized as usize)
    } else {
        Err(format!("axis {axis} is out of range for rank {rank}"))
    }
}

fn symmetric_padding(padding: &PaddingConfig2d) -> Result<[(usize, usize); 2], String> {
    match padding {
        PaddingConfig2d::Valid => Ok([(0, 0); 2]),
        PaddingConfig2d::Explicit(top, left, bottom, right) => {
            Ok([(*top, *bottom), (*left, *right)])
        }
    }
}

fn symmetric_padding_2d(padding: &PaddingConfig2d) -> Result<[usize; 2], String> {
    match padding {
        PaddingConfig2d::Valid => Ok([0, 0]),
        PaddingConfig2d::Explicit(top, left, bottom, right) => {
            if top != bottom || left != right {
                return Err(format!(
                    "asymmetric padding ({top},{left},{bottom},{right}) is not supported"
                ));
            }
            Ok([*top, *left])
        }
    }
}

#[allow(dead_code)]
fn shape_from_arg(arg: &Argument) -> Result<Shape, LowerError> {
    static_shape(arg)
}

#[allow(dead_code)]
fn ensure_tensor(arg: &Argument) -> Result<(), LowerError> {
    match arg.ty {
        ArgType::Tensor(_) => Ok(()),
        ref ty => Err(LowerError::UnsupportedType {
            name: arg.name.clone(),
            ty: format!("{ty:?}"),
        }),
    }
}

/// Static value of a Clip bound, whether it arrives as a config value or as a
/// constant input tensor.
/// The tensor and scalar constructors of one int binary op.
type IntVariantPair = (
    fn(BinaryOpIr) -> IntOperationIr,
    fn(ScalarOpIr) -> IntOperationIr,
);

enum Bound<'a> {
    Static(f64),
    Runtime(&'a Argument),
}

fn resolve_bound<'a>(
    inputs: &'a [Argument],
    output: &Argument,
    value: &'a Option<onnx_ir::node::clip::ClipInput>,
) -> Result<Option<Bound<'a>>, LowerError> {
    use onnx_ir::node::clip::ClipInput;

    match value {
        None => Ok(None),
        Some(ClipInput::Static(v)) => Ok(Some(Bound::Static(*v))),
        Some(ClipInput::Runtime(runtime)) => match inputs.get(runtime.input_index) {
            Some(arg) => match arg.value() {
                Some(data) => Ok(Some(Bound::Static(data.scalar_f64().map_err(|_| {
                    LowerError::Invalid {
                        node: output.name.clone(),
                        message: "clip bound is not a scalar".into(),
                    }
                })?))),
                None => Ok(Some(Bound::Runtime(arg))),
            },
            None => Err(LowerError::MissingInput {
                node: output.name.clone(),
                index: runtime.input_index,
            }),
        },
    }
}

fn scalar_of(dtype: DType, value: f64) -> ScalarIr {
    if dtype.is_float() {
        ScalarIr::Float(value)
    } else if dtype.is_uint() {
        ScalarIr::UInt(value as u64)
    } else {
        ScalarIr::Int(value as i64)
    }
}

/// Same tensor, read-only: for all but the last read of a duplicated value.
fn read_only(tensor: &TensorIr) -> TensorIr {
    TensorIr {
        status: TensorStatus::ReadOnly,
        ..tensor.clone()
    }
}
