use burn_backend::{DType, Shape};
use burn_ir::{
    ActivationOperationIr, AvgPool2dOpIr, BaseOperationIr, BinaryOpIr, CastOpIr, CatOpIr,
    ClampOpIr, Conv2dOpIr, Conv2dOptionsIr, DimOpIr, FloatOperationIr, GridSample2dOpIr,
    GridSampleOptionsIr, GridSamplePaddingModeIr, InterpolateModeIr, InterpolateOpIr,
    InterpolateOptionsIr, MatmulOpIr, MaxPool2dOpIr, ModuleOperationIr, NumericOperationIr,
    OperationIr, PermuteOpIr, ReduceDimOpIr, ScalarIr, ShapeOpIr, UnaryOpIr,
};
use onnx_ir::ir::{ArgType, Argument, TensorDataExt};
use onnx_ir::node::padding::PaddingConfig2d;
use onnx_ir::node::reduce::ReduceConfig;
use onnx_ir::Node;

use crate::context::{dtype_of, static_shape, LoweringContext};
use crate::LowerError;

impl LoweringContext {
    /// Lower one ONNX node, appending its operations.
    pub(crate) fn lower_node(&mut self, node: &Node) -> Result<(), LowerError> {
        match node {
            Node::Add(n) => self.binary_numeric(&n.inputs, &n.outputs[0], NumericOperationIr::Add),
            Node::Sub(n) => self.binary_numeric(&n.inputs, &n.outputs[0], NumericOperationIr::Sub),
            Node::Mul(n) => self.binary_numeric(&n.inputs, &n.outputs[0], NumericOperationIr::Mul),
            Node::Div(n) => self.binary_numeric(&n.inputs, &n.outputs[0], NumericOperationIr::Div),
            Node::Pow(n) => self.pow(&n.inputs, &n.outputs[0]),
            Node::Neg(n) => self.unary_numeric(&n.inputs, &n.outputs[0], NumericOperationIr::Neg),
            Node::Abs(n) => self.unary_numeric(&n.inputs, &n.outputs[0], NumericOperationIr::Abs),
            Node::Sqrt(n) => self.unary_float(&n.inputs, &n.outputs[0], FloatOperationIr::Sqrt),
            Node::Exp(n) => self.unary_float(&n.inputs, &n.outputs[0], FloatOperationIr::Exp),
            Node::Log(n) => self.unary_float(&n.inputs, &n.outputs[0], FloatOperationIr::Log),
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
            Node::Reshape(n) => self.reshape(&n.inputs, &n.outputs[0]),
            Node::Squeeze(n) => self.reshape(&n.inputs, &n.outputs[0]),
            Node::Unsqueeze(n) => self.reshape(&n.inputs, &n.outputs[0]),
            Node::Flatten(n) => self.reshape(&n.inputs, &n.outputs[0]),
            Node::Transpose(n) => self.transpose(&n.inputs, &n.outputs[0], &n.config.perm),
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
            Node::Conv2d(n) => self.conv2d(&n.inputs, &n.outputs[0], &n.config),
            Node::AveragePool2d(n) => self.avg_pool2d(&n.inputs, &n.outputs, &n.config),
            Node::MaxPool2d(n) => self.max_pool2d(&n.inputs, &n.outputs, &n.config),
            Node::Resize(n) => self.resize(&n.inputs, &n.outputs[0], &n.config),
            Node::GridSample(n) => self.grid_sample(&n.inputs, &n.outputs[0], &n.config),
            Node::Softmax(n) => self.softmax(&n.inputs, &n.outputs[0], n.config.axis),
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
    ) -> Result<(), LowerError> {
        let lhs = self.input("", inputs, 0)?;
        let rhs = self.input("", inputs, 1)?;
        let id = self.next_id();
        let op = BinaryOpIr::create(lhs, rhs, || id);
        let dtype = op.out.dtype;
        self.output(output, &op.out);
        self.push_numeric(dtype, variant(op));
        Ok(())
    }

    fn pow(&mut self, inputs: &[Argument], output: &Argument) -> Result<(), LowerError> {
        let lhs = self.input("", inputs, 0)?;
        let rhs = self.input("", inputs, 1)?;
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
        let x = self.input("", inputs, 0)?;
        let dtype = x.dtype;
        let min = clip_bound(inputs, output, &config.min, f64::MIN)?;
        let max = clip_bound(inputs, output, &config.max, f64::MAX)?;
        let (min, max) = if dtype.is_float() {
            (ScalarIr::Float(min), ScalarIr::Float(max))
        } else if dtype.is_uint() {
            (ScalarIr::UInt(min as u64), ScalarIr::UInt(max as u64))
        } else {
            (ScalarIr::Int(min as i64), ScalarIr::Int(max as i64))
        };
        let id = self.next_id();
        let op = ClampOpIr::create(x, min, max, || id);
        let dtype = op.out.dtype;
        self.output(output, &op.out);
        self.push_numeric(dtype, NumericOperationIr::Clamp(op));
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

    fn reshape(&mut self, inputs: &[Argument], output: &Argument) -> Result<(), LowerError> {
        let x = self.input("", inputs, 0)?;
        let shape = static_shape(output)?;
        let id = self.next_id();
        let op = ShapeOpIr::reshape(x, shape, || id);
        let dtype = op.out.dtype;
        self.output(output, &op.out);
        self.push_base(dtype, BaseOperationIr::Reshape(op));
        Ok(())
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
        if axes.len() != 1 {
            return Err(LowerError::Invalid {
                node: output.name.clone(),
                message: format!("reduce over {axes:?} is not supported"),
            });
        }
        let axis = axes[0];
        let id = self.next_id();
        let op = ReduceDimOpIr::create(x, axis, 1, || id);
        let dtype = op.out.dtype;
        let reduced = op.out.clone();
        self.push_numeric(dtype, variant(op));
        if config.keepdims {
            self.output(output, &reduced);
        } else {
            let shape = static_shape(output)?;
            let input = self.consume(&reduced);
            let id = self.next_id();
            let op = ShapeOpIr::reshape(input, shape, || id);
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
        use onnx_ir::node::resize::{CoordinateTransformMode, ResizeMode};

        let x = self.input("", inputs, 0)?;
        let shape = static_shape(output)?;
        if shape.rank() != 4 {
            return Err(LowerError::Invalid {
                node: output.name.clone(),
                message: format!("resize of rank {} is not supported", shape.rank()),
            });
        }
        let output_size = [shape[2], shape[3]];
        let mode = match config.mode {
            ResizeMode::Nearest => InterpolateModeIr::Nearest,
            ResizeMode::Linear => InterpolateModeIr::Bilinear,
            ResizeMode::Cubic => InterpolateModeIr::Bicubic,
        };
        let align_corners = match &config.coordinate_transformation_mode {
            CoordinateTransformMode::AlignCorners => true,
            CoordinateTransformMode::HalfPixel => false,
            other => {
                return Err(LowerError::Invalid {
                    node: output.name.clone(),
                    message: format!("resize coordinate mode {other:?} is not supported"),
                })
            }
        };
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
fn clip_bound(
    inputs: &[Argument],
    output: &Argument,
    value: &Option<onnx_ir::node::clip::ClipInput>,
    fallback: f64,
) -> Result<f64, LowerError> {
    use onnx_ir::node::clip::ClipInput;

    match value {
        None => Ok(fallback),
        Some(ClipInput::Static(v)) => Ok(*v),
        Some(ClipInput::Runtime(runtime)) => match inputs.get(runtime.input_index) {
            Some(arg) => match arg.value() {
                Some(data) => data.scalar_f64().map_err(|_| LowerError::Invalid {
                    node: output.name.clone(),
                    message: "clip bound is not a scalar".into(),
                }),
                None => Err(LowerError::Invalid {
                    node: output.name.clone(),
                    message: "runtime clip bounds are not supported".into(),
                }),
            },
            None => Err(LowerError::MissingInput {
                node: output.name.clone(),
                index: runtime.input_index,
            }),
        },
    }
}
