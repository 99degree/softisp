//! Runtime execution of a lowered ONNX graph on the Burn backend.
//!
//! The pipeline ONNX graph is composed from the block chain at launch, parsed
//! by `onnx-ir`, lowered to `burn-ir` by `onnx-ir-burn-ir`, and interpreted
//! here against the same Burn backend the generated models used. This replaces
//! the build-time generated Rust models with data.

use std::collections::HashMap;

use crate::telemetry;
use burn::prelude::{Bool, Device, Int, Tensor};
use burn::tensor::{DType, TensorData};
#[cfg(feature = "wgpu")]
use burn_dispatch::DispatchDevice;
use burn_ir::{
    ActivationOperationIr, BaseOperationIr, BoolOperationIr, FloatOperationIr, IntOperationIr,
    ModuleOperationIr, NumericOperationIr, OperationIr, TensorId, TensorIr, TensorStatus,
};
use cam_isp::blocks::DisplayBlock;
use cam_isp::contracts::{IspError, IspResult, OutputFormat};
use cam_types::runtime_config::Flag;
use onnx_ir_burn_ir::{lower, optimize_lowered, LoweredGraph};

use super::decode::DisplayOutput;
use super::kind::PipelineKind;
use super::runtime::OutputTensors;
use super::spec::{Inputs, TensorSpec};

/// One tensor held by the interpreter, with rank and kind in the variant.
#[derive(Clone)]
enum Value {
    Float1(Tensor<1>),
    Float2(Tensor<2>),
    Float3(Tensor<3>),
    Float4(Tensor<4>),
    Int1(Tensor<1, Int>),
    Int2(Tensor<2, Int>),
    Int3(Tensor<3, Int>),
    Int4(Tensor<4, Int>),
    Bool1(Tensor<1, Bool>),
    Bool2(Tensor<2, Bool>),
    Bool3(Tensor<3, Bool>),
    Bool4(Tensor<4, Bool>),
}

fn mismatch(what: &str) -> IspError {
    IspError::Config(format!("runtime graph: mismatched {what}"))
}

fn unsupported_rank(rank: usize) -> IspError {
    IspError::Unsupported(format!(
        "runtime graph: rank {rank} is not supported (expected 1..=4)"
    ))
}

/// Re-shape a rank-0 tensor's data to `[1]`.
fn lift_scalar(data: &TensorData) -> IspResult<TensorData> {
    fn slice<E: burn::tensor::Element>(data: &TensorData) -> IspResult<&[E]> {
        data.as_slice::<E>()
            .map_err(|error| IspError::Config(format!("runtime graph: {error}")))
    }
    let shape = burn::tensor::Shape::new([1]);
    let lifted = match data.dtype() {
        DType::F32 => TensorData::new(vec![slice::<f32>(data)?[0]], shape),
        DType::I32 => TensorData::new(vec![slice::<i32>(data)?[0]], shape),
        DType::I64 => TensorData::new(vec![slice::<i64>(data)?[0]], shape),
        DType::U8 => TensorData::new(vec![slice::<u8>(data)?[0]], shape),
        other => {
            return Err(IspError::Unsupported(format!(
                "runtime graph: rank-0 constant of dtype {other:?} is not supported"
            )))
        }
    };
    Ok(lifted)
}

fn unsupported_operation<O: std::fmt::Debug>(group: &str, op: &O) -> IspError {
    IspError::Unsupported(format!(
        "runtime graph: {group} operation {op:?} is not supported"
    ))
}

/// Dispatch over float values only.
macro_rules! float_rank {
    ($value:expr, |$t:ident| $body:expr) => {
        match $value {
            Value::Float1($t) => Value::Float1($body),
            Value::Float2($t) => Value::Float2($body),
            Value::Float3($t) => Value::Float3($body),
            Value::Float4($t) => Value::Float4($body),
            _ => return Err(mismatch("float operand")),
        }
    };
}

/// Dispatch over two numeric values, keeping kind and rank.
macro_rules! numeric_rank {
    ($lhs:expr, $rhs:expr, |$a:ident, $b:ident| $body:expr) => {
        match ($lhs, $rhs) {
            (Value::Float1($a), Value::Float1($b)) => Value::Float1($body),
            (Value::Float2($a), Value::Float2($b)) => Value::Float2($body),
            (Value::Float3($a), Value::Float3($b)) => Value::Float3($body),
            (Value::Float4($a), Value::Float4($b)) => Value::Float4($body),
            (Value::Int1($a), Value::Int1($b)) => Value::Int1($body),
            (Value::Int2($a), Value::Int2($b)) => Value::Int2($body),
            (Value::Int3($a), Value::Int3($b)) => Value::Int3($body),
            (Value::Int4($a), Value::Int4($b)) => Value::Int4($body),
            _ => return Err(mismatch("numeric operands")),
        }
    };
}

/// Dispatch over two bool values.
macro_rules! bool_rank {
    ($lhs:expr, $rhs:expr, |$a:ident, $b:ident| $body:expr) => {
        match ($lhs, $rhs) {
            (Value::Bool1($a), Value::Bool1($b)) => Value::Bool1($body),
            (Value::Bool2($a), Value::Bool2($b)) => Value::Bool2($body),
            (Value::Bool3($a), Value::Bool3($b)) => Value::Bool3($body),
            (Value::Bool4($a), Value::Bool4($b)) => Value::Bool4($body),
            _ => return Err(mismatch("bool operands")),
        }
    };
}

/// Dispatch over one numeric value, keeping kind and rank.
macro_rules! numeric_unary {
    ($value:expr, |$t:ident| $body:expr) => {
        match $value {
            Value::Float1($t) => Value::Float1($body),
            Value::Float2($t) => Value::Float2($body),
            Value::Float3($t) => Value::Float3($body),
            Value::Float4($t) => Value::Float4($body),
            Value::Int1($t) => Value::Int1($body),
            Value::Int2($t) => Value::Int2($body),
            Value::Int3($t) => Value::Int3($body),
            Value::Int4($t) => Value::Int4($body),
            _ => return Err(mismatch("numeric operand")),
        }
    };
}

/// Dispatch over two int values, keeping kind and rank. The bitwise/shift ops
/// exist only on `Tensor<R, Int>` (burn-tensor 0.22 `tensor/api/int.rs`), so
/// the float arms of `numeric_rank!` cannot serve them.
macro_rules! int_rank {
    ($lhs:expr, $rhs:expr, |$a:ident, $b:ident| $body:expr) => {
        match ($lhs, $rhs) {
            (Value::Int1($a), Value::Int1($b)) => Value::Int1($body),
            (Value::Int2($a), Value::Int2($b)) => Value::Int2($body),
            (Value::Int3($a), Value::Int3($b)) => Value::Int3($body),
            (Value::Int4($a), Value::Int4($b)) => Value::Int4($body),
            _ => return Err(mismatch("int operands")),
        }
    };
}

/// Dispatch over two numeric values, producing a bool tensor of the same rank.
macro_rules! compare_rank {
    ($lhs:expr, $rhs:expr, |$a:ident, $b:ident| $body:expr) => {
        match ($lhs, $rhs) {
            (Value::Float1($a), Value::Float1($b)) => Value::Bool1($body),
            (Value::Float2($a), Value::Float2($b)) => Value::Bool2($body),
            (Value::Float3($a), Value::Float3($b)) => Value::Bool3($body),
            (Value::Float4($a), Value::Float4($b)) => Value::Bool4($body),
            (Value::Int1($a), Value::Int1($b)) => Value::Bool1($body),
            (Value::Int2($a), Value::Int2($b)) => Value::Bool2($body),
            (Value::Int3($a), Value::Int3($b)) => Value::Bool3($body),
            (Value::Int4($a), Value::Int4($b)) => Value::Bool4($body),
            _ => return Err(mismatch("comparison operands")),
        }
    };
}

/// Dispatch a numeric scalar op over one value, converting the scalar to the
/// tensor's dtype. Mirrors `numeric_rank!` for the `*Scalar` IR forms.
macro_rules! numeric_scalar_rank {
    ($value:expr, $scalar:expr, |$t:ident, $s:ident| $body:expr) => {
        match $value {
            Value::Float1($t) => {
                let $s: f32 = $scalar.elem();
                Value::Float1($body)
            }
            Value::Float2($t) => {
                let $s: f32 = $scalar.elem();
                Value::Float2($body)
            }
            Value::Float3($t) => {
                let $s: f32 = $scalar.elem();
                Value::Float3($body)
            }
            Value::Float4($t) => {
                let $s: f32 = $scalar.elem();
                Value::Float4($body)
            }
            Value::Int1($t) => {
                let $s: i64 = $scalar.elem();
                Value::Int1($body)
            }
            Value::Int2($t) => {
                let $s: i64 = $scalar.elem();
                Value::Int2($body)
            }
            Value::Int3($t) => {
                let $s: i64 = $scalar.elem();
                Value::Int3($body)
            }
            Value::Int4($t) => {
                let $s: i64 = $scalar.elem();
                Value::Int4($body)
            }
            _ => return Err(mismatch("numeric scalar operand")),
        }
    };
}

/// Dispatch an int-only scalar op (bitwise/shift) over one value.
macro_rules! int_scalar_rank {
    ($value:expr, $scalar:expr, |$t:ident, $s:ident| $body:expr) => {
        match $value {
            Value::Int1($t) => {
                let $s: i64 = $scalar.elem();
                Value::Int1($body)
            }
            Value::Int2($t) => {
                let $s: i64 = $scalar.elem();
                Value::Int2($body)
            }
            Value::Int3($t) => {
                let $s: i64 = $scalar.elem();
                Value::Int3($body)
            }
            Value::Int4($t) => {
                let $s: i64 = $scalar.elem();
                Value::Int4($body)
            }
            _ => return Err(mismatch("int scalar operand")),
        }
    };
}

/// Dispatch a scalar comparison, producing a bool tensor of the same rank.
macro_rules! compare_elem_rank {
    ($value:expr, $scalar:expr, |$t:ident, $s:ident| $body:expr) => {
        match $value {
            Value::Float1($t) => {
                let $s: f32 = $scalar.elem();
                Value::Bool1($body)
            }
            Value::Float2($t) => {
                let $s: f32 = $scalar.elem();
                Value::Bool2($body)
            }
            Value::Float3($t) => {
                let $s: f32 = $scalar.elem();
                Value::Bool3($body)
            }
            Value::Float4($t) => {
                let $s: f32 = $scalar.elem();
                Value::Bool4($body)
            }
            Value::Int1($t) => {
                let $s: i64 = $scalar.elem();
                Value::Bool1($body)
            }
            Value::Int2($t) => {
                let $s: i64 = $scalar.elem();
                Value::Bool2($body)
            }
            Value::Int3($t) => {
                let $s: i64 = $scalar.elem();
                Value::Bool3($body)
            }
            Value::Int4($t) => {
                let $s: i64 = $scalar.elem();
                Value::Bool4($body)
            }
            _ => return Err(mismatch("comparison operand")),
        }
    };
}

/// Dispatch a scalar equality, including bool tensors (`EqualElem` is defined
/// for every kind, unlike the ordered comparisons).
macro_rules! equal_elem_rank {
    ($value:expr, $scalar:expr, |$t:ident, $s:ident| $body:expr) => {
        match $value {
            Value::Float1($t) => {
                let $s: f32 = $scalar.elem();
                Value::Bool1($body)
            }
            Value::Float2($t) => {
                let $s: f32 = $scalar.elem();
                Value::Bool2($body)
            }
            Value::Float3($t) => {
                let $s: f32 = $scalar.elem();
                Value::Bool3($body)
            }
            Value::Float4($t) => {
                let $s: f32 = $scalar.elem();
                Value::Bool4($body)
            }
            Value::Int1($t) => {
                let $s: i64 = $scalar.elem();
                Value::Bool1($body)
            }
            Value::Int2($t) => {
                let $s: i64 = $scalar.elem();
                Value::Bool2($body)
            }
            Value::Int3($t) => {
                let $s: i64 = $scalar.elem();
                Value::Bool3($body)
            }
            Value::Int4($t) => {
                let $s: i64 = $scalar.elem();
                Value::Bool4($body)
            }
            Value::Bool1($t) => {
                let $s: bool = $scalar.elem();
                Value::Bool1($body)
            }
            Value::Bool2($t) => {
                let $s: bool = $scalar.elem();
                Value::Bool2($body)
            }
            Value::Bool3($t) => {
                let $s: bool = $scalar.elem();
                Value::Bool3($body)
            }
            Value::Bool4($t) => {
                let $s: bool = $scalar.elem();
                Value::Bool4($body)
            }
        }
    };
}

/// Reshape any value to a shape of any rank 1..=4.
fn reshape(value: Value, shape: burn::tensor::Shape) -> IspResult<Value> {
    macro_rules! arms {
        ($t:expr, $v1:ident, $v2:ident, $v3:ident, $v4:ident) => {
            // `as_slice` instead of collecting the dims: this runs per reshape
            // op per frame, and the shape already owns its storage.
            match shape.as_slice() {
                [a] => Value::$v1($t.reshape([*a])),
                [a, b] => Value::$v2($t.reshape([*a, *b])),
                [a, b, c] => Value::$v3($t.reshape([*a, *b, *c])),
                [a, b, c, d] => Value::$v4($t.reshape([*a, *b, *c, *d])),
                other => return Err(unsupported_rank(other.len())),
            }
        };
    }
    Ok(match value {
        Value::Float1(t) => arms!(t, Float1, Float2, Float3, Float4),
        Value::Float2(t) => arms!(t, Float1, Float2, Float3, Float4),
        Value::Float3(t) => arms!(t, Float1, Float2, Float3, Float4),
        Value::Float4(t) => arms!(t, Float1, Float2, Float3, Float4),
        Value::Int1(t) => arms!(t, Int1, Int2, Int3, Int4),
        Value::Int2(t) => arms!(t, Int1, Int2, Int3, Int4),
        Value::Int3(t) => arms!(t, Int1, Int2, Int3, Int4),
        Value::Int4(t) => arms!(t, Int1, Int2, Int3, Int4),
        Value::Bool1(t) => arms!(t, Bool1, Bool2, Bool3, Bool4),
        Value::Bool2(t) => arms!(t, Bool1, Bool2, Bool3, Bool4),
        Value::Bool3(t) => arms!(t, Bool1, Bool2, Bool3, Bool4),
        Value::Bool4(t) => arms!(t, Bool1, Bool2, Bool3, Bool4),
    })
}

/// ONNX Gather with 1-D indices — the reversed-index flips `RotateBlock`
/// emits. burn's `gather` has torch semantics: it needs rank-D int indices
/// shaped exactly like the output. The 1-D ONNX index vector (length K) is
/// reshaped to a broadcast shape (1s except `dim` = K), expanded to the output
/// shape (the data's shape with `dim` replaced by K), then gathered. For a
/// flip K equals the data's extent, so the output is the data's own shape.
fn gather_value(data: Value, dim: usize, indices: &Value) -> IspResult<Value> {
    let idx = match indices {
        Value::Int1(t) => t.clone(),
        _ => return Err(mismatch("gather indices must be rank-1 int")),
    };
    let k = idx.shape().as_slice().first().copied().unwrap_or(0);
    macro_rules! arms {
        ($t:expr, $D:literal, $V:ident) => {{
            if dim >= $D {
                return Err(unsupported_rank(dim));
            }
            let mut out_dims = $t.shape().as_slice().to_vec();
            out_dims[dim] = k;
            let mut bcast = [1usize; $D];
            bcast[dim] = k;
            let expanded = idx
                .reshape(bcast)
                .expand(burn::tensor::Shape::from(out_dims));
            Value::$V($t.gather(dim, expanded))
        }};
    }
    Ok(match data {
        Value::Float1(t) => arms!(t, 1, Float1),
        Value::Float2(t) => arms!(t, 2, Float2),
        Value::Float3(t) => arms!(t, 3, Float3),
        Value::Float4(t) => arms!(t, 4, Float4),
        Value::Int1(t) => arms!(t, 1, Int1),
        Value::Int2(t) => arms!(t, 2, Int2),
        Value::Int3(t) => arms!(t, 3, Int3),
        Value::Int4(t) => arms!(t, 4, Int4),
        Value::Bool1(t) => arms!(t, 1, Bool1),
        Value::Bool2(t) => arms!(t, 2, Bool2),
        Value::Bool3(t) => arms!(t, 3, Bool3),
        Value::Bool4(t) => arms!(t, 4, Bool4),
    })
}

/// Dimension permutation (`Transpose` lowered to `PermuteOpIr`). burn's
/// `permute` takes the axes as a fixed `[Dim; D]` array, so the IR's
/// `Vec<usize>` is copied into the rank-matched array per variant.
fn permute_value(value: Value, axes: &[usize]) -> IspResult<Value> {
    macro_rules! arms {
        ($v:expr, $D:literal, $V:ident) => {{
            if axes.len() != $D {
                return Err(mismatch("permute axes rank vs tensor rank"));
            }
            let mut arr = [0usize; $D];
            arr.copy_from_slice(axes);
            Value::$V($v.permute(arr))
        }};
    }
    Ok(match value {
        Value::Float1(t) => arms!(t, 1, Float1),
        Value::Float2(t) => arms!(t, 2, Float2),
        Value::Float3(t) => arms!(t, 3, Float3),
        Value::Float4(t) => arms!(t, 4, Float4),
        Value::Int1(t) => arms!(t, 1, Int1),
        Value::Int2(t) => arms!(t, 2, Int2),
        Value::Int3(t) => arms!(t, 3, Int3),
        Value::Int4(t) => arms!(t, 4, Int4),
        Value::Bool1(t) => arms!(t, 1, Bool1),
        Value::Bool2(t) => arms!(t, 2, Bool2),
        Value::Bool3(t) => arms!(t, 3, Bool3),
        Value::Bool4(t) => arms!(t, 4, Bool4),
    })
}

/// Cast any value to a target dtype, keeping its rank.
fn cast(value: Value, target: DType) -> IspResult<Value> {
    macro_rules! from_float {
        ($t:expr, $f:ident, $i:ident, $b:ident) => {{
            if target.is_float() {
                Value::$f($t.cast(target))
            } else if target.is_int() {
                Value::$i($t.int().cast(target))
            } else {
                Value::$b($t.bool())
            }
        }};
    }
    macro_rules! from_int {
        ($t:expr, $f:ident, $i:ident, $b:ident) => {{
            if target.is_float() {
                Value::$f($t.float().cast(target))
            } else if target.is_int() {
                Value::$i($t.cast(target))
            } else {
                Value::$b($t.bool())
            }
        }};
    }
    macro_rules! from_bool {
        ($t:expr, $f:ident, $i:ident, $b:ident) => {{
            if target.is_float() {
                Value::$f($t.float().cast(target))
            } else if target.is_int() {
                Value::$i($t.int().cast(target))
            } else {
                Value::$b($t)
            }
        }};
    }
    Ok(match value {
        Value::Float1(t) => from_float!(t, Float1, Int1, Bool1),
        Value::Float2(t) => from_float!(t, Float2, Int2, Bool2),
        Value::Float3(t) => from_float!(t, Float3, Int3, Bool3),
        Value::Float4(t) => from_float!(t, Float4, Int4, Bool4),
        Value::Int1(t) => from_int!(t, Float1, Int1, Bool1),
        Value::Int2(t) => from_int!(t, Float2, Int2, Bool2),
        Value::Int3(t) => from_int!(t, Float3, Int3, Bool3),
        Value::Int4(t) => from_int!(t, Float4, Int4, Bool4),
        Value::Bool1(t) => from_bool!(t, Float1, Int1, Bool1),
        Value::Bool2(t) => from_bool!(t, Float2, Int2, Bool2),
        Value::Bool3(t) => from_bool!(t, Float3, Int3, Bool3),
        Value::Bool4(t) => from_bool!(t, Float4, Int4, Bool4),
    })
}

/// Dtype of a held tensor.
fn dtype(value: &Value) -> DType {
    match value {
        Value::Float1(t) => t.dtype(),
        Value::Float2(t) => t.dtype(),
        Value::Float3(t) => t.dtype(),
        Value::Float4(t) => t.dtype(),
        Value::Int1(t) => t.dtype(),
        Value::Int2(t) => t.dtype(),
        Value::Int3(t) => t.dtype(),
        Value::Int4(t) => t.dtype(),
        Value::Bool1(t) => t.dtype(),
        Value::Bool2(t) => t.dtype(),
        Value::Bool3(t) => t.dtype(),
        Value::Bool4(t) => t.dtype(),
    }
}

/// Cast a value to `target` when it is not already that dtype.
fn align_dtype(value: Value, target: DType) -> IspResult<Value> {
    if dtype(&value) == target {
        Ok(value)
    } else {
        cast(value, target)
    }
}

/// The dtype a float computation targets: f16 when the interpreter runs the
/// FP16 wgpu path, otherwise the IR's declared dtype (f32). Integer and bool
/// dtypes are returned unchanged — bitwise/shift ops have no f16 form and
/// comparisons produce a bool regardless.
fn float_target(interpreter_fp16: bool, dtype: DType) -> DType {
    if interpreter_fp16 && dtype.is_float() {
        DType::F16
    } else {
        dtype
    }
}

/// Cast a produced tensor back to f32 when the interpreter runs the FP16
/// path; a no-op otherwise. The caller's contract is f32: the display RGB
/// tensor feeds the AHB pack (f32/u8/i32) and the stats feed the controller.
fn restore_dtype(interpreter_fp16: bool, value: Value) -> IspResult<Value> {
    if restores_to_f32(interpreter_fp16, dtype(&value)) {
        cast(value, DType::F32)
    } else {
        Ok(value)
    }
}

/// Whether [`restore_dtype`] converts `dt` back to f32: only float values under
/// the fp16 interpreter (the output boundary restores them).
fn restores_to_f32(interpreter_fp16: bool, dt: DType) -> bool {
    interpreter_fp16 && dt.is_float()
}

/// The display stage re-expressed as the packed-word output the presenter
/// consumes, or `None` for every other block.
///
/// The runtime graph exports the display block's tensor as the RGB output, so
/// its format decides what decode receives: the packed word needs no CPU
/// conversion, while any other format would have to be unpacked first.
/// Primitive mode keeps it lowerable, and `PackedRgb` without
/// `pack_two_pixels` is the one-word-per-pixel layout the AHB and presenter
/// use. Geometry and the declared row pitch are carried over unchanged.
pub(crate) fn packed_display_block(
    block: &dyn cam_isp::contracts::IspBlock,
) -> Option<DisplayBlock> {
    if block.id() != "display" {
        return None;
    }
    let ((_, _), (out_h, out_w)) = block.declared_extents()?;
    let mut display = DisplayBlock::new(out_w.max(1) as u32)
        .with_output_format(OutputFormat::PackedRgb)
        // Carry the calibrated word pattern over: the replacement stands in
        // for the profile's display block, so dropping it here would silently
        // revert the graph to the default Bgra pack.
        .with_display_pattern(block.display_pattern().unwrap_or_default())
        .with_opset_mode(0)
        .with_concrete_dims(out_h.max(1), out_w.max(1));
    // The upstream edge is wired by the composer from `input_source`; the
    // replacement must read the same tensor as the block it stands in for.
    if let Some(source) = block.input_source() {
        display.input_source = source.to_string();
    }
    if let Some(stride) = block.display_output_stride() {
        display = display.with_output_stride(stride);
    }
    Some(display)
}

/// Largest finite f16 value. A graph input above this rounds to +Inf when
/// narrowed, which would silently corrupt the frame — mirroring cam-mnn's
/// fp16 guard (`cam-rust/cam-mnn/src/engine/session_build.rs`).
const FP16_MAX: f32 = 65504.0;

/// Cast a freshly-built `TensorData` payload to `target` before it is uploaded,
/// so the device payload (and the `upload_bytes` telemetry) uses the narrower
/// dtype. Used to narrow float graph inputs f32 -> f16 at the boundary.
fn cast_data(data: TensorData, target: DType) -> IspResult<TensorData> {
    data.try_cast(target).map_err(|error| {
        IspError::Config(format!(
            "runtime graph: cast input payload to {target:?}: {error}"
        ))
    })
}

fn cat(values: Vec<Value>, dim: usize) -> IspResult<Value> {
    macro_rules! arm {
        ($variant:ident) => {{
            let mut tensors = Vec::with_capacity(values.len());
            for value in values {
                match value {
                    Value::$variant(tensor) => tensors.push(tensor),
                    _ => return Err(mismatch("concat operands")),
                }
            }
            Value::$variant(Tensor::cat(tensors, dim))
        }};
    }
    Ok(match values.first() {
        Some(Value::Float1(_)) => arm!(Float1),
        Some(Value::Float2(_)) => arm!(Float2),
        Some(Value::Float3(_)) => arm!(Float3),
        Some(Value::Float4(_)) => arm!(Float4),
        Some(Value::Int1(_)) => arm!(Int1),
        Some(Value::Int2(_)) => arm!(Int2),
        Some(Value::Int3(_)) => arm!(Int3),
        Some(Value::Int4(_)) => arm!(Int4),
        Some(Value::Bool1(_)) => arm!(Bool1),
        Some(Value::Bool2(_)) => arm!(Bool2),
        Some(Value::Bool3(_)) => arm!(Bool3),
        Some(Value::Bool4(_)) => arm!(Bool4),
        None => return Err(mismatch("empty concat")),
    })
}

fn mask_where(tensor: Value, mask: Value, value: Value) -> IspResult<Value> {
    Ok(match (tensor, mask, value) {
        (Value::Float1(t), Value::Bool1(m), Value::Float1(v)) => Value::Float1(t.mask_where(m, v)),
        (Value::Float2(t), Value::Bool2(m), Value::Float2(v)) => Value::Float2(t.mask_where(m, v)),
        (Value::Float3(t), Value::Bool3(m), Value::Float3(v)) => Value::Float3(t.mask_where(m, v)),
        (Value::Float4(t), Value::Bool4(m), Value::Float4(v)) => Value::Float4(t.mask_where(m, v)),
        (Value::Int1(t), Value::Bool1(m), Value::Int1(v)) => Value::Int1(t.mask_where(m, v)),
        (Value::Int2(t), Value::Bool2(m), Value::Int2(v)) => Value::Int2(t.mask_where(m, v)),
        (Value::Int3(t), Value::Bool3(m), Value::Int3(v)) => Value::Int3(t.mask_where(m, v)),
        (Value::Int4(t), Value::Bool4(m), Value::Int4(v)) => Value::Int4(t.mask_where(m, v)),
        _ => return Err(mismatch("mask_where operands")),
    })
}

/// Build a ranked tensor from raw tensor data.
///
/// Takes the data by value: the per-frame graph inputs are freshly built
/// `TensorData` and moving them into the tensor avoids a second full payload
/// copy (the session's initializers clone at their call site instead).
fn from_data(data: TensorData, device: &Device) -> IspResult<Value> {
    if data.shape().rank() == 0 {
        // Rank-0 constants are ONNX scalars; the interpreter holds them as
        // one-element vectors, matching how scalar graph inputs are lowered.
        return from_data(lift_scalar(&data)?, device);
    }
    let rank = data.shape().rank();
    let value = if data.dtype().is_float() {
        match rank {
            1 => Value::Float1(Tensor::from_data(data, device)),
            2 => Value::Float2(Tensor::from_data(data, device)),
            3 => Value::Float3(Tensor::from_data(data, device)),
            4 => Value::Float4(Tensor::from_data(data, device)),
            _ => return Err(unsupported_rank(rank)),
        }
    } else if data.dtype().is_int() {
        match rank {
            1 => Value::Int1(Tensor::from_data(data, device)),
            2 => Value::Int2(Tensor::from_data(data, device)),
            3 => Value::Int3(Tensor::from_data(data, device)),
            4 => Value::Int4(Tensor::from_data(data, device)),
            _ => return Err(unsupported_rank(rank)),
        }
    } else if data.dtype().is_bool() {
        match rank {
            1 => Value::Bool1(Tensor::from_data(data, device)),
            2 => Value::Bool2(Tensor::from_data(data, device)),
            3 => Value::Bool3(Tensor::from_data(data, device)),
            4 => Value::Bool4(Tensor::from_data(data, device)),
            _ => return Err(unsupported_rank(rank)),
        }
    } else {
        return Err(IspError::Unsupported(format!(
            "runtime graph: dtype {:?} is not supported",
            data.dtype()
        )));
    };
    Ok(value)
}

/// Turn a runtime input spec into tensor data shaped like the ONNX argument.
fn spec_data(spec: &TensorSpec, tensor: &TensorIr) -> IspResult<TensorData> {
    let shape = tensor.shape.clone();
    let count = shape.num_elements();
    let dtype = tensor.dtype;
    if dtype.is_float() {
        let mut values = spec.f32_values.clone();
        if values.is_empty() {
            values.resize(count, 0.0);
        }
        if values.len() != count {
            return Err(IspError::Unsupported(format!(
                "runtime graph: input `{}` has {} values for shape {shape:?}",
                tensor.id,
                values.len()
            )));
        }
        Ok(TensorData::new(values, shape))
    } else if dtype.is_int() {
        let mut values = spec.int_values.clone();
        if values.is_empty() {
            values.resize(count, 0);
        }
        if values.len() != count {
            return Err(IspError::Unsupported(format!(
                "runtime graph: input `{}` has {} values for shape {shape:?}",
                tensor.id,
                values.len()
            )));
        }
        let data = TensorData::new(values, shape);
        Ok(if dtype == DType::I64 {
            data.convert::<i64>()
        } else {
            data.convert::<i32>()
        })
    } else {
        Err(IspError::Unsupported(format!(
            "runtime graph: input dtype {dtype:?} is not supported"
        )))
    }
}

/// Interpreter state: one handle per produced tensor id.
///
/// The session owns the initializer handles and the frame borrows them: they
/// are constant for the graph's lifetime, so cloning the whole map into every
/// frame's interpreter was per-frame work with no semantic effect (a handle
/// clone is not an upload, and the session's reference already keeps the
/// tensor alive for the backend's in-place rules).
///
/// `fp16` is true only on the wgpu backend when the `fp16` feature is on —
/// see `RuntimeSession::from_lowered`. On NdArray (CPU) it is always false, so
/// the reference path runs f32 and is byte-identical to before this feature.
struct Interpreter<'a> {
    initializers: &'a HashMap<TensorId, Value>,
    handles: HashMap<TensorId, Value>,
    /// Narrow float computations to f16. Integer (bitwise/shift) and bool ops
    /// are never narrowed; float outputs are restored to f32 at the boundary.
    fp16: bool,
}

impl<'a> Interpreter<'a> {
    fn new(initializers: &'a HashMap<TensorId, Value>, fp16: bool) -> Self {
        Self {
            initializers,
            handles: HashMap::new(),
            fp16,
        }
    }

    fn insert(&mut self, tensor: &TensorIr, value: Value) {
        self.handles.insert(tensor.id, value);
    }

    /// Read a tensor operand. A last use (`ReadWrite`) takes the handle out so
    /// its memory can be reused, mirroring the backend's ownership rules.
    fn take(&mut self, tensor: &TensorIr) -> IspResult<Value> {
        let value = if tensor.status == TensorStatus::ReadWrite {
            self.handles
                .remove(&tensor.id)
                .or_else(|| self.initializers.get(&tensor.id).cloned())
        } else {
            self.handles
                .get(&tensor.id)
                .or_else(|| self.initializers.get(&tensor.id))
                .cloned()
        };
        value.ok_or_else(|| {
            IspError::Config(format!("runtime graph: no handle for tensor {}", tensor.id))
        })
    }

    fn output(&mut self, tensor: &TensorIr) -> IspResult<Value> {
        self.handles
            .remove(&tensor.id)
            .or_else(|| self.handles.get(&tensor.id).cloned())
            .or_else(|| self.initializers.get(&tensor.id).cloned())
            .ok_or_else(|| {
                IspError::Config(format!(
                    "runtime graph: no output handle for tensor {}",
                    tensor.id
                ))
            })
    }

    fn run(&mut self, op: &OperationIr) -> IspResult<()> {
        match op {
            // Initializer handles are registered before execution.
            OperationIr::Init(_) => Ok(()),
            OperationIr::BaseFloat(op) | OperationIr::BaseInt(op) | OperationIr::BaseBool(op) => {
                self.base(op)
            }
            OperationIr::NumericFloat(_, op) | OperationIr::NumericInt(_, op) => self.numeric(op),
            OperationIr::Int(op) => self.int_op(op),
            OperationIr::Float(_, op) => self.float(op),
            OperationIr::Bool(op) => self.bool_op(op),
            OperationIr::Module(op) => self.module(op),
            OperationIr::Activation(op) => self.activation(op),
            // Conceptual ISP block boundaries carry no computation: they only
            // delimit submit batches for the optimizer (`batch_ranges`).
            OperationIr::Custom(op) if op.id == onnx_ir_burn_ir::BATCH_BOUNDARY => Ok(()),
            other => Err(unsupported_operation("top-level", other)),
        }
    }

    fn base(&mut self, op: &BaseOperationIr) -> IspResult<()> {
        match op {
            BaseOperationIr::Reshape(desc) => {
                let x = self.take(&desc.input)?;
                self.insert(&desc.out, reshape(x, desc.out.shape.clone())?);
            }
            BaseOperationIr::Cat(desc) => {
                let mut values = Vec::with_capacity(desc.tensors.len());
                for tensor in &desc.tensors {
                    values.push(self.take(tensor)?);
                }
                self.insert(&desc.out, cat(values, desc.dim)?);
            }
            BaseOperationIr::Cast(desc) => {
                let x = self.take(&desc.input)?;
                // In FP16 mode an explicit cast to a float type lands in f16 so
                // the whole chain stays narrow; non-float targets are unchanged.
                self.insert(&desc.out, cast(x, float_target(self.fp16, desc.out.dtype))?);
            }
            BaseOperationIr::MaskWhere(desc) => {
                let tensor = self.take(&desc.tensor)?;
                let mask = self.take(&desc.mask)?;
                let value = self.take(&desc.value)?;
                self.insert(&desc.out, mask_where(tensor, mask, value)?);
            }
            BaseOperationIr::Equal(desc) => {
                let lhs = self.take(&desc.lhs)?;
                let rhs = align_dtype(self.take(&desc.rhs)?, dtype(&lhs))?;
                let value = compare_rank!(lhs, rhs, |a, b| a.equal(b));
                self.insert(&desc.out, value);
            }
            BaseOperationIr::NotEqual(desc) => {
                let lhs = self.take(&desc.lhs)?;
                let rhs = align_dtype(self.take(&desc.rhs)?, dtype(&lhs))?;
                let value = compare_rank!(lhs, rhs, |a, b| a.not_equal(b));
                self.insert(&desc.out, value);
            }
            BaseOperationIr::EqualElem(desc) => {
                let lhs = self.take(&desc.lhs)?;
                let value = equal_elem_rank!(lhs, desc.rhs, |a, s| a.equal_elem(s));
                self.insert(&desc.out, value);
            }
            BaseOperationIr::Gather(desc) => {
                let data = self.take(&desc.tensor)?;
                let indices = self.take(&desc.indices)?;
                let out = gather_value(data, desc.dim, &indices)?;
                self.insert(&desc.out, out);
            }
            BaseOperationIr::Permute(desc) => {
                let x = self.take(&desc.input)?;
                let out = permute_value(x, &desc.axes)?;
                self.insert(&desc.out, out);
            }
            other => return Err(unsupported_operation("base", other)),
        }
        Ok(())
    }

    /// Execute the gpu_split head's integer ops (the lowered `BitwiseAnd` /
    /// `BitShift` nodes). burn-tensor 0.22 exposes these on `Tensor<R, Int>`
    /// with `other: Self` — the IR operands are rank-aligned by the lowerer,
    /// so the pairs below are same-rank by construction.
    fn int_op(&mut self, op: &IntOperationIr) -> IspResult<()> {
        match op {
            IntOperationIr::BitwiseAnd(desc) => {
                let lhs = self.take(&desc.lhs)?;
                let rhs = self.take(&desc.rhs)?;
                let value = int_rank!(lhs, rhs, |a, b| a.bitwise_and(b));
                self.insert(&desc.out, value);
            }
            IntOperationIr::BitwiseRightShift(desc) => {
                let lhs = self.take(&desc.lhs)?;
                let rhs = self.take(&desc.rhs)?;
                let value = int_rank!(lhs, rhs, |a, b| a.bitwise_right_shift(b));
                self.insert(&desc.out, value);
            }
            IntOperationIr::BitwiseLeftShift(desc) => {
                let lhs = self.take(&desc.lhs)?;
                let rhs = self.take(&desc.rhs)?;
                let value = int_rank!(lhs, rhs, |a, b| a.bitwise_left_shift(b));
                self.insert(&desc.out, value);
            }
            IntOperationIr::BitwiseAndScalar(desc) => {
                let lhs = self.take(&desc.lhs)?;
                let value = int_scalar_rank!(lhs, desc.rhs, |a, s| a.bitwise_and_scalar(s));
                self.insert(&desc.out, value);
            }
            IntOperationIr::BitwiseLeftShiftScalar(desc) => {
                let lhs = self.take(&desc.lhs)?;
                let value = int_scalar_rank!(lhs, desc.rhs, |a, s| a.bitwise_left_shift_scalar(s));
                self.insert(&desc.out, value);
            }
            IntOperationIr::BitwiseRightShiftScalar(desc) => {
                let lhs = self.take(&desc.lhs)?;
                let value = int_scalar_rank!(lhs, desc.rhs, |a, s| a.bitwise_right_shift_scalar(s));
                self.insert(&desc.out, value);
            }
            other => return Err(unsupported_operation("int", other)),
        }
        Ok(())
    }

    fn numeric(&mut self, op: &NumericOperationIr) -> IspResult<()> {
        match op {
            NumericOperationIr::Add(desc) => {
                let lhs = align_dtype(
                    self.take(&desc.lhs)?,
                    float_target(self.fp16, desc.out.dtype),
                )?;
                let rhs = align_dtype(
                    self.take(&desc.rhs)?,
                    float_target(self.fp16, desc.out.dtype),
                )?;
                let value = numeric_rank!(lhs, rhs, |a, b| a.add(b));
                self.insert(&desc.out, value);
            }
            NumericOperationIr::Sub(desc) => {
                let lhs = align_dtype(
                    self.take(&desc.lhs)?,
                    float_target(self.fp16, desc.out.dtype),
                )?;
                let rhs = align_dtype(
                    self.take(&desc.rhs)?,
                    float_target(self.fp16, desc.out.dtype),
                )?;
                let value = numeric_rank!(lhs, rhs, |a, b| a.sub(b));
                self.insert(&desc.out, value);
            }
            NumericOperationIr::Mul(desc) => {
                let lhs = align_dtype(
                    self.take(&desc.lhs)?,
                    float_target(self.fp16, desc.out.dtype),
                )?;
                let rhs = align_dtype(
                    self.take(&desc.rhs)?,
                    float_target(self.fp16, desc.out.dtype),
                )?;
                let value = numeric_rank!(lhs, rhs, |a, b| a.mul(b));
                self.insert(&desc.out, value);
            }
            NumericOperationIr::Div(desc) => {
                let lhs = align_dtype(
                    self.take(&desc.lhs)?,
                    float_target(self.fp16, desc.out.dtype),
                )?;
                let rhs = align_dtype(
                    self.take(&desc.rhs)?,
                    float_target(self.fp16, desc.out.dtype),
                )?;
                let value = numeric_rank!(lhs, rhs, |a, b| a.div(b));
                self.insert(&desc.out, value);
            }
            NumericOperationIr::Neg(desc) => {
                let x = self.take(&desc.input)?;
                let value = numeric_unary!(x, |t| t.neg());
                self.insert(&desc.out, value);
            }
            NumericOperationIr::Abs(desc) => {
                let x = self.take(&desc.input)?;
                let value = numeric_unary!(x, |t| t.abs());
                self.insert(&desc.out, value);
            }
            NumericOperationIr::MeanDim(desc) => {
                let axis = desc.axis;
                let x = self.take(&desc.input)?;
                let value = numeric_unary!(x, |t| t.mean_dim(axis));
                self.insert(&desc.out, value);
            }
            NumericOperationIr::SumDim(desc) => {
                let axis = desc.axis;
                let x = self.take(&desc.input)?;
                let value = numeric_unary!(x, |t| t.sum_dim(axis));
                self.insert(&desc.out, value);
            }
            NumericOperationIr::MaxDim(desc) => {
                let axis = desc.axis;
                let x = self.take(&desc.input)?;
                let value = numeric_unary!(x, |t| t.max_dim(axis));
                self.insert(&desc.out, value);
            }
            NumericOperationIr::MinDim(desc) => {
                let axis = desc.axis;
                let x = self.take(&desc.input)?;
                let value = numeric_unary!(x, |t| t.min_dim(axis));
                self.insert(&desc.out, value);
            }
            NumericOperationIr::ProdDim(desc) => {
                let axis = desc.axis;
                let x = self.take(&desc.input)?;
                let value = numeric_unary!(x, |t| t.prod_dim(axis));
                self.insert(&desc.out, value);
            }
            NumericOperationIr::ClampMin(desc) => {
                let x = self.take(&desc.lhs)?;
                let scalar: burn::tensor::Scalar = desc.rhs.into();
                let value = if desc.lhs.dtype.is_float() {
                    let bound: f32 = scalar.elem();
                    numeric_unary!(x, |t| t.clamp_min(bound))
                } else {
                    let bound: i64 = scalar.elem();
                    numeric_unary!(x, |t| t.clamp_min(bound))
                };
                self.insert(&desc.out, value);
            }
            NumericOperationIr::ClampMax(desc) => {
                let x = self.take(&desc.lhs)?;
                let scalar: burn::tensor::Scalar = desc.rhs.into();
                let value = if desc.lhs.dtype.is_float() {
                    let bound: f32 = scalar.elem();
                    numeric_unary!(x, |t| t.clamp_max(bound))
                } else {
                    let bound: i64 = scalar.elem();
                    numeric_unary!(x, |t| t.clamp_max(bound))
                };
                self.insert(&desc.out, value);
            }
            NumericOperationIr::Greater(desc) => {
                let lhs = self.take(&desc.lhs)?;
                let rhs = align_dtype(self.take(&desc.rhs)?, dtype(&lhs))?;
                let value = compare_rank!(lhs, rhs, |a, b| a.greater(b));
                self.insert(&desc.out, value);
            }
            NumericOperationIr::GreaterEqual(desc) => {
                let lhs = self.take(&desc.lhs)?;
                let rhs = align_dtype(self.take(&desc.rhs)?, dtype(&lhs))?;
                let value = compare_rank!(lhs, rhs, |a, b| a.greater_equal(b));
                self.insert(&desc.out, value);
            }
            NumericOperationIr::Lower(desc) => {
                let lhs = self.take(&desc.lhs)?;
                let rhs = align_dtype(self.take(&desc.rhs)?, dtype(&lhs))?;
                let value = compare_rank!(lhs, rhs, |a, b| a.lower(b));
                self.insert(&desc.out, value);
            }
            NumericOperationIr::LowerEqual(desc) => {
                let lhs = self.take(&desc.lhs)?;
                let rhs = align_dtype(self.take(&desc.rhs)?, dtype(&lhs))?;
                let value = compare_rank!(lhs, rhs, |a, b| a.lower_equal(b));
                self.insert(&desc.out, value);
            }
            NumericOperationIr::AddScalar(desc) => {
                let lhs = align_dtype(
                    self.take(&desc.lhs)?,
                    float_target(self.fp16, desc.out.dtype),
                )?;
                let value = numeric_scalar_rank!(lhs, desc.rhs, |a, s| a.add_scalar(s));
                self.insert(&desc.out, value);
            }
            NumericOperationIr::SubScalar(desc) => {
                let lhs = align_dtype(
                    self.take(&desc.lhs)?,
                    float_target(self.fp16, desc.out.dtype),
                )?;
                let value = numeric_scalar_rank!(lhs, desc.rhs, |a, s| a.sub_scalar(s));
                self.insert(&desc.out, value);
            }
            NumericOperationIr::MulScalar(desc) => {
                let lhs = align_dtype(
                    self.take(&desc.lhs)?,
                    float_target(self.fp16, desc.out.dtype),
                )?;
                let value = numeric_scalar_rank!(lhs, desc.rhs, |a, s| a.mul_scalar(s));
                self.insert(&desc.out, value);
            }
            NumericOperationIr::DivScalar(desc) => {
                let lhs = align_dtype(
                    self.take(&desc.lhs)?,
                    float_target(self.fp16, desc.out.dtype),
                )?;
                let value = numeric_scalar_rank!(lhs, desc.rhs, |a, s| a.div_scalar(s));
                self.insert(&desc.out, value);
            }
            NumericOperationIr::GreaterElem(desc) => {
                let lhs = self.take(&desc.lhs)?;
                let value = compare_elem_rank!(lhs, desc.rhs, |a, s| a.greater_elem(s));
                self.insert(&desc.out, value);
            }
            NumericOperationIr::GreaterEqualElem(desc) => {
                let lhs = self.take(&desc.lhs)?;
                let value = compare_elem_rank!(lhs, desc.rhs, |a, s| a.greater_equal_elem(s));
                self.insert(&desc.out, value);
            }
            NumericOperationIr::LowerElem(desc) => {
                let lhs = self.take(&desc.lhs)?;
                let value = compare_elem_rank!(lhs, desc.rhs, |a, s| a.lower_elem(s));
                self.insert(&desc.out, value);
            }
            NumericOperationIr::LowerEqualElem(desc) => {
                let lhs = self.take(&desc.lhs)?;
                let value = compare_elem_rank!(lhs, desc.rhs, |a, s| a.lower_equal_elem(s));
                self.insert(&desc.out, value);
            }
            other => return Err(unsupported_operation("numeric", other)),
        }
        Ok(())
    }

    fn float(&mut self, op: &FloatOperationIr) -> IspResult<()> {
        match op {
            FloatOperationIr::Exp(desc) => {
                let x = self.take(&desc.input)?;
                self.insert(&desc.out, float_rank!(x, |t| t.exp()));
            }
            FloatOperationIr::Log(desc) => {
                let x = self.take(&desc.input)?;
                self.insert(&desc.out, float_rank!(x, |t| t.log()));
            }
            FloatOperationIr::Sqrt(desc) => {
                let x = self.take(&desc.input)?;
                self.insert(&desc.out, float_rank!(x, |t| t.sqrt()));
            }
            FloatOperationIr::Recip(desc) => {
                let x = self.take(&desc.input)?;
                self.insert(&desc.out, float_rank!(x, |t| t.recip()));
            }
            // `Floor` quantizes each display channel to an integer byte before
            // the packed-word weighted sum (DisplayBlock PackedRgb:
            // Mul(255) -> Floor -> Clip -> Mul(weights) -> ReduceSum -> Cast).
            // The runtime graph now keeps that pack chain as the display output
            // (int32 word), so the interpreter must execute it.
            FloatOperationIr::Floor(desc) => {
                let x = self.take(&desc.input)?;
                self.insert(&desc.out, float_rank!(x, |t| t.floor()));
            }
            FloatOperationIr::Tanh(desc) => {
                let x = self.take(&desc.input)?;
                self.insert(&desc.out, float_rank!(x, |t| t.tanh()));
            }
            FloatOperationIr::Powf(desc) => {
                let lhs = self.take(&desc.lhs)?;
                let rhs = self.take(&desc.rhs)?;
                let value = match (lhs, rhs) {
                    (Value::Float1(a), Value::Float1(b)) => Value::Float1(a.powf(b)),
                    (Value::Float2(a), Value::Float2(b)) => Value::Float2(a.powf(b)),
                    (Value::Float3(a), Value::Float3(b)) => Value::Float3(a.powf(b)),
                    (Value::Float4(a), Value::Float4(b)) => Value::Float4(a.powf(b)),
                    _ => return Err(mismatch("powf operands")),
                };
                self.insert(&desc.out, value);
            }
            FloatOperationIr::PowfScalar(desc) => {
                let x = self.take(&desc.lhs)?;
                let exponent: f32 = desc.rhs.elem();
                let value = float_rank!(x, |t| t.powf_scalar(exponent));
                self.insert(&desc.out, value);
            }
            FloatOperationIr::Matmul(desc) => {
                let lhs = self.take(&desc.lhs)?;
                let rhs = self.take(&desc.rhs)?;
                let value = numeric_rank!(lhs, rhs, |a, b| a.matmul(b));
                self.insert(&desc.out, value);
            }
            other => return Err(unsupported_operation("float", other)),
        }
        Ok(())
    }

    fn bool_op(&mut self, op: &BoolOperationIr) -> IspResult<()> {
        match op {
            BoolOperationIr::And(desc) => {
                let lhs = self.take(&desc.lhs)?;
                let rhs = self.take(&desc.rhs)?;
                let value = bool_rank!(lhs, rhs, |a, b| a.bool_and(b));
                self.insert(&desc.out, value);
            }
            BoolOperationIr::Or(desc) => {
                let lhs = self.take(&desc.lhs)?;
                let rhs = self.take(&desc.rhs)?;
                let value = bool_rank!(lhs, rhs, |a, b| a.bool_or(b));
                self.insert(&desc.out, value);
            }
            BoolOperationIr::Xor(desc) => {
                let lhs = self.take(&desc.lhs)?;
                let rhs = self.take(&desc.rhs)?;
                let value = bool_rank!(lhs, rhs, |a, b| a.bool_xor(b));
                self.insert(&desc.out, value);
            }
            BoolOperationIr::Not(desc) => {
                let x = self.take(&desc.input)?;
                let value = match x {
                    Value::Bool1(t) => Value::Bool1(t.bool_not()),
                    Value::Bool2(t) => Value::Bool2(t.bool_not()),
                    Value::Bool3(t) => Value::Bool3(t.bool_not()),
                    Value::Bool4(t) => Value::Bool4(t.bool_not()),
                    _ => return Err(mismatch("bool not operand")),
                };
                self.insert(&desc.out, value);
            }
            other => return Err(unsupported_operation("bool", other)),
        }
        Ok(())
    }

    fn module(&mut self, op: &ModuleOperationIr) -> IspResult<()> {
        match op {
            ModuleOperationIr::Conv2d(desc) => {
                let mut x = match self.take(&desc.x)? {
                    Value::Float4(t) => t,
                    _ => return Err(mismatch("conv2d input")),
                };
                let mut weight = match self.take(&desc.weight)? {
                    Value::Float4(t) => t,
                    _ => return Err(mismatch("conv2d weight")),
                };
                let bias = match &desc.bias {
                    Some(tensor) => match self.take(tensor)? {
                        Value::Float1(t) => {
                            if self.fp16 {
                                Some(t.cast(DType::F16))
                            } else {
                                Some(t)
                            }
                        }
                        _ => return Err(mismatch("conv2d bias")),
                    },
                    None => None,
                };
                // Narrow the convolution to f16 in FP16 mode: x is already f16
                // when it flowed through a float op, but weight/bias are
                // constant initializers (f32) that bypass `align_dtype`.
                if self.fp16 {
                    x = x.cast(DType::F16);
                    weight = weight.cast(DType::F16);
                }
                let options = &desc.options;
                let conv = burn::tensor::ops::ConvOptions::new_with_padding(
                    options.stride,
                    options.padding,
                    options.dilation,
                    options.groups,
                );
                let out = burn::tensor::module::conv2d(x, weight, bias, conv);
                self.insert(&desc.out, Value::Float4(out));
            }
            ModuleOperationIr::AvgPool2d(desc) => {
                let x = match self.take(&desc.x)? {
                    Value::Float4(t) => t,
                    _ => return Err(mismatch("avg_pool2d input")),
                };
                let options = burn::tensor::ops::AvgPoolOptions::new(desc.kernel_size)
                    .with_stride(desc.stride)
                    .with_padding(desc.padding)
                    .with_count_include_pad(desc.count_include_pad)
                    .with_ceil_mode(desc.ceil_mode);
                let out = burn::tensor::module::avg_pool2d(x, options);
                self.insert(&desc.out, Value::Float4(out));
            }
            ModuleOperationIr::MaxPool2d(desc) => {
                let x = match self.take(&desc.x)? {
                    Value::Float4(t) => t,
                    _ => return Err(mismatch("max_pool2d input")),
                };
                let options = burn::tensor::ops::MaxPoolOptions::new(desc.kernel_size)
                    .with_stride(desc.stride)
                    .with_padding(desc.padding)
                    .with_dilation(desc.dilation)
                    .with_ceil_mode(desc.ceil_mode);
                let out = burn::tensor::module::max_pool2d(x, options);
                self.insert(&desc.out, Value::Float4(out));
            }
            ModuleOperationIr::Interpolate(desc) => {
                let x = match self.take(&desc.x)? {
                    Value::Float4(t) => t,
                    _ => return Err(mismatch("interpolate input")),
                };
                let mode = match desc.options.mode {
                    burn_ir::InterpolateModeIr::Nearest
                    | burn_ir::InterpolateModeIr::NearestExact => {
                        burn::tensor::ops::InterpolateMode::Nearest
                    }
                    burn_ir::InterpolateModeIr::Bilinear => {
                        burn::tensor::ops::InterpolateMode::Bilinear
                    }
                    burn_ir::InterpolateModeIr::Bicubic => {
                        burn::tensor::ops::InterpolateMode::Bicubic
                    }
                    burn_ir::InterpolateModeIr::Lanczos3 => {
                        burn::tensor::ops::InterpolateMode::Lanczos3
                    }
                };
                let options = burn::tensor::ops::InterpolateOptions::new(mode)
                    .with_output_size(desc.output_size)
                    .with_align_corners(desc.options.align_corners);
                let out = burn::tensor::module::interpolate(x, options);
                self.insert(&desc.out, Value::Float4(out));
            }
            other => return Err(unsupported_operation("module", other)),
        }
        Ok(())
    }

    fn activation(&mut self, op: &ActivationOperationIr) -> IspResult<()> {
        match op {
            ActivationOperationIr::Relu(desc) => {
                let x = self.take(&desc.input)?;
                self.insert(
                    &desc.out,
                    float_rank!(x, |t| burn::tensor::activation::relu(t)),
                );
            }
            ActivationOperationIr::Sigmoid(desc) => {
                let x = self.take(&desc.input)?;
                self.insert(
                    &desc.out,
                    float_rank!(x, |t| burn::tensor::activation::sigmoid(t)),
                );
            }
            ActivationOperationIr::Softmax(desc) => {
                let axis = desc.axis;
                let x = self.take(&desc.input)?;
                self.insert(
                    &desc.out,
                    float_rank!(x, |t| burn::tensor::activation::softmax(t, axis)),
                );
            }
            other => return Err(unsupported_operation("activation", other)),
        }
        Ok(())
    }
}

fn as_float1(value: Value) -> IspResult<Tensor<1>> {
    match value {
        Value::Float1(t) => Ok(t),
        _ => Err(mismatch("output rank 1")),
    }
}

fn as_float2(value: Value) -> IspResult<Tensor<2>> {
    match value {
        Value::Float2(t) => Ok(t),
        _ => Err(mismatch("output rank 2")),
    }
}

fn as_float4(value: Value) -> IspResult<Tensor<4>> {
    match value {
        Value::Float4(t) => Ok(t),
        _ => Err(mismatch("output rank 4")),
    }
}

/// One executing instance of a lowered graph.
///
/// Mirrors the MNN engine's session: the Burn IR is handed over once at build,
/// the constant tensors (weights and other initializers) are uploaded to the
/// device once, and each frame reuses both. Per-frame inputs are the only
/// tensors created afterwards.
pub(crate) struct RuntimeSession {
    lowered: std::sync::Arc<LoweredGraph>,
    kind: PipelineKind,
    device: Device,
    /// Narrow float computations to f16. True only on the wgpu backend when
    /// the `fp16` feature is on; always false on NdArray (CPU), so the
    /// reference path is f32 and unchanged.
    fp16: bool,
    /// Initializer handles kept for the session's lifetime; a frame borrows
    /// them (a handle clone, not an upload).
    initializers: HashMap<TensorId, Value>,
    /// Device tensors of graph inputs already uploaded, one slot per lowered
    /// input in `lowered.inputs` order.
    ///
    /// Most ISP parameter inputs are constant across frames (masks, shifts,
    /// kernels, zero/one scalars, histogram exponents): re-uploading them
    /// costs one allocation + queue write per binding per frame. A slot is
    /// only reused when the new host payload is byte-identical (TensorData
    /// compares its raw bytes), so a changed parameter still uploads.
    input_cache: std::sync::Mutex<Vec<Option<CachedInput>>>,
}

/// One memoized graph-input upload: the host payload it was built from and
/// the device tensor handle. The handle keeps the tensor alive, which makes
/// the backend treat it as read-only (a shared handle is never written in
/// place), so reuse cannot corrupt it.
struct CachedInput {
    data: TensorData,
    value: Value,
}

/// Process-wide cache of lowered graphs, keyed by the normalized ONNX bytes.
///
/// Every ISP worker builds its own engine, and an engine rebuild (resolution
/// change, settings) composes the same graph again: parsing and lowering it
/// once per distinct graph is enough. The entry count is bounded because each
/// entry keeps its initializer payloads alive.
fn lowered_cache() -> &'static std::sync::Mutex<HashMap<u64, std::sync::Arc<LoweredGraph>>> {
    static CACHE: std::sync::OnceLock<
        std::sync::Mutex<HashMap<u64, std::sync::Arc<LoweredGraph>>>,
    > = std::sync::OnceLock::new();
    CACHE.get_or_init(|| std::sync::Mutex::new(HashMap::new()))
}

/// How many lowered graphs stay cached.
const LOWERED_CACHE_CAPACITY: usize = 4;

/// Runtime switch for the Burn IR optimization pass (default ON).
///
/// Set by `SOFTISP_BURN_IR_OPT`, the Android property
/// `debug.softisp.burn_ir_opt`, or `/sdcard/download/softisp-burn-ir-opt`.
/// Disabling it keeps the unoptimized lowering for an A/B device run, so the
/// dispatch-count change can be attributed to the pass.
const BURN_IR_OPT: Flag = Flag::new(
    "SOFTISP_BURN_IR_OPT",
    "debug.softisp.burn_ir_opt",
    Some("/sdcard/download/softisp-burn-ir-opt"),
);

fn burn_ir_opt_enabled() -> bool {
    match BURN_IR_OPT.value() {
        Some(value) => Flag::is_enabled(Some(&value)),
        None => true,
    }
}

/// Whether `device` is the cubecl/wgpu backend. FP16 is a wgpu-only
/// optimisation; on NdArray (CPU) this is false and the session stays f32.
#[cfg(feature = "wgpu")]
fn is_wgpu_device(device: &Device) -> bool {
    matches!(device.as_dispatch(), DispatchDevice::Cube(_))
}
#[cfg(not(feature = "wgpu"))]
fn is_wgpu_device(_device: &Device) -> bool {
    false
}

/// Whether the FP16 interpreter path runs: the `fp16` feature is compiled in,
/// the session device is wgpu, and the device itself supports f16 storage and
/// arithmetic. Any missing piece falls back to the f32 path automatically.
fn fp16_enabled(feature_on: bool, wgpu: bool, supports_f16: bool) -> bool {
    feature_on && wgpu && supports_f16
}

/// Whether the device advertises f16 support in cubecl's type table: f16 must
/// be usable for conversions, arithmetic and buffer storage. The table is
/// filled from the adapter's real capabilities (shader-f16 plus 16-bit buffer
/// access), so this is the automatic f32-fallback trigger: a driver that
/// cannot compile f16 kernels (e.g. the Adreno 618's Vulkan 1.1) never sees
/// the fp16 path at all.
#[cfg(feature = "wgpu")]
fn device_supports_f16(device: &Device) -> bool {
    use cubecl::ir::features::TypeUsage;
    use cubecl::ir::{ElemType, FloatKind};

    let DispatchDevice::Cube(cube) = device.as_dispatch() else {
        return false;
    };
    let client = cube.client();
    let Some(usage) = client
        .features()
        .types
        .elem
        .get(&ElemType::Float(FloatKind::F16))
        .copied()
    else {
        return false;
    };
    usage.contains(TypeUsage::Conversion)
        && usage.contains(TypeUsage::Arithmetic)
        && usage.contains(TypeUsage::Buffer)
}
#[cfg(not(feature = "wgpu"))]
fn device_supports_f16(_device: &Device) -> bool {
    false
}

fn cache_key(bytes: &[u8], optimize: bool) -> u64 {
    use std::hash::{Hash, Hasher};
    let mut hasher = std::collections::hash_map::DefaultHasher::new();
    bytes.hash(&mut hasher);
    // The flag is read at build time: keep an optimized and an unoptimized
    // lowering of the same graph apart in the process-wide cache.
    optimize.hash(&mut hasher);
    hasher.finish()
}

impl RuntimeSession {
    /// Compose the ONNX graph from the block chain and lower it (IR-IR path).
    ///
    /// Coupling note: graph composition currently reuses `cam_isp::pipeline`
    /// (`GraphComposer` + `IspBlock`). This is the remaining runtime-graph
    /// dependency on cam-isp's graph/block model; the generated-model fallback
    /// below is the other major coupling point.
    ///
    /// The chain must be configured for the frame size it will run: shapes the
    /// ONNX graph infers statically (squeeze/reshape targets, pool windows)
    /// are baked into the lowered IR.
    pub(crate) fn from_blocks(
        kind: PipelineKind,
        blocks: &[&dyn cam_isp::contracts::IspBlock],
        opset: i64,
        device: Device,
    ) -> IspResult<Self> {
        // The display stage is the last block of the main chain, and the
        // presenter consumes its output, so the runtime graph asks it for the
        // packed Android word (one BGRA word per pixel) instead of the
        // profile's own format. The replacement keeps the block's position,
        // geometry and declared row pitch; the profile's block stays untouched
        // for the other engines.
        let mut replacements: Vec<Option<Box<dyn cam_isp::contracts::IspBlock>>> =
            Vec::with_capacity(blocks.len());
        for block in blocks {
            replacements.push(
                packed_display_block(*block)
                    .map(|display| Box::new(display) as Box<dyn cam_isp::contracts::IspBlock>),
            );
        }
        let packed: Vec<&dyn cam_isp::contracts::IspBlock> = blocks
            .iter()
            .zip(&replacements)
            .map(|(original, replacement)| replacement.as_deref().unwrap_or(*original))
            .collect();
        let composed = cam_isp::contracts::GraphComposer::compose_from_vec_with_mode(
            &packed,
            &[],
            opset,
            Some(cam_isp::contracts::BlockOpsetMode::Primitive),
        )
        .map_err(|error| IspError::Config(format!("runtime graph: compose ONNX: {error}")))?;
        let normalized = crate::onnx_compat::lift_squeeze_axes(&composed)
            .and_then(|bytes| crate::onnx_compat::lift_concat_shapes(&bytes))
            .and_then(|bytes| crate::onnx_compat::cast_bool_comparisons(&bytes))
            .map_err(|error| IspError::Config(format!("runtime graph: normalize ONNX: {error}")))?;
        // Prune to the RUNTIME output contract, not the generated models'
        // `kind.outputs()`: the two differ exactly at the display slot. The
        // runtime graph substitutes the display block with the `PackedRgb`
        // word producer (`packed_display_block` -> `DisplayBlock/frame`, int32
        // [1,1,H,W]), and `runtime_outputs()` swaps the generated model's f32
        // display tap (`aux_hook_out/out`) for it. Pruning to `outputs()` keeps
        // the f32 tap and prunes the int32 pack chain as dead code, so decode
        // receives f32 planes and re-packs them; pruning to `runtime_outputs()`
        // keeps the int32 word the extractor (and the AHB/presenter contract)
        // expect. The stats outputs are identical in both lists.
        let pruned = crate::onnx_compat::select_graph_outputs(&normalized, &kind.runtime_outputs())
            .map_err(|error| IspError::Config(format!("runtime graph: prune ONNX: {error}")))?;

        let optimize = burn_ir_opt_enabled();
        let key = cache_key(&pruned, optimize);
        // FP16 is a wgpu-only optimisation: on NdArray (CPU) or without the
        // `fp16` feature the session stays f32 and the reference path is
        // unchanged. The lowered graph itself is dtype-agnostic, so sharing the
        // lowered cache between f32 and f16 sessions is safe.
        //
        // The device's own f16 capability gates it too, so a GPU that cannot
        // run f16 kernels (no shader-f16 / no 16-bit buffer storage) rolls
        // back to f32 automatically instead of failing at the first kernel.
        let wgpu = is_wgpu_device(&device);
        let supports_f16 = device_supports_f16(&device);
        let fp16 = fp16_enabled(cfg!(feature = "fp16"), wgpu, supports_f16);
        if cfg!(feature = "fp16") && wgpu && !supports_f16 {
            log::warn!(
                "runtime graph: the `fp16` feature is on but this device does not support \
                 f16 storage and arithmetic; using f32"
            );
        }
        if let Ok(cache) = lowered_cache().lock() {
            if let Some(lowered) = cache.get(&key) {
                log::info!(
                    "Burn runtime graph: reusing the lowered {} graph",
                    kind.label()
                );
                return Self::from_lowered(
                    kind,
                    std::sync::Arc::clone(lowered),
                    device.clone(),
                    fp16,
                );
            }
        }

        // onnx-ir 0.22's constant folder materialises a folded binary result
        // with the broadcast output shape but the shorter operand's element
        // count, which panics on the thin-grid `Add(grid_x2, grid_y2)` (both
        // initializers). The chain is composed here — no exported-model
        // weight-rearrangement chains need the folding pass — so parse with
        // simplification off; the lowerer consumes every remaining node.
        let graph = onnx_ir::OnnxGraphBuilder::new()
            .simplify(false)
            .parse_bytes(&pruned)
            .map_err(|error| IspError::Config(format!("runtime graph: parse ONNX: {error}")))?;
        let mut lowered =
            lower(&graph).map_err(|error| IspError::Config(format!("runtime graph: {error}")))?;
        if optimize {
            let stats = optimize_lowered(&mut lowered);
            log::info!("Burn IR optimization: {stats}");
        }
        let lowered = std::sync::Arc::new(lowered);
        if let Ok(mut cache) = lowered_cache().lock() {
            if cache.len() >= LOWERED_CACHE_CAPACITY {
                cache.clear();
            }
            cache.insert(key, std::sync::Arc::clone(&lowered));
        }
        log::info!(
            "Burn runtime graph: lowered {} ({} operations)",
            kind.label(),
            lowered.graph.operations.len()
        );
        Self::from_lowered(kind, lowered, device, fp16)
    }

    /// Open a session on a lowered graph: upload the initializers once.
    fn from_lowered(
        kind: PipelineKind,
        lowered: std::sync::Arc<LoweredGraph>,
        device: Device,
        fp16: bool,
    ) -> IspResult<Self> {
        // The telemetry dispatch upper bound: the runtime graph replays this
        // same op list every frame, so the op count is the per-frame dispatch
        // bound (an upper bound — it includes non-dispatch metadata ops; design
        // §6 risk 2). Stored once per session build, not accumulated.
        telemetry::note_dispatch(lowered.graph.operations.len() as u64);
        let mut initializers = HashMap::new();
        for init in &lowered.initializers {
            initializers.insert(init.tensor.id, from_data(init.data.clone(), &device)?);
        }
        let input_slots = lowered.inputs.len();
        Ok(Self {
            lowered,
            kind,
            device,
            fp16,
            initializers,
            input_cache: std::sync::Mutex::new((0..input_slots).map(|_| None).collect()),
        })
    }

    /// Run one frame. `frame` is the packed RAW input the generated models
    /// received; the remaining inputs come from the block-bound specs.
    pub(crate) fn run(
        &self,
        frame: Tensor<4, Int>,
        inputs: &Inputs,
    ) -> IspResult<(OutputTensors, Option<DisplayOutput>)> {
        let mut interpreter = Interpreter::new(&self.initializers, self.fp16);
        let mut input_cache = self
            .input_cache
            .lock()
            .map_err(|_| IspError::Config("Burn input cache mutex poisoned".into()))?;
        for (index, binding) in self.lowered.inputs.iter().enumerate() {
            let value = if binding.name == self.kind.frame_input() {
                Value::Int4(frame.clone())
            } else {
                let spec = inputs.spec(&binding.name)?;
                // `spec_data` zero-fills an unbound spec, which would turn a
                // missing binding into a silent black frame: fail loudly.
                if spec.f32_values.is_empty() && spec.int_values.is_empty() {
                    return Err(IspError::Config(format!(
                        "runtime graph: input `{}` is consumed by the lowered graph but has no bound value",
                        binding.name
                    )));
                }
                let data = spec_data(spec, &binding.tensor)?;
                // FP16 boundary: narrow float graph inputs to f16. The upload
                // itself is always f32; the f32->f16 narrowing happens on the
                // device via a device-side cast so the tensor stays on the Cube
                // dispatch. A host `TensorData::try_cast` would materialise an
                // f16 host payload, and `Tensor::from_data` with an f16 host
                // payload can land on a CPU fallback backend when f16 storage
                // isn't natively supported by the device, which would carry the
                // whole graph (and the display output) off the wgpu backend and
                // break the AHB handoff. The narrowed f16 host payload is kept
                // only as the cache key and for the upload-byte telemetry.
                let narrow = if self.fp16 && data.dtype().is_float() {
                    // fp16 is only sound while every value fits the fp16 range;
                    // a wider value rounds to +Inf, so keep f32 and warn instead
                    // of silently narrowing (mirrors cam-mnn's fp16 guard).
                    let in_range = data
                        .as_slice::<f32>()
                        .is_ok_and(|values| values.iter().all(|value| value.abs() <= FP16_MAX));
                    if in_range {
                        Some(cast_data(data.clone(), DType::F16)?)
                    } else {
                        log::warn!(
                            "runtime graph: graph input exceeds the fp16 range; keeping f32"
                        );
                        None
                    }
                } else {
                    None
                };
                // Cache key + telemetry use the (possibly narrowed) host payload.
                let cache_data = narrow.as_ref().cloned().unwrap_or_else(|| data.clone());
                let unchanged = input_cache[index]
                    .as_ref()
                    .is_some_and(|cached| cached.data == cache_data);
                if unchanged {
                    input_cache[index]
                        .as_ref()
                        .map(|cached| cached.value.clone())
                        .expect("cache slot checked above")
                } else {
                    // The per-frame param-tensor upload (the runtime graph's
                    // only host→device traffic besides the staged frame):
                    // elements × dtype size. Memoized inputs skip the upload
                    // entirely, so only the upload path counts (telemetry
                    // phase-1's `upload_bytes` stays exact).
                    telemetry::note_upload(
                        cache_data.num_elements() as u64 * cache_data.dtype().size() as u64,
                    );
                    // Upload f32 to the device, then narrow f32->f16 on-device
                    // with a device-side cast so the tensor never leaves the
                    // Cube dispatch.
                    let value = if narrow.is_some() {
                        cast(from_data(data.clone(), &self.device)?, DType::F16)?
                    } else {
                        from_data(data.clone(), &self.device)?
                    };
                    input_cache[index] = Some(CachedInput {
                        data: cache_data,
                        value: value.clone(),
                    });
                    value
                }
            };
            interpreter.insert(&binding.tensor, value);
        }
        drop(input_cache);
        for (index, op) in self.lowered.graph.operations.iter().enumerate() {
            interpreter.run(op).map_err(|error| {
                IspError::Config(format!("runtime graph: op {index} ({op:?}): {error}"))
            })?;
        }

        // `select_graph_outputs` kept exactly the engine's outputs in order,
        // so the position is the contract (`kind.runtime_outputs()` documents
        // it).
        let names = self.kind.runtime_outputs();
        let mut take = |index: usize| -> IspResult<Value> {
            names.get(index).ok_or_else(|| {
                IspError::Config(format!("runtime graph: missing output {index}"))
            })?;
            let binding = self.lowered.outputs.get(index).ok_or_else(|| {
                IspError::Config(format!("runtime graph: output {index} not lowered"))
            })?;
            interpreter.output(&binding.tensor)
        };
        // The display tensor is optional: the STATS-only chain has none, so its
        // `IspFrame.data` must never be decoded as pixels. The stats-bearing
        // kinds put calibration first, so the display rides behind it; the
        // no-stats chain has the display alone at index 0.
        //
        // The display stage is the last block of the main chain, so its output
        // is whatever format it was configured for: the packed Android word
        // (an INT32 tensor, handed to decode with no conversion) or three
        // float planes.
        let rgb = match self.kind.rgb_output_index() {
            Some(index) => {
                // Output boundary: a float display leaves the graph in f32
                // (narrowed f16 -> f32 here) so the AHB pack keeps its
                // contract; an int word passes through unchanged.
                let value = restore_dtype(self.fp16, take(index)?)?;
                Some(match value {
                    Value::Float4(tensor) => DisplayOutput::Planes(tensor),
                    Value::Int4(words) => DisplayOutput::Words(words),
                    other => {
                        return Err(IspError::Unsupported(format!(
                            "runtime graph: display output has unexpected type {:?}",
                            dtype(&other)
                        )))
                    }
                })
            }
            None => None,
        };
        let has_stats = self.kind.has_stats_outputs();
        // Locate each stats tensor by name in the selected output contract
        // instead of hard-coding positions: the STATS-only chain has no display
        // slot, so its stats shift one position earlier than the display kinds.
        let position = |name: &str| -> IspResult<usize> {
            names
                .iter()
                .position(|candidate| *candidate == name)
                .ok_or_else(|| {
                    IspError::Config(format!(
                        "runtime graph: output `{name}` is missing from the {} contract",
                        self.kind.label()
                    ))
                })
        };
        // Output boundary: stats leave the graph in f32 (narrowed f16 -> f32
        // here) so the controller keeps its expected f32 dtype.
        let mut stats_f32 =
            |index: usize| -> IspResult<Value> { restore_dtype(self.fp16, take(index)?) };
        let (calibration, zone, channel) = if has_stats {
            (
                Some(as_float2(stats_f32(position("CalibrationBlock/frame")?)?)?),
                Some(as_float4(stats_f32(position("ZoneStatsBlock/frame")?)?)?),
                Some(as_float2(stats_f32(position("ChannelMeansBlock/frame")?)?)?),
            )
        } else {
            (None, None, None)
        };
        let tone = if has_stats && names.contains(&"ToneStatsBlock/frame") {
            Some(as_float1(stats_f32(position("ToneStatsBlock/frame")?)?)?)
        } else {
            None
        };
        let histogram = if has_stats && names.contains(&"CoarseHistogramBlock/frame") {
            Some(as_float1(stats_f32(position(
                "CoarseHistogramBlock/frame",
            )?)?)?)
        } else {
            None
        };
        Ok((
            OutputTensors {
                calibration,
                zone,
                channel,
                tone,
                histogram,
            },
            rgb,
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pipeline::{
        apply_runtime_inputs, canonical_blocks, canonical_blocks_at, canonical_blocks_with,
        BurnPipeline,
    };
    use cam_isp::contracts::{BlockOpsetMode, IspController, OutputFormat, ProcessParams};
    use cam_isp::profile::PipelineProfile;
    use cam_types::isp_params::IspParams;
    use std::sync::Mutex;

    const WIDTH: u32 = 64;
    const HEIGHT: u32 = 64;

    fn ndarray() -> Device {
        #[allow(deprecated)]
        Device::ndarray()
    }

    fn raw_frame() -> Vec<u8> {
        raw_frame_at(WIDTH, HEIGHT)
    }

    fn raw_frame_at(width: u32, height: u32) -> Vec<u8> {
        let mut raw = Vec::new();
        for y in 0..height {
            for x in 0..width {
                let value: u16 = 2000 + (x * 37 + y * 11) as u16;
                raw.extend_from_slice(&value.to_le_bytes());
            }
        }
        raw
    }

    #[test]
    fn runtime_graph_matches_the_generated_models() {
        for kind in [PipelineKind::Lite, PipelineKind::Med] {
            runtime_graph_matches(kind);
        }
    }

    /// HEAVY diverges from the committed model: it was last regenerated on
    /// 2026-12-12, before the display block changes of 2026-12-13/17, so the
    /// reference itself is stale. Re-enable HEAVY once `onnx-import`
    /// regenerates `src/generated`. FUSED is the on-device default and must
    /// match the runtime lowering.
    #[test]
    #[ignore = "committed HEAVY model predates the display block changes (run FUSED only)"]
    fn heavy_and_fused_runtime_graphs_match_the_generated_models() {
        runtime_graph_matches(PipelineKind::Fused);
    }

    fn runtime_graph_matches(kind: PipelineKind) {
        runtime_graph_matches_at(kind, WIDTH, HEIGHT);
    }

    /// The same parity assertion at a non-square frame size: the device runs
    /// 1600x1200, while the default test chain is a square 64x64.
    #[test]
    fn runtime_graph_matches_the_generated_models_at_frame_size() {
        runtime_graph_matches_at(PipelineKind::Fused, 192, 128);
    }

    fn runtime_graph_matches_at(kind: PipelineKind, width: u32, height: u32) {
        run_parity(kind, width, height, ndarray());
    }

    /// The device runs the lowered graph on the Vulkan-pinned wgpu backend,
    /// not ndarray: a backend-specific kernel difference would only show here.
    #[cfg(feature = "wgpu")]
    #[test]
    fn runtime_graph_matches_the_generated_models_on_wgpu() {
        run_parity(PipelineKind::Fused, 128, 96, wgpu_device());
    }

    /// The device chain adds the orientation block and a statistics
    /// downscale that the canonical 64x64 chain does not have; the runtime
    /// graph must still produce a non-blank display frame at a realistic size.
    #[test]
    fn runtime_graph_with_the_app_chain_is_not_blank() {
        app_chain_frame_is_not_blank(ndarray(), 640, 480, Some(320));
    }

    /// Same app chain on the Vulkan-pinned wgpu backend the device runs.
    #[cfg(feature = "wgpu")]
    #[test]
    fn runtime_graph_with_the_app_chain_is_not_blank_on_wgpu() {
        app_chain_frame_is_not_blank(wgpu_device(), 640, 480, Some(320));
    }

    /// The device geometry: 1600x1200 RAW, the profile's own statistics
    /// downscale, and the orientation block.
    #[cfg(feature = "wgpu")]
    #[test]
    fn runtime_graph_at_the_device_geometry_is_not_blank_on_wgpu() {
        app_chain_frame_is_not_blank(wgpu_device(), 1600, 1200, None);
    }

    /// One wgpu device per test process: registering the same device twice
    /// fails with "Service already initialized".
    #[cfg(feature = "wgpu")]
    fn wgpu_device() -> Device {
        static DEVICE: std::sync::OnceLock<Device> = std::sync::OnceLock::new();
        static SETUP: std::sync::OnceLock<burn_wgpu::WgpuSetup> = std::sync::OnceLock::new();
        DEVICE
            .get_or_init(|| {
                let (device, setup) = Device::wgpu_options()
                    .graphics_api(burn_dispatch::devices::WgpuBackend::Vulkan)
                    .init_with_setup()
                    .expect("wgpu vulkan device");
                let _ = SETUP.set(setup);
                device
            })
            .clone()
    }

    /// The display output as normalized RGB values in `[0,1]`, whichever
    /// layout it carries.
    ///
    /// The packed word is `B | G<<8 | R<<16 | 0xFF<<24` of `floor(v*255)`, so
    /// unpacking it back to `byte / 255` keeps the float-output comparisons
    /// meaningful (within one byte). The word is read as i32 and the bytes are
    /// extracted before any float conversion: the alpha byte would be lost if
    /// the 32-bit word were converted to f32 first.
    fn display_values(output: DisplayOutput) -> Vec<f32> {
        match output {
            DisplayOutput::Planes(tensor) => tensor
                .into_data()
                .convert::<f32>()
                .try_to_vec::<f32>()
                .expect("f32 data"),
            DisplayOutput::Words(words) => {
                let words: Vec<i32> = words
                    .into_data()
                    .convert::<i32>()
                    .try_to_vec::<i32>()
                    .expect("word data");
                let plane = words.len();
                let mut values = vec![0.0f32; plane * 3];
                for (index, word) in words.iter().enumerate() {
                    let word = *word as u32;
                    values[index] = ((word >> 16) & 0xFF) as f32 / 255.0;
                    values[plane + index] = ((word >> 8) & 0xFF) as f32 / 255.0;
                    values[2 * plane + index] = (word & 0xFF) as f32 / 255.0;
                }
                values
            }
        }
    }

    fn app_chain_frame_is_not_blank(
        device: Device,
        width: u32,
        height: u32,
        stats_downscale_max: Option<u32>,
    ) {
        let kind = PipelineKind::Fused;

        let mut blocks = canonical_blocks_with(kind, width, height, 1, stats_downscale_max);
        let head = blocks.remove(0);
        let pipeline = BurnPipeline::new(head.as_ref(), &blocks, device.clone(), 21, false, false)
            .expect("pipeline");

        let raw = raw_frame_at(width, height);
        let mut params = ProcessParams::new(width, height, &raw);
        params.sensor_max = 4095.0;
        params.output_format = OutputFormat::FloatRgb;
        let controller = Mutex::new(IspController::new());
        let context = pipeline
            .context(&params, &IspParams::identity(), &controller)
            .expect("context");
        let mut inputs = pipeline.inputs.clone();
        apply_runtime_inputs(&mut inputs, &context, false);

        let mut composed = canonical_blocks_with(kind, width, height, 1, stats_downscale_max);
        let composed_head = composed.remove(0);
        let mut all: Vec<Box<dyn cam_isp::contracts::IspBlock>> = vec![composed_head];
        all.extend(composed);
        let refs: Vec<&dyn cam_isp::contracts::IspBlock> =
            all.iter().map(|block| block.as_ref()).collect();
        let program =
            RuntimeSession::from_blocks(kind, &refs, 21, device.clone()).expect("runtime session");
        let frame = pipeline.frame_tensor(&params).expect("frame");
        let (tensors, rgb) = program.run(frame, &inputs).expect("runtime run");
        let data = display_values(rgb.expect("display output"));
        let mean = data.iter().sum::<f32>() / data.len() as f32;
        let channel: Vec<f32> = tensors
            .channel
            .expect("channel output")
            .into_data()
            .convert::<f32>()
            .try_to_vec::<f32>()
            .expect("channel data");
        let histogram: Vec<f32> = tensors
            .histogram
            .expect("histogram output")
            .into_data()
            .convert::<f32>()
            .try_to_vec::<f32>()
            .expect("histogram data");
        eprintln!(
            "app chain runtime: {} elements, mean {mean}, channel {channel:?}, histogram {histogram:?}",
            data.len()
        );
        assert!(
            data.iter().any(|value| *value > 0.0),
            "app chain runtime produced a blank frame"
        );
        assert!(
            channel.iter().any(|value| *value > 0.0),
            "app chain runtime produced blank channel means"
        );
        assert!(
            histogram.iter().any(|value| *value > 0.0),
            "app chain runtime produced a blank histogram"
        );
    }

    /// A3a: the app runs the Burn display tail at the preview extent. The
    /// chain carries the post-CCM `AdaptiveDownscaleBlock`
    /// (`post_ccm_downscale`, primitive opset after the retarget),
    /// `detect_kind` accepts it, and the runtime graph — composed from this
    /// very chain — executes it, so the decoded display extent is the tail
    /// extent, not the demosaic RGB size. The production path end to end:
    /// `runtime_graph = true`, `PackedRgb` output, no AHB (host decode).
    #[test]
    fn fused_tail_downscale_runs_the_display_at_the_tail_extent() {
        let device = ndarray();
        let width = 64u32;
        let height = 48u32;
        // 64x48 sensor -> 32x24 demosaic RGB -> 16x12 tail (exact /2 here;
        // the relaxed `post_ccm_downscale` aspect-fits at any ratio).
        let tail = (16u32, 12u32);

        let mut profile = PipelineProfile::FUSED;
        profile.post_ccm_downscale = tail;
        let mut blocks = {
            let mut built = profile.build_blocks(width, height, 0);
            built.extend(profile.build_aux_blocks(height as i64, width as i64));
            for block in &mut built {
                block.set_opset_mode(BlockOpsetMode::Primitive);
            }
            built
        };
        let head = blocks.remove(0);
        let pipeline = BurnPipeline::new(head.as_ref(), &blocks, device.clone(), 21, false, true)
            .expect("the downscaled FUSED chain must build");

        let raw = raw_frame_at(width, height);
        let mut params = ProcessParams::new(width, height, &raw);
        params.sensor_max = 4095.0;
        params.output_format = OutputFormat::PackedRgb;
        let controller = Mutex::new(IspController::new());
        let output = pipeline
            .run(&params, &IspParams::identity(), &controller)
            .expect("frame");
        assert_eq!(
            (output.width, output.height),
            (tail.0, tail.1),
            "the display tail must run at the downscaled extent {tail:?}, got {}x{}",
            output.width,
            output.height
        );
        assert_ne!(
            (output.width, output.height),
            (width / 2, height / 2),
            "the tail must not run at the full demosaic RGB extent"
        );
        assert!(
            !output.data.is_empty(),
            "the packed-word decode must produce presenter bytes"
        );
    }

    fn run_parity(kind: PipelineKind, width: u32, height: u32, device: Device) {
        let mut blocks = canonical_blocks_at(kind, width, height);
        let head = blocks.remove(0);
        let pipeline = BurnPipeline::new(head.as_ref(), &blocks, device.clone(), 21, false, false)
            .expect("pipeline");

        let raw = raw_frame_at(width, height);
        let mut params = ProcessParams::new(width, height, &raw);
        params.sensor_max = 4095.0;
        params.output_format = OutputFormat::FloatRgb;
        let controller = Mutex::new(IspController::new());

        let context = pipeline
            .context(&params, &IspParams::identity(), &controller)
            .expect("context");
        let mut inputs = pipeline.inputs.clone();
        // false: the comparison also runs the generated model, which consumes
        // the host-bound gain map; the runtime session reads the same specs.
        apply_runtime_inputs(&mut inputs, &context, false);

        let mut composed_blocks = canonical_blocks_at(kind, width, height);
        let composed_head = composed_blocks.remove(0);
        let mut all: Vec<Box<dyn cam_isp::contracts::IspBlock>> = vec![composed_head];
        all.extend(composed_blocks);
        let refs: Vec<&dyn cam_isp::contracts::IspBlock> =
            all.iter().map(|block| block.as_ref()).collect();
        let program =
            RuntimeSession::from_blocks(kind, &refs, 21, device.clone()).expect("runtime session");
        let frame = pipeline.frame_tensor(&params).expect("frame");
        let (_tensors, rgb) = program.run(frame, &inputs).expect("runtime run");
        let rgb = rgb.expect("display output");

        let output = pipeline
            .run(&params, &IspParams::identity(), &controller)
            .expect("generated run");
        let expected = output.float_data.expect("float output");
        let actual = display_values(rgb);

        assert_eq!(actual.len(), expected.len());
        let mut worst = (0usize, 0.0f32);
        let mut sum = 0.0f64;
        for (index, (actual, expected)) in actual.iter().zip(&expected).enumerate() {
            let diff = (actual - expected).abs();
            sum += diff as f64;
            if diff > worst.1 {
                worst = (index, diff);
            }
        }
        eprintln!(
            "{}: {} elements, max diff {:?}, mean diff {:.6}, runtime mean {:.4}, generated mean {:.4}",
            kind.label(),
            actual.len(),
            worst,
            sum / actual.len() as f64,
            actual.iter().sum::<f32>() / actual.len() as f32,
            expected.iter().sum::<f32>() / expected.len() as f32,
        );
        // One byte of display quantization (the packed word is floor(v*255))
        // plus the float slack the graphs already had.
        assert!(
            worst.1 < 1.0 / 255.0 + 1e-3,
            "{} element {}: runtime {} vs generated {}",
            kind.label(),
            worst.0,
            actual[worst.0],
            expected[worst.0]
        );
    }

    /// Spike for the in-graph LSC gain map (design doc
    /// `20261217-lsc-ingraph-gain-map-design.md` §2.1): the one unproven
    /// combination — mixed-rank initializers plus a runtime strength scalar
    /// inside a lowered chain — must lower to Burn IR and run. The HEAVY
    /// canonical chain at 64x64 runs at strength 0.0 and 0.5; the corrected
    /// frame must differ from the identity frame.
    #[test]
    fn in_graph_lsc_subgraph_lowers_and_runs() {
        let device = ndarray();
        let kind = PipelineKind::Heavy;

        let mut blocks = canonical_blocks(kind);
        let head = blocks.remove(0);
        let pipeline = BurnPipeline::new(head.as_ref(), &blocks, device.clone(), 21, false, false)
            .expect("pipeline");

        let mut composed_blocks = canonical_blocks(kind);
        let composed_head = composed_blocks.remove(0);
        let mut all: Vec<Box<dyn cam_isp::contracts::IspBlock>> = vec![composed_head];
        all.extend(composed_blocks);
        let refs: Vec<&dyn cam_isp::contracts::IspBlock> =
            all.iter().map(|block| block.as_ref()).collect();
        let program = RuntimeSession::from_blocks(kind, &refs, 21, device.clone())
            .expect("runtime session: the in-graph LSC subgraph must lower");

        let raw = raw_frame();
        let mut params = ProcessParams::new(WIDTH, HEIGHT, &raw);
        params.sensor_max = 4095.0;
        params.output_format = OutputFormat::FloatRgb;
        let controller = Mutex::new(IspController::new());

        let identity = run_heavy_frame(&pipeline, &program, &params, &controller, 0.0);
        let corrected = run_heavy_frame(&pipeline, &program, &params, &controller, 0.5);

        assert!(!identity.is_empty());
        assert!(identity.iter().all(|value| value.is_finite()));
        assert!(corrected.iter().all(|value| value.is_finite()));
        // A zero gain map (the legacy form reading an unbound default) would
        // pass the finiteness checks but black out the frame.
        assert!(
            identity.iter().any(|value| *value > 0.0),
            "the identity frame must not be blank"
        );
        let worst = identity
            .iter()
            .zip(&corrected)
            .map(|(a, b)| (a - b).abs())
            .fold(0.0f32, f32::max);
        assert!(
            worst > 1e-4,
            "strength 0.5 must apply a non-identity LSC; worst diff {worst:?}"
        );
    }

    fn run_heavy_frame(
        pipeline: &BurnPipeline,
        program: &RuntimeSession,
        params: &ProcessParams<'_>,
        controller: &Mutex<IspController>,
        strength: f32,
    ) -> Vec<f32> {
        controller.lock().expect("controller").lsc_strength = strength;
        let context = pipeline
            .context(params, &IspParams::identity(), controller)
            .expect("context");
        let mut inputs = pipeline.inputs.clone();
        // true: the runtime graph reads the strength scalar; no host map build.
        apply_runtime_inputs(&mut inputs, &context, true);
        let frame = pipeline.frame_tensor(params).expect("frame");
        let (_tensors, rgb) = program.run(frame, &inputs).expect("runtime run");
        display_values(rgb.expect("display output"))
    }

    /// The reversed-index `Gather` `RotateBlock` emits must actually reverse
    /// along the gather dim (the "not blank" app-chain test only proves the
    /// graph runs, not that the flip is correct).
    #[test]
    fn gather_value_reverses_along_the_gather_dim() {
        let device = ndarray();
        // [1,1,2,3]: row0 = [1,2,3], row1 = [4,5,6]
        let data = from_data(
            TensorData::new(vec![1.0f32, 2.0, 3.0, 4.0, 5.0, 6.0], [1, 1, 2, 3]),
            &device,
        )
        .expect("data");
        let indices = from_data(TensorData::new(vec![2i32, 1, 0], [3]), &device).expect("indices");
        let out = gather_value(data, 3, &indices).expect("gather");
        let got = value_data(&out).to_vec::<f32>().expect("f32");
        assert_eq!(got, vec![3.0, 2.0, 1.0, 6.0, 5.0, 4.0]);
    }

    /// `Transpose` lowered to `Permute` must reorder the dims (rot90/270).
    #[test]
    fn permute_value_transposes_the_last_two_dims() {
        let device = ndarray();
        let data = from_data(
            TensorData::new(vec![1.0f32, 2.0, 3.0, 4.0, 5.0, 6.0], [1, 1, 2, 3]),
            &device,
        )
        .expect("data");
        // axes [0,1,3,2]: swap H/W -> [1,1,3,2]
        let out = permute_value(data, &[0, 1, 3, 2]).expect("permute");
        let got = value_data(&out).to_vec::<f32>().expect("f32");
        assert_eq!(got, vec![1.0, 4.0, 2.0, 5.0, 3.0, 6.0]);
    }

    /// Read back any held tensor's device bytes (any rank/kind). Used to prove
    /// a memoized input tensor was not mutated between frames.
    fn value_data(value: &Value) -> TensorData {
        match value {
            Value::Float1(t) => t.to_data(),
            Value::Float2(t) => t.to_data(),
            Value::Float3(t) => t.to_data(),
            Value::Float4(t) => t.to_data(),
            Value::Int1(t) => t.to_data(),
            Value::Int2(t) => t.to_data(),
            Value::Int3(t) => t.to_data(),
            Value::Int4(t) => t.to_data(),
            Value::Bool1(t) => t.to_data(),
            Value::Bool2(t) => t.to_data(),
            Value::Bool3(t) => t.to_data(),
            Value::Bool4(t) => t.to_data(),
        }
    }

    /// Every input slot's cached host payload (the cache key), in
    /// `lowered.inputs` order. `None` = the slot is not memoized (the frame
    /// binding is staged per frame and never cached).
    fn cache_host_payloads(session: &RuntimeSession) -> Vec<Option<TensorData>> {
        let cache = session.input_cache.lock().expect("input cache lock");
        cache
            .iter()
            .map(|slot| slot.as_ref().map(|cached| cached.data.clone()))
            .collect()
    }

    /// Every input slot's cached device tensor read back from the device, in
    /// `lowered.inputs` order. Reading the memoized tensors back lets a test
    /// prove they were not mutated between frames.
    fn cache_device_payloads(session: &RuntimeSession) -> Vec<Option<TensorData>> {
        let cache = session.input_cache.lock().expect("input cache lock");
        cache
            .iter()
            .map(|slot| slot.as_ref().map(|cached| value_data(&cached.value)))
            .collect()
    }

    /// Compare two per-slot payload snapshots with a compact (index-only)
    /// failure message instead of dumping every cached tensor's bytes.
    fn assert_cache_slots_unchanged(
        what: &str,
        before: &[Option<TensorData>],
        after: &[Option<TensorData>],
    ) {
        assert_eq!(
            before.len(),
            after.len(),
            "{what}: cache slot count changed"
        );
        for (index, (b, a)) in before.iter().zip(after).enumerate() {
            assert!(b == a, "{what}: cache slot {index} changed");
        }
    }

    /// Assert two output tensors are byte-identical (shape + dtype + raw
    /// bytes), with a compact, locatable failure message.
    fn assert_bytes_identical(what: &str, first: &TensorData, second: &TensorData) {
        assert_eq!(
            first.shape().as_slice(),
            second.shape().as_slice(),
            "{what}: output shape differs"
        );
        assert_eq!(
            first.dtype(),
            second.dtype(),
            "{what}: output dtype differs"
        );
        let a = first.as_bytes();
        let b = second.as_bytes();
        assert_eq!(a.len(), b.len(), "{what}: output byte length differs");
        for (offset, (x, y)) in a.iter().zip(b).enumerate() {
            assert_eq!(
                x, y,
                "{what}: output byte {offset} differs between the two runs"
            );
        }
    }

    /// Build the memoization rig: the canonical block chain, a BurnPipeline,
    /// one RuntimeSession (the input cache lives on the session and persists
    /// across runs), the frame params and the controller. `raw` outlives the
    /// returned params (which borrow it).
    fn memoization_rig<'a>(
        kind: PipelineKind,
        width: u32,
        height: u32,
        device: Device,
        lsc_strength: f32,
        raw: &'a [u8],
    ) -> (
        BurnPipeline,
        RuntimeSession,
        ProcessParams<'a>,
        Mutex<IspController>,
    ) {
        let mut blocks = canonical_blocks_at(kind, width, height);
        let head = blocks.remove(0);
        let pipeline = BurnPipeline::new(head.as_ref(), &blocks, device.clone(), 21, false, false)
            .expect("pipeline");
        let mut composed_blocks = canonical_blocks_at(kind, width, height);
        let composed_head = composed_blocks.remove(0);
        let mut all: Vec<Box<dyn cam_isp::contracts::IspBlock>> = vec![composed_head];
        all.extend(composed_blocks);
        let refs: Vec<&dyn cam_isp::contracts::IspBlock> =
            all.iter().map(|block| block.as_ref()).collect();
        let program =
            RuntimeSession::from_blocks(kind, &refs, 21, device).expect("runtime session");

        let mut params = ProcessParams::new(width, height, raw);
        params.sensor_max = 4095.0;
        params.output_format = OutputFormat::FloatRgb;
        let controller = Mutex::new(IspController::new());
        controller.lock().expect("controller").lsc_strength = lsc_strength;
        (pipeline, program, params, controller)
    }

    /// Derive the runtime inputs for the current controller state (the
    /// runtime-graph form: the LSC gain map is computed in-graph from the
    /// strength scalar, so no host gain map is built).
    fn memoization_inputs(
        pipeline: &BurnPipeline,
        params: &ProcessParams<'_>,
        controller: &Mutex<IspController>,
    ) -> Inputs {
        let context = pipeline
            .context(params, &IspParams::identity(), controller)
            .expect("context");
        let mut inputs = pipeline.inputs.clone();
        apply_runtime_inputs(&mut inputs, &context, true);
        inputs
    }

    /// Run the same session twice over byte-identical inputs and pin the
    /// input-upload memoization: the second run must take the cache-HIT path
    /// (every parameter binding reuses its cached device tensor) and produce a
    /// byte-identical output — the direct check that a cached tensor was not
    /// mutated between frames. Returns the first output's bytes and the cache
    /// state after the cold run, for callers that go on to exercise the
    /// changed-input (re-upload) path.
    fn assert_input_memoization_core(
        program: &RuntimeSession,
        frame: &Tensor<4, Int>,
        inputs: &Inputs,
        kind: PipelineKind,
    ) -> (TensorData, Vec<Option<TensorData>>, Vec<Option<TensorData>>) {
        // Run 1 (cold): uploads every parameter binding into the session cache.
        let (_tensors1, rgb1) = program.run(frame.clone(), inputs).expect("runtime run 1");
        let out1 = rgb1.expect("display output").into_data();

        // Structural cache contract after the cold run: the frame binding is
        // staged per frame (never memoized); every parameter binding is cached.
        let frame_index = program
            .lowered
            .inputs
            .iter()
            .position(|binding| binding.name == kind.frame_input())
            .expect("frame input binding");
        let host_after_run1 = cache_host_payloads(program);
        let device_after_run1 = cache_device_payloads(program);
        assert!(
            host_after_run1[frame_index].is_none(),
            "the frame binding is staged per frame and must never be memoized"
        );
        for (index, slot) in host_after_run1.iter().enumerate() {
            if index != frame_index {
                assert!(
                    slot.is_some(),
                    "parameter binding {index} must be cached after the first run"
                );
            }
        }

        // Run 2 (identical inputs): every parameter binding is a cache hit.
        let (_tensors2, rgb2) = program.run(frame.clone(), inputs).expect("runtime run 2");
        let out2 = rgb2.expect("display output").into_data();

        // Core: byte-identical output. If a cached input tensor had been
        // mutated between frames (or reuse corrupted state), run 2 would differ.
        assert_bytes_identical("double run", &out1, &out2);

        // The cache keys are stable across the hit (the hit path does not
        // rewrite them), and the cached device tensors are unchanged: the
        // direct "not mutated between frames" check.
        let host_after_run2 = cache_host_payloads(program);
        let device_after_run2 = cache_device_payloads(program);
        assert_cache_slots_unchanged("cache key", &host_after_run1, &host_after_run2);
        assert_cache_slots_unchanged(
            "cached input tensor",
            &device_after_run1,
            &device_after_run2,
        );

        (out1, host_after_run1, device_after_run1)
    }

    /// The gap-filler for the input-upload memoization: one session run twice
    /// over byte-identical inputs. The second run must reuse the cached input
    /// tensors (cache hit) and produce a byte-identical frame; a third run over
    /// a changed parameter input (LSC strength) must re-upload and produce a
    /// different frame — the cache never serves stale data. Hermetic ndarray
    /// backend.
    #[test]
    fn runtime_graph_input_memoization_is_byte_stable_across_identical_runs() {
        let device = ndarray();
        let kind = PipelineKind::Heavy;
        let raw = raw_frame();
        let (pipeline, program, params, controller) =
            memoization_rig(kind, WIDTH, HEIGHT, device, 0.5, &raw);

        let inputs = memoization_inputs(&pipeline, &params, &controller);
        let frame = pipeline.frame_tensor(&params).expect("frame");

        let (out1, host_after_run1, _device_after_run1) =
            assert_input_memoization_core(&program, &frame, &inputs, kind);

        // Inverse check: change a cached parameter input (LSC strength) and
        // re-run. The changed binding must re-upload (cache miss) and the
        // output must differ — the cache never serves the stale run-1 output.
        controller.lock().expect("controller").lsc_strength = 0.0;
        let changed_inputs = memoization_inputs(&pipeline, &params, &controller);
        let (_tensors3, rgb3) = program
            .run(frame.clone(), &changed_inputs)
            .expect("runtime run 3");
        let out3 = rgb3.expect("display output").into_data();
        assert!(
            out1 != out3,
            "a changed input must not return the stale cached output"
        );

        let first: Vec<f32> = out1
            .clone()
            .convert::<f32>()
            .try_to_vec::<f32>()
            .expect("f32 data");
        let third: Vec<f32> = out3
            .clone()
            .convert::<f32>()
            .try_to_vec::<f32>()
            .expect("f32 data");
        let worst = first
            .iter()
            .zip(&third)
            .map(|(a, b)| (a - b).abs())
            .fold(0.0f32, f32::max);
        assert!(
            worst > 1e-4,
            "LSC strength 0.0 must visibly differ from 0.5; worst diff {worst:?}"
        );

        let host_after_run3 = cache_host_payloads(&program);
        let reuploaded = host_after_run3
            .iter()
            .zip(&host_after_run1)
            .any(|(a, b)| a != b);
        assert!(
            reuploaded,
            "the changed input must re-upload (a cache key must move)"
        );
    }

    /// The same double-run byte-identity on the Vulkan-pinned wgpu backend the
    /// device runs: the cache-hit path must also produce byte-identical output
    /// there. FUSED is the on-device default the existing wgpu parity tests
    /// exercise.
    #[cfg(feature = "wgpu")]
    #[test]
    fn runtime_graph_input_memoization_is_byte_stable_on_wgpu() {
        let device = wgpu_device();
        let kind = PipelineKind::Fused;
        let raw = raw_frame_at(128, 96);
        let (pipeline, program, params, controller) =
            memoization_rig(kind, 128, 96, device, 0.5, &raw);
        let inputs = memoization_inputs(&pipeline, &params, &controller);
        let frame = pipeline.frame_tensor(&params).expect("frame");
        let (_out1, _host1, _device1) =
            assert_input_memoization_core(&program, &frame, &inputs, kind);
    }

    /// `float_target` narrows float dtypes to f16 only under fp16 and leaves
    /// int/uint dtypes untouched. Pure and hermetic: no device or backend.
    #[test]
    fn float_target_narrows_only_float_dtypes_under_fp16() {
        assert_eq!(float_target(false, DType::F32), DType::F32);
        assert_eq!(float_target(false, DType::F16), DType::F16);
        assert_eq!(float_target(true, DType::F32), DType::F16);
        assert_eq!(float_target(true, DType::F16), DType::F16);
        assert_eq!(float_target(true, DType::I32), DType::I32);
        assert_eq!(float_target(true, DType::U8), DType::U8);
    }

    /// `restore_dtype` casts f16 -> f32 under fp16 and passes values through
    /// otherwise. Runs on the hermetic ndarray device.
    #[test]
    fn restore_dtype_restores_f16_to_f32_under_fp16() {
        // The dtype DECISION is pure (the ndarray test backend cannot hold f16
        // data, so the tensor-level conversion is device-only).
        assert!(restores_to_f32(true, DType::F16));
        assert!(restores_to_f32(true, DType::F32));
        assert!(!restores_to_f32(false, DType::F16));
        assert!(!restores_to_f32(true, DType::I32));
        // Non-fp16 passthrough is observable on the CPU backend.
        let device = ndarray();
        let f32_t = Tensor::<1>::from_floats([1.0, 2.0], &device);
        let passthrough = restore_dtype(false, Value::Float1(f32_t)).expect("passthrough");
        assert_eq!(dtype(&passthrough), DType::F32);
        let int_t = Tensor::<1, burn::tensor::Int>::from_ints([1i32, 2], &device);
        let int_dtype = dtype(&Value::Int1(int_t.clone()));
        let passthrough_i = restore_dtype(true, Value::Int1(int_t)).expect("int passthrough");
        assert_eq!(dtype(&passthrough_i), int_dtype);
    }

    /// The fp16 decision: every condition is required, so a device without
    /// f16 support rolls back to f32 even when the feature is compiled in.
    #[test]
    fn fp16_runs_only_with_the_feature_on_wgpu_and_f16_support() {
        assert!(fp16_enabled(true, true, true));
        // A device that cannot run f16 kernels (no shader-f16 or no 16-bit
        // buffer storage) falls back to f32 automatically.
        assert!(!fp16_enabled(true, true, false));
        // The NdArray backend never runs fp16, even if the type table lists f16.
        assert!(!fp16_enabled(true, false, true));
        // The feature must be compiled in.
        assert!(!fp16_enabled(false, true, true));
    }
}
