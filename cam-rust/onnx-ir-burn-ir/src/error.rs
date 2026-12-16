use thiserror::Error;

/// Why an ONNX graph could not be lowered onto Burn IR.
#[derive(Debug, Error)]
pub enum LowerError {
    /// The operator has no lowering yet.
    #[error("unsupported ONNX operator `{op}` at node `{node}`")]
    UnsupportedOp {
        /// ONNX node name.
        node: String,
        /// ONNX operator name.
        op: String,
    },

    /// A node input referenced a value that was never produced.
    #[error("value `{name}` is used before it is produced")]
    UnknownValue {
        /// ONNX value name.
        name: String,
    },

    /// A required node input is missing.
    #[error("node `{node}` is missing input {index}")]
    MissingInput {
        /// ONNX node name.
        node: String,
        /// Input position.
        index: usize,
    },

    /// Burn IR needs a concrete shape, but the graph only inferred a rank.
    #[error("argument `{name}` ({ty}) has no static shape")]
    DynamicShape {
        /// ONNX value name.
        name: String,
        /// Debug rendering of the `ArgType`.
        ty: String,
    },

    /// Host-side or exotic argument kinds (shape arrays, native scalars) are
    /// not lowered yet.
    #[error("argument `{name}` has unsupported type {ty}")]
    UnsupportedType {
        /// ONNX value name.
        name: String,
        /// Debug rendering of the `ArgType`.
        ty: String,
    },

    /// The operator is known, but this particular configuration is not.
    #[error("node `{node}`: {message}")]
    Invalid {
        /// ONNX node name.
        node: String,
        /// What is not supported.
        message: String,
    },
}
