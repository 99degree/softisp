# cam-onnx API

ONNX Runtime wrapper for the ISP pipeline.

Crate: `cam-rust/cam-onnx` · feature flags: `ort` (default off).

```rust
pub struct OnnxSession { /* ... */ }
pub struct OnnxModelComposer;

impl OnnxSession {
    pub fn from_bytes(model_data: &[u8], name: &str) -> Result<Self, String>;
    pub fn from_file(path: &str) -> Result<Self, String>;
    pub fn run(&mut self, input_name: &str, data: &[f32], shape: &[i64]) -> Result<Vec<f32>, String>;
    pub fn run_i16(&mut self, input_name: &str, data: &[i16], shape: &[i64]) -> Result<Vec<f32>, String>;
    pub fn run_u8(&mut self, input_name: &str, data: &[u8], shape: &[i64]) -> Result<Vec<f32>, String>;
    pub fn model_name(&self) -> &str;
    pub fn input_names(&self) -> Vec<String>;
    pub fn output_names(&self) -> Vec<String>;
}

impl OnnxModelComposer {
    pub fn compose_model(
        nodes: Vec<Vec<u8>>,
        initializers: Vec<Vec<u8>>,
        input_value_infos: Vec<Vec<u8>>,
        output_value_infos: Vec<Vec<u8>>,
    ) -> Vec<u8>;
}
```

## `OnnxSession`

Loads a model from memory (`from_bytes`) or disk (`from_file`), then runs one
named input and returns the first output as `Vec<f32>`.

- `run` accepts `f32` input, `run_i16` accepts raw sensor `i16`, `run_u8`
  accepts image bytes. Each converts to an ORT tensor of the given shape and
  upcasts to `f32`.
- `input_names` / `output_names` return the session's tensor names.
- Without the `ort` feature the constructor returns
  `"ONNX Runtime not available (enable 'ort' feature)"` and the name lists are
  empty. The API is intentionally usable without ORT so callers can be
  feature-agnostic.

Only the first output is returned; a model with several outputs needs a
different accessor.

## `OnnxModelComposer`

Intended to serialize a graph from already-serialized ONNX protobuf pieces.
**It is currently a stub:** `compose_model` discards its arguments and returns
`Vec::new()`. Callers must not rely on it until it delegates to a real proto
implementation.

## Relation to `cam-isp`

`cam-isp` has its own ONNX pieces that this crate should eventually absorb:

- `cam-isp/src/onnx/proto.rs` — the working protobuf serializer used by the
  ISP blocks, `mnn_converter`, and `cam-burn`.
- `cam-isp/src/onnx/mod.rs` — an `OnnxEngine` adapter (feature `ort`) that
  wraps ORT with cam-isp pipeline types; nothing constructs it today.

Moving the proto here first, then consolidating the two ORT wrappers, is the
X2/X3 sequence in
[`../architecture/BACKEND_EXTRACTION_PLAN.md`](../architecture/BACKEND_EXTRACTION_PLAN.md).

## Testing

```bash
cargo test -p cam-onnx --lib            # no ORT required
cargo test -p cam-onnx --lib --features ort
```
