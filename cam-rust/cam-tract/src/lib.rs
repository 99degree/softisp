//! tract-backed inference engine for the SoftISP pipeline.
//!
//! The engine runs the ONNX graph a block chain composes on the CPU with
//! tract. It can be built as `libcam_tract.so` and loaded by a host that does
//! not link it (see [`ffi`]).

pub mod engine;
pub mod ffi;

pub use engine::{TractEngine, TRACT_PRIORITY};
