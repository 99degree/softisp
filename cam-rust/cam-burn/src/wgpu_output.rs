//! Access to the wgpu buffer behind Burn's display and input tensors.
//!
//! Burn 0.22 erases the backend at the tensor type (`BridgeTensor` →
//! `DispatchTensor`). The `extension` feature exposes that bridge, and this
//! module walks it down to the `CubeTensor` so a caller can reach the real
//! `wgpu::Buffer` without this crate leaking wgpu types.
//!
//! The `wgpu` feature enables `burn-wgpu/fusion`, so the cube backend is
//! `burn_fusion::Fusion<CubeBackend>` and the bridge yields a deferred
//! `FusionTensor`. Its stream is drained through the fusion client's resolver
//! before the buffer is read: that is what executes the fused operations and
//! materializes the inner `CubeTensor`.

use burn::prelude::{Int, Tensor};
use burn_dispatch::DispatchKindConversion;
use burn_wgpu::{CubeTensor, WgpuRuntime};
use cubecl::__private::Runtime;

use crate::telemetry;

/// The wgpu buffer holding a tensor's pixels, with the byte range it uses.
pub struct WgpuTensorBuffer {
    /// A boxed `wgpu::Buffer` clone. The receiver owns it and must reclaim it
    /// exactly once with `Box::from_raw(raw as *mut wgpu::Buffer)`.
    pub raw: u64,
    pub offset: u64,
    pub size: u64,
}

fn cube_buffer(cube: CubeTensor) -> Option<WgpuTensorBuffer> {
    // Submit anything the scheduler still holds for this tensor's stream.
    // Callers read the buffer on the same queue without a readback, and
    // unsubmitted work would leave it zeroed (a black frame). The flush wall
    // is the phase-1 submit proxy: it folds into `fwd_ms` (design §2.3 —
    // cam-burn has no single submit call to time).
    let flush = telemetry::bracket();
    let flushed = cube.client.flush();
    if let Some(start) = flush {
        telemetry::note_flush(start.elapsed().as_nanos() as u64);
    }
    flushed.ok()?;
    let resource = cube
        .client
        .get_resource::<<WgpuRuntime as Runtime>::Server>(cube.handle.clone())
        .ok()?;
    let resource = resource.resource();
    Some(WgpuTensorBuffer {
        raw: Box::into_raw(Box::new(resource.buffer.clone())) as u64,
        offset: resource.offset,
        size: resource.size,
    })
}

/// The wgpu buffer backing `tensor`, if it runs on the wgpu backend.
pub fn wgpu_tensor_buffer(tensor: Tensor<4>) -> Option<WgpuTensorBuffer> {
    let dispatch = tensor.into_dispatch();
    let backend = <burn::tensor::DispatchTensor as DispatchKindConversion<
        burn_dispatch::backends::Cube,
    >>::try_into_backend(dispatch)
    .ok()?;
    let fused = backend.float();
    // Clone the client handle first: `resolve_tensor_float` takes the tensor by
    // value, and reading `fused.client` at the call site would keep a borrow of
    // `fused` alive across that move (E0505). The client is an Arc-like handle,
    // so the clone is cheap.
    let client = fused.client.clone();
    let cube = client.resolve_tensor_float::<burn_wgpu::CubeBackend>(fused);
    cube_buffer(cube)
}

/// The wgpu buffer backing an integer `tensor`, if it runs on the wgpu backend.
pub fn wgpu_tensor_buffer_int(tensor: Tensor<4, Int>) -> Option<WgpuTensorBuffer> {
    let dispatch = tensor.into_dispatch();
    let backend = <burn::tensor::DispatchTensor as DispatchKindConversion<
        burn_dispatch::backends::Cube,
    >>::try_into_backend(dispatch)
    .ok()?;
    let fused = backend.int();
    // See `wgpu_tensor_buffer`: clone the client handle so the resolve's
    // by-value tensor move does not overlap a borrow of `fused`.
    let client = fused.client.clone();
    let cube = client.resolve_tensor_int::<burn_wgpu::CubeBackend>(fused);
    cube_buffer(cube)
}
