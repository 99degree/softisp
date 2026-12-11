# cam-burn API

The Burn engine is the app's default inference path. It runs the neural ISP
controller (a Burn model imported from ONNX once, then committed as Rust +
BurnPack weights) and the pixel pipeline on Burn tensors.

Crate: `cam-rust/cam-burn` · feature flags: `vulkan`, `wgpu`, `onnx-import` ·
backend priority: 100 (higher than MNN's 99 and the CPU engine's 70).

## Public surface

```rust
pub mod engine;
pub mod error;
pub mod features;
pub mod model;
pub mod onnx_compat;

pub use engine::{register_factories, BurnBackend, BurnEngine};
pub use error::BurnEngineError;
pub use features::{RectifierFeatures, HISTOGRAM_LEN, METADATA_LEN};
pub use model::{IspRectifier, RectifierConfig, RectifierOutput};
```

`pipeline` and `pipeline_support` are crate-private: the generated models and
the tensor bookkeeping are an implementation detail behind `BurnEngine`.

## `BurnBackend`

| variant | id | device | feature |
|---|---|---|---|
| `Cpu` | `burn_cpu` | `Device::ndarray()` | always |
| `Vulkan` | `burn_vulkan` | `Device::vulkan(...)` | `vulkan` |
| `Wgpu` | `burn_wgpu` | `Device::wgpu(...)` | `wgpu` |

`Cpu` is the portable host fallback used on the Termux/Android host.

`Vulkan` is the native SPIR-V path. It requires a Vulkan 1.2 device with
buffer device address; the Adreno 618 on the target device is Vulkan 1.1 (it
advertises the `VK_KHR_buffer_device_address` extension, but the native
storage path still crashes), see
[`../isp/20261212-burn-vulkan-device-test.md`](../isp/20261212-burn-vulkan-device-test.md).

`Wgpu` is the portable wgpu/WGSL path. The `wgpu` feature enables the
`burn/webgpu` runtime, but the device is created with `Device::wgpu` so wgpu
selects the platform API (Vulkan on Android) instead of the browser-only
WebGPU pin. It works on the Adreno 618. WGSL has no `u8` storage type, so GPU
quantization is disabled for this backend.

When both GPU features are compiled, only `burn_wgpu` is registered.

## `BurnEngine`

```rust
impl BurnEngine {
    pub fn new(backend: BurnBackend) -> Self;
    pub fn backend(&self) -> BurnBackend;
    pub fn share_controller(&mut self, controller: &Arc<Mutex<IspController>>);
    pub fn set_stats_enabled(&mut self, enabled: bool);
}
```

`BurnEngine` implements `IspEngine`:

- `build(head, aux_blocks, warp_block, opset_version)` compiles the chain into
  a `BurnPipeline` and instantiates `IspRectifier`. The app builds the FUSED
  profile with fused `isp.*` ops, so `build` retargets every block to
  `BlockOpsetMode::Primitive` before matching the committed models. A GDC
  warp block is rejected (`IspError::Unsupported`).
- `process(&ProcessParams)` runs the controller, applies the tuned parameters
  to the pixel pipeline, updates the shared controller from the stats, and
  returns an `IspFrame` carrying `aux` (channel means, tone stats, WB gains,
  histogram, zone stats, calibration), the applied `IspParams`, per-phase
  timings, and external AHB output when `output_buffer`/`output_ahb` is set.
- `controller()` exposes the shared `Arc<Mutex<IspController>>`.

Two engines run ping-pong in the app: only the measuring one calls
`set_stats_enabled(true)`; the other consumes the controller state without
updating it. `share_controller` gives both engines the same controller.

`register_factories()` registers `burn_cpu` plus the compiled GPU backend
(`burn_vulkan` or `burn_wgpu`) in the global engine registry. Registration is
opt-in; once registered, `select_engine()` prefers Burn.

## Feature vector and model

`RectifierFeatures::from_frame(params, controller)` builds the model input:

- `histogram: [f32; 256]` (`HISTOGRAM_LEN`) from the controller's ready stats
  slot, or luminance counts of the raw buffer when no stats are ready;
- `metadata: [f32; 52]` (`METADATA_LEN`) following the
  `isp-rectifier` training layout (CCT, AWB, brightness, contrast, noise,
  VCM, exposure/ISO, ...). Dimensions with no runtime metric keep their
  training defaults.

`IspRectifier::new(RectifierConfig { device })` loads the committed model
(`fusedispcontroller_light`) and `infer()` returns a `RectifierOutput`:

| field | length | activation |
|---|---|---|
| `wb` | 3 | `exp(clamp(x, -3, 3))`, clamped to `[0.2, 5.0]` |
| `ccm` | 9 | clamped to `[-3, 3]` |
| `tone` | 7 | sigmoid |
| `zoom` | 1 | clamped zoom factor |

Conversions: `to_isp_params(base)`, `to_isp_tone_params(base)` and
`to_process_tone_params(base)`.

## Guards

The neural output is sanitised before it becomes parameters:

- `cam_isp::ccm_engine::sanitize_ccm` always runs;
- `validated_ccm` accepts a CCM only when every row sums to `0.5..=1.5` and
  every entry is finite and `|x| <= 2`, then normalises each row. Otherwise
  the controller's CCM, AWB and tone are used (the committed model's CCM head
  is currently degenerate);
- `normalize_wb` divides by green and falls back to `[1, 1, 1]`;
- `cam_isp::controller::guard_awb_gains` applies the register range and
  CCT cap.

## Error type

```rust
pub enum BurnEngineError {
    NotBuilt,
    InvalidInput(String),
    Backend(String),
}
```

`onnx_compat` exposes the ONNX protobuf helpers used when regenerating the
committed models (`onnx-import` feature): field parsing/writing, squeeze-axis
lifting, concat-shape lifting, bool comparison casting, and graph-output
selection.

## Testing

```bash
cargo test -p cam-burn --lib
cargo test -p cam-burn --features wgpu --lib      # ignored GPU test: -- --ignored
cargo test -p cam-burn --features vulkan --lib    # needs Vulkan 1.2 + BDA
```
