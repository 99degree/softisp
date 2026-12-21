# Controller API — Unified ISP Parameter Prediction

## Overview

The Controller API provides a unified interface for ISP parameter prediction. It supports both rule-based and neural network controllers, allowing runtime switching and fallback mechanisms.

## Architecture

```
┌─────────────────────────────────────────────────────────────────┐
│                    ControllerApi Trait                           │
├─────────────────────────────────────────────────────────────────┤
│  fn analyze_and_update(&mut self, frame: &IspFrame) -> IspParams│
│  fn has_model(&self) -> bool                                    │
│  fn load_model(&mut self, path: &str) -> bool                  │
│  fn last_params(&self) -> Option<&IspParams>                   │
└─────────────────────────────────────────────────────────────────┘
                            │
                            ▼
                    ┌───────────────┐
                    │   Controller  │ (enum)
                    └───────┬───────┘
                            │
            ┌───────────────┼───────────────┐
            ▼                               ▼
    ┌───────────────┐               ┌───────────────┐
    │  RuleBased    │               │    Neural     │
    │(IspController)│               │(NeuralCtrl)   │
    ├───────────────┤               ├───────────────┤
    │ • Rule-based  │               │ • ONNX model  │
    │ • 3A heuristics│              │ • 267→20 MLP  │
    │ • Always works│               │ • Fallback    │
    └───────────────┘               └───────────────┘
```

## Canonical Parameter & Metadata Flow

Model (training) parameters are **never used directly**. They are read,
processed, and sanitized first, then written into the frame struct as
metadata. The canonical flow — shared by the `mnn_vulkan` and `burn_cpu`
engines — is:

```
frame N inference ──► per-frame metadata (IspFrame.aux)
                      channel_means, tone_stats, histogram, zone_stats, wb
        │
        ▼
IspController (base) + NeuralController (addition)
        │  running contract — running average / EMA over frames:
        │    avg_r/avg_b (AWB), smoothed_ccm, ae_state.smoothed_*,
        │    tone EMAs. WB/AWB/CCM and possibly many more algos are
        │    kept here — simple running avg or a better algo.
        ▼
guard layer — applied AFTER the running contract:
        │    ccm_engine::sanitize_ccm     CCM invariants (row sums,
        │                                  off-diagonal/diagonal bounds)
        │    controller::guard_awb_gains  register range [0.1,5.0],
        │                                  CCT-capped B, reference G=1
        │    sanitize_tone                tone bounds
        │  — limits invariant violations AND rapid value changes
        ▼
stored in TWO places:
  1. per-frame metadata — the frame struct plus the triple-buffered
     RollingStats ready slot: the current frame's tensor input
  2. running-analysis state — the controller's smoothed fields,
     referenced by the pipeline manager summarize for subsequent frames
        ▼
engines adapt the same metadata → set tensor input the same way:
     mnn_vulkan — ProcessParams (ccm_matrix / awb / bayer / tone) or the
                  ControllerState snapshot (cam-mnn/src/engine/)
     burn_cpu   — features.rs reads the same ready slot + controller
                  state; its predictions pass the SAME guards again
                  before becoming params
```

Guard entry points — every summarize point that turns a model
prediction into params goes through one of these:

| Guard | Callers |
|-------|---------|
| `ccm_engine::sanitize_ccm` | `IspController::update_from_hardware`, AWB CCT path (`controller_awb.rs`), `NeuralController::params_from_optimized`, cam-burn `predict()` |
| `controller::guard_awb_gains` | `IspController::set_onnx_awb_gains` (then EMA-smoothed), `NeuralController::params_from_optimized`, cam-burn `predict()` |
| `sanitize_tone` | controller tone update (`controller_tone.rs`) |

Consequently both engines only ever see guarded parameters: raw model
head outputs (WB / CCM / tone / zoom) are clamped to the same
invariants the rule-based path maintains (`IspParams.wb.g = 1.0`,
row-sum-1 CCM, bounded tone), and the controller's running-contract
layer smooths them over time. Findings and verification:
[`docs/isp/20261210-burn-vulkan-vs-mnn.md`](../isp/20261210-burn-vulkan-vs-mnn.md)
(Diagnoses 4–5).

## Usage Examples

### Basic Usage

```rust
use cam_isp::controller_api::{Controller, ControllerApi};

// Create controller (default: neural with fallback)
let mut controller = Controller::neural();

// Process frame
let frame = IspFrame { ... };
let params = controller.analyze_and_update(&frame);

// Apply to pipeline blocks. BayerWbBlock takes four plane-ordered gains,
// not three RGB gains; use gains_by_plane() for GRBG/GBRG/BGGR sensors.
let wb_planes = cam_isp::bayer_planes::gains_by_plane(
    &[params.wb.r, params.wb.g, params.wb.b],
    bayer_pattern,
);
bayer_wb_block.set_gains(wb_planes[0], wb_planes[1], wb_planes[2], wb_planes[3]);
ccm_block.set_matrix(&params.ccm.matrix);
tone_block.set_contrast(params.tone.contrast);
```

### Load Neural Model

```rust
// Load INT8 quantized model
if controller.load_model("model_int8.onnx") {
    println!("Neural model loaded successfully");
} else {
    println!("Using rule-based fallback");
}
```

### Switch Controllers

```rust
// Switch to rule-based
controller = Controller::rule_based();

// Switch to neural
controller = Controller::neural();

// Check which is active
if controller.has_model() {
    println!("Neural model active");
} else {
    println!("Rule-based active");
}
```

### Generic Code with Trait

```rust
fn process_frame<C: ControllerApi>(controller: &mut C, frame: &IspFrame) -> IspParams {
    controller.analyze_and_update(frame)
}

// Works with any controller type
let mut rule_based = Controller::rule_based();
let mut neural = Controller::neural();

let params1 = process_frame(&mut rule_based, &frame);
let params2 = process_frame(&mut neural, &frame);
```

## Controller Types

### RuleBased (IspController)

Rule-based controller using traditional 3A algorithms:
- Auto-exposure based on luminance histogram
- Auto-white-balance using gray world assumption
- Auto-focus using contrast measurement

**Pros:**
- Always works (no dependencies)
- Fast (< 0.1ms)
- Deterministic

**Cons:**
- Heuristic-based
- May not optimal for all scenes

### Neural (NeuralController)

Neural network controller using distilled model:
- Input: 267 dims (256 histogram + 11 metadata)
- Output: 20 dims (3 WB + 9 CCM + 7 tone + 1 zoom)
- Architecture: MLP (256→128→64→32) + 4 heads

**Pros:**
- Learned from data
- Optimized for quality
- Handles complex scenes

**Cons:**
- Requires model file
- Falls back to rule-based on failure

## Model Specification

| Aspect | Value |
|--------|-------|
| Input | 267 dims (256 histogram + 11 metadata) |
| Output | 20 dims (3 WB + 9 CCM + 7 tone + 1 zoom) |
| Size | 0.6 MB (INT8), 2.1 MB (FP32) |
| Latency | 1.2 ms (INT8), 3.2 ms (FP32) |

See [MODEL_SPECIFICATION.md](../../isp-rectifier/MODEL_SPECIFICATION.md) for details.

## Integration with UnifiedPipeline

```rust
use cam_isp::unified_pipeline::UnifiedPipeline;

// Create pipeline
let mut pipeline = UnifiedPipeline::new(config)?;

// Load neural model at runtime
pipeline.load_model("model_int8.onnx");

// Process frame (uses neural if available, else rule-based)
let output = pipeline.process(&raw_data, width, height)?;

// Switch controller
pipeline.use_rule_based_controller();  // disable neural
pipeline.use_neural_controller();      // re-enable neural
```

## Fallback Chain

When neural model fails, the system falls back:

1. **Neural inference** → Try ONNX model
2. **Last good params** → Use previous successful parameters
3. **Rule-based** → Use IspController heuristics
4. **Defaults** → Use factory default parameters

## Temporal Smoothing

Both controllers apply temporal smoothing to prevent flickering:

```rust
// Smoothing formula
params_t = 0.7 × params_{t-1} + 0.3 × params_t
```

This blends 70% of the previous frame's parameters with 30% of the new computation.

## Performance

| Metric | RuleBased | Neural (INT8) | Neural (FP32) |
|--------|-----------|---------------|---------------|
| Latency | < 0.1 ms | 1.2 ms | 3.2 ms |
| Memory | 0 MB | 0.6 MB | 2.1 MB |
| Accuracy | Baseline | +15% | +20% |

## Testing

Run controller tests:

```bash
cargo test -p cam-isp --lib controller_api
```

Tests cover:
- Rule-based controller
- Neural controller with fallback
- Model loading
- Parameter access
- Generic trait usage
