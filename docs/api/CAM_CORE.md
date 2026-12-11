# cam-core API

Application-level glue between the camera adapter and the ISP engine.

Crate: `cam-rust/cam-core` · feature flags: `android`.

```rust
pub mod debug;
pub mod hal_bridge;
pub mod logger;
pub mod pipeline;

pub struct ApplicationHolder {
    pub isp_pipeline: Arc<Mutex<Option<Box<dyn IspEngine>>>>,
    pub camera_adapter: Arc<Mutex<Option<Box<dyn ICameraAdapter>>>>,
}
```

## `ApplicationHolder`

Owns the selected ISP engine and the camera adapter for an application.

- `new()` / `default()` create an empty holder.
- `init_pipeline()` calls `cam_isp::engine::select_engine()` once and stores
  the result; an already-initialised holder is left alone.
- `set_camera_adapter(adapter)` installs the HAL adapter.
- `process_frame(width, height, stride, buf, sensor_max, target_width)`
  builds a `ProcessParams` and runs one frame through the selected engine
  (`None` if no engine is installed).

Note: this crate currently depends on `cam-isp`, not the other way round. The
backend extraction plan's Strategy B proposes inverting that so the contracts
(`IspEngine`, `ProcessParams`, `IspFrame`) live here or in a dedicated
`cam-pipeline` crate; see
[`../architecture/BACKEND_EXTRACTION_PLAN.md`](../architecture/BACKEND_EXTRACTION_PLAN.md).

## `pipeline`

```rust
pub struct PipelineConfig {
    pub target_width: u32,   // default 1280
    pub opset_version: i64,  // default 16
    pub bayer_pattern: i32,  // default 2 (GBRG)
}

pub struct PipelineManager { pub config: PipelineConfig, /* ... */ }

impl PipelineManager {
    pub fn new(config: PipelineConfig) -> Self;
    pub fn build_default_chain(&mut self) -> Result<(), String>;
    pub fn get_head(&mut self) -> Option<Box<dyn IspBlock>>;
    pub fn get_blocks(&mut self) -> Vec<Box<dyn IspBlock>>;
}
```

`build_default_chain` builds
`RawInput → Normalize → Cfa → Blc → BayerWb → Demosaic → Ccm → Tone → Display`.
`get_head` removes and returns the first block; `get_blocks` takes the rest.
The chain is consumed, so a manager builds once and hands the pieces to an
engine.

## `hal_bridge`

```rust
pub type FrameProcessor =
    Arc<dyn Fn(&[u8], u32, u32, i32) -> Result<Vec<u8>, String> + Send + Sync>;

pub fn create_isp_processor(width: u32, height: u32, target_width: u32)
    -> Result<FrameProcessor, cam_isp::error::IspError>;

#[cfg(feature = "android")]
pub fn attach_isp_to_android_adapter(
    adapter: &mut cam_hal_android::adapter::AndroidCameraAdapter,
    width: u32, height: u32, target_width: u32,
) -> Result<(), String>;
```

`create_isp_processor` builds the same default chain, selects an engine,
calls `engine.build(head, aux, None, 21)`, and returns a thread-safe closure
that locks the engine, processes a frame with `sensor_max = 65535.0`, and
returns the output bytes. `attach_isp_to_android_adapter` installs that
closure into the Android adapter (only with the `android` feature).

## `logger`

```rust
pub fn init_logger(verbose: bool);
pub fn init_logger_with_tag(verbose: bool, tag: &str);
```

Initialize the logger once: `verbose` selects `Debug`, otherwise `Info`. With
the `android` feature it uses `android_logger` with the given tag; otherwise it
uses `env_logger` with millisecond timestamps (the tag is ignored).

## `debug`

```rust
pub struct DebugService;
impl DebugService {
    pub fn new() -> Self;
    pub fn log_frame_stats(&self, frame_number: u64, width: u32, height: u32, processing_ms: f64);
}
```

Minimal frame-stat logging helper.

## Testing

```bash
cargo test -p cam-core --lib
cargo test -p cam-core --lib --features android   # needs the Android target
```
