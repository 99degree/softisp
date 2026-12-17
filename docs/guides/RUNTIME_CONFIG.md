# Runtime configuration

Every runtime feature flag resolves through `runtime_config::Flag`:

1. **Environment variable** — host tests and shell launches.
2. **Android system property** — set on the device with `setprop`, read with
   `getprop`.
3. **Marker file** under `/sdcard/download/` — the legacy mechanism, still
   honoured.

The first source that defines the flag wins. Values `0`, `off`, `false` and
`no` (case-insensitive, trimmed) disable a flag; any other value enables it.
An absent flag is disabled.

## On-device toggles

Properties live under `debug.softisp.*`. For example, to disable the input
AHB path and turn on verbose AHB diagnostics:

```bash
adb shell setprop debug.softisp.input_ahb_off 1
adb shell setprop debug.softisp.verbose 1
adb shell getprop debug.softisp.input_ahb_off
```

A `setprop` takes effect the next time the app starts (each consumer reads its
flag once and caches it). Set a property back to `0` to restore the default.
The app logs every resolved flag at startup:

```
runtime flags: input_ahb=- input_ahb_off=1 eis=- burn_gpu_ahb_off=- ...
```

The same values can be set from Termux when the shell UID is allowed to write
the property, or through the legacy marker files:

```bash
touch /sdcard/download/softisp-input-ahb-off
```

## Flags

| app flag | env var | property | marker |
|---|---|---|---|
| `input_ahb` | `SOFTISP_INPUT_AHB` | `debug.softisp.input_ahb` | `softisp-input-ahb-on` |
| `input_ahb_off` | `SOFTISP_INPUT_AHB_OFF` | `debug.softisp.input_ahb_off` | `softisp-input-ahb-off` |
| `eis` | `SOFTISP_EIS` | `debug.softisp.eis` | `softisp-eis-on` |
| `burn_gpu_ahb_off` | `SOFTISP_BURN_GPU_AHB_OFF` | `debug.softisp.burn_gpu_ahb_off` | `softisp-burn-gpu-ahb-off` |
| `burn_gpu_input_off` | `SOFTISP_BURN_GPU_INPUT_OFF` | `debug.softisp.burn_gpu_input_off` | `softisp-burn-gpu-input-off` |
| `burn_surface` | `SOFTISP_BURN_SURFACE` | `debug.softisp.burn_surface` | `softisp-burn-surface` |
| `output_ahb` | `SOFTISP_OUTPUT_AHB` | `debug.softisp.output_ahb` | — |
| `output_ahb_off` | `SOFTISP_OUTPUT_AHB_OFF` | `debug.softisp.output_ahb_off` | `softisp-output-ahb-off` |
| `ahb_cpu_heap` | `SOFTISP_AHB_CPU_HEAP` | `debug.softisp.ahb_cpu_heap` | `softisp-ahb-cpu-heap` |
| `raw_ahb_skip_cpu` | `SOFTISP_RAW_AHB_SKIP_CPU` | `debug.softisp.raw_ahb_skip_cpu` | `softisp-raw-ahb-skip-cpu` |
| `burn_warm_up` | `SOFTISP_BURN_WARM_UP` | `debug.softisp.burn_warm_up` | `softisp-burn-warm-up` |
| `engine` | `SOFTISP_ENGINE` | `debug.softisp.engine` | — |
| `verbose` | `SOFTISP_VERBOSE` | `debug.softisp.verbose` | `softisp-verbose` |

The Burn surface presentation path is on by default. Marker files can only
turn a flag on, so its off switch is checked directly: create
`/sdcard/download/softisp-burn-surface-off` to fall back to the AHB output
path.

### Choosing the ISP engine
`engine` takes a name instead of on/off: `burn`, `tract`, `mnn`, `cpu`,
`vulkan`, or `auto` (the default, highest priority first). Every engine
library staged by the shim is registered at startup, so one core image can run
any backend the device has:

```bash
adb shell setprop debug.softisp.engine tract   # or: SOFTISP_ENGINE=tract
```

If the preferred engine cannot build the pipeline, the next engine by
priority is tried. The startup log names the choice
(`ISP engine: <backend>`) and the candidates it fell back through.

## Engine flags

These are read inside `cam-isp` / `cam-burn` through the same mechanism:

| flag | env var | property |
|---|---|---|
| Upload dedup | `SOFTISP_CACHE_ON` | `debug.softisp.cache_on` |
| Upload trace | `SOFTISP_CACHE_TRACE` | `debug.softisp.cache_trace` |
| MNN AHB input rebind | `SOFTISP_MNN_AHB_INPUT` | `debug.softisp.mnn_ahb_input` |
| Direct Vulkan mode | `SOFTISP_DIRECT_VULKAN_MODE` | `debug.softisp.direct_vulkan_mode` |
| Burn rectifier stride | `SOFTISP_BURN_RECTIFIER_STRIDE` | `debug.softisp.burn_rectifier_stride` |
| Burn stats stride | `SOFTISP_BURN_STATS_STRIDE` | `debug.softisp.burn_stats_stride` |
| Burn runtime graph | `SOFTISP_BURN_RUNTIME_GRAPH` | `debug.softisp.burn_runtime_graph` |

The Burn runtime graph (executing the ONNX graph lowered at launch instead of
the generated Rust models) is on by default when cam-burn is built with the
`burn-runtime-graph` feature. Set the flag to `0` to run the generated models
for one launch without rebuilding.

## Code layout

- `cam-rust/cam-isp/src/runtime_config.rs` — the `Flag` type and the Android
  property reader (`__system_property_get` through `libc`).
- `anw/src/runtime_config.rs` — the app flag table and the startup dump.
- Consumers never touch `std::env` or marker files directly; they hold a
  `Flag` and call `enabled()` / `value()`.
