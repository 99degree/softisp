# Platform and feature isolation

## Principle

Core crates must not care about platform, target, feature flags or build
environment. When a concern is platform- or backend-specific, it lives in its
own crate:

- Linux/Android specifics → `cam-hal-linux` / `cam-hal-android`
- MNN backend → a dedicated engine crate
- Vulkan backend → a dedicated engine crate
- Burn backend → `cam-burn` (already separate)

Everything above the platform crates stays independent, so a single compiled
`cam-isp` rlib serves every app flavour and only the leaf engine crates and the
final link differ.

## Current state

`cam-isp` is the hub and carries six features:

| feature | `cfg` sites | what it pulls in |
|---|---|---|
| `mnn` | 98 | MNN engine, FFI, session pool, converter, C++ build |
| `rectifier` | 22 | `isp-rectifier` |
| `ort` | 7 | ONNX Runtime inference |
| `direct_vulkan` | 4 | direct Vulkan engine |
| `mnn_buffer` | 2 | MNN buffer helpers |
| `cabi` | 1 | C ABI surface |

It also has 21 `cfg(target_os = ...)` sites (`linux` 17, `android` 4), a
`build.rs` that compiles C++ with `cc`, and optional dependencies on
`isp-rectifier` and `ort`.

Dependencies force feature sets from outside:

- `cam-ipa` declares `cam-isp = { features = ["mnn", "rectifier"] }`, so every
  app build compiles MNN even when the app selects Burn.
- `anw` adds `burn`, `direct_vulkan` or `mnn` on top.
- Tests choose their own set (`--features rectifier`, `"rectifier mnn"`).
- CI also builds `--all-features` and `--release`.

Each combination is a different Cargo unit for `cam-isp` and everything above
it, which is why alternating targets rebuilds the world (see
`docs/build/UNIFIED_BUILD.md`).

## Proposed crate graph

```
cam-types
cam-hal                 (traits)
cam-isp                 (blocks, pipeline, controller, profile, CPU engine)
  ├─ cam-mnn            (MNN engine, mnn_sys FFI, session pool, ONNX→MNN, cc build)
  ├─ cam-vulkan         (direct Vulkan engine + loader binding)
  ├─ cam-onnx           (ORT inference path; `ort` moves here)
  ├─ cam-burn           (Burn engine + neural rectifier controller)
  ├─ cam-hal-linux
  └─ cam-hal-android
cam-core                (orchestration, no platform feature)
anw                     (app shell; features pick which engine crates to link)
```

`cam-isp` ends with **no features, no optional dependencies and no platform
`cfg`**. Feature flags survive only in leaf crates and the app shell, where
they select whole crates rather than recompiling the core.

## Migration order

Each step is a standalone changeset that must pass the CI gate:

1. **`cam-vulkan`** – move `direct_vulkan.rs` and its loader binding. Four
   `cfg` sites; proves the pattern with the smallest blast radius.
2. **`cam-onnx`** – move the `ort` inference path out of `cam-isp`.
3. **`cam-burn`** – move the rectifier controller surface (and the
   `isp-rectifier` dependency) into the neural engine crate.
4. **Platform sweep** – move the remaining `target_os` code into `cam-hal-*`
   or a small platform shim.
5. **`cam-mnn`** – move `mnnengine`, `mnn_sys`, the session pool, the
   converter and the C++ `build.rs`. Largest step, do it last.
   **(done — backend extraction C1-C3, 2026-12-21; see
   [`BACKEND_EXTRACTION_PLAN.md`](BACKEND_EXTRACTION_PLAN.md) §9.9)**
6. **`cam-ipa`** – stop hard-enabling `cam-isp` features; depend on the engine
   crates it actually needs.

## Acceptance

- `cargo tree -p cam-isp -e features` shows no optional features.
- `cargo build -p cam-isp` produces the same rlib for the shim, the full APK
  and the test targets; only leaf crates and the final link differ.
- Platform crates are the only ones with `cfg(target_os)`.
