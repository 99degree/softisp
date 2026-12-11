# Backend extraction plan: `cam-mnn` and `cam-onnx`

Status: draft · 2026-12-11

Should the MNN and ONNX engines leave `cam-isp` for dedicated crates? **Yes, but
the engines cannot move first.** The current dependency graph makes the naive
move circular. This document records the graph as it is, the two viable
extraction strategies, and a phased order that keeps every step buildable.

Related: [`MODULARIZATION_PLAN.md`](MODULARIZATION_PLAN.md) (M5, M8, M9, M17),
[`PLATFORM_ISOLATION.md`](PLATFORM_ISOLATION.md),
[`../api/CAM_BURN.md`](../api/CAM_BURN.md) (the existing backend-leaf precedent).

## 1. What the code looks like today

| piece | location | size | depends on |
|---|---|---|---|
| ONNX protobuf | `cam-isp/src/onnx/proto.rs` | 559 lines | nothing (pure `Vec<u8>` serialization) |
| ORT engine | `cam-isp/src/onnx/mod.rs` | 363 lines | cam-isp `engine`, `pipeline`, `controller`, `error` |
| ORT wrapper | `cam-onnx/src/lib.rs` | 282 lines | `ort`, `cam-types`, `log` |
| MNN FFI | `cam-isp/src/mnn_sys.rs` + `mnn_sys/` C++ wrapper | 1108 lines Rust + C++ | MNN headers/libs, NDK |
| MNN buffers | `cam-isp/src/mnn_buffer/` | ~3 000 lines | `libc`, memfd/CMA, cam-isp integration |
| MNN converter / pool | `cam-isp/src/mnn_converter.rs`, `mnn_session_pool.rs` | 620 lines | ONNX proto, MNN FFI, `upload_cache` |
| MNN engine | `cam-isp/src/mnnengine.rs`, `mnn/` | ~3 900 lines | controller, pipeline, blocks, tensor names, bayer planes, gpu watchdog, format convert |

Dependency edges that decide the design:

```
cam-core  ──► cam-isp        (cam-core/src/lib.rs imports cam_isp::engine + pipeline)
cam-ipa   ──► cam-isp        (features = ["mnn", "rectifier"])
anw       ──► cam-isp        (mnnengine, and registers Burn factories)
cam-burn  ──► cam-isp        (leaf backend; anw composes it)
cam-onnx  ──► (nothing yet)  (workspace member nobody depends on)
```

Inside `cam-isp`, MNN is not contained in its module: `lib.rs` registers
`MnnEngine` factories, `format_convert.rs` uses `MnnBackendType` /
`MnnInterpreterSafe`, `pipeline/snapshot.rs` restores a `MnnEngine`,
`integration.rs` uses `mnn_buffer`, and `build.rs` compiles the C++ wrapper and
links `libMNN*.so` under the `mnn` feature. The ONNX proto is imported by ~20
block modules, `mnn_converter`, and `cam-burn/src/onnx_compat.rs`.

Two facts narrow the decision:

- `OnnxEngine` is never constructed outside `onnx/mod.rs`; it is referenced
  only from comments and the registration block. `cam-onnx` already contains a
  second, generic ORT wrapper for the same dependency.
- `cam-burn` is the pattern that already works: a backend crate depends on
  `cam-isp`, and the app registers its factories. `cam-isp` does not depend on
  `cam-burn`.

## 2. Why "move the engines" is circular

The two obvious moves conflict:

1. If `cam-isp` depends on `cam-onnx` for the proto (blocks need it), then
   `cam-onnx` cannot also host `OnnxEngine`, because that engine needs
   `cam-isp`'s `IspEngine`/`IspFrame`/pipeline types. `cam-onnx → cam-isp` plus
   `cam-isp → cam-onnx` is a cycle.
2. `MnnEngine` composes ONNX from `IspBlock` chains and uses cam-isp controller
   and block types. If `cam-isp` depends on `cam-mnn` to keep selecting MNN,
   `cam-mnn → cam-isp` is again a cycle.

There are two ways out.

### Strategy A - leaf extraction (the `cam-burn` pattern)

Backends depend on `cam-isp`; the app (`cam-ipa` / `anw`) depends on the
backends and registers them. `cam-isp` stops owning MNN/ORT. No contract
inversion is required.

- Pros: incremental, mirrors an existing working backend, no `cam-core`
  restructuring.
- Cons: `cam-isp` remains the shared contract crate; backends are leaves above
  it rather than peers below it.

### Strategy B - full inversion

Move the contracts (`IspEngine`, `ProcessParams`, `IspFrame`, `IspBlock`,
`BlockOpsetMode`, errors) into `cam-core` (or a new `cam-pipeline`), then make
`cam-isp` depend on that. Backends depend on the contract crate, not on
`cam-isp`.

- Pros: matches the design principles (dependencies point inward); unlocks
  `cam-mnn`/`cam-onnx` as true peers.
- Cons: touches nearly every module in `cam-isp`; `cam-core` currently sits
  *above* `cam-isp`, so this is an inversion, not a move.

**Recommendation:** do Strategy A for MNN now, and keep Strategy B as the
follow-up that removes the last `cam-isp` dependency from the backends. A split
that removes the C++/NDK build burden from `cam-isp` is valuable even if the
backend stays a leaf above it.

## 3. Target layout

```
cam-types
cam-onnx        ONNX protobuf + generic ORT session helpers (leaf)
cam-isp         blocks, profiles, controller, CPU engine, graph composer
cam-mnn         MNN FFI/build, buffers, converter, session pool, engine
cam-burn        Burn engine
cam-ipa         IPA glue; composes/registers engines
anw             app shell
```

`cam-onnx` is deliberately below `cam-isp` (serialization), while the MNN
engine is deliberately above it (runtime backend). That is the split that
avoids the cycle.

## 4. Phases

Plan IDs extend M5/M8/M9 in [`MODULARIZATION_PLAN.md`](MODULARIZATION_PLAN.md).

| ID | Item | Acceptance |
|---|---|---|
| X1 | Agree on Strategy A for the first cut; record it here | this document reviewed |
| X2 | Move `onnx/proto.rs` into `cam-onnx` | `cam-isp` and `cam-burn` import `cam_onnx::proto`; no copy remains |
| X3 | Consolidate the two ORT wrappers | one session API in `cam-onnx`; `cam-isp` has no `ort` feature |
| X4 | Move `mnn_sys` FFI + C++ wrapper + MNN linking out of `cam-isp` | `cam-isp`'s `build.rs` never compiles MNN C++ or links `libMNN` |
| X5 | Move `mnn_buffer` (memfd/CMA) | `cam-isp` has no `mnn_buffer` module; zero-copy contract tests move with it |
| X6 | Move converter + session pool + MNN-specific format helpers | `cam-isp` has no MNN tensor conversion |
| X7 | Move `MnnEngine`, registration and snapshot restore | `cam-ipa`/`anw` depend on `cam-mnn`; `cam-isp` has no `mnn` feature |
| X8 | Stop `cam-ipa` forcing `cam-isp` features | `cargo tree -p cam-isp -e features` shows no `mnn`/`rectifier` |
| X9 | Optional: contract inversion (Strategy B) | `cam-mnn`/`cam-onnx` depend on `cam-core`, not `cam-isp` |

### X2 - ONNX proto first

The proto has no dependencies and is the most widely shared ONNX piece. Moving
it gives `cam-onnx` a real purpose and removes ONNX serialization from the ISP
core's public surface. `cam-isp` and `cam-burn` add a `cam-onnx` dependency;
`cam-onnx` stays a leaf (`cam-types`, `log`, optional `ort`).

### X3 - ORT cleanup

Keep exactly one generic session wrapper in `cam-onnx` (`OnnxSession`). The
`OnnxEngine` adapter should not move into `cam-onnx` while `cam-isp` depends on
it for the proto; either keep it in `cam-isp` as a thin adapter over
`OnnxSession`, or delete it (nothing constructs it today). If it is deleted,
drop the `ort` dependency and feature from `cam-isp` entirely.

### X4 - MNN sys/build first

This is the highest-value, lowest-coupling cut: FFI declarations, the C++
wrapper, and the `build.rs` MNN linking move to `cam-mnn`, and `cam-isp`
depends on it behind a feature. The engine can stay put for one more step.
The FFI must stay private to `cam-mnn`; `cam-isp` sees only the safe runtime
types it still needs (`MnnInterpreterSafe`, `MnnBackendType` until X6).

### X5-X7 - runtime and engine

Move the Android memory plumbing, then the converter/pool/format helpers, then
`MnnEngine`, its factory registration, and `PipelineSnapshot::restore_engine`.
Update `cam-ipa/src/engine_manager.rs`, `anw/src/app.rs`,
`anw/src/pipeline_runner.rs` and the examples to import from `cam-mnn`.
`cam-isp`'s `mnn` feature disappears, and with it the MNN branch of
`build.rs` and the `libMNN*.so` ABI copies.

### X8 - feature hygiene

`cam-ipa` currently hard-enables `mnn` and `rectifier`
(`cam-rust/cam-ipa/Cargo.toml`), which defeats the isolation for every app
build. After X7, enable `cam-mnn` from `cam-ipa`/`anw` instead, and leave
`cam-isp` feature-free.

## 5. Risks

- **Feature unification.** Cargo unifies features across the graph. If any
  crate keeps `cam-isp/mnn`, the split buys nothing. X8 is not optional.
- **`build.rs` relocation.** MNN env vars (`MNN_DIR`, `MNN_INCLUDE_DIR`,
  `MNN_LIB_DIR`, `MNN_CONVERT_DIR`, ...), NDK linking, and the ABI-directory
  copies must move verbatim, including `cargo:rerun-if-env-changed`.
- **Examples and tests.** Many `cam-isp` examples declare
  `required-features = ["mnn"]`; they either move to `cam-mnn` or stay with a
  feature that re-exports it. MNN-gated `cam-isp` tests need the same decision.
- **Snapshot and format conversion.** `pipeline/snapshot.rs` and
  `format_convert.rs` reach into MNN types; move those helpers with the
  runtime rather than duplicating them.
- **Zero-copy contract.** `mnn_buffer` (CMA/memfd) is the buffer interface
  between HAL and inference. Moving it must not change ownership or lifetime
  behaviour; move its tests with it.
- **Two ONNX worlds.** Do not end up with `cam-onnx` (ORT) and `cam-isp`
  (proto) both claiming the ONNX namespace.

## 6. Verification

- `cargo tree -p cam-isp -e features` shows no `mnn`, `ort`, or `rectifier`.
- A default `cargo build -p cam-isp` compiles no C++ and links no `libMNN`.
- `cargo test -p cam-mnn --lib`, `cargo test -p cam-onnx --lib`,
  `cargo test -p cam-isp --lib --features rectifier`.
- `cargo test -p cam-burn --lib` (it consumes the ONNX proto).
- App builds with each backend feature, then the shim APK on device.
- `./build.sh test` and the per-crate clippy gate from `AGENTS.md`.

## 7. Open questions

- Does `cam-mnn` own the Android buffer plumbing, or does that belong in
  `cam-native-android`?
- Is the ORT engine still wanted at all, or should `cam-onnx` be proto +
  generic session only?
- Should `cam-mnn` expose a narrow runtime API (`convert(bytes)`, session)
  instead of implementing `IspEngine`, with `cam-isp` keeping a thin adapter?
  That would shrink the backend's dependency on the graph layer and make
  Strategy B much cheaper.
- When does the typed ONNX IR (M17) land? Once blocks stop touching protobuf,
  the proto can move to `cam-onnx` without `cam-isp` depending on it at all.
