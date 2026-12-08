# Unified local build (shared artifacts)

## Problem

Alternating between the ISP/test target (`cam-isp`, `cam-burn`, ...) and the
app target (`softisp-anw`) forced a complete rebuild. On the phone one
`cargo test -p softisp-anw --lib` spent **161 minutes compiling** while the 67
tests themselves ran in **0.04 s**.

Cargo keys every artifact on:

- target directory and target triple,
- enabled features (per package, after unification),
- profile (`dev`, `test`, `release`, ...),
- `RUSTFLAGS` / `CARGO_ENCODED_RUSTFLAGS`,
- environment variables a build script declares with `rerun-if-env-changed`
  (`CC`, `AR`, linker, ...).

`cargo-apk2` builds with `--target aarch64-linux-android`, its own link
arguments and its own NDK `CC`/`AR`. A plain `cargo test` used a different
target directory (`target/debug` vs `target/aarch64-linux-android/debug`) and,
where the directory matched, different rustflags - so nothing was reused.

## Design

`scripts/build-env.sh` exports the same knobs for every local invocation on
Termux:

- `CARGO_BUILD_TARGET=aarch64-linux-android` (the host is already that triple
  on Termux, so tests still run natively),
- the NDK linker/`AR` and the `CC_aarch64-linux-android`-style variables that
  `cargo-apk2` sets (hyphenated names are applied through `softisp_cargo`),
- `CARGO_ENCODED_RUSTFLAGS` with apk2's link arguments.

`build.sh` sources it and is the single entry point:

```bash
./build.sh test     # light functional unit tests (default tier)
./build.sh test-all # same selection, including #[ignore]d heavy/bench tests
./build.sh check    # cargo check with the unified environment
./build.sh app      # camera APK via cargo apk2
./build.sh shim     # shim APK
./build.sh core     # rebuild + push the core runtime library
./build.sh deploy   # core + reload the installed shim app
./build.sh fmt      # formatting gate
./build.sh lint     # clippy for cam-isp (rectifier)
```

`test` runs one Cargo invocation with one feature set:

```
cargo test -p cam-types -p cam-hal -p cam-core -p cam-onnx -p cam-motion \
           -p cam-isp -p cam-burn --lib --no-fail-fast \
           --features cam-isp/rectifier
```

`cam-isp` therefore has the same `rectifier` feature in the test and app
selections, and `cam-burn`, `burn` and their dependencies are shared. Only the
final link (test harness vs `libsoftisp.so`) differs.

The `test` profile also compiles dependencies at `opt-level = 0`
(`[profile.test.package."*"]`): test binaries are short-lived and Burn's
dependency graph dominates build time.

## Limits

- Toggling an extra feature (`direct_vulkan`, `burn_vulkan`, `mnn`) still
  rebuilds the affected part of the graph. Keep one feature set per session,
  or use a separate `CARGO_TARGET_DIR` when alternating often.
- `burn_vulkan` pulls the wgpu/CubeCL stack; its first build is ~9 minutes even
  on a fast host.
- Off Termux, `build-env.sh` is a no-op and `build.sh` behaves like plain
  Cargo.
