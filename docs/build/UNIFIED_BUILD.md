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

## Unit identity: what makes Cargo reuse an artifact

Every build unit is keyed on all of:

| input | examples in this repo |
|---|---|
| package + target | `cam-isp` lib, `softisp-anw` cdylib, `softisp-shim` cdylib, each test harness |
| profile | `dev`, `test`, `release` |
| features (after unification) | `rectifier`, `mnn`, `direct_vulkan`, `burn`, `burn_vulkan`, `ort` |
| target triple | host (`target/debug`) vs `--target aarch64-linux-android` (`target/aarch64-linux-android/debug`) |
| `RUSTFLAGS` | `cargo-apk2` adds `-Clink-arg=--target=...` and a `-L` path |
| build-script env | `CC_aarch64-linux-android`, `AR_...`, `CFLAGS_...`, linker |
| profile settings | `opt-level`, `debug`, `codegen-units`, `panic` |

Any difference creates a new unit, and a changed unit invalidates every unit
that depends on it. `cam-isp` sits under `cam-burn`, `cam-core`, `cam-ipa`,
`softisp-anw` and `softisp-shim`, so one feature flip there recompiles almost
everything.

Concrete worlds in this repository:

| invocation | triple dir | cam-isp features | rustflags | NDK env | profile |
|---|---|---|---|---|---|
| `cargo test -p cam-isp --lib --features rectifier` | `target/debug` | rectifier | default | default | test |
| `cargo test -p cam-isp --lib` | `target/debug` | none | default | default | test |
| `cargo test -p cam-mnn --lib` | `target/debug` | n/a — MNN is the `cam-mnn` crate post-extraction | default | default | test |
| `cargo test -p cam-burn --lib` | `target/debug` | depends on unification | default | default | test |
| `cargo apk2 build -p softisp-anw` | `target/aarch64-linux-android/debug` | rectifier | apk2 link args | NDK | dev |
| `cargo apk2 build -p softisp-anw --features direct_vulkan` | same | rectifier+direct_vulkan | same | NDK | dev |
| `cargo apk2 build -p softisp-shim` | same | whatever the shim enables | same | NDK | dev |
| `cargo build -p softisp-anw --features burn_vulkan` | host dir | rectifier | default | default | dev |
| CI `--all-features`, `--release` | separate | all | default | default | release |

Before `scripts/build-env.sh`, rows 1 and 5 differed in *every* column of the
lower half - triple directory, rustflags, NDK environment and profile - so no
artifact could be reused.

## What can and cannot be shared

- **Shareable**: dependency rlibs (`cam-isp`, `cam-burn`, `burn`, ...) and a
  package's own lib unit, as long as the identity inputs above match. The
  test harness, the cdylib and the APK packaging are separate link steps and
  are always rebuilt.
- **Not shareable**: anything compiled for a different feature set or
  profile. `--release`, `--all-features`, `--features mnn` and
  `--features burn_vulkan` each open a new world.
- `cargo test` uses the `test` profile; the app uses `dev`. `profile.test`
  inherits `dev`, but a `[profile.test]` override still makes them distinct.
  Our `[profile.test.package."*"] opt-level = 0` speeds up cold test builds
  and, by design, does not share dependency artifacts with `dev` app builds.

## Practical policy

1. Use `./build.sh ...` so the triple, rustflags and NDK environment match.
2. Keep one feature set per session. `./build.sh test` uses
   `cam-isp/rectifier`, matching the default app build.
3. Do not alternate `--all-features`, `--release` or `mnn`/`burn_vulkan`
   builds with the default one unless you accept a rebuild.
4. If you must alternate two worlds often, give each its own
   `CARGO_TARGET_DIR` (disk is the cost); that is the only way to keep both
   warm.
