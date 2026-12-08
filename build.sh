#!/data/data/com.termux/files/usr/bin/bash
# Unified local build entry point.
#
# Every command runs through scripts/build-env.sh, so the ISP/test target and
# the anw/app target use the same Cargo target directory, target triple,
# rustflags and native-toolchain environment. Their dependency rlibs are then
# compiled once and reused; only the final link differs.
#
# The default `test` tier is the light functional suite. Heavy, benchmark and
# device tests stay #[ignore]d (see docs/testing/TESTING.md).
set -euo pipefail
cd "$(dirname "$0")"
source scripts/build-env.sh

TEST_PACKAGES=(
    -p cam-types
    -p cam-hal
    -p cam-core
    -p cam-onnx
    -p cam-motion
    -p cam-isp
    -p cam-burn
)
# One feature set for every invocation: anw enables cam-isp/rectifier, so the
# tests do too and cam-isp is not rebuilt between the two.
TEST_FEATURES=(--features cam-isp/rectifier)

usage() {
    cat <<'EOF'
Usage: ./build.sh <command> [args]

Commands:
  test            Light functional unit tests (default tier, shared features)
  test-all        Same selection, including #[ignore]d heavy/benchmark tests
  check [args]    cargo check with the unified environment
  app             Build the camera APK (cargo apk2, softisp-anw)
  shim            Build the shim APK (build-test-apk.sh)
  core            Rebuild and push the core runtime library (shim-debug.sh)
  deploy          core + reload the installed shim app
  fmt             cargo fmt --all -- --check
  lint            clippy for cam-isp (rectifier) with -D warnings
  help            This message

All cargo commands share target/, the Android triple, rustflags and the NDK
environment with cargo-apk2, so alternating between the ISP and anw targets
reuses compiled artifacts instead of rebuilding the world.
EOF
}

command="${1:-help}"
shift || true

case "$command" in
    test)
        softisp_cargo test "${TEST_PACKAGES[@]}" --lib --no-fail-fast \
            "${TEST_FEATURES[@]}" "$@"
        ;;
    test-all)
        softisp_cargo test "${TEST_PACKAGES[@]}" --lib --no-fail-fast \
            "${TEST_FEATURES[@]}" -- --include-ignored "$@"
        ;;
    check)
        softisp_cargo check "$@"
        ;;
    app)
        softisp_cargo apk2 build -p softisp-anw "$@"
        ;;
    shim)
        ./build-test-apk.sh
        ;;
    core)
        ./shim-debug.sh core
        ;;
    deploy)
        ./shim-debug.sh deploy
        ;;
    fmt)
        cargo fmt --all -- --check
        ;;
    lint)
        softisp_cargo clippy -p cam-isp --lib --features rectifier -- -D warnings
        ;;
    help | -h | --help)
        usage
        ;;
    *)
        echo "ERROR: unknown command '$command'" >&2
        usage >&2
        exit 2
        ;;
esac
