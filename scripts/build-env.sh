#!/data/data/com.termux/files/usr/bin/bash
# Shared environment for local builds on Termux.
#
# Cargo keys every artifact on (features, profile, target, rustflags and the
# environment its build scripts read). cargo-apk2 builds with an explicit
# Android target and its own rustflags/CC/AR, so a plain `cargo test` used to
# land in `target/debug` (or invalidate every fingerprint) and the ISP test
# target and the app target forced a full rebuild each time they alternated.
#
# This file exports the same knobs for every local invocation, so both share
# the compiled rlibs and only the final link differs. It is a no-op off Termux.
#
# Source it from the repository root:
#   source scripts/build-env.sh
#   softisp_cargo test -p cam-isp --lib --features rectifier

: "${ANDROID_HOME:=$HOME/android-sdk}"
: "${ANDROID_NDK_ROOT:=$ANDROID_HOME/ndk/29.0.14206865}"
: "${JAVA_HOME:=/data/data/com.termux/files/usr/lib/jvm/java-11-openjdk}"
export ANDROID_HOME ANDROID_NDK_ROOT JAVA_HOME

# Extra KEY=VALUE entries that cannot be shell variables (the target triple in
# the name contains hyphens). Applied by `softisp_cargo`.
SOFTISP_CARGO_ENV=()

if [ -d /data/data/com.termux/files/usr ]; then
    # Termux uses the NDK's own `android` prebuilt; CI hosts use their own.
    NDK_BIN=""
    for candidate in "$ANDROID_NDK_ROOT"/toolchains/llvm/prebuilt/android/bin \
        "$ANDROID_NDK_ROOT"/toolchains/llvm/prebuilt/*/bin; do
        if [ -x "$candidate/clang" ]; then
            NDK_BIN="$candidate"
            break
        fi
    done

    if [ -n "$NDK_BIN" ]; then
        # Same triple cargo-apk2 passes, so both write
        # target/aarch64-linux-android/debug.
        export CARGO_BUILD_TARGET=aarch64-linux-android
        export CARGO_TARGET_AARCH64_LINUX_ANDROID_LINKER="$NDK_BIN/clang"
        export CARGO_TARGET_AARCH64_LINUX_ANDROID_AR="$NDK_BIN/llvm-ar"
        SOFTISP_CARGO_ENV=(
            "CC_aarch64-linux-android=$NDK_BIN/clang"
            "CXX_aarch64-linux-android=$NDK_BIN/clang++"
            "AR_aarch64-linux-android=$NDK_BIN/llvm-ar"
            "CFLAGS_aarch64-linux-android=--target=aarch64-linux-android24"
            "CXXFLAGS_aarch64-linux-android=--target=aarch64-linux-android24"
        )

        # cargo-apk2's link flags. They are link-time only, but Cargo hashes
        # rustflags into every fingerprint, so they must be identical for the
        # rlibs to be reused.
        EXTRA_LINK_DIR="$PWD/target/cargo-apk-temp-extra-link-libraries"
        mkdir -p "$EXTRA_LINK_DIR"
        US=$'\x1f'
        export CARGO_ENCODED_RUSTFLAGS="-Clink-arg=--target=aarch64-linux-android24${US}-L${US}${EXTRA_LINK_DIR}"
    fi
fi

# Run cargo with the full environment, including hyphenated variable names.
softisp_cargo() {
    if [ "${#SOFTISP_CARGO_ENV[@]}" -gt 0 ]; then
        env "${SOFTISP_CARGO_ENV[@]}" cargo "$@"
    else
        cargo "$@"
    fi
}
