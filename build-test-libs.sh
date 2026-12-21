#!/data/data/com.termux/files/usr/bin/bash
# Build the shim-debug runtime libraries without building an APK.
#
# Default: rebuild MNN, strip it, retune its RUNPATH/SONAME dependencies, then
# build the hot-swappable core with the NDK target. Use --core-only for the
# fast ISP iteration loop when MNN itself has not changed.
set -euo pipefail

export JAVA_HOME=/data/data/com.termux/files/usr/lib/jvm/java-11-openjdk
export ANDROID_NDK_ROOT="$HOME/android-sdk/ndk/29.0.14206865"
export ANDROID_HOME="$HOME/android-sdk"
cd "$(dirname "$0")"
export RUSTC_WRAPPER="$PWD/scripts/libsoftisp-rustc-wrapper.sh"

# Stamp every library with the changeset it was built from: cam-types' build
# script embeds it as the C-visible `SOFTISP_GIT_REV` symbol, so a grabbed log
# names the exact rev of each deployed .so. One exported value for the core
# and every engine; a changed value forces a relink instead of a stale stamp.
SOFTISP_GIT_REV="$(git -C "$PWD" rev-parse --short=12 HEAD 2>/dev/null || echo unknown)"
if [ -n "$(git -C "$PWD" status --porcelain --untracked-files=no 2>/dev/null)" ]; then
    SOFTISP_GIT_REV="$SOFTISP_GIT_REV-dirty"
fi
export SOFTISP_GIT_REV

CORE_LIB="target/aarch64-linux-android/debug/libsoftisp.so"
MNN_DIR="cam-rust/lib/arm64-v8a"
MNN_DIRS=(cam-rust/lib/arm64-v8a cam-rust/lib/aarch64-v8a)

usage() {
    cat <<'EOF'
Usage: ./build-test-libs.sh [--core-only|--engines-only|--core|--engine NAME|--loader-only]

Build the libraries used by softisp-test.apk without building the APK.

  (no flags)     Build MNN, strip/retune it, then build libsoftisp.so + engines
  --core-only    Rebuild libsoftisp.so + engines; keep the current MNN libs
  --engines-only Rebuild only the runtime engine libraries (skip the core)
  --core         Rebuild only libsoftisp.so
  --engine NAME  Rebuild only one engine (burn|tract|mnn|cpu|vulkan|rectifier); repeatable
  --loader-only  Regenerate and rebuild vulkan.*.so loader wrappers only

Change in the core → --core; change in one engine → --engine NAME. cargo
skips any package whose inputs are unchanged, so the no-op legs cost seconds.

Environment:
  DIRECT_VULKAN=1  Build the direct-Vulkan engine
                   (the Burn wgpu backend is on by default)
EOF
}

MNN_BUILD=1
LOADER_ONLY=0
ENGINES_ONLY=0
CORE_ONLY=0
# Engines explicitly requested with --engine; empty means "all" (default /
# --core-only) or "none" (--engines-only without --engine, --core).
ENGINES=()
while [ "$#" -gt 0 ]; do
    case "$1" in
        --core-only|--no-mnn) MNN_BUILD=0 ;;
        --engines-only) ENGINES_ONLY=1; MNN_BUILD=0 ;;
        --core) CORE_ONLY=1; MNN_BUILD=0 ;;
        --engine)
            shift
            case "${1:-}" in
                burn|tract|mnn|cpu|vulkan|rectifier) ENGINES+=("$1") ;;
                *) echo "ERROR: --engine needs one of burn|tract|mnn|cpu|vulkan|rectifier" >&2; exit 2 ;;
            esac
            MNN_BUILD=0
            ;;
        --loader-only) LOADER_ONLY=1; MNN_BUILD=0 ;;
        -h|--help) usage; exit 0 ;;
        *) echo "ERROR: unknown option '$1'" >&2; usage >&2; exit 2 ;;
    esac
    shift
done

# Retry a cargo invocation on transient filesystem errors. ETXTBSY ("Text file
# busy") happens on Android when another process briefly holds a freshly built
# build-script binary open for writing; completed units stay cached, so a retry
# resumes instead of restarting.
retry() {
    local attempt
    for attempt in 1 2 3; do
        "$@" && return 0
        echo "  retry $attempt/3 after failure: $*" >&2
        sleep 5
    done
    return 1
}

strip_mnn_libs() {
    local strip dist so
    strip="$(command -v llvm-strip || true)"
    if [ -z "$strip" ]; then
        echo "  WARN: llvm-strip not found; MNN libs stay unstripped" >&2
        return
    fi
    for dist in "${MNN_DIRS[@]}"; do
        for so in "$dist"/libMNN*.so; do
            [ -f "$so" ] || continue
            "$strip" --strip-unneeded "$so"
        done
    done
}

retune_mnn_libs() {
    if ! command -v patchelf >/dev/null 2>&1; then
        echo "ERROR: patchelf is required to retune MNN RUNPATHs for staging" >&2
        exit 1
    fi
    local so
    for so in "$MNN_DIR"/libMNN*.so; do
        [ -f "$so" ] || continue
        patchelf --set-rpath '$ORIGIN' "$so"
        # The prebuilt libs were retuned to the retired unique SONAME; the shim
        # now preloads plain libc++_shared.so. A no-op once MNN is rebuilt.
        if readelf -d "$so" | grep -q '\[libsoftisp_cpp_shared\.so\]'; then
            patchelf --replace-needed libsoftisp_cpp_shared.so libc++_shared.so "$so"
        fi
    done
    # Any DT_NEEDED on a loader name other than the deployed wrapper must be
    # retuned: fresh MNN builds carry libvulkan.so.1, older retunes
    # libvulkan.so or libsoftisp_vulkan.so, and on the device every entry
    # must read vulkan.system.so — the shared SONAME of the vulkan.*.so
    # wrappers the shim preselects — or the platform /system/lib64/libvulkan.so
    # (or a stale pre-GDPA copy) would serve the calls instead.
    # Idempotent: nothing to do once the entry reads vulkan.system.so.
    for so in "$MNN_DIR"/libMNN*.so; do
        [ -f "$so" ] || continue
        for old in libvulkan.so.1 libvulkan.so libsoftisp_vulkan.so; do
            if readelf -d "$so" | grep -F "NEEDED" | grep -qF "[$old]"; then
                patchelf --replace-needed "$old" vulkan.system.so "$so"
                echo "  patchelf: $so NEEDED $old -> vulkan.system.so"
            fi
        done
    done
    if [ -f "$MNN_DIR/libMNNConvertDeps.so" ] \
        && ! readelf -d "$MNN_DIR/libMNNConvertDeps.so" | grep -Fq 'Library runpath: [$ORIGIN]'; then
        echo "ERROR: $MNN_DIR/libMNNConvertDeps.so is missing the \$ORIGIN RUNPATH" >&2
        exit 1
    fi
}

build_vulkan_loaders() {
    local ndk="${ANDROID_NDK_ROOT:-$HOME/android-sdk/ndk/29.0.14206865}"
    local cxx="$ndk/toolchains/llvm/prebuilt/linux-x86_64/bin/aarch64-linux-android24-clang++"
    if [ ! -x "$cxx" ]; then
        echo "ERROR: NDK clang++ not found at $cxx" >&2
        exit 1
    fi
    python3 scripts/gen_vulkan_loader.py
    for dist in "${MNN_DIRS[@]}"; do
        mkdir -p "$dist"
    done
    local spec name variant soname
    for spec in \
        "libvulkan.so:0:libvulkan.so" \
        "libsoftisp_vulkan.so:0:vulkan.system.so" \
        "vulkan.system.so:0:vulkan.system.so" \
        "vulkan.turnip.so:1:vulkan.system.so" \
        "vulkan.freedreno.so:2:vulkan.system.so" \
        "vulkan.panvk.so:3:vulkan.system.so" \
        "vulkan.panfork.so:4:vulkan.system.so" \
        "vulkan.mali.so:5:vulkan.system.so" \
        "vulkan.adreno.so:6:vulkan.system.so"; do
        name=${spec%%:*}
        spec=${spec#*:}
        variant=${spec%%:*}
        soname=${spec#*:}
        echo "  vkloader $name (variant=$variant soname=$soname)"
        "$cxx" -shared -fPIC -std=c++17 -O2 -DSOFTISP_VULKAN_VARIANT="$variant" -Wl,-soname,"$soname" \
            -o "$MNN_DIR/$name" vulkan_loader/softisp_vulkan_loader.cpp -ldl -llog
        for dist in "${MNN_DIRS[@]:1}"; do
            cp -f "$MNN_DIR/$name" "$dist/$name"
        done
    done
}

if [ "$LOADER_ONLY" -eq 1 ]; then
    build_vulkan_loaders
    echo "  runtime loader libs: $MNN_DIR/vulkan.*.so"
    echo "  upload with: ./push-test-libs.sh"
    exit 0
fi

if [ "$MNN_BUILD" -eq 1 ]; then
    ./scripts/build_mnn_libs.sh arm64-v8a
    strip_mnn_libs
else
    echo "  keeping current MNN libs"
fi

EXTRA_FEATURES=()
if [ "${DIRECT_VULKAN:-0}" = "1" ]; then
    EXTRA_FEATURES+=(--features direct_vulkan)
    if [ "${DIRECT_ONLY:-0}" = "1" ]; then
        # No `mnn` on softisp-anw: `ENGINE_NAME` = direct_vulkan. (anw's `mnn`
        # feature links the `cam-mnn` engine stack — backend extraction C2;
        # this mode builds it off. cam-isp has no `mnn` feature anymore.)
        EXTRA_FEATURES+=(--no-default-features)
    fi
fi

if [ "$ENGINES_ONLY" -eq 0 ]; then
    if [ "${APK2_CORE:-0}" = "1" ]; then
        retry cargo apk2 -- build -p softisp-anw "${EXTRA_FEATURES[@]}"
    else
        # Plain cargo build, aligned with the engine builds: same target
        # tree, no apk2-only configuration and the default `cc` linker
        # (Termux's clang, target-native here since the host triple is
        # aarch64-linux-android), so shared dependency units are reused
        # instead of being recompiled under apk2's own flags. Do NOT point
        # the linker at the NDK toolchain: its clang is an x86_64 host
        # binary and cannot execute on this aarch64 device. apk2 is only
        # needed to PACKAGE the APK (build-apk.sh); this script produces
        # libraries only.
        retry cargo build -p softisp-anw "${EXTRA_FEATURES[@]}"
    fi
else
    echo "  skipping the core build (--engines-only)"
fi
# The engines are loaded at runtime, not linked into the core, so each is an
# independent build. Build the requested engines tract first and Burn last: a
# later failure never invalidates the engines already built.
if [ "$CORE_ONLY" -eq 1 ]; then
    ENGINES=()
elif [ "${#ENGINES[@]}" -eq 0 ] && [ "$ENGINES_ONLY" -eq 0 ]; then
    ENGINES=(rectifier tract mnn cpu vulkan burn)
fi
for engine in "${ENGINES[@]}"; do
    case "$engine" in
        burn) retry cargo build -p cam-burn --features wgpu,burn-runtime-graph ;;
        *) retry cargo build -p "cam-$engine" ;;
    esac
done
sync

# cam-isp's build script may have refreshed MNN libs from the MNN build tree
# during the cargo build above (copy_if_newer), so retune AFTER it: $ORIGIN
# RUNPATH plus the vulkan.system.so NEEDED retune.
retune_mnn_libs

if [ ! -f "$CORE_LIB" ]; then
    echo "ERROR: expected core cdylib $CORE_LIB was not produced" >&2
    exit 1
fi
if [ ! -f "$MNN_DIR/vulkan.system.so" ]; then
    echo "ERROR: expected Vulkan loader $MNN_DIR/vulkan.system.so was not produced" >&2
    exit 1
fi

echo "  core: $CORE_LIB"
echo "  runtime libs: $MNN_DIR/lib*.so"
echo "  upload with: ./push-test-libs.sh"
