#!/data/data/com.termux/files/usr/bin/bash
# Copy the freshly built shim-test libraries into the public Download directory.
#
# The Android app cannot read Termux's private /data/data/com.termux tree, so a
# copy into /sdcard/download is mandatory; the shim stages from there into
# app-private files before dlopen (Download is mounted noexec).
#
# Because the host triple is aarch64-linux-android, a plain `cargo build` writes
# target/debug/libsoftisp.so, NOT the file below, and links libc++_shared.so.
# The APK-target build is the one that links libsoftisp_cpp_shared.so, so use:
#
#   ./build-test-libs.sh --core-only && ./push-test-libs.sh
#
# for a quick core-only update; no APK rebuild or reinstall is needed.
#
# Device system libs (plain libc++_shared.so) are NOT bundled in the APK by
# design. The shim stages these from /sdcard/download:
#   - vulkan.*.so: the project's property-directed loader variants, built by
#     anw/build.rs into cam-rust/lib/arm64-v8a/ (MNN's NEEDED resolves to the
#     internal SONAME vulkan.system.so; the shim preselects the best variant)
#   - libc++_shared.so: copied unchanged from Termux; the shim preloads it
#     before libsoftisp_cpp_shared.so and the MNN libs
#   - libsoftisp_cpp_shared.so: built by scripts/build_mnn_libs.sh from Termux
#     libc++ with a unique SONAME, copied into cam-rust/lib/arm64-v8a/
#
set -euo pipefail

cd "$(dirname "$0")"

CORE="target/aarch64-linux-android/debug/libsoftisp.so"
MNN_DIR="cam-rust/lib/arm64-v8a"
DEST="/sdcard/download"
TERMUX_LIB_DIR="/data/data/com.termux/files/usr/lib"
TERMUX_LIBCPP="$TERMUX_LIB_DIR/libc++_shared.so"

if [ ! -f "$CORE" ]; then
    echo "ERROR: missing $CORE; run ./build-test-libs.sh first" >&2
    exit 1
fi
if [ ! -d "$DEST" ]; then
    echo "ERROR: missing $DEST" >&2
    exit 1
fi
if readelf -d "$CORE" | grep -q '\[libc++_shared\.so\]'; then
    echo "ERROR: $CORE links libc++_shared.so; it is a host build, not the APK core" >&2
    echo "       rebuild with: ./build-test-libs.sh --core-only" >&2
    exit 1
fi
if ! readelf -d "$MNN_DIR/libMNNConvertDeps.so" | grep -Fq 'Library runpath: [$ORIGIN]'; then
    echo "ERROR: MNN libs have build-host RUNPATHs; nested deps will not resolve" >&2
    echo "       rebuild with: ./build-test-libs.sh" >&2
    exit 1
fi

# Nothing staged may DT_NEED a loader name that is not the deployed wrapper:
# on-device libvulkan.so resolves to /system/lib64/libvulkan.so (bypassing the
# project loader) and libsoftisp_vulkan.so is only a link-time alias that is
# never pushed. (Enforced for the core too, so a direct_vulkan build linking
# the NDK stub cannot slip through unnoticed.)
for so in "$CORE" "$MNN_DIR"/lib*.so; do
    [ -f "$so" ] || continue
    if readelf -d "$so" 2>/dev/null | grep -q 'NEEDED.*\[libvulkan\.so'; then
        echo "ERROR: $so NEEDs the platform libvulkan.so" >&2
        echo "       rebuild with: ./build-test-libs.sh (retune_mnn_libs retunes NEEDED)" >&2
        exit 1
    fi
    if readelf -d "$so" 2>/dev/null | grep -q 'NEEDED.*\[libsoftisp_vulkan\.so\]'; then
        echo "ERROR: $so NEEDs the link-time alias libsoftisp_vulkan.so (never deployed)" >&2
        echo "       rebuild with: ./build-test-libs.sh (retune targets vulkan.system.so)" >&2
        exit 1
    fi
done

# The shim preloads this SONAME before MNN and the core. MNN's own build only
# stages the renamed libsoftisp_cpp_shared.so, so fall back to the MNN-dir copy
# when a Termux libc++ is not installed.
LIBCPP_SOURCE=""
for candidate in "$TERMUX_LIBCPP" "$MNN_DIR/libc++_shared.so"; do
    if [ -f "$candidate" ] && readelf -h "$candidate" >/dev/null 2>&1; then
        LIBCPP_SOURCE="$candidate"
        break
    fi
done
if [ -z "$LIBCPP_SOURCE" ]; then
    echo "ERROR: no libc++_shared.so found at $TERMUX_LIBCPP or $MNN_DIR" >&2
    exit 1
fi

# ── Verify the libc++ workaround the MNN libs depend on ──
# The device's /vendor/lib64/libc++_shared.so is stale and lacks symbols the
# prebuilt MNN libs reference, so build_mnn_libs.sh retunes their NEEDED entry
# to libsoftisp_cpp_shared.so (SONAME-renamed Termux libc++). Ship it
# unconditionally — without it libMNN.so fails to dlopen on-device.
CPP_WORKAROUND="$MNN_DIR/libsoftisp_cpp_shared.so"
if [ ! -f "$CPP_WORKAROUND" ]; then
    echo "ERROR: missing $CPP_WORKAROUND (MNN libs need the SONAME-retuned libc++ workaround); rebuild with ./build-test-libs.sh" >&2
    exit 1
fi
if ! readelf -d "$CPP_WORKAROUND" | grep -Fq 'Library soname: [libsoftisp_cpp_shared.so]'; then
    echo "ERROR: $CPP_WORKAROUND SONAME is not libsoftisp_cpp_shared.so" >&2
    exit 1
fi
echo "  libc++ workaround verified: $CPP_WORKAROUND (SONAME libsoftisp_cpp_shared.so)"

# ── Push the app core ──
cp -f "$CORE" "$DEST/libsoftisp.so"

# ── Push the project Vulkan loader variants ──
SYSTEM_WRAPPER="$MNN_DIR/vulkan.system.so"
if [ ! -f "$SYSTEM_WRAPPER" ]; then
    echo "ERROR: missing $SYSTEM_WRAPPER; rebuild with ./build-test-libs.sh" >&2
    exit 1
fi
# wgpu/ash resolves the loader as libvulkan.so; the shim preloads this copy
# under that identity so Burn uses the same driver selection as MNN.
if [ ! -f "$MNN_DIR/libvulkan.so" ]; then
    echo "ERROR: missing $MNN_DIR/libvulkan.so; rebuild with ./build-test-libs.sh --loader-only" >&2
    exit 1
fi
wrapper_count=0
for wrapper in "$MNN_DIR"/vulkan.*.so; do
    [ -f "$wrapper" ] || continue
    cp -f "$wrapper" "$DEST/"
    wrapper_count=$((wrapper_count + 1))
done
echo "  pushed $wrapper_count vulkan.*.so loader wrappers (SONAME vulkan.system.so) -> $DEST/"

# ── Push plain libc++_shared.so from the selected developer source ──
if readelf -d "$LIBCPP_SOURCE" | grep -Fq 'Library soname: [libc++_shared.so]'; then
    cp -f "$LIBCPP_SOURCE" "$DEST/libc++_shared.so"
else
    if ! command -v patchelf >/dev/null 2>&1; then
        echo "ERROR: $LIBCPP_SOURCE has the wrong SONAME and patchelf is unavailable" >&2
        exit 1
    fi
    tmp_libcpp="$(mktemp /data/data/com.termux/files/usr/tmp/libcpp.XXXXXX.so)"
    cp -f "$LIBCPP_SOURCE" "$tmp_libcpp"
    patchelf --set-soname libc++_shared.so "$tmp_libcpp"
    cp -f "$tmp_libcpp" "$DEST/libc++_shared.so"
    rm -f "$tmp_libcpp"
    echo "  patchelf: $LIBCPP_SOURCE SONAME -> libc++_shared.so"
fi
echo "  pushed libc++_shared.so ($LIBCPP_SOURCE, md5=$(md5sum "$DEST/libc++_shared.so" | cut -d' ' -f1)) -> $DEST/libc++_shared.so"

# ── Push all MNN + renamed libc++ libs from cam-rust/lib/arm64-v8a/ ──
count=0
for so in "$MNN_DIR"/lib*.so; do
    [ -f "$so" ] || continue
    if [ "$(basename "$so")" = "libc++_shared.so" ] \
        || [ "$(basename "$so")" = "libsoftisp_vulkan.so" ]; then
        continue
    fi
    cp -f "$so" "$DEST/"
    count=$((count + 1))
done
sync

echo "  pushed core: $CORE -> $DEST/libsoftisp.so"
echo "  pushed $count runtime libs from $MNN_DIR -> $DEST/"

# Record the exact uploaded set so shim-debug.sh verify does not derive expected
# hashes from cam-rust/lib, which build-apk.sh may refresh with unretuned copies.
mkdir -p .tmp/shim-debug
{
    for so in "$CORE" "$LIBCPP_SOURCE" "$MNN_DIR"/vulkan.*.so; do
        [ -f "$so" ] || continue
        name="$(basename "$so")"
        printf '%s %s\n' "$name" "$(md5sum "$so" | cut -d' ' -f1)"
    done
    for so in "$MNN_DIR"/lib*.so; do
        [ -f "$so" ] || continue
        name="$(basename "$so")"
        case "$name" in
            libc++_shared.so|libsoftisp_vulkan.so|libvulkan.so|libvulkan_freedreno.so) continue ;;
        esac
        printf '%s %s\n' "$name" "$(md5sum "$so" | cut -d' ' -f1)"
    done
} | sort -u > .tmp/shim-debug/pushed-libs.txt
echo "  wrote .tmp/shim-debug/pushed-libs.txt ($(wc -l < .tmp/shim-debug/pushed-libs.txt) libraries)"
echo "  now reload the installed app with: ./shim-debug.sh reload"
