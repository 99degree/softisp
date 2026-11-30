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
#   - libsoftisp_vulkan.so: the project's Adreno/generic loader, built by
#     anw/build.rs into cam-rust/lib/arm64-v8a/ (MNN's NEEDED entry resolves
#     to this file; the platform loader's name libvulkan.so is never staged)
#   - libvulkan_freedreno.so: Mesa Turnip hwvulkan HAL with no vendor-only
#     DT_NEEDED entries; libsoftisp_vulkan.so links to it before its constructor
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

# Nothing staged may DT_NEED the platform loader name: on-device that entry
# resolves to /system/lib64/libvulkan.so, bypassing the project loader.
# (Enforced for the core too, so a direct_vulkan build linking the NDK stub
# cannot slip through unnoticed.)
for so in "$CORE" "$MNN_DIR"/lib*.so; do
    [ -f "$so" ] || continue
    if readelf -d "$so" 2>/dev/null | grep -q 'NEEDED.*\[libvulkan\.so'; then
        echo "ERROR: $so NEEDs the platform libvulkan.so" >&2
        echo "       rebuild with: ./build-test-libs.sh (retune_mnn_libs retunes NEEDED)" >&2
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

# ── Push the app core ──
cp -f "$CORE" "$DEST/libsoftisp.so"

# ── Push the project Vulkan loader ──
PROJECT_VULKAN="$MNN_DIR/libsoftisp_vulkan.so"
if [ ! -f "$PROJECT_VULKAN" ]; then
    echo "ERROR: missing $PROJECT_VULKAN; rebuild with ./build-test-libs.sh" >&2
    exit 1
fi
if ! readelf -d "$PROJECT_VULKAN" | grep -Fq 'Shared library: [libvulkan_freedreno.so]'; then
    echo "ERROR: $PROJECT_VULKAN does not depend on libvulkan_freedreno.so" >&2
    echo "       rebuild with ./build-test-libs.sh so anw/build.rs stages the Freedreno HAL" >&2
    exit 1
fi
cp -f "$PROJECT_VULKAN" "$DEST/libsoftisp_vulkan.so"
echo "  pushed libsoftisp_vulkan.so (project loader) -> $DEST/libsoftisp_vulkan.so"

# ── Push the Freedreno hwvulkan HAL under the loader's DT_NEEDED name ──
FREEDRENO_VULKAN="$MNN_DIR/libvulkan_freedreno.so"
if [ ! -f "$FREEDRENO_VULKAN" ]; then
    echo "ERROR: missing $FREEDRENO_VULKAN; rebuild with ./build-test-libs.sh" >&2
    exit 1
fi
if ! readelf -d "$FREEDRENO_VULKAN" | grep -Fq 'Library soname: [libvulkan_freedreno.so]'; then
    echo "ERROR: $FREEDRENO_VULKAN has the wrong SONAME" >&2
    echo "       rebuild with ./build-test-libs.sh so anw/build.rs stages the Freedreno HAL" >&2
    exit 1
fi
cp -f "$FREEDRENO_VULKAN" "$DEST/libvulkan_freedreno.so"
echo "  pushed libvulkan_freedreno.so (Turnip hwvulkan HAL) -> $DEST/libvulkan_freedreno.so"

# A staged copy under the platform loader's name would shadow
# /system/lib64/libvulkan.so; nothing loads it any more, so drop it.
if [ -f "$DEST/libvulkan.so" ]; then
    rm -f "$DEST/libvulkan.so"
    echo "  removed stale $DEST/libvulkan.so (legacy loader name)"
fi
if [ -f "$DEST/vulkan.system.so" ]; then
    rm -f "$DEST/vulkan.system.so"
    echo "  removed stale $DEST/vulkan.system.so (legacy vendor HAL alias)"
fi
if [ -f "$DEST/libsoftisp_vulkan_adreno.so" ]; then
    rm -f "$DEST/libsoftisp_vulkan_adreno.so"
    echo "  removed stale $DEST/libsoftisp_vulkan_adreno.so (legacy vendor HAL copy)"
fi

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
        || [ "$(basename "$so")" = "libsoftisp_vulkan.so" ] \
        || [ "$(basename "$so")" = "libvulkan.so" ]; then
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
    for so in "$CORE" "$PROJECT_VULKAN" "$FREEDRENO_VULKAN" "$LIBCPP_SOURCE"; do
        name="$(basename "$so")"
        printf '%s %s\n' "$name" "$(md5sum "$so" | cut -d' ' -f1)"
    done
    for so in "$MNN_DIR"/lib*.so; do
        [ -f "$so" ] || continue
        name="$(basename "$so")"
        case "$name" in
            libc++_shared.so|libsoftisp_vulkan.so|libvulkan_freedreno.so) continue ;;
        esac
        printf '%s %s\n' "$name" "$(md5sum "$so" | cut -d' ' -f1)"
    done
} | sort -u > .tmp/shim-debug/pushed-libs.txt
echo "  wrote .tmp/shim-debug/pushed-libs.txt ($(wc -l < .tmp/shim-debug/pushed-libs.txt) libraries)"
echo "  now reload the installed app with: ./shim-debug.sh reload"
