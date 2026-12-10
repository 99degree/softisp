#!/data/data/com.termux/files/usr/bin/bash
# Fail if a staged softisp artifact references a libc++ symbol that some
# libc++_shared.so copy on the target does not export.
#
# Rationale: several libc++_shared.so copies are in play (NDK sysroot, Termux,
# the device's stale /vendor/lib64, the APK-bundled SONAME-retuned copy). Newer
# Android exports more symbols than older builds, so the safe set for our own
# code is the *intersection* of all copies. Anything outside it makes an
# artifact load only on the machine it was built on.
#
# The prebuilt MNN libs (libMNN*.so, libMNNConvertDeps.so) are exempt: they
# cannot be rebuilt here and are retuned to libsoftisp_cpp_shared.so instead
# (see docs/build/20261210-libcxx-symbol-span-audit.md).
set -euo pipefail

SOFTISP_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
WORK="$SOFTISP_ROOT/.tmp/libcxx_check"
mkdir -p "$WORK"

# ── 1. Collect the export set of every libc++_shared.so we can find ──────────
copies=()
declare -A seen=()
add_copy() {
    local f
    for f in "$@"; do
        [ -f "$f" ] || continue
        local real
        real="$(readlink -f "$f")"
        [ -n "${seen[$real]:-}" ] && continue
        seen[$real]=1
        copies+=("$real")
    done
}

if [ -n "${ANDROID_NDK_ROOT:-}" ]; then
    add_copy "$ANDROID_NDK_ROOT"/toolchains/llvm/prebuilt/*/sysroot/usr/lib/aarch64-linux-android/libc++_shared.so
fi
add_copy /data/data/com.termux/files/usr/lib/libc++_shared.so
add_copy /vendor/lib64/libc++_shared.so
add_copy "$SOFTISP_ROOT"/cam-rust/lib/*/libsoftisp_cpp_shared.so

if [ "${#copies[@]}" -lt 2 ]; then
    echo "WARN: only ${#copies[@]} libc++_shared.so copy found; intersection may be optimistic" >&2
fi

# ── 2. Union and intersection = libc++'s export span ─────────────────────────
: > "$WORK/union.txt"
: > "$WORK/inter.txt"
first=1
for f in "${copies[@]}"; do
    nm -D --defined-only "$f" 2>/dev/null | awk 'NF >= 3 {print $3}' | sort -u > "$WORK/set.txt"
    cat "$WORK/set.txt" >> "$WORK/union_tmp.txt"
    if [ "$first" -eq 1 ]; then
        cp "$WORK/set.txt" "$WORK/inter.txt"
        first=0
    else
        comm -12 "$WORK/inter.txt" "$WORK/set.txt" > "$WORK/inter_next.txt"
        mv "$WORK/inter_next.txt" "$WORK/inter.txt"
    fi
done
sort -u "$WORK/union_tmp.txt" > "$WORK/union.txt"
rm -f "$WORK/union_tmp.txt"
# Risky = exported by some libc++ copy but not all: a dependency on one of
# these makes an artifact load only where that copy is present.
comm -23 "$WORK/union.txt" "$WORK/inter.txt" > "$WORK/risky.txt"
inter_count="$(wc -l < "$WORK/inter.txt")"
risky_count="$(wc -l < "$WORK/risky.txt")"
echo "libc++ copies found: ${#copies[@]}  (intersection: $inter_count, risky: $risky_count)"

# ── 3. Undefined symbols of every staged artifact ────────────────────────────
: > "$WORK/need.txt"
for f in "$SOFTISP_ROOT"/cam-rust/lib/*/*.so "$SOFTISP_ROOT"/cam-rust/lib/*/*.a \
         "$SOFTISP_ROOT"/cam-rust/tools/MNNConvert; do
    [ -f "$f" ] || continue
    case "$f" in
        *.a|*.o) nm -u "$f" 2>/dev/null | awk 'NF {print $NF}' ;;
        *)       readelf --dyn-syms -W "$f" 2>/dev/null | awk '$7 == "UND" && $8 != "" {print $8}' ;;
    esac | sed 's/@.*$//' | sort -u | sed "s|^|$f |" || true
done >> "$WORK/need.txt"

# ── 4. Report violations (own artifacts only; prebuilt MNN is exempt) ────────
# Only symbols inside libc++'s own export span count: a reference to a MNN,
# Mesa, libc or libunwind symbol is resolved from that library, not from
# libc++_shared.so, and is not a compatibility problem.
violations=0
while IFS=' ' read -r art sym; do
    case "$(basename "$art")" in
        libMNN*.so|libMNNConvertDeps.so|libsoftisp_cpp_shared.so) continue ;;
    esac
    if ! grep -qxF "$sym" "$WORK/risky.txt"; then
        continue
    fi
    echo "VIOLATION: $art references non-universal libc++ symbol: $sym"
    violations=$((violations + 1))
done < <(awk '{art=$1; $1=""; sub(/^ /,""); print art" "$0}' "$WORK/need.txt")

if [ "$violations" -eq 0 ]; then
    echo "OK: all staged softisp artifacts use only universal libc++ symbols"
else
    echo "FAIL: $violations non-universal libc++ reference(s); see docs/build/20261210-libcxx-symbol-span-audit.md" >&2
    exit 1
fi
