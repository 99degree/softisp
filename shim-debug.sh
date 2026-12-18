#!/data/data/com.termux/files/usr/bin/bash
# Painless wrapper around the shim-only APK hot-swap workflow.
#
# This script never installs, uninstalls, clears, force-stops, or disables the
# app. Installation is user-side (AGENTS.md 1.7). Only `am start` is used to
# launch the activity and to send the shim's own control intent.
set -euo pipefail

export JAVA_HOME=/data/data/com.termux/files/usr/lib/jvm/java-11-openjdk
export ANDROID_NDK_ROOT="$HOME/android-sdk/ndk/29.0.14206865"
export ANDROID_HOME="$HOME/android-sdk"
cd "$(dirname "$0")"
export RUSTC_WRAPPER="$PWD/scripts/libsoftisp-rustc-wrapper.sh"
# Parallelism for the core build. The apk2 path hardcodes -j1; this direct
# cargo path uses the value below (2 by default, override with the env var).
export CARGO_BUILD_JOBS="${CARGO_BUILD_JOBS:-2}"

COMPONENT="com.softisp.camera/com.softisp.camera.ShimActivity"
ACTION="com.softisp.camera.action.CONTROL"
EXTRA="softisp_cmd"
CORE="target/aarch64-linux-android/debug/libsoftisp.so"
MNN_DIR="cam-rust/lib/arm64-v8a"
TERMUX_LIB_DIR="/data/data/com.termux/files/usr/lib"
TERMUX_LIBCPP="$TERMUX_LIB_DIR/libc++_shared.so"
LOG="/sdcard/download/softisp-app.log"
OUT=".tmp/shim-debug"
WAIT_SECS="${WAIT_SECS:-12}"

usage() {
    cat <<'EOF'
Usage: ./shim-debug.sh <command> [args]

Commands:
  build          Build the shim-only softisp-test.apk
  libs [--core-only]
                 Build MNN + core runtime libs (strip + patchelf, no APK)
  push           Push core + MNN libs + project Vulkan loader + Freedreno HAL + libc++
  core           Rebuild only the core, then push (fast ISP iteration)
  reload         Ask the app to clean legacy staged libs, stop, then relaunch
  deploy         core + reload
  launch         Launch ShimActivity with am start
  ping           Send the control intent's ping command
  cancel         Ask the running pipeline to cancel after in-flight work
  log            Flush the app's in-memory log ring to /sdcard/download/softisp-app.log
  log_on         Enable continuous shim logging to the log file (default)
  log_off        Disable continuous shim logging; logcat and `log` still work
  clean          Ask the app to delete legacy .so files from its private cache
  stop           Ask the app to finish itself (no shell force-stop needed)
  logs           Dump logcat + app log into .tmp/shim-debug and print a tail
  verify         Compare logged MD5s and git revs with the local build outputs
  cycle          core -> reload -> wait -> log flush -> logs -> verify
  help           Show this message

Examples:
  ./shim-debug.sh core
  ./shim-debug.sh reload
  ./shim-debug.sh deploy
  ./shim-debug.sh launch
  ./shim-debug.sh verify
  WAIT_SECS=20 ./shim-debug.sh cycle

Installation of softisp-test.apk is always done by the user.
EOF
}

expect_device() {
    if [ ! -d /sdcard/download ]; then
        echo "ERROR: /sdcard/download is not available" >&2
        exit 1
    fi
}

do_build() {
    ./build-test-apk.sh
}

do_libs() {
    ./build-test-libs.sh "$@"
}

do_push() {
    ./push-test-libs.sh
}

do_core() {
    do_libs --core-only
    ./push-test-libs.sh
}

do_launch() {
    expect_device
    am start -n "$COMPONENT" >/dev/null
    echo "  launched $COMPONENT"
}

do_control() {
    local cmd="$1"
    case "$cmd" in
        ping|cancel|capture|dump|clean|log|log_on|log_off|debug_on|debug_off|stop|kill|quit|exit) ;;
        *) echo "ERROR: unknown control command '$cmd'" >&2; usage >&2; exit 2 ;;
    esac
    am start -a "$ACTION" -n "$COMPONENT" --es "$EXTRA" "$cmd" >/dev/null
    echo "  sent control intent: $cmd"
}

do_reload() {
    do_control clean || true
    do_control stop || true
    sleep 3
    do_launch
}

do_deploy() {
    do_core
    do_reload
}

do_logs() {
    mkdir -p "$OUT"
    logcat -d > "$OUT/logcat.txt" 2>/dev/null || true
    if [ -f "$LOG" ]; then
        if [ -f "$LOG.1" ]; then
            cat "$LOG.1" "$LOG" > "$OUT/app.log"
        else
            cp -f "$LOG" "$OUT/app.log"
        fi
    else
        : > "$OUT/app.log"
        echo "  WARN: $LOG missing; app may be using private fallback" >&2
    fi
    echo "  logcat: $OUT/logcat.txt"
    echo "  app log: $OUT/app.log"
    tail -n 40 "$OUT/app.log" || true
}

expected_sums() {
    local file name libcpp
    if [ -f "$OUT/pushed-libs.txt" ]; then
        cat "$OUT/pushed-libs.txt"
        return
    fi
    declare -A seen=()
    libcpp="$TERMUX_LIBCPP"
    [ -f "$libcpp" ] || libcpp="$MNN_DIR/libc++_shared.so"
    for file in "$CORE" "$MNN_DIR"/lib*.so "$MNN_DIR"/vulkan.*.so "$libcpp"; do
        [ -f "$file" ] || continue
        name="$(basename "$file")"
        [ "$name" = "libvulkan.so" ] && continue
        [ -z "${seen[$name]:-}" ] || continue
        seen[$name]=1
        printf '%s %s\n' "$name" "$(md5sum "$file" | cut -d' ' -f1)"
    done
}

# The checkout's rev, in the same shape cam-types' build.rs stamps.
local_git_rev() {
    local rev
    rev="$(git -C "$PWD" rev-parse --short=12 HEAD 2>/dev/null || echo unknown)"
    if [ -n "$(git -C "$PWD" status --porcelain --untracked-files=no 2>/dev/null)" ]; then
        rev="$rev-dirty"
    fi
    printf '%s' "$rev"
}

# Local path of an uploaded library, by name.
local_lib_path() {
    case "$1" in
        libsoftisp.so) printf '%s\n' "$CORE" ;;
        libcam_*.so) printf '%s\n' "target/aarch64-linux-android/debug/$1" ;;
        *) printf '%s\n' "$MNN_DIR/$1" ;;
    esac
}

# Whether a local library exports the SOFTISP_GIT_REV stamp in its dynamic
# symbol table. A static linked but not exported (LOCAL, or absent from
# .dynsym) cannot be found by dlsym, so .symtab must not count.
has_rev_stamp() {
    readelf --dyn-syms -W "$1" 2>/dev/null \
        | awk '$8 == "SOFTISP_GIT_REV" && $5 == "GLOBAL" && $7 != "UND" { found = 1 } END { exit !found }'
}

# Compare the revs logged by the app (core at startup, each engine after
# dlopen) with this checkout's rev. A logged mismatch is a FAIL: the deployed
# library came from another changeset. A stamped library that never logged a
# rev is a SKIP (it was not loaded), never a false failure.
do_verify_revs() {
    local want got name path fails=0
    if ! command -v readelf >/dev/null; then
        echo "  WARN: readelf missing; rev verification skipped"
        return 0
    fi
    want="$(local_git_rev)"
    echo "  local checkout rev: $want"
    # Only the latest launch counts: log rotation keeps older runs.
    awk '
        /\[shim\] launcher started/ { tail = "" }
        { tail = tail $0 "\n" }
        END { printf "%s", tail }
    ' "$OUT/app.log" > "$OUT/app-tail.log"
    awk -v core="$(basename "$CORE")" '
        {
            p = index($0, "engine library ")
            if (p > 0) {
                rest = substr($0, p + length("engine library "))
                c = index(rest, ": rev ")
                if (c > 0) {
                    name = substr(rest, 1, c - 1)
                    rev = substr(rest, c + length(": rev "))
                    sub(/ .*/, "", rev)
                    print name, rev
                }
            }
            p = index($0, "softisp git rev: ")
            if (p > 0) {
                rev = substr($0, p + length("softisp git rev: "))
                sub(/ .*/, "", rev)
                print core, rev
            }
        }
    ' "$OUT/app-tail.log" | sort -u > "$OUT/actual-revs.txt"
    # Libraries that registered this launch: a registered library with no rev
    # line means its stamp is missing, not that it was never loaded.
    awk '
        {
            p = index($0, "engine library ")
            if (p > 0) {
                rest = substr($0, p + length("engine library "))
                c = index(rest, ": registration rc ")
                if (c > 0) { print substr(rest, 1, c - 1) }
            }
        }
    ' "$OUT/app-tail.log" | sort -u > "$OUT/registered.txt"

    while read -r name; do
        path="$(local_lib_path "$name")"
        [ -f "$path" ] || continue
        # The core logs its rev from the Rust const, not dlsym, so it is
        # checked even when the local symbol is not exported.
        if [ "$name" != "$(basename "$CORE")" ] && ! has_rev_stamp "$path"; then
            continue
        fi
        got="$(awk -v n="$name" '$1 == n { print $2; exit }' "$OUT/actual-revs.txt")"
        if [ -z "$got" ]; then
            if grep -qx "$name" "$OUT/registered.txt"; then
                echo "  rev $name: FAIL (registered but no rev logged; stamp missing?)"
                fails=$((fails + 1))
            else
                echo "  rev $name: SKIP (no rev logged; library not loaded?)"
            fi
        elif [ "$got" = "$want" ]; then
            echo "  rev $name: PASS ($got)"
        else
            echo "  rev $name: FAIL (logged $got, checkout $want)"
            fails=$((fails + 1))
        fi
    done < <(awk '{ print $1 }' "$OUT/expected.txt" | sort -u)
    [ "$fails" -eq 0 ]
}

do_verify() {
    mkdir -p "$OUT"
    if [ ! -f "$LOG" ]; then
        echo "ERROR: $LOG missing; run '$0 launch' then '$0 logs'" >&2
        exit 1
    fi
    if [ -f "$LOG.1" ]; then
        cat "$LOG.1" "$LOG" > "$OUT/app.log"
    else
        cp -f "$LOG" "$OUT/app.log"
    fi
    expected_sums | sort > "$OUT/expected.txt"
    awk '
        BEGIN { start = 1 }
        /\[shim\] launcher started/ { start = NR }
        { line[NR] = $0 }
        END {
            for (i = start; i <= NR; i++) {
                n = split(line[i], field, " ")
                if (field[3] == "md5") print field[4], field[5]
            }
        }
    ' "$OUT/app.log" | sort > "$OUT/actual.txt"
    awk '{ print $1 }' "$OUT/expected.txt" | sort > "$OUT/expected_names.txt"
    awk '{ print $1 }' "$OUT/actual.txt" | sort > "$OUT/actual_names.txt"

    awk '
        NR == FNR { want[$1] = $2; next }
        $1 in want { got[$1] = $2 }
        END {
            for (name in want) {
                print name, (name in got ? got[name] : "<missing>")
            }
        }
    ' "$OUT/expected.txt" "$OUT/actual.txt" | sort > "$OUT/matched.txt"
    if diff -u "$OUT/expected.txt" "$OUT/matched.txt" > "$OUT/diff.txt"; then
        echo "  md5 verification: PASS ($(wc -l < "$OUT/expected.txt") uploaded libraries)"
    else
        echo "  md5 verification: FAIL" >&2
        cat "$OUT/diff.txt" >&2
        echo "  details: $OUT/diff.txt" >&2
        return 1
    fi
    local extras
    extras="$(comm -13 "$OUT/expected_names.txt" "$OUT/actual_names.txt")"
    if [ -n "$extras" ]; then
        echo "  WARN: unrelated .so files present outside the uploaded set:" >&2
        echo "$extras" >&2
    fi
    do_verify_revs
}

do_cycle() {
    do_core
    do_reload
    sleep "$WAIT_SECS"
    do_control log
    sleep 2
    do_logs >/dev/null
    do_verify
}

if [ $# -lt 1 ]; then
    usage
    exit 2
fi

case "$1" in
    build)  do_build ;;
    libs)   shift; do_libs "$@" ;;
    push)   do_push ;;
    core)   do_core ;;
    reload) do_reload ;;
    deploy) do_deploy ;;
    launch) do_launch ;;
    ping)   do_control ping ;;
    cancel) do_control cancel ;;
    capture) do_control capture ;;
    log)    do_control log ;;
    clean)  do_control clean ;;
    stop)   do_control stop ;;
    logs)   do_logs ;;
    verify) do_verify ;;
    cycle)  do_cycle ;;
    help|-h|--help) usage ;;
    *) echo "ERROR: unknown command '$1'" >&2; usage >&2; exit 2 ;;
esac
