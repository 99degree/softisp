# libc++ symbol-span audit — which `libc++_shared.so` symbols are safe to use

**Date:** 2026-12-10 · **Status:** audit complete · **Policy:** user-directed

## Why

SoftISP's native artifacts are linked against C++ runtime symbols from
`libc++_shared.so`. Several *different* `libc++_shared.so` copies exist in
play: the NDK's sysroot copy (built by CI), Termux's copy (richest), the
device's `/vendor/lib64/` copy (sparsest, stale), and the APK's bundled copy.
Newer Android builds export **more** symbols; older builds export fewer, and
`/vendor/lib64/libc++_shared.so` is the sparsest of all.

The compatibility target is therefore **the intersection of all copies** — the
symbols every copy exports. Anything outside that intersection is "risky":
it will work on the machine it was built on and fail to `dlopen`/`dlsym`
elsewhere (typically with `cannot locate symbol "<mangled>"` at load time).

Goal: **stop depending on non-universal symbols** so that the
`libsoftisp_cpp_shared.so` workaround (a SONAME-renamed Termux libc++,
introduced so `libMNN.so` loads against a runtime richer than the device's
stale copy) can eventually be dropped.

## Copies audited

| # | Copy | Exported symbols |
|---|------|------------------|
| 1 | NDK r29 sysroot `.../sysroot/usr/lib/aarch64-linux-android/libc++_shared.so` | 2335 |
| 2 | NDK "L" sysroot (second NDK present on the box) | 2337 |
| 3 | Termux `$PREFIX/lib/libc++_shared.so` | 2337 |
| 4 | `/vendor/lib64/libc++_shared.so` (device, stale) | 2233 |
| 5 | Ship copy `cam-rust/lib/aarch64-v8a/libsoftisp_cpp_shared.so` (SONAME-renamed Termux) | 2337 |

## Symbol-set matrix

| Set | Symbols |
|-----|---------|
| Union (any copy exports it) | **2499** |
| **Intersection (every copy exports it)** | **2071** |
| **Risky (outside the intersection)** | **428** |

Per-copy misses (union − copy): NDK29 **164**, NDK-L **164**, Termux **162**,
ship **162**, `/vendor/lib64` **266**. So `/vendor/lib64` is the sparsest —
it is the copy that has bitten us (the `libvulkan_freedreno.so` dlopen
failure: `_ZTVNSt6__ndk1…basic_ostringstream` vtable + `__emutls_get_address`
are missing there).

## What our artifacts actually need

Undefined symbols across our staged artifacts
(`libmnn_wrapper.a`, `libmnn_convert_api.a`, `libmnn_vulkan_init.a`,
`libmnn_vulkan_stubs.a`, `libsoftisp_vulkan*.so`, `libMNN*.so`):

| Metric | Value |
|--------|-------|
| Undefined symbols in C++/EH territory (`_Z…`, `__cxa_*`, `_Unwind_*`, `__gxx*`, `__emutls*`) | 409 |
| **of which are in libc++'s risky set (union − intersection)** | **23** |

The 409 include MNN's own C++ API references (`MNN::Interpreter::…`) and
libc-provided symbols (`__cxa_atexit`, `_Unwind_Resume`) — those resolve from
`libMNN.so`/`libc.so`, not from `libc++_shared.so`. The compatibility-relevant
figure is the **23**: symbols `libc++_shared.so` itself must supply and that
some copies lack.

**Where the 23 live — 100% prebuilt MNN:**

| Artifact | Risky symbols |
|----------|---------------|
| `libMNNConvertDeps.so` | 23 |
| `libMNN_Vulkan.so` | 2 |
| `libMNN_Express.so` | 2 |
| `libMNN.so` | 2 |
| **our own code** (`libsoftisp_vulkan*.so`, `libvulkan.so`, `vulkan.*.so`, `libmnn_*.a`) | **0** |

The 23 are, by category: `std::ifstream`/`ofstream`/`filebuf`/`stringbuf`
file I/O, `std::stringstream`/`istringstream`/`ostringstream` typeinfo/vtable
(`_ZTT…`), `std::bad_function_call`, `__ndk1::__hash_memory`,
`__ndk1::__libcpp_verbose_abort`.

**Conclusion: our own code needs no non-universal symbol.** The loader
variants (`libsoftisp_vulkan.so`, `vulkan.*.so`, `libvulkan.so`) reference
zero risky symbols — they are safe with *any* `libc++_shared.so`.

## Runtime reality

* **The APK/shim preloads Termux's `libc++_shared.so`** (the richest, 2337
  exports) before the MNN libs, so `libMNN.so`'s risky references resolve at
  load time. This is why the pipeline works today despite `/vendor/lib64`
  being sparse.
* `MNNConvert` (the CLI converter used by some tests) and `libMNNConvertDeps.so`
  also reference the risky set; the MNN libs are already retuned to
  `libsoftisp_cpp_shared.so`.
* The loader variants need only universal symbols, so they keep the plain
  `libc++_shared.so` NEEDED entry (no retune — patching them would be a
  regression, since their symbol set is a strict subset).

## Policy (user-directed)

1. **Externally compiled, prebuilt libraries** (MNN family, hwvulkan drivers)
   cannot be rebuilt here → **keep the `libsoftisp_cpp_shared.so` SONAME
   workaround** (`patchelf --replace-needed libc++_shared.so
   libsoftisp_cpp_shared.so` + `--set-soname` on the bundled Termux libc++).
   This is a *temporary* safety net, not the goal.
2. **Our own code** must avoid non-universal symbols; if it must use one, it
   shims it internally (own definition, or route through a universal API).
3. **Nothing to do for our own code today** — the audit shows 0 risky
   references. The long-term work is to keep it that way (CI check below).

## Gap found and fixed

`cam-rust/tools/MNNConvert` (the conversion CLI used by
`tests/test_mnn_engine.rs` / `test_profile_onnx.rs`) still carried a plain
`NEEDED libc++_shared.so`, so on-device it would fail to start against a
stale system libc++. `scripts/build_mnn_libs.sh` now patches it alongside the
MNN libs.

## How to re-run the audit

```bash
A=.tmp/libcxx_audit; mkdir -p "$A"
# 1. Export sets per copy
nm -D --defined-only <libc++_shared.so> | awk '{print $3}' | grep -v '^$' | sort -u
# 2. Union / intersection / risky
sort -u set_*.txt > union.txt
comm -12 <(sort -u set_*.txt) ... > inter.txt
comm -23 union.txt inter.txt > risky.txt
# 3. Our artifacts' undefined symbols (readelf for .so, nm -u for .a/.o)
readelf --dyn-syms -W <lib> | awk '$7=="UND" && $8!="" {print $8}'
# 4. Intersect
comm -12 need_libcxx.txt risky.txt > need_but_risky.txt
```

## Long-term shim candidates

If our own C++ ever reaches these APIs, replace them with universal
equivalents or an internal shim (do **not** add a dependency on the device's
copy): file I/O (`std::ifstream/ofstream/filebuf/stringbuf`) → POSIX
`open/read/write/close` or `FILE*`; `std::stringstream` family → `snprintf`/
`std::string` formatting; `bad_function_call` → a project error type;
`__hash_memory` → inline the hasher; `__libcpp_verbose_abort` → `abort()`.

A CI check should fail the build if any staged artifact references a
symbol outside `inter.txt` — keeping the invariant that our own code is
universal-only. `scripts/check_libcxx_symbols.sh` implements exactly that
(it recomputes the intersection from every `libc++_shared.so` it can find and
exempts the prebuilt MNN libs):
