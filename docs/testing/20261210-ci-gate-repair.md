# 2026-12-10 — CI gate repair: every failure class since 2026-11-28

Status: classes 1–6 fixed; class 7 (C++ stdlib ABI mismatch at the MNN FFI
boundary) is diagnosed but its repair is **deferred as a TODO** (user
decision, 2026-12-10 — the device/local android path is unaffected and
works). Each root cause below was diagnosed from downloaded run logs
(`scripts/get_ci_logs.py`) and verified locally where the host allows it
(aarch64 Termux — the x86_64 backends are compile-checked and tested only
by CI).

Background: the canonical gate (`.github/workflows/ci.yml`) had been red
continuously since `8d58df29` (2026-11-28) because each repair exposed the
next failure class behind it. Runs referenced here: `48317682996` (318323ea),
`48338036923` (c569e823), `48346432704` (5aa45e6b), `48351636877` (ce97c322).

## Class 1 — android-only code compiled off-device (`c569e823`)

* `cam-isp/src/lib.rs` called `ANativeWindow_acquire/release` while the
  extern was `#[cfg(android)]` → `E0425` ×3 on the linux host. Fixed with
  cfg-gated `window_acquire`/`window_release` helpers (no-op off-android).
* `mnn_sys/mnn_wrapper.cpp:35` included `<android/hardware_buffer.h>`
  unconditionally → `fatal error` on linux. Fixed with `#ifdef __ANDROID__`
  plus layout-compatible fallback declarations (the symbols are `dlsym`'d
  at runtime anyway).

## Class 2 — cam-disp ioctl signature (`d5123c59`)

`libc::ioctl` takes `c_int` on Android but `c_ulong` on Linux;
`cam-disp/src/lib.rs:379` cast the DRM request `as i32` → `E0308`
(expected `u64`, found `i32`) on the linux host (cam-disp builds there as a
cam-isp dev-dependency). Fixed by casting `req as _` to the platform
parameter type.

## Class 3 — MNN revision pin (`ci: pin MNN to the last linux-buildable revision`)

Two opposing constraints on the pinned MNN revision:

* `mnn_wrapper.cpp` calls `Interpreter::tryResizeSession`, introduced
  upstream in `40a93fd33` (2026-08-07) and present in **no release tag** —
  the old `3.6.0` pin failed the wrapper.
* `0bf1af8d0` (2026-10-24, "VulkanBufferFromAHB") added an **unguarded**
  `#include <android/hardware_buffer.h>` to
  `source/backend/vulkan/component/VulkanBuffer.cpp`, so any revision from
  that commit on fails `MNN_VULKAN=ON` builds on a linux host.

Pin: `91de780ededafd9212cd333da1bacf9aa45e6adb` (the parent of `0bf1af8d0`) —
verified to contain `tryResizeSession` (2 hits in `Interpreter.hpp`) and to
have **zero** `<android/...>` includes anywhere under `source/` (the
remaining hits are in `apps/`, `3rd_party/`, and the `__ANDROID__`-guarded
`MNNDefine.h`, none of which the CI cmake build compiles). The device keeps
building the newer fork revision (`3.6.1-275-g3ee10d52c`), where the include
is fine — the divergence is intentional and documented at the pin site.

## Class 4 — `test_cpu_engine_process` produced a black frame on x86_64

Symptom (run `48346432704`, Rust Tests no-MNN): `861 passed; 1 failed` —
`panicked at cam-rust/cam-isp/src/cpu.rs:518:9: first pixel R channel is
zero: data[0..4]=[0, 0, 0, 255]`. The same suite passes 5/5 locally on
aarch64, and the x86 SIMD backends had **no tests of their own** — the test
had never run on CI before (compile errors blocked every run since it landed
in `8d58df29`).

Root cause, `cam-rust/cam-isp/src/simd/avx2.rs` (the backend CI selects via
`is_x86_feature_detected!("avx2")`):

* **`apply_ae_gain_avx2` zeroed its whole result.** It stored the SIMD lanes
  into `Vec::with_capacity` memory (length still 0) and then called
  `out.resize(base + 8, 0.0)` — `resize` *appends* `0.0` over the stored
  bytes, so every chunk ended up `0.0`. The whole display frame went black
  whenever the AE gain ran. The sse2 sibling already did this correctly
  (`from_raw_parts_mut` + `set_len`); avx2 now mirrors it. avx2/sse2 also
  gained the `|gain - 1| < 0.001` early return the scalar/NEON backends have.
* **`normalize_*` clamped to `[0, 1]` on x86 only.** scalar, neon, neon_fp16
  and neon_dotprod all leave values above 1.0 (RAW16 data routinely exceeds
  `sensor_max`, which `ProcessParams::new` sets to 1023) — the trait
  documents bit-identical output across backends. The avx2/sse2 clamps (main
  path and scalar tail) were removed.
* **`display_output_*` diverged from scalar three ways**: it looped
  `y in 0..src_h` with no `target_h` (wrong length on downscale),
  mapped source coordinates through floats instead of scalar's
  `x * src_w / target_w`, and used `cvtps_epi32` (round-to-nearest) where
  scalar's `as u8` truncates. All three now mirror scalar exactly.

Known residual contract gaps (documented, not fixed here): `apply_ccm_avx2`
uses FMA with a different summation grouping than scalar (≤1 ULP), and the
fp16/dotprod display paths have their own rounding — none affect
`test_cpu_engine_process`.

## Class 5 — CI built MNN in image mode, the device uses buffer mode

Symptom (runs `48358922856`): `rust-lld: error: undefined symbol:
MNNVulkanFuseRegister` in both with-MNN jobs, even though the MNN build ran
fresh at the new pin.

Root cause: the CI cmake line only set `-DMNN_VULKAN=ON`, leaving
`MNN_VULKAN_IMAGE` at its default `ON`. The vulkan `CMakeLists.txt` globs
**either** `image/*` **or** `buffer/*` (never both), and
`VulkanFuse.cpp` — the only definition of `MNNVulkanFuseRegister` — lives in
`buffer/execution/`. The device build (`build_vulkan_android.sh`) passes
`-DMNN_VULKAN_IMAGE=OFF` and even `nm -D`-verifies the symbol afterwards;
CI never did. Fix: pass `-DMNN_VULKAN_IMAGE=OFF` at all three cmake sites so
CI links the same Vulkan backend variant the phone runs.

Enabling buffer mode then exposed a second missing device flag:
`buffer/execution/VulkanBasicExecution.cpp`'s trace block calls
`getName()`, which only exists under `#ifdef ENABLE_VULKAN_TIME_PROFILE` —
set by `-DMNN_GPU_TIME_PROFILE=ON`, which the device script passes and CI
did not (the file was simply never compiled in image mode before). CI now
passes `MNN_GPU_TIME_PROFILE=ON` too. Verified locally by building
`MNN_Vulkan` at the pin with the exact CI flags: 562/562 targets,
`nm -D` shows `T MNNVulkanFuseRegister`.

That fix then hit run `48374224100`: `VulkanBackend.cpp:448` failed to
compile because `high_resolution_clock` is passed to `_logElapsed`, which
takes a `steady_clock::time_point`. libstdc++ (the runner's gcc) aliases
`high_resolution_clock` to `system_clock`, so the conversion is invalid;
libc++ — which the NDK and Termux clang use — aliases it to `steady_clock`,
which is why the device never saw the bug. The chrono bug exists at fork
HEAD too (`3ee10d52c` line 524), so no in-window pin fixes it. Fix: build
MNN with `clang` + `-stdlib=libc++` at all three cmake sites — the same
compiler/stdlib family as the device — which also removes the whole class
of libstdc++/libc++ divergence for future pins.

Run `48377842452` then failed with `VulkanFuse.cpp:10: fatal error:
'android/log.h' file not found`: `VulkanFuse.cpp:10-11` includes
`<android/log.h>` and `<sys/system_properties.h>` unguarded (its header
guards the same include behind `MNN_BUILD_FOR_ANDROID`), and Ubuntu has
neither — the Termux prefix ships them, which is why device and local
builds pass. Fix: append the preinstalled NDK sysroot to the compile
flags with `-idirafter ${ANDROID_NDK}/.../sysroot/usr/include` —
`-idirafter` (not `-isystem`) puts it last in the search order, so
glibc/libc++ keep winning every header they provide and only the
bionic-only ones fall through; verified locally with a poisoned
`stdio.h`: `-idirafter` passes, `-isystem` shadows glibc (and is why it
was not used).

Headers alone were not enough, though — run `48381658220` compiled
clean and then failed at link:
`libMNN_Vulkan.so: undefined reference to __android_log_print /
__system_property_get / __system_property_set`. The sources call them
for real: `VulkanFuse.cpp:64/65/81/91` (`ispSetVlog` / `ispVlog` /
the `ISP_VLOG` logcat twin — an earlier "zero uses" grep of mine was
silently broken by a trailing-slash pathspec that matched nothing), and
when cmake targets Android (the Termux host — Termux cmake reports
`CMAKE_SYSTEM_NAME=Android`) `MNN_USE_LOGCAT` additionally maps every
`MNN_PRINT`/`MNN_ERROR` to `__android_log_print`. On the device they
resolve via liblog/libc; a Linux host has neither. Fix:
`scripts/mnn_host_stubs.c` provides host implementations (empty
property → `ispVlog()` false, so ISP tracing stays off unless
`ISP_DEBUG_VLOG`/`ispSetVlog()` asks for it, and its stderr twin
fprintf's anyway; the log stub is a no-op), compiled in the build step
and linked into every MNN shared lib via
`CMAKE_SHARED_LINKER_FLAGS`. Verified locally with `nm -D`: the three
symbols defined (`T`), `MNNVulkanFuseRegister` still exported, zero
undefined bionic symbols left.

Also hardened the MNN cache: the `restore-keys` prefix
(`mnn-libs-`) could restore a cache built from a *different* pin, and the
build step then skips whenever any `libMNN*.so` is present — silently
linking stale libraries. The prefix keys were removed; the exact key is
`hashFiles(ci.yml)`, which contains the pin.

## Class 6 — the no-MNN job's doc step enabled mnn anyway

Symptom (run `48358922856`, `Rust Tests (no MNN)`): the lib tests all
passed (`862 passed` — class 4 verified fixed), then the `Run doc tests`
step died with `mnn_sys/mnn_wrapper.cpp:15: fatal error: MNN_generated.h:
No such file or directory`.

Root cause: that step ran `cargo test --workspace --doc --all-features`,
and separately `--no-default-features` is not enough either: **`cam-ipa`
hardwires `cam-isp = { features = ["mnn", "rectifier"] }`** (its engine code
uses the MNN API directly), and `softisp-anw`, `libcamera-ipa` and
`cam-ipa-sk` all depend on `cam-ipa` — so under `--workspace` the mnn
feature (and therefore the wrapper compile against a full MNN tree) is
pulled in no matter what the defaults say. Reproduced locally by setting
`MNN_DIR` to a nonexistent path: the build dies exactly as CI did.

This only became possible when `mnn_wrapper.cpp` landed (2026-11-28) and
started needing MNN's generated schema header (2026-11-30, `3ea9d05e`);
before that the wrapper did not exist and the step passed vacuously. Fix:
the no-MNN job runs `--no-default-features --exclude cam-ipa --exclude
softisp-anw --exclude libcamera-ipa --exclude cam-ipa-sk` (the cam-ipa
closure — verified with `cargo tree -i cam-isp -e features` to leave zero
mnn activators); the with-MNN job keeps `--all-features` and covers their
doctests. cam-ipa is already absent from this job's clippy and lib-test
loops, so the doc step was the only place it leaked in.

## Class 7 — C++ stdlib ABI mismatch across the MNN FFI boundary (open, fix deferred)

Symptom (run `48388739831`, `dadc98d4`): `Rust Lint (with MNN)` passed —
the host stubs from class 5 cleared the bionic symbols — but both link
jobs died at the final link:

```
rust-lld: error: undefined symbol: MNN::Interpreter::getSessionInputAll[abi:cxx11](MNN::Session const*) const
rust-lld: error: undefined symbol: MNN::Interpreter::getSessionOutputAll[abi:cxx11](MNN::Session const*) const
```

(plus `createSession`, `createRuntime`, `Tensor::create`, `resizeTensor`).
The recorded link command shows the shape of the problem in one line:
`-lMNN -lMNN_Vulkan -lstdc++`.

Root cause: **one FFI boundary, two C++ standard libraries.**

* CI's `libMNN*.so` are built with clang + `-stdlib=libc++` — that was the
  class-5 chrono fix — so they export mangled names in libc++'s inline
  namespace (`NSt3__1…` on Ubuntu's libc++; the same pin built under
  Termux shows `NSt6__ndk1…`, verified with `nm -D` locally).
* The Rust-side C++ (`mnn_wrapper.cpp`, `mnn_vulkan_stubs.cpp`,
  `mnn_vulkan_init.cpp`, `mnn_convert_api.cpp`) is compiled by the `cc`
  crate with the host default — g++/libstdc++ on the runner (plain
  `clang++` would also default to libstdc++ on Linux) — so every
  reference to an MNN API whose signature involves `std::string` /
  `std::vector` is mangled with libstdc++'s `[abi:cxx11]` / `St6vector…`,
  and `cam-isp/build.rs` links `-lstdc++`. lld reports exactly those
  wrapper-side references as undefined: the two ABIs can never agree on a
  name once compiled.
* Why it never surfaced earlier: the mismatch was *introduced* by the
  class-5 chrono fix (MNN moved gcc/libstdc++ → clang/libc++ while the
  Rust side stayed gcc), but run `48381658220` died one layer earlier at
  the bionic-symbol check; the host stubs cleared that and exposed this.
* Why device and local builds never see it: on the android target (and
  the Termux host, whose rustc targets android) `setup_cc_for_android`
  compiles the wrapper with NDK/Termux clang++ — libc++ on both sides —
  and links `c++_shared`. Only the linux-gnu host branch
  (`build.rs` → `-lstdc++`) diverges.
* Why `Rust Lint (with MNN)` is green: clippy compiles but does not
  final-link, so undefined native symbols only appear when a test or bin
  executable is linked — which is why the two link jobs fail and lint
  passes.

There is no perfect fix: C++ name mangling is bound to the standard
library each TU was compiled against, and no flag reconciles two ABIs
after the fact. The enforceable invariant is **one C++ runtime per link,
chosen from what `libMNN.so` was actually built with**, plus CI coverage
of every supported OS × toolchain combo so a divergence fails in CI
instead of on device.

Planned fix (**TODO, deferred 2026-12-10 by user decision**):

1. New build-support crate `cam-rust/cam-isp-cpp` (workspace member,
   `[build-dependencies]` of cam-isp) that owns the entire C++ span:
   stdlib auto-detection from the actual `libMNN.so` (dynamic `NEEDED`
   `libc++.so.1`/`libc++_shared.so` vs `libstdc++.so.6`, falling back to
   mangling markers), compiler selection (`clang++ -stdlib=libc++` vs
   g++), the four wrapper compile units, the NDK/Termux `cc` setup, and
   the C++ runtime `-l` emission. `cam-isp/build.rs` keeps `main()`,
   feature gates, rpath/link-arg emission (cargo only honors
   `rustc-link-arg` from the package that owns the final link —
   `anw/build.rs` documents the same constraint) and path/env policy.
   Unit tests: detection fixtures for both ABIs.
2. CI: the with-MNN jobs then match automatically (clang +
   `libc++-dev` are already installed there); add android-target
   coverage (NDK cross build of cam-isp — note `cam-rust/lib/` is
   gitignored, so either compile-only coverage or committed android
   libs for a full link) alongside the existing linux gcc path (the
   no-MNN jobs), covering {android, linux} × {clang, gcc}.
3. Register `cam-isp-cpp` in the ci.yml clippy/test loops and the
   AGENTS.md §3 crate list.

## Verification

* Local (aarch64): `cargo fmt --all -- --check`; `cargo clippy -p cam-isp
  --lib --features "rectifier direct_vulkan" -- -D warnings`;
  `cargo test -p cam-isp --lib --features rectifier` → 862 passed ×5 runs.
* x86_64: covered by CI (`Rust Lint`, `Rust Tests (no MNN)`); the edited
  avx2/sse2 modules are `#[cfg(target_arch = "x86_64")]` and have no local
  toolchain target on this host (no rustup), so CI is the compile check.
* The MNN pin was validated against the GitHub API + raw file contents at
  the pinned sha before landing.
