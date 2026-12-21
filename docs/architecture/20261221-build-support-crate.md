# Design: shared build-support crate (`cam-build-support`, working name `cam-isp-cpp`)

**Date:** 2026-12-21 · **Branch:** `agent-build-support-design` · **Base:** `origin/master` `635b7c5d`
**Directive:** produce the design for the shared build-support crate proposed in two landed records —
cam-mnn C2 follow-up 5 ("build.rs NDK-helper duplication (cam-isp vs cam-mnn near-verbatim) — the
class-7 'cam-isp-cpp build-support crate' the move was meant to subsume isn't realized",
`docs/overview/ROADMAP.md:3155`) and the cam-vulkan extraction sketch §6 follow-up 3 ("the
`setup_cc_for_android`/`abi_dir`/NDK-helper duplication … is the third copy; extract once",
`docs/architecture/20261221-cam-vulkan-engine-extraction.md:456`).
**Status:** DESIGN ONLY — no code touched by this document. Read-only inventory + plan. Submitted
under the AGENTS.md §4 rule ("No new crates in the workspace without discussion"): this doc is the
discussion artifact.

Method follows the two precedent sketches (cam-mnn `BACKEND_EXTRACTION_PLAN.md`, cam-vulkan
`20261221-cam-vulkan-engine-extraction.md`): **(1)** inventory with `file:line` *before* planning;
**(2)** mechanical diffs, not eyeball diffs (§1.2 — the drift verdict is a `diff` exit code, not an
impression); **(3)** git history for fix-propagation evidence (§2.1); **(4)** a small,
independently-verifiable first PR (§9).

---

## 0. Headline

- **10 helper functions are duplicated verbatim** (code byte-identical, comments drift) between
  `cam-isp/build.rs` and `cam-mnn/build.rs`: **335 lines × 2 copies**. A **third verbatim copy
  (~244 lines)** is *planned* by the pending cam-vulkan DV move, which today would copy the helpers
  per its sketch §3.3 option (a).
- **Two older-generation / divergent copies exist** and never received the fixes: the dead root
  `build.rs` (43 lines, byte-identical to `cam-hal-android`'s, never executed — the workspace root
  has no `[package]`) and `anw/build.rs`'s `find_clangpp()` (~40 lines, different env precedence →
  a **live NDK r25-vs-r29 divergence on this host**, §2.4).
- **Worst drift is not between the two "near-verbatim" copies** (those are code-identical today) —
  it is (a) `cam-hal-android/build.rs`'s stale NDK sysroot emission (`rustc-link-search-native=`,
  an unrecognized directive form — §2.3), and (b) the comment rot inside the identical copies
  (cam-isp's `setup_ndk_linker` still explains "ignored MNN probes" that C2 moved out of cam-isp,
  §2.2). The `c47b8d97` history (§2.1) shows the mechanism: a real fix landed in *one* copy, and the
  second copy only inherited it by luck of copy timing.
- **Recommendation: extract.** Shape: a plain leaf library `cam-rust/cam-build-support`
  (GPL-3.0-or-later), dependencies `cc` + std **only**, consumed from `build.rs` via
  `[build-dependencies]`. The C++ *spans* stay in their owning crates; the crate owns the generic
  half (NDK discovery/linker setup, ABI mapping, `cc` cross-compile setup, class-7 stdlib
  detection, file utilities). This refines the 2026-12-10 class-7 framing ("own the whole C++
  span"), which predates C2 and is no longer achievable (§3.2).
- **First PR: create the crate with the verbatim-extracted helpers + pure-core unit tests, zero
  consumers** (§9) — the §4 discussion artifact, the repo's first *testable* build logic, and the
  API pin every later switch depends on.

---

## 1. Inventory

### 1.1 The files in scope

| File | Lines | Role today |
|---|---:|---|
| `cam-rust/cam-isp/build.rs` | 509 | ORT link span + `direct_vulkan` C++ span + the 10 shared NDK/ABI/cc helpers |
| `cam-rust/cam-mnn/build.rs` | 864 | MNN span (wrapper/stubs/init/convert compilation, ABI `.so` copies, whole-archive link) + the same 10 helpers + class-7 stdlib detection + `which`/`copy_if_newer` |
| `cam-rust/cam-vulkan/build.rs` | 14 | Android `-landroid` force-link only. **No helpers today** — the DV move (pending, gated on `dv-blocks`) relocates `link_direct_vulkan()` here and *would* copy ~244 helper lines (sketch §3.3 option (a)) |
| `anw/build.rs` | 250 | Final-cdylib rpath/link block + Vulkan loader packaging + its **own** `find_clangpp()` (divergent, §2.4) |
| `cam-rust/cam-hal-android/build.rs` | 43 | Older-generation NDK sysroot setup (divergent, §2.3) |
| `build.rs` (repo root) | 43 | **Dead**: byte-identical to `cam-hal-android`'s; the root `Cargo.toml` is workspace-only (no `[package]`), so cargo never runs it. Tracked since `c56c21ca` |
| `libcamera-ipa/build.rs` | 18 | `--allow-shlib-undefined` + two rpaths with the same liblog-versioned-symbols comment as `anw`/`cam-mnn` — a third copy of that comment+flag pair |

Out of scope (checked, no NDK/C++ helpers): `cam-burn`/`cam-cpu`/`cam-tract` (SONAME-only build.rs),
`cam-types` (git-rev stamp), `cli` (entry-point link-args), `cam-binder`, `cam-hal`, `cam-core`,
`cam-onnx`, `cam-motion`, `cam-native-android`, `cam-disp`, `cam-ipa`, `cam-rectifier`,
`android-shim-app`, `isp-rectifier`.

### 1.2 The verbatim-shared helpers (cam-isp ↔ cam-mnn)

Mechanically diffed (`diff` on the extracted ranges, §1.4 method). "Drift" column = the *only*
differences found; **every code line is byte-identical** in all ten.

| # | Helper | cam-isp (lines) | cam-mnn (lines) | Size | Diff result / drift notes |
|---|---|---|---:|---|---|
| 1 | `setup_ndk_linker()` | 77–152 | 164–236 | ~75 | Code identical. Comment drift: cam-isp's says the libs are needed "by builds where an NDK sysroot was found … the host-targeted **ignored MNN probes** call the ANativeWindow C ABI" — **stale post-C2** (the MNN probes moved to cam-mnn in `b922fcd1`; cam-isp has none). cam-mnn's wording ("pulls in the MNN stack") is the accurate one |
| 2 | `find_ndk()` | 155–210 | 239–294 | 56 | Identical. Precedence: `ANDROID_NDK_HOME` → `NDK_HOME` → `~/Android/Sdk/ndk/<latest>` → `ndk-build` on PATH (shelled out) → `~/android-ndk`. **Never reads `ANDROID_NDK_ROOT`** (§2.4) |
| 3 | `target_ndk_arch()` | 214–226 | 298–310 | 13 | Identical |
| 4 | `target_ndk_triple()` | 230–242 | 314–326 | 13 | Identical |
| 5 | `ndk_api_level()` | 245–250 | 329–334 | 6 | Identical (`ANDROID_API_LEVEL`, default 24) |
| 6 | `ndk_host()` | 253–263 | 337–347 | 11 | Identical (`CARGO_CFG_HOST_TRIPLE` → `linux/darwin/windows-x86_64`) |
| 7 | `abi_dir()` | 270–272 | 354–356 | 3 | Identical (`repo_root()/lib/<abi_suffix()>`) |
| 8 | `abi_suffix()` | 287–315 | 371–399 | 29 | Identical code; doc-comment arrow alignment differs cosmetically |
| 9 | `setup_cc_for_android()` | 324–420 | 645–741 | 97 | **`diff` exit 0 — byte-identical.** Termux path (versioned triple, Termux `clang++`, Termux sysroot) vs cross host (NDK `clang++`, api-suffixed then bare fallback) |
| 10 | `repo_root()` | 504–509 | 748–753 | 6 | Identical except the `expect()` message names its own crate |
| | **Total** | | | **~335 lines** | Second copy = pure duplication; a third copy is planned (§1.3) |

### 1.3 The divergent / older-generation copies (the real drift)

| Copy | Lines | How it differs — and what that costs |
|---|---:|---|
| `cam-hal-android/build.rs` (and its dead twin, root `build.rs`) | 43 | Older generation, pre-dating every fix in the cam-isp/cam-mnn lineage: (a) emits `cargo:rustc-link-search-native=<path>` — **not the documented directive form** (`cargo:rustc-link-search=native=<path>`); cargo does not recognize the key, so the NDK sysroot search path is silently never emitted (at best a silent loss, at worst a version-dependent warning — verify on the next android cross build); (b) hardcodes `linux-x86_64` (no `ndk_host()` — breaks on darwin/windows hosts); (c) reads only `ANDROID_NDK_HOME` (no `NDK_HOME`, no SDK-dir discovery, no `ndk-build` inference). Its lib set (`cutils`, `camera_metadata`, `camera3`, `hidl`, `gralloc`, …) is AOSP-tree, not NDK — the sysroot search would not resolve those anyway, which is likely why the broken directive went unnoticed |
| `anw/build.rs` `find_clangpp()` (145–184) + rpath block (12–29, 43–49) | ~40 + ~25 | A *different* NDK resolution policy: `ANDROID_NDK_ROOT` **first**, then a hardcoded `~/android-sdk/ndk/29.0.14206865` (the build-apk.sh r29 pin), then `ANDROID_NDK_HOME`; prefers a **PATH-native** `aarch64-linux-android-clang++` with an exec-bit check (the Termux fix — NDK wrapper scripts are bash wrappers that fail without `/usr/bin/env`); API-35 candidates; host detection via `std::env::consts::OS` instead of `CARGO_CFG_HOST_TRIPLE`. The rpath block hardcodes `/data/data/com.termux/files/home/softisp/cam-rust/lib/aarch64-v8a` (twice) instead of `abi_dir()` — breaks *silently* if the repo ever moves. **Live consequence on this host (§2.4):** `find_ndk()` resolves `ANDROID_NDK_HOME` → NDK **r25** (`25.1.8937393`), while `find_clangpp()` under build-apk.sh resolves `ANDROID_NDK_ROOT` → NDK **r29** — one product build, two NDKs |
| `cam-vulkan/build.rs` (planned) | 14 → ~258 | The DV move (sketch §3.1 C1) relocates `link_direct_vulkan()` (51 lines, cam-isp-specific — stays crate-local) **plus** the helpers it calls: `setup_cc_for_android`(97) + `abi_dir`(3) + `abi_suffix`(29) + `find_ndk`(56) + `target_ndk_triple`(13) + `ndk_api_level`(6) + `ndk_host`(11) + `repo_root`(6) ≈ **244 lines copied**. The sketch recommends the copy (option (a)) and records this crate as the follow-up (option (b)) — this design *is* that follow-up; if the crate lands first, the DV move consumes it from day one and the third copy never exists |
| `libcamera-ipa/build.rs` | 18 | Shares only the `--allow-shlib-undefined` + `/system/lib64` + bionic-APEX rpath pair and the identical liblog-versioned-symbols comment with `anw/build.rs:50-60` and `cam-mnn/build.rs:546-558` — three copies of one comment+flag rationale. Minor, but it is the same "explain-once" argument |

### 1.4 Generalizable cam-mnn-only helpers (class-7 + utilities)

These exist once today (no duplication *yet*), but they are generic in substance and belong in the
shared crate so the next consumer (cam-vulkan's DV span, ORT's `libonnxruntime.so`) does not copy
them:

| Helper | cam-mnn lines | Substance |
|---|---|---|
| `detect_mnn_stdlib()` | 92–118 (27) | Class-7 core: soname scan (`libc++_shared.so`/`libc++.so` vs `libstdc++.so.6`) + mangled-marker fallback (`NSt3__1`/`NSt6__ndk1` vs `NSt7__cxx11`/`St6vector`) over the prebuilt `.so` bytes; emits `rerun-if-changed`. Generic: works for *any* prebuilt C++ shared object, not just MNN's |
| `apply_stdlib_flags()` | 120–149 (30) | Steers a `cc::Build` at the detected stdlib on Linux hosts (`-stdlib=libc++` + compiler probe); no-op on Android. Generic |
| `which()` | 151–158 (8) | Minimal PATH probe (build scripts have no `which` dep). Generic — and note `find_ndk()` step 3 shells out to the `which` *binary* instead, an inconsistency the crate should eventually unify (a host without the `which` binary silently loses that discovery step) |
| `copy_if_newer()` | 841–864 (24) | mtime-guarded copy + warning + `rerun-if-changed`. Generic |

### 1.5 Duplication totals

| Category | Lines duplicated today |
|---|---:|
| Second verbatim copy (cam-mnn's 10 helpers) | ~335 |
| Older-generation copies (cam-hal-android 43 + dead root 43) | 86 |
| Divergent anw copy (`find_clangpp` + hardcoded rpaths) | ~65 |
| **Today's total** | **~486** |
| Planned third verbatim copy (DV move, if option (a)) | +244 |
| **After the DV move, without the crate** | **~730** |

---

## 2. Drift analysis — why "near-verbatim" is not "safe"

### 2.1 The fix-propagation history (`git log -S`)

- The cam-isp helpers have a long lineage: `99bf6287` (NDK ABI support) → `de8d42b0` (DV engine) →
  `c47b8d97` (2026-11-25) → `b922fcd1` (C2, copied into cam-mnn) → `f9dc38dc` (C2 scar restore).
- **`c47b8d97` is the cautionary tale.** It moved the four `-l` emissions (`log`, `android`,
  `c++_shared`, `mediandk`) in `setup_ndk_linker()` from *after* the NDK lookup (emitted only when an
  NDK checkout was found) to *before* it (always emitted), because host-targeted ignored MNN probes
  need `-landroid` even with no NDK configured. That fix landed in **cam-isp's copy only**. cam-mnn
  inherited it solely because C2 copied cam-isp's *post-fix* file three weeks later. Had the copy
  happened a week earlier, cam-mnn would have shipped the pre-fix behavior — and the two copies would
  differ in a way no gate checks (both build green; the difference only bites a no-NDK host).
- Since C2, **zero commits** have touched `cam-mnn/build.rs` or `anw/build.rs`; `cam-isp/build.rs`
  was touched twice (`f9dc38dc` restore — spans, not helpers; `3193cfd2` — added two
  `rerun-if-changed` lines for image-shader artifacts). So the two main copies are code-identical
  *today* — but that is a snapshot, not a guarantee. The old-generation copies (§1.3) prove what
  happens over a longer horizon: fixes land in the copy someone is looking at, and the others rot.

### 2.2 Comment rot inside the identical copies

cam-isp's `setup_ndk_linker` comment still reads "the host-targeted **ignored MNN probes** call the
ANativeWindow C ABI and need `-landroid`" — but C2 moved every MNN probe out of cam-isp. A reader of
`cam-isp/build.rs` today is given a false rationale for a load-bearing line (the always-emit ordering
is exactly what keeps no-NDK host builds linkable). cam-mnn's copy carries the corrected wording.
Duplicated *prose* drifts independently of duplicated *code*; a shared crate states the rationale
once, correctly, next to the single implementation.

### 2.3 The old-generation bug class

`cam-hal-android`'s `cargo:rustc-link-search-native=` is not a directive cargo recognizes (the
documented form is `cargo:rustc-link-search=native=<path>`, used correctly by both main copies).
Unknown `cargo:` keys are ignored, so the sysroot search is silently lost — the crate links against
whatever sysroot the toolchain happens to provide, and the bug surfaces only as a confusing linker
error on a host without a default NDK at the hardcoded `linux-x86_64` path. This is precisely the
"drifted copy = bug source" case: the same function, fixed in one place, broken in another, with no
mechanism to notice. (Verify the silent-ignore behavior on the next cam-hal-android cross build —
it has never been exercised in CI: the crate is clippy-gated `--lib` on x86_64 hosts, where the
android branch never runs.)

### 2.4 The live two-NDK divergence (anw vs the shared helpers)

On this host, right now: `ANDROID_NDK_HOME=/…/android-sdk/ndk/25.1.8937393` (r25) and
`~/android-sdk/ndk/29.0.14206865` (r29, the pin `build-apk.sh:21` exports as `ANDROID_NDK_ROOT`).
`find_ndk()` (cam-isp/cam-mnn) reads `ANDROID_NDK_HOME` → **r25**; `find_clangpp()` (anw) reads
`ANDROID_NDK_ROOT` first → **r29**. A full APK build therefore compiles the MNN wrapper with one
NDK's clang/sysroot and the Vulkan loader with another's. It works today (both are clang+libc++),
but it is undefined-behavior-adjacent: two toolchains producing one product's binaries, with no
single place that states which NDK the product pins. The shared crate is where that policy should
live — see open question Q3.

### 2.5 The C2 scar (the structural argument)

`f9dc38dc`: the C2 span move deleted `link_direct_vulkan()` + `link_onnxruntime()` from
`cam-isp/build.rs` while their `main()` call sites stayed — breaking **every** `ort`/`direct_vulkan`
build (cam-vulkan via build-apk.sh:66, anw's feature, `--all-features`, CI) with all local gates
green, because no gate combo enabled those features. The scar's lesson for this design: **spans and
call sites are the dangerous things to move; helpers are the safe things to share.** The migration
below therefore never moves a span — spans stay in their owning `build.rs` and call into a stable
crate API. If a consumer forgets to call a helper, the failure is a loud link error (missing
`-landroid`/`-lc++_shared` → undefined symbols at the cdylib link), not silent rot.

---

## 3. Class-7 context: what landed, what remains

### 3.1 What the class-7 entry asked for (2026-12-10, ROADMAP ~:1465)

The with-MNN CI link jobs failed with `undefined symbol:
MNN::Interpreter::getSessionInputAll[abi:cxx11]…` — the MNN libs are clang+libc++ while the Rust-side
wrapper compiled with host g++/libstdc++. The prescribed fix: "a new build-support crate
`cam-rust/cam-isp-cpp` owning the whole C++ span (stdlib auto-detect from `libMNN.so`, compiler
selection, the wrapper units, NDK setup, the runtime `-l`), plus CI coverage of the {android, linux}
× {clang, gcc} combos". Deferred by decision on 2026-12-10.

### 3.2 What C2 landed (and why the original framing needs one refinement)

C2 landed the **stdlib auto-detect half** in `cam-mnn/build.rs`: `detect_mnn_stdlib()` (soname scan +
mangled markers), `apply_stdlib_flags()` (Linux `-stdlib=libc++`), and the runtime `-l` selection
(`c++_shared` / `c++`+`c++abi` / `stdc++`). The ROADMAP's C2 entry records this as "subsumes the
deferred `cam-isp-cpp` crate proposal" — but C2 follow-up 5 records the truth: the *crate* was never
created; the helpers were copied instead, and the duplication survived.

**The refinement:** the 2026-12-10 framing ("own the whole C++ span") predates C2, when every span
lived in `cam-isp/build.rs`. Post-C2 the spans are crate-specific by construction — `link_mnn()`
links MNN's libs from crate-local paths, `link_direct_vulkan()` links `softisp_vulkan`,
`link_onnxruntime()` links ORT — and they need crate-local `OUT_DIR`, cdylib names and include
trees. A shared crate cannot own them without re-creating the monolith C2 dismantled. What the
shared crate *can* and should own is the generic half every span needs:

1. **NDK discovery + linker setup** (`find_ndk`, `ndk_host`, `ndk_api_level`, `target_ndk_arch`,
   `target_ndk_triple`, `setup_ndk_linker` + the sysroot search emission with the bionic-ifunc
   ordering rationale — the longest, most load-bearing comment in any build.rs);
2. **ABI mapping** (`repo_root`, `abi_dir`, `abi_suffix`) + the runtime-rpath emission block
   (duplicated in spirit by cam-isp's `main()` and anw's);
3. **`cc::Build` Android cross-compile setup** (`setup_cc_for_android` — the Termux-vs-NDK branch);
4. **Class-7 stdlib detection/flags** (generalized from MNN-specific to any prebuilt `.so`);
5. **File utilities** (`copy_if_newer`, `which`).

The {android, linux} × {clang, gcc} CI matrix half of class-7 remains outstanding and orthogonal —
the crate makes it cheaper (one test surface for the combos) but does not deliver it (§8, F6).

---

## 4. The proposal

### 4.1 Name and location

- **Location:** `cam-rust/cam-build-support/` (workspace member, path dep like every sibling).
- **Name:** `cam-build-support` (crate name), directory as above. The ROADMAP/class-7 working name
  `cam-isp-cpp` is now misleading on two counts: it owns NDK *linker* setup and ABI mapping, not
  just C++ compilation; and "isp" names a crate that no longer owns any of it. **Rename decision =
  open question Q1** (the ROADMAP entry is parent-owned; a note lands with the decision).
- **License:** GPL-3.0-or-later (workspace convention). No features. No workspace dependencies —
  **leaf rule** (§7 R2).

### 4.2 Shape: plain lib consumed via `[build-dependencies]`

Cargo has no special "build-script helper crate" kind: a `build.rs` is an ordinary program that may
link any crate listed in `[build-dependencies]` (compiled for the *host*, available at build time).
So the shape is simply a plain library:

```toml
# cam-rust/cam-build-support/Cargo.toml
[package]
name = "cam-build-support"
version = "0.1.0"
edition = "2021"
license = "GPL-3.0-or-later"
description = "Build-time NDK/ABI/stdlib support for softisp's C++ build spans"

[lib]
doctest = false          # build-time helpers; doc examples are not the test surface

[dependencies]
cc = "1"                 # the ONLY dependency (plus std). Leaf rule — see R2.
```

Why a plain lib and not the alternatives:

- **Not a proc-macro / build-script framework:** the helpers are env-var + path + `cc::Build`
  logic; there is nothing to generate or expand. A macro would add a compile-stage dependency for
  zero benefit.
- **Not a `pub mod` inside cam-isp (or any consumer):** a `build.rs` cannot use its own crate's lib
  (build scripts run before the lib is built, and self-reference is impossible) — *that is exactly
  why each crate grew its own copy*. The shared crate is the only way to state these helpers once.
- **Not a script/xtask:** these are per-crate compile/link decisions that cargo must make from
  inside each crate's build script, not orchestration.

Advantages over the status quo, beyond de-duplication:

1. **Testability.** No build.rs in this repo contains a single unit test (build scripts can't). The
   crate gets real `#[cfg(test)]` coverage of the pure logic — `abi_suffix`'s 10-way mapping, the
   class-7 byte classifier, host-triple parsing — the first testable build logic in the repo. Design
   rule: every env-reading wrapper has a pure `_for`/`_in` core; tests exercise the cores only
   (no `std::env::set_var` races — `set_var` is unsafe in edition 2024, and the pure cores
   future-proof the crate regardless of edition migrations).
2. **One rationale, one place.** The bionic-ifunc `-L` ordering comment, the Termux versioned-triple
   comment, the class-7 soname-scan comment, the liblog-versioned-symbols comment: each exists once,
  current, next to the code that needs it (§2.2).
3. **Fix propagation stops being luck** (§2.1): a fix to `find_ndk` applies to every consumer at
   once.
4. **cc version alignment.** The crate re-exports `cc` (`pub use cc;`); consumers can drop their own
   `cc = "1"` and write `cam_build_support::cc::Build::new()` — one source of truth for the cc
   version across all build spans (decision Q5; consumers may also keep their own `cc = "1"` — same
   major, single lockfile resolution either way).

### 4.3 API sketch

```rust
// cam-rust/cam-build-support/src/lib.rs
//
// Build-time support for softisp's C++/NDK build spans. Pure std + cc;
// NO workspace crate may depend on this except via [build-dependencies],
// and this crate must never depend on a workspace crate (build-graph
// cycle rule — see docs/architecture/20261221-build-support-crate.md R2).
// Functions that emit `cargo:` directives document it at the fn.

pub use cc; // re-export: consumers build cc::Build through here (Q5)

pub mod abi;        // ABI dir/suffix mapping + repo_root + rpath emission
pub mod ndk;        // NDK discovery, arch/triple/api/host, linker setup
pub mod cc_android; // cc::Build Android cross-compile setup
pub mod stdlib;     // class-7 C++ stdlib auto-detect + flag/-l steering
pub mod fsx;        // copy_if_newer, which

// ── ndk.rs ────────────────────────────────────────────────────────────
/// Verbatim copy of today's find_ndk(): ANDROID_NDK_HOME → NDK_HOME →
/// ~/Android/Sdk/ndk/<latest> → `which ndk-build` → ~/android-ndk.
/// (Q3: ANDROID_NDK_ROOT precedence is a deliberate follow-up, NOT v1.)
pub fn find_ndk() -> Option<PathBuf>;
pub fn find_ndk_in(home: &Path, env: &impl EnvLookup) -> Option<PathBuf>; // pure core (tests)
pub fn ndk_host() -> &'static str;                    // CARGO_CFG_HOST_TRIPLE → prebuilt dir
pub fn ndk_host_for(host_triple: &str) -> &'static str; // pure core
pub fn ndk_api_level() -> u32;                        // ANDROID_API_LEVEL, default 24
pub fn target_ndk_arch() -> &'static str;             // → aarch64/arm/x86_64/i686/riscv64
pub fn target_ndk_arch_for(arch: &str) -> &'static str;   // pure core
pub fn target_ndk_triple() -> String;                 // → aarch64-linux-android, …
pub fn target_ndk_triple_for(arch: &str) -> String;   // pure core
pub fn ndk_sysroot() -> Option<PathBuf>;              // find_ndk()+ndk_host()+/sysroot
pub fn emit_ndk_sysroot_search() -> bool;             // API-level dir FIRST (bionic-ifunc
                                                      // ordering rationale lives here, once);
                                                      // returns whether a sysroot was found
pub fn emit_ndk_runtime_libs(libs: &[&str]);          // emits cargo:rustc-link-lib per name
pub const DEFAULT_NDK_RUNTIME_LIBS: &[&str] = &["log", "android", "c++_shared", "mediandk"];
pub fn setup_ndk_linker();                            // = emit_ndk_runtime_libs(DEFAULT) +
                                                      //   emit_ndk_sysroot_search()
                                                      //   (byte-identical emissions to today)

// ── abi.rs ────────────────────────────────────────────────────────────
pub fn repo_root() -> PathBuf;                        // CARGO_MANIFEST_DIR/.. (generic message)
pub fn abi_dir() -> PathBuf;                          // repo_root()/lib/<abi_suffix()>
pub fn abi_suffix() -> String;                        // env-reading wrapper
pub fn abi_suffix_for(arch: &str, os: &str) -> String; // pure core (the 10-way table)
pub fn emit_runtime_rpaths();                         // $ORIGIN + $ORIGIN/lib/{arm64,aarch64}-v8a
                                                      // + abi_dir + /system/lib64 + /vendor/lib64
                                                      // + bionic APEX + /usr/lib{,64} + /usr/local/lib
                                                      // (the cam-isp main() block, once; consumers
                                                      //  add their own extras — anw's hardcoded
                                                      //  Termux paths are drift to fix, Q6)

// ── cc_android.rs ─────────────────────────────────────────────────────
/// Verbatim copy of today's setup_cc_for_android():
///  - Android-on-Android (Termux): versioned triple for clang
///    (`aarch64-linux-android24`), Termux clang++ (or $CXX), Termux sysroot;
///  - cross host: NDK clang++ (api-suffixed, then bare fallback), target, sysroot.
pub fn setup_cc_for_android(build: &mut cc::Build);

// ── stdlib.rs (class 7, generalized from cam-mnn) ─────────────────────
/// Soname scan + mangled-marker fallback over a prebuilt .so's bytes.
/// Emits cargo:rerun-if-changed for `so`. None = inconclusive/absent.
pub fn detect_stdlib(so: &Path) -> Option<&'static str>;
pub fn classify_stdlib(bytes: &[u8]) -> Option<&'static str>; // pure core (tests, no fs)
/// Linux-host steering: libc++ → -stdlib=libc++ + compiler probe; no-op on
/// Android (setup_cc_for_android owns the compiler there) / libstdc++ / None.
pub fn apply_stdlib_flags(build: &mut cc::Build, stdlib: Option<&'static str>);
/// The runtime -l trio: android → c++_shared; libc++ → c++ + c++abi;
/// else → stdc++ (the historical default for libstdc++/unknown).
pub fn emit_stdlib_link_libs(stdlib: Option<&'static str>);

// ── fsx.rs ────────────────────────────────────────────────────────────
pub fn copy_if_newer(src: &Path, dst: &Path);  // warning + rerun-if-changed semantics
pub fn which(prog: &str) -> Option<PathBuf>;   // PATH probe (Rust, no subprocess)
pub fn which_in(prog: &str, path: &std::ffi::OsStr) -> Option<PathBuf>; // pure core
```

Design notes:

- **Emission side effects are documented, not hidden.** Several fns emit `cargo:` directives (as
  every build.rs helper does today); each carries a `// Emits: …` doc line. This matches the cc
  crate's own precedent and keeps the call sites readable.
- **Verbatim-extraction discipline.** v1 bodies are the cam-mnn copies *unchanged* (the newest
  lineage: post-`c47b8d97` fix, post-C2 comments) except: the `repo_root()` expect message genericizes;
  the stale cam-isp comment variant is dropped in favor of cam-mnn's accurate wording; `find_ndk`
  keeps its `which`-binary subprocess for v1 (unifying it with the Rust `which_in` is a deliberate
  follow-up F5 — portability win, but a behavior change that deserves its own review).
- **The lib set is parameterized** (`emit_ndk_runtime_libs`) so cam-hal-android's AOSP-tree lib list
  can reuse the discovery/sysroot machinery without inheriting `mediandk`/`c++_shared` (§6 M4).

### 4.4 Who depends on it

| Consumer | How | Phase |
|---|---|---|
| `cam-mnn` | `[build-dependencies]`; build.rs keeps `link_mnn`/`link_mnnconvert`/`mnn_*` path helpers local | M1 (first switch — locally verifiable against `~/MNN`, CI-covered by `rust-test-mnn`) |
| `cam-isp` | `[build-dependencies]`; ort + direct_vulkan spans stay local, call the crate | M2 |
| `cam-vulkan` | `[build-dependencies]` from day one of the DV move (replaces sketch §3.3 option (a)'s copy) | M3 (gated on the DV move + `dv-blocks`, *not* on this crate) |
| `anw` | phase 2: `abi::abi_dir` for the hardcoded Termux rpaths (anw/build.rs:18,43,45 → `abi_dir()`-derived, survives a repo move); `emit_runtime_rpaths` is **not** in the landed crate, so `abi_dir()` is used directly; `find_clangpp` decision Q6 open — `find_clangpp()` left untouched | M4 done (local `build-apk.sh` + `readelf -d libsoftisp.so` before/after only — no CI gate; R6) |
| `cam-hal-android` | phase 2: `ndk::*` adoption **skipped** — Q7 undecided (no android cross build to confirm; `emit_ndk_runtime_libs`/`ndk_sysroot`/`emit_ndk_sysroot_search` are not in the landed crate). Old-generation `cargo:rustc-link-search-native=` directive bug fixed in passing (build.rs:35 → `cargo:rustc-link-search=native=`); the sysroot block stays crate-local | M4 optional, Q7 open — directive fix only |
| `libcamera-ipa` | not needed (no helpers; only the comment trio — documented in-crate instead) | — |

---

## 5. Dependency diagram

```
                         ┌──────────────────────────────────────┐
                         │   cam-build-support  (plain lib)     │
                         │   deps: cc = "1" + std ONLY          │
                         │   (leaf — no workspace deps, R2)     │
                         │   ndk · abi · cc_android · stdlib ·  │
                         │   fsx                                │
                         └──────────────────┬───────────────────┘
                                            │
            [build-dependencies] — compiled for the HOST, used by build.rs only
                                            │
     ┌──────────────┬───────────────────────┼──────────────────────┬─────────────────┐
     │              │                       │                      │                 │
┌────▼─────┐  ┌─────▼──────┐        ┌───────▼──────┐       ┌───────▼──────┐   ┌──────▼───────┐
│ cam-isp  │  │  cam-mnn   │        │  cam-vulkan  │       │    anw       │   │cam-hal-      │
│build.rs: │  │ build.rs:  │        │ build.rs:    │       │ build.rs:    │   │android       │
│ ort span │  │ MNN span + │        │ DV span      │       │ loader pkg + │   │ (phase 2,    │
│ + DV span│  │ class-7    │        │ (post-move;  │       │ rpaths       │   │ optional)    │
│ (M2)     │  │ (M1)       │        │  consumes    │       │ (M4, phase 2)│   │              │
│          │  │            │        │  crate M3)   │       │              │   │              │
└──────────┘  └────────────┘        └──────────────┘       └──────────────┘   └──────────────┘

  Runtime graph is UNCHANGED: none of these edges is a [dependencies] edge.
  cam-isp → cam-mnn / cam-vulkan → cam-isp runtime edges are untouched by this crate.

  Dead code to delete (M0 side commit): build.rs (repo root) — workspace-only root,
  no [package], byte-identical to cam-hal-android's; cargo never runs it.
```

---

## 6. Migration sequence (commit-by-commit, each gate-green)

Global rules for every step (the C2 scar, generalized — §2.5):

1. **Never move a span or its call site** in a migration commit. Spans stay in their owning
   `build.rs`; only helper *definitions* are replaced by crate *calls*.
2. **Run the feature combos that consume the touched helpers.** The hermetic rectifier/no-MNN gates
   do NOT enable `ort`/`direct_vulkan`/MNN — blocker 2 (`f9dc38dc`) proved a green local gate can
   hide a broken span. Each step below lists its consuming combos.
3. **Verify equivalence at the artifact level**, not "it compiled": for each switched crate, capture
   `readelf -d` (DT_NEEDED + RUNPATH/RPATH) of the produced `.so` before and after — the emission
   set must be identical. (Build-script emission diffing is awkward; artifact diffing is not.)
4. **Shared target-dir protocol** (AGENTS §1.10): `find . -name '*.rs' -not -path './target/*'
   -exec touch {} +` + `cargo clean -p <crate-under-test> …` before each verification build.

### M0 — create the crate (PR-1; zero consumers)

- New `cam-rust/cam-build-support/` per §4.2–4.3; helpers extracted verbatim from
  `cam-mnn/build.rs` (newest lineage) with pure-core twins + unit tests:
  - `abi_suffix_for`: the 10-way arch×os table (incl. the unknown-arch → `armeabi-v7a` warning path);
  - `target_ndk_arch_for` / `target_ndk_triple_for` / `ndk_host_for`: mapping tables;
  - `classify_stdlib`: synthetic byte slices carrying `libc++_shared.so` / `libstdc++.so.6` /
    `NSt6__ndk1` / `NSt7__cxx11` / none → `Some("libc++")` / `Some("libstdc++")` / `None`;
  - `which_in`: temp dir with an executable file;
  - `find_ndk_in`: a fake home tree (SDK dir with version dirs; `~/android-ndk`).
- Workspace `members` += the crate; `Cargo.lock` updated (commit it).
- `ci.yml` (deliberate `ci:` change, separate commit on the same branch): add `cam-build-support`
  to the rust-lint + rust-lint-full clippy loops and the rust-test test loop. clean-rebuild jobs
  pick it up automatically (build-dep of cam-isp/cam-mnn).
- Side commit: delete the dead root `build.rs` (Q8 confirms nothing references it).
- **Gate:** `cargo fmt --all -- --check`; `cargo clippy -p cam-build-support --lib -- -D warnings`;
  `cargo test -p cam-build-support --lib`; the full workspace gates unchanged (no consumer touched —
  green by construction). **No behavior change anywhere.**

### M1 — switch cam-mnn (PR-2)

- `[build-dependencies]` += `cam-build-support = { path = "../cam-build-support" }` (keep `cc = "1"`
  for now — the re-export switch is a later cleanup, Q5). Replace the 10 helper definitions +
  `detect_mnn_stdlib`/`apply_stdlib_flags`/`which`/`copy_if_newer` bodies with crate calls;
  `link_mnn`/`link_mnnconvert`/`mnn_*` path helpers stay local. The `MNN_PREBUILT_WRAPPER` path,
  the whole-archive block and the liblog comment stay byte-identical.
- **Gate (MNN host — `~/MNN` has `build_isp` artifacts per ROADMAP C2 follow-up 1):**
  `cargo check -p cam-mnn` + `cargo clippy -p cam-mnn --lib -- -D warnings` with the
  `MNN_DIR`/`MNN_LIB_DIR`/`MNN_CONVERT_DIR` env from ci.yml's rust-lint-full; CI `rust-test-mnn`
  + `rust-lint-full` at the tip.
- **Equivalence:** `readelf -d libcam_mnn.so` before/after — identical DT_NEEDED (MNN, MNN_Vulkan,
  MNN_Express, c++_shared/stdc++ per detected stdlib, log, android, mediandk) and RUNPATH.
- C2-scar exposure: minimal (no span moves), but the with-MNN job is the real gate — run it, don't
  lean on the local check alone.

### M2 — switch cam-isp (PR-3)

- Same replacement for cam-isp's copies; the ort + `direct_vulkan` spans and their `main()` call
  sites stay untouched. The stale "ignored MNN probes" comment dies with the copy (the crate carries
  the accurate wording).
- **Gate — every consuming combo (blocker-2 lesson):**
  - `cargo clippy -p cam-isp --lib --features rectifier -- -D warnings` +
    `cargo test -p cam-isp --lib --features rectifier --no-fail-fast` (the 1029-test baseline);
  - `ORT_SKIP_DOWNLOAD=1 cargo check -p cam-isp --lib --all-features` (ort + cabi + rectifier);
  - `cargo check -p cam-isp --lib --features direct_vulkan` (compiles `direct_vulkan.cpp`; on this
    host links `-lsoftisp_vulkan` from `cam-rust/lib/aarch64-v8a` — the sketch §3.2 caveat applies);
  - `cargo check -p cam-vulkan` (the DV consumer, `features = ["direct_vulkan"]`);
  - `readelf -d` equivalence on `libcam_vulkan.so` / the cam-isp cdylib artifacts.

### M3 — cam-vulkan consumes it (after/with the DV move)

- Sequencing: the DV move is gated on `dv-blocks` (sketch R1); **this crate is not gated on the DV
  move** — they are independent, and whichever lands first wins:
  - crate first → the DV move's C1 adds `cam-build-support` to cam-vulkan's `[build-dependencies]`
    and the ~244-line helper copy never exists (sketch §3.3 option (b) becomes the default);
  - DV move first (option (a) copy landed) → M3 replaces the copies in a rebase-safe follow-up.
- Coordinate with the DV move branch at landing time (its §6 follow-up 3 is this crate).

### M4 — phase 2 (optional, each its own small PR)

- **anw:** DONE — `abi::abi_dir` replaces the hardcoded Termux rpaths (anw/build.rs:18,43,45); the
  rpath set is now `abi_dir()`-derived and survives a repo move. `emit_runtime_rpaths` is **not** in
  the landed crate (the API landed with `abi_dir`/`repo_root` only), so `abi_dir()` is used directly.
  `find_clangpp` decision Q6 is open — `find_clangpp()` was left untouched (no crate call). Verified
  locally with `build-apk.sh`/`build-test-libs.sh` + `readelf -d libsoftisp.so` before/after (anw has
  no CI gate — R6).
- **cam-hal-android:** `ndk::*` adoption **skipped** — Q7 undecided (no android cross build to
  confirm; `emit_ndk_runtime_libs`/`ndk_sysroot`/`emit_ndk_sysroot_search` are not in the landed
  crate, so full adoption would need new crate API). The old-generation `cargo:rustc-link-search-native=`
  directive bug **was fixed in passing** (build.rs:35 → `cargo:rustc-link-search=native=`); cargo does
  not recognize the `-native=` key so the sysroot search path was silently never emitted. The sysroot
  block stays crate-local.
- **libcamera-ipa/anw/cam-mnn comment trio:** the `--allow-shlib-undefined` + liblog-versioned
  rationale gets one home (a crate doc section or a tiny `emit_shlib_undefined_relaxation()` helper);
  the three build.rs files cite it. Left as follow-up (not part of this M4 slice).

---

## 7. Risks

| # | Risk | Assessment / mitigation |
|---|---|---|
| **R1** | **The C2 build-span-orphan scar** — a span move once deleted link fns with green gates (`f9dc38dc`). | The migration never moves spans (global rule 1); spans keep their call sites. A consumer that forgets to call a helper fails **loudly** at link (missing `-landroid`/`-lc++_shared` → undefined symbols in the cdylib), not silently. Every step runs the consuming feature combos (rule 2) and checks `readelf -d` equivalence (rule 3). |
| **R2** | **Build-graph cycle.** Cargo *allows* workspace crates as build-deps (precedent: cam-burn's build.rs imports `cam_isp::pipeline`), so the danger is real only if this crate ever depends on a consumer. | **Leaf rule, enforced in review + crate docs:** `[dependencies]` = `cc` + std only; never any workspace path dep. A `cargo tree -p cam-build-support` check belongs in the crate's doc comment. |
| **R3** | **Host vs target compilation.** Build-deps compile for the *host*; the helpers read the *consumer's* target env (`CARGO_CFG_TARGET_*`) at call time — same semantics as today's in-build.rs copies, but a newcomer could assume the crate is target-built. | Documented in the crate root. The crate itself must be host-portable (no android-only APIs) — all helpers are env/path/bytes logic; its own tests run on CI x86_64 *and* Termux aarch64. |
| **R4** | **Feature-gating differences between consumers.** cam-isp calls helpers under `#[cfg(feature = "ort"/"direct_vulkan")]`; cam-mnn unconditionally (its build.rs exists only with MNN libs present); cam-vulkan (post-move) unconditionally; anw under `target_os = "android"`. | The crate has **no features** — gating stays entirely at call sites. No cfg interplay is introduced; the crate compiles on every host regardless of which spans are enabled. |
| **R5** | **NDK pin / env divergence** (§2.4): `find_ndk` ignores `ANDROID_NDK_ROOT` (build-apk.sh's pin) → r25 vs r29 split on this host; API 24 (shared) vs 35 (anw candidates); anw hardcodes the r29 path. | v1 is **verbatim** — no resolution behavior changes silently. The unification (ANDROID_NDK_ROOT precedence, API-level policy) is an explicit, separately-reviewed follow-up (Q3/Q4, F1). The divergence is documented in the crate's `ndk` module doc so the next reader sees it. |
| **R6** | **CI coverage gaps.** anw/libcamera-ipa/cam-ipa-sk are excluded from every CI job (ci.yml:346 + the with-MNN doc step) — M4's anw step has **no CI gate**; no android cross-build job exists at all, so the crate's android-path helpers are exercised only on the Termux host + user APK builds (same posture as today's copies). | M4 anw step: local `build-apk.sh` + `readelf -d` before/after is the gate, stated in the PR. The missing android cross-build job is the class-7 matrix follow-up (F6), not this crate's to solve. |
| **R7** | **No-MNN doc-test posture** (sketch R6 analog). The crate has no MNN dep → builds anywhere; as a workspace member it joins `--workspace --doc` runs (no-MNN job includes it; `doctest = false` or hermetic examples only). The DV C++ link question (`libvulkan-dev` on the no-MNN runner) is the **DV move's** risk, not the crate's — but when the DV move adds a cam-vulkan clippy step (sketch §3.4), the crate is in that job's build set automatically as a build-dep. | `doctest = false` in v1 (build-time helpers; the unit tests are the test surface). No new system deps (cc is already used by cam-isp/cam-mnn on every runner). |
| **R8** | **Testability vs env races.** Testing env-reading helpers via `std::env::set_var` is racy (and `set_var` is unsafe in edition 2024). | Pure-core API design (§4.3): every wrapper has a `_for`/`_in` twin; tests touch cores only. This is also better API for any future non-build.rs caller. |
| **R9** | **`cc` version skew** between the crate and consumers that keep their own `cc = "1"`. | Same major, single workspace lockfile → one resolved version. The `pub use cc;` re-export (Q5) removes the skew class entirely. |

---

## 8. CI implications

Which jobs compile what (current ci.yml job map: `rust-lint`, `rust-lint-full`, `rust-test`,
`rust-test-burn`, `rust-test-mnn`, `rust-clean-rebuild`, `rust-clean-rebuild-mnn`, `python`,
`model-validation`, `docs`, `summary`):

| Job | Today | With the crate |
|---|---|---|
| `rust-lint` (fmt+clippy, no MNN; builds cam-isp `rectifier`, cam-hal-android, …) | cam-isp's build.rs compiles its own helper copies | crate compiles as cam-isp's build-dep; **add** `cargo clippy -p cam-build-support --lib -- -D warnings` line (deliberate `ci:` change, M0) |
| `rust-lint-full` (with MNN; loop includes cam-mnn) | cam-mnn's build.rs copies | same addition; the MNN env vars (`MNN_DIR`/`MNN_LIB_DIR`/`MNN_CONVERT_DIR`) keep feeding cam-mnn's build.rs → crate's `detect_stdlib` |
| `rust-test` (no MNN) | per-crate `--lib` test loop | **add** `cargo test -p cam-build-support --lib` (the new unit tests run here + on Termux locally) |
| `--workspace --doc` steps (ci.yml:346 no-MNN, ~:596 with-MNN) | exclude cam-ipa/anw/libcamera-ipa/cam-ipa-sk/cam-mnn | the crate is a member → doc-tested unless `doctest = false` (chosen, R7); builds cleanly in both (no MNN dep) |
| `rust-test-mnn` | builds cam-mnn (the real MNN gate) | crate compiles there too; M1's equivalence evidence comes from this job |
| `rust-clean-rebuild(-mnn)` | clean workspace builds | crate rebuilds from scratch automatically (build-dep) — the job's no-stale-artifact purpose extends to it for free |
| anw / libcamera-ipa / cam-ipa-sk | **never built in CI** (excluded) | unchanged — M4 anw adoption is local-verified only (R6) |
| android cross-build | **does not exist** | unchanged; the class-7 {android,linux}×{clang,gcc} matrix (F6) would be the first job to exercise the crate's android paths in CI |

No new runner system packages. `Cargo.lock` changes in M0 (path-dep addition) — the cargo cache key
(`hashFiles('Cargo.lock')`) invalidates once, as expected.

---

## 9. Recommended first PR

**PR-1 = M0: create `cam-rust/cam-build-support` with the verbatim-extracted helpers + pure-core
unit tests + CI loop lines + dead-root-`build.rs` deletion. Zero consumers.**

Why this is the right first PR:

- **It is the §4 discussion artifact.** AGENTS.md §4 forbids new crates without discussion; a
  concrete crate (API, tests, leaf rule, no runtime surface, no features) makes the discussion
  concrete. Reviewers judge the shape, not an abstraction.
- **Independently verifiable, green by construction.** No consumer changes → every existing gate is
  untouched; the crate's own gate is `fmt` + `clippy -D warnings` + ~20 unit tests that have never
  existed for any build logic in this repo.
- **It pins the API before any risk-bearing switch.** M1/M2 (the consumer switches) are the steps
  with real failure modes; they should consume a frozen, tested API, not negotiate it mid-migration.
- **It de-risks M1–M2 mechanically:** once the crate exists and its emissions are proven by tests,
  each consumer switch is a delete-and-call change verified by `readelf -d` equivalence.
- **The alternative first PR** (crate + cam-mnn switch in one branch, M0+M1) is defensible if the
  user prefers fewer round-trips — M1 is locally verifiable against `~/MNN` and CI-covered by
  `rust-test-mnn`. It is *not* recommended to start with cam-isp (M2): its spans are the
  feature-gated ones the hermetic gates miss (blocker 2), so it deserves a PR that follows a
  proven-switch (M1), not the first contact.

---

## 10. Open questions (for the user's decision)

1. **Q1 — Name.** `cam-build-support` (recommended: the crate owns NDK linker setup, ABI mapping
   and stdlib detection, not just C++ spans) vs the ROADMAP/class-7 working name `cam-isp-cpp`
   (misleading post-C2; also names a crate that owns none of it). A rename needs a ROADMAP note
   (parent-owned doc).
2. **Q2 — Scope.** Generic helpers only (recommended, §3.2) vs the original class-7 "own the whole
   C++ span" (pre-C2 framing; the spans are crate-specific now and cannot be shared without
   re-creating the monolith C2 dismantled).
3. **Q3 — `ANDROID_NDK_ROOT` in `find_ndk` precedence.** Add it (fixes the live r25/r29 split on
   this host and matches build-apk.sh's pin) vs keep v1 verbatim (zero behavior change).
   Recommended: add, as a separate follow-up commit after M1, with the divergence documented.
4. **Q4 — API-level policy.** Unify 24 (`ndk_api_level` default, shared copies) vs 35 (anw's
   clang++ candidates)? Keep per-crate for now; the crate exposes `ndk_api_level()` verbatim.
5. **Q5 — `cc` wiring.** Crate re-exports `cc` and consumers drop their own `cc = "1"` (recommended:
   single source of truth) vs consumers keep `cc = "1"` (smaller diff in M1/M2).
6. **Q6 — anw's `find_clangpp`.** Keep local (Termux-specific: PATH-native preference + exec-bit
   check + r29 pin) vs contribute the Termux preference to the crate as a documented variant
   (`find_clangpp(options)`)? The hardcoded r29 path arguably belongs in a shared toolchain-pin
   module — flagged, not proposed (scope creep).
7. **Q7 — cam-hal-android adoption (M4).** Worth the churn? Its lib set is AOSP-tree (the sysroot
   search won't resolve `camera3.so` etc. anyway); the win is discovery + host-portability + the
   valid directive form. Confirm the `rustc-link-search-native=` silent-ignore behavior on the next
   android cross build before deciding.
8. **Q8 — Dead root `build.rs` deletion.** Trivial (workspace-only root; tracked since `c56c21ca`;
   no script references it — grep-verified), but confirm nothing external expects it.
9. **Q9 — CI loop additions in the same PR as M0** (recommended: same branch, separate `ci:`
   commit) vs a separate `ci:` PR.

---

## 11. Follow-ups (for the parent to fold into `docs/overview/ROADMAP.md` — parent-owned, §11)

Each carries its dependency info per the "tasks carry their dependencies" rule.

1. **F1 — NDK resolution unification:** `ANDROID_NDK_ROOT` precedence in `find_ndk` + API-level
   policy (Q3/Q4). *Deps:* M1 landed. *Unblocks:* one-NDK product builds (the r25/r29 split, §2.4).
2. **F2 — cam-hal-android adoption** of `ndk::*` + old-generation directive-bug fix (Q7). *Deps:*
   M0; independent of the DV move.
3. **F3 — Dead root `build.rs` deletion** (Q8). *Deps:* none (folds into M0's branch as a side
   commit, recommended).
4. **F4 — anw rpath hardcodes → `abi::emit_runtime_rpaths()`/`abi_dir()`** (anw/build.rs:18,43,45;
   local-verified only — no CI). *Deps:* M0.
5. **F5 — Unify `find_ndk`'s `which ndk-build` subprocess with the Rust `which_in`** (a host
   without the `which` binary silently loses that discovery step). *Deps:* M0; deliberate
   behavior-change review.
6. **F6 — Class-7 CI matrix {android, linux} × {clang, gcc}** (the second half of the 2026-12-10
   class-7 entry; still outstanding). The crate makes it one test surface; needs the first
   android cross-build job (none exists). *Deps:* M0; orthogonal to the consumer switches.
7. **F7 — DV-move coordination:** sketch §3.3 option (a) → (b); if this crate lands first, the DV
   move consumes it from C1 (the ~244-line third copy never exists). *Deps:* `dv-blocks` + the DV
   move branch; **this crate is not blocked by them** — either order works, the later one adapts.
8. **F8 — liblog-versioned-symbols comment trio** (`--allow-shlib-undefined` in cam-mnn/anw/
   libcamera-ipa): one home in the crate, cited by the three build.rs files. *Deps:* M0.
9. **F9 — gpu_probe duplication (cam-isp + cam-mnn byte-identical copies)** — the sibling
   "shared test-support crate" proposal (cam-mnn C2 follow-up 4, now with a second consumer from
   C3 follow-up 1). Same argument, different crate; **do not conflate scopes**. *Deps:* separate
   discussion.
10. **F10 — ROADMAP class-7 entry update** (C4 follow-up 4: "subsumed by the landed cut — update
    when convenient"): this doc supersedes the `cam-isp-cpp` naming/scope; the entry should point
    here once Q1/Q2 are decided. *Deps:* the user's decisions in §10.

---

## 12. Headline summary

- **Inventory:** 10 verbatim-shared helpers (~335 lines × 2 copies), 4 generalizable class-7/fs
  utilities (89 lines, cam-mnn-only), 2 older-generation/divergent copies (86 + ~65 lines), and a
  planned third verbatim copy (~244 lines) from the pending DV move — **~486 duplicated lines today,
  ~730 after the DV move without the crate**.
- **Worst drift:** not between the "near-verbatim" pair (code-identical today) — it is
  cam-hal-android's stale `rustc-link-search-native=` emission, anw's divergent `find_clangpp`
  (live r25/r29 NDK split on this host), and the comment rot inside the identical copies
  (`c47b8d97` fix history + the stale "ignored MNN probes" rationale).
- **Recommendation: extract** — plain leaf lib `cam-rust/cam-build-support`, `cc`+std only,
  `[build-dependencies]` consumption, spans stay local (refinement over the pre-C2 class-7 framing).
  Migration M0→M4, each step gate-green with `readelf -d` equivalence checks and the consuming
  feature combos run (the C2 scar's lesson).
- **First PR:** M0 — crate + tests + CI lines + dead-root deletion, zero consumers.
- **Open questions:** Q1 name, Q2 scope, Q3/Q4 NDK policy, Q5 cc wiring, Q6 anw's clang++ finder,
  Q7 cam-hal-android adoption, Q8 dead-file deletion, Q9 CI commit shape.
