# Shim does not build: `flush_to_configured` never defined

Status: root-caused 2026-12-09, fix landed with this doc.

## Symptom

`cargo build -p softisp-shim` and `cargo test -p softisp-shim` both fail to
compile the lib target:

```
error[E0599]: no method named `flush_to_configured` found for struct `Arc<ShimLog>` in the current scope
    --> android-shim-app/src/lib.rs:1224:21
     |
1224 |             let _ = log.flush_to_configured();
     |                     ^^^^^^^^^^^^^^^^^^^^^^^ method not found in `Arc<ShimLog>`
     |
    ... (4 call sites: 1224, 1232, 1252, 1266)

error: could not compile `softisp-shim` (lib) due to 4 previous errors
```

The four call sites live in `android_rust_shim`, which is not
`#[cfg(test)]`-gated, so the cdylib itself is broken — `./build-test-apk.sh`
cannot produce an APK from this tree.

Two further defects surfaced once the crate compiled:

1. `cargo clippy -p softisp-shim --all-features -- -D warnings` fails with
   `for loop over a single element` (`clippy::single_element_loop`) on
   `for name in ["libc++_shared.so"]` in `android_rust_shim`.
2. `tests::vulkan_wrapper_ranks_follow_detected_family` fails:
   `vulkan_wrapper_rank(System, VULKAN_LINK_NAME)` returns `Some(200)` where
   the test expects `Some(0)`.

## Root cause

Upstream commit `d6848b43` ("feat(shim): preselect one Vulkan wrapper and
support builtin mode") restructured `android_rust_shim` and added four
`let _ = log.flush_to_configured();` calls on fatal early-exit paths, but the
`ShimLog::flush_to_configured` method was never written. The single-element
loop and the wrapper-rank contradiction came from `fa4cb9a3`
("feat(vulkan): preselect wrappers and harden AHB paths"), the same
2026-12-08 batch — none of it was ever compiled or linted before shipping.

Why CI did not catch any of it (`.github/workflows/ci.yml`):

- the library-test loop runs `--lib` only for
  `cam-types cam-hal cam-core cam-onnx cam-motion` (+ `cam-isp` separately);
- the only workspace-wide step is `cargo test --workspace --doc`, which builds
  doctests, not `#[cfg(test)] mod tests`;
- the clippy loop runs from `./cam-rust` over `cam-*` crates only — it never
  clippies `android-shim-app`, `anw`, or builds the shim at all;
- `android-shim-app` is a workspace member, so only `cargo fmt --all --check`
  (which does not typecheck) covers it in CI.

So a change that breaks the shim's compilation, its tests, or its lints passes
the full gate. After touching `android-shim-app/src/lib.rs`, run locally:

```bash
cargo fmt --all -- --check
cargo clippy -p softisp-shim --all-features --no-deps -- -D warnings
cargo test -p softisp-shim
```

## Semantics chosen for the missing method

The four call sites are all "log a FATAL line, then return" paths inside
`android_rust_shim`. The shim appends every line to the file continuously
(`ShimLog::line` → `append_file`) and *additionally* keeps a ring for
`softisp_cmd=log` replay, so the flush's job is to guarantee the ring reaches
the file before the shim dead-ends — without overriding an explicit
`softisp_cmd=log_off`.

- `flush_to_configured() -> std::io::Result<usize>` — drains the ring into the
  resolved log file **only while the file sink is enabled**
  (`file_enabled`); returns `Ok(0)` when `log_off` disabled it (the ring stays
  intact for a later `log` replay, which is documented to write even after
  `log_off`). Logs its outcome like `flush()` does, because the call sites
  discard the `Result`.
- `flush()` (the `log` control intent) keeps its unconditional behaviour: an
  explicit replay always writes.

Both share one body (`flush_inner(honour_sink)`), preserving the existing log
messages ("flushed N bytes …", "cannot open … for log flush", "cannot flush
log to …"). Covered by the new `flush_to_configured_honours_sink_state` test.

## Fixes for the other two defects

- **`single_element_loop`**: the `for name in ["libc++_shared.so"]` block was
  unrolled into straight-line code (`let name = "libc++_shared.so";` + the
  same early `return`s) — with one element the loop carried no structure, and
  `#[allow]` is not an option under `-D warnings`.
- **Rank contradiction**: the trailing `if name == VULKAN_LINK_NAME { Some(200) }`
  in `vulkan_wrapper_rank` clobbered the `System` branch's explicit
  `Some(0)` for the same input, so the code contradicted the test written in
  the same commit. The last-resort `Some(200)` now applies only to
  driver-specific families (`family != VulkanFamily::System`). Selection
  behaviour is unchanged: for `System` the generic wrapper is the *only*
  candidate (every other name ranks `None` and is skipped), so only the rank
  value moves, from 200 to 0.

## Findings log

- 2026-12-09: reproduced with `cargo test -p softisp-shim`; confirmed no
  definition exists in any local ref or in `refs/remotes/origin/master`
  (`git fetch` + `git grep`), i.e. upstream ships the broken crate too.
- 2026-12-09: CI gap identified — shim tests are outside every `cargo test`
  step in `ci.yml`; only doctests run workspace-wide, and the clippy loop
  covers `cam-*` crates only.
- 2026-12-09: after implementing the method, clippy
  (`clippy::single_element_loop`) and `vulkan_wrapper_ranks_follow_detected_family`
  failed — both fixed as described above; gate green: `cargo fmt --check`,
  clippy `-D warnings` (cam-isp/cam-hal-android/softisp-anw/softisp-shim),
  `cargo test -p cam-isp --lib --features rectifier` (862 passed),
  `cargo test -p softisp-shim` (12 passed).
