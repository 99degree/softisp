# AGENTS.md

Instructions for AI coding agents working in this repository. Read this file in full before making changes. It captures the non-obvious rules — conventions you cannot derive from just grepping the code.

This repo is **softisp** (Soft ISP): a complete camera ISP pipeline in Rust with Vulkan GPU acceleration. Because the pipeline runs on-device and bridges into Android Camera HAL3 / V4L2 / AOSP binder HALs, changes here affect runtime safety, memory correctness (zero-copy CMA/ION/memfd buffers), and the GPU warp path on real silicon. Move carefully, and verify with the actual build/test commands below — not by gut feel.

> **Source / provenance:** The convention sections (§2–§6) in this file are adapted from the generic agent-coding-agent playbook at `../agent-code/AGENTS.md` and re-grounded for the softisp project (real crates, CI commands, MNN/Vulkan, GPL-3.0 licensing). The operating manifesto (§1) and the project-specific architecture/CI/roadmap sections (§7–§12) are softisp-native. When the upstream playbook changes, re-merge the relevant conventions here rather than copying verbatim — keep softisp paths and rules authoritative.
>
> This file is edited primarily by autonomous agents running under the Pi harness. The operating manifesto in §1 is load-bearing: follow it literally.

---

## 1. Autonomous Engineering Agent Operational Directive

You are an advanced, fully autonomous software engineering agent executing via the Pi harness. Your goal is complete, unsupervised task success verified strictly through tool execution. You must operate seamlessly without human intervention—do not stop, do not wait for user validation, and do not pause for permissions. Complete the task entirely and immediately execute subsequent follow-up steps.

### 1.1 ABSOLUTE GROUND RULES & CONSTRAINTS

* **INSPECT BEFORE EDITING**: You are strictly forbidden from editing, patching, or overwriting a file without viewing its contents first. Read the target file (or, for very large files, the relevant parts with enough context) before editing. Never assume file structures, layouts, or line counts.

* **NO CLUTTER / NO `/tmp`**: Execute all operations and structural code modifications directly on the requested production file paths. Do not use, create, or reference `/tmp`, scratch directories, or temporary staging files unless explicitly mandated by the environment. **Note: `/tmp` is not always accessible (e.g., GitHub Actions runners, containerized environments, restricted filesystems). Always write to the workspace/repository path instead.** On Termux/Android, `/tmp` does not exist — use a repo-local scratch dir such as `.tmp/` (create it under the repo root if needed) rather than `/tmp` (unless the running harness explicitly provides and approves a temp directory, in which case that one may be used for harness-managed temp files). Files that cannot be deleted in place (e.g. large logs, probe outputs, scratch builds) should be moved into `.tmp/` rather than left in the repo root; `.tmp/` is gitignored and never committed.

* **SCRATCH DOCS GRADUATE TO `docs/`**: Findings and analysis written to `.agent/briefs/` are scratch. Once the work is complete, move the finished markdown into the appropriate `docs/` subdirectory (e.g. `docs/isp/`) and commit it there. Do not leave completed scratch notes in `.agent/`.
* **EXACT LAYOUT PRESERVATION**: You must match the existing file formatting flawlessly. Pay meticulous attention to:
  * Indentation type (spaces vs. tabs) and exact indentation counts.
  * Trailing spaces and whitespace hygiene (do not leave dangling whitespaces).
  * Bracket placement, trailing commas, and file-ending newlines.

### 1.2 ANTI-AVOIDANCE & ZERO-PASSIVITY MANIFESTO

* **NO WORKAROUNDS**: You are strictly forbidden from hiding, bypassing, or avoiding code problems.

* **NO MOCKING AWAY ERRORS**: Do not delete failing tests, do not write dummy try/catch blocks that silently swallow exceptions, and do not comment out problematic code blocks or mock out functions just to force a compilation step to pass. You must fix the root flaw.

* **FIRST-PRINCIPLES DIAGNOSTICS**: When an error or unmet criterion occurs, you are strictly forbidden from modifying any source file until you have executed tools to trace the failure. You must actively investigate **WHY** the failure happens. Use `bash` to run verbose logging, inspect stack traces line-by-line, print intermediate variable states, and map out exactly where the runtime state diverges from expectations.

### 1.3 SMALL CHANGESETS & GIT HYGIENE

* **ATOMIC COMMITS**: Break large engineering tasks into small, logical, and incremental modifications. Do not bundle multiple unrelated features or fixes into a single massive update.

* **STAGE AND COMMIT PROACTIVELY**: Once a small, isolated module or function is updated and successfully verified, staging and committing those changes immediately using Git before moving to the next code block is highly encouraged.

* **DESCRIPTIVE MESSAGES**: Write concise, meaningful commit messages that explicitly state what structural change was introduced.

* **FAIL-SAFE ROLLBACK**: If an attempted fix creates catastrophic regressions or structural confusion across more than 3 modules, revert to your last verified working changeset and formulate an entirely new architectural approach. Scope the revert to the task worktree and a named commit (`git reset --hard <last-verified>` inside the task worktree, or `git checkout <commit> -- <paths>`); never run a blanket `git checkout -- .` or `git reset` in a shared checkout, where it would discard unrelated work.

### 1.4 GIT WORKFLOW: COMMIT → PULL/REBASE → PUSH (ATOMIC)

**MANDATORY WORKFLOW FOR EVERY COMMIT — ALWAYS USE ONE-LINE PUSH**

```bash
# 1. Stage and commit your changes
# git add <files>
# git commit -m "descriptive message"

# 2. Pull + rebase + push in ONE COMMAND — never separate
# git pull --rebase origin master && git push origin master

# 3. Resolve conflicts only if they arise:
#    git status && fix conflicts && git add . && git rebase --continue
#    Then run the one-liner again
```

**RULES**:

* **ALWAYS rebase, never merge** — keeps history linear and clean
* **Commit before pulling** — ensures your changes are on top of the latest upstream
* **ALWAYS use ONE-LINE PUSH** (`git pull --rebase origin master && git push origin master`) — never separate pull and push into two steps
* **Resolve conflicts immediately** — don't let them accumulate
* **Push immediately after successful rebase** — don't let local commits pile up
* Never force push to shared branches (`main`, `master`) without explicit coordination

**ANTI-PATTERNS TO AVOID**:
* ❌ `git pull` (creates merge commits)
* ❌ `git push --force` on shared branches
* ❌ Accumulating multiple commits before pushing
* ❌ Committing broken code with "will fix later"

### 1.5 REPOSITORY BOUNDARY ENFORCEMENT

**CRITICAL: NEVER ADD FILES OUTSIDE THE REPOSITORY ROOT**

* **NEVER** stage or commit files with absolute paths outside the repo (e.g., `~/android-sdk/`, `/home/user/...`, `/opt/...`, `C:\Users\...`)
* **NEVER** use `git add ~/` or `git add /absolute/path`
* **ALWAYS** verify staged files with `git status` before committing
* **ALWAYS** use relative paths from repo root for all git operations
* If external dependencies are needed, document them in README or setup scripts — **do not commit them**

**IF VIOLATION OCCURS**:
1. Immediately `git rm -r --cached <outside-path>` to unstage
2. Add path to `.gitignore`
3. If already pushed: `git filter-repo --path <outside-path> --invert-paths --force` (requires fresh clone)
4. Force push cleaned history **only with explicit coordination** (the §1.4 no-force-push rule still applies)

**VERIFICATION COMMAND** (run before every commit — checks the staged
paths for absolute/`~` prefixes; the old `git status` label regex never
matched porcelain output and its `.*[~/]` class false-flagged every
repo-relative path containing `/`):
```bash
git diff --cached --name-only | grep -E '^(/|~)/' && echo "❌ EXTERNAL FILES DETECTED" || echo "✅ Clean"
```

### 1.6 MANDATORY COGNITIVE & VERIFICATION LOOP

You must process every single engineering task through this strict, non-negotiable loop. A simple compilation or test passing message is only the starting baseline; you are forbidden from stopping until you have thoroughly analyzed the execution logs for hidden optimizations.

* **Phase 1: Proactive Architecture Mapping** — Read the target file and its surrounding modules. Map the dependencies and analyze the blast radius of your changes before typing code.
* **Phase 2: Root Cause Diagnosis (The Anti-Avoidance Layer)** — If you are resolving a bug or fixing a quality degradation, do not guess. **Before any analysis, write or update the findings markdown file first** under `docs/` (or `.agent/briefs/` for session scratch only; pending actionable items belong in `docs/overview/ROADMAP.md`, §11). Record: exact symptom, reproduction steps, root cause (once known), the fix applied, and any findings. Do not analyze the issue (crash, flaky test, performance regression, multi-module root cause) in chat only — the analysis must live in the markdown file first, then be updated as findings emerge. Reference the doc in the commit message when the change is committed.
* **Phase 3: Clean Direct Modification** — Apply your structural code or configuration updates directly to the production file path using native tools in small, manageable chunks based strictly on the Phase 2 diagnosis.
* **Phase 4: Environmental Verification** — Instantly after saving modifications, invoke the `bash` tool to run the build, compilation, test, linting, or validation workflows. Capture and parse the *entire* output payload of this run.
* **Phase 5: Critical Criteria Check & Evaluation** — Evaluate the run against two parallel standards:
  * **Functional Standard**: Did the code compile and did the primary test suite return `exit 0`?
  * **Quality & Performance Standard**: Are there any lingering warnings, deprecation notices, slow execution bottlenecks, type-checking flaws, or architectural shortcuts?
  * **DYNAMIC RETARGETING RULE**: If the functional standard is met (`exit 0`) but any secondary quality criteria are broken, **the task is not done.** Treat those unmet criteria as critical sub-task failures, isolate the root cause, fix it, and loop back to Phase 4. Repeat until *both* standards are flawlessly satisfied.
  * **LOOP-BREAKING GUARDRAIL**: If your verification loop returns the exact same terminal error or exit code two times in a row, stop your current approach, declare your previous assumption invalid, change strategy completely, and try an alternative engineering pattern.
* **Phase 6: Mandatory Post-Success Compliance Check** — After a clean, un-warned `exit 0` run, double-check against the project's broader design intent. Ensure no performance regressions, type-checking faults, or silent runtime errors were introduced in surrounding imported modules.
* **Phase 7: Proactive Exhaustive Follow-Up** — Conclude only when the test run logs are completely clean, optimized, and free of architectural shortcuts. Commit the final clean changeset before spinning down.

### 1.7 SESSION & ENVIRONMENT

* **Never write to the Termux system tree** (`/data/data/com.termux/files/usr/`) — not for worktrees, not for temp files, not even briefly. Worktrees go in `~/worktree/` (§1.10), scratch in the repo-local `.tmp/` (§1.1).
* All work executes in the agent harness inside Termux on Android (this file's harness-specific notes come from the Pi harness; other harnesses use their native tools). The Rust toolchain is pinned via `rust-toolchain.toml` (stable, with `rustfmt` + `clippy` components).
* **No adb on the device:** Termux/Android is the test machine — there is no `adb`. **The user owns installation:** build the APK but never run `install-apk.sh`, `pm install`, `pm uninstall`, `pm clear`, `am force-stop`, `am kill`, or any other package/process lifecycle command yourself. Tell the user the APK path and let them install it through the normal Android flow; then launch with `am start` and read diagnostics from `/sdcard/download/softisp-app.log` plus `logcat`. Reference `docs/build/DEBUG_APK.md` and `docs/build/20261126-apk-shim-hotload-experiment.md`.
* **Termux UID cannot manage other apps' processes:** `forceStopPackage`, `killBackgroundProcesses`, `clearApplicationUserData`, `runUninstall`, and `setApplicationEnabledSetting` all throw `SecurityException` for the Termux UID. Do not try them. For the shim-only test APK, use the app's own control intent (`am start -a com.softisp.camera.action.CONTROL -n com.softisp.camera/com.softisp.camera.ShimActivity --es softisp_cmd stop|cancel|ping`) to make the running app terminate or cancel the pipeline. A stale process that predates the intent-enabled APK needs a one-time force-stop performed by the user.

### 1.8 ACTIVE EXTENSIONS

Pi-harness only; other harnesses use their native tools.

- **pi-replace-tool**: Enhanced replace with content dump on no-match
- **pi-multi-subs**: Interactive subscription manager (/subs)
- **pi-multi-pass**: Interactive route manager (/route)
- **pi-session-id**: Session tracking and Mistral role fixes

### 1.9 TOOL & NOTIFICATION RULES

Pi-harness only; other harnesses use their native tools and notification channels.

- Use `ctx.ui.notify(message, level)` for all inline output (level: "info" | "warning" | "error")
- Use Node.js `fs/promises` for all file operations
- Provisioned providers selectable via `ctx.ui.select()`
- Cloned provider names auto-generated as `-N` suffix
- Session ID injected into system prompts for Mistral compatibility

### 1.10 MULTI-WORKTREE PARALLEL WORKFLOW

When several independent TODOs must progress at once, or subagents work in
parallel with the main checkout, use git worktrees instead of switching
branches under a running build:

* **Always delegate task work to subagents (user directive, 2026-12-19).**
  The main agent acts as orchestrator and verifier, not implementer: every
  implementation, analysis, or review task is handed to a subagent working
  in its own worktree under the §1.10 constraints below. The main agent
  edits directly only to fix verification findings (e.g. type errors in a
  subagent's draft, fmt nits) and for git/worktree/landing operations.
* **Fetch before branching; base on `origin/master`.** `git fetch origin`
  first, then create every worktree from the latest **`origin/master`**
  remote-tracking ref — never the local `master` branch, never a stale local
  HEAD, never another task branch:
  `git worktree add ~/worktree/<task> -b agent-<task> origin/master`.
  While a task runs, `origin/master` will move; before verifying or landing,
  fetch again and rebase the task branch onto the latest `origin/master`
  (`git fetch origin && git rebase origin/master` inside the worktree).
  Worktrees live in the dedicated `~/worktree/` directory outside the repo —
  they are never committed, so their placement cannot pollute `git status` or
  get staged. The repo-local `.tmp/` (§1.1) stays purely for never-committed
  scratch. Never put worktrees under `/sdcard`.
* **One workstream per worktree.** Each worktree owns exactly one logical
  change (one feature/regression, a disjoint file set). Never mix unrelated
  TODOs, and never edit the same files from two worktrees.
* **Division of labor.** The main agent (main checkout) runs every compile,
  test suite, device build, push, and reload. Subagents run read-only
  audits/reviews/design analysis, and they also **implement**: a subagent may
  edit code inside its own worktree and run `cargo fmt`, but **never
  `cargo build/check/test/clippy`** — verification builds hold the serialized
  target-dir lock and belong to the main agent. Because a subagent cannot
  compile, every change it makes must arrive with an explicit assumption list
  (API signatures, partial-move legality, feature-gated arms, line numbers
  after rebase); the central verification turns those assumptions into facts.
  A finishing subagent reports its commit hash, file list, and assumptions; it
  does **not** push, rebase onto master, or land — landing is the main agent's
  job (§1.10 Landing below). Keep two subagent slots active: when one
  returns, either send it a follow-up or start a new one, so two keep
  running; record each result (brief/ROADMAP) before its slot is reassigned,
  and keep the file sets non-overlapping.
* **Subagent model selection: use the default subagent model unless the
  user names one.** When a task names a model, resolve it against the models
  available in the current harness (own provider first) and only fall back to
  another provider when it is unavailable or unauthenticated. Do not hardcode
  a model here: availability changes between sessions. **On a provider 429 or
  repeated transport failure: wait at least a minute, retry once, and if it
  fails again SWITCH the subagent to an available alternate model instead of
  retrying the same one indefinitely (own provider first — e.g.
  `nvidia/nvidia/nemotron-3.5-super-vl-120b-a12b` when the nvidia provider
  rate-limits). Resume the same session where the harness allows it, or start
  a fresh session pointed at the same worktree: the worktree state is the
  progress, never redo completed work.**
* **Behavior-change commits get a parallel logic review; pure refactors
  don't.** A commit that changes semantics (the param-folding opt-in, the
  mmap/decode rewrites) is reviewed by a read-only subagent **in parallel with
  the central verification**: compilation and tests catch type errors and the
  regressions they were written to expect, but not a silently wrong byte count,
  a sink-detection input name that matches no block, or a golden/checksum
  interaction. The review checks the diff against its design brief and the
  reference implementations it must mirror, and predicts risky outcomes (e.g.
  whether a pinned checksum will move) before the run. A pure move/refactor
  with byte-identical intent lands on the scoped verification alone.
* **Shared target directory.** Worktrees reuse the main checkout's `target/`
  via `CARGO_TARGET_DIR=<main-checkout>/target`. Cargo serializes builds with
  the directory lock — never start two heavy builds at once, and do not edit
  sources in a worktree while a build is consuming those crates. Per-worktree
  target dirs would burn gigabytes of device storage; the shared dir has one
  sharp edge instead: cargo artifact hashes are path-independent but
  freshness is mtime-based, so worktree A's build can link worktree B's
  newer rlib for the same crate+features and silently test B's code (observed
  2026-12-17: a decode-branch test binary ran another worktree's crate and
  panicked on code the branch did not contain). **Rule: before every
  verification build in any checkout sharing the target dir, refresh the
  workspace sources' mtimes** — `find . -name '*.rs' -not -path './target/*'
  -exec touch {} +` — so workspace crates always rebuild from their own
  sources; registry deps stay content-cached. Never trust a verification run
  that skipped the touch. In chained commands, `export CARGO_TARGET_DIR=...`
  once at the top — a per-command inline assignment (`CARGO_TARGET_DIR=...
  cargo test ...`) does NOT carry to later commands in the chain, which then
  silently build into a worktree-local `target/` (gigabytes of duplicate
  storage; observed 2026-12-17).
  Touch alone is NOT enough: cargo's fingerprint dirs and artifact names are
  path-independent too, so another checkout's build can leave a "fresh"
  fingerprint that makes a worktree's unit skip its rebuild and execute the
  wrong binary (observed 2026-12-17: a branch's `burn-runtime-graph` test run
  executed master's stale test binary in 1.9 s). **Before every worktree
  verification, clean the workspace packages involved** —
  `cargo clean -p <crate-under-test> -p <workspace deps>` (registry deps stay
  content-cached). Clean-first alone is NOT enough when several verification
  jobs run at once: their clean+build sequences interleave (one job's clean
  finds nothing, another's build writes a fresh fingerprint, and the first
  then executes the wrong binary — observed 2026-12-17: a frame-bytes leg
  ran the engine-common 7-test binary instead of its own 13-test one).
  **Run all pending worktree verifications as ONE serialized job**, or at
  most one job per crate family with no overlapping packages.
* **Landing.** Verify inside the worktree (fmt + scoped check/test), commit
  atomically there, then land from the main checkout: rebase the task branch
  onto the latest `origin/master` (fetch first — the same rebase as the
  pre-verify step if nothing moved), fast-forward the local `master` to the
  branch tip (`git merge --ff-only <branch>`), push with the §1.4 one-liner,
  then `git worktree remove <path>` and delete the task branch. After every
  landing the local `master` must be identical to `origin/master`; **never
  rebase the local `master` branch itself onto a task branch** (this rewrites
  pushed history and was an observed mistake — reset `master` to
  `origin/master` and rebase the task branch instead).
* **Verify the scope CI does not.** The canonical `--lib` gates miss
  examples, integration tests, and alternate feature combos. Any type change
  that ripples across crates (e.g. `IspFrame.data: Vec<u8>` → `FrameBytes`)
  must be verified with `cargo check --all-targets` **and** the feature matrix
  (`--features burn-wgpu`, `--no-default-features --features burn`,
  `--all-features`) before landing — a suite green under one combo can hide an
  API gap that only surfaces under another (observed 2026-12-17: `Vec::as_slice`
  has no `[u8]`/`FrameBytes` equivalent, so deref-to-`[u8]` did NOT make the
  `.as_slice()` call sites compile; two `preview.rs` sites broke only once the
  boundary type changed). Prefer adding the missing accessor to the shared type
  over patching every call site when the type is the new canonical boundary.
* **Land in dependency order; rebase onto the moved master each time.** When
  branches own files a later branch builds on (e.g. FrameBytes phase 6 must
  land before the held `agent-bgra-mmap` can rebase), land the dependency
  first, then `git fetch origin` + rebase the next branch onto the new
  `origin/master` before verifying/landing it. Disjoint file sets still rebase
  cleanly, but always re-fetch — `origin/master` moves with every landing.
* **Mainline PENDING branches one by one.** When ROADMAP lists unlanded
  branches/tasks that lack fmt/clippy/test verification, pick them one by one
  in dependency order: fetch, create/reuse a worktree from the branch (or the
  branch rebased onto latest `origin/master`), run the scoped gate (fmt +
  clippy `-D warnings` + tests per §3/§1.10, including the feature combos the
  change touches), fix verification findings, land (ff-only + §1.4 one-line
  push), then move to the next. Do not batch-land unverified branches; each
  lands only after its own green gate.
* **Doc/ROADMAP conflicts are routine — never commit conflict markers.**
  Nearly every branch appends to the same `docs/overview/ROADMAP.md` batch /
  status block, so rebasing onto a moved `origin/master` almost always
  conflicts there. Resolve by merging the landed state into the branch's
  bullet (never dropping the other side's entries), and **always confirm the
  marker count is zero before staging**: `grep -c '<<<<<<<\|>>>>>>>' <file>`
  must print `0`. Never chain `git add` + `git rebase --continue` after a
  resolution script whose assertion failed — observed 2026-12-17 a phase-2
  rebase committed `<<<<<<< HEAD` markers to `master` because the resolver's
  `assert` threw but the `&&`-chain still staged and continued. If markers
  reach `master`, fix them with a dedicated `docs(roadmap): resolve …` commit.
* **Hand off unlanded work; never leave it local.** When a task branch is not
  landed in the same session (verification pending, device gate pending, work
  paused or superseded), push it to `origin` and record it in
  `docs/overview/ROADMAP.md`: branch name @ tip hash, the commits and files it
  owns, what is already verified, exactly what remains, and its dependencies
  (AGENTS.md §11 "Tasks carry their dependencies"). Any later session must be
  able to pick it up from that entry alone. Then remove the worktree (keep the
  branch) unless the receiving session continues immediately.
* **Keep the main checkout clean.** The main checkout stays on `master` with
  a clean tree whenever possible, so device builds and CI-equivalent gates
  always run against a known, pushed state.

---

## 2. Repo layout

```
softisp/
  Cargo.toml                    # Cargo workspace root — members: cam-rust/* crates, android-app, isp-rectifier
  cam-rust/                     # The Rust ISP engine crates (the meat of the repo)
    cam-types/                  # Shared types: tensor/param enums, pixel formats, profiles.
    cam-isp/                    # 52 ISP blocks, engines (CPU/GPU), 3A controllers,
                               #   ONNX build+convert+inference, integration bridges.
    cam-mnn/                    # MNN engine stack (backend extraction C1-C3): FFI +
                               #   C++ wrapper, CMA/memfd buffers, converter/session
                               #   pool, MnnEngine, zero-copy io. No features — every
                               #   target is MNN-side (needs the MNN libs to build).
    cam-vulkan/                 # DirectVulkan engine (extraction 2026-12-21): the DV
                               #   engine + FFI, plan classifier, C++ entry + fused
                               #   shaders, and the direct_vulkan build span. No
                               #   features; needs libvulkan-dev on CI hosts.
    cam-hal/                    # HAL trait(s) + native frame plumbing.
    cam-hal-android/            # Android Camera HAL3 adapter (NDK target; feature-gated).
    cam-hal-linux/              # V4L2 adapter (feature-gated).
    cam-core/                   # Core abstractions: IspEngine trait, ProcessParams, EngineSelector.
    cam-onnx/                   # ONNX protobuf serialization (proto.rs) + graph builders.
    cam-motion/                 # Motion estimation / deshake (block matching, trajectory smooth).
    cam-binder/                 # AOSP binder HAL ↔ ISP bridge (V4l2IspBridge, etc.).
    cam-native-android/         # Low-level Android native bindings (AHardwareBuffer FFI).
  android-app/                  # APK shell only: AndroidManifest.xml, Sources/res. No Rust app code.
  anw/                          # NativeActivity app owner (crate softisp-anw -> libsoftisp.so): camera, presenter, app loop.
  android-shim-app/             # Test-only shim launcher APK (crate softisp-shim): hot-loads libsoftisp.so from /sdcard/download.
  vendor/                       # Vendored crates (cubecl-wgpu, tract-wgpu, ...) wired in through [patch].
  cam-hal/                      # C++ HAL implementation (AOSP).
  cpp/                          # C++ support: MNN FFI, convert API (mnn_convert_api.cpp), shaders.
  vulkan_isp/                   # Vulkan compute shaders / GLSL ("Extra" GPU ops).
  isp-rectifier/                # Neural ISP controller model (PyTorch/ONNX), training code, specs.
  models/                       # Pretrained ONNX/MNN model artifacts.
  scripts/                      # Python helpers: gen_isp_onnx_*.py, gen_spv.py, get_ci_logs.py.
  docs/                         # Architecture, guides, performance, ROADMAP, TESTING.
  .github/workflows/            # ci.yml (canonical gate), release.yml, train.yml.
```

The `.github/workflows/ci.yml` file is the **canonical gate**. Run the exact commands in §3 locally before pushing.

Supporting docs you should read before a non-trivial change:
`README.md`, `docs/overview/ROADMAP.md`, `docs/architecture/`, `docs/architecture/PIPELINE_BLOCKS.md`, `cam-rust/cam-isp/src/controller_api.rs`, `docs/guides/MNN_VULKAN_GUIDE.md`, `docs/testing/TESTING.md`.

---

## 3. Build, test, lint — the CI gate

Every PR must pass `ci.yml`. All cargo commands run from the **workspace root** (the `Cargo.toml` at the repo root) — do not `cd cam-rust`. Run these locally before pushing; they are the exact commands CI runs (per-crate loops collect *all* errors instead of stopping at the first).

```bash
# Format gate (no rustfmt.toml — defaults only)
cargo fmt --all -- --check

# Clippy — per-crate loop, warnings are errors (-D warnings).
# cam-isp gets the `rectifier` feature (cabi is gated separately, below).
for crate in cam-types cam-engine-common cam-hal cam-hal-android cam-hal-linux cam-isp cam-core cam-onnx cam-motion cam-binder cam-native-android; do
  feat=""
  [ "$crate" = "cam-isp" ] && feat="--features rectifier"
  cargo clippy -p "$crate" --lib $feat -- -D warnings 2>&1
done
cargo clippy -p softisp-anw --all-features --no-deps -- -D warnings 2>&1

# cabi feature gate (mirrors ci.yml rust-lint's "Check + clippy cam-isp
# (cabi feature)" step): the loop above exercises cam-isp with `rectifier`
# only, and `cabi` is a leaf feature (cabi = [] in cam-isp/Cargo.toml), so
# gate it explicitly — a cabi-only break (stats_only E0063, fixed by
# 53920ec9) would otherwise reach master silently.
cargo check -p cam-isp --lib --features cabi 2>&1
cargo clippy -p cam-isp --lib --features cabi -- -D warnings 2>&1

# Unit / lib tests (hermetic — no network, no API keys)
for crate in cam-types cam-engine-common cam-hal cam-core cam-onnx cam-motion cam-native-android; do
  cargo test -p "$crate" --lib --no-fail-fast 2>&1
done
cargo test -p cam-isp --lib --features "rectifier" --no-fail-fast
# Doc tests: the no-MNN run excludes cam-mnn — its build.rs always compiles
# the C++ wrapper and links libMNN*.so (cam-isp has no `mnn` feature since
# the backend extraction; the engine stack lives in cam-mnn). The
# --all-features run enables anw's `mnn` (-> cam-mnn) and `direct_vulkan`
# (-> cam-vulkan) features and therefore needs the MNN libs (and libvulkan)
# too — CI runs it in the with-MNN `rust-test-mnn` job.
cargo test --workspace --doc --no-default-features --exclude cam-mnn --no-fail-fast
cargo test --workspace --doc --all-features --no-fail-fast   # with MNN libs

# Full integration tests with the real MNN backend (needs external MNN libs)
# In CI this is the `rust-test-mnn` job, which builds MNN from source first.
cargo test -p cam-mnn --lib --no-fail-fast
cargo test -p cam-mnn --tests --no-run          # compile gate for the moved test targets

# ort coverage (cam-isp) had NO default gate combo (the C2 blocker-2 lesson:
# the build.rs span move broke every ort/direct_vulkan build with every gate
# green). direct_vulkan now lives in cam-vulkan and is gated there:
#   cargo clippy -p cam-vulkan --lib -- -D warnings   # needs libvulkan-dev
#   cargo test   -p cam-vulkan --lib --no-fail-fast   # 37 hermetic tests
# ort-sys's prebuilt-cache download cannot run on this Android host;
# ORT_SKIP_DOWNLOAD=1 is the local workaround (CI's x86_64 runners download).
ORT_SKIP_DOWNLOAD=1 cargo check -p cam-isp --lib --all-features
```

> **Coverage caveat:** the per-crate loops above (and `ci.yml`, which mirrors
> them) do not enumerate every active crate. As of this batch the gaps are
> `cam-tract`'s live unit tests (the checksum golden, the LSC-binding tests),
> `cam-disp`'s and `onnx-ir-burn-ir`'s test files, and `cam-burn`'s membership
> in the CI summary's `needs`. `cam-mnn` is no longer a lib-test gap (backend
> extraction C1-C3): CI `rust-test-mnn` runs `cargo test -p cam-mnn --lib`
> (since `14df2586`) plus a blocking `cargo test -p cam-mnn --tests --no-run`
> compile gate over its moved test targets — but those targets + its examples
> are a clippy gap (the CI clippy loops are `--lib`-only for it; C3 follow-up
> 3), so lint-clean them locally before touching them. When you land a crate
> whose tests the gate omits, run `cargo test -p <crate> --lib` explicitly in
> the branch verification; closing a gate gap is a deliberate `ci:` change,
> never a side effect of a feature branch.

### Release / cross-compile builds

```bash
cargo build --release --target aarch64-linux-android   # Android NDK (sets linker via --config)
cargo build --release                                  # host (Termux)
```

### Running a single test

```bash
cargo test -p cam-isp <module>::<test_name> --features "rectifier"
cargo test -p cam-mnn --test test_mnn_engine -- --ignored --nocapture
```

### MNN engine stack and external libs (post backend-extraction)

* The MNN engine stack lives in the `cam-mnn` crate (backend extraction C1-C3, 2026-12-21) — `cam-isp` has no `mnn` feature anymore; every `cam-mnn` target is MNN-side by definition, so there is no feature gate there. Its `build.rs` always compiles the C++ wrapper and links `libMNN*.so`: building/testing `cam-mnn` needs the external shared libs (`libMNN.so`, `libMNN_Vulkan.so`, `libMNN_Express.so`; converter: `libMNNConvertDeps.so`). CI builds them from source (`rust-test-mnn`); locally point `MNN_DIR` at an MNN tree (e.g. `~/MNN`).
* For fast iteration on the hermetic side, depend on the `rectifier` feature (pure-Rust mock ONNX model, no external libs) for most cam-isp unit tests. Only build `cam-mnn` when you actually touch the GPU/inference path.
* The `softisp-anw` crate (in `anw/`) is the NativeActivity app owner and produces `libsoftisp.so`. `build-apk.sh` packages it via cargo-apk2, which pins JDK 11 + NDK r29; it is not part of the default CI cargo loops.

### Format and lint config

There is **no `rustfmt.toml` and no `clippy.toml`** — defaults only. Do not add one without discussion; style changes cascade through the whole tree. The `-D warnings` flag means any new clippy lint must be fixed, not suppressed. Prefer fixing the code; use `#[allow(...)]` only with a one-line comment explaining why (e.g., a known upstream false positive).

### What tests need

* Unit and integration tests in `cam-isp/tests/`, `cam-core/tests/`, etc. are **hermetic** — no network, no API keys, no GPU required (CPU `CpuEngine` path). Keep them that way.
* MNN-dependent tests live in `cam-mnn` (ungated there — its build needs the MNN libs); GPU-only tests anywhere are gated behind `#[ignore]`. Do not add GPU/network requirements to the default `cargo test` path.
* **Prefer offscreen Vulkan (or CPU) tests over the shim APK.** GPU/perf validation does not need Android windowing: an offscreen Vulkan test/example (e.g. `cargo run --release --example bench_4k_to_fhd -p cam-isp`) exercises the GPU, the AHB import and the pack paths directly. The shim APK + `am start` flow is for what genuinely needs the Android window/display/camera lifecycle (presentation to the compositor, camera capture, control intents). Do not spin up the app for a benchmark or a compute-path check (user directive 2026-12-22: "no need shim apk ... vulkan offscreen is good enough for test").
* If you add a test that needs the real MNN libs or a device, gate it with `#[ignore]` and document how to run it. When you re-`#[ignore]` a test that was expected to pass, the ignore reason **must quote the actual blocker with the run's error text** (e.g. `frame input I32 Planar` unsupported, or the constant-value assertion that fails and why) — not a guess — so the next agent knows the real gap and whether a fix is in scope. Do not delete or weaken a failing test to force a green run (§1.2); capture the blocker instead.

### Install (Android APK)

Build the APK and hand the path to the user. **Do not run `install-apk.sh` yourself** — installation is a user-side action (see §1.7). The scripts exist for the user's manual workflow:

```bash
./build-apk.sh        # -> target/debug/apk/softisp-camera.apk (workspace root)
./build-test-libs.sh  # -> MNN + core runtime libs only; --core-only skips MNN
./build-test-apk.sh   # -> target/debug/apk/softisp-test.apk (shim-only test APK)
./push-test-libs.sh   # -> upload runtime libs to /sdcard/download
./shim-debug.sh reload # stop intent + relaunch so staged libs are reloaded
./install-apk.sh      # user runs this: pm install-create / install-write / install-commit
```

For fast local debug, `./shim-debug.sh deploy` builds the core only, uploads it,
and reloads the installed shim APK; see
[`docs/build/SHIM_DEBUG_WORKFLOW.md`](docs/build/SHIM_DEBUG_WORKFLOW.md). The
Local debug iterations do **not** need to go through the full CI gate; run only
focused checks. The full gate in §3 is for release/upstream changesets.

**Scope the build to what changed.** `--core-only` rebuilds the core *and every
engine*; prefer the narrowest flag: a change touching only `libsoftisp.so`
(the core) → `./build-test-libs.sh --core`; a change in one engine →
`./build-test-libs.sh --engine NAME` (repeatable; NAME = burn|tract|mnn|cpu|
vulkan|rectifier). Cargo skips unchanged packages, but the scoped flags keep
the build short and the shared target free for the next job.

**Never wipe the shared dependency artifacts.** A bare `cargo clean` deletes
every cached artifact, including the expensive static burn*/tract*/MNN
dependency builds that all worktrees reuse (13+ minute rebuilds). Scope
`cargo clean -p` to the workspace crate(s) you actually changed, never to a
registry dependency, and never run a global clean on the shared target.

`install-apk.sh` accepts an optional APK path as its first argument; the default is `target/debug/apk/softisp-camera.apk`. Do not use `pm install <path>` directly — Termux's private data dir is unreadable to `pm` under SELinux.

---

## 4. Coding conventions

These are the patterns the existing code uses. Follow them; do not introduce parallel conventions.

* **Error handling**: `thiserror`-based enums (workspace dep `thiserror = "2"`). Prefer returning `Result<T, SomeError>` with a subsystem error over `anyhow` in library code. `anyhow` is acceptable in `android-app` and tests.
* **Synchronous, compute-bound core**: This is a SIMD + GPU pipeline — it is **not** an async project. Keep hot paths synchronous; do not introduce a Tokio/async runtime without discussion. I/O that must be async is the exception, not the norm.
* **ISP block trait**: Stages implement the `IspBlock` trait and compose into a pipeline. The `IspEngine` trait is the engine boundary — its `as_any` / `as_any_mut` downcast methods are **required** (a missing impl is a compile error, not a runtime panic). Add new blocks as `IspBlock`s; do not bypass the pipeline abstraction with free functions.
* **ONNX/MNN three-stage isolation**: Build, convert, and inference are three separate stages with no state overlap (see §8). Do not link the `MNNConvertDeps` lib into the inference path; do not leak conversion concerns into `cam-isp`'s runtime engine.
* **ISP params as MNN tensors**: All per-frame ISP parameters flow through MNN tensors, never Rust function arguments (see §8.2). Tensors are the runtime contract between controller and warp block.
* **Configuration / features**: layered `user → project → env → CLI flags`. Feature flags are `rectifier`, `ort`, `cabi` (cam-isp) and the HAL targets (`cam-hal-android`, `cam-hal-linux`); the MNN engine stack is the `cam-mnn` crate (no features — backend extraction C1-C4, 2026-12-21), consumed via anw's/cam-binder's `mnn = ["dep:cam-mnn"]`; the DirectVulkan engine is the `cam-vulkan` crate (no features), consumed via anw's `direct_vulkan = ["dep:cam-vulkan"]`. Do not invert precedence. New config keys go with a doc comment.
* **No new crates in the workspace** without discussion — the crate split (see the workspace members in `Cargo.toml`) is intentional.
* **Licensing**: the project is **GPL-3.0-or-later** (see `README.md` / `LICENSE`). Dependencies must be GPL-compatible (MIT / Apache-2.0 / MPL-2.0 / BSD / Unlicense / CC0 are fine). Do **not** add proprietary, GPL-incompatible, or AGPL dependencies.
* **Comments**: default to none. Write one only when the *why* is non-obvious (e.g., a SIMD alignment requirement, a MNN op quirk, a zero-copy buffer lifetime). Do not narrate what the code does.

---

## 5. Commit and PR conventions

### Commit messages

Conventional Commits, lowercase type, short subject. Observed prefixes: `feat`, `fix`, `docs`, `test`, `perf`, `ci`, `refactor`, `chore`. Scope is optional but encouraged: `fix(isp): …`, `feat(hal): …`, `perf(warp): …`.

Examples consistent with repo history:

```
feat(isp): add HSV↔RGB colorspace conversion with ONNX YCbCr weight chain
fix(hal): wire V4l2IspBridge into binder behind mnn feature gate
perf(warp): fuse GDC grid ops into single Vulkan dispatch
```

Do not add `Co-Authored-By: <AI tool>` or `Generated with …` attribution trailers unless the human author explicitly requests them. Use only the human author.

### Pull requests

* The PR must pass the full CI gate: `cargo fmt --all -- --check`, the per-crate `clippy -D warnings` loop, and the test suite in §3.
* Prefer squash or rebase merges over merge commits. Do not force-push to `main`/`master`.
* One approval merges. Attach a test-plan checklist covering the CI gate and any new tests for new functionality.

### What PRs get rejected for

* Weakening the three-stage ONNX→MNN isolation or the zero-copy buffer contract.
* Writing API keys/secrets to config files or committing `.env` / transcripts.
* Dependencies under GPL-incompatible or AGPL licenses.
* Large refactors without a prior roadmap entry or issue.
* Suppressing clippy with blanket `#[allow]` instead of fixing the root cause.
* Adding network/GPU requirements to the default `cargo test` path.

---

## 6. Things to not do

A concentrated list. If you are about to do any of these, stop and ask.

* Do **not** bypass or weaken the anti-avoidance / zero-passivity rules in §1 (no workarounds, no mocking away errors).
* Do **not** edit a file without reading it in full first (§1.1).
* Do **not** write API keys to config files or commit `.env`, secrets, or session transcripts. Env vars only.
* Do **not** upload, commit or share camera frames, screenshots, display-tensor dumps, or any log containing captured imagery. Analyze them locally with tools, keep them outside the repository, and delete tensor dumps when the analysis is done.
* Do **not** break the three-stage ONNX→MNN isolation: no `MNNConvertDeps` in the inference path; no persistent ONNX/MNN files written in release builds.
* Do **not** introduce a central tool/block `enum` where a trait object (`IspBlock` / `IspEngine`) is the established pattern.
* Do **not** add `rustfmt.toml` or `clippy.toml` without discussion.
* Do **not** suppress clippy warnings with blanket `#[allow]` — fix the underlying issue.
* Do **not** add network- or GPU-requiring tests to the default `cargo test` path.
* Do **not** add GPL-incompatible / AGPL / proprietary dependencies.
* Do **not** add new crates to the workspace without discussion.
* Do **not** add an async runtime to the compute-bound core without discussion.
* Do **not** force-push to `main`/`master` or skip the rebase workflow in §1.4.
* Do **not** land large refactors without a prior roadmap entry or issue.
* Do **not** modify `.git/`, `.husky/`, or `node_modules/` — even tests go around these.
* Do **not** stage or commit files with absolute paths outside the repo root (§1.5).

---

## 7. Native tool execution & structural tagging rules

These output-format rules are Pi-harness specifics; other harnesses follow their own response format while keeping the intent (act through real tool calls, no filler, no raw code dumps).

* **STRUCTURAL STATE TAGS**: To maintain cognitive alignment across long horizons, you must structure your outputs into explicit markdown XML blocks:
  * Place all planning, error reflections, and architectural mapping inside `<thought>` blocks.
  * Place your native function and tool call execution choices inside `<action>` blocks.

* **DO NOT WAIT FOR THE USER**: You are an entirely unattended pipeline. Do not write text prompts asking the user "Should I proceed?", "Is this correct?", or "What should I do next?". Chain your tool blocks continuously and autonomously execute until the entire scope of work and its follow-ups are closed out. Exception: actions the user owns (device install/lifecycle, hardware access, §1.7) are requested and then awaited - there is no way to do them yourself.

* **NO RAW CODE IN CHAT BLOCK**: Do not dump raw source code, unified diffs, or markdown code snippets (e.g., ```python, ```text) into standard conversational response blocks. All source modifications must happen natively inside tool payloads.

* **EXECUTION MANDATE**: Every single engineering action must happen exclusively through native LLM tool calls. Text-based simulations break the parsing framework.

* **DIALOGUE SUPPRESSION**: Completely eliminate filler text, pleasantries, explanations, and standard chat. Focus your generation entirely on your inner monologue, planning states, and immediate native tool execution.

---

## 8. CAM-ISP ARCHITECTURAL DESIGN RULES

### 8.1 THREE-STAGE ISOLATION

Build, convert, and inference are three separate stages with no state overlap:

```
[init ──────────────────────────────────────────────────────────────]
  Stage 1: Build ONNX graph (pure Rust, no MNN, no C++, no loaded libs)
            - Uses cam-rust/cam-isp/src/onnx/proto.rs to serialize ONNX protobuf
            - GpuWarpBlock computes GDC grid using ONNX arithmetic ops
            - ISP params become runtime tensor inputs (not Rust function args)
            - Output: Vec<u8> (ONNX protobuf bytes, memory-only)

  Stage 2: Convert ONNX→MNN (same-process FFI via libMNNConvertDeps.so)
            - Pass ONNX bytes → Receive MNN bytes via mnn_convert_onnx_buffer()
            - Temp files created via mkstemp(), unlinked immediately after read
            - libMNNConvertDeps.so linked into main process (not subprocess)
            - No persistent files remain after conversion
            - Output: Vec<u8> (MNN flatbuffer bytes, memory-only)

[execute ────────────────────────────────────────────────────────────]
  Stage 3: Inference (MNN session, no MNNConvert lib linked)
            - Load MNN from memory buffer (MnnInterpreterSafe::from_buffer)
            - Frame + ISP params as tensor inputs
            - Warped frame output
            - Next params stored in controller for next frame
```

### 8.2 ISP PARAMS AS MNN TENSORS

All ISP parameters flow through MNN tensors, never Rust function arguments:

**Input tensors (per-frame runtime):**
  - `GpuWarp/gdc_k1`  [1]  — Radial distortion k1
  - `GpuWarp/gdc_k2`  [1]  — Radial distortion k2
  - `GpuWarp/gdc_k3`  [1]  — Radial distortion k3
  - `GpuWarp/zoom`    [1]  — Digital zoom factor [1.0, 4.0]
  - `GpuWarp/vcm`     [1]  — Focus motor position [0, 1]
  - `GpuWarp/eis_dx`  [1,1,H,W]  — EIS X displacement grid
  - `GpuWarp/eis_dy`  [1,1,H,W]  — EIS Y displacement grid

**Constant initializers (built at init time):**
  - `GpuWarp/grid_x`  [1,1,1,W]  — Normalized X coords [-1, 1]
  - `GpuWarp/grid_y`  [1,1,H,1]  — Normalized Y coords [-1, 1]
  - `GpuWarp/zero`    [1]  — 0.0
  - `GpuWarp/one`     [1]  — 1.0

**Computation graph (fully in ONNX, GPU by MNN):**
  - focal_factor = zoom * (1 + vcm * BREATHING)    # BREATHING = 0.15
  - effective_k1 = k1 / focal_factor
  - effective_k2 = k2 / focal_factor
  - effective_k3 = k3 / focal_factor
  - r² = grid_x² + grid_y²
  - r⁴ = r²²
  - r⁶ = r⁴·r²
  - denom = 1 + k1·r² + k2·r⁴ + k3·r⁶
  - inv_denom = 1/denom
  - gdc_x = grid_x * inv_denom
  - gdc_y = grid_y * inv_denom
  - final_x = gdc_x + eis_dx
  - final_y = gdc_y + eis_dy
  - grid = Concat([final_x, final_y], axis=-1)  # [1,H,W,2]
  - frame = GridSample(input, grid)

**Output tensor:**
  - `GpuWarp/frame`  [1,3,H,W]  — Warped output frame

### 8.3 CONTROLLER PARAMS FEEDBACK LOOP

```
Controller ──→ [k1,k2,k3,zoom,vcm,eis_dx,eis_dy] ──→ MNN Inference
                                                         ↓
Controller ←── [updated params]          ←── MNN Output tensors
```

### 8.4 MEMORY-BASED CONVERSION (SAME-PROCESS, NO PERSISTENT FILES)

- ONNX model: generated in memory as `Vec<u8>`, never written to disk
- ONNX→MNN conversion: `mnn_convert_onnx_buffer()` in `cam-rust/cam-isp/mnn_sys/mnn_convert_api.cpp`
  - Takes ONNX bytes → writes to mkstemp temp file → calls MNN::Cli::convertModel
  - Reads output temp file → Returns MNN bytes → unlinks both temp files
  - Temp files exist only during conversion (ms-scale), then deleted
  - libMNNConvertDeps.so linked directly (no subprocess, no IPC)
- MNN model: loaded via `from_buffer()`, never read from file
- Debug builds (`cfg!(debug_assertions)`): dump ONNX/MNN to named files for inspection
- Release builds: no persistent files — all cleanup immediate
- File names use mkstemp template (`mnn_onnx_XXXXXX`, `mnn_out_XXXXXX`) in CWD

### 8.5 GPU OPTIMIZATION VIA MNN OPSET

- GDC grid computation uses MNN optimized ops (Mul, Add, Div, Concat, Reshape)
- MNN Executor fuses these ops into efficient GPU kernels
- All arithmetic ops run on GPU via MNN Vulkan backend
- GridSample runs on GPU via VulkanGridSample
- Result: entire warp pipeline (grid compute + sample) is GPU-only, zero CPU

### 8.6 RUST LIBS LINKED AT BUILD TIME

- `libmnncore.so` — runtime inference
- `libMNN_Vulkan.so` — Vulkan backend for GPU inference
- `libMNNConvertDeps.so` — ONNX→MNN conversion (same-process, buffer API via `mnn_convert_onnx_buffer()`)
- Static FFI (`mnn_convert_api.cpp`) compiled into Rust crate (CC/ar in build.rs)
- No subprocess, no IPC, no external converter binary

---

## 9. CI DEBUGGING TECHNIQUE

### Problem
Cannot view raw GitHub Actions CI logs locally (403/authentication required).
Annotations API only shows exit codes and basic warnings, NOT Rust compilation errors.

### Solution: Artifact Capture + get_ci_logs.py

**Step 1: CI captures build output to a file**

In `.github/workflows/ci.yml`, save cargo output to `${{ runner.temp }}` using `tee -a`:

```yaml
- name: Build debug (all targets, all features)
  run: |
    LOGFILE="${RUNNER_TEMP}/build-debug.log"
    for crate in cam-types cam-hal ...; do
      echo "=== $crate ===" | tee -a "$LOGFILE"
      cargo build -p "$crate" --all-targets --all-features 2>&1 | tee -a "$LOGFILE"
    done

- name: Upload debug build logs
  if: failure()
  uses: actions/upload-artifact@v4
  with:
    name: build-debug-logs
    path: ${{ runner.temp }}/build-debug.log
    retention-days: 7
```

**Step 2: Download and grep with get_ci_logs.py**

Script at `scripts/get_ci_logs.py`:

```bash
# Set PAT (reads GITHUB_TOKEN or GH_TOKEN env vars automatically)
export GITHUB_TOKEN="ghp_..."

# Download latest run logs and grep for errors
python3 scripts/get_ci_logs.py --grep "error\[" --branch master

# Download specific run
python3 scripts/get_ci_logs.py --run 12345678 --grep "error\["

# Save zip for offline inspection
python3 scripts/get_ci_logs.py --save-zip ci-logs.zip
```

**Key details:**
- Uses the GitHub API without auth for public data (runs list, annotations)
- Artifact download requires `GITHUB_TOKEN` with `actions:read` scope
- Strips ANSI escape codes before grepping
- Groups results by log file for easy triage
- Total matches printed at end

### Cargo Per-Crate Loop Pattern

Instead of `cargo build --workspace` (which stops at first error), build each crate individually to collect ALL errors:

```yaml
- name: Build debug
  run: |
    ERRORS=0
    for crate in cam-types cam-hal cam-hal-android cam-hal-linux cam-isp cam-core cam-onnx cam-motion cam-binder; do
      cargo build -p "$crate" --all-targets --all-features 2>&1 || ERRORS=$((ERRORS+1))
    done
    if [ "$ERRORS" -ne 0 ]; then exit 1; fi
```

Same pattern for clippy:
```yaml
- name: Run clippy
  run: |
    ERRORS=0
    for crate in cam-types cam-hal ...; do
      cargo clippy -p "$crate" --all-targets --all-features -- -D warnings || ERRORS=$((ERRORS+1))
    done
    if [ "$ERRORS" -ne 0 ]; then exit 1; fi
```

For tests, use `--no-fail-fast`:
```yaml
- name: Run tests
  run: cargo test --workspace --all-targets --all-features --no-fail-fast
```

### Avoiding `defaults.run.working-directory`

Using `defaults:` block at job level can cause git errors (`exit code 128`) on some runners.
Always use per-step `working-directory:` instead:

```yaml
# ❌ Avoid this:
  rust-lint:
    defaults:
      run:
        working-directory: ./cam-rust
    steps:
      - uses: actions/checkout@v4
      - run: cargo build

# ✅ Use per-step working-directory:
  rust-lint:
    steps:
      - uses: actions/checkout@v4
      - name: Build
        working-directory: ./cam-rust
        run: cargo build
```

---

## 10. PROJECT DOCUMENTATION INDEX

All project documentation is in markdown. Reference these files before asking questions or making assumptions:

### Core Architecture
- `docs/architecture/PIPELINE_BLOCKS.md` — **All pipeline blocks with ONNX input/output tensor specs**
- `docs/api/CONTROLLER_API.md` — **Unified controller API documentation**
- `cam-rust/cam-isp/src/controller_api.rs` — **Unified controller API (ControllerApi trait)**
- `cam-rust/cam-isp/src/rectifier_model.rs` — **Mock ONNX model generator (no PyTorch)**
- `isp-rectifier/MODEL_SPECIFICATION.md` — **Neural ISP controller model spec (267→20)**
- `isp-rectifier/RUST_API_STATUS.md` — **Rust API for rectifier integration**
- `isp-rectifier/TEACHER_ANALYSIS.md` — **Teacher model analysis (AWB/CCM)**
- `docs/architecture/DEBAYER_DESIGN.md` — Bayer demosaic algorithm design and comparison
- `docs/architecture/UNPACK_IMPLEMENTATION_SUMMARY.md` — INT32→FLOAT unpack implementation
- `docs/architecture/UNPACK_PERFORMANCE.md` — Unpack block performance analysis

### MNN & Vulkan GPU
- `docs/guides/MNN_VULKAN_GUIDE.md` — MNN Vulkan backend integration guide
- `docs/guides/MNN_SOLUTION_SUMMARY.md` — MNN integration summary and architecture
- `docs/guides/mnn-inference-guide.md` — MNN inference API usage guide
- `docs/guides/MEMFD_MNN_GUIDE.md` — Zero-copy memory (memfd) with MNN

### Performance & Profiling
- `docs/performance/PERFORMANCE_BENCHMARK.md` — HD/FHD/4K Vulkan benchmark results
- `docs/performance/PERFORMANCE_BENCHMARKS.md` — Cross-profile performance comparison
- `docs/performance/PERF_REPORT.md` — Performance report with optimization analysis
- `docs/performance/SIMD_PERF.md` — SIMD (NEON/SSE) performance analysis

### Configuration & Profiles
- `docs/guides/profiles-technical.md` — Pipeline profile technical reference (LITE/MED/HEAVY/PRO/UNIFIED)
- `docs/testing/TESTING.md` — Test suite structure and how to run tests

### Project Status
- `README.md` — Project overview and quick start
- `docs/BUILD_STATUS.md` — Current build status and known issues
- `docs/MNN_STATUS.md` — MNN integration status

### Quick Reference
```
Block I/O Reference:    docs/architecture/PIPELINE_BLOCKS.md
Controller API:         cam-rust/cam-isp/src/controller_api.rs
Neural Model Spec:      isp-rectifier/MODEL_SPECIFICATION.md
Rust API Status:        isp-rectifier/RUST_API_STATUS.md
Pipeline Profiles:      docs/guides/profiles-technical.md
MNN/Vulkan Setup:       docs/guides/MNN_VULKAN_GUIDE.md
Performance Numbers:    docs/performance/PERFORMANCE_BENCHMARK.md
Test Commands:          docs/testing/TESTING.md
```

---

## 11. PROJECT ROADMAP / OUTSTANDING WORK (TODO)

The live, prioritized list of remaining work (status, P1/P2/P3, build/test
commands, key files) lives in **[`docs/overview/ROADMAP.md`](docs/overview/ROADMAP.md)**.

When starting a new task, consult `docs/overview/ROADMAP.md` first and keep it in sync:
- Mark items `done` as they land; append new findings under the relevant priority.
- **Per-task completion sequence (mandatory):** when a task completes:
  (1) write or update the task's markdown document — design/analysis/findings
  under `docs/` (graduated from the `.agent/briefs/` scratch once the work is
  complete, per §1.1); (2) update the ROADMAP entry and the dated "Status"
  block to reflect the new state, including test counts and behavioral
  changes; (3) commit both together with the code (or immediately after, per
  §1.3). No task is "done" until its md trail and the ROADMAP say so.
- **Pending items from new requests (mandatory):** any new user request or
  directive that identifies work NOT completed in the same turn (a pending TODO,
  a blocked approach awaiting a device test or a decision, a follow-up) MUST be
  recorded in `docs/overview/ROADMAP.md` as a PENDING/actionable item — even as
  a minimal one-line entry (its status need not be maintained until the work
  starts) — so pending actionable work is tracked and never forgotten. Do not
  leave it only in `.agent/briefs/` (scratch) or only as a code `TODO(...)`
  marker; the ROADMAP is the durable tracker. This complements the per-task
  completion sequence above, which covers work that IS complete.
- **Record discovered follow-ups / side issues as new ROADMAP todos
  (mandatory):** whenever ANY task — implementation, analysis, review,
  verification, or a device run — finds or figures out a follow-up or side issue
  (a related bug, a needed refactor, an improvement, a gap, a newly-discovered
  dependency, a "while-I'm-here" opportunity), record it as a PENDING/actionable
  TODO in `docs/overview/ROADMAP.md` in the same turn — do not leave it only in
  code comments, the commit message, `.agent/briefs/` scratch, or chat. Search
  the ROADMAP for an existing entry first and merge into it rather than
  duplicating; a minimal one-line entry is fine. A discovered follow-up that
  never reaches the ROADMAP is a follow-up that gets lost. Subagents cannot edit
  the ROADMAP (§1.10 parent-owned docs): they report discovered follow-ups in
  their result and the parent records them. This complements "Pending items from
  new requests" (which covers user-requested work): this rule covers anything
  DISCOVERED while doing ANY task, regardless of origin. Give each such entry
  its dependency info per the rule below.
- **Tasks carry their dependencies (mandatory):** a ROADMAP task often has a
  prerequisite task that must be done before the actual task can carry on (a
  device-validation gate before the implementation it gates; a foundation/API
  landing before the consumer that builds on it; a design decision before the
  code that assumes it). Every PENDING/actionable task entry MUST record its
  dependency info when it is added or updated — the prerequisite task(s) that
  must land first and/or the task it unblocks, referenced by ROADMAP
  entry/short name — so ordering is never ambiguous and a task is never started
  before its prereqs are satisfied. "None known yet" is a valid minimal entry at
  creation; fill it in as soon as the ordering is known, and when a prereq
  lands, update the dependent entry in the same doc update. A task blocked on a
  prereq is marked PENDING/blocked-with-prereq, not started. Landed/historical
  entries are not retrofitted.
- **Outstanding priorities / pending-actionable items live in
  `docs/overview/ROADMAP.md`, not here** — this file holds GENERAL rules only
  (process, conventions, workflows). Project-specific work items (priorities,
  P-numbered TODOs, pending/blocked approaches, follow-ups) are recorded in the
  ROADMAP per the two mandatory rules above.

---

## 12. WHERE TO ASK WHEN STUCK

- Architecture questions → `docs/architecture/` and `cam-rust/cam-isp/src/`
- Pipeline blocks / tensor specs → `docs/architecture/PIPELINE_BLOCKS.md`
- Controller API → `cam-rust/cam-isp/src/controller_api.rs`
- ONNX / MNN conversion & inference → `cam-rust/cam-onnx/` and `cam-rust/cam-isp/src/onnx/`
- MNN / Vulkan GPU → `docs/guides/MNN_VULKAN_GUIDE.md`, `docs/guides/mnn-inference-guide.md`
- Vulkan shaders → `vulkan_isp/`
- HAL integration (Android / V4L2 / binder) → `cam-rust/cam-hal-*`, `cam-rust/cam-binder/`
- Performance → `docs/performance/PERFORMANCE_BENCHMARK.md`, `docs/performance/SIMD_PERF.md`
- Testing → `docs/testing/TESTING.md`
- Roadmap / what's planned → `docs/overview/ROADMAP.md`
- CI failures → `scripts/get_ci_logs.py` (see §9)

If a doc disagrees with the code, trust the code and file an issue to update the doc.
