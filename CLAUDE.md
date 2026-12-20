# SoftISP — CLAUDE.md

> **`AGENTS.md` is canonical.** Every coding rule, the CI gate, commit format,
> worktree/verification workflow, the anti-avoidance rules, on-device testing
> procedure, and the documentation index (§10) live there. The live, prioritized
> tracker for ALL project work — remaining / pending / actionable items, status,
> build/test commands, key files — is **`docs/overview/ROADMAP.md`**.
>
> This file is deliberately a **thin orientation pointer**; it does NOT duplicate
> those summaries (so it cannot drift stale). When anything disagrees, follow
> `AGENTS.md`.

## What SoftISP is

A complete camera ISP pipeline in Rust with Vulkan GPU acceleration: raw Bayer
sensor data is converted into display-ready images in real time
(`Raw → Unpack → BLC → WB → Demosaic → CCM → Tone → Denoise → Display`).
Pipeline stages are `IspBlock`s composable into ONNX graphs, executed by
interchangeable engines — Burn/wgpu (default), tract, MNN/Vulkan, CPU, and the
direct-Vulkan path — each built as a separate cdylib and loaded at runtime
(`anw/src/engine_loader.rs`), so one engine can be replaced without relinking
the core. Full overview and quick start: **`README.md`**.

## Orientation path

1. **`README.md`** — project overview + quick start.
2. **`AGENTS.md`** — coding rules, CI gate, commit format, worktree/verification
   workflow, anti-avoidance rules, on-device testing, doc index (§10). Holds
   GENERAL rules only.
3. **`docs/overview/ROADMAP.md`** — the live, prioritized list of remaining /
   pending / actionable work (status, P-numbers, build/test commands, key
   files). Project-specific pending/actionable items are tracked HERE, not in
   `AGENTS.md`.

When in doubt: `README.md` (what it is) → `AGENTS.md` (how to work on it) →
`docs/overview/ROADMAP.md` (what is left / pending).
