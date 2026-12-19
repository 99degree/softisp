# MNN input: stop per-frame copyFromHostTensor by binding the pooled AHB slot

**Date:** 2026-12-19
**Branch:** `agent-anw-ahb-mnn` (worktree `anw-ahb-mnn`, based on `origin/master` 6673c189)
**Status:** implemented in `anw/` only — UNVERIFIED (subagent may not run `cargo build/check/test/clippy`; main agent verifies, user runs the device test).
**Scope:** anw-local only. No cam-isp, mnnengine, mnn_wrapper.cpp, or cam-tract changes.

## Symptom (audit-verified)

Every MNN inference frame pays a `copyFromHostTensor` host→device upload of
H×W×2 bytes (~10 MB at 2592×1940) for the graph input. The input is already
verbatim packed INT32 `[1,1,H,W/2]` via the fused `isp.unpack32_blc_normal_cfa`
head (`cam-rust/cam-isp/src/blocks/normalize_blc_unpack32_cfa.rs:233-252`), and
`MnnEngine` uses `InputMode::RawInt` — caller pointer passed through as-is, no
CPU lane-split, no CPU widening (`cam-rust/cam-isp/src/mnnengine/layout.rs:79-102`,
`staged.rs:662-666`, `staged.rs:697-698`).

## Root cause

The camera's RAW16 AHB (format 0x20) is rejected as MNN input backing:
`mnn_input_ahb_supported()` returns false for RAW16
(`anw/src/pipeline_runner/ahb_format.rs:17-19`). The worker consequently
latched `mnn_input_ahb_ok = false`, dropped `input_ahb_slot`, and cleared
`prepared` (worker.rs:547-559, "camera AHB is RAW16; MNN input stays on host
upload") → `pooled_ahb_staged = false` → `params.input_buffer`/`params.input_ahb`
stayed None (worker.rs:861-870 not reached) → `run_prepared()` cleared any
binding (`rebind_ahb(null_mut(), …)`, `cam-rust/cam-isp/src/mnnengine/staged.rs:400-458`)
→ `mnn_run_true_zero_copy` saw `flags != MNN_MEMORY_AHARDWAREBUFFER` and called
`copyFromHostTensor` (`cam-rust/cam-isp/mnn_sys/mnn_wrapper.cpp:1005-1011`).

Meanwhile the worker *did* create a pooled `AhbInputSlot` (BLOB format 0x21,
which `mnn_input_ahb_supported` accepts, `anw/src/ahb_input.rs:85-133`,
capacity 8× frame bytes) and `prepare()` imported it as device memory before
`resizeSession` (`cam-rust/cam-isp/src/mnnengine/staged.rs:86-185`,
`session_build.rs:156-181`) — but the RAW16 detection invalidated it on the
first frame, so it was never bound.

**Second root-cause layer (found by central verification, 2026-12-19):** removing
the invalidation alone is NOT sufficient. The slot-creation gate
(`input_ahb_ok`, worker.rs:476-477 pre-fix) required
`state.mnn_input_ahb_ok`, and the loop order is: slot creation (477) → prepare
(502) → `capture_one` (526, sets `state.geometry` at 281) → RAW16 latch (559).
On iteration 1 the slot cannot be created (`geometry` is still None); from
iteration 2 the latch is already false, so the gate blocks creation forever.
For RAW16 cameras the pooled slot is therefore NEVER created — staging and
params population never activate, and MNN stays on `copyFromHostTensor`. The
latch must gate only the CAMERA AHB binding (`camera_ahb`, the second
`input_ahb_ok` at 571), never the pooled BLOB slot (format 0x21, which MNN's
importer accepts and which the worker stages synchronously — the
acquire-fence/zero-inference concern of 9e9f67ba does not apply to it).

## Re-trace (current line numbers, verified against this worktree's worker.rs)

Audit references were stale (ef9a45f2 / 6673c189 shifted worker.rs by ~+90 lines).

| Audit (stale) | Current (this worktree) | Meaning |
|---|---|---|
| worker.rs:506-518 | worker.rs:547-559 | RAW16 invalidation block (log line lives here) |
| worker.rs:609-629 | worker.rs:656-675 | staging: `slot.stage(&frame)` → `pooled_ahb_staged` |
| worker.rs:813-823 | worker.rs:861-870 | params: `input_buffer`/`input_ahb` from staged slot |
| staged.rs:400-458 | staged.rs:400-458 | `run_prepared` keeps binding when `p.input_ahb` is Some |
| staged.rs:495-516 | staged.rs:495-516 | INPUT_MEMORY flags probe |
| mnn_wrapper.cpp:1005-1011 | mnn_wrapper.cpp:1005-1011 | `copyFromHostTensor` skip when flags == 0x2000 |
| ahb_format.rs:17-19 | `anw/src/pipeline_runner/ahb_format.rs:17-19` | `mnn_input_ahb_supported` (RAW16 → false) |
| layout.rs:79-102 | `cam-rust/cam-isp/src/mnnengine/layout.rs:79-102` | `InputMode::RawInt`, no CPU split |
| staged.rs:662-666 | `cam-rust/cam-isp/src/mnnengine/staged.rs:662-666` | `RawInt`: no scratch, no widening |

## Fix (anw-local)

**worker.rs (primary), two changes:**

1. In the RAW16 block (worker.rs:547-566), remove the pooled-slot
   invalidation:

   * keep `state.mnn_input_ahb_ok = false` — this still prevents binding the
     camera's RAW16 AHB directly (`camera_ahb` stays None at worker.rs:606, so
     the RAW16 guard is NOT weakened);
   * remove `state.input_ahb_slot = None;` and `state.prepared = None;` — the
     pooled BLOB slot survives and `prepared` (which already bound the slot's
     `input_buffer`/`input_ahb` at prepare time, worker.rs:506-510) is reused.

2. Decouple the slot-creation gate from the camera-format latch (central
   verification fix): the pre-capture gate becomes
   `let input_slot_ok = !input_ahb_off || direct_active;` (global AHB switch
   only) and gates slot creation. The post-capture `input_ahb_ok` (worker.rs
   571-572, which keeps `&& (mnn.is_none() || state.mnn_input_ahb_ok)`) still
   gates `camera_ahb` — the camera RAW16 AHB remains unbound. The pooled slot
   is a BLOB-format AHB (0x21) that MNN's importer accepts and that the worker
   stages synchronously before each run, so the latch (a camera-ABH format +
   acquire-fence concern) must not prevent its creation. The log line is
   updated to match ("staging into the pooled BLOB input slot instead").

No other file changes. `ahb_format.rs`, `ahb_input.rs`, staged.rs, engine.rs,
mnn_wrapper.cpp are untouched. `mnn_input_ahb_supported(0x21)` still returns
true, so the pooled slot remains eligible (`anw/src/pipeline_runner/mod.rs:667-669`
test unaffected).

## Data flow after the fix

1. `prepare()` (worker.rs:502-518): imports the pooled slot as device memory via
   `mnn_import_ahb_as_device_memory` + `resizeSession`; input tensor flags become
   `MNN_MEMORY_AHARDWAREBUFFER` (0x2000).
2. Capture: RAW16 detected → `mnn_input_ahb_ok = false`, slot kept, `prepared`
   kept. `camera_ahb = None` (camera RAW16 AHB not bound directly).
3. Stage (worker.rs:656-675): `slot.stage(&frame)` does one `copy_from_slice` of
   identical bytes into the AHB mapping → `pooled_ahb_staged = true`, `staged =
   slot.bytes()`. This is the only host work per frame (an identical-bytes memcpy
   into owned tensor memory; permitted by the zero-copy mandate).
4. Params (worker.rs:861-870): `params.input_buffer = Some(buf)`,
   `params.input_ahb = Some(binding)` from the staged slot.
5. `run_prepared()` (staged.rs:400-458): `frame_input_ptr == meta.input_ahb_ptr`
   (same slot pointer, generation 0 both sides) → no rebind; INPUT_MEMORY probe
   (staged.rs:495-516) reports `flags=0x2000 ahb_backed=true`.
6. `mnn_run_true_zero_copy` (mnn_wrapper.cpp:1005-1011): flags ==
   `MNN_MEMORY_AHARDWAREBUFFER` → `copyFromHostTensor` skipped; the GPU shader
   splits the int32 words directly from the imported AHB memory.

## Expected device-log evidence

**Disappear:** none strictly disappears; the per-frame cost that disappears is
the `copyFromHostTensor` of ~10 MB/frame (no dedicated log line for it).

**Appear / persist:**
- On the first RAW16 frame: `camera AHB is RAW16; camera AHB not bound to MNN —
  staging into the pooled BLOB input slot instead (direct Vulkan keeps its AHB
  path)` (updated wording) — the camera AHB is not bound directly to MNN; the
  pooled slot backs the input tensor.
- `input binding: flags=0x2000 ahb_backed=true frame_ahb={:p} bound_ahb={:p}`
  (`staged.rs:495-516`, `0x2000` = MNN_MEMORY_AHARDWAREBUFFER) on every frame
  after the first — previously a host-upload path.
- No new error/warning; `AHB input slot unavailable` only on allocation failure.
- NOTE (device verification): CPU-written slot data becoming visible to MNN's
  Vulkan backend (coherence of the CPU mapping with the imported device
  memory) is NOT confirmable by reading — the device test must confirm frames
  are not garbage/zeros (the 9e9f67a zero-inference failure mode is the thing
  to watch for; unlike the camera-AHB case the staging is synchronous, but
  cache/fence behavior on Adreno is a runtime property).

## Scope guards honored

- anw-local only: `anw/src/pipeline_runner/worker.rs` primary; no cam-isp,
  mnnengine, mnn_wrapper.cpp, or cam-tract changes.
- RAW16 check still prevents binding the camera's AHB to MNN (`mnn_input_ahb_ok`
  latched false → `camera_ahb = None`). Only the pooled-slot invalidation is
  removed.
- Tract skip-CPU/AHB path NOT enabled: `input_ahb` is only set for the MNN
  engine path here; tract still reads `p.buf`. Leaving a TODO for the
  tract-wgpu external-buffer fork follow-up.
- MNN output side (`ahb_wanted` gating on `ahb_present`, `mnn_run_ahb_output`)
  is out of scope; not changed.

## Follow-up workstreams (documented, not done)

1. **Tract skip-CPU after the external-buffer fork lands:** tract consuming
   `input_ahb` (while still reading `p.buf`) would break; enable only once the
   tract-wgpu external-buffer fork provides a clean `input_ahb` contract. TODO
   comment left at the worker staging site if helpful.
2. **Camera RAW16 AHB direct binding (eventual no-memcpy endgame):** requires an
   MNN importer change to accept RAW16; the worker currently stages identical
   bytes into the pooled BLOB slot instead. Documented here so it is not
   re-opened as a bug.
3. **MNN output-side gating** (`ahb_wanted` on `ahb_present`, `mnn_run_ahb_output`):
   separate gap, out of scope.

## Assumptions (UNVERIFIED — main agent verifies, user runs device test)

- `AhbInputSlot::buffers()` returns a stable `AhbBinding` (ptr, capacity,
  generation 0) across frames; `prepare_params() == expected` holds because
  `input_generation`/`output_generation` are both 0 for the stable slot
  (`cam-rust/cam-isp/src/engine.rs:281-310`).
- `prepare()` imports `p.input_ahb` as device memory before `resizeSession`
  (`cam-rust/cam-isp/src/mnnengine/staged.rs:86-185`), so the input tensor is
  AHB-backed from prepare time.
- `run_prepared()` keeps the binding when `p.input_ahb` is Some and pointers
  match (`cam-rust/cam-isp/src/mnnengine/staged.rs:400-458`), and the generation
  check passes (`staged.rs:360-367`, generation 0 == 0).
- `mnn_run_true_zero_copy` skips `copyFromHostTensor` when flags ==
  `MNN_MEMORY_AHARDWAREBUFFER` (`mnn_wrapper.cpp:1005-1011`).
- `slot.capacity_bytes()` (8× frame bytes, `anw/src/ahb_input.rs:64-82`) is
  ≥ the INT32 input size H×W×2 bytes, so `slot.stage()` does not overflow and
  `rebind_ahb` capacity check passes.
- These are assumptions because the subagent cannot compile; behavior claims
  become facts only after the main agent's `cargo check`/`clippy`/test run and
  the user's device test.

## Commit

`perf(anw): bind pooled AHB slot for MNN input — drop per-frame copyFromHostTensor upload`
