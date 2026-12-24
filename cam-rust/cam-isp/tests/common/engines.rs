//! Engine registry helpers for engine-agnostic integration tests.
//!
//! Compile-trap guard: nothing in this module (or any `common/` module) may
//! import a cam-mnn item. The `mnn_vulkan` engine resolves at runtime from
//! the registry — cam-isp no longer registers it (`cam_isp::init()` does not,
//! and plan §9.5's optional `test-mnn` dev-dep is not implementable: Cargo
//! rejects `optional = true` on a dev-dependency), so declared mnn arms here
//! skip-with-reason. The MNN arms run from the copy of this suite in
//! `cam-mnn/tests/`, where the engine is linked natively.

use std::sync::Once;

use cam_isp::engine::{engine_names, select_engine_by_name, IspEngine};

/// Environment variable narrowing which declared engines a test run executes.
/// Comma-separated engine names; unset means "every declared engine".
pub const ENGINES_ENV: &str = "SOFTISP_TEST_ENGINES";

/// How an engine treats a warp block passed to `IspEngine::build`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum WarpBlockSupport {
    /// The block is composed into the engine's graph.
    Supported,
    /// The block is accepted and ignored (the engine has its own warp path,
    /// or warp is not part of its graph story).
    Ignored,
    /// The block is rejected with `IspError::Unsupported`.
    Unsupported,
}

/// Static per-engine capability declaration for the test matrix.
///
/// `IspEngine` has no warp/stats-query method (`capabilities()` only covers
/// image/stats/coefficients), so what an engine does with a warp block or
/// fills in `IspFrame::aux` is declared here, each value read from the engine
/// source it describes. Tests declare the capabilities they need (`engine_probe!`
/// `need: [...]`) and skip-with-reason when an engine lacks one.
#[derive(Debug, Clone, Copy)]
pub struct EngineSpec {
    /// Declared name used by tests and `SOFTISP_TEST_ENGINES`.
    pub name: &'static str,
    /// Whether `build()` composes the blocks into an executable graph.
    pub graph_engine: bool,
    /// What `build()` does with a warp block.
    pub warp_block: WarpBlockSupport,
    /// Whether `process()` fills `IspFrame::aux` with statistics
    /// (`stats_measured` / `calibration_stats`).
    pub stats_aux: bool,
    /// Whether `IspFrame::aux.timing` carries `FramePhaseTimings`.
    pub phase_timing: bool,
    /// Whether the engine needs a GPU device to run at all.
    pub device_required: bool,
}

/// The declared matrix. Phase 1: cpu + mnn_vulkan; tract/burn join in phase 2
/// with their own evidence entries.
const ENGINE_SPECS: &[EngineSpec] = &[
    EngineSpec {
        name: "cpu",
        // Fixed 16-stage pure-Rust pipeline; build() consumes the blocks for
        // interface compatibility only (cpu.rs:99-105).
        graph_engine: false,
        // Own internal warp (warp_image, cpu.rs:31, :374-400); an external
        // warp block is ignored.
        warp_block: WarpBlockSupport::Ignored,
        // Fills aux with stats_measured: true + calibration_stats (cpu.rs:432-449).
        stats_aux: true,
        // No phase split: CPU reports coarse durations only (cpu.rs:474-477).
        phase_timing: false,
        device_required: false,
    },
    EngineSpec {
        name: "mnn_vulkan",
        // build() composes head+aux+warp into an MNN session
        // (cam-mnn/src/engine/session_build.rs).
        graph_engine: true,
        // Warp passes through to build_session; the only engine with a warp
        // graph path (cam-mnn/src/warp.rs `GpuWarpEngine` — cam-mnn has no
        // feature gate; every target there is MNN-side by definition).
        warp_block: WarpBlockSupport::Supported,
        // Graph stats blocks read back into aux
        // (cam-mnn/src/engine/staged.rs:1114-1120).
        stats_aux: true,
        // aux.timing: FramePhaseTimings on every frame
        // (cam-mnn/src/engine/staged.rs:1115-1120).
        phase_timing: true,
        device_required: true,
    },
];

/// The static spec for a declared engine name, if the matrix knows it.
pub fn engine_spec(name: &str) -> Option<&'static EngineSpec> {
    ENGINE_SPECS.iter().find(|spec| spec.name == name)
}

/// Why an engine could not be produced for a test arm.
#[derive(Debug, Clone)]
pub enum EngineUnavailable {
    /// No factory with this name (or alias) is registered in this build —
    /// the generated test skips with this reason.
    NotRegistered(String),
    /// A factory exists but produced no engine — a real failure, never a skip.
    BuildFailed(String),
}

impl std::fmt::Display for EngineUnavailable {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::NotRegistered(reason) => f.write_str(reason),
            Self::BuildFailed(reason) => f.write_str(reason),
        }
    }
}

/// Register every engine a test may resolve: the CPU engine via
/// `cam_isp::cpu::register_cpu_engine()` and the rectifier plugin. Once-guarded
/// and idempotent — the registry must not be re-registered per test. C3 (core
/// rlib inventory): `cam_isp::init()` no longer registers the CPU engine (the
/// core must not carry it), so the helper registers it explicitly and the
/// declared `cpu` arms keep resolving. MNN is deliberately absent: the engines
/// moved to `cam-mnn` (C2), and the MNN arms of this suite run from
/// `cam-mnn/tests/` (plan §9.5 fallback — the optional dev-dep design was
/// rejected by Cargo); declared `mnn_vulkan` arms skip-with-reason here.
pub fn register_test_engines() {
    static ONCE: Once = Once::new();
    ONCE.call_once(|| {
        cam_isp::init();
        cam_isp::cpu::register_cpu_engine();
        super::register_rectifier_engine();
    });
}

/// Resolve a declared engine name to its exact registered factory name.
///
/// The registry's own `select_engine_by_name` matches case-insensitively:
/// an exact name first, then a *family prefix* fallback (the query is a
/// prefix of the factory name: `"mnn_vulkan"` matches `mnn_vulkan_a`/`_b`;
/// a mid-string substring no longer matches), so resolution here is
/// exact-first:
/// 1. exact name;
/// 2. case-insensitive exact name (`cpu` -> `CPU`);
/// 3. case-insensitive prefix, first hit in priority order (`mnn_vulkan` ->
///    `mnn_vulkan_a`, the dual-GPU factories' shared family name).
/// Never a mid-string match: a future engine whose name merely *contains* a
/// declared name cannot hijack it.
fn resolve_registered(name: &str, registered: &[&'static str]) -> Option<&'static str> {
    if let Some(exact) = registered.iter().copied().find(|r| *r == name) {
        return Some(exact);
    }
    let lower = name.to_lowercase();
    registered
        .iter()
        .copied()
        .find(|r| r.to_lowercase() == lower)
        .or_else(|| {
            registered
                .iter()
                .copied()
                .find(|r| r.to_lowercase().starts_with(lower.as_str()))
        })
}

/// Create an engine instance by declared name.
///
/// Resolution is exact (see [`resolve_registered`]); instantiation delegates
/// to `select_engine_by_name` — the only public creation path — with the
/// *resolved* registry name, never the caller's raw string, so the registry's
/// family-prefix fallback cannot pick a substring-colliding engine. The
/// registry exact-matches first anyway; resolving here keeps the
/// declared-name mapping in one place.
pub fn make_engine(name: &str) -> Result<Box<dyn IspEngine>, EngineUnavailable> {
    register_test_engines();
    let registered = engine_names();
    let resolved = resolve_registered(name, &registered).ok_or_else(|| {
        EngineUnavailable::NotRegistered(format!(
            "engine '{name}' is not registered in this build (registered: {})",
            registered.join(", ")
        ))
    })?;
    select_engine_by_name(resolved).ok_or_else(|| {
        EngineUnavailable::BuildFailed(format!(
            "engine '{resolved}' is registered but could not be instantiated"
        ))
    })
}

/// Whether `SOFTISP_TEST_ENGINES` selects `name` (unset = everything).
pub fn engine_selected(name: &str) -> bool {
    match std::env::var(ENGINES_ENV) {
        Err(_) => true,
        Ok(list) => {
            let wanted = name.to_lowercase();
            list.split(',')
                .map(|entry| entry.trim().to_lowercase())
                .any(|entry| entry == wanted)
        }
    }
}

/// The effective engine matrix: declared engines that are selected by
/// `SOFTISP_TEST_ENGINES` (unset = all declared) *and* registered in this
/// build. Declaration order preserved.
pub fn selected_engines(declared: &[&str]) -> Vec<String> {
    register_test_engines();
    let registered = engine_names();
    let filter: Option<Vec<String>> = std::env::var(ENGINES_ENV).ok().map(|list| {
        list.split(',')
            .map(|entry| entry.trim().to_lowercase())
            .filter(|entry| !entry.is_empty())
            .collect()
    });
    declared
        .iter()
        .filter(|name| {
            let lower = name.to_lowercase();
            let selected = match &filter {
                None => true,
                Some(entries) => entries.iter().any(|entry| *entry == lower),
            };
            selected && resolve_registered(name, &registered).is_some()
        })
        .map(|name| (*name).to_string())
        .collect()
}
