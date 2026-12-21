//! Shared setup for the MNN-arm copies of the engine-agnostic integration
//! tests: engine registry helpers, synthetic frames, params, and the
//! `engine_probe!` macro.
//!
//! This is the plan §9.5 fallback: cam-isp's optional `test-mnn` dev-dep was
//! rejected by Cargo ("dev-dependencies are not allowed to be optional"), so
//! the MNN arms run here — cam-mnn is the crate under test and the engines
//! are linked natively (no registry trickery needed for MNN itself). This is
//! a copy of `cam-rust/cam-isp/tests/common/` minus the rectifier plugin
//! registration (cam-mnn carries no such dev-dep); when editing the
//! `engine_probe!` macro or the helpers, keep both copies in sync.
#![allow(dead_code)]

pub mod engines;
pub mod frames;
pub mod params;

/// Generate one `#[test]` per declared engine for an engine-agnostic test.
///
/// Each arm resolves its engine at runtime from the registry, so the matrix
/// compiles under any feature set: an engine not registered in this build
/// skips with a printed reason instead of failing to compile. Per arm the
/// macro: registers the test engines, resolves the engine (skip-with-reason
/// when unavailable), checks the static [`engines::EngineSpec`] capability
/// table (missing declared capability → printed SKIP, never a panic), honors
/// `SOFTISP_TEST_ENGINES` (non-selected → printed SKIP), then runs the body.
/// A runtime `IspError::Unsupported` is a skip-with-reason; any other error
/// fails the arm.
///
/// `macro_rules` cannot join identifiers (that needs the `paste` crate, a
/// dev-dependency this pilot must not add), so each arm spells its full test
/// name; keep the `<name>__<engine>` shape so `cargo test <name>__` selects
/// the whole family. `need:` (per engine arm) is a closure over `&EngineSpec`
/// returning whether the body's capability requirement holds (a missing
/// capability skips the arm with a printed reason). It is a per-arm closure —
/// not a top-level field list — because a metavariable bound outside the
/// engine repetition cannot drive a transcriber group nested inside it
/// (repetition-count mismatch); the per-arm binding mirrors `ignore:`.
///
/// ```text
/// engine_probe! {
///     engines: [
///         { engine: cpu, test: my_probe__cpu, need: { |spec| spec.stats_aux } },
///         { engine: mnn_vulkan, test: my_probe__mnn_vulkan,
///           need: { |spec| spec.stats_aux },
///           ignore: "requires MNN Vulkan device" },
///     ],
///     run(|engine: Box<dyn cam_isp::engine::IspEngine>,
///         spec: &common::engines::EngineSpec| -> cam_isp::error::IspResult<()> {
///         Ok(())
///     });
/// }
/// ```
// Test binaries that include `common` but declare no engine-agnostic probe
// (e.g. the rectifier integration tests) never expand this macro. The macro
// is used by other test binaries (via `#[macro_use]`), so `unused_macros`
// does not fire here.
macro_rules! engine_probe {
    (
        engines: [
            $(
                { engine: $engine:ident, test: $test:ident $(, need: { $need:expr } )? $(, ignore: $ignore:literal)? }
            ),* $(,)?
        ]
        $(,)?
        run( $body:expr )
        $(,)? $(;)?
    ) => {
        $(
            // The `<name>__<engine>` family shape (so `cargo test <name>__`
            // selects the whole family) trips the double-underscore snake-case
            // lint by design.
            #[allow(non_snake_case)]
            #[test]
            $(#[ignore = $ignore])?
            fn $test() {
                let __probe_test = stringify!($test);
                let __probe_name = stringify!($engine);
                common::engines::register_test_engines();
                let __probe_engine = match common::engines::make_engine(__probe_name) {
                    Ok(engine) => engine,
                    Err(common::engines::EngineUnavailable::NotRegistered(reason)) => {
                        eprintln!("SKIP {} [{}]: {}", __probe_test, __probe_name, reason);
                        return;
                    }
                    Err(common::engines::EngineUnavailable::BuildFailed(reason)) => {
                        panic!("{}: engine build failed: {}", __probe_test, reason);
                    }
                };
                let __probe_spec = common::engines::engine_spec(__probe_name).unwrap_or_else(|| {
                    panic!(
                        "{}: no EngineSpec declared for '{}' — add one to common/engines.rs",
                        __probe_test, __probe_name
                    )
                });
                $(
                    if !$need(__probe_spec) {
                        eprintln!(
                            "SKIP {} [{}]: required capability not supported",
                            __probe_test, __probe_name
                        );
                        return;
                    }
                )?
                if !common::engines::engine_selected(__probe_name) {
                    eprintln!(
                        "SKIP {} [{}]: not selected by {}",
                        __probe_test, __probe_name, common::engines::ENGINES_ENV
                    );
                    return;
                }
                match ($body)(__probe_engine, __probe_spec) {
                    Ok(()) => {}
                    Err(cam_isp::error::IspError::Unsupported(reason)) => {
                        eprintln!("SKIP {} [{}]: {}", __probe_test, __probe_name, reason);
                    }
                    Err(error) => panic!("{}: {}", __probe_test, error),
                }
            }
        )*
    };
}
