//! Shared setup for integration tests: engine registry helpers, synthetic
//! frames, params, and the `engine_probe!` macro.
#![allow(dead_code)]

use std::ffi::{c_char, CStr};
use std::sync::Once;

use cam_isp::engine::{register_engine, EngineFactory as HostFactory, IspEngine};
use cam_types::dynamic::{
    trait_object_from_box, EngineBox, EngineFactory, EngineHost, LogRecord, ENGINE_ABI_REVISION,
};

mod engines;
mod frames;
mod params;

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
/// the whole family. `need:` lists the [`engines::EngineSpec`] bool fields
/// the body requires; `ignore:` attaches `#[ignore = "..."]` to one arm.
///
/// ```text
/// engine_probe! {
///     engines: [
///         { engine: cpu, test: my_probe__cpu },
///         { engine: mnn_vulkan, test: my_probe__mnn_vulkan,
///           ignore: "requires MNN Vulkan device" },
///     ],
///     need: [stats_aux],
///     run(|engine, spec| -> cam_isp::error::IspResult<()> {
///         // engine: Box<dyn IspEngine>, spec: &EngineSpec
///         Ok(())
///     });
/// }
/// ```
macro_rules! engine_probe {
    (
        engines: [
            $(
                { engine: $engine:ident, test: $test:ident $(, ignore: $ignore:literal)? }
            ),* $(,)?
        ]
        $(, need: [ $($need:ident),* $(,)? ] )?
        $(,)?
        run( $body:expr )
        $(,)? $(;)?
    ) => {
        $(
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
                    if !__probe_spec.$need {
                        eprintln!(
                            "SKIP {} [{}]: capability '{}' not supported",
                            __probe_test, __probe_name, stringify!($need)
                        );
                        return;
                    }
                )*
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

/// Discards the plugin's log records; the test output is already noisy.
unsafe extern "C" fn discard_log(_level: i32, _target: *const c_char, _message: *const c_char) {}

/// Host callback for the engine registry.
///
/// Rebuilds the trait object from the plugin's raw parts and registers it,
/// mirroring `anw/src/engine_loader.rs`'s `host_register`.
unsafe extern "C" fn register_engine_factory(
    name: *const c_char,
    priority: i32,
    factory: EngineFactory,
) {
    if name.is_null() {
        return;
    }
    let name = unsafe { CStr::from_ptr(name) }
        .to_string_lossy()
        .into_owned();
    // The registry keeps a `&'static str`: leak the one name per engine, as
    // the runtime loader does for a library that never unloads.
    let name: &'static str = Box::leak(name.into_boxed_str());
    register_engine(HostFactory {
        name,
        priority,
        create_fn: Box::new(move || {
            // SAFETY: the factory lives in the linked plugin, which stays
            // mapped for the process lifetime.
            let EngineBox { data, vtable } = unsafe { factory() };
            // SAFETY: both halves came from the same compiler and sources.
            unsafe { trait_object_from_box::<dyn IspEngine>(data, vtable) }
        }),
    });
}

/// Registers the rectifier as an `IspEngine` in the engine registry.
pub fn register_rectifier_engine() {
    static ONCE: Once = Once::new();
    ONCE.call_once(|| {
        let host = EngineHost {
            abi_revision: ENGINE_ABI_REVISION,
            register: register_engine_factory,
            log: discard_log as LogRecord,
        };
        // SAFETY: the host table outlives the call and the rlib stays linked
        // into the test binary for the process lifetime.
        let rc = unsafe { cam_rectifier::softisp_rectifier_register(&host) };
        assert_eq!(rc, 0, "rectifier engine registration failed");
    });
}
