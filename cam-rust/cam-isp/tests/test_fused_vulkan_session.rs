#![cfg(feature = "mnn")]
//! Focused pipeline test for the FUSED/fp32 Vulkan path.
//!
//! The app builds this exact graph before `SessionPool::new`. This test keeps
//! graph construction and input discovery in the parent process, then runs the
//! Vulkan session plus a full dummy-AHB frame in a child so a native death
//! inside MNN is reported as a test failure instead of killing the harness. A
//! passing child shows the model can allocate a session and process a frame;
//! a failure with the diag tail stopped after `calling createSession with
//! runtime` means the death is still inside MNN's runtime-backed
//! `createSession`.
//!
//! Run the non-Vulkan part:
//!   cargo test -p cam-isp --test test_fused_vulkan_session --features mnn \
//!     fused_model_inputs_are_discovered_without_a_session -- --nocapture
//!
//! Run the Vulkan pipeline test:
//!   LD_LIBRARY_PATH=$PWD/cam-rust/lib/arm64-v8a \
//!     cargo test -p cam-isp --test test_fused_vulkan_session --features mnn \
//!     -- --ignored --nocapture --test-threads=1 fused_fp32_vulkan_pipeline

use std::ffi::{c_void, CStr};
use std::os::unix::process::ExitStatusExt;
use std::process::{Command, ExitStatus};

use cam_isp::engine::{IspEngine, OutputFormat, ProcessParams};
use cam_isp::mnn_converter::convert_onnx_buffer;
use cam_isp::mnn_sys::MnnInterpreterSafe;
use cam_isp::mnnengine::{chain_has_fused_op, MnnBackend, MnnEngine};
use cam_isp::pipeline::{GraphComposer, IspBlock};
use cam_isp::profile::PipelineProfile;
use cam_types::{AhbBinding, AhbFenceTokens};

const CHILD_ENV: &str = "SOFTISP_FUSED_SESSION_CHILD";
const CHILD_TEST: &str = "fused_fp32_vulkan_pipeline_child";
const DIAG_PATH: &str = "/sdcard/download/mnn-create-diag.log";

/// Mirror of `anw::app::post_ccm_downscale`. The app only inserts the tail
/// downscale when the post-demosaic RGB frame exceeds `TAIL_MAX_EDGE`; a
/// 2592x1940 sensor is 1296x970 RGB and therefore downscales to `(0, 0)`.
/// Setting a non-zero target here would insert a Resize the app never builds
/// and make the session test exercise a different graph.
fn app_post_ccm_downscale(w: u32, h: u32) -> (u32, u32) {
    const TAIL_MAX_EDGE: u32 = 1920;
    if w.max(h) <= TAIL_MAX_EDGE {
        return (0, 0);
    }
    let gcd = {
        let (mut a, mut b) = (w, h);
        while b != 0 {
            let t = b;
            b = a % b;
            a = t;
        }
        a
    };
    let mut best = 0;
    for k in 1..=gcd {
        if gcd % k == 0 && w.max(h) / k <= TAIL_MAX_EDGE {
            best = k;
            break;
        }
    }
    if best <= 1 {
        return (0, 0);
    }
    ((w / best).max(2), (h / best).max(2))
}

fn fused_graph() -> (Box<dyn IspBlock>, Vec<Box<dyn IspBlock>>) {
    let mut profile = PipelineProfile::FUSED;
    profile.output_format = OutputFormat::PackedRgb;
    // Camera2 reports 270 degrees on the device that reproduces the death.
    profile.rotate_mode = 3;
    // Match the app's tail geometry for this sensor (no downscale at 1296x970).
    profile.post_ccm_downscale = app_post_ccm_downscale(2592 / 2, 1940 / 2);

    let mut blocks = profile.build_blocks(2592, 1940, 2);
    assert!(!blocks.is_empty(), "FUSED profile produced no blocks");
    let head = blocks.remove(0);
    let aux = profile.build_aux_blocks(1940, 2592);
    blocks.extend(aux);
    (head, blocks)
}

fn all_blocks() -> Vec<Box<dyn IspBlock>> {
    let (head, mut tail) = fused_graph();
    let mut all = vec![head];
    all.append(&mut tail);
    all
}

fn fused_mnn_bytes() -> Result<Vec<u8>, String> {
    let all = all_blocks();
    assert!(
        chain_has_fused_op(&all),
        "FUSED chain unexpectedly has no isp.* custom op"
    );
    let refs: Vec<&dyn IspBlock> = all.iter().map(|b| b.as_ref()).collect();
    let onnx = GraphComposer::compose_from_vec(&refs, &[], 21)
        .map_err(|e| format!("compose ONNX: {e}"))?;
    convert_onnx_buffer(&onnx)
}

fn build_fused_engine() -> Result<MnnEngine, String> {
    let (head, tail) = fused_graph();
    let mut engine = MnnEngine::with_pool_size(MnnBackend::Vulkan, 4);
    engine.set_fp16_storage(true);
    engine
        .build(head, tail, None, 21)
        .map_err(|e| format!("engine build: {e}"))?;
    Ok(engine)
}

/// Feed a dummy AHB binding through the full FUSED engine path. The null
/// pointer is intentionally not dereferenced: import must fail safely and the
/// engine must fall back to host upload while still producing pixels.
fn run_dummy_ahb_frame(engine: &MnnEngine) -> Result<(), String> {
    let w = 2592u32;
    let h = 1940u32;
    let mut buf = vec![0u8; (w as usize) * (h as usize) * 2];
    for (i, chunk) in buf.as_chunks_mut::<2>().0.iter_mut().enumerate() {
        let value = (i & 0xff) as u8;
        chunk[0] = value;
        chunk[1] = 0;
    }

    let dummy_ahb = AhbBinding::new(
        std::ptr::null_mut::<c_void>(),
        buf.len(),
        AhbFenceTokens::new(-1, -1, 1),
    );
    let mut params = ProcessParams::new(w, h, &buf);
    params.sensor_max = 1023.0;
    params.target_width = w;
    params.target_height = h;
    params.bayer_pattern = 2;
    params.blc_values = Some([64.0; 4]);
    params.output_format = OutputFormat::PackedRgb;
    params.input_ahb = Some(dummy_ahb);

    let prepared = engine
        .prepare(&params)
        .map_err(|e| format!("prepare: {e}"))?;
    assert_eq!(
        prepared.prepare_params().input_generation,
        1,
        "dummy AHB generation was not carried into prepared params"
    );

    let (frame, pending) = engine
        .run_prepared(prepared, &params)
        .map_err(|e| format!("run_prepared: {e}"))?;
    assert!(
        !frame.data.is_empty(),
        "FUSED pipeline produced no pixels with dummy AHB input"
    );
    // A non-zero length is not enough: the RGB channels must carry signal.
    // Alpha is excluded on purpose — an all-black frame still has opaque
    // alpha, which is exactly how the device preview hid this defect.
    let (rgb_max, rgb_min, rgb_mean) = frame
        .data
        .as_chunks::<4>()
        .0
        .iter()
        .flat_map(|px| [px[0], px[1], px[2]])
        .fold((0u8, u8::MAX, 0u64), |(mx, mn, sum), v| {
            (mx.max(v), mn.min(v), sum + v as u64)
        });
    let rgb_mean = rgb_mean as f64 / (frame.data.len() / 4 * 3).max(1) as f64;
    println!("FUSED RGB: min={rgb_min} max={rgb_max} mean={rgb_mean:.1}");
    assert!(rgb_max > 0, "FUSED pipeline produced a black RGB frame");
    // An all-white frame is `pow(x, 0)`: the display gamma tensor never
    // reached the shader, so it took the reciprocal of its zero default.
    assert!(
        rgb_min < 250 || rgb_mean < 250.0,
        "FUSED pipeline produced a white RGB frame (min={rgb_min} max={rgb_max} mean={rgb_mean:.1})"
    );
    let finished = engine.finish(pending);
    assert!(finished.total_duration_ns > 0);

    // Later unusable AHBs must not trigger another release/acquire cycle:
    // the engine fails over once to host upload and keeps processing. A long
    // series also approximates the camera frame churn that used to stall the
    // app after a few hundred frames.
    for generation in 2..=32 {
        let mut next = ProcessParams::new(w, h, &buf);
        next.sensor_max = 1023.0;
        next.target_width = w;
        next.target_height = h;
        next.bayer_pattern = 2;
        next.blc_values = Some([64.0; 4]);
        next.output_format = OutputFormat::PackedRgb;
        next.input_ahb = Some(AhbBinding::new(
            std::ptr::null_mut::<c_void>(),
            buf.len(),
            AhbFenceTokens::new(-1, -1, generation),
        ));
        let next_prepared = engine
            .prepare(&next)
            .map_err(|e| format!("prepare AHB frame {generation}: {e}"))?;
        assert_eq!(next_prepared.prepare_params().input_generation, generation);
        let (next_frame, next_pending) = engine
            .run_prepared(next_prepared, &next)
            .map_err(|e| format!("run AHB frame {generation}: {e}"))?;
        assert!(
            !next_frame.data.is_empty(),
            "frame {generation} lost pixels"
        );
        let _ = engine.finish(next_pending);
    }

    let mut plain_params = ProcessParams::new(w, h, &buf);
    plain_params.sensor_max = 1023.0;
    plain_params.target_width = w;
    plain_params.target_height = h;
    plain_params.bayer_pattern = 2;
    plain_params.blc_values = Some([64.0; 4]);
    plain_params.output_format = OutputFormat::PackedRgb;
    engine
        .process(&plain_params)
        .map_err(|e| format!("plain frame after dummy AHB: {e}"))?;

    println!(
        "FUSED pipeline accepted dummy AHB: {} output bytes",
        frame.data.len()
    );
    Ok(())
}

/// Hold host pages before session creation to approximate the camera process's
/// resident set. Set `SOFTISP_FUSED_SESSION_PRESSURE_MB` on the parent test.
fn hold_pressure_mb() {
    let mb = std::env::var("SOFTISP_FUSED_SESSION_PRESSURE_MB")
        .ok()
        .and_then(|v| v.parse::<usize>().ok())
        .unwrap_or(0);
    if mb == 0 {
        return;
    }
    let mut keep = Vec::with_capacity(mb);
    for i in 0..mb {
        let mut page = vec![0u8; 1024 * 1024];
        page[0] = (i & 0xff) as u8;
        keep.push(page);
    }
    println!("holding {mb} MB before fused session creation");
    std::mem::forget(keep);
}

fn diag_snapshot() -> String {
    std::fs::read_to_string(DIAG_PATH).unwrap_or_default()
}

fn appended_diag(before: &str) -> String {
    let after = diag_snapshot();
    if after.len() >= before.len() && after.starts_with(before) {
        after[before.len()..].to_string()
    } else {
        after
    }
}

fn exit_detail(status: ExitStatus) -> String {
    match (status.code(), status.signal()) {
        (Some(code), _) => format!("exit code {code}"),
        (None, Some(signal)) => format!("signal {signal}"),
        (None, None) => "unknown termination".to_string(),
    }
}

#[test]
fn fused_model_inputs_are_discovered_without_a_session() {
    cam_isp::init();

    let mnn = fused_mnn_bytes().expect("FUSED ONNX→MNN conversion failed");
    let inputs = MnnInterpreterSafe::model_inputs_from_buffer_bytes(&mnn)
        .expect("read model inputs from MNN flatbuffer");
    assert!(!inputs.is_empty(), "MNN model declared no inputs");

    let frame = inputs.first().expect("frame input is always present");
    let name = CStr::from_bytes_until_nul(&frame.name)
        .unwrap_or_default()
        .to_string_lossy()
        .into_owned();
    assert_eq!(frame.ndim, 4, "{name}: expected a 4-D frame input");
    assert_eq!(frame.dims[0], 1, "{name}: expected batch 1");
    assert_eq!(frame.dims[1], 1, "{name}: expected one RAW plane");
    assert_eq!(frame.dims[2], 1940, "{name}: unexpected input height");
    assert_eq!(frame.dims[3], 1296, "{name}: unexpected input width");
    assert!(
        inputs.len() > 1,
        "FUSED chain should carry runtime-fed extra inputs"
    );

    println!(
        "FUSED MNN: {} bytes, {} inputs; frame={:?} {:?}",
        mnn.len(),
        inputs.len(),
        name,
        &frame.dims[..frame.ndim.max(0) as usize]
    );
}

#[test]
#[ignore = "requires staged Freedreno libs; runs the FUSED pipeline with dummy AHB in a child process"]
fn fused_fp32_vulkan_pipeline() {
    let before = diag_snapshot();
    let exe = std::env::current_exe().expect("current test executable");

    let status = Command::new(exe)
        .arg("--exact")
        .arg(CHILD_TEST)
        .arg("--ignored")
        .arg("--nocapture")
        .arg("--test-threads=1")
        .env(CHILD_ENV, "1")
        .status()
        .expect("spawn fused session child");

    let diag = appended_diag(&before);
    println!("child fused pipeline test: {}", exit_detail(status));
    if !diag.is_empty() {
        println!("--- appended mnn-create-diag.log tail ---\n{diag}");
    }

    assert!(
        status.success(),
        "FUSED fp32 Vulkan pipeline failed ({}). \
         If the diag tail stops after `calling createSession with runtime`, \
         the death is still inside MNN's runtime-backed createSession.",
        exit_detail(status)
    );
}

#[test]
#[ignore = "spawned only by fused_fp32_vulkan_pipeline"]
fn fused_fp32_vulkan_pipeline_child() {
    if std::env::var(CHILD_ENV).as_deref() != Ok("1") {
        return;
    }

    hold_pressure_mb();
    // `cam_isp::init()` installs no logger; the one-shot engine probes are
    // `info!`, so honour `RUST_LOG` when the caller asks for it.
    let _ = env_logger::Builder::from_env(env_logger::Env::default()).try_init();
    cam_isp::init();
    let engine = build_fused_engine().expect("build FUSED engine on Vulkan");
    run_dummy_ahb_frame(&engine).expect("FUSED pipeline with dummy AHB input");
    println!("fused Vulkan pipeline accepted dummy AHB input");
}
