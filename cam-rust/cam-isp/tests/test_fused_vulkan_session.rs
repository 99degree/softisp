#![cfg(feature = "mnn")]
//! Focused isolation test for the FUSED/fp32 Vulkan session path.
//!
//! The app builds this exact graph before `SessionPool::new`. This test keeps
//! graph construction and input discovery in the parent process, then runs the
//! Vulkan session creation in a child so a native death inside MNN is reported
//! as a test failure instead of killing the test harness. A passing child shows
//! the model itself can allocate a session in a clean process; a failure with
//! the diag tail stopped after `calling createSession with runtime` means the
//! death is still inside MNN's runtime-backed `createSession`.
//!
//! Run the non-Vulkan part:
//!   cargo test -p cam-isp --test test_fused_vulkan_session --features mnn \
//!     fused_model_inputs_are_discovered_without_a_session -- --nocapture
//!
//! Run the Vulkan reproducer:
//!   LD_LIBRARY_PATH=$PWD/cam-rust/lib/arm64-v8a \
//!     cargo test -p cam-isp --test test_fused_vulkan_session --features mnn \
//!     -- --ignored --nocapture --test-threads=1 fused_fp32_vulkan_session_creation

use std::ffi::CStr;
use std::os::unix::process::ExitStatusExt;
use std::process::{Command, ExitStatus};

use cam_isp::engine::{IspEngine, OutputFormat};
use cam_isp::mnn_converter::convert_onnx_buffer;
use cam_isp::mnn_sys::MnnInterpreterSafe;
use cam_isp::mnnengine::{chain_has_fused_op, MnnBackend, MnnEngine};
use cam_isp::pipeline::{GraphComposer, IspBlock};
use cam_isp::profile::PipelineProfile;

const CHILD_ENV: &str = "SOFTISP_FUSED_SESSION_CHILD";
const CHILD_TEST: &str = "fused_fp32_vulkan_session_child";
const DIAG_PATH: &str = "/sdcard/download/mnn-create-diag.log";

fn fused_graph() -> (Box<dyn IspBlock>, Vec<Box<dyn IspBlock>>) {
    let mut profile = PipelineProfile::FUSED;
    profile.output_format = OutputFormat::PackedRgb;
    // Camera2 reports 270 degrees on the device that reproduces the death.
    profile.rotate_mode = 3;
    // The app halves the RGB tail after CCM; keep the graph byte-identical.
    profile.post_ccm_downscale = (1296, 970);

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

fn build_fused_engine() -> Result<(), String> {
    let (head, tail) = fused_graph();
    let mut engine = MnnEngine::with_pool_size(MnnBackend::Vulkan, 4);
    engine.set_fp16_storage(true);
    engine
        .build(head, tail, None, 21)
        .map_err(|e| format!("engine build: {e}"))?;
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
#[ignore = "requires staged Freedreno libs; runs isolated session creation in a child process"]
fn fused_fp32_vulkan_session_creation() {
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
    println!("child fused session test: {}", exit_detail(status));
    if !diag.is_empty() {
        println!("--- appended mnn-create-diag.log tail ---\n{diag}");
    }

    assert!(
        status.success(),
        "FUSED fp32 Vulkan session creation failed ({}). \
         If the diag tail stops after `calling createSession with runtime`, \
         the death is still inside MNN's runtime-backed createSession.",
        exit_detail(status)
    );
}

#[test]
#[ignore = "spawned only by fused_fp32_vulkan_session_creation"]
fn fused_fp32_vulkan_session_child() {
    if std::env::var(CHILD_ENV).as_deref() != Ok("1") {
        return;
    }

    hold_pressure_mb();
    cam_isp::init();
    build_fused_engine().expect("build FUSED engine on Vulkan");
    println!("fused Vulkan session created successfully");
}
