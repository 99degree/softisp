#![cfg(target_os = "android")]
//! App-shaped FUSED Vulkan pipeline test with real camera-style AHBs.
//!
//! `test_fused_vulkan_session.rs` proves the fused graph, fp32 Vulkan session
//! and dummy-AHB fallback path in a clean process. The app does one more thing
//! the dummy test cannot: it keeps a live image-reader AHB set while MNN
//! creates the session. This test allocates real `AHardwareBuffer`s with the
//! camera's RAW16 usage, holds them across session creation, binds one as
//! `ProcessParams::input_ahb`, and runs a full frame in a child process so a
//! native death inside MNN is reported as a normal test failure.
//!
//! Termux's `libandroid.so` stub does not export `AHardwareBuffer_*`, so the
//! test needs the platform copy at link time:
//!
//! ```bash
//! RUSTFLAGS="-L native=/system/lib64" \
//! LD_LIBRARY_PATH="$PWD/.tmp/freedreno-test-libs:$PWD/cam-rust/lib/arm64-v8a" \
//!   cargo test -p cam-mnn --test test_fused_vulkan_real_ahb \
//!   -- --ignored --nocapture --test-threads=1 fused_vulkan_real_ahb_pipeline
//! ```
//!
//! `SOFTISP_REAL_AHB_COUNT` controls how many reader slots are held (default
//! 8); `SOFTISP_REAL_AHB_PRESSURE_MB` optionally holds host pages as well.

use std::ffi::{c_int, c_uint, c_void};
use std::os::fd::{AsRawFd, FromRawFd, OwnedFd};
use std::os::unix::process::ExitStatusExt;
use std::process::{Command, ExitStatus};
use std::ptr::null_mut;

use cam_isp::engine::{IspEngine, OutputFormat, ProcessParams};
use cam_isp::pipeline::IspBlock;
use cam_isp::profile::PipelineProfile;
use cam_mnn::engine::{MnnBackend, MnnEngine};
use cam_types::{AhbBinding, AhbFenceTokens};

const CHILD_ENV: &str = "SOFTISP_REAL_AHB_CHILD";
const CHILD_TEST: &str = "fused_vulkan_real_ahb_pipeline_child";
const DIAG_PATH: &str = "/sdcard/download/mnn-create-diag.log";

const W: u32 = 2592;
const H: u32 = 1940;
const FORMAT_RAW16: c_uint = 0x20;
const USAGE_CPU_RW: u64 = 3 | (3 << 4);
const USAGE_GPU_SAMPLED_IMAGE: u64 = 1 << 8;

#[repr(C)]
#[derive(Default)]
struct AhbDesc {
    width: u32,
    height: u32,
    layers: u32,
    format: u32,
    usage: u64,
    stride: u32,
    rfu0: u32,
    rfu1: u64,
}

// Resolve the AHardwareBuffer entry points at RUNTIME from the device's real
// libandroid.so: the NDK stub for the default API level (24) predates
// AHardwareBuffer (API 26), so `#[link(name = "android")]` cannot resolve
// `AHardwareBuffer_lock`/`_unlock` here, and on non-Android hosts the library
// does not exist at all. These wrappers keep the call sites unchanged; on a
// device (where these ignored probes run — they need MNN Vulkan anyway) every
// symbol resolves.
static ANDROID_LIB: std::sync::OnceLock<usize> = std::sync::OnceLock::new();

fn android_lib() -> *mut c_void {
    /* usize storage: raw pointers are not Send+Sync, and a static needs it. */
    let addr = *ANDROID_LIB.get_or_init(|| android_lib_raw());
    addr as *mut c_void
}

fn android_lib_raw() -> usize {
    let name = std::ffi::CString::new("libandroid.so").expect("static name");
    (unsafe { libc::dlopen(name.as_ptr(), libc::RTLD_LAZY) }) as usize
}

fn ahb_sym(name: &str) -> *mut c_void {
    let lib = android_lib();
    assert!(
        !lib.is_null(),
        "dlopen(libandroid.so) failed — these tests need an Android device"
    );
    let cname = std::ffi::CString::new(name).expect("static name");
    let sym = unsafe { libc::dlsym(lib, cname.as_ptr()) };
    assert!(!sym.is_null(), "libandroid.so does not export {name}");
    sym
}

#[allow(non_snake_case)]
unsafe fn AHardwareBuffer_allocate(desc: *const AhbDesc, out: *mut *mut c_void) -> c_int {
    type F = unsafe extern "C" fn(*const AhbDesc, *mut *mut c_void) -> c_int;
    unsafe { std::mem::transmute::<*mut c_void, F>(ahb_sym("AHardwareBuffer_allocate"))(desc, out) }
}

#[allow(non_snake_case)]
unsafe fn AHardwareBuffer_release(buffer: *mut c_void) {
    type F = unsafe extern "C" fn(*mut c_void);
    unsafe { std::mem::transmute::<*mut c_void, F>(ahb_sym("AHardwareBuffer_release"))(buffer) }
}

#[allow(non_snake_case)]
unsafe fn AHardwareBuffer_lock(
    buffer: *mut c_void,
    usage: u64,
    fence: i32,
    rect: *const c_void,
    out: *mut *mut c_void,
) -> c_int {
    type F = unsafe extern "C" fn(*mut c_void, u64, i32, *const c_void, *mut *mut c_void) -> c_int;
    unsafe {
        std::mem::transmute::<*mut c_void, F>(ahb_sym("AHardwareBuffer_lock"))(
            buffer, usage, fence, rect, out,
        )
    }
}

#[allow(non_snake_case)]
unsafe fn AHardwareBuffer_unlock(buffer: *mut c_void, fence: *mut i32) -> c_int {
    type F = unsafe extern "C" fn(*mut c_void, *mut i32) -> c_int;
    unsafe {
        std::mem::transmute::<*mut c_void, F>(ahb_sym("AHardwareBuffer_unlock"))(buffer, fence)
    }
}

struct RealAhb(*mut c_void);

impl RealAhb {
    fn allocate_camera_raw16() -> Self {
        let mut ptr = null_mut();
        let rc = unsafe {
            AHardwareBuffer_allocate(
                &AhbDesc {
                    width: W,
                    height: H,
                    layers: 1,
                    format: FORMAT_RAW16,
                    usage: USAGE_CPU_RW | USAGE_GPU_SAMPLED_IMAGE,
                    ..Default::default()
                },
                &mut ptr,
            )
        };
        assert_eq!(rc, 0, "camera RAW16 AHB allocation failed");
        assert!(!ptr.is_null());
        Self(ptr)
    }

    /// Fill the AHB through its CPU mapping and return the release fence.
    fn fill(&self) -> Option<OwnedFd> {
        let mut map = null_mut();
        let rc = unsafe { AHardwareBuffer_lock(self.0, USAGE_CPU_RW, -1, null_mut(), &mut map) };
        assert_eq!(rc, 0, "locking camera RAW16 AHB failed");
        // SAFETY: one packed INT32 word holds two 16-bit RAW samples.
        let words = unsafe {
            std::slice::from_raw_parts_mut(map.cast::<u32>(), (W as usize) * (H as usize) / 2)
        };
        for (i, word) in words.iter_mut().enumerate() {
            *word = ((i & 0xff) as u32) << 16 | ((i >> 8) & 0xff) as u32;
        }
        let mut fence = -1;
        let rc = unsafe { AHardwareBuffer_unlock(self.0, &mut fence) };
        assert_eq!(rc, 0, "unlocking camera RAW16 AHB failed");
        if fence >= 0 {
            // SAFETY: `AHardwareBuffer_unlock` hands ownership of a new fence.
            Some(unsafe { OwnedFd::from_raw_fd(fence) })
        } else {
            None
        }
    }
}

impl Drop for RealAhb {
    fn drop(&mut self) {
        if !self.0.is_null() {
            unsafe { AHardwareBuffer_release(self.0) };
        }
    }
}

fn fused_graph() -> (Box<dyn IspBlock>, Vec<Box<dyn IspBlock>>) {
    let mut profile = PipelineProfile::FUSED;
    profile.output_format = OutputFormat::PackedRgb;
    profile.rotate_mode = 3;
    // The app leaves the tail at full size for a 2592x1940 sensor (the
    // post-demosaic 1296x970 frame already fits under its 1920 edge cap).
    profile.post_ccm_downscale = (0, 0);

    let mut blocks = profile.build_blocks(W, H, 2);
    assert!(!blocks.is_empty(), "FUSED profile produced no blocks");
    let head = blocks.remove(0);
    let aux = profile.build_aux_blocks(H as i64, W as i64);
    blocks.extend(aux);
    (head, blocks)
}

fn build_fused_engine() -> MnnEngine {
    let (head, tail) = fused_graph();
    let mut engine = MnnEngine::with_pool_size(MnnBackend::Vulkan, 4);
    engine.set_fp16_storage(true);
    engine
        .build(head, tail, None, 21)
        .expect("build FUSED engine on Vulkan");
    engine
}

fn env_usize(name: &str, default: usize) -> usize {
    std::env::var(name)
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(default)
}

fn hold_host_pages() {
    let mb = env_usize("SOFTISP_REAL_AHB_PRESSURE_MB", 0);
    if mb == 0 {
        return;
    }
    let mut keep = Vec::with_capacity(mb);
    for i in 0..mb {
        let mut page = vec![0u8; 1024 * 1024];
        page[0] = (i & 0xff) as u8;
        keep.push(page);
    }
    println!("holding {mb} MB of host pages");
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
#[ignore = "requires staged Freedreno libs and system libandroid at link time"]
fn fused_vulkan_real_ahb_pipeline() {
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
        .expect("spawn real-AHB fused pipeline child");

    let diag = appended_diag(&before);
    println!("child real-AHB fused pipeline: {}", exit_detail(status));
    if !diag.is_empty() {
        println!("--- appended mnn-create-diag.log tail ---\n{diag}");
    }
    assert!(
        status.success(),
        "FUSED Vulkan pipeline with real camera AHBs failed ({}). \
         If the diag tail stops after `calling createSession with runtime`, \
         the death is inside MNN's runtime-backed createSession.",
        exit_detail(status)
    );
}

#[test]
#[ignore = "spawned only by fused_vulkan_real_ahb_pipeline"]
fn fused_vulkan_real_ahb_pipeline_child() {
    if std::env::var(CHILD_ENV).as_deref() != Ok("1") {
        return;
    }

    hold_host_pages();
    cam_isp::init();

    // Keep a live image-reader set exactly like the app does before `build`.
    let count = env_usize("SOFTISP_REAL_AHB_COUNT", 8);
    let mut reader = Vec::with_capacity(count);
    for _ in 0..count {
        reader.push(RealAhb::allocate_camera_raw16());
    }
    let release_fence = reader[0].fill();
    println!("holding {} camera RAW16 AHBs", reader.len());

    // The app builds two engines back to back for ping-pong. Keep both alive
    // while the AHB set is held so the test matches that allocation pattern.
    let engine = build_fused_engine();
    let engine_b = build_fused_engine();

    let len = (W as usize) * (H as usize) * 2;
    let mut buf = vec![0u8; len];
    for (i, chunk) in buf.as_chunks_mut::<2>().0.iter_mut().enumerate() {
        chunk[0] = (i & 0xff) as u8;
        chunk[1] = ((i >> 8) & 0xff) as u8;
    }
    let fences = AhbFenceTokens::new(release_fence.as_ref().map_or(-1, |f| f.as_raw_fd()), -1, 1);
    let mut params = ProcessParams::new(W, H, &buf);
    params.sensor_max = 1023.0;
    params.target_width = W;
    params.target_height = H;
    params.bayer_pattern = 2;
    params.blc_values = Some([64.0; 4]);
    params.output_format = OutputFormat::PackedRgb;
    params.input_ahb = Some(AhbBinding::new(reader[0].0, len, fences));

    let prepared = engine
        .prepare(&params)
        .expect("prepare FUSED frame with real AHB");
    assert_eq!(prepared.prepare_params().input_generation, 1);
    let (frame, pending) = engine
        .run_prepared(prepared, &params)
        .expect("run FUSED frame with real AHB");
    assert!(!frame.data.is_empty(), "FUSED pipeline produced no pixels");
    let finished = engine.finish(pending);
    assert!(finished.total_duration_ns > 0);

    let mut plain = ProcessParams::new(W, H, &buf);
    plain.sensor_max = 1023.0;
    plain.target_width = W;
    plain.target_height = H;
    plain.bayer_pattern = 2;
    plain.blc_values = Some([64.0; 4]);
    plain.output_format = OutputFormat::PackedRgb;
    engine
        .process(&plain)
        .expect("healthy frame after real AHB");
    engine_b
        .process(&plain)
        .expect("healthy second-engine frame after real AHB");

    println!(
        "FUSED pipeline accepted real AHB: {} output bytes",
        frame.data.len()
    );
}
