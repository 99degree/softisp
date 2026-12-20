//! In-file tests for the MNN engine. Split out of `mnnengine/mod.rs`.

use super::*;

/// Whether a Vulkan device is available to run the MNN graph on.
fn gpu_available() -> bool {
    crate::gpu_probe::vulkan_available()
}

#[test]
fn test_mnn_backend_id() {
    assert_eq!(MnnBackend::Vulkan.id(), "mnn_vulkan");
}

#[test]
fn test_mnn_backend_priority() {
    assert_eq!(MnnBackend::Vulkan.priority(), 99);
}

#[test]
fn output_home_keeps_pixels_where_mnn_wrote_them() {
    // An unusable AHB binding still leaves the frame in the caller's
    // buffer; reporting it as AHB-resident is what blacked out the preview.
    assert_eq!(output_home(true, true), OutputHome::Ahb);
    assert_eq!(output_home(false, true), OutputHome::CallerBuffer);
    assert_eq!(output_home(false, false), OutputHome::PoolBuffer);
}

#[test]
fn display_gamma_is_a_neutral_encode() {
    // The packed display shader computes `pow(v, 1/gamma)`. Tone owns the
    // transfer curve, so this must be an identity — and it must never be
    // left at the session's zero, which turns the exponent into 1e6 and
    // packs opaque black words over a healthy frame.
    for v in [0.0f32, 0.02, 0.25, 0.5, 0.9, 1.0] {
        let encoded = v.powf(1.0 / MnnEngine::DISPLAY_GAMMA);
        assert!((encoded - v).abs() < 1e-6, "display encode is not neutral");
    }
}

#[test]
fn test_mnn_engine_new() {
    let engine = MnnEngine::new(MnnBackend::Vulkan);
    assert_eq!(engine.backend_name(), "mnn_vulkan");
}

#[test]
fn test_mnn_engine_with_pool_size() {
    let engine = MnnEngine::with_pool_size(MnnBackend::Vulkan, 4);
    assert_eq!(engine.backend_name(), "mnn_vulkan");
}

#[test]
fn test_preserve_input_type() {
    let mut engine = MnnEngine::new(MnnBackend::Vulkan);
    assert!(!engine.preserve_input_type());
    engine.set_preserve_input_type(true);
    assert!(engine.preserve_input_type());
}

#[test]
fn test_query_optimal_workgroup() {
    if !gpu_available() {
        return;
    }
    let (wx, wy) = MnnEngine::query_optimal_workgroup();
    assert!(wx > 0 && wy > 0);
}

// The narrowing math is single-sourced in cam-engine-common (the engine
// wrapper was removed once the staged output narrowed straight into a
// mapping); these pin the shared core through cam-isp's dependency edge.
#[test]
fn test_f32_to_u8_narrows_display_output() {
    // The graph hands back f32 [0,255] for the u8 display formats; the
    // engine must narrow it to one byte per element, not reinterpret it.
    let floats: [f32; 4] = [0.0, 127.5, 255.0, 12.25];
    let raw: Vec<u8> = floats.iter().flat_map(|v| v.to_le_bytes()).collect();
    assert_eq!(
        cam_engine_common::display::f32_to_u8(&raw),
        vec![0u8, 127, 255, 12]
    );
}

#[test]
fn test_f32_to_u8_clamps_out_of_range() {
    // Vulkan FP16 kernels can overshoot on saturated pixels; negatives
    // must clamp to 0 rather than wrap to ~255 on the cast.
    let floats: [f32; 3] = [-8.0, 256.0, 300.5];
    let raw: Vec<u8> = floats.iter().flat_map(|v| v.to_le_bytes()).collect();
    assert_eq!(
        cam_engine_common::display::f32_to_u8(&raw),
        vec![0u8, 255, 255]
    );
}

#[test]
fn test_f32_to_u8_empty() {
    assert!(cam_engine_common::display::f32_to_u8(&[]).is_empty());
}

#[test]
fn test_share_controller_between_engines() {
    let shared = Arc::new(Mutex::new(IspController::new()));
    let mut a = MnnEngine::new(MnnBackend::Vulkan);
    let mut b = MnnEngine::new(MnnBackend::Vulkan);
    a.share_controller(&shared);
    b.share_controller(&shared);

    assert!(Arc::ptr_eq(&a.controller, &shared));
    assert!(Arc::ptr_eq(&b.controller, &shared));
    assert!(Arc::ptr_eq(&a.controller_handle(), &b.controller_handle()));
}

#[test]
fn test_stats_enabled_toggle() {
    let engine = MnnEngine::new(MnnBackend::Vulkan);
    assert!(engine.stats_enabled());
    engine.set_stats_enabled(false);
    assert!(!engine.stats_enabled());
    engine.set_stats_enabled(true);
    assert!(engine.stats_enabled());
}

#[test]
fn test_derive_output_layout_packed_u32() {
    let layout =
        MnnEngine::derive_output_layout(&[1, 1, 60, 80], 5, OutputFormat::PackedRgb, false, 80, 60);
    assert_eq!((layout.out_h, layout.out_w), (60, 80));
    assert_eq!((layout.graph_channels, layout.pixels), (1, 4800));
    assert!(layout.packed_u32);
    assert!(layout.packed_display);
    assert!(!layout.channel_mismatch);
}

#[test]
fn test_derive_output_layout_packed_u8_tail() {
    let layout = MnnEngine::derive_output_layout(&[1, 1, 4, 8], 4, OutputFormat::Bgra, true, 8, 4);
    assert_eq!(layout.graph_channels, 1);
    assert!(!layout.packed_u32);
    assert!(layout.packed_display);
    assert!(!layout.channel_mismatch);
    assert_eq!(layout.graph_elem, 4);
}

#[test]
fn test_derive_output_layout_raw_float_and_fallback() {
    let raw =
        MnnEngine::derive_output_layout(&[1, 3, 4, 8], 4, OutputFormat::FloatRgb, false, 8, 4);
    assert_eq!(raw.graph_channels, 3);
    assert!(raw.is_raw_output);
    assert!(!raw.packed_display);
    assert!(!raw.channel_mismatch);

    let fallback = MnnEngine::derive_output_layout(&[], 4, OutputFormat::Float16Rgb, false, 8, 4);
    assert_eq!((fallback.out_h, fallback.out_w), (4, 8));
    assert_eq!(fallback.graph_elem, 2);
    assert!(!fallback.channel_mismatch);
}

#[test]
fn lsc_strength_bucket_collapses_sub_threshold_to_flat() {
    // `write_vignetting_gain` (and the Burn path) emit a flat 1.0 map for any
    // strength <= 0.001, so all of those must share bucket 0 — otherwise the
    // EMA jittering around the threshold would rebuild the map every frame.
    for s in [0.0f32, 0.0005, 0.001] {
        assert_eq!(MnnEngine::lsc_strength_bucket(s), 0, "strength {s}");
    }
    // Just above the threshold the first real bucket appears.
    assert_eq!(MnnEngine::lsc_strength_bucket(0.0011), 1);
}

#[test]
fn lsc_strength_bucket_quantizes_at_512_steps() {
    // 0.5 and 0.5009 land in the same bucket: their map difference is far
    // below one quantisation step, so no refresh may happen between them.
    let b_half = MnnEngine::lsc_strength_bucket(0.5);
    assert_eq!(b_half, 256);
    assert_eq!(MnnEngine::lsc_strength_bucket(0.5009), b_half);
    // Crossing the step boundary (0.501 * 512 = 256.5 -> 257) must trigger a
    // refresh: the stored bucket differs.
    assert_eq!(MnnEngine::lsc_strength_bucket(0.501), 257);
    assert_eq!(MnnEngine::lsc_strength_bucket(1.0), 512);
    // Monotonic across the controller's clamped [0, 1] range.
    let mut prev = MnnEngine::lsc_strength_bucket(0.0);
    let mut s = 0.0f32;
    while s <= 1.0 {
        let b = MnnEngine::lsc_strength_bucket(s);
        assert!(b >= prev, "bucket went backwards at {s}");
        prev = b;
        s += 0.001;
    }
}

#[test]
fn lsc_refresh_state_updates_the_stored_bucket_on_rebuild() {
    // Mirrors prepare()'s per-session decision: the stored map is
    // session handle -> applied bucket. A frame refreshes only when the
    // controller's bucket differs from the stored one, and a rebuild records
    // the new bucket so the next frame at the same bucket costs nothing
    // beyond the scalar compare.
    let mut applied: HashMap<usize, u32> = HashMap::new();
    let sess = 0x5eed_usize;

    // First frame for this session: nothing stored -> refresh needed.
    let bucket = MnnEngine::lsc_strength_bucket(0.30);
    assert_ne!(applied.get(&sess).copied(), Some(bucket));
    applied.insert(sess, bucket);

    // Steady EMA inside the same bucket: no refresh, stored bucket unchanged.
    assert_eq!(applied.get(&sess).copied(), Some(bucket));
    assert_eq!(MnnEngine::lsc_strength_bucket(0.3009), bucket);
    assert_eq!(applied.get(&sess).copied(), Some(bucket));

    // EMA crosses the bucket: refresh and update the stored bucket.
    let next = MnnEngine::lsc_strength_bucket(0.31);
    assert_ne!(next, bucket);
    assert_ne!(applied.get(&sess).copied(), Some(next));
    applied.insert(sess, next);
    assert_eq!(applied.get(&sess).copied(), Some(next));

    // A different session keeps its own state (pool slots are independent).
    assert_eq!(applied.get(&(sess + 1)).copied(), None);
}

/// The io path reaches the staged engine before any device work: an unbuilt
/// engine must fail honestly (`Config`), proving `process_with_io` is wired
/// into `MnnEngine::process` and the Host fold/mmap run ahead of inference.
/// No GPU and no MNN inference at runtime — `prepare()` checks `initialized`
/// before it touches the pool/interpreter; the test binary still needs the
/// `mnn` feature to link (compilable locally against `~/MNN` since
/// 2026-12-20; CI `rust-test-mnn` remains the runtime gate). The full
/// device-side round trip (MNN writes the frame, the engine pwrites it into
/// the caller's memfd) stays device-gated: it needs the MNN libs + a Vulkan
/// device.
#[test]
#[cfg(any(target_os = "linux", target_os = "android"))]
fn process_with_io_unbuilt_engine_fails_before_inference() {
    use cam_types::isp_io::{IoLayout, IspIoBuffer};

    let engine = MnnEngine::new(MnnBackend::Vulkan);
    let data = vec![0u8; 8 * 8 * 2];
    let params = ProcessParams::new(8, 8, &data);
    let io_data: Vec<u8> = (0..128u32).map(|i| (i * 7 % 251) as u8).collect();
    let input_buffer = IspIoBuffer::memfd(&io_data, IoLayout::default()).expect("input memfd");
    let input_fd = input_buffer.fd;
    let io = IspIo {
        input: Some(input_buffer),
        output: None,
    };

    let error = engine
        .process_with_io(&params, &io)
        .expect_err("an unbuilt engine must not claim a frame");
    assert!(
        matches!(error, cam_isp::error::IspError::Config(_)),
        "got {error:?}"
    );
    // SAFETY: the test owns the fd.
    unsafe { libc::close(input_fd) };
}
