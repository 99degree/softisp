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

#[test]
fn test_f32_to_u8_narrows_display_output() {
    // The graph hands back f32 [0,255] for the u8 display formats; the
    // engine must narrow it to one byte per element, not reinterpret it.
    let floats: [f32; 4] = [0.0, 127.5, 255.0, 12.25];
    let raw: Vec<u8> = floats.iter().flat_map(|v| v.to_le_bytes()).collect();
    assert_eq!(MnnEngine::f32_to_u8(&raw), vec![0u8, 127, 255, 12]);
}

#[test]
fn test_f32_to_u8_clamps_out_of_range() {
    // Vulkan FP16 kernels can overshoot on saturated pixels; negatives
    // must clamp to 0 rather than wrap to ~255 on the cast.
    let floats: [f32; 3] = [-8.0, 256.0, 300.5];
    let raw: Vec<u8> = floats.iter().flat_map(|v| v.to_le_bytes()).collect();
    assert_eq!(MnnEngine::f32_to_u8(&raw), vec![0u8, 255, 255]);
}

#[test]
fn test_f32_to_u8_empty() {
    assert!(MnnEngine::f32_to_u8(&[]).is_empty());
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
