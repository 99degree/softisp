use super::*;
use crate::blocks::DemosaicCcmBlock;
use crate::pipeline::GraphComposer;

// ── ZoneStatsBlock ──
#[test]
fn test_zone_kernels_exact() {
    // 1920×1080, 6×8 zones → divides evenly
    let b = ZoneStatsBlock::new(6, 8).with_concrete_dims(1080, 1920);
    assert_eq!(b.kernel_h(), 180, "1080/6 = 180");
    assert_eq!(b.kernel_w(), 240, "1920/8 = 240");
}

#[test]
fn test_zone_kernels_remainder() {
    // 1900×1088, 6×8 zones → non-divisible, tests ceil
    let b = ZoneStatsBlock::new(6, 8).with_concrete_dims(1088, 1900);
    assert_eq!(b.kernel_h(), 182, "ceil(1088/6) = ceil(181.3) = 182");
    assert_eq!(b.kernel_w(), 238, "ceil(1900/8) = ceil(237.5) = 238");
}

#[test]
fn test_zone_kernels_portrait() {
    // Portrait 1080×1920, 6×8 zones
    let b = ZoneStatsBlock::new(6, 8).with_concrete_dims(1920, 1080);
    assert_eq!(b.kernel_h(), 320, "ceil(1920/6) = 320");
    assert_eq!(b.kernel_w(), 135, "ceil(1080/8) = 135");
}

#[test]
fn test_zone_kernels_odd() {
    // Unusual 1001×1001, 4×4 zones
    let b = ZoneStatsBlock::new(4, 4).with_concrete_dims(1001, 1001);
    assert_eq!(b.kernel_h(), 251, "ceil(1001/4) = 251");
    assert_eq!(b.kernel_w(), 251, "ceil(1001/4) = 251");
}

#[test]
fn test_zone_stats_pipeline() {
    let mut blocks: Vec<Box<dyn IspBlock>> = vec![
        Box::new(crate::blocks::RawInputBlock::new().with_concrete_dims(48, 64)),
        Box::new(crate::blocks::NormalizeBlock::new()),
        Box::new(crate::blocks::CfaBlock::new().with_concrete_dims(48, 64)),
        Box::new(crate::blocks::BlcBlock::new()),
        Box::new(crate::blocks::BayerWbBlock::new()),
        Box::new(DemosaicCcmBlock::new(2).with_concrete_dims(24, 32)),
        Box::new(ZoneStatsBlock::new(2, 2).with_concrete_dims(24, 32)),
    ];
    GraphComposer::wire_blocks(&mut blocks);
    let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
    assert!(GraphComposer::compose_from_vec(&refs, &[], 16).is_ok());
}

// ── ChannelMeansBlock ──
#[test]
fn test_channel_means_nodes() {
    assert_eq!(ChannelMeansBlock::new().nodes().len(), 1);
}

/// Since opset 18 the reduction axes are inputs; a spec-following runtime
/// ignores an `axes` attribute and reduces over every axis instead.
#[test]
fn test_channel_means_reduce_axes_are_inputs() {
    let b = ChannelMeansBlock::new();
    let node = &b.nodes()[0];
    assert!(
        String::from_utf8_lossy(node).contains("ChannelMeansBlock/reduce_axes"),
        "ReduceMean must take the axes as an input"
    );
    assert!(
        String::from_utf8_lossy(&b.initializers().concat())
            .contains("ChannelMeansBlock/reduce_axes"),
        "the axes initializer must be emitted"
    );
}

// ── CalibrationBlock ──
/// The spatial and channel reductions each read their axes from an input
/// initializer, not from an `axes` attribute (opset 18).
#[test]
fn test_calibration_reduce_axes_are_inputs() {
    let b = CalibrationBlock::new();
    let nodes = String::from_utf8_lossy(&b.nodes().concat()).into_owned();
    assert_eq!(
        nodes.matches("CalibrationBlock/reduce_axes_hw").count(),
        4,
        "spatial ReduceMean/Min/Max (and their second Mean) take axes [2,3]"
    );
    assert_eq!(
        nodes.matches("CalibrationBlock/reduce_axes_c").count(),
        4,
        "the channel reductions take axes [1]"
    );
    let inits = String::from_utf8_lossy(&b.initializers().concat()).into_owned();
    assert!(inits.contains("CalibrationBlock/reduce_axes_hw"));
    assert!(inits.contains("CalibrationBlock/reduce_axes_c"));
}

#[test]
fn test_channel_means_pipeline() {
    let mut blocks: Vec<Box<dyn IspBlock>> = vec![
        Box::new(crate::blocks::RawInputBlock::new().with_concrete_dims(48, 64)),
        Box::new(crate::blocks::NormalizeBlock::new()),
        Box::new(crate::blocks::CfaBlock::new().with_concrete_dims(48, 64)),
        Box::new(crate::blocks::BlcBlock::new()),
        Box::new(crate::blocks::DemosaicCcmBlock::new(2).with_concrete_dims(24, 32)),
        Box::new(ChannelMeansBlock::new()),
    ];
    GraphComposer::wire_blocks(&mut blocks);
    let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
    assert!(GraphComposer::compose_from_vec(&refs, &[], 16).is_ok());
}

// ── ToneStatsBlock ──
#[test]
fn test_tone_stats_nodes() {
    let nodes = ToneStatsBlock::new().nodes();
    assert_eq!(
        nodes.len(),
        14,
        "ToneStats: luma+mean+min+max+clip+cast+shadow+cast+px(size+cast+reshape)+concat=14"
    );
}

#[test]
fn test_tone_stats_pipeline() {
    let mut blocks: Vec<Box<dyn IspBlock>> = vec![
        Box::new(crate::blocks::RawInputBlock::new().with_concrete_dims(48, 64)),
        Box::new(crate::blocks::NormalizeBlock::new()),
        Box::new(crate::blocks::DemosaicCcmBlock::new(2).with_concrete_dims(24, 32)),
        Box::new(ToneStatsBlock::new()),
    ];
    GraphComposer::wire_blocks(&mut blocks);
    let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
    assert!(GraphComposer::compose_from_vec(&refs, &[], 16).is_ok());
}

// ── CoarseHistogramBlock ──
#[test]
fn test_histogram_nodes() {
    let b = CoarseHistogramBlock::new(8);
    // 1 (luma) + 2 (first+last bins) + 3*(n-2) (inner) + n (cast mask)
    // + n (reduce) + 1 (concat) = 5n - 2
    assert_eq!(b.nodes().len(), (5 * b.num_bins - 2) as usize);
}

#[test]
fn test_histogram_initializers() {
    let b = CoarseHistogramBlock::new(16);
    // luma_w + luma_b + (num_bins+1) edges
    assert_eq!(
        b.extra_input_defaults().len(),
        2 + (b.num_bins + 1) as usize
    );
}

#[test]
fn test_histogram_pipeline() {
    let mut blocks: Vec<Box<dyn IspBlock>> = vec![
        Box::new(crate::blocks::RawInputBlock::new().with_concrete_dims(8, 8)),
        Box::new(crate::blocks::NormalizeBlock::new()),
        Box::new(crate::blocks::DemosaicCcmBlock::new(2).with_concrete_dims(4, 4)),
        Box::new(CoarseHistogramBlock::new(4)),
    ];
    GraphComposer::wire_blocks(&mut blocks);
    let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
    assert!(GraphComposer::compose_from_vec(&refs, &[], 16).is_ok());
}
