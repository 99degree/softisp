//! LITE-profile ONNX→MNN conversion smoke test.
//!
//! Moved from cam-isp's `test_profile_onnx.rs` in C3 (backend extraction):
//! the conversion API lives in `cam-mnn` now, and the test was dead there
//! (item-gated on the removed `mnn` feature). Device-oriented — it writes to
//! `/data/local/tmp` per the pre-cut run convention — so it stays `#[ignore]`d.

use cam_isp::pipeline::{GraphComposer, IspBlock};
use cam_isp::profile::PipelineProfile;

/// Helper: build the wired blocks for a profile at the test's tiny geometry.
fn wired_blocks(profile: PipelineProfile) -> Vec<Box<dyn IspBlock>> {
    profile.build_blocks(8, 2, 0)
}

/// Helper: compose wired blocks into an ONNX model.
fn compose_wired(blocks: &[Box<dyn IspBlock>]) -> Vec<u8> {
    let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
    GraphComposer::compose_from_vec(&refs, &[], 16).unwrap()
}

#[test]
#[ignore] // requires MNNConvert binary and MNN libraries on device
fn test_lite_profile_mnn_conversion() {
    let blocks = wired_blocks(PipelineProfile::LITE);
    let model = compose_wired(&blocks);
    std::fs::write("/data/local/tmp/test_lite_mnn.onnx", &model).unwrap();

    use cam_mnn::converter::{convert_onnx_to_mnn, MnnConvertOptions};
    let opts = MnnConvertOptions::default();
    let result = convert_onnx_to_mnn(
        "/data/local/tmp/test_lite_mnn.onnx",
        "/data/local/tmp/test_lite_mnn.mnn",
        Some(&opts),
    );
    assert!(result.is_ok(), "MNN conversion failed: {:?}", result.err());
}
