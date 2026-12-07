//! Dump the FUSED-profile ONNX graph the shim app composes (1600x1200 RAW).
//!
//! Usage:
//!   cargo run -q -p cam-isp --example dump_fused_app_onnx [output.onnx]
//!
//! Defaults to `debug_fused_app.onnx` in the current directory.

use cam_isp::engine::OutputFormat;
use cam_isp::pipeline::{GraphComposer, IspBlock};
use cam_isp::profile::PipelineProfile;

fn main() {
    let path = std::env::args()
        .nth(1)
        .unwrap_or_else(|| "debug_fused_app.onnx".to_string());

    // Matches anw/src/app.rs for camera '20' (1600x1200, bayer 0) with the
    // shim's PackedRgb output and portrait rotation.
    let mut profile = PipelineProfile::FUSED;
    profile.output_format = OutputFormat::PackedRgb;
    profile.rotate_mode = 1;

    let mut blocks = profile.build_blocks(1600, 1200, 0);
    let head = blocks.remove(0);
    let aux = profile.build_aux_blocks(1200, 1600);
    blocks.extend(aux);

    let mut all: Vec<Box<dyn IspBlock>> = vec![head];
    all.extend(blocks);
    let refs: Vec<&dyn IspBlock> = all.iter().map(|b| b.as_ref()).collect();
    let onnx = GraphComposer::compose_from_vec(&refs, &[], 21).expect("compose");
    std::fs::write(&path, &onnx).expect("write");
    eprintln!("wrote {path} ({} bytes)", onnx.len());
}
