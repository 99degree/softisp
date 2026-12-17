//! Replicates the shim app's FUSED pipeline on the host and reports the
//! display output, to separate a parameter bug from an AHB-binding bug.
//!
//! Mirrors `anw/src/app.rs`: profile FUSED at the sensor geometry, PackedRgb,
//! rotate mode from a 90° sensor orientation, `normalizes_at_input =
//! !normalize_at_display`, one shared controller, stats enabled.
//!
//! Run:
//!   cargo test -p cam-isp --test probe_app_fused_display --features mnn \
//!     -- --nocapture --ignored

#![cfg(feature = "mnn")]

use std::sync::{Arc, Mutex};

use cam_isp::controller::IspController;
use cam_isp::engine::{IspEngine, OutputFormat, ProcessParams};
use cam_isp::mnnengine::{MnnBackend, MnnEngine};
use cam_isp::profile::PipelineProfile;

fn render(bayer: i32, sensor_max: f32) -> Result<Vec<u8>, String> {
    let (w, h) = (1600u32, 1200u32);
    let mut profile = PipelineProfile::FUSED;
    profile.output_format = OutputFormat::PackedRgb;
    profile.rotate_mode = 1; // sensor orientation 90
    profile.post_ccm_downscale = (0, 0);

    let mut blocks = profile.build_blocks(w, h, bayer);
    let head = blocks.remove(0);
    let aux = profile.build_aux_blocks(h as i64, w as i64);
    blocks.extend(aux);

    let controller = Arc::new(Mutex::new(IspController::new()));
    let mut engine = MnnEngine::new(MnnBackend::Vulkan);
    engine.set_normalizes_at_input(!profile.normalize_at_display);
    engine.share_controller(&controller);
    engine.set_stats_enabled(true);
    engine
        .build(head, blocks, None, 21)
        .map_err(|e| e.to_string())?;

    // Real-ish RAW16: a gradient plus a little structure.
    let mut buf = vec![0u8; (w * h * 2) as usize];
    for (i, chunk) in buf.as_chunks_mut::<2>().0.iter_mut().enumerate() {
        let x = i % w as usize;
        let y = i / w as usize;
        let v = ((x * 1023 / w as usize) + (y * 255 / h as usize)).min(1023) as u16;
        chunk[0] = (v & 0xFF) as u8;
        chunk[1] = (v >> 8) as u8;
    }

    let mut params = ProcessParams::new(w, h, &buf);
    params.sensor_max = sensor_max;
    params.bayer_pattern = bayer;
    params.blc_values = Some([0.0; 4]);
    params.output_format = OutputFormat::PackedRgb;

    engine
        .process(&params)
        .map(|f| f.data.into_vec())
        .map_err(|e| e.to_string())
}

#[test]
#[ignore]
fn fused_display_is_not_black_with_app_defaults() {
    cam_isp::init();
    for bayer in 0..4 {
        match render(bayer, 1023.0) {
            Ok(data) => {
                let words = data.len() / 4;
                let mut nz = 0usize;
                let mut max = 0u32;
                for w in data.chunks_exact(4) {
                    let v = u32::from_le_bytes([w[0], w[1], w[2], w[3]]);
                    if v & 0x00FF_FFFF != 0 {
                        nz += 1;
                    }
                    max = max.max(v & 0x00FF_FFFF);
                }
                eprintln!(
                    "bayer={bayer}: {} bytes, {words} words, nonzero-RGB {nz}, max-RGB {max:#08x}, first {:02x?}",
                    data.len(),
                    &data[..8.min(data.len())]
                );
                assert!(
                    nz > words / 2,
                    "bayer={bayer}: {nz}/{words} words have RGB, the display is black"
                );
            }
            Err(e) => panic!("bayer={bayer}: FAILED {e}"),
        }
    }
}
