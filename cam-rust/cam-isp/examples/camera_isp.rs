//! Camera → ISP Pipeline Integration Example
//!
//! Generates test-pattern frames, processes them through the ISP pipeline,
//! and saves output. `--v4l2` is accepted but always falls back to the test
//! pattern — V4L2 capture lives in `cam-hal-linux`/`cam-binder`, not here.
//!
//! Usage:
//!   cargo run --example camera_isp -p cam-isp -- \
//!     --width 640 --height 480 --frames 3
//!
//!   # (The MNN Vulkan engines moved to `cam-mnn` in the backend extraction —
//!   # this example links only cam-isp, so `--engine mnn` is no longer a
//!   # registered value; `auto` resolves to the CPU engine.)

use std::path::PathBuf;
use std::time::{Duration, Instant};

use clap::Parser;
use log::info;

use cam_isp::engine::{select_engine, select_engine_by_name, IspEngine, ProcessParams};

#[derive(Parser, Debug)]
#[clap(about = "Camera → ISP pipeline integration")]
struct Args {
    /// V4L2 device path (omit for test pattern)
    #[clap(long)]
    v4l2: Option<String>,

    /// Frame width
    #[clap(long, default_value_t = 640)]
    width: u32,

    /// Frame height
    #[clap(long, default_value_t = 480)]
    height: u32,

    /// Number of frames to process
    #[clap(long, default_value_t = 5)]
    frames: usize,

    /// Output directory
    #[clap(long, default_value = "./isp_output")]
    out: String,

    /// ISP engine: cpu, auto (MNN engines live in cam-mnn, not linked here)
    #[clap(long, default_value = "auto")]
    engine: String,

    /// Sensor max value (1023 for 10-bit, 65535 for 16-bit)
    #[clap(long, default_value_t = 1023.0)]
    sensor_max: f32,

    /// Bayer pattern: 0=RGGB, 1=GRBG, 2=GBRG, 3=BGGR
    #[clap(long, default_value_t = 0)]
    bayer_pattern: i32,
}

/// Generate a test pattern frame (gradient + color bars).
fn generate_test_frame(width: u32, height: u32, frame_num: u32) -> Vec<u8> {
    let mut data = vec![0u8; (width * height * 2) as usize]; // uint16 raw Bayer

    for y in 0..height {
        for x in 0..width {
            let idx = (y * width + x) as usize;
            // Create a gradient pattern that varies by frame
            let base = ((x * 1024 / width) + (y * 1024 / height) + frame_num * 100) as u16;
            let val = base.min(1023);
            // Pack as little-endian uint16
            data[idx * 2] = (val & 0xFF) as u8;
            data[idx * 2 + 1] = ((val >> 8) & 0xFF) as u8;
        }
    }
    data
}

/// Capture a single V4L2 frame.
///
/// Always fails: V4L2 capture lives in `cam-hal-linux`, which depends on
/// `cam-isp`, so `cam-isp` cannot depend on it back (cycle), and the `v4l2`
/// feature the old `#[cfg]` arms checked was never declared here. Real
/// V4L2 → ISP capture is wired in `cam-binder` (its `v4l2` feature) and the
/// CLI; this example falls back to the test pattern.
fn capture_v4l2_frame(_device_path: &str, _width: u32, _height: u32) -> Result<Vec<u8>, String> {
    Err("V4L2 capture is unavailable from cam-isp (use cam-binder or the CLI)".into())
}

fn main() {
    env_logger::init();
    let args = Args::parse();

    info!("═══ Camera → ISP Pipeline ═══");
    info!(
        "Resolution: {}x{}, Frames: {}",
        args.width, args.height, args.frames
    );
    info!(
        "Engine: {}, Sensor: {}, Bayer: {}",
        args.engine, args.sensor_max, args.bayer_pattern
    );
    if let Some(ref dev) = args.v4l2 {
        info!("V4L2 device: {}", dev);
    }

    // Create output directory
    std::fs::create_dir_all(&args.out).ok();

    // Select ISP engine
    let engine: Box<dyn IspEngine> = if args.engine == "auto" {
        select_engine().expect("No ISP engine available")
    } else {
        select_engine_by_name(&args.engine)
            .unwrap_or_else(|| panic!("ISP engine '{}' not found", args.engine))
    };
    info!("Using engine: {}", engine.backend_name());

    // Build pipeline (placeholder — real usage would set up blocks)
    // For now, we use the engine's default configuration

    let mut total_latency = Duration::ZERO;
    let mut frame_latencies = Vec::new();

    for frame_num in 0..args.frames {
        let t_start = Instant::now();

        // Get frame data (V4L2 or test pattern)
        let raw_data = if let Some(ref dev) = args.v4l2 {
            match capture_v4l2_frame(dev, args.width, args.height) {
                Ok(data) => data,
                Err(e) => {
                    log::error!("V4L2 capture failed: {}, using test pattern", e);
                    generate_test_frame(args.width, args.height, frame_num as u32)
                }
            }
        } else {
            generate_test_frame(args.width, args.height, frame_num as u32)
        };

        let t_capture = Instant::now();

        // Process through ISP pipeline
        let mut params = ProcessParams::new(args.width, args.height, &raw_data);
        params.sensor_max = args.sensor_max;
        params.bayer_pattern = args.bayer_pattern;
        params.timestamp_ns = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .map(|d| d.as_nanos() as u64)
            .unwrap_or(0);

        match engine.process(&params) {
            Ok(frame) => {
                let t_process = Instant::now();
                let latency = t_process.duration_since(t_start);
                let capture_ms = t_capture.duration_since(t_start).as_secs_f64() * 1000.0;
                let process_ms = t_process.duration_since(t_capture).as_secs_f64() * 1000.0;
                let total_ms = latency.as_secs_f64() * 1000.0;

                info!(
                    "Frame {}/{}: {}x{} → {}x{} ({} bytes) | capture={:.1}ms process={:.1}ms total={:.1}ms | engine={}",
                    frame_num + 1, args.frames,
                    args.width, args.height,
                    frame.width, frame.height, frame.data.len(),
                    capture_ms, process_ms, total_ms,
                    engine.backend_name()
                );

                // Save output frame as raw RGBA
                let out_path = PathBuf::from(&args.out).join(format!("frame_{:04}.raw", frame_num));
                if let Err(e) = std::fs::write(&out_path, &frame.data) {
                    log::error!("Failed to save {}: {}", out_path.display(), e);
                } else {
                    info!(
                        "  Saved: {} ({} bytes)",
                        out_path.display(),
                        frame.data.len()
                    );
                }

                total_latency += latency;
                frame_latencies.push(total_ms);
            }
            Err(e) => {
                log::error!("Frame {} ISP failed: {}", frame_num, e);
            }
        }
    }

    // Summary
    info!("═══ Summary ═══");
    info!("Frames processed: {}", frame_latencies.len());
    if !frame_latencies.is_empty() {
        let avg = frame_latencies.iter().sum::<f64>() / frame_latencies.len() as f64;
        let min = frame_latencies
            .iter()
            .cloned()
            .fold(f64::INFINITY, f64::min);
        let max = frame_latencies
            .iter()
            .cloned()
            .fold(f64::NEG_INFINITY, f64::max);
        let fps = 1000.0 / avg;
        info!(
            "Latency: avg={:.1}ms min={:.1}ms max={:.1}ms",
            avg, min, max
        );
        info!("Throughput: {:.1} FPS", fps);
        info!("Output: {}", args.out);
    }
}
