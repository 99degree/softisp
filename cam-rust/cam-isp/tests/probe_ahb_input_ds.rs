//! Offscreen Vulkan AHB-input probe.
//!
//! This test exercises the exact MNN path used by the camera AHB handoff:
//! allocate an AHardwareBuffer, fill it from the CPU, bind it to a Vulkan
//! input tensor before `resizeSession()`, run a downscale graph, and read the
//! output back. No `ANativeWindow`, shim APK, camera service or presenter is
//! involved.
//!
//! Run from the workspace root:
//!   LD_LIBRARY_PATH=$PWD/cam-rust/lib/arm64-v8a:$PWD/cam-rust/lib/aarch64-v8a \
//!     cargo test -p cam-isp --features mnn --test probe_ahb_input_ds -- \
//!     --ignored --nocapture

#![cfg(all(target_os = "android", feature = "mnn"))]

use cam_isp::blocks::{AdaptiveDownscaleBlock, RawInput16Block};
use cam_isp::mnn_converter::convert_onnx_buffer;
use cam_isp::mnn_sys::{
    mnn_ahb_allocate, mnn_ahb_release, mnn_get_model_input_type, mnn_import_ahb_as_device_memory,
    mnn_interpreter_create_from_buffer, mnn_interpreter_destroy, mnn_last_error,
    mnn_session_create, mnn_session_get_input_v2, mnn_session_get_output_v2,
    mnn_session_read_output, mnn_session_release, mnn_session_resize, mnn_session_run,
    mnn_tensor_get_bits, mnn_tensor_get_shape, mnn_tensor_memory_type, mnn_tensor_upload,
    MnnBackendType,
};
use cam_isp::pipeline::{GraphComposer, IspBlock};
use std::ffi::{c_void, CStr, CString};

const H: i32 = 64;
const W: i32 = 64;
const OUT_H: i32 = 32;
const OUT_W: i32 = 32;
const INPUT_NAME: &str = "RawInput16Block/frame";
const OUTPUT_NAME: &str = "AdaptiveDownscaleBlock/frame";

unsafe fn last_error() -> String {
    let ptr = mnn_last_error();
    if ptr.is_null() {
        return "no MNN error".to_string();
    }
    CStr::from_ptr(ptr).to_string_lossy().into_owned()
}

fn build_resize_model() -> Vec<u8> {
    let head = RawInput16Block::new().with_concrete_dims(H as i64, W as i64);
    let mut downscale = AdaptiveDownscaleBlock::new(OUT_W as i64, OUT_H as i64, 0, "edge", "fit")
        .with_concrete_dims(H as i64, W as i64);
    downscale.set_input_source(INPUT_NAME);

    let blocks: [&dyn IspBlock; 2] = [&head, &downscale];
    GraphComposer::compose_from_vec(&blocks, &[], 16).expect("compose AHB input probe graph")
}

#[test]
#[ignore = "requires libMNN.so, libMNNConvertDeps.so and libMNN_Vulkan.so on LD_LIBRARY_PATH"]
fn ahb_input_feeds_offscreen_mnn_vulkan_downscale() {
    let onnx = build_resize_model();
    let mnn = convert_onnx_buffer(&onnx).expect("ONNX->MNN conversion");
    assert!(!mnn.is_empty(), "MNN buffer is empty");

    let interp = unsafe { mnn_interpreter_create_from_buffer(mnn.as_ptr().cast(), mnn.len()) };
    assert!(!interp.is_null(), "could not create MNN interpreter");
    let sess = unsafe { mnn_session_create(interp, MnnBackendType::Vulkan, 1, 0) };
    assert!(!sess.is_null(), "could not create Vulkan session");

    let input_name = CString::new(INPUT_NAME).unwrap();
    let output_name = CString::new(OUTPUT_NAME).unwrap();
    let input = unsafe { mnn_session_get_input_v2(interp, sess, input_name.as_ptr()) };
    let output = unsafe { mnn_session_get_output_v2(interp, sess, output_name.as_ptr()) };
    assert!(!input.is_null(), "input tensor '{INPUT_NAME}' not found");
    assert!(!output.is_null(), "output tensor '{OUTPUT_NAME}' not found");

    let mut code = 0;
    let mut bits = 0;
    assert_eq!(
        unsafe { mnn_get_model_input_type(interp, sess, &mut code, &mut bits) },
        0,
        "{}",
        unsafe { last_error() }
    );
    assert_eq!((code, bits), (0, 16), "unexpected probe input type");
    assert_eq!(unsafe { mnn_tensor_get_bits(input) }, 16);

    let elems = (H * W) as usize;
    let host_words: Vec<u16> = (0..elems)
        .map(|i| 1024 + ((i * 37) % 4096) as u16)
        .collect();
    let ahb = unsafe { mnn_ahb_allocate(elems * 4) };
    assert!(
        !ahb.is_null(),
        "AHardwareBuffer_allocate failed: {}",
        unsafe { last_error() }
    );

    // The converted model exposes a float16 input; Vulkan's fp16 storage path
    // reads two bytes per element from the imported buffer.
    let rc = unsafe { mnn_import_ahb_as_device_memory(interp, sess, ahb, input_name.as_ptr(), 2) };
    assert_eq!(rc, 0, "AHB import failed: {}", unsafe { last_error() });

    assert_eq!(
        unsafe { mnn_session_resize(interp, sess) },
        0,
        "resize failed"
    );
    let memory_type = unsafe { mnn_tensor_memory_type(input) };
    assert_eq!(
        memory_type, 14,
        "input tensor is not AHB-backed after resize"
    );

    let shape = [1, 1, H, W];
    let rc = unsafe {
        mnn_tensor_upload(
            input,
            host_words.as_ptr().cast::<c_void>(),
            host_words.len() * 2,
            code,
            bits,
            shape.as_ptr(),
            shape.len() as i32,
        )
    };
    assert_eq!(rc, 0, "AHB upload failed: {}", unsafe { last_error() });

    let run_rc = unsafe { mnn_session_run(interp, sess) };
    assert_eq!(run_rc, 0, "Vulkan run failed: {}", unsafe { last_error() });

    let mut dims = [0i32; 4];
    let ndim = unsafe { mnn_tensor_get_shape(output, dims.as_mut_ptr(), dims.len() as i32) };
    assert_eq!(ndim, 4, "unexpected output rank");
    let out_elems = dims.iter().map(|d| (*d).max(0) as usize).product::<usize>();
    let out_bits = unsafe { mnn_tensor_get_bits(output) };
    let out_bytes = out_elems * (((out_bits + 7) / 8).max(1) as usize);

    let mut readback = vec![0u8; out_bytes];
    let n = unsafe {
        mnn_session_read_output(
            interp,
            sess,
            output_name.as_ptr(),
            readback.as_mut_ptr().cast::<c_void>(),
            readback.len() as i32,
        )
    };
    assert_eq!(
        n,
        readback.len() as i32,
        "output readback failed: {}",
        unsafe { last_error() }
    );

    let words: Vec<u16> = readback
        .chunks_exact(2)
        .map(|c| u16::from_ne_bytes([c[0], c[1]]))
        .collect();
    let nonzero = words.iter().filter(|&&v| v != 0).count();
    let max = words.iter().copied().max().unwrap_or(0);
    eprintln!(
        "AHB input -> MNN Vulkan downscale: output {}x{} bits={} words={} nonzero={} max={}",
        dims[3],
        dims[2],
        out_bits,
        words.len(),
        nonzero,
        max
    );
    assert!(
        nonzero > words.len() / 2,
        "MNN read mostly zeros from input AHB"
    );
    assert!(max >= 1024, "MNN downscale collapsed the input range");

    unsafe {
        mnn_session_release(interp, sess);
        mnn_interpreter_destroy(interp);
        mnn_ahb_release(ahb);
    }
}
