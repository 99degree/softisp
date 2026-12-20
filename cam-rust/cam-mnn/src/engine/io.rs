//! The `IspEngine::process_with_io` body for the MNN engine (phase A of the
//! unified zero-copy API). Split out of `mnnengine/mod.rs`.
//!
//! The routing decision lives in [`cam_isp::mnn_io_plan`] (pure, no MNN
//! dependency — it deliberately stayed in `cam-isp` so its unit tests keep
//! running on the rectifier gate); this file is the execution half: map the
//! input fd, fold it into the legacy `ProcessParams` fields
//! the staged path reads, run, then pwrite the finished frame into the output
//! fd. `Host` (memfd) handles take the logged host-copy fallback; `Device`
//! (dma-buf) handles never reach here — the plan rejects them because MNN's
//! device-memory import takes an `AHardwareBuffer*` and the fd-only handle
//! carries no AHB pointer.

use super::*;
use cam_isp::error::{IspError, IspResult};
use cam_isp::mnn_io_plan::{
    fold_params, plan_io_mapping, pwrite_all, repack_tight_rows, IoFdMapping, IoInputRoute,
    IoOutputRoute,
};
use cam_types::isp_io::IspIo;
use std::sync::Once;

/// The host fallback copies bytes (the input mapping is read through the
/// legacy host path; the finished frame is pwritten into the output memfd).
/// The policy ladder wants the copy visible — say so once per process,
/// mirroring the boundary copy log in `IspIoBuffer::memfd`.
static HOST_COPY_LOGGED: Once = Once::new();

impl MnnEngine {
    /// The `IspEngine::process_with_io` body: the fd-based `IspIo` handles
    /// mapped onto the legacy `ProcessParams` fields the staged path reads.
    ///
    /// An empty `io` is the legacy [`IspEngine::process`] path, byte-identical
    /// by construction. A non-empty `io` is planned by [`plan_io_mapping`]
    /// (which rejects everything MNN cannot consume — `Device` handles, fences,
    /// legacy-field mixes — with a clear error, never a silent no-op), then
    /// executed here:
    ///
    /// - **input** (`Host`): the memfd is mapped read/write + shared for the
    ///   frame (munmap on drop) and the mapping becomes `p.buf` +
    ///   `p.input_buffer` — the same fields the staged path's RawInt/split
    ///   staging reads. A padded `layout.stride` is repacked into tight RAW16
    ///   rows first (MNN's host staging reads tightly packed rows).
    /// - **output** (`Host`): the staged run completes normally (the frame owns
    ///   its bytes), then the finished payload is pwritten at offset 0 of the
    ///   caller's memfd — the logged host-copy fallback. The frame is never
    ///   made to reference the temporary mapping (it would dangle on munmap);
    ///   the caller reads the pixels through its own fd.
    pub(super) fn process_with_io(&self, p: &ProcessParams, io: &IspIo) -> IspResult<IspFrame> {
        if io.is_empty() {
            return MnnEngine::process(self, p);
        }
        let plan = plan_io_mapping(p, io)?;
        HOST_COPY_LOGGED.call_once(|| {
            info!(
                "mnn: io handles are Host-backed (memfd) -> logged host-copy fallback: \
                 input {} B, output {} B; Device/dma-buf handles stay rejected because \
                 MNN's device-memory import takes an AHardwareBuffer*",
                io.input.map_or(0, |buffer| buffer.len),
                io.output.map_or(0, |buffer| buffer.len)
            );
        });

        // The input mapping outlives the fold: the folded params borrow the
        // mapping's bytes, and `MnnEngine::process` reads them during the run.
        let mut input_mapping: Option<IoFdMapping> = None;
        let mut repacked: Option<Vec<u8>> = None;
        let mut folded_buf: &[u8] = p.buf;
        let mut folded_input_buffer = p.input_buffer;
        if let Some(route) = plan.input {
            let buffer = io
                .input
                .as_ref()
                .expect("the plan only routes present handles");
            let mapping = IoFdMapping::map(buffer.fd, buffer.len)?;
            // SAFETY: the mapping owns `ptr`/`len` for the frame; the slice is
            // derived from the (Copy) raw fields so the guard can still move
            // into `input_mapping` below.
            let mapped: &[u8] = unsafe { std::slice::from_raw_parts(mapping.ptr, mapping.len) };
            match route {
                IoInputRoute::MapTight => {
                    folded_buf = mapped;
                    folded_input_buffer = Some((mapping.ptr, mapping.len));
                }
                IoInputRoute::RepackTight {
                    row_bytes,
                    stride_bytes,
                } => {
                    // MNN's host staging reads tightly packed u16 rows; a padded
                    // memfd would shear the picture, so copy the rows tight.
                    let packed =
                        repack_tight_rows(mapped, p.height as usize, row_bytes, stride_bytes);
                    repacked = Some(packed);
                    let bytes = repacked.as_ref().expect("repacked just set").as_slice();
                    folded_buf = bytes;
                    folded_input_buffer = Some((bytes.as_ptr() as *mut u8, bytes.len()));
                }
            }
            input_mapping = Some(mapping);
        }
        let output_format = plan.output_format.unwrap_or(p.output_format);
        let folded = fold_params(p, folded_buf, folded_input_buffer, output_format);

        let frame = MnnEngine::process(self, &folded)?;

        if let Some(route) = plan.output {
            let buffer = io
                .output
                .as_ref()
                .expect("the plan only routes present handles");
            match route {
                IoOutputRoute::Writeback { capacity } => {
                    // The host writeback has no output row-stride mechanism
                    // (the pwrite lands the display tightly packed), so a
                    // padded `layout.stride` would shear the picture. Say so
                    // once instead of silently shearing — the same limit
                    // Burn's host output fold documents.
                    if buffer.layout.stride > 0 {
                        static OUTPUT_STRIDE_WARNED: Once = Once::new();
                        OUTPUT_STRIDE_WARNED.call_once(|| {
                            warn!(
                                "mnn: io output layout stride {} cannot be honored: the \
                                 host writeback writes rows tightly packed",
                                buffer.layout.stride
                            );
                        });
                    }
                    let bytes = frame.data.as_slice();
                    if bytes.len() > capacity {
                        return Err(IspError::InvalidInput(format!(
                            "mnn: output frame is {} bytes but the io output handle backs \
                             only {capacity}",
                            bytes.len()
                        )));
                    }
                    pwrite_all(buffer.fd, bytes)?;
                }
            }
        }
        // The keep-alive guards drop at function end, exactly as the implicit
        // scope drop would — made explicit so the keepalive for the fold's
        // borrowed bytes is visible to the reader. Neither the frame nor the
        // writeback references the mapping (the frame owns its `FrameBytes`
        // from the pool path), so nothing below `process` touches the bytes.
        drop(input_mapping);
        drop(repacked);
        Ok(frame)
    }
}
