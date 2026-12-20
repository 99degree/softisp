//! Phase-A io plumbing for the MNN engine's unified zero-copy consumer
//! (`mnnengine::io`).
//!
//! Deliberately free of any MNN dependency — and of the `mnn` feature — so the
//! routing decision, the host-copy fallback machinery and the fd helpers are
//! unit-testable on the rectifier gate (the `mnn` feature needs the MNN tree,
//! which the host lacks; CI's `rust-test-mnn` job is the compile gate for the
//! executor that consumes this module).
//!
//! The policy ladder (ROADMAP "fd-universal backend selection policy for
//! zero-copy I/O"): a `Device` (dma-buf) fd is the zero-copy rung and a `Host`
//! (memfd) fd is the logged host-copy fallback. MNN's FFI surface, however,
//! only imports an `AHardwareBuffer*` (`mnn_import_ahb_as_device_memory`,
//! `mnn_sys/mnn_wrapper.cpp:1217` — the dma-buf fd it reads from the AHB is
//! diagnostic only and is closed immediately), and the fd-only
//! [`IspIoBuffer`](cam_types::isp_io::IspIoBuffer) carries no AHB pointer. So
//! phase A routes `Host` handles to the fallback and rejects `Device` handles
//! with `Unsupported` — never a silent host copy that would let the caller
//! believe zero-copy happened.

use crate::engine::{OutputFormat, ProcessParams};
use crate::error::{IspError, IspResult};
use cam_types::isp_io::{IoBacking, IspIo, IspIoBuffer};
use cam_types::FrameFormat;

/// What `process_with_io` does with the io INPUT handle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IoInputRoute {
    /// `Host` memfd with tightly packed rows (or no stride): map the fd for
    /// the frame and feed the mapping to the legacy host input path
    /// (`p.buf` + `p.input_buffer`) — no extra copy.
    MapTight,
    /// `Host` memfd whose `layout.stride` pads the rows: repack into tight
    /// RAW16 rows first. MNN's host staging reads tightly packed u16 rows, so
    /// a padded mapping would shear the picture.
    RepackTight {
        /// Bytes per row the graph consumes (`params.width * 2`, RAW16).
        row_bytes: usize,
        /// Bytes per row in the memfd (`layout.stride`).
        stride_bytes: usize,
    },
}

/// What `process_with_io` does with the io OUTPUT handle.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IoOutputRoute {
    /// `Host` memfd: run the normal (pool) path, then pwrite the finished
    /// frame's bytes at offset 0 — the logged host-copy fallback. `capacity`
    /// is the handle's byte extent; the run fails if the frame exceeds it.
    Writeback {
        /// Bytes the handle backs (`IspIoBuffer::len`).
        capacity: usize,
    },
}

/// The routing decision for one `process_with_io` call.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IoMappingPlan {
    /// `None` when `io.input` is absent.
    pub input: Option<IoInputRoute>,
    /// `None` when `io.output` is absent.
    pub output: Option<IoOutputRoute>,
    /// `Some` when the output handle's `layout.format` has an exact
    /// [`OutputFormat`] counterpart and the caller left `params.output_format`
    /// at the default (the fold rule Burn's `io_mapped_params` uses).
    pub output_format: Option<OutputFormat>,
}

/// Decide how `process_with_io` consumes `io`'s handles, rejecting everything
/// MNN cannot consume with a clear error (never a silent no-op).
///
/// The pure half of the consumer: no fd is mapped, no byte is copied. The
/// `mnn`-gated executor (`mnnengine::io`) turns the plan into the legacy
/// `ProcessParams` fields via [`fold_params`].
///
/// The input side assumes RAW16 rows (`width * 2` bytes, from the params'
/// dims): the handle's `layout.format`/`width`/`height` are not consulted —
/// phase B builds handles from the camera's RAW16 frames, and a handle whose
/// layout disagrees is the caller's bug (rejected only if its extent is short
/// or its fd backs less than it claims).
pub fn plan_io_mapping(p: &ProcessParams<'_>, io: &IspIo) -> IspResult<IoMappingPlan> {
    let mut input = None;
    let mut output = None;
    let mut output_format = None;

    if let Some(buffer) = io.input.as_ref() {
        reject_device_side("input", buffer)?;
        reject_dead_handle("input", buffer)?;
        reject_fences("input", buffer)?;
        if p.input_ahb.is_some() {
            return Err(IspError::InvalidInput(
                "mnn: cannot mix io.input with the legacy input_ahb field — the AHB \
                 import would silently win over the handle's bytes; pass one or the \
                 other"
                    .into(),
            ));
        }
        let row_bytes = (p.width as usize).saturating_mul(2);
        if row_bytes > 0 {
            let required = row_bytes.saturating_mul(p.height as usize);
            if buffer.len < required {
                return Err(IspError::InvalidInput(format!(
                    "mnn: io input handle backs {} bytes, {}x{} RAW16 needs {}",
                    buffer.len, p.width, p.height, required
                )));
            }
            let stride = buffer.layout.stride as usize;
            if stride > row_bytes {
                // The repack reads the last row's full extent; the handle must
                // back it or the copy would read past the mapping.
                let span = (p.height as usize)
                    .saturating_sub(1)
                    .saturating_mul(stride)
                    .saturating_add(row_bytes);
                if buffer.len < span {
                    return Err(IspError::InvalidInput(format!(
                        "mnn: io input handle backs {} bytes, but {} rows at stride {} B \
                         need {span} B",
                        buffer.len, p.height, stride
                    )));
                }
                input = Some(IoInputRoute::RepackTight {
                    row_bytes,
                    stride_bytes: stride,
                });
            } else if stride > 0 && stride < row_bytes {
                return Err(IspError::InvalidInput(format!(
                    "mnn: io input layout stride {stride} B is smaller than one {row_bytes} B \
                     RAW16 row",
                )));
            } else {
                input = Some(IoInputRoute::MapTight);
            }
        } else {
            input = Some(IoInputRoute::MapTight);
        }
    }

    if let Some(buffer) = io.output.as_ref() {
        reject_device_side("output", buffer)?;
        reject_dead_handle("output", buffer)?;
        reject_fences("output", buffer)?;
        if p.output_buffer.is_some() {
            return Err(IspError::InvalidInput(
                "mnn: cannot mix io.output with the legacy output_buffer field — the two \
                 output mechanisms produce different frame shapes (external reference vs \
                 owned bytes); pass one or the other"
                    .into(),
            ));
        }
        if p.output_ahb.is_some() {
            return Err(IspError::InvalidInput(
                "mnn: cannot mix io.output with the legacy output_ahb field — the AHB \
                 binding would receive no pixels and no release-fence signal while the \
                 call still returns Ok; pass one or the other"
                    .into(),
            ));
        }
        // Burn's fold rule: fill `output_format` only from the default and only
        // for exact `FrameFormat` counterparts.
        if p.output_format == OutputFormat::default() {
            output_format = output_format_of(buffer.layout.format);
        }
        output = Some(IoOutputRoute::Writeback {
            capacity: buffer.len,
        });
    }

    Ok(IoMappingPlan {
        input,
        output,
        output_format,
    })
}

/// A `Device` (dma-buf) handle cannot reach MNN's GPU import: the FFI takes an
/// `AHardwareBuffer*` and the fd-only handle carries no AHB pointer. Reject
/// instead of a hidden host copy (the caller asked for zero copy).
fn reject_device_side(side: &str, buffer: &IspIoBuffer) -> IspResult<()> {
    if buffer.backing == IoBacking::Device {
        return Err(IspError::Unsupported(format!(
            "mnn: io {side} is Device-backed (dma-buf) but MNN's device-memory import \
             (mnn_import_ahb_as_device_memory) takes an AHardwareBuffer* and the fd-only \
             handle carries no AHB pointer; MNN's FFI surface has no dma-buf fd import. \
             The zero-copy path stays on the legacy input_ahb/output_ahb fields until the \
             handle carries the AHB pointer (the AHB handle gap)"
        )));
    }
    Ok(())
}

/// A handle that cannot be live (empty extent, a default/placeholder fd, or a
/// claimed length past what the fd actually backs) is rejected before any fd
/// is mapped — the same guards Burn's `map_io_fd` uses: a mapping past the
/// object's end SIGBUSes on first touch.
fn reject_dead_handle(side: &str, buffer: &IspIoBuffer) -> IspResult<()> {
    if buffer.len == 0 {
        return Err(IspError::InvalidInput(format!(
            "mnn: io {side} buffer is empty"
        )));
    }
    if buffer.fd <= 0 {
        return Err(IspError::InvalidInput(format!(
            "mnn: io {side} buffer has fd {}: a default handle (fd 0) is never a live buffer",
            buffer.fd
        )));
    }
    if let Some(size) = fd_size(buffer.fd) {
        if size > 0 && buffer.len as u64 > size {
            return Err(IspError::InvalidInput(format!(
                "mnn: io {side} buffer is {} bytes but fd {} backs only {size}",
                buffer.len, buffer.fd
            )));
        }
    }
    Ok(())
}

/// The size the fd backs per `fstat`; `None` when the fd cannot be stat'd
/// (closed/invalid) — the extent guard then stays out of the way and the
/// other dead-handle guards (empty extent, default fd) still apply.
fn fd_size(fd: i32) -> Option<u64> {
    // SAFETY: `fstat` only writes into `stat`; any fd value is valid input.
    let mut stat: libc::stat = unsafe { std::mem::zeroed() };
    let rc = unsafe { libc::fstat(fd, &mut stat) };
    if rc != 0 {
        return None;
    }
    u64::try_from(stat.st_size).ok()
}

/// MNN's host path has no fence-wait FFI (even the legacy AHB path only warns
/// that the acquire fence is not waited), so a fenced handle would be consumed
/// out of order. Refuse rather than drop the ordering silently.
fn reject_fences(side: &str, buffer: &IspIoBuffer) -> IspResult<()> {
    if buffer.acquire.is_valid() || buffer.release.is_valid() {
        return Err(IspError::Unsupported(format!(
            "mnn: io {side} carries a sync fence (acquire fd {}, release fd {}) but the MNN \
             host path has no fence-wait FFI; refusing to consume the buffer out of order — \
             drop the fence or keep the legacy *_ahb path",
            buffer.acquire.fd, buffer.release.fd
        )));
    }
    Ok(())
}

/// Exact `FrameFormat` -> `OutputFormat` counterparts for the output side —
/// the same rule Burn's `io_mapped_params` uses: only the u8 display encodings
/// have a lossless match (`Rgba8888` -> `Rgba`, `Rgb888` -> `Rgb`); the rest
/// (YUV, the NCHW tensor layout, Bayer inputs, INT32-packed RGB) have none.
fn output_format_of(format: FrameFormat) -> Option<OutputFormat> {
    match format {
        FrameFormat::Rgba8888 => Some(OutputFormat::Rgba),
        FrameFormat::Rgb888 => Some(OutputFormat::Rgb),
        FrameFormat::Yuv420888
        | FrameFormat::NchwFloat
        | FrameFormat::RawSensor
        | FrameFormat::Raw10
        | FrameFormat::Raw12 => None,
    }
}

/// Rebuild `p` with the io-derived input binding and output format; every
/// other field rides through as the caller supplied it (the Burn
/// `io_mapped_params` contract, MNN-shaped).
///
/// The mixed legacy fields are guaranteed absent by [`plan_io_mapping`] when
/// the corresponding io handle is present (`input_ahb` with `io.input`,
/// `output_buffer` with `io.output`), so they ride through untouched: the
/// staged path's AHB import and zero-copy output branches stay disarmed.
/// `input_buffer` is overwritten with the handle's binding (io wins, the same
/// direction Burn's fold takes), so a caller-supplied legacy `input_buffer`
/// can never shadow the handle.
///
/// `'b: 'a`: the borrowed fields that ride through from `p` (`lsc_gains`,
/// `warp_grid`, `warp_shading`) must outlive the new `buf` — in practice the
/// frame params outlive the host-copy/mapping buffer the executor folds in,
/// but the bound is stated, not assumed.
pub fn fold_params<'a, 'b>(
    p: &ProcessParams<'b>,
    buf: &'a [u8],
    input_buffer: Option<(*mut u8, usize)>,
    output_format: OutputFormat,
) -> ProcessParams<'a>
where
    'b: 'a,
{
    ProcessParams {
        width: p.width,
        height: p.height,
        stride_width: p.stride_width,
        input_row_stride: p.input_row_stride,
        buf,
        sensor_max: p.sensor_max,
        target_width: p.target_width,
        target_height: p.target_height,
        ccm_matrix: p.ccm_matrix,
        tone_params: p.tone_params.clone(),
        bayer_gains: p.bayer_gains,
        awb_gains: p.awb_gains,
        bayer_pattern: p.bayer_pattern,
        analog_gain: p.analog_gain,
        scene_change: p.scene_change,
        lsc_gains: p.lsc_gains,
        blc_values: p.blc_values,
        warp_grid: p.warp_grid,
        warp_shading: p.warp_shading,
        input_buffer,
        output_buffer: p.output_buffer,
        input_ahb: p.input_ahb,
        output_ahb: p.output_ahb,
        output_format,
        timestamp_ns: p.timestamp_ns,
        isp_params: p.isp_params.clone(),
    }
}

/// Repack padded RAW16 rows into a tightly packed buffer.
///
/// MNN's host staging reads the frame as tightly packed u16 rows (`p.buf`); a
/// memfd whose `layout.stride` pads the rows would shear the picture. Copy
/// `row_bytes` from `y * stride_bytes` per row, skipping the padding.
///
/// # Panics
/// In debug builds when `src` does not back every row — [`plan_io_mapping`]
/// validates the handle extent (`(rows - 1) * stride_bytes + row_bytes`)
/// before the executor repacks, so the invariant holds on the live path.
pub fn repack_tight_rows(
    src: &[u8],
    rows: usize,
    row_bytes: usize,
    stride_bytes: usize,
) -> Vec<u8> {
    debug_assert!(
        rows == 0
            || (rows - 1)
                .saturating_mul(stride_bytes)
                .saturating_add(row_bytes)
                <= src.len(),
        "plan_io_mapping must validate the handle extent before repacking"
    );
    let mut out = Vec::with_capacity(rows.saturating_mul(row_bytes));
    for row in 0..rows {
        let start = row * stride_bytes;
        out.extend_from_slice(&src[start..start + row_bytes]);
    }
    out
}

/// A CPU mapping of one io fd, munmap'd on drop (the same pattern as Burn's
/// `IoFdMapping`: the fd-only API hands the engine an fd; the legacy host path
/// needs a pointer, so the fd is mapped for the frame and the mapping is owned
/// by the `process_with_io` call that consumes it).
#[derive(Debug)]
pub struct IoFdMapping {
    /// The mapping's base. Raw so callers can derive slices without borrowing
    /// the guard — the guard moves into the executor's option slot.
    pub ptr: *mut u8,
    /// The mapping's length in bytes.
    pub len: usize,
}

impl IoFdMapping {
    /// Map `len` bytes of `fd` read/write + shared. The producer owns the fd
    /// and keeps it open for the frame, so the mapping stays valid. Read/write
    /// mirrors Burn: the input side only reads, but a WRITE mapping costs
    /// nothing and keeps the guard compatible with any in-place use.
    pub fn map(fd: i32, len: usize) -> IspResult<Self> {
        // SAFETY: a fresh anonymous mapping request backed by `len` bytes of
        // `fd`. The producer owns the fd and keeps it open for the frame.
        let ptr = unsafe {
            libc::mmap(
                std::ptr::null_mut(),
                len,
                libc::PROT_READ | libc::PROT_WRITE,
                libc::MAP_SHARED,
                fd,
                0,
            )
        };
        if ptr == libc::MAP_FAILED {
            return Err(IspError::Memory(format!(
                "mnn: io fd {fd} mmap failed: {}",
                std::io::Error::last_os_error()
            )));
        }
        Ok(Self {
            ptr: ptr as *mut u8,
            len,
        })
    }
}

impl Drop for IoFdMapping {
    fn drop(&mut self) {
        // SAFETY: pointer and length come from a successful `mmap`.
        unsafe {
            libc::munmap(self.ptr as *mut libc::c_void, self.len);
        }
    }
}

/// Write `bytes` into the caller's memfd at successive offsets starting at 0
/// (`pwrite` — the fd's own offset is not disturbed; the caller keeps owning
/// the fd). The host-output half of the fallback: the finished frame's bytes
/// land in the memfd the caller reads through its own fd/mapping.
pub fn pwrite_all(fd: i32, bytes: &[u8]) -> IspResult<()> {
    let mut written = 0usize;
    while written < bytes.len() {
        // SAFETY: `bytes` outlives the call; `fd` is the caller's and stays
        // open for the frame.
        let n = unsafe {
            libc::pwrite(
                fd,
                bytes.as_ptr().wrapping_add(written) as *const libc::c_void,
                bytes.len() - written,
                written as libc::off_t,
            )
        };
        if n < 0 {
            let error = std::io::Error::last_os_error();
            if error.raw_os_error() == Some(libc::EINTR) {
                continue;
            }
            return Err(IspError::Io(format!(
                "mnn: pwrite io output fd {fd}: {error}"
            )));
        }
        if n == 0 {
            return Err(IspError::Io(format!(
                "mnn: pwrite io output fd {fd} made no progress"
            )));
        }
        written += n as usize;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;
    use cam_types::{isp_io::IoLayout, SyncFenceToken};

    fn handle(fd: i32, len: usize, stride: u32, format: FrameFormat) -> IspIoBuffer {
        IspIoBuffer {
            fd,
            len,
            layout: IoLayout {
                width: 0,
                height: 0,
                stride,
                format,
            },
            backing: IoBacking::Host,
            acquire: SyncFenceToken::NONE,
            release: SyncFenceToken::NONE,
        }
    }

    fn params(w: u32, h: u32, buf: &[u8]) -> ProcessParams<'_> {
        ProcessParams::new(w, h, buf)
    }

    fn io(input: Option<IspIoBuffer>, output: Option<IspIoBuffer>) -> IspIo {
        IspIo { input, output }
    }

    #[test]
    fn empty_io_routes_nothing() {
        let data = vec![0u8; 32];
        let plan = plan_io_mapping(&params(4, 4, &data), &IspIo::default()).expect("empty io");
        assert_eq!(plan.input, None);
        assert_eq!(plan.output, None);
        assert_eq!(plan.output_format, None);
    }

    #[test]
    fn host_input_tight_maps_without_copy() {
        let data = vec![0u8; 8 * 8 * 2];
        let plan = plan_io_mapping(
            &params(8, 8, &data),
            &io(Some(handle(7, data.len(), 0, FrameFormat::RawSensor)), None),
        )
        .expect("host input plans");
        assert_eq!(plan.input, Some(IoInputRoute::MapTight));
    }

    #[test]
    fn host_input_stride_equal_to_row_maps_tight() {
        let data = vec![0u8; 8 * 8 * 2];
        let plan = plan_io_mapping(
            &params(8, 8, &data),
            &io(
                Some(handle(7, data.len(), 16, FrameFormat::RawSensor)),
                None,
            ),
        )
        .expect("stride == row plans");
        assert_eq!(plan.input, Some(IoInputRoute::MapTight));
    }

    #[test]
    fn host_input_padded_stride_repacks() {
        // 8 rows of 16 B data + 16 B padding each: the extent check needs
        // (8 - 1) * 32 + 16 = 240 bytes.
        let data = vec![0u8; 8 * 32];
        let plan = plan_io_mapping(
            &params(8, 8, &data),
            &io(
                Some(handle(7, data.len(), 32, FrameFormat::RawSensor)),
                None,
            ),
        )
        .expect("padded input plans");
        assert_eq!(
            plan.input,
            Some(IoInputRoute::RepackTight {
                row_bytes: 16,
                stride_bytes: 32,
            })
        );
    }

    #[test]
    fn host_input_stride_below_row_rejected() {
        let data = vec![0u8; 8 * 8 * 2];
        let error = plan_io_mapping(
            &params(8, 8, &data),
            &io(Some(handle(7, data.len(), 8, FrameFormat::RawSensor)), None),
        )
        .expect_err("a stride below one row cannot be repacked");
        assert!(matches!(error, IspError::InvalidInput(_)), "got {error:?}");
    }

    #[test]
    fn host_input_short_of_a_tight_frame_rejected() {
        let data = vec![0u8; 8 * 8 * 2];
        let error = plan_io_mapping(
            &params(8, 8, &data),
            &io(Some(handle(7, 64, 0, FrameFormat::RawSensor)), None),
        )
        .expect_err("64 B cannot back a 128 B RAW16 frame");
        assert!(matches!(error, IspError::InvalidInput(_)), "got {error:?}");
    }

    #[test]
    fn host_input_padded_span_too_small_rejected() {
        // 8 rows at stride 32 + 16 B rows need 240 B; 200 B would read past
        // the mapping in the last row.
        let data = vec![0u8; 200];
        let error = plan_io_mapping(
            &params(8, 8, &data),
            &io(
                Some(handle(7, data.len(), 32, FrameFormat::RawSensor)),
                None,
            ),
        )
        .expect_err("the padded span exceeds the handle extent");
        assert!(matches!(error, IspError::InvalidInput(_)), "got {error:?}");
    }

    #[test]
    fn device_input_rejected_as_unsupported() {
        let data = vec![0u8; 8 * 8 * 2];
        let mut buffer = handle(7, data.len(), 0, FrameFormat::RawSensor);
        buffer.backing = IoBacking::Device;
        let error = plan_io_mapping(&params(8, 8, &data), &io(Some(buffer), None))
            .expect_err("MNN cannot import a bare dma-buf fd");
        assert!(matches!(error, IspError::Unsupported(_)), "got {error:?}");
        assert!(
            format!("{error}").contains("AHardwareBuffer"),
            "the rejection must name the AHB gap: {error}"
        );
    }

    #[test]
    fn device_output_rejected_as_unsupported() {
        let mut buffer = handle(9, 512, 0, FrameFormat::Rgba8888);
        buffer.backing = IoBacking::Device;
        let error = plan_io_mapping(&params(8, 8, &vec![0u8; 128]), &io(None, Some(buffer)))
            .expect_err("MNN cannot target a bare dma-buf fd for output");
        assert!(matches!(error, IspError::Unsupported(_)), "got {error:?}");
    }

    #[test]
    fn host_output_routes_writeback() {
        let plan = plan_io_mapping(
            &params(8, 8, &vec![0u8; 128]),
            &io(None, Some(handle(9, 512, 0, FrameFormat::Rgba8888))),
        )
        .expect("host output plans");
        assert_eq!(
            plan.output,
            Some(IoOutputRoute::Writeback { capacity: 512 })
        );
    }

    #[test]
    fn fenced_input_rejected() {
        let data = vec![0u8; 8 * 8 * 2];
        let mut buffer = handle(7, data.len(), 0, FrameFormat::RawSensor);
        buffer.acquire = SyncFenceToken::new(5, 1);
        let error = plan_io_mapping(&params(8, 8, &data), &io(Some(buffer), None))
            .expect_err("the host path cannot wait the acquire fence");
        assert!(matches!(error, IspError::Unsupported(_)), "got {error:?}");
    }

    #[test]
    fn fenced_output_rejected() {
        let mut buffer = handle(9, 512, 0, FrameFormat::Rgba8888);
        buffer.release = SyncFenceToken::new(6, 2);
        let error = plan_io_mapping(&params(8, 8, &vec![0u8; 128]), &io(None, Some(buffer)))
            .expect_err("the host path cannot signal the release fence");
        assert!(matches!(error, IspError::Unsupported(_)), "got {error:?}");
    }

    #[test]
    fn dead_fd_rejected() {
        let data = vec![0u8; 128];
        for fd in [0, -1] {
            let error = plan_io_mapping(
                &params(8, 8, &data),
                &io(
                    Some(handle(fd, data.len(), 0, FrameFormat::RawSensor)),
                    None,
                ),
            )
            .expect_err("a default/placeholder fd is never a live buffer");
            assert!(matches!(error, IspError::InvalidInput(_)), "got {error:?}");
        }
    }

    #[test]
    fn empty_handle_rejected() {
        let data = vec![0u8; 128];
        let error = plan_io_mapping(
            &params(8, 8, &data),
            &io(Some(handle(7, 0, 0, FrameFormat::RawSensor)), None),
        )
        .expect_err("an empty handle is never a live buffer");
        assert!(matches!(error, IspError::InvalidInput(_)), "got {error:?}");
    }

    #[test]
    fn legacy_output_buffer_mix_rejected() {
        let data = vec![0u8; 128];
        let mut p = params(8, 8, &data);
        let mut byte = 0u8;
        p.output_buffer = Some((&mut byte as *mut u8, 1));
        let error = plan_io_mapping(
            &p,
            &io(None, Some(handle(9, 512, 0, FrameFormat::Rgba8888))),
        )
        .expect_err("the two output mechanisms conflict");
        assert!(matches!(error, IspError::InvalidInput(_)), "got {error:?}");
    }

    #[test]
    fn legacy_input_ahb_mix_rejected() {
        let data = vec![0u8; 128];
        let mut p = params(8, 8, &data);
        p.input_ahb = Some(cam_types::AhbBinding::new(
            std::ptr::null_mut(),
            64,
            cam_types::AhbFenceTokens::default(),
        ));
        let error = plan_io_mapping(
            &p,
            &io(Some(handle(7, 128, 0, FrameFormat::RawSensor)), None),
        )
        .expect_err("the AHB import would silently win over the handle");
        assert!(matches!(error, IspError::InvalidInput(_)), "got {error:?}");
    }

    #[test]
    fn legacy_output_ahb_mix_rejected() {
        let data = vec![0u8; 128];
        let mut p = params(8, 8, &data);
        p.output_ahb = Some(cam_types::AhbBinding::new(
            std::ptr::null_mut(),
            64,
            cam_types::AhbFenceTokens::default(),
        ));
        // A real, live memfd (so the dead-handle/fd-size guards pass and the
        // conflict check is what must reject the mix — the AHB binding would
        // otherwise receive no pixels and no release-fence signal while the
        // call still returns Ok).
        let live = IspIoBuffer::memfd(&vec![0u8; 512], IoLayout::default()).expect("memfd");
        let fd = live.fd;
        let error = plan_io_mapping(&p, &io(None, Some(live)))
            .expect_err("the io output and the legacy AHB output conflict");
        assert!(matches!(error, IspError::InvalidInput(_)), "got {error:?}");
        // SAFETY: the test owns the fd.
        unsafe { libc::close(fd) };
    }

    #[test]
    fn handle_larger_than_its_fd_is_rejected() {
        // A real 64-byte memfd behind a handle claiming 256 bytes: a mapping
        // past the object's end SIGBUSes on first touch, so the extent guard
        // rejects it before any map (the same guard Burn's `map_io_fd` uses).
        let buffer = IspIoBuffer::memfd(&vec![0u8; 64], IoLayout::default()).expect("memfd");
        let fd = buffer.fd;
        let lying = handle(fd, 256, 0, FrameFormat::RawSensor);
        let data = vec![0u8; 128];
        let error = plan_io_mapping(&params(8, 8, &data), &io(Some(lying), None))
            .expect_err("a handle past the object's end must not be mapped");
        assert!(matches!(error, IspError::InvalidInput(_)), "got {error:?}");
        // SAFETY: the test owns the fd.
        unsafe { libc::close(fd) };
    }

    #[test]
    fn output_format_folded_only_from_default_and_exact() {
        let cases: [(FrameFormat, Option<OutputFormat>); 4] = [
            (FrameFormat::Rgba8888, Some(OutputFormat::Rgba)),
            (FrameFormat::Rgb888, Some(OutputFormat::Rgb)),
            (FrameFormat::Yuv420888, None),
            (FrameFormat::RawSensor, None),
        ];
        for (format, expected) in cases {
            let plan = plan_io_mapping(
                &params(8, 8, &vec![0u8; 128]),
                &io(None, Some(handle(9, 512, 0, format))),
            )
            .expect("output plans");
            assert_eq!(plan.output_format, expected, "format {format:?}");
        }
    }

    #[test]
    fn explicit_output_format_is_never_folded() {
        let data = vec![0u8; 128];
        let mut p = params(8, 8, &data);
        p.output_format = OutputFormat::PackedRgb;
        let plan = plan_io_mapping(
            &p,
            &io(None, Some(handle(9, 512, 0, FrameFormat::Rgba8888))),
        )
        .expect("explicit format plans");
        assert_eq!(plan.output_format, None);
    }

    #[test]
    fn fold_params_carries_fields_and_overrides_the_io_ones() {
        let data = vec![0u8; 8 * 8 * 2];
        let mut p = params(8, 8, &data);
        p.sensor_max = 2048.0;
        p.target_width = 16;
        p.bayer_pattern = 2;
        p.output_format = OutputFormat::PackedRgb;
        p.timestamp_ns = 99;
        let new_buf = vec![1u8; 128];
        let mut byte = 0u8;
        let folded = fold_params(
            &p,
            &new_buf,
            Some((&mut byte as *mut u8, 1)),
            OutputFormat::Rgba,
        );
        // Carried through unchanged.
        assert_eq!(folded.width, 8);
        assert_eq!(folded.height, 8);
        assert_eq!(folded.stride_width, 8);
        assert_eq!(folded.input_row_stride, 16);
        assert_eq!(folded.sensor_max, 2048.0);
        assert_eq!(folded.target_width, 16);
        assert_eq!(folded.target_height, 8);
        assert_eq!(folded.bayer_pattern, 2);
        assert_eq!(folded.timestamp_ns, 99);
        assert_eq!(folded.tone_params.contrast, p.tone_params.contrast);
        assert!(folded.isp_params.is_none());
        assert!(folded.lsc_gains.is_none());
        assert!(folded.warp_grid.is_none());
        assert!(folded.input_ahb.is_none());
        assert!(folded.output_ahb.is_none());
        assert!(folded.output_buffer.is_none());
        // Overridden by the io fold.
        assert_eq!(folded.buf, &new_buf[..]);
        let (ptr, len) = folded.input_buffer.expect("io input binding");
        assert_eq!(len, 1);
        assert_eq!(ptr as usize, &byte as *const u8 as usize);
        assert_eq!(folded.output_format, OutputFormat::Rgba);
    }

    #[test]
    fn repack_tight_rows_copies_rows_and_skips_padding() {
        // Two rows of 4 B data at stride 8: the padding bytes must not land
        // in the tight buffer.
        let src: Vec<u8> = (0..16u8).collect();
        let out = repack_tight_rows(&src, 2, 4, 8);
        assert_eq!(out, vec![0, 1, 2, 3, 8, 9, 10, 11]);
    }

    #[test]
    fn repack_tight_rows_tight_stride_is_a_prefix() {
        let src: Vec<u8> = (0..12u8).collect();
        let out = repack_tight_rows(&src, 3, 4, 4);
        assert_eq!(out, src);
    }

    #[test]
    fn repack_tight_rows_zero_rows_is_empty() {
        assert!(repack_tight_rows(&[1, 2, 3], 0, 4, 8).is_empty());
    }

    #[test]
    fn io_fd_mapping_reads_the_memfd() {
        let data: Vec<u8> = (0..64u32).map(|i| (i * 7 % 251) as u8).collect();
        let buffer = IspIoBuffer::memfd(&data, IoLayout::default()).expect("memfd");
        {
            let mapping = IoFdMapping::map(buffer.fd, buffer.len).expect("map");
            // SAFETY: the mapping owns the bytes until it drops at the block end.
            let mapped = unsafe { std::slice::from_raw_parts(mapping.ptr, mapping.len) };
            assert_eq!(mapped, &data[..]);
        }
        // SAFETY: the test owns the fd (it created the memfd) and the mapping
        // is gone.
        unsafe { libc::close(buffer.fd) };
    }

    #[test]
    fn io_fd_mapping_rejects_a_dead_fd() {
        let error = IoFdMapping::map(-1, 64).expect_err("mmap of a dead fd fails");
        assert!(matches!(error, IspError::Memory(_)), "got {error:?}");
    }

    #[test]
    fn pwrite_all_writes_the_memfd_from_offset_zero() {
        let data: Vec<u8> = (0..128u32).map(|i| (i * 11 % 199) as u8).collect();
        // An empty memfd: the pwrite extends it (shmem write semantics).
        let buffer = IspIoBuffer::memfd(&[], IoLayout::default()).expect("memfd");
        pwrite_all(buffer.fd, &data).expect("pwrite");
        let mut back = vec![0u8; data.len()];
        // SAFETY: pread reads the fd at offset 0 without closing it — the
        // procfs-reopen path is EPERM on Android/Termux, and cam-types' own
        // isp_io tests read back the same way.
        let read = unsafe {
            libc::pread(
                buffer.fd,
                back.as_mut_ptr() as *mut libc::c_void,
                back.len(),
                0,
            )
        };
        assert_eq!(read as usize, data.len());
        assert_eq!(back, data);
        // SAFETY: the test owns the fd.
        unsafe { libc::close(buffer.fd) };
    }

    #[test]
    fn pwrite_all_rejects_a_dead_fd() {
        let error = pwrite_all(-1, &[1, 2, 3]).expect_err("pwrite to a dead fd fails");
        assert!(matches!(error, IspError::Io(_)), "got {error:?}");
    }

    #[test]
    fn fold_with_a_mapped_memfd_feeds_the_handle_bytes() {
        // The executor's shape without MNN: plan -> map -> fold, and the
        // folded `buf` is exactly the handle's bytes.
        let data: Vec<u8> = (0..128u32).map(|i| (i * 7 % 251) as u8).collect();
        let buffer = IspIoBuffer::memfd(&data, IoLayout::default()).expect("memfd");
        let tight = vec![0u8; 128];
        let p = params(8, 8, &tight);
        let plan = plan_io_mapping(&p, &io(Some(buffer), None)).expect("host input plans");
        assert_eq!(plan.input, Some(IoInputRoute::MapTight));
        let mapping = IoFdMapping::map(buffer.fd, buffer.len).expect("map");
        // SAFETY: the mapping owns the bytes until it drops below.
        let mapped = unsafe { std::slice::from_raw_parts(mapping.ptr, mapping.len) };
        let folded = fold_params(
            &p,
            mapped,
            Some((mapping.ptr, mapping.len)),
            p.output_format,
        );
        assert_eq!(folded.buf, &data[..]);
        drop(mapping);
        // SAFETY: the test owns the fd.
        unsafe { libc::close(buffer.fd) };
    }
}
