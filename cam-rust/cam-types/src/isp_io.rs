//! Zero-copy I/O buffer foundation types.
//!
//! Pure data types: no platform dependencies and no complex logic.
//! `IspIoBuffer` is a platform-agnostic handle describing a memory region the
//! ISP engine may read or write. The handle is uniformly **fd-based**: `fd`
//! is a dma-buf fd (`IoBacking::Device`, the GPU zero-copy path) or a memfd
//! (`IoBacking::Host`, mmap/CPU access). A memfd is the same fd-handle family
//! as dma-buf minus its ioctls, so dma-buf ioctls must never be attempted on
//! one; `IoBacking` is the sole engine branch. The GPU cannot use mmap/memfd
//! directly — dma-buf fd import is the zero-copy path — so external raw
//! mmap/pointer buffers are memfd-ified at the boundary
//! ([`IspIoBuffer::memfd`], which logs every conversion) and the engine only
//! ever sees an fd.
//!
//! The core types stay dependency-free (std only) so the module compiles on
//! host/linux as well as Android; the memfd boundary constructor is
//! libc-gated (linux/android). [`IspIo`] pairs the input and output handles
//! for one frame; engines adopt it incrementally, starting with Burn.

use crate::FrameFormat;
use crate::SyncFenceToken;

/// Where the memory lives: host (memfd, CPU/mmap access) or device (dma-buf,
/// zero-copy eligible). THE sole engine branch: `Device` = dma-buf → GPU
/// import; `Host` = memfd → mmap/CPU (never dma-buf ioctls).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum IoBacking {
    /// memfd-backed: mmap/CPU access; dma-buf ioctls do NOT apply.
    #[default]
    Host,
    /// dma-buf-backed: zero-copy eligible, the engine can import it on its
    /// own GPU device.
    Device,
}

/// Dimensions + stride + format for the memory region.
///
/// The engine interprets these per its graph input contract (plane layout,
/// pixel packing, etc.). Reuses `cam_types::FrameFormat`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IoLayout {
    pub width: u32,
    pub height: u32,
    /// Row stride in bytes (`0` = tightly packed).
    pub stride: u32,
    pub format: FrameFormat,
}

impl Default for IoLayout {
    fn default() -> Self {
        Self {
            width: 0,
            height: 0,
            stride: 0,
            format: FrameFormat::RawSensor,
        }
    }
}

/// A zero-copy-capable I/O buffer handle, one type for input and output.
///
/// The handle IS an fd (the flat, fd-only simplification of the earlier
/// `IoMem` enum): memfd and dma-buf are the same fd-handle family, so the
/// buffer collapses to `{fd, len}` + layout + backing + fences. Carried by
/// [`IspIo`] beside `ProcessParams`; `None` preserves the existing
/// byte-identical path. `backing` selects the path at the engine:
/// `Host` (memfd) falls back to today's memcpy behavior, `Device` (dma-buf)
/// opts into zero copy.
///
/// The acquire/release fence tokens (`SyncFenceToken`, reused from cam-types)
/// order producer/consumer access: the engine waits `acquire` before reading
/// input and signals `release` when output is consumable.
///
/// # fd ownership
///
/// `IspIoBuffer` is a non-owning `Copy` handle (same contract as
/// `SyncFenceToken`): the producer — the boundary side that created the
/// memfd/dma-buf, or the caller of [`IspIoBuffer::memfd`] — owns the fd and
/// closes it when the buffer is no longer in use.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IspIoBuffer {
    /// dma-buf fd (`IoBacking::Device`) or memfd (`IoBacking::Host`) — the
    /// universal handle. Both fd families start at offset 0; an offset can be
    /// re-added here if a case ever needs it.
    pub fd: i32,
    /// Buffer extent in bytes.
    pub len: usize,
    /// Dimensions/stride/format of the region.
    pub layout: IoLayout,
    /// `Device` = dma-buf → GPU import; `Host` = memfd → mmap/CPU.
    pub backing: IoBacking,
    pub acquire: SyncFenceToken,
    pub release: SyncFenceToken,
}

impl Default for IspIoBuffer {
    fn default() -> Self {
        Self {
            // Placeholder only: a default handle is never a live buffer —
            // `IspIo::default()`/`None` (or `len == 0`) is the "absent"
            // signal engines branch on.
            fd: 0,
            len: 0,
            layout: IoLayout::default(),
            backing: IoBacking::default(),
            acquire: SyncFenceToken::NONE,
            release: SyncFenceToken::NONE,
        }
    }
}

impl IspIoBuffer {
    /// memfd-ify a caller-supplied host buffer at the API boundary.
    ///
    /// Creates a memfd, writes `data` into it, and returns a `Host`-backed
    /// [`IspIoBuffer`] carrying the memfd fd. This is the boundary
    /// normalization the design describes
    /// (docs/isp/20261220-unified-zero-copy-api-design.md §3): external raw
    /// mmap/pointer buffers are memfd-ified here (with a copy) so the engine
    /// only ever sees an fd. The copy is acceptable — the host path copies
    /// into the engine tensor anyway — and **logged** (one line per
    /// conversion: size + "mmap→memfd"), so a copied host buffer is
    /// distinguishable in the field from a true zero-copy dma-buf one.
    ///
    /// The caller owns the returned fd (close it when the buffer is no
    /// longer needed). Available on linux/android (`memfd_create`).
    #[cfg(any(target_os = "linux", target_os = "android"))]
    pub fn memfd(data: &[u8], layout: IoLayout) -> std::io::Result<Self> {
        // uapi flag: close the fd on exec. libc does not export it on
        // linux-gnu, so the stable value is spelled out here.
        const MFD_CLOEXEC: libc::c_uint = 1;

        let name = c"softisp";
        // SAFETY: `name` is NUL-terminated; the kernel copies it.
        let fd = unsafe { memfd_create(name.as_ptr(), MFD_CLOEXEC) };
        if fd < 0 {
            return Err(std::io::Error::last_os_error());
        }
        // SAFETY: `fd` is a fresh memfd; `data` lives for the call.
        let mut written = 0usize;
        while written < data.len() {
            let n = unsafe {
                libc::write(
                    fd,
                    data.as_ptr().wrapping_add(written) as *const libc::c_void,
                    data.len() - written,
                )
            };
            if n < 0 {
                let error = std::io::Error::last_os_error();
                if error.raw_os_error() == Some(libc::EINTR) {
                    continue;
                }
                // SAFETY: `fd` is ours; close it so a failed copy leaks nothing.
                unsafe { libc::close(fd) };
                return Err(error);
            }
            if n == 0 {
                // SAFETY: as above.
                unsafe { libc::close(fd) };
                return Err(std::io::Error::new(
                    std::io::ErrorKind::WriteZero,
                    "memfd write made no progress",
                ));
            }
            written += n as usize;
        }
        log::info!(
            "isp_io: boundary copy mmap→memfd: {} bytes (Host-backed IspIoBuffer, fd {fd})",
            data.len()
        );
        Ok(Self {
            fd,
            len: data.len(),
            layout,
            backing: IoBacking::Host,
            acquire: SyncFenceToken::NONE,
            release: SyncFenceToken::NONE,
        })
    }
}

/// `memfd_create` preferring the C library's exported symbol, falling back to
/// the raw syscall.
///
/// A direct `libc::memfd_create` link reference fails on Android API<30 stubs
/// (bionic exports it only from API 30) even though the device kernel has the
/// syscall, which breaks every test binary that touches this module. Resolving
/// the symbol at runtime keeps bionic's implementation when it is present
/// while still linking everywhere; the syscall (Linux >= 3.17) is the fallback.
///
/// # Safety
/// `name` must be a valid NUL-terminated string for the duration of the call.
#[cfg(any(target_os = "linux", target_os = "android"))]
unsafe fn memfd_create(name: *const libc::c_char, flags: libc::c_uint) -> libc::c_int {
    type MemfdCreate = unsafe extern "C" fn(*const libc::c_char, libc::c_uint) -> libc::c_int;
    // SAFETY: RTLD_DEFAULT searches the already-loaded objects for the symbol;
    // a non-null result is a function with the libc signature.
    let symbol = unsafe { libc::dlsym(libc::RTLD_DEFAULT, c"memfd_create".as_ptr()) };
    if !symbol.is_null() {
        let create: MemfdCreate = unsafe { std::mem::transmute(symbol) };
        return unsafe { create(name, flags) };
    }
    // SAFETY: the kernel reads the NUL-terminated name during the call only.
    unsafe { libc::syscall(libc::SYS_memfd_create, name, flags) as libc::c_int }
}

/// The input/output pair of [`IspIoBuffer`] handles for one frame.
///
/// Travels beside `ProcessParams` rather than inside it: the params struct is
/// an exhaustive cross-crate literal contract, so the zero-copy handles enter
/// through a separate argument and engines adopt them incrementally.
/// `Default` is the empty pair, which keeps every engine's existing path.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct IspIo {
    pub input: Option<IspIoBuffer>,
    pub output: Option<IspIoBuffer>,
}

impl IspIo {
    /// Whether neither side carries a buffer (the legacy path).
    pub fn is_empty(&self) -> bool {
        self.input.is_none() && self.output.is_none()
    }
}

// Shared fd mapping + validation helpers for the engine io folds.
// `IoFdMapping` maps an io fd for the duration of a frame (munmap on drop);
// `validate_io_handle` is the shared dead-handle guard (empty extent, default
// fd, claimed length past what the fd backs) used by every engine before any
// mmap. Both are the unified home for code that was previously duplicated in
// cam-burn's `io_mapped_params`/`map_io_fd` and cam-isp's `mnn_io_plan`;
// engines wrap the mmap error into their own `IspError::Memory` message. The
// handle type itself (`IspIoBuffer`) stays backing-agnostic: validation never
// branches on `IoBacking`, so Host (memfd) and Device (dma-buf) are checked by
// the same fd-only rule.

/// A CPU mapping of one io fd, munmap'd on drop.
///
/// The fd-only API hands the engine an fd; engines whose legacy fields are
/// pointer+length (Burn's `input_buffer`/`output_buffer`/`*_ahb`) map the fd
/// for the frame and own the mapping for the `process_with_io` call. The
/// producer owns the fd itself (same contract as [`SyncFenceToken`]).
///
/// The fd-only handle itself is platform-agnostic; `mmap`/`munmap` are the
/// unix backing (libc provides them on all unix targets cam-types compiles on).
#[derive(Debug)]
pub struct IoFdMapping {
    /// The mapping's base. Raw so callers can derive slices without borrowing
    /// the guard — the guard moves into the engine's option slot.
    pub ptr: *mut u8,
    /// The mapping's length in bytes.
    pub len: usize,
}

impl IoFdMapping {
    /// Map `len` bytes of `fd` read/write + shared.
    ///
    /// Read/write mirrors Burn: the input side only reads, but a WRITE
    /// mapping costs nothing and keeps the guard compatible with any in-place
    /// use. The producer owns `fd` and keeps it open for the frame, so the
    /// mapping stays valid. A failed mmap surfaces as [`crate::error::IspError::Memory`].
    pub fn map(fd: i32, len: usize) -> crate::error::IspResult<Self> {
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
            return Err(crate::error::IspError::Memory(format!(
                "io fd {fd} mmap failed: {}",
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

/// Size of the object behind `fd`, per `fstat`.
///
/// `None` when the fd cannot be stat'd; `0` for objects that report no size
/// (dma-buf fds typically report `st_size` 0). Both skip the length guard,
/// since only a positive size can prove a claimed `len` too large.
pub fn io_fd_size(fd: i32) -> Option<u64> {
    // SAFETY: `fstat` only writes into `stat`; any fd value is valid input.
    let mut stat: libc::stat = unsafe { std::mem::zeroed() };
    let rc = unsafe { libc::fstat(fd, &mut stat) };
    if rc != 0 {
        return None;
    }
    u64::try_from(stat.st_size).ok()
}

/// Fold a layout stride into an unset `input_row_stride`: the layout's row
/// pitch is adopted only when the caller left the stride unset (`0`); an
/// explicit caller value always wins.
pub fn fold_input_row_stride(current: u32, layout_stride: u32) -> u32 {
    if current == 0 && layout_stride > 0 {
        layout_stride
    } else {
        current
    }
}

/// Reject a handle that cannot be a live I/O buffer before any fd is mapped:
/// zero extent, a default/placeholder fd (`<= 0`), or a claimed length the fd
/// cannot back (a mapping past the object's end SIGBUSes on first touch).
///
/// This is the shared dead-handle guard used by every engine's io fold; it
/// keeps the engines honest (a failed mmap would otherwise surface as a
/// SIGBUS on first touch rather than a clear error). The fd-size guard skips
/// when `fstat` cannot report a size. Validation never branches on
/// `IoBacking`: Host (memfd) and Device (dma-buf) are checked by the same
/// fd-only rule.
pub fn validate_io_handle(side: &str, buffer: &IspIoBuffer) -> crate::error::IspResult<()> {
    if buffer.len == 0 {
        return Err(crate::error::IspError::InvalidInput(format!(
            "IspIo {side} buffer is empty"
        )));
    }
    if buffer.fd <= 0 {
        return Err(crate::error::IspError::InvalidInput(format!(
            "IspIo {side} buffer has fd {}: a default handle (fd 0) is never a live buffer",
            buffer.fd
        )));
    }
    if let Some(size) = io_fd_size(buffer.fd) {
        if size > 0 && buffer.len as u64 > size {
            return Err(crate::error::IspError::InvalidInput(format!(
                "IspIo {side} buffer is {} bytes but fd {} backs only {size}",
                buffer.len, buffer.fd
            )));
        }
    }
    Ok(())
}

#[cfg(all(test, any(target_os = "linux", target_os = "android")))]
mod tests {
    use super::*;

    /// The boundary helper writes the bytes into a fresh memfd and marks the
    /// handle `Host`; the bytes read back through the procfs fd reopen (the
    /// same route the engines use) are identical.
    #[test]
    fn memfd_io_buffer_writes_the_bytes_and_marks_host() {
        let data: Vec<u8> = (0..64u32).map(|i| (i * 7 % 251) as u8).collect();
        let io = IspIoBuffer::memfd(&data, IoLayout::default()).expect("memfd");
        assert!(io.fd >= 0, "memfd_create failed");
        assert_eq!(io.len, data.len());
        assert_eq!(io.backing, IoBacking::Host);
        assert_eq!(io.acquire, SyncFenceToken::NONE);
        assert_eq!(io.release, SyncFenceToken::NONE);

        // Read back with `pread` DIRECTLY (not a procfs reopen —
        // `/proc/self/fd` is permission-denied on Android/Termux; pread reads
        // the fd at offset 0 without closing it).
        let mut back = vec![0u8; io.len];
        let read = unsafe { libc::pread(io.fd, back.as_mut_ptr() as *mut libc::c_void, io.len, 0) };
        assert!(read >= 0, "pread memfd failed");
        assert_eq!(read as usize, data.len());
        assert_eq!(back, data);
    }

    /// An empty buffer still yields a valid Host handle (len 0); engines
    /// reject it at their own seam — the boundary helper only normalizes.
    #[test]
    fn memfd_io_buffer_accepts_an_empty_slice() {
        let io = IspIoBuffer::memfd(&[], IoLayout::default()).expect("memfd");
        assert_eq!(io.len, 0);
        assert_eq!(io.backing, IoBacking::Host);
    }

    /// The layout stride is adopted only when `input_row_stride` is unset (0);
    /// an explicit caller value always wins, and a layout without a stride
    /// leaves the unset value at 0.
    #[test]
    fn fold_input_row_stride_adopts_only_when_unset() {
        assert_eq!(fold_input_row_stride(0, 24), 24);
        assert_eq!(fold_input_row_stride(20, 24), 20);
        assert_eq!(fold_input_row_stride(0, 0), 0);
        assert_eq!(fold_input_row_stride(16, 0), 16);
    }

    /// `validate_io_handle` is the shared dead-handle guard: empty extent,
    /// default/placeholder fd, and a claimed length past what the fd backs are
    /// all rejected before any mmap; a live handle passes.
    #[test]
    fn validate_io_handle_rejects_dead_handles() {
        let live = IspIoBuffer::memfd(&[0u8; 64], IoLayout::default()).expect("memfd");
        let live_fd = live.fd;

        // Empty extent.
        let empty = IspIoBuffer {
            len: 0,
            ..IspIoBuffer::default()
        };
        assert!(validate_io_handle("input", &empty).is_err());

        // Default/placeholder fd.
        let placeholder = IspIoBuffer {
            fd: 0,
            len: 64,
            ..IspIoBuffer::default()
        };
        assert!(validate_io_handle("input", &placeholder).is_err());

        // Claimed length past what the fd backs.
        let lying = IspIoBuffer {
            fd: live_fd,
            len: 256,
            ..IspIoBuffer::default()
        };
        assert!(validate_io_handle("input", &lying).is_err());

        // A live Host handle passes (validation is backing-agnostic).
        assert!(validate_io_handle("input", &live).is_ok());

        // A live Device handle passes the same guard (zero-copy admission is
        // the engine's decision, not the guard's).
        let device = IspIoBuffer {
            fd: live_fd,
            backing: IoBacking::Device,
            ..live
        };
        assert!(validate_io_handle("input", &device).is_ok());

        // SAFETY: the test owns the fd.
        unsafe { libc::close(live_fd) };
    }

    /// `IoFdMapping::map` maps a memfd's bytes and `Drop` munmaps it; the
    /// mapped bytes read back exactly what was written.
    #[test]
    fn io_fd_mapping_maps_and_unmaps_the_memfd() {
        let data: Vec<u8> = (0..64u32).map(|i| (i * 7 % 251) as u8).collect();
        let buffer = IspIoBuffer::memfd(&data, IoLayout::default()).expect("memfd");
        let mapping = IoFdMapping::map(buffer.fd, buffer.len).expect("map");
        // SAFETY: the mapping owns the bytes until it drops at the block end.
        let mapped = unsafe { std::slice::from_raw_parts(mapping.ptr, mapping.len) };
        assert_eq!(mapped, &data[..]);
        assert_eq!(mapping.len, data.len());
        drop(mapping);
        // SAFETY: the test owns the fd and the mapping is gone.
        unsafe { libc::close(buffer.fd) };
    }

    /// `io_fd_size` reports the object's extent and `None` for a dead fd.
    #[test]
    fn io_fd_size_reports_extent_and_none_for_dead_fd() {
        let buffer = IspIoBuffer::memfd(&[0u8; 64], IoLayout::default()).expect("memfd");
        assert_eq!(io_fd_size(buffer.fd), Some(64));
        assert_eq!(io_fd_size(i32::MAX), None);
        // SAFETY: the test owns the fd.
        unsafe { libc::close(buffer.fd) };
    }
}
