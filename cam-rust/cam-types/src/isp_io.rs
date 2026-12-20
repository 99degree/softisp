//! Zero-copy I/O buffer foundation types.
//!
//! Pure data types: no platform dependencies and no complex logic.
//! `IspIoBuffer` is a platform-agnostic handle describing a memory region the
//! ISP engine may read or write, with a backing hint (`Host` = engine copies,
//! `Device` = zero-copy eligible) and acquire/release sync-fence tokens.
//!
//! This module is intentionally dependency-free (std only) so it compiles on
//! host/linux as well as Android. [`IspIo`] pairs the input and output handles
//! for one frame; engines adopt it incrementally, starting with Burn.

use crate::FrameFormat;
use crate::SyncFenceToken;

/// A reference to a piece of memory, address- or fd-based, with no lifetime.
///
/// Addresses are `usize` (not raw pointers) so the type stays
/// platform-agnostic and lifetime-free: the same type compiles on host,
/// Linux V4L2 (dma-buf fd) and Android camera (AHB pointer).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum IoMem {
    /// A plain address + length (AHB mmap pointer, host slice, etc.).
    Ptr { addr: usize, len: usize },
    /// A dma-buf / ion fd with an offset and length.
    Fd { fd: i32, offset: usize, len: usize },
}

// `#[default]` is only allowed on unit enum variants, so `Ptr` (a struct
// variant) needs a manual impl.
impl Default for IoMem {
    fn default() -> Self {
        Self::Ptr { addr: 0, len: 0 }
    }
}

/// Where the memory lives: host (engine copies) or device (zero-copy eligible).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum IoBacking {
    /// Not device-resident: the engine memcpy's into/out of its own tensor.
    #[default]
    Host,
    /// Device-resident: zero-copy eligible, the engine can bind it directly.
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
/// Carried by [`IspIo`] beside `ProcessParams`; `None` preserves the existing
/// byte-identical path. `backing` selects the path at the engine:
/// `Host` falls back to today's memcpy behavior, `Device` opts into zero copy.
///
/// The acquire/release fence tokens (`SyncFenceToken`, reused from cam-types)
/// order producer/consumer access: the engine waits `acquire` before reading
/// input and signals `release` when output is consumable.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IspIoBuffer {
    /// The primary handle: the device handle for `Device` backing, the host
    /// address for `Host` backing.
    pub mem: IoMem,
    /// Optional CPU mapping of the same memory when `mem` is a device handle.
    ///
    /// An AHB carries both a device handle and an mmap address: `mem` is the
    /// handle and `mapping` is the address the CPU can read/write. `None` (the
    /// default) keeps the single-address contract; constructors using
    /// `..Default::default()` are unaffected.
    pub mapping: Option<IoMem>,
    pub layout: IoLayout,
    pub backing: IoBacking,
    pub acquire: SyncFenceToken,
    pub release: SyncFenceToken,
}

impl Default for IspIoBuffer {
    fn default() -> Self {
        Self {
            mem: IoMem::default(),
            mapping: None,
            layout: IoLayout::default(),
            backing: IoBacking::default(),
            acquire: SyncFenceToken::NONE,
            release: SyncFenceToken::NONE,
        }
    }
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
