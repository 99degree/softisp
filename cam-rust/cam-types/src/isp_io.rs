//! Zero-copy I/O buffer foundation types.
//!
//! Pure additive types: no consumers, no logic, no complex method bodies.
//! `IspIoBuffer` is a platform-agnostic handle describing a memory region the
//! ISP engine may read or write, with a backing hint (`Host` = engine copies,
//! `Device` = zero-copy eligible) and acquire/release sync-fence tokens.
//!
//! This module is intentionally dependency-free (std only) so it compiles on
//! host/linux as well as Android. It is a foundation only: nothing consumes
//! `IspIoBuffer` yet — `ProcessParams` and every engine are left untouched.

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
/// Pass `Option<IspIoBuffer>` through `ProcessParams`; `None` preserves the
/// existing byte-identical path. `backing` selects the path at the engine:
/// `Host` falls back to today's memcpy behavior, `Device` opts into zero copy.
///
/// The acquire/release fence tokens (`SyncFenceToken`, reused from cam-types)
/// order producer/consumer access: the engine waits `acquire` before reading
/// input and signals `release` when output is consumable.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct IspIoBuffer {
    pub mem: IoMem,
    pub layout: IoLayout,
    pub backing: IoBacking,
    pub acquire: SyncFenceToken,
    pub release: SyncFenceToken,
}

impl Default for IspIoBuffer {
    fn default() -> Self {
        Self {
            mem: IoMem::default(),
            layout: IoLayout::default(),
            backing: IoBacking::default(),
            acquire: SyncFenceToken::NONE,
            release: SyncFenceToken::NONE,
        }
    }
}
