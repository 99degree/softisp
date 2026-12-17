//! Mmap-backed frame bytes: the shared payload of pipeline frames.
//!
//! [`FrameBytes`] wraps [`bytes::Bytes`] whose owner is an anonymous mapping
//! ([`MmapVec<u8>`](crate::mmap_buffer::MmapVec)) or, for small frames and
//! tests, a plain heap `Vec`. The mapping backend exists because Android's
//! native allocator (scudo) keeps freed multi-megabyte chunks quarantined:
//! churning 5-40 MB frame buffers every frame inflates RSS, while an
//! anonymous mapping goes straight back to the kernel on drop.
//!
//! `Bytes` adds refcount sharing on top: [`Clone`](FrameBytes::clone) is a
//! refcount bump instead of a multi-megabyte copy (the preview repaint clone
//! becomes free), and [`into_vec`](FrameBytes::into_vec) is the escape hatch
//! for binder/serialization boundaries that need an owned `Vec<u8>`.
//!
//! # Phase status
//!
//! Phase 1 of the `IspFrame.data` → mmap-backed migration: this module is the
//! type only. Consumers (`IspFrame.data`, the staged/decode producers, the
//! anw `LastFrame`/preview path) migrate in later phases per the design brief
//! (`.agent/briefs/ispframe-bytes-design.md`, graduating to `docs/isp/`).
//!
//! # Aliasing
//!
//! There is deliberately no `DerefMut`: frame data is write-once in
//! production, and accidental aliasing writes through a clone are compile
//! errors by design.

use std::io;
use std::ops::Deref;

use bytes::Bytes;

use crate::mmap_buffer::MmapVec;

/// Frame-sized bytes backed by a shared anonymous mapping (or the heap).
///
/// Construct with [`zeroed`](FrameBytes::zeroed) /
/// [`filled`](FrameBytes::filled) for mapping-backed buffers,
/// [`from_mmap`](FrameBytes::from_mmap) to adopt an existing
/// [`MmapVec<u8>`](crate::mmap_buffer::MmapVec) without copying, or
/// `From<Vec<u8>>` for the heap path (tests, small frames).
///
/// `Clone` is shallow: clones share one allocation and drop it together when
/// the last handle goes away. Dereferencing yields the byte slice; an empty
/// value never maps.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct FrameBytes(Bytes);

impl FrameBytes {
    /// A zero-filled frame of `len` bytes in an anonymous mapping.
    ///
    /// Fails only when the kernel refuses the mapping; callers on the
    /// frame-allocation path treat that as OOM.
    pub fn zeroed(len: usize) -> io::Result<Self> {
        Ok(Self(MmapVec::<u8>::zeroed(len)?.into_bytes()))
    }

    /// Adopt an existing mapping without copying.
    pub fn from_mmap(map: MmapVec<u8>) -> Self {
        Self(map.into_bytes())
    }

    /// Test helper: `len` bytes all set to `byte`.
    pub fn filled(len: usize, byte: u8) -> io::Result<Self> {
        let mut map = MmapVec::<u8>::zeroed(len)?;
        map.as_mut_slice().fill(byte);
        Ok(Self::from_mmap(map))
    }

    /// Read-only byte slice.
    ///
    /// Mirrors `Vec::as_slice` so call sites written against the old
    /// `Vec<u8>` frame payload stay source-compatible now that `FrameBytes`
    /// is the canonical frame boundary; `Deref<Target = [u8]>` also yields a
    /// slice, but an explicit accessor keeps `.as_slice()` working where the
    /// deref target's method set does not (e.g. `[u8]` has no `as_slice`).
    pub fn as_slice(&self) -> &[u8] {
        self.0.as_ref()
    }

    /// Owned copy of the contents, for binder/serialization boundaries.
    pub fn into_vec(self) -> Vec<u8> {
        self.0.as_ref().to_vec()
    }
}

impl Default for FrameBytes {
    /// An empty value: dereferences to an empty slice, maps nothing.
    fn default() -> Self {
        Self(Bytes::default())
    }
}

impl From<Vec<u8>> for FrameBytes {
    /// Heap path: keeps the `Vec` allocation, no copy.
    fn from(vec: Vec<u8>) -> Self {
        Self(Bytes::from(vec))
    }
}

impl Deref for FrameBytes {
    type Target = [u8];

    fn deref(&self) -> &[u8] {
        self.0.as_ref()
    }
}

impl AsRef<[u8]> for FrameBytes {
    fn as_ref(&self) -> &[u8] {
        self.0.as_ref()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn from_mmap_round_trips_contents() {
        let map = MmapVec::<u8>::from_slice(&[1, 2, 3, 4]).unwrap();
        let frame = FrameBytes::from_mmap(map);
        assert_eq!(frame.as_ref(), &[1, 2, 3, 4]);
        assert_eq!(frame, FrameBytes::from(vec![1, 2, 3, 4]));
    }

    #[test]
    fn zeroed_reads_as_zeros() {
        let frame = FrameBytes::zeroed(1024).unwrap();
        assert_eq!(frame.len(), 1024);
        assert!(frame.iter().all(|&byte| byte == 0));
    }

    #[test]
    fn filled_writes_the_pattern() {
        let frame = FrameBytes::filled(16, 0x5A).unwrap();
        assert_eq!(frame.len(), 16);
        assert!(frame.iter().all(|&byte| byte == 0x5A));
    }

    #[test]
    fn from_vec_round_trips() {
        let frame = FrameBytes::from(vec![9, 8, 7]);
        assert_eq!(frame.as_ref(), &[9, 8, 7]);
        assert_eq!(frame.as_slice(), &[9, 8, 7]);
        assert_eq!(frame.into_vec(), vec![9, 8, 7]);
    }

    #[test]
    fn clone_shares_the_storage() {
        let original = FrameBytes::zeroed(64).unwrap();
        let clone = original.clone();
        assert_eq!(original.as_ptr(), clone.as_ptr());
        // No DerefMut by design; write through raw slice access to prove the
        // two handles share one allocation.
        // SAFETY: `original` and `clone` keep the mapping alive for the
        // duration of the write; the fill happens while no other handle
        // exposes a live mutable reference to the same bytes.
        unsafe { std::slice::from_raw_parts_mut(original.as_ptr() as *mut u8, original.len()) }
            .fill(0xAB);
        assert!(clone.iter().all(|&byte| byte == 0xAB));
    }

    #[test]
    fn default_is_empty_and_maps_nothing() {
        let frame = FrameBytes::default();
        assert!(frame.is_empty());
        assert_eq!(frame.as_ref(), &[]);
        assert!(frame.into_vec().is_empty());
    }

    #[test]
    fn into_vec_returns_an_owned_copy_equal_to_contents() {
        let frame = FrameBytes::from(vec![1, 2, 3, 4]);
        let kept = frame.clone();
        let owned = frame.into_vec();
        assert_eq!(owned, vec![1, 2, 3, 4]);
        assert_eq!(kept.as_ref(), &owned[..]);
    }
}
