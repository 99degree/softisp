//! Anonymous memory-mapped buffers for frame-sized host data.
//!
//! Multi-megabyte per-frame buffers (RAW16 frames, warp grids, de-interleave
//! staging) live in anonymous `mmap` mappings instead of the allocator. On
//! Android the native heap (scudo) keeps freed large chunks quarantined, so
//! churning 10-40 MB buffers every frame inflates RSS; an anonymous mapping
//! goes straight back to the kernel on drop.
//!
//! AHB/GPU buffers (`AHardwareBuffer`, Vulkan/wgpu allocations) are a separate
//! contract and stay with their owners; this type only covers the host copies.

use std::io;
use std::marker::PhantomData;
use std::ops::{Deref, DerefMut};
use std::sync::Arc;

use memmap2::MmapMut;

const PAGE_SIZE: usize = 4096;

fn map_anon(bytes: usize) -> io::Result<MmapMut> {
    // Round up to 4096, the smallest page size of any supported device; the
    // kernel rounds the mapping up further on larger-page devices. Anonymous
    // pages are zero-filled by the kernel, so no explicit clear is needed.
    let len = bytes
        .max(PAGE_SIZE)
        .checked_next_multiple_of(PAGE_SIZE)
        .ok_or_else(|| io::Error::new(io::ErrorKind::InvalidInput, "MmapVec length overflow"))?;
    let map = MmapMut::map_anon(len)?;
    debug_assert!(map.len() >= bytes);
    Ok(map)
}

mod sealed {
    pub trait Sealed: Copy + Send + 'static {}

    macro_rules! impl_sealed {
        ($($ty:ty),* $(,)?) => {
            $(impl Sealed for $ty {})*
        };
    }

    impl_sealed!(u8, i8, u16, i16, u32, i32, u64, i64, usize, isize, f32, f64);
}

/// Element type that can be stored in a [`MmapVec`].
///
/// Sealed to primitive integer/float types: this guarantees every bit pattern
/// in the mapping is a valid value of `T` (no references, no `NonZero`) and
/// that `T`'s alignment never exceeds the mapping's page alignment.
pub trait Pod: sealed::Sealed {}

impl<T: sealed::Sealed> Pod for T {}

/// A typed slice stored in an anonymous mapping.
///
/// `T` must be a [`Pod`] element: the mapping is page-aligned for element
/// access and zero-filled when created.
pub struct MmapVec<T> {
    map: Option<MmapMut>,
    len: usize,
    _marker: PhantomData<T>,
}

impl<T> Default for MmapVec<T> {
    fn default() -> Self {
        Self::empty()
    }
}

impl<T> std::fmt::Debug for MmapVec<T> {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        f.debug_struct("MmapVec")
            .field("len", &self.len)
            .field("capacity_bytes", &self.capacity_bytes())
            .finish()
    }
}

impl<T> MmapVec<T> {
    /// An empty buffer with no mapping.
    pub const fn empty() -> Self {
        Self {
            map: None,
            len: 0,
            _marker: PhantomData,
        }
    }

    /// Logical number of elements.
    pub fn len(&self) -> usize {
        self.len
    }

    /// Whether the buffer holds no elements.
    pub fn is_empty(&self) -> bool {
        self.len == 0
    }

    /// Bytes in the backing mapping (0 when there is no mapping).
    pub fn capacity_bytes(&self) -> usize {
        self.map.as_ref().map_or(0, |map| map.len())
    }
}

impl<T: Pod> MmapVec<T> {
    /// Allocate a zero-filled buffer of `len` elements.
    pub fn zeroed(len: usize) -> io::Result<Self> {
        let mut buffer = Self::empty();
        buffer.ensure(len)?;
        Ok(buffer)
    }

    /// Copy `values` into a new mapping.
    pub fn from_slice(values: &[T]) -> io::Result<Self> {
        let mut buffer = Self::empty();
        buffer.ensure(values.len())?;
        buffer.as_mut_slice().copy_from_slice(values);
        Ok(buffer)
    }

    /// Set the logical length, growing the mapping when it is too small.
    ///
    /// Contents are preserved while the existing mapping is large enough; a
    /// reallocation produces a fresh zero-filled mapping. On error the buffer
    /// keeps its previous mapping and length.
    pub fn ensure(&mut self, len: usize) -> io::Result<()> {
        let size = std::mem::size_of::<T>();
        if size == 0 {
            return Err(io::Error::new(
                io::ErrorKind::InvalidInput,
                "MmapVec does not support zero-sized elements",
            ));
        }
        let bytes = len.checked_mul(size).ok_or_else(|| {
            io::Error::new(io::ErrorKind::InvalidInput, "MmapVec length overflow")
        })?;
        if self.capacity_bytes() < bytes {
            // Map the replacement first: a failed allocation leaves the
            // previous mapping (and its contents) intact.
            let map = map_anon(bytes)?;
            self.map = Some(map);
        }
        self.len = len;
        Ok(())
    }

    pub fn as_slice(&self) -> &[T] {
        match &self.map {
            Some(map) if self.len > 0 => {
                // SAFETY: the mapping is page-aligned, zero-initialised and
                // owned for its lifetime; `len` elements fit the mapping.
                unsafe { std::slice::from_raw_parts(map.as_ptr().cast::<T>(), self.len) }
            }
            _ => &[],
        }
    }

    pub fn as_mut_slice(&mut self) -> &mut [T] {
        let len = self.len;
        match &mut self.map {
            Some(map) if len > 0 => {
                // SAFETY: as above; the exclusive borrow of `self` keeps the
                // mapping alive and unaliased for the returned slice.
                unsafe { std::slice::from_raw_parts_mut(map.as_mut_ptr().cast::<T>(), len) }
            }
            _ => {
                // SAFETY: a zero-length slice may use the aligned dangling pointer.
                unsafe {
                    std::slice::from_raw_parts_mut(std::ptr::NonNull::<T>::dangling().as_ptr(), 0)
                }
            }
        }
    }
}

impl<T: Pod> Deref for MmapVec<T> {
    type Target = [T];

    fn deref(&self) -> &[T] {
        self.as_slice()
    }
}

impl<T: Pod> DerefMut for MmapVec<T> {
    fn deref_mut(&mut self) -> &mut [T] {
        self.as_mut_slice()
    }
}

impl<T: Pod> MmapVec<T> {
    /// Consume the buffer as shared `Bytes` without copying.
    ///
    /// The mapping stays alive as the byte owner and is unmapped when the last
    /// `Bytes` handle is dropped.
    pub fn into_bytes(self) -> bytes::Bytes {
        if self.len == 0 || self.map.is_none() {
            return bytes::Bytes::new();
        }
        bytes::Bytes::from_owner(self)
    }
}

impl<T: Pod> AsRef<[u8]> for MmapVec<T> {
    fn as_ref(&self) -> &[u8] {
        let slice = self.as_slice();
        // SAFETY: plain-old-data elements form a contiguous byte range of
        // `size_of_val` bytes that lives as long as the slice.
        unsafe {
            std::slice::from_raw_parts(slice.as_ptr().cast::<u8>(), std::mem::size_of_val(slice))
        }
    }
}

/// A refcounted handle to a [`MmapVec`] mapping.
///
/// [`MmapVec::into_bytes`] transfers the mapping to its `Bytes` owner, so a
/// producer that wants to keep writing the same mapping must share it
/// instead. Clone a `SharedMmapVec` into `Bytes` while keeping one handle:
/// the mapping is writable again only after every handed-out handle is
/// dropped, proven by [`Self::try_as_mut_slice`] returning `None` until then.
pub struct SharedMmapVec<T> {
    inner: Arc<SharedInner<T>>,
}

struct SharedInner<T> {
    map: Option<MmapMut>,
    len: usize,
    _marker: PhantomData<T>,
}

impl<T> Clone for SharedMmapVec<T> {
    fn clone(&self) -> Self {
        Self {
            inner: Arc::clone(&self.inner),
        }
    }
}

impl<T> SharedMmapVec<T> {
    /// Logical number of elements.
    pub fn len(&self) -> usize {
        self.inner.len
    }

    /// Whether the buffer holds no elements.
    pub fn is_empty(&self) -> bool {
        self.inner.len == 0
    }

    /// Bytes in the backing mapping (0 when there is no mapping).
    pub fn capacity_bytes(&self) -> usize {
        self.inner.map.as_ref().map_or(0, |map| map.len())
    }
}

impl<T: Pod> SharedMmapVec<T> {
    /// Read-only element slice.
    pub fn as_slice(&self) -> &[T] {
        match &self.inner.map {
            Some(map) if self.inner.len > 0 => {
                // SAFETY: the mapping is page-aligned, zero-initialised and
                // kept alive by `inner`; `len` elements fit it.
                unsafe { std::slice::from_raw_parts(map.as_ptr().cast::<T>(), self.inner.len) }
            }
            _ => &[],
        }
    }

    /// Mutable element slice, or `None` while another handle still shares the
    /// mapping (e.g. a `Bytes` owner handed to an in-flight upload).
    pub fn try_as_mut_slice(&mut self) -> Option<&mut [T]> {
        let inner = Arc::get_mut(&mut self.inner)?;
        let len = inner.len;
        match inner.map.as_mut() {
            Some(map) if len > 0 => {
                // SAFETY: sole ownership is proven by `get_mut`; the slice
                // covers `len` elements inside the mapping.
                Some(unsafe { std::slice::from_raw_parts_mut(map.as_mut_ptr().cast::<T>(), len) })
            }
            _ => Some(&mut []),
        }
    }

    /// Consume the handle as shared `Bytes` without copying.
    ///
    /// The mapping stays alive as the byte owner until the last handle (this
    /// `Bytes` and any [`SharedMmapVec`] clones) is dropped.
    pub fn into_bytes(self) -> bytes::Bytes
    where
        T: Send + Sync + 'static,
    {
        if self.inner.len == 0 || self.inner.map.is_none() {
            return bytes::Bytes::new();
        }
        bytes::Bytes::from_owner(self)
    }
}

impl<T: Pod> MmapVec<T> {
    /// Convert into a refcounted handle that can be handed to `Bytes` while
    /// retaining write access once it is the sole owner.
    pub fn into_shared(self) -> SharedMmapVec<T> {
        SharedMmapVec {
            inner: Arc::new(SharedInner {
                map: self.map,
                len: self.len,
                _marker: PhantomData,
            }),
        }
    }
}

impl<T: Pod> AsRef<[u8]> for SharedMmapVec<T> {
    fn as_ref(&self) -> &[u8] {
        let slice = self.as_slice();
        // SAFETY: plain-old-data elements form a contiguous byte range.
        unsafe {
            std::slice::from_raw_parts(slice.as_ptr().cast::<u8>(), std::mem::size_of_val(slice))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn empty_has_no_mapping() {
        let buffer = MmapVec::<u16>::empty();
        assert!(buffer.is_empty());
        assert_eq!(buffer.as_slice(), &[]);
        assert_eq!(buffer.capacity_bytes(), 0);
        assert_eq!(buffer.into_bytes().len(), 0);
    }

    #[test]
    fn zeroed_elements_read_as_zero() {
        let buffer = MmapVec::<f32>::zeroed(100).unwrap();
        assert_eq!(buffer.len(), 100);
        assert!(buffer.as_slice().iter().all(|&value| value == 0.0));
        assert!(buffer.capacity_bytes() >= 400);
    }

    #[test]
    fn from_slice_round_trips_bytes() {
        let buffer = MmapVec::<u16>::from_slice(&[0x0102, 0xFF00]).unwrap();
        assert_eq!(buffer.as_slice(), &[0x0102, 0xFF00]);
        let bytes = buffer.into_bytes();
        assert_eq!(bytes.as_ref(), &[0x02, 0x01, 0x00, 0xFF]);
    }

    #[test]
    fn shared_mapping_is_writable_only_when_solely_owned() {
        let mut shared = MmapVec::<i32>::zeroed(4).unwrap().into_shared();
        shared
            .try_as_mut_slice()
            .unwrap()
            .copy_from_slice(&[1, 2, 3, 4]);
        let handed = shared.clone().into_bytes();
        assert!(
            shared.try_as_mut_slice().is_none(),
            "a Bytes handle still references the mapping"
        );
        assert_eq!(handed[..4], 1i32.to_le_bytes()[..]);
        drop(handed);
        shared.try_as_mut_slice().unwrap()[0] = 9;
        assert_eq!(shared.as_slice()[0], 9);
    }

    #[test]
    fn shared_mapping_bytes_round_trip() {
        let shared = MmapVec::<u16>::from_slice(&[0x0102, 0xFF00])
            .unwrap()
            .into_shared();
        assert_eq!(shared.as_slice(), &[0x0102, 0xFF00]);
        assert_eq!(
            shared.clone().into_bytes().as_ref(),
            &[0x02, 0x01, 0x00, 0xFF]
        );
    }

    #[test]
    fn ensure_reuses_a_large_enough_mapping() {
        let mut buffer = MmapVec::<u32>::zeroed(64).unwrap();
        let ptr = buffer.as_slice().as_ptr();
        buffer.ensure(32).unwrap();
        assert_eq!(buffer.len(), 32);
        assert_eq!(buffer.as_slice().as_ptr(), ptr);
        buffer.ensure(4096).unwrap();
        assert_eq!(buffer.len(), 4096);
        assert_eq!(buffer.as_mut_slice().len(), 4096);
    }
}
