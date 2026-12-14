//! Runtime source for the Burn pipeline model.
//!
//! The default is the generated model with its embedded BurnPack weights. A
//! caller can instead install a serialized payload - optionally in a sealed
//! memfd created at launch - before the engine is built. `BurnPipeline::new`
//! then loads the weights from that payload instead of the `include_bytes!`
//! data, which is the "prepare data, feed it to `build()`" contract without
//! touching the `IspEngine` trait.

use std::sync::{Arc, OnceLock};

/// Serialized model data handed to `build()`.
#[derive(Clone, Debug)]
pub enum ModelSource {
    /// Weights embedded in the generated model.
    Embedded,
    /// A BurnPack payload in memory.
    Bytes(Arc<[u8]>),
    /// A sealed memfd holding a BurnPack payload, mapped read-only.
    #[cfg(any(target_os = "android", target_os = "linux"))]
    Memfd {
        fd: Arc<std::os::fd::OwnedFd>,
        len: usize,
    },
}

static SOURCE: OnceLock<ModelSource> = OnceLock::new();

/// Install the model source for this process.
///
/// The first call wins; later calls are ignored, so a worker cannot swap the
/// model under an engine that is already running.
pub fn install(source: ModelSource) {
    let _ = SOURCE.set(source);
}

/// The installed model source, or [`ModelSource::Embedded`].
pub fn source() -> ModelSource {
    SOURCE.get().cloned().unwrap_or(ModelSource::Embedded)
}

/// The payload the generated model should load its weights from.
pub enum ModelPayload {
    /// Use the generated model's embedded weights.
    Embedded,
    /// Weights to load over the generated model's defaults.
    Weights(PayloadBytes),
}

impl ModelPayload {
    /// The payload bytes, if a runtime source was installed.
    pub fn as_slice(&self) -> Option<&[u8]> {
        match self {
            Self::Embedded => None,
            Self::Weights(bytes) => Some(bytes.as_slice()),
        }
    }

    /// The BurnPack store for this payload, if a runtime source was installed.
    pub fn into_store(self) -> Option<burn_store::BurnpackStore> {
        match self {
            Self::Embedded => None,
            Self::Weights(bytes) => Some(burn_store::BurnpackStore::from_bytes(Some(
                bytes.into_burn_bytes(),
            ))),
        }
    }
}

/// Owned bytes of a runtime payload: either heap memory or a memfd mapping.
pub enum PayloadBytes {
    Heap(Arc<[u8]>),
    #[cfg(any(target_os = "android", target_os = "linux"))]
    Mapped(MappedBytes),
}

impl PayloadBytes {
    pub fn as_slice(&self) -> &[u8] {
        match self {
            Self::Heap(bytes) => bytes,
            #[cfg(any(target_os = "android", target_os = "linux"))]
            Self::Mapped(mapped) => mapped.as_slice(),
        }
    }

    /// Convert into cubecl bytes without copying the mapping.
    pub fn into_burn_bytes(self) -> burn::tensor::Bytes {
        use burn::tensor::AllocationProperty;

        let shared = match self {
            Self::Heap(bytes) => bytes::Bytes::copy_from_slice(&bytes),
            #[cfg(any(target_os = "android", target_os = "linux"))]
            Self::Mapped(mapped) => bytes::Bytes::from_owner(mapped),
        };
        burn::tensor::Bytes::from_shared(shared, AllocationProperty::Other)
    }
}

/// Resolve the installed source and map its payload.
///
/// The mapping lives as long as the returned value; the caller must keep it
/// alive until the weights have been applied to the model.
pub fn payload() -> std::io::Result<ModelPayload> {
    match source() {
        ModelSource::Embedded => Ok(ModelPayload::Embedded),
        ModelSource::Bytes(bytes) => Ok(ModelPayload::Weights(PayloadBytes::Heap(bytes))),
        #[cfg(any(target_os = "android", target_os = "linux"))]
        ModelSource::Memfd { fd, len } => {
            use std::os::fd::AsRawFd;
            let mapped = MappedBytes::map(fd.as_raw_fd(), len)?;
            Ok(ModelPayload::Weights(PayloadBytes::Mapped(mapped)))
        }
    }
}

/// A sealed memfd holding serialized model data.
#[cfg(any(target_os = "android", target_os = "linux"))]
pub struct MemfdModel {
    fd: Arc<std::os::fd::OwnedFd>,
    len: usize,
}

#[cfg(any(target_os = "android", target_os = "linux"))]
impl MemfdModel {
    /// Copy `bytes` into a new memfd and seal it read-only.
    pub fn create(name: &str, bytes: &[u8]) -> std::io::Result<Self> {
        use std::io::Write;
        use std::os::fd::{AsRawFd, FromRawFd};

        let name = std::ffi::CString::new(name).map_err(|_| {
            std::io::Error::new(
                std::io::ErrorKind::InvalidInput,
                "memfd name contains a NUL",
            )
        })?;
        // `memfd_create` is a Linux 3.17 syscall. Use the raw syscall on
        // Android: bionic only exports the wrapper from API 30, while the
        // syscall itself works on every supported kernel.
        #[cfg(target_os = "android")]
        let raw = unsafe {
            libc::syscall(
                libc::SYS_memfd_create,
                name.as_ptr(),
                libc::MFD_CLOEXEC | libc::MFD_ALLOW_SEALING,
            ) as libc::c_int
        };
        #[cfg(not(target_os = "android"))]
        let raw = unsafe {
            libc::memfd_create(name.as_ptr(), libc::MFD_CLOEXEC | libc::MFD_ALLOW_SEALING)
        };
        if raw < 0 {
            return Err(std::io::Error::last_os_error());
        }
        // SAFETY: `raw` is a fresh fd owned by this value.
        let mut file = unsafe { std::fs::File::from_raw_fd(raw) };
        file.write_all(bytes)?;
        let seals = libc::F_SEAL_SHRINK | libc::F_SEAL_GROW | libc::F_SEAL_WRITE;
        // SAFETY: `file` owns a valid fd.
        if unsafe { libc::fcntl(file.as_raw_fd(), libc::F_ADD_SEALS, seals) } < 0 {
            return Err(std::io::Error::last_os_error());
        }
        Ok(Self {
            fd: Arc::new(std::os::fd::OwnedFd::from(file)),
            len: bytes.len(),
        })
    }

    /// The source descriptor `build()` consumes.
    pub fn source(&self) -> ModelSource {
        ModelSource::Memfd {
            fd: Arc::clone(&self.fd),
            len: self.len,
        }
    }

    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
}

/// Read-only mapping of a memfd.
#[cfg(any(target_os = "android", target_os = "linux"))]
pub struct MappedBytes {
    ptr: *mut libc::c_void,
    len: usize,
}

#[cfg(any(target_os = "android", target_os = "linux"))]
impl MappedBytes {
    /// Map `len` bytes of `fd` read-only.
    pub fn map(fd: std::os::fd::RawFd, len: usize) -> std::io::Result<Self> {
        if len == 0 {
            return Err(std::io::Error::new(
                std::io::ErrorKind::InvalidInput,
                "empty model mapping",
            ));
        }
        // SAFETY: the fd is kept open by the installed source, the mapping is
        // read-only and private.
        let ptr = unsafe {
            libc::mmap(
                std::ptr::null_mut(),
                len,
                libc::PROT_READ,
                libc::MAP_PRIVATE,
                fd,
                0,
            )
        };
        if ptr == libc::MAP_FAILED {
            return Err(std::io::Error::last_os_error());
        }
        Ok(Self { ptr, len })
    }

    pub fn as_slice(&self) -> &[u8] {
        // SAFETY: the mapping is valid for `len` bytes until `drop`.
        unsafe { std::slice::from_raw_parts(self.ptr as *const u8, self.len) }
    }

    pub fn len(&self) -> usize {
        self.len
    }

    pub fn is_empty(&self) -> bool {
        self.len == 0
    }
}

#[cfg(any(target_os = "android", target_os = "linux"))]
#[cfg(any(target_os = "android", target_os = "linux"))]
impl AsRef<[u8]> for MappedBytes {
    fn as_ref(&self) -> &[u8] {
        self.as_slice()
    }
}

#[cfg(any(target_os = "android", target_os = "linux"))]
impl Drop for MappedBytes {
    fn drop(&mut self) {
        // SAFETY: pointer and length come from a successful `mmap`.
        unsafe {
            libc::munmap(self.ptr, self.len);
        }
    }
}

// SAFETY: the mapping is immutable and owned; read-only MAP_PRIVATE memory can
// be shared across threads.
#[cfg(any(target_os = "android", target_os = "linux"))]
unsafe impl Send for MappedBytes {}
#[cfg(any(target_os = "android", target_os = "linux"))]
unsafe impl Sync for MappedBytes {}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn embedded_source_is_the_default() {
        assert!(matches!(source(), ModelSource::Embedded));
        assert!(payload().unwrap().as_slice().is_none());
    }

    #[test]
    #[cfg(any(target_os = "android", target_os = "linux"))]
    fn memfd_round_trips_through_a_mapping() {
        use std::os::fd::AsRawFd;

        let data = b"softisp model payload";
        let model = MemfdModel::create("softisp-test", data).unwrap();
        assert_eq!(model.len(), data.len());
        let ModelSource::Memfd { fd, len } = model.source() else {
            panic!("memfd source expected");
        };
        let mapped = MappedBytes::map(fd.as_raw_fd(), len).unwrap();
        assert_eq!(mapped.as_slice(), data);
    }

    #[test]
    #[cfg(any(target_os = "android", target_os = "linux"))]
    fn memfd_is_sealed_against_writes() {
        use std::io::{Read, Write};

        let model = MemfdModel::create("softisp-seal-test", b"payload").unwrap();
        let ModelSource::Memfd { fd, len } = model.source() else {
            panic!("memfd source expected");
        };
        let mut file = std::fs::File::from(fd.try_clone().unwrap());
        let mut out = vec![0u8; len + 1];
        let error = file
            .read_exact(&mut out)
            .err()
            .or_else(|| file.write_all(b"x").err());
        assert!(error.is_some(), "a sealed memfd must reject writes");
    }
}
