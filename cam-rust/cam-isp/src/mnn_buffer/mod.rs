//! MNN Buffer Management Module
//!
//! Provides buffer management utilities for MNN (Mobile Neural Network) inference.
//!
//! # Submodules
//!
//! - `memfd` - memfd-based buffer management for zero-copy inference
//! - `cma_buffer` - CMA buffer management for hardware-aligned memory
//! - `buffer` - General buffer management utilities

pub mod buffer;
pub mod cma_buffer;
pub mod memfd;

pub use cma_buffer::{
    BufferAlignment as CMAAlignment, BufferUsage, CMAAllocator, CMABuffer, CMABufferManager,
};
/// Re-export commonly used types
pub use memfd::{Alignment as MemfdAlignment, MemfdBuffer, MemfdBufferManager};

/// MNN data type codes (from MNN DataType enum)
pub const DT_FLOAT: u8 = 2;
pub const DT_INT32: u8 = 0;
pub const DT_UINT8: u8 = 1;
pub const DT_INT8: u8 = 3;
pub const DT_INT16: u8 = 5;
pub const DT_UINT16: u8 = 4;

/// Helper to calculate tensor size from dims and type
pub fn tensor_size(dims: &[i32], elem_bits: u8) -> usize {
    let elem_size = (elem_bits as usize).div_ceil(8);
    dims.iter().product::<i32>() as usize * elem_size
}

/// Helper to set MNN tensor host pointer from Rust
///
/// # Safety
/// - `tensor` must be a valid MNN Tensor pointer
/// - `data_ptr` must remain valid for the tensor's lifetime
pub unsafe fn set_tensor_host(tensor: *mut std::ffi::c_void, data_ptr: *mut u8) {
    // halide_buffer_t layout:
    // struct halide_buffer_t {
    //     uint64_t device;     // offset 0
    //     uint8_t *host;       // offset 8
    //     int32_t extent[4];   // offset 16
    //     int32_t stride[4];   // offset 32
    //     ...
    // };

    let buffer_ptr = tensor as *mut u8;
    let host_offset = 8; // After device (uint64_t = 8 bytes)
    let host_ptr_loc = buffer_ptr.add(host_offset) as *mut *mut u8;
    *host_ptr_loc = data_ptr;
}

/// Helper to get MNN tensor host pointer from Rust
///
/// # Safety
///
/// `tensor` must be a valid pointer to an MNN tensor buffer.
pub unsafe fn get_tensor_host(tensor: *mut std::ffi::c_void) -> *mut u8 {
    let buffer_ptr = tensor as *mut u8;
    let host_offset = 8;
    let host_ptr_loc = buffer_ptr.add(host_offset) as *mut *mut u8;
    *host_ptr_loc
}

/// Helper to get MNN tensor shape
///
/// # Safety
///
/// `tensor` must be a valid pointer to an MNN tensor buffer.
pub unsafe fn get_tensor_shape(tensor: *mut std::ffi::c_void) -> Vec<i32> {
    let buffer_ptr = tensor as *mut u8;
    let extent_offset = 16; // After device + host
    let extent_ptr = buffer_ptr.add(extent_offset) as *const i32;

    // Read dimensions (max 8 for MNN)
    let mut dims = Vec::new();
    for i in 0..8 {
        let dim = *extent_ptr.add(i);
        if dim == 0 || dim == 1 {
            // Stop at 0 or continue with 1
            if dim == 0 {
                break;
            }
            dims.push(dim);
        } else {
            dims.push(dim);
        }
    }
    dims
}

/// Pipeline-aligned output buffer pool.
///
/// Lifecycle per buffer per frame:
///   Free → acquire() → Writing (MNN zero-copy write)
///                           → release() → Free
///
/// Pre-allocated at pipeline build(), recycled every frame.
/// Avoids per-frame vec![0.0f32; 16M] = 66MB zero-fill allocation.
pub struct OutputBufferPool {
    buffers: Vec<Vec<f32>>,
    pool_size: usize,
    next_idx: usize,
}

impl OutputBufferPool {
    /// Create pool with `count` buffers, each of `capacity` f32 elements.
    /// All buffers are pre-allocated and zero-filled once.
    pub fn new(count: usize, capacity: usize) -> Self {
        let total_mb = (count * capacity * 4) as f64 / 1_048_576.0;
        log::info!(
            "bufpool alloc: {} buffers × {} f32 = {:.1} MB",
            count,
            capacity,
            total_mb
        );
        let mut buffers = Vec::with_capacity(count);
        for _ in 0..count {
            buffers.push(vec![0.0f32; capacity]);
        }
        Self {
            buffers,
            pool_size: count,
            next_idx: 0,
        }
    }

    /// Acquire the next buffer for inference output.
    /// Round-robin across all buffers. Never blocks.
    ///
    /// `min_capacity` is the f32-element count the caller will write through
    /// `max_out` (`mnn_run_with_output` / `mnn_run_true_zero_copy` both take
    /// `buf.len()` as the element ceiling). The pool is constructed before any
    /// frame geometry is known (`OutputBufferPool::new(3, 1)`), so without this
    /// the first 4K frame hands MNN a 4-byte buffer while it writes ~33M
    /// elements — heap corruption and a SIGSEGV in `runSession`. Every buffer
    /// is grown once, lazily, so the common steady-state path stays a
    /// round-robin pointer swap with no reallocation.
    ///
    /// Returns (buffer_id, &mut [f32]) where buffer_id is used for release().
    pub fn acquire(&mut self, min_capacity: usize) -> (usize, &mut [f32]) {
        if min_capacity > self.buffers.first().map(|b| b.len()).unwrap_or(0) {
            let total_mb = (self.pool_size * min_capacity * 4) as f64 / 1_048_576.0;
            log::info!(
                "bufpool grow: {} buffers -> {} f32 = {:.1} MB",
                self.pool_size,
                min_capacity,
                total_mb
            );
            for buf in self.buffers.iter_mut() {
                buf.resize(min_capacity, 0.0);
            }
        }
        let idx = self.next_idx;
        self.next_idx = (idx + 1) % self.pool_size;
        log::info!(
            "bufpool acquire: idx={}/{} cap={}",
            idx,
            self.pool_size,
            self.buffers[idx].len()
        );
        (idx, &mut self.buffers[idx])
    }

    /// Release buffer back to pool after CPU conversion is done.
    /// In round-robin mode this is a no-op (buffer will be recycled naturally),
    /// but the explicit call marks the lifecycle boundary for the pipeline.
    pub fn release(&mut self, idx: usize) {
        log::info!("bufpool release: idx={}/{}", idx, self.pool_size);
    }

    /// Get mutable reference to buffer by index.
    pub fn buffer_mut(&mut self, idx: usize) -> &mut [f32] {
        &mut self.buffers[idx]
    }

    /// Number of buffers in the pool.
    pub fn len(&self) -> usize {
        self.pool_size
    }

    /// Returns true if pool is empty.
    pub fn is_empty(&self) -> bool {
        self.pool_size == 0
    }

    /// Capacity of each buffer (f32 elements).
    pub fn buffer_capacity(&self) -> usize {
        self.buffers.first().map(|b| b.len()).unwrap_or(0)
    }

    /// One-line diagnostic snapshot for error logs.
    pub fn status(&self) -> String {
        let capacity = self.buffer_capacity();
        format!(
            "buffers={} capacity={} f32 ({:.1} MB total), next_idx={}",
            self.pool_size,
            capacity,
            (self.pool_size * capacity * 4) as f64 / 1_048_576.0,
            self.next_idx
        )
    }
}

/// MNN inference context
///
/// Manages the lifecycle of MNN model, session, and buffers
#[allow(dead_code)]
pub struct MNNContext {
    /// Interpreter pointer
    interpreter: *mut std::ffi::c_void,
    /// Session pointer
    session: *mut std::ffi::c_void,
    /// Input tensor pointer
    input_tensor: *mut std::ffi::c_void,
    /// Output tensor pointer
    output_tensor: *mut std::ffi::c_void,
}

impl MNNContext {
    /// Create a new MNN context from a model file
    pub fn from_file(_model_path: &str) -> Result<Self, String> {
        // This would use the C++ FFI to create the interpreter and session
        // For now, we'll use the C wrapper functions

        // In production, this would call:
        // let interpreter = mnn_interpreter_create_from_file(model_path);
        // let session = mnn_interpreter_create_session(interpreter);
        // let input = mnn_interpreter_get_session_input(session, null);
        // let output = mnn_interpreter_get_session_output(session, null);

        Err("MNNContext::from_file not implemented - use C++ wrapper".to_string())
    }

    /// Get input tensor pointer
    pub fn input_tensor(&self) -> *mut std::ffi::c_void {
        self.input_tensor
    }

    /// Get output tensor pointer
    pub fn output_tensor(&self) -> *mut std::ffi::c_void {
        self.output_tensor
    }
}

/// Trait for MNN buffer providers
///
/// Allows different buffer implementations to be used interchangeably
pub trait MNNBufferProvider {
    /// Allocate buffer for the given tensor spec
    fn allocate(&mut self, name: &str, size: usize) -> Result<*mut u8, Box<dyn std::error::Error>>;

    /// Get existing buffer
    fn get(&self, name: &str) -> Option<*mut u8>;

    /// Sync buffer for device access (before inference)
    fn sync_for_device(&self, name: &str) -> Result<(), Box<dyn std::error::Error>>;

    /// Sync buffer for CPU access (after inference)
    fn sync_for_cpu(&self, name: &str) -> Result<(), Box<dyn std::error::Error>>;
}

impl MNNBufferProvider for MemfdBufferManager {
    fn allocate(&mut self, name: &str, size: usize) -> Result<*mut u8, Box<dyn std::error::Error>> {
        let buffer = self.get_buffer(name, size)?;
        Ok(buffer.as_ptr())
    }

    fn get(&self, name: &str) -> Option<*mut u8> {
        self.get_existing(name).map(|b| b.as_ptr())
    }

    fn sync_for_device(&self, name: &str) -> Result<(), Box<dyn std::error::Error>> {
        let buffer = self
            .get_existing(name)
            .ok_or_else::<Box<dyn std::error::Error>, _>(|| {
                format!("Buffer {} not found", name).into()
            })?;
        buffer.sync_for_device()?;
        Ok(())
    }

    fn sync_for_cpu(&self, name: &str) -> Result<(), Box<dyn std::error::Error>> {
        let buffer = self
            .get_existing(name)
            .ok_or_else::<Box<dyn std::error::Error>, _>(|| {
                format!("Buffer {} not found", name).into()
            })?;
        buffer.sync_for_cpu()?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_tensor_size() {
        // 1x1x48x64 INT32 = 48*64*4 bytes
        let dims = vec![1, 1, 48, 64];
        let size = tensor_size(&dims, 32);
        assert_eq!(size, 48 * 64 * 4);

        // 1x3x224x224 FLOAT = 3*224*224*4 bytes
        let dims = vec![1, 3, 224, 224];
        let size = tensor_size(&dims, 32);
        assert_eq!(size, 3 * 224 * 224 * 4);
    }

    #[test]
    fn test_output_buffer_pool() {
        // Pool of 3 buffers, each 100 f32
        let mut pool = OutputBufferPool::new(3, 100);
        assert_eq!(pool.len(), 3);

        // Acquire first buffer, verify, then release
        let (id0, buf0) = pool.acquire(100);
        assert_eq!(buf0.len(), 100);
        assert_eq!(id0, 0);
        pool.release(id0);

        // Acquire second buffer, verify distinct from first, then release
        let (id1, _buf1) = pool.acquire(100);
        assert_eq!(id1, 1);
        pool.release(id1);

        // Acquire third, wraps around
        let (id2, _) = pool.acquire(100);
        assert_eq!(id2, 2);
        pool.release(id2);

        let (id3, _) = pool.acquire(100);
        assert_eq!(id3, 0);
        pool.release(id3);
    }

    #[test]
    fn test_single_buffer_engine_pool_is_reused() {
        // Each MnnEngine owns one worker with one frame in flight. The fused
        // profile therefore creates a one-buffer pool so a 5 Mpx fp32 frame
        // costs ~77 MB per engine instead of ~230 MB. Reproduce the full
        // acquire/release sequence for many frames and assert the pool never
        // grows or rotates away from slot 0.
        let mut pool = OutputBufferPool::new(1, 1);
        let capacity = 1_000_000;
        for frame in 0..1000 {
            let (id, buf) = pool.acquire(capacity);
            assert_eq!(id, 0, "frame {frame} used a second output buffer");
            assert_eq!(buf.len(), capacity, "frame {frame} reallocated");
            buf[frame % capacity] = frame as f32;
            pool.release(id);
        }
        assert_eq!(pool.len(), 1);
        assert_eq!(pool.buffer_capacity(), capacity);
    }

    #[test]
    fn test_output_buffer_pool_grows_to_geometry() {
        // Constructed with a placeholder capacity (the engine builds the pool
        // before it knows any frame size); the first acquire at a real geometry
        // must grow every buffer, not just the one handed out.
        let mut pool = OutputBufferPool::new(3, 1);
        let (id0, buf) = pool.acquire(256);
        assert_eq!(id0, 0);
        assert_eq!(buf.len(), 256);
        pool.release(id0);
        // The other two buffers grew too — a later acquire must not hand back
        // the 4-byte placeholder again.
        let (_id1, buf1) = pool.acquire(256);
        assert_eq!(buf1.len(), 256);
        // An equal-or-smaller request must not reallocate: same capacity.
        let (_id2, buf2) = pool.acquire(64);
        assert_eq!(buf2.len(), 256);
    }
}
