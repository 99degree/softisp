//! MNN output buffer pool.
//!
//! The last piece of the former `cam-isp` `mnn_buffer` module: the CMA/memfd
//! stack moved in backend extraction C1, and this pool followed the engine
//! stack in C2 (it could not move earlier — `mnnengine` imported it via
//! `crate::mnn_buffer::OutputBufferPool`, and a `cam-isp → cam-mnn` import
//! mid-cut would have been the forbidden cycle edge).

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

#[cfg(test)]
mod tests {
    use super::*;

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
