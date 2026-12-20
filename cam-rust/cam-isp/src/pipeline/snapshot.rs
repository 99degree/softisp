//! PipelineSnapshot — save/restore pipeline state for fast restart.
//!
//! Records the serialized ONNX bytes + cached model path so that subsequent
//! frames don't need to re-generate the model. Useful for camera preview
//! where the pipeline topology doesn't change.
//!
//! The MNN capture/restore methods (`capture`, `restore_engine`) were deleted
//! in backend extraction C2 (decision D4): they had zero external users and
//! the converter/engine they called moved to `cam-mnn`. Re-add the pair there
//! when a snapshot consumer exists.

use std::path::PathBuf;

pub struct PipelineSnapshot {
    pub onnx_bytes: Vec<u8>,
    pub mnn_path: PathBuf,
    pub width: u32,
    pub height: u32,
    pub stage_count: usize,
}

impl PipelineSnapshot {
    /// Check if the cached model file exists.
    pub fn is_cached(&self) -> bool {
        self.mnn_path.exists()
    }

    /// Delete cached files.
    pub fn invalidate(&self) -> Result<(), String> {
        if self.mnn_path.exists() {
            std::fs::remove_file(&self.mnn_path).map_err(|e| format!("remove mnn: {}", e))?;
        }
        let onnx_path = self.mnn_path.with_extension("onnx");
        if onnx_path.exists() {
            std::fs::remove_file(&onnx_path).map_err(|e| format!("remove onnx: {}", e))?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_snapshot_struct() {
        let snap = PipelineSnapshot {
            onnx_bytes: vec![0u8; 100],
            mnn_path: PathBuf::from("/tmp/test.mnn"),
            width: 1920,
            height: 1080,
            stage_count: 4,
        };
        assert_eq!(snap.width, 1920);
        assert_eq!(snap.height, 1080);
        assert_eq!(snap.stage_count, 4);
        assert!(!snap.is_cached());
    }

    #[test]
    fn test_snapshot_is_cached() {
        let snap = PipelineSnapshot {
            onnx_bytes: vec![0u8; 100],
            mnn_path: PathBuf::from("/nonexistent/path.mnn"),
            width: 640,
            height: 480,
            stage_count: 2,
        };
        // File doesn't exist, so not cached
        assert!(!snap.is_cached());
    }

    #[test]
    fn test_snapshot_invalidate() {
        let snap = PipelineSnapshot {
            onnx_bytes: vec![0u8; 50],
            mnn_path: PathBuf::from("/nonexistent/path.mnn"),
            width: 640,
            height: 480,
            stage_count: 2,
        };
        assert!(!snap.is_cached());
        // invalidate is safe even if file doesn't exist
        let _ = snap.invalidate();
        // After invalidation, mnn_path should be cleared
        assert!(!snap.is_cached());
    }
}
