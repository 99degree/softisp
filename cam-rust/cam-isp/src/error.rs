//! Error types for the ISP pipeline.
//!
//! `IspError`/`IspResult` now live in `cam_types::error`; this module
//! re-exports them and keeps the two cam-isp-internal `From` impls
//! (`From<PipelineError>`, `From<HdrError>`) whose source types are local
//! to cam-isp (orphan-rule legal: `impl From<LocalType> for ForeignType`).
//!
//! See `docs/architecture/BURN_CAM_ISP_DECOUPLING.md`, Phase 2.

use crate::hdr::HdrError;
use crate::pipeline::builder::PipelineError;
pub use cam_types::error::{IspError, IspResult};

impl From<PipelineError> for IspError {
    fn from(e: PipelineError) -> Self {
        match e {
            PipelineError::EmptyPipeline => Self::Pipeline("empty pipeline".into()),
            PipelineError::InvalidResolution(w, h) => {
                Self::Config(format!("invalid resolution: {}x{}", w, h))
            }
            PipelineError::ValidationFailed(issues) => {
                Self::Pipeline(format!("validation failed: {}", issues.join("; ")))
            }
            PipelineError::ComposeFailed(msg) => Self::Pipeline(msg),
            PipelineError::ConvertFailed(msg) => Self::Conversion(msg),
            PipelineError::IoError(msg) => Self::Io(msg),
        }
    }
}

impl From<HdrError> for IspError {
    fn from(e: HdrError) -> Self {
        match e {
            HdrError::QueueFull => Self::Pipeline("HDR queue full".into()),
            HdrError::FrameCount { expected, got } => {
                Self::Config(format!("HDR: need {} frames, got {}", expected, got))
            }
            HdrError::SizeMismatch { w, h, ew, eh } => {
                Self::InvalidInput(format!("HDR size mismatch: {}x{} vs {}x{}", w, h, ew, eh))
            }
            HdrError::Isp(msg) => Self::Pipeline(format!("HDR ISP: {}", msg)),
            HdrError::Align(msg) => Self::Pipeline(format!("HDR align: {}", msg)),
            HdrError::Merge(msg) => Self::Pipeline(format!("HDR merge: {}", msg)),
            HdrError::Enhance(msg) => Self::Pipeline(format!("HDR enhance: {}", msg)),
            HdrError::Encode(msg) => Self::Pipeline(format!("HDR encode: {}", msg)),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_error_display() {
        let err = IspError::Config("invalid width".into());
        assert_eq!(format!("{}", err), "configuration error: invalid width");
    }

    #[test]
    fn test_error_from_string() {
        let err: IspError = "something failed".into();
        assert!(matches!(err, IspError::Pipeline(_)));
    }

    #[test]
    fn test_error_from_io() {
        let io_err = std::io::Error::new(std::io::ErrorKind::NotFound, "file not found");
        let err: IspError = io_err.into();
        assert!(matches!(err, IspError::Io(_)));
    }

    #[test]
    fn test_error_clone() {
        let err = IspError::Mnn("test".into());
        let cloned = err.clone();
        assert_eq!(format!("{}", err), format!("{}", cloned));
    }
}
