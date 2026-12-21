//! Error types for cam-ipa

use thiserror::Error;

/// Result type for cam-ipa operations
pub type IpaResult<T> = Result<T, IpaError>;

/// Errors that can occur in the IPA pipeline
#[derive(Error, Debug)]
pub enum IpaError {
    #[error("Engine error: {0}")]
    Engine(#[from] cam_isp::error::IspError),

    #[error("Invalid configuration: {0}")]
    InvalidConfig(String),

    #[error("Not initialized")]
    NotInitialized,

    #[error("Already initialized")]
    AlreadyInitialized,

    #[error("Buffer error: {0}")]
    Buffer(String),

    #[error("Model loading failed: {0}")]
    ModelLoad(String),

    #[error("Inference failed: {0}")]
    Inference(String),

    #[error("Callback error: {0}")]
    Callback(String),

    #[error("FFI conversion error: {0}")]
    FfiConversion(String),

    #[error("IO error: {0}")]
    Io(#[from] std::io::Error),

    #[error("Other: {0}")]
    Other(String),
}

impl From<String> for IpaError {
    fn from(s: String) -> Self {
        IpaError::Other(s)
    }
}

impl From<&str> for IpaError {
    fn from(s: &str) -> Self {
        IpaError::Other(s.to_string())
    }
}

#[cfg(test)]
mod tests {
    use super::IpaError;

    #[test]
    fn from_string_and_str_produce_other_variant() {
        let from_string = IpaError::from("boom".to_string());
        let from_str = IpaError::from("boom");

        assert!(matches!(from_string, IpaError::Other(ref msg) if msg == "boom"));
        assert!(matches!(from_str, IpaError::Other(ref msg) if msg == "boom"));
        assert_eq!(from_string.to_string(), "Other: boom");
    }

    #[test]
    fn display_formats_domain_variants() {
        assert_eq!(
            IpaError::InvalidConfig("bad".to_string()).to_string(),
            "Invalid configuration: bad"
        );
        assert_eq!(IpaError::NotInitialized.to_string(), "Not initialized");
        assert_eq!(
            IpaError::AlreadyInitialized.to_string(),
            "Already initialized"
        );
    }
}
