//! Errors produced by the Burn engine.

use thiserror::Error;

#[derive(Debug, Error)]
pub enum BurnEngineError {
    #[error("Burn engine is not built")]
    NotBuilt,
    #[error("invalid frame input: {0}")]
    InvalidInput(String),
    #[error("backend error: {0}")]
    Backend(String),
}
