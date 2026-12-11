//! ISP pipeline module — complete pipeline infrastructure.
//!
//! This module defines all types and utilities for the ISP processing pipeline:
//! - Core types: `IspBlock`, `IspFrame`, `GraphComposer`
//! - Traits: `ProcessPipeline`, `BuildablePipeline`
//! - Builder: fluent API for constructing pipelines
//! - Diff: compare pipeline configurations
//! - Snapshot: save/restore pipeline state for fast restart

pub mod base;
pub mod block_kind;
pub mod build;
pub mod builder;
pub mod diff;
pub mod fusion_patterns;
pub mod snapshot;
pub mod traits;
pub mod types;
pub mod validation;

pub use block_kind::BlockKind;
pub use build::*;
pub use builder::PipelineBuilder;
pub use diff::PipelineDiff;
pub use fusion_patterns::IspFusionPatterns;
pub use snapshot::PipelineSnapshot;
pub use traits::*;
pub use types::*;
pub use validation::{validate_chain, ChainIssue, ChainIssueKind};
