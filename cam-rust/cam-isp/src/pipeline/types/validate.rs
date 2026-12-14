//! Graph validation: structural checks and extent monotonicity. Split
//! out of `types/mod.rs`; the methods stay on `GraphComposer`.

use super::*;

impl GraphComposer {
    /// Validate pipeline before ONNX emission.
    /// Returns list of warnings/errors.
    pub fn validate_pipeline(pipeline: &[&dyn IspBlock]) -> Vec<String> {
        let mut issues = Vec::new();

        if pipeline.is_empty() {
            issues.push("Pipeline is empty".into());
            return issues;
        }

        // Check for duplicate block IDs
        let mut seen_ids = std::collections::HashSet::new();
        for blk in pipeline {
            if !seen_ids.insert(blk.id()) {
                issues.push(format!("Duplicate block ID: '{}'", blk.id()));
            }
        }

        // Check input_source is set for all blocks except the first
        for (i, blk) in pipeline.iter().enumerate() {
            if i > 0 {
                if let Some(src) = blk.input_source() {
                    if src.is_empty() {
                        issues.push(format!("Block '{}' has empty input_source", blk.id()));
                    }
                } else {
                    issues.push(format!("Block '{}' has no input_source", blk.id()));
                }
            }
        }

        // Check tensor connectivity: each block's input should be produced by a predecessor
        let mut produced: std::collections::HashSet<String> = std::collections::HashSet::new();
        for (i, blk) in pipeline.iter().enumerate() {
            if i > 0 {
                if let Some(src) = blk.input_source() {
                    if !produced.contains(src) && !src.is_empty() {
                        issues.push(format!(
                            "Block '{}' input '{}' not produced by any predecessor",
                            blk.id(),
                            src
                        ));
                    }
                }
            }
            for t in blk.output_tensors() {
                produced.insert(t);
            }
        }

        // Check for empty output tensors
        for blk in pipeline {
            if blk.output_tensors().is_empty() {
                issues.push(format!("Block '{}' has no output tensors", blk.id()));
            }
        }

        issues
    }

    /// Check that no stage reads more pixels than its predecessor wrote.
    ///
    /// The pipeline only ever shrinks spatially — demosaic halves, a downscale
    /// reduces, a statistics tap pools. A stage that declares a *larger* input than
    /// the tensor feeding it has mis-derived its geometry from the size it was given
    /// at build time, and the usual symptom is silently wrong values rather than an
    /// error: `ZoneStatsBlock` computes its kernel as `h / rows`, so a stale `h`
    /// makes the zones the wrong size and nothing in the graph complains.
    ///
    /// Returns the violations as human-readable strings; empty means the chain is
    /// consistent. Blocks that do not state their extents are skipped.
    pub fn check_extent_monotonicity(chain: &[&dyn IspBlock]) -> Vec<String> {
        let mut issues = Vec::new();
        let mut produced: std::collections::HashMap<String, (i64, i64)> =
            std::collections::HashMap::new();

        for blk in chain {
            if let Some((inp, out)) = blk.declared_extents() {
                if let Some(src) = blk.input_source() {
                    if let Some(produced_dims) = produced.get(src) {
                        if inp.0 > produced_dims.0 || inp.1 > produced_dims.1 {
                            issues.push(format!(
                                "Block '{}' reads {}x{} but '{}' produced {}x{}: \
                                 a stage cannot grow",
                                blk.id(),
                                inp.1,
                                inp.0,
                                src,
                                produced_dims.1,
                                produced_dims.0
                            ));
                        }
                    }
                }
                produced.insert(blk.frame_tensor().unwrap_or("").to_string(), out);
            }
        }
        issues
    }

    /// Validate pipeline and generate auto-fix suggestions.
    pub fn validate_with_fixes(pipeline: &[&dyn IspBlock]) -> (Vec<String>, Vec<String>) {
        let issues = Self::validate_pipeline(pipeline);
        let mut fixes = Vec::new();

        for issue in &issues {
            if issue.contains("empty input_source") {
                fixes.push(
                    "Set input_source to predecessor's frame_tensor via wire_blocks()".into(),
                );
            }
            if issue.contains("not produced by any predecessor") {
                fixes.push(
                    "Add missing block before this one to produce the required tensor".into(),
                );
            }
            if issue.contains("Duplicate block ID") {
                fixes.push("Remove duplicate block or give it a unique ID".into());
            }
            if issue.contains("Pipeline is empty") {
                fixes.push("Add at least an UnpackBlock and DisplayBlock".into());
            }
        }

        (issues, fixes)
    }
}
