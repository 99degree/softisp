//! Human-readable reports and cost estimates for composed pipelines.
//! Split out of `types/mod.rs`; the methods stay on `GraphComposer`.

use super::*;

impl GraphComposer {
    /// Generate a text report of the pipeline.
    pub fn pipeline_report(blocks: &[&dyn IspBlock]) -> String {
        let mut lines = Vec::new();
        lines.push(format!("Pipeline Report ({} blocks)", blocks.len()));
        lines.push("─".repeat(60));

        for (i, blk) in blocks.iter().enumerate() {
            let nodes = blk.nodes().len();
            let inits = blk.extra_input_defaults().len();
            let inputs = blk.input_tensors().join(", ");
            let outputs = blk.output_tensors().join(", ");
            lines.push(format!(
                "  {:2}. {:<20} nodes={:<3} inits={:<2} [{}] → [{}]",
                i + 1,
                blk.id(),
                nodes,
                inits,
                inputs,
                outputs
            ));
        }

        lines.push("─".repeat(60));
        let total_nodes: usize = blocks.iter().map(|b| b.nodes().len()).sum();
        let total_inits: usize = blocks.iter().map(|b| b.extra_input_defaults().len()).sum();
        lines.push(format!(
            "  Total: {} ops, {} initializers",
            total_nodes, total_inits
        ));

        lines.join("\n")
    }
    /// One-line pipeline summary.
    pub fn pipeline_summary(blocks: &[&dyn IspBlock]) -> String {
        let total_nodes: usize = blocks.iter().map(|b| b.nodes().len()).sum();
        let names: Vec<&str> = blocks.iter().map(|b| b.id()).collect();
        format!(
            "{} blocks ({} ops): {}",
            blocks.len(),
            total_nodes,
            names.join(" → ")
        )
    }
    /// Estimate FLOPs for the pipeline at given resolution.
    /// Returns (total_flops, per_block_flops).
    pub fn pipeline_flops_estimate(
        blocks: &[&dyn IspBlock],
        w: u32,
        h: u32,
    ) -> (u64, Vec<(String, u64)>) {
        let pixels = (w as u64) * (h as u64);
        let mut total = 0u64;
        let mut per_block = Vec::new();

        for blk in blocks {
            let flops = match blk.id() {
                // Conv: 2 * out_ch * in_ch * kH * kW * pixels
                id if id.starts_with("demosaic") => 9 * pixels, // 3x3 conv per channel
                id if id.starts_with("ccm") => 18 * pixels,     // 3x3 matrix * 3 channels
                id if id.starts_with("warp") => 5 * pixels,     // bilinear sample + grid
                id if id.starts_with("chromatic") => 15 * pixels, // 3x GridSample
                id if id.starts_with("sharpen") => 8 * pixels,  // AvgPool + Sub + Add
                id if id.starts_with("colorspace") => 18 * pixels, // 3x3 matrix
                id if id.starts_with("gamma") => 6 * pixels,    // Log + Mul + Exp
                id if id.starts_with("auto_contrast") => 4 * pixels, // Sub + Mul + Add
                id if id.starts_with("display") => 3 * pixels,  // scale + clamp
                id if id.starts_with("unpack") => 2 * pixels,   // scale + channel extract
                _ => pixels,                                    // default: 1 flop/pixel
            };
            total += flops;
            per_block.push((blk.id().to_string(), flops));
        }

        (total, per_block)
    }
    /// Estimate memory usage (bytes) for the pipeline at given resolution.
    /// Returns (total_bytes, per_block_bytes).
    pub fn pipeline_memory_estimate(
        blocks: &[&dyn IspBlock],
        w: u32,
        h: u32,
    ) -> (u64, Vec<(String, u64)>) {
        let f32_size = 4u64;
        let pixels = (w as u64) * (h as u64);
        let mut total = 0u64;
        let mut per_block = Vec::new();

        for blk in blocks {
            // Each block typically has one [1,3,H,W] output = 3*H*W*4 bytes
            // Some blocks (unpack) produce 4ch, some (demosaic) produce 3ch
            let channels: u64 = match blk.id() {
                id if id.starts_with("display") => 4, // RGBA
                id if id.starts_with("noise") => 1,   // noise map
                _ => 3,                               // RGB
            };
            let output_bytes = channels * pixels * f32_size;
            // Initializer data
            let init_bytes: u64 = blk
                .extra_input_defaults()
                .iter()
                .map(|i| i.1.len() as u64)
                .sum();
            let block_total = output_bytes + init_bytes;
            total += block_total;
            per_block.push((blk.id().to_string(), block_total));
        }

        (total, per_block)
    }
    /// Generate a complete pipeline analysis report.
    pub fn compose_report(blocks: &[&dyn IspBlock], w: u32, h: u32) -> String {
        let mut lines = Vec::new();
        lines.push(format!("Pipeline Analysis ({}×{})", w, h));
        lines.push("═".repeat(60));
        lines.push("".to_string());

        // Structure
        lines.push("Structure:".into());
        lines.push(Self::pipeline_report(blocks));
        lines.push("".into());

        // Summary
        lines.push("Summary:".into());
        lines.push(format!("  {}", Self::pipeline_summary(blocks)));
        lines.push("".into());

        // FLOPs
        let (flops, flops_detail) = Self::pipeline_flops_estimate(blocks, w, h);
        lines.push(format!("Compute: {:.1} MFLOPs", flops as f64 / 1e6));
        for (name, f) in &flops_detail {
            lines.push(format!("  {:<20} {:.1} MFLOPs", name, *f as f64 / 1e6));
        }
        lines.push("".into());

        // Memory
        let (mem, mem_detail) = Self::pipeline_memory_estimate(blocks, w, h);
        lines.push(format!("Memory:  {:.1} KB output", mem as f64 / 1024.0));
        for (name, m) in &mem_detail {
            lines.push(format!("  {:<20} {:.1} KB", name, *m as f64 / 1024.0));
        }

        lines.join("\n")
    }
}
