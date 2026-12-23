//! DisplayBlock — final format conversion.
//!
//! The output format is selected at build time via `with_output_format()`.
//! The ONNX subgraph produces the exact byte layout requested — the engine
//! just reads the raw output buffer, no Rust-side conversion needed.
//!
//! Format → ONNX subgraph:
//! - `FloatRgb`:  identity Mul(1.0) → `[1,3,H,W]` f32 RGB `[0,1]`
//! - `FloatBgra`: Conv(1×1) BGR permutation + alpha=255 → `[1,4,H,W]` f32 BGRA `[0,255]`
//! - `PackedRgb`: one INT32 word per pixel (`[1,1,H,W]`, 4 bytes/pixel) by
//!   default; `.with_pack_rgba(true)` opts the primitive path into the legacy
//!   two-pixels-per-word pack (`[1,1,H,W/2]`). The fused
//!   `isp.display_uint32_bgra` path always emits one BGRA uint32 per pixel.
//! - `Bgra`:      same Conv as FloatBgra → `[1,4,H,W]` f32 BGRA `[0,255]`
//! - `Rgba`:      Conv(1×1) identity permutation + alpha=255 → `[1,4,H,W]` f32 RGBA `[0,255]`
//! - `Argb`:      Conv(1×1) alpha-first permutation → `[1,4,H,W]` f32 ARGB `[0,255]`
//! - `Abgr`:      Conv(1×1) ABGR permutation → `[1,4,H,W]` f32 ABGR `[0,255]`
//! - `Rgb`:       Conv(1×1) identity permutation, no alpha → `[1,3,H,W]` f32 RGB `[0,255]`
//! - `Bgr`:       Conv(1×1) BGR permutation, no alpha → `[1,3,H,W]` f32 BGR `[0,255]`
//!
//! Orientation is applied by `RotateBlock` before this stage.

use crate::engine::OutputFormat;
use crate::onnx::proto::Proto;
use crate::pipeline::{BlockKind, BlockOpsetMode, IspBlock};

/// DisplayBlock — final format conversion.
///
/// Converts float32 RGB `[0,1]` → RGBA/ARGB/AGBR `[0,255]` via Conv(1×1)
/// with channel permutation weights. Supports sRGB gamma encoding.
/// Output format selected at build time via `.rgba()`, `.argb()`, `.agbr()`.
#[derive(Debug)]
pub struct DisplayBlock {
    pub id: String,
    pub prev: Option<Box<dyn IspBlock>>,
    pub next: Option<Box<dyn IspBlock>>,
    pub frame_tensor: String,
    pub input_source: String,
    pub target_width: u32,
    /// Concrete input dims (set via with_concrete_dims).
    pub in_h: Option<i64>,
    pub in_w: Option<i64>,
    /// Output pixel format — determines the ONNX subgraph (Conv, Mul, Cast, etc.).
    pub output_format: OutputFormat,
    /// PackedRgb stores two RGBA pixels per INT32 word when explicitly enabled
    /// on the primitive path: lower 16 bits = pixel0.R|G, upper 16 bits =
    /// pixel1.B|A. The fused shader ignores this and writes one BGRA uint32 per
    /// pixel instead, and that one-word-per-pixel layout is the canonical
    /// `OutputFormat::PackedRgb` (4 bytes/pixel), so it is off by default.
    pub pack_two_pixels: bool,
    /// Row pitch in pixels of the packed word output (`0` = the output width,
    /// i.e. tight rows).
    ///
    /// This is an Android-display workaround, not geometry: gralloc pads image
    /// rows (e.g. 970 px of content in 1280 px / 5120 B rows), so a consumer
    /// that writes the display allocation must advance by the real pitch. The
    /// visible extent stays the output width everywhere it is reported
    /// (statistics, presenter size, declared frame geometry); only the address
    /// span uses this stride. One pixel is one packed 32-bit word, so the AHB's
    /// byte pitch is `output_stride * 4`. The normal ISP case leaves this `0`.
    pub output_stride: u32,
    /// Optional float output tensor name for post-processing pipeline.
    /// When set, the block produces an additional `[1,3,H,W]` float32 tensor
    /// in `[0,1]` range that can be consumed by PostProcessPipeline.
    pub postprocess_output: Option<String>,
    /// Workgroup tuning for Vulkan dispatch: (size_x, size_y).
    /// Default (0,0) = MNN auto-tune; recommended: (32,8) for 4K.
    pub workgroup_size: (u32, u32),
    /// Opset mode override (set by profile builder).
    pub opset_mode_override: Option<BlockOpsetMode>,
}

impl DisplayBlock {
    /// Bit shifts that place G and R into the ARGB8888 word (B is bit 0).
    /// Shared with the Burn runtime pack so both paths cannot drift.
    pub const PACKED_RGB_SHIFT_G: u32 = 8;
    pub const PACKED_RGB_SHIFT_R: u32 = 16;
    /// Alpha byte in the top 8 bits, as the signed word an INT32 cast yields.
    pub const PACKED_RGB_ALPHA: i32 = (255u32 << 24) as i32;

    pub fn new(target_width: u32) -> Self {
        Self {
            id: "display".into(),
            prev: None,
            next: None,
            frame_tensor: "DisplayBlock/frame".into(),
            input_source: String::new(),
            target_width,
            in_h: None,
            in_w: None,
            output_format: OutputFormat::default(),
            pack_two_pixels: false,
            output_stride: 0,
            postprocess_output: None,
            workgroup_size: (0, 0), // auto-tune
            opset_mode_override: None,
        }
    }

    /// Set concrete input dimensions for the format conversion.
    pub fn with_concrete_dims(mut self, h: i64, w: i64) -> Self {
        self.in_h = Some(h);
        self.in_w = Some(w);
        self
    }

    /// Select the output pixel format. The ONNX subgraph is built to produce
    /// bytes in exactly this layout — engine reads them raw, no conversion.
    pub fn with_output_format(mut self, fmt: OutputFormat) -> Self {
        self.output_format = fmt;
        self
    }
    /// Enable post-processing output: additional `[1,3,H,W]` float32 tensor in `[0,1]` range.
    /// When enabled, the block produces a second output tensor named `postprocess_output`
    /// that can be consumed directly by PostProcessPipeline.
    pub fn with_postprocess_output(mut self, enable: bool) -> Self {
        if enable {
            self.postprocess_output = Some("DisplayBlock/postprocess".to_string());
        } else {
            self.postprocess_output = None;
        }
        self
    }

    /// Set custom post-process output tensor name.
    pub fn with_postprocess_tensor(mut self, name: &str) -> Self {
        self.postprocess_output = Some(name.to_string());
        self
    }
    /// Output is `[1,1,H,W/2]` INT32:
    /// lower 16 bits = pixel0.R|G, upper 16 bits = pixel1.B|A.
    /// Equivalent to `.with_output_format(OutputFormat::PackedRgb)`.
    pub fn with_pack_rgba(mut self, enable: bool) -> Self {
        if enable {
            self.output_format = OutputFormat::PackedRgb;
            self.pack_two_pixels = true;
        }
        self
    }

    /// Override adjacent-pixel packing for PackedRgb.
    pub fn with_packed_two_pixels(mut self, enable: bool) -> Self {
        self.pack_two_pixels = enable;
        self
    }

    /// Set the packed display row pitch in pixels (`0` keeps tight rows, the
    /// normal ISP case). See [`Self::output_stride`].
    pub fn with_output_stride(mut self, stride: u32) -> Self {
        self.output_stride = stride;
        self
    }

    /// Effective row pitch in pixels for a `width`-wide packed output.
    ///
    /// `0` (unset) is the tight pitch, so the normal path is byte-identical
    /// to having no stride at all. A stride narrower than the output is
    /// rejected: rows would overlap and the right edge would be lost.
    pub fn row_stride(&self, width: u32) -> Result<u32, String> {
        match self.output_stride {
            0 => Ok(width),
            stride if stride < width => Err(format!(
                "display output stride {stride} px is narrower than the {width} px output"
            )),
            stride => Ok(stride),
        }
    }
    /// Enable BGRA float `[0,255]` output via Conv(1×1) (FloatBgra format).
    /// Equivalent to `.with_output_format(OutputFormat::FloatBgra)`.
    pub fn with_bg4a(mut self, enable: bool) -> Self {
        if enable {
            self.output_format = OutputFormat::FloatBgra;
        }
        self
    }

    /// Returns true when no output format conversion (bg4a/pack_rgba) is needed.
    fn is_identity(&self) -> bool {
        self.output_format == OutputFormat::FloatRgb
    }

    /// Show/hide the `Conv(1×1)` permutation weights for the display format.
    ///
    /// These must be ONNX **initializers**, not graph inputs.
    ///
    /// MNN's Vulkan convolution reads its kernel from the operator's own
    /// `Convolution2D::weight()` field. When that field is absent — which is the
    /// case when the weights arrive as a graph input — the creator zero-fills
    /// the kernel instead of sampling the input tensor:
    ///
    /// ```text
    /// VulkanConvolution.cpp:  if (nullptr != weightData) {...}
    ///                         else { memset(weight, 0, ...); }
    /// ```
    ///
    /// Bias is not affected, so the symptom is a frame whose alpha plane is 255
    /// and whose RGB planes are all zero. `DisplayBlock::conv_weights` therefore
    /// bakes the values into the graph, which is also what makes them visible to
    /// MNN's constant folding.
    pub fn conv_weights(&self) -> Option<(Vec<f32>, Vec<f32>)> {
        use OutputFormat::*;
        let oc = self.output_format.channel_count();
        let w = match self.output_format {
            FloatBgra | Float16Bgra | Bgra => vec![
                0.0f32, 0.0, 255.0, 0.0, //
                255.0, 0.0, 255.0, 0.0, //
                0.0, 0.0, 0.0, 0.0,
            ],
            Rgba => vec![
                255.0f32, 0.0, 0.0, 0.0, //
                255.0, 0.0, 0.0, 0.0, //
                255.0, 0.0, 0.0, 0.0,
            ],
            Argb => vec![
                0.0f32, 0.0, 0.0, 255.0, //
                0.0, 0.0, 0.0, 255.0, //
                0.0, 0.0, 0.0, 255.0,
            ],
            Abgr => vec![
                0.0f32, 0.0, 0.0, 0.0, //
                0.0, 255.0, 0.0, 255.0, //
                0.0, 255.0, 0.0, 0.0,
            ],
            Rgb => vec![
                255.0f32, 0.0, 0.0, //
                0.0, 255.0, 0.0, //
                0.0, 0.0, 255.0,
            ],
            Bgr => vec![
                0.0f32, 0.0, 255.0, //
                0.0, 255.0, 0.0, //
                255.0, 0.0, 0.0,
            ],
            _ => return None,
        };
        let bias = if oc == 4 {
            match self.output_format {
                Argb | Abgr => vec![255.0f32, 0.0, 0.0, 0.0],
                _ => vec![0.0f32, 0.0, 0.0, 255.0],
            }
        } else {
            vec![0.0f32; oc]
        };
        Some((w, bias))
    }

    fn packed_output_width(&self, width: i64) -> i64 {
        // The fused `isp.display_uint32_bgra` shader writes ONE uint32 per
        // pixel (BGRA bytes), not two pixels per word: its `pack_two_pixels`
        // attribute is ignored. Declaring W/2 here would allocate half the
        // words the shader writes and `copyToHostTensor` would return half a
        // frame. The primitive PackedRgb path does pack two pixels per word.
        if self.output_format == OutputFormat::PackedRgb
            && self.pack_two_pixels
            && self.opset_mode() != BlockOpsetMode::MnnIspMin
        {
            (width / 2).max(1)
        } else {
            width
        }
    }

    fn can_pack_two_pixels(&self) -> bool {
        self.output_format == OutputFormat::PackedRgb
            && self.pack_two_pixels
            && self.in_h.is_some()
            && self.in_w.is_some()
    }

    /// Return the effective input tensor name: `input_source` if set,
    /// otherwise `graph_input_name()`.
    fn effective_input(&self) -> String {
        if self.input_source.is_empty() {
            self.graph_input_name()
                .unwrap_or("DisplayBlock/frame")
                .to_string()
        } else {
            self.input_source.clone()
        }
    }
}

/// Builder methods for DisplayBlock
impl DisplayBlock {
    /// Set Vulkan shader workgroup size: (size_x, size_y).
    pub fn workgroup(mut self, size_x: u32, size_y: u32) -> Self {
        self.workgroup_size = (size_x, size_y);
        self
    }

    /// Set opset mode for this block (0=Primitive, 1=Custom, 2=MnnIspMin).
    pub fn with_opset_mode(mut self, mode: i32) -> Self {
        self.opset_mode_override = Some(match mode {
            0 => crate::pipeline::BlockOpsetMode::Primitive,
            1 => crate::pipeline::BlockOpsetMode::Custom,
            2 => crate::pipeline::BlockOpsetMode::MnnIspMin,
            _ => crate::pipeline::BlockOpsetMode::Primitive,
        });
        self
    }

    /// RGBA output: `[1,4,H,W]` float32 `[0,255]`.
    pub fn rgba(self) -> Self {
        self.with_output_format(OutputFormat::Rgba)
    }

    /// ARGB output: `[1,4,H,W]` float32 `[0,255]`.
    pub fn argb(self) -> Self {
        self.with_output_format(OutputFormat::Argb)
    }

    /// AGRB (ABGR) output: `[1,4,H,W]` float32 `[0,255]`.
    pub fn agbr(self) -> Self {
        self.with_output_format(OutputFormat::Abgr)
    }

    /// Emit MNN ISP min opset nodes — one `isp.display_*` dispatch for format
    /// conversion and packing. Gamma is encoded by the tone stage; the shader
    /// receives `gamma=1.0` so its own encode is an identity.
    fn emit_mnn_isp_min_nodes(&self) -> Vec<Vec<u8>> {
        let ns = self.tensor_ns();
        let inp = self.effective_input();
        let final_output = self.frame_tensor.clone();

        // Map OutputFormat to the correct isp.display_* op type.
        // MNN's VulkanFuse selects shaders by exact op type name (e.g.,
        // "isp.display_uint32_bgra"), not by reading an output_format attribute.
        let op_type = self.output_format.isp_display_op_type();

        // Build attributes for the isp.display shader
        let mut attrs = Vec::new();

        // Packing attribute: the fused shader writes one BGRA uint32 per pixel.
        attrs.push(Proto::attribute_int(
            "pack_two_pixels",
            if self.pack_two_pixels { 1 } else { 0 },
        ));

        // Concrete dimensions for the shader's dispatch bounds.
        if let (Some(h), Some(w)) = (self.in_h, self.in_w) {
            attrs.push(Proto::attribute_int("in_h", h));
            attrs.push(Proto::attribute_int("in_w", w));
        }

        // Workgroup size
        attrs.push(Proto::attribute_int(
            "workgroup_x",
            self.workgroup_size.0 as i64,
        ));
        attrs.push(Proto::attribute_int(
            "workgroup_y",
            self.workgroup_size.1 as i64,
        ));

        // Post-process output
        if self.postprocess_output.is_some() {
            attrs.push(Proto::attribute_int("has_postprocess", 1));
        }

        // Mark the op elementwise so VulkanFuse derives the dispatch from the
        // input tensor and hot-swaps W/H into the params block. Without it the
        // shader's own `x >= w` test sees zeros and early-returns, leaving the
        // output tensor untouched — a black frame that no error mentions.
        attrs.push(Proto::attribute_int("elementwise", 1));

        // `isp.display` reads its gamma from binding 5 — a graph input the
        // engine writes, not a `const` attribute. The attribute form broke
        // `resizeSession` with COMPUTE_SIZE_ERROR, and leaving gamma unwritten
        // made `pow(x, 0)` a constant 1.0 (a white frame).
        let gamma = format!("{ns}/gamma");
        vec![Proto::node_with_domain(
            op_type,
            "isp",
            &[&inp, &gamma],
            &[&final_output],
            &attrs,
        )]
    }
}

impl IspBlock for DisplayBlock {
    fn kinds(&self) -> &'static [BlockKind] {
        &[BlockKind::Display]
    }
    fn id(&self) -> &str {
        &self.id
    }
    fn tensor_ns(&self) -> String {
        "DisplayBlock".to_string()
    }
    fn frame_tensor(&self) -> Option<&str> {
        Some(&self.frame_tensor)
    }
    fn input_source(&self) -> Option<&str> {
        Some(&self.input_source)
    }
    fn set_input_source(&mut self, name: &str) {
        self.input_source = name.to_string();
    }
    fn display_output_stride(&self) -> Option<u32> {
        (self.output_stride != 0).then_some(self.output_stride)
    }
    fn prev(&self) -> Option<&Box<dyn IspBlock>> {
        self.prev.as_ref()
    }
    fn set_prev(&mut self, block: Box<dyn IspBlock>) {
        self.prev = Some(block);
    }
    fn next(&self) -> Option<&Box<dyn IspBlock>> {
        self.next.as_ref()
    }
    fn set_next(&mut self, block: Box<dyn IspBlock>) {
        self.next = Some(block);
    }
    fn input_tensors(&self) -> Vec<String> {
        vec![self.input_source.clone()]
    }
    fn output_tensors(&self) -> Vec<String> {
        let mut tensors = vec![self.frame_tensor.clone()];
        if let Some(ref pp) = self.postprocess_output {
            tensors.push(pp.clone());
        }
        tensors
    }

    fn graph_output_name(&self) -> Option<&str> {
        Some(&self.frame_tensor)
    }

    /// The display stage is the last geometry stage of the chain: it reads the
    /// tail frame (post-CCM tail downscale, post orientation rotate) and
    /// writes the same extent. Reporting it gives a fused engine the chain's
    /// final display geometry without having to re-derive it from the tail
    /// blocks.
    fn declared_extents(&self) -> Option<((i64, i64), (i64, i64))> {
        let (h, w) = (self.in_h?, self.in_w?);
        if h <= 0 || w <= 0 {
            return None;
        }
        Some(((h, w), (h, w)))
    }

    fn input_value_info(&self) -> Option<Vec<u8>> {
        match (self.in_h, self.in_w) {
            (Some(h), Some(w)) => Some(Proto::value_info(
                &self.effective_input(),
                &[
                    Proto::tensor_dim_value(1),
                    Proto::tensor_dim_param("C"),
                    Proto::tensor_dim_value(h),
                    Proto::tensor_dim_value(w),
                ],
                1,
            )),
            _ => Some(Proto::value_info(
                &self.effective_input(),
                &[
                    Proto::tensor_dim_value(1),
                    Proto::tensor_dim_param("C"),
                    Proto::tensor_dim_param("H"),
                    Proto::tensor_dim_param("W"),
                ],
                1,
            )),
        }
    }

    fn output_value_info(&self) -> Option<Vec<u8>> {
        let ch = self.output_format.channel_count() as i64;
        let elem = self.output_format.onnx_elem_type();
        match (self.in_h, self.in_w) {
            (Some(h), Some(w)) => {
                let packed_ow = self.packed_output_width(w);
                Some(Proto::value_info(
                    &self.frame_tensor,
                    &[
                        Proto::tensor_dim_value(1),
                        Proto::tensor_dim_value(ch),
                        Proto::tensor_dim_value(h),
                        Proto::tensor_dim_value(packed_ow),
                    ],
                    elem,
                ))
            }
            _ => Some(Proto::value_info(
                &self.frame_tensor,
                &[
                    Proto::tensor_dim_value(1),
                    Proto::tensor_dim_value(ch),
                    Proto::tensor_dim_param("H"),
                    Proto::tensor_dim_param("W"),
                ],
                elem,
            )),
        }
    }

    fn nodes(&self) -> Vec<Vec<u8>> {
        // MNN ISP min mode emits one `isp.display_*` dispatch for format
        // conversion; the per-step nodes below do not apply.
        if self.opset_mode() == BlockOpsetMode::MnnIspMin {
            return self.emit_mnn_isp_min_nodes();
        }

        let ns = self.tensor_ns();
        let scale = format!("{}/scale", ns);
        let final_output = &self.frame_tensor;

        // Fast path: no rotation, FloatRgb output → Pow+Clip matching R6.
        // `gamma_exp` is neutral (1.0) because the tone stage owns gamma.
        if self.is_identity() {
            let gamma_exp = format!("{}/gamma_exp", ns);
            let gamma = format!("{}/gamma", ns);
            let zero = format!("{}/zero", ns);
            let one = format!("{}/one", ns);
            return vec![
                Proto::node(
                    "Pow",
                    &[&self.effective_input(), &gamma_exp],
                    &[&gamma],
                    &[],
                ),
                Proto::node("Clip", &[&gamma, &zero, &one], &[final_output], &[]),
            ];
        }

        let mut nodes: Vec<Vec<u8>> = Vec::new();
        // Keep intermediate tensor names alive across the function scope
        let mut tensor_pool: Vec<String> = Vec::new();
        let mut prev = self.effective_input();

        // Final: apply output format conversion
        use OutputFormat::*;
        match self.output_format {
            FloatRgb => {
                // Identity — Mul(1.0) for float [0,1] RGB
                if prev != *final_output {
                    nodes.push(Proto::node("Mul", &[&prev, &scale], &[final_output], &[]));
                }
            }
            Float16Rgb => {
                // Float RGB [0,1] → Cast(FLOAT→FLOAT16)
                let f32_out = format!("{}/f32", ns);
                nodes.push(Proto::node("Mul", &[&prev, &scale], &[&f32_out], &[]));
                tensor_pool.push(f32_out);
                let f32_ref = tensor_pool.last().unwrap().as_str();
                nodes.push(Proto::node(
                    "Cast",
                    &[f32_ref],
                    &[final_output],
                    &[Proto::attribute_int("to", 10)],
                )); // 10 = FLOAT16
            }
            Float16Bgra => {
                // Float BGRA [0,255] → Cast(FLOAT→FLOAT16)
                let conv_w = format!("{}/conv_w", ns);
                let conv_b = format!("{}/conv_b", ns);
                let conv_out = format!("{}/conv_out", ns);
                let f32_out = format!("{}/f32", ns);
                nodes.push(Proto::node(
                    "Conv",
                    &[&prev, &conv_w, &conv_b],
                    &[&conv_out],
                    &[
                        Proto::attribute_ints("kernel_shape", &[1, 1]),
                        Proto::attribute_int("group", 1),
                    ],
                ));
                tensor_pool.push(conv_out);
                nodes.push(Proto::node(
                    "Identity",
                    &[tensor_pool.last().unwrap()],
                    &[&f32_out],
                    &[],
                ));
                tensor_pool.push(f32_out);
                nodes.push(Proto::node(
                    "Cast",
                    &[tensor_pool.last().unwrap()],
                    &[final_output],
                    &[Proto::attribute_int("to", 10)],
                )); // 10 = FLOAT16
            }
            FloatBgra | Bgra | Rgba | Argb | Abgr | Rgb | Bgr => {
                // Conv(1×1) with format-specific weight permutation + scale(255) + alpha bias.
                // Output is always float [0,255] (u8 truncation happens in the consumer).
                let conv_w = format!("{}/conv_w", ns);
                let conv_b = format!("{}/conv_b", ns);
                let conv_out = format!("{}/conv_out", ns);
                nodes.push(Proto::node(
                    "Conv",
                    &[&prev, &conv_w, &conv_b],
                    &[&conv_out],
                    &[
                        Proto::attribute_ints("kernel_shape", &[1, 1]),
                        Proto::attribute_int("group", 1),
                    ],
                ));
                tensor_pool.push(conv_out);
                prev = tensor_pool.last().unwrap().clone();
                if prev != *final_output {
                    nodes.push(Proto::node("Identity", &[&prev], &[final_output], &[]));
                }
            }
            PackedRgb => {
                if self.can_pack_two_pixels() {
                    let pack_w = format!("{}/pack_pair_w", ns);
                    let pack_b = format!("{}/pack_pair_b", ns);
                    let conv_out = format!("{}/pack_conv_out", ns);
                    let cast_out = format!("{}/cast", ns);

                    nodes.push(Proto::node(
                        "Conv",
                        &[&prev, &pack_w, &pack_b],
                        &[&conv_out],
                        &[
                            Proto::attribute_ints("kernel_shape", &[1, 2]),
                            Proto::attribute_ints("strides", &[1, 2]),
                            Proto::attribute_ints("pads", &[0, 0, 0, 0]),
                            Proto::attribute_int("group", 1),
                        ],
                    ));
                    nodes.push(Proto::node(
                        "Cast",
                        &[&conv_out],
                        &[&cast_out],
                        &[Proto::attribute_int("to", 6)],
                    ));
                    if &cast_out != final_output {
                        nodes.push(Proto::node("Identity", &[&cast_out], &[final_output], &[]));
                    }
                } else {
                    // Per-pixel pack, matching the fused shader's ARGB8888
                    // word: Mul(255) -> Floor -> Clip(0,255) ->
                    // Mul(weights [65536,256,1])
                    // -> ReduceSum -> Cast(INT32) -> Add(0xFF000000).
                    // Output: [1,1,H,W] INT32, little-endian bytes B,G,R,A.
                    //
                    // The Floor quantizes each channel to an integer byte
                    // *before* the weighted sum, exactly as the fused
                    // `isp.display_uint32_bgra` shader and `anw/src/wgpu_pack.rs`
                    // do (`floor(v*255)` per channel). Shifting the fractional
                    // floats and truncating once at the Cast instead lets the R
                    // and G terms' fractional parts (v*255*65536, v*255*256)
                    // bleed into the lower bytes: the R fraction is not a
                    // multiple of 256, so it corrupts G and B per pixel — the
                    // device chroma-speckle corruption (R smooth, G/B noise).
                    // A defensive `Clip(0, 255)` after the Floor matches the
                    // references (`anw/src/wgpu_pack.rs`:
                    // `clamp(floor(v*255), 0, 255)`; burn's
                    // `pack_display_words`: `mul_scalar(255).clamp(0,255).floor()`).
                    // The tone stage clips to [0,1], so this is a no-op on
                    // well-formed graphs — but if tone ever emits outside [0,1]
                    // (misconfigured `inv_gamma <= 0`, or a future block skipping
                    // its Clip), `floor(v*255)` can reach 256+ and bleed into the
                    // next byte: the same fractional-bleed class, now on R. Clip
                    // is already used by the identity path and is lowered
                    // natively by MNN and burn.
                    let scale_255 = format!("{}/scale_255", ns);
                    let scaled = format!("{}/scaled", ns);
                    let floored = format!("{}/floored", ns);
                    let clipped = format!("{}/clipped", ns);
                    let clip_min = format!("{}/clip_min", ns);
                    let clip_max = format!("{}/clip_max", ns);
                    let pack_w = format!("{}/pack_w", ns);
                    let wweighted = format!("{}/wweighted", ns);
                    let rsum = format!("{}/rsum", ns);
                    let cast_out = format!("{}/cast", ns);
                    let alpha = format!("{}/alpha", ns);
                    let packed = format!("{}/packed", ns);
                    nodes.push(Proto::node("Mul", &[&prev, &scale_255], &[&scaled], &[]));
                    nodes.push(Proto::node("Floor", &[&scaled], &[&floored], &[]));
                    nodes.push(Proto::node(
                        "Clip",
                        &[&floored, &clip_min, &clip_max],
                        &[&clipped],
                        &[],
                    ));
                    nodes.push(Proto::node("Mul", &[&clipped, &pack_w], &[&wweighted], &[]));
                    // Since opset 13 `axes` is an *input*, not an attribute.
                    // MNN tolerates the attribute, but a spec-following
                    // runtime ignores it and reduces over every axis - which
                    // collapses the display to a single [1,1,1,1] pixel.
                    let axes = format!("{}/rsum_axes", ns);
                    nodes.push(Proto::node(
                        "ReduceSum",
                        &[&wweighted, &axes],
                        &[&rsum],
                        &[Proto::attribute_int("keepdims", 1)],
                    ));
                    nodes.push(Proto::node(
                        "Cast",
                        &[&rsum],
                        &[&cast_out],
                        &[Proto::attribute_int("to", 6)],
                    ));
                    // Alpha is added after the cast: 0xFF000000 does not fit
                    // an i32 positive value, so doing it in f32 first would
                    // lose the low bits of the colour.
                    nodes.push(Proto::node("Add", &[&cast_out, &alpha], &[&packed], &[]));
                    if &packed != final_output {
                        nodes.push(Proto::node("Identity", &[&packed], &[final_output], &[]));
                    }
                }
            }
        }

        // Add post-process output tensor if enabled
        if let Some(ref pp_tensor) = self.postprocess_output {
            // Post-process output is [1,3,H,W] float32 in [0,1] range
            // Take the RGB channels from the input (before any format conversion)
            let pp_scale = format!("{}/pp_scale", ns);
            // Input is [1,3,H,W] float [0,1] — just multiply by 1.0 (identity)
            // This gives us a clean float tensor for post-processing
            nodes.push(Proto::node(
                "Mul",
                &[&self.effective_input(), &pp_scale],
                &[pp_tensor],
                &[],
            ));
        }

        nodes
    }

    fn initializers(&self) -> Vec<Vec<u8>> {
        let mut out = Vec::new();
        // The per-pixel PackedRgb path adds the alpha byte after the INT32
        // cast; a constant initializer avoids a per-frame upload. clip_min /
        // clip_max bound the per-channel `Floor` output to [0, 255] so the
        // weighted sum can never bleed a channel past 255 (defensive clamp;
        // see the `Clip` node in `nodes()`).
        if self.output_format == OutputFormat::PackedRgb && !self.can_pack_two_pixels() {
            out.push(Proto::tensor_proto_int32_scalar(
                &format!("{}/alpha", self.tensor_ns()),
                Self::PACKED_RGB_ALPHA,
            ));
            out.push(Proto::tensor_proto_float_scalar(
                &format!("{}/clip_min", self.tensor_ns()),
                0.0f32,
            ));
            out.push(Proto::tensor_proto_float_scalar(
                &format!("{}/clip_max", self.tensor_ns()),
                255.0f32,
            ));
            out.push(Proto::tensor_proto_int64(
                &format!("{}/rsum_axes", self.tensor_ns()),
                &[1],
            ));
        }
        // The Conv(1×1) permutation must be a constant: MNN's Vulkan backend
        // reads kernels from the operator, and zero-fills when they are absent
        // (see `conv_weights`). Baked here they also survive constant folding.
        let Some((weights, bias)) = self.conv_weights() else {
            return out;
        };
        let ns = self.tensor_ns();
        let oc = self.output_format.channel_count() as i64;
        out.push(Proto::tensor_proto_float(
            &format!("{}/conv_w", ns),
            &[oc, 3, 1, 1],
            &weights,
        ));
        out.push(Proto::tensor_proto_float(
            &format!("{}/conv_b", ns),
            &[oc],
            &bias,
        ));
        out
    }

    fn extra_inputs(&self) -> Vec<(String, i64, Vec<i64>)> {
        use OutputFormat::*;
        let ns = self.tensor_ns();
        let mut inputs = Vec::new();
        // The fused rule takes gamma as an extra input; declare it for every
        // format so `set_extra_inputs` can write it regardless of which path
        // the graph composer picks.
        if self.opset_mode() == BlockOpsetMode::MnnIspMin {
            inputs.push((format!("{}/gamma", ns).to_string(), 1, vec![1]));
        }
        match self.output_format {
            FloatRgb | Float16Rgb => {
                // The identity path emits `Pow(x, gamma_exp)` and
                // `Clip(gamma, zero, one)`. Those three are graph tensors: an
                // undeclared node input is dropped by MNN's ONNX importer
                // ("has empty input"), the Pow loses its exponent and the
                // whole graph dies in the optimizer with a SIGSEGV. Declaring
                // them makes `set_extra_inputs` write real values.
                inputs.push((format!("{}/gamma_exp", ns).to_string(), 1, vec![]));
                inputs.push((format!("{}/zero", ns).to_string(), 1, vec![]));
                inputs.push((format!("{}/one", ns).to_string(), 1, vec![]));
            }
            PackedRgb => {
                inputs.push((format!("{}/scale_255", ns).to_string(), 1, vec![]));
                if self.can_pack_two_pixels() && self.in_h.is_some() && self.in_w.is_some() {
                    inputs.push((
                        format!("{}/pack_pair_w", ns).to_string(),
                        1,
                        vec![1, 4, 1, 2],
                    ));
                    inputs.push((format!("{}/pack_pair_b", ns).to_string(), 1, vec![1]));
                } else if !self.can_pack_two_pixels() {
                    inputs.push((format!("{}/pack_w", ns).to_string(), 1, vec![3, 1, 1]));
                }
            }
            // `FloatBgra`/`Bgra`/`Rgba`/... need a Conv(1×1), but its weights
            // are initializers, not graph inputs — see `initializers`.
            fmt @ (FloatBgra | Float16Bgra | Bgra | Rgba | Argb | Abgr | Rgb | Bgr) => {
                let _ = fmt;
            }
        }
        if self.postprocess_output.is_some() {
            inputs.push((format!("{}/pp_scale", ns).to_string(), 1, vec![]));
        }
        inputs
    }

    fn extra_input_defaults(&self) -> Vec<(String, Vec<u8>)> {
        use OutputFormat::*;
        let ns = self.tensor_ns();
        let mut defaults = Vec::new();
        match self.output_format {
            FloatRgb | Float16Rgb => {
                // Same three tensors as `extra_inputs`. Gamma is neutral: the
                // tone stage already encoded, so this Pow is an identity.
                defaults.push((
                    format!("{}/gamma_exp", ns).to_string(),
                    (1.0f32).to_ne_bytes().to_vec(),
                ));
                defaults.push((
                    format!("{}/zero", ns).to_string(),
                    (0.0f32).to_ne_bytes().to_vec(),
                ));
                defaults.push((
                    format!("{}/one", ns).to_string(),
                    (1.0f32).to_ne_bytes().to_vec(),
                ));
            }
            PackedRgb => {
                defaults.push((
                    format!("{}/scale_255", ns).to_string(),
                    (255.0f32).to_ne_bytes().to_vec(),
                ));
                if self.can_pack_two_pixels() && self.in_h.is_some() && self.in_w.is_some() {
                    // Two pixels per INT32 word, laid out the way the fused
                    // `isp.display_uint32_bgra` shader and burn's `decode_rgb`
                    // lay out BGRA: `word = R0<<16 | G0<<8 | B1` with the
                    // [0,1] planes scaled to bytes (255×). R0/G0 come from the
                    // even column, B1 from the odd one — the conv's 1×2 kernel
                    // with stride 2 reads exactly those taps. Byte 3 stays 0:
                    // the graph casts f32→INT32, so an alpha of 255 at bits
                    // 31:24 would push every word past i32::MAX and the cast
                    // is undefined there.
                    defaults.push((
                        format!("{}/pack_pair_w", ns).to_string(),
                        [
                            255.0f32 * 65_536.0,
                            0.0,
                            255.0 * 256.0,
                            0.0,
                            0.0,
                            255.0,
                            0.0,
                            0.0,
                        ]
                        .iter()
                        .flat_map(|v| v.to_ne_bytes())
                        .collect::<Vec<u8>>(),
                    ));
                    defaults.push((
                        format!("{}/pack_pair_b", ns).to_string(),
                        [0.0f32]
                            .iter()
                            .flat_map(|v| v.to_ne_bytes())
                            .collect::<Vec<u8>>(),
                    ));
                } else if !self.can_pack_two_pixels() {
                    defaults.push((
                        format!("{}/pack_w", ns).to_string(),
                        [
                            (1u32 << Self::PACKED_RGB_SHIFT_R) as f32,
                            (1u32 << Self::PACKED_RGB_SHIFT_G) as f32,
                            1.0f32,
                        ]
                        .iter()
                        .flat_map(|v| v.to_ne_bytes())
                        .collect::<Vec<u8>>(),
                    ));
                }
            }
            // Weights are initializers now (see `initializers`), so there is
            // nothing to upload per frame.
            FloatBgra | Float16Bgra | Bgra | Rgba | Argb | Abgr | Rgb | Bgr => {}
        }
        if self.postprocess_output.is_some() {
            defaults.push((
                format!("{}/pp_scale", ns).to_string(),
                (1.0f32).to_ne_bytes().to_vec(),
            ));
        }
        defaults
    }

    fn custom_op_types(&self) -> Option<&[&str]> {
        Some(&["isp.display"])
    }

    fn custom_opsets(&self) -> Vec<(String, i64)> {
        vec![("isp".to_string(), 1)]
    }

    fn opset_mode(&self) -> BlockOpsetMode {
        self.opset_mode_override.unwrap_or(BlockOpsetMode::Custom)
    }

    fn set_opset_mode(&mut self, mode: BlockOpsetMode) {
        self.opset_mode_override = Some(mode);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_display_id() {
        assert_eq!(DisplayBlock::new(1920).id(), "display");
    }

    #[test]
    fn test_display_with_output_format() {
        let b = DisplayBlock::new(1920).with_output_format(OutputFormat::Rgba);
        assert_eq!(b.target_width, 1920);
    }

    #[test]
    fn test_display_emit_onnx_rgb() {
        let mut b = DisplayBlock::new(1920).with_output_format(OutputFormat::FloatRgb);
        b.set_input_source("in/frame");
        let nodes = b.nodes();
        // FloatRgb emits at least one node
        assert!(!nodes.is_empty());
    }

    #[test]
    fn test_display_emit_onnx_rgba() {
        let mut b = DisplayBlock::new(1920).with_output_format(OutputFormat::Rgba);
        b.set_input_source("in/frame");
        let nodes = b.nodes();
        // Rgba uses Conv(1x1) for channel permutation
        assert!(!nodes.is_empty());
    }

    #[test]
    fn test_display_tensor_ns() {
        let b = DisplayBlock::new(640);
        assert!(!b.tensor_ns().is_empty());
    }

    #[test]
    fn fused_packed_rgb_declares_one_word_per_pixel() {
        let mut fused = DisplayBlock::new(640).with_output_format(OutputFormat::PackedRgb);
        fused.set_opset_mode(BlockOpsetMode::MnnIspMin);
        assert_eq!(fused.packed_output_width(640), 640);

        // The primitive path also declares one word per pixel by default; the
        // two-pixel pack is opt-in (`.with_pack_rgba(true)`).
        let primitive = DisplayBlock::new(640).with_output_format(OutputFormat::PackedRgb);
        assert_eq!(primitive.packed_output_width(640), 640);
    }

    #[test]
    fn primitive_packed_rgb_adds_alpha_after_cast() {
        // The ARGB8888 word needs alpha in bits 31:24, which does not fit a
        // positive i32, so it is added after the f32→INT32 cast.
        let block = DisplayBlock::new(640).with_output_format(OutputFormat::PackedRgb);
        let nodes = block.nodes();
        let ops: Vec<&str> = nodes.iter().map(|node| op_type(node)).collect();
        assert!(ops.contains(&"Cast"), "{ops:?}");
        assert!(ops.contains(&"Add"), "alpha must follow the cast: {ops:?}");
        // alpha (i32 scalar), clip_min / clip_max (f32 scalars, defensive clamp)
        // and rsum_axes (int64 [1]).
        assert_eq!(
            block.initializers().len(),
            4,
            "alpha, clip_min, clip_max and rsum_axes initializers"
        );
    }

    /// The defensive clamp is baked into the per-pixel PackedRgb pack: a
    /// `Clip(0,255)` sits between the per-channel `Floor` and the weighted-sum
    /// `Mul`, so `floor(v*255)` can never bleed into the next byte even if the
    /// tone stage ever left `[0,1]`. Inspects the generated ONNX node ops only
    /// — no MNN, GPU or device needed. Must FAIL without the clamp (no `Clip`
    /// between `Floor` and the weighted sum) and PASS with it.
    #[test]
    fn packed_rgb_per_pixel_pack_clamps_before_weighted_sum() {
        let block = DisplayBlock::new(640).with_output_format(OutputFormat::PackedRgb);
        let nodes = block.nodes();
        let ops: Vec<&str> = nodes.iter().map(|node| op_type(node)).collect();
        // Per-pixel pack: Mul(255) -> Floor -> Clip(0,255) -> Mul(pack_w) ->
        //   ReduceSum -> Cast(INT32) -> Add(alpha)
        assert!(
            ops.windows(3).any(|w| w == ["Mul", "Floor", "Clip"]),
            "expected Mul -> Floor -> Clip in the per-pixel pack, got {ops:?}"
        );
        assert!(
            ops.windows(2).any(|w| w == ["Clip", "Mul"]),
            "expected Clip -> Mul before the weighted sum, got {ops:?}"
        );
        let clip_ix = ops.iter().position(|o| *o == "Clip").expect("a Clip node");
        let reduce_ix = ops
            .iter()
            .position(|o| *o == "ReduceSum")
            .expect("a ReduceSum node");
        assert!(
            clip_ix < reduce_ix,
            "Clip must precede ReduceSum, got {ops:?}"
        );
    }

    /// Asserts the defensive-clamp bounds are plumbed as graph initializers
    /// (like `alpha`/`rsum_axes`), so no per-frame upload is needed.
    /// `initializers()` returns serialized TensorProto bytes; the tensor name
    /// (field 1, a length-prefixed UTF-8 string) appears literally within.
    /// No MNN, GPU or device needed.
    #[test]
    fn packed_rgb_per_pixel_pack_emits_clamp_constants() {
        let block = DisplayBlock::new(640).with_output_format(OutputFormat::PackedRgb);
        let inits = block.initializers();
        assert_eq!(
            inits.len(),
            4,
            "alpha, clip_min, clip_max and rsum_axes initializers"
        );
        let blob: Vec<u8> = inits.into_iter().flatten().collect();
        let text = String::from_utf8_lossy(&blob);
        assert!(text.contains("/clip_min"), "clip_min initializer missing");
        assert!(text.contains("/clip_max"), "clip_max initializer missing");
    }

    fn op_type(node: &[u8]) -> &str {
        assert_eq!(node[0], 0x22, "NodeProto.op_type must be field 4");
        let mut i = 1;
        let mut len = 0usize;
        let mut shift = 0;
        loop {
            let b = node[i];
            i += 1;
            len |= ((b & 0x7f) as usize) << shift;
            if b & 0x80 == 0 {
                break;
            }
            shift += 7;
        }
        std::str::from_utf8(&node[i..i + len]).unwrap()
    }

    /// The output stride is an address-span property: unset means the output
    /// width (byte-identical to no stride), a padded pitch is reported as-is,
    /// a narrower one is rejected, and the visible extent never moves.
    #[test]
    fn output_stride_defaults_to_the_width_and_rejects_a_narrower_one() {
        let tight = DisplayBlock::new(640).with_output_format(OutputFormat::PackedRgb);
        assert_eq!(tight.row_stride(640).unwrap(), 640);
        assert_eq!(tight.display_output_stride(), None);

        let padded = DisplayBlock::new(640)
            .with_output_format(OutputFormat::PackedRgb)
            .with_output_stride(768)
            .with_concrete_dims(480, 640);
        assert_eq!(padded.row_stride(640).unwrap(), 768);
        assert_eq!(padded.display_output_stride(), Some(768));
        // Geometry is the visible extent, not the pitch.
        assert_eq!(padded.declared_extents(), Some(((480, 640), (480, 640))));
        assert_eq!(padded.output_format.channel_count(), 1);

        let narrow = DisplayBlock::new(640)
            .with_output_format(OutputFormat::PackedRgb)
            .with_output_stride(600);
        assert!(narrow.row_stride(640).is_err());
    }

    #[test]
    fn fused_display_has_no_orientation_nodes() {
        let block = DisplayBlock::new(640)
            .with_output_format(OutputFormat::PackedRgb)
            .with_opset_mode(2)
            .with_concrete_dims(480, 640);
        let nodes = block.nodes();
        assert_eq!(nodes.len(), 1);
        assert!(op_type(&nodes[0]).starts_with("isp.display_"));
    }

    #[test]
    fn test_display_initializers() {
        // `DisplayBlock::new` defaults to `Bgra`, whose Conv weights are now
        // initializers rather than runtime defaults.
        let bgra = DisplayBlock::new(640);
        assert_eq!(bgra.extra_input_defaults().len(), 0);
        assert_eq!(bgra.initializers().len(), 2, "conv_w + conv_b");

        // `FloatRgb` takes the identity (Pow + Clip) path, which needs three
        // runtime tensors. They used to be emitted as node inputs without being
        // declared, so MNN dropped them and the optimizer crashed.
        let b = DisplayBlock::new(640).with_output_format(OutputFormat::FloatRgb);
        let inits = b.extra_input_defaults();
        // FloatRgb is the default output format here: gamma_exp, zero and one
        // are the three tensors the identity (Pow + Clip) path needs. They used
        // to be emitted as node inputs without being declared, so MNN dropped
        // them and the graph crashed in the optimizer.
        assert_eq!(inits.len(), 3);
        let names: Vec<&str> = inits.iter().map(|(n, _)| n.as_str()).collect();
        assert!(names.iter().any(|n| n.ends_with("/gamma_exp")), "{names:?}");
        assert!(names.iter().any(|n| n.ends_with("/zero")), "{names:?}");
        assert!(names.iter().any(|n| n.ends_with("/one")), "{names:?}");
    }
}
