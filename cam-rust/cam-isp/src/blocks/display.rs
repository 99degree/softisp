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
//!   The word's byte order is selected by `.with_display_pattern()` and
//!   baked into the pack at graph-build time (see [`DisplayPattern`]); the
//!   fused shader is fixed BGRA, so a non-default pattern falls back to the
//!   primitive pack.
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

/// Display output word pattern — the byte order of one packed display pixel.
///
/// Numbered like [`BayerPattern`](crate::blocks::BayerPattern): selected at
/// graph-build time and carried as a small int (the `bayer_pattern` idiom)
/// from the runtime config to the [`DisplayBlock`], which bakes the matching
/// pack into the graph. The default [`DisplayPattern::Bgra`] is today's
/// `isp.display_uint32_bgra` layout, so there is zero behaviour change until
/// a display is calibrated to another pattern.
///
/// Each variant names the four memory bytes of one packed pixel in address
/// order (the little-endian INT32 word is `byte3<<24 | byte2<<16 | byte1<<8
/// | byte0`):
///
/// | variant | byte0 | byte1 | byte2 | byte3   |
/// |---------|-------|-------|-------|---------|
/// | `Rgba`  | R     | G     | B     | A = 255 |
/// | `Bgra`  | B     | G     | R     | A = 255 |
/// | `Argb`  | A = 255 | R   | G     | B       |
/// | `Abgr`  | A = 255 | B   | G     | R       |
/// | `Rgbx`  | R     | G     | B     | unused, written 0 |
/// | `Xrgb`  | unused, written 0 | R | G | B       |
///
/// `Rgba` is the layout the fixed `R8G8B8A8_UNORM` output AHB samples with
/// byte0 -> R, so it is the pattern that shows correct colour on the
/// zero-copy GPU output path; `Bgra` is the legacy host-blit layout
/// (Android `RGBA_8888` is BGRA in memory).
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum DisplayPattern {
    /// Bytes `[R, G, B, A=255]` — correct colour into an `R8G8B8A8_UNORM`
    /// AHB (byte0 samples the R channel).
    Rgba = 0,
    /// Bytes `[B, G, R, A=255]` — the legacy host-blit layout and the
    /// default: what `isp.display_uint32_bgra` and the primitive pack emit
    /// today.
    #[default]
    Bgra = 1,
    /// Bytes `[A=255, R, G, B]`.
    Argb = 2,
    /// Bytes `[A=255, B, G, R]`.
    Abgr = 3,
    /// Bytes `[R, G, B, unused]` — the unused byte is written as 0.
    Rgbx = 4,
    /// Bytes `[unused, R, G, B]` — the unused byte is written as 0.
    Xrgb = 5,
}

impl DisplayPattern {
    /// Number of variants: the config accepts the numbers `0..COUNT`.
    pub const COUNT: i32 = 6;

    /// The discriminant as carried in config (`i32`), like `bayer_pattern`.
    pub fn as_i32(self) -> i32 {
        self as i32
    }

    /// Inverse of [`Self::as_i32`]; out-of-range falls back to
    /// [`DisplayPattern::Bgra`] (the builders log nothing — the runtime
    /// config parser is where a typo must be reported).
    pub fn from_i32(value: i32) -> Self {
        Self::try_from_i32(value).unwrap_or(Self::Bgra)
    }

    /// Like [`Self::from_i32`] but reports out-of-range instead of falling
    /// back, so the marker/config parser can warn on a typo.
    pub fn try_from_i32(value: i32) -> Option<Self> {
        match value {
            0 => Some(Self::Rgba),
            1 => Some(Self::Bgra),
            2 => Some(Self::Argb),
            3 => Some(Self::Abgr),
            4 => Some(Self::Rgbx),
            5 => Some(Self::Xrgb),
            _ => None,
        }
    }

    /// Parse a config value: a number `0..=COUNT` or a case-insensitive
    /// name (`rgba`, `bgra`, `argb`, `abgr`, `rgbx`, `xrgb`).
    pub fn parse(value: &str) -> Option<Self> {
        let text = value.trim();
        if let Ok(number) = text.parse::<i32>() {
            return Self::try_from_i32(number);
        }
        match text.to_ascii_lowercase().as_str() {
            "rgba" => Some(Self::Rgba),
            "bgra" => Some(Self::Bgra),
            "argb" => Some(Self::Argb),
            "abgr" => Some(Self::Abgr),
            "rgbx" => Some(Self::Rgbx),
            "xrgb" => Some(Self::Xrgb),
            _ => None,
        }
    }

    /// Lower-case name, for logs and the startup dump.
    pub fn name(self) -> &'static str {
        match self {
            Self::Rgba => "rgba",
            Self::Bgra => "bgra",
            Self::Argb => "argb",
            Self::Abgr => "abgr",
            Self::Rgbx => "rgbx",
            Self::Xrgb => "xrgb",
        }
    }

    /// Per-channel float weights `[R, G, B]` of the low-24-bit weighted pack
    /// (`DisplayBlock::nodes`): each channel times its byte place-value.
    ///
    /// A channel that lands in byte 3 weighs 0 here — the float sum must stay
    /// below `2^24` to stay exact in f32, so that channel is added by the
    /// high-byte extension after the INT32 cast (see
    /// [`Self::high_channel`]).
    pub fn pack_weights(self) -> [f32; 3] {
        let shift = |byte: u32| (1u32 << (byte * 8)) as f32;
        match self {
            // [R, G, B, A]: R@0, G@1, B@2.
            Self::Rgba => [shift(0), shift(1), shift(2)],
            // [B, G, R, A]: B@0, G@1, R@2 — the current BGRA pack.
            Self::Bgra => [shift(2), shift(1), shift(0)],
            // [A, R, G, B]: R@1, G@2, B@3 (high-byte extension).
            Self::Argb => [shift(1), shift(2), 0.0],
            // [A, B, G, R]: B@1, G@2, R@3 (high-byte extension).
            Self::Abgr => [0.0, shift(1), shift(2)],
            // [R, G, B, unused]: R@0, G@1, B@2.
            Self::Rgbx => [shift(0), shift(1), shift(2)],
            // [unused, R, G, B]: R@1, G@2, B@3 (high-byte extension).
            Self::Xrgb => [shift(1), shift(2), 0.0],
        }
    }

    /// Constant added after the INT32 cast for the fixed byte-0 slot (the
    /// alpha byte of `Argb`/`Abgr`), or `None` when byte 0 is a channel or
    /// unused.
    pub fn byte0_const(self) -> Option<i32> {
        match self {
            Self::Argb | Self::Abgr => Some(255),
            _ => None,
        }
    }

    /// Fixed word added after the cast when byte 3 is opaque alpha
    /// (`Bgra`/`Rgba`): `0xFF000000` as the signed word an INT32 cast yields
    /// (the same value [`DisplayBlock::PACKED_RGB_ALPHA`] carries).
    pub fn alpha_word(self) -> Option<i32> {
        match self {
            Self::Bgra | Self::Rgba => Some((255u32 << 24) as i32),
            _ => None,
        }
    }

    /// The channel index (0=R, 1=G, 2=B) whose byte is the word's byte 3,
    /// completed by the high-byte extension (one-hot Conv extract -> INT32
    /// cast -> BitShift into byte 3), or `None` when byte 3 is fixed (alpha
    /// or unused).
    pub fn high_channel(self) -> Option<usize> {
        match self {
            Self::Argb | Self::Xrgb => Some(2), // B
            Self::Abgr => Some(0),              // R
            _ => None,
        }
    }
}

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
    /// Byte order of the packed display word (`PackedRgb` output): selected
    /// at graph-build time and baked into the pack nodes, exactly like
    /// `bayer_pattern` selects the demosaic weights. Default `Bgra` = the
    /// layout `isp.display_uint32_bgra` emits, so the default changes nothing.
    pub display_pattern: DisplayPattern,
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
            display_pattern: DisplayPattern::default(),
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

    /// Select the packed display word's byte order (`PackedRgb` output).
    ///
    /// Baked into the graph at build time (the pack weights and the
    /// byte-3 extension follow the pattern); the engines transport the words
    /// unchanged. Default [`DisplayPattern::Bgra`]: byte-identical to the
    /// pack this block emitted before the pattern existed.
    pub fn with_display_pattern(mut self, pattern: DisplayPattern) -> Self {
        self.display_pattern = pattern;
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
        // frame. The primitive PackedRgb path does pack two pixels per word
        // — but only for the default BGRA pattern: the pair pack bakes the
        // BGRA byte order in, so a calibrated pattern falls back to the
        // per-pixel pack (one word per pixel either way).
        if self.output_format == OutputFormat::PackedRgb
            && self.pack_two_pixels
            && self.display_pattern == DisplayPattern::Bgra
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
            && self.display_pattern == DisplayPattern::Bgra
            && self.in_h.is_some()
            && self.in_w.is_some()
    }

    /// Whether the fused `isp.display_*` op is emitted.
    ///
    /// MNN ISP min mode fuses the display stage — except the packed word with
    /// a non-default pattern: the fused shader is fixed BGRA
    /// (`isp.display_uint32_bgra`), so a calibrated pattern falls back to the
    /// primitive pack, which bakes the pattern at graph-build time. Every
    /// other format keeps its fused op (the pattern only reorders the packed
    /// word).
    fn uses_fused_display(&self) -> bool {
        self.opset_mode() == BlockOpsetMode::MnnIspMin
            && !(self.output_format == OutputFormat::PackedRgb
                && self.display_pattern != DisplayPattern::Bgra)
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
    fn display_pattern(&self) -> Option<DisplayPattern> {
        Some(self.display_pattern)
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
        // conversion; the per-step nodes below do not apply. The packed word
        // with a calibrated pattern is the exception — the fused shader is
        // fixed BGRA, so it falls through to the primitive pack (see
        // `uses_fused_display`).
        if self.uses_fused_display() {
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
                    // Per-pixel pack, pattern-driven (the `display_pattern`
                    // selects the byte order at graph-build time, the
                    // `bayer_pattern` idiom):
                    //
                    //   Mul(255) -> Floor -> Clip(0,255)          [quantize]
                    //   Mul(pack_w) -> ReduceSum -> Cast(INT32)   [low 24 bits]
                    //   [Add(byte0)]                              [fixed byte 0]
                    //   [Conv(high) -> Cast -> BitShift -> Add]   [byte-3 channel]
                    //   [Add(alpha)]                              [fixed byte 3]
                    //
                    // Output: [1,1,H,W] INT32, one word per pixel in the
                    // pattern's byte order (default Bgra: little-endian bytes
                    // B,G,R,A — byte-identical to what this block emitted
                    // before the pattern existed).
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
                    //
                    // The float sum stays exact for every pattern: the
                    // byte-3 channel weighs 0 in `pack_w` (its weight would
                    // need 32 bits), so the sum is below 2^24 — f32
                    // represents every integer that size exactly. The byte-3
                    // slot is completed after the Cast instead:
                    // - fixed alpha (Bgra/Rgba): `Add(0xFF000000)` — the
                    //   word does not fit a positive i32, so it is added
                    //   after the cast (unchanged from before);
                    // - a colour channel (Argb/Abgr/Xrgb): the channel is
                    //   extracted with a one-hot Conv(1×1) — the same
                    //   initializer-weights mechanism the Conv formats use —
                    //   cast to INT32 and BitShift-ed LEFT into byte 3. The
                    //   shift wraps for values >= 128, which is exactly the
                    //   two's-complement byte the word needs (LLVM `shl` and
                    //   WGSL `<<` are both defined to discard shifted-out
                    //   bits);
                    // - unused (Rgbx): nothing — byte 3 stays 0.
                    //
                    // Every post-cast Add keeps the intermediate inside i32:
                    // the low part is <= 0x00FFFFFF and the byte-3 term is
                    // either <= 0x7F000000 or negative (the wrapped shift),
                    // so no checked-add overflows — the same invariant the
                    // alpha add has always relied on.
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
                    // The accumulator walks the post-cast steps in the order
                    // that keeps every intermediate inside i32: fixed byte 0
                    // first, then the byte-3 channel (possibly negative),
                    // then the fixed alpha word (negative, Bgra/Rgba).
                    let mut acc = cast_out.clone();
                    if self.display_pattern.byte0_const().is_some() {
                        let byte0 = format!("{}/byte0", ns);
                        let byte0_add = format!("{}/byte0_add", ns);
                        nodes.push(Proto::node("Add", &[&acc, &byte0], &[&byte0_add], &[]));
                        tensor_pool.push(byte0_add.clone());
                        acc = byte0_add;
                    }
                    if self.display_pattern.high_channel().is_some() {
                        let conv_high_w = format!("{}/conv_high_w", ns);
                        let conv_high_b = format!("{}/conv_high_b", ns);
                        let high_f = format!("{}/high_f", ns);
                        let high_i = format!("{}/high_i", ns);
                        let shift_high = format!("{}/shift_high", ns);
                        let high_s = format!("{}/high_s", ns);
                        let high_add = format!("{}/high_add", ns);
                        // One-hot Conv(1×1): the byte-3 channel, extracted as
                        // [1,1,H,W] float. Weights/bias are initializers (the
                        // `conv_weights` rule: MNN's Vulkan Conv zero-fills a
                        // kernel that arrives as a graph input).
                        nodes.push(Proto::node(
                            "Conv",
                            &[&clipped, &conv_high_w, &conv_high_b],
                            &[&high_f],
                            &[
                                Proto::attribute_ints("kernel_shape", &[1, 1]),
                                Proto::attribute_int("group", 1),
                            ],
                        ));
                        tensor_pool.push(high_f.clone());
                        tensor_pool.push(high_i.clone());
                        tensor_pool.push(high_s.clone());
                        nodes.push(Proto::node(
                            "Cast",
                            &[&high_f],
                            &[&high_i],
                            &[Proto::attribute_int("to", 6)],
                        ));
                        // BitShift LEFT by 24 places the channel byte in the
                        // word's top byte; the shift wraps for >= 128, which
                        // is the two's-complement byte the word needs.
                        nodes.push(Proto::node(
                            "BitShift",
                            &[&high_i, &shift_high],
                            &[&high_s],
                            &[Proto::attribute_string("direction", "LEFT")],
                        ));
                        nodes.push(Proto::node("Add", &[&acc, &high_s], &[&high_add], &[]));
                        tensor_pool.push(high_add.clone());
                        acc = high_add;
                    }
                    if self.display_pattern.alpha_word().is_some() {
                        // Alpha is added after the cast: 0xFF000000 does not
                        // fit an i32 positive value, so doing it in f32 first
                        // would lose the low bits of the colour.
                        let alpha = format!("{}/alpha", ns);
                        nodes.push(Proto::node("Add", &[&acc, &alpha], &[&packed], &[]));
                        if &packed != final_output {
                            nodes.push(Proto::node("Identity", &[&packed], &[final_output], &[]));
                        }
                    } else if &acc != final_output {
                        // Rgbx (and any pattern without a fixed alpha word):
                        // the accumulator IS the packed tensor; an Identity
                        // renames it to the block's output tensor.
                        nodes.push(Proto::node("Identity", &[&acc], &[final_output], &[]));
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
        // The per-pixel PackedRgb path completes the word after the INT32
        // cast; every constant it adds is an initializer, so no per-frame
        // upload is needed. clip_min / clip_max bound the per-channel `Floor`
        // output to [0, 255] so the weighted sum can never bleed a channel
        // past 255 (defensive clamp; see the `Clip` node in `nodes()`). The
        // pattern decides which byte-3/byte-0 constants exist:
        // - `alpha`: the fixed 0xFF000000 word (Bgra/Rgba byte 3);
        // - `byte0`: the fixed alpha byte 0 constant (Argb/Abgr);
        // - `conv_high_w`/`conv_high_b`/`shift_high`: the one-hot Conv that
        //   extracts the byte-3 channel + the INT32 shift placing it in byte
        //   3 (Argb/Abgr/Xrgb). The Conv weights are initializers by the same
        //   rule as `conv_weights`: MNN's Vulkan Conv zero-fills a kernel
        //   that arrives as a graph input.
        if self.output_format == OutputFormat::PackedRgb && !self.can_pack_two_pixels() {
            let ns = self.tensor_ns();
            if let Some(word) = self.display_pattern.alpha_word() {
                out.push(Proto::tensor_proto_int32_scalar(
                    &format!("{ns}/alpha"),
                    word,
                ));
            }
            if let Some(byte0) = self.display_pattern.byte0_const() {
                out.push(Proto::tensor_proto_int32_scalar(
                    &format!("{ns}/byte0"),
                    byte0,
                ));
            }
            if let Some(channel) = self.display_pattern.high_channel() {
                let mut weights = [0.0f32; 3];
                weights[channel] = 1.0;
                out.push(Proto::tensor_proto_float(
                    &format!("{ns}/conv_high_w"),
                    &[1, 3, 1, 1],
                    &weights,
                ));
                out.push(Proto::tensor_proto_float_scalar(
                    &format!("{ns}/conv_high_b"),
                    0.0f32,
                ));
                out.push(Proto::tensor_proto_int32_scalar(
                    &format!("{ns}/shift_high"),
                    24,
                ));
            }
            out.push(Proto::tensor_proto_float_scalar(
                &format!("{ns}/clip_min"),
                0.0f32,
            ));
            out.push(Proto::tensor_proto_float_scalar(
                &format!("{ns}/clip_max"),
                255.0f32,
            ));
            out.push(Proto::tensor_proto_int64(&format!("{ns}/rsum_axes"), &[1]));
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
        // the graph composer picks. Only when the fused op is actually
        // emitted: a calibrated packed-word pattern falls back to the
        // primitive pack, which has no gamma input.
        if self.uses_fused_display() {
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
                    // The pattern's channel place-values (R, G, B); the
                    // byte-3 channel weighs 0 and is added after the cast.
                    // Default Bgra: [1<<16, 1<<8, 1] — byte-identical to the
                    // constant this default carried before the pattern existed.
                    let weights = self.display_pattern.pack_weights();
                    defaults.push((
                        format!("{}/pack_w", ns).to_string(),
                        weights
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

    /// The numbering mirrors `BayerPattern`: fixed discriminants, an `i32`
    /// carry, and a parser accepting both the number and the name.
    #[test]
    fn display_pattern_numbering_and_parsing() {
        assert_eq!(DisplayPattern::Rgba.as_i32(), 0);
        assert_eq!(DisplayPattern::Bgra.as_i32(), 1);
        assert_eq!(DisplayPattern::Argb.as_i32(), 2);
        assert_eq!(DisplayPattern::Abgr.as_i32(), 3);
        assert_eq!(DisplayPattern::Rgbx.as_i32(), 4);
        assert_eq!(DisplayPattern::Xrgb.as_i32(), 5);
        assert_eq!(DisplayPattern::COUNT, 6);
        for pattern in [
            DisplayPattern::Rgba,
            DisplayPattern::Bgra,
            DisplayPattern::Argb,
            DisplayPattern::Abgr,
            DisplayPattern::Rgbx,
            DisplayPattern::Xrgb,
        ] {
            assert_eq!(DisplayPattern::from_i32(pattern.as_i32()), pattern);
            assert_eq!(DisplayPattern::parse(pattern.name()).unwrap(), pattern);
            assert_eq!(
                DisplayPattern::parse(&pattern.as_i32().to_string()).unwrap(),
                pattern
            );
        }
        // Out-of-range numbers and unknown names are reported, not guessed.
        assert_eq!(DisplayPattern::try_from_i32(6), None);
        assert_eq!(DisplayPattern::try_from_i32(-1), None);
        assert_eq!(DisplayPattern::parse("6"), None);
        assert_eq!(DisplayPattern::parse("nope"), None);
        // The config carry falls back to the default instead of failing.
        assert_eq!(DisplayPattern::from_i32(99), DisplayPattern::Bgra);
        // Case- and whitespace-insensitive, like the profile marker.
        assert_eq!(
            DisplayPattern::parse("  RGBA\n").unwrap(),
            DisplayPattern::Rgba
        );
        assert_eq!(DisplayPattern::parse("Bgra").unwrap(), DisplayPattern::Bgra);
    }

    /// The default pattern must be byte-identical to the pack that existed
    /// before `DisplayPattern`: BGRA weights, the alpha word after the cast,
    /// and no byte-0 constant or high-byte extension.
    #[test]
    fn bgra_pattern_is_the_byte_identical_default() {
        assert_eq!(DisplayBlock::new(640).display_pattern, DisplayPattern::Bgra);
        let pattern = DisplayPattern::Bgra;
        // The old constant: [1<<16, 1<<8, 1] for R, G, B.
        assert_eq!(
            pattern.pack_weights(),
            [
                (1u32 << DisplayBlock::PACKED_RGB_SHIFT_R) as f32,
                (1u32 << DisplayBlock::PACKED_RGB_SHIFT_G) as f32,
                1.0f32,
            ]
        );
        assert_eq!(pattern.alpha_word(), Some(DisplayBlock::PACKED_RGB_ALPHA));
        assert_eq!(pattern.byte0_const(), None);
        assert_eq!(pattern.high_channel(), None);
        // The graph shape is unchanged: alpha add after the cast, no
        // BitShift/Conv extension.
        let block = DisplayBlock::new(640).with_output_format(OutputFormat::PackedRgb);
        let nodes = block.nodes();
        let ops: Vec<&str> = nodes.iter().map(|node| op_type(node)).collect();
        assert!(!ops.contains(&"BitShift"), "{ops:?}");
        assert!(ops.contains(&"Add"), "{ops:?}");
        let defaults = block.extra_input_defaults();
        let pack_w = defaults
            .iter()
            .find(|(name, _)| name.ends_with("/pack_w"))
            .expect("pack_w default");
        let bytes: Vec<f32> = pack_w
            .1
            .chunks(4)
            .map(|c| f32::from_ne_bytes([c[0], c[1], c[2], c[3]]))
            .collect();
        assert_eq!(bytes, pattern.pack_weights());
    }

    /// `Rgba` keeps the float sum exact (every channel in bytes 0..2) and
    /// only reorders the weights; the alpha word still completes byte 3.
    #[test]
    fn rgba_pattern_reorders_the_pack_weights() {
        let pattern = DisplayPattern::Rgba;
        assert_eq!(
            pattern.pack_weights(),
            [(1u32 << 0) as f32, (1u32 << 8) as f32, (1u32 << 16) as f32]
        );
        assert_eq!(pattern.alpha_word(), Some(DisplayBlock::PACKED_RGB_ALPHA));
        assert_eq!(pattern.high_channel(), None);
        let block = DisplayBlock::new(640).with_output_format(OutputFormat::PackedRgb);
        let nodes = block.nodes();
        let ops: Vec<&str> = nodes.iter().map(|node| op_type(node)).collect();
        assert!(!ops.contains(&"BitShift"), "{ops:?}");
        // Same node count as the Bgra pack: the pattern only moves weights.
        let bgra_nodes = DisplayBlock::new(640)
            .with_output_format(OutputFormat::PackedRgb)
            .nodes();
        assert_eq!(nodes.len(), bgra_nodes.len());
    }

    /// The byte-3-channel patterns (Argb/Abgr/Xrgb) emit the high-byte
    /// extension: one-hot Conv extract -> INT32 cast -> BitShift -> add, with
    /// the Conv weights, bias and shift as initializers. Argb/Abgr also add
    /// the fixed byte-0 alpha constant.
    #[test]
    fn high_byte_patterns_emit_the_channel_extension() {
        for pattern in [
            DisplayPattern::Argb,
            DisplayPattern::Abgr,
            DisplayPattern::Xrgb,
        ] {
            let block = DisplayBlock::new(640)
                .with_output_format(OutputFormat::PackedRgb)
                .with_display_pattern(pattern);
            let nodes = block.nodes();
            let ops: Vec<&str> = nodes.iter().map(|node| op_type(node)).collect();
            assert!(ops.contains(&"Conv"), "{pattern:?} {ops:?}");
            assert!(ops.contains(&"BitShift"), "{pattern:?} {ops:?}");
            // Two casts: the low sum and the extracted channel.
            assert_eq!(
                ops.iter().filter(|&&op| op == "Cast").count(),
                2,
                "{pattern:?} {ops:?}"
            );
            let inits = block.initializers();
            let blob: Vec<u8> = inits.into_iter().flatten().collect();
            let text = String::from_utf8_lossy(&blob);
            assert!(text.contains("/conv_high_w"), "{pattern:?}");
            assert!(text.contains("/conv_high_b"), "{pattern:?}");
            assert!(text.contains("/shift_high"), "{pattern:?}");
            if pattern.byte0_const().is_some() {
                assert!(text.contains("/byte0"), "{pattern:?}");
            }
            // The byte-3 channel weighs 0 in the float pack (exactness).
            assert!(
                pattern.pack_weights().contains(&0.0),
                "{pattern:?} keeps the float sum under 2^24"
            );
        }
    }

    /// `Rgbx` writes byte 3 as 0: no alpha word, no extension, one fewer
    /// initializer than the alpha patterns.
    #[test]
    fn rgbx_pattern_leaves_byte_three_empty() {
        let pattern = DisplayPattern::Rgbx;
        assert_eq!(pattern.alpha_word(), None);
        assert_eq!(pattern.byte0_const(), None);
        assert_eq!(pattern.high_channel(), None);
        let block = DisplayBlock::new(640)
            .with_output_format(OutputFormat::PackedRgb)
            .with_display_pattern(pattern);
        let nodes = block.nodes();
        let ops: Vec<&str> = nodes.iter().map(|node| op_type(node)).collect();
        assert!(!ops.contains(&"BitShift"), "{ops:?}");
        // clip_min, clip_max, rsum_axes — no alpha, no extension constants.
        assert_eq!(block.initializers().len(), 3);
    }

    /// The fused `isp.display_*` shader is fixed BGRA: MNN ISP min mode keeps
    /// it only for the default pattern. A calibrated pattern falls back to
    /// the primitive pack (and drops the fused gamma input).
    #[test]
    fn fused_display_requires_the_default_pattern() {
        let fused = DisplayBlock::new(640)
            .with_output_format(OutputFormat::PackedRgb)
            .with_opset_mode(2)
            .with_concrete_dims(480, 640);
        assert!(fused.uses_fused_display());
        let nodes = fused.nodes();
        assert_eq!(nodes.len(), 1);
        assert!(op_type(&nodes[0]).starts_with("isp.display_"));
        assert!(fused
            .extra_inputs()
            .iter()
            .any(|(n, _, _)| n.ends_with("/gamma")));

        let calibrated = DisplayBlock::new(640)
            .with_output_format(OutputFormat::PackedRgb)
            .with_display_pattern(DisplayPattern::Rgba)
            .with_opset_mode(2)
            .with_concrete_dims(480, 640);
        assert!(!calibrated.uses_fused_display());
        let nodes = calibrated.nodes();
        assert!(nodes.len() > 1, "the primitive pack, not one fused op");
        assert!(
            !nodes
                .iter()
                .any(|node| op_type(node).starts_with("isp.display_")),
            "no fused op for a calibrated pattern"
        );
        assert!(
            !calibrated
                .extra_inputs()
                .iter()
                .any(|(n, _, _)| n.ends_with("/gamma")),
            "the primitive pack has no gamma input"
        );
    }

    /// The legacy two-pixels-per-word pack bakes the BGRA byte order in, so
    /// it stays a default-pattern-only opt-in: a calibrated pattern falls
    /// back to the one-word-per-pixel pack.
    #[test]
    fn two_pixel_pack_is_bgra_only() {
        let bgra = DisplayBlock::new(640)
            .with_output_format(OutputFormat::PackedRgb)
            .with_packed_two_pixels(true)
            .with_concrete_dims(480, 640);
        assert!(bgra.can_pack_two_pixels());
        assert_eq!(bgra.packed_output_width(640), 320);

        let rgba = DisplayBlock::new(640)
            .with_output_format(OutputFormat::PackedRgb)
            .with_packed_two_pixels(true)
            .with_display_pattern(DisplayPattern::Rgba)
            .with_concrete_dims(480, 640);
        assert!(!rgba.can_pack_two_pixels());
        assert_eq!(rgba.packed_output_width(640), 640);
    }
}
