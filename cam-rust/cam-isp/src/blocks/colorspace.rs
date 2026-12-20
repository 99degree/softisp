//! Color Space Conversion — RGB/HSV/LAB/YCbCr conversions.
//!
//! Enables perceptual color editing and advanced color processing.
//!
//! ## GPU (ONNX) Support
//!
//! The ONNX graphs are real implementations of the same math as the CPU
//! helpers below: RGB↔HSV via ReduceMax/ReduceMin plus masked hue sectors,
//! RGB↔LAB via the sRGB transfer curve, the D65 matrices and a piecewise
//! cube root, and RGB↔YCbCr via a full-range BT.601 1×1 convolution. All
//! graphs use only primitive ops already emitted elsewhere in this crate.

use crate::onnx::proto::Proto;
use crate::pipeline::BlockKind;
use crate::pipeline::IspBlock;

/// Color space conversion types.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ColorSpace {
    /// RGB to HSV conversion.
    RgbToHsv,
    /// HSV to RGB conversion.
    HsvToRgb,
    /// RGB to LAB conversion.
    RgbToLab,
    /// LAB to RGB conversion.
    LabToRgb,
    /// RGB to YCbCr conversion.
    RgbToYCbCr,
    /// YCbCr to RGB conversion.
    YCbCrToRgb,
}

/// Color space conversion block.
#[derive(Debug)]
pub struct ColorSpaceBlock {
    /// Conversion type.
    pub conversion: ColorSpace,
    /// Input tensor name (set by wire_blocks).
    input_source: String,
}

impl ColorSpaceBlock {
    /// Create with specific conversion.
    pub fn new(conversion: ColorSpace) -> Self {
        Self {
            conversion,
            input_source: String::new(),
        }
    }

    /// Create RGB to HSV converter.
    pub fn rgb_to_hsv() -> Self {
        Self::new(ColorSpace::RgbToHsv)
    }

    /// Create HSV to RGB converter.
    pub fn hsv_to_rgb() -> Self {
        Self::new(ColorSpace::HsvToRgb)
    }

    /// Create RGB to LAB converter.
    pub fn rgb_to_lab() -> Self {
        Self::new(ColorSpace::RgbToLab)
    }

    /// Create LAB to RGB converter.
    pub fn lab_to_rgb() -> Self {
        Self::new(ColorSpace::LabToRgb)
    }
}

impl IspBlock for ColorSpaceBlock {
    fn kinds(&self) -> &'static [BlockKind] {
        &[BlockKind::Colorspace]
    }

    fn stage_tuning(&self) -> crate::pipeline::StageTuning {
        crate::pipeline::StageTuning {
            colorspace: Some(self.conversion),
            ..Default::default()
        }
    }

    fn id(&self) -> &str {
        match self.conversion {
            ColorSpace::RgbToHsv => "rgb_to_hsv",
            ColorSpace::HsvToRgb => "hsv_to_rgb",
            ColorSpace::RgbToLab => "rgb_to_lab",
            ColorSpace::LabToRgb => "lab_to_rgb",
            ColorSpace::RgbToYCbCr => "rgb_to_ycbcr",
            ColorSpace::YCbCrToRgb => "ycbcr_to_rgb",
        }
    }

    fn tensor_ns(&self) -> String {
        format!("ColorSpace{:?}", self.conversion)
    }

    fn input_source(&self) -> Option<&str> {
        if self.input_source.is_empty() {
            Some(match self.conversion {
                ColorSpace::RgbToHsv => "rgb_to_hsv/input",
                ColorSpace::HsvToRgb => "hsv_to_rgb/input",
                ColorSpace::RgbToLab => "rgb_to_lab/input",
                ColorSpace::LabToRgb => "lab_to_rgb/input",
                ColorSpace::RgbToYCbCr => "rgb_to_ycbcr/input",
                ColorSpace::YCbCrToRgb => "ycbcr_to_rgb/input",
            })
        } else {
            Some(&self.input_source)
        }
    }

    fn set_input_source(&mut self, name: &str) {
        self.input_source = name.into();
    }

    fn frame_tensor(&self) -> Option<&str> {
        Some(match self.conversion {
            ColorSpace::RgbToHsv => "rgb_to_hsv/output",
            ColorSpace::HsvToRgb => "hsv_to_rgb/output",
            ColorSpace::RgbToLab => "rgb_to_lab/output",
            ColorSpace::LabToRgb => "lab_to_rgb/output",
            ColorSpace::RgbToYCbCr => "rgb_to_ycbcr/output",
            ColorSpace::YCbCrToRgb => "ycbcr_to_rgb/output",
        })
    }

    fn prev(&self) -> Option<&Box<dyn IspBlock>> {
        None
    }

    fn set_prev(&mut self, _block: Box<dyn IspBlock>) {}

    fn next(&self) -> Option<&Box<dyn IspBlock>> {
        None
    }

    fn set_next(&mut self, _block: Box<dyn IspBlock>) {}

    fn nodes(&self) -> Vec<Vec<u8>> {
        match self.conversion {
            ColorSpace::RgbToHsv => self.rgb_to_hsv_nodes(),
            ColorSpace::HsvToRgb => self.hsv_to_rgb_nodes(),
            ColorSpace::RgbToLab => self.rgb_to_lab_nodes(),
            ColorSpace::LabToRgb => self.lab_to_rgb_nodes(),
            ColorSpace::RgbToYCbCr => self.rgb_to_ycbcr_nodes(),
            ColorSpace::YCbCrToRgb => self.ycbcr_to_rgb_nodes(),
        }
    }

    fn initializers(&self) -> Vec<Vec<u8>> {
        self.conversion_initializers()
    }
}

// ── CPU-side conversion helpers ─────────────────────────────────
// Allow dead_code: these are public API called by external consumers
// (CPU pipeline post-processing), not directly from library code.

/// Convert a planar float RGB pixel (r, g, b in [0,1]) to HSV.
/// Returns (h, s, v) where h ∈ [0, 360), s ∈ [0, 1], v ∈ [0, 1].
#[allow(dead_code)]
#[inline]
pub fn rgb_to_hsv_pixel(r: f32, g: f32, b: f32) -> (f32, f32, f32) {
    let v = r.max(g).max(b);
    let min = r.min(g).min(b);
    let delta = v - min;

    if delta < 1e-8 || v < 1e-8 {
        return (0.0, 0.0, v); // achromatic
    }

    let s = delta / v;
    let h = if v == r {
        60.0 * (((g - b) / delta).rem_euclid(6.0))
    } else if v == g {
        60.0 * ((b - r) / delta + 2.0)
    } else {
        60.0 * ((r - g) / delta + 4.0)
    };

    (h.clamp(0.0, 360.0), s, v)
}

/// Convert an HSV pixel (h ∈ [0, 360), s ∈ [0, 1], v ∈ [0, 1]) to RGB.
/// Returns (r, g, b) in [0, 1].
#[allow(dead_code)]
#[inline]
pub fn hsv_to_rgb_pixel(h: f32, s: f32, v: f32) -> (f32, f32, f32) {
    if s < 1e-8 {
        return (v, v, v); // achromatic
    }

    let h_norm = (h / 60.0).rem_euclid(6.0);
    let i = h_norm.floor() as i32;
    let f = h_norm - h_norm.floor();
    let p = v * (1.0 - s);
    let q = v * (1.0 - s * f);
    let t = v * (1.0 - s * (1.0 - f));

    match i {
        0 => (v, t, p),
        1 => (q, v, p),
        2 => (p, v, t),
        3 => (p, q, v),
        4 => (t, p, v),
        5 => (v, p, q),
        _ => (v, p, q),
    }
}

/// Convert a planar float RGB buffer (interleaved rrr... ggg... bbb...)
/// to HSV in-place. Each channel has `len` elements.
#[allow(dead_code)]
pub fn rgb_to_hsv_plane(r: &mut [f32], g: &mut [f32], b: &mut [f32]) {
    assert_eq!(r.len(), g.len());
    assert_eq!(g.len(), b.len());
    for i in 0..r.len() {
        let (h, s, v) = rgb_to_hsv_pixel(r[i], g[i], b[i]);
        // Stash H in R channel, S in G, V in B
        r[i] = h / 360.0; // normalize to [0,1]
        g[i] = s;
        b[i] = v;
    }
}

/// Convert a planar float HSV buffer (interleaved hhh... sss... vvv...)
/// to RGB in-place. Each channel has `len` elements.
/// H is expected normalized to [0,1]; S,V in [0,1].
#[allow(dead_code)]
pub fn hsv_to_rgb_plane(h: &mut [f32], s: &mut [f32], v: &mut [f32]) {
    assert_eq!(h.len(), s.len());
    assert_eq!(s.len(), v.len());
    for i in 0..h.len() {
        let (r, g, b) = hsv_to_rgb_pixel(h[i] * 360.0, s[i], v[i]);
        h[i] = r;
        s[i] = g;
        v[i] = b;
    }
}

/// Convert a flat interleaved RGB buffer [r,g,b,r,g,b,...] to HSV in-place.
/// `data` length must be a multiple of 3.
#[allow(dead_code)]
pub fn rgb_to_hsv_interleaved(data: &mut [f32]) {
    assert_eq!(data.len() % 3, 0);
    let (pixels, _) = data.as_chunks_mut::<3>();
    for pixel in pixels {
        let (h, s, v) = rgb_to_hsv_pixel(pixel[0], pixel[1], pixel[2]);
        pixel[0] = h / 360.0;
        pixel[1] = s;
        pixel[2] = v;
    }
}

/// Convert a flat interleaved HSV buffer [h,s,v,h,s,v,...] to RGB in-place.
/// `data` length must be a multiple of 3. H expected normalized to [0,1].
#[allow(dead_code)]
pub fn hsv_to_rgb_interleaved(data: &mut [f32]) {
    assert_eq!(data.len() % 3, 0);
    let (pixels, _) = data.as_chunks_mut::<3>();
    for pixel in pixels {
        let (r, g, b) = hsv_to_rgb_pixel(pixel[0] * 360.0, pixel[1], pixel[2]);
        pixel[0] = r;
        pixel[1] = g;
        pixel[2] = b;
    }
}

/// RGB to LAB (simplified using D65 illuminant).
/// Input sRGB [0,1], output L [0,100], a [-128,127], b [-128,127].
#[allow(dead_code)]
#[allow(clippy::excessive_precision)]
#[inline]
pub fn rgb_to_lab_pixel(r: f32, g: f32, b: f32) -> (f32, f32, f32) {
    // sRGB linearize
    let lin = |c: f32| {
        if c <= 0.04045_f32 {
            c / 12.92_f32
        } else {
            ((c + 0.055_f32) / 1.055_f32).powf(2.4_f32)
        }
    };
    let rl = lin(r);
    let gl = lin(g);
    let bl = lin(b);

    // D65 XYZ from linear sRGB
    let x = 0.4124564_f32 * rl + 0.3575761_f32 * gl + 0.1804375_f32 * bl;
    let y = 0.2126729_f32 * rl + 0.7151522_f32 * gl + 0.0721750_f32 * bl;
    let z = 0.0193339_f32 * rl + 0.1191920_f32 * gl + 0.9503041_f32 * bl;

    // XYZ → LAB
    let xn = 0.95047_f32;
    let yn = 1.00000_f32;
    let zn = 1.08883_f32;

    let f = |t: f32| {
        if t > 0.008856_f32 {
            t.powf(1.0_f32 / 3.0_f32)
        } else {
            (7.787_f32 * t) + 16.0_f32 / 116.0_f32
        }
    };

    let fx = f(x / xn);
    let fy = f(y / yn);
    let fz = f(z / zn);

    let l = 116.0_f32 * fy - 16.0_f32;
    let a = 500.0_f32 * (fx - fy);
    let b = 200.0_f32 * (fy - fz);

    (l, a, b)
}

/// Convert a planar float RGB buffer to LAB in-place.
#[allow(dead_code)]
pub fn rgb_to_lab_plane(r: &mut [f32], g: &mut [f32], b: &mut [f32]) {
    assert_eq!(r.len(), g.len());
    assert_eq!(g.len(), b.len());
    for i in 0..r.len() {
        let (l, a, lab_b) = rgb_to_lab_pixel(r[i], g[i], b[i]);
        r[i] = l / 100.0;
        g[i] = a / 128.0;
        b[i] = lab_b / 128.0;
    }
}

// ── ONNX node builders ──────────────────────────────────────────

impl ColorSpaceBlock {
    fn input_or_source(&self) -> String {
        if self.input_source.is_empty() {
            format!("{}/input", self.id())
        } else {
            self.input_source.clone()
        }
    }

    /// Scalar constants referenced by the graph for this conversion.
    fn scalar_consts(&self) -> Vec<(&'static str, f32)> {
        match self.conversion {
            ColorSpace::RgbToHsv => vec![
                ("zero", 0.0),
                ("one", 1.0),
                ("two", 2.0),
                ("four", 4.0),
                ("sixty", 60.0),
                ("three_sixty", 360.0),
                ("eps", 1e-8),
            ],
            ColorSpace::HsvToRgb => vec![
                ("zero", 0.0),
                ("one", 1.0),
                ("six", 6.0),
                ("sixty", 60.0),
                ("three_sixty", 360.0),
                ("half", 0.5),
                ("i0", 0.0),
                ("i1", 1.0),
                ("i2", 2.0),
                ("i3", 3.0),
                ("i4", 4.0),
                ("i5", 5.0),
            ],
            ColorSpace::RgbToLab => vec![
                ("one", 1.0),
                ("thr_srgb", 0.04045),
                ("c12_92", 12.92),
                ("c0_055", 0.055),
                ("c1_055", 1.055),
                ("exp_srgb", 2.4),
                ("eps_lab", 0.008856),
                ("c7_787", 7.787),
                ("c16_116", 16.0 / 116.0),
                ("one_third", 1.0 / 3.0),
                ("c116", 116.0),
                ("c16", 16.0),
                ("c500", 500.0),
                ("c200", 200.0),
                ("hundred", 100.0),
                ("c128", 128.0),
            ],
            ColorSpace::LabToRgb => vec![
                ("zero", 0.0),
                ("one", 1.0),
                ("hundred", 100.0),
                ("c128", 128.0),
                ("c116", 116.0),
                ("c16", 16.0),
                ("c500", 500.0),
                ("c200", 200.0),
                ("eps_lab", 0.008856),
                ("c7_787", 7.787),
                ("c16_116", 16.0 / 116.0),
                ("thr_srgb", 0.0031308),
                ("c12_92", 12.92),
                ("c1_055", 1.055),
                ("c0_055", 0.055),
                ("inv_srgb_exp", 1.0 / 2.4),
            ],
            ColorSpace::RgbToYCbCr | ColorSpace::YCbCrToRgb => {
                vec![("zero", 0.0), ("one", 1.0)]
            }
        }
    }

    /// Initializers for this conversion: scalar constants, gather indices and
    /// the color matrices used by the 1×1 `Conv` stages.
    fn conversion_initializers(&self) -> Vec<Vec<u8>> {
        let ns = self.tensor_ns();
        let mut out: Vec<Vec<u8>> = self
            .scalar_consts()
            .into_iter()
            .map(|(key, value)| Proto::tensor_proto_float_scalar(&format!("{ns}/{key}"), value))
            .collect();

        match self.conversion {
            ColorSpace::RgbToHsv
            | ColorSpace::HsvToRgb
            | ColorSpace::RgbToLab
            | ColorSpace::LabToRgb => {
                for (i, key) in ["idx0", "idx1", "idx2"].iter().enumerate() {
                    out.push(Proto::tensor_proto_int64(
                        &format!("{ns}/{key}"),
                        &[i as i64],
                    ));
                }
            }
            _ => {}
        }

        // The RGB→HSV graph reduces the channel axis; opset 18 takes the axes
        // as an input (see `rgb_to_hsv_nodes`).
        if matches!(self.conversion, ColorSpace::RgbToHsv) {
            out.push(Proto::tensor_proto_int64(
                &format!("{ns}/reduce_axes"),
                &[1],
            ));
        }

        match self.conversion {
            ColorSpace::RgbToLab => {
                // D65 XYZ matrix from linear sRGB, rows pre-divided by the
                // white point so the Conv output is already X/Xn, Y/Yn, Z/Zn.
                let xn = 0.95047_f32;
                let yn = 1.0_f32;
                let zn = 1.08883_f32;
                let xyz = [
                    0.4124564 / xn,
                    0.3575761 / xn,
                    0.1804375 / xn,
                    0.2126729 / yn,
                    0.7151522 / yn,
                    0.072_175 / yn,
                    0.0193339 / zn,
                    0.119_192 / zn,
                    0.9503041 / zn,
                ];
                out.push(Proto::tensor_proto_float(
                    &format!("{ns}/xyz_w"),
                    &[3, 3, 1, 1],
                    &xyz,
                ));
                out.push(Proto::tensor_proto_float(
                    &format!("{ns}/zero_bias"),
                    &[3],
                    &[0.0; 3],
                ));
            }
            ColorSpace::LabToRgb => {
                // Inverse D65 XYZ→linear sRGB matrix, columns pre-multiplied by
                // the white point (X = fx·Xn) so the Conv can take f directly.
                let white = [0.95047_f32, 1.0_f32, 1.08883_f32];
                let m = [
                    3.2404542_f32,
                    -1.5371385,
                    -0.4985314,
                    -0.969_266,
                    1.8760108,
                    0.041_556,
                    0.0556434,
                    -0.2040259,
                    1.0572252,
                ];
                let mut w = [0.0_f32; 9];
                for row in 0..3 {
                    for col in 0..3 {
                        w[row * 3 + col] = m[row * 3 + col] * white[col];
                    }
                }
                out.push(Proto::tensor_proto_float(
                    &format!("{ns}/rgb_w"),
                    &[3, 3, 1, 1],
                    &w,
                ));
                out.push(Proto::tensor_proto_float(
                    &format!("{ns}/zero_bias"),
                    &[3],
                    &[0.0; 3],
                ));
            }
            ColorSpace::RgbToYCbCr => {
                // Full-range BT.601: Y = 0.299R + 0.587G + 0.114B, chroma
                // centred on 0.5.
                let w = [
                    0.299_f32, 0.587, 0.114, -0.168736, -0.331264, 0.5, 0.5, -0.418688, -0.081312,
                ];
                out.push(Proto::tensor_proto_float(
                    &format!("{ns}/ycbcr_w"),
                    &[3, 3, 1, 1],
                    &w,
                ));
                out.push(Proto::tensor_proto_float(
                    &format!("{ns}/ycbcr_b"),
                    &[3],
                    &[0.0, 0.5, 0.5],
                ));
            }
            ColorSpace::YCbCrToRgb => {
                // Inverse BT.601. The −0.5 chroma offset is folded into the
                // bias so no separate Sub is needed.
                let w = [
                    1.0_f32, 0.0, 1.402, 1.0, -0.344136, -0.714136, 1.0, 1.772, 0.0,
                ];
                let b = [-0.701, 0.529136, -0.886];
                out.push(Proto::tensor_proto_float(
                    &format!("{ns}/rgb_w"),
                    &[3, 3, 1, 1],
                    &w,
                ));
                out.push(Proto::tensor_proto_float(&format!("{ns}/rgb_b"), &[3], &b));
            }
            _ => {}
        }
        out
    }

    /// Weighted sum of selected values: `Σ mask_k · values[idx_k]`.
    fn weighted_sum(
        nodes: &mut Vec<Vec<u8>>,
        ns: &str,
        prefix: &str,
        masks: &[String],
        values: &[String],
        idx: &[usize],
    ) -> String {
        let mut acc: Option<String> = None;
        for (k, (mask, &vi)) in masks.iter().zip(idx).enumerate() {
            let prod = format!("{ns}/{prefix}_prod{k}");
            nodes.push(Proto::node(
                "Mul",
                &[mask.as_str(), values[vi].as_str()],
                &[&prod],
                &[],
            ));
            acc = Some(match acc {
                None => prod,
                Some(prev) => {
                    let sum = format!("{ns}/{prefix}_sum{k}");
                    nodes.push(Proto::node("Add", &[&prev, &prod], &[&sum], &[]));
                    sum
                }
            });
        }
        acc.expect("weighted_sum needs at least one term")
    }

    fn rgb_to_hsv_nodes(&self) -> Vec<Vec<u8>> {
        // Mirrors `rgb_to_hsv_pixel`: V = max, S = delta/V, hue by sector.
        // The hue is emitted as H/360 so the output layout is [H,S,V], matching
        // `rgb_to_hsv_plane` (H stashed normalised, S, V).
        let ns = self.tensor_ns();
        let c = |key: &str| format!("{ns}/{key}");
        let input = self.input_or_source();
        let output = self.frame_tensor().unwrap_or("colorspace/output");
        let mut nodes: Vec<Vec<u8>> = Vec::new();

        let (r, g, b) = (c("r"), c("g"), c("b"));
        for (key, name) in [("idx0", &r), ("idx1", &g), ("idx2", &b)] {
            nodes.push(Proto::node(
                "Gather",
                &[&input, &c(key)],
                &[name],
                &[Proto::attribute_int("axis", 1)],
            ));
        }

        let (v, mn) = (c("v"), c("mn"));
        // Since opset 18 the reduction axes are an input, not an attribute.
        let axes = c("reduce_axes");
        let keepdims = [Proto::attribute_int("keepdims", 1)];
        nodes.push(Proto::node("ReduceMax", &[&input, &axes], &[&v], &keepdims));
        nodes.push(Proto::node(
            "ReduceMin",
            &[&input, &axes],
            &[&mn],
            &keepdims,
        ));

        let delta = c("delta");
        nodes.push(Proto::node("Sub", &[&v, &mn], &[&delta], &[]));
        let delta_safe = c("delta_safe");
        nodes.push(Proto::node(
            "Max",
            &[&delta, &c("eps")],
            &[&delta_safe],
            &[],
        ));

        let chroma = c("chroma");
        nodes.push(Proto::node(
            "Greater",
            &[&delta, &c("eps")],
            &[&chroma],
            &[],
        ));
        let chroma_f = c("chroma_f");
        nodes.push(Proto::node(
            "Cast",
            &[&chroma],
            &[&chroma_f],
            &[Proto::attribute_int("to", 1)],
        ));

        let v_safe = c("v_safe");
        nodes.push(Proto::node("Max", &[&v, &c("eps")], &[&v_safe], &[]));
        let s_raw = c("s_raw");
        nodes.push(Proto::node("Div", &[&delta, &v_safe], &[&s_raw], &[]));
        let s = c("s");
        nodes.push(Proto::node("Mul", &[&s_raw, &chroma_f], &[&s], &[]));

        // Hue candidates, one per max-channel branch.
        let d1 = c("d1");
        nodes.push(Proto::node("Sub", &[&g, &b], &[&d1], &[]));
        let d1n = c("d1n");
        nodes.push(Proto::node("Div", &[&d1, &delta_safe], &[&d1n], &[]));
        let hr0 = c("hr0");
        nodes.push(Proto::node("Mul", &[&d1n, &c("sixty")], &[&hr0], &[]));
        let hr_neg = c("hr_neg");
        nodes.push(Proto::node("Less", &[&hr0, &c("zero")], &[&hr_neg], &[]));
        let hr_neg_f = c("hr_neg_f");
        nodes.push(Proto::node(
            "Cast",
            &[&hr_neg],
            &[&hr_neg_f],
            &[Proto::attribute_int("to", 1)],
        ));
        let hr_wrap = c("hr_wrap");
        nodes.push(Proto::node(
            "Mul",
            &[&hr_neg_f, &c("three_sixty")],
            &[&hr_wrap],
            &[],
        ));
        let hr = c("hr");
        nodes.push(Proto::node("Add", &[&hr0, &hr_wrap], &[&hr], &[]));

        let d2 = c("d2");
        nodes.push(Proto::node("Sub", &[&b, &r], &[&d2], &[]));
        let d2n = c("d2n");
        nodes.push(Proto::node("Div", &[&d2, &delta_safe], &[&d2n], &[]));
        let d2p = c("d2p");
        nodes.push(Proto::node("Add", &[&d2n, &c("two")], &[&d2p], &[]));
        let hg = c("hg");
        nodes.push(Proto::node("Mul", &[&d2p, &c("sixty")], &[&hg], &[]));

        let d3 = c("d3");
        nodes.push(Proto::node("Sub", &[&r, &g], &[&d3], &[]));
        let d3n = c("d3n");
        nodes.push(Proto::node("Div", &[&d3, &delta_safe], &[&d3n], &[]));
        let d3p = c("d3p");
        nodes.push(Proto::node("Add", &[&d3n, &c("four")], &[&d3p], &[]));
        let hb = c("hb");
        nodes.push(Proto::node("Mul", &[&d3p, &c("sixty")], &[&hb], &[]));

        // Max-channel masks, with the same r > g > b priority as the CPU
        // helper's `if v == r / v == g / else`.
        let mut equal_masks: Vec<String> = Vec::new();
        for (key, channel) in [("r", &r), ("g", &g), ("b", &b)] {
            let diff = c(&format!("v_{key}"));
            nodes.push(Proto::node("Sub", &[&v, channel], &[&diff], &[]));
            let abs = c(&format!("v_{key}_abs"));
            nodes.push(Proto::node("Abs", &[&diff], &[&abs], &[]));
            let pred = c(&format!("m_{key}_b"));
            nodes.push(Proto::node("Less", &[&abs, &c("eps")], &[&pred], &[]));
            let mask = c(&format!("m_{key}0"));
            nodes.push(Proto::node(
                "Cast",
                &[&pred],
                &[&mask],
                &[Proto::attribute_int("to", 1)],
            ));
            equal_masks.push(mask);
        }

        let one_minus_r = c("one_minus_r");
        nodes.push(Proto::node(
            "Sub",
            &[&c("one"), &equal_masks[0]],
            &[&one_minus_r],
            &[],
        ));
        let mg = c("mg");
        nodes.push(Proto::node(
            "Mul",
            &[&equal_masks[1], &one_minus_r],
            &[&mg],
            &[],
        ));
        let one_minus_g = c("one_minus_g");
        nodes.push(Proto::node(
            "Sub",
            &[&c("one"), &equal_masks[1]],
            &[&one_minus_g],
            &[],
        ));
        let not_rg = c("not_rg");
        nodes.push(Proto::node(
            "Mul",
            &[&one_minus_r, &one_minus_g],
            &[&not_rg],
            &[],
        ));
        let mb = c("mb");
        nodes.push(Proto::node("Mul", &[&equal_masks[2], &not_rg], &[&mb], &[]));

        let h = Self::weighted_sum(
            &mut nodes,
            &ns,
            "h",
            &[equal_masks[0].clone(), mg, mb],
            &[hr, hg, hb],
            &[0, 1, 2],
        );
        let h_norm = c("h_norm");
        nodes.push(Proto::node(
            "Div",
            &[&h, &c("three_sixty")],
            &[&h_norm],
            &[],
        ));

        nodes.push(Proto::node(
            "Concat",
            &[&h_norm, &s, &v],
            &[output],
            &[Proto::attribute_int("axis", 1)],
        ));
        nodes
    }

    fn hsv_to_rgb_nodes(&self) -> Vec<Vec<u8>> {
        // Mirrors `hsv_to_rgb_pixel`: six sector cases selected by masks.
        // H arrives normalised (h/360), as `hsv_to_rgb_plane` expects.
        let ns = self.tensor_ns();
        let c = |key: &str| format!("{ns}/{key}");
        let input = self.input_or_source();
        let output = self.frame_tensor().unwrap_or("colorspace/output");
        let mut nodes: Vec<Vec<u8>> = Vec::new();

        let (h, s, v) = (c("h"), c("s"), c("v"));
        for (key, name) in [("idx0", &h), ("idx1", &s), ("idx2", &v)] {
            nodes.push(Proto::node(
                "Gather",
                &[&input, &c(key)],
                &[name],
                &[Proto::attribute_int("axis", 1)],
            ));
        }

        let h_deg = c("h_deg");
        nodes.push(Proto::node("Mul", &[&h, &c("three_sixty")], &[&h_deg], &[]));
        let x6 = c("x6");
        nodes.push(Proto::node("Div", &[&h_deg, &c("sixty")], &[&x6], &[]));
        // rem_euclid(6): x − 6·trunc(x/6); x ≥ 0 so trunc is floor.
        let sixth = c("sixth");
        nodes.push(Proto::node("Div", &[&x6, &c("six")], &[&sixth], &[]));
        let sixth_i = c("sixth_i");
        nodes.push(Proto::node(
            "Cast",
            &[&sixth],
            &[&sixth_i],
            &[Proto::attribute_int("to", 6)],
        ));
        let sixth_f = c("sixth_f");
        nodes.push(Proto::node(
            "Cast",
            &[&sixth_i],
            &[&sixth_f],
            &[Proto::attribute_int("to", 1)],
        ));
        let six_trunc = c("six_trunc");
        nodes.push(Proto::node(
            "Mul",
            &[&sixth_f, &c("six")],
            &[&six_trunc],
            &[],
        ));
        let x_mod = c("x_mod");
        nodes.push(Proto::node("Sub", &[&x6, &six_trunc], &[&x_mod], &[]));

        let i_floor = c("i_floor");
        nodes.push(Proto::node(
            "Cast",
            &[&x_mod],
            &[&i_floor],
            &[Proto::attribute_int("to", 6)],
        ));
        let i = c("i");
        nodes.push(Proto::node(
            "Cast",
            &[&i_floor],
            &[&i],
            &[Proto::attribute_int("to", 1)],
        ));
        let f = c("f");
        nodes.push(Proto::node("Sub", &[&x_mod, &i], &[&f], &[]));

        let one_minus_s = c("one_minus_s");
        nodes.push(Proto::node("Sub", &[&c("one"), &s], &[&one_minus_s], &[]));
        let p = c("p");
        nodes.push(Proto::node("Mul", &[&v, &one_minus_s], &[&p], &[]));

        let sf = c("sf");
        nodes.push(Proto::node("Mul", &[&s, &f], &[&sf], &[]));
        let one_minus_sf = c("one_minus_sf");
        nodes.push(Proto::node("Sub", &[&c("one"), &sf], &[&one_minus_sf], &[]));
        let q = c("q");
        nodes.push(Proto::node("Mul", &[&v, &one_minus_sf], &[&q], &[]));

        let one_minus_f = c("one_minus_f");
        nodes.push(Proto::node("Sub", &[&c("one"), &f], &[&one_minus_f], &[]));
        let s_one_minus_f = c("s_one_minus_f");
        nodes.push(Proto::node(
            "Mul",
            &[&s, &one_minus_f],
            &[&s_one_minus_f],
            &[],
        ));
        let one_minus_t = c("one_minus_t");
        nodes.push(Proto::node(
            "Sub",
            &[&c("one"), &s_one_minus_f],
            &[&one_minus_t],
            &[],
        ));
        let t = c("t");
        nodes.push(Proto::node("Mul", &[&v, &one_minus_t], &[&t], &[]));

        let values = [v.clone(), t, p, q];
        let mut masks: Vec<String> = Vec::new();
        for k in 0..6 {
            let diff = c(&format!("sector_diff{k}"));
            nodes.push(Proto::node(
                "Sub",
                &[&i, &c(&format!("i{k}"))],
                &[&diff],
                &[],
            ));
            let abs = c(&format!("sector_abs{k}"));
            nodes.push(Proto::node("Abs", &[&diff], &[&abs], &[]));
            let pred = c(&format!("sector_pred{k}"));
            nodes.push(Proto::node("Less", &[&abs, &c("half")], &[&pred], &[]));
            let mask = c(&format!("sector{k}"));
            nodes.push(Proto::node(
                "Cast",
                &[&pred],
                &[&mask],
                &[Proto::attribute_int("to", 1)],
            ));
            masks.push(mask);
        }

        // Case tables: 0 = v, 1 = t, 2 = p, 3 = q.
        let r = Self::weighted_sum(&mut nodes, &ns, "r", &masks, &values, &[0, 3, 2, 2, 1, 0]);
        let g = Self::weighted_sum(&mut nodes, &ns, "g", &masks, &values, &[1, 0, 0, 3, 2, 2]);
        let b = Self::weighted_sum(&mut nodes, &ns, "b", &masks, &values, &[2, 2, 1, 0, 0, 3]);

        nodes.push(Proto::node(
            "Concat",
            &[&r, &g, &b],
            &[output],
            &[Proto::attribute_int("axis", 1)],
        ));
        nodes
    }

    fn rgb_to_lab_nodes(&self) -> Vec<Vec<u8>> {
        // Mirrors `rgb_to_lab_pixel`: sRGB linearise → D65 XYZ → f(t) →
        // L/100, a/128, b/128 (the normalisation `rgb_to_lab_plane` uses).
        let ns = self.tensor_ns();
        let c = |key: &str| format!("{ns}/{key}");
        let input = self.input_or_source();
        let output = self.frame_tensor().unwrap_or("colorspace/output");
        let mut nodes: Vec<Vec<u8>> = Vec::new();

        // sRGB linearisation: c ≤ 0.04045 ? c/12.92 : ((c+0.055)/1.055)^2.4
        let mask = c("srgb_mask");
        nodes.push(Proto::node(
            "Greater",
            &[&input, &c("thr_srgb")],
            &[&mask],
            &[],
        ));
        let mask_f = c("srgb_mask_f");
        nodes.push(Proto::node(
            "Cast",
            &[&mask],
            &[&mask_f],
            &[Proto::attribute_int("to", 1)],
        ));
        let lo = c("srgb_lo");
        nodes.push(Proto::node("Div", &[&input, &c("c12_92")], &[&lo], &[]));
        let shifted = c("srgb_shifted");
        nodes.push(Proto::node(
            "Add",
            &[&input, &c("c0_055")],
            &[&shifted],
            &[],
        ));
        let base = c("srgb_base");
        nodes.push(Proto::node("Div", &[&shifted, &c("c1_055")], &[&base], &[]));
        let hi = c("srgb_hi");
        nodes.push(Proto::node("Pow", &[&base, &c("exp_srgb")], &[&hi], &[]));
        let not_mask = c("srgb_not_mask");
        nodes.push(Proto::node("Sub", &[&c("one"), &mask_f], &[&not_mask], &[]));
        let lo_w = c("srgb_lo_w");
        nodes.push(Proto::node("Mul", &[&lo, &not_mask], &[&lo_w], &[]));
        let hi_w = c("srgb_hi_w");
        nodes.push(Proto::node("Mul", &[&hi, &mask_f], &[&hi_w], &[]));
        let lin = c("linear");
        nodes.push(Proto::node("Add", &[&lo_w, &hi_w], &[&lin], &[]));

        // Linear RGB → normalised XYZ (white point folded into the weights).
        let xyz = c("xyz");
        nodes.push(Proto::node(
            "Conv",
            &[&lin, &c("xyz_w"), &c("zero_bias")],
            &[&xyz],
            &[
                Proto::attribute_ints("kernel_shape", &[1, 1]),
                Proto::attribute_ints("strides", &[1, 1]),
                Proto::attribute_ints("pads", &[0, 0, 0, 0]),
                Proto::attribute_int("group", 1),
            ],
        ));

        // f(t) = t > 0.008856 ? t^(1/3) : 7.787·t + 16/116
        let lab_mask = c("lab_mask");
        nodes.push(Proto::node(
            "Greater",
            &[&xyz, &c("eps_lab")],
            &[&lab_mask],
            &[],
        ));
        let lab_mask_f = c("lab_mask_f");
        nodes.push(Proto::node(
            "Cast",
            &[&lab_mask],
            &[&lab_mask_f],
            &[Proto::attribute_int("to", 1)],
        ));
        let cube = c("lab_cube");
        nodes.push(Proto::node("Pow", &[&xyz, &c("one_third")], &[&cube], &[]));
        let seg = c("lab_seg");
        nodes.push(Proto::node("Mul", &[&xyz, &c("c7_787")], &[&seg], &[]));
        let seg_b = c("lab_seg_b");
        nodes.push(Proto::node("Add", &[&seg, &c("c16_116")], &[&seg_b], &[]));
        let lab_not_mask = c("lab_not_mask");
        nodes.push(Proto::node(
            "Sub",
            &[&c("one"), &lab_mask_f],
            &[&lab_not_mask],
            &[],
        ));
        let seg_w = c("lab_seg_w");
        nodes.push(Proto::node("Mul", &[&seg_b, &lab_not_mask], &[&seg_w], &[]));
        let cube_w = c("lab_cube_w");
        nodes.push(Proto::node("Mul", &[&cube, &lab_mask_f], &[&cube_w], &[]));
        let f = c("lab_f");
        nodes.push(Proto::node("Add", &[&seg_w, &cube_w], &[&f], &[]));

        let (fx, fy, fz) = (c("fx"), c("fy"), c("fz"));
        for (key, name) in [("idx0", &fx), ("idx1", &fy), ("idx2", &fz)] {
            nodes.push(Proto::node(
                "Gather",
                &[&f, &c(key)],
                &[name],
                &[Proto::attribute_int("axis", 1)],
            ));
        }

        let l = c("l");
        nodes.push(Proto::node("Mul", &[&fy, &c("c116")], &[&l], &[]));
        let l_sub = c("l_sub");
        nodes.push(Proto::node("Sub", &[&l, &c("c16")], &[&l_sub], &[]));
        let a_diff = c("a_diff");
        nodes.push(Proto::node("Sub", &[&fx, &fy], &[&a_diff], &[]));
        let a = c("a");
        nodes.push(Proto::node("Mul", &[&a_diff, &c("c500")], &[&a], &[]));
        let b_diff = c("b_diff");
        nodes.push(Proto::node("Sub", &[&fy, &fz], &[&b_diff], &[]));
        let b = c("b");
        nodes.push(Proto::node("Mul", &[&b_diff, &c("c200")], &[&b], &[]));

        let l_norm = c("l_norm");
        nodes.push(Proto::node(
            "Div",
            &[&l_sub, &c("hundred")],
            &[&l_norm],
            &[],
        ));
        let a_norm = c("a_norm");
        nodes.push(Proto::node("Div", &[&a, &c("c128")], &[&a_norm], &[]));
        let b_norm = c("b_norm");
        nodes.push(Proto::node("Div", &[&b, &c("c128")], &[&b_norm], &[]));

        nodes.push(Proto::node(
            "Concat",
            &[&l_norm, &a_norm, &b_norm],
            &[output],
            &[Proto::attribute_int("axis", 1)],
        ));
        nodes
    }

    fn lab_to_rgb_nodes(&self) -> Vec<Vec<u8>> {
        // Exact inverse of `rgb_to_lab_nodes`: denormalise, invert f(t), then
        // the XYZ→sRGB matrix and the sRGB transfer curve.
        let ns = self.tensor_ns();
        let c = |key: &str| format!("{ns}/{key}");
        let input = self.input_or_source();
        let output = self.frame_tensor().unwrap_or("colorspace/output");
        let mut nodes: Vec<Vec<u8>> = Vec::new();

        let (l, a, b) = (c("l"), c("a"), c("b"));
        for (key, name) in [("idx0", &l), ("idx1", &a), ("idx2", &b)] {
            nodes.push(Proto::node(
                "Gather",
                &[&input, &c(key)],
                &[name],
                &[Proto::attribute_int("axis", 1)],
            ));
        }

        let lv = c("l_value");
        nodes.push(Proto::node("Mul", &[&l, &c("hundred")], &[&lv], &[]));
        let av = c("a_value");
        nodes.push(Proto::node("Mul", &[&a, &c("c128")], &[&av], &[]));
        let bv = c("b_value");
        nodes.push(Proto::node("Mul", &[&b, &c("c128")], &[&bv], &[]));

        let fy = c("fy");
        let l_16 = c("l_plus_16");
        nodes.push(Proto::node("Add", &[&lv, &c("c16")], &[&l_16], &[]));
        nodes.push(Proto::node("Div", &[&l_16, &c("c116")], &[&fy], &[]));
        let a_500 = c("a_500");
        nodes.push(Proto::node("Div", &[&av, &c("c500")], &[&a_500], &[]));
        let fx = c("fx");
        nodes.push(Proto::node("Add", &[&fy, &a_500], &[&fx], &[]));
        let b_200 = c("b_200");
        nodes.push(Proto::node("Div", &[&bv, &c("c200")], &[&b_200], &[]));
        let fz = c("fz");
        nodes.push(Proto::node("Sub", &[&fy, &b_200], &[&fz], &[]));

        let f = c("f");
        nodes.push(Proto::node(
            "Concat",
            &[&fx, &fy, &fz],
            &[&f],
            &[Proto::attribute_int("axis", 1)],
        ));

        // Invert f: t = f³ > 0.008856 ? f³ : (f − 16/116)/7.787
        let f2 = c("f2");
        nodes.push(Proto::node("Mul", &[&f, &f], &[&f2], &[]));
        let f3 = c("f3");
        nodes.push(Proto::node("Mul", &[&f2, &f], &[&f3], &[]));
        let mask = c("inv_mask");
        nodes.push(Proto::node("Greater", &[&f3, &c("eps_lab")], &[&mask], &[]));
        let mask_f = c("inv_mask_f");
        nodes.push(Proto::node(
            "Cast",
            &[&mask],
            &[&mask_f],
            &[Proto::attribute_int("to", 1)],
        ));
        let f_shift = c("f_shift");
        nodes.push(Proto::node("Sub", &[&f, &c("c16_116")], &[&f_shift], &[]));
        let inv_lin = c("inv_lin");
        nodes.push(Proto::node(
            "Div",
            &[&f_shift, &c("c7_787")],
            &[&inv_lin],
            &[],
        ));
        let not_mask = c("inv_not_mask");
        nodes.push(Proto::node("Sub", &[&c("one"), &mask_f], &[&not_mask], &[]));
        let lin_w = c("inv_lin_w");
        nodes.push(Proto::node("Mul", &[&inv_lin, &not_mask], &[&lin_w], &[]));
        let cube_w = c("inv_cube_w");
        nodes.push(Proto::node("Mul", &[&f3, &mask_f], &[&cube_w], &[]));
        let t = c("inv_t");
        nodes.push(Proto::node("Add", &[&lin_w, &cube_w], &[&t], &[]));

        // XYZ → linear sRGB (white point folded into the weights).
        let lin_rgb = c("linear_rgb");
        nodes.push(Proto::node(
            "Conv",
            &[&t, &c("rgb_w"), &c("zero_bias")],
            &[&lin_rgb],
            &[
                Proto::attribute_ints("kernel_shape", &[1, 1]),
                Proto::attribute_ints("strides", &[1, 1]),
                Proto::attribute_ints("pads", &[0, 0, 0, 0]),
                Proto::attribute_int("group", 1),
            ],
        ));

        // Clamp to the display gamut before the transfer curve (Pow needs a
        // non-negative base and out-of-gamut LAB is not displayable anyway).
        let clamped_lo = c("clamped_lo");
        nodes.push(Proto::node(
            "Max",
            &[&lin_rgb, &c("zero")],
            &[&clamped_lo],
            &[],
        ));
        let clamped = c("clamped");
        nodes.push(Proto::node(
            "Min",
            &[&clamped_lo, &c("one")],
            &[&clamped],
            &[],
        ));

        // sRGB encode: c ≤ 0.0031308 ? 12.92c : 1.055·c^(1/2.4) − 0.055
        let srgb_mask = c("out_mask");
        nodes.push(Proto::node(
            "Greater",
            &[&clamped, &c("thr_srgb")],
            &[&srgb_mask],
            &[],
        ));
        let srgb_mask_f = c("out_mask_f");
        nodes.push(Proto::node(
            "Cast",
            &[&srgb_mask],
            &[&srgb_mask_f],
            &[Proto::attribute_int("to", 1)],
        ));
        let pow = c("out_pow");
        nodes.push(Proto::node(
            "Pow",
            &[&clamped, &c("inv_srgb_exp")],
            &[&pow],
            &[],
        ));
        let hi = c("out_hi");
        nodes.push(Proto::node("Mul", &[&pow, &c("c1_055")], &[&hi], &[]));
        let hi_sub = c("out_hi_sub");
        nodes.push(Proto::node("Sub", &[&hi, &c("c0_055")], &[&hi_sub], &[]));
        let lo = c("out_lo");
        nodes.push(Proto::node("Mul", &[&clamped, &c("c12_92")], &[&lo], &[]));
        let not_srgb = c("out_not_mask");
        nodes.push(Proto::node(
            "Sub",
            &[&c("one"), &srgb_mask_f],
            &[&not_srgb],
            &[],
        ));
        let lo_w = c("out_lo_w");
        nodes.push(Proto::node("Mul", &[&lo, &not_srgb], &[&lo_w], &[]));
        let hi_w = c("out_hi_w");
        nodes.push(Proto::node("Mul", &[&hi_sub, &srgb_mask_f], &[&hi_w], &[]));
        nodes.push(Proto::node("Add", &[&lo_w, &hi_w], &[output], &[]));
        nodes
    }

    fn rgb_to_ycbcr_nodes(&self) -> Vec<Vec<u8>> {
        // RGB→YCbCr (full-range BT.601) as a per-channel 1×1 convolution:
        //   Y  =  0.299R + 0.587G + 0.114B
        //   Cb = -0.168736R - 0.331264G + 0.5B + 0.5
        //   Cr =  0.5R - 0.418688G - 0.081312B + 0.5
        let ns = self.tensor_ns();
        let c = |key: &str| format!("{ns}/{key}");
        let input = self.input_or_source();
        let output = self.frame_tensor().unwrap_or("colorspace/output");

        let ycbcr = c("ycbcr");
        vec![
            Proto::node(
                "Conv",
                &[&input, &c("ycbcr_w"), &c("ycbcr_b")],
                &[&ycbcr],
                &[
                    Proto::attribute_ints("kernel_shape", &[1, 1]),
                    Proto::attribute_ints("strides", &[1, 1]),
                    Proto::attribute_ints("pads", &[0, 0, 0, 0]),
                    Proto::attribute_int("group", 1),
                ],
            ),
            Proto::node("Clip", &[&ycbcr, &c("zero"), &c("one")], &[output], &[]),
        ]
    }

    fn ycbcr_to_rgb_nodes(&self) -> Vec<Vec<u8>> {
        // YCbCr→RGB (inverse full-range BT.601) as a 1×1 convolution with the
        // −0.5 chroma offset folded into the bias, then a gamut Clip.
        let ns = self.tensor_ns();
        let c = |key: &str| format!("{ns}/{key}");
        let input = self.input_or_source();
        let output = self.frame_tensor().unwrap_or("colorspace/output");

        let rgb = c("rgb");
        vec![
            Proto::node(
                "Conv",
                &[&input, &c("rgb_w"), &c("rgb_b")],
                &[&rgb],
                &[
                    Proto::attribute_ints("kernel_shape", &[1, 1]),
                    Proto::attribute_ints("strides", &[1, 1]),
                    Proto::attribute_ints("pads", &[0, 0, 0, 0]),
                    Proto::attribute_int("group", 1),
                ],
            ),
            Proto::node("Clip", &[&rgb, &c("zero"), &c("one")], &[output], &[]),
        ]
    }
}

// ── Tests ───────────────────────────────────────────────────────

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_colorspace_rgb_to_hsv() {
        let block = ColorSpaceBlock::rgb_to_hsv();
        assert_eq!(block.id(), "rgb_to_hsv");
        assert!(!block.nodes().is_empty());
    }

    #[test]
    fn test_colorspace_hsv_to_rgb() {
        let block = ColorSpaceBlock::hsv_to_rgb();
        assert_eq!(block.id(), "hsv_to_rgb");
    }

    #[test]
    fn test_colorspace_rgb_to_lab() {
        let block = ColorSpaceBlock::rgb_to_lab();
        assert_eq!(block.id(), "rgb_to_lab");
    }

    #[test]
    fn test_colorspace_shapes() {
        let block = ColorSpaceBlock::rgb_to_hsv();
        assert!(block.input_source().is_some());
        assert!(block.frame_tensor().is_some());
    }

    // ── ONNX graph tests ──

    /// NodeProto.op_type is field 4, a length-delimited string.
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

    /// Primitive ops already emitted by other blocks in this crate (and
    /// therefore known to convert/run on the MNN backend).
    const SUPPORTED_OPS: &[&str] = &[
        "Abs",
        "Add",
        "Cast",
        "Clip",
        "Concat",
        "Conv",
        "Div",
        "Gather",
        "Greater",
        "Less",
        "Max",
        "Min",
        "Mul",
        "Pow",
        "ReduceMax",
        "ReduceMin",
        "Sub",
    ];

    fn all_blocks() -> Vec<ColorSpaceBlock> {
        vec![
            ColorSpaceBlock::rgb_to_hsv(),
            ColorSpaceBlock::hsv_to_rgb(),
            ColorSpaceBlock::rgb_to_lab(),
            ColorSpaceBlock::lab_to_rgb(),
            ColorSpaceBlock::new(ColorSpace::RgbToYCbCr),
            ColorSpaceBlock::new(ColorSpace::YCbCrToRgb),
        ]
    }

    #[test]
    fn colorspace_graphs_are_not_identity_placeholders() {
        for block in all_blocks() {
            let nodes = block.nodes();
            assert!(
                nodes.len() > 1,
                "{} emitted only {} node(s)",
                block.id(),
                nodes.len()
            );
            let ops: Vec<&str> = nodes.iter().map(|n| op_type(n)).collect();
            assert!(
                !ops.contains(&"Identity"),
                "{} still emits an Identity placeholder: {ops:?}",
                block.id()
            );
            for op in &ops {
                assert!(
                    SUPPORTED_OPS.contains(op),
                    "{} emitted unsupported op {op}: {ops:?}",
                    block.id()
                );
            }
            assert!(
                !block.initializers().is_empty(),
                "{} references constants but emits no initializers",
                block.id()
            );
        }
    }

    #[test]
    fn colorspace_graphs_use_expected_ops() {
        let cases: [(ColorSpaceBlock, &[&str]); 6] = [
            (
                ColorSpaceBlock::rgb_to_hsv(),
                &["Gather", "ReduceMax", "ReduceMin", "Concat"],
            ),
            (
                ColorSpaceBlock::hsv_to_rgb(),
                &["Gather", "Cast", "Less", "Concat"],
            ),
            (
                ColorSpaceBlock::rgb_to_lab(),
                &["Pow", "Greater", "Conv", "Gather", "Concat"],
            ),
            (
                ColorSpaceBlock::lab_to_rgb(),
                &["Gather", "Concat", "Conv", "Pow"],
            ),
            (
                ColorSpaceBlock::new(ColorSpace::RgbToYCbCr),
                &["Conv", "Clip"],
            ),
            (
                ColorSpaceBlock::new(ColorSpace::YCbCrToRgb),
                &["Conv", "Clip"],
            ),
        ];
        for (block, expected) in cases {
            let nodes = block.nodes();
            let ops: Vec<&str> = nodes.iter().map(|n| op_type(n)).collect();
            for op in expected {
                assert!(
                    ops.contains(op),
                    "{} is missing expected op {op}: {ops:?}",
                    block.id()
                );
            }
        }
    }

    /// AttributeProto.name is field 1 (tag 0x0A) followed by the name bytes.
    fn has_attribute(node: &[u8], name: &str) -> bool {
        let mut needle = vec![0x0A, name.len() as u8];
        needle.extend_from_slice(name.as_bytes());
        node.windows(needle.len())
            .any(|window| window == needle.as_slice())
    }

    /// Since opset 18 the reduction axes are inputs; a spec-following runtime
    /// ignores an `axes` attribute and reduces over every axis instead.
    #[test]
    fn rgb_to_hsv_reduces_take_axes_as_input() {
        let block = ColorSpaceBlock::rgb_to_hsv();
        let inits = String::from_utf8_lossy(&block.initializers().concat()).into_owned();
        assert!(
            inits.contains("ColorSpaceRgbToHsv/reduce_axes"),
            "the axes initializer must be emitted"
        );
        let reduces: Vec<Vec<u8>> = block
            .nodes()
            .into_iter()
            .filter(|n| matches!(op_type(n), "ReduceMax" | "ReduceMin"))
            .collect();
        assert_eq!(reduces.len(), 2);
        for node in reduces {
            let text = String::from_utf8_lossy(&node);
            assert!(
                text.contains("ColorSpaceRgbToHsv/reduce_axes"),
                "{} must take axes as an input",
                op_type(&node)
            );
            assert!(
                !has_attribute(&node, "axes"),
                "{} must not carry an axes attribute",
                op_type(&node)
            );
        }
    }

    // ── CPU conversion tests ──

    #[test]
    fn test_rgb_to_hsv_pixel_red() {
        let (h, s, v) = rgb_to_hsv_pixel(1.0, 0.0, 0.0);
        assert!((h - 0.0).abs() < 1.0, "h={}", h);
        assert!((s - 1.0).abs() < 0.01, "s={}", s);
        assert!((v - 1.0).abs() < 0.01, "v={}", v);
    }

    #[test]
    fn test_rgb_to_hsv_pixel_green() {
        let (h, s, v) = rgb_to_hsv_pixel(0.0, 1.0, 0.0);
        assert!((h - 120.0).abs() < 1.0, "h={}", h);
        assert!((s - 1.0).abs() < 0.01, "s={}", s);
        assert!((v - 1.0).abs() < 0.01, "v={}", v);
    }

    #[test]
    fn test_rgb_to_hsv_pixel_blue() {
        let (h, s, v) = rgb_to_hsv_pixel(0.0, 0.0, 1.0);
        assert!((h - 240.0).abs() < 1.0, "h={}", h);
        assert!((s - 1.0).abs() < 0.01, "s={}", s);
        assert!((v - 1.0).abs() < 0.01, "v={}", v);
    }

    #[test]
    fn test_rgb_to_hsv_pixel_white() {
        let (_h, s, v) = rgb_to_hsv_pixel(1.0, 1.0, 1.0);
        assert!((s - 0.0).abs() < 0.01, "s={}", s);
        assert!((v - 1.0).abs() < 0.01, "v={}", v);
    }

    #[test]
    fn test_rgb_to_hsv_pixel_gray() {
        let (_h, s, v) = rgb_to_hsv_pixel(0.5, 0.5, 0.5);
        assert!((s - 0.0).abs() < 0.01, "s={}", s);
        assert!((v - 0.5).abs() < 0.01, "v={}", v);
    }

    #[test]
    fn test_hsv_to_rgb_pixel_red() {
        let (r, g, b) = hsv_to_rgb_pixel(0.0, 1.0, 1.0);
        assert!((r - 1.0).abs() < 0.01, "r={}", r);
        assert!((g - 0.0).abs() < 0.01, "g={}", g);
        assert!((b - 0.0).abs() < 0.01, "b={}", b);
    }

    #[test]
    fn test_hsv_to_rgb_pixel_cyan() {
        let (r, g, b) = hsv_to_rgb_pixel(180.0, 1.0, 1.0);
        assert!((r - 0.0).abs() < 0.01, "r={}", r);
        assert!((g - 1.0).abs() < 0.01, "g={}", g);
        assert!((b - 1.0).abs() < 0.01, "b={}", b);
    }

    #[test]
    fn test_hsv_to_rgb_pixel_gray() {
        let (r, g, b) = hsv_to_rgb_pixel(0.0, 0.0, 0.5);
        assert!((r - 0.5).abs() < 0.01, "r={}", r);
        assert!((g - 0.5).abs() < 0.01, "g={}", g);
        assert!((b - 0.5).abs() < 0.01, "b={}", b);
    }

    #[test]
    fn test_hsv_rgb_roundtrip() {
        // Test random colors round-trip
        for (r, g, b) in &[
            (0.2, 0.5, 0.8),
            (0.9, 0.3, 0.1),
            (0.1, 0.8, 0.2),
            (0.7, 0.7, 0.1),
            (0.3, 0.3, 0.3),
        ] {
            let (h, s, v) = rgb_to_hsv_pixel(*r, *g, *b);
            let (r2, g2, b2) = hsv_to_rgb_pixel(h, s, v);
            assert!((r2 - r).abs() < 0.01, "r {} {} vs {}", r, g, b);
            assert!((g2 - g).abs() < 0.01, "g {} {} vs {}", r, g, b);
            assert!((b2 - b).abs() < 0.01, "b {} {} vs {}", r, g, b);
        }
    }

    #[test]
    fn test_rgb_to_hsv_interleaved() {
        let mut data = vec![
            1.0, 0.0, 0.0, // red
            0.0, 1.0, 0.0, // green
            0.0, 0.0, 1.0, // blue
            0.5, 0.5, 0.5, // gray
        ];
        rgb_to_hsv_interleaved(&mut data);
        // Red: H≈0/360, S=1, V=1
        assert!(
            (data[0] * 360.0).abs() < 1.0 || (data[0] * 360.0 - 360.0).abs() < 1.0,
            "red h={}",
            data[0] * 360.0
        );
        assert!((data[1] - 1.0).abs() < 0.01, "red s={}", data[1]);
        assert!((data[2] - 1.0).abs() < 0.01, "red v={}", data[2]);

        // Gray: S=0
        assert!((data[9] - 0.0).abs() < 0.01, "gray s={}", data[9]);
        assert!((data[11] - 0.5).abs() < 0.01, "gray v={}", data[11]);
    }

    #[test]
    fn test_hsv_to_rgb_interleaved() {
        let mut data = vec![
            0.0, 1.0, 1.0, // H=0, S=1, V=1 → Red
            0.5, 1.0, 1.0, // H=180, S=1, V=1 → Cyan
            0.0, 0.0, 0.5, // H=0, S=0, V=0.5 → Gray
        ];
        hsv_to_rgb_interleaved(&mut data);
        assert!((data[0] - 1.0).abs() < 0.01, "red r={}", data[0]);
        assert!((data[1] - 0.0).abs() < 0.01, "red g={}", data[1]);
        assert!((data[2] - 0.0).abs() < 0.01, "red b={}", data[2]);
        assert!((data[3] - 0.0).abs() < 0.01, "cyan r={}", data[3]);
        assert!((data[4] - 1.0).abs() < 0.01, "cyan g={}", data[4]);
        assert!((data[5] - 1.0).abs() < 0.01, "cyan b={}", data[5]);
        assert!((data[7] - 0.5).abs() < 0.01, "gray g={}", data[7]);
    }

    #[test]
    fn test_rgb_to_lab_pixel_white() {
        let (l, a, b) = rgb_to_lab_pixel(1.0, 1.0, 1.0);
        assert!((l - 100.0).abs() < 2.0, "l={}", l);
        assert!((a - 0.0).abs() < 2.0, "a={}", a);
        assert!((b - 0.0).abs() < 2.0, "b={}", b);
    }

    #[test]
    fn test_rgb_to_lab_pixel_red() {
        let (l, a, b) = rgb_to_lab_pixel(1.0, 0.0, 0.0);
        assert!(l > 50.0, "l={}", l);
        assert!(a > 50.0, "a={}", a); // red is positive a*
        assert!(b > 30.0, "b={}", b);
    }
}
