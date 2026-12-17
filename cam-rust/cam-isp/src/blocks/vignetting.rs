//! Vignetting Correction — correct lens brightness falloff.
//!
//! Compensates for natural vignetting in camera lenses.
//!
//! Two ONNX forms:
//! - Legacy (`Custom` / `MnnIspMin`): `Mul(frame, gain_map)` with the
//!   `[1,C,H,W]` gain map as a runtime graph input. MNN sessions resize, so a
//!   baked map would break shape propagation at non-baked sizes; the engine
//!   fills the map per geometry. The value-identity promise against the
//!   engine-written map applies to this form only.
//! - In-graph (`Primitive`, falloff 2.0): the gain map is computed inside the
//!   graph from a 4-byte `{ns}/strength` runtime scalar and thin baked 1-D
//!   grids; the scalar is the only per-frame runtime input. The in-graph math
//!   divides `dx²/md² + dy²/md²` directly instead of the host `sqrt` → `powf`
//!   chain, so gains deviate by a few f32 ulps (≤1e-6 absolute on the
//!   [1.0, ~1.3] range); `strength = 0` is bit-exact identity (`1/1 = 1`).

use crate::onnx::proto::Proto;
use crate::pipeline::BlockKind;
use crate::pipeline::BlockOpsetMode;
use crate::pipeline::IspBlock;

/// Vignetting correction block.
#[derive(Debug)]
pub struct VignettingBlock {
    /// Image width.
    pub width: u32,
    /// Image height.
    pub height: u32,
    /// Lens center X (normalized 0.0-1.0).
    pub center_x: f32,
    /// Lens center Y (normalized 0.0-1.0).
    pub center_y: f32,
    /// Vignetting strength (0.0 = no correction, 1.0 = full correction).
    pub strength: f32,
    /// Falloff exponent (higher = sharper falloff).
    pub falloff: f32,
    /// Input tensor name (set by wire_blocks).
    input_source: String,
    /// Instance suffix, so the same physics can appear twice in one chain
    /// (lens shading on the Bayer quad, vignetting on the RGB tail) without
    /// their tensor names colliding.
    pub instance: String,
    /// This instance's output tensor name, kept as a field because
    /// `frame_tensor()` returns a borrow.
    output: String,
    /// Number of planes in the frame this block multiplies.
    ///
    /// Lens shading runs on the post-CFA quad (4 planes of the half-resolution
    /// Bayer grid); the RGB tail has 3. The gain map is `[1, channels, h, w]`
    /// so the `Mul` broadcasts one map across every plane.
    pub channels: u32,
    /// Override the emitted opset mode. When `None`, defaults to `Custom`
    /// (the legacy runtime-input form).
    pub forced_mode: Option<BlockOpsetMode>,
}

impl VignettingBlock {
    /// Create with custom parameters.
    pub fn new(width: u32, height: u32, strength: f32) -> Self {
        Self {
            width,
            height,
            center_x: 0.5,
            center_y: 0.5,
            strength,
            falloff: 2.0,
            input_source: String::new(),
            instance: String::new(),
            output: "vignetting/output".to_string(),
            channels: 1,
            forced_mode: None,
        }
    }

    /// Give this instance its own tensor namespace.
    pub fn with_instance(mut self, name: &str) -> Self {
        self.instance = name.to_string();
        self.output = if name.is_empty() {
            "vignetting/output".to_string()
        } else {
            format!("vignetting_{}/output", name)
        };
        self
    }

    /// Set how many planes the frame carries (`1` single plane, `4` CFA quad).
    pub fn with_channels(mut self, channels: u32) -> Self {
        self.channels = channels.max(1);
        self
    }

    /// Tensor name of this instance's gain-map graph input.
    pub fn gain_map_tensor(&self) -> String {
        format!("{}/gain_map", self.ns())
    }

    /// Per-instance tensor namespace shared by the gain map, the strength
    /// scalar and the in-graph grid initializers.
    fn ns(&self) -> String {
        if self.instance.is_empty() {
            "vignetting".to_string()
        } else {
            format!("vignetting_{}", self.instance)
        }
    }

    /// Tensor name of this instance's LSC strength graph input (in-graph form).
    pub fn strength_tensor(&self) -> String {
        format!("{}/strength", self.ns())
    }

    /// Tensor name for this instance's frame input.
    pub fn input_tensor(&self) -> String {
        if self.instance.is_empty() {
            "vignetting/input".to_string()
        } else {
            format!("vignetting_{}/input", self.instance)
        }
    }

    /// Tensor name for this instance's frame output.
    pub fn output_tensor(&self) -> String {
        if self.instance.is_empty() {
            "vignetting/output".to_string()
        } else {
            format!("vignetting_{}/output", self.instance)
        }
    }

    /// Gain for one normalised radius, shared by the map builder and tests.
    fn gain_at(radius: f32, strength: f32, falloff: f32) -> f32 {
        let vignette = 1.0 - strength * radius.powf(falloff);
        1.0 / vignette.max(0.1)
    }

    /// Create with default parameters.
    pub fn new_default(width: u32, height: u32) -> Self {
        Self::new(width, height, 0.5)
    }

    /// Create with custom center.
    pub fn with_center(mut self, cx: f32, cy: f32) -> Self {
        self.center_x = cx;
        self.center_y = cy;
        self
    }

    /// Create with custom falloff.
    pub fn with_falloff(mut self, falloff: f32) -> Self {
        self.falloff = falloff;
        self
    }

    /// Compute the vignetting gain map for a given output size.
    ///
    /// Must stay value-identical to what the engine writes at runtime for the
    /// legacy runtime-input form (see `MnnEngine` vignetting extra-input
    /// handling). The in-graph Primitive form deviates by a few f32 ulps: it
    /// divides `dx²/md² + dy²/md²` directly instead of `sqrt` → `powf`.
    pub fn gain_map(height: u32, width: u32, strength: f32, falloff: f32) -> Vec<f32> {
        let mut gain_map = Vec::with_capacity((height * width) as usize);
        let cx = 0.5 * width as f32;
        let cy = 0.5 * height as f32;
        let max_dist = ((width as f32 / 2.0).powi(2) + (height as f32 / 2.0).powi(2)).sqrt();

        for y in 0..height {
            for x in 0..width {
                let dx = x as f32 - cx;
                let dy = y as f32 - cy;
                let r = (dx * dx + dy * dy).sqrt() / max_dist;

                // Vignetting correction: boost edges
                gain_map.push(Self::gain_at(r, strength, falloff));
            }
        }
        gain_map
    }

    /// Gain map for a `channels`-plane frame: `[1, channels, h, w]`.
    ///
    /// The falloff is one radial function of position, so every plane shares
    /// it; the channel axis exists only so the `Mul` broadcasts plane by plane
    /// without needing a reshape.
    pub fn gain_map_channels(
        height: u32,
        width: u32,
        strength: f32,
        falloff: f32,
        channels: u32,
    ) -> Vec<f32> {
        let one = Self::gain_map(height, width, strength, falloff);
        if channels <= 1 {
            return one;
        }
        let mut all = Vec::with_capacity(one.len() * channels as usize);
        for _ in 0..channels {
            all.extend_from_slice(&one);
        }
        all
    }

    /// Whether this instance emits the in-graph gain-map form: Primitive
    /// opset and the default falloff. Any other falloff keeps the legacy
    /// runtime-input form — a non-2.0 exponent needs `Sqrt`/`Pow` nodes the
    /// in-graph sequence does not carry.
    fn in_graph_mode(&self) -> bool {
        self.opset_mode() == BlockOpsetMode::Primitive && self.falloff == 2.0
    }

    /// The in-graph gain-map subgraph (falloff 2.0 baked, so `r^falloff` is
    /// `r²` — no `Sqrt`/`Pow`):
    ///
    /// ```text
    /// r2   = Add(grid_x2, grid_y2)   # [1,1,1,W] + [1,1,H,1] → [1,1,H,W]
    /// sr   = Mul(strength, r2)
    /// t    = Sub(one, sr)            # 1 − strength·r²
    /// c    = Max(t, clip_min)        # max(·, 0.1) — the host `.max(0.1)`
    /// gain = Div(one, c)             # 1/· — bit-identical to host 1.0/x
    /// out  = Mul(frame, gain)        # [1,C,H,W] × [1,1,H,W] broadcast
    /// ```
    fn in_graph_nodes(&self, input: &str) -> Vec<Vec<u8>> {
        let ns = self.ns();
        let (grid_x2, grid_y2) = (format!("{ns}/grid_x2"), format!("{ns}/grid_y2"));
        let (one, clip_min) = (format!("{ns}/one"), format!("{ns}/clip_min"));
        let (r2, sr, t, c, gain) = (
            format!("{ns}/r2"),
            format!("{ns}/sr"),
            format!("{ns}/t"),
            format!("{ns}/c"),
            format!("{ns}/gain"),
        );
        let strength = self.strength_tensor();
        vec![
            Proto::node("Add", &[&grid_x2, &grid_y2], &[&r2], &[]),
            Proto::node("Mul", &[&strength, &r2], &[&sr], &[]),
            Proto::node("Sub", &[&one, &sr], &[&t], &[]),
            Proto::node("Max", &[&t, &clip_min], &[&c], &[]),
            Proto::node("Div", &[&one, &c], &[&gain], &[]),
            Proto::node(
                "Mul",
                &[input, &gain],
                &[self.frame_tensor().unwrap_or("vignetting/output")],
                &[],
            ),
        ]
    }
}

impl IspBlock for VignettingBlock {
    fn kinds(&self) -> &'static [BlockKind] {
        &[BlockKind::Vignetting]
    }
    fn id(&self) -> &str {
        "vignetting"
    }

    fn tensor_ns(&self) -> String {
        if self.instance.is_empty() {
            "VignettingBlock".to_string()
        } else {
            format!("VignettingBlock_{}", self.instance)
        }
    }

    fn input_source(&self) -> Option<&str> {
        if self.input_source.is_empty() {
            None
        } else {
            Some(&self.input_source)
        }
    }

    /// The frame input, resolved lazily so each instance gets its own name.
    fn graph_input_name(&self) -> Option<&str> {
        None
    }

    fn set_input_source(&mut self, name: &str) {
        self.input_source = name.into();
    }

    fn frame_tensor(&self) -> Option<&str> {
        // Stored rather than formatted on demand: the trait hands back a
        // borrowed str, so the name has to outlive the call.
        Some(self.output.as_str())
    }

    fn prev(&self) -> Option<&Box<dyn IspBlock>> {
        None
    }

    fn set_prev(&mut self, _block: Box<dyn IspBlock>) {}

    fn next(&self) -> Option<&Box<dyn IspBlock>> {
        None
    }

    fn set_next(&mut self, _block: Box<dyn IspBlock>) {}

    fn opset_mode(&self) -> BlockOpsetMode {
        self.forced_mode.unwrap_or(BlockOpsetMode::Custom)
    }

    fn set_opset_mode(&mut self, mode: BlockOpsetMode) {
        self.forced_mode = Some(mode);
    }

    fn input_value_info(&self) -> Option<Vec<u8>> {
        Some(Proto::value_info(
            self.input_source()
                .unwrap_or(&self.input_tensor())
                .to_string()
                .as_str(),
            &[
                Proto::tensor_dim_value(1),
                Proto::tensor_dim_value(self.channels as i64),
                Proto::tensor_dim_param("H"),
                Proto::tensor_dim_param("W"),
            ],
            1,
        ))
    }

    fn output_value_info(&self) -> Option<Vec<u8>> {
        Some(Proto::value_info(
            &self.output,
            &[
                Proto::tensor_dim_value(1),
                Proto::tensor_dim_value(self.channels as i64),
                Proto::tensor_dim_param("H"),
                Proto::tensor_dim_param("W"),
            ],
            1,
        ))
    }

    fn nodes(&self) -> Vec<Vec<u8>> {
        let input_owned = self.input_tensor();
        let input = if self.input_source.is_empty() {
            input_owned.as_str()
        } else {
            &self.input_source
        };
        if self.in_graph_mode() {
            return self.in_graph_nodes(input);
        }
        // Vignetting correction: Apply gain map.
        // The gain_map is a runtime extra input (not an initializer): a baked
        // [1,1,H,W] constant would break MNN resizeSession whenever the
        // pipeline input size differs from the baked dims (e.g. 32×32 or
        // 4K into an FHD-baked model). The engine resizes + fills it.
        let gain_tensor = self.gain_map_tensor();

        vec![Proto::node(
            "Mul",
            &[input, &gain_tensor],
            &[self.frame_tensor().unwrap_or("vignetting/output")],
            &[],
        )]
    }

    fn initializers(&self) -> Vec<Vec<u8>> {
        if !self.in_graph_mode() {
            return vec![];
        }
        let ns = self.ns();
        // md² = (W/2)² + (H/2)² is the host map's max_dist squared; dividing
        // by it directly is what replaces the host sqrt → powf round-trip.
        let md2 = (self.width as f32 / 2.0).powi(2) + (self.height as f32 / 2.0).powi(2);
        let cx = self.center_x * self.width as f32;
        let cy = self.center_y * self.height as f32;
        let grid_x2: Vec<f32> = (0..self.width)
            .map(|x| (x as f32 - cx).powi(2) / md2)
            .collect();
        let grid_y2: Vec<f32> = (0..self.height)
            .map(|y| (y as f32 - cy).powi(2) / md2)
            .collect();
        vec![
            Proto::tensor_proto_float(
                &format!("{ns}/grid_x2"),
                &[1, 1, 1, self.width as i64],
                &grid_x2,
            ),
            Proto::tensor_proto_float(
                &format!("{ns}/grid_y2"),
                &[1, 1, self.height as i64, 1],
                &grid_y2,
            ),
            Proto::tensor_proto_float(&format!("{ns}/one"), &[1], &[1.0]),
            Proto::tensor_proto_float(&format!("{ns}/clip_min"), &[1], &[0.1]),
        ]
    }

    fn extra_inputs(&self) -> Vec<(String, i64, Vec<i64>)> {
        let gain_map = (
            self.gain_map_tensor(),
            1, // FLOAT
            vec![
                1,
                self.channels as i64,
                self.height as i64,
                self.width as i64,
            ],
        );
        if self.opset_mode() == BlockOpsetMode::Primitive {
            // The strength scalar is the in-graph form's only per-frame
            // runtime input. gain_map stays declared as a transitional dead
            // declaration: no node reads it any more, but the committed
            // generated-model metadata still lists it and `Inputs::from_blocks`
            // requires the declaration to resolve.
            let strength = (self.strength_tensor(), 1, vec![1]);
            return vec![strength, gain_map];
        }
        vec![gain_map]
    }

    fn extra_input_defaults(&self) -> Vec<(String, Vec<u8>)> {
        if self.opset_mode() == BlockOpsetMode::Primitive {
            // Static fallback for the strength scalar; the engine rebinds it
            // from the controller every frame.
            return vec![(self.strength_tensor(), self.strength.to_ne_bytes().to_vec())];
        }
        vec![]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_vignetting_creation() {
        let block = VignettingBlock::new(1920, 1080, 0.5);
        assert_eq!(block.id(), "vignetting");
        assert_eq!(block.width, 1920);
        assert_eq!(block.strength, 0.5);
    }

    #[test]
    fn test_vignetting_default() {
        let block = VignettingBlock::new_default(640, 480);
        assert_eq!(block.center_x, 0.5);
        assert_eq!(block.falloff, 2.0);
    }

    #[test]
    fn test_vignetting_builder() {
        let block = VignettingBlock::new(1920, 1080, 0.3)
            .with_center(0.4, 0.5)
            .with_falloff(2.5);
        assert_eq!(block.center_x, 0.4);
        assert_eq!(block.falloff, 2.5);
    }

    #[test]
    fn test_vignetting_gain_map() {
        // gain_map moved to a runtime extra input (resize-safe);
        // the generator helper must produce a full-size map.
        let gain = VignettingBlock::gain_map(100, 100, 0.5, 2.0);
        assert_eq!(gain.len(), 100 * 100);
        assert!(!gain.is_empty());
        let ex = block_extra_inputs();
        assert_eq!(ex.len(), 1);
        assert_eq!(ex[0].0, "vignetting/gain_map");
    }

    fn block_extra_inputs() -> Vec<(String, i64, Vec<i64>)> {
        let block = VignettingBlock::new(100, 100, 0.5);
        block.extra_inputs()
    }

    // ── In-graph (Primitive) form ──

    /// The in-graph math as a host function: per-axis `dx²/md²` summed, then
    /// `1 / max(1 − s·r², 0.1)`. Center 0.5 — the baked default.
    fn in_graph_gain(x: u32, y: u32, width: u32, height: u32, strength: f32) -> f32 {
        let md2 = (width as f32 / 2.0).powi(2) + (height as f32 / 2.0).powi(2);
        let dx = x as f32 - 0.5 * width as f32;
        let dy = y as f32 - 0.5 * height as f32;
        let r2 = (dx * dx) / md2 + (dy * dy) / md2;
        let t = 1.0 - strength * r2;
        1.0 / t.max(0.1)
    }

    #[test]
    fn in_graph_formula_matches_host_gain_map() {
        for (width, height) in [
            (64u32, 64u32),
            (100, 100),
            (65, 33),
            (1, 1),
            (1, 64),
            (2, 3),
        ] {
            for strength in [0.0f32, 0.25, 0.5] {
                let host = VignettingBlock::gain_map(height, width, strength, 2.0);
                for y in 0..height {
                    for x in 0..width {
                        let expected = host[(y * width + x) as usize];
                        let actual = in_graph_gain(x, y, width, height, strength);
                        let scale = expected.abs().max(1e-6);
                        assert!(
                            (actual - expected).abs() / scale < 1e-5,
                            "({x},{y}) at {width}x{height}, s={strength}: in-graph {actual} vs host {expected}"
                        );
                    }
                }
            }
        }
    }

    #[test]
    fn in_graph_identity_at_zero_strength_is_bit_exact() {
        for (width, height) in [(64u32, 64u32), (100, 100), (1, 1)] {
            assert!(
                VignettingBlock::gain_map(height, width, 0.0, 2.0)
                    .iter()
                    .all(|gain| *gain == 1.0),
                "host map at strength 0 must be flat ones"
            );
            for y in 0..height {
                for x in 0..width {
                    assert_eq!(in_graph_gain(x, y, width, height, 0.0), 1.0);
                }
            }
        }
    }

    // Minimal protobuf walkers for the emitted NodeProto/TensorProto bytes
    // (MNN's NodeProto layout: op_type at field 4, inputs at 1, outputs at 2).
    fn read_varint(buf: &[u8], i: &mut usize) -> u64 {
        let mut value = 0u64;
        let mut shift = 0;
        loop {
            let b = buf[*i];
            *i += 1;
            value |= ((b & 0x7f) as u64) << shift;
            if b & 0x80 == 0 {
                return value;
            }
            shift += 7;
        }
    }

    /// Minimal protobuf walker: `(field, wire, payload)` in wire order.
    fn fields(bytes: &[u8]) -> Vec<(u64, u64, Vec<u8>)> {
        let mut out = Vec::new();
        let mut i = 0;
        while i < bytes.len() {
            let key = read_varint(bytes, &mut i);
            let (field, wire) = (key >> 3, key & 7);
            match wire {
                0 => {
                    let start = i;
                    read_varint(bytes, &mut i);
                    out.push((field, wire, bytes[start..i].to_vec()));
                }
                2 => {
                    let len = read_varint(bytes, &mut i) as usize;
                    out.push((field, wire, bytes[i..i + len].to_vec()));
                    i += len;
                }
                5 => {
                    out.push((field, wire, bytes[i..i + 4].to_vec()));
                    i += 4;
                }
                other => panic!("unexpected wire type {other}"),
            }
        }
        out
    }

    struct TestNode {
        op: String,
        inputs: Vec<String>,
        outputs: Vec<String>,
    }

    fn parse_node(bytes: &[u8]) -> TestNode {
        let f = fields(bytes);
        TestNode {
            op: String::from_utf8(f.iter().find(|x| x.0 == 4).expect("op_type").2.clone())
                .expect("utf8 op_type"),
            inputs: f
                .iter()
                .filter(|x| x.0 == 1)
                .map(|x| String::from_utf8(x.2.clone()).expect("utf8 input"))
                .collect(),
            outputs: f
                .iter()
                .filter(|x| x.0 == 2)
                .map(|x| String::from_utf8(x.2.clone()).expect("utf8 output"))
                .collect(),
        }
    }

    struct TestTensor {
        name: String,
        dims: Vec<i64>,
        raw: Vec<u8>,
    }

    fn parse_tensor(bytes: &[u8]) -> TestTensor {
        let f = fields(bytes);
        let mut dims = Vec::new();
        for (field, wire, payload) in &f {
            if *field == 1 && *wire == 0 {
                let mut j = 0;
                dims.push(read_varint(payload, &mut j) as i64);
            }
        }
        TestTensor {
            name: String::from_utf8(f.iter().find(|x| x.0 == 8).expect("name").2.clone())
                .expect("utf8 name"),
            dims,
            raw: f
                .iter()
                .find(|x| x.0 == 9)
                .map(|x| x.2.clone())
                .unwrap_or_default(),
        }
    }

    fn primitive_block() -> VignettingBlock {
        let mut block = VignettingBlock::new(100, 100, 0.5)
            .with_instance("lsc")
            .with_channels(4);
        block.set_opset_mode(BlockOpsetMode::Primitive);
        block.set_input_source("unpack/frame");
        block
    }

    #[test]
    fn primitive_mode_emits_the_in_graph_subgraph() {
        let block = primitive_block();
        let nodes: Vec<TestNode> = block.nodes().iter().map(|n| parse_node(n)).collect();
        let ops: Vec<&str> = nodes.iter().map(|n| n.op.as_str()).collect();
        assert_eq!(ops, vec!["Add", "Mul", "Sub", "Max", "Div", "Mul"]);

        assert_eq!(nodes[1].inputs[0], "vignetting_lsc/strength");
        assert_eq!(nodes[5].inputs, vec!["unpack/frame", "vignetting_lsc/gain"]);
        assert_eq!(nodes[5].outputs[0], block.output_tensor());

        let inputs = block.extra_inputs();
        assert_eq!(
            inputs[0],
            ("vignetting_lsc/strength".to_string(), 1, vec![1])
        );
        assert!(
            inputs
                .iter()
                .any(|(name, _, _)| name == "vignetting_lsc/gain_map"),
            "the transitional gain_map declaration must survive"
        );

        let defaults = block.extra_input_defaults();
        assert_eq!(defaults.len(), 1);
        assert_eq!(defaults[0].0, "vignetting_lsc/strength");
        assert_eq!(defaults[0].1.len(), 4);

        let initializers: Vec<TestTensor> = block
            .initializers()
            .iter()
            .map(|b| parse_tensor(b))
            .collect();
        let names: Vec<&str> = initializers.iter().map(|t| t.name.as_str()).collect();
        assert_eq!(
            names,
            vec![
                "vignetting_lsc/grid_x2",
                "vignetting_lsc/grid_y2",
                "vignetting_lsc/one",
                "vignetting_lsc/clip_min",
            ]
        );
        assert_eq!(initializers[0].dims, vec![1, 1, 1, 100]);
        assert_eq!(initializers[1].dims, vec![1, 1, 100, 1]);
        assert_eq!(initializers[2].dims, vec![1]);
        assert_eq!(initializers[3].dims, vec![1]);
        let floats = |tensor: &TestTensor| -> Vec<f32> {
            tensor
                .raw
                .chunks_exact(4)
                .map(|chunk| f32::from_le_bytes([chunk[0], chunk[1], chunk[2], chunk[3]]))
                .collect()
        };
        assert_eq!(floats(&initializers[2]), vec![1.0]);
        assert_eq!(floats(&initializers[3]), vec![0.1]);
        // grid_x2[0] = (0 − 50)²/md2, grid_x2[99] = (99 − 50)²/md2.
        let md2 = 50.0f32.powi(2) + 50.0f32.powi(2);
        let grid_x2 = floats(&initializers[0]);
        assert_eq!(grid_x2.len(), 100);
        assert!((grid_x2[0] - (50.0f32 * 50.0) / md2).abs() < 1e-6);
        assert!((grid_x2[99] - (49.0f32 * 49.0) / md2).abs() < 1e-6);
    }

    #[test]
    fn legacy_modes_keep_the_runtime_gain_map_form() {
        for mode in [BlockOpsetMode::Custom, BlockOpsetMode::MnnIspMin] {
            let mut block = VignettingBlock::new(100, 100, 0.5)
                .with_instance("lsc")
                .with_channels(4);
            block.set_opset_mode(mode);
            block.set_input_source("unpack/frame");
            let nodes: Vec<TestNode> = block.nodes().iter().map(|n| parse_node(n)).collect();
            assert_eq!(nodes.len(), 1, "{mode:?} must emit the legacy Mul");
            assert_eq!(nodes[0].op, "Mul");
            assert_eq!(
                nodes[0].inputs,
                vec!["unpack/frame", "vignetting_lsc/gain_map"]
            );
            assert!(block.initializers().is_empty(), "{mode:?} bakes nothing");
            let inputs = block.extra_inputs();
            assert_eq!(inputs.len(), 1);
            assert_eq!(inputs[0].0, "vignetting_lsc/gain_map");
            assert!(block.extra_input_defaults().is_empty());
        }
    }

    #[test]
    fn primitive_mode_with_custom_falloff_falls_back_to_legacy() {
        let mut block = VignettingBlock::new(100, 100, 0.5).with_falloff(2.5);
        block.set_opset_mode(BlockOpsetMode::Primitive);
        block.set_input_source("unpack/frame");
        let nodes: Vec<TestNode> = block.nodes().iter().map(|n| parse_node(n)).collect();
        assert_eq!(nodes.len(), 1, "falloff != 2.0 keeps the legacy Mul");
        assert_eq!(nodes[0].op, "Mul");
        assert_eq!(nodes[0].inputs[1], "vignetting/gain_map");
        assert!(block.initializers().is_empty());
    }
}
