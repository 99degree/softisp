//! Gives the cdylib a SONAME so the core can `dlopen` it by name.
//!
//! The shim preloads `libcam_burn.so` (memfd) before the core starts; the Android
//! linker registers a loaded library under its `DT_SONAME`, so without one
//! the name lookup fails even though the library is already mapped.
//!
//! With the `onnx-import` feature this script also regenerates the committed
//! Burn models under `src/generated/` from the ONNX sources; the regeneration
//! command is documented in `docs/isp/20261128-burn-onnx-engine.md`.
//!
//! Maintenance-only: `src/generated/` is a reference/fallback path. Default
//! runtime execution uses IR-IR (`burn-runtime-graph`) instead of generated Rust.

#[cfg(feature = "onnx-import")]
use burn_onnx::{LoadStrategy, ModelGen};

#[cfg(feature = "onnx-import")]
include!("src/onnx_compat.rs");

#[cfg(feature = "onnx-import")]
use cam_isp::pipeline::{BlockOpsetMode, GraphComposer, IspBlock};
#[cfg(feature = "onnx-import")]
use cam_isp::profile::PipelineProfile;

fn main() {
    println!("cargo:rustc-cdylib-link-arg=-Wl,-soname,libcam_burn.so");
    println!("cargo:rerun-if-changed=../../isp-rectifier/models/fusedispcontroller_light.onnx");
    println!("cargo:rerun-if-changed=src/onnx_compat.rs");
    println!("cargo:rerun-if-changed=build.rs");

    #[cfg(feature = "onnx-import")]
    {
        ModelGen::new()
            .input("../../isp-rectifier/models/fusedispcontroller_light.onnx")
            .out_dir("src/generated")
            .load_strategy(LoadStrategy::Embedded)
            .run_from_cli();
        let source = patch_generated_include("fusedispcontroller_light");
        std::fs::write(
            "src/generated/fusedispcontroller_light.rs",
            strip_clamp_parens(&source),
        )
        .expect("patch generated Burn controller");

        let out_dir =
            std::path::PathBuf::from(std::env::var_os("OUT_DIR").expect("OUT_DIR is set by Cargo"));
        let mut meta = String::from(
            "// Generated from committed Burn pipeline models by build.rs.\n\
             // Keep the input/output order in sync with each generated forward().\n",
        );
        for (name, profile) in [
            ("pipeline_lite", PipelineProfile::LITE),
            ("pipeline_med", PipelineProfile::MED),
            ("pipeline_heavy", PipelineProfile::HEAVY),
            ("pipeline_fused", PipelineProfile::FUSED),
        ] {
            let mut blocks = profile.build_blocks(64, 64, 0);
            blocks.extend(profile.build_aux_blocks(64, 64));
            for block in &mut blocks {
                block.set_opset_mode(BlockOpsetMode::Primitive);
            }
            let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
            let custom = GraphComposer::compose_from_vec_with_mode(
                &refs,
                &[],
                21,
                Some(BlockOpsetMode::Primitive),
            )
            .unwrap_or_else(|error| panic!("compose {name}: {error}"));
            let squeezed = lift_squeeze_axes(&custom)
                .unwrap_or_else(|error| panic!("patch squeeze {name}: {error}"));
            let standard = lift_concat_shapes(&squeezed)
                .unwrap_or_else(|error| panic!("patch concat {name}: {error}"));
            let standard = cast_bool_comparisons(&standard)
                .unwrap_or_else(|error| panic!("patch comparisons {name}: {error}"));
            let standard = select_graph_outputs(&standard, pipeline_outputs(name))
                .unwrap_or_else(|error| panic!("select outputs {name}: {error}"));
            let onnx_path = out_dir.join(format!("{name}.onnx"));
            std::fs::write(&onnx_path, standard).expect("write pipeline model");

            let _ = std::fs::remove_file(format!("src/generated/{name}.rs"));
            let _ = std::fs::remove_file(format!("src/generated/{name}.bpk"));
            ModelGen::new()
                .input(onnx_path.to_string_lossy().as_ref())
                .out_dir("src/generated")
                .load_strategy(LoadStrategy::Embedded)
                .run_from_cli();
            let source = patch_generated_include(name);
            let source = patch_dynamic_pools(name, &strip_clamp_parens(&source));
            let source = patch_bool_and(&source);
            let source = strip_unused_from_bytes(&source);
            std::fs::write(format!("src/generated/{name}.rs"), &source)
                .expect("patch generated Burn pipeline");
            let inputs = generated_input_names(&source);
            let outputs =
                graph_output_names(&std::fs::read(&onnx_path).expect("read pipeline model"))
                    .unwrap_or_else(|error| panic!("parse outputs {name}: {error}"));
            let prefix = name.to_ascii_uppercase();
            meta.push_str(&format!(
                "pub const {prefix}_INPUTS: &[&str] = &[{}];\n",
                rust_string_list(&inputs)
            ));
            meta.push_str(&format!(
                "#[cfg(any(test, feature = \"burn-runtime-graph\"))]\npub const {prefix}_OUTPUTS: &[&str] = &[{}];\n",
                rust_string_list(&outputs)
            ));
        }
        std::fs::write("src/generated/pipeline_meta.rs", meta)
            .expect("write generated pipeline metadata");
        format_generated(&[
            "src/generated/fusedispcontroller_light.rs",
            "src/generated/pipeline_lite.rs",
            "src/generated/pipeline_med.rs",
            "src/generated/pipeline_heavy.rs",
            "src/generated/pipeline_fused.rs",
            "src/generated/pipeline_meta.rs",
        ]);
        patch_scalar_from_data(&[
            "src/generated/pipeline_med.rs",
            "src/generated/pipeline_heavy.rs",
            "src/generated/pipeline_fused.rs",
        ]);
    }
}

#[cfg(feature = "onnx-import")]
fn format_generated(files: &[&str]) {
    let status = std::process::Command::new("rustfmt")
        .arg("--edition")
        .arg("2021")
        .args(files)
        .status()
        .expect("run rustfmt on generated Burn models");
    assert!(status.success(), "rustfmt failed on generated Burn models");
}

#[cfg(feature = "onnx-import")]
fn patch_generated_include(name: &str) -> String {
    let generated = format!("src/generated/{name}.rs");
    let source = std::fs::read_to_string(&generated).expect("read generated Burn model");
    let patched = source.replace(
        &format!("include_bytes!(\"src/generated/{name}.bpk\")"),
        &format!("include_bytes!(\"{name}.bpk\")"),
    );
    std::fs::write(&generated, &patched).expect("patch generated Burn model include");
    patched
}

#[cfg(feature = "onnx-import")]
fn patch_dynamic_pools(name: &str, source: &str) -> String {
    let (old, new): (&str, &str) = match name {
        "pipeline_lite" => (
            "        let averagepool2d1_out1 = self.averagepool2d1.forward(clip1_out1.clone());",
            "        let averagepool2d1_out1 =\n            crate::pipeline_support::dynamic_avg_pool(&clip1_out1.clone(), 6, 8);",
        ),
        "pipeline_med" => (
            "        let averagepool2d1_out1 = self.averagepool2d1.forward(clip2_out1.clone());",
            "        let averagepool2d1_out1 =\n            crate::pipeline_support::dynamic_avg_pool(&clip2_out1.clone(), 6, 8);",
        ),
        "pipeline_heavy" => (
            "        let averagepool2d4_out1 = self.averagepool2d4.forward(clip2_out1.clone());",
            "        let averagepool2d4_out1 =\n            crate::pipeline_support::dynamic_avg_pool(&clip2_out1.clone(), 6, 8);",
        ),
        "pipeline_fused" => (
            "        let averagepool2d1_out1 = self.averagepool2d1.forward(sub1_out1.clone());",
            "        let averagepool2d1_out1 =\n            crate::pipeline_support::dynamic_avg_pool(&sub1_out1.clone(), 6, 8);",
        ),
        _ => return source.to_string(),
    };
    source.replace(old, new)
}

#[cfg(feature = "onnx-import")]
fn patch_bool_and(source: &str) -> String {
    // `cast_bool_comparisons` turns BOOL comparison results into F32 0/1
    // masks, so the ONNX `And` nodes generated afterwards receive F32
    // tensors and Burn has no `bool_and` for them. Multiplication is the
    // exact AND for 0/1 masks.
    source.replace(".bool_and(", ".mul(")
}

#[cfg(feature = "onnx-import")]
fn patch_scalar_from_data(files: &[&str]) {
    // The ONNX `Size` op lowers to a scalar wrapped as a rank-2 tensor, but
    // burn-onnx feeds it rank-1 data and Burn 0.22 rejects the mismatch at
    // runtime. Build the scalar at rank 1; the following `reshape([1, 1])`
    // restores the rank-2 shape. This runs after rustfmt because burn-onnx
    // splits `Tensor::<2usize` and `>::from_data(` across lines.
    for file in files {
        let source = std::fs::read_to_string(file).expect("read generated Burn pipeline");
        let patched = source.replace(
            "Tensor::<2usize>::from_data(",
            "Tensor::<1usize>::from_data(",
        );
        if patched != source {
            std::fs::write(file, patched).expect("patch scalar from_data rank");
        }
    }
}

#[cfg(feature = "onnx-import")]
fn strip_clamp_parens(source: &str) -> String {
    source
        .replace(".clamp((", ".clamp(")
        .replace(" as f64), (", " as f64, ")
        .replace(" as f64));", " as f64);")
}

#[cfg(feature = "onnx-import")]
fn strip_unused_from_bytes(source: &str) -> String {
    let method = "    /// Load model weights from in-memory bytes.\n\
                  \x20   ///\n\
                  \x20   /// The bytes must be the contents of a `.bpk` file.\n\
                  \x20   pub fn from_bytes(bytes: Bytes, device: &Device) -> Self {\n\
                  \x20       let mut model = Self::new(device);\n\
                  \x20       let mut store = BurnpackStore::from_bytes(Some(bytes));\n\
                  \x20       model\n\
                  \x20           .load_from(&mut store)\n\
                  \x20           .unwrap_or_else(|e| panic!(\"Failed to load burnpack bytes: {e}\"));\n\
                  \x20       model\n\
                  \x20   }\n";
    source
        .replace(method, "")
        .replace("use burn::tensor::Bytes;\n", "")
}

#[cfg(feature = "onnx-import")]
fn generated_input_names(source: &str) -> Vec<String> {
    let start = source
        .find("pub fn forward(")
        .and_then(|at| source[at..].find('\n').map(|offset| at + offset + 1))
        .expect("generated forward signature");
    let end = source[start..]
        .find(") -> (")
        .map(|offset| start + offset)
        .expect("generated forward return type");
    source[start..end]
        .lines()
        .filter_map(|line| {
            let line = line.trim();
            let (name, _) = line.split_once(':')?;
            (!name.is_empty() && name != "&self").then(|| name.trim().to_string())
        })
        .collect()
}

#[cfg(feature = "onnx-import")]
fn pipeline_outputs(name: &str) -> &'static [&'static str] {
    match name {
        "pipeline_lite" => &[
            "CalibrationBlock/frame",
            "aux_hook_out/out",
            "ZoneStatsBlock/frame",
            "ChannelMeansBlock/frame",
        ],
        "pipeline_med" => &[
            "CalibrationBlock/frame",
            "saturation/output",
            "ZoneStatsBlock/frame",
            "ChannelMeansBlock/frame",
            "ToneStatsBlock/frame",
        ],
        "pipeline_heavy" => &[
            "CalibrationBlock/frame",
            "SharpenBlock/frame",
            "ZoneStatsBlock/frame",
            "ChannelMeansBlock/frame",
            "ToneStatsBlock/frame",
            "CoarseHistogramBlock/frame",
        ],
        "pipeline_fused" => &[
            "CalibrationBlock/frame",
            "saturation/output",
            "ZoneStatsBlock/frame",
            "ChannelMeansBlock/frame",
            "ToneStatsBlock/frame",
            "CoarseHistogramBlock/frame",
        ],
        _ => panic!("unknown pipeline model {name}"),
    }
}

#[cfg(feature = "onnx-import")]
fn graph_output_names(model: &[u8]) -> Result<Vec<String>, String> {
    let model_fields = parse_fields(model)?;
    let graph = model_fields
        .into_iter()
        .find(|field| field.number == 7 && field.wire == 2)
        .ok_or("model has no graph")?;
    Ok(parse_fields(&graph.payload)?
        .into_iter()
        .filter(|field| field.number == 12 && field.wire == 2)
        .filter_map(|field| proto_name(&field.payload))
        .collect())
}

#[cfg(feature = "onnx-import")]
fn rust_string_list(names: &[String]) -> String {
    names
        .iter()
        .map(|name| format!("{name:?}"))
        .collect::<Vec<_>>()
        .join(", ")
}
