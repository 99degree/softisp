#[cfg(feature = "onnx-import")]
use burn_onnx::{LoadStrategy, ModelGen};

fn main() {
    println!("cargo:rerun-if-changed=../../isp-rectifier/models/fusedispcontroller_light.onnx");
    println!("cargo:rerun-if-changed=build.rs");

    #[cfg(feature = "onnx-import")]
    {
        ModelGen::new()
            .input("../../isp-rectifier/models/fusedispcontroller_light.onnx")
            .out_dir("src/generated")
            .load_strategy(LoadStrategy::Embedded)
            .run_from_cli();

        let generated = "src/generated/fusedispcontroller_light.rs";
        let source = std::fs::read_to_string(generated).expect("read generated Burn model");
        let patched = source.replace(
            "include_bytes!(\"src/generated/fusedispcontroller_light.bpk\")",
            "include_bytes!(\"fusedispcontroller_light.bpk\")",
        );
        std::fs::write(generated, patched).expect("patch generated Burn model include path");
    }
}
