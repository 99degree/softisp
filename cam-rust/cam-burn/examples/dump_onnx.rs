use cam_isp::pipeline::{BlockOpsetMode, GraphComposer, IspBlock};
use cam_isp::profile::PipelineProfile;

fn main() {
    for (label, profile) in [
        ("LITE", PipelineProfile::LITE),
        ("MED", PipelineProfile::MED),
        ("HEAVY", PipelineProfile::HEAVY),
        ("FUSED", PipelineProfile::FUSED),
    ] {
        let mut blocks = profile.build_blocks(64, 64, 0);
        blocks.extend(profile.build_aux_blocks(64, 64));
        for block in &mut blocks {
            block.set_opset_mode(BlockOpsetMode::Primitive);
        }
        let refs: Vec<&dyn IspBlock> = blocks.iter().map(|b| b.as_ref()).collect();
        match GraphComposer::compose_from_vec_with_mode(
            &refs,
            &[],
            21,
            Some(BlockOpsetMode::Primitive),
        ) {
            Ok(bytes) => {
                let path = format!(".tmp/{label}.onnx");
                std::fs::write(&path, &bytes).unwrap();
                println!("{label}: {} bytes -> {path}", bytes.len());
            }
            Err(error) => println!("{label}: compose failed: {error}"),
        }
    }
}
