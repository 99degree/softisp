//! Post-CCM RGB stage blocks: FCS, LDCI, EE, bilateral, vignetting,
//! saturation, colorspace, sharpen, wavelet denoise and auto contrast.
//! Split out of `profile/chain.rs`.

use super::*;

impl PipelineProfile {
    pub(super) fn push_post_ops(
        &self,
        blocks: &mut Vec<Box<dyn IspBlock>>,
        tail_w: u32,
        tail_h: u32,
    ) {
        if self.use_fcs {
            info!("  fcs: FcsBlock");
            blocks.push(Box::new(FcsBlock::new()));
        } else {
            info!("  fcs: IDENTITY");
            blocks.push(Box::new(crate::blocks::IdentityBlock::new("fcs")));
        }
        if self.use_ldci {
            info!("  ldci: LdciBlock (fused={})", self.fuse_stages.ldci);
            blocks.push(Box::new(
                LdciBlock::new().with_opset_mode(
                    if self
                        .fuse_stages
                        .allows(self.opset_mode, self.fuse_stages.ldci)
                    {
                        BlockOpsetMode::MnnIspMin
                    } else {
                        BlockOpsetMode::Primitive
                    },
                ),
            ));
        } else {
            info!("  ldci: IDENTITY");
            blocks.push(Box::new(crate::blocks::IdentityBlock::new("ldci")));
        }
        if self.use_ee {
            info!("  ee: EeBlock");
            // EE emits a fused `isp.ee` extra op, which MNN's converter rewrites
            // into a Vulkan Extra op backed by a SPIR-V shader — but only when
            // the node is reachable as the chain's sole consumer of its input.
            // Any pass-through block sitting directly in front of it (`ldci`
            // here is an Identity when LDCI is off) makes the converter drop the
            // fusion, leaving a dead `isp.ee` whose output reads as zeros. The
            // `Primitive` form is a plain `Conv`, which has no such requirement.
            // Primitive stays the default because the fused form needs an exact
            // upstream pattern and silently yields zeros when the converter
            // declines to rewrite it. An explicit MnnIspMin request from the
            // profile overrides that so fusion can be tried deliberately.
            blocks.push(Box::new(
                EeBlock::new().with_opset_mode(
                    if self
                        .fuse_stages
                        .allows(self.opset_mode, self.fuse_stages.ee)
                    {
                        BlockOpsetMode::MnnIspMin
                    } else {
                        BlockOpsetMode::Primitive
                    },
                ),
            ));
        } else {
            info!("  ee: IDENTITY");
            blocks.push(Box::new(crate::blocks::IdentityBlock::new("ee")));
        }

        if self.use_bilateral {
            info!("  bilateral: BilateralBlock");
            blocks.push(Box::new(crate::blocks::BilateralBlock::new_default()));
        } else {
            info!("  bilateral: IDENTITY");
            blocks.push(Box::new(crate::blocks::IdentityBlock::new("bilateral")));
        }

        if self.use_vignetting {
            info!("  vignetting: VignettingBlock");
            // The gain map has to describe the RGB tail it corrects, not a
            // guessed 16:9 crop of it. Three planes, because both engines write
            // the tail map as `[1,3,h,w]` (`vignetting/gain_map`).
            blocks.push(Box::new(
                crate::blocks::VignettingBlock::new_default(tail_w, tail_h).with_channels(3),
            ));
        } else {
            info!("  vignetting: IDENTITY");
            blocks.push(Box::new(crate::blocks::IdentityBlock::new("vignetting")));
        }

        if self.use_saturation {
            info!("  saturation: SaturationBlock");
            blocks.push(Box::new(crate::blocks::SaturationBlock::new_default()));
        } else {
            info!("  saturation: IDENTITY");
            blocks.push(Box::new(crate::blocks::IdentityBlock::new("saturation")));
        }

        if self.use_colorspace {
            info!("  colorspace: ColorSpaceBlock");
            blocks.push(Box::new(crate::blocks::ColorSpaceBlock::rgb_to_hsv()));
        } else {
            info!("  colorspace: IDENTITY");
            blocks.push(Box::new(crate::blocks::IdentityBlock::new("colorspace")));
        }

        // Gamma is owned by ToneBlock (primitive Pow / fused isp.tone), which
        // already sits in this chain. A separate GammaBlock would apply the
        // curve twice. See docs/isp/20261126-isp-display-absorption-audit.md.
        info!("  gamma: IDENTITY (encoded by tone stage)");
        blocks.push(Box::new(crate::blocks::IdentityBlock::new("gamma")));

        if self.use_sharpen {
            info!("  sharpen: SharpenBlock");
            blocks.push(Box::new(crate::blocks::SharpenBlock::new(0.5)));
        } else {
            info!("  sharpen: IDENTITY");
            blocks.push(Box::new(crate::blocks::IdentityBlock::new("sharpen")));
        }

        if self.use_wavelet_denoise {
            info!("  wavelet_denoise: WaveletDenoiseBlock");
            blocks.push(Box::new(crate::blocks::WaveletDenoiseBlock::new()));
        } else {
            info!("  wavelet_denoise: IDENTITY");
            blocks.push(Box::new(crate::blocks::IdentityBlock::new(
                "wavelet_denoise",
            )));
        }

        if self.use_auto_contrast {
            info!("  auto_contrast: AutoContrastBlock");
            blocks.push(Box::new(crate::blocks::AutoContrastBlock::new(1.0)));
        } else {
            info!("  auto_contrast: IDENTITY");
            blocks.push(Box::new(crate::blocks::IdentityBlock::new("auto_contrast")));
        }
    }
}
