//! Direct Vulkan inference engine for the SoftISP pipeline.
//!
//! `DirectVulkanEngine` lives in `cam-isp` behind the `direct_vulkan` feature;
//! this crate packages it as a standalone shared object (`libcam_vulkan.so`)
//! that registers it through the dynamic engine ABI in [`ffi`].

pub mod ffi;
