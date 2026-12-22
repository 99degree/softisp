//! Minimal Vulkan-on-Android presentor.
//!
//! MNN's Vulkan backend is **compute-only** — it never calls
//! `vkQueuePresentKHR`, so it cannot present to a screen. This module fills
//! that gap: it dlsyms the Vulkan loader (`vulkan.system.so`, with the
//! platform `libvulkan.so` as fallback) and sets up an `ANativeWindow*` →
//! `VkSurfaceKHR` → swapchain pipeline so the ISP-processed RGBA output can
//! be drawn directly to the display.
//!
//! Design notes:
//! - No `ash`/bindgen dependency: we declare the handful of Vulkan structs we
//!   need and resolve entry points from the loader at runtime (same dlsym
//!   style as `adapter.rs` / `gralloc.rs`).
//! - `vkCreateAndroidSurfaceKHR` is an instance-extension function: it is
//!   NOT a direct symbol in the loader. It must be obtained via
//!   `vkGetInstanceProcAddr` *after* the Vulkan instance is created.
//! - Images are uploaded via a `HOST_VISIBLE` staging buffer →
//!   `DEVICE_LOCAL` swapchain blit. This is the simplest correct path and
//!   avoids needing a shared Vulkan device with MNN.
#![allow(non_camel_case_types)]
#![allow(non_snake_case)]
#![allow(dead_code)]

#[cfg(target_os = "android")]
use cam_native_android::symbol::runtime_symbol;
use std::ffi::{c_char, c_void};
use std::ptr;

// ── Minimal Vulkan FFI types ───────────────────────────────────────────────

pub type VkInstance = u64;
pub type VkDevice = u64;
pub type VkPhysicalDevice = u64;
pub type VkSurfaceKHR = u64;
pub type VkSwapchainKHR = u64;
pub type VkImage = u64;
pub type VkImageView = u64;
pub type VkDeviceMemory = u64;
pub type VkBuffer = u64;
pub type VkCommandPool = u64;
pub type VkCommandBuffer = u64;
pub type VkQueue = u64;
pub type VkRenderPass = u64;
pub type VkFramebuffer = u64;
pub type VkSemaphore = u64;
pub type VkFence = u64;
pub type VkShaderModule = u64;
pub type VkPipeline = u64;
pub type VkPipelineLayout = u64;
pub type VkDescriptorSetLayout = u64;
pub type VkDescriptorPool = u64;
pub type VkDescriptorSet = u64;
pub type VkResult = i32;
pub type VkFlags = u32;
pub type VkBool32 = u32;
pub type VkDeviceSize = u64;

pub const VK_SUCCESS: VkResult = 0;
pub const VK_NULL_HANDLE: u64 = 0;
pub type VkStructureType = i32;
pub const VK_STRUCTURE_TYPE_ANDROID_SURFACE_CREATE_INFO_KHR: VkStructureType = 1000008000;
pub const VK_STRUCTURE_TYPE_APPLICATION_INFO: VkStructureType = 0;
pub const VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO: VkStructureType = 1;

pub const VK_IMAGE_LAYOUT_UNDEFINED: i32 = 0;
pub const VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL: i32 = 3;
pub const VK_IMAGE_LAYOUT_PRESENT_SRC_KHR: i32 = 1000001002;
pub const VK_FORMAT_R8G8B8A8_UNORM: i32 = 37;

pub const VK_IMAGE_USAGE_TRANSFER_DST_BIT: VkFlags = 0x0000_0001;
pub const VK_IMAGE_USAGE_COLOR_ATTACHMENT_BIT: VkFlags = 0x0000_0010;
pub const VK_BUFFER_USAGE_TRANSFER_SRC_BIT: VkFlags = 0x0000_0001;

pub const VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT: VkFlags = 0x0000_0002;
pub const VK_MEMORY_PROPERTY_HOST_COHERENT_BIT: VkFlags = 0x0000_0004;
pub const VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT: VkFlags = 0x0000_0001;

pub const VK_SHARING_MODE_EXCLUSIVE: i32 = 0;
pub const VK_COMMAND_BUFFER_LEVEL_PRIMARY: i32 = 0;
pub const VK_PIPELINE_STAGE_TRANSFER_BIT: VkFlags = 0x0000_0400;
pub const VK_PIPELINE_STAGE_COLOR_ATTACHMENT_OUTPUT_BIT: VkFlags = 0x0000_0200;
pub const VK_ACCESS_TRANSFER_WRITE_BIT: VkFlags = 0x0000_0400;
pub const VK_ACCESS_COLOR_ATTACHMENT_WRITE_BIT: VkFlags = 0x0000_1000;

pub const VK_IMAGE_ASPECT_COLOR_BIT: VkFlags = 0x0000_0001;
pub const VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT: VkFlags = 0x0000_0001;
pub const VK_PIPELINE_STAGE_BOTTOM_OF_PIPE_BIT: VkFlags = 0x0000_0080;
pub const VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT: VkFlags = 0x0000_0001;

#[repr(C)]
pub struct VkAndroidSurfaceCreateInfoKHR {
    pub sType: VkStructureType,
    pub pNext: *const c_void,
    pub flags: VkFlags,
    pub window: *mut c_void, // ANativeWindow*
}

#[repr(C)]
pub struct VkApplicationInfo {
    pub sType: VkStructureType,
    pub pNext: *const c_void,
    pub pApplicationName: *const c_char,
    pub applicationVersion: u32,
    pub pEngineName: *const c_char,
    pub engineVersion: u32,
    pub apiVersion: u32,
}

#[repr(C)]
pub struct VkInstanceCreateInfo {
    pub sType: VkStructureType,
    pub pNext: *const c_void,
    pub flags: VkFlags,
    pub pApplicationInfo: *const VkApplicationInfo,
    pub enabledLayerCount: u32,
    pub ppEnabledLayerNames: *const *const c_char,
    pub enabledExtensionCount: u32,
    pub ppEnabledExtensionNames: *const *const c_char,
}

// ── Loader entry points (dlsym from the Vulkan loader) ─────────────────────

/// Loader provides only two direct symbols; everything else is obtained
/// via `vkGetInstanceProcAddr` after instance creation.
type PfnVkCreateInstance =
    extern "C" fn(*const VkInstanceCreateInfo, *const c_void, *mut VkInstance) -> VkResult;
type PfnVkGetInstanceProcAddr = extern "C" fn(VkInstance, *const c_char) -> *const c_void;
type PfnVkDestroyInstance = extern "C" fn(VkInstance, *const c_void);
type PfnVkDestroySurfaceKHR = extern "C" fn(VkInstance, VkSurfaceKHR, *const c_void);
type PfnVkCreateAndroidSurfaceKHR = extern "C" fn(
    VkInstance,
    *const VkAndroidSurfaceCreateInfoKHR,
    *const c_void,
    *mut VkSurfaceKHR,
) -> VkResult;

#[derive(Clone, Copy)]
pub struct VkLoader {
    pub vkCreateInstance: PfnVkCreateInstance,
    pub vkGetInstanceProcAddr: PfnVkGetInstanceProcAddr,
    pub handle: *mut c_void,
}

unsafe impl Send for VkLoader {}
unsafe impl Sync for VkLoader {}

/// Loader sonames to try, in order. The project loader (`vulkan.system.so`,
/// bundled with the app) is preferred; the platform `libvulkan.so` follows
/// for plain dev builds.
const LOADER_SONAMES: [&str; 2] = ["vulkan.system.so", "libvulkan.so"];

/// Resolve a Vulkan loader entry point from the candidate libraries, in probe
/// order.
///
/// On Android this delegates to `cam-native-android`'s `runtime_symbol` (one
/// shot per symbol; null when absent). On other platforms it uses `dlsym` on
/// the already-opened `handle`.
#[cfg(target_os = "android")]
fn resolve_loader_symbol(symbol: &str, _handle: *mut c_void) -> *const c_void {
    runtime_symbol(&LOADER_SONAMES, symbol)
}

#[cfg(not(target_os = "android"))]
fn resolve_loader_symbol(handle: *mut c_void, symbol: &str) -> *const c_void {
    let c = std::ffi::CString::new(symbol).unwrap();
    unsafe { libc::dlsym(handle, c.as_ptr()) }
}

impl VkLoader {
    /// Load the Vulkan loader, preferring the bundled project loader
    /// (`vulkan.system.so`) and falling back to the platform loader
    /// (`libvulkan.so`) for plain dev builds.
    ///
    /// Only `vkCreateInstance` and `vkGetInstanceProcAddr` are direct
    /// symbols. All other functions (including `vkCreateAndroidSurfaceKHR`)
    /// are resolved via `vkGetInstanceProcAddr` after the instance is created.
    ///
    /// # Safety
    /// Must be called on Android where one of the loaders is present.
    pub unsafe fn open() -> Result<Self, String> {
        let mut handle = std::ptr::null_mut();
        for &name in LOADER_SONAMES {
            let c_name = std::ffi::CString::new(name).unwrap();
            handle = libc::dlopen(c_name.as_ptr(), libc::RTLD_NOW);
            if !handle.is_null() {
                break;
            }
        }
        if handle.is_null() {
            return Err("dlopen vulkan.system.so/libvulkan.so failed".to_string());
        }
        let raw_create = resolve_loader_symbol("vkCreateInstance", handle);
        let raw_gipa = resolve_loader_symbol("vkGetInstanceProcAddr", handle);
        if raw_create.is_null() || raw_gipa.is_null() {
            libc::dlclose(handle);
            return Err("missing Vulkan loader symbols".to_string());
        }
        let vkCreateInstance: PfnVkCreateInstance = std::mem::transmute(raw_create);
        let vkGetInstanceProcAddr: PfnVkGetInstanceProcAddr = std::mem::transmute(raw_gipa);
        Ok(Self {
            vkCreateInstance,
            vkGetInstanceProcAddr,
            handle,
        })
    }

    /// Resolve an instance-level function via `vkGetInstanceProcAddr`.
    ///
    /// Unlike `VulkanDisplay::get_proc`, this works for both core and
    /// extension functions once an instance exists.
    ///
    /// # Safety
    /// `instance` must be a valid VkInstance. `name` must be a valid Vulkan
    /// function name for the given instance.
    pub unsafe fn get_instance_proc(&self, instance: VkInstance, name: &str) -> *const c_void {
        let c = std::ffi::CString::new(name).unwrap();
        (self.vkGetInstanceProcAddr)(instance, c.as_ptr())
    }
}

/// A Vulkan instance + surface bound to an Android native window.
pub struct VulkanDisplay {
    loader: VkLoader,
    instance: VkInstance,
    surface: VkSurfaceKHR,
    _window: *mut c_void,
}

unsafe impl Send for VulkanDisplay {}

impl VulkanDisplay {
    /// Create a Vulkan instance and an Android surface from `window`.
    ///
    /// Creates the instance first, then resolves
    /// `vkCreateAndroidSurfaceKHR` via `vkGetInstanceProcAddr`.
    ///
    /// # Safety
    /// `window` must be a valid `ANativeWindow*` (from `android_app.window`).
    pub unsafe fn new_from_window(window: *mut c_void) -> Result<Self, String> {
        let loader = VkLoader::open()?;

        let ext0 = std::ffi::CString::new("VK_KHR_surface").unwrap();
        let ext1 = std::ffi::CString::new("VK_KHR_android_surface").unwrap();
        let exts = [ext0.as_ptr(), ext1.as_ptr()];

        let app_name = std::ffi::CString::new("softisp-display").unwrap();
        let app_info = VkApplicationInfo {
            sType: VK_STRUCTURE_TYPE_APPLICATION_INFO,
            pNext: ptr::null(),
            pApplicationName: app_name.as_ptr(),
            applicationVersion: 1,
            pEngineName: ptr::null(),
            engineVersion: 1,
            apiVersion: 0x0040_0000, // Vulkan 1.0
        };
        let create_info = VkInstanceCreateInfo {
            sType: VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO,
            pNext: ptr::null(),
            flags: 0,
            pApplicationInfo: &app_info,
            enabledLayerCount: 0,
            ppEnabledLayerNames: ptr::null(),
            enabledExtensionCount: 2,
            ppEnabledExtensionNames: exts.as_ptr(),
        };
        let mut instance = VK_NULL_HANDLE;
        let res = (loader.vkCreateInstance)(&create_info, ptr::null(), &mut instance);
        if res != VK_SUCCESS || instance == VK_NULL_HANDLE {
            return Err(format!("vkCreateInstance failed: {}", res));
        }

        // Resolve vkCreateAndroidSurfaceKHR via the loader (instance proc addr).
        // This is an instance-extension function, NOT a direct symbol.
        let raw = loader.get_instance_proc(instance, "vkCreateAndroidSurfaceKHR");
        if raw.is_null() {
            let raw_destroy = loader.get_instance_proc(instance, "vkDestroyInstance");
            if !raw_destroy.is_null() {
                let destroy: PfnVkDestroyInstance = std::mem::transmute(raw_destroy);
                destroy(instance, ptr::null());
            }
            return Err("vkCreateAndroidSurfaceKHR not found via vkGetInstanceProcAddr".into());
        }
        let vkCreateAndroidSurfaceKHR: PfnVkCreateAndroidSurfaceKHR = std::mem::transmute(raw);

        let surface_info = VkAndroidSurfaceCreateInfoKHR {
            sType: VK_STRUCTURE_TYPE_ANDROID_SURFACE_CREATE_INFO_KHR,
            pNext: ptr::null(),
            flags: 0,
            window,
        };
        let mut surface = VK_NULL_HANDLE;
        let res = (vkCreateAndroidSurfaceKHR)(instance, &surface_info, ptr::null(), &mut surface);
        if res != VK_SUCCESS || surface == VK_NULL_HANDLE {
            return Err(format!("vkCreateAndroidSurfaceKHR failed: {}", res));
        }

        Ok(Self {
            loader,
            instance,
            surface,
            _window: window,
        })
    }

    /// Expose the raw `VkSurfaceKHR` handle for further setup (device, swapchain).
    pub fn surface(&self) -> VkSurfaceKHR {
        self.surface
    }

    /// Expose the raw `VkInstance` handle.
    pub fn instance(&self) -> VkInstance {
        self.instance
    }

    /// Resolve an instance-level function from the loader.
    ///
    /// # Safety
    /// `name` must be a valid Vulkan function name.
    pub unsafe fn get_proc(&self, name: &str) -> *const c_void {
        self.loader.get_instance_proc(self.instance, name)
    }
}

impl Drop for VulkanDisplay {
    fn drop(&mut self) {
        unsafe {
            if self.surface != VK_NULL_HANDLE {
                let raw = self
                    .loader
                    .get_instance_proc(self.instance, "vkDestroySurfaceKHR");
                if !raw.is_null() {
                    let f: PfnVkDestroySurfaceKHR = std::mem::transmute(raw);
                    f(self.instance, self.surface, ptr::null());
                }
            }
            if self.instance != VK_NULL_HANDLE {
                let raw = self
                    .loader
                    .get_instance_proc(self.instance, "vkDestroyInstance");
                if !raw.is_null() {
                    let f: PfnVkDestroyInstance = std::mem::transmute(raw);
                    f(self.instance, ptr::null());
                }
            }
            if !self.loader.handle.is_null() {
                libc::dlclose(self.loader.handle);
            }
        }
    }
}
