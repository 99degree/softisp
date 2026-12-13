// Generated passthrough loader for Android hwvulkan HAL drivers.
#define VK_USE_PLATFORM_ANDROID_KHR
#define VK_ENABLE_BETA_EXTENSIONS
#include <vulkan/vulkan.h>
#include <sys/system_properties.h>
#include <dlfcn.h>
#include <dirent.h>
#include <cctype>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>
#include <string>
#include <mutex>

#ifndef SOFTISP_VULKAN_VARIANT
#define SOFTISP_VULKAN_VARIANT 0
#endif
#define SOFTISP_VARIANT_AUTO 0
#define SOFTISP_VARIANT_TURNIP 1
#define SOFTISP_VARIANT_FREEDRENO 2
#define SOFTISP_VARIANT_PANVK 3
#define SOFTISP_VARIANT_PANFORK 4
#define SOFTISP_VARIANT_MALI 5
#define SOFTISP_VARIANT_ADRENO 6

static PFN_vkGetInstanceProcAddr g_hal_gipa = nullptr;
static PFN_vkGetInstanceProcAddr g_fallback_gipa = nullptr;
static PFN_vkGetDeviceProcAddr g_gdpa = nullptr;
static void* g_hal_handle = nullptr;
static void* g_fallback_handle = nullptr;
static VkInstance g_instance = VK_NULL_HANDLE;
static VkDevice g_device = VK_NULL_HANDLE;
static VkInstance g_instances[16];
static int g_instance_count = 0;
static VkDevice g_devices[16];
static int g_device_count = 0;
static std::mutex g_registry_lock;

enum class PlatformFamily { Unknown, Adreno, Mali };

static std::string lower_copy(const char* value) {
    std::string result(value == nullptr ? "" : value);
    for (char& c : result) c = static_cast<char>(std::tolower(c));
    return result;
}

static PlatformFamily family_from_value(const std::string& value) {
    if (value.find("adreno") != std::string::npos ||
        value.find("qcom") != std::string::npos) {
        return PlatformFamily::Adreno;
    }
    if (value.find("mali") != std::string::npos ||
        value.find("panvk") != std::string::npos ||
        value.find("panfork") != std::string::npos ||
        value.find("bifrost") != std::string::npos ||
        value.find("midgard") != std::string::npos ||
        value.find("valhall") != std::string::npos) {
        return PlatformFamily::Mali;
    }
    return PlatformFamily::Unknown;
}

static PlatformFamily detect_platform(bool* force_system) {
    *force_system = false;
    const char* override = getenv("SOFTISP_VULKAN_PLATFORM");
    if (override != nullptr && override[0] != '\0') {
        std::string value = lower_copy(override);
        fprintf(stderr, "[softisp-vulkan] platform override=%s\n", override);
        if (value.find("generic") != std::string::npos ||
            value.find("system") != std::string::npos) {
            *force_system = true;
            return PlatformFamily::Unknown;
        }
        return family_from_value(value);
    }

    const char* keys[] = {"ro.hardware.vulkan", "ro.hardware", "ro.board.platform",
                          "ro.product.board", "ro.chipname", "ro.hardware.gpu"};
    for (const char* key : keys) {
        char value[PROP_VALUE_MAX] = {0};
        if (__system_property_get(key, value) <= 0) continue;
        std::string lowered = lower_copy(value);
        fprintf(stderr, "[softisp-vulkan] getprop %s=%s\n", key, lowered.c_str());
        PlatformFamily family = family_from_value(lowered);
        if (family != PlatformFamily::Unknown) return family;
    }
    return PlatformFamily::Unknown;
}

static void init_fallback_loader() {
    if (g_fallback_gipa != nullptr) return;
    g_fallback_handle = dlopen("/system/lib64/libvulkan.so", RTLD_NOW | RTLD_LOCAL);
    if (g_fallback_handle == nullptr) {
        g_fallback_handle = dlopen("libvulkan.so.1", RTLD_NOW | RTLD_LOCAL);
    }
    if (g_fallback_handle == nullptr) {
        fprintf(stderr, "[softisp-vulkan] system loader unavailable: %s\n", dlerror());
        return;
    }
    g_fallback_gipa = reinterpret_cast<PFN_vkGetInstanceProcAddr>(
        dlsym(g_fallback_handle, "vkGetInstanceProcAddr"));
    if (g_fallback_gipa == nullptr) {
        fprintf(stderr, "[softisp-vulkan] system loader has no vkGetInstanceProcAddr\n");
        return;
    }
    fprintf(stderr, "[softisp-vulkan] system loader ready (last resort)\n");
}

// Tier 1 support: Mesa hwvulkan (Turnip/Panvk) via its Khronos loader and
// ICD json. The builtin vendor HAL modules advertise shader capabilities
// they cannot honour (the Adreno HAL rejects cubecl's SPIR-V 1.4 module
// with VK_ERROR_UNKNOWN while Mesa compiles the identical bytes), so Mesa
// runs first and the vendor driver remains the fallback tier.
static std::string scan_mesa_icd_dir() {
    const char* prefix = getenv("PREFIX");
    if (prefix == nullptr || prefix[0] == '\0') return std::string();
    std::string dir = std::string(prefix) + "/share/vulkan/icd.d";
    DIR* handle = opendir(dir.c_str());
    if (handle == nullptr) return std::string();
    std::string preferred;
    std::string others;
    while (struct dirent* entry = readdir(handle)) {
        std::string name = entry->d_name;
        if (name.size() <= 5 || name.compare(name.size() - 5, 5, ".json") != 0) continue;
        std::string lowered = lower_copy(name.c_str());
        bool hw_driver = lowered.find("freedreno") != std::string::npos ||
                         lowered.find("turnip") != std::string::npos ||
                         lowered.find("panvk") != std::string::npos ||
                         lowered.find("panfork") != std::string::npos;
        std::string& bucket = hw_driver ? preferred : others;
        if (!bucket.empty()) bucket += ':';
        bucket += dir + "/" + name;
    }
    closedir(handle);
    if (preferred.empty()) return others;
    if (others.empty()) return preferred;
    return preferred + ":" + others;
}

// Report what a driver actually is before anything commits to it: API
// version, vendor and whether the storage-buffer extension CubeCL's native
// Vulkan path needs is present. Version mismatches here are the difference
// between a clear "unsupported" and a segfault inside ash.
static void report_physical_devices(PFN_vkGetInstanceProcAddr gipa, VkInstance instance,
                                    const char* label) {
    auto enumerate = reinterpret_cast<PFN_vkEnumeratePhysicalDevices>(
        gipa(instance, "vkEnumeratePhysicalDevices"));
    auto get_props = reinterpret_cast<PFN_vkGetPhysicalDeviceProperties>(
        gipa(instance, "vkGetPhysicalDeviceProperties"));
    auto enum_ext = reinterpret_cast<PFN_vkEnumerateDeviceExtensionProperties>(
        gipa(instance, "vkEnumerateDeviceExtensionProperties"));
    uint32_t count = 0;
    if (enumerate == nullptr || get_props == nullptr ||
        enumerate(instance, &count, nullptr) != VK_SUCCESS || count == 0) {
        return;
    }
    VkPhysicalDevice devices[8] = {};
    uint32_t found = count < 8 ? count : 8;
    if (enumerate(instance, &found, devices) != VK_SUCCESS) return;
    for (uint32_t i = 0; i < found; ++i) {
        VkPhysicalDeviceProperties props;
        get_props(devices[i], &props);
        // Extensions the zero-copy paths hinge on. AHB import needs the
        // Android AHB extension; CubeCL's native path wants buffer device
        // address; dma_buf is the Turnip-style alternative.
        bool has_bda = false;
        bool has_ahb = false;
        bool has_dma_buf = false;
        bool has_external_fd = false;
        if (enum_ext != nullptr) {
            uint32_t ext_count = 0;
            if (enum_ext(devices[i], nullptr, &ext_count, nullptr) == VK_SUCCESS && ext_count > 0) {
                std::vector<VkExtensionProperties> exts(ext_count);
                if (enum_ext(devices[i], nullptr, &ext_count, exts.data()) == VK_SUCCESS) {
                    for (const auto& ext : exts) {
                        if (std::strcmp(ext.extensionName,
                                        VK_KHR_BUFFER_DEVICE_ADDRESS_EXTENSION_NAME) == 0) {
                            has_bda = true;
                        } else if (std::strcmp(
                                       ext.extensionName,
                                       "VK_ANDROID_external_memory_android_hardware_buffer") ==
                                   0) {
                            has_ahb = true;
                        } else if (std::strcmp(ext.extensionName,
                                               "VK_EXT_external_memory_dma_buf") == 0) {
                            has_dma_buf = true;
                        } else if (std::strcmp(ext.extensionName,
                                               "VK_KHR_external_memory_fd") == 0) {
                            has_external_fd = true;
                        }
                    }
                }
            }
        }
        fprintf(stderr,
                "[softisp-vulkan] %s device %u: %s api=%u.%u.%u vendor=0x%04x device=0x%04x "
                "driver=%u bda=%s ahb=%s dma_buf=%s external_fd=%s\n",
                label, i, props.deviceName, VK_VERSION_MAJOR(props.apiVersion),
                VK_VERSION_MINOR(props.apiVersion), VK_VERSION_PATCH(props.apiVersion),
                props.vendorID, props.deviceID, props.driverVersion, has_bda ? "yes" : "no",
                has_ahb ? "yes" : "no", has_dma_buf ? "yes" : "no",
                has_external_fd ? "yes" : "no");
    }
}

// Commit a backend only after it proves it can produce a physical device:
// a loader that starts but sees no ICD would strand every later call with
// no way to fall back mid-run.
static bool backend_yields_device(PFN_vkGetInstanceProcAddr gipa, const char* label) {
    VkApplicationInfo app = {VK_STRUCTURE_TYPE_APPLICATION_INFO};
    app.pApplicationName = "softisp-backend-probe";
    app.apiVersion = VK_API_VERSION_1_0;
    VkInstanceCreateInfo info = {VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};
    info.pApplicationInfo = &app;
    auto create = reinterpret_cast<PFN_vkCreateInstance>(gipa(VK_NULL_HANDLE, "vkCreateInstance"));
    if (create == nullptr) {
        fprintf(stderr, "[softisp-vulkan] %s probe: no vkCreateInstance\n", label);
        return false;
    }
    VkInstance instance = VK_NULL_HANDLE;
    VkResult result = create(&info, nullptr, &instance);
    if (result != VK_SUCCESS || instance == VK_NULL_HANDLE) {
        fprintf(stderr, "[softisp-vulkan] %s probe: vkCreateInstance -> %d\n", label, result);
        return false;
    }
    uint32_t count = 0;
    auto enumerate = reinterpret_cast<PFN_vkEnumeratePhysicalDevices>(
        gipa(instance, "vkEnumeratePhysicalDevices"));
    bool ok =
        enumerate != nullptr && enumerate(instance, &count, nullptr) == VK_SUCCESS && count > 0;
    if (ok) report_physical_devices(gipa, instance, label);
    auto destroy = reinterpret_cast<PFN_vkDestroyInstance>(gipa(instance, "vkDestroyInstance"));
    if (destroy != nullptr) destroy(instance, nullptr);
    fprintf(stderr, "[softisp-vulkan] %s probe: physical devices=%u\n", label, count);
    return ok;
}

static bool probe_mesa_loader() {
    const char* ours = getenv("SOFTISP_VULKAN_ICD");
    const char* files = getenv("VK_DRIVER_FILES");
    if (files == nullptr || files[0] == '\0') files = getenv("VK_ICD_FILENAMES");
    std::string icds;
    bool set_env = false;
    if (ours != nullptr && ours[0] != '\0') {
        icds = ours;
        set_env = true;
    } else if (files != nullptr && files[0] != '\0') {
        icds = files;
    } else {
        icds = scan_mesa_icd_dir();
        if (icds.empty()) {
            fprintf(stderr, "[softisp-vulkan] mesa tier: no ICD json found\n");
            return false;
        }
        set_env = true;
    }
    if (set_env) {
        setenv("VK_DRIVER_FILES", icds.c_str(), 1);
        setenv("VK_ICD_FILENAMES", icds.c_str(), 1);
    }

    const char* prefix = getenv("PREFIX");
    std::string prefixed_soname;
    std::string prefixed_plain;
    if (prefix != nullptr && prefix[0] != '\0') {
        prefixed_soname = std::string(prefix) + "/lib/libvulkan.so.1";
        prefixed_plain = std::string(prefix) + "/lib/libvulkan.so";
    }
    const char* override_loader = getenv("SOFTISP_VULKAN_LOADER");
    struct MesaLoader {
        const char* path;
        const char* label;
    };
    MesaLoader candidates[4];
    int count = 0;
    if (override_loader != nullptr && override_loader[0] != '\0') {
        candidates[count++] = {override_loader, "override loader"};
    }
    if (!prefixed_soname.empty()) candidates[count++] = {prefixed_soname.c_str(), "prefix loader"};
    if (!prefixed_plain.empty()) candidates[count++] = {prefixed_plain.c_str(), "prefix loader"};
    candidates[count++] = {"libvulkan.so.1", "loader by name"};

    for (int i = 0; i < count; ++i) {
        void* handle = dlopen(candidates[i].path, RTLD_NOW | RTLD_LOCAL);
        if (handle == nullptr) {
            fprintf(stderr, "[softisp-vulkan] mesa tier: dlopen %s failed: %s\n",
                    candidates[i].path, dlerror());
            continue;
        }
        auto gipa = reinterpret_cast<PFN_vkGetInstanceProcAddr>(
            dlsym(handle, "vkGetInstanceProcAddr"));
        if (gipa == nullptr) {
            fprintf(stderr, "[softisp-vulkan] mesa tier: %s has no vkGetInstanceProcAddr\n",
                    candidates[i].path);
            dlclose(handle);
            continue;
        }
        if (reinterpret_cast<void*>(gipa) == reinterpret_cast<void*>(&vkGetInstanceProcAddr)) {
            fprintf(stderr, "[softisp-vulkan] mesa tier: %s resolved back to this wrapper, skipping\n",
                    candidates[i].path);
            dlclose(handle);
            continue;
        }
        if (!backend_yields_device(gipa, "mesa")) {
            dlclose(handle);
            continue;
        }
        g_hal_handle = handle;
        g_hal_gipa = gipa;
        fprintf(stderr, "[softisp-vulkan] mesa tier ready: %s (ICDs=%s)\n", candidates[i].path,
                icds.c_str());
        return true;
    }
    if (set_env) {
        unsetenv("VK_DRIVER_FILES");
        unsetenv("VK_ICD_FILENAMES");
    }
    return false;
}

struct HalCandidate {
    const char* path;
    const char* label;
};

// Opt-in (SOFTISP_VULKAN_PROBE=1) capability report for the selected HAL.
// Kept off the default path so a probe instance cannot disturb startup.
static void probe_device_capabilities(PFN_vkGetInstanceProcAddr gipa, const char* label) {
    VkApplicationInfo app = {VK_STRUCTURE_TYPE_APPLICATION_INFO};
    app.pApplicationName = "softisp-capability-probe";
    app.apiVersion = VK_API_VERSION_1_0;
    VkInstanceCreateInfo info = {VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO};
    info.pApplicationInfo = &app;
    auto create = reinterpret_cast<PFN_vkCreateInstance>(gipa(VK_NULL_HANDLE, "vkCreateInstance"));
    if (create == nullptr) return;
    VkInstance instance = VK_NULL_HANDLE;
    if (create(&info, nullptr, &instance) != VK_SUCCESS || instance == VK_NULL_HANDLE) return;
    report_physical_devices(gipa, instance, label);
    auto destroy = reinterpret_cast<PFN_vkDestroyInstance>(gipa(instance, "vkDestroyInstance"));
    if (destroy != nullptr) destroy(instance, nullptr);
}

static bool probe_hal(const char* path, const char* label) {
    if (path == nullptr || path[0] == '\0') return false;
    void* handle = dlopen(path, RTLD_NOW | RTLD_LOCAL);
    if (handle == nullptr) {
        fprintf(stderr, "[softisp-vulkan] %s probe: dlopen %s failed: %s\n", label, path,
                dlerror());
        return false;
    }

    auto* module = reinterpret_cast<uint64_t*>(dlsym(handle, "HMI"));
    if (module == nullptr) {
        fprintf(stderr, "[softisp-vulkan] %s probe: %s has no HMI\n", label, path);
        dlclose(handle);
        return false;
    }
    auto* methods = reinterpret_cast<uint64_t*>(module[4]);
    if (methods == nullptr) {
        fprintf(stderr, "[softisp-vulkan] %s probe: %s has no HAL methods\n", label, path);
        dlclose(handle);
        return false;
    }
    auto open_fn = reinterpret_cast<int (*)(uint64_t*, const char*, uint64_t**)>(methods[0]);
    if (open_fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] %s probe: %s has no HAL open method\n", label, path);
        dlclose(handle);
        return false;
    }

    uint64_t* device = nullptr;
    const char* chosen_id = nullptr;
    const char* device_id = getenv("SOFTISP_HWVULKAN_DEVICE_ID");
    if (device_id != nullptr && device_id[0] != '\0') {
        if (open_fn(module, device_id, &device) == 0 && device != nullptr) {
            chosen_id = device_id;
        }
    } else {
        const char* ids[] = {"vulkan", "vk0", nullptr};
        for (int i = 0; ids[i] != nullptr; ++i) {
            device = nullptr;
            if (open_fn(module, ids[i], &device) == 0 && device != nullptr) {
                chosen_id = ids[i];
                break;
            }
        }
    }
    if (device == nullptr || chosen_id == nullptr) {
        fprintf(stderr, "[softisp-vulkan] %s probe: HAL open failed for %s\n", label, path);
        dlclose(handle);
        return false;
    }

    auto gipa = reinterpret_cast<PFN_vkGetInstanceProcAddr>(device[17]);
    if (gipa == nullptr) {
        fprintf(stderr, "[softisp-vulkan] %s probe: %s has no vkGetInstanceProcAddr\n", label,
                path);
        dlclose(handle);
        return false;
    }
    if (getenv("SOFTISP_VULKAN_PROBE") != nullptr) probe_device_capabilities(gipa, label);
    g_hal_handle = handle;
    g_hal_gipa = gipa;
    fprintf(stderr, "[softisp-vulkan] HAL ready: %s (%s) id=%s\n", path, label, chosen_id);
    return true;
}

static bool probe_candidates(const HalCandidate* candidates) {
    for (const HalCandidate* candidate = candidates; candidate->path != nullptr; ++candidate) {
        if (probe_hal(candidate->path, candidate->label)) return true;
    }
    return false;
}

static void init_backend() {
    if (g_hal_gipa != nullptr || g_fallback_gipa != nullptr) return;
    bool force_system = false;
    PlatformFamily family = detect_platform(&force_system);
    if (force_system) {
        init_fallback_loader();
        return;
    }

    const char* override = getenv("SOFTISP_VULKAN_DRIVER");
    if (override != nullptr && override[0] != '\0' && probe_hal(override, "override")) return;

    // Tier 1: Mesa hwvulkan; tier 2 below is the builtin hwvulkan vendor
    // driver (HMI HAL modules), tier 3 the framework loader.
    if (probe_mesa_loader()) return;

#if SOFTISP_VULKAN_VARIANT != SOFTISP_VARIANT_AUTO
#if SOFTISP_VULKAN_VARIANT == SOFTISP_VARIANT_TURNIP
    static const HalCandidate kPreferred[] = {
        {"libsoftisp_vulkan_turnip.so", "Mesa Turnip (variant)"},
        {"/vendor/lib64/hw/vulkan.turnip.so", "vendor Turnip (variant)"},
        {nullptr, nullptr},
    };
#elif SOFTISP_VULKAN_VARIANT == SOFTISP_VARIANT_FREEDRENO
    static const HalCandidate kPreferred[] = {
        {"libsoftisp_vulkan_freedreno.so", "Mesa Freedreno (variant)"},
        {"/vendor/lib64/hw/vulkan.freedreno.so", "vendor Freedreno (variant)"},
        {nullptr, nullptr},
    };
#elif SOFTISP_VULKAN_VARIANT == SOFTISP_VARIANT_PANVK
    static const HalCandidate kPreferred[] = {
        {"libsoftisp_vulkan_panvk.so", "Mesa Panvk (variant)"},
        {"/vendor/lib64/hw/vulkan.panvk.so", "vendor Panvk (variant)"},
        {nullptr, nullptr},
    };
#elif SOFTISP_VULKAN_VARIANT == SOFTISP_VARIANT_PANFORK
    static const HalCandidate kPreferred[] = {
        {"libsoftisp_vulkan_panfork.so", "Mesa Panfork (variant)"},
        {"/vendor/lib64/hw/vulkan.panfork.so", "vendor Panfork (variant)"},
        {nullptr, nullptr},
    };
#elif SOFTISP_VULKAN_VARIANT == SOFTISP_VARIANT_MALI
    static const HalCandidate kPreferred[] = {
        {"libsoftisp_vulkan_mali.so", "Mesa Mali (variant)"},
        {"/vendor/lib64/hw/vulkan.mali.so", "vendor Mali (variant)"},
        {nullptr, nullptr},
    };
#else
    static const HalCandidate kPreferred[] = {
        {"libsoftisp_vulkan_turnip.so", "Mesa Turnip (variant)"},
        {"libsoftisp_vulkan_freedreno.so", "Mesa Freedreno (variant)"},
        {"libsoftisp_vulkan_adreno.so", "built-in Adreno (app-private, variant)"},
        {"/vendor/lib64/hw/vulkan.turnip.so", "vendor Turnip (variant)"},
        {"/vendor/lib64/hw/vulkan.freedreno.so", "vendor Freedreno (variant)"},
        {"/vendor/lib64/hw/vulkan.adreno.so", "built-in Adreno (system, variant)"},
        {nullptr, nullptr},
    };
#endif
    if (probe_candidates(kPreferred)) return;
#endif

    static const HalCandidate kAppAdreno[] = {
        {"libsoftisp_vulkan_turnip.so", "Mesa Turnip"},
        {"libsoftisp_vulkan_freedreno.so", "Mesa Freedreno"},
        {"libsoftisp_vulkan_adreno.so", "built-in Adreno (app-private)"},
        {nullptr, nullptr},
    };
    static const HalCandidate kVendorAdreno[] = {
        {"/vendor/lib64/hw/vulkan.turnip.so", "vendor Turnip"},
        {"/vendor/lib64/hw/vulkan.freedreno.so", "vendor Freedreno"},
        {"/vendor/lib64/hw/vulkan.adreno.so", "built-in Adreno (system)"},
        {nullptr, nullptr},
    };
    static const HalCandidate kAppMali[] = {
        {"libsoftisp_vulkan_panvk.so", "Mesa Panvk"},
        {"libsoftisp_vulkan_panfork.so", "Mesa Panfork"},
        {"libsoftisp_vulkan_mali.so", "Mesa Mali"},
        {nullptr, nullptr},
    };
    static const HalCandidate kVendorMali[] = {
        {"/vendor/lib64/hw/vulkan.panvk.so", "vendor Panvk"},
        {"/vendor/lib64/hw/vulkan.panfork.so", "vendor Panfork"},
        {"/vendor/lib64/hw/vulkan.mali.so", "vendor Mali"},
        {nullptr, nullptr},
    };
    static const HalCandidate kAppAny[] = {
        {"libsoftisp_vulkan_turnip.so", "Mesa Turnip"},
        {"libsoftisp_vulkan_freedreno.so", "Mesa Freedreno"},
        {"libsoftisp_vulkan_panvk.so", "Mesa Panvk"},
        {"libsoftisp_vulkan_panfork.so", "Mesa Panfork"},
        {"libsoftisp_vulkan_mali.so", "Mesa Mali"},
        {"libsoftisp_vulkan_adreno.so", "built-in Adreno (app-private)"},
        {nullptr, nullptr},
    };
    static const HalCandidate kVendorAny[] = {
        {"/vendor/lib64/hw/vulkan.turnip.so", "vendor Turnip"},
        {"/vendor/lib64/hw/vulkan.freedreno.so", "vendor Freedreno"},
        {"/vendor/lib64/hw/vulkan.panvk.so", "vendor Panvk"},
        {"/vendor/lib64/hw/vulkan.panfork.so", "vendor Panfork"},
        {"/vendor/lib64/hw/vulkan.mali.so", "vendor Mali"},
        {"/vendor/lib64/hw/vulkan.adreno.so", "built-in Adreno (system)"},
        {nullptr, nullptr},
    };

    switch (family) {
        case PlatformFamily::Adreno:
            if (probe_candidates(kAppAdreno)) return;
            if (probe_candidates(kVendorAdreno)) return;
            break;
        case PlatformFamily::Mali:
            if (probe_candidates(kAppMali)) return;
            if (probe_candidates(kVendorMali)) return;
            break;
        case PlatformFamily::Unknown:
            if (probe_candidates(kAppAny)) return;
            if (probe_candidates(kVendorAny)) return;
            break;
    }
    init_fallback_loader();
}

__attribute__((constructor)) static void init_early() { init_backend(); }

static PFN_vkGetInstanceProcAddr backend_gipa() {
    return g_hal_gipa != nullptr ? g_hal_gipa : g_fallback_gipa;
}

static bool loader_debug() {
    static int enabled = -1;
    if (enabled < 0) {
        const char* value = getenv("SOFTISP_VULKAN_DEBUG");
        enabled = (value != nullptr && value[0] != '\0' && value[0] != '0') ? 1 : 0;
    }
    return enabled == 1;
}

static void register_instance(VkInstance instance) {
    if (instance == VK_NULL_HANDLE) return;
    std::lock_guard<std::mutex> guard(g_registry_lock);
    for (int i = 0; i < g_instance_count; ++i) {
        if (g_instances[i] == instance) {
            g_instance = instance;
            return;
        }
    }
    if (g_instance_count < 16) g_instances[g_instance_count++] = instance;
    g_instance = instance;
}

static void unregister_instance(VkInstance instance) {
    std::lock_guard<std::mutex> guard(g_registry_lock);
    for (int i = 0; i < g_instance_count; ++i) {
        if (g_instances[i] == instance) {
            g_instances[i] = g_instances[--g_instance_count];
            break;
        }
    }
    if (g_instance == instance) {
        g_instance = g_instance_count > 0 ? g_instances[g_instance_count - 1] : VK_NULL_HANDLE;
    }
}

static void register_device(VkDevice device) {
    if (device == VK_NULL_HANDLE) return;
    std::lock_guard<std::mutex> guard(g_registry_lock);
    for (int i = 0; i < g_device_count; ++i) {
        if (g_devices[i] == device) {
            g_device = device;
            return;
        }
    }
    if (g_device_count < 16) g_devices[g_device_count++] = device;
    g_device = device;
}

static void unregister_device(VkDevice device) {
    std::lock_guard<std::mutex> guard(g_registry_lock);
    for (int i = 0; i < g_device_count; ++i) {
        if (g_devices[i] == device) {
            g_devices[i] = g_devices[--g_device_count];
            break;
        }
    }
    if (g_device == device) {
        g_device = g_device_count > 0 ? g_devices[g_device_count - 1] : VK_NULL_HANDLE;
    }
}

static VkDevice any_device() {
    std::lock_guard<std::mutex> guard(g_registry_lock);
    if (g_device_count > 0) return g_devices[g_device_count - 1];
    return g_device;
}

static bool is_global_vulkan_name(const char* name) {
    return std::strcmp(name, "vkCreateInstance") == 0 ||
           std::strcmp(name, "vkEnumerateInstanceExtensionProperties") == 0 ||
           std::strcmp(name, "vkEnumerateInstanceLayerProperties") == 0 ||
           std::strcmp(name, "vkEnumerateInstanceVersion") == 0 ||
           std::strcmp(name, "vkGetInstanceProcAddr") == 0;
}

static bool trace_enabled() {
    static const bool enabled = getenv("SOFTISP_VK_TRACE") != nullptr;
    return enabled;
}

static void ensure_gdpa() {
    if (g_gdpa != nullptr || g_instance == VK_NULL_HANDLE) return;
    auto backend = backend_gipa();
    if (backend == nullptr) return;
    g_gdpa = reinterpret_cast<PFN_vkGetDeviceProcAddr>(backend(g_instance, "vkGetDeviceProcAddr"));
    if (loader_debug()) {
        fprintf(stderr, "[softisp-vulkan] gdpa resolved=%p instance=%p\n", (void*)g_gdpa,
                (void*)g_instance);
    }
}

static PFN_vkVoidFunction resolve_instance(VkInstance instance, const char* name) {
    auto backend = backend_gipa();
    if (backend == nullptr) return nullptr;
    // Global commands are the only lookups valid before any instance exists, so
    // they must never adopt the wrapper's first argument: `vkCreateInstance`
    // passes `pCreateInfo`, the caller's first argument, and a HAL GIPA that
    // dispatches through a bogus handle segfaults before the instance is
    // ever created.
    if (is_global_vulkan_name(name)) {
        auto fn = backend(VK_NULL_HANDLE, name);
        if (!fn) fprintf(stderr, "[softisp-vulkan] unresolved %s\n", name);
        if (trace_enabled()) {
            fprintf(stderr, "[softisp-vulkan] resolve %s -> %p\n", name, reinterpret_cast<void*>(fn));
        }
        return fn;
    }
    // MNN resolves its Vulkan imports through the platform loader first and
    // can reach our wrappers without ever calling vkCreateInstance. In that
    // case g_instance is still null and every non-global lookup would return
    // a null function pointer. Every wrapper passes the live handle it was
    // called with, so adopt it once and use it for GIPA lookups.
    if (g_instance == VK_NULL_HANDLE && instance != VK_NULL_HANDLE) {
        g_instance = instance;
        fprintf(stderr, "[softisp-vulkan] adopted instance via %s\n", name);
    }
    if (g_instance == VK_NULL_HANDLE) return nullptr;
    auto fn = backend(g_instance, name);
    // A probe instance may already have been destroyed; most drivers still
    // return command trampolines from GIPA called with a null instance.
    if (!fn) fn = backend(VK_NULL_HANDLE, name);
    if (!fn) fprintf(stderr, "[softisp-vulkan] unresolved %s\n", name);
    if (trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] resolve %s -> %p\n", name, reinterpret_cast<void*>(fn));
    }
    return fn;
}

static PFN_vkVoidFunction resolve_device(VkDevice device, const char* name) {
    VkDevice dev = device != VK_NULL_HANDLE ? device : any_device();
    if (g_gdpa == nullptr) ensure_gdpa();
    if (g_gdpa != nullptr && dev != VK_NULL_HANDLE) {
        auto fn = g_gdpa(dev, name);
        // A device whose apiVersion predates a promoted command's core
        // version gets a null GDPA answer for the core name even when the
        // promoting extension is enabled (Adreno reports 1.1 here;
        // vkGetBufferDeviceAddress is 1.2 core). The loader dispatches the
        // KHR alias correctly, while the instance-GIPA fallback below hands
        // back a core-name trampoline whose device dispatch slot was never
        // populated — calling it branches to 0x0. Only GDPA can validate
        // the alias, so a disabled extension still resolves to null.
        if (fn == nullptr && std::strstr(name, "KHR") == nullptr) {
            std::string alias(name);
            alias += "KHR";
            fn = g_gdpa(dev, alias.c_str());
            if (fn != nullptr && trace_enabled()) {
                fprintf(stderr, "[softisp-vulkan] resolve %s via %s (gdpa)\n", name,
                        alias.c_str());
            }
        }
        if (fn) {
            if (trace_enabled()) {
                fprintf(stderr, "[softisp-vulkan] resolve %s -> %p (gdpa)\n", name,
                        reinterpret_cast<void*>(fn));
            }
            return fn;
        }
        // Some drivers return core commands only via instance GIPA. Fall back to
        // instance dispatch when a real instance exists (never VK_NULL_HANDLE).
        if (g_instance != VK_NULL_HANDLE) {
            auto backend = backend_gipa();
            if (backend != nullptr) {
                fn = backend(g_instance, name);
                if (fn) return fn;
            }
        }
        if (loader_debug()) {
            fprintf(stderr,
                    "[softisp-vulkan] unresolved %s dev=%p gdpa=%p instance=%p backend=%p\n", name,
                    (void*)dev, (void*)g_gdpa, (void*)g_instance, (void*)backend_gipa());
        } else {
            fprintf(stderr, "[softisp-vulkan] unresolved %s\n", name);
        }
        return nullptr;
    }
    // No device alive yet; instance GIPA can still resolve physical-device
    // commands while an instance exists.
    if (g_instance != VK_NULL_HANDLE) {
        auto backend = backend_gipa();
        if (backend != nullptr) {
            auto fn = backend(g_instance, name);
            if (fn) return fn;
        }
    }
    if (loader_debug()) {
        fprintf(stderr,
                "[softisp-vulkan] unresolved %s dev=%p gdpa=%p instance=%p backend=%p (no-device)\n",
                name, (void*)dev, (void*)g_gdpa, (void*)g_instance, (void*)backend_gipa());
    } else {
        fprintf(stderr, "[softisp-vulkan] unresolved %s\n", name);
    }
    return nullptr;
}

static PFN_vkVoidFunction resolve(VkInstance instance, const char* name) {
    return resolve_instance(instance, name);
}

extern "C" VKAPI_ATTR PFN_vkVoidFunction VKAPI_CALL vkGetInstanceProcAddr(VkInstance instance, const char* name);
extern "C" VKAPI_ATTR PFN_vkVoidFunction VKAPI_CALL vkGetDeviceProcAddr(VkDevice device, const char* name);

extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkAcquireDrmDisplayEXT(VkPhysicalDevice                            physicalDevice, int32_t                                     drmFd, VkDisplayKHR                                display) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, int32_t                                     drmFd, VkDisplayKHR                                display);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkAcquireDrmDisplayEXT"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkAcquireDrmDisplayEXT"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkAcquireDrmDisplayEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, drmFd, display);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkAcquireDrmDisplayEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkAcquireNextImage2KHR(VkDevice                                    device, const VkAcquireNextImageInfoKHR*            pAcquireInfo, uint32_t*                                   pImageIndex) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkAcquireNextImageInfoKHR*            pAcquireInfo, uint32_t*                                   pImageIndex);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkAcquireNextImage2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkAcquireNextImage2KHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pAcquireInfo, pImageIndex);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkAcquireNextImage2KHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkAcquireNextImageKHR(VkDevice                                    device, VkSwapchainKHR                              swapchain, uint64_t                                    timeout, VkSemaphore                                 semaphore, VkFence                                     fence, uint32_t*                                   pImageIndex) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkSwapchainKHR                              swapchain, uint64_t                                    timeout, VkSemaphore                                 semaphore, VkFence                                     fence, uint32_t*                                   pImageIndex);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkAcquireNextImageKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkAcquireNextImageKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, swapchain, timeout, semaphore, fence, pImageIndex);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkAcquireNextImageKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkAcquirePerformanceConfigurationINTEL(VkDevice                                    device, const VkPerformanceConfigurationAcquireInfoINTEL* pAcquireInfo, VkPerformanceConfigurationINTEL*            pConfiguration) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkPerformanceConfigurationAcquireInfoINTEL* pAcquireInfo, VkPerformanceConfigurationINTEL*            pConfiguration);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkAcquirePerformanceConfigurationINTEL"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkAcquirePerformanceConfigurationINTEL\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pAcquireInfo, pConfiguration);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkAcquirePerformanceConfigurationINTEL -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkAcquireProfilingLockKHR(VkDevice                                    device, const VkAcquireProfilingLockInfoKHR*        pInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkAcquireProfilingLockInfoKHR*        pInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkAcquireProfilingLockKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkAcquireProfilingLockKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkAcquireProfilingLockKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkAllocateCommandBuffers(VkDevice                                    device, const VkCommandBufferAllocateInfo*          pAllocateInfo, VkCommandBuffer*                            pCommandBuffers) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkCommandBufferAllocateInfo*          pAllocateInfo, VkCommandBuffer*                            pCommandBuffers);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkAllocateCommandBuffers"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkAllocateCommandBuffers\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pAllocateInfo, pCommandBuffers);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkAllocateCommandBuffers -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkAllocateDescriptorSets(VkDevice                                    device, const VkDescriptorSetAllocateInfo*          pAllocateInfo, VkDescriptorSet*                            pDescriptorSets) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkDescriptorSetAllocateInfo*          pAllocateInfo, VkDescriptorSet*                            pDescriptorSets);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkAllocateDescriptorSets"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkAllocateDescriptorSets\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pAllocateInfo, pDescriptorSets);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkAllocateDescriptorSets -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkAllocateMemory(VkDevice                                    device, const VkMemoryAllocateInfo*                 pAllocateInfo, const VkAllocationCallbacks*                pAllocator, VkDeviceMemory*                             pMemory) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkMemoryAllocateInfo*                 pAllocateInfo, const VkAllocationCallbacks*                pAllocator, VkDeviceMemory*                             pMemory);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkAllocateMemory"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkAllocateMemory\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pAllocateInfo, pAllocator, pMemory);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkAllocateMemory -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkBeginCommandBuffer(VkCommandBuffer                             commandBuffer, const VkCommandBufferBeginInfo*             pBeginInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkCommandBufferBeginInfo*             pBeginInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkBeginCommandBuffer"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkBeginCommandBuffer\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(commandBuffer, pBeginInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkBeginCommandBuffer -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkBindAccelerationStructureMemoryNV(VkDevice                                    device, uint32_t                                    bindInfoCount, const VkBindAccelerationStructureMemoryInfoNV* pBindInfos) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, uint32_t                                    bindInfoCount, const VkBindAccelerationStructureMemoryInfoNV* pBindInfos);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkBindAccelerationStructureMemoryNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkBindAccelerationStructureMemoryNV\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, bindInfoCount, pBindInfos);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkBindAccelerationStructureMemoryNV -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkBindBufferMemory(VkDevice                                    device, VkBuffer                                    buffer, VkDeviceMemory                              memory, VkDeviceSize                                memoryOffset) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkBuffer                                    buffer, VkDeviceMemory                              memory, VkDeviceSize                                memoryOffset);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkBindBufferMemory"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkBindBufferMemory\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, buffer, memory, memoryOffset);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkBindBufferMemory -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkBindBufferMemory2(VkDevice                                    device, uint32_t                                    bindInfoCount, const VkBindBufferMemoryInfo*               pBindInfos) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, uint32_t                                    bindInfoCount, const VkBindBufferMemoryInfo*               pBindInfos);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkBindBufferMemory2"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkBindBufferMemory2\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, bindInfoCount, pBindInfos);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkBindBufferMemory2 -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkBindBufferMemory2KHR(VkDevice                                    device, uint32_t                                    bindInfoCount, const VkBindBufferMemoryInfo*               pBindInfos) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, uint32_t                                    bindInfoCount, const VkBindBufferMemoryInfo*               pBindInfos);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkBindBufferMemory2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkBindBufferMemory2KHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, bindInfoCount, pBindInfos);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkBindBufferMemory2KHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkBindImageMemory(VkDevice                                    device, VkImage                                     image, VkDeviceMemory                              memory, VkDeviceSize                                memoryOffset) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkImage                                     image, VkDeviceMemory                              memory, VkDeviceSize                                memoryOffset);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkBindImageMemory"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkBindImageMemory\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, image, memory, memoryOffset);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkBindImageMemory -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkBindImageMemory2(VkDevice                                    device, uint32_t                                    bindInfoCount, const VkBindImageMemoryInfo*                pBindInfos) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, uint32_t                                    bindInfoCount, const VkBindImageMemoryInfo*                pBindInfos);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkBindImageMemory2"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkBindImageMemory2\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, bindInfoCount, pBindInfos);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkBindImageMemory2 -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkBindImageMemory2KHR(VkDevice                                    device, uint32_t                                    bindInfoCount, const VkBindImageMemoryInfo*                pBindInfos) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, uint32_t                                    bindInfoCount, const VkBindImageMemoryInfo*                pBindInfos);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkBindImageMemory2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkBindImageMemory2KHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, bindInfoCount, pBindInfos);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkBindImageMemory2KHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkBindOpticalFlowSessionImageNV(VkDevice                                    device, VkOpticalFlowSessionNV                      session, VkOpticalFlowSessionBindingPointNV          bindingPoint, VkImageView                                 view, VkImageLayout                               layout) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkOpticalFlowSessionNV                      session, VkOpticalFlowSessionBindingPointNV          bindingPoint, VkImageView                                 view, VkImageLayout                               layout);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkBindOpticalFlowSessionImageNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkBindOpticalFlowSessionImageNV\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, session, bindingPoint, view, layout);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkBindOpticalFlowSessionImageNV -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkBindVideoSessionMemoryKHR(VkDevice                                    device, VkVideoSessionKHR                           videoSession, uint32_t                                    bindSessionMemoryInfoCount, const VkBindVideoSessionMemoryInfoKHR*      pBindSessionMemoryInfos) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkVideoSessionKHR                           videoSession, uint32_t                                    bindSessionMemoryInfoCount, const VkBindVideoSessionMemoryInfoKHR*      pBindSessionMemoryInfos);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkBindVideoSessionMemoryKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkBindVideoSessionMemoryKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, videoSession, bindSessionMemoryInfoCount, pBindSessionMemoryInfos);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkBindVideoSessionMemoryKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkBuildAccelerationStructuresKHR(VkDevice                                    device, VkDeferredOperationKHR                      deferredOperation, uint32_t                                    infoCount, const VkAccelerationStructureBuildGeometryInfoKHR* pInfos, const VkAccelerationStructureBuildRangeInfoKHR* const* ppBuildRangeInfos) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkDeferredOperationKHR                      deferredOperation, uint32_t                                    infoCount, const VkAccelerationStructureBuildGeometryInfoKHR* pInfos, const VkAccelerationStructureBuildRangeInfoKHR* const* ppBuildRangeInfos);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkBuildAccelerationStructuresKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkBuildAccelerationStructuresKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, deferredOperation, infoCount, pInfos, ppBuildRangeInfos);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkBuildAccelerationStructuresKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkBuildMicromapsEXT(VkDevice                                    device, VkDeferredOperationKHR                      deferredOperation, uint32_t                                    infoCount, const VkMicromapBuildInfoEXT*               pInfos) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkDeferredOperationKHR                      deferredOperation, uint32_t                                    infoCount, const VkMicromapBuildInfoEXT*               pInfos);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkBuildMicromapsEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkBuildMicromapsEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, deferredOperation, infoCount, pInfos);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkBuildMicromapsEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBeginConditionalRenderingEXT(VkCommandBuffer                             commandBuffer, const VkConditionalRenderingBeginInfoEXT*   pConditionalRenderingBegin) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkConditionalRenderingBeginInfoEXT*   pConditionalRenderingBegin);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBeginConditionalRenderingEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBeginConditionalRenderingEXT\n");
        return;
    }
    return fn(commandBuffer, pConditionalRenderingBegin);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBeginDebugUtilsLabelEXT(VkCommandBuffer                             commandBuffer, const VkDebugUtilsLabelEXT*                 pLabelInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkDebugUtilsLabelEXT*                 pLabelInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBeginDebugUtilsLabelEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBeginDebugUtilsLabelEXT\n");
        return;
    }
    return fn(commandBuffer, pLabelInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBeginQuery(VkCommandBuffer                             commandBuffer, VkQueryPool                                 queryPool, uint32_t                                    query, VkQueryControlFlags                         flags) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkQueryPool                                 queryPool, uint32_t                                    query, VkQueryControlFlags                         flags);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBeginQuery"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBeginQuery\n");
        return;
    }
    return fn(commandBuffer, queryPool, query, flags);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBeginQueryIndexedEXT(VkCommandBuffer                             commandBuffer, VkQueryPool                                 queryPool, uint32_t                                    query, VkQueryControlFlags                         flags, uint32_t                                    index) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkQueryPool                                 queryPool, uint32_t                                    query, VkQueryControlFlags                         flags, uint32_t                                    index);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBeginQueryIndexedEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBeginQueryIndexedEXT\n");
        return;
    }
    return fn(commandBuffer, queryPool, query, flags, index);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBeginRenderPass(VkCommandBuffer                             commandBuffer, const VkRenderPassBeginInfo*                pRenderPassBegin, VkSubpassContents                           contents) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkRenderPassBeginInfo*                pRenderPassBegin, VkSubpassContents                           contents);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBeginRenderPass"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBeginRenderPass\n");
        return;
    }
    return fn(commandBuffer, pRenderPassBegin, contents);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBeginRenderPass2(VkCommandBuffer                             commandBuffer, const VkRenderPassBeginInfo*                pRenderPassBegin, const VkSubpassBeginInfo*                   pSubpassBeginInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkRenderPassBeginInfo*                pRenderPassBegin, const VkSubpassBeginInfo*                   pSubpassBeginInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBeginRenderPass2"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBeginRenderPass2\n");
        return;
    }
    return fn(commandBuffer, pRenderPassBegin, pSubpassBeginInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBeginRenderPass2KHR(VkCommandBuffer                             commandBuffer, const VkRenderPassBeginInfo*                pRenderPassBegin, const VkSubpassBeginInfo*                   pSubpassBeginInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkRenderPassBeginInfo*                pRenderPassBegin, const VkSubpassBeginInfo*                   pSubpassBeginInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBeginRenderPass2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBeginRenderPass2KHR\n");
        return;
    }
    return fn(commandBuffer, pRenderPassBegin, pSubpassBeginInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBeginRendering(VkCommandBuffer                             commandBuffer, const VkRenderingInfo*                      pRenderingInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkRenderingInfo*                      pRenderingInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBeginRendering"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBeginRendering\n");
        return;
    }
    return fn(commandBuffer, pRenderingInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBeginRenderingKHR(VkCommandBuffer                             commandBuffer, const VkRenderingInfo*                      pRenderingInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkRenderingInfo*                      pRenderingInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBeginRenderingKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBeginRenderingKHR\n");
        return;
    }
    return fn(commandBuffer, pRenderingInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBeginTransformFeedbackEXT(VkCommandBuffer                             commandBuffer, uint32_t                                    firstCounterBuffer, uint32_t                                    counterBufferCount, const VkBuffer*                             pCounterBuffers, const VkDeviceSize*                         pCounterBufferOffsets) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    firstCounterBuffer, uint32_t                                    counterBufferCount, const VkBuffer*                             pCounterBuffers, const VkDeviceSize*                         pCounterBufferOffsets);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBeginTransformFeedbackEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBeginTransformFeedbackEXT\n");
        return;
    }
    return fn(commandBuffer, firstCounterBuffer, counterBufferCount, pCounterBuffers, pCounterBufferOffsets);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBeginVideoCodingKHR(VkCommandBuffer                             commandBuffer, const VkVideoBeginCodingInfoKHR*            pBeginInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkVideoBeginCodingInfoKHR*            pBeginInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBeginVideoCodingKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBeginVideoCodingKHR\n");
        return;
    }
    return fn(commandBuffer, pBeginInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBindDescriptorBufferEmbeddedSamplers2EXT(VkCommandBuffer                             commandBuffer, const VkBindDescriptorBufferEmbeddedSamplersInfoEXT* pBindDescriptorBufferEmbeddedSamplersInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkBindDescriptorBufferEmbeddedSamplersInfoEXT* pBindDescriptorBufferEmbeddedSamplersInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBindDescriptorBufferEmbeddedSamplers2EXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBindDescriptorBufferEmbeddedSamplers2EXT\n");
        return;
    }
    return fn(commandBuffer, pBindDescriptorBufferEmbeddedSamplersInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBindDescriptorBufferEmbeddedSamplersEXT(VkCommandBuffer                             commandBuffer, VkPipelineBindPoint                         pipelineBindPoint, VkPipelineLayout                            layout, uint32_t                                    set) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkPipelineBindPoint                         pipelineBindPoint, VkPipelineLayout                            layout, uint32_t                                    set);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBindDescriptorBufferEmbeddedSamplersEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBindDescriptorBufferEmbeddedSamplersEXT\n");
        return;
    }
    return fn(commandBuffer, pipelineBindPoint, layout, set);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBindDescriptorBuffersEXT(VkCommandBuffer                             commandBuffer, uint32_t                                    bufferCount, const VkDescriptorBufferBindingInfoEXT*     pBindingInfos) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    bufferCount, const VkDescriptorBufferBindingInfoEXT*     pBindingInfos);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBindDescriptorBuffersEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBindDescriptorBuffersEXT\n");
        return;
    }
    return fn(commandBuffer, bufferCount, pBindingInfos);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBindDescriptorSets(VkCommandBuffer                             commandBuffer, VkPipelineBindPoint                         pipelineBindPoint, VkPipelineLayout                            layout, uint32_t                                    firstSet, uint32_t                                    descriptorSetCount, const VkDescriptorSet*                      pDescriptorSets, uint32_t                                    dynamicOffsetCount, const uint32_t*                             pDynamicOffsets) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkPipelineBindPoint                         pipelineBindPoint, VkPipelineLayout                            layout, uint32_t                                    firstSet, uint32_t                                    descriptorSetCount, const VkDescriptorSet*                      pDescriptorSets, uint32_t                                    dynamicOffsetCount, const uint32_t*                             pDynamicOffsets);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBindDescriptorSets"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBindDescriptorSets\n");
        return;
    }
    return fn(commandBuffer, pipelineBindPoint, layout, firstSet, descriptorSetCount, pDescriptorSets, dynamicOffsetCount, pDynamicOffsets);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBindDescriptorSets2KHR(VkCommandBuffer                             commandBuffer, const VkBindDescriptorSetsInfoKHR*          pBindDescriptorSetsInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkBindDescriptorSetsInfoKHR*          pBindDescriptorSetsInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBindDescriptorSets2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBindDescriptorSets2KHR\n");
        return;
    }
    return fn(commandBuffer, pBindDescriptorSetsInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBindIndexBuffer(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, VkIndexType                                 indexType) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, VkIndexType                                 indexType);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBindIndexBuffer"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBindIndexBuffer\n");
        return;
    }
    return fn(commandBuffer, buffer, offset, indexType);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBindIndexBuffer2KHR(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, VkDeviceSize                                size, VkIndexType                                 indexType) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, VkDeviceSize                                size, VkIndexType                                 indexType);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBindIndexBuffer2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBindIndexBuffer2KHR\n");
        return;
    }
    return fn(commandBuffer, buffer, offset, size, indexType);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBindInvocationMaskHUAWEI(VkCommandBuffer                             commandBuffer, VkImageView                                 imageView, VkImageLayout                               imageLayout) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkImageView                                 imageView, VkImageLayout                               imageLayout);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBindInvocationMaskHUAWEI"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBindInvocationMaskHUAWEI\n");
        return;
    }
    return fn(commandBuffer, imageView, imageLayout);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBindPipeline(VkCommandBuffer                             commandBuffer, VkPipelineBindPoint                         pipelineBindPoint, VkPipeline                                  pipeline) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkPipelineBindPoint                         pipelineBindPoint, VkPipeline                                  pipeline);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBindPipeline"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBindPipeline\n");
        return;
    }
    return fn(commandBuffer, pipelineBindPoint, pipeline);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBindPipelineShaderGroupNV(VkCommandBuffer                             commandBuffer, VkPipelineBindPoint                         pipelineBindPoint, VkPipeline                                  pipeline, uint32_t                                    groupIndex) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkPipelineBindPoint                         pipelineBindPoint, VkPipeline                                  pipeline, uint32_t                                    groupIndex);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBindPipelineShaderGroupNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBindPipelineShaderGroupNV\n");
        return;
    }
    return fn(commandBuffer, pipelineBindPoint, pipeline, groupIndex);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBindShadersEXT(VkCommandBuffer                             commandBuffer, uint32_t                                    stageCount, const VkShaderStageFlagBits*                pStages, const VkShaderEXT*                          pShaders) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    stageCount, const VkShaderStageFlagBits*                pStages, const VkShaderEXT*                          pShaders);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBindShadersEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBindShadersEXT\n");
        return;
    }
    return fn(commandBuffer, stageCount, pStages, pShaders);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBindShadingRateImageNV(VkCommandBuffer                             commandBuffer, VkImageView                                 imageView, VkImageLayout                               imageLayout) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkImageView                                 imageView, VkImageLayout                               imageLayout);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBindShadingRateImageNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBindShadingRateImageNV\n");
        return;
    }
    return fn(commandBuffer, imageView, imageLayout);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBindTransformFeedbackBuffersEXT(VkCommandBuffer                             commandBuffer, uint32_t                                    firstBinding, uint32_t                                    bindingCount, const VkBuffer*                             pBuffers, const VkDeviceSize*                         pOffsets, const VkDeviceSize*                         pSizes) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    firstBinding, uint32_t                                    bindingCount, const VkBuffer*                             pBuffers, const VkDeviceSize*                         pOffsets, const VkDeviceSize*                         pSizes);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBindTransformFeedbackBuffersEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBindTransformFeedbackBuffersEXT\n");
        return;
    }
    return fn(commandBuffer, firstBinding, bindingCount, pBuffers, pOffsets, pSizes);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBindVertexBuffers(VkCommandBuffer                             commandBuffer, uint32_t                                    firstBinding, uint32_t                                    bindingCount, const VkBuffer*                             pBuffers, const VkDeviceSize*                         pOffsets) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    firstBinding, uint32_t                                    bindingCount, const VkBuffer*                             pBuffers, const VkDeviceSize*                         pOffsets);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBindVertexBuffers"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBindVertexBuffers\n");
        return;
    }
    return fn(commandBuffer, firstBinding, bindingCount, pBuffers, pOffsets);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBindVertexBuffers2(VkCommandBuffer                             commandBuffer, uint32_t                                    firstBinding, uint32_t                                    bindingCount, const VkBuffer*                             pBuffers, const VkDeviceSize*                         pOffsets, const VkDeviceSize*                         pSizes, const VkDeviceSize*                         pStrides) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    firstBinding, uint32_t                                    bindingCount, const VkBuffer*                             pBuffers, const VkDeviceSize*                         pOffsets, const VkDeviceSize*                         pSizes, const VkDeviceSize*                         pStrides);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBindVertexBuffers2"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBindVertexBuffers2\n");
        return;
    }
    return fn(commandBuffer, firstBinding, bindingCount, pBuffers, pOffsets, pSizes, pStrides);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBindVertexBuffers2EXT(VkCommandBuffer                             commandBuffer, uint32_t                                    firstBinding, uint32_t                                    bindingCount, const VkBuffer*                             pBuffers, const VkDeviceSize*                         pOffsets, const VkDeviceSize*                         pSizes, const VkDeviceSize*                         pStrides) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    firstBinding, uint32_t                                    bindingCount, const VkBuffer*                             pBuffers, const VkDeviceSize*                         pOffsets, const VkDeviceSize*                         pSizes, const VkDeviceSize*                         pStrides);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBindVertexBuffers2EXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBindVertexBuffers2EXT\n");
        return;
    }
    return fn(commandBuffer, firstBinding, bindingCount, pBuffers, pOffsets, pSizes, pStrides);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBlitImage(VkCommandBuffer                             commandBuffer, VkImage                                     srcImage, VkImageLayout                               srcImageLayout, VkImage                                     dstImage, VkImageLayout                               dstImageLayout, uint32_t                                    regionCount, const VkImageBlit*                          pRegions, VkFilter                                    filter) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkImage                                     srcImage, VkImageLayout                               srcImageLayout, VkImage                                     dstImage, VkImageLayout                               dstImageLayout, uint32_t                                    regionCount, const VkImageBlit*                          pRegions, VkFilter                                    filter);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBlitImage"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBlitImage\n");
        return;
    }
    return fn(commandBuffer, srcImage, srcImageLayout, dstImage, dstImageLayout, regionCount, pRegions, filter);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBlitImage2(VkCommandBuffer                             commandBuffer, const VkBlitImageInfo2*                     pBlitImageInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkBlitImageInfo2*                     pBlitImageInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBlitImage2"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBlitImage2\n");
        return;
    }
    return fn(commandBuffer, pBlitImageInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBlitImage2KHR(VkCommandBuffer                             commandBuffer, const VkBlitImageInfo2*                     pBlitImageInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkBlitImageInfo2*                     pBlitImageInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBlitImage2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBlitImage2KHR\n");
        return;
    }
    return fn(commandBuffer, pBlitImageInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBuildAccelerationStructureNV(VkCommandBuffer                             commandBuffer, const VkAccelerationStructureInfoNV*        pInfo, VkBuffer                                    instanceData, VkDeviceSize                                instanceOffset, VkBool32                                    update, VkAccelerationStructureNV                   dst, VkAccelerationStructureNV                   src, VkBuffer                                    scratch, VkDeviceSize                                scratchOffset) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkAccelerationStructureInfoNV*        pInfo, VkBuffer                                    instanceData, VkDeviceSize                                instanceOffset, VkBool32                                    update, VkAccelerationStructureNV                   dst, VkAccelerationStructureNV                   src, VkBuffer                                    scratch, VkDeviceSize                                scratchOffset);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBuildAccelerationStructureNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBuildAccelerationStructureNV\n");
        return;
    }
    return fn(commandBuffer, pInfo, instanceData, instanceOffset, update, dst, src, scratch, scratchOffset);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBuildAccelerationStructuresIndirectKHR(VkCommandBuffer                             commandBuffer, uint32_t                                    infoCount, const VkAccelerationStructureBuildGeometryInfoKHR* pInfos, const VkDeviceAddress*                      pIndirectDeviceAddresses, const uint32_t*                             pIndirectStrides, const uint32_t* const*                      ppMaxPrimitiveCounts) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    infoCount, const VkAccelerationStructureBuildGeometryInfoKHR* pInfos, const VkDeviceAddress*                      pIndirectDeviceAddresses, const uint32_t*                             pIndirectStrides, const uint32_t* const*                      ppMaxPrimitiveCounts);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBuildAccelerationStructuresIndirectKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBuildAccelerationStructuresIndirectKHR\n");
        return;
    }
    return fn(commandBuffer, infoCount, pInfos, pIndirectDeviceAddresses, pIndirectStrides, ppMaxPrimitiveCounts);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBuildAccelerationStructuresKHR(VkCommandBuffer                             commandBuffer, uint32_t                                    infoCount, const VkAccelerationStructureBuildGeometryInfoKHR* pInfos, const VkAccelerationStructureBuildRangeInfoKHR* const* ppBuildRangeInfos) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    infoCount, const VkAccelerationStructureBuildGeometryInfoKHR* pInfos, const VkAccelerationStructureBuildRangeInfoKHR* const* ppBuildRangeInfos);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBuildAccelerationStructuresKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBuildAccelerationStructuresKHR\n");
        return;
    }
    return fn(commandBuffer, infoCount, pInfos, ppBuildRangeInfos);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdBuildMicromapsEXT(VkCommandBuffer                             commandBuffer, uint32_t                                    infoCount, const VkMicromapBuildInfoEXT*               pInfos) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    infoCount, const VkMicromapBuildInfoEXT*               pInfos);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdBuildMicromapsEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdBuildMicromapsEXT\n");
        return;
    }
    return fn(commandBuffer, infoCount, pInfos);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdClearAttachments(VkCommandBuffer                             commandBuffer, uint32_t                                    attachmentCount, const VkClearAttachment*                    pAttachments, uint32_t                                    rectCount, const VkClearRect*                          pRects) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    attachmentCount, const VkClearAttachment*                    pAttachments, uint32_t                                    rectCount, const VkClearRect*                          pRects);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdClearAttachments"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdClearAttachments\n");
        return;
    }
    return fn(commandBuffer, attachmentCount, pAttachments, rectCount, pRects);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdClearColorImage(VkCommandBuffer                             commandBuffer, VkImage                                     image, VkImageLayout                               imageLayout, const VkClearColorValue*                    pColor, uint32_t                                    rangeCount, const VkImageSubresourceRange*              pRanges) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkImage                                     image, VkImageLayout                               imageLayout, const VkClearColorValue*                    pColor, uint32_t                                    rangeCount, const VkImageSubresourceRange*              pRanges);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdClearColorImage"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdClearColorImage\n");
        return;
    }
    return fn(commandBuffer, image, imageLayout, pColor, rangeCount, pRanges);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdClearDepthStencilImage(VkCommandBuffer                             commandBuffer, VkImage                                     image, VkImageLayout                               imageLayout, const VkClearDepthStencilValue*             pDepthStencil, uint32_t                                    rangeCount, const VkImageSubresourceRange*              pRanges) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkImage                                     image, VkImageLayout                               imageLayout, const VkClearDepthStencilValue*             pDepthStencil, uint32_t                                    rangeCount, const VkImageSubresourceRange*              pRanges);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdClearDepthStencilImage"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdClearDepthStencilImage\n");
        return;
    }
    return fn(commandBuffer, image, imageLayout, pDepthStencil, rangeCount, pRanges);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdControlVideoCodingKHR(VkCommandBuffer                             commandBuffer, const VkVideoCodingControlInfoKHR*          pCodingControlInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkVideoCodingControlInfoKHR*          pCodingControlInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdControlVideoCodingKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdControlVideoCodingKHR\n");
        return;
    }
    return fn(commandBuffer, pCodingControlInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdCopyAccelerationStructureKHR(VkCommandBuffer                             commandBuffer, const VkCopyAccelerationStructureInfoKHR*   pInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkCopyAccelerationStructureInfoKHR*   pInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdCopyAccelerationStructureKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdCopyAccelerationStructureKHR\n");
        return;
    }
    return fn(commandBuffer, pInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdCopyAccelerationStructureNV(VkCommandBuffer                             commandBuffer, VkAccelerationStructureNV                   dst, VkAccelerationStructureNV                   src, VkCopyAccelerationStructureModeKHR          mode) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkAccelerationStructureNV                   dst, VkAccelerationStructureNV                   src, VkCopyAccelerationStructureModeKHR          mode);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdCopyAccelerationStructureNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdCopyAccelerationStructureNV\n");
        return;
    }
    return fn(commandBuffer, dst, src, mode);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdCopyAccelerationStructureToMemoryKHR(VkCommandBuffer                             commandBuffer, const VkCopyAccelerationStructureToMemoryInfoKHR* pInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkCopyAccelerationStructureToMemoryInfoKHR* pInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdCopyAccelerationStructureToMemoryKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdCopyAccelerationStructureToMemoryKHR\n");
        return;
    }
    return fn(commandBuffer, pInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdCopyBuffer(VkCommandBuffer                             commandBuffer, VkBuffer                                    srcBuffer, VkBuffer                                    dstBuffer, uint32_t                                    regionCount, const VkBufferCopy*                         pRegions) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBuffer                                    srcBuffer, VkBuffer                                    dstBuffer, uint32_t                                    regionCount, const VkBufferCopy*                         pRegions);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdCopyBuffer"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdCopyBuffer\n");
        return;
    }
    return fn(commandBuffer, srcBuffer, dstBuffer, regionCount, pRegions);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdCopyBuffer2(VkCommandBuffer                             commandBuffer, const VkCopyBufferInfo2*                    pCopyBufferInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkCopyBufferInfo2*                    pCopyBufferInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdCopyBuffer2"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdCopyBuffer2\n");
        return;
    }
    return fn(commandBuffer, pCopyBufferInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdCopyBuffer2KHR(VkCommandBuffer                             commandBuffer, const VkCopyBufferInfo2*                    pCopyBufferInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkCopyBufferInfo2*                    pCopyBufferInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdCopyBuffer2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdCopyBuffer2KHR\n");
        return;
    }
    return fn(commandBuffer, pCopyBufferInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdCopyBufferToImage(VkCommandBuffer                             commandBuffer, VkBuffer                                    srcBuffer, VkImage                                     dstImage, VkImageLayout                               dstImageLayout, uint32_t                                    regionCount, const VkBufferImageCopy*                    pRegions) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBuffer                                    srcBuffer, VkImage                                     dstImage, VkImageLayout                               dstImageLayout, uint32_t                                    regionCount, const VkBufferImageCopy*                    pRegions);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdCopyBufferToImage"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdCopyBufferToImage\n");
        return;
    }
    return fn(commandBuffer, srcBuffer, dstImage, dstImageLayout, regionCount, pRegions);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdCopyBufferToImage2(VkCommandBuffer                             commandBuffer, const VkCopyBufferToImageInfo2*             pCopyBufferToImageInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkCopyBufferToImageInfo2*             pCopyBufferToImageInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdCopyBufferToImage2"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdCopyBufferToImage2\n");
        return;
    }
    return fn(commandBuffer, pCopyBufferToImageInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdCopyBufferToImage2KHR(VkCommandBuffer                             commandBuffer, const VkCopyBufferToImageInfo2*             pCopyBufferToImageInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkCopyBufferToImageInfo2*             pCopyBufferToImageInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdCopyBufferToImage2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdCopyBufferToImage2KHR\n");
        return;
    }
    return fn(commandBuffer, pCopyBufferToImageInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdCopyImage(VkCommandBuffer                             commandBuffer, VkImage                                     srcImage, VkImageLayout                               srcImageLayout, VkImage                                     dstImage, VkImageLayout                               dstImageLayout, uint32_t                                    regionCount, const VkImageCopy*                          pRegions) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkImage                                     srcImage, VkImageLayout                               srcImageLayout, VkImage                                     dstImage, VkImageLayout                               dstImageLayout, uint32_t                                    regionCount, const VkImageCopy*                          pRegions);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdCopyImage"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdCopyImage\n");
        return;
    }
    return fn(commandBuffer, srcImage, srcImageLayout, dstImage, dstImageLayout, regionCount, pRegions);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdCopyImage2(VkCommandBuffer                             commandBuffer, const VkCopyImageInfo2*                     pCopyImageInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkCopyImageInfo2*                     pCopyImageInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdCopyImage2"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdCopyImage2\n");
        return;
    }
    return fn(commandBuffer, pCopyImageInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdCopyImage2KHR(VkCommandBuffer                             commandBuffer, const VkCopyImageInfo2*                     pCopyImageInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkCopyImageInfo2*                     pCopyImageInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdCopyImage2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdCopyImage2KHR\n");
        return;
    }
    return fn(commandBuffer, pCopyImageInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdCopyImageToBuffer(VkCommandBuffer                             commandBuffer, VkImage                                     srcImage, VkImageLayout                               srcImageLayout, VkBuffer                                    dstBuffer, uint32_t                                    regionCount, const VkBufferImageCopy*                    pRegions) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkImage                                     srcImage, VkImageLayout                               srcImageLayout, VkBuffer                                    dstBuffer, uint32_t                                    regionCount, const VkBufferImageCopy*                    pRegions);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdCopyImageToBuffer"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdCopyImageToBuffer\n");
        return;
    }
    return fn(commandBuffer, srcImage, srcImageLayout, dstBuffer, regionCount, pRegions);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdCopyImageToBuffer2(VkCommandBuffer                             commandBuffer, const VkCopyImageToBufferInfo2*             pCopyImageToBufferInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkCopyImageToBufferInfo2*             pCopyImageToBufferInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdCopyImageToBuffer2"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdCopyImageToBuffer2\n");
        return;
    }
    return fn(commandBuffer, pCopyImageToBufferInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdCopyImageToBuffer2KHR(VkCommandBuffer                             commandBuffer, const VkCopyImageToBufferInfo2*             pCopyImageToBufferInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkCopyImageToBufferInfo2*             pCopyImageToBufferInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdCopyImageToBuffer2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdCopyImageToBuffer2KHR\n");
        return;
    }
    return fn(commandBuffer, pCopyImageToBufferInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdCopyMemoryIndirectNV(VkCommandBuffer                             commandBuffer, VkDeviceAddress                             copyBufferAddress, uint32_t                                    copyCount, uint32_t                                    stride) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkDeviceAddress                             copyBufferAddress, uint32_t                                    copyCount, uint32_t                                    stride);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdCopyMemoryIndirectNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdCopyMemoryIndirectNV\n");
        return;
    }
    return fn(commandBuffer, copyBufferAddress, copyCount, stride);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdCopyMemoryToAccelerationStructureKHR(VkCommandBuffer                             commandBuffer, const VkCopyMemoryToAccelerationStructureInfoKHR* pInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkCopyMemoryToAccelerationStructureInfoKHR* pInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdCopyMemoryToAccelerationStructureKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdCopyMemoryToAccelerationStructureKHR\n");
        return;
    }
    return fn(commandBuffer, pInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdCopyMemoryToImageIndirectNV(VkCommandBuffer                             commandBuffer, VkDeviceAddress                             copyBufferAddress, uint32_t                                    copyCount, uint32_t                                    stride, VkImage                                     dstImage, VkImageLayout                               dstImageLayout, const VkImageSubresourceLayers*             pImageSubresources) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkDeviceAddress                             copyBufferAddress, uint32_t                                    copyCount, uint32_t                                    stride, VkImage                                     dstImage, VkImageLayout                               dstImageLayout, const VkImageSubresourceLayers*             pImageSubresources);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdCopyMemoryToImageIndirectNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdCopyMemoryToImageIndirectNV\n");
        return;
    }
    return fn(commandBuffer, copyBufferAddress, copyCount, stride, dstImage, dstImageLayout, pImageSubresources);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdCopyMemoryToMicromapEXT(VkCommandBuffer                             commandBuffer, const VkCopyMemoryToMicromapInfoEXT*        pInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkCopyMemoryToMicromapInfoEXT*        pInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdCopyMemoryToMicromapEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdCopyMemoryToMicromapEXT\n");
        return;
    }
    return fn(commandBuffer, pInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdCopyMicromapEXT(VkCommandBuffer                             commandBuffer, const VkCopyMicromapInfoEXT*                pInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkCopyMicromapInfoEXT*                pInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdCopyMicromapEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdCopyMicromapEXT\n");
        return;
    }
    return fn(commandBuffer, pInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdCopyMicromapToMemoryEXT(VkCommandBuffer                             commandBuffer, const VkCopyMicromapToMemoryInfoEXT*        pInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkCopyMicromapToMemoryInfoEXT*        pInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdCopyMicromapToMemoryEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdCopyMicromapToMemoryEXT\n");
        return;
    }
    return fn(commandBuffer, pInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdCopyQueryPoolResults(VkCommandBuffer                             commandBuffer, VkQueryPool                                 queryPool, uint32_t                                    firstQuery, uint32_t                                    queryCount, VkBuffer                                    dstBuffer, VkDeviceSize                                dstOffset, VkDeviceSize                                stride, VkQueryResultFlags                          flags) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkQueryPool                                 queryPool, uint32_t                                    firstQuery, uint32_t                                    queryCount, VkBuffer                                    dstBuffer, VkDeviceSize                                dstOffset, VkDeviceSize                                stride, VkQueryResultFlags                          flags);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdCopyQueryPoolResults"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdCopyQueryPoolResults\n");
        return;
    }
    return fn(commandBuffer, queryPool, firstQuery, queryCount, dstBuffer, dstOffset, stride, flags);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdCuLaunchKernelNVX(VkCommandBuffer                             commandBuffer, const VkCuLaunchInfoNVX*                    pLaunchInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkCuLaunchInfoNVX*                    pLaunchInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdCuLaunchKernelNVX"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdCuLaunchKernelNVX\n");
        return;
    }
    return fn(commandBuffer, pLaunchInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdCudaLaunchKernelNV(VkCommandBuffer                             commandBuffer, const VkCudaLaunchInfoNV*                   pLaunchInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkCudaLaunchInfoNV*                   pLaunchInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdCudaLaunchKernelNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdCudaLaunchKernelNV\n");
        return;
    }
    return fn(commandBuffer, pLaunchInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDebugMarkerBeginEXT(VkCommandBuffer                             commandBuffer, const VkDebugMarkerMarkerInfoEXT*           pMarkerInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkDebugMarkerMarkerInfoEXT*           pMarkerInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDebugMarkerBeginEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDebugMarkerBeginEXT\n");
        return;
    }
    return fn(commandBuffer, pMarkerInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDebugMarkerEndEXT(VkCommandBuffer                             commandBuffer) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDebugMarkerEndEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDebugMarkerEndEXT\n");
        return;
    }
    return fn(commandBuffer);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDebugMarkerInsertEXT(VkCommandBuffer                             commandBuffer, const VkDebugMarkerMarkerInfoEXT*           pMarkerInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkDebugMarkerMarkerInfoEXT*           pMarkerInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDebugMarkerInsertEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDebugMarkerInsertEXT\n");
        return;
    }
    return fn(commandBuffer, pMarkerInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDecodeVideoKHR(VkCommandBuffer                             commandBuffer, const VkVideoDecodeInfoKHR*                 pDecodeInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkVideoDecodeInfoKHR*                 pDecodeInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDecodeVideoKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDecodeVideoKHR\n");
        return;
    }
    return fn(commandBuffer, pDecodeInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDecompressMemoryIndirectCountNV(VkCommandBuffer                             commandBuffer, VkDeviceAddress                             indirectCommandsAddress, VkDeviceAddress                             indirectCommandsCountAddress, uint32_t                                    stride) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkDeviceAddress                             indirectCommandsAddress, VkDeviceAddress                             indirectCommandsCountAddress, uint32_t                                    stride);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDecompressMemoryIndirectCountNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDecompressMemoryIndirectCountNV\n");
        return;
    }
    return fn(commandBuffer, indirectCommandsAddress, indirectCommandsCountAddress, stride);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDecompressMemoryNV(VkCommandBuffer                             commandBuffer, uint32_t                                    decompressRegionCount, const VkDecompressMemoryRegionNV*           pDecompressMemoryRegions) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    decompressRegionCount, const VkDecompressMemoryRegionNV*           pDecompressMemoryRegions);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDecompressMemoryNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDecompressMemoryNV\n");
        return;
    }
    return fn(commandBuffer, decompressRegionCount, pDecompressMemoryRegions);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDispatch(VkCommandBuffer                             commandBuffer, uint32_t                                    groupCountX, uint32_t                                    groupCountY, uint32_t                                    groupCountZ) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    groupCountX, uint32_t                                    groupCountY, uint32_t                                    groupCountZ);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDispatch"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDispatch\n");
        return;
    }
    return fn(commandBuffer, groupCountX, groupCountY, groupCountZ);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDispatchBase(VkCommandBuffer                             commandBuffer, uint32_t                                    baseGroupX, uint32_t                                    baseGroupY, uint32_t                                    baseGroupZ, uint32_t                                    groupCountX, uint32_t                                    groupCountY, uint32_t                                    groupCountZ) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    baseGroupX, uint32_t                                    baseGroupY, uint32_t                                    baseGroupZ, uint32_t                                    groupCountX, uint32_t                                    groupCountY, uint32_t                                    groupCountZ);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDispatchBase"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDispatchBase\n");
        return;
    }
    return fn(commandBuffer, baseGroupX, baseGroupY, baseGroupZ, groupCountX, groupCountY, groupCountZ);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDispatchBaseKHR(VkCommandBuffer                             commandBuffer, uint32_t                                    baseGroupX, uint32_t                                    baseGroupY, uint32_t                                    baseGroupZ, uint32_t                                    groupCountX, uint32_t                                    groupCountY, uint32_t                                    groupCountZ) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    baseGroupX, uint32_t                                    baseGroupY, uint32_t                                    baseGroupZ, uint32_t                                    groupCountX, uint32_t                                    groupCountY, uint32_t                                    groupCountZ);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDispatchBaseKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDispatchBaseKHR\n");
        return;
    }
    return fn(commandBuffer, baseGroupX, baseGroupY, baseGroupZ, groupCountX, groupCountY, groupCountZ);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDispatchIndirect(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDispatchIndirect"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDispatchIndirect\n");
        return;
    }
    return fn(commandBuffer, buffer, offset);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDraw(VkCommandBuffer                             commandBuffer, uint32_t                                    vertexCount, uint32_t                                    instanceCount, uint32_t                                    firstVertex, uint32_t                                    firstInstance) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    vertexCount, uint32_t                                    instanceCount, uint32_t                                    firstVertex, uint32_t                                    firstInstance);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDraw"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDraw\n");
        return;
    }
    return fn(commandBuffer, vertexCount, instanceCount, firstVertex, firstInstance);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDrawClusterHUAWEI(VkCommandBuffer                             commandBuffer, uint32_t                                    groupCountX, uint32_t                                    groupCountY, uint32_t                                    groupCountZ) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    groupCountX, uint32_t                                    groupCountY, uint32_t                                    groupCountZ);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDrawClusterHUAWEI"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDrawClusterHUAWEI\n");
        return;
    }
    return fn(commandBuffer, groupCountX, groupCountY, groupCountZ);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDrawClusterIndirectHUAWEI(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDrawClusterIndirectHUAWEI"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDrawClusterIndirectHUAWEI\n");
        return;
    }
    return fn(commandBuffer, buffer, offset);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDrawIndexed(VkCommandBuffer                             commandBuffer, uint32_t                                    indexCount, uint32_t                                    instanceCount, uint32_t                                    firstIndex, int32_t                                     vertexOffset, uint32_t                                    firstInstance) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    indexCount, uint32_t                                    instanceCount, uint32_t                                    firstIndex, int32_t                                     vertexOffset, uint32_t                                    firstInstance);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDrawIndexed"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDrawIndexed\n");
        return;
    }
    return fn(commandBuffer, indexCount, instanceCount, firstIndex, vertexOffset, firstInstance);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDrawIndexedIndirect(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, uint32_t                                    drawCount, uint32_t                                    stride) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, uint32_t                                    drawCount, uint32_t                                    stride);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDrawIndexedIndirect"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDrawIndexedIndirect\n");
        return;
    }
    return fn(commandBuffer, buffer, offset, drawCount, stride);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDrawIndexedIndirectCount(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, VkBuffer                                    countBuffer, VkDeviceSize                                countBufferOffset, uint32_t                                    maxDrawCount, uint32_t                                    stride) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, VkBuffer                                    countBuffer, VkDeviceSize                                countBufferOffset, uint32_t                                    maxDrawCount, uint32_t                                    stride);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDrawIndexedIndirectCount"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDrawIndexedIndirectCount\n");
        return;
    }
    return fn(commandBuffer, buffer, offset, countBuffer, countBufferOffset, maxDrawCount, stride);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDrawIndexedIndirectCountAMD(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, VkBuffer                                    countBuffer, VkDeviceSize                                countBufferOffset, uint32_t                                    maxDrawCount, uint32_t                                    stride) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, VkBuffer                                    countBuffer, VkDeviceSize                                countBufferOffset, uint32_t                                    maxDrawCount, uint32_t                                    stride);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDrawIndexedIndirectCountAMD"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDrawIndexedIndirectCountAMD\n");
        return;
    }
    return fn(commandBuffer, buffer, offset, countBuffer, countBufferOffset, maxDrawCount, stride);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDrawIndexedIndirectCountKHR(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, VkBuffer                                    countBuffer, VkDeviceSize                                countBufferOffset, uint32_t                                    maxDrawCount, uint32_t                                    stride) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, VkBuffer                                    countBuffer, VkDeviceSize                                countBufferOffset, uint32_t                                    maxDrawCount, uint32_t                                    stride);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDrawIndexedIndirectCountKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDrawIndexedIndirectCountKHR\n");
        return;
    }
    return fn(commandBuffer, buffer, offset, countBuffer, countBufferOffset, maxDrawCount, stride);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDrawIndirect(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, uint32_t                                    drawCount, uint32_t                                    stride) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, uint32_t                                    drawCount, uint32_t                                    stride);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDrawIndirect"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDrawIndirect\n");
        return;
    }
    return fn(commandBuffer, buffer, offset, drawCount, stride);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDrawIndirectByteCountEXT(VkCommandBuffer                             commandBuffer, uint32_t                                    instanceCount, uint32_t                                    firstInstance, VkBuffer                                    counterBuffer, VkDeviceSize                                counterBufferOffset, uint32_t                                    counterOffset, uint32_t                                    vertexStride) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    instanceCount, uint32_t                                    firstInstance, VkBuffer                                    counterBuffer, VkDeviceSize                                counterBufferOffset, uint32_t                                    counterOffset, uint32_t                                    vertexStride);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDrawIndirectByteCountEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDrawIndirectByteCountEXT\n");
        return;
    }
    return fn(commandBuffer, instanceCount, firstInstance, counterBuffer, counterBufferOffset, counterOffset, vertexStride);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDrawIndirectCount(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, VkBuffer                                    countBuffer, VkDeviceSize                                countBufferOffset, uint32_t                                    maxDrawCount, uint32_t                                    stride) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, VkBuffer                                    countBuffer, VkDeviceSize                                countBufferOffset, uint32_t                                    maxDrawCount, uint32_t                                    stride);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDrawIndirectCount"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDrawIndirectCount\n");
        return;
    }
    return fn(commandBuffer, buffer, offset, countBuffer, countBufferOffset, maxDrawCount, stride);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDrawIndirectCountAMD(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, VkBuffer                                    countBuffer, VkDeviceSize                                countBufferOffset, uint32_t                                    maxDrawCount, uint32_t                                    stride) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, VkBuffer                                    countBuffer, VkDeviceSize                                countBufferOffset, uint32_t                                    maxDrawCount, uint32_t                                    stride);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDrawIndirectCountAMD"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDrawIndirectCountAMD\n");
        return;
    }
    return fn(commandBuffer, buffer, offset, countBuffer, countBufferOffset, maxDrawCount, stride);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDrawIndirectCountKHR(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, VkBuffer                                    countBuffer, VkDeviceSize                                countBufferOffset, uint32_t                                    maxDrawCount, uint32_t                                    stride) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, VkBuffer                                    countBuffer, VkDeviceSize                                countBufferOffset, uint32_t                                    maxDrawCount, uint32_t                                    stride);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDrawIndirectCountKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDrawIndirectCountKHR\n");
        return;
    }
    return fn(commandBuffer, buffer, offset, countBuffer, countBufferOffset, maxDrawCount, stride);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDrawMeshTasksEXT(VkCommandBuffer                             commandBuffer, uint32_t                                    groupCountX, uint32_t                                    groupCountY, uint32_t                                    groupCountZ) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    groupCountX, uint32_t                                    groupCountY, uint32_t                                    groupCountZ);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDrawMeshTasksEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDrawMeshTasksEXT\n");
        return;
    }
    return fn(commandBuffer, groupCountX, groupCountY, groupCountZ);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDrawMeshTasksIndirectCountEXT(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, VkBuffer                                    countBuffer, VkDeviceSize                                countBufferOffset, uint32_t                                    maxDrawCount, uint32_t                                    stride) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, VkBuffer                                    countBuffer, VkDeviceSize                                countBufferOffset, uint32_t                                    maxDrawCount, uint32_t                                    stride);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDrawMeshTasksIndirectCountEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDrawMeshTasksIndirectCountEXT\n");
        return;
    }
    return fn(commandBuffer, buffer, offset, countBuffer, countBufferOffset, maxDrawCount, stride);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDrawMeshTasksIndirectCountNV(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, VkBuffer                                    countBuffer, VkDeviceSize                                countBufferOffset, uint32_t                                    maxDrawCount, uint32_t                                    stride) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, VkBuffer                                    countBuffer, VkDeviceSize                                countBufferOffset, uint32_t                                    maxDrawCount, uint32_t                                    stride);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDrawMeshTasksIndirectCountNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDrawMeshTasksIndirectCountNV\n");
        return;
    }
    return fn(commandBuffer, buffer, offset, countBuffer, countBufferOffset, maxDrawCount, stride);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDrawMeshTasksIndirectEXT(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, uint32_t                                    drawCount, uint32_t                                    stride) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, uint32_t                                    drawCount, uint32_t                                    stride);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDrawMeshTasksIndirectEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDrawMeshTasksIndirectEXT\n");
        return;
    }
    return fn(commandBuffer, buffer, offset, drawCount, stride);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDrawMeshTasksIndirectNV(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, uint32_t                                    drawCount, uint32_t                                    stride) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBuffer                                    buffer, VkDeviceSize                                offset, uint32_t                                    drawCount, uint32_t                                    stride);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDrawMeshTasksIndirectNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDrawMeshTasksIndirectNV\n");
        return;
    }
    return fn(commandBuffer, buffer, offset, drawCount, stride);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDrawMeshTasksNV(VkCommandBuffer                             commandBuffer, uint32_t                                    taskCount, uint32_t                                    firstTask) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    taskCount, uint32_t                                    firstTask);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDrawMeshTasksNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDrawMeshTasksNV\n");
        return;
    }
    return fn(commandBuffer, taskCount, firstTask);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDrawMultiEXT(VkCommandBuffer                             commandBuffer, uint32_t                                    drawCount, const VkMultiDrawInfoEXT*                   pVertexInfo, uint32_t                                    instanceCount, uint32_t                                    firstInstance, uint32_t                                    stride) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    drawCount, const VkMultiDrawInfoEXT*                   pVertexInfo, uint32_t                                    instanceCount, uint32_t                                    firstInstance, uint32_t                                    stride);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDrawMultiEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDrawMultiEXT\n");
        return;
    }
    return fn(commandBuffer, drawCount, pVertexInfo, instanceCount, firstInstance, stride);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdDrawMultiIndexedEXT(VkCommandBuffer                             commandBuffer, uint32_t                                    drawCount, const VkMultiDrawIndexedInfoEXT*            pIndexInfo, uint32_t                                    instanceCount, uint32_t                                    firstInstance, uint32_t                                    stride, const int32_t*                              pVertexOffset) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    drawCount, const VkMultiDrawIndexedInfoEXT*            pIndexInfo, uint32_t                                    instanceCount, uint32_t                                    firstInstance, uint32_t                                    stride, const int32_t*                              pVertexOffset);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdDrawMultiIndexedEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdDrawMultiIndexedEXT\n");
        return;
    }
    return fn(commandBuffer, drawCount, pIndexInfo, instanceCount, firstInstance, stride, pVertexOffset);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdEncodeVideoKHR(VkCommandBuffer                             commandBuffer, const VkVideoEncodeInfoKHR*                 pEncodeInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkVideoEncodeInfoKHR*                 pEncodeInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdEncodeVideoKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdEncodeVideoKHR\n");
        return;
    }
    return fn(commandBuffer, pEncodeInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdEndConditionalRenderingEXT(VkCommandBuffer                             commandBuffer) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdEndConditionalRenderingEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdEndConditionalRenderingEXT\n");
        return;
    }
    return fn(commandBuffer);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdEndDebugUtilsLabelEXT(VkCommandBuffer                             commandBuffer) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdEndDebugUtilsLabelEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdEndDebugUtilsLabelEXT\n");
        return;
    }
    return fn(commandBuffer);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdEndQuery(VkCommandBuffer                             commandBuffer, VkQueryPool                                 queryPool, uint32_t                                    query) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkQueryPool                                 queryPool, uint32_t                                    query);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdEndQuery"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdEndQuery\n");
        return;
    }
    return fn(commandBuffer, queryPool, query);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdEndQueryIndexedEXT(VkCommandBuffer                             commandBuffer, VkQueryPool                                 queryPool, uint32_t                                    query, uint32_t                                    index) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkQueryPool                                 queryPool, uint32_t                                    query, uint32_t                                    index);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdEndQueryIndexedEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdEndQueryIndexedEXT\n");
        return;
    }
    return fn(commandBuffer, queryPool, query, index);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdEndRenderPass(VkCommandBuffer                             commandBuffer) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdEndRenderPass"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdEndRenderPass\n");
        return;
    }
    return fn(commandBuffer);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdEndRenderPass2(VkCommandBuffer                             commandBuffer, const VkSubpassEndInfo*                     pSubpassEndInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkSubpassEndInfo*                     pSubpassEndInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdEndRenderPass2"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdEndRenderPass2\n");
        return;
    }
    return fn(commandBuffer, pSubpassEndInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdEndRenderPass2KHR(VkCommandBuffer                             commandBuffer, const VkSubpassEndInfo*                     pSubpassEndInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkSubpassEndInfo*                     pSubpassEndInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdEndRenderPass2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdEndRenderPass2KHR\n");
        return;
    }
    return fn(commandBuffer, pSubpassEndInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdEndRendering(VkCommandBuffer                             commandBuffer) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdEndRendering"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdEndRendering\n");
        return;
    }
    return fn(commandBuffer);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdEndRenderingKHR(VkCommandBuffer                             commandBuffer) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdEndRenderingKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdEndRenderingKHR\n");
        return;
    }
    return fn(commandBuffer);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdEndTransformFeedbackEXT(VkCommandBuffer                             commandBuffer, uint32_t                                    firstCounterBuffer, uint32_t                                    counterBufferCount, const VkBuffer*                             pCounterBuffers, const VkDeviceSize*                         pCounterBufferOffsets) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    firstCounterBuffer, uint32_t                                    counterBufferCount, const VkBuffer*                             pCounterBuffers, const VkDeviceSize*                         pCounterBufferOffsets);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdEndTransformFeedbackEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdEndTransformFeedbackEXT\n");
        return;
    }
    return fn(commandBuffer, firstCounterBuffer, counterBufferCount, pCounterBuffers, pCounterBufferOffsets);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdEndVideoCodingKHR(VkCommandBuffer                             commandBuffer, const VkVideoEndCodingInfoKHR*              pEndCodingInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkVideoEndCodingInfoKHR*              pEndCodingInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdEndVideoCodingKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdEndVideoCodingKHR\n");
        return;
    }
    return fn(commandBuffer, pEndCodingInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdExecuteCommands(VkCommandBuffer                             commandBuffer, uint32_t                                    commandBufferCount, const VkCommandBuffer*                      pCommandBuffers) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    commandBufferCount, const VkCommandBuffer*                      pCommandBuffers);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdExecuteCommands"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdExecuteCommands\n");
        return;
    }
    return fn(commandBuffer, commandBufferCount, pCommandBuffers);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdExecuteGeneratedCommandsNV(VkCommandBuffer                             commandBuffer, VkBool32                                    isPreprocessed, const VkGeneratedCommandsInfoNV*            pGeneratedCommandsInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    isPreprocessed, const VkGeneratedCommandsInfoNV*            pGeneratedCommandsInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdExecuteGeneratedCommandsNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdExecuteGeneratedCommandsNV\n");
        return;
    }
    return fn(commandBuffer, isPreprocessed, pGeneratedCommandsInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdFillBuffer(VkCommandBuffer                             commandBuffer, VkBuffer                                    dstBuffer, VkDeviceSize                                dstOffset, VkDeviceSize                                size, uint32_t                                    data) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBuffer                                    dstBuffer, VkDeviceSize                                dstOffset, VkDeviceSize                                size, uint32_t                                    data);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdFillBuffer"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdFillBuffer\n");
        return;
    }
    return fn(commandBuffer, dstBuffer, dstOffset, size, data);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdInsertDebugUtilsLabelEXT(VkCommandBuffer                             commandBuffer, const VkDebugUtilsLabelEXT*                 pLabelInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkDebugUtilsLabelEXT*                 pLabelInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdInsertDebugUtilsLabelEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdInsertDebugUtilsLabelEXT\n");
        return;
    }
    return fn(commandBuffer, pLabelInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdNextSubpass(VkCommandBuffer                             commandBuffer, VkSubpassContents                           contents) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkSubpassContents                           contents);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdNextSubpass"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdNextSubpass\n");
        return;
    }
    return fn(commandBuffer, contents);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdNextSubpass2(VkCommandBuffer                             commandBuffer, const VkSubpassBeginInfo*                   pSubpassBeginInfo, const VkSubpassEndInfo*                     pSubpassEndInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkSubpassBeginInfo*                   pSubpassBeginInfo, const VkSubpassEndInfo*                     pSubpassEndInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdNextSubpass2"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdNextSubpass2\n");
        return;
    }
    return fn(commandBuffer, pSubpassBeginInfo, pSubpassEndInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdNextSubpass2KHR(VkCommandBuffer                             commandBuffer, const VkSubpassBeginInfo*                   pSubpassBeginInfo, const VkSubpassEndInfo*                     pSubpassEndInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkSubpassBeginInfo*                   pSubpassBeginInfo, const VkSubpassEndInfo*                     pSubpassEndInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdNextSubpass2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdNextSubpass2KHR\n");
        return;
    }
    return fn(commandBuffer, pSubpassBeginInfo, pSubpassEndInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdOpticalFlowExecuteNV(VkCommandBuffer                             commandBuffer, VkOpticalFlowSessionNV                      session, const VkOpticalFlowExecuteInfoNV*           pExecuteInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkOpticalFlowSessionNV                      session, const VkOpticalFlowExecuteInfoNV*           pExecuteInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdOpticalFlowExecuteNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdOpticalFlowExecuteNV\n");
        return;
    }
    return fn(commandBuffer, session, pExecuteInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdPipelineBarrier(VkCommandBuffer                             commandBuffer, VkPipelineStageFlags                        srcStageMask, VkPipelineStageFlags                        dstStageMask, VkDependencyFlags                           dependencyFlags, uint32_t                                    memoryBarrierCount, const VkMemoryBarrier*                      pMemoryBarriers, uint32_t                                    bufferMemoryBarrierCount, const VkBufferMemoryBarrier*                pBufferMemoryBarriers, uint32_t                                    imageMemoryBarrierCount, const VkImageMemoryBarrier*                 pImageMemoryBarriers) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkPipelineStageFlags                        srcStageMask, VkPipelineStageFlags                        dstStageMask, VkDependencyFlags                           dependencyFlags, uint32_t                                    memoryBarrierCount, const VkMemoryBarrier*                      pMemoryBarriers, uint32_t                                    bufferMemoryBarrierCount, const VkBufferMemoryBarrier*                pBufferMemoryBarriers, uint32_t                                    imageMemoryBarrierCount, const VkImageMemoryBarrier*                 pImageMemoryBarriers);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdPipelineBarrier"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdPipelineBarrier\n");
        return;
    }
    return fn(commandBuffer, srcStageMask, dstStageMask, dependencyFlags, memoryBarrierCount, pMemoryBarriers, bufferMemoryBarrierCount, pBufferMemoryBarriers, imageMemoryBarrierCount, pImageMemoryBarriers);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdPipelineBarrier2(VkCommandBuffer                             commandBuffer, const VkDependencyInfo*                     pDependencyInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkDependencyInfo*                     pDependencyInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdPipelineBarrier2"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdPipelineBarrier2\n");
        return;
    }
    return fn(commandBuffer, pDependencyInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdPipelineBarrier2KHR(VkCommandBuffer                             commandBuffer, const VkDependencyInfo*                     pDependencyInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkDependencyInfo*                     pDependencyInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdPipelineBarrier2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdPipelineBarrier2KHR\n");
        return;
    }
    return fn(commandBuffer, pDependencyInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdPreprocessGeneratedCommandsNV(VkCommandBuffer                             commandBuffer, const VkGeneratedCommandsInfoNV*            pGeneratedCommandsInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkGeneratedCommandsInfoNV*            pGeneratedCommandsInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdPreprocessGeneratedCommandsNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdPreprocessGeneratedCommandsNV\n");
        return;
    }
    return fn(commandBuffer, pGeneratedCommandsInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdPushConstants(VkCommandBuffer                             commandBuffer, VkPipelineLayout                            layout, VkShaderStageFlags                          stageFlags, uint32_t                                    offset, uint32_t                                    size, const void*                                 pValues) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkPipelineLayout                            layout, VkShaderStageFlags                          stageFlags, uint32_t                                    offset, uint32_t                                    size, const void*                                 pValues);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdPushConstants"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdPushConstants\n");
        return;
    }
    return fn(commandBuffer, layout, stageFlags, offset, size, pValues);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdPushConstants2KHR(VkCommandBuffer                             commandBuffer, const VkPushConstantsInfoKHR*               pPushConstantsInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkPushConstantsInfoKHR*               pPushConstantsInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdPushConstants2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdPushConstants2KHR\n");
        return;
    }
    return fn(commandBuffer, pPushConstantsInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdPushDescriptorSet2KHR(VkCommandBuffer                             commandBuffer, const VkPushDescriptorSetInfoKHR*           pPushDescriptorSetInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkPushDescriptorSetInfoKHR*           pPushDescriptorSetInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdPushDescriptorSet2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdPushDescriptorSet2KHR\n");
        return;
    }
    return fn(commandBuffer, pPushDescriptorSetInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdPushDescriptorSetKHR(VkCommandBuffer                             commandBuffer, VkPipelineBindPoint                         pipelineBindPoint, VkPipelineLayout                            layout, uint32_t                                    set, uint32_t                                    descriptorWriteCount, const VkWriteDescriptorSet*                 pDescriptorWrites) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkPipelineBindPoint                         pipelineBindPoint, VkPipelineLayout                            layout, uint32_t                                    set, uint32_t                                    descriptorWriteCount, const VkWriteDescriptorSet*                 pDescriptorWrites);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdPushDescriptorSetKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdPushDescriptorSetKHR\n");
        return;
    }
    return fn(commandBuffer, pipelineBindPoint, layout, set, descriptorWriteCount, pDescriptorWrites);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdPushDescriptorSetWithTemplate2KHR(VkCommandBuffer                             commandBuffer, const VkPushDescriptorSetWithTemplateInfoKHR* pPushDescriptorSetWithTemplateInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkPushDescriptorSetWithTemplateInfoKHR* pPushDescriptorSetWithTemplateInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdPushDescriptorSetWithTemplate2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdPushDescriptorSetWithTemplate2KHR\n");
        return;
    }
    return fn(commandBuffer, pPushDescriptorSetWithTemplateInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdPushDescriptorSetWithTemplateKHR(VkCommandBuffer                             commandBuffer, VkDescriptorUpdateTemplate                  descriptorUpdateTemplate, VkPipelineLayout                            layout, uint32_t                                    set, const void*                                 pData) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkDescriptorUpdateTemplate                  descriptorUpdateTemplate, VkPipelineLayout                            layout, uint32_t                                    set, const void*                                 pData);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdPushDescriptorSetWithTemplateKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdPushDescriptorSetWithTemplateKHR\n");
        return;
    }
    return fn(commandBuffer, descriptorUpdateTemplate, layout, set, pData);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdResetEvent(VkCommandBuffer                             commandBuffer, VkEvent                                     event, VkPipelineStageFlags                        stageMask) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkEvent                                     event, VkPipelineStageFlags                        stageMask);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdResetEvent"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdResetEvent\n");
        return;
    }
    return fn(commandBuffer, event, stageMask);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdResetEvent2(VkCommandBuffer                             commandBuffer, VkEvent                                     event, VkPipelineStageFlags2                       stageMask) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkEvent                                     event, VkPipelineStageFlags2                       stageMask);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdResetEvent2"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdResetEvent2\n");
        return;
    }
    return fn(commandBuffer, event, stageMask);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdResetEvent2KHR(VkCommandBuffer                             commandBuffer, VkEvent                                     event, VkPipelineStageFlags2                       stageMask) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkEvent                                     event, VkPipelineStageFlags2                       stageMask);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdResetEvent2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdResetEvent2KHR\n");
        return;
    }
    return fn(commandBuffer, event, stageMask);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdResetQueryPool(VkCommandBuffer                             commandBuffer, VkQueryPool                                 queryPool, uint32_t                                    firstQuery, uint32_t                                    queryCount) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkQueryPool                                 queryPool, uint32_t                                    firstQuery, uint32_t                                    queryCount);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdResetQueryPool"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdResetQueryPool\n");
        return;
    }
    return fn(commandBuffer, queryPool, firstQuery, queryCount);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdResolveImage(VkCommandBuffer                             commandBuffer, VkImage                                     srcImage, VkImageLayout                               srcImageLayout, VkImage                                     dstImage, VkImageLayout                               dstImageLayout, uint32_t                                    regionCount, const VkImageResolve*                       pRegions) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkImage                                     srcImage, VkImageLayout                               srcImageLayout, VkImage                                     dstImage, VkImageLayout                               dstImageLayout, uint32_t                                    regionCount, const VkImageResolve*                       pRegions);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdResolveImage"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdResolveImage\n");
        return;
    }
    return fn(commandBuffer, srcImage, srcImageLayout, dstImage, dstImageLayout, regionCount, pRegions);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdResolveImage2(VkCommandBuffer                             commandBuffer, const VkResolveImageInfo2*                  pResolveImageInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkResolveImageInfo2*                  pResolveImageInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdResolveImage2"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdResolveImage2\n");
        return;
    }
    return fn(commandBuffer, pResolveImageInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdResolveImage2KHR(VkCommandBuffer                             commandBuffer, const VkResolveImageInfo2*                  pResolveImageInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkResolveImageInfo2*                  pResolveImageInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdResolveImage2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdResolveImage2KHR\n");
        return;
    }
    return fn(commandBuffer, pResolveImageInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetAlphaToCoverageEnableEXT(VkCommandBuffer                             commandBuffer, VkBool32                                    alphaToCoverageEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    alphaToCoverageEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetAlphaToCoverageEnableEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetAlphaToCoverageEnableEXT\n");
        return;
    }
    return fn(commandBuffer, alphaToCoverageEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetAlphaToOneEnableEXT(VkCommandBuffer                             commandBuffer, VkBool32                                    alphaToOneEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    alphaToOneEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetAlphaToOneEnableEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetAlphaToOneEnableEXT\n");
        return;
    }
    return fn(commandBuffer, alphaToOneEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetAttachmentFeedbackLoopEnableEXT(VkCommandBuffer                             commandBuffer, VkImageAspectFlags                          aspectMask) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkImageAspectFlags                          aspectMask);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetAttachmentFeedbackLoopEnableEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetAttachmentFeedbackLoopEnableEXT\n");
        return;
    }
    return fn(commandBuffer, aspectMask);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetBlendConstants(VkCommandBuffer                             commandBuffer, const float                                 blendConstants[4]) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const float                                 blendConstants[4]);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetBlendConstants"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetBlendConstants\n");
        return;
    }
    return fn(commandBuffer, blendConstants);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetCheckpointNV(VkCommandBuffer                             commandBuffer, const void*                                 pCheckpointMarker) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const void*                                 pCheckpointMarker);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetCheckpointNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetCheckpointNV\n");
        return;
    }
    return fn(commandBuffer, pCheckpointMarker);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetCoarseSampleOrderNV(VkCommandBuffer                             commandBuffer, VkCoarseSampleOrderTypeNV                   sampleOrderType, uint32_t                                    customSampleOrderCount, const VkCoarseSampleOrderCustomNV*          pCustomSampleOrders) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkCoarseSampleOrderTypeNV                   sampleOrderType, uint32_t                                    customSampleOrderCount, const VkCoarseSampleOrderCustomNV*          pCustomSampleOrders);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetCoarseSampleOrderNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetCoarseSampleOrderNV\n");
        return;
    }
    return fn(commandBuffer, sampleOrderType, customSampleOrderCount, pCustomSampleOrders);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetColorBlendAdvancedEXT(VkCommandBuffer                             commandBuffer, uint32_t                                    firstAttachment, uint32_t                                    attachmentCount, const VkColorBlendAdvancedEXT*              pColorBlendAdvanced) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    firstAttachment, uint32_t                                    attachmentCount, const VkColorBlendAdvancedEXT*              pColorBlendAdvanced);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetColorBlendAdvancedEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetColorBlendAdvancedEXT\n");
        return;
    }
    return fn(commandBuffer, firstAttachment, attachmentCount, pColorBlendAdvanced);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetColorBlendEnableEXT(VkCommandBuffer                             commandBuffer, uint32_t                                    firstAttachment, uint32_t                                    attachmentCount, const VkBool32*                             pColorBlendEnables) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    firstAttachment, uint32_t                                    attachmentCount, const VkBool32*                             pColorBlendEnables);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetColorBlendEnableEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetColorBlendEnableEXT\n");
        return;
    }
    return fn(commandBuffer, firstAttachment, attachmentCount, pColorBlendEnables);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetColorBlendEquationEXT(VkCommandBuffer                             commandBuffer, uint32_t                                    firstAttachment, uint32_t                                    attachmentCount, const VkColorBlendEquationEXT*              pColorBlendEquations) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    firstAttachment, uint32_t                                    attachmentCount, const VkColorBlendEquationEXT*              pColorBlendEquations);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetColorBlendEquationEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetColorBlendEquationEXT\n");
        return;
    }
    return fn(commandBuffer, firstAttachment, attachmentCount, pColorBlendEquations);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetColorWriteEnableEXT(VkCommandBuffer                             commandBuffer, uint32_t                                    attachmentCount, const VkBool32*                             pColorWriteEnables) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    attachmentCount, const VkBool32*                             pColorWriteEnables);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetColorWriteEnableEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetColorWriteEnableEXT\n");
        return;
    }
    return fn(commandBuffer, attachmentCount, pColorWriteEnables);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetColorWriteMaskEXT(VkCommandBuffer                             commandBuffer, uint32_t                                    firstAttachment, uint32_t                                    attachmentCount, const VkColorComponentFlags*                pColorWriteMasks) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    firstAttachment, uint32_t                                    attachmentCount, const VkColorComponentFlags*                pColorWriteMasks);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetColorWriteMaskEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetColorWriteMaskEXT\n");
        return;
    }
    return fn(commandBuffer, firstAttachment, attachmentCount, pColorWriteMasks);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetConservativeRasterizationModeEXT(VkCommandBuffer                             commandBuffer, VkConservativeRasterizationModeEXT          conservativeRasterizationMode) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkConservativeRasterizationModeEXT          conservativeRasterizationMode);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetConservativeRasterizationModeEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetConservativeRasterizationModeEXT\n");
        return;
    }
    return fn(commandBuffer, conservativeRasterizationMode);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetCoverageModulationModeNV(VkCommandBuffer                             commandBuffer, VkCoverageModulationModeNV                  coverageModulationMode) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkCoverageModulationModeNV                  coverageModulationMode);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetCoverageModulationModeNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetCoverageModulationModeNV\n");
        return;
    }
    return fn(commandBuffer, coverageModulationMode);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetCoverageModulationTableEnableNV(VkCommandBuffer                             commandBuffer, VkBool32                                    coverageModulationTableEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    coverageModulationTableEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetCoverageModulationTableEnableNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetCoverageModulationTableEnableNV\n");
        return;
    }
    return fn(commandBuffer, coverageModulationTableEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetCoverageModulationTableNV(VkCommandBuffer                             commandBuffer, uint32_t                                    coverageModulationTableCount, const float*                                pCoverageModulationTable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    coverageModulationTableCount, const float*                                pCoverageModulationTable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetCoverageModulationTableNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetCoverageModulationTableNV\n");
        return;
    }
    return fn(commandBuffer, coverageModulationTableCount, pCoverageModulationTable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetCoverageReductionModeNV(VkCommandBuffer                             commandBuffer, VkCoverageReductionModeNV                   coverageReductionMode) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkCoverageReductionModeNV                   coverageReductionMode);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetCoverageReductionModeNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetCoverageReductionModeNV\n");
        return;
    }
    return fn(commandBuffer, coverageReductionMode);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetCoverageToColorEnableNV(VkCommandBuffer                             commandBuffer, VkBool32                                    coverageToColorEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    coverageToColorEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetCoverageToColorEnableNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetCoverageToColorEnableNV\n");
        return;
    }
    return fn(commandBuffer, coverageToColorEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetCoverageToColorLocationNV(VkCommandBuffer                             commandBuffer, uint32_t                                    coverageToColorLocation) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    coverageToColorLocation);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetCoverageToColorLocationNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetCoverageToColorLocationNV\n");
        return;
    }
    return fn(commandBuffer, coverageToColorLocation);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetCullMode(VkCommandBuffer                             commandBuffer, VkCullModeFlags                             cullMode) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkCullModeFlags                             cullMode);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetCullMode"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetCullMode\n");
        return;
    }
    return fn(commandBuffer, cullMode);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetCullModeEXT(VkCommandBuffer                             commandBuffer, VkCullModeFlags                             cullMode) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkCullModeFlags                             cullMode);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetCullModeEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetCullModeEXT\n");
        return;
    }
    return fn(commandBuffer, cullMode);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetDepthBias(VkCommandBuffer                             commandBuffer, float                                       depthBiasConstantFactor, float                                       depthBiasClamp, float                                       depthBiasSlopeFactor) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, float                                       depthBiasConstantFactor, float                                       depthBiasClamp, float                                       depthBiasSlopeFactor);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetDepthBias"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetDepthBias\n");
        return;
    }
    return fn(commandBuffer, depthBiasConstantFactor, depthBiasClamp, depthBiasSlopeFactor);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetDepthBias2EXT(VkCommandBuffer                             commandBuffer, const VkDepthBiasInfoEXT*                   pDepthBiasInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkDepthBiasInfoEXT*                   pDepthBiasInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetDepthBias2EXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetDepthBias2EXT\n");
        return;
    }
    return fn(commandBuffer, pDepthBiasInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetDepthBiasEnable(VkCommandBuffer                             commandBuffer, VkBool32                                    depthBiasEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    depthBiasEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetDepthBiasEnable"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetDepthBiasEnable\n");
        return;
    }
    return fn(commandBuffer, depthBiasEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetDepthBiasEnableEXT(VkCommandBuffer                             commandBuffer, VkBool32                                    depthBiasEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    depthBiasEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetDepthBiasEnableEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetDepthBiasEnableEXT\n");
        return;
    }
    return fn(commandBuffer, depthBiasEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetDepthBounds(VkCommandBuffer                             commandBuffer, float                                       minDepthBounds, float                                       maxDepthBounds) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, float                                       minDepthBounds, float                                       maxDepthBounds);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetDepthBounds"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetDepthBounds\n");
        return;
    }
    return fn(commandBuffer, minDepthBounds, maxDepthBounds);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetDepthBoundsTestEnable(VkCommandBuffer                             commandBuffer, VkBool32                                    depthBoundsTestEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    depthBoundsTestEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetDepthBoundsTestEnable"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetDepthBoundsTestEnable\n");
        return;
    }
    return fn(commandBuffer, depthBoundsTestEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetDepthBoundsTestEnableEXT(VkCommandBuffer                             commandBuffer, VkBool32                                    depthBoundsTestEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    depthBoundsTestEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetDepthBoundsTestEnableEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetDepthBoundsTestEnableEXT\n");
        return;
    }
    return fn(commandBuffer, depthBoundsTestEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetDepthClampEnableEXT(VkCommandBuffer                             commandBuffer, VkBool32                                    depthClampEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    depthClampEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetDepthClampEnableEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetDepthClampEnableEXT\n");
        return;
    }
    return fn(commandBuffer, depthClampEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetDepthClipEnableEXT(VkCommandBuffer                             commandBuffer, VkBool32                                    depthClipEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    depthClipEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetDepthClipEnableEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetDepthClipEnableEXT\n");
        return;
    }
    return fn(commandBuffer, depthClipEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetDepthClipNegativeOneToOneEXT(VkCommandBuffer                             commandBuffer, VkBool32                                    negativeOneToOne) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    negativeOneToOne);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetDepthClipNegativeOneToOneEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetDepthClipNegativeOneToOneEXT\n");
        return;
    }
    return fn(commandBuffer, negativeOneToOne);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetDepthCompareOp(VkCommandBuffer                             commandBuffer, VkCompareOp                                 depthCompareOp) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkCompareOp                                 depthCompareOp);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetDepthCompareOp"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetDepthCompareOp\n");
        return;
    }
    return fn(commandBuffer, depthCompareOp);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetDepthCompareOpEXT(VkCommandBuffer                             commandBuffer, VkCompareOp                                 depthCompareOp) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkCompareOp                                 depthCompareOp);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetDepthCompareOpEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetDepthCompareOpEXT\n");
        return;
    }
    return fn(commandBuffer, depthCompareOp);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetDepthTestEnable(VkCommandBuffer                             commandBuffer, VkBool32                                    depthTestEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    depthTestEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetDepthTestEnable"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetDepthTestEnable\n");
        return;
    }
    return fn(commandBuffer, depthTestEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetDepthTestEnableEXT(VkCommandBuffer                             commandBuffer, VkBool32                                    depthTestEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    depthTestEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetDepthTestEnableEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetDepthTestEnableEXT\n");
        return;
    }
    return fn(commandBuffer, depthTestEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetDepthWriteEnable(VkCommandBuffer                             commandBuffer, VkBool32                                    depthWriteEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    depthWriteEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetDepthWriteEnable"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetDepthWriteEnable\n");
        return;
    }
    return fn(commandBuffer, depthWriteEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetDepthWriteEnableEXT(VkCommandBuffer                             commandBuffer, VkBool32                                    depthWriteEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    depthWriteEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetDepthWriteEnableEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetDepthWriteEnableEXT\n");
        return;
    }
    return fn(commandBuffer, depthWriteEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetDescriptorBufferOffsets2EXT(VkCommandBuffer                             commandBuffer, const VkSetDescriptorBufferOffsetsInfoEXT*  pSetDescriptorBufferOffsetsInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkSetDescriptorBufferOffsetsInfoEXT*  pSetDescriptorBufferOffsetsInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetDescriptorBufferOffsets2EXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetDescriptorBufferOffsets2EXT\n");
        return;
    }
    return fn(commandBuffer, pSetDescriptorBufferOffsetsInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetDescriptorBufferOffsetsEXT(VkCommandBuffer                             commandBuffer, VkPipelineBindPoint                         pipelineBindPoint, VkPipelineLayout                            layout, uint32_t                                    firstSet, uint32_t                                    setCount, const uint32_t*                             pBufferIndices, const VkDeviceSize*                         pOffsets) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkPipelineBindPoint                         pipelineBindPoint, VkPipelineLayout                            layout, uint32_t                                    firstSet, uint32_t                                    setCount, const uint32_t*                             pBufferIndices, const VkDeviceSize*                         pOffsets);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetDescriptorBufferOffsetsEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetDescriptorBufferOffsetsEXT\n");
        return;
    }
    return fn(commandBuffer, pipelineBindPoint, layout, firstSet, setCount, pBufferIndices, pOffsets);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetDeviceMask(VkCommandBuffer                             commandBuffer, uint32_t                                    deviceMask) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    deviceMask);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetDeviceMask"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetDeviceMask\n");
        return;
    }
    return fn(commandBuffer, deviceMask);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetDeviceMaskKHR(VkCommandBuffer                             commandBuffer, uint32_t                                    deviceMask) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    deviceMask);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetDeviceMaskKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetDeviceMaskKHR\n");
        return;
    }
    return fn(commandBuffer, deviceMask);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetDiscardRectangleEXT(VkCommandBuffer                             commandBuffer, uint32_t                                    firstDiscardRectangle, uint32_t                                    discardRectangleCount, const VkRect2D*                             pDiscardRectangles) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    firstDiscardRectangle, uint32_t                                    discardRectangleCount, const VkRect2D*                             pDiscardRectangles);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetDiscardRectangleEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetDiscardRectangleEXT\n");
        return;
    }
    return fn(commandBuffer, firstDiscardRectangle, discardRectangleCount, pDiscardRectangles);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetDiscardRectangleEnableEXT(VkCommandBuffer                             commandBuffer, VkBool32                                    discardRectangleEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    discardRectangleEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetDiscardRectangleEnableEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetDiscardRectangleEnableEXT\n");
        return;
    }
    return fn(commandBuffer, discardRectangleEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetDiscardRectangleModeEXT(VkCommandBuffer                             commandBuffer, VkDiscardRectangleModeEXT                   discardRectangleMode) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkDiscardRectangleModeEXT                   discardRectangleMode);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetDiscardRectangleModeEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetDiscardRectangleModeEXT\n");
        return;
    }
    return fn(commandBuffer, discardRectangleMode);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetEvent(VkCommandBuffer                             commandBuffer, VkEvent                                     event, VkPipelineStageFlags                        stageMask) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkEvent                                     event, VkPipelineStageFlags                        stageMask);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetEvent"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetEvent\n");
        return;
    }
    return fn(commandBuffer, event, stageMask);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetEvent2(VkCommandBuffer                             commandBuffer, VkEvent                                     event, const VkDependencyInfo*                     pDependencyInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkEvent                                     event, const VkDependencyInfo*                     pDependencyInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetEvent2"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetEvent2\n");
        return;
    }
    return fn(commandBuffer, event, pDependencyInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetEvent2KHR(VkCommandBuffer                             commandBuffer, VkEvent                                     event, const VkDependencyInfo*                     pDependencyInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkEvent                                     event, const VkDependencyInfo*                     pDependencyInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetEvent2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetEvent2KHR\n");
        return;
    }
    return fn(commandBuffer, event, pDependencyInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetExclusiveScissorEnableNV(VkCommandBuffer                             commandBuffer, uint32_t                                    firstExclusiveScissor, uint32_t                                    exclusiveScissorCount, const VkBool32*                             pExclusiveScissorEnables) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    firstExclusiveScissor, uint32_t                                    exclusiveScissorCount, const VkBool32*                             pExclusiveScissorEnables);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetExclusiveScissorEnableNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetExclusiveScissorEnableNV\n");
        return;
    }
    return fn(commandBuffer, firstExclusiveScissor, exclusiveScissorCount, pExclusiveScissorEnables);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetExclusiveScissorNV(VkCommandBuffer                             commandBuffer, uint32_t                                    firstExclusiveScissor, uint32_t                                    exclusiveScissorCount, const VkRect2D*                             pExclusiveScissors) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    firstExclusiveScissor, uint32_t                                    exclusiveScissorCount, const VkRect2D*                             pExclusiveScissors);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetExclusiveScissorNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetExclusiveScissorNV\n");
        return;
    }
    return fn(commandBuffer, firstExclusiveScissor, exclusiveScissorCount, pExclusiveScissors);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetExtraPrimitiveOverestimationSizeEXT(VkCommandBuffer                             commandBuffer, float                                       extraPrimitiveOverestimationSize) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, float                                       extraPrimitiveOverestimationSize);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetExtraPrimitiveOverestimationSizeEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetExtraPrimitiveOverestimationSizeEXT\n");
        return;
    }
    return fn(commandBuffer, extraPrimitiveOverestimationSize);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetFragmentShadingRateEnumNV(VkCommandBuffer                             commandBuffer, VkFragmentShadingRateNV                     shadingRate, const VkFragmentShadingRateCombinerOpKHR    combinerOps[2]) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkFragmentShadingRateNV                     shadingRate, const VkFragmentShadingRateCombinerOpKHR    combinerOps[2]);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetFragmentShadingRateEnumNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetFragmentShadingRateEnumNV\n");
        return;
    }
    return fn(commandBuffer, shadingRate, combinerOps);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetFragmentShadingRateKHR(VkCommandBuffer                             commandBuffer, const VkExtent2D*                           pFragmentSize, const VkFragmentShadingRateCombinerOpKHR    combinerOps[2]) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkExtent2D*                           pFragmentSize, const VkFragmentShadingRateCombinerOpKHR    combinerOps[2]);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetFragmentShadingRateKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetFragmentShadingRateKHR\n");
        return;
    }
    return fn(commandBuffer, pFragmentSize, combinerOps);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetFrontFace(VkCommandBuffer                             commandBuffer, VkFrontFace                                 frontFace) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkFrontFace                                 frontFace);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetFrontFace"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetFrontFace\n");
        return;
    }
    return fn(commandBuffer, frontFace);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetFrontFaceEXT(VkCommandBuffer                             commandBuffer, VkFrontFace                                 frontFace) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkFrontFace                                 frontFace);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetFrontFaceEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetFrontFaceEXT\n");
        return;
    }
    return fn(commandBuffer, frontFace);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetLineRasterizationModeEXT(VkCommandBuffer                             commandBuffer, VkLineRasterizationModeEXT                  lineRasterizationMode) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkLineRasterizationModeEXT                  lineRasterizationMode);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetLineRasterizationModeEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetLineRasterizationModeEXT\n");
        return;
    }
    return fn(commandBuffer, lineRasterizationMode);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetLineStippleEXT(VkCommandBuffer                             commandBuffer, uint32_t                                    lineStippleFactor, uint16_t                                    lineStipplePattern) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    lineStippleFactor, uint16_t                                    lineStipplePattern);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetLineStippleEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetLineStippleEXT\n");
        return;
    }
    return fn(commandBuffer, lineStippleFactor, lineStipplePattern);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetLineStippleEnableEXT(VkCommandBuffer                             commandBuffer, VkBool32                                    stippledLineEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    stippledLineEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetLineStippleEnableEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetLineStippleEnableEXT\n");
        return;
    }
    return fn(commandBuffer, stippledLineEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetLineWidth(VkCommandBuffer                             commandBuffer, float                                       lineWidth) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, float                                       lineWidth);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetLineWidth"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetLineWidth\n");
        return;
    }
    return fn(commandBuffer, lineWidth);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetLogicOpEXT(VkCommandBuffer                             commandBuffer, VkLogicOp                                   logicOp) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkLogicOp                                   logicOp);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetLogicOpEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetLogicOpEXT\n");
        return;
    }
    return fn(commandBuffer, logicOp);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetLogicOpEnableEXT(VkCommandBuffer                             commandBuffer, VkBool32                                    logicOpEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    logicOpEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetLogicOpEnableEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetLogicOpEnableEXT\n");
        return;
    }
    return fn(commandBuffer, logicOpEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetPatchControlPointsEXT(VkCommandBuffer                             commandBuffer, uint32_t                                    patchControlPoints) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    patchControlPoints);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetPatchControlPointsEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetPatchControlPointsEXT\n");
        return;
    }
    return fn(commandBuffer, patchControlPoints);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCmdSetPerformanceMarkerINTEL(VkCommandBuffer                             commandBuffer, const VkPerformanceMarkerInfoINTEL*         pMarkerInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkPerformanceMarkerInfoINTEL*         pMarkerInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetPerformanceMarkerINTEL"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetPerformanceMarkerINTEL\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(commandBuffer, pMarkerInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCmdSetPerformanceMarkerINTEL -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCmdSetPerformanceOverrideINTEL(VkCommandBuffer                             commandBuffer, const VkPerformanceOverrideInfoINTEL*       pOverrideInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkPerformanceOverrideInfoINTEL*       pOverrideInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetPerformanceOverrideINTEL"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetPerformanceOverrideINTEL\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(commandBuffer, pOverrideInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCmdSetPerformanceOverrideINTEL -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCmdSetPerformanceStreamMarkerINTEL(VkCommandBuffer                             commandBuffer, const VkPerformanceStreamMarkerInfoINTEL*   pMarkerInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkPerformanceStreamMarkerInfoINTEL*   pMarkerInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetPerformanceStreamMarkerINTEL"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetPerformanceStreamMarkerINTEL\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(commandBuffer, pMarkerInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCmdSetPerformanceStreamMarkerINTEL -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetPolygonModeEXT(VkCommandBuffer                             commandBuffer, VkPolygonMode                               polygonMode) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkPolygonMode                               polygonMode);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetPolygonModeEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetPolygonModeEXT\n");
        return;
    }
    return fn(commandBuffer, polygonMode);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetPrimitiveRestartEnable(VkCommandBuffer                             commandBuffer, VkBool32                                    primitiveRestartEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    primitiveRestartEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetPrimitiveRestartEnable"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetPrimitiveRestartEnable\n");
        return;
    }
    return fn(commandBuffer, primitiveRestartEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetPrimitiveRestartEnableEXT(VkCommandBuffer                             commandBuffer, VkBool32                                    primitiveRestartEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    primitiveRestartEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetPrimitiveRestartEnableEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetPrimitiveRestartEnableEXT\n");
        return;
    }
    return fn(commandBuffer, primitiveRestartEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetPrimitiveTopology(VkCommandBuffer                             commandBuffer, VkPrimitiveTopology                         primitiveTopology) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkPrimitiveTopology                         primitiveTopology);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetPrimitiveTopology"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetPrimitiveTopology\n");
        return;
    }
    return fn(commandBuffer, primitiveTopology);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetPrimitiveTopologyEXT(VkCommandBuffer                             commandBuffer, VkPrimitiveTopology                         primitiveTopology) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkPrimitiveTopology                         primitiveTopology);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetPrimitiveTopologyEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetPrimitiveTopologyEXT\n");
        return;
    }
    return fn(commandBuffer, primitiveTopology);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetProvokingVertexModeEXT(VkCommandBuffer                             commandBuffer, VkProvokingVertexModeEXT                    provokingVertexMode) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkProvokingVertexModeEXT                    provokingVertexMode);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetProvokingVertexModeEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetProvokingVertexModeEXT\n");
        return;
    }
    return fn(commandBuffer, provokingVertexMode);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetRasterizationSamplesEXT(VkCommandBuffer                             commandBuffer, VkSampleCountFlagBits                       rasterizationSamples) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkSampleCountFlagBits                       rasterizationSamples);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetRasterizationSamplesEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetRasterizationSamplesEXT\n");
        return;
    }
    return fn(commandBuffer, rasterizationSamples);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetRasterizationStreamEXT(VkCommandBuffer                             commandBuffer, uint32_t                                    rasterizationStream) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    rasterizationStream);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetRasterizationStreamEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetRasterizationStreamEXT\n");
        return;
    }
    return fn(commandBuffer, rasterizationStream);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetRasterizerDiscardEnable(VkCommandBuffer                             commandBuffer, VkBool32                                    rasterizerDiscardEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    rasterizerDiscardEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetRasterizerDiscardEnable"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetRasterizerDiscardEnable\n");
        return;
    }
    return fn(commandBuffer, rasterizerDiscardEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetRasterizerDiscardEnableEXT(VkCommandBuffer                             commandBuffer, VkBool32                                    rasterizerDiscardEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    rasterizerDiscardEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetRasterizerDiscardEnableEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetRasterizerDiscardEnableEXT\n");
        return;
    }
    return fn(commandBuffer, rasterizerDiscardEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetRayTracingPipelineStackSizeKHR(VkCommandBuffer                             commandBuffer, uint32_t                                    pipelineStackSize) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    pipelineStackSize);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetRayTracingPipelineStackSizeKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetRayTracingPipelineStackSizeKHR\n");
        return;
    }
    return fn(commandBuffer, pipelineStackSize);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetRepresentativeFragmentTestEnableNV(VkCommandBuffer                             commandBuffer, VkBool32                                    representativeFragmentTestEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    representativeFragmentTestEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetRepresentativeFragmentTestEnableNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetRepresentativeFragmentTestEnableNV\n");
        return;
    }
    return fn(commandBuffer, representativeFragmentTestEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetSampleLocationsEXT(VkCommandBuffer                             commandBuffer, const VkSampleLocationsInfoEXT*             pSampleLocationsInfo) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkSampleLocationsInfoEXT*             pSampleLocationsInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetSampleLocationsEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetSampleLocationsEXT\n");
        return;
    }
    return fn(commandBuffer, pSampleLocationsInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetSampleLocationsEnableEXT(VkCommandBuffer                             commandBuffer, VkBool32                                    sampleLocationsEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    sampleLocationsEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetSampleLocationsEnableEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetSampleLocationsEnableEXT\n");
        return;
    }
    return fn(commandBuffer, sampleLocationsEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetSampleMaskEXT(VkCommandBuffer                             commandBuffer, VkSampleCountFlagBits                       samples, const VkSampleMask*                         pSampleMask) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkSampleCountFlagBits                       samples, const VkSampleMask*                         pSampleMask);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetSampleMaskEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetSampleMaskEXT\n");
        return;
    }
    return fn(commandBuffer, samples, pSampleMask);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetScissor(VkCommandBuffer                             commandBuffer, uint32_t                                    firstScissor, uint32_t                                    scissorCount, const VkRect2D*                             pScissors) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    firstScissor, uint32_t                                    scissorCount, const VkRect2D*                             pScissors);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetScissor"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetScissor\n");
        return;
    }
    return fn(commandBuffer, firstScissor, scissorCount, pScissors);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetScissorWithCount(VkCommandBuffer                             commandBuffer, uint32_t                                    scissorCount, const VkRect2D*                             pScissors) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    scissorCount, const VkRect2D*                             pScissors);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetScissorWithCount"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetScissorWithCount\n");
        return;
    }
    return fn(commandBuffer, scissorCount, pScissors);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetScissorWithCountEXT(VkCommandBuffer                             commandBuffer, uint32_t                                    scissorCount, const VkRect2D*                             pScissors) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    scissorCount, const VkRect2D*                             pScissors);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetScissorWithCountEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetScissorWithCountEXT\n");
        return;
    }
    return fn(commandBuffer, scissorCount, pScissors);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetShadingRateImageEnableNV(VkCommandBuffer                             commandBuffer, VkBool32                                    shadingRateImageEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    shadingRateImageEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetShadingRateImageEnableNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetShadingRateImageEnableNV\n");
        return;
    }
    return fn(commandBuffer, shadingRateImageEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetStencilCompareMask(VkCommandBuffer                             commandBuffer, VkStencilFaceFlags                          faceMask, uint32_t                                    compareMask) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkStencilFaceFlags                          faceMask, uint32_t                                    compareMask);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetStencilCompareMask"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetStencilCompareMask\n");
        return;
    }
    return fn(commandBuffer, faceMask, compareMask);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetStencilOp(VkCommandBuffer                             commandBuffer, VkStencilFaceFlags                          faceMask, VkStencilOp                                 failOp, VkStencilOp                                 passOp, VkStencilOp                                 depthFailOp, VkCompareOp                                 compareOp) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkStencilFaceFlags                          faceMask, VkStencilOp                                 failOp, VkStencilOp                                 passOp, VkStencilOp                                 depthFailOp, VkCompareOp                                 compareOp);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetStencilOp"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetStencilOp\n");
        return;
    }
    return fn(commandBuffer, faceMask, failOp, passOp, depthFailOp, compareOp);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetStencilOpEXT(VkCommandBuffer                             commandBuffer, VkStencilFaceFlags                          faceMask, VkStencilOp                                 failOp, VkStencilOp                                 passOp, VkStencilOp                                 depthFailOp, VkCompareOp                                 compareOp) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkStencilFaceFlags                          faceMask, VkStencilOp                                 failOp, VkStencilOp                                 passOp, VkStencilOp                                 depthFailOp, VkCompareOp                                 compareOp);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetStencilOpEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetStencilOpEXT\n");
        return;
    }
    return fn(commandBuffer, faceMask, failOp, passOp, depthFailOp, compareOp);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetStencilReference(VkCommandBuffer                             commandBuffer, VkStencilFaceFlags                          faceMask, uint32_t                                    reference) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkStencilFaceFlags                          faceMask, uint32_t                                    reference);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetStencilReference"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetStencilReference\n");
        return;
    }
    return fn(commandBuffer, faceMask, reference);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetStencilTestEnable(VkCommandBuffer                             commandBuffer, VkBool32                                    stencilTestEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    stencilTestEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetStencilTestEnable"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetStencilTestEnable\n");
        return;
    }
    return fn(commandBuffer, stencilTestEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetStencilTestEnableEXT(VkCommandBuffer                             commandBuffer, VkBool32                                    stencilTestEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    stencilTestEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetStencilTestEnableEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetStencilTestEnableEXT\n");
        return;
    }
    return fn(commandBuffer, stencilTestEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetStencilWriteMask(VkCommandBuffer                             commandBuffer, VkStencilFaceFlags                          faceMask, uint32_t                                    writeMask) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkStencilFaceFlags                          faceMask, uint32_t                                    writeMask);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetStencilWriteMask"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetStencilWriteMask\n");
        return;
    }
    return fn(commandBuffer, faceMask, writeMask);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetTessellationDomainOriginEXT(VkCommandBuffer                             commandBuffer, VkTessellationDomainOrigin                  domainOrigin) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkTessellationDomainOrigin                  domainOrigin);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetTessellationDomainOriginEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetTessellationDomainOriginEXT\n");
        return;
    }
    return fn(commandBuffer, domainOrigin);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetVertexInputEXT(VkCommandBuffer                             commandBuffer, uint32_t                                    vertexBindingDescriptionCount, const VkVertexInputBindingDescription2EXT*  pVertexBindingDescriptions, uint32_t                                    vertexAttributeDescriptionCount, const VkVertexInputAttributeDescription2EXT* pVertexAttributeDescriptions) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    vertexBindingDescriptionCount, const VkVertexInputBindingDescription2EXT*  pVertexBindingDescriptions, uint32_t                                    vertexAttributeDescriptionCount, const VkVertexInputAttributeDescription2EXT* pVertexAttributeDescriptions);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetVertexInputEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetVertexInputEXT\n");
        return;
    }
    return fn(commandBuffer, vertexBindingDescriptionCount, pVertexBindingDescriptions, vertexAttributeDescriptionCount, pVertexAttributeDescriptions);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetViewport(VkCommandBuffer                             commandBuffer, uint32_t                                    firstViewport, uint32_t                                    viewportCount, const VkViewport*                           pViewports) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    firstViewport, uint32_t                                    viewportCount, const VkViewport*                           pViewports);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetViewport"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetViewport\n");
        return;
    }
    return fn(commandBuffer, firstViewport, viewportCount, pViewports);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetViewportShadingRatePaletteNV(VkCommandBuffer                             commandBuffer, uint32_t                                    firstViewport, uint32_t                                    viewportCount, const VkShadingRatePaletteNV*               pShadingRatePalettes) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    firstViewport, uint32_t                                    viewportCount, const VkShadingRatePaletteNV*               pShadingRatePalettes);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetViewportShadingRatePaletteNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetViewportShadingRatePaletteNV\n");
        return;
    }
    return fn(commandBuffer, firstViewport, viewportCount, pShadingRatePalettes);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetViewportSwizzleNV(VkCommandBuffer                             commandBuffer, uint32_t                                    firstViewport, uint32_t                                    viewportCount, const VkViewportSwizzleNV*                  pViewportSwizzles) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    firstViewport, uint32_t                                    viewportCount, const VkViewportSwizzleNV*                  pViewportSwizzles);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetViewportSwizzleNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetViewportSwizzleNV\n");
        return;
    }
    return fn(commandBuffer, firstViewport, viewportCount, pViewportSwizzles);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetViewportWScalingEnableNV(VkCommandBuffer                             commandBuffer, VkBool32                                    viewportWScalingEnable) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBool32                                    viewportWScalingEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetViewportWScalingEnableNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetViewportWScalingEnableNV\n");
        return;
    }
    return fn(commandBuffer, viewportWScalingEnable);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetViewportWScalingNV(VkCommandBuffer                             commandBuffer, uint32_t                                    firstViewport, uint32_t                                    viewportCount, const VkViewportWScalingNV*                 pViewportWScalings) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    firstViewport, uint32_t                                    viewportCount, const VkViewportWScalingNV*                 pViewportWScalings);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetViewportWScalingNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetViewportWScalingNV\n");
        return;
    }
    return fn(commandBuffer, firstViewport, viewportCount, pViewportWScalings);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetViewportWithCount(VkCommandBuffer                             commandBuffer, uint32_t                                    viewportCount, const VkViewport*                           pViewports) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    viewportCount, const VkViewport*                           pViewports);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetViewportWithCount"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetViewportWithCount\n");
        return;
    }
    return fn(commandBuffer, viewportCount, pViewports);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSetViewportWithCountEXT(VkCommandBuffer                             commandBuffer, uint32_t                                    viewportCount, const VkViewport*                           pViewports) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    viewportCount, const VkViewport*                           pViewports);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSetViewportWithCountEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSetViewportWithCountEXT\n");
        return;
    }
    return fn(commandBuffer, viewportCount, pViewports);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdSubpassShadingHUAWEI(VkCommandBuffer                             commandBuffer) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdSubpassShadingHUAWEI"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdSubpassShadingHUAWEI\n");
        return;
    }
    return fn(commandBuffer);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdTraceRaysIndirect2KHR(VkCommandBuffer                             commandBuffer, VkDeviceAddress                             indirectDeviceAddress) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkDeviceAddress                             indirectDeviceAddress);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdTraceRaysIndirect2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdTraceRaysIndirect2KHR\n");
        return;
    }
    return fn(commandBuffer, indirectDeviceAddress);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdTraceRaysIndirectKHR(VkCommandBuffer                             commandBuffer, const VkStridedDeviceAddressRegionKHR*      pRaygenShaderBindingTable, const VkStridedDeviceAddressRegionKHR*      pMissShaderBindingTable, const VkStridedDeviceAddressRegionKHR*      pHitShaderBindingTable, const VkStridedDeviceAddressRegionKHR*      pCallableShaderBindingTable, VkDeviceAddress                             indirectDeviceAddress) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkStridedDeviceAddressRegionKHR*      pRaygenShaderBindingTable, const VkStridedDeviceAddressRegionKHR*      pMissShaderBindingTable, const VkStridedDeviceAddressRegionKHR*      pHitShaderBindingTable, const VkStridedDeviceAddressRegionKHR*      pCallableShaderBindingTable, VkDeviceAddress                             indirectDeviceAddress);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdTraceRaysIndirectKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdTraceRaysIndirectKHR\n");
        return;
    }
    return fn(commandBuffer, pRaygenShaderBindingTable, pMissShaderBindingTable, pHitShaderBindingTable, pCallableShaderBindingTable, indirectDeviceAddress);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdTraceRaysKHR(VkCommandBuffer                             commandBuffer, const VkStridedDeviceAddressRegionKHR*      pRaygenShaderBindingTable, const VkStridedDeviceAddressRegionKHR*      pMissShaderBindingTable, const VkStridedDeviceAddressRegionKHR*      pHitShaderBindingTable, const VkStridedDeviceAddressRegionKHR*      pCallableShaderBindingTable, uint32_t                                    width, uint32_t                                    height, uint32_t                                    depth) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, const VkStridedDeviceAddressRegionKHR*      pRaygenShaderBindingTable, const VkStridedDeviceAddressRegionKHR*      pMissShaderBindingTable, const VkStridedDeviceAddressRegionKHR*      pHitShaderBindingTable, const VkStridedDeviceAddressRegionKHR*      pCallableShaderBindingTable, uint32_t                                    width, uint32_t                                    height, uint32_t                                    depth);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdTraceRaysKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdTraceRaysKHR\n");
        return;
    }
    return fn(commandBuffer, pRaygenShaderBindingTable, pMissShaderBindingTable, pHitShaderBindingTable, pCallableShaderBindingTable, width, height, depth);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdTraceRaysNV(VkCommandBuffer                             commandBuffer, VkBuffer                                    raygenShaderBindingTableBuffer, VkDeviceSize                                raygenShaderBindingOffset, VkBuffer                                    missShaderBindingTableBuffer, VkDeviceSize                                missShaderBindingOffset, VkDeviceSize                                missShaderBindingStride, VkBuffer                                    hitShaderBindingTableBuffer, VkDeviceSize                                hitShaderBindingOffset, VkDeviceSize                                hitShaderBindingStride, VkBuffer                                    callableShaderBindingTableBuffer, VkDeviceSize                                callableShaderBindingOffset, VkDeviceSize                                callableShaderBindingStride, uint32_t                                    width, uint32_t                                    height, uint32_t                                    depth) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBuffer                                    raygenShaderBindingTableBuffer, VkDeviceSize                                raygenShaderBindingOffset, VkBuffer                                    missShaderBindingTableBuffer, VkDeviceSize                                missShaderBindingOffset, VkDeviceSize                                missShaderBindingStride, VkBuffer                                    hitShaderBindingTableBuffer, VkDeviceSize                                hitShaderBindingOffset, VkDeviceSize                                hitShaderBindingStride, VkBuffer                                    callableShaderBindingTableBuffer, VkDeviceSize                                callableShaderBindingOffset, VkDeviceSize                                callableShaderBindingStride, uint32_t                                    width, uint32_t                                    height, uint32_t                                    depth);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdTraceRaysNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdTraceRaysNV\n");
        return;
    }
    return fn(commandBuffer, raygenShaderBindingTableBuffer, raygenShaderBindingOffset, missShaderBindingTableBuffer, missShaderBindingOffset, missShaderBindingStride, hitShaderBindingTableBuffer, hitShaderBindingOffset, hitShaderBindingStride, callableShaderBindingTableBuffer, callableShaderBindingOffset, callableShaderBindingStride, width, height, depth);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdUpdateBuffer(VkCommandBuffer                             commandBuffer, VkBuffer                                    dstBuffer, VkDeviceSize                                dstOffset, VkDeviceSize                                dataSize, const void*                                 pData) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkBuffer                                    dstBuffer, VkDeviceSize                                dstOffset, VkDeviceSize                                dataSize, const void*                                 pData);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdUpdateBuffer"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdUpdateBuffer\n");
        return;
    }
    return fn(commandBuffer, dstBuffer, dstOffset, dataSize, pData);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdUpdatePipelineIndirectBufferNV(VkCommandBuffer                             commandBuffer, VkPipelineBindPoint                         pipelineBindPoint, VkPipeline                                  pipeline) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkPipelineBindPoint                         pipelineBindPoint, VkPipeline                                  pipeline);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdUpdatePipelineIndirectBufferNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdUpdatePipelineIndirectBufferNV\n");
        return;
    }
    return fn(commandBuffer, pipelineBindPoint, pipeline);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdWaitEvents(VkCommandBuffer                             commandBuffer, uint32_t                                    eventCount, const VkEvent*                              pEvents, VkPipelineStageFlags                        srcStageMask, VkPipelineStageFlags                        dstStageMask, uint32_t                                    memoryBarrierCount, const VkMemoryBarrier*                      pMemoryBarriers, uint32_t                                    bufferMemoryBarrierCount, const VkBufferMemoryBarrier*                pBufferMemoryBarriers, uint32_t                                    imageMemoryBarrierCount, const VkImageMemoryBarrier*                 pImageMemoryBarriers) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    eventCount, const VkEvent*                              pEvents, VkPipelineStageFlags                        srcStageMask, VkPipelineStageFlags                        dstStageMask, uint32_t                                    memoryBarrierCount, const VkMemoryBarrier*                      pMemoryBarriers, uint32_t                                    bufferMemoryBarrierCount, const VkBufferMemoryBarrier*                pBufferMemoryBarriers, uint32_t                                    imageMemoryBarrierCount, const VkImageMemoryBarrier*                 pImageMemoryBarriers);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdWaitEvents"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdWaitEvents\n");
        return;
    }
    return fn(commandBuffer, eventCount, pEvents, srcStageMask, dstStageMask, memoryBarrierCount, pMemoryBarriers, bufferMemoryBarrierCount, pBufferMemoryBarriers, imageMemoryBarrierCount, pImageMemoryBarriers);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdWaitEvents2(VkCommandBuffer                             commandBuffer, uint32_t                                    eventCount, const VkEvent*                              pEvents, const VkDependencyInfo*                     pDependencyInfos) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    eventCount, const VkEvent*                              pEvents, const VkDependencyInfo*                     pDependencyInfos);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdWaitEvents2"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdWaitEvents2\n");
        return;
    }
    return fn(commandBuffer, eventCount, pEvents, pDependencyInfos);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdWaitEvents2KHR(VkCommandBuffer                             commandBuffer, uint32_t                                    eventCount, const VkEvent*                              pEvents, const VkDependencyInfo*                     pDependencyInfos) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    eventCount, const VkEvent*                              pEvents, const VkDependencyInfo*                     pDependencyInfos);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdWaitEvents2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdWaitEvents2KHR\n");
        return;
    }
    return fn(commandBuffer, eventCount, pEvents, pDependencyInfos);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdWriteAccelerationStructuresPropertiesKHR(VkCommandBuffer                             commandBuffer, uint32_t                                    accelerationStructureCount, const VkAccelerationStructureKHR*           pAccelerationStructures, VkQueryType                                 queryType, VkQueryPool                                 queryPool, uint32_t                                    firstQuery) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    accelerationStructureCount, const VkAccelerationStructureKHR*           pAccelerationStructures, VkQueryType                                 queryType, VkQueryPool                                 queryPool, uint32_t                                    firstQuery);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdWriteAccelerationStructuresPropertiesKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdWriteAccelerationStructuresPropertiesKHR\n");
        return;
    }
    return fn(commandBuffer, accelerationStructureCount, pAccelerationStructures, queryType, queryPool, firstQuery);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdWriteAccelerationStructuresPropertiesNV(VkCommandBuffer                             commandBuffer, uint32_t                                    accelerationStructureCount, const VkAccelerationStructureNV*            pAccelerationStructures, VkQueryType                                 queryType, VkQueryPool                                 queryPool, uint32_t                                    firstQuery) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    accelerationStructureCount, const VkAccelerationStructureNV*            pAccelerationStructures, VkQueryType                                 queryType, VkQueryPool                                 queryPool, uint32_t                                    firstQuery);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdWriteAccelerationStructuresPropertiesNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdWriteAccelerationStructuresPropertiesNV\n");
        return;
    }
    return fn(commandBuffer, accelerationStructureCount, pAccelerationStructures, queryType, queryPool, firstQuery);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdWriteBufferMarker2AMD(VkCommandBuffer                             commandBuffer, VkPipelineStageFlags2                       stage, VkBuffer                                    dstBuffer, VkDeviceSize                                dstOffset, uint32_t                                    marker) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkPipelineStageFlags2                       stage, VkBuffer                                    dstBuffer, VkDeviceSize                                dstOffset, uint32_t                                    marker);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdWriteBufferMarker2AMD"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdWriteBufferMarker2AMD\n");
        return;
    }
    return fn(commandBuffer, stage, dstBuffer, dstOffset, marker);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdWriteBufferMarkerAMD(VkCommandBuffer                             commandBuffer, VkPipelineStageFlagBits                     pipelineStage, VkBuffer                                    dstBuffer, VkDeviceSize                                dstOffset, uint32_t                                    marker) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkPipelineStageFlagBits                     pipelineStage, VkBuffer                                    dstBuffer, VkDeviceSize                                dstOffset, uint32_t                                    marker);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdWriteBufferMarkerAMD"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdWriteBufferMarkerAMD\n");
        return;
    }
    return fn(commandBuffer, pipelineStage, dstBuffer, dstOffset, marker);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdWriteMicromapsPropertiesEXT(VkCommandBuffer                             commandBuffer, uint32_t                                    micromapCount, const VkMicromapEXT*                        pMicromaps, VkQueryType                                 queryType, VkQueryPool                                 queryPool, uint32_t                                    firstQuery) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, uint32_t                                    micromapCount, const VkMicromapEXT*                        pMicromaps, VkQueryType                                 queryType, VkQueryPool                                 queryPool, uint32_t                                    firstQuery);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdWriteMicromapsPropertiesEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdWriteMicromapsPropertiesEXT\n");
        return;
    }
    return fn(commandBuffer, micromapCount, pMicromaps, queryType, queryPool, firstQuery);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdWriteTimestamp(VkCommandBuffer                             commandBuffer, VkPipelineStageFlagBits                     pipelineStage, VkQueryPool                                 queryPool, uint32_t                                    query) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkPipelineStageFlagBits                     pipelineStage, VkQueryPool                                 queryPool, uint32_t                                    query);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdWriteTimestamp"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdWriteTimestamp\n");
        return;
    }
    return fn(commandBuffer, pipelineStage, queryPool, query);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdWriteTimestamp2(VkCommandBuffer                             commandBuffer, VkPipelineStageFlags2                       stage, VkQueryPool                                 queryPool, uint32_t                                    query) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkPipelineStageFlags2                       stage, VkQueryPool                                 queryPool, uint32_t                                    query);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdWriteTimestamp2"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdWriteTimestamp2\n");
        return;
    }
    return fn(commandBuffer, stage, queryPool, query);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkCmdWriteTimestamp2KHR(VkCommandBuffer                             commandBuffer, VkPipelineStageFlags2                       stage, VkQueryPool                                 queryPool, uint32_t                                    query) {
    using Fn = void (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkPipelineStageFlags2                       stage, VkQueryPool                                 queryPool, uint32_t                                    query);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkCmdWriteTimestamp2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCmdWriteTimestamp2KHR\n");
        return;
    }
    return fn(commandBuffer, stage, queryPool, query);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCompileDeferredNV(VkDevice                                    device, VkPipeline                                  pipeline, uint32_t                                    shader) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkPipeline                                  pipeline, uint32_t                                    shader);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCompileDeferredNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCompileDeferredNV\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pipeline, shader);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCompileDeferredNV -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCopyAccelerationStructureKHR(VkDevice                                    device, VkDeferredOperationKHR                      deferredOperation, const VkCopyAccelerationStructureInfoKHR*   pInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkDeferredOperationKHR                      deferredOperation, const VkCopyAccelerationStructureInfoKHR*   pInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCopyAccelerationStructureKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCopyAccelerationStructureKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, deferredOperation, pInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCopyAccelerationStructureKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCopyAccelerationStructureToMemoryKHR(VkDevice                                    device, VkDeferredOperationKHR                      deferredOperation, const VkCopyAccelerationStructureToMemoryInfoKHR* pInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkDeferredOperationKHR                      deferredOperation, const VkCopyAccelerationStructureToMemoryInfoKHR* pInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCopyAccelerationStructureToMemoryKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCopyAccelerationStructureToMemoryKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, deferredOperation, pInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCopyAccelerationStructureToMemoryKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCopyImageToImageEXT(VkDevice                                    device, const VkCopyImageToImageInfoEXT*            pCopyImageToImageInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkCopyImageToImageInfoEXT*            pCopyImageToImageInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCopyImageToImageEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCopyImageToImageEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCopyImageToImageInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCopyImageToImageEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCopyImageToMemoryEXT(VkDevice                                    device, const VkCopyImageToMemoryInfoEXT*           pCopyImageToMemoryInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkCopyImageToMemoryInfoEXT*           pCopyImageToMemoryInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCopyImageToMemoryEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCopyImageToMemoryEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCopyImageToMemoryInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCopyImageToMemoryEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCopyMemoryToAccelerationStructureKHR(VkDevice                                    device, VkDeferredOperationKHR                      deferredOperation, const VkCopyMemoryToAccelerationStructureInfoKHR* pInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkDeferredOperationKHR                      deferredOperation, const VkCopyMemoryToAccelerationStructureInfoKHR* pInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCopyMemoryToAccelerationStructureKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCopyMemoryToAccelerationStructureKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, deferredOperation, pInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCopyMemoryToAccelerationStructureKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCopyMemoryToImageEXT(VkDevice                                    device, const VkCopyMemoryToImageInfoEXT*           pCopyMemoryToImageInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkCopyMemoryToImageInfoEXT*           pCopyMemoryToImageInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCopyMemoryToImageEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCopyMemoryToImageEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCopyMemoryToImageInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCopyMemoryToImageEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCopyMemoryToMicromapEXT(VkDevice                                    device, VkDeferredOperationKHR                      deferredOperation, const VkCopyMemoryToMicromapInfoEXT*        pInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkDeferredOperationKHR                      deferredOperation, const VkCopyMemoryToMicromapInfoEXT*        pInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCopyMemoryToMicromapEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCopyMemoryToMicromapEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, deferredOperation, pInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCopyMemoryToMicromapEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCopyMicromapEXT(VkDevice                                    device, VkDeferredOperationKHR                      deferredOperation, const VkCopyMicromapInfoEXT*                pInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkDeferredOperationKHR                      deferredOperation, const VkCopyMicromapInfoEXT*                pInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCopyMicromapEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCopyMicromapEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, deferredOperation, pInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCopyMicromapEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCopyMicromapToMemoryEXT(VkDevice                                    device, VkDeferredOperationKHR                      deferredOperation, const VkCopyMicromapToMemoryInfoEXT*        pInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkDeferredOperationKHR                      deferredOperation, const VkCopyMicromapToMemoryInfoEXT*        pInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCopyMicromapToMemoryEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCopyMicromapToMemoryEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, deferredOperation, pInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCopyMicromapToMemoryEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateAccelerationStructureKHR(VkDevice                                    device, const VkAccelerationStructureCreateInfoKHR* pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkAccelerationStructureKHR*                 pAccelerationStructure) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkAccelerationStructureCreateInfoKHR* pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkAccelerationStructureKHR*                 pAccelerationStructure);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateAccelerationStructureKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateAccelerationStructureKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pAccelerationStructure);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateAccelerationStructureKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateAccelerationStructureNV(VkDevice                                    device, const VkAccelerationStructureCreateInfoNV*  pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkAccelerationStructureNV*                  pAccelerationStructure) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkAccelerationStructureCreateInfoNV*  pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkAccelerationStructureNV*                  pAccelerationStructure);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateAccelerationStructureNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateAccelerationStructureNV\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pAccelerationStructure);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateAccelerationStructureNV -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateAndroidSurfaceKHR(VkInstance                                  instance, const VkAndroidSurfaceCreateInfoKHR*        pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkSurfaceKHR*                               pSurface) {
    using Fn = VkResult (VKAPI_CALL *)(VkInstance                                  instance, const VkAndroidSurfaceCreateInfoKHR*        pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkSurfaceKHR*                               pSurface);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkCreateAndroidSurfaceKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkCreateAndroidSurfaceKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateAndroidSurfaceKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(instance, pCreateInfo, pAllocator, pSurface);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateAndroidSurfaceKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateBuffer(VkDevice                                    device, const VkBufferCreateInfo*                   pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkBuffer*                                   pBuffer) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkBufferCreateInfo*                   pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkBuffer*                                   pBuffer);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateBuffer"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateBuffer\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pBuffer);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateBuffer -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateBufferView(VkDevice                                    device, const VkBufferViewCreateInfo*               pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkBufferView*                               pView) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkBufferViewCreateInfo*               pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkBufferView*                               pView);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateBufferView"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateBufferView\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pView);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateBufferView -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateCommandPool(VkDevice                                    device, const VkCommandPoolCreateInfo*              pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkCommandPool*                              pCommandPool) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkCommandPoolCreateInfo*              pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkCommandPool*                              pCommandPool);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateCommandPool"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateCommandPool\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pCommandPool);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateCommandPool -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateComputePipelines(VkDevice                                    device, VkPipelineCache                             pipelineCache, uint32_t                                    createInfoCount, const VkComputePipelineCreateInfo*          pCreateInfos, const VkAllocationCallbacks*                pAllocator, VkPipeline*                                 pPipelines) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkPipelineCache                             pipelineCache, uint32_t                                    createInfoCount, const VkComputePipelineCreateInfo*          pCreateInfos, const VkAllocationCallbacks*                pAllocator, VkPipeline*                                 pPipelines);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateComputePipelines"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateComputePipelines\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pipelineCache, createInfoCount, pCreateInfos, pAllocator, pPipelines);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateComputePipelines -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateCuFunctionNVX(VkDevice                                    device, const VkCuFunctionCreateInfoNVX*            pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkCuFunctionNVX*                            pFunction) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkCuFunctionCreateInfoNVX*            pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkCuFunctionNVX*                            pFunction);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateCuFunctionNVX"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateCuFunctionNVX\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pFunction);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateCuFunctionNVX -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateCuModuleNVX(VkDevice                                    device, const VkCuModuleCreateInfoNVX*              pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkCuModuleNVX*                              pModule) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkCuModuleCreateInfoNVX*              pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkCuModuleNVX*                              pModule);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateCuModuleNVX"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateCuModuleNVX\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pModule);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateCuModuleNVX -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateCudaFunctionNV(VkDevice                                    device, const VkCudaFunctionCreateInfoNV*           pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkCudaFunctionNV*                           pFunction) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkCudaFunctionCreateInfoNV*           pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkCudaFunctionNV*                           pFunction);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateCudaFunctionNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateCudaFunctionNV\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pFunction);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateCudaFunctionNV -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateCudaModuleNV(VkDevice                                    device, const VkCudaModuleCreateInfoNV*             pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkCudaModuleNV*                             pModule) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkCudaModuleCreateInfoNV*             pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkCudaModuleNV*                             pModule);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateCudaModuleNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateCudaModuleNV\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pModule);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateCudaModuleNV -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateDebugReportCallbackEXT(VkInstance                                  instance, const VkDebugReportCallbackCreateInfoEXT*   pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkDebugReportCallbackEXT*                   pCallback) {
    using Fn = VkResult (VKAPI_CALL *)(VkInstance                                  instance, const VkDebugReportCallbackCreateInfoEXT*   pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkDebugReportCallbackEXT*                   pCallback);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkCreateDebugReportCallbackEXT"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkCreateDebugReportCallbackEXT"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateDebugReportCallbackEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(instance, pCreateInfo, pAllocator, pCallback);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateDebugReportCallbackEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateDebugUtilsMessengerEXT(VkInstance                                  instance, const VkDebugUtilsMessengerCreateInfoEXT*   pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkDebugUtilsMessengerEXT*                   pMessenger) {
    using Fn = VkResult (VKAPI_CALL *)(VkInstance                                  instance, const VkDebugUtilsMessengerCreateInfoEXT*   pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkDebugUtilsMessengerEXT*                   pMessenger);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkCreateDebugUtilsMessengerEXT"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkCreateDebugUtilsMessengerEXT"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateDebugUtilsMessengerEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(instance, pCreateInfo, pAllocator, pMessenger);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateDebugUtilsMessengerEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateDeferredOperationKHR(VkDevice                                    device, const VkAllocationCallbacks*                pAllocator, VkDeferredOperationKHR*                     pDeferredOperation) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkAllocationCallbacks*                pAllocator, VkDeferredOperationKHR*                     pDeferredOperation);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateDeferredOperationKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateDeferredOperationKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pAllocator, pDeferredOperation);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateDeferredOperationKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateDescriptorPool(VkDevice                                    device, const VkDescriptorPoolCreateInfo*           pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkDescriptorPool*                           pDescriptorPool) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkDescriptorPoolCreateInfo*           pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkDescriptorPool*                           pDescriptorPool);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateDescriptorPool"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateDescriptorPool\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pDescriptorPool);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateDescriptorPool -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateDescriptorSetLayout(VkDevice                                    device, const VkDescriptorSetLayoutCreateInfo*      pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkDescriptorSetLayout*                      pSetLayout) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkDescriptorSetLayoutCreateInfo*      pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkDescriptorSetLayout*                      pSetLayout);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateDescriptorSetLayout"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateDescriptorSetLayout\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pSetLayout);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateDescriptorSetLayout -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateDescriptorUpdateTemplate(VkDevice                                    device, const VkDescriptorUpdateTemplateCreateInfo* pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkDescriptorUpdateTemplate*                 pDescriptorUpdateTemplate) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkDescriptorUpdateTemplateCreateInfo* pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkDescriptorUpdateTemplate*                 pDescriptorUpdateTemplate);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateDescriptorUpdateTemplate"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateDescriptorUpdateTemplate\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pDescriptorUpdateTemplate);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateDescriptorUpdateTemplate -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateDescriptorUpdateTemplateKHR(VkDevice                                    device, const VkDescriptorUpdateTemplateCreateInfo* pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkDescriptorUpdateTemplate*                 pDescriptorUpdateTemplate) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkDescriptorUpdateTemplateCreateInfo* pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkDescriptorUpdateTemplate*                 pDescriptorUpdateTemplate);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateDescriptorUpdateTemplateKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateDescriptorUpdateTemplateKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pDescriptorUpdateTemplate);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateDescriptorUpdateTemplateKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateDevice(VkPhysicalDevice                            physicalDevice, const VkDeviceCreateInfo*                   pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkDevice*                                   pDevice) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, const VkDeviceCreateInfo*                   pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkDevice*                                   pDevice);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkCreateDevice"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkCreateDevice"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateDevice\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    if (trace_enabled() && pCreateInfo != nullptr) {
        fprintf(stderr, "[softisp-vulkan] vkCreateDevice exts=%u:", pCreateInfo->enabledExtensionCount);
        for (uint32_t i = 0; i < pCreateInfo->enabledExtensionCount; ++i) fprintf(stderr, " %s", pCreateInfo->ppEnabledExtensionNames[i]);
        fprintf(stderr, "\n");
        for (const VkBaseInStructure* b = static_cast<const VkBaseInStructure*>(pCreateInfo->pNext); b != nullptr; b = b->pNext) {
            fprintf(stderr, "[softisp-vulkan] vkCreateDevice pNext sType=%d\n", (int)b->sType);
        }
    }
    VkResult rc = fn(physicalDevice, pCreateInfo, pAllocator, pDevice);
    if (rc == VK_SUCCESS && pDevice != nullptr) {
        register_device(*pDevice);
        ensure_gdpa();
        if (g_gdpa == nullptr) {
            auto gipa = backend_gipa();
            if (gipa != nullptr) g_gdpa = reinterpret_cast<PFN_vkGetDeviceProcAddr>(gipa(g_instance, "vkGetDeviceProcAddr"));
        }
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateDisplayModeKHR(VkPhysicalDevice                            physicalDevice, VkDisplayKHR                                display, const VkDisplayModeCreateInfoKHR*           pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkDisplayModeKHR*                           pMode) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkDisplayKHR                                display, const VkDisplayModeCreateInfoKHR*           pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkDisplayModeKHR*                           pMode);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkCreateDisplayModeKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkCreateDisplayModeKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateDisplayModeKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, display, pCreateInfo, pAllocator, pMode);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateDisplayModeKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateDisplayPlaneSurfaceKHR(VkInstance                                  instance, const VkDisplaySurfaceCreateInfoKHR*        pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkSurfaceKHR*                               pSurface) {
    using Fn = VkResult (VKAPI_CALL *)(VkInstance                                  instance, const VkDisplaySurfaceCreateInfoKHR*        pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkSurfaceKHR*                               pSurface);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkCreateDisplayPlaneSurfaceKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkCreateDisplayPlaneSurfaceKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateDisplayPlaneSurfaceKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(instance, pCreateInfo, pAllocator, pSurface);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateDisplayPlaneSurfaceKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateEvent(VkDevice                                    device, const VkEventCreateInfo*                    pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkEvent*                                    pEvent) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkEventCreateInfo*                    pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkEvent*                                    pEvent);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateEvent"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateEvent\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pEvent);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateEvent -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateFence(VkDevice                                    device, const VkFenceCreateInfo*                    pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkFence*                                    pFence) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkFenceCreateInfo*                    pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkFence*                                    pFence);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateFence"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateFence\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pFence);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateFence -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateFramebuffer(VkDevice                                    device, const VkFramebufferCreateInfo*              pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkFramebuffer*                              pFramebuffer) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkFramebufferCreateInfo*              pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkFramebuffer*                              pFramebuffer);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateFramebuffer"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateFramebuffer\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pFramebuffer);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateFramebuffer -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateGraphicsPipelines(VkDevice                                    device, VkPipelineCache                             pipelineCache, uint32_t                                    createInfoCount, const VkGraphicsPipelineCreateInfo*         pCreateInfos, const VkAllocationCallbacks*                pAllocator, VkPipeline*                                 pPipelines) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkPipelineCache                             pipelineCache, uint32_t                                    createInfoCount, const VkGraphicsPipelineCreateInfo*         pCreateInfos, const VkAllocationCallbacks*                pAllocator, VkPipeline*                                 pPipelines);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateGraphicsPipelines"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateGraphicsPipelines\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pipelineCache, createInfoCount, pCreateInfos, pAllocator, pPipelines);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateGraphicsPipelines -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateHeadlessSurfaceEXT(VkInstance                                  instance, const VkHeadlessSurfaceCreateInfoEXT*       pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkSurfaceKHR*                               pSurface) {
    using Fn = VkResult (VKAPI_CALL *)(VkInstance                                  instance, const VkHeadlessSurfaceCreateInfoEXT*       pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkSurfaceKHR*                               pSurface);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkCreateHeadlessSurfaceEXT"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkCreateHeadlessSurfaceEXT"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateHeadlessSurfaceEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(instance, pCreateInfo, pAllocator, pSurface);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateHeadlessSurfaceEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateImage(VkDevice                                    device, const VkImageCreateInfo*                    pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkImage*                                    pImage) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkImageCreateInfo*                    pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkImage*                                    pImage);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateImage"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateImage\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pImage);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateImage -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateImageView(VkDevice                                    device, const VkImageViewCreateInfo*                pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkImageView*                                pView) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkImageViewCreateInfo*                pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkImageView*                                pView);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateImageView"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateImageView\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pView);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateImageView -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateIndirectCommandsLayoutNV(VkDevice                                    device, const VkIndirectCommandsLayoutCreateInfoNV* pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkIndirectCommandsLayoutNV*                 pIndirectCommandsLayout) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkIndirectCommandsLayoutCreateInfoNV* pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkIndirectCommandsLayoutNV*                 pIndirectCommandsLayout);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateIndirectCommandsLayoutNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateIndirectCommandsLayoutNV\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pIndirectCommandsLayout);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateIndirectCommandsLayoutNV -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateInstance(const VkInstanceCreateInfo*                 pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkInstance*                                 pInstance) {
    using Fn = VkResult (VKAPI_CALL *)(const VkInstanceCreateInfo*                 pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkInstance*                                 pInstance);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(VK_NULL_HANDLE, "vkCreateInstance"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(VK_NULL_HANDLE, "vkCreateInstance"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateInstance\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(pCreateInfo, pAllocator, pInstance);
    if (rc == VK_SUCCESS && pInstance != nullptr) register_instance(*pInstance);
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateMicromapEXT(VkDevice                                    device, const VkMicromapCreateInfoEXT*              pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkMicromapEXT*                              pMicromap) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkMicromapCreateInfoEXT*              pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkMicromapEXT*                              pMicromap);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateMicromapEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateMicromapEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pMicromap);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateMicromapEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateOpticalFlowSessionNV(VkDevice                                    device, const VkOpticalFlowSessionCreateInfoNV*     pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkOpticalFlowSessionNV*                     pSession) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkOpticalFlowSessionCreateInfoNV*     pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkOpticalFlowSessionNV*                     pSession);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateOpticalFlowSessionNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateOpticalFlowSessionNV\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pSession);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateOpticalFlowSessionNV -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreatePipelineCache(VkDevice                                    device, const VkPipelineCacheCreateInfo*            pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkPipelineCache*                            pPipelineCache) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkPipelineCacheCreateInfo*            pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkPipelineCache*                            pPipelineCache);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreatePipelineCache"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreatePipelineCache\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pPipelineCache);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreatePipelineCache -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreatePipelineLayout(VkDevice                                    device, const VkPipelineLayoutCreateInfo*           pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkPipelineLayout*                           pPipelineLayout) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkPipelineLayoutCreateInfo*           pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkPipelineLayout*                           pPipelineLayout);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreatePipelineLayout"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreatePipelineLayout\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pPipelineLayout);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreatePipelineLayout -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreatePrivateDataSlot(VkDevice                                    device, const VkPrivateDataSlotCreateInfo*          pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkPrivateDataSlot*                          pPrivateDataSlot) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkPrivateDataSlotCreateInfo*          pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkPrivateDataSlot*                          pPrivateDataSlot);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreatePrivateDataSlot"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreatePrivateDataSlot\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pPrivateDataSlot);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreatePrivateDataSlot -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreatePrivateDataSlotEXT(VkDevice                                    device, const VkPrivateDataSlotCreateInfo*          pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkPrivateDataSlot*                          pPrivateDataSlot) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkPrivateDataSlotCreateInfo*          pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkPrivateDataSlot*                          pPrivateDataSlot);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreatePrivateDataSlotEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreatePrivateDataSlotEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pPrivateDataSlot);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreatePrivateDataSlotEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateQueryPool(VkDevice                                    device, const VkQueryPoolCreateInfo*                pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkQueryPool*                                pQueryPool) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkQueryPoolCreateInfo*                pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkQueryPool*                                pQueryPool);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateQueryPool"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateQueryPool\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pQueryPool);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateQueryPool -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateRayTracingPipelinesKHR(VkDevice                                    device, VkDeferredOperationKHR                      deferredOperation, VkPipelineCache                             pipelineCache, uint32_t                                    createInfoCount, const VkRayTracingPipelineCreateInfoKHR*    pCreateInfos, const VkAllocationCallbacks*                pAllocator, VkPipeline*                                 pPipelines) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkDeferredOperationKHR                      deferredOperation, VkPipelineCache                             pipelineCache, uint32_t                                    createInfoCount, const VkRayTracingPipelineCreateInfoKHR*    pCreateInfos, const VkAllocationCallbacks*                pAllocator, VkPipeline*                                 pPipelines);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateRayTracingPipelinesKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateRayTracingPipelinesKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, deferredOperation, pipelineCache, createInfoCount, pCreateInfos, pAllocator, pPipelines);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateRayTracingPipelinesKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateRayTracingPipelinesNV(VkDevice                                    device, VkPipelineCache                             pipelineCache, uint32_t                                    createInfoCount, const VkRayTracingPipelineCreateInfoNV*     pCreateInfos, const VkAllocationCallbacks*                pAllocator, VkPipeline*                                 pPipelines) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkPipelineCache                             pipelineCache, uint32_t                                    createInfoCount, const VkRayTracingPipelineCreateInfoNV*     pCreateInfos, const VkAllocationCallbacks*                pAllocator, VkPipeline*                                 pPipelines);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateRayTracingPipelinesNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateRayTracingPipelinesNV\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pipelineCache, createInfoCount, pCreateInfos, pAllocator, pPipelines);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateRayTracingPipelinesNV -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateRenderPass(VkDevice                                    device, const VkRenderPassCreateInfo*               pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkRenderPass*                               pRenderPass) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkRenderPassCreateInfo*               pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkRenderPass*                               pRenderPass);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateRenderPass"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateRenderPass\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pRenderPass);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateRenderPass -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateRenderPass2(VkDevice                                    device, const VkRenderPassCreateInfo2*              pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkRenderPass*                               pRenderPass) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkRenderPassCreateInfo2*              pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkRenderPass*                               pRenderPass);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateRenderPass2"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateRenderPass2\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pRenderPass);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateRenderPass2 -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateRenderPass2KHR(VkDevice                                    device, const VkRenderPassCreateInfo2*              pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkRenderPass*                               pRenderPass) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkRenderPassCreateInfo2*              pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkRenderPass*                               pRenderPass);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateRenderPass2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateRenderPass2KHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pRenderPass);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateRenderPass2KHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateSampler(VkDevice                                    device, const VkSamplerCreateInfo*                  pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkSampler*                                  pSampler) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkSamplerCreateInfo*                  pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkSampler*                                  pSampler);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateSampler"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateSampler\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pSampler);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateSampler -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateSamplerYcbcrConversion(VkDevice                                    device, const VkSamplerYcbcrConversionCreateInfo*   pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkSamplerYcbcrConversion*                   pYcbcrConversion) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkSamplerYcbcrConversionCreateInfo*   pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkSamplerYcbcrConversion*                   pYcbcrConversion);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateSamplerYcbcrConversion"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateSamplerYcbcrConversion\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pYcbcrConversion);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateSamplerYcbcrConversion -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateSamplerYcbcrConversionKHR(VkDevice                                    device, const VkSamplerYcbcrConversionCreateInfo*   pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkSamplerYcbcrConversion*                   pYcbcrConversion) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkSamplerYcbcrConversionCreateInfo*   pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkSamplerYcbcrConversion*                   pYcbcrConversion);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateSamplerYcbcrConversionKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateSamplerYcbcrConversionKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pYcbcrConversion);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateSamplerYcbcrConversionKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateSemaphore(VkDevice                                    device, const VkSemaphoreCreateInfo*                pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkSemaphore*                                pSemaphore) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkSemaphoreCreateInfo*                pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkSemaphore*                                pSemaphore);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateSemaphore"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateSemaphore\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pSemaphore);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateSemaphore -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateShaderModule(VkDevice                                    device, const VkShaderModuleCreateInfo*             pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkShaderModule*                             pShaderModule) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkShaderModuleCreateInfo*             pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkShaderModule*                             pShaderModule);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateShaderModule"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateShaderModule\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pShaderModule);
    if (trace_enabled() && pCreateInfo != nullptr && pCreateInfo->pCode != nullptr && pCreateInfo->codeSize >= 24) {
        const uint32_t* hdr = pCreateInfo->pCode;
        fprintf(stderr, "[softisp-vulkan] vkCreateShaderModule size=%zu hdr=%08x %08x %08x %08x %08x %08x -> %d\n",
                pCreateInfo->codeSize, hdr[0], hdr[1], hdr[2], hdr[3], hdr[4], hdr[5], rc);
        const char* dir = getenv("SOFTISP_VK_DUMP_SPV");
        if (dir != nullptr) {
            char path[600];
            snprintf(path, sizeof(path), "%s/mod_%08x_%zu.spv", dir, hdr[3], pCreateInfo->codeSize);
            FILE* f = fopen(path, "wb");
            if (f != nullptr) {
                fwrite(hdr, 1, pCreateInfo->codeSize, f);
                fclose(f);
                fprintf(stderr, "[softisp-vulkan] dumped %s\n", path);
            }
        }
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateShadersEXT(VkDevice                                    device, uint32_t                                    createInfoCount, const VkShaderCreateInfoEXT*                pCreateInfos, const VkAllocationCallbacks*                pAllocator, VkShaderEXT*                                pShaders) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, uint32_t                                    createInfoCount, const VkShaderCreateInfoEXT*                pCreateInfos, const VkAllocationCallbacks*                pAllocator, VkShaderEXT*                                pShaders);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateShadersEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateShadersEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, createInfoCount, pCreateInfos, pAllocator, pShaders);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateShadersEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateSharedSwapchainsKHR(VkDevice                                    device, uint32_t                                    swapchainCount, const VkSwapchainCreateInfoKHR*             pCreateInfos, const VkAllocationCallbacks*                pAllocator, VkSwapchainKHR*                             pSwapchains) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, uint32_t                                    swapchainCount, const VkSwapchainCreateInfoKHR*             pCreateInfos, const VkAllocationCallbacks*                pAllocator, VkSwapchainKHR*                             pSwapchains);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateSharedSwapchainsKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateSharedSwapchainsKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, swapchainCount, pCreateInfos, pAllocator, pSwapchains);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateSharedSwapchainsKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateSwapchainKHR(VkDevice                                    device, const VkSwapchainCreateInfoKHR*             pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkSwapchainKHR*                             pSwapchain) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkSwapchainCreateInfoKHR*             pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkSwapchainKHR*                             pSwapchain);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateSwapchainKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateSwapchainKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pSwapchain);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateSwapchainKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateValidationCacheEXT(VkDevice                                    device, const VkValidationCacheCreateInfoEXT*       pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkValidationCacheEXT*                       pValidationCache) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkValidationCacheCreateInfoEXT*       pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkValidationCacheEXT*                       pValidationCache);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateValidationCacheEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateValidationCacheEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pValidationCache);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateValidationCacheEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateVideoSessionKHR(VkDevice                                    device, const VkVideoSessionCreateInfoKHR*          pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkVideoSessionKHR*                          pVideoSession) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkVideoSessionCreateInfoKHR*          pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkVideoSessionKHR*                          pVideoSession);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateVideoSessionKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateVideoSessionKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pVideoSession);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateVideoSessionKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkCreateVideoSessionParametersKHR(VkDevice                                    device, const VkVideoSessionParametersCreateInfoKHR* pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkVideoSessionParametersKHR*                pVideoSessionParameters) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkVideoSessionParametersCreateInfoKHR* pCreateInfo, const VkAllocationCallbacks*                pAllocator, VkVideoSessionParametersKHR*                pVideoSessionParameters);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkCreateVideoSessionParametersKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkCreateVideoSessionParametersKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pCreateInfo, pAllocator, pVideoSessionParameters);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkCreateVideoSessionParametersKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkDebugMarkerSetObjectNameEXT(VkDevice                                    device, const VkDebugMarkerObjectNameInfoEXT*       pNameInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkDebugMarkerObjectNameInfoEXT*       pNameInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDebugMarkerSetObjectNameEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDebugMarkerSetObjectNameEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pNameInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkDebugMarkerSetObjectNameEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkDebugMarkerSetObjectTagEXT(VkDevice                                    device, const VkDebugMarkerObjectTagInfoEXT*        pTagInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkDebugMarkerObjectTagInfoEXT*        pTagInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDebugMarkerSetObjectTagEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDebugMarkerSetObjectTagEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pTagInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkDebugMarkerSetObjectTagEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDebugReportMessageEXT(VkInstance                                  instance, VkDebugReportFlagsEXT                       flags, VkDebugReportObjectTypeEXT                  objectType, uint64_t                                    object, size_t                                      location, int32_t                                     messageCode, const char*                                 pLayerPrefix, const char*                                 pMessage) {
    using Fn = void (VKAPI_CALL *)(VkInstance                                  instance, VkDebugReportFlagsEXT                       flags, VkDebugReportObjectTypeEXT                  objectType, uint64_t                                    object, size_t                                      location, int32_t                                     messageCode, const char*                                 pLayerPrefix, const char*                                 pMessage);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkDebugReportMessageEXT"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkDebugReportMessageEXT"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDebugReportMessageEXT\n");
        return;
    }
    return fn(instance, flags, objectType, object, location, messageCode, pLayerPrefix, pMessage);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkDeferredOperationJoinKHR(VkDevice                                    device, VkDeferredOperationKHR                      operation) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkDeferredOperationKHR                      operation);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDeferredOperationJoinKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDeferredOperationJoinKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, operation);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkDeferredOperationJoinKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyAccelerationStructureKHR(VkDevice                                    device, VkAccelerationStructureKHR                  accelerationStructure, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkAccelerationStructureKHR                  accelerationStructure, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyAccelerationStructureKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyAccelerationStructureKHR\n");
        return;
    }
    return fn(device, accelerationStructure, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyAccelerationStructureNV(VkDevice                                    device, VkAccelerationStructureNV                   accelerationStructure, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkAccelerationStructureNV                   accelerationStructure, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyAccelerationStructureNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyAccelerationStructureNV\n");
        return;
    }
    return fn(device, accelerationStructure, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyBuffer(VkDevice                                    device, VkBuffer                                    buffer, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkBuffer                                    buffer, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyBuffer"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyBuffer\n");
        return;
    }
    return fn(device, buffer, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyBufferView(VkDevice                                    device, VkBufferView                                bufferView, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkBufferView                                bufferView, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyBufferView"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyBufferView\n");
        return;
    }
    return fn(device, bufferView, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyCommandPool(VkDevice                                    device, VkCommandPool                               commandPool, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkCommandPool                               commandPool, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyCommandPool"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyCommandPool\n");
        return;
    }
    return fn(device, commandPool, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyCuFunctionNVX(VkDevice                                    device, VkCuFunctionNVX                             function, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkCuFunctionNVX                             function, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyCuFunctionNVX"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyCuFunctionNVX\n");
        return;
    }
    return fn(device, function, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyCuModuleNVX(VkDevice                                    device, VkCuModuleNVX                               module, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkCuModuleNVX                               module, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyCuModuleNVX"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyCuModuleNVX\n");
        return;
    }
    return fn(device, module, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyCudaFunctionNV(VkDevice                                    device, VkCudaFunctionNV                            function, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkCudaFunctionNV                            function, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyCudaFunctionNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyCudaFunctionNV\n");
        return;
    }
    return fn(device, function, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyCudaModuleNV(VkDevice                                    device, VkCudaModuleNV                              module, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkCudaModuleNV                              module, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyCudaModuleNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyCudaModuleNV\n");
        return;
    }
    return fn(device, module, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyDebugReportCallbackEXT(VkInstance                                  instance, VkDebugReportCallbackEXT                    callback, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkInstance                                  instance, VkDebugReportCallbackEXT                    callback, const VkAllocationCallbacks*                pAllocator);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkDestroyDebugReportCallbackEXT"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkDestroyDebugReportCallbackEXT"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyDebugReportCallbackEXT\n");
        return;
    }
    return fn(instance, callback, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyDebugUtilsMessengerEXT(VkInstance                                  instance, VkDebugUtilsMessengerEXT                    messenger, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkInstance                                  instance, VkDebugUtilsMessengerEXT                    messenger, const VkAllocationCallbacks*                pAllocator);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkDestroyDebugUtilsMessengerEXT"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkDestroyDebugUtilsMessengerEXT"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyDebugUtilsMessengerEXT\n");
        return;
    }
    return fn(instance, messenger, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyDeferredOperationKHR(VkDevice                                    device, VkDeferredOperationKHR                      operation, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkDeferredOperationKHR                      operation, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyDeferredOperationKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyDeferredOperationKHR\n");
        return;
    }
    return fn(device, operation, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyDescriptorPool(VkDevice                                    device, VkDescriptorPool                            descriptorPool, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkDescriptorPool                            descriptorPool, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyDescriptorPool"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyDescriptorPool\n");
        return;
    }
    return fn(device, descriptorPool, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyDescriptorSetLayout(VkDevice                                    device, VkDescriptorSetLayout                       descriptorSetLayout, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkDescriptorSetLayout                       descriptorSetLayout, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyDescriptorSetLayout"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyDescriptorSetLayout\n");
        return;
    }
    return fn(device, descriptorSetLayout, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyDescriptorUpdateTemplate(VkDevice                                    device, VkDescriptorUpdateTemplate                  descriptorUpdateTemplate, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkDescriptorUpdateTemplate                  descriptorUpdateTemplate, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyDescriptorUpdateTemplate"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyDescriptorUpdateTemplate\n");
        return;
    }
    return fn(device, descriptorUpdateTemplate, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyDescriptorUpdateTemplateKHR(VkDevice                                    device, VkDescriptorUpdateTemplate                  descriptorUpdateTemplate, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkDescriptorUpdateTemplate                  descriptorUpdateTemplate, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyDescriptorUpdateTemplateKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyDescriptorUpdateTemplateKHR\n");
        return;
    }
    return fn(device, descriptorUpdateTemplate, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyDevice(VkDevice                                    device, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyDevice"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyDevice\n");
        return;
    }
    fn(device, pAllocator);
    unregister_device(device);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyEvent(VkDevice                                    device, VkEvent                                     event, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkEvent                                     event, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyEvent"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyEvent\n");
        return;
    }
    return fn(device, event, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyFence(VkDevice                                    device, VkFence                                     fence, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkFence                                     fence, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyFence"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyFence\n");
        return;
    }
    return fn(device, fence, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyFramebuffer(VkDevice                                    device, VkFramebuffer                               framebuffer, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkFramebuffer                               framebuffer, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyFramebuffer"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyFramebuffer\n");
        return;
    }
    return fn(device, framebuffer, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyImage(VkDevice                                    device, VkImage                                     image, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkImage                                     image, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyImage"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyImage\n");
        return;
    }
    return fn(device, image, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyImageView(VkDevice                                    device, VkImageView                                 imageView, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkImageView                                 imageView, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyImageView"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyImageView\n");
        return;
    }
    return fn(device, imageView, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyIndirectCommandsLayoutNV(VkDevice                                    device, VkIndirectCommandsLayoutNV                  indirectCommandsLayout, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkIndirectCommandsLayoutNV                  indirectCommandsLayout, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyIndirectCommandsLayoutNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyIndirectCommandsLayoutNV\n");
        return;
    }
    return fn(device, indirectCommandsLayout, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyInstance(VkInstance                                  instance, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkInstance                                  instance, const VkAllocationCallbacks*                pAllocator);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkDestroyInstance"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkDestroyInstance"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyInstance\n");
        return;
    }
    fn(instance, pAllocator);
    unregister_instance(instance);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyMicromapEXT(VkDevice                                    device, VkMicromapEXT                               micromap, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkMicromapEXT                               micromap, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyMicromapEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyMicromapEXT\n");
        return;
    }
    return fn(device, micromap, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyOpticalFlowSessionNV(VkDevice                                    device, VkOpticalFlowSessionNV                      session, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkOpticalFlowSessionNV                      session, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyOpticalFlowSessionNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyOpticalFlowSessionNV\n");
        return;
    }
    return fn(device, session, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyPipeline(VkDevice                                    device, VkPipeline                                  pipeline, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkPipeline                                  pipeline, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyPipeline"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyPipeline\n");
        return;
    }
    return fn(device, pipeline, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyPipelineCache(VkDevice                                    device, VkPipelineCache                             pipelineCache, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkPipelineCache                             pipelineCache, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyPipelineCache"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyPipelineCache\n");
        return;
    }
    return fn(device, pipelineCache, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyPipelineLayout(VkDevice                                    device, VkPipelineLayout                            pipelineLayout, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkPipelineLayout                            pipelineLayout, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyPipelineLayout"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyPipelineLayout\n");
        return;
    }
    return fn(device, pipelineLayout, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyPrivateDataSlot(VkDevice                                    device, VkPrivateDataSlot                           privateDataSlot, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkPrivateDataSlot                           privateDataSlot, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyPrivateDataSlot"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyPrivateDataSlot\n");
        return;
    }
    return fn(device, privateDataSlot, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyPrivateDataSlotEXT(VkDevice                                    device, VkPrivateDataSlot                           privateDataSlot, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkPrivateDataSlot                           privateDataSlot, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyPrivateDataSlotEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyPrivateDataSlotEXT\n");
        return;
    }
    return fn(device, privateDataSlot, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyQueryPool(VkDevice                                    device, VkQueryPool                                 queryPool, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkQueryPool                                 queryPool, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyQueryPool"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyQueryPool\n");
        return;
    }
    return fn(device, queryPool, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyRenderPass(VkDevice                                    device, VkRenderPass                                renderPass, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkRenderPass                                renderPass, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyRenderPass"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyRenderPass\n");
        return;
    }
    return fn(device, renderPass, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroySampler(VkDevice                                    device, VkSampler                                   sampler, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkSampler                                   sampler, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroySampler"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroySampler\n");
        return;
    }
    return fn(device, sampler, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroySamplerYcbcrConversion(VkDevice                                    device, VkSamplerYcbcrConversion                    ycbcrConversion, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkSamplerYcbcrConversion                    ycbcrConversion, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroySamplerYcbcrConversion"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroySamplerYcbcrConversion\n");
        return;
    }
    return fn(device, ycbcrConversion, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroySamplerYcbcrConversionKHR(VkDevice                                    device, VkSamplerYcbcrConversion                    ycbcrConversion, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkSamplerYcbcrConversion                    ycbcrConversion, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroySamplerYcbcrConversionKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroySamplerYcbcrConversionKHR\n");
        return;
    }
    return fn(device, ycbcrConversion, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroySemaphore(VkDevice                                    device, VkSemaphore                                 semaphore, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkSemaphore                                 semaphore, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroySemaphore"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroySemaphore\n");
        return;
    }
    return fn(device, semaphore, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyShaderEXT(VkDevice                                    device, VkShaderEXT                                 shader, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkShaderEXT                                 shader, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyShaderEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyShaderEXT\n");
        return;
    }
    return fn(device, shader, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyShaderModule(VkDevice                                    device, VkShaderModule                              shaderModule, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkShaderModule                              shaderModule, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyShaderModule"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyShaderModule\n");
        return;
    }
    return fn(device, shaderModule, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroySurfaceKHR(VkInstance                                  instance, VkSurfaceKHR                                surface, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkInstance                                  instance, VkSurfaceKHR                                surface, const VkAllocationCallbacks*                pAllocator);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkDestroySurfaceKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkDestroySurfaceKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroySurfaceKHR\n");
        return;
    }
    return fn(instance, surface, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroySwapchainKHR(VkDevice                                    device, VkSwapchainKHR                              swapchain, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkSwapchainKHR                              swapchain, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroySwapchainKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroySwapchainKHR\n");
        return;
    }
    return fn(device, swapchain, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyValidationCacheEXT(VkDevice                                    device, VkValidationCacheEXT                        validationCache, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkValidationCacheEXT                        validationCache, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyValidationCacheEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyValidationCacheEXT\n");
        return;
    }
    return fn(device, validationCache, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyVideoSessionKHR(VkDevice                                    device, VkVideoSessionKHR                           videoSession, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkVideoSessionKHR                           videoSession, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyVideoSessionKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyVideoSessionKHR\n");
        return;
    }
    return fn(device, videoSession, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkDestroyVideoSessionParametersKHR(VkDevice                                    device, VkVideoSessionParametersKHR                 videoSessionParameters, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkVideoSessionParametersKHR                 videoSessionParameters, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDestroyVideoSessionParametersKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDestroyVideoSessionParametersKHR\n");
        return;
    }
    return fn(device, videoSessionParameters, pAllocator);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkDeviceWaitIdle(VkDevice                                    device) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDeviceWaitIdle"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDeviceWaitIdle\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkDeviceWaitIdle -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkDisplayPowerControlEXT(VkDevice                                    device, VkDisplayKHR                                display, const VkDisplayPowerInfoEXT*                pDisplayPowerInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkDisplayKHR                                display, const VkDisplayPowerInfoEXT*                pDisplayPowerInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkDisplayPowerControlEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkDisplayPowerControlEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, display, pDisplayPowerInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkDisplayPowerControlEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkEndCommandBuffer(VkCommandBuffer                             commandBuffer) {
    using Fn = VkResult (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkEndCommandBuffer"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkEndCommandBuffer\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(commandBuffer);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkEndCommandBuffer -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkEnumerateDeviceExtensionProperties(VkPhysicalDevice                            physicalDevice, const char*                                 pLayerName, uint32_t*                                   pPropertyCount, VkExtensionProperties*                      pProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, const char*                                 pLayerName, uint32_t*                                   pPropertyCount, VkExtensionProperties*                      pProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkEnumerateDeviceExtensionProperties"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkEnumerateDeviceExtensionProperties"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkEnumerateDeviceExtensionProperties\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, pLayerName, pPropertyCount, pProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkEnumerateDeviceExtensionProperties -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkEnumerateDeviceLayerProperties(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pPropertyCount, VkLayerProperties*                          pProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pPropertyCount, VkLayerProperties*                          pProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkEnumerateDeviceLayerProperties"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkEnumerateDeviceLayerProperties"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkEnumerateDeviceLayerProperties\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, pPropertyCount, pProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkEnumerateDeviceLayerProperties -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkEnumerateInstanceExtensionProperties(const char*                                 pLayerName, uint32_t*                                   pPropertyCount, VkExtensionProperties*                      pProperties) {
    using Fn = VkResult (VKAPI_CALL *)(const char*                                 pLayerName, uint32_t*                                   pPropertyCount, VkExtensionProperties*                      pProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(VK_NULL_HANDLE, "vkEnumerateInstanceExtensionProperties"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(VK_NULL_HANDLE, "vkEnumerateInstanceExtensionProperties"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkEnumerateInstanceExtensionProperties\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(pLayerName, pPropertyCount, pProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkEnumerateInstanceExtensionProperties -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkEnumerateInstanceLayerProperties(uint32_t*                                   pPropertyCount, VkLayerProperties*                          pProperties) {
    using Fn = VkResult (VKAPI_CALL *)(uint32_t*                                   pPropertyCount, VkLayerProperties*                          pProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(VK_NULL_HANDLE, "vkEnumerateInstanceLayerProperties"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(VK_NULL_HANDLE, "vkEnumerateInstanceLayerProperties"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkEnumerateInstanceLayerProperties\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(pPropertyCount, pProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkEnumerateInstanceLayerProperties -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkEnumerateInstanceVersion(uint32_t*                                   pApiVersion) {
    using Fn = VkResult (VKAPI_CALL *)(uint32_t*                                   pApiVersion);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(VK_NULL_HANDLE, "vkEnumerateInstanceVersion"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(VK_NULL_HANDLE, "vkEnumerateInstanceVersion"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkEnumerateInstanceVersion\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(pApiVersion);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkEnumerateInstanceVersion -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkEnumeratePhysicalDeviceGroups(VkInstance                                  instance, uint32_t*                                   pPhysicalDeviceGroupCount, VkPhysicalDeviceGroupProperties*            pPhysicalDeviceGroupProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkInstance                                  instance, uint32_t*                                   pPhysicalDeviceGroupCount, VkPhysicalDeviceGroupProperties*            pPhysicalDeviceGroupProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkEnumeratePhysicalDeviceGroups"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkEnumeratePhysicalDeviceGroups"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkEnumeratePhysicalDeviceGroups\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(instance, pPhysicalDeviceGroupCount, pPhysicalDeviceGroupProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkEnumeratePhysicalDeviceGroups -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkEnumeratePhysicalDeviceGroupsKHR(VkInstance                                  instance, uint32_t*                                   pPhysicalDeviceGroupCount, VkPhysicalDeviceGroupProperties*            pPhysicalDeviceGroupProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkInstance                                  instance, uint32_t*                                   pPhysicalDeviceGroupCount, VkPhysicalDeviceGroupProperties*            pPhysicalDeviceGroupProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkEnumeratePhysicalDeviceGroupsKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkEnumeratePhysicalDeviceGroupsKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkEnumeratePhysicalDeviceGroupsKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(instance, pPhysicalDeviceGroupCount, pPhysicalDeviceGroupProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkEnumeratePhysicalDeviceGroupsKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkEnumeratePhysicalDeviceQueueFamilyPerformanceQueryCountersKHR(VkPhysicalDevice                            physicalDevice, uint32_t                                    queueFamilyIndex, uint32_t*                                   pCounterCount, VkPerformanceCounterKHR*                    pCounters, VkPerformanceCounterDescriptionKHR*         pCounterDescriptions) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, uint32_t                                    queueFamilyIndex, uint32_t*                                   pCounterCount, VkPerformanceCounterKHR*                    pCounters, VkPerformanceCounterDescriptionKHR*         pCounterDescriptions);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkEnumeratePhysicalDeviceQueueFamilyPerformanceQueryCountersKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkEnumeratePhysicalDeviceQueueFamilyPerformanceQueryCountersKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkEnumeratePhysicalDeviceQueueFamilyPerformanceQueryCountersKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, queueFamilyIndex, pCounterCount, pCounters, pCounterDescriptions);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkEnumeratePhysicalDeviceQueueFamilyPerformanceQueryCountersKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkEnumeratePhysicalDevices(VkInstance                                  instance, uint32_t*                                   pPhysicalDeviceCount, VkPhysicalDevice*                           pPhysicalDevices) {
    using Fn = VkResult (VKAPI_CALL *)(VkInstance                                  instance, uint32_t*                                   pPhysicalDeviceCount, VkPhysicalDevice*                           pPhysicalDevices);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkEnumeratePhysicalDevices"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkEnumeratePhysicalDevices"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkEnumeratePhysicalDevices\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(instance, pPhysicalDeviceCount, pPhysicalDevices);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkEnumeratePhysicalDevices -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkFlushMappedMemoryRanges(VkDevice                                    device, uint32_t                                    memoryRangeCount, const VkMappedMemoryRange*                  pMemoryRanges) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, uint32_t                                    memoryRangeCount, const VkMappedMemoryRange*                  pMemoryRanges);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkFlushMappedMemoryRanges"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkFlushMappedMemoryRanges\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, memoryRangeCount, pMemoryRanges);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkFlushMappedMemoryRanges -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkFreeCommandBuffers(VkDevice                                    device, VkCommandPool                               commandPool, uint32_t                                    commandBufferCount, const VkCommandBuffer*                      pCommandBuffers) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkCommandPool                               commandPool, uint32_t                                    commandBufferCount, const VkCommandBuffer*                      pCommandBuffers);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkFreeCommandBuffers"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkFreeCommandBuffers\n");
        return;
    }
    return fn(device, commandPool, commandBufferCount, pCommandBuffers);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkFreeDescriptorSets(VkDevice                                    device, VkDescriptorPool                            descriptorPool, uint32_t                                    descriptorSetCount, const VkDescriptorSet*                      pDescriptorSets) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkDescriptorPool                            descriptorPool, uint32_t                                    descriptorSetCount, const VkDescriptorSet*                      pDescriptorSets);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkFreeDescriptorSets"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkFreeDescriptorSets\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, descriptorPool, descriptorSetCount, pDescriptorSets);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkFreeDescriptorSets -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkFreeMemory(VkDevice                                    device, VkDeviceMemory                              memory, const VkAllocationCallbacks*                pAllocator) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkDeviceMemory                              memory, const VkAllocationCallbacks*                pAllocator);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkFreeMemory"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkFreeMemory\n");
        return;
    }
    return fn(device, memory, pAllocator);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetAccelerationStructureBuildSizesKHR(VkDevice                                    device, VkAccelerationStructureBuildTypeKHR         buildType, const VkAccelerationStructureBuildGeometryInfoKHR* pBuildInfo, const uint32_t*                             pMaxPrimitiveCounts, VkAccelerationStructureBuildSizesInfoKHR*   pSizeInfo) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkAccelerationStructureBuildTypeKHR         buildType, const VkAccelerationStructureBuildGeometryInfoKHR* pBuildInfo, const uint32_t*                             pMaxPrimitiveCounts, VkAccelerationStructureBuildSizesInfoKHR*   pSizeInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetAccelerationStructureBuildSizesKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetAccelerationStructureBuildSizesKHR\n");
        return;
    }
    return fn(device, buildType, pBuildInfo, pMaxPrimitiveCounts, pSizeInfo);
}
extern "C" VKAPI_ATTR VkDeviceAddress VKAPI_CALL vkGetAccelerationStructureDeviceAddressKHR(VkDevice                                    device, const VkAccelerationStructureDeviceAddressInfoKHR* pInfo) {
    using Fn = VkDeviceAddress (VKAPI_CALL *)(VkDevice                                    device, const VkAccelerationStructureDeviceAddressInfoKHR* pInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetAccelerationStructureDeviceAddressKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetAccelerationStructureDeviceAddressKHR\n");
        return 0;
    }
    return fn(device, pInfo);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetAccelerationStructureHandleNV(VkDevice                                    device, VkAccelerationStructureNV                   accelerationStructure, size_t                                      dataSize, void*                                       pData) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkAccelerationStructureNV                   accelerationStructure, size_t                                      dataSize, void*                                       pData);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetAccelerationStructureHandleNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetAccelerationStructureHandleNV\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, accelerationStructure, dataSize, pData);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetAccelerationStructureHandleNV -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetAccelerationStructureMemoryRequirementsNV(VkDevice                                    device, const VkAccelerationStructureMemoryRequirementsInfoNV* pInfo, VkMemoryRequirements2KHR*                   pMemoryRequirements) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkAccelerationStructureMemoryRequirementsInfoNV* pInfo, VkMemoryRequirements2KHR*                   pMemoryRequirements);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetAccelerationStructureMemoryRequirementsNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetAccelerationStructureMemoryRequirementsNV\n");
        return;
    }
    return fn(device, pInfo, pMemoryRequirements);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetAccelerationStructureOpaqueCaptureDescriptorDataEXT(VkDevice                                    device, const VkAccelerationStructureCaptureDescriptorDataInfoEXT* pInfo, void*                                       pData) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkAccelerationStructureCaptureDescriptorDataInfoEXT* pInfo, void*                                       pData);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetAccelerationStructureOpaqueCaptureDescriptorDataEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetAccelerationStructureOpaqueCaptureDescriptorDataEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pInfo, pData);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetAccelerationStructureOpaqueCaptureDescriptorDataEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetAndroidHardwareBufferPropertiesANDROID(VkDevice                                    device, const struct AHardwareBuffer*               buffer, VkAndroidHardwareBufferPropertiesANDROID*   pProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const struct AHardwareBuffer*               buffer, VkAndroidHardwareBufferPropertiesANDROID*   pProperties);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetAndroidHardwareBufferPropertiesANDROID"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetAndroidHardwareBufferPropertiesANDROID\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, buffer, pProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetAndroidHardwareBufferPropertiesANDROID -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkDeviceAddress VKAPI_CALL vkGetBufferDeviceAddress(VkDevice                                    device, const VkBufferDeviceAddressInfo*            pInfo) {
    using Fn = VkDeviceAddress (VKAPI_CALL *)(VkDevice                                    device, const VkBufferDeviceAddressInfo*            pInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetBufferDeviceAddress"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetBufferDeviceAddress\n");
        return 0;
    }
    return fn(device, pInfo);
}
extern "C" VKAPI_ATTR VkDeviceAddress VKAPI_CALL vkGetBufferDeviceAddressEXT(VkDevice                                    device, const VkBufferDeviceAddressInfo*            pInfo) {
    using Fn = VkDeviceAddress (VKAPI_CALL *)(VkDevice                                    device, const VkBufferDeviceAddressInfo*            pInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetBufferDeviceAddressEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetBufferDeviceAddressEXT\n");
        return 0;
    }
    return fn(device, pInfo);
}
extern "C" VKAPI_ATTR VkDeviceAddress VKAPI_CALL vkGetBufferDeviceAddressKHR(VkDevice                                    device, const VkBufferDeviceAddressInfo*            pInfo) {
    using Fn = VkDeviceAddress (VKAPI_CALL *)(VkDevice                                    device, const VkBufferDeviceAddressInfo*            pInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetBufferDeviceAddressKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetBufferDeviceAddressKHR\n");
        return 0;
    }
    return fn(device, pInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetBufferMemoryRequirements(VkDevice                                    device, VkBuffer                                    buffer, VkMemoryRequirements*                       pMemoryRequirements) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkBuffer                                    buffer, VkMemoryRequirements*                       pMemoryRequirements);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetBufferMemoryRequirements"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetBufferMemoryRequirements\n");
        return;
    }
    return fn(device, buffer, pMemoryRequirements);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetBufferMemoryRequirements2(VkDevice                                    device, const VkBufferMemoryRequirementsInfo2*      pInfo, VkMemoryRequirements2*                      pMemoryRequirements) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkBufferMemoryRequirementsInfo2*      pInfo, VkMemoryRequirements2*                      pMemoryRequirements);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetBufferMemoryRequirements2"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetBufferMemoryRequirements2\n");
        return;
    }
    return fn(device, pInfo, pMemoryRequirements);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetBufferMemoryRequirements2KHR(VkDevice                                    device, const VkBufferMemoryRequirementsInfo2*      pInfo, VkMemoryRequirements2*                      pMemoryRequirements) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkBufferMemoryRequirementsInfo2*      pInfo, VkMemoryRequirements2*                      pMemoryRequirements);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetBufferMemoryRequirements2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetBufferMemoryRequirements2KHR\n");
        return;
    }
    return fn(device, pInfo, pMemoryRequirements);
}
extern "C" VKAPI_ATTR uint64_t VKAPI_CALL vkGetBufferOpaqueCaptureAddress(VkDevice                                    device, const VkBufferDeviceAddressInfo*            pInfo) {
    using Fn = uint64_t (VKAPI_CALL *)(VkDevice                                    device, const VkBufferDeviceAddressInfo*            pInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetBufferOpaqueCaptureAddress"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetBufferOpaqueCaptureAddress\n");
        return 0;
    }
    return fn(device, pInfo);
}
extern "C" VKAPI_ATTR uint64_t VKAPI_CALL vkGetBufferOpaqueCaptureAddressKHR(VkDevice                                    device, const VkBufferDeviceAddressInfo*            pInfo) {
    using Fn = uint64_t (VKAPI_CALL *)(VkDevice                                    device, const VkBufferDeviceAddressInfo*            pInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetBufferOpaqueCaptureAddressKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetBufferOpaqueCaptureAddressKHR\n");
        return 0;
    }
    return fn(device, pInfo);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetBufferOpaqueCaptureDescriptorDataEXT(VkDevice                                    device, const VkBufferCaptureDescriptorDataInfoEXT* pInfo, void*                                       pData) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkBufferCaptureDescriptorDataInfoEXT* pInfo, void*                                       pData);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetBufferOpaqueCaptureDescriptorDataEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetBufferOpaqueCaptureDescriptorDataEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pInfo, pData);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetBufferOpaqueCaptureDescriptorDataEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetCalibratedTimestampsEXT(VkDevice                                    device, uint32_t                                    timestampCount, const VkCalibratedTimestampInfoKHR*         pTimestampInfos, uint64_t*                                   pTimestamps, uint64_t*                                   pMaxDeviation) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, uint32_t                                    timestampCount, const VkCalibratedTimestampInfoKHR*         pTimestampInfos, uint64_t*                                   pTimestamps, uint64_t*                                   pMaxDeviation);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetCalibratedTimestampsEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetCalibratedTimestampsEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, timestampCount, pTimestampInfos, pTimestamps, pMaxDeviation);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetCalibratedTimestampsEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetCalibratedTimestampsKHR(VkDevice                                    device, uint32_t                                    timestampCount, const VkCalibratedTimestampInfoKHR*         pTimestampInfos, uint64_t*                                   pTimestamps, uint64_t*                                   pMaxDeviation) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, uint32_t                                    timestampCount, const VkCalibratedTimestampInfoKHR*         pTimestampInfos, uint64_t*                                   pTimestamps, uint64_t*                                   pMaxDeviation);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetCalibratedTimestampsKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetCalibratedTimestampsKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, timestampCount, pTimestampInfos, pTimestamps, pMaxDeviation);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetCalibratedTimestampsKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetCudaModuleCacheNV(VkDevice                                    device, VkCudaModuleNV                              module, size_t*                                     pCacheSize, void*                                       pCacheData) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkCudaModuleNV                              module, size_t*                                     pCacheSize, void*                                       pCacheData);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetCudaModuleCacheNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetCudaModuleCacheNV\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, module, pCacheSize, pCacheData);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetCudaModuleCacheNV -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR uint32_t VKAPI_CALL vkGetDeferredOperationMaxConcurrencyKHR(VkDevice                                    device, VkDeferredOperationKHR                      operation) {
    using Fn = uint32_t (VKAPI_CALL *)(VkDevice                                    device, VkDeferredOperationKHR                      operation);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDeferredOperationMaxConcurrencyKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDeferredOperationMaxConcurrencyKHR\n");
        return 0;
    }
    return fn(device, operation);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetDeferredOperationResultKHR(VkDevice                                    device, VkDeferredOperationKHR                      operation) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkDeferredOperationKHR                      operation);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDeferredOperationResultKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDeferredOperationResultKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, operation);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetDeferredOperationResultKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetDescriptorEXT(VkDevice                                    device, const VkDescriptorGetInfoEXT*               pDescriptorInfo, size_t                                      dataSize, void*                                       pDescriptor) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkDescriptorGetInfoEXT*               pDescriptorInfo, size_t                                      dataSize, void*                                       pDescriptor);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDescriptorEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDescriptorEXT\n");
        return;
    }
    return fn(device, pDescriptorInfo, dataSize, pDescriptor);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetDescriptorSetHostMappingVALVE(VkDevice                                    device, VkDescriptorSet                             descriptorSet, void**                                      ppData) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkDescriptorSet                             descriptorSet, void**                                      ppData);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDescriptorSetHostMappingVALVE"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDescriptorSetHostMappingVALVE\n");
        return;
    }
    return fn(device, descriptorSet, ppData);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetDescriptorSetLayoutBindingOffsetEXT(VkDevice                                    device, VkDescriptorSetLayout                       layout, uint32_t                                    binding, VkDeviceSize*                               pOffset) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkDescriptorSetLayout                       layout, uint32_t                                    binding, VkDeviceSize*                               pOffset);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDescriptorSetLayoutBindingOffsetEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDescriptorSetLayoutBindingOffsetEXT\n");
        return;
    }
    return fn(device, layout, binding, pOffset);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetDescriptorSetLayoutHostMappingInfoVALVE(VkDevice                                    device, const VkDescriptorSetBindingReferenceVALVE* pBindingReference, VkDescriptorSetLayoutHostMappingInfoVALVE*  pHostMapping) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkDescriptorSetBindingReferenceVALVE* pBindingReference, VkDescriptorSetLayoutHostMappingInfoVALVE*  pHostMapping);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDescriptorSetLayoutHostMappingInfoVALVE"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDescriptorSetLayoutHostMappingInfoVALVE\n");
        return;
    }
    return fn(device, pBindingReference, pHostMapping);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetDescriptorSetLayoutSizeEXT(VkDevice                                    device, VkDescriptorSetLayout                       layout, VkDeviceSize*                               pLayoutSizeInBytes) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkDescriptorSetLayout                       layout, VkDeviceSize*                               pLayoutSizeInBytes);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDescriptorSetLayoutSizeEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDescriptorSetLayoutSizeEXT\n");
        return;
    }
    return fn(device, layout, pLayoutSizeInBytes);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetDescriptorSetLayoutSupport(VkDevice                                    device, const VkDescriptorSetLayoutCreateInfo*      pCreateInfo, VkDescriptorSetLayoutSupport*               pSupport) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkDescriptorSetLayoutCreateInfo*      pCreateInfo, VkDescriptorSetLayoutSupport*               pSupport);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDescriptorSetLayoutSupport"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDescriptorSetLayoutSupport\n");
        return;
    }
    return fn(device, pCreateInfo, pSupport);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetDescriptorSetLayoutSupportKHR(VkDevice                                    device, const VkDescriptorSetLayoutCreateInfo*      pCreateInfo, VkDescriptorSetLayoutSupport*               pSupport) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkDescriptorSetLayoutCreateInfo*      pCreateInfo, VkDescriptorSetLayoutSupport*               pSupport);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDescriptorSetLayoutSupportKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDescriptorSetLayoutSupportKHR\n");
        return;
    }
    return fn(device, pCreateInfo, pSupport);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetDeviceAccelerationStructureCompatibilityKHR(VkDevice                                    device, const VkAccelerationStructureVersionInfoKHR* pVersionInfo, VkAccelerationStructureCompatibilityKHR*    pCompatibility) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkAccelerationStructureVersionInfoKHR* pVersionInfo, VkAccelerationStructureCompatibilityKHR*    pCompatibility);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDeviceAccelerationStructureCompatibilityKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDeviceAccelerationStructureCompatibilityKHR\n");
        return;
    }
    return fn(device, pVersionInfo, pCompatibility);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetDeviceBufferMemoryRequirements(VkDevice                                    device, const VkDeviceBufferMemoryRequirements*     pInfo, VkMemoryRequirements2*                      pMemoryRequirements) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkDeviceBufferMemoryRequirements*     pInfo, VkMemoryRequirements2*                      pMemoryRequirements);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDeviceBufferMemoryRequirements"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDeviceBufferMemoryRequirements\n");
        return;
    }
    return fn(device, pInfo, pMemoryRequirements);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetDeviceBufferMemoryRequirementsKHR(VkDevice                                    device, const VkDeviceBufferMemoryRequirements*     pInfo, VkMemoryRequirements2*                      pMemoryRequirements) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkDeviceBufferMemoryRequirements*     pInfo, VkMemoryRequirements2*                      pMemoryRequirements);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDeviceBufferMemoryRequirementsKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDeviceBufferMemoryRequirementsKHR\n");
        return;
    }
    return fn(device, pInfo, pMemoryRequirements);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetDeviceFaultInfoEXT(VkDevice                                    device, VkDeviceFaultCountsEXT*                     pFaultCounts, VkDeviceFaultInfoEXT*                       pFaultInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkDeviceFaultCountsEXT*                     pFaultCounts, VkDeviceFaultInfoEXT*                       pFaultInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDeviceFaultInfoEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDeviceFaultInfoEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pFaultCounts, pFaultInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetDeviceFaultInfoEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetDeviceGroupPeerMemoryFeatures(VkDevice                                    device, uint32_t                                    heapIndex, uint32_t                                    localDeviceIndex, uint32_t                                    remoteDeviceIndex, VkPeerMemoryFeatureFlags*                   pPeerMemoryFeatures) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, uint32_t                                    heapIndex, uint32_t                                    localDeviceIndex, uint32_t                                    remoteDeviceIndex, VkPeerMemoryFeatureFlags*                   pPeerMemoryFeatures);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDeviceGroupPeerMemoryFeatures"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDeviceGroupPeerMemoryFeatures\n");
        return;
    }
    return fn(device, heapIndex, localDeviceIndex, remoteDeviceIndex, pPeerMemoryFeatures);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetDeviceGroupPeerMemoryFeaturesKHR(VkDevice                                    device, uint32_t                                    heapIndex, uint32_t                                    localDeviceIndex, uint32_t                                    remoteDeviceIndex, VkPeerMemoryFeatureFlags*                   pPeerMemoryFeatures) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, uint32_t                                    heapIndex, uint32_t                                    localDeviceIndex, uint32_t                                    remoteDeviceIndex, VkPeerMemoryFeatureFlags*                   pPeerMemoryFeatures);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDeviceGroupPeerMemoryFeaturesKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDeviceGroupPeerMemoryFeaturesKHR\n");
        return;
    }
    return fn(device, heapIndex, localDeviceIndex, remoteDeviceIndex, pPeerMemoryFeatures);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetDeviceGroupPresentCapabilitiesKHR(VkDevice                                    device, VkDeviceGroupPresentCapabilitiesKHR*        pDeviceGroupPresentCapabilities) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkDeviceGroupPresentCapabilitiesKHR*        pDeviceGroupPresentCapabilities);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDeviceGroupPresentCapabilitiesKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDeviceGroupPresentCapabilitiesKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pDeviceGroupPresentCapabilities);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetDeviceGroupPresentCapabilitiesKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetDeviceGroupSurfacePresentModesKHR(VkDevice                                    device, VkSurfaceKHR                                surface, VkDeviceGroupPresentModeFlagsKHR*           pModes) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkSurfaceKHR                                surface, VkDeviceGroupPresentModeFlagsKHR*           pModes);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDeviceGroupSurfacePresentModesKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDeviceGroupSurfacePresentModesKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, surface, pModes);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetDeviceGroupSurfacePresentModesKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetDeviceImageMemoryRequirements(VkDevice                                    device, const VkDeviceImageMemoryRequirements*      pInfo, VkMemoryRequirements2*                      pMemoryRequirements) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkDeviceImageMemoryRequirements*      pInfo, VkMemoryRequirements2*                      pMemoryRequirements);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDeviceImageMemoryRequirements"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDeviceImageMemoryRequirements\n");
        return;
    }
    return fn(device, pInfo, pMemoryRequirements);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetDeviceImageMemoryRequirementsKHR(VkDevice                                    device, const VkDeviceImageMemoryRequirements*      pInfo, VkMemoryRequirements2*                      pMemoryRequirements) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkDeviceImageMemoryRequirements*      pInfo, VkMemoryRequirements2*                      pMemoryRequirements);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDeviceImageMemoryRequirementsKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDeviceImageMemoryRequirementsKHR\n");
        return;
    }
    return fn(device, pInfo, pMemoryRequirements);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetDeviceImageSparseMemoryRequirements(VkDevice                                    device, const VkDeviceImageMemoryRequirements*      pInfo, uint32_t*                                   pSparseMemoryRequirementCount, VkSparseImageMemoryRequirements2*           pSparseMemoryRequirements) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkDeviceImageMemoryRequirements*      pInfo, uint32_t*                                   pSparseMemoryRequirementCount, VkSparseImageMemoryRequirements2*           pSparseMemoryRequirements);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDeviceImageSparseMemoryRequirements"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDeviceImageSparseMemoryRequirements\n");
        return;
    }
    return fn(device, pInfo, pSparseMemoryRequirementCount, pSparseMemoryRequirements);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetDeviceImageSparseMemoryRequirementsKHR(VkDevice                                    device, const VkDeviceImageMemoryRequirements*      pInfo, uint32_t*                                   pSparseMemoryRequirementCount, VkSparseImageMemoryRequirements2*           pSparseMemoryRequirements) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkDeviceImageMemoryRequirements*      pInfo, uint32_t*                                   pSparseMemoryRequirementCount, VkSparseImageMemoryRequirements2*           pSparseMemoryRequirements);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDeviceImageSparseMemoryRequirementsKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDeviceImageSparseMemoryRequirementsKHR\n");
        return;
    }
    return fn(device, pInfo, pSparseMemoryRequirementCount, pSparseMemoryRequirements);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetDeviceImageSubresourceLayoutKHR(VkDevice                                    device, const VkDeviceImageSubresourceInfoKHR*      pInfo, VkSubresourceLayout2KHR*                    pLayout) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkDeviceImageSubresourceInfoKHR*      pInfo, VkSubresourceLayout2KHR*                    pLayout);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDeviceImageSubresourceLayoutKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDeviceImageSubresourceLayoutKHR\n");
        return;
    }
    return fn(device, pInfo, pLayout);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetDeviceMemoryCommitment(VkDevice                                    device, VkDeviceMemory                              memory, VkDeviceSize*                               pCommittedMemoryInBytes) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkDeviceMemory                              memory, VkDeviceSize*                               pCommittedMemoryInBytes);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDeviceMemoryCommitment"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDeviceMemoryCommitment\n");
        return;
    }
    return fn(device, memory, pCommittedMemoryInBytes);
}
extern "C" VKAPI_ATTR uint64_t VKAPI_CALL vkGetDeviceMemoryOpaqueCaptureAddress(VkDevice                                    device, const VkDeviceMemoryOpaqueCaptureAddressInfo* pInfo) {
    using Fn = uint64_t (VKAPI_CALL *)(VkDevice                                    device, const VkDeviceMemoryOpaqueCaptureAddressInfo* pInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDeviceMemoryOpaqueCaptureAddress"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDeviceMemoryOpaqueCaptureAddress\n");
        return 0;
    }
    return fn(device, pInfo);
}
extern "C" VKAPI_ATTR uint64_t VKAPI_CALL vkGetDeviceMemoryOpaqueCaptureAddressKHR(VkDevice                                    device, const VkDeviceMemoryOpaqueCaptureAddressInfo* pInfo) {
    using Fn = uint64_t (VKAPI_CALL *)(VkDevice                                    device, const VkDeviceMemoryOpaqueCaptureAddressInfo* pInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDeviceMemoryOpaqueCaptureAddressKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDeviceMemoryOpaqueCaptureAddressKHR\n");
        return 0;
    }
    return fn(device, pInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetDeviceMicromapCompatibilityEXT(VkDevice                                    device, const VkMicromapVersionInfoEXT*             pVersionInfo, VkAccelerationStructureCompatibilityKHR*    pCompatibility) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkMicromapVersionInfoEXT*             pVersionInfo, VkAccelerationStructureCompatibilityKHR*    pCompatibility);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDeviceMicromapCompatibilityEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDeviceMicromapCompatibilityEXT\n");
        return;
    }
    return fn(device, pVersionInfo, pCompatibility);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetDeviceQueue(VkDevice                                    device, uint32_t                                    queueFamilyIndex, uint32_t                                    queueIndex, VkQueue*                                    pQueue) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, uint32_t                                    queueFamilyIndex, uint32_t                                    queueIndex, VkQueue*                                    pQueue);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDeviceQueue"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDeviceQueue\n");
        return;
    }
    return fn(device, queueFamilyIndex, queueIndex, pQueue);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetDeviceQueue2(VkDevice                                    device, const VkDeviceQueueInfo2*                   pQueueInfo, VkQueue*                                    pQueue) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkDeviceQueueInfo2*                   pQueueInfo, VkQueue*                                    pQueue);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDeviceQueue2"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDeviceQueue2\n");
        return;
    }
    return fn(device, pQueueInfo, pQueue);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetDeviceSubpassShadingMaxWorkgroupSizeHUAWEI(VkDevice                                    device, VkRenderPass                                renderpass, VkExtent2D*                                 pMaxWorkgroupSize) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkRenderPass                                renderpass, VkExtent2D*                                 pMaxWorkgroupSize);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDeviceSubpassShadingMaxWorkgroupSizeHUAWEI"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDeviceSubpassShadingMaxWorkgroupSizeHUAWEI\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, renderpass, pMaxWorkgroupSize);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetDeviceSubpassShadingMaxWorkgroupSizeHUAWEI -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetDisplayModeProperties2KHR(VkPhysicalDevice                            physicalDevice, VkDisplayKHR                                display, uint32_t*                                   pPropertyCount, VkDisplayModeProperties2KHR*                pProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkDisplayKHR                                display, uint32_t*                                   pPropertyCount, VkDisplayModeProperties2KHR*                pProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetDisplayModeProperties2KHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetDisplayModeProperties2KHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDisplayModeProperties2KHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, display, pPropertyCount, pProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetDisplayModeProperties2KHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetDisplayModePropertiesKHR(VkPhysicalDevice                            physicalDevice, VkDisplayKHR                                display, uint32_t*                                   pPropertyCount, VkDisplayModePropertiesKHR*                 pProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkDisplayKHR                                display, uint32_t*                                   pPropertyCount, VkDisplayModePropertiesKHR*                 pProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetDisplayModePropertiesKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetDisplayModePropertiesKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDisplayModePropertiesKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, display, pPropertyCount, pProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetDisplayModePropertiesKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetDisplayPlaneCapabilities2KHR(VkPhysicalDevice                            physicalDevice, const VkDisplayPlaneInfo2KHR*               pDisplayPlaneInfo, VkDisplayPlaneCapabilities2KHR*             pCapabilities) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, const VkDisplayPlaneInfo2KHR*               pDisplayPlaneInfo, VkDisplayPlaneCapabilities2KHR*             pCapabilities);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetDisplayPlaneCapabilities2KHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetDisplayPlaneCapabilities2KHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDisplayPlaneCapabilities2KHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, pDisplayPlaneInfo, pCapabilities);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetDisplayPlaneCapabilities2KHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetDisplayPlaneCapabilitiesKHR(VkPhysicalDevice                            physicalDevice, VkDisplayModeKHR                            mode, uint32_t                                    planeIndex, VkDisplayPlaneCapabilitiesKHR*              pCapabilities) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkDisplayModeKHR                            mode, uint32_t                                    planeIndex, VkDisplayPlaneCapabilitiesKHR*              pCapabilities);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetDisplayPlaneCapabilitiesKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetDisplayPlaneCapabilitiesKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDisplayPlaneCapabilitiesKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, mode, planeIndex, pCapabilities);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetDisplayPlaneCapabilitiesKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetDisplayPlaneSupportedDisplaysKHR(VkPhysicalDevice                            physicalDevice, uint32_t                                    planeIndex, uint32_t*                                   pDisplayCount, VkDisplayKHR*                               pDisplays) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, uint32_t                                    planeIndex, uint32_t*                                   pDisplayCount, VkDisplayKHR*                               pDisplays);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetDisplayPlaneSupportedDisplaysKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetDisplayPlaneSupportedDisplaysKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDisplayPlaneSupportedDisplaysKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, planeIndex, pDisplayCount, pDisplays);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetDisplayPlaneSupportedDisplaysKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetDrmDisplayEXT(VkPhysicalDevice                            physicalDevice, int32_t                                     drmFd, uint32_t                                    connectorId, VkDisplayKHR*                               display) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, int32_t                                     drmFd, uint32_t                                    connectorId, VkDisplayKHR*                               display);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetDrmDisplayEXT"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetDrmDisplayEXT"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDrmDisplayEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, drmFd, connectorId, display);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetDrmDisplayEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetDynamicRenderingTilePropertiesQCOM(VkDevice                                    device, const VkRenderingInfo*                      pRenderingInfo, VkTilePropertiesQCOM*                       pProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkRenderingInfo*                      pRenderingInfo, VkTilePropertiesQCOM*                       pProperties);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetDynamicRenderingTilePropertiesQCOM"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetDynamicRenderingTilePropertiesQCOM\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pRenderingInfo, pProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetDynamicRenderingTilePropertiesQCOM -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetEncodedVideoSessionParametersKHR(VkDevice                                    device, const VkVideoEncodeSessionParametersGetInfoKHR* pVideoSessionParametersInfo, VkVideoEncodeSessionParametersFeedbackInfoKHR* pFeedbackInfo, size_t*                                     pDataSize, void*                                       pData) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkVideoEncodeSessionParametersGetInfoKHR* pVideoSessionParametersInfo, VkVideoEncodeSessionParametersFeedbackInfoKHR* pFeedbackInfo, size_t*                                     pDataSize, void*                                       pData);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetEncodedVideoSessionParametersKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetEncodedVideoSessionParametersKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pVideoSessionParametersInfo, pFeedbackInfo, pDataSize, pData);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetEncodedVideoSessionParametersKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetEventStatus(VkDevice                                    device, VkEvent                                     event) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkEvent                                     event);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetEventStatus"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetEventStatus\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, event);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetEventStatus -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetFenceFdKHR(VkDevice                                    device, const VkFenceGetFdInfoKHR*                  pGetFdInfo, int*                                        pFd) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkFenceGetFdInfoKHR*                  pGetFdInfo, int*                                        pFd);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetFenceFdKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetFenceFdKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pGetFdInfo, pFd);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetFenceFdKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetFenceStatus(VkDevice                                    device, VkFence                                     fence) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkFence                                     fence);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetFenceStatus"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetFenceStatus\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, fence);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetFenceStatus -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetFramebufferTilePropertiesQCOM(VkDevice                                    device, VkFramebuffer                               framebuffer, uint32_t*                                   pPropertiesCount, VkTilePropertiesQCOM*                       pProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkFramebuffer                               framebuffer, uint32_t*                                   pPropertiesCount, VkTilePropertiesQCOM*                       pProperties);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetFramebufferTilePropertiesQCOM"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetFramebufferTilePropertiesQCOM\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, framebuffer, pPropertiesCount, pProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetFramebufferTilePropertiesQCOM -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetGeneratedCommandsMemoryRequirementsNV(VkDevice                                    device, const VkGeneratedCommandsMemoryRequirementsInfoNV* pInfo, VkMemoryRequirements2*                      pMemoryRequirements) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkGeneratedCommandsMemoryRequirementsInfoNV* pInfo, VkMemoryRequirements2*                      pMemoryRequirements);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetGeneratedCommandsMemoryRequirementsNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetGeneratedCommandsMemoryRequirementsNV\n");
        return;
    }
    return fn(device, pInfo, pMemoryRequirements);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetImageDrmFormatModifierPropertiesEXT(VkDevice                                    device, VkImage                                     image, VkImageDrmFormatModifierPropertiesEXT*      pProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkImage                                     image, VkImageDrmFormatModifierPropertiesEXT*      pProperties);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetImageDrmFormatModifierPropertiesEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetImageDrmFormatModifierPropertiesEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, image, pProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetImageDrmFormatModifierPropertiesEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetImageMemoryRequirements(VkDevice                                    device, VkImage                                     image, VkMemoryRequirements*                       pMemoryRequirements) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkImage                                     image, VkMemoryRequirements*                       pMemoryRequirements);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetImageMemoryRequirements"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetImageMemoryRequirements\n");
        return;
    }
    return fn(device, image, pMemoryRequirements);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetImageMemoryRequirements2(VkDevice                                    device, const VkImageMemoryRequirementsInfo2*       pInfo, VkMemoryRequirements2*                      pMemoryRequirements) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkImageMemoryRequirementsInfo2*       pInfo, VkMemoryRequirements2*                      pMemoryRequirements);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetImageMemoryRequirements2"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetImageMemoryRequirements2\n");
        return;
    }
    return fn(device, pInfo, pMemoryRequirements);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetImageMemoryRequirements2KHR(VkDevice                                    device, const VkImageMemoryRequirementsInfo2*       pInfo, VkMemoryRequirements2*                      pMemoryRequirements) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkImageMemoryRequirementsInfo2*       pInfo, VkMemoryRequirements2*                      pMemoryRequirements);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetImageMemoryRequirements2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetImageMemoryRequirements2KHR\n");
        return;
    }
    return fn(device, pInfo, pMemoryRequirements);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetImageOpaqueCaptureDescriptorDataEXT(VkDevice                                    device, const VkImageCaptureDescriptorDataInfoEXT*  pInfo, void*                                       pData) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkImageCaptureDescriptorDataInfoEXT*  pInfo, void*                                       pData);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetImageOpaqueCaptureDescriptorDataEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetImageOpaqueCaptureDescriptorDataEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pInfo, pData);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetImageOpaqueCaptureDescriptorDataEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetImageSparseMemoryRequirements(VkDevice                                    device, VkImage                                     image, uint32_t*                                   pSparseMemoryRequirementCount, VkSparseImageMemoryRequirements*            pSparseMemoryRequirements) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkImage                                     image, uint32_t*                                   pSparseMemoryRequirementCount, VkSparseImageMemoryRequirements*            pSparseMemoryRequirements);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetImageSparseMemoryRequirements"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetImageSparseMemoryRequirements\n");
        return;
    }
    return fn(device, image, pSparseMemoryRequirementCount, pSparseMemoryRequirements);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetImageSparseMemoryRequirements2(VkDevice                                    device, const VkImageSparseMemoryRequirementsInfo2* pInfo, uint32_t*                                   pSparseMemoryRequirementCount, VkSparseImageMemoryRequirements2*           pSparseMemoryRequirements) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkImageSparseMemoryRequirementsInfo2* pInfo, uint32_t*                                   pSparseMemoryRequirementCount, VkSparseImageMemoryRequirements2*           pSparseMemoryRequirements);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetImageSparseMemoryRequirements2"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetImageSparseMemoryRequirements2\n");
        return;
    }
    return fn(device, pInfo, pSparseMemoryRequirementCount, pSparseMemoryRequirements);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetImageSparseMemoryRequirements2KHR(VkDevice                                    device, const VkImageSparseMemoryRequirementsInfo2* pInfo, uint32_t*                                   pSparseMemoryRequirementCount, VkSparseImageMemoryRequirements2*           pSparseMemoryRequirements) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkImageSparseMemoryRequirementsInfo2* pInfo, uint32_t*                                   pSparseMemoryRequirementCount, VkSparseImageMemoryRequirements2*           pSparseMemoryRequirements);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetImageSparseMemoryRequirements2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetImageSparseMemoryRequirements2KHR\n");
        return;
    }
    return fn(device, pInfo, pSparseMemoryRequirementCount, pSparseMemoryRequirements);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetImageSubresourceLayout(VkDevice                                    device, VkImage                                     image, const VkImageSubresource*                   pSubresource, VkSubresourceLayout*                        pLayout) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkImage                                     image, const VkImageSubresource*                   pSubresource, VkSubresourceLayout*                        pLayout);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetImageSubresourceLayout"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetImageSubresourceLayout\n");
        return;
    }
    return fn(device, image, pSubresource, pLayout);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetImageSubresourceLayout2EXT(VkDevice                                    device, VkImage                                     image, const VkImageSubresource2KHR*               pSubresource, VkSubresourceLayout2KHR*                    pLayout) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkImage                                     image, const VkImageSubresource2KHR*               pSubresource, VkSubresourceLayout2KHR*                    pLayout);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetImageSubresourceLayout2EXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetImageSubresourceLayout2EXT\n");
        return;
    }
    return fn(device, image, pSubresource, pLayout);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetImageSubresourceLayout2KHR(VkDevice                                    device, VkImage                                     image, const VkImageSubresource2KHR*               pSubresource, VkSubresourceLayout2KHR*                    pLayout) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkImage                                     image, const VkImageSubresource2KHR*               pSubresource, VkSubresourceLayout2KHR*                    pLayout);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetImageSubresourceLayout2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetImageSubresourceLayout2KHR\n");
        return;
    }
    return fn(device, image, pSubresource, pLayout);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetImageViewAddressNVX(VkDevice                                    device, VkImageView                                 imageView, VkImageViewAddressPropertiesNVX*            pProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkImageView                                 imageView, VkImageViewAddressPropertiesNVX*            pProperties);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetImageViewAddressNVX"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetImageViewAddressNVX\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, imageView, pProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetImageViewAddressNVX -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR uint32_t VKAPI_CALL vkGetImageViewHandleNVX(VkDevice                                    device, const VkImageViewHandleInfoNVX*             pInfo) {
    using Fn = uint32_t (VKAPI_CALL *)(VkDevice                                    device, const VkImageViewHandleInfoNVX*             pInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetImageViewHandleNVX"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetImageViewHandleNVX\n");
        return 0;
    }
    return fn(device, pInfo);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetImageViewOpaqueCaptureDescriptorDataEXT(VkDevice                                    device, const VkImageViewCaptureDescriptorDataInfoEXT* pInfo, void*                                       pData) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkImageViewCaptureDescriptorDataInfoEXT* pInfo, void*                                       pData);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetImageViewOpaqueCaptureDescriptorDataEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetImageViewOpaqueCaptureDescriptorDataEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pInfo, pData);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetImageViewOpaqueCaptureDescriptorDataEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetLatencyTimingsNV(VkDevice                                    device, VkSwapchainKHR                              swapchain, VkGetLatencyMarkerInfoNV*                   pLatencyMarkerInfo) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkSwapchainKHR                              swapchain, VkGetLatencyMarkerInfoNV*                   pLatencyMarkerInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetLatencyTimingsNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetLatencyTimingsNV\n");
        return;
    }
    return fn(device, swapchain, pLatencyMarkerInfo);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetMemoryAndroidHardwareBufferANDROID(VkDevice                                    device, const VkMemoryGetAndroidHardwareBufferInfoANDROID* pInfo, struct AHardwareBuffer**                    pBuffer) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkMemoryGetAndroidHardwareBufferInfoANDROID* pInfo, struct AHardwareBuffer**                    pBuffer);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetMemoryAndroidHardwareBufferANDROID"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetMemoryAndroidHardwareBufferANDROID\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pInfo, pBuffer);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetMemoryAndroidHardwareBufferANDROID -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetMemoryFdKHR(VkDevice                                    device, const VkMemoryGetFdInfoKHR*                 pGetFdInfo, int*                                        pFd) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkMemoryGetFdInfoKHR*                 pGetFdInfo, int*                                        pFd);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetMemoryFdKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetMemoryFdKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pGetFdInfo, pFd);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetMemoryFdKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetMemoryFdPropertiesKHR(VkDevice                                    device, VkExternalMemoryHandleTypeFlagBits          handleType, int                                         fd, VkMemoryFdPropertiesKHR*                    pMemoryFdProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkExternalMemoryHandleTypeFlagBits          handleType, int                                         fd, VkMemoryFdPropertiesKHR*                    pMemoryFdProperties);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetMemoryFdPropertiesKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetMemoryFdPropertiesKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, handleType, fd, pMemoryFdProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetMemoryFdPropertiesKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetMemoryHostPointerPropertiesEXT(VkDevice                                    device, VkExternalMemoryHandleTypeFlagBits          handleType, const void*                                 pHostPointer, VkMemoryHostPointerPropertiesEXT*           pMemoryHostPointerProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkExternalMemoryHandleTypeFlagBits          handleType, const void*                                 pHostPointer, VkMemoryHostPointerPropertiesEXT*           pMemoryHostPointerProperties);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetMemoryHostPointerPropertiesEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetMemoryHostPointerPropertiesEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, handleType, pHostPointer, pMemoryHostPointerProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetMemoryHostPointerPropertiesEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetMemoryRemoteAddressNV(VkDevice                                    device, const VkMemoryGetRemoteAddressInfoNV*       pMemoryGetRemoteAddressInfo, VkRemoteAddressNV*                          pAddress) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkMemoryGetRemoteAddressInfoNV*       pMemoryGetRemoteAddressInfo, VkRemoteAddressNV*                          pAddress);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetMemoryRemoteAddressNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetMemoryRemoteAddressNV\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pMemoryGetRemoteAddressInfo, pAddress);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetMemoryRemoteAddressNV -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetMicromapBuildSizesEXT(VkDevice                                    device, VkAccelerationStructureBuildTypeKHR         buildType, const VkMicromapBuildInfoEXT*               pBuildInfo, VkMicromapBuildSizesInfoEXT*                pSizeInfo) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkAccelerationStructureBuildTypeKHR         buildType, const VkMicromapBuildInfoEXT*               pBuildInfo, VkMicromapBuildSizesInfoEXT*                pSizeInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetMicromapBuildSizesEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetMicromapBuildSizesEXT\n");
        return;
    }
    return fn(device, buildType, pBuildInfo, pSizeInfo);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPastPresentationTimingGOOGLE(VkDevice                                    device, VkSwapchainKHR                              swapchain, uint32_t*                                   pPresentationTimingCount, VkPastPresentationTimingGOOGLE*             pPresentationTimings) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkSwapchainKHR                              swapchain, uint32_t*                                   pPresentationTimingCount, VkPastPresentationTimingGOOGLE*             pPresentationTimings);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetPastPresentationTimingGOOGLE"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPastPresentationTimingGOOGLE\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, swapchain, pPresentationTimingCount, pPresentationTimings);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPastPresentationTimingGOOGLE -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPerformanceParameterINTEL(VkDevice                                    device, VkPerformanceParameterTypeINTEL             parameter, VkPerformanceValueINTEL*                    pValue) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkPerformanceParameterTypeINTEL             parameter, VkPerformanceValueINTEL*                    pValue);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetPerformanceParameterINTEL"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPerformanceParameterINTEL\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, parameter, pValue);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPerformanceParameterINTEL -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceCalibrateableTimeDomainsEXT(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pTimeDomainCount, VkTimeDomainKHR*                            pTimeDomains) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pTimeDomainCount, VkTimeDomainKHR*                            pTimeDomains);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceCalibrateableTimeDomainsEXT"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceCalibrateableTimeDomainsEXT"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceCalibrateableTimeDomainsEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, pTimeDomainCount, pTimeDomains);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceCalibrateableTimeDomainsEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceCalibrateableTimeDomainsKHR(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pTimeDomainCount, VkTimeDomainKHR*                            pTimeDomains) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pTimeDomainCount, VkTimeDomainKHR*                            pTimeDomains);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceCalibrateableTimeDomainsKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceCalibrateableTimeDomainsKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceCalibrateableTimeDomainsKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, pTimeDomainCount, pTimeDomains);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceCalibrateableTimeDomainsKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceCooperativeMatrixPropertiesKHR(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pPropertyCount, VkCooperativeMatrixPropertiesKHR*           pProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pPropertyCount, VkCooperativeMatrixPropertiesKHR*           pProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceCooperativeMatrixPropertiesKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceCooperativeMatrixPropertiesKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceCooperativeMatrixPropertiesKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, pPropertyCount, pProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceCooperativeMatrixPropertiesKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceCooperativeMatrixPropertiesNV(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pPropertyCount, VkCooperativeMatrixPropertiesNV*            pProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pPropertyCount, VkCooperativeMatrixPropertiesNV*            pProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceCooperativeMatrixPropertiesNV"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceCooperativeMatrixPropertiesNV"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceCooperativeMatrixPropertiesNV\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, pPropertyCount, pProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceCooperativeMatrixPropertiesNV -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceDisplayPlaneProperties2KHR(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pPropertyCount, VkDisplayPlaneProperties2KHR*               pProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pPropertyCount, VkDisplayPlaneProperties2KHR*               pProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceDisplayPlaneProperties2KHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceDisplayPlaneProperties2KHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceDisplayPlaneProperties2KHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, pPropertyCount, pProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceDisplayPlaneProperties2KHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceDisplayPlanePropertiesKHR(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pPropertyCount, VkDisplayPlanePropertiesKHR*                pProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pPropertyCount, VkDisplayPlanePropertiesKHR*                pProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceDisplayPlanePropertiesKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceDisplayPlanePropertiesKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceDisplayPlanePropertiesKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, pPropertyCount, pProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceDisplayPlanePropertiesKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceDisplayProperties2KHR(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pPropertyCount, VkDisplayProperties2KHR*                    pProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pPropertyCount, VkDisplayProperties2KHR*                    pProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceDisplayProperties2KHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceDisplayProperties2KHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceDisplayProperties2KHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, pPropertyCount, pProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceDisplayProperties2KHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceDisplayPropertiesKHR(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pPropertyCount, VkDisplayPropertiesKHR*                     pProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pPropertyCount, VkDisplayPropertiesKHR*                     pProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceDisplayPropertiesKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceDisplayPropertiesKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceDisplayPropertiesKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, pPropertyCount, pProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceDisplayPropertiesKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceExternalBufferProperties(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceExternalBufferInfo*   pExternalBufferInfo, VkExternalBufferProperties*                 pExternalBufferProperties) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceExternalBufferInfo*   pExternalBufferInfo, VkExternalBufferProperties*                 pExternalBufferProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceExternalBufferProperties"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceExternalBufferProperties"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceExternalBufferProperties\n");
        return;
    }
    return fn(physicalDevice, pExternalBufferInfo, pExternalBufferProperties);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceExternalBufferPropertiesKHR(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceExternalBufferInfo*   pExternalBufferInfo, VkExternalBufferProperties*                 pExternalBufferProperties) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceExternalBufferInfo*   pExternalBufferInfo, VkExternalBufferProperties*                 pExternalBufferProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceExternalBufferPropertiesKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceExternalBufferPropertiesKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceExternalBufferPropertiesKHR\n");
        return;
    }
    return fn(physicalDevice, pExternalBufferInfo, pExternalBufferProperties);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceExternalFenceProperties(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceExternalFenceInfo*    pExternalFenceInfo, VkExternalFenceProperties*                  pExternalFenceProperties) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceExternalFenceInfo*    pExternalFenceInfo, VkExternalFenceProperties*                  pExternalFenceProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceExternalFenceProperties"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceExternalFenceProperties"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceExternalFenceProperties\n");
        return;
    }
    return fn(physicalDevice, pExternalFenceInfo, pExternalFenceProperties);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceExternalFencePropertiesKHR(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceExternalFenceInfo*    pExternalFenceInfo, VkExternalFenceProperties*                  pExternalFenceProperties) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceExternalFenceInfo*    pExternalFenceInfo, VkExternalFenceProperties*                  pExternalFenceProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceExternalFencePropertiesKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceExternalFencePropertiesKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceExternalFencePropertiesKHR\n");
        return;
    }
    return fn(physicalDevice, pExternalFenceInfo, pExternalFenceProperties);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceExternalImageFormatPropertiesNV(VkPhysicalDevice                            physicalDevice, VkFormat                                    format, VkImageType                                 type, VkImageTiling                               tiling, VkImageUsageFlags                           usage, VkImageCreateFlags                          flags, VkExternalMemoryHandleTypeFlagsNV           externalHandleType, VkExternalImageFormatPropertiesNV*          pExternalImageFormatProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkFormat                                    format, VkImageType                                 type, VkImageTiling                               tiling, VkImageUsageFlags                           usage, VkImageCreateFlags                          flags, VkExternalMemoryHandleTypeFlagsNV           externalHandleType, VkExternalImageFormatPropertiesNV*          pExternalImageFormatProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceExternalImageFormatPropertiesNV"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceExternalImageFormatPropertiesNV"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceExternalImageFormatPropertiesNV\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, format, type, tiling, usage, flags, externalHandleType, pExternalImageFormatProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceExternalImageFormatPropertiesNV -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceExternalSemaphoreProperties(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceExternalSemaphoreInfo* pExternalSemaphoreInfo, VkExternalSemaphoreProperties*              pExternalSemaphoreProperties) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceExternalSemaphoreInfo* pExternalSemaphoreInfo, VkExternalSemaphoreProperties*              pExternalSemaphoreProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceExternalSemaphoreProperties"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceExternalSemaphoreProperties"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceExternalSemaphoreProperties\n");
        return;
    }
    return fn(physicalDevice, pExternalSemaphoreInfo, pExternalSemaphoreProperties);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceExternalSemaphorePropertiesKHR(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceExternalSemaphoreInfo* pExternalSemaphoreInfo, VkExternalSemaphoreProperties*              pExternalSemaphoreProperties) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceExternalSemaphoreInfo* pExternalSemaphoreInfo, VkExternalSemaphoreProperties*              pExternalSemaphoreProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceExternalSemaphorePropertiesKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceExternalSemaphorePropertiesKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceExternalSemaphorePropertiesKHR\n");
        return;
    }
    return fn(physicalDevice, pExternalSemaphoreInfo, pExternalSemaphoreProperties);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceFeatures(VkPhysicalDevice                            physicalDevice, VkPhysicalDeviceFeatures*                   pFeatures) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkPhysicalDeviceFeatures*                   pFeatures);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceFeatures"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceFeatures"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceFeatures\n");
        return;
    }
    return fn(physicalDevice, pFeatures);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceFeatures2(VkPhysicalDevice                            physicalDevice, VkPhysicalDeviceFeatures2*                  pFeatures) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkPhysicalDeviceFeatures2*                  pFeatures);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceFeatures2"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceFeatures2"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceFeatures2\n");
        return;
    }
    return fn(physicalDevice, pFeatures);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceFeatures2KHR(VkPhysicalDevice                            physicalDevice, VkPhysicalDeviceFeatures2*                  pFeatures) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkPhysicalDeviceFeatures2*                  pFeatures);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceFeatures2KHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceFeatures2KHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceFeatures2KHR\n");
        return;
    }
    return fn(physicalDevice, pFeatures);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceFormatProperties(VkPhysicalDevice                            physicalDevice, VkFormat                                    format, VkFormatProperties*                         pFormatProperties) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkFormat                                    format, VkFormatProperties*                         pFormatProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceFormatProperties"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceFormatProperties"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceFormatProperties\n");
        return;
    }
    return fn(physicalDevice, format, pFormatProperties);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceFormatProperties2(VkPhysicalDevice                            physicalDevice, VkFormat                                    format, VkFormatProperties2*                        pFormatProperties) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkFormat                                    format, VkFormatProperties2*                        pFormatProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceFormatProperties2"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceFormatProperties2"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceFormatProperties2\n");
        return;
    }
    return fn(physicalDevice, format, pFormatProperties);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceFormatProperties2KHR(VkPhysicalDevice                            physicalDevice, VkFormat                                    format, VkFormatProperties2*                        pFormatProperties) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkFormat                                    format, VkFormatProperties2*                        pFormatProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceFormatProperties2KHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceFormatProperties2KHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceFormatProperties2KHR\n");
        return;
    }
    return fn(physicalDevice, format, pFormatProperties);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceFragmentShadingRatesKHR(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pFragmentShadingRateCount, VkPhysicalDeviceFragmentShadingRateKHR*     pFragmentShadingRates) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pFragmentShadingRateCount, VkPhysicalDeviceFragmentShadingRateKHR*     pFragmentShadingRates);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceFragmentShadingRatesKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceFragmentShadingRatesKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceFragmentShadingRatesKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, pFragmentShadingRateCount, pFragmentShadingRates);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceFragmentShadingRatesKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceImageFormatProperties(VkPhysicalDevice                            physicalDevice, VkFormat                                    format, VkImageType                                 type, VkImageTiling                               tiling, VkImageUsageFlags                           usage, VkImageCreateFlags                          flags, VkImageFormatProperties*                    pImageFormatProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkFormat                                    format, VkImageType                                 type, VkImageTiling                               tiling, VkImageUsageFlags                           usage, VkImageCreateFlags                          flags, VkImageFormatProperties*                    pImageFormatProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceImageFormatProperties"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceImageFormatProperties"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceImageFormatProperties\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, format, type, tiling, usage, flags, pImageFormatProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceImageFormatProperties -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceImageFormatProperties2(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceImageFormatInfo2*     pImageFormatInfo, VkImageFormatProperties2*                   pImageFormatProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceImageFormatInfo2*     pImageFormatInfo, VkImageFormatProperties2*                   pImageFormatProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceImageFormatProperties2"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceImageFormatProperties2"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceImageFormatProperties2\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, pImageFormatInfo, pImageFormatProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceImageFormatProperties2 -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceImageFormatProperties2KHR(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceImageFormatInfo2*     pImageFormatInfo, VkImageFormatProperties2*                   pImageFormatProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceImageFormatInfo2*     pImageFormatInfo, VkImageFormatProperties2*                   pImageFormatProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceImageFormatProperties2KHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceImageFormatProperties2KHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceImageFormatProperties2KHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, pImageFormatInfo, pImageFormatProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceImageFormatProperties2KHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceMemoryProperties(VkPhysicalDevice                            physicalDevice, VkPhysicalDeviceMemoryProperties*           pMemoryProperties) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkPhysicalDeviceMemoryProperties*           pMemoryProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceMemoryProperties"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceMemoryProperties"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceMemoryProperties\n");
        return;
    }
    return fn(physicalDevice, pMemoryProperties);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceMemoryProperties2(VkPhysicalDevice                            physicalDevice, VkPhysicalDeviceMemoryProperties2*          pMemoryProperties) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkPhysicalDeviceMemoryProperties2*          pMemoryProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceMemoryProperties2"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceMemoryProperties2"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceMemoryProperties2\n");
        return;
    }
    return fn(physicalDevice, pMemoryProperties);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceMemoryProperties2KHR(VkPhysicalDevice                            physicalDevice, VkPhysicalDeviceMemoryProperties2*          pMemoryProperties) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkPhysicalDeviceMemoryProperties2*          pMemoryProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceMemoryProperties2KHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceMemoryProperties2KHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceMemoryProperties2KHR\n");
        return;
    }
    return fn(physicalDevice, pMemoryProperties);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceMultisamplePropertiesEXT(VkPhysicalDevice                            physicalDevice, VkSampleCountFlagBits                       samples, VkMultisamplePropertiesEXT*                 pMultisampleProperties) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkSampleCountFlagBits                       samples, VkMultisamplePropertiesEXT*                 pMultisampleProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceMultisamplePropertiesEXT"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceMultisamplePropertiesEXT"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceMultisamplePropertiesEXT\n");
        return;
    }
    return fn(physicalDevice, samples, pMultisampleProperties);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceOpticalFlowImageFormatsNV(VkPhysicalDevice                            physicalDevice, const VkOpticalFlowImageFormatInfoNV*       pOpticalFlowImageFormatInfo, uint32_t*                                   pFormatCount, VkOpticalFlowImageFormatPropertiesNV*       pImageFormatProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, const VkOpticalFlowImageFormatInfoNV*       pOpticalFlowImageFormatInfo, uint32_t*                                   pFormatCount, VkOpticalFlowImageFormatPropertiesNV*       pImageFormatProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceOpticalFlowImageFormatsNV"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceOpticalFlowImageFormatsNV"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceOpticalFlowImageFormatsNV\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, pOpticalFlowImageFormatInfo, pFormatCount, pImageFormatProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceOpticalFlowImageFormatsNV -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDevicePresentRectanglesKHR(VkPhysicalDevice                            physicalDevice, VkSurfaceKHR                                surface, uint32_t*                                   pRectCount, VkRect2D*                                   pRects) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkSurfaceKHR                                surface, uint32_t*                                   pRectCount, VkRect2D*                                   pRects);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDevicePresentRectanglesKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDevicePresentRectanglesKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDevicePresentRectanglesKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, surface, pRectCount, pRects);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDevicePresentRectanglesKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceProperties(VkPhysicalDevice                            physicalDevice, VkPhysicalDeviceProperties*                 pProperties) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkPhysicalDeviceProperties*                 pProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceProperties"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceProperties"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceProperties\n");
        return;
    }
    return fn(physicalDevice, pProperties);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceProperties2(VkPhysicalDevice                            physicalDevice, VkPhysicalDeviceProperties2*                pProperties) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkPhysicalDeviceProperties2*                pProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceProperties2"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceProperties2"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceProperties2\n");
        return;
    }
    return fn(physicalDevice, pProperties);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceProperties2KHR(VkPhysicalDevice                            physicalDevice, VkPhysicalDeviceProperties2*                pProperties) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkPhysicalDeviceProperties2*                pProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceProperties2KHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceProperties2KHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceProperties2KHR\n");
        return;
    }
    return fn(physicalDevice, pProperties);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceQueueFamilyPerformanceQueryPassesKHR(VkPhysicalDevice                            physicalDevice, const VkQueryPoolPerformanceCreateInfoKHR*  pPerformanceQueryCreateInfo, uint32_t*                                   pNumPasses) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, const VkQueryPoolPerformanceCreateInfoKHR*  pPerformanceQueryCreateInfo, uint32_t*                                   pNumPasses);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceQueueFamilyPerformanceQueryPassesKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceQueueFamilyPerformanceQueryPassesKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceQueueFamilyPerformanceQueryPassesKHR\n");
        return;
    }
    return fn(physicalDevice, pPerformanceQueryCreateInfo, pNumPasses);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceQueueFamilyProperties(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pQueueFamilyPropertyCount, VkQueueFamilyProperties*                    pQueueFamilyProperties) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pQueueFamilyPropertyCount, VkQueueFamilyProperties*                    pQueueFamilyProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceQueueFamilyProperties"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceQueueFamilyProperties"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceQueueFamilyProperties\n");
        return;
    }
    return fn(physicalDevice, pQueueFamilyPropertyCount, pQueueFamilyProperties);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceQueueFamilyProperties2(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pQueueFamilyPropertyCount, VkQueueFamilyProperties2*                   pQueueFamilyProperties) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pQueueFamilyPropertyCount, VkQueueFamilyProperties2*                   pQueueFamilyProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceQueueFamilyProperties2"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceQueueFamilyProperties2"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceQueueFamilyProperties2\n");
        return;
    }
    return fn(physicalDevice, pQueueFamilyPropertyCount, pQueueFamilyProperties);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceQueueFamilyProperties2KHR(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pQueueFamilyPropertyCount, VkQueueFamilyProperties2*                   pQueueFamilyProperties) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pQueueFamilyPropertyCount, VkQueueFamilyProperties2*                   pQueueFamilyProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceQueueFamilyProperties2KHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceQueueFamilyProperties2KHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceQueueFamilyProperties2KHR\n");
        return;
    }
    return fn(physicalDevice, pQueueFamilyPropertyCount, pQueueFamilyProperties);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceSparseImageFormatProperties(VkPhysicalDevice                            physicalDevice, VkFormat                                    format, VkImageType                                 type, VkSampleCountFlagBits                       samples, VkImageUsageFlags                           usage, VkImageTiling                               tiling, uint32_t*                                   pPropertyCount, VkSparseImageFormatProperties*              pProperties) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkFormat                                    format, VkImageType                                 type, VkSampleCountFlagBits                       samples, VkImageUsageFlags                           usage, VkImageTiling                               tiling, uint32_t*                                   pPropertyCount, VkSparseImageFormatProperties*              pProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceSparseImageFormatProperties"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceSparseImageFormatProperties"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceSparseImageFormatProperties\n");
        return;
    }
    return fn(physicalDevice, format, type, samples, usage, tiling, pPropertyCount, pProperties);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceSparseImageFormatProperties2(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceSparseImageFormatInfo2* pFormatInfo, uint32_t*                                   pPropertyCount, VkSparseImageFormatProperties2*             pProperties) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceSparseImageFormatInfo2* pFormatInfo, uint32_t*                                   pPropertyCount, VkSparseImageFormatProperties2*             pProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceSparseImageFormatProperties2"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceSparseImageFormatProperties2"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceSparseImageFormatProperties2\n");
        return;
    }
    return fn(physicalDevice, pFormatInfo, pPropertyCount, pProperties);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPhysicalDeviceSparseImageFormatProperties2KHR(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceSparseImageFormatInfo2* pFormatInfo, uint32_t*                                   pPropertyCount, VkSparseImageFormatProperties2*             pProperties) {
    using Fn = void (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceSparseImageFormatInfo2* pFormatInfo, uint32_t*                                   pPropertyCount, VkSparseImageFormatProperties2*             pProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceSparseImageFormatProperties2KHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceSparseImageFormatProperties2KHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceSparseImageFormatProperties2KHR\n");
        return;
    }
    return fn(physicalDevice, pFormatInfo, pPropertyCount, pProperties);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceSupportedFramebufferMixedSamplesCombinationsNV(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pCombinationCount, VkFramebufferMixedSamplesCombinationNV*     pCombinations) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pCombinationCount, VkFramebufferMixedSamplesCombinationNV*     pCombinations);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceSupportedFramebufferMixedSamplesCombinationsNV"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceSupportedFramebufferMixedSamplesCombinationsNV"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceSupportedFramebufferMixedSamplesCombinationsNV\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, pCombinationCount, pCombinations);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceSupportedFramebufferMixedSamplesCombinationsNV -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceSurfaceCapabilities2EXT(VkPhysicalDevice                            physicalDevice, VkSurfaceKHR                                surface, VkSurfaceCapabilities2EXT*                  pSurfaceCapabilities) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkSurfaceKHR                                surface, VkSurfaceCapabilities2EXT*                  pSurfaceCapabilities);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceSurfaceCapabilities2EXT"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceSurfaceCapabilities2EXT"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceSurfaceCapabilities2EXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, surface, pSurfaceCapabilities);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceSurfaceCapabilities2EXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceSurfaceCapabilities2KHR(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceSurfaceInfo2KHR*      pSurfaceInfo, VkSurfaceCapabilities2KHR*                  pSurfaceCapabilities) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceSurfaceInfo2KHR*      pSurfaceInfo, VkSurfaceCapabilities2KHR*                  pSurfaceCapabilities);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceSurfaceCapabilities2KHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceSurfaceCapabilities2KHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceSurfaceCapabilities2KHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, pSurfaceInfo, pSurfaceCapabilities);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceSurfaceCapabilities2KHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceSurfaceCapabilitiesKHR(VkPhysicalDevice                            physicalDevice, VkSurfaceKHR                                surface, VkSurfaceCapabilitiesKHR*                   pSurfaceCapabilities) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkSurfaceKHR                                surface, VkSurfaceCapabilitiesKHR*                   pSurfaceCapabilities);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceSurfaceCapabilitiesKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceSurfaceCapabilitiesKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceSurfaceCapabilitiesKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, surface, pSurfaceCapabilities);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceSurfaceCapabilitiesKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceSurfaceFormats2KHR(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceSurfaceInfo2KHR*      pSurfaceInfo, uint32_t*                                   pSurfaceFormatCount, VkSurfaceFormat2KHR*                        pSurfaceFormats) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceSurfaceInfo2KHR*      pSurfaceInfo, uint32_t*                                   pSurfaceFormatCount, VkSurfaceFormat2KHR*                        pSurfaceFormats);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceSurfaceFormats2KHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceSurfaceFormats2KHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceSurfaceFormats2KHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, pSurfaceInfo, pSurfaceFormatCount, pSurfaceFormats);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceSurfaceFormats2KHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceSurfaceFormatsKHR(VkPhysicalDevice                            physicalDevice, VkSurfaceKHR                                surface, uint32_t*                                   pSurfaceFormatCount, VkSurfaceFormatKHR*                         pSurfaceFormats) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkSurfaceKHR                                surface, uint32_t*                                   pSurfaceFormatCount, VkSurfaceFormatKHR*                         pSurfaceFormats);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceSurfaceFormatsKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceSurfaceFormatsKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceSurfaceFormatsKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, surface, pSurfaceFormatCount, pSurfaceFormats);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceSurfaceFormatsKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceSurfacePresentModesKHR(VkPhysicalDevice                            physicalDevice, VkSurfaceKHR                                surface, uint32_t*                                   pPresentModeCount, VkPresentModeKHR*                           pPresentModes) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkSurfaceKHR                                surface, uint32_t*                                   pPresentModeCount, VkPresentModeKHR*                           pPresentModes);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceSurfacePresentModesKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceSurfacePresentModesKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceSurfacePresentModesKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, surface, pPresentModeCount, pPresentModes);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceSurfacePresentModesKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceSurfaceSupportKHR(VkPhysicalDevice                            physicalDevice, uint32_t                                    queueFamilyIndex, VkSurfaceKHR                                surface, VkBool32*                                   pSupported) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, uint32_t                                    queueFamilyIndex, VkSurfaceKHR                                surface, VkBool32*                                   pSupported);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceSurfaceSupportKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceSurfaceSupportKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceSurfaceSupportKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, queueFamilyIndex, surface, pSupported);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceSurfaceSupportKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceToolProperties(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pToolCount, VkPhysicalDeviceToolProperties*             pToolProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pToolCount, VkPhysicalDeviceToolProperties*             pToolProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceToolProperties"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceToolProperties"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceToolProperties\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, pToolCount, pToolProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceToolProperties -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceToolPropertiesEXT(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pToolCount, VkPhysicalDeviceToolProperties*             pToolProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, uint32_t*                                   pToolCount, VkPhysicalDeviceToolProperties*             pToolProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceToolPropertiesEXT"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceToolPropertiesEXT"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceToolPropertiesEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, pToolCount, pToolProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceToolPropertiesEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceVideoCapabilitiesKHR(VkPhysicalDevice                            physicalDevice, const VkVideoProfileInfoKHR*                pVideoProfile, VkVideoCapabilitiesKHR*                     pCapabilities) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, const VkVideoProfileInfoKHR*                pVideoProfile, VkVideoCapabilitiesKHR*                     pCapabilities);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceVideoCapabilitiesKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceVideoCapabilitiesKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceVideoCapabilitiesKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, pVideoProfile, pCapabilities);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceVideoCapabilitiesKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceVideoEncodeQualityLevelPropertiesKHR(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceVideoEncodeQualityLevelInfoKHR* pQualityLevelInfo, VkVideoEncodeQualityLevelPropertiesKHR*     pQualityLevelProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceVideoEncodeQualityLevelInfoKHR* pQualityLevelInfo, VkVideoEncodeQualityLevelPropertiesKHR*     pQualityLevelProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceVideoEncodeQualityLevelPropertiesKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceVideoEncodeQualityLevelPropertiesKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceVideoEncodeQualityLevelPropertiesKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, pQualityLevelInfo, pQualityLevelProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceVideoEncodeQualityLevelPropertiesKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPhysicalDeviceVideoFormatPropertiesKHR(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceVideoFormatInfoKHR*   pVideoFormatInfo, uint32_t*                                   pVideoFormatPropertyCount, VkVideoFormatPropertiesKHR*                 pVideoFormatProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, const VkPhysicalDeviceVideoFormatInfoKHR*   pVideoFormatInfo, uint32_t*                                   pVideoFormatPropertyCount, VkVideoFormatPropertiesKHR*                 pVideoFormatProperties);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceVideoFormatPropertiesKHR"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkGetPhysicalDeviceVideoFormatPropertiesKHR"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPhysicalDeviceVideoFormatPropertiesKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, pVideoFormatInfo, pVideoFormatPropertyCount, pVideoFormatProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPhysicalDeviceVideoFormatPropertiesKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPipelineCacheData(VkDevice                                    device, VkPipelineCache                             pipelineCache, size_t*                                     pDataSize, void*                                       pData) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkPipelineCache                             pipelineCache, size_t*                                     pDataSize, void*                                       pData);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetPipelineCacheData"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPipelineCacheData\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pipelineCache, pDataSize, pData);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPipelineCacheData -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPipelineExecutableInternalRepresentationsKHR(VkDevice                                    device, const VkPipelineExecutableInfoKHR*          pExecutableInfo, uint32_t*                                   pInternalRepresentationCount, VkPipelineExecutableInternalRepresentationKHR* pInternalRepresentations) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkPipelineExecutableInfoKHR*          pExecutableInfo, uint32_t*                                   pInternalRepresentationCount, VkPipelineExecutableInternalRepresentationKHR* pInternalRepresentations);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetPipelineExecutableInternalRepresentationsKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPipelineExecutableInternalRepresentationsKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pExecutableInfo, pInternalRepresentationCount, pInternalRepresentations);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPipelineExecutableInternalRepresentationsKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPipelineExecutablePropertiesKHR(VkDevice                                    device, const VkPipelineInfoKHR*                    pPipelineInfo, uint32_t*                                   pExecutableCount, VkPipelineExecutablePropertiesKHR*          pProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkPipelineInfoKHR*                    pPipelineInfo, uint32_t*                                   pExecutableCount, VkPipelineExecutablePropertiesKHR*          pProperties);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetPipelineExecutablePropertiesKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPipelineExecutablePropertiesKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pPipelineInfo, pExecutableCount, pProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPipelineExecutablePropertiesKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPipelineExecutableStatisticsKHR(VkDevice                                    device, const VkPipelineExecutableInfoKHR*          pExecutableInfo, uint32_t*                                   pStatisticCount, VkPipelineExecutableStatisticKHR*           pStatistics) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkPipelineExecutableInfoKHR*          pExecutableInfo, uint32_t*                                   pStatisticCount, VkPipelineExecutableStatisticKHR*           pStatistics);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetPipelineExecutableStatisticsKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPipelineExecutableStatisticsKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pExecutableInfo, pStatisticCount, pStatistics);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPipelineExecutableStatisticsKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkDeviceAddress VKAPI_CALL vkGetPipelineIndirectDeviceAddressNV(VkDevice                                    device, const VkPipelineIndirectDeviceAddressInfoNV* pInfo) {
    using Fn = VkDeviceAddress (VKAPI_CALL *)(VkDevice                                    device, const VkPipelineIndirectDeviceAddressInfoNV* pInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetPipelineIndirectDeviceAddressNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPipelineIndirectDeviceAddressNV\n");
        return 0;
    }
    return fn(device, pInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPipelineIndirectMemoryRequirementsNV(VkDevice                                    device, const VkComputePipelineCreateInfo*          pCreateInfo, VkMemoryRequirements2*                      pMemoryRequirements) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkComputePipelineCreateInfo*          pCreateInfo, VkMemoryRequirements2*                      pMemoryRequirements);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetPipelineIndirectMemoryRequirementsNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPipelineIndirectMemoryRequirementsNV\n");
        return;
    }
    return fn(device, pCreateInfo, pMemoryRequirements);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetPipelinePropertiesEXT(VkDevice                                    device, const VkPipelineInfoEXT*                    pPipelineInfo, VkBaseOutStructure*                         pPipelineProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkPipelineInfoEXT*                    pPipelineInfo, VkBaseOutStructure*                         pPipelineProperties);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetPipelinePropertiesEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPipelinePropertiesEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pPipelineInfo, pPipelineProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetPipelinePropertiesEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPrivateData(VkDevice                                    device, VkObjectType                                objectType, uint64_t                                    objectHandle, VkPrivateDataSlot                           privateDataSlot, uint64_t*                                   pData) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkObjectType                                objectType, uint64_t                                    objectHandle, VkPrivateDataSlot                           privateDataSlot, uint64_t*                                   pData);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetPrivateData"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPrivateData\n");
        return;
    }
    return fn(device, objectType, objectHandle, privateDataSlot, pData);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetPrivateDataEXT(VkDevice                                    device, VkObjectType                                objectType, uint64_t                                    objectHandle, VkPrivateDataSlot                           privateDataSlot, uint64_t*                                   pData) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkObjectType                                objectType, uint64_t                                    objectHandle, VkPrivateDataSlot                           privateDataSlot, uint64_t*                                   pData);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetPrivateDataEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetPrivateDataEXT\n");
        return;
    }
    return fn(device, objectType, objectHandle, privateDataSlot, pData);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetQueryPoolResults(VkDevice                                    device, VkQueryPool                                 queryPool, uint32_t                                    firstQuery, uint32_t                                    queryCount, size_t                                      dataSize, void*                                       pData, VkDeviceSize                                stride, VkQueryResultFlags                          flags) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkQueryPool                                 queryPool, uint32_t                                    firstQuery, uint32_t                                    queryCount, size_t                                      dataSize, void*                                       pData, VkDeviceSize                                stride, VkQueryResultFlags                          flags);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetQueryPoolResults"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetQueryPoolResults\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, queryPool, firstQuery, queryCount, dataSize, pData, stride, flags);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetQueryPoolResults -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetQueueCheckpointData2NV(VkQueue                                     queue, uint32_t*                                   pCheckpointDataCount, VkCheckpointData2NV*                        pCheckpointData) {
    using Fn = void (VKAPI_CALL *)(VkQueue                                     queue, uint32_t*                                   pCheckpointDataCount, VkCheckpointData2NV*                        pCheckpointData);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkGetQueueCheckpointData2NV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetQueueCheckpointData2NV\n");
        return;
    }
    return fn(queue, pCheckpointDataCount, pCheckpointData);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetQueueCheckpointDataNV(VkQueue                                     queue, uint32_t*                                   pCheckpointDataCount, VkCheckpointDataNV*                         pCheckpointData) {
    using Fn = void (VKAPI_CALL *)(VkQueue                                     queue, uint32_t*                                   pCheckpointDataCount, VkCheckpointDataNV*                         pCheckpointData);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkGetQueueCheckpointDataNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetQueueCheckpointDataNV\n");
        return;
    }
    return fn(queue, pCheckpointDataCount, pCheckpointData);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetRayTracingCaptureReplayShaderGroupHandlesKHR(VkDevice                                    device, VkPipeline                                  pipeline, uint32_t                                    firstGroup, uint32_t                                    groupCount, size_t                                      dataSize, void*                                       pData) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkPipeline                                  pipeline, uint32_t                                    firstGroup, uint32_t                                    groupCount, size_t                                      dataSize, void*                                       pData);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetRayTracingCaptureReplayShaderGroupHandlesKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetRayTracingCaptureReplayShaderGroupHandlesKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pipeline, firstGroup, groupCount, dataSize, pData);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetRayTracingCaptureReplayShaderGroupHandlesKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetRayTracingShaderGroupHandlesKHR(VkDevice                                    device, VkPipeline                                  pipeline, uint32_t                                    firstGroup, uint32_t                                    groupCount, size_t                                      dataSize, void*                                       pData) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkPipeline                                  pipeline, uint32_t                                    firstGroup, uint32_t                                    groupCount, size_t                                      dataSize, void*                                       pData);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetRayTracingShaderGroupHandlesKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetRayTracingShaderGroupHandlesKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pipeline, firstGroup, groupCount, dataSize, pData);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetRayTracingShaderGroupHandlesKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetRayTracingShaderGroupHandlesNV(VkDevice                                    device, VkPipeline                                  pipeline, uint32_t                                    firstGroup, uint32_t                                    groupCount, size_t                                      dataSize, void*                                       pData) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkPipeline                                  pipeline, uint32_t                                    firstGroup, uint32_t                                    groupCount, size_t                                      dataSize, void*                                       pData);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetRayTracingShaderGroupHandlesNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetRayTracingShaderGroupHandlesNV\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pipeline, firstGroup, groupCount, dataSize, pData);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetRayTracingShaderGroupHandlesNV -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkDeviceSize VKAPI_CALL vkGetRayTracingShaderGroupStackSizeKHR(VkDevice                                    device, VkPipeline                                  pipeline, uint32_t                                    group, VkShaderGroupShaderKHR                      groupShader) {
    using Fn = VkDeviceSize (VKAPI_CALL *)(VkDevice                                    device, VkPipeline                                  pipeline, uint32_t                                    group, VkShaderGroupShaderKHR                      groupShader);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetRayTracingShaderGroupStackSizeKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetRayTracingShaderGroupStackSizeKHR\n");
        return 0;
    }
    return fn(device, pipeline, group, groupShader);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetRefreshCycleDurationGOOGLE(VkDevice                                    device, VkSwapchainKHR                              swapchain, VkRefreshCycleDurationGOOGLE*               pDisplayTimingProperties) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkSwapchainKHR                              swapchain, VkRefreshCycleDurationGOOGLE*               pDisplayTimingProperties);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetRefreshCycleDurationGOOGLE"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetRefreshCycleDurationGOOGLE\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, swapchain, pDisplayTimingProperties);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetRefreshCycleDurationGOOGLE -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetRenderAreaGranularity(VkDevice                                    device, VkRenderPass                                renderPass, VkExtent2D*                                 pGranularity) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkRenderPass                                renderPass, VkExtent2D*                                 pGranularity);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetRenderAreaGranularity"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetRenderAreaGranularity\n");
        return;
    }
    return fn(device, renderPass, pGranularity);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetRenderingAreaGranularityKHR(VkDevice                                    device, const VkRenderingAreaInfoKHR*               pRenderingAreaInfo, VkExtent2D*                                 pGranularity) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkRenderingAreaInfoKHR*               pRenderingAreaInfo, VkExtent2D*                                 pGranularity);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetRenderingAreaGranularityKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetRenderingAreaGranularityKHR\n");
        return;
    }
    return fn(device, pRenderingAreaInfo, pGranularity);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetSamplerOpaqueCaptureDescriptorDataEXT(VkDevice                                    device, const VkSamplerCaptureDescriptorDataInfoEXT* pInfo, void*                                       pData) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkSamplerCaptureDescriptorDataInfoEXT* pInfo, void*                                       pData);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetSamplerOpaqueCaptureDescriptorDataEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetSamplerOpaqueCaptureDescriptorDataEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pInfo, pData);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetSamplerOpaqueCaptureDescriptorDataEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetSemaphoreCounterValue(VkDevice                                    device, VkSemaphore                                 semaphore, uint64_t*                                   pValue) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkSemaphore                                 semaphore, uint64_t*                                   pValue);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetSemaphoreCounterValue"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetSemaphoreCounterValue\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, semaphore, pValue);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetSemaphoreCounterValue -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetSemaphoreCounterValueKHR(VkDevice                                    device, VkSemaphore                                 semaphore, uint64_t*                                   pValue) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkSemaphore                                 semaphore, uint64_t*                                   pValue);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetSemaphoreCounterValueKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetSemaphoreCounterValueKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, semaphore, pValue);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetSemaphoreCounterValueKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetSemaphoreFdKHR(VkDevice                                    device, const VkSemaphoreGetFdInfoKHR*              pGetFdInfo, int*                                        pFd) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkSemaphoreGetFdInfoKHR*              pGetFdInfo, int*                                        pFd);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetSemaphoreFdKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetSemaphoreFdKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pGetFdInfo, pFd);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetSemaphoreFdKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetShaderBinaryDataEXT(VkDevice                                    device, VkShaderEXT                                 shader, size_t*                                     pDataSize, void*                                       pData) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkShaderEXT                                 shader, size_t*                                     pDataSize, void*                                       pData);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetShaderBinaryDataEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetShaderBinaryDataEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, shader, pDataSize, pData);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetShaderBinaryDataEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetShaderInfoAMD(VkDevice                                    device, VkPipeline                                  pipeline, VkShaderStageFlagBits                       shaderStage, VkShaderInfoTypeAMD                         infoType, size_t*                                     pInfoSize, void*                                       pInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkPipeline                                  pipeline, VkShaderStageFlagBits                       shaderStage, VkShaderInfoTypeAMD                         infoType, size_t*                                     pInfoSize, void*                                       pInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetShaderInfoAMD"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetShaderInfoAMD\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pipeline, shaderStage, infoType, pInfoSize, pInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetShaderInfoAMD -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetShaderModuleCreateInfoIdentifierEXT(VkDevice                                    device, const VkShaderModuleCreateInfo*             pCreateInfo, VkShaderModuleIdentifierEXT*                pIdentifier) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, const VkShaderModuleCreateInfo*             pCreateInfo, VkShaderModuleIdentifierEXT*                pIdentifier);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetShaderModuleCreateInfoIdentifierEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetShaderModuleCreateInfoIdentifierEXT\n");
        return;
    }
    return fn(device, pCreateInfo, pIdentifier);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkGetShaderModuleIdentifierEXT(VkDevice                                    device, VkShaderModule                              shaderModule, VkShaderModuleIdentifierEXT*                pIdentifier) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkShaderModule                              shaderModule, VkShaderModuleIdentifierEXT*                pIdentifier);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetShaderModuleIdentifierEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetShaderModuleIdentifierEXT\n");
        return;
    }
    return fn(device, shaderModule, pIdentifier);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetSwapchainCounterEXT(VkDevice                                    device, VkSwapchainKHR                              swapchain, VkSurfaceCounterFlagBitsEXT                 counter, uint64_t*                                   pCounterValue) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkSwapchainKHR                              swapchain, VkSurfaceCounterFlagBitsEXT                 counter, uint64_t*                                   pCounterValue);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetSwapchainCounterEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetSwapchainCounterEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, swapchain, counter, pCounterValue);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetSwapchainCounterEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetSwapchainImagesKHR(VkDevice                                    device, VkSwapchainKHR                              swapchain, uint32_t*                                   pSwapchainImageCount, VkImage*                                    pSwapchainImages) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkSwapchainKHR                              swapchain, uint32_t*                                   pSwapchainImageCount, VkImage*                                    pSwapchainImages);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetSwapchainImagesKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetSwapchainImagesKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, swapchain, pSwapchainImageCount, pSwapchainImages);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetSwapchainImagesKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetSwapchainStatusKHR(VkDevice                                    device, VkSwapchainKHR                              swapchain) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkSwapchainKHR                              swapchain);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetSwapchainStatusKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetSwapchainStatusKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, swapchain);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetSwapchainStatusKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetValidationCacheDataEXT(VkDevice                                    device, VkValidationCacheEXT                        validationCache, size_t*                                     pDataSize, void*                                       pData) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkValidationCacheEXT                        validationCache, size_t*                                     pDataSize, void*                                       pData);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetValidationCacheDataEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetValidationCacheDataEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, validationCache, pDataSize, pData);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetValidationCacheDataEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkGetVideoSessionMemoryRequirementsKHR(VkDevice                                    device, VkVideoSessionKHR                           videoSession, uint32_t*                                   pMemoryRequirementsCount, VkVideoSessionMemoryRequirementsKHR*        pMemoryRequirements) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkVideoSessionKHR                           videoSession, uint32_t*                                   pMemoryRequirementsCount, VkVideoSessionMemoryRequirementsKHR*        pMemoryRequirements);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkGetVideoSessionMemoryRequirementsKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkGetVideoSessionMemoryRequirementsKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, videoSession, pMemoryRequirementsCount, pMemoryRequirements);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkGetVideoSessionMemoryRequirementsKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkImportFenceFdKHR(VkDevice                                    device, const VkImportFenceFdInfoKHR*               pImportFenceFdInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkImportFenceFdInfoKHR*               pImportFenceFdInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkImportFenceFdKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkImportFenceFdKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pImportFenceFdInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkImportFenceFdKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkImportSemaphoreFdKHR(VkDevice                                    device, const VkImportSemaphoreFdInfoKHR*           pImportSemaphoreFdInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkImportSemaphoreFdInfoKHR*           pImportSemaphoreFdInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkImportSemaphoreFdKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkImportSemaphoreFdKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pImportSemaphoreFdInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkImportSemaphoreFdKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkInitializePerformanceApiINTEL(VkDevice                                    device, const VkInitializePerformanceApiInfoINTEL*  pInitializeInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkInitializePerformanceApiInfoINTEL*  pInitializeInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkInitializePerformanceApiINTEL"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkInitializePerformanceApiINTEL\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pInitializeInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkInitializePerformanceApiINTEL -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkInvalidateMappedMemoryRanges(VkDevice                                    device, uint32_t                                    memoryRangeCount, const VkMappedMemoryRange*                  pMemoryRanges) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, uint32_t                                    memoryRangeCount, const VkMappedMemoryRange*                  pMemoryRanges);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkInvalidateMappedMemoryRanges"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkInvalidateMappedMemoryRanges\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, memoryRangeCount, pMemoryRanges);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkInvalidateMappedMemoryRanges -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkLatencySleepNV(VkDevice                                    device, VkSwapchainKHR                              swapchain, const VkLatencySleepInfoNV*                 pSleepInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkSwapchainKHR                              swapchain, const VkLatencySleepInfoNV*                 pSleepInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkLatencySleepNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkLatencySleepNV\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, swapchain, pSleepInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkLatencySleepNV -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkMapMemory(VkDevice                                    device, VkDeviceMemory                              memory, VkDeviceSize                                offset, VkDeviceSize                                size, VkMemoryMapFlags                            flags, void**                                      ppData) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkDeviceMemory                              memory, VkDeviceSize                                offset, VkDeviceSize                                size, VkMemoryMapFlags                            flags, void**                                      ppData);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkMapMemory"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkMapMemory\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, memory, offset, size, flags, ppData);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkMapMemory -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkMapMemory2KHR(VkDevice                                    device, const VkMemoryMapInfoKHR*                   pMemoryMapInfo, void**                                      ppData) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkMemoryMapInfoKHR*                   pMemoryMapInfo, void**                                      ppData);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkMapMemory2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkMapMemory2KHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pMemoryMapInfo, ppData);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkMapMemory2KHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkMergePipelineCaches(VkDevice                                    device, VkPipelineCache                             dstCache, uint32_t                                    srcCacheCount, const VkPipelineCache*                      pSrcCaches) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkPipelineCache                             dstCache, uint32_t                                    srcCacheCount, const VkPipelineCache*                      pSrcCaches);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkMergePipelineCaches"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkMergePipelineCaches\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, dstCache, srcCacheCount, pSrcCaches);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkMergePipelineCaches -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkMergeValidationCachesEXT(VkDevice                                    device, VkValidationCacheEXT                        dstCache, uint32_t                                    srcCacheCount, const VkValidationCacheEXT*                 pSrcCaches) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkValidationCacheEXT                        dstCache, uint32_t                                    srcCacheCount, const VkValidationCacheEXT*                 pSrcCaches);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkMergeValidationCachesEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkMergeValidationCachesEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, dstCache, srcCacheCount, pSrcCaches);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkMergeValidationCachesEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkQueueBeginDebugUtilsLabelEXT(VkQueue                                     queue, const VkDebugUtilsLabelEXT*                 pLabelInfo) {
    using Fn = void (VKAPI_CALL *)(VkQueue                                     queue, const VkDebugUtilsLabelEXT*                 pLabelInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkQueueBeginDebugUtilsLabelEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkQueueBeginDebugUtilsLabelEXT\n");
        return;
    }
    return fn(queue, pLabelInfo);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkQueueBindSparse(VkQueue                                     queue, uint32_t                                    bindInfoCount, const VkBindSparseInfo*                     pBindInfo, VkFence                                     fence) {
    using Fn = VkResult (VKAPI_CALL *)(VkQueue                                     queue, uint32_t                                    bindInfoCount, const VkBindSparseInfo*                     pBindInfo, VkFence                                     fence);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkQueueBindSparse"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkQueueBindSparse\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(queue, bindInfoCount, pBindInfo, fence);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkQueueBindSparse -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkQueueEndDebugUtilsLabelEXT(VkQueue                                     queue) {
    using Fn = void (VKAPI_CALL *)(VkQueue                                     queue);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkQueueEndDebugUtilsLabelEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkQueueEndDebugUtilsLabelEXT\n");
        return;
    }
    return fn(queue);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkQueueInsertDebugUtilsLabelEXT(VkQueue                                     queue, const VkDebugUtilsLabelEXT*                 pLabelInfo) {
    using Fn = void (VKAPI_CALL *)(VkQueue                                     queue, const VkDebugUtilsLabelEXT*                 pLabelInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkQueueInsertDebugUtilsLabelEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkQueueInsertDebugUtilsLabelEXT\n");
        return;
    }
    return fn(queue, pLabelInfo);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkQueueNotifyOutOfBandNV(VkQueue                                     queue, const VkOutOfBandQueueTypeInfoNV*           pQueueTypeInfo) {
    using Fn = void (VKAPI_CALL *)(VkQueue                                     queue, const VkOutOfBandQueueTypeInfoNV*           pQueueTypeInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkQueueNotifyOutOfBandNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkQueueNotifyOutOfBandNV\n");
        return;
    }
    return fn(queue, pQueueTypeInfo);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkQueuePresentKHR(VkQueue                                     queue, const VkPresentInfoKHR*                     pPresentInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkQueue                                     queue, const VkPresentInfoKHR*                     pPresentInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkQueuePresentKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkQueuePresentKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(queue, pPresentInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkQueuePresentKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkQueueSetPerformanceConfigurationINTEL(VkQueue                                     queue, VkPerformanceConfigurationINTEL             configuration) {
    using Fn = VkResult (VKAPI_CALL *)(VkQueue                                     queue, VkPerformanceConfigurationINTEL             configuration);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkQueueSetPerformanceConfigurationINTEL"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkQueueSetPerformanceConfigurationINTEL\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(queue, configuration);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkQueueSetPerformanceConfigurationINTEL -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkQueueSubmit(VkQueue                                     queue, uint32_t                                    submitCount, const VkSubmitInfo*                         pSubmits, VkFence                                     fence) {
    using Fn = VkResult (VKAPI_CALL *)(VkQueue                                     queue, uint32_t                                    submitCount, const VkSubmitInfo*                         pSubmits, VkFence                                     fence);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkQueueSubmit"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkQueueSubmit\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(queue, submitCount, pSubmits, fence);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkQueueSubmit -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkQueueSubmit2(VkQueue                                     queue, uint32_t                                    submitCount, const VkSubmitInfo2*                        pSubmits, VkFence                                     fence) {
    using Fn = VkResult (VKAPI_CALL *)(VkQueue                                     queue, uint32_t                                    submitCount, const VkSubmitInfo2*                        pSubmits, VkFence                                     fence);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkQueueSubmit2"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkQueueSubmit2\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(queue, submitCount, pSubmits, fence);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkQueueSubmit2 -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkQueueSubmit2KHR(VkQueue                                     queue, uint32_t                                    submitCount, const VkSubmitInfo2*                        pSubmits, VkFence                                     fence) {
    using Fn = VkResult (VKAPI_CALL *)(VkQueue                                     queue, uint32_t                                    submitCount, const VkSubmitInfo2*                        pSubmits, VkFence                                     fence);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkQueueSubmit2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkQueueSubmit2KHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(queue, submitCount, pSubmits, fence);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkQueueSubmit2KHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkQueueWaitIdle(VkQueue                                     queue) {
    using Fn = VkResult (VKAPI_CALL *)(VkQueue                                     queue);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkQueueWaitIdle"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkQueueWaitIdle\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(queue);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkQueueWaitIdle -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkRegisterDeviceEventEXT(VkDevice                                    device, const VkDeviceEventInfoEXT*                 pDeviceEventInfo, const VkAllocationCallbacks*                pAllocator, VkFence*                                    pFence) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkDeviceEventInfoEXT*                 pDeviceEventInfo, const VkAllocationCallbacks*                pAllocator, VkFence*                                    pFence);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkRegisterDeviceEventEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkRegisterDeviceEventEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pDeviceEventInfo, pAllocator, pFence);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkRegisterDeviceEventEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkRegisterDisplayEventEXT(VkDevice                                    device, VkDisplayKHR                                display, const VkDisplayEventInfoEXT*                pDisplayEventInfo, const VkAllocationCallbacks*                pAllocator, VkFence*                                    pFence) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkDisplayKHR                                display, const VkDisplayEventInfoEXT*                pDisplayEventInfo, const VkAllocationCallbacks*                pAllocator, VkFence*                                    pFence);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkRegisterDisplayEventEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkRegisterDisplayEventEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, display, pDisplayEventInfo, pAllocator, pFence);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkRegisterDisplayEventEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkReleaseDisplayEXT(VkPhysicalDevice                            physicalDevice, VkDisplayKHR                                display) {
    using Fn = VkResult (VKAPI_CALL *)(VkPhysicalDevice                            physicalDevice, VkDisplayKHR                                display);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkReleaseDisplayEXT"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(physicalDevice), "vkReleaseDisplayEXT"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkReleaseDisplayEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(physicalDevice, display);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkReleaseDisplayEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkReleasePerformanceConfigurationINTEL(VkDevice                                    device, VkPerformanceConfigurationINTEL             configuration) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkPerformanceConfigurationINTEL             configuration);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkReleasePerformanceConfigurationINTEL"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkReleasePerformanceConfigurationINTEL\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, configuration);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkReleasePerformanceConfigurationINTEL -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkReleaseProfilingLockKHR(VkDevice                                    device) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkReleaseProfilingLockKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkReleaseProfilingLockKHR\n");
        return;
    }
    return fn(device);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkReleaseSwapchainImagesEXT(VkDevice                                    device, const VkReleaseSwapchainImagesInfoEXT*      pReleaseInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkReleaseSwapchainImagesInfoEXT*      pReleaseInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkReleaseSwapchainImagesEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkReleaseSwapchainImagesEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pReleaseInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkReleaseSwapchainImagesEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkResetCommandBuffer(VkCommandBuffer                             commandBuffer, VkCommandBufferResetFlags                   flags) {
    using Fn = VkResult (VKAPI_CALL *)(VkCommandBuffer                             commandBuffer, VkCommandBufferResetFlags                   flags);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(g_device), "vkResetCommandBuffer"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkResetCommandBuffer\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(commandBuffer, flags);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkResetCommandBuffer -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkResetCommandPool(VkDevice                                    device, VkCommandPool                               commandPool, VkCommandPoolResetFlags                     flags) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkCommandPool                               commandPool, VkCommandPoolResetFlags                     flags);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkResetCommandPool"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkResetCommandPool\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, commandPool, flags);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkResetCommandPool -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkResetDescriptorPool(VkDevice                                    device, VkDescriptorPool                            descriptorPool, VkDescriptorPoolResetFlags                  flags) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkDescriptorPool                            descriptorPool, VkDescriptorPoolResetFlags                  flags);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkResetDescriptorPool"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkResetDescriptorPool\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, descriptorPool, flags);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkResetDescriptorPool -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkResetEvent(VkDevice                                    device, VkEvent                                     event) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkEvent                                     event);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkResetEvent"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkResetEvent\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, event);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkResetEvent -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkResetFences(VkDevice                                    device, uint32_t                                    fenceCount, const VkFence*                              pFences) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, uint32_t                                    fenceCount, const VkFence*                              pFences);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkResetFences"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkResetFences\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, fenceCount, pFences);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkResetFences -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkResetQueryPool(VkDevice                                    device, VkQueryPool                                 queryPool, uint32_t                                    firstQuery, uint32_t                                    queryCount) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkQueryPool                                 queryPool, uint32_t                                    firstQuery, uint32_t                                    queryCount);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkResetQueryPool"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkResetQueryPool\n");
        return;
    }
    return fn(device, queryPool, firstQuery, queryCount);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkResetQueryPoolEXT(VkDevice                                    device, VkQueryPool                                 queryPool, uint32_t                                    firstQuery, uint32_t                                    queryCount) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkQueryPool                                 queryPool, uint32_t                                    firstQuery, uint32_t                                    queryCount);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkResetQueryPoolEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkResetQueryPoolEXT\n");
        return;
    }
    return fn(device, queryPool, firstQuery, queryCount);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkSetDebugUtilsObjectNameEXT(VkDevice                                    device, const VkDebugUtilsObjectNameInfoEXT*        pNameInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkDebugUtilsObjectNameInfoEXT*        pNameInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkSetDebugUtilsObjectNameEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkSetDebugUtilsObjectNameEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pNameInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkSetDebugUtilsObjectNameEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkSetDebugUtilsObjectTagEXT(VkDevice                                    device, const VkDebugUtilsObjectTagInfoEXT*         pTagInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkDebugUtilsObjectTagInfoEXT*         pTagInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkSetDebugUtilsObjectTagEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkSetDebugUtilsObjectTagEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pTagInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkSetDebugUtilsObjectTagEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkSetDeviceMemoryPriorityEXT(VkDevice                                    device, VkDeviceMemory                              memory, float                                       priority) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkDeviceMemory                              memory, float                                       priority);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkSetDeviceMemoryPriorityEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkSetDeviceMemoryPriorityEXT\n");
        return;
    }
    return fn(device, memory, priority);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkSetEvent(VkDevice                                    device, VkEvent                                     event) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkEvent                                     event);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkSetEvent"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkSetEvent\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, event);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkSetEvent -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkSetHdrMetadataEXT(VkDevice                                    device, uint32_t                                    swapchainCount, const VkSwapchainKHR*                       pSwapchains, const VkHdrMetadataEXT*                     pMetadata) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, uint32_t                                    swapchainCount, const VkSwapchainKHR*                       pSwapchains, const VkHdrMetadataEXT*                     pMetadata);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkSetHdrMetadataEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkSetHdrMetadataEXT\n");
        return;
    }
    return fn(device, swapchainCount, pSwapchains, pMetadata);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkSetLatencyMarkerNV(VkDevice                                    device, VkSwapchainKHR                              swapchain, const VkSetLatencyMarkerInfoNV*             pLatencyMarkerInfo) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkSwapchainKHR                              swapchain, const VkSetLatencyMarkerInfoNV*             pLatencyMarkerInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkSetLatencyMarkerNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkSetLatencyMarkerNV\n");
        return;
    }
    return fn(device, swapchain, pLatencyMarkerInfo);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkSetLatencySleepModeNV(VkDevice                                    device, VkSwapchainKHR                              swapchain, const VkLatencySleepModeInfoNV*             pSleepModeInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkSwapchainKHR                              swapchain, const VkLatencySleepModeInfoNV*             pSleepModeInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkSetLatencySleepModeNV"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkSetLatencySleepModeNV\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, swapchain, pSleepModeInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkSetLatencySleepModeNV -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkSetLocalDimmingAMD(VkDevice                                    device, VkSwapchainKHR                              swapChain, VkBool32                                    localDimmingEnable) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkSwapchainKHR                              swapChain, VkBool32                                    localDimmingEnable);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkSetLocalDimmingAMD"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkSetLocalDimmingAMD\n");
        return;
    }
    return fn(device, swapChain, localDimmingEnable);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkSetPrivateData(VkDevice                                    device, VkObjectType                                objectType, uint64_t                                    objectHandle, VkPrivateDataSlot                           privateDataSlot, uint64_t                                    data) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkObjectType                                objectType, uint64_t                                    objectHandle, VkPrivateDataSlot                           privateDataSlot, uint64_t                                    data);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkSetPrivateData"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkSetPrivateData\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, objectType, objectHandle, privateDataSlot, data);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkSetPrivateData -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkSetPrivateDataEXT(VkDevice                                    device, VkObjectType                                objectType, uint64_t                                    objectHandle, VkPrivateDataSlot                           privateDataSlot, uint64_t                                    data) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkObjectType                                objectType, uint64_t                                    objectHandle, VkPrivateDataSlot                           privateDataSlot, uint64_t                                    data);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkSetPrivateDataEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkSetPrivateDataEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, objectType, objectHandle, privateDataSlot, data);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkSetPrivateDataEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkSignalSemaphore(VkDevice                                    device, const VkSemaphoreSignalInfo*                pSignalInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkSemaphoreSignalInfo*                pSignalInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkSignalSemaphore"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkSignalSemaphore\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pSignalInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkSignalSemaphore -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkSignalSemaphoreKHR(VkDevice                                    device, const VkSemaphoreSignalInfo*                pSignalInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkSemaphoreSignalInfo*                pSignalInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkSignalSemaphoreKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkSignalSemaphoreKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pSignalInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkSignalSemaphoreKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkSubmitDebugUtilsMessageEXT(VkInstance                                  instance, VkDebugUtilsMessageSeverityFlagBitsEXT      messageSeverity, VkDebugUtilsMessageTypeFlagsEXT             messageTypes, const VkDebugUtilsMessengerCallbackDataEXT* pCallbackData) {
    using Fn = void (VKAPI_CALL *)(VkInstance                                  instance, VkDebugUtilsMessageSeverityFlagBitsEXT      messageSeverity, VkDebugUtilsMessageTypeFlagsEXT             messageTypes, const VkDebugUtilsMessengerCallbackDataEXT* pCallbackData);
    static Fn fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkSubmitDebugUtilsMessageEXT"));
    if (fn == nullptr) {
        fn = reinterpret_cast<Fn>(resolve_instance(reinterpret_cast<VkInstance>(instance), "vkSubmitDebugUtilsMessageEXT"));
    }
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkSubmitDebugUtilsMessageEXT\n");
        return;
    }
    return fn(instance, messageSeverity, messageTypes, pCallbackData);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkTransitionImageLayoutEXT(VkDevice                                    device, uint32_t                                    transitionCount, const VkHostImageLayoutTransitionInfoEXT*   pTransitions) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, uint32_t                                    transitionCount, const VkHostImageLayoutTransitionInfoEXT*   pTransitions);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkTransitionImageLayoutEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkTransitionImageLayoutEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, transitionCount, pTransitions);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkTransitionImageLayoutEXT -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkTrimCommandPool(VkDevice                                    device, VkCommandPool                               commandPool, VkCommandPoolTrimFlags                      flags) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkCommandPool                               commandPool, VkCommandPoolTrimFlags                      flags);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkTrimCommandPool"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkTrimCommandPool\n");
        return;
    }
    return fn(device, commandPool, flags);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkTrimCommandPoolKHR(VkDevice                                    device, VkCommandPool                               commandPool, VkCommandPoolTrimFlags                      flags) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkCommandPool                               commandPool, VkCommandPoolTrimFlags                      flags);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkTrimCommandPoolKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkTrimCommandPoolKHR\n");
        return;
    }
    return fn(device, commandPool, flags);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkUninitializePerformanceApiINTEL(VkDevice                                    device) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkUninitializePerformanceApiINTEL"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkUninitializePerformanceApiINTEL\n");
        return;
    }
    return fn(device);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkUnmapMemory(VkDevice                                    device, VkDeviceMemory                              memory) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkDeviceMemory                              memory);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkUnmapMemory"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkUnmapMemory\n");
        return;
    }
    return fn(device, memory);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkUnmapMemory2KHR(VkDevice                                    device, const VkMemoryUnmapInfoKHR*                 pMemoryUnmapInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkMemoryUnmapInfoKHR*                 pMemoryUnmapInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkUnmapMemory2KHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkUnmapMemory2KHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pMemoryUnmapInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkUnmapMemory2KHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkUpdateDescriptorSetWithTemplate(VkDevice                                    device, VkDescriptorSet                             descriptorSet, VkDescriptorUpdateTemplate                  descriptorUpdateTemplate, const void*                                 pData) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkDescriptorSet                             descriptorSet, VkDescriptorUpdateTemplate                  descriptorUpdateTemplate, const void*                                 pData);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkUpdateDescriptorSetWithTemplate"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkUpdateDescriptorSetWithTemplate\n");
        return;
    }
    return fn(device, descriptorSet, descriptorUpdateTemplate, pData);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkUpdateDescriptorSetWithTemplateKHR(VkDevice                                    device, VkDescriptorSet                             descriptorSet, VkDescriptorUpdateTemplate                  descriptorUpdateTemplate, const void*                                 pData) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, VkDescriptorSet                             descriptorSet, VkDescriptorUpdateTemplate                  descriptorUpdateTemplate, const void*                                 pData);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkUpdateDescriptorSetWithTemplateKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkUpdateDescriptorSetWithTemplateKHR\n");
        return;
    }
    return fn(device, descriptorSet, descriptorUpdateTemplate, pData);
}
extern "C" VKAPI_ATTR void VKAPI_CALL vkUpdateDescriptorSets(VkDevice                                    device, uint32_t                                    descriptorWriteCount, const VkWriteDescriptorSet*                 pDescriptorWrites, uint32_t                                    descriptorCopyCount, const VkCopyDescriptorSet*                  pDescriptorCopies) {
    using Fn = void (VKAPI_CALL *)(VkDevice                                    device, uint32_t                                    descriptorWriteCount, const VkWriteDescriptorSet*                 pDescriptorWrites, uint32_t                                    descriptorCopyCount, const VkCopyDescriptorSet*                  pDescriptorCopies);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkUpdateDescriptorSets"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkUpdateDescriptorSets\n");
        return;
    }
    return fn(device, descriptorWriteCount, pDescriptorWrites, descriptorCopyCount, pDescriptorCopies);
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkUpdateVideoSessionParametersKHR(VkDevice                                    device, VkVideoSessionParametersKHR                 videoSessionParameters, const VkVideoSessionParametersUpdateInfoKHR* pUpdateInfo) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkVideoSessionParametersKHR                 videoSessionParameters, const VkVideoSessionParametersUpdateInfoKHR* pUpdateInfo);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkUpdateVideoSessionParametersKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkUpdateVideoSessionParametersKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, videoSessionParameters, pUpdateInfo);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkUpdateVideoSessionParametersKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkWaitForFences(VkDevice                                    device, uint32_t                                    fenceCount, const VkFence*                              pFences, VkBool32                                    waitAll, uint64_t                                    timeout) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, uint32_t                                    fenceCount, const VkFence*                              pFences, VkBool32                                    waitAll, uint64_t                                    timeout);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkWaitForFences"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkWaitForFences\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, fenceCount, pFences, waitAll, timeout);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkWaitForFences -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkWaitForPresentKHR(VkDevice                                    device, VkSwapchainKHR                              swapchain, uint64_t                                    presentId, uint64_t                                    timeout) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, VkSwapchainKHR                              swapchain, uint64_t                                    presentId, uint64_t                                    timeout);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkWaitForPresentKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkWaitForPresentKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, swapchain, presentId, timeout);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkWaitForPresentKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkWaitSemaphores(VkDevice                                    device, const VkSemaphoreWaitInfo*                  pWaitInfo, uint64_t                                    timeout) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkSemaphoreWaitInfo*                  pWaitInfo, uint64_t                                    timeout);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkWaitSemaphores"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkWaitSemaphores\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pWaitInfo, timeout);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkWaitSemaphores -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkWaitSemaphoresKHR(VkDevice                                    device, const VkSemaphoreWaitInfo*                  pWaitInfo, uint64_t                                    timeout) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, const VkSemaphoreWaitInfo*                  pWaitInfo, uint64_t                                    timeout);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkWaitSemaphoresKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkWaitSemaphoresKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, pWaitInfo, timeout);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkWaitSemaphoresKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkWriteAccelerationStructuresPropertiesKHR(VkDevice                                    device, uint32_t                                    accelerationStructureCount, const VkAccelerationStructureKHR*           pAccelerationStructures, VkQueryType                                 queryType, size_t                                      dataSize, void*                                       pData, size_t                                      stride) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, uint32_t                                    accelerationStructureCount, const VkAccelerationStructureKHR*           pAccelerationStructures, VkQueryType                                 queryType, size_t                                      dataSize, void*                                       pData, size_t                                      stride);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkWriteAccelerationStructuresPropertiesKHR"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkWriteAccelerationStructuresPropertiesKHR\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, accelerationStructureCount, pAccelerationStructures, queryType, dataSize, pData, stride);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkWriteAccelerationStructuresPropertiesKHR -> %d\n", rc);
    }
    return rc;
}
extern "C" VKAPI_ATTR VkResult VKAPI_CALL vkWriteMicromapsPropertiesEXT(VkDevice                                    device, uint32_t                                    micromapCount, const VkMicromapEXT*                        pMicromaps, VkQueryType                                 queryType, size_t                                      dataSize, void*                                       pData, size_t                                      stride) {
    using Fn = VkResult (VKAPI_CALL *)(VkDevice                                    device, uint32_t                                    micromapCount, const VkMicromapEXT*                        pMicromaps, VkQueryType                                 queryType, size_t                                      dataSize, void*                                       pData, size_t                                      stride);
    auto fn = reinterpret_cast<Fn>(resolve_device(reinterpret_cast<VkDevice>(device), "vkWriteMicromapsPropertiesEXT"));
    if (fn == nullptr) {
        fprintf(stderr, "[softisp-vulkan] null entry vkWriteMicromapsPropertiesEXT\n");
        return VK_ERROR_INITIALIZATION_FAILED;
    }
    VkResult rc = fn(device, micromapCount, pMicromaps, queryType, dataSize, pData, stride);
    if (rc != VK_SUCCESS && trace_enabled()) {
        fprintf(stderr, "[softisp-vulkan] vkWriteMicromapsPropertiesEXT -> %d\n", rc);
    }
    return rc;
}

struct NameEntry { const char* name; PFN_vkVoidFunction fn; };
static const NameEntry g_entries[] = {
    {"vkGetInstanceProcAddr", (PFN_vkVoidFunction)&vkGetInstanceProcAddr},
    {"vkGetDeviceProcAddr", (PFN_vkVoidFunction)&vkGetDeviceProcAddr},
    {"vkAcquireDrmDisplayEXT", (PFN_vkVoidFunction)&vkAcquireDrmDisplayEXT},
    {"vkAcquireNextImage2KHR", (PFN_vkVoidFunction)&vkAcquireNextImage2KHR},
    {"vkAcquireNextImageKHR", (PFN_vkVoidFunction)&vkAcquireNextImageKHR},
    {"vkAcquirePerformanceConfigurationINTEL", (PFN_vkVoidFunction)&vkAcquirePerformanceConfigurationINTEL},
    {"vkAcquireProfilingLockKHR", (PFN_vkVoidFunction)&vkAcquireProfilingLockKHR},
    {"vkAllocateCommandBuffers", (PFN_vkVoidFunction)&vkAllocateCommandBuffers},
    {"vkAllocateDescriptorSets", (PFN_vkVoidFunction)&vkAllocateDescriptorSets},
    {"vkAllocateMemory", (PFN_vkVoidFunction)&vkAllocateMemory},
    {"vkBeginCommandBuffer", (PFN_vkVoidFunction)&vkBeginCommandBuffer},
    {"vkBindAccelerationStructureMemoryNV", (PFN_vkVoidFunction)&vkBindAccelerationStructureMemoryNV},
    {"vkBindBufferMemory", (PFN_vkVoidFunction)&vkBindBufferMemory},
    {"vkBindBufferMemory2", (PFN_vkVoidFunction)&vkBindBufferMemory2},
    {"vkBindBufferMemory2KHR", (PFN_vkVoidFunction)&vkBindBufferMemory2KHR},
    {"vkBindImageMemory", (PFN_vkVoidFunction)&vkBindImageMemory},
    {"vkBindImageMemory2", (PFN_vkVoidFunction)&vkBindImageMemory2},
    {"vkBindImageMemory2KHR", (PFN_vkVoidFunction)&vkBindImageMemory2KHR},
    {"vkBindOpticalFlowSessionImageNV", (PFN_vkVoidFunction)&vkBindOpticalFlowSessionImageNV},
    {"vkBindVideoSessionMemoryKHR", (PFN_vkVoidFunction)&vkBindVideoSessionMemoryKHR},
    {"vkBuildAccelerationStructuresKHR", (PFN_vkVoidFunction)&vkBuildAccelerationStructuresKHR},
    {"vkBuildMicromapsEXT", (PFN_vkVoidFunction)&vkBuildMicromapsEXT},
    {"vkCmdBeginConditionalRenderingEXT", (PFN_vkVoidFunction)&vkCmdBeginConditionalRenderingEXT},
    {"vkCmdBeginDebugUtilsLabelEXT", (PFN_vkVoidFunction)&vkCmdBeginDebugUtilsLabelEXT},
    {"vkCmdBeginQuery", (PFN_vkVoidFunction)&vkCmdBeginQuery},
    {"vkCmdBeginQueryIndexedEXT", (PFN_vkVoidFunction)&vkCmdBeginQueryIndexedEXT},
    {"vkCmdBeginRenderPass", (PFN_vkVoidFunction)&vkCmdBeginRenderPass},
    {"vkCmdBeginRenderPass2", (PFN_vkVoidFunction)&vkCmdBeginRenderPass2},
    {"vkCmdBeginRenderPass2KHR", (PFN_vkVoidFunction)&vkCmdBeginRenderPass2KHR},
    {"vkCmdBeginRendering", (PFN_vkVoidFunction)&vkCmdBeginRendering},
    {"vkCmdBeginRenderingKHR", (PFN_vkVoidFunction)&vkCmdBeginRenderingKHR},
    {"vkCmdBeginTransformFeedbackEXT", (PFN_vkVoidFunction)&vkCmdBeginTransformFeedbackEXT},
    {"vkCmdBeginVideoCodingKHR", (PFN_vkVoidFunction)&vkCmdBeginVideoCodingKHR},
    {"vkCmdBindDescriptorBufferEmbeddedSamplers2EXT", (PFN_vkVoidFunction)&vkCmdBindDescriptorBufferEmbeddedSamplers2EXT},
    {"vkCmdBindDescriptorBufferEmbeddedSamplersEXT", (PFN_vkVoidFunction)&vkCmdBindDescriptorBufferEmbeddedSamplersEXT},
    {"vkCmdBindDescriptorBuffersEXT", (PFN_vkVoidFunction)&vkCmdBindDescriptorBuffersEXT},
    {"vkCmdBindDescriptorSets", (PFN_vkVoidFunction)&vkCmdBindDescriptorSets},
    {"vkCmdBindDescriptorSets2KHR", (PFN_vkVoidFunction)&vkCmdBindDescriptorSets2KHR},
    {"vkCmdBindIndexBuffer", (PFN_vkVoidFunction)&vkCmdBindIndexBuffer},
    {"vkCmdBindIndexBuffer2KHR", (PFN_vkVoidFunction)&vkCmdBindIndexBuffer2KHR},
    {"vkCmdBindInvocationMaskHUAWEI", (PFN_vkVoidFunction)&vkCmdBindInvocationMaskHUAWEI},
    {"vkCmdBindPipeline", (PFN_vkVoidFunction)&vkCmdBindPipeline},
    {"vkCmdBindPipelineShaderGroupNV", (PFN_vkVoidFunction)&vkCmdBindPipelineShaderGroupNV},
    {"vkCmdBindShadersEXT", (PFN_vkVoidFunction)&vkCmdBindShadersEXT},
    {"vkCmdBindShadingRateImageNV", (PFN_vkVoidFunction)&vkCmdBindShadingRateImageNV},
    {"vkCmdBindTransformFeedbackBuffersEXT", (PFN_vkVoidFunction)&vkCmdBindTransformFeedbackBuffersEXT},
    {"vkCmdBindVertexBuffers", (PFN_vkVoidFunction)&vkCmdBindVertexBuffers},
    {"vkCmdBindVertexBuffers2", (PFN_vkVoidFunction)&vkCmdBindVertexBuffers2},
    {"vkCmdBindVertexBuffers2EXT", (PFN_vkVoidFunction)&vkCmdBindVertexBuffers2EXT},
    {"vkCmdBlitImage", (PFN_vkVoidFunction)&vkCmdBlitImage},
    {"vkCmdBlitImage2", (PFN_vkVoidFunction)&vkCmdBlitImage2},
    {"vkCmdBlitImage2KHR", (PFN_vkVoidFunction)&vkCmdBlitImage2KHR},
    {"vkCmdBuildAccelerationStructureNV", (PFN_vkVoidFunction)&vkCmdBuildAccelerationStructureNV},
    {"vkCmdBuildAccelerationStructuresIndirectKHR", (PFN_vkVoidFunction)&vkCmdBuildAccelerationStructuresIndirectKHR},
    {"vkCmdBuildAccelerationStructuresKHR", (PFN_vkVoidFunction)&vkCmdBuildAccelerationStructuresKHR},
    {"vkCmdBuildMicromapsEXT", (PFN_vkVoidFunction)&vkCmdBuildMicromapsEXT},
    {"vkCmdClearAttachments", (PFN_vkVoidFunction)&vkCmdClearAttachments},
    {"vkCmdClearColorImage", (PFN_vkVoidFunction)&vkCmdClearColorImage},
    {"vkCmdClearDepthStencilImage", (PFN_vkVoidFunction)&vkCmdClearDepthStencilImage},
    {"vkCmdControlVideoCodingKHR", (PFN_vkVoidFunction)&vkCmdControlVideoCodingKHR},
    {"vkCmdCopyAccelerationStructureKHR", (PFN_vkVoidFunction)&vkCmdCopyAccelerationStructureKHR},
    {"vkCmdCopyAccelerationStructureNV", (PFN_vkVoidFunction)&vkCmdCopyAccelerationStructureNV},
    {"vkCmdCopyAccelerationStructureToMemoryKHR", (PFN_vkVoidFunction)&vkCmdCopyAccelerationStructureToMemoryKHR},
    {"vkCmdCopyBuffer", (PFN_vkVoidFunction)&vkCmdCopyBuffer},
    {"vkCmdCopyBuffer2", (PFN_vkVoidFunction)&vkCmdCopyBuffer2},
    {"vkCmdCopyBuffer2KHR", (PFN_vkVoidFunction)&vkCmdCopyBuffer2KHR},
    {"vkCmdCopyBufferToImage", (PFN_vkVoidFunction)&vkCmdCopyBufferToImage},
    {"vkCmdCopyBufferToImage2", (PFN_vkVoidFunction)&vkCmdCopyBufferToImage2},
    {"vkCmdCopyBufferToImage2KHR", (PFN_vkVoidFunction)&vkCmdCopyBufferToImage2KHR},
    {"vkCmdCopyImage", (PFN_vkVoidFunction)&vkCmdCopyImage},
    {"vkCmdCopyImage2", (PFN_vkVoidFunction)&vkCmdCopyImage2},
    {"vkCmdCopyImage2KHR", (PFN_vkVoidFunction)&vkCmdCopyImage2KHR},
    {"vkCmdCopyImageToBuffer", (PFN_vkVoidFunction)&vkCmdCopyImageToBuffer},
    {"vkCmdCopyImageToBuffer2", (PFN_vkVoidFunction)&vkCmdCopyImageToBuffer2},
    {"vkCmdCopyImageToBuffer2KHR", (PFN_vkVoidFunction)&vkCmdCopyImageToBuffer2KHR},
    {"vkCmdCopyMemoryIndirectNV", (PFN_vkVoidFunction)&vkCmdCopyMemoryIndirectNV},
    {"vkCmdCopyMemoryToAccelerationStructureKHR", (PFN_vkVoidFunction)&vkCmdCopyMemoryToAccelerationStructureKHR},
    {"vkCmdCopyMemoryToImageIndirectNV", (PFN_vkVoidFunction)&vkCmdCopyMemoryToImageIndirectNV},
    {"vkCmdCopyMemoryToMicromapEXT", (PFN_vkVoidFunction)&vkCmdCopyMemoryToMicromapEXT},
    {"vkCmdCopyMicromapEXT", (PFN_vkVoidFunction)&vkCmdCopyMicromapEXT},
    {"vkCmdCopyMicromapToMemoryEXT", (PFN_vkVoidFunction)&vkCmdCopyMicromapToMemoryEXT},
    {"vkCmdCopyQueryPoolResults", (PFN_vkVoidFunction)&vkCmdCopyQueryPoolResults},
    {"vkCmdCuLaunchKernelNVX", (PFN_vkVoidFunction)&vkCmdCuLaunchKernelNVX},
    {"vkCmdCudaLaunchKernelNV", (PFN_vkVoidFunction)&vkCmdCudaLaunchKernelNV},
    {"vkCmdDebugMarkerBeginEXT", (PFN_vkVoidFunction)&vkCmdDebugMarkerBeginEXT},
    {"vkCmdDebugMarkerEndEXT", (PFN_vkVoidFunction)&vkCmdDebugMarkerEndEXT},
    {"vkCmdDebugMarkerInsertEXT", (PFN_vkVoidFunction)&vkCmdDebugMarkerInsertEXT},
    {"vkCmdDecodeVideoKHR", (PFN_vkVoidFunction)&vkCmdDecodeVideoKHR},
    {"vkCmdDecompressMemoryIndirectCountNV", (PFN_vkVoidFunction)&vkCmdDecompressMemoryIndirectCountNV},
    {"vkCmdDecompressMemoryNV", (PFN_vkVoidFunction)&vkCmdDecompressMemoryNV},
    {"vkCmdDispatch", (PFN_vkVoidFunction)&vkCmdDispatch},
    {"vkCmdDispatchBase", (PFN_vkVoidFunction)&vkCmdDispatchBase},
    {"vkCmdDispatchBaseKHR", (PFN_vkVoidFunction)&vkCmdDispatchBaseKHR},
    {"vkCmdDispatchIndirect", (PFN_vkVoidFunction)&vkCmdDispatchIndirect},
    {"vkCmdDraw", (PFN_vkVoidFunction)&vkCmdDraw},
    {"vkCmdDrawClusterHUAWEI", (PFN_vkVoidFunction)&vkCmdDrawClusterHUAWEI},
    {"vkCmdDrawClusterIndirectHUAWEI", (PFN_vkVoidFunction)&vkCmdDrawClusterIndirectHUAWEI},
    {"vkCmdDrawIndexed", (PFN_vkVoidFunction)&vkCmdDrawIndexed},
    {"vkCmdDrawIndexedIndirect", (PFN_vkVoidFunction)&vkCmdDrawIndexedIndirect},
    {"vkCmdDrawIndexedIndirectCount", (PFN_vkVoidFunction)&vkCmdDrawIndexedIndirectCount},
    {"vkCmdDrawIndexedIndirectCountAMD", (PFN_vkVoidFunction)&vkCmdDrawIndexedIndirectCountAMD},
    {"vkCmdDrawIndexedIndirectCountKHR", (PFN_vkVoidFunction)&vkCmdDrawIndexedIndirectCountKHR},
    {"vkCmdDrawIndirect", (PFN_vkVoidFunction)&vkCmdDrawIndirect},
    {"vkCmdDrawIndirectByteCountEXT", (PFN_vkVoidFunction)&vkCmdDrawIndirectByteCountEXT},
    {"vkCmdDrawIndirectCount", (PFN_vkVoidFunction)&vkCmdDrawIndirectCount},
    {"vkCmdDrawIndirectCountAMD", (PFN_vkVoidFunction)&vkCmdDrawIndirectCountAMD},
    {"vkCmdDrawIndirectCountKHR", (PFN_vkVoidFunction)&vkCmdDrawIndirectCountKHR},
    {"vkCmdDrawMeshTasksEXT", (PFN_vkVoidFunction)&vkCmdDrawMeshTasksEXT},
    {"vkCmdDrawMeshTasksIndirectCountEXT", (PFN_vkVoidFunction)&vkCmdDrawMeshTasksIndirectCountEXT},
    {"vkCmdDrawMeshTasksIndirectCountNV", (PFN_vkVoidFunction)&vkCmdDrawMeshTasksIndirectCountNV},
    {"vkCmdDrawMeshTasksIndirectEXT", (PFN_vkVoidFunction)&vkCmdDrawMeshTasksIndirectEXT},
    {"vkCmdDrawMeshTasksIndirectNV", (PFN_vkVoidFunction)&vkCmdDrawMeshTasksIndirectNV},
    {"vkCmdDrawMeshTasksNV", (PFN_vkVoidFunction)&vkCmdDrawMeshTasksNV},
    {"vkCmdDrawMultiEXT", (PFN_vkVoidFunction)&vkCmdDrawMultiEXT},
    {"vkCmdDrawMultiIndexedEXT", (PFN_vkVoidFunction)&vkCmdDrawMultiIndexedEXT},
    {"vkCmdEncodeVideoKHR", (PFN_vkVoidFunction)&vkCmdEncodeVideoKHR},
    {"vkCmdEndConditionalRenderingEXT", (PFN_vkVoidFunction)&vkCmdEndConditionalRenderingEXT},
    {"vkCmdEndDebugUtilsLabelEXT", (PFN_vkVoidFunction)&vkCmdEndDebugUtilsLabelEXT},
    {"vkCmdEndQuery", (PFN_vkVoidFunction)&vkCmdEndQuery},
    {"vkCmdEndQueryIndexedEXT", (PFN_vkVoidFunction)&vkCmdEndQueryIndexedEXT},
    {"vkCmdEndRenderPass", (PFN_vkVoidFunction)&vkCmdEndRenderPass},
    {"vkCmdEndRenderPass2", (PFN_vkVoidFunction)&vkCmdEndRenderPass2},
    {"vkCmdEndRenderPass2KHR", (PFN_vkVoidFunction)&vkCmdEndRenderPass2KHR},
    {"vkCmdEndRendering", (PFN_vkVoidFunction)&vkCmdEndRendering},
    {"vkCmdEndRenderingKHR", (PFN_vkVoidFunction)&vkCmdEndRenderingKHR},
    {"vkCmdEndTransformFeedbackEXT", (PFN_vkVoidFunction)&vkCmdEndTransformFeedbackEXT},
    {"vkCmdEndVideoCodingKHR", (PFN_vkVoidFunction)&vkCmdEndVideoCodingKHR},
    {"vkCmdExecuteCommands", (PFN_vkVoidFunction)&vkCmdExecuteCommands},
    {"vkCmdExecuteGeneratedCommandsNV", (PFN_vkVoidFunction)&vkCmdExecuteGeneratedCommandsNV},
    {"vkCmdFillBuffer", (PFN_vkVoidFunction)&vkCmdFillBuffer},
    {"vkCmdInsertDebugUtilsLabelEXT", (PFN_vkVoidFunction)&vkCmdInsertDebugUtilsLabelEXT},
    {"vkCmdNextSubpass", (PFN_vkVoidFunction)&vkCmdNextSubpass},
    {"vkCmdNextSubpass2", (PFN_vkVoidFunction)&vkCmdNextSubpass2},
    {"vkCmdNextSubpass2KHR", (PFN_vkVoidFunction)&vkCmdNextSubpass2KHR},
    {"vkCmdOpticalFlowExecuteNV", (PFN_vkVoidFunction)&vkCmdOpticalFlowExecuteNV},
    {"vkCmdPipelineBarrier", (PFN_vkVoidFunction)&vkCmdPipelineBarrier},
    {"vkCmdPipelineBarrier2", (PFN_vkVoidFunction)&vkCmdPipelineBarrier2},
    {"vkCmdPipelineBarrier2KHR", (PFN_vkVoidFunction)&vkCmdPipelineBarrier2KHR},
    {"vkCmdPreprocessGeneratedCommandsNV", (PFN_vkVoidFunction)&vkCmdPreprocessGeneratedCommandsNV},
    {"vkCmdPushConstants", (PFN_vkVoidFunction)&vkCmdPushConstants},
    {"vkCmdPushConstants2KHR", (PFN_vkVoidFunction)&vkCmdPushConstants2KHR},
    {"vkCmdPushDescriptorSet2KHR", (PFN_vkVoidFunction)&vkCmdPushDescriptorSet2KHR},
    {"vkCmdPushDescriptorSetKHR", (PFN_vkVoidFunction)&vkCmdPushDescriptorSetKHR},
    {"vkCmdPushDescriptorSetWithTemplate2KHR", (PFN_vkVoidFunction)&vkCmdPushDescriptorSetWithTemplate2KHR},
    {"vkCmdPushDescriptorSetWithTemplateKHR", (PFN_vkVoidFunction)&vkCmdPushDescriptorSetWithTemplateKHR},
    {"vkCmdResetEvent", (PFN_vkVoidFunction)&vkCmdResetEvent},
    {"vkCmdResetEvent2", (PFN_vkVoidFunction)&vkCmdResetEvent2},
    {"vkCmdResetEvent2KHR", (PFN_vkVoidFunction)&vkCmdResetEvent2KHR},
    {"vkCmdResetQueryPool", (PFN_vkVoidFunction)&vkCmdResetQueryPool},
    {"vkCmdResolveImage", (PFN_vkVoidFunction)&vkCmdResolveImage},
    {"vkCmdResolveImage2", (PFN_vkVoidFunction)&vkCmdResolveImage2},
    {"vkCmdResolveImage2KHR", (PFN_vkVoidFunction)&vkCmdResolveImage2KHR},
    {"vkCmdSetAlphaToCoverageEnableEXT", (PFN_vkVoidFunction)&vkCmdSetAlphaToCoverageEnableEXT},
    {"vkCmdSetAlphaToOneEnableEXT", (PFN_vkVoidFunction)&vkCmdSetAlphaToOneEnableEXT},
    {"vkCmdSetAttachmentFeedbackLoopEnableEXT", (PFN_vkVoidFunction)&vkCmdSetAttachmentFeedbackLoopEnableEXT},
    {"vkCmdSetBlendConstants", (PFN_vkVoidFunction)&vkCmdSetBlendConstants},
    {"vkCmdSetCheckpointNV", (PFN_vkVoidFunction)&vkCmdSetCheckpointNV},
    {"vkCmdSetCoarseSampleOrderNV", (PFN_vkVoidFunction)&vkCmdSetCoarseSampleOrderNV},
    {"vkCmdSetColorBlendAdvancedEXT", (PFN_vkVoidFunction)&vkCmdSetColorBlendAdvancedEXT},
    {"vkCmdSetColorBlendEnableEXT", (PFN_vkVoidFunction)&vkCmdSetColorBlendEnableEXT},
    {"vkCmdSetColorBlendEquationEXT", (PFN_vkVoidFunction)&vkCmdSetColorBlendEquationEXT},
    {"vkCmdSetColorWriteEnableEXT", (PFN_vkVoidFunction)&vkCmdSetColorWriteEnableEXT},
    {"vkCmdSetColorWriteMaskEXT", (PFN_vkVoidFunction)&vkCmdSetColorWriteMaskEXT},
    {"vkCmdSetConservativeRasterizationModeEXT", (PFN_vkVoidFunction)&vkCmdSetConservativeRasterizationModeEXT},
    {"vkCmdSetCoverageModulationModeNV", (PFN_vkVoidFunction)&vkCmdSetCoverageModulationModeNV},
    {"vkCmdSetCoverageModulationTableEnableNV", (PFN_vkVoidFunction)&vkCmdSetCoverageModulationTableEnableNV},
    {"vkCmdSetCoverageModulationTableNV", (PFN_vkVoidFunction)&vkCmdSetCoverageModulationTableNV},
    {"vkCmdSetCoverageReductionModeNV", (PFN_vkVoidFunction)&vkCmdSetCoverageReductionModeNV},
    {"vkCmdSetCoverageToColorEnableNV", (PFN_vkVoidFunction)&vkCmdSetCoverageToColorEnableNV},
    {"vkCmdSetCoverageToColorLocationNV", (PFN_vkVoidFunction)&vkCmdSetCoverageToColorLocationNV},
    {"vkCmdSetCullMode", (PFN_vkVoidFunction)&vkCmdSetCullMode},
    {"vkCmdSetCullModeEXT", (PFN_vkVoidFunction)&vkCmdSetCullModeEXT},
    {"vkCmdSetDepthBias", (PFN_vkVoidFunction)&vkCmdSetDepthBias},
    {"vkCmdSetDepthBias2EXT", (PFN_vkVoidFunction)&vkCmdSetDepthBias2EXT},
    {"vkCmdSetDepthBiasEnable", (PFN_vkVoidFunction)&vkCmdSetDepthBiasEnable},
    {"vkCmdSetDepthBiasEnableEXT", (PFN_vkVoidFunction)&vkCmdSetDepthBiasEnableEXT},
    {"vkCmdSetDepthBounds", (PFN_vkVoidFunction)&vkCmdSetDepthBounds},
    {"vkCmdSetDepthBoundsTestEnable", (PFN_vkVoidFunction)&vkCmdSetDepthBoundsTestEnable},
    {"vkCmdSetDepthBoundsTestEnableEXT", (PFN_vkVoidFunction)&vkCmdSetDepthBoundsTestEnableEXT},
    {"vkCmdSetDepthClampEnableEXT", (PFN_vkVoidFunction)&vkCmdSetDepthClampEnableEXT},
    {"vkCmdSetDepthClipEnableEXT", (PFN_vkVoidFunction)&vkCmdSetDepthClipEnableEXT},
    {"vkCmdSetDepthClipNegativeOneToOneEXT", (PFN_vkVoidFunction)&vkCmdSetDepthClipNegativeOneToOneEXT},
    {"vkCmdSetDepthCompareOp", (PFN_vkVoidFunction)&vkCmdSetDepthCompareOp},
    {"vkCmdSetDepthCompareOpEXT", (PFN_vkVoidFunction)&vkCmdSetDepthCompareOpEXT},
    {"vkCmdSetDepthTestEnable", (PFN_vkVoidFunction)&vkCmdSetDepthTestEnable},
    {"vkCmdSetDepthTestEnableEXT", (PFN_vkVoidFunction)&vkCmdSetDepthTestEnableEXT},
    {"vkCmdSetDepthWriteEnable", (PFN_vkVoidFunction)&vkCmdSetDepthWriteEnable},
    {"vkCmdSetDepthWriteEnableEXT", (PFN_vkVoidFunction)&vkCmdSetDepthWriteEnableEXT},
    {"vkCmdSetDescriptorBufferOffsets2EXT", (PFN_vkVoidFunction)&vkCmdSetDescriptorBufferOffsets2EXT},
    {"vkCmdSetDescriptorBufferOffsetsEXT", (PFN_vkVoidFunction)&vkCmdSetDescriptorBufferOffsetsEXT},
    {"vkCmdSetDeviceMask", (PFN_vkVoidFunction)&vkCmdSetDeviceMask},
    {"vkCmdSetDeviceMaskKHR", (PFN_vkVoidFunction)&vkCmdSetDeviceMaskKHR},
    {"vkCmdSetDiscardRectangleEXT", (PFN_vkVoidFunction)&vkCmdSetDiscardRectangleEXT},
    {"vkCmdSetDiscardRectangleEnableEXT", (PFN_vkVoidFunction)&vkCmdSetDiscardRectangleEnableEXT},
    {"vkCmdSetDiscardRectangleModeEXT", (PFN_vkVoidFunction)&vkCmdSetDiscardRectangleModeEXT},
    {"vkCmdSetEvent", (PFN_vkVoidFunction)&vkCmdSetEvent},
    {"vkCmdSetEvent2", (PFN_vkVoidFunction)&vkCmdSetEvent2},
    {"vkCmdSetEvent2KHR", (PFN_vkVoidFunction)&vkCmdSetEvent2KHR},
    {"vkCmdSetExclusiveScissorEnableNV", (PFN_vkVoidFunction)&vkCmdSetExclusiveScissorEnableNV},
    {"vkCmdSetExclusiveScissorNV", (PFN_vkVoidFunction)&vkCmdSetExclusiveScissorNV},
    {"vkCmdSetExtraPrimitiveOverestimationSizeEXT", (PFN_vkVoidFunction)&vkCmdSetExtraPrimitiveOverestimationSizeEXT},
    {"vkCmdSetFragmentShadingRateEnumNV", (PFN_vkVoidFunction)&vkCmdSetFragmentShadingRateEnumNV},
    {"vkCmdSetFragmentShadingRateKHR", (PFN_vkVoidFunction)&vkCmdSetFragmentShadingRateKHR},
    {"vkCmdSetFrontFace", (PFN_vkVoidFunction)&vkCmdSetFrontFace},
    {"vkCmdSetFrontFaceEXT", (PFN_vkVoidFunction)&vkCmdSetFrontFaceEXT},
    {"vkCmdSetLineRasterizationModeEXT", (PFN_vkVoidFunction)&vkCmdSetLineRasterizationModeEXT},
    {"vkCmdSetLineStippleEXT", (PFN_vkVoidFunction)&vkCmdSetLineStippleEXT},
    {"vkCmdSetLineStippleEnableEXT", (PFN_vkVoidFunction)&vkCmdSetLineStippleEnableEXT},
    {"vkCmdSetLineWidth", (PFN_vkVoidFunction)&vkCmdSetLineWidth},
    {"vkCmdSetLogicOpEXT", (PFN_vkVoidFunction)&vkCmdSetLogicOpEXT},
    {"vkCmdSetLogicOpEnableEXT", (PFN_vkVoidFunction)&vkCmdSetLogicOpEnableEXT},
    {"vkCmdSetPatchControlPointsEXT", (PFN_vkVoidFunction)&vkCmdSetPatchControlPointsEXT},
    {"vkCmdSetPerformanceMarkerINTEL", (PFN_vkVoidFunction)&vkCmdSetPerformanceMarkerINTEL},
    {"vkCmdSetPerformanceOverrideINTEL", (PFN_vkVoidFunction)&vkCmdSetPerformanceOverrideINTEL},
    {"vkCmdSetPerformanceStreamMarkerINTEL", (PFN_vkVoidFunction)&vkCmdSetPerformanceStreamMarkerINTEL},
    {"vkCmdSetPolygonModeEXT", (PFN_vkVoidFunction)&vkCmdSetPolygonModeEXT},
    {"vkCmdSetPrimitiveRestartEnable", (PFN_vkVoidFunction)&vkCmdSetPrimitiveRestartEnable},
    {"vkCmdSetPrimitiveRestartEnableEXT", (PFN_vkVoidFunction)&vkCmdSetPrimitiveRestartEnableEXT},
    {"vkCmdSetPrimitiveTopology", (PFN_vkVoidFunction)&vkCmdSetPrimitiveTopology},
    {"vkCmdSetPrimitiveTopologyEXT", (PFN_vkVoidFunction)&vkCmdSetPrimitiveTopologyEXT},
    {"vkCmdSetProvokingVertexModeEXT", (PFN_vkVoidFunction)&vkCmdSetProvokingVertexModeEXT},
    {"vkCmdSetRasterizationSamplesEXT", (PFN_vkVoidFunction)&vkCmdSetRasterizationSamplesEXT},
    {"vkCmdSetRasterizationStreamEXT", (PFN_vkVoidFunction)&vkCmdSetRasterizationStreamEXT},
    {"vkCmdSetRasterizerDiscardEnable", (PFN_vkVoidFunction)&vkCmdSetRasterizerDiscardEnable},
    {"vkCmdSetRasterizerDiscardEnableEXT", (PFN_vkVoidFunction)&vkCmdSetRasterizerDiscardEnableEXT},
    {"vkCmdSetRayTracingPipelineStackSizeKHR", (PFN_vkVoidFunction)&vkCmdSetRayTracingPipelineStackSizeKHR},
    {"vkCmdSetRepresentativeFragmentTestEnableNV", (PFN_vkVoidFunction)&vkCmdSetRepresentativeFragmentTestEnableNV},
    {"vkCmdSetSampleLocationsEXT", (PFN_vkVoidFunction)&vkCmdSetSampleLocationsEXT},
    {"vkCmdSetSampleLocationsEnableEXT", (PFN_vkVoidFunction)&vkCmdSetSampleLocationsEnableEXT},
    {"vkCmdSetSampleMaskEXT", (PFN_vkVoidFunction)&vkCmdSetSampleMaskEXT},
    {"vkCmdSetScissor", (PFN_vkVoidFunction)&vkCmdSetScissor},
    {"vkCmdSetScissorWithCount", (PFN_vkVoidFunction)&vkCmdSetScissorWithCount},
    {"vkCmdSetScissorWithCountEXT", (PFN_vkVoidFunction)&vkCmdSetScissorWithCountEXT},
    {"vkCmdSetShadingRateImageEnableNV", (PFN_vkVoidFunction)&vkCmdSetShadingRateImageEnableNV},
    {"vkCmdSetStencilCompareMask", (PFN_vkVoidFunction)&vkCmdSetStencilCompareMask},
    {"vkCmdSetStencilOp", (PFN_vkVoidFunction)&vkCmdSetStencilOp},
    {"vkCmdSetStencilOpEXT", (PFN_vkVoidFunction)&vkCmdSetStencilOpEXT},
    {"vkCmdSetStencilReference", (PFN_vkVoidFunction)&vkCmdSetStencilReference},
    {"vkCmdSetStencilTestEnable", (PFN_vkVoidFunction)&vkCmdSetStencilTestEnable},
    {"vkCmdSetStencilTestEnableEXT", (PFN_vkVoidFunction)&vkCmdSetStencilTestEnableEXT},
    {"vkCmdSetStencilWriteMask", (PFN_vkVoidFunction)&vkCmdSetStencilWriteMask},
    {"vkCmdSetTessellationDomainOriginEXT", (PFN_vkVoidFunction)&vkCmdSetTessellationDomainOriginEXT},
    {"vkCmdSetVertexInputEXT", (PFN_vkVoidFunction)&vkCmdSetVertexInputEXT},
    {"vkCmdSetViewport", (PFN_vkVoidFunction)&vkCmdSetViewport},
    {"vkCmdSetViewportShadingRatePaletteNV", (PFN_vkVoidFunction)&vkCmdSetViewportShadingRatePaletteNV},
    {"vkCmdSetViewportSwizzleNV", (PFN_vkVoidFunction)&vkCmdSetViewportSwizzleNV},
    {"vkCmdSetViewportWScalingEnableNV", (PFN_vkVoidFunction)&vkCmdSetViewportWScalingEnableNV},
    {"vkCmdSetViewportWScalingNV", (PFN_vkVoidFunction)&vkCmdSetViewportWScalingNV},
    {"vkCmdSetViewportWithCount", (PFN_vkVoidFunction)&vkCmdSetViewportWithCount},
    {"vkCmdSetViewportWithCountEXT", (PFN_vkVoidFunction)&vkCmdSetViewportWithCountEXT},
    {"vkCmdSubpassShadingHUAWEI", (PFN_vkVoidFunction)&vkCmdSubpassShadingHUAWEI},
    {"vkCmdTraceRaysIndirect2KHR", (PFN_vkVoidFunction)&vkCmdTraceRaysIndirect2KHR},
    {"vkCmdTraceRaysIndirectKHR", (PFN_vkVoidFunction)&vkCmdTraceRaysIndirectKHR},
    {"vkCmdTraceRaysKHR", (PFN_vkVoidFunction)&vkCmdTraceRaysKHR},
    {"vkCmdTraceRaysNV", (PFN_vkVoidFunction)&vkCmdTraceRaysNV},
    {"vkCmdUpdateBuffer", (PFN_vkVoidFunction)&vkCmdUpdateBuffer},
    {"vkCmdUpdatePipelineIndirectBufferNV", (PFN_vkVoidFunction)&vkCmdUpdatePipelineIndirectBufferNV},
    {"vkCmdWaitEvents", (PFN_vkVoidFunction)&vkCmdWaitEvents},
    {"vkCmdWaitEvents2", (PFN_vkVoidFunction)&vkCmdWaitEvents2},
    {"vkCmdWaitEvents2KHR", (PFN_vkVoidFunction)&vkCmdWaitEvents2KHR},
    {"vkCmdWriteAccelerationStructuresPropertiesKHR", (PFN_vkVoidFunction)&vkCmdWriteAccelerationStructuresPropertiesKHR},
    {"vkCmdWriteAccelerationStructuresPropertiesNV", (PFN_vkVoidFunction)&vkCmdWriteAccelerationStructuresPropertiesNV},
    {"vkCmdWriteBufferMarker2AMD", (PFN_vkVoidFunction)&vkCmdWriteBufferMarker2AMD},
    {"vkCmdWriteBufferMarkerAMD", (PFN_vkVoidFunction)&vkCmdWriteBufferMarkerAMD},
    {"vkCmdWriteMicromapsPropertiesEXT", (PFN_vkVoidFunction)&vkCmdWriteMicromapsPropertiesEXT},
    {"vkCmdWriteTimestamp", (PFN_vkVoidFunction)&vkCmdWriteTimestamp},
    {"vkCmdWriteTimestamp2", (PFN_vkVoidFunction)&vkCmdWriteTimestamp2},
    {"vkCmdWriteTimestamp2KHR", (PFN_vkVoidFunction)&vkCmdWriteTimestamp2KHR},
    {"vkCompileDeferredNV", (PFN_vkVoidFunction)&vkCompileDeferredNV},
    {"vkCopyAccelerationStructureKHR", (PFN_vkVoidFunction)&vkCopyAccelerationStructureKHR},
    {"vkCopyAccelerationStructureToMemoryKHR", (PFN_vkVoidFunction)&vkCopyAccelerationStructureToMemoryKHR},
    {"vkCopyImageToImageEXT", (PFN_vkVoidFunction)&vkCopyImageToImageEXT},
    {"vkCopyImageToMemoryEXT", (PFN_vkVoidFunction)&vkCopyImageToMemoryEXT},
    {"vkCopyMemoryToAccelerationStructureKHR", (PFN_vkVoidFunction)&vkCopyMemoryToAccelerationStructureKHR},
    {"vkCopyMemoryToImageEXT", (PFN_vkVoidFunction)&vkCopyMemoryToImageEXT},
    {"vkCopyMemoryToMicromapEXT", (PFN_vkVoidFunction)&vkCopyMemoryToMicromapEXT},
    {"vkCopyMicromapEXT", (PFN_vkVoidFunction)&vkCopyMicromapEXT},
    {"vkCopyMicromapToMemoryEXT", (PFN_vkVoidFunction)&vkCopyMicromapToMemoryEXT},
    {"vkCreateAccelerationStructureKHR", (PFN_vkVoidFunction)&vkCreateAccelerationStructureKHR},
    {"vkCreateAccelerationStructureNV", (PFN_vkVoidFunction)&vkCreateAccelerationStructureNV},
    {"vkCreateAndroidSurfaceKHR", (PFN_vkVoidFunction)&vkCreateAndroidSurfaceKHR},
    {"vkCreateBuffer", (PFN_vkVoidFunction)&vkCreateBuffer},
    {"vkCreateBufferView", (PFN_vkVoidFunction)&vkCreateBufferView},
    {"vkCreateCommandPool", (PFN_vkVoidFunction)&vkCreateCommandPool},
    {"vkCreateComputePipelines", (PFN_vkVoidFunction)&vkCreateComputePipelines},
    {"vkCreateCuFunctionNVX", (PFN_vkVoidFunction)&vkCreateCuFunctionNVX},
    {"vkCreateCuModuleNVX", (PFN_vkVoidFunction)&vkCreateCuModuleNVX},
    {"vkCreateCudaFunctionNV", (PFN_vkVoidFunction)&vkCreateCudaFunctionNV},
    {"vkCreateCudaModuleNV", (PFN_vkVoidFunction)&vkCreateCudaModuleNV},
    {"vkCreateDebugReportCallbackEXT", (PFN_vkVoidFunction)&vkCreateDebugReportCallbackEXT},
    {"vkCreateDebugUtilsMessengerEXT", (PFN_vkVoidFunction)&vkCreateDebugUtilsMessengerEXT},
    {"vkCreateDeferredOperationKHR", (PFN_vkVoidFunction)&vkCreateDeferredOperationKHR},
    {"vkCreateDescriptorPool", (PFN_vkVoidFunction)&vkCreateDescriptorPool},
    {"vkCreateDescriptorSetLayout", (PFN_vkVoidFunction)&vkCreateDescriptorSetLayout},
    {"vkCreateDescriptorUpdateTemplate", (PFN_vkVoidFunction)&vkCreateDescriptorUpdateTemplate},
    {"vkCreateDescriptorUpdateTemplateKHR", (PFN_vkVoidFunction)&vkCreateDescriptorUpdateTemplateKHR},
    {"vkCreateDevice", (PFN_vkVoidFunction)&vkCreateDevice},
    {"vkCreateDisplayModeKHR", (PFN_vkVoidFunction)&vkCreateDisplayModeKHR},
    {"vkCreateDisplayPlaneSurfaceKHR", (PFN_vkVoidFunction)&vkCreateDisplayPlaneSurfaceKHR},
    {"vkCreateEvent", (PFN_vkVoidFunction)&vkCreateEvent},
    {"vkCreateFence", (PFN_vkVoidFunction)&vkCreateFence},
    {"vkCreateFramebuffer", (PFN_vkVoidFunction)&vkCreateFramebuffer},
    {"vkCreateGraphicsPipelines", (PFN_vkVoidFunction)&vkCreateGraphicsPipelines},
    {"vkCreateHeadlessSurfaceEXT", (PFN_vkVoidFunction)&vkCreateHeadlessSurfaceEXT},
    {"vkCreateImage", (PFN_vkVoidFunction)&vkCreateImage},
    {"vkCreateImageView", (PFN_vkVoidFunction)&vkCreateImageView},
    {"vkCreateIndirectCommandsLayoutNV", (PFN_vkVoidFunction)&vkCreateIndirectCommandsLayoutNV},
    {"vkCreateInstance", (PFN_vkVoidFunction)&vkCreateInstance},
    {"vkCreateMicromapEXT", (PFN_vkVoidFunction)&vkCreateMicromapEXT},
    {"vkCreateOpticalFlowSessionNV", (PFN_vkVoidFunction)&vkCreateOpticalFlowSessionNV},
    {"vkCreatePipelineCache", (PFN_vkVoidFunction)&vkCreatePipelineCache},
    {"vkCreatePipelineLayout", (PFN_vkVoidFunction)&vkCreatePipelineLayout},
    {"vkCreatePrivateDataSlot", (PFN_vkVoidFunction)&vkCreatePrivateDataSlot},
    {"vkCreatePrivateDataSlotEXT", (PFN_vkVoidFunction)&vkCreatePrivateDataSlotEXT},
    {"vkCreateQueryPool", (PFN_vkVoidFunction)&vkCreateQueryPool},
    {"vkCreateRayTracingPipelinesKHR", (PFN_vkVoidFunction)&vkCreateRayTracingPipelinesKHR},
    {"vkCreateRayTracingPipelinesNV", (PFN_vkVoidFunction)&vkCreateRayTracingPipelinesNV},
    {"vkCreateRenderPass", (PFN_vkVoidFunction)&vkCreateRenderPass},
    {"vkCreateRenderPass2", (PFN_vkVoidFunction)&vkCreateRenderPass2},
    {"vkCreateRenderPass2KHR", (PFN_vkVoidFunction)&vkCreateRenderPass2KHR},
    {"vkCreateSampler", (PFN_vkVoidFunction)&vkCreateSampler},
    {"vkCreateSamplerYcbcrConversion", (PFN_vkVoidFunction)&vkCreateSamplerYcbcrConversion},
    {"vkCreateSamplerYcbcrConversionKHR", (PFN_vkVoidFunction)&vkCreateSamplerYcbcrConversionKHR},
    {"vkCreateSemaphore", (PFN_vkVoidFunction)&vkCreateSemaphore},
    {"vkCreateShaderModule", (PFN_vkVoidFunction)&vkCreateShaderModule},
    {"vkCreateShadersEXT", (PFN_vkVoidFunction)&vkCreateShadersEXT},
    {"vkCreateSharedSwapchainsKHR", (PFN_vkVoidFunction)&vkCreateSharedSwapchainsKHR},
    {"vkCreateSwapchainKHR", (PFN_vkVoidFunction)&vkCreateSwapchainKHR},
    {"vkCreateValidationCacheEXT", (PFN_vkVoidFunction)&vkCreateValidationCacheEXT},
    {"vkCreateVideoSessionKHR", (PFN_vkVoidFunction)&vkCreateVideoSessionKHR},
    {"vkCreateVideoSessionParametersKHR", (PFN_vkVoidFunction)&vkCreateVideoSessionParametersKHR},
    {"vkDebugMarkerSetObjectNameEXT", (PFN_vkVoidFunction)&vkDebugMarkerSetObjectNameEXT},
    {"vkDebugMarkerSetObjectTagEXT", (PFN_vkVoidFunction)&vkDebugMarkerSetObjectTagEXT},
    {"vkDebugReportMessageEXT", (PFN_vkVoidFunction)&vkDebugReportMessageEXT},
    {"vkDeferredOperationJoinKHR", (PFN_vkVoidFunction)&vkDeferredOperationJoinKHR},
    {"vkDestroyAccelerationStructureKHR", (PFN_vkVoidFunction)&vkDestroyAccelerationStructureKHR},
    {"vkDestroyAccelerationStructureNV", (PFN_vkVoidFunction)&vkDestroyAccelerationStructureNV},
    {"vkDestroyBuffer", (PFN_vkVoidFunction)&vkDestroyBuffer},
    {"vkDestroyBufferView", (PFN_vkVoidFunction)&vkDestroyBufferView},
    {"vkDestroyCommandPool", (PFN_vkVoidFunction)&vkDestroyCommandPool},
    {"vkDestroyCuFunctionNVX", (PFN_vkVoidFunction)&vkDestroyCuFunctionNVX},
    {"vkDestroyCuModuleNVX", (PFN_vkVoidFunction)&vkDestroyCuModuleNVX},
    {"vkDestroyCudaFunctionNV", (PFN_vkVoidFunction)&vkDestroyCudaFunctionNV},
    {"vkDestroyCudaModuleNV", (PFN_vkVoidFunction)&vkDestroyCudaModuleNV},
    {"vkDestroyDebugReportCallbackEXT", (PFN_vkVoidFunction)&vkDestroyDebugReportCallbackEXT},
    {"vkDestroyDebugUtilsMessengerEXT", (PFN_vkVoidFunction)&vkDestroyDebugUtilsMessengerEXT},
    {"vkDestroyDeferredOperationKHR", (PFN_vkVoidFunction)&vkDestroyDeferredOperationKHR},
    {"vkDestroyDescriptorPool", (PFN_vkVoidFunction)&vkDestroyDescriptorPool},
    {"vkDestroyDescriptorSetLayout", (PFN_vkVoidFunction)&vkDestroyDescriptorSetLayout},
    {"vkDestroyDescriptorUpdateTemplate", (PFN_vkVoidFunction)&vkDestroyDescriptorUpdateTemplate},
    {"vkDestroyDescriptorUpdateTemplateKHR", (PFN_vkVoidFunction)&vkDestroyDescriptorUpdateTemplateKHR},
    {"vkDestroyDevice", (PFN_vkVoidFunction)&vkDestroyDevice},
    {"vkDestroyEvent", (PFN_vkVoidFunction)&vkDestroyEvent},
    {"vkDestroyFence", (PFN_vkVoidFunction)&vkDestroyFence},
    {"vkDestroyFramebuffer", (PFN_vkVoidFunction)&vkDestroyFramebuffer},
    {"vkDestroyImage", (PFN_vkVoidFunction)&vkDestroyImage},
    {"vkDestroyImageView", (PFN_vkVoidFunction)&vkDestroyImageView},
    {"vkDestroyIndirectCommandsLayoutNV", (PFN_vkVoidFunction)&vkDestroyIndirectCommandsLayoutNV},
    {"vkDestroyInstance", (PFN_vkVoidFunction)&vkDestroyInstance},
    {"vkDestroyMicromapEXT", (PFN_vkVoidFunction)&vkDestroyMicromapEXT},
    {"vkDestroyOpticalFlowSessionNV", (PFN_vkVoidFunction)&vkDestroyOpticalFlowSessionNV},
    {"vkDestroyPipeline", (PFN_vkVoidFunction)&vkDestroyPipeline},
    {"vkDestroyPipelineCache", (PFN_vkVoidFunction)&vkDestroyPipelineCache},
    {"vkDestroyPipelineLayout", (PFN_vkVoidFunction)&vkDestroyPipelineLayout},
    {"vkDestroyPrivateDataSlot", (PFN_vkVoidFunction)&vkDestroyPrivateDataSlot},
    {"vkDestroyPrivateDataSlotEXT", (PFN_vkVoidFunction)&vkDestroyPrivateDataSlotEXT},
    {"vkDestroyQueryPool", (PFN_vkVoidFunction)&vkDestroyQueryPool},
    {"vkDestroyRenderPass", (PFN_vkVoidFunction)&vkDestroyRenderPass},
    {"vkDestroySampler", (PFN_vkVoidFunction)&vkDestroySampler},
    {"vkDestroySamplerYcbcrConversion", (PFN_vkVoidFunction)&vkDestroySamplerYcbcrConversion},
    {"vkDestroySamplerYcbcrConversionKHR", (PFN_vkVoidFunction)&vkDestroySamplerYcbcrConversionKHR},
    {"vkDestroySemaphore", (PFN_vkVoidFunction)&vkDestroySemaphore},
    {"vkDestroyShaderEXT", (PFN_vkVoidFunction)&vkDestroyShaderEXT},
    {"vkDestroyShaderModule", (PFN_vkVoidFunction)&vkDestroyShaderModule},
    {"vkDestroySurfaceKHR", (PFN_vkVoidFunction)&vkDestroySurfaceKHR},
    {"vkDestroySwapchainKHR", (PFN_vkVoidFunction)&vkDestroySwapchainKHR},
    {"vkDestroyValidationCacheEXT", (PFN_vkVoidFunction)&vkDestroyValidationCacheEXT},
    {"vkDestroyVideoSessionKHR", (PFN_vkVoidFunction)&vkDestroyVideoSessionKHR},
    {"vkDestroyVideoSessionParametersKHR", (PFN_vkVoidFunction)&vkDestroyVideoSessionParametersKHR},
    {"vkDeviceWaitIdle", (PFN_vkVoidFunction)&vkDeviceWaitIdle},
    {"vkDisplayPowerControlEXT", (PFN_vkVoidFunction)&vkDisplayPowerControlEXT},
    {"vkEndCommandBuffer", (PFN_vkVoidFunction)&vkEndCommandBuffer},
    {"vkEnumerateDeviceExtensionProperties", (PFN_vkVoidFunction)&vkEnumerateDeviceExtensionProperties},
    {"vkEnumerateDeviceLayerProperties", (PFN_vkVoidFunction)&vkEnumerateDeviceLayerProperties},
    {"vkEnumerateInstanceExtensionProperties", (PFN_vkVoidFunction)&vkEnumerateInstanceExtensionProperties},
    {"vkEnumerateInstanceLayerProperties", (PFN_vkVoidFunction)&vkEnumerateInstanceLayerProperties},
    {"vkEnumerateInstanceVersion", (PFN_vkVoidFunction)&vkEnumerateInstanceVersion},
    {"vkEnumeratePhysicalDeviceGroups", (PFN_vkVoidFunction)&vkEnumeratePhysicalDeviceGroups},
    {"vkEnumeratePhysicalDeviceGroupsKHR", (PFN_vkVoidFunction)&vkEnumeratePhysicalDeviceGroupsKHR},
    {"vkEnumeratePhysicalDeviceQueueFamilyPerformanceQueryCountersKHR", (PFN_vkVoidFunction)&vkEnumeratePhysicalDeviceQueueFamilyPerformanceQueryCountersKHR},
    {"vkEnumeratePhysicalDevices", (PFN_vkVoidFunction)&vkEnumeratePhysicalDevices},
    {"vkFlushMappedMemoryRanges", (PFN_vkVoidFunction)&vkFlushMappedMemoryRanges},
    {"vkFreeCommandBuffers", (PFN_vkVoidFunction)&vkFreeCommandBuffers},
    {"vkFreeDescriptorSets", (PFN_vkVoidFunction)&vkFreeDescriptorSets},
    {"vkFreeMemory", (PFN_vkVoidFunction)&vkFreeMemory},
    {"vkGetAccelerationStructureBuildSizesKHR", (PFN_vkVoidFunction)&vkGetAccelerationStructureBuildSizesKHR},
    {"vkGetAccelerationStructureDeviceAddressKHR", (PFN_vkVoidFunction)&vkGetAccelerationStructureDeviceAddressKHR},
    {"vkGetAccelerationStructureHandleNV", (PFN_vkVoidFunction)&vkGetAccelerationStructureHandleNV},
    {"vkGetAccelerationStructureMemoryRequirementsNV", (PFN_vkVoidFunction)&vkGetAccelerationStructureMemoryRequirementsNV},
    {"vkGetAccelerationStructureOpaqueCaptureDescriptorDataEXT", (PFN_vkVoidFunction)&vkGetAccelerationStructureOpaqueCaptureDescriptorDataEXT},
    {"vkGetAndroidHardwareBufferPropertiesANDROID", (PFN_vkVoidFunction)&vkGetAndroidHardwareBufferPropertiesANDROID},
    {"vkGetBufferDeviceAddress", (PFN_vkVoidFunction)&vkGetBufferDeviceAddress},
    {"vkGetBufferDeviceAddressEXT", (PFN_vkVoidFunction)&vkGetBufferDeviceAddressEXT},
    {"vkGetBufferDeviceAddressKHR", (PFN_vkVoidFunction)&vkGetBufferDeviceAddressKHR},
    {"vkGetBufferMemoryRequirements", (PFN_vkVoidFunction)&vkGetBufferMemoryRequirements},
    {"vkGetBufferMemoryRequirements2", (PFN_vkVoidFunction)&vkGetBufferMemoryRequirements2},
    {"vkGetBufferMemoryRequirements2KHR", (PFN_vkVoidFunction)&vkGetBufferMemoryRequirements2KHR},
    {"vkGetBufferOpaqueCaptureAddress", (PFN_vkVoidFunction)&vkGetBufferOpaqueCaptureAddress},
    {"vkGetBufferOpaqueCaptureAddressKHR", (PFN_vkVoidFunction)&vkGetBufferOpaqueCaptureAddressKHR},
    {"vkGetBufferOpaqueCaptureDescriptorDataEXT", (PFN_vkVoidFunction)&vkGetBufferOpaqueCaptureDescriptorDataEXT},
    {"vkGetCalibratedTimestampsEXT", (PFN_vkVoidFunction)&vkGetCalibratedTimestampsEXT},
    {"vkGetCalibratedTimestampsKHR", (PFN_vkVoidFunction)&vkGetCalibratedTimestampsKHR},
    {"vkGetCudaModuleCacheNV", (PFN_vkVoidFunction)&vkGetCudaModuleCacheNV},
    {"vkGetDeferredOperationMaxConcurrencyKHR", (PFN_vkVoidFunction)&vkGetDeferredOperationMaxConcurrencyKHR},
    {"vkGetDeferredOperationResultKHR", (PFN_vkVoidFunction)&vkGetDeferredOperationResultKHR},
    {"vkGetDescriptorEXT", (PFN_vkVoidFunction)&vkGetDescriptorEXT},
    {"vkGetDescriptorSetHostMappingVALVE", (PFN_vkVoidFunction)&vkGetDescriptorSetHostMappingVALVE},
    {"vkGetDescriptorSetLayoutBindingOffsetEXT", (PFN_vkVoidFunction)&vkGetDescriptorSetLayoutBindingOffsetEXT},
    {"vkGetDescriptorSetLayoutHostMappingInfoVALVE", (PFN_vkVoidFunction)&vkGetDescriptorSetLayoutHostMappingInfoVALVE},
    {"vkGetDescriptorSetLayoutSizeEXT", (PFN_vkVoidFunction)&vkGetDescriptorSetLayoutSizeEXT},
    {"vkGetDescriptorSetLayoutSupport", (PFN_vkVoidFunction)&vkGetDescriptorSetLayoutSupport},
    {"vkGetDescriptorSetLayoutSupportKHR", (PFN_vkVoidFunction)&vkGetDescriptorSetLayoutSupportKHR},
    {"vkGetDeviceAccelerationStructureCompatibilityKHR", (PFN_vkVoidFunction)&vkGetDeviceAccelerationStructureCompatibilityKHR},
    {"vkGetDeviceBufferMemoryRequirements", (PFN_vkVoidFunction)&vkGetDeviceBufferMemoryRequirements},
    {"vkGetDeviceBufferMemoryRequirementsKHR", (PFN_vkVoidFunction)&vkGetDeviceBufferMemoryRequirementsKHR},
    {"vkGetDeviceFaultInfoEXT", (PFN_vkVoidFunction)&vkGetDeviceFaultInfoEXT},
    {"vkGetDeviceGroupPeerMemoryFeatures", (PFN_vkVoidFunction)&vkGetDeviceGroupPeerMemoryFeatures},
    {"vkGetDeviceGroupPeerMemoryFeaturesKHR", (PFN_vkVoidFunction)&vkGetDeviceGroupPeerMemoryFeaturesKHR},
    {"vkGetDeviceGroupPresentCapabilitiesKHR", (PFN_vkVoidFunction)&vkGetDeviceGroupPresentCapabilitiesKHR},
    {"vkGetDeviceGroupSurfacePresentModesKHR", (PFN_vkVoidFunction)&vkGetDeviceGroupSurfacePresentModesKHR},
    {"vkGetDeviceImageMemoryRequirements", (PFN_vkVoidFunction)&vkGetDeviceImageMemoryRequirements},
    {"vkGetDeviceImageMemoryRequirementsKHR", (PFN_vkVoidFunction)&vkGetDeviceImageMemoryRequirementsKHR},
    {"vkGetDeviceImageSparseMemoryRequirements", (PFN_vkVoidFunction)&vkGetDeviceImageSparseMemoryRequirements},
    {"vkGetDeviceImageSparseMemoryRequirementsKHR", (PFN_vkVoidFunction)&vkGetDeviceImageSparseMemoryRequirementsKHR},
    {"vkGetDeviceImageSubresourceLayoutKHR", (PFN_vkVoidFunction)&vkGetDeviceImageSubresourceLayoutKHR},
    {"vkGetDeviceMemoryCommitment", (PFN_vkVoidFunction)&vkGetDeviceMemoryCommitment},
    {"vkGetDeviceMemoryOpaqueCaptureAddress", (PFN_vkVoidFunction)&vkGetDeviceMemoryOpaqueCaptureAddress},
    {"vkGetDeviceMemoryOpaqueCaptureAddressKHR", (PFN_vkVoidFunction)&vkGetDeviceMemoryOpaqueCaptureAddressKHR},
    {"vkGetDeviceMicromapCompatibilityEXT", (PFN_vkVoidFunction)&vkGetDeviceMicromapCompatibilityEXT},
    {"vkGetDeviceQueue", (PFN_vkVoidFunction)&vkGetDeviceQueue},
    {"vkGetDeviceQueue2", (PFN_vkVoidFunction)&vkGetDeviceQueue2},
    {"vkGetDeviceSubpassShadingMaxWorkgroupSizeHUAWEI", (PFN_vkVoidFunction)&vkGetDeviceSubpassShadingMaxWorkgroupSizeHUAWEI},
    {"vkGetDisplayModeProperties2KHR", (PFN_vkVoidFunction)&vkGetDisplayModeProperties2KHR},
    {"vkGetDisplayModePropertiesKHR", (PFN_vkVoidFunction)&vkGetDisplayModePropertiesKHR},
    {"vkGetDisplayPlaneCapabilities2KHR", (PFN_vkVoidFunction)&vkGetDisplayPlaneCapabilities2KHR},
    {"vkGetDisplayPlaneCapabilitiesKHR", (PFN_vkVoidFunction)&vkGetDisplayPlaneCapabilitiesKHR},
    {"vkGetDisplayPlaneSupportedDisplaysKHR", (PFN_vkVoidFunction)&vkGetDisplayPlaneSupportedDisplaysKHR},
    {"vkGetDrmDisplayEXT", (PFN_vkVoidFunction)&vkGetDrmDisplayEXT},
    {"vkGetDynamicRenderingTilePropertiesQCOM", (PFN_vkVoidFunction)&vkGetDynamicRenderingTilePropertiesQCOM},
    {"vkGetEncodedVideoSessionParametersKHR", (PFN_vkVoidFunction)&vkGetEncodedVideoSessionParametersKHR},
    {"vkGetEventStatus", (PFN_vkVoidFunction)&vkGetEventStatus},
    {"vkGetFenceFdKHR", (PFN_vkVoidFunction)&vkGetFenceFdKHR},
    {"vkGetFenceStatus", (PFN_vkVoidFunction)&vkGetFenceStatus},
    {"vkGetFramebufferTilePropertiesQCOM", (PFN_vkVoidFunction)&vkGetFramebufferTilePropertiesQCOM},
    {"vkGetGeneratedCommandsMemoryRequirementsNV", (PFN_vkVoidFunction)&vkGetGeneratedCommandsMemoryRequirementsNV},
    {"vkGetImageDrmFormatModifierPropertiesEXT", (PFN_vkVoidFunction)&vkGetImageDrmFormatModifierPropertiesEXT},
    {"vkGetImageMemoryRequirements", (PFN_vkVoidFunction)&vkGetImageMemoryRequirements},
    {"vkGetImageMemoryRequirements2", (PFN_vkVoidFunction)&vkGetImageMemoryRequirements2},
    {"vkGetImageMemoryRequirements2KHR", (PFN_vkVoidFunction)&vkGetImageMemoryRequirements2KHR},
    {"vkGetImageOpaqueCaptureDescriptorDataEXT", (PFN_vkVoidFunction)&vkGetImageOpaqueCaptureDescriptorDataEXT},
    {"vkGetImageSparseMemoryRequirements", (PFN_vkVoidFunction)&vkGetImageSparseMemoryRequirements},
    {"vkGetImageSparseMemoryRequirements2", (PFN_vkVoidFunction)&vkGetImageSparseMemoryRequirements2},
    {"vkGetImageSparseMemoryRequirements2KHR", (PFN_vkVoidFunction)&vkGetImageSparseMemoryRequirements2KHR},
    {"vkGetImageSubresourceLayout", (PFN_vkVoidFunction)&vkGetImageSubresourceLayout},
    {"vkGetImageSubresourceLayout2EXT", (PFN_vkVoidFunction)&vkGetImageSubresourceLayout2EXT},
    {"vkGetImageSubresourceLayout2KHR", (PFN_vkVoidFunction)&vkGetImageSubresourceLayout2KHR},
    {"vkGetImageViewAddressNVX", (PFN_vkVoidFunction)&vkGetImageViewAddressNVX},
    {"vkGetImageViewHandleNVX", (PFN_vkVoidFunction)&vkGetImageViewHandleNVX},
    {"vkGetImageViewOpaqueCaptureDescriptorDataEXT", (PFN_vkVoidFunction)&vkGetImageViewOpaqueCaptureDescriptorDataEXT},
    {"vkGetLatencyTimingsNV", (PFN_vkVoidFunction)&vkGetLatencyTimingsNV},
    {"vkGetMemoryAndroidHardwareBufferANDROID", (PFN_vkVoidFunction)&vkGetMemoryAndroidHardwareBufferANDROID},
    {"vkGetMemoryFdKHR", (PFN_vkVoidFunction)&vkGetMemoryFdKHR},
    {"vkGetMemoryFdPropertiesKHR", (PFN_vkVoidFunction)&vkGetMemoryFdPropertiesKHR},
    {"vkGetMemoryHostPointerPropertiesEXT", (PFN_vkVoidFunction)&vkGetMemoryHostPointerPropertiesEXT},
    {"vkGetMemoryRemoteAddressNV", (PFN_vkVoidFunction)&vkGetMemoryRemoteAddressNV},
    {"vkGetMicromapBuildSizesEXT", (PFN_vkVoidFunction)&vkGetMicromapBuildSizesEXT},
    {"vkGetPastPresentationTimingGOOGLE", (PFN_vkVoidFunction)&vkGetPastPresentationTimingGOOGLE},
    {"vkGetPerformanceParameterINTEL", (PFN_vkVoidFunction)&vkGetPerformanceParameterINTEL},
    {"vkGetPhysicalDeviceCalibrateableTimeDomainsEXT", (PFN_vkVoidFunction)&vkGetPhysicalDeviceCalibrateableTimeDomainsEXT},
    {"vkGetPhysicalDeviceCalibrateableTimeDomainsKHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceCalibrateableTimeDomainsKHR},
    {"vkGetPhysicalDeviceCooperativeMatrixPropertiesKHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceCooperativeMatrixPropertiesKHR},
    {"vkGetPhysicalDeviceCooperativeMatrixPropertiesNV", (PFN_vkVoidFunction)&vkGetPhysicalDeviceCooperativeMatrixPropertiesNV},
    {"vkGetPhysicalDeviceDisplayPlaneProperties2KHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceDisplayPlaneProperties2KHR},
    {"vkGetPhysicalDeviceDisplayPlanePropertiesKHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceDisplayPlanePropertiesKHR},
    {"vkGetPhysicalDeviceDisplayProperties2KHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceDisplayProperties2KHR},
    {"vkGetPhysicalDeviceDisplayPropertiesKHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceDisplayPropertiesKHR},
    {"vkGetPhysicalDeviceExternalBufferProperties", (PFN_vkVoidFunction)&vkGetPhysicalDeviceExternalBufferProperties},
    {"vkGetPhysicalDeviceExternalBufferPropertiesKHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceExternalBufferPropertiesKHR},
    {"vkGetPhysicalDeviceExternalFenceProperties", (PFN_vkVoidFunction)&vkGetPhysicalDeviceExternalFenceProperties},
    {"vkGetPhysicalDeviceExternalFencePropertiesKHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceExternalFencePropertiesKHR},
    {"vkGetPhysicalDeviceExternalImageFormatPropertiesNV", (PFN_vkVoidFunction)&vkGetPhysicalDeviceExternalImageFormatPropertiesNV},
    {"vkGetPhysicalDeviceExternalSemaphoreProperties", (PFN_vkVoidFunction)&vkGetPhysicalDeviceExternalSemaphoreProperties},
    {"vkGetPhysicalDeviceExternalSemaphorePropertiesKHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceExternalSemaphorePropertiesKHR},
    {"vkGetPhysicalDeviceFeatures", (PFN_vkVoidFunction)&vkGetPhysicalDeviceFeatures},
    {"vkGetPhysicalDeviceFeatures2", (PFN_vkVoidFunction)&vkGetPhysicalDeviceFeatures2},
    {"vkGetPhysicalDeviceFeatures2KHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceFeatures2KHR},
    {"vkGetPhysicalDeviceFormatProperties", (PFN_vkVoidFunction)&vkGetPhysicalDeviceFormatProperties},
    {"vkGetPhysicalDeviceFormatProperties2", (PFN_vkVoidFunction)&vkGetPhysicalDeviceFormatProperties2},
    {"vkGetPhysicalDeviceFormatProperties2KHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceFormatProperties2KHR},
    {"vkGetPhysicalDeviceFragmentShadingRatesKHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceFragmentShadingRatesKHR},
    {"vkGetPhysicalDeviceImageFormatProperties", (PFN_vkVoidFunction)&vkGetPhysicalDeviceImageFormatProperties},
    {"vkGetPhysicalDeviceImageFormatProperties2", (PFN_vkVoidFunction)&vkGetPhysicalDeviceImageFormatProperties2},
    {"vkGetPhysicalDeviceImageFormatProperties2KHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceImageFormatProperties2KHR},
    {"vkGetPhysicalDeviceMemoryProperties", (PFN_vkVoidFunction)&vkGetPhysicalDeviceMemoryProperties},
    {"vkGetPhysicalDeviceMemoryProperties2", (PFN_vkVoidFunction)&vkGetPhysicalDeviceMemoryProperties2},
    {"vkGetPhysicalDeviceMemoryProperties2KHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceMemoryProperties2KHR},
    {"vkGetPhysicalDeviceMultisamplePropertiesEXT", (PFN_vkVoidFunction)&vkGetPhysicalDeviceMultisamplePropertiesEXT},
    {"vkGetPhysicalDeviceOpticalFlowImageFormatsNV", (PFN_vkVoidFunction)&vkGetPhysicalDeviceOpticalFlowImageFormatsNV},
    {"vkGetPhysicalDevicePresentRectanglesKHR", (PFN_vkVoidFunction)&vkGetPhysicalDevicePresentRectanglesKHR},
    {"vkGetPhysicalDeviceProperties", (PFN_vkVoidFunction)&vkGetPhysicalDeviceProperties},
    {"vkGetPhysicalDeviceProperties2", (PFN_vkVoidFunction)&vkGetPhysicalDeviceProperties2},
    {"vkGetPhysicalDeviceProperties2KHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceProperties2KHR},
    {"vkGetPhysicalDeviceQueueFamilyPerformanceQueryPassesKHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceQueueFamilyPerformanceQueryPassesKHR},
    {"vkGetPhysicalDeviceQueueFamilyProperties", (PFN_vkVoidFunction)&vkGetPhysicalDeviceQueueFamilyProperties},
    {"vkGetPhysicalDeviceQueueFamilyProperties2", (PFN_vkVoidFunction)&vkGetPhysicalDeviceQueueFamilyProperties2},
    {"vkGetPhysicalDeviceQueueFamilyProperties2KHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceQueueFamilyProperties2KHR},
    {"vkGetPhysicalDeviceSparseImageFormatProperties", (PFN_vkVoidFunction)&vkGetPhysicalDeviceSparseImageFormatProperties},
    {"vkGetPhysicalDeviceSparseImageFormatProperties2", (PFN_vkVoidFunction)&vkGetPhysicalDeviceSparseImageFormatProperties2},
    {"vkGetPhysicalDeviceSparseImageFormatProperties2KHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceSparseImageFormatProperties2KHR},
    {"vkGetPhysicalDeviceSupportedFramebufferMixedSamplesCombinationsNV", (PFN_vkVoidFunction)&vkGetPhysicalDeviceSupportedFramebufferMixedSamplesCombinationsNV},
    {"vkGetPhysicalDeviceSurfaceCapabilities2EXT", (PFN_vkVoidFunction)&vkGetPhysicalDeviceSurfaceCapabilities2EXT},
    {"vkGetPhysicalDeviceSurfaceCapabilities2KHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceSurfaceCapabilities2KHR},
    {"vkGetPhysicalDeviceSurfaceCapabilitiesKHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceSurfaceCapabilitiesKHR},
    {"vkGetPhysicalDeviceSurfaceFormats2KHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceSurfaceFormats2KHR},
    {"vkGetPhysicalDeviceSurfaceFormatsKHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceSurfaceFormatsKHR},
    {"vkGetPhysicalDeviceSurfacePresentModesKHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceSurfacePresentModesKHR},
    {"vkGetPhysicalDeviceSurfaceSupportKHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceSurfaceSupportKHR},
    {"vkGetPhysicalDeviceToolProperties", (PFN_vkVoidFunction)&vkGetPhysicalDeviceToolProperties},
    {"vkGetPhysicalDeviceToolPropertiesEXT", (PFN_vkVoidFunction)&vkGetPhysicalDeviceToolPropertiesEXT},
    {"vkGetPhysicalDeviceVideoCapabilitiesKHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceVideoCapabilitiesKHR},
    {"vkGetPhysicalDeviceVideoEncodeQualityLevelPropertiesKHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceVideoEncodeQualityLevelPropertiesKHR},
    {"vkGetPhysicalDeviceVideoFormatPropertiesKHR", (PFN_vkVoidFunction)&vkGetPhysicalDeviceVideoFormatPropertiesKHR},
    {"vkGetPipelineCacheData", (PFN_vkVoidFunction)&vkGetPipelineCacheData},
    {"vkGetPipelineExecutableInternalRepresentationsKHR", (PFN_vkVoidFunction)&vkGetPipelineExecutableInternalRepresentationsKHR},
    {"vkGetPipelineExecutablePropertiesKHR", (PFN_vkVoidFunction)&vkGetPipelineExecutablePropertiesKHR},
    {"vkGetPipelineExecutableStatisticsKHR", (PFN_vkVoidFunction)&vkGetPipelineExecutableStatisticsKHR},
    {"vkGetPipelineIndirectDeviceAddressNV", (PFN_vkVoidFunction)&vkGetPipelineIndirectDeviceAddressNV},
    {"vkGetPipelineIndirectMemoryRequirementsNV", (PFN_vkVoidFunction)&vkGetPipelineIndirectMemoryRequirementsNV},
    {"vkGetPipelinePropertiesEXT", (PFN_vkVoidFunction)&vkGetPipelinePropertiesEXT},
    {"vkGetPrivateData", (PFN_vkVoidFunction)&vkGetPrivateData},
    {"vkGetPrivateDataEXT", (PFN_vkVoidFunction)&vkGetPrivateDataEXT},
    {"vkGetQueryPoolResults", (PFN_vkVoidFunction)&vkGetQueryPoolResults},
    {"vkGetQueueCheckpointData2NV", (PFN_vkVoidFunction)&vkGetQueueCheckpointData2NV},
    {"vkGetQueueCheckpointDataNV", (PFN_vkVoidFunction)&vkGetQueueCheckpointDataNV},
    {"vkGetRayTracingCaptureReplayShaderGroupHandlesKHR", (PFN_vkVoidFunction)&vkGetRayTracingCaptureReplayShaderGroupHandlesKHR},
    {"vkGetRayTracingShaderGroupHandlesKHR", (PFN_vkVoidFunction)&vkGetRayTracingShaderGroupHandlesKHR},
    {"vkGetRayTracingShaderGroupHandlesNV", (PFN_vkVoidFunction)&vkGetRayTracingShaderGroupHandlesNV},
    {"vkGetRayTracingShaderGroupStackSizeKHR", (PFN_vkVoidFunction)&vkGetRayTracingShaderGroupStackSizeKHR},
    {"vkGetRefreshCycleDurationGOOGLE", (PFN_vkVoidFunction)&vkGetRefreshCycleDurationGOOGLE},
    {"vkGetRenderAreaGranularity", (PFN_vkVoidFunction)&vkGetRenderAreaGranularity},
    {"vkGetRenderingAreaGranularityKHR", (PFN_vkVoidFunction)&vkGetRenderingAreaGranularityKHR},
    {"vkGetSamplerOpaqueCaptureDescriptorDataEXT", (PFN_vkVoidFunction)&vkGetSamplerOpaqueCaptureDescriptorDataEXT},
    {"vkGetSemaphoreCounterValue", (PFN_vkVoidFunction)&vkGetSemaphoreCounterValue},
    {"vkGetSemaphoreCounterValueKHR", (PFN_vkVoidFunction)&vkGetSemaphoreCounterValueKHR},
    {"vkGetSemaphoreFdKHR", (PFN_vkVoidFunction)&vkGetSemaphoreFdKHR},
    {"vkGetShaderBinaryDataEXT", (PFN_vkVoidFunction)&vkGetShaderBinaryDataEXT},
    {"vkGetShaderInfoAMD", (PFN_vkVoidFunction)&vkGetShaderInfoAMD},
    {"vkGetShaderModuleCreateInfoIdentifierEXT", (PFN_vkVoidFunction)&vkGetShaderModuleCreateInfoIdentifierEXT},
    {"vkGetShaderModuleIdentifierEXT", (PFN_vkVoidFunction)&vkGetShaderModuleIdentifierEXT},
    {"vkGetSwapchainCounterEXT", (PFN_vkVoidFunction)&vkGetSwapchainCounterEXT},
    {"vkGetSwapchainImagesKHR", (PFN_vkVoidFunction)&vkGetSwapchainImagesKHR},
    {"vkGetSwapchainStatusKHR", (PFN_vkVoidFunction)&vkGetSwapchainStatusKHR},
    {"vkGetValidationCacheDataEXT", (PFN_vkVoidFunction)&vkGetValidationCacheDataEXT},
    {"vkGetVideoSessionMemoryRequirementsKHR", (PFN_vkVoidFunction)&vkGetVideoSessionMemoryRequirementsKHR},
    {"vkImportFenceFdKHR", (PFN_vkVoidFunction)&vkImportFenceFdKHR},
    {"vkImportSemaphoreFdKHR", (PFN_vkVoidFunction)&vkImportSemaphoreFdKHR},
    {"vkInitializePerformanceApiINTEL", (PFN_vkVoidFunction)&vkInitializePerformanceApiINTEL},
    {"vkInvalidateMappedMemoryRanges", (PFN_vkVoidFunction)&vkInvalidateMappedMemoryRanges},
    {"vkLatencySleepNV", (PFN_vkVoidFunction)&vkLatencySleepNV},
    {"vkMapMemory", (PFN_vkVoidFunction)&vkMapMemory},
    {"vkMapMemory2KHR", (PFN_vkVoidFunction)&vkMapMemory2KHR},
    {"vkMergePipelineCaches", (PFN_vkVoidFunction)&vkMergePipelineCaches},
    {"vkMergeValidationCachesEXT", (PFN_vkVoidFunction)&vkMergeValidationCachesEXT},
    {"vkQueueBeginDebugUtilsLabelEXT", (PFN_vkVoidFunction)&vkQueueBeginDebugUtilsLabelEXT},
    {"vkQueueBindSparse", (PFN_vkVoidFunction)&vkQueueBindSparse},
    {"vkQueueEndDebugUtilsLabelEXT", (PFN_vkVoidFunction)&vkQueueEndDebugUtilsLabelEXT},
    {"vkQueueInsertDebugUtilsLabelEXT", (PFN_vkVoidFunction)&vkQueueInsertDebugUtilsLabelEXT},
    {"vkQueueNotifyOutOfBandNV", (PFN_vkVoidFunction)&vkQueueNotifyOutOfBandNV},
    {"vkQueuePresentKHR", (PFN_vkVoidFunction)&vkQueuePresentKHR},
    {"vkQueueSetPerformanceConfigurationINTEL", (PFN_vkVoidFunction)&vkQueueSetPerformanceConfigurationINTEL},
    {"vkQueueSubmit", (PFN_vkVoidFunction)&vkQueueSubmit},
    {"vkQueueSubmit2", (PFN_vkVoidFunction)&vkQueueSubmit2},
    {"vkQueueSubmit2KHR", (PFN_vkVoidFunction)&vkQueueSubmit2KHR},
    {"vkQueueWaitIdle", (PFN_vkVoidFunction)&vkQueueWaitIdle},
    {"vkRegisterDeviceEventEXT", (PFN_vkVoidFunction)&vkRegisterDeviceEventEXT},
    {"vkRegisterDisplayEventEXT", (PFN_vkVoidFunction)&vkRegisterDisplayEventEXT},
    {"vkReleaseDisplayEXT", (PFN_vkVoidFunction)&vkReleaseDisplayEXT},
    {"vkReleasePerformanceConfigurationINTEL", (PFN_vkVoidFunction)&vkReleasePerformanceConfigurationINTEL},
    {"vkReleaseProfilingLockKHR", (PFN_vkVoidFunction)&vkReleaseProfilingLockKHR},
    {"vkReleaseSwapchainImagesEXT", (PFN_vkVoidFunction)&vkReleaseSwapchainImagesEXT},
    {"vkResetCommandBuffer", (PFN_vkVoidFunction)&vkResetCommandBuffer},
    {"vkResetCommandPool", (PFN_vkVoidFunction)&vkResetCommandPool},
    {"vkResetDescriptorPool", (PFN_vkVoidFunction)&vkResetDescriptorPool},
    {"vkResetEvent", (PFN_vkVoidFunction)&vkResetEvent},
    {"vkResetFences", (PFN_vkVoidFunction)&vkResetFences},
    {"vkResetQueryPool", (PFN_vkVoidFunction)&vkResetQueryPool},
    {"vkResetQueryPoolEXT", (PFN_vkVoidFunction)&vkResetQueryPoolEXT},
    {"vkSetDebugUtilsObjectNameEXT", (PFN_vkVoidFunction)&vkSetDebugUtilsObjectNameEXT},
    {"vkSetDebugUtilsObjectTagEXT", (PFN_vkVoidFunction)&vkSetDebugUtilsObjectTagEXT},
    {"vkSetDeviceMemoryPriorityEXT", (PFN_vkVoidFunction)&vkSetDeviceMemoryPriorityEXT},
    {"vkSetEvent", (PFN_vkVoidFunction)&vkSetEvent},
    {"vkSetHdrMetadataEXT", (PFN_vkVoidFunction)&vkSetHdrMetadataEXT},
    {"vkSetLatencyMarkerNV", (PFN_vkVoidFunction)&vkSetLatencyMarkerNV},
    {"vkSetLatencySleepModeNV", (PFN_vkVoidFunction)&vkSetLatencySleepModeNV},
    {"vkSetLocalDimmingAMD", (PFN_vkVoidFunction)&vkSetLocalDimmingAMD},
    {"vkSetPrivateData", (PFN_vkVoidFunction)&vkSetPrivateData},
    {"vkSetPrivateDataEXT", (PFN_vkVoidFunction)&vkSetPrivateDataEXT},
    {"vkSignalSemaphore", (PFN_vkVoidFunction)&vkSignalSemaphore},
    {"vkSignalSemaphoreKHR", (PFN_vkVoidFunction)&vkSignalSemaphoreKHR},
    {"vkSubmitDebugUtilsMessageEXT", (PFN_vkVoidFunction)&vkSubmitDebugUtilsMessageEXT},
    {"vkTransitionImageLayoutEXT", (PFN_vkVoidFunction)&vkTransitionImageLayoutEXT},
    {"vkTrimCommandPool", (PFN_vkVoidFunction)&vkTrimCommandPool},
    {"vkTrimCommandPoolKHR", (PFN_vkVoidFunction)&vkTrimCommandPoolKHR},
    {"vkUninitializePerformanceApiINTEL", (PFN_vkVoidFunction)&vkUninitializePerformanceApiINTEL},
    {"vkUnmapMemory", (PFN_vkVoidFunction)&vkUnmapMemory},
    {"vkUnmapMemory2KHR", (PFN_vkVoidFunction)&vkUnmapMemory2KHR},
    {"vkUpdateDescriptorSetWithTemplate", (PFN_vkVoidFunction)&vkUpdateDescriptorSetWithTemplate},
    {"vkUpdateDescriptorSetWithTemplateKHR", (PFN_vkVoidFunction)&vkUpdateDescriptorSetWithTemplateKHR},
    {"vkUpdateDescriptorSets", (PFN_vkVoidFunction)&vkUpdateDescriptorSets},
    {"vkUpdateVideoSessionParametersKHR", (PFN_vkVoidFunction)&vkUpdateVideoSessionParametersKHR},
    {"vkWaitForFences", (PFN_vkVoidFunction)&vkWaitForFences},
    {"vkWaitForPresentKHR", (PFN_vkVoidFunction)&vkWaitForPresentKHR},
    {"vkWaitSemaphores", (PFN_vkVoidFunction)&vkWaitSemaphores},
    {"vkWaitSemaphoresKHR", (PFN_vkVoidFunction)&vkWaitSemaphoresKHR},
    {"vkWriteAccelerationStructuresPropertiesKHR", (PFN_vkVoidFunction)&vkWriteAccelerationStructuresPropertiesKHR},
    {"vkWriteMicromapsPropertiesEXT", (PFN_vkVoidFunction)&vkWriteMicromapsPropertiesEXT},
    {nullptr, nullptr},
};

extern "C" VKAPI_ATTR PFN_vkVoidFunction VKAPI_CALL vkGetInstanceProcAddr(VkInstance instance, const char* name) {
    if (name == nullptr) return nullptr;
    if (instance != VK_NULL_HANDLE) g_instance = instance;
    for (const NameEntry* e = g_entries; e->name != nullptr; ++e) {
        if (std::strcmp(e->name, name) == 0) return e->fn;
    }
    auto backend = backend_gipa();
    return backend != nullptr ? backend(instance != VK_NULL_HANDLE ? instance : g_instance, name) : nullptr;
}

extern "C" VKAPI_ATTR PFN_vkVoidFunction VKAPI_CALL vkGetDeviceProcAddr(VkDevice device, const char* name) {
    if (name == nullptr) return nullptr;
    for (const NameEntry* e = g_entries; e->name != nullptr; ++e) {
        if (std::strcmp(e->name, name) == 0) return e->fn;
    }
    if (g_gdpa != nullptr && device != VK_NULL_HANDLE) {
        auto fn = g_gdpa(device, name);
        if (fn) return fn;
    }
    auto backend = backend_gipa();
    return backend != nullptr ? backend(g_instance, name) : nullptr;
}

