import os, pathlib, re

ndk = pathlib.Path(os.environ.get('ANDROID_NDK_ROOT', pathlib.Path.home() / 'android-sdk/ndk/29.0.14206865'))
root = ndk / 'toolchains/llvm/prebuilt/linux-x86_64/sysroot/usr/include/vulkan'
text = ''
for name in ['vulkan_core.h', 'vulkan_android.h']:
    text += (root / name).read_text()

text = re.sub(r'/\*.*?\*/', '', text, flags=re.S)
text = re.sub(r'//[^\n]*', '', text)

pattern = re.compile(r'VKAPI_ATTR\s+(.+?)\s+VKAPI_CALL\s+(vk\w+)\s*\((.*?)\)\s*;', re.S)
funcs = {}
for m in pattern.finditer(text):
    ret, name, params = m.group(1).strip(), m.group(2), m.group(3).strip()
    funcs[name] = (ret, params)

def split_params(s):
    if not s or s == 'void':
        return []
    out, depth, cur = [], 0, ''
    for ch in s:
        if ch in '<([':
            depth += 1
        elif ch in '>)]':
            depth -= 1
        if ch == ',' and depth == 0:
            out.append(cur.strip())
            cur = ''
        else:
            cur += ch
    if cur.strip():
        out.append(cur.strip())
    return out

def param_name(p):
    p = p.strip()
    mm = re.search(r'([A-Za-z_]\w*)\s*(?:\[[^\]]*\])?\s*$', p)
    return mm.group(1) if mm else ''

def first_handle(params):
    for p in params:
        t = p.rsplit(' ', 1)[0] if ' ' in p else p
        if t.startswith('Vk') and t not in ('VkResult', 'VkBool32'):
            return param_name(p)
    return None

lines = []
lines.append('// Generated passthrough loader for Android hwvulkan HAL drivers.')
lines.append('#define VK_USE_PLATFORM_ANDROID_KHR')
lines.append('#define VK_ENABLE_BETA_EXTENSIONS')
lines.append('#include <vulkan/vulkan.h>')
lines.append('#include <sys/system_properties.h>')
lines.append('#include <dlfcn.h>')
lines.append('#include <dirent.h>')
lines.append('#include <cctype>')
lines.append('#include <cstdint>')
lines.append('#include <cstdio>')
lines.append('#include <cstdlib>')
lines.append('#include <cstring>')
lines.append('#include <vector>')
lines.append('#include <string>')
lines.append('#include <mutex>')
lines.append('')
lines.append(r'''#ifndef SOFTISP_VULKAN_VARIANT
#define SOFTISP_VULKAN_VARIANT 0
#endif
#define SOFTISP_VARIANT_AUTO 0
#define SOFTISP_VARIANT_TURNIP 1
#define SOFTISP_VARIANT_FREEDRENO 2
#define SOFTISP_VARIANT_PANVK 3
#define SOFTISP_VARIANT_PANFORK 4
#define SOFTISP_VARIANT_MALI 5
#define SOFTISP_VARIANT_ADRENO 6''')
lines.append('')
lines.append('static PFN_vkGetInstanceProcAddr g_hal_gipa = nullptr;')
lines.append('static PFN_vkGetInstanceProcAddr g_fallback_gipa = nullptr;')
lines.append('static PFN_vkGetDeviceProcAddr g_gdpa = nullptr;')
lines.append('static void* g_hal_handle = nullptr;')
lines.append('static void* g_fallback_handle = nullptr;')
lines.append('static VkInstance g_instance = VK_NULL_HANDLE;')
lines.append('static VkDevice g_device = VK_NULL_HANDLE;')
lines.append('static VkInstance g_instances[16];')
lines.append('static int g_instance_count = 0;')
lines.append('static VkDevice g_devices[16];')
lines.append('static int g_device_count = 0;')
lines.append('static std::mutex g_registry_lock;')
lines.append('')
lines.append(r'''enum class PlatformFamily { Unknown, Adreno, Mali };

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
}''')
lines.append('')
lines.append(r'''static void init_fallback_loader() {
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
}''')
lines.append('')
lines.append(r'''// Tier 1 support: Mesa hwvulkan (Turnip/Panvk) via its Khronos loader and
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
}''')
lines.append('')
lines.append(r'''struct HalCandidate {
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
}''')
lines.append('')
lines.append(r'''static bool probe_candidates(const HalCandidate* candidates) {
    for (const HalCandidate* candidate = candidates; candidate->path != nullptr; ++candidate) {
        if (probe_hal(candidate->path, candidate->label)) return true;
    }
    return false;
}''')
lines.append('')
lines.append(r'''static void init_backend() {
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
}''')
lines.append('')
lines.append('__attribute__((constructor)) static void init_early() { init_backend(); }')
lines.append('')
lines.append(r'''static PFN_vkGetInstanceProcAddr backend_gipa() {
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
}''')
lines.append('')
lines.append('extern "C" VKAPI_ATTR PFN_vkVoidFunction VKAPI_CALL vkGetInstanceProcAddr(VkInstance instance, const char* name);')
lines.append('extern "C" VKAPI_ATTR PFN_vkVoidFunction VKAPI_CALL vkGetDeviceProcAddr(VkDevice device, const char* name);')
lines.append('')

device_handle_types = {
    'VkDevice','VkQueue','VkCommandBuffer'
}

registration = []
for name in sorted(funcs):
    if name in ('vkGetInstanceProcAddr','vkGetDeviceProcAddr'):
        continue
    ret, params_s = funcs[name]
    params = split_params(params_s)
    fixed_params = []
    names = []
    for idx, p in enumerate(params):
        n = param_name(p)
        if not n:
            n = f'unnamed{idx}'
            p = f'{p} {n}'
        fixed_params.append(p)
        names.append(n)
    params_s = ', '.join(fixed_params)
    # Determine dispatch class.
    first_type = fixed_params[0].rsplit(' ', 1)[0] if fixed_params else ''
    # strip pointer/const spacing crudely
    first_type = first_type.replace('const','').replace('*','').strip()
    # handle common form "VkDevice" or "VkDevice                                    device" split above gives full decl; recompute
    first_decl = fixed_params[0] if fixed_params else ''
    m = re.search(r'\b(Vk[A-Za-z0-9_]+)\b', first_decl)
    dispatch_type = m.group(1) if m else ''
    is_device = dispatch_type in device_handle_types
    is_global = name in ('vkCreateInstance','vkEnumerateInstanceExtensionProperties','vkEnumerateInstanceLayerProperties','vkEnumerateInstanceVersion','vkGetDeviceProcAddr')
    handle = first_handle(fixed_params)
    resolve_arg = f'reinterpret_cast<VkInstance>({handle})' if handle else 'VK_NULL_HANDLE'
    lines.append(f'extern "C" VKAPI_ATTR {ret} VKAPI_CALL {name}({params_s}) {{')
    lines.append(f'    using Fn = {ret} (VKAPI_CALL *)({params_s});')
    if is_global:
        resolve_expr = f'resolve_instance(VK_NULL_HANDLE, "{name}")'
        lines.append(f'    static Fn fn = reinterpret_cast<Fn>({resolve_expr});')
    elif is_device:
        # device/queue/command-buffer commands must resolve via vkGetDeviceProcAddr.
        # Use the passed device when the first arg is VkDevice; otherwise use cached device.
        if dispatch_type == 'VkDevice':
            dev_expr = names[0]
        else:
            dev_expr = 'g_device'
        resolve_expr = f'resolve_device(reinterpret_cast<VkDevice>({dev_expr}), "{name}")'
        lines.append(f'    auto fn = reinterpret_cast<Fn>({resolve_expr});')
    else:
        resolve_expr = f'resolve_instance({resolve_arg}, "{name}")'
        lines.append(f'    static Fn fn = reinterpret_cast<Fn>({resolve_expr});')
    if not is_device:
        # A static lookup made before the instance existed would otherwise stay
        # null forever; retry it on later calls (MNN probes instances first).
        lines.append('    if (fn == nullptr) {')
        lines.append(f'        fn = reinterpret_cast<Fn>({resolve_expr});')
        lines.append('    }')
    # Never call a null resolved entry point: turn a missing proc into a clean
    # Vulkan error instead of a SIGSEGV at pc=0.
    lines.append('    if (fn == nullptr) {')
    lines.append(f'        fprintf(stderr, "[softisp-vulkan] null entry {name}\\n");')
    early = {
        'void': 'return;',
        'VkResult': 'return VK_ERROR_INITIALIZATION_FAILED;',
        'PFN_vkVoidFunction': 'return nullptr;',
        'uint32_t': 'return 0;',
        'uint64_t': 'return 0;',
        'VkDeviceSize': 'return 0;',
        'VkDeviceAddress': 'return 0;',
    }.get(ret)
    if early is not None:
        lines.append(f'        {early}')
    else:
        lines.append('        return {};')
    lines.append('    }')
    call_args = ', '.join(names)
    if name == 'vkCreateInstance':
        lines.append(f'    VkResult rc = fn({call_args});')
        lines.append('    if (rc == VK_SUCCESS && pInstance != nullptr) register_instance(*pInstance);')
        lines.append('    return rc;')
    elif name == 'vkDestroyInstance':
        lines.append(f'    fn({call_args});')
        # Keep g_gdpa: it is a driver code pointer that stays valid while the
        # driver library is loaded, and MNN creates/destroys probe instances
        # before running on a still-alive one. Nulling it here made later
        # device commands unresolvable (vkCreateFence -> null -> SIGSEGV).
        lines.append('    unregister_instance(instance);')
    elif name == 'vkCreateDevice':
        lines.append('    if (trace_enabled() && pCreateInfo != nullptr) {')
        lines.append('        fprintf(stderr, "[softisp-vulkan] vkCreateDevice exts=%u:", pCreateInfo->enabledExtensionCount);')
        lines.append('        for (uint32_t i = 0; i < pCreateInfo->enabledExtensionCount; ++i) fprintf(stderr, " %s", pCreateInfo->ppEnabledExtensionNames[i]);')
        lines.append('        fprintf(stderr, "\\n");')
        lines.append('        for (const VkBaseInStructure* b = static_cast<const VkBaseInStructure*>(pCreateInfo->pNext); b != nullptr; b = b->pNext) {')
        lines.append('            fprintf(stderr, "[softisp-vulkan] vkCreateDevice pNext sType=%d\\n", (int)b->sType);')
        lines.append('        }')
        lines.append('    }')
        lines.append(f'    VkResult rc = fn({call_args});')
        lines.append('    if (rc == VK_SUCCESS && pDevice != nullptr) {')
        lines.append('        register_device(*pDevice);')
        lines.append('        ensure_gdpa();')
        lines.append('        if (g_gdpa == nullptr) {')
        lines.append('            auto gipa = backend_gipa();')
        lines.append('            if (gipa != nullptr) g_gdpa = reinterpret_cast<PFN_vkGetDeviceProcAddr>(gipa(g_instance, "vkGetDeviceProcAddr"));')
        lines.append('        }')
        lines.append('    }')
        lines.append('    return rc;')
    elif name == 'vkDestroyDevice':
        lines.append(f'    fn({call_args});')
        # Retain g_gdpa for the same reason as vkDestroyInstance.
        lines.append('    unregister_device(device);')
    elif name == 'vkCreateShaderModule':
        # Surface the module header under SOFTISP_VK_TRACE (the version word
        # decides driver acceptance on pre-1.2 devices) and dump the full
        # module for offline validation when SOFTISP_VK_DUMP_SPV=<dir>.
        lines.append(f'    VkResult rc = fn({call_args});')
        lines.append('    if (trace_enabled() && pCreateInfo != nullptr && pCreateInfo->pCode != nullptr && pCreateInfo->codeSize >= 24) {')
        lines.append('        const uint32_t* hdr = pCreateInfo->pCode;')
        lines.append('        fprintf(stderr, "[softisp-vulkan] vkCreateShaderModule size=%zu hdr=%08x %08x %08x %08x %08x %08x -> %d\\n",')
        lines.append('                pCreateInfo->codeSize, hdr[0], hdr[1], hdr[2], hdr[3], hdr[4], hdr[5], rc);')
        lines.append('        const char* dir = getenv("SOFTISP_VK_DUMP_SPV");')
        lines.append('        if (dir != nullptr) {')
        lines.append('            char path[600];')
        lines.append('            snprintf(path, sizeof(path), "%s/mod_%08x_%zu.spv", dir, hdr[3], pCreateInfo->codeSize);')
        lines.append('            FILE* f = fopen(path, "wb");')
        lines.append('            if (f != nullptr) {')
        lines.append('                fwrite(hdr, 1, pCreateInfo->codeSize, f);')
        lines.append('                fclose(f);')
        lines.append('                fprintf(stderr, "[softisp-vulkan] dumped %s\\n", path);')
        lines.append('            }')
        lines.append('        }')
        lines.append('    }')
        lines.append('    return rc;')
    elif ret == 'VkResult':
        # Surface the driver's failure code under SOFTISP_VK_TRACE: wgpu maps
        # a non-OOM, non-DEVICE_LOST result to a generic "Unexpected error"
        # that hides which call failed and why.
        lines.append(f'    VkResult rc = fn({call_args});')
        lines.append('    if (rc != VK_SUCCESS && trace_enabled()) {')
        lines.append(f'        fprintf(stderr, "[softisp-vulkan] {name} -> %d\\n", rc);')
        lines.append('    }')
        lines.append('    return rc;')
    else:
        lines.append(f'    return fn({call_args});')
    lines.append('}')
    registration.append((name, f'(PFN_vkVoidFunction)&{name}'))

lines.append('')
lines.append('struct NameEntry { const char* name; PFN_vkVoidFunction fn; };')
lines.append('static const NameEntry g_entries[] = {')
lines.append('    {"vkGetInstanceProcAddr", (PFN_vkVoidFunction)&vkGetInstanceProcAddr},')
lines.append('    {"vkGetDeviceProcAddr", (PFN_vkVoidFunction)&vkGetDeviceProcAddr},')
for name, ptr in registration:
    lines.append(f'    {{"{name}", {ptr}}},')
lines.append('    {nullptr, nullptr},')
lines.append('};')
lines.append('')
lines.append('extern "C" VKAPI_ATTR PFN_vkVoidFunction VKAPI_CALL vkGetInstanceProcAddr(VkInstance instance, const char* name) {')
lines.append('    if (name == nullptr) return nullptr;')
# Deliberately permissive: MNN resolves instance commands with a null
# instance before it creates one, and a strict spec check here turns those
# into null function pointers (SIGSEGV at pc=0 during session create).
lines.append('    if (instance != VK_NULL_HANDLE) g_instance = instance;')
lines.append('    for (const NameEntry* e = g_entries; e->name != nullptr; ++e) {')
lines.append('        if (std::strcmp(e->name, name) == 0) return e->fn;')
lines.append('    }')
lines.append('    auto backend = backend_gipa();')
lines.append('    return backend != nullptr ? backend(instance != VK_NULL_HANDLE ? instance : g_instance, name) : nullptr;')
lines.append('}')
lines.append('')
lines.append('extern "C" VKAPI_ATTR PFN_vkVoidFunction VKAPI_CALL vkGetDeviceProcAddr(VkDevice device, const char* name) {')
lines.append('    if (name == nullptr) return nullptr;')
lines.append('    for (const NameEntry* e = g_entries; e->name != nullptr; ++e) {')
lines.append('        if (std::strcmp(e->name, name) == 0) return e->fn;')
lines.append('    }')
lines.append('    if (g_gdpa != nullptr && device != VK_NULL_HANDLE) {')
lines.append('        auto fn = g_gdpa(device, name);')
lines.append('        if (fn) return fn;')
lines.append('    }')
lines.append('    auto backend = backend_gipa();')
lines.append('    return backend != nullptr ? backend(g_instance, name) : nullptr;')
lines.append('}')
lines.append('')

out = pathlib.Path(__file__).resolve().parents[1] / 'vulkan_loader/softisp_vulkan_loader.cpp'
out.parent.mkdir(parents=True, exist_ok=True)
out.write_text('\n'.join(lines) + '\n')
print(f'generated {len(registration)} wrappers -> {out}')
