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
lines.append('#include <cctype>')
lines.append('#include <cstdint>')
lines.append('#include <cstdio>')
lines.append('#include <cstdlib>')
lines.append('#include <cstring>')
lines.append('#include <string>')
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
lines.append('static void* g_hal_handle = nullptr;')
lines.append('static void* g_fallback_handle = nullptr;')
lines.append('static VkInstance g_instance = VK_NULL_HANDLE;')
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
lines.append(r'''struct HalCandidate {
    const char* path;
    const char* label;
};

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

static bool is_global_vulkan_name(const char* name) {
    return std::strcmp(name, "vkCreateInstance") == 0 ||
           std::strcmp(name, "vkEnumerateInstanceExtensionProperties") == 0 ||
           std::strcmp(name, "vkEnumerateInstanceLayerProperties") == 0 ||
           std::strcmp(name, "vkEnumerateInstanceVersion") == 0 ||
           std::strcmp(name, "vkGetInstanceProcAddr") == 0;
}

static PFN_vkVoidFunction resolve(VkInstance instance, const char* name) {
    auto backend = backend_gipa();
    if (backend == nullptr) return nullptr;
    // MNN resolves its Vulkan imports through the platform loader first and
    // can reach our wrappers without ever calling vkCreateInstance. In that
    // case g_instance is still null and every non-global lookup would return
    // a null function pointer. Every wrapper passes the live handle it was
    // called with, so adopt it once and use it for GIPA lookups.
    if (g_instance == VK_NULL_HANDLE && instance != VK_NULL_HANDLE) {
        g_instance = instance;
        fprintf(stderr, "[softisp-vulkan] adopted instance via %s\n", name);
    }
    if (g_instance == VK_NULL_HANDLE && !is_global_vulkan_name(name)) return nullptr;
    auto fn = backend(g_instance, name);
    // A probe instance may already have been destroyed; most drivers still
    // return command trampolines from GIPA called with a null instance.
    if (!fn) fn = backend(VK_NULL_HANDLE, name);
    if (!fn) fprintf(stderr, "[softisp-vulkan] unresolved %s\n", name);
    return fn;
}''')
lines.append('')
lines.append('extern "C" VKAPI_ATTR PFN_vkVoidFunction VKAPI_CALL vkGetInstanceProcAddr(VkInstance instance, const char* name);')
lines.append('')

registration = []
for name in sorted(funcs):
    if name in ('vkGetInstanceProcAddr',):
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
    handle = first_handle(fixed_params)
    resolve_arg = f'reinterpret_cast<VkInstance>({handle})' if handle else 'VK_NULL_HANDLE'
    lines.append(f'extern "C" VKAPI_ATTR {ret} VKAPI_CALL {name}({params_s}) {{')
    lines.append(f'    using Fn = {ret} (VKAPI_CALL *)({params_s});')
    lines.append(f'    static Fn fn = reinterpret_cast<Fn>(resolve({resolve_arg}, "{name}"));')
    call_args = ', '.join(names)
    if name == 'vkCreateInstance':
        lines.append(f'    VkResult rc = fn({call_args});')
        lines.append('    if (rc == VK_SUCCESS && pInstance != nullptr) g_instance = *pInstance;')
        lines.append('    return rc;')
    elif name == 'vkDestroyInstance':
        lines.append(f'    fn({call_args});')
        lines.append('    // Keep the last handle: MNN destroys probe instances before the session')
        lines.append('    // creation, and GIPA lookups still need an instance.')
    else:
        lines.append(f'    return fn({call_args});')
    lines.append('}')
    registration.append((name, f'(PFN_vkVoidFunction)&{name}'))

lines.append('')
lines.append('struct NameEntry { const char* name; PFN_vkVoidFunction fn; };')
lines.append('static const NameEntry g_entries[] = {')
lines.append('    {"vkGetInstanceProcAddr", (PFN_vkVoidFunction)&vkGetInstanceProcAddr},')
for name, ptr in registration:
    lines.append(f'    {{"{name}", {ptr}}},')
lines.append('    {nullptr, nullptr},')
lines.append('};')
lines.append('')
lines.append('extern "C" VKAPI_ATTR PFN_vkVoidFunction VKAPI_CALL vkGetInstanceProcAddr(VkInstance instance, const char* name) {')
lines.append('    if (name == nullptr) return nullptr;')
lines.append('    if (instance == VK_NULL_HANDLE && !is_global_vulkan_name(name)) return nullptr;')
lines.append('    if (instance != VK_NULL_HANDLE) g_instance = instance;')
lines.append('    for (const NameEntry* e = g_entries; e->name != nullptr; ++e) {')
lines.append('        if (std::strcmp(e->name, name) == 0) return e->fn;')
lines.append('    }')
lines.append('    auto backend = backend_gipa();')
lines.append('    return backend != nullptr ? backend(instance != VK_NULL_HANDLE ? instance : g_instance, name) : nullptr;')
lines.append('}')
lines.append('')

out = pathlib.Path(__file__).resolve().parents[1] / 'vulkan_loader/softisp_vulkan_loader.cpp'
out.parent.mkdir(parents=True, exist_ok=True)
out.write_text('\n'.join(lines) + '\n')
print(f'generated {len(registration)} wrappers -> {out}')
