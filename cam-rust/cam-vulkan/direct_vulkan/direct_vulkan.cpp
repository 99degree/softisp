// Direct Vulkan compute path for RAW16 AHB byte containers.
//
// This module deliberately does not use MNN. It imports AHardwareBuffer objects
// as VkBuffer-backed external memory, runs one compute shader, and waits on a
// fence. Imports are cached per AHardwareBuffer pointer so the per-frame path
// is descriptor writes + one dispatch, with no host upload and no AHB lock.

#include <android/hardware_buffer.h>
#include <vulkan/vulkan.h>
#include <vulkan/vulkan_android.h>

#include <dlfcn.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <pthread.h>
#include <setjmp.h>
#include <signal.h>
#include <string>
#include <vector>

#include "raw16_bgra_image_spv.inc"
#include "raw16_bgra_spv.inc"
#include "raw16_bgra_strided_spv.inc"
#include "raw16_repack_spv.inc"
#include "stats_spv.inc"
#include "isp_image_in_spv.inc"
#include "stats_image_in_spv.inc"

struct NativeHandleLite {
    int version;
    int numFds;
    int numInts;
    int data[1];
};

// Push-constant payload shared by every direct-Vulkan shader. 128 bytes is the
// minimum maxPushConstantsSize a Vulkan device must support. The field order is
// mirrored by the GLSL `Params` block in raw16_bgra*.comp and by DvIspParams in
// cam-vulkan/src/sys.rs:286; change all three together.
struct DvIspParams {
    uint32_t in_width;
    uint32_t in_height;
    uint32_t out_width;
    uint32_t out_height;
    uint32_t flags;
    // `config.y`: the Bayer pattern in bits 0..1 plus the per-stage selectors
    // that do not fit in `flags` (the DV_Y_* bit layout documented in
    // cam-vulkan/src/sys.rs:219-241). The C++ side only ever writes the
    // Bayer pattern; the Rust plan packs the rest.
    uint32_t config_y;
    uint32_t input_stride_bytes;
    uint32_t reserved;
    float sensor_max;
    float blc[4];
    float wb[4];
    float ccm[9];
    float gamma;
    float contrast;
    float brightness;
    float saturation;
    float lsc_strength;
    float exposure;
};

static_assert(sizeof(DvIspParams) == 128, "DvIspParams must stay at 128 bytes");

// Log bridge into the Rust logger (cam-vulkan/src/ffi.rs). The C++ wrapper is
// linked into the same library as the Rust facade, so lines routed here land
// in the host's app log instead of an stderr nobody redirects.
extern "C" void softisp_dv_log(int level, const char* message);

enum DvLogLevel : int {
    DV_LOG_ERROR = 1,
    DV_LOG_WARN = 2,
    DV_LOG_INFO = 3,
    DV_LOG_DEBUG = 4,
};

// printf-style front end over `softisp_dv_log`: formats into a stack buffer
// and only allocates when a line does not fit.
static void dv_log(int level, const char* fmt, ...) {
    char stack[512];
    va_list args;
    va_start(args, fmt);
    const int needed = vsnprintf(stack, sizeof(stack), fmt, args);
    va_end(args);
    if (needed < 0) {
        return;
    }
    if (static_cast<size_t>(needed) < sizeof(stack)) {
        softisp_dv_log(level, stack);
        return;
    }
    std::string heap(static_cast<size_t>(needed) + 1, '\0');
    va_start(args, fmt);
    vsnprintf(&heap[0], heap.size(), fmt, args);
    va_end(args);
    softisp_dv_log(level, heap.c_str());
}

using DvClock = std::chrono::steady_clock;

static double dv_ms_since(DvClock::time_point start) {
    return std::chrono::duration<double, std::milli>(DvClock::now() - start).count();
}

// Push-constant payload of the input regulation repack (raw16_repack.comp):
// source geometry plus the camera AHB's row stride in bytes. 16 bytes is the
// pipeline layout's declared range; the shader mirrors the field order.
struct DvRepackParams {
    uint32_t width;
    uint32_t height;
    uint32_t stride_bytes;
    uint32_t reserved;
};

static_assert(sizeof(DvRepackParams) == 16, "DvRepackParams must stay at 16 bytes");

// Statistics readback shared with cam-vulkan/src/sys.rs:508. The shader
// writes per-workgroup plane sums, per-zone sums and calibration accumulators;
// this is the folded result the host reads.
//
// LAYOUT CHANGE (device validation needed): the struct grew from 84 bytes
// (histogram + plane sums + count) to carry the zone and calibration data the
// aux contract needs. The Rust twin in cam-vulkan/src/sys.rs:534 must assert the
// same size.
struct DvStats {
    uint32_t histogram[16];
    uint32_t plane_sum[4];
    uint32_t pixels;
    // [zone][CFA plane], fixed point (DV_STATS_SUM_SCALE).
    uint32_t zone_plane_sum[48][4];
    uint32_t zone_samples[48][4];
    // Sum of the squared normalised samples, per CFA plane (unscaled).
    float plane_sq_sum[4];
    float plane_min[4];
    float plane_max[4];
};

static_assert(sizeof(DvStats) == 1668, "DvStats layout must match the Rust DvStats");

// Statistics buffer layout written by stats.comp: 16 histogram bins, one sum
// per CFA plane for each of DV_STATS_SLOTS workgroup slots, the sample count,
// then the zone sums/counts and the calibration accumulators.
constexpr uint32_t DV_STATS_HIST_BINS = 16u;
constexpr uint32_t DV_STATS_SLOTS = 4096u;
constexpr uint32_t DV_STATS_ZONE_ROWS = 6u;
constexpr uint32_t DV_STATS_ZONE_COLS = 8u;
constexpr uint32_t DV_STATS_ZONES = DV_STATS_ZONE_ROWS * DV_STATS_ZONE_COLS;
constexpr uint32_t DV_STATS_ZONE_BASE = DV_STATS_HIST_BINS + 4u * DV_STATS_SLOTS + 1u;
constexpr uint32_t DV_STATS_ZONE_SAMPLES_BASE = DV_STATS_ZONE_BASE + DV_STATS_ZONES * 4u;
constexpr uint32_t DV_STATS_SQ_BASE = DV_STATS_ZONE_SAMPLES_BASE + DV_STATS_ZONES * 4u;
constexpr uint32_t DV_STATS_MIN_BASE = DV_STATS_SQ_BASE + 4u * DV_STATS_SLOTS;
constexpr uint32_t DV_STATS_MAX_BASE = DV_STATS_MIN_BASE + 4u;
constexpr uint32_t DV_STATS_WORDS = DV_STATS_MAX_BASE + 4u;
constexpr VkDeviceSize DV_STATS_BYTES = DV_STATS_WORDS * sizeof(uint32_t);
constexpr float DV_STATS_SUM_SCALE = 4095.0f;

// `flags` bits, mirrored by the `DV_FLAG_*` constants in cam-vulkan/src/sys.rs.
constexpr uint32_t DV_FLAG_ISP = 1u;      // run the fused ISP instead of the grey preview
constexpr uint32_t DV_FLAG_AVERAGE = 2u;  // legacy preview: average each packed pair
constexpr uint32_t DV_FLAG_INVERT = 4u;   // legacy strided preview: invert the sample
// Set by the Rust plan; only the shaders read them, so they are allowed to be
// unused in this translation unit. The stage bits and the rotate/colorspace
// sub-fields are mirrored by the DV_FLAG_* / DV_Y_* constants in
// cam-vulkan/src/sys.rs:131-241.
[[maybe_unused]] constexpr uint32_t DV_FLAG_EE = 8u;
[[maybe_unused]] constexpr uint32_t DV_FLAG_LDCI = 1u << 4;
[[maybe_unused]] constexpr uint32_t DV_FLAG_BILATERAL = 1u << 5;
[[maybe_unused]] constexpr uint32_t DV_FLAG_WAVELET = 1u << 6;
[[maybe_unused]] constexpr uint32_t DV_FLAG_AUTO_CONTRAST = 1u << 7;
[[maybe_unused]] constexpr uint32_t DV_FLAG_GRAYSCALE = 1u << 14;
[[maybe_unused]] constexpr uint32_t DV_FLAG_CROP = 1u << 15;
[[maybe_unused]] constexpr uint32_t DV_FLAG_CA = 1u << 16;
[[maybe_unused]] constexpr uint32_t DV_FLAG_CA_SHIFT = 17u;
[[maybe_unused]] constexpr uint32_t DV_FLAG_CA_MASK = 0xffu;
// Warp stage flag (bit 25): bits 17..24 are the CA strength sub-field, so
// bit 25 is the next free flag bit. Mirrored by DV_FLAG_WARP in
// cam-vulkan/src/sys.rs; change both together.
[[maybe_unused]] constexpr uint32_t DV_FLAG_WARP = 1u << 25;
[[maybe_unused]] constexpr uint32_t DV_FLAG_ROTATE_SHIFT = 8u;
[[maybe_unused]] constexpr uint32_t DV_FLAG_ROTATE_MASK = 0x7u;
[[maybe_unused]] constexpr uint32_t DV_FLAG_COLORSPACE_SHIFT = 11u;
[[maybe_unused]] constexpr uint32_t DV_FLAG_COLORSPACE_MASK = 0x7u;

namespace {

thread_local std::string g_last_error;

bool fail(const char* fmt, ...) {
    char buf[512];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    g_last_error = buf;
    return false;
}

#define DV_CHECK(call, what)                                                     \
    do {                                                                         \
        VkResult dv_check_rc = (call);                                           \
        if (dv_check_rc != VK_SUCCESS) {                                         \
            return fail("%s: VkResult=%d", (what), (int)dv_check_rc);            \
        }                                                                        \
    } while (0)

// ── Pipeline cache and create timing ────────────────────────────────────────
//
// `VkPipelineCache` is a device object, but the data it serializes is portable
// between devices that report the same pipeline-cache UUID (same driver and
// GPU). Every direct-Vulkan context in this process targets the same physical
// device, so one process-wide blob serves all of them: loaded from disk once,
// used to seed each context's cache, and replaced by the merged data after
// pipeline creation. The second, third and fourth context of one
// `Preview::new` (and every later launch) then reuse the Adreno shader
// compiler's output instead of recompiling the 55-60 KB SPIR-V modules.

using Clock = std::chrono::steady_clock;

long long ms_since(Clock::time_point start) {
    return static_cast<long long>(
        std::chrono::duration_cast<std::chrono::milliseconds>(Clock::now() - start).count());
}

// A corrupt or foreign-driver file is capped before it is loaded; the driver
// itself validates the header when the cache is created.
constexpr size_t DV_PIPELINE_CACHE_MAX_BYTES = 32u * 1024u * 1024u;

struct PipelineCacheStore {
    std::mutex mutex;
    std::vector<uint8_t> blob;
    bool loaded = false;
};

PipelineCacheStore& pipeline_cache_store() {
    static PipelineCacheStore store;
    return store;
}

void ensure_pipeline_cache_loaded_locked(PipelineCacheStore& store, const char* path) {
    if (store.loaded) {
        return;
    }
    store.loaded = true;
    FILE* file = fopen(path, "rb");
    if (file == nullptr) {
        return;
    }
    uint8_t chunk[4096];
    size_t n = 0;
    while ((n = fread(chunk, 1, sizeof(chunk), file)) > 0 &&
           store.blob.size() < DV_PIPELINE_CACHE_MAX_BYTES) {
        store.blob.insert(store.blob.end(), chunk, chunk + n);
    }
    fclose(file);
}

// Never fails context creation: a missing, corrupt or foreign cache starts
// empty, and a driver that refuses even that leaves the handle null (a valid
// argument to vkCreateComputePipelines).
VkPipelineCache create_pipeline_cache(VkDevice device, const char* path, char* note,
                                      size_t note_len) {
    PipelineCacheStore& store = pipeline_cache_store();
    std::lock_guard<std::mutex> lock(store.mutex);
    ensure_pipeline_cache_loaded_locked(store, path);
    VkPipelineCacheCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_PIPELINE_CACHE_CREATE_INFO;
    info.initialDataSize = store.blob.size();
    info.pInitialData = store.blob.empty() ? nullptr : store.blob.data();
    VkPipelineCache cache = VK_NULL_HANDLE;
    VkResult result = vkCreatePipelineCache(device, &info, nullptr, &cache);
    if (result != VK_SUCCESS && !store.blob.empty()) {
        info.initialDataSize = 0;
        info.pInitialData = nullptr;
        result = vkCreatePipelineCache(device, &info, nullptr, &cache);
        if (result == VK_SUCCESS) {
            snprintf(note, note_len, "rejected(%zuB)", store.blob.size());
            store.blob.clear();
            return cache;
        }
    }
    if (result != VK_SUCCESS) {
        snprintf(note, note_len, "unavailable");
        return VK_NULL_HANDLE;
    }
    if (store.blob.empty()) {
        snprintf(note, note_len, "empty");
    } else {
        snprintf(note, note_len, "loaded(%zuB)", store.blob.size());
    }
    return cache;
}

void save_pipeline_cache(VkDevice device, VkPipelineCache cache, const char* path, char* note,
                         size_t note_len) {
    if (cache == VK_NULL_HANDLE) {
        return;
    }
    size_t size = 0;
    VkResult result = vkGetPipelineCacheData(device, cache, &size, nullptr);
    if (result != VK_SUCCESS || size == 0) {
        return;
    }
    std::vector<uint8_t> data(size);
    for (int attempt = 0; attempt < 4; ++attempt) {
        result = vkGetPipelineCacheData(device, cache, &size, data.data());
        if (result == VK_SUCCESS) {
            break;
        }
        if (result != VK_INCOMPLETE || size <= data.size()) {
            return;
        }
        data.resize(size); // the cache grew between the size query and the read
    }
    if (result != VK_SUCCESS) {
        return;
    }
    data.resize(size);
    {
        PipelineCacheStore& store = pipeline_cache_store();
        std::lock_guard<std::mutex> lock(store.mutex);
        // Concurrent contexts save the same entries: never shrink the blob.
        if (data.size() >= store.blob.size()) {
            store.blob = data;
            store.loaded = true;
        }
    }
    // Atomic replace: a torn file would only be rejected on the next launch.
    std::string tmp = std::string(path) + ".tmp";
    FILE* file = fopen(tmp.c_str(), "wb");
    bool written = false;
    if (file != nullptr) {
        size_t n = fwrite(data.data(), 1, data.size(), file);
        written = fclose(file) == 0 && n == data.size();
    }
    size_t used = strlen(note);
    if (!written || rename(tmp.c_str(), path) != 0) {
        remove(tmp.c_str());
        if (used < note_len) {
            snprintf(note + used, note_len - used, " save-failed");
        }
    } else if (used < note_len) {
        snprintf(note + used, note_len - used, " saved(%zuB)", data.size());
    }
}

// ── AHB entry points resolved at runtime ────────────────────────────────────
//
// The NDK stub this module links against is the API-24 libandroid.so, which
// predates AHardwareBuffer (API 26). A direct call would leave the symbol
// undefined in libcam_vulkan.so with no DT_NEEDED libandroid.so entry (the
// linker drops -landroid under --as-needed because the stub exports nothing
// this module uses), and dlopen then fails with
// `cannot locate symbol "AHardwareBuffer_getNativeHandle"`. Resolve it against
// the device's real libandroid.so at first use instead — the same runtime
// dlopen/dlsym pattern mnn_wrapper.cpp uses for its AHB probes. A device
// without the symbol yields a null pointer, and every caller reports an error
// instead of crashing.
using AhbGetNativeHandleFn = const NativeHandleLite* (*)(const AHardwareBuffer*);

AhbGetNativeHandleFn ahb_get_native_handle() {
    // Function-local static: C++11 guarantees a single thread-safe init.
    static const AhbGetNativeHandleFn fn = [] {
        // libnativewindow.so carries the AHB entry points on some API levels.
        for (const char* name : {"libandroid.so", "libnativewindow.so"}) {
            void* h = dlopen(name, RTLD_NOW | RTLD_LOCAL);
            if (h == nullptr) {
                continue;
            }
            if (void* sym = dlsym(h, "AHardwareBuffer_getNativeHandle")) {
                return reinterpret_cast<AhbGetNativeHandleFn>(sym);
            }
        }
        return static_cast<AhbGetNativeHandleFn>(nullptr);
    }();
    return fn;
}

int ahb_native_fd(void* ahb) {
    auto* handle = static_cast<AHardwareBuffer*>(ahb);
    const AhbGetNativeHandleFn get_native_handle = ahb_get_native_handle();
    const NativeHandleLite* native =
        handle && get_native_handle ? get_native_handle(handle) : nullptr;
    if (!native || native->numFds < 1 || native->data[0] < 0) {
        return -1;
    }
    return native->data[0];
}

// The CPU read lock is only the ladder's last resort, so it follows the same
// runtime resolution as the native-handle entry point (the API-24 stub this
// module links against predates AHardwareBuffer).
struct ARectLite {
    int32_t left;
    int32_t top;
    int32_t right;
    int32_t bottom;
};

using AhbLockFn = int (*)(AHardwareBuffer*, uint64_t, int32_t, const ARectLite*, void**);
using AhbUnlockFn = int (*)(AHardwareBuffer*, int32_t*);

template <typename Fn>
Fn ahb_resolve(const char* symbol) {
    for (const char* name : {"libandroid.so", "libnativewindow.so"}) {
        void* h = dlopen(name, RTLD_NOW | RTLD_LOCAL);
        if (h == nullptr) {
            continue;
        }
        if (void* sym = dlsym(h, symbol)) {
            return reinterpret_cast<Fn>(sym);
        }
    }
    return static_cast<Fn>(nullptr);
}

AhbLockFn ahb_lock_fn() {
    static const AhbLockFn fn = ahb_resolve<AhbLockFn>("AHardwareBuffer_lock");
    return fn;
}

AhbUnlockFn ahb_unlock_fn() {
    static const AhbUnlockFn fn = ahb_resolve<AhbUnlockFn>("AHardwareBuffer_unlock");
    return fn;
}

// CPU_READ_OFTEN; a buffer that was not created with a CPU-read usage refuses
// the lock, which is exactly why this rung is last.
constexpr uint64_t DV_AHB_USAGE_CPU_READ_OFTEN = 0x3ull;

struct AhbLayout {
    uint32_t width = 0;
    uint32_t height = 0;
    uint32_t stride = 0;
    uint32_t format = 0;
};

// `AHardwareBuffer_describe` is API 26+, but this module also compiles against
// lower-API headers, so the RAW16 gralloc layout is read from the native handle.
bool ahb_layout(void* ahb, AhbLayout* out) {
    auto* handle = static_cast<AHardwareBuffer*>(ahb);
    const AhbGetNativeHandleFn get_native_handle = ahb_get_native_handle();
    const NativeHandleLite* native =
        handle && get_native_handle ? get_native_handle(handle) : nullptr;
    if (!native || native->numFds < 1 || native->numInts < 7) {
        return false;
    }
    const int* ints = native->data + native->numFds;
    out->width = (uint32_t)ints[2];
    out->height = (uint32_t)ints[3];
    out->stride = (uint32_t)ints[4];
    out->format = (uint32_t)ints[6];
    return true;
}

struct Buffer {
    VkBuffer buffer = VK_NULL_HANDLE;
    VkDeviceMemory memory = VK_NULL_HANDLE;
    VkDeviceSize logical_size = 0;
    VkDeviceSize alloc_size = 0;
};

struct AhbCacheEntry {
    void* ahb = nullptr;
    Buffer buffer;
};

struct FdCacheEntry {
    void* ahb = nullptr;
    int fd = -1;
    VkExternalMemoryHandleTypeFlagBits handle_type =
        VK_EXTERNAL_MEMORY_HANDLE_TYPE_FLAG_BITS_MAX_ENUM;
    Buffer buffer;
};

struct Image {
    VkImage image = VK_NULL_HANDLE;
    VkImageView view = VK_NULL_HANDLE;
    VkDeviceMemory memory = VK_NULL_HANDLE;
    uint32_t width = 0;
    uint32_t height = 0;
};

struct AhbImageCacheEntry {
    void* ahb = nullptr;
    Image image;
};

// A camera AHB imported as a sampled image, plus the sampler (and, for
// implementation-defined external formats, the YCbCr conversion) the shader
// reads it through. `scale` maps the normalised sampled channel back to the
// raw 16-bit counts the ISP math works in.
struct AhbInputImage {
    void* ahb = nullptr;
    Image image;
    VkSampler sampler = VK_NULL_HANDLE;
    VkSamplerYcbcrConversion conversion = VK_NULL_HANDLE;
    float scale = 1.0f;
};

// A direct AHB image import the driver refused, remembered so it is not
// retried every frame. The camera feeds a ring of buffers whose allocation
// (and therefore format) is fixed per pointer, so (pointer, extent) is the
// key: the same key means the same buffer and format, and a different buffer
// or geometry misses the cache. An AHB's format cannot change after
// allocation, so a format change always arrives as a new pointer.
struct DirectImportFailure {
    void* ahb = nullptr;
    uint32_t width = 0;
    uint32_t height = 0;
    std::string error;
};

struct Context {
    VkInstance instance = VK_NULL_HANDLE;
    VkPhysicalDevice physical = VK_NULL_HANDLE;
    VkDevice device = VK_NULL_HANDLE;
    VkQueue queue = VK_NULL_HANDLE;
    uint32_t queue_family = 0;
    bool ahb_supported = false;
    bool fd_supported = false;
    bool dma_buf_supported = false;
    // dma_buf component breakdown for `dv_profile_summary`: which piece of
    // the capability chain is missing when the combined flag is off.
    bool dma_ext = false;
    bool dma_fd_props = false;
    bool dma_req2 = false;
    // Active-config log data: Vulkan driver name, why AHB import is on/off
    // after the guarded probe, and the cached one-line summary.
    char driver[64] = {};
    char ahb_reason[32] = {};
    char profile[328] = {};
    // Per-context timing of `dv_context_create` sub-steps (instance, device,
    // each pipeline compile) for `dv_context_timings`. The pipeline cache is
    // device-local, but its serialized data is shared process-wide (see the
    // cache store below), so each context owns one seeded handle.
    char timings[320] = {};
    char cache_note[64] = {};
    VkPipelineCache pipeline_cache = VK_NULL_HANDLE;
    VkExternalMemoryHandleTypeFlagBits fd_handle_type =
        VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT_KHR;

    VkCommandPool command_pool = VK_NULL_HANDLE;
    VkCommandBuffer command_buffer = VK_NULL_HANDLE;
    VkFence fence = VK_NULL_HANDLE;
    VkDescriptorPool descriptor_pool = VK_NULL_HANDLE;
    VkDescriptorSet descriptor_set = VK_NULL_HANDLE;
    VkDescriptorSetLayout descriptor_layout = VK_NULL_HANDLE;
    VkPipelineLayout pipeline_layout = VK_NULL_HANDLE;
    VkPipeline pipeline = VK_NULL_HANDLE;
    VkPipelineLayout strided_pipeline_layout = VK_NULL_HANDLE;
    VkPipeline strided_pipeline = VK_NULL_HANDLE;

    VkDescriptorPool image_descriptor_pool = VK_NULL_HANDLE;
    VkDescriptorSet image_descriptor_set = VK_NULL_HANDLE;
    VkDescriptorSetLayout image_descriptor_layout = VK_NULL_HANDLE;
    VkPipelineLayout image_pipeline_layout = VK_NULL_HANDLE;
    VkPipeline image_pipeline = VK_NULL_HANDLE;

    // Image-input ISP: the camera AHB is imported as a sampled VkImage, so
    // the AHB path never binds it as a VkBuffer. The statistics pass reads the
    // same image through its own descriptor set.
    VkDescriptorPool isp_in_descriptor_pool = VK_NULL_HANDLE;
    VkDescriptorSet isp_in_descriptor_set = VK_NULL_HANDLE;
    VkDescriptorSetLayout isp_in_descriptor_layout = VK_NULL_HANDLE;
    VkPipelineLayout isp_in_pipeline_layout = VK_NULL_HANDLE;
    VkPipeline isp_in_pipeline = VK_NULL_HANDLE;
    VkDescriptorPool stats_in_descriptor_pool = VK_NULL_HANDLE;
    VkDescriptorSet stats_in_descriptor_set = VK_NULL_HANDLE;
    VkDescriptorSetLayout stats_in_descriptor_layout = VK_NULL_HANDLE;
    VkPipelineLayout stats_in_pipeline_layout = VK_NULL_HANDLE;
    VkPipeline stats_in_pipeline = VK_NULL_HANDLE;

    // Statistics pass: reads the same camera input buffer and accumulates into
    // a host-visible buffer that is folded after the fence wait.
    VkDescriptorPool stats_descriptor_pool = VK_NULL_HANDLE;
    VkDescriptorSet stats_descriptor_set = VK_NULL_HANDLE;
    VkDescriptorSetLayout stats_descriptor_layout = VK_NULL_HANDLE;
    VkPipelineLayout stats_pipeline_layout = VK_NULL_HANDLE;
    VkPipeline stats_pipeline = VK_NULL_HANDLE;
    VkBuffer stats_buffer = VK_NULL_HANDLE;
    VkDeviceMemory stats_memory = VK_NULL_HANDLE;
    void* stats_map = nullptr;

    // Warp grid: a persistent host-visible staging buffer allocated once per
    // context and reused (memcpy) every ISP dispatch. Every ISP shader reads it
    // through binding 2 of its descriptor set. Layout: u32 grid_w, u32 grid_h,
    // then grid_h * grid_w * 2 f32 (u, v) pairs in [-1, 1] over the input
    // geometry. Host-coherent: no flush needed, and every submit waits on its
    // fence so the new grid is visible to the next dispatch.
    VkBuffer grid_buffer = VK_NULL_HANDLE;
    VkDeviceMemory grid_memory = VK_NULL_HANDLE;
    void* grid_map = nullptr;
    VkDeviceSize grid_size = 0;

    VkBuffer bound_input = VK_NULL_HANDLE;
    VkBuffer bound_output = VK_NULL_HANDLE;
    VkBuffer bound_image_input = VK_NULL_HANDLE;
    VkBuffer bound_stats_input = VK_NULL_HANDLE;
    VkImage bound_image = VK_NULL_HANDLE;
    std::vector<AhbCacheEntry> ahb_cache;
    std::vector<FdCacheEntry> fd_cache;
    std::vector<AhbImageCacheEntry> image_cache;
    std::vector<AhbInputImage> input_image_cache;
    // Direct AHB image imports the driver already refused (negative cache),
    // so a permanently unsupported buffer costs one failed import, not one
    // per frame. Bounded: the camera's AHB ring is small.
    std::vector<DirectImportFailure> direct_failures;

    // Input regulation ladder: when the camera AHB cannot be imported as a
    // sampled image (device 2026-12-22: format=0 on Adreno), the AHB is
    // imported as a VkBuffer and a GPU pass writes this engine-owned image,
    // which the ISP then samples like any other input view. The camera AHB is
    // a ring of buffers whose contents change every frame, so the pack pass
    // reruns per frame; only the buffer import and this target are reused.
    Image regulated_image;
    VkFormat regulated_format = VK_FORMAT_UNDEFINED;
    VkSampler regulated_sampler = VK_NULL_HANDLE;
    AhbInputImage regulated_input;
    // 0 = no rung chosen yet; 2 = compute repack (Burn's GPU de-interleave
    // method), 3 = transfer pack into a compatible image (present-layer
    // treatment), 4 = CPU copy (last resort). One line is logged per rung.
    uint32_t regulated_rung = 0;
    bool regulated_logged[5] = {};
    bool regulated_fail_logged[5] = {};
    // Fused ISP dispatches, for the throttled submit+fence timing line.
    uint64_t isp_dispatches = 0;
    // Rung 2: compute repack from the imported AHB buffer into R32F.
    VkDescriptorPool repack_pool = VK_NULL_HANDLE;
    VkDescriptorSet repack_set = VK_NULL_HANDLE;
    VkDescriptorSetLayout repack_layout = VK_NULL_HANDLE;
    VkPipelineLayout repack_pipeline_layout = VK_NULL_HANDLE;
    VkPipeline repack_pipeline = VK_NULL_HANDLE;
    // Rung 4: host-visible staging for the CPU copy.
    Buffer cpu_staging;
    void* cpu_staging_map = nullptr;

    PFN_vkGetAndroidHardwareBufferPropertiesANDROID get_ahb_properties = nullptr;
    PFN_vkGetMemoryFdPropertiesKHR get_fd_properties = nullptr;
    PFN_vkGetBufferMemoryRequirements2KHR get_buffer_requirements2 = nullptr;
    PFN_vkGetImageMemoryRequirements2KHR get_image_memory_requirements2 = nullptr;
    PFN_vkBindImageMemory2KHR bind_image_memory2 = nullptr;
    PFN_vkCreateSamplerYcbcrConversion create_ycbcr_conversion = nullptr;
    PFN_vkDestroySamplerYcbcrConversion destroy_ycbcr_conversion = nullptr;
};

const char* required_device_extensions[] = {
    VK_KHR_EXTERNAL_MEMORY_EXTENSION_NAME,
    VK_KHR_GET_MEMORY_REQUIREMENTS_2_EXTENSION_NAME,
    VK_KHR_DEDICATED_ALLOCATION_EXTENSION_NAME,
    VK_KHR_BIND_MEMORY_2_EXTENSION_NAME,
};

bool has_device_extension(VkPhysicalDevice physical, const char* name) {
    uint32_t count = 0;
    vkEnumerateDeviceExtensionProperties(physical, nullptr, &count, nullptr);
    std::vector<VkExtensionProperties> props(count);
    vkEnumerateDeviceExtensionProperties(physical, nullptr, &count, props.data());
    return std::any_of(props.begin(), props.end(), [name](const VkExtensionProperties& p) {
        return std::strcmp(p.extensionName, name) == 0;
    });
}

uint32_t compute_queue_family(VkPhysicalDevice physical) {
    uint32_t count = 0;
    vkGetPhysicalDeviceQueueFamilyProperties(physical, &count, nullptr);
    std::vector<VkQueueFamilyProperties> families(count);
    vkGetPhysicalDeviceQueueFamilyProperties(physical, &count, families.data());
    for (uint32_t i = 0; i < count; ++i) {
        if ((families[i].queueFlags & VK_QUEUE_COMPUTE_BIT) != 0) {
            return i;
        }
    }
    return UINT32_MAX;
}

uint32_t device_score(VkPhysicalDevice physical) {
    VkPhysicalDeviceProperties props{};
    vkGetPhysicalDeviceProperties(physical, &props);
    if (compute_queue_family(physical) == UINT32_MAX) {
        return 0;
    }
    for (const char* name : required_device_extensions) {
        if (!has_device_extension(physical, name)) {
            return 0;
        }
    }
    if (!has_device_extension(physical,
                              VK_ANDROID_EXTERNAL_MEMORY_ANDROID_HARDWARE_BUFFER_EXTENSION_NAME) &&
        !has_device_extension(physical, VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME)) {
        return 0;
    }
    switch (props.deviceType) {
        case VK_PHYSICAL_DEVICE_TYPE_DISCRETE_GPU:
            return 3;
        case VK_PHYSICAL_DEVICE_TYPE_INTEGRATED_GPU:
            return 2;
        case VK_PHYSICAL_DEVICE_TYPE_CPU:
            return 1;
        default:
            return 2;
    }
}

void destroy_buffer(Context* ctx, Buffer* buf) {
    if (!ctx || !ctx->device || !buf) {
        return;
    }
    if (buf->buffer != VK_NULL_HANDLE) {
        vkDestroyBuffer(ctx->device, buf->buffer, nullptr);
        buf->buffer = VK_NULL_HANDLE;
    }
    if (buf->memory != VK_NULL_HANDLE) {
        vkFreeMemory(ctx->device, buf->memory, nullptr);
        buf->memory = VK_NULL_HANDLE;
    }
    buf->logical_size = 0;
    buf->alloc_size = 0;
}

// Vulkan memory property flag names, for the AHB import log.
std::string memory_flags_name(VkMemoryPropertyFlags flags) {
    static const struct {
        VkMemoryPropertyFlags bit;
        const char* name;
    } names[] = {
        {VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT, "DEVICE_LOCAL"},
        {VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT, "HOST_VISIBLE"},
        {VK_MEMORY_PROPERTY_HOST_COHERENT_BIT, "HOST_COHERENT"},
        {VK_MEMORY_PROPERTY_HOST_CACHED_BIT, "HOST_CACHED"},
        {VK_MEMORY_PROPERTY_LAZILY_ALLOCATED_BIT, "LAZILY_ALLOCATED"},
        {VK_MEMORY_PROPERTY_PROTECTED_BIT, "PROTECTED"},
    };
    std::string out;
    for (const auto& entry : names) {
        if ((flags & entry.bit) == 0) {
            continue;
        }
        if (!out.empty()) {
            out += '|';
        }
        out += entry.name;
    }
    return out.empty() ? "0" : out;
}

// Order in which compatible memory types are tried for an AHB import; lower
// is tried first.
//
// Mirrors anw/src/wgpu_ahb.rs: it prefers a DEVICE_LOCAL type and otherwise
// takes the first compatible one. On top of that preference:
//   * HOST_VISIBLE types come before plain DEVICE_LOCAL ones. An
//     AHardwareBuffer is host-accessible memory; on Adreno type 4 is
//     DEVICE_LOCAL|HOST_VISIBLE|HOST_COHERENT while type 3 is DEVICE_LOCAL
//     only, and wgpu's scan lands on the later, host-visible type.
//   * LAZILY_ALLOCATED is tried last: it can only back a transient
//     attachment, never a bound buffer. It still gets an attempt when it is
//     the only compatible type so the device log shows the driver's answer.
//   * PROTECTED is tried last too: this device never enables protectedMemory.
int ahb_memory_type_rank(VkMemoryPropertyFlags flags) {
    if ((flags & VK_MEMORY_PROPERTY_LAZILY_ALLOCATED_BIT) != 0) {
        return 6;
    }
    if ((flags & VK_MEMORY_PROPERTY_PROTECTED_BIT) != 0) {
        return 7;
    }
    const bool device_local = (flags & VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT) != 0;
    const bool host_visible = (flags & VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT) != 0;
    const bool host_coherent = (flags & VK_MEMORY_PROPERTY_HOST_COHERENT_BIT) != 0;
    if (device_local && host_visible && host_coherent) {
        return 0;
    }
    if (device_local && host_visible) {
        return 1;
    }
    if (device_local) {
        return 2;
    }
    if (host_visible && host_coherent) {
        return 3;
    }
    if (host_visible) {
        return 4;
    }
    return 5;
}

bool create_ahb_buffer(Context* ctx, void* ahb, VkDeviceSize logical_size, Buffer* out) {
    if (!ctx->ahb_supported) {
        return fail("AHB import is off: %s",
                    ctx->ahb_reason[0] ? ctx->ahb_reason : "driver probe did not run");
    }
    if (!ahb || logical_size == 0) {
        return fail("invalid AHardwareBuffer or zero size");
    }

    VkAndroidHardwareBufferPropertiesANDROID props{};
    props.sType = VK_STRUCTURE_TYPE_ANDROID_HARDWARE_BUFFER_PROPERTIES_ANDROID;
    DV_CHECK(ctx->get_ahb_properties(ctx->device, static_cast<struct AHardwareBuffer*>(ahb), &props),
             "vkGetAndroidHardwareBufferPropertiesANDROID");

    VkExternalMemoryBufferCreateInfo external{};
    external.sType = VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_BUFFER_CREATE_INFO;
    external.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_ANDROID_HARDWARE_BUFFER_BIT_ANDROID;

    VkBufferCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
    info.pNext = &external;
    info.size = logical_size;
    info.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_DST_BIT |
                 VK_BUFFER_USAGE_TRANSFER_SRC_BIT;
    info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    DV_CHECK(vkCreateBuffer(ctx->device, &info, nullptr, &out->buffer), "vkCreateBuffer(AHB)");

    VkMemoryRequirements req{};
    vkGetBufferMemoryRequirements(ctx->device, out->buffer, &req);

    VkPhysicalDeviceMemoryProperties mem_props{};
    vkGetPhysicalDeviceMemoryProperties(ctx->physical, &mem_props);

    VkImportAndroidHardwareBufferInfoANDROID import{};
    import.sType = VK_STRUCTURE_TYPE_IMPORT_ANDROID_HARDWARE_BUFFER_INFO_ANDROID;
    import.buffer = static_cast<struct AHardwareBuffer*>(ahb);

    VkMemoryDedicatedAllocateInfo dedicated{};
    dedicated.sType = VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO;
    dedicated.pNext = &import;
    dedicated.buffer = out->buffer;

    uint32_t candidates = req.memoryTypeBits & props.memoryTypeBits;
    // Allocation sizes, in the order they are tried:
    //   1. the buffer's own memory requirement - the size the Burn engine's
    //      camera-input AHB import (anw/src/wgpu_ahb.rs) uses successfully on
    //      this driver even when the AHB allocation is larger;
    //   2. max(requirement, AHB allocationSize) - the size the Vulkan spec's
    //      AHB-import rule asks for, kept as the second attempt so existing
    //      importers that rely on it (the output AHB) keep their behaviour.
    const VkDeviceSize sizes[] = {
        req.size,
        std::max<VkDeviceSize>(req.size, props.allocationSize),
    };
    // Compatible memory types, best guess first (see ahb_memory_type_rank):
    // stable insertion sort by rank, index order within a rank.
    uint32_t type_order[32];
    uint32_t type_rank[32];
    uint32_t type_count = 0;
    for (uint32_t i = 0; i < mem_props.memoryTypeCount && i < 32; ++i) {
        if ((candidates & (1u << i)) == 0) {
            continue;
        }
        const uint32_t rank = (uint32_t)ahb_memory_type_rank(mem_props.memoryTypes[i].propertyFlags);
        uint32_t at = type_count;
        while (at > 0 && type_rank[at - 1] > rank) {
            type_rank[at] = type_rank[at - 1];
            type_order[at] = type_order[at - 1];
            --at;
        }
        type_rank[at] = rank;
        type_order[at] = i;
        ++type_count;
    }
    // The candidate table in the failure line, so one device log shows which
    // types the AHB accepts and what they are.
    std::string type_table;
    for (uint32_t t = 0; t < type_count; ++t) {
        const uint32_t i = type_order[t];
        const VkMemoryPropertyFlags flags = mem_props.memoryTypes[i].propertyFlags;
        if (!type_table.empty()) {
            type_table += ' ';
        }
        type_table += std::to_string(i) + ":" + memory_flags_name(flags);
    }
    bool allocated = false;
    VkResult last_result = VK_ERROR_INITIALIZATION_FAILED;
    VkDeviceSize used_size = 0;
    uint32_t used_type = 0;
    for (VkDeviceSize allocation_size : sizes) {
        for (uint32_t t = 0; t < type_count && !allocated; ++t) {
            VkDeviceMemory memory = VK_NULL_HANDLE;
            VkMemoryAllocateInfo alloc{};
            alloc.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
            alloc.pNext = &dedicated;
            alloc.allocationSize = allocation_size;
            alloc.memoryTypeIndex = type_order[t];
            last_result = vkAllocateMemory(ctx->device, &alloc, nullptr, &memory);
            if (last_result == VK_SUCCESS) {
                out->memory = memory;
                used_size = allocation_size;
                used_type = type_order[t];
                allocated = true;
            }
        }
        if (allocated) {
            break;
        }
    }
    if (!allocated) {
        vkDestroyBuffer(ctx->device, out->buffer, nullptr);
        out->buffer = VK_NULL_HANDLE;
        return fail("AHB import failed: req=%llu ahb=%llu types=0x%x [%s] last=%d",
                    (unsigned long long)req.size, (unsigned long long)props.allocationSize,
                    (unsigned)candidates, type_table.c_str(), (int)last_result);
    }
    const VkMemoryPropertyFlags used_flags = mem_props.memoryTypes[used_type].propertyFlags;
    const std::string used_flags_name = memory_flags_name(used_flags);
    dv_log(DV_LOG_INFO,
           "direct_vulkan: AHB imported as buffer size=%llu type=%u flags=0x%x (%s) "
           "(req=%llu ahb=%llu)",
           (unsigned long long)used_size, (unsigned)used_type, (unsigned)used_flags,
           used_flags_name.c_str(), (unsigned long long)req.size,
           (unsigned long long)props.allocationSize);

    DV_CHECK(vkBindBufferMemory(ctx->device, out->buffer, out->memory, 0),
             "vkBindBufferMemory(AHB)");
    out->logical_size = logical_size;
    out->alloc_size = used_size;
    return true;
}

Buffer* get_ahb_buffer(Context* ctx, void* ahb, VkDeviceSize logical_size) {
    for (auto& entry : ctx->ahb_cache) {
        if (entry.ahb == ahb && entry.buffer.alloc_size >= logical_size) {
            entry.buffer.logical_size = logical_size;
            return &entry.buffer;
        }
    }
    Buffer fresh;
    if (!create_ahb_buffer(ctx, ahb, logical_size, &fresh)) {
        return nullptr;
    }
    for (auto& entry : ctx->ahb_cache) {
        if (entry.ahb == ahb) {
            destroy_buffer(ctx, &entry.buffer);
            entry.buffer = fresh;
            return &entry.buffer;
        }
    }
    ctx->ahb_cache.push_back(AhbCacheEntry{ahb, fresh});
    return &ctx->ahb_cache.back().buffer;
}

bool create_fd_buffer(Context* ctx, void* ahb, VkDeviceSize logical_size,
                      VkExternalMemoryHandleTypeFlagBits handle_type, Buffer* out) {
    if (!ctx->fd_supported || !ctx->get_fd_properties || !ctx->get_buffer_requirements2) {
        return fail("fd external-memory Vulkan extensions unavailable");
    }
    const int ahb_fd = ahb_native_fd(ahb);
    if (ahb_fd < 0 || logical_size == 0) {
        return fail("invalid AHardwareBuffer fd or zero size");
    }

    VkMemoryFdPropertiesKHR fd_props{};
    fd_props.sType = VK_STRUCTURE_TYPE_MEMORY_FD_PROPERTIES_KHR;
    VkResult rc = ctx->get_fd_properties(ctx->device, handle_type, ahb_fd, &fd_props);
    if (rc != VK_SUCCESS || fd_props.memoryTypeBits == 0) {
        return fail("vkGetMemoryFdPropertiesKHR failed: handle=%u rc=%d mask=0x%x",
                    (unsigned)handle_type, (int)rc, (unsigned)fd_props.memoryTypeBits);
    }

    VkExternalMemoryBufferCreateInfo external{};
    external.sType = VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_BUFFER_CREATE_INFO;
    external.handleTypes = handle_type;
    VkBufferCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
    info.pNext = &external;
    info.size = logical_size;
    info.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT |
                 VK_BUFFER_USAGE_TRANSFER_DST_BIT;
    info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    DV_CHECK(vkCreateBuffer(ctx->device, &info, nullptr, &out->buffer), "vkCreateBuffer(fd)");

    VkBufferMemoryRequirementsInfo2 req_info{};
    req_info.sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_REQUIREMENTS_INFO_2;
    req_info.buffer = out->buffer;
    VkMemoryRequirements2 req{};
    req.sType = VK_STRUCTURE_TYPE_MEMORY_REQUIREMENTS_2;
    ctx->get_buffer_requirements2(ctx->device, &req_info, &req);

    uint32_t candidates = fd_props.memoryTypeBits & req.memoryRequirements.memoryTypeBits;
    int import_fd = dup(ahb_fd);
    if (import_fd < 0 || candidates == 0) {
        if (import_fd >= 0) {
            close(import_fd);
        }
        vkDestroyBuffer(ctx->device, out->buffer, nullptr);
        out->buffer = VK_NULL_HANDLE;
        return fail("fd import unavailable: fd=%d mask=0x%x", import_fd, candidates);
    }

    VkImportMemoryFdInfoKHR import{};
    import.sType = VK_STRUCTURE_TYPE_IMPORT_MEMORY_FD_INFO_KHR;
    import.handleType = handle_type;
    import.fd = import_fd;
    VkMemoryDedicatedAllocateInfo dedicated{};
    dedicated.sType = VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO;
    dedicated.pNext = &import;
    dedicated.buffer = out->buffer;
    VkDeviceSize allocation_size = std::max<VkDeviceSize>(req.memoryRequirements.size, logical_size);
    bool allocated = false;
    for (uint32_t i = 0; i < 32 && !allocated; ++i) {
        if ((candidates & (1u << i)) == 0) {
            continue;
        }
        VkMemoryAllocateInfo alloc{};
        alloc.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        alloc.pNext = &dedicated;
        alloc.allocationSize = allocation_size;
        alloc.memoryTypeIndex = i;
        allocated = vkAllocateMemory(ctx->device, &alloc, nullptr, &out->memory) == VK_SUCCESS;
    }
    if (allocated) {
        import_fd = -1; // ownership moved to Vulkan
    } else if (import_fd >= 0) {
        close(import_fd);
    }
    if (!allocated) {
        vkDestroyBuffer(ctx->device, out->buffer, nullptr);
        out->buffer = VK_NULL_HANDLE;
        return fail("fd import failed: handle=%u size=%llu types=0x%x", (unsigned)handle_type,
                    (unsigned long long)allocation_size, candidates);
    }

    DV_CHECK(vkBindBufferMemory(ctx->device, out->buffer, out->memory, 0),
             "vkBindBufferMemory(fd)");
    out->logical_size = logical_size;
    out->alloc_size = allocation_size;
    return true;
}

Buffer* get_fd_buffer(Context* ctx, void* ahb, VkDeviceSize logical_size) {
    const int ahb_fd = ahb_native_fd(ahb);
    const VkExternalMemoryHandleTypeFlagBits handle_type = ctx->fd_handle_type;
    if (ahb_fd < 0) {
        return nullptr;
    }
    for (auto& entry : ctx->fd_cache) {
        if (entry.ahb == ahb && entry.fd == ahb_fd && entry.handle_type == handle_type &&
            entry.buffer.alloc_size >= logical_size) {
            entry.buffer.logical_size = logical_size;
            return &entry.buffer;
        }
    }
    Buffer fresh;
    if (!create_fd_buffer(ctx, ahb, logical_size, handle_type, &fresh)) {
        return nullptr;
    }
    for (auto& entry : ctx->fd_cache) {
        if (entry.ahb == ahb) {
            destroy_buffer(ctx, &entry.buffer);
            entry.buffer = fresh;
            entry.fd = ahb_fd;
            entry.handle_type = handle_type;
            return &entry.buffer;
        }
    }
    ctx->fd_cache.push_back(FdCacheEntry{ahb, ahb_fd, handle_type, fresh});
    return &ctx->fd_cache.back().buffer;
}

void destroy_image(Context* ctx, Image* image) {
    if (image->view != VK_NULL_HANDLE) {
        vkDestroyImageView(ctx->device, image->view, nullptr);
        image->view = VK_NULL_HANDLE;
    }
    if (image->memory != VK_NULL_HANDLE) {
        vkFreeMemory(ctx->device, image->memory, nullptr);
        image->memory = VK_NULL_HANDLE;
    }
    if (image->image != VK_NULL_HANDLE) {
        vkDestroyImage(ctx->device, image->image, nullptr);
        image->image = VK_NULL_HANDLE;
    }
    image->width = 0;
    image->height = 0;
}

bool create_ahb_image(Context* ctx, void* ahb, uint32_t width, uint32_t height, Image* out) {
    if (!ctx->ahb_supported || !ctx->get_ahb_properties || !ahb || width == 0 || height == 0) {
        return fail("AHB image import is off on this driver; use the dma_buf buffer path");
    }
    // The VkImage is created at the requested extent over the AHB. A linear
    // image wider or taller than the allocation would run past the buffer's
    // rows (the 07:18 device run presented an upper-left crop when the image
    // geometry and the rows disagreed), so the display write must fit inside
    // the allocation. It need not fill it: gralloc row-aligns the allocation
    // (a 970-wide R8G8B8A8 slot is allocated 1280 pixels per row on the
    // Adreno 642L), and Vulkan explicitly allows an imported image to be
    // narrower than the AHB. The layout ints are read from the native handle
    // (AHardwareBuffer_describe is API 26+); an unreadable handle keeps the
    // previous behaviour.
    AhbLayout allocation{};
    if (ahb_layout(ahb, &allocation) && allocation.width != 0 && allocation.height != 0 &&
        (width > allocation.width || height > allocation.height)) {
        return fail("output AHB is %ux%u but the display writes %ux%u", allocation.width,
                    allocation.height, width, height);
    }

    VkAndroidHardwareBufferFormatPropertiesANDROID format{};
    format.sType = VK_STRUCTURE_TYPE_ANDROID_HARDWARE_BUFFER_FORMAT_PROPERTIES_ANDROID;
    VkAndroidHardwareBufferPropertiesANDROID props{};
    props.sType = VK_STRUCTURE_TYPE_ANDROID_HARDWARE_BUFFER_PROPERTIES_ANDROID;
    props.pNext = &format;
    DV_CHECK(ctx->get_ahb_properties(ctx->device, static_cast<struct AHardwareBuffer*>(ahb), &props),
             "vkGetAndroidHardwareBufferPropertiesANDROID(image)");

    VkExternalMemoryImageCreateInfo external{};
    external.sType = VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_IMAGE_CREATE_INFO;
    external.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_ANDROID_HARDWARE_BUFFER_BIT_ANDROID;
    VkImageCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    info.pNext = &external;
    info.imageType = VK_IMAGE_TYPE_2D;
    info.format = format.format;
    info.extent.width = width;
    info.extent.height = height;
    info.extent.depth = 1;
    info.mipLevels = 1;
    info.arrayLayers = 1;
    info.samples = VK_SAMPLE_COUNT_1_BIT;
    info.tiling = VK_IMAGE_TILING_LINEAR;
    info.usage = VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    info.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    DV_CHECK(vkCreateImage(ctx->device, &info, nullptr, &out->image), "vkCreateImage(AHB)");

    VkImageMemoryRequirementsInfo2 requirements_info{};
    requirements_info.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_REQUIREMENTS_INFO_2;
    requirements_info.image = out->image;
    VkMemoryRequirements2 requirements{};
    requirements.sType = VK_STRUCTURE_TYPE_MEMORY_REQUIREMENTS_2;
    ctx->get_image_memory_requirements2(ctx->device, &requirements_info, &requirements);

    VkImportAndroidHardwareBufferInfoANDROID import{};
    import.sType = VK_STRUCTURE_TYPE_IMPORT_ANDROID_HARDWARE_BUFFER_INFO_ANDROID;
    import.buffer = static_cast<struct AHardwareBuffer*>(ahb);
    VkMemoryDedicatedAllocateInfo dedicated{};
    dedicated.sType = VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO;
    dedicated.pNext = &import;
    dedicated.image = out->image;
    VkMemoryAllocateInfo alloc_info{};
    alloc_info.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    alloc_info.pNext = &dedicated;
    alloc_info.allocationSize = props.allocationSize;

    uint32_t mask = props.memoryTypeBits & requirements.memoryRequirements.memoryTypeBits;
    bool allocated = false;
    for (uint32_t i = 0; i < 32; ++i) {
        if ((mask & (1u << i)) == 0) {
            continue;
        }
        alloc_info.memoryTypeIndex = i;
        if (vkAllocateMemory(ctx->device, &alloc_info, nullptr, &out->memory) == VK_SUCCESS) {
            allocated = true;
            break;
        }
    }
    if (!allocated) {
        vkDestroyImage(ctx->device, out->image, nullptr);
        out->image = VK_NULL_HANDLE;
        return fail("AHB image import failed: types=0x%x mask=0x%x", (unsigned)props.memoryTypeBits,
                    (unsigned)mask);
    }
    VkBindImageMemoryInfo bind{};
    bind.sType = VK_STRUCTURE_TYPE_BIND_IMAGE_MEMORY_INFO;
    bind.image = out->image;
    bind.memory = out->memory;
    bind.memoryOffset = 0;
    DV_CHECK(ctx->bind_image_memory2(ctx->device, 1, &bind), "vkBindImageMemory2(AHB)");

    VkImageViewCreateInfo view_info{};
    view_info.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    view_info.image = out->image;
    view_info.viewType = VK_IMAGE_VIEW_TYPE_2D;
    view_info.format = format.format;
    view_info.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    view_info.subresourceRange.baseMipLevel = 0;
    view_info.subresourceRange.levelCount = 1;
    view_info.subresourceRange.baseArrayLayer = 0;
    view_info.subresourceRange.layerCount = 1;
    DV_CHECK(vkCreateImageView(ctx->device, &view_info, nullptr, &out->view),
             "vkCreateImageView(AHB)");

    DV_CHECK(vkResetCommandBuffer(ctx->command_buffer, 0), "vkResetCommandBuffer(image init)");
    VkCommandBufferBeginInfo begin{};
    begin.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    DV_CHECK(vkBeginCommandBuffer(ctx->command_buffer, &begin), "vkBeginCommandBuffer(image init)");
    VkImageMemoryBarrier barrier{};
    barrier.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
    barrier.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    barrier.newLayout = VK_IMAGE_LAYOUT_GENERAL;
    barrier.srcAccessMask = 0;
    barrier.dstAccessMask = VK_ACCESS_SHADER_WRITE_BIT;
    barrier.image = out->image;
    barrier.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    barrier.subresourceRange.baseMipLevel = 0;
    barrier.subresourceRange.levelCount = 1;
    barrier.subresourceRange.baseArrayLayer = 0;
    barrier.subresourceRange.layerCount = 1;
    vkCmdPipelineBarrier(ctx->command_buffer, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                         VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, 0, 0, nullptr, 0, nullptr, 1,
                         &barrier);
    DV_CHECK(vkEndCommandBuffer(ctx->command_buffer), "vkEndCommandBuffer(image init)");
    DV_CHECK(vkResetFences(ctx->device, 1, &ctx->fence), "vkResetFences(image init)");
    VkSubmitInfo submit_info{};
    submit_info.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    submit_info.commandBufferCount = 1;
    submit_info.pCommandBuffers = &ctx->command_buffer;
    DV_CHECK(vkQueueSubmit(ctx->queue, 1, &submit_info, ctx->fence), "vkQueueSubmit(image init)");
    DV_CHECK(vkWaitForFences(ctx->device, 1, &ctx->fence, VK_TRUE, UINT64_MAX),
             "vkWaitForFences(image init)");

    out->width = width;
    out->height = height;
    return true;
}

Image* get_ahb_image(Context* ctx, void* ahb, uint32_t width, uint32_t height) {
    for (auto& entry : ctx->image_cache) {
        if (entry.ahb == ahb && entry.image.width == width && entry.image.height == height) {
            return &entry.image;
        }
    }
    Image fresh;
    if (!create_ahb_image(ctx, ahb, width, height, &fresh)) {
        return nullptr;
    }
    for (auto& entry : ctx->image_cache) {
        if (entry.ahb == ahb) {
            destroy_image(ctx, &entry.image);
            entry.image = fresh;
            return &entry.image;
        }
    }
    ctx->image_cache.push_back(AhbImageCacheEntry{ahb, fresh});
    return &ctx->image_cache.back().image;
}

// The camera AHB is imported as a VkImage and read through a sampler by the
// fused ISP and statistics shaders. Importing it as a VkBuffer is what fails
// on this driver (`vkAllocateMemory` for every candidate memory type), while
// the AHB image import is the path the display slot already uses.
//
// The view format is whatever the driver reports for the AHB. When it reports
// neither a VkFormat nor an implementation-defined external format, the
// explicit 16-bit normalised formats are probed by actually importing them
// (the same experiment as dv_probe_raw16_image_ahb) instead of guessing: only
// a format that can be imported is used, and nothing is assumed otherwise.

// How a normalised sampled channel maps back to raw sensor counts.
bool input_scale(VkFormat format, float* scale) {
    switch (format) {
        case VK_FORMAT_R16_UNORM:
            *scale = 65535.0f;
            return true;
        case VK_FORMAT_R16_SFLOAT:
            *scale = 1.0f;
            return true;
        default:
            return false;
    }
}

// Import `ahb` into a sampled image of `format` (or `external_format` when
// non-zero) and create its view. Leaves the image unbound to a layout.
bool import_sampled_image(Context* ctx, void* ahb, uint32_t width, uint32_t height,
                          VkFormat format, uint64_t external_format, Image* out) {
    VkExternalFormatANDROID external_format_info{};
    external_format_info.sType = VK_STRUCTURE_TYPE_EXTERNAL_FORMAT_ANDROID;
    external_format_info.externalFormat = external_format;
    VkExternalMemoryImageCreateInfo external{};
    external.sType = VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_IMAGE_CREATE_INFO;
    external.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_ANDROID_HARDWARE_BUFFER_BIT_ANDROID;
    external.pNext = external_format != 0 ? &external_format_info : nullptr;

    VkImageCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    info.pNext = &external;
    info.imageType = VK_IMAGE_TYPE_2D;
    info.format = external_format != 0 ? VK_FORMAT_UNDEFINED : format;
    info.extent.width = width;
    info.extent.height = height;
    info.extent.depth = 1;
    info.mipLevels = 1;
    info.arrayLayers = 1;
    info.samples = VK_SAMPLE_COUNT_1_BIT;
    // An external format can only live on an optimal-tiled image; an explicit
    // format mirrors the display import, which is linear on this driver.
    info.tiling = external_format != 0 ? VK_IMAGE_TILING_OPTIMAL : VK_IMAGE_TILING_LINEAR;
    info.usage = VK_IMAGE_USAGE_SAMPLED_BIT;
    info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    info.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    if (vkCreateImage(ctx->device, &info, nullptr, &out->image) != VK_SUCCESS) {
        return fail("vkCreateImage(AHB input) failed: format=%d external=%llu", (int)format,
                    (unsigned long long)external_format);
    }

    VkImageMemoryRequirementsInfo2 requirements_info{};
    requirements_info.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_REQUIREMENTS_INFO_2;
    requirements_info.image = out->image;
    VkMemoryRequirements2 requirements{};
    requirements.sType = VK_STRUCTURE_TYPE_MEMORY_REQUIREMENTS_2;
    ctx->get_image_memory_requirements2(ctx->device, &requirements_info, &requirements);

    VkAndroidHardwareBufferPropertiesANDROID import_props{};
    import_props.sType = VK_STRUCTURE_TYPE_ANDROID_HARDWARE_BUFFER_PROPERTIES_ANDROID;
    if (ctx->get_ahb_properties(ctx->device, static_cast<struct AHardwareBuffer*>(ahb),
                                &import_props) != VK_SUCCESS) {
        vkDestroyImage(ctx->device, out->image, nullptr);
        out->image = VK_NULL_HANDLE;
        return fail("vkGetAndroidHardwareBufferPropertiesANDROID(input image) failed");
    }

    VkImportAndroidHardwareBufferInfoANDROID import{};
    import.sType = VK_STRUCTURE_TYPE_IMPORT_ANDROID_HARDWARE_BUFFER_INFO_ANDROID;
    import.buffer = static_cast<struct AHardwareBuffer*>(ahb);
    VkMemoryDedicatedAllocateInfo dedicated{};
    dedicated.sType = VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO;
    dedicated.pNext = &import;
    dedicated.image = out->image;
    VkMemoryAllocateInfo alloc{};
    alloc.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    alloc.pNext = &dedicated;
    alloc.allocationSize = std::max<VkDeviceSize>(requirements.memoryRequirements.size,
                                                 import_props.allocationSize);
    uint32_t mask = import_props.memoryTypeBits & requirements.memoryRequirements.memoryTypeBits;
    bool allocated = false;
    for (uint32_t i = 0; i < 32; ++i) {
        if ((mask & (1u << i)) == 0) {
            continue;
        }
        alloc.memoryTypeIndex = i;
        if (vkAllocateMemory(ctx->device, &alloc, nullptr, &out->memory) == VK_SUCCESS) {
            allocated = true;
            break;
        }
    }
    if (!allocated) {
        vkDestroyImage(ctx->device, out->image, nullptr);
        out->image = VK_NULL_HANDLE;
        return fail("AHB input image import failed: format=%d external=%llu ahb=0x%x image=0x%x",
                    (int)format, (unsigned long long)external_format,
                    (unsigned)import_props.memoryTypeBits,
                    (unsigned)requirements.memoryRequirements.memoryTypeBits);
    }
    VkBindImageMemoryInfo bind{};
    bind.sType = VK_STRUCTURE_TYPE_BIND_IMAGE_MEMORY_INFO;
    bind.image = out->image;
    bind.memory = out->memory;
    bind.memoryOffset = 0;
    if (ctx->bind_image_memory2(ctx->device, 1, &bind) != VK_SUCCESS) {
        vkFreeMemory(ctx->device, out->memory, nullptr);
        out->memory = VK_NULL_HANDLE;
        vkDestroyImage(ctx->device, out->image, nullptr);
        out->image = VK_NULL_HANDLE;
        return fail("vkBindImageMemory2(AHB input) failed");
    }

    VkExternalFormatANDROID view_external{};
    view_external.sType = VK_STRUCTURE_TYPE_EXTERNAL_FORMAT_ANDROID;
    view_external.externalFormat = external_format;
    VkImageViewCreateInfo view_info{};
    view_info.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    view_info.pNext = external_format != 0 ? &view_external : nullptr;
    view_info.image = out->image;
    view_info.viewType = VK_IMAGE_VIEW_TYPE_2D;
    view_info.format = external_format != 0 ? VK_FORMAT_UNDEFINED : format;
    view_info.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    view_info.subresourceRange.baseMipLevel = 0;
    view_info.subresourceRange.levelCount = 1;
    view_info.subresourceRange.baseArrayLayer = 0;
    view_info.subresourceRange.layerCount = 1;
    if (vkCreateImageView(ctx->device, &view_info, nullptr, &out->view) != VK_SUCCESS) {
        return fail("vkCreateImageView(AHB input) failed");
    }
    out->width = width;
    out->height = height;
    return true;
}

// Sampler for the imported input (with the conversion the driver suggests for
// an implementation-defined format).
bool create_input_sampler(Context* ctx,
                          const VkAndroidHardwareBufferFormatPropertiesANDROID& format,
                          AhbInputImage* out) {
    const bool external_format = format.externalFormat != 0;
    if (external_format) {
        if (ctx->create_ycbcr_conversion == nullptr) {
            return fail("external-format AHB input needs vkCreateSamplerYcbcrConversion");
        }
        VkExternalFormatANDROID conversion_external{};
        conversion_external.sType = VK_STRUCTURE_TYPE_EXTERNAL_FORMAT_ANDROID;
        conversion_external.externalFormat = format.externalFormat;
        VkSamplerYcbcrConversionCreateInfo conversion_info{};
        conversion_info.sType = VK_STRUCTURE_TYPE_SAMPLER_YCBCR_CONVERSION_CREATE_INFO;
        conversion_info.pNext = &conversion_external;
        conversion_info.format = VK_FORMAT_UNDEFINED;
        conversion_info.ycbcrModel = format.suggestedYcbcrModel;
        conversion_info.ycbcrRange = format.suggestedYcbcrRange;
        conversion_info.components = format.samplerYcbcrConversionComponents;
        conversion_info.xChromaOffset = format.suggestedXChromaOffset;
        conversion_info.yChromaOffset = format.suggestedYChromaOffset;
        conversion_info.chromaFilter = VK_FILTER_NEAREST;
        conversion_info.forceExplicitReconstruction = VK_FALSE;
        DV_CHECK(ctx->create_ycbcr_conversion(ctx->device, &conversion_info, nullptr,
                                              &out->conversion),
                 "vkCreateSamplerYcbcrConversion(AHB input)");
    }
    VkSamplerYcbcrConversionInfo sampler_conversion{};
    sampler_conversion.sType = VK_STRUCTURE_TYPE_SAMPLER_YCBCR_CONVERSION_INFO;
    sampler_conversion.conversion = out->conversion;
    VkSamplerCreateInfo sampler_info{};
    sampler_info.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    sampler_info.pNext = external_format ? &sampler_conversion : nullptr;
    sampler_info.magFilter = VK_FILTER_NEAREST;
    sampler_info.minFilter = VK_FILTER_NEAREST;
    sampler_info.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    sampler_info.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sampler_info.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sampler_info.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    sampler_info.maxLod = 0.0f;
    DV_CHECK(vkCreateSampler(ctx->device, &sampler_info, nullptr, &out->sampler),
             "vkCreateSampler(AHB input)");
    return true;
}

// UNDEFINED -> sampled: the AHB contents are owned by the camera, not by a
// previous GPU pass in this context.
bool prepare_input_image(Context* ctx, AhbInputImage* out) {
    DV_CHECK(vkResetCommandBuffer(ctx->command_buffer, 0), "vkResetCommandBuffer(input init)");
    VkCommandBufferBeginInfo begin{};
    begin.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    DV_CHECK(vkBeginCommandBuffer(ctx->command_buffer, &begin),
             "vkBeginCommandBuffer(input init)");
    VkImageMemoryBarrier barrier{};
    barrier.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
    barrier.oldLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    barrier.newLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    barrier.srcAccessMask = 0;
    barrier.dstAccessMask = VK_ACCESS_SHADER_READ_BIT;
    barrier.image = out->image.image;
    barrier.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    barrier.subresourceRange.baseMipLevel = 0;
    barrier.subresourceRange.levelCount = 1;
    barrier.subresourceRange.baseArrayLayer = 0;
    barrier.subresourceRange.layerCount = 1;
    vkCmdPipelineBarrier(ctx->command_buffer, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                         VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT, 0, 0, nullptr, 0, nullptr, 1,
                         &barrier);
    DV_CHECK(vkEndCommandBuffer(ctx->command_buffer), "vkEndCommandBuffer(input init)");
    DV_CHECK(vkResetFences(ctx->device, 1, &ctx->fence), "vkResetFences(input init)");
    VkSubmitInfo submit_info{};
    submit_info.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    submit_info.commandBufferCount = 1;
    submit_info.pCommandBuffers = &ctx->command_buffer;
    DV_CHECK(vkQueueSubmit(ctx->queue, 1, &submit_info, ctx->fence), "vkQueueSubmit(input init)");
    DV_CHECK(vkWaitForFences(ctx->device, 1, &ctx->fence, VK_TRUE, UINT64_MAX),
             "vkWaitForFences(input init)");
    return true;
}

bool create_sampled_ahb_image(Context* ctx, void* ahb, uint32_t width, uint32_t height,
                              AhbInputImage* out) {
    if (!ctx->ahb_supported || !ctx->get_ahb_properties || !ahb || width == 0 || height == 0) {
        return fail("AHB image import is off on this driver");
    }
    VkAndroidHardwareBufferFormatPropertiesANDROID format{};
    format.sType = VK_STRUCTURE_TYPE_ANDROID_HARDWARE_BUFFER_FORMAT_PROPERTIES_ANDROID;
    VkAndroidHardwareBufferPropertiesANDROID props{};
    props.sType = VK_STRUCTURE_TYPE_ANDROID_HARDWARE_BUFFER_PROPERTIES_ANDROID;
    props.pNext = &format;
    DV_CHECK(ctx->get_ahb_properties(ctx->device, static_cast<struct AHardwareBuffer*>(ahb), &props),
             "vkGetAndroidHardwareBufferPropertiesANDROID(input image)");
    // Decisive device log: what the driver says this AHB is.
    dv_log(DV_LOG_INFO,
           "direct_vulkan: input AHB format=%d externalFormat=%llu formatFeatures=0x%x "
           "memoryTypeBits=0x%x allocationSize=%llu",
           (int)format.format, (unsigned long long)format.externalFormat,
           (unsigned)format.formatFeatures, (unsigned)props.memoryTypeBits,
           (unsigned long long)props.allocationSize);

    // View formats to try, in order: the driver's own answer first, then - only
    // when it gives none - the explicit normalised formats that can actually be
    // imported. An external format is always the driver's answer.
    struct Candidate {
        VkFormat format;
        uint64_t external_format;
    };
    std::vector<Candidate> candidates;
    if (format.externalFormat != 0) {
        candidates.push_back(Candidate{VK_FORMAT_UNDEFINED, format.externalFormat});
    } else if (format.format != VK_FORMAT_UNDEFINED) {
        candidates.push_back(Candidate{format.format, 0});
    } else {
        const VkFormat fallbacks[] = {VK_FORMAT_R16_UNORM, VK_FORMAT_R16_SFLOAT};
        for (VkFormat fallback : fallbacks) {
            VkFormatProperties fp{};
            vkGetPhysicalDeviceFormatProperties(ctx->physical, fallback, &fp);
            const VkFormatFeatureFlags sampled = VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT;
            if ((fp.linearTilingFeatures & sampled) == 0 &&
                (fp.optimalTilingFeatures & sampled) == 0) {
                continue;
            }
            candidates.push_back(Candidate{fallback, 0});
        }
    }

    bool imported = false;
    for (const Candidate& candidate : candidates) {
        float scale = 0.0f;
        if (candidate.external_format == 0 && !input_scale(candidate.format, &scale)) {
            continue;
        }
        if (candidate.external_format != 0) {
            scale = 65535.0f;
        }
        if (import_sampled_image(ctx, ahb, width, height, candidate.format,
                                candidate.external_format, &out->image)) {
            out->scale = scale;
            dv_log(DV_LOG_INFO,
                   "direct_vulkan: input AHB imported as format=%d external=%llu scale=%g",
                   (int)candidate.format, (unsigned long long)candidate.external_format,
                   (double)scale);
            imported = true;
            break;
        }
    }
    if (!imported) {
        return fail("AHB input image unavailable: format=%d externalFormat=%llu "
                    "memoryTypeBits=0x%x formatFeatures=0x%x",
                    (int)format.format, (unsigned long long)format.externalFormat,
                    (unsigned)props.memoryTypeBits, (unsigned)format.formatFeatures);
    }
    if (!create_input_sampler(ctx, format, out)) {
        return false;
    }
    return prepare_input_image(ctx, out);
}

// ── Input regulation ladder ─────────────────────────────────────────────────
//
// Device evidence (2026-12-22): the Adreno driver refuses to sample the camera
// AHB as a VkImage (format=0, externalFormat=0), so the direct import above
// cannot be the only path. The ladder keeps it primary and falls through only
// on failure, each rung doing its work on this engine's GPU:
//
//   1. direct AHB image import (create_sampled_ahb_image above);
//   2. buffer import + compute repack into an engine-owned R32F image - the
//      method the Burn engine uses for its GPU input staging
//      (begin_gpu_input / anw/src/wgpu_input.rs: import the AHB as a buffer,
//      de-interleave/repack on the GPU into the engine's expected input);
//   3. transfer pack into a compatible engine image - the present-layer
//      treatment, applied to the input: a GPU copy into an image the driver
//      can sample, with the AHB row stride carried by VkBufferImageCopy;
//   4. CPU copy through AHardwareBuffer_lock, only as the last resort.
//
// Rung 2 is exact: R32F represents every u16 exactly and the shader only
// re-addresses samples by stride. Rung 3 stores the same u16 in R16_UNORM,
// which the ISP reads back as v/65535 then scales by 65535 - exact for all
// 16-bit integers. Neither filters or rounds.

uint32_t find_memory_type(Context* ctx, uint32_t bits, VkMemoryPropertyFlags want) {
    VkPhysicalDeviceMemoryProperties props{};
    vkGetPhysicalDeviceMemoryProperties(ctx->physical, &props);
    for (uint32_t i = 0; i < props.memoryTypeCount; ++i) {
        if ((bits & (1u << i)) != 0 && (props.memoryTypes[i].propertyFlags & want) == want) {
            return i;
        }
    }
    return UINT32_MAX;
}

bool format_supports(Context* ctx, VkFormat format, VkFormatFeatureFlags need) {
    VkFormatProperties props{};
    vkGetPhysicalDeviceFormatProperties(ctx->physical, format, &props);
    return (props.optimalTilingFeatures & need) == need;
}

// Engine-owned pack target, recreated only when the rung (format), geometry or
// usage changes. Its contents are rewritten every frame.
bool ensure_regulated_image(Context* ctx, uint32_t width, uint32_t height, VkFormat format,
                            VkImageUsageFlags usage) {
    if (ctx->regulated_image.image != VK_NULL_HANDLE && ctx->regulated_format == format &&
        ctx->regulated_image.width == width && ctx->regulated_image.height == height) {
        return true;
    }
    destroy_image(ctx, &ctx->regulated_image);
    ctx->regulated_format = VK_FORMAT_UNDEFINED;

    VkImageCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    info.imageType = VK_IMAGE_TYPE_2D;
    info.format = format;
    info.extent.width = width;
    info.extent.height = height;
    info.extent.depth = 1;
    info.mipLevels = 1;
    info.arrayLayers = 1;
    info.samples = VK_SAMPLE_COUNT_1_BIT;
    info.tiling = VK_IMAGE_TILING_OPTIMAL;
    info.usage = usage;
    info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    info.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    DV_CHECK(vkCreateImage(ctx->device, &info, nullptr, &ctx->regulated_image.image),
             "vkCreateImage(regulated input)");

    VkMemoryRequirements req{};
    vkGetImageMemoryRequirements(ctx->device, ctx->regulated_image.image, &req);
    uint32_t type = find_memory_type(ctx, req.memoryTypeBits, VK_MEMORY_PROPERTY_DEVICE_LOCAL_BIT);
    if (type == UINT32_MAX) {
        destroy_image(ctx, &ctx->regulated_image);
        return fail("no device-local memory type for the regulated input image");
    }
    VkMemoryAllocateInfo alloc{};
    alloc.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    alloc.allocationSize = req.size;
    alloc.memoryTypeIndex = type;
    if (vkAllocateMemory(ctx->device, &alloc, nullptr, &ctx->regulated_image.memory) !=
        VK_SUCCESS) {
        destroy_image(ctx, &ctx->regulated_image);
        return fail("vkAllocateMemory(regulated input) failed: type=%u size=%llu", type,
                    (unsigned long long)req.size);
    }
    DV_CHECK(vkBindImageMemory(ctx->device, ctx->regulated_image.image,
                              ctx->regulated_image.memory, 0),
             "vkBindImageMemory(regulated input)");

    VkImageViewCreateInfo view{};
    view.sType = VK_STRUCTURE_TYPE_IMAGE_VIEW_CREATE_INFO;
    view.image = ctx->regulated_image.image;
    view.viewType = VK_IMAGE_VIEW_TYPE_2D;
    view.format = format;
    view.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    view.subresourceRange.levelCount = 1;
    view.subresourceRange.layerCount = 1;
    DV_CHECK(vkCreateImageView(ctx->device, &view, nullptr, &ctx->regulated_image.view),
             "vkCreateImageView(regulated input)");

    ctx->regulated_image.width = width;
    ctx->regulated_image.height = height;
    ctx->regulated_format = format;
    return true;
}

bool ensure_regulated_sampler(Context* ctx) {
    if (ctx->regulated_sampler != VK_NULL_HANDLE) {
        return true;
    }
    VkSamplerCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_SAMPLER_CREATE_INFO;
    info.magFilter = VK_FILTER_NEAREST;
    info.minFilter = VK_FILTER_NEAREST;
    info.mipmapMode = VK_SAMPLER_MIPMAP_MODE_NEAREST;
    info.addressModeU = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    info.addressModeV = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    info.addressModeW = VK_SAMPLER_ADDRESS_MODE_CLAMP_TO_EDGE;
    info.maxLod = 0.0f;
    DV_CHECK(vkCreateSampler(ctx->device, &info, nullptr, &ctx->regulated_sampler),
             "vkCreateSampler(regulated input)");
    return true;
}

bool begin_regulation_commands(Context* ctx) {
    DV_CHECK(vkResetFences(ctx->device, 1, &ctx->fence), "vkResetFences(regulate input)");
    DV_CHECK(vkResetCommandBuffer(ctx->command_buffer, 0), "vkResetCommandBuffer(regulate input)");
    VkCommandBufferBeginInfo begin{};
    begin.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    DV_CHECK(vkBeginCommandBuffer(ctx->command_buffer, &begin),
             "vkBeginCommandBuffer(regulate input)");
    return true;
}

bool end_regulation_commands(Context* ctx) {
    DV_CHECK(vkEndCommandBuffer(ctx->command_buffer), "vkEndCommandBuffer(regulate input)");
    VkSubmitInfo submit{};
    submit.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    submit.commandBufferCount = 1;
    submit.pCommandBuffers = &ctx->command_buffer;
    DV_CHECK(vkQueueSubmit(ctx->queue, 1, &submit, ctx->fence), "vkQueueSubmit(regulate input)");
    DV_CHECK(vkWaitForFences(ctx->device, 1, &ctx->fence, VK_TRUE, UINT64_MAX),
             "vkWaitForFences(regulate input)");
    return true;
}

void regulate_barrier(Context* ctx, VkImageLayout old_layout, VkImageLayout new_layout,
                      VkAccessFlags src_access, VkAccessFlags dst_access,
                      VkPipelineStageFlags src_stage, VkPipelineStageFlags dst_stage) {
    VkImageMemoryBarrier barrier{};
    barrier.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_BARRIER;
    barrier.oldLayout = old_layout;
    barrier.newLayout = new_layout;
    barrier.srcAccessMask = src_access;
    barrier.dstAccessMask = dst_access;
    barrier.image = ctx->regulated_image.image;
    barrier.subresourceRange.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    barrier.subresourceRange.levelCount = 1;
    barrier.subresourceRange.layerCount = 1;
    vkCmdPipelineBarrier(ctx->command_buffer, src_stage, dst_stage, 0, 0, nullptr, 0, nullptr, 1,
                         &barrier);
}

bool ensure_repack_pipeline(Context* ctx) {
    if (ctx->repack_pipeline != VK_NULL_HANDLE) {
        return true;
    }
    VkShaderModuleCreateInfo shader_info{};
    shader_info.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
    shader_info.codeSize = RAW16_REPACK_SPV_LEN;
    shader_info.pCode = reinterpret_cast<const uint32_t*>(RAW16_REPACK_SPV);
    VkShaderModule shader = VK_NULL_HANDLE;
    if (vkCreateShaderModule(ctx->device, &shader_info, nullptr, &shader) != VK_SUCCESS) {
        return fail("vkCreateShaderModule(repack) failed");
    }
    // A failed setup leaves nothing behind: the ladder retries this on every
    // frame, so a partial layout/pool would leak per attempt.
    auto cleanup = [ctx, shader] {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        if (ctx->repack_pipeline_layout != VK_NULL_HANDLE) {
            vkDestroyPipelineLayout(ctx->device, ctx->repack_pipeline_layout, nullptr);
            ctx->repack_pipeline_layout = VK_NULL_HANDLE;
        }
        if (ctx->repack_pool != VK_NULL_HANDLE) {
            vkDestroyDescriptorPool(ctx->device, ctx->repack_pool, nullptr);
            ctx->repack_pool = VK_NULL_HANDLE;
        }
        if (ctx->repack_layout != VK_NULL_HANDLE) {
            vkDestroyDescriptorSetLayout(ctx->device, ctx->repack_layout, nullptr);
            ctx->repack_layout = VK_NULL_HANDLE;
        }
    };

    VkDescriptorSetLayoutBinding bindings[2]{};
    bindings[0].binding = 0;
    bindings[0].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    bindings[0].descriptorCount = 1;
    bindings[0].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    bindings[1].binding = 1;
    bindings[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
    bindings[1].descriptorCount = 1;
    bindings[1].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    VkDescriptorSetLayoutCreateInfo layout_info{};
    layout_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    layout_info.bindingCount = 2;
    layout_info.pBindings = bindings;
    if (vkCreateDescriptorSetLayout(ctx->device, &layout_info, nullptr, &ctx->repack_layout) !=
        VK_SUCCESS) {
        cleanup();
        return fail("vkCreateDescriptorSetLayout(repack) failed");
    }

    VkDescriptorPoolSize sizes[2]{};
    sizes[0].type = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    sizes[0].descriptorCount = 1;
    sizes[1].type = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
    sizes[1].descriptorCount = 1;
    VkDescriptorPoolCreateInfo pool_info{};
    pool_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    pool_info.maxSets = 1;
    pool_info.poolSizeCount = 2;
    pool_info.pPoolSizes = sizes;
    if (vkCreateDescriptorPool(ctx->device, &pool_info, nullptr, &ctx->repack_pool) != VK_SUCCESS) {
        cleanup();
        return fail("vkCreateDescriptorPool(repack) failed");
    }
    VkDescriptorSetAllocateInfo alloc_info{};
    alloc_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    alloc_info.descriptorPool = ctx->repack_pool;
    alloc_info.descriptorSetCount = 1;
    alloc_info.pSetLayouts = &ctx->repack_layout;
    if (vkAllocateDescriptorSets(ctx->device, &alloc_info, &ctx->repack_set) != VK_SUCCESS) {
        cleanup();
        return fail("vkAllocateDescriptorSets(repack) failed");
    }

    VkPushConstantRange range{};
    range.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    range.size = sizeof(DvRepackParams);
    VkPipelineLayoutCreateInfo pipeline_layout_info{};
    pipeline_layout_info.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    pipeline_layout_info.setLayoutCount = 1;
    pipeline_layout_info.pSetLayouts = &ctx->repack_layout;
    pipeline_layout_info.pushConstantRangeCount = 1;
    pipeline_layout_info.pPushConstantRanges = &range;
    if (vkCreatePipelineLayout(ctx->device, &pipeline_layout_info, nullptr,
                               &ctx->repack_pipeline_layout) != VK_SUCCESS) {
        cleanup();
        return fail("vkCreatePipelineLayout(repack) failed");
    }

    VkComputePipelineCreateInfo pipeline_info{};
    pipeline_info.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
    pipeline_info.stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    pipeline_info.stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    pipeline_info.stage.module = shader;
    pipeline_info.stage.pName = "main";
    pipeline_info.layout = ctx->repack_pipeline_layout;
    VkResult rc = vkCreateComputePipelines(ctx->device, ctx->pipeline_cache, 1, &pipeline_info,
                                          nullptr, &ctx->repack_pipeline);
    if (rc != VK_SUCCESS) {
        cleanup();
        // The failed create leaves the handle undefined; a driver-created
        // pipeline on an error return is leaked rather than destroyed blind.
        ctx->repack_pipeline = VK_NULL_HANDLE;
        return fail("vkCreateComputePipelines(repack) failed: VkResult=%d", (int)rc);
    }
    vkDestroyShaderModule(ctx->device, shader, nullptr);
    return true;
}

// Rung 2: the AHB buffer is read as u16 samples (stride-aware) and written
// into an engine-owned R32F image. This is the DV mirror of Burn's GPU input
// de-interleave.
bool record_compute_repack(Context* ctx, const Buffer& src, uint32_t width, uint32_t height,
                           uint32_t stride_bytes) {
    const VkFormatFeatureFlags need =
        VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT | VK_FORMAT_FEATURE_STORAGE_IMAGE_BIT;
    if (!format_supports(ctx, VK_FORMAT_R32_SFLOAT, need)) {
        return fail("R32F is not sampleable and storable on this driver");
    }
    if (!ensure_regulated_image(ctx, width, height, VK_FORMAT_R32_SFLOAT,
                                VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_STORAGE_BIT) ||
        !ensure_repack_pipeline(ctx) || !ensure_regulated_sampler(ctx)) {
        return false;
    }

    VkDescriptorBufferInfo in_info{};
    in_info.buffer = src.buffer;
    in_info.range = src.logical_size;
    VkDescriptorImageInfo out_info{};
    out_info.imageView = ctx->regulated_image.view;
    out_info.imageLayout = VK_IMAGE_LAYOUT_GENERAL;
    VkWriteDescriptorSet writes[2]{};
    writes[0].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
    writes[0].dstSet = ctx->repack_set;
    writes[0].dstBinding = 0;
    writes[0].descriptorCount = 1;
    writes[0].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    writes[0].pBufferInfo = &in_info;
    writes[1].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
    writes[1].dstSet = ctx->repack_set;
    writes[1].dstBinding = 1;
    writes[1].descriptorCount = 1;
    writes[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
    writes[1].pImageInfo = &out_info;
    vkUpdateDescriptorSets(ctx->device, 2, writes, 0, nullptr);

    if (!begin_regulation_commands(ctx)) {
        return false;
    }
    regulate_barrier(ctx, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_GENERAL, 0,
                     VK_ACCESS_SHADER_WRITE_BIT, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                     VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT);
    vkCmdBindPipeline(ctx->command_buffer, VK_PIPELINE_BIND_POINT_COMPUTE, ctx->repack_pipeline);
    DvRepackParams params{width, height, stride_bytes, 0};
    vkCmdPushConstants(ctx->command_buffer, ctx->repack_pipeline_layout,
                       VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(params), &params);
    vkCmdBindDescriptorSets(ctx->command_buffer, VK_PIPELINE_BIND_POINT_COMPUTE,
                            ctx->repack_pipeline_layout, 0, 1, &ctx->repack_set, 0, nullptr);
    uint32_t pixels = width * height;
    vkCmdDispatch(ctx->command_buffer, (pixels + 255u) / 256u, 1, 1);
    regulate_barrier(ctx, VK_IMAGE_LAYOUT_GENERAL, VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL,
                     VK_ACCESS_SHADER_WRITE_BIT, VK_ACCESS_SHADER_READ_BIT,
                     VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT,
                     VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT);
    return end_regulation_commands(ctx);
}

// Rung 3: the present-layer treatment applied to the input - a GPU transfer of
// the AHB rows into a compatible engine image. VkBufferImageCopy carries the
// AHB row stride, so the copy is exact u16 texels with no shader and no CPU.
bool record_transfer_pack(Context* ctx, const Buffer& src, uint32_t width, uint32_t height,
                          uint32_t stride_bytes) {
    const VkFormatFeatureFlags need =
        VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT | VK_FORMAT_FEATURE_TRANSFER_DST_BIT;
    if (!format_supports(ctx, VK_FORMAT_R16_UNORM, need)) {
        return fail("R16_UNORM is not sampleable and transfer-dst on this driver");
    }
    if (!ensure_regulated_image(ctx, width, height, VK_FORMAT_R16_UNORM,
                                VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT) ||
        !ensure_regulated_sampler(ctx)) {
        return false;
    }
    if ((stride_bytes & 1u) != 0) {
        return fail("RAW16 row stride %u is not sample-aligned", stride_bytes);
    }

    VkBufferImageCopy region{};
    region.bufferOffset = 0;
    region.bufferRowLength = stride_bytes / 2u; // texels, one u16 per texel
    region.bufferImageHeight = height;
    region.imageSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    region.imageSubresource.layerCount = 1;
    region.imageExtent.width = width;
    region.imageExtent.height = height;
    region.imageExtent.depth = 1;

    if (!begin_regulation_commands(ctx)) {
        return false;
    }
    regulate_barrier(ctx, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 0,
                     VK_ACCESS_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                     VK_PIPELINE_STAGE_TRANSFER_BIT);
    vkCmdCopyBufferToImage(ctx->command_buffer, src.buffer, ctx->regulated_image.image,
                           VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1, &region);
    regulate_barrier(ctx, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                     VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_ACCESS_TRANSFER_WRITE_BIT,
                     VK_ACCESS_SHADER_READ_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
                     VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT);
    return end_regulation_commands(ctx);
}

// Rung 4: the last resort. Lock the AHB, copy its width-wide rows into a
// host-visible staging buffer, unlock, then upload with the same
// stride-aware transfer as rung 3.
bool record_cpu_pack(Context* ctx, void* ahb, uint32_t width, uint32_t height,
                     uint32_t stride_bytes) {
    AhbLockFn lock = ahb_lock_fn();
    AhbUnlockFn unlock = ahb_unlock_fn();
    if (lock == nullptr || unlock == nullptr) {
        return fail("AHardwareBuffer_lock/unlock are unavailable");
    }
    const VkFormatFeatureFlags need =
        VK_FORMAT_FEATURE_SAMPLED_IMAGE_BIT | VK_FORMAT_FEATURE_TRANSFER_DST_BIT;
    if (!format_supports(ctx, VK_FORMAT_R16_UNORM, need)) {
        return fail("R16_UNORM is not sampleable and transfer-dst on this driver");
    }
    if (!ensure_regulated_image(ctx, width, height, VK_FORMAT_R16_UNORM,
                                VK_IMAGE_USAGE_SAMPLED_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT) ||
        !ensure_regulated_sampler(ctx)) {
        return false;
    }

    void* data = nullptr;
    if (lock(static_cast<AHardwareBuffer*>(ahb), DV_AHB_USAGE_CPU_READ_OFTEN, -1, nullptr,
             &data) != 0 ||
        data == nullptr) {
        return fail("AHardwareBuffer_lock(CPU_READ) refused by the camera buffer");
    }

    VkDeviceSize row_bytes = (VkDeviceSize)width * 2u;
    VkDeviceSize staging_size = row_bytes * height;
    bool staged = ctx->cpu_staging.buffer != VK_NULL_HANDLE &&
                  ctx->cpu_staging.alloc_size >= staging_size;
    if (!staged) {
        if (ctx->cpu_staging_map != nullptr) {
            vkUnmapMemory(ctx->device, ctx->cpu_staging.memory);
            ctx->cpu_staging_map = nullptr;
        }
        destroy_buffer(ctx, &ctx->cpu_staging);
        VkBufferCreateInfo info{};
        info.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
        info.size = staging_size;
        info.usage = VK_BUFFER_USAGE_TRANSFER_SRC_BIT;
        info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        if (vkCreateBuffer(ctx->device, &info, nullptr, &ctx->cpu_staging.buffer) ==
            VK_SUCCESS) {
            VkMemoryRequirements req{};
            vkGetBufferMemoryRequirements(ctx->device, ctx->cpu_staging.buffer, &req);
            uint32_t type = find_memory_type(ctx, req.memoryTypeBits,
                                             VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT |
                                                 VK_MEMORY_PROPERTY_HOST_COHERENT_BIT);
            VkMemoryAllocateInfo alloc{};
            alloc.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
            alloc.allocationSize = req.size;
            alloc.memoryTypeIndex = type;
            staged = type != UINT32_MAX &&
                     vkAllocateMemory(ctx->device, &alloc, nullptr,
                                      &ctx->cpu_staging.memory) == VK_SUCCESS &&
                     vkBindBufferMemory(ctx->device, ctx->cpu_staging.buffer,
                                        ctx->cpu_staging.memory, 0) == VK_SUCCESS &&
                     vkMapMemory(ctx->device, ctx->cpu_staging.memory, 0, VK_WHOLE_SIZE, 0,
                                 &ctx->cpu_staging_map) == VK_SUCCESS;
            if (staged) {
                ctx->cpu_staging.logical_size = staging_size;
                ctx->cpu_staging.alloc_size = req.size;
            }
        }
        if (!staged) {
            unlock(static_cast<AHardwareBuffer*>(ahb), nullptr);
            destroy_buffer(ctx, &ctx->cpu_staging);
            ctx->cpu_staging_map = nullptr;
            return fail("no host-visible staging for the CPU input copy");
        }
    }
    for (uint32_t y = 0; y < height; ++y) {
        std::memcpy(static_cast<uint8_t*>(ctx->cpu_staging_map) + (VkDeviceSize)y * row_bytes,
                    static_cast<const uint8_t*>(data) + (VkDeviceSize)y * stride_bytes,
                    (size_t)row_bytes);
    }
    unlock(static_cast<AHardwareBuffer*>(ahb), nullptr);

    VkBufferImageCopy region{};
    region.bufferOffset = 0;
    region.bufferRowLength = 0; // tightly packed staging rows
    region.bufferImageHeight = height;
    region.imageSubresource.aspectMask = VK_IMAGE_ASPECT_COLOR_BIT;
    region.imageSubresource.layerCount = 1;
    region.imageExtent.width = width;
    region.imageExtent.height = height;
    region.imageExtent.depth = 1;

    if (!begin_regulation_commands(ctx)) {
        return false;
    }
    regulate_barrier(ctx, VK_IMAGE_LAYOUT_UNDEFINED, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 0,
                     VK_ACCESS_TRANSFER_WRITE_BIT, VK_PIPELINE_STAGE_TOP_OF_PIPE_BIT,
                     VK_PIPELINE_STAGE_TRANSFER_BIT);
    vkCmdCopyBufferToImage(ctx->command_buffer, ctx->cpu_staging.buffer,
                           ctx->regulated_image.image, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL, 1,
                           &region);
    regulate_barrier(ctx, VK_IMAGE_LAYOUT_TRANSFER_DST_OPTIMAL,
                     VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL, VK_ACCESS_TRANSFER_WRITE_BIT,
                     VK_ACCESS_SHADER_READ_BIT, VK_PIPELINE_STAGE_TRANSFER_BIT,
                     VK_PIPELINE_STAGE_COMPUTE_SHADER_BIT);
    return end_regulation_commands(ctx);
}

void log_regulated_rung(Context* ctx, uint32_t rung, const char* what, double ms) {
    if (rung < 5 && ctx->regulated_logged[rung]) {
        return;
    }
    if (rung < 5) {
        ctx->regulated_logged[rung] = true;
    }
    dv_log(DV_LOG_INFO,
           "direct_vulkan: input AHB regulated on the GPU (rung %u: %s, %.1f ms)", rung, what,
           ms);
}

// Runs the ladder after the direct image import failed. Returns the engine-
// owned input view the ISP samples, or null when every rung failed.
AhbInputImage* regulate_input_image(Context* ctx, void* ahb, uint32_t width, uint32_t height) {
    AhbLayout layout{};
    uint32_t stride_bytes = width * 2u;
    if (ahb_layout(ahb, &layout) && layout.stride >= width) {
        stride_bytes = layout.stride * 2u;
    }
    // The repack reads u32 words, so the imported range is rounded up: the
    // last sample can share a word with the padding past the last row.
    const VkDeviceSize need_in = ((VkDeviceSize)stride_bytes * height + 3u) & ~3ull;

    Buffer* src = nullptr;
    if (ctx->ahb_supported) {
        src = get_ahb_buffer(ctx, ahb, need_in);
    }
    if (src == nullptr && ctx->fd_supported) {
        src = get_fd_buffer(ctx, ahb, need_in);
    }

    float scale = 1.0f;
    bool packed = false;
    // Prefer the rung that already worked so a persistently failing rung does
    // not recreate the pack target (and its image format) every frame.
    uint32_t order[3] = {2, 3, 4};
    if (ctx->regulated_rung == 3) {
        order[0] = 3;
        order[1] = 2;
    } else if (ctx->regulated_rung == 4) {
        order[0] = 4;
        order[1] = 2;
        order[2] = 3;
    }
    for (uint32_t rung : order) {
        bool ok = false;
        // Each rung records a pack pass and waits on its fence, so its wall
        // time is a real GPU round trip (plus a CPU copy for rung 4). Logged
        // once per rung: this runs every frame.
        const auto rung_t0 = DvClock::now();
        if (rung == 2 && src != nullptr) {
            ok = record_compute_repack(ctx, *src, width, height, stride_bytes);
            scale = 1.0f;
        } else if (rung == 3 && src != nullptr) {
            ok = record_transfer_pack(ctx, *src, width, height, stride_bytes);
            scale = 65535.0f;
        } else if (rung == 4) {
            ok = record_cpu_pack(ctx, ahb, width, height, stride_bytes);
            scale = 65535.0f;
        }
        const double rung_ms = dv_ms_since(rung_t0);
        if (!ok) {
            if (rung < 5 && !ctx->regulated_fail_logged[rung]) {
                ctx->regulated_fail_logged[rung] = true;
                dv_log(DV_LOG_WARN, "direct_vulkan: regulation rung %u failed after %.1f ms: %s",
                       rung, rung_ms, g_last_error.c_str());
            }
            continue;
        }
        ctx->regulated_rung = rung;
        if (rung == 2) {
            log_regulated_rung(ctx, 2, "buffer import + R32F compute repack", rung_ms);
        } else if (rung == 3) {
            log_regulated_rung(ctx, 3, "buffer import + R16_UNORM transfer pack", rung_ms);
        } else {
            log_regulated_rung(ctx, 4, "CPU copy + R16_UNORM upload (last resort)", rung_ms);
        }
        packed = true;
        break;
    }
    if (!packed) {
        return nullptr;
    }
    ctx->regulated_input = AhbInputImage{};
    ctx->regulated_input.image = ctx->regulated_image;
    ctx->regulated_input.sampler = ctx->regulated_sampler;
    ctx->regulated_input.scale = scale;
    return &ctx->regulated_input;
}

void destroy_input_image(Context* ctx, AhbInputImage* input);

AhbInputImage* get_input_image(Context* ctx, void* ahb, uint32_t width, uint32_t height) {
    for (auto& entry : ctx->input_image_cache) {
        if (entry.ahb == ahb && entry.image.width == width && entry.image.height == height) {
            return &entry;
        }
    }
    // Negative cache: a buffer/format the driver already refused does not
    // become importable, so skip the retry (and its property query) until the
    // buffer or geometry changes.
    const DirectImportFailure* known = nullptr;
    for (const auto& failure : ctx->direct_failures) {
        if (failure.ahb == ahb && failure.width == width && failure.height == height) {
            known = &failure;
            break;
        }
    }
    std::string direct_error;
    if (known != nullptr) {
        direct_error = known->error;
    } else {
        AhbInputImage fresh;
        const auto direct_t0 = DvClock::now();
        if (create_sampled_ahb_image(ctx, ahb, width, height, &fresh)) {
            fresh.ahb = ahb;
            ctx->input_image_cache.push_back(fresh);
            dv_log(DV_LOG_INFO, "direct_vulkan: input AHB imported directly in %.1f ms",
                   dv_ms_since(direct_t0));
            return &ctx->input_image_cache.back();
        }
        direct_error = g_last_error;
        // The failed import may have left a partially created image behind.
        destroy_input_image(ctx, &fresh);
        const double direct_ms = dv_ms_since(direct_t0);
        if (ctx->direct_failures.size() >= 16) {
            ctx->direct_failures.erase(ctx->direct_failures.begin());
        }
        ctx->direct_failures.push_back(DirectImportFailure{ahb, width, height, direct_error});
        dv_log(DV_LOG_INFO,
               "direct_vulkan: direct AHB image import failed in %.1f ms; using the regulation "
               "ladder (this buffer/format is now skipped): %s",
               direct_ms, direct_error.c_str());
    }
    const auto ladder_t0 = DvClock::now();
    AhbInputImage* regulated = regulate_input_image(ctx, ahb, width, height);
    if (regulated != nullptr) {
        g_last_error.clear();
        if (known != nullptr) {
            dv_log(DV_LOG_DEBUG,
                   "direct_vulkan: regulation ladder reused after a cached import failure "
                   "(%.1f ms)",
                   dv_ms_since(ladder_t0));
        }
        return regulated;
    }
    g_last_error = direct_error + "; regulation ladder failed: " + g_last_error;
    return nullptr;
}

void destroy_input_image(Context* ctx, AhbInputImage* input) {
    if (input->sampler != VK_NULL_HANDLE) {
        vkDestroySampler(ctx->device, input->sampler, nullptr);
        input->sampler = VK_NULL_HANDLE;
    }
    if (input->conversion != VK_NULL_HANDLE && ctx->destroy_ycbcr_conversion != nullptr) {
        ctx->destroy_ycbcr_conversion(ctx->device, input->conversion, nullptr);
        input->conversion = VK_NULL_HANDLE;
    }
    destroy_image(ctx, &input->image);
}

// Clear the statistics buffer for a fresh dispatch. `atomicMin` needs the
// plane minima at their maximum sentinel (a zeroed buffer would keep them 0).
void clear_stats(Context* ctx) {
    memset(ctx->stats_map, 0, (size_t)DV_STATS_BYTES);
    uint32_t* words = static_cast<uint32_t*>(ctx->stats_map);
    for (uint32_t plane = 0; plane < 4; ++plane) {
        words[DV_STATS_MIN_BASE + plane] = UINT32_MAX;
    }
}

// Record the statistics dispatch after the ISP dispatch. The host-side clear is
// safe because every submit waits on its fence before returning.
void record_stats_dispatch(Context* ctx, const Buffer& input, const DvIspParams& p) {
    if (ctx->stats_map == nullptr || ctx->stats_pipeline == VK_NULL_HANDLE) {
        return;
    }
    clear_stats(ctx);

    VkDescriptorBufferInfo in_info{};
    in_info.buffer = input.buffer;
    in_info.range = input.logical_size;
    VkDescriptorBufferInfo stats_info{};
    stats_info.buffer = ctx->stats_buffer;
    stats_info.range = DV_STATS_BYTES;

    VkWriteDescriptorSet writes[2]{};
    uint32_t write_count = 0;
    if (ctx->bound_stats_input != input.buffer) {
        writes[write_count].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[write_count].dstSet = ctx->stats_descriptor_set;
        writes[write_count].dstBinding = 0;
        writes[write_count].descriptorCount = 1;
        writes[write_count].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        writes[write_count].pBufferInfo = &in_info;
        ++write_count;
        ctx->bound_stats_input = input.buffer;
    }
    writes[write_count].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
    writes[write_count].dstSet = ctx->stats_descriptor_set;
    writes[write_count].dstBinding = 1;
    writes[write_count].descriptorCount = 1;
    writes[write_count].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    writes[write_count].pBufferInfo = &stats_info;
    ++write_count;
    vkUpdateDescriptorSets(ctx->device, write_count, writes, 0, nullptr);

    vkCmdBindPipeline(ctx->command_buffer, VK_PIPELINE_BIND_POINT_COMPUTE, ctx->stats_pipeline);
    vkCmdPushConstants(ctx->command_buffer, ctx->stats_pipeline_layout,
                       VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(p), &p);
    vkCmdBindDescriptorSets(ctx->command_buffer, VK_PIPELINE_BIND_POINT_COMPUTE,
                            ctx->stats_pipeline_layout, 0, 1, &ctx->stats_descriptor_set, 0,
                            nullptr);
    uint32_t work_items = p.in_width * p.in_height;
    vkCmdDispatch(ctx->command_buffer, (work_items + 255u) / 256u, 1, 1);
}

// Fold the statistics buffer into the caller's struct.
void read_stats(Context* ctx, DvStats* out) {
    if (out == nullptr || ctx->stats_map == nullptr) {
        return;
    }
    const uint32_t* words = static_cast<const uint32_t*>(ctx->stats_map);
    DvStats result{};
    for (uint32_t i = 0; i < DV_STATS_HIST_BINS; ++i) {
        result.histogram[i] = words[i];
    }
    uint64_t sums[4] = {0, 0, 0, 0};
    uint64_t squares[4] = {0, 0, 0, 0};
    for (uint32_t slot = 0; slot < DV_STATS_SLOTS; ++slot) {
        for (uint32_t plane = 0; plane < 4; ++plane) {
            sums[plane] += words[DV_STATS_HIST_BINS + slot * 4u + plane];
            squares[plane] += words[DV_STATS_SQ_BASE + slot * 4u + plane];
        }
    }
    for (uint32_t plane = 0; plane < 4; ++plane) {
        result.plane_sum[plane] = (uint32_t)std::min<uint64_t>(sums[plane], UINT32_MAX);
        // Fixed point back to the sum of squared normalised samples.
        result.plane_sq_sum[plane] =
            (float)((double)squares[plane] /
                    ((double)DV_STATS_SUM_SCALE * (double)DV_STATS_SUM_SCALE));
        uint32_t lo = words[DV_STATS_MIN_BASE + plane];
        result.plane_min[plane] =
            lo == UINT32_MAX ? 0.0f : (float)lo / DV_STATS_SUM_SCALE;
        result.plane_max[plane] = (float)words[DV_STATS_MAX_BASE + plane] / DV_STATS_SUM_SCALE;
    }
    result.pixels = words[DV_STATS_HIST_BINS + 4u * DV_STATS_SLOTS];
    for (uint32_t zone = 0; zone < DV_STATS_ZONES; ++zone) {
        for (uint32_t plane = 0; plane < 4; ++plane) {
            result.zone_plane_sum[zone][plane] = words[DV_STATS_ZONE_BASE + zone * 4u + plane];
        }
        for (uint32_t plane = 0; plane < 4; ++plane) {
            result.zone_samples[zone][plane] =
                words[DV_STATS_ZONE_SAMPLES_BASE + zone * 4u + plane];
        }
    }
    *out = result;
}

// Statistics pass for the sampled input image. Recorded in the same command
// buffer as the ISP dispatch; the host-side clear is safe because every submit
// waits on its fence before returning.
void record_stats_dispatch_image(Context* ctx, const AhbInputImage& input,
                                 const DvIspParams& p) {
    if (ctx->stats_map == nullptr || ctx->stats_in_pipeline == VK_NULL_HANDLE) {
        return;
    }
    clear_stats(ctx);

    VkDescriptorImageInfo in_info{};
    in_info.imageView = input.image.view;
    in_info.imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    in_info.sampler = input.sampler;
    VkDescriptorBufferInfo stats_info{};
    stats_info.buffer = ctx->stats_buffer;
    stats_info.range = DV_STATS_BYTES;

    VkWriteDescriptorSet writes[2]{};
    writes[0].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
    writes[0].dstSet = ctx->stats_in_descriptor_set;
    writes[0].dstBinding = 0;
    writes[0].descriptorCount = 1;
    writes[0].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    writes[0].pImageInfo = &in_info;
    writes[1].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
    writes[1].dstSet = ctx->stats_in_descriptor_set;
    writes[1].dstBinding = 1;
    writes[1].descriptorCount = 1;
    writes[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    writes[1].pBufferInfo = &stats_info;
    vkUpdateDescriptorSets(ctx->device, 2, writes, 0, nullptr);

    vkCmdBindPipeline(ctx->command_buffer, VK_PIPELINE_BIND_POINT_COMPUTE, ctx->stats_in_pipeline);
    vkCmdPushConstants(ctx->command_buffer, ctx->stats_in_pipeline_layout,
                       VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(p), &p);
    vkCmdBindDescriptorSets(ctx->command_buffer, VK_PIPELINE_BIND_POINT_COMPUTE,
                            ctx->stats_in_pipeline_layout, 0, 1, &ctx->stats_in_descriptor_set, 0,
                            nullptr);
    uint32_t work_items = p.in_width * p.in_height;
    vkCmdDispatch(ctx->command_buffer, (work_items + 255u) / 256u, 1, 1);
}

bool submit_image(Context* ctx, const Buffer& input, const Image& output,
                  const DvIspParams& p, DvStats* stats_out) {
    VkWriteDescriptorSet writes[2]{};
    VkDescriptorBufferInfo in_info{};
    VkDescriptorImageInfo out_info{};
    uint32_t write_count = 0;

    if (ctx->bound_image_input != input.buffer) {
        in_info.buffer = input.buffer;
        in_info.range = input.logical_size;
        writes[write_count].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[write_count].dstSet = ctx->image_descriptor_set;
        writes[write_count].dstBinding = 0;
        writes[write_count].descriptorCount = 1;
        writes[write_count].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        writes[write_count].pBufferInfo = &in_info;
        ++write_count;
        ctx->bound_image_input = input.buffer;
    }
    if (ctx->bound_image != output.image) {
        out_info.imageView = output.view;
        out_info.sampler = VK_NULL_HANDLE;
        out_info.imageLayout = VK_IMAGE_LAYOUT_GENERAL;
        writes[write_count].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[write_count].dstSet = ctx->image_descriptor_set;
        writes[write_count].dstBinding = 1;
        writes[write_count].descriptorCount = 1;
        writes[write_count].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
        writes[write_count].pImageInfo = &out_info;
        ++write_count;
        ctx->bound_image = output.image;
    }

    if (write_count != 0) {
        vkUpdateDescriptorSets(ctx->device, write_count, writes, 0, nullptr);
    }

    DV_CHECK(vkResetFences(ctx->device, 1, &ctx->fence), "vkResetFences(image)");
    DV_CHECK(vkResetCommandBuffer(ctx->command_buffer, 0), "vkResetCommandBuffer(image)");
    VkCommandBufferBeginInfo begin{};
    begin.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    DV_CHECK(vkBeginCommandBuffer(ctx->command_buffer, &begin), "vkBeginCommandBuffer(image)");
    vkCmdBindPipeline(ctx->command_buffer, VK_PIPELINE_BIND_POINT_COMPUTE, ctx->image_pipeline);
    vkCmdPushConstants(ctx->command_buffer, ctx->image_pipeline_layout, VK_SHADER_STAGE_COMPUTE_BIT,
                       0, sizeof(p), &p);
    vkCmdBindDescriptorSets(ctx->command_buffer, VK_PIPELINE_BIND_POINT_COMPUTE,
                            ctx->image_pipeline_layout, 0, 1, &ctx->image_descriptor_set, 0,
                            nullptr);
    uint32_t work_items = (p.flags & DV_FLAG_ISP) != 0u
                              ? p.out_width * p.out_height
                              : (p.in_width * p.in_height + 1u) / 2u;
    vkCmdDispatch(ctx->command_buffer, (work_items + 255u) / 256u, 1, 1);
    if (stats_out != nullptr) {
        record_stats_dispatch(ctx, input, p);
    }
    DV_CHECK(vkEndCommandBuffer(ctx->command_buffer), "vkEndCommandBuffer(image)");

    VkSubmitInfo submit_info{};
    submit_info.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    submit_info.commandBufferCount = 1;
    submit_info.pCommandBuffers = &ctx->command_buffer;
    DV_CHECK(vkQueueSubmit(ctx->queue, 1, &submit_info, ctx->fence), "vkQueueSubmit(image)");
    DV_CHECK(vkWaitForFences(ctx->device, 1, &ctx->fence, VK_TRUE, UINT64_MAX),
             "vkWaitForFences(image)");
    read_stats(ctx, stats_out);
    return true;
}

// One fused ISP dispatch with both ends as images: the camera AHB is sampled
// through its imported view and the display AHB is the storage image.
bool submit_isp_image(Context* ctx, const AhbInputImage& input, const Image& output,
                      const DvIspParams& p, DvStats* stats_out) {
    VkDescriptorImageInfo in_info{};
    in_info.imageView = input.image.view;
    in_info.imageLayout = VK_IMAGE_LAYOUT_SHADER_READ_ONLY_OPTIMAL;
    in_info.sampler = input.sampler;
    VkDescriptorImageInfo out_info{};
    out_info.imageView = output.view;
    out_info.sampler = VK_NULL_HANDLE;
    out_info.imageLayout = VK_IMAGE_LAYOUT_GENERAL;

    VkWriteDescriptorSet writes[2]{};
    writes[0].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
    writes[0].dstSet = ctx->isp_in_descriptor_set;
    writes[0].dstBinding = 0;
    writes[0].descriptorCount = 1;
    writes[0].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    writes[0].pImageInfo = &in_info;
    writes[1].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
    writes[1].dstSet = ctx->isp_in_descriptor_set;
    writes[1].dstBinding = 1;
    writes[1].descriptorCount = 1;
    writes[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
    writes[1].pImageInfo = &out_info;
    vkUpdateDescriptorSets(ctx->device, 2, writes, 0, nullptr);

    DV_CHECK(vkResetFences(ctx->device, 1, &ctx->fence), "vkResetFences(isp image)");
    DV_CHECK(vkResetCommandBuffer(ctx->command_buffer, 0), "vkResetCommandBuffer(isp image)");
    VkCommandBufferBeginInfo begin{};
    begin.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    DV_CHECK(vkBeginCommandBuffer(ctx->command_buffer, &begin),
             "vkBeginCommandBuffer(isp image)");
    vkCmdBindPipeline(ctx->command_buffer, VK_PIPELINE_BIND_POINT_COMPUTE, ctx->isp_in_pipeline);
    vkCmdPushConstants(ctx->command_buffer, ctx->isp_in_pipeline_layout,
                       VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(p), &p);
    vkCmdBindDescriptorSets(ctx->command_buffer, VK_PIPELINE_BIND_POINT_COMPUTE,
                            ctx->isp_in_pipeline_layout, 0, 1, &ctx->isp_in_descriptor_set, 0,
                            nullptr);
    uint32_t work_items = p.out_width * p.out_height;
    vkCmdDispatch(ctx->command_buffer, (work_items + 255u) / 256u, 1, 1);
    if (stats_out != nullptr) {
        record_stats_dispatch_image(ctx, input, p);
    }
    DV_CHECK(vkEndCommandBuffer(ctx->command_buffer), "vkEndCommandBuffer(isp image)");

    VkSubmitInfo submit_info{};
    submit_info.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    submit_info.commandBufferCount = 1;
    submit_info.pCommandBuffers = &ctx->command_buffer;
    const auto submit_t0 = DvClock::now();
    DV_CHECK(vkQueueSubmit(ctx->queue, 1, &submit_info, ctx->fence), "vkQueueSubmit(isp image)");
    DV_CHECK(vkWaitForFences(ctx->device, 1, &ctx->fence, VK_TRUE, UINT64_MAX),
             "vkWaitForFences(isp image)");
    const double submit_ms = dv_ms_since(submit_t0);
    read_stats(ctx, stats_out);
    ctx->isp_dispatches++;
    if (ctx->isp_dispatches == 1 || ctx->isp_dispatches % 100 == 0) {
        dv_log(DV_LOG_INFO,
               "direct_vulkan: isp dispatch=%llu rung=%u submit+fence=%.1f ms",
               (unsigned long long)ctx->isp_dispatches, ctx->regulated_rung, submit_ms);
    }
    return true;
}

bool submit_strided_image(Context* ctx, const Buffer& input, const Image& output,
                          const DvIspParams& p, DvStats* stats_out) {
    VkWriteDescriptorSet writes[2]{};
    VkDescriptorBufferInfo in_info{};
    VkDescriptorImageInfo out_info{};
    uint32_t write_count = 0;

    if (ctx->bound_image_input != input.buffer) {
        in_info.buffer = input.buffer;
        in_info.range = input.logical_size;
        writes[write_count].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[write_count].dstSet = ctx->image_descriptor_set;
        writes[write_count].dstBinding = 0;
        writes[write_count].descriptorCount = 1;
        writes[write_count].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        writes[write_count].pBufferInfo = &in_info;
        ++write_count;
        ctx->bound_image_input = input.buffer;
    }
    if (ctx->bound_image != output.image) {
        out_info.imageView = output.view;
        out_info.sampler = VK_NULL_HANDLE;
        out_info.imageLayout = VK_IMAGE_LAYOUT_GENERAL;
        writes[write_count].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[write_count].dstSet = ctx->image_descriptor_set;
        writes[write_count].dstBinding = 1;
        writes[write_count].descriptorCount = 1;
        writes[write_count].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
        writes[write_count].pImageInfo = &out_info;
        ++write_count;
        ctx->bound_image = output.image;
    }
    if (write_count != 0) {
        vkUpdateDescriptorSets(ctx->device, write_count, writes, 0, nullptr);
    }

    DV_CHECK(vkResetFences(ctx->device, 1, &ctx->fence), "vkResetFences(strided image)");
    DV_CHECK(vkResetCommandBuffer(ctx->command_buffer, 0), "vkResetCommandBuffer(strided image)");
    VkCommandBufferBeginInfo begin{};
    begin.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    DV_CHECK(vkBeginCommandBuffer(ctx->command_buffer, &begin),
             "vkBeginCommandBuffer(strided image)");
    vkCmdBindPipeline(ctx->command_buffer, VK_PIPELINE_BIND_POINT_COMPUTE,
                      ctx->strided_pipeline);
    vkCmdPushConstants(ctx->command_buffer, ctx->strided_pipeline_layout,
                       VK_SHADER_STAGE_COMPUTE_BIT, 0, sizeof(p), &p);
    vkCmdBindDescriptorSets(ctx->command_buffer, VK_PIPELINE_BIND_POINT_COMPUTE,
                            ctx->strided_pipeline_layout, 0, 1, &ctx->image_descriptor_set, 0,
                            nullptr);
    uint32_t work_items = (p.flags & DV_FLAG_ISP) != 0u
                              ? p.out_width * p.out_height
                              : p.in_width * p.in_height;
    vkCmdDispatch(ctx->command_buffer, (work_items + 255u) / 256u, 1, 1);
    if (stats_out != nullptr) {
        record_stats_dispatch(ctx, input, p);
    }
    DV_CHECK(vkEndCommandBuffer(ctx->command_buffer), "vkEndCommandBuffer(strided image)");

    VkSubmitInfo submit_info{};
    submit_info.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    submit_info.commandBufferCount = 1;
    submit_info.pCommandBuffers = &ctx->command_buffer;
    DV_CHECK(vkQueueSubmit(ctx->queue, 1, &submit_info, ctx->fence),
             "vkQueueSubmit(strided image)");
    DV_CHECK(vkWaitForFences(ctx->device, 1, &ctx->fence, VK_TRUE, UINT64_MAX),
             "vkWaitForFences(strided image)");
    read_stats(ctx, stats_out);
    return true;
}

bool submit(Context* ctx, const Buffer& input, const Buffer& output, const DvIspParams& p,
            DvStats* stats_out) {
    VkWriteDescriptorSet writes[2]{};
    uint32_t write_count = 0;
    VkDescriptorBufferInfo in_info{};
    VkDescriptorBufferInfo out_info{};

    if (ctx->bound_input != input.buffer) {
        in_info.buffer = input.buffer;
        in_info.range = input.logical_size;
        writes[write_count].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[write_count].dstSet = ctx->descriptor_set;
        writes[write_count].dstBinding = 0;
        writes[write_count].descriptorCount = 1;
        writes[write_count].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        writes[write_count].pBufferInfo = &in_info;
        ++write_count;
        ctx->bound_input = input.buffer;
    }
    if (ctx->bound_output != output.buffer) {
        out_info.buffer = output.buffer;
        out_info.range = output.logical_size;
        writes[write_count].sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        writes[write_count].dstSet = ctx->descriptor_set;
        writes[write_count].dstBinding = 1;
        writes[write_count].descriptorCount = 1;
        writes[write_count].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        writes[write_count].pBufferInfo = &out_info;
        ++write_count;
        ctx->bound_output = output.buffer;
    }
    if (write_count != 0) {
        vkUpdateDescriptorSets(ctx->device, write_count, writes, 0, nullptr);
    }

    DV_CHECK(vkResetFences(ctx->device, 1, &ctx->fence), "vkResetFences");
    DV_CHECK(vkResetCommandBuffer(ctx->command_buffer, 0), "vkResetCommandBuffer");

    VkCommandBufferBeginInfo begin{};
    begin.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_BEGIN_INFO;
    begin.flags = VK_COMMAND_BUFFER_USAGE_ONE_TIME_SUBMIT_BIT;
    DV_CHECK(vkBeginCommandBuffer(ctx->command_buffer, &begin), "vkBeginCommandBuffer");

    vkCmdBindPipeline(ctx->command_buffer, VK_PIPELINE_BIND_POINT_COMPUTE, ctx->pipeline);
    vkCmdPushConstants(ctx->command_buffer, ctx->pipeline_layout, VK_SHADER_STAGE_COMPUTE_BIT, 0,
                       sizeof(p), &p);
    vkCmdBindDescriptorSets(ctx->command_buffer, VK_PIPELINE_BIND_POINT_COMPUTE,
                            ctx->pipeline_layout, 0, 1, &ctx->descriptor_set, 0, nullptr);
    uint32_t work_items = (p.flags & DV_FLAG_ISP) != 0u
                              ? p.out_width * p.out_height
                              : (p.in_width * p.in_height + 1u) / 2u;
    vkCmdDispatch(ctx->command_buffer, (work_items + 255u) / 256u, 1, 1);
    if (stats_out != nullptr) {
        record_stats_dispatch(ctx, input, p);
    }
    DV_CHECK(vkEndCommandBuffer(ctx->command_buffer), "vkEndCommandBuffer");

    VkSubmitInfo submit_info{};
    submit_info.sType = VK_STRUCTURE_TYPE_SUBMIT_INFO;
    submit_info.commandBufferCount = 1;
    submit_info.pCommandBuffers = &ctx->command_buffer;
    DV_CHECK(vkQueueSubmit(ctx->queue, 1, &submit_info, ctx->fence), "vkQueueSubmit");
    DV_CHECK(vkWaitForFences(ctx->device, 1, &ctx->fence, VK_TRUE, UINT64_MAX),
             "vkWaitForFences");
    read_stats(ctx, stats_out);
    return true;
}

bool create_pipeline(Context* ctx) {
    VkShaderModuleCreateInfo shader_info{};
    shader_info.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
    shader_info.codeSize = RAW16_BGRA_SPV_LEN;
    shader_info.pCode = reinterpret_cast<const uint32_t*>(RAW16_BGRA_SPV);
    VkShaderModule shader = VK_NULL_HANDLE;
    if (vkCreateShaderModule(ctx->device, &shader_info, nullptr, &shader) != VK_SUCCESS) {
        return fail("vkCreateShaderModule failed");
    }

    VkDescriptorSetLayoutBinding bindings[3]{};
    bindings[0].binding = 0;
    bindings[0].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    bindings[0].descriptorCount = 1;
    bindings[0].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    bindings[1].binding = 1;
    bindings[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    bindings[1].descriptorCount = 1;
    bindings[1].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    bindings[2].binding = 2;
    bindings[2].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    bindings[2].descriptorCount = 1;
    bindings[2].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT; // binding 2: warp grid staging buffer
    VkDescriptorSetLayoutCreateInfo layout_info{};
    layout_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    layout_info.bindingCount = 3;
    layout_info.pBindings = bindings;
    if (vkCreateDescriptorSetLayout(ctx->device, &layout_info, nullptr, &ctx->descriptor_layout) !=
        VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkCreateDescriptorSetLayout failed");
    }

    VkDescriptorPoolSize pool_size{};
    pool_size.type = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    pool_size.descriptorCount = 3; // input, output, warp grid
    VkDescriptorPoolCreateInfo pool_info{};
    pool_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    pool_info.maxSets = 1;
    pool_info.poolSizeCount = 1;
    pool_info.pPoolSizes = &pool_size;
    if (vkCreateDescriptorPool(ctx->device, &pool_info, nullptr, &ctx->descriptor_pool) !=
        VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkCreateDescriptorPool failed");
    }
    VkDescriptorSetAllocateInfo alloc_info{};
    alloc_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    alloc_info.descriptorPool = ctx->descriptor_pool;
    alloc_info.descriptorSetCount = 1;
    alloc_info.pSetLayouts = &ctx->descriptor_layout;
    if (vkAllocateDescriptorSets(ctx->device, &alloc_info, &ctx->descriptor_set) != VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkAllocateDescriptorSets failed");
    }
    // Binding 2: the persistent warp-grid staging buffer (constant handle, its
    // payload is copied coherently per frame).
    {
        VkDescriptorBufferInfo grid_info{};
        grid_info.buffer = ctx->grid_buffer;
        grid_info.range = ctx->grid_size;
        VkWriteDescriptorSet grid_write{};
        grid_write.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        grid_write.dstSet = ctx->descriptor_set;
        grid_write.dstBinding = 2;
        grid_write.descriptorCount = 1;
        grid_write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        grid_write.pBufferInfo = &grid_info;
        vkUpdateDescriptorSets(ctx->device, 1, &grid_write, 0, nullptr);
    }

    VkPushConstantRange range{};
    range.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    range.offset = 0;
    range.size = sizeof(DvIspParams);
    VkPipelineLayoutCreateInfo pipeline_layout_info{};
    pipeline_layout_info.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    pipeline_layout_info.setLayoutCount = 1;
    pipeline_layout_info.pSetLayouts = &ctx->descriptor_layout;
    pipeline_layout_info.pushConstantRangeCount = 1;
    pipeline_layout_info.pPushConstantRanges = &range;
    if (vkCreatePipelineLayout(ctx->device, &pipeline_layout_info, nullptr, &ctx->pipeline_layout) !=
        VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkCreatePipelineLayout failed");
    }

    VkPipelineShaderStageCreateInfo stage{};
    stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    stage.module = shader;
    stage.pName = "main";
    VkComputePipelineCreateInfo pipeline_info{};
    pipeline_info.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
    pipeline_info.stage = stage;
    pipeline_info.layout = ctx->pipeline_layout;
    if (vkCreateComputePipelines(ctx->device, ctx->pipeline_cache, 1, &pipeline_info, nullptr,
                                 &ctx->pipeline) != VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkCreateComputePipelines failed");
    }
    vkDestroyShaderModule(ctx->device, shader, nullptr);
    return true;
}

bool create_image_pipeline(Context* ctx) {
    VkShaderModuleCreateInfo shader_info{};
    shader_info.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
    shader_info.codeSize = RAW16_BGRA_IMAGE_SPV_LEN;
    shader_info.pCode = reinterpret_cast<const uint32_t*>(RAW16_BGRA_IMAGE_SPV);
    VkShaderModule shader = VK_NULL_HANDLE;
    if (vkCreateShaderModule(ctx->device, &shader_info, nullptr, &shader) != VK_SUCCESS) {
        return fail("vkCreateShaderModule(image) failed");
    }

    VkDescriptorSetLayoutBinding bindings[3]{};
    bindings[0].binding = 0;
    bindings[0].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    bindings[0].descriptorCount = 1;
    bindings[0].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    bindings[1].binding = 1;
    bindings[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
    bindings[1].descriptorCount = 1;
    bindings[1].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    bindings[2].binding = 2;
    bindings[2].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    bindings[2].descriptorCount = 1;
    bindings[2].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT; // binding 2: warp grid staging buffer
    VkDescriptorSetLayoutCreateInfo layout_info{};
    layout_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    layout_info.bindingCount = 3;
    layout_info.pBindings = bindings;
    if (vkCreateDescriptorSetLayout(ctx->device, &layout_info, nullptr,
                                    &ctx->image_descriptor_layout) != VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkCreateDescriptorSetLayout(image) failed");
    }

    VkDescriptorPoolSize sizes[3]{};
    sizes[0].type = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    sizes[0].descriptorCount = 2; // input buffer + warp grid
    sizes[1].type = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
    sizes[1].descriptorCount = 1;
    VkDescriptorPoolCreateInfo pool_info{};
    pool_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    pool_info.maxSets = 1;
    pool_info.poolSizeCount = 2;
    pool_info.pPoolSizes = sizes;
    if (vkCreateDescriptorPool(ctx->device, &pool_info, nullptr,
                               &ctx->image_descriptor_pool) != VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkCreateDescriptorPool(image) failed");
    }
    VkDescriptorSetAllocateInfo alloc_info{};
    alloc_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    alloc_info.descriptorPool = ctx->image_descriptor_pool;
    alloc_info.descriptorSetCount = 1;
    alloc_info.pSetLayouts = &ctx->image_descriptor_layout;
    if (vkAllocateDescriptorSets(ctx->device, &alloc_info, &ctx->image_descriptor_set) !=
        VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkAllocateDescriptorSets(image) failed");
    }
    // Binding 2: the persistent warp-grid staging buffer (constant handle, its
    // payload is copied coherently per frame).
    {
        VkDescriptorBufferInfo grid_info{};
        grid_info.buffer = ctx->grid_buffer;
        grid_info.range = ctx->grid_size;
        VkWriteDescriptorSet grid_write{};
        grid_write.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        grid_write.dstSet = ctx->image_descriptor_set;
        grid_write.dstBinding = 2;
        grid_write.descriptorCount = 1;
        grid_write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        grid_write.pBufferInfo = &grid_info;
        vkUpdateDescriptorSets(ctx->device, 1, &grid_write, 0, nullptr);
    }

    VkPushConstantRange range{};
    range.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    range.offset = 0;
    range.size = sizeof(DvIspParams);
    VkPipelineLayoutCreateInfo pipeline_layout_info{};
    pipeline_layout_info.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    pipeline_layout_info.setLayoutCount = 1;
    pipeline_layout_info.pSetLayouts = &ctx->image_descriptor_layout;
    pipeline_layout_info.pushConstantRangeCount = 1;
    pipeline_layout_info.pPushConstantRanges = &range;
    if (vkCreatePipelineLayout(ctx->device, &pipeline_layout_info, nullptr,
                               &ctx->image_pipeline_layout) != VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkCreatePipelineLayout(image) failed");
    }

    VkPipelineShaderStageCreateInfo stage{};
    stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    stage.module = shader;
    stage.pName = "main";
    VkComputePipelineCreateInfo pipeline_info{};
    pipeline_info.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
    pipeline_info.stage = stage;
    pipeline_info.layout = ctx->image_pipeline_layout;
    if (vkCreateComputePipelines(ctx->device, ctx->pipeline_cache, 1, &pipeline_info, nullptr,
                                 &ctx->image_pipeline) != VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkCreateComputePipelines(image) failed");
    }
    vkDestroyShaderModule(ctx->device, shader, nullptr);
    return true;
}

bool create_strided_image_pipeline(Context* ctx) {
    VkShaderModuleCreateInfo shader_info{};
    shader_info.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
    shader_info.codeSize = RAW16_BGRA_STRIDED_SPV_LEN;
    shader_info.pCode = reinterpret_cast<const uint32_t*>(RAW16_BGRA_STRIDED_SPV);
    VkShaderModule shader = VK_NULL_HANDLE;
    if (vkCreateShaderModule(ctx->device, &shader_info, nullptr, &shader) != VK_SUCCESS) {
        return fail("vkCreateShaderModule(strided image) failed");
    }

    VkPushConstantRange range{};
    range.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    range.offset = 0;
    range.size = sizeof(DvIspParams);
    VkPipelineLayoutCreateInfo layout_info{};
    layout_info.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    layout_info.setLayoutCount = 1;
    layout_info.pSetLayouts = &ctx->image_descriptor_layout;
    layout_info.pushConstantRangeCount = 1;
    layout_info.pPushConstantRanges = &range;
    if (vkCreatePipelineLayout(ctx->device, &layout_info, nullptr,
                               &ctx->strided_pipeline_layout) != VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkCreatePipelineLayout(strided image) failed");
    }

    VkPipelineShaderStageCreateInfo stage{};
    stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    stage.module = shader;
    stage.pName = "main";
    VkComputePipelineCreateInfo pipeline_info{};
    pipeline_info.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
    pipeline_info.stage = stage;
    pipeline_info.layout = ctx->strided_pipeline_layout;
    if (vkCreateComputePipelines(ctx->device, ctx->pipeline_cache, 1, &pipeline_info, nullptr,
                                 &ctx->strided_pipeline) != VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkCreateComputePipelines(strided image) failed");
    }
    vkDestroyShaderModule(ctx->device, shader, nullptr);
    return true;
}

bool create_stats_pipeline(Context* ctx) {
    VkShaderModuleCreateInfo shader_info{};
    shader_info.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
    shader_info.codeSize = STATS_SPV_LEN;
    shader_info.pCode = reinterpret_cast<const uint32_t*>(STATS_SPV);
    VkShaderModule shader = VK_NULL_HANDLE;
    if (vkCreateShaderModule(ctx->device, &shader_info, nullptr, &shader) != VK_SUCCESS) {
        return fail("vkCreateShaderModule(stats) failed");
    }

    VkDescriptorSetLayoutBinding bindings[2]{};
    for (uint32_t i = 0; i < 2; ++i) {
        bindings[i].binding = i;
        bindings[i].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        bindings[i].descriptorCount = 1;
        bindings[i].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    }
    VkDescriptorSetLayoutCreateInfo layout_info{};
    layout_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    layout_info.bindingCount = 2;
    layout_info.pBindings = bindings;
    if (vkCreateDescriptorSetLayout(ctx->device, &layout_info, nullptr,
                                    &ctx->stats_descriptor_layout) != VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkCreateDescriptorSetLayout(stats) failed");
    }

    VkDescriptorPoolSize pool_size{};
    pool_size.type = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    pool_size.descriptorCount = 2;
    VkDescriptorPoolCreateInfo pool_info{};
    pool_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    pool_info.maxSets = 1;
    pool_info.poolSizeCount = 1;
    pool_info.pPoolSizes = &pool_size;
    if (vkCreateDescriptorPool(ctx->device, &pool_info, nullptr,
                               &ctx->stats_descriptor_pool) != VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkCreateDescriptorPool(stats) failed");
    }
    VkDescriptorSetAllocateInfo alloc_info{};
    alloc_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    alloc_info.descriptorPool = ctx->stats_descriptor_pool;
    alloc_info.descriptorSetCount = 1;
    alloc_info.pSetLayouts = &ctx->stats_descriptor_layout;
    if (vkAllocateDescriptorSets(ctx->device, &alloc_info, &ctx->stats_descriptor_set) !=
        VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkAllocateDescriptorSets(stats) failed");
    }

    VkPushConstantRange range{};
    range.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    range.offset = 0;
    range.size = sizeof(DvIspParams);
    VkPipelineLayoutCreateInfo pipeline_layout_info{};
    pipeline_layout_info.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    pipeline_layout_info.setLayoutCount = 1;
    pipeline_layout_info.pSetLayouts = &ctx->stats_descriptor_layout;
    pipeline_layout_info.pushConstantRangeCount = 1;
    pipeline_layout_info.pPushConstantRanges = &range;
    if (vkCreatePipelineLayout(ctx->device, &pipeline_layout_info, nullptr,
                               &ctx->stats_pipeline_layout) != VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkCreatePipelineLayout(stats) failed");
    }

    VkPipelineShaderStageCreateInfo stage{};
    stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    stage.module = shader;
    stage.pName = "main";
    VkComputePipelineCreateInfo pipeline_info{};
    pipeline_info.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
    pipeline_info.stage = stage;
    pipeline_info.layout = ctx->stats_pipeline_layout;
    if (vkCreateComputePipelines(ctx->device, ctx->pipeline_cache, 1, &pipeline_info, nullptr,
                                 &ctx->stats_pipeline) != VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkCreateComputePipelines(stats) failed");
    }
    vkDestroyShaderModule(ctx->device, shader, nullptr);
    return true;
}

// The image-input ISP: binding 0 is the sampled camera view, binding 1 the
// display storage image.
bool create_isp_in_pipeline(Context* ctx) {
    VkShaderModuleCreateInfo shader_info{};
    shader_info.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
    shader_info.codeSize = ISP_IMAGE_IN_SPV_LEN;
    shader_info.pCode = reinterpret_cast<const uint32_t*>(ISP_IMAGE_IN_SPV);
    VkShaderModule shader = VK_NULL_HANDLE;
    if (vkCreateShaderModule(ctx->device, &shader_info, nullptr, &shader) != VK_SUCCESS) {
        return fail("vkCreateShaderModule(isp image in) failed");
    }

    VkDescriptorSetLayoutBinding bindings[3]{};
    bindings[0].binding = 0;
    bindings[0].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    bindings[0].descriptorCount = 1;
    bindings[0].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    bindings[1].binding = 1;
    bindings[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
    bindings[1].descriptorCount = 1;
    bindings[1].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    bindings[2].binding = 2;
    bindings[2].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    bindings[2].descriptorCount = 1;
    bindings[2].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT; // binding 2: warp grid staging buffer
    VkDescriptorSetLayoutCreateInfo layout_info{};
    layout_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    layout_info.bindingCount = 3;
    layout_info.pBindings = bindings;
    if (vkCreateDescriptorSetLayout(ctx->device, &layout_info, nullptr,
                                    &ctx->isp_in_descriptor_layout) != VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkCreateDescriptorSetLayout(isp image in) failed");
    }

    VkDescriptorPoolSize sizes[3]{};
    sizes[0].type = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    sizes[0].descriptorCount = 1;
    sizes[1].type = VK_DESCRIPTOR_TYPE_STORAGE_IMAGE;
    sizes[1].descriptorCount = 1;
    sizes[2].type = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    sizes[2].descriptorCount = 1;
    VkDescriptorPoolCreateInfo pool_info{};
    pool_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    pool_info.maxSets = 1;
    pool_info.poolSizeCount = 3;
    pool_info.pPoolSizes = sizes;
    if (vkCreateDescriptorPool(ctx->device, &pool_info, nullptr,
                               &ctx->isp_in_descriptor_pool) != VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkCreateDescriptorPool(isp image in) failed");
    }
    VkDescriptorSetAllocateInfo alloc_info{};
    alloc_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    alloc_info.descriptorPool = ctx->isp_in_descriptor_pool;
    alloc_info.descriptorSetCount = 1;
    alloc_info.pSetLayouts = &ctx->isp_in_descriptor_layout;
    if (vkAllocateDescriptorSets(ctx->device, &alloc_info, &ctx->isp_in_descriptor_set) !=
        VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkAllocateDescriptorSets(isp image in) failed");
    }
    // Binding 2: the persistent warp-grid staging buffer (constant handle, its
    // payload is copied coherently per frame).
    {
        VkDescriptorBufferInfo grid_info{};
        grid_info.buffer = ctx->grid_buffer;
        grid_info.range = ctx->grid_size;
        VkWriteDescriptorSet grid_write{};
        grid_write.sType = VK_STRUCTURE_TYPE_WRITE_DESCRIPTOR_SET;
        grid_write.dstSet = ctx->isp_in_descriptor_set;
        grid_write.dstBinding = 2;
        grid_write.descriptorCount = 1;
        grid_write.descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
        grid_write.pBufferInfo = &grid_info;
        vkUpdateDescriptorSets(ctx->device, 1, &grid_write, 0, nullptr);
    }

    VkPushConstantRange range{};
    range.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    range.offset = 0;
    range.size = sizeof(DvIspParams);
    VkPipelineLayoutCreateInfo pipeline_layout_info{};
    pipeline_layout_info.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    pipeline_layout_info.setLayoutCount = 1;
    pipeline_layout_info.pSetLayouts = &ctx->isp_in_descriptor_layout;
    pipeline_layout_info.pushConstantRangeCount = 1;
    pipeline_layout_info.pPushConstantRanges = &range;
    if (vkCreatePipelineLayout(ctx->device, &pipeline_layout_info, nullptr,
                               &ctx->isp_in_pipeline_layout) != VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkCreatePipelineLayout(isp image in) failed");
    }

    VkPipelineShaderStageCreateInfo stage{};
    stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    stage.module = shader;
    stage.pName = "main";
    VkComputePipelineCreateInfo pipeline_info{};
    pipeline_info.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
    pipeline_info.stage = stage;
    pipeline_info.layout = ctx->isp_in_pipeline_layout;
    if (vkCreateComputePipelines(ctx->device, ctx->pipeline_cache, 1, &pipeline_info, nullptr,
                                 &ctx->isp_in_pipeline) != VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkCreateComputePipelines(isp image in) failed");
    }
    vkDestroyShaderModule(ctx->device, shader, nullptr);
    return true;
}

// The image-input statistics pass: binding 0 the sampled camera view, binding
// 1 the host-visible statistics buffer.
bool create_stats_in_pipeline(Context* ctx) {
    VkShaderModuleCreateInfo shader_info{};
    shader_info.sType = VK_STRUCTURE_TYPE_SHADER_MODULE_CREATE_INFO;
    shader_info.codeSize = STATS_IMAGE_IN_SPV_LEN;
    shader_info.pCode = reinterpret_cast<const uint32_t*>(STATS_IMAGE_IN_SPV);
    VkShaderModule shader = VK_NULL_HANDLE;
    if (vkCreateShaderModule(ctx->device, &shader_info, nullptr, &shader) != VK_SUCCESS) {
        return fail("vkCreateShaderModule(stats image in) failed");
    }

    VkDescriptorSetLayoutBinding bindings[2]{};
    bindings[0].binding = 0;
    bindings[0].descriptorType = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    bindings[0].descriptorCount = 1;
    bindings[0].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    bindings[1].binding = 1;
    bindings[1].descriptorType = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    bindings[1].descriptorCount = 1;
    bindings[1].stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    VkDescriptorSetLayoutCreateInfo layout_info{};
    layout_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_LAYOUT_CREATE_INFO;
    layout_info.bindingCount = 2;
    layout_info.pBindings = bindings;
    if (vkCreateDescriptorSetLayout(ctx->device, &layout_info, nullptr,
                                    &ctx->stats_in_descriptor_layout) != VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkCreateDescriptorSetLayout(stats image in) failed");
    }

    VkDescriptorPoolSize sizes[2]{};
    sizes[0].type = VK_DESCRIPTOR_TYPE_COMBINED_IMAGE_SAMPLER;
    sizes[0].descriptorCount = 1;
    sizes[1].type = VK_DESCRIPTOR_TYPE_STORAGE_BUFFER;
    sizes[1].descriptorCount = 1;
    VkDescriptorPoolCreateInfo pool_info{};
    pool_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_POOL_CREATE_INFO;
    pool_info.maxSets = 1;
    pool_info.poolSizeCount = 2;
    pool_info.pPoolSizes = sizes;
    if (vkCreateDescriptorPool(ctx->device, &pool_info, nullptr,
                               &ctx->stats_in_descriptor_pool) != VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkCreateDescriptorPool(stats image in) failed");
    }
    VkDescriptorSetAllocateInfo alloc_info{};
    alloc_info.sType = VK_STRUCTURE_TYPE_DESCRIPTOR_SET_ALLOCATE_INFO;
    alloc_info.descriptorPool = ctx->stats_in_descriptor_pool;
    alloc_info.descriptorSetCount = 1;
    alloc_info.pSetLayouts = &ctx->stats_in_descriptor_layout;
    if (vkAllocateDescriptorSets(ctx->device, &alloc_info, &ctx->stats_in_descriptor_set) !=
        VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkAllocateDescriptorSets(stats image in) failed");
    }

    VkPushConstantRange range{};
    range.stageFlags = VK_SHADER_STAGE_COMPUTE_BIT;
    range.offset = 0;
    range.size = sizeof(DvIspParams);
    VkPipelineLayoutCreateInfo pipeline_layout_info{};
    pipeline_layout_info.sType = VK_STRUCTURE_TYPE_PIPELINE_LAYOUT_CREATE_INFO;
    pipeline_layout_info.setLayoutCount = 1;
    pipeline_layout_info.pSetLayouts = &ctx->stats_in_descriptor_layout;
    pipeline_layout_info.pushConstantRangeCount = 1;
    pipeline_layout_info.pPushConstantRanges = &range;
    if (vkCreatePipelineLayout(ctx->device, &pipeline_layout_info, nullptr,
                               &ctx->stats_in_pipeline_layout) != VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkCreatePipelineLayout(stats image in) failed");
    }

    VkPipelineShaderStageCreateInfo stage{};
    stage.sType = VK_STRUCTURE_TYPE_PIPELINE_SHADER_STAGE_CREATE_INFO;
    stage.stage = VK_SHADER_STAGE_COMPUTE_BIT;
    stage.module = shader;
    stage.pName = "main";
    VkComputePipelineCreateInfo pipeline_info{};
    pipeline_info.sType = VK_STRUCTURE_TYPE_COMPUTE_PIPELINE_CREATE_INFO;
    pipeline_info.stage = stage;
    pipeline_info.layout = ctx->stats_in_pipeline_layout;
    if (vkCreateComputePipelines(ctx->device, ctx->pipeline_cache, 1, &pipeline_info, nullptr,
                                 &ctx->stats_in_pipeline) != VK_SUCCESS) {
        vkDestroyShaderModule(ctx->device, shader, nullptr);
        return fail("vkCreateComputePipelines(stats image in) failed");
    }
    vkDestroyShaderModule(ctx->device, shader, nullptr);
    return true;
}

bool create_stats_buffer(Context* ctx) {
    VkBufferCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
    info.size = DV_STATS_BYTES;
    info.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
    info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    DV_CHECK(vkCreateBuffer(ctx->device, &info, nullptr, &ctx->stats_buffer),
             "vkCreateBuffer(stats)");

    VkMemoryRequirements req{};
    vkGetBufferMemoryRequirements(ctx->device, ctx->stats_buffer, &req);
    VkPhysicalDeviceMemoryProperties mem_props{};
    vkGetPhysicalDeviceMemoryProperties(ctx->physical, &mem_props);
    const VkMemoryPropertyFlags want =
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    uint32_t chosen = UINT32_MAX;
    for (uint32_t i = 0; i < mem_props.memoryTypeCount; ++i) {
        if ((req.memoryTypeBits & (1u << i)) != 0 &&
            (mem_props.memoryTypes[i].propertyFlags & want) == want) {
            chosen = i;
            break;
        }
    }
    if (chosen == UINT32_MAX) {
        return fail("no host-visible coherent memory type for statistics");
    }
    VkMemoryAllocateInfo alloc{};
    alloc.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    alloc.allocationSize = req.size;
    alloc.memoryTypeIndex = chosen;
    DV_CHECK(vkAllocateMemory(ctx->device, &alloc, nullptr, &ctx->stats_memory),
             "vkAllocateMemory(stats)");
    DV_CHECK(vkBindBufferMemory(ctx->device, ctx->stats_buffer, ctx->stats_memory, 0),
             "vkBindBufferMemory(stats)");
    DV_CHECK(vkMapMemory(ctx->device, ctx->stats_memory, 0, DV_STATS_BYTES, 0, &ctx->stats_map),
             "vkMapMemory(stats)");
    return true;
}

// Persistent host-visible staging buffer for the per-frame warp grid: allocated
// once at context creation, reused (memcpy) every ISP dispatch. Bound to binding
// 2 of every ISP descriptor set. Layout: u32 grid_w, u32 grid_h, then
// grid_h * grid_w * 2 f32 (u, v) pairs in [-1, 1] over the input geometry.
// Host-coherent: no flush needed; every submit waits on its fence so the new
// grid is visible to the next dispatch. The grid is capped at DV_WARP_GRID_MAX_*
// pixels; frames exceeding it run without warp (nominal output) rather than
// sample a stale or out-of-range grid.
bool create_grid_buffer(Context* ctx) {
    constexpr uint32_t DV_WARP_GRID_MAX_W = 1920u;
    constexpr uint32_t DV_WARP_GRID_MAX_H = 1080u;
    constexpr uint32_t DV_WARP_GRID_MAX_PIXELS = DV_WARP_GRID_MAX_W * DV_WARP_GRID_MAX_H;
    // grid_w + grid_h header + grid_h * grid_w * 2 f32 samples.
    VkDeviceSize size = 2u * sizeof(uint32_t) + DV_WARP_GRID_MAX_PIXELS * 2u * sizeof(float);

    VkBufferCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
    info.size = size;
    info.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT;
    info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    if (vkCreateBuffer(ctx->device, &info, nullptr, &ctx->grid_buffer) != VK_SUCCESS) {
        return fail("vkCreateBuffer(warp grid staging) failed");
    }

    VkMemoryRequirements req{};
    vkGetBufferMemoryRequirements(ctx->device, ctx->grid_buffer, &req);
    VkPhysicalDeviceMemoryProperties mem_props{};
    vkGetPhysicalDeviceMemoryProperties(ctx->physical, &mem_props);
    const VkMemoryPropertyFlags want =
        VK_MEMORY_PROPERTY_HOST_VISIBLE_BIT | VK_MEMORY_PROPERTY_HOST_COHERENT_BIT;
    uint32_t chosen = UINT32_MAX;
    for (uint32_t i = 0; i < mem_props.memoryTypeCount; ++i) {
        if ((req.memoryTypeBits & (1u << i)) != 0 &&
            (mem_props.memoryTypes[i].propertyFlags & want) == want) {
            chosen = i;
            break;
        }
    }
    if (chosen == UINT32_MAX) {
        vkDestroyBuffer(ctx->device, ctx->grid_buffer, nullptr);
        ctx->grid_buffer = VK_NULL_HANDLE;
        return fail("no host-visible coherent memory type for warp grid staging");
    }
    VkMemoryAllocateInfo alloc{};
    alloc.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    alloc.allocationSize = req.size;
    alloc.memoryTypeIndex = chosen;
    if (vkAllocateMemory(ctx->device, &alloc, nullptr, &ctx->grid_memory) != VK_SUCCESS) {
        vkDestroyBuffer(ctx->device, ctx->grid_buffer, nullptr);
        ctx->grid_buffer = VK_NULL_HANDLE;
        return fail("vkAllocateMemory(warp grid staging) failed");
    }
    if (vkBindBufferMemory(ctx->device, ctx->grid_buffer, ctx->grid_memory, 0) != VK_SUCCESS) {
        vkFreeMemory(ctx->device, ctx->grid_memory, nullptr);
        ctx->grid_memory = VK_NULL_HANDLE;
        vkDestroyBuffer(ctx->device, ctx->grid_buffer, nullptr);
        ctx->grid_buffer = VK_NULL_HANDLE;
        return fail("vkBindBufferMemory(warp grid staging) failed");
    }
    if (vkMapMemory(ctx->device, ctx->grid_memory, 0, size, 0, &ctx->grid_map) != VK_SUCCESS) {
        vkFreeMemory(ctx->device, ctx->grid_memory, nullptr);
        ctx->grid_memory = VK_NULL_HANDLE;
        vkDestroyBuffer(ctx->device, ctx->grid_buffer, nullptr);
        ctx->grid_buffer = VK_NULL_HANDLE;
        return fail("vkMapMemory(warp grid staging) failed");
    }
    ctx->grid_size = size;
    return true;
}

// ── Guarded AHB import probe ─────────────────────────────────────────────
// `vkGetAndroidHardwareBufferPropertiesANDROID` segfaults inside some
// drivers (Mesa/freedreno: `vk_common_GetAndroidHardwareBufferPropertiesANDROID`
// (+0x98) for any buffer). The probe runs that exact query once with a
// crash guard installed: a synchronous SIGSEGV/SIGBUS raised on the probing
// thread inside the window is converted into a siglongjmp back to the probe
// site, and the guard is torn down afterwards. Faults on other threads — or
// outside the window — chain to the disposition that was installed before
// the probe, so unrelated crashes keep their normal behaviour.

struct ProbeGuard {
    sigjmp_buf jump;
    volatile sig_atomic_t active = 0;
    pthread_t owner{};
    struct sigaction old_segv {};
    struct sigaction old_bus {};
    stack_t old_stack {};
    bool had_stack = false;
    // SIGSTKSZ is not a compile-time constant on glibc >= 2.34.
    char stack[64 * 1024];
};

ProbeGuard g_probe;

void probe_signal_handler(int sig, siginfo_t* info, void* uctx) {
    if (g_probe.active && pthread_equal(pthread_self(), g_probe.owner)) {
        siglongjmp(g_probe.jump, 1);
    }
    // Not the probing thread: hand the fault back to whatever handled it
    // before the probe window opened.
    const struct sigaction& old = (sig == SIGSEGV) ? g_probe.old_segv : g_probe.old_bus;
    if ((old.sa_flags & SA_SIGINFO) != 0 && old.sa_sigaction != nullptr) {
        old.sa_sigaction(sig, info, uctx);
        return;
    }
    if (old.sa_handler != SIG_DFL && old.sa_handler != SIG_IGN) {
        old.sa_handler(sig);
        return;
    }
    sigaction(sig, &old, nullptr);
    raise(sig);
}

// Installs the crash guard for the lifetime of one probe.
class ProbeScope {
public:
    ProbeScope() {
        if (g_probe.active != 0) {
            return;
        }
        g_probe.owner = pthread_self();
        struct sigaction sa {};
        sa.sa_sigaction = probe_signal_handler;
        sigemptyset(&sa.sa_mask);
        sa.sa_flags = SA_SIGINFO | SA_ONSTACK;
        if (sigaction(SIGSEGV, &sa, &g_probe.old_segv) != 0) {
            return;
        }
        if (sigaction(SIGBUS, &sa, &g_probe.old_bus) != 0) {
            sigaction(SIGSEGV, &g_probe.old_segv, nullptr);
            return;
        }
        stack_t ss {};
        ss.ss_sp = g_probe.stack;
        ss.ss_size = sizeof(g_probe.stack);
        g_probe.had_stack = sigaltstack(&ss, &g_probe.old_stack) == 0;
        g_probe.active = 1;
        ok_ = true;
    }
    ~ProbeScope() {
        if (!ok_) {
            return;
        }
        g_probe.active = 0;
        sigaction(SIGSEGV, &g_probe.old_segv, nullptr);
        sigaction(SIGBUS, &g_probe.old_bus, nullptr);
        if (g_probe.had_stack) {
            sigaltstack(&g_probe.old_stack, nullptr);
        } else {
            stack_t disable {};
            disable.ss_flags = SS_DISABLE;
            sigaltstack(&disable, nullptr);
        }
    }
    ProbeScope(const ProbeScope&) = delete;
    ProbeScope& operator=(const ProbeScope&) = delete;
    bool ok() const { return ok_; }

private:
    bool ok_ = false;
};

// Params for the legacy grey preview: no ISP stage, geometry equal to the
// input, and `mode` mapped onto the shader's preview bit.
DvIspParams preview_params(uint32_t width, uint32_t height, uint32_t mode,
                           uint32_t stride_bytes) {
    DvIspParams p{};
    p.in_width = width;
    p.in_height = height;
    p.out_width = width;
    p.out_height = height;
    p.flags = mode != 0u ? DV_FLAG_AVERAGE : 0u;
    p.config_y = 0;
    p.input_stride_bytes = stride_bytes;
    p.sensor_max = 1023.0f;
    p.wb[0] = p.wb[1] = p.wb[2] = p.wb[3] = 1.0f;
    p.ccm[0] = p.ccm[4] = p.ccm[8] = 1.0f;
    p.gamma = 1.0f;
    p.contrast = 1.0f;
    p.saturation = 1.0f;
    return p;
}

bool check_isp_params(const DvIspParams* p) {
    if (p == nullptr) {
        return fail("null direct Vulkan ISP parameters");
    }
    if (p->in_width == 0 || p->in_height == 0 || p->out_width == 0 || p->out_height == 0) {
        return fail("zero geometry in direct Vulkan ISP parameters");
    }
    return true;
}

} // namespace

extern "C" {

const char* dv_last_error(void) {
    return g_last_error.c_str();
}

void dv_context_destroy(void* handle) {
    auto* ctx = static_cast<Context*>(handle);
    if (!ctx) {
        return;
    }
    if (ctx->device != VK_NULL_HANDLE) {
        if (ctx->fence != VK_NULL_HANDLE) {
            // `submit*()` always waits before returning, and a context that
            // never dispatched leaves the fence unsignaled — an unconditional
            // `vkWaitForFences(UINT64_MAX)` would hang. Wait only when work is
            // actually in flight.
            if (vkGetFenceStatus(ctx->device, ctx->fence) == VK_NOT_READY) {
                vkWaitForFences(ctx->device, 1, &ctx->fence, VK_TRUE, UINT64_MAX);
            }
        }
        for (auto& entry : ctx->ahb_cache) {
            destroy_buffer(ctx, &entry.buffer);
        }
        ctx->ahb_cache.clear();
        for (auto& entry : ctx->fd_cache) {
            destroy_buffer(ctx, &entry.buffer);
        }
        ctx->fd_cache.clear();
        for (auto& entry : ctx->image_cache) {
            destroy_image(ctx, &entry.image);
        }
        ctx->image_cache.clear();
        for (auto& entry : ctx->input_image_cache) {
            destroy_input_image(ctx, &entry);
        }
        ctx->input_image_cache.clear();
        if (ctx->regulated_sampler != VK_NULL_HANDLE) {
            vkDestroySampler(ctx->device, ctx->regulated_sampler, nullptr);
            ctx->regulated_sampler = VK_NULL_HANDLE;
        }
        destroy_image(ctx, &ctx->regulated_image);
        if (ctx->cpu_staging_map != nullptr) {
            vkUnmapMemory(ctx->device, ctx->cpu_staging.memory);
            ctx->cpu_staging_map = nullptr;
        }
        destroy_buffer(ctx, &ctx->cpu_staging);
        if (ctx->repack_pipeline != VK_NULL_HANDLE) {
            vkDestroyPipeline(ctx->device, ctx->repack_pipeline, nullptr);
        }
        if (ctx->repack_pipeline_layout != VK_NULL_HANDLE) {
            vkDestroyPipelineLayout(ctx->device, ctx->repack_pipeline_layout, nullptr);
        }
        if (ctx->repack_pool != VK_NULL_HANDLE) {
            vkDestroyDescriptorPool(ctx->device, ctx->repack_pool, nullptr);
        }
        if (ctx->repack_layout != VK_NULL_HANDLE) {
            vkDestroyDescriptorSetLayout(ctx->device, ctx->repack_layout, nullptr);
        }
        if (ctx->isp_in_pipeline != VK_NULL_HANDLE) {
            vkDestroyPipeline(ctx->device, ctx->isp_in_pipeline, nullptr);
        }
        if (ctx->isp_in_pipeline_layout != VK_NULL_HANDLE) {
            vkDestroyPipelineLayout(ctx->device, ctx->isp_in_pipeline_layout, nullptr);
        }
        if (ctx->isp_in_descriptor_pool != VK_NULL_HANDLE) {
            vkDestroyDescriptorPool(ctx->device, ctx->isp_in_descriptor_pool, nullptr);
        }
        if (ctx->isp_in_descriptor_layout != VK_NULL_HANDLE) {
            vkDestroyDescriptorSetLayout(ctx->device, ctx->isp_in_descriptor_layout, nullptr);
        }
        if (ctx->stats_in_pipeline != VK_NULL_HANDLE) {
            vkDestroyPipeline(ctx->device, ctx->stats_in_pipeline, nullptr);
        }
        if (ctx->stats_in_pipeline_layout != VK_NULL_HANDLE) {
            vkDestroyPipelineLayout(ctx->device, ctx->stats_in_pipeline_layout, nullptr);
        }
        if (ctx->stats_in_descriptor_pool != VK_NULL_HANDLE) {
            vkDestroyDescriptorPool(ctx->device, ctx->stats_in_descriptor_pool, nullptr);
        }
        if (ctx->stats_in_descriptor_layout != VK_NULL_HANDLE) {
            vkDestroyDescriptorSetLayout(ctx->device, ctx->stats_in_descriptor_layout, nullptr);
        }
        if (ctx->image_pipeline != VK_NULL_HANDLE) {
            vkDestroyPipeline(ctx->device, ctx->image_pipeline, nullptr);
        }
        if (ctx->image_pipeline_layout != VK_NULL_HANDLE) {
            vkDestroyPipelineLayout(ctx->device, ctx->image_pipeline_layout, nullptr);
        }
        if (ctx->strided_pipeline != VK_NULL_HANDLE) {
            vkDestroyPipeline(ctx->device, ctx->strided_pipeline, nullptr);
        }
        if (ctx->strided_pipeline_layout != VK_NULL_HANDLE) {
            vkDestroyPipelineLayout(ctx->device, ctx->strided_pipeline_layout, nullptr);
        }
        if (ctx->image_descriptor_pool != VK_NULL_HANDLE) {
            vkDestroyDescriptorPool(ctx->device, ctx->image_descriptor_pool, nullptr);
        }
        if (ctx->image_descriptor_layout != VK_NULL_HANDLE) {
            vkDestroyDescriptorSetLayout(ctx->device, ctx->image_descriptor_layout, nullptr);
        }
        if (ctx->fence != VK_NULL_HANDLE) {
            vkDestroyFence(ctx->device, ctx->fence, nullptr);
        }
        if (ctx->pipeline != VK_NULL_HANDLE) {
            vkDestroyPipeline(ctx->device, ctx->pipeline, nullptr);
        }
        if (ctx->pipeline_layout != VK_NULL_HANDLE) {
            vkDestroyPipelineLayout(ctx->device, ctx->pipeline_layout, nullptr);
        }
        if (ctx->descriptor_pool != VK_NULL_HANDLE) {
            vkDestroyDescriptorPool(ctx->device, ctx->descriptor_pool, nullptr);
        }
        if (ctx->descriptor_layout != VK_NULL_HANDLE) {
            vkDestroyDescriptorSetLayout(ctx->device, ctx->descriptor_layout, nullptr);
        }
        if (ctx->stats_map != nullptr) {
            vkUnmapMemory(ctx->device, ctx->stats_memory);
            ctx->stats_map = nullptr;
        }
        if (ctx->stats_pipeline != VK_NULL_HANDLE) {
            vkDestroyPipeline(ctx->device, ctx->stats_pipeline, nullptr);
        }
        if (ctx->stats_pipeline_layout != VK_NULL_HANDLE) {
            vkDestroyPipelineLayout(ctx->device, ctx->stats_pipeline_layout, nullptr);
        }
        if (ctx->stats_descriptor_pool != VK_NULL_HANDLE) {
            vkDestroyDescriptorPool(ctx->device, ctx->stats_descriptor_pool, nullptr);
        }
        if (ctx->stats_descriptor_layout != VK_NULL_HANDLE) {
            vkDestroyDescriptorSetLayout(ctx->device, ctx->stats_descriptor_layout, nullptr);
        }
        if (ctx->stats_buffer != VK_NULL_HANDLE) {
            vkDestroyBuffer(ctx->device, ctx->stats_buffer, nullptr);
        }
        if (ctx->stats_memory != VK_NULL_HANDLE) {
            vkFreeMemory(ctx->device, ctx->stats_memory, nullptr);
        }
        if (ctx->grid_map != nullptr) {
            vkUnmapMemory(ctx->device, ctx->grid_memory);
            ctx->grid_map = nullptr;
        }
        if (ctx->grid_buffer != VK_NULL_HANDLE) {
            vkDestroyBuffer(ctx->device, ctx->grid_buffer, nullptr);
            ctx->grid_buffer = VK_NULL_HANDLE;
        }
        if (ctx->grid_memory != VK_NULL_HANDLE) {
            vkFreeMemory(ctx->device, ctx->grid_memory, nullptr);
            ctx->grid_memory = VK_NULL_HANDLE;
        }
        if (ctx->command_pool != VK_NULL_HANDLE) {
            vkDestroyCommandPool(ctx->device, ctx->command_pool, nullptr);
        }
        if (ctx->pipeline_cache != VK_NULL_HANDLE) {
            vkDestroyPipelineCache(ctx->device, ctx->pipeline_cache, nullptr);
        }
        vkDestroyDevice(ctx->device, nullptr);
    }
    if (ctx->instance != VK_NULL_HANDLE) {
        vkDestroyInstance(ctx->instance, nullptr);
    }
    delete ctx;
}

void* dv_context_create(const char* cache_path) {
    g_last_error.clear();
    auto* ctx = new Context();
    // The Rust side resolves the path (env override, then the app's private
    // pipeline-cache dir); the literal is only for a caller that passes none.
    const char* resolved_cache_path =
        (cache_path != nullptr && cache_path[0] != '\0')
            ? cache_path
            : "/sdcard/download/softisp-dv-pipeline-cache.bin";
    Clock::time_point total_start = Clock::now();
    Clock::time_point step_start = Clock::now();

    uint32_t api_version = VK_API_VERSION_1_0;
    auto enumerate_version = reinterpret_cast<PFN_vkEnumerateInstanceVersion>(
        vkGetInstanceProcAddr(nullptr, "vkEnumerateInstanceVersion"));
    if (enumerate_version != nullptr && enumerate_version(&api_version) != VK_SUCCESS) {
        api_version = VK_API_VERSION_1_0;
    }

    VkApplicationInfo app{};
    app.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
    app.pApplicationName = "softisp-direct-vulkan";
    app.applicationVersion = 1;
    app.pEngineName = "softisp";
    app.engineVersion = 1;
    app.apiVersion = api_version;

    std::vector<VkExtensionProperties> instance_props;
    uint32_t instance_extension_count = 0;
    vkEnumerateInstanceExtensionProperties(nullptr, &instance_extension_count, nullptr);
    instance_props.resize(instance_extension_count);
    vkEnumerateInstanceExtensionProperties(nullptr, &instance_extension_count,
                                           instance_props.data());
    auto has_instance_extension = [&instance_props](const char* name) {
        return std::any_of(instance_props.begin(), instance_props.end(),
                           [name](const VkExtensionProperties& p) {
                               return std::strcmp(p.extensionName, name) == 0;
                           });
    };
    std::vector<const char*> instance_extensions;
    if (has_instance_extension(VK_KHR_GET_PHYSICAL_DEVICE_PROPERTIES_2_EXTENSION_NAME)) {
        instance_extensions.push_back(VK_KHR_GET_PHYSICAL_DEVICE_PROPERTIES_2_EXTENSION_NAME);
    }
    if (has_instance_extension(VK_KHR_EXTERNAL_MEMORY_CAPABILITIES_EXTENSION_NAME)) {
        instance_extensions.push_back(VK_KHR_EXTERNAL_MEMORY_CAPABILITIES_EXTENSION_NAME);
    }
    VkInstanceCreateFlags instance_flags = 0;
    if (has_instance_extension(VK_KHR_PORTABILITY_ENUMERATION_EXTENSION_NAME)) {
        instance_extensions.push_back(VK_KHR_PORTABILITY_ENUMERATION_EXTENSION_NAME);
        instance_flags |= VK_INSTANCE_CREATE_ENUMERATE_PORTABILITY_BIT_KHR;
    }

    VkInstanceCreateInfo instance_info{};
    instance_info.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
    instance_info.flags = instance_flags;
    instance_info.pApplicationInfo = &app;
    instance_info.enabledExtensionCount = (uint32_t)instance_extensions.size();
    instance_info.ppEnabledExtensionNames =
        instance_extensions.empty() ? nullptr : instance_extensions.data();
    if (vkCreateInstance(&instance_info, nullptr, &ctx->instance) != VK_SUCCESS) {
        fail("vkCreateInstance failed");
        delete ctx;
        return nullptr;
    }

    uint32_t device_count = 0;
    vkEnumeratePhysicalDevices(ctx->instance, &device_count, nullptr);
    std::vector<VkPhysicalDevice> devices(device_count);
    vkEnumeratePhysicalDevices(ctx->instance, &device_count, devices.data());
    uint32_t best_score = 0;
    for (VkPhysicalDevice device : devices) {
        uint32_t score = device_score(device);
        if (score > best_score) {
            best_score = score;
            ctx->physical = device;
        }
    }
    if (ctx->physical == VK_NULL_HANDLE) {
        fail("no Vulkan device with external memory and a compute queue");
        vkDestroyInstance(ctx->instance, nullptr);
        delete ctx;
        return nullptr;
    }
    ctx->queue_family = compute_queue_family(ctx->physical);
    VkPhysicalDeviceProperties physical_props{};
    vkGetPhysicalDeviceProperties(ctx->physical, &physical_props);
    snprintf(ctx->driver, sizeof(ctx->driver), "%s", physical_props.deviceName);
    ctx->ahb_supported = true;
    long long instance_ms = ms_since(step_start);
    step_start = Clock::now();

    std::vector<const char*> enabled;
    for (const char* name : required_device_extensions) {
        enabled.push_back(name);
    }
    if (has_device_extension(ctx->physical,
                             VK_ANDROID_EXTERNAL_MEMORY_ANDROID_HARDWARE_BUFFER_EXTENSION_NAME)) {
        enabled.push_back(VK_ANDROID_EXTERNAL_MEMORY_ANDROID_HARDWARE_BUFFER_EXTENSION_NAME);
    }
    if (has_device_extension(ctx->physical, VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME)) {
        enabled.push_back(VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME);
    }
    if (has_device_extension(ctx->physical, VK_EXT_EXTERNAL_MEMORY_DMA_BUF_EXTENSION_NAME)) {
        enabled.push_back(VK_EXT_EXTERNAL_MEMORY_DMA_BUF_EXTENSION_NAME);
    }
    // Sampler YCbCr conversion is core in Vulkan 1.1; on a 1.0 driver the
    // external-format AHB input needs the extension enabled to create its
    // sampler conversion.
    if (has_device_extension(ctx->physical, VK_KHR_SAMPLER_YCBCR_CONVERSION_EXTENSION_NAME)) {
        enabled.push_back(VK_KHR_SAMPLER_YCBCR_CONVERSION_EXTENSION_NAME);
    }
    if (has_device_extension(ctx->physical, "VK_KHR_maintenance1")) {
        enabled.push_back("VK_KHR_maintenance1");
    }
    if (has_device_extension(ctx->physical, "VK_KHR_portability_subset")) {
        enabled.push_back("VK_KHR_portability_subset");
    }

    float priority = 1.0f;
    VkDeviceQueueCreateInfo queue_info{};
    queue_info.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
    queue_info.queueFamilyIndex = ctx->queue_family;
    queue_info.queueCount = 1;
    queue_info.pQueuePriorities = &priority;

    VkDeviceCreateInfo device_info{};
    device_info.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
    device_info.queueCreateInfoCount = 1;
    device_info.pQueueCreateInfos = &queue_info;
    device_info.enabledExtensionCount = (uint32_t)enabled.size();
    device_info.ppEnabledExtensionNames = enabled.data();
    if (vkCreateDevice(ctx->physical, &device_info, nullptr, &ctx->device) != VK_SUCCESS) {
        fail("vkCreateDevice failed");
        vkDestroyInstance(ctx->instance, nullptr);
        delete ctx;
        return nullptr;
    }
    vkGetDeviceQueue(ctx->device, ctx->queue_family, 0, &ctx->queue);
    long long device_ms = ms_since(step_start);

    ctx->get_ahb_properties = reinterpret_cast<PFN_vkGetAndroidHardwareBufferPropertiesANDROID>(
        vkGetDeviceProcAddr(ctx->device, "vkGetAndroidHardwareBufferPropertiesANDROID"));
    // AHB import is decided by a guarded runtime probe
    // (dv_ahb_import_probe), not by a switch: this device's Mesa/freedreno
    // build exposes `vkGetAndroidHardwareBufferPropertiesANDROID` but
    // segfaults inside `vk_common_GetAndroidHardwareBufferPropertiesANDROID`
    // (+0x98) for any buffer, so the entry point alone must not enable the
    // path. Until the probe runs, the reason below stays visible in the
    // profile summary.
    ctx->ahb_supported = ctx->get_ahb_properties != nullptr;
    snprintf(ctx->ahb_reason, sizeof(ctx->ahb_reason), "%s",
             ctx->ahb_supported ? "probe not run" : "no AHB entry point");
    ctx->get_fd_properties = reinterpret_cast<PFN_vkGetMemoryFdPropertiesKHR>(
        vkGetDeviceProcAddr(ctx->device, "vkGetMemoryFdPropertiesKHR"));
    ctx->get_buffer_requirements2 = reinterpret_cast<PFN_vkGetBufferMemoryRequirements2KHR>(
        vkGetDeviceProcAddr(ctx->device, "vkGetBufferMemoryRequirements2KHR"));
    ctx->dma_ext = has_device_extension(ctx->physical,
                                        VK_EXT_EXTERNAL_MEMORY_DMA_BUF_EXTENSION_NAME);
    ctx->dma_fd_props = ctx->get_fd_properties != nullptr;
    ctx->dma_req2 = ctx->get_buffer_requirements2 != nullptr;
    ctx->dma_buf_supported = ctx->dma_ext && ctx->dma_fd_props && ctx->dma_req2;
    ctx->fd_supported = ctx->dma_buf_supported;
    ctx->fd_handle_type = VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT;
    ctx->get_image_memory_requirements2 = reinterpret_cast<PFN_vkGetImageMemoryRequirements2KHR>(
        vkGetDeviceProcAddr(ctx->device, "vkGetImageMemoryRequirements2KHR"));
    ctx->bind_image_memory2 = reinterpret_cast<PFN_vkBindImageMemory2KHR>(
        vkGetDeviceProcAddr(ctx->device, "vkBindImageMemory2KHR"));
    // Core 1.1 names first, the KHR extension names second: Android drivers
    // are a mix of both.
    auto create_conversion = reinterpret_cast<PFN_vkCreateSamplerYcbcrConversion>(
        vkGetDeviceProcAddr(ctx->device, "vkCreateSamplerYcbcrConversion"));
    if (create_conversion == nullptr) {
        create_conversion = reinterpret_cast<PFN_vkCreateSamplerYcbcrConversion>(
            vkGetDeviceProcAddr(ctx->device, "vkCreateSamplerYcbcrConversionKHR"));
    }
    ctx->create_ycbcr_conversion = create_conversion;
    auto destroy_conversion = reinterpret_cast<PFN_vkDestroySamplerYcbcrConversion>(
        vkGetDeviceProcAddr(ctx->device, "vkDestroySamplerYcbcrConversion"));
    if (destroy_conversion == nullptr) {
        destroy_conversion = reinterpret_cast<PFN_vkDestroySamplerYcbcrConversion>(
            vkGetDeviceProcAddr(ctx->device, "vkDestroySamplerYcbcrConversionKHR"));
    }
    ctx->destroy_ycbcr_conversion = destroy_conversion;

    step_start = Clock::now();
    ctx->pipeline_cache = create_pipeline_cache(ctx->device, resolved_cache_path,
                                                ctx->cache_note, sizeof(ctx->cache_note));
    long long cache_ms = ms_since(step_start);

    // One timer per vkCreateComputePipelines so the next device run splits the
    // cost between instance/device setup and the shader compiler.
    long long pipe_ms[6] = {};
    bool ok = create_grid_buffer(ctx);
    if (ok) {
        step_start = Clock::now();
        ok = create_pipeline(ctx);
        pipe_ms[0] = ms_since(step_start);
    }
    if (ok) {
        step_start = Clock::now();
        ok = create_image_pipeline(ctx);
        pipe_ms[1] = ms_since(step_start);
    }
    if (ok) {
        step_start = Clock::now();
        ok = create_strided_image_pipeline(ctx);
        pipe_ms[2] = ms_since(step_start);
    }
    if (ok) {
        step_start = Clock::now();
        ok = create_stats_pipeline(ctx);
        pipe_ms[3] = ms_since(step_start);
    }
    if (ok) {
        step_start = Clock::now();
        ok = create_isp_in_pipeline(ctx);
        pipe_ms[4] = ms_since(step_start);
    }
    if (ok) {
        step_start = Clock::now();
        ok = create_stats_in_pipeline(ctx);
        pipe_ms[5] = ms_since(step_start);
    }
    if (ok) {
        ok = create_stats_buffer(ctx);
    }
    if (!ok) {
        dv_context_destroy(ctx);
        return nullptr;
    }
    step_start = Clock::now();
    save_pipeline_cache(ctx->device, ctx->pipeline_cache, resolved_cache_path, ctx->cache_note,
                        sizeof(ctx->cache_note));
    long long save_ms = ms_since(step_start);

    VkCommandPoolCreateInfo command_pool_info{};
    command_pool_info.sType = VK_STRUCTURE_TYPE_COMMAND_POOL_CREATE_INFO;
    command_pool_info.flags = VK_COMMAND_POOL_CREATE_RESET_COMMAND_BUFFER_BIT;
    command_pool_info.queueFamilyIndex = ctx->queue_family;
    if (vkCreateCommandPool(ctx->device, &command_pool_info, nullptr, &ctx->command_pool) !=
        VK_SUCCESS) {
        fail("vkCreateCommandPool failed");
        dv_context_destroy(ctx);
        return nullptr;
    }
    VkCommandBufferAllocateInfo command_info{};
    command_info.sType = VK_STRUCTURE_TYPE_COMMAND_BUFFER_ALLOCATE_INFO;
    command_info.commandPool = ctx->command_pool;
    command_info.level = VK_COMMAND_BUFFER_LEVEL_PRIMARY;
    command_info.commandBufferCount = 1;
    if (vkAllocateCommandBuffers(ctx->device, &command_info, &ctx->command_buffer) != VK_SUCCESS) {
        fail("vkAllocateCommandBuffers failed");
        dv_context_destroy(ctx);
        return nullptr;
    }

    VkFenceCreateInfo fence_info{};
    fence_info.sType = VK_STRUCTURE_TYPE_FENCE_CREATE_INFO;
    fence_info.flags = VK_FENCE_CREATE_SIGNALED_BIT;
    if (vkCreateFence(ctx->device, &fence_info, nullptr, &ctx->fence) != VK_SUCCESS) {
        fail("vkCreateFence failed");
        dv_context_destroy(ctx);
        return nullptr;
    }

    snprintf(ctx->timings, sizeof(ctx->timings),
             "create: instance=%lldms device=%lldms cache=%s(%lldms) raw16=%lldms "
             "image=%lldms strided=%lldms stats=%lldms isp_in=%lldms stats_in=%lldms "
             "save=%lldms total=%lldms",
             instance_ms, device_ms, ctx->cache_note, cache_ms, pipe_ms[0], pipe_ms[1],
             pipe_ms[2], pipe_ms[3], pipe_ms[4], pipe_ms[5], save_ms, ms_since(total_start));
    return ctx;
}

int dv_run_ahb(void* handle, void* input_ahb, size_t input_len, void* output_ahb,
               size_t output_len, uint32_t width, uint32_t height, uint32_t mode) {
    g_last_error.clear();
    auto* ctx = static_cast<Context*>(handle);
    if (!ctx || !ctx->device) {
        fail("null direct Vulkan context");
        return -1;
    }
    VkDeviceSize need_in = ((VkDeviceSize)width * height + 1u) / 2u * 4u;
    VkDeviceSize need_out = (VkDeviceSize)width * height * 4u;
    if (!input_ahb || !output_ahb || input_len < (size_t)need_in ||
        output_len < (size_t)need_out) {
        fail("AHB too small: in=%zu need=%llu out=%zu need=%llu", input_len,
             (unsigned long long)need_in, output_len, (unsigned long long)need_out);
        return -1;
    }

    Buffer* input = get_ahb_buffer(ctx, input_ahb, need_in);
    if (input == nullptr) {
        return -1;
    }
    Buffer* output = get_ahb_buffer(ctx, output_ahb, need_out);
    if (output == nullptr) {
        return -1;
    }
    DvIspParams p = preview_params(width, height, mode, width * 2u);
    if (!submit(ctx, *input, *output, p, nullptr)) {
        return -1;
    }
    return 0;
}

// ISP variant of dv_run_ahb: `params` carries the fused-profile stage
// parameters and the output geometry.
int dv_run_ahb_isp(void* handle, void* input_ahb, size_t input_len, void* output_ahb,
                   size_t output_len, const DvIspParams* params, const float* grid,
                   uint32_t grid_w, uint32_t grid_h, DvStats* stats) {
    g_last_error.clear();
    auto* ctx = static_cast<Context*>(handle);
    if (!ctx || !ctx->device) {
        fail("null direct Vulkan context");
        return -1;
    }
    if (!check_isp_params(params)) {
        return -1;
    }
    // The camera plane may be row-padded even when it is imported as an AHB.
    AhbLayout desc{};
    const bool have_layout =
        ahb_layout(input_ahb, &desc) && desc.stride >= params->in_width;
    const uint32_t stride_bytes =
        have_layout ? desc.stride * 2u : params->in_width * 2u;
    VkDeviceSize need_in = (VkDeviceSize)stride_bytes * params->in_height;
    VkDeviceSize need_out = (VkDeviceSize)params->out_width * params->out_height * 4u;
    if (!input_ahb || !output_ahb || input_len < (size_t)need_in ||
        output_len < (size_t)need_out) {
        fail("AHB too small for ISP run: in=%zu need=%llu out=%zu need=%llu", input_len,
             (unsigned long long)need_in, output_len, (unsigned long long)need_out);
        return -1;
    }
    Buffer* input = get_ahb_buffer(ctx, input_ahb, need_in);
    if (input == nullptr) {
        return -1;
    }
    Buffer* output = get_ahb_buffer(ctx, output_ahb, need_out);
    if (output == nullptr) {
        return -1;
    }
    DvIspParams p = *params;
    p.flags |= DV_FLAG_ISP;
    p.input_stride_bytes = stride_bytes;
    // Upload the per-frame warp grid to the persistent staging buffer when the
    // WARP stage is enabled. Binding 2 of the descriptor set already points at
    // the staging buffer (written at context creation); only the payload
    // changes per frame. If the grid cannot be staged (null, too large, or no
    // buffer), drop the stage rather than sample a stale grid.
    bool warp_uploaded = false;
    if ((p.flags & DV_FLAG_WARP) != 0u && grid != nullptr && ctx->grid_buffer != VK_NULL_HANDLE) {
        const VkDeviceSize grid_samples = (VkDeviceSize)grid_w * grid_h * 2u;
        const VkDeviceSize grid_bytes = grid_samples * sizeof(float);
        if (grid_w > 0 && grid_h > 0 &&
            grid_bytes + 2u * sizeof(uint32_t) <= ctx->grid_size) {
            uint32_t* header = static_cast<uint32_t*>(ctx->grid_map);
            header[0] = grid_w;
            header[1] = grid_h;
            std::memcpy(static_cast<uint8_t*>(ctx->grid_map) + 2u * sizeof(uint32_t), grid,
                        (size_t)grid_bytes);
            warp_uploaded = true;
        }
    }
    if ((p.flags & DV_FLAG_WARP) != 0u && !warp_uploaded) {
        p.flags &= ~DV_FLAG_WARP;
    }
    if (!submit(ctx, *input, *output, p, stats)) {
        return -1;
    }
    return 0;
}

int dv_run_ahb_fd(void* handle, void* input_ahb, size_t input_len, void* output_ahb,
                  size_t output_len, uint32_t width, uint32_t height, uint32_t mode) {
    g_last_error.clear();
    auto* ctx = static_cast<Context*>(handle);
    if (!ctx || !ctx->device) {
        fail("null direct Vulkan context");
        return -1;
    }
    VkDeviceSize need_in = ((VkDeviceSize)width * height + 1u) / 2u * 4u;
    VkDeviceSize need_out = (VkDeviceSize)width * height * 4u;
    if (!input_ahb || !output_ahb || input_len < (size_t)need_in ||
        output_len < (size_t)need_out) {
        fail("AHB too small for fd run: in=%zu need=%llu out=%zu need=%llu", input_len,
             (unsigned long long)need_in, output_len, (unsigned long long)need_out);
        return -1;
    }
    if (!ctx->fd_supported) {
        fail("dma_buf external memory unavailable");
        return -1;
    }
    Buffer* input = get_fd_buffer(ctx, input_ahb, need_in);
    if (input == nullptr) {
        return -1;
    }
    Buffer* output = get_fd_buffer(ctx, output_ahb, need_out);
    if (output == nullptr) {
        return -1;
    }
    DvIspParams p = preview_params(width, height, mode, width * 2u);
    if (!submit(ctx, *input, *output, p, nullptr)) {
        return -1;
    }
    return 0;
}

// ISP variant of dv_run_ahb_fd.
int dv_run_ahb_fd_isp(void* handle, void* input_ahb, size_t input_len, void* output_ahb,
                      size_t output_len, const DvIspParams* params, const float* grid,
                      uint32_t grid_w, uint32_t grid_h, DvStats* stats) {
    g_last_error.clear();
    auto* ctx = static_cast<Context*>(handle);
    if (!ctx || !ctx->device) {
        fail("null direct Vulkan context");
        return -1;
    }
    if (!check_isp_params(params)) {
        return -1;
    }
    AhbLayout desc{};
    const bool have_layout =
        ahb_layout(input_ahb, &desc) && desc.stride >= params->in_width;
    const uint32_t stride_bytes =
        have_layout ? desc.stride * 2u : params->in_width * 2u;
    VkDeviceSize need_in = (VkDeviceSize)stride_bytes * params->in_height;
    VkDeviceSize need_out = (VkDeviceSize)params->out_width * params->out_height * 4u;
    if (!input_ahb || !output_ahb || input_len < (size_t)need_in ||
        output_len < (size_t)need_out) {
        fail("AHB too small for fd ISP run: in=%zu need=%llu out=%zu need=%llu", input_len,
             (unsigned long long)need_in, output_len, (unsigned long long)need_out);
        return -1;
    }
    if (!ctx->fd_supported) {
        fail("dma_buf external memory unavailable");
        return -1;
    }
    Buffer* input = get_fd_buffer(ctx, input_ahb, need_in);
    if (input == nullptr) {
        return -1;
    }
    Buffer* output = get_fd_buffer(ctx, output_ahb, need_out);
    if (output == nullptr) {
        return -1;
    }
    DvIspParams p = *params;
    p.flags |= DV_FLAG_ISP;
    p.input_stride_bytes = stride_bytes;
    bool warp_uploaded = false;
    if ((p.flags & DV_FLAG_WARP) != 0u && grid != nullptr && ctx->grid_buffer != VK_NULL_HANDLE) {
        const VkDeviceSize grid_samples = (VkDeviceSize)grid_w * grid_h * 2u;
        const VkDeviceSize grid_bytes = grid_samples * sizeof(float);
        if (grid_w > 0 && grid_h > 0 &&
            grid_bytes + 2u * sizeof(uint32_t) <= ctx->grid_size) {
            uint32_t* header = static_cast<uint32_t*>(ctx->grid_map);
            header[0] = grid_w;
            header[1] = grid_h;
            std::memcpy(static_cast<uint8_t*>(ctx->grid_map) + 2u * sizeof(uint32_t), grid,
                        (size_t)grid_bytes);
            warp_uploaded = true;
        }
    }
    if ((p.flags & DV_FLAG_WARP) != 0u && !warp_uploaded) {
        p.flags &= ~DV_FLAG_WARP;
    }
    if (!submit(ctx, *input, *output, p, stats)) {
        return -1;
    }
    return 0;
}

int dv_run_ahb_image(void* handle, void* input_ahb, size_t input_len, void* output_ahb,
                     uint32_t width, uint32_t height, uint32_t mode) {
    g_last_error.clear();
    auto* ctx = static_cast<Context*>(handle);
    if (!ctx || !ctx->device) {
        fail("null direct Vulkan context");
        return -1;
    }
    VkDeviceSize need_in = ((VkDeviceSize)width * height + 1u) / 2u * 4u;
    if (!input_ahb || !output_ahb || input_len < (size_t)need_in) {
        fail("AHB too small for image output: in=%zu need=%llu", input_len,
             (unsigned long long)need_in);
        return -1;
    }

    Buffer* input = get_ahb_buffer(ctx, input_ahb, need_in);
    if (input == nullptr) {
        return -1;
    }
    Image* output = get_ahb_image(ctx, output_ahb, width, height);
    if (output == nullptr) {
        return -1;
    }
    DvIspParams p = preview_params(width, height, mode, width * 2u);
    if (!submit_image(ctx, *input, *output, p, nullptr)) {
        return -1;
    }
    return 0;
}

// ISP variant of dv_run_ahb_image: both ends are images. The camera AHB is
// imported as a sampled VkImage and the display AHB as the storage image, so
// no VkBuffer is created for either. `input_len` is still checked against the
// packed plane so a truncated slot is refused before the import.
int dv_run_ahb_image_isp(void* handle, void* input_ahb, size_t input_len, void* output_ahb,
                         const DvIspParams* params, const float* grid, uint32_t grid_w,
                         uint32_t grid_h, DvStats* stats) {
    g_last_error.clear();
    auto* ctx = static_cast<Context*>(handle);
    if (!ctx || !ctx->device) {
        fail("null direct Vulkan context");
        return -1;
    }
    if (!check_isp_params(params)) {
        return -1;
    }
    VkDeviceSize need_in = (VkDeviceSize)params->in_width * params->in_height * 2u;
    if (!input_ahb || !output_ahb || input_len < (size_t)need_in) {
        fail("AHB too small for image ISP run: in=%zu need=%llu", input_len,
             (unsigned long long)need_in);
        return -1;
    }
    AhbInputImage* input = get_input_image(ctx, input_ahb, params->in_width, params->in_height);
    if (input == nullptr) {
        return -1;
    }
    Image* output = get_ahb_image(ctx, output_ahb, params->out_width, params->out_height);
    if (output == nullptr) {
        return -1;
    }
    DvIspParams p = *params;
    p.flags |= DV_FLAG_ISP;
    // The sampled channel is normalised; the shader scales it back to the raw
    // 16-bit counts with this float, carried in the otherwise-unused
    // `reserved` word (the push-constant block is fixed at 128 bytes).
    uint32_t scale_bits = 0;
    std::memcpy(&scale_bits, &input->scale, sizeof(scale_bits));
    p.reserved = scale_bits;
    bool warp_uploaded = false;
    if ((p.flags & DV_FLAG_WARP) != 0u && grid != nullptr && ctx->grid_buffer != VK_NULL_HANDLE) {
        const VkDeviceSize grid_samples = (VkDeviceSize)grid_w * grid_h * 2u;
        const VkDeviceSize grid_bytes = grid_samples * sizeof(float);
        if (grid_w > 0 && grid_h > 0 &&
            grid_bytes + 2u * sizeof(uint32_t) <= ctx->grid_size) {
            uint32_t* header = static_cast<uint32_t*>(ctx->grid_map);
            header[0] = grid_w;
            header[1] = grid_h;
            std::memcpy(static_cast<uint8_t*>(ctx->grid_map) + 2u * sizeof(uint32_t), grid,
                        (size_t)grid_bytes);
            warp_uploaded = true;
        }
    }
    if ((p.flags & DV_FLAG_WARP) != 0u && !warp_uploaded) {
        p.flags &= ~DV_FLAG_WARP;
    }
    if (!submit_isp_image(ctx, *input, *output, p, stats)) {
        return -1;
    }
    return 0;
}

int dv_supports_dma_buf_external_memory(void* handle) {
    auto* ctx = static_cast<Context*>(handle);
    return ctx != nullptr && ctx->dma_buf_supported ? 1 : 0;
}

// Runs the guarded AHB property probe against `ahb` and records the answer
// in the context. Returns 1 when the driver survived the query, 0 when the
// import must stay off (or the probe could not run), -1 on bad arguments.
int dv_ahb_import_probe(void* handle, void* ahb) {
    g_last_error.clear();
    auto* ctx = static_cast<Context*>(handle);
    if (!ctx || !ctx->device) {
        fail("null direct Vulkan context");
        return -1;
    }
    if (!ahb) {
        fail("null probe AHardwareBuffer");
        return -1;
    }
    if (ctx->get_ahb_properties == nullptr) {
        ctx->ahb_supported = false;
        snprintf(ctx->ahb_reason, sizeof(ctx->ahb_reason), "no AHB entry point");
        return 0;
    }
    ProbeScope scope;
    if (!scope.ok()) {
        ctx->ahb_supported = false;
        snprintf(ctx->ahb_reason, sizeof(ctx->ahb_reason), "probe already running");
        return 0;
    }
    VkAndroidHardwareBufferPropertiesANDROID props{};
    props.sType = VK_STRUCTURE_TYPE_ANDROID_HARDWARE_BUFFER_PROPERTIES_ANDROID;
    // -1: the driver crashed (siglongjmp landed here before the assignment),
    // 0: the query returned an error, 1: the query succeeded.
    int outcome = -1;
    if (sigsetjmp(g_probe.jump, 1) == 0) {
        outcome = ctx->get_ahb_properties(ctx->device,
                                          static_cast<const AHardwareBuffer*>(ahb),
                                          &props) == VK_SUCCESS
                      ? 1
                      : 0;
    }
    ctx->ahb_supported = outcome == 1;
    snprintf(ctx->ahb_reason, sizeof(ctx->ahb_reason), "%s",
             outcome == 1 ? "property query ok"
                          : (outcome == 0 ? "property query failed"
                                          : "property query crashed in driver"));
    return ctx->ahb_supported ? 1 : 0;
}

// 1 when the AHB is an image slot (graphics/linear formats) rather than a
// raw byte BLOB container — selects the image vs buffer output import.
int dv_ahb_is_image_kind(void* ahb) {
    AhbLayout layout{};
    if (!ahb_layout(ahb, &layout)) {
        return 0;
    }
    return layout.format != AHARDWAREBUFFER_FORMAT_BLOB ? 1 : 0;
}

// One-line capability profile of the live context for the active-config log.
const char* dv_profile_summary(void* handle) {
    auto* ctx = static_cast<Context*>(handle);
    if (!ctx) {
        return "";
    }
    snprintf(ctx->profile, sizeof(ctx->profile),
             "driver=%s dma_buf=%d(ext=%d fd_props=%d req2=%d) ahb_import=%d(%s)",
             ctx->driver[0] ? ctx->driver : "unknown", ctx->dma_buf_supported ? 1 : 0,
             ctx->dma_ext ? 1 : 0, ctx->dma_fd_props ? 1 : 0, ctx->dma_req2 ? 1 : 0,
             ctx->ahb_supported ? 1 : 0, ctx->ahb_reason[0] ? ctx->ahb_reason : "unset");
    return ctx->profile;
}

// Per-context breakdown of `dv_context_create` for the host's info log.
const char* dv_context_timings(void* handle) {
    auto* ctx = static_cast<Context*>(handle);
    return ctx ? ctx->timings : "";
}

int dv_run_ahb_fd_image(void* handle, void* input_ahb, size_t input_len, void* output_ahb,
                        uint32_t width, uint32_t height, uint32_t mode) {
    g_last_error.clear();
    auto* ctx = static_cast<Context*>(handle);
    if (!ctx || !ctx->device) {
        fail("null direct Vulkan context");
        return -1;
    }
    if (!ctx->dma_buf_supported || !ctx->fd_supported || !ctx->ahb_supported) {
        fail("dma_buf external memory or AHB output import unavailable");
        return -1;
    }
    if (!input_ahb || !output_ahb || width == 0 || height == 0) {
        fail("null AHardwareBuffer or zero image geometry in fd run");
        return -1;
    }

    AhbLayout desc{};
    if (!ahb_layout(input_ahb, &desc)) {
        fail("input AHB native handle has no layout ints");
        return -1;
    }
    constexpr uint32_t kRaw16Format = 0x20;
    if (desc.format != kRaw16Format || desc.width < width || desc.height < height ||
        desc.stride < width) {
        fail("input AHB is not a RAW16 plane: fmt=%u %ux%u stride=%u", (unsigned)desc.format,
             desc.width, desc.height, desc.stride);
        return -1;
    }
    VkDeviceSize need_in = (VkDeviceSize)desc.stride * height * 2u;
    if (input_len < (size_t)need_in) {
        fail("camera AHB too small: in=%zu need=%llu", input_len,
             (unsigned long long)need_in);
        return -1;
    }

    Buffer* input = get_fd_buffer(ctx, input_ahb, need_in);
    if (input == nullptr) {
        return -1;
    }
    Image* output = get_ahb_image(ctx, output_ahb, width, height);
    if (output == nullptr) {
        return -1;
    }
    DvIspParams p = preview_params(width, height, 0, desc.stride * 2u);
    if (mode != 0u) {
        p.flags = DV_FLAG_INVERT;
    }
    if (!submit_strided_image(ctx, *input, *output, p, nullptr)) {
        return -1;
    }
    return 0;
}

// ISP variant of dv_run_ahb_fd_image: the camera plane keeps its native row
// stride, the output image is created at the parameter block's output
// geometry, and the shader runs the fused ISP.
int dv_run_ahb_fd_image_isp(void* handle, void* input_ahb, size_t input_len, void* output_ahb,
                            const DvIspParams* params, const float* grid, uint32_t grid_w,
                            uint32_t grid_h, DvStats* stats) {
    g_last_error.clear();
    auto* ctx = static_cast<Context*>(handle);
    if (!ctx || !ctx->device) {
        fail("null direct Vulkan context");
        return -1;
    }
    if (!ctx->dma_buf_supported || !ctx->fd_supported || !ctx->ahb_supported) {
        fail("dma_buf external memory or AHB output import unavailable");
        return -1;
    }
    if (!input_ahb || !output_ahb || !check_isp_params(params)) {
        return -1;
    }

    AhbLayout desc{};
    if (!ahb_layout(input_ahb, &desc)) {
        fail("input AHB native handle has no layout ints");
        return -1;
    }
    constexpr uint32_t kRaw16Format = 0x20;
    if (desc.format != kRaw16Format || desc.width < params->in_width ||
        desc.height < params->in_height || desc.stride < params->in_width) {
        fail("input AHB is not a RAW16 plane: fmt=%u %ux%u stride=%u", (unsigned)desc.format,
             desc.width, desc.height, desc.stride);
        return -1;
    }
    VkDeviceSize need_in = (VkDeviceSize)desc.stride * params->in_height * 2u;
    if (input_len < (size_t)need_in) {
        fail("camera AHB too small: in=%zu need=%llu", input_len,
             (unsigned long long)need_in);
        return -1;
    }

    Buffer* input = get_fd_buffer(ctx, input_ahb, need_in);
    if (input == nullptr) {
        return -1;
    }
    Image* output = get_ahb_image(ctx, output_ahb, params->out_width, params->out_height);
    if (output == nullptr) {
        return -1;
    }
    DvIspParams p = *params;
    p.flags |= DV_FLAG_ISP;
    p.input_stride_bytes = desc.stride * 2u;
    bool warp_uploaded = false;
    if ((p.flags & DV_FLAG_WARP) != 0u && grid != nullptr && ctx->grid_buffer != VK_NULL_HANDLE) {
        const VkDeviceSize grid_samples = (VkDeviceSize)grid_w * grid_h * 2u;
        const VkDeviceSize grid_bytes = grid_samples * sizeof(float);
        if (grid_w > 0 && grid_h > 0 &&
            grid_bytes + 2u * sizeof(uint32_t) <= ctx->grid_size) {
            uint32_t* header = static_cast<uint32_t*>(ctx->grid_map);
            header[0] = grid_w;
            header[1] = grid_h;
            std::memcpy(static_cast<uint8_t*>(ctx->grid_map) + 2u * sizeof(uint32_t), grid,
                        (size_t)grid_bytes);
            warp_uploaded = true;
        }
    }
    if ((p.flags & DV_FLAG_WARP) != 0u && !warp_uploaded) {
        p.flags &= ~DV_FLAG_WARP;
    }
    if (!submit_strided_image(ctx, *input, *output, p, stats)) {
        return -1;
    }
    return 0;
}

int dv_probe_image_ahb(void* handle, void* ahb, uint32_t width, uint32_t height, char* out,
                       size_t out_len) {
    auto* ctx = static_cast<Context*>(handle);
    if (!ctx || !ctx->device || !ahb || !ctx->get_ahb_properties || out_len == 0) {
        if (out_len != 0) {
            out[0] = '\0';
        }
        return -1;
    }
    out[0] = '\0';

    VkAndroidHardwareBufferFormatPropertiesANDROID fmt{};
    fmt.sType = VK_STRUCTURE_TYPE_ANDROID_HARDWARE_BUFFER_FORMAT_PROPERTIES_ANDROID;
    VkAndroidHardwareBufferPropertiesANDROID props{};
    props.sType = VK_STRUCTURE_TYPE_ANDROID_HARDWARE_BUFFER_PROPERTIES_ANDROID;
    props.pNext = &fmt;
    VkResult rc =
        ctx->get_ahb_properties(ctx->device, static_cast<struct AHardwareBuffer*>(ahb), &props);
    if (rc != VK_SUCCESS) {
        snprintf(out, out_len, "props rc=%d", (int)rc);
        return -1;
    }

    VkFormatProperties fp{};
    vkGetPhysicalDeviceFormatProperties(ctx->physical, fmt.format, &fp);

    VkExternalMemoryImageCreateInfo external{};
    external.sType = VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_IMAGE_CREATE_INFO;
    external.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_ANDROID_HARDWARE_BUFFER_BIT_ANDROID;
    VkImageCreateInfo info{};
    info.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
    info.pNext = &external;
    info.imageType = VK_IMAGE_TYPE_2D;
    info.format = fmt.format;
    info.extent.width = width;
    info.extent.height = height;
    info.extent.depth = 1;
    info.mipLevels = 1;
    info.arrayLayers = 1;
    info.samples = VK_SAMPLE_COUNT_1_BIT;
    info.tiling = VK_IMAGE_TILING_LINEAR;
    info.usage = VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_TRANSFER_DST_BIT;
    info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    info.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
    VkImage image = VK_NULL_HANDLE;
    rc = vkCreateImage(ctx->device, &info, nullptr, &image);
    if (rc != VK_SUCCESS) {
        snprintf(out, out_len,
                 "fmt=%u ext=%llu feat=0x%x storage=0x%x types=0x%x createImage rc=%d",
                 (unsigned)fmt.format, (unsigned long long)fmt.externalFormat,
                 (unsigned)fmt.formatFeatures, (unsigned)fp.optimalTilingFeatures,
                 (unsigned)props.memoryTypeBits, (int)rc);
        return -1;
    }

    VkImageMemoryRequirementsInfo2 mreq{};
    mreq.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_REQUIREMENTS_INFO_2;
    mreq.image = image;
    VkMemoryRequirements2 req{};
    req.sType = VK_STRUCTURE_TYPE_MEMORY_REQUIREMENTS_2;
    ctx->get_image_memory_requirements2(ctx->device, &mreq, &req);

    VkImportAndroidHardwareBufferInfoANDROID import{};
    import.sType = VK_STRUCTURE_TYPE_IMPORT_ANDROID_HARDWARE_BUFFER_INFO_ANDROID;
    import.buffer = static_cast<struct AHardwareBuffer*>(ahb);
    VkMemoryDedicatedAllocateInfo dedicated{};
    dedicated.sType = VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO;
    dedicated.pNext = &import;
    dedicated.image = image;
    VkMemoryAllocateInfo alloc{};
    alloc.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
    alloc.pNext = &dedicated;
    alloc.allocationSize = props.allocationSize;

    uint32_t mask = props.memoryTypeBits & req.memoryRequirements.memoryTypeBits;
    VkDeviceMemory memory = VK_NULL_HANDLE;
    uint32_t chosen = UINT32_MAX;
    for (uint32_t i = 0; i < 32; ++i) {
        if ((mask & (1u << i)) == 0) {
            continue;
        }
        alloc.memoryTypeIndex = i;
        if (vkAllocateMemory(ctx->device, &alloc, nullptr, &memory) == VK_SUCCESS) {
            chosen = i;
            break;
        }
    }
    VkResult bind_rc = VK_SUCCESS;
    if (memory != VK_NULL_HANDLE) {
        VkBindImageMemoryInfo bind{};
        bind.sType = VK_STRUCTURE_TYPE_BIND_IMAGE_MEMORY_INFO;
        bind.image = image;
        bind.memory = memory;
        bind.memoryOffset = 0;
        bind_rc = ctx->bind_image_memory2(ctx->device, 1, &bind);
    }
    snprintf(out, out_len,
             "fmt=%u ext=%llu feat=0x%x storage=0x%x types=0x%x reqMask=0x%x mask=0x%x "
             "reqSize=%llu ahbSize=%llu allocated=%u bind=%d",
             (unsigned)fmt.format, (unsigned long long)fmt.externalFormat,
             (unsigned)fmt.formatFeatures, (unsigned)fp.optimalTilingFeatures,
             (unsigned)props.memoryTypeBits, (unsigned)req.memoryRequirements.memoryTypeBits,
             (unsigned)mask, (unsigned long long)req.memoryRequirements.size,
             (unsigned long long)props.allocationSize, (unsigned)chosen, (int)bind_rc);

    if (memory != VK_NULL_HANDLE) {
        vkFreeMemory(ctx->device, memory, nullptr);
    }
    vkDestroyImage(ctx->device, image, nullptr);
    return memory != VK_NULL_HANDLE && bind_rc == VK_SUCCESS ? 0 : -1;
}

int dv_probe_external_memory_extensions(void* handle, void* ahb, char* out, size_t out_len) {
    auto* ctx = static_cast<Context*>(handle);
    if (!ctx || !ctx->physical || out_len == 0) {
        if (out_len != 0) {
            out[0] = '\0';
        }
        return -1;
    }
    unsigned ahb_format = 0;
    unsigned long long ahb_external = 0;
    if (ahb && ctx->get_ahb_properties) {
        VkAndroidHardwareBufferFormatPropertiesANDROID fmt{};
        fmt.sType = VK_STRUCTURE_TYPE_ANDROID_HARDWARE_BUFFER_FORMAT_PROPERTIES_ANDROID;
        VkAndroidHardwareBufferPropertiesANDROID props{};
        props.sType = VK_STRUCTURE_TYPE_ANDROID_HARDWARE_BUFFER_PROPERTIES_ANDROID;
        props.pNext = &fmt;
        if (ctx->get_ahb_properties(ctx->device, static_cast<struct AHardwareBuffer*>(ahb),
                                    &props) == VK_SUCCESS) {
            ahb_format = (unsigned)fmt.format;
            ahb_external = (unsigned long long)fmt.externalFormat;
        }
    }
    VkPhysicalDeviceProperties dev{};
    vkGetPhysicalDeviceProperties(ctx->physical, &dev);
    snprintf(out, out_len,
             "device=%s vendor=%x versions=%u.%u khr_external_memory_fd=%d "
             "ext_external_memory_dma_buf=%d ext_external_memory_host=%d "
             "ahb_format=%u ahb_external=%llu",
             dev.deviceName, (unsigned)dev.vendorID,
             (unsigned)VK_VERSION_MAJOR(dev.apiVersion),
             (unsigned)VK_VERSION_MINOR(dev.apiVersion),
             (int)has_device_extension(ctx->physical, VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME),
             (int)has_device_extension(ctx->physical,
                                       VK_EXT_EXTERNAL_MEMORY_DMA_BUF_EXTENSION_NAME),
             (int)has_device_extension(ctx->physical, VK_EXT_EXTERNAL_MEMORY_HOST_EXTENSION_NAME),
             ahb_format, ahb_external);
    return 0;
}

int dv_probe_raw16_image_ahb(void* handle, void* ahb, uint32_t width, uint32_t height, char* out,
                             size_t out_len) {
    auto* ctx = static_cast<Context*>(handle);
    if (!ctx || !ctx->device || !ahb || !ctx->get_ahb_properties || out_len == 0) {
        if (out_len != 0) {
            out[0] = '\0';
        }
        return -1;
    }
    out[0] = '\0';

    VkAndroidHardwareBufferFormatPropertiesANDROID fmt{};
    fmt.sType = VK_STRUCTURE_TYPE_ANDROID_HARDWARE_BUFFER_FORMAT_PROPERTIES_ANDROID;
    VkAndroidHardwareBufferPropertiesANDROID props{};
    props.sType = VK_STRUCTURE_TYPE_ANDROID_HARDWARE_BUFFER_PROPERTIES_ANDROID;
    props.pNext = &fmt;
    VkResult rc =
        ctx->get_ahb_properties(ctx->device, static_cast<struct AHardwareBuffer*>(ahb), &props);
    if (rc != VK_SUCCESS) {
        snprintf(out, out_len, "props rc=%d", (int)rc);
        return -1;
    }

    std::string report;
    char entry[192];
    const VkFormat candidates[] = {
        VK_FORMAT_R16_UINT,
        VK_FORMAT_R16_UNORM,
        VK_FORMAT_R16_SFLOAT,
    };
    int successes = 0;
    for (VkFormat format : candidates) {
        VkFormatProperties fp{};
        vkGetPhysicalDeviceFormatProperties(ctx->physical, format, &fp);

        VkExternalMemoryImageCreateInfo external{};
        external.sType = VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_IMAGE_CREATE_INFO;
        external.handleTypes = VK_EXTERNAL_MEMORY_HANDLE_TYPE_ANDROID_HARDWARE_BUFFER_BIT_ANDROID;
        VkImageCreateInfo info{};
        info.sType = VK_STRUCTURE_TYPE_IMAGE_CREATE_INFO;
        info.pNext = &external;
        info.imageType = VK_IMAGE_TYPE_2D;
        info.format = format;
        info.extent.width = width;
        info.extent.height = height;
        info.extent.depth = 1;
        info.mipLevels = 1;
        info.arrayLayers = 1;
        info.samples = VK_SAMPLE_COUNT_1_BIT;
        info.tiling = VK_IMAGE_TILING_LINEAR;
        info.usage = VK_IMAGE_USAGE_STORAGE_BIT | VK_IMAGE_USAGE_TRANSFER_SRC_BIT;
        info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
        info.initialLayout = VK_IMAGE_LAYOUT_UNDEFINED;
        VkImage image = VK_NULL_HANDLE;
        rc = vkCreateImage(ctx->device, &info, nullptr, &image);
        if (rc != VK_SUCCESS) {
            snprintf(entry, sizeof(entry),
                     "fmt=%u feat=0x%x storage=0x%x create=%d; ", (unsigned)format,
                     (unsigned)fmt.formatFeatures, (unsigned)fp.linearTilingFeatures, (int)rc);
            report += entry;
            continue;
        }

        VkImageMemoryRequirementsInfo2 mreq{};
        mreq.sType = VK_STRUCTURE_TYPE_IMAGE_MEMORY_REQUIREMENTS_INFO_2;
        mreq.image = image;
        VkMemoryRequirements2 req{};
        req.sType = VK_STRUCTURE_TYPE_MEMORY_REQUIREMENTS_2;
        ctx->get_image_memory_requirements2(ctx->device, &mreq, &req);

        VkImportAndroidHardwareBufferInfoANDROID import{};
        import.sType = VK_STRUCTURE_TYPE_IMPORT_ANDROID_HARDWARE_BUFFER_INFO_ANDROID;
        import.buffer = static_cast<struct AHardwareBuffer*>(ahb);
        VkMemoryDedicatedAllocateInfo dedicated{};
        dedicated.sType = VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO;
        dedicated.pNext = &import;
        dedicated.image = image;
        VkMemoryAllocateInfo alloc{};
        alloc.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        alloc.pNext = &dedicated;
        alloc.allocationSize = props.allocationSize;

        uint32_t mask = props.memoryTypeBits & req.memoryRequirements.memoryTypeBits;
        VkDeviceMemory memory = VK_NULL_HANDLE;
        for (uint32_t i = 0; i < 32; ++i) {
            if ((mask & (1u << i)) == 0) {
                continue;
            }
            alloc.memoryTypeIndex = i;
            if (vkAllocateMemory(ctx->device, &alloc, nullptr, &memory) == VK_SUCCESS) {
                break;
            }
        }
        VkResult bind_rc = VK_SUCCESS;
        if (memory != VK_NULL_HANDLE) {
            VkBindImageMemoryInfo bind{};
            bind.sType = VK_STRUCTURE_TYPE_BIND_IMAGE_MEMORY_INFO;
            bind.image = image;
            bind.memory = memory;
            bind.memoryOffset = 0;
            bind_rc = ctx->bind_image_memory2(ctx->device, 1, &bind);
        }
        snprintf(entry, sizeof(entry),
                 "fmt=%u feat=0x%x storage=0x%x mask=0x%x alloc=%u bind=%d; ",
                 (unsigned)format, (unsigned)fmt.formatFeatures,
                 (unsigned)fp.linearTilingFeatures, (unsigned)mask,
                 (unsigned)(memory != VK_NULL_HANDLE), (int)bind_rc);
        report += entry;
        if (memory != VK_NULL_HANDLE && bind_rc == VK_SUCCESS) {
            ++successes;
        }
        if (memory != VK_NULL_HANDLE) {
            vkFreeMemory(ctx->device, memory, nullptr);
        }
        vkDestroyImage(ctx->device, image, nullptr);
    }

    snprintf(out, out_len, "%s", report.c_str());
    return successes > 0 ? 0 : -1;
}

namespace {

int probe_ahb_fd_import(void* ahb_ptr, VkExternalMemoryHandleTypeFlagBits handle_type,
                        const char* label, char* out, size_t out_len) {
    if (!out_len) {
        return -1;
    }
    out[0] = '\0';
    auto* ahb = static_cast<AHardwareBuffer*>(ahb_ptr);
    if (!ahb) {
        snprintf(out, out_len, "null ahb");
        return -1;
    }

    const AhbGetNativeHandleFn get_native_handle = ahb_get_native_handle();
    if (get_native_handle == nullptr) {
        snprintf(out, out_len, "%s: AHardwareBuffer_getNativeHandle unavailable", label);
        return -1;
    }
    const NativeHandleLite* handle = get_native_handle(ahb);
    if (!handle || handle->numFds < 1 || handle->data[0] < 0) {
        snprintf(out, out_len, "%s: no native fd (numFds=%d)", label,
                 handle ? handle->numFds : -1);
        return -1;
    }
    const int ahb_fd = handle->data[0];

    VkApplicationInfo app{};
    app.sType = VK_STRUCTURE_TYPE_APPLICATION_INFO;
    app.apiVersion = VK_MAKE_API_VERSION(0, 1, 3, 0);
    const char* instance_exts[] = {VK_KHR_EXTERNAL_MEMORY_CAPABILITIES_EXTENSION_NAME};
    VkInstanceCreateInfo instance_info{};
    instance_info.sType = VK_STRUCTURE_TYPE_INSTANCE_CREATE_INFO;
    instance_info.pApplicationInfo = &app;
    instance_info.enabledExtensionCount = 1;
    instance_info.ppEnabledExtensionNames = instance_exts;
    VkInstance instance = VK_NULL_HANDLE;
    if (vkCreateInstance(&instance_info, nullptr, &instance) != VK_SUCCESS) {
        snprintf(out, out_len, "%s: vkCreateInstance failed", label);
        return -1;
    }

    uint32_t device_count = 0;
    vkEnumeratePhysicalDevices(instance, &device_count, nullptr);
    std::vector<VkPhysicalDevice> devices(device_count);
    vkEnumeratePhysicalDevices(instance, &device_count, devices.data());

    std::vector<const char*> device_exts = {VK_KHR_EXTERNAL_MEMORY_EXTENSION_NAME,
                                            VK_KHR_EXTERNAL_MEMORY_FD_EXTENSION_NAME,
                                            VK_KHR_GET_MEMORY_REQUIREMENTS_2_EXTENSION_NAME,
                                            VK_KHR_DEDICATED_ALLOCATION_EXTENSION_NAME};
    if (handle_type == VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT) {
        device_exts.push_back(VK_EXT_EXTERNAL_MEMORY_DMA_BUF_EXTENSION_NAME);
    }
    VkPhysicalDevice physical = VK_NULL_HANDLE;
    uint32_t queue_family = UINT32_MAX;
    for (VkPhysicalDevice candidate : devices) {
        uint32_t qf = compute_queue_family(candidate);
        if (qf == UINT32_MAX) {
            continue;
        }
        bool all = true;
        for (const char* name : device_exts) {
            if (!has_device_extension(candidate, name)) {
                all = false;
                break;
            }
        }
        if (all) {
            physical = candidate;
            queue_family = qf;
            break;
        }
    }
    if (physical == VK_NULL_HANDLE) {
        AhbLayout layout{};
        ahb_layout(ahb_ptr, &layout);
        std::string detail;
        char entry[128];
        for (int i = 0; i < handle->numInts && i < 12; ++i) {
            snprintf(entry, sizeof(entry), "%d,", handle->data[handle->numFds + i]);
            detail += entry;
        }
        snprintf(out, out_len,
                 "%s: no device with required external memory + compute queue; "
                 "layout=%ux%u stride=%u fmt=%u fds=%d ints=%d raw=[%s]",
                 label, layout.width, layout.height, layout.stride, layout.format,
                 handle->numFds, handle->numInts, detail.c_str());
        vkDestroyInstance(instance, nullptr);
        return -1;
    }

    float priority = 1.0f;
    VkDeviceQueueCreateInfo queue_info{};
    queue_info.sType = VK_STRUCTURE_TYPE_DEVICE_QUEUE_CREATE_INFO;
    queue_info.queueFamilyIndex = queue_family;
    queue_info.queueCount = 1;
    queue_info.pQueuePriorities = &priority;
    VkDeviceCreateInfo device_info{};
    device_info.sType = VK_STRUCTURE_TYPE_DEVICE_CREATE_INFO;
    device_info.queueCreateInfoCount = 1;
    device_info.pQueueCreateInfos = &queue_info;
    device_info.enabledExtensionCount = (uint32_t)device_exts.size();
    device_info.ppEnabledExtensionNames = device_exts.data();
    VkDevice device = VK_NULL_HANDLE;
    if (vkCreateDevice(physical, &device_info, nullptr, &device) != VK_SUCCESS) {
        snprintf(out, out_len, "%s: vkCreateDevice failed", label);
        vkDestroyInstance(instance, nullptr);
        return -1;
    }

    auto get_fd_properties = reinterpret_cast<PFN_vkGetMemoryFdPropertiesKHR>(
        vkGetDeviceProcAddr(device, "vkGetMemoryFdPropertiesKHR"));
    auto get_buffer_requirements2 = reinterpret_cast<PFN_vkGetBufferMemoryRequirements2KHR>(
        vkGetDeviceProcAddr(device, "vkGetBufferMemoryRequirements2KHR"));
    if (!get_fd_properties || !get_buffer_requirements2) {
        snprintf(out, out_len, "%s: external memory entrypoints unavailable", label);
        vkDestroyDevice(device, nullptr);
        vkDestroyInstance(instance, nullptr);
        return -1;
    }

    std::string report;
    char entry[256];
    AhbLayout layout{};
    ahb_layout(ahb_ptr, &layout);
    VkPhysicalDeviceProperties props{};
    vkGetPhysicalDeviceProperties(physical, &props);
    snprintf(entry, sizeof(entry),
             "%s device=%s vendor=%x layout=%ux%u stride=%u fmt=%u fds=%d ints=%d; ", label,
             props.deviceName, (unsigned)props.vendorID, layout.width, layout.height,
             layout.stride, layout.format, handle->numFds, handle->numInts);
    report += entry;

    VkMemoryFdPropertiesKHR fd_props{};
    fd_props.sType = VK_STRUCTURE_TYPE_MEMORY_FD_PROPERTIES_KHR;
    VkResult rc = get_fd_properties(device, handle_type, ahb_fd, &fd_props);
    snprintf(entry, sizeof(entry), "fdProps=%d mask=0x%x; ", (int)rc,
             (unsigned)fd_props.memoryTypeBits);
    report += entry;
    if (rc != VK_SUCCESS || fd_props.memoryTypeBits == 0) {
        snprintf(out, out_len, "%s", report.c_str());
        vkDestroyDevice(device, nullptr);
        vkDestroyInstance(instance, nullptr);
        return -1;
    }

    VkExternalMemoryBufferCreateInfo external{};
    external.sType = VK_STRUCTURE_TYPE_EXTERNAL_MEMORY_BUFFER_CREATE_INFO;
    external.handleTypes = handle_type;
    VkBufferCreateInfo buffer_info{};
    buffer_info.sType = VK_STRUCTURE_TYPE_BUFFER_CREATE_INFO;
    buffer_info.pNext = &external;
    buffer_info.size = 4096;
    buffer_info.usage = VK_BUFFER_USAGE_STORAGE_BUFFER_BIT | VK_BUFFER_USAGE_TRANSFER_SRC_BIT;
    buffer_info.sharingMode = VK_SHARING_MODE_EXCLUSIVE;
    VkBuffer buffer = VK_NULL_HANDLE;
    rc = vkCreateBuffer(device, &buffer_info, nullptr, &buffer);
    snprintf(entry, sizeof(entry), "createBuffer=%d; ", (int)rc);
    report += entry;
    if (rc != VK_SUCCESS) {
        snprintf(out, out_len, "%s", report.c_str());
        vkDestroyDevice(device, nullptr);
        vkDestroyInstance(instance, nullptr);
        return -1;
    }

    VkBufferMemoryRequirementsInfo2 req_info{};
    req_info.sType = VK_STRUCTURE_TYPE_BUFFER_MEMORY_REQUIREMENTS_INFO_2;
    req_info.buffer = buffer;
    VkMemoryRequirements2 req{};
    req.sType = VK_STRUCTURE_TYPE_MEMORY_REQUIREMENTS_2;
    get_buffer_requirements2(device, &req_info, &req);
    uint32_t mask = fd_props.memoryTypeBits & req.memoryRequirements.memoryTypeBits;
    snprintf(entry, sizeof(entry), "reqMask=0x%x mask=0x%x; ",
             (unsigned)req.memoryRequirements.memoryTypeBits, (unsigned)mask);
    report += entry;

    VkDeviceMemory memory = VK_NULL_HANDLE;
    uint32_t chosen = UINT32_MAX;
    int import_fd = dup(ahb_fd);
    if (import_fd >= 0 && mask != 0) {
        VkImportMemoryFdInfoKHR import{};
        import.sType = VK_STRUCTURE_TYPE_IMPORT_MEMORY_FD_INFO_KHR;
        import.handleType = handle_type;
        import.fd = import_fd;
        VkMemoryDedicatedAllocateInfo dedicated{};
        dedicated.sType = VK_STRUCTURE_TYPE_MEMORY_DEDICATED_ALLOCATE_INFO;
        dedicated.pNext = &import;
        dedicated.buffer = buffer;
        VkMemoryAllocateInfo alloc{};
        alloc.sType = VK_STRUCTURE_TYPE_MEMORY_ALLOCATE_INFO;
        alloc.pNext = &dedicated;
        alloc.allocationSize = req.memoryRequirements.size;
        for (uint32_t i = 0; i < 32; ++i) {
            if ((mask & (1u << i)) == 0) {
                continue;
            }
            alloc.memoryTypeIndex = i;
            if (vkAllocateMemory(device, &alloc, nullptr, &memory) == VK_SUCCESS) {
                chosen = i;
                break;
            }
        }
        if (memory != VK_NULL_HANDLE && chosen == UINT32_MAX) {
            vkFreeMemory(device, memory, nullptr);
            memory = VK_NULL_HANDLE;
        }
    }
    if (memory != VK_NULL_HANDLE) {
        import_fd = -1; // ownership moved to Vulkan
    } else if (import_fd >= 0) {
        close(import_fd);
    }
    VkResult bind_rc = VK_SUCCESS;
    if (memory != VK_NULL_HANDLE) {
        bind_rc = vkBindBufferMemory(device, buffer, memory, 0);
    }
    snprintf(entry, sizeof(entry), "chosen=%u alloc=%u bind=%d", (unsigned)chosen,
             (unsigned)(memory != VK_NULL_HANDLE), (int)bind_rc);
    report += entry;

    snprintf(out, out_len, "%s", report.c_str());
    if (memory != VK_NULL_HANDLE) {
        vkFreeMemory(device, memory, nullptr);
    }
    vkDestroyBuffer(device, buffer, nullptr);
    vkDestroyDevice(device, nullptr);
    vkDestroyInstance(instance, nullptr);
    return memory != VK_NULL_HANDLE && bind_rc == VK_SUCCESS ? 0 : -1;
}

} // namespace

int dv_probe_opaque_fd_ahb_global(void* ahb_ptr, char* out, size_t out_len) {
    return probe_ahb_fd_import(ahb_ptr, VK_EXTERNAL_MEMORY_HANDLE_TYPE_OPAQUE_FD_BIT_KHR,
                               "opaque_fd", out, out_len);
}

int dv_probe_dmabuf_ahb_global(void* ahb_ptr, char* out, size_t out_len) {
    return probe_ahb_fd_import(ahb_ptr, VK_EXTERNAL_MEMORY_HANDLE_TYPE_DMA_BUF_BIT_EXT,
                               "dma_buf", out, out_len);
}

} // extern "C"
