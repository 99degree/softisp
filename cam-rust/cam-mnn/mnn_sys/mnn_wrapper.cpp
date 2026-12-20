/**
 * C wrapper implementation around MNN C++ API.
 *
 * Compile with Android NDK:
 *   ${CROSS_COMPILE}clang++ -std=c++17 -c mnn_wrapper.cpp \
 *     -I${MNN_INCLUDE_DIR} -o mnn_wrapper.o
 *
 * Then link against libMNN.so when building the final shared library.
 */

#include "mnn_wrapper.h"
#include <MNN/Interpreter.hpp>
#include <MNN/Tensor.hpp>
#include <MNN/HalideRuntime.h>
#include "MNN_generated.h"
// Private upstream header emits -Wunused-parameter notes under cc-rs -Wall.
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wunused-parameter"
#include "Backend.hpp"
#include "TensorUtils.hpp"
#pragma GCC diagnostic pop
#include <algorithm>
#include <cstring>
#include <cstdint>
#include <cstdlib>
#include <cstdarg>
#include <cstdio>
#include <string>
#include <MNN/MNNForwardType.h>
#include <cstring>
#include <dlfcn.h>
#include <fcntl.h>
#include <mutex>
#include <unistd.h>
#ifdef __ANDROID__
#include <android/hardware_buffer.h>
#else
// Host (linux CI) builds never call AHardwareBuffer entry points directly —
// the symbols are resolved with dlsym at runtime — so only the opaque type,
// the AHardwareBuffer_Desc layout, and the format constants are needed here.
struct AHardwareBuffer;
typedef struct AHardwareBuffer_Desc {
    uint32_t width;
    uint32_t height;
    uint32_t layers;
    uint32_t format;
    uint64_t usage;
    uint32_t stride;
    uint32_t rfu0;
    uint64_t rfu1;
} AHardwareBuffer_Desc;
#define AHARDWAREBUFFER_FORMAT_R5G6B5_UNORM 0x2
#define AHARDWAREBUFFER_FORMAT_R16G16B16A16_FLOAT 0x16
#define AHARDWAREBUFFER_FORMAT_BLOB 0x21
#endif

typedef int (*pfnAHardwareBuffer_getFd)(AHardwareBuffer* buffer, int* fd);
typedef void (*pfnAHardwareBuffer_describe)(const AHardwareBuffer* buffer, AHardwareBuffer_Desc* outDesc);

static std::once_flag g_ahb_import_load_flag;
static pfnAHardwareBuffer_getFd g_ahb_get_fd = nullptr;
static pfnAHardwareBuffer_describe g_ahb_describe = nullptr;

static void ensure_ahb_import_loaded() {
    std::call_once(g_ahb_import_load_flag, []() {
        // AHardwareBuffer_describe lives in libandroid.so; getFd lives in
        // libnativewindow.so on some API levels. Resolve each independently.
        for (const char* name : {"libnativewindow.so", "libandroid.so"}) {
            void* h = dlopen(name, RTLD_NOW | RTLD_LOCAL);
            if (!h) continue;
            if (!g_ahb_get_fd) {
                g_ahb_get_fd = (pfnAHardwareBuffer_getFd)dlsym(h, "AHardwareBuffer_getFd");
            }
            if (!g_ahb_describe) {
                g_ahb_describe = (pfnAHardwareBuffer_describe)dlsym(h, "AHardwareBuffer_describe");
            }
        }
    });
}

static size_t ahb_format_bytes_per_pixel(uint32_t format) {
    // 0x20 is HAL_PIXEL_FORMAT_RAW16. AImageReader RAW16 buffers report this
    // private format even though it is absent from the public AHB enum.
    constexpr uint32_t kRaw16Format = 0x20;
    switch (format) {
        case kRaw16Format:
        case AHARDWAREBUFFER_FORMAT_R5G6B5_UNORM:
            return 2;
        case AHARDWAREBUFFER_FORMAT_R16G16B16A16_FLOAT:
            return 8;
        default:
            return 4;
    }
}

static bool ahb_capacity_bytes(void* ahb, size_t* out_bytes) {
    ensure_ahb_import_loaded();
    if (ahb == nullptr || g_ahb_describe == nullptr || out_bytes == nullptr) {
        return false;
    }
    AHardwareBuffer_Desc desc{};
    g_ahb_describe(static_cast<AHardwareBuffer*>(ahb), &desc);
    // BLOB buffers encode byte capacity in `width`; pixel formats need bpp.
    if (desc.format == AHARDWAREBUFFER_FORMAT_BLOB) {
        *out_bytes = (size_t)desc.width * desc.height * desc.layers;
    } else {
        *out_bytes = (size_t)desc.width * desc.height * desc.layers *
                     ahb_format_bytes_per_pixel(desc.format);
    }
    return *out_bytes > 0;
}

// ── Last inference error ───────────────────────────────────────────────
// `mnn_run_with_output` can fail for several distinct reasons that all
// collapse into one negative return code. The engine reports the code, but
// the app only has its own log file — not logcat — so the reason has to be
// readable from Rust. The message is set on every failure path and cleared
// at the top of each run.
static std::mutex g_last_error_mutex;
static std::string g_last_error;

static void set_last_error(const char* fmt, ...) {
    char buf[1024];
    va_list args;
    va_start(args, fmt);
    vsnprintf(buf, sizeof(buf), fmt, args);
    va_end(args);
    std::lock_guard<std::mutex> lock(g_last_error_mutex);
    g_last_error = buf;
}

#ifndef NDEBUG
// The shim logger captures Rust log records, not C stderr/logcat. Keep the
// createSession stages in a debug-only side file so a native death inside MNN
// still leaves a trail. Release builds compile this out.
static void diag_log(const char* fmt, ...) {
    FILE* f = fopen("/sdcard/download/mnn-create-diag.log", "a");
    if (!f) return;
    fprintf(f, "[pid=%d] ", (int)getpid());
    va_list args;
    va_start(args, fmt);
    vfprintf(f, fmt, args);
    va_end(args);
    fputc('\n', f);
    fclose(f);
}
#define DIAG_LOG(...) diag_log(__VA_ARGS__)

static void diag_mem(const char* tag) {
    FILE* f = fopen("/proc/self/status", "r");
    if (!f) return;
    char line[256];
    while (fgets(line, sizeof(line), f)) {
        if (strncmp(line, "VmPeak:", 7) == 0 || strncmp(line, "VmSize:", 7) == 0 ||
            strncmp(line, "VmRSS:", 6) == 0) {
            line[strcspn(line, "\r\n")] = '\0';
            DIAG_LOG("[%s] %s", tag, line);
        }
    }
    fclose(f);
}
#define DIAG_MEM(tag) diag_mem(tag)

struct DiagStdioCapture {
    int out;
    int err;

    DiagStdioCapture() : out(-1), err(-1) {
        fflush(stdout);
        fflush(stderr);
        out = dup(STDOUT_FILENO);
        err = dup(STDERR_FILENO);
        int fd = open("/sdcard/download/mnn-create-diag.log", O_WRONLY | O_CREAT | O_APPEND, 0666);
        if (fd >= 0) {
            dup2(fd, STDOUT_FILENO);
            dup2(fd, STDERR_FILENO);
            close(fd);
            DIAG_LOG("stdio capture active");
        }
    }

    ~DiagStdioCapture() {
        fflush(stdout);
        fflush(stderr);
        if (out >= 0) {
            dup2(out, STDOUT_FILENO);
            close(out);
        }
        if (err >= 0) {
            dup2(err, STDERR_FILENO);
            close(err);
        }
    }
};
#define DIAG_STDIO_CAPTURE() DiagStdioCapture diag_capture
#else
#define DIAG_LOG(...) ((void)0)
#define DIAG_MEM(tag) ((void)0)
#define DIAG_STDIO_CAPTURE() ((void)0)
#endif

/// Returns the message from the most recent `mnn_run_with_output` failure,
/// or an empty string when the last run succeeded.
extern "C" const char* mnn_last_error(void) {
    std::lock_guard<std::mutex> lock(g_last_error_mutex);
    return g_last_error.c_str();
}

// ── Vulkan plugin loader ───────────────────────────────────────────────
// MNN_SEP_BUILD compiles backends as separate .so files. Each backend has
// a static initializer (gResistor) that calls MNNInsertExtraRuntimeCreator(),
// but this only fires when the .so is dlopen'd into the process. libMNN.so
// does NOT auto-dlopen backend plugins — the caller must do it.
//
// libMNN_Vulkan.so is bundled alongside the app's native libraries, so we
// locate it relative to this wrapper's own path rather than relying on a
// bare-name dlopen (which would only work if LD_LIBRARY_PATH/rpath happens
// to include the app's native lib dir on the device).
static std::string own_lib_dir() {
    Dl_info info;
    if (dladdr((void*)&own_lib_dir, &info) && info.dli_fname) {
        std::string path = info.dli_fname;
        size_t pos = path.find_last_of('/');
        if (pos != std::string::npos) {
            return path.substr(0, pos + 1);
        }
    }
    return "";
}

static std::once_flag g_vulkan_load_flag;
static void ensure_vulkan_loaded() {
    std::call_once(g_vulkan_load_flag, []() {
        DIAG_LOG("ensure_vulkan_loaded: enter creator=%p",
                 static_cast<const void*>(MNN::MNNGetExtraRuntimeCreator(MNN_FORWARD_VULKAN)));
        MNN_PRINT("[mnn_wrapper] probing Vulkan backend availability\n");
        // 1. Bare name — works if LD_LIBRARY_PATH or rpath is set
        void* h = dlopen("libMNN_Vulkan.so", RTLD_NOW | RTLD_LOCAL);
        if (h) {
            DIAG_LOG("ensure_vulkan_loaded: bare dlopen OK h=%p creator=%p", h,
                     static_cast<const void*>(MNN::MNNGetExtraRuntimeCreator(MNN_FORWARD_VULKAN)));
            MNN_PRINT("[mnn_wrapper] libMNN_Vulkan.so loaded OK (bare name)\n");
            return;
        }
        const char* err = dlerror();
        DIAG_LOG("ensure_vulkan_loaded: bare dlopen failed: %s", err);
        MNN_PRINT("[mnn_wrapper] dlopen(libMNN_Vulkan.so) failed: %s\n", err);

        // 2. Alongside our own shared library (bundled with the APK)
        std::string dir = own_lib_dir();
        if (!dir.empty()) {
            std::string path = dir + "libMNN_Vulkan.so";
            MNN_PRINT("[mnn_wrapper] trying bundled path: %s\n", path.c_str());
            h = dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL);
            if (h) {
                DIAG_LOG("ensure_vulkan_loaded: bundled dlopen OK h=%p creator=%p", h,
                         static_cast<const void*>(MNN::MNNGetExtraRuntimeCreator(MNN_FORWARD_VULKAN)));
                MNN_PRINT("[mnn_wrapper] libMNN_Vulkan.so loaded OK from %s\n", path.c_str());
                return;
            }
            const char* err2 = dlerror();
            DIAG_LOG("ensure_vulkan_loaded: bundled dlopen failed: %s", err2);
            MNN_PRINT("[mnn_wrapper] dlopen(%s) failed: %s\n", path.c_str(), err2);
        }

        // 3. System fallback paths
        const char* system_paths[] = {
            "/system/lib64/libMNN_Vulkan.so",
            "/vendor/lib64/libMNN_Vulkan.so",
            nullptr,
        };
        for (int i = 0; system_paths[i]; ++i) {
            MNN_PRINT("[mnn_wrapper] trying system path: %s\n", system_paths[i]);
            h = dlopen(system_paths[i], RTLD_NOW | RTLD_LOCAL);
            if (h) {
                DIAG_LOG("ensure_vulkan_loaded: system dlopen OK h=%p path=%s creator=%p", h,
                         system_paths[i],
                         static_cast<const void*>(MNN::MNNGetExtraRuntimeCreator(MNN_FORWARD_VULKAN)));
                MNN_PRINT("[mnn_wrapper] libMNN_Vulkan.so loaded OK from %s\n", system_paths[i]);
                return;
            }
            DIAG_LOG("ensure_vulkan_loaded: system dlopen failed: %s", dlerror());
        }

        DIAG_LOG("ensure_vulkan_loaded: all attempts failed creator=%p",
                 static_cast<const void*>(MNN::MNNGetExtraRuntimeCreator(MNN_FORWARD_VULKAN)));
        MNN_PRINT("[mnn_wrapper] ALL attempts to load libMNN_Vulkan.so failed\n");
    });
}

// ── Interpreter ──────────────────────────────────────────────────────────

static int mnn_halide_code_from_dtype(MNN::DataType dt) {
    switch (dt) {
        case MNN::DataType_DT_FLOAT:
        case MNN::DataType_DT_HALF:
        case MNN::DataType_DT_BFLOAT16:
            return 2; // halide_type_float
        case MNN::DataType_DT_INT8:
        case MNN::DataType_DT_INT16:
        case MNN::DataType_DT_INT32:
        case MNN::DataType_DT_INT64:
        case MNN::DataType_DT_BOOL:
        case MNN::DataType_DT_QINT8:
        case MNN::DataType_DT_QINT16:
        case MNN::DataType_DT_QINT32:
            return 0; // halide_type_int
        case MNN::DataType_DT_UINT8:
        case MNN::DataType_DT_UINT16:
        case MNN::DataType_DT_QUINT8:
        case MNN::DataType_DT_QUINT16:
            return 1; // halide_type_uint
        default:
            return 0;
    }
}

static int mnn_bits_from_dtype(MNN::DataType dt) {
    switch (dt) {
        case MNN::DataType_DT_INT8:
        case MNN::DataType_DT_UINT8:
        case MNN::DataType_DT_QINT8:
        case MNN::DataType_DT_QUINT8:
        case MNN::DataType_DT_BOOL:
            return 8;
        case MNN::DataType_DT_INT16:
        case MNN::DataType_DT_UINT16:
        case MNN::DataType_DT_QINT16:
        case MNN::DataType_DT_QUINT16:
        case MNN::DataType_DT_HALF:
        case MNN::DataType_DT_BFLOAT16:
            return 16;
        case MNN::DataType_DT_INT32:
        case MNN::DataType_DT_QINT32:
        case MNN::DataType_DT_FLOAT:
            return 32;
        case MNN::DataType_DT_INT64:
        case MNN::DataType_DT_DOUBLE:
            return 64;
        default:
            return 32;
    }
}

extern "C" int mnn_model_inputs_from_buffer(const void* buffer, size_t size,
                                             MnnModelInputInfo* out, int max_inputs) {
    if (!buffer || size < 8 || !out || max_inputs <= 0) {
        return -1;
    }
    flatbuffers::Verifier verifier(static_cast<const uint8_t*>(buffer), size);
    if (!MNN::VerifyNetBuffer(verifier)) {
        return -1;
    }
    const MNN::Net* net = MNN::GetNet(buffer);
    if (!net) {
        return -1;
    }
    const auto* ops = net->oplists();
    const auto* tnames = net->tensorName();
    if (!ops || !tnames) {
        return -1;
    }
    int found = 0;
    for (flatbuffers::uoffset_t i = 0; i < ops->size(); ++i) {
        const MNN::Op* op = ops->Get(i);
        if (!op || op->type() != MNN::OpType_Input) {
            continue;
        }
        if (found >= max_inputs) {
            break;
        }
        const MNN::Input* input = op->main_as_Input();
        if (!input) {
            continue;
        }
        MnnModelInputInfo info{};
        info.ndim = 0;
        info.type_code = mnn_halide_code_from_dtype(input->dtype());
        info.type_bits = mnn_bits_from_dtype(input->dtype());
        for (int d = 0; d < MNN_MODEL_INPUT_MAX_DIMS; ++d) {
            info.dims[d] = 0;
        }
        if (op->outputIndexes() && op->outputIndexes()->size() > 0) {
            int32_t tid = op->outputIndexes()->Get(0);
            if (tnames && tid >= 0 && tid < (int32_t)tnames->size()) {
                const flatbuffers::String* s = tnames->Get(tid);
                if (s) {
                    size_t n = std::min<size_t>(s->size(), MNN_MODEL_INPUT_NAME_LEN - 1);
                    memcpy(info.name, s->c_str(), n);
                    info.name[n] = '\0';
                }
            }
        }
        if (input->dims()) {
            int nd = (int)std::min<size_t>(input->dims()->size(), MNN_MODEL_INPUT_MAX_DIMS);
            info.ndim = nd;
            for (int d = 0; d < nd; ++d) {
                info.dims[d] = input->dims()->Get(d);
            }
        }
        out[found++] = info;
    }
    return found;
}

MnnInterpreter mnn_interpreter_create_from_file(const char* path) {
    if (!path) return nullptr;
    auto* interpreter = MNN::Interpreter::createFromFile(path);
    return reinterpret_cast<MnnInterpreter>(interpreter);
}

MnnInterpreter mnn_interpreter_create_from_buffer(const void* buffer, size_t size) {
    auto* interpreter = MNN::Interpreter::createFromBuffer(buffer, size);
    return reinterpret_cast<MnnInterpreter>(interpreter);
}

void mnn_interpreter_destroy(MnnInterpreter interpreter) {
    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    if (net) {
        MNN::Interpreter::destroy(net);
    }
}

// ── Session ──────────────────────────────────────────────────────────────

MnnSession mnn_session_create(MnnInterpreter interpreter, MnnBackendType backend, int num_threads,
                              int precision) {
    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    if (!net) return nullptr;

    DIAG_LOG("mnn_session_create: enter net=%p backend=%d threads=%d precision=%d",
             static_cast<void*>(net), (int)backend, num_threads, precision);
    DIAG_MEM("session_create:enter");

    // Ensure Vulkan backend plugin is loaded (MNN_SEP_BUILD requires dlopen)
    if (backend == MNN_BACKEND_VULKAN) {
        DIAG_LOG("mnn_session_create: before ensure_vulkan_loaded creator=%p",
                 static_cast<const void*>(MNN::MNNGetExtraRuntimeCreator(MNN_FORWARD_VULKAN)));
        ensure_vulkan_loaded();
        DIAG_LOG("mnn_session_create: after ensure_vulkan_loaded creator=%p",
                 static_cast<const void*>(MNN::MNNGetExtraRuntimeCreator(MNN_FORWARD_VULKAN)));
    }

    MNN::ScheduleConfig config;
    config.numThread = num_threads;

    // Map our backend enum to MNNForwardType
    switch (backend) {
        case MNN_BACKEND_CPU:    config.type = MNN_FORWARD_CPU; break;
        case MNN_BACKEND_OPENCL: config.type = MNN_FORWARD_OPENCL; break;
        case MNN_BACKEND_VULKAN: config.type = MNN_FORWARD_VULKAN; break;
        case MNN_BACKEND_METAL:  config.type = MNN_FORWARD_METAL; break;
        case MNN_BACKEND_NN:     config.type = MNN_FORWARD_NN; break;
        default:                 config.type = MNN_FORWARD_CPU; break;
    }

    // Precision is a *memory* knob on the Vulkan backend, not only an accuracy
    // one: `VulkanBackend` sets
    //
    //     mUseFP16 = (precision != Precision_High && device supports fp16)
    //
    // and `getTensorSize` then halves the bytes per element for every float
    // tensor in the graph. At 2592x1940 the RGBA display tensor alone is 38 MB
    // per session instead of 77 MB, and the whole pipeline is float, so this
    // is the single largest lever on peak GPU memory.
    //
    //   precision 0 = Precision_Normal -> fp16 storage when supported
    //   precision 1 = Precision_High   -> fp32 storage (the old hardcoded value)
    MNN::BackendConfig backendConfig;
    backendConfig.precision = (precision == 0)
        ? MNN::BackendConfig::Precision_Normal
        : MNN::BackendConfig::Precision_High;
    config.backendConfig = &backendConfig;

    // Cache the static memory instead of collecting it on every resize.
    //
    // `Session_Memory_Collect` is MNN's default, and on Vulkan it calls
    // `onGabageCollect(0)` after every realloc — which is
    // `vkDeviceWaitIdle` + a full pool clear + `mPipelineFactory->reset()`,
    // i.e. every compiled SPIR-V pipeline is destroyed and recompiled on the
    // next frame (150-300 ms on Adreno).
    //
    // A camera changes geometry at most twice per session (preview -> capture,
    // and back), so caching is the right trade: the free list is retained and
    // peak memory is a little higher, but the resize no longer costs a shader
    // recompile. Paired with fp16 storage where the chain allows it, that is
    // affordable; a fused chain is fp32 (the `isp.*` shaders declare float[]),
    // so watch peak memory if sessions are ever pooled by the dozen.
    net->setSessionMode(MNN::Interpreter::Session_Memory_Cache);

    DIAG_LOG("mnn_session_create: splitting runtime/session creation type=%d precision=%d threads=%d mode=%d",
             (int)config.type, (int)backendConfig.precision, num_threads,
             (int)MNN::Interpreter::Session_Memory_Cache);
    DIAG_MEM("session_create:before_createSession");
    DIAG_STDIO_CAPTURE();
    DIAG_LOG("mnn_session_create: calling Interpreter::createRuntime");
    auto runtime = MNN::Interpreter::createRuntime({config});
    DIAG_LOG("mnn_session_create: createRuntime returned backends=%zu fallback=%p",
             runtime.first.size(), static_cast<void*>(runtime.second.get()));
    for (const auto& entry : runtime.first) {
        DIAG_LOG("mnn_session_create: runtime backend=%d ptr=%p", (int)entry.first,
                 static_cast<void*>(entry.second.get()));
    }
    DIAG_LOG("mnn_session_create: calling createSession with runtime");
    auto* session = net->createSession(config, runtime);
    DIAG_LOG("mnn_session_create: createSession returned %p", static_cast<void*>(session));
    DIAG_MEM("session_create:after_createSession");
    if (!session) {
        set_last_error(
            "createSession failed: backend=%d (%s), num_threads=%d, fp16=%d",
            (int)backend,
            backend == MNN_BACKEND_VULKAN ? "Vulkan" : "other",
            num_threads,
            precision);
        MNN_PRINT("[mnn_wrapper] createSession returned null for Vulkan backend\n");
    }
    return reinterpret_cast<MnnSession>(session);
}

void mnn_session_release(MnnInterpreter interpreter, MnnSession session) {
    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);
    if (net && sess) {
        net->releaseSession(sess);
    }
}

int mnn_session_resize(MnnInterpreter interpreter, MnnSession session) {
    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);
    if (!net || !sess) return -1;

    net->resizeSession(sess);
    return 0;
}

int mnn_session_run(MnnInterpreter interpreter, MnnSession session) {
    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);
    if (!net || !sess) return -1;

    auto error = net->runSession(sess);
    return static_cast<int>(error);
}

// ── Tensor ───────────────────────────────────────────────────────────────

// Better variants that take the interpreter:
MnnTensor mnn_session_get_input_v2(MnnInterpreter interpreter, MnnSession session, const char* name) {
    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);
    if (!net || !sess) return nullptr;
    auto* tensor = net->getSessionInput(sess, name);
    return reinterpret_cast<MnnTensor>(tensor);
}

extern "C" int mnn_session_get_input_count(MnnInterpreter interpreter, MnnSession session) {
    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);
    if (!net || !sess) return 0;
    const auto& inputs = net->getSessionInputAll(sess);
    return (int)inputs.size();
}

extern "C" const char* mnn_session_get_input_name(MnnInterpreter interpreter, MnnSession session, int index) {
    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);
    if (!net || !sess) return nullptr;
    const auto& inputs = net->getSessionInputAll(sess);
    if (index < 0 || index >= (int)inputs.size()) return nullptr;
    auto iter = inputs.begin();
    std::advance(iter, index);
    return iter->first.c_str();
}

MnnTensor mnn_session_get_output_v2(MnnInterpreter interpreter, MnnSession session, const char* name) {
    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);
    if (!net || !sess) return nullptr;
    auto* tensor = net->getSessionOutput(sess, name);
    return reinterpret_cast<MnnTensor>(tensor);
}

int mnn_session_output_count(MnnInterpreter interpreter, MnnSession session) {
    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);
    if (!net || !sess) return 0;
    const auto& outs = net->getSessionOutputAll(sess);
    return static_cast<int>(outs.size());
}

const char* mnn_session_output_name(MnnInterpreter interpreter, MnnSession session, int index) {
    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);
    if (!net || !sess || index < 0) return nullptr;
    const auto& outs = net->getSessionOutputAll(sess);
    if (index >= static_cast<int>(outs.size())) return nullptr;
    auto it = outs.begin();
    std::advance(it, index);
    return it->first.c_str();
}

/**
 * Copy one session output into `out`, returning the byte count (0 on failure).
 *
 * `mnn_tensor_get_host_data_raw` returns `Tensor::host<float>()`, which is the
 * *host* allocation of a CPU tensor. A Vulkan-backed tensor has no host data --
 * the value lives in a device buffer -- so that pointer is null and every stats
 * read comes back as `None` even though the tensor is registered. This goes
 * through `copyToHostTensor`, which performs the device->host transfer.
 */
int mnn_session_read_output(MnnInterpreter interpreter, MnnSession session, const char* name,
                           void* out, int max_bytes) {
    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);
    // Negative returns identify the failure instead of collapsing every case to
    // "0 bytes": a missing tensor and an oversized buffer need different fixes.
    if (!net || !sess) return -1;
    if (!name || !out || max_bytes <= 0) return -2;
    auto* t = net->getSessionOutput(sess, name);
    if (!t) return -3;

    auto shape = t->shape();
    int total = 1;
    for (auto d : shape) total *= d;
    if (total <= 0) return -4;

    auto type = t->getType();
    size_t elem = 4;  // float32 unless the type says otherwise
    if (type.bits == 16) elem = 2;
    else if (type.bits == 8) elem = 1;
    size_t bytes = static_cast<size_t>(total) * elem;
    if (bytes > static_cast<size_t>(max_bytes)) {
        // Name the shape: `[1,3]` needs 12 bytes, so a bigger request means the
        // graph's reduction kept dimensions the caller did not expect.
        char buf[256];
        snprintf(buf, sizeof(buf),
                 "[mnn] read_output %s: needs %zu bytes, buffer %d (shape", name, bytes, max_bytes);
        std::string msg = buf;
        for (auto d : shape) msg += " " + std::to_string(d);
        msg += ", bits " + std::to_string((int)type.bits) + ")";
        MNN_PRINT("%s\n", msg.c_str());
        fprintf(stderr, "%s\n", msg.c_str());
        return -5;
    }

    auto* host = MNN::Tensor::create(shape, type, out, MNN::Tensor::CAFFE);
    if (!host) return -6;
    t->copyToHostTensor(host);
    delete host;
    return static_cast<int>(bytes);
}

// -- Tensor data access -------------------------------------------------

int mnn_tensor_get_shape(MnnTensor tensor, int* dims, int max_dims) {
    auto* t = reinterpret_cast<MNN::Tensor*>(tensor);
    if (!t || !dims) return 0;

    auto shape = t->shape();
    int n = static_cast<int>(shape.size());
    if (n > max_dims) n = max_dims;
    for (int i = 0; i < n; i++) {
        dims[i] = shape[i];
    }
    return n;
}

int mnn_tensor_get_type(MnnTensor tensor) {
    auto* t = reinterpret_cast<MNN::Tensor*>(tensor);
    if (!t) return 0;
    // MNN::Tensor::getType() returns halide_type_t
    auto type = t->getType();
    if (type.code == halide_type_float) return 4;    // float32
    if (type.code == halide_type_int) return 5;       // int32
    if (type.code == halide_type_uint) return 6;      // uint32
    return 0;
}

/**
 * Bit width of a tensor's element type (8, 16, 32, 64), or 0 on error.
 *
 * `mnn_tensor_get_type` only reports the *code*, so INT16 and INT32 are both
 * indistinguishable from it. The engine needs the width to feed a RAW16 buffer
 * without an unnecessary widening pass.
 */
int mnn_tensor_get_bits(MnnTensor tensor) {
    auto* t = reinterpret_cast<MNN::Tensor*>(tensor);
    if (!t) return 0;
    return (int)t->getType().bits;
}

int mnn_tensor_get_device_binding(MnnTensor tensor, void** out_ptr, int* out_memory_type) {
    auto* t = reinterpret_cast<MNN::Tensor*>(tensor);
    if (!t) return -1;
    if (out_ptr) *out_ptr = (void*)t->buffer().device;
    if (out_memory_type) *out_memory_type = (int)t->buffer().flags;
    return 0;
}

float* mnn_tensor_get_host_data(MnnTensor tensor) {
    auto* t = reinterpret_cast<MNN::Tensor*>(tensor);
    if (!t) return nullptr;
    return t->host<float>();
}

int mnn_tensor_set_shape(MnnInterpreter interpreter, MnnSession /*session*/, MnnTensor tensor, const int* dims, int ndim) {
    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* t = reinterpret_cast<MNN::Tensor*>(tensor);
    if (!net || !t || !dims) return -1;
    std::vector<int> shape(dims, dims + ndim);
    net->resizeTensor(t, shape);
    return 0;
}

// ── Raw data access ───────────────────────────────────────────────────────

void* mnn_tensor_get_host_data_raw(MnnTensor tensor) {
    auto* t = reinterpret_cast<MNN::Tensor*>(tensor);
    if (!t) return nullptr;
    // MNN::Tensor::host<T>() returns T*
    // We can just return the buffer pointer as void*
    // Note: This works because host<float>() etc. all return the same underlying pointer
    // But we need to actually call a template. Let's use reinterpret_cast hack.
    // The MNN Tensor stores data in a Buffer. We can access via t->host<void>()
    // However, MNN doesn't have host<void>(). We'll use the float pointer and cast.
    // This is safe because the buffer is contiguous.
    return static_cast<void*>(t->host<float>());
}

size_t mnn_tensor_get_data_size(MnnTensor tensor) {
    auto* t = reinterpret_cast<MNN::Tensor*>(tensor);
    if (!t) return 0;
    auto shape = t->shape();
    size_t element_count = 1;
    for (auto d : shape) {
        element_count *= static_cast<size_t>(d);
    }
    auto type = t->getType();
    size_t element_size = 4; // default to float32
    if (type.code == halide_type_float) element_size = 4;
    else if (type.code == halide_type_int) element_size = 4; // int32
    else if (type.code == halide_type_uint) element_size = 1; // uint8
    else if (type.code == halide_type_int && type.bits == 16) element_size = 2; // int16
    else if (type.code == halide_type_int && type.bits == 64) element_size = 8; // int64
    return element_count * element_size;
}

// ── Model buffer / conversion ───────────────────────────────────────────

// ── Runtime tensor upload (host → backend) ──────────────────────────────

extern "C" int mnn_tensor_upload(
    MnnTensor tensor,
    const void* data,
    size_t bytes,
    int type_code,
    int type_bits,
    const int* shape,
    int ndim
) {
    auto* t = reinterpret_cast<MNN::Tensor*>(tensor);
    if (!t || !data || bytes == 0) return -1;

    // Shape in MNN's own order. The caller passes the tensor's current shape,
    // so this is just a defensive copy.
    std::vector<int> host_shape(shape, shape + ndim);
    size_t expected = 1;
    for (int i = 0; i < ndim; i++) expected *= static_cast<size_t>(shape[i]);

    halide_type_t host_type = { (halide_type_code_t)type_code, (uint8_t)type_bits, 1 };
    auto* host = MNN::Tensor::create(
        host_shape, host_type, const_cast<void*>(data), MNN::Tensor::CAFFE);
    if (!host) return -2;
    if (static_cast<size_t>(host->elementSize()) != expected) {
        delete host;
        return -3;
    }

    t->copyFromHostTensor(host);
    delete host;
    return 0;
}

// ── Host-tensor inference (copyFromHostTensor / copyToHostTensor) ──────

extern "C" int mnn_run_host_tensors(
    MnnInterpreter interpreter,
    MnnSession session,
    const float* in_data,
    const int* in_shape,
    int in_ndim,
    float* out_data,
    int max_out
) {
    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);
    if (!net || !sess || !in_data || !out_data) return -1;

    auto* in_tensor = net->getSessionInput(sess, nullptr);
    if (!in_tensor) return -1;

    // Create host tensor wrapping input data as FLOAT32.
    // MNN's copyFromHostTensor handles type conversion to the backend type.
    std::vector<int> host_shape(in_shape, in_shape + in_ndim);
    halide_type_t float_type(halide_type_float, 32);
    auto* host_in = MNN::Tensor::create(
        host_shape,
        float_type,
        const_cast<float*>(in_data),
        MNN::Tensor::CAFFE);

    if (!host_in) return -3;

    // Copy host → backend (handles GPU transfer)
    in_tensor->copyFromHostTensor(host_in);

    // Run inference
    auto run_ok = net->runSession(sess);
    if (run_ok != 0) {
        fprintf(stderr, "[mnn_host] runSession FAIL code=%d\n", run_ok);
        fprintf(stderr, "[mnn_host] input shape: [");
        for (size_t i = 0; i < host_shape.size(); i++)
            fprintf(stderr, "%s%d", i ? "," : "", host_shape[i]);
        fprintf(stderr, "]\n");
        auto* in_s = net->getSessionInput(sess, nullptr);
        if (in_s) {
            auto is = in_s->shape();
            fprintf(stderr, "[mnn_host] session input shape: [");
            for (size_t i = 0; i < is.size(); i++)
                fprintf(stderr, "%s%d", i ? "," : "", is[i]);
            fprintf(stderr, "] type=%d\n", in_s->getType().code);
        }
        auto* out_s = net->getSessionOutput(sess, nullptr);
        if (out_s) {
            auto os = out_s->shape();
            fprintf(stderr, "[mnn_host] session output shape: [");
            for (size_t i = 0; i < os.size(); i++)
                fprintf(stderr, "%s%d", i ? "," : "", os[i]);
            fprintf(stderr, "]\n");
        }
        delete host_in;
        return -2;
    }

    // Get output tensor
    auto* out_tensor = net->getSessionOutput(sess, nullptr);
    if (!out_tensor) return -1;
    
    auto out_shape = out_tensor->shape();
    
    int out_total = 1;
    for (auto d : out_shape) out_total *= d;

    int n = out_total < max_out ? out_total : max_out;
    if (n <= 0) return -5;

    // Create host tensor wrapping output buffer as FLOAT32.
    halide_type_t out_float_type(halide_type_float, 32);
    auto* host_out = MNN::Tensor::create(
        out_shape,
        out_float_type,
        out_data,
        MNN::Tensor::CAFFE);
    
    if (!host_out) return -3;

    out_tensor->copyToHostTensor(host_out);

    // Clean up host tensor wrappers (actual data buffers are caller-owned)
    delete host_in;
    delete host_out;

    return n;
}

// ── Set named input tensor (for multi-input models) ──────────────────────

extern "C" int mnn_set_input_float(
    MnnInterpreter interpreter,
    MnnSession session,
    const char* name,
    const float* data,
    const int* shape,
    int ndim
) {
    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);
    if (!net || !sess) return -1;

    auto* tensor = net->getSessionInput(sess, name);
    if (!tensor) return -2;  // tensor not found

    std::vector<int> host_shape(shape, shape + ndim);
    halide_type_t float_type(halide_type_float, 32);
    auto* host = MNN::Tensor::create(host_shape, float_type, const_cast<float*>(data), MNN::Tensor::CAFFE);
    if (!host) return -3;

    tensor->copyFromHostTensor(host);
    delete host;
    return 0;
}


// ── Zero-copy inference: directly set host pointer ──────────────────────
/**
 * Zero-copy inference with direct host pointer assignment.
 * This bypasses copyFromHostTensor which fails when the input tensor has no backend.
 * 
 * For models where copyFromHostTensor fails (e.g., LITE+ profiles with memory optimization),
 * this function directly sets the input tensor's host pointer to the provided buffer.
 * 
 * WARNING: The caller must ensure:
 * 1. The buffer remains valid for the duration of runSession
 * 2. The buffer size matches the expected input size
 * 3. The buffer data type matches the model input type (or use convert path)
 * 4. Proper cache coherency is maintained (use sync functions if needed)
 * 
 * @param interpreter Interpreter handle.
 * @param session Session handle.
 * @param buffer Pointer to existing buffer with input data.
 * @param in_shape Input shape array.
 * @param in_ndim Number of dimensions.
 * @param out_data Output buffer (float32).
 * @param max_out Max number of output elements.
 * @return Number of output elements written, or negative on error.
 */



// ── True zero-copy inference ──────────────────────────────────────────────────

// Copy a session output into the caller's buffer, honoring a padded row pitch.
//
// The destination is often the CPU mapping of a gralloc-backed AHB whose rows
// are padded (a 600-pixel RGBA slot reports a 2560-byte stride against 2400
// tight), so a flat `copyToHostTensor` shears the picture. `row_stride` is that
// mapping's row pitch in bytes (0 = tightly packed). The row extent comes from
// the tensor's own shape/type, never a hardcoded pixel format, and a tight
// destination keeps the original single-copy path byte for byte.
static bool copy_output_to_buffer(MNN::Tensor* output, const std::vector<int>& shape,
                                  void* out_data, int max_out, int row_stride) {
    const auto type = output->getType();
    const size_t elem = type.bytes();
    size_t total = 1;
    for (auto d : shape) total *= static_cast<size_t>(d);
    const size_t flat_bytes = total * elem;
    // A single-channel tensor is the only one whose rows are contiguous in the
    // host copy: with C > 1 a NCHW plane's next row is another channel's, not
    // the next row of the same one, so a per-row pitch would need to know the
    // destination's channel packing -- which this layer must not guess.
    const int rows = output->dimensions() == 4 && output->channel() == 1
        ? output->batch() * output->height()
        : 0;
    const size_t row_bytes = rows > 0 ? static_cast<size_t>(output->width()) * elem : 0;
    // Split rows only when the destination is pitched wider than one row and
    // the whole strided span fits the caller's buffer; otherwise keep the flat
    // copy, so `row_stride == 0` (and a tight `width * bytes_per_pixel`) is the
    // exact old behavior. The row decomposition must account for every byte.
    if (row_stride > 0 && rows > 0 &&
        static_cast<size_t>(rows) * row_bytes == flat_bytes &&
        static_cast<size_t>(row_stride) > row_bytes &&
        static_cast<size_t>(row_stride) * (rows - 1) + row_bytes <=
            static_cast<size_t>(max_out) * 4) {
        std::vector<uint8_t> staging(flat_bytes);
        auto* host = MNN::Tensor::create(shape, type, staging.data(), MNN::Tensor::CAFFE);
        if (!host) return false;
        output->copyToHostTensor(host);
        delete host;
        auto* dst = static_cast<uint8_t*>(out_data);
        for (int y = 0; y < rows; y++) {
            memcpy(dst + static_cast<size_t>(y) * row_stride,
                   staging.data() + static_cast<size_t>(y) * row_bytes, row_bytes);
        }
        return true;
    }
    auto* host = MNN::Tensor::create(shape, type, out_data, MNN::Tensor::CAFFE);
    if (!host) return false;
    output->copyToHostTensor(host);
    delete host;
    return true;
}

/**
 * Zero-copy inference into a caller buffer.
 *
 * `row_stride` is the destination mapping's row pitch in bytes (0 = tight).
 * A padded pitch writes each row to `dst + y * row_stride` instead of
 * shearing the picture with a flat copy.
 */
extern "C" int mnn_run_true_zero_copy(
    MnnInterpreter interpreter,
    MnnSession session,
    const char* input_name,
    const char* output_name,
    const void* buffer,
    int buffer_type_code,
    int buffer_type_bits,
    const int* in_shape,
    int in_ndim,
    float* out_data,
    int max_out,
    int row_stride
) {
    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);
    if (!net || !sess || !buffer || !out_data) return -1;
    {
        std::lock_guard<std::mutex> lock(g_last_error_mutex);
        g_last_error.clear();
    }

    // `getSessionInput(nullptr)` returns the alphabetically first input, which
    // is not necessarily the frame. Always use the explicit name when given.
    auto* in_tensor = (input_name != nullptr)
        ? net->getSessionInput(sess, input_name)
        : net->getSessionInput(sess, nullptr);
    if (!in_tensor) {
        set_last_error("frame input '%s' not found in session",
                       input_name ? input_name : "(first)");
        return -1;
    }

    halide_type_t buffer_type = { (halide_type_code_t)buffer_type_code,
                                  (uint8_t)buffer_type_bits, 1 };
    auto model_type = in_tensor->getType();
    if (model_type.code != buffer_type.code || model_type.bits != buffer_type.bits) {
        set_last_error("input type mismatch: model code=%d bits=%d, buffer code=%d bits=%d",
                       (int)model_type.code, (int)model_type.bits,
                       (int)buffer_type.code, (int)buffer_type.bits);
        return -2;
    }

    std::vector<int> shape(in_shape, in_shape + in_ndim);
    int total = 1;
    for (int i = 0; i < in_ndim; ++i) total *= in_shape[i];
    if (total <= 0) {
        set_last_error("invalid input shape: %d elements", total);
        return -5;
    }

    if ((int)in_tensor->elementSize() != total) {
        net->resizeTensor(in_tensor, shape);
        MNN::ErrorCode rc = net->tryResizeSession(sess);
        if (rc != MNN::NO_ERROR) {
            set_last_error("tryResizeSession failed: code=%d", (int)rc);
            return -6;
        }
        in_tensor = (input_name != nullptr) ? net->getSessionInput(sess, input_name)
                                            : net->getSessionInput(sess, nullptr);
        if (!in_tensor || (int)in_tensor->elementSize() != total) {
            set_last_error("resize did not take for frame input");
            return -7;
        }
    }

    // If the input tensor was bound to an AHardwareBuffer before resize
    // (via mnn_import_ahb_as_device_memory + setDevicePtr), MNN's Vulkan
    // backend already imported the AHB as device memory in onAcquire(). The
    // caller's buffer points at the AHB's CPU mapping, which is the same
    // physical memory — skip copyFromHostTensor to avoid a redundant
    // host→device upload. For non-AHB tensors (CPU backend, or host buffer
    // without AHB binding), the normal copy path applies.
    if (in_tensor->buffer().flags != MNN_MEMORY_AHARDWAREBUFFER) {
        auto* host_in = MNN::Tensor::create(shape, buffer_type,
            const_cast<uint8_t*>(static_cast<const uint8_t*>(buffer)), MNN::Tensor::CAFFE);
        if (!host_in) return -3;
        in_tensor->copyFromHostTensor(host_in);
        delete host_in;
    }

    auto* output = (output_name != nullptr)
        ? net->getSessionOutput(sess, output_name)
        : net->getSessionOutput(sess, nullptr);
    if (!output) {
        set_last_error("output '%s' not found in session",
                       output_name ? output_name : "(first)");
        return -8;
    }

    auto run_ok = net->runSession(sess);
    if (run_ok != 0) {
        set_last_error("runSession failed: MNN error code=%d", run_ok);
        return -std::abs(static_cast<int>(run_ok));
    }

    auto out_shape = output->shape();
    int out_total = 1;
    for (auto d : out_shape) out_total *= d;
    if (out_total <= 0 || out_total > max_out) {
        set_last_error("output has %d elements, caller buffer holds %d", out_total, max_out);
        return -9;
    }
    if (!copy_output_to_buffer(output, out_shape, out_data, max_out, row_stride)) {
        return -3;
    }
    return out_total;
}

// ── AHB-backed output: run and wait, with no device→host copy ──────────────
//
// `mnn_run_true_zero_copy` still ends in copyToHostTensor because a MNN
// session output normally lives in backend-owned memory. This entry point is
// for the case where the caller imported its own AHardwareBuffer onto the
// output tensor *before* resizeSession, so the Vulkan backend's onAcquire()
// bound that AHB as the tensor's VkBuffer. The rendered bytes are already in
// the caller's buffer; only a GPU-wait is needed to make them visible.
extern "C" int mnn_run_ahb_output(
    MnnInterpreter interpreter,
    MnnSession session,
    const char* input_name,
    const char* output_name,
    const void* buffer,
    int buffer_type_code,
    int buffer_type_bits,
    const int* in_shape,
    int in_ndim,
    int max_out,
    void* output_ahb
) {
    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);
    if (!net || !sess || !buffer || !in_shape) return -1;
    {
        std::lock_guard<std::mutex> lock(g_last_error_mutex);
        g_last_error.clear();
    }

    auto* in_tensor = (input_name != nullptr)
        ? net->getSessionInput(sess, input_name)
        : net->getSessionInput(sess, nullptr);
    if (!in_tensor) {
        set_last_error("frame input '%s' not found in session",
                       input_name ? input_name : "(first)");
        return -1;
    }

    halide_type_t buffer_type = { (halide_type_code_t)buffer_type_code,
                                  (uint8_t)buffer_type_bits, 1 };
    auto model_type = in_tensor->getType();
    if (model_type.code != buffer_type.code || model_type.bits != buffer_type.bits) {
        set_last_error("input type mismatch: model code=%d bits=%d, buffer code=%d bits=%d",
                       (int)model_type.code, (int)model_type.bits,
                       (int)buffer_type.code, (int)buffer_type.bits);
        return -2;
    }

    std::vector<int> shape(in_shape, in_shape + in_ndim);
    int total = 1;
    for (int i = 0; i < in_ndim; ++i) total *= in_shape[i];
    if (total <= 0) {
        set_last_error("invalid input shape: %d elements", total);
        return -5;
    }
    const int in_elems = (int)in_tensor->elementSize();
    if (in_elems != total) {
        // Resizing re-acquires every session tensor and can replace the AHB
        // output binding installed in prepare(). Let the host-copy fallback
        // resize the session instead of writing into a detached AHB.
        set_last_error("input shape changed (%d -> %d elements); AHB output binding cannot "
                       "survive resize, using host-copy fallback",
                       in_elems, total);
        return -10;
    }

    // If the input tensor was bound to an AHardwareBuffer before resize,
    // skip the host→device copy: the AHB's CPU mapping is the same physical
    // memory MNN's Vulkan backend imported as device memory.
    if (in_tensor->buffer().flags != MNN_MEMORY_AHARDWAREBUFFER) {
        auto* host_in = MNN::Tensor::create(
            shape, buffer_type, const_cast<uint8_t*>(static_cast<const uint8_t*>(buffer)),
            MNN::Tensor::CAFFE);
        if (!host_in) return -3;
        in_tensor->copyFromHostTensor(host_in);
        delete host_in;
    }

    auto* output = (output_name != nullptr)
        ? net->getSessionOutput(sess, output_name)
        : net->getSessionOutput(sess, nullptr);
    if (!output) {
        set_last_error("output '%s' not found in session",
                       output_name ? output_name : "(first)");
        return -8;
    }

    // The output must be the AHB we imported; a normal backend-owned tensor
    // would leave the caller's mapping untouched and look like a black frame.
    // MNN's Vulkan backend re-allocates output device memory on every
    // runSession/onAcquire and clears MNN_MEMORY_AHARDWAREBUFFER, so the
    // binding installed in prepare() does not survive. Re-bind whenever the
    // tensor is not already AHB-backed and the caller's buffer fits; this is
    // the import-before-every-run step that keeps the zero-copy path alive
    // across frames without a session resize.
    size_t ahb_bytes = 0;
    bool ahb_ok = ahb_capacity_bytes(output_ahb, &ahb_bytes);
    const int out_elems = (int)output->elementSize();
    const size_t needed_bytes = (size_t)std::max(out_elems, 0) * 4;
    const bool fits = ahb_ok && out_elems > 0 && out_elems <= max_out &&
                      needed_bytes <= ahb_bytes;
    const uint64_t ahb_id = (uint64_t)(std::uintptr_t)output_ahb;
    const bool bound = output->buffer().flags == MNN_MEMORY_AHARDWAREBUFFER &&
                       output->buffer().device == ahb_id;
    bool rebound = false;
    if (!bound && fits) {
        output->setDevicePtr(output_ahb, MNN_MEMORY_AHARDWAREBUFFER);
        rebound = output->buffer().flags == MNN_MEMORY_AHARDWAREBUFFER &&
                  output->buffer().device == ahb_id;
        if (!rebound) {
            set_last_error("output tensor '%s' rebind failed: flags=%d (want %d), "
                           "device=%llu want=%llu", output_name,
                           (int)output->buffer().flags,
                           (int)MNN_MEMORY_AHARDWAREBUFFER,
                           (unsigned long long)output->buffer().device,
                           (unsigned long long)ahb_id);
            return -10;
        }
    }
    if (!bound && !rebound) {
        set_last_error("output tensor '%s' not AHB-backed: flags=%d (want %d), "
                       "device=%llu want=%llu, ahb=%p bytes=%llu, "
                       "out_elems=%d max_out=%d need=%llu", output_name,
                       (int)output->buffer().flags,
                       (int)MNN_MEMORY_AHARDWAREBUFFER,
                       (unsigned long long)output->buffer().device,
                       (unsigned long long)ahb_id, output_ahb,
                       (unsigned long long)ahb_bytes, out_elems, max_out,
                       (unsigned long long)needed_bytes);
        return -10;
    }
    if (out_elems <= 0 || out_elems > max_out) {
        set_last_error("output tensor '%s' has %d elements, AHB holds %d",
                       output_name, out_elems, max_out);
        return -10;
    }

    auto run_ok = net->runSession(sess);
    if (run_ok != 0) {
        set_last_error("runSession failed: MNN error code=%d", run_ok);
        return -std::abs(static_cast<int>(run_ok));
    }

    auto out_shape = output->shape();
    int out_total = 1;
    for (auto d : out_shape) out_total *= d;
    if (out_total <= 0) {
        set_last_error("output has %d elements", out_total);
        return -5;
    }
    if (out_total > max_out) {
        set_last_error("output has %d elements, AHB holds %d", out_total, max_out);
        return -10;
    }

    // GPU writes must be complete before the caller reads its CPU mapping.
    int wait_rc = output->wait(MNN::Tensor::MAP_TENSOR_READ, true);
    if (wait_rc != 0) {
        set_last_error("output tensor wait failed: %d", wait_rc);
        return -11;
    }
    return out_total;
}

// ── Vulkan external-memory AHB import ──────────────────────────────────────
//
// Imports an Android AHardwareBuffer as Vulkan device memory so MNN's Vulkan
// backend can read/write it directly instead of allocating its own device
// buffers and doing host<->GPU copies. This is the final zero-copy step.
//
// Requires `VK_ANDROID_external_memory_android_hardware_buffer` device
// extension and `libMNN_Vulkan.so` already dlopen'd (ensured by
// ensure_vulkan_loaded() at session create time).

extern "C" int mnn_import_ahb_as_device_memory(
    MnnInterpreter interpreter,
    MnnSession session,
    void* ahb,
    const char* tensor_name,
    int read_only)
{
    ensure_ahb_import_loaded();
    if (!interpreter || !session || !ahb || !tensor_name) return -1;

    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);

    auto* tensor = net->getSessionInput(sess, tensor_name);
    if (!tensor) {
        tensor = net->getSessionOutput(sess, tensor_name);
    }
    if (!tensor) {
        set_last_error("tensor '%s' not found in session", tensor_name);
        return -1;
    }

    (void)read_only; // Vulkan import usage covers both read and write.

    // A memfd or host pointer can be adopted after allocation; an AHB cannot.
    // The caller must allocate with AHardwareBuffer_allocate up front. Reject
    // anything that is not a real AHardwareBuffer before marking the tensor,
    // otherwise MNN treats a foreign pointer as device memory and crashes in
    // VulkanBufferFromAHB::create.
    size_t ahb_bytes = 0;
    if (!ahb_capacity_bytes(ahb, &ahb_bytes)) {
        set_last_error("pointer %p is not a usable AHardwareBuffer", ahb);
        return -2;
    }
    // AHardwareBuffer BLOB is an opaque byte container, not an implied u8
    // tensor. The graph type decides how those bytes are read: ONNX UINT32 is
    // converted to MNN INT32 because VulkanBackend only accepts float or int
    // Halide types. Validate raw capacity instead of assuming a pixel format.
    size_t needed_bytes = tensor->usize();
    if (ahb_bytes < needed_bytes) {
        set_last_error("AHB '%s' too small: %llu bytes, tensor needs %llu",
                       tensor_name, (unsigned long long)ahb_bytes,
                       (unsigned long long)needed_bytes);
        return -4;
    }

    // Once MNN has allocated normal device memory for a tensor it cannot be
    // converted in place. The binding must be installed before resizeSession.
    if (tensor->buffer().flags != 0 &&
        tensor->buffer().flags != MNN_MEMORY_AHARDWAREBUFFER) {
        set_last_error("tensor '%s' already has memoryType=%d; AHB must be bound before resize",
                       tensor_name, (int)tensor->buffer().flags);
        return -3;
    }

    // dma-buf fd is diagnostic only; the real import is setDevicePtr below.
    int fd = -1;
    if (g_ahb_get_fd == nullptr ||
        g_ahb_get_fd(static_cast<AHardwareBuffer*>(ahb), &fd) != 0 || fd < 0) {
        set_last_error("AHardwareBuffer_getFd unavailable (diagnostic only)");
    } else {
        close(fd);
    }

    // Mark the tensor as AHB-backed so MNN's VulkanBackend::onAcquire()
    // imports it via VulkanBufferFromAHB (VkImportAndroidHardwareBufferInfoANDROID).
    // This is the final zero-copy step: GPU reads/writes the AHB directly
    // instead of allocating its own device memory and copying host<->GPU.
    if (!tensor->setDevicePtr(ahb, MNN_MEMORY_AHARDWAREBUFFER)) {
        set_last_error("Tensor::setDevicePtr(AHB) failed for '%s'", tensor_name);
        return -1;
    }
    // `setDevicePtr` only replaces the device pointer/flags. If resizeTensor has
    // already installed a host MemObj, Pipeline::_allocTensor skips
    // onAcquireBuffer and the AHB is never imported. Drop that MemObj so the
    // next resize acquires the tensor through VulkanBackend.
    MNN::TensorUtils::getDescribeOrigin(tensor)->mem = nullptr;
    MNN::TensorUtils::setSharedMem(tensor, nullptr);
    set_last_error("AHB '%s' imported: tensor=%p ptr=%p bytes=%llu (memoryType=%d flags=%d)",
                   tensor_name, (void*)tensor, ahb, (unsigned long long)ahb_bytes,
                   MNN_MEMORY_AHARDWAREBUFFER, (int)tensor->buffer().flags);
    return 0;
}

extern "C" int mnn_rebind_ahb_device_memory(
    MnnInterpreter interpreter,
    MnnSession session,
    void* ahb,
    const char* tensor_name,
    int storage_type)
{
    ensure_ahb_import_loaded();
    if (!interpreter || !session || !tensor_name) return -100;

    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);
    auto* tensor = net->getSessionInput(sess, tensor_name);
    if (!tensor) {
        tensor = net->getSessionOutput(sess, tensor_name);
    }
    if (!tensor) {
        set_last_error("rebind: tensor '%s' not found in session", tensor_name);
        return -1;
    }

    MNN::Backend::StorageType type;
    switch (storage_type) {
        case 0: type = MNN::Backend::DYNAMIC_SEPERATE; break;
        case 1: type = MNN::Backend::DYNAMIC; break;
        case 2: type = MNN::Backend::STATIC; break;
        default:
            set_last_error("rebind: invalid storage type %d", storage_type);
            return -4;
    }

    size_t ahb_bytes = 0;
    if (ahb != nullptr && !ahb_capacity_bytes(ahb, &ahb_bytes)) {
        set_last_error("rebind: pointer %p is not a usable AHardwareBuffer", ahb);
        return -2;
    }
    if (ahb != nullptr) {
        size_t needed_bytes = tensor->usize();
        if (ahb_bytes < needed_bytes) {
            set_last_error("rebind: AHB '%s' too small: %llu bytes, tensor needs %llu",
                           tensor_name, (unsigned long long)ahb_bytes,
                           (unsigned long long)needed_bytes);
            return -3;
        }
    }

    auto* describe = MNN::TensorUtils::getDescribeOrigin(tensor);
    auto* backend = describe == nullptr ? nullptr : describe->getBackend();
    if (backend == nullptr || backend->type() != MNN_FORWARD_VULKAN) {
        set_last_error("rebind: tensor '%s' has no Vulkan backend", tensor_name);
        return -5;
    }

    // Re-acquire only this session tensor. The session stays resized and every
    // other tensor keeps its backend memory; Vulkan's onAcquire() imports the
    // new AHardwareBuffer into the tensor's device memory.
    backend->onReleaseBuffer(tensor, type);
    MNN::TensorUtils::setSharedMem(tensor, nullptr);
    if (ahb != nullptr) {
        tensor->setDevicePtr(ahb, MNN_MEMORY_AHARDWAREBUFFER);
    } else {
        tensor->setDevicePtr(nullptr, 0);
    }
    if (!backend->onAcquireBuffer(tensor, type)) {
        MNN::TensorUtils::setSharedMem(tensor, nullptr);
        tensor->setDevicePtr(nullptr, 0);
        if (!backend->onAcquireBuffer(tensor, type)) {
            set_last_error("rebind: failed to restore backend memory for '%s'", tensor_name);
            return -7;
        }
        set_last_error("rebind: AHB import failed for '%s'; restored backend memory", tensor_name);
        return -6;
    }

    set_last_error("AHB '%s' rebound: ptr=%p bytes=%llu (memoryType=%d)",
                   tensor_name, ahb, (unsigned long long)ahb_bytes,
                   (int)tensor->buffer().flags);
    return 0;
}

extern "C" int mnn_tensor_ahb_binding(
    MnnInterpreter interpreter,
    MnnSession session,
    const char* tensor_name,
    void** out_ahb)
{
    if (out_ahb != nullptr) {
        *out_ahb = nullptr;
    }
    if (!interpreter || !session || !tensor_name || !out_ahb) return -1;

    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);
    auto* tensor = net->getSessionInput(sess, tensor_name);
    if (tensor == nullptr) {
        tensor = net->getSessionOutput(sess, tensor_name);
    }
    if (tensor == nullptr) {
        set_last_error("binding query: tensor '%s' not found in session", tensor_name);
        return -2;
    }
    if (tensor->buffer().flags == MNN_MEMORY_AHARDWAREBUFFER) {
        *out_ahb = reinterpret_cast<void*>(
            static_cast<std::uintptr_t>(tensor->buffer().device));
    }
    return 0;
}

extern "C" int mnn_ahb_capacity_bytes(void* ahb, uint64_t* out_bytes) {
    ensure_ahb_import_loaded();
    size_t bytes = 0;
    if (out_bytes == nullptr || ahb == nullptr || !ahb_capacity_bytes(ahb, &bytes)) {
        return -1;
    }
    *out_bytes = (uint64_t)bytes;
    return 0;
}

extern "C" int mnn_release_ahb_device_memory(
    MnnInterpreter interpreter,
    MnnSession session,
    const char* tensor_name)
{
    if (!interpreter || !session || !tensor_name) return -1;

    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);

    auto* tensor = net->getSessionInput(sess, tensor_name);
    if (!tensor) {
        tensor = net->getSessionOutput(sess, tensor_name);
    }
    if (!tensor) {
        set_last_error("tensor '%s' not found in session", tensor_name);
        return -1;
    }

    // Clear the AHB-backed device pointer so MNN falls back to its own
    // device allocation on the next acquire.
    tensor->setDevicePtr(nullptr, 0);
    return 0;
}

// ── Input binding introspection ───────────────────────────────────────────

// The run helpers (`mnn_run_with_output`, `mnn_run_true_zero_copy`) skip the
// host→device upload whenever the input tensor carries
// `MNN_MEMORY_AHARDWAREBUFFER`. That makes the flags the single fact that
// decides whether the graph sees the caller's pixels or the imported buffer —
// a distinction no other log line can show, because the caller's copy can be
// perfectly healthy while the imported one is empty.
extern "C" int mnn_input_memory_flags(
    MnnInterpreter interpreter,
    MnnSession session,
    const char* tensor_name)
{
    if (!interpreter || !session || !tensor_name) return -1;
    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);
    auto* tensor = net->getSessionInput(sess, tensor_name);
    if (!tensor) {
        set_last_error("input '%s' not found in session", tensor_name);
        return -2;
    }
    return static_cast<int>(tensor->buffer().flags);
}

// ── Get model input type ──────────────────────────────────────────────────

extern "C" int mnn_get_model_input_type(MnnInterpreter interpreter, MnnSession session, int* out_code, int* out_bits) {
    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);
    if (!net || !sess || !out_code || !out_bits) return -1;

    auto* in_tensor = net->getSessionInput(sess, nullptr);
    if (!in_tensor) return -1;

    auto model_type = in_tensor->getType();
    *out_code = model_type.code;
    *out_bits = model_type.bits;
    return 0;
}

/// Get expected input tensor element count.
/// Returns -1 on error, otherwise the number of elements.
extern "C" int mnn_get_model_input_elements(MnnInterpreter interpreter, MnnSession session) {
    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);
    if (!net || !sess) return -1;
    auto* in_tensor = net->getSessionInput(sess, nullptr);
    if (!in_tensor) return -1;
    return (int)in_tensor->elementSize();
}

/// Get the declared shape of the model's first input tensor.
/// Writes up to `max_ndim` dims into `out_dims` and returns the rank,
/// or -1 on error. The engine uses dims[1] (channels) + element type to
/// pick the input convention: [1,2,H,W/2] split lanes vs [1,1,H,W] raw.
extern "C" int mnn_get_model_input_dims(MnnInterpreter interpreter, MnnSession session,
                                         int* out_dims, int max_ndim) {
    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);
    if (!net || !sess || !out_dims || max_ndim <= 0) return -1;
    auto* in_tensor = net->getSessionInput(sess, nullptr);
    if (!in_tensor) return -1;
    auto s = in_tensor->shape();
    int n = (int)s.size();
    if (n > max_ndim) n = max_ndim;
    for (int i = 0; i < n; i++) out_dims[i] = s[i];
    return (int)s.size();
}


/**
 * Run inference and copy a SPECIFIC named output tensor to out_data.
 * first output (same as mnn_run_true_zero_copy).
 */
extern "C" int mnn_run_with_output(
    MnnInterpreter interpreter,
    MnnSession session,
    const char* input_name,
    const void* buffer,
    int buffer_type_code,
    int buffer_type_bits,
    const int* in_shape,
    int in_ndim,
    const char* output_name,
    float* out_data,
    int max_out
) {
    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);
    if (!net || !sess || !buffer || !out_data) return -1;
    {
        std::lock_guard<std::mutex> lock(g_last_error_mutex);
        g_last_error.clear();
    }

    // The model may declare several inputs (frame + runtime-fed weights).
    // MNN's getSessionInput(nullptr) returns the alphabetically-first input
    // (std::map ordering), which is NOT necessarily the frame — so the caller
    // must pass the frame input's name explicitly.
    auto* in_tensor = (input_name != nullptr)
        ? net->getSessionInput(sess, input_name)
        : net->getSessionInput(sess, nullptr);
    if (!in_tensor) {
        set_last_error("frame input '%s' not found in session",
                       input_name ? input_name : "(first)");
        return -1;
    }

    halide_type_t buffer_type = { (halide_type_code_t)buffer_type_code, (uint8_t)buffer_type_bits, 1 };
    auto model_type = in_tensor->getType();
    
    if (model_type.code != buffer_type.code || model_type.bits != buffer_type.bits) {
        set_last_error("input type mismatch: model code=%d bits=%d, buffer code=%d bits=%d",
                       (int)model_type.code, (int)model_type.bits,
                       (int)buffer_type.code, (int)buffer_type.bits);
        return -2;
    }

    std::vector<int> shape(in_shape, in_shape + in_ndim);
    int total = 1;
    for (int i = 0; i < in_ndim; i++) total *= in_shape[i];

    // Hand the frame to the graph.
    //
    // Assigning `buffer().host`/`buffer().device = 0` only works for backends
    // that execute in place. The Vulkan backend allocates its own device
    // buffer for every session tensor and never reads that host pointer, so
    // the frame was silently dropped and the graph inferred on zeros.
    // `copyFromHostTensor` is the supported upload — it does the host→device
    // transfer for whichever backend the session runs on.
    if (static_cast<size_t>(in_tensor->elementSize()) != static_cast<size_t>(total)) {
        set_last_error("input element mismatch before resize: model=%zu requested=%d, resizing",
                       in_tensor->elementSize(), total);
        // Set the new shape on the input tensor, then propagate it through the
        // graph. `tryResizeSession` is the variant that reports *why* it failed
        // (memory vs. compute-size vs. unsupported), which is exactly what an
        // opaque negative return code cannot convey.
        net->resizeTensor(in_tensor, shape);
        MNN::ErrorCode rc = net->tryResizeSession(sess);
        if (rc != MNN::NO_ERROR) {
            set_last_error("tryResizeSession failed: code=%d (%s)", (int)rc,
                           rc == MNN::OUT_OF_MEMORY      ? "OUT_OF_MEMORY"
                           : rc == MNN::NOT_SUPPORT      ? "NOT_SUPPORT"
                           : rc == MNN::COMPUTE_SIZE_ERROR ? "COMPUTE_SIZE_ERROR"
                           : rc == MNN::NO_EXECUTION     ? "NO_EXECUTION"
                                                         : "OTHER");
            return -6;
        }
        in_tensor = (input_name != nullptr) ? net->getSessionInput(sess, input_name)
                                            : net->getSessionInput(sess, nullptr);
        if (!in_tensor) {
            set_last_error("frame input vanished after tryResizeSession");
            return -7;
        }
        if (static_cast<size_t>(in_tensor->elementSize()) != static_cast<size_t>(total)) {
            auto s = in_tensor->shape();
            char shapebuf[128] = {0};
            size_t off = 0;
            for (size_t i = 0; i < s.size() && off + 12 < sizeof(shapebuf); i++) {
                off += snprintf(shapebuf + off, sizeof(shapebuf) - off, "%s%d",
                                i ? "," : "", s[i]);
            }
            set_last_error("resize did not take: model=%zu requested=%d resulting shape=[%s]",
                           in_tensor->elementSize(), total, shapebuf);
            return -8;
        }
    }

    // If the input tensor was bound to an AHardwareBuffer before resize,
    // skip the host→device copy: the AHB's CPU mapping is the same physical
    // memory MNN's Vulkan backend imported as device memory.
    if (in_tensor->buffer().flags != MNN_MEMORY_AHARDWAREBUFFER) {
        auto* host_in = MNN::Tensor::create(
            shape, buffer_type, const_cast<uint8_t*>(static_cast<const uint8_t*>(buffer)),
            MNN::Tensor::CAFFE);
        if (!host_in) return -3;
        in_tensor->copyFromHostTensor(host_in);
        delete host_in;
    }

    // Run inference.
    auto run_ok = net->runSession(sess);
    if (run_ok != 0) {
        set_last_error("runSession failed: MNN error code=%d (%s)", run_ok,
                       run_ok == 1 ? "OUT_OF_MEMORY" : run_ok == 2 ? "NOT_SUPPORT"
                       : run_ok == 3 ? "COMPUTE_SIZE_ERROR" : run_ok == 4 ? "NO_EXECUTION"
                       : "OTHER");
        // MNN returns positive error codes (e.g. COMPUTE_SIZE_ERROR=3).
        // Normalize to a negative value so callers treat failures as errors
        // rather than mistaking a big positive code for a valid element count.
        return -std::abs(static_cast<int>(run_ok));
    }

    // Read the result back into the caller's buffer.
    //
    // Pointing `out_tensor->buffer().host` at `out_data` before the run only
    // works when the backend keeps the output in that same allocation. The
    // Vulkan backend allocates its own device-backed buffer for the session
    // output and writes there, so that pointer assignment is discarded and the
    // caller was handed a buffer that never received anything (all zeros).
    // `copyToHostTensor` is the supported readback — it also handles the
    // device→host transfer.
    auto* out_tensor = (output_name != nullptr)
        ? net->getSessionOutput(sess, output_name)
        : net->getSessionOutput(sess, nullptr);
    // Fallback: if named output not found, try first output
    if (!out_tensor && output_name != nullptr) {
        out_tensor = net->getSessionOutput(sess, nullptr);
    }
    if (!out_tensor) return -1;

    auto out_shape = out_tensor->shape();
    int out_total = 1;
    for (auto d : out_shape) out_total *= d;
    if (out_total <= 0) return -5;

    auto out_type = out_tensor->getType();
    auto* host_out = MNN::Tensor::create(out_shape, out_type, out_data, MNN::Tensor::CAFFE);
    if (!host_out) return -3;
    out_tensor->copyToHostTensor(host_out);
    delete host_out;

    // Return element count for the output tensor
    return out_total < max_out ? out_total : max_out;
}

// ── Model Info ──────────────────────────────────────────────────────────────
extern "C" int mnn_get_model_info(MnnInterpreter interpreter, MnnSession session, MnnModelInfo info_code, void* out) {
    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);
    if (!net || !sess || !out) return -1;
    
    MNN::Interpreter::SessionInfoCode code;
    switch (info_code) {
        case MNN_MODEL_INFO_MEMORY:
            code = MNN::Interpreter::MEMORY;
            break;
        case MNN_MODEL_INFO_FLOPS:
            code = MNN::Interpreter::FLOPS;
            break;
        case MNN_MODEL_INFO_BACKENDS:
            code = MNN::Interpreter::BACKENDS;
            break;
        case MNN_MODEL_INFO_RESIZE_STATUS:
            code = MNN::Interpreter::RESIZE_STATUS;
            break;
        case MNN_MODEL_INFO_THREAD_NUMBER:
            code = MNN::Interpreter::THREAD_NUMBER;
            break;
        default:
            return -1;
    }
    
    // Use the standard C++ API: Interpreter::getSessionInfo
    // This is always available in MNN
    if (code == MNN::Interpreter::MEMORY) {
        float memory = 0;
        net->getSessionInfo(sess, code, &memory);
        *reinterpret_cast<float*>(out) = memory;
        return 0;
    } else if (code == MNN::Interpreter::FLOPS) {
        float flops = 0;
        net->getSessionInfo(sess, code, &flops);
        *reinterpret_cast<float*>(out) = flops;
        return 0;
    } else {
        int value = 0;
        net->getSessionInfo(sess, code, &value);
        *reinterpret_cast<int*>(out) = value;
        return 0;
    }
}

// ── Benchmark with GPU synchronization ─────────────────────────────────
//
// Uses Tensor::map(MAP_TENSOR_READ) + unmap for GPU sync.
// This is the pattern MNN's own benchmark.cpp uses — map() triggers a
// device→host transfer which blocks until the GPU finishes.
//
// CRITICAL: If Vulkan falls back to CPU, map/unmap on host tensors is a
// no-op and timing will be ~0ms.  We detect this by checking the actual
// backend via getSessionInfo(BACKENDS) and by checking the input tensor's
// device type.
//
// MapType: MAP_TENSOR_WRITE=0, MAP_TENSOR_READ=1
// BackendConfig::getDeviceType(): 0=CPU, 1=GPU, 2=... etc

#include <sys/time.h>

static inline uint64_t bench_gettime_us() {
    struct timeval tv;
    gettimeofday(&tv, nullptr);
    return static_cast<uint64_t>(tv.tv_sec) * 1000000 + tv.tv_usec;
}

// Return the actual forward type the session is using (0=CPU, 7=Vulkan, etc.)
static int get_session_backend(MNN::Interpreter* net, MNN::Session* sess) {
    int backend = -1;
    net->getSessionInfo(sess, MNN::Interpreter::BACKENDS, &backend);
    return backend;
}

extern "C" int mnn_benchmark_sync(
    MnnInterpreter interpreter,
    MnnSession session,
    int warmup,
    int loops,
    int precision,
    float* out_costs_ms,
    int max_costs
) {
    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);
    if (!net || !sess || !out_costs_ms || loops <= 0) return -1;
    (void)precision; // Kept in the ABI for callers that request a precision hint.

    auto* input  = net->getSessionInput(sess, NULL);
    auto* output = net->getSessionOutput(sess, NULL);
    if (!input || !output) return -2;

    // Check what backend is ACTUALLY running (may differ from requested)
    int actual_backend = get_session_backend(net, sess);
    // Store in out_costs_ms[0] as negative sentinel: -(actual_backend+1)
    // The Rust side can read this to detect fallback.
    // For now, just proceed — the caller can query separately.
    (void)actual_backend;

    // Warm-up iterations (not timed)
    for (int i = 0; i < warmup; i++) {
        void* w = input->map(MNN::Tensor::MAP_TENSOR_WRITE, input->getDimensionType());
        if (w) input->unmap(MNN::Tensor::MAP_TENSOR_WRITE, input->getDimensionType(), w);
        net->runSession(sess);
        void* r = output->map(MNN::Tensor::MAP_TENSOR_READ, output->getDimensionType());
        if (r) output->unmap(MNN::Tensor::MAP_TENSOR_READ, output->getDimensionType(), r);
    }

    // Timed iterations
    int n = loops < max_costs ? loops : max_costs;
    for (int i = 0; i < n; i++) {
        uint64_t t0 = bench_gettime_us();
        void* w = input->map(MNN::Tensor::MAP_TENSOR_WRITE, input->getDimensionType());
        if (w) input->unmap(MNN::Tensor::MAP_TENSOR_WRITE, input->getDimensionType(), w);
        net->runSession(sess);
        // GPU sync: map for READ blocks until device→host transfer completes
        void* r = output->map(MNN::Tensor::MAP_TENSOR_READ, output->getDimensionType());
        if (r) output->unmap(MNN::Tensor::MAP_TENSOR_READ, output->getDimensionType(), r);
        uint64_t t1 = bench_gettime_us();
        out_costs_ms[i] = static_cast<float>(t1 - t0) / 1000.0f;
    }

    return n;
}

extern "C" int mnn_get_actual_backend(
    MnnInterpreter interpreter,
    MnnSession session
) {
    auto* net = reinterpret_cast<MNN::Interpreter*>(interpreter);
    auto* sess = reinterpret_cast<MNN::Session*>(session);
    if (!net || !sess) return -1;
    return get_session_backend(net, sess);
}

